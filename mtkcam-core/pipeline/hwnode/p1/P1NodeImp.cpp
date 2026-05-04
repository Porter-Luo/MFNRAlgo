/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "MtkCam/P1NodeImp"

#include "./include/P1NodeImp.h"

#include <algorithm>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "./include/Frame.h"
#include "./include/FrameState.h"
#include "./include/InFlightFrameManager.h"
#include "./include/P1DeliverMgr.h"
#include "./include/P1ImageStreamInfo.h"
#include "./include/P1Utility.h"
#include "mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h"
#include "mtkcam-core/hw/external/IExternalIsp.h"

using NSCam::v3::pipeline::BaseNode;
using NSCam::v3::pipeline::INodeCallbackToPipeline;
using NSCam::v3::pipeline::IPipelineFrame;

using NSCam::camsys::camctrl::CamCtrlCfg;
using NSCam::camsys::camctrl::CamCtrlInit;
using NSCam::camsys::camctrl::CamCtrlPreStart;
using NSCam::camsys::camctrl::CamCtrlStop;
using NSCam::camsys::camctrl::CamCtrlStart;
using NSCam::camsys::pipemgr::isp7::DataInfo;
using NSCam::camsys::camctrl::CAM_CTRL_REPLY_MODE;

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

P1NodeImp::P1NodeImp() {
  P1_S_CAM_D();
}

P1NodeImp::~P1NodeImp() {
  P1_S_CAM_D();
  if (mQueueThd != nullptr && mQueueThd->joinable()) {
    mQueueThd->join();
  }
  if (mpDebugScanLine != nullptr) {
    mpDebugScanLine->destroyInstance();
    mpDebugScanLine = nullptr;
  }
}

int32_t P1NodeImp::flush() {
  P1_S_CAM_D();
  // notify camctrl to pre flush before stream off
  if (likely(mpCamCtrl))
    mpCamCtrl->preFlush(getOpenId());

  {
    // Before acquire mPublicLock, ensure frame queue is empty.
    std::unique_lock<std::mutex> _l(mQueLock);
    mQuecv.wait(_l, [&]{return mFrameQ.empty();});
  }
  {
    std::lock_guard<std::mutex> _l(mTryEnQLock);
    mbNeedFlush.store(true, std::memory_order_release);
  }
  std::lock_guard<std::mutex> l(mPublicLock);
  return handleFlush();
}

int32_t P1NodeImp::handleFlush() {
  P1_S_CAM_D();

  auto ret = hardwareOps_stop();
  if (unlikely(ret != 0)) {
    MY_LOGE("stop CamCtrl fail!");
    return -EINVAL;
  }

  {
    // block until deque and update metadata done

    MBOOL bWaitDrainDone = MFALSE;
    while (!bWaitDrainDone) {
      MY_LOGW("Waiting....");
      bWaitDrainDone = (mInFlightMgr->waitUntilDrain() == 0) ? MTRUE : MFALSE;
    }
    { mInFlightMgr->dump(); }
  }

  mpDeliverMgr->stop();
  mInitReqCnt = 0;
  mInitReqSet = mInitReqSetBackUp;
  return 0;
}

int32_t P1NodeImp::flush(std::shared_ptr<IPipelineFrame> const& pFrame) {
  P1_S_CAM_D();

  std::lock_guard<std::mutex> l(mPublicLock);
  if (pFrame) {
    notifyDrop(pFrame->getFrameNo(), true, false);
    return BaseNode::flush(pFrame);
  } else {
    return -EINVAL;
  }
}

int32_t P1NodeImp::queue(std::shared_ptr<IPipelineFrame> pFrame) {
  P1_DETAIL_LOGD(mLogLevel, "ReceivePipelineFrame(F: %d, R:%d) LaunchState(%d)",
                 (pFrame) ? pFrame->getFrameNo() : -1,
                 (pFrame) ? pFrame->getRequestNo() : -1, getLaunchState());
  {
    // Before acquire mPublicLock, ensure frame queue is empty.
    std::unique_lock<std::mutex> _l(mQueLock);
    mQuecv.wait(_l, [&]{return mFrameQ.empty();});
  }

  std::unique_lock<std::mutex> l(mPublicLock);
  if (unlikely(mStreamCfg == nullptr)) {
    triggerP1db(DB_MW_NO_CONFIG_BEFORE_QUEUE);
    return -EINVAL;
  }
  if (mInitReqSet != 0) {
    if (mInitReqNum > 0 && ++mInitReqCnt <= mInitReqNum - 1) {
      FUNCTION_TRACE_F_BEGIN("Cam::%d P1-queue - F: %d, R: %d",
                             getOpenId(), pFrame->getFrameNo(),
                            pFrame->getRequestNo());
      // initial request queue
      FUNCTION_TRACE_F_ASYNC_BEGIN(mbTraceDebug, "Cam::%d@P1-request|%d|%d",
                      getOpenId(), pFrame->getFrameNo(), pFrame->getFrameNo());
      // preQ state
      P1_DETAIL_LOGD(mLogLevel, "Start to run preQ");
      auto ret = parseFrame(pFrame, std::make_pair(mInitReqCnt, true));
      if (unlikely(ret == -EINVAL)) {
        MY_LOGE("queue frame failed in initial request stage");
        return 0;
      }
      FUNCTION_TRACE_F_END();
      return 0;
    }
  }
  if (!pFrame->isReprocessFrame() &&
      mStoreState.load(std::memory_order_acquire) == STORE_STATE::DISABLE) {
    if (mDepthCtrl > 0) {
      if (mReqCnt.load(std::memory_order_acquire) == 0) {
        return -EBUSY;
      } else {
        // reset request count depth to 0
        mReqCnt.store(0, std::memory_order_release);
      }
    } else {  // decide acceptability by CamCtrl
      if (getLaunchState() == LAUNCH_STATE::ACTIVE && mpCamCtrl &&
          !(mpCamCtrl->available())) {
        return -EBUSY;
      }
    }
  }
  // Async tag from Pipeline to P1
  auto lastFrameNum = mLastFrameNum.load(std::memory_order_acquire);
  FUNCTION_TRACE_F_ASYNC_END(mbTraceDebug,
      "Cam::%d@Pipeline-P1|%d|LastFrameNo:%d",
      getOpenId(), lastFrameNum, lastFrameNum);
  mLastFrameNum.store(pFrame->getFrameNo(), std::memory_order_release);
  FUNCTION_TRACE_F_BEGIN("Cam::%d P1-queue - F: %d, R: %d", getOpenId(),
                          pFrame->getFrameNo(), pFrame->getRequestNo());
  if (mInFlightMgr->checkStoreFrameIsMaster())
    return -EBUSY;

  mLastFrameNum.store(pFrame->getFrameNo(), std::memory_order_release);

  // normal queue request
  FUNCTION_TRACE_F_ASYNC_BEGIN(mbTraceDebug, "Cam::%d@P1-request|%d|%d",
                    getOpenId(), pFrame->getFrameNo(), pFrame->getFrameNo());
  auto ret = parseFrame(pFrame);
  if (unlikely(ret == -EINVAL)) {
    MY_LOGE("queue frame failed");
  }
  FUNCTION_TRACE_F_END();
  P1_DETAIL_LOGD(mLogLevel, "[Cam::%d][P1::REQ] #%d F:%d, R:%d", getOpenId(),
                 getLogSerial(LOG_TYPE::REQ), pFrame->getFrameNo(),
                 pFrame->getRequestNo());
  if (!pFrame->isReprocessFrame() &&
      mMulticamMode != MTK_MULTI_CAM_FEATURE_MODE_VSDOF /*!VSDOF*/ &&
      mBatchNum < 2 /*!SMVR*/ && !isEnableOdt()) {
    return mpCamCtrl->acquireNextRequest(getOpenId(), pFrame->getFrameNo()) ?
            0 : -EINPROGRESS;
  }
  return 0;
}

int32_t P1NodeImp::parseFrame(
    std::shared_ptr<IPipelineFrame>& pFrame,
    std::pair<MINT32, bool> optPreqCnt /*identify PreQ state*/) {
  P1_DETAIL_LOGD(mLogLevel, "Preq cnt : %d", optPreqCnt.first);
  int32_t ret = 0;
  auto frame = std::make_shared<Frame>();
  // check frame reprocessing
  Frame::FrameConfigParam params{
      .config = mStreamCfg,
      .pFrame = pFrame,
      .p1_helper = shared_from_this(),
      .batchNum = mBatchNum,
      .burstNum = mBurstNum,
      .id = pFrame->getFrameNo(),  // use first frameNo in group to identify
                                   // the frame
      .optPreqCnt = optPreqCnt,
      .isLowLatency = mIsLowLatency,
      .isEarlyDispatch = mbEarlyDispatch,
      .sensorMode = mSensorParams.mode};
  // generate subframe
  frame->evaluateFrame(params);
  frame->parseFrame();  // after doing this frame state switch to QUEUE as
                        // initialized
  frame->evaluateStream();
  if (isEnableOdt()) {
    frame->onDeviceTuning();
  }
  frame->prepareMeta();

  //
  for (auto& subFrame : frame->mvSubFrm) {
    auto frameInfo = subFrame->getFrameInfo();
    auto appMeta = frameInfo->getMetaPtr(STREAM_META::IN_APP);
    auto halMeta = frameInfo->getMetaPtr(STREAM_META::IN_HAL);
    auto earlyhalMeta = frameInfo->getMetaPtr(STREAM_META::OUT_EARLY_HAL);
    if (earlyhalMeta == nullptr && mbEarlyDispatch) {
      MY_LOGD("Frame(%d) : OUT_EARLY_HAL is nullptr, maybe not pass by P2S",
              frame->Id());
      frame->mbEarlyDispatch = false;
    }
    if (earlyhalMeta && frame->isReprocessing())
      triggerP1db(DB_MW_ZSL_WITHOUT_EARLY_HAL_META);

    if (likely(!frame->isReprocessing())) {
      if (mpCamCtrl && appMeta && halMeta) {
        mpCamCtrl->sendFrameInfo(getOpenId(), frame->Id(), *appMeta, *halMeta);
      } else {
        MY_LOGW("null mpCamCtrl|null appMeta|null halMeta");
      }
    }
  }

  // Don't switch to S_PreQueue when this frame is capture/suspend
  auto isCapture =
      (frame->mCaptureIntent != MTK_CONTROL_CAPTURE_INTENT_PREVIEW &&
       frame->mCaptureIntent != MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD);
  auto isSuspend = frame->mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY ||
                   frame->mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY_KICK;
  bool isNeedInitPad = (!mEnableCaptureFlow ||
    (mEnableCaptureFlow && frame->mFlashMode != MTK_FLASH_MODE_OFF));
  if (isNeedInitPad && (isCapture || isSuspend) && mInitReqSet != 0) {
    MY_LOGD("special request reset mInitReqSet isCapture(%d) isSuspend(%d)",
            isCapture, isSuspend);
    mInitReqSetBackUp = mInitReqSet;
    mInitReqSet = 0;
    frame->mOptPreqCnt.second = false;
    if (isCapture) {
      // pad dummy for first
      mpCamCtrl->doInitPad();
    }
  }

  auto needParallel = [frame, this](void) -> bool {
    if (getLaunchState() == LAUNCH_STATE::INACTIVE ||
        frame->mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_ON ||
        frame->mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_OFF ||
        frame->mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT ||
        frame->mSensorStatus == MTK_P1_SENSOR_STATUS_STREAMING ||
        frame->mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY ||
        frame->mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY_KICK ||
        frame->mLowFpsMode == MTK_MULTICAM_LOW_FPS_TRANSISTION_LOW_TO_HIGH)
      return true;
    return false;
  };

  // trigger action and swtich to next action which depends
  if (needParallel()) {
    {
      std::lock_guard<std::mutex> _l(mQueLock);
      mFrameQ.emplace_back(frame);
    }
    mQuecv.notify_all();
  } else {
    ret = frame->handleAction(true, true);
  }

  return ret;
}

int32_t P1NodeImp::config(ConfigParams const& rParams) {
  P1_S_CAM_D();

  std::lock_guard<std::mutex> l(mPublicLock);

  auto err = check_config(rParams);
  if (err != 0) {
    MY_LOGE("Config Param - Check fail (%d)", err);
    return -EINVAL;
  }
  std::atomic_thread_fence(std::memory_order_release);

  if (mpCamCtrl == nullptr) {
    MY_LOGE("mpCamCtrl == nullptr");
    return -ENOMEM;
  }
  mpCamCtrl->setupAgent(rParams.agentKey);
  err = hardwareOps_start();
  if (err != 0) {
    MY_LOGE("Config Param - HW start fail (%d)", err);
    return err;
  }

  return 0;
}

int32_t P1NodeImp::init(InitParams const& rParams) {
  P1_S_CAM_D();
  FUNCTION_TRACE_NAME("P1-init");
  unique_lock<mutex> l(mPublicLock);
  mOpenId = rParams.openId;
  mNodeId = rParams.nodeId;
  mNodeName = rParams.nodeName;
  {
    lock_guard<mutex> l(mPipelineCbLock);
    mwpPipelineCb = rParams.pNodeCallback;
  }

  // get static info
  if (rParams.cameraInfoMap.empty()) {
    MY_LOGE("null cameraInfoMap");
    return -EINVAL;
  } else {
    auto cameraInfo = rParams.cameraInfoMap.at(getOpenId());
    mActiveArray =
        MRect(MPoint(cameraInfo.activeArray[0], cameraInfo.activeArray[1]),
              MSize(cameraInfo.activeArray[2], cameraInfo.activeArray[3]));
  }

  mQueueThd = std::make_unique<thread>(&P1NodeImp::queueThread, this);

  // CamCtrl open/init
  {
    std::lock_guard<std::mutex> lk(mHwLock);
    mpCamCtrl = ICamController::createInstance();
    if (!mpCamCtrl) {
      MY_LOGE("CamCtrl create fail");
      return -ENOMEM;
    }
  }

  // P1DeliverMgr init
  {
    mpDeliverMgr = std::make_unique<P1DeliverMgr>(shared_from_this());
    if (mpDeliverMgr != nullptr) {
      mpDeliverMgr->init();
    } else {
      MY_LOGE("DeliverMgr create fail");
      return -ENOMEM;
    }
  }

  // inflightFrameManager init
  {
    mInFlightMgr = std::make_shared<InFlightFrameManager>(shared_from_this(),
                                                          mLogLevel);
  }

  if (unlikely(mpHalSensorList == nullptr)) {
    MY_LOGE("[Cam::%d] HalSensorList == NULL", mOpenId);
    return -1;
  }
  mSensorDev = mpHalSensorList->querySensorDevIdx(mOpenId);
  mpHalSensor.reset(mpHalSensorList->createSensor(LOG_TAG, mOpenId));
  if (unlikely(mpHalSensor == nullptr)) {
    MY_LOGE("[Cam::%d] HalSensor is NULL", mOpenId);
    return -1;
  }
  mpOdt = NSCam::TuningUtils::IOdtUtils::getInstance(mOpenId);
  return 0;
}

camsys::camcoordinator::AgentKey_T P1NodeImp::getCamAgentKey() const {
  return mpCamCtrl->getAgentKey();
}

int32_t P1NodeImp::uninit() {
  P1_S_CAM_D();
  FUNCTION_TRACE_NAME("P1-uninit");
  unique_lock<mutex> l(mPublicLock);

  {
    std::lock_guard<std::mutex> _l(mQueLock);
    mIsQuit = true;
  }
  mQuecv.notify_all();
  if (mQueueThd->joinable()) {
    mQueueThd->join();
  }

  if (mbHWinited.load(std::memory_order_acquire) && handleFlush()) {
    MY_LOGE("flush fail!");
    return -EINVAL;
  }

  if (mpDeliverMgr != nullptr) {
    mpDeliverMgr->uninit();
  }
  if (mpCamCtrl) {
    mpCamCtrl.reset();
  }
  if (mpSensorDataProvider != nullptr) {
    mpSensorDataProvider->disableSensor(Utils::SENSOR_TYPE_GYRO);
    mpSensorDataProvider = nullptr;
  }
  mpHalSensor.reset();

  return 0;
}

int32_t P1NodeImp::hardwareOps_stop() {
  P1_S_CAM_D();
  FUNCTION_TRACE_NAME("P1-hardwareOps_stop");
  //    std::lock_guard<std::mutex> l(mHwLock);

  if (getLaunchState() != LAUNCH_STATE::INACTIVE) {
    // check store frame
    if (mStoreState.load(std::memory_order_acquire) != STORE_STATE::DISABLE) {
      std::lock_guard<std::mutex> l(mReadyLock);
      if (auto spFrame = mInFlightMgr->getFrame(ACTION::READY)) {
        P1_PERFRAME_LOGD(mLogLevel, "[Cam::%d] Drop f:%d",
                         getOpenId(), spFrame->Id());
        spFrame->switchToDrop(true);
      }
      mStoreState.store(STORE_STATE::DISABLE, std::memory_order_release);
    }
    setLaunchState(LAUNCH_STATE::INACTIVE);

    P1_BASIC_LOGI("Cam::%d CamCtrl stop +", getOpenId());
    FUNCTION_TRACE_BEGIN("CamCtrl::stop");
    mpCamCtrl->stop(CamCtrlStop{});
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl stop -", getOpenId());
  }

  if (mbHWinited.load(std::memory_order_acquire)) {
    if (mpFSC != nullptr)
      mpFSC->Uninit();
    if (mEnableOis)
      disableOisSensor();
    for (const auto& it : mGyroMVProviderMap) {
      if (it.second)
        it.second->unInitGyroMV(getOpenId());
    }
    P1_BASIC_LOGI("Cam::%d CamCtrl uninit +", getOpenId());
    FUNCTION_TRACE_BEGIN("CamCtrl::uninit");
    mpCamCtrl->uninit();
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl uninit -", getOpenId());
    //
    FUNCTION_TRACE_BEGIN("CamCtrl::close");
    mpCamCtrl->close();
    FUNCTION_TRACE_END();
    mbHWinited.store(MFALSE, std::memory_order_release);
    mbHWconfiged.store(MFALSE, std::memory_order_release);
  }

  if (mspResConCtrl != NULL) {
    P1NODE_RES_CON_RELEASE(mspResConCtrl, mResConClient, mIsResConGot);
  }
  return 0;
}

int32_t P1NodeImp::setNodeCallBack(
    std::shared_ptr<INodeCallbackToPipeline> pCallback) {
  // P1Node have set pipeline callback in p1-init, do nothing.
  return 0;
}

void P1NodeImp::requestSubmission() {
  FUNCTION_TRACE_S_LV_BEGIN(mbTraceDebug, "P1-requestSubmission");
  // If resume done and sof callback, notify pipeline resume done.
  {
    std::unique_lock<std::mutex> l(mNotifyResumeLock);
    if (!mReadyNotifyResume) mReadyNotifyResume = true;
  }
  mNotifyResumecv.notify_one();
  if (mStoreState.load(std::memory_order_acquire) != STORE_STATE::DISABLE &&
      mInFlightMgr->getActionTableSize(ACTION::READY) > 0) {
    std::unique_lock<std::mutex> _l(mTryEnQLock);
    if (!mbNeedFlush.load(std::memory_order_acquire)) {
      std::lock_guard<std::mutex> l(mPublicLock);
      if (mpCamCtrl && mpCamCtrl->available()) {
        std::lock_guard<std::mutex> l(mReadyLock);
        auto frame = mInFlightMgr->getFrame(ACTION::READY);
        if (frame) {
          P1_PERFRAME_LOGD(mLogLevel, "[Cam::%d] Use Store Frame f:%d",
          getOpenId(), frame->Id());
          [[maybe_unused]] auto ret = frame->handleAction();
          return;
        }
      } else {
        P1_PERFRAME_LOGD(mLogLevel, "[Cam::%d] Not Available", getOpenId());
      }
    }
  }
  mReqCnt.store(mP1Qdepth, std::memory_order_release);
  std::shared_ptr<INodeCallbackToPipeline> spCallback = mwpPipelineCb.lock();
  if (spCallback && !mDisablePipelineCb) {
    INodeCallbackToPipeline::CallBackParams param;
    param.nodeId = getNodeId();
    param.lastFrameNum = mLastFrameNum.load(std::memory_order_acquire);
    // Async tag from Pipeline to P1
    FUNCTION_TRACE_F_ASYNC_BEGIN(
      mbTraceDebug,
      "Cam::%d@Pipeline-P1|%d|LastFrameNo:%d",
      getOpenId(), param.lastFrameNum, param.lastFrameNum);
    spCallback->onCallback(param);
    P1_DETAIL_LOGD(mLogLevel, "Cam::%d Pipeline_CB (F:%d)", getOpenId(),
                   param.lastFrameNum);
  }
  FUNCTION_TRACE_S_LV_END();
}

void P1NodeImp::setupSubmission(
    std::shared_ptr<CamCtrlJob>& job /*already locked by CamCtrl*/) {
  if (unlikely(job == nullptr)) {
    MY_LOGE("job is empty");
    return;
  }
  P1_DETAIL_LOGD(mLogLevel, "JOB ID : %d", job->mQid);
  FUNCTION_TRACE_F_LV_BEGIN(mbTraceDebug, "P1-setupSubmission - frameNo: %d",
             job->mQid);
  std::shared_ptr<Frame> frame = nullptr;
  while (1) {
    frame = mInFlightMgr->findFrame(job->mQid);
    if (likely(frame != nullptr))
      break;
    MY_LOGW(
        "cannot find Id(%d), please check frame(%d) state wait 5ms...",
        job->mQid, job->mQid);
    mInFlightMgr->dump(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  auto ret = frame->handleAction(false);
  if (unlikely(ret != 0)) {
    job->mStatus = camsys::camctrl::CamCtrlJob::JOB_NO_BUFFER;
  }
  frame->setupCamCtrlJob(job);  // setup CamCtrlJob from FrameJob
  FUNCTION_TRACE_F_LV_END();
}

void P1NodeImp::enqueSubmission(
    std::shared_ptr<CamCtrlJob>& job /*already locked by CamCtrl*/) {
  std::shared_ptr<Frame> frame = nullptr;
  frame = mInFlightMgr->findFrame(job->mQid);
  if (unlikely(frame == nullptr)) return;
  if (!job->mInfoSet.empty()) {
    auto& vImg = frame->mpFrameJob->mvImgSetting;
    for (const auto& info : job->mInfoSet) {
      auto imgSetting = std::find_if(vImg.begin(), vImg.end(),
          [&](ImageSetting setting) { return setting.node_id == info.id; });
      if (imgSetting != vImg.end()) {
        imgSetting->crop = info.crop_region;
        imgSetting->dst_size = info.dst_size;
        P1_DETAIL_LOGD(mLogLevel,
                       "ImageSetting is updated for nodeid(%d) %d,%d,%dx%d",
                       info.id, imgSetting->crop.p.x, imgSetting->crop.p.y,
                       imgSetting->crop.s.w, imgSetting->crop.s.h);
      } else {
        P1_DETAIL_LOGD(mLogLevel,
                       "ImageSetting is not matched for nodeid(%d)",
                       info.id);
      }
    }
  }
  mInFlightMgr->updateFrame(job->mQid);
  mInFlightMgr->dump();
  P1_DETAIL_LOGD(mLogLevel, "P1-eqnqueSubmission - frameNo: %d", job->mQid);
}

void P1NodeImp::replySubmission(const std::shared_ptr<CamCtrlJob>& job) {
  if (unlikely(job == nullptr)) {
    MY_LOGE("job is empty");
    return;
  }
  P1_DETAIL_LOGD(mLogLevel, "JOB ID : %d", job->mQid);
  FUNCTION_TRACE_F_BEGIN("P1-replySubmission - frameNo: %d", job->mQid)
  std::shared_ptr<Frame> frame = mInFlightMgr->findFrame(job->mQid);
  if (frame == nullptr) {
    MY_LOGW("cannot find Id(%d)", job->mQid);
    return;
  }
  if (job->mReplyMode == CAM_CTRL_REPLY_MODE::CAM_CTRL_PARTIAL_REPLY) {
     auto cb = frame->mpFrame->getPipelineNodeCallback();
     if (cb != nullptr) {
      cb->onResultMetadataAvailable({
        .frame = frame->mpFrame,
        .resultMetadata = &job->mMetaSet[0]->appMeta,
        .nodeId = mNodeId,
        .callerName = LOG_TAG,
        .sensorId = static_cast<uint32_t>(getOpenId()),
      });
     }
  } else {
    frame->updateFrameJob(job, true);
    [[maybe_unused]] auto ret = frame->handleAction(false);
  }
  FUNCTION_TRACE_F_END()
}

void P1NodeImp::dropSubmission(
    std::shared_ptr<ICamCtrlJobber>& jobber /*already locked by CamCtrl*/) {
  P1_S_CAM_D();
  if (unlikely(jobber == nullptr)) {
    MY_LOGE("CamCtrlJob is null");
    return;
  }
  FUNCTION_TRACE_F_BEGIN("P1-dropSubmission - frame: %d", jobber->id());
  std::shared_ptr<Frame> frame = nullptr;
  {
    frame = mInFlightMgr->findFrame(jobber->id());
    if (unlikely(frame == nullptr)) {
      MY_LOGE("Cannot find frame with id(%d)", jobber->id());
      return;
    }
  }
  // change state from Deque to Drop state
  frame->switchToDrop();

  FUNCTION_TRACE_F_END()
}

void P1NodeImp::dequeSubmission(std::shared_ptr<ICamCtrlJobber>& jobber) {
  if (unlikely(jobber == nullptr)) {
    if (getLaunchState() != LAUNCH_STATE::ACTIVE) {
      MY_LOGW("deque from camCtrl is null after camCtrl stop");
    } else {
      MY_LOGE("deque from camCtrl is null need to assert");
    }
    return;
  }
  auto ret = hardwareOps_deque(jobber);
  if (unlikely(ret != 0))
    MY_LOGE("hardwareOps_deque failed");

  FUNCTION_TRACE_F_ASYNC_END(PERFRAME_LOG_LEVEL,  // Default on
    "Cam:%d@P1-PostHandleTime|%d|FrameNo:%d",
    getOpenId(), jobber->id(), jobber->id());
}

void P1NodeImp::notifySensorPowerOn() {
  FUNCTION_TRACE_NAME("P1-notifySensorPowerOn");
  if (auto spCallback = mwpPipelineCb.lock()) {
    spCallback->onBeginConfigure();
  }
}

void P1NodeImp::notifyDrop(Frame& frame) {
  camsys::camcoordinator::SyncResultInputParams input;
  input.CamId = getOpenId();
  input.frameNum = frame.mpFrameJob->mQid;
  input.requestNum = frame.mpFrameJob->mRid;
  auto frameInfo = frame.mvSubFrm[0]->getFrameInfo();
  auto& control_meta = frameInfo->getMetaInfo(STREAM_META::IN_HAL);
  input.HalControl = control_meta.getMeta();
  if (!input.HalControl)
    MY_LOGW("HalControl is nullptr");
  if (mpCamCtrl) {
    mpCamCtrl->notifyDrop(input);
    MY_LOGD("notifyDrop CamId(%d) frameNum(%d) requestNum(%d)",
            input.CamId, input.frameNum, input.requestNum);
  }
}

void P1NodeImp::notifyDrop(int frameNo, bool isFlush, bool isBypass) {
  camsys::camcoordinator::SyncResultInputParams input;
  input.CamId = getOpenId();
  input.frameNum = frameNo;
  input.isFlush = isFlush;
  input.isBypass = isBypass;
  if (mpCamCtrl) {
    mpCamCtrl->notifyDrop(input);
    MY_LOGD("notifyDrop CamId(%d) frameNum(%d) isFlush(%d) isBypass(%d)",
            input.CamId, input.frameNum, input.isFlush, input.isBypass);
  }
}

int P1NodeImp::getNCellNum(MUINT sensorMode) {
  if ((sensorMode < SENSOR_SCENARIO_ID_MAX) &&
      (mSensorStaticInfo.mode_stats[sensorMode].rawFmtType ==
        SENSOR_RAW_4CELL)) {
    switch (mSensorStaticInfo.mode_stats[sensorMode].sensorFormatCellType) {
      case SENSOR_OUTPUT_FORMAT_CELL_2X2:
        return 4;
      case SENSOR_OUTPUT_FORMAT_CELL_3X3:
        return 9;
      case SENSOR_OUTPUT_FORMAT_CELL_4X4:
        return 16;
      default:
        MY_LOGE("sensor mode(%d) cannot get NCell number",
                sensorMode);
        return 0;
    }
  } else {
    return 0;
  }
}

int32_t P1NodeImp::hardwareOps_try_enque(std::shared_ptr<FrameJob>& job,
                                         Frame& frame) {
  FUNCTION_TRACE_F_LV_BEGIN(mbTraceDebug, "P1-tryEnq - frame : %d", job->mQid)
  std::ostringstream oss,
      *pOss = (((mLogLevel >= PERFRAME_LOG_LEVEL) && mLogdEn) ? &oss : nullptr);
  if (pOss) {
    (*pOss) << "[Cam::" << getOpenId() << "]";
    (*pOss) << "[P1::TRYENQ] #" << getLogSerial(LOG_TYPE::TRY)
            << " F:" << job->mQid << " R:" << job->mRid;
  }
  std::shared_ptr<ICamCtrlJobber> spJobber = ICamCtrlJobber::createJobber();
  setupJobber(job, frame, spJobber, false, pOss);
  if (mpCamCtrl) {
    FUNCTION_TRACE_F_LV_BEGIN(mbTraceDebug, "CamCtrl::tryEnQ");
    mpCamCtrl->tryEnQ(spJobber);
    FUNCTION_TRACE_F_LV_END()
    MY_LOGD_IF(pOss, "%s", pOss->str().c_str());
  }
  FUNCTION_TRACE_F_LV_END()
  return 0;
}

/*
    setup camcontrolJob param by each subframe's frameInfo
*/
int32_t P1NodeImp::hardwareOps_enque(std::shared_ptr<FrameInfo>& frameInfo,
                                     std::shared_ptr<FrameJob>& pJob) {
  FUNCTION_TRACE_F_LV_BEGIN(mbTraceDebug, "P1-hardwareOps_enque");

  const auto& list = frameInfo->getImgList();
  pJob->mvImgSetting.reserve(16);
  pJob->mStreamIdxMap.reserve(16);
  pJob->mMetaSettingMap.reserve(16);
  for (auto tag : list) {
    auto& vStream = frameInfo->getStreamInfo(tag);
    for (auto& stream : vStream) {
      for (int i = 0; i < stream.getImgSettingSize(); i++) {
        auto& setting = stream.getImgSetting(i);
        auto buf = setting.buf;
        // raw format need to update BayerOrder information to buffer
        if (isP1RawOutStream(setting.type) ||
            needBayerSetting(buf->getImgFormat())) {
          auto heap = buf->getImageBufferHeap();
          if (likely(heap != nullptr)) {
            heap->setColorArrangement((MINT32)mStreamCfg->mSensorFormatOrder);
          }
        }
        pJob->mStreamIdxMap.emplace(stream.getStreamId(), setting.node_id);
        pJob->mvImgSetting.push_back(setting);
        pJob->mMetaSettingMap.emplace(stream.getStreamId(),
            &stream.getMetaSetting());
      }
    }
  }
  FUNCTION_TRACE_F_LV_END();
  return 0;
}

int32_t P1NodeImp::hardwareOps_start(MINT32 frameNo, bool isQueueAfterFlush) {
  P1_S_CAM_D();
  FUNCTION_TRACE_NAME("P1-hardwareOps_start");
  std::lock_guard<std::mutex> l(mHwLock);

  if (mspResConCtrl != NULL) {
    P1NODE_RES_CON_ACQUIRE(mspResConCtrl, mResConClient, mIsResConGot);
  }

  int32_t ret = CC_RES_OK;
  if (!mbHWinited.load(std::memory_order_acquire)) {
    // init fsc hal
    if (mEnableFSC) {
      mpFSC = FSC::FSCHal::CreateInstance(LOG_TAG, mOpenId);
      if (unlikely(mpFSC == nullptr)) {
        MY_LOGE("fscHal create fail!");
        return -ENOMEM;
      }
      mpFSC->Init(mSensorParams.size);
    }
    // wait sensor power on
    notifySensorPowerOn();
    // init GyroMV & create sensor provider map
    if (mEnableGyroMV) {
      P1_DETAIL_LOGD(mLogLevel, "initGyroMV +++");
      initGyroMV();
      P1_DETAIL_LOGD(mLogLevel, "initGyroMV ---");
    }

    // enable Ois Sensor
    if (mEnableOis && !mLaggingLaunch) {
      P1_DETAIL_LOGD(mLogLevel, "enableOisSensor +++");
      enableAndLockOisSensor(true);
      P1_DETAIL_LOGD(mLogLevel, "enableOisSensor ---");
    }

    if (mInFlightMgr)
      mInFlightMgr->start();

    if (!mpCamCtrl)
      return -ENOMEM;
    auto mode = static_cast<MUINT32>(camsys::camctrl::CAM_CTRL_MODE_NORMAL);
    auto type = static_cast<MUINT32>(camsys::camctrl::CAM_CTRL_TYPE_COMMON);
    auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(mOpenId);
    if (odt && odt->is_enable_rawi()) {
      type = static_cast<MUINT32>(camsys::camctrl::CAM_CTRL_TYPE_ODT);
    }
    camsys::camctrl::CamCtrlParam param;
    param.mOpenId = mOpenId;
    param.mMode = mode;
    param.mType = type;
    param.mIsYuvSensor = mIsYuvSensor;
    param.mIsExternalIsp = mIsExternalIsp;
    param.mBatchLogEn = (mBatchNum > 1) ? mbSmvrLogEn : true;
    // disable inflight pad when seamless/hdr scen without odt
    param.mbDisableInflightPad =
      ((mbNormalSeamlessConfig || mMaxVhdrExpNum) && !isEnableOdt());
    P1_DETAIL_LOGD(mLogLevel, "CamCtrl OpenID:%d Mode:%d Type:%d", mOpenId,
                   mode, type);
    FUNCTION_TRACE_BEGIN("CamCtrl::open");
    mpCamCtrl->open(param);
    FUNCTION_TRACE_END();

    CamCtrlInit camCtrlInit;
    camCtrlInit.mMaxVhdrExpNum = mMaxVhdrExpNum;
    camCtrlInit.mCfgValidExpNum = mCfgValidExpNum;
    camCtrlInit.mRGBWOutputMode = mRGBWOutputMode;
    camCtrlInit.mbTraceDebug = mbTraceDebug;
    camCtrlInit.mbVhdrFusEnable = mbVhdrFusEnable;
    camCtrlInit.mExposureBase = mExposureBase;
    camCtrlInit.mSensorMode = mSensorParams.mode;
    camCtrlInit.mSensorFps = mSensorParams.fps;
    camCtrlInit.mSensorSize.w = mSensorParams.size.w;
    camCtrlInit.mSensorSize.h = mSensorParams.size.h;
    camCtrlInit.mCfgAppMeta = mCfgAppMeta;
    camCtrlInit.mCfgHalMeta =
      (isQueueAfterFlush) ? (mCfgHalMeta + mReCfgHalMeta) : mCfgHalMeta;
    camCtrlInit.mBatchNum = mBatchNum;
    camCtrlInit.mbIsOfflineSync = mIsNeed3ASync;
    camCtrlInit.mbIsLaggingLaunch = mLaggingLaunch;
    // secure
    camCtrlInit.mEnableSecure = mEnableSecure;
    camCtrlInit.mSecType = mSecType;
    camCtrlInit.mbLockOis = (mEnableOis && mbLockOis);
    // use to wait ois lock
    camCtrlInit.mpSensorDataProvider = mpSensorDataProvider;
    camCtrlInit.mIsFlushReCfg = isQueueAfterFlush;
    camCtrlInit.mFlushReCfgFrameNo = frameNo;
    //
    auto getYuvSize = [this](uint16_t dma, int32_t &width, int32_t &height) {
      auto imgItr = mStreamCfg->mGlobalImageMap.find(STREAM_IMG::OUT_YUV);
      auto streamItr = mStreamCfg->mPortStreamIdMap.find(dma);
      if (imgItr != mStreamCfg->mGlobalImageMap.end() &&
        streamItr != mStreamCfg->mPortStreamIdMap.end()) {
        auto iter = find_if(imgItr->second.begin(), imgItr->second.end(),
          [&](const auto& info) {
            return info->getStreamId() == streamItr->second;
        });
        if (iter != imgItr->second.end()) {
          auto size = (*iter)->getImgSize();
          width = size.w;
          height = size.h;
        }
      }
    };
    for (const auto& [dma, aisegParam] : mAisegParams) {
      if (dma == NSCam::camsys::p1dma::YUV_R1) {
        camCtrlInit.mAisegConfigSetting.r1.enable = aisegParam.enable;
        camCtrlInit.mAisegConfigSetting.r1.buffer_depth =
          aisegParam.bufferDepth;
        getYuvSize(dma,
          camCtrlInit.mAisegConfigSetting.r1.width,
          camCtrlInit.mAisegConfigSetting.r1.height);
      } else if (dma == NSCam::camsys::p1dma::YUV_R3) {
        camCtrlInit.mAisegConfigSetting.r3.enable = aisegParam.enable;
        camCtrlInit.mAisegConfigSetting.r3.buffer_depth =
          aisegParam.bufferDepth;
        getYuvSize(dma,
          camCtrlInit.mAisegConfigSetting.r3.width,
          camCtrlInit.mAisegConfigSetting.r3.height);
      }
    }
    camCtrlInit.mPublicNodeIds = mNodeIds;
    //
    P1_BASIC_LOGI("Cam::%d CamCtrl init +", getOpenId());
    FUNCTION_TRACE_BEGIN("CamCtrl::init");
    ret = mpCamCtrl->init(camCtrlInit);
    if (ret != CC_RES_OK) {
      if (ret == CC_RES_INVALID_OPERATION)
        triggerP1db(DB_CC_INVALID_OPERATION);
      else
        return -EINVAL;
    }
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl init -", getOpenId());
    mbHWinited.store(MTRUE, std::memory_order_release);
    P1_BASIC_LOGI(
        "CamCtrl_INT sensorMode:%d fps:%d size:%dx%d, batch:%d,"
        " enableSecure:%d, secType:%" PRIu32 ", offlineSync:%d "
        " laggingLaunch:%d",
        camCtrlInit.mSensorMode, camCtrlInit.mSensorFps,
        camCtrlInit.mSensorSize.w, camCtrlInit.mSensorSize.h,
        camCtrlInit.mBatchNum, camCtrlInit.mEnableSecure,
        static_cast<uint32_t>(camCtrlInit.mSecType),
        camCtrlInit.mbIsOfflineSync, camCtrlInit.mbIsLaggingLaunch);
    if (mLaggingLaunch) {
      setLaunchState(LAUNCH_STATE::ACTIVE_SENSOR_CFG);
      mReqCnt.store(mP1Qdepth, std::memory_order_release);
      P1_BASIC_LOGI("Cam::%d lagging lunch return", getOpenId());
      // reset mLaggingLaunch, only use once within config stage
      mLaggingLaunch = MFALSE;
      return 0;
    }
  }
  CamCtrlPreStart camCtrlPreStart;
  camCtrlPreStart.mSensorMode = mSensorParams.mode;
  camCtrlPreStart.mSensorSize.w = mSensorParams.size.w;
  camCtrlPreStart.mSensorSize.h = mSensorParams.size.h;
  camCtrlPreStart.mbVhdrFusEnable = mbVhdrFusEnable;
  camCtrlPreStart.mbDolFusEnable = mbDolFusEnable;
  if (mIsNeed3ASync) {
    camCtrlPreStart.mbIsOfflineSync = true;
    camCtrlPreStart.mAppMeta = mCfgAppMeta;
    camCtrlPreStart.mHalMeta =
      (isQueueAfterFlush) ? (mCfgHalMeta + mReCfgHalMeta) : mCfgHalMeta;
  }
  P1_BASIC_LOGI(
    "Cam::%d CamCtrl prestart + frameNo(%d) AppMeta(%d) HalMeta(%d), "
    "SensorMode(%d) SensorSize(%dx%d) OfflineSync(%d)",
    getOpenId(), camCtrlPreStart.mFrameNo, camCtrlPreStart.mAppMeta.count(),
    camCtrlPreStart.mHalMeta.count(), camCtrlPreStart.mSensorMode,
    camCtrlPreStart.mSensorSize.w, camCtrlPreStart.mSensorSize.h,
    camCtrlPreStart.mbIsOfflineSync);
  FUNCTION_TRACE_BEGIN("CamCtrl::prestart");
  mpCamCtrl->prestart(camCtrlPreStart);
  FUNCTION_TRACE_END();
  P1_BASIC_LOGI("Cam::%d CamCtrl prestart -", getOpenId());

  if (!mbHWconfiged.load(std::memory_order_acquire)) {
    CamCtrlCfg camCtrlCfg;
    camCtrlCfg.mwpNotify = shared_from_this();
    camCtrlCfg.mIsEarlyReply = mIsLowLatency;
    camCtrlCfg.mbEarlyDispatch = mbEarlyDispatch;
    camCtrlCfg.mbInitRequest = mInitReqSet != 0 ? true : false;
    camCtrlCfg.mbApuDirectCouple = mbApuDirectCouple;
    camCtrlCfg.mIsFlushReCfg = isQueueAfterFlush;
    camCtrlCfg.mReCfgFrameNo = frameNo;
    camCtrlCfg.mReCfgHalMeta = mReCfgHalMeta;
#if 0
    int32_t node_num = -1;
    NSCam::camsys::camcoordinator::PrivateDma p_dma =
      NSCam::camsys::camcoordinator::PrivateDma::AiAwb;
    for (auto const& [dma, node] : camsys::p1dma::PrivateDmaMap) {
      if (p_dma == dma) {
        node_num = (int32_t)node;
        break;
      }
    }
    if (node_num > 0) {  // node_num != (-1)
      camCtrlCfg.mvAppointData.emplace_back(CamCtrlCfg::AppointData(
        camsys::camctrl::CamCtrlCfg::AppointData::BufUsage::Reference_DMA,
        p_dma, (NSCam::camsys::pipemgr::NodeId)(node_num),
        camsys::camctrl::CamCtrlCfg::AppointData::BufSrc::PrivateNormal));
    }
#endif
    P1_BASIC_LOGI("Cam::%d CamCtrl config +", getOpenId());
    FUNCTION_TRACE_BEGIN("CamCtrl::config");
    ret = mpCamCtrl->config(camCtrlCfg);
    if (ret != CC_RES_OK) {
      if (ret == CC_RES_INVALID_OPERATION)
        triggerP1db(DB_CC_INVALID_OPERATION);
      else
        return -EINVAL;
    }
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl config -", getOpenId());
    mbHWconfiged.store(MTRUE, std::memory_order_release);
    P1_BASIC_LOGI("CamCtrl_CFG appt:%zu lowLatency:%d init:%d",
                  camCtrlCfg.mvAppointData.size(), camCtrlCfg.mIsEarlyReply,
                  camCtrlCfg.mbInitRequest);
  }

  P1_BASIC_LOGI("Cam::%d CamCtrl start +", getOpenId());
  FUNCTION_TRACE_BEGIN("CamCtrl::start");
  ret = mpCamCtrl->start(CamCtrlStart{});
  if (ret != CC_RES_OK) {
    if (ret == CC_RES_INVALID_OPERATION)
      triggerP1db(DB_CC_INVALID_OPERATION);
    else if (ret == CC_RES_START_FAIL)
      triggerP1db(DB_CC_START_FAIL);
    else
      return -EINVAL;
  }
  FUNCTION_TRACE_END();
  P1_BASIC_LOGI("Cam::%d CamCtrl start -", getOpenId());

  mReqCnt.store(mP1Qdepth, std::memory_order_release);
  // set ACTIVE
  setLaunchState(LAUNCH_STATE::ACTIVE);
  mpDeliverMgr->start();

  return 0;
}

// FIXME
int32_t P1NodeImp::hardwareOps_request(std::shared_ptr<FrameJob>& job,
                                       MINT32 preqCnt,
                                       Frame& frame) {
  P1_S_CAM_D();
  FUNCTION_TRACE_NAME("P1-hardwareOps_request");
  std::ostringstream oss,
      *pOss = (((mLogLevel >= PERFRAME_LOG_LEVEL) && mLogdEn) ? &oss : nullptr);
  if (pOss) {
    (*pOss) << "[Cam::" << mStreamCfg->mOpenId << "]"
            << "[P1::PREENQ] #" << getLogSerial(LOG_TYPE::PRE)
            << " F:" << job->mQid << " R:" << job->mRid;
  }
  std::shared_ptr<ICamCtrlJobber> spJobber = ICamCtrlJobber::createJobber();
  setupJobber(job, frame, spJobber, true, pOss);
  FUNCTION_TRACE_BEGIN("CamCtrl::preEnQ");
  auto ret = mpCamCtrl->preEnQ(spJobber);
  if (unlikely(ret == MFALSE) &&
      frame.mStreamingMode != MTK_MULTICAM_SENSOR_STREAMING_OFF &&
      frame.mStreamingMode != MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT) {
    MY_LOGE("CamCtrl preEnQ fail!");
    frame.mbIsDropFrame = true;
    frame.mbNeedNotifyFrame = false;
    return -EINVAL;
  }
  FUNCTION_TRACE_END();
  MY_LOGD_IF(pOss, "%s", pOss->str().c_str());
  if (preqCnt == (mInitReqSet - 1) * mBurstNum) {
    mInitReqSetBackUp = mInitReqSet;
    mInitReqSet = 0;
  }
  return 0;
}

int32_t P1NodeImp::hardwareOps_suspend(MINT32 frameNo, bool p1Only) {
  P1_S_CAM_D();
  FUNCTION_TRACE_NAME("P1-hardwareOps_suspend");
  if (getLaunchState() == LAUNCH_STATE::ACTIVE) {
    CamCtrlStop camCtrlStop;
    // check store frame
    if (mStoreState.load(std::memory_order_acquire) != STORE_STATE::DISABLE) {
      std::lock_guard<std::mutex> l(mReadyLock);
      if (auto spFrame = mInFlightMgr->getFrame(ACTION::READY)) {
        P1_PERFRAME_LOGD(mLogLevel, "[Cam::%d] Drop f:%d",
                         getOpenId(), spFrame->Id());
        spFrame->switchToDrop(true);
      }
      camCtrlStop.mbIsLowtoHigh = true;
      mStoreState.store(STORE_STATE::DISABLE, std::memory_order_release);
    }
    // stop deque thread
    setLaunchState(LAUNCH_STATE::ACTIVE_DRV_SUSPEND);
    camCtrlStop.mFrameNo = frameNo;
    camCtrlStop.mbP1Only = p1Only;
    P1_BASIC_LOGI("Cam::%d CamCtrl stopStream + frameNo(%d) p1Only(%d) "
                  "isLowtoHigh(%d)", getOpenId(), camCtrlStop.mFrameNo,
                  camCtrlStop.mbP1Only, camCtrlStop.mbIsLowtoHigh);
    FUNCTION_TRACE_BEGIN("CamCtrl::stopStream");
    mpCamCtrl->stopStream(camCtrlStop);
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl stopStream -", getOpenId());
    if (!p1Only)
      disableOisSensor();
    mReqCnt.store(mP1Qdepth, std::memory_order_release);
    return 0;
  } else {
    MY_LOGE("suspend: hardware already stop!");
    return -EPERM;
  }
}

int32_t P1NodeImp::hardwareOps_resume(const Frame& frame, bool p1Only) {
  P1_S_CAM_D();
  FUNCTION_TRACE_NAME("P1-hardwareOps_resume");

  int32_t ret = CC_RES_OK;
  MINT32 frameNo = frame.mpFrame->getFrameNo();
  auto cb = frame.mpFrame->getPipelineNodeCallback();
  if (cb) {
    cb->onEnterCpuScene(frame.mpFrame);
  }
  if (getLaunchState() == LAUNCH_STATE::ACTIVE) {
    P1_BASIC_LOGI("Cam::%d is already started", getOpenId());
    return ret;
  }
  if (!p1Only) {
    if (mEnableOis) {
      if (getLaunchState() == LAUNCH_STATE::ACTIVE_SENSOR_CFG) {
        P1_DETAIL_LOGD(mLogLevel, "Cam::%d senableOisSensor +++", getOpenId());
        enableAndLockOisSensor(true);
        P1_DETAIL_LOGD(mLogLevel, "Cam:%d enableOisSensor ---", getOpenId());
      } else {
        enableAndLockOisSensor(false);
      }
    }
    mpCamCtrl->resumePeripheral();
  }
  if (!p1Only) {
    // camctrl prestart
    CamCtrlPreStart camCtrlPreStart;
    camCtrlPreStart.mFrameNo = frameNo;
    camCtrlPreStart.mAppMeta = mReCfgAppMeta;
    camCtrlPreStart.mHalMeta = mReCfgHalMeta;
    camCtrlPreStart.mSensorMode = mSensorParams.mode;
    camCtrlPreStart.mSensorSize.w = mSensorParams.size.w;
    camCtrlPreStart.mSensorSize.h = mSensorParams.size.h;
    camCtrlPreStart.mbIsLagging = getLaunchState() ==
          LAUNCH_STATE::ACTIVE_SENSOR_CFG ? true : false;
    camCtrlPreStart.mbIsRawSwitch = getLaunchState() ==
          LAUNCH_STATE::ACTIVE_SENSOR_STOP ? true : false;
    camCtrlPreStart.mbVhdrFusEnable = frame.mbVhdrFusEnable;
    camCtrlPreStart.mbDolFusEnable = frame.mbDolFusEnable;
    P1_BASIC_LOGI(
      "Cam::%d CamCtrl prestart + frameNo(%d) AppMeta(%d) HalMeta(%d), "
      "SensorMode(%d) SensorSize(%dx%d) LaggingLaunch(%d) RawSwitch(%d)",
      getOpenId(), camCtrlPreStart.mFrameNo, camCtrlPreStart.mAppMeta.count(),
      camCtrlPreStart.mHalMeta.count(), camCtrlPreStart.mSensorMode,
      camCtrlPreStart.mSensorSize.w, camCtrlPreStart.mSensorSize.h,
      camCtrlPreStart.mbIsLagging, camCtrlPreStart.mbIsRawSwitch);
    FUNCTION_TRACE_BEGIN("CamCtrl::prestart");
    mpCamCtrl->prestart(camCtrlPreStart);
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl prestart -", getOpenId());
    mReqCnt.store(mP1Qdepth, std::memory_order_release);
  }

  if (getLaunchState() == LAUNCH_STATE::ACTIVE_DRV_SUSPEND) {
    CamCtrlStart camCtrlStart;
    camCtrlStart.mIsNeedPad = false;
    camCtrlStart.mbP1Only = p1Only;
    P1_BASIC_LOGI("Cam::%d CamCtrl startStream +", getOpenId());
    FUNCTION_TRACE_BEGIN("CamCtrl::startStream");
    ret = mpCamCtrl->startStream(camCtrlStart);
    if (ret != CC_RES_OK) {
      if (ret == CC_RES_INVALID_OPERATION)
        triggerP1db(DB_CC_INVALID_OPERATION);
      else if (ret == CC_RES_START_FAIL)
        triggerP1db(DB_CC_START_FAIL);
      else
        return -EINVAL;
    }
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl startStream -", getOpenId());
  } else if (getLaunchState() == LAUNCH_STATE::ACTIVE_SENSOR_CFG) {
    // camctrl config
    CamCtrlCfg camCtrlCfg;
    camCtrlCfg.mwpNotify = shared_from_this();
    camCtrlCfg.mIsEarlyReply = mIsLowLatency;
    camCtrlCfg.mbEarlyDispatch = mbEarlyDispatch;
    camCtrlCfg.mbInitRequest = true;
    camCtrlCfg.mReCfgHalMeta = mReCfgHalMeta;
    camCtrlCfg.mReCfgFrameNo = frameNo;
    if (camCtrlCfg.mReCfgHalMeta.isEmpty() || camCtrlCfg.mReCfgFrameNo < 0) {
      MY_LOGE("resume with invalid arg: meta count(%d), frameNo(%d)",
              camCtrlCfg.mReCfgHalMeta.count(), camCtrlCfg.mReCfgFrameNo);
      return -EINVAL;
    }
    P1_BASIC_LOGI("Cam::%d CamCtrl config +", getOpenId());
    FUNCTION_TRACE_BEGIN("CamCtrl::config");
    ret = mpCamCtrl->config(camCtrlCfg);
    if (ret != CC_RES_OK) {
      if (ret == CC_RES_INVALID_OPERATION)
        triggerP1db(DB_CC_INVALID_OPERATION);
      else
        return -EINVAL;
    }
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl config - frameNo(%d) HalMeta(%d)",
                  getOpenId(), camCtrlCfg.mReCfgFrameNo,
                  camCtrlCfg.mReCfgHalMeta.count());
    mbHWconfiged.store(MTRUE, std::memory_order_release);
    // camctrl start
    P1_BASIC_LOGI("Cam::%d CamCtrl start +", getOpenId());
    FUNCTION_TRACE_BEGIN("CamCtrl::start");
    ret = mpCamCtrl->start(CamCtrlStart{});
    if (ret != CC_RES_OK) {
      if (ret == CC_RES_INVALID_OPERATION)
        triggerP1db(DB_CC_INVALID_OPERATION);
      else if (ret == CC_RES_START_FAIL)
        triggerP1db(DB_CC_START_FAIL);
      else
        return -EINVAL;
    }
    FUNCTION_TRACE_END();
    P1_BASIC_LOGI("Cam::%d CamCtrl start -", getOpenId());
    // delivermgr not start yet
    mpDeliverMgr->start();
  }

  if (!p1Only)
    mpCamCtrl->waitPeripheralDone();

  // set ACTIVE
  setLaunchState(LAUNCH_STATE::ACTIVE);

  return ret;
}

int32_t P1NodeImp::validStream(ConfigParams const& rParams) {
  FUNCTION_TRACE_NAME("P1-validStream");
  if (unlikely(rParams.pvInAppMeta.empty())) {
    MY_LOGE("in app metadata is null");
    return -EINVAL;
  }

  if (unlikely(rParams.pInHalMeta == nullptr)) {
    MY_LOGE("in hal metadata is null");
    return -EINVAL;
  }

  if (unlikely(rParams.pOutAppMeta == nullptr)) {
    MY_LOGE("out app metadata is null");
    return -EINVAL;
  }

  if (unlikely(rParams.pOutHalMeta == nullptr)) {
    MY_LOGE("out hal metadata is null");
    return -EINVAL;
  }

  if (unlikely(rParams.enableLCS == MTRUE &&
               rParams.pOutImage_lcso == nullptr)) {
    MY_LOGE("LCS enable but no lcso input");
    return -EINVAL;
  }

  if (unlikely(rParams.enableRSS == MTRUE && rParams.pOutImage_me == nullptr)) {
    MY_LOGE("RSS enable but no rsso(me) input");
    return -EINVAL;
  }
  return 0;
}

int32_t P1NodeImp::querySensorStaticInfo() {
  // query sensor static info
  MUINT32 mode = mSensorParams.mode;
  MINT32 openId = getOpenId();
  if (unlikely(!mpHalSensorList)) {
    MY_LOGE("[Cam::%d] HalSensorList == NULL", openId);
    return -1;
  }
  // query bayer order
  mpHalSensorList->querySensorStaticInfo(mSensorDev, &mSensorStaticInfo);
  mStreamCfg->mSensorFormatOrder = mSensorStaticInfo.sensorFormatOrder;
  //
  auto rolling = querySensorRollingShutter(mode);
  mStreamCfg->mNsRolling = rolling;
  return 0;
}

MUINT32 P1NodeImp::querySensorRollingShutter(MUINT32 mode) {
  if (mRollingShutterMap.find(mode) != mRollingShutterMap.end()) {
    return mRollingShutterMap.at(mode);
  }
  MUINT32 rolling = P1_SENSOR_ROLLING_SKEW_UNKNOWN;
  MINT32 openId = getOpenId();
  if (unlikely(mpHalSensor == nullptr)) {
    MY_LOGE("[Cam::%d] HalSensor is NULL", openId);
    return -1;
  }
  // query rolling shutter
  MINT res = mpHalSensor->sendCommand(
      mSensorDev,
      SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER, (MUINTPTR)(&rolling),
      (MUINTPTR)0, (MUINTPTR)(&mode));
  //
  if (res < 0) {
    MY_LOGI(
        "[Cam::%d] mode(%d) SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER"
        " not support",
        openId, mode);
  } else {
    if (rolling == P1_SENSOR_ROLLING_SKEW_UNKNOWN) {
      MY_LOGI(
          "[Cam::%d] mode(%d) SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER"
          " result 0",
          openId, mode);
    } else {
      P1_DETAIL_LOGD(mLogLevel,
                     "[Cam::%d] mode(%d) SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER"
                     " is %d(ns)",
                     openId, mode, rolling);
    }
  }
  mRollingShutterMap.emplace(mode, rolling);
  return rolling;
}

void P1NodeImp::resetGyroMV(bool p1Only) {
  // Reset gyroMV data
  if (!p1Only && mEnableGyroMV) {
    for (const auto& [dma, pProvider] : mGyroMVProviderMap) {
        pProvider->resetGyroMV(mOpenId);
    }
  }
}

bool P1NodeImp::initGyroMV() {
  // create gyroMV/sensordata provider for YUVO_R1 & YUVO_R3 data
  bool result = false;
  if (mStreamCfg->mGlobalImageMap.find(STREAM_IMG::OUT_YUV) !=
      mStreamCfg->mGlobalImageMap.end()) {
    std::vector<uint16_t> vec{NSCam::camsys::p1dma::YUV_R1,
                              NSCam::camsys::p1dma::YUV_R3};
    for (auto& dma : vec) {
      if (mStreamCfg->mPortStreamIdMap.find(dma) !=
          mStreamCfg->mPortStreamIdMap.end()) {
        auto streamId = mStreamCfg->mPortStreamIdMap.at(dma);
        for (const auto& it :
            mStreamCfg->mGlobalImageMap.at(STREAM_IMG::OUT_YUV)) {
          if (it->getStreamId() == streamId) {
            result &= initGyroMV(dma, it->getImgSize());
          }
        }
      }
    }
  }
  return result;
}

bool P1NodeImp::initGyroMV(uint16_t dma, MSize size) {
  char name[256] = {0};
  if (unlikely(0 > snprintf(name, sizeof(name), "GyroMVCalculator-%s",
      camsys::p1dma::getNodeIdName(dma)))) {
    MY_LOGW("GyroMVCalculator snprintf failed");
  }
  mGyroMVProviderMap.emplace(
      dma, NSCam::Utils::GyroMVProvider::createInstance(name));
  //
  NSCam::Utils::GyroMVInitData initData;
  initData.sensorIdx = getOpenId();
  initData.sensorMode = mSensorParams.mode;
  initData.sensor_Width = mSensorParams.size.w;
  initData.sensor_Height = mSensorParams.size.h;
  initData.rrz_crop.s.w = mSensorParams.size.w;
  initData.rrz_crop.s.h = mSensorParams.size.h;
  initData.rrz_crop.p.x = 0;
  initData.rrz_crop.p.y = 0;
  initData.rrz_scale.w = size.w;
  initData.rrz_scale.h = size.h;
  initData.crz_crop_Width = size.w;
  initData.crz_crop_Height = size.h;
  initData.crz_crop_X = 0;
  initData.crz_crop_Y = 0;
  initData.p1Port = dma;
  //
  const auto& pGyroMVProvider = mGyroMVProviderMap.at(dma);
  return (pGyroMVProvider)
      ? pGyroMVProvider->initGyroMV(initData)
      : false;
}

int32_t P1NodeImp::setupJobber(std::shared_ptr<FrameJob>& job,
                            Frame& frame,
                            std::shared_ptr<ICamCtrlJobber>& spJobber,
                            bool isInitReq,
                            std::ostringstream* pOss) {
  {
    auto spJob = std::make_shared<CamCtrlJob>(job->mQid);
    if (unlikely(spJob == nullptr)) {
      MY_LOGE("CamCtrlJob is nullptr");
      return -EINVAL;
    }
    {
      spJob->mFrameSet = job->mvFrameSet;   // copy
      spJob->mvFilePath = job->mvFilePath;  // copy
      spJob->mFrameSyncMaster = frame.mbIsMaster;
      if (pOss)
        (*pOss) << " FS Master:" << frame.mbIsMaster;
      if (frame.mSeamlessSwitchSensorMode != -1) {
        spJob->mTargetSensorSize = job->mTargetSensorSize;
        spJob->mSensorPattern = job->mSensorPattern;
        spJob->mbAbandonMode = job->mbAbandonMode;
        spJob->mbSwStandby = job->mbSwStandby;
        spJob->mSeamlessSwitchSensorMode = frame.mSeamlessSwitchSensorMode;
      }
      spJob->mClearCache = job->mClearCache;
      if (frame.mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_ON ||
          frame.mSensorStatus == MTK_P1_SENSOR_STATUS_STREAMING ||
          frame.mLowFpsMode == MTK_MULTICAM_LOW_FPS_TRANSISTION_LOW_TO_HIGH) {
        spJob->mbRestreaming = true;
        spJob->mbRawSwitchOn = frame.mbRawSwitchFrame;
      } else if (frame.mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY ||
                 frame.mSensorStatus == MTK_P1_SENSOR_STATUS_HW_STANDBY_KICK) {
        spJob->mbSuspend = true;
      } else if (frame.mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_OFF ||
             frame.mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT) {
        spJob->mbRawSwitchOff = true;
      }
      if (pOss) {
        (*pOss) << " Restreaming:" << spJob->mbRestreaming
                << " Suspend:" << spJob->mbSuspend
                << " Raw Switch On:" << spJob->mbRawSwitchOn
                << " Raw Switch Off:" << spJob->mbRawSwitchOff;
      }
      P1_DETAIL_LOGD(mLogLevel, "[Cam::%d] F:%d LowLatency(%d)", getOpenId(),
                 frame.Id(), frame.mIsLowLatency);
      if (frame.mIsLowLatency) {
        spJob->mSyncId = frame.mSyncId;
        if (pOss)
          (*pOss) << " SyncId:" << frame.mSyncId;
      }
      if (mbApuDirectCouple) {
        spJob->mOptApuTokenId = frame.mApuTokenId;
        if (pOss) {
          (*pOss) << " ApuTokenId:" << frame.mApuTokenId;
        }
      }
      spJob->mValidExpNum = frame.mValidExpNum;
      spJob->mOdtValidExpNum = frame.mOdtValidExpNum;
      spJob->mbEarlyDispatch = frame.mbEarlyDispatch;
      spJob->mbVhdrFusEnable = frame.mbVhdrFusEnable;
      spJob->mbDolFusEnable = frame.mbDolFusEnable;
      if (frame.mvSensorExp.size()) {
        if (frame.mvSensorExp[0] == TuningUtils::eSensorExp::kSHTEXP) {
          spJob->mVhdrExpOrder = MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_SHORT;
        } else if (frame.mvSensorExp[0] == TuningUtils::eSensorExp::kNOREXP) {
          spJob->mVhdrExpOrder = MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL;
        }
      }
      spJob->mSensorId = getOpenId();
      spJob->mZoomRatio = frame.mZoomRatio;
      if (frame.mopProlongFrameLength.has_value()) {
        spJob->mopProlongFrameLength = *frame.mopProlongFrameLength;
      }
      if (frame.mPreDummyCount > 0) {
        spJob->mPreDummyCount = frame.mPreDummyCount;
        spJob->mbPreDummyProlongFrameLength =
          frame.mbPreDummyProlongFrameLength;
      }
      if (frame.mSelector != -1) {
        spJob->mSelector = frame.mSelector;
      }
      if (frame.mbIsTestPatternMode) {
        spJob->mbIsTestPatternMode = true;
      }
      // create p1reg vector
      auto ins = INdd::getInstance();
      if (ins && ins->is_enable_ndd()) {
        auto vhdrType = TYPE_NONE;
        if (frame.mHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
          vhdrType = TYPE_VHDR_OFF;
        } else if (frame.mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER) {
          if (frame.mbDolFusEnable) {
            vhdrType = TYPE_STAGGER;
          } else {
            vhdrType = TYPE_FUS_OFF;
          }
        } else if (frame.mHdrHalMode &
          MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
          vhdrType = TYPE_MSTREAM;
        } else if (frame.mHdrHalMode &
          MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT) {
          vhdrType = TYPE_DCG_SENSOR_MERGE_12BIT;
        } else if (frame.mHdrHalMode &
          MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT) {
          vhdrType = TYPE_DCG_SENSOR_MERGE_14BIT;
        } else if (frame.mHdrHalMode &
          MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE) {
          vhdrType = TYPE_DCG_AP_MERGE;
        } else if (frame.mHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF) {
          vhdrType = TYPE_LBMF;
        }
        spJob->mopP1Reg = std::make_optional<std::vector<unsigned char>>();
        if (pOss && spJob->mopP1Reg)
          (*pOss) << " P1RegDump";
        spJob->mValidExpNum = frame.mValidExpNum;
        spJob->mMaxVhdrExpNum = mMaxVhdrExpNum;
        spJob->mVhdrType = vhdrType;
        spJob->mvExp = frame.mvSensorExp;
        spJob->mvBufferIdx = frame.mvSensorBufferIdx;
        spJob->mESensorId =
          static_cast<NSCam::TuningUtils::eSensorId>(getOpenId());
        spJob->mCellNum = getNCellNum(job->mSensorMode);
        spJob->mIsRgbwDual = (mRGBWOutputMode == MTK_SENSOR_RGBW_DUAL);
      }
      job->mvMetaSet.reserve(job->mpJobInfo.size());
      for (auto& frame_info : job->mpJobInfo) {
        if (likely(frame_info != nullptr)) {
          auto isOutImgStreamExist = [&](void) -> bool {
            auto& imgList = frame_info->getImgList();
            for (auto& imgTag : imgList) {
              if (imgTag < STREAM_IMG::OUT_START)
                continue;
              auto& vStream = frame_info->getStreamInfo(imgTag);
              if (!vStream.empty())
                return true;
            }
            return false;
          };
          if (!isOutImgStreamExist() && frame.mbIsMaster) {
            MY_LOGE("Cam::%d master without out-img-stream", getOpenId());
            triggerP1db(DB_MW_MASTER_WITHOUT_OUT_IMG_STREAM);
          }
          mtk::hal3a::v1_0::mtk_hal3a_metaset metaSet;
          job->mvMetaSet.push_back(metaSet);
          auto appMeta =
              frame_info->getMetaInfo(STREAM_META::IN_APP)
                  .getMeta();
          auto halMeta =
              frame_info->getMetaInfo(STREAM_META::IN_HAL)
                  .getMeta();
          auto& item = job->mvMetaSet.back();
          item.appMeta = *appMeta;
          // update sensor Mode to input hal meta for scenario recorder
          IMetadata meta;
          {
            meta = *halMeta;
            IMetadata::IEntry entry(MTK_P1NODE_SENSOR_MODE);
            entry.push_back(job->mSensorMode, Type2Type<MINT32>());
            meta.update(MTK_P1NODE_SENSOR_MODE, entry);
          }
          item.halMeta = meta;
          if (isInitReq) {
            // inform init request to 3A
            item.skip_exposure_setting = true;
          }
          spJob->mMetaSet.push_back(&item);
          if (pOss) {
            std::ios::fmtflags flags(pOss->flags());
            (*pOss) << ",Meta(App:" << item.appMeta.count()
                    << ",Hal:" << item.halMeta.count() << ") ImgId:";
            if (!isInitReq) {
              auto& imgList = frame_info->getImgList();
              for (auto& imgTag : imgList) {
                auto& vStream = frame_info->getStreamInfo(imgTag);
                for (auto& s : vStream) {
                  (*pOss) << std::hex << std::showbase << s.getStreamId()
                          << "(U:" << s.getStreamUseCase() << ") ";
                }
              }
            }
            pOss->flags(flags);
          }
          if (isInitReq || job->mbAbandonMode) {
            hardwareOps_enque(frame_info, job);
            frame.setupInfoSet(spJob, pOss);
          }
        }
      }
    }
    spJobber->assign(spJob);
  }
  if (unlikely(spJobber == nullptr)) {
    MY_LOGE("spJobber is nullptr");
    return -EINVAL;
  }

  if (!spJobber->isEmpty()) {
    std::string str_name("P1node");
    std::shared_ptr<CamCtrlJob> job = spJobber->acquireJobLock(str_name);
    if (job != nullptr) {
      P1_DETAIL_LOGD(mLogLevel, "JOB ID : %d, %s", job->mQid,
                     spJobber->getUser().c_str());
    }
    spJobber->releaseJobUnlock(job);
  }
  return 0;
}

int32_t P1NodeImp::check_config(ConfigParams const& rParams) {
  P1_S_CAM_D();
  FUNCTION_TRACE_NAME("P1-check_config");
  //
  if (validStream(rParams) != 0) {
    return -EINVAL;
  }
  //
  {
    std::lock_guard<std::mutex> _l(mConfigRWLock);
    mStreamCfg = std::make_shared<GlobalStreamConfiguration>();
    mStreamCfg->mOpenId = getOpenId();
    mStreamCfg->mLogLevel = mLogLevel;
    // sensor deivce id
    // mVirtualOpenId = rParams.openId;
    //
    auto setupMetaStream = [this](const std::shared_ptr<IMetaStreamInfo>& pInfo,
                                  STREAM_META mId) -> void {
      if (pInfo == nullptr)
        return;
      mStreamCfg->mStreamIdMetaMap.emplace(pInfo->getStreamId(), mId);
      mStreamCfg->mGlobalMetaMap.emplace(mId, pInfo);
    };
    auto setupMetaStreamVec =
        [this](const std::vector<std::shared_ptr<IMetaStreamInfo>>& vIn,
               STREAM_META mId) -> void {
      if (vIn.empty())
        return;
      for (auto& pInfo : vIn) {
        mStreamCfg->mStreamIdMetaMap.emplace(pInfo->getStreamId(), mId);
        mStreamCfg->mGlobalMetaMap.emplace(mId, pInfo);
      }
    };

    auto setupImageStream = [this](
                                const std::shared_ptr<IImageStreamInfo>& pInfo,
                                STREAM_IMG mId) -> void {
      if (pInfo == nullptr)
        return;
      mStreamCfg->mStreamIdImgMap.emplace(pInfo->getStreamId(), mId);
      std::vector<std::shared_ptr<P1ImageStreamInfo>> vInfo;
      std::shared_ptr<P1ImageStreamInfo> info =
          std::make_shared<P1ImageStreamInfo>(pInfo, mId);
      vInfo.push_back(info);
      mStreamCfg->mGlobalImageMap.emplace(mId, vInfo);
      if (auto p1dma = StreamIdUtils::getP1DMAPort(pInfo->getStreamId());
          p1dma != 0) {
        mNodeIds |= static_cast<uint64_t>(1u) <<
          NSCam::camsys::p1dma::mapStreamPort(p1dma);
      }
    };

    auto setupImageStreamVec =
        [this](const std::vector<std::shared_ptr<IImageStreamInfo>>& vIn,
               STREAM_IMG mId) -> void {
      if (vIn.empty())
        return;
      std::vector<std::shared_ptr<P1ImageStreamInfo>> vInfo;
      for (auto& pInfo : vIn) {
        mStreamCfg->mStreamIdImgMap.emplace(pInfo->getStreamId(), mId);
        std::shared_ptr<P1ImageStreamInfo> info =
            std::make_shared<P1ImageStreamInfo>(pInfo, mId);
        vInfo.push_back(info);
        if (auto p1dma = StreamIdUtils::getP1DMAPort(pInfo->getStreamId());
            p1dma != 0) {
          mNodeIds |= static_cast<uint64_t>(1u) <<
            NSCam::camsys::p1dma::mapStreamPort(p1dma);
        }
      }
      mStreamCfg->mGlobalImageMap.emplace(mId, vInfo);
    };

    auto setupImageStreamMap =
        [this](const std::unordered_map<uint16_t,
                                        std::shared_ptr<IImageStreamInfo>>& vIn,
               STREAM_IMG mId) -> void {
      if (vIn.empty())
        return;
      std::vector<std::shared_ptr<P1ImageStreamInfo>> vInfo;
      for (auto& pInfo : vIn) {
        auto streamId = pInfo.second->getStreamId();
        mStreamCfg->mPortStreamIdMap[pInfo.first] = streamId;
        mStreamCfg->mStreamIdImgMap.emplace(streamId, mId);
        std::shared_ptr<P1ImageStreamInfo> info =
            std::make_shared<P1ImageStreamInfo>(pInfo.second, mId);
        vInfo.push_back(info);
        if (auto p1dma = StreamIdUtils::getP1DMAPort(streamId);
            p1dma != 0) {
          mNodeIds |= static_cast<uint64_t>(1u) <<
            NSCam::camsys::p1dma::mapStreamPort(p1dma);
        }
      }
      mStreamCfg->mGlobalImageMap.emplace(mId, vInfo);
    };

    mStreamCfg->mImgDumpEn = mDumpEn;
    mStreamCfg->mDumpCropEn = mDumpCropEn;
    mStreamCfg->mFakeTsEn = mFakeTsEn;
    mStreamCfg->mDebugScanLineMask = mDebugScanLineMask;
    mStreamCfg->mpDebugScanLine = mpDebugScanLine;

    setupMetaStreamVec(rParams.pvInAppMeta, STREAM_META::IN_APP);
    setupMetaStream(rParams.pInHalMeta, STREAM_META::IN_HAL);
    setupMetaStream(rParams.pOutAppMeta, STREAM_META::OUT_APP);
    setupMetaStream(rParams.pOutHalMeta, STREAM_META::OUT_HAL);
    setupMetaStream(rParams.pOutEarlyHalMeta, STREAM_META::OUT_EARLY_HAL);
    if (rParams.pOutEarlyHalMeta == nullptr) {
      MY_LOGD("pOutEarlyHalMeta is nullptr");
      mbEarlyDispatch = false;
    }
    //
    setupImageStream(rParams.pInImage_yuv, STREAM_IMG::IN_YUV);
    setupImageStream(rParams.pInImage_opaque, STREAM_IMG::IN_OPAQUE);
    setupImageStream(rParams.pOutImage_opaque, STREAM_IMG::OUT_OPAQUE);
    setupImageStream(rParams.pOutImage_lcso, STREAM_IMG::OUT_LCS);
    setupImageStream(rParams.pOutImage_me, STREAM_IMG::OUT_ME);
    setupImageStream(rParams.pOutImage_drzb2n, STREAM_IMG::OUT_DRZB2N);
    // seamless
    mbNormalSeamlessConfig = rParams.isSeamlessSwitchNeeded;
    setupImageStreamVec(rParams.pvOutImage_full_seamless_HAL,
        STREAM_IMG::OUT_FULL_SEAMLESS);
    setupImageStreamVec(rParams.pvOutImage_camsv, STREAM_IMG::OUT_CAMSV);
    //
    setupImageStreamVec(rParams.pvOutImage_full_raw, STREAM_IMG::OUT_FULL_RAW);
    setupImageStreamMap(rParams.pOutImage_yuv_map, STREAM_IMG::OUT_YUV);
    //
    setupImageStreamVec(rParams.pvOutImage_camsv_qbin_raw,
        STREAM_IMG::OUT_CAMSV_QBIN_RAW);
    //
    mBurstNum = std::max(static_cast<int>(rParams.burstNum), 1);
    //
    mBatchNum = std::max(static_cast<int>(rParams.batchNum), 1);
    //
    mCfgAppMeta.clear();
    if (rParams.cfgAppMeta.count() > 0) {
      mCfgAppMeta = rParams.cfgAppMeta;
    }
    if (MINT32 lowLatencyMode;
        tryGetMetadata(&mCfgAppMeta, MTK_LOW_LATENCY_FEATURE_LOW_LATENCY_MODE,
                       lowLatencyMode) &&
        lowLatencyMode ==
            MTK_LOW_LATENCY_FEATURE_AVAILABLE_LOW_LATENCY_MODE_ON) {
      mIsLowLatency = MTRUE;
    }
    if (int32_t apuDirectCoupleHint;
        tryGetMetadata(&mCfgAppMeta, MTK_HALCORE_APU_DIRECT_COUPLE_HINT,
                       apuDirectCoupleHint) &&
        apuDirectCoupleHint == 1) {
      mbApuDirectCouple = true;
    }
    if (uint8_t enableResult;
        tryGetMetadata(&mCfgAppMeta, MTK_HALCORE_ENABLE_ADDITIONAL_CROP_RESULT,
                       enableResult) &&
        enableResult == 1) {
      mbNeedCallbackCustomResult = true;
    }
    if (uint8_t enableResult;
        tryGetMetadata(&mCfgAppMeta, MTK_HALCORE_ENABLE_P1_DROP_FRAME_DETECTION,
                       enableResult) &&
        enableResult == 1) {
      mbNeedDropFrameDetection = true;
      const IMetadata::IEntry& entry =
          mCfgAppMeta.entryFor(MTK_CONTROL_AE_TARGET_FPS_RANGE);
      if (entry.isEmpty()) {
        MY_LOGW("no MTK_CONTROL_AE_TARGET_FPS_RANGE");
      } else {
        mMinAeTargetFps = entry.itemAt(0, Type2Type<MINT32>());
      }
    }
    if (MINT32 externalIspMode;
        tryGetMetadata(&mCfgAppMeta, MTK_EXTERNAL_ISP_MODE,
                       externalIspMode) &&
        externalIspMode == MTK_EXTERNAL_ISP_ON) {
      mIsExternalIsp = MTRUE;
    }
    mCfgHalMeta.clear();
    if (rParams.cfgHalMeta.count() > 0) {
      mCfgHalMeta = rParams.cfgHalMeta;
    }
    if (int32_t preSensorId;
        tryGetMetadata(&mCfgHalMeta, MTK_MULTI_CAM_SYNC2A_PREVIOUS_MASTER,
        preSensorId) && preSensorId >= 0) {
      mIsNeed3ASync = true;
    }
    if (!tryGetMetadata<MINT32>(&mCfgHalMeta, MTK_SENSOR_RGBW_MODE,
        mRGBWOutputMode)) {
      P1_DETAIL_LOGD(mLogLevel,
          "cannot get MTK_SENSOR_RGBW_MODE, it's a normal sensor");
    }
    if (!tryGetMetadata<MINT32>(&mCfgAppMeta, MTK_MULTI_CAM_FEATURE_MODE,
        mMulticamMode)) {
      P1_DETAIL_LOGD(mLogLevel,
          "cannot get MTK_MULTI_CAM_FEATURE_MODE");
    }
    if (MINT32 sensorCrcResultMode;
        tryGetMetadata(&mCfgAppMeta, MTK_SENSOR_FEATURE_CRC_RESULT_MODE,
                       sensorCrcResultMode) &&
        sensorCrcResultMode == MTK_SENSOR_FEATURE_CRC_RESULT_ON) {
      mCrcResultEnable = true;
    }
    //
    mSensorParams = rParams.sensorParams;
    mStreamCfg->mSensorParams = mSensorParams;
    //
    mEnableSecure = rParams.enableSecurity;
    mEnableCaptureFlow = rParams.enableCaptureFlow;
    mSecType = rParams.secType;
    mSecStatusHeap = rParams.statusSecHeap;
    //
    mEnableLCSO = rParams.enableLCS;
    mEnableRSSO = rParams.enableRSS;
    mEnableFSC = rParams.enableFSC;
    //
    mEnableGyroMV = rParams.bEnableGyroMV;
    mbNeedMultiGyroMV = rParams.bNeedMultiGyroMV;
    mGyroMVCalSize = rParams.gyroMVCalSize;
    switch (rParams.oisMode) {
      case MTK_EIS_FEATURE_SOIS_WIDE:
      {
        mOisType = Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
        mEnableOis = true;
        break;
      }
      case MTK_EIS_FEATURE_SOIS_ULTRA_WIDE:
      {
        mOisType = Utils::SENSOR_TYPE_SOIS_ULTRA_WIDE_DATA;
        mEnableOis = true;
        break;
      }
      case MTK_EIS_FEATURE_SOIS_TELE:
      {
        mOisType = Utils::SENSOR_TYPE_SOIS_TELE_DATA;
        mEnableOis = true;
        break;
      }
      case MTK_EIS_FEATURE_SOIS_ULTRA_TELE:
      {
        mOisType = Utils::SENSOR_TYPE_SOIS_ULTRA_TELE_DATA;
        mEnableOis = true;
        break;
      }
      default:
      {
        mEnableOis = false;
        break;
      }
    }
    mbLockOis = rParams.lockOis;
    //
    mInitReqSet = rParams.initRequest;
    if (rParams.enableCaptureFlow) {
      MUINT8 aemode = MTK_CONTROL_AE_MODE_ON;
      if (tryGetMetadata(&mCfgAppMeta, MTK_CONTROL_AE_MODE, aemode)) {
        if (aemode == MTK_CONTROL_AE_MODE_OFF) {
          // 4cell && manual mode cannot use initial request
          MY_LOGD("manual request reset mInitReqSet");
          mInitReqSet = 0;
        }
      }
    }
#if 1  // [TEMP_TEST]
    int32_t cc_mode = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.camctrl.cc_mode", 0);
    if (cc_mode == 3)
      mInitReqSet = 0x1FFFFFFF;
    MY_LOGI("[TEMP_TEST][Offline] cc_mode:%d mBurstNum:%d mInitReqSet(%d=0x%X)",
            cc_mode, mBurstNum, mInitReqSet, mInitReqSet);
#endif
    mInitReqNum =
        mInitReqSet *
        mBurstNum;  // the InitReq setting will re-assign as re-configure
    //
    mTimestampSrc = rParams.timeStampSrc;
    mspResConCtrl = rParams.pResourceConcurrency;
    if (mspResConCtrl != NULL) {
      mResConClient = IResourceConcurrency::CLIENT_HANDLER_NULL;
      mIsResConGot = MFALSE;
    }
    mLaggingLaunch = rParams.laggingLaunch;
    //
    mMaxVhdrExpNum = rParams.maxExpNum;
    bool enableSensorProvider = true;
    IMetadata::IEntry aovModeEntry =
      mCfgAppMeta.entryFor(MTK_AOVSERVICE_FEATURE_AOV_MODE);
    if (!aovModeEntry.isEmpty() &&
        aovModeEntry.itemAt(0, Type2Type<MINT32>()) ==
        MTK_AOVSERVICE_FEATURE_AOV_ON) {
      mEnableAOV = true;
      enableSensorProvider = false;
      mEnableOis = false;
    }
    // create sensor provider except AOV mode
    {
      if (enableSensorProvider && mpSensorDataProvider == nullptr) {
        mpSensorDataProvider =
            Utils::SensorProvider::createInstance("P1node-SenData");
        if (mpSensorDataProvider != nullptr) {
          // enable gyro sensor
          MUINT32 interval = 2;
          if (mpSensorDataProvider->enableSensor(Utils::SENSOR_TYPE_GYRO,
              interval)) {
            P1_DETAIL_LOGD(mLogLevel,
                "enable gyro sensor with interval(%d) success", interval);
          } else {
            MY_LOGE("enable gyro sensor fail");
          }
        }
      }
    }

    querySensorStaticInfo();
    if (mMaxVhdrExpNum > 1) {
      if (!tryGetMetadata(&mCfgHalMeta, MTK_HDR_FEATURE_HDR_HAL_MODE,
        mCfgHdrHalMode)) {
        MY_LOGE("cannot get HDR HAL MODE");
      }
      if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER) {
        MINT32 dolFus = MTK_FEATURE_DOL_FUS_ENABLE;
        if (tryGetMetadata(&mCfgHalMeta, MTK_FEATURE_DOL_FUS, dolFus)) {
          // DOL_FUS_DISABLE means multiple exposure with fusion off
          // default setting is multiple exposure with fusion on
          if (dolFus == MTK_FEATURE_DOL_FUS_DISABLE) {
            mbDolFusEnable = false;
          }
        }
      }
      if (!tryGetMetadata(&mCfgHalMeta, MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
                         mCfgValidExpNum)) {
        MY_LOGE("cannot get VALID EXPOSURE NUM");
      }
      // VHDR ODT will fix exposure amount at max
      if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE) {
        mbVhdrFusEnable = false;
      }
      mLastHdrHalMode = mCfgHdrHalMode;
      // store CamsysConfigParams from config hal meta as max amount value
      using camsys::camcoordinator::CamsysConfigParams;
      CamsysConfigParams configParams;
      auto e = mCfgHalMeta.entryFor(MTK_P1NODE_CAM_SCEN);
      if (e.count() > 0) {
        IMetadata::Memory&& item1 =
            e.itemAt(0, Type2Type<IMetadata::Memory>());
        //
        auto pCamsysConfigParams = reinterpret_cast<CamsysConfigParams*>(
                                item1.editArray());
        [[maybe_unused]] auto rCfg =
          memcpy(&configParams,
                  reinterpret_cast<MUINT8*>(pCamsysConfigParams),
                  sizeof(CamsysConfigParams));
        mVhdrOdtCamsysConfigParamsMap.emplace(mCfgHdrHalMode, configParams);
      } else {
        MY_LOGE("cannot get CamsysConfigParams");
      }
    }
    mExposureBase = rParams.exposureBase;
    mIsYuvSensor = rParams.bEnableYuvSensor;
    //
    mAisegParams = rParams.aisegParams;
  }
  //
  config_dump();
  return 0;
}

MVOID
P1NodeImp::config_dump() {
  P1_S_CAM_D();
  std::ostringstream stringStream;
  {
    stringStream << "Cam::" << getOpenId() << " devId:" << mVirtualOpenId << ","
                 << "Order:" << mStreamCfg->mSensorFormatOrder << ",";
    stringStream << "activeArray:(" << mActiveArray.p.x << ","
                 << mActiveArray.p.y << "," << mActiveArray.s.w << "x"
                 << mActiveArray.s.h << "),";
    stringStream << "timeStampSrc:" << static_cast<MINT32>(mTimestampSrc);
    stringStream << ",S(" << mSensorParams.mode << "," << mSensorParams.fps
                 << "," << mSensorParams.pixelMode << ","
                 << mSensorParams.size.w << "x" << mSensorParams.size.h << "),";
    stringStream << "Initial:" << mInitReqSet << "," << mInitReqNum << ",";
    stringStream << "fastCap:" << mEnableCaptureFlow << ",";
    stringStream << "BurstNum:" << static_cast<MINT32>(mBurstNum) << ","
                 << "BatchNum:" << static_cast<MINT32>(mBatchNum) << ",";
    stringStream << "FSC:" << static_cast<MINT32>(mEnableFSC) << ",";
    stringStream << "GYRO:" << static_cast<MINT32>(mEnableGyroMV) << ","
                 << "GyroCalSz:" << mGyroMVCalSize.w << "x" << mGyroMVCalSize.h
                 << ",NeedMutiGyro:" << static_cast<MINT32>(mbNeedMultiGyroMV)
                 << ",OIS:" << static_cast<MINT32>(mEnableOis) << ",";
    if (mEnableOis) {
      stringStream << "OisType:" << static_cast<MINT32>(mOisType) << ","
                   << "LockOis:" << static_cast<MINT32>(mbLockOis) << ",";
    }
    stringStream << "AOV:" << static_cast<MINT32>(mEnableAOV) << ",";
    stringStream << "LaggingLaunch:" << mLaggingLaunch << ",";
    stringStream << "MaxVhdrExpNum:" << static_cast<MINT32>(mMaxVhdrExpNum)
                 << ",";
    stringStream << "CfgValidExpNum:" << static_cast<MINT32>(mCfgValidExpNum)
                 << ",";
    if (mMaxVhdrExpNum > 1) {
      stringStream << "ExposureBase:" << static_cast<MINT32>(mExposureBase)
                   << ",";
      stringStream << "HdrMode:";
      if (mCfgHdrHalMode == MTK_HDR_FEATURE_HDR_HAL_MODE_OFF) {
        stringStream << "OFF,";
      } else if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER) {
        stringStream << "Stagger," << "DolFusEnable:"
                     << static_cast<MINT32>(mbDolFusEnable)
                     << ",";
      } else if (mCfgHdrHalMode &
        MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW) {
        stringStream << "Mstream,";
      } else if (mCfgHdrHalMode &
        MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE) {
        stringStream << "DCG Sen," << "VhdrFusEnable:"
                     << static_cast<MINT32>(mbVhdrFusEnable)
                     << ",";
      } else if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE) {
        stringStream << "DCG Ap,";
      } else if (mCfgHdrHalMode & MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF) {
        stringStream << "LBMF,";
      }
    }
    stringStream << "LowLatency:" << mIsLowLatency << ",";
    stringStream << "EarlyDispatch:" << mbEarlyDispatch << ",";
    stringStream << "Seamless:" << mbNormalSeamlessConfig << ",";
    stringStream << "OfflineSync:" << mIsNeed3ASync << ",";
    stringStream << "YuvSensor:" << mIsYuvSensor << ",";
    stringStream << "ExternalIsp:" << mIsExternalIsp << ",";
    stringStream << "RGBWDualMode:" << mRGBWOutputMode << ",";
    if (mIsExternalIsp) {
      stringStream << "IsExternalIspSupported:"
        << external::IExternalIsp::isExternalIspSupported() << ",";
    }
    stringStream << "[IMG]:";
    auto delim = "";
    for (const auto& item : mStreamCfg->mGlobalImageMap) {
      for (const auto& streamInfo : item.second) {
        stringStream << delim
                     << TO_STREAM_IMG_STR(item.first) << ":" << std::hex
                     << streamInfo->getStreamId() << "," << std::dec
                     << streamInfo->getImgSize().w << "x"
                     << streamInfo->getImgSize().h << ",Format:" << std::hex
                     << streamInfo->getImgFormat() << ",UseCase:"
                     << streamInfo->getStreamUseCase();
        delim = " ,";
      }
    }
  }
  auto str = stringStream.str();
  P1_BASIC_LOGI("%s", str.c_str());
}

MVOID
P1NodeImp::queueThread() {
  // (1) set name
  [[maybe_unused]] auto rSetName =
    ::prctl(PR_SET_NAME, "P1::QUETHREAD", 0, 0, 0);
  struct sched_param sched_p;
  [[maybe_unused]] auto rGetParam = ::sched_getparam(0, &sched_p);
  // (2) set policy/priority
  int policy = SCHED_RR;
  int priority = ::sched_get_priority_min(SCHED_RR);
  //  set
  sched_p.sched_priority = priority;  //  Real-time priority.
  int ret = ::sched_setscheduler(0, policy, &sched_p);
  if (ret < 0)
    MY_LOGE("sched_setscheduler fail errno(%s)", strerror(errno));
  P1_BASIC_LOGI(
    "tid(%d), policy(%d), priority(%d)", ::gettid(), policy, priority);
  mtkcam_perfctrl_set_affinity();
  P1_BASIC_LOGI("Cam::%d queue thread run", getOpenId());

  std::unique_lock<std::mutex> _l(mQueLock);
  while (1) {
    mQuecv.wait(_l, [&]{return !mFrameQ.empty() || mIsQuit;});
    if (!mFrameQ.empty()) {
      auto frame = mFrameQ.front();
      if (getLaunchState() == LAUNCH_STATE::INACTIVE) {
        P1_BASIC_LOGI("HW start +++");
        auto err = hardwareOps_start(frame->mpFrame->getFrameNo(), true);
        if (err != 0) {
          MY_LOGE("Config Param - HW start fail (%d)", err);
          return;
        }
        mReqCnt.store(mP1Qdepth, std::memory_order_release);
        P1_BASIC_LOGI("HW start ---");
      }
      if (frame->mStreamingMode == MTK_MULTICAM_SENSOR_STREAMING_ON) {
        // wait raw switch off done
        std::unique_lock<std::mutex> _sl(mSwitchLock);
        P1_BASIC_LOGI("Cam::%d wait for switch +++", getOpenId());
        mSwitchcv.wait(_sl, [this]{return mReadySwitch;});
        P1_BASIC_LOGI("Cam::%d wait for switch ---", getOpenId());
      }
      frame->handleAction(true, true);
      mFrameQ.erase(mFrameQ.begin());
      // Notify queue/flush thread frameQ is erased.
      mQuecv.notify_all();
    } else {
      break;
    }
  }
}

int32_t P1NodeImp::hardwareOps_deque(std::shared_ptr<ICamCtrlJobber>& jobber) {
  FUNCTION_TRACE_F_BEGIN("Cam::%d@P1-hardwareOps_deque|REQ:%d",
      getOpenId(), jobber->id());
  {
    // std::lock_guard<std::mutex> l(mHwLock);
    int32_t ret = 0;
    // reference
    std::shared_ptr<Frame> frame = nullptr;
    { frame = mInFlightMgr->findFrame(jobber->id()); }
    if (frame == nullptr)
      return -EINVAL;
    if (frame && !jobber->isEmpty()) {
      std::string str_name("P1node");
      std::shared_ptr<CamCtrlJob> job = jobber->acquireJobLock(str_name);
      if (job != nullptr) {
        P1_DETAIL_LOGD(mLogLevel, "JOB ID : %d, %s", job->mQid,
                       jobber->getUser().c_str());
      } else {
        MY_LOGE("deque null job from camCtrl");
        return -EINVAL;
      }

      if (job->mStatus != camsys::camctrl::CamCtrlJob::JOB_NO_ERROR) {
        frame->switchToDrop();  // drop
        jobber->releaseJobUnlock(job);
      } else {
        frame->updateFrameJob(job);
        jobber->releaseJobUnlock(job);
        // updateMetadata and validate the debug buffer
        {
          std::unique_lock<std::mutex> l(frame->mQueLock);
          if (frame->mbEarlyDispatch) {
            while (!frame->mCv_deq.wait_for(l, std::chrono::milliseconds(5000),
                    [&] { return frame->mbReadyDeque; })) {
              MY_LOGW("Cam::%d, Wait for id (%d) dispatch++",
                      getOpenId(), frame->Id()); }
          }
          ret = frame->handleAction();
        }
        if (unlikely(ret != 0)) {
          MY_LOGE("update Meta failed! Frame(%d)", jobber->id());
          return -EINVAL;
        }
        int64_t timestamp =
        (frame->mpFrameJob) ? frame->mpFrameJob->timestamp_mono : 0;
        FUNCTION_TRACE_F_BEGIN("Cam:%d:IspP1:deq|timestamp(ns):%" PRId64
                          " duration(ns):%" PRId64 " frame:%d master:%d",
                          getOpenId(), timestamp,
                          getNanosecondsByClockId(CLOCK_MONOTONIC) - timestamp,
                              jobber->id(), frame->mbIsMaster)
        FUNCTION_TRACE_F_END()
      }
      P1_DETAIL_LOGD(mLogLevel, "[Cam::%d] F:%d, R:%d", getOpenId(),
                 frame->mpFrame->getFrameNo(), frame->mpFrame->getRequestNo());
    }
  }
  FUNCTION_TRACE_F_END()

  return 0;
}

int32_t P1NodeImp::releaseFrame(std::shared_ptr<Frame>& frame) {
  FUNCTION_TRACE_NAME("P1-releaseFrame");
  if (!frame) {
    MY_LOGE("null frame");
    return -EINVAL;
  }
  frame->handleAction();  // mark stream status
  return 0;
}

MVOID
P1NodeImp::dispatch(const std::shared_ptr<IPipelineFrame>& pFrame) {
  FUNCTION_TRACE_F_BEGIN("Dispatch Frame : %d", pFrame->getFrameNo())
  P1_DETAIL_LOGD(mLogLevel, "[Cam::%d][P1::OUT] #%d F:%d, R:%d", getOpenId(),
                 getLogSerial(LOG_TYPE::OUT), pFrame->getFrameNo(),
                 pFrame->getRequestNo());
  onDispatchFrame(pFrame);
  FUNCTION_TRACE_F_END()
}

void P1NodeImp::enableAndLockOisSensor(const bool& isNeedLock) {
  MY_LOGD("+++");
  if (mEnableOis) {
    if (unlikely(!mpSensorDataProvider)) {
      MY_LOGE("mpSensorDataProvider is null");
    } else {
      FUNCTION_TRACE_BEGIN("P1-enableAndLockOisSensor");
      MUINT32 interval = 1;
      if (mpSensorDataProvider->enableSensor(mOisType, interval)) {
        P1_DETAIL_LOGD(mLogLevel,
              "Enable ois sensor with interval(%d) success", interval);
      } else {
        MY_LOGE("enable ois sensor fail");
      }
      if (mbLockOis && isNeedLock) {
        mpSensorDataProvider->lockOisAsync(mOisType, true);
      }
      FUNCTION_TRACE_END();
    }
  }
  MY_LOGD("---");
}

void P1NodeImp::disableOisSensor() {
  MY_LOGD("+++");
  if (mEnableOis) {
    if (unlikely(!mpSensorDataProvider)) {
      MY_LOGE("mpSensorDataProvider is null");
    } else {
      FUNCTION_TRACE_F_BEGIN("Cam::%d@P1-disableOisSensor", getOpenId());
      mpSensorDataProvider->disableSensor(mOisType);
      FUNCTION_TRACE_F_END();
    }
  }
  MY_LOGD("---");
}

void P1NodeImp::getActive2SensorTransformMatrix(
  uint32_t sensorMode, NSCamHW::HwMatrix& mat) {
  auto iter = mActive2SensorMatrixMap.find(sensorMode);
  if (iter != mActive2SensorMatrixMap.end()) {
    mat = iter->second;
    return;
  }
  NSCamHW::HwTransHelper hwTransHelper(getOpenId());
  if (!hwTransHelper.getMatrixFromActive(sensorMode,
    mat)) {
    MY_LOGE("getMatrixFromActive failed, sensor mode: %d",
        sensorMode);
  }
  mActive2SensorMatrixMap.emplace(sensorMode, mat);
  return;
}

void P1NodeImp::getSensor2ActiveTransformMatrix(
  uint32_t sensorMode, NSCamHW::HwMatrix& mat) {
  auto iter = mSensor2ActiveMatrixMap.find(sensorMode);
  if (iter != mSensor2ActiveMatrixMap.end()) {
    mat = iter->second;
    return;
  }
  NSCamHW::HwTransHelper hwTransHelper(getOpenId());
  if (!hwTransHelper.getMatrixToActive(sensorMode,
    mat)) {
    MY_LOGE("getMatrixToActive failed, sensor mode: %d",
        sensorMode);
  }
  mSensor2ActiveMatrixMap.emplace(sensorMode, mat);
  return;
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

std::shared_ptr<NSCam::v3::pipeline::P1Node>
NSCam::v3::pipeline::P1Node::castFrom(NSCam::v3::pipeline::IPipelineNode* arg) {
  if (!arg) {
    // CAM_ULOGME("Bad argument");
    return nullptr;
  }

  auto nh = arg->getNativeHandle();
  if (!nh) {
    // CAM_ULOGME("Bad getNativeHandle() - arg:%p", arg);
    return nullptr;
  }

  auto pImp = reinterpret_cast<NSCam::v3::pipeline::NSP1Node::P1NodeImp*>(nh);
  auto temp = pImp->shared_from_this();
  if (!temp) {
    // CAM_ULOGME("Bad shared_from_this() - arg:%p nh:%p", arg, nh);
    return nullptr;
  }
  return temp;
}

std::shared_ptr<NSCam::v3::pipeline::P1Node>
NSCam::v3::pipeline::P1Node::createInstance() {
  return std::make_shared<NSCam::v3::pipeline::NSP1Node::P1NodeImp>();
}
