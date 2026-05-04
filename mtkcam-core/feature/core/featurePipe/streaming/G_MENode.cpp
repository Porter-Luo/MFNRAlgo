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
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#include "featurePipe/streaming/G_MENode.h"

#define PIPE_CLASS_TAG "G_MENode"
#define PIPE_TRACE TRACE_G_ME_NODE
#include <fpipe/PipeLog.h>
CAM_ULOG_DECLARE_MODULE_ID(MOD_STREAMING_ME);

#include <memory>
#include <string>

#include "mtkcam-interfaces/utils/c2ps/IC2PSPerfCtrl.h"

#define DRV_USR_NAME ::EIGHTCC((mGroupID == GID_A) ? "S_ME-A" : "S_ME-B")
#define MAX_INFLIGHT_REQUESTS 3

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

G_MENode::G_MENode(const char* name, GID gid)
    : CamNodeULogHandler(Utils::ULog::MOD_STREAMING_ME),
      StreamingFeatureNode(name),
      mUser((gid == GID_A) ? "S_ME-A" : "S_ME-B") {
  TRACE_FUNC_ENTER();
  initGroup(gid);
  TRACE_FUNC_EXIT();
}

G_MENode::~G_MENode() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

MBOOL G_MENode::onInit() {
  P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "G_ME:onInit");
  TRACE_FUNC_ENTER();

  StreamingFeatureNode::onInit();
  // this serialQ is used for NDD to avoid ocupying Drv's thread
  std::string nddUser = std::string(mUser.c_str()) + "-NDD";
  mNddSerialQ = CTM::CentralTaskMgr::createQueue(
                          CTM::CentralTaskMgr::QueueParam(nddUser,
                          CTM::kGlobalSerial));

  this->addDataQueue(&mP2GResDatas);
  this->addDataQueue(&mWorkingDatas, IDataQueue::kWorkingDataQueue);
  initImgStream();

  TRACE_FUNC_EXIT();
  P2_CAM_TRACE_END(TRACE_DEFAULT);
  return (mP2GMgr != NULL);
}

MBOOL G_MENode::onUninit() {
  TRACE_FUNC_ENTER();

  uninitImgStream();

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL G_MENode::onNodeStart() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();

  MY_LOGI("%s node start", getName());

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL G_MENode::onNodeStop() {
  TRACE_FUNC_ENTER();

  this->waitImgStreamBaseDone();

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MBOOL G_MENode::onData(DataID id, const P2GResData& data) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived", data.mRequest->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;

  if (id == ID_P2G_TO_ME) {
    mP2GResDatas.enque(data, data.getID());
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL G_MENode::onData(DataID id, const RequestPtr& request) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("Frame %d: %s arrived", request->mRequestNo, ID2Name(id));
  MBOOL ret = MFALSE;

  TRACE_FUNC_EXIT();
  return ret;
}

void G_MENode::processEnque(uint32_t index) {
  RequestPtr& request = mP2GResDatas[index].mRequest;
  request->mTimer.startME(mTimerIndex);
  markNodeEnter(request);

  // To reduce async_post count
  CTM_NODE_SERIAL_POST(processME, index);
  // processME(index);
}

MVOID G_MENode::initImgStream() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  MY_LOGI("+");
  NSImgStream::ImgInitParam initParam;
  mImgStream = NSImgStream::IImgStream::createInstance(DRV_USR_NAME);
  initParam = toImgInitParam(mPipeUsage, mGroupID, MAX_INFLIGHT_REQUESTS);
  mImgStream->init(initParam);
  MY_LOGI("-");
  TRACE_FUNC_EXIT();
}

MVOID G_MENode::uninitImgStream() {
  P2_CAM_TRACE_CALL(TRACE_DEFAULT);
  TRACE_FUNC_ENTER();
  if (mImgStream) {
    mImgStream->uninit();
    mImgStream = NULL;
  }
  TRACE_FUNC_EXIT();
}

MVOID G_MENode::setWorkingData(uint32_t index) {
  auto& workData = mWorkingDatas[index];
  auto& request = mP2GResDatas[index].mRequest;

  workData.mEnqueData.mRequest = request;
  workData.mEnqueData.mP2GRes = &mP2GResDatas[index].mData;
  workData.mRunCtrl = P2G::RunCtrl(mUser, createDumpInfo(request));
  workData.mRunCtrl.mTaskQueue = mSerialQ;
}

MBOOL G_MENode::processME(uint32_t index) {
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);
  TRACE_FUNC_ENTER();
  C2PSTaskExtraParams extraParam = {
    .isDynamicTid = true
  };

  C2PSMachine::notifyTaskStart(this, C2PSInternalTask::TASK_MESW, extraParam);
  setWorkingData(index);
  runME(index);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID G_MENode::runME(uint32_t index) {
  TRACE_FUNC_ENTER();

  auto& request = mP2GResDatas[index].mRequest;
  auto& path = mP2GResDatas[index].mData.mPath;
  auto& data = mWorkingDatas[index].mEnqueData;
  auto& runCtrl = mWorkingDatas[index].mRunCtrl;

  runCtrl.mFunc_ImgStreamAsync =
    [&, this](const std::shared_ptr<NSImgStream::ImgParams>& params,
              const P2G::RunInfo& runInfo) {
      P2_CAM_TRACE_ASYNC_BEGIN(TRACE_DEFAULT, mHwAsyncTag.c_str(),
                               data.mRequest->mMWFrameNo);
      EnqueData enData = data;
      enData.mHwEnqPackCnt = runInfo.mEnqPackCnt.mImgStrm;
      enData.mIsLastPack = runInfo.mIsLastPack;
      enData.mIsNdd = runInfo.mDumpInfo.mIsNdd;
      enData.mOnFrameDone = runInfo.mFrameDone;
      incReqRefCnt(request->mRequestNo);
      this->enqueFeatureStream(params, enData);
      runInfo.notifyEnque();
      C2PSMachine::notifyTaskEnd(this, C2PSInternalTask::TASK_MESW);
    };

  runCtrl.mFunc_ImgStreamBlocking =
    [&, this](const std::shared_ptr<NSImgStream::ImgParams>& params,
              const P2G::RunInfo& runInfo) {
      EnqueData enData = data;
      enData.mNotifyCB = std::make_shared<WaitNotifyCB>();
      enData.mHwEnqPackCnt = runInfo.mEnqPackCnt.mImgStrm;
      enData.mIsLastPack = runInfo.mIsLastPack;
      enData.mIsNdd = runInfo.mDumpInfo.mIsNdd;
      this->enqueFeatureStream(params, enData);
      runInfo.notifyEnque();
      enData.mNotifyCB->wait();
    };

  runCtrl.mFunc_OverrideISPHal =
    [&, this](const P2G::ISPParams &params,
              const P2G::RunInfo& runInfo) {
      request->mTimer.resumeME_SW(mTimerIndex);
      mP2GMgr->callISPHal(params, runInfo);
      request->mTimer.stopME_SW(mTimerIndex);
    };

  runCtrl.mFunc_OverrideFWMVP =
    [&, this](const P2G::FWMVPParams& params,
              const P2G::RunInfo& runInfo) {
      mP2GMgr->callFWMVP(params, runInfo);
    };

  runCtrl.mFunc_OverrideWMR =
    [&, this](const P2G::WMRParams& params,
              const P2G::RunInfo& runInfo) {
      mP2GMgr->callWMR(params, runInfo);
    };

  runCtrl.mFunc_OverrideGyro =
    [&, this](const P2G::GyroParams& params,
              const P2G::RunInfo& runInfo) {
      mP2GMgr->callGyro(params, runInfo);
    };

  runCtrl.mFunc_RequestInitRef =
    [&, this]() {
      initReqRefCnt(request->mRequestNo);
    };

  runCtrl.mFunc_RequestIncRef =
    [&, this]() {
      incReqRefCnt(request->mRequestNo);
    };

  runCtrl.mFunc_RequestDecRef =
    [&, this]() {
      handleResultData(request, data);
    };

  P2G::run(path, mP2GMgr, runCtrl);

  TRACE_FUNC_EXIT();
}

MVOID G_MENode::callbackProcess(const EnqueData& data) {
  RequestPtr request = data.mRequest;

  MY_S_LOGDC_IF(data.mIsNdd,
          data.mRequest->mLog,
          "(%s) sensor(%d) Frame %d pack(%u) is ready to process Dump",
          mUser.c_str(), mSensorIndex, request->mRequestNo, data.mHwEnqPackCnt);

  data.mOnFrameDone.notify();

  if (data.mNotifyCB) {
    data.mNotifyCB->onNotify();
  } else {
    handleResultData(request, data);
  }
}

MVOID G_MENode::callbackProcess_Normal(const EnqueData& data) {
  callbackProcess(data);
}

MVOID G_MENode::callbackProcess_NDD(const EnqueData data) {
  // copy EnqueData to avoid the data freed when switch to NDD thread
  callbackProcess(data);
}

MVOID G_MENode::onImgStreamBaseCB(
                const std::shared_ptr<const NSImgStream::ImgParams>& params,
                const EnqueData& data) {
  // This function is not thread safe,
  // avoid accessing G_MENode class members
  TRACE_FUNC_ENTER();
  data.setWatchDog(nullptr);
  MBOOL dequeSuccess = MTRUE;
  RequestPtr request = data.mRequest;

  CAM_ULOGM_ASSERT(request, "missing callback data");
  P2_CAM_TRACE_ASYNC_END(TRACE_DEFAULT, mHwAsyncTag.c_str(),
                         data.mRequest->mMWFrameNo);

  data.mTimer.stop();
  MUINT32 hwExeTime = data.mTimer.getElapsed();
  data.mRequest->mTimer.accumulateExecuteTime_ME_HW(mTimerIndex, hwExeTime);
  MY_S_LOGDC(data.mRequest->mLog,
            "(%s) sensor(%d) Frame %d pack(%u) callback in %d ms, result = %d",
            mUser.c_str(), mSensorIndex, request->mRequestNo,
            data.mHwEnqPackCnt, hwExeTime, dequeSuccess);
  CAM_ULOGM_ASSERT(dequeSuccess, "Frame %d pack(%u) result failed",
                   request->mRequestNo, data.mHwEnqPackCnt);

  // switch to another thread to release this Driver thread when NDD is enabled
  if (data.mIsNdd) {
    CTM_NODE_SERIAL_POST_WITH_QUEUE(callbackProcess_NDD, mNddSerialQ, data);
  } else {
    callbackProcess_Normal(data);
  }

  TRACE_FUNC_EXIT();
}

MVOID G_MENode::handleResultData(const RequestPtr& request,
                                 const EnqueData& data) {
  if (decReqRefCnt(request->mRequestNo)) {
    return;
  }

  // P2Skip
  mP2GMgr->recycle(data.mP2GRes->mPath,
                   data.mRequest->mLog.getLogFrameID(),
                   mUser.c_str());

  // This function is not thread safe,
  // because it is called by onDIPParamsCB,
  // avoid accessing G_MENode class members
  TRACE_FUNC_ENTER();
  markNodeExit(request);
  request->mTimer.stopME(mTimerIndex);

  // free the resource in the queue
  freeDataQueue(request->mRequestNo);

  TRACE_FUNC_EXIT();
}

MVOID G_MENode::enqueFeatureStream(
                const std::shared_ptr<NSImgStream::ImgParams>& params,
                EnqueData& data) {
  TRACE_FUNC_ENTER();
  MY_S_LOGDC(data.mRequest->mLog,
             "(%s) sensor(%d) Frame %d pack(%u) start",
             mUser.c_str(), mSensorIndex, data.mRequest->mRequestNo,
             data.mHwEnqPackCnt);
  data.setWatchDog(makeWatchDog(data.mRequest, DISPATCH_KEY_P2));
  data.mTimer.start();
  this->enqueImgStreamBase(mImgStream, params, data);
  TRACE_FUNC_EXIT();
}

void G_MENode::initReqRefCnt(uint32_t requestNo) {
  std::lock_guard<std::mutex> lock(mLock);
  mReqRefCntMap.emplace(requestNo, 1);
}

uint32_t G_MENode::incReqRefCnt(uint32_t requestNo) {
  std::lock_guard<std::mutex> lock(mLock);
  return (++mReqRefCntMap[requestNo]);
}

uint32_t G_MENode::decReqRefCnt(uint32_t requestNo) {
  std::lock_guard<std::mutex> lock(mLock);
  auto it = mReqRefCntMap.find(requestNo);
  if (it != mReqRefCntMap.end()) {
    uint32_t v = (--it->second);
    if (v == 0) {
      mReqRefCntMap.erase(it);
    }
    return v;
  } else {
    MY_LOGF("mReqRefCntMap had no requestNo:%u", requestNo);
    return 0;
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
