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

#define LOG_TAG "MtkCam/CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/CamFlow/CamOperation.h"

#include <map>
#include <memory>
#include <utility>
#include <vector>
#include <algorithm>

#include "hw/camsys/cam_deliver/ReqQueJob.h"
#include "hw/camsys/cam_deliver/CamDeliver.h"
#include "mtkcam-interfaces/utils/TuningUtils/CommonRule.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"

using NSCam::Feature::IZoomOverrideMgr;
using NSCam::Feature::ZoomOverrideRequest;
using NSCam::Feature::ZoomOverrideP1Need;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// JobOperation
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
bool JobOperation::remount(const JobOperation::Cfg cfg) {
  reset();     // GotJob->unlock();
  return mount(cfg);  // GotJob->lock();
}

/******************************************************************************
 *
 ******************************************************************************/
bool JobOperation::mount(const JobOperation::Cfg cfg) {
  // reset();
  if (cfg.mGetAtQ != QueType::Unknown) {
    mCfg = cfg;
    LL3("GetAtQ:%d PopToQ:%d", mCfg.mGetAtQ, mCfg.mPopToQ);
    std::unique_lock<std::mutex> _l(mGotLock);
    // during deque stage, wait until job can be found in ProcessQ,
    // or being notified when enque stage is done
    if (cfg.mGetAtQ == QueType::Process) {
      mspExeCtx->mProcessQCv.wait(_l, [this]{
        mspExeCtx->getJob(mCfg.mGetAtQ, mCfg.mJobId, mGotJob);
        return (mGotJob) ? true : false;
      });
    } else {
      mspExeCtx->getJob(mCfg.mGetAtQ, mCfg.mJobId, mGotJob);
    }
    //
    if (!mGotJob) {
      LL2("GotJob[NULL]@(%d) mCfg.mJobId:(" JID_STR ")", mCfg.mGetAtQ,
          JID_NUM(mCfg.mJobId));
      mDrop = true;
      return false;
    }
    mType = mCfg.mGetAtQ;  // LL0("mCfg.mPopToQ:%d", mCfg.mPopToQ);
    mGotJob->lock();
    U_if((int32_t)(mType) != mGotJob->getQueType()) {
      LL_AS((mCfg.mJobId == JOB_ID_UNDEF) ? (mLog.Lv > LOG_LV1)
                                          : (mLog.Lv > LOG_LV0),
            mLog.Id,
            "[JobQueChanged_AfterLock] Got:%d Now:%d [reset/revoke] - "
            "Cfg:(" JID_STR ") Got:(" JID_STR ")",
            mType, mGotJob->getQueType(), JID_NUM(mCfg.mJobId),
            JID_NUM(mGotJob->id()));
      reset();  // GotJob->unlock();
      mDrop = true;
      return false;
    }
    LL2("GotJob[%p] Cfg:(" JID_STR ") Got:(" JID_STR ")", mGotJob.get(),
        JID_NUM(mCfg.mJobId), JID_NUM(mGotJob->id()));
    if (mCfg.mPopToQ != QueType::Unknown) {
      // LL0("del(%d) id(x%" PRIx64 ")", mCfg.mGetAtQ, mGotJob->id());
      if (!mspExeCtx->delJob(mCfg.mGetAtQ, mGotJob->id())) {
        reset();  // GotJob->unlock();
        mDrop = true;
        return false;
      }
      // LL0("add(%d) id(x%" PRIx64 ")", mCfg.mPopToQ, mGotJob->id());
      mspExeCtx->addJob(mCfg.mPopToQ, mGotJob);
      mType = mCfg.mPopToQ;
      mGotJob->setQueType((int32_t)mType);
      LL2("Qtype(%d) " JID_STR, mType, JID_NUM(mGotJob->id()));
    }
    if (mCfg.mPopToQ == QueType::Process) {
      mspExeCtx->mProcessQCv.notify_one();
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void JobOperation::filter(void) {
  U_if(!mLog.opt || !mGotJob) return;
  auto availableList = [this]() {  // [TODO] not to hard code NodeId
    uint32_t ctrl = mLog.opt->StreamCtrl;
    std::vector<pipemgr::isp7::NodeId> list;
    if (ctrl & ((1U) << IMGO))
      list.emplace_back(pipemgr::isp7::NODE_ID_MAIN_STREAM);
    if (ctrl & ((1U) << YUVOR1))
      list.emplace_back(pipemgr::isp7::NODE_ID_YUVO_1);
    if (ctrl & ((1U) << YUVOR2))
      list.emplace_back(pipemgr::isp7::NODE_ID_YUVO_2);
    if (ctrl & ((1U) << ME))
      list.emplace_back(pipemgr::isp7::NODE_ID_DRZS4NO_3);
    if (ctrl & ((1U) << YUVOR3))
      list.emplace_back(pipemgr::isp7::NODE_ID_YUVO_3);
    if (ctrl & ((1U) << FD))
      list.emplace_back(pipemgr::isp7::NODE_ID_RZH1N2TO_1);
    if (ctrl & ((1U) << YUVOR4))
      list.emplace_back(pipemgr::isp7::NODE_ID_YUVO_4);
    return list;
  }();

  auto erasePublicStreams = [](auto const& enableList, auto const& ctrlData,
                               auto& pipeData) {
    std::vector<pipemgr::isp7::NodeId> suspectList;
    for (auto const& item : ctrlData)
      suspectList.emplace_back(item.id);
    auto tmp = pipeData;
    pipeData.clear();
    for (auto const& item : tmp) {
      // keep items not in suspectList
      if (std::find(suspectList.begin(), suspectList.end(), item.id) ==
          suspectList.end()) {
        pipeData.emplace_back(item);
        continue;
      }
      // keep items in enableList
      if (std::find(enableList.begin(), enableList.end(), item.id) !=
          enableList.end()) {
        pipeData.emplace_back(item);
      }
    }
  };

  if (mGotJob->mspCtrlJob)
    erasePublicStreams(availableList, mGotJob->mspCtrlJob->mInfoSet,
                       mGotJob->mPipeJob.data());
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// SubOperation
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// SubOperation_Common
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Common::updateFrameResult(void) {
  U_if(!mspExeCtx || !(mspExeCtx->mspCamAgent)) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  jobid_t id = spJob->id();
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  U_if(!spCtrlJob) {
    LL1("NO-CtrlJob" JID_STR, JID_NUM(id));
    return;
  }
  if (spCtrlJob->mStatus == CamCtrlJob::JOB_ERROR) {
    camcoordinator::SyncResultInputParams input;
    input.CamId = mspExeCtx->mSensorID;
    input.frameNum = spCtrlJob->mQid;    // Qid is f-num from user
    input.requestNum = spCtrlJob->mQid;  // no r-num, use f-num
    input.HalControl = &(spCtrlJob->mMetaSet[0]->halMeta);
    mspExeCtx->mspCamAgent->notifyDrop(input);
    LL1("JOB_ERROR" JID_STR " notify drop", JID_NUM(id));
    return;
  }
  camcoordinator::SyncResultOutputParams output;
  IMetadata metaAPP;
  IMetadata metaHAL;
  output.AppDynamic = &metaAPP;
  output.HalDynamic = &metaHAL;
  camcoordinator::SyncResultInputParams input;
  input.CamId = mspExeCtx->mSensorID;
  input.frameNum = spCtrlJob->mQid;    // Qid is f-num from user
  input.requestNum = spCtrlJob->mQid;  // no r-num, use f-num
  input.HalControl = &(spCtrlJob->mMetaSet[0]->halMeta);
  input.AppControl = &(spCtrlJob->mMetaSet[0]->appMeta);
  int64_t sofTs = 0;
  int64_t expStartTs = 0;
  int64_t exposure = 0;
  PipeJobData_T& rData = spJob->mPipeJob.data();
  pipemgr::isp7::MWFormat::mtk_cam_hdr_timestamp_info& hdrTimeStamp =
    spJob->mPipeJob.senPipeJob().hdrTimeStamp;
  bool needNormalTimestamp = true;
  bool needNormalExposure = true;
  if (mspExeCtx->mMaxVhdrExpNum > 1 && spCtrlJob->mValidExpNum > 1 &&
      mspExeCtx->mType != CAM_CTRL_TYPE_ODT) {
    needNormalTimestamp = false;
    uint32_t frameSync = spJob->mPipeJob.senPipeJob().frameSync_;
    if (frameSync & pipemgr::isp7::NO_CTRL) {
      frameSync = mspExeCtx->mPreFrameSync;
    } else {
      mspExeCtx->mPreFrameSync = frameSync;
    }
    if (frameSync & pipemgr::isp7::FRAME_SYNC_ALN_SE) {
      sofTs = expStartTs = hdrTimeStamp.se;
    } else if (frameSync & pipemgr::isp7::FRAME_SYNC_ALN_LE) {
      sofTs = expStartTs = hdrTimeStamp.le;
    } else {
      if (spCtrlJob->mVhdrExpOrder ==
          MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_SHORT) {
        sofTs = expStartTs = hdrTimeStamp.se;
      } else if (spCtrlJob->mVhdrExpOrder ==
          MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL) {
        sofTs = expStartTs = hdrTimeStamp.le;
      } else {
        LL2("Cannot get correct vhdr exposure base, "
            "use default instead.");
      }
    }
    // error handle
    if (sofTs <= 0) {
      needNormalTimestamp = true;
    }
    needNormalExposure = false;
    auto entry =
      input.HalControl->entryFor(MTK_VHDR_MULTIFRAME_EXPOSURE_TIME);
    if (!entry.isEmpty()) {
      if (frameSync & pipemgr::isp7::FRAME_SYNC_ALN_SE) {
        exposure = entry.itemAt(AE_EXP_MODE_SE_T, Type2Type<MINT64>());
      } else if (frameSync & pipemgr::isp7::FRAME_SYNC_ALN_LE) {
        exposure = entry.itemAt(AE_EXP_MODE_NE_T, Type2Type<MINT64>());
      } else {
        if (spCtrlJob->mVhdrExpOrder ==
            MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_SHORT) {
          exposure = entry.itemAt(AE_EXP_MODE_SE_T, Type2Type<MINT64>());
        } else if (spCtrlJob->mVhdrExpOrder ==
            MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL) {
          exposure = entry.itemAt(AE_EXP_MODE_NE_T, Type2Type<MINT64>());
        } else {
          needNormalExposure = true;
          LL2("Cannot get correct vhdr exposure base, "
              "use default instead.");
        }
      }
    } else {
      needNormalExposure = true;
      MY_LOGE("Cannot get MTK_VHDR_MULTIFRAME_EXPOSURE_TIME, "
              "use default instead.");
    }
  }
  if (needNormalTimestamp) {
    if (!rData.empty()) {
      sofTs = expStartTs = (rData[0].timestamp_boot) * 1000;
    } else {
      MY_LOGE("NO-node_data" JID_STR, JID_NUM(id));
      return;
    }
  }
  if (needNormalExposure) {
    auto entry = input.AppControl->entryFor(MTK_SENSOR_EXPOSURE_TIME);
    if (!entry.isEmpty()) {
      exposure = entry.itemAt(0, Type2Type<MINT64>());
    } else {
      MY_LOGW("Cannot get MTK_SENSOR_EXPOSURE_TIME");
    }
  }
  // don't subtract exposure during ODT scenario
  // since sensor didn't take effect the exact exposure time
  if (mspExeCtx->mType != CAM_CTRL_TYPE_ODT) {
    expStartTs -= exposure;
  }
  input.sofTimeStamp = sofTs;
  input.expTimeStamp = expStartTs;
  //
  LL3("exe:frameUpdated(Sensor:%d, ReqNum:%d, FrmNum:%d)"
      "(sofTs:%" PRId64 ", expStartTs:%" PRId64 ", exposure:%" PRId64 ")",
      input.CamId, input.requestNum, input.frameNum,
      sofTs, expStartTs, exposure);
  int32_t res = 0;
  CAM_TRACE_F_LV_BEGIN(mspExeCtx->mbTraceDebug, "CamAgent::frameUpdated", id);
  res = mspExeCtx->mspCamAgent->frameUpdated(output, input);
  CAM_TRACE_F_LV_END();
  if (res != 0) {
    MY_LOGW("CamAgent-frameUpdate res(%d) need drop" JID_STR,
        res, JID_NUM(id));
    spCtrlJob->mStatus = CamCtrlJob::JOB_ERROR;
    return;
  }
  if (output.AppDynamic && output.AppDynamic->count() > 0)
    spCtrlJob->mMetaSet[0]->appMeta += *(output.AppDynamic);
  if (output.HalDynamic && output.HalDynamic->count() > 0)
    spCtrlJob->mMetaSet[0]->halMeta += *(output.HalDynamic);
  spCtrlJob->mIsMaster = output.bMasterCam;
  LL2("ret(%d)=frameUpdated(Sensor:%d, ReqNum:%d, FrmNum:%d)"
      "(sofTs:%" PRId64 ", expStartTs:%" PRId64 ", exposure:%" PRId64 ")"
      " => Master(%d) APP(%d)-HAL(%d)" JID_STR,
      res, input.CamId, input.requestNum, input.frameNum,
      sofTs, expStartTs, exposure, output.bMasterCam,
      ((output.AppDynamic) ? output.AppDynamic->count() : (-1)),
      ((output.HalDynamic) ? output.HalDynamic->count() : (-1)), JID_NUM(id));
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Common::askNextRequest(void) {
  U_if(!mspExeCtx) return;
  bool action = false;
  if (mspExeCtx->mspReqReg) {
    action = mspExeCtx->mspReqReg->available();
    LL2("ref: ReqReg->available(%d)", action);
  } else {
    action = true;
  }
  if (action) {
    std::shared_ptr<ICamCtrlNotify> spCcNotify = mspExeCtx->mwpCamNotify.lock();
    L_if(spCcNotify) spCcNotify->requestSubmission();
    CAM_CHECK_FPS("NotifyForRequest");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Common::acquireBufInfo(void) {
  U_if(!mspExeCtx) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  if (!spJob->getBufInfoReady()) {
    int32_t bufSize = 0;
    U_if(!spJob->mopSensorMode.has_value()) return;
    auto it = mspExeCtx->mPrivateDmaSizeMap.find(spJob->mopSensorMode.value());
    if (it != mspExeCtx->mPrivateDmaSizeMap.end())
      bufSize = it->second;
    std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
    U_if(!spCtrlJob) LL1("PadJob" JID_STR, JID_NUM(spJob->id()));
    L_if(spCtrlJob && spCtrlJob->mInfoSet.empty()) {  // not PadJob, no InfoSet
      U_if(!spJob->getReceiveDone()) {
        LL0("!getReceiveDone()");
        return;
      }
      std::shared_ptr<ICamCtrlNotify> spCamNotify =
          mspExeCtx->mwpCamNotify.lock();
      LL3("JobEnQ" JID_STR, JID_NUM(spJob->id()));
      CAM_TRACE_F_LV_BEGIN(mspExeCtx->mbTraceDebug, "P1-acquireBufInfo",
              spJob->id());
      if (spCamNotify)
        spCamNotify->setupSubmission(spCtrlJob);
      CAM_TRACE_F_LV_END();
      bufSize += spCtrlJob->mInfoSet.size();
    }
    // reserve pipeJob's container to avoid re-allocate and copy operation.
    spJob->mPipeJob.data().reserve(bufSize);
  }

  spJob->setBufInfoReady(true);
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Common::informBufResult(void) {
  U_if(!mspExeCtx) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  U_if(spJob->getBufResultDone()) {
    LL2("BufResultDone");
    return;
  }
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  U_if(!spCtrlJob) {
    LL1("PadJob" JID_STR, JID_NUM(spJob->id()));
    return;
  }
  U_if(!spCtrlJob->mInfoSet.empty()) {
    if (mLog.Lv >= LOG_LV2)
      spJob->dump(__FUNCTION__, nullptr,
                  (uint32_t)CamJobDumpOption::pipe_node_data);
    spJob->updateControlResult();
    if (mLog.Lv >= LOG_LV2)
      spJob->dump(__FUNCTION__, nullptr,
                  (uint32_t)CamJobDumpOption::ctrl_info_set);
  }
  {
    std::shared_ptr<ICamCtrlNotify> spCamNotify =
        mspExeCtx->mwpCamNotify.lock();
    LL3("JobEnQ" JID_STR, JID_NUM(spJob->id()));
    CAM_TRACE_F_BEGIN(LOG_LV1, "informBufResult", spJob->id());
    if (spCamNotify) {
      spCtrlJob->mReplyMode = CAM_CTRL_REPLY_MODE::CAM_CTRL_EARLY_REPLY;
      spCamNotify->replySubmission(spCtrlJob);
    }
    CAM_TRACE_F_END();
  }
  spJob->setBufResultDone(true);
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Common::tryInformJobReady(void) {
  U_if(!mspExeCtx || !(mspExeCtx->mspReqReg)) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  LL3("JobEnQ" JID_STR, JID_NUM(spJob->id()));
  if (mJobOp.isReadyToInform()) {
    CAM_TRACE_F_BEGIN(LOG_LV1, "tryInformJobReady", spJob->id());
    mspExeCtx->mspReqReg->informReady(spJob->id());
    CAM_TRACE_F_END();
  } else {
    LL3("JobEnQ.id(" JID_STR ").ready(%d)-BufInfo(%d)-Tuning(%d)-Setting(%d)",
        JID_NUM(spJob->id()), mJobOp.isReadyToInform(),
        spJob->getBufInfoReady(), spJob->getTuningReady(),
        spJob->getSettingReady());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool SubOperation_Common::doEnQ(void) {
  U_if(!mspExeCtx || !mspExeCtx->mspPipeDrv) return false;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return false;
  }
  U_if(!spJob->mopSensorMode.has_value()) return false;
  LL3("JobEnQ" JID_STR, JID_NUM(spJob->id()));
  if (mJobOp.ready()) {  // Job is ready
    spJob->mPipeJob.setJobId(spJob->id());
    jobid_t jid = spJob->mPipeJob.getJobId();
    bool isInitSetting = false, isRawSwitchOn = false;
    std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
    if (spCtrlJob) {
      if (spCtrlJob->mbSwStandby) {
        auto& pipeDrv = *mspExeCtx->mspPipeDrv;
        // unlock current job to prevent deadlock
        spJob->unlock();
        pipeDrv.drain();
        spJob->lock();
        if (mspExeCtx->mbEnableStartSensor)
          pipeDrv.stopSensor();
        pipeDrv.stop();
        if (mspExeCtx->mspCamAgent != nullptr && !spCtrlJob->mMetaSet.empty()
            && spCtrlJob->mMetaSet[0] != nullptr) {
          mspExeCtx->mspPipeDrv->setSensorControl(
            spJob->mPipeJob.setting().sensor_setting);
          mspExeCtx->mspCamAgent->configSensor(mspExeCtx->mSensorID,
                spJob->mFrmId, spCtrlJob->mMetaSet[0]->halMeta);
        } else {
          MY_LOGE("ConfigSensor failed");
        }
        mspExeCtx->resetPipeQueCnt();
      }
      // prepare output data
      if (spJob->mPipeJob.isSen()) {
        if (spCtrlJob->mSeamlessSwitchSensorMode != -1
           && !spCtrlJob->mbSwStandby
           && spCtrlJob->mSeamlessSwitchSensorMode !=
              mspExeCtx->mopSensorMode) {
          spJob->mPipeJob.setting().sensor_setting.sensor_scenario =
              spCtrlJob->mSeamlessSwitchSensorMode;
        }
        if (spCtrlJob->mopProlongFrameLength.has_value()) {
          spJob->mopProlongFrameLength = spCtrlJob->mopProlongFrameLength;
        }
        if (spCtrlJob->mOdtValidExpNum != 0) {
          // will enque mLastOdtValidExpNum of RAWI buffers
          if (mspExeCtx->mLastOdtValidExpNum != spCtrlJob->mOdtValidExpNum) {
            mspExeCtx->mLastOdtValidExpNum = spCtrlJob->mOdtValidExpNum;
          }
        }
      }
      // bypass p1 reg dump vector
      if (spCtrlJob->mopP1Reg) {
        if (spJob->mPipeJob.isSen())
          spJob->mPipeJob.senPipeJob().regDumpData_ =
           std::move(spCtrlJob->mopP1Reg);
        if (spJob->mPipeJob.isRaw())
          spJob->mPipeJob.rawPipeJob().regDumpData_ =
           std::move(spCtrlJob->mopP1Reg);
      }
      // bypass p1 reg dump filename
      if (spCtrlJob->mRegFilePath.length() != 0) {
        if (spJob->mPipeJob.isSen())
          spJob->mPipeJob.senPipeJob().regDumpName_.assign(
              spCtrlJob->mRegFilePath);
        if (spJob->mPipeJob.isRaw())
          spJob->mPipeJob.rawPipeJob().regDumpName_.assign(
              spCtrlJob->mRegFilePath);
        LL0("P1reg file path(%s)", spCtrlJob->mRegFilePath.c_str());
      }
      // port select, priority : NDD > ISPHal
      if (spCtrlJob->mSelector != -1) {
        spJob->mPipeJob.portSelector() =
            static_cast<pipemgr::isp7::MainStreamPathControl>(
              spCtrlJob->mSelector);
      }
      // update Real DolFusEnable
      spJob->mbDolFusEnable = spCtrlJob->mbDolFusEnable;
      mspExeCtx->mbRealDolFusEnable = spJob->mbDolFusEnable;
      // update real sensor mode
      mspExeCtx->mopSensorMode = spJob->mopSensorMode;
      // update Real VhdrFusEnable
      mspExeCtx->mbRealVhdrFusEnable = spJob->mbVhdrFusEnable;
      bool bEnqueOnce = false;
      for (auto it = spCtrlJob->mInfoSet.begin();
           it != spCtrlJob->mInfoSet.end(); it++) {
        if (NSCam::camsys::p1dma::isPureRawDeviceSupported() &&
          it->id == pipemgr::isp7::NODE_ID_MAIN_STREAM) {
          if (spJob->mPipeJob.portSelector()
            == pipemgr::isp7::MainStreamPathControl::UNPROCESSED) {
            it->id = pipemgr::isp7::NODE_ID_PURE_RAW;
          } else if (bEnqueOnce) {
            // Processed raw case. Based on hardware it should be enqued once.
            MY_LOGW("MAIN_STREAM doesn't support multiple buffers skip.");
            continue;
          }
          bEnqueOnce = true;
        }
        spJob->mPipeJob.data().emplace_back(*it);
      }
      // check if sensor test pattern mode
      if (spCtrlJob->mbIsTestPatternMode) {
        mspExeCtx->mbIsTestPatternMode.store(true, std::memory_order_release);
      } else {
        mspExeCtx->mbIsTestPatternMode.store(false, std::memory_order_release);
      }
      isInitSetting = spCtrlJob->mbRestreaming;
      isRawSwitchOn = spCtrlJob->mbRawSwitchOn;
      if (mspExeCtx->mspCamAgent != nullptr && !spCtrlJob->mMetaSet.empty()
          && spCtrlJob->mMetaSet[0] != nullptr) {
        {
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
          auto pTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
            Utils::ULog::MOD_P1NODE_BASIC,
            "Camcoordinator",
            2000, 22000, 22000,
            "triggerConfigJob timeout");
#endif
          CAM_TRACE_F_LV_BEGIN(mspExeCtx->mbTraceDebug,
                               "CamDeliver::triggerConfigJob", spJob->id());
          mspExeCtx->mspCamAgent->triggerConfigJob(mspExeCtx->mSensorID,
              spJob->mFrmId, spCtrlJob->mMetaSet[0]->appMeta,
              spCtrlJob->mMetaSet[0]->halMeta);
          CAM_TRACE_F_LV_END();
        }
      } else {
        MY_LOGW("mspExeCtx->mspCamAgent:%d spCtrlJob->mMetaSet:%d "
                "spCtrlJob->mMetaSet[0]:%d",
               mspExeCtx->mspCamAgent != nullptr,
                !spCtrlJob->mMetaSet.empty(),
                !spCtrlJob->mMetaSet.empty()
                && spCtrlJob->mMetaSet[0] != nullptr);
      }
      if (spCtrlJob->mbSwStandby) {
        auto& pipeDrv = *mspExeCtx->mspPipeDrv;
        pipeDrv.start(mspExeCtx->mspPipeEvt, mspExeCtx->mspSensorPipeJob);
      }
      // apu direct couple
      if (spJob->mPipeJob.isRaw()) {
        if (mspExeCtx->mForceRAWI || !NSCam::camsys::p1dma::queryADLSupport()) {
          spJob->mPipeJob.rawPipeJob().apuPath =
            pipemgr::isp7::APUPath::APU_NONE;
        } else if (spCtrlJob->mOptApuTokenId.has_value()) {
          spJob->mPipeJob.rawPipeJob().apuToken = *spCtrlJob->mOptApuTokenId;
          spJob->mPipeJob.rawPipeJob().apuPath =
            pipemgr::isp7::APUPath::APU_DC_RAW;
        } else {
          spJob->mPipeJob.rawPipeJob().apuPath =
            pipemgr::isp7::APUPath::APU_FRAME_MODE;
        }
      }
    }
    if (spJob->mopProlongFrameLength.has_value()) {
      if (*spJob->mopProlongFrameLength) {
        spJob->mPipeJob.setting().sensor_setting.extend_frame_length =
          pipemgr::isp7::ExtendAction::EXTEND;
      } else {
        spJob->mPipeJob.setting().sensor_setting.extend_frame_length =
          pipemgr::isp7::ExtendAction::DISABLE_EXTEND;
      }
    }
    // check fus and exp num for vhdr when enque not triggered by due
    // and dol fus is enable and vhdr fus is enable
    validateExpFusNum(spJob);
    // use 3A initial setting
    if (isInitSetting || spJob->mbUseInitSetting) {
      PipeJobSetting_T& rSetting = spJob->mPipeJob.setting();
      rSetting.sensor_setting = mspExeCtx->mSensorCtrl;
      rSetting.sensor_setting.hint_only = true;
      LL0("Use 3A Initial Setting exp(%d)",
          rSetting.sensor_setting.exposure.cnt);
    }
    // perFrame to dump every type of StorageBuffer's usedBufInfo
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
    {
      if (mspExeCtx->mbBufUsed) {
        for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
          if (mspExeCtx->mvStoreBuf[t]) {
            auto spStorageBuffer =
              mspExeCtx->mvStoreBuf[t]->getStorageBuffer(
                spJob->mopSensorMode.value());
            if (spStorageBuffer)
              spStorageBuffer->dumpUsedBufInfo(t);
          }
        }
      }
    }
#endif
    // check SyncSwitch and bypass frame sync master
    if (spJob->mPipeJob.isSen() && mspExeCtx->mspCamAgent) {
      if (spCtrlJob && spCtrlJob->mMetaSet.size() != 0 &&
          spCtrlJob->mMetaSet[0]) {
        // Get frame sync type and consider VHDR frame sync
        auto frameSync = getFrameSyncSwitchType(spJob, spCtrlJob);
        spJob->mPipeJob.senPipeJob().frameSync_ = frameSync;
        spJob->mPipeJob.setting().sensor_setting.master_sensor =
          spCtrlJob->mFrameSyncMaster;
      } else {
        spJob->mPipeJob.senPipeJob().frameSync_ =
         mspExeCtx->mspCamAgent->prepareEnqJob(mspExeCtx->mSensorID);
      }
    }
    // prepare configure/control data
    PipeJobData_T& rData = spJob->mPipeJob.data();
    for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
      if (!spJob->isBufOn(t))
        continue;
      if (!(mspExeCtx->mvStoreBuf[t]))
        continue;
      auto spStorageBuffer =
        mspExeCtx->mvStoreBuf[t]->getStorageBuffer(
          spJob->mopSensorMode.value());
      if (!spJob->isBufAttrib(t, BufAtt::Group_Enq) && spStorageBuffer) {
        if (t == CAM_BUF_IMGO && spJob->mspCtrlJob &&
            ((spJob->mspCtrlJob->mIsNeedImgo.has_value() &&
              !spJob->mspCtrlJob->mIsNeedImgo.value()) ||
             (!spJob->mspCtrlJob->mIsNeedImgo.has_value() &&
              (!NDDUtil::queryIsNDDEnable() && !mspExeCtx->mbCamctrlDump))))
          continue;
        spJob->mvSubBuf[t] = spStorageBuffer->subscribe();
        U_if(spJob->mvSubBuf[t] == nullptr) {
          LL0("(!mvSubBuf[%d])", t);
          MY_LOGA(false, "CANNOT acquire available buffer for ENQ");
          return false;
        }
        if (mLog.Lv >= LOG_LV1) {
          spJob->mvSubBuf[t]->storeStreamJobId(spJob->id());
          spJob->mvSubBuf[t]->updateBufState(CAM_BUF_CAMCTRL, t, spJob->id());
        }
      }
      if (!(spJob->mvSubBuf[t]))  // check mvSubBuf after subscribe
        continue;
#if CC_CFG_DISABLE_ENQ_AIAWB
      if (t == CAM_BUF_AIAWB)
        continue;
#endif
#if CC_CFG_DISABLE_ENQ_CAMSV0
      if (t == CAM_BUF_METASV0)
        continue;
#endif
      // bypass storebuf if camctrljob use same dma
      // enq priority : user buf > camctrl buf
      if (spCtrlJob) {
        auto isRepeatingBuf = [&](void) -> bool {
          for (auto& dataInfo : spCtrlJob->mInfoSet) {
            if ((pipemgr::isp7::NodeId)mspExeCtx->mvStoreBuf[t]->mNodeID ==
                dataInfo.id) {
              return !(t == CAM_BUF_IMGO &&
                       spCtrlJob->mIsNeedImgo.has_value() &&
                       spCtrlJob->mIsNeedImgo.value());
            }
          }
          return false;
        };
        if (isRepeatingBuf())
          continue;
      }
      for (uint32_t i = 0; i < spJob->mvSubBuf[t]->getSubSize(); ++i) {
        pipemgr::isp7::DataInfo data;
        data.id = (pipemgr::isp7::NodeId)(mspExeCtx->mvStoreBuf[t]->mNodeID);
        U_if(data.id == CAM_PIPE_NODE_ID_UNDEF) {
          LL0("[MissingInfo] NodeID(%d)", data.id);
          MY_LOGA(false, "MISMATCH Node Info");
        }
        spJob->mvSubBuf[t]->setBufUsed(i, false);
        data.channelId = (pipemgr::isp7::ChannelId)(1);  // CHANNEL_ID_IMG0
        std::shared_ptr<CamImgBuf> imgBuf = spJob->mvSubBuf[t]->getImgBuf(i);
        if (imgBuf) {
          data.img_buf = imgBuf.get();
          if (t == CAM_BUF_RAWI) {
            // need to bypass unused RAWI
            MINT32 ExpNum =
                ((mspExeCtx->mRGBWOutputMode == MTK_SENSOR_RGBW_DUAL)?
                mspExeCtx->mLastOdtValidExpNum * 2 :
                mspExeCtx->mLastOdtValidExpNum);
            if (i >= ExpNum) {
              continue;
            }
            if (spCtrlJob &&
              i < spCtrlJob->mvFilePath.size() &&
              spCtrlJob->mvFilePath[i].length() != 0) {
              data.img_buf->unlockBuf("CamCtrl");
              U_if(!data.img_buf->loadFromFile(
                  (spCtrlJob->mvFilePath[i]).c_str())) {
                MY_LOGW("LoadFromFile(%s) FAILED",
                        (spCtrlJob->mvFilePath[i]).c_str());
              }
              const auto __usage = RAWI_BUF_USAGE;
              if (!data.img_buf->lockBuf("CamCtrl", __usage)) {
                MY_LOGW("lockBuf FAILED");
              }
              data.img_buf->syncCache(mcam::eCACHECTRL_FLUSH);
              data.sync_cache = pipemgr::isp7::SyncCache::SYNC_CACHE_ENABLE;
            }
          }
          if (t == CAM_BUF_AIAWB) {
            data.crop_region = spJob->mAi3aoCrop;
          }
          if (t == CAM_BUF_METASV0 || t == CAM_BUF_MRAW_CFG ||
              t == CAM_BUF_MRAW_META0) {
            auto cid = spJob->mvSubBuf[t]->getChannelId(i);
            if (mspExeCtx->mbIsTestPatternMode.load(std::memory_order_acquire))
              continue;
            data.channelId = (pipemgr::isp7::ChannelId)(cid);
          }
          if (t == CAM_BUF_IMGO) {
            // bypass unused RAW buffer
            if (!spCtrlJob || (spCtrlJob && spCtrlJob->mInfoSet.empty()))
              continue;
            // In DCG sensor merge mode, we only use 1 RAW for EnQ
            MINT32 usedRawNum = (spJob->mbVhdrFusEnable) ?
                                 spCtrlJob->mValidExpNum : 1;
            auto ImgoNum = mspExeCtx->mRGBWOutputMode == MTK_SENSOR_RGBW_DUAL ?
                           usedRawNum * 2 : usedRawNum;
            if (mspExeCtx->mMaxVhdrExpNum > 1  && i >= ImgoNum)
              continue;
            // find first imgo and write dataInfo by sub-index order
            if (spCtrlJob->mIsNeedImgo.has_value() &&
                spCtrlJob->mIsNeedImgo.value()) {
              auto it = std::find_if(rData.begin(), rData.end(),
               [](pipemgr::isp7::DataInfo info) {
                return info.id == pipemgr::isp7::NODE_ID_PURE_RAW;
              });
              if ((it+i) != rData.end() && !(it+i)->img_buf) {
                *(it+i) = std::move(data);
                spJob->mvSubBuf[t]->setBufUsed(i, true);
                LL0("Replenish buffer with CAM_BUF(%d) index(%d)", t, i);
              }
              continue;
            }
          }
          spJob->mvSubBuf[t]->setBufUsed(i, true);
          rData.emplace_back(std::move(data));
#if CC_CFG_ENABLE_TIMER_FOR_BUF_WHILE_QUEUING
          U_if(ExeMonitor::isEn(mLog)) spJob->mvSubBuf[t]->timerOn(
              jid, EXE_ATTR_MODULE_DRV);
#endif
          if (mLog.Lv >= LOG_LV1)
            spJob->mvSubBuf[t]->updateBufState(CAM_BUF_P1DRV, t, spJob->id());
        } else {
          MY_LOGE("imgBuf of CAM_BUF(%d) index(%d) is nullptr", t, i);
        }
      }
    }
    //
    U_if(mJobOp.isFilterOn()) mJobOp.filter();

    if (mLog.Lv >= LOG_LV1) {
      uint32_t dump_option = (uint32_t)(CamJobDumpOption::pipe_node_data) |
                             (uint32_t)(CamJobDumpOption::private_node_data);
      if (mLog.Lv >= LOG_LV2)
        dump_option |= (uint32_t)(CamJobDumpOption::ctrl_info_set);
      char info[256] = {0};
      spJob->dump(LOG_TAG_ENQ, info, dump_option);
    }
    LL3("PipeDrv::EnQ[%zu] Count(%" PRId64 ")", rData.size(),
        mspExeCtx->getPipeQueCnt());

    if (spJob->mspCtrlJob) {
      CAM_TRACE_F_ASYNC_BEGIN(LOG_LV1, "Cam:%d@P1-ENQ-DEQ|%d|FrameNo:%d",
        mspExeCtx->mSensorID, spJob->mspCtrlJob->mQid, spJob->mspCtrlJob->mQid);
    }
    // clear buffer cache
    {
      uint64_t nodeIds = 0;
      if (spCtrlJob != nullptr && spCtrlJob->mClearCache) {
        nodeIds |= mspExeCtx->mPublicNodeIds;
        if (mspExeCtx->mPublicNodeIds &
            static_cast<uint64_t>(1u) << pipemgr::isp7::NODE_ID_MAIN_STREAM) {
          nodeIds |=
            static_cast<uint64_t>(1u) << pipemgr::isp7::NODE_ID_PURE_RAW;
        }
      }
      if (mspExeCtx->mClearPrivateNode.exchange(false,
            std::memory_order_acq_rel)) {
        nodeIds |= mspExeCtx->mPrivateNodeIds;
      }
      if (nodeIds != 0) {
        LL1("cleanBufferCache");
        mspExeCtx->mspPipeDrv->cleanBufferCache(nodeIds);
      }
    }
    if (spCtrlJob && !spCtrlJob->mbRestreaming)
      getP1CropSetting(rData);
    //
    int32_t res = CCRES_DRV_OK;
    int exposureMs = spJob->mPipeJob.isSen() ?
      (spJob->mPipeJob.setting().sensor_setting.exposure.cnt != 0 ?
       spJob->mPipeJob.setting().sensor_setting.exposure.
       table[AE_EXP_MODE_NE_T].exposure_ns / 1'000'000 :
       mspExeCtx->prevTimeoutMs) : 0;
    int currTimeoutMs = std::max(exposureMs, 200);
    int totalTimeoutMs = mspExeCtx->prevPrevTimeoutMs
      + mspExeCtx->prevTimeoutMs * 2 + currTimeoutMs
      + 1'000;
    int maxTotalTimeoutMs = std::max(totalTimeoutMs, 19'000);
    spJob->mPipeJob.timeoutMs() = maxTotalTimeoutMs;
    auto enqTask = [this, pJob = spJob.get(),
                    frmid = spCtrlJob != nullptr
                    && !spCtrlJob->mFrameSet.empty()
                    && !spCtrlJob->mMetaSet.empty()
                    && spCtrlJob->mMetaSet[0] ? spCtrlJob->mFrameSet[0] : -1,
                    &res, standby =
                      spCtrlJob != nullptr ? spCtrlJob->mbSwStandby : false]() {
      if (mspExeCtx->mpCamDeliver != nullptr) {
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
        {
          std::lock_guard l(mspExeCtx->mTbMapMtx);
          mspExeCtx->mTbMap.emplace(pJob->id(), nullptr);
        }
        auto pTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
            Utils::ULog::MOD_P1NODE_BASIC,
            "Camcoordinator",
            2000, 22000, 22000,
            "sendJobForEnque timeout");
#endif
        LL2("Send Job(%d:%d) to CamDeliver", mspExeCtx->mSensorID, frmid);
        CAM_TRACE_SF_LV_BEGIN(mspExeCtx->mbTraceDebug,
                          "CamDeliver::sendJobForEnque",
                          pJob->id(), mspExeCtx->mSensorID);
        res = mspExeCtx->mpCamDeliver->sendJobForEnque(
                   mspExeCtx->mSensorID, frmid,
                   std::make_shared<camcoordinator::ReqQueJob<
                                               HandlePipeDrv_T, PipeDrvJob>>(
                   *mspExeCtx->mspPipeDrv, pJob->mPipeJob));
        CAM_TRACE_SF_LV_END();
        if (standby && mspExeCtx->mbEnableStartSensor) {
          CAM_TRACE_F_LV_BEGIN(
            mspExeCtx->mbTraceDebug, "standby-startSensor", 0);
          mspExeCtx->mspPipeDrv->startSensor();
          CAM_TRACE_F_LV_END();
        }
      } else {
        MY_LOGE("mpCamDeliver is nullptr");
      }
    };
    if (isRawSwitchOn) {
      if (!mspExeCtx->mspLocker)
        mspExeCtx->mspLocker = std::make_shared<ExecutionContext::Locker>();
      L_if(mspExeCtx->mspLocker) mspExeCtx->mspLocker->wait();
      enqTask();
    } else {
      if (mspExeCtx->mspLocker)
        mspExeCtx->mspLocker->wait();
      enqTask();
    }
    bool ret = true;
    if (res == CCRES_DRV_OK) {
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
      {
        maxTotalTimeoutMs += 1000;
        mspExeCtx->prevPrevTimeoutMs = mspExeCtx->prevTimeoutMs;
        mspExeCtx->prevTimeoutMs = currTimeoutMs;
        auto jobId = spJob->id();
        std::lock_guard l(mspExeCtx->mTbMapMtx);
        if (auto it = mspExeCtx->mTbMap.find(jid);
          it != mspExeCtx->mTbMap.end()) {
          it->second = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1_NODE, "PipeMgr", totalTimeoutMs,
              maxTotalTimeoutMs, maxTotalTimeoutMs,
              "Dequeue timeout Cam:%" PRId32 " job:%" PRId64
              "(%" PRId32 "|%" PRId32 ")",
              mspExeCtx->mSensorID,
              jobId, JOB2PFX(jobId), JOB2REQ(jobId));
        }
      }
#endif
      if ([&](void) -> bool {
          std::lock_guard<std::mutex> _l(mspExeCtx->mDrainMtx);
          return !remount(JobOperation::Cfg(QueType::Prepare,
                                          QueType::Process, spJob->id()));}())
        return false;
      if (mLog.Lv >= LOG_LV1)
        [[maybe_unused]] auto rGTD = gettimeofday(&(spJob->mTvEnQ), NULL);
      if (mspExeCtx->mspReqReg)
        mspExeCtx->mspReqReg->informCount(mspExeCtx->incPipeQueCnt());
      // raw switch section
      if (mspExeCtx->mbIsRawSwitching.load(std::memory_order_acquire) &&
          mspExeCtx->doRawSwitchOff()) {
        {
          std::unique_lock<std::mutex> _l(mspExeCtx->mRawSwitchLock);
          mspExeCtx->mbIsRawSwitching.store(false, std::memory_order_release);
        }
        mspExeCtx->mRawSwitchCv.notify_one();
      }
    } else {
      MY_LOGW(LOG_TAG_ENQ "-FAIL ERR(%d)" JID_STR, res, JID_NUM(jid));
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
      {
        std::lock_guard l(mspExeCtx->mTbMapMtx);
        if (auto it = mspExeCtx->mTbMap.find(jid);
          it != mspExeCtx->mTbMap.end()) {
          mspExeCtx->mTbMap.erase(it);
        }
      }
#endif
      // [TODO] call CamAgent dumping function for configuration information
      uint32_t dump_option = (uint32_t)(CamJobDumpOption::ctrl_info_set) |
                              (uint32_t)(CamJobDumpOption::pipe_node_data);
      char info[256] = {0};
      spJob->dump(LOG_TAG_ENQ, info, dump_option, false);
      {
        std::lock_guard<std::mutex> _l(mspExeCtx->mDrainMtx);
        remount(
          JobOperation::Cfg(QueType::Prepare, QueType::Abandon, spJob->id()));
      }
      // raw switch section
      if (mspExeCtx->mbIsRawSwitching.load(std::memory_order_acquire) &&
          mspExeCtx->doRawSwitchOff()) {
        {
          std::unique_lock<std::mutex> _l(mspExeCtx->mRawSwitchLock);
          mspExeCtx->mbIsRawSwitching.store(false, std::memory_order_release);
        }
        mspExeCtx->mRawSwitchCv.notify_one();
      }
      ret = false;
    }
    if (mspExeCtx->mspLocker)
      mspExeCtx->mspLocker->notify();
    mspExeCtx->mDrainCv.notify_one();
    return ret;
  } else {
    LL1("revoke: JobEnQ.id(" JID_STR
        ").ready(%d) : BufInfo(%d) Tuning(%d) Setting(%d) ",
        JID_NUM(spJob->id()), mJobOp.ready(), spJob->getBufInfoReady(),
        spJob->getTuningReady(), spJob->getSettingReady());
    mJobOp.revoke();  // JobOp cancel
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Common::getP1CropSetting(PipeJobData_T& rData) {
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  U_if(!spCtrlJob) {
    LL2("NO-CtrlJob");
    return;
  }
  std::shared_ptr<IZoomOverrideMgr> ZoomOverrideMgr;
  ZoomOverrideMgr = IZoomOverrideMgr::getInstance();
  ZoomOverrideRequest ZOCRequest;
  ZoomOverrideP1Need ZOCLatest;
  ZOCRequest.requestNo = spCtrlJob->mRid;
  ZOCRequest.zoomRatio = spCtrlJob->mZoomRatio;
  ZOCRequest.sensorId = spCtrlJob->mSensorId;
  std::stringstream msg;
  if (spCtrlJob->mRid != -1 && ZoomOverrideMgr &&
      ZoomOverrideMgr->getP1CropSetting(ZOCRequest, ZOCLatest)) {
    spCtrlJob->mpZoomOverrideP1Need =
        std::make_shared<ZoomOverrideP1Need>(ZOCLatest);
    std::map<uint16_t, MRect> vP1DmaCropRegions =
        ZOCLatest.vP1DmaBoundedCropRegions[mspExeCtx->mSensorID];
    for (auto const &[port, crop_region] : vP1DmaCropRegions) {
      pipemgr::isp7::NodeId nodeid = NSCam::camsys::p1dma::mapStreamPort(port);
      auto datainfo = std::find_if(
          rData.begin(), rData.end(),
          [&](pipemgr::isp7::DataInfo info) { return info.id == nodeid; });
      auto imginfo = std::find_if(
          spCtrlJob->mInfoSet.begin(), spCtrlJob->mInfoSet.end(),
          [&](pipemgr::isp7::DataInfo info) { return info.id == nodeid; });
      if (datainfo != rData.end()) {
        datainfo->crop_region = crop_region;
        imginfo->crop_region = crop_region;
        msg << "Nodeid[" << nodeid << "]= Crop(" << crop_region.p.x << ","
                << crop_region.p.y << "," << crop_region.s.w << "x"
                << crop_region.s.h << ") ";
      }
      spCtrlJob->mbOverrideP1Crop = true;
    }
  }
  const auto str = msg.str();
  if (ZOCLatest.isZoomSettingOverride) {
    LL0("isDoZoomOverride %d, en:1, req(cur:%d, latest:%d, diff: %d)"
        ", zoomRatio %.2f->%.2f! crop : %s", spCtrlJob->mbOverrideP1Crop,
        ZOCRequest.requestNo, ZOCLatest.requestNo,
        ZOCLatest.requestNo - ZOCRequest.requestNo, ZOCRequest.zoomRatio,
        ZOCLatest.zoomRatio, str.c_str());
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Common::doDeQ(const PipeJob_T& pipeJob) {
  U_if(!mspExeCtx || !(mspExeCtx->mspPipeDrv)) return;
  //
  auto jobState = pipeJob.job_state;
  uint32_t readout = (uint32_t)(CamBufOutState::undefined);
  jobid_t jid = pipeJob.getJobId();
  bool needDrop = false;
  bool lastDeque = false;
  if (jobState == pipemgr::isp7::JOB_DONE) {  // OK/NO_ERROR
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
    {
      std::lock_guard l(mspExeCtx->mTbMapMtx);
      if (auto it = mspExeCtx->mTbMap.find(jid);
          it != mspExeCtx->mTbMap.end()) {
        mspExeCtx->mTbMap.erase(it);
      } else {
        MY_LOGW("Cannot find job (" JID_STR ") from TbMap", JID_NUM(jid));
      }
      if (mspExeCtx->mTbMap.size() > 10) {
        std::stringstream msg;
        for (const auto& item : mspExeCtx->mTbMap) {
          msg << item.first << " ";
        }
        const auto str = msg.str();
        MY_LOGA(false, "TbMap leaks, please check id: %s", str.c_str());
      }
    }
#endif

    if (auto reqId = JOB2REQ(jid); reqId >= 0) {
      CAM_TRACE_F_ASYNC_END(LOG_LV1, "Cam:%d@P1-ENQ-DEQ|%d|FrameNo:%d",
      mspExeCtx->mSensorID, reqId, reqId);

      CAM_TRACE_F_ASYNC_BEGIN(LOG_LV0,  // Default on
        "Cam:%d@P1-PostHandleTime|%d|FrameNo:%d",
        mspExeCtx->mSensorID, reqId, reqId);
    }

    remount(JobOperation::Cfg(QueType::Process, QueType::Readout, jid));
    LL2("DEQ_ALL (" JID_STR ")", JID_NUM(jid));
    if (mspExeCtx->mbIsRawSwitching.load(std::memory_order_acquire)) {
      lastDeque = mspExeCtx->doRawSwitchOff();
    }
    readout |= (uint32_t)(CamBufOutState::ready_all_bit);
  } else if (jobState ==
                    pipemgr::isp7::JOB_UNDONE) {  // meta_1 readout ready
    remount(JobOperation::Cfg(QueType::Process, jid));
    readout |= (uint32_t)(CamBufOutState::ready_bit);
  } else {
    auto reqId = JOB2REQ(jid);
    CAM_TRACE_F_ASYNC_END(LOG_LV1, "Cam:%d@P1-ENQ-DEQ|%d|FrameNo:%d",
    mspExeCtx->mSensorID, reqId, reqId);
    mspExeCtx->mReadoutResult.store(jobState, std::memory_order_release);
    mJobOp.revoke();
    LL0(LOG_TAG_DEQ "-FAIL ERR(%d)", jobState);
    return;
  }
  {
    std::lock_guard lock(mspExeCtx->mPrivateDmaMapMtx);
    for (auto const& data : pipeJob.node_data) {
      if (data.frame_done == pipemgr::isp7::FRAME_UNDONE
          || (jobState == pipemgr::isp7::JOB_UNDONE
              && data.id != pipemgr::isp7::NODE_ID_META_STATS_1
              && data.id != pipemgr::isp7::NODE_ID_EXTMETA_STATS_0)) {
        continue;
      }
      if (auto it = mspExeCtx->mPrivateDmaMap.find(data.id);
          it != mspExeCtx->mPrivateDmaMap.end()
          && mspExeCtx->mvStoreBuf[it->second] != nullptr) {
        readout |= 0x1u << it->second;
      } else if (data.frame_done == pipemgr::isp7::FRAME_DONE_ERROR) {
        LL1("DEQ_WARN (" JID_STR "), nodeId(%d), frame_done(%d)",
            JID_NUM(jid), (int32_t)data.id, (int32_t)data.frame_done);
        needDrop = true;
      }
    }
  }
  LL2("DEQ_bit[0x%X] (" JID_STR ")", readout, JID_NUM(pipeJob.getJobId()));
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    mspExeCtx->useQue(QueType::Prepare).dump();
    mspExeCtx->useQue(QueType::Process).dump();
    mspExeCtx->useQue(QueType::Readout).dump();
    mspExeCtx->useQue(QueType::Abandon).dump();
    return;
  }
  // set raw switch off last deque frame
  spJob->mbRawSwitchLastDeq = lastDeque;
  // If buffer's content is something wrong, we drop the result.
  if (needDrop) {
    if (auto& job = spJob->mspCtrlJob)
      job->mStatus = CamCtrlJob::JOB_ERROR;
  }
  if (auto& job = spJob->mspCtrlJob;
      spJob->mPipeJob.isSen() && pipeJob.hwDebugStatus != 0
      && job != nullptr) {
    job->hwDebugStatus = pipeJob.hwDebugStatus;
  }
  // get p1reg dump vector
  if (jobState == pipemgr::isp7::JOB_DONE && spJob->mspCtrlJob) {
    spJob->mspCtrlJob->mopP1Reg =
      std::move(pipeJob.regDumpData_);
    if (spJob->mspCtrlJob->mopP1Reg)
      LL1("get p1reg dump size(%zu)", spJob->mspCtrlJob->mopP1Reg->size());
  }
  //
  {
    readout |= spJob->getReadoutState();
    spJob->setReadoutState(readout);
    if (CAM_BIT(readout, (uint32_t)(CamBufOutState::ready_bit))) {
      spJob->mPipeJob.data() = pipeJob.node_data;  // for Pass-STT
      if (mLog.Lv >= LOG_LV2) {
        uint32_t dump_option = (uint32_t)(CamJobDumpOption::pipe_node_data);
        spJob->dump(LOG_TAG_DEQ, nullptr, dump_option);
      }
    }
    // dump after done
    if (CAM_BIT(readout, (uint32_t)(CamBufOutState::ready_all_bit))) {
      if (mLog.Lv >= LOG_LV1)
        [[maybe_unused]] auto rGTD = gettimeofday(&(spJob->mTvDeQ), NULL);
      if (mspExeCtx->mMaxVhdrExpNum > 1 &&
          mspExeCtx->mType != CAM_CTRL_TYPE_ODT) {
        spJob->mPipeJob.senPipeJob().hdrTimeStamp =
            pipeJob.hdrTimeStamp;
      }
      spJob->updateControlResult();
      if (mLog.Lv >= LOG_LV1) {
        uint32_t dump_option = (uint32_t)(CamJobDumpOption::pipe_node_data) |
                               (uint32_t)(CamJobDumpOption::drv_duration);
        if (mLog.Lv >= LOG_LV2)
          dump_option |= (uint32_t)(CamJobDumpOption::ctrl_info_set);
        spJob->dump(LOG_TAG_DEQ, nullptr, dump_option);
      }
#if CC_CFG_ENABLE_TIMER_FOR_BUF_WHILE_QUEUING
      U_if(ExeMonitor::isEn(mLog)) {
        for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
          std::shared_ptr<StorageBuffer::Subscriber>& rspSub =
              spJob->mvSubBuf[t];
          if (!rspSub)
            continue;
          if (rspSub->hasTimerWithAttr(EXE_ATTR_MODULE_DRV))
            rspSub->timerOff();
        }
      }
#endif
    }
    if (mLog.Lv >= LOG_LV1) {
      readout = spJob->getReadoutState();
      uint32_t pass_buf = spJob->getPassBufState();
      if (CAM_BIT(readout, (uint32_t)(CamBufOutState::ready_bit))) {
        for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
          uint32_t buf_bit = (uint32_t)(0x1 << t);
          if (CAM_BIT(readout, buf_bit)) {
            if (CAM_BIT(pass_buf, buf_bit))
              continue;
            if (spJob->mvSubBuf[t])
              spJob->mvSubBuf[t]->
                  updateBufState(CAM_BUF_CAMCTRL, t, spJob->id());
          }
        }
      }
    }
  }
}

/******************************************************************************
*
******************************************************************************/
void SubOperation_Common::validateExpFusNum(const SpJob& spJob) {
  if (mspExeCtx->mMaxVhdrExpNum > 1 && spJob->mbHintOnReady &&
      spJob->mbDolFusEnable && spJob->mbVhdrFusEnable) {
    if (spJob->mPipeJob.isSen()) {
      auto expNum = spJob->mPipeJob.setting().sensor_setting.exposure.cnt;
      auto fusNum = spJob->mIspStatus[mtk::isphal::kISPStatus_FUS_ON];
      if (expNum == 0) {  // check with initial setting
        expNum = mspExeCtx->mSensorCtrl.exposure.cnt;
      }
      if ((expNum > 1 && !fusNum) || (expNum == 1 && fusNum)) {
        MY_LOGE("VHDR fus(%d) and exp(%d) num mismatch", fusNum, expNum);
        MY_LOGA(false, "MISMATCH VHDR fus and exp num");
      }
    }
  }
}

/******************************************************************************
*
******************************************************************************/
pipemgr::isp7::FrameSyncSwitch SubOperation_Common::getFrameSyncSwitchType(
    const SpJob& spJob,
    const std::shared_ptr<CamCtrlJob>& spCtrlJob) {
  bool isBypass = false;
  auto frameSync = mspExeCtx->mspCamAgent->prepareEnqJob(
                            mspExeCtx->mSensorID, spJob->mFrmId,
                            spCtrlJob->mMetaSet[0]->halMeta,
                            isBypass);
  if (isBypass)
    return frameSync;
  // Set frameSync off condition: ae line time > max frame line time
  if (mspExeCtx->mopSensorMode.has_value()) {
    auto& rSetting = spJob->mPipeJob.setting().sensor_setting;
    uint64_t aeExpLine =
      rSetting.exposure.table[AE_EXP_MODE_NE_T].exposure_line;
    int32_t fineIntegLine = 0;
    if (auto it = mspExeCtx->mFineIntegLineMap.find(
        mspExeCtx->mopSensorMode.value());
        it != mspExeCtx->mFineIntegLineMap.end()) {
      fineIntegLine = it->second;
      aeExpLine = fineIntegLine != 0 ? (aeExpLine - fineIntegLine) / 1000 :
                                       aeExpLine;
    }
    if (auto it = mspExeCtx->mMaxFrameLengthMap.find(
        mspExeCtx->mopSensorMode.value());
        it != mspExeCtx->mMaxFrameLengthMap.end()) {
      if (it->second < aeExpLine) {
        frameSync = pipemgr::isp7::FRAME_SYNC_OFF;
        mspExeCtx->mbFrameSyncOff = true;
        LL0("Set frame sync off, mode(%d) maxFL(%" PRIu32 ") "
            "aeFL(%" PRIu64 ") fineL(%" PRId32 ")",
            it->first, it->second, aeExpLine, fineIntegLine);
        return frameSync;
      } else if (it->second >= aeExpLine && mspExeCtx->mbFrameSyncOff) {
        frameSync = mspExeCtx->mspCamAgent->getLastSyncSwitchStatus(
          mspExeCtx->mSensorID);
        mspExeCtx->mbFrameSyncOff = false;
        LL0("Reset frame sync off,fs(%u) mode(%d) maxFL(%" PRIu32 ") "
            "aeFL(%" PRIu64 ") fineL(%" PRId32 ")",
            static_cast<pipemgr::isp7::FrameSyncSwitch>(frameSync),
            it->first, it->second, aeExpLine, fineIntegLine);
      }
    }
  }
  // Set VHDR frameSync
  if (mspExeCtx->mMaxVhdrExpNum > 1 && spCtrlJob->mValidExpNum > 1 &&
      frameSync == pipemgr::isp7::FRAME_SYNC_ON_NORMAL) {
    switch (mspExeCtx->mExposureBase) {
      case camsys::camcoordinator::SYNC_EXP_BASE_SE:
      {
        frameSync = static_cast<pipemgr::isp7::FrameSyncSwitch>(
                    frameSync | pipemgr::isp7::FRAME_SYNC_ALN_SE);
        break;
      }
      case camsys::camcoordinator::SYNC_EXP_BASE_LE:
      {
        frameSync = static_cast<pipemgr::isp7::FrameSyncSwitch>(
                    frameSync | pipemgr::isp7::FRAME_SYNC_ALN_LE);
        break;
      }
      default:
      {
        LL2("Cannot get correct vhdr exposure base, "
            "use default instead.");
        break;
      }
    }
    mspExeCtx->mspCamAgent->updateCamctrlFrameSyncMode(
      mspExeCtx->mSensorID, frameSync);
  }
  return frameSync;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// SubOperation_Isp
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Isp::getTuning(void) {
  U_if(!mspHandleIsp) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  if (spJob->getTuningReady()) {
    LL3("Tuning-Got return");
    return;
  }
  // std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  // U_if (!spCtrlJob) { LL0("NO-CtrlJob"); return; }
  std::shared_ptr<StorageBuffer::Subscriber>& spSub =
      spJob->mvSubBuf[CAM_BUF_CFG];
  U_if(!spSub) {
    LL0("NO-SubInCtrl");
    return;
  }
  if (mLog.Lv >= LOG_LV1) {
    spJob->mvSubBuf[CAM_BUF_CFG]->updateBufState(CAM_BUF_ISPHAL, CAM_BUF_CFG,
        spJob->id());
  }
  mtk::isphal::IspTuningBufferP1 tuning_data;
  generateColorSpace(spJob, tuning_data);
  mtk::isphal::Buffer regBuf1(
      (intptr_t)(spSub->getAddr()),  // (&(info.va->data)),
      spSub->getFd(), spSub->getOffset(), spSub->getSize());
  tuning_data.p1_meta_buffer = regBuf1;
  generateImgoOutImage(spJob, tuning_data);
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  if (mspExeCtx->mMode == CAM_CTRL_MODE_NORMAL) {
    mtk::isphal::IspTuningCamsysControl ctrl;
    ctrl.fgDue = (spJob->mbHintOnReady) ? (false) : (true);
    ctrl.fgForce = false;
    if (spJob->mopSensorMode.has_value()) {
      auto CamsysInfo = mspExeCtx->vCamsysInfoMap.find(*spJob->mopSensorMode);
      if (CamsysInfo != mspExeCtx->vCamsysInfoMap.end()) {
        ctrl.cac_in_size.width = CamsysInfo->second.size_after_frz.width;
        ctrl.cac_in_size.height = CamsysInfo->second.size_after_frz.height;
      }
    }
    if (!spCtrlJob) {
      LL2("NO-CamCtrlJob as Pad - on_ready:%d", spJob->mbHintOnReady);
      std::vector<mtk_hal3a_metaset*> vMetaSet;  // send an empty MetaSet
      ctrl.fgForce = true;  // fgForce is true while MetaSet is empty as Pad
      mspHandleIsp->getTuning(spJob->mFrameNumSet, spJob->m3aFrmId, vMetaSet,
                              ctrl, tuning_data);
    } else {
      tuning_data.raw_in_from_vpu_select_info = reinterpret_cast<uint8_t*>(
          &spJob->mPipeJob.portSelectorApuOut());
      tuning_data.raw_out_select_info = reinterpret_cast<uint8_t*>(
          &spJob->mPipeJob.portSelector());
      mspHandleIsp->getTuning(spJob->mFrameNumSet, spJob->m3aFrmId,
                              spCtrlJob->mMetaSet, ctrl, tuning_data);
    }
    spJob->mIspStatus = tuning_data.isp_status;
  } else if (mspExeCtx->mMode == CAM_CTRL_MODE_OFFLINE) {
    MY_LOGD("CAM_CTRL_MODE_OFFLINE getTuningResultant");
    tuning_data.raw_in_from_vpu_select_info = reinterpret_cast<uint8_t*>(
        &spJob->mPipeJob.portSelectorApuOut());
    tuning_data.raw_out_select_info = reinterpret_cast<uint8_t*>(
        &spJob->mPipeJob.portSelector());
    U_if(!spCtrlJob) FTL_RET(RET_VOID);
    mspHandleIsp->getTuningResultant(spCtrlJob->mSensorId, spJob->id(),
                                     spCtrlJob->mTuneCtrlMetaSetEx,
                                     spCtrlJob->mTuneCtrlMetaSet, tuning_data,
                                     spCtrlJob->mTuneResultMetaSet);
  }
  spJob->setTuningReady(true);
  if (mLog.Lv >= LOG_LV1) {
    spJob->mvSubBuf[CAM_BUF_CFG]->updateBufState(CAM_BUF_CAMCTRL, CAM_BUF_CFG,
        spJob->id());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Isp::getTuningResult(void) {
  U_if(!mspHandleIsp) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  U_if(spJob->getTuningResultDone()) {
    LL2("TuningResultDone");
    return;
  }
  //
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  U_if(!spCtrlJob) {
    LL0("NO-CtrlJob");
    return;
  }
  U_if(spCtrlJob->mMetaSet.empty()) return;
  ScopeLog_MetaSetCnt cnt_log(mLog, __FUNCTION__, spCtrlJob->mMetaSet[0]);
  // get AAO storage buffer subscriber
  U_if(CAM_BUF_META0 >= CAM_BUF_NUM) {
    LL3("CAM_BUF_META0 exceed CAM_BUF_NUM limit.");
    return;
  }
  // check aao buffer is on
  U_if(!spJob->isBufOn(CAM_BUF_META0)) {
    LL3("AAO buffer is not on.");
    return;
  }
  std::shared_ptr<StorageBuffer::Subscriber> spSubAao =
      spJob->mvSubBuf[CAM_BUF_META0];
  U_if(!spSubAao) {
    LL3("return Buf[%d] spSubAao(%p)" JID_STR, CAM_BUF_META0,
        spSubAao.get(), JID_NUM(spJob->id()));
    return;
  }
  //
  mspHandleIsp->getResult(spJob->mFrameNumSet, spCtrlJob->mMetaSet,
      spSubAao);
  spJob->setTuningResultDone(true);
  LL3("MetaSet_size:%zu", spCtrlJob->mMetaSet.size());
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Isp::reConfig(void) {
  U_if(!mspHandleIsp) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  U_if(!spCtrlJob) {
    LL0("NO-CtrlJob");
    return;
  }
  if (spCtrlJob && spCtrlJob->mSeamlessSwitchSensorMode != -1) {
    HandleIspReCfg re_cfg;
    re_cfg.seamless_sensor_mode = spCtrlJob->mSeamlessSwitchSensorMode;
    re_cfg.target_sensor_w = spCtrlJob->mTargetSensorSize.w;
    re_cfg.target_sensor_h = spCtrlJob->mTargetSensorSize.h;
    re_cfg.appMeta = spCtrlJob->mMetaSet[0]->appMeta;
    re_cfg.halMeta = spCtrlJob->mMetaSet[0]->halMeta;
    mspHandleIsp->reConfig(re_cfg);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
SubOperation_Isp::
generateColorSpace(SpJob& spJob, mtk::isphal::IspTuningBufferP1& data) {
  // if (spJob->getIsShadow()) return;
  auto& spCtrlJob = spJob->mspCtrlJob;
  if (!spCtrlJob) return;
  auto& infoSet = spCtrlJob->mInfoSet;
  for (const auto& item : infoSet) {
    if (!item.img_buf) continue;
    // only yuv domain dma need to fill colorspace
    if (item.id == pipemgr::isp7::NODE_ID_MAIN_STREAM
        || item.id == pipemgr::isp7::NODE_ID_SVIMGO_1
        || item.id == pipemgr::isp7::NODE_ID_RAWI_2)
      continue;
    data.out_image.emplace_back(
        std::make_pair(
        mtk::isphal::ImageBuffer(item.dst_size.w, item.dst_size.h,
        std::atoi(IMAGE_FORMAT_TO_BITS(item.img_buf->getImgFormat())),
        mtk::isphal::kImageDomainYUV,
        static_cast<mcam::Dataspace>(item.img_buf->getColorSpace())), item.id));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
SubOperation_Isp::
generateImgoOutImage(SpJob& spJob, mtk::isphal::IspTuningBufferP1& data) {
  auto& spCtrlJob = spJob->mspCtrlJob;
  if (!spCtrlJob) return;
  auto& infoSet = spCtrlJob->mInfoSet;
  for (const auto& item : infoSet) {
    if (!item.img_buf) continue;
    // only imgo domain dma need to fill out_image
    if (item.id != pipemgr::isp7::NODE_ID_MAIN_STREAM)
      continue;
    auto& size = item.img_buf->getImgSize();
    // va = 0
    mtk::isphal::Buffer buf =
        mtk::isphal::Buffer(0, item.img_buf->getPlaneFD(0),
                            item.img_buf->getBufOffsetInBytes(0),
                            item.img_buf->getBufSizeInBytes(0),
                            static_cast<NSCam::EImageFormat>(
                              item.img_buf->getImgFormat()));
    data.out_image.emplace_back(
        std::make_pair(
        mtk::isphal::ImageBuffer(size.w, size.h,
        std::atoi(IMAGE_FORMAT_TO_BITS(item.img_buf->getImgFormat())),
        mtk::isphal::kImageDomainBayer, buf), item.id));
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// SubOperation_Aaa
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aaa::notifyStartOfFrame(void) {
  U_if(!mspExeCtx) return;
  mtk_hal3a_sof_info info;
  info.sof_id = mspExeCtx->getLastSofSn();
  if (mspHandleAaa)
    mspHandleAaa->notifyStartOfFrame(info);
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aaa::setControl(void) {
  U_if(!mspHandleAaa) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  if (spJob->mIs3aNeedPad || spJob->isPreDummyFrame()) {
    return;
  }
  // execute setControl as PadJob
  if (spJob->mupPadMetaSet) {
    std::vector<jobid_t> vFrameNumSet;
    vFrameNumSet.push_back(spJob->id());
    std::vector<mtk_hal3a_metaset*> vMetaSet;
    vMetaSet.push_back(spJob->mupPadMetaSet.get());
    mspHandleAaa->setControl(vFrameNumSet, vMetaSet);
    LL2("PadJob-setControl" JID_STR, JID_NUM(spJob->id()));
    return;
  }
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  U_if(!spCtrlJob) {
    LL0("NO-CtrlJob");
    return;
  }
  U_if(spCtrlJob->mMetaSet.empty()) {
    LL0("NO-CtrlJob-MetaSet" JID_STR, JID_NUM(spJob->id()));
    return;  // for Request JOb but no MetaSet, skip this operation
  }
  //
  auto ret = mspHandleAaa->setControl(spJob->mFrameNumSet, spCtrlJob->mMetaSet);
  spJob->mDirectEnQ = (ret == 1);
  LL3("MetaSet_size:%zu", spCtrlJob->mMetaSet.size());
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aaa::getSetting(void) {
  U_if(!mspHandleAaa) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  if (spJob->getSettingReady()) {
    LL3("Setting-Got return");
    return;
  }
  std::shared_ptr<StorageBuffer::Subscriber>& spSub_mraw =
      spJob->mvSubBuf[CAM_BUF_MRAW_CFG];
  // pre dummy pad job
  // use mPreDummySettingId to get 3a/isp setting
  if (spJob->isPreDummyFrame()) {
    spJob->mFrameNumSet = {spJob->mPreDummySettingId};
  }
  size_t frame_size = spJob->mFrameNumSet.size();
  U_if(spJob->mvpSetting.size() != frame_size) {
    MY_LOGA(false, "mvpSetting size doesn't equal frame_size");
    return;
  }
  std::vector<mtk_hal3a_setting*> vSetting;
  vSetting.reserve(frame_size);
  for (size_t i = 0; i < frame_size; i++) {
    auto spSetting = &spJob->mvpSetting[i];
    U_if(!spSetting) {
      MY_LOGA(false, "NO-mtk_hal3a_setting");
      return;
    }
    [[maybe_unused]] auto rSet =
      memset(spSetting, 0, sizeof(mtk_hal3a_setting));
    if (!(spJob->mbTrivialAaaSetting)) {
      std::shared_ptr<StorageBuffer::Subscriber>& spSub =
          spJob->mvSubBuf[CAM_BUF_CFG];
      U_if(!spSub) {
        LL0("NO-SubInCtrl");
        return;
      }
      if (mLog.Lv >= LOG_LV1) {
        spJob->mvSubBuf[CAM_BUF_CFG]->
            updateBufState(CAM_BUF_AAAHAL, CAM_BUF_CFG, spJob->id());
      }
      spSetting->raw_meta_va = spSub->getAddr();
      spSetting->raw_meta_buffer_size = spSub->getSize();
    }  // else spSetting->raw_meta is 0
    U_if(!spJob->mPipeJob.isSen()) {
      LL0("NOT-SensorPipeJob");
      return;
    }
    spSetting->driver_setting =
        static_cast<PipeJobSetting_T*>(&(spJob->mPipeJob.setting()));
    if (spSub_mraw) {
      for (uint32_t j = 0; j < spSub_mraw->getSubSize(); ++j) {
        if (mLog.Lv >= LOG_LV1) {
          spJob->mvSubBuf[CAM_BUF_MRAW_CFG]->updateBufState(CAM_BUF_AAAHAL,
              CAM_BUF_CFG, spJob->id());
        }
        spSetting->mraw_meta[spSub_mraw->getFeatureType(j)] =
            (reinterpret_cast<mtk_cam_uapi_meta_mraw_stats_cfg*>(
                spSub_mraw->getAddr(j)));
      }
    }
    //
    auto& settingPdeInfo = spSetting->pde_info;
    auto& settingCacInfo = spSetting->cac_info;
    if (mspExeCtx != nullptr && spJob->mopSensorMode.has_value()) {
      auto pdiIt = mspExeCtx->mPdiSizeMap.find(*spJob->mopSensorMode);
      if (pdiIt != mspExeCtx->mPdiSizeMap.end()) {
        settingPdeInfo.pdi_table_size = pdiIt->second;
      }
      auto pdoIt = mspExeCtx->mPdoSizeMap.find(*spJob->mopSensorMode);
      if (pdoIt != mspExeCtx->mPdoSizeMap.end()) {
        settingPdeInfo.pdo_max_size = pdoIt->second;
      }
      auto caciIt = mspExeCtx->mCaciSizeMap.find(*spJob->mopSensorMode);
      if (caciIt != mspExeCtx->mCaciSizeMap.end()) {
        settingCacInfo.caci_table_size = caciIt->second;
      }
      std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
      if (spCtrlJob && spCtrlJob->mSeamlessSwitchSensorMode != -1) {
        auto CamsysInfo =
            mspExeCtx->vCamsysInfoMap.find(*spJob->mopSensorMode);
        if (CamsysInfo != mspExeCtx->vCamsysInfoMap.end()) {
          mspHandleAaa->setCamsysInfo(CamsysInfo->second);
        }
      }
    } else {
      MY_LOGW("mspExeCtx == nullptr");
    }
    vSetting.emplace_back(spSetting);
  }
  bool ready = spJob->mbHintOnReady;
  int32_t res = mspHandleAaa->getSetting(spJob->mFrameNumSet, ready, vSetting,
      spJob->mPadJobId);
  if (vSetting.size() > 0) {
    spJob->mAi3aoCrop = vSetting[0]->ai3ao_crop;
    spJob->m3aFrmId = vSetting[0]->request_id;
  }
  if (res >= 0) {
    spJob->setSettingReady(true);
    if (mLog.Lv >= LOG_LV1) {
      if (spJob->mvSubBuf[CAM_BUF_CFG]) {
        spJob->mvSubBuf[CAM_BUF_CFG]->updateBufState(CAM_BUF_CAMCTRL,
            CAM_BUF_CFG, spJob->id());
      }
      if (spJob->mvSubBuf[CAM_BUF_MRAW_CFG]) {
        spJob->mvSubBuf[CAM_BUF_MRAW_CFG]->updateBufState(CAM_BUF_CAMCTRL,
            CAM_BUF_MRAW_CFG, spJob->id());
      }
    }
  } else {
    LL1("AAA[%d]::getSetting=(%d) " JID_STR, ready, res, JID_NUM(spJob->id()));
  }
  spJob->mIs3aNeedPad = res < 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aaa::getSettingResult(void) {
  U_if(!mspHandleAaa) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  U_if(spJob->getSettingResultDone()) {
    LL2("SettingResultDone");
    return;
  }
  //
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  U_if(!spCtrlJob) {
    LL0("NO-CtrlJob");
    return;
  }
  //
  U_if(spCtrlJob->mMetaSet.empty()) return;
  ScopeLog_MetaSetCnt cnt_log(mLog, __FUNCTION__, spCtrlJob->mMetaSet[0]);
  mspHandleAaa->getResult(spJob->mFrameNumSet, spCtrlJob->mMetaSet);
  spJob->setSettingResultDone(true);
  LL3("MetaSet_size:%zu", spCtrlJob->mMetaSet.size());
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aaa::passSttBuffer(void) {
  U_if(!mspExeCtx) return;
  U_if(!mspHandleAaa) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  U_if(spJob->mFrameNumSet.size() == 0) {
    LL0("meta FrameNumSet.size() == 0");
    return;
  }
  if (spJob->isPreDummyFrame()) {
    return;
  }
  //
  uint32_t readout = spJob->getReadoutState();
  uint32_t pass_buf = spJob->getPassBufState();
  uint32_t need_pass = 0;
  if (CAM_BIT(readout, (uint32_t)(CamBufOutState::ready_bit))) {
    for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
      uint32_t buf_bit = (uint32_t)(0x1 << t);
      if (CAM_BIT(readout, buf_bit)) {
        if (CAM_BIT(pass_buf, buf_bit))
          continue;  // already passed
        if (spJob->isBufOn(t) && spJob->isBufAttrib(t, BufAtt::Group_Aaa)) {
          pass_buf |= buf_bit;
          need_pass |= buf_bit;
        }
      }
    }
    spJob->setPassBufState(pass_buf);
    mspHandleAaa->passSttBuffer(spJob->id(), spJob->mFrameNumSet,
        spJob->mvSubBuf, mspExeCtx->mvStoreBuf, need_pass,
        spJob->mPipeJob.data());
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aaa::setNotifyDone(void) {
  //
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  spJob->setSettingNotifyDone(true);
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aaa::recycleSttBuffer(void) {
  U_if(!mspExeCtx) return;
  U_if(!mspHandleAaa) return;
  //
  for (uint32_t t = CAM_BUF_1ST; t < CAM_BUF_NUM; t++) {
    if (!(mspExeCtx->mvStoreBuf[t]))
      continue;
    auto& spExp = mspExeCtx->mvStoreBuf[t]->mspExport;
    if (!spExp)
      continue;
#if 0
    std::vector<intptr_t> vAddr;
    size_t cnt = spExp->getRetrieverAddr(vAddr);  // vAddr clear here
    for (size_t i = 0; i < cnt; i++)
      mspHandleAaa->recycleSttBuffer(t, vAddr[i]);
#endif
    spExp->removeWithRetriever();
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
bool SubOperation_Aaa::available(void) {
  return (mspHandleAaa) ? mspHandleAaa->availableForNextRequest() : (false);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// SubOperation_Aiseg
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aiseg::passAi3aoBuffer(void) {
  U_if(!mspExeCtx) return;
  U_if(!mspHandleAiseg) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  U_if(spJob->mFrameNumSet.size() == 0) {
    LL0("meta FrameNumSet.size() == 0");
    return;
  }
  //
  if (spJob->isPreDummyFrame()) {
    return;
  }
  uint32_t readout = spJob->getReadoutState();
  uint32_t pass_buf = spJob->getPassBufState();
  if (CAM_BIT(readout, (uint32_t)(CamBufOutState::ready_bit))) {
    uint32_t t = CAM_BUF_AIAWB;
    uint32_t buf_bit = (uint32_t)(0x1 << t);
    if (CAM_BIT(readout, buf_bit)) {
      if (CAM_BIT(pass_buf, buf_bit))
        return;  // already passed
      if (spJob->isBufOn(t) && spJob->isBufAttrib(t, BufAtt::Group_Aiseg)) {
        //
        auto& spSub = spJob->mvSubBuf[t];
        auto& spBuf =
            mspExeCtx->mvStoreBuf[t];
        U_if(!spSub || !spBuf) {
          LL3("return Buf[%d] spSub(%p) spBuf(%p)" JID_STR, t, spSub.get(),
              spBuf.get(), JID_NUM(spJob->id()));
          return;
        }
        auto& spExp = spBuf->mspExport;
        U_if(!spExp) {
          LL3("return Buf[%d] spExp(%p)" JID_STR, t, spExp.get(),
              JID_NUM(spJob->id()));
          return;
        }
        spExp->enroll(spJob->mFrameNumSet[0], t, spSub);

        PipeJobData_T& rData = spJob->mPipeJob.data();
        MRect r1Crop, r3Crop;
        bool bFindR1 = false, bFindR3 = false;

        for (auto const& n : rData) {
          if (n.id == pipemgr::isp7::NODE_ID_YUVO_1) {  // get YUVO_R1 crop
            r1Crop = n.crop_region;
            bFindR1 = true;
          } else if (n.id == pipemgr::isp7::NODE_ID_YUVO_3) {  // YUVO_R3 crop
            r3Crop = n.crop_region;
            bFindR3 = true;
          }
          if (bFindR1 && bFindR3) {
            break;
          }
        }

        std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
        U_if(!spCtrlJob) {
          LL0("NO-CtrlJob");
          return;
        }
        U_if(spCtrlJob->mMetaSet.empty()) return;

        if (!bFindR1)
          r1Crop = spCtrlJob->mYuvR1Crop;
        if (!bFindR3)
          r3Crop = spCtrlJob->mYuvR3Crop;

        PassingAi3aData data;
        data.mReqId = spJob->id();
        data.mBufVa = reinterpret_cast<void*>(spSub->getAddr(0));
        data.mImgFd = spSub->getFd(0);
        data.mR1Crop = r1Crop;
        data.mR3Crop = r3Crop;
        data.mAppMeta = &(spCtrlJob->mMetaSet[0]->appMeta);
        data.mHalMeta = &(spCtrlJob->mMetaSet[0]->halMeta);
        mspHandleAiseg->passAi3aoBuffer(data);
        //
        pass_buf |= buf_bit;
        spJob->setPassBufState(pass_buf);
      }
    }
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aiseg::queryAi3aoCrop(void) {
  U_if(!mspHandleAiseg) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  mspHandleAiseg->queryAi3aoCrop(spJob->mAi3aoCrop);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void SubOperation_Aiseg::reConfig(void) {
  U_if(!mspHandleAiseg) return;
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
  U_if(!spCtrlJob) {
    LL0("NO-CtrlJob");
    return;
  }
  if (spCtrlJob && spCtrlJob->mSeamlessSwitchSensorMode != -1) {
    HandleAisegReCfg re_cfg;
    re_cfg.target_sensor_w = spCtrlJob->mTargetSensorSize.w;
    re_cfg.target_sensor_h = spCtrlJob->mTargetSensorSize.h;
    re_cfg.appMeta = spCtrlJob->mMetaSet[0]->appMeta;
    re_cfg.halMeta = spCtrlJob->mMetaSet[0]->halMeta;
    mspHandleAiseg->reConfig(re_cfg);
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamOperation
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation::onEnQ(void) {
  //
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  if (!mJobOp.ready()) {
    if (!spJob->getBufInfoReady()) {
      LL2("forced-to-acquire-BufInfo" JID_STR, JID_NUM(spJob->id()));
      mSubOpCommon.acquireBufInfo();
    }
  }
  if (!mSubOpCommon.doEnQ()) {
    mJobOp.revoke();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool CamOperation::onDeQ(const PipeJob_T& pipeJob) {
  U_if(!mspExeCtx) return false;
  //
  uint32_t readout = (uint32_t)(CamBufOutState::undefined);
  int32_t id = -1;

  mJobOp.revoke();  // before doDeQ, revoke previous job result
  mSubOpCommon.doDeQ(pipeJob);
  //
  SpJob& spJob = mJobOp.job();
  id =
    (id == -1 && spJob && spJob->mspCtrlJob) ? spJob->mspCtrlJob->mQid : id;
  if (spJob) {  // readout job is ready
    LL3("Readout-Size(%zu)-State(0x%x)" JID_STR, mspExeCtx->mReadoutQ.size(),
        spJob->getReadoutState(), JID_NUM(spJob->id()));
    readout = spJob->getReadoutState();
    inDeQ();
  } else {  // cannot DEQ OK, leave this loop and skip the remaining STT
    return false;
  }  // while ready_all, exit this function and back to cam-process
  if (!CAM_BIT(readout, (uint32_t)(CamBufOutState::ready_all_bit))) {
    return false;
  }
  return true;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamOperation_Simple
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Simple::onFrameStart(void) {
  askRequest();
  //
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL2("NO-Job");
    return;
  }
  spJob->setReceiveDone(true);  // no setCtrl, directly set true
  //
  mSubOpCommon.acquireBufInfo();
  mSubOpCommon.tryInformJobReady();
  LL3("JobEnQ.id(" JID_STR ").ready(%d) : BufInfo(%d) Tuning(%d) Setting(%d) ",
      JID_NUM(spJob->id()), mJobOp.ready(), spJob->getBufInfoReady(),
      spJob->getTuningReady(), spJob->getSettingReady());
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Simple::onPostResult(void) {
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Simple::onDirectlyProcess(void) {
  LL1(JID_STR, JID_NUM(mJobOp.jobID()));
  if (mJobOp.job())
    mJobOp.job()->setReceiveDone(true);  // no setCtrl, directly set true
  mSubOpCommon.acquireBufInfo();
  if (mJobOp.ready()) {
    if (!mSubOpCommon.doEnQ()) {
      mJobOp.revoke();
    }
  } else {
    mJobOp.revoke();  // JobOp cancel
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Simple::askRequest(void) {
  mSubOpCommon.askNextRequest();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamOperation_Trivial
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Trivial::onEnQ(void) {
  mSubOpAaa.getSetting();
  CamOperation_Simple::onEnQ();  // reuse CamOperation::onEnQ
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Trivial::onPostResult(void) {
  mSubOpAaa.getSettingResult();
  mSubOpCommon.updateFrameResult();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Trivial::onDirectlyProcess(void) {
  mSubOpAaa.getSetting();
  CamOperation_Simple::onDirectlyProcess();
  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamOperation_Offline
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Offline::onDirectlyProcess(void) {
  LL3(JID_STR, JID_NUM(mJobOp.jobID()));
  if (mJobOp.job())
    mJobOp.job()->setReceiveDone(true);  // no setCtrl, directly set true
  mSubOpCommon.acquireBufInfo();
  mSubOpIsp.getTuning();
  if (mJobOp.ready()) {
    if (!mSubOpCommon.doEnQ()) {
      mJobOp.revoke();
    }
  } else {
    mJobOp.revoke();  // JobOp cancel
  }
  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// CamOperation_Normal
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onEnQ(void) {
  //
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  //
  if (!mJobOp.ready()) {
    if (!spJob->getBufInfoReady()) {
      LL2("forced-to-acquire-BufInfo" JID_STR, JID_NUM(spJob->id()));
      mSubOpCommon.acquireBufInfo();
    }
    if (spJob->getBufInfoReady()) {
      // try an alternative setting/tuning only while buffer ready
      mSubOpAaa.getSetting();
      if (spJob->getSettingReady()) {
        mSubOpAiseg.reConfig();
        mSubOpAiseg.queryAi3aoCrop();
        mSubOpIsp.reConfig();
        mSubOpIsp.getTuning();
      }
    } else {
      LL2("JobEnQ.id(" JID_STR
          ").ready(%d) : BufInfo(%d) Tuning(%d) Setting(%d) ",
          JID_NUM(spJob->id()), mJobOp.ready(), spJob->getBufInfoReady(),
          spJob->getTuningReady(), spJob->getSettingReady());
      mJobOp.revoke();  // JobOp cancel
      return;
    }
  }
  //
  if (mspExeCtx->mbEarlyReply) {
    spJob->mPipeJob.setSyncId(spJob->mspCtrlJob->mSyncId);
  }
  //
  if (mJobOp.ready()) {
    if (mSubOpCommon.doEnQ()) {
      if (mspExeCtx->mbEarlyReply) {
        mSubOpAaa.getSettingResult();
        mSubOpIsp.getTuningResult();
        mSubOpCommon.informBufResult();
      }
      std::shared_ptr<ICamCtrlNotify> spCcNotify =
          mspExeCtx->mwpCamNotify.lock();
      L_if(spCcNotify) spCcNotify->enqueSubmission(spJob->mspCtrlJob);
    } else {
      mJobOp.revoke();
    }
  } else {
    mJobOp.revoke();  // JobOp cancel
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onFrameStart(void) {
  askRequest();
  mSubOpAaa.notifyStartOfFrame();
  //
  U_if(!mJobOp.job().get()) return;
  auto& spJob = mJobOp.job();
  if (spJob->mspCtrlJob) {
    CAM_TRACE_F_ASYNC_BEGIN(LOG_LV1, "Cam:%d@P1-ENQ|%d|FrameNo:%d",
      mspExeCtx->mSensorID, spJob->mspCtrlJob->mQid, spJob->mspCtrlJob->mQid);
  }
  mSubOpCommon.acquireBufInfo();
  mSubOpCommon.tryInformJobReady();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onControlSet(void) {
  mSubOpAaa.setControl();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onSettingReady(void) {
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL2("NO-Job");
    return;
  }
  mSubOpAaa.setNotifyDone();
  mSubOpAaa.getSetting();
  mSubOpAiseg.queryAi3aoCrop();
  if (spJob->getSettingReady())
    mSubOpIsp.getTuning();
  mSubOpCommon.tryInformJobReady();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onSttReturn(void) {
  mSubOpAaa.recycleSttBuffer();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onPostResult(void) {
  mSubOpAaa.getSettingResult();
  mSubOpIsp.getTuningResult();
  mSubOpAiseg.passAi3aoBuffer();
  mSubOpCommon.updateFrameResult();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onPassiveReady(void) {
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL2("NO-Job");
    return;
  }
  mSubOpAaa.setNotifyDone();
  mSubOpCommon.tryInformJobReady();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onDirectlyProcess(void) {
  LL1(JID_STR, JID_NUM(mJobOp.jobID()));
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL2("NO-Job");
    return;
  }
  mSubOpCommon.acquireBufInfo();
  mSubOpAaa.setControl();
  mSubOpAaa.getSetting();
  mSubOpAiseg.queryAi3aoCrop();
  mSubOpIsp.getTuning();
  spJob->setTuningReady(true);
  if (mJobOp.job() && mJobOp.ready()) {
    if (mSubOpCommon.doEnQ()) {
      std::shared_ptr<CamCtrlJob>& spCtrlJob = spJob->mspCtrlJob;
      U_if(!spCtrlJob) {
        LL2("NO-CtrlJob");
        return;
      }
    } else {
      mJobOp.revoke();
    }
  } else {
    mJobOp.revoke();  // JobOp cancel
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::inDeQ(void) {
  mSubOpAaa.passSttBuffer();
}  // override CamOperation.inDeQ()

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::askRequest(void) {
  U_if(!mspExeCtx) return;
  bool ref_result = true;  // check for AAA available result
  // if RequestRegulator exist, check by IRequestCondition in RequestRegulator
  if (!mspExeCtx->mspReqReg)
    ref_result = mSubOpAaa.available();  // otherwise, check here directly
  LL2("ref: AAA->available(%d) ref_result(%d)", mSubOpAaa.available(),
      ref_result);
  if (ref_result)
    mSubOpCommon.askNextRequest();
}

/******************************************************************************
 *
 ******************************************************************************/
void CamOperation_Normal::onHandlePostResult(void) {
  SpJob& spJob = mJobOp.job();
  U_if(!spJob) {
    LL0("NO-Job");
    return;
  }
  if (spJob->getSettingReady()) {
    mSubOpAaa.getSettingResult();
  }
  if (spJob->getTuningReady()) {
    mSubOpIsp.getTuningResult();
  }
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
