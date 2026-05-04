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

#include <memory>
#include <utility>

#include "../../../../hw/camsys/cam_ctrl/DataContext/ExecutionContext.h"
#include "../CamFlow/CamProcess.h"

#include "mtkcam-interfaces/utils/c2ps/IC2PSPerfCtrl.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ExecutionContext::PipeEvtListener
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
ExecutionContext::PipeEvtListener::PipeEvtListener(
    LogInfo const& rLog,
    std::shared_ptr<ExecutionContext>& rspExeCtx)
    : mLog(rLog) {
  // SHOW_LOG_INFO;
  LL0("self:%p rspExeCtx:%p", this, rspExeCtx.get());
  mwpExeCtx.reset();
  if (rspExeCtx.get())
    mwpExeCtx = rspExeCtx;
}

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::PipeEvtListener::onFrameSync(
    const pipemgr::isp7::SofEvent& event) {
  auto exeCtx = mwpExeCtx.lock();
  U_if(!exeCtx) {
    LL0("exeCtx is null");
    return;
  }
  U_if(!exeCtx->mspCamAgent->isNotifySof(exeCtx->mSensorID)) {
    LL0("Wait another streaming sensor enque async and sof, block this SOF");
    return;
  }
  U_if(!exeCtx->mRestreamingPadIsEnq.load(std::memory_order_acquire)) {
    LL0("Restreaming pad is not enqueued yet, block this SOF");
    return;
  }
  L_if(exeCtx->mspCamAgent)
    exeCtx->mspCamAgent->notifySOF(exeCtx->mSensorID, event.timestamp);
  auto msg = std::make_unique<camctrl::IEvtListener::Msg>(
      camctrl::IEvtListener::Msg::ID::ID_SOF);
  L_if(exeCtx->mspReqReg) {
    msg->sof.SofIdx = event.eventSequenceNum;
    msg->sof.ProcessingNum = event.sofSequenceNum;
    msg->sof.RealFrameSequence = event.frameSequence;
    exeCtx->mspReqReg->signal(std::move(msg));
  }
  L_if(exeCtx->mspPipeData)
    exeCtx->mspPipeData->updatePipeData(event);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::PipeEvtListener::onRequestDrained(void) {
  auto msg = std::make_unique<camctrl::IEvtListener::Msg>(
      camctrl::IEvtListener::Msg::ID::ID_DUE);
  auto exeCtx = mwpExeCtx.lock();
  U_if(!exeCtx) {
    LL0("exeCtx is null");
    return;
  }
  L_if(exeCtx->mspReqReg) {
    exeCtx->mspReqReg->signal(std::move(msg));
  }
  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ExecutionContext::SensorPipeJobListener
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
ExecutionContext::SensorPipeJobListener::SensorPipeJobListener(
    LogInfo const& rLog,
    std::shared_ptr<CamProcess>& rspCamProc)
    : mLog(rLog) {
  // SHOW_LOG_INFO;
  LL0("self:%p rspCamProc:%p", this, rspCamProc.get());
  mwpCamProc.reset();
  if (rspCamProc.get())
    mwpCamProc = rspCamProc;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t ExecutionContext::SensorPipeJobListener::deque(
                                          pipemgr::isp7::SensorPipeJob& job) {
  const PipeJob_T& pipeJob = job;

  std::shared_ptr<ICamCtrlJobber> jobber;
  auto CamProc = mwpCamProc.lock();
  U_if(!CamProc) {
    LL0("CamProc is null");
    return 0;
  }
  std::lock_guard<std::mutex> _l(CamProc->mStoppingLock);
  U_if(!(CamProc->isActive())) return 0;

  C2PSMachine::notifyTaskStart(this, C2PSInternalTask::TASK_P1_DEQUE);
  if (!(CamProc->goDeQ(pipeJob, jobber))) {
    return 0;
  }

  std::shared_ptr<ICamCtrlNotify> spCcNotify =
                                      CamProc->mspExeCtx->mwpCamNotify.lock();
  L_if(spCcNotify) spCcNotify->dequeSubmission(jobber);
  C2PSMachine::notifyTaskEnd(this, C2PSInternalTask::TASK_P1_DEQUE);
  CAM_CHECK_FPS("DeQ");
  LL2("Active(%d) ccJobID(%d)", CamProc->isActive(),
      ((jobber) ? jobber->id() : (-1)));

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ExecutionContext::RawPipeJobListener
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
ExecutionContext::RawPipeJobListener::RawPipeJobListener(
    LogInfo const& rLog,
    std::shared_ptr<CamProcess>& rspCamProc)
    : mLog(rLog) {
  // SHOW_LOG_INFO;
  LL0("self:%p rspCamProc:%p", this, rspCamProc.get());
  mwpCamProc.reset();
  if (rspCamProc.get())
    mwpCamProc = rspCamProc;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t ExecutionContext::RawPipeJobListener::deque(
                                          pipemgr::isp7::RawPipeJob& job) {
  const PipeJob_T& pipeJob = job;

  std::shared_ptr<ICamCtrlJobber> jobber;
  auto CamProc = mwpCamProc.lock();
  U_if(!CamProc) {
    LL0("CamProc is null");
    return 0;
  }
  std::lock_guard<std::mutex> _l(CamProc->mStoppingLock);
  U_if(!(CamProc->isActive())) return 0;

  if (!(CamProc->goDeQ(pipeJob, jobber))) {
    return 0;
  }

  CamProc->mspExeCtx->mpP1OfflineNotify->dequeSubmission(jobber);
  CAM_CHECK_FPS("DeQ");
  LL2("Active(%d) ccJobID(%d)", CamProc->isActive(),
      ((jobber) ? jobber->id() : (-1)));

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ExecutionContext::JobQue
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::JobQue::at(size_t pos, SpJob& rSpJob) {
  rSpJob.reset();
  std::lock_guard<std::mutex> _l(mLock);
  if (pos < mQue.size())
    rSpJob = mQue[pos];
}

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::JobQue::get(jobid_t const& iJobId, SpJob& rSpJob) {
  rSpJob.reset();
  std::lock_guard<std::mutex> _l(mLock);
  U_if(mQue.empty()) return;
  bool found = false;
  if (iJobId == JOB_ID_UNDEF) {  // if JobId is JOB_ID_UNDEF, get the first job
    rSpJob = mQue.front();
  } else {
    for (auto it = mQue.begin(); it != mQue.end(); it++) {
      if ((*it)->id() == iJobId) {
        rSpJob = *(it);
        found = true;
        break;
      }
    }
    U_if(!found) {
      LL2("NOT-find (" JID_STR ")", JID_NUM(iJobId));
      U_if(mLog.Lv >= LOG_LV2) dump();
    }
  }
  if (found && rSpJob)
    LL3("find(" JID_STR ") - SpJob(" JID_STR ") result:%d", JID_NUM(iJobId),
        JID_NUM(rSpJob->id()), found);
}

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::JobQue::add(SpJob const& rSpJob) {
  LL3("rSpJob(" JID_STR ")", JID_NUM((rSpJob) ? rSpJob->id() : JOB_ID_UNDEF));
  std::lock_guard<std::mutex> _l(mLock);
  mQue.push_back(rSpJob);  // mQue.emplace_back(std::move(rSpJob));//
  U_if(mLog.Lv >= LOG_LV3) dump();
}

/******************************************************************************
 *
 ******************************************************************************/
bool ExecutionContext::JobQue::del(jobid_t const& iJobId) {
  LL3("ReqId(" JID_STR ")", JID_NUM(iJobId));
  std::lock_guard<std::mutex> _l(mLock);
  U_if(mLog.Lv >= LOG_LV3) dump();
  auto it = std::find_if(mQue.begin(), mQue.end(), [iJobId](const auto& spJob) {
    return spJob->id() == iJobId;
  });
  if (it != mQue.end()) {
    mQue.erase(it);
    return true;
  } else {
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool ExecutionContext::JobQue::empty(void) {
  std::lock_guard<std::mutex> _l(mLock);
  LL3("Que.size(%zu)", mQue.size());
  return mQue.empty();
}

/******************************************************************************
 *
 ******************************************************************************/
bool ExecutionContext::JobQue::check(jobid_t const& iJobId) {
  std::lock_guard<std::mutex> _l(mLock);
  U_if(mQue.empty()) return false;
  for (auto it = mQue.begin(); it != mQue.end(); it++) {
    if ((*it)->id() == iJobId)
      return true;
  }
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
size_t ExecutionContext::JobQue::size(void) {
  std::lock_guard<std::mutex> _l(mLock);
  LL3("Que.size(%zu)", mQue.size());
  return mQue.size();
}

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::JobQue::dump(void) {
  size_t site = 0;
  size_t size = mQue.size();
  for (auto it = mQue.begin(); it != mQue.end(); it++) {
    LL0("Que_%d : [%zu/%zu] = (x%" PRIx64 "=%" PRId64 ")", mType, site, size,
        (*it)->id(), (*it)->id());
    site++;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ExecutionContext
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
ExecutionContext::JobQue& ExecutionContext::useQue(QueType const& type) {
  switch (type) {
    case QueType::Prepare:
      return mPrepareQ;
    case QueType::Process:
      return mProcessQ;
    case QueType::Readout:
      return mReadoutQ;
    case QueType::Abandon:
      return mAbandonQ;
    default:
      MY_LOGF("Unknown type(%d)", type);
  }
  return mInvalidQ;  // Should NOT execute this line
}

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::clearStoreBuffer(void) {
  for (int32_t t = 0; t < mvStoreBuf.size(); ++t) {
    auto spBuf = mvStoreBuf[t];
    if (spBuf) {
      if (spBuf->mspExport) {
        if (!spBuf->mspExport->empty()) {
          spBuf->mspExport->dump();
          U_if(mbCheckAisegBufStatus && t == CAM_BUF_AIAWB) {
            MY_LOGA(false, "mspExport is not empty for CAM_BUF_AIAWB");
          }
        }
        spBuf->mspExport->clearAll();
      }
      std::lock_guard<std::mutex> _l(spBuf->mStorageBufferMapLock);
      for (auto& it : spBuf->mvStorageBufferMap) {
        it.second->destroy();
      }
      spBuf->mvStorageBufferMap.clear();
      spBuf.reset();
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::clearStorageBuffer(uint16_t curMode) {
  for (int32_t t = 0; t < mvStoreBuf.size(); ++t) {
    auto spBuf = mvStoreBuf[t];
    if (spBuf) {
      StoreBuffer::MyCustomInfo curInfo;
      if (auto it = spBuf->mvBufferInfoMap.find(curMode);
        it != spBuf->mvBufferInfoMap.end()) {
        curInfo = it->second;
      }  else {
        MY_LOGE("cannot find sensor mode: %d", curMode);
      }
      std::lock_guard<std::mutex> _l(spBuf->mStorageBufferMapLock);
      auto curIter = spBuf->mvStorageBufferMap.find(curInfo);
      auto iter = spBuf->mvStorageBufferMap.begin();
      while (iter != spBuf->mvStorageBufferMap.end()) {
        if (iter == curIter) {
          ++iter;
        } else {
          iter->second->destroy();
          iter = spBuf->mvStorageBufferMap.erase(iter);
        }
      }
    }
  }
  mClearPrivateNode.store(true, std::memory_order_release);
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<StorageBuffer>
ExecutionContext::StoreBuffer::getStorageBuffer(uint16_t sensorMode) {
  auto pInfo = [this, sensorMode]() {
    auto it = mvBufferInfoMap.find(sensorMode);
    return it != mvBufferInfoMap.end() ? &it->second : nullptr;
  }();
  if (pInfo == nullptr) {
    LL2("cannot find sensor mode: %d", sensorMode);
    return {};
  }
  std::lock_guard<std::mutex> _l(mStorageBufferMapLock);
  auto& info = *pInfo;
  if (auto it = mvStorageBufferMap.find(info);
    it != mvStorageBufferMap.end()) {
    return it->second;
  } else {
    MY_LOGE("cannot find info (%s)", info.toStr().c_str());
    return nullptr;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t ExecutionContext::incAndGetDebounceCnt(void) {
  return ++mDebounceCnt;
}

/******************************************************************************
 *
 ******************************************************************************/
void ExecutionContext::resetDebounceCnt(void) {
  mDebounceCnt = 0;
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
