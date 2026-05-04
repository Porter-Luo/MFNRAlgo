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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "MtkCam/BeckonHelper"
//
#include "hw/camsys/cam_coordinator/BeckonHelper.h"
//
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>
#include <set>

#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV(fmt, arg...)  \
      CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)  \
      CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...)  \
      CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)  \
      CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)  \
      CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGE(__VA_ARGS__); } }while(0)
namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
BeckonHelper::BeckonHelper(
    const int32_t logLevel,
    const std::set<uint32_t>& allSensorList) {
  mLogLevel = logLevel;
  mSofWaitingTolerance = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.sof.tolerance", 2000000);
  mpPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get mpPipeMgr fail");
  }

  for (auto const& sensorId : allSensorList) {
    mSOFMap.emplace(sensorId, 0);
    mResumeStatus[sensorId].setNoControl();
    mRequestStateMap.emplace(sensorId, RequestState::NO_SETTING);
    mIsFrameExtMap.emplace(sensorId, false);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::notifySOF(
    const uint32_t caller,
    const uint64_t& timestamp,
    const bool isVsyncSync,
    const bool isFrameExt,
    const bool isOneOfSensorNormalSe
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  setSOF(caller, timestamp);

  mRequestStateMap.at(caller) = RequestState::SOF_COME;

  // Update if sensor is extened. this info is to support 3 streaming case.
  mIsFrameExtMap.at(caller) = isFrameExt;

  // 1. update sync status
  // 2. notify if need
  updateVsyncSync(isVsyncSync);

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(), "%s S:%d", __FUNCTION__, caller);

  if (!mbNeedReturnOkStart && mbNeedReturnOk) {
    returnOkFalseCase(caller);
  }

  const auto&& awaitMap = getAwaitTargetSensorMap(caller);
  for (const auto& [sensorId, callerId] : awaitMap) {
    auto& status = mResumeStatus.at(sensorId);
    const auto& resumeSofState = status.getResumeSofState();
    if (resumeSofState == ResumeSofState::WAIT_OPPOSITE_SOF) {
      if (tryNotifyResumeOk(sensorId)) {
        MY_LOGD("[S:%d] SOF come:(opposite S(%d) SOF come, notify S(%d) "
            "resumeSofState(%s) returnOk(%d, start:%d)",
            caller, caller, sensorId, toString(status).c_str(),
            mbNeedReturnOk, mbNeedReturnOkStart);
      } else {
        MY_LOGD("[S:%d] SOF come:(opposite S(%d) SOF come, "
            "S(%d) wait the other sensors frameSync"
            "resumeSofState(%s) returnOk(%d, start:%d)",
            caller, caller, sensorId, toString(status).c_str(),
            mbNeedReturnOk, mbNeedReturnOkStart);
      }
    } else if (resumeSofState == ResumeSofState::WAIT_SECOND_SOF) {
      secondSofBehavior(caller);
    } else if (resumeSofState == ResumeSofState::CHECK_FIRST_SOF) {
      firstSofBehavior(caller, isOneOfSensorNormalSe);
    }
  }

  CAM_ULOGM_DTAG_END();
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::returnOkFalseCase(
    const uint32_t caller
) -> void {
  std::ostringstream oss;
  mbNeedReturnOk = false;
  APPEND_LOGDT(oss, "returnOkFalseCase, !returnOk");

  for (auto& [sensorId, status] : mResumeStatus) {
    const auto& resumeSofState = status.getResumeSofState();
    if (resumeSofState == ResumeSofState::WAIT_SECOND_SOF ||
        resumeSofState == ResumeSofState::WAIT_OPPOSITE_SOF) {
      status.setTargetSensorResumeSofState(
          mMasterId, ResumeSofState::WAIT_OPPOSITE_REQUEST);
    }
  }
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
  MY_LOGD("[S:%d] SOF come:(%s) resumeSofState(%s) returnOk(%d, start:%d)",
      caller, oss.str().c_str(), toString(mResumeStatus.at(caller)).c_str(),
      mbNeedReturnOk, mbNeedReturnOkStart);
  CAM_ULOGM_DTAG_END();
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::secondSofBehavior(
    const uint32_t caller
) -> void {
  std::ostringstream oss;

  // query frame extension info.
  auto halSensorList = IHalSensorList::get();
  auto sensorDevIdx = halSensorList->querySensorDevIdx(caller);
  auto drvSensorId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);
  const auto&& frameLengthInfo = mpPipeMgr->
      getCurrentSensorFrameLengthInfo(drvSensorId);
  const auto&& frame_length = static_cast<float>(std::get<0>(frameLengthInfo));
  const auto&& extension = static_cast<float>(std::get<1>(frameLengthInfo));

  auto& resumeStatus = mResumeStatus.at(caller);
  const auto isRequestCome = getIsRequestCome(mMasterId);
  APPEND_LOGD(oss, "S:(", mMasterId, ") ",
      (isRequestCome ? "request come" : "request not come"));

  if (extension / frame_length > 1.5) {
    // larger frame ratio
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
        "FL:%.0f EXT:%.0f", frame_length, extension);
    APPEND_LOGD(oss, ", larger frame ratio", ", returnOk");
    mbNeedReturnOk = true;

    // if request has come, no need wait next request
    if (isRequestCome) {
      // request has come, notify all
      if (tryNotifyResumeOk(caller)) {
        APPEND_LOGD(oss, ", notify S(", caller, ")");
      } else {
        APPEND_LOGD(oss, ", S(", caller, ") wait the other sensors frameSync");
      }
    } else {
      // request hasn't come, wait next request
      resumeStatus.setTargetSensorResumeSofState(
          mMasterId, ResumeSofState::WAIT_OPPOSITE_REQUEST);
      APPEND_LOGD(oss, ", wait S(%d) request",
                  resumeStatus.getTargetSensorId());
    }
    CAM_ULOGM_DTAG_END();
  } else {
    APPEND_LOGD(oss, ", smaller frame ratio, ", "!returnOk");
    mbNeedReturnOk = false;

    // if request has come, need wait opposite SOF
    if (isRequestCome) {
      // request has come, wait opposite SOF
      resumeStatus.setTargetSensorResumeSofState(
          mMasterId, ResumeSofState::WAIT_OPPOSITE_SOF);
      APPEND_LOGD(oss, ", wait S(", resumeStatus.getTargetSensorId(), ") SOF");
    } else {
      // request hasn't come, notify all
      if (tryNotifyResumeOk(caller)) {
        APPEND_LOGD(oss, ", notify S(", caller, ")");
      } else {
        APPEND_LOGD(oss, ", S(", caller, ") wait the other sensors frameSync");
      }
    }
  }
  MY_LOGD("[S:%d] 2nd SOF come:(%s) resumeSofState(%s) returnOk(%d, start:%d)",
      caller, oss.str().c_str(), toString(mResumeStatus.at(caller)).c_str(),
      mbNeedReturnOk, mbNeedReturnOkStart);
}

/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::firstSofBehavior(
    const uint32_t caller,
    const bool isOneOfSensorNormalSe
) -> void {
  std::ostringstream oss;
  auto& resumeStatus = mResumeStatus.at(caller);

  if (isOneOfSensorNormalSe && resumeStatus.getResumeOrder() >= 2) {
    APPEND_LOGDT(oss, "2nd resume sensor and one of normal SE, wait 2nd SOF");
    resumeStatus.setTargetSensorResumeSofState(
        caller, ResumeSofState::WAIT_SECOND_SOF);
  } else if (isTimeStampDiffLargerThan(caller, mMasterId,
      mSofWaitingTolerance)) {
    APPEND_LOGDT(oss, "diff is larger than ", mSofWaitingTolerance);

    mbNeedReturnOk = true;
    APPEND_LOGDT(oss, ", returnOk");

    const auto isRequestCome = getIsRequestCome(mMasterId);
    APPEND_LOGDT(oss, " S:(", mMasterId, ") ",
        (isRequestCome ? "request come" : "request not come"));

    // timestamp > tolerance, returnOK after next request
    if (isRequestCome) {
      // request come, set no control and returnOk
      if (tryNotifyResumeOk(caller)) {
        APPEND_LOGDT(oss, ", no control");
      } else {
        APPEND_LOGDT(oss, ", S(", caller, ") wait the other sensors frameSync");
      }
    } else {
      // request hasn't come, wait next request and returnOk
      resumeStatus.setTargetSensorResumeSofState(
          mMasterId, ResumeSofState::WAIT_OPPOSITE_REQUEST);
      APPEND_LOGDT(oss, ", wait S(", resumeStatus.getTargetSensorId(),
                       ") request");
    }
  } else {
    APPEND_LOGDT(oss, "diff is smaller than ", mSofWaitingTolerance);
    // timestamp <= tolerance, check frame length
    resumeStatus.setTargetSensorResumeSofState(
        caller, ResumeSofState::WAIT_SECOND_SOF);
    APPEND_LOGDT(oss, ", wait 2nd SOF");
  }
  mbNeedReturnOkStart = false;

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
  MY_LOGD("[S:%d] 1st SOF come:(%s) resumeSofState(%s) returnOk(%d, start:%d)",
      caller, oss.str().c_str(), toString(mResumeStatus.at(caller)).c_str(),
      mbNeedReturnOk, mbNeedReturnOkStart);
  CAM_ULOGM_DTAG_END();
}

/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::isNeedReturnOK(
    const uint32_t sensorId,
    const uint32_t frameNo,
    const uint32_t enqP1Count,
    const bool isTimestampAlign
) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);

  bool isSingleCam = (enqP1Count == 1);

  if (mbNeedReturnOkStart && (isSingleCam || isTimestampAlign)) {
    mbNeedReturnOkStart = false;
    mbNeedReturnOk = false;
    MY_LOGD("[S:%d F:%d] singleCam or timestamp align, !returnOk "
        "returnOk(%d, start:%d), isSingleCam(%d) isTimestampAlign(%d)",
        sensorId, frameNo,
        mbNeedReturnOk, mbNeedReturnOkStart, isSingleCam, isTimestampAlign);
  } else if (mbNeedReturnOk) {
    MY_LOGD("[S:%d F:%d] return OK", sensorId, frameNo);
    mbNeedReturnOkStart = true;
  }

  MY_LOGD_IF(mLogLevel >= 1 && !mbNeedReturnOk,
      "[S:%d F:%d] return not OK", sensorId, frameNo);

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "isNeedReturnOK(%d) isNeedReturnOKStart(%d)",
      mbNeedReturnOk, mbNeedReturnOkStart);
  CAM_ULOGM_DTAG_END();

  return mbNeedReturnOk;
}

/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::isResumeOK(
    const uint32_t sensorId,
    const uint32_t frameNo
) -> void {
  std::unique_lock<std::mutex> _lk(mLock);

  MY_LOGD("[S:%d F:%d] +", sensorId, frameNo);
  const auto kTimeout = std::chrono::milliseconds(200);  // 200 ms
  auto isWaitNoTimeout = mbBlockingResumeOkCV.wait_for(_lk, kTimeout, [&, this]{
    const auto& resumeSofState = mResumeStatus.at(sensorId).getResumeSofState();
    if (resumeSofState == ResumeSofState::WAIT_SECOND_SOF ||
        resumeSofState == ResumeSofState::WAIT_OPPOSITE_REQUEST ||
        resumeSofState == ResumeSofState::WAIT_OPPOSITE_SOF ||
        resumeSofState == ResumeSofState::WAIT_FRAMESYNC) {
       return false;
    } else {
      MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] no need wait, skip",
                 sensorId, frameNo);
      return true;
    }
  });
  if (!isWaitNoTimeout) {
    MY_LOGW("[S:%d F:%d] isResumeOK timeout, resumeSofState(%s)",
        sensorId, frameNo, toString(mResumeStatus.at(sensorId)).c_str());
    mResumeStatus.at(sensorId).setNoControl();
  }
  MY_LOGD("[S:%d F:%d] -", sensorId, frameNo);
}

/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::notifyRequestCome(
    const uint32_t caller,
    const uint32_t frameNo,
    const uint32_t masterId,
    const SensorMap<ActiveState>& activeStateMap,
    const std::set<uint32_t>& suspendSensorList
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  mRequestStateMap.at(caller) = RequestState::REQUEST_COME;
  mMasterId = masterId;

  const auto&& awaitMap = getAwaitTargetSensorMap(caller);
  for (const auto& [sensorId, callerId] : awaitMap) {
    auto& status = mResumeStatus.at(sensorId);
    const auto& resumeSofState = status.getResumeSofState();
    if (resumeSofState == ResumeSofState::WAIT_OPPOSITE_REQUEST) {
      if (tryNotifyResumeOk(sensorId)) {
        MY_LOGD("[S:%d F:%d] request come:(opposite S(%d) request come, "
            "notify S(%d), resumeSofState(%s) returnOk(%d, start:%d)",
            caller, frameNo, caller, sensorId, toString(status).c_str(),
            mbNeedReturnOk, mbNeedReturnOkStart);
      } else {
        MY_LOGD("[S:%d F:%d] request come:(opposite S(%d) request come, "
            "S(%d) wait the other sensors frameSync, "
            "resumeSofState(%s) returnOk(%d, start:%d)", caller, frameNo,
            caller, sensorId, toString(status).c_str(), mbNeedReturnOk,
            mbNeedReturnOkStart);
      }
    }
  }

  const auto& callerActiveState = activeStateMap.at(caller);
  auto& resumeStatus = mResumeStatus.at(caller);
  if (callerActiveState == ACTIVE_STATE_RESUME ||
      callerActiveState == ACTIVE_STATE_ON) {
    resumeStatus.setTargetSensorResumeSofState(
        getCurrentResumeOrder(activeStateMap),
        caller, ResumeSofState::CHECK_FIRST_SOF);

    MY_LOGD("[S:%d F:%d] request come:(S:%d on/resume) "
        "resumeSofState(%s) resumeNum(%d) returnOk(%d, start:%d)",
        caller, frameNo, caller, toString(resumeStatus).c_str(),
        resumeStatus.getResumeOrder(), mbNeedReturnOk, mbNeedReturnOkStart);
  } else if (callerActiveState == ACTIVE_STATE_OFF &&
             !suspendSensorList.count(caller)) {
    // off sensor minus resumeCount during streamOff
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
        "%s: sensor(%d) streamOff resumeOrder - 1", __FUNCTION__, caller);

    for (auto& [sensorId, status] : mResumeStatus) {
      auto resumeNum = status.getResumeOrder();
      if (resumeNum > 0) {
        status.setResumeOrder(resumeNum - 1);
      }
      if (status.getResumeSofState() == ResumeSofState::WAIT_FRAMESYNC &&
          tryNotifyResumeOk(sensorId)) {
        MY_LOGD("sensor(%d) streamOff, notify_all", caller);
      }
    }

    CAM_ULOGM_DTAG_END();
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::notifyInformInflight(
    const uint32_t caller,
    const bool isInflight
) -> void {
  auto& resumeStatus = mResumeStatus.at(caller);
  if (!isInflight) {
    // suspend sensor minus resumeCount during informInflight false
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
        "%s: sensor(%d) suspend resumeOrder - 1", __FUNCTION__, caller);

    for (auto& [sensorId, status] : mResumeStatus) {
      auto resumeNum = status.getResumeOrder();
      if (resumeNum > 0) {
        status.setResumeOrder(resumeNum - 1);
      }
      if (status.getResumeSofState() == ResumeSofState::WAIT_FRAMESYNC &&
          tryNotifyResumeOk(sensorId)) {
        MY_LOGD("sensor(%d) suspend, notify_all", caller);
      }
    }

    CAM_ULOGM_DTAG_END();
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::flush(
    const uint32_t caller
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  MY_LOGD("[S:%d] flush, notify all", caller);
  for (auto& [sensorId, status] : mResumeStatus) {
    status.setNoControl();
    mRequestStateMap.at(caller) = RequestState::REQUEST_COME;
  }
  mbBlockingResumeOkCV.notify_all();
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::isTimeStampDiffLargerThan(
    const uint32_t caller,
    const uint32_t masterId,
    const uint64_t& tolerance)
-> bool {
  std::lock_guard<std::mutex> _lk(mSofLock);
  const auto& callerTS = mSOFMap.at(caller);
  const auto& masterTS = mSOFMap.at(masterId);
  auto diff = callerTS - masterTS;

  MY_LOGD_IF(mLogLevel, "caller(%d) masterId(%d) callerTS(%lu) masterTS(%lu) "
      "diff(%lu)", caller, masterId, callerTS, masterTS, diff);

  return (diff > tolerance);
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::setSOF(
    const uint32_t caller,
    const uint64_t& timestamp
) -> void {
  std::lock_guard<std::mutex> _lk(mSofLock);
  mSOFMap.at(caller) = timestamp;
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::getAwaitTargetSensorMap(
    const uint32_t targetCaller
) -> SensorMap<uint32_t> {
  // map<sensorId, targetSensorId>
  SensorMap<uint32_t> awaitMap;
  for (auto& [sensorId, status] : mResumeStatus) {
    const auto& targetSensorId = status.getTargetSensorId();
    if (targetSensorId == targetCaller) {
      awaitMap.emplace(sensorId, targetCaller);
    }
  }
  return awaitMap;
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::getIsRequestCome(
    const uint32_t sensorId
) -> bool {
  return mRequestStateMap.count(sensorId) ?
      (mRequestStateMap.at(sensorId) == RequestState::REQUEST_COME) : false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::getCurrentResumeOrder(
    const SensorMap<ActiveState>& activeStateMap
) -> uint32_t {
  uint32_t resumeOrder = 0;
  uint32_t resumeNum = 0;
  for (auto& [sensorId, status] : activeStateMap) {
    if (status == ACTIVE_STATE_RESUME || status == ACTIVE_STATE_ON) {
      resumeNum++;
    }
  }
  if (resumeNum == 2) {
    resumeOrder = 1;
  } else {
    for (auto& [sensorId, status] : mResumeStatus) {
      auto resumeNum = status.getResumeOrder();
      if (resumeNum > resumeOrder) {
        resumeOrder = resumeNum;
      }
    }
    resumeOrder++;
  }

  return resumeOrder;
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::updateVsyncSync(
    const bool isVsyncSync
) -> void {
  mIsVsyncSync = isVsyncSync;

  for (auto& [sensorId, status] : mResumeStatus) {
    if (status.getResumeSofState() == ResumeSofState::WAIT_FRAMESYNC &&
        tryNotifyResumeOk(sensorId)) {
      MY_LOGD("isVsyncSync(%d), notify_all", mIsVsyncSync);
    }
  }

  std::ostringstream oss;
  APPEND_LOGDT(oss, "(sensorId, resumeOrder): ");
  for (auto& [sensorId, status] : mResumeStatus) {
    APPEND_LOGDT(oss, "(", sensorId, ",", status.getResumeOrder(), ")");
  }
  APPEND_LOGDT(oss, ", isVsyncSync(", mIsVsyncSync, ")");
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
    MY_LOGD("%s", oss.str().c_str());
  CAM_ULOGM_DTAG_END();
}
/******************************************************************************
 *
 ******************************************************************************/
auto BeckonHelper::tryNotifyResumeOk(
    const uint32_t notifySensorId
) -> bool {
  std::ostringstream oss;

  bool isNotify = true;
  const bool isFrameExt = mIsFrameExtMap.at(notifySensorId);
  auto& resumeStatus = mResumeStatus.at(notifySensorId);
  const auto& resumeSofState = resumeStatus.getResumeSofState();
  if (resumeStatus.getResumeOrder() >= 2) {
    APPEND_LOGDT(oss, "S(", notifySensorId, ") 2nd resume sensor ");
    if (!mIsVsyncSync) {
      isNotify = false;
      APPEND_LOGDT(oss, "is not frameSync, not notify ");
      resumeStatus.setTargetSensorResumeSofState(
          otherSensors, ResumeSofState::WAIT_FRAMESYNC);
    } else if (isFrameExt &&
               resumeSofState != ResumeSofState::WAIT_OPPOSITE_REQUEST) {
      APPEND_LOGDT(oss, "is frame extension, wait S(", mMasterId,
                       ") request come ");
      isNotify = false;
      resumeStatus.setTargetSensorResumeSofState(
          mMasterId, ResumeSofState::WAIT_OPPOSITE_REQUEST);
    }
  }

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(), "%s: %s "
      "notifySensorId(%d) isVsyncSync(%d) isFrameExt(%d) isNotify(%d)",
      __FUNCTION__, oss.str().c_str(), notifySensorId, mIsVsyncSync,
      isFrameExt, isNotify);
  MY_LOGD("%s[notifySensorId(%d) resumeSofState(%s) resumeOrder(%d) "
      "isVsyncSync(%d) isFrameExt(%d) isNotify(%d)]", oss.str().c_str(),
      notifySensorId, toString(mResumeStatus.at(notifySensorId)).c_str(),
      resumeStatus.getResumeOrder(), mIsVsyncSync, isFrameExt, isNotify);
  CAM_ULOGM_DTAG_END();

  if (isNotify) {
    resumeStatus.setNoControl();
    mbBlockingResumeOkCV.notify_all();
  }
  return isNotify;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
