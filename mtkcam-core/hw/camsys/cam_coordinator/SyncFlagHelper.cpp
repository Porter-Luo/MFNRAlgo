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

#define LOG_TAG "MtkCam/SyncFlagHelper"
//
#include "hw/camsys/cam_coordinator/SyncFlagHelper.h"
//
#include <algorithm>
#include <functional>
#include <memory>
#include <set>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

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
SyncFlagHelper::SyncFlagHelper(
    const int32_t logLevel,
    const std::set<uint32_t>& sensorList,
    const SensorMap<camcoordinator::SyncMode>& unalignSyncModeMap,
    const SensorMap<camcoordinator::SyncMode>& alignSyncModeMap,
    const SensorMap<camcoordinator::SyncMode>& lowFpsSyncModeMap,
    const SensorMap<bool>& needCheckSofMap,
    const uint32_t timeStampAlignDiff) {
  mLogLevel = logLevel;

  mTimeStampAlignDiff = timeStampAlignDiff;

  mTimeStampUnalignSyncModeMap = unalignSyncModeMap;
  mTimeStampAlignSyncModeMap = alignSyncModeMap;
  mLowFpsSyncModeMap = lowFpsSyncModeMap;

  mNeedCheckSofMap = needCheckSofMap;

  for (auto const& sensorId : sensorList) {
    mSOFMap.emplace(sensorId, 0);
    mCurrentSyncModeMap.emplace(sensorId, pipemgr::isp7::NO_CTRL);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::notifySOF(
    const uint32_t sensorId,
    const uint64_t& timestamp
) -> void {
  std::lock_guard<std::mutex> _lk(mSofLock);
  mSOFMap.at(sensorId) = timestamp;

  //
  const auto& streamingSensorId = std::get<1>(mWaitSofComingInfo);
  auto& isNotify = std::get<2>(mWaitSofComingInfo);
  // if the waiting sensor sets async and sof come, it can notify
  if (streamingSensorId == sensorId &&
      mCurrentSyncModeMap.at(sensorId) == pipemgr::isp7::FRAME_SYNC_ON_ASYNC) {
    isNotify = true;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::getSyncSwitch(
    uint32_t const caller,
    uint32_t const frameNo,
    const bool isExposureBaseOn,
    const bool isForcedFrameSyncOff,
    const std::set<uint32_t>& needEnqList,
    const SensorMap<ActiveState>& activeStateMap,
    const std::set<uint32_t>& lowFpsSensorList,
    const std::set<uint32_t>& actualSyncList,
    const bool isFrameSync,
    SensorMap<pipemgr::isp7::FrameSyncSwitch>& frameSyncModeMap,
    bool& isNotSetExp
) -> pipemgr::isp7::FrameSyncSwitch {
  std::lock_guard<std::mutex> _lk(mLock);

  checkTimeStampBehavior(caller, frameNo, needEnqList, activeStateMap,
                         lowFpsSensorList, isFrameSync);

  auto syncSwitch = syncFlagDecider(caller, frameNo,
                                    isForcedFrameSyncOff, lowFpsSensorList);

  frameSyncModeMap[caller] = syncSwitch;

  bool callerOnOrResume = (activeStateMap.at(caller) == ACTIVE_STATE_RESUME ||
                           activeStateMap.at(caller) == ACTIVE_STATE_ON);

  if (actualSyncList.count(lastResumeSensorId)) {
    lastResumeSensorId = NO_SENSOR;
  }

  if (callerOnOrResume) {
    lastResumeSensorId = caller;
    //
    uint32_t streamingSensorId = NO_SENSOR;
    for (const auto& [sensorId, state] : activeStateMap) {
      if (state == ACTIVE_STATE_NONE /*streaming sensors*/) {
        streamingSensorId = sensorId;
      }
    }
    mWaitSofComingInfo =
        std::make_tuple(caller, streamingSensorId, false, frameNo);
  }

  if (lastResumeSensorId != NO_SENSOR) {
    isNotSetExp = true;
  }

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "lastResumeSensorId(%d) ", lastResumeSensorId);

  CAM_ULOGM_DTAG_END();

  auto outSyncSwitch = pipemgr::isp7::NO_CTRL;
  if (syncSwitch != mCurrentSyncModeMap.at(caller) ||
      isExposureBaseOn ||
      callerOnOrResume ||
      isNotSetExp) {
    mCurrentSyncModeMap.at(caller) = syncSwitch;
    outSyncSwitch = syncSwitch;
  }  // else NO_CTRL

  // reset mCamCtrlSyncModeMap of suspend and off sensor
  for (const auto& [sensorId, state] : activeStateMap) {
    if (state == ACTIVE_STATE_SUSPEND || state == ACTIVE_STATE_OFF) {
      mCamCtrlSyncModeMap[sensorId] = pipemgr::isp7::FRAME_SYNC_ON_ASYNC;
    }
  }

  return outSyncSwitch;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::getSyncSwitch(
    uint32_t const caller
) -> pipemgr::isp7::FrameSyncSwitch {
  return pipemgr::isp7::NO_CTRL;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::supervisePerformance(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::set<uint32_t>& actualSyncList,
    const SensorMap<ActiveState>& activeStateMap,
    const SensorMap<pipemgr::isp7::FrameSyncSwitch>& frameSyncModeMap,
    const std::set<uint32_t>& lowFpsSensorList
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  const auto currentSyncMode = mCurrentSyncModeMap.at(caller);

  bool hasOnOrResume = false;
  bool hasOffOrSuspend = false;
  for (const auto& [sensorId, state] : activeStateMap) {
    if (state == ACTIVE_STATE_RESUME || state == ACTIVE_STATE_ON) {
      hasOnOrResume = true;
    }
    if (state == ACTIVE_STATE_SUSPEND || state == ACTIVE_STATE_OFF) {
      hasOffOrSuspend = true;
    }
  }

  std::ostringstream assertMsg;
  assertMsg << "[S:" << caller << " F:" << frameNo << "] Performance Assert: ";
  {  // the frameNo to switch to normal mode must be same
     // frameSync mode of the same frame must be same
    if (frameSyncModeMap.size() >= 2) {
      bool isSameMode = std::all_of(
          frameSyncModeMap.begin(),
          frameSyncModeMap.end(),
          [&](const std::pair<uint32_t, pipemgr::isp7::FrameSyncSwitch>& i) {
            return frameSyncModeMap.begin()->second == i.second;
          });
      if (!isSameMode) {
        std::ostringstream oss;
        oss << "FrameSyncMode:[";
        for (const auto& [sensorId, mode] : frameSyncModeMap) {
          oss << sensorId << ":" << mode <<" ";
        }
        oss << "]";

        assertMsg << "frameSync mode of the same frame must be same, "
                  << oss.str();
        CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
            "%s", assertMsg.str().c_str());
        CAM_ULOGM_DTAG_END();
        CAM_ULOGM_ASSERT(false, "%s", assertMsg.str().c_str());
      }
    }
  }

  {  // if timestamp is align, must be normal mode
    if (actualSyncList.size() >= 2) {
      const auto&& vTimeStamp = getTimeStamp(actualSyncList, lowFpsSensorList);
      if (!hasOnOrResume && /*on or resume set async*/
          !hasOffOrSuspend && /*off or suspend can set async mode*/
          !isTimeStampDiffLargerThan(vTimeStamp, mTimeStampAlignDiff)) {
        if (currentSyncMode != pipemgr::isp7::FRAME_SYNC_ON_NORMAL) {
          assertMsg << "timestamp align, must be normal mode"
                    << ", SyncMode(" << currentSyncMode << ")";
        CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
            "%s", assertMsg.str().c_str());
        CAM_ULOGM_DTAG_END();
        CAM_ULOGM_ASSERT(false, "%s", assertMsg.str().c_str());
        }
      }
    }
  }

  {  // the frame mode of resume must be async
    if (hasOnOrResume) {
      if (currentSyncMode != pipemgr::isp7::FRAME_SYNC_ON_ASYNC) {
        assertMsg << "the frame mode of resume must be async";
        CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
            "%s", assertMsg.str().c_str());
        CAM_ULOGM_DTAG_END();
        CAM_ULOGM_ASSERT(false, "%s", assertMsg.str().c_str());
      }
    }
  }

  {  // if timestamp is unalign, cannot frameSync.
    if (actualSyncList.size() >= 2) {
      const auto&& vTimeStamp = getTimeStamp(actualSyncList, lowFpsSensorList);
      bool isTimeStampAlign =
          !isTimeStampDiffLargerThan(vTimeStamp, mTimeStampAlignDiff);
      if (!isTimeStampAlign) {
        assertMsg << "timestamp unalign, cannot frameSync, "
                  << "actualSyncList.size(" << actualSyncList.size() << ")";
        CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
            "%s", assertMsg.str().c_str());
        CAM_ULOGM_DTAG_END();
        CAM_ULOGM_ASSERT(false, "%s", assertMsg.str().c_str());
      }
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::checkTimeStampBehavior(
    uint32_t const caller,
    uint32_t const frameNo,
    const std::set<uint32_t>& needEnqList,
    const SensorMap<ActiveState>& activeStateMap,
    const std::set<uint32_t>& lowFpsSensorList,
    const bool isFrameSync
) -> void {
  std::ostringstream oss;

  bool hasOnOrResume = false;
  for (const auto& [sensorId, state] : activeStateMap) {
    if (state == ACTIVE_STATE_RESUME || state == ACTIVE_STATE_ON) {
      hasOnOrResume = true;
    }
  }

  bool isSingleCam = (needEnqList.size() == 1);

  if (isSingleCam) {
    // single sensor, TimestampAlign = false
    APPEND_LOGDT(oss, "Single sensor, ");
    mIsEnqTimestampAlign = false;
    mIsNeedCheckEnqTimestamp = false;
    mCurrentNeedEnqList = needEnqList;
    mCurrentLowFpsList = lowFpsSensorList;
  } else if (hasOnOrResume ||
             (needEnqList != mCurrentNeedEnqList) ||
             (lowFpsSensorList != mCurrentLowFpsList)) {
    // on/resume we need check timestamp
    mIsEnqTimestampAlign = false;
    mIsNeedCheckEnqTimestamp = true;
    mCurrentNeedEnqList = needEnqList;
    mCurrentLowFpsList = lowFpsSensorList;
  }

  if (isLOGDEnable) {
    APPEND_LOGDT(oss, "needEnqList:(");
    for (const auto& sensorId : mCurrentNeedEnqList) {
      APPEND_LOGDT(oss, sensorId, " ");
    }
    APPEND_LOGDT(oss, ") lowFpsSensorList:(");
    for (const auto& sensorId : mCurrentLowFpsList) {
      APPEND_LOGDT(oss, sensorId, " ");
    }
    APPEND_LOGDT(oss, ")");
  }

  if (mIsNeedCheckEnqTimestamp) {  // expect only multi sensor need to evaluate
    if (isFrameSync) {
      APPEND_LOGDT(oss, " frameSync");
      mIsEnqTimestampAlign = true;
      mIsNeedCheckEnqTimestamp = false;
    } else {
      APPEND_LOGDT(oss, " not frameSync");
    }
  } else {
    // timestamp align, no need check, TimestampAlign = true
    APPEND_LOGDT(oss, " No need check timestamp");
  }

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "checkTimeStampBehavior: %s", oss.str().c_str());
  MY_LOGD("[S:%d F:%d] %s [isNeedCheckEnqTimestamp(%d) enqTimestampAlign(%d) "
      "isSingleCam(%d)]",
      caller, frameNo, oss.str().c_str(), mIsNeedCheckEnqTimestamp,
      mIsEnqTimestampAlign, isSingleCam);
  CAM_ULOGM_DTAG_END();
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::syncFlagDecider(
    uint32_t const sensorId,
    uint32_t const frameNo,
    const bool isForcedFrameSyncOff,
    const std::set<uint32_t>& lowFpsSensorList
) -> pipemgr::isp7::FrameSyncSwitch {
  auto syncSwitch = pipemgr::isp7::NO_CTRL;
  if (isForcedFrameSyncOff) {
    MY_LOGD("super night mode + capture, force framesync off");
    syncSwitch = pipemgr::isp7::FRAME_SYNC_OFF;
  } else if (lowFpsSensorList.count(sensorId)) {
    CAM_ULOGM_ASSERT(mLowFpsSyncModeMap.count(sensorId),
        "sensorId(%d) not in mLowFpsSyncModeMap !", sensorId);
        // low Fps sensor or no need check timestamp sensor(eg.TOF sensor)
    if (mLowFpsSyncModeMap.count(sensorId)) {
      switch (mLowFpsSyncModeMap.at(sensorId)) {
        case camcoordinator::SYNCMODE_ASYNC:
          syncSwitch = pipemgr::isp7::FRAME_SYNC_ON_ASYNC;
          break;
        case camcoordinator::SYNCMODE_NORMAL:
          CAM_ULOGM_ASSERT(false,
              "sensorId(%d) is lowFpsSync. Cannot be normal mode!", sensorId);
          break;
        case camcoordinator::SYNCMODE_OFF:
          syncSwitch = pipemgr::isp7::FRAME_SYNC_OFF;
          break;
        default:
          CAM_ULOGM_ASSERT(false,
              "sensorId(%d) invalid LowFpsSync value(%d) !",
              sensorId, mLowFpsSyncModeMap.at(sensorId));
      }
    }
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] lowFps, value (%d)",
                sensorId, frameNo, syncSwitch);
  } else if (mIsEnqTimestampAlign) {
    CAM_ULOGM_ASSERT(mTimeStampAlignSyncModeMap.count(sensorId),
        "sensorId(%d) not in mTimeStampAlignSyncModeMap !", sensorId);
    // after align
    if (mTimeStampAlignSyncModeMap.count(sensorId)) {
      switch (mTimeStampAlignSyncModeMap.at(sensorId)) {
        case camcoordinator::SYNCMODE_ASYNC:
          syncSwitch = pipemgr::isp7::FRAME_SYNC_ON_ASYNC;
          break;
        case camcoordinator::SYNCMODE_NORMAL:
          syncSwitch = pipemgr::isp7::FRAME_SYNC_ON_NORMAL;
          break;
        case camcoordinator::SYNCMODE_OFF:
          syncSwitch = pipemgr::isp7::FRAME_SYNC_OFF;
          break;
        default:
          CAM_ULOGM_ASSERT(false,
              "sensorId(%d) invalid AlignSync value(%d) !",
              sensorId, mTimeStampAlignSyncModeMap.at(sensorId));
      }
    }
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] align, value (%d)",
                sensorId, frameNo, syncSwitch);
  } else {
    CAM_ULOGM_ASSERT(mTimeStampUnalignSyncModeMap.count(sensorId),
        "sensorId(%d) not in mTimeStampUnalignSyncModeMap !", sensorId);
    // before align
    if (mTimeStampUnalignSyncModeMap.count(sensorId)) {
      switch (mTimeStampUnalignSyncModeMap.at(sensorId)) {
        case camcoordinator::SYNCMODE_ASYNC:
          syncSwitch = pipemgr::isp7::FRAME_SYNC_ON_ASYNC;
          break;
        case camcoordinator::SYNCMODE_NORMAL:
          syncSwitch = pipemgr::isp7::FRAME_SYNC_ON_NORMAL;
          break;
        case camcoordinator::SYNCMODE_OFF:
          syncSwitch = pipemgr::isp7::FRAME_SYNC_OFF;
          break;
        default:
          CAM_ULOGM_ASSERT(false,
              "sensorId(%d) invalid unAlignSync value(%d) !",
              sensorId, mTimeStampUnalignSyncModeMap.at(sensorId));
      }
    }
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] unalign, value (%d)",
                sensorId, frameNo, syncSwitch);
  }
  return syncSwitch;
}
/******************************************************************************
 * For supervisePerformance only
 ******************************************************************************/
auto SyncFlagHelper::isTimeStampDiffLargerThan(
    const std::vector<uint64_t> &vTimeStamp,
    const uint64_t& tolerance
) -> bool {
  const auto& max = *max_element(vTimeStamp.begin(), vTimeStamp.end());
  const auto& min = *min_element(vTimeStamp.begin(), vTimeStamp.end());
  return ((max - min)> tolerance);
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::getTimeStamp(
    const std::set<uint32_t>& list,
    const std::set<uint32_t>& lowFpsSensorList
) -> std::vector<uint64_t> {
  std::lock_guard<std::mutex> _lk(mSofLock);

  SensorMap<uint64_t> extractedSofMap;
  for (const auto& [sensorId, sof] : mSOFMap) {
    if (!lowFpsSensorList.count(sensorId) &&
        mNeedCheckSofMap.count(sensorId) && mNeedCheckSofMap.at(sensorId)) {
      extractedSofMap.emplace(sensorId, sof);
    }
  }

  std::vector<uint64_t> vTimeStamp;
  for (const auto& sensorId : list) {
    if (extractedSofMap.count(sensorId) > 0) {
      vTimeStamp.push_back(extractedSofMap.at(sensorId));
    }
  }
  return vTimeStamp;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::getLastSensorSyncMode(
    const uint32_t sensorId
) -> pipemgr::isp7::FrameSyncSwitch {
  std::lock_guard<std::mutex> _lk(mLock);
  return mCurrentSyncModeMap.at(sensorId);
}
/******************************************************************************
 * call by camCtrl to update
 ******************************************************************************/
auto SyncFlagHelper::updateCamctrlFrameSyncMode(
    const uint32_t sensorId,
    const pipemgr::isp7::FrameSyncSwitch mode
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  mCamCtrlSyncModeMap[sensorId] = mode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::isNotifySof(
    const uint32_t inSensorId
) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);

  const auto& onSensorId = std::get<0>(mWaitSofComingInfo);
  const auto& streamingSensorId = std::get<1>(mWaitSofComingInfo);
  auto& isNotify = std::get<2>(mWaitSofComingInfo);
  const auto& resumeFrameNo = std::get<3>(mWaitSofComingInfo);

  // it's not target sensorId
  if (onSensorId != inSensorId) {
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
        "%s: S(%d) is not resume sensorId", __FUNCTION__, inSensorId);
    CAM_ULOGM_DTAG_END();
    return true;
  }

  auto& streamingSensorMode = mCamCtrlSyncModeMap[streamingSensorId];

  std::ostringstream oss;
  APPEND_LOGDT(oss, "[onSensorId(", onSensorId,
      ") resumeFrameNo(", resumeFrameNo, ")");
  APPEND_LOGDT(oss, " streamingSensorId(", streamingSensorId,
      ") streamingSensorMode(", streamingSensorMode, ")] ");

  if ((streamingSensorMode & pipemgr::isp7::FRAME_SYNC_ALN_SE) == 0) {
    isNotify = true;
    APPEND_LOGDT(oss, "streamingSensor is not Normal SE, no need wait");
  }

  bool isNotifySof = true;
  if (streamingSensorId != NO_SENSOR) {
    if (isNotify) {
      if (mCurrentSyncModeMap[streamingSensorId] ==
          pipemgr::isp7::FRAME_SYNC_ON_ASYNC) {
        streamingSensorMode = pipemgr::isp7::FRAME_SYNC_ON_ASYNC;
      }
      APPEND_LOGDT(oss, "streamingSensor set async and sof come,"
          " resume sensor notifySof ");
    } else {
      isNotifySof = false;
      APPEND_LOGDT(oss, "wait streamingSensor set async and sof come... ");
    }
  }

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
  MY_LOGD("%s", oss.str().c_str());
  CAM_ULOGM_DTAG_END();

  return isNotifySof;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::queryIsOneOfSensorNormalSe(
) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  for (const auto& [sensorId, mode] : mCamCtrlSyncModeMap) {
    // it's normal se
    if ((mode & pipemgr::isp7::FRAME_SYNC_ALN_SE) != 0) {
      MY_LOGD("S(%d) is normal se", sensorId);
      return true;
    }
  }
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncFlagHelper::notifyDrop(
    const uint32_t sensorId
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  mCamCtrlSyncModeMap[sensorId] = pipemgr::isp7::FRAME_SYNC_ON_ASYNC;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
