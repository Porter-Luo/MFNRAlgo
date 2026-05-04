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

#define LOG_TAG "MtkCam/FrameSyncManager"
//
#include "hw/camsys/cam_coordinator/FrameSyncManager.h"
//
#include <algorithm>
#include <functional>
#include <memory>
#include <set>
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

using NSCam::camsys::pipemgr::isp7::NO_SENSOR;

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
FrameSyncManager::FrameSyncManager(
    const int32_t logLevel,
    const std::set<uint32_t>& sensorList,
    const SensorMap<bool>& needCheckSofMap,
    const uint32_t timeStampAlignDiff) {
  mLogLevel = logLevel;

  mpPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get mpPipeMgr fail");
  }

  mTimeStampAlignDiff = timeStampAlignDiff;
  mNeedCheckSofMap = needCheckSofMap;

  for (auto const& sensorId : sensorList) {
    mSOFMap.emplace(sensorId, SOF_INITIAL_VALUE);
    mFrameExtMap.emplace(sensorId, 0);
    mResumeSOFCount.emplace(sensorId, 0);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::setIsEnqFrameSync(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::set<uint32_t>& mwSyncList,
    const std::set<uint32_t>& lowFpsSensorList
) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  std::ostringstream oss;

  bool isEnqFrameSync = false;
  const bool isMwFrameSync = (mwSyncList.size() >= 2);

  // for debug
  APPEND_LOGDT(oss, "mwSyncList:(");
  for (const auto& sensorId : mwSyncList) {
    APPEND_LOGDT(oss, sensorId, " ");
  }
  APPEND_LOGDT(oss, ")");

  if (isMwFrameSync) {
    const auto&& vTimeStamp = getTimeStamp(mwSyncList, lowFpsSensorList);
    if (vTimeStamp.size() > 1 &&
        !isTimeStampDiffLargerThan(vTimeStamp, mTimeStampAlignDiff)) {
      APPEND_LOGDT(oss, "TimestampDiff aligning");
      if (getIsFrameExtDone(mwSyncList)) {
        isEnqFrameSync = true;
      } else {
        APPEND_LOGDT(oss, ", but larger frame ratio");
      }
    } else {
      APPEND_LOGDT(oss, "TimestampDiff larger than ", mTimeStampAlignDiff,
                       " ns, disable FrameSync");
    }
  }
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
  MY_LOGD_IF(isMwFrameSync || mLogLevel >= 1, "[S:%d F:%d] %s",
      caller, frameNo, oss.str().c_str());
  CAM_ULOGM_DTAG_END();

  mIsEnqFrameSync = isEnqFrameSync;

  return mIsEnqFrameSync;
}
/******************************************************************************
 * For BeckonHelper to decide isNeedReturnOK.
 * singleCam or timestamp align, !returnOk
 ******************************************************************************/
auto FrameSyncManager::queryIsEnqFrameSync(
) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  return mIsEnqFrameSync;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::isBindFd(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::set<uint32_t>& needEnqList,
    const std::set<uint32_t>& mwSyncList,
    const std::set<uint32_t>& lowFpsSensorList,
    const SensorMap<ActiveState>& activeStateMap
) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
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
    mIsBindFd = false;
    mIsNeedCheckEnqTsForFd = false;
    mEnqNeedEnqList = needEnqList;
    mEnqLowFpsSensorList = lowFpsSensorList;
  } else if (hasOnOrResume ||
            (needEnqList != mEnqNeedEnqList) ||
            (lowFpsSensorList != mEnqLowFpsSensorList)) {
    // on/resume we need check timestamp
    mIsBindFd = false;
    mIsNeedCheckEnqTsForFd = true;
    mEnqNeedEnqList = needEnqList;
    mEnqLowFpsSensorList = lowFpsSensorList;
  }

  const bool isMwFrameSync = (mwSyncList.size() >= 2);

  if (checkDuringSeamless(caller, frameNo)) {
    APPEND_LOGDT(oss, "During seamless case, unbindFD");
    mIsBindFd = false;
    mIsNeedCheckEnqTsForFd = true;
  } else if (isMwFrameSync && mIsNeedCheckEnqTsForFd) {
    if (mIsEnqFrameSync) {
      APPEND_LOGDT(oss, "TimestampDiff aligning");
      mIsBindFd = true;
      mIsNeedCheckEnqTsForFd = false;
    } else {
      APPEND_LOGDT(oss, "TimestampDiff larger than ", mTimeStampAlignDiff,
                       " ns, disable FrameSync");
    }
  } else {
    APPEND_LOGDT(oss, "No need check timestamp");
  }

  if (isLOGDEnable) {
    // for debug
    APPEND_LOGDT(oss, "[mwSyncList:(");
    for (const auto& sensorId : mwSyncList) {
      APPEND_LOGDT(oss, sensorId, " ");
    }
    APPEND_LOGDT(oss, ") needEnqList:(");
    for (const auto& sensorId : mEnqNeedEnqList) {
      APPEND_LOGDT(oss, sensorId, " ");
    }
    APPEND_LOGDT(oss, ") lowFpsSensorList:(");
    for (const auto& sensorId : mEnqLowFpsSensorList) {
      APPEND_LOGDT(oss, sensorId, " ");
    }
    APPEND_LOGDT(oss, ")]");
  }

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
  MY_LOGD_IF(isMwFrameSync || mLogLevel >= 1, "[S:%d F:%d] %s "
      "[isNeedCheckEnqTsForFd(%d) isEnqTimestampAlign(%d) "
      "isBindFd(%d) isSingleCam(%d)]",
      caller, frameNo, oss.str().c_str(), mIsNeedCheckEnqTsForFd,
      mIsEnqFrameSync, mIsBindFd, isSingleCam);
  CAM_ULOGM_DTAG_END();

  return mIsBindFd;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::checkDuringSeamless(
    const uint32_t caller,
    const uint32_t frameNo
) -> bool {
  bool isDuringSeamless = false;
  // 1. during seamless: seamless req enq and before deq -> force unbinding FD
  // 2. seamless request deq -> binding FD
  for (const auto& it_frameNo : mSeamlessReqUnDeqList) {
    isDuringSeamless = true;
    MY_LOGD("[S:%d F:%d] It's due to F(%d) seamless, unbinding FD",
        caller, frameNo, it_frameNo);
  }
  return isDuringSeamless;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::updateReconfigInfo(
    const uint32_t caller,
    const uint32_t frameNo,
    const bool isReconfig,
    const uint32_t streamingNum,
    const SensorMap<ActiveState>& activeStateMap
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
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

  std::ostringstream oss;
  if (streamingNum == 1 || hasOnOrResume || hasOffOrSuspend) {
    auto it = mSeamlessReqUnDeqList.begin();
    while (it != mSeamlessReqUnDeqList.end()) {
      const auto it_frameNo = *it;
      APPEND_LOGDT(oss, "Single cam streaming or resume/suspend, "
          "erase F(", it_frameNo, "), ");
      it = mSeamlessReqUnDeqList.erase(it);
    }
  }

  if (isReconfig) {
    if (streamingNum >= 2 && !hasOnOrResume && !hasOffOrSuspend) {
      if (mSeamlessReqUnDeqList.count(frameNo) == 0) {
        mSeamlessReqUnDeqList.emplace(frameNo);
      }
      APPEND_LOGDT(oss, "Seamless force unbinding FD case, ");
    } else {
      // ignore not focused seamless case
      APPEND_LOGDT(oss, "Not seamless unbinding FD case, ");
    }
  }

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %sisReconfig(%d) streamingNum(%d) hasOnOrResume(%d) "
      "hasOffOrSuspend(%d)", __FUNCTION__, oss.str().c_str(), isReconfig,
      streamingNum, hasOnOrResume, hasOffOrSuspend);
  MY_LOGD_IF((isReconfig || streamingNum == 1 || hasOnOrResume ||
      hasOffOrSuspend || mLogLevel >= 1), "[S:%d F:%d] %sisReconfig(%d)"
      " streamingNum(%d) hasOnOrResume(%d) hasOffOrSuspend(%d)",
      caller, frameNo, oss.str().c_str(), isReconfig,
      streamingNum, hasOnOrResume, hasOffOrSuspend);
  CAM_ULOGM_DTAG_END();
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::frameUpdated(
    const uint32_t frameNo
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  // Seamless request deq
  if (mSeamlessReqUnDeqList.count(frameNo)) {
    MY_LOGD("Seamless request deq, erase F(%d)", frameNo);
    mSeamlessReqUnDeqList.erase(frameNo);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::notifySOF(
    const uint32_t sensorId,
    const uint64_t& timestamp
) -> void {
  std::ostringstream oss;

  auto isFrameExtDone = [&, this](const auto& frameExt) -> bool {
    const auto& lastTimestamp = mSOFMap.at(sensorId);
    const auto& newTimestamp = timestamp;
    const auto&& frameExtRatio =
        static_cast<float>(newTimestamp - lastTimestamp) / 1000 /
        static_cast<float>(frameExt);
    APPEND_LOGDT(oss, "lastTimestamp(", lastTimestamp,
                     ") newTimestamp(", newTimestamp, ")");
    APPEND_LOGDT(oss, " frameExtRatio(", frameExtRatio,
                     ") frameExt(", frameExt, ")");

    return (frameExtRatio < 1.1 && frameExtRatio > 0.9);
  };

  {
    std::lock_guard<std::mutex> _lk(mSofLock);
    auto& resumeSofCount = mResumeSOFCount.at(sensorId);
    resumeSofCount++;
    APPEND_LOGDT(oss, "[S:", sensorId, " sofCount:", resumeSofCount, "]");

    auto& frameExt = mFrameExtMap.at(sensorId);
    // frameExt != 0 : need wait until frameExt done
    if (frameExt != 0 && resumeSofCount > 5) {
      // just avoid frameExt is unable to be 0
      frameExt = 0;
      MY_LOGW("sofCount(%d) too large, set frameExt as 0", resumeSofCount);
    } else if (frameExt != 0 && resumeSofCount > 2) {
      // if frame is extended, check if the extension is done
      if (isFrameExtDone(frameExt)) {
        frameExt = 0;
      }
    } else if (resumeSofCount == 2) {
      // 2nd SOF: query if frame is extended
      frameExt = queryFrameExt(sensorId);
    }
    APPEND_LOGDT(oss, " frameExt(", frameExt, ")");

    mSOFMap.at(sensorId) = timestamp;
  }

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
  MY_LOGD("%s", oss.str().c_str());
  CAM_ULOGM_DTAG_END();

  setIsVsyncSync(sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::getIsFrameExtDone(
    const std::set<uint32_t>& list
) -> bool {
  std::lock_guard<std::mutex> _lk(mSofLock);
  bool isDone = true;
  for (const auto& sensorId : list) {
    if (mFrameExtMap.at(sensorId) != 0) {
      isDone = false;
    }
  }
  return isDone;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::queryIsFrameExt(
    const uint32_t sensorId
) -> bool {
  std::lock_guard<std::mutex> _lk(mSofLock);
  return (mFrameExtMap.at(sensorId) != 0);
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::queryFrameExt(
    const uint32_t resumeSensorId
) -> uint32_t {
  std::ostringstream oss;

  auto halSensorList = IHalSensorList::get();
  auto sensorDevIdx = halSensorList->querySensorDevIdx(resumeSensorId);
  auto drvSensorId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);
  const auto&& frameLengthInfo = mpPipeMgr->
      getCurrentSensorFrameLengthInfo(drvSensorId);

  uint32_t frameExt = std::get<1>(frameLengthInfo);
  const auto&& frame_length = static_cast<float>(std::get<0>(frameLengthInfo));
  const auto&& extension = static_cast<float>(frameExt);
  const auto&& frameRatio = std::max(extension, frame_length) /
                    std::min(extension, frame_length);

  bool isFrameExt = (frameRatio > 1.5);

  APPEND_LOGDT(oss, ", frame_length", frame_length,
                   ") frameExt(", frameExt,
                   ") frameRatio(", frameRatio);
  APPEND_LOGDT(oss, ", isFrameExt", isFrameExt,
                   ") resumeSensorId(", resumeSensorId, ")");

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
  MY_LOGD("%s", oss.str().c_str());
  CAM_ULOGM_DTAG_END();
  return (isFrameExt ? frameExt : 0);
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::notifyRequestCome(
    const uint32_t caller,
    const uint32_t frameNo,
    const SensorMap<ActiveState>& activeStateMap,
    const std::set<uint32_t>& mwSyncList,
    const std::set<uint32_t>& lowFpsSensorList
) -> void {
  {
    std::lock_guard<std::mutex> _lk(mLock);
    mMwFrameSyncList = mwSyncList;
    mSendMwLowFpsSensorList = lowFpsSensorList;
  }

  {
    std::lock_guard<std::mutex> _lk(mSofLock);
    const auto& callerActiveState = activeStateMap.at(caller);
    if (callerActiveState == ACTIVE_STATE_RESUME ||
        callerActiveState == ACTIVE_STATE_ON) {
      // To avoid sof mis-send after reset resumeCount during informInflight
      // false or streamOff, reset again during resume
      mResumeSOFCount.at(caller) = 0;
    } else if (callerActiveState == ACTIVE_STATE_OFF) {
      // off sensor reset resumeCount during streamOff
      mResumeSOFCount.at(caller) = 0;
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::notifyInformInflight(
    const uint32_t caller,
    const bool isInflight
) -> void {
  // suspend sensor reset resumeCount during informInflight false
  std::lock_guard<std::mutex> _lk(mSofLock);
  if (!isInflight) {
    mResumeSOFCount.at(caller) = 0;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::getTimeStamp(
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
    if (extractedSofMap.count(sensorId) &&
        extractedSofMap.at(sensorId) != SOF_INITIAL_VALUE) {
      vTimeStamp.push_back(extractedSofMap.at(sensorId));
    }
  }
  return vTimeStamp;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::isTimeStampDiffLargerThan(
    const std::vector<uint64_t> &vTimeStamp,
    const uint64_t& tolerance
) -> bool {
  const auto& max = *max_element(vTimeStamp.begin(), vTimeStamp.end());
  const auto& min = *min_element(vTimeStamp.begin(), vTimeStamp.end());

  return ((max - min) > tolerance);
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::setIsVsyncSync(
    const uint32_t caller
) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  std::ostringstream oss;

  // get largest two sof
  uint32_t maxSofCountSesnor = NO_SENSOR;
  uint32_t max2SofCountSesnor = NO_SENSOR;
  {
    std::lock_guard<std::mutex> _lk(mSofLock);
    uint32_t maxCount = 0;
    uint32_t max2Count = 0;
    for (const auto& [sensorId, count] : mResumeSOFCount) {
      if (count > maxCount) { /*count == 0 is continue*/
        max2Count = maxCount;
        max2SofCountSesnor = maxSofCountSesnor;
        maxCount = count;
        maxSofCountSesnor = sensorId;
      } else if (count > max2Count) {
        max2Count = count;
        max2SofCountSesnor = sensorId;
      }
    }
  }

  const bool isMultiCam = (maxSofCountSesnor != NO_SENSOR &&
                           max2SofCountSesnor != NO_SENSOR);

  // for debug
  APPEND_LOGDT(oss, "mwSyncList:(");
  for (const auto& sensorId : mMwFrameSyncList) {
    APPEND_LOGDT(oss, sensorId, " ");
  }
  APPEND_LOGDT(oss, ")");

  bool isVsyncSync = false;
  // if single cam, set isVsyncSync false
  if (isMultiCam) {
    std::set<uint32_t> targetList {maxSofCountSesnor, max2SofCountSesnor};

    // for debug
    APPEND_LOGDT(oss, " targetList:(");
    for (const auto& sensorId : targetList) {
      APPEND_LOGDT(oss, sensorId, " ");
    }
    APPEND_LOGDT(oss, ")");

    const auto&& vTimeStamp =
        getTimeStamp(targetList, mSendMwLowFpsSensorList);
    if (vTimeStamp.size() > 1 &&
        !isTimeStampDiffLargerThan(vTimeStamp, mTimeStampAlignDiff)) {
      APPEND_LOGDT(oss, "TimestampDiff aligning");
      if (getIsFrameExtDone(targetList)) {
        isVsyncSync = true;
      } else {
        APPEND_LOGDT(oss, ", but larger frame ratio");
      }
    } else {
      APPEND_LOGDT(oss, "TimestampDiff larger than ", mTimeStampAlignDiff,
                        " ns, disable FrameSync");
    }
  }
  mIsVsyncSync = isVsyncSync;
  APPEND_LOGDT(oss, ", isMultiCam(", isMultiCam,
                   ") isVsyncSync(", mIsVsyncSync, ")");

  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(),
      "%s: %s", __FUNCTION__, oss.str().c_str());
  MY_LOGD_IF(isMultiCam || mLogLevel >= 1, "%s", oss.str().c_str());
  CAM_ULOGM_DTAG_END();

  return mIsVsyncSync;
}
/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncManager::queryIsVsyncSync(
) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  return mIsVsyncSync;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
