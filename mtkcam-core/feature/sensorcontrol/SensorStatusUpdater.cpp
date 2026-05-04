/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2022. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "mtkcam-SensorStatusUpdater"

#include "feature/sensorcontrol/SensorStatusUpdater.h"

#include <algorithm>
#include <unordered_map>
#include <memory>
#include <string>
#include <vector>
#include <utility>
#include <set>

#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_DEVICE);
//
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(c, ...) do { if (c) { MY_LOGV(__VA_ARGS__); } } while (0)
#define MY_LOGD_IF(c, ...) do { if (c) { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGI_IF(c, ...) do { if (c) { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(c, ...) do { if (c) { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(c, ...) do { if (c) { MY_LOGE(__VA_ARGS__); } } while (0)
/******************************************************************************
 *
 ******************************************************************************/
#define CHECK_NOT_NULLPTR(_x_, _errmsg_)    \
  do {                                      \
    if (_x_ == nullptr) {   \
      MY_LOGE("%s", _errmsg_);              \
      return -1;                            \
    }                                       \
  } while (0);

#define CHECK_OK(_x_, _errmsg_)             \
  do {                                      \
    auto result = _x_;                      \
    if (result != 0) {      \
      MY_LOGE("%s", _errmsg_);              \
      return result;                        \
    }                                       \
  } while (0);

namespace NSCam {
namespace sensorcontrol {

/******************************************************************************
 *
 ******************************************************************************/
SensorStatusUpdater::SensorStatusUpdater(
    std::vector<int32_t> const& vSensorId,
    uint32_t loglevel) : mvSensorId(vSensorId), mLogLevel(loglevel) {
  std::scoped_lock lk(mInstantLock);
  for (auto const& sensorId : mvSensorId) {
    std::queue<InstantSensorStatus> historyQueue;
    mvTransitionHistory.emplace(sensorId, std::move(historyQueue));
    mvLatestSensorActiveMap.emplace(sensorId, InstantSensorStatus::kUninit);
  }
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
              "vendor.debug.camera.log.SensorStatusUpdater", mLogLevel);
  MY_LOGD("mLogLevel(%d)", mLogLevel);
}

/******************************************************************************
 *
 ******************************************************************************/
SensorStatusUpdater::~SensorStatusUpdater() {}

/******************************************************************************
 *
 ******************************************************************************/
bool SensorStatusUpdater::updateStatus(
      uint32_t sensorId,
      InstantSensorStatus status) {
  std::scoped_lock lk(mInstantLock);
  auto oldState = mvLatestSensorActiveMap.at(sensorId);
  bool bSuccess = true;
  // finish configure
  if (oldState == InstantSensorStatus::kUninit) {
    mvLatestSensorActiveMap.at(sensorId) = status;
    // initial state
    if (status == InstantSensorStatus::kTransitionToStreaming ||
        status == InstantSensorStatus::kTransitionToStandby) {
      mvTransitionHistory.at(sensorId).emplace(status);
      MY_LOGD("cam%d: insert transition history", sensorId);
    }
    MY_LOGD("cam%d: %s -> %s, uninit case set directly", sensorId,
            getSensorStatusName(oldState).c_str(),
            getSensorStatusName(status).c_str());
    return true;
  }

  auto& historyQueue = mvTransitionHistory.at(sensorId);
  if (!historyQueue.empty()) {
    // valid transition pair
    if (((historyQueue.front() == InstantSensorStatus::kTransitionToStreaming ||
          historyQueue.front() ==
          InstantSensorStatus::kTransistionLowFpsToStreaming) &&
         status == InstantSensorStatus::kStreaming) ||
        (historyQueue.front() == InstantSensorStatus::kTransitionToStandby &&
         status == InstantSensorStatus::kStandby)) {
      MY_LOGD("cam%d: clear valid transition pair", sensorId);
      mvLatestSensorActiveMap.at(sensorId) = status;
      historyQueue.pop();
    }

    // update history transition to overtake transition
    // resume represents resume/stream-on, standby represets standby/stream-off
    // 1. resume -> standby -> resumeDone (skipped, use latest standby)
    // 2. standby -> resume -> suspendDone (skipped, use latest resume)
    if ((historyQueue.front() == InstantSensorStatus::kTransitionToStreaming &&
         status == InstantSensorStatus::kTransitionToStandby) ||
        (historyQueue.front() == InstantSensorStatus::kTransitionToStandby &&
         status == InstantSensorStatus::kTransitionToStreaming)) {
      MY_LOGD("cam%d: overwrite transition, history(%s) -> current(%s)",
              sensorId,
              getSensorStatusName(historyQueue.front()).c_str(),
              getSensorStatusName(status).c_str());
      mvLatestSensorActiveMap.at(sensorId) = status;
      historyQueue.pop();
      historyQueue.emplace(status);
    }

  } else {
    if (status == InstantSensorStatus::kTransitionToStreaming ||
        status == InstantSensorStatus::kTransitionToStandby ||
        status == InstantSensorStatus::kTransistionLowFpsToStreaming) {
      mvLatestSensorActiveMap.at(sensorId) = status;
      historyQueue.emplace(status);
      MY_LOGD("cam%d: insert transition history", sensorId);
    } else if (oldState == InstantSensorStatus::kStreaming &&
          status == InstantSensorStatus::kStreamingLowFps) {
      mvLatestSensorActiveMap.at(sensorId) = status;
      MY_LOGD("cam%d: %s -> %s, high to lowfps set directly", sensorId,
            getSensorStatusName(oldState).c_str(),
            getSensorStatusName(status).c_str());
    } else {
      bSuccess = false;
      MY_LOGW("cam%d: skip stable status(%s) due to empty transition history",
              sensorId, getSensorStatusName(status).c_str());
    }
  }

  MY_LOGD_IF(oldState != status || mLogLevel,
    "cam%d: %s -> %s success(%d) historyQueue(%d)",
    sensorId,
    getSensorStatusName(oldState).c_str(), getSensorStatusName(status).c_str(),
    bSuccess, !historyQueue.empty());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void SensorStatusUpdater::onSensorCallback(
      uint32_t reqNo __unused,
      uint32_t sensorId,
      SensorResult::SensorResultType const& cbType) {
  // record callback type to instant active map
  switch (cbType) {
    case SensorResult::SensorResultType::kResumeDone:
          // lowfps to high transistion also go to streaming state
          updateStatus(sensorId, InstantSensorStatus::kStreaming);
          break;
    case SensorResult::SensorResultType::kSuspendDone:
          updateStatus(sensorId, InstantSensorStatus::kStandby);
          break;
    case SensorResult::SensorResultType::kNone:
    default:
          MY_LOGE("NOT_REACHABLE: sensor:%d", sensorId);
          // updateStatus(sensorId, InstantSensorStatus::kUninit);
          break;
  }
  printStatus();
}

/******************************************************************************
 *
 ******************************************************************************/
bool SensorStatusUpdater::queryLatestCacheSensorStatus(
      SensorMap<InstantSensorStatus>& activeMap) {
  uint32_t queryId = mLatestQueryId;
  MY_LOGD_IF(mLogLevel, "mLatestQueryId=%d", queryId);
  queryCachedSensorStatus(queryId, activeMap);
  return true;
}

/******************************************************************************
 * Normally, reqNo is request no for current request.
 * For onPreEvaluateDecision, reqNo is considered as queryId for cache's key.
 ******************************************************************************/
bool SensorStatusUpdater::queryCachedSensorStatus(
      uint32_t reqNo,
      SensorMap<InstantSensorStatus>& activeMap) {
  std::scoped_lock lk(mCacheLock);
  //
  auto iter = mReqStatusCache.find(reqNo);
  if (iter != mReqStatusCache.end()) {
    activeMap = mReqStatusCache.at(reqNo);
  } else {
    queryCurrentSensorStatus(activeMap);
    mReqStatusCache.emplace(reqNo, activeMap);
    mLatestQueryId = reqNo;
    MY_LOGD_IF(mLogLevel,
      "id=%d create cache active map, sz=%zu",
      reqNo, mReqStatusCache.size());
  }
  return true;
}

/******************************************************************************
 * Normally, reqNo is request no for current request.
 * For onPreEvaluateDecision, reqNo is considered as queryId for cache's key.
 ******************************************************************************/
bool SensorStatusUpdater::cleanCache(uint32_t reqNo) {
  std::scoped_lock lk(mCacheLock);
  MY_LOGD_IF(mLogLevel, "id=%d", reqNo);
  return mReqStatusCache.erase(reqNo);
}

/******************************************************************************
 *
 ******************************************************************************/
bool SensorStatusUpdater::queryCurrentSensorStatus(
      SensorMap<InstantSensorStatus>& activeMap) const {
  std::scoped_lock lk(mInstantLock);
  std::string s = "(id:status)=";
  for (auto const& [id, status] : mvLatestSensorActiveMap) {
    activeMap.emplace(id, status);
  }
  if (mLogLevel) {
    for (auto const& [id, status] : mvLatestSensorActiveMap) {
      s = s + "(" + std::to_string(id) + ":"
            + getSensorStatusName(status) + ")";
    }
    MY_LOGD("%s", s.c_str());
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void SensorStatusUpdater::printStatus() const {
  if (mLogLevel) {
    std::scoped_lock lk(mInstantLock);
    std::string s = "(id:status)=";
    for (auto const& [id, status] : mvLatestSensorActiveMap) {
      s = s + "(" + std::to_string(id) + ":"
            + getSensorStatusName(status) + ")";
    }
    MY_LOGD("%s", s.c_str());
  }
}

};  // namespace sensorcontrol
};  // namespace NSCam
