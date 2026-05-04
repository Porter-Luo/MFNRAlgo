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
/* MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "mtkcam-ZoomOverrideMgr"

#include "feature/common/zoomoverride/ZoomOverrideMgr.h"

#include <pipeline/hwnode/MyUtils.h>
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <mtkcam-interfaces/custom/feature/zoomoverride/ISensorCropMapper.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/hw/IGenericContainer.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/hw/HwTransform.h>
#include <mtkcam-interfaces/pipeline/hwnode/StreamId.h>
#include <mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <utility>
#include <unordered_map>

using NSCam::utility::ICamsysSensorInfoHelper;

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_MTK_SENSOR_MODE_HELPER);

#define MY_DEBUG(level, fmt, arg...)                                       \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_WARN(level, fmt, arg...)                                        \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_ERROR_ULOG(level, fmt, arg...)                                  \
  do {                                                                     \
    CAM_ULOGM##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                     ##arg);                                               \
  } while (0)

#define MY_ERROR(level, fmt, arg...)                                     \
  do {                                                                   \
    CAM_LOG##level("[%s::%s] " fmt, mInstanceName.c_str(), __FUNCTION__, \
                   ##arg);                                               \
  } while (0)

#define MY_LOGV(...) MY_DEBUG(V, __VA_ARGS__)
#define MY_LOGD(...) MY_DEBUG(D, __VA_ARGS__)
#define MY_LOGI(...) MY_DEBUG(I, __VA_ARGS__)
#define MY_LOGW(...) MY_WARN(W, __VA_ARGS__)
#define MY_LOGE(...) MY_ERROR_ULOG(E, __VA_ARGS__)
#define MY_LOGA(...) MY_ERROR(A, __VA_ARGS__)
#define MY_LOGF(...) MY_ERROR(F, __VA_ARGS__)

//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)
/******************************************************************************
 *
 ******************************************************************************/
#ifdef __cplusplus
#define CC_LIKELY_SC(exp) (__builtin_expect(!!(exp), true))
#define CC_UNLIKELY_SC(exp) (__builtin_expect(!!(exp), false))
#else
#define CC_LIKELY_SC(exp) (__builtin_expect(!!(exp), 1))
#define CC_UNLIKELY_SC(exp) (__builtin_expect(!!(exp), 0))
#endif

#define CHECK_NOT_NULLPTR(_x_, _errmsg_)  \
  do {                                    \
    if (CC_UNLIKELY_SC(_x_ == nullptr)) { \
      MY_LOGE("%s", _errmsg_);            \
      return -1;                          \
    }                                     \
  } while (0);

#define CHECK_OK(_x_, _errmsg_)        \
  do {                                 \
    auto result = _x_;                 \
    if (CC_UNLIKELY_SC(result != 0)) { \
      MY_LOGE("%s", _errmsg_);         \
      return result;                   \
    }                                  \
  } while (0);


using NSCam::camsys::p1dma::YUV_R1;
using NSCam::camsys::p1dma::YUV_R2;
using NSCam::camsys::p1dma::YUV_R3;

namespace NSCam {
namespace Feature {

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IZoomOverrideMgr> IZoomOverrideMgr::getInstance(void) {
  static std::mutex gLock;
  //
  std::lock_guard<std::mutex> _lk(gLock);
  static std::shared_ptr<IZoomOverrideMgr> gpZoomOverrideMgr;

  if (gpZoomOverrideMgr == nullptr) {
    auto p = std::make_shared<ZoomOverrideMgr>();
    gpZoomOverrideMgr = std::dynamic_pointer_cast<IZoomOverrideMgr>(p);
    CAM_ULOGM_ASSERT(!(gpZoomOverrideMgr == nullptr),
                     "create ZoomOverrideMgr fail");
  }
  return gpZoomOverrideMgr;
}
/******************************************************************************
 *
 ******************************************************************************/
ZoomOverrideMgr::ZoomOverrideMgr() {
  MY_LOGD("[Zoom Override]: create instance +");
  std::lock_guard<std::mutex> lock(mLock);

  mLogLevel = Utils::Properties::property_get_int32(
      "vendor.debug.camera.zoomOverride.log", 0);
  mCloseP1OverrideDebug = Utils::Properties::property_get_int32(
      "vendor.debug.camera.zoomOverride.closeP1Override", 0);
  mCloseP2OverrideDebug = Utils::Properties::property_get_int32(
      "vendor.debug.camera.zoomOverride.closeP2Override", 0);

  MY_LOGD("[Zoom Override]: create instance - logLevel:%d", mLogLevel);
}
/******************************************************************************
 *
 ******************************************************************************/
ZoomOverrideMgr::~ZoomOverrideMgr() {}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::initialize(ZoomOverrideMode init) -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  mZoomOverrideMode = init;

  int32_t debugMode = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.zoomoverride.mode", -1);
  if (debugMode != -1) {
    mZoomOverrideMode = static_cast<ZoomOverrideMode>(debugMode);
  }

  auto Instance = IZoomOverrideMgr::getInstance();

  zoomOverrideHelper.clear();
  historySensorMode.clear();
  p1StreamIds.clear();
  mZoomOverrideP1Cached.clear();
  mvPhysicalMainYuvSize.clear();
  mvSensorSize.clear();

  switch (mZoomOverrideMode) {
  case ZoomOverrideMode::EXTERNAL_API:
    zoomOverrideHelper.emplace(mZoomOverrideMode,
         std::make_unique<ZoomOverrideExternalAPI>(Instance, mLogLevel));
    break;
  case ZoomOverrideMode::INSTANT_REQUEST:
    zoomOverrideHelper.emplace(mZoomOverrideMode,
         std::make_unique<ZoomOverrideInstantRequest>(Instance, mLogLevel));
    break;
  case ZoomOverrideMode::BY_REQUEST:
    zoomOverrideHelper.emplace(mZoomOverrideMode,
          std::make_unique<ZoomOverrideByRequest>(Instance, mLogLevel));
    break;
  case ZoomOverrideMode::NONE:
  default:
    break;
  }

  p1StreamIds.clear();
  MY_LOGD("[Zoom Override] ZoomOverride Mode: %d ", mZoomOverrideMode);

  return true;
}

auto ZoomOverrideMgr::configFspInfo(
       ZoomOverrideFspInfoConfig const& config) -> bool {
  std::lock_guard<std::mutex> lock(mLock);

  if (mZoomOverrideMode == ZoomOverrideMode::EXTERNAL_API) {
    zoomOverrideHelper.at(mZoomOverrideMode)->configFspInfo(config);
  }

  return true;
}

auto ZoomOverrideMgr::configSensorInfo(
       ZoomOverrideSensorInfoConfig const& config) -> bool {
  std::lock_guard<std::mutex> lock(mLock);

  if (mZoomOverrideMode == ZoomOverrideMode::EXTERNAL_API) {
    zoomOverrideHelper.at(mZoomOverrideMode)->configSensorInfo(config);
  }

  return true;
}

auto ZoomOverrideMgr::configSensorBehaviorInfo(
       ZoomOverrideSensorBehaviorInfoConfig const& config) -> bool {
  std::lock_guard<std::mutex> lock(mLock);

  mvPhysicalMainYuvSize = config.vPhysicalMainYuvSize;
  return true;
}

auto ZoomOverrideMgr::storeOverrideSetting(
    IMetadata const *pAppMeta,
    const std::unordered_map<uint32_t, uint64_t> &streamIdMapping)
    -> bool{
  std::lock_guard<std::mutex> lock(mLock);
  if (mZoomOverrideMode == ZoomOverrideMode::INSTANT_REQUEST) {
    zoomOverrideHelper.at(mZoomOverrideMode)
        ->storeOverrideSetting(pAppMeta, streamIdMapping);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::getP1CropSetting(ZoomOverrideRequest const &input,
                                       ZoomOverrideP1Need &output)
    ->bool {
  std::lock_guard<std::mutex> lock(mLock);
  if (mCloseP1OverrideDebug)
    return false;

  //  read meta and AIDL container to decide if zoom override
  MY_LOGD("meta req %d, ratio %.2f!!", input.requestNo, input.zoomRatio);

  //  1. check P1 cached exist, if exist, return cached result
  if (mZoomOverrideP1Cached.count(input.requestNo)) {
    MY_LOGD_IF(mLogLevel, "requestNo:%d sensorId:%d use zoom override cached",
            input.requestNo, input.sensorId);
    output = mZoomOverrideP1Cached[input.requestNo].second;
    return mZoomOverrideP1Cached[input.requestNo].first;
  }

  //  cached processing function, maintain almost 3 cached size
  auto removeTooMuchCached = [&] {
    const int32_t limitCachedSize = 3;
    if (mZoomOverrideP1Cached.size() > limitCachedSize) {
      //  erase smallest requestNo
      MY_LOGD_IF(mLogLevel, "remove zoom override cached,request %u",
                 mZoomOverrideP1Cached.begin()->first);
      mZoomOverrideP1Cached.erase(mZoomOverrideP1Cached.begin());
    }
  };

  //  2. getP1CropSetting from ZoomOverride Module
  if (zoomOverrideHelper.count(mZoomOverrideMode)) {
    bool ret = zoomOverrideHelper.at(mZoomOverrideMode)
                   ->getP1CropSetting(input, output);
    mZoomOverrideP1Cached[input.requestNo] = {ret, output};
    removeTooMuchCached();
    return ret;
  } else {
    output.isZoomSettingOverride = false;
    output.zoomOverrideMode = ZoomOverrideMode::NONE;
    return false;
  }

  MY_LOGF("[Zoom Override] wrong flow!");
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::getP2CropSetting(ZoomOverrideRequest const &input,
                                       ZoomOverrideP2Need &output, bool manual)
    ->bool {
  std::lock_guard<std::mutex> lock(mLock);
  if (mCloseP2OverrideDebug)
    return false;

  //  read meta and AIDL container to decide if zoom override
  MY_LOGD("meta req %d, ratio %.2f!!", input.requestNo, input.zoomRatio);

  if (zoomOverrideHelper.count(mZoomOverrideMode)) {
    return zoomOverrideHelper.at(mZoomOverrideMode)
        ->getP2CropSetting(input, output, manual);
  } else {
    output.isZoomSettingOverride = false;
    output.zoomOverrideMode = ZoomOverrideMode::NONE;
    return false;
  }

  MY_LOGF("[Zoom Override] wrong flow!");
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::get3ACropSetting(ZoomOverrideRequest const &input,
                                       ZoomOverride3ANeed &output)
    ->bool {
  std::lock_guard<std::mutex> lock(mLock);

  //  read meta and AIDL container to decide if zoom override
  MY_LOGD("meta req %d, ratio %.2f!!", input.requestNo, input.zoomRatio);

  if (zoomOverrideHelper.count(mZoomOverrideMode)) {
    zoomOverrideHelper.at(mZoomOverrideMode)->get3ACropSetting(input, output);
    return true;
  } else {
    output.isZoomSettingOverride = false;
    output.zoomOverrideMode = ZoomOverrideMode::NONE;
    return false;
  }

  MY_LOGF("[Zoom Override] wrong flow!");
  return false;
}


/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::getHistorySensorMode(int32_t reqNo, int32_t sensorId)
    ->int32_t {
  //  find Matched sensor data
  auto matchData = std::find_if(
      historySensorMode.begin(), historySensorMode.end(),
      [&](const std::pair<uint32_t, SensorMap<uint32_t>> &history) {
        return (history.first == reqNo);
      });

  if (matchData == historySensorMode.end())
    MY_LOGF("reqNo %d history not found", reqNo);

  if (!matchData->second.count(sensorId))
    MY_LOGW("reqNo %d sensorId %d not found, is the sensor resuming?", reqNo,
            sensorId);

  auto sensorMode = matchData->second.at(sensorId);
  MY_LOGD_IF(mLogLevel, "[Zoom Override] reqNo:%d sensorId:%d sensor mode: %d",
             reqNo, sensorId, sensorMode);
  return sensorMode;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::getHistoryP1StreamIds(int32_t reqNo)
    ->std::set<StreamId_T> {
  return (p1StreamIds.count(reqNo))?
    p1StreamIds[reqNo] : std::set<StreamId_T>();
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::setDynamicData(uint32_t reqNo,
                                     const SensorMap<uint32_t> &sensorModeMap)
    ->bool {
  std::lock_guard<std::mutex> lock(mLock);
  const int32_t historyNum = 20;

  if (historySensorMode.empty()) {
    historySensorMode[reqNo] = sensorModeMap;
  } else {
    MY_LOGD_IF(mLogLevel && sensorModeMap.empty(),
               "[Zoom Override][Repeating] req %d, keep last data req %d",
               reqNo, historySensorMode.rbegin()->first);

    historySensorMode[reqNo] = sensorModeMap.empty()
                                   ? historySensorMode.rbegin()->second
                                   : sensorModeMap;
  }

  if (historySensorMode.size() > historyNum) {
    MY_LOGD_IF(mLogLevel,
               "[Zoom Override] remove historySensorMode record, req %d",
               historySensorMode.begin()->first);
    historySensorMode.erase(historySensorMode.begin());
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::setDynamicData2(uint32_t reqNo,
                                     const std::set<int64_t> &streamIds)
    ->bool {
  std::lock_guard<std::mutex> lock(mLock);
  const int32_t historyNum = 20;

  if (p1StreamIds.empty()) {
    p1StreamIds[reqNo] = streamIds;
  } else {
    MY_LOGD_IF(mLogLevel && streamIds.empty(),
               "[Zoom Override][Repeating] req %d, keep last data req %d",
               reqNo, p1StreamIds.rbegin()->first);
    p1StreamIds[reqNo] =
        streamIds.empty() ? p1StreamIds.rbegin()->second : streamIds;
  }

  if (p1StreamIds.size() > historyNum) {
    MY_LOGD_IF(mLogLevel, "[Zoom Override] remove p1 streamIds record, req %d",
               p1StreamIds.begin()->first);
    p1StreamIds.erase(p1StreamIds.begin());
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideMgr::correctTgCropRegion(int32_t sensorId,
                                             int32_t sensorMode,
                                             int32_t port, MRect &cropRegion)
    -> bool {
  if (!mvSensorSize.count(sensorId) ||
      !mvSensorSize[sensorId].count(sensorMode)) {
    MSize maxSize;
    std::shared_ptr<ICamsysSensorInfoHelper> pCamsysSensorInfoHelper =
        ICamsysSensorInfoHelper::getInstance();
    bool ret = pCamsysSensorInfoHelper->getSensorSize(
        static_cast<int32_t>(sensorId), sensorMode, maxSize);
    MY_LOGF_IF(!ret,
               "CamsysSensorInfoHelper getSensorSize Failed sensorId %d "
               ",sensorMode %d",
               sensorId, sensorMode);
    mvSensorSize[sensorId][sensorMode] = maxSize;
  }
  MY_LOGD("sensorId:%d sensorMode:%d originalTgCrop:(%d,%d)(%dx%d) ", sensorId,
          sensorMode, cropRegion.p.x, cropRegion.p.y, cropRegion.s.w,
          cropRegion.s.h);

  // maxSize Check
  const MSize &maxSize = mvSensorSize.at(sensorId).at(sensorMode);
  // outOfBound Check
  if (cropRegion.s.w > maxSize.w || cropRegion.s.h > maxSize.h) {
    MY_LOGW(
        "sensorId:%d sensorMode:%d  crop > maxSize crop: %dx%d maxSize:%dx%d",
        sensorId, sensorMode, cropRegion.s.w, cropRegion.s.h, maxSize.w,
        maxSize.h);
    float aspectRatio =  static_cast<float>(cropRegion.s.w)/cropRegion.s.h;
    MSize temp(0, 0);
    if (cropRegion.s.w > maxSize.w) {
      temp.w = maxSize.w;
      temp.h = std::round(maxSize.w / aspectRatio);
      cropRegion.s.w = temp.w;
      cropRegion.s.h = temp.h;
    }
    if (cropRegion.s.h > maxSize.h) {
      temp.w = std::round(maxSize.h * aspectRatio);
      temp.h = maxSize.h;
      cropRegion.s.w = temp.w;
      cropRegion.s.h = temp.h;
    }
    cropRegion.p.x = (maxSize.w - temp.w) / 2;
    cropRegion.p.y = (maxSize.h - temp.h) / 2;
    cropRegion.s.w = temp.w;
    cropRegion.s.h = temp.h;
    MY_LOGD(
        "sensorId:%d sensorMode:%d max size correctedTgCrop:(%d,%d)(%dx%d) ",
        sensorId, sensorMode, cropRegion.p.x, cropRegion.p.y, cropRegion.s.w,
        cropRegion.s.h);
  }

  // minSize Check(only p1 port)
  if (port != notCheckPortSize && mvPhysicalMainYuvSize[sensorId].count(port)) {
    const MSize &minSize = mvPhysicalMainYuvSize[sensorId][port];
    MSize temp(0, 0);
    if (cropRegion.s.w < minSize.w || cropRegion.s.h < minSize.h) {
      MY_LOGW("sensorId:%d sensorMode:%d : crop < minSize crop %dx%d "
              "minSize:%dx%d",
              sensorId, sensorMode, cropRegion.s.w, cropRegion.s.h, minSize.w,
              minSize.h);
      float aspectRatio =  static_cast<float>(cropRegion.s.w)/cropRegion.s.h;
      MSize temp(0, 0);
      if (cropRegion.s.w < minSize.w) {
        temp.w = minSize.w;
        temp.h = std::round(minSize.w / aspectRatio);
        cropRegion.s.w = temp.w;
        cropRegion.s.h = temp.h;
      }
      if (cropRegion.s.h < minSize.h) {
        temp.w = std::round(minSize.h * aspectRatio);
        temp.h = minSize.h;
        cropRegion.s.w = temp.w;
        cropRegion.s.h = temp.h;
      }
      cropRegion.p.x = (maxSize.w - temp.w) / 2;
      cropRegion.p.y = (maxSize.h - temp.h) / 2;
      cropRegion.s.w = temp.w;
      cropRegion.s.h = temp.h;
    }
    MY_LOGD(
        "sensorId:%d sensorMode:%d min size correctedTgCrop:(%d,%d)(%dx%d) ",
        sensorId, sensorMode, cropRegion.p.x, cropRegion.p.y, cropRegion.s.w,
        cropRegion.s.h);
  }

  if (cropRegion.p.x < 0) {
    cropRegion.p.x = 0;
    MY_LOGW("sensorId:%d sensorMode:%d : point x < 0 fix to left", sensorId,
            sensorMode);
  }
  if (cropRegion.p.y < 0) {
    cropRegion.p.y = 0;
    MY_LOGW("sensorId:%d sensorMode:%d : point y < 0 fix to top", sensorId,
            sensorMode);
  }
  if (cropRegion.p.x + cropRegion.s.w > maxSize.w) {
    cropRegion.p.x = maxSize.w - cropRegion.s.w;
    MY_LOGW("sensorId:%d sensorMode:%d : width out of bound fix to right",
            sensorId, sensorMode);
  }
  if (cropRegion.p.y + cropRegion.s.h > maxSize.h) {
    cropRegion.p.y = maxSize.h - cropRegion.s.h;
    MY_LOGW("sensorId:%d sensorMode:%d : height out of bound fix to bottom",
            sensorId, sensorMode);
  }

  MY_LOGD("sensorId:%d sensorMode:%d correctedTgCrop:(%d,%d)(%dx%d) ", sensorId,
          sensorMode, cropRegion.p.x, cropRegion.p.y, cropRegion.s.w,
          cropRegion.s.h);

  return true;
}

auto ZoomOverrideMgr::isPortExist(int32_t sensorId, int32_t port)
    -> bool {
  return mvPhysicalMainYuvSize.count(sensorId) &&
         mvPhysicalMainYuvSize[sensorId].count(port);
}
};  // namespace Feature
};  // namespace NSCam
