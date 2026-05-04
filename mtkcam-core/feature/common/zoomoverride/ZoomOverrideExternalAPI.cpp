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

#include "ZoomOverrideMgr.h"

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

#include <algorithm>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <utility>
#include <unordered_map>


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

ZoomOverrideExternalAPI::ZoomOverrideExternalAPI(
    std::shared_ptr<IZoomOverrideMgr> &zoomOverrideMgr, int32_t logLevel) {
  pZoomOverrideMgr = zoomOverrideMgr;
  mLogLevel = logLevel;

  mSensorCropMapper = ISensorCropMapperFactory::createSensorCropMapperInstance(
      ISensorCropMapperFactory::CreationParams{
          .isConfig = true,
      });

  mpCustomZoomReader =
    NSCam::IGenericContainer<
      std::shared_ptr<NSCam::v3::CustomZoomRatioOverride>>::makeReader(
      LOG_TAG,
      static_cast<uint64_t>(IGenericContainerKey::VENDOR_ZOOM_RATIO_OVERRIDE));
  MY_LOGW_IF(!mpCustomZoomReader,
             "[Zoom Override]: mpCustomZoomReader is null!!");
}
/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideExternalAPI::configFspInfo(
       ZoomOverrideFspInfoConfig const& config) -> bool {
  mP2BundleCropMap = config.p2BundleCropMap;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideExternalAPI::configSensorInfo(
       ZoomOverrideSensorInfoConfig const& config) -> bool {
  SensorCropMapperConfig cropConfig;
  cropConfig.vSensorIdList = config.vSensorIdList;
  cropConfig.vInfo = config.vInfo;
  if (mSensorCropMapper) {
    mSensorCropMapper->config(cropConfig);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideExternalAPI::convertToTgDomain(int32_t sensorId,
                                                int32_t sensorMode,
                                                MRect const &srcRect,
                                                MRect &dstRect) -> bool {
  NSCamHW::HwTransHelper trans(sensorId);
  NSCamHW::HwMatrix active2Sensor;

  if (trans.getMatrixFromActive(sensorMode, active2Sensor)) {
    active2Sensor.transform(srcRect, dstRect);
  } else {
    MY_LOGW_IF(mLogLevel, "get matrix failed");
    dstRect = srcRect;
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideExternalAPI::updateSensorP1Crop(
      const int32_t sensorId __unused,
      const int32_t reqNo,
      SensorMap<MRect> const& cropRegionMap,
      ZoomOverrideP1Need &output) -> bool {
  auto pZoomOverrideTools = pZoomOverrideMgr.lock();

  for (auto [id, activeCrop] : cropRegionMap) {
    MRect sensorTgCrop;
    auto sensorMode = pZoomOverrideTools->getHistorySensorMode(reqNo, id);
    if (sensorMode == notStreaming)
      continue;
    convertToTgDomain(id, sensorMode, activeCrop, sensorTgCrop);

    // scaler crop convert to tg, bounded by bundle R1 YUV size
    MRect bundleR1Crop = sensorTgCrop;
    std::map<uint16_t, MRect> dmaSizeMap;
    bool r1exist = false;
    bool r3exist = false;

    if (pZoomOverrideTools->isPortExist(id, YUV_R1)) {
      pZoomOverrideTools->correctTgCropRegion(id, sensorMode, YUV_R1,
                                              bundleR1Crop);
      dmaSizeMap.emplace(YUV_R1, bundleR1Crop);
      r1exist = true;
    }

    // scaler crop convert to tg, bounded by bundle R3 YUV size
    MRect bundleR3Crop = sensorTgCrop;
    if (pZoomOverrideTools->isPortExist(id, YUV_R3)) {
      pZoomOverrideTools->correctTgCropRegion(id, sensorMode, YUV_R3,
                                              bundleR3Crop);
      dmaSizeMap.emplace(YUV_R3, bundleR3Crop);
      r3exist = true;
    }

    {
      MRect mainCrop;
      bool isP2R3Crop = mP2BundleCropMap.count(id) > 0
                            ? mP2BundleCropMap.at(id) == YUV_R3
                            : false;
      bool r2exist = true;
      if (isP2R3Crop && r3exist) {
        mainCrop = bundleR3Crop;
      } else if (r1exist) {
        mainCrop = bundleR1Crop;
      } else if (r3exist) {
        mainCrop = bundleR3Crop;
      } else {
        r2exist = false;
        MY_LOGE("unknown bundle R1/R3 crop, skip multicam crop setting.");
      }
      if (r2exist) {
        dmaSizeMap.emplace(YUV_R2, mainCrop);
      }
    }
    output.vP1DmaBoundedCropRegions[id] = std::move(dmaSizeMap);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideExternalAPI::updateSensorP2Crop(
    const int32_t sensorId __unused, const int32_t reqNo,
    SensorMap<MRect> const &cropRegionMap, ZoomOverrideP2Need &output) -> bool {
  auto pZoomOverrideTools = pZoomOverrideMgr.lock();

  for (auto [id, activeCrop] : cropRegionMap) {
    auto sensorMode = pZoomOverrideTools->getHistorySensorMode(reqNo, id);
    if (sensorMode == notStreaming)
      continue;
    MRect sensorTgCrop;
    convertToTgDomain(id, sensorMode, activeCrop, sensorTgCrop);
    pZoomOverrideTools->correctTgCropRegion(id, sensorMode,
                                            notCheckPortSize, sensorTgCrop);
    output.tgCropRegionList.emplace(id, sensorTgCrop);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideExternalAPI::getP1CropSetting(
    ZoomOverrideRequest const &input, ZoomOverrideP1Need &output)
    -> bool {
  // get AIDL zoom ratio
  std::shared_ptr<NSCam::v3::CustomZoomRatioOverride> cusData = nullptr;
  MY_LOGF_IF(!mpCustomZoomReader.get(), "CustomZoomReader not found");
  // get External zoom setting
  if (!(mpCustomZoomReader->cloneBack(cusData))) {
    MY_LOGW("[Zoom Override] reader return no zoom override data!!");
    return false;
  }

  MY_LOGD("ratio %.2f!!", cusData->mZoomRatio);
  // do override
  output.isZoomSettingOverride = cusData->isZoomRatioOverride;
  output.requestNo = -1;
  output.zoomRatio = cusData->mZoomRatio;
  output.zoomOverrideMode = ZoomOverrideMode::EXTERNAL_API;


  bool canOverrideP1 = output.isZoomSettingOverride &&
                       output.zoomRatio < input.zoomRatio;
  if (!canOverrideP1)
    return false;

  // do AIDL override
  SensorCropInput aidlInput;
  SensorCropOutput aidlOutput;
  aidlInput.isZoomOverride = cusData->isZoomRatioOverride;
  aidlInput.inputZoomRatio = cusData->mZoomRatio;
  // get custom crop region
  if (mSensorCropMapper) {
    mSensorCropMapper->getSensorCrop(aidlInput, aidlOutput);
    if (aidlOutput.isZoomOverride) {
      output.isZoomSettingOverride = aidlOutput.isZoomOverride;
      output.requestNo = input.requestNo;
      output.zoomRatio = aidlOutput.outputZoomRatio;
      output.zoomOverrideMode = ZoomOverrideMode::EXTERNAL_API;
      // do override
      // convert to TG domain
      const int32_t notNeedInputSensorId = -1;
      // TODO(MTK): remove input.sensorId in updateSensorP2Crop
      return updateSensorP1Crop(notNeedInputSensorId, input.requestNo,
                         aidlOutput.activeCropRegion, output);
    }
  }
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideExternalAPI::getP2CropSetting(ZoomOverrideRequest const &input,
                                               ZoomOverrideP2Need &output,
                                               bool manual) -> bool {
  // get AIDL zoom ratio
  std::shared_ptr<NSCam::v3::CustomZoomRatioOverride> cusData = nullptr;
  MY_LOGF_IF(!mpCustomZoomReader.get(), "CustomZoomReader not found");
  // get External zoom setting
  if (!(mpCustomZoomReader->cloneBack(cusData))) {
    MY_LOGW("[ZoomOverride] reader return no zoom override data!!");
    return false;
  }

  MY_LOGD("ratio %.2f!!", cusData->mZoomRatio);
  // do override
  output.isZoomSettingOverride = cusData->isZoomRatioOverride;
  output.requestNo = -1;
  output.zoomRatio = cusData->mZoomRatio;
  output.zoomOverrideMode = ZoomOverrideMode::EXTERNAL_API;

  bool canP2Override =
      (output.zoomRatio >= input.zoomRatio) && output.isZoomSettingOverride;
  canP2Override = canP2Override || manual;

  bool cannotOverride = !output.isZoomSettingOverride;
  if (manual && cannotOverride) {
    canP2Override = false;
    MY_LOGD("manual mode but the override function off");
  }
  MY_LOGD("canP2Override %d! manual:%d", canP2Override, manual);

  if (!canP2Override)
    return false;


  // do AIDL override
  SensorCropInput aidlInput;
  SensorCropOutput aidlOutput;
  aidlInput.isZoomOverride = cusData->isZoomRatioOverride;
  aidlInput.inputZoomRatio = cusData->mZoomRatio;
  // get custom crop region
  if (mSensorCropMapper) {
    mSensorCropMapper->getSensorCrop(aidlInput, aidlOutput);
    if (aidlOutput.isZoomOverride) {
      output.isZoomSettingOverride = aidlOutput.isZoomOverride;
      output.requestNo = input.requestNo;
      output.zoomRatio = aidlOutput.outputZoomRatio;
      output.zoomOverrideMode = ZoomOverrideMode::EXTERNAL_API;
      // do override
      // convert to TG domain
      const int32_t notNeedInputSensorId = -1;
      // TODO(MTK): remove input.sensorId in updateSensorP2Crop
      return updateSensorP2Crop(notNeedInputSensorId, input.requestNo,
                         aidlOutput.activeCropRegion, output);
    }
  }
  return false;
}

};  // namespace Feature
};  // namespace NSCam
