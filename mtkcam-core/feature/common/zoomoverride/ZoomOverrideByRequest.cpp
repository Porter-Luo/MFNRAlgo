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

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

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
ZoomOverrideByRequest::ZoomOverrideByRequest(
    std::shared_ptr<IZoomOverrideMgr> &zoomOverrideMgr, int32_t logLevel) {
  mpZoomSettingReader =
    NSCam::IGenericContainer<
      std::shared_ptr<ZoomOverrideSetting>>::makeReader(
      LOG_TAG,
      static_cast<uint64_t>(IGenericContainerKey::MTK_ZOOM_SETTINGS_OVERRIDE));

  MY_LOGD("[Zoom Override] ByRequest");
  MY_LOGW_IF(!mpZoomSettingReader,
             "[Zoom Override]: mpZoomSettingReader is null!!");
  pZoomOverrideMgr = zoomOverrideMgr;
  mLogLevel = logLevel;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideByRequest::getP1CropSetting(
    ZoomOverrideRequest const &input, ZoomOverrideP1Need &output)
    ->bool {
  std::shared_ptr<ZoomOverrideSetting> zsData = nullptr;
  MY_LOGF_IF(!mpZoomSettingReader.get(), "ZoomSettingReader not found");
  if (!(mpZoomSettingReader->cloneBack(zsData))) {
    MY_LOGW("reader return no zoom override data!!");
    return false;
  }

  MY_LOGD("latest req %d, ratio %.2f!!", zsData->requestNo, zsData->mZoomRatio);
  // do AOSP override
  output.isZoomSettingOverride = zsData->isZoomSettingsOverride;
  output.requestNo = zsData->requestNo;
  output.zoomRatio = zsData->mZoomRatio;
  output.zoomOverrideMode = ZoomOverrideMode::BY_REQUEST;

  bool canOverrideP1 = output.isZoomSettingOverride &&
                       output.requestNo >= input.requestNo &&
                       output.zoomRatio < input.zoomRatio;

  MY_LOGD("canOverrideP1 %d!", canOverrideP1);

  // cannot override: early return
  if (!canOverrideP1)
    return false;

  auto logOutputCropRegion = [&](int32_t sensorId, int32_t port,
                                 const MRect &cropRegion, const char *str) {
    MY_LOGD_IF(mLogLevel, "sensorId:%d port:%x crop(%s): %d %d %d %d", sensorId,
               port, str, cropRegion.p.x, cropRegion.p.y, cropRegion.s.w,
               cropRegion.s.h);
    return;
  };

  // P1 Node-----------------------------------------------------------
  // use P1NodeControlSensorCropRegion calculate vP1DmaBoundedCropregions
  auto pZoomOverrideTools = pZoomOverrideMgr.lock();

  auto getTgDomainCrop = [&](int32_t sensorId, int64_t port, int32_t sensorMode,
                             const MRect &cropRegion) {
    NSCamHW::HwTransHelper trans(sensorId);
    NSCamHW::HwMatrix active2Sensor;
    bool getMatrixSuccess =
        trans.getMatrixFromActive(sensorMode, active2Sensor);

    logOutputCropRegion(sensorId, port, cropRegion, "user:");

    NSCam::MRect senCrop;
    if (getMatrixSuccess) {
      active2Sensor.transform(cropRegion, senCrop);
    } else {
      MY_LOGD_IF(mLogLevel, "get matrix failed");
      senCrop = cropRegion;
    }
    logOutputCropRegion(sensorId, port, senCrop, "sensor");
    pZoomOverrideTools->correctTgCropRegion(sensorId, sensorMode,
                                            notCheckPortSize, senCrop);
    logOutputCropRegion(sensorId, port, senCrop, "sensor corrected");
    return senCrop;
  };

  // P1 Node for p1 node control sensor crop regions(with ISZ)
  SensorMap<std::map<uint16_t, MRect>> vP1DmaBoundedCropRegions;
  for (const auto &[sensorId, cropRegions] :
       zsData->vP1NodeControlSensorCropRegions) {
    auto targetSensorMode =
        pZoomOverrideTools->getHistorySensorMode(input.requestNo, sensorId);
    auto sourceSensorMode =
        pZoomOverrideTools->getHistorySensorMode(output.requestNo, sensorId);
    if (targetSensorMode == notStreaming)
      continue;

    for (const auto &[streamId, cropRegion] : cropRegions) {
      auto port = NSCam::StreamIdUtils::getP1DMAPort(streamId);
      auto sensorId = NSCam::StreamIdUtils::getP1SensorId(streamId);
      logOutputCropRegion(sensorId, port, cropRegion, "original");
      MRect finalCrop = cropRegion;
      NSCamHW::HwMatrix transformMatrix;
      if (targetSensorMode != sourceSensorMode &&
          getTransformMatrix(sensorId, targetSensorMode, sourceSensorMode,
                             transformMatrix)) {
        transformMatrix.transform(cropRegion, finalCrop);
        logOutputCropRegion(sensorId, port, finalCrop, "ISZ trans<->");
      }
      pZoomOverrideTools->correctTgCropRegion(
          sensorId, targetSensorMode, port, finalCrop);
        logOutputCropRegion(sensorId, port, finalCrop, "corrected");
      vP1DmaBoundedCropRegions[sensorId][port] = finalCrop;
    }
  }
  // P1 Node for CustomStreams(with ISZ)----------------------------------
  for (auto const &cropPair : zsData->customStreamCropSettings) {
    auto port = NSCam::StreamIdUtils::getP1DMAPort(cropPair.first);
    auto sensorId = NSCam::StreamIdUtils::getP1SensorId(cropPair.first);
    auto sensorMode =
        pZoomOverrideTools->getHistorySensorMode(input.requestNo, sensorId);
    if (sensorMode == notStreaming)
      continue;
    vP1DmaBoundedCropRegions[sensorId][port] =
        getTgDomainCrop(sensorId, port, sensorMode, cropPair.second);
  }


  //  FD & ME bundle check
  //  that is calculate in RequestMetadataPolicy,
  //  but still need calculate
  for (auto &[sensorId, cropRegions] : vP1DmaBoundedCropRegions) {
    for (auto &[port, cropRegion] : cropRegions) {
      if (port == camsys::p1dma::FD || port == camsys::p1dma::ME) {
        cropRegion = cropRegions.count(camsys::p1dma::YUV_R3)
                         ? cropRegions[camsys::p1dma::YUV_R3]
                         : cropRegions[camsys::p1dma::YUV_R1];
      }
    }
  }

  //  -------------output setting----------------------------------
  output.vP1DmaBoundedCropRegions = std::move(vP1DmaBoundedCropRegions);
  output.mScalerCropRegion = zsData->mScalerCropRegion;
  ::memcpy(&(output.newMeta), &(zsData->newMeta), sizeof(ZoomOverrideMeta));

  getP2CropSetting(input, mP2Cached[input.requestNo], true);
  const int32_t limitCachedSize = 10;
  if (mP2Cached.size() > limitCachedSize) {
    mP2Cached.erase(mP2Cached.begin());
  }

  //  -------------log printing ----------------------------------
  if (mLogLevel) {
    for (auto &[sensorId, p1BoundedCrop] : vP1DmaBoundedCropRegions)
      for (auto &[port, cropRegion] : p1BoundedCrop) {
        MY_LOGD("[Zoom Override] sensorId:%d port:%d cropRegion: %d,%d,%d,%d",
                port, sensorId, cropRegion.p.x, cropRegion.p.y,
                cropRegion.width(), cropRegion.height());
      }
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideByRequest::getP2CropSetting(ZoomOverrideRequest const &input,
                                             ZoomOverrideP2Need &output,
                                             bool manual) -> bool {
  std::shared_ptr<ZoomOverrideSetting> zsData = nullptr;
  MY_LOGF_IF(!mpZoomSettingReader.get(), "ZoomSettingReader not found");

  if (!(mpZoomSettingReader->cloneBack(zsData))) {
    MY_LOGD("reader return no zoom override data!!");
  }

  // do AOSP override
  output.isZoomSettingOverride = zsData->isZoomSettingsOverride;
  output.requestNo = zsData->requestNo;
  output.zoomRatio = zsData->mZoomRatio;
  output.zoomOverrideMode = ZoomOverrideMode::BY_REQUEST;

  bool canP2Override = (output.requestNo > input.requestNo &&
                        output.zoomRatio >= input.zoomRatio) &&
                       output.isZoomSettingOverride;
  canP2Override = canP2Override || manual;

  bool cannotOverride =
      (output.requestNo <= input.requestNo) || !output.isZoomSettingOverride;
  if (manual && cannotOverride) {
    canP2Override = false;
    MY_LOGD("manual mode but the override function off");
  }
  MY_LOGD("canP2Override %d! manual:%d", canP2Override, manual);

  if (!canP2Override) {
    // if P1 override, p2 must get the cached or crop override
    if (mP2Cached.count(input.requestNo)) {
      output = mP2Cached[input.requestNo];
      mP2Cached.erase(input.requestNo);
      return true;
    }

    return false;
  }

  // preTPI
  {
    output.tgCropRegionList = zsData->tgCropRegionList;
    output.tgCropRegionList_Cap = zsData->tgCropRegionList_Cap;
    output.sensorScalerCropRegionList = zsData->sensorScalerCropRegionList;
    output.sensorScalerCropRegionList_Cap =
        zsData->sensorScalerCropRegionList_Cap;
    output.mScalerCropRegion = zsData->mScalerCropRegion;
  }

  std::vector<uint32_t> sensorList;
  for (const auto &[sensorId, rect] : output.tgCropRegionList) {
    sensorList.push_back(sensorId);
  }

  auto pZoomOverrideTools = pZoomOverrideMgr.lock();

  for (uint32_t sensorId : sensorList) {
    auto targetSensorMode = pZoomOverrideTools->getHistorySensorMode(
        input.requestNo, sensorId);
    auto sourceSensorMode = pZoomOverrideTools->getHistorySensorMode(
        output.requestNo, sensorId);

    if (targetSensorMode == notStreaming)
      continue;

    MY_LOGD_IF(mLogLevel, "inputRequest:%d outputRequest:%d", input.requestNo,
               output.requestNo);
    MY_LOGD_IF(mLogLevel, "inputMode:%d outputMode:%d", targetSensorMode,
               sourceSensorMode);

    NSCamHW::HwMatrix transformMatrix;
    if (targetSensorMode != sourceSensorMode &&
        getTransformMatrix(sensorId, targetSensorMode, sourceSensorMode,
                           transformMatrix)) {
      MRect finalCrop;
      if (output.tgCropRegionList_Cap.count(sensorId)) {
        transformMatrix.transform(
            output.tgCropRegionList_Cap.at(sensorId), finalCrop);
        pZoomOverrideTools->correctTgCropRegion(
            sensorId, targetSensorMode, notCheckPortSize, finalCrop);
        output.tgCropRegionList_Cap[sensorId] = finalCrop;
      }
      if (output.tgCropRegionList.count(sensorId)) {
        transformMatrix.transform(output.tgCropRegionList.at(sensorId),
                                  finalCrop);
        pZoomOverrideTools->correctTgCropRegion(
            sensorId, targetSensorMode, notCheckPortSize, finalCrop);
        output.tgCropRegionList[sensorId] = finalCrop;
      }
    } else {
      MY_LOGW("[Zoom Override] tg not change or get matrix failed");
    }
  }

  ::memcpy(&(output.newMeta), &(zsData->newMeta), sizeof(ZoomOverrideMeta));
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ZoomOverrideByRequest::get3ACropSetting(
    ZoomOverrideRequest const &input __unused, ZoomOverride3ANeed &output)
    -> bool {
  std::shared_ptr<ZoomOverrideSetting> zsData = nullptr;
  MY_LOGF("[Zoom Override] By Request still not support 3A override");

  MY_LOGF_IF(!mpZoomSettingReader.get(), "ZoomSettingReader not found");

  if (!(mpZoomSettingReader->cloneBack(zsData))) {
    MY_LOGD("[Zoom Override] reader return no zoom override data!!");
    return false;
  }

  // do AOSP override
  output.isZoomSettingOverride = zsData->isZoomSettingsOverride;
  output.requestNo = zsData->requestNo;
  output.zoomRatio = zsData->mZoomRatio;
  output.zoomOverrideMode = ZoomOverrideMode::BY_REQUEST;

  // 3A
  {
    // 3A AA domain
    output.sensorAfRegionList = zsData->sensorAfRegionList;
    output.sensorAeRegionList = zsData->sensorAeRegionList;
    output.sensorAwbRegionList = zsData->sensorAwbRegionList;
    // 3A TG domain
    output.sensorTgAfRegionList = zsData->sensorTgAfRegionList;
    output.sensorTgAeRegionList = zsData->sensorTgAeRegionList;
    output.sensorTgAwbRegionList = zsData->sensorTgAwbRegionList;
  }
  return true;
}

auto ZoomOverrideByRequest::getTransformMatrix(
    int32_t sensorId, int32_t targetSensorMode, int32_t sourceSensorMode,
    NSCamHW::HwMatrix & transformMatrix)->bool {
  NSCamHW::HwTransHelper trans(sensorId);
  NSCamHW::HwMatrix active2SensorTarget;
  NSCamHW::HwMatrix sensor2ActiveSource;
  MY_LOGD("[Zoom Override] sensor mode not match, prepare recalculating");

  bool successGetMatrix =
      (trans.getMatrixFromActive(targetSensorMode, active2SensorTarget) &&
            trans.getMatrixToActive(sourceSensorMode, sensor2ActiveSource));

  transformMatrix = active2SensorTarget * sensor2ActiveSource;
  return successGetMatrix;
}

};  // namespace Feature
};  // namespace NSCam
