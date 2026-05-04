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

#include "feature/common/zoomoverride/SensorCropMapper.h"

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/hw/IGenericContainer.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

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

namespace NSCam {
namespace Feature {


/******************************************************************************
 *
 ******************************************************************************/
SensorCropMapper::SensorCropMapper(CreationParams const& creationParams,
                                   const char* subName)
  : ISensorCropMapper() {
  MY_LOGD("SCM: create instance +");

  MY_LOGD("SCM: create instance -");
}
/******************************************************************************
 *
 ******************************************************************************/
SensorCropMapper::~SensorCropMapper() {}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropMapper::initialize(SensorCropMapperInit const& init) -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropMapper::config(SensorCropMapperConfig const& config) -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  mvSensorIdList = config.vSensorIdList;
  mvInfo = config.vInfo;
  return true;
}

/******************************************************************************
 * return positive radians
 ******************************************************************************/
float SensorCropMapper::degreeToRadians(float degree) {
  degree = fmod(degree, 360.0f);
  if (degree < 0.0f) {
    degree += 360.0f;
  }
  return degree * M_PI / 180.0f;
}
/******************************************************************************
 *
 ******************************************************************************/
float SensorCropMapper::degreeRatio(float degree1, float degree2) {
  // return Ratio of degree, e.g. 50deg/60deg->0.8076
  return tan(degreeToRadians(degree1 / 2.0f)) /
         tan(degreeToRadians(degree2 / 2.0f));
}
/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropMapper::getSensorCrop(SensorCropInput const& input,
                                     SensorCropOutput &out) -> bool {
  std::lock_guard<std::mutex> lock(mLock);

  out.isZoomOverride = false;

  auto iter = mvInfo.find(mvSensorIdList[0]);
  if (iter == mvInfo.end()) {
    MY_LOGE("cannot find in mvInfo. sensorId(%d)", mvSensorIdList[0]);
    return false;
  }
  auto masterInfo = iter->second;
  MRect appCropRegion;

  // for per-frame sensor debug:
  // 1. setprop vendor.debug.camera.sensorcontroldecision 3
  // 2. setprop vendor.debug.camera.zoomRatio 25
  int32_t iDebugZoomRatio = 0;
  if (mLogLevel >= 3) {
    iDebugZoomRatio = NSCam::Utils::Properties::property_get_int32(
                              "vendor.debug.camera.zoomRatio", 0);
  }
  // auto featureMode = mpStaticInfo->featureMode;
  float fDebugZoomRatio = (iDebugZoomRatio * 1.0f) / 10;
  float mCalcZoomRatio = input.inputZoomRatio;  // in.mZoomRatio;
  if (iDebugZoomRatio) {
    appCropRegion.s.w = static_cast<float>(masterInfo->mActiveArrayRegion.s.w) /
                        static_cast<float>(fDebugZoomRatio);

    appCropRegion.s.h = static_cast<float>(masterInfo->mActiveArrayRegion.s.h) /
                        static_cast<float>(fDebugZoomRatio);
    appCropRegion.p.x =
        (static_cast<float>(masterInfo->mActiveArrayRegion.s.w) -
         static_cast<float>(appCropRegion.s.w)) * .5f;
    appCropRegion.p.y =
        (static_cast<float>(masterInfo->mActiveArrayRegion.s.h) -
         static_cast<float>(appCropRegion.s.h)) * .5f;
  } else if (input.inputZoomRatio != .0f) {
    /*if (featureMode == MTK_MULTI_CAM_FEATURE_MODE_VSDOF) {
      bool hasAdjust = adjustVSDoFRatio(in, mCalcZoomRatio);
      MY_LOGD_IF(mLogLevel >= 1 && hasAdjust,
          "Original Zoom ratio(%f), adjust to %f because VSDOF",
           in.mZoomRatio, mCalcZoomRatio);
    }*/
    // if zoom ratio not equal to 0, it needs to convert zoom ratio to cam::0
    // crop size. used to simulate app crop region.
    appCropRegion.s.w = static_cast<float>(masterInfo->mActiveArrayRegion.s.w) /
                        static_cast<float>(mCalcZoomRatio);
    appCropRegion.s.h = static_cast<float>(masterInfo->mActiveArrayRegion.s.h) /
                        static_cast<float>(mCalcZoomRatio);
    appCropRegion.p.x =
        (static_cast<float>(masterInfo->mActiveArrayRegion.s.w) -
         static_cast<float>(appCropRegion.s.w)) *
        0.5f;
    appCropRegion.p.y =
        (static_cast<float>(masterInfo->mActiveArrayRegion.s.h) -
         static_cast<float>(appCropRegion.s.h)) *
        0.5f;
  }
  /* else {
    appCropRegion = in.mrCropRegion;
  }*/
  float zoomRatioW = (static_cast<float>(masterInfo->mActiveArrayRegion.s.w) -
                      static_cast<float>(masterInfo->mActiveArrayRegion.p.x)) /
                      static_cast<float>(appCropRegion.s.w);

  float defaultFov_H = masterInfo->fSensorFov_H;
  float defaultFov_V = masterInfo->fSensorFov_V;
  out.isZoomOverride = input.isZoomOverride;
  out.outputZoomRatio = zoomRatioW;
  // out.fFocusDistance = in.mFocusDistance;
  MY_LOGD_IF(mLogLevel >= 1,
          "debug(%d), Zoom ratio(%f), appCropRegion(%d, %d), %dx%d",
          iDebugZoomRatio != 0 ? true : false,
          out.outputZoomRatio, appCropRegion.p.x, appCropRegion.p.y,
          appCropRegion.s.w, appCropRegion.s.h);
  /*if (iDebugZoomRatio) {
    for (auto& item : mvInfo) {
      auto sSensorControlResult = std::make_shared<SensorControlResult>();
      sSensorControlResult->mrAlternactiveCropRegion = appCropRegion;
      sSensorControlResult->mrAlternactiveCropRegion_Cap = appCropRegion;
      sSensorControlResult->mrAlternactiveCropRegion_3A = appCropRegion;
      out.vResult.insert({item.first, sSensorControlResult});
    }
    return true;
  }*/

  // for tricam, convert crop region to each sensor.
  for (auto& [sensorId, sensorInfo] : mvInfo) {
    // auto sSensorControlResult = std::make_shared<SensorControlResult>();
    MRect dstRect;
    // app view
    if (sensorInfo->fSensorFov_H == defaultFov_H) {
      // check wide sensor's active array region
      int targetWidth = appCropRegion.s.w;
      int targetHeight = appCropRegion.s.h;
      const auto &sensor_region = sensorInfo->mActiveArrayRegion;
      auto targetPointX =
          (sensor_region.s.w - sensor_region.p.x - targetWidth) / 2 +
          sensor_region.p.x;
      auto targetPointY =
          (sensor_region.s.h - sensor_region.p.y - targetHeight) / 2 +
          sensor_region.p.y;

      if (targetPointX < 0 || targetPointY < 0) {
        dstRect = sensorInfo->mActiveArrayRegion;
      } else {
        dstRect = MRect(MPoint(targetPointX, targetPointY),
                        MSize(targetWidth, targetHeight));
      }
      MY_LOGD_IF(mLogLevel >= 1,
        "cam(%d) activeCrop=(%d/%d/%dx%d)",
        sensorId, dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h);
    } else {
        // FOV ratio with radian
        auto degreeRatio_H =
            degreeRatio(sensorInfo->fSensorFov_H, defaultFov_H);
        auto degreeRatio_V =
            degreeRatio(sensorInfo->fSensorFov_V, defaultFov_V);

        // defaultH/targetH = 1.3395x
        // out.iZoomRatio / 1.3395x = target zoom ratio

        int targetWidth = static_cast<int>(sensorInfo->mActiveArrayRegion.s.w /
                                      ((out.outputZoomRatio * degreeRatio_H)));
        int targetHeight = static_cast<int>(sensorInfo->mActiveArrayRegion.s.h /
                                      ((out.outputZoomRatio * degreeRatio_V)));

        auto targetPointX =
            (sensorInfo->mActiveArrayRegion.s.w - targetWidth) / 2 +
            sensorInfo->mActiveArrayRegion.p.x;
        auto targetPointY =
            (sensorInfo->mActiveArrayRegion.s.h - targetHeight) / 2 +
            sensorInfo->mActiveArrayRegion.p.y;

        // centro crop, e.g. ori = 100, target = 50, start point =10 ===>target
        // start point= (100-50)/2 + 10 = 35
        if (targetPointX < 0 || targetPointY < 0) {
          dstRect = sensorInfo->mActiveArrayRegion;
        } else {
          dstRect = MRect(MPoint(targetPointX, targetPointY),
                          MSize(targetWidth, targetHeight));
        }

        MY_LOGD_IF(mLogLevel >= 1,
          "cam(%d) activeCrop=(%d/%d/%dx%d) degreeRatio_H=%f degreeRatio_V=%f",
          sensorId, dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h,
          degreeRatio_H, degreeRatio_V);
    }
    // sSensorControlResult->mrAlternactiveCropRegion = dstRect;
    // sSensorControlResult->mrAlternactiveCropRegion_Cap = dstRect;
    // sSensorControlResult->mrAlternactiveCropRegion_3A = dstRect;
    // out.vResult.insert({sensorId, sSensorControlResult});
    out.activeCropRegion.emplace(sensorId, dstRect);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace Feature
};  // namespace NSCam
