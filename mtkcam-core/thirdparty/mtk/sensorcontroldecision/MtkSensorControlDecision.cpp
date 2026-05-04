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

#define LOG_TAG "mtkcam-MtkSensorControlDecision"
//
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/common.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h>
#include <mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h>
#include <mtkcam-interfaces/feature/utils/FeatureCache.h>
#include <mtkcam-interfaces/hw/utility/types.h>
#include <mtkcam-interfaces/feature/sensormodehelper/types.h>
//
#include <mtkcam-core/thirdparty/mtk/sensorcontroldecision/MtkSensorControlDecision.h>
//
#include <mtkcam-custom/custom_zone/custom/utils/DeviceStateMgr.h>
//
#include <unordered_map>
#include <vector>
#include <string>
#include <memory>
#include <cmath>
#include <set>
#include <sstream>
#include <utility>
#include <tuple>
#include <algorithm>

using NSCam::NSPipelinePlugin::MTK_FEATURE_MTKSAT;
using NSCam::utility::SensorModeType;
using NSCam::Feature::EISCache;
using mcam::IImageBuffer;
using mcam::IImageBufferAllocator;
using NSCam::SMH::kDCG12bit;
using NSCam::SMH::kDCG14bit;
using NSCam::SMH::kLBMF2EXP;
using NSCam::SMH::kDcgAp2EXP;

using mcam::DeviceState;
using mcam::custom::devicestatemgr::DeviceStateMgr;

CAM_ULOG_DECLARE_MODULE_ID(MOD_SENSOR_CONTROL);
/******************************************************************************
 *
 ******************************************************************************/
#define __DEBUG  // enable function scope debug
#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    CAM_ULOGMD("(%d)[%s] + ", ::gettid(), f);                                \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { CAM_ULOGMD("(%d)[%s] -", ::gettid(), p); });  \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif

/******************************************************************************
 *
 ******************************************************************************/
static std::string setToStr(std::set<uint32_t> const& s) {
  std::ostringstream oss;
  std::string delim = " ";
  for (auto const& id : s) {
    oss << id << delim;
  }
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
#define PROPERTY_VALUE_MAX 92  // follow the number in cutils/properties.h
//
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGDC(fmt, arg...) CAM_ULOGM_DECKEY("[%s] " fmt, __FUNCTION__, ##arg)

//
#define MY_LOGV_IF(c, ...) do { if (c) { MY_LOGV(__VA_ARGS__); } } while (0)
#define MY_LOGD_IF(c, ...) do { if (c) { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGI_IF(c, ...) do { if (c) { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(c, ...) do { if (c) { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(c, ...) do { if (c) { MY_LOGE(__VA_ARGS__); } } while (0)
#define MY_LOGF_IF(c, ...) do { if (c) { MY_LOGF(__VA_ARGS__); } } while (0)
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
namespace decision {

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::convertAppCropRegionForEachSensor(
        SensorControlDecisionParams const& in,
        SensorControlDecisionOut& out) -> bool {
  auto iter = in.vInfo.find(in.vSensorIdList[0]);
  if (iter == in.vInfo.end()) {
    MY_LOGE("cannot find in vInfo. sensorId(%d)", in.vSensorIdList[0]);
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
  auto featureMode = mpStaticInfo->featureMode;
  float fDebugZoomRatio = (iDebugZoomRatio * 1.0f) / 10;
  float mCalcZoomRatio = in.mZoomRatio;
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
  } else if (in.mZoomRatio != .0f) {
    if (featureMode == MTK_MULTI_CAM_FEATURE_MODE_VSDOF) {
      bool hasAdjust = adjustVSDoFRatio(in, mCalcZoomRatio);
      MY_LOGD_IF(mLogLevel >= 1 && hasAdjust,
          "Original Zoom ratio(%f), adjust to %f because VSDOF",
           in.mZoomRatio, mCalcZoomRatio);
    }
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
  } else {
    appCropRegion = in.mrCropRegion;
  }
  float zoomRatioW = (static_cast<float>(masterInfo->mActiveArrayRegion.s.w) -
                      static_cast<float>(masterInfo->mActiveArrayRegion.p.x)) /
                      static_cast<float>(appCropRegion.s.w);
  // float zoomRatioH = (float)masterInfo->mActiveArrayRegion.s.h /
  // (float)appCropRegion.s.h;
  float defaultFov_H = masterInfo->fSensorFov_H;
  float defaultFov_V = masterInfo->fSensorFov_V;
  out.fZoomRatio = zoomRatioW;
  out.fFocusDistance = in.mFocusDistance;
  MY_LOGD_IF(mLogLevel >= 1,
          "debug(%d), Zoom ratio(%f), appCropRegion(%d, %d), %dx%d",
          iDebugZoomRatio != 0 ? true : false,
          out.fZoomRatio, appCropRegion.p.x, appCropRegion.p.y,
          appCropRegion.s.w, appCropRegion.s.h);
  if (iDebugZoomRatio) {
    for (auto& item : in.vInfo) {
      auto sSensorControlResult = std::make_shared<SensorControlResult>();
      sSensorControlResult->mrAlternactiveCropRegion = appCropRegion;
      sSensorControlResult->mrAlternactiveCropRegion_Cap = appCropRegion;
      sSensorControlResult->mrAlternactiveCropRegion_3A = appCropRegion;
      out.vResult.insert({item.first, sSensorControlResult});
    }
    return true;
  }

  // for tricam, convert crop region to each sensor.
  for (auto& [sensorId, sensorInfo] : in.vInfo) {
    auto sSensorControlResult = std::make_shared<SensorControlResult>();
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
                                            ((out.fZoomRatio * degreeRatio_H)));
        int targetHeight = static_cast<int>(sensorInfo->mActiveArrayRegion.s.h /
                                            ((out.fZoomRatio * degreeRatio_V)));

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
    sSensorControlResult->mrAlternactiveCropRegion = dstRect;
    sSensorControlResult->mrAlternactiveCropRegion_Cap = dstRect;
    sSensorControlResult->mrAlternactiveCropRegion_3A = dstRect;
    out.vResult.insert({sensorId, sSensorControlResult});
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::setPhysicalCropRegionForEachSensor(
        SensorControlDecisionParams const& in,
        SensorControlDecisionOut& out) -> bool {
  // physical control brings physical crop
  // which is converted by physical zoom ratio already (see ZoomRatioConverter)
  for (auto& [sensorId, sensorInfo] : in.vInfo) {
    auto iter = in.vPhysicalSetting.find(sensorId);
    if (iter != in.vPhysicalSetting.end()) {
      auto& physicalMetadata = iter->second;
      auto it_result = out.vResult.find(sensorId);
      if (it_result != out.vResult.end() && it_result->second != nullptr) {
        MY_LOGD("cam%d: check physical control..", sensorId);
        auto sensorResult = it_result->second;
        MRect cropRegion;
        int32_t VSDoFopticalSet = 0;
        getVSDoFOpticalSet(in.pAppControl, VSDoFopticalSet);
        if (getScalerCropRegion(physicalMetadata, cropRegion)
            && VSDoFopticalSet == 0) {
          sensorResult->mrAlternactiveCropRegion = cropRegion;
          sensorResult->mrAlternactiveCropRegion_Cap = cropRegion;
          sensorResult->mrAlternactiveCropRegion_3A = cropRegion;
          MY_LOGD("cam%d: use physical crop(%d,%d, %dx%d)",
                  sensorId, cropRegion.p.x, cropRegion.p.y,
                  cropRegion.s.w, cropRegion.s.h);
        }
      } else {
        MY_LOGW("cam%d: vResult might be null", sensorId);
        return false;
      }

      // currently unused.
      float phyZoomRatio;
      auto entry = physicalMetadata->entryFor(MTK_CONTROL_HAL_ZOOM_RATIO);
      if (!entry.isEmpty()) {
        phyZoomRatio = entry.itemAt(0, Type2Type<MFLOAT>());
      }
    } else {
      MY_LOGD("cam%d: no physical control, remain logical setting", sensorId);
    }
  }

  // use logical zoom ratio for current request
  getHalZoomRatio(in.pAppControl, out.fZoomRatio);
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::convert3ARegionsForEachSensor(
        SensorControlDecisionParams const& in,
        SensorControlDecisionOut& out) -> bool {
  auto iter = in.vInfo.find(in.vSensorIdList[0]);
  if (iter == in.vInfo.end()) {
    MY_LOGE("cannot find in vInfo. sensorId(%d)", in.vSensorIdList[0]);
    return false;
  }
  auto masterInfo = iter->second;
  MRect appCropRegion;
  if (in.mZoomRatio != .0f) {
    // if zoom ratio not equal to 0, it needs to convert zoom ratio to cam::0
    // crop size. used to simulate app crop region.
    appCropRegion.s.w = static_cast<float>(masterInfo->mActiveArrayRegion.s.w) /
                        static_cast<float>(in.mZoomRatio);
    appCropRegion.s.h = static_cast<float>(masterInfo->mActiveArrayRegion.s.h) /
                        static_cast<float>(in.mZoomRatio);
    appCropRegion.p.x =
        (static_cast<float>(masterInfo->mActiveArrayRegion.s.w) -
         static_cast<float>(appCropRegion.s.w)) *
        .5f;
    appCropRegion.p.y =
        (static_cast<float>(masterInfo->mActiveArrayRegion.s.h) -
         static_cast<float>(appCropRegion.s.h)) *
        .5f;
  } else {
    appCropRegion = in.mrCropRegion;
  }
  float zoomRatioW = static_cast<float>(masterInfo->mActiveArrayRegion.s.w) /
                     static_cast<float>(appCropRegion.s.w);
  float defaultFov_H = masterInfo->fSensorFov_H;
  float defaultFov_V = masterInfo->fSensorFov_V;

  // for tricam, convert crop region to each sensor.
  for (auto const& [id, sensorInfo] : in.vInfo) {
    int32_t sensorId = id;
    auto iter_v = out.vResult.find(id);
    if (iter_v == out.vResult.end() || iter_v->second == nullptr) {
      MY_LOGE("cam%d: null SensorControlResult", id);
      return false;
    }

    auto& vPhyActiveRoiAf = iter_v->second->mrAlternactiveAfRegion;
    auto& vPhyActiveRoiAe = iter_v->second->mrAlternactiveAeRegion;
    auto& vPhyActiveRoiAwb = iter_v->second->mrAlternactiveAwbRegion;
    // default use logical 3A ROI
    vPhyActiveRoiAf = in.mrAfRegion;
    vPhyActiveRoiAe = in.mrAeRegion;
    vPhyActiveRoiAwb = in.mrAwbRegion;

    // app view for main sensor "wide"
    if (sensorInfo->fSensorFov_H != defaultFov_H) {
      // FOV ratio with radian
      auto degreeRatio_H = degreeRatio(sensorInfo->fSensorFov_H, defaultFov_H);
      auto degreeRatio_V = degreeRatio(sensorInfo->fSensorFov_V, defaultFov_V);
      if (out.fZoomRatio < 1.0) {
        degreeRatio_H = degreeRatio(defaultFov_H, sensorInfo->fSensorFov_H);
        degreeRatio_V = degreeRatio(defaultFov_V, sensorInfo->fSensorFov_V);
      }
      // for AE/AWB/AF region convert
      MRect mainActiveRect = masterInfo->mActiveArrayRegion;
      MRect sensorActiveRect = sensorInfo->mActiveArrayRegion;

      auto transformRegions = [&](std::vector<MINT32> region,
                                  std::vector<MINT32>& resultRegion,
                                  std::string name) {
        // logical control_3a_regions may set (0,0,0,0,0) as default,
        // in this case, skip 3A ROI AA transform
        if (is3ARoiAllZeros(region)) {
          resultRegion = region;
        } else {
          for (MINT32 i = 0; i < region.size() / 5; i++) {
            MINT32 px_min, px_max, py_min, py_max;
            int32_t left, top, right, bottom;
            int32_t width = region[i * 5 + 2] - region[i * 5 + 0];
            int32_t height = region[i * 5 + 3] - region[i * 5 + 1];

            // (px-wide_width/ratio) : wide_width/ratio = px' : tele_width
            left = static_cast<MINT32>(
                ((region[i * 5 + 0] - mainActiveRect.s.w * degreeRatio_H) *
                sensorActiveRect.s.w) /
                (mainActiveRect.s.w * degreeRatio_H));

            top = static_cast<MINT32>(
                ((region[i * 5 + 1] - mainActiveRect.s.h * degreeRatio_V) *
                sensorActiveRect.s.h) /
                (mainActiveRect.s.h * degreeRatio_V));

            right = left + width;
            bottom = right + height;
            MY_LOGD(
              "PhyActive3ARoi#%d [%s](id%d)=(%d,%d,%d,%d)",
              i, name.c_str(), sensorId, left, top, right, bottom);

            resultRegion[i * 5 + 0] = left;
            resultRegion[i * 5 + 1] = top;
            resultRegion[i * 5 + 2] = right;
            resultRegion[i * 5 + 3] = bottom;
            resultRegion[i * 5 + 4] = region[i * 5 + 4];
          }
        }
      };
      transformRegions(in.mrAfRegion, vPhyActiveRoiAf, "AF_REGION");
      transformRegions(in.mrAeRegion, vPhyActiveRoiAe, "AE_REGION");
      transformRegions(in.mrAwbRegion, vPhyActiveRoiAwb, "AWB_REGION");
    }
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::setPhysical3ARegionForEachSensor(
        SensorControlDecisionParams const& in,
        SensorControlDecisionOut& out) -> bool {
  for (auto& [sensorId, sensorInfo] : in.vInfo) {
    auto iter = in.vPhysicalSetting.find(sensorId);
    if (iter != in.vPhysicalSetting.end()) {
      // use physical control
      auto pPhyControl = iter->second;

      auto it_result = out.vResult.find(sensorId);
      if (it_result != out.vResult.end() && it_result->second != nullptr) {
        MY_LOGD("cam%d: check physical control..", sensorId);
        auto sensorResult = it_result->second;
        std::vector<MINT32> dst_aeRects, dst_afRects, dst_awbRects;
        if (getAeRegion(pPhyControl, dst_aeRects)) {
          sensorResult->mrAlternactiveAeRegion = dst_aeRects;
          MY_LOGD("cam%d: use physical AE region", sensorId);
        }
        if (getAfRegion(pPhyControl, dst_afRects)) {
          sensorResult->mrAlternactiveAfRegion = dst_afRects;
          MY_LOGD("cam%d: use physical AF region", sensorId);
        }
        if (getAwbRegion(pPhyControl, dst_awbRects)) {
          sensorResult->mrAlternactiveAwbRegion = dst_awbRects;
          MY_LOGD("cam%d: use physical AWB region", sensorId);
        }
      } else {
        MY_LOGW("cam%d: vResult might be null", sensorId);
        return false;
      }
    } else {
      MY_LOGD("cam%d: no physical control, remain logical setting", sensorId);
    }
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::decideSensorCropRegion(
        SensorControlDecisionIn const& in,
        SensorControlDecisionOut& out) -> bool {
  // For physical crop control, not all sensor with physical control will bring
  // target metadata tag. In this case, we use physical crop if it exists,
  // or we set converted logical control as default value.
  auto ret = convertAppCropRegionForEachSensor(mDecisionParam, out);
  if (!in.vPhysicalSetting.empty()) {
    setPhysicalCropRegionForEachSensor(mDecisionParam, out);
  }
  return ret;
}


/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::decideSensor3ARegion(
        SensorControlDecisionIn const& in,
        SensorControlDecisionOut& out) -> bool {
  // For physical crop control, not all sensor with physical control will bring
  // target metadata tag. In this case, we use physical 3a region if it exists,
  // or we set converted logical control as default value.
  auto ret = convert3ARegionsForEachSensor(mDecisionParam, out);
  if (!in.vPhysicalSetting.empty()) {
    setPhysical3ARegionForEachSensor(mDecisionParam, out);
  }
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::getAvailableSensorList()
  -> std::vector<int32_t> {
  auto sensorlist = getSensorIdList();
  {
    for (auto iter = sensorlist.begin(); iter != sensorlist.end();) {
      if ((isRecordingMode() && !isSupportRecordSize(*iter)) ||
          mForceDisableSensorSet.count(*iter) > 0) {
        MY_LOGD_IF(mLogLevel >= 2, "cam%d: recording not support", *iter);
        iter = sensorlist.erase(iter);
      } else {
        ++iter;
      }
    }
  }
  return std::move(sensorlist);
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::decideNeedPowerOnSensors(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out,
      bool forceAll) -> bool {
  auto availableSensorIds = getAvailableSensorList();
  auto isAvailableSensor = [&](uint32_t sensorId) -> bool {
    auto iter = std::find(availableSensorIds.begin(),
                          availableSensorIds.end(), sensorId);
    if (iter == availableSensorIds.end()) {
      MY_LOGD_IF(mLogLevel, "cam%d: not available", sensorId);
      return false;
    } else {
      return true;
    }
  };

  // notice that some vPoweredOnSensorIds
  if (forceAll) {
    MY_LOGD_IF(mLogLevel >= 2, "force all sensors to power on.");
    for (auto const& sensorId : availableSensorIds) {
      if (!isSensorAlreadyPowerOn(in.vPoweredOnSensorIds, sensorId)) {
        out.vNeedPowerOnSensorIds.push_back(sensorId);
        MY_LOGDC("force sensor(%d) to power-on", sensorId);
      }
    }

  } else {
    // at least streaming, but not powered-on sensor must power-on
    for (auto const& [sensorId, pResult] : out.vResult) {
      if (pResult->iSensorControl == SensorStatus::E_STREAMING &&
          isAvailableSensor(sensorId) &&
          !isSensorAlreadyPowerOn(in.vPoweredOnSensorIds, sensorId)) {
        out.vNeedPowerOnSensorIds.push_back(sensorId);
        MY_LOGDC("streaming sensor(%d) should power-on first", sensorId);
      }
    }
  }

  // dump
  if (mLogLevel >= 2) {
    for (auto const& id : out.vNeedPowerOnSensorIds) {
      MY_LOGD("debug: NeedPowerOnSensorIds: cam%d", id);
    }
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
void MtkSensorControlDecision::inSensorZoomControlToMtkSat(
    SAT_SENSOR_STATUS &reqInfo) {

  IMetadata const*pAppControl = mDecisionParam.pAppControl;

  MUINT8 isZsl = MTK_CONTROL_CAPTURE_ZSL_MODE_OFF;
  MUINT8 captureIntent = mDecisionParam.captureIntent;
  MINT32 recordState   = mDecisionParam.recordState;
  IMetadata::getEntry<MUINT8>(pAppControl, MTK_CONTROL_CAPTURE_ZSL_MODE, isZsl);


  reqInfo.iInSensorZoomStatusPermission = SAT_IN_SENSOR_ZOOM_OFF;
  switch (captureIntent) {
  case MTK_CONTROL_CAPTURE_INTENT_PREVIEW:
    reqInfo.iInSensorZoomStatusPermission = SAT_IN_SENSOR_ZOOM_PREVIEW;
    break;
  case MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE:
  case MTK_CONTROL_CAPTURE_INTENT_ZERO_SHUTTER_LAG:
    reqInfo.iInSensorZoomStatusPermission = SAT_IN_SENSOR_ZOOM_CAPTURE;
    if (isZsl == MTK_CONTROL_CAPTURE_ZSL_MODE_ON)
      reqInfo.iInSensorZoomStatusPermission = SAT_IN_SENSOR_ZOOM_PREVIEW;
    break;
  case MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD:
  case MTK_CONTROL_CAPTURE_INTENT_VIDEO_SNAPSHOT:
    if (recordState == MTK_STREAMING_FEATURE_RECORD_STATE_PREVIEW)
      reqInfo.iInSensorZoomStatusPermission = SAT_IN_SENSOR_ZOOM_VIDEO_PREVIEW;
    else
      reqInfo.iInSensorZoomStatusPermission = SAT_IN_SENSOR_ZOOM_VIDEO;
    break;
  case MTK_CONTROL_CAPTURE_INTENT_MANUAL:
    reqInfo.iInSensorZoomStatusPermission = SAT_IN_SENSOR_ZOOM_CAPTURE;
    break;
  }


  MY_LOGD("MTKSAT:  ZslOn(%d) captureIntent(%d) recordState(%d)", isZsl,
          captureIntent, recordState);
  MY_LOGD("MTKSAT: iInSensorZoomStatusPermission:%d",
          reqInfo.iInSensorZoomStatusPermission);

  reqInfo.iInSensorZoomChoice =
      SAT_IN_SENSOR_ZOOM_AUTO_CHOICE;

  int32_t forceSatChoice = -1;
  if (mLogLevel >= 3) {
    forceSatChoice = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.mtksat.insensorzoom.sensormodesuggest", -1);
  }

  if (forceSatChoice != -1) {
    reqInfo.iInSensorZoomChoice =
        static_cast<SAT_IN_SENSOR_ZOOM_FORCED_CHOICE_ENUM>(forceSatChoice);
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::doMtkSat(
        SensorControlDecisionIn const& in,
        SensorControlDecisionOut& out) -> bool {
  MY_LOGD("MTKSAT: request++!!");
  auto isUseMtkSatOut = true;
  auto setMRectToSatRect = [] (auto& target, auto& src) {
    MY_LOGD("MTKSAT: setMRectToSatRect (%d, %d, %d, %d)!!",
                         src.p.x, src.p.y, src.s.w, src.s.h);
    target = {src.p.x, src.p.y, src.s.w, src.s.h};
  };
  auto setRegion = [] (auto& aResult, auto& vRegion) {
    if (vRegion.size() >= 5) {
      for (auto j = 0; j < vRegion.size()/5; j++) {
        auto base = j*5;
        for (auto i = 0; i < 5; i++) {
          aResult[i] = vRegion[base + i];
        }
      }
      MY_LOGD("MTKSAT: setRegion (%d, %d, %d, %d, %d)!!",
                           aResult[0], aResult[1], aResult[2],
                           aResult[3], aResult[4]);
    }
  };

  auto const& sensorStatusMap = in.vSensorStatusMap;
  auto isReadyMaster = [&](uint32_t masterId) {
    auto instantStatus = sensorStatusMap.at(masterId);
    if (instantStatus == InstantSensorStatus::kStreaming ||
        mpStaticInfo->b3rdPhysicalMulticam) {
      // 3rd party use 1 frame switch without waiting active map callback
      return true;
    } else {
      // sensor with transition/standby states can't be master
      return false;
    }
  };

  auto vSensorId = getAvailableSensorList();
  auto sensor_size = vSensorId.size();

  // get ISO from generic container
  MINT32 curMasterISO = mDecisionParam.mISO;
  MINT32 curFocusStatus = 2;
  MFLOAT curFocusDistance = 1.0f;
  MFLOAT curLaserDistance = 1.0f;
  MFLOAT curLuxValue = 1.0f;
  std::shared_ptr<NSCam::v3::MtkFovAlignStreamingData> preTpiData = nullptr;
  if (mpMtkSatReader.get()) {
    MY_LOGD_IF(mLogLevel >= 3, "MTK SAT reader +");
    if (mpMtkSatReader->cloneBack(preTpiData)) {
      MY_LOGD_IF(mLogLevel >= 3,
                "master(%" PRIu32 ") slave(%" PRIu32 ")",
                 preTpiData->masterId, preTpiData->slaveId);
      MY_LOGD_IF(mLogLevel >= 3, "ISO(%d), AfStatus(%d), AfDistance(%f)",
                 preTpiData->mISO, preTpiData->mFocusStatus,
                 preTpiData->mFocusDistance);
      curMasterISO = preTpiData->mISO;
      curFocusStatus = preTpiData->mFocusStatus;
      curFocusDistance = preTpiData->mFocusDistance;
      curLaserDistance = preTpiData->mLaserDistance;
      curLuxValue = preTpiData->mLuxValue;
    }
    MY_LOGD_IF(mLogLevel >= 3, "MTK SAT reader -");
  }
  // set up
  // 1. SAT_SET_PROC_INFO_STRUCT_SENSOR_CONTROL (mtkScInfo)
  // 2. SAT_SENSOR_CONTROL_DECISION_PARAMS
  // 3. SAT_PREVIOUS_FRAME_PRE_TPI_RESULT (NO_USE)
  SAT_SET_PROC_INFO_STRUCT_SENSOR_CONTROL mtkScInfo;
  SAT_SENSOR_CONTROL_DECISION_PARAMS mtkScParam;
  memset(&mtkScInfo, 0, sizeof(SAT_SET_PROC_INFO_STRUCT_SENSOR_CONTROL));
  memset(&mtkScParam, 0, sizeof(SAT_SENSOR_CONTROL_DECISION_PARAMS));

  mtkScInfo.pSensorControlInput = &mtkScParam;
  mtkScInfo.frame_number = in.requestNo;
  mtkScInfo.request_number = in.requestNo;

  if (preTpiData) {
    memcpy(&mtkScInfo.paramsFromPreTpi,
           &preTpiData->mParamsToSC,
           sizeof(SAT_PARAMS_FROM_PRE_TPI_TO_SENSOR_CONTROL));
    // get crop info from SAT lib
    memcpy(&mtkScInfo.coordinateRemappingParams,
           &preTpiData->mCoordRemapParams,
           sizeof(SAT_COORDINATE_REMAPPING__PARAMS));
  }
  if (mpStaticInfo->bIsEisOn && EISCache::getInstance()) {
    // get warp info from EIS instance
    auto& wParams = mtkScInfo.coordinateRemappingParams.warpingParams;
    auto eisCrop = EISCache::getInstance()->getEISCrop();
    wParams.grid_numColumns = eisCrop.wmapStrideSize.w;
    wParams.grid_numRows = eisCrop.wmapStrideSize.h;
    wParams.is_GridForBackwardWarping = MTK_WPE_ISP7S_IS_GRID_FOR_BACKWARD;
    wParams.grid_ValueMultiplier = MTK_WPE_ISP7S_GRID_VALUE_MULTIPLIER;
    wParams.grid_ToAlignCorners = MTK_WPE_ISP7S_GRID_TO_ALIGN_CORNERS;
    wParams.grid_isNormalized = MTK_WPE_ISP7S_GRID_IS_NORMALIZED;

    if (eisWarpMap.get() &&
        eisWarpMap->getBufVA(0) && eisWarpMap->getBufVA(1)) {
      EISCache::getInstance()->getPrevWMap(eisWarpMap.get());
      memcpy(&wParams.grid_X_RowMajor,
             reinterpret_cast<void*>(eisWarpMap->getBufVA(0)),
             sizeof(wParams.grid_X_RowMajor));
      memcpy(&wParams.grid_Y_RowMajor,
             reinterpret_cast<void*>(eisWarpMap->getBufVA(1)),
             sizeof(wParams.grid_Y_RowMajor));
    }
  }

  // setup
  // 1. SAT_SENSOR_CONTROL_DECISION_PARAMS
  mtkScParam.aInfo = paMtkReqInfo;  // P_SAT_SENSOR_CONTROL_INFO
  setMRectToSatRect(mtkScParam.roiCropRegion, mDecisionParam.mrCropRegion);
  setRegion(mtkScParam.aAfRegion, mDecisionParam.mrAfRegion);
  setRegion(mtkScParam.aAeRegion, mDecisionParam.mrAeRegion);
  setRegion(mtkScParam.aAwbRegion, mDecisionParam.mrAwbRegion);
  mtkScParam.fFocalDistance = curFocusDistance;
  mtkScParam.nFocalStatus = curFocusStatus;
  mtkScParam.fLaserDistance = curLaserDistance;
  mtkScParam.nLightValue = curLuxValue;
  mtkScParam.fZoomRatio = mDecisionParam.mZoomRatio;
  mtkScParam.nISO = curMasterISO;
  mtkScParam.aSensorStatus = paMtkSensorStatus;  // P_SAT_SENSOR_STATUS

  // MTKSAT fallback control
  {
    auto pAppMeta = in.globalSetting;
    MINT32 satFallbackEnable = 4;
    MINT32 forceFallback = NSCam::Utils::Properties::property_get_int32(
                                "vendor.debug.camera.mtksat.fallback", -1);

    // MTKSAT fallback control priority: adb cmd > app meta > default
    if (forceFallback != -1) {
      MY_LOGD("find adb cmd to force MTK_MULTI_CAM_MTK_SAT_FALLBACK(%d)",
              forceFallback);
      satFallbackEnable = forceFallback;
      mtkScParam.isDisableAeFallback = 0;
      mtkScParam.isDisableAfFallback = 0;
    } else if (!IMetadata::getEntry<MINT32>(pAppMeta,
        MTK_MULTI_CAM_MTK_SAT_FALLBACK, satFallbackEnable)) {
      MY_LOGD("can't find MTK_MULTI_CAM_MTK_SAT_FALLBACK, "
              "use default value(%d)", satFallbackEnable);
      mtkScParam.isDisableAeFallback = (satFallbackEnable)? 0 : 1;
      mtkScParam.isDisableAfFallback = (satFallbackEnable)? 0 : 1;
    } else {
      MY_LOGD("find MTK_MULTI_CAM_MTK_SAT_FALLBACK(%d)", satFallbackEnable);
      mtkScParam.isDisableAeFallback = 0;
      mtkScParam.isDisableAfFallback = 0;
    }
    if (satFallbackEnable == 0) {
      mtkScParam.iAeFallback = SAT_FALLBACK_KEEP;
      mtkScParam.iAfFallback = SAT_FALLBACK_KEEP;
    } else if (satFallbackEnable == 1) {
      mtkScParam.iAeFallback = SAT_FALLBACK_ENABLE;
      mtkScParam.iAfFallback = SAT_FALLBACK_ENABLE;
    } else if (satFallbackEnable == 2) {
      mtkScParam.iAeFallback = SAT_FALLBACK_ENABLE;
      mtkScParam.iAfFallback = SAT_FALLBACK_DISABLE;
    } else if (satFallbackEnable == 3) {
      mtkScParam.iAeFallback = SAT_FALLBACK_DISABLE;
      mtkScParam.iAfFallback = SAT_FALLBACK_ENABLE;
    } else if (satFallbackEnable == 4) {
      mtkScParam.iAeFallback = SAT_FALLBACK_DISABLE;
      mtkScParam.iAfFallback = SAT_FALLBACK_DISABLE;
    } else {
      mtkScParam.iAeFallback = SAT_FALLBACK_DISABLE;
      mtkScParam.iAfFallback = SAT_FALLBACK_DISABLE;
      MY_LOGW("unexpected value MTK_MULTI_CAM_MTK_SAT_FALLBACK(%d), "
              "force to disable fallback", satFallbackEnable);
    }
  }

  {
    auto idx = 0;
    for (auto sensorId : vSensorId) {
      auto sensorInfo = mDecisionParam.vInfo.at(sensorId);
      auto& reqInfo = paMtkReqInfo[idx];
      auto& aaaStatus = paMtkSensorStatus[idx];
      reqInfo.sensorId = sensorId;
      reqInfo.fCameraNativeFov_H_InDegrees = sensorInfo->fSensorFov_H;
      reqInfo.fCameraNativeFov_V_InDegrees = sensorInfo->fSensorFov_V;
      reqInfo.fFocusLength = sensorInfo->mFocalLength;
      // reqInfo.szP1MainYUVSize  /* NO_USED */
      // reqInfo.szPixelArraySize /* NO_USED */
      // reqInfo.szfPhysicalSize  /* NO_USED */
      setMRectToSatRect(reqInfo.roiActiveArrayRegion,
                        sensorInfo->mActiveArrayRegion);
      auto curIsAEvalid = true;
      if (preTpiData && preTpiData->mIsValidAE.count(sensorId) > 0) {
        curIsAEvalid = preTpiData->mIsValidAE[sensorId];
      }
      aaaStatus.sensorId = sensorId;
      aaaStatus.isMasterReady = isReadyMaster(sensorId);
      aaaStatus.iSensorStatus = (curIsAEvalid)? SAT_SENSOR_AE_VALID
                                              : SAT_SENSOR_NONE;
      aaaStatus.iInSensorZoomStatusPermission = SAT_IN_SENSOR_ZOOM_OFF;
      aaaStatus.iInstantSensorStatus = (SAT_INSTANT_SENSOR_STATUS)
                                       in.vSensorStatusMap.at(sensorId);
      aaaStatus.iStreamingChoice = (mDecisionParam.mStreamingHint > 0)?
                                    SAT_STREAMING_FORCE_TURN_ON:
                                    SAT_STREAMING_AUTO_CHOICE;
      inSensorZoomControlToMtkSat(aaaStatus);
      idx++;
    }
  }

  MY_LOGD_IF(mLogLevel, "MTKSAT: SatFeatureCtrl(SAT_FEATURE_SET_PROC_INFO)++");
  mtkSatPtr->SatFeatureCtrl(SAT_FEATURE_SET_PROC_INFO, &mtkScInfo, NULL);
  MY_LOGD_IF(mLogLevel, "MTKSAT: SatFeatureCtrl(SAT_FEATURE_SET_PROC_INFO)--");

  // get sensor control result
  SAT_RESULT_INFO_STRUCT_SENSOR_CONTROL mtkScResult;
  SAT_SENSOR_CONTROL_DECISION_OUT mtkScOut;
  // SAT_SENSOR_CONTROL_RESULT mtkSensorStatus[sensor_size];

  mtkScResult.pSensorControlOutput = &mtkScOut;
  mtkScOut.nResult_size = sensor_size;
  mtkScOut.aResult = paMtkSensorCtrlRst;
  memset(paMtkSensorCtrlRst, 0,
         sizeof(SAT_SENSOR_CONTROL_RESULT)*sensor_size);

  MY_LOGD_IF(mLogLevel, "MTKSAT: SatMain++!!");
  mtkSatPtr->SatMain(&mtkScResult);
  MY_LOGD_IF(mLogLevel, "MTKSAT: SatMain--!!");

  auto setSatRectToMRect = [] (auto& target, auto& src) {
    target = MRect(MPoint(src.x, src.y), MSize(src.w, src.h));
  };

  auto setArrayToVector = [] (auto& target, auto& src) {
    auto size = sizeof(src)/sizeof(src[0]);
    for (auto i = 0; i < size; i++) {
      target.push_back(src[i]);
    }
  };

  auto dumpSCDout = [] (auto& output) {
      std::string dumpstr = "";
      dumpstr += " fZoomRatio: " + std::to_string(output.fZoomRatio);
      dumpstr += " awbMasterId: " + std::to_string(output.awbMasterId);
      dumpstr += " aeMasterId: " + std::to_string(output.aeMasterId);
      for (auto const& [sensorId, pResult] : output.vResult) {
        dumpstr += "\n sensor: " + std::to_string(sensorId);
        dumpstr += ", CropRegion("
          + std::to_string(pResult->mrAlternactiveCropRegion.p.x)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion.p.y)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion.s.w)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion.s.h)
          + ")";
        dumpstr += ", Cap("
          + std::to_string(pResult->mrAlternactiveCropRegion_Cap.p.x)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion_Cap.p.y)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion_Cap.s.w)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion_Cap.s.h)
          + ")";
        dumpstr += ", 3A("
          + std::to_string(pResult->mrAlternactiveCropRegion_3A.p.x)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion_3A.p.y)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion_3A.s.w)
          + "," + std::to_string(pResult->mrAlternactiveCropRegion_3A.s.h)
          + ")";
        dumpstr += ", AfRegion(";
        for (auto i = 0; i < pResult->mrAlternactiveAfRegion.size(); i++)
          dumpstr += " " + std::to_string(pResult->mrAlternactiveAfRegion[i]);
        dumpstr += ") , AeRegion(";
        for (auto i = 0; i < pResult->mrAlternactiveAeRegion.size(); i++)
          dumpstr += " " + std::to_string(pResult->mrAlternactiveAeRegion[i]);
        dumpstr += ") , AwbRegion(";
        for (auto i = 0; i < pResult->mrAlternactiveAwbRegion.size(); i++) {
          dumpstr += " "
                  + std::to_string(pResult->mrAlternactiveAwbRegion[i]);
        }
        dumpstr += ")";
      }
      MY_LOGD("MTKSAT: %s!!", dumpstr.c_str());
  };
  if (isUseMtkSatOut) {
    MY_LOGD_IF(mLogLevel, "MTKSAT: SensorControlDecision DUMP: Before!!");
    if (mLogLevel > 0) {
      dumpSCDout(out);
    }
    out.vResult.clear();
    out.fZoomRatio = mtkScOut.fZoomRatio;
    out.isZoomControlUpdate = mtkScOut.isZoomControlUpdate;
    out.awbMasterId = mtkScOut.awbMasterId;
    // TODO(MTK): mtk sat algo need output aeMasterId
    out.aeMasterId = mtkScOut.awbMasterId;
    for (auto i = 0; i < mtkScOut.nResult_size; i++) {
      auto sSensorControlResult = std::make_shared<SensorControlResult>();
      auto& result = mtkScOut.aResult[i];
      sSensorControlResult->iSensorControl =
                           (SensorStatus) result.iSensorControl;
      setSatRectToMRect(sSensorControlResult->mrAlternactiveCropRegion,
                                      result.roiAlternactiveCropRegion);
      setSatRectToMRect(sSensorControlResult->mrAlternactiveCropRegion_Cap,
                                      result.roiAlternactiveCropRegion_Cap);
      setSatRectToMRect(sSensorControlResult->mrAlternactiveCropRegion_3A,
                                      result.roiAlternactiveCropRegion_3A);
      setArrayToVector(sSensorControlResult->mrAlternactiveAfRegion,
                                       result.aAlternactiveAfRegion);
      setArrayToVector(sSensorControlResult->mrAlternactiveAeRegion,
                                       result.aAlternactiveAeRegion);
      setArrayToVector(sSensorControlResult->mrAlternactiveAwbRegion,
                                       result.aAlternactiveAwbRegion);
      sSensorControlResult->isMaster = result.isMaster;
      MY_LOGD("MTKSAT: sensor %d, master %d, state %d!", result.sensorId,
                                          sSensorControlResult->isMaster,
                                    sSensorControlResult->iSensorControl);
      out.vResult.insert({result.sensorId, sSensorControlResult});
      inSensorZoomResultFromMtkSat(result, out);
    }
    if (mpMtkSatZoomWriter) {
      auto data = std::make_shared<NSCam::v3::Sat_Zoom_Data>(
        NSCam::v3::Sat_Zoom_Data {
        .mRequestNo = in.requestNo,
        .mZoomRatio = mtkScOut.fZoomRatio
      });
      MY_LOGD_IF(mLogLevel, "MTKSAT: push writer data req %d, zoom %.2f!!",
               data->mRequestNo, data->mZoomRatio);
      mpMtkSatZoomWriter->push_back(data);
    }
    MY_LOGD_IF(mLogLevel, "MTKSAT: SensorControlDecision DUMP: After!!");
    if (mLogLevel > 0) {
      dumpSCDout(out);
    }
  }

  // prepare SensorControl output params to PreTPI
  out.paramsFromMtkSatToPreTpi = mtkScResult.paramsToPreTpi;

  MY_LOGD("MTKSAT: request--!!");
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
void MtkSensorControlDecision::inSensorZoomResultFromMtkSat(
    SAT_SENSOR_CONTROL_RESULT &aResult,
    SensorControlDecisionOut &out) {
  static std::unordered_map<SAT_MULTI_CFA_SENSOR_MODE_ENUM, int32_t>
      mappingTable = {
          {SAT_SENSOR_BINNING_MODE, SensorModeType::DEFAULT},
          {SAT_SENSOR_FULL_MODE, SensorModeType::FULL},
          {SAT_SENSOR_CROP_MODE, SensorModeType::CROP}};

  const SAT_MULTI_CFA_SENSOR_MODE_ENUM &iAppliedSeamlessMode =
      aResult.iAppliedSeamlessMode;
  const int &sensorId = aResult.sensorId;

  MY_LOGD("sensorId: %d, iAppliedSeamlessMode: %d", sensorId,
          iAppliedSeamlessMode);
  MY_LOGF_IF(!mDecisionParam.vInfo.count(sensorId),
             "CRDISPATCH_KEY:Invalid sensorId,feature:MTKSAT");
  auto pSensorInfo = mDecisionParam.vInfo.at(sensorId);
  out.vSensorScenario[sensorId] = mappingTable.at(iAppliedSeamlessMode);

  int32_t forceSatResult = -1;
  if (mLogLevel >= 3) {
    forceSatResult = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.mtksat.insensorzoom.sensormode", -1);
  }

  bool supportInSensorZoom =
      pSensorInfo && pSensorInfo->pInSensorZoomInfo &&
      pSensorInfo->pInSensorZoomInfo->supportInSensorZoom;

  if (supportInSensorZoom && forceSatResult != -1)
    out.vSensorScenario[sensorId] = forceSatResult;

  if (!supportInSensorZoom &&
      out.vSensorScenario[sensorId] != SensorModeType::DEFAULT) {
    MY_LOGF("sensorId:%d not support InSensorZoom, invalid control from MTK "
            "SAT or adb",
            sensorId);
  }

  return;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::decideSensorStatus(
        SensorControlDecisionIn const& in,
        SensorControlDecisionOut& out) -> bool {
  //
  auto const& activeMap = in.vSensorStatusMap;
  auto hwMaxStreamingQuota = mHwMaxStreamingNum;
  auto decisionStreamingQuota = mDecisionMaxStreamingNum;

  std::set<uint32_t> physicalIds;
  std::set<uint32_t> remainingIds;
  for (const auto& [id, setting] : in.vPhysicalSetting) {
    physicalIds.insert(id);
  }
  remainingIds = physicalIds;
  MY_LOGD_IF(!physicalIds.empty(), "[r%d] ratio=%f physical=( %s)",
    in.requestNo, out.fZoomRatio, setToStr(physicalIds).c_str());

  // 3rd-party flow use in-request resume flow, skip check active map.
  bool _defaultActiveMapChecker =
        (mpStaticInfo->b3rdPhysicalMulticam) ? false : true;
  auto updateSensorStatus =
          [&](int32_t sensorId, bool isMaster, SensorStatus status) -> bool {
    auto iter = out.vResult.find(sensorId);
    if (iter == out.vResult.end() || iter->second == nullptr) {
      MY_LOGE("cam%d not found in decision's vResult.", sensorId);
      return false;
    }
    auto const& instant_status = activeMap.at(sensorId);
    // invalid cases:
    // (1) try streaming before previous standby complete => keep standby
    // (2) try standby before previous resume complete    => keep streaming
    //
    // notice that transition state must not be master cam
    if (_defaultActiveMapChecker &&
        status == SensorStatus::E_STREAMING &&
        instant_status == InstantSensorStatus::kTransitionToStandby) {
      iter->second->isMaster = false;
      iter->second->iSensorControl = SensorStatus::E_STANDBY;
      MY_LOGW(
        "[r%d::cam%d] force standby (try to streaming before standby done)",
        in.requestNo, sensorId);
    } else if (
        _defaultActiveMapChecker &&
        status == SensorStatus::E_STANDBY &&
        instant_status == InstantSensorStatus::kTransitionToStreaming) {
      // Skip resource counter because this streaming control is streaming
      // intent and would be skipped by SensorControl until resume done
      iter->second->isMaster = false;
      iter->second->iSensorControl = SensorStatus::E_STREAMING;
      remainingIds.erase(sensorId);
      MY_LOGW(
        "[r%d::cam%d] force streaming (try to standby before resume done)"
        "decisionStreamingQuotaLeft=%d hwMaxStreamingQuotaLeft=%d",
        in.requestNo, sensorId,
        --decisionStreamingQuota, --hwMaxStreamingQuota);

    } else {
      auto old_status = iter->second->iSensorControl;
      iter->second->isMaster = isMaster;
      iter->second->iSensorControl = status;

      // calculate streaming quota if streaming
      if (old_status != SensorStatus::E_STREAMING &&
          iter->second->iSensorControl == SensorStatus::E_STREAMING) {
        if (decisionStreamingQuota > 0 && hwMaxStreamingQuota > 0) {
          MY_LOGD(
            "[r%d::cam%d] streaming "
            "decisionStreamingQuotaLeft=%d hwMaxStreamingQuotaLeft=%d",
            in.requestNo, sensorId,
            --decisionStreamingQuota, --hwMaxStreamingQuota);
          remainingIds.erase(sensorId);
        } else {
          iter->second->iSensorControl = SensorStatus::E_STANDBY;
          MY_LOGD(
            "[r%d::cam%d] force standby (unavailable quota: "
            "decisionStreamingQuotaLeft=%d hwMaxStreamingQuotaLeft=%d)",
            in.requestNo, sensorId,
            decisionStreamingQuota, hwMaxStreamingQuota);
          CAM_ULOGM_ASSERT(
            iter->second->isMaster == false,
            "[r%d::cam%d] master forces to standby due to unavailable quota",
            in.requestNo, sensorId);
          return false;
        }
      }
    }
    return true;
  };

  auto setLowFpsSensor = [&out](int32_t sensorId, bool isMaster,
                                  SensorStatus status, bool isLowFps,
                                  int32_t frameRate) {
    auto iter = out.vResult.find(sensorId);
    if (iter != out.vResult.end() && iter->second != nullptr) {
      iter->second->isMaster = isMaster;
      iter->second->iSensorControl = status;
      iter->second->isSlaveStreamingLowFps = isLowFps;
      iter->second->slaveStreamingFps = frameRate;
      return true;
    } else {
      return false;
    }
  };

  out.bIsMtkDecision = true;
  // default awb master
  if (mtkSatPtr == nullptr) {
    out.awbMasterId = mDecisionParam.vSensorIdList[0];
    out.aeMasterId = mDecisionParam.vSensorIdList[0];
  }

  // single cam scenario
  if (mDecisionParam.vSensorIdList.size() == 1) {
    updateSensorStatus(
      mDecisionParam.vSensorIdList[0], true, SensorStatus::E_STREAMING);
    out.awbMasterId = mDecisionParam.vSensorIdList[0];
    out.aeMasterId = mDecisionParam.vSensorIdList[0];
    auto mainSensorId = mDecisionParam.vSensorIdList[0];
    auto pSensorInfo = mDecisionParam.vInfo.at(mainSensorId);
    // single cam also need InSensorZoom
    if (pSensorInfo && pSensorInfo->pInSensorZoomInfo &&
        pSensorInfo->pInSensorZoomInfo->supportInSensorZoom) {
      if (out.fZoomRatio >= pSensorInfo->pInSensorZoomInfo->zoomRangeStart) {
        out.vUseSeamlessModeSensorList.push_back(mainSensorId);
        MY_LOGD_IF(mLogLevel, "[req%d::cam%d] enable insensorzoom",
                   in.requestNo, mainSensorId);
      }
    }
    return true;
  }

  if (mtkSatPtr == nullptr) {
    // for all sensors: default standby
    // If sensor is in TRANSITION STATE, KEEP PREVIOUS STATE
    // (or it may cause assertion)
    for (auto const& sensorId : mDecisionParam.vSensorIdList) {
      updateSensorStatus(sensorId, false, SensorStatus::E_STANDBY);
    }
  }

  int32_t lowFpsId = -1;
  int32_t lowFpsRange = 5;
  int32_t preAllocBegin = -2;
  int32_t preAllocEnd = -2;
  // for per-frame sensor debug:
  // 1. setprop vendor.debug.camera.sensorcontroldecision 3
  // 2. power-on all sensors first to force streaming sensors
  //    setprop vendor.debug.camera.poweronstage 0
  //    setprop vendor.debug.camera.forceStreamingIds 0,2
  // 3. if need set sensor mode | sensor,mode,sensor,mode
  //    setprop vendor.debug.camera.forceSensorMode 0,1 (sensor 0, bin mode)
  if (mLogLevel >= 3) {
    char tempbuf[PROPERTY_VALUE_MAX] = "";

    NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.forceSensorMode", tempbuf, "-1");
    bool forceSensorMode = (0 != strcmp(tempbuf, "-1"));
    if (forceSensorMode) {
      std::istringstream iss((std::string(tempbuf)));
      std::vector<int> forceCommand;
      for (std::string token; std::getline(iss, token, ','); ) {
        forceCommand.push_back(std::stoi(token));
      }
      MY_LOGD("forceSensorMode, size(%zu)", forceCommand.size());
      if (forceCommand.size() % 2 == 0) {
        for (int i = 0; i < forceCommand.size(); i += 2) {
          int sensorId = forceCommand[i];
          int sensorMode = forceCommand[i + 1];
          out.vSensorScenario[sensorId] = sensorMode;
        }
      }
    }

    NSCam::Utils::Properties::property_get(
      "vendor.debug.camera.forceStreamingIds", tempbuf, "-1");
    bool forceSensorStreaming = (0 != strcmp(tempbuf, "-1"));
    if (forceSensorStreaming) {
      std::istringstream iss((std::string(tempbuf)));
      std::vector<int> parsedSensors;
      for (std::string token; std::getline(iss, token, ','); ) {
        parsedSensors.push_back(std::stoi(token));
      }
      MY_LOGD("forceSensorStreaming, size(%zu)", parsedSensors.size());
      for (const auto& id : parsedSensors) {
        // first sensor as master
        auto isMaster = (id == *parsedSensors.begin());
        if (isMaster) {
          out.awbMasterId = id;
          out.aeMasterId = id;
        }
        updateSensorStatus(id, isMaster, SensorStatus::E_STREAMING);
      }
      decideNeedPowerOnSensors(in, out, true /* force power on all */);
      return true;
    }

    lowFpsId = NSCam::Utils::Properties::property_get_int32(
                            "vendor.debug.camera.lowfpscam", -1);
    lowFpsRange = NSCam::Utils::Properties::property_get_int32(
                            "vendor.debug.camera.lowfpsrange", 5);

    preAllocBegin = NSCam::Utils::Properties::property_get_int32(
                            "vendor.debug.camera.preallocbegin", -2);

    preAllocEnd = NSCam::Utils::Properties::property_get_int32(
                            "vendor.debug.camera.preallocend", -2);
  }

  bool forceSuspendAbort = 0;
  if (mLogLevel >= 3) {
    forceSuspendAbort = NSCam::Utils::Properties::property_get_int32(
                            "vendor.debug.camera.forceSuspendAbort", 0);
  }

  auto featureMode = mpStaticInfo->featureMode;
  if (featureMode == MTK_MULTI_CAM_FEATURE_MODE_VSDOF) {
    updateSensorStatus(
      mDecisionParam.vSensorIdList[0], true, SensorStatus::E_STREAMING);
    updateSensorStatus(
      mDecisionParam.vSensorIdList[1], false, SensorStatus::E_STREAMING);
    // VSDoF has its own decide rule
    dumpDecision(in, out, mLogLevel >= 2);
  }

  // ignore sensor status if 3rd party
  auto isMasterReady = [&](uint32_t masterId) {
    auto instantStatus = activeMap.at(masterId);
    if (instantStatus == InstantSensorStatus::kStreaming ||
        mpStaticInfo->b3rdPhysicalMulticam) {
      // 3rd party use 1 frame switch without waiting active map callback
      return true;
    } else {
      // sensor with transition/standby states can't be master
      return false;
    }
  };

  auto tryKeepSeamlessSensor = [&](uint32_t sensorId) {
      auto pSensorInfo = mDecisionParam.vInfo.at(sensorId);
      auto iter = std::find(mPreviousSeamlessSensorList.begin(),
                            mPreviousSeamlessSensorList.end(), sensorId);
      if (pSensorInfo &&
          pSensorInfo->pInSensorZoomInfo &&
          pSensorInfo->pInSensorZoomInfo->supportInSensorZoom &&
          iter != mPreviousSeamlessSensorList.end()) {
        out.vUseSeamlessModeSensorList.push_back(sensorId);
        MY_LOGD("[req%d::cam%d] keep insensorzoom", in.requestNo, sensorId);
      }
  };

  auto enableSeamlessSensor = [&](uint32_t sensorId, float zoomRatio) {
    auto pSensorInfo = mDecisionParam.vInfo.at(sensorId);
    if (pSensorInfo && pSensorInfo->pInSensorZoomInfo &&
        pSensorInfo->pInSensorZoomInfo->supportInSensorZoom &&
        zoomRatio >= pSensorInfo->pInSensorZoomInfo->zoomRangeStart) {
      out.vUseSeamlessModeSensorList.push_back(sensorId);
      MY_LOGD("[req%d::cam%d] enable insensorzoom", in.requestNo, sensorId);
    }
  };

  // multicam scenario, set sensor streaming by ratio
  //    1.x : cam_0: streaming
  //    2.x : cam_1: streaming
  //    0.x : cam_2: streaming
  // For awb master, we currently use preview master for awb master
  // user can decide to set awb master and use streaming status
  int32_t teleSensorId = -1;
  int32_t uwSensorId = -1;
  int32_t ultraTeleSensorId = -1;
  float zoomRatioTele      = 2.0f;
  float zoomRatioUltraTele = 4.0f;

  isUltraTeleValid(in, ultraTeleSensorId);
  isTeleValid(in, teleSensorId);
  isUltrawideValid(in, uwSensorId);
  // 1. use zoomratio to select master & streaming
  // change zoom ratio if support seamless sensor mode switch
  uint32_t currentMasterId = 0;
  auto mainSensorId = mDecisionParam.vSensorIdList[0];

  auto decideSensorStatusIfNotReady =
      [&](uint32_t targetSensor, std::vector<int32_t> &alternateSensor,
          float zoomRatio) {
        int32_t decideNextSensor = targetSensor;
        auto &exclusiveWithPreviousMaster = mExclusiveTable[mPreviousMasterId];
        // find not exclusive with previous master Id
        if (exclusiveWithPreviousMaster.count(targetSensor)) {
          decideNextSensor = -1;
          for (auto &aSensor : alternateSensor) {
            MY_LOGD("compare{%d,%d} exclusive(%lu)", mPreviousMasterId, aSensor,
                    exclusiveWithPreviousMaster.count(aSensor));
            if (mPreviousMasterId != aSensor &&
                !exclusiveWithPreviousMaster.count(aSensor)) {
              decideNextSensor = aSensor;
              break;
            }
          }
          MY_LOGD("exclusive occur {%d,%d}, instead streaming:{%d,%d}",
                  mPreviousMasterId, targetSensor, mPreviousMasterId,
                  decideNextSensor);
          MY_LOGF_IF(decideNextSensor == -1,
                     "not found candidate Sensor(all exclusive)");
        }

        // alternateSensor is master ready, allow target Sensor streaming
        if (isMasterReady(decideNextSensor)) {
          mPreviousMasterId = decideNextSensor;
          decideNextSensor = targetSensor;
          MY_LOGD("cam%d ready", decideNextSensor);
        }

        currentMasterId = mPreviousMasterId;

        updateSensorStatus(currentMasterId, true, SensorStatus::E_STREAMING);
        updateSensorStatus(decideNextSensor, false, SensorStatus::E_STREAMING);
        tryKeepSeamlessSensor(currentMasterId);
        if (decideNextSensor != -1)
          enableSeamlessSensor(decideNextSensor, zoomRatio);
      };

  // set mPreviousMasterId for the first call
  if (mPreviousMasterId == INVALID_SENSOR) {
    mPreviousMasterId = mainSensorId;
  }
  if (mtkSatPtr) {
    for (auto const& [sensorId, pResult] : out.vResult) {
      if (pResult->isMaster) {
        currentMasterId = sensorId;
      }
      if (pResult->iSensorControl == SensorStatus::E_STREAMING) {
        updateSensorStatus(sensorId, pResult->isMaster,
                           SensorStatus::E_STREAMING);
      }
    }
  } else {
    std::vector<int32_t> vSortedByFovSensorId = getAvailableSensorList();
    sortSensorIdListByFov(vSortedByFovSensorId);
    // UT,T,W,UW
    std::vector<float> vZoomRatioSensorLimit = {4.0, 2.0, 1.0, 0};
    std::vector<int32_t> sensorIndex = {0, 1, 2, 3};

    if (isSeamlessSupportedSensor(mainSensorId)) {
      // If Wide support InSensorZoom, switch Tele in -> 4.0
      vZoomRatioSensorLimit[1] = 4.0;
    }

    int TeleSensor = 0;
    if (isTeleValid(in, TeleSensor) && isSeamlessSupportedSensor(TeleSensor)) {
      // If Tele support InSensorZoom, switch UltraTele in -> 10.0
      vZoomRatioSensorLimit[0] = 10.0;
    }

    // remove if sensor number less than 4
    int deletedNum = vZoomRatioSensorLimit.size() - vSortedByFovSensorId.size();
    vZoomRatioSensorLimit.erase(vZoomRatioSensorLimit.begin(),
                                vZoomRatioSensorLimit.begin() + deletedNum);
    sensorIndex.resize(vSortedByFovSensorId.size());


    // find target Sensor, using first smaller than target Zoom Ratio
    // for example, for Leroy with InSensorZoom
    // > 10.0 -->Ultra Tele
    // < 10.0 -->Tele Sensor
    // <  4.0 -->Wide Sensor
    // <  1.0 -->UltraWide Sensor (0 for avoid except range)
    int targetSensorIndex = 0;
    for (; out.fZoomRatio < vZoomRatioSensorLimit.at(targetSensorIndex);
         targetSensorIndex++)
    {};

    int32_t targetSensor = vSortedByFovSensorId[targetSensorIndex];
    if (!isMasterReady(targetSensor)) {
      sensorIndex.erase(sensorIndex.begin() + targetSensorIndex);
      vZoomRatioSensorLimit.pop_back();

      // sorting other sensors by priority
      // remove target sensor
      // for example , for Leroy, Master sensor is wide but not ready
      // choose the closest ZoomRatio sensor with upper/lower range
      // 10.0 ---> Ultra Tele
      // 4.0  ---> Tele
      // 1.0  ---> Ultra Wide

      std::sort(sensorIndex.begin(), sensorIndex.end(),
                [&](auto &i1, auto &i2) {
                  return vZoomRatioSensorLimit[i1] < vZoomRatioSensorLimit[i2];
                });
      std::vector<int32_t> sensorSortByPriority;
      for (auto const &s : sensorIndex) {
        if (vSortedByFovSensorId[s] != targetSensor)
          sensorSortByPriority.push_back(vSortedByFovSensorId[s]);
      }
      decideSensorStatusIfNotReady(targetSensor, sensorSortByPriority,
                                   out.fZoomRatio);
    } else {
      currentMasterId = targetSensor;
      updateSensorStatus(targetSensor, true, SensorStatus::E_STREAMING);
      enableSeamlessSensor(targetSensor, out.fZoomRatio);
    }

    if (lowFpsId == currentMasterId) {
      lowFpsId = -1;
    }
  }

  if (lowFpsId >= 0) {
    MY_LOGD("lowfps: set lowfps cam %d, range %d", lowFpsId, lowFpsRange);
    bool islowfps = (lowFpsRange < 30)? true: false;
    setLowFpsSensor(lowFpsId, false, SensorStatus::E_STREAMING,
                    islowfps, lowFpsRange);
  }

  // Front multicam Folding switch
  if (MTKCAM_FOLDABLE_MULTI_SUPPORT == 1) {
    int32_t iDebugDeviceState = NSCam::Utils::Properties::property_get_int32(
                              "vendor.debug.camera.decision.state", -1);
    if (iDebugDeviceState != -1) {
      if (iDebugDeviceState == 0) {
        DeviceStateMgr::setDeviceState(mcam::DeviceState::NORMAL);
      } else {
        DeviceStateMgr::setDeviceState(mcam::DeviceState::FOLDED);
      }
    }

    auto pSensorInfo = mDecisionParam.vInfo.at(mainSensorId);
    if (pSensorInfo && pSensorInfo->mSensorFacing == 0 &&
       mDecisionParam.vSensorIdList.size() > 1) {
      // default standby
      for (auto const& sensor : mDecisionParam.vSensorIdList) {
        updateSensorStatus(sensor, false, SensorStatus::E_STANDBY);
      }
      auto slaveSensorID = mDecisionParam.vSensorIdList[1];
      hwMaxStreamingQuota = mHwMaxStreamingNum;
      decisionStreamingQuota = mDecisionMaxStreamingNum;

      if (DeviceStateMgr::getDeviceState() == DeviceState::NORMAL) {
        if (isMasterReady(mainSensorId)) {
          updateSensorStatus(mainSensorId, true, SensorStatus::E_STREAMING);
          updateSensorStatus(slaveSensorID, false, SensorStatus::E_STANDBY);
          currentMasterId = mainSensorId;
        } else {
          updateSensorStatus(mainSensorId, false, SensorStatus::E_STREAMING);
          updateSensorStatus(slaveSensorID, true, SensorStatus::E_STREAMING);
          currentMasterId = mDecisionParam.vSensorIdList[1];
        }
      } else {
        if (isMasterReady(slaveSensorID)) {
          updateSensorStatus(mainSensorId, false, SensorStatus::E_STANDBY);
          updateSensorStatus(slaveSensorID, true, SensorStatus::E_STREAMING);
          currentMasterId = slaveSensorID;
        } else {
          updateSensorStatus(mainSensorId, true, SensorStatus::E_STREAMING);
          updateSensorStatus(slaveSensorID, false, SensorStatus::E_STREAMING);
          currentMasterId = mDecisionParam.vSensorIdList[0];
        }
      }
    }
  }

  if (mtkSatPtr == nullptr) {
    bool useZoomRatioMasterId = true;
    // hidl case: 3 physical streams
    // => follow zoomratio master, rest physical stream can be error buffer
    if (physicalIds.size() > mDecisionMaxStreamingNum) {
      MY_LOGW("physical count(%zu) exceeds decisionMaxStreamingNum=%d",
              physicalIds.size(), mDecisionMaxStreamingNum);
      useZoomRatioMasterId = true;
    } else {
      // xts/3rd-party case: 2 physical streams can't be error buffer
      // => (1) use physical stream id as streaming for high priority
      // => (2) use zoomratio masterId as streaming if resources has left
      auto zoomRatioMasterId = currentMasterId;
      if (!physicalIds.empty() && !physicalIds.count(zoomRatioMasterId)) {
        // reset zoomratio master
        updateSensorStatus(zoomRatioMasterId, false, SensorStatus::E_STANDBY);
        decisionStreamingQuota++;
        hwMaxStreamingQuota++;
        useZoomRatioMasterId = false;
        currentMasterId = *(remainingIds.begin());
        MY_LOGD("physical: decide master cam%d "
                "(skip select zoomratio masterId)",
                currentMasterId);
        updateSensorStatus(currentMasterId, true, SensorStatus::E_STREAMING);
        remainingIds.erase(currentMasterId);
      }
    }

    while (remainingIds.size() > 0
        && decisionStreamingQuota > 0
        && hwMaxStreamingQuota > 0) {
      auto id = *(remainingIds.begin());
      updateSensorStatus(id, false, SensorStatus::E_STREAMING);
      MY_LOGD("physical: set remaining id(%d) streaming state", id);
    }

    // if 3rd party logical multicam, and first request zoom ratio is
    // larger than 1.0, force UW to be standby
    if (mpStaticInfo->b3rdLogicalMulticam &&
        !mpStaticInfo->b3rdPhysicalMulticam &&
        in.requestNo == 0 &&
        out.fZoomRatio >= 1.0f) {
      updateSensorStatus(uwSensorId, false, SensorStatus::E_STANDBY);
      MY_LOGD("3rd party logical multicam request 0 should force UW(%d)"
        " to be standby", uwSensorId);
    }
  }

  MY_LOGD_IF(mpStaticInfo->b3rdPhysicalMulticam || mLogLevel,
    "currentMasterId=%d remainingIdSize=%zu "
    "decisionStreamingQuota=%d hwMaxStreamingQuota=%d",
    currentMasterId, remainingIds.size(),
    decisionStreamingQuota, hwMaxStreamingQuota);

  bool isMasterIdChanged = (mPreviousMasterId != currentMasterId);
  bool isZoomRatioChanged = (mPreviousZoomRatio != out.fZoomRatio);

  // dump decision for changed request
  bool bNeedDump = (isMasterIdChanged || isZoomRatioChanged || mLogLevel ||
                    mpStaticInfo->b3rdPhysicalMulticam);
  dumpDecision(in, out, bNeedDump);

  if (forceSuspendAbort) {
    MY_LOGD("forceSuspendAbort=%d", forceSuspendAbort);
    out.isStandbyAbort = true;
  }

  bool forcePowerOnAll = isZoomRatioChanged;
  decideNeedPowerOnSensors(in, out, forcePowerOnAll);

  if (preAllocBegin > -2) {
    mPreAllocBufferPoolFrameCountBegin = preAllocBegin;
    MY_LOGD("set mPreAllocBufferPoolFrameCountBegin %d!", preAllocBegin);
  }
  if (preAllocEnd > -2) {
    mPreAllocBufferPoolFrameCountEnd = preAllocEnd;
    MY_LOGD("set mPreAllocBufferPoolFrameCountEnd %d!", preAllocEnd);
  }
  if (mPreAllocBufferPoolFrameCountBegin >= 0 &&
      in.requestNo >= mPreAllocBufferPoolFrameCountBegin) {
    out.hintMinShareStreamPoolSize = 2;
    if (mPreAllocBufferPoolFrameCountEnd >= 0 &&
        in.requestNo > mPreAllocBufferPoolFrameCountEnd) {
      out.hintMinShareStreamPoolSize = 1;
    }
    MY_LOGD_IF(mLogLevel >= 2,
      "req %d, begin %d, End %d, set hintMinShareStreamPoolSize %d!",
      in.requestNo, mPreAllocBufferPoolFrameCountBegin,
      mPreAllocBufferPoolFrameCountEnd, out.hintMinShareStreamPoolSize);
  }

  // update to local
  out.awbMasterId = currentMasterId;
  out.aeMasterId = currentMasterId;
  mPreviousMasterId = currentMasterId;
  mPreviousZoomRatio = out.fZoomRatio;
  mPreviousSeamlessSensorList = out.vUseSeamlessModeSensorList;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::isUltraTeleValid(
      SensorControlDecisionIn const& in,
      int32_t& ultraTeleSensorId) -> bool {
  int32_t wideSensorId = mDecisionParam.vSensorIdList[0];

  std::vector<int32_t> vSortedByFovSensorId = getSensorIdList();
  // start from smallest FOV: UT, T, W, UW
  sortSensorIdListByFov(vSortedByFovSensorId);

  if (mDecisionParam.vSensorIdList.size() >= 4) {
    ultraTeleSensorId = vSortedByFovSensorId[0];
  } else {
    MY_LOGD_IF(mLogLevel, "invalid ultra tele(size:%zu)",
                 mDecisionParam.vSensorIdList.size());
    ultraTeleSensorId = -1;
    return false;
  }

  if (isRecordingMode() && !isSupportRecordSize(ultraTeleSensorId)) {
    MY_LOGD_IF(mLogLevel, "invalid ultra tele");
    ultraTeleSensorId = -1;
    return false;
  } else {
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::isTeleValid(
      SensorControlDecisionIn const& in,
      int32_t& teleSensorId) -> bool {
  int32_t wideSensorId = mDecisionParam.vSensorIdList[0];

  std::vector<int32_t> vSortedByFovSensorId = getSensorIdList();
  // start from smallest FOV: T, W, UW
  sortSensorIdListByFov(vSortedByFovSensorId);

  if (mDecisionParam.vSensorIdList.size() >= 4) {
    // start from smallest FOV: UT, T, W, UW
    teleSensorId = vSortedByFovSensorId[1];
  } else if (mDecisionParam.vSensorIdList.size() > 2) {
    teleSensorId = vSortedByFovSensorId[0];
  } else if (mDecisionParam.vSensorIdList.size() == 1) {
    teleSensorId = -1;
    return false;
  } else {
    if (vSortedByFovSensorId[0] == wideSensorId) {
      teleSensorId = -1;
      return false;
    } else {
      teleSensorId = vSortedByFovSensorId[0];
    }
  }

  if ((isRecordingMode() && !isSupportRecordSize(teleSensorId)) ||
      mForceDisableSensorSet.count(teleSensorId) > 0) {
    MY_LOGD_IF(mLogLevel, "invalid tele");
    teleSensorId = -1;
    return false;
  } else {
    return true;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::isUltrawideValid(
      SensorControlDecisionIn const& in,
      int32_t& uwSensorId) -> bool {
  int32_t wideSensorId = mDecisionParam.vSensorIdList[0];

  std::vector<int32_t> vSortedByFovSensorId = getSensorIdList();
  // start from smallest FOV: T, W, UW
  sortSensorIdListByFov(vSortedByFovSensorId);

  if (mDecisionParam.vSensorIdList.size() >= 4) {
    // start from smallest FOV: UT, T, W, UW
    uwSensorId = vSortedByFovSensorId[3];
  } else if (mDecisionParam.vSensorIdList.size() > 2) {
    uwSensorId = vSortedByFovSensorId[2];
  } else if (mDecisionParam.vSensorIdList.size() == 1) {
    uwSensorId = -1;
    return false;
  } else {
    if (vSortedByFovSensorId[0] == wideSensorId) {
      uwSensorId = vSortedByFovSensorId[1];
    } else {
      uwSensorId = -1;
      return false;
    }
  }
  if (isRecordingMode() && !isSupportRecordSize(uwSensorId)) {
    MY_LOGD_IF(mLogLevel, "invalid uw");
    uwSensorId = -1;
    return false;
  } else {
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::doSensorControlZoom(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out) -> bool {
  // refine decision input
  auto refinedInput = in;
  for (auto const& sensorId : getSensorIdList()) {
    auto iter = refinedInput.vPhysicalSetting.find(sensorId);
    if (iter != refinedInput.vPhysicalSetting.end()) {
      if (isRecordingMode() && !isSupportRecordSize(sensorId)) {
        refinedInput.vPhysicalSetting.erase(iter);
      }
    }
  }
  if (!decideSensorCropRegion(refinedInput, out)) {
    MY_LOGE("decideSensorCropRegion failed.");
    return false;
  }
  if (!decideSensor3ARegion(refinedInput, out)) {
    MY_LOGE("decideSensor3ARegion failed.");
    return false;
  }
  // mtk SAT sensor control (request) mtksatdo
  if (mtkSatPtr && !doMtkSat(refinedInput, out)) {
    MY_LOGE("doMtkSat failed.");
    return false;
  }
  if (!decideSensorStatus(refinedInput, out)) {
    MY_LOGE("decideSensorStatus failed.");
    return false;
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::create(const CreationInfo& creationInfo)
    -> std::shared_ptr<ISensorControlDecision> {
  return std::make_shared<MtkSensorControlDecision>(creationInfo);
}
/******************************************************************************
 *
 ******************************************************************************/
MtkSensorControlDecision::MtkSensorControlDecision(
    const CreationInfo& creationInfo)
    : SensorControlDecisionBase(creationInfo) {
  // check sensor can output record size or not
  if (isRecordingMode()) {
    auto recordArea = mpStaticInfo->videoImageSize.w *
                      mpStaticInfo->videoImageSize.h;
    for (auto const& [id, setting] : mpStaticInfo->sensorSettings) {
      if (setting.size.w * setting.size.h < recordArea) {
        vRecordSizeSupport.emplace(id, false);
        MY_LOGD("cam(%d): video recording capability(%d)", id, false);
      } else {
        vRecordSizeSupport.emplace(id, true);
        MY_LOGD("cam(%d): video recording capability(%d)", id, true);
      }
      mFps = setting.fps;
    }
  }
  mHwMaxStreamingNum = mpStaticInfo->maxStreamingSensorCount;
  mDecisionMaxStreamingNum = Utils::Properties::property_get_int32(
                                "vendor.camera.decisionMaxStreamingNum", 2);

  MY_LOGD("mDecisionMaxStreamingNum(%d) mHwMaxStreamingNum(%d) mFps(%u)",
          mDecisionMaxStreamingNum, mHwMaxStreamingNum, mFps);
}
/******************************************************************************
 *
 ******************************************************************************/
MtkSensorControlDecision::~MtkSensorControlDecision() {
  if (mtkSatPtr) {
    mtkSatPtr->destroyInstance(mtkSatPtr);
    mtkSatPtr = nullptr;
    delete[] paMtkSensorList;
    delete[] paMtkSensorInfo;
    delete[] paMtkMarginInfo;
    delete[] paMtkSensorStatus;
    delete[] paMtkReqInfo;
    delete[] paMtkSensorCtrlRst;
    if (pMtkWorkBuf) {
      free(pMtkWorkBuf);
      pMtkWorkBuf = nullptr;
    }
    if (eisWarpMap != nullptr) {
      eisWarpMap->unlockBuf("MtkSatEisCrop");
      eisWarpMap = nullptr;
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::init() -> bool {
  bool ret = prepareStaticInfo();

  // create 3rd reader
  mpMtkSatReader =
      NSCam::IGenericContainer<std::shared_ptr<
        NSCam::v3::MtkFovAlignStreamingData>>::
          makeReader(
            LOG_TAG,
            (uint64_t)IGenericContainerKey::MTK_SENSOR_CONTROL);
  MY_LOGE_IF(!mpMtkSatReader.get(),
            "invalid MTK SAT container, key: MTK_SENSOR_CONTROL");

  // create zoom data writer
  mpMtkSatZoomWriter =
      NSCam::IGenericContainer<std::shared_ptr<
        NSCam::v3::Sat_Zoom_Data>>::
          makeWriter(
            LOG_TAG,
            (uint64_t)IGenericContainerKey::MTK_SENSOR_CONTROL_ZOOM);
  MY_LOGE_IF(!mpMtkSatZoomWriter.get(),
            "invalid MTK SAT Zoom container, key: MTK_SENSOR_CONTROL_ZOOM");
  if (mpMtkSatZoomWriter) {
    mpMtkSatZoomWriter->reserve(3);
  }

  std::vector<int32_t> vSortedByFovSensorId = getSensorIdList();
  // start from smallest FOV: UT, T, W, UW
  sortSensorIdListByFov(vSortedByFovSensorId);

  // 4SAT switch to 3SAT
  if (vSortedByFovSensorId.size() == 4) {
    auto disableId = vSortedByFovSensorId[1];  // tele sensor

    if (mpStaticInfo->reqFps >= 60) {
      mForceDisableSensorSet.emplace(disableId);
      MY_LOGD("4SAT 60 fps: force disable sensor %d!!", disableId);
    }

    // if 4SAT && DCG, disable Tele
    auto allScenarios = mpStaticInfo->sensorAllPossibleScenarios;
    for (auto& [sensorId, scenario] : allScenarios) {
      if ((scenario & NSCam::SMH::kDCG12bit) ||
          (scenario & NSCam::SMH::kDCG14bit)) {
        mForceDisableSensorSet.emplace(disableId);
        MY_LOGD("sensor %d: possiable scenario 0x%x, force disable sensor %d!!",
          sensorId, scenario, disableId);
      }
    }
  }

  auto vSensorId = getAvailableSensorList();
  sortSensorIdListByFov(vSensorId);    // UT, T, W, UW need to reverse
  std::reverse(vSensorId.begin(), vSensorId.end());

  std::vector<std::tuple<int32_t, float, float>> inSensorZoom;

  switch (vSensorId.size()) {
  case 4:  //  UltraTele
    inSensorZoom.push_back({vSensorId[3], 20.0f, 9999.f});
    [[fallthrough]];
  case 3:  //  Tele
    // without ISZ in Tele
    // inSensorZoom.push_back({vSensorId[2], 8.0f, 10.0f});
    [[fallthrough]];
  case 2:  //  Wide
    inSensorZoom.push_back({vSensorId[1], 2.0f, 4.0f});
    break;
  case 1:   //  single cam scenario
    inSensorZoom.push_back({vSensorId[0], 2.0f, 4.0f});
    break;
  default:
    MY_LOGD("non-supported inSensorZoomList");
  }

  for (auto const &sensorId : vSensorId) {
    if (isSeamlessSupportedSensor(sensorId)) {
      auto itr = std::find_if(inSensorZoom.begin(), inSensorZoom.end(),
                              [&](auto &val) {
                                return (std::get<0>(val) == sensorId);
                                /* find inSensorZoom sensorId */});

      if (itr != inSensorZoom.end()) {
        auto pSensorInfo = mvSensorControlInfo.at(sensorId);

        pSensorInfo->pInSensorZoomInfo =
            std::make_shared<InSensorZoomInfo>(InSensorZoomInfo{
                .sensorId = static_cast<uint32_t>(sensorId),
                .supportInSensorZoom = true,
                .zoomRangeStart = std::get<1>(*itr),
                .zoomRangeEnd = std::get<2>(*itr),
            });
        MY_LOGD(
          "cam%d: create InSensorZoomInfo "
          "{.supportInSensorZoom=%d .zoomRangeStart=%.2f .zoomRangeEnd=%.2f}",
          sensorId,
          pSensorInfo->pInSensorZoomInfo->supportInSensorZoom,
          pSensorInfo->pInSensorZoomInfo->zoomRangeStart,
          pSensorInfo->pInSensorZoomInfo->zoomRangeEnd);
      }
    }
  }

  {
    // mtksatinit
    int32_t mtkSatMode = 0;
    bool isMtkSatSupport = (mpStaticInfo->supportedScenarioFeatures
                           & MTK_FEATURE_MTKSAT)? true: false;

    if (mpStaticInfo->featureMode == MTK_MULTI_CAM_FEATURE_MODE_ZOOM &&
        isMtkSatSupport && vSensorId.size() > 1) {
      mtkSatMode = 1;
    }
    mtkSatMode = NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.camera.mtksat.mode", mtkSatMode);

    MY_LOGD("MTKSAT: mtkSatMode %d, isMtkSatSupport %d"
            ", feature %d, size %lu!!"
                                         , mtkSatMode
                                         , isMtkSatSupport
                                         , mpStaticInfo->featureMode
                                         , vSensorId.size());

    if (mtkSatMode > 0 && mtkSatPtr == nullptr) {
      MY_LOGD("MTKSAT: createInstance++!!");
      mtkSatPtr = MTKSat::createInstance(SAT_PROCESS_SENSOR_CONTROL_ENUM);
      if (mtkSatPtr == nullptr) {
        MY_LOGE("MTKSAT: createInstance fail!!");
      } else {
        MY_LOGD("MTKSAT: createInstance--!!");
      }
    }
    if (mtkSatPtr) {
      initMtkSat();
    }
  }

  return ret;
}
/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::getLaggingConfigureResult(
    MRect const& cropRegion,
    int32_t& masterId,
    SensorMap<bool>& result) -> bool {
  // used to decide which sensor needs to streaming in configuration stage.
  MY_LOGD_IF(mLogLevel >= 2, "Use getLaggingConfigureResult with crop.");

  // initial result
  {
    auto sensorIds = getSensorIdList();
    for (auto const&id : sensorIds) {
      result[id] = true;
    }
  }
  std::vector<int32_t> vSensorId = getAvailableSensorList();
  auto entry_ratio =
      mpStaticInfo->configureSetting->entryFor(MTK_CONTROL_HAL_ZOOM_RATIO);

  float zoom_ratio = .0f;

  if (!entry_ratio.isEmpty()) {
    zoom_ratio = entry_ratio.itemAt(0, Type2Type<MFLOAT>());
    MY_LOGD("get zoom_ratio %.2f", zoom_ratio);
  } else {
    MY_LOGW("zoom ratio not found in MTK_CONTROL_HAL_ZOOM_RATIO");
  }

  // convert cropRegion to zoom ratio
  if (cropRegion.s.w != 0) {
    auto iter = mvSensorControlInfo.find(mpStaticInfo->masterSensorId);
    if (iter != mvSensorControlInfo.end()) {
      auto& activeRegion = iter->second->mActiveArrayRegion;
      zoom_ratio = (static_cast<float>(activeRegion.s.w) -
                    static_cast<float>(activeRegion.p.x)) /
                    static_cast<float>(cropRegion.s.w);
      MY_LOGD_IF(mLogLevel, "region: active(%d,%d,%d,%d) crop(%d,%d,%d,%d) "
              "to zoomRatio %.2f",
              activeRegion.p.x, activeRegion.p.y, activeRegion.s.w,
              activeRegion.s.h, cropRegion.p.x, cropRegion.p.y,
              cropRegion.s.w, cropRegion.s.h, zoom_ratio);
    } else {
      MY_LOGW("cannot find cam(%d) activeRegion for zoomRatio",
              mpStaticInfo->masterSensorId);
    }
  } else {
    MY_LOGW("invalid cropRegion(%d,%d,%d,%d)", cropRegion.p.x,
      cropRegion.p.y, cropRegion.s.w, cropRegion.s.h);
  }

  if (mtkSatPtr) {
    SAT_SENSOR_CONTROL_CONFIGURE_TIME_INPUT satConfigInput;
    satConfigInput.fZoomRatio = (zoom_ratio == 0)? 1.0f: zoom_ratio;
    satConfigInput.nISO = 100;
    SAT_SENSOR_CONTROL_CONFIGURE_TIME_MASTER satConfigMaster;
    mtkSatPtr->SatFeatureCtrl(SAT_FEATURE_GET_MASTER_IN_CONFIGURE_TIME,
      &satConfigInput, &satConfigMaster);
    masterId = satConfigMaster.sensorId;
    MY_LOGD("ZoomRatio(%f), ISO(%d), masterId(%d)",
      satConfigInput.fZoomRatio, satConfigInput.nISO, masterId);
  } else if (zoom_ratio != 0.0) {
    mPreviousZoomRatio = zoom_ratio;
    // start from smallest FOV: T, W, UW
    sortSensorIdListByFov(vSensorId);
    // Set masterId by zoom ratio, or use config masterId as default
    auto sensor_num = vSensorId.size();
    if (sensor_num == 4) {
      // size 4, start from smallest FOV: UT, T, W, UW
      if (zoom_ratio >= 8.0f) {
        if ((isRecordingMode() && !isSupportRecordSize(vSensorId[0])) ||
               mForceDisableSensorSet.count(vSensorId[0]) > 0) {
          MY_LOGW("invalid ultra tele cam");
          if ((isRecordingMode() && !isSupportRecordSize(vSensorId[1])) ||
               mForceDisableSensorSet.count(vSensorId[1]) > 0) {
            MY_LOGW("invalid tele cam");
            masterId = vSensorId[2]; /* W */
          } else {
            masterId = vSensorId[1]; /* T */
          }
        } else {
          masterId = vSensorId[0]; /* UT */
        }
      } else if (zoom_ratio >= 2.0f) {
        if ((isRecordingMode() && !isSupportRecordSize(vSensorId[1])) ||
               mForceDisableSensorSet.count(vSensorId[1]) > 0) {
          MY_LOGW("invalid tele cam");
          masterId = vSensorId[2];
        } else {
          masterId = vSensorId[1];
        }
      } else if (zoom_ratio >= 1.0f) {
        masterId = vSensorId[2];
      } else if (zoom_ratio < 1.0f) {
        masterId = vSensorId[3];
      } else {
        MY_LOGE("Suppose not to reach.");
      }
    } else if (sensor_num == 3) {
      if (zoom_ratio >= 2.0f) {
        if (isRecordingMode() && !isSupportRecordSize(vSensorId[0])) {
          MY_LOGW("invalid tele cam");
          masterId = vSensorId[1];
        } else {
          masterId = vSensorId[0];
        }
      } else if (zoom_ratio >= 1.0f) {
        masterId = vSensorId[1];
      } else if (zoom_ratio < 1.0f) {
        masterId = vSensorId[2];
      } else {
        MY_LOGE("Suppose not to reach.");
      }
    } else {  // sensor_num == 2
      if (zoom_ratio >= 2.0f) {
        if (isRecordingMode() && !isSupportRecordSize(vSensorId[0])) {
          MY_LOGW("invalid cam(%d)", vSensorId[0]);
          masterId = vSensorId[1];
        } else {
          masterId = vSensorId[0];
        }
      } else if (zoom_ratio >= 1.0f) {
        masterId = mpStaticInfo->masterSensorId;
      } else if (zoom_ratio < 1.0f) {
        masterId = vSensorId[1];
      } else {
        MY_LOGE("Suppose not to reach.");
      }
    }
  } else {
    MY_LOGW("No zoom ratio, set default master(%d).",
            mpStaticInfo->masterSensorId);
    masterId = mpStaticInfo->masterSensorId;
  }
  mPreviousMasterId = masterId;

  // set lagging map
  auto lessSensorCount = mpStaticInfo->configureStreamingSensorCount - 1;
  auto maxStreamingCount = mpStaticInfo->maxStreamingSensorCount - 1;
  result[masterId] = false;

  if (mpStaticInfo->b3rdPhysicalMulticam &&
      !mpStaticInfo->phyStreamSensorIds.empty()) {
    // set physical streams non-lagging
    for (auto sensorId : mpStaticInfo->phyStreamSensorIds) {
      if (sensorId == masterId) {
        continue;
      }
      if (maxStreamingCount > 0) {
        if (isRecordingMode() && !isSupportRecordSize(sensorId)) {
          // sensor with with non-supported size should lagging
          MY_LOGD("cam%d: cannot output record size", sensorId);
          result[sensorId] = true;
        } else {
          result[sensorId] = false;
          maxStreamingCount--;
        }
      } else {
        result[sensorId] = true;
      }
    }
  } else {
    for (auto sensorId : vSensorId) {
      if (sensorId == masterId) {
        continue;
      }
      if (lessSensorCount > 0 && maxStreamingCount > 0) {
        if (isRecordingMode() && !isSupportRecordSize(sensorId)) {
          // sensor with with non-supported size should lagging
          MY_LOGD("cam%d: cannot output record size", sensorId);
          result[sensorId] = true;
        } else {
          result[sensorId] = false;
          lessSensorCount--;
          maxStreamingCount--;
        }
      } else {
        result[sensorId] = true;
      }
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::initMtkSat() -> bool {
  MY_LOGD("MTKSAT: INIT++!!");
  int32_t mtkSatZoomStep = 1;
  if ((mpStaticInfo->b3rdLogicalMulticam)) {
    mtkSatZoomStep = 0;
  }
  mtkSatZoomStep = NSCam::Utils::Properties::property_get_int32(
                    "vendor.debug.camera.mtksat.zoomstep", mtkSatZoomStep);
  auto dbCamSize = (mpStaticInfo->satDbParam.get())? mpStaticInfo->satDbParam->
                    num_cameras_in_this_sat_group : 0;
  MY_LOGD("MTKSAT: is3rdLogicalMulticam %d, zoomStep %d, dbCamSize %d",
    mpStaticInfo->b3rdLogicalMulticam, mtkSatZoomStep, dbCamSize);

  auto vSensorId = getAvailableSensorList();
  auto sensor_size = vSensorId.size();
  paMtkSensorList = new int[sensor_size];
  paMtkSensorInfo = new SAT_INPUT_SENSOR_INFO[sensor_size];
  paMtkMarginInfo = new SAT_INPUT_MARGIN[sensor_size];
  paMtkSensorStatus = new SAT_SENSOR_STATUS[sensor_size];
  paMtkReqInfo = new SAT_SENSOR_CONTROL_INFO[sensor_size];
  paMtkSensorCtrlRst = new SAT_SENSOR_CONTROL_RESULT[sensor_size];

  // ALGO exclusive_table all set to false in memset here
  memset(&initParam, 0, sizeof(SAT_INIT_PARAM_STRUCT_SENSOR_CONTROL));
  initParam.num_cameras = sensor_size;
  initParam.num_lowlightThreshold = 2;
  initParam.byPass_ZoomDivision = (mtkSatZoomStep > 0)? false : true;
  initParam.pSatParamsInDB = mpStaticInfo->satDbParam.get();

  // ALGO interface use exclusive table in static array
  // bool [MAX_NUM_CAMERAS][MAX_NUM_CAMERAS]
  // so need to be checked for future
  for (auto const &[sensorId1, exset] : mExclusiveTable) {
    MY_LOGF_IF(sensorId1 >= MAX_NUM_CAMERAS,
               "sensorId too much for MTKSAT(sensorId>=MAX_NUM_CAMERAS): %d",
               sensorId1);
    for (auto const &sensorId2 : exset) {
      MY_LOGF_IF(sensorId2 >= MAX_NUM_CAMERAS,
                 "sensorId too much for MTKSAT(sensorId>=MAX_NUM_CAMERAS): %d",
                 sensorId2);
      initParam.exclusive_table[sensorId1][sensorId2] = true;
    }
  }

  if (mLogLevel >= 3) {
    std::string logForExclusiveTable;
    for (int i = 0; i < MAX_NUM_CAMERAS; i++) {
      logForExclusiveTable = "MTKSat exclusive table:";
      logForExclusiveTable += "[" + std::to_string(i) + "]: ";
      for (int j = 0; j < MAX_NUM_CAMERAS; j++) {
        bool value = initParam.exclusive_table[i][j];
        logForExclusiveTable += std::to_string(value) + " ";
      }
      MY_LOGD("%s", logForExclusiveTable.c_str());
    }
  }

  auto setMRectToSatRect = [] (auto& target, auto& src) {
    target = {src.p.x, src.p.y, src.s.w, src.s.h};
  };

  // set initParam.sensorBasicInfo (DONE)
  {
    auto& sensorBasicInfo = initParam.sensorBasicInfo;
    sensorBasicInfo.nSensorId_size = sensor_size;
    sensorBasicInfo.isFixedPixelMargin = true;
    sensorBasicInfo.fFixedPixelMarginWeighting = 1.0f;
    sensorBasicInfo.isUpdatedSensorInfo = true;
    sensorBasicInfo.aSensorIdList = paMtkSensorList;
    sensorBasicInfo.aSensorInfo = paMtkSensorInfo;
    sensorBasicInfo.aMarginInfo = paMtkMarginInfo;
    sensorBasicInfo.fFrameRate = static_cast<int>(mFps);
    sensorBasicInfo.nMaxStreamingSensorNum = mDecisionMaxStreamingNum;
    MY_LOGD_IF(mLogLevel, "fps:%d, max streaming(%d)",
      sensorBasicInfo.fFrameRate, sensorBasicInfo.nMaxStreamingSensorNum);

    std::vector<int32_t> vSortedByBigFovSensorId = getAvailableSensorList();
    auto defaultSensorId = vSortedByBigFovSensorId[0];
    // start from biggest FOV: UW, W, T, UT
    sortSensorIdListByFov(vSortedByBigFovSensorId, false);
    std::vector<float> zoomRatioRank {0.6, 1.0, 2.0, 8.0};
    SensorMap<float> sensorRatioMap;
    SensorMap<int32_t> sensorNextZoomInMap;
    if (defaultSensorId == vSortedByBigFovSensorId[0]) {
      // there is no UW sensor
      zoomRatioRank.erase(zoomRatioRank.begin());
    }
    for (auto i = 0; i < vSortedByBigFovSensorId.size(); i++) {
      MY_LOGD("MTKSAT: sensorRatioMap id %d, ratio %.2f!!",
                             vSortedByBigFovSensorId[i], zoomRatioRank[i]);
      sensorRatioMap.emplace(vSortedByBigFovSensorId[i], zoomRatioRank[i]);
    }
    auto size = vSortedByBigFovSensorId.size();
    vSortedByBigFovSensorId.push_back(-1);
    for (auto i = 0; i < size; i++) {
      MY_LOGD("MTKSAT: sensorNextZoomInMap id %d, next %d!!",
              vSortedByBigFovSensorId[i], vSortedByBigFovSensorId[i+1]);
      sensorNextZoomInMap.emplace(vSortedByBigFovSensorId[i],
                                  vSortedByBigFovSensorId[i+1]);
    }

    auto idx = 0;
    for (auto sensorId : vSensorId) {
      auto sensorInfo = mvSensorControlInfo.at(sensorId);
      paMtkSensorList[idx] = sensorId;

      // setup SAT_INPUT_SENSOR_INFO
      paMtkSensorInfo[idx].sensorId = sensorId;
      paMtkSensorInfo[idx].fCameraNativeFov_H_InDegrees =
                             sensorInfo->fSensorFov_H;
      paMtkSensorInfo[idx].fCameraNativeFov_V_InDegrees =
                             sensorInfo->fSensorFov_V;
      paMtkSensorInfo[idx].fFocusLength = sensorInfo->mFocalLength;
      setMRectToSatRect(paMtkSensorInfo[idx].roiActiveArrayRegion,
                          sensorInfo->mActiveArrayRegion);

      if (sensorInfo->pInSensorZoomInfo &&
          sensorInfo->pInSensorZoomInfo->supportInSensorZoom) {
        MY_LOGD("MTKSAT: sensorid(%d) SAT_SENSOR_QUAD_CELL", idx);
        paMtkSensorInfo[idx].iInSensorZoomType = SAT_SENSOR_QUAD_CELL;
      } else {
        MY_LOGD("MTKSAT: sensorid(%d) SAT_SENSOR_SINGLE_CELL", idx);
        paMtkSensorInfo[idx].iInSensorZoomType = SAT_SENSOR_SINGLE_CELL;
      }

      paMtkSensorInfo[idx].zoomInTo_sensorId =
                             sensorNextZoomInMap[sensorId];
      paMtkSensorInfo[idx].appDefaultZoomRatio = sensorRatioMap[sensorId];

      paMtkSensorInfo[idx].calibratedZoomRatioSlope_H = -1.0f;
      paMtkSensorInfo[idx].calibratedZoomRatioBias_H  = -1.0f;
      paMtkSensorInfo[idx].calibratedZoomRatioSlope_V = -1.0f;
      paMtkSensorInfo[idx].calibratedZoomRatioBias_V  = -1.0f;

      // setup SAT_INPUT_MARGIN
      paMtkMarginInfo[idx].sensorId  = sensorId;
      paMtkMarginInfo[idx].eisMarginProportion  = 0.00f;
      paMtkMarginInfo[idx].satMarginProportion  = 0.12f;
      paMtkMarginInfo[idx].mcnrMarginProportion = 0.00f;
      MY_LOGD("MTKSAT: id %d, ratio %.2f, nextZoomId %d!!", sensorId
              , paMtkSensorInfo[idx].appDefaultZoomRatio
              , paMtkSensorInfo[idx].zoomInTo_sensorId);
      idx++;
    }
  }

  MY_LOGD("MTKSAT: SatInit++!!");
  mtkSatPtr->SatInit(&initParam);
  MY_LOGD("MTKSAT: SatInit--!!");

  for (auto idx = 0; idx < vSensorId.size(); idx++) {
    std::vector<float> vCaliZRatio;
    vCaliZRatio.push_back(paMtkSensorInfo[idx].calibratedZoomRatioSlope_H);
    vCaliZRatio.push_back(paMtkSensorInfo[idx].calibratedZoomRatioBias_H);
    vCaliZRatio.push_back(paMtkSensorInfo[idx].calibratedZoomRatioSlope_V);
    vCaliZRatio.push_back(paMtkSensorInfo[idx].calibratedZoomRatioBias_V);
    MY_LOGD("MTKSAT: id %d, H: %.2f/%.2f, V: %.2f/%.2f!!",
            paMtkSensorInfo[idx].sensorId,
            paMtkSensorInfo[idx].calibratedZoomRatioSlope_H,
            paMtkSensorInfo[idx].calibratedZoomRatioBias_H,
            paMtkSensorInfo[idx].calibratedZoomRatioSlope_V,
            paMtkSensorInfo[idx].calibratedZoomRatioBias_V);
    mvAlgoSatCalibratedZoomRatio.emplace(paMtkSensorInfo[idx].sensorId,
                                         std::move(vCaliZRatio));
  }

  SAT_GET_PROC_INFO_STRUCT_SENSOR_CONTROL getInfo;
  MY_LOGD("MTKSAT: SatFeatureCtrl(SAT_FEATURE_GET_PROC_INFO)++!!");
  mtkSatPtr->SatFeatureCtrl(SAT_FEATURE_GET_PROC_INFO, NULL, &getInfo);
  MY_LOGD("MTKSAT: SatFeatureCtrl(SAT_FEATURE_GET_PROC_INFO)--!!");

  // alloc working memory (DONE)
  SAT_SET_WORKING_BUFFER_STRUCT_SENSOR_CONTROL setBufInfo;
  if (pMtkWorkBuf) {
    free(pMtkWorkBuf);
    pMtkWorkBuf = nullptr;
  }
  pMtkWorkBuf = malloc(getInfo.ext_mem_size);
  if (!pMtkWorkBuf) {
    MY_LOGE("MTKSAT: alloc size 0x%x extMemStartAddr fail!!",
            getInfo.ext_mem_size);
  } else {
    setBufInfo.extMemSize = getInfo.ext_mem_size;
    setBufInfo.extMemStartAddr = pMtkWorkBuf;
  }

  MY_LOGD("MTKSAT: SatFeatureCtrl(SAT_FEATURE_SET_WORK_BUF_INFO)++!!");
  mtkSatPtr->SatFeatureCtrl(SAT_FEATURE_SET_WORK_BUF_INFO,
                              &setBufInfo, NULL);
  MY_LOGD("MTKSAT: SatFeatureCtrl(SAT_FEATURE_SET_WORK_BUF_INFO)--!!");
  MY_LOGD("MTKSAT: EisOn %d!!", mpStaticInfo->bIsEisOn);
  if (mpStaticInfo->bIsEisOn) {
    mcam::IImageBufferAllocator::ImgParam imgParam(
                    eImgFmt_WARP_2PLANE, MSize(33, 19),
                    mcam::eBUFFER_USAGE_SW_MASK);
    imgParam.strideAlignInByte = 8;
    eisWarpMap = mcam::IImageBufferAllocator::alloc(
                    "MtkSensorControlDecision",
                    "MtkSatEisCrop", imgParam);
    if (eisWarpMap.get() == 0) {
      MY_LOGE("NULL Buffer\n");
    }
    if (!eisWarpMap->lockBuf("MtkSatEisCrop",
          (mcam::eBUFFER_USAGE_HW_CAMERA_READ |
           mcam::eBUFFER_USAGE_SW_MASK))) {
      MY_LOGE("lock Buffer failed\n");
    }
  }
  MY_LOGD("MTKSAT: INIT--!!");
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::getPrePowerOnSensorList(
        std::vector<uint32_t>& vPowerOnSensorList) -> bool {
  MY_LOGD("no implement, supposed to power-on non-lagging sensors");
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::getPrePowerOffSensorList(
        std::vector<uint32_t>& vPowerOffSensorList) -> bool {
  MY_LOGD("no implement, no specially power off sensor");
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::initDecisionParams(
      SensorControlDecisionIn const& in) -> bool {
  // initial request time decision param from control metadata
  auto ret = getDefaultSensorControlParameters(in, mDecisionParam);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::adjustVSDoFRatio(
      SensorControlDecisionParams const& in,
      float& adjZoomRatio) -> bool {
  bool ratioChange = false;
  float cropRatio = 1.0 / adjZoomRatio;
  StereoSettingProvider::setPreviewCropRatio(cropRatio);
  const float baseCropRatio = StereoSettingProvider::getBasePreviewCropRatio();
  int32_t VSDoFopticalSet = 0;
  auto res = getVSDoFOpticalSet(in.pAppControl, VSDoFopticalSet);
  if (res && VSDoFopticalSet) {
    adjZoomRatio *= baseCropRatio;
    MY_LOGD_IF(mLogLevel >= 1,
              "ZoomRatio Shrink to(%f) with baseCropRatio(%f)",
              adjZoomRatio, baseCropRatio);
    ratioChange = true;
  }
  float fovCropRatio = 1.0f;
  fovCropRatio = StereoSettingProvider::getMain1FOVCropRatio(baseCropRatio);
  if (baseCropRatio > fovCropRatio) {
    fovCropRatio = (1 / fovCropRatio);
    adjZoomRatio *= fovCropRatio;
    MY_LOGD_IF(mLogLevel >= 1,
          "ZoomRatio multiply to(%f) with FOVZoomRatio(%f)",
          adjZoomRatio, fovCropRatio);
    ratioChange = true;
  }
  return ratioChange;
}

/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::doDecision(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out) -> bool {
  // initial request time decision param from control metadata
  if (!initDecisionParams(in)) {
    MY_LOGE("SensorControlDecisionParams init failed.");
  }

  // check invalid sensor number
  auto sensorCount = mDecisionParam.vSensorIdList.size();
  if (sensorCount < 1) {
    MY_LOGE("Not support sensorCount(%zu)", sensorCount);
    return false;
  }

  auto featureMode = mpStaticInfo->featureMode;
  if (featureMode == MTK_MULTI_CAM_FEATURE_MODE_ZOOM ||
      featureMode == MTK_MULTI_CAM_FEATURE_MODE_VSDOF) {
    doSensorControlZoom(in, out);
  } else {
    // false trigger assert
    CAM_ULOGM_ASSERT(false, "not support mode(%" PRIu32 ")", featureMode);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto MtkSensorControlDecision::uninit() -> bool {
  return true;
}
};  // namespace decision
};  // namespace sensorcontrol
};  // namespace NSCam
