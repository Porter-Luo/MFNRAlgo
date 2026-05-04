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
#define LOG_TAG "mtkcam-SensorControlDecisionBase"
//
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/thirdparty/core/sensorcontroldecision/SensorControlDecisionBase.h>
#include <mtkcam-interfaces/feature/zoomoverride/IZoomOverrideMgr.h>
//
#include <algorithm>
#include <utility>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <unordered_set>
//
CAM_ULOG_DECLARE_MODULE_ID(MOD_THIRDPARTY_CORE);

#define ClassName SensorControlDecisionBase
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGDC(fmt, arg...) CAM_ULOGM_DECKEY("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) \
  CAM_ULOGM_ASSERT(0, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(c, ...) do { if (c) { MY_LOGV(__VA_ARGS__); } } while (0)
#define MY_LOGD_IF(c, ...) do { if (c) { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGDC_IF(c, ...) do { if (c) { MY_LOGDC(__VA_ARGS__); } } while (0)
#define MY_LOGI_IF(c, ...) do { if (c) { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(c, ...) do { if (c) { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(c, ...) do { if (c) { MY_LOGE(__VA_ARGS__); } } while (0)
#define MY_LOGA_IF(c, ...) do { if (c) { MY_LOGA(__VA_ARGS__); } } while (0)
#define MY_LOGF_IF(c, ...) do { if (c) { MY_LOGF(__VA_ARGS__); } } while (0)

//
#define CHECK_NOT_NULLPTR(_x_, _errmsg_)    \
  do {                                      \
    if (_x_ == nullptr) {                   \
      MY_LOGE("%s", _errmsg_);              \
      return -1;                            \
    }                                       \
  } while (0);

#define CHECK_OK(_x_, _errmsg_)             \
  do {                                      \
    auto result = _x_;                      \
    if (result != 0) {                      \
      MY_LOGE("%s", _errmsg_);              \
      return result;                        \
    }                                       \
  } while (0);

using NSCam::Feature::IZoomOverrideMgr;
using NSCam::Feature::ZoomOverrideSensorInfoConfig;
using NSCam::Feature::ZoomOverrideSensorInfo;
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
namespace decision {
/******************************************************************************
 *
 ******************************************************************************/
ClassName::ClassName(const CreationInfo& creationInfo)
    : mpStaticInfo(std::make_shared<CreationInfo>(creationInfo)) {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.sensorcontroldecision", 0);
  MY_LOGD_IF(mLogLevel, "mLogLevel(%d)", mLogLevel);
  mpCameraInfoHelper =
    std::make_shared<CameraInfoHelper>(mpStaticInfo->cameraInfoMap);
}
/******************************************************************************
 *
 ******************************************************************************/
bool ClassName::prepareStaticInfo() {
  auto vSensorId = getSensorIdList();
  for (auto sensorId : vSensorId) {
    SensorControlInfo sensorInfo;
    mpCameraInfoHelper->getSensorActiveArray(sensorId,
                                             sensorInfo.mActiveArrayRegion);
    mpCameraInfoHelper->getSensorPhysicalSize(sensorId,
                                              sensorInfo.mPhysicalSize);
    mpCameraInfoHelper->getSensorPixelArraySize(sensorId,
                                                sensorInfo.mPixelArraySize);
    mpCameraInfoHelper->getFocalLength(sensorId,
                                       sensorInfo.mFocalLength);
    mpCameraInfoHelper->getSensorFov(sensorId,
                                     sensorInfo.fSensorFov_H,
                                     sensorInfo.fSensorFov_V);
    mpCameraInfoHelper->getSensorFacing(sensorId,
                                        sensorInfo.mSensorFacing);

    auto pInfo = std::make_shared<SensorControlInfo>(std::move(sensorInfo));
    mvSensorControlInfo.emplace(sensorId, pInfo);
  }

  // dump creationInfo
  MY_LOGD_IF(mLogLevel >= 1,
          "dump:\n"
          " masterSensorId:(%d)\n"
          " slaveSensorIds:(%lu)\n"
          " configureStreamingSensorCount:(%d)\n"
          " maxStreamingSensorCount:(%d)\n"
          , mpStaticInfo->masterSensorId
          , mpStaticInfo->slaveSensorIds.size()
          , mpStaticInfo->configureStreamingSensorCount
          , mpStaticInfo->maxStreamingSensorCount);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getDefaultSensorControlParameters(
      SensorControlDecisionIn const& in,
      SensorControlDecisionParams& paramOut) -> bool {
  if (!in.globalSetting) {
    MY_LOGE("GlobalSetting is null");
    return false;
  }
  paramOut.mRequestNo = in.requestNo;
  paramOut.pAppControl = in.globalSetting;
  paramOut.vPhysicalSetting = in.vPhysicalSetting;
  paramOut.vSensorIdList = getSensorIdList();
  paramOut.vInfo = mvSensorControlInfo;
  paramOut.captureIntent = in.captureIntent;
  paramOut.recordState = in.recordState;


  // getAppZoomRatio(in.globalSetting, paramOut.mZoomRatio);
  getHalZoomRatio(in.globalSetting, paramOut.mZoomRatio);

  getScalerCropRegion(in.globalSetting, paramOut.mrCropRegion);
  getAfRegion(in.globalSetting, paramOut.mrAfRegion);
  getAeRegion(in.globalSetting, paramOut.mrAeRegion);
  getAwbRegion(in.globalSetting, paramOut.mrAwbRegion);
  getISOValue(in.globalSetting, paramOut.mISO);
  getEVValue(in.globalSetting, paramOut.mEV);
  getFocalLength(in.globalSetting, paramOut.mFocalLength);
  getFocusDistance(in.globalSetting, paramOut.mFocusDistance);
  getAvailableFocalLength(in.globalSetting, paramOut.mAvailableFocalLength);
  getAppStreamingHint(in.globalSetting, paramOut.mStreamingHint);

  ZoomOverrideSensorInfoConfig zoomCfg;
  auto pZoomOverrideMgr = IZoomOverrideMgr::getInstance();

  if (pZoomOverrideMgr) {
    for (auto [sensorId, pInfo] : mvSensorControlInfo) {
      auto pZoomInfo = std::make_shared<ZoomOverrideSensorInfo>();
      pZoomInfo->fSensorFov_H = pInfo->fSensorFov_H;
      pZoomInfo->fSensorFov_V = pInfo->fSensorFov_V;
      pZoomInfo->mP1MainYUVSize = pInfo->mP1MainYUVSize;
      pZoomInfo->mActiveArrayRegion = pInfo->mActiveArrayRegion;
      zoomCfg.vInfo.emplace(sensorId, pZoomInfo);
    }
    zoomCfg.vSensorIdList = getSensorIdList();
    pZoomOverrideMgr->configSensorInfo(zoomCfg);
  }
  MY_LOGD_IF(mLogLevel > 3, "%s", toString(paramOut).c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool ClassName::isSensorAlreadyPowerOn(
      std::vector<uint32_t> const& poweredOnSensorList,
      uint32_t targetSensorId) {
  for (auto const& id : poweredOnSensorList) {
    if (id == targetSensorId) {
      return true;
    } else {
      continue;
    }
  }
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::isContainSensor(uint32_t sensorId,
                                std::vector<uint32_t> const& vec) -> bool {
  auto iter = std::find(vec.begin(), vec.end(), sensorId);
  return (iter != vec.end()) ? true : false;
};

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::decideNeedPowerOnSensors(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut& out,
      bool forceAll) -> bool {
  MY_LOGD_IF(mLogLevel >= 2, "use base implement.");
  const auto& vSensorIds = getSensorIdList();
  if (in.vPoweredOnSensorIds.size() == vSensorIds.size()) {
    out.vNeedPowerOnSensorIds.clear();
    MY_LOGD_IF(mLogLevel >= 2, "all sensors are powered on.");
  } else {
    // at least streaming, but not powered-on sensor must power-on
    MY_LOGD_IF(mLogLevel >= 2, "check streaming sensors power-on state.");
    for (auto const& [sensorId, pResult] : out.vResult) {
      if (pResult->iSensorControl == SensorStatus::E_STREAMING &&
          !isSensorAlreadyPowerOn(in.vPoweredOnSensorIds, sensorId)) {
        out.vNeedPowerOnSensorIds.push_back(sensorId);
      }
    }
  }

  // dump
  for (auto const& id : out.vNeedPowerOnSensorIds) {
    MY_LOGD_IF(mLogLevel >= 2, "NeedPowerOnSensorIds: cam%d", id);
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::dumpDecision(
      SensorControlDecisionIn const& in,
      SensorControlDecisionOut const& out,
      bool needDump) -> bool {
  std::ostringstream oss;
  oss << "[R" << in.requestNo << "]: ";
  for (auto const& [id, res] : out.vResult) {
    oss << "[" << id << "]";
    if (res->isMaster) {
      oss << "(master)";
    }
    oss << "(" << getSensorStatusName(res->iSensorControl) << ") ";
  }
  MY_LOGDC_IF(mLogLevel || needDump, "%s", oss.str().c_str());
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::setP1MainYUVSize(uint32_t sensorId, MSize size) -> bool {
  auto iter = mvSensorControlInfo.find(sensorId);
  if (iter != mvSensorControlInfo.end()) {
    iter->second->mP1MainYUVSize = size;
    MY_LOGD_IF(mLogLevel >= 2, "size=%dx%d", size.w, size.h);
    return true;
  } else {
    MY_LOGD_IF(mLogLevel >= 2, "no mP1MainYUVSize, skip");
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::isRecordingMode() -> bool {
  return mpStaticInfo->hasVideoConsumer;
}


/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::isSupportRecordSize(
      int32_t const sensorId) -> bool {
  if (vRecordSizeSupport.empty()) {
    MY_LOGW_IF(mLogLevel >= 1, "empty vRecordSizeSupport, skip check");
    return true;
  } else {
    auto iter = vRecordSizeSupport.find(sensorId);
    if (iter != vRecordSizeSupport.end()) {
      MY_LOGD_IF(mLogLevel >= 1,
                "cam(%d) video support(%d)", sensorId, iter->second);
      return iter->second;
    } else {
      MY_LOGD_IF(mLogLevel >= 1, "cam(%d) video support(%d)", sensorId, false);
      return false;
    }
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::isSeamlessSupportedSensor(
      uint32_t const sensorId) -> bool {
  return mpStaticInfo->vSeamlessSupportedSensorIds.count(sensorId);
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getLaggingConfigureResult(
  int32_t& masterId,
  SensorMap<bool>& result) -> bool {
  // No UW for 3rd apps so far, so sort the list as (T, W, UW)
  // to let UW as lagging.
  auto slaveSensorList = mpStaticInfo->slaveSensorIds;
  if (!sortSensorIdListByFov(slaveSensorList)) {
    MY_LOGW("Sort by fov failed");
  }
  {
    auto sensorIds = getSensorIdList();
    for (auto const&id : sensorIds) {
      result.emplace(id, true);
    }
  }
  if (mpStaticInfo.get() && mpStaticInfo->slaveSensorIds.size() == 0) {
    // single cam no need to check lagging
    MY_LOGD("skip lagging check, size(%zu)",
              mpStaticInfo->slaveSensorIds.size());
    masterId = mpStaticInfo->masterSensorId;
    result[masterId] = false;
    return true;
  } else if (mpStaticInfo.get() && mpStaticInfo->slaveSensorIds.size() == 1 &&
      mpStaticInfo->featureMode == MTK_MULTI_CAM_FEATURE_MODE_VSDOF) {
    // vsdof mode return no need lagging config directly.
    masterId = mpStaticInfo->masterSensorId;
    result[mpStaticInfo->masterSensorId] = false;
    result[mpStaticInfo->slaveSensorIds[0]] = false;
  } else if (mpStaticInfo.get()) {
    // multicam case.
    // If configureSetting constains app crop region, it will base on crop
    // region to decide lagging configure result.
    MRect cropRegion;
    bool hasCropRegion = false;
    auto entry = mpStaticInfo->configureSetting->entryFor(
        MTK_MULTI_CAM_CONFIG_SCALER_CROP_REGION);
    // left, top, right, bottom
    if (entry.count() == 4) {
      cropRegion.p.x = entry.itemAt(0, Type2Type<MINT32>());
      cropRegion.p.y = entry.itemAt(1, Type2Type<MINT32>());
      cropRegion.s.w = entry.itemAt(2, Type2Type<MINT32>()) - cropRegion.p.x;
      cropRegion.s.h = entry.itemAt(3, Type2Type<MINT32>()) - cropRegion.p.y;
      hasCropRegion = true;
    }

    if (hasCropRegion) {
      getLaggingConfigureResult(cropRegion, masterId, result);
    } else {  // initial result
      // default implement.
      auto lessSensorCount = mpStaticInfo->configureStreamingSensorCount - 1;
      auto maxStreamingCount = mpStaticInfo->maxStreamingSensorCount - 1;
      result[mpStaticInfo->masterSensorId] = false;
      // use default masterId
      masterId = mpStaticInfo->masterSensorId;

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
            } else {
              result[sensorId] = false;
              maxStreamingCount--;
            }
          }
        }
      } else {
        for (const auto sensorId : slaveSensorList) {
          if (lessSensorCount > 0 && maxStreamingCount > 0) {
            // If current sensor no need to lagging configuration.
            // It must less sensor count > 0 and max streaming count > 0.
            if (isRecordingMode() && !isSupportRecordSize(sensorId)) {
              // sensor with with non-supported size should lagging
              MY_LOGD("cam%d: cannot output record size", sensorId);
            } else {
              result[sensorId] = false;
              lessSensorCount--;
              maxStreamingCount--;
            }
          }
        }
      }
    }
    // 3rd party logical multicam: force UW to be non-lagging
    if (mpStaticInfo->b3rdLogicalMulticam &&
        !mpStaticInfo->b3rdPhysicalMulticam) {
      result[slaveSensorList.back()] = false;
    }
  } else {
    MY_LOGE("mpStaticInfo is nullptr");
    return false;
  }
  MY_LOGD_IF(mLogLevel, "default masterId: %d", masterId);
  // dump lagging result
  for (auto const& item : result) {
    MY_LOGD_IF(mLogLevel, "sensor: %d, lagging: %d", item.first, item.second);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getLaggingConfigureResult(
        MRect const& cropRegion __unused,
        int32_t& masterId __unused,
        SensorMap<bool>& result __unused) -> bool {
  MY_LOGW("no implement");
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getPrePowerOnSensorList(
        std::vector<uint32_t>& vPowerOnSensorList) -> bool {
  MY_LOGD("no implement, supposed to poweron non-lagging sensors");
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getPrePowerOffSensorList(
        std::vector<uint32_t>& vPowerOffSensorList) -> bool {
  MY_LOGD("no implement, no specially power off sensor");
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getExclusiveTable(
    SensorMap<std::unordered_set<SensorId_T>> &exclusiveTable) -> bool {
  mExclusiveTable = exclusiveTable;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getCalibratedZoomRatioResult(
        SensorMap<std::vector<float>>& vCalibratedZoomRatio) -> bool {
  vCalibratedZoomRatio = mvAlgoSatCalibratedZoomRatio;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getSensorIdList() -> std::vector<int32_t> {
  auto vSensorId = mpStaticInfo->slaveSensorIds;
  vSensorId.insert(vSensorId.begin(), mpStaticInfo->masterSensorId);
  MY_LOGD_IF(
    mLogLevel >= 1, "(%s)",
    convertVectorToString<int32_t>(vSensorId, ",").c_str());
  return std::move(vSensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
bool ClassName::sortSensorIdListByFov(std::vector<int32_t>& vSensorId,
                                      bool isAscending) {
  // check valid input sensors
  for (auto id : vSensorId) {
    auto iter = mvSensorControlInfo.find(id);
    if (iter == mvSensorControlInfo.end() ||
        iter->second->fSensorFov_H <= .0f) {
      MY_LOGE("Failed sorting due to invalid FOV of cam%d.", id);
      return false;
    }
  }

  auto compareFovFunc = [&](int id_a, int id_b) -> bool {
      auto fov_a = mvSensorControlInfo.at(id_a)->fSensorFov_H;
      auto fov_b = mvSensorControlInfo.at(id_b)->fSensorFov_H;
      return isAscending ? (fov_a < fov_b) : (fov_a > fov_b);
    };

  std::sort(vSensorId.begin(), vSensorId.end(), compareFovFunc);
  MY_LOGD_IF(
    mLogLevel >= 1, "sort fov=(%s) isAscending=%d",
    convertVectorToString<int32_t>(vSensorId, ",").c_str(), isAscending);

  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getScalerCropRegion(IMetadata const* metadata,
                                    MRect& cropRegion) -> bool {
  if (!IMetadata::getEntry<MRect>(
        metadata, MTK_SCALER_CROP_REGION, cropRegion)) {
    MY_LOGE("No MTK_SCALER_CROP_REGION");
    return false;
  } else {
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::get3ARegion(IMetadata const* metadata,
                            IMetadata::Tag_t tag, std::string tagname,
                            std::vector<MINT32>& regionList) -> bool {
  //
  IMetadata::IEntry entry = metadata->entryFor(tag);
  if (entry.isEmpty()) {
    MY_LOGD("empty %s", tagname.c_str());
    return false;
  } else {
    regionList.clear();
    int32_t numRgns = entry.count() / 5;
    for (size_t i = 0; i < numRgns; i++) {
      int32_t left   = entry.itemAt(i * 5 + 0, Type2Type<MINT32>());
      int32_t top    = entry.itemAt(i * 5 + 1, Type2Type<MINT32>());
      int32_t right  = entry.itemAt(i * 5 + 2, Type2Type<MINT32>());
      int32_t bottom = entry.itemAt(i * 5 + 3, Type2Type<MINT32>());
      int32_t weight = entry.itemAt(i * 5 + 4, Type2Type<MINT32>());
      int32_t width  = right - left;
      int32_t height = bottom - top;

      regionList.push_back(left);
      regionList.push_back(top);
      regionList.push_back(right);
      regionList.push_back(bottom);
      regionList.push_back(weight);

      // valid roi
      if (width != 0 && height != 0 && weight != 0) {
        MY_LOGD("%s=(%d/%d/%d/%d/%d)",
                tagname.c_str(), left, top, right, bottom, weight);
      }
    }
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::is3ARoiAllZeros(
        std::vector<MINT32> const& v3ARoiList) -> bool {
  bool zeros = std::all_of(v3ARoiList.begin(),
                           v3ARoiList.end(), [](int i) { return i == 0; });
  return zeros;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getAfRegion(IMetadata const* metadata,
                            std::vector<MINT32>& afRegion) -> bool {
  return get3ARegion(metadata, MTK_CONTROL_AF_REGIONS, "CONTROL_AF_REGIONS",
                     afRegion);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getAeRegion(IMetadata const* metadata,
                            std::vector<MINT32>& aeRegion) -> bool {
  return get3ARegion(metadata, MTK_CONTROL_AE_REGIONS, "CONTROL_AE_REGIONS",
                     aeRegion);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getAwbRegion(IMetadata const* metadata,
                             std::vector<MINT32>& awbRegion) -> bool {
  return get3ARegion(metadata, MTK_CONTROL_AWB_REGIONS, "CONTROL_AWB_REGIONS",
                     awbRegion);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getISOValue(IMetadata const* metadata,
                            int32_t& ISO) -> bool {
  if (!IMetadata::getEntry<MINT32>(
        metadata, MTK_SENSOR_SENSITIVITY, ISO)) {
    MY_LOGD("No MTK_SENSOR_SENSITIVITY");
    return false;
  } else {
    return true;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getEVValue(IMetadata const* metadata,
                           int32_t& EV) -> bool {
  if (!IMetadata::getEntry<MINT32>(
        metadata, MTK_CONTROL_AE_EXPOSURE_COMPENSATION, EV)) {
    MY_LOGD("No MTK_CONTROL_AE_EXPOSURE_COMPENSATION");
    return false;
  } else {
    return true;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getAppZoomRatio(IMetadata const* metadata,
                                float& zoomRatio) -> bool {
  if (!IMetadata::getEntry<MFLOAT>(
        metadata, MTK_CONTROL_ZOOM_RATIO, zoomRatio)) {
    MY_LOGE("No MTK_CONTROL_ZOOM_RATIO");
    return false;
  } else {
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getHalZoomRatio(IMetadata const* metadata,
                                float& zoomRatio) -> bool {
  bool valid = true;
  if (!IMetadata::getEntry<MFLOAT>(
        metadata, MTK_CONTROL_HAL_ZOOM_RATIO, zoomRatio)) {
    MY_LOGE("No MTK_CONTROL_HAL_ZOOM_RATIO");
    valid = false;
  }
  CAM_ULOGM_ASSERT(zoomRatio > 0.0 && valid,
    "Invalid zoom ratio=%f (MTK_CONTROL_HAL_ZOOM_RATIO)", zoomRatio);
  return valid;
}

/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getVSDoFOpticalSet(IMetadata const* metadata,
                             int32_t& opticalSet) -> bool {
  if (IMetadata::getEntry<MINT32>(metadata,
        MTK_VSDOF_FEATURE_OPTICAL_ZOOM_SET, opticalSet)) {
    MY_LOGD_IF(mLogLevel >= 1, "opticalSet(%d)", opticalSet);
    return true;
  } else {
    MY_LOGD_IF(mLogLevel >= 1, "No opticalSet");
    return false;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getFocalLength(IMetadata const* metadata,
                               float& focalLength) -> bool {
  if (!IMetadata::getEntry<MFLOAT>(
        metadata, MTK_LENS_FOCAL_LENGTH, focalLength)) {
    MY_LOGD("No MTK_LENS_FOCAL_LENGTH");
    return false;
  } else {
    return true;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getFocusDistance(IMetadata const* metadata,
                               float& focusDistance) -> bool {
  if (!IMetadata::getEntry<MFLOAT>(
        metadata, MTK_LENS_FOCUS_DISTANCE, focusDistance)) {
    MY_LOGD("No MTK_LENS_FOCUS_DISTANCE");
    return false;
  } else {
    return true;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getAvailableFocalLength(
      IMetadata const* metadata,
      std::vector<float>& availableFocalLength) -> bool {
  auto entry = metadata->entryFor(MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS);
  if (!entry.isEmpty()) {
    for (int i = 0; i < entry.count(); i++) {
      availableFocalLength.push_back(entry.itemAt(i, Type2Type<MFLOAT>()));
    }
    return true;
  } else {
    MY_LOGD_IF(mLogLevel >= 1, "No MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS");
    return false;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ClassName::getAppStreamingHint(IMetadata const* metadata,
                                 int32_t& hint) -> bool {
  hint = 0;
  if (mLogLevel >= 1) {
      hint = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.sensorcontroldecision.2streaming", -1);
      if (hint >= 0) {
        MY_LOGD("force 2streaming(%d)", hint);
        return true;
      } else {
        // bypass cmd, check metadata
        hint = 0;
      }
  }
  if (!IMetadata::getEntry<MINT32>(
        metadata, MTK_MULTI_CAM_MTK_SAT_ENABLE_TWO_STREAMING, hint)) {
    MY_LOGD_IF(mLogLevel >= 1,
               "No MTK_MULTI_CAM_MTK_SAT_ENABLE_TWO_STREAMING");
    return false;
  } else {
    MY_LOGD_IF(hint >= 1,
             "get MTK_MULTI_CAM_MTK_SAT_ENABLE_TWO_STREAMING hint (%d)", hint);
    return true;
  }
}
/******************************************************************************
 * return positive degree
 ******************************************************************************/
float ClassName::radiansToDegree(float radians) {
  radians = fmod(radians, 2.0f * M_PI);
  if (radians < 0.0f) {
    radians += 2.0f * M_PI;
  }
  return radians * 180.0f / M_PI;
}
/******************************************************************************
 * return positive radians
 ******************************************************************************/
float ClassName::degreeToRadians(float degree) {
  degree = fmod(degree, 360.0f);
  if (degree < 0.0f) {
    degree += 360.0f;
  }
  return degree * M_PI / 180.0f;
}
/******************************************************************************
 *
 ******************************************************************************/
float ClassName::degreeRatio(float degree1, float degree2) {
  // return Ratio of degree, e.g. 50deg/60deg->0.8076
  return tan(degreeToRadians(degree1 / 2.0f)) /
         tan(degreeToRadians(degree2 / 2.0f));
}
/******************************************************************************
 *
 ******************************************************************************/
CameraInfoHelper::CameraInfoHelper(CameraInfoMapT cameraInfoMap)
    : mCameraInfoMap(cameraInfoMap) {}
/******************************************************************************
 *
 ******************************************************************************/
bool CameraInfoHelper::getSensorPhysicalSize(
      int32_t sensorId,
      MSizeF& physicalSize) {
  auto iter = mCameraInfoMap.find(sensorId);
  if (iter != mCameraInfoMap.end()) {
    auto& cameraInfo = iter->second;
    physicalSize = MSizeF(cameraInfo.sensorPhysicalSize[0],
                      cameraInfo.sensorPhysicalSize[1]);
    return true;
  } else {
    MY_LOGE("Invalid sensorId(%d)", sensorId);
    return false;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
bool CameraInfoHelper::getSensorActiveArray(int32_t sensorId,
                                            MRect& activeArray) {
  auto iter = mCameraInfoMap.find(sensorId);
  if (iter != mCameraInfoMap.end()) {
    auto& cameraInfo = iter->second;
    activeArray = MRect(
        MPoint(cameraInfo.activeArray[0], cameraInfo.activeArray[1]),
        MSize(cameraInfo.activeArray[2], cameraInfo.activeArray[3]));
    return true;
  } else {
    MY_LOGE("Invalid sensorId(%d)", sensorId);
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool CameraInfoHelper::getSensorPixelArraySize(int32_t sensorId,
                                               MSize& pixelArraySize) {
  auto iter = mCameraInfoMap.find(sensorId);
  if (iter != mCameraInfoMap.end()) {
    auto& cameraInfo = iter->second;
    pixelArraySize = MSize(cameraInfo.sensorPixelArraySize[0],
                           cameraInfo.sensorPixelArraySize[1]);
    return true;
  } else {
    MY_LOGE("Invalid sensorId(%d)", sensorId);
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool CameraInfoHelper::getFocalLength(int32_t sensorId, float& focalLength) {
  auto iter = mCameraInfoMap.find(sensorId);
  if (iter != mCameraInfoMap.end()) {
    auto& cameraInfo = iter->second;
    focalLength = cameraInfo.focalLength;
    return true;
  } else {
    MY_LOGE("Invalid sensorId(%d)", sensorId);
    return false;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
bool CameraInfoHelper::getSensorFov(int32_t sensorId,
                                    float& fov_h, float& fov_v) {
  auto iter = mCameraInfoMap.find(sensorId);
  if (iter != mCameraInfoMap.end()) {
    auto& cameraInfo = iter->second;
    auto focalLength = cameraInfo.focalLength;
    float fPhysicalSize_h = cameraInfo.sensorPhysicalSize[0];
    float fPhysicalSize_v = cameraInfo.sensorPhysicalSize[1];

    // compute fov
    fov_h = (2.0) * atan(fPhysicalSize_h/((2.0) * focalLength)) * 180 / M_PI;
    fov_v = (2.0) * atan(fPhysicalSize_v/((2.0) * focalLength)) * 180 / M_PI;
    return true;
  } else {
    MY_LOGE("Invalid sensorId(%d)", sensorId);
    return false;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
bool CameraInfoHelper::getSensorFacing(int32_t sensorId,
                                       uint8_t& sensorFacing) {
  auto iter = mCameraInfoMap.find(sensorId);
  if (iter != mCameraInfoMap.end()) {
    auto& cameraInfo = iter->second;
    sensorFacing = cameraInfo.sensorFacing;
    return true;
  } else {
    MY_LOGE("Invalid sensorId(%d)", sensorId);
    return false;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
};  // namespace decision
};  // namespace sensorcontrol
};  // namespace NSCam
