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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "mtkcam-SensorControlBehavior"

#include "feature/sensorcontrol/SensorControlBehaviorManager.h"
//
#include <algorithm>
#include <utility>
#include <memory>
#include <numeric>
#include <vector>
#include <set>
#include <cmath>

#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h"
#include "mtkcam-interfaces/hw/camsys/P1_dma.h"
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/sensorcontrol/ISyncFovMgr.h"
#include "mtkcam-android/utils/LogicalCam/IHalLogicalDeviceList.h"
#include "mtkcam-interfaces/feature/zoomoverride/IZoomOverrideMgr.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_DEVICE);

/******************************************************************************
 *
 ******************************************************************************/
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
#define CHECK_NOT_NULLPTR(_x_, _errmsg_) \
  do {                                   \
    if (_x_ == nullptr) {                \
      MY_LOGE("%s", _errmsg_);           \
      return -1;                         \
    }                                    \
  } while (0);

#define CHECK_OK(_x_, _errmsg_)          \
  do {                                   \
    auto result = _x_;                   \
    if (result != 0) {                   \
      MY_LOGE("%s", _errmsg_);           \
      return result;                     \
    }                                    \
  } while (0);

using NSCam::camsys::p1dma::YUV_R1;
using NSCam::camsys::p1dma::YUV_R3;

using NSCam::Feature::IZoomOverrideMgr;
using NSCam::Feature::ZoomOverrideSensorBehaviorInfoConfig;
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
/******************************************************************************
 *
 ******************************************************************************/
SensorControlBehaviorManager::SensorControlBehaviorManager(
  const SensorControlBehaviorManager::CreationInfo& creationInfo) :
  mStaticInfo(std::make_shared<SensorControlBehaviorManager::CreationInfo>(
    creationInfo)) {
  // create behavior.
  {
    // sync3a behavior
    Sync3ABehavior::CreationInfo _creationInfo {
      .logLevel = mStaticInfo->logLevel,
      .vSensorId = mStaticInfo->vSensorId,
      .isPIPEnable = mStaticInfo->isPIPEnable
    };
    mvBehaviorList.insert(
                    {BEHAVIOR::Sync3A,
                    std::make_shared<Sync3ABehavior>(_creationInfo)});
  }
  {
    FrameSyncBehavior::CreationInfo _creationInfo {
      .logLevel = mStaticInfo->logLevel,
    };
    mvBehaviorList.insert(
                    {BEHAVIOR::FrameSync,
                    std::make_shared<FrameSyncBehavior>(_creationInfo)});
  }
  {
    SensorCropBehavior::CreationInfo _creationInfo {
      .logLevel = mStaticInfo->logLevel,
      .vSensorId = mStaticInfo->vSensorId,
      .vSensorMode = mStaticInfo->vSensorMode,
      .vPhysicalMainYuvSize = mStaticInfo->vPhysicalMainYuvSize,
      .vCameraInfos = mStaticInfo->vCameraInfos
    };
    mvBehaviorList.insert(
                    {BEHAVIOR::SensorCrop,
                    std::make_shared<SensorCropBehavior>(_creationInfo)});
  }
}

/******************************************************************************
 *
 ******************************************************************************/
SensorControlBehaviorManager::~SensorControlBehaviorManager() {}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControlBehaviorManager::update(
  std::shared_ptr<SensorControlInfo> pSensorControlInfo,
  std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
  Request const& userData) -> bool {
  bool result = true;
  for (auto&& item : mvBehaviorList) {
    auto pBehavior = item.second;
    if (pBehavior != nullptr) {
      result &= pBehavior->update(
                                  pSensorControlInfo,
                                  pPhysicalCropControlInfo,
                                  userData);
    }
  }
  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
Sync3ABehavior::Sync3ABehavior(
  const Sync3ABehavior::CreationInfo& creationInfo) : mStaticInfo(
    std::make_shared<Sync3ABehavior::CreationInfo>(creationInfo)) {
  for (auto idx : mStaticInfo->vSensorId) {
    bool isAF = StereoSettingProvider::isSensorAF(idx);
    mvSensorSupportAfList.emplace(idx, isAF);
    MY_LOGD("sensorId(%d) supportAf(%d)", idx, isAF);
  }
  mbEnablePIPMode = mStaticInfo->isPIPEnable;
  MY_LOGD("mbEnablePIPMode(%d)", mbEnablePIPMode);
}

/******************************************************************************
 *
 ******************************************************************************/
auto Sync3ABehavior::update(
  std::shared_ptr<SensorControlInfo> pSensorControlInfo,
  std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo __unused,
  SensorControlBehaviorManager::Request const& userData) -> bool {
  auto& sync2AMap = pSensorControlInfo->sync2AMap;
  auto parsedResult = userData.parsedResult;
  // for single cam, no need to sync2a
  if (parsedResult->vStreamingSensorIdList.size() < 2) {
      pSensorControlInfo->sync2AMap = std::move(sync2AMap);
      pSensorControlInfo->needSyncAf = false;
      MY_LOGD_IF(mStaticInfo->logLevel >= 2, "sync3a: single streaming");
      return true;
  }

  auto checkSensorInList = [](uint32_t sensorId,
                              std::vector<uint32_t> const& sensorList) -> bool {
    auto it = std::find(sensorList.begin(), sensorList.end(), sensorId);
    return (it != sensorList.end()) ? true : false;
  };

  auto getSync2AMode = []() {
    auto val = mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_OFF;
    if (StereoSettingProvider::get3ASyncMode() == E_3A_SYNC_MODE_SYNC) {
      val = mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_SYNC;
    } else if (StereoSettingProvider::get3ASyncMode() ==
                E_3A_SYNC_MODE_ALIGNMENT) {
      val = mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_ALIGN;
    }
    return val;
  };

  auto getSync2AModeName = [](auto mode) -> std::string {
    return (mode == mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_SYNC) ? "SYNC"
         : (mode == mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_ALIGN) ? "ALIGN"
         : (mode == mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_OFF) ? "OFF"
         : "UNKNOWN(OFF)";
  };

  // sync2a control
  // 1. 2 (or more) real streaming sensors -> set sync as default for all
  // 2. gotostandby or need offline sensor -> set off (avoid 3a stuck)

  auto defaultSync2AMode = getSync2AMode();

  // pip mode may do cross-devices sync3a, force alignment mode
  if (mbEnablePIPMode) {
    MY_LOGD("pip: sync3a align mode");
    defaultSync2AMode = mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_ALIGN;
  }

  // for sensors which needs to do sync2a
  std::vector<uint32_t> needStreamingList;

  // for sensors which sync2a must be off
  // or 3a sync may cause stuck, ex, stream off, gotostandby
  std::vector<uint32_t> needDisableSync2AList;

  std::vector<uint32_t> needAlignInSync2AList;

  // separate into 2 sensor list
  for (auto sensorId : parsedResult->vStreamingSensorIdList) {
    if (checkSensorInList(sensorId, parsedResult->vGotoStandbySensorIdList) ||
        checkSensorInList(sensorId, parsedResult->vNeedOfflineSensorList)) {
      needDisableSync2AList.push_back(sensorId);
    } else if (checkSensorInList(sensorId, parsedResult->vLowFpsSensorIdList)) {
      needAlignInSync2AList.push_back(sensorId);
    } else {
      needStreamingList.push_back(sensorId);
    }
  }

  CAM_ULOGM_ASSERT(needStreamingList.size() != 0, "No streaming sensor");

  if (needStreamingList.size() < 2) {
    auto sensorId = needStreamingList[0];
    if (parsedResult->vLowFpsSensorIdList.size() > 0) {
      sync2AMap[sensorId] = mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_ALIGN;
      MY_LOGD_IF(getLoglevel(), "cam%d: SYNC2A_MODE(ALIGN), use single(lowfps)",
                 sensorId);
    } else {
      sync2AMap[sensorId] = mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_OFF;
      MY_LOGD_IF(getLoglevel(), "cam%d: SYNC2A_MODE(OFF), use single",
                 sensorId);
    }
  } else {
    for (auto const& sensorId : needStreamingList) {
      sync2AMap[sensorId] = defaultSync2AMode;
      MY_LOGD_IF(getLoglevel(), "cam%d: SYNC2A_MODE(%s)",
                 sensorId, getSync2AModeName(defaultSync2AMode).c_str());
    }
  }

  for (auto const& sensorId : needDisableSync2AList) {
    sync2AMap[sensorId] = mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_OFF;
    MY_LOGD_IF(getLoglevel(), "cam%d: SYNC2A_MODE(OFF)", sensorId);
  }

  for (auto const& sensorId : needAlignInSync2AList) {
    sync2AMap[sensorId] = mtk::hal3a::Mtk3ASync2AMode::kSYNC2A_MODE_ALIGN;
    MY_LOGD_IF(getLoglevel(), "cam%d: SYNC2A_MODE(ALIGN)", sensorId);
  }

  // check sensors support AF or not
  pSensorControlInfo->needSyncAf = false;
  int32_t StreamingAFSensorCount = 0;
  for (auto idx : parsedResult->vStreamingSensorIdList) {
    bool isAF = false;
    auto got = mvSensorSupportAfList.find(idx);
    auto NeedOfflineFind = std::find(
                            userData.parsedResult->
                            vNeedOfflineSensorList.begin(),
                            userData.parsedResult->
                            vNeedOfflineSensorList.end(),
                            idx);
    if (got != mvSensorSupportAfList.end() &&
        NeedOfflineFind == userData.parsedResult->
                            vNeedOfflineSensorList.end()) {
      isAF = got->second;
    } else {
      MY_LOGE("cannot find sensorId(%" PRIu32 ")", idx);
    }
    if (isAF == true) {
        StreamingAFSensorCount++;
    }
    // check needs to enable syncAF.
    bool needtoSyncAF = StreamingAFSensorCount >= 2;
    if (needtoSyncAF) {
        pSensorControlInfo->needSyncAf = true;
        break;
    }
  }

  // for zoom case, af is control in hal3a,
  // which is triggered by CamCtrl, calling sync2ASetting
  if (!userData.enableSyncAf) {
      pSensorControlInfo->needSyncAf = false;
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
FrameSyncBehavior::FrameSyncBehavior(
  const FrameSyncBehavior::CreationInfo& creationInfo) : mStaticInfo(
    std::make_shared<FrameSyncBehavior::CreationInfo>(creationInfo)) {
}

/******************************************************************************
 *
 ******************************************************************************/
auto FrameSyncBehavior::update(
  std::shared_ptr<SensorControlInfo> pSensorControlInfo,
  std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo __unused,
  SensorControlBehaviorManager::Request const& userData) -> bool {
  auto& needFrameSyncSensorList = pSensorControlInfo->needFrameSyncSensorList;
  MINT64 exposureTs = 0;
  auto exposureEntry =
        userData.appControl->entryFor(MTK_SENSOR_EXPOSURE_TIME);
  exposureTs = exposureEntry.itemAt(0, Type2Type<MINT64>());


  // (work)
  // currently using sensor control setting in custom zone to check
  // if it's custom zone sensor control flow or not.
  auto useCustomZoneFrameSyncCtrl = [&]() -> bool {
    auto masterEntry =
        userData.appControl->entryFor(MTK_HALCORE_PHYSICAL_MASTER_ID);
    auto statusEntry =
        userData.appControl->entryFor(MTK_HALCORE_PHYSICAL_SENSOR_STATUS);
    auto framesyncEntry =
        userData.appControl->entryFor(MTK_HALCORE_PHYSICAL_FRAMESYNC_ID);

    bool isCustomZoneCtrl = !statusEntry.isEmpty() &&
                            !masterEntry.isEmpty() &&
                            !framesyncEntry.isEmpty();

    if (isCustomZoneCtrl) {
      MY_LOGD_IF(mStaticInfo->logLevel >= 2, "custom zone: framesync control");
      for (int i = 0; i < framesyncEntry.count(); i ++) {
        auto sensorId = statusEntry.itemAt(i, Type2Type<MINT32>());
        needFrameSyncSensorList.emplace(sensorId);
        MY_LOGD_IF(mStaticInfo->logLevel >= 2, "\tid(%d)", sensorId);
      }
      return true;
    } else {
      return false;
    }
  };

  // TODO(MTK): customized result should also go through the following checks
  if (useCustomZoneFrameSyncCtrl()) {
    return true;
  }

  for (auto sensorId : userData.parsedResult->vStreamingSensorIdList) {
    needFrameSyncSensorList.emplace(sensorId);
  }
  // goto standby sensor doesn't do framesync
  for (auto sensorId : userData.parsedResult->vGotoStandbySensorIdList) {
    auto iter = needFrameSyncSensorList.find(sensorId);
    if (iter != needFrameSyncSensorList.end()) {
      MY_LOGD("framesync: remove gotostandby sensor(%d)", sensorId);
      needFrameSyncSensorList.erase(iter);
    }
  }
  // switching sensors don't do framesync
  for (auto sensorId : userData.parsedResult->vNeedOnlineSensorList) {
    auto iter = needFrameSyncSensorList.find(sensorId);
    if (iter != needFrameSyncSensorList.end()) {
      MY_LOGD("framesync: remove need online sensor(%d)", sensorId);
      needFrameSyncSensorList.erase(iter);
    }
  }
  for (auto sensorId : userData.parsedResult->vNeedOfflineSensorList) {
    auto iter = needFrameSyncSensorList.find(sensorId);
    if (iter != needFrameSyncSensorList.end()) {
      MY_LOGD("framesync: remove need offline sensor(%d)", sensorId);
      needFrameSyncSensorList.erase(iter);
    }
  }
  // resume sensors don't do framesync
  for (auto sensorId : userData.parsedResult->vResumeSensorIdList) {
    auto iter = needFrameSyncSensorList.find(sensorId);
    if (iter != needFrameSyncSensorList.end()) {
      MY_LOGD("framesync: remove resume sensor(%d)", sensorId);
      needFrameSyncSensorList.erase(iter);
    }
  }
  // low fps sensor don't do framesync
  for (auto sensorId : userData.parsedResult->vLowFpsSensorIdList) {
    auto iter = needFrameSyncSensorList.find(sensorId);
    if (iter != needFrameSyncSensorList.end()) {
      MY_LOGD("framesync: remove low fps sensor(%d)", sensorId);
      needFrameSyncSensorList.erase(iter);
    }
  }

  if (needFrameSyncSensorList.size() < 2) {
    needFrameSyncSensorList.clear();
  }

  if (exposureTs > 300000000) {
    MY_LOGD("Long expsure,skip framesync");
    needFrameSyncSensorList.clear();
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
SensorCropBehavior::SensorCropBehavior(
  const SensorCropBehavior::CreationInfo& creationInfo) : mStaticInfo(
    std::make_shared<SensorCropBehavior::CreationInfo>(creationInfo)) {
  buildTransformMatrix(mStaticInfo->vSensorId, mStaticInfo->vSensorMode);

  fSyncFovProp = NSCam::Utils::Properties::property_get_int32(
                   "vendor.debug.camera.fovalign.mode", 1);

  MY_LOGD("fSyncFovProp %d", fSyncFovProp);
  if (fSyncFovProp != 0) {
    auto pSyncFovMgr = ISyncFovMgr::getInstance();
    pSyncFovMgr->configSensorInfo(mStaticInfo->vSensorId,
                                  mStaticInfo->vCameraInfos,
                                  mvActiveArrayRegion,
                                  mvSensorSize);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::update(
  std::shared_ptr<SensorControlInfo> pSensorControlInfo,
  std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
  SensorControlBehaviorManager::Request const& userData) -> bool {
  (void)pSensorControlInfo;
  bool ret = true;
  ret &= updateSensorCrop(pPhysicalCropControlInfo, userData);
  ret &= updateSensor3ARegion(pPhysicalCropControlInfo, userData);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::updateSensorCrop(
      std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
      SensorControlBehaviorManager::Request const& userData) -> bool {
  //
  auto& output = pPhysicalCropControlInfo;
  auto& parseResult = userData.parsedResult;
  mIsUseHwTrans = (userData.isMtkDecision)? false : true;
  mZoomRatio = userData.zoomRatio;
  static bool needCropByPreviewRatio =
             NSCam::Utils::Properties::property_get_int32(
                    "vendor.camera.cropByPreviewRatio", 0);
  for (auto const& id : parseResult->vStreamingSensorIdList) {
    MRect activeCrop, sensorTgCrop;
    // preview crop
    if (getSensorCropRect(id, parseResult->vAlternactiveCropRegion,
                          activeCrop)) {
      output->vRealTimeScalerCropRegions.emplace(id, activeCrop);
      if (convertToTgDomain(id, activeCrop, sensorTgCrop, true)) {
        // set crop by preview ratio
        if (needCropByPreviewRatio) {
          cropRectByPreviewRatio(sensorTgCrop);
        }
        output->vRealTimeTgCropRegions.emplace(id, sensorTgCrop);
      }
      // scaler crop convert to tg, bounded by bundle R1 YUV size
      MRect bundleR1Crop = sensorTgCrop;
      std::map<uint8_t, MRect> dmaSizeMap;
      if (checkP1Limitation(id, YUV_R1, bundleR1Crop)) {
        auto r1Idx = NSCam::camsys::p1dma::toIndex(YUV_R1);
        dmaSizeMap.emplace(r1Idx, bundleR1Crop);
      }
      // scaler crop convert to tg, bounded by bundle R3 YUV size
      MRect bundleR3Crop = sensorTgCrop;
      if (checkP1Limitation(id, YUV_R3, bundleR3Crop)) {
        auto r3Idx = NSCam::camsys::p1dma::toIndex(YUV_R3);
        dmaSizeMap.emplace(r3Idx, bundleR3Crop);
      }
      output->vP1DmaBoundedCropRegions.emplace(id, std::move(dmaSizeMap));
    }
    // capture crop
    if (getSensorCropRect(id, parseResult->vAlternactiveCropRegion_Cap,
                          activeCrop)) {
      output->vHighQualityScalerCropRegions.emplace(id, activeCrop);
      if (convertToTgDomain(id, activeCrop, sensorTgCrop, true)) {
        output->vHighQualityTgCropRegions.emplace(id, sensorTgCrop);
      }
    }
    // 3a crop
    if (getSensorCropRect(id, parseResult->vAlternactiveCropRegion_3A,
                          activeCrop)) {
      output->vHighQualityScalerCropRegions.emplace(id, activeCrop);
      if (convertToTgDomain(id, activeCrop, sensorTgCrop, true)) {
        output->vRealTime3ATgCropRegions.emplace(id, sensorTgCrop);
      }
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::updateSensor3ARegion(
        std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
        SensorControlBehaviorManager::Request const& userData) -> bool {
  //
  auto& output = pPhysicalCropControlInfo;
  auto& parseResult = userData.parsedResult;
  auto streamingSensorSize = parseResult->vStreamingSensorIdList.size();
  std::vector<MINT32> af_region, ae_region, awb_region;

  for (auto const& id : parseResult->vStreamingSensorIdList) {
    if (getSensor3ARegion(id, parseResult->vAlternactiveAfRegion, af_region)) {
      if (fSyncFovProp != 0) {
        // get master TG Rect region
        std::vector<MINT32> master_af_region;
        getSensor3ARegion(userData.masterId, parseResult->vAlternactiveAfRegion,
                          master_af_region);
        MRect af_rect(MPoint(0, 0), MPoint(0, 0));
        if (master_af_region.size() >= 5) {
          af_rect = MRect(MPoint(master_af_region[0], master_af_region[1]),
                          MPoint(master_af_region[2], master_af_region[3]));
        }

        SyncFovMgrConfigParams input {
          .masterId   = userData.masterId,
          .slaveId    = static_cast<int32_t>(id),
          .reqNum     = userData.requestNo,
          .streamingSensorNum = static_cast<uint32_t>(streamingSensorSize),
          .zoomRatio  = userData.zoomRatio,  // for debug
          .focusDistance = userData.focusDistance,
          .slave_roi_weight = 0
        };
        if (af_region.size() >= 5) {
          input.slave_roi_weight = static_cast<int32_t>(af_region[4]);
        }
        if (convertToTgDomain(userData.masterId, af_rect, input.roiTgRect)) {
          if (id == userData.masterId) {
            std::vector<MINT32>vTgRegion;
            vTgRegion.push_back(
                        static_cast<MINT32>(input.roiTgRect.leftTop().x));
            vTgRegion.push_back(
                        static_cast<MINT32>(input.roiTgRect.leftTop().y));
            vTgRegion.push_back(
                        static_cast<MINT32>(input.roiTgRect.rightBottom().x));
            vTgRegion.push_back(
                        static_cast<MINT32>(input.roiTgRect.rightBottom().y));
            if (master_af_region.size() >= 5) {
              vTgRegion.push_back(static_cast<MINT32>(master_af_region[4]));
            } else {
              vTgRegion.push_back(0);
            }
            output->AfTgRegions.insert({id, vTgRegion});

            if (input.streamingSensorNum < 2) {
              /* notify SyncFovMgr slave stop streaming */
              auto pSyncFovMgr = ISyncFovMgr::getInstance();
              pSyncFovMgr->queryFovAlign(input, output);
            }
          } else {
            // slave fov align
            auto pSyncFovMgr = ISyncFovMgr::getInstance();
            pSyncFovMgr->queryFovAlign(input, output);
          }
        }
      } else {
        // skip call fov alignment
        uint32_t regionNum = af_region.size() / 5;
        std::vector<MINT32>vTgRegion;
        for (uint32_t i = 0; i < regionNum; i++) {
          uint32_t offset = i*5;
          MRect af_rect(MPoint(af_region[offset], af_region[offset+1]),
                        MPoint(af_region[offset+2], af_region[offset+3]));
          MRect tg_region;
          if (convertToTgDomain(id, af_rect, tg_region)) {
            vTgRegion.push_back(static_cast<MINT32>(tg_region.leftTop().x));
            vTgRegion.push_back(static_cast<MINT32>(tg_region.leftTop().y));
            vTgRegion.push_back(static_cast<MINT32>(tg_region.rightBottom().x));
            vTgRegion.push_back(static_cast<MINT32>(tg_region.rightBottom().y));
            vTgRegion.push_back(static_cast<MINT32>(af_region[offset+4]));
          }
        }
        output->AfTgRegions.insert({id, vTgRegion});
      }
      output->AfRegions.insert({id, af_region});
    }
    if (getSensor3ARegion(id, parseResult->vAlternactiveAeRegion, ae_region)) {
      uint32_t regionNum = ae_region.size() / 5;
      std::vector<MINT32>vTgRegion;
      for (uint32_t i = 0; i < regionNum; i++) {
        uint32_t offset = i*5;
        MRect ae_rect(MPoint(ae_region[offset], ae_region[offset+1]),
                      MPoint(ae_region[offset+2], ae_region[offset+3]));
        MRect tg_region;
        if (convertToTgDomain(id, ae_rect, tg_region)) {
          vTgRegion.push_back(static_cast<MINT32>(tg_region.leftTop().x));
          vTgRegion.push_back(static_cast<MINT32>(tg_region.leftTop().y));
          vTgRegion.push_back(static_cast<MINT32>(tg_region.rightBottom().x));
          vTgRegion.push_back(static_cast<MINT32>(tg_region.rightBottom().y));
          vTgRegion.push_back(static_cast<MINT32>(ae_region[offset+4]));
        }
      }
      output->AeTgRegions.insert({id, vTgRegion});
      output->AeRegions.insert({id, ae_region});
    }
    if (getSensor3ARegion(id, parseResult->vAlternactiveAwbRegion,
                          awb_region)) {
      uint32_t regionNum = awb_region.size() / 5;
      std::vector<MINT32>vTgRegion;
      for (uint32_t i = 0; i < regionNum; i++) {
        uint32_t offset = i*5;
        MRect awb_rect(MPoint(awb_region[offset], awb_region[offset+1]),
                       MPoint(awb_region[offset+2], awb_region[offset+3]));
        MRect tg_region;
        if (convertToTgDomain(id, awb_rect, tg_region)) {
          vTgRegion.push_back(static_cast<MINT32>(tg_region.leftTop().x));
          vTgRegion.push_back(static_cast<MINT32>(tg_region.leftTop().y));
          vTgRegion.push_back(static_cast<MINT32>(tg_region.rightBottom().x));
          vTgRegion.push_back(static_cast<MINT32>(tg_region.rightBottom().y));
          vTgRegion.push_back(static_cast<MINT32>(awb_region[offset+4]));
        }
      }
      output->AwbTgRegions.insert({id, vTgRegion});
      output->AwbRegions.insert({id, awb_region});
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::getSensorCropRect(
  int32_t sensorId,
  SensorMap<MRect> const& vCropRegion,
  MRect& cropRect) -> bool {
  auto iter = vCropRegion.find(sensorId);
  if (iter != vCropRegion.end()) {
    cropRect = iter->second;
    return true;
  } else {
    MY_LOGE("cam%d: sensorCrop not found in vAlternactiveCropRegion", sensorId);
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::getSensor3ARegion(
  int32_t sensorId,
  SensorMap<std::vector<MINT32>> const& v3aRegionMap,
  std::vector<MINT32>& v3aRegion) -> bool {
  auto iter = v3aRegionMap.find(sensorId);
  if (iter != v3aRegionMap.end()) {
    v3aRegion = iter->second;
    return true;
  } else {
    MY_LOGE("cam%d: 3a region not found in vAlternactiveRegion", sensorId);
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::isValidCropToSensorSize(
        int32_t sensorId,
        MRect const& tgCropRect) -> bool {
  auto sensorSize = mvSensorSize.at(sensorId);
  return (tgCropRect.p.x + tgCropRect.s.w <= sensorSize.w &&
          tgCropRect.p.y + tgCropRect.s.h <= sensorSize.h);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::checkP1Limitation(
        int32_t sensorId,
        uint16_t port,
        MRect& tgCropRect) -> bool {
  MSize targetP1YuvSize;
  auto it = mStaticInfo->vPhysicalMainYuvSize.find(sensorId);
  if (it != mStaticInfo->vPhysicalMainYuvSize.end()) {
    auto& vPhysicalMainYuvSize = it->second;
    auto targetDmaIndex = NSCam::camsys::p1dma::toIndex(port);
    auto iter_dma = vPhysicalMainYuvSize.find(targetDmaIndex);
    if (iter_dma != vPhysicalMainYuvSize.end()) {
      targetP1YuvSize = iter_dma->second;
      MY_LOGD_IF(mStaticInfo->logLevel >= 2,
                "cam%d: target dmaIdx:R%" PRIu16 ", size(%dx%d)",
                sensorId, targetDmaIndex, targetP1YuvSize.w, targetP1YuvSize.h);
    } else {
     MY_LOGD_IF(mStaticInfo->logLevel >= 2,
                "cam%d: target dmaIdx:R%" PRIu16 " not found, skip check.",
                sensorId, targetDmaIndex);
      return false;
    }
  } else {
    MY_LOGD("cam%d: unknown vPhysicalMainYuvSize, skip check.", sensorId);
    return false;
  }

  auto sensorOrigin = mvSimpleTransform.at(sensorId).tarOrigin;
  auto sensorSize = mvSimpleTransform.at(sensorId).newScale;

  auto doP1CropCorrection = [&](MRect const& srcRect, MRect& dstRect) {
    // if YUV size / crop size > 1 => invalid crop
    // => scale up width and height to fit at least YUV size limit
    float scale = std::max(targetP1YuvSize.w / static_cast<float>(srcRect.s.w),
                           targetP1YuvSize.h / static_cast<float>(srcRect.s.h));

    // scale up size
    dstRect.s.w = static_cast<int>(std::round(srcRect.s.w * scale));
    dstRect.s.h = static_cast<int>(std::round(srcRect.s.h * scale));

    // tg alignment for width and height
    auto r = dstRect.s.w % 2;
    dstRect.s.w = r ? dstRect.s.w + (2 - r) : dstRect.s.w;
    r = dstRect.s.h % 2;
    dstRect.s.h = r ? dstRect.s.h + (2 - r) : dstRect.s.h;

    dstRect.p.x = srcRect.p.x - (dstRect.s.w - srcRect.s.w) / 2;
    dstRect.p.y = srcRect.p.y - (dstRect.s.h - srcRect.s.h) / 2;

    // reset origin
    dstRect.p.x = (dstRect.p.x < 0) ? 0 : dstRect.p.x;
    dstRect.p.y = (dstRect.p.y < 0) ? 0 : dstRect.p.y;

    if (!isValidCropToSensorSize(sensorId, dstRect)) {
      MY_LOGW(
        "[crop error] crop(%d,%d, %dx%d) > sensor size(%dx%d), use sensor size",
        dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h,
        sensorSize.w, sensorSize.h);
      dstRect = MRect(sensorOrigin, sensorSize);
    }

    MY_LOGD("[cam%d] P1Crop(TG) < DMAO(%dx%d). "
            "P1Crop(%d,%d, %dx%d) => correctionCrop(%d,%d, %dx%d)",
            sensorId, targetP1YuvSize.w, targetP1YuvSize.h,
            srcRect.p.x, srcRect.p.y, srcRect.s.w, srcRect.s.h,
            dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h);
  };

  MRect correctP1Crop;
  if (tgCropRect.s.w < targetP1YuvSize.w ||
      tgCropRect.s.h < targetP1YuvSize.h) {
    doP1CropCorrection(tgCropRect, correctP1Crop);
    tgCropRect = correctP1Crop;
  }
  return true;
}

static void refineCropFOV(
  MRect& crop, MSize outSize, MSize inSize, int32_t binNum, bool isCenterCrop) {
  auto div_round = [](MINT32 const numerator, MINT32 const denominator)
    -> MINT32 {
      return ((numerator < 0) ^ (denominator < 0)) ?
          ((numerator - denominator/2)/denominator) :
          ((numerator + denominator/2)/denominator);
    };

  MSize temp = MSize(0, 0);
  if (binNum >= 1) {
    outSize.w *= binNum;
    outSize.h *= binNum;
  }
  MY_LOGD("before refine (%d, %d), (%dx%d), isCenterCrop: %d",
         crop.p.x, crop.p.y, crop.s.w, crop.s.h, isCenterCrop);
  MPoint tempOffset;
  tempOffset.x = crop.p.x;
  tempOffset.y = crop.p.y;
  {
    if ((crop.s.w * outSize.h) >
        (crop.s.h * outSize.w)) {  // pillarbox
      temp.w = div_round(crop.s.h * outSize.w, outSize.h);
      temp.h = crop.s.h;
    } else if ((crop.s.w * outSize.h) <
               (crop.s.h * outSize.w)) {  // letterbox
      temp.w = crop.s.w;
      temp.h = div_round(crop.s.w * outSize.h, outSize.w);
    }
    if (temp.w != 0 && temp.h != 0) {
      if (temp.w < outSize.w || temp.h < outSize.h) {
        MY_LOGW("warning, temp size(%dx%d) "
        "should not smaller than out-Image(%dx%d)",
        temp.w, temp.h, outSize.w, outSize.h);
        temp.w = outSize.w;
        temp.h = outSize.h;
      }
    } else {
      if (crop.s.w < outSize.w || crop.s.h < outSize.h) {
        MY_LOGW("warning, crop size(%dx%d) "
        "should not smaller than out-Image(%dx%d)",
        crop.s.w, crop.s.h, outSize.w, outSize.h);
        temp.w = outSize.w;
        temp.h = outSize.h;
      }
    }
    if ((temp.w == 0 && crop.s.w > inSize.w) || temp.w > inSize.w) {
      MY_LOGW("warning, crop width(%d) or temp width(%d) "
        "should not larger than in-Image(%d)",
        crop.s.w, temp.w, inSize.w);
      temp.w = inSize.w;
      tempOffset.x = 0;
      if (temp.h == 0) {
        temp.h = crop.s.h;
      }
    }
    if ((temp.h == 0 && crop.s.h > inSize.h) || temp.h > inSize.h) {
      MY_LOGW("warning, crop height(%d) or temp height(%d) "
        "should not larger than in-Image(%d)",
        crop.s.h, temp.h, inSize.h);
      temp.h = inSize.h;
      tempOffset.y = 0;
      if (temp.w == 0) {
        temp.w = crop.s.w;
      }
    }
  }
  if (temp.w != 0 && temp.h != 0) {
    if (isCenterCrop) {
      tempOffset.x = (inSize.w - temp.w) / 2;
      tempOffset.y = (inSize.h - temp.h) / 2;
    } else {
      if (tempOffset.x < 0) {
        tempOffset.x = 0;
      } else if (tempOffset.x + temp.w > inSize.w) {
        tempOffset.x = inSize.w - temp.w;
      }
      if (tempOffset.y < 0) {
        tempOffset.y = 0;
      } else if (tempOffset.y + temp.h > inSize.h) {
        tempOffset.y = inSize.h - temp.h;
      }
    }
    crop.p.x = tempOffset.x;
    crop.p.y = tempOffset.y;

    crop.s = temp;
    if (crop.p.x < 0) crop.p.x = 0;
    if (crop.p.y < 0) crop.p.y = 0;
  }
  MY_LOGD("after refine (%d, %d), (%dx%d)",
         crop.p.x, crop.p.y, crop.s.w, crop.s.h);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::convertToTgDomain(
      int32_t sensorId, MRect const& srcRect,
      MRect& dstRect, bool fixAspectRatio) -> bool {
  // skip empty crop region
  if (srcRect == MRect(MPoint(0, 0), MSize(0, 0))) {
    dstRect = srcRect;
    MY_LOGD_IF(mStaticInfo->logLevel >= 3,
      "[#%d] srcRect=%d/%d/%dx%d, skip transform.",
      sensorId, srcRect.p.x, srcRect.p.y, srcRect.s.w, srcRect.s.h);
    return true;
  }

  NSCamHW::HwTransHelper trans(sensorId);
  NSCamHW::HwMatrix active2Sensor;

  if (mIsUseHwTrans) {
    int32_t binNum = 1;
    bool isCenterCrop = false;
    // bool nonCenterCropNeedRefine = false;
    MSize sensorSize = mvSensorSize.at(sensorId);
    // MRect appCrop = srcRect;
    MRect outCrop = MRect(0, 0);
    MRectF outCropFloat = MRectF(0.0f, 0.0f);
    MSizeF toSensorSize;
    MPointF toSensorOffset;
    MPointF toSensorCenter;
    auto activeArrayRegion = mvActiveArrayRegion.at(sensorId);
    float zoomRatio = 0.0f;
    if (srcRect.s.w != 0.0f) {
      zoomRatio = (static_cast<float>(activeArrayRegion.s.w) -
                   static_cast<float>(activeArrayRegion.p.x)) /
                   static_cast<float>(srcRect.s.w);
    }

    if (trans.getMatrixFromActive(
        mStaticInfo->vSensorMode.at(sensorId), active2Sensor)) {
          active2Sensor.transform(srcRect, dstRect);
          MY_LOGD_IF(mStaticInfo->logLevel,
                     "sensor (%d), SensorMode(%d), a2s (%d, %d), (%dx%d)",
                     sensorId, mStaticInfo->vSensorMode.at(sensorId),
                     dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h);
    } else {
          MY_LOGW("get matrix failed");
          dstRect = srcRect;
    }

    outCrop = dstRect;
    if ((outCrop.s.w == 0 || outCrop.s.h == 0 ||
      outCrop.p.x < 0 || outCrop.p.y < 0 ||
      outCrop.p.x + outCrop.s.w > sensorSize.w ||
      outCrop.p.y + outCrop.s.h > sensorSize.h)) {
      toSensorCenter.x = outCrop.p.x + (outCrop.s.w / 2.0);
      toSensorCenter.y = outCrop.p.y + (outCrop.s.h / 2.0);
      // nonCenterCropNeedRefine = true;
    } else {
      outCropFloat.s.w = outCrop.s.w;
      outCropFloat.s.h = outCrop.s.h;
      outCropFloat.p.x = outCrop.p.x;
      outCropFloat.p.y = outCrop.p.y;
      goto EXIT_MATRIX;
    }
    // crop region not set or out of sensor crop region, need refine
    // MPointF appCenter;
    // appCenter.x = appCrop.p.x + appCrop.s.w / 2.0;
    // appCenter.y = appCrop.p.y + appCrop.s.h / 2.0;
    if (zoomRatio != 0.0f) {
      toSensorSize.w = sensorSize.w / zoomRatio;
      toSensorSize.h = sensorSize.h / zoomRatio;
    } else {
      toSensorSize.w = sensorSize.w;
      toSensorSize.h = sensorSize.h;
    }
    {
      toSensorOffset.x = toSensorCenter.x - (toSensorSize.w / 2.0);
      toSensorOffset.y = toSensorCenter.y - (toSensorSize.h / 2.0);
      if (toSensorOffset.x < 0) {
        toSensorOffset.x = 0;
      } else if ((toSensorOffset.x + toSensorSize.w) > sensorSize.w) {
        toSensorOffset.x = sensorSize.w - toSensorSize.w;
      }
      if (toSensorOffset.y < 0) {
        toSensorOffset.y = 0;
      } else if ((toSensorOffset.y + toSensorSize.h) > sensorSize.h) {
        toSensorOffset.y = sensorSize.h - toSensorSize.h;
      }
      MY_LOGD("noncenterRefine (%f, %f), (%fx%f), zoomRatio %.2f!",
               toSensorOffset.x, toSensorOffset.y,
               toSensorSize.w, toSensorSize.h, zoomRatio);
    }
    if (toSensorSize.w > sensorSize.w ||
        toSensorSize.h > sensorSize.h) {
      toSensorSize.w = sensorSize.w;
      toSensorSize.h = sensorSize.h;
      toSensorOffset.x = 0;
      toSensorOffset.y = 0;
      MY_LOGD("default (%f, %f), (%fx%f)",
         toSensorOffset.x, toSensorOffset.y, toSensorSize.w, toSensorSize.h);
    }
    outCropFloat.s.w = toSensorSize.w;
    outCropFloat.s.h = toSensorSize.h;
    outCropFloat.p.x = toSensorOffset.x;
    outCropFloat.p.y = toSensorOffset.y;
    // outCrop = outCropFloat.toMRect();
    dstRect = outCropFloat.toMRect();

EXIT_MATRIX:
    // tg alignment for width and height (align-2 round down)
    // prevent crop center shift
    auto r = dstRect.s.w % 2;
    dstRect.s.w = r ? dstRect.s.w - (2 - r) : dstRect.s.w;
    r = dstRect.s.h % 2;
    dstRect.s.h = r ? dstRect.s.h - (2 - r) : dstRect.s.h;

    MY_LOGD_IF(mStaticInfo->logLevel >= 3,
        "[%d] hwTransform done (align): src(%d, %d, %dx%d) dst(%d, %d, %dx%d)",
        sensorId,
        srcRect.p.x, srcRect.p.y, srcRect.s.w, srcRect.s.h,
        dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h);

    MY_LOGD_IF(mStaticInfo->logLevel,
               "sensor crop(before Refine) : (%d, %d), (%dx%d)",
               dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h);
    refineCropFOV(dstRect, MSize(0, 0), mvSensorSize.at(sensorId),
                  binNum, isCenterCrop);
    MY_LOGD_IF(mStaticInfo->logLevel,
               "sensor crop(after Refine) : (%d, %d), (%dx%d)",
               dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h);
    return true;
  }
  // use simple transform that converts active domain to sensor mode domain.
  auto iter = mvSimpleTransform.find(sensorId);
  if (iter != mvSimpleTransform.end()) {
    auto matrix = iter->second;
    auto sensorOrigin = matrix.tarOrigin;
    auto sensorSize = matrix.newScale;

    int32_t binNum = 1;
    bool isCenterCrop = false;
    auto activeArray = mvActiveArrayRegion.at(sensorId);
    auto appCrop = srcRect;
    auto pixelTolerance = 1;
    if ((std::abs(appCrop.p.x + (appCrop.s.w >> 1) -
      (activeArray.s.w >> 1)) <= pixelTolerance) &&
      (std::abs(appCrop.p.y + (appCrop.s.h >> 1) -
      (activeArray.s.h >> 1)) <= pixelTolerance)) {
      isCenterCrop = true;
    }

    dstRect.p = transform(matrix, srcRect.p);
    dstRect.s = transform(matrix, srcRect.s);

    // tg alignment for width and height (align-2 round down)
    // prevent crop center shift
    auto r = dstRect.s.w % 2;
    dstRect.s.w = r ? dstRect.s.w - (2 - r) : dstRect.s.w;
    r = dstRect.s.h % 2;
    dstRect.s.h = r ? dstRect.s.h - (2 - r) : dstRect.s.h;

    if (!isValidCropToSensorSize(sensorId, dstRect)) {
      MY_LOGW(
        "[crop error] crop(%d,%d, %dx%d) > sensor size(%dx%d), use sensor size",
        dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h,
        matrix.newScale.w, matrix.newScale.h);
      dstRect = MRect(sensorOrigin, sensorSize);
    }

    MY_LOGD_IF(mStaticInfo->logLevel >= 3,
        "[%d] transform done (align): src(%d, %d, %dx%d) dst(%d, %d, %dx%d)",
        sensorId,
        srcRect.p.x, srcRect.p.y, srcRect.s.w, srcRect.s.h,
        dstRect.p.x, dstRect.p.y, dstRect.s.w, dstRect.s.h);
    if (fixAspectRatio) {
      MSize targetP1YuvSize;
      auto it = mStaticInfo->vPhysicalMainYuvSize.find(sensorId);
      if (it != mStaticInfo->vPhysicalMainYuvSize.end()) {
        auto& vPhysicalMainYuvSize = it->second;
        uint16_t port = YUV_R1;
        auto targetDmaIndex = NSCam::camsys::p1dma::toIndex(port);
        auto iter_dma = vPhysicalMainYuvSize.find(targetDmaIndex);
        if (iter_dma != vPhysicalMainYuvSize.end()) {
          targetP1YuvSize = iter_dma->second;
          MY_LOGD_IF(mStaticInfo->logLevel >= 2,
                     "cam%d: target dmaIdx:R%" PRIu16 ", size(%dx%d)",
                     sensorId, targetDmaIndex, targetP1YuvSize.w,
                     targetP1YuvSize.h);
          MSize temp = MSize(0, 0);
          auto div_round = [](MINT32 const numerator, MINT32 const denominator)
            -> MINT32 {
              return ((numerator < 0) ^ (denominator < 0)) ?
                  ((numerator - denominator/2)/denominator) :
                  ((numerator + denominator/2)/denominator);
            };
          if ((dstRect.s.w * targetP1YuvSize.h) >
              (dstRect.s.h * targetP1YuvSize.w)) {  // pillarbox
            temp.w =
                div_round(dstRect.s.h * targetP1YuvSize.w, targetP1YuvSize.h);
            temp.h = dstRect.s.h;
          } else if ((dstRect.s.w * targetP1YuvSize.h) <
                     (dstRect.s.h * targetP1YuvSize.w)) {  //  letterbox
            temp.w = dstRect.s.w;
            temp.h =
                div_round(dstRect.s.w * targetP1YuvSize.h, targetP1YuvSize.w);
          }
          if (temp.w != 0 && temp.h != 0) {
            MPoint center(dstRect.p.x + dstRect.s.w / 2,
                          dstRect.p.y + dstRect.s.h / 2);
            dstRect.s.w = temp.w;
            dstRect.s.h = temp.h;
            dstRect.p.x = center.x - temp.w / 2;
            dstRect.p.y = center.y - temp.h / 2;
            if (dstRect.p.x < 0)
              dstRect.p.x = 0;
            if (dstRect.p.x + temp.w > sensorSize.w)
              dstRect.p.x = sensorSize.w - temp.w;
            if (dstRect.p.y < 0)
              dstRect.p.y = 0;
            if (dstRect.p.y + temp.h > sensorSize.h)
              dstRect.p.y = sensorSize.h - temp.h;
          }
        } else {
          MY_LOGD_IF(mStaticInfo->logLevel >= 2,
                    "cam%d: target dmaIdx:R%" PRIu16 " not found, skip check.",
                    sensorId, targetDmaIndex);
        }
      } else {
        MY_LOGD("cam%d: unknown vPhysicalMainYuvSize, skip check.", sensorId);
      }
    }
    return true;

  } else {
    MY_LOGE("cannot get transform matrix");
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::buildTransformMatrix(
  std::vector<int32_t> sensorIdList,
  SensorMap<uint32_t> sensorModeList) -> bool {
  int index = 0;
  auto pLogicalDevice = MAKE_HalLogicalDeviceList();
  if (pLogicalDevice == nullptr) {
      MY_LOGE("create LogicalDevice Fail");
      return false;
  }

  for (auto&& sensorId : sensorIdList) {
    MRect activeArrayRegion;
    NSCam::MSize sensorSize;
    IMetadata sensorMetadata = pLogicalDevice->queryStaticInfo(sensorId);
    if (!IMetadata::getEntry<MRect>(&sensorMetadata,
                                    MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION,
                                    activeArrayRegion)) {
        MY_LOGE("get MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION fail");
        return false;
    }

    auto sensorMode = sensorModeList.at(sensorId);
    auto pCamsysSensorInfoHelper =
          utility::ICamsysSensorInfoHelper::getInstance();
    if (!pCamsysSensorInfoHelper->
        getSensorSize(sensorId, sensorMode, sensorSize)) {
      MY_LOGE("get sensor size fail");
      break;
    }

    auto tranActiveToSensor = NSCam::v3::simpleTransform(
                                MPoint(0, 0),
                                activeArrayRegion.s,
                                sensorSize);
    mvSimpleTransform.insert({sensorId, tranActiveToSensor});

    mvActiveArrayRegion.insert({sensorId, activeArrayRegion});
    mvSensorSize.insert({sensorId, sensorSize});

    MY_LOGD("build simpleTransform. sensor(%d) mode(%d)",
            sensorId, sensorMode);
  }

  ZoomOverrideSensorBehaviorInfoConfig zoomCfg;
  auto pZoomOverrideMgr = IZoomOverrideMgr::getInstance();

  if (pZoomOverrideMgr) {
    zoomCfg.vPhysicalMainYuvSize = mStaticInfo->vPhysicalMainYuvSize;
    pZoomOverrideMgr->configSensorBehaviorInfo(zoomCfg);
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::cropRectByPreviewRatio(
  MRect& cropRect) -> bool {
  MSize previewSize = StereoSettingProvider::getPreviewSize();
  float cropRatio = static_cast<float>(cropRect.s.w) / cropRect.s.h;
  float previewRatio = static_cast<float>(previewSize.w) / previewSize.h;
  if (fabs(cropRatio-previewRatio) < 0.01f) {
    MY_LOGD(
     "Original Crop (%d,%d,%d,%d) No Need Adjust for same ratio",
    cropRect.p.x, cropRect.p.y, cropRect.s.w, cropRect.s.h);
    return false;
  }
  int ratioBase = std::gcd(previewSize.w, previewSize.h);
  int m = previewSize.w / ratioBase;
  int n = previewSize.h / ratioBase;

  auto baseSize = std::fmin(static_cast<float>(cropRect.s.w) / m,
                            static_cast<float>(cropRect.s.h) / n);
  int w = static_cast<int>(baseSize * m);
  int h = static_cast<int>(baseSize * n);
  cropRect.p.x += (cropRect.s.w - w) / 2;
  cropRect.p.y += (cropRect.s.h - h) / 2;
  cropRect.s.w = w;
  cropRect.s.h = h;
  MY_LOGD(
    "Adjust Crop to (%d,%d,%d,%d) because previewSize %dx%d",
    cropRect.p.x, cropRect.p.y, cropRect.s.w, cropRect.s.h,
    previewSize.w, previewSize.h);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorCropBehavior::is3ARoiAllZeros(
        std::vector<MINT32> const& v3aRegion) -> bool {
  bool zeros = std::all_of(v3aRegion.begin(),
                           v3aRegion.end(), [](int i) { return i == 0; });
  return zeros;
}

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace sensorcontrol
};  // namespace NSCam
