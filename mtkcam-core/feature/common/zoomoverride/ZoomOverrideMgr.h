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

#ifndef FEATURE_COMMON_ZOOMOVERRIDE_ZOOMOVERRIDEMGR_H_
#define FEATURE_COMMON_ZOOMOVERRIDE_ZOOMOVERRIDEMGR_H_
//
//
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <queue>
#include <list>
#include <utility>
#include <unordered_map>
#include <set>

#include "mtkcam-interfaces/feature/zoomoverride/IZoomOverrideMgr.h"
#include "mtkcam-interfaces/custom/feature/zoomoverride/ISensorCropMapper.h"
//

#include "mtkcam-interfaces/feature/zoomoverride/ZoomOverrideSetting.h"
#include "mtkcam-interfaces/utils/hw/IGenericContainer.h"
#include "mtkcam-interfaces/utils/hw/HwTransform.h"
#include "mtkcam-custom/feature/zoomoverride/CustomZoomRatioOverride.h"

#include "pipeline/hwnode/MyUtils.h"
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace Feature {

const int32_t notCheckPortSize = -1;
const uint32_t notStreaming = UINT32_MAX;

class ZoomOverrideBase : public IZoomOverride {
 public:
  auto configFspInfo(ZoomOverrideFspInfoConfig const &config) -> bool override;
  auto configSensorInfo(ZoomOverrideSensorInfoConfig const &config)
      -> bool override;
  auto getP1CropSetting(ZoomOverrideRequest const &input,
                        ZoomOverrideP1Need &output) -> bool override;
  auto getP2CropSetting(ZoomOverrideRequest const &input,
                        ZoomOverrideP2Need &output, bool manual)
      -> bool override;
  auto get3ACropSetting(ZoomOverrideRequest const &input,
                        ZoomOverride3ANeed &output) -> bool override;
  auto storeOverrideSetting(
      IMetadata const *pAppMeta,
      const std::unordered_map<uint32_t, uint64_t> &streamIdMapping)
      -> bool override;
 private:
  std::string const mInstanceName = "Base";
};

class ZoomOverrideInstantRequest : public ZoomOverrideBase {
 public:
  ZoomOverrideInstantRequest(
      std::shared_ptr<IZoomOverrideMgr> &zoomOverrideMgr, int32_t logLevel);
  ~ZoomOverrideInstantRequest() = default;

  auto getP1CropSetting(ZoomOverrideRequest const &input,
                        ZoomOverrideP1Need &output) -> bool;
  auto storeOverrideSetting(
      IMetadata const *pAppMeta,
      const std::unordered_map<uint32_t, uint64_t> &streamIdMapping)
      -> bool override;
 private:
  std::string const mInstanceName = "InstantRequest";
  std::weak_ptr<IZoomOverrideMgr> pZoomOverrideMgr;
  std::unordered_map<int64_t, MRect> streamCropRegions;
  float zoomOverrideRatio = 0.;
  int32_t mLogLevel;
  bool isOverride = true;
};

class ZoomOverrideByRequest : public ZoomOverrideBase {
 public:
  ZoomOverrideByRequest(std::shared_ptr<IZoomOverrideMgr> &zoomOverrideMgr,
                        int32_t logLevel);
  ~ZoomOverrideByRequest() = default;

  auto getP1CropSetting(ZoomOverrideRequest const &input,
                        ZoomOverrideP1Need &output) -> bool;
  auto getP2CropSetting(ZoomOverrideRequest const &input,
                        ZoomOverrideP2Need &output, bool manual) -> bool;
  auto get3ACropSetting(ZoomOverrideRequest const &input,
                        ZoomOverride3ANeed &output) -> bool;
 private:
  auto getTransformMatrix(int32_t sensorId, int32_t targetSensorMode,
                          int32_t sourceSensorMode,
                          NSCamHW::HwMatrix &transformMatrix) -> bool;
  std::string const mInstanceName = "ByRequest";
  std::weak_ptr<IZoomOverrideMgr> pZoomOverrideMgr;
  std::shared_ptr<
      NSCam::IGenericContainer<std::shared_ptr<ZoomOverrideSetting>>::Reader>
      mpZoomSettingReader;
  std::map<uint32_t, ZoomOverrideP2Need> mP2Cached;
  int32_t mLogLevel;
};

class ZoomOverrideExternalAPI : public ZoomOverrideBase {
 public:
  ZoomOverrideExternalAPI(
      std::shared_ptr<IZoomOverrideMgr> &zoomOverrideMgr, int32_t logLevel);
  ~ZoomOverrideExternalAPI() = default;

  auto getP1CropSetting(ZoomOverrideRequest const &input,
                        ZoomOverrideP1Need &output) -> bool;
  auto getP2CropSetting(ZoomOverrideRequest const &input,
                        ZoomOverrideP2Need &output, bool manual) -> bool;
  auto configFspInfo(ZoomOverrideFspInfoConfig const &config) -> bool;
  auto configSensorInfo(ZoomOverrideSensorInfoConfig const &config) -> bool;

 private:
  auto updateSensorP1Crop(const int32_t sensorId, const int32_t reqNo,
                          SensorMap<MRect> const &cropRegionMap,
                          ZoomOverrideP1Need &output) -> bool;
  auto updateSensorP2Crop(const int32_t sensorId, const int32_t reqNo,
                          SensorMap<MRect> const &cropRegionMap,
                          ZoomOverrideP2Need &output) -> bool;
  auto convertToTgDomain(int32_t sensorId, int32_t sensorMode,
                         MRect const &srcRect, MRect &dstRect) -> bool;

 private:
  std::string const mInstanceName = "ExternalAPI";
  std::weak_ptr<IZoomOverrideMgr> pZoomOverrideMgr;
  std::shared_ptr<NSCam::IGenericContainer<
      std::shared_ptr<NSCam::v3::CustomZoomRatioOverride>>::Reader>
      mpCustomZoomReader;
  int32_t mLogLevel;
  SensorMap<uint16_t> mP2BundleCropMap;
  std::shared_ptr<ISensorCropMapper> mSensorCropMapper;
};

class ZoomOverrideMgr : public IZoomOverrideMgr {
friend class ZoomOverrideBase;
friend class ZoomOverrideInstantRequest;
friend class ZoomOverrideByRequest;
friend class ZoomOverrideExternalAPI;
 public:
  ZoomOverrideMgr();
  ~ZoomOverrideMgr();

 public:
  auto initialize(ZoomOverrideMode  init) -> bool override;

  auto configFspInfo(ZoomOverrideFspInfoConfig const& config)
                -> bool override;

  auto configSensorInfo(ZoomOverrideSensorInfoConfig const& config)
                -> bool override;

  auto configSensorBehaviorInfo(
         ZoomOverrideSensorBehaviorInfoConfig const& config)
         -> bool override;

  auto getP1CropSetting(ZoomOverrideRequest const& input,
                      ZoomOverrideP1Need &output) -> bool override;
  auto getP2CropSetting(ZoomOverrideRequest const &input,
                        ZoomOverrideP2Need &output, bool manual)
      -> bool override;
  auto get3ACropSetting(ZoomOverrideRequest const &input,
                        ZoomOverride3ANeed &output) -> bool override;

  auto setDynamicData(uint32_t reqNo, const SensorMap<uint32_t> &sensorModeMap)
      -> bool override;
  // TODO(Han): combine dynamic data
  auto setDynamicData2(uint32_t reqNo, const std::set<int64_t> &streamIds)
      -> bool override;

  auto storeOverrideSetting(
      IMetadata const *pAppMeta,
      const std::unordered_map<uint32_t, uint64_t> &streamIdMapping)
      -> bool override;

 private:
  auto getHistorySensorMode(int32_t reqNo, int32_t sensorId)
      -> int32_t override;
  auto getHistoryP1StreamIds(int32_t reqNo)
      -> std::set<StreamId_T> override;
  auto correctTgCropRegion(int32_t sensorId, int32_t sensorMode, int32_t port,
                         MRect &cropRegion) -> bool override;
  auto isPortExist(int32_t sensorId,  int32_t port) -> bool override;

 private:
  std::mutex mLock;

  std::string const mInstanceName;
  int32_t mLogLevel = 0;
  int32_t mCloseP1OverrideDebug = 0;
  int32_t mCloseP2OverrideDebug = 0;
  ZoomOverrideMode mZoomOverrideMode = ZoomOverrideMode::NONE;

  std::unordered_map<ZoomOverrideMode, std::unique_ptr<IZoomOverride>>
      zoomOverrideHelper;

  //  For all P1 get the same setting in getP1CropSetting
  //  using map to make sure sorted-key, and always remove smallest request
  std::map<uint32_t, std::pair<bool, ZoomOverrideP1Need>>
      mZoomOverrideP1Cached;

  std::map<uint32_t, SensorMap<uint32_t>> historySensorMode;
  std::map<uint32_t, std::set<StreamId_T>> p1StreamIds;
  SensorMap<std::map<uint8_t, MSize>> mvPhysicalMainYuvSize;
  SensorMap<std::map<int32_t, MSize>>
      mvSensorSize;  // sensorId, sensorMode, fullSize
};

};      // namespace Feature
};      // namespace NSCam
#endif  // FEATURE_COMMON_ZOOMOVERRIDE_ZOOMOVERRIDEMGR_H_
