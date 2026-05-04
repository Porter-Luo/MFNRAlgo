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

#ifndef FEATURE_SENSORCONTROL_SENSORCONTROLBEHAVIORMANAGER_H_
#define FEATURE_SENSORCONTROL_SENSORCONTROLBEHAVIORMANAGER_H_

#include <string>
#include <vector>
#include <unordered_map>
#include <memory>
#include <map>

#include "mtkcam-interfaces/def/SensorMap.h"

#include "mtkcam-interfaces/feature/sensorcontrol/types.h"
#include "mtkcam-interfaces/thirdparty/core/sensorcontroldecision/types.h"

#include "feature/sensorcontrol/types.h"
#include "pipeline/hwnode/MyUtils.h"

#include "mtkcam-interfaces/feature/sensorcontrol/ISyncFovMgr.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
class ISensorControlBehavior;
class SensorControlBehaviorManager {
using ParsedSensorStateResultT =
                      NSCam::sensorcontrol::ParsedSensorStateResult;

 public:
  struct CreationInfo {
    int32_t logLevel;
    std::vector<int32_t> vSensorId;
    SensorMap<uint32_t> vSensorMode;
    SensorMap<std::map<uint8_t, MSize>> vPhysicalMainYuvSize;
    CameraInfoMapT vCameraInfos;
    bool isPIPEnable = false;
  };

 public:
  struct Request {
    // todo need to review this parameters.
    ParsedSensorStateResult* parsedResult = nullptr;
    uint32_t requestNo = 0;
    const IMetadata* appControl = nullptr;
    int32_t masterId = -1;
    bool enableSyncAf = false;
    float zoomRatio = .0f;
    float focusDistance = .0f;
    bool isMtkDecision = false;
  };

 public:
  enum BEHAVIOR {
      Sync3A,
      FrameSync,
      SensorCrop,
  };
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Members.
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  int32_t getLoglevel() { return mStaticInfo->logLevel; }
  std::shared_ptr<CreationInfo const> mStaticInfo;

 public:
  SensorControlBehaviorManager(
              const SensorControlBehaviorManager::CreationInfo& creationInfo);
  ~SensorControlBehaviorManager();

 public:
  auto update(
              std::shared_ptr<SensorControlInfo> pSensorControlInfo,
              std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
              Request const& userData) -> bool;

 private:
  std::unordered_map<
                    BEHAVIOR,
                    std::shared_ptr<ISensorControlBehavior>>
                          mvBehaviorList;
  std::string const mInstanceName;
};

/******************************************************************************
 * Behavior interface
 ******************************************************************************/
class ISensorControlBehavior {
 public:
  ISensorControlBehavior() = default;
  virtual ~ISensorControlBehavior() = default;

 public:
  virtual auto update(
            std::shared_ptr<SensorControlInfo> pSensorControlInfo,
            std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
            SensorControlBehaviorManager::Request const& userData) -> bool = 0;
 public:
  std::string const mInstanceName;
};

/******************************************************************************
 *
 ******************************************************************************/
class Sync3ABehavior : public ISensorControlBehavior {
 public:
  struct CreationInfo {
    int32_t logLevel;
    std::vector<int32_t> vSensorId;
    bool isPIPEnable = false;
  };

 protected:
  int32_t getLoglevel() { return mStaticInfo->logLevel; }
  std::shared_ptr<CreationInfo const> mStaticInfo;

 public:
  Sync3ABehavior(
                const Sync3ABehavior::CreationInfo& creationInfo);
  virtual ~Sync3ABehavior() = default;

 public:
  auto update(
              std::shared_ptr<SensorControlInfo> pSensorControlInfo,
              std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
              SensorControlBehaviorManager::Request
                                        const& userData) -> bool override;

 private:
  SensorMap<bool> mvSensorSupportAfList;
  bool mbEnablePIPMode = false;
};

/******************************************************************************
 *
 ******************************************************************************/
class FrameSyncBehavior : public ISensorControlBehavior {
 public:
  struct CreationInfo {
    int32_t logLevel;
  };

 protected:
  int32_t getLoglevel() { return mStaticInfo->logLevel; }
  std::shared_ptr<CreationInfo const> mStaticInfo;

 public:
  FrameSyncBehavior(
                const FrameSyncBehavior::CreationInfo& creationInfo);
  virtual ~FrameSyncBehavior() = default;

 public:
  auto update(
              std::shared_ptr<SensorControlInfo> pSensorControlInfo,
              std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
              SensorControlBehaviorManager::Request
                                        const& userData) -> bool override;
};

/******************************************************************************
 *
 ******************************************************************************/
class SensorCropBehavior : public ISensorControlBehavior {
 public:
  struct CreationInfo {
    int32_t logLevel;
    std::vector<int32_t> vSensorId;
    SensorMap<uint32_t> vSensorMode;
    SensorMap<std::map<uint8_t, MSize>> vPhysicalMainYuvSize;
    CameraInfoMapT vCameraInfos;
  };

 protected:
  int32_t getLoglevel() { return mStaticInfo->logLevel; }
  std::shared_ptr<CreationInfo const> mStaticInfo;

 public:
  SensorCropBehavior(
                const SensorCropBehavior::CreationInfo& creationInfo);
  virtual ~SensorCropBehavior() = default;

 public:
  auto update(
              std::shared_ptr<SensorControlInfo> pSensorControlInfo,
              std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
              SensorControlBehaviorManager::Request
                                        const& userData) -> bool override;

 private:
  auto updateSensorCrop(
              std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
              SensorControlBehaviorManager::Request const& userData) -> bool;
  auto updateSensor3ARegion(
              std::shared_ptr<PhysicalCropControlInfo> pPhysicalCropControlInfo,
              SensorControlBehaviorManager::Request const& userData) -> bool;
  auto getSensorCropRect(
              int32_t sensorId,
              SensorMap<MRect> const& vCropRegion,
              MRect &cropRect) -> bool;
  auto getSensor3ARegion(
              int32_t sensorId,
              SensorMap<std::vector<MINT32>> const& v3aRegionMap,
              std::vector<MINT32>& v3aRegion) -> bool;

  // check P1 crop TG crop limitation
  auto isValidCropToSensorSize(
              int32_t sensorId,
              MRect const& tgCropRect) -> bool;
  auto checkP1Limitation(
              int32_t sensorId,
              uint16_t port,
              MRect& cropRect) -> bool;

 private:
  auto convertToTgDomain(int32_t sensorId, MRect const &srcRect,
                    MRect &dstRect, bool fixAspectRatio = false) -> bool;
  auto buildTransformMatrix(std::vector<int32_t> sensorIdList,
                             SensorMap<uint32_t> sensorModeList) -> bool;
  auto cropRectByPreviewRatio(MRect &tgCropRect) -> bool;
  auto is3ARoiAllZeros(std::vector<MINT32> const &v3aRegion) -> bool;

 private:
  // transform active domain to sensor domain
  SensorMap<NSCam::v3::simpleTransform> mvSimpleTransform;
  int32_t fSyncFovProp;
  SensorMap<MRect> mvActiveArrayRegion;
  SensorMap<MSize> mvSensorSize;
  bool mIsUseHwTrans = false;
  float mZoomRatio = .0f;
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace sensorcontrol
};      // namespace NSCam
#endif  // FEATURE_SENSORCONTROL_SENSORCONTROLBEHAVIORMANAGER_H_
