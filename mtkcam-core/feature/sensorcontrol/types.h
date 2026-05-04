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

#ifndef FEATURE_SENSORCONTROL_TYPES_H_
#define FEATURE_SENSORCONTROL_TYPES_H_

#include <mtkcam-interfaces/def/SensorMap.h>
#include <mtkcam-interfaces/def/UITypes.h>

#include <vector>
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
/******************************************************************************
 *
 ******************************************************************************/
struct ParsedSensorStateResult {
  // online/offline list
  std::vector<uint32_t> vNeedOnlineSensorList;
  std::vector<uint32_t> vNeedOfflineSensorList;
  // online state
  std::vector<uint32_t> vStandbySensorIdList;
  std::vector<uint32_t> vResumeSensorIdList;
  std::vector<uint32_t> vStreamingSensorIdList;
  std::vector<uint32_t> vGotoStandbySensorIdList;
  std::vector<uint32_t> vActiveSensorIdList;
  //
  std::vector<uint32_t> vNeedPowerOnSensorList;
  std::vector<uint32_t> vNeedConfigP1List;
  std::vector<uint32_t> vUseSeamlessModeSensorList;

  SensorMap<int32_t> vSensorScenario;

  // store alternative crop region
  SensorMap<MRect> vAlternactiveCropRegion;
  SensorMap<MRect> vAlternactiveCropRegion_Cap;
  SensorMap<MRect> vAlternactiveCropRegion_3A;
  SensorMap<std::vector<int32_t>> vAlternactiveAfRegion;
  SensorMap<std::vector<int32_t>> vAlternactiveAeRegion;
  SensorMap<std::vector<int32_t>> vAlternactiveAwbRegion;

  // Low FPS
  std::vector<uint32_t> vLowFpsSensorIdList;
  SensorMap<std::vector<int32_t>> vSensorLowFpsRange;

  // based on current 3rd decision output master id.
  int32_t masterId = -1;
  // previous request master id
  int32_t previousMasterId = -1;
  // based on current 3rd decision output awb master id
  int32_t awbMasterId = -1;
  // based on current 3rd decision output ae master id
  int32_t aeMasterId = -1;
  // previous request awb master id
  int32_t previousAwbMasterId = -1;
  // previous request ae master id
  int32_t previousAeMasterId = -1;
  // previous request sync 3A master id
  int32_t previousSync3AMasterId = -1;
  // CustomZone sync3a master
  int32_t customSync3AMasterId = -1;
  // hint to allocate shared pool buffer
  uint32_t hintMinSharedStreamPoolSize = 1;

  ////// Control hint for policies
  // hint for resume done for special control, ex., force 3a sync
  std::vector<uint32_t> vResumeDoneList;
  // suspend strategy: standby or standby-kick; stream-off or stream-off kick
  bool isSuspendAbort = false;

  // buffer control
  bool isZoomRatioStable = false;
  uint32_t zoomRatioIdleCount = 0;

  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Utility
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  void clear3ARegion() {
    vAlternactiveAfRegion.clear();
    vAlternactiveAeRegion.clear();
    vAlternactiveAwbRegion.clear();
  }
  void clearCropRegion() {
    vAlternactiveCropRegion.clear();
    vAlternactiveCropRegion_Cap.clear();
    vAlternactiveCropRegion_3A.clear();
  }
  void resetOnOffSensor() {
    vNeedOnlineSensorList.clear();
    vNeedOfflineSensorList.clear();
    vResumeSensorIdList.clear();
  }
  bool isInitSetting() {
    return vAlternactiveCropRegion.empty();
  }

  bool operator==(const ParsedSensorStateResult& p) const {
    return
      (this->vNeedOnlineSensorList == p.vNeedOnlineSensorList) &&
      (this->vNeedOfflineSensorList == p.vNeedOfflineSensorList) &&
      (this->vStandbySensorIdList == p.vStandbySensorIdList) &&
      (this->vResumeSensorIdList == p.vResumeSensorIdList) &&
      (this->vStreamingSensorIdList == p.vStreamingSensorIdList) &&
      (this->vGotoStandbySensorIdList == p.vGotoStandbySensorIdList) &&
      (this->vActiveSensorIdList == p.vActiveSensorIdList) &&
      (this->vNeedPowerOnSensorList == p.vNeedPowerOnSensorList) &&
      (this->vNeedConfigP1List == p.vNeedConfigP1List) &&
      (this->vUseSeamlessModeSensorList == p.vUseSeamlessModeSensorList) &&
      (this->vSensorScenario == p.vSensorScenario) &&
      (this->vAlternactiveCropRegion == p.vAlternactiveCropRegion) &&
      (this->vAlternactiveCropRegion_Cap == p.vAlternactiveCropRegion_Cap) &&
      (this->vAlternactiveCropRegion_3A == p.vAlternactiveCropRegion_3A) &&
      (this->vAlternactiveAfRegion == p.vAlternactiveAfRegion) &&
      (this->vAlternactiveAeRegion == p.vAlternactiveAeRegion) &&
      (this->vAlternactiveAwbRegion == p.vAlternactiveAwbRegion) &&
      (this->vLowFpsSensorIdList == p.vLowFpsSensorIdList) &&
      (this->vSensorLowFpsRange == p.vSensorLowFpsRange) &&
      (this->masterId == p.masterId) &&
      (this->previousMasterId == p.previousMasterId) &&
      (this->awbMasterId == p.awbMasterId) &&
      (this->aeMasterId == p.aeMasterId) &&
      (this->previousAwbMasterId == p.previousAwbMasterId) &&
      (this->previousAeMasterId == p.previousAeMasterId) &&
      (this->previousSync3AMasterId == p.previousSync3AMasterId) &&
      (this->customSync3AMasterId == p.customSync3AMasterId) &&
      (this->hintMinSharedStreamPoolSize == p.hintMinSharedStreamPoolSize) &&
      (this->vResumeDoneList == p.vResumeDoneList) &&
      (this->isSuspendAbort == p.isSuspendAbort) &&
      (this->isZoomRatioStable == p.isZoomRatioStable) &&
      (this->zoomRatioIdleCount == p.zoomRatioIdleCount);
  }
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace sensorcontrol
};      // namespace NSCam
#endif  // FEATURE_SENSORCONTROL_TYPES_H_
