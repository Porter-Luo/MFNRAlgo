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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_THIRDPARTY_MTK_SENSORCONTROLDECISION_MTKSENSORCONTROLDECISION_H_
#define INCLUDE_MTKCAM_CORE_THIRDPARTY_MTK_SENSORCONTROLDECISION_MTKSENSORCONTROLDECISION_H_
//
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/hw/IGenericContainer.h>
#include <mtkcam-interfaces/thirdparty/core/sensorcontroldecision/SensorControlDecisionBase.h>
#include <mtkcam-core/thirdparty/mtk/MtkFovAlignStreamingData.h>
#include <mtkcam-interfaces/pipeline/stream/IStreamBuffer.h>
//
#include <memory>
#include <vector>
#include <set>
using mcam::IImageBuffer;
//
#include "../../../../../../libcamera_feature/libsat_lib/libcamalgo.sat/include/MTKSat.h"
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
namespace decision {

class MtkSensorControlDecision : public SensorControlDecisionBase {
 public:
  static auto create(const CreationInfo& creationInfo)
      -> std::shared_ptr<ISensorControlDecision>;

 public:
  explicit MtkSensorControlDecision(const CreationInfo& creationInfo);
  virtual ~MtkSensorControlDecision();

 public:
  auto init() -> bool override;
  // configure
  auto getLaggingConfigureResult(MRect const& cropRegion,
                                 int32_t& masterId,
                                 SensorMap<bool>& result) -> bool override;

  // configure
  auto getPrePowerOnSensorList(
          std::vector<uint32_t>& vPowerOnSensorList) -> bool override;

  auto getPrePowerOffSensorList(
          std::vector<uint32_t>& vPowerOffSensorList) -> bool override;

  // request
  auto doDecision(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool override;

  auto uninit() -> bool override;

  // called by doDecision
  auto initDecisionParams(
          SensorControlDecisionIn const& in) -> bool override;

  auto decideSensorCropRegion(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool override;

  auto decideSensor3ARegion(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool override;

  auto decideSensorStatus(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool override;

 private:
  auto decideNeedPowerOnSensors(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out,
          bool forceAll = false) -> bool override;

 private:
  // Use logical control, convert app crop to physical sensor
  auto convertAppCropRegionForEachSensor(
          SensorControlDecisionParams const& in,
          SensorControlDecisionOut& out) -> bool;

  // Use physical control, parse physical crop
  auto setPhysicalCropRegionForEachSensor(
          SensorControlDecisionParams const& in,
          SensorControlDecisionOut& out) -> bool;

  // Use physical control, convert logical 3A ROI to sensor
  auto convert3ARegionsForEachSensor(
          SensorControlDecisionParams const& in,
          SensorControlDecisionOut& out) -> bool;

  // Use physical control, parse physical 3A ROI
  auto setPhysical3ARegionForEachSensor(
        SensorControlDecisionParams const& in,
        SensorControlDecisionOut& out) -> bool;

  auto doSensorControlZoom(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool;

  auto doSensorControlAlwaysStreaming(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool;

  auto isUltraTeleValid(
          SensorControlDecisionIn const& in,
          int32_t& ultraTeleSensorId) -> bool;

  auto isTeleValid(
          SensorControlDecisionIn const& in,
          int32_t& teleSensorId) -> bool;

  auto isUltrawideValid(
          SensorControlDecisionIn const& in,
          int32_t& uwSensorId) -> bool;
  /*
   * For some scenario, sensors may be unavailable, ex., 4k recording
   */
  auto getAvailableSensorList() -> std::vector<int32_t>;

  auto adjustVSDoFRatio(
          SensorControlDecisionParams const& in,
          float& adjZoomRatio) -> bool;

  auto initMtkSat() -> bool;

  void inSensorZoomControlToMtkSat(
      SAT_SENSOR_STATUS &reqInfo);

  auto doMtkSat(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool;

  void inSensorZoomResultFromMtkSat(
      SAT_SENSOR_CONTROL_RESULT &mtkScResult,
      SensorControlDecisionOut &out);

 private:
  uint32_t mDecisionMaxStreamingNum = 0;
  uint32_t mHwMaxStreamingNum = 0;
  uint32_t mFps = 0;
  float mPreviousZoomRatio = 1.0f;
  int32_t mPreviousMasterId = INVALID_SENSOR;
  std::vector<uint32_t> mPreviousSeamlessSensorList;
  std::set<uint32_t> mForceDisableSensorSet;

  std::shared_ptr<NSCam::IGenericContainer<
      std::shared_ptr<NSCam::v3::MtkFovAlignStreamingData>>::Reader>
      mpMtkSatReader;

  std::shared_ptr<NSCam::IGenericContainer<
      std::shared_ptr<NSCam::v3::Sat_Zoom_Data>>::Writer>
      mpMtkSatZoomWriter;

  MTKSat* mtkSatPtr = nullptr;
  SAT_INIT_PARAM_STRUCT_SENSOR_CONTROL initParam = {};
  std::shared_ptr<IImageBuffer> eisWarpMap = nullptr;
  // config working memory
  int* paMtkSensorList = nullptr;
  P_SAT_INPUT_SENSOR_INFO paMtkSensorInfo = nullptr;
  P_SAT_INPUT_MARGIN paMtkMarginInfo = nullptr;
  void* pMtkWorkBuf = nullptr;

  // request working memory
  P_SAT_SENSOR_CONTROL_INFO paMtkReqInfo = nullptr;
  P_SAT_SENSOR_STATUS paMtkSensorStatus = nullptr;
  P_SAT_SENSOR_CONTROL_RESULT paMtkSensorCtrlRst = nullptr;
};
/******************************************************************************
 *
 ******************************************************************************/
};      // namespace decision
};      // namespace sensorcontrol
};      // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_THIRDPARTY_MTK_SENSORCONTROLDECISION_MTKSENSORCONTROLDECISION_H_
