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
#ifndef INCLUDE_MTKCAM_CORE_THIRDPARTY_CUSTOMZONE_SENSORCONTROLDECISION_CUSTOMZONESENSORCONTROLDECISION_H_
#define INCLUDE_MTKCAM_CORE_THIRDPARTY_CUSTOMZONE_SENSORCONTROLDECISION_CUSTOMZONESENSORCONTROLDECISION_H_
//
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/thirdparty/core/sensorcontroldecision/SensorControlDecisionBase.h>
//
#include <memory>
#include <vector>
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
namespace decision {

class CustomZoneSensorControlDecision : public SensorControlDecisionBase {
 public:
  static auto create(const CreationInfo& creationInfo)
      -> std::shared_ptr<ISensorControlDecision>;

 public:
  explicit CustomZoneSensorControlDecision(const CreationInfo& creationInfo);
  virtual ~CustomZoneSensorControlDecision();

 public:
  auto init() -> bool override;
  auto getLaggingConfigureResult(
          int32_t& masterId,
          SensorMap<bool>& result) -> bool override;
  // configure time pre-power-on
  auto getPrePowerOnSensorList(
          std::vector<uint32_t>& vPowerOnSensorList) -> bool override;
  auto getPrePowerOffSensorList(std::vector<uint32_t> &vPowerOffSensorList)
      -> bool override;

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
  // request time
  auto decideNeedPowerOnSensors(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out,
          bool forceAll = false) -> bool override;

 private:
  auto parseCustomZoneCropRegion(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool;

  auto parseCustomZone3ARegion(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool;

  auto parseCustomZoneSensorStatus(
          SensorControlDecisionIn const& in,
          SensorControlDecisionOut& out) -> bool;

 private:
  // this decision can be mtk impl. or customer impl.
  std::shared_ptr<ISensorControlDecision> defaultDecision = nullptr;
  float sPreZoomRatio = .0f;
};
/******************************************************************************
 *
 ******************************************************************************/
};      // namespace decision
};      // namespace sensorcontrol
};      // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_THIRDPARTY_CUSTOMZONE_SENSORCONTROLDECISION_CUSTOMZONESENSORCONTROLDECISION_H_
