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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef HW_CAMSYS_RESOURCE_DECISION_EVALUATOR_RESOURCEEVALUATOR_H_
#define HW_CAMSYS_RESOURCE_DECISION_EVALUATOR_RESOURCEEVALUATOR_H_
//
#include <memory>
#include <vector>
#include <string>
#include <utility>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"
#include "hw/camsys/resource_decision/evaluator/validator/FeatureValidator.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class ResourceEvaluator {
 public:
  explicit ResourceEvaluator(int32_t const& logLevel);

 public:
  struct EvaluateResourceInputParams {
    int32_t deviceId = -1;
    std::vector<SensorId_T> sensorIds;
    SensorMap<SensorData> const* pDataMap;
    uint8_t availableRaws = 0;
    uint32_t specifiedRawNum = 0;
    uint32_t rawsBudget = 0;
    HardwareMode specifiedHwMode = HARDWARE_MODE_DEFAULT;
  };

  struct EvaluateResourceOutputParams {
    SessionType sessionType = SESSION_TYPE_NONE;
    uint8_t assignedRaws = 0;
    SensorMap<uint8_t> rawTable;
    SensorMap<ModeMap<HardwareMode>> hwModeTable;
    SensorMap<ModeMap<uint32_t>> slbSizeTable;
  };

  struct ResourceRequirement {
    uint8_t qualifiedRaws = 0;
    uint32_t requiredRawNum = 0;
    bool bInverseOrder = true;
    ResourceRequirement(
      uint8_t const& _qRaws, uint32_t const& _rNum, bool const& _bInv) :
      qualifiedRaws{_qRaws}, requiredRawNum{_rNum}, bInverseOrder{_bInv} {}
  };

 public:
  // Consider sensor feature limitation: 1. raws distribution, 2. hwMode setting
  auto evaluateResource(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams)
  -> void;

  auto hwModeDecision(
    SensorId_T const& sensorId,
    ModeData const& modeData,
    HardwareMode const& specHwMode)
  -> std::pair<HardwareMode, uint32_t>;

  // get raw based on current available resources in particular order
  // Note: for inverseOrder, take from weakest raw (e.g., C -> A)
  auto getResourceInOrder(
    uint8_t remainRaws,
    uint32_t requiredRawNum,
    bool const& inverseOrder = false)
  -> uint8_t;

  auto validateResource(
    uint8_t const& raws,
    SensorFeature const& feature)
  -> bool {
    return mpValidator->validateResource(raws, feature);
  }

  // query required raw num for input feature
  auto queryResourceRequirement(
    SensorFeature const& feature)
  -> uint32_t {
    return mpValidator->queryResourceRequirement(feature);
  }

  // query slb buffer size in MB unit
  auto querySlbBufferSize(
    uint32_t const& sensorId,
    FeatureHint const& featHint)
  -> uint32_t {
    return mpValidator->querySlbBufferSize(sensorId, featHint);
  }

  // transform: raws to raw num
  auto calculateRawNum(uint8_t raws)
  -> uint32_t;

  auto getUnionSensorFeature(ModeMap<ModeData> const& modeDataMap)
  -> SensorFeature;

  // show SensorFeature
  static auto toString(SensorFeature const feature)
  -> std::string;

 private:
  // check if input raws is a valid combination for input feature
  // <requiredRawNum, bInverseOrder>: (inverse = true): occupy from weakest raw
  auto getResourceRequirement(
    uint8_t const& raws,
    SensorFeature const& feature)
  -> ResourceRequirement;

  // Decide raw num based on budget, specified num, and required num
  auto decideRawNum(
    uint32_t const& requiredNum,
    uint32_t const& rawBudget,
    uint32_t const& specifiedRawNum,
    bool const bGetAllResource = true,
    bool const bApplySpecifiedRaw = true)
  -> uint32_t;

  // evaluate resource logic for different session types
  auto evaluateResource_RawSwitch(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams)
  -> void;

  auto evaluateResource_SingleCam(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams)
  -> void;

  auto evaluateResource_TurnKey(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams)
  -> void;

  auto evaluateResource_MultiCam(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams)
  -> void;

 private:
  int32_t mLogLevel = 0;
  std::shared_ptr<FeatureValidator> mpValidator;
};

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_EVALUATOR_RESOURCEEVALUATOR_H_
