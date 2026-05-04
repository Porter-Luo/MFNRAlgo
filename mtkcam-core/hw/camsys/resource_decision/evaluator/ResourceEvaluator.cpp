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

#define LOG_TAG "MtkCam/ResourceEvaluator"
//
#include "hw/camsys/resource_decision/evaluator/ResourceEvaluator.h"
//
#include <vector>
#include <deque>
#include <utility>
#include <memory>
#include <string>
//
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/feature/pip/PIPInfo.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGE(__VA_ARGS__); } }while(0)

using NSCam::camsys::pipemgr::isp7::NO_SENSOR;

namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
ResourceEvaluator::ResourceEvaluator(
    int32_t const& logLevel) : mLogLevel(logLevel) {
  mpValidator = std::make_shared<FeatureValidator>();
  CAM_ULOGM_ASSERT(mpValidator != nullptr, "Failed to get Validator, check!");
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::getUnionSensorFeature(
    ModeMap<ModeData> const& modeDataMap) -> SensorFeature {
  SensorFeature sensorFeature = SensorFeature::NONE;
  for (auto const& [mode, modeData] : modeDataMap) {
    sensorFeature = (sensorFeature | modeData.featureHint.sensorFeature);
  }
  return sensorFeature;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::evaluateResource_RawSwitch(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams) -> void {
  MY_LOGD("SessionType: Raw Switch");
  CAM_ULOGM_ASSERT(inputParams.specifiedRawNum <= 1,
    "Raw Switch with specifiedRawNum: %u is invalid! "
    "PLEASE CHECK USER'S SETTING! (Do adb cmds meet expectation?)",
    inputParams.specifiedRawNum);
  // validate if scenario meets expectation for raw-switch case
  auto const& dataMap = *(inputParams.pDataMap);
  auto const& avaRaws = inputParams.availableRaws;
  auto const& rawsBudget = inputParams.rawsBudget;
  for (auto const& id : inputParams.sensorIds) {
    auto const& feature = getUnionSensorFeature(dataMap.at(id).modeDataMap);
    auto const& [qualifiedRaws, requiredNum, bInv] =
      getResourceRequirement(avaRaws, feature);
    // invalid to combine with features that require multiple raws (e.g., rgbw)
    CAM_ULOGM_ASSERT(requiredNum == 1,
      "Raw Switch, but require %u raws", requiredNum);
    // for raw switch, each sensor & raw should be treated equally
    CAM_ULOGM_ASSERT((qualifiedRaws == avaRaws),
      "Raw Switch with restricted feature: %s", toString(feature).c_str());
  }
  // Assign weakest raws from available raw candidates consider raws budget
  auto& assignedRaws = outputParams.assignedRaws;
  assignedRaws = (rawsBudget >= calculateRawNum(avaRaws)) ? avaRaws :
                  getResourceInOrder(avaRaws, rawsBudget, true);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::evaluateResource_SingleCam(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams) -> void {
  MY_LOGD("SessionType: SingleCam");
  // decide raws distribution: consider adb cmd, raws budget, sensor feature
  auto const& dataMap = *(inputParams.pDataMap);
  auto const& specRawNum = inputParams.specifiedRawNum;
  auto const& modeDataMap = dataMap.at(inputParams.sensorIds[0]).modeDataMap;
  auto const& feature = getUnionSensorFeature(modeDataMap);
  // record of current resource info
  auto rawsBudget = inputParams.rawsBudget;
  auto remainRaws = inputParams.availableRaws;
  // output result
  auto& rawTable = outputParams.rawTable;
  auto& assignedRaws = outputParams.assignedRaws;
  // get normal sensor & assign raw_c to m2m sensor if required
  auto const& sensorId = [&, this]() {
    uint32_t normalSensorNum = 0;
    SensorId_T normalSensor = NO_SENSOR;
    for (auto const& id : inputParams.sensorIds) {
      if (id == NO_SENSOR) {
        // take weakest raws for m2m sensor
        auto raws = getResourceInOrder(remainRaws, 1, true);
        remainRaws &= (~raws);
        rawsBudget -= 1;
        // update output results
        rawTable[id] = raws;
        assignedRaws |= raws;
        MY_LOGD("Assign raws(%u) to sensorId(%u)", raws, id);
      } else {
        normalSensor = id;
        normalSensorNum++;
      }
    }
    CAM_ULOGM_ASSERT(normalSensorNum == 1,
      "Expect 1 normal sensor but received %u, check!", normalSensorNum);
    return normalSensor;
  }();
  // check if meets the expectation of feature limitation
  auto [qualifiedRaws, requiredNum, bInv] =
    getResourceRequirement(remainRaws, feature);
  auto const qualifiedRawNum = calculateRawNum(qualifiedRaws);
  CAM_ULOGM_ASSERT(requiredNum <= rawsBudget,
                  "(%s): Require %u raws, with budget = %u",
                  toString(feature).c_str(), requiredNum, rawsBudget);
  CAM_ULOGM_ASSERT((specRawNum == 0) || (requiredNum <= specRawNum),
    "(%s): Require %u raws, with specifiedRawNum = %u, "
    "PLEASE CHECK USER'S SETTING! (Do adb cmds meet expectation?)",
    toString(feature).c_str(), requiredNum, specRawNum);
  CAM_ULOGM_ASSERT((specRawNum == 0) || (qualifiedRawNum >= specRawNum),
    "(%s): QualifiedRawNum = %u, but specifiedRawNum = %u, "
    "PLEASE CHECK USER'S SETTING! (Do adb cmds meet expectation?)",
    toString(feature).c_str(), qualifiedRawNum, specRawNum);
  // for rgbw case, MUST apply 2 raws => assign rawNum as "requiredNum"
  // TODO(MTK): consider feature limitation: e.g., raw_c do NOT support 3-exp
  bool getAllRaws = true;
  if ((feature & SensorFeature::RGBW) != SensorFeature::NONE) {
    getAllRaws = false;
    // TODO(MTK): Should be removed when driver supports BC
    bInv = false;
  }
  auto budget = (rawsBudget <= qualifiedRawNum) ? rawsBudget : qualifiedRawNum;
  auto rawNum = decideRawNum(requiredNum, budget, specRawNum, getAllRaws);
  auto const raws = getResourceInOrder(qualifiedRaws, rawNum, bInv);
  // fill in result to output params
  assignedRaws |= raws;
  rawTable[sensorId] = raws;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::evaluateResource_TurnKey(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams) -> void {
  MY_LOGD("SessionType: TurnKey");
  auto const& sensorIds = inputParams.sensorIds;
  auto const& dataMap = *(inputParams.pDataMap);
  auto const& specRawNum = inputParams.specifiedRawNum;
  // record of current resource info
  auto rawsBudget = inputParams.rawsBudget;
  auto remainRaws = inputParams.availableRaws;
  // output params
  auto& rawTable = outputParams.rawTable;
  auto& assignedRaws = outputParams.assignedRaws;
  // Get possible raws and update the resource info & output params
  auto occupyRaws = [&](SensorId_T const& id, uint8_t const& qualifiedRaws,
                        uint32_t const& reqRawNum, bool const& bInv) {
    CAM_ULOGM_ASSERT(rawsBudget >= reqRawNum,
      "required raw num(%u), but budget = %u, check!", reqRawNum, rawsBudget);
    auto raws = getResourceInOrder(qualifiedRaws, reqRawNum, bInv);
    // update resources info after acquiring raws
    remainRaws &= (~raws);
    rawsBudget -= reqRawNum;
    // update output results
    rawTable[id] = raws;
    assignedRaws |= raws;
    MY_LOGD("Assign raws(%u) to sensorId(%u)", raws, id);
  };
  // get masterId for TKVsDoF
  SensorId_T masterId = [&]() {
    for (auto const& id : sensorIds) {
      if (dataMap.at(id).bIsMaster) return id;
    }
    CAM_ULOGM_ASSERT(false, "masterId is not found, check!");
    return (SensorId_T)0;
  }();
  // get valid resource for slave cams
  for (auto const& id : sensorIds) {
    // skip master
    if (id == masterId) continue;
    auto const& feature = getUnionSensorFeature(dataMap.at(id).modeDataMap);
    auto const& [qualifiedRaws, requiredNum, bInv] =
      getResourceRequirement(remainRaws, feature);
    // check specified raw num
    CAM_ULOGM_ASSERT((specRawNum == 0) || (requiredNum <= specRawNum),
                      "%s: Required raw num(%u) > specified raw num(%u)!",
                      toString(feature).c_str(), requiredNum, specRawNum);
    occupyRaws(id, qualifiedRaws, requiredNum, bInv);
  }
  // get valid resource for master
  CAM_ULOGM_ASSERT(remainRaws != 0, "VSDOF: MasterCam is out of resource");
  auto const& feature = getUnionSensorFeature(dataMap.at(masterId).modeDataMap);
  auto const& [qualifiedRaws, requiredNum, bInv] =
    getResourceRequirement(remainRaws, feature);
  auto const qualifiedRawNum = calculateRawNum(qualifiedRaws);
  auto budget = (rawsBudget <= qualifiedRawNum) ? rawsBudget : qualifiedRawNum;
  auto rawNum = decideRawNum(requiredNum, budget, specRawNum);
  occupyRaws(masterId, qualifiedRaws, rawNum, bInv);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::evaluateResource_MultiCam(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams) -> void {
  MY_LOGD("SessionType: MultiCam");
  auto const& sensorIds = inputParams.sensorIds;
  auto const& dataMap = *(inputParams.pDataMap);
  auto const& specRawNum = inputParams.specifiedRawNum;
  // record of current resource info
  auto rawsBudget = inputParams.rawsBudget;
  auto remainRaws = inputParams.availableRaws;
  // output result
  auto& rawTable = outputParams.rawTable;
  auto& assignedRaws = outputParams.assignedRaws;
  // Get possible raws and update the resource info & output params
  auto occupyRaws = [&](SensorId_T const& id, uint8_t const& qualifiedRaws,
                        uint32_t const& reqRawNum, bool const& bInv) {
    CAM_ULOGM_ASSERT(rawsBudget >= reqRawNum,
      "required raw num(%u), but budget = %u, check!", reqRawNum, rawsBudget);
    auto raws = getResourceInOrder(qualifiedRaws, reqRawNum, bInv);
    // update resources info after acquiring raws
    remainRaws &= (~raws);
    rawsBudget -= reqRawNum;
    // update output results
    rawTable[id] = raws;
    assignedRaws |= raws;
    MY_LOGD("Assign raws(%u) to sensorId(%u)", raws, id);
  };
  // categorize sensors by feature mode
  std::vector<SensorId_T> m2mSensorIds, normalSensorIds;
  for (auto const& id : sensorIds) {
    if (id == NO_SENSOR) {
      m2mSensorIds.push_back(id);
    } else {
      normalSensorIds.push_back(id);
    }
  }
  // NO_SENSOR: take weakest raw
  for (auto const& id : m2mSensorIds) {
    occupyRaws(id, remainRaws, 1 /* reqRawNum */, true /* bInv */);
  }
  // normal sensor: occupy raw based on sensor feature
  auto meetSpecifiedRule = false;
  for (auto const& id : normalSensorIds) {
    auto const& feature = getUnionSensorFeature(dataMap.at(id).modeDataMap);
    auto [qualifiedRaws, requiredNum, bInv] =
      getResourceRequirement(remainRaws, feature);
    auto rawNum = decideRawNum(requiredNum, rawsBudget, specRawNum,
                               false /* bGetAllResource */, !meetSpecifiedRule);
    // for multicam, select only one sensor to meet specifiedRawNum
    if (rawNum == specRawNum) {
      meetSpecifiedRule = true;
    }
    occupyRaws(id, qualifiedRaws, rawNum, bInv);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::hwModeDecision(
    SensorId_T const& sensorId,
    ModeData const& modeData,
    HardwareMode const& specHwMode) -> std::pair<HardwareMode, uint32_t> {
  // <hwMode, slbSize>
  std::pair<HardwareMode, uint32_t> result = {HARDWARE_MODE_DEFAULT, 0};
  auto const& featureHint = modeData.featureHint;
  auto const& userSpecHwMode = modeData.hardWareMode;
  auto hwMode = (specHwMode != HARDWARE_MODE_DEFAULT) ? specHwMode :
                mpValidator->queryHwModeLimitation(featureHint, sensorId);
  if (userSpecHwMode == HARDWARE_MODE_DEFAULT) {
    result.first = hwMode;
  } else if (hwMode == HARDWARE_MODE_DEFAULT) {
    result.first = userSpecHwMode;
  } else {
    CAM_ULOGM_ASSERT(userSpecHwMode == hwMode,
      "userSpecHwMode(%d) does NOT match limited hwMode(%d), check!",
      userSpecHwMode, hwMode);
    result.first = hwMode;
  }
  result.second = (sensorId != NO_SENSOR) ?
    mpValidator->querySlbBufferSize(sensorId, featureHint) : 0;
  return result;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::evaluateResource(
    EvaluateResourceInputParams const& inputParams,
    EvaluateResourceOutputParams& outputParams) -> void {
  auto const& deviceId  = inputParams.deviceId;
  auto const& sensorIds = inputParams.sensorIds;
  auto const& dataMap = *(inputParams.pDataMap);
  auto const& rawsBudget = inputParams.rawsBudget;
  auto const& specRawNum = inputParams.specifiedRawNum;
  auto const& specHwMode = inputParams.specifiedHwMode;
  // initialize output raws = 0 for each sensor
  auto& rawTable = outputParams.rawTable;
  // categorize sensors by feature mode
  uint32_t availableRawNum = rawsBudget;
  uint32_t normalSensorNum = sensorIds.size();
  for (auto const& id : sensorIds) {
    rawTable[id] = 0;
    if (id == NO_SENSOR) {
      MY_LOGD_IF(mLogLevel, "Has m2m sensor, occupy one raw");
      availableRawNum -= 1;
      normalSensorNum -= 1;
    }
    CAM_ULOGM_ASSERT(dataMap.find(id) != dataMap.end(),
                    "Data for SensorId(%u) is NOT found, check!", id);
    CAM_ULOGM_ASSERT(dataMap.at(id).modeDataMap.size() > 0,
                    "Empty ModeDataMap for SensorId(%u), check!", id);
  }
  // check if specified raw setting meets expectation
  if (sensorIds.size() <= rawsBudget) {
    int32_t maxPossibleRawsCnt = rawsBudget - sensorIds.size() + 1;
    CAM_ULOGM_ASSERT(maxPossibleRawsCnt >= specRawNum,
      "Max possible raw for one sensor is %d, but specified %u raws! "
      "(sensor num = %u, raws budget = %u) "
      "PLEASE CHECK USER'S SETTING! (Do adb cmds meet expectation?)",
      maxPossibleRawsCnt, specRawNum,
      static_cast<uint32_t>(sensorIds.size()), rawsBudget);
  }
  // evaluate resource for raws distribution based on session type
  MY_LOGD_IF(mLogLevel, "Raws Distribution");
  if (normalSensorNum > availableRawNum) {
    evaluateResource_RawSwitch(inputParams, outputParams);
    outputParams.sessionType = SESSION_TYPE_RAW_SWITCH;
  } else if (normalSensorNum == 1) {
    evaluateResource_SingleCam(inputParams, outputParams);
    outputParams.sessionType = SESSION_TYPE_SINGLE_CAM;
  } else if (normalSensorNum == availableRawNum) {
    evaluateResource_MultiCam(inputParams, outputParams);
    outputParams.sessionType = SESSION_TYPE_MULTI_CAM;
  } else {  // sensorNum < rawNum
    evaluateResource_TurnKey(inputParams, outputParams);
    outputParams.sessionType = SESSION_TYPE_TURNKEY;
  }
  // evaluate resource for hwMode consider sensor feature limitation
  MY_LOGD_IF(mLogLevel, "HardwareMode Decision");
  auto& hwModeTable = outputParams.hwModeTable;
  auto& slbSizeTable = outputParams.slbSizeTable;
  for (auto const& [id, sensorData] : dataMap) {
    for (auto const& [mode, modeData] : sensorData.modeDataMap) {
      auto const& [hwMode, slbSize] = hwModeDecision(id, modeData, specHwMode);
      hwModeTable[id][mode] = hwMode;
      slbSizeTable[id][mode] =
        (sensorData.modeDataMap.size() == 1) ? slbSize : 0;
      MY_LOGD("SensorId(%u), Mode(%d), featureHint(%s), HwMode(%u), slb(%u)",
              id, mode, modeData.featureHint.toStr().c_str(),
              hwModeTable[id][mode], slbSizeTable[id][mode]);
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::getResourceInOrder(
    uint8_t remainRaws,
    uint32_t requiredRawNum,
    bool const& inverseOrder) -> uint8_t {
  // Original order: RAW_A -> RAW_C, Inverse order: RAW_C -> RAW_A
  int32_t bit = 0;
  std::deque<uint8_t> rawQueue;
  while (remainRaws) {
    if ((remainRaws & 0x1) > 0) {
      rawQueue.push_back(1 << bit);
    }
    bit++;
    remainRaws >>= 1;
  }
  // check if out of resource
  if (rawQueue.size() < requiredRawNum) {
    int32_t queueSize = rawQueue.size();
    CAM_ULOGM_ASSERT(false, "Required %u raws, but only %d available raws",
                     requiredRawNum, queueSize);
    return 0;
  }
  uint8_t resource = 0;
  // rawQueue Order: RAW_A -> RAW_C
  while (requiredRawNum > 0) {
    if (inverseOrder) {
      resource |= rawQueue.back();
      rawQueue.pop_back();
    } else {
      resource |= rawQueue.front();
      rawQueue.pop_front();
    }
    requiredRawNum--;
  }
  return resource;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::getResourceRequirement(
    uint8_t const& raws,
    SensorFeature const& feature) -> ResourceRequirement {
  // 1. check if valid raw combination exists for input feature
  CAM_ULOGM_ASSERT(mpValidator->validateResource(raws, feature),
                   "Invalid resource (%u) for %s",
                   static_cast<uint32_t>(raws), toString(feature).c_str());
  // 2. decide required raw num & occupy order
  ResourceRequirement requirement(
    mpValidator->queryQualifiedRaws(raws, feature),
    mpValidator->queryResourceRequirement(feature),
    mpValidator->queryResourceOccupyOrder(feature));
  return requirement;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::calculateRawNum(uint8_t raws) -> uint32_t {
  // Each bit stands for an individual raw: calculate the num of "bit 1"
  uint32_t rawNum = 0;
  while (raws) {
    raws &= raws - 1;
    rawNum += 1;
  }
  return rawNum;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::decideRawNum(
    uint32_t const& requiredNum,
    uint32_t const& rawBudget,
    uint32_t const& specifiedRawNum,
    bool const bGetAllResource,
    bool const bApplySpecifiedRaw) -> uint32_t {
  uint32_t rawNum = 0;
  // raw num NOT specified
  if (specifiedRawNum <= 0) {
    rawNum = bGetAllResource ? rawBudget : requiredNum;
  } else {
    // TODO(MTK): warning except for assert?
    CAM_ULOGM_ASSERT(requiredNum <= specifiedRawNum,
        "Require at least %u raws, but specified raw num= %u! "
        "PLEASE CHECK USER'S SETTING! (Do adb cmds meet expectation?)",
        requiredNum, specifiedRawNum);
    if (bApplySpecifiedRaw) {
      rawNum = specifiedRawNum;
    } else {
      uint32_t upperBound = (specifiedRawNum > rawBudget) ?
                        rawBudget : specifiedRawNum;
      rawNum = bGetAllResource ? upperBound : requiredNum;
    }
  }
  MY_LOGD_IF(mLogLevel, "Assigned(%u): required(%u), budget(%u), specified(%u)",
             rawNum, requiredNum, rawBudget, specifiedRawNum);
  return rawNum;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceEvaluator::toString(SensorFeature const feature)
    -> std::string {
  std::string featMsg = "SensorFeature: ";
  auto hasTargetFeature = [&](SensorFeature const& source,
                             SensorFeature const& target) {
    return (source & target) != SensorFeature::NONE;
  };
  auto addFeature = [&](std::string feat) {
    if (featMsg != "SensorFeature: ")
      featMsg += " | ";
    featMsg += feat;
  };
  if (feature == SensorFeature::NONE) {
    MY_LOGE("Unexpected SensorFeature::NONE, check!");
    featMsg += "NONE";
    return featMsg;
  }
  if (hasTargetFeature(feature, SensorFeature::NORMAL))
    addFeature("NORMAL");
  if (hasTargetFeature(feature, SensorFeature::HDR_MSTREAM_2EXP))
    addFeature("HDR_MSTREAM_2EXP");
  if (hasTargetFeature(feature, SensorFeature::HDR_STAGGER_2EXP))
    addFeature("HDR_STAGGER_2EXP");
  if (hasTargetFeature(feature, SensorFeature::HDR_STAGGER_3EXP))
    addFeature("HDR_STAGGER_3EXP");
  if (hasTargetFeature(feature, SensorFeature::HDR_DCG_2EXP))
    addFeature("HDR_DCG_2EXP");
  if (hasTargetFeature(feature, SensorFeature::HDR_DCG_3EXP))
    addFeature("HDR_DCG_3EXP");
  if (hasTargetFeature(feature, SensorFeature::HDR_LBMF_2EXP))
    addFeature("HDR_LBMF_2EXP");
  if (hasTargetFeature(feature, SensorFeature::HDR_LBMF_3EXP))
    addFeature("HDR_LBMF_3EXP");
  if (hasTargetFeature(feature, SensorFeature::RGBW))
    addFeature("RGBW");
  if (hasTargetFeature(feature, SensorFeature::SMVR))
    addFeature("SMVR");
  return featMsg;
}
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
