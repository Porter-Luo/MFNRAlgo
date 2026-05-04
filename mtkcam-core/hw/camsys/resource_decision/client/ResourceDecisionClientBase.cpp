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

#define LOG_TAG "MtkCam/ResourceDecisionClientBase"
//
#include "hw/camsys/resource_decision/client/ResourceDecisionClientBase.h"
//
#include <vector>
#include <utility>
#include <mutex>
#include <memory>
#include <algorithm>
#include <string>
//
#include "cutils/properties.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/feature/pip/PIPInfo.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"
#include "hw/camsys/resource_decision/ResourceDecisionImp.h"
#include "hw/camsys/resource_decision/client/generator/TryBuildParamGeneratorBasic.h"
#include "hw/camsys/resource_decision/client/generator/TryBuildParamGeneratorPerf.h"
#include "hw/camsys/resource_decision/client/generator/TryBuildParamGeneratorPerfEnhanced.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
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

namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
ResourceDecisionClientBase::ResourceDecisionClientBase(
    uint32_t const& clientId,
    std::vector<SensorId_T> const& sensorIds,
    std::shared_ptr<ResourceDecisionImp> pDecision)
    : mId(clientId), mSensorIds(sensorIds), mpDecision(pDecision) {
  // log level
  mLogLevel = pDecision->getLogLevel();
  // resource evaluator
  mpEvaluator = std::make_shared<ResourceEvaluator>(mLogLevel);
  CAM_ULOGM_ASSERT(mpEvaluator != nullptr,
                   "Failed to get ResourceEvaluator, check!");
  // Specify Hardware Mode for testing
  auto forceHwMode = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.p1.hwmode", 0);
  if (forceHwMode > 0) {
    mSpecifiedHwMode = static_cast<HardwareMode>(forceHwMode);
    MY_LOGD("Force Hardware Mode: %d", forceHwMode);
  }
  // Specify Raw Num for bit-true: e.g., to force twin, assign 2
  auto forceRawNum = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.resourcedecision.specifyRawNum", 0);
  if (forceRawNum > 0) {
    mSpecifiedRawNum = forceRawNum;
    MY_LOGD("Specify Raw Num: %d", forceRawNum);
  }
  {
    // check if specified raw num is valid
    auto pPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
    CAM_ULOGM_ASSERT(pPipeMgr != nullptr, "get pPipeMgr fail");
    auto pPipeCapability = pPipeMgr->getCapabilityConsultant();
    CAM_ULOGM_ASSERT(pPipeCapability != nullptr, "get pPipeCapability fail");
    auto maxRawNum = pPipeCapability->queryMaxRawNum();
    CAM_ULOGM_ASSERT(maxRawNum >= mSpecifiedRawNum,
      "Platform Capability: maxRawNum(%u) < specifiedRawNum(%u), "
      "PLEASE CHECK USER'S SETTING! (Do adb cmds meet expectation?)",
      maxRawNum, mSpecifiedRawNum);
  }
  // assign raw for each sensor for SAT testing
  char value[PROPERTY_VALUE_MAX];
  NSCam::Utils::Properties::property_get(
    "vendor.debug.camera.resourcedecision.assignRaw", value, "default");
  mRawAssignment = value;
  // raw assignment & specify raw num should NOT be on simultaneously
  CAM_ULOGM_ASSERT(
    !((mSpecifiedRawNum > 0) && (mRawAssignment.compare("default") != 0)),
    "Raw Assignment(%s) + Specify Raw Num(%u) is unexpected!",
    mRawAssignment.c_str(), mSpecifiedRawNum);
  // handle isp clk special cases due to iMax limitation
  mbSkipIspFreqCheck = NSCam::Utils::Properties::property_get_bool(
    "vendor.debug.camera.resourcedecision.skip_freq_check", false);
  MY_LOGI_IF(mbSkipIspFreqCheck, "skip ISP freq check, might violate iMax!");
  // set platform specification
  setupPlatformSpecification(PLATFORM_NUM);
  // tryBuild param generator
  auto policy = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.resourcedecision.policy_type", 0);
  MY_LOGE_IF(!createTryBuildParamGenerator(policy),
             "Failed to create TryBuildParamGenerator, check!");
  // isPIP
  mbHasMultipleUsers = NSCam::PIPInfo::getInstance().isConcurrentStreaming();
  mbEnableSlb = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.rd.enableSlb", 0);
  // workaround for disabling slb
  if (mbEnableSlb) {
    char model[100] = {'\0'};
    NSCam::Utils::Properties::property_get("ro.product.model", model, "0");
    if (::strcmp(model, "k6989v1_64_vb_aging") == 0 ||
        ::strcmp(model, "k6989v1_64_2ch_vb_aging") == 0) {
      MY_LOGD("special load doesn't support slb");
      mbEnableSlb = 0;
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
ResourceDecisionClientBase::~ResourceDecisionClientBase() {
  std::lock_guard<std::mutex> _lk(mLock);
  MY_LOGD_IF(mLogLevel, "~dtor of clientId(%u)", mId);
  // free client from ResourceDecision
  mpDecision->freeClient(mId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::setupPlatformSpecification(
    int32_t const& platform) -> void {
  std::string msg;
  // isp freq
  switch (platform) {
    case 6985:
      mOptimalIspFreq = 273000000;
      break;
    case 6897:
    case 6989:
    case 6878:
      mOptimalIspFreq = 312000000;
      // invalid freq due to iMax limit (Except for single raw)
      mInvalidFreqList.insert(688000000);
      msg += "688000000";
      break;
    default:
      mOptimalIspFreq = 0;
  }
  // 2ch platform
  switch (platform) {
    case 6878:
      mbIs2chPlatform = true;
      break;
    default:
      mbIs2chPlatform = false;
  }
  MY_LOGD("PLATFORM(%d): optimal freq (%u), invalid freq(%s), bIs2ch(%d)",
          platform, mOptimalIspFreq, msg.c_str(), mbIs2chPlatform);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::createTryBuildParamGenerator(
    int32_t const& type) -> bool {
  if (mpTryBuildParamGenerator != nullptr) {
    MY_LOGW("TryBuildParamGenerator already defined, return directly");
    return false;
  }
  auto policy = static_cast<PolicyType>(type);
  switch (policy) {
    case PolicyType::POLICY_TYPE_POWER_ORIENTED:
      MY_LOGD("User Specified type(%d): Power oriented policy", type);
      mpTryBuildParamGenerator =
        std::make_shared<TryBuildParamGeneratorBasic>(
          mLogLevel, mSpecifiedRawNum, mOptimalIspFreq, mbIs2chPlatform);
      break;
    case PolicyType::POLICY_TYPE_PERFORMANCE_ORIENTED:
      MY_LOGD("User Specified type(%d): Performance oriented policy", type);
      mpTryBuildParamGenerator =
        std::make_shared<TryBuildParamGeneratorPerformance>(
          mLogLevel, mSpecifiedRawNum, mOptimalIspFreq, mbIs2chPlatform);
      break;
    // TODO(MTK): throughput calculation should be fix, currently unsupported
    // case PolicyType::POLICY_TYPE_PERFORMANCE_ORIENTED_ENHANCED:
    //   MY_LOGD("User Specified type(%d): Performance enhanced policy", type);
    //   mpTryBuildParamGenerator =
    //     std::make_shared<TryBuildParamGeneratorPerfEnhanced>(
    //       mLogLevel, mSpecifiedRawNum, mOptimalIspFreq, mbIs2chPlatform);
    //   break;
    default:
      MY_LOGD("Unspecified type(%d): Run performance oriented policy", type);
      mpTryBuildParamGenerator =
        std::make_shared<TryBuildParamGeneratorPerformance>(
          mLogLevel, mSpecifiedRawNum, mOptimalIspFreq, mbIs2chPlatform);
      break;
  }
  CAM_ULOGM_ASSERT(mpTryBuildParamGenerator != nullptr,
                   "Failed to get TryBuildParamGenerator, check!");
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::alreadyConfigured()
    -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  // startConfig triggered && endConfig done => configuration process done
  return mTotalRaws > 0 && !mbConfigurationOngoing;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::parseAssignedRawMapping(
    uint8_t const& availableRaws,
    SensorMap<SensorData> const& dataMap,
    uint32_t const& rawBudget) -> std::pair<uint8_t, SensorMap<uint8_t>> {
  // define raw mapping
  std::unordered_map<std::string, uint8_t> rawMap {
    {"A", 0x1}, {"B", 0x2}, {"C", 0x4},
    {"AB", 0x3}, {"BC", 0x6}, {"ABC", 0x7},
  };
  // split input string by target char
  auto splitString = [](std::string inputStr, std::string targetChar) {
    int32_t pos = 0;
    std::vector<std::string> results;
    while ((pos = inputStr.find(targetChar)) != std::string::npos) {
      results.push_back(inputStr.substr(0, pos));
      inputStr.erase(0, pos + targetChar.length());
    }
    // if input string does NOT ends with target char
    if (!inputStr.empty()) {
      results.push_back(inputStr);
    }
    return results;
  };
  MY_LOGD("Specify raw assignment (sensorId:raw) by adb command: %s",
          mRawAssignment.c_str());
  uint8_t assignedRaws = 0;
  SensorMap<uint8_t> rawTable;
  uint32_t rawNum = 0;
  // mRawAssignment Format = "ID:RAW,ID:RAW,ID:RAW"
  auto groups = splitString(mRawAssignment, ",");
  for (auto const& item : groups) {
    // setting Format = "ID:RAW"
    auto setting = splitString(item, ":");
    uint32_t sensorId = static_cast<uint32_t>(stoi(setting[0]));
    // raw mapping (RAW_X -> encoded representation)
    CAM_ULOGM_ASSERT(rawMap.find(setting[1]) != rawMap.end(),
                     "raw(%s) NOT found in rawMap, check!", setting[1].c_str());
    uint8_t raw = rawMap[setting[1]];
    CAM_ULOGM_ASSERT((assignedRaws & raw) == 0,
      "different sensors sharing one raw (%s), check!", mRawAssignment.c_str());
    // check assigned raw meets the feature requirement
    CAM_ULOGM_ASSERT(dataMap.find(sensorId) != dataMap.end(),
                    "Data for SensorId(%u) is NOT found, check!", sensorId);
    auto const& modeDataMap = dataMap.at(sensorId).modeDataMap;
    auto const& feature = mpEvaluator->getUnionSensorFeature(modeDataMap);
    CAM_ULOGM_ASSERT(mpEvaluator->validateResource(raw, feature),
      "Invalid resource (%u) for %s",
      static_cast<uint32_t>(raw), mpEvaluator->toString(feature).c_str());
    // assign raw to sensorId
    assignedRaws |= raw;
    rawTable[sensorId] = raw;
    rawNum += mpEvaluator->calculateRawNum(raw);
  }
  // validate raw assignment
  {
    auto availableRawNum = mpEvaluator->calculateRawNum(availableRaws);
    CAM_ULOGM_ASSERT(rawNum <= availableRawNum,
      "user assign %u raws, but only %u raws available, check!",
      rawNum, availableRawNum);
  }
  CAM_ULOGM_ASSERT(rawNum <= rawBudget,
    "user assign %u raws, but only %u raws assigned from PIPInfo, check!",
    rawNum, rawBudget);
  return std::make_pair(assignedRaws, rawTable);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::validateTryBuildStatus(
    int32_t const& status,
    TryBuildSuggestion const& tryBuildSuggest) -> int32_t {
  // only trybuild pass require check
  if (static_cast<TryBuildStatus>(status) == TryBuildStatus::OK &&
      mInvalidFreqList.find(tryBuildSuggest.freq) != mInvalidFreqList.end() &&
      (mSensorIds.size() > 1 || mbHasMultipleUsers ||
       mpEvaluator->calculateRawNum(tryBuildSuggest.raws_suggest) > 1)) {
    // By DE suggestion, greatest isp freq should only be applied conditionally:
    // 688 freq is allowed when "single raw" is streaming due to iMax limit
    // Therefore, multicam, m2m, PIP cases with 688 freq is considered FAILED
    MY_LOGD("Violates imax limit with freq (%u), set FAILED! "
            "Info: bIsMultiCam(%d), bHasMultipleUsers(%d), raw_num(%u)",
            tryBuildSuggest.freq, (mSensorIds.size() > 1), mbHasMultipleUsers,
            mpEvaluator->calculateRawNum(tryBuildSuggest.raws_suggest));
    return static_cast<int32_t>(TryBuildStatus::FAILED);
  }
  return status;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::validateSuggestion(
    uint32_t const& sensorId,
    uint8_t const& originRaw,
    uint8_t const& suggestRaw) -> uint8_t {
  // check if raws_suggest violate the limitation of feature
  CAM_ULOGM_ASSERT(suggestRaw > 0, "Invalid raws_suggest = 0, check!");
  CAM_ULOGM_ASSERT(mDataMap.find(sensorId) != mDataMap.end(),
                  "Failed to find SensorId(%u) in DataMap, check!", sensorId);
  // if raw suggest violates the limitation, check for possible resource comb.
  // Note: trybuild consider ONLY raw num, and assume A >= B >= C
  // e.g., for RGBW + VHDR case: try ABC, but suggest BC
  auto const& modeDataMap = mDataMap.at(sensorId).modeDataMap;
  auto const& feature = mpEvaluator->getUnionSensorFeature(modeDataMap);
  auto const& requiredRawNum = mpEvaluator->queryResourceRequirement(feature);
  auto suggestNum = mpEvaluator->calculateRawNum(suggestRaw);
  if (suggestNum < requiredRawNum) {
    MY_LOGW("Invalid raws_suggest %u, apply origin raw %u",
      static_cast<uint32_t>(suggestRaw), static_cast<uint32_t>(originRaw));
    return originRaw;
  }
  auto greatestRaw = mpEvaluator->getResourceInOrder(originRaw, suggestNum);
  if (greatestRaw != suggestRaw) {
    MY_LOGW("Invalid raws_suggest %u, get greatest raw %u from origin raw %u",
      static_cast<uint32_t>(suggestRaw), static_cast<uint32_t>(greatestRaw),
      static_cast<uint32_t>(originRaw));
    return greatestRaw;
  }
  MY_LOGD("Valid raws_suggest %u, override origin raw %u",
    static_cast<uint32_t>(suggestRaw), static_cast<uint32_t>(originRaw));
  return suggestRaw;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::startConfiguration(
    SensorMap<SensorData> const& dataMap __unused,
    int32_t const& pipId __unused) -> int32_t {
  MY_LOGD("Empty Implementation");
  mbConfigurationOngoing = true;
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::config(
    SensorMap<SensorData> const& dataMap,
    uint8_t const& availableRaws,
    int32_t const& pipId) -> int32_t {
  // setup data and status
  mDataMap = dataMap;
  mbConfigurationOngoing = true;
  // setup params based on evaluation result
  auto setupParams = [this](uint8_t const& assignedRaws) {
    // parse param based on evaluation result
    mTotalRaws = mAvailableRaws = assignedRaws;
    mbIsRawSwitch = mpResourceInfoTable->isRawSwitch();
    // occupy raws
    for (auto const& sensorId : mSensorIds) {
      auto const raws = (mbIsRawSwitch) ?
        mpResourceInfoTable->getCurrentRaws(sensorId) :
        mpResourceInfoTable->getAssignedRaws(sensorId);
      mAvailableRaws &= (~raws);
    }
    MY_LOGD("Result: mTotalRaws(%u), bIsRawSwitch(%d), bIsSpecialScenario(%d)",
      mTotalRaws, mbIsRawSwitch, mpResourceInfoTable->isSpecialScenario());
    return 0;
  };
  // query rawBudget from pipInfo
  uint32_t rawBudget = mpEvaluator->calculateRawNum(availableRaws);
  if (pipId != -1) {
    uint32_t pipRaw = NSCam::PIPInfo::getInstance().getRawResById(pipId);
    MY_LOGD("PIP: deviceId(%d), rawBudget = %u", pipId, pipRaw);
    CAM_ULOGM_ASSERT(pipRaw <= rawBudget,
      "PIP assign %u raws, but only %u raws left, check!", pipRaw, rawBudget);
    rawBudget = pipRaw;
  }
  // check if input dataMap matches cached scene
  // if skip freq check, which might violates iMax limit, do NOT cache table
  if (!mbSkipIspFreqCheck) {
    ResourceInfoTablePool::UserSpecifiedSetting settings {
      .totalRaws  = availableRaws,
      .rawsBudget = rawBudget,
      .specRawNum = mSpecifiedRawNum,
      .specHwMode = mSpecifiedHwMode,
      .rawAssignment = mRawAssignment,
    };
    if (mpDecision->getCachedResourceInfoTable(
          dataMap, settings, mpResourceInfoTable)) {
      MY_LOGD("Matched scene is found, skip evaluate and get cached table!");
      mpResourceInfoTable->dumpResourceInfo();
      return setupParams(mpResourceInfoTable->queryTotalRaws());
    }
  }
  // EvaluateResource: raws & hwMode based on feature limitation
  ResourceEvaluator::EvaluateResourceOutputParams outputParams;
  auto& rawTable     = outputParams.rawTable;
  auto& hwModeTable  = outputParams.hwModeTable;
  auto& slbSizeTable = outputParams.slbSizeTable;
  auto& assignedRaws = outputParams.assignedRaws;
  //
  auto isSettingSpecifiedByAdb = [this]() {
    bool ret = (mSpecifiedHwMode > 0 || mSpecifiedRawNum > 0);
    MY_LOGD_IF(ret, "Setting specified by adb: hw_mode(%u), raw_num(%u)",
               mSpecifiedHwMode, mSpecifiedRawNum);
    return ret;
  };
  // check scenario table for specified resource control
  SensorMap<ModeMap<ResourceInfoParam>> specifiedTable;
  mpDecision->getSpecifiedResourceTable(availableRaws, dataMap, specifiedTable);
  if (!specifiedTable.empty() && !isSettingSpecifiedByAdb()) {
    // resource distribution based on scenario table
    MY_LOGD("Special Scenario Case: Follow ScenarioTable Result");
    for (auto const& [sensorId, modeMap] : specifiedTable) {
      for (auto const& [sensorMode, resourceInfo] : modeMap) {
        rawTable[sensorId] = resourceInfo.raws;
        hwModeTable[sensorId][sensorMode] = resourceInfo.hwMode;
        slbSizeTable[sensorId][sensorMode] = resourceInfo.slbSize;
        assignedRaws |= resourceInfo.raws;
      }
    }
    auto const assignedRawNum = mpEvaluator->calculateRawNum(assignedRaws);
    CAM_ULOGM_ASSERT(assignedRawNum <= rawBudget,
      "ScenarioTable specified raws(%u): raw num(%u) > raw budget(%u)",
      assignedRawNum, assignedRaws, rawBudget);
  } else {
    specifiedTable.clear();
    if (mRawAssignment.compare("default") == 0) {
      // default raw evaluation logic
      ResourceEvaluator::EvaluateResourceInputParams inputParams = {
        .deviceId  = pipId,
        .sensorIds = mSensorIds,
        .pDataMap  = &dataMap,
        .availableRaws = availableRaws,
        .rawsBudget  = rawBudget,
        .specifiedRawNum = mSpecifiedRawNum,
        .specifiedHwMode = mSpecifiedHwMode,
      };
      mpEvaluator->evaluateResource(inputParams, outputParams);
    } else {
      // assign raws for each sensor by adb command
      std::tie(assignedRaws, rawTable) =
        parseAssignedRawMapping(availableRaws, dataMap, rawBudget);
      // assign default hwMode & slb buffer size info
      for (auto const& [sensorId, sensorData] : dataMap) {
        for (auto const& [sensorMode, modeData] : sensorData.modeDataMap) {
          auto const& [hwMode, slbSize] =
            mpEvaluator->hwModeDecision(sensorId, modeData, mSpecifiedHwMode);
          hwModeTable[sensorId][sensorMode] = hwMode;
          slbSizeTable[sensorId][sensorMode] = slbSize;
        }
      }
    }
  }
  if (!mbEnableSlb) {
    // disable slb by adb command for debug usage
    for (auto& [sensorId, modeMapSlb] : slbSizeTable) {
      for (auto& [mode, slbSize] : modeMapSlb) {
        slbSize = 0;
      }
    }
  }
  // raw switch case determination
  bool bIsRawSwitch = false;
  if (!specifiedTable.empty()) {
    uint8_t allRaws = 0;
    for (auto const& [id, modeMap] : specifiedTable) {
      auto const& resourceInfo = modeMap.begin()->second;  // <mode, info>
      if ((resourceInfo.raws & allRaws) != 0) {
        bIsRawSwitch = true;
        break;
      }
      allRaws |= resourceInfo.raws;
    }
  } else {
    bIsRawSwitch = dataMap.size() > mpEvaluator->calculateRawNum(assignedRaws);
  }
  // TryBuildParamGenerator
  {
    ITryBuildParamGenerator::InitInfo initInfo = {
      .pDataMap  = &dataMap,
      .pRawTable = &rawTable,
      .pHwModeTable  = &hwModeTable,
      .pSlbSizeTable = &slbSizeTable,
      .availableRaws = assignedRaws,
      .sessionType     = outputParams.sessionType,
    };
    MY_LOGW_IF(!mpTryBuildParamGenerator->init(initInfo),
               "Failed to init TryBuildParamGenerator, check!");
  }
  // ResourceInfoTable
  {
    ResourceInfoTable::CreationInfo creationInfo = {
      .logLevel  = mLogLevel,
      .totalRaws = assignedRaws,
      .bIsRawSwitch = bIsRawSwitch,
      .pDataMap  = &dataMap,
      .pRawTable = &rawTable,
      .pHwModeTable = &hwModeTable,
      .pSlbSizeTable = &slbSizeTable,
      .pSpecifiedTable = &specifiedTable,
    };
    mpResourceInfoTable = std::make_shared<ResourceInfoTable>(creationInfo);
    // dump initial status of resourceInfoTable
    mpResourceInfoTable->dumpResourceInfo();
  }
  return setupParams(assignedRaws);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::appendSetting(
    SensorMap<SensorData> const& sensorDataMap) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  // Allowed append ONLY after configuration done
  CAM_ULOGM_ASSERT(!mbConfigurationOngoing,
                   "Unexpected to append setting during configuration, check!");
  MY_LOGW_IF(sensorDataMap.empty(), "Empty sensorDataMap!");
  // check if the setting is new to the Table & update
  for (auto const& [sensorId, sensorData] : sensorDataMap) {
    CAM_ULOGM_ASSERT(mpResourceInfoTable->queryIdExist(sensorId),
                     "SensorId(%u) is not found in resourceTable!", sensorId);
    // for raw-switch case, trybuild with raws currently apply by sensor
    // for non raw-switch case, trybuild with raws assigned by evaluator
    auto const raws = (mbIsRawSwitch) ?
      mpResourceInfoTable->getCurrentRaws(sensorId) :
      mpResourceInfoTable->getAssignedRaws(sensorId);
    for (auto const& [sensorMode, modeData] : sensorData.modeDataMap) {
      if (mpResourceInfoTable->queryModeExist(sensorId, sensorMode)) {
        MY_LOGD_IF(mLogLevel, "SensorId(%u), SensorMode(%d) exists, skip",
                   sensorId, sensorMode);
        continue;
      }
      // parse modeData
      auto parsedBin = (modeData.bin == BIN_AUTO) ? BIN_OFF : modeData.bin;
      auto const& [hwMode, slbSize] =
        mpEvaluator->hwModeDecision(sensorId, modeData, mSpecifiedHwMode);
      // add reconfig setting
      mpResourceInfoTable->appendSetting(
        sensorId, sensorMode, raws, parsedBin, hwMode, 0);
      mpTryBuildParamGenerator->appendSetting(
        sensorId, sensorMode, raws, modeData.bin, hwMode, slbSize);
    }
  }
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::getTryBuildResource()
    -> std::shared_ptr<TryBuildParam> {
  std::lock_guard<std::mutex> _lk(mLock);
  mpCurrentTryBuildParam = mpTryBuildParamGenerator->getTryBuildResource();
  if (mpCurrentTryBuildParam != nullptr) {
    // tryBuild process on-going
    MY_LOGD("TryBuildParam: Id(%u), Mode(%d), Raws(%u), Bin(%d), HwMode(%u)",
      mpCurrentTryBuildParam->sensorId, mpCurrentTryBuildParam->sensorMode,
      mpCurrentTryBuildParam->raws, mpCurrentTryBuildParam->bin,
      mpCurrentTryBuildParam->hwMode);
    // record tryBuild on-going <id, mode>
    mTryBuildMap[mpCurrentTryBuildParam->sensorId].insert(
      mpCurrentTryBuildParam->sensorMode);
  } else {
    MY_LOGD("Null TryBuildParam, tryBuild process done!");
    // update resource info table based on final decision
    bool needCache = false;
    for (auto const& [id, modeList] : mTryBuildMap) {
      for (auto const& sensorMode : modeList) {
        // SCENARIO_NONE do NOT tryBuild (hint for m2m sensor)
        if (sensorMode == SCENARIO_NONE) continue;
        auto infoParam =
          mpTryBuildParamGenerator->getHwSettingDecisionResult(id, sensorMode);
        // for raw switch case, update resource table until sensor is on
        if (mbIsRawSwitch) {
          infoParam.raws = 0;
        }
        mpResourceInfoTable->updateResourceInfo(id, sensorMode, infoParam);
        needCache = true;  // need cache when new tryBuild result exists
      }
      // reset
      mTryBuildMap.at(id).clear();
    }
    // if skip freq check, which might violates iMax limit, do NOT cache table
    if (needCache && !mbSkipIspFreqCheck) {
      // cache resourceInfoTable for speed up
      ResourceInfoTablePool::UserSpecifiedSetting settings {
        .totalRaws  = mTotalRaws,
        .rawsBudget = mpEvaluator->calculateRawNum(mTotalRaws),
        .specRawNum = mSpecifiedRawNum,
        .specHwMode = mSpecifiedHwMode,
        .rawAssignment = mRawAssignment,
      };
      mpDecision->cacheResourceInfoTable(
        mDataMap, settings, mpResourceInfoTable);
    }
    mpResourceInfoTable->dumpResourceInfo();
  }
  return mpCurrentTryBuildParam;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::updateResource(
    int32_t const& status,
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    TryBuildSuggestion const& tryBuildSuggest) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  // check current state
  if (mpCurrentTryBuildParam == nullptr) {
    CAM_ULOGM_ASSERT(false, "Update tryBuild result before getParam, check!");
    return false;
  }
  auto resultParams = tryBuildSuggest;
  auto& appliedRaws = resultParams.raws_suggest;

  // check if tryBuild result violates DE suggestion for ISP freq
  auto statusChecked = mbSkipIspFreqCheck ? status :
                       validateTryBuildStatus(status, tryBuildSuggest);

  // Cases that ignore raws_suggest => apply original raws (by evaluate)
  // 1. tryBuild failed
  // 2. bit-true case: specify raw num
  // 3. special scenario: follow settings defined on ScenarioTable
  appliedRaws = mpCurrentTryBuildParam->raws;
  if (static_cast<TryBuildStatus>(statusChecked) == TryBuildStatus::OK &&
      mSpecifiedRawNum == 0 &&
      !mpResourceInfoTable->isSpecialScenario()) {
    // check if raws_suggest meets feature limitation
    appliedRaws =
      validateSuggestion(sensorId, appliedRaws, tryBuildSuggest.raws_suggest);
  } else {
    MY_LOGD_IF(mLogLevel,
      "status(%d), specifiedRawNum(%u), specialScenario(%d)",
      statusChecked, mSpecifiedRawNum,
      mpResourceInfoTable->isSpecialScenario());
  }

  // update tryBuild result to TryBuildGenerator
  mpTryBuildParamGenerator->updateTryBuildResult(
    statusChecked, sensorId, sensorMode, resultParams);

  // reset
  mpCurrentTryBuildParam = nullptr;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::getResource(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    ResourceInfoParam& infoParam) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  auto const& [raws, bin, hwMode, slbSize, camsvPixelMode] = infoParam =
    mpResourceInfoTable->getResourceInfo(sensorId, sensorMode);
  CAM_ULOGM_ASSERT(raws > 0, "Invalid raw for Id(%u), Mode(%d), check!",
                   sensorId, sensorMode);
  // validate raw distribution: two sensors applying same raws
  for (auto const& compareId : mSensorIds) {
    if (compareId != sensorId) {
      auto const& compareRaws = mpResourceInfoTable->getCurrentRaws(compareId);
      CAM_ULOGM_ASSERT((raws & compareRaws) == 0,
        "Assigned raws(%u) for id(%u), but raws(%u) is applied by id(%u)",
        raws, sensorId, compareRaws, compareId);
    }
  }
  MY_LOGD_IF(mLogLevel, "Decision: SensorId(%u), Mode(%d) "
    "Raws(%u), Bin(%d), HwMode(%u), slb(%u), camsvPixelMode(%u)",
    sensorId, sensorMode, raws, bin, hwMode, slbSize, camsvPixelMode);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::getResourceBin(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode) -> Bin {
  std::lock_guard<std::mutex> _lk(mLock);
  auto const& infoParam =
    mpResourceInfoTable->getResourceInfo(sensorId, sensorMode);
  CAM_ULOGM_ASSERT(infoParam.bin != BIN_AUTO,
    "get BIN_AUTO for Id(%u), Mode(%d), check!", sensorId, sensorMode);
  MY_LOGD_IF(mLogLevel, "Decision: SensorId(%u), Mode(%d), Bin(%d)",
             sensorId, sensorMode, infoParam.bin);
  return infoParam.bin;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::getResourceHwMode(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode) -> HardwareMode {
  std::lock_guard<std::mutex> _lk(mLock);
  auto const& infoParam =
    mpResourceInfoTable->getResourceInfo(sensorId, sensorMode);
  CAM_ULOGM_ASSERT(infoParam.hwMode != HARDWARE_MODE_DEFAULT,
    "get DEFAULT hwMode for Id(%u), Mode(%d), check!", sensorId, sensorMode);
  MY_LOGD_IF(mLogLevel, "Decision: SensorId(%u), Mode(%d), HwMode(%d)",
             sensorId, sensorMode, infoParam.hwMode);
  return infoParam.hwMode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::getResourceSlbSize(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode) -> uint32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  auto const& infoParam =
    mpResourceInfoTable->getResourceInfo(sensorId, sensorMode);
  MY_LOGD_IF(mLogLevel, "Decision: SensorId(%u), Mode(%d), slbSize(%u)",
             sensorId, sensorMode, infoParam.slbSize);
  return infoParam.slbSize;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::arrangeResource(
    std::vector<SensorId_T> const& offSensors __unused,
    std::vector<SensorId_T> const& onSensors __unused) -> int32_t {
  MY_LOGD("Empty Implementation");
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientBase::endConfiguration()
    -> int32_t {
  MY_LOGD("Empty Implementation");
  mbConfigurationOngoing = false;
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
