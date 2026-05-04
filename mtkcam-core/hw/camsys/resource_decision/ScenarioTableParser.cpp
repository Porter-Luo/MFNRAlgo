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

#define LOG_TAG "MtkCam/ScenarioTableParser"
//
#include "hw/camsys/resource_decision/ScenarioTableParser.h"
//
#include <nlohmann/json.hpp>
#include <string>
#include <memory>
#include <vector>
#include <utility>
#include <mutex>
#include <unordered_map>
#include <algorithm>
#include <fstream>
//
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"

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

#define isLOGDEnable                                                         \
      NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(                   \
      NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID),                 \
      NSCam::Utils::ULog::DETAILS_DEBUG)

namespace NSCam {
namespace camsys {
namespace camcoordinator {

using json = nlohmann::json;

/******************************************************************************
 *
 ******************************************************************************/
ScenarioTableParser::ScenarioTableParser(int32_t const& logLevel)
  : mLogLevel(logLevel) {
  // load scenario table
  if (parseScenarioTableByJson()) {
    MY_LOGI("Load ScenarioTable by Json File");
  } else if (!CUSTOM_SCENARIO_TABLE.empty()) {
    MY_LOGI("Parse Custom ScenarioTable");
    parseScenarioTable(CUSTOM_SCENARIO_TABLE);
  } else {
    MY_LOGI("Parse Default ScenarioTable");
    parseScenarioTable(SCENARIO_TABLE);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::calculateRawNum(uint8_t raws) -> uint32_t {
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
auto ScenarioTableParser::parseScenarioTableByJson() -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  if (mScenarioTable.size() > 0) {
    MY_LOGD_IF(mLogLevel, "ScenarioTable is already parsed, return!");
    return false;
  }

  std::ifstream inputJsonFile(SCENARIO_TABLE_FILE_VENDOR_PATH);
  if (!inputJsonFile.is_open()) {
    MY_LOGD("Unable to open Json file, return!");
    return false;
  }
  // load json data & parse
  json jsonData;
  inputJsonFile >> jsonData;
  for (auto it = jsonData.begin(); it != jsonData.end(); it++) {
    const std::string& scenarioName = it.key();
    const json& scenarioData = it.value();
    uint32_t setId = 0;
    for (const json& sceneList : scenarioData) {
      for (const json& scene : sceneList) {
        mScenarioTable[scenarioName][setId].push_back({
          .sensorDrvName = static_cast<std::string>(scene["sensorDrvName"]),
          .groupId = static_cast<int32_t>(scene["groupId"]),
          .rawNum = calculateRawNum(static_cast<uint8_t>(scene["raws"])),
          .raws = static_cast<uint8_t>(scene["raws"]),
          .fps = static_cast<uint32_t>(scene["fps"]),
          .hasVideoConsumer = static_cast<bool>(scene["hasVideoConsumer"]),
          .hwMode  = static_cast<HardwareMode>(scene["hwMode"]),
          .slbSize = static_cast<uint32_t>(scene["slbSize"]),
          .resolution = static_cast<Resolution>(scene["resolution"]),
          .appYuvResolution =
            static_cast<Resolution>(scene["appYuvResolution"]),
          .sensorFeature = static_cast<SensorFeature>(scene["feature"]),
        });
      }
      setId++;
    }
  }
  // validate scenario table info
  validateScenarioTable();
  // dump scenario table for debugging
  dumpScenarioTable();
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::parseScenarioTable(
  std::unordered_map<std::string, ScenarioList> const& table) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  if (mScenarioTable.size() > 0) {
    MY_LOGD_IF(mLogLevel, "ScenarioTable is already parsed, return!");
    return true;
  }
  // Parse predefined scenario table (sceneName -> sensor -> sceneList)
  for (auto const& [sceneName, sensorSets] : table) {
    uint32_t setId = 0;
    for (auto const& sceneList : sensorSets) {
      for (auto const& scene : sceneList) {
        mScenarioTable[sceneName][setId].push_back({
          .sensorDrvName = scene.sensorDrvName,
          .groupId = scene.groupId,
          .rawNum = calculateRawNum(scene.raws),
          .raws = scene.raws,
          .fps = scene.fps,
          .hasVideoConsumer = scene.hasVideoConsumer,
          .hwMode  = scene.hwMode,
          .slbSize = scene.slbSize,
          .resolution = scene.resolution,
          .appYuvResolution = scene.appYuvResolution,
          .sensorFeature = scene.feature,
        });
      }
      setId++;
    }
  }
  // validate scenario table info
  validateScenarioTable();
  // dump scenario table for debugging
  dumpScenarioTable();
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::validateScenarioTable() -> void {
  // check if raws & group assignment are valid
  for (auto const& [sceneName, setMap] : mScenarioTable) {
    for (auto const& [setId, sceneInfoList] : setMap) {
      std::set<uint8_t> rawsList;
      std::set<int32_t> groupList;
      for (auto const& sceneInfo : sceneInfoList) {
        rawsList.insert(sceneInfo.raws);
        groupList.insert(sceneInfo.groupId);
      }
      CAM_ULOGM_ASSERT(rawsList.size() == 1,
        "same sensor with different raws assigned, check!");
      CAM_ULOGM_ASSERT(groupList.size() == 1,
        "same sensor with different groupId assigned, check!");
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::dumpScenarioTable() -> void {
  if (isLOGDEnable) {
    std::string msg;
    for (auto const& [sceneId, sceneList] : mScenarioTable) {
      if (!msg.empty()) msg += "\n";
      msg += "SceneId(" + sceneId + "): {" + toStr(sceneId) + "}";
    }
    MY_LOGD("mScenarioTable: %s", msg.c_str());
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::getMatchedSceneInfoMap(
    SensorMap<SensorData> const& sensorDataMap,
    SensorMap<std::vector<SceneInfo>> const& sceneMap,
    SensorMap<ModeMap<SceneInfo>>& sceneInfoMap) -> bool {
  // check if feature hint matched target sceneInfo
  auto isFeatHintMatched = [](FeatureHint const& hint, SceneInfo const& info) {
    return (hint.sensorFeature == info.sensorFeature &&
            hint.getResolution() == info.resolution && hint.fps == info.fps &&
            hint.hasVideoConsumer == info.hasVideoConsumer &&
            hint.appYuvResolution == info.appYuvResolution);
  };
  // check if sensor drv name matched target sceneInfo list
  auto isDrvNameMatched = [](std::string const& drvName,
                             std::vector<SceneInfo> const& sceneInfoList) {
    for (auto const& sceneInfo : sceneInfoList) {
      if (drvName != sceneInfo.sensorDrvName) return false;
    }
    return true;
  };
  // Insert matches sceneInfo for sensorId if:
  // 1. each sensor mode finds matching sceneInfo
  // 2. each sceneInfo has at least ONE matching sensor mode
  auto insertMatchedInfo = [&](SensorId_T const& sensorId,
                               ModeMap<ModeData> const& modeDataMap,
                               std::vector<SceneInfo> const& sceneInfoList) {
    // record the number of sensor modes that matches each sceneInfo
    std::unordered_map<uint32_t, int32_t> matchedSceneInfoMap;
    for (uint32_t idx=0; idx < sceneInfoList.size(); idx++) {
      matchedSceneInfoMap[idx] = 0;
    }
    for (auto const& [mode, modeData] : modeDataMap) {
      bool matching = false;
      for (uint32_t idx=0; idx < sceneInfoList.size(); idx++) {
        auto const& sceneInfo = sceneInfoList[idx];
        if (isFeatHintMatched(modeData.featureHint, sceneInfo)) {
          MY_LOGD_IF(mLogLevel,
            "SensorId(%u): Mode(%d) finds matched featHint", sensorId, mode);
          sceneInfoMap[sensorId][mode] = sceneInfo;
          matchedSceneInfoMap[idx] += 1;
          matching = true;
          break;
        }
      }
      if (!matching) break;  // speed up
    }
    // check if all sceneInfo & sensorModes are matched at least once
    bool isMatched = true;
    uint32_t totalMatchedCount = 0;
    for (auto const& [sceneId, matchedCnt] : matchedSceneInfoMap) {
      // SceneInfo does NOT match any sensorModes' featureHint
      if (matchedCnt == 0) {
        isMatched = false;
        break;
      }
      totalMatchedCount += matchedCnt;
    }
    // Not all sensorModes found matching sceneInfo
    if (totalMatchedCount != modeDataMap.size()) {
      isMatched = false;
    }
    // clear
    if (!isMatched) {
      sceneInfoMap.erase(sensorId);
    }
    return isMatched;
  };
  auto pHalSensorList = IHalSensorList::get();
  if (pHalSensorList == nullptr) {
    MY_LOGE("Failed to get HalSensorList, return!");
    return false;
  }
  std::unordered_map<uint32_t, bool> matchingTable;
  sceneInfoMap.clear();
  if (sensorDataMap.size() == sceneMap.size()) {
    for (auto const& [sensorId, sensorData] : sensorDataMap) {
      // sensorId already matches previous sceneInfoList, skip
      if (sceneInfoMap.find(sensorId) != sceneInfoMap.end()) {
        continue;
      }
      std::string sensorDrvName = pHalSensorList->queryDriverName(sensorId);
      // add matched sceneInfo for particular sensorId
      for (auto const& [setId, sceneInfoList] : sceneMap) {
        // setId's sceneInfoList already matches previous sensorId, skip
        if (matchingTable.find(setId) != matchingTable.end() &&
            matchingTable.at(setId)) {
          continue;
        }
        if (!isDrvNameMatched(sensorDrvName, sceneInfoList)) continue;
        auto const& modeDataMap = sensorData.modeDataMap;
        if (insertMatchedInfo(sensorId, modeDataMap, sceneInfoList)) {
          MY_LOGD_IF(mLogLevel,
                     "sensorId(%u) matches setId(%d)", sensorId, setId);
          matchingTable[setId] = true;
          break;
        }
      }
      // no matching sceneInfoList for sensorId, failed & return
      if (sceneInfoMap.find(sensorId) == sceneInfoMap.end()) {
        MY_LOGD_IF(mLogLevel,
                   "No matching sceneInfo for sensorId(%u), return", sensorId);
        sceneInfoMap.clear();
        return false;
      }
    }
    return true;
  }
  // size mismatch
  MY_LOGD_IF(mLogLevel, "sensor_num(%u) != sceneMap.size(%u), return directly!",
             static_cast<uint32_t>(sensorDataMap.size()),
             static_cast<uint32_t>(sceneMap.size()));
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::getExclusiveTable(
    uint8_t const& availableRaws,
    SensorMap<SensorData> const& sensorDataMap)
    -> std::pair<uint32_t, ExclusiveTable> {
  std::lock_guard<std::mutex> _lk(mLock);
  // Look up scenario table, check if input scenario is recorded
  for (auto const& [sceneName, sceneMap] : mScenarioTable) {
    MY_LOGD_IF(mLogLevel, "Comparing scenario: %s", sceneName.c_str());
    SensorMap<ModeMap<SceneInfo>> sceneInfoMap;
    if (getMatchedSceneInfoMap(sensorDataMap, sceneMap, sceneInfoMap)) {
      uint8_t scenarioRaws = 0;
      std::unordered_map<int32_t, std::set<SensorId_T>> table;
      for (auto const& [sensorId, modeMap] : sceneInfoMap) {
        auto const& sceneInfo = modeMap.begin()->second;
        table[sceneInfo.groupId].insert(sensorId);
        scenarioRaws |= sceneInfo.raws;
      }
      CAM_ULOGM_ASSERT((scenarioRaws & availableRaws) == scenarioRaws,
        "ScenarioTable assigned raws(%s), but mAvailableRaws(%s)",
        rawsToStr(scenarioRaws).c_str(), rawsToStr(availableRaws).c_str());
      // cache for fast search & config time check
      mCachedScenarioKeys.push_back(sceneName);
      // create exclusive table
      ExclusiveTable exclusiveTable;
      for (auto const& [groupId, sensorIdSet] : table) {
        exclusiveTable.push_back(sensorIdSet);
      }
      MY_LOGD("FeatureHints(%s) meets Scenario(%s)",
              toStr(sensorDataMap).c_str(), sceneName.c_str());
      return std::make_pair(calculateRawNum(scenarioRaws), exclusiveTable);
    }
  }
  // No special scenario, return default exclusive table: one sensor per group
  MY_LOGD("No matched scenario, return default exclusive table");
  ExclusiveTable exclusiveTable;
  for (auto const& [id, sensorData] : sensorDataMap) {
    exclusiveTable.push_back({id});
  }
  return std::make_pair(0, exclusiveTable);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::getResourceTable(
    uint8_t const& availableRaws,
    SensorMap<SensorData> const& sensorDataMap,
    SensorMap<ModeMap<ResourceInfoParam>>& resourceTable) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  // lambdas
  auto showCachedScene = [this]() {
    std::string msg;
    for (auto const& sceneKey : mCachedScenarioKeys) {
      if (!msg.empty()) msg += "\n";
      msg += "Scene(" + sceneKey + "): {" + toStr(sceneKey) + "}";
    }
    if (msg.empty()) {
      msg = "Empty Cached Scene";
    }
    return msg;
  };
  resourceTable.clear();
  // check input featHints align the scenario of Table[scenarioKey]
  for (auto const& scenarioKey : mCachedScenarioKeys) {
    MY_LOGD_IF(mLogLevel, "Comparing scenario: %s", scenarioKey.c_str());
    auto const& sceneMap = mScenarioTable.at(scenarioKey);
    SensorMap<ModeMap<SceneInfo>> sceneInfoMap;
    if (getMatchedSceneInfoMap(sensorDataMap, sceneMap, sceneInfoMap)) {
      uint8_t requiredRaws = 0;
      for (auto const& [sensorId, modeMap] : sceneInfoMap) {
        for (auto const& [sensorMode, sceneInfo] : modeMap) {
          resourceTable[sensorId].insert({sensorMode,
            {sceneInfo.raws, BIN_OFF, sceneInfo.hwMode, sceneInfo.slbSize, 0}});
          requiredRaws |= sceneInfo.raws;
        }
      }
      CAM_ULOGM_ASSERT((requiredRaws & availableRaws) == requiredRaws,
        "availableRaws(%s) do NOT contain all requiredRaws(%s), check!",
        rawsToStr(availableRaws).c_str(), rawsToStr(requiredRaws).c_str());
      MY_LOGD("FeatureHints(%s) meets Scenario(%s)",
              toStr(sensorDataMap).c_str(), scenarioKey.c_str());
      break;
    }
  }
  // validation: feature hints from FSP should be identical to config setting
  bool const bIsFeatureHintVariant =
    (mCachedScenarioKeys.empty() && !resourceTable.empty());
  CAM_ULOGM_ASSERT(!bIsFeatureHintVariant,
    "FSP hints do NOT meet Config hints, check! FSP: %s\nConfig: %s",
    showCachedScene().c_str(), toStr(sensorDataMap).c_str());
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::toStr(
    SensorMap<SensorData> const& sensorDataMap) -> std::string {
  std::string msg;
  for (auto const& [id, sensorData] : sensorDataMap) {
    msg += "SensorId(" + std::to_string(id) + ") = {";
    for (auto const& [mode, modeData] : sensorData.modeDataMap) {
      auto const& featHint = modeData.featureHint;
      msg += "Mode(" + std::to_string(mode) + "): " + featHint.toStr() + "; ";
    }
    msg += "}, ";
  }
  return msg;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::toStr(std::string const& scenarioKey)
    -> std::string {
  if (mScenarioTable.find(scenarioKey) == mScenarioTable.end()) {
    return "ScenarioId(" + scenarioKey + ") not found";
  }
  std::string msg;
  auto const& sceneMap = mScenarioTable[scenarioKey];
  for (auto const& [setId, sceneList] : sceneMap) {
    msg += "SetId(" + std::to_string(setId) + ") = {";
    for (auto const& scene : sceneList) {
      msg += scene.toStr() + "; ";
    }
    msg += "}, ";
  }
  return msg;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ScenarioTableParser::rawsToStr(uint8_t const& raws)
    -> std::string {
  std::string msg = "Raw_";
  if ((raws & RAW_A))
    msg += "A";
  if ((raws & RAW_B))
    msg += "B";
  if ((raws & RAW_C))
    msg += "C";
  return msg;
}
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
