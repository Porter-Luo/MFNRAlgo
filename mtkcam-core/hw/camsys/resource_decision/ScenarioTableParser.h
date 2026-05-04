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

#ifndef HW_CAMSYS_RESOURCE_DECISION_SCENARIOTABLEPARSER_H_
#define HW_CAMSYS_RESOURCE_DECISION_SCENARIOTABLEPARSER_H_
//
#include <set>
#include <memory>
#include <vector>
#include <unordered_map>
#include <mutex>
#include <utility>
#include <string>
//
#include "mtkcam-interfaces/def/SensorMap.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/custom/hw/camsys/resource_decision/ScenarioTable.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"
#include "hw/camsys/resource_decision/scenario_table/ScenarioTable.h"
#include "hw/camsys/resource_decision/evaluator/ResourceEvaluator.h"

#define SCENARIO_TABLE_FILE_VENDOR_PATH \
  "/data/vendor/camera_dump/scenario_table.json"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

using ExclusiveTable = std::vector<std::set<SensorId_T>>;

class ScenarioTableParser {
 public:
  explicit ScenarioTableParser(int32_t const& logLevel);

 public:
  struct SceneInfo {
    std::string sensorDrvName = "";
    int32_t groupId = -1;
    uint32_t rawNum = 0;
    uint8_t raws = 0;
    uint32_t fps = 0;
    bool hasVideoConsumer = false;
    HardwareMode hwMode = HARDWARE_MODE_DEFAULT;
    uint32_t slbSize = 0;
    Resolution resolution = RESOLUTION_NONE;
    Resolution appYuvResolution = RESOLUTION_NONE;
    SensorFeature sensorFeature = SensorFeature::NONE;

    std::string toStr() const {
      std::ostringstream oss;
      oss << "scenario(" << ResourceEvaluator::toString(sensorFeature)
          << "), sensor_driver_name(" << sensorDrvName
          << "), fps(" << fps
          << "), resolution(" <<  resolution
          << "), appYuvResolution(" << appYuvResolution
          << "), hasVideoConsumer(" << hasVideoConsumer
          << "), raws(" << static_cast<uint32_t>(raws)
          << "), raw_num(" << rawNum
          << "), hardware_mode(" << static_cast<int32_t>(hwMode)
          << "), slb_size(" << slbSize
          << "), groupId(" << groupId << ")";
      return oss.str();
    }
  };

 public:
  // get exclusive group: <groupId, sensorIds> for SensorControl
  // @return <specifiedRaws defined by scenarioTable, parsed exclusiveTable>
  // Def: same set of sensorIds are NOT allowed to be streaming simultaneously
  auto getExclusiveTable(
    uint8_t const& availableRaws,
    SensorMap<SensorData> const& sensorDataMap)
  -> std::pair<uint32_t, ExclusiveTable>;

  // generate resourceTable for special scenario
  // Note: empty table if no matching scenario exists
  auto getResourceTable(
    uint8_t const& availableRaws,
    SensorMap<SensorData> const& sensorDataMap,
    SensorMap<ModeMap<ResourceInfoParam>>& resourceTable) -> void;

 private:
  // check if input feature hint matches target sceneInfo
  // fill in SceneInfoMap if matched, empty SceneInfoMap if not matched
  auto getMatchedSceneInfoMap(
    SensorMap<SensorData> const& sensorDataMap,
    SensorMap<std::vector<SceneInfo>> const& sceneMap,
    SensorMap<ModeMap<SceneInfo>>& sceneInfoMap)
  -> bool;

  // return raw num of the input raws
  auto calculateRawNum(uint8_t raws)
  -> uint32_t;

  // parse ScenarioTable <SceneId, SensorId, FeatureHint>
  auto parseScenarioTable(
    std::unordered_map<std::string, ScenarioList> const& table) -> bool;
  auto parseScenarioTableByJson() -> bool;
  auto validateScenarioTable() -> void;
  auto dumpScenarioTable() -> void;

  // transform to string for dump infos
  auto toStr(SensorMap<SensorData> const& sensorDataMap) -> std::string;
  auto toStr(std::string const& scenarioKey) -> std::string;
  auto rawsToStr(uint8_t const& raws) -> std::string;

 private:
  int32_t mLogLevel = 0;
  std::mutex mLock;
  std::vector<std::string> mCachedScenarioKeys;
  // sceneName, setId (NOT real sensorId), sceneInfoList (for all modes)
  std::unordered_map<std::string,
    SensorMap<std::vector<SceneInfo>>> mScenarioTable;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_SCENARIOTABLEPARSER_H_
