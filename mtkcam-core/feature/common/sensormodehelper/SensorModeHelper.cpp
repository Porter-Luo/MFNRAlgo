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
/* MediaTek Inc. (C) 2022. All rights reserved.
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
 ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 receiver's
 * applicable license agreements with MediaTek Inc.
 */

/**
 * @file SensorModeHelper.cpp
 * @brief Manage sensor-mode-related events,
 *        such as the decision of sensor modes,
 *        and the methods of switching sensor modes.
 */

#define LOG_TAG "SensorModeHelper"

#include "include/SensorModeHelper.h"

// Standard C header file
#include <cmath>
#include <limits>
#include <map>
#include <unordered_map>
#include <memory>
#include <set>
#include <vector>
#include <utility>

// mtkcam global header file
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/feature/sensormodehelper/SensorModeHelper_Utils.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Trace.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MTK_SENSOR_MODE_HELPER);

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

using FeatureConfigOut =
    NSCam::SMH::ISensorModeHelper_FeatureRegistry::ConfigOut;
using FeatureConfigIn =
    NSCam::SMH::ISensorModeHelper_FeatureRegistry::ConfigIn;
using FeatureReqOut =
    NSCam::SMH::ISensorModeHelper_FeatureRegistry::ReqOut;
using FeatureReqIn =
    NSCam::SMH::ISensorModeHelper_FeatureRegistry::ReqIn;

static uint32_t g_prolong_mask_ =
    NSCam::SMH::Scenario::kStagger3DOL|
    NSCam::SMH::Scenario::kStagger2DOL|
    NSCam::SMH::Scenario::kDCG12bit|
    NSCam::SMH::Scenario::kDCG14bit|
    NSCam::SMH::Scenario::kLBMF2EXP|
    NSCam::SMH::Scenario::kDcgAp2EXP;

static uint32_t g_feature_mask_ =
    NSCam::SMH::Scenario::kRGBW|
    NSCam::SMH::Scenario::kStaggerMask|
    NSCam::SMH::Scenario::kMStreamMask|
    NSCam::SMH::Scenario::kDCGMask|
    NSCam::SMH::Scenario::kLBMFMask|
    NSCam::SMH::Scenario::kDcgApMask;

namespace NSCam {
namespace SMH {
/******************************************************************************
 *
 ******************************************************************************/
SensorModeHelper::
SensorModeHelper() {
  debug_ = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.sensorModeHelper.debug", 0);
  force_switch_policy_ = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.sensorModeHelper.switchPolicy", -1);
}

/******************************************************************************
 * Implementation of ISensorModeHelper
 ******************************************************************************/
bool
SensorModeHelper::
evaluateConfiguration(
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  if (config_in.scenario_combination == Scenario::kNoN)
    return true;

  // store config_info_
  ConfigInfo config_info;
  config_info.scenario = config_in.scenario;
  config_info.scenario_combination = config_in.scenario_combination;
  config_info.sensor_mode = config_in.sensor_mode;
  config_info_.emplace(config_in.sensor_id, config_info);

  // store config_in as req_in
  ReqInfo req_info;
  req_info.scenario = refineScenario(config_in.scenario);
  req_info.sensor_mode = config_in.sensor_mode;
  req_info_.emplace(config_in.sensor_id, req_info);

  // build mode_2_ssgroup_map_
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return false;
  }

  SensorStaticInfo sensorStaticInfo = {};
  uint32_t sensorDev = hal_sensor_list->querySensorDevIdx(config_in.sensor_id);
  hal_sensor_list->querySensorStaticInfo(sensorDev, &sensorStaticInfo);

  IHalSensor* hal_sensor =
      hal_sensor_list->createSensor(LOG_TAG, config_in.sensor_id);
  if (hal_sensor == NULL) {
    MY_LOGE("hal_sensor == NULL!!!");
    return false;
  }

  if (!mode_2_ssgroup_map_.count(config_in.sensor_id)) {
    for (uint32_t sensor_mode = SENSOR_SCENARIO_ID_MIN;
        sensor_mode < sensorStaticInfo.SensorModeNum; ++sensor_mode) {
      std::vector<uint32_t> ssgroup;
      hal_sensor->sendCommand(
          hal_sensor_list->querySensorDevIdx(config_in.sensor_id),
          SENSOR_CMD_GET_SEAMLESS_SCENARIOS,
          (MUINTPTR)&sensor_mode,
          (MUINTPTR)&ssgroup, 0);
      if (!ssgroup.empty() && ssgroup.at(0) != 0xff) {
        mode_2_ssgroup_map_.try_emplace(
            config_in.sensor_id).first->second.emplace(
            sensor_mode, std::set<uint32_t>(ssgroup.begin(), ssgroup.end()));
      }
    }
  }

  hal_sensor->destroyInstance(LOG_TAG);

  // build scene_2_mode_map_ && scene_2_ops_map_ by features
  for (auto const& [scenario, config_ops] : kConfigMap) {
    if (((scenario ^ config_in.scenario_combination) + scenario) ==
        config_in.scenario_combination) {
      FeatureConfigOut feature_config_out;
      FeatureConfigIn feature_config_in;
      feature_config_in.sensor_id = config_in.sensor_id;
      feature_config_in.sensor_mode = config_in.sensor_mode;
      feature_config_in.has_video_consumer = config_in.has_video_consumer;
      feature_config_in.req_fps = config_in.req_fps;
      auto ret = config_ops(
          dynamic_cast<ISensorModeHelper_FeatureRegistry*>(this),
          &feature_config_out,
          feature_config_in);
      if (!ret) {
        MY_LOGF("[%d] config_ops of scenario:%s failed!!!",
            config_in.sensor_id, NSCam::SMH::toString(scenario).c_str());
      }
    }
  }

  // build scene_2_mode_map_ && scene_2_ops_map_ by default
  addDefaultScenario(config_in.sensor_id);

  dumpConfiguration(config_in.sensor_id);

  // check the correctness of config_in.sensor_mode
  if (!config_in.bypass_check && !checkConfigSensorMode(config_in)) {
    MY_LOGF("[%d] checkConfigSensorMode failed!!!", config_in.sensor_id);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
SensorModeHelper::
evaluateRequest(
    ReqOut* req_out,
    const ReqIn& req_in) {
  if (!req_info_.count(req_in.sensor_id)) {
    return true;
  }

  /*
  // MTK_HALCORE_SENSOR_SCENARIO
  auto eForce = req_in.app_control_meta->
      entryFor(MTK_SEAMLESS_FEATURE_FORCE_SENSOR_MODE);
  if (!eForce.isEmpty() & eForce.count() % 2 == 0) {
    for (auto i = 0; i < eForce.count(); i += 2) {
      if (eForce.itemAt(i, NSCam::Type2Type<MINT32>()) == req_in.sensor_id) {
        auto forceMode = eForce.itemAt(i+1, NSCam::Type2Type<MINT32>());
        req_out->sensor_mode = forceMode;
        MY_LOGD("sensor_id %d, user force set sensor_mode as %d"
                , req_in.sensor_id, req_out->sensor_mode);
      }
    }
  }*/

  auto const prev_req_info = req_info_.at(req_in.sensor_id);

  // refine req_in.scenario
  uint32_t refined_scenario = refineScenario(req_in.scenario);

  // infer switch code
  req_info_.at(req_in.sensor_id).switch_code =
      inferSwitchCode(req_in, prev_req_info, refined_scenario);

  if (req_info_.at(req_in.sensor_id).switch_code & SwitchCode::kOK) {
    // infer sensor mode
    auto ret = inferSensorMode(
        req_out, req_in, prev_req_info, refined_scenario);
    if (!ret) {
      dumpFatal(req_in, &prev_req_info);
      MY_LOGF("[%d] req_no:%d inferSensorMode failed!!!",
          req_in.sensor_id, req_in.req_no);
    }

    // infer switch_policy
    req_info_.at(req_in.sensor_id).switch_policy =
        req_out->switch_policy =
        inferSwitchPolicy(req_out, req_in, prev_req_info);
  } else {
    req_out->scenario = prev_req_info.scenario;
    req_out->sensor_mode = prev_req_info.sensor_mode;
  }

  // update req_info_
  if (req_info_.at(req_in.sensor_id).switch_code & SwitchCode::kOK) {
    req_info_.at(req_in.sensor_id).scenario = req_out->scenario;
    req_info_.at(req_in.sensor_id).sensor_mode = req_out->sensor_mode;
    req_info_.at(req_in.sensor_id).is_scenario_changed =
        (req_out->scenario != prev_req_info.scenario);
    req_info_.at(req_in.sensor_id).is_sensor_mode_changed =
        (req_out->sensor_mode != prev_req_info.sensor_mode);
  } else {
    if (req_info_.at(req_in.sensor_id).is_scenario_changed) {
      req_info_.at(req_in.sensor_id).is_scenario_changed = false;
    }
    if (req_info_.at(req_in.sensor_id).is_sensor_mode_changed) {
      req_info_.at(req_in.sensor_id).is_sensor_mode_changed = false;
    }
  }

  // do req_ops
  {
    auto ret = doReqOps(req_out, req_in);
    if (!ret) {
      dumpFatal(req_in, &prev_req_info, &req_info_.at(req_in.sensor_id));
      MY_LOGF("[%d] req_no:%d doReqOps failed!!!",
          req_in.sensor_id, req_in.req_no);
    }
  }

  if (!req_in.is_zsl) {
    updateSensorModeMetadata(req_out, req_in);
    updateProlongMetadata(req_out, req_in, prev_req_info);
    updateSensorSizeMetadata(req_out, req_in);
    updateSensorScenarioMetadata(req_out, req_in);

    // TODO(MTK): refine this
    // set bin_type
    if (mode_2_hw_setting_.count(req_in.sensor_id) &&
        mode_2_hw_setting_.at(req_in.sensor_id).count(req_out->sensor_mode)) {
      req_out->bin_type = mode_2_hw_setting_.at(
          req_in.sensor_id).at(req_out->sensor_mode).bin_type;
    }
    if (req_out->bin_type == NSCam::camsys::camcoordinator::Bin::BIN_AUTO) {
      MY_LOGF("[%d] sensor_mode:%d not found in hw setting "
          "and not set by feature",
          req_in.sensor_id, req_out->sensor_mode);
    }
  }

  // debug
  if (req_info_.at(req_in.sensor_id).switch_code != SwitchCode::kNoNeed ||
      req_in.is_capture || debug_) {
    dumpDbgInfo(*req_out, req_in, prev_req_info);
  }

  // Dump sys trace
  if (req_info_.at(req_in.sensor_id).switch_code != SwitchCode::kNoNeed) {
    CAM_TRACE_FMT_BEGIN("SMH::evalReq(%d) Req:%d %d->%d",
      req_in.sensor_id, req_in.req_no,
      prev_req_info.sensor_mode, req_out->sensor_mode);
    CAM_TRACE_FMT_END();
  }

  // TODO(MTK): look for a better solution?
  // Roll back to req_info_ of the original pipeline while kPipelineReconfigure
  if (req_info_.at(req_in.sensor_id).switch_policy ==
      SwitchPolicy::kPipelineReconfigure) {
    req_info_.at(req_in.sensor_id) = prev_req_info;
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
SensorModeHelper::
tryEvaluateRequest(
    ReqOut* req_out,
    const ReqIn& req_in) {
  if (!req_info_.count(req_in.sensor_id)) {
    return true;
  }

  auto const prev_req_info = req_info_.at(req_in.sensor_id);

  // refine req_in.scenario
  uint32_t refined_scenario = refineScenario(req_in.scenario);

  // infer switch code
  auto const switch_code =
      inferSwitchCode(req_in, prev_req_info, refined_scenario);

  if (switch_code & SwitchCode::kOK) {
    // infer sensor mode
    auto ret = inferSensorMode(
        req_out, req_in, prev_req_info, refined_scenario);
    if (!ret) {
      dumpFatal(req_in, &prev_req_info);
      MY_LOGE("[%d] req_no:%d inferSensorMode failed!!!",
          req_in.sensor_id, req_in.req_no);
      return false;
    }

    // infer switch_policy
    req_out->switch_policy =
        inferSwitchPolicy(req_out, req_in, prev_req_info);
  } else {
    req_out->scenario = prev_req_info.scenario;
    req_out->sensor_mode = prev_req_info.sensor_mode;
  }

  dumpDbgInfo(*req_out, req_in, prev_req_info, true);

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
SensorModeHelper::
getScenario(
    const uint32_t& sensor_id) const {
  if (req_info_.count(sensor_id)) {
    return req_info_.at(sensor_id).scenario;
  } else {
    return 0xff;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
SensorModeHelper::
queryAllPossibleScenario(const uint32_t &sensor_id) const {
  if (!config_info_.count(sensor_id)) {
    MY_LOGF("sensor id %d not found", sensor_id);
  }
  return config_info_.at(sensor_id).scenario_combination;
}

/******************************************************************************
 *
 ******************************************************************************/
std::set<uint32_t>
SensorModeHelper::
getSensorMode(
    const uint32_t& sensor_id,
    const uint32_t& scenario) const {
  if (!scene_2_mode_map_.count(sensor_id))
    return {};

  std::set<uint32_t> candidate_mode;
  uint32_t tmp_scenario = static_cast<uint32_t>(scenario);
  uint8_t cnt = 0;
  auto const& scene_2_mode = scene_2_mode_map_.at(sensor_id);
  while (tmp_scenario) {
    if (tmp_scenario ^ ((tmp_scenario >> 1) << 1)) {
      Scenario scenario = static_cast<Scenario>((1UL << cnt));
      if (scene_2_mode.count(scenario)) {
        if (!candidate_mode.empty()) {
          std::set<uint32_t> s1 = candidate_mode;
          std::set<uint32_t> s2 = scene_2_mode.at(scenario);
          candidate_mode.clear();

          std::set_intersection(
              s1.begin(), s1.end(), s2.begin(), s2.end(),
              std::inserter(candidate_mode, candidate_mode.begin()));
        } else {
          candidate_mode = scene_2_mode.at(scenario);
        }
      } else {
        MY_LOGW_IF(debug_, "[%d] no sensor mode for scenario:%s!!!", sensor_id,
            NSCam::SMH::toString(static_cast<Scenario>(scenario)).c_str());
        break;
      }
    }

    tmp_scenario >>= 1;
    ++cnt;
  }
  return candidate_mode;
}

/******************************************************************************
 *
 ******************************************************************************/
std::vector<std::map<uint32_t, uint32_t>>
SensorModeHelper::
queryAllSensorModeScenarioInGroup(
    const uint32_t &sensor_id) const {
  if (!scene_2_mode_map_.count(sensor_id)) {
    MY_LOGW("sensorId %d not found, return emptyset", sensor_id);
    return {};
  }

  std::unordered_map<uint32_t, uint32_t> sensor_mode_scenarios;
  for (auto const &[sensor_scenario, sensor_modes] :
       scene_2_mode_map_.at(sensor_id)) {
    for (auto const& sensor_mode : sensor_modes) {
      if (sensor_mode_scenarios.count(sensor_mode))
        sensor_mode_scenarios[sensor_mode] |= sensor_scenario;
      else
        sensor_mode_scenarios[sensor_mode] = sensor_scenario;
    }
  }

  std::vector<std::map<uint32_t, uint32_t>> all_sensor_mode_scenario_ingroup;

  if (mode_2_ssgroup_map_.count(sensor_id)) {
    auto &mode_2_ssgroup = mode_2_ssgroup_map_.at(sensor_id);
    auto popSensorScenario = [&sensor_mode_scenarios](uint32_t sensor_mode) {
      //  pick up the sensor mode's scenario for labeling group and
      //  remove sensor mode, scenario pair for labeled check
      auto scenario = sensor_mode_scenarios.at(sensor_mode);
      sensor_mode_scenarios.erase(sensor_mode);
      return scenario;
    };

    for (auto const &[sensor_mode, other_sensor_modes] : mode_2_ssgroup) {
      //  if sensor mode not label
      if (sensor_mode_scenarios.count(sensor_mode)) {
        // group all related sensor mode
        std::map<uint32_t, uint32_t> mode_2_scenario_ingroup;
        mode_2_scenario_ingroup[sensor_mode] = popSensorScenario(sensor_mode);
        for (auto const &other_mode : other_sensor_modes)
          if (sensor_mode_scenarios.count(other_mode))
            mode_2_scenario_ingroup[other_mode] = popSensorScenario(other_mode);

        all_sensor_mode_scenario_ingroup.push_back(
            std::move(mode_2_scenario_ingroup));
      }
    }
  }

  for (auto &remain_mode_scenario : sensor_mode_scenarios) {
    all_sensor_mode_scenario_ingroup.push_back({
        { remain_mode_scenario.first, remain_mode_scenario.second } ,
    });
  }

  return all_sensor_mode_scenario_ingroup;
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
setHwSetting(
    const uint32_t& sensor_id,
    const std::map<uint32_t, HwSetting>& hw_setting) {
  for (auto const& [sensor_mode, setting] : hw_setting) {
    setHwSetting(sensor_id, sensor_mode, setting);
  }

  if (debug_) {
    auto const& mode_2_hw_setting = mode_2_hw_setting_.at(sensor_id);
    for (auto const& [sensor_mode, hw_setting] : mode_2_hw_setting) {
      MY_LOGD("[%d][hw_setting] sensor_mode:%d %s",
          sensor_id, sensor_mode,
          NSCam::SMH::toString(hw_setting).c_str());
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
setHwSetting(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const HwSetting& hw_setting) {
  mode_2_hw_setting_.try_emplace(
      sensor_id).first->second.try_emplace(sensor_mode, hw_setting);
}

/******************************************************************************
 * Implementation of ISensorModeHelper_FeatureRegistry
 ******************************************************************************/
bool
SensorModeHelper::
addScenario(
    const ScenarioInfo& scenario_info) {
  if (debug_) {
    MY_LOGD("%s", NSCam::SMH::toString(scenario_info).c_str());
  }

  uint32_t tmp_scenario = static_cast<uint32_t>(scenario_info.scenario);
  uint8_t cnt = 0;
  while (tmp_scenario) {
    if (tmp_scenario ^ ((tmp_scenario >> 1) << 1)) {
      Scenario scenario = static_cast<Scenario>((1UL << cnt));

      scene_2_mode_map_.try_emplace(
          scenario_info.sensor_id).first->second.try_emplace(
          scenario).first->second.insert(scenario_info.sensor_mode);
    }
    tmp_scenario >>= 1;
    ++cnt;
  }

  if (scenario_info.ops) {
    scene_2_ops_map_.try_emplace(
        scenario_info.sensor_id).first->second.try_emplace(
        scenario_info.scenario,
        std::make_tuple(scenario_info.ops, scenario_info.ops_name));
  }

  if (scenario_info.scenario & (Scenario::kSizeMask ^ kBinMode)) {
    non_bin_mode_list_.try_emplace(
      scenario_info.sensor_id).first->second.insert(
      scenario_info.sensor_mode);
  } else {
    bin_mode_list_.try_emplace(
      scenario_info.sensor_id).first->second.insert(
      scenario_info.sensor_mode);
  }

  if (scenario_info.scenario & (Scenario::kPatternMask ^ kBayerPattern)) {
    non_bayer_mode_list_.try_emplace(
      scenario_info.sensor_id).first->second.insert(
      scenario_info.sensor_mode);
  } else {
    bayer_mode_list_.try_emplace(
      scenario_info.sensor_id).first->second.insert(
      scenario_info.sensor_mode);
  }

  if (scenario_info.scenario & g_feature_mask_) {
    feature_mode_list_.try_emplace(
      scenario_info.sensor_id).first->second.insert(
      scenario_info.sensor_mode);
  } else {
    non_feature_mode_list_.try_emplace(
      scenario_info.sensor_id).first->second.insert(
      scenario_info.sensor_mode);
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
SensorModeHelper::
refineScenario(
    const uint32_t& src_scene) {
  uint32_t dst_scene = src_scene;

  if (!(src_scene & Scenario::kSizeMask))
    dst_scene |= kBinMode;

  if (!(src_scene & Scenario::kPatternMask))
    dst_scene |= kBayerPattern;

  return dst_scene;
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
addDefaultScenario(const uint32_t& sensor_id) {
  std::set<uint32_t> redundant_mode_list;

  // create hal_sensor && sensor_static_info
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return;
  }

  IHalSensor* hal_sensor =
      hal_sensor_list->createSensor(LOG_TAG, sensor_id);
  if (hal_sensor == NULL) {
    MY_LOGE("hal_sensor == NULL!!!");
    return;
  }

  NSCam::SensorStaticInfo sensor_static_info;
  hal_sensor_list->searchSensors();
  hal_sensor_list->querySensorStaticInfo(
      hal_sensor_list->querySensorDevIdx(sensor_id),
      &sensor_static_info);

  // lambda function
  auto dumpSensorModeSet = [&](
      const std::set<uint32_t>& sensor_mode_set,
      const char* user_str) -> void {
    std::ostringstream oss;
    oss << "[" << user_str
        <<  "] sensor_mode_set:";
    for (auto const& sensor_mode : sensor_mode_set) {
      oss << sensor_mode << ' ';
    }
    MY_LOGD("%s", oss.str().c_str());
  };

  // add kBinMode to scene_2_mode_map_ for feature-updated sensor modes
  if (debug_ > 1) {
    if (bin_mode_list_.count(sensor_id)) {
      auto const& bin_mode_list = bin_mode_list_.at(sensor_id);
      dumpSensorModeSet(bin_mode_list, "bin_mode_list_before");
    }
    if (non_bin_mode_list_.count(sensor_id)) {
      auto const& non_bin_mode_list = non_bin_mode_list_.at(sensor_id);
      dumpSensorModeSet(non_bin_mode_list, "non_bin_mode_list_before");
    }
  }

  if (bin_mode_list_.count(sensor_id)) {
    auto& bin_mode_list = bin_mode_list_.at(sensor_id);
    if (non_bin_mode_list_.count(sensor_id)) {
      auto const& non_bin_mode_list = non_bin_mode_list_.at(sensor_id);
      for (auto const& non_bin_mode : non_bin_mode_list) {
        auto found = bin_mode_list.find(non_bin_mode);
        if (found != bin_mode_list.end()) {
          bin_mode_list.erase(found);
        }
      }
    }

    for (auto it = bin_mode_list.begin(); it != bin_mode_list.end();) {
      if (NSCam::SMH::is_bin(sensor_id, *it, &sensor_static_info)) {
        scene_2_mode_map_.try_emplace(
            sensor_id).first->second.try_emplace(
            Scenario::kBinMode).first->second.insert(*it);
        ++it;
      } else {
        redundant_mode_list.insert(*it);
        it = bin_mode_list.erase(it);
      }
    }
  }

  if (debug_ > 1) {
    if (bin_mode_list_.count(sensor_id)) {
      auto const& bin_mode_list = bin_mode_list_.at(sensor_id);
      dumpSensorModeSet(bin_mode_list, "bin_mode_list_after");
    }
    if (non_bin_mode_list_.count(sensor_id)) {
      auto const& non_bin_mode_list = non_bin_mode_list_.at(sensor_id);
      dumpSensorModeSet(non_bin_mode_list, "non_bin_mode_list_after");
    }
  }

  // add kBayerPattern to scene_2_mode_map_ for feature-updated sensor modes
  if (debug_ > 1) {
    if (bayer_mode_list_.count(sensor_id)) {
      auto const& bayer_mode_list = bayer_mode_list_.at(sensor_id);
      dumpSensorModeSet(bayer_mode_list, "bayer_mode_list_before");
    }
    if (non_bayer_mode_list_.count(sensor_id)) {
      auto const& non_bayer_mode_list = non_bayer_mode_list_.at(sensor_id);
      dumpSensorModeSet(non_bayer_mode_list, "non_bayer_mode_list_before");
    }
  }

  if (bayer_mode_list_.count(sensor_id)) {
    auto& bayer_mode_list = bayer_mode_list_.at(sensor_id);
    if (non_bayer_mode_list_.count(sensor_id)) {
      auto const& non_bayer_mode_list = non_bayer_mode_list_.at(sensor_id);
      for (auto const& non_bayer_mode : non_bayer_mode_list) {
        auto found = bayer_mode_list.find(non_bayer_mode);
        if (found != bayer_mode_list.end()) {
          bayer_mode_list.erase(found);
        }
      }
    }

    for (auto it = bayer_mode_list.begin(); it != bayer_mode_list.end();) {
      if (NSCam::SMH::is_bayer(sensor_id, *it, &sensor_static_info)) {
        scene_2_mode_map_.try_emplace(
            sensor_id).first->second.try_emplace(
            Scenario::kBayerPattern).first->second.insert(*it);
        ++it;
      } else {
        redundant_mode_list.insert(*it);
        it = bayer_mode_list.erase(it);
      }
    }
  }

  if (debug_ > 1) {
    if (bayer_mode_list_.count(sensor_id)) {
      auto const& bayer_mode_list = bayer_mode_list_.at(sensor_id);
      dumpSensorModeSet(bayer_mode_list, "bayer_mode_list_after");
    }
    if (non_bayer_mode_list_.count(sensor_id)) {
      auto const& non_bayer_mode_list = non_bayer_mode_list_.at(sensor_id);
      dumpSensorModeSet(non_bayer_mode_list, "non_bayer_mode_list_after");
    }
  }

  // filter out non-feature mode for feature-updated sensor modes
  if (debug_ > 1) {
    if (feature_mode_list_.count(sensor_id)) {
      auto const& feature_mode_list = feature_mode_list_.at(sensor_id);
      dumpSensorModeSet(feature_mode_list, "feature_mode_list_before");
    }
    if (non_feature_mode_list_.count(sensor_id)) {
      auto const& non_feature_mode_list = non_feature_mode_list_.at(sensor_id);
      dumpSensorModeSet(non_feature_mode_list, "non_feature_mode_list_before");
    }
  }

  if (non_feature_mode_list_.count(sensor_id)) {
    auto& non_feature_mode_list = non_feature_mode_list_.at(sensor_id);
    if (feature_mode_list_.count(sensor_id)) {
      auto const& feature_mode_list = feature_mode_list_.at(sensor_id);
      for (auto const& feature_mode : feature_mode_list) {
        auto found = non_feature_mode_list.find(feature_mode);
        if (found != non_feature_mode_list.end()) {
          non_feature_mode_list.erase(found);
        }
      }
    }

    for (auto it = non_feature_mode_list.begin();
        it != non_feature_mode_list.end();) {
      if (NSCam::SMH::is_vhdr(sensor_id, *it, &sensor_static_info) ||
          NSCam::SMH::is_rgbw(sensor_id, *it, hal_sensor_list, hal_sensor)) {
        redundant_mode_list.insert(*it);
        it = non_feature_mode_list.erase(it);
      } else {
        ++it;
      }
    }
  }

  if (debug_ > 1) {
    if (feature_mode_list_.count(sensor_id)) {
      auto const& feature_mode_list = feature_mode_list_.at(sensor_id);
      dumpSensorModeSet(feature_mode_list, "feature_mode_list_after");
    }
    if (non_feature_mode_list_.count(sensor_id)) {
      auto const& non_feature_mode_list = non_feature_mode_list_.at(sensor_id);
      dumpSensorModeSet(non_feature_mode_list, "non_feature_mode_list_after");
    }
  }

  // remove redundant sensor mode
  dumpSensorModeSet(redundant_mode_list, "redundant_mode_list");
  if (scene_2_mode_map_.count(sensor_id)) {
    auto& scene_2_mode_map = scene_2_mode_map_.at(sensor_id);
    for (auto& [scenario, mode_list] : scene_2_mode_map) {
      std::set<uint32_t> old_mode_list = mode_list;
      mode_list.clear();

      std::set_difference(
          old_mode_list.begin(), old_mode_list.end(),
          redundant_mode_list.begin(), redundant_mode_list.end(),
          std::inserter(mode_list, mode_list.begin()));
    }
  }

  hal_sensor->destroyInstance(LOG_TAG);

  // add basic mode (kBinMode && kBayerPattern && !feature)
  // to scene_2_mode_map_ for default sensor modes
  if (mode_2_ssgroup_map_.count(sensor_id)) {
    auto const& mode_2_ssgroup = mode_2_ssgroup_map_.at(sensor_id);

    std::set<uint32_t> union_mode;
    if (non_bin_mode_list_.count(sensor_id) &&
        non_bayer_mode_list_.count(sensor_id)) {
      std::set_union(
        non_bin_mode_list_.at(sensor_id).begin(),
        non_bin_mode_list_.at(sensor_id).end(),
        non_bayer_mode_list_.at(sensor_id).begin(),
        non_bayer_mode_list_.at(sensor_id).end(),
        std::inserter(union_mode, union_mode.begin()));
    } else if (non_bin_mode_list_.count(sensor_id)) {
      union_mode = non_bin_mode_list_.at(sensor_id);
    } else if (non_bayer_mode_list_.count(sensor_id)) {
      union_mode = non_bayer_mode_list_.at(sensor_id);
    }

    for (auto const& sensor_mode : union_mode) {
      if (!mode_2_ssgroup.count(sensor_mode))
        continue;

      auto const& ss_group = mode_2_ssgroup.at(sensor_mode);
      for (auto const& ss_mode : ss_group) {
        if (!union_mode.count(ss_mode) &&
            (!bin_mode_list_.count(sensor_id)
                || !bin_mode_list_.at(sensor_id).count(ss_mode)) &&
            (!bayer_mode_list_.count(sensor_id)
                || !bayer_mode_list_.at(sensor_id).count(ss_mode))) {
          if (isBasicSensorMode(sensor_id, ss_mode)) {
            scene_2_mode_map_.try_emplace(
                sensor_id).first->second.try_emplace(
                Scenario::kBinMode).first->second.insert(ss_mode);
            scene_2_mode_map_.try_emplace(
                sensor_id).first->second.try_emplace(
                Scenario::kBayerPattern).first->second.insert(ss_mode);
            break;
          }
        }
      }  // for-loop over ss_group
    }  // for-loop over union_mode
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
SensorModeHelper::
isBasicSensorMode(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode) {
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return false;
  }

  IHalSensor* hal_sensor =
      hal_sensor_list->createSensor(LOG_TAG, sensor_id);
  if (hal_sensor == NULL) {
    MY_LOGE("hal_sensor == NULL!!!");
    return false;
  }

  NSCam::SensorStaticInfo sensor_static_info;
  hal_sensor_list->searchSensors();
  hal_sensor_list->querySensorStaticInfo(
      hal_sensor_list->querySensorDevIdx(sensor_id),
      &sensor_static_info);

  if (!NSCam::SMH::is_bin(
      sensor_id, sensor_mode, &sensor_static_info)) {
    MY_LOGD_IF(debug_, "!is_bin sensor_mode:%d", sensor_mode);
    return false;
  }

  if (!NSCam::SMH::is_bayer(
      sensor_id, sensor_mode, &sensor_static_info)) {
    MY_LOGD_IF(debug_, "is_4cell sensor_mode:%d", sensor_mode);
    return false;
  }

  if (NSCam::SMH::is_vhdr(
      sensor_id, sensor_mode, &sensor_static_info)) {
    MY_LOGD_IF(debug_, "is_vhdr sensor_mode:%d", sensor_mode);
    return false;
  }

  if (NSCam::SMH::is_rgbw(
      sensor_id, sensor_mode, hal_sensor_list, hal_sensor)) {
    MY_LOGD_IF(debug_, "is_rgbw sensor_mode:%d", sensor_mode);
    return false;
  }

  hal_sensor->destroyInstance(LOG_TAG);

  MY_LOGD_IF(debug_, "isBasicSensorMode sensor_mode:%d", sensor_mode);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
SensorModeHelper::
checkConfigSensorMode(
    const ConfigIn& config_in) {
  if (!scene_2_mode_map_.count(config_in.sensor_id)) {
    MY_LOGW("[%d] no scene_2_mode_map_!!!", config_in.sensor_id);
    return true;
  }
  auto const& scene_2_mode = scene_2_mode_map_.at(config_in.sensor_id);

  uint32_t refined_scenario = refineScenario(config_in.scenario);
  uint32_t tmp_scenario = refined_scenario;
  uint8_t cnt = 0;
  while (tmp_scenario) {
    if (tmp_scenario ^ ((tmp_scenario >> 1) << 1)) {
      Scenario scenario = static_cast<Scenario>((1 << cnt));

      if (scenario == Scenario::kBinMode) {
        if (!is_bin(config_in.sensor_id, config_in.sensor_mode)) {
          MY_LOGE("[%d] {config scenario->config sensor mode}:{%s->%d} "
              "sensor_mode:%d is not kBinMode!!!",
              config_in.sensor_id,
              NSCam::SMH::toString(
                  static_cast<Scenario>(refined_scenario)).c_str(),
              config_in.sensor_mode, config_in.sensor_mode);
          return false;
        }
      } else if (scenario == Scenario::kBayerPattern) {
        if (!is_bayer(config_in.sensor_id, config_in.sensor_mode)) {
          MY_LOGE("[%d] {config scenario->config sensor mode}:{%s->%d} "
              "sensor_mode:%d is not kBayerPattern!!!",
              config_in.sensor_id,
              NSCam::SMH::toString(
                  static_cast<Scenario>(refined_scenario)).c_str(),
              config_in.sensor_mode, config_in.sensor_mode);
          return false;
        }
      } else if (!scene_2_mode.count(scenario)) {
        MY_LOGE("[%d] {config scenario->config sensor mode}:{%s->%d} "
            "no scenario:%s is registered!!!",
            config_in.sensor_id,
            NSCam::SMH::toString(
                static_cast<Scenario>(refined_scenario)).c_str(),
            config_in.sensor_mode,
            NSCam::SMH::toString(static_cast<Scenario>(scenario)).c_str());
        return false;
      } else if (!scene_2_mode.at(scenario).count(config_in.sensor_mode)) {
        MY_LOGE("[%d] {config scenario->config sensor mode}:{%s->%d} "
            "no sensor_mode:%d is registered for scenario:%s!!!",
            config_in.sensor_id,
            NSCam::SMH::toString(
                static_cast<Scenario>(refined_scenario)).c_str(),
            config_in.sensor_mode,
            config_in.sensor_mode,
            NSCam::SMH::toString(static_cast<Scenario>(scenario)).c_str());
        return false;
      }
    }

    tmp_scenario >>= 1;
    ++cnt;
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
SensorModeHelper::SwitchCode
SensorModeHelper::
inferSwitchCode(
    const ReqIn& req_in,
    const ReqInfo& prev_req_info,
    const uint32_t& refined_scenario) {
  if (refined_scenario == prev_req_info.scenario) {
    return SwitchCode::kNoNeed;
  }

  auto entry = req_in.app_control_meta->entryFor(MTK_MULTICAM_ALL_LOW_FPS);
  if (!entry.isEmpty() && !(entry.count() % 2)) {
    for (int i = 0; i < entry.count(); i+=2) {
      auto parsedSensorId = entry.itemAt(i, Type2Type<MINT32>());
      auto parsedMode = entry.itemAt(i+1, Type2Type<MINT32>());
      if (parsedMode == MTK_MULTICAM_LOW_FPS_TRANSISTION_LOW_TO_HIGH &&
          parsedSensorId == req_in.sensor_id) {
        return SwitchCode::kOK;
      }
    }
  }

  if (req_in.switch_policy != SwitchPolicy::kSeamlessSwitch) {
    return SwitchCode::kOK;
  }

  if (req_in.is_zsl_pending) {
    return SwitchCode::kZSLNotReady;
  }

  bool need_prolong = ((req_in.scenario & g_prolong_mask_) ||
      (prev_req_info.scenario & g_prolong_mask_));
  bool is_prolong =
      (prev_req_info.prolong_value == MTK_HDR_PROLONG_FRAME_LENGTH_MAIN);
  if (need_prolong && !is_prolong) {
    uint8_t switch_code = SwitchCode::kProlongNotReady;
    if (req_in.is_capture) {
      switch_code |= SwitchCode::kOK;
    }
    return static_cast<SwitchCode>(switch_code);
  }

  return SwitchCode::kOK;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
SensorModeHelper::
inferSensorMode(
    ReqOut* req_out,
    const ReqIn& req_in,
    const ReqInfo& prev_req_info,
    const uint32_t& refined_scenario) {
  if (!scene_2_mode_map_.count(req_in.sensor_id)) {
    MY_LOGE("[%d] req_no:%d no scene_2_mode_map_!!!",
        req_in.sensor_id, req_in.req_no);
    return false;
  }
  auto const& scene_2_mode = scene_2_mode_map_.at(req_in.sensor_id);

  std::set<uint32_t> candidate_mode;
  uint32_t tmp_scenario = refined_scenario;
  uint8_t cnt = 0;
  while (tmp_scenario) {
    if (tmp_scenario ^ ((tmp_scenario >> 1) << 1)) {
      Scenario scenario = static_cast<Scenario>((1UL << cnt));
      if (scene_2_mode.count(scenario)) {
        if (!candidate_mode.empty()) {
          std::set<uint32_t> s1 = candidate_mode;
          std::set<uint32_t> s2 = scene_2_mode.at(scenario);
          candidate_mode.clear();

          std::set_intersection(
              s1.begin(), s1.end(), s2.begin(), s2.end(),
              std::inserter(candidate_mode, candidate_mode.begin()));
        } else {
          candidate_mode = scene_2_mode.at(scenario);
        }
      } else {
        MY_LOGE("[%d] req_no:%d no sensor mode for scenario:%s!!!",
            req_in.sensor_id, req_in.req_no,
            NSCam::SMH::toString(
                static_cast<Scenario>(refined_scenario)).c_str());
        return false;
      }
    }

    tmp_scenario >>= 1;
    ++cnt;
  }

  if (candidate_mode.size() == 1) {
    req_out->scenario = refined_scenario;
    req_out->sensor_mode = (*candidate_mode.begin());
    return true;
  } else if (candidate_mode.size() > 1) {
    if (!mode_2_ssgroup_map_.count(req_in.sensor_id)) {
      req_out->scenario = refined_scenario;
      req_out->sensor_mode = (*candidate_mode.begin());

      std::ostringstream oss;
      for (auto const& sensor_mode : candidate_mode) {
        oss << sensor_mode << '/';
      }
      MY_LOGW("[%d] req_no:%d {scenario->sensor mode}:{%s->%s} "
          "more than one sensor mode is inferred without mode_2_ssgroup!!!",
          req_in.sensor_id, req_in.req_no,
          NSCam::SMH::toString(
              static_cast<Scenario>(refined_scenario)).c_str(),
          oss.str().c_str());
      return true;
    } else {
      auto const& mode_2_ssgroup = mode_2_ssgroup_map_.at(req_in.sensor_id);
      if (!mode_2_ssgroup.count(prev_req_info.sensor_mode)) {
        req_out->scenario = refined_scenario;
        req_out->sensor_mode = (*candidate_mode.begin());

        std::ostringstream oss;
        for (auto const& sensor_mode : candidate_mode) {
          oss << sensor_mode << '/';
        }
        MY_LOGW("[%d] req_no:%d {scenario->sensor mode}:{%s->%s} "
            "more than one sensor mode is inferred without mode_2_ssgroup!!!",
            req_in.sensor_id, req_in.req_no,
            NSCam::SMH::toString(
                static_cast<Scenario>(refined_scenario)).c_str(),
            oss.str().c_str());
        return true;
      } else {
        auto const& ssgroup = mode_2_ssgroup.at(prev_req_info.sensor_mode);

        std::set<uint32_t> intersect_mode;
        std::set_intersection(
            candidate_mode.begin(), candidate_mode.end(),
            ssgroup.begin(), ssgroup.end(),
            std::inserter(intersect_mode, intersect_mode.begin()));
        if (intersect_mode.size() == 1) {
          req_out->scenario = refined_scenario;
          req_out->sensor_mode = (*intersect_mode.begin());
          return true;
        } else if (intersect_mode.size() > 1) {
          // fps pivot
          uint32_t fps_candidate = std::numeric_limits<uint32_t>::max();
          uint32_t fps_pivot = std::numeric_limits<uint32_t>::max();
          for (auto const& mode : intersect_mode) {
            uint32_t fps_diff =
                std::abs(static_cast<int32_t>(
                        get_fps(req_in.sensor_id, mode)) -
                    static_cast<int32_t>(
                        get_fps(req_in.sensor_id, prev_req_info.sensor_mode)));
            if (fps_diff < fps_pivot) {
              fps_candidate = mode;
              fps_pivot = fps_diff;
            }
          }

          req_out->scenario = refined_scenario;
          req_out->sensor_mode = fps_candidate;

          std::ostringstream oss;
          for (auto const& sensor_mode : intersect_mode) {
            oss << sensor_mode << '/';
          }
          MY_LOGW("[%d] req_no:%d {scenario->sensor mode}:{%s->%s} "
              "more than one sensor mode is inferred with mode_2_ssgroup!!!",
              req_in.sensor_id, req_in.req_no,
              NSCam::SMH::toString(
                  static_cast<Scenario>(refined_scenario)).c_str(),
              oss.str().c_str());
          return true;
        } else if (intersect_mode.empty()) {
          req_out->scenario = refined_scenario;
          req_out->sensor_mode = (*candidate_mode.begin());

          std::ostringstream oss;
          for (auto const& sensor_mode : candidate_mode) {
            oss << sensor_mode << '/';
          }
          MY_LOGW("[%d] req_no:%d {scenario->sensor mode}:{%s->%s} "
              "more than one sensor mode "
              "is inferred which are not in mode_2_ssgroup!!!",
              req_in.sensor_id, req_in.req_no,
              NSCam::SMH::toString(
                  static_cast<Scenario>(refined_scenario)).c_str(),
              oss.str().c_str());
          return true;
        }
      }
    }
  } else if (candidate_mode.empty()) {
    MY_LOGE("[%d] req_no:%d no sensor mode for scenario:%s!!!",
        req_in.sensor_id, req_in.req_no,
        NSCam::SMH::toString(
            static_cast<Scenario>(refined_scenario)).c_str());
    return false;
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
SwitchPolicy
SensorModeHelper::
inferSwitchPolicy(
    ReqOut* req_out,
    const ReqIn& req_in,
    const ReqInfo& prev_req_info) {
  auto const src_switch_policy = (force_switch_policy_ != -1) ?
      static_cast<SwitchPolicy>(force_switch_policy_) : req_in.switch_policy;

  auto entry = req_in.app_control_meta->entryFor(MTK_MULTICAM_ALL_LOW_FPS);
  if (!entry.isEmpty() && !(entry.count() % 2)) {
    for (int i = 0; i < entry.count(); i+=2) {
      auto parsedSensorId = entry.itemAt(i, Type2Type<MINT32>());
      auto parsedMode = entry.itemAt(i+1, Type2Type<MINT32>());
      if (parsedMode == MTK_MULTICAM_LOW_FPS_TRANSISTION_LOW_TO_HIGH &&
          parsedSensorId == req_in.sensor_id) {
        return SwitchPolicy::kSKR;
      }
    }
  }

  if (src_switch_policy != SwitchPolicy::kSeamlessSwitch) {
    return src_switch_policy;
  }

  if (!mode_2_hw_setting_.count(req_in.sensor_id)) {
    MY_LOGF("[%d] no mode_2_hw_setting_ is found!!!", req_in.sensor_id);
  } else if (!mode_2_hw_setting_.at(
      req_in.sensor_id).count(prev_req_info.sensor_mode)) {
    MY_LOGF("[%d] snesor_mode:%d no mode_2_hw_setting_!!!",
        req_in.sensor_id, prev_req_info.sensor_mode);
  } else if (!mode_2_hw_setting_.at(
      req_in.sensor_id).count(req_out->sensor_mode)) {
    MY_LOGF("[%d] snesor_mode:%d no mode_2_hw_setting_!!!",
        req_in.sensor_id, req_out->sensor_mode);
  }

  auto const& pre_hw_setting =
      mode_2_hw_setting_.at(req_in.sensor_id).at(prev_req_info.sensor_mode);
  auto const& cur_hw_setting =
      mode_2_hw_setting_.at(req_in.sensor_id).at(req_out->sensor_mode);

  // TODO(MTK): need to be careful with HARDWARE_MODE_DEFAULT
  // return SW stanby if hw mode change(DC mode<->OTF mode)
  MY_LOGD("[%d] pre_hw_setting.hw_mode:%d cur_hw_setting.hw_mode:%d",
      req_in.sensor_id, pre_hw_setting.hw_mode, cur_hw_setting.hw_mode);
  if (pre_hw_setting.hw_mode != cur_hw_setting.hw_mode) {
    return SwitchPolicy::kSWStanbyMode;
  }

  // TODO(MTK): find a place for platform dependent code
  // sensor mode with camsv 16p can not seamless with non-16p sensor mode
  MY_LOGD("[%d] pre_hw_setting.camsv_pixel_mode:%d "
      "cur_hw_setting.camsv_pixel_mode:%d",
      req_in.sensor_id, pre_hw_setting.camsv_pixel_mode,
      cur_hw_setting.camsv_pixel_mode);
  if ((pre_hw_setting.camsv_pixel_mode == 16
          || cur_hw_setting.camsv_pixel_mode == 16) &&
      pre_hw_setting.camsv_pixel_mode != cur_hw_setting.camsv_pixel_mode) {
    return SwitchPolicy::kSWStanbyMode;
  }

  if (!isSeamlessSwitchEnable(
      req_in.sensor_id, req_out->sensor_mode, prev_req_info.sensor_mode)) {
    return SwitchPolicy::kSWStanbyMode;
  }
  return src_switch_policy;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
SensorModeHelper::
doReqOps(
    ReqOut* req_out,
    const ReqIn& req_in) {
  bool ret = true;
  if (scene_2_ops_map_.count(req_in.sensor_id)) {
    auto const& target_scenario = req_info_.at(req_in.sensor_id).scenario;
    auto const& scene_2_ops = scene_2_ops_map_.at(req_in.sensor_id);

    std::ostringstream oss;
    oss << "req_ops:";
    for (auto const& [scenario, req_ops_tup] : scene_2_ops) {
      if (((scenario ^ target_scenario) + scenario) == target_scenario) {
        FeatureReqIn feature_req_in;
        feature_req_in.sensor_id = req_in.sensor_id;
        feature_req_in.scenario = static_cast<Scenario>(target_scenario);
        feature_req_in.is_scenario_changed =
            req_info_.at(req_in.sensor_id).is_scenario_changed;
        feature_req_in.is_capture = req_in.is_capture;
        feature_req_in.is_zsl = req_in.is_zsl;
        feature_req_in.is_prolong = (req_info_.at(req_in.sensor_id)
            .switch_code & SwitchCode::kProlongNotReady);
        feature_req_in.app_control_meta = req_in.app_control_meta;
        feature_req_in.hal_control_meta = req_in.hal_control_meta;
        feature_req_in.static_meta = req_in.static_meta;

        FeatureReqOut feature_req_out;
        feature_req_out.additional_app_meta = req_out->additional_app_meta;
        feature_req_out.additional_hal_meta = req_out->additional_hal_meta;

        ret = std::get<0>(req_ops_tup)(
            dynamic_cast<ISensorModeHelper_FeatureRegistry*>(this),
            &feature_req_out,
            feature_req_in);
        if (!ret) {
          MY_LOGE("[%d] req_no:%d scenario:%s req_ops:%s Operation failed!!!",
              req_in.sensor_id, req_in.req_no,
              NSCam::SMH::toString(scenario).c_str(),
              std::get<1>(req_ops_tup).c_str());
          break;
        }

        if (feature_req_out.bin_type !=
            NSCam::camsys::camcoordinator::Bin::BIN_AUTO) {
          if (req_out->bin_type !=
                  NSCam::camsys::camcoordinator::Bin::BIN_AUTO &&
              req_out->bin_type != feature_req_out.bin_type) {
            MY_LOGF("[%d] req_no:%d scenario:%s req_ops:%s "
                "tried to overwrite bin_type from %d to %d!!!",
                req_in.sensor_id, req_in.req_no,
                NSCam::SMH::toString(scenario).c_str(),
                std::get<1>(req_ops_tup).c_str(),
                req_out->bin_type, feature_req_out.bin_type);
          }
          req_out->bin_type = feature_req_out.bin_type;
        }

        oss << std::get<1>(req_ops_tup) << '|';
      }
    }  // for-loop over scene_2_ops

    if (debug_) {
      MY_LOGD("[%d] req_no:%d %s",
          req_in.sensor_id, req_in.req_no, oss.str().c_str());
    }
  }
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
updateSensorModeMetadata(
    ReqOut* req_out,
    const ReqIn& req_in) {
  if (!req_info_.at(req_in.sensor_id).is_sensor_mode_changed)
    return;

  if (req_info_.at(req_in.sensor_id).switch_policy ==
      SwitchPolicy::kPipelineReconfigure)
    return;

  // MTK_MULTICAM_SENSOR_RECONFIG_LIST
  IMetadata::IEntry rcfg_list_entry(MTK_MULTICAM_SENSOR_RECONFIG_LIST);
  rcfg_list_entry.push_back(req_in.sensor_id, NSCam::Type2Type<MINT32>());
  rcfg_list_entry.push_back(
      req_info_.at(req_in.sensor_id).sensor_mode, NSCam::Type2Type<MINT32>());
  req_out->additional_hal_meta->update(
      rcfg_list_entry.tag(), rcfg_list_entry);

  // TODO(MTK): consider reshutter mode
  // MTK_P1NODE_SEAMLESS_STREAMING_MODE_TRANSITION
  if (req_info_.at(req_in.sensor_id).switch_policy ==
      SwitchPolicy::kSeamlessSwitch) {
    IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
        MTK_P1NODE_SEAMLESS_STREAMING_MODE_TRANSITION,
        MTK_SEAMLESS_STREAMING_MODE_TRANSITION_COMPLETE);
  } else if (req_info_.at(req_in.sensor_id).switch_policy ==
      SwitchPolicy::kSWStanbyMode) {
    IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
        MTK_P1NODE_SEAMLESS_STREAMING_MODE_TRANSITION,
        MTK_SEAMLESS_STREAMING_MODE_TRANSITION_SW_STANDBY);
  } else if (req_info_.at(req_in.sensor_id).switch_policy ==
      SwitchPolicy::kSKR) {
    // IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    //     MTK_P1NODE_SEAMLESS_STREAMING_MODE_TRANSITION,
    //     MTK_SEAMLESS_STREAMING_MODE_TRANSITION_COMPLETE);
  }

  if (req_info_.at(req_in.sensor_id).is_sensor_mode_changed || debug_) {
    MY_LOGD("[%d] req_no:%d set MTK_MULTICAM_SENSOR_RECONFIG_LIST to "
        "(id, sensor_mode) = (%d, %d)",
        req_in.sensor_id, req_in.req_no,
        req_in.sensor_id, req_info_.at(req_in.sensor_id).sensor_mode);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
updateProlongMetadata(
    ReqOut* req_out,
    const ReqIn& req_in,
    const ReqInfo& prev_req_info) {
  // MTK_HDR_PROLONG_FRAME_LENGTH
  if (req_info_.at(req_in.sensor_id).switch_policy ==
      SwitchPolicy::kPipelineReconfigure)
    return;

  int32_t prolong_value = MTK_HDR_PROLONG_FRAME_LENGTH_NON;
  bool is_prolong =
      (prev_req_info.prolong_value == MTK_HDR_PROLONG_FRAME_LENGTH_MAIN);
  if (is_prolong &&
      (!(req_info_.at(req_in.sensor_id).switch_code & SwitchCode::kOK))) {
    prolong_value = MTK_HDR_PROLONG_FRAME_LENGTH_DISABLE;
  } else {
    if (req_in.is_capture) {
      if (req_info_.at(req_in.sensor_id).switch_code &
          SwitchCode::kProlongNotReady) {
        if (req_in.is_first_capture) {
          prolong_value |= MTK_HDR_PROLONG_FRAME_LENGTH_PRE_DUMMY;
        }
      }
      if (get_prolong_type() == ProlongType::kStreamingStable &&
          req_in.is_last_capture) {
        prolong_value |= MTK_HDR_PROLONG_FRAME_LENGTH_MAIN;
      }
    } else if (req_info_.at(req_in.sensor_id).switch_code &
        SwitchCode::kProlongNotReady) {
      prolong_value = MTK_HDR_PROLONG_FRAME_LENGTH_MAIN;
    }
  }
  if (prolong_value != MTK_HDR_PROLONG_FRAME_LENGTH_NON) {
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
        MTK_HDR_PROLONG_FRAME_LENGTH, prolong_value);
    MY_LOGD("[%d] req_no:%d set MTK_HDR_PROLONG_FRAME_LENGTH to %d",
        req_in.sensor_id, req_in.req_no, prolong_value);
  }
  req_info_.at(req_in.sensor_id).prolong_value = prolong_value;
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
updateSensorSizeMetadata(
    ReqOut* req_out,
    const ReqIn& req_in) {
  // MTK_HAL_REQUEST_SENSOR_SIZE
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return;
  }

  IHalSensor* hal_sensor =
      hal_sensor_list->createSensor(LOG_TAG, req_in.sensor_id);
  if (hal_sensor == NULL) {
    MY_LOGE("hal_sensor == NULL!!!");
    return;
  }

  NSCam::SensorStaticInfo sensor_static_info;
  hal_sensor_list->searchSensors();
  hal_sensor_list->querySensorStaticInfo(
      hal_sensor_list->querySensorDevIdx(req_in.sensor_id),
      &sensor_static_info);
  hal_sensor->destroyInstance(LOG_TAG);

  MSize sensor_size;
  sensor_size.w = sensor_static_info
      .mode_stats[req_info_.at(req_in.sensor_id).sensor_mode]
      .cropInfo.w2_tg_size;
  sensor_size.h = sensor_static_info
      .mode_stats[req_info_.at(req_in.sensor_id).sensor_mode]
      .cropInfo.h2_tg_size;

  IMetadata::IEntry sensor_size_entry(MTK_HAL_REQUEST_SENSOR_SIZE);
  sensor_size_entry.push_back(sensor_size, Type2Type<MSize>());

  req_out->additional_hal_meta->update(
      sensor_size_entry.tag(), sensor_size_entry);

  if (req_info_.at(req_in.sensor_id).is_scenario_changed || debug_) {
    MY_LOGD("[%d] req_no:%d sensor_mode:%d "
        "set MTK_HAL_REQUEST_SENSOR_SIZE to (w, h) = (%d, %d)",
        req_in.sensor_id, req_in.req_no,
        req_info_.at(req_in.sensor_id).sensor_mode,
        sensor_size.w, sensor_size.h);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
updateSensorScenarioMetadata(
    ReqOut* req_out,
    const ReqIn& req_in) {
  // MTK_HALCORE_SENSOR_SCENARIO
  auto entry = req_in.app_control_meta->entryFor(MTK_HALCORE_SENSOR_SCENARIO);
  if (entry.isEmpty() || entry.count() % 2 != 0)
    return;

  int32_t old_scenario = -1;
  for (auto i = 0; i < entry.count(); i += 2) {
    if (entry.itemAt(i, NSCam::Type2Type<MINT32>()) == req_in.sensor_id) {
      old_scenario = entry.itemAt(i+1, NSCam::Type2Type<MINT32>());
    }
  }

  if (old_scenario == -1) {
    MY_LOGW("[%d] req_no:%d cannot get MTK_HALCORE_SENSOR_SCENARIO",
        req_in.sensor_id, req_in.req_no);
    return;
  }

  int32_t new_scenario = MTK_HALCORE_SENSOR_SCENARIO_UNDEFINED;
  auto const& req_scenario = req_info_.at(req_in.sensor_id).scenario;
  if ((req_scenario ^ (kBayerPattern|kStagger2DOL)) +
      (kBayerPattern|kStagger2DOL) == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_STAGGER_2EXP_BAYER;
  } else if ((req_scenario ^ (kBayerPattern|kDcgAp2EXP)) +
      (kBayerPattern|kDcgAp2EXP) == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_DCG_AP_MERGE_2EXP_BAYER;
  } else if ((req_scenario ^ (kBayerPattern|kDCG14bit)) +
      (kBayerPattern|kDCG14bit) == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_DCG_SENSOR_MERGE_14BIT_BAYER;
  } else if ((req_scenario ^ (kBayerPattern|kDCG12bit)) +
      (kBayerPattern|kDCG12bit) == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_DCG_SENSOR_MERGE_12BIT_BAYER;
  } else if ((req_scenario ^ (kCropMode|kLBMF2EXP)) +
      (kCropMode|kLBMF2EXP) == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_LBMF_2EXP_CROP_BAYER;
  } else if ((req_scenario ^ (kBayerPattern|kLBMF2EXP)) +
      (kBayerPattern|kLBMF2EXP) == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_LBMF_2EXP_BAYER;
  } else if ((req_scenario ^ (kCropMode|kBayerPattern)) +
      (kCropMode|kBayerPattern) == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_CROP_BAYER;
  } else if (((req_scenario ^ (kCropMode|k4CellPattern)) +
      (kCropMode|k4CellPattern) == req_scenario) ||
      ((req_scenario ^ (kCropMode|k9CellPattern)) +
      (kCropMode|k9CellPattern) == req_scenario) ||
      ((req_scenario ^ (kCropMode|k16CellPattern)) +
      (kCropMode|k16CellPattern) == req_scenario)) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_CROP_4CELL;
  } else if ((req_scenario ^ (kFullMode|kBayerPattern)) +
      (kFullMode|kBayerPattern) == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_FULL_BAYER;
  } else if (((req_scenario ^ (kFullMode|k4CellPattern)) +
      (kFullMode|k4CellPattern) == req_scenario) ||
      ((req_scenario ^ (kFullMode|k9CellPattern)) +
      (kFullMode|k4CellPattern) == req_scenario) ||
      ((req_scenario ^ (kFullMode|k16CellPattern)) +
      (kFullMode|k4CellPattern) == req_scenario)) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_FULL_4CELL;
  } else if ((req_scenario ^ (kBinMode)) + kBinMode == req_scenario) {
    new_scenario = MTK_HALCORE_SENSOR_SCENARIO_BIN;
  }

  IMetadata::IEntry new_entry(MTK_HALCORE_SENSOR_SCENARIO);
  new_entry.push_back(req_in.sensor_id, NSCam::Type2Type<MINT32>());
  new_entry.push_back(new_scenario, NSCam::Type2Type<MINT32>());
  req_out->additional_app_meta->update(new_entry.tag(), new_entry);

  if (req_info_.at(req_in.sensor_id).is_scenario_changed || debug_) {
    MY_LOGD("[%d] req_no:%d "
        "set MTK_HALCORE_SENSOR_SCENARIO (old->new) = (%d->%d)",
        req_in.sensor_id, req_in.req_no, old_scenario, new_scenario);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
SensorModeHelper::
isSeamlessSwitchEnable(
    const uint32_t& sensor_id,
    const uint32_t& cur_sensor_mode,
    const uint32_t& prev_sensor_mode) {
  if (!mode_2_ssgroup_map_.count(sensor_id))
    return false;

  auto const& mode_2_ssgroup = mode_2_ssgroup_map_.at(sensor_id);
  if (!mode_2_ssgroup.count(cur_sensor_mode))
    return false;

  auto const& ssgroup = mode_2_ssgroup.at(cur_sensor_mode);
  if (!ssgroup.count(prev_sensor_mode))
    return false;


  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
dumpConfiguration(const uint32_t& sensor_id) {
  if (!config_info_.count(sensor_id))
    return;

  // dump config_info_
  {
    auto const& config_info = config_info_.at(sensor_id);
    std::ostringstream oss;
    oss << "[" << sensor_id
        << "][config_info] scenario:"
        << NSCam::SMH::toString(static_cast<Scenario>(config_info.scenario))
        << " scenario_combination:"
        << NSCam::SMH::toString(
            static_cast<Scenario>(config_info.scenario_combination))
        << " sensor_mode:" << config_info.sensor_mode;
    MY_LOGD("%s", oss.str().c_str());
  }

  // dump mode_2_ssgroup_map_
  if (mode_2_ssgroup_map_.count(sensor_id)) {
    std::ostringstream oss;
    oss << "[" << sensor_id
        << "][mode_2_ssgroup] {sensor_mode<->ssgroup}:";
    auto const& mode_2_ssgroup = mode_2_ssgroup_map_.at(sensor_id);
    for (auto const& [sensor_mode, ss_group] : mode_2_ssgroup) {
      oss << '{' << sensor_mode << "<->";
      for (auto const& ss_mode : ss_group) {
        oss << ss_mode << '/';
      }
      oss << "} ";
    }
    MY_LOGD("%s", oss.str().c_str());
  }

  // dump scene_2_mode_map_
  if (scene_2_mode_map_.count(sensor_id)) {
    std::ostringstream oss;
    oss << "[" << sensor_id
        << "][scene_2_mode] {scenario=>sensor_mode}:";
    auto const& scene_2_mode = scene_2_mode_map_.at(sensor_id);
    for (auto const& [scenario, v_sensor_mode] : scene_2_mode) {
      oss << '{' << NSCam::SMH::toString(scenario) << "->";
      for (auto const& sensor_mode : v_sensor_mode) {
        oss << sensor_mode << '/';
      }
      oss << "} ";
    }
    MY_LOGD("%s", oss.str().c_str());
  }

  // dump scene_2_ops_map_
  if (scene_2_ops_map_.count(sensor_id)) {
    std::ostringstream oss;
    oss << "[" << sensor_id
        << "][scene_2_ops] {scenario=>ops_name}:";
    auto const& scene_2_ops = scene_2_ops_map_.at(sensor_id);
    for (auto const& [scenario, ops_tup] : scene_2_ops) {
      oss << '{' << NSCam::SMH::toString(scenario) << "->"
          << std::get<1>(ops_tup)
          << "} ";
    }
    MY_LOGD("%s", oss.str().c_str());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
inline void
SensorModeHelper::
dumpReqInfo(
    const uint32_t& sensor_id,
    const uint32_t& req_no,
    const ReqInfo& req_info,
    const char* user_str) {
  std::ostringstream oss;
  oss << "[" << sensor_id
      << "][" << user_str
      << "] req_no:" << req_no
      << " switch_code:"
      << toString(static_cast<SwitchCode>(req_info.switch_code))
      << " switch_policy:" << NSCam::SMH::toString(req_info.switch_policy)
      << " scenario:"
      << NSCam::SMH::toString(static_cast<Scenario>(req_info.scenario))
      << " sensor_mode:" << req_info.sensor_mode
      << " prolong_value:" << req_info.prolong_value
      << " is_scenario_changed:" << req_info.is_scenario_changed
      << " is_sensor_mode_changed:" << req_info.is_sensor_mode_changed;
  MY_LOGD("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
dumpDbgInfo(
    const ReqOut& req_out,
    const ReqIn& req_in,
    const ReqInfo& prev_req_info,
    const bool& is_try) {
  if (debug_ > 1)
    dumpConfiguration(req_in.sensor_id);

  if (is_try) {
    // dump req_in
    MY_LOGD("[%d][try]%s", req_in.sensor_id,
        NSCam::SMH::toString(req_in).c_str());

    // dump req_out
    MY_LOGD("[%d][try]%s", req_in.sensor_id,
        NSCam::SMH::toString(req_out, req_in.req_no).c_str());

    // dump prev_req_info
    dumpReqInfo(
        req_in.sensor_id, req_in.req_no, prev_req_info, "try][pre_req_info");
  } else {
    // dump req_in
    MY_LOGD("[%d]%s", req_in.sensor_id,
        NSCam::SMH::toString(req_in).c_str());

    // dump req_out
    MY_LOGD("[%d]%s", req_in.sensor_id,
        NSCam::SMH::toString(req_out, req_in.req_no).c_str());

    // dump prev_req_info
    dumpReqInfo(
        req_in.sensor_id, req_in.req_no, prev_req_info, "pre_req_info");

    // dump new_req_info
    dumpReqInfo(req_in.sensor_id, req_in.req_no,
        req_info_.at(req_in.sensor_id), "new_req_info");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
SensorModeHelper::
dumpFatal(
    const ReqIn& req_in,
    const ReqInfo* prev_req_info,
    const ReqInfo* new_req_info) {
  dumpConfiguration(req_in.sensor_id);

  // dump req_in
  MY_LOGD("[%d]%s", req_in.sensor_id,
      NSCam::SMH::toString(req_in).c_str());

  // dump prev_req_info
  if (prev_req_info) {
    dumpReqInfo(
        req_in.sensor_id, req_in.req_no, *prev_req_info, "pre_req_info");
  }

  // dump new_req_info
  if (new_req_info) {
    dumpReqInfo(
        req_in.sensor_id, req_in.req_no, *new_req_info, "new_req_info");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ISensorModeHelper>
ISensorModeHelper::
create() {
  return std::make_shared<SensorModeHelper>();
}

/******************************************************************************
 *
 ******************************************************************************/
std::map<Scenario, ISensorModeHelper_FeatureRegistry::ConfigFnType>
ISensorModeHelper_FeatureRegistry::kConfigMap = {};

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace SMH
};  // namespace NSCam
