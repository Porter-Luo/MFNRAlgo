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

/**
 * @file SensorModeHelper.h
 * @brief Manage sensor-mode-related events,
 *        such as the decision of sensor modes,
 *        and the methods of switching sensor modes.
 */

#ifndef FEATURE_COMMON_SENSORMODEHELPER_INCLUDE_SENSORMODEHELPER_H_
#define FEATURE_COMMON_SENSORMODEHELPER_INCLUDE_SENSORMODEHELPER_H_

// Standard C header file
#include <map>
#include <unordered_map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

// mtkcam global header file
#include "mtkcam-interfaces/custom/feature/sensormodehelper/ISensorModeHelper_Custom.h"
#include "mtkcam-interfaces/feature/sensormodehelper/ISensorModeHelper.h"
#include "mtkcam-interfaces/feature/sensormodehelper/ISensorModeHelper_Feature.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"

namespace NSCam {
namespace SMH {
class SensorModeHelper
    : public ISensorModeHelper,
      public ISensorModeHelper_FeatureRegistry {
 public:
  SensorModeHelper();

  /**
   * Implementation of ISensorModeHelper
   */
 public:
  using ConfigOut = ISensorModeHelper::ConfigOut;
  using ConfigIn = ISensorModeHelper::ConfigIn;
  virtual bool evaluateConfiguration(
      ConfigOut* config_out,
      const ConfigIn& config_in);

  using ReqOut = ISensorModeHelper::ReqOut;
  using ReqIn = ISensorModeHelper::ReqIn;
  virtual bool evaluateRequest(
      ReqOut* req_out,
      const ReqIn& req_in);

  virtual bool tryEvaluateRequest(
      ReqOut* req_out,
      const ReqIn& req_in);

  virtual uint32_t getScenario(
      const uint32_t& sensor_id) const;

  virtual uint32_t queryAllPossibleScenario(
      const uint32_t& sensor_id) const;

  virtual std::set<uint32_t> getSensorMode(
      const uint32_t& sensor_id,
      const uint32_t& scenario) const;

  virtual std::vector<std::map<uint32_t, uint32_t>>
  queryAllSensorModeScenarioInGroup(const uint32_t &sensor_id) const;

  virtual void setHwSetting(
      const uint32_t& sensor_id,
      const std::map<uint32_t, HwSetting>& hw_setting);

  virtual void setHwSetting(
      const uint32_t& sensor_id,
      const uint32_t& sensor_mode,
      const HwSetting& hw_setting);

  /**
   * Implementation of ISensorModeHelper_FeatureRegistry
   */
 public:
  using ScenarioInfo = ISensorModeHelper_FeatureRegistry::ScenarioInfo;
  virtual bool addScenario(
      const ScenarioInfo& scenario_info);

 private:
  enum SwitchCode : uint8_t {
    kNoNeed = 1UL << 0,
    kOK = 1UL << 1,
    kProlongNotReady = 1UL << 2,
    kZSLNotReady = 1UL << 3,
  };

  static inline std::string toString(
      const SwitchCode& switch_code) {
    std::ostringstream oss;
    uint8_t tmp = static_cast<uint8_t>(switch_code);

    uint8_t cnt = 0;
    while (tmp) {
      if (tmp ^ ((tmp >> 1) << 1)) {
        auto code = 1 << cnt;
        switch (code) {
          case SwitchCode::kNoNeed:
            oss << "kNoNeed|";
            break;
          case SwitchCode::kOK:
            oss << "kOK|";
            break;
          case SwitchCode::kProlongNotReady:
            oss << "kProlongNotReady|";
            break;
          case SwitchCode::kZSLNotReady:
            oss << "kZSLNotReady|";
            break;
          default:
            break;
        }
      }

      tmp >>= 1;
      ++cnt;
    }

    return oss.str();
  }

  struct ConfigInfo {
    uint32_t scenario;
    uint32_t scenario_combination;
    uint32_t sensor_mode;

    ConfigInfo()
      : scenario(Scenario::kNoN)
      , scenario_combination(Scenario::kNoN)
      , sensor_mode(UINT32_MAX){}
  };

  struct ReqInfo {
    uint8_t switch_code;
    SwitchPolicy switch_policy;
    uint32_t scenario;
    uint32_t sensor_mode;
    int32_t prolong_value;
    bool is_scenario_changed;
    bool is_sensor_mode_changed;
    ReqInfo()
      : switch_code(SwitchCode::kNoNeed)
      , switch_policy(SwitchPolicy::kSeamlessSwitch)
      , scenario(Scenario::kNoN)
      , sensor_mode(UINT32_MAX)
      , prolong_value(0)
      , is_scenario_changed(false)
      , is_sensor_mode_changed(false) {}
  };

 private:
  uint32_t refineScenario(
      const uint32_t& src_scene);

  void addDefaultScenario(
      const uint32_t& sensor_id);

  bool isBasicSensorMode(
      const uint32_t& sensor_id,
      const uint32_t& sensor_mode);

  bool checkConfigSensorMode(
      const ConfigIn& config_in);

  SwitchCode inferSwitchCode(
      const ReqIn& req_in,
      const ReqInfo& prev_req_info,
      const uint32_t& refined_scenario);

  bool inferSensorMode(
      ReqOut* req_out,
      const ReqIn& req_in,
      const ReqInfo& prev_req_info,
      const uint32_t& refined_scenario);

  SwitchPolicy inferSwitchPolicy(
      ReqOut* req_out,
      const ReqIn& req_in,
      const ReqInfo& prev_req_info);

  bool doReqOps(
      ReqOut* req_out,
      const ReqIn& req_in);

  void updateSensorModeMetadata(
      ReqOut* req_out,
      const ReqIn& req_in);

  void updateProlongMetadata(
      ReqOut* req_out,
      const ReqIn& req_in,
      const ReqInfo& prev_req_info);

  void updateSensorSizeMetadata(
      ReqOut* req_out,
      const ReqIn& req_in);

  void updateSensorScenarioMetadata(
      ReqOut* req_out,
      const ReqIn& req_in);

  bool isSeamlessSwitchEnable(
      const uint32_t& sensor_id,
      const uint32_t& cur_sensor_mode,
      const uint32_t& prev_sensor_mode);

  void dumpConfiguration(
      const uint32_t& sensor_id);

  void dumpReqInfo(
      const uint32_t& sensor_id,
      const uint32_t& req_no,
      const ReqInfo& req_info,
      const char* user_str = "");

  void dumpDbgInfo(
      const ReqOut& req_out,
      const ReqIn& req_in,
      const ReqInfo& prev_req_info,
      const bool& is_try = false);

  void dumpFatal(
      const ReqIn& req_in,
      const ReqInfo* prev_req_info = nullptr,
      const ReqInfo* new_req_info = nullptr);

 private:
  int32_t debug_;
  int32_t force_switch_policy_;

  using Scene2ModeMapType = std::map<Scenario, std::set<uint32_t>>;
  SensorMap<Scene2ModeMapType> scene_2_mode_map_;

  using ReqFnType = ISensorModeHelper_FeatureRegistry::ReqFnType;
  using Scene2OpsMapType =
      std::map<Scenario, std::tuple<ReqFnType, std::string>>;
  SensorMap<Scene2OpsMapType> scene_2_ops_map_;

  using Mode2SSGroupType = std::map<uint32_t, std::set<uint32_t>>;
  SensorMap<Mode2SSGroupType> mode_2_ssgroup_map_;

  using Mode2HwSetting = std::unordered_map<int32_t, HwSetting>;
  SensorMap<Mode2HwSetting> mode_2_hw_setting_;

  // TODO(MTK): refine this, tmp data for configuration
  SensorMap<std::set<uint32_t>> bin_mode_list_;
  SensorMap<std::set<uint32_t>> non_bin_mode_list_;
  SensorMap<std::set<uint32_t>> bayer_mode_list_;
  SensorMap<std::set<uint32_t>> non_bayer_mode_list_;
  SensorMap<std::set<uint32_t>> feature_mode_list_;
  SensorMap<std::set<uint32_t>> non_feature_mode_list_;

  SensorMap<ConfigInfo> config_info_;
  SensorMap<ReqInfo> req_info_;
};
};  // namespace SMH
};  // namespace NSCam

#endif  // FEATURE_COMMON_SENSORMODEHELPER_INCLUDE_SENSORMODEHELPER_H_
