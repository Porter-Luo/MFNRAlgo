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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoSettingProviderKernel/Parser"

#include <algorithm>
#include <string>
#include <unordered_map>
#include <vector>

#include "internal/kernel/stereo_setting_parser.h"

#include "mtkcam-interfaces/utils/json/MtkcamJSONConvertor.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#undef __func__
#define __func__ __FUNCTION__

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt "\n", __func__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s]" fmt "\n", __func__, ##arg)

StereoSettingParser::StereoSettingParser() {
  MY_LOGI("ctor, this:%p", this);
}

StereoSettingParser::~StereoSettingParser() {
  MY_LOGI("dtor, this:%p", this);
}

void StereoSettingParser::parseEnableRecord(const _JSON_TYPE& jsonObj,
                                            bool& enable) const {
  if (MtkcamJSONData::HasMember(jsonObj, CUSTOM_KEY_ENABLE_RECORD)) {
    enable = jsonObj[CUSTOM_KEY_ENABLE_RECORD].get<int>();
  }
}

void StereoSettingParser::parseCbBufList(const _JSON_TYPE& jsonObj,
                                         std::string& listStr) const {
  if (MtkcamJSONData::HasMember(jsonObj, CUSTOM_KEY_CALLBACK_BUFFER_LIST)) {
    const _JSON_TYPE& cbSetting = jsonObj[CUSTOM_KEY_CALLBACK_BUFFER_LIST];
    if (MtkcamJSONData::HasMember(cbSetting, CUSTOM_KEY_VALUE)) {
      listStr = cbSetting[CUSTOM_KEY_VALUE].get<std::string>();
    }
  }
}

void StereoSettingParser::parseDepthFormat(const _JSON_TYPE& jsonObj,
                                           NSCam::EImageFormat& format) const {
  if (MtkcamJSONData::HasMember(jsonObj, CUSTOM_KEY_DEPTHMAP_FORMAT)) {
    std::string str = jsonObj[CUSTOM_KEY_DEPTHMAP_FORMAT].get<std::string>();
    if (str == "Y16" || str == "y16") {
      format = NSCam::eImgFmt_Y16;
    }
  }
}

void StereoSettingParser::parseDepthDelay(const _JSON_TYPE& jsonObj,
                                          int32_t& delay) const {
  if (MtkcamJSONData::HasMember(jsonObj, CUSTOM_KEY_DEPTH_DELAY)) {
    delay = jsonObj[CUSTOM_KEY_DEPTH_DELAY].get<int>();
  }
}

void StereoSettingParser::parseDepthFreq(
    const _JSON_TYPE& jsonObj,
    std::unordered_map<int32_t, size_t>& freqMap) const {
  if (MtkcamJSONData::HasMember(jsonObj, CUSTOM_KEY_DEPTH_FREQ)) {
    const _JSON_TYPE& setting = jsonObj[CUSTOM_KEY_DEPTH_FREQ];
    if (setting.isObject()) {
      for (auto& s : setting) {
        std::string key = s.key();
        int freq = s.get<int>();
        if (freq > 0) {
          std::transform(key.begin(), key.end(), key.begin(), ::tolower);
          if (key.find("pre") == 0) {
            freqMap.emplace(eSTEREO_SCENARIO_PREVIEW, freq);
          } else if (key.find("rec") == 0 || key.find("vid") == 0) {
            freqMap.emplace(eSTEREO_SCENARIO_RECORD, freq);
          }
        }
      }
    } else {
      int freq = setting.get<int>();
      if (freq > 0) {
        freqMap.emplace(eSTEREO_SCENARIO_PREVIEW, freq);
        freqMap.emplace(eSTEREO_SCENARIO_RECORD, freq);
      }
    }
  }
}

void StereoSettingParser::parseDepthRefineLevel(
    const _JSON_TYPE& jsonObj,
    RefineLevelMap_T& levelMap) const {
  if (MtkcamJSONData::HasMember(jsonObj, CUSTOM_KEY_REFINE_LEVEL)) {
    auto checkLevel = [&](int level) -> ENUM_DEPTHMAP_REFINE_LEVEL {
      if (level < E_DEPTHMAP_REFINE_NONE || level >= E_DEPTHMAP_REFINE_MAX) {
        level = E_DEPTHMAP_REFINE_DEFAULT;
      }

      return static_cast<ENUM_DEPTHMAP_REFINE_LEVEL>(level);
    };

    const _JSON_TYPE& config = jsonObj[CUSTOM_KEY_REFINE_LEVEL];
    ENUM_DEPTHMAP_REFINE_LEVEL level = E_DEPTHMAP_REFINE_DEFAULT;
    if (!config.isObject()) {
      level = checkLevel(config.get<int>());
      levelMap.emplace(eSTEREO_SCENARIO_PREVIEW, level);
      levelMap.emplace(eSTEREO_SCENARIO_RECORD, level);
    } else {
      if (MtkcamJSONData::HasMember(config, "Preview")) {
        level = checkLevel(config["Preview"].get<int>());
        levelMap.emplace(eSTEREO_SCENARIO_PREVIEW, level);
      }

      if (MtkcamJSONData::HasMember(config, "Record")) {
        level = checkLevel(config["Record"].get<int>());
        levelMap.emplace(eSTEREO_SCENARIO_RECORD, level);
      }
    }
  }
}

void StereoSettingParser::parseSensorNameAndIndex(
    const _JSON_TYPE& settingJson,
    std::string& name, int32_t& index) const {
  std::string tmp = settingJson[CUSTOM_KEY_NAME].get<std::string>();
  int customizeId = __validateSensorName(tmp);
  name = tmp;
  // check if duplicated sensors are found
  //  e.g., IMX766_MIPI_RAW:1 IMX766_MIPI_RAW:2
  if (customizeId >= 0) {
    index = customizeId;
  }
}

void StereoSettingParser::parseSensorScenarioZsd(
    const _JSON_TYPE& settingJson,
    SensorScenarioMap_T& scenarioMap) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_SENSOR_SCENARIO_ZSD)) {
    int feature;
    const _JSON_TYPE& config = settingJson[CUSTOM_KEY_SENSOR_SCENARIO_ZSD];
    for (auto it = config.begin(); it != config.end(); ++it) {
      feature = StereoHAL::stringToFeatureMode(it->key());
      if (it->isString()) {
        auto scenario = stringToSensorScenario(it->get<std::string>());
        if (scenario >= 0) {
          scenarioMap[feature] = scenario;
        }
      } else {
        scenarioMap[feature] = it->get<int>();
      }
    }
  }
}

void StereoSettingParser::parseSensorScenarioRecord(
    const _JSON_TYPE& settingJson,
    SensorScenarioMap_T& scenarioMap) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_SENSOR_SCENARIO_REC)) {
    int feature;
    const _JSON_TYPE& config = settingJson[CUSTOM_KEY_SENSOR_SCENARIO_REC];
    for (auto it = config.begin(); it != config.end(); ++it) {
      feature = StereoHAL::stringToFeatureMode(it->key());
      if (it->isString()) {
        auto scenario = stringToSensorScenario(it->get<std::string>());
        if (scenario >= 0) {
          scenarioMap[feature] = scenario;
        }
      } else {
        scenarioMap[feature] = it->get<int>();
      }
    }
  }
}

void StereoSettingParser::parseSensorScenarioRecordHs(
    const _JSON_TYPE& settingJson,
    SensorScenarioMap_T& scenarioMap) const {
  if (MtkcamJSONData::HasMember(settingJson,
                                CUSTOM_KEY_SENSOR_SCENARIO_REC_HS)) {
    int feature;
    const _JSON_TYPE& config = settingJson[CUSTOM_KEY_SENSOR_SCENARIO_REC_HS];
    for (auto it = config.begin(); it != config.end(); ++it) {
      feature = StereoHAL::stringToFeatureMode(it->key());
      if (it->isString()) {
        auto scenario = stringToSensorScenario(it->get<std::string>());
        if (scenario >= 0) {
          scenarioMap[feature] = scenario;
        }
      } else {
        scenarioMap[feature] = it->get<int>();
      }
    }
  }
}

void StereoSettingParser::parseSensorFovs(
    const _JSON_TYPE& settingJson,
    float& horizontal, float& vertical, float& diagonal) const {
  using StereoHAL::degreeToRadians;
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_FOV)) {
    const _JSON_TYPE& fovValue = settingJson[CUSTOM_KEY_FOV];
    if (MtkcamJSONData::HasMember(fovValue, CUSTOM_KEY_FOV_D)) {
      diagonal = degreeToRadians(fovValue[CUSTOM_KEY_FOV_D].get<float>());
    } else {
      horizontal = degreeToRadians(fovValue[CUSTOM_KEY_FOV_H].get<float>());
      vertical = degreeToRadians(fovValue[CUSTOM_KEY_FOV_V].get<float>());
    }
  }
}

void StereoSettingParser::parseSensorSet(
    const _JSON_TYPE& settingJson,
    std::vector<std::string>& sensorNameList) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_SENSORS)) {
    const _JSON_TYPE& sensors = settingJson[CUSTOM_KEY_SENSORS];
    for (auto& sensor : sensors) {
      std::string sensorName = sensor.get<std::string>();
      __validateSensorName(sensorName);
      sensorNameList.push_back(sensorName);
    }
  }
}

void StereoSettingParser::parseLogicalDeviceName(
    const _JSON_TYPE& settingJson,
    std::string& name) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_LOGICAL_DEVICE)) {
    const _JSON_TYPE& deviceJson = settingJson[CUSTOM_KEY_LOGICAL_DEVICE];
    if (MtkcamJSONData::HasMember(deviceJson, CUSTOM_KEY_NAME)) {
      name = deviceJson[CUSTOM_KEY_NAME].get<std::string>();
    } else {
      MY_LOGE("Name is undefined for logical device");
      return;
    }
  }
}

void StereoSettingParser::parseLogicalDeviceFeatures(
    const _JSON_TYPE& settingJson,
    uint32_t& features) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_LOGICAL_DEVICE)) {
    const _JSON_TYPE& deviceJson = settingJson[CUSTOM_KEY_LOGICAL_DEVICE];
    if (MtkcamJSONData::HasMember(deviceJson, CUSTOM_KEY_FEATURES)) {
      for (auto& feature : deviceJson[CUSTOM_KEY_FEATURES]) {
        features |= StereoHAL::stringToFeatureMode(feature.get<std::string>());
      }
    } else {
      MY_LOGE("Features is undefined for logical device");
      return;
    }
  }
}

void StereoSettingParser::parseMulticamZoomRange(
    const _JSON_TYPE& settingJson,
    std::vector<float>& rangeList) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_MULTICAM_ZOOM_RANGE)) {
    const _JSON_TYPE& targetJson = settingJson[CUSTOM_KEY_MULTICAM_ZOOM_RANGE];
    rangeList = targetJson.get<std::vector<float>>();
    if (rangeList.size() == 0) {
      rangeList.push_back(1.0f);
    } else {
      std::sort(rangeList.begin(), rangeList.end());
    }
  }
}

void StereoSettingParser::parseMulticamZoomStep(
    const _JSON_TYPE& settingJson,
    std::vector<float>& stepList) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_MULTICAM_ZOOM_STEPS)) {
    const _JSON_TYPE& targetJson = settingJson[CUSTOM_KEY_MULTICAM_ZOOM_STEPS];
    stepList = targetJson.get<std::vector<float>>();
    if (stepList.size() == 0) {
      stepList.push_back(1.0f);
    } else {
      std::sort(stepList.begin(), stepList.end());
    }
  }
}

void StereoSettingParser::parseMulticamHiddenSensor(
    const _JSON_TYPE& settingJson,
    std::vector<int32_t>& hiddenList) const {
  if (settingJson.hasMember(CUSTOM_KEY_MULTICAM_HIDDEN_SENSORS)) {
    const _JSON_TYPE& config = settingJson[CUSTOM_KEY_MULTICAM_HIDDEN_SENSORS];
    hiddenList = config.get<std::vector<int>>();
  }
}

void StereoSettingParser::parse3ASyncMode(
    const _JSON_TYPE& settingJson,
    AAASyncModeMap_T& syncMap) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_3A_SYNC_MODE)) {
    const _JSON_TYPE& sync3ASetting = settingJson[CUSTOM_KEY_3A_SYNC_MODE];
    if (sync3ASetting.isObject()) {
      for (auto& s : sync3ASetting) {
        int feature = StereoHAL::stringToFeatureMode(s.key());
        if (s.isString()) {
          auto val = s.get<std::string>();
          std::transform(val.begin(), val.end(), val.begin(), ::tolower);
          if (val.find("sync") == 0) {
            syncMap.emplace(feature, E_3A_SYNC_MODE_SYNC);
          } else if (val.find("align") == 0) {
            syncMap.emplace(feature, E_3A_SYNC_MODE_ALIGNMENT);
          }
        } else {
          int n = s.get<int>();
          if (n >= 0 && n < E_3A_SYNC_MODE_MAX) {
            syncMap.emplace(feature, static_cast<ENUM_3A_SYNC_MODE>(n));
          } else {
            syncMap.emplace(feature, E_3A_SYNC_MODE_DEFAULT);
          }
        }
      }
    }
  }
}

void StereoSettingParser::parseVideoFps(
    const _JSON_TYPE& settingJson,
    std::unordered_map<int32_t, std::vector<int32_t>>& fpsMap) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_VIDEO_FPS)) {
    const _JSON_TYPE& videoFPSSetting = settingJson[CUSTOM_KEY_VIDEO_FPS];
    if (videoFPSSetting.isInteger()) {
      std::vector<int> fps;
      fps.push_back(videoFPSSetting.get<int>());
      fpsMap.emplace(NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF, fps);
    } else if (videoFPSSetting.isArray()) {
      fpsMap.emplace(NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF,
                     videoFPSSetting.get<std::vector<int>>());
    } else if (videoFPSSetting.isObject()) {
      for (auto& s : videoFPSSetting) {
        int feature = StereoHAL::stringToFeatureMode(s.key());
        std::vector<int> fps;
        if (s.isInteger()) {
          fps.push_back(s.get<int>());
        } else if (s.isArray()) {
          fps = s.get<std::vector<int>>();
        }

        fpsMap.emplace(feature, fps);
      }
    }
  }
}

void StereoSettingParser::parseDepthFlow(const _JSON_TYPE& settingJson,
                                         DepthFlowMap_T& flowMap) const {
  //  If Depth Flow is set, consider two cases, e.g.,
  //    Case 1: "Depth Flow": "vsdof"
  //    Case 2: "Depth Flow": {
  //              "Preview": "3rdparty",
  //              "Record": "VSDoF" }
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_DEPTH_FLOW)) {
    flowMap.emplace(eSTEREO_SCENARIO_PREVIEW, -1);
    flowMap.emplace(eSTEREO_SCENARIO_RECORD, -1);

    auto toFeatureModeLambda = [&](const std::string s, int& value) {
      value = StereoHAL::stringToDepthFlow(s);
    };

    const _JSON_TYPE& config = settingJson[CUSTOM_KEY_DEPTH_FLOW];

    int flowValue = -1;
    // Parse Case 1
    if (!config.isObject()) {
      if (config.isUnsignedInteger()) {
        flowValue = config.get<int>();
      } else if (config.isString()) {
        toFeatureModeLambda(config.get<std::string>(), flowValue);
      }
      flowMap[eSTEREO_SCENARIO_PREVIEW] = flowValue;
      flowMap[eSTEREO_SCENARIO_RECORD] = flowValue;
    // Parse Case 2
    } else {
      // preview
      flowValue = -1;
      if (MtkcamJSONData::HasMember(config, "Preview")) {
        if (config["Preview"].isUnsignedInteger()) {
          flowValue = config["Preview"].get<int>();
        } else if (config["Preview"].isString()) {
          toFeatureModeLambda(config["Preview"].get<std::string>(), flowValue);
        }
        flowMap[eSTEREO_SCENARIO_PREVIEW] = flowValue;
      }
      // record
      flowValue = -1;
      if (MtkcamJSONData::HasMember(config, "Record")) {
        if (config["Record"].isUnsignedInteger()) {
          flowValue = config["Record"].get<int>();
        } else if (config["Record"].isString()) {
          toFeatureModeLambda(config["Record"].get<std::string>(), flowValue);
        }
        flowMap[eSTEREO_SCENARIO_RECORD] = flowValue;
      }
    }
  }
}

void StereoSettingParser::parseModuleInfo(const _JSON_TYPE& settingJson,
                                          SENSOR_OFFSET_T& sensorOffset,
                                          uint32_t& moduleType,
                                          float& baseline,
                                          int32_t& moduleRotation) const {
  // Get sensor offset
  // If this setting has been set,
  // we'll ignore module type, baseline, module degree setting
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_SENSOR_OFFSET)) {
    //=========================== UT CASES ===========================
    //     Offset        Module Type  Beseline  Module Rotation
    //  1. [0, 2]             4           2             0
    //  2. [2, 2]             4         2.828          45
    //  3. [1.732, 1]         4           2            60
    //  4. [2, 0]             3           2            90
    //  5. [1.732, -1]        2           2           300 (-60)
    //  6. [2, -2]            2         2.828         315 (-45)
    //  7. [0, -2]            2           2             0
    //  8. [-2, -2]           2         2.828          45
    //  9. [-1.732, -1]       2           2            60
    // 10. [-2, 0]            1           2            90
    // 11. [-1.732, 1]        4           2           300 (-60)
    // 12. [-2, 2]            4         2.828         315 (-45)
    //================================================================
    const _JSON_TYPE& offsetConfig = settingJson[CUSTOM_KEY_SENSOR_OFFSET];
    float x;
    float y;
    for (const auto& offset : offsetConfig) {
      if (!offset.isArray()) {
        auto coord = offsetConfig.get<std::vector<float>>();
        x = coord[0];
        y = coord[1];
        if (x != 0 || y != 0) {
          sensorOffset.push_back({x, y});
        }
        break;
      } else {
        auto coord = offset.get<std::vector<float>>();
        x = coord[0];
        y = coord[1];
        if (x != 0 || y != 0) {
          sensorOffset.push_back({x, y});
        }
      }
    }

    if (sensorOffset.size() > 1) {
      x = sensorOffset[1].first;
      y = sensorOffset[1].second;

      baseline = std::sqrt(x * x + y * y);

      if (y == 0) {
        moduleType = (x > 0) ? 3 : 1;
        // We'll decide moduleRotation later for front camera
      } else {
        moduleType = (y > 0) ? 4 : 2;
        if (x == 0) {
          moduleRotation = 0;
        } else {
          moduleRotation =
              static_cast<int>(std::round(StereoHAL::radiansToDegree(
                  std::fabs(std::atan(static_cast<float>(x) / y)))));
          if ((y < 0 && x > 0) || (x < 0 && y > 0)) {
            moduleRotation = 360 - moduleRotation;
          }
        }
      }
    }
  } else {
    if (!MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_BASELINE)) {
      MY_LOGI("Please assign sensor offset or baseline");
      return;
    }
    baseline = settingJson[CUSTOM_KEY_BASELINE].get<float>();

    if (!MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_MODULE_TYPE)) {
      MY_LOGI("Please assign sensor offset or module type");
      return;
    }
    moduleType = settingJson[CUSTOM_KEY_MODULE_TYPE].get<int>();

    if (!MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_MODULE_DEGREE)) {
      MY_LOGI("Please assign sensor offset or module degree");
      return;
    }
    moduleRotation = settingJson[CUSTOM_KEY_MODULE_DEGREE].get<float>();
  }
}

void StereoSettingParser::parseModuleVariation(const _JSON_TYPE& settingJson,
                                               float& moduleVariation) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_MODULE_VARIATION)) {
    moduleVariation = settingJson[CUSTOM_KEY_MODULE_VARIATION].get<float>();
    if (moduleVariation < 0.0f) {
      moduleVariation = 0.0f;
    } else {
      moduleVariation = StereoHAL::degreeToRadians(moduleVariation);
    }
  }
}

void StereoSettingParser::parseWorkingRange(const _JSON_TYPE& settingJson,
                                            float& workingRange) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_WORKING_RANGE)) {
    workingRange = settingJson[CUSTOM_KEY_WORKING_RANGE].get<float>();
    if (workingRange <= 0) {
      workingRange = DEFAULT_WORKING_RANGE;
    }
  }
}

void StereoSettingParser::parseFovCropSetting(const _JSON_TYPE& settingJson,
                                              bool& disableCrop) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_FOV_CROP)) {
    const _JSON_TYPE& fovCropValue = settingJson[CUSTOM_KEY_FOV_CROP];
    if (MtkcamJSONData::HasMember(fovCropValue, CUSTOM_KEY_DISABLE_CROP)) {
      disableCrop = !!(fovCropValue[CUSTOM_KEY_DISABLE_CROP].get<int>());
    }
  }
}

void StereoSettingParser::parseBaseSizeConfig(const _JSON_TYPE& settingJson,
                                              BaseSizeMap_T& sizeMap,
                                              bool& hasSizeConfig) const {
  if (MtkcamJSONData::HasMember(settingJson, CUSTOM_KEY_SIZE_CONFIG)) {
    const _JSON_TYPE& sizeValues = settingJson[CUSTOM_KEY_SIZE_CONFIG];

    int m, n;
    STEREO_IMAGE_RATIO_T ratio;

    StereoArea area;
    NSCam::MSize contentSize;

    for (auto& sizeValue : sizeValues) {
      ratio = STEREO_IMAGE_RATIO_T(sizeValue.key());
      area.padding = sizeValue[CUSTOM_KEY_PADDING].get<NSCam::MSize>();
      area.startPt.x = area.padding.w / 2;
      area.startPt.y = area.padding.h / 2;
      contentSize = sizeValue[CUSTOM_KEY_CONTENT_SIZE].get<NSCam::MSize>();
      if (0 != contentSize.w % 16) {
        NSCam::MSize newSize = contentSize;
        // Width must be 16-align
        StereoHAL::applyNAlign(16, newSize.w);

        ratio.MToN(m, n);

        // Height must be even
        StereoHAL::applyNAlign(2, newSize.h);

        MY_LOGI("Content width must be 16-aligned, adjust size for 16:9 "
                "from %dx%d to %dx%d",
                contentSize.w, contentSize.h, newSize.w, newSize.h);
        contentSize = newSize;
      }

      area.size = contentSize + area.padding;
      sizeMap[ratio] = area;
      hasSizeConfig = true;
    }
  }
}

void StereoSettingParser::parseSensorScenarios(
    const _JSON_TYPE& settingValue,
    const size_t SENSORS_SIZE,
    std::vector<int>& zsdList,
    std::vector<int>& recordList,
    std::vector<int>& recordHsList) const {
  if (MtkcamJSONData::HasMember(settingValue, CUSTOM_KEY_SENSOR_SCENARIO_ZSD)) {
    const _JSON_TYPE& config = settingValue[CUSTOM_KEY_SENSOR_SCENARIO_ZSD];
    if (config.size() == SENSORS_SIZE) {
      for (auto it = config.begin(); it != config.end(); ++it) {
        if (it->isString()) {
          auto scenario = stringToSensorScenario(it->get<std::string>());
          if (scenario >= 0) {
            zsdList.push_back(scenario);
          } else {
            zsdList.clear();
            break;
          }
        } else {
          zsdList.push_back(it->get<int>());
        }
      }
    } else {
      MY_LOGE("ZSD sensor scenario size(%zu) != sensor size(%zu)",
              config.size(), SENSORS_SIZE);
      return;
    }
  }

  if (MtkcamJSONData::HasMember(settingValue, CUSTOM_KEY_SENSOR_SCENARIO_REC)) {
    const _JSON_TYPE& config = settingValue[CUSTOM_KEY_SENSOR_SCENARIO_REC];
    if (config.size() == SENSORS_SIZE) {
      for (auto it = config.begin(); it != config.end(); ++it) {
        if (it->isString()) {
          auto scenario = stringToSensorScenario(it->get<std::string>());
          if (scenario >= 0) {
            recordList.push_back(scenario);
          } else {
            recordList.clear();
            break;
          }
        } else {
          recordList.push_back(it->get<int>());
        }
      }
    } else {
      MY_LOGE("Record sensor scenario size(%zu) != sensor size(%zu)",
              config.size(), SENSORS_SIZE);
      return;
    }
  }

  if (MtkcamJSONData::HasMember(settingValue,
                                CUSTOM_KEY_SENSOR_SCENARIO_REC_HS)) {
    const _JSON_TYPE& config = settingValue[CUSTOM_KEY_SENSOR_SCENARIO_REC_HS];
    if (config.size() == SENSORS_SIZE) {
      for (auto it = config.begin(); it != config.end(); ++it) {
        if (it->isString()) {
          auto scenario = stringToSensorScenario(it->get<std::string>());
          if (scenario >= 0) {
            recordHsList.push_back(scenario);
          } else {
            recordHsList.clear();
            break;
          }
        } else {
          recordHsList.push_back(it->get<int>());
        }
      }
    } else {
      MY_LOGE("HS Record sensor scenario size(%zu) != sensor size(%zu)",
              config.size(), SENSORS_SIZE);
      return;
    }
  }
}

void StereoSettingParser::parseSensorOrder(const _JSON_TYPE& settingValue,
                                           std::vector<int32_t>& order) const {
  if (settingValue.hasMember(CUSTOM_KEY_SENSORS_ORDER)) {
    const _JSON_TYPE& config = settingValue[CUSTOM_KEY_SENSORS_ORDER];
    order = config.get<std::vector<int>>();
    if (order.size() != 2) {
      MY_LOGE("\"%s\" must be an array of 2 elements",
              CUSTOM_KEY_SENSORS_ORDER);
    }
  }
}

void StereoSettingParser::parseZoomRatio(const _JSON_TYPE& settingValue,
                                         float& pvCropRatio) const {
  if (settingValue.hasMember(CUSTOM_KEY_ZOOM_RATIO)) {
    pvCropRatio = 1.0f / settingValue[CUSTOM_KEY_ZOOM_RATIO].get<float>();
  }
}

void StereoSettingParser::parseBaseZoomRatio(const _JSON_TYPE& settingValue,
                                             float& baseCropRatio) const {
  if (settingValue.hasMember(CUSTOM_KEY_BASE_RATIO)) {
    baseCropRatio = 1.0f / settingValue[CUSTOM_KEY_BASE_RATIO].get<float>();
  }
}

void StereoSettingParser::parseEnableN3D(const _JSON_TYPE& settingValue,
                                         bool& enable) const {
  if (settingValue.hasMember(CUSTOM_KEY_ENABLE_N3D)) {
    enable = settingValue[CUSTOM_KEY_ENABLE_N3D].get<int>();
  } else {
    enable = true;
  }
}

int32_t StereoSettingParser::__validateSensorName(std::string& name) const {
  // Remove prefix
  std::transform(name.begin(), name.end(), name.begin(), ::toupper);
  size_t prefixPos = name.find(SENSOR_DRVNAME_PREFIX);
  if (prefixPos != std::string::npos) {
    name.erase(prefixPos, SENSOR_DRVNAME_PREFIX.length());
  }

  // Handle specified sensor ID
  size_t deliPos = name.find(DELIMITER);
  int customizeId = -1;
  if (deliPos != std::string::npos) {
    auto idString = name.substr(deliPos + DELIMITER.length());
    customizeId = std::stoi(idString);
    name = name.substr(0, deliPos);
  }

  return customizeId;
}
