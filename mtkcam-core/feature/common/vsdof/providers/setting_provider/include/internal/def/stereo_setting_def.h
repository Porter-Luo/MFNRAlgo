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
#ifndef FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_DEF_STEREO_SETTING_DEF_H_
#define FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_DEF_STEREO_SETTING_DEF_H_

#include <camera_custom_stereo.h>
#include <GenSize.h>

#include <algorithm>
#include <sstream>  // For ostringstream
#include <string>
#include <unordered_map>
#include <utility>  // for std::pair
#include <vector>   // for std::vector

#include "mtkcam-interfaces/feature/stereo/hal/FastLogger.h"
#include "mtkcam-interfaces/feature/stereo/hal/StereoArea.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_keys.h"

// StereoAFStaticInfo
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"

using StereoHAL::STEREO_IMAGE_RATIO_T;
using StereoHAL::StereoArea;
using StereoHAL::ENUM_STEREO_SCENARIO;
using StereoHAL::eSTEREO_SCENARIO_PREVIEW;
using StereoHAL::eSTEREO_SCENARIO_RECORD;

inline bool IS_TK_VSDOF_MODE(const int mode) {
  return ((mode & NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF) ||
          (mode & NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP));
}

inline bool IS_STEREO_MODE(const int mode) {
  return (IS_TK_VSDOF_MODE(mode) ||
          (mode & NSCam::v1::Stereo::E_STEREO_FEATURE_MULTI_CAM) ||
          (mode & NSCam::v1::Stereo::E_STEREO_FEATURE_THIRD_PARTY));
}

inline bool IS_ZOOM_MODE(const int mode) {
  return (mode & NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM);
}

typedef std::unordered_map<int, int> SensorScenarioMap_T;

const std::unordered_map<int, const char*> SENSOR_SCENARIO_TO_STRING_MAP = {
    {SENSOR_SCENARIO_ID_NORMAL_PREVIEW, "SENSOR_SCENARIO_ID_NORMAL_PREVIEW"},
    {SENSOR_SCENARIO_ID_NORMAL_CAPTURE, "SENSOR_SCENARIO_ID_NORMAL_CAPTURE"},
    {SENSOR_SCENARIO_ID_NORMAL_VIDEO, "SENSOR_SCENARIO_ID_NORMAL_VIDEO"},
    {SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO, "SENSOR_SCENARIO_ID_HIGH_SPEED_VIDEO"},
    {SENSOR_SCENARIO_ID_SLIM_VIDEO, "SENSOR_SCENARIO_ID_SLIM_VIDEO"},
    {SENSOR_SCENARIO_ID_CUSTOM1, "SENSOR_SCENARIO_ID_CUSTOM1"},
    {SENSOR_SCENARIO_ID_CUSTOM2, "SENSOR_SCENARIO_ID_CUSTOM2"},
    {SENSOR_SCENARIO_ID_CUSTOM3, "SENSOR_SCENARIO_ID_CUSTOM3"},
    {SENSOR_SCENARIO_ID_CUSTOM4, "SENSOR_SCENARIO_ID_CUSTOM4"},
    {SENSOR_SCENARIO_ID_CUSTOM5, "SENSOR_SCENARIO_ID_CUSTOM5"},
    {SENSOR_SCENARIO_ID_CUSTOM6, "SENSOR_SCENARIO_ID_CUSTOM6"},
    {SENSOR_SCENARIO_ID_CUSTOM7, "SENSOR_SCENARIO_ID_CUSTOM7"},
    {SENSOR_SCENARIO_ID_CUSTOM8, "SENSOR_SCENARIO_ID_CUSTOM8"},
    {SENSOR_SCENARIO_ID_CUSTOM9, "SENSOR_SCENARIO_ID_CUSTOM9"},
    {SENSOR_SCENARIO_ID_CUSTOM10, "SENSOR_SCENARIO_ID_CUSTOM10"},
    {SENSOR_SCENARIO_ID_CUSTOM11, "SENSOR_SCENARIO_ID_CUSTOM11"},
    {SENSOR_SCENARIO_ID_CUSTOM12, "SENSOR_SCENARIO_ID_CUSTOM12"},
    {SENSOR_SCENARIO_ID_CUSTOM13, "SENSOR_SCENARIO_ID_CUSTOM13"},
    {SENSOR_SCENARIO_ID_CUSTOM14, "SENSOR_SCENARIO_ID_CUSTOM14"},
    {SENSOR_SCENARIO_ID_CUSTOM15, "SENSOR_SCENARIO_ID_CUSTOM15"},
    {SENSOR_SCENARIO_ID_CUSTOM16, "SENSOR_SCENARIO_ID_CUSTOM16"},
    {SENSOR_SCENARIO_ID_CUSTOM17, "SENSOR_SCENARIO_ID_CUSTOM17"},
    {SENSOR_SCENARIO_ID_CUSTOM18, "SENSOR_SCENARIO_ID_CUSTOM18"},
    {SENSOR_SCENARIO_ID_CUSTOM19, "SENSOR_SCENARIO_ID_CUSTOM19"},
    {SENSOR_SCENARIO_ID_CUSTOM20, "SENSOR_SCENARIO_ID_CUSTOM20"},
    {SENSOR_SCENARIO_ID_CUSTOM21, "SENSOR_SCENARIO_ID_CUSTOM21"},
    {SENSOR_SCENARIO_ID_CUSTOM22, "SENSOR_SCENARIO_ID_CUSTOM22"},
    {SENSOR_SCENARIO_ID_CUSTOM23, "SENSOR_SCENARIO_ID_CUSTOM23"},
    {SENSOR_SCENARIO_ID_CUSTOM24, "SENSOR_SCENARIO_ID_CUSTOM24"},
    {SENSOR_SCENARIO_ID_CUSTOM25, "SENSOR_SCENARIO_ID_CUSTOM25"},
    {SENSOR_SCENARIO_ID_CUSTOM26, "SENSOR_SCENARIO_ID_CUSTOM26"},
    {SENSOR_SCENARIO_ID_CUSTOM27, "SENSOR_SCENARIO_ID_CUSTOM27"},

    {SENSOR_SCENARIO_ID_UNNAMED_START, "Unknown"},
};

inline int stringToSensorScenario(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), ::tolower);
  // Preview
  if (0 == s.compare("preview")) return SENSOR_SCENARIO_ID_NORMAL_PREVIEW;
  // Capture
  if (0 == s.compare("capture")) return SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
  // Video
  if (0 == s.compare("video")) return SENSOR_SCENARIO_ID_NORMAL_VIDEO;
  // Slim video
  if (0 == s.compare("slimvideo")) return SENSOR_SCENARIO_ID_SLIM_VIDEO;
  // High speed video
  if (0 == s.compare("hsvideo")) return SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO;
  // Custom1
  if (0 == s.compare("custom1")) return SENSOR_SCENARIO_ID_CUSTOM1;
  // Custom2
  if (0 == s.compare("custom2")) return SENSOR_SCENARIO_ID_CUSTOM2;
  // Custom3
  if (0 == s.compare("custom3")) return SENSOR_SCENARIO_ID_CUSTOM3;
  // Custom4
  if (0 == s.compare("custom4")) return SENSOR_SCENARIO_ID_CUSTOM4;
  // Custom5
  if (0 == s.compare("custom5")) return SENSOR_SCENARIO_ID_CUSTOM5;
  // Custom6
  if (0 == s.compare("custom6")) return SENSOR_SCENARIO_ID_CUSTOM6;
  // Custom7
  if (0 == s.compare("custom7")) return SENSOR_SCENARIO_ID_CUSTOM7;
  // Custom8
  if (0 == s.compare("custom8")) return SENSOR_SCENARIO_ID_CUSTOM8;
  // Custom9
  if (0 == s.compare("custom9")) return SENSOR_SCENARIO_ID_CUSTOM9;
  // Custom10
  if (0 == s.compare("custom10")) return SENSOR_SCENARIO_ID_CUSTOM10;
  // Custom11
  if (0 == s.compare("custom11")) return SENSOR_SCENARIO_ID_CUSTOM11;
  // Custom12
  if (0 == s.compare("custom12")) return SENSOR_SCENARIO_ID_CUSTOM12;
  // Custom13
  if (0 == s.compare("custom13")) return SENSOR_SCENARIO_ID_CUSTOM13;
  // Custom14
  if (0 == s.compare("custom14")) return SENSOR_SCENARIO_ID_CUSTOM14;
  // Custom15
  if (0 == s.compare("custom15")) return SENSOR_SCENARIO_ID_CUSTOM15;
  // Custom16
  if (0 == s.compare("custom16")) return SENSOR_SCENARIO_ID_CUSTOM16;
  // Custom17
  if (0 == s.compare("custom17")) return SENSOR_SCENARIO_ID_CUSTOM17;
  // Custom18
  if (0 == s.compare("custom18")) return SENSOR_SCENARIO_ID_CUSTOM18;
  // Custom19
  if (0 == s.compare("custom19")) return SENSOR_SCENARIO_ID_CUSTOM19;
  // Custom20
  if (0 == s.compare("custom20")) return SENSOR_SCENARIO_ID_CUSTOM20;
  // Custom21
  if (0 == s.compare("custom21")) return SENSOR_SCENARIO_ID_CUSTOM21;
  // Custom22
  if (0 == s.compare("custom22")) return SENSOR_SCENARIO_ID_CUSTOM22;
  // Custom23
  if (0 == s.compare("custom23")) return SENSOR_SCENARIO_ID_CUSTOM23;
  // Custom24
  if (0 == s.compare("custom24")) return SENSOR_SCENARIO_ID_CUSTOM24;
  // Custom25
  if (0 == s.compare("custom25")) return SENSOR_SCENARIO_ID_CUSTOM25;
  // Custom26
  if (0 == s.compare("custom26")) return SENSOR_SCENARIO_ID_CUSTOM26;
  // Custom27
  if (0 == s.compare("custom27")) return SENSOR_SCENARIO_ID_CUSTOM27;

  return -1;
}

inline std::string getSensorScenarioName(int scenario) {
  auto it = SENSOR_SCENARIO_TO_STRING_MAP.find(scenario);
  if (it != SENSOR_SCENARIO_TO_STRING_MAP.end() &&
      it->second != nullptr) {
    return std::string(it->second);
  }

  return std::to_string(scenario);
}

typedef const std::unordered_map<int, const char*> FEATURE_STRING_MAP_T;
FEATURE_STRING_MAP_T FEATURE_MODE_TO_STRING_MAP = {
    {NSCam::v1::Stereo::E_STEREO_FEATURE_CAPTURE, CUSTOM_KEY_STEREO_CAPTURE},
    {NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF, CUSTOM_KEY_VSDOF},
    {NSCam::v1::Stereo::E_STEREO_FEATURE_THIRD_PARTY, CUSTOM_KEY_3RD_Party},
    {NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM, CUSTOM_KEY_ZOOM},
    {NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP, CUSTOM_KEY_MTK_DEPTHMAP},
    {NSCam::v1::Stereo::E_STEREO_FEATURE_MULTI_CAM, CUSTOM_KEY_MULTI_CAM},
};

using SensorNameMap_T = std::unordered_map<std::string, std::vector<int32_t>>;

//==================================================================
//  Sensor Setting
//==================================================================
struct StereoSensorSetting_T {
  int index = -1;    // 0, 1, 2, 3
  int devIndex = 0;  // 1, 2, 4, 8
  std::string name;

  // FOV spec of sensor, in radians
  float fovHorizontal = 0.0f;
  float fovVertical = 0.0f;
  float fovDiagonal = 0.0f;

  // Feature -> sensor scenario(pipeline: ZSD)
  SensorScenarioMap_T sensorScenarioMapZSD;
  // Feature -> sensor scenario(pipeline: RECORDING)
  SensorScenarioMap_T sensorScenarioMapRecord;
  // Feature -> sensor scenario(pipeline: RECORDING with High Speed)
  SensorScenarioMap_T sensorScenarioMapRecordHS;

  NSCam::SensorStaticInfo staticInfo;
  StereoHAL::StereoAFStaticInfo afStaticInfo;

  ~StereoSensorSetting_T() {}

  std::string stereoFeatureModeToString(const int32_t featureMode) const {
    std::string name;
    if (FEATURE_MODE_TO_STRING_MAP.find(featureMode) !=
        FEATURE_MODE_TO_STRING_MAP.end()) {
      name = FEATURE_MODE_TO_STRING_MAP.at(featureMode);
    }
    return name;
  }

  void log(FastLogger& logger) const {
    logger.FastLogD("Address:  %p", this)
          .FastLogD("Index:    %d", index)
          .FastLogD("DevIndex: %d", devIndex)
          .FastLogD("UID:      %#X", staticInfo.sensorDevID)
          .FastLogD("Name:     %s", name.c_str())
          .FastLogD("Facing:   %s",
                   (staticInfo.facingDirection == 0) ? "Rear" : "Front");

    if (fovDiagonal > 0.0f) {
      logger.FastLogD("FOV       D: %.2f(H: %.2f / V: %.2f)",
                      StereoHAL::radiansToDegree(fovDiagonal),
                      StereoHAL::radiansToDegree(fovHorizontal),
                      StereoHAL::radiansToDegree(fovVertical));
    } else if (fovHorizontal > 0.0f || fovVertical > 0.0f) {
      logger.FastLogD("FOV       H: %.2f / V: %.2f",
                      StereoHAL::radiansToDegree(fovHorizontal),
                      StereoHAL::radiansToDegree(fovVertical));
    }

    if (afStaticInfo.af_dist_mcr > 0 && afStaticInfo.af_dist_inf > 0) {
      logger.FastLogD("Calibration\n"
                      "    Distance(in mm): Macro: %d, Infinite: %d\n"
                      "    DAC: Macro(max): %d, Infinite(min): %d",
                      afStaticInfo.af_dist_mcr, afStaticInfo.af_dist_inf,
                      afStaticInfo.af_dac_max, afStaticInfo.af_dac_min);
    }

    if (sensorScenarioMapZSD.size() > 0) {
      logger.FastLogD("%s", "---- Sensor Scenario for ZSD ----");
      for (auto& s : sensorScenarioMapZSD) {
        std::string featureName = stereoFeatureModeToString(s.first);
        logger.FastLogD("  %-20s: %-3d(%s)", featureName.c_str(), s.second,
                        getSensorScenarioName(s.second).c_str());
      }
    }
    if (sensorScenarioMapRecord.size() > 0) {
      logger.FastLogD("%s", "---- Sensor Scenario for Record ----");
      for (auto& s : sensorScenarioMapRecord) {
        std::string featureName = stereoFeatureModeToString(s.first);
        logger.FastLogD("  %-20s: %-3d(%s)", featureName.c_str(), s.second,
                        getSensorScenarioName(s.second).c_str());
      }
    }
    if (sensorScenarioMapRecordHS.size() > 0) {
      logger.FastLogD("%s",
                      "---- Sensor Scenario for Record (High Speed) ----");
      for (auto& s : sensorScenarioMapRecordHS) {
        std::string featureName = stereoFeatureModeToString(s.first);
        logger.FastLogD("  %-20s: %-3d(%s)", featureName.c_str(), s.second,
                        getSensorScenarioName(s.second).c_str());
      }
    }
  }

  MINT32 getSensorScenario(MINT32 featureMode,
                           MINT32 pipelineMode = PipelineMode_ZSD,
                           ENUM_PREVIEW_FPS fps = E_PREVIEW_FPS_NORMAL) {
    if (0 == featureMode) {
      return SENSOR_SCENARIO_ID_UNNAMED_START;
    }

    const int FEATURE_ID[] = {
        // Upper feature has higher priority
        NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP,
        NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF,
        NSCam::v1::Stereo::E_STEREO_FEATURE_MULTI_CAM,
        NSCam::v1::Stereo::E_STEREO_FEATURE_CAPTURE,
        NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM,
        NSCam::v1::Stereo::E_STEREO_FEATURE_THIRD_PARTY,
    };

    SensorScenarioMap_T* scenarioMap = NULL;
    if (pipelineMode == PipelineMode_ZSD) {
      scenarioMap = &sensorScenarioMapZSD;
    } else if (pipelineMode == PipelineMode_RECORDING) {
      if (fps == E_PREVIEW_FPS_NORMAL) {
        scenarioMap = &sensorScenarioMapRecord;
      } else {
        scenarioMap = &sensorScenarioMapRecordHS;
      }
    }

    if (scenarioMap) {
      for (int searchFeature : FEATURE_ID) {
        if ((featureMode & searchFeature) &&
            scenarioMap->find(searchFeature) != scenarioMap->end()) {
          return (*scenarioMap)[searchFeature];
        }
      }
    }
    return SENSOR_SCENARIO_ID_UNNAMED_START;
  }
};

#define DEFAULT_MODULE_VARIATION (1.0f)  // degree
#define DEFAULT_WORKING_RANGE (20.0f)    // cm

typedef std::vector<std::pair<float, float>> SENSOR_OFFSET_T;
typedef std::vector<StereoSensorSetting_T*> SENSOR_SETTINGS_T;

//==================================================================
//  Group Setting
//==================================================================
struct StereoSensorGroup_T {
  std::vector<int> sensorOrders;
  SENSOR_SETTINGS_T sensorSettings;

  MUINT32 moduleType = 0;  // 1-4
  float baseline = 0;  // cm
  // If sensor offset is set, we'll ignore baseline/module type setting
  // Main cam will be (0, 0), so user only needs to config for the rest cameras
  SENSOR_OFFSET_T sensorOffset = {{0, 0}};
  int moduleRotation = -1;  // 0-359

  bool disableCrop = false;
  float moduleVariation = 0;
  float workingRange = 0;
  float baseCropRatio = -1.0f;
  bool enableN3D = false;
  // Overwrite sensor scenario in sensor setting if set
  // Since each logical device can have only one feature,
  // we do not need to map from feature like sensor setting
  std::vector<int> sensorScenariosZSD;
  std::vector<int> sensorScenariosRecord;
  std::vector<int> sensorScenariosRecordHS;  // high speed recording

  // stereo scenario -> depthFlow (one of the vsdof value in NSCam::v1::Stereo)
  std::unordered_map<ENUM_STEREO_SCENARIO, int> depthFlowMap;

  float previewCropRatio = 1.0f;

  // For sorting
  bool operator<(const StereoSensorGroup_T& g) const {
    // We sort group by 1x, 2x, 3x order,
    // which means the previewCropRatio is 1.0, 0.5, 0.33 repectively
    // so we sort with descent order of previewCropRatio
    return (previewCropRatio > g.previewCropRatio);
  }

  bool operator==(const StereoSensorGroup_T& g) const {
    return (fabs(previewCropRatio - g.previewCropRatio) < 0.001f);
  }

  //===============================================
  // Log APIs
  //===============================================
  void log(FastLogger& logger) {
    logPreviewCropRatio(logger);
    logBaseCropRatio(logger);
    logEnableN3D(logger);
    logSensorSettings(logger);
    logSensorScenario(logger);
    logDepthFlow(logger);

    logModuleInfo(logger);
  }

  inline void logSensorSettings(FastLogger& logger) {
    logger.FastLogD("%s", "Sensors:");
    for (auto& setting : sensorSettings) {
      logger.FastLogD("    %s(%d), address %p", setting->name.c_str(),
                      setting->index, setting);
    }
  }

  inline void logModuleInfo(FastLogger& logger) {
    if (sensorOffset.size() > 1) {
      logger.FastLogD("%s", "Sensor Offset:");
      for (auto& offset : sensorOffset) {
        logger.FastLogD("    (% .3f, % .3f)", offset.first, offset.second);
      }
    }

    if (moduleType > 0) {
      logger.FastLogD(
          "Module Type:      %d(%s, %s)", moduleType,
          (2 == moduleType || 4 == moduleType) ? "Horizontal" : "Vertical",
          (1 == moduleType || 2 == moduleType) ? "Main on left"
                                               : "Main on right");
    }
    logger.FastLogD("Module Rotation:  % 3d degrees", moduleRotation);
    logger.FastLogD("Baseline:         %.3f cm", baseline);
    logger.FastLogD("DisableCrop:      %s", (disableCrop) ? "Yes" : "No");
    if (!disableCrop) {
      logger.FastLogD("Module Variation: %.1f degrees",
                      StereoHAL::radiansToDegree(moduleVariation));
      logger.FastLogD("Working Range:    %.1f cm", workingRange);
    }
  }

  inline void logSensorScenario(FastLogger& logger) {
    if (sensorScenariosZSD.size() > 0 &&
        sensorScenariosZSD.size() == sensorSettings.size()) {
      std::ostringstream oss;
      for (auto iter = sensorScenariosZSD.begin();
           iter < sensorScenariosZSD.end() - 1; iter++) {
        oss << getSensorScenarioName(*iter) << ", ";
      }
      oss << getSensorScenarioName(sensorScenariosZSD.back());
      logger.FastLogD("Sensor Scenarios for ZSD: [%s]", oss.str().c_str());
    }

    if (sensorScenariosRecord.size() > 0 &&
        sensorScenariosRecord.size() == sensorSettings.size()) {
      std::ostringstream oss;
      for (auto iter = sensorScenariosRecord.begin();
           iter < sensorScenariosRecord.end() - 1; iter++) {
        oss << getSensorScenarioName(*iter) << ", ";
      }
      oss << getSensorScenarioName(sensorScenariosRecord.back());
      logger.FastLogD("Sensor Scenarios for Record: [%s]", oss.str().c_str());
    }

    if (sensorScenariosRecordHS.size() > 0 &&
        sensorScenariosRecordHS.size() == sensorSettings.size()) {
      std::ostringstream oss;
      for (auto iter = sensorScenariosRecordHS.begin();
           iter < sensorScenariosRecordHS.end() - 1; iter++) {
        oss << getSensorScenarioName(*iter) << ", ";
      }
      oss << getSensorScenarioName(sensorScenariosRecordHS.back());
      logger.FastLogD("Sensor Scenarios for Record High Speed: [%s]",
                      oss.str().c_str());
    }
  }

  inline void logDepthFlow(FastLogger& logger) {
    if (depthFlowMap.size() > 0) {
      logger.FastLogD("%s", "Depth Flow:");
      std::string flowScenario = "";
      std::string flowName = "";
      for (const auto& item : depthFlowMap) {
        flowScenario = (item.first == StereoHAL::eSTEREO_SCENARIO_PREVIEW)
                        ? "Preview" : "Record ";
        if (item.second == 0) {
          flowName = CUSTOM_KEY_VSDOF;
        } else if (item.second == 1) {
          flowName = CUSTOM_KEY_3RD_Party;
        } else if (item.second == 2) {
          flowName = CUSTOM_KEY_MTK_DEPTHMAP;
        } else {
          flowName = "undefined";
        }
        logger.FastLogD("    %s: %s", flowScenario.c_str(), flowName.c_str());
      }
    }
  }

  inline void logPreviewCropRatio(FastLogger& logger) {
    logger.FastLogD("Zoom ratio %f(%.1fX)", previewCropRatio,
                    1.0f / previewCropRatio);
  }
  inline void logBaseCropRatio(FastLogger& logger) {
    logger.FastLogD("Base ratio %f(%.1fX)", baseCropRatio,
                    1.0f / baseCropRatio);
  }

  inline void logEnableN3D(FastLogger& logger) {
    logger.FastLogD("%s:  %d", CUSTOM_KEY_ENABLE_N3D, enableN3D);
  }
};

using RefineLevelMap_T = std::unordered_map<ENUM_STEREO_SCENARIO,
                                            ENUM_DEPTHMAP_REFINE_LEVEL>;
using AAASyncModeMap_T = std::unordered_map<int32_t, ENUM_3A_SYNC_MODE>;
using BaseSizeMap_T = std::unordered_map<STEREO_IMAGE_RATIO_T,
                                         StereoHAL::StereoArea>;
using DepthFlowMap_T = std::unordered_map<ENUM_STEREO_SCENARIO, int32_t>;

//==================================================================
//  Sensor Combination Setting
//==================================================================
struct StereoSensorConbinationSetting_T {
  MUINT32 logicalDeviceID = 0;
  std::string logicalDeviceName;
  MUINT32 logicalDeviceFeatureSet = 0;

  std::vector<std::string> sensorNames;
  SENSOR_SETTINGS_T sensorSettings;
  std::vector<StereoSensorGroup_T> sensorGroups;
  MUINT32 moduleType = 0;  // 1-4
  float baseline = 0.95f;  // cm
  // If sensor offset is set, we'll ignore baseline/module type setting
  // Main cam will be (0, 0), so user only needs to config for the rest cameras
  SENSOR_OFFSET_T sensorOffset = {{0, 0}};
  int moduleRotation = -1;  // 0-359

  bool disableCrop = false;
  float moduleVariation = StereoHAL::degreeToRadians(DEFAULT_MODULE_VARIATION);
  float workingRange = DEFAULT_WORKING_RANGE;

  // Customized VSDoF size
  bool hasSizeConfig = false;
  BaseSizeMap_T baseSize;

  // Multicam zoom range
  std::vector<float> multicamZoomRanges = {1.0f};

  // Multicam zoom steps
  std::vector<float> multicamZoomSteps = {1.0f};

  // Multicam hidden sensors
  std::vector<int32_t> multicamHiddenSensorOrders;
  SENSOR_SETTINGS_T multicamHiddenSensorSettings;

  // Overwrite sensor scenario in sensor setting if set
  // Since each logical device can have only one feature,
  // we do not need to map from feature like sensor setting
  std::vector<int> sensorScenariosZSD;
  std::vector<int> sensorScenariosRecord;
  std::vector<int> sensorScenariosRecordHS;  // high speed recording

  // stereo scenario -> depthFlow (one of the vsdof value in NSCam::v1::Stereo)
  DepthFlowMap_T depthFlowMap;

  int depthDelay = -1;  // -1: use global setting, 0: disable, 1: enable

  // 0: use default frequency, 1-30: output depthmap for every n frame
  std::unordered_map<int, size_t> depthFreq;

  std::vector<NSCam::MSize> videoSizes;

  // feature mode -> 3A sync mode
  AAASyncModeMap_T sync3AModeMap;

  // feature mode -> VR FPS list. E.g.,
  //    "Video FPS": {
  //      "Zoom": [30, 60],
  //      "VSDoF": 30
  //    }
  std::unordered_map<int, std::vector<int>> videoFPSMap;

  //===============================================
  // Log APIs
  //===============================================
  void log(FastLogger& logger) {
    logger.FastLogD("Address:         %p", this)
          .FastLogD("%s", "Logical Device:")
          .FastLogD("    ID:          %d", logicalDeviceID)
          .FastLogD("    Name:        %s", logicalDeviceName.c_str());

    std::ostringstream ossFeatureSet;
    if (logicalDeviceFeatureSet) {
      std::vector<std::string> features;
      FEATURE_STRING_MAP_T::const_iterator it =
          FEATURE_MODE_TO_STRING_MAP.begin();
      for (; it != FEATURE_MODE_TO_STRING_MAP.end(); ++it) {
        if (logicalDeviceFeatureSet & it->first) {
          if (it->second) {
            features.push_back(it->second);
          }
        }
      }
      std::copy(features.begin(), features.end() - 1,
                std::ostream_iterator<std::string>(ossFeatureSet, ", "));
      ossFeatureSet << features.back();
    } else {
      ossFeatureSet << "N/A";
    }

    logger.FastLogD("    Feature Set: %s", ossFeatureSet.str().c_str());
    __logSensorSettings(logger);

    if (IS_STEREO_MODE(logicalDeviceFeatureSet)) {
      if (sensorGroups.size() > 0) {
        int groupIdx = 0;
        for (auto &group : sensorGroups) {
          logger.FastLogD("------ Group %d (%p) ------", groupIdx++, &group);
          group.log(logger);
        }
        logger.FastLogD("---------------------", groupIdx++);
      }

      __logSensorScenario(logger);
      __logDepthFlow(logger);
      __logDepthDelay(logger);
      __logDepthFreq(logger);

      if (IS_TK_VSDOF_MODE(logicalDeviceFeatureSet)) {
        __logModuleInfo(logger);
        __logBaseSize(logger);
      }
    }

    __log3ASyncMode(logger);
    __logVideoFPSMode(logger);

    __logMulticamZoomConfig(logger);
  }

 private:
  inline void __logSensorSettings(FastLogger& logger) {
    logger.FastLogD("%s", "Sensors:");
    for (auto& setting : sensorSettings) {
      logger.FastLogD("    %s(%d), address %p", setting->name.c_str(),
                      setting->index, setting);
    }
  }

  inline void __logModuleInfo(FastLogger& logger) {
    if (sensorOffset.size() > 1) {
      logger.FastLogD("%s", "Sensor Offset:");
      for (auto& offset : sensorOffset) {
        logger.FastLogD("    (% .3f, % .3f)", offset.first, offset.second);
      }
    }

    if (moduleType > 0) {
      logger.FastLogD(
          "Module Type:      %d(%s, %s)", moduleType,
          (2 == moduleType || 4 == moduleType) ? "Horizontal" : "Vertical",
          (1 == moduleType || 2 == moduleType) ? "Main on left"
                                               : "Main on right");
    }
    logger.FastLogD("Module Rotation:  % 3d degrees", moduleRotation);
    logger.FastLogD("Baseline:         %.3f cm", baseline);
    logger.FastLogD("DisableCrop:      %s", (disableCrop) ? "Yes" : "No");
    if (!disableCrop) {
      logger.FastLogD("Module Variation: %.1f degrees",
                      StereoHAL::radiansToDegree(moduleVariation));
      logger.FastLogD("Working Range:    %.1f cm", workingRange);
    }
  }

  inline void __logSensorScenario(FastLogger& logger) {
    if (sensorScenariosZSD.size() > 0 &&
        sensorScenariosZSD.size() == sensorSettings.size()) {
      std::ostringstream oss;
      for (auto iter = sensorScenariosZSD.begin();
           iter < sensorScenariosZSD.end() - 1; iter++) {
        oss << getSensorScenarioName(*iter) << ", ";
      }
      oss << getSensorScenarioName(sensorScenariosZSD.back());
      logger.FastLogD("Sensor Scenarios for ZSD: [%s]", oss.str().c_str());
    }

    if (sensorScenariosRecord.size() > 0 &&
        sensorScenariosRecord.size() == sensorSettings.size()) {
      std::ostringstream oss;
      for (auto iter = sensorScenariosRecord.begin();
           iter < sensorScenariosRecord.end() - 1; iter++) {
        oss << getSensorScenarioName(*iter) << ", ";
      }
      oss << getSensorScenarioName(sensorScenariosRecord.back());
      logger.FastLogD("Sensor Scenarios for Record: [%s]", oss.str().c_str());
    }

    if (sensorScenariosRecordHS.size() > 0 &&
        sensorScenariosRecordHS.size() == sensorSettings.size()) {
      std::ostringstream oss;
      for (auto iter = sensorScenariosRecordHS.begin();
           iter < sensorScenariosRecordHS.end() - 1; iter++) {
        oss << getSensorScenarioName(*iter) << ", ";
      }
      oss << getSensorScenarioName(sensorScenariosRecordHS.back());
      logger.FastLogD("Sensor Scenarios for Record High Speed: [%s]",
                      oss.str().c_str());
    }
  }

  inline void __logDepthFlow(FastLogger& logger) {
    if (depthFlowMap.size() > 0) {
      logger.FastLogD("%s", "Depth Flow:");
      std::string flowScenario = "";
      std::string flowName = "";
      for (const auto& item : depthFlowMap) {
        flowScenario = (item.first == StereoHAL::eSTEREO_SCENARIO_PREVIEW)
                        ? "Preview" : "Record ";
        if (item.second == 0) {
          flowName = CUSTOM_KEY_VSDOF;
        } else if (item.second == 1) {
          flowName = CUSTOM_KEY_3RD_Party;
        } else if (item.second == 2) {
          flowName = CUSTOM_KEY_MTK_DEPTHMAP;
        } else {
          flowName = "undefined";
        }
        logger.FastLogD("    %s: %s", flowScenario.c_str(), flowName.c_str());
      }
    }
  }

  inline void __log3ASyncMode(FastLogger& logger) {
    if (sync3AModeMap.size() > 0) {
      logger.FastLogD("%s: ", CUSTOM_KEY_3A_SYNC_MODE);
      for (auto &elm : sync3AModeMap) {
        std::string featureName;
        if (FEATURE_MODE_TO_STRING_MAP.find(elm.first) !=
            FEATURE_MODE_TO_STRING_MAP.end()) {
            featureName = FEATURE_MODE_TO_STRING_MAP.at(elm.first);
        }

        auto modeStr = [](int mode) -> const char * {
          switch (mode) {
            case E_3A_SYNC_MODE_SYNC:
              return "Sync";
              break;
            case E_3A_SYNC_MODE_ALIGNMENT:
              return "Alignment";
              break;
            default:
              return "Unknown";
              break;
          }
        }(elm.second);

        logger.FastLogD("  %s: %s", featureName.c_str(), modeStr);
      }
    }
  }

  inline void __logVideoFPSMode(FastLogger& logger) {
    if (videoFPSMap.size() == 0) {
      return;
    }

    logger.FastLogD("%s: ", CUSTOM_KEY_VIDEO_FPS);
    for (auto &elm : videoFPSMap) {
      std::string featureName;
      if (FEATURE_MODE_TO_STRING_MAP.find(elm.first) !=
          FEATURE_MODE_TO_STRING_MAP.end()) {
          featureName = FEATURE_MODE_TO_STRING_MAP.at(elm.first);
      }

      auto &fps = elm.second;
      if (fps.size() == 1) {
        logger.FastLogD("  %s: %d", featureName.c_str(), fps[0]);
      } else {
        std::ostringstream oss;
        std::copy(fps.begin(), fps.end() - 1,
                  std::ostream_iterator<float>(oss, ", "));
        oss << fps.back();
        logger.FastLogD("  %s: [%s]", featureName.c_str(), oss.str().c_str());
      }
    }
  }

  inline void __logBaseSize(FastLogger& logger) {
    if (hasSizeConfig) {
      for (auto& m1 : baseSize) {
        StereoArea area = m1.second;
        logger.FastLogD("Size config for %s:   Content %dx%d, Padding %dx%d",
                        (const char*)m1.first, area.contentSize().w,
                        area.contentSize().h, area.padding.w, area.padding.h);
      }
    }
  }

  inline void __logMulticamZoomConfig(FastLogger& logger) {
    if (!(logicalDeviceFeatureSet &
          NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM)) {
      return;
    }

    size_t multicamZoomRangeSize = multicamZoomRanges.size();
    if (multicamZoomRangeSize > 0) {
      logger.FastLogD("Multicam Zoom Range [%.2f %.2f]",
                      multicamZoomRanges[0],
                      multicamZoomRanges[multicamZoomRangeSize - 1]);
    }

    if (!multicamZoomSteps.empty()) {
      std::ostringstream oss;
      oss.precision(2);
      std::copy(multicamZoomSteps.begin(), multicamZoomSteps.end() - 1,
                std::ostream_iterator<float>(oss, ", "));
      oss << multicamZoomSteps.back();
      logger.FastLogD("Multicam Zoom Steps [%s]", oss.str().c_str());
    }

    if (!multicamHiddenSensorSettings.empty()) {
      logger.FastLogD("%s", "Multicam Hidden Sensors:");
      for (auto& setting : multicamHiddenSensorSettings) {
         logger.FastLogD("    %s(%d)", setting->name.c_str(), setting->index);
      }
    }
  }

  inline void __logDepthDelay(FastLogger& logger) {
    if (depthDelay >= 0) {
      logger.FastLogD("%s:      %s", CUSTOM_KEY_DEPTH_DELAY,
                      (depthDelay > 0) ? "Enable" : "Disable");
    }
  }

  inline void __logDepthFreq(FastLogger& logger) {
    if (depthFreq.size() > 0) {
      logger.FastLogD("%s:", CUSTOM_KEY_DEPTH_FREQ);
      auto it = depthFreq.find(StereoHAL::eSTEREO_SCENARIO_PREVIEW);
      if (it != depthFreq.end()) {
        logger.FastLogD("    Preview: %zu", it->second);
      }

      it = depthFreq.find(StereoHAL::eSTEREO_SCENARIO_RECORD);
      if (it != depthFreq.end()) {
        logger.FastLogD("    Record : %zu", it->second);
      }
    }
  }
};

#endif  // FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_DEF_STEREO_SETTING_DEF_H_
