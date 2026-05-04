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
#define LOG_TAG "StereoSettingProviderKernel/Parse/SensorCombinationSetting"

#include <algorithm>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONConvertor.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/kernel/stereo_setting_provider_kernel.h"
#include "internal/kernel/stereo_setting_parser.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#undef __func__
#define __func__ __FUNCTION__

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt "\n", __func__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s]" fmt "\n", __func__, ##arg)

void StereoSettingProviderKernel::__parseCombinationSettings(
    const _JSON_TYPE& combinationValues,
    const StereoSettingParser& parser) {
  int32_t logicalDeviceID = __sensorCount;
  const auto pLogProvider = NSCam::ILogicalCamInfoProvider::getInstance();
  const int DEVICE_COUNT = pLogProvider->queryNumberOfDevices();
  auto pHalSensorList = NSCam::IHalSensorList::get();
  if (!pHalSensorList) {
    MY_LOGE("Cannot get hal sensor list");
    return;
  }
  // sensor combination name -> idx
  //   e.g., IMX766_MIPI_RAW_triscam        -> 0
  //         S5K3P9SP_MIPI_RAW_securecamera -> 5
  std::unordered_map<std::string, int> nameToIDMap;
  for (size_t idx = 0; idx < DEVICE_COUNT; ++idx) {
    if (pHalSensorList->isPhysicalDevice(idx))
      continue;
    auto pName = pLogProvider->queryDriverName(idx);
    std::string name((pName) ? pName : "");
    MY_LOGI("pName(%s): deviceId(%zu)", pName, idx);
    // Remove prefix
    std::transform(name.begin(), name.end(), name.begin(), ::toupper);
    size_t prefixPos = name.find(SENSOR_DRVNAME_PREFIX);
    if (prefixPos != std::string::npos) {
      name.erase(prefixPos, SENSOR_DRVNAME_PREFIX.length());
    }

    nameToIDMap.emplace(name, idx);
  }

  for (auto& settingValue : combinationValues) {
    std::vector<StereoSensorSetting_T*> sensorSettingList;
    std::vector<std::string> sensorNameList;
    parser.parseSensorSet(settingValue, sensorNameList);
    if (sensorNameList.size() == 0) {
      continue;
    } else {
      for (auto& sensorName : sensorNameList) {
        // E.g., IMX766_MIPI_RAW -> 2
        const auto& _it = __sensorNameMap.find(sensorName);
        if (_it != __sensorNameMap.end()) {  // valid combination
          const auto& nameIds = _it->second;
          if (nameIds.size() == 1) {
            const std::string key = sensorName +
                                    DELIMITER +
                                    std::to_string(nameIds[0]);
            const auto& _refinedIt = __sensorSettings.find(key);
            if (_refinedIt != __sensorSettings.end()) {
              sensorSettingList.push_back(&(_refinedIt->second));
            } else {
              MY_LOGE("Sensor Set Parsing Error(0) key %s:%d",
                       sensorName.c_str(), nameIds[0]);
              return;
            }
          } else {
            MY_LOGE("Sensor Set Parsing Error(1) Name %s IdSize %zu",
                     sensorName.c_str(), nameIds.size());
            return;
          }
        } else {  // invalid combination
          MY_LOGI("Sensor Set Parsing Error(-1) Name %s",
                   sensorName.c_str());
          break;
        }
      }
      if (sensorSettingList.size() != sensorNameList.size()) {
        MY_LOGI("Sensor Set Parsing Error(2) SettingList %zu NameList %zu",
                 sensorSettingList.size(), sensorNameList.size());
        continue;
      }
    }

    StereoSensorConbinationSetting_T sc;
    // zoom/stereo common part -- START
    parser.parseLogicalDeviceName(settingValue, sc.logicalDeviceName);
    parser.parseLogicalDeviceFeatures(settingValue, sc.logicalDeviceFeatureSet);
    parser.parseMulticamZoomRange(settingValue, sc.multicamZoomRanges);
    parser.parseMulticamZoomStep(settingValue, sc.multicamZoomSteps);
    parser.parseMulticamHiddenSensor(settingValue,
                                     sc.multicamHiddenSensorOrders);
    // map hidden sensor order to sensor index
    for (const auto& order : sc.multicamHiddenSensorOrders) {
      if (order > -1 && order < sensorSettingList.size()) {
        sc.multicamHiddenSensorSettings.emplace_back(sensorSettingList[order]);
      }
    }
    parser.parse3ASyncMode(settingValue, sc.sync3AModeMap);
    parser.parseVideoFps(settingValue, sc.videoFPSMap);
    // zoom/stereo common part -- END

    // stereo only part -- START
    parser.parseDepthFlow(settingValue, sc.depthFlowMap);
    parser.parseModuleInfo(settingValue, sc.sensorOffset,
                                         sc.moduleType,
                                         sc.baseline,
                                         sc.moduleRotation);
    // Refine module rotation (1)
    if (sc.moduleRotation == -1) {
      if (1 == sc.moduleType || 3 == sc.moduleType) {
        if (1 == sensorSettingList[0]->staticInfo.facingDirection) {
          sc.moduleRotation = sensorSettingList[0]->staticInfo.orientationAngle;
        } else {
          sc.moduleRotation = 90;
        }
      } else {
        sc.moduleRotation = 0;
      }
    }
    // Refine module rotation (2)
    sc.moduleRotation = std::fmod(sc.moduleRotation, 360.0f);
    if (sc.moduleRotation < 0) {
      sc.moduleRotation += 360.0f;
    }

    parser.parseModuleVariation(settingValue, sc.moduleVariation);
    parser.parseWorkingRange(settingValue, sc.workingRange);
    parser.parseFovCropSetting(settingValue, sc.disableCrop);
    parser.parseBaseSizeConfig(settingValue, sc.baseSize, sc.hasSizeConfig);
    // stereo only part -- END

    // Check if sensor combination is in logical device list, it may be hidden
    std::string logicalDeviceName = sensorSettingList[0]->name +
                                    "_" + sc.logicalDeviceName;
    std::transform(logicalDeviceName.begin(), logicalDeviceName.end(),
                   logicalDeviceName.begin(), ::toupper);
    auto nameIt = nameToIDMap.find(logicalDeviceName);
    if (nameIt == nameToIDMap.end()) {
      MY_LOGI("Skip %s", logicalDeviceName.c_str());
      continue;
    }
    logicalDeviceID = nameIt->second;

    sc.sensorSettings = std::move(sensorSettingList);
    sc.logicalDeviceID = logicalDeviceID;

    // Load DEFAULT sensor scenario from SensorSettings
    // if vsdof feature, check depthFlow: {0:VSDoF, 1:3rdParty, 2:MtkDepthmap}
    if (IS_TK_VSDOF_MODE(sc.logicalDeviceFeatureSet)) {
      // load value from SensorScenarioMap_T to dst by key
      auto load = [&](const SensorScenarioMap_T& src,
                      const int& key,
                      std::vector<int>& dst) {
        const auto it = src.find(key);
        if (it != src.end()) {
          dst.push_back(it->second);
        }
      };

      auto loadSensorScenarios = [&](const StereoSensorSetting_T& setting,
                                     const ENUM_STEREO_SCENARIO stereoScenario,
                                     const int depthFlow) {
        if (stereoScenario == eSTEREO_SCENARIO_PREVIEW) {
          load(setting.sensorScenarioMapZSD, depthFlow,
               sc.sensorScenariosZSD);
        } else if (stereoScenario == eSTEREO_SCENARIO_RECORD) {
          load(setting.sensorScenarioMapRecord, depthFlow,
               sc.sensorScenariosRecord);
          load(setting.sensorScenarioMapRecordHS, depthFlow,
               sc.sensorScenariosRecordHS);
        }
      };

      for (const auto& it : sc.depthFlowMap) {
        // preview or record
        const auto& key = it.first;
        // VSDoF, 3rdParty, MtkDepthmap
        const auto& value = StereoHAL::depthFlowToFeatureMode(it.second);
        // Sensors in this sensor combination
        for (const auto& sensor : sc.sensorSettings) {
          std::string name = sensor->name +
                             DELIMITER +
                             std::to_string(sensor->index);
          const auto it = __sensorSettings.find(name);
          if (it != __sensorSettings.end()) {
            loadSensorScenarios(it->second, key, value);
          } else {
            MY_LOGE("[sensorName(%s) stereoScenario(%d) depthFlow(%d)] "
                    "does not exist in sensorSettingsMap",
                    name.c_str(), key, value);
            break;
          }
        }
      }
    }
    // Do not move this line
    parser.parseSensorScenarios(settingValue, sc.sensorSettings.size(),
                                              sc.sensorScenariosZSD,
                                              sc.sensorScenariosRecord,
                                              sc.sensorScenariosRecordHS);

    // group setting is defined in sensor combination setting
    __parseGroupSetting(settingValue, sc, parser);

    __sensorCombinationSettings[logicalDeviceID] = std::move(sc);
    logicalDeviceID++;
  }

  return;
}
