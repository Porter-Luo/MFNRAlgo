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
#define LOG_TAG "StereoSettingProviderKernel"

#include "internal/kernel/stereo_setting_provider_kernel.h"

#include <camera_custom_stereo.h>  // For DEFAULT_STEREO_SETTING
#include <isp_tuning.h>
#include <IPeripheralController.h>
#include <string.h>
#include <algorithm>
#include <cctype>  // isspace
#include <cmath>   // pow, tan, atan, sqrt
#include <fstream>
#include <iomanip>  // for quoted
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONConvertor.h"
#include "mtkcam-interfaces/hw/mem/cam_cal_drv.h"  // For CAM_CAL_DATA_STRUCT
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/kernel/stereo_setting_parser.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

using StereoHAL::GETPROP;
using StereoHAL::ENUM_STEREO_SCENARIO;
using StereoHAL::eSTEREO_SCENARIO_PREVIEW;
using StereoHAL::eSTEREO_SCENARIO_RECORD;
using StereoHAL::radiansToDegree;
using StereoHAL::SENSOR_PHYSICAL_INFO_T;

#define SETTING_HEADER_SDCARD_PATH "/sdcard/camera_custom_stereo_setting.h"
#define SETTING_HEADER_VENDOR_PATH \
  "/data/vendor/camera_dump/camera_custom_stereo_setting.h"

#undef __func__
#define __func__ __FUNCTION__

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s]" fmt "\n", __func__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s]" fmt "\n", __func__, ##arg)

StereoSettingProviderKernel* StereoSettingProviderKernel::getInstance() {
  static StereoSettingProviderKernel kernel;
  return &kernel;
}

StereoSettingProviderKernel::StereoSettingProviderKernel()
    : LOG_ENABLED(GETPROP(PROPERTY_SETTING_LOG)),
      __logger(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
               PROPERTY_SETTING_LOG) {
  __logger.setSingleLineMode(0);

  __init();

  MY_LOGI("ctor, this:%p", this);
}

StereoSettingProviderKernel::~StereoSettingProviderKernel() {
  __sensorSettings.clear();
  __sensorCombinationSettings.clear();
  MY_LOGI("dtor, this:%p", this);
}

StereoSensorSetting_T* StereoSettingProviderKernel::getSensorSetting(
    int sensorIndex) {
  if (0 == __sensorSettings.size()) {
    __init();
  }

  for (auto& s : __sensorSettings) {
    if (s.second.index == sensorIndex) {
      return &(s.second);
    }
  }

  MY_LOGD("Cannot get sensor setting of sensor %d", sensorIndex);
  return NULL;
}

StereoSensorConbinationSetting_T*
StereoSettingProviderKernel::getSensorCombinationSetting(
    MUINT32 logicalDeviceID) {
  if (0 == __sensorCombinationSettings.size()) {
    __init();
  }

  auto iter = __sensorCombinationSettings.find(logicalDeviceID);
  if (iter != __sensorCombinationSettings.end()) {
    return &(iter->second);
  }

  MY_LOGD("Sensor combination not found for logical device ID: %d",
          logicalDeviceID);
  return NULL;
}

StereoSensorGroup_T* StereoSettingProviderKernel::getSensorGroup(
    MUINT32 logicalDeviceID, float previewCropRatio) {
  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (nullptr == pCombination || pCombination->sensorGroups.size() == 0) {
    return nullptr;
  }

  auto& group = pCombination->sensorGroups;
  StereoSensorGroup_T* result = &(group[0]);
  for (auto it = group.rbegin(); it != group.rend(); ++it) {
    if (previewCropRatio <= it->previewCropRatio) {
      result = &(*it);
      break;
    }
  }

  return result;
}

SENSOR_SETTINGS_T
StereoSettingProviderKernel::getSensorSettings(MUINT32 logicalDeviceID,
                                               float previewCropRatio) {
  SENSOR_SETTINGS_T sensorSettings;
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  if (pGroup) {
    sensorSettings = pGroup->sensorSettings;
  } else {
    auto pCombination = getSensorCombinationSetting(logicalDeviceID);
    if (pCombination) {
      sensorSettings = pCombination->sensorSettings;
    }
  }

  return sensorSettings;
}

void StereoSettingProviderKernel::__init() {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                          "Init");
  if (__sensorCount == 0) {
    NSCam::IHalSensorList* pSensorList = NSCam::IHalSensorList::get();
    if (NULL == pSensorList) {
      MY_LOGE("Cannot get sensor list");
      return;
    }

    __sensorCount = pSensorList->queryNumberOfSensors();
    for (size_t index = 0; index < __sensorCount; ++index) {
      auto deviceId = pSensorList->sensorIdx2PhyDeviceId(index);
      auto pName = pSensorList->queryDriverName(deviceId);
      std::string s = (pName) ? pName : "";
      size_t prefixPos = s.find(SENSOR_DRVNAME_PREFIX);
      if (prefixPos != std::string::npos) {
        s.erase(prefixPos, SENSOR_DRVNAME_PREFIX.length());
      }

      std::transform(s.begin(), s.end(), s.begin(), ::toupper);
      auto iter = __sensorNameMap.find(s);
      if (iter == __sensorNameMap.end()) {
        std::vector<int32_t> v;
        v.push_back(deviceId);
        __sensorNameMap.emplace(s, v);
      } else {
        iter->second.push_back(deviceId);
      }
    }
  }

  // We'll Parse and save _JSON_TYPE in parsed order for saving to files
  // However, parsing in order will be 2~3 times slower, we only do it when
  // customization is enabled
  __IS_CUSTOM_SETTING_ENABLED = (1 == GETPROP(PROPERTY_ENABLE_CUSTOM_SETTING));
  __IS_EXPORT_ENABLED = (1 == GETPROP(PROPERTY_EXPORT_SETTING));

  _JSON_TYPE loadedJson;
  int status = 0;
  {
    AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                            "Parse logical cam setting");
    auto pConvertor = MtkcamJSONConvertor::createInstance();
    status = pConvertor->getJSONData(E_STEREO_SETTING, loadedJson);
    if (!status) {
      MY_LOGE("Load stereo setting failed");
      return;
    }
  }

  if (__IS_EXPORT_ENABLED && status & E_MTKCAM_JSON_PARSE_FROM_DEFAULT) {
    __saveSettingToFile(loadedJson);
  }

  if (status &&
      (!(status & E_MTKCAM_JSON_PARSE_FROM_DEFAULT) ||
       (status != __lastParseStatus))) {
    __parseDocument(loadedJson);

    __lastParseStatus = status;
  }

  for (auto& item : __sensorSettings) {
    __updateFOV(item.second);
  }

  logSettings();

  MY_LOGI("this:%p", this);
}

void StereoSettingProviderKernel::loadAFStaticInfo(int32_t sensorIndex) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                          "Load AF Static Info");

  if (0 == __sensorSettings.size()) {
    __init();
  }

  // Load AF static info from OTP
  CAM_CAL_DATA_STRUCT calibrationData;
  CamCalDrvBase* pCamCalDrvObj = CamCalDrvBase::createInstance();
  auto p3AInfoProvider = StereoHAL::IStereo3AInfoProvider::getInstance();
  MUINT32 queryResult = 0;
  for (auto& item : __sensorSettings) {
    auto& s = item.second;
    if (s.index == sensorIndex) {
      if (p3AInfoProvider != nullptr &&
          p3AInfoProvider->getAFStaticInfo(s.index) == nullptr) {
        queryResult = pCamCalDrvObj->GetCamCalCalData(
            s.devIndex, CAMERA_CAM_CAL_DATA_3A_GAIN,
            reinterpret_cast<void*>(&calibrationData));
        if (queryResult == CAM_CAL_ERR_NO_ERR) {
          // unit: mm
          s.afStaticInfo.af_dist_mcr =
              calibrationData.Single2A.S2aAF_t.AF_Macro_pattern_distance;
          s.afStaticInfo.af_dist_inf =
              calibrationData.Single2A.S2aAF_t.AF_infinite_pattern_distance;
          // min, i.e. inf
          s.afStaticInfo.af_dac_min = calibrationData.Single2A.S2aAf[0];
          // max, i.e. macro
          s.afStaticInfo.af_dac_max = calibrationData.Single2A.S2aAf[1];
        } else {
          MY_LOGW("No available CamCal data for sensor %d, error: 0x%X",
                  s.index, queryResult);
        }

        bool is_ozoom_support = false;
        mtk::hal3a::IPeripheralController::GetInstance(s.index)->NotifyEvent(
            mtk::hal3a::IPeripheralController::kIsAfSupported,
            (intptr_t)(&s.afStaticInfo.is_af), (intptr_t)(&is_ozoom_support), 0,
            0);
        p3AInfoProvider->initAFStaticInfo(s.index, s.afStaticInfo);
      }

      break;
    }
  }
  pCamCalDrvObj->destroyInstance();
}

bool StereoSettingProviderKernel::isVSDoFRecordEnabled(int logicalDeviceID) {
  return __isPlatformRecordEnabled;
}

bool StereoSettingProviderKernel::setSensorPhysicalInfo(
    int logicalDeviceID, const SENSOR_PHYSICAL_INFO_T& info) {
  MY_LOGD(
      "Set sensor physical info of sensor %d: orientation %d, focal length %f "
      "mm, physical size %f x %f mm",
      logicalDeviceID, info.orientation, info.focalLength, info.physicalWidth,
      info.physicalHeight);
  __physicalInfoMap.emplace(logicalDeviceID, info);

  return true;
}

bool StereoSettingProviderKernel::getSensorPhysicalInfo(
    const int32_t logicalDeviceID,
    const float previewCropRatio,
    SENSOR_PHYSICAL_INFO_T& info) {
  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (!pCombination) {
    return false;
  }

  int32_t physicalSensorIndex = 0;
  if (pCombination->sensorGroups.size() == 0) {
    if (pCombination->sensorSettings.size() > 1) {
      physicalSensorIndex = pCombination->sensorSettings[0]->index;
    } else {
      MY_LOGE("Cannot query physical information from CombinationSetting");
      return false;
    }
  } else {
    auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
    if (pGroup && pGroup->sensorSettings.size() > 1) {
      physicalSensorIndex = pGroup->sensorSettings[0]->index;
    } else {
      MY_LOGE("Cannot query physical information from GroupSetting");
      return false;
    }
  }

  auto iter = __physicalInfoMap.find(physicalSensorIndex);
  if (iter == __physicalInfoMap.end()) {
    MY_LOGD("Physical information of sensor %d is not found",
            physicalSensorIndex);
    return false;
  }

  info = iter->second;
  return true;
}

int StereoSettingProviderKernel::getDepthDelay(int logicalDeviceID) {
  auto sc = getSensorCombinationSetting(logicalDeviceID);
  if (sc && sc->depthDelay >= 0) {
    return sc->depthDelay;
  }

  if (__depthDelay > 0) {
    return __depthDelay;
  }

  return 0;
}

int32_t StereoSettingProviderKernel::getDepthRefineLevel(
  const StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  const auto& it = __depthRefineLevel.find(scenario);
  if (it != __depthRefineLevel.end()) {
    return it->second;
  }
  return E_DEPTHMAP_REFINE_DEFAULT;
}

size_t StereoSettingProviderKernel::getDepthFreq(ENUM_STEREO_SCENARIO scenario,
                                                 MUINT32 logicalDeviceID) {
  auto sc = getSensorCombinationSetting(logicalDeviceID);
  if (sc) {
    auto it = sc->depthFreq.find(scenario);
    if (it != sc->depthFreq.end()) {
      return it->second;
    }
  }

  auto it = __depthFreq.find(scenario);
  if (it != __depthFreq.end()) {
    return it->second;
  }

  return 0;
}

bool StereoSettingProviderKernel::getStereoSensorIndex(int logicalDeviceID,
                                                       float previewCropRatio,
                                                       int32_t& main1Idx,
                                                       int32_t& main2Idx) {
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  if (pGroup) {
    main1Idx = pGroup->sensorSettings[0]->index;
    main2Idx = pGroup->sensorSettings[1]->index;
    return true;
  }

  auto sc = getSensorCombinationSetting(logicalDeviceID);
  if (sc) {
    if (sc->sensorSettings.size() == 2) {
      main1Idx = sc->sensorSettings[0]->index;
      main2Idx = sc->sensorSettings[1]->index;
      return true;
    } else if (sc->sensorSettings.size() > 2) {
      // TODO(MTK): Check group settings
      main1Idx = sc->sensorSettings[0]->index;
      main2Idx = sc->sensorSettings[1]->index;
      return true;
    } else {
      MY_LOGW("Should not call this function for single cam");
    }
  }

  return false;
}

MUINT32
StereoSettingProviderKernel::getModuleType(MUINT32 logicalDeviceID,
                                           float previewCropRatio) {
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  if (pGroup) {
    return pGroup->moduleType;
  }

  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (pCombination) {
    return pCombination->moduleType;
  }
  return 0;
}

float StereoSettingProviderKernel::getBaseline(MUINT32 logicalDeviceID,
                                               float previewCropRatio) {
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  if (pGroup) {
    return pGroup->baseline;
  }

  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (pCombination) {
    return pCombination->baseline;
  }
  return 0.0f;
}

int StereoSettingProviderKernel::getModuleRotation(MUINT32 logicalDeviceID,
                                                   float previewCropRatio) {
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  if (pGroup) {
    return pGroup->moduleRotation;
  }

  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (pCombination) {
    return pCombination->moduleRotation;
  }
  return 0;
}

bool StereoSettingProviderKernel::getDisableCrop(MUINT32 logicalDeviceID,
                                                 float previewCropRatio) {
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  if (pGroup) {
    return pGroup->disableCrop;
  }

  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (pCombination) {
    return pCombination->disableCrop;
  }
  return false;
}

float StereoSettingProviderKernel::getModuleVariation(MUINT32 logicalDeviceID,
                                                      float previewCropRatio) {
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  if (pGroup) {
    return pGroup->moduleVariation;
  }

  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (pCombination) {
    return pCombination->moduleVariation;
  }
  return 1.0f;
}

float StereoSettingProviderKernel::getWorkingRange(MUINT32 logicalDeviceID,
                                                   float previewCropRatio) {
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  if (pGroup) {
    return pGroup->workingRange;
  }

  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (pCombination) {
    return pCombination->workingRange;
  }
  return 20.0f;
}

std::vector<int> StereoSettingProviderKernel::getSensorScenariosZSD(
        const int& stereoMode,
        const uint32_t& logicalDeviceID,
        const float& previewCropRatio) {
  const auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  const auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  std::vector<int> sensorScenariosZSD;
  if (IS_STEREO_MODE(stereoMode) || IS_ZOOM_MODE(stereoMode)) {
    // 1. group
    if (pGroup && pGroup->sensorScenariosZSD.size() > 0) {
      return pGroup->sensorScenariosZSD;
    }
    // 2. combination
    if (pCombination && pCombination->sensorScenariosZSD.size() > 0) {
      return pCombination->sensorScenariosZSD;
    }
  }
  // 3. run-time mapping
  if (pCombination) {
    sensorScenariosZSD.reserve(pCombination->sensorSettings.size());
    for (const auto &setting : pCombination->sensorSettings) {
      sensorScenariosZSD.push_back(
        setting->getSensorScenario(stereoMode, PipelineMode_ZSD));
    }
  }
  return sensorScenariosZSD;
}

std::vector<int> StereoSettingProviderKernel::getSensorScenariosRecord(
        const int& stereoMode,
        const uint32_t& logicalDeviceID,
        const float& previewCropRatio,
        const ENUM_PREVIEW_FPS& fps) {
  const auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  const auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  std::vector<int> sensorScenariosRecord;
  if (IS_STEREO_MODE(stereoMode) || IS_ZOOM_MODE(stereoMode)) {
    // 1. group
    if (fps != E_PREVIEW_FPS_HIGH_SPEED) {
      if (pGroup && pGroup->sensorScenariosRecord.size() > 0) {
        return pGroup->sensorScenariosRecord;
      }
    } else {
      if (pGroup && pGroup->sensorScenariosRecordHS.size() > 0) {
        return pGroup->sensorScenariosRecordHS;
      }
    }
    // 2. combination
    if (fps != E_PREVIEW_FPS_HIGH_SPEED) {
      if (pCombination && pCombination->sensorScenariosRecord.size() > 0) {
        return pCombination->sensorScenariosRecord;
      }
    } else {
      if (pCombination && pCombination->sensorScenariosRecordHS.size() > 0) {
        return pCombination->sensorScenariosRecordHS;
      }
    }
  }
  // 3. run-time mapping
  if (pCombination) {
    sensorScenariosRecord.reserve(pCombination->sensorSettings.size());
    for (auto &setting : pCombination->sensorSettings) {
      sensorScenariosRecord.push_back(
          setting->getSensorScenario(stereoMode, PipelineMode_RECORDING, fps));
    }
  }
  return sensorScenariosRecord;
}

void StereoSettingProviderKernel::__parseDocument(const _JSON_TYPE& jsonObj) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                          "Parse document");
  StereoSettingParser parser;

  __parseGlobalSettings(jsonObj, parser);

  const _JSON_TYPE& sensorValues = jsonObj[CUSTOM_KEY_SENSORS];
  __parseSensorSettings(sensorValues, parser);

  const _JSON_TYPE& combinationValues = jsonObj[CUSTOM_KEY_SENSOR_COMBINATIONS];
  __parseCombinationSettings(combinationValues, parser);
}

void StereoSettingProviderKernel::__saveSettingToFile(
    const _JSON_TYPE& jsonObj) {
  AutoProfileUtil profile(NSCam::Utils::ULog::MOD_MULTICAM_PROVIDER, LOG_TAG,
                          "saveSettingToFile");
  // Save to json
  std::string s = jsonObj.dump(4);  // set indent of space

  // Only save to JSON when it does not exist
  if (__IS_CUSTOM_SETTING_ENABLED) {
    struct stat st;
    bool isSdcardFileExist = (stat(STEREO_SETTING_FILE_SDCARD_PATH, &st) == 0);
    bool isVendorFileExist = (stat(STEREO_SETTING_FILE_VENDOR_PATH, &st) == 0);
    if (!isSdcardFileExist && !isVendorFileExist) {
      std::ofstream ofs;
      auto openFlags = std::ofstream::out | std::ofstream::trunc;
      ofs.open(STEREO_SETTING_FILE_SDCARD_PATH, openFlags);
      if (!ofs.good()) {
        ofs.close();
        ofs.open(STEREO_SETTING_FILE_VENDOR_PATH, openFlags);
      }

      if (ofs.good()) {
        ofs << s;
      }

      ofs.close();
    }
  }

  if (__IS_EXPORT_ENABLED) {
    auto openFlags = std::ofstream::out | std::ofstream::trunc;
    std::ofstream ofs;
    ofs.open(SETTING_HEADER_SDCARD_PATH, openFlags);
    if (!ofs.good()) {
      ofs.close();
      ofs.open(SETTING_HEADER_VENDOR_PATH, openFlags);
    }

    if (ofs.good()) {
      ofs << "#ifndef CAMERA_CUSTOM_STEREO_SETTING_H_\n"
             "#define CAMERA_CUSTOM_STEREO_SETTING_H_\n"
             "const char *DEFAULT_STEREO_SETTING =\n";

      // Write JSON line-by-line
      // Replace " by \"
      std::ostringstream oss;
      oss << std::quoted(s);
      s = oss.str();

      // Add " before head & "\n after tail
      std::string line;
      std::stringstream ss(s);
      size_t pos = 0;

      // First line should not have insert operation
      if (std::getline(ss, line, '\n')) {
        pos = line.find_first_not_of(' ');
        line.append("\"\n");
        ofs << line;
      }

      while (std::getline(ss, line, '\n')) {
        // A single } means the last line of the _JSON_TYPE format
        if (line.compare(0, 1, "}") == 0) {
          ofs << "\"}\";\n";
          break;
        }

        pos = line.find_first_not_of(' ');
        line.insert(pos, "\"");
        line.append("\"\n");
        ofs << line;
      }

      ofs << "#endif  // CAMERA_CUSTOM_STEREO_SETTING_H_\n";
      ofs.close();
    }
  }
}

float StereoSettingProviderKernel::getBasePreviewCropRatio(
    MUINT32 logicalDeviceID, float previewCropRatio) {
  auto pGroup = getSensorGroup(logicalDeviceID, previewCropRatio);
  float basePreviewCropRatio = 1.0f;
  if (pGroup) {
    if (pGroup->baseCropRatio > 0) {
      basePreviewCropRatio = pGroup->baseCropRatio;
    } else {
      basePreviewCropRatio = pGroup->previewCropRatio;
    }
  }

  return basePreviewCropRatio;
}

std::vector<int> StereoSettingProviderKernel::getSupportedVideoFPS(
    int featureMode, MUINT32 logicalDeviceID) {
  auto pCombination = getSensorCombinationSetting(logicalDeviceID);
  if (pCombination) {
    auto it = pCombination->videoFPSMap.find(featureMode);
    if (it != pCombination->videoFPSMap.end()) {
      return it->second;
    }
  }

  return {};
}

void StereoSettingProviderKernel::__updateFOV(StereoSensorSetting_T& setting) {
  // If FOV is not set, calculate by sensor physical information
  if (setting.fovDiagonal == 0.0f && setting.fovHorizontal == 0.0f &&
      setting.fovVertical == 0.0f) {
    SENSOR_PHYSICAL_INFO_T info;
    auto iter = __physicalInfoMap.find(setting.index);
    if (iter == __physicalInfoMap.end()) {
      MY_LOGD("Physical information of sensor %d is not found", setting.index);
      return;
    } else {
      info = iter->second;
      float physicalDiagonal = sqrt(info.physicalWidth * info.physicalWidth +
                                    info.physicalHeight * info.physicalHeight);
      setting.fovDiagonal =
          2.0f * atan(physicalDiagonal / (2.0f * info.focalLength));
      MY_LOGD("Update FOV D:%.2f for sensor %d, physical size %.2fx%.2f mm, "
              "focalLength %f mm",
               radiansToDegree(setting.fovDiagonal), setting.index,
               info.physicalWidth, info.physicalHeight, info.focalLength);
    }
  }

  // Update H/V FOV by diagonal FOV
  if (setting.fovDiagonal > 0.0f && setting.fovHorizontal == 0.0f &&
      setting.fovVertical == 0.0f) {
    // Prepare sensor hal
    NSCam::IHalSensorList* pSensorList = NSCam::IHalSensorList::get();
    if (NULL == pSensorList) {
      MY_LOGE("Cannot get sensor list");
      return;
    }

    int sensorID = setting.index;
    int sensorDevIndex = pSensorList->querySensorDevIdx(sensorID);
    NSCam::IHalSensor* pIHalSensor =
        pSensorList->createSensor(LOG_TAG, sensorID);
    if (NULL == pIHalSensor) {
      MY_LOGE("Cannot get hal sensor of sensor %d", sensorID);
      return;
    }

    // Get sensor crop win info
    SensorCropWinInfo rSensorCropInfo;
    int sensorScenario = 0;
    int err = pIHalSensor->sendCommand(
        sensorDevIndex, NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
        (MUINTPTR)&sensorScenario, (MUINTPTR)&rSensorCropInfo, 0);
    pIHalSensor->destroyInstance(LOG_TAG);

    if (err) {
      MY_LOGE(
          "Cannot get sensor crop win info of sensor %d, sensor scenario %d",
          sensorID, sensorScenario);
      return;
    }

    float w = static_cast<float>(rSensorCropInfo.full_w);
    float h = static_cast<float>(rSensorCropInfo.full_h);
    setting.fovVertical =
        2.0f * atan(sqrt(pow(tan(setting.fovDiagonal / 2.0f), 2) /
                         (1 + pow(w / h, 2))));
    setting.fovHorizontal =
        2.0f * atan(w / h * tan(setting.fovVertical / 2.0f));

    MY_LOGD("Update FOV H:%.2f/V:%.2f(D:%.2f) for sensor %d",
            radiansToDegree(setting.fovHorizontal),
            radiansToDegree(setting.fovVertical),
            radiansToDegree(setting.fovDiagonal), setting.index);
  }
}

void StereoSettingProviderKernel::logSettings() {
  __logger.updateLogStatus()
          .FastLogD("%s", "=======================")
          .FastLogD("%s", "    Sensor Settings")
          .FastLogD("%s", "=======================");

  size_t size = __sensorCount;
  for (auto& item : __sensorSettings) {
    item.second.log(__logger);
    if (size-- > 1) {
      __logger.FastLogD("%s", "----------------------------------------------");
    }
  }

  __logger.FastLogD("%s", "=======================")
          .FastLogD("%s", "  Sensor Combinations")
          .FastLogD("%s", "=======================");
  for (auto& item : __sensorCombinationSettings) {
    item.second.log(__logger);
    __logger.FastLogD("%s", "----------------------------------------------");
  }

  __logger.FastLogD("%s", "=======================")
          .FastLogD("%s", "  Global Settings")
          .FastLogD("%s", "=======================");

  if (__depthDelay >= 0) {
    __logger.FastLogD("%s:  %s", CUSTOM_KEY_DEPTH_DELAY,
                      (__depthDelay > 0) ? "Enable" : "Disable");
  }

  if (__depthFreq.size() > 0) {
    __logger.FastLogD("%s:", CUSTOM_KEY_DEPTH_FREQ);
    auto it = __depthFreq.find(eSTEREO_SCENARIO_PREVIEW);
    if (it != __depthFreq.end()) {
      __logger.FastLogD("    Preview: %zu", it->second);
    }

    it = __depthFreq.find(eSTEREO_SCENARIO_RECORD);
    if (it != __depthFreq.end()) {
      __logger.FastLogD("    Record : %zu", it->second);
    }
  }

  if (__depthRefineLevel.size() > 0) {
    __logger.FastLogD("%s", "Refine Level:");
    std::string refineScenaio;
    std::string refineLevel;
    for (auto& refineValue : __depthRefineLevel) {
      refineScenaio =
          (refineValue.first == StereoHAL::eSTEREO_SCENARIO_PREVIEW)
              ? "Preview"
              : "Record ";
      switch (refineValue.second) {
        case E_DEPTHMAP_REFINE_NONE:
        default:
          refineLevel = "None";
          break;
        case E_DEPTHMAP_REFINE_SW_OPTIMIZED:
          refineLevel = "SW Optimized";
          break;
        case E_DEPTHMAP_REFINE_HW_OPTIMIZED:
          refineLevel = "HW Optimized";
          break;
        case E_DEPTHMAP_REFINE_HOLE_FILLED:
          refineLevel = "Hole filled";
          break;
        case E_DEPTHMAP_REFINE_AI_DEPTH:
          refineLevel = "AI Depth";
          break;
        case E_DEPTHMAP_REFINE_BLURMAP:
          refineLevel = "Blurmap";
          break;
      }
      __logger.FastLogD("    %s: %s", refineScenaio.c_str(),
                        refineLevel.c_str());
    }
  }

  if (__isPlatformRecordEnabled) {
    __logger.FastLogD("%s:  %d", CUSTOM_KEY_ENABLE_RECORD,
                      __isPlatformRecordEnabled);
  }

  __logger.FastLogD("Callback Buffer List: %s",
                     __cbBufferListString.c_str())
          .FastLogD("%s", "----------------------------------------------");

  __logger.print();
}
