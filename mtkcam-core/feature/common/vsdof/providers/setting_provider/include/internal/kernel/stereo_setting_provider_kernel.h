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
#ifndef FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_KERNEL_STEREO_SETTING_PROVIDER_KERNEL_H_
#define FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_KERNEL_STEREO_SETTING_PROVIDER_KERNEL_H_

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <climits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/FastLogger.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"

#include "internal/def/stereo_setting_def.h"

using _JSON_TYPE = MtkcamJSONData;

#define PROPERTY_ENABLE_CUSTOM_SETTING STEREO_PROPERTY_PREFIX "custom_setting"
#define PROPERTY_EXPORT_SETTING \
  STEREO_PROPERTY_PREFIX "custom_setting.exp"  // write SETTING_HEADER_PATH
#define PROPERTY_SETTING_LOG PROPERTY_ENABLE_LOG ".setting"

class StereoSettingParser;

class StereoSettingProviderKernel final {
 public:
  static StereoSettingProviderKernel* getInstance();

 public:
  StereoSettingProviderKernel();
  virtual ~StereoSettingProviderKernel();

  // EEPROM may be power on later, only call this when EEPROM is ready
  void loadAFStaticInfo(int32_t sensorIndex);

  // GETTER of Sensor/SensorCombination/SensorGroup settings
  StereoSensorSetting_T* getSensorSetting(int sensorIndex);
  SENSOR_SETTINGS_T getSensorSettings(MUINT32 logicalDeviceID,
                                      float previewCropRatio);
  StereoSensorConbinationSetting_T* getSensorCombinationSetting(
      MUINT32 logicalDeviceID);
  StereoSensorGroup_T* getSensorGroup(MUINT32 logicalDeviceID,
                                      float previewCropRatio);

  // Static Sensor Setting
  bool getSensorPhysicalInfo(const int32_t logicalDeviceID,
                             const float previewCropRatio,
                             StereoHAL::SENSOR_PHYSICAL_INFO_T& info);
  bool setSensorPhysicalInfo(int logicalDeviceID,
                             const StereoHAL::SENSOR_PHYSICAL_INFO_T& info);

  // From sensor group or sensor combination
  bool getStereoSensorIndex(int logicalDeviceID, float previewCropRatio,
                            int32_t& main1Idx, int32_t& main2Idx);
  MUINT32 getModuleType(MUINT32 logicalDeviceID, float previewCropRatio);
  float getBaseline(MUINT32 logicalDeviceID, float previewCropRatio);
  int getModuleRotation(MUINT32 logicalDeviceID, float previewCropRatio);
  bool getDisableCrop(MUINT32 logicalDeviceID, float previewCropRatio);
  float getModuleVariation(MUINT32 logicalDeviceID, float previewCropRatio);
  float getWorkingRange(MUINT32 logicalDeviceID, float previewCropRatio);
  std::vector<int> getSensorScenariosZSD(const int& stereoMode,
                                         const uint32_t& logicalDeviceID,
                                         const float& previewCropRatio);
  std::vector<int> getSensorScenariosRecord(const int& stereoMode,
                                            const uint32_t& logicalDeviceID,
                                            const float& previewCropRatio,
                                            const ENUM_PREVIEW_FPS& fps);

  float getBasePreviewCropRatio(MUINT32 logicalDeviceID,
                                float previewCropRatio);
  std::vector<int> getSupportedVideoFPS(int featureMode,
                                        MUINT32 logicalDeviceID);

  // global setting
  bool isVSDoFRecordEnabled(int logicalDeviceID);
  std::string getCallbackBufferListString() { return __cbBufferListString; }
  NSCam::EImageFormat getDepthmapFormat() { return __depthmapFormat; }
  int getDepthDelay(int logicalDeviceID);
  size_t getDepthFreq(StereoHAL::ENUM_STEREO_SCENARIO scenario,
                      MUINT32 logicalDeviceID);
  int32_t getDepthRefineLevel(const StereoHAL::ENUM_STEREO_SCENARIO scenario);

  // log
  void logSettings();

 private:
  void __init();

  // parsing
  void __parseDocument(const _JSON_TYPE& jsonObj);
  void __parseGlobalSettings(const _JSON_TYPE& jsonObj,
                             const StereoSettingParser& parser);
  void __parseSensorSettings(const _JSON_TYPE& sensorValues,
                             const StereoSettingParser& parser);
  void __parseCombinationSettings(const _JSON_TYPE& combinationValues,
                                  const StereoSettingParser& parser);
  void __parseGroupSetting(const _JSON_TYPE& settingValue,
                           StereoSensorConbinationSetting_T& sc,
                           const StereoSettingParser& parser);

  void __updateFOV(StereoSensorSetting_T& setting);

  void __saveSettingToFile(const _JSON_TYPE& jsonObj);

 private:
  const bool LOG_ENABLED;

  FastLogger __logger;

  // name -> setting. E.g., "IMX386_MIPI_RAW:3"
  size_t __sensorCount = 0;
  std::unordered_map<std::string, StereoSensorSetting_T> __sensorSettings;
  std::unordered_map<int, StereoHAL::SENSOR_PHYSICAL_INFO_T>
      __physicalInfoMap;  // sensor id -> info
  // id -> setting
  std::unordered_map<int, StereoSensorConbinationSetting_T>
      __sensorCombinationSettings;
  // name -> sensor index list. E.g., "IMX386_MIPI_RAW" -> 3
  SensorNameMap_T __sensorNameMap;
  // global setting
  bool __isPlatformRecordEnabled = false;
  std::string __cbBufferListString;
  NSCam::EImageFormat __depthmapFormat = NSCam::eImgFmt_Y8;
  int __depthDelay = -1;
  std::unordered_map<int, size_t> __depthFreq;
  RefineLevelMap_T __depthRefineLevel;

  // Do not init with properties here since this instance will keep until camera
  // is killed
  bool __IS_CUSTOM_SETTING_ENABLED = false;
  bool __IS_EXPORT_ENABLED = false;

  int __lastParseStatus = 0;
};

#endif  // FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_KERNEL_STEREO_SETTING_PROVIDER_KERNEL_H_
