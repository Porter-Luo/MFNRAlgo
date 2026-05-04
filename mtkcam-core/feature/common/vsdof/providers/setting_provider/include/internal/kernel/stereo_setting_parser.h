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
#ifndef FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_KERNEL_STEREO_SETTING_PARSER_H_
#define FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_KERNEL_STEREO_SETTING_PARSER_H_

#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_common.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"

#include "internal/def/stereo_setting_def.h"

using _JSON_TYPE = MtkcamJSONData;

/****************************************************************************/
/* This class provides the ability to parse any JSON object
/*   a. Global Setting: e.g., DepthDelay, RecordEnable, ...
/*   b. Sensor Setting: e.g., Fov, SensorScenario, ...
/*   c. SensorCombination Setting: e.g., LogicalDeviceName, SensorSets, ...
/*   d. SensorGroup Setting: e.g., SensorOrder, ZoomRatio, ...
/****************************************************************************/
/* Please DO NOT put any specific parsing rule within this class.
/* Since it is basically a Builder Pattern.
/****************************************************************************/
class StereoSettingParser final {
 public:
  StereoSettingParser();
  virtual ~StereoSettingParser();

 public:
  // global setting
  void parseEnableRecord(const _JSON_TYPE& jsonObj,
                         bool& enable) const;
  void parseCbBufList(const _JSON_TYPE& jsonObj,
                      std::string& listStr) const;
  void parseDepthFormat(const _JSON_TYPE& jsonObj,
                        NSCam::EImageFormat& format) const;
  void parseDepthDelay(const _JSON_TYPE& jsonObj,
                       int32_t& delay) const;
  void parseDepthFreq(const _JSON_TYPE& jsonObj,
                      std::unordered_map<int32_t, size_t>& freqMap) const;
  void parseDepthRefineLevel(const _JSON_TYPE& jsonObj,
                             RefineLevelMap_T& levelMap) const;

  // sensor setting
  void parseSensorNameAndIndex(const _JSON_TYPE& settingJson,
                               std::string& name, int32_t& index) const;
  void parseSensorScenarioZsd(const _JSON_TYPE& settingJson,
                              SensorScenarioMap_T& scenarioMap) const;
  void parseSensorScenarioRecord(const _JSON_TYPE& settingJson,
                                 SensorScenarioMap_T& scenarioMap) const;
  void parseSensorScenarioRecordHs(const _JSON_TYPE& settingJson,
                                   SensorScenarioMap_T& scenarioMap) const;
  void parseSensorFovs(const _JSON_TYPE& settingJson,
                       float& horizontal,
                       float& vertical,
                       float& diagonal) const;

  // sensor combination setting (Zoom and Stereo)
  void parseSensorSet(const _JSON_TYPE& settingJson,
                      std::vector<std::string>& nameList) const;
  void parseLogicalDeviceName(const _JSON_TYPE& settingJson,
                              std::string& name) const;
  void parseLogicalDeviceFeatures(const _JSON_TYPE& settingJson,
                                  uint32_t& featureSet) const;
  void parseMulticamZoomRange(const _JSON_TYPE& settingJson,
                              std::vector<float>& rangeList) const;
  void parseMulticamZoomStep(const _JSON_TYPE& settingJson,
                             std::vector<float>& stepList) const;
  void parseMulticamHiddenSensor(const _JSON_TYPE& settingJson,
                                 std::vector<int32_t>& hiddenList) const;
  void parse3ASyncMode(const _JSON_TYPE& settingJson,
                       AAASyncModeMap_T& syncMap) const;
  void parseVideoFps(const _JSON_TYPE& settingJson,
                     std::unordered_map<int32_t,
                                        std::vector<int32_t>>& fpsMap) const;

  // sensor combination setting (Stereo)
  void parseDepthFlow(const _JSON_TYPE& settingJson,
                      DepthFlowMap_T& flowMap) const;
  void parseModuleInfo(const _JSON_TYPE& settingJson,
                       SENSOR_OFFSET_T& sensorOffset, uint32_t& moduleType,
                       float& baseline, int32_t& moduleRotation) const;
  void parseModuleVariation(const _JSON_TYPE& settingJson,
                            float& moduleVariation) const;
  void parseWorkingRange(const _JSON_TYPE& settingJson,
                         float& workingRange) const;
  void parseFovCropSetting(const _JSON_TYPE& settingJson,
                           bool& disableCrop) const;
  void parseBaseSizeConfig(const _JSON_TYPE& settingJson,
                           BaseSizeMap_T& sizeMap,
                           bool& hasSizeConfig) const;
  void parseSensorScenarios(const _JSON_TYPE& settingValue,
                            const size_t SENSORS_SIZE,
                            std::vector<int>& zsdList,
                            std::vector<int>& recordList,
                            std::vector<int>& recordHsList) const;

  // sensor group setting (Stereo TK, Semi)
  void parseSensorOrder(const _JSON_TYPE& settingValue,
                        std::vector<int32_t>& order) const;
  void parseZoomRatio(const _JSON_TYPE& settingValue,
                      float& pvCropRatio) const;
  void parseBaseZoomRatio(const _JSON_TYPE& settingValue,
                          float& baseCropRatio) const;
  void parseEnableN3D(const _JSON_TYPE& settingValue,
                      bool& enable) const;

 private:
  int32_t __validateSensorName(std::string& name) const;
};

#endif  // FEATURE_COMMON_VSDOF_PROVIDERS_SETTING_PROVIDER_INCLUDE_INTERNAL_KERNEL_STEREO_SETTING_PARSER_H_
