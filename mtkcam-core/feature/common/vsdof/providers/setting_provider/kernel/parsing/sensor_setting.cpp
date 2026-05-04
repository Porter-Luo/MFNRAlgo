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
#define LOG_TAG "StereoSettingProviderKernel/Parse/SensorSetting"

#include <string>
#include <utility>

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

void StereoSettingProviderKernel::__parseSensorSettings(
    const _JSON_TYPE& sensorValues,
    const StereoSettingParser& parser) {
  std::string name;
  for (const auto& _value : sensorValues) {
    StereoSensorSetting_T setting;
    //  Name must copy from
    //  kernel-4.9\drivers\misc\mediatek\imgsensor\inc\kd_imgsensor.h,
    // definition of SENSOR_DRVNAME_<sensor name>
    parser.parseSensorNameAndIndex(_value, setting.name, setting.index);
    parser.parseSensorScenarioZsd(_value, setting.sensorScenarioMapZSD);
    parser.parseSensorScenarioRecord(_value, setting.sensorScenarioMapRecord);
    parser.parseSensorScenarioRecordHs(_value,
                                       setting.sensorScenarioMapRecordHS);
    parser.parseSensorFovs(_value, setting.fovHorizontal, setting.fovVertical,
                                   setting.fovDiagonal);

    name = setting.name;
    auto iter = __sensorNameMap.find(name);
    if (iter == __sensorNameMap.end()) {
      MY_LOGI("Sensor %s is not installed", name.c_str());
      continue;
    }
    auto& nameIds = iter->second;

    auto tryToAddSetting = [&](const std::string& name,
                               StereoSensorSetting_T& setting) {
// For printing
#ifdef __func__
#undef __func__
#endif
#define __func__ "ParseSensorSettings"
      auto settingIt = __sensorSettings.find(name);
      if (settingIt == __sensorSettings.end()) {
        __sensorSettings.emplace(name, std::move(setting));
        MY_LOGI("Sensor %s:%d is installed",
                 setting.name.c_str(), setting.index);
      } else {
        MY_LOGE("Sensor setting of %s(%d) exists, there is duplcated settings\n"
                "If you want to sepecify sensor IDs for duplicated sensors, "
                "you will need to sepcify for all of them",
                 setting.name.c_str(), setting.index);
      }

#undef __func__
    };

    if (setting.index >= 0) {
      // Check if specified sensor ID is correct
      auto idIter = std::find(nameIds.begin(), nameIds.end(), setting.index);
      if (idIter == nameIds.end()) {
        std::ostringstream oss;
        oss << " Need to correct sensor id for sensor setting: \"" << name
            << DELIMITER << setting.index << "\"" << std::endl
            << " Available settings:" << std::endl;
        for (auto& id : nameIds) {
          oss << "    \"" << name << DELIMITER << id << "\"" << std::endl;
        }
        MY_LOGE("%s", oss.str().c_str());
        continue;
      }

      // If there are duplicated sensors
      // Append sensor index to sensor name for key
      name = setting.name + DELIMITER + std::to_string(setting.index);
      tryToAddSetting(name, setting);
    } else {
      for (auto& id : nameIds) {
        setting.index = id;
        name = setting.name + DELIMITER + std::to_string(setting.index);
        tryToAddSetting(name, setting);
      }
    }
  }
  // loadSettingsFromSensorHAL
  NSCam::IHalSensorList* sensorList = NSCam::IHalSensorList::get();
  if (NULL == sensorList) {
    MY_LOGE("Cannot get sensor list");
    return;
  }

  NSCam::SensorStaticInfo sensorStaticInfo;
  for (auto& item : __sensorSettings) {
    auto& s = item.second;
    auto _p = std::memset(&sensorStaticInfo, 0, sizeof(sensorStaticInfo));
    s.devIndex = sensorList->querySensorDevIdx(s.index);
    sensorList->querySensorStaticInfo(s.devIndex, &sensorStaticInfo);
    s.staticInfo = sensorStaticInfo;
  }

  return;
}
