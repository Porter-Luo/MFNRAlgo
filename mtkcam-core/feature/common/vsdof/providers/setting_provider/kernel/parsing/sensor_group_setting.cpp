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
#define LOG_TAG "StereoSettingProviderKernel/Parse/SensorGroupSetting"

#include <algorithm>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/vsdof/utils/ProfileUtil.h"
#include "mtkcam-interfaces/utils/json/MtkcamJSONData.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "internal/kernel/stereo_setting_provider_kernel.h"
#include "internal/kernel/stereo_setting_parser.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#undef __func__
#define __func__ __FUNCTION__

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt "\n", __func__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s]" fmt "\n", __func__, ##arg)

void StereoSettingProviderKernel::__parseGroupSetting(
    const _JSON_TYPE& settingValue,
    StereoSensorConbinationSetting_T& sc,
    const StereoSettingParser& parser) {
  if (settingValue.hasMember(CUSTOM_KEY_GROUPS)) {
    const _JSON_TYPE& groupObj = settingValue[CUSTOM_KEY_GROUPS];
    const auto& sensorSettings = sc.sensorSettings;
    auto& sensorGroups = sc.sensorGroups;

    sensorGroups.reserve(groupObj.size());
    for (const auto& config : groupObj) {
      StereoSensorGroup_T group;

      // sensor order and sensor settings
      // "Sensors Order": [0, 1] <-- the array index in Sensors, not sensor ID
      std::vector<int> sensorOrders;
      parser.parseSensorOrder(config, sensorOrders);

      const auto MIN_MAX_IT = std::minmax_element(begin(sensorOrders),
                                                  end(sensorOrders));
      const auto MIN_IDX = *(MIN_MAX_IT.first);
      const auto MAX_IDX = *(MIN_MAX_IT.second);
      if (MIN_IDX < 0 || MAX_IDX >= sensorSettings.size()) {
        MY_LOGE("Invalid sensor order [%d, %d], must be in the range [0, %zu]",
                 MIN_IDX, MAX_IDX, sensorSettings.size() - 1);
        return;
      }

      group.sensorSettings.reserve(2);
      group.sensorSettings.push_back(sensorSettings[sensorOrders[0]]);
      group.sensorSettings.push_back(sensorSettings[sensorOrders[1]]);
      group.sensorOrders = std::move(sensorOrders);

      // use settings from combination
      if (group.moduleVariation == 0) {
        group.moduleVariation = sc.moduleVariation;
      }
      if (group.workingRange == 0) {
        group.workingRange = sc.workingRange;
      }

      parser.parseZoomRatio(config, group.previewCropRatio);
      parser.parseBaseZoomRatio(config, group.baseCropRatio);
      parser.parseEnableN3D(config, group.enableN3D);
      parser.parseDepthFlow(config, group.depthFlowMap);
      parser.parseModuleInfo(config, group.sensorOffset,
                                     group.moduleType,
                                     group.baseline,
                                     group.moduleRotation);
      // Refine module rotation (1)
      if (group.moduleRotation == -1) {
        if (1 == group.moduleType || 3 == group.moduleType) {  // 90 or 270
          const auto& sensorSetting = group.sensorSettings[0];
          if (1 == sensorSetting->staticInfo.facingDirection) {
            group.moduleRotation = sensorSetting->staticInfo.orientationAngle;
          } else {
            group.moduleRotation = 90;
          }
        } else {  // 0 or 180
          group.moduleRotation = 0;
        }
      }
      // Refine module rotation (2)
      group.moduleRotation = std::fmod(group.moduleRotation, 360.0f);
      if (group.moduleRotation < 0) {
        group.moduleRotation += 360.0f;
      }

      parser.parseSensorScenarios(config, group.sensorSettings.size(),
                                          group.sensorScenariosZSD,
                                          group.sensorScenariosRecord,
                                          group.sensorScenariosRecordHS);
      parser.parseFovCropSetting(config, group.disableCrop);
      parser.parseModuleVariation(config, group.moduleVariation);
      parser.parseWorkingRange(config, group.workingRange);

      // Overwrite groups sensor scenario if:
      // 1. Sensor scenarios are not configured in group
      // 2. Sensor scenarios are configured in sensor combination
      if (group.sensorScenariosZSD.size() == 0 &&
          sc.sensorScenariosZSD.size() > 0) {
        group.sensorScenariosZSD.resize(2);
        group.sensorScenariosZSD[0] =
            sc.sensorScenariosZSD[group.sensorOrders[0]];
        group.sensorScenariosZSD[1] =
            sc.sensorScenariosZSD[group.sensorOrders[1]];
      }
      if (group.sensorScenariosRecord.size() == 0 &&
          sc.sensorScenariosRecord.size() > 0) {
        group.sensorScenariosRecord.resize(2);
        group.sensorScenariosRecord[0] =
            sc.sensorScenariosRecord[group.sensorOrders[0]];
        group.sensorScenariosRecord[1] =
            sc.sensorScenariosRecord[group.sensorOrders[1]];
      }
      if (group.sensorScenariosRecordHS.size() == 0 &&
          sc.sensorScenariosRecordHS.size() > 0) {
        group.sensorScenariosRecordHS.resize(2);
        group.sensorScenariosRecordHS[0] =
            sc.sensorScenariosRecordHS[group.sensorOrders[0]];
        group.sensorScenariosRecordHS[1] =
            sc.sensorScenariosRecordHS[group.sensorOrders[1]];
      }
      if (group.sensorScenariosZSD.size() == 0 &&
          group.sensorScenariosRecord.size() == 0 &&
          group.sensorScenariosRecordHS.size() == 0) {
        MY_LOGE("Group has no vaild sensorScenarios even from setting");
      } else {
        sc.sensorGroups.push_back(group);
      }
    }
    // Sort group by zoom ratio
    std::sort(sc.sensorGroups.begin(), sc.sensorGroups.end());
  }

  return;
}
