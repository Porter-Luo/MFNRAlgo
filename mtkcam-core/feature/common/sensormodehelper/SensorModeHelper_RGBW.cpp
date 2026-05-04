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
 * @file SensorModeHelper_Feature.cpp
 * @brief Manage sensor-mode-related events,
 *        such as the decision of sensor modes,
 *        and the methods of switching sensor modes.
 */

#define LOG_TAG "SensorModeHelper"

// Standard C header file

// mtkcam global header file
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/feature/sensormodehelper/ISensorModeHelper_Feature.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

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

using ConfigOut = NSCam::SMH::ISensorModeHelper_FeatureRegistry::ConfigOut;
using ConfigIn = NSCam::SMH::ISensorModeHelper_FeatureRegistry::ConfigIn;
using ReqOut = NSCam::SMH::ISensorModeHelper_FeatureRegistry::ReqOut;
using ReqIn = NSCam::SMH::ISensorModeHelper_FeatureRegistry::ReqIn;
using ScenarioInfo =
  NSCam::SMH::ISensorModeHelper_FeatureRegistry::ScenarioInfo;

namespace NSCam {
namespace SMH {
/******************************************************************************
 *
 ******************************************************************************/
static bool fn_req_Rgbw_Streaming(
    [[maybe_unused]] ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    [[maybe_unused]] ReqOut* req_out,
    [[maybe_unused]] const ReqIn& req_in) {
  return true;
}

static bool fn_config_Rgbw(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    [[maybe_unused]] ConfigOut* config_out,
    const ConfigIn& config_in) {
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return false;
  }

  IHalSensor* hal_sensor =
      hal_sensor_list->createSensor(LOG_TAG, config_in.sensor_id);
  if (hal_sensor == NULL) {
    MY_LOGE("pHalSensor == NULL!!!");
    return false;
  }

  NSCam::SensorStaticInfo sensor_static_info;
  hal_sensor_list->querySensorStaticInfo(
      hal_sensor_list->querySensorDevIdx(config_in.sensor_id),
      &sensor_static_info);
  const auto length =
    sizeof(sensor_static_info.mode_stats)/sizeof(struct sensor_mode_stats);
  for (int32_t sensor_mode = 0; sensor_mode < length; ++sensor_mode) {
    int32_t mode = IMGSENSOR_NORMAL_BAYER;
    hal_sensor->sendCommand(
      hal_sensor_list->querySensorDevIdx(config_in.sensor_id),
      SENSOR_CMD_GET_SENSOR_RGBW_OUTPUT_MODE,
      (MUINTPTR)(&sensor_mode), (MUINTPTR)(&mode), (MUINTPTR)(0));
    if (mode == IMGSENSOR_RGBW_TWO_PLANE) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kRGBW;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_Rgbw_Streaming;
      scenario_info.ops_name = "fn_req_Rgbw_Streaming";
      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for RGBW mode fail!!!");
        hal_sensor->destroyInstance(LOG_TAG);
        return false;
      }
    }
  }
  hal_sensor->destroyInstance(LOG_TAG);
  return true;
}

REGISTER_TO_SENSOR_MODE_HELPER(kRGBW, fn_config_Rgbw);


/******************************************************************************
 *
 ******************************************************************************/
};  // namespace SMH
};  // namespace NSCam
