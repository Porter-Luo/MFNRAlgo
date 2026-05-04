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

#define SEAMLESS_MANUAL_AE_AVAILABLE_COUNT 2


// Standard C header file
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

// mtkcam global header file
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/feature/sensormodehelper/ISensorModeHelper_Feature.h"
#include "mtkcam-interfaces/feature/sensormodehelper/SensorModeHelper_Utils.h"
#include "mtkcam-interfaces/feature/vhdr/Defs.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "tuning_mapping/cam_idx_struct_ext.h"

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
static int32_t debug_ = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.sensorModeHelper.debug", 0);
static int32_t ignore_fps_ = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.seamlessen", 0);

static inline bool is_target_aspect_ratio(
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo& sensor_static_info,
    const uint32_t& target_w_ratio,
    const uint32_t& target_h_ratio) {
  auto const& crop_info =
      sensor_static_info.mode_stats[sensor_mode].cropInfo;
  return (crop_info.w2_tg_size* target_h_ratio ==
      crop_info.h2_tg_size * target_w_ratio);
}

static inline bool is_target_fps(
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo& sensor_static_info,
    const float& target_fps) {
  return (sensor_static_info.mode_stats[sensor_mode].fps == target_fps * 10);
}

static inline bool is_no_larger_than_target_fps(
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo& sensor_static_info,
    const float& target_fps) {
  return (sensor_static_info.mode_stats[sensor_mode].fps <= target_fps * 10);
}

static inline bool is_no_larger_than_60_fps(
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo& sensor_static_info) {
  return (sensor_static_info.mode_stats[sensor_mode].fps <= 600);
}

/******************************************************************************
 * Rcfg1Exp: Capture
 ******************************************************************************/
static bool fn_req_Rcfg1Exp_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in,
    const bool& is_manual_ae_available) {
  MY_LOGI("is_zsl:%d is_manual_ae_available:%d",
      req_in.is_zsl, is_manual_ae_available);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS,
      MTK_FEATURE_VHDR_STATUS_RCFG_1EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_MANUAL_AE_AVAILABLE,
      static_cast<int32_t>(is_manual_ae_available));

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_NORMAL);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_1);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_rcfg_1exp_ne);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  return true;
}

/******************************************************************************
 * Rcfg1Exp: Streaming
 ******************************************************************************/
static bool fn_req_Rcfg1Exp_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_HDR_HAL_MODE,
    MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_TARGET_MODE,
    MTK_3A_FEATURE_AE_TARGET_MODE_NORMAL);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_ISP_FUS_NUM,
    MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
    MTK_STAGGER_VALID_EXPOSURE_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    NSIspTuning::ESensorFeature_rcfg_1exp_ne);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    MTK_3A_HDR_MODE,
    static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_VHDR_RESULT,
    MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  if (debug_ || req_in.is_scenario_changed) {
    MY_LOGI("fn_req_Rcfg1Exp_Streaming");
  }
  return true;
}

/******************************************************************************
 * Rcfg1Exp: Common
 ******************************************************************************/
static bool fn_req_Rcfg1Exp(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  static uint8_t manual_ae_counter = 0;
  if (!req_in.is_capture ||
      (req_in.is_capture && !req_in.is_zsl)) {
    if (req_in.is_scenario_changed) {
      manual_ae_counter = 0;
    } else if (manual_ae_counter < SEAMLESS_MANUAL_AE_AVAILABLE_COUNT) {
      ++manual_ae_counter;
    }
  }

  if (req_in.is_capture) {
    return fn_req_Rcfg1Exp_Capture(
        sensor_mode_helper, req_out, req_in,
        (manual_ae_counter == 0 ||
            manual_ae_counter == SEAMLESS_MANUAL_AE_AVAILABLE_COUNT));
  } else {
    return fn_req_Rcfg1Exp_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

/******************************************************************************
 * Stagger: Capture
 ******************************************************************************/
static bool fn_req_Stagger2DOL_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in,
    const bool& is_manual_ae_available) {
  int32_t bypass_fus = -1;
  IMetadata::getEntry<MINT32>(req_in.app_control_meta,
      MTK_HDR_FEATURE_BYPASS_FUS_MODE, bypass_fus);

  auto force_bypass_fus = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.vhdr.bypassfus", -1);
  if (force_bypass_fus != -1)
    bypass_fus = force_bypass_fus;

  MY_LOGI("bypass_fus:%d force_bypass_fus:%d "
      "is_zsl:%d is_manual_ae_available:%d",
      bypass_fus, force_bypass_fus, req_in.is_zsl, is_manual_ae_available);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS, MTK_FEATURE_VHDR_STATUS_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_MANUAL_AE_AVAILABLE,
      static_cast<int32_t>(is_manual_ae_available));

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL);

  if (!bypass_fus) {
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
        MTK_3A_ISP_FUS_NUM,
        MTK_3A_ISP_FUS_NUM_2);
    IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
        MTK_SENSOR_FEATURE_MODE,
        NSIspTuning::ESensorFeature_stg_2exp_ne_se);
  } else {
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
        MTK_3A_ISP_FUS_NUM,
        MTK_3A_ISP_FUS_NUM_1);
    IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
        MTK_SENSOR_FEATURE_MODE,
        NSIspTuning::ESensorFeature_OFF);
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
        MTK_FEATURE_DOL_FUS,
        MTK_FEATURE_DOL_FUS_DISABLE);
  }

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP);

  return true;
}

static bool fn_req_Stagger3DOL_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in,
    const bool& is_manual_ae_available) {
  MY_LOGI("is_zsl:%d is_manual_ae_available:%d",
      req_in.is_zsl, is_manual_ae_available);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS, MTK_FEATURE_VHDR_STATUS_STAGGER_3EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_MANUAL_AE_AVAILABLE,
      static_cast<int32_t>(is_manual_ae_available));

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_3EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_3);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_OFF);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_DOL_FUS,
      MTK_FEATURE_DOL_FUS_DISABLE);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_3EXP);

  return true;
}

/******************************************************************************
 * Stagger: Streaming
 ******************************************************************************/
static bool fn_req_Stagger2DOL_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  static int bypass_fus = -1;
  if (!req_in.is_prolong) {
    IMetadata::getEntry<MINT32>(req_in.app_control_meta,
        MTK_HDR_FEATURE_BYPASS_FUS_MODE, bypass_fus);
  }
  auto force_bypass_fus = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.vhdr.bypassfus", -1);
  if (force_bypass_fus != -1)
    bypass_fus = force_bypass_fus;

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_HDR_HAL_MODE,
    MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_TARGET_MODE,
    MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
    MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL);

  if (!(bypass_fus > 0)) {
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
        MTK_3A_ISP_FUS_NUM,
        MTK_3A_ISP_FUS_NUM_2);
    IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
        MTK_SENSOR_FEATURE_MODE,
        NSIspTuning::ESensorFeature_stg_2exp_ne_se);
  } else {
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
        MTK_3A_ISP_FUS_NUM,
        MTK_3A_ISP_FUS_NUM_1);
    IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
        MTK_SENSOR_FEATURE_MODE,
        NSIspTuning::ESensorFeature_OFF);
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
        MTK_FEATURE_DOL_FUS,
        MTK_FEATURE_DOL_FUS_DISABLE);
  }

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    MTK_3A_HDR_MODE,
    static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_VHDR_RESULT,
    MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER_2EXP);

  if (debug_ || req_in.is_scenario_changed) {
    MY_LOGI("bypass_fus:%d (force_bypass_fus:%d is_prolong:%d)",
        bypass_fus, force_bypass_fus, req_in.is_prolong);
  }
  return true;
}

static bool fn_req_Stagger3DOL_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  MY_LOGE("streaming do not support Stagger3DOL");
  return false;
}

/******************************************************************************
 * Stagger: Common
 ******************************************************************************/
static bool fn_req_Stagger2DOL(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  static uint8_t manual_ae_counter = 0;
  if (!req_in.is_capture ||
      (req_in.is_capture && !req_in.is_zsl)) {
    if (req_in.is_scenario_changed) {
      manual_ae_counter = 0;
    } else if (manual_ae_counter < SEAMLESS_MANUAL_AE_AVAILABLE_COUNT) {
      ++manual_ae_counter;
    }
  }

  if (req_in.is_capture) {
    return fn_req_Stagger2DOL_Capture(
        sensor_mode_helper, req_out, req_in,
        (manual_ae_counter == 0 ||
            manual_ae_counter == SEAMLESS_MANUAL_AE_AVAILABLE_COUNT));
  } else {
    return fn_req_Stagger2DOL_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

static bool fn_req_Stagger3DOL(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  static uint8_t manual_ae_counter = 0;
  if (!req_in.is_capture ||
      (req_in.is_capture && !req_in.is_zsl)) {
    if (req_in.is_scenario_changed) {
      manual_ae_counter = 0;
    } else if (manual_ae_counter < SEAMLESS_MANUAL_AE_AVAILABLE_COUNT) {
      ++manual_ae_counter;
    }
  }

  if (req_in.is_capture) {
    return fn_req_Stagger3DOL_Capture(
        sensor_mode_helper, req_out, req_in,
        (manual_ae_counter == 0 ||
            manual_ae_counter == SEAMLESS_MANUAL_AE_AVAILABLE_COUNT));
  } else {
    return fn_req_Stagger3DOL_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

static bool fn_config_Stagger(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return false;
  }

  IHalSensor* hal_sensor = hal_sensor_list->createSensor(
      LOG_TAG, 1, const_cast<MUINT32*>(&config_in.sensor_id));
  if (hal_sensor == NULL) {
    MY_LOGE("pHalSensor == NULL!!!");
    return false;
  }

  SensorStaticInfo sensorStaticInfo = {};
  uint32_t sensorDev = hal_sensor_list->querySensorDevIdx(config_in.sensor_id);
  hal_sensor_list->querySensorStaticInfo(sensorDev, &sensorStaticInfo);

  auto is_rcfg1exp = [&](const uint32_t& sensor_mode) -> bool {
    return (!NSCam::SMH::is_vhdr(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo));
  };

  bool found_stagger2dol = false, found_stagger1dol = false;
  bool found_stagger3dol = false;

  uint32_t stagger2dol_backup_sensor_mode = UINT32_MAX;
  uint32_t stagger2dol_fps_pivot = std::numeric_limits<uint32_t>::max();
  for (uint32_t sensor_mode = SENSOR_SCENARIO_ID_MIN;
      sensor_mode < sensorStaticInfo.SensorModeNum; ++sensor_mode) {
    if (!is_no_larger_than_60_fps(sensor_mode, sensorStaticInfo))
      continue;

    if (NSCam::SMH::is_stagger2dol(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo)) {
      // ignore_fps_ is a work around for
      // the case which a non-target-fps mode is required
      // instead of a target-fps mode.
      if (is_target_fps(sensor_mode, sensorStaticInfo, config_in.req_fps) ||
          ignore_fps_) {
        ScenarioInfo scenario_info;
        scenario_info.sensor_id = config_in.sensor_id;
        scenario_info.scenario = kStagger2DOL;
        scenario_info.sensor_mode = sensor_mode;
        scenario_info.ops = fn_req_Stagger2DOL;
        scenario_info.ops_name = "fn_req_Stagger2DOL";

        auto ret = sensor_mode_helper->addScenario(scenario_info);
        if (!ret) {
          MY_LOGE("addScenario for kStagger2DOL fail!!!");
          return false;
        }
        found_stagger2dol = true;
      } else {
        uint32_t fps_diff =
            std::abs(static_cast<int32_t>(config_in.req_fps * 10 -
                sensorStaticInfo.mode_stats[sensor_mode].fps));
        if (fps_diff < stagger2dol_fps_pivot) {
          stagger2dol_backup_sensor_mode = sensor_mode;
          stagger2dol_fps_pivot = fps_diff;
        }
      }
    } else if (is_rcfg1exp(sensor_mode)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kRcfg1Exp;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_Rcfg1Exp;
      scenario_info.ops_name = "fn_req_Rcfg1Exp";

      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for kRcfg1Exp fail!!!");
        return false;
      }
      found_stagger1dol = true;
    } else if (NSCam::SMH::is_stagger3dol(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo) &&
        is_target_fps(sensor_mode, sensorStaticInfo, config_in.req_fps)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kStagger3DOL;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_Stagger3DOL;
      scenario_info.ops_name = "fn_req_Stagger3DOL";

      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for kStagger2DOL fail!!!");
        return false;
      }
      found_stagger3dol = true;
    }
  }

  // bakcup_sensor_mode is used if its capability of DOL is meet
  // while fail to reach some other targets.
  if (!found_stagger2dol && (stagger2dol_backup_sensor_mode != UINT32_MAX)) {
    ScenarioInfo scenario_info;
    scenario_info.sensor_id = config_in.sensor_id;
    scenario_info.scenario = kStagger2DOL;
    scenario_info.sensor_mode = stagger2dol_backup_sensor_mode;
    scenario_info.ops = fn_req_Stagger2DOL;
    scenario_info.ops_name = "fn_req_Stagger2DOL";

    auto ret = sensor_mode_helper->addScenario(scenario_info);
    if (!ret) {
      MY_LOGE("addScenario for kStagger2DOL fail!!!");
      return false;
    }
    found_stagger2dol = true;
  }

  hal_sensor->destroyInstance(LOG_TAG);

  if (!(found_stagger2dol || found_stagger3dol) || !found_stagger1dol) {
    MY_LOGE("can not find support sensor mode, "
        "found_stagger3dol:%d found_stagger2dol:%d found_stagger1dol:%d!!!",
        found_stagger3dol, found_stagger2dol, found_stagger1dol);
    return false;
  }

  return true;
}

REGISTER_TO_SENSOR_MODE_HELPER(kStaggerMask, fn_config_Stagger);

/******************************************************************************
 * MStream: Capture
 ******************************************************************************/
static bool fn_req_MStream60FPS_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  MY_LOGI("is_zsl:%d", req_in.is_zsl);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS, MTK_FEATURE_VHDR_STATUS_MSTREAM_60FPS);

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_2);
  int64_t sensorFeatureMode =
      NSIspTuning::ESensorFeature_ms_2exp_se_ne;
  if (req_in.static_meta) {
    IMetadata::IEntry vhdrExpOrderEntry =
      req_in.static_meta->entryFor(MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER);
    MINT32 firstExp = MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE;
    if (!vhdrExpOrderEntry.isEmpty()) {
      firstExp =
          vhdrExpOrderEntry.itemAt(0, Type2Type<MINT32>());
    }
    if (firstExp == MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL) {
      sensorFeatureMode =
        NSIspTuning::ESensorFeature_ms_2exp_ne_se;
    }
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      firstExp);
  }
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    sensorFeatureMode);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW);

  const IMetadata::IEntry& entry =
      req_in.app_control_meta->entryFor(MTK_CONTROL_AE_TARGET_FPS_RANGE);
  MINT32 min_fps = 0;
  MINT32 max_fps = 0;
  MINT32 exp_num = 2;
  if (entry.isEmpty()) {
    MY_LOGW("no MTK_CONTROL_AE_TARGET_FPS_RANGE");
  } else {
    min_fps = entry.itemAt(0, Type2Type<MINT32>());
    max_fps = entry.itemAt(1, Type2Type<MINT32>());
  }

  IMetadata::IEntry sensor_fps(MTK_3A_AE_SENSOR_FPS_RANGE);
  sensor_fps.push_back(min_fps * exp_num, NSCam::Type2Type<MINT32>());
  sensor_fps.push_back(max_fps * exp_num, NSCam::Type2Type<MINT32>());
  req_out->additional_hal_meta->update(MTK_3A_AE_SENSOR_FPS_RANGE, sensor_fps);

  return true;
}

static bool fn_req_MStream30FPS_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  MY_LOGI("is_zsl:%d", req_in.is_zsl);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS, MTK_FEATURE_VHDR_STATUS_MSTREAM_30FPS);

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR_RTO1X);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_1);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_rcfg_1exp_ne);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  const IMetadata::IEntry& entry =
      req_in.app_control_meta->entryFor(MTK_CONTROL_AE_TARGET_FPS_RANGE);
  MINT32 min_fps = 0;
  MINT32 max_fps = 0;
  MINT32 exp_num = 1;
  if (entry.isEmpty()) {
    MY_LOGW("no MTK_CONTROL_AE_TARGET_FPS_RANGE");
  } else {
    min_fps = entry.itemAt(0, Type2Type<MINT32>());
    max_fps = entry.itemAt(1, Type2Type<MINT32>());
  }

  IMetadata::IEntry sensor_fps(MTK_3A_AE_SENSOR_FPS_RANGE);
  sensor_fps.push_back(min_fps * exp_num, NSCam::Type2Type<MINT32>());
  sensor_fps.push_back(max_fps * exp_num, NSCam::Type2Type<MINT32>());
  req_out->additional_hal_meta->update(MTK_3A_AE_SENSOR_FPS_RANGE, sensor_fps);

  return true;
}

/******************************************************************************
 * MStream: Streaming
 ******************************************************************************/
static bool fn_req_MStream60FPS_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_HDR_HAL_MODE,
    MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_TARGET_MODE,
    MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_ISP_FUS_NUM,
    MTK_3A_ISP_FUS_NUM_2);
  int64_t sensorFeatureMode =
      NSIspTuning::ESensorFeature_ms_2exp_se_ne;
  if (req_in.static_meta) {
    IMetadata::IEntry vhdrExpOrderEntry =
      req_in.static_meta->entryFor(MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER);
    MINT32 firstExp = MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE;
    if (!vhdrExpOrderEntry.isEmpty()) {
      firstExp =
          vhdrExpOrderEntry.itemAt(0, Type2Type<MINT32>());
    }
    if (firstExp == MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL) {
      sensorFeatureMode =
        NSIspTuning::ESensorFeature_ms_2exp_ne_se;
    }
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      firstExp);
  }
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    sensorFeatureMode);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
    MTK_STAGGER_VALID_EXPOSURE_2);

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    MTK_3A_HDR_MODE,
    static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_VHDR_RESULT,
    MTK_HDR_FEATURE_HDR_HAL_MODE_MSTREAM_CAPTURE_PREVIEW);

  const IMetadata::IEntry& entry =
    req_in.app_control_meta->entryFor(MTK_CONTROL_AE_TARGET_FPS_RANGE);
  MINT32 minFps = 0;
  MINT32 maxFps = 0;
  MINT32 numExp = 2;
  if (entry.isEmpty()) {
    MY_LOGW("no MTK_CONTROL_AE_TARGET_FPS_RANGE");
  } else {
    minFps = entry.itemAt(0, Type2Type<MINT32>());
    maxFps = entry.itemAt(1, Type2Type<MINT32>());
  }

  IMetadata::IEntry sensorFps(MTK_3A_AE_SENSOR_FPS_RANGE);
  sensorFps.push_back(minFps * numExp, NSCam::Type2Type<MINT32>());
  sensorFps.push_back(maxFps * numExp, NSCam::Type2Type<MINT32>());
  req_out->additional_hal_meta->update(MTK_3A_AE_SENSOR_FPS_RANGE, sensorFps);

  if (debug_ || req_in.is_scenario_changed) {
    MY_LOGI("fn_req_MStream60FPS");
  }

  return true;
}

static bool fn_req_MStream30FPS_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_HDR_HAL_MODE,
    MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_TARGET_MODE,
    MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR_RTO1X);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_ISP_FUS_NUM,
    MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    NSIspTuning::ESensorFeature_rcfg_1exp_ne);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
    MTK_STAGGER_VALID_EXPOSURE_1);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    MTK_3A_HDR_MODE,
    static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_VHDR_RESULT,
    MTK_HDR_FEATURE_HDR_HAL_MODE_OFF);

  const IMetadata::IEntry& entry =
    req_in.app_control_meta->entryFor(MTK_CONTROL_AE_TARGET_FPS_RANGE);
  MINT32 minFps = 0;
  MINT32 maxFps = 0;
  MINT32 numExp = 1;
  if (entry.isEmpty()) {
    MY_LOGW("no MTK_CONTROL_AE_TARGET_FPS_RANGE");
  } else {
    minFps = entry.itemAt(0, Type2Type<MINT32>());
    maxFps = entry.itemAt(1, Type2Type<MINT32>());
  }

  IMetadata::IEntry sensorFps(MTK_3A_AE_SENSOR_FPS_RANGE);
  sensorFps.push_back(minFps * numExp, NSCam::Type2Type<MINT32>());
  sensorFps.push_back(maxFps * numExp, NSCam::Type2Type<MINT32>());
  req_out->additional_hal_meta->update(MTK_3A_AE_SENSOR_FPS_RANGE, sensorFps);

  if (debug_ || req_in.is_scenario_changed) {
    MY_LOGI("fn_req_MStream30FPS");
  }
  return true;
}

/******************************************************************************
 * MStream: Common
 ******************************************************************************/
static bool fn_req_MStream60FPS(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  if (req_in.is_capture) {
    return fn_req_MStream60FPS_Capture(sensor_mode_helper, req_out, req_in);
  } else {
    return fn_req_MStream60FPS_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

static bool fn_req_MStream30FPS(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  if (req_in.is_capture) {
    return fn_req_MStream30FPS_Capture(sensor_mode_helper, req_out, req_in);
  } else {
    return fn_req_MStream30FPS_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

static bool fn_config_MStream(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  {
    ScenarioInfo scenario_info;
    scenario_info.sensor_id = config_in.sensor_id;
    scenario_info.scenario = kMStream60FPS;
    scenario_info.sensor_mode = config_in.sensor_mode;
    scenario_info.ops = fn_req_MStream60FPS;
    scenario_info.ops_name = "fn_req_MStream60FPS";

    auto ret = sensor_mode_helper->addScenario(scenario_info);
    if (!ret) {
      MY_LOGE("addScenario for kMStream60FPS fail!!!");
      return false;
    }
  }
  {
    ScenarioInfo scenario_info;
    scenario_info.sensor_id = config_in.sensor_id;
    scenario_info.scenario = kMStream30FPS;
    scenario_info.sensor_mode = config_in.sensor_mode;
    scenario_info.ops = fn_req_MStream30FPS;
    scenario_info.ops_name = "fn_req_MStream30FPS";

    auto ret = sensor_mode_helper->addScenario(scenario_info);
    if (!ret) {
      MY_LOGE("addScenario for kMStream30FPS fail!!!");
      return false;
    }
  }

  return true;
}

REGISTER_TO_SENSOR_MODE_HELPER(kMStreamMask, fn_config_MStream);

/******************************************************************************
 * DCG: Capture
 ******************************************************************************/
static bool fn_req_DCG14_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in,
    const bool& is_manual_ae_available) {
  MY_LOGI("is_zsl:%d is_manual_ae_available:%d",
      req_in.is_zsl, is_manual_ae_available);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS, MTK_FEATURE_VHDR_STATUS_DCG_14BIT);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_MANUAL_AE_AVAILABLE,
      static_cast<int32_t>(is_manual_ae_available));

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_dcg_2exp_dcg14);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT);

  return true;
}

static bool fn_req_DCG12_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in,
    const bool& is_manual_ae_available) {
  MY_LOGI("is_zsl:%d is_manual_ae_available:%d",
      req_in.is_zsl, is_manual_ae_available);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS, MTK_FEATURE_VHDR_STATUS_DCG_12BIT);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_MANUAL_AE_AVAILABLE,
      static_cast<int32_t>(is_manual_ae_available));

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_dcg_2exp_dcg12);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT);

  return true;
}

/******************************************************************************
 * DCG: Streaming
 ******************************************************************************/
static bool fn_req_DCG14_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_HDR_HAL_MODE,
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_TARGET_MODE,
    MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_ISP_FUS_NUM,
    MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    NSIspTuning::ESensorFeature_dcg_2exp_dcg14);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
    MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    MTK_3A_HDR_MODE,
    static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_VHDR_RESULT,
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_14BIT);

  if (debug_ || req_in.is_scenario_changed) {
    MY_LOGI("fn_req_DCG14");
  }

  return true;
}

static bool fn_req_DCG12_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_HDR_HAL_MODE,
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_TARGET_MODE,
    MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_ISP_FUS_NUM,
    MTK_3A_ISP_FUS_NUM_1);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    NSIspTuning::ESensorFeature_dcg_2exp_dcg12);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
    MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    MTK_3A_HDR_MODE,
    static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_VHDR_RESULT,
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_SENSOR_MERGE_12BIT);

  if (debug_ || req_in.is_scenario_changed) {
    MY_LOGI("fn_req_DCG12");
  }

  return true;
}

/******************************************************************************
 * DCG: Common
 ******************************************************************************/
static bool fn_req_DCG14(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  static uint8_t manual_ae_counter = 0;
  if (!req_in.is_capture ||
      (req_in.is_capture && !req_in.is_zsl)) {
    if (req_in.is_scenario_changed) {
      manual_ae_counter = 0;
    } else if (manual_ae_counter < SEAMLESS_MANUAL_AE_AVAILABLE_COUNT) {
      ++manual_ae_counter;
    }
  }

  if (req_in.is_capture) {
    return fn_req_DCG14_Capture(
        sensor_mode_helper, req_out, req_in,
        (manual_ae_counter == 0 ||
            manual_ae_counter == SEAMLESS_MANUAL_AE_AVAILABLE_COUNT));
  } else {
    return fn_req_DCG14_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

static bool fn_req_DCG12(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  static uint8_t manual_ae_counter = 0;
  if (!req_in.is_capture ||
      (req_in.is_capture && !req_in.is_zsl)) {
    if (req_in.is_scenario_changed) {
      manual_ae_counter = 0;
    } else if (manual_ae_counter < SEAMLESS_MANUAL_AE_AVAILABLE_COUNT) {
      ++manual_ae_counter;
    }
  }

  if (req_in.is_capture) {
    return fn_req_DCG12_Capture(
        sensor_mode_helper, req_out, req_in,
        (manual_ae_counter == 0 ||
            manual_ae_counter == SEAMLESS_MANUAL_AE_AVAILABLE_COUNT));
  } else {
    return fn_req_DCG12_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

static bool fn_config_DCG(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return false;
  }

  IHalSensor* hal_sensor = hal_sensor_list->createSensor(
      LOG_TAG, 1, const_cast<MUINT32*>(&config_in.sensor_id));
  if (hal_sensor == NULL) {
    MY_LOGE("pHalSensor == NULL!!!");
    return false;
  }

  SensorStaticInfo sensorStaticInfo = {};
  uint32_t sensorDev = hal_sensor_list->querySensorDevIdx(config_in.sensor_id);
  hal_sensor_list->querySensorStaticInfo(sensorDev, &sensorStaticInfo);

  auto is_rcfg1exp = [&](const uint32_t& sensor_mode) -> bool {
    return (!NSCam::SMH::is_vhdr(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo));
  };

  for (uint32_t sensor_mode = SENSOR_SCENARIO_ID_MIN;
      sensor_mode < sensorStaticInfo.SensorModeNum; ++sensor_mode) {
    if (!is_no_larger_than_60_fps(sensor_mode, sensorStaticInfo))
      continue;

    if (NSCam::SMH::is_dcg12(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo) &&
        is_target_fps(sensor_mode, sensorStaticInfo, config_in.req_fps)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kDCG12bit;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_DCG12;
      scenario_info.ops_name = "fn_req_DCG12";

      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for kDCG12bit fail!!!");
        return false;
      }
    } else if (NSCam::SMH::is_dcg14(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo) &&
        is_target_fps(sensor_mode, sensorStaticInfo, config_in.req_fps)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kDCG14bit;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_DCG14;
      scenario_info.ops_name = "fn_req_DCG14";

      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for kDCG14bit fail!!!");
        return false;
      }
    } else if (is_rcfg1exp(sensor_mode)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kRcfg1Exp;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_Rcfg1Exp;
      scenario_info.ops_name = "fn_req_Rcfg1Exp";

      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for kRcfg1Exp fail!!!");
        return false;
      }
    }
  }

  hal_sensor->destroyInstance(LOG_TAG);

  return true;
}

REGISTER_TO_SENSOR_MODE_HELPER(kDCGMask, fn_config_DCG);

/******************************************************************************
 * LBMF: Capture
 ******************************************************************************/
static bool fn_req_LBMF2EXP_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in,
    const bool& is_manual_ae_available) {
  MY_LOGI("is_zsl:%d is_manual_ae_available:%d",
      req_in.is_zsl, is_manual_ae_available);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS, MTK_FEATURE_VHDR_STATUS_LBMF_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_MANUAL_AE_AVAILABLE,
      static_cast<int32_t>(is_manual_ae_available));

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_2);
  int64_t sensorFeatureMode =
      NSIspTuning::ESensorFeature_lbmf_2exp_se_ne;
  if (req_in.static_meta) {
    IMetadata::IEntry vhdrExpOrderEntry =
      req_in.static_meta->entryFor(MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER);
    MINT32 firstExp = MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE;
    if (!vhdrExpOrderEntry.isEmpty()) {
      firstExp =
          vhdrExpOrderEntry.itemAt(0, Type2Type<MINT32>());
    }
    if (firstExp == MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL) {
      sensorFeatureMode =
        NSIspTuning::ESensorFeature_lbmf_2exp_ne_se;
    }
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      firstExp);
  }
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    sensorFeatureMode);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP);

  return true;
}

/******************************************************************************
 * LBMF: Streaming
 ******************************************************************************/
static bool fn_req_LBMF2EXP_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_HDR_HAL_MODE,
    MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_TARGET_MODE,
    MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_ISP_FUS_NUM,
    MTK_3A_ISP_FUS_NUM_2);
  int64_t sensorFeatureMode =
      NSIspTuning::ESensorFeature_lbmf_2exp_se_ne;
  if (req_in.static_meta) {
    IMetadata::IEntry vhdrExpOrderEntry =
      req_in.static_meta->entryFor(MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER);
    MINT32 firstExp = MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE;
    if (!vhdrExpOrderEntry.isEmpty()) {
      firstExp =
          vhdrExpOrderEntry.itemAt(0, Type2Type<MINT32>());
    }
    if (firstExp == MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NORMAL) {
      sensorFeatureMode =
        NSIspTuning::ESensorFeature_lbmf_2exp_ne_se;
    }
    IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      firstExp);
  }
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    sensorFeatureMode);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
    MTK_STAGGER_VALID_EXPOSURE_2);

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    MTK_3A_HDR_MODE,
    static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_VHDR_RESULT,
    MTK_HDR_FEATURE_HDR_HAL_MODE_LBMF_2EXP);

  if (debug_ || req_in.is_scenario_changed) {
    MY_LOGI("fn_req_LBMF2EXP");
  }

  return true;
}

/******************************************************************************
 * LBMF: Common
 ******************************************************************************/
static bool fn_req_LBMF2EXP(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  static uint8_t manual_ae_counter = 0;
  if (!req_in.is_capture ||
      (req_in.is_capture && !req_in.is_zsl)) {
    if (req_in.is_scenario_changed) {
      manual_ae_counter = 0;
    } else if (manual_ae_counter < SEAMLESS_MANUAL_AE_AVAILABLE_COUNT) {
      ++manual_ae_counter;
    }
  }

  if (req_in.is_capture) {
    return fn_req_LBMF2EXP_Capture(
        sensor_mode_helper, req_out, req_in,
        (manual_ae_counter == 0 ||
            manual_ae_counter == SEAMLESS_MANUAL_AE_AVAILABLE_COUNT));
  } else {
    return fn_req_LBMF2EXP_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

static bool fn_config_LBMF(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return false;
  }

  IHalSensor* hal_sensor = hal_sensor_list->createSensor(
      LOG_TAG, 1, const_cast<MUINT32*>(&config_in.sensor_id));
  if (hal_sensor == NULL) {
    MY_LOGE("pHalSensor == NULL!!!");
    return false;
  }

  SensorStaticInfo sensorStaticInfo = {};
  uint32_t sensorDev = hal_sensor_list->querySensorDevIdx(config_in.sensor_id);
  hal_sensor_list->querySensorStaticInfo(sensorDev, &sensorStaticInfo);

  auto is_rcfg1exp = [&](const uint32_t& sensor_mode) -> bool {
    return (!NSCam::SMH::is_vhdr(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo));
  };

  for (uint32_t sensor_mode = SENSOR_SCENARIO_ID_MIN;
      sensor_mode < sensorStaticInfo.SensorModeNum; ++sensor_mode) {
    if (!is_no_larger_than_60_fps(sensor_mode, sensorStaticInfo))
      continue;

    // TODO(MTK): refine this
    // remove is_target_fps check for LBMF 2Exp
    // as a work around for the constraint of sensor porting
    if (NSCam::SMH::is_lbmf2exp(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kLBMF2EXP;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_LBMF2EXP;
      scenario_info.ops_name = "fn_req_LBMF2EXP";

      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for kLBMF2EXP fail!!!");
        return false;
      }
    } else if (is_rcfg1exp(sensor_mode)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kRcfg1Exp;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_Rcfg1Exp;
      scenario_info.ops_name = "fn_req_Rcfg1Exp";

      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for kRcfg1Exp fail!!!");
        return false;
      }
    }
  }

  hal_sensor->destroyInstance(LOG_TAG);

  return true;
}

REGISTER_TO_SENSOR_MODE_HELPER(kLBMFMask, fn_config_LBMF);

/******************************************************************************
 * DcgAp: Capture
 ******************************************************************************/
static bool fn_req_DcgAp2EXP_Capture(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in,
    const bool& is_manual_ae_available) {
  MY_LOGI("is_zsl:%d is_manual_ae_available:%d",
      req_in.is_zsl, is_manual_ae_available);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_FEATURE_VHDR_STATUS, MTK_FEATURE_VHDR_STATUS_DCG_AP_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_MANUAL_AE_AVAILABLE,
      static_cast<int32_t>(is_manual_ae_available));

  if (req_in.is_zsl)
    return true;

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_3A_HDR_MODE,
      static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_HDR_HAL_MODE,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_TARGET_MODE,
      MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
      MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_3A_ISP_FUS_NUM,
      MTK_3A_ISP_FUS_NUM_2);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
      MTK_SENSOR_FEATURE_MODE,
      NSIspTuning::ESensorFeature_dcg_2exp_hcg_lcg);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FEATURE_VHDR_RESULT,
      MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP);

  return true;
}

/******************************************************************************
 * DcgAp: Streaming
 ******************************************************************************/
static bool fn_req_DcgAp2EXP_Streaming(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {

  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_HDR_HAL_MODE,
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_TARGET_MODE,
    MTK_3A_FEATURE_AE_TARGET_MODE_STAGGER_2EXP);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_ISP_FUS_NUM,
    MTK_3A_ISP_FUS_NUM_2);
  IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
    MTK_SENSOR_FEATURE_MODE,
    NSIspTuning::ESensorFeature_dcg_2exp_hcg_lcg);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_3A_FEATURE_AE_VALID_EXPOSURE_NUM,
    MTK_STAGGER_VALID_EXPOSURE_2);
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
      MTK_HDR_FIRST_EXPOSURE_ORDER,
      MTK_HDR_FEATURE_VHDR_EXPOSURE_ORDER_NONE);

  IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
    MTK_3A_HDR_MODE,
    static_cast<MUINT8>(HDRMode::VIDEO_ON));
  IMetadata::setEntry<MINT32>(req_out->additional_hal_meta,
    MTK_HDR_FEATURE_VHDR_RESULT,
    MTK_HDR_FEATURE_HDR_HAL_MODE_DCG_AP_MERGE_2EXP);

  if (debug_ || req_in.is_scenario_changed) {
    MY_LOGI("fn_req_DcgAp2EXP");
  }

  return true;
}

/******************************************************************************
 * DcgAp: Common
 ******************************************************************************/
static bool fn_req_DcgAp2EXP(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  static uint8_t manual_ae_counter = 0;
  if (!req_in.is_capture ||
      (req_in.is_capture && !req_in.is_zsl)) {
    if (req_in.is_scenario_changed) {
      manual_ae_counter = 0;
    } else if (manual_ae_counter < SEAMLESS_MANUAL_AE_AVAILABLE_COUNT) {
      ++manual_ae_counter;
    }
  }

  if (req_in.is_capture) {
    return fn_req_DcgAp2EXP_Capture(
        sensor_mode_helper, req_out, req_in,
        (manual_ae_counter == 0 ||
            manual_ae_counter == SEAMLESS_MANUAL_AE_AVAILABLE_COUNT));
  } else {
    return fn_req_DcgAp2EXP_Streaming(sensor_mode_helper, req_out, req_in);
  }
}

static bool fn_config_DcgAp(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
  if (hal_sensor_list == NULL) {
    MY_LOGE("hal_sensor_list == NULL!!!");
    return false;
  }

  IHalSensor* hal_sensor = hal_sensor_list->createSensor(
      LOG_TAG, 1, const_cast<MUINT32*>(&config_in.sensor_id));
  if (hal_sensor == NULL) {
    MY_LOGE("pHalSensor == NULL!!!");
    return false;
  }

  SensorStaticInfo sensorStaticInfo = {};
  uint32_t sensorDev = hal_sensor_list->querySensorDevIdx(config_in.sensor_id);
  hal_sensor_list->querySensorStaticInfo(sensorDev, &sensorStaticInfo);

  auto is_rcfg1exp = [&](const uint32_t& sensor_mode) -> bool {
    return (!NSCam::SMH::is_vhdr(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo));
  };

  // find target dcgap2exp mode first
  uint32_t dcgap2exp_sensor_mode = UINT32_MAX;
  for (uint32_t sensor_mode = SENSOR_SCENARIO_ID_MIN;
      sensor_mode < sensorStaticInfo.SensorModeNum; ++sensor_mode) {
    if (!is_no_larger_than_60_fps(sensor_mode, sensorStaticInfo))
      continue;

    if (NSCam::SMH::is_dcgap2exp(
        config_in.sensor_id, sensor_mode, &sensorStaticInfo) &&
        is_target_fps(sensor_mode, sensorStaticInfo, config_in.req_fps)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.scenario = kDcgAp2EXP;
      scenario_info.sensor_mode = sensor_mode;
      scenario_info.ops = fn_req_DcgAp2EXP;
      scenario_info.ops_name = "fn_req_DcgAp2EXP";

      auto ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for kDcgAp2EXP fail!!!");
        return false;
      }
      dcgap2exp_sensor_mode = sensor_mode;
    }
  }
  // add all 1exp mode if not 60fps
  if (config_in.req_fps != 60) {
    for (uint32_t sensor_mode = SENSOR_SCENARIO_ID_MIN;
      sensor_mode < sensorStaticInfo.SensorModeNum; ++sensor_mode) {
      if (!is_no_larger_than_60_fps(sensor_mode, sensorStaticInfo))
        continue;
      if (is_rcfg1exp(sensor_mode)) {
        ScenarioInfo scenario_info;
        scenario_info.sensor_id = config_in.sensor_id;
        scenario_info.scenario = kRcfg1Exp;
        scenario_info.sensor_mode = sensor_mode;
        scenario_info.ops = fn_req_Rcfg1Exp;
        scenario_info.ops_name = "fn_req_Rcfg1Exp";

        auto ret = sensor_mode_helper->addScenario(scenario_info);
        if (!ret) {
          MY_LOGE("addScenario for kRcfg1Exp fail!!!");
          return false;
        }
      }
    }
  // only add seamless group for 60fps
  } else if (dcgap2exp_sensor_mode != 0xff) {
    std::vector<uint32_t> ssgroup;
    hal_sensor->sendCommand(
        hal_sensor_list->querySensorDevIdx(config_in.sensor_id),
        SENSOR_CMD_GET_SEAMLESS_SCENARIOS,
        (MUINTPTR)&dcgap2exp_sensor_mode,
        (MUINTPTR)&ssgroup, 0);
    for (const auto mode : ssgroup) {
      if (mode != 0xff && is_rcfg1exp(mode)) {
        ScenarioInfo scenario_info;
        scenario_info.sensor_id = config_in.sensor_id;
        scenario_info.scenario = kRcfg1Exp;
        scenario_info.sensor_mode = mode;
        scenario_info.ops = fn_req_Rcfg1Exp;
        scenario_info.ops_name = "fn_req_Rcfg1Exp";

        auto ret = sensor_mode_helper->addScenario(scenario_info);
        if (!ret) {
          MY_LOGE("addScenario for kRcfg1Exp fail!!!");
          return false;
        }
      }
    }
  }

  hal_sensor->destroyInstance(LOG_TAG);

  return true;
}

REGISTER_TO_SENSOR_MODE_HELPER(kDcgApMask, fn_config_DcgAp);

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace SMH
};  // namespace NSCam
