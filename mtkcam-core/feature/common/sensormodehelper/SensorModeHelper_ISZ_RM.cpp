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
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <algorithm>

// mtkcam global header file
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/custom/feature/sensormodehelper/ISensorModeHelper_Custom.h"
#include "mtkcam-interfaces/feature/sensormodehelper/ISensorModeHelper_Feature.h"
#include "mtkcam-interfaces/feature/sensormodehelper/SensorModeHelper_Utils.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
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
using NSCam::utility::ICamsysSensorInfoHelper;
using NSCam::utility::SeamlessSceneParams;
using ScenarioInfo =
    NSCam::SMH::ISensorModeHelper_FeatureRegistry::ScenarioInfo;
using NSCam::camsys::camcoordinator::Bin;

namespace NSCam {
namespace SMH {
/******************************************************************************
 *
 ******************************************************************************/
static int32_t seamlessDebugLog_ =
               NSCam::Utils::Properties::property_get_int32(
                                   "vendor.debug.camera.seamless.debuglog", 0);
/******************************************************************************
 * Return the seamless sensor mode
 ******************************************************************************/
static int32_t fn_req_sensor_mode_chooser(uint32_t mSensorId,
                                          bool bCropMode,
                                          bool bFullMode,
                                          bool b4cellMode) {
  std::shared_ptr<ICamsysSensorInfoHelper> pCamsysSensorInfoHelper =
        ICamsysSensorInfoHelper::getInstance();
  if (!pCamsysSensorInfoHelper) {
    MY_LOGE("[Seamless]: Bad pCamsysSensorInfoHelper");
  }
  SeamlessSceneParams params;
  std::vector<uint32_t> seamlessSceneList;
  bool hasVideoConsumer = false;
  auto bSeamlessScenario =
        pCamsysSensorInfoHelper->getSeamlessSwitchScenarios(
        mSensorId,
        seamlessSceneList,
        params,
        hasVideoConsumer);
  int32_t ret = -1;
  if (bCropMode && !b4cellMode) {
    ret = params.cropScene;
  } else if (bCropMode && b4cellMode) {
    ret = params.cropScene_4cell;
  } else if (bFullMode && !b4cellMode) {
    ret = params.fullScene;
  } else if (bFullMode && b4cellMode) {
    ret = params.fullScene_4cell;
  } else {
    MY_LOGE("[Seamless]: Can't find the sensor mode");
  }
  return ret;
}
/******************************************************************************
 * Request for Ncell
 ******************************************************************************/
static bool fn_req_NCell(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  bool bIsFull =
    (req_in.scenario & kFullMode) ? true : false;
  bool bIsCrop =
    (req_in.scenario & kCropMode) ? true : false;
  if (bIsFull) {
    Bin bin = Bin::CBN_2X2_ON;
    if (req_in.scenario & k4CellPattern) {
      bin = Bin::CBN_2X2_ON;
    } else if (req_in.scenario & k9CellPattern) {
      bin = Bin::CBN_3X3_ON;
    } else if (req_in.scenario & k16CellPattern) {
      bin = Bin::CBN_4X4_ON;
    }
    req_out->bin_type = bin;
    // update 4cell sensor feature mode for different tuning
    IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
      MTK_SENSOR_FEATURE_MODE, NSIspTuning::ESensorFeature_1exp_4cell_full);
  }
  if (bIsCrop) {
    IMetadata::setEntry<MUINT8>(req_out->additional_hal_meta,
      MTK_HAL_REQUEST_ISP_REMOSAIC_MODE,
      static_cast<MUINT8>(MTK_ISPRM_MODE_P1_APPLY));
    // update 4cell sensor feature mode for different tuning
    IMetadata::setEntry<MINT64>(req_out->additional_hal_meta,
      MTK_SENSOR_FEATURE_MODE, NSIspTuning::ESensorFeature_1exp_4cell_crop);
  }

  return true;
}
/******************************************************************************
 * Request for crop mode
 ******************************************************************************/
static bool fn_req_CropMode(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {

  return true;
}
/******************************************************************************
 * Request for full mode
 ******************************************************************************/
static bool fn_req_FullMode(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ReqOut* req_out,
    const ReqIn& req_in) {
  bool bIsNCell =
    (req_in.scenario & kNCellMask) ? true : false;
  MY_LOGD("is ncell type %d", bIsNCell);
  if (!bIsNCell) {
    req_out->bin_type = NSCam::camsys::camcoordinator::Bin::BIN_ON;
  }
  return true;
}
/******************************************************************************
 * Config for full mode
 ******************************************************************************/
static bool fn_config_FullMode(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  auto pSensorList = IHalSensorList::get();
  if (pSensorList == nullptr) {
    MY_LOGE("pSensorList == NULL");
    return false;
  }
  int32_t sensorId = config_in.sensor_id;
  NSCam::SensorStaticInfo sensorStaticInfo;
  pSensorList->searchSensors();
  uint32_t sensorDev = pSensorList->querySensorDevIdx(sensorId);
  pSensorList->querySensorStaticInfo(sensorDev, &sensorStaticInfo);
  // loop to find all full sensor modes
  for (int32_t scene = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
       scene < sensorStaticInfo.SensorModeNum; scene++) {
    if (NSCam::SMH::is_full(sensorId, scene, &sensorStaticInfo)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.sensor_mode = scene;
      scenario_info.ops = fn_req_FullMode;
      scenario_info.ops_name = "fn_req_FullMode";
      scenario_info.scenario = kFullMode;

      bool ret = true;
      ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for fn_config_FullMode(%d) fail!!!", scene);
      }
      if (NSCam::SMH::is_ncell(sensorId, scene, &sensorStaticInfo)) {
        scenario_info.ops = fn_req_NCell;
        scenario_info.ops_name = "fn_req_NCell";
        scenario_info.scenario =
          static_cast<Scenario>(kFullMode |
            NSCam::SMH::get_cell_type(sensorId, scene, &sensorStaticInfo));
        ret = sensor_mode_helper->addScenario(scenario_info);
        if (!ret) {
          MY_LOGE("addScenario for fn_config_NCellFullMode(%d) fail!!!", scene);
        }
      }
    }
  }
  return true;
}
REGISTER_TO_SENSOR_MODE_HELPER(kFullMode, fn_config_FullMode);
/******************************************************************************
 * Config for crop mode
 ******************************************************************************/
static bool fn_config_CropMode(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  auto pSensorList = IHalSensorList::get();
  if (pSensorList == nullptr) {
    MY_LOGE("pSensorList == NULL");
    return false;
  }
  int32_t sensorId = config_in.sensor_id;
  NSCam::SensorStaticInfo sensorStaticInfo;
  pSensorList->searchSensors();
  uint32_t sensorDev = pSensorList->querySensorDevIdx(sensorId);
  pSensorList->querySensorStaticInfo(sensorDev, &sensorStaticInfo);
  // loop to find all cropped sensor modes
  for (int32_t scene = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
       scene < sensorStaticInfo.SensorModeNum; scene++) {
    if (NSCam::SMH::is_crop(sensorId, scene, &sensorStaticInfo)) {
      ScenarioInfo scenario_info;
      scenario_info.sensor_id = config_in.sensor_id;
      scenario_info.sensor_mode = scene;
      // scenario_info.ops = fn_req_CropMode;
      scenario_info.scenario = kCropMode;

      bool ret = true;
      ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for fn_config_CropMode(%d) fail!!!", scene);
      }
      if (NSCam::SMH::is_ncell(sensorId, scene, &sensorStaticInfo)) {
        scenario_info.ops = fn_req_NCell;
        scenario_info.ops_name = "fn_req_NCell";
        scenario_info.scenario =
          static_cast<Scenario>(kCropMode |
            NSCam::SMH::get_cell_type(sensorId, scene, &sensorStaticInfo));
        ret = sensor_mode_helper->addScenario(scenario_info);
        if (!ret) {
          MY_LOGE("addScenario for fn_config_NCellCropMode(%d) fail!!!", scene);
        }
      }
    }
  }
  return true;
}
REGISTER_TO_SENSOR_MODE_HELPER(kCropMode, fn_config_CropMode);
/******************************************************************************
 * Config for 2M mode
 ******************************************************************************/
static bool fn_config_BinMode2M(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  auto pSensorList = IHalSensorList::get();
  if (pSensorList == nullptr) {
    MY_LOGE("pSensorList == NULL");
    return false;
  }
  int32_t sensorId = config_in.sensor_id;
  NSCam::SensorStaticInfo sensorStaticInfo;
  pSensorList->searchSensors();
  uint32_t sensorDev = pSensorList->querySensorDevIdx(sensorId);
  pSensorList->querySensorStaticInfo(sensorDev, &sensorStaticInfo);
  // loop to find all full sensor modes
  ScenarioInfo scenario_info;
  scenario_info.sensor_id = config_in.sensor_id;
  bool found = false;
  for (int32_t scene = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
       scene < sensorStaticInfo.SensorModeNum; scene++) {
    if (NSCam::SMH::is_bin_2m(sensorId, scene, &sensorStaticInfo)) {
      bool ret = true;
      found = true;
      scenario_info.sensor_mode = scene;
      // scenario_info.ops = fn_req_FullMode;
      scenario_info.ops_name = "fn_req_BinMode2M";
      scenario_info.scenario = kBinMode2M;
      ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for fn_config_BinMode2M(%d) fail!!!", scene);
      }
    }
  }
  if (!found) {
    MY_LOGW("Can't find the mode for fn_config_BinMode2M!!!");
  }
  return true;
}
REGISTER_TO_SENSOR_MODE_HELPER(kBinMode2M, fn_config_BinMode2M);
/******************************************************************************
 * Config for 3M mode
 ******************************************************************************/
static bool fn_config_BinMode3M(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  auto pSensorList = IHalSensorList::get();
  if (pSensorList == nullptr) {
    MY_LOGE("pSensorList == NULL");
    return false;
  }
  int32_t sensorId = config_in.sensor_id;
  NSCam::SensorStaticInfo sensorStaticInfo;
  pSensorList->searchSensors();
  uint32_t sensorDev = pSensorList->querySensorDevIdx(sensorId);
  pSensorList->querySensorStaticInfo(sensorDev, &sensorStaticInfo);
  // loop to find all full sensor modes
  ScenarioInfo scenario_info;
  scenario_info.sensor_id = config_in.sensor_id;
  bool found = false;
  for (int32_t scene = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
       scene < sensorStaticInfo.SensorModeNum; scene++) {
    if (NSCam::SMH::is_bin_3m(sensorId, scene, &sensorStaticInfo)) {
      bool ret = true;
      found = true;
      scenario_info.sensor_mode = scene;
      // scenario_info.ops = fn_req_FullMode;
      scenario_info.ops_name = "fn_req_BinMode3M";
      scenario_info.scenario = kBinMode3M;
      ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for fn_config_BinMode3M(%d) fail!!!", scene);
      }
    }
  }
  if (!found) {
    MY_LOGW("Can't find the mode for fn_config_BinMode3M!!!");
  }
  return true;
}
REGISTER_TO_SENSOR_MODE_HELPER(kBinMode3M, fn_config_BinMode3M);
/******************************************************************************
 * Config for 8M mode
 ******************************************************************************/
static bool fn_config_BinMode8M(
    ISensorModeHelper_FeatureRegistry* sensor_mode_helper,
    ConfigOut* config_out,
    const ConfigIn& config_in) {
  auto pSensorList = IHalSensorList::get();
  if (pSensorList == nullptr) {
    MY_LOGE("pSensorList == NULL");
    return false;
  }
  int32_t sensorId = config_in.sensor_id;
  NSCam::SensorStaticInfo sensorStaticInfo;
  pSensorList->searchSensors();
  uint32_t sensorDev = pSensorList->querySensorDevIdx(sensorId);
  pSensorList->querySensorStaticInfo(sensorDev, &sensorStaticInfo);
  // loop to find all full sensor modes
  ScenarioInfo scenario_info;
  scenario_info.sensor_id = config_in.sensor_id;
  bool found = false;
  for (int32_t scene = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
       scene < sensorStaticInfo.SensorModeNum; scene++) {
    if (NSCam::SMH::is_bin_8m(sensorId, scene, &sensorStaticInfo)) {
      bool ret = true;
      found = true;
      scenario_info.sensor_mode = scene;
      // scenario_info.ops = fn_req_FullMode;
      scenario_info.ops_name = "fn_req_BinMode8M";
      scenario_info.scenario = kBinMode8M;
      ret = sensor_mode_helper->addScenario(scenario_info);
      if (!ret) {
        MY_LOGE("addScenario for fn_config_BinMode8M(%d) fail!!!", scene);
      }
    }
  }
  if (!found) {
    MY_LOGW("Can't find the mode for fn_config_BinMode8M!!!");
  }
  return true;
}
REGISTER_TO_SENSOR_MODE_HELPER(kBinMode8M, fn_config_BinMode8M);
/******************************************************************************
 *
 ******************************************************************************/
};  // namespace SMH
};  // namespace NSCam
