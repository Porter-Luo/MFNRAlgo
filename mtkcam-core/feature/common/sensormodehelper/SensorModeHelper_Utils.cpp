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

/**
 * @file SensorModeHelper_Utils.cpp
 * @brief Manage sensor-mode-related events,
 *        such as the decision of sensor modes,
 *        and the methods of switching sensor modes.
 */

#define LOG_TAG "SensorModeHelper"

// Standard C header file

// mtkcam global header file
#include "mtkcam-interfaces/custom/feature/sensormodehelper/ISensorModeHelper_Custom.h"
#include "mtkcam-interfaces/feature/sensormodehelper/SensorModeHelper_Utils.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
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

namespace NSCam {
namespace SMH {
namespace {
  static int32_t debug_ = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.sensorModeHelper.debug", 0);
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_bin(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
      const NSCam::SensorStaticInfo& staitc_info) -> bool {
    auto const& crop_info = staitc_info.mode_stats[sensor_mode].cropInfo;
    return
        ((crop_info.w0_size >> 1) == crop_info.scale_w ||
            (crop_info.h0_size >> 1) == crop_info.scale_h) ||
        ((crop_info.w0_size >> 2) == crop_info.scale_w ||
            (crop_info.h0_size >> 2) == crop_info.scale_h) ||
        (crop_info.w0_size == (crop_info.scale_w*3) ||
            crop_info.h0_size == (crop_info.scale_h*3));
  };

  if (sensor_static_info) {
    return (check(*sensor_static_info) || NSCam::SMH::checkScenario(
        sensor_id, sensor_mode, kBinMode, sensor_static_info));
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return (check(tmp_static_info) || NSCam::SMH::checkScenario(
        sensor_id, sensor_mode, kBinMode, sensor_static_info));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_full(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](  // sensor full size == tg out
      const NSCam::SensorStaticInfo& staitc_info) -> bool {
    auto const& cropInfo = staitc_info.mode_stats[sensor_mode].cropInfo;
    return (cropInfo.full_w == cropInfo.w2_tg_size &&
            cropInfo.full_h == cropInfo.h2_tg_size);
  };

  if (sensor_static_info) {
    return (check(*sensor_static_info) || NSCam::SMH::checkScenario(
        sensor_id, sensor_mode, kFullMode, sensor_static_info));
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return (check(tmp_static_info) || NSCam::SMH::checkScenario(
        sensor_id, sensor_mode, kFullMode, sensor_static_info));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_crop(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
      const NSCam::SensorStaticInfo& staitc_info) -> bool {
    auto const& cropInfo = staitc_info.mode_stats[sensor_mode].cropInfo;
    // 2x crop at first stage
    // or crop after 2 bin
    return ((cropInfo.full_w >> 1) == cropInfo.w0_size
        ||  (cropInfo.full_h >> 1) == cropInfo.h0_size)
        ||
           ((cropInfo.scale_w >> 1) == cropInfo.w2_tg_size
        &&  (cropInfo.scale_h >> 1) == cropInfo.h2_tg_size)
        ||  // or 9cell 3x crop
          (cropInfo.full_w == (cropInfo.w0_size * 3)
        ||  cropInfo.full_h == (cropInfo.h0_size * 3));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info) || NSCam::SMH::checkScenario(
        sensor_id, sensor_mode, kCropMode, sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info) || NSCam::SMH::checkScenario(
        sensor_id, sensor_mode, kCropMode, sensor_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_bin_2m(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](  // sensor full size == tg out
      const NSCam::SensorStaticInfo& staitc_info) -> bool {
    auto const& cropInfo = staitc_info.mode_stats[sensor_mode].cropInfo;
    MY_LOGD_IF(debug_, "cropInfo.full_w(%d) cropInfo.full_h(%d) "
                       "cropInfo.w0_size(%d) cropInfo.h0_size(%d) "
                       "cropInfo.scale_w(%d) cropInfo.scale_h(%d)",
                       cropInfo.full_w, cropInfo.full_h,
                       cropInfo.w0_size, cropInfo.h0_size,
                       cropInfo.scale_w, cropInfo.scale_h);
    return (
        (cropInfo.full_w >= 2.6*cropInfo.w0_size &&
         cropInfo.full_h >= 2.6*cropInfo.h0_size &&
         cropInfo.full_w <= 2.8*cropInfo.w0_size &&
         cropInfo.full_h <= 2.8*cropInfo.h0_size &&
         cropInfo.w0_size == 2*cropInfo.scale_w &&
         cropInfo.h0_size == 2*cropInfo.scale_h));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_bin_3m(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](  // sensor full size == tg out
      const NSCam::SensorStaticInfo& staitc_info) -> bool {
    auto const& cropInfo = staitc_info.mode_stats[sensor_mode].cropInfo;
    MY_LOGD_IF(debug_, "cropInfo.full_w(%d) cropInfo.full_h(%d) "
                       "cropInfo.w0_size(%d) cropInfo.h0_size(%d) "
                       "cropInfo.scale_w(%d) cropInfo.scale_h(%d)",
                       cropInfo.full_w, cropInfo.full_h,
                       cropInfo.w0_size, cropInfo.h0_size,
                       cropInfo.scale_w, cropInfo.scale_h);
    return (
        (cropInfo.full_w >= 1.9*cropInfo.w0_size &&
         cropInfo.full_h >= 1.9*cropInfo.h0_size &&
         cropInfo.full_w <= 2.1*cropInfo.w0_size &&
         cropInfo.full_h <= 2.1*cropInfo.h0_size &&
         cropInfo.w0_size == 2*cropInfo.scale_w &&
         cropInfo.h0_size == 2*cropInfo.scale_h));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_bin_8m(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](  // sensor full size == tg out
      const NSCam::SensorStaticInfo& staitc_info) -> bool {
    auto const& cropInfo = staitc_info.mode_stats[sensor_mode].cropInfo;
    MY_LOGD_IF(debug_, "cropInfo.full_w(%d) cropInfo.full_h(%d) "
                       "cropInfo.w0_size(%d) cropInfo.h0_size(%d) "
                       "cropInfo.scale_w(%d) cropInfo.scale_h(%d)",
                       cropInfo.full_w, cropInfo.full_h,
                       cropInfo.w0_size, cropInfo.h0_size,
                       cropInfo.scale_w, cropInfo.scale_h);
    return (
        (cropInfo.full_w >= 1.3*cropInfo.w0_size &&
         cropInfo.full_h >= 1.3*cropInfo.h0_size &&
         cropInfo.full_w <= 1.45*cropInfo.w0_size &&
         cropInfo.full_h <= 1.45*cropInfo.h0_size &&
         cropInfo.w0_size == 2*cropInfo.scale_w &&
         cropInfo.h0_size == 2*cropInfo.scale_h));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_bayer(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  return !is_ncell(sensor_id, sensor_mode, sensor_static_info);
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_ncell(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
      const NSCam::SensorStaticInfo& staitc_info) -> bool {
    // sensorRM sensor
    if (staitc_info.rawFmtType == SENSOR_RAW_4CELL_HW_BAYER) {
      return (staitc_info.mode_stats[sensor_mode].rawFmtType ==
        SENSOR_RAW_4CELL) ? true : false;
    } else {  // swRM sensor only check full mode
      return ((staitc_info.rawFmtType == SENSOR_RAW_4CELL) &&
              is_full(sensor_id, sensor_mode, &staitc_info));
    }
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t get_cell_type(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto getCellType = [&](
      const NSCam::SensorStaticInfo& staitc_info) -> uint32_t {
    auto cellType = staitc_info.mode_stats[sensor_mode].sensorFormatCellType;
    switch (cellType) {
      case SENSOR_OUTPUT_FORMAT_CELL_2X2:
        return k4CellPattern;
      case SENSOR_OUTPUT_FORMAT_CELL_3X3:
        return k9CellPattern;
      case SENSOR_OUTPUT_FORMAT_CELL_4X4:
        return k16CellPattern;
      default:
        MY_LOGW("No valid cellType, default set k4CellPattern");
        return k4CellPattern;
    }
  };

  if (!is_ncell(sensor_id, sensor_mode, sensor_static_info))
    return kBayerPattern;

  if (sensor_static_info) {
    return getCellType(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    return getCellType(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t get_fps(
  const uint32_t& sensor_id,
  const uint32_t& sensor_mode,
  const NSCam::SensorStaticInfo* sensor_static_info) {
  if (sensor_static_info) {
    return sensor_static_info->mode_stats[sensor_mode].fps;
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    return tmp_static_info.mode_stats[sensor_mode].fps;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_vhdr(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
      const NSCam::SensorStaticInfo& staitc_info) -> bool {
    return (staitc_info.mode_stats[sensor_mode].hdr_cap !=
        HDR_NONE) ? true : false;
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_stagger3dol(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
    const NSCam::SensorStaticInfo& staitc_info) -> bool {
      return ((staitc_info.mode_stats[sensor_mode].hdr_cap ==
        HDR_RAW_STAGGER) &&
        (staitc_info.mode_stats[sensor_mode].raw_cnt == 3));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_stagger2dol(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
    const NSCam::SensorStaticInfo& staitc_info) -> bool {
      return ((staitc_info.mode_stats[sensor_mode].hdr_cap ==
        HDR_RAW_STAGGER) &&
        (staitc_info.mode_stats[sensor_mode].raw_cnt == 2));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_dcg12(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
    const NSCam::SensorStaticInfo& staitc_info) -> bool {
      return ((staitc_info.mode_stats[sensor_mode].hdr_cap ==
        HDR_RAW_DCG_COMPOSE) &&
        (staitc_info.mode_stats[sensor_mode].rawSensorBit ==
        NSCam::RAW_SENSOR_12BIT));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_dcg14(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
    const NSCam::SensorStaticInfo& staitc_info) -> bool {
      return ((staitc_info.mode_stats[sensor_mode].hdr_cap ==
        HDR_RAW_DCG_COMPOSE) &&
        (staitc_info.mode_stats[sensor_mode].rawSensorBit ==
        NSCam::RAW_SENSOR_14BIT));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_lbmf2exp(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
    const NSCam::SensorStaticInfo& staitc_info) -> bool {
      return ((staitc_info.mode_stats[sensor_mode].hdr_cap ==
        HDR_RAW_LBMF) &&
        (staitc_info.mode_stats[sensor_mode].raw_cnt == 2));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_dcgap2exp(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    const NSCam::SensorStaticInfo* sensor_static_info) {
  auto check = [&](
    const NSCam::SensorStaticInfo& staitc_info) -> bool {
      return ((staitc_info.mode_stats[sensor_mode].hdr_cap ==
        HDR_RAW_DCG_RAW) &&
        (staitc_info.mode_stats[sensor_mode].raw_cnt == 2));
  };

  if (sensor_static_info) {
    return check(*sensor_static_info);
  } else {
    IHalSensorList* hal_sensor_list = NSCam::IHalSensorList::get();
    if (hal_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }

    IHalSensor* hal_sensor =
        hal_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (hal_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }

    NSCam::SensorStaticInfo tmp_static_info;
    hal_sensor_list->searchSensors();
    hal_sensor_list->querySensorStaticInfo(
        hal_sensor_list->querySensorDevIdx(sensor_id),
        &tmp_static_info);

    hal_sensor->destroyInstance(LOG_TAG);

    return check(tmp_static_info);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool is_rgbw(
    const uint32_t& sensor_id,
    const uint32_t& sensor_mode,
    IHalSensorList* hal_sensor_list,
    IHalSensor* hal_sensor) {
  IHalSensorList* tmp_sensor_list = hal_sensor_list;
  IHalSensor* tmp_sensor = hal_sensor;

  if (!tmp_sensor_list) {
    tmp_sensor_list = NSCam::IHalSensorList::get();
    if (tmp_sensor_list == NULL) {
      MY_LOGE("hal_sensor_list == NULL!!!");
      return false;
    }
  }

  if (!tmp_sensor) {
    tmp_sensor = tmp_sensor_list->createSensor(LOG_TAG, sensor_id);
    if (tmp_sensor == NULL) {
      MY_LOGE("hal_sensor == NULL!!!");
      return false;
    }
  }

  int32_t rgbw_mode = IMGSENSOR_NORMAL_BAYER;
  tmp_sensor->sendCommand(
      tmp_sensor_list->querySensorDevIdx(sensor_id),
      SENSOR_CMD_GET_SENSOR_RGBW_OUTPUT_MODE,
      (MUINTPTR)&sensor_mode,
      (MUINTPTR)&rgbw_mode,
      (MUINTPTR)0);

  if (!hal_sensor) {
    tmp_sensor->destroyInstance(LOG_TAG);
  }

  return (rgbw_mode == IMGSENSOR_RGBW_TWO_PLANE) ? true : false;
}

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace SMH
};  // namespace NSCam
