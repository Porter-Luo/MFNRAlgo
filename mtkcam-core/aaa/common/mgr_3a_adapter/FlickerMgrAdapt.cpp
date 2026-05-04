/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "FlickerMgrAdapt"

#include "aaa/common/mgr_3a_adapter/FlickerMgrAdapt.h"
#include <mtkcam-core/aaa/aaahal/include/aaa_hal_private.h>
#include <nvram_drv.h>

#include <memory>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/common.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALFLICKER_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
//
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

static uint32_t mock_mode = 0;
static int32_t prop_init = 0;
static int32_t prop_setparam = 0;
static int32_t prop_calc = 0;
static int32_t prop_getinfo = 0;
static int32_t prop_log_lv = -1;

void FlickerMgrAdapt::LogPrint(int32_t level,
                                const char* tag,
                                const char* str) {
  int32_t log_lv;
  if (prop_log_lv == -1) {
    log_lv = level;
  } else {
    log_lv = prop_log_lv;
  }
  switch (log_lv) {
    case 1:
      CAM_ULOGMI("{%s} %s", tag, str);
      break;
    case 2:
      CAM_ULOGMW("{%s} %s", tag, str);
      break;
    case 3:
      CAM_ULOGME("{%s} %s", tag, str);
      break;
    default:
      CAM_ULOGMD("{%s} %s", tag, str);
      break;
  }
}

int32_t FlickerMgrAdapt::GetStaticInfo(const uint32_t idx,
                                       flicker_static_info& static_info) {
  return 0;
}

int32_t FlickerMgrAdapt::Init(const mtk_3a_init& init,
                              const Mgr3AParam& mgr_param,
                              mtk::hal3a::mgr3a::FlickerInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& id = mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  mock_mode = init.mock_mode;
  prop_init = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.init.flicker", 1);
  prop_setparam = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.setparam.flicker", 1);
  prop_calc = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.calc.flicker", 1);
  prop_getinfo = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.getinfo.flicker", 1);
  prop_log_lv = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.flicker.log_lv", -1);

  if (prop_init == 1) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      FLKFuncPtr func_ptr;
      memset(&func_ptr, 0, sizeof(FLKFuncPtr));
      func_ptr.PropertyGet = NSCam::Utils::Properties::property_get_int64;
      func_ptr.PropertySet = NSCam::Utils::Properties::property_set;
      func_ptr.LogOut = LogPrint;
      func_ptr.GetPara = nvGetFlickerParaAll;
      func_ptr.policy = SCHED_OTHER;
      func_ptr.priority = NICE_CAMERA_STT;
      func_ptr.setThreadPriority = NSCam::Utils::setThreadPriority;
      func_ptr.getThreadPriority = NSCam::Utils::getThreadPriority;
      func_ptr.SensorModeNum = init.sensor_static_info_array.at(idx)
                              .info.SensorModeNum;
      flicker_Unit units[] = {
        {0, &dev, sizeof(dev)},
        {1, &id, sizeof(id)},
        {2, &func_ptr, sizeof(func_ptr)},
      };
      flicker_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_Init, &group, sizeof(group), NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }

  return 0;
}

int32_t FlickerMgrAdapt::Config(
    const mtk_3a_config& config,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::FlickerInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& config_out = info_out->flicker_config;

  config_out.SensorPixelClkFreq = sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .pixel_clock;
  config_out.PixelsInLine = (sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .line_length & 0x0000FFFF);
  config_out.sensorMode = config.control_config.sensor_mode;
  config_out.width = config.tg_width;
  config_out.height = config.tg_height;
  config_out.TGwidth = config.tg_width;
  config_out.TGHeight = config.tg_height;
  config_out.minfps = config.ae_sensor_min_fps;
  config_out.maxfps = config.ae_sensor_max_fps;
  config_out.rgbwMode = config.sensor_rgbw_mode;
  config_out.isSubsampleMode = config.is_subsample_mode;

  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.config.flicker", 1);

  if (prop == 1) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      flicker_Unit units[] = {
        {0, &config_out, sizeof(config_out)},
      };
      flicker_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_Config, &group, sizeof(group), NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }

  return 0;
}

int32_t FlickerMgrAdapt::LightWeightReConfig(
    const mtk_3a_config& config,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::FlickerInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& config_out = info_out->flicker_config;

  config_out.SensorPixelClkFreq = sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .pixel_clock;
  config_out.PixelsInLine = (sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .line_length & 0x0000FFFF);
  config_out.sensorMode = config.control_config.sensor_mode;
  config_out.width = config.tg_width;
  config_out.height = config.tg_height;
  config_out.TGwidth = config.tg_width;
  config_out.TGHeight = config.tg_height;

  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.lightweightreconfig.flicker", 1);

  if (prop == 1) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      flicker_Unit units[] = {
        {0, &config_out, sizeof(config_out)},
      };
      flicker_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_LightWeightReConfig, &group, sizeof(group), NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }

  return 0;
}

int32_t FlickerMgrAdapt::FastSwitchTransform(
    const mtk_3a_param& param,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::FlickerInfo* const info_out,
    flicker_output_ctrl* const out) {

  flicker_output_ctrl::Value flicker_out = {};
  auto& transform_id = mgr_param.transform_result_id;

  if (mgr_param._3a_output->flicker.Read(transform_id, flicker_out) != 0) {
    CAM_ULOGM_ASSERT(false, "[%s:%d] Fail to get id = %lu Flicker data",
        __FUNCTION__, __LINE__, transform_id);
  }

  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  uniq_ptr->resize(sizeof(flicker_output_info));
  auto flk_out = reinterpret_cast<flicker_output_info*>(uniq_ptr->data());
  auto flk_info =
      reinterpret_cast<const flicker_output_info*>(flicker_out.sp_vec->data());
  auto& flk_stat_config = flk_out->flk_stat_config;
  auto& req_id = mgr_param.request_id;


  flk_out->flickerEnable = flk_info->flickerEnable;
  flk_out->flickerState = flk_info->flickerState;
  flk_out->flickerFrameRateActive = flk_info->flickerFrameRateActive;
  flk_out->flickerScore50 = 0;
  flk_out->flickerScore60 = 0;
  flk_out->flickerScoreActive = flk_info->flickerScoreActive;
  flk_out->sensorModeChange = flk_info->sensorModeChange;
  flk_stat_config.input_bit_sel =
      flk_info->flk_stat_config.input_bit_sel;
  flk_stat_config.offset_y = flk_info->flk_stat_config.offset_y;
  flk_stat_config.crop_y = flk_info->flk_stat_config.crop_y;
  flk_stat_config.sgg_val[0] = flk_info->flk_stat_config.sgg_val[0];
  flk_stat_config.sgg_val[1] = flk_info->flk_stat_config.sgg_val[1];
  flk_stat_config.sgg_val[2] = flk_info->flk_stat_config.sgg_val[2];
  flk_stat_config.sgg_val[3] = flk_info->flk_stat_config.sgg_val[3];
  flk_stat_config.sgg_val[4] = flk_info->flk_stat_config.sgg_val[4];
  flk_stat_config.sgg_val[5] = flk_info->flk_stat_config.sgg_val[5];
  flk_stat_config.sgg_val[6] = flk_info->flk_stat_config.sgg_val[6];
  flk_stat_config.sgg_val[7] = flk_info->flk_stat_config.sgg_val[7];
  flk_stat_config.noise_thr = flk_info->flk_stat_config.noise_thr;
  flk_stat_config.saturate_thr =
    flk_info->flk_stat_config.saturate_thr;
  flk_stat_config.hdr_flk_src = flk_info->flk_stat_config.hdr_flk_src;

  out->Write(req_id, std::move(uniq_ptr));

  return 0;
}
int32_t FlickerMgrAdapt::Start(const mtk_3a_start& start,
                               const Mgr3AParam& mgr_param,
                               mtk::hal3a::mgr3a::FlickerInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& start_out = info_out->flicker_start;

  start_out.prio = FLK_ATTACH_PRIO_HIGH;

  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.start.flicker", 1);
  if (prop == 1) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      flicker_Unit units[] = {
        {0, &start_out, sizeof(start_out)},
      };
      flicker_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_Start, &group, sizeof(group), NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }

  return 0;
}

int32_t FlickerMgrAdapt::SetParams(
    const mtk_3a_param& param,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::FlickerInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& input_out = info_out->flicker_input;

  mgr_param._3a_output->flash.ReLoadInfo();

  input_out.sensorType = FLK_SENSOR_TYPE_NORMAL;
  input_out.flickerMode = param.ae_anti_banding_mode;
/*
  switch (param.ae_anti_banding_mode) {
    case MTK_CONTROL_AE_ANTIBANDING_MODE_OFF:
      input_out.flickerMode = FLK_ANTIBANDING_MODE_OFF;
      break;
    case MTK_CONTROL_AE_ANTIBANDING_MODE_50HZ:
      input_out.flickerMode = FLK_ANTIBANDING_MODE_50HZ;
      break;
    case MTK_CONTROL_AE_ANTIBANDING_MODE_60HZ:
      input_out.flickerMode = FLK_ANTIBANDING_MODE_60HZ;
      break;
    case MTK_CONTROL_AE_ANTIBANDING_MODE_AUTO:
      input_out.flickerMode = FLK_ANTIBANDING_MODE_AUTO;
      break;
    default:
      input_out.flickerMode = FLK_ANTIBANDING_MODE_AUTO;
      break;
  }
*/
  input_out.sensorMode = param.fast_switch_param.sensor_mode;
  input_out.SensorPixelClkFreq = sensor_init_dynamic_info
          .by_sensor_mode_info[param.fast_switch_param.sensor_mode]
          .pixel_clock;
  input_out.PixelsInLine = (sensor_init_dynamic_info
          .by_sensor_mode_info[param.fast_switch_param.sensor_mode]
          .line_length & 0x0000FFFF);
  input_out.TGWidth = param.fast_switch_param.tg_size.w;
  input_out.TGHeight = param.fast_switch_param.tg_size.h;
  input_out.isMaster = -1;
  // input_out.aeTargetMode = static_cast<AE_TARGET_MODE>(param.ae_target_mode);
  input_out.aeTargetMode = param.ae_target_mode;
  input_out.aeMode = param.ae_mode;
  if (param.sync2a_mode > 0) {
    input_out.isMaster = (param.master_idx == idx) ? 1 : 0;
  }

  if (prop_setparam == 1 && mock_mode == 0) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      flicker_Unit units[] = {
        {0, &input_out, sizeof(input_out)},
      };
      flicker_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_SetParam, &group, sizeof(group), NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }

  return 0;
}

int32_t FlickerMgrAdapt::Calculate(
    const mtk_3a_request& request,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::FlickerInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& calc_out = info_out->flicker_calc;
  calc_out.flicker_sensor_enable = false;
  calc_out.als_enable = false;
  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] stt buf is null !", __FUNCTION__, __LINE__);
    return 0;
  }
  auto& flko_buf = request.stt_buf.buf->flk_stats.flko_buf;
  auto& sof_timestamp = request.buf_info.sof_timestamp;

  uint64_t id = 0;
  sensor_flk_result sensor_result = {0};
  sensor_output_ctrl::Value sensor_out = {};
  auto ret = mgr_param._3a_output->sensor.ReadLast(id, sensor_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get sensor last data!", __FUNCTION__, __LINE__);
    calc_out.flicker_sensor_result = NULL;
  } else {
    auto sensor_info =
      reinterpret_cast<const sensor_output_info*>(sensor_out.sp_vec->data());

    int32_t index = sensor_info->flicker_primary_facing;
    if (index < 0) {
      index = 0;
      MY_LOGE("[%s:%d] index is less than 0!", __FUNCTION__, __LINE__);
    }

    // sensor_mgr flicker information
    if (sensor_info->flicker_info[index].enable) {
      sensor_result.flicker_status =
        sensor_info->flicker_info[index].result.flicker_status;
      sensor_result.flicker_confidence =
        sensor_info->flicker_info[index].result.flicker_confidence;
      sensor_result.flicker_frequency =
        sensor_info->flicker_info[index].result.flicker_frequency;
      sensor_result.flicker_ac_dc_ratio_x100 =
        sensor_info->flicker_info[index].result.flicker_ac_dc_ratio_x100;
      sensor_result.flicker_secondary_result_enable =
        sensor_info->flicker_info[index].result.flicker_secondary_result_enable;
      sensor_result.flicker_status_secondary =
        sensor_info->flicker_info[index].result.flicker_status_secondary;
      sensor_result.flicker_confidence_secondary =
        sensor_info->flicker_info[index].result.flicker_confidence_secondary;
      sensor_result.flicker_frequency_secondary =
        sensor_info->flicker_info[index].result.flicker_frequency_secondary;
      // calc_out.flicker_sensor_result = &(sensor_info->flicker_info[index]
      // .result);
      calc_out.flicker_sensor_enable = true;
    } else if (sensor_info->als_info[index].enable)  {
      sensor_result.flicker_status =
        sensor_info->als_info[index].result.flicker_status;
      sensor_result.flicker_confidence =
        sensor_info->als_info[index].result.flicker_confidence;
      sensor_result.flicker_frequency =
        sensor_info->als_info[index].result.flicker_frequency;
      sensor_result.flicker_ac_dc_ratio_x100 =
        sensor_info->als_info[index].result.flicker_ac_dc_ratio_x100;
      sensor_result.flicker_secondary_result_enable =
        sensor_info->als_info[index].result.flicker_secondary_result_enable;
      sensor_result.flicker_status_secondary =
        sensor_info->als_info[index].result.flicker_status_secondary;
      sensor_result.flicker_confidence_secondary =
        sensor_info->als_info[index].result.flicker_confidence_secondary;
      sensor_result.flicker_frequency_secondary =
        sensor_info->als_info[index].result.flicker_frequency_secondary;
      // calc_out.flicker_sensor_result = &(sensor_info->als_info[index]
      // .result);
      calc_out.als_enable = true;
    }
    calc_out.flicker_sensor_result = &(sensor_result);
  }

  stt_output_ctrl::Value stt_out = {};
  ret = mgr_param._3a_output->stt.ReadLast(id, stt_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get stt last AAO data!", __FUNCTION__, __LINE__);
  }
  auto stt_data =
      reinterpret_cast<const stt_output_info*>(stt_out.sp_vec->data());
  uint32_t last_magic_num = stt_data->magic_num;
  calc_out.magicNum = last_magic_num;

  id = request.buf_info.request_id;
  ae_output_ctrl::Value ae_out = {};
  ret = mgr_param._3a_output->ae.Read(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get id=%lu AE data!", __FUNCTION__, __LINE__, id);
    calc_out.aeExpTime = 0;
    calc_out.isReliableData = 0;
    calc_out.AEMode = 0;
    calc_out.doAEFlkDetection = 0;
  } else {
    auto ae_info =
        reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
    calc_out.aeExpTime =
        ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].exposure_ns / 1000;
    calc_out.AEMode = ae_info->ae_update_info.i4AEMode;
    calc_out.isReliableData = 1;
    calc_out.doAEFlkDetection =
        ae_info->ae_update_info.i4FlickerEnableDetection;
    calc_out.hdrFlkSrc = ae_info->ae_update_info.i4FlickerSrcSelect;
  }

  flicker_output_ctrl::Value flicker_out = {};
  ret = mgr_param._3a_output->flicker.Read(id, flicker_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get id=%lu Flicker data!", __FUNCTION__, __LINE__,
            id);
    calc_out.doFlkDetection = 0;
    calc_out.isReliableData = 0;
    calc_out.hdrFlkSrc = 0;
    calc_out.SensorPixelClkFreq = 0;
    calc_out.PixelsInLine = 0;
    calc_out.skipFrame = 0;
    calc_out.TgWidthReal = 0;
    calc_out.TgHeightReal = 0;
  } else {
    auto flicker_info = reinterpret_cast<const flicker_output_info*>(
        flicker_out.sp_vec->data());
    calc_out.doFlkDetection = flicker_info->flickerFrameRateActive;
    calc_out.isReliableData = 1;
    calc_out.sensorModeChange = flicker_info->sensorModeChange;
    if (calc_out.doAEFlkDetection == 0) {
      calc_out.hdrFlkSrc = flicker_info->flk_stat_config.hdr_flk_src;
    }
    calc_out.SensorPixelClkFreq = flicker_info->SensorPixelClkFreq;
    calc_out.PixelsInLine = flicker_info->PixelsInLine;
    calc_out.skipFrame = flicker_info->skipFrame;
    calc_out.TgWidthReal = flicker_info->TgWidthReal;
    calc_out.TgHeightReal = flicker_info->TgHeightReal;
  }

  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] stt buf is null !", __FUNCTION__, __LINE__);
    return 0;
  }
  if (!request.stt_buf.buf->flk_stats_enabled) {
    MY_LOGE("[%s:%d] flko is not enabled !", __FUNCTION__, __LINE__);
    return 0;
  }
  calc_out.input = reinterpret_cast<const void*>(
      reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
      flko_buf.offset / sizeof(uint8_t));
  // calc_out.aeExpTime = ae_info->ae_isp_info.u8P1Exposuretime_ns / 1000;
  calc_out.rawType = request.stt_buf.buf->pipeline_config.num_of_core;
  calc_out.windowNumX = 6;
  calc_out.windowNumY = 3;
  calc_out.width = request.stt_buf.buf->pipeline_config.core_data_size.width;
  calc_out.height = request.stt_buf.buf->pipeline_config.core_data_size.height;
  calc_out.pxlMode = request.stt_buf.buf->pipeline_config.core_pxl_mode_lg2;
  calc_out.sof_timestamp = sof_timestamp;
  // MY_LOGD("[%s] Input w/h/pixelmode(%d/%d/%u)", __FUNCTION__,
  //        calc_out.width, calc_out.height, calc_out.pxlMode);

  if (prop_calc == 1 && mock_mode == 0) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      flicker_Unit units[] = {
        {0, &calc_out, sizeof(calc_out)},
      };
      flicker_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_DoCalculation, &group, sizeof(group), NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }

  return 0;
}

int32_t FlickerMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                                 const mtk_result_event& mgr_event,
                                 flicker_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& req_id = mgr_param.request_id;


  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    flicker_output_ctrl::Key key_t = {};
    flicker_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    flicker_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

  if (prop_getinfo == 1 && mock_mode == 0) {
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    uniq_ptr->resize(sizeof(flicker_output_info));
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      flicker_Unit units[] = {
        {0, uniq_ptr.get(), sizeof(uniq_ptr)},
      };
      flicker_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_GetResult, &group, sizeof(group), NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
    bool is_final = mgr_param.update_partial_result ? false : true;
    flicker_output_ctrl::Key key = { .enq_id = std::nullopt,
                                .uniq_id = req_id, .is_final = is_final };
    out->Write(key, std::move(uniq_ptr));
  } else {
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    uniq_ptr->resize(sizeof(flicker_output_info));
    auto flk_out = reinterpret_cast<flicker_output_info*>(uniq_ptr->data());
    auto& flk_stat_config = flk_out->flk_stat_config;

    flk_out->flickerEnable = 0;
    flk_out->flickerEnable_w = 0;
    flk_out->flickerState = FLK_DETECT_50HZ;
    flk_out->flickerFrameRateActive = 0;
    flk_out->flickerScore50 = 0;
    flk_out->flickerScore60 = 0;
    flk_out->flickerScoreActive = 0;
    flk_stat_config.input_bit_sel = 4;
    flk_stat_config.offset_y = 20;
    flk_stat_config.crop_y = 25;
    flk_stat_config.sgg_val[0] = 16;
    flk_stat_config.sgg_val[1] = 5140;
    flk_stat_config.sgg_val[2] = 7453;
    flk_stat_config.sgg_val[3] = 10794;
    flk_stat_config.sgg_val[4] = 15934;
    flk_stat_config.sgg_val[5] = 22616;
    flk_stat_config.sgg_val[6] = 32382;
    flk_stat_config.sgg_val[7] = 46240;
    flk_stat_config.noise_thr = 2630;
    flk_stat_config.saturate_thr = 65535;

    bool is_final = mgr_param.update_partial_result ? false : true;
    flicker_output_ctrl::Key key = { .enq_id = std::nullopt,
                                .uniq_id = req_id, .is_final = is_final };
    out->Write(key, std::move(uniq_ptr));
  }

  return 0;
}

int32_t FlickerMgrAdapt::Stop(const mtk_3a_stop& stop,
                              const Mgr3AParam& mgr_param,
                              mtk::hal3a::mgr3a::FlickerInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.stop.flicker", 1);
  if (prop == 1) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_Stop, NULL, 0, NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }
  flicker_output_ctrl& output_ctrl = mgr_param._3a_output->flicker;
  output_ctrl.clearQueue();

  return 0;
}

int32_t FlickerMgrAdapt::Uninit(
    const mtk_3a_uninit& uninit,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::FlickerInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.uninit.flicker", 1);
  if (prop == 1) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_Uninit, NULL, 0, NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }

  return 0;
}

int32_t FlickerMgrAdapt::Pause(const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::FlickerInfo* const /*info_out*/) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.pause.flicker", 1);
  if (prop == 1) {
    if (IFlickerMgr::GetInstance(idx) != NULL) {
      IFlickerMgr::GetInstance(idx)->SendFlickerCtrl(
          FlickerCtrl_Pause, NULL, 0, NULL, 0);
    } else {
      MY_LOGE("[%s:%d] GetInstance is NULL !", __FUNCTION__, __LINE__);
    }
  }
  return 0;
}

int32_t FlickerMgrAdapt::Resume(const Mgr3AParam& /*mgr_param*/,
    mtk::hal3a::mgr3a::FlickerInfo* const /*info_out*/) {
  return 0;
}

