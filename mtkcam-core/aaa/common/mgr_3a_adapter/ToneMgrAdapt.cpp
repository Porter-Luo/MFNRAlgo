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
#define LOG_TAG "ToneMgrAdapt"

#include <aaa/common/mgr_3a_adapter/ToneMgrAdapt.h>

#include <tone_mgr_if.h>

#include <mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <utility>
#include <vector>

#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

/******************************************************************************
 * MY_LOG
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_REQUEST);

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

int32_t ToneMgrAdapt::createInstance(const uint32_t& sensor_idx) {
  MY_LOGD("ToneMgrAdapt::createInstance");

  NSIspTuning::ToneMgr* tone_mgr =
    NSIspTuning::ToneMgr::getInstance(sensor_idx);
  if (tone_mgr)
    tone_mgr->DoHeavyLoadStuffs();

  return 0;
}

int32_t ToneMgrAdapt::GetStaticInfo(const uint32_t idx,
                                   tone_static_info& static_info) {
  return 0;
}

int32_t ToneMgrAdapt::Init(const mtk_3a_init& init,
                           const Mgr3AParam& mgr_param,
                           mtk::hal3a::mgr3a::ToneInfo* const info_out) {
  MY_LOGD("ToneMgrAdapt::Init");
  auto& idx = mgr_param.comm->sensor_idx;
  auto& init_out = info_out->tone_init;

  mock_mode = init.mock_mode;
  init_out.mock_mode = mock_mode;

  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->Init(init_out);
  return 0;
}

int32_t ToneMgrAdapt::Config(const mtk_3a_config& config,
                             const Mgr3AParam& mgr_param,
                             mtk::hal3a::mgr3a::ToneInfo* const info_out) {
  MY_LOGD("ToneMgrAdapt::Config");
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->tone_config;
  if (config.isp_fus_num < 2) {
    config_out.isp_hdr_en = false;
  } else {
    config_out.isp_hdr_en = true;
  }
  // TG Size
  config_out.tg_width = config.tg_width;
  config_out.tg_height = config.tg_height;
  // AE LTM ACT WIN Info
  config_out.ActWinXStart = mgr_param.ae.ae_pre_config.ActWinXStart;
  config_out.ActWinXEnd   = mgr_param.ae.ae_pre_config.ActWinXEnd;
  config_out.ActWinYStart = mgr_param.ae.ae_pre_config.ActWinYStart;
  config_out.ActWinYEnd   = mgr_param.ae.ae_pre_config.ActWinYEnd;
  // 60 fps subsample mode
  config_out.is_subsample_mode = config.is_subsample_mode;
  // RGBW
  config_out.is_rgbw_plane =
    (mgr_param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL);
  // sensor bin ratio
  mtk::hal3a::SensorInitialDynamicInfo InitialInfo =
    mgr_param.comm->sensor_init_dynamic_info;
  mtk::hal3a::BySensorModeInfo& InitialInfo_S =
    InitialInfo.by_sensor_mode_info[config.sensor_mode];
  if (InitialInfo_S.bin_sum_ratio < 1) {
    config_out.bin_sum_ratio = 1000;
    MY_LOGW("query binning ratio < 1, set bin_sum_ratio = 1000");
  } else {
    config_out.bin_sum_ratio = InitialInfo_S.bin_sum_ratio;
  }

  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->Config(config_out);
  return 0;
}

int32_t ToneMgrAdapt::Pause(const Mgr3AParam& /*mgr_param*/,
                            mtk::hal3a::mgr3a::ToneInfo* const /*info_out*/) {
  return 0;
}

int32_t ToneMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                             const Mgr3AParam& mgr_param,
                             mtk::hal3a::mgr3a::ToneInfo* const info_out) {
  MY_LOGD("ToneMgrAdapt::LightWeightReConfig");
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->tone_config;
  if (config.isp_fus_num < 2) {
    config_out.isp_hdr_en = false;
  } else {
    config_out.isp_hdr_en = true;
  }
  // TG Size
  config_out.tg_width = config.tg_width;
  config_out.tg_height = config.tg_height;
  // AE LTM ACT WIN Info
  config_out.ActWinXStart = mgr_param.ae.ae_pre_config.ActWinXStart;
  config_out.ActWinXEnd   = mgr_param.ae.ae_pre_config.ActWinXEnd;
  config_out.ActWinYStart = mgr_param.ae.ae_pre_config.ActWinYStart;
  config_out.ActWinYEnd   = mgr_param.ae.ae_pre_config.ActWinYEnd;
  // 60 fps subsample mode
  config_out.is_subsample_mode = config.is_subsample_mode;
  // RGBW
  config_out.is_rgbw_plane =
    (mgr_param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL);
  // sensor bin ratio
  mtk::hal3a::SensorInitialDynamicInfo InitialInfo =
    mgr_param.comm->sensor_init_dynamic_info;
  mtk::hal3a::BySensorModeInfo& InitialInfo_S =
    InitialInfo.by_sensor_mode_info[config.sensor_mode];
  if (InitialInfo_S.bin_sum_ratio < 1) {
    config_out.bin_sum_ratio = 1000;
    MY_LOGW("query binning ratio < 1, set bin_sum_ratio = 1000");
  } else {
    config_out.bin_sum_ratio = InitialInfo_S.bin_sum_ratio;
  }
  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->Config(config_out);
  return 0;
}

int32_t ToneMgrAdapt::Resume(const Mgr3AParam& /*mgr_param*/,
                             mtk::hal3a::mgr3a::ToneInfo* const /*info_out*/) {
  return 0;
}

int32_t ToneMgrAdapt::Start(const mtk_3a_start& start,
                            const Mgr3AParam& mgr_param,
                            mtk::hal3a::mgr3a::ToneInfo* const info_out) {
  MY_LOGD("ToneMgrAdapt::Start");
  auto& idx = mgr_param.comm->sensor_idx;
  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->Start(info_out->tone_start);
  return 0;
}

int32_t ToneMgrAdapt::SetParams(const mtk_3a_param& param,
                                const Mgr3AParam& mgr_param,
                                mtk::hal3a::mgr3a::ToneInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  mgr_param._3a_output->tone.ReLoadInfo();

  // Update ltm_calc
  info_out->tone_calc.vhdr_state = param.ae_target_mode;
  info_out->tone_calc.is_slave = false;
  if ((param.sync2a_mode != mtk::hal3a::kSYNC2A_MODE_OFF) &&
      (idx != param.master_idx)) {
    info_out->tone_calc.is_slave = true;
  }

  // Reset hint for professional mode
  info_out->tone_calc.is_APP_manual = false;
  if (param.ae_mode == MTK_CONTROL_AE_MODE_OFF) {
    if ((param.sensor_exposure > 0) || (param.sensor_sensitivity > 0)) {
      info_out->tone_calc.is_APP_manual = true;
    }
  }
  info_out->tone_calc.sensor_sensitivity = param.sensor_sensitivity;
  info_out->tone_calc.sensor_exposure = param.sensor_exposure;

  // Update capture Info
  info_out->tone_calc.is_Normal_Cap =
    (param.capture_intent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) ?
      true : false;

  if (param.isp_fus_num < 2) {
    info_out->tone_input.isp_hdr_en = false;
  } else {
    info_out->tone_input.isp_hdr_en = true;
  }

  // Mapping Key
  info_out->tone_input.mapping_info = mgr_param.db_key;
  info_out->tone_input.sen_dev_id =
    mgr_param.comm->sensor_static_info_array.at(idx).info.sensorDevID;

  // seamless crop info full_tg_size
  info_out->tone_input.is_seamless = param.fast_switch_param.is_seamless;
  info_out->tone_input.before_crop_size = param.fast_switch_param.tg_size;
  info_out->tone_input.after_crop_size = param.fast_switch_param.full_tg_size;

  // sensor bin ratio
  mtk::hal3a::SensorInitialDynamicInfo InitialInfo =
    mgr_param.comm->sensor_init_dynamic_info;
  mtk::hal3a::BySensorModeInfo& InitialInfo_S =
    InitialInfo.by_sensor_mode_info[param.fast_switch_param.sensor_mode];
  if (InitialInfo_S.bin_sum_ratio < 1) {
    info_out->tone_input.bin_sum_ratio = 1000;
    MY_LOGW("query binning ratio < 1, set bin_sum_ratio = 1000");
  } else {
    info_out->tone_input.bin_sum_ratio = InitialInfo_S.bin_sum_ratio;
  }

  // App Zoom ROI
  if (param.ae_manualarea_roi.size() == 5 && param.ae_manualarea_roi[0] == 1) {
    // ae_manualarea_roi for ISD {enable, Xoffset, Yoffset, Width, Height}
    info_out->tone_input.zoom_ofst_x = param.ae_manualarea_roi[1];
    info_out->tone_input.zoom_ofst_y = param.ae_manualarea_roi[2];
    info_out->tone_input.zoom_width = param.ae_manualarea_roi[3];
    info_out->tone_input.zoom_height = param.ae_manualarea_roi[4];
  } else {
    info_out->tone_input.zoom_ofst_x = param.prv_crop_region.left;
    info_out->tone_input.zoom_ofst_y = param.prv_crop_region.top;
    info_out->tone_input.zoom_width =
      (param.prv_crop_region.right - param.prv_crop_region.left);
    info_out->tone_input.zoom_height =
      (param.prv_crop_region.bottom - param.prv_crop_region.top);
  }

  // Stt Zoom ROI
  if (param.stt_ae_manualarea_roi.size() == 5 &&
      param.stt_ae_manualarea_roi[0] == 1) {
    // stt_ae_manualarea_roi for ISD {enable, Xoffset, Yoffset, Width, Height}
    info_out->tone_input.stt_zoom_ofst_x = param.stt_ae_manualarea_roi[1];
    info_out->tone_input.stt_zoom_ofst_y = param.stt_ae_manualarea_roi[2];
    info_out->tone_input.stt_zoom_width = param.stt_ae_manualarea_roi[3];
    info_out->tone_input.stt_zoom_height = param.stt_ae_manualarea_roi[4];
  } else {
    info_out->tone_input.stt_zoom_ofst_x = param.stt_prv_crop_region.left;
    info_out->tone_input.stt_zoom_ofst_y = param.stt_prv_crop_region.top;
    info_out->tone_input.stt_zoom_width =
      (param.stt_prv_crop_region.right - param.stt_prv_crop_region.left);
    info_out->tone_input.stt_zoom_height =
      (param.stt_prv_crop_region.bottom - param.stt_prv_crop_region.top);
  }

  // gyro info
  info_out->tone_input.gyroValue[0] = param.gyro_data.gyro[0];
  info_out->tone_input.gyroValue[1] = param.gyro_data.gyro[1];
  info_out->tone_input.gyroValue[2] = param.gyro_data.gyro[2];
  info_out->tone_input.acceValue[0] = param.acce_data.acceleration[0];
  info_out->tone_input.acceValue[1] = param.acce_data.acceleration[1];
  info_out->tone_input.acceValue[2] = param.acce_data.acceleration[2];

  // sync info
  info_out->tone_input.sync2a_mode = param.r_sync3a_control_info.sync2a_mode;

  // req num
  info_out->tone_input.isp_request_num = mgr_param.request_id;

  // stt fov result
  if (param.stt_sync3a_control_info.fov_result.size() != 0) {
    for (int i = 0; i < param.stt_sync3a_control_info.fov_result.size(); i++) {
      if (idx == param.stt_sync3a_control_info.fov_result[i].master_idx) {
        info_out->tone_input.stt_fov_result.sensor_index =
          param.stt_sync3a_control_info.fov_result[i].master_idx;
        info_out->tone_input.stt_fov_result.magic_num =
          param.stt_sync3a_control_info.fov_result[i].master_mag_num;
        info_out->tone_input.stt_fov_result.left =
          param.stt_sync3a_control_info.fov_result[i].ROI_left;
        info_out->tone_input.stt_fov_result.right =
          param.stt_sync3a_control_info.fov_result[i].ROI_right;
        info_out->tone_input.stt_fov_result.bottom =
          param.stt_sync3a_control_info.fov_result[i].ROI_bottom;
        info_out->tone_input.stt_fov_result.top =
          param.stt_sync3a_control_info.fov_result[i].ROI_top;
        info_out->tone_input.stt_fov_result.full_width =
          param.stt_sync3a_control_info.fov_result[i].master_sensor_width;
        info_out->tone_input.stt_fov_result.full_height =
          param.stt_sync3a_control_info.fov_result[i].master_sensor_height;
        break;
      } else if (idx == param.stt_sync3a_control_info.fov_result[i].slave_idx) {
        info_out->tone_input.stt_fov_result.sensor_index =
          param.stt_sync3a_control_info.fov_result[i].slave_idx;
        info_out->tone_input.stt_fov_result.magic_num =
          param.stt_sync3a_control_info.fov_result[i].slave_mag_num;
        info_out->tone_input.stt_fov_result.left =
          param.stt_sync3a_control_info.fov_result[i].ROI_left;
        info_out->tone_input.stt_fov_result.right =
          param.stt_sync3a_control_info.fov_result[i].ROI_right;
        info_out->tone_input.stt_fov_result.bottom =
          param.stt_sync3a_control_info.fov_result[i].ROI_bottom;
        info_out->tone_input.stt_fov_result.top =
          param.stt_sync3a_control_info.fov_result[i].ROI_top;
        info_out->tone_input.stt_fov_result.full_width =
          param.stt_sync3a_control_info.fov_result[i].slave_sensor_width;
        info_out->tone_input.stt_fov_result.full_height =
          param.stt_sync3a_control_info.fov_result[i].slave_sensor_height;
        break;
      }
    }
  } else {
    info_out->tone_input.stt_fov_result.left = -1;
    info_out->tone_input.stt_fov_result.right = -1;
    info_out->tone_input.stt_fov_result.bottom = -1;
    info_out->tone_input.stt_fov_result.top = -1;
  }

  // app fov result
  if (param.r_sync3a_control_info.fov_result.size() != 0) {
    for (int i = 0; i < param.r_sync3a_control_info.fov_result.size(); i++) {
      if (idx == param.r_sync3a_control_info.fov_result[i].master_idx) {
        info_out->tone_input.app_fov_result.sensor_index =
          param.r_sync3a_control_info.fov_result[i].master_idx;
        info_out->tone_input.app_fov_result.magic_num =
          param.r_sync3a_control_info.fov_result[i].master_mag_num;
        info_out->tone_input.app_fov_result.left =
          param.r_sync3a_control_info.fov_result[i].ROI_left;
        info_out->tone_input.app_fov_result.right =
          param.r_sync3a_control_info.fov_result[i].ROI_right;
        info_out->tone_input.app_fov_result.bottom =
          param.r_sync3a_control_info.fov_result[i].ROI_bottom;
        info_out->tone_input.app_fov_result.top =
          param.r_sync3a_control_info.fov_result[i].ROI_top;
        info_out->tone_input.app_fov_result.full_width =
          param.r_sync3a_control_info.fov_result[i].master_sensor_width;
        info_out->tone_input.app_fov_result.full_height =
          param.r_sync3a_control_info.fov_result[i].master_sensor_height;
        break;
      } else if (idx == param.r_sync3a_control_info.fov_result[i].slave_idx) {
        info_out->tone_input.app_fov_result.sensor_index =
          param.r_sync3a_control_info.fov_result[i].slave_idx;
        info_out->tone_input.app_fov_result.magic_num =
          param.r_sync3a_control_info.fov_result[i].slave_mag_num;
        info_out->tone_input.app_fov_result.left =
          param.r_sync3a_control_info.fov_result[i].ROI_left;
        info_out->tone_input.app_fov_result.right =
          param.r_sync3a_control_info.fov_result[i].ROI_right;
        info_out->tone_input.app_fov_result.bottom =
          param.r_sync3a_control_info.fov_result[i].ROI_bottom;
        info_out->tone_input.app_fov_result.top =
          param.r_sync3a_control_info.fov_result[i].ROI_top;
        info_out->tone_input.app_fov_result.full_width =
          param.r_sync3a_control_info.fov_result[i].slave_sensor_width;
        info_out->tone_input.app_fov_result.full_height =
          param.r_sync3a_control_info.fov_result[i].slave_sensor_height;
        break;
      }
    }
  } else {
    info_out->tone_input.app_fov_result.left = -1;
    info_out->tone_input.app_fov_result.right = -1;
    info_out->tone_input.app_fov_result.bottom = -1;
    info_out->tone_input.app_fov_result.top = -1;
  }

  info_out->tone_input.stt_zoom_ratio =
    param.stt_sync3a_control_info.zoom_ratio;
  info_out->tone_input.app_zoom_ratio = param.r_sync3a_control_info.zoom_ratio;

  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->SetParams(info_out->tone_input);
  return 0;
}

int32_t ToneMgrAdapt::Calculate(const mtk_3a_request& request,
                                const Mgr3AParam& mgr_param,
                                mtk::hal3a::mgr3a::ToneInfo* const info_out) {
  CAM_TRACE_NAME("ToneMgrAdapt::Calculate");
  auto& idx = mgr_param.comm->sensor_idx;
  auto& stt_buf = request.stt_buf;

  // Update tone_calc
  info_out->tone_calc.isp_request_num = mgr_param.request_id;
  info_out->tone_calc.stt_buf = stt_buf.buf;
  info_out->tone_calc.stt_req_id =
    static_cast<int32_t>(request.buf_info.request_id);
  info_out->tone_calc.is_flashed_Stt =
    (request.buf_info.flash_state != mtk::hal3a::kFlashOff) ? true : false;
  info_out->tone_calc.flashStatus = request.flash_status;
  info_out->tone_calc.sttFlashStatus = request.buf_info.flash_state;
  info_out->tone_calc.flash3aAction = request.flash_3a_action;
  info_out->tone_calc.is_HQC_Cap =
    (request.scenario == mtk::hal3a::kCaptureP2) ? true : false;

  // modules output ctrl
  ae_output_ctrl::Value ae_out = {};
  stt_output_ctrl::Value stt_out = {};
  lsc_output_ctrl::Value lsc_out = {};
  tone_output_ctrl::Value tone_out = {};

  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] stt buf is null !", __FUNCTION__, __LINE__);
    return 0;
  }

  if (mock_mode == 0) {
    // AE ISP Info
    {
      CAM_TRACE_NAME("ToneMgrAdapt_get_ae_info");
      uint64_t id_ae = 0;
      auto ret_ae = mgr_param._3a_output->ae.ReadLast(id_ae, ae_out);
      if (ret_ae != 0) {
        MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
        return 0;
      }
      auto ae_info =
          reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
      info_out->tone_calc.ae_info.isp_data = ae_info->ae_output_isp_info;
      info_out->tone_calc.ae_info.exp_table = ae_info->ae_exp_table;
      info_out->tone_calc.ae_info.calc_table = ae_info->ae_calc_table;
      info_out->tone_calc.p_ae_pipe_info_addr = const_cast<uint32_t*>(
          ae_info->pipe_info.data());
      info_out->tone_calc.ae_pipe_info_size = sizeof(ae_info->pipe_info);
    }

    // STT Info
    {
      CAM_TRACE_NAME("ToneMgrAdapt_get_stt_info");
      uint64_t id_stt = 0;
      auto ret_stt = mgr_param._3a_output->stt.ReadLast(id_stt, stt_out);
      if (ret_stt != 0) {
        MY_LOGE("[%s:%d] Fail to get STT last data!", __FUNCTION__, __LINE__);
        return 0;
      }
      auto stt_info =
          reinterpret_cast<const stt_output_info*>(stt_out.sp_vec->data());
      if (stt_info->raw_stat == nullptr) {
        MY_LOGE("[%s:%d] raw stat is null !", __FUNCTION__, __LINE__);
        return 0;
      }
      info_out->tone_calc.stat_raw_data = stt_info->raw_stat;
      info_out->tone_calc.ae_stat_info = &(stt_info->ae_stat_info);
    }

    // get LSC RA info
    mtk::hal3a::data_isp data_isp_t = {};
    {
      CAM_TRACE_NAME("ToneMgrAdapt_get_ra_info");
      uint64_t stt_req_id = request.buf_info.request_id;
      mtk::hal3a::IISP3ADataPool* pool =
          mtk::hal3a::IISP3ADataPool::GetInstance(idx);
      if (pool) {
        pool->getData(stt_req_id, &data_isp_t);
      } else {
        MY_LOGE("[%s:%d] GetISP3ADataPool is null(%p)",
                __FUNCTION__, __LINE__, pool);
        return 0;
      }
      info_out->tone_calc.lsc_ra = data_isp_t.lsc_ra;
      info_out->tone_calc.ra_req_num = data_isp_t.magic_num;
      info_out->tone_calc.tsf_req_num = data_isp_t.magic_num;
    }

    // LSC Info
    {
      CAM_TRACE_NAME("ToneMgrAdapt_get_lsc_info");
      lsc_output_ctrl::Key key = {};
      auto ret_lsc = mgr_param._3a_output->lsc.ReadByUniqId(
        data_isp_t.magic_num, key, lsc_out);
      if (ret_lsc != 0) {
        uint64_t id_lsc = 0;
        ret_lsc = mgr_param._3a_output->lsc.ReadLast(id_lsc, lsc_out);
        info_out->tone_calc.tsf_req_num = id_lsc;
      }

      if (ret_lsc != 0) {
        MY_LOGE("[%s:%d] Fail to get LSC last data!", __FUNCTION__, __LINE__);
        return 0;
      }
      auto lsc_info =
          reinterpret_cast<const lsc_output_info*>(lsc_out.sp_vec->data());
      info_out->tone_calc.p_tsf_table_addr =
        reinterpret_cast<const void*>(lsc_info->lsc_param.table);
      info_out->tone_calc.i4GridX = lsc_info->curCfgData.i4GridX;
      info_out->tone_calc.i4GridY = lsc_info->curCfgData.i4GridY;
    }

    // TONE Info of stt
    {
      tone_output_ctrl::Key key = {};
      auto ret_tone = mgr_param._3a_output->tone.ReadByUniqId(
                   request.buf_info.request_id, key, tone_out);
      if (ret_tone != 0) {
        MY_LOGW("[%s:%d] Fail to get stt tone out!", __FUNCTION__, __LINE__);
        uint64_t id_tone = 0;
        ret_tone = mgr_param._3a_output->tone.ReadLast(id_tone, tone_out);
      }
      if (ret_tone != 0) {
        MY_LOGE("[%s:%d] Fail to get TONE last data!", __FUNCTION__, __LINE__);
        return 0;
      }
      auto tone_info =
          reinterpret_cast<const tone_output_info*>(tone_out.sp_vec->data());
      info_out->tone_calc.stt_bin_sum_ratio = tone_info->bin_sum_ratio;
    }

    // AI Seg
    const aiseg_output_t& aiseg = mgr_param.aiseg.aiseg_output;
    auto map_ptr = reinterpret_cast<const aiseg_map_t*>(aiseg.map_ptr.get());
    info_out->tone_calc.ai_request_id = aiseg.request_id;
    info_out->tone_calc.ai_is_enabled = aiseg.is_enabled;
    info_out->tone_calc.ai_map_width = aiseg.map_width;
    info_out->tone_calc.ai_map_height = aiseg.map_height;
    info_out->tone_calc.ai_map_size = aiseg.map_size;
    info_out->tone_calc.ai_semantic_map =
      reinterpret_cast<const void*>(map_ptr->semantic_map);
    info_out->tone_calc.ai_person_map =
      reinterpret_cast<const void*>(map_ptr->person_map);

    // RGBW
    info_out->tone_calc.is_rgbw_plane =
      (mgr_param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL);
  }

  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->Calculate(info_out->tone_calc);
  return 0;
}

int32_t ToneMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                              const mtk_result_event& mgr_event,
                              tone_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_event.is_first_n_frame_enq ?
                   mgr_event.first_n_frame_enq_id :
                   mgr_param.request_id;
  bool is_final = mgr_event.is_first_n_frame_enq ?
                    true :
                    (mgr_param.update_partial_result ? false : true);

  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  uniq_ptr.get()->resize(sizeof(tone_output_info));

  struct tone_camsys_info camsys_info = {0};
  camsys_info.is_change = mgr_event.is_camsys_change;
  camsys_info.frz_width = mgr_event.camsys_info.size_after_frz.width;
  camsys_info.frz_height = mgr_event.camsys_info.size_after_frz.height;
  camsys_info.is_first_n_frame_enq = mgr_event.is_first_n_frame_enq;

  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  tone_output_ctrl::Key key = { .enq_id = std::nullopt,
                                .uniq_id = req_id, .is_final = is_final };
  if (mgr_event.is_camsys_change && !mgr_event.is_first_n_frame_enq) {
    key.uniq_id = mgr_event.camsys_enq_id;
  }
  ae_output_ctrl::Value ae_out = {};
  if (mock_mode == 0) {
    {
      CAM_TRACE_NAME("ToneMgrAdapt_get_ae_info");
      uint64_t id_ae = 0;
      auto ret_ae = mgr_param._3a_output->ae.ReadLast(id_ae, ae_out);
      if (ret_ae != 0) {
        MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
        return 0;
      }
      auto ae_info =
          reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
      camsys_info.p_ae_pipe_info_addr = const_cast<uint32_t*>(
          ae_info->pipe_info.data());
      camsys_info.ae_pipe_info_size = sizeof(ae_info->pipe_info);
      camsys_info.ae_fus_num = ae_info->ae_calc_table.cnt;
      camsys_info.ae_hdr_ratio = ae_info->ae_calc_table.full_ratio;
    }
  }
  if (tone_mgr)
    tone_mgr->GetInfo(uniq_ptr.get(), camsys_info);

  if (mgr_event.is_camsys_change) {
    out->Write(key, std::move(uniq_ptr));
  } else if (mgr_event.is_first_n_frame_enq) {
    tone_output_ctrl::Key key_t = {};
    tone_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr_first_n_frame =
      std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    out->Write(key, std::move(uniq_ptr_first_n_frame));
  } else {
    out->Write(key, std::move(uniq_ptr));
  }

  return 0;
}

int32_t ToneMgrAdapt::Stop(const mtk_3a_stop& stop,
                           const Mgr3AParam& mgr_param,
                           mtk::hal3a::mgr3a::ToneInfo* const info_out) {
  MY_LOGD("ToneMgrAdapt::Stop");
  auto& idx = mgr_param.comm->sensor_idx;
  tone_output_ctrl& output_ctrl = mgr_param._3a_output->tone;
  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->Stop(info_out->tone_stop);
  output_ctrl.clearQueue();

  return 0;
}

int32_t ToneMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                             const Mgr3AParam& mgr_param,
                             mtk::hal3a::mgr3a::ToneInfo* const info_out) {
  MY_LOGD("ToneMgrAdapt::Uninit");
  auto& idx = mgr_param.comm->sensor_idx;
  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->Uninit(info_out->tone_uninit);
  return 0;
}

int32_t ToneMgrAdapt::NotifyEventDue(const Mgr3AParam& mgr_param,
                                     const uint64_t& request_id) {
  MY_LOGD("ToneMgrAdapt::NotifyEventDue. sensor_idx:%d, request_id:%llu.",
          mgr_param.comm->sensor_idx, request_id);
  auto& idx = mgr_param.comm->sensor_idx;
  NSIspTuning::ToneMgr* tone_mgr = NSIspTuning::ToneMgr::getInstance(idx);
  if (tone_mgr)
    tone_mgr->NotifyEventDue(request_id);
  return 0;
}

int32_t ToneMgrAdapt::FastSwitchTransform(const mtk_3a_param& param,
                              const Mgr3AParam& mgr_param,
                              mtk::hal3a::mgr3a::ToneInfo* const info_out,
                              tone_output_ctrl* const out) {
  // take source output
  tone_output_ctrl::Value tone_out = {};
  tone_output_ctrl::Key key = {};
  if (mgr_param._3a_output->tone.ReadByUniqId(mgr_param.transform_result_id,
                                              key, tone_out) != 0) {
    CAM_ULOGM_ASSERT(false,
        "[%s:%d] Fail to get transform_result_id(0x%llx/%d) data!",
        __FUNCTION__, __LINE__, mgr_param.transform_result_id,
        static_cast<const int32_t>(mgr_param.transform_result_id));
  }

  // pass source to destination
  auto& req_id = mgr_param.request_id;
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  uniq_ptr.get()->resize(sizeof(tone_output_info));
  memcpy(uniq_ptr.get()->data(), tone_out.sp_vec->data(),
         sizeof(tone_output_info));
  out->Write(req_id, std::move(uniq_ptr));

  MY_LOGD("[%s:%d] Transform req(0x%llx/%d) data from req(0x%llx/%d) data.",
          __FUNCTION__, __LINE__, mgr_param.request_id,
          static_cast<const int32_t>(mgr_param.request_id),
          mgr_param.transform_result_id,
          static_cast<const int32_t>(mgr_param.transform_result_id));

  return 0;
}
