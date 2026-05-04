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
#define LOG_TAG "CacMgrAdapt"

#include <aaa/common/mgr_3a_adapter/CacMgrAdapt.h>
#include <cac_mgr_if.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <utility>
#include <vector>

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

int32_t CacMgrAdapt::createInstance(const uint32_t& sensor_idx) {
  MY_LOGD("CacMgrAdapt::createInstance");
  CacMgrIf* cac_mgr = CacMgrIf::GetInstance(sensor_idx);
  if (cac_mgr)
    cac_mgr->DoHeavyLoadStuffs();

  return 0;
}

int32_t CacMgrAdapt::Init(const mtk_3a_init& init,
                          const Mgr3AParam& mgr_param,
                          mtk::hal3a::mgr3a::CacInfo* const info_out) {
  MY_LOGD("CacMgrAdapt::Init");

  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& init_out = info_out->cac_init;

  mock_mode = init.mock_mode;
  init_out.eSensorDev = dev;
  init_out.mock_mode = mock_mode;

  // mapping info
  init_out.mapping_info = mgr_param.db_key;

  CacMgrIf* cac_mgr = CacMgrIf::GetInstance(idx);
  if (cac_mgr)
    cac_mgr->Init(init_out);

  return 0;
}

int32_t CacMgrAdapt::Config(const mtk_3a_config& config,
                            const Mgr3AParam& mgr_param,
                            mtk::hal3a::mgr3a::CacInfo* const info_out) {
  MY_LOGD("CacMgrAdapt::Config");
  auto& idx = mgr_param.comm->sensor_idx;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& config_out = info_out->cac_config;
  // Sensor crop size
  SensorCropWinInfo rSensorCropInfo =
      sensor_init_dynamic_info.by_sensor_mode_info[config.sensor_mode]
          .crop_info;
  config_out.full_w = rSensorCropInfo.full_w;
  config_out.full_h = rSensorCropInfo.full_h;
  config_out.x0_offset = rSensorCropInfo.x0_offset;
  config_out.y0_offset = rSensorCropInfo.y0_offset;
  config_out.w0_size = rSensorCropInfo.w0_size;
  config_out.h0_size = rSensorCropInfo.h0_size;
  config_out.scale_w = rSensorCropInfo.scale_w;
  config_out.scale_h = rSensorCropInfo.scale_h;
  config_out.x1_offset = rSensorCropInfo.x1_offset;
  config_out.y1_offset = rSensorCropInfo.y1_offset;
  config_out.w1_size = rSensorCropInfo.w1_size;
  config_out.h1_size = rSensorCropInfo.h1_size;
  config_out.x2_tg_offset = rSensorCropInfo.x2_tg_offset;
  config_out.y2_tg_offset = rSensorCropInfo.y2_tg_offset;
  config_out.w2_tg_size = rSensorCropInfo.w2_tg_size;
  config_out.h2_tg_size = rSensorCropInfo.h2_tg_size;

  // mapping info
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  config_out.eSensorDev = dev;
  config_out.mapping_info = mgr_param.db_key;

  CacMgrIf* cac_mgr = CacMgrIf::GetInstance(idx);
  if (cac_mgr)
    cac_mgr->Config(config_out);
  return 0;
}

int32_t CacMgrAdapt::Pause(const Mgr3AParam& /*mgr_param*/,
                           mtk::hal3a::mgr3a::CacInfo* const /*info_out*/) {
  return 0;
}

int32_t CacMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                            const Mgr3AParam& mgr_param,
                            mtk::hal3a::mgr3a::CacInfo* const info_out) {
  MY_LOGD("CacMgrAdapt::LightWeightReConfig");
  auto& idx = mgr_param.comm->sensor_idx;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& config_out = info_out->cac_config;
  // Sensor crop size
  SensorCropWinInfo rSensorCropInfo =
      sensor_init_dynamic_info.by_sensor_mode_info[config.sensor_mode]
          .crop_info;
  config_out.full_w = rSensorCropInfo.full_w;
  config_out.full_h = rSensorCropInfo.full_h;
  config_out.x0_offset = rSensorCropInfo.x0_offset;
  config_out.y0_offset = rSensorCropInfo.y0_offset;
  config_out.w0_size = rSensorCropInfo.w0_size;
  config_out.h0_size = rSensorCropInfo.h0_size;
  config_out.scale_w = rSensorCropInfo.scale_w;
  config_out.scale_h = rSensorCropInfo.scale_h;
  config_out.x1_offset = rSensorCropInfo.x1_offset;
  config_out.y1_offset = rSensorCropInfo.y1_offset;
  config_out.w1_size = rSensorCropInfo.w1_size;
  config_out.h1_size = rSensorCropInfo.h1_size;
  config_out.x2_tg_offset = rSensorCropInfo.x2_tg_offset;
  config_out.y2_tg_offset = rSensorCropInfo.y2_tg_offset;
  config_out.w2_tg_size = rSensorCropInfo.w2_tg_size;
  config_out.h2_tg_size = rSensorCropInfo.h2_tg_size;

  // mapping info
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  config_out.eSensorDev = dev;
  config_out.mapping_info = mgr_param.db_key;

  CacMgrIf* cac_mgr = CacMgrIf::GetInstance(idx);
  if (cac_mgr)
    cac_mgr->Config(config_out);
  return 0;
}

int32_t CacMgrAdapt::Resume(const Mgr3AParam& /*mgr_param*/,
                            mtk::hal3a::mgr3a::CacInfo* const /*info_out*/) {
  return 0;
}


int32_t CacMgrAdapt::Start(const mtk_3a_start& start,
                           const Mgr3AParam& mgr_param,
                           mtk::hal3a::mgr3a::CacInfo* const info_out) {
  MY_LOGD("CacMgrAdapt::Start");
  return 0;
}

int32_t CacMgrAdapt::SetParams(const mtk_3a_param& param,
                               const Mgr3AParam& mgr_param,
                               mtk::hal3a::mgr3a::CacInfo* const info_out) {
  auto& input_out = info_out->cac_input;

  mgr_param._3a_output->cac.ReLoadInfo();

  // Stagger & Seamless Per-Frame SensorMode Change
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  SensorCropWinInfo rSensorCropInfo =
      sensor_init_dynamic_info.by_sensor_mode_info[
               param.fast_switch_param.sensor_mode].crop_info;
  input_out.full_w = rSensorCropInfo.full_w;
  input_out.full_h = rSensorCropInfo.full_h;
  input_out.x0_offset = rSensorCropInfo.x0_offset;
  input_out.y0_offset = rSensorCropInfo.y0_offset;
  input_out.w0_size = rSensorCropInfo.w0_size;
  input_out.h0_size = rSensorCropInfo.h0_size;
  input_out.scale_w = rSensorCropInfo.scale_w;
  input_out.scale_h = rSensorCropInfo.scale_h;
  input_out.x1_offset = rSensorCropInfo.x1_offset;
  input_out.y1_offset = rSensorCropInfo.y1_offset;
  input_out.w1_size = rSensorCropInfo.w1_size;
  input_out.h1_size = rSensorCropInfo.h1_size;
  input_out.x2_tg_offset = rSensorCropInfo.x2_tg_offset;
  input_out.y2_tg_offset = rSensorCropInfo.y2_tg_offset;
  input_out.w2_tg_size = rSensorCropInfo.w2_tg_size;
  input_out.h2_tg_size = rSensorCropInfo.h2_tg_size;

  // mapping info
  input_out.mapping_info = mgr_param.db_key;

  auto& idx = mgr_param.comm->sensor_idx;
  CacMgrIf* cac_mgr = CacMgrIf::GetInstance(idx);
  if (cac_mgr)
    cac_mgr->SetParam(input_out);

  return 0;
}

int32_t CacMgrAdapt::Calculate(const mtk_3a_request& request,
                               const Mgr3AParam& mgr_param,
                               mtk::hal3a::mgr3a::CacInfo* const info_out) {
  auto& calc_out = info_out->cac_calc;
  auto& idx = mgr_param.comm->sensor_idx;
  calc_out.request_id = mgr_param.request_id;

  if (mock_mode == 0) {
    // AWB Info
    uint64_t id = 0;
    awb_output_ctrl::Value awb_out = {};
    auto ret = mgr_param._3a_output->awb.ReadLast(id, awb_out);
    if (ret != 0) {
      MY_LOGE("[%s:%d] Fail to get AWB last data!", __FUNCTION__, __LINE__);
      return 0;
    }
    auto awb_info =
        reinterpret_cast<const awb_output_info*>(awb_out.sp_vec->data());

    // AF Info
    id = 0;
    af_output_ctrl::Value af_out = {};
    ret = mgr_param._3a_output->af.ReadLast(id, af_out);
    if (ret != 0) {
      MY_LOGE("[%s:%d] Fail to get AF last data!", __FUNCTION__, __LINE__);
      return 0;
    }
    auto af_info =
        reinterpret_cast<const af_output_info*>(af_out.sp_vec->data());

    calc_out.awb_gain_i4B = awb_info->awb_isp_info.awbgain_nopref.i4B;
    calc_out.awb_gain_i4G = awb_info->awb_isp_info.awbgain_nopref.i4G;
    calc_out.awb_gain_i4R = awb_info->awb_isp_info.awbgain_nopref.i4R;
    calc_out.motor_info_current_pos = af_info->res_lens_position;
    calc_out.motor_info_macro_pos = af_info->dafinfo_dac_marco;
    calc_out.motor_info_inf_pos = af_info->dafinfo_dac_inf;
  }

  CacMgrIf* cac_mgr = CacMgrIf::GetInstance(idx);
  if (cac_mgr)
    cac_mgr->Calculate(calc_out);

  return 0;
}

int32_t CacMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                             const mtk_result_event& mgr_event,
                             cac_output_ctrl* const out) {
  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    cac_output_ctrl::Key key_t = {};
    cac_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    cac_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  uniq_ptr.get()->resize(sizeof(cac_output_info));

  struct cac_camsys_info camsys_info = {0};
  camsys_info.is_change = mgr_event.is_camsys_change;
  camsys_info.frz_width = mgr_event.camsys_info.size_after_frz.width;
  camsys_info.frz_height = mgr_event.camsys_info.size_after_frz.height;

  CacMgrIf* cac_mgr = CacMgrIf::GetInstance(idx);
  if (cac_mgr)
    cac_mgr->GetResult(uniq_ptr.get(), camsys_info);
  bool is_final = mgr_param.update_partial_result ? false : true;
  cac_output_ctrl::Key key = { .enq_id = std::nullopt,
                               .uniq_id = req_id, .is_final = is_final };
  out->Write(key, std::move(uniq_ptr));

  return 0;
}

int32_t CacMgrAdapt::Stop(const mtk_3a_stop& stop,
                          const Mgr3AParam& mgr_param,
                          mtk::hal3a::mgr3a::CacInfo* const info_out) {
  MY_LOGD("CacMgrAdapt::Stop");
  cac_output_ctrl& output_ctrl = mgr_param._3a_output->cac;
  output_ctrl.clearQueue();

  return 0;
}

int32_t CacMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                            const Mgr3AParam& mgr_param,
                            mtk::hal3a::mgr3a::CacInfo* const info_out) {
  MY_LOGD("CacMgrAdapt::Uninit");
  return 0;
}

int32_t CacMgrAdapt::FastSwitchTransform(const mtk_3a_param& param,
                            const Mgr3AParam& mgr_param,
                            mtk::hal3a::mgr3a::CacInfo* const info_out,
                            cac_output_ctrl* const out) {
  // CacMgrAdapt::SetParams
  auto& fast_switch_out = info_out->cac_fast_switch;

  // Stagger & Seamless Per-Frame SensorMode Change
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  SensorCropWinInfo rSensorCropInfo =
      sensor_init_dynamic_info.by_sensor_mode_info[
               param.fast_switch_param.sensor_mode].crop_info;
  fast_switch_out.full_w = rSensorCropInfo.full_w;
  fast_switch_out.full_h = rSensorCropInfo.full_h;
  fast_switch_out.x0_offset = rSensorCropInfo.x0_offset;
  fast_switch_out.y0_offset = rSensorCropInfo.y0_offset;
  fast_switch_out.w0_size = rSensorCropInfo.w0_size;
  fast_switch_out.h0_size = rSensorCropInfo.h0_size;
  fast_switch_out.scale_w = rSensorCropInfo.scale_w;
  fast_switch_out.scale_h = rSensorCropInfo.scale_h;
  fast_switch_out.x1_offset = rSensorCropInfo.x1_offset;
  fast_switch_out.y1_offset = rSensorCropInfo.y1_offset;
  fast_switch_out.w1_size = rSensorCropInfo.w1_size;
  fast_switch_out.h1_size = rSensorCropInfo.h1_size;
  fast_switch_out.x2_tg_offset = rSensorCropInfo.x2_tg_offset;
  fast_switch_out.y2_tg_offset = rSensorCropInfo.y2_tg_offset;
  fast_switch_out.w2_tg_size = rSensorCropInfo.w2_tg_size;
  fast_switch_out.h2_tg_size = rSensorCropInfo.h2_tg_size;

  // mapping info
  fast_switch_out.mapping_info = mgr_param.db_key;

  // CacMgrAdapt::Calculate
  fast_switch_out.request_id = mgr_param.request_id;

  if (mock_mode == 0) {
    // AWB Info
    uint64_t id = 0;
    awb_output_ctrl::Value awb_out = {};
    auto ret = mgr_param._3a_output->awb.ReadLast(id, awb_out);
    if (ret != 0) {
      MY_LOGE("[%s:%d] Fail to get AWB last data!", __FUNCTION__, __LINE__);
      return 0;
    }
    auto awb_info =
        reinterpret_cast<const awb_output_info*>(awb_out.sp_vec->data());

    // AF Info
    id = 0;
    af_output_ctrl::Value af_out = {};
    ret = mgr_param._3a_output->af.ReadLast(id, af_out);
    if (ret != 0) {
      MY_LOGE("[%s:%d] Fail to get AF last data!", __FUNCTION__, __LINE__);
      return 0;
    }
    auto af_info =
        reinterpret_cast<const af_output_info*>(af_out.sp_vec->data());

    fast_switch_out.awb_gain_i4B = awb_info->awb_isp_info.awbgain_nopref.i4B;
    fast_switch_out.awb_gain_i4G = awb_info->awb_isp_info.awbgain_nopref.i4G;
    fast_switch_out.awb_gain_i4R = awb_info->awb_isp_info.awbgain_nopref.i4R;
    fast_switch_out.motor_info_current_pos = af_info->res_lens_position;
    fast_switch_out.motor_info_macro_pos = af_info->dafinfo_dac_marco;
    fast_switch_out.motor_info_inf_pos = af_info->dafinfo_dac_inf;
  }

  // CacMgrAdapt::GetInfo
  auto& req_id = mgr_param.request_id;
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  uniq_ptr.get()->resize(sizeof(cac_output_info));

  auto& idx = mgr_param.comm->sensor_idx;
  CacMgrIf* cac_mgr = CacMgrIf::GetInstance(idx);
  if (cac_mgr)
    cac_mgr->FastSwitch(fast_switch_out, uniq_ptr.get());
  out->Write(req_id, std::move(uniq_ptr));

  return 0;
}
