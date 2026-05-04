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
#define LOG_TAG "Ai3aMgrAdapt"

#include <mgr_3a_adapter/Ai3aMgrAdapt.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

static int32_t mock_mode = 0;
static uint64_t ai3ao_release_id = 0;
static int32_t default_dump = 0xFF;

CAM_ULOG_DECLARE_MODULE_ID(MOD_AISEG_BASIC);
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

// using namespace mtk::hal3a;
// using namespace std;

static int32_t ai3a_enable = 0;
uint64_t ai3ao_req_id = 0;
static int32_t is_subsample = 0;
int32_t is_skipAI3A = 0;

int32_t Ai3aMgrAdapt::GetStaticInfo(const uint32_t idx,
                                    ai3a_static_info& static_info) {
  IAi3aMgr::GetInstance().GetStaticInfo(idx, &static_info);
  ai3a_enable = static_info.ai3a_enable;
  MY_LOGD("[aiseg] enable(%d) format(%d) w/h(%d/%d) stride(%d) depth(%d)",
   static_info.ai3a_enable, static_info.ai3ao_format,
   static_info.aiseg_width, static_info.aiseg_height,
   static_info.aiseg_stride_size, static_info.ai3ao_depth);

  return 0;
}

int32_t Ai3aMgrAdapt::Init(const mtk_3a_init& init,
                           const Mgr3AParam& mgr_param,
                           Ai3aInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& init_out = info_out->ai3a_init;

  mock_mode = init.mock_mode;
  // mock_mode = NSCam::Utils::Properties::property_get_int32
  // ("vendor.debug.awb_mgr.mockmode.enable", 0);

  MY_LOGD("[%d] init", idx);
  init_out.sensor_idx = idx;
  init_out.sensor_dev = dev;
  if (!ai3a_enable) {
    MY_LOGD("[%d] ai3a is disabled", idx);
    AAA_TRACE_D("AI3A_MEdbInit");
    IAi3aMgr::GetInstance().MEdbInit(idx, init_out);
    AAA_TRACE_END_D;
    return 0;
  }
  IAi3aMgr::GetInstance().Init(idx, init_out);

  return 0;
}

int32_t Ai3aMgrAdapt::Config(const mtk_3a_config& config,
                             const Mgr3AParam& mgr_param,
                             Ai3aInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->ai3a_config;

/*
  if (!ai3a_enable) {
    MY_LOGD("[%d] ai3a is disabled", idx);
    return 0;
  }
*/
  MY_LOGD("[%d] is_subsample_mode(%d) tg_size(%d/%d) aov_en(%d) "
    "sensor_orientation(%d) facing(%d)\n",
    idx, config.is_subsample_mode, config.tg_width, config.tg_height,
    config.aov_enable,
    config.orientation.sensor_orientation, config.orientation.facing);

  is_subsample = config.is_subsample_mode;

  config_out.aov_enable = config.aov_enable;
  config_out.tg_size_w = config.tg_width;
  config_out.tg_size_h = config.tg_height;
  config_out.sensor_ori = config.orientation.sensor_orientation;
  config_out.facing = config.orientation.facing;

  IAi3aMgr::GetInstance().Config(idx, config_out);

  return 0;
}

int32_t Ai3aMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        Ai3aInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->ai3a_config;

  if (!ai3a_enable) {
    MY_LOGD("[%d] ai3a is disabled", idx);
    return 0;
  }

  MY_LOGD("[%d] tg_size(%d/%d)\n",
  idx, config.tg_width, config.tg_height);

  config_out.tg_size_w = config.tg_width;
  config_out.tg_size_h = config.tg_height;

  IAi3aMgr::GetInstance().LightWeightReConfig(idx, config_out);
  return 0;
}


int32_t Ai3aMgrAdapt::Start(const mtk_3a_start& start,
                            const Mgr3AParam& mgr_param,
                            Ai3aInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& start_out = info_out->ai3a_start;

  // DB key
  start_out.db_sensor_id =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  start_out.db_action = mgr_param.db_key.eAction;
  start_out.db_project = mgr_param.db_key.eProject;
  start_out.db_sensor_mode = mgr_param.db_key.eSensorMode;
  start_out.db_custom_00 = mgr_param.db_key.eCustom;
  start_out.db_app = mgr_param.db_key.eApp;
  start_out.db_handle = mgr_param.db.m_FeatureHandle;
  start_out.db_camera_module = mgr_param.db_key.eCameraModule;
  start_out.db_sensor_feature = mgr_param.db_key.eSensorFeature;
  start_out.db_custom_feature = mgr_param.db_key.eCustomFeature;
  start_out.db_app_size = 0;
  start_out.db_path = mgr_param.comm->db_path;
  if (NULL == start_out.db_path) {
    MY_LOGE("[%s:%d] sensor_id(0x%x) db path from mgr_param is NULL",
      __FUNCTION__, __LINE__, idx);
  }

  MY_LOGD("[%d][DB_key] sensor_id(0x%x) action(%d) project(%d)"
   " sensor_mode(%d) custom_00(%d) app(%d)"
   " cameramodule(%d) sensorfeature(%d) customfeature(%d)\n", idx,
   start_out.db_sensor_id, start_out.db_action,
   start_out.db_project, start_out.db_sensor_mode,
   start_out.db_custom_00, start_out.db_app,
   start_out.db_camera_module, start_out.db_sensor_feature,
   start_out.db_custom_feature);

  if (!ai3a_enable) {
    // MY_LOGD("[%d] ai3a is disabled", idx);
    AAA_TRACE_D("AI3A_MEStart");
    IAi3aMgr::GetInstance().MEStart(idx, start_out);
    AAA_TRACE_END_D;
    return 0;
  }

  IAi3aMgr::GetInstance().Start(idx, start_out);

  return 0;
}

int32_t Ai3aMgrAdapt::SetParams(const mtk_3a_param& param,
                                const Mgr3AParam& mgr_param,
                                Ai3aInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input_out = info_out->ai3a_input;
  auto& calc_out = info_out->ai3a_calc;

  // if (!ai3a_enable) {
  //   return 0;
  // }

  if (mock_mode == 1) {
    return 0;
  }

  mgr_param._3a_output->ai3a.ReLoadInfo();

  if ((is_subsample == 1) && (param.subsample_sync_info == 0)) {
    is_skipAI3A = 1;
      return 0;
  } else {
    is_skipAI3A = 0;
  }

  calc_out.magic_num = param.request_id;
  input_out.master_idx = param.awb_master_idx;
  input_out.max_fps = param.ae_max_fps;

  if (is_subsample == 1) {
    input_out.max_fps = param.ae_max_fps / 2;
  } else {
    input_out.max_fps = param.ae_max_fps;
  }

  input_out.tg_size_w = param.fast_switch_param.tg_size.w;
  input_out.tg_size_h = param.fast_switch_param.tg_size.h;

  // get FDinfo
  input_out.fd_enable = param.is_fd_enable;
  MtkCameraFaceMetadata faces_t = param.faces;
  input_out.faces = reinterpret_cast<void*>(&faces_t);

  MY_LOGD("[%d] magic_num (%d) masteridx(%d) max_fps(%d) tg_size(%d/%d) "
  "[FD] enable(%d)",
  idx, calc_out.magic_num, input_out.master_idx, input_out.max_fps,
  input_out.tg_size_w, input_out.tg_size_h,
  input_out.fd_enable);

  IAi3aMgr::GetInstance().SetParam(idx, input_out);

  return 0;
}

void Ai3aMgrAdapt::parseMeData(MINTPTR pSrc, MINTPTR pDst) {
  mtk::hal3a::v1_0::mtk_me_buf_info* pSrcData =
    reinterpret_cast<mtk::hal3a::v1_0::mtk_me_buf_info*>(pSrc);
  ai3a_me_buf_info_t* pMEData = reinterpret_cast<ai3a_me_buf_info_t*>(pDst);

  pMEData->p_buf = pSrcData->p_buf;
  pMEData->fd = pSrcData->fd;
  pMEData->buf_size = pSrcData->buf_size;
  pMEData->buf_strides = pSrcData->buf_strides;
  pMEData->data_width = pSrcData->data_width;
  pMEData->data_height = pSrcData->data_height;
}

int32_t Ai3aMgrAdapt::Calculate(const mtk_3a_request& request,
                                const Mgr3AParam& mgr_param,
                                Ai3aInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& comm = mgr_param.comm;
  auto& calc_out = info_out->ai3a_calc;
  auto& input_out = info_out->ai3a_input;
  auto& config_out = info_out->ai3a_config;

  // if (!ai3a_enable) {
  //   return 0;
  // }

  if ((mock_mode == 1) || (is_skipAI3A == 1)) {
    ai3ao_release_id = request.buf_info.request_id;
    MY_LOGD("[skip] ai3ao_release_id(%#lx)-mock(%d) is_skipAI3A(%d)",
      ai3ao_release_id, mock_mode, is_skipAI3A);
    return 0;
  }

  AAA_TRACE_D("get_ae_output");
  uint64_t id = 0;
  ae_output_ctrl::Value ae_out = {};
  auto ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ae_info = reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());

  calc_out.sensor_idx = idx;
  calc_out.master_idx = input_out.master_idx;

  calc_out.iso = ae_info->sensor_param.u4Sensitivity;
  calc_out.exposure_time = ae_info->ae_update_info.u8FrameDuration_ns / 1000;
  AAA_TRACE_END_D;

  // get awb output
  id = 0;
  awb_output_ctrl::Value awb_out = {};
  ret = mgr_param._3a_output->awb.ReadLast(id, awb_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AWB last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto awb_info = reinterpret_cast<const awb_output_info*>
                  (awb_out.sp_vec->data());
  calc_out.cache_enable = awb_info->cache_enable;
  calc_out.cache_hit = awb_info->cache_hit;

  AAA_TRACE_D("AI3A_get_seg_info");
  // Seg info
  calc_out.seg_info.ai3ao_req_id = request.buf_info.request_id;
  calc_out.seg_info.ai3ao_buf = request.ai3ao_buf.buf;
  calc_out.seg_info.ai3ao_fd = request.ai3ao_buf.fd;
  calc_out.seg_info.ai3ao_cfg.crop_rect_x = request.buf_info.crop_rect_x;
  calc_out.seg_info.ai3ao_cfg.crop_rect_y = request.buf_info.crop_rect_y;
  calc_out.seg_info.ai3ao_cfg.crop_rect_width =
   request.buf_info.crop_rect_width;
  calc_out.seg_info.ai3ao_cfg.crop_rect_height =
   request.buf_info.crop_rect_height;

  stt_output_ctrl::Value stt_out = {};
  ret = mgr_param._3a_output->stt.ReadLast(id, stt_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get STT last data!", __FUNCTION__, __LINE__);
    return 0;
  }

  auto stt_info = reinterpret_cast<const stt_output_info*>
                  (stt_out.sp_vec->data());
  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] stt buf is null !", __FUNCTION__, __LINE__);
    return 0;
  }

  if (!request.stt_buf.buf->ae_awb_stats_enabled) {
    MY_LOGE("[%s:%d] aao is not enabled !", __FUNCTION__, __LINE__);
    return 0;
  }

  // ME info
  calc_out.r_avg_sum = stt_info->stt_isp_info.r_avg_sum;
  calc_out.gr_avg_sum = stt_info->stt_isp_info.gr_avg_sum;
  calc_out.gb_avg_sum = stt_info->stt_isp_info.gb_avg_sum;
  calc_out.b_avg_sum = stt_info->stt_isp_info.b_avg_sum;

  auto me_info = reinterpret_cast<const ai3a_me_result_t*>
                  (&(request.me_result));
  if (me_info->is_valid) {
    calc_out.ME_info.is_valid = me_info->is_valid;
    calc_out.ME_info.mag_num = me_info->mag_num;
    calc_out.ME_info.time_stamp = me_info->time_stamp;
    MY_LOGD("[UpdateME] is_valid: %d, mag_num: %d",
       me_info->is_valid, me_info->mag_num);
    parseMeData(reinterpret_cast<MINTPTR>(&(me_info->mei_L1)),
      reinterpret_cast<MINTPTR>(&(calc_out.ME_info.mei_L1)));
    parseMeData(reinterpret_cast<MINTPTR>(&(me_info->mv_L0)),
      reinterpret_cast<MINTPTR>(&(calc_out.ME_info.mv_L0)));
    parseMeData(reinterpret_cast<MINTPTR>(&(me_info->mv_L1)),
      reinterpret_cast<MINTPTR>(&(calc_out.ME_info.mv_L1)));
    parseMeData(reinterpret_cast<MINTPTR>(&(me_info->conf)),
      reinterpret_cast<MINTPTR>(&(calc_out.ME_info.conf)));
    parseMeData(reinterpret_cast<MINTPTR>(&(me_info->fmb_L0)),
      reinterpret_cast<MINTPTR>(&(calc_out.ME_info.fmb_L0)));
  } else {
    MY_LOGD("[UpdateME] ME result is NULL\n");
  }
  AAA_TRACE_END_D;

  if (!ai3a_enable) {
    if (me_info->is_valid) {
      AAA_TRACE_D("AI3A_ME_run");
      IAi3aMgr::GetInstance().MEInit(idx, calc_out);
      IAi3aMgr::GetInstance().MERun(idx, calc_out);
      AAA_TRACE_END_D;
    }
    return 0;
  }

  uint32_t awb_qbn = request.stt_buf.buf->ae_awb_stats.awb_qbn_acc;
  calc_out.aao_info.aao_magic_num = stt_info->magic_num;
  calc_out.aao_info.hls_raw_data = stt_info->raw_stat;
  calc_out.aao_info.sp = stt_out.sp_vec;
  calc_out.aao_info.window_num_x = awb_info->awb_stat_config.windownum_x;
  calc_out.aao_info.window_num_y = awb_info->awb_stat_config.windownum_y;
  calc_out.aao_info.aao_stride = awb_info->aao_stride;
  calc_out.aao_info.linear_mode = awb_info->awb_stat_config.stat_mode;

  calc_out.aao_info.aao_size_w =
      (request.stt_buf.buf->pipeline_config.core_data_size.width >> awb_qbn);
  calc_out.aao_info.aao_size_h =
      request.stt_buf.buf->pipeline_config.core_data_size.height;

  // p1ggm_info
  calc_out.p1ggm_info.light_value_x10 =
      ae_info->ae_output_isp_info.i4LightValue_x10;

  calc_out.p1ggm_info.ae_stable = ae_info->ae_update_info.bAEStable;

  calc_out.sensor_ori = config_out.sensor_ori;
  calc_out.facing = config_out.facing;

  MY_LOGD("[%d][stt] aao(0x%p) win_num x/y(%d/%d) aao_stride(%d) linear(%d)"
    " aaosize(%d/%d) awb_qbn(%d) "
    "masteridx(%d) ai3ao_req_id(%lu) ai3ao_buf(0x%p) ai3ao_fd(%d) "
    "crop_rect x/y(%d/%d) crop_rect w/h(%d/%d)",
  idx,
  calc_out.aao_info.hls_raw_data,
  calc_out.aao_info.window_num_x, calc_out.aao_info.window_num_y,
  calc_out.aao_info.aao_stride, calc_out.aao_info.linear_mode,
  calc_out.aao_info.aao_size_w, calc_out.aao_info.aao_size_h, awb_qbn,
  calc_out.master_idx,
  calc_out.seg_info.ai3ao_req_id,
  calc_out.seg_info.ai3ao_buf,
  calc_out.seg_info.ai3ao_fd,
  calc_out.seg_info.ai3ao_cfg.crop_rect_x,
  calc_out.seg_info.ai3ao_cfg.crop_rect_y,
  calc_out.seg_info.ai3ao_cfg.crop_rect_width,
  calc_out.seg_info.ai3ao_cfg.crop_rect_height);

  AAA_TRACE_D("AI3A_calculation");
  IAi3aMgr::GetInstance().DoCalculation(idx, calc_out);
  AAA_TRACE_END_D;
  return 0;
}

int32_t Ai3aMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                              const mtk_result_event& mgr_event,
                              ai3a_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;

  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    ai3a_output_ctrl::Key key_t = {};
    ai3a_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    ai3a_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();

  if (!ai3a_enable) {
    // MY_LOGD("[%d] ai3a is disabled", idx);
    uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    GetMockModeResult(idx, uniq_ptr.get());
    bool is_final = mgr_param.update_partial_result ? false : true;
    ai3a_output_ctrl::Key key = { .enq_id = std::nullopt,
                                  .uniq_id = req_id, .is_final = is_final };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  } else if ((mock_mode == 1) || (is_skipAI3A == 1)) {
    uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    GetMockModeResult(idx, uniq_ptr.get());
    bool is_final = mgr_param.update_partial_result ? false : true;
    ai3a_output_ctrl::Key key = { .enq_id = std::nullopt,
                                  .uniq_id = req_id, .is_final = is_final };
    out->Write(key, std::move(uniq_ptr));
    return 0;
  }
  AAA_TRACE_D("AI3A_GetInfo");
  IAi3aMgr::GetInstance().GetResult(idx, uniq_ptr.get());
  bool is_final = mgr_param.update_partial_result ? false : true;
  ai3a_output_ctrl::Key key = { .enq_id = std::nullopt,
                                .uniq_id = req_id, .is_final = is_final };
  out->Write(key, std::move(uniq_ptr));
  AAA_TRACE_END_D;
  return 0;
}

int32_t Ai3aMgrAdapt::Stop(const mtk_3a_stop& stop,
                           const Mgr3AParam& mgr_param,
                           Ai3aInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& stop_out = info_out->ai3a_stop;
  ai3a_output_ctrl& output_ctrl = mgr_param._3a_output->ai3a;

  if (!ai3a_enable) {
    // MY_LOGD("[%d] ai3a is disabled", idx);
    MY_LOGD("[%d] MEStop", idx);
    AAA_TRACE_D("AI3A_MEStop");
    IAi3aMgr::GetInstance().MEStop(idx, stop_out);
    AAA_TRACE_END_D;
    return 0;
  }

  MY_LOGD("[%d] stop", idx);
  IAi3aMgr::GetInstance().Stop(idx, stop_out);
  output_ctrl.clearQueue();

  return 0;
}

int32_t Ai3aMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                             const Mgr3AParam& mgr_param,
                             Ai3aInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& uninit_out = info_out->ai3a_uninit;
  MY_LOGD("[%d] uninit", idx);

  if (!ai3a_enable) {
    MY_LOGD("ai3a is disabled");
    return 0;
  }

  IAi3aMgr::GetInstance().Uninit(idx, uninit_out);

  return 0;
}

int32_t Ai3aMgrAdapt::GetMockModeResult(int32_t idx,
  std::vector<uint8_t>* const output) {
  output->resize(sizeof(ai3a_output_info));
  auto p = reinterpret_cast<ai3a_output_info*>(output->data());

  if (ai3ao_release_id != 0) {
    p->ai3ao_info.ai3ao_release_id[0] = ai3ao_release_id;
    MY_LOGD("ai3ao_release_id(%#lx)", ai3ao_release_id);
  }

  p->sa_output.sa_buf = &(default_dump);
  p->sa_output.sa_dumpsize = sizeof(int32_t);
  p->ga_output.ga_buf = &(default_dump);
  p->ga_output.ga_bufsize = sizeof(int32_t);
  p->fs_output.fs_buf = &(default_dump);
  p->fs_output.fs_dumpsize = sizeof(int32_t);

  // for AISeg
  ai3a_isp_info_t ai3a_isp_info = {};
  IAi3aMgr::GetInstance().getAi3aIspInfo(idx, ai3a_isp_info);
  p->ai3a_isp_info.segcache_hit = ai3a_isp_info.segcache_hit;
  p->ai3a_isp_info.motionpixel = ai3a_isp_info.motionpixel;
  p->ai3a_isp_info.me_valid = ai3a_isp_info.me_valid;
  p->ai3a_isp_info.sensor_ori = ai3a_isp_info.sensor_ori;
  p->ai3a_isp_info.facing = ai3a_isp_info.facing;

  return 0;
}

int32_t Ai3aMgrAdapt::GetFastSwitchResult(const mtk_3a_param& param,
                      std::vector<uint8_t>* const output) {
  output->resize(sizeof(ai3a_output_info));
  auto p = reinterpret_cast<ai3a_output_info*>(output->data());

  p->sa_output.sa_buf = &(default_dump);
  p->sa_output.sa_dumpsize = sizeof(int32_t);
  p->ga_output.ga_buf = &(default_dump);
  p->ga_output.ga_bufsize = sizeof(int32_t);
  p->fs_output.fs_buf = &(default_dump);
  p->fs_output.fs_dumpsize = sizeof(int32_t);

  p->ai3ao_info.ai3ao_cfg.crop_rect_x = 0;
  p->ai3ao_info.ai3ao_cfg.crop_rect_y = 0;
  p->ai3ao_info.ai3ao_cfg.crop_rect_width = param.fast_switch_param.tg_size.w;
  p->ai3ao_info.ai3ao_cfg.crop_rect_height = param.fast_switch_param.tg_size.h;

  MY_LOGD("crop_size(%d/%d/%d/%d)",
  p->ai3ao_info.ai3ao_cfg.crop_rect_x,
  p->ai3ao_info.ai3ao_cfg.crop_rect_y,
  p->ai3ao_info.ai3ao_cfg.crop_rect_width,
  p->ai3ao_info.ai3ao_cfg.crop_rect_height);

  return 0;
}

int32_t Ai3aMgrAdapt::Pause(const Mgr3AParam& mgr_param,
  Ai3aInfo* const info_out) {
  return 0;
}

int32_t Ai3aMgrAdapt::Resume(const Mgr3AParam& mgr_param,
  Ai3aInfo* const info_out) {
  return 0;
}

int32_t Ai3aMgrAdapt::FastSwitchTransform(const mtk_3a_param& param,
                      const Mgr3AParam& mgr_param,
                      Ai3aInfo* const info_out,
                      ai3a_output_ctrl* const out) {
  auto& req_id = mgr_param.request_id;
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();

  AAA_TRACE_D("AWB_FastSwitchTransform");
  uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  GetFastSwitchResult(param, uniq_ptr.get());
  out->Write(req_id, std::move(uniq_ptr));
  AAA_TRACE_END_D;

  return 0;
}

