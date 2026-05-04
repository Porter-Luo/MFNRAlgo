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
#define LOG_TAG "OfflineAWBAdapt"

#include <string>

#include "mgr_3a_adapter/AwbMgrAdapt.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

static int32_t aiseg_en = 0;
CAM_ULOG_DECLARE_MODULE_ID(MOD_AWB_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)

int32_t AwbMgrAdapt::OfflineAWB(const offline_awb_in_t& in,
                                offline_awb_out_t* out) {
  CAM_TRACE_BEGIN("OfflineAWB");
  AwbInfo offline_awb_info;
  memset(&offline_awb_info, 0, sizeof(AwbInfo));
  const offline_info_t *pinfo = reinterpret_cast<const offline_info_t*>
                                    (in.p_offline_info->data);

  MY_LOGD("OfflineAWBThread+\n");
  auto& idx = pinfo->sensor_idx;
  // uint32_t offline_idx = SENSOR_IDX_MAX - idx - 1;
  uint32_t offline_idx;
  if ((16 - idx - 1) < 0) {
    MY_LOGE("Get negative offline index!\n");
    offline_idx = 15;
  } else {
    offline_idx = 16 - idx - 1;
  }

  // Init
  offline_awb_info.awb_init.sensor_idx = offline_idx;
  offline_awb_info.awb_init.sensor_dev = pinfo->sensor_dev;
  offline_awb_info.awb_init.is_offline = true;
  offline_awb_info.awb_init.db_path = in.db_path;
  CAM_TRACE_BEGIN("Offline::Init");

  MY_LOGD("[Init] sensor_idx(%d) sensor_dev(%d)\n",
    idx, offline_awb_info.awb_init.sensor_dev);
  awb_Unit units_init[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, &offline_awb_info.awb_init, sizeof(offline_awb_info.awb_init)},
  };
  awb_Group group = {sizeof(units_init) / sizeof(*units_init),
    &units_init[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Init, &group, sizeof(group), NULL, 0);

  CAM_TRACE_END();
  auto& camcal_data_out = offline_awb_info.awb_config.camcal_data;

  camcal_data_out.gain_set_num       = pinfo->cal_aa.gain_set_num;
  camcal_data_out.gold_gain_high.i4R = pinfo->cal_aa.gold_gain_high.i4R;
  camcal_data_out.gold_gain_high.i4G = pinfo->cal_aa.gold_gain_high.i4G;
  camcal_data_out.gold_gain_high.i4B = pinfo->cal_aa.gold_gain_high.i4B;
  camcal_data_out.gold_gain_mid.i4R  = pinfo->cal_aa.gold_gain_mid.i4R;
  camcal_data_out.gold_gain_mid.i4G  = pinfo->cal_aa.gold_gain_mid.i4G;
  camcal_data_out.gold_gain_mid.i4B  = pinfo->cal_aa.gold_gain_mid.i4B;
  camcal_data_out.gold_gain_low.i4R  = pinfo->cal_aa.gold_gain_low.i4R;
  camcal_data_out.gold_gain_low.i4G  = pinfo->cal_aa.gold_gain_low.i4G;
  camcal_data_out.gold_gain_low.i4B  = pinfo->cal_aa.gold_gain_low.i4B;
  camcal_data_out.unit_gain_high.i4R = pinfo->cal_aa.unit_gain_high.i4R;
  camcal_data_out.unit_gain_high.i4G = pinfo->cal_aa.unit_gain_high.i4G;
  camcal_data_out.unit_gain_high.i4B = pinfo->cal_aa.unit_gain_high.i4B;
  camcal_data_out.unit_gain_mid.i4R  = pinfo->cal_aa.unit_gain_mid.i4R;
  camcal_data_out.unit_gain_mid.i4G  = pinfo->cal_aa.unit_gain_mid.i4G;
  camcal_data_out.unit_gain_mid.i4B  = pinfo->cal_aa.unit_gain_mid.i4B;
  camcal_data_out.unit_gain_low.i4R  = pinfo->cal_aa.unit_gain_low.i4R;
  camcal_data_out.unit_gain_low.i4G  = pinfo->cal_aa.unit_gain_low.i4G;
  camcal_data_out.unit_gain_low.i4B  = pinfo->cal_aa.unit_gain_low.i4B;

  MY_LOGD("[%d] GainSetNum(%d) golden: H(%d/%d/%d) M(%d/%d/%d) L(%d/%d/%d) "
    "unit: H(%d/%d/%d) M(%d/%d/%d) L(%d/%d/%d)\n", offline_idx,
    pinfo->cal_aa.gain_set_num, pinfo->cal_aa.gold_gain_high.i4R,
    pinfo->cal_aa.gold_gain_high.i4G, pinfo->cal_aa.gold_gain_high.i4B,
    pinfo->cal_aa.gold_gain_mid.i4R, pinfo->cal_aa.gold_gain_mid.i4G,
    pinfo->cal_aa.gold_gain_mid.i4B, pinfo->cal_aa.gold_gain_low.i4R,
    pinfo->cal_aa.gold_gain_low.i4G, pinfo->cal_aa.gold_gain_low.i4B,
    pinfo->cal_aa.unit_gain_high.i4R, pinfo->cal_aa.unit_gain_high.i4G,
    pinfo->cal_aa.unit_gain_high.i4B, pinfo->cal_aa.unit_gain_mid.i4R,
    pinfo->cal_aa.unit_gain_mid.i4G, pinfo->cal_aa.unit_gain_mid.i4B,
    pinfo->cal_aa.unit_gain_low.i4R, pinfo->cal_aa.unit_gain_low.i4G,
    pinfo->cal_aa.unit_gain_low.i4B);
  aiseg_en = NSCam::Utils::Properties::property_get_int32
    ("vendor.debug.awb.aiseg.enable", MTKCAM_AISEG_SUPPORT);

  // PreConfig
  offline_awb_info.awb_pre_config.window_num_x =
    pinfo->awb_pre_config.window_num_x;
  offline_awb_info.awb_pre_config.window_num_y =
    pinfo->awb_pre_config.window_num_y;
  offline_awb_info.awb_config.db_sensor_id       = pinfo->db_sensor_id;
  offline_awb_info.awb_config.db_action          = in.db_key.eAction;
  offline_awb_info.awb_config.db_project         = in.db_key.eProject;
  offline_awb_info.awb_config.db_sensor_mode     = in.db_key.eSensorMode;
  offline_awb_info.awb_config.db_custom_00       = in.db_key.eCustom;
  offline_awb_info.awb_config.db_app             = in.db_key.eApp;
  offline_awb_info.awb_config.db_camera_module   = in.db_key.eCameraModule;
  offline_awb_info.awb_config.db_sensor_feature  = in.db_key.eSensorFeature;
  offline_awb_info.awb_config.db_custom_feature  = in.db_key.eCustomFeature;
  offline_awb_info.awb_config.db_custom_feature2 = in.db_key.eCustomFeature2;
  offline_awb_info.awb_config.db_feature         = in.db_key.eFeature;
  CAM_TRACE_BEGIN("Offline::PreConfig");

  awb_Unit units_pre_config[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, &offline_awb_info.awb_config, sizeof(offline_awb_info.awb_config)},
    {2, &offline_awb_info.awb_pre_config,
      sizeof(offline_awb_info.awb_pre_config)},
  };
  group = {sizeof(units_pre_config) / sizeof(*units_pre_config),
    &units_pre_config[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
    AWBCtrl_PrepareConfigInfo, &group, sizeof(group), NULL, 0);

  CAM_TRACE_END();
  MY_LOGD("[PreConfig][AAO config] window num x/y(%d/%d)\n",
      offline_awb_info.awb_pre_config.window_num_x,
      offline_awb_info.awb_pre_config.window_num_y);
  // Config
  offline_awb_info.awb_config.sensor_mode    = pinfo->sensor_mode;
  offline_awb_info.awb_config.ae_valid_exp   = pinfo->ae_valid_exp;
  offline_awb_info.awb_config.ae_target_mode = pinfo->ae_target_mode;
  MY_LOGD("[Config][DB_key] sensor_id(0x%x) action(%d) project(%d) "
      "sensor_mode(%d) custom_00(%d) app(%d) camera_module(%d) "
      "sensor_feature(%d) custom_feature(%d) custom_feature2(%d) feature(%d) "
      "[config] ae_target_mode(%d) ae_valid_exp(%d)\n",
      offline_awb_info.awb_config.db_sensor_id,
      offline_awb_info.awb_config.db_action,
      offline_awb_info.awb_config.db_project,
      offline_awb_info.awb_config.db_sensor_mode,
      offline_awb_info.awb_config.db_custom_00,
      offline_awb_info.awb_config.db_app,
      offline_awb_info.awb_config.db_camera_module,
      offline_awb_info.awb_config.db_sensor_feature,
      offline_awb_info.awb_config.db_custom_feature,
      offline_awb_info.awb_config.db_custom_feature2,
      offline_awb_info.awb_config.db_feature,
      offline_awb_info.awb_config.ae_target_mode,
      offline_awb_info.awb_config.ae_valid_exp);
  CAM_TRACE_BEGIN("Offline::Config");

  awb_Unit units_config[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, &offline_awb_info.awb_config, sizeof(offline_awb_info.awb_config)},
  };
  group = {sizeof(units_config) / sizeof(*units_config), &units_config[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Config, &group, sizeof(group), NULL, 0);

  CAM_TRACE_END();
  // Start
  offline_awb_info.awb_start.ai3a_enable = 0;
  offline_awb_info.awb_start.aiseg_enable = aiseg_en;
  MY_LOGD("[Start] ai3a_enable(%d) aiseg_en(%d)\n",
      offline_awb_info.awb_start.ai3a_enable,
      offline_awb_info.awb_start.aiseg_enable);
  CAM_TRACE_BEGIN("Offline::Start");

  awb_Unit units_start[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, &offline_awb_info.awb_start, sizeof(offline_awb_info.awb_start)},
  };
  group = {sizeof(units_start) / sizeof(*units_start), &units_start[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Start, &group, sizeof(group), NULL, 0);

  CAM_TRACE_END();
  // SetParam
  for (int32_t i = 0; i < 2; i++) {
    offline_awb_info.awb_input.color_info[i].enable
      = pinfo->color_info[i].enable;
    offline_awb_info.awb_input.color_info[i].raw.cct
      = pinfo->color_info[i].raw.cct;
    offline_awb_info.awb_input.color_info[i].raw.r = pinfo->color_info[i].raw.r;
    offline_awb_info.awb_input.color_info[i].raw.g = pinfo->color_info[i].raw.g;
    offline_awb_info.awb_input.color_info[i].raw.b = pinfo->color_info[i].raw.b;
    offline_awb_info.awb_input.color_info[i].raw.clear
      = pinfo->color_info[i].raw.clear;
    offline_awb_info.awb_input.color_info[i].raw.wideband
      = pinfo->color_info[i].raw.wideband;
    offline_awb_info.awb_input.color_info[i].raw.ir_ratio
      = pinfo->color_info[i].raw.ir_ratio;
    offline_awb_info.awb_input.color_info[i].raw.x = pinfo->color_info[i].raw.x;
    offline_awb_info.awb_input.color_info[i].raw.y = pinfo->color_info[i].raw.y;
    offline_awb_info.awb_input.color_info[i].raw.lux
      = pinfo->color_info[i].raw.lux;
  }

  offline_awb_info.awb_calc.magic_num       = pinfo->request_id;
  // offline_awb_info.awb_calc.is_dummy_request = 0;
  offline_awb_info.awb_input.awb_lock       = 0;
  offline_awb_info.awb_input.awb_mode       = pinfo->awb_mode;
  offline_awb_info.awb_input.mwb_cct        = pinfo->mwb_cct;
  offline_awb_info.awb_input.zoom_x_offset  = pinfo->prv_crop_region.left;
  offline_awb_info.awb_input.zoom_y_offset  = pinfo->prv_crop_region.top;
  offline_awb_info.awb_input.zoom_width     = (pinfo->prv_crop_region.right -
                                               pinfo->prv_crop_region.left);
  offline_awb_info.awb_input.zoom_height    = (pinfo->prv_crop_region.bottom -
                                               pinfo->prv_crop_region.top);
  offline_awb_info.awb_input.tg_size_w      = pinfo->tg_size_w;
  offline_awb_info.awb_input.tg_size_h      = pinfo->tg_size_h;
  offline_awb_info.awb_input.color_correct_mode = -1;
  offline_awb_info.awb_input.max_fps        = pinfo->ae_max_fps;
  offline_awb_info.awb_input.ae_target_mode = pinfo->ae_target_mode;
  offline_awb_info.awb_input.ae_valid_exp   = pinfo->ae_valid_exp;

  // get FDinfo
  offline_awb_info.awb_input.fd_enable = pinfo->is_fd_enable;
  offline_awb_info.awb_input.fd_ready  = pinfo->is_fd_ready;
  offline_fd_info_t faces_t            = pinfo->AWBFDArea;
  offline_awb_info.awb_input.faces     = reinterpret_cast<void*>(&faces_t);

  offline_awb_info.awb_input.tnc_gtm_curve_domain = pinfo->tnc_gtm_curve_domain;
  for (int32_t i = 0; i < TNC_GTM_SIZE; i++) {
    offline_awb_info.awb_input.tnc_gtm_lftc_y[i] = pinfo->tnc_gtm_lftc_y[i];
  }
  offline_awb_info.awb_input.db_sensor_id        = pinfo->db_sensor_id;
  offline_awb_info.awb_input.db_action           = in.db_key.eAction;
  offline_awb_info.awb_input.db_project          = in.db_key.eProject;
  offline_awb_info.awb_input.db_sensor_mode      = in.db_key.eSensorMode;
  offline_awb_info.awb_input.db_custom_00        = in.db_key.eCustom;
  offline_awb_info.awb_input.db_app              = in.db_key.eApp;
  offline_awb_info.awb_input.db_camera_module    = in.db_key.eCameraModule;
  offline_awb_info.awb_input.db_sensor_feature   = in.db_key.eSensorFeature;
  offline_awb_info.awb_input.db_custom_feature   = in.db_key.eCustomFeature;
  offline_awb_info.awb_input.db_custom_feature2  = in.db_key.eCustomFeature2;
  offline_awb_info.awb_input.db_feature          = in.db_key.eFeature;
  offline_awb_info.awb_input.set_default_pregain = pinfo->awb_default_pregain1;
  CAM_TRACE_BEGIN("Offline::SetParam");

  MY_LOGD("SetParam+\n");
    awb_Unit units_setparam[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, &offline_awb_info.awb_input, sizeof(offline_awb_info.awb_input)},
  };
  group = {sizeof(units_setparam) / sizeof(*units_setparam),
    &units_setparam[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_SetParam, &group, sizeof(group), NULL, 0);

  CAM_TRACE_END();

  // ae info
  offline_awb_info.awb_calc.is_capture       = 1;
  offline_awb_info.awb_calc.scene_lv         = pinfo->scene_lv;
  offline_awb_info.awb_calc.exposure_time    = pinfo->exposure_time;
  offline_awb_info.awb_calc.ae_mid_tone_gain = pinfo->ae_mid_tone_gain;
  offline_awb_info.awb_calc.dgn_gain         = pinfo->dgn_gain;
  // for AI shutter
  offline_awb_info.awb_calc.shutter          = pinfo->shutter;
  offline_awb_info.awb_calc.iso              = pinfo->iso;

  offline_awb_info.awb_calc.stt_num          = pinfo->stt_num;
  offline_awb_info.awb_calc.aao_buf          = NULL;
  offline_awb_info.awb_calc.aao_width        = pinfo->aao_width;
  offline_awb_info.awb_calc.aao_height       = pinfo->aao_height;
  offline_awb_info.awb_calc.sp               = NULL;
  offline_awb_info.awb_calc.fs_sp            = NULL;
  offline_awb_info.awb_calc.p_dbg_info       = in.p_dbg_info;
  offline_awb_info.awb_calc.p_dbg_data       = in.p_dbg_data;
  // HLS
  // hdr ratio base: ISP6s is 100, ISP7 is 1000
  offline_awb_info.awb_calc.hdr_ratio = pinfo->hdr_ratio;
  offline_awb_info.awb_calc.hls_raw_stat =
    reinterpret_cast<const void*>(in.stat);
  // offline_awb_info.awb_calc.hls_raw_stat =
  //   reinterpret_cast<const void*>(pinfo->hls_raw_stat);

  // get aiseg info
  // OffGetAI3AOutput(in, offline_awb_info.awb_calc);

  CAM_TRACE_BEGIN("Offline::Calculate");

  MY_LOGD("[%d][stt]aao(%p) hls(%p) "
          "[ai3a_info][SA]en(%d) buf(%p) valid(%d) [GA]en(%d) buf(%p) "
          "[FS]en(%d) buf(%p) valid(%d) r/g/b/y(%p/%p/%p/%p) "
          "[DB]feature(%d)\n",
          offline_idx, offline_awb_info.awb_calc.aao_buf,
          offline_awb_info.awb_calc.hls_raw_stat,
          offline_awb_info.awb_calc.ai3a_output.sa_output.sa_enable,
          offline_awb_info.awb_calc.ai3a_output.sa_output.sa_buf,
          offline_awb_info.awb_calc.ai3a_output.sa_output.sa_output_valid,
          offline_awb_info.awb_calc.ai3a_output.ga_output.ga_enable,
          offline_awb_info.awb_calc.ai3a_output.ga_output.ga_buf,
          offline_awb_info.awb_calc.ai3a_output.fs_output.fs_enable,
          offline_awb_info.awb_calc.ai3a_output.fs_output.fs_buf,
          offline_awb_info.awb_calc.ai3a_output.fs_output.fs_output_valid,
          offline_awb_info.awb_calc.ai3a_output.fs_output.fs_r_buf,
          offline_awb_info.awb_calc.ai3a_output.fs_output.fs_g_buf,
          offline_awb_info.awb_calc.ai3a_output.fs_output.fs_b_buf,
          offline_awb_info.awb_calc.ai3a_output.fs_output.fs_y_buf,
          in.db_key.eFeature);
  awb_Unit units_cal[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, &offline_awb_info.awb_calc, sizeof(offline_awb_info.awb_calc)},
  };
  group = {sizeof(units_cal) / sizeof(*units_cal), &units_cal[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_DoCalculation, &group, sizeof(group), NULL, 0);

  CAM_TRACE_END();

  CAM_TRACE_BEGIN("Offline::GetInfo");

  awb_Unit units_result[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, out, sizeof(offline_awb_out_t)},
  };
  group = {sizeof(units_result) / sizeof(*units_result), &units_result[0]};
  #ifdef STTPLATFORM_ISP7S
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_GetOfflineResult, &group, sizeof(group), NULL, 0);
  MY_LOGD("[%d][GetOfflineInfo] isp_awb_setting_gain(%d/%d/%d)\n", offline_idx,
    out->bss_awbgain.i4R, out->bss_awbgain.i4G, out->bss_awbgain.i4B);
  #endif

  CAM_TRACE_END();
  CAM_TRACE_BEGIN("Offline::Stop");

  MY_LOGD("[Stop]\n");
  awb_Unit units_stop[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, &offline_awb_info.awb_stop, sizeof(offline_awb_info.awb_stop)},
  };
  group = {
    sizeof(units_stop) / sizeof(*units_stop), &units_stop[0]};
  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Stop, &group, sizeof(group), NULL, 0);
  CAM_TRACE_END();
  awb_Unit units_uninit[] = {
    {0, &offline_idx, sizeof(offline_idx)},
    {1, &offline_awb_info.awb_uninit, sizeof(offline_awb_info.awb_uninit)},
  };
  group = {
    sizeof(units_uninit) / sizeof(*units_uninit), &units_uninit[0]};

  IAwbMgr::GetInstance().SendAWBCtrl(
      AWBCtrl_Uninit, &group, sizeof(group), NULL, 0);
  CAM_TRACE_END();
  MY_LOGD("OfflineAWBThread-\n");

  return 0;
}

int32_t AwbMgrAdapt::OffGetAI3AOutput(const offline_awb_in_t& in,
                                   awb_calc_info_t& info_out) {
  // auto& idx = in.sensor_idx;
  // uint32_t offline_idx = 15 - idx - 1;
  // memset(&info_out.ai3a_output, 0, sizeof(info_out.ai3a_output));
  // mtk::hal3a::IISP3ADataPool* pool =
  //     mtk::hal3a::IISP3ADataPool::GetInstance(idx);
  // data_aiseg data_aiseg_t = {};
  // if (pool) {
  //   pool->getData(in.request_id, &data_aiseg_t);
  // } else {
  //   MY_LOGE("[%s] GetAISegDataPool is null(%p)", __FUNCTION__, pool);
  //   return 0;
  // }
  // pool = nullptr;

  // auto map_ptr = reinterpret_cast<const aiseg_map_t*>(
  //   data_aiseg_t.aiseg_output.map_ptr.get());
  // info_out.ai3a_output.sensor_idx = offline_idx;
  // // SA
  // info_out.ai3a_output.sa_output.sa_enable =
  //   data_aiseg_t.aiseg_output.i4SAenable;
  // info_out.ai3a_output.sa_output.sa_req_id =
  //   data_aiseg_t.aiseg_output.u4MagicNum_SA;
  // info_out.ai3a_output.sa_output.aao_magic_num =
  //   data_aiseg_t.aiseg_output.aao_magic_num;
  // info_out.ai3a_output.sa_output.sa_buf =
  //   const_cast<void*>(reinterpret_cast<const void*>(map_ptr->semantic_map));
  // info_out.ai3a_output.sa_output.sa_bufsize =
  //   data_aiseg_t.aiseg_output.i4sa_bufsize;
  // info_out.ai3a_output.sa_output.sa_output_valid =
  //   data_aiseg_t.aiseg_output.i4OutputValid;
  // info_out.semantic_class_ver = data_aiseg_t.aiseg_output.semantic_class_ver;
  // // FS
  // info_out.ai3a_output.fs_output.fs_enable =
  //   data_aiseg_t.aiseg_output.i4SAenable;
  // info_out.ai3a_output.fs_output.fs_req_id =
  //   data_aiseg_t.aiseg_output.u4MagicNum_SA;
  // info_out.ai3a_output.fs_output.aao_magic_num =
  //   data_aiseg_t.aiseg_output.aao_magic_num;
  // info_out.ai3a_output.fs_output.fs_buf =
  //   const_cast<void*>(reinterpret_cast<const void*>(map_ptr->person_map));
  // info_out.ai3a_output.fs_output.fs_bufsize =
  //   data_aiseg_t.aiseg_output.i4sa_bufsize;
  // info_out.ai3a_output.fs_output.fs_output_valid =
  //   data_aiseg_t.aiseg_output.i4OutputValid;
  // info_out.person_class_ver = data_aiseg_t.aiseg_output.person_class_ver;
  // info_out.ai3a_output.fs_output.fs_count = data_aiseg_t.aiseg_output.fd_num;
  // info_out.ai3a_output.fs_output.poseNum = data_aiseg_t.aiseg_output.poseNum;
  // info_out.ai3a_output.fs_output.genderNum =
  //   data_aiseg_t.aiseg_output.genderNum;
  // info_out.ai3a_output.fs_output.landmarkNum =
  //   data_aiseg_t.aiseg_output.landmarkNum;
  // info_out.ai3a_output.fs_output.fd_area_count =
  //   data_aiseg_t.aiseg_output.fs_count;
  // int32_t fs_num = std::min((int32_t)AI3A_MAX_FD_METER_AREAS,
  //                           (int32_t)AISEG_MAX_FD_METER_AREAS);
  // for (int i = 0; i < fs_num; i++) {
  //   info_out.ai3a_output.fs_output.fs_fd_enable[i] =
  //     data_aiseg_t.aiseg_output.fs_info[i].fs_enable;
  //   info_out.ai3a_output.fs_output.fd_idx[i] =
  //     data_aiseg_t.aiseg_output.fs_info[i].fd_idx;
  //   info_out.ai3a_output.fs_output.fs_crop_x[i] =
  //     data_aiseg_t.aiseg_output.fs_info[i].fs_area.crop_int_x;
  //   info_out.ai3a_output.fs_output.fs_crop_y[i] =
  //     data_aiseg_t.aiseg_output.fs_info[i].fs_area.crop_int_y;
  //   info_out.ai3a_output.fs_output.fs_crop_x_end[i] =
  //     data_aiseg_t.aiseg_output.fs_info[i].fs_area.crop_end_x;
  //   info_out.ai3a_output.fs_output.fs_crop_y_end[i] =
  //     data_aiseg_t.aiseg_output.fs_info[i].fs_area.crop_end_y;
  // }
  // int32_t fd_num = std::min((int32_t)AI3A_MAX_FD_METER_AREAS,
  //                           (int32_t)AISEG_MAX_FD_METER_AREAS);
  // memcpy(&info_out.ai3a_output.fs_output.fd_area,
  //   data_aiseg_t.aiseg_output.fd_area, fd_num * sizeof(ai3a_fd_area_t));

  return 0;
}
