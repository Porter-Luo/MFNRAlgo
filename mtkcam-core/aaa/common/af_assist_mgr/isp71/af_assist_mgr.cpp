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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "MGR"

#include <af_assist_custom_param.h>  // NSCamAfAsst::EPDBUF_NOTDEF
#include <af_assist_mgr.h>
#include <af_assist_pdp.h>

#include <dirent.h>  // opendir
#include <errno.h>   // errno, EEXIST
#include <math.h>
#include <sys/stat.h>  // mkdir

// thread control
#include <sys/prctl.h>

// Log
#include <af_assist_utils.h>

// multiton
#include <array>
#include <memory>

#include <cinttypes>
#include <string>

#define DBG_MOVE_LENS_STABLE_FRAME_NUM (3)
#define DBG_PROPERTY_VALUE_MAX 10
#define FILE_NAME_BUFFER_SIZE 256

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define AF_ASST_SENSOR_IDX_MAX 8
#define MY_INST_AFASST INST_T<AfAssistMgr>
static std::array<MY_INST_AFASST, AF_ASST_SENSOR_IDX_MAX> g_Multiton;

AfAssistMgr& AfAssistMgr::GetInstance(int32_t sensor_index) {
  if (sensor_index >= AF_ASST_SENSOR_IDX_MAX || sensor_index < 0) {
    sensor_index = AF_ASST_SENSOR_IDX_MAX - 1;
  }

  MY_INST_AFASST& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AfAssistMgr>(sensor_index);
  });

  return *(rSingleton.instance);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfAssistMgr::AfAssistMgr(int32_t sensor_index)
    : m_cfg_thrd_sem(), m_cfg_thrd() {
  m_sensor_index = sensor_index;

  m_pd_algo_type = PD_ALGO_NO;
  m_pIAfAssitFlow = nullptr;
  memset(&m_flow_config, 0, sizeof(struct af_assist_flow_config));
  memset(&m_pd_hw_info, 0, sizeof(struct pd_hw_info));

  m_sensor_id = 0x0;
  m_sensor_mode_support_pd = 0;

  memset(&m_calib_data, 0, sizeof(struct camera_calib_data));

  memset(&m_pd_analysis_data, 0, sizeof(struct analysis_data));
  memset(&m_pd_block_info, 0, sizeof(struct pd_block_info));
  memset(&m_sensor_crop_info, 0, sizeof(struct sensor_crop_windows_info));
  m_sensor_pixel_clock = 0;
  m_sensor_line_length = 0;

  memset(&m_tuning_info, 0, sizeof(struct afassist_tuning_info));
  memset(m_tuning_db_path, 0, sizeof(char) * 65);

  m_vcm_bit_depth = 10;
  m_af_max_pos = 1023;
  m_af_inf_pos = 0;
  m_af_inf_dist = 0;
  m_af_marco_pos = 0;
  m_af_marco_dist = 0;

  memset(&m_tof_info, 0, sizeof(struct mtk_camera_tof_info));

  memset(&m_result_data, 0, sizeof(struct af_assist_output_result));

  m_debug_pd_dump = 0;
  m_debug_enable = 0;
  m_dbg_verif_en = 0;
  m_dbg_verif_run = 0;
  m_dbg_verif_finish = 0;
  m_dbg_verif_step_size = 0;
  m_dbg_verif_calc_num = 0;
  m_dbg_verif_calc_cnt = 0;
  m_dbg_verif_range_l = 0;
  m_dbg_verif_range_h = 0;
  m_dbg_verif_peak_pos = 0;
  m_dbg_verif_dump_raw_num = 0;
  m_dbg_verif_for_ai = 0;
  m_dbg_verif_pd_res_num = -1;
  m_dbg_search_dump_en = 0;
  m_dbg_res_log_print = 1;
  m_dbg_reconfig_log_print = 4;

  m_pdi_tbl = nullptr;
  m_pdi_tbl_sz = 0;
  m_pdi_tbl_max_sz = 0;
  m_pdo_x_sz = 0;
  m_pdo_y_sz = 0;

  m_dbg_verif_res = nullptr;
  memset(m_dbg_verif_dump_ts, 0, sizeof(char) * 32);

  m_cfg_buff_rdy = 0;
  m_cfg_req_id = 0;
  m_cfg_done = MFALSE;
  m_cfg_thrd_en = MFALSE;
  m_stop = MFALSE;
  m_is_pd_calc = MFALSE;

  m_cat_enable = 0;
  memset(&m_cat_info, 0, sizeof(struct afassist_auto_test));
  memset(&m_util_list, 0, sizeof(struct UtilFuncPtr));
  memset(m_log_str, 0, sizeof(char) * 2048);
  m_pd_stat_buf.clear();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfAssistMgr::~AfAssistMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::Init(const UtilFuncPtr& func_ptr) {
  AFASST_LOGD("[%s] dev(%d)", __FUNCTION__, m_sensor_index);
  m_pIAfAssitFlow = nullptr;
  m_cfg_thrd_en = MFALSE;
  m_cfg_buff_rdy = 0;
  m_cfg_req_id = 0;
  m_cfg_done = MFALSE;
  m_stop = MFALSE;

  m_pdi_tbl = nullptr;
  m_pdi_tbl_sz = 0;
  m_pdi_tbl_max_sz = 0;
  m_pdo_x_sz = 0;
  m_pdo_y_sz = 0;

  m_pd_stat_buf.clear();

  m_util_list = func_ptr;

  int ret = sem_init(&m_cfg_thrd_sem, 0, 1);
  if (ret == 0) {
    int val = 0;
    ::sem_getvalue(&m_cfg_thrd_sem, &val);
    if (val == 1) {
      AFASST_LOGD("[%s] dev(%d) Sem", __FUNCTION__, m_sensor_index);
      m_cfg_thrd_en = MTRUE;
    }
  }
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::ConfigSetParm(
    const struct af_assist_config_info& config_data) {
  /* initial member */
  m_pd_algo_type = PD_ALGO_NO;

  memset(&m_tuning_info, 0, sizeof(struct afassist_tuning_info));
  memset(&m_pd_analysis_data, 0, sizeof(struct analysis_data));
  memset(&m_flow_config, 0, sizeof(struct af_assist_flow_config));
  memset(&m_pd_hw_info, 0, sizeof(struct pd_hw_info));
  memset(&m_result_data, 0, sizeof(struct af_assist_output_result));
  memset(&m_tof_info, 0, sizeof(struct mtk_camera_tof_info));
  memset(&m_cat_info, 0, sizeof(struct afassist_auto_test));

  m_cat_enable = PROPERTY_GET("vendor.autotesttool.enable", 0);
  m_dbg_verif_en = PROPERTY_GET("vendor.debug.pd_verify_flow.enable", 0);
  m_dbg_verif_for_ai = PROPERTY_GET("vendor.debug.pd_verify_flow.ai.enable", 0);

  m_dbg_search_dump_en =
      PROPERTY_GET("vendor.debug.pd_verify_flow.search_dump.enable", 0);
  m_debug_pd_dump = PROPERTY_GET("vendor.pd.dump.enable", 0);
  m_debug_enable =
      (int32_t)((m_debug_pd_dump) || (m_dbg_verif_en) ||
                (PROPERTY_GET("vendor.debug.af_mgr.enable", 0) != 0) ||
                (PROPERTY_GET("vendor.debug.pdoffset.enable", 0) != 0) ||
                (PROPERTY_GET("vendor.debug.afasst_mgr.enable", 0) != 0));
  m_dbg_res_log_print = 1;
  m_dbg_reconfig_log_print = 4;

  /* Config */
  const struct camera_sensor_info& sensor_info = config_data.sensor_info;

  m_flow_config.pd_profile.sensor_id = sensor_info.sensor_id;
  m_flow_config.pd_profile.sensor_mode = sensor_info.sensor_mode;
  m_flow_config.pd_profile.image_x_size = sensor_info.tg_width;
  m_flow_config.pd_profile.image_y_size = sensor_info.tg_height;
  m_flow_config.pd_profile.full_raw_x_size = sensor_info.capture_width;
  m_flow_config.pd_profile.full_raw_y_size = sensor_info.capture_height;
  m_flow_config.pd_profile.buffer_type = NSCamAfAsst::kAfAsstBuf_NotDef;
  m_flow_config.pd_profile.sensor_mode_support_pd =
      sensor_info.is_sensor_mode_support_pd;

  /* SetPDBlockInfo */
  m_pd_hw_info.pd_support_type = sensor_info.pd_support_type;
  m_pd_hw_info.sensor_mode = sensor_info.sensor_mode;
  m_pd_hw_info.image_x_size = sensor_info.tg_width;
  m_pd_hw_info.image_y_size = sensor_info.tg_height;
  m_pd_hw_info.pd_block_info = sensor_info.pd_block_info;
  m_pd_hw_info.sensor_crop_info = sensor_info.sensor_crop_win_info;
  memcpy(&m_pd_hw_info.pd_vc_info[0], &sensor_info.pd_vc_info[0],
         PD_VC_INFO_MAX_NUM * sizeof(struct pd_vc_info));
  memcpy(&m_pd_hw_info.vc_buf_info[0], &sensor_info.vc_buf_info[0],
         PD_VC_INFO_MAX_NUM * sizeof(struct afassist_vc_buf_info));
  m_pd_hw_info.pd_vc_info_num = sensor_info.pd_vc_info_num;

  m_sensor_id = sensor_info.sensor_id;
  m_sensor_mode_support_pd = sensor_info.is_sensor_mode_support_pd;
  m_sensor_pixel_clock = sensor_info.sensor_pixel_clk_freq;
  m_sensor_line_length = sensor_info.sensor_line_length;

  m_cfg_buff_rdy = 0;
  m_cfg_req_id = config_data.request_id;
  m_is_pd_calc = MFALSE;

  AFASST_LOGW(
      "[%s] dev(%d), req_id(0x%x), sensor_id(0x%x), sensor_mode(%d), "
      "pdaf_support_type(%d) sensor_mode_suppport_pdaf(%d), "
      "pixel_clock(%d), line_length(%d), tg_sz(%d, %d) cap_sz(%d, %d)",
      __FUNCTION__, m_sensor_index, m_cfg_req_id, m_sensor_id,
      m_pd_hw_info.sensor_mode, sensor_info.pd_support_type,
      m_flow_config.pd_profile.sensor_mode_support_pd, m_sensor_pixel_clock,
      m_sensor_line_length, m_pd_hw_info.image_x_size,
      m_pd_hw_info.image_y_size, m_flow_config.pd_profile.full_raw_x_size,
      m_flow_config.pd_profile.full_raw_y_size);

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::Config(const struct af_assist_config_info& config_data) {
  ConfigSetParm(config_data);

#if 1
  // PDA contrain : width = 4
  if ((m_pd_hw_info.pd_support_type == 1) &&
      (m_pd_hw_info.pd_block_info.sub_blk_w > 0)) {
    uint32_t pd_blk_pixels_x = m_pd_hw_info.pd_block_info.pitch_x /
                               m_pd_hw_info.pd_block_info.sub_blk_w;
    uint32_t pd_pixels_x =
        pd_blk_pixels_x * m_pd_hw_info.pd_block_info.blk_num_x;
    uint32_t div_fac = (pd_blk_pixels_x > 4) ? pd_blk_pixels_x : 4;
    uint32_t pd_blk_num_x =
        ((pd_pixels_x / div_fac) * div_fac) / pd_blk_pixels_x;
    AFASST_LOGW("[%s] dev(%d), PD block num X (%d->%d)", __FUNCTION__,
                m_sensor_index, m_pd_hw_info.pd_block_info.blk_num_x,
                pd_blk_num_x);
    m_pd_hw_info.pd_block_info.blk_num_x = pd_blk_num_x;
  }
#endif

  auto& pd_block_info = m_pd_hw_info.pd_block_info;
  auto& map_info = m_pd_hw_info.pd_block_info.map_info[0];
  AFASST_LOGW(
      "[%s] dev(%d), PD block info:type(%d)/"
      "offset(%d,%d)/pitch(%d,%d)/pairNum(%d)/subBlkSz(%d,%d)/"
      "blockNum(%d,%d)/mirrorFlip(%d)/volume(%d,%d)/fullRawSz(%d,%d)/"
      "vcPackNum(%d)/modeIndex(%d)/binFac(%d,%d)/pdPattern(%d)/pdRept(%d)/"
      "pdOrder(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d), PD VC "
      "Info:DataType(0x%x)/ID(0x%x)/SIZEH(0x%x PIXEL=0x%x BYTE)/SIZEV(0x%x), "
      "win Info:FullImgSz(%d,%d)/Crop(%d, %d, %d, %d)",
      __FUNCTION__, m_sensor_index, pd_block_info.pdaf_type,
      pd_block_info.offset_x, pd_block_info.offset_y, pd_block_info.pitch_x,
      pd_block_info.pitch_y, pd_block_info.pair_num, pd_block_info.sub_blk_w,
      pd_block_info.sub_blk_h, pd_block_info.blk_num_x, pd_block_info.blk_num_y,
      pd_block_info.mirror_flip, pd_block_info.volume_x, pd_block_info.volume_y,
      pd_block_info.full_raw_w, pd_block_info.full_raw_h,
      pd_block_info.vc_pack_num, pd_block_info.mode_index, map_info.bin_fac_x,
      map_info.bin_fac_y, map_info.pd_pattern, map_info.pd_repetition,
      map_info.pd_order[0], map_info.pd_order[1], map_info.pd_order[2],
      map_info.pd_order[3], map_info.pd_order[4], map_info.pd_order[5],
      map_info.pd_order[6], map_info.pd_order[7], map_info.pd_order[8],
      map_info.pd_order[9], map_info.pd_order[10], map_info.pd_order[11],
      map_info.pd_order[12], map_info.pd_order[13], map_info.pd_order[14],
      map_info.pd_order[15], m_pd_hw_info.pd_vc_info[0].VC_DataType,
      m_pd_hw_info.pd_vc_info[0].VC_ID,
      m_pd_hw_info.pd_vc_info[0].VC_SIZEH_PIXEL,
      m_pd_hw_info.pd_vc_info[0].VC_SIZEH_BYTE,
      m_pd_hw_info.pd_vc_info[0].VC_SIZEV, m_pd_hw_info.sensor_crop_info.full_w,
      m_pd_hw_info.sensor_crop_info.full_h,
      m_pd_hw_info.sensor_crop_info.x0_offset,
      m_pd_hw_info.sensor_crop_info.y0_offset,
      m_pd_hw_info.sensor_crop_info.w0_size,
      m_pd_hw_info.sensor_crop_info.h0_size);

  if (m_pd_hw_info.pd_vc_info_num > 1) {
    std::string pd_vc_str;
    char str_tmp[256];
    int len = 0;

    len =
        snprintf(str_tmp, sizeof(str_tmp),
                 "[%s] dev(%d), Ext PD VC Info:", __FUNCTION__, m_sensor_index);
    if (len > 0) {
      pd_vc_str = pd_vc_str + str_tmp;
    }
    for (uint32_t i = 0; i < m_pd_hw_info.pd_vc_info_num; i++) {
      len = snprintf(
          str_tmp, sizeof(str_tmp),
          "DataType(0x%x)/ID(0x%x)/SIZEH(0x%x PIXEL=0x%x BYTE)/SIZEV(0x%x) , ",
          m_pd_hw_info.pd_vc_info[i].VC_DataType,
          m_pd_hw_info.pd_vc_info[i].VC_ID,
          m_pd_hw_info.pd_vc_info[i].VC_SIZEH_PIXEL,
          m_pd_hw_info.pd_vc_info[i].VC_SIZEH_BYTE,
          m_pd_hw_info.pd_vc_info[i].VC_SIZEV);
      if (len > 0) {
        pd_vc_str = pd_vc_str + str_tmp;
      }
    }
    AFASST_LOGW("%s", pd_vc_str.c_str());
  }

  // PDP
  uint32_t pdp_used_num = 0;
  for (uint32_t i = 0; i < m_pd_hw_info.pd_vc_info_num; i++) {
    struct NSCamAfAsst::mtk_pdp_info pdpInfo;
    struct NSCamAfAsst::mtk_pdp_result pdpResult;
    uint32_t pdp_param[PDP_TUNING_REG_SIZE];

    pdpInfo.camera_num = 0;
    pdpInfo.sensor_id = m_sensor_index;
    pdpInfo.sensor_dev_id = m_sensor_id;
    pdpInfo.sensor_mode = m_flow_config.pd_profile.sensor_mode;
    pdpInfo.vc_feature = m_pd_hw_info.pd_vc_info[i].VC_FEATURE;
    pdpInfo.vc_datatype = m_pd_hw_info.pd_vc_info[i].VC_DataType;
    pdpInfo.vc_size_h = m_pd_hw_info.pd_vc_info[i].VC_SIZEH_PIXEL;
    pdpInfo.vc_size_v = m_pd_hw_info.pd_vc_info[i].VC_SIZEV;

    if (NSCamAfAsst::is_PDP_support(pdpInfo, &pdpResult, &pdp_param[0])) {
      auto& mraw_meta = m_result_data.pdp_param.mraw_meta[pdp_used_num];
      m_result_data.pdp_param.vc_feature[pdp_used_num] = pdpInfo.vc_feature;

      int32_t dir_tb = 0;
      if ((m_pd_hw_info.pd_support_type == PD_SENSOR_SUPPORT_CAMSV_QPD) &&
          ((m_pd_hw_info.vc_buf_info[i].data_type & 0xF0) == 0x10)) {
        dir_tb = 1;
      }

      int32_t tuning_src = GetPdpTuning(
          &m_pd_hw_info.pd_block_info, pdpInfo.vc_feature, dir_tb,
          &m_result_data.pdp_param.mraw_meta[pdp_used_num], pdp_param);

      int32_t tg_w = pdpInfo.vc_size_h, tg_h = pdpInfo.vc_size_v;
      int32_t crp_w = tg_w, crp_h = tg_h;
      int32_t dma_w = 0, dma_h = 0, div_fac = 0;
      mraw_meta.crop_param.crop_x_start = 0;
      mraw_meta.crop_param.crop_y_start = 0;
      if (mraw_meta.mbn_param.mbn_dir == 0) {
        div_fac = 8;
        crp_w = (crp_w / div_fac) * div_fac;
        div_fac = 1 << mraw_meta.mbn_param.mbn_pow;
        crp_h = (crp_h / div_fac) * div_fac;
        mraw_meta.crop_param.crop_x_end = crp_w;
        mraw_meta.crop_param.crop_y_end = crp_h;
        dma_w = crp_w;
        dma_h = crp_h / div_fac;
      } else if (mraw_meta.mbn_param.mbn_dir == 1) {
        div_fac = 8;
        crp_w = (crp_w / div_fac) * div_fac;
        div_fac = 1 << mraw_meta.mbn_param.mbn_pow;
        crp_w = (crp_w / div_fac) * div_fac;
        mraw_meta.crop_param.crop_x_end = crp_w;
        mraw_meta.crop_param.crop_y_end = crp_h;
        dma_w = crp_w / div_fac;
        dma_h = crp_h;
      } else if (mraw_meta.mbn_param.mbn_dir == 2) {
        uint32_t vc_pack_num = (m_pd_hw_info.pd_block_info.vc_pack_num > 1)
                                   ? m_pd_hw_info.pd_block_info.vc_pack_num
                                   : 1;
        uint32_t pix_x = 2 * m_pd_hw_info.pd_block_info.pitch_x /
                         m_pd_hw_info.pd_block_info.sub_blk_w / vc_pack_num;
        uint32_t pix_y = m_pd_hw_info.pd_block_info.pitch_y /
                         m_pd_hw_info.pd_block_info.sub_blk_h * vc_pack_num;
        div_fac = 8;
        if (pix_x > div_fac) {
          div_fac = pix_x;
        }
        crp_w = (crp_w / div_fac) * div_fac;
        div_fac = mraw_meta.mbn_param.mbn_spar_fac *
                  (1 << mraw_meta.mbn_param.mbn_spar_pow);
        if (pix_y > div_fac) {
          div_fac = pix_y;
        }
        crp_h = (crp_h / div_fac) * div_fac;
        mraw_meta.crop_param.crop_x_end = crp_w;
        mraw_meta.crop_param.crop_y_end = crp_h;
        dma_w = (crp_w / 2) * mraw_meta.mbn_param.mbn_spar_fac * 2;
        dma_h = crp_h / div_fac;
        uint32_t blk_num_x = crp_w / pix_x;
        uint32_t blk_num_y = crp_h / pix_y;
        AFASST_LOGW("[%s] dev(%d), PD block num (%d, %d) -> (%d, %d)",
                    __FUNCTION__, m_sensor_index,
                    m_pd_hw_info.pd_block_info.blk_num_x,
                    m_pd_hw_info.pd_block_info.blk_num_y, blk_num_x, blk_num_y);
        m_pd_hw_info.pd_block_info.blk_num_x = blk_num_x;
        m_pd_hw_info.pd_block_info.blk_num_y = blk_num_y;
      } else if (mraw_meta.mbn_param.mbn_dir == 3) {
        uint32_t vc_pack_num = (m_pd_hw_info.pd_block_info.vc_pack_num > 1)
                                   ? m_pd_hw_info.pd_block_info.vc_pack_num
                                   : 1;
        uint32_t pix_x = 2 * m_pd_hw_info.pd_block_info.pitch_x /
                         m_pd_hw_info.pd_block_info.sub_blk_w / vc_pack_num;
        uint32_t pix_y = m_pd_hw_info.pd_block_info.pitch_y /
                         m_pd_hw_info.pd_block_info.sub_blk_h * vc_pack_num;
        div_fac = 4;
        if (pix_x > div_fac) {
          div_fac = pix_x;
        }
        crp_w = (crp_w / div_fac) * div_fac;
        div_fac = mraw_meta.mbn_param.mbn_spar_hei;
        if (pix_y > div_fac) {
          div_fac = pix_y;
        }
        crp_h = (crp_h / div_fac) * div_fac;
        mraw_meta.crop_param.crop_x_end = crp_w;
        mraw_meta.crop_param.crop_y_end = crp_h;
        dma_w = crp_w * 2;
        dma_h = crp_h / 2;
        uint32_t blk_num_x = crp_w / pix_x;
        uint32_t blk_num_y = crp_h / pix_y;
        AFASST_LOGW("[%s] dev(%d), PD block num (%d, %d) -> (%d, %d)",
                    __FUNCTION__, m_sensor_index,
                    m_pd_hw_info.pd_block_info.blk_num_x,
                    m_pd_hw_info.pd_block_info.blk_num_y, blk_num_x, blk_num_y);
        m_pd_hw_info.pd_block_info.blk_num_x = blk_num_x;
        m_pd_hw_info.pd_block_info.blk_num_y = blk_num_y;
      }
      // 7s - mqe bypass, mbn_h = crop_h / 2
      mraw_meta.mbn_param.mbn_hei = (mraw_meta.crop_param.crop_y_end -
                                     mraw_meta.crop_param.crop_y_start) /
                                    2;
      if (tuning_src) {
        pdpResult.pdp_width = dma_w;
        pdpResult.pdp_height = dma_h;
      }
      pdp_used_num++;

      m_pd_hw_info.vc_buf_info[i].data_type |= 0x100;
      m_pd_hw_info.vc_buf_info[i].pdp_en = 1;
      if (pdpResult.pdp_width > 0 && pdpResult.pdp_height > 0) {
        std::string pdp_str;
        char str_tmp[256];
        int len = 0;

        len = snprintf(
            str_tmp, sizeof(str_tmp),
            "[%s] dev:%d @VC:%d @PDRaw:{TG:(%d, %d) -> CRP:(%d ,%d)} "
            "@Size:{CAMSV:(%d, %d) -> PDP:(%d, %d)} @PDPTuning:",
            __FUNCTION__, m_sensor_index, pdpInfo.vc_feature, tg_w, tg_h,
            mraw_meta.crop_param.crop_x_end, mraw_meta.crop_param.crop_y_end,
            m_pd_hw_info.vc_buf_info[i].width,
            m_pd_hw_info.vc_buf_info[i].height, pdpResult.pdp_width,
            pdpResult.pdp_height * 2);
        if (len > 0) {
          pdp_str = pdp_str + str_tmp;
        }
        for (uint32_t i = 0; i < PDP_TUNING_REG_SIZE; i += 4) {
          len = snprintf(str_tmp, sizeof(str_tmp), "%x/%x/%x/%x/", pdp_param[i],
                         pdp_param[i + 1], pdp_param[i + 2], pdp_param[i + 3]);
          if (len > 0) {
            pdp_str = pdp_str + str_tmp;
          }
        }
        AFASST_LOGD("%s", pdp_str.c_str());

        m_pd_hw_info.vc_buf_info[i].height = pdpResult.pdp_height * 2;
        m_pd_hw_info.vc_buf_info[i].width = pdpResult.pdp_width;
      } else {
        AFASST_LOGW("[%s] dev(%d) VC:%d no PDP Sz Info", __FUNCTION__,
                    m_sensor_index, pdpInfo.vc_feature);
      }

      struct afassist_vc_pdp_info& pdp_parm =
          m_pd_hw_info.vc_buf_info[i].pdp_parm;
      pdp_parm.crp_pos_x = mraw_meta.crop_param.crop_x_start;
      pdp_parm.crp_pos_y = mraw_meta.crop_param.crop_y_start;
      pdp_parm.crp_sz_w = mraw_meta.crop_param.crop_x_end;
      pdp_parm.crp_sz_h = mraw_meta.crop_param.crop_y_end;
      pdp_parm.mbn_pow = mraw_meta.mbn_param.mbn_pow;
      pdp_parm.mbn_dir = mraw_meta.mbn_param.mbn_dir;
      pdp_parm.mbn_spar_hei = mraw_meta.mbn_param.mbn_spar_hei;
      pdp_parm.mbn_spar_pow = mraw_meta.mbn_param.mbn_spar_pow;
      pdp_parm.mbn_spar_fac = mraw_meta.mbn_param.mbn_spar_fac;
      pdp_parm.mbn_spar_con1 = mraw_meta.mbn_param.mbn_spar_con1;
      pdp_parm.mbn_spar_con0 = mraw_meta.mbn_param.mbn_spar_con0;
    }
  }
  m_result_data.pdp_param.used_num = pdp_used_num;

  /* PD calibration data */
  uint32_t pd_cal_data_size = config_data.calib_data.pd_calib_data_size;
  if (pd_cal_data_size != 0) {
    if (m_flow_config.calib_data.pd_calib_data_size == 0) {
      m_flow_config.calib_data.pd_calib_data_size = pd_cal_data_size;
      memcpy(m_flow_config.calib_data.pd_calib_data,
             config_data.calib_data.pd_calib_data,
             sizeof(unsigned char) * PD_CALIB_DATA_SIZE);
    }
    if (m_debug_enable) {
      char fileName[256];
      FILE* fp = nullptr;
      int len = 0;

      len = snprintf(fileName, sizeof(fileName),
                     "/data/vendor/pdo/__pd_cali_data_0x%x.bin", m_sensor_id);
      if (len > 0) {
        fp = fopen(fileName, "w");
      }
      if (fp != nullptr) {
        int ret_check = fwrite(
            reinterpret_cast<const void*>(config_data.calib_data.pd_calib_data),
            1, PD_CALIB_DATA_SIZE, fp);
        if (ret_check != PD_CALIB_DATA_SIZE)
          AFASST_LOGD("[%s] fwrite fail !!", __FUNCTION__);
        ret_check = fclose(fp);
        if (ret_check != 0)
          AFASST_LOGD("[%s] fclose fail !!", __FUNCTION__);

        AFASST_LOGD("[%s] calibration data is dumpped to %s (size=%d)",
                    __FUNCTION__, fileName, PD_CALIB_DATA_SIZE);
      }
    }
  }

  m_af_inf_pos = config_data.calib_data.focus_inf_pos;
  m_af_inf_dist = config_data.calib_data.focus_inf_dist;
  m_af_marco_pos = config_data.calib_data.focus_macro_pos;
  m_af_marco_dist = config_data.calib_data.focus_macro_dist;
  m_vcm_bit_depth = Boundary(10, config_data.calib_data.focus_range_bits, 16);
  m_af_max_pos =
      static_cast<int32_t>(pow(2.0, static_cast<double>(m_vcm_bit_depth))) - 1;

  uint32_t* pd_calib_ =
      reinterpret_cast<uint32_t*>(m_flow_config.calib_data.pd_calib_data);
  AFASST_LOGW(
      "[%s] dev(%d), AF calibration information : Inf(%d, %d) Macro(%d, %d) "
      "Max(%d) , PDAF calibration information : size(%d BYTE), "
      "first 4 dword(0x%08x 0x%08x 0x%08x 0x%08x)",
      __FUNCTION__, m_sensor_index, m_af_inf_pos, m_af_inf_dist, m_af_marco_pos,
      m_af_marco_dist, m_af_max_pos,
      m_flow_config.calib_data.pd_calib_data_size, pd_calib_[0], pd_calib_[1],
      pd_calib_[2], pd_calib_[3]);

  // PDE (RAW type)
  if (m_sensor_mode_support_pd && (m_pd_hw_info.pd_support_type == 1)) {
    if (m_pdi_tbl) {
      delete[] m_pdi_tbl;
      m_pdi_tbl = nullptr, m_pdi_tbl_sz = 0, m_pdi_tbl_max_sz = 0;
      m_pdo_x_sz = 0, m_pdo_y_sz = 0;
    }
    if (m_pdi_tbl == nullptr) {
      m_pdi_tbl_max_sz = ((8 + ((m_pd_hw_info.pd_block_info.pitch_x /
                                 m_pd_hw_info.pd_block_info.sub_blk_w) *
                                2 * 2)) *
                          ((m_pd_hw_info.pd_block_info.pitch_y /
                            m_pd_hw_info.pd_block_info.sub_blk_h) *
                           3)) *
                         m_pd_hw_info.pd_block_info.blk_num_y;
      if (m_pdi_tbl_max_sz > 0) {
        int32_t ret = 0;
        m_pdi_tbl = new int8_t[m_pdi_tbl_max_sz];
        memset(m_pdi_tbl, 0, sizeof(int8_t) * m_pdi_tbl_max_sz);

        ret = GetPdiTbl(m_pd_hw_info.sensor_mode, m_pd_hw_info.image_x_size,
                        m_pd_hw_info.image_y_size, m_pd_hw_info.pd_block_info,
                        m_pdi_tbl_max_sz, &m_pdi_tbl[0], &m_pdi_tbl_sz,
                        &m_pdo_x_sz, &m_pdo_y_sz);
        auto& pde_param = m_result_data.pde_param;
        pde_param.pde_enable = PROPERTY_GET("vendor.debug.pde.enable", ret);
        pde_param.pde_param.pdo_x_size = m_pdo_x_sz;
        pde_param.pde_param.pdo_y_size = m_pdo_y_sz;
        pde_param.pde_param.pdi_max_size = m_pdi_tbl_sz;
        if (ret && (PDI_TBL_MAX_SIZE > m_pdi_tbl_max_sz)) {
          memcpy(pde_param.pdi_tbl, m_pdi_tbl, m_pdi_tbl_sz * sizeof(int8_t));
        } else {
          AFASST_LOGE("[%s] PDI size (%d) is less than PD pixel's(%d), ret(%d)",
                      __FUNCTION__, PDI_TBL_MAX_SIZE, m_pdi_tbl_max_sz, ret);
        }
        m_pd_hw_info.pd_raw_x_size = m_pdo_x_sz;
        m_pd_hw_info.pd_raw_y_size = m_pdo_y_sz;

        if (m_debug_enable) {
          char fileName[256];
          FILE* fp = nullptr;
          int len = 0;

          len = snprintf(fileName, sizeof(fileName),
                         "/data/vendor/pdo/__pdi_tbl_0x%x_%d.bin", m_sensor_id,
                         m_pd_hw_info.sensor_mode);
          if (len > 0) {
            fp = fopen(fileName, "w");
          }
          if (fp != nullptr) {
            int ret_check = fwrite(reinterpret_cast<const void*>(m_pdi_tbl), 1,
                                   m_pdi_tbl_max_sz, fp);
            if (ret_check != m_pdi_tbl_max_sz)
              AFASST_LOGD("[%s] fwrite fail !!", __FUNCTION__);
            ret_check = fclose(fp);
            if (ret_check != 0)
              AFASST_LOGD("[%s] fclose fail !!", __FUNCTION__);

            AFASST_LOGD("[%s] pdi table is dumpped to %s (size=%d)",
                        __FUNCTION__, fileName, m_pdi_tbl_max_sz);
          }
        }
      }
    }
    AFASST_LOGD(
        "[%s] PDE : En(%d) PDI : ptr(%p) max_sz(%d) size(%d), "
        "PDO : x_sz(%d), y_sz(%d)",
        __FUNCTION__, m_result_data.pde_param.pde_enable, m_pdi_tbl,
        m_pdi_tbl_max_sz, m_pdi_tbl_sz, m_pdo_x_sz, m_pdo_y_sz);
  }

  if (m_sensor_mode_support_pd) {
    m_tuning_info.db_key_sensor_id = config_data.tuning_info.db_key_sensor_id;
    m_tuning_info.db_key_action = config_data.tuning_info.db_key_action;
    m_tuning_info.db_key_project = config_data.tuning_info.db_key_project;
    m_tuning_info.db_key_sensor_mode =
        config_data.tuning_info.db_key_sensor_mode;
    m_tuning_info.db_key_custom_00 = config_data.tuning_info.db_key_custom_00;
    m_tuning_info.db_key_app = config_data.tuning_info.db_key_app;
    m_tuning_info.db_camera_module = config_data.tuning_info.db_camera_module;
    m_tuning_info.db_custom_feature = config_data.tuning_info.db_custom_feature;
    if (config_data.tuning_db_path) {
      strncpy(m_tuning_db_path, config_data.tuning_db_path,
              sizeof(m_tuning_db_path));
      m_tuning_db_path[64] = '\0';
    }

    AFASST_LOGW(
        "[%s] dev(%d), DBKey : sensor_id(0x%x) action(%d) project(%d) "
        "sensor_mode(%d) custom_00(%d) app(%d) module_id(%d) custom_feat(%d) "
        "db_path(%s)",
        __FUNCTION__, m_sensor_index, config_data.tuning_info.db_key_sensor_id,
        config_data.tuning_info.db_key_action,
        config_data.tuning_info.db_key_project,
        config_data.tuning_info.db_key_sensor_mode,
        config_data.tuning_info.db_key_custom_00,
        config_data.tuning_info.db_key_app,
        config_data.tuning_info.db_camera_module,
        config_data.tuning_info.db_custom_feature, config_data.tuning_db_path);

    // get pd buffer type from custom setting.
    uint32_t pd_buf_type = NSCamAfAsst::GetAfAsstBufType(
        m_sensor_index, m_sensor_id, m_pd_hw_info.sensor_mode);

    m_flow_config.pd_profile.buffer_type = pd_buf_type;
    //
    switch (pd_buf_type) {
      case NSCamAfAsst::kAfAsstBuf_RAW:
        m_pd_algo_type = PD_ALGO_CV;
        break;
      case NSCamAfAsst::kAfAsstBuf_VC:
        m_pd_algo_type = PD_ALGO_CV;
        break;
      case NSCamAfAsst::kAfAsstBuf_VC_Open:
        m_pd_algo_type = PD_ALGO_3RD_PARTY;
        break;
      case NSCamAfAsst::kAfAsstBuf_CusPD:
        m_pd_algo_type = PD_ALGO_CUS;
        break;
      case NSCamAfAsst::kAfAsstBuf_VC_DensePD:
        m_pd_algo_type = PD_ALGO_DENS;
        break;
      default:
        m_pd_algo_type = PD_ALGO_NO;
        break;
    }
    if (m_pd_algo_type == PD_ALGO_NO) {
      int32_t pdaf_type = (m_pd_hw_info.pd_block_info.pdaf_type > 0)
                              ? m_pd_hw_info.pd_block_info.pdaf_type
                              : m_pd_hw_info.pd_support_type;
      switch (pdaf_type) {
        case PD_SENSOR_SUPPORT_RAW:
          m_pd_algo_type = PD_ALGO_CV;
          break;
        case PD_SENSOR_SUPPORT_CAMSV:
          m_pd_algo_type = PD_ALGO_CV;
          break;
        case PD_SENSOR_SUPPORT_CAMSV_DUALPD:
          m_pd_algo_type = PD_ALGO_DENS;
          break;
        case PD_SENSOR_SUPPORT_CAMSV_QPD:
          m_pd_algo_type = PD_ALGO_DENS;
          break;
        default:
          m_pd_algo_type = PD_ALGO_NO;
          AFASST_LOGE("[%s] Unknown PD sensor type (%d)", __FUNCTION__,
                      m_flow_config.pd_profile.buffer_type);
          break;
      }
    }

    if (PROPERTY_GET("vendor.debug.pdflow.disable", 0) == 1) {
      AFASST_LOGW("disabled PD calculation only");
      m_flow_config.pd_profile.buffer_type = NSCamAfAsst::kAfAsstBuf_NotDef;
      m_pd_algo_type = PD_ALGO_NO;
    }

    char disable_pdflow[256];
    int len = 0;
    len = snprintf(disable_pdflow, sizeof(disable_pdflow),
                   "vendor.debug.pdflow.disable_dev%d", m_sensor_index);
    if (len > 0 && PROPERTY_GET(disable_pdflow, 0) == 1) {
      AFASST_LOGW("dev:%d,  disabled PD calculation only ", m_sensor_index);
      //
      m_flow_config.pd_profile.buffer_type = NSCamAfAsst::kAfAsstBuf_NotDef;
      m_pd_algo_type = PD_ALGO_NO;
    }

    // creat thread to do ConfigFlow
    if (m_cfg_thrd_en) {
      AFASST_LOGD("[%s] dev(%d) wait to eanble thread", __FUNCTION__,
                  m_sensor_index);
      ::sem_wait(&m_cfg_thrd_sem);
      AFASST_LOGD("[%s] dev(%d) excute thread", __FUNCTION__, m_sensor_index);
      int ret = pthread_create(&m_cfg_thrd, NULL, ConfigThread, this);
      if (ret == 0) {
        m_cfg_done = MFALSE;
      } else {
        m_cfg_thrd_en = MFALSE;
      }
    }
    // call ConfigFlow if thread create fail
    if (m_cfg_thrd_en == MFALSE) {
      m_cfg_done = MFALSE;
      ConfigFlow();
    }
  } else {
    m_cfg_done = MTRUE;
  }

  // Auto Test Flow
  m_cat_info.sensor_mode_support = m_sensor_mode_support_pd;
  m_cat_info.flow_support = (m_pd_algo_type == PD_ALGO_NO) ? 0 : 1;
  m_cat_info.freq_ratio = 100;
  AFASST_LOGW_IF(
      m_cat_enable,
      "[CAT][AF] sensor_index:%d sensor_mode:%d buf_mgr_type:%d "
      "inf:%d marco:%d cali_size:%d cali_data:0x%x",
      m_sensor_index, m_pd_hw_info.sensor_mode,
      m_flow_config.pd_profile.buffer_type, m_af_inf_pos, m_af_marco_pos,
      m_flow_config.calib_data.pd_calib_data_size,
      *(reinterpret_cast<uint32_t*>(m_flow_config.calib_data.pd_calib_data)));
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::ConfigFlow() {
  int32_t ret = 0;
  /*--------------------------------------------------------------------------------------------------------
   *                                                  (0)
   *                                        Stop flow after reconfig
   *--------------------------------------------------------------------------------------------------------*/
  {
    std::lock_guard<std::mutex> autoLock(m_stop_lock);
    m_stop = MTRUE;
    if (m_pIAfAssitFlow) {
      AFASST_LOGW("[%s] stop flow after reconfig", __FUNCTION__);
      ret = m_pIAfAssitFlow->Stop();
      m_pIAfAssitFlow = nullptr;
    }
    m_stop = MFALSE;
  }

  /*--------------------------------------------------------------------------------------------------------
   *                                                  (1)
   *                                        Create Instance
   *--------------------------------------------------------------------------------------------------------*/
  if (m_pIAfAssitFlow == nullptr)
    m_pIAfAssitFlow = IAfAssitFlow::GetInstance(m_sensor_index, m_pd_algo_type);

  VerifyPdInit();

  if (m_pIAfAssitFlow) {
    m_flow_config.debug_enable = m_debug_enable;
    m_flow_config.debug_pd_dump = m_debug_pd_dump;
    m_flow_config.auto_test_enable = m_cat_enable;

    m_pIAfAssitFlow->UpdateTuningInfo(m_tuning_info, m_tuning_db_path);

    ret = m_pIAfAssitFlow->Config(m_flow_config, m_pd_hw_info, m_util_list);

    m_cfg_done = MTRUE;
    m_stop = MFALSE;
    if (ret == 0) {
      // Auto Test Flow
      m_cat_info.error_status = kAfAsst_AutoTest_InitFail;
      m_pd_algo_type = PD_ALGO_NO;
    }

    AFASST_LOGW(
        "[%s] dev(%d), pd_algo_type(%d), "
        "buffer_type(%d), ret(%d)",
        __FUNCTION__, m_sensor_index, m_pd_algo_type,
        m_flow_config.pd_profile.buffer_type, ret);
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void* AfAssistMgr::ConfigThread(void* arg) {
  AfAssistMgr* _this = reinterpret_cast<AfAssistMgr*>(arg);

  AFA_T_LOGD("[%s] dev(%d), Config thread start", __FUNCTION__,
             _this->m_sensor_index);

  // (1) set thread name
  ::prctl(PR_SET_NAME, "AFAssistConfigThd", 0, 0, 0);

  // (2) set policy/priority
  {
    int expect_policy = _this->m_util_list.policy;
    int expect_priority = _this->m_util_list.priority;
    int policy = 0, priority = 0;
    if (_this->m_util_list.setThreadPriority != nullptr) {
      _this->m_util_list.setThreadPriority(expect_policy, expect_priority);
    }
    if (_this->m_util_list.getThreadPriority != nullptr) {
      _this->m_util_list.getThreadPriority(policy, priority);
    }
    AFA_T_LOGD(
        "[%s] policy:(expect, result)=(%d, %d), priority:(expect, result)=(%d, "
        "%d)",
        __FUNCTION__, expect_policy, policy, expect_priority, priority);
  }

  // (3) thread would release resource after exit
  ::pthread_detach(::pthread_self());

  // (4) Config
  _this->ConfigFlow();

  while (1) {
    int ret = ::sem_post(&_this->m_cfg_thrd_sem);
    if (ret == 0) {
      break;
    }
    AFA_T_LOGD("[%s] dev(%d), sem_post fail", __FUNCTION__,
               _this->m_sensor_index);
  }

  AFA_T_LOGD("[%s] dev(%d), thread end", __FUNCTION__, _this->m_sensor_index);

  pthread_exit(0);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::Start() {
  int32_t ret = 0;

  AFASST_LOGD("[%s] dev(%d)", __FUNCTION__, m_sensor_index);
  if (m_pIAfAssitFlow) {
    ret = m_pIAfAssitFlow->Start();
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::SetParam() {
  if (m_pd_algo_type == PD_ALGO_NO)
    return S_3A_OK;

  return 0;
}

int32_t AfAssistMgr::GetParam(struct af_assist_status_param& status_param) {
  status_param.config_done = m_cfg_done;

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::Calculate(const struct af_assist_calc_info& input_data) {
  int32_t ret = E_3A_ERR;

  const struct mtk_statistic_pd& pd_data = input_data.pd_data;
  const struct camera_lens_info& lens_info = input_data.lens_info;
  const struct sensor_provider_info& sp_info = input_data.sp_info;
  const struct afasst_af_info& af_info = input_data.af_info;
  const struct afasst_ae_info& ae_info = input_data.ae_info;
  const struct afassist_tuning_info& tuning_info = input_data.tuning_info;
  const struct afasst_aiseg_info& aiseg_info = input_data.aiseg_info;

  m_tof_info = input_data.tof_info;

  // Auto Test Flow
  if (m_cat_enable) {
    if ((m_pd_algo_type != PD_ALGO_NO) && (pd_data.pd_stat_num == 0)) {
      m_cat_info.error_status = kAfAsst_AutoTest_NoPDData;
    }
  }

  {
    std::lock_guard<std::mutex> autoLock(m_result_lock);
    struct pd_stat_buf stat_buf_info;
    stat_buf_info.req_id = 0;
    stat_buf_info.stt_id = pd_data.magic_number;
    stat_buf_info.pd_stat_num = pd_data.pd_stat_num;
    stat_buf_info.drv_frame_id = pd_data.drv_frame_id;
    stat_buf_info.raw_data = pd_data.pd_stat[0].raw_data;
    m_pd_stat_buf.push_back(stat_buf_info);
  }

  std::lock_guard<std::mutex> autoLock(m_stop_lock);
  if (m_pd_algo_type == PD_ALGO_NO || pd_data.pd_stat_num == 0 ||
      m_cfg_done == MFALSE || m_stop == MTRUE || m_pIAfAssitFlow == nullptr) {
    AFASST_LOGD_IF(
        m_debug_enable,
        "[%s] dev(%d) algo_type(%d) pd_stat_num(%d) cfg_done(%d) stop(%d) "
        "afasst_flow(%p) => skip calculation",
        __FUNCTION__, m_sensor_index, m_pd_algo_type, pd_data.pd_stat_num,
        m_cfg_done, m_stop, m_pIAfAssitFlow);
    return S_3A_OK;
  }

  // reconfig flow
  if (m_cfg_buff_rdy == 0 && m_cfg_req_id != 0) {
    if (pd_data.magic_number != m_cfg_req_id) {
      AFASST_LOGW("[%s] dev(%d), wait req(0x%x -> 0x%x)", __FUNCTION__,
                  m_sensor_index, pd_data.magic_number, m_cfg_req_id);
      return S_3A_OK;
    } else {
      m_cfg_buff_rdy = 1;
      AFASST_LOGW("[%s] dev(%d), buffer ready(0x%x -> 0x%x)", __FUNCTION__,
                  m_sensor_index, pd_data.magic_number, m_cfg_req_id);
    }
  } else {
    m_cfg_buff_rdy = 1;
  }

  if (af_info.afasst_roi_num == 0) {
    AFASST_LOGW("[%s] dev(%d), No ROIs to calculate", __FUNCTION__,
                m_sensor_index);
    return 0;
  }

  if (lens_info.focus_pos <= 0) {
    return 0;
  }

  m_is_pd_calc = MTRUE;

  /***************************************************************
   * (1) prepare AfAssist input data
   ***************************************************************/
  struct analysis_data* p_analysis_data = &m_pd_analysis_data;

  struct afassist_tuning_info last_tuning_info;
  memset(&last_tuning_info, 0, sizeof(struct afassist_tuning_info));
  last_tuning_info.db_key_sensor_id = tuning_info.db_key_sensor_id;
  last_tuning_info.db_key_action = tuning_info.db_key_action;
  last_tuning_info.db_key_project = tuning_info.db_key_project;
  last_tuning_info.db_key_sensor_mode = tuning_info.db_key_sensor_mode;
  last_tuning_info.db_key_custom_00 = tuning_info.db_key_custom_00;
  last_tuning_info.db_key_app = tuning_info.db_key_app;
  last_tuning_info.db_camera_module = tuning_info.db_camera_module;
  last_tuning_info.db_custom_feature = tuning_info.db_custom_feature;

  if (memcmp(&m_tuning_info, &last_tuning_info,
             sizeof(struct afassist_tuning_info)) != 0) {
    AFASST_LOGW(
        "[%s] dev(%d), DBKey : sensor_id(0x%x) action(%d) project(%d) "
        "sensor_mode(%d) custom_00(%d) app(%d) module_id(%d) custom_feat(%d)",
        __FUNCTION__, m_sensor_index, last_tuning_info.db_key_sensor_id,
        last_tuning_info.db_key_action, last_tuning_info.db_key_project,
        last_tuning_info.db_key_sensor_mode, last_tuning_info.db_key_custom_00,
        last_tuning_info.db_key_app, last_tuning_info.db_camera_module,
        last_tuning_info.db_custom_feature);

    if (m_pIAfAssitFlow) {
      m_pIAfAssitFlow->UpdateTuningInfo(last_tuning_info, m_tuning_db_path);
      memcpy(&m_tuning_info, &last_tuning_info,
             sizeof(struct afassist_tuning_info));
    }
  }

  p_analysis_data->magic_number = pd_data.magic_number;
  p_analysis_data->is_master_dev = input_data.is_master_dev;
  p_analysis_data->is_subsample_mode = input_data.is_subsample_mode;
  p_analysis_data->is_subsample_calc = input_data.is_subsample_calc;
  m_dbg_res_log_print = (input_data.is_subsample_mode)
                            ? (input_data.is_subsample_calc ? 1 : 0)
                            : 1;
  if (m_dbg_reconfig_log_print > 0) {
    m_dbg_reconfig_log_print--;
  }

  p_analysis_data->lv = ae_info.lv;
  p_analysis_data->iso = ae_info.iso;
  p_analysis_data->afe_gain = ae_info.afe_gain;
  p_analysis_data->frame_rate = ae_info.frame_rate; /* x10 */
  p_analysis_data->is_ae_stable = ae_info.is_ae_stable;
  p_analysis_data->exposure_time = ae_info.exposure_time; /* ns */

  //
  p_analysis_data->sof_timestamp = pd_data.timestamp;

  if (m_debug_pd_dump) {
    uint32_t buf_num = pd_data.pd_stat_num;

    for (uint32_t i = 0; i < buf_num; i++) {
      char fileName[256];
      FILE* fp = nullptr;
      int len = 0;

      len = snprintf(
          fileName, sizeof(fileName),
          "/data/vendor/pdo/%s/0x%x_%05d_srcBuf_"
          "0x%x_size_0x%x_stride_0x%x_sofTS_%" PRId64 "_expTime_%" PRIu64
          "_curLens_%d_%" PRIu64 "_preLens_%d_%" PRIu64 ".raw",
          m_dbg_verif_dump_ts, m_flow_config.pd_profile.sensor_id,
          p_analysis_data->magic_number, pd_data.pd_stat[i].vc_feature,
          pd_data.pd_stat[i].size, pd_data.pd_stat[i].stride, pd_data.timestamp,
          p_analysis_data->exposure_time, p_analysis_data->lens_info.focus_pos,
          p_analysis_data->lens_info.timestamp,
          p_analysis_data->lens_info.prev_focus_pos,
          p_analysis_data->lens_info.prev_timestamp);
      if (len > 0) {
        fp = fopen(fileName, "w");
      }
      if (fp) {
        AFASST_LOGD("dump file : %s", fileName);
        int fw_sz =
            fwrite(reinterpret_cast<const void*>(pd_data.pd_stat[0].raw_data),
                   1, pd_data.pd_stat[0].size, fp);
        if (fw_sz != pd_data.pd_stat[0].size) {
          AFASST_LOGD("[%s] fwrite fail ", __FUNCTION__);
        }
        if (fclose(fp) != 0) {
          AFASST_LOGD("[%s] fclose fail ", __FUNCTION__);
        }
        fp = nullptr;
      } else {
        AFASST_LOGW("[%s] can not dump srcBuf to %s (%p) !!", __FUNCTION__,
                    fileName, fp);
      }
    }
  }

  memcpy(&p_analysis_data->aiseg_info, &aiseg_info,
         sizeof(struct afasst_aiseg_info));

  memcpy(&p_analysis_data->af_info, &af_info, sizeof(struct afasst_af_info));

  if (p_analysis_data->af_info.afasst_roi_num > MAX_SIZE_OF_AFASSIST_ROI) {
    AFASST_LOGE("[%s] dev(%d), ROIs(%d) too much", __FUNCTION__, m_sensor_index,
                p_analysis_data->af_info.afasst_roi_num);
    p_analysis_data->af_info.afasst_roi_num = MAX_SIZE_OF_AFASSIST_ROI;
  }

  // Lens information
  p_analysis_data->vcm_bit_depth = m_vcm_bit_depth;
  memcpy(&(p_analysis_data->lens_info), &lens_info,
         sizeof(struct camera_lens_info));

  /* Flexible ROI */
  for (uint32_t i = 0; i < p_analysis_data->af_info.afasst_roi_num; i++) {
    p_analysis_data->adpt_comp_pos[i] = GetLensAdpCompPos(
        m_sensor_pixel_clock, m_sensor_line_length,
        p_analysis_data->exposure_time, p_analysis_data->sof_timestamp,
        p_analysis_data->lens_info,
        p_analysis_data->af_info.afasst_roi_info[i].roi);
  }
  /* Fixed ROI */
  if ((af_info.afasst_fixed_roi.sub_blk_x > 0) &&
      (af_info.afasst_fixed_roi.sub_blk_y > 0)) {
    std::string str_roi;
    char str_tmp[256];
    int len = 0;

    if (m_debug_enable) {
      len = snprintf(str_tmp, sizeof(str_tmp),
                     "[%s] dev:%d #(%d) @Fixed ROI(%d/"
                     "%d/%d/%d/%d/%d) : ",
                     __FUNCTION__, m_sensor_index,
                     p_analysis_data->magic_number, af_info.afasst_fixed_roi.x,
                     af_info.afasst_fixed_roi.y, af_info.afasst_fixed_roi.width,
                     af_info.afasst_fixed_roi.height,
                     af_info.afasst_fixed_roi.sub_blk_x,
                     af_info.afasst_fixed_roi.sub_blk_y);
      if (len > 0) {
        str_roi = str_roi + str_tmp;
      }
    }

    int32_t y_num = af_info.afasst_fixed_roi.sub_blk_y;
    int32_t roi_h = af_info.afasst_fixed_roi.height / y_num;
    pd_flexible_roi roi;
    roi.x = af_info.afasst_fixed_roi.x;
    roi.y = af_info.afasst_fixed_roi.y;
    roi.width = af_info.afasst_fixed_roi.width;
    roi.height = roi_h;
    roi.info = 0;
    for (uint32_t i = 0; i < y_num; i++) {
      p_analysis_data->fixed_comp_pos[i] = GetLensAdpCompPos(
          m_sensor_pixel_clock, m_sensor_line_length,
          p_analysis_data->exposure_time, p_analysis_data->sof_timestamp,
          p_analysis_data->lens_info, roi);

      roi.y += roi_h;

      if (m_debug_enable) {
        len = snprintf(str_tmp, sizeof(str_tmp), "(%d, %d)", roi.y,
                       p_analysis_data->fixed_comp_pos[i]);
        if (len > 0) {
          str_roi = str_roi + str_tmp;
        }
      }
    }

    if (m_debug_enable) {
      AFASST_LOGD("%s", str_roi.c_str());
    }
  }

  /***************************************************************
   * (5) get information which is corresponding to current buffer.
   ***************************************************************/
  p_analysis_data->gyro_data[0] = sp_info.gyro_data[0];
  p_analysis_data->gyro_data[1] = sp_info.gyro_data[1];
  p_analysis_data->gyro_data[2] = sp_info.gyro_data[2];
  p_analysis_data->gyro_scale =
      (p_analysis_data->gyro_time_stamp != sp_info.gyro_timestamp)
          ? 100 /*SENSOR_GYRO_SCALE*/
          : 0;
  p_analysis_data->gyro_time_stamp = sp_info.gyro_timestamp;

  p_analysis_data->acce_data[0] = sp_info.acce_data[0];
  p_analysis_data->acce_data[1] = sp_info.acce_data[1];
  p_analysis_data->acce_data[2] = sp_info.acce_data[2];
  p_analysis_data->acce_scale =
      (p_analysis_data->acce_time_stamp != sp_info.acce_timestamp)
          ? 100 /*SENSOR_ACCE_SCALE*/
          : 0;
  p_analysis_data->acce_time_stamp = sp_info.acce_timestamp;

  //
  if (m_debug_enable || (m_dbg_reconfig_log_print > 0)) {
    std::string pd_vc_str;
    char str_tmp[256];
    int len = 0;

    len = snprintf(str_tmp, sizeof(str_tmp),
                   "[%s] dev:%d #(%d) @Lens cur_pos:%d cur_ts:%" PRId64
                   " prv_pos:%d "
                   "prv_ts:%" PRId64 " @RAW stat_num:%d sof:%" PRId64 " ",
                   __FUNCTION__, m_sensor_index, p_analysis_data->magic_number,
                   lens_info.focus_pos, lens_info.timestamp,
                   lens_info.prev_focus_pos, lens_info.prev_timestamp,
                   pd_data.pd_stat_num, pd_data.timestamp);
    if (len > 0) {
      pd_vc_str = pd_vc_str + str_tmp;
    }

    for (uint32_t i = 0; i < pd_data.pd_stat_num; i++) {
      const uint32_t* pd_raw_data =
          reinterpret_cast<const uint32_t*>(pd_data.pd_stat[i].raw_data);
      const struct pd_stat_fmt& pd_stat = pd_data.pd_stat[i];

      len = snprintf(str_tmp, sizeof(str_tmp),
                     "vc%d:0x%x w:0x%x h:0x%x raw_h:0x%x stride:0x%x size:0x%x "
                     "data:0x%x/0x%x va:%p , ",
                     i, pd_stat.vc_feature, pd_stat.w, pd_stat.h, pd_stat.raw_h,
                     pd_stat.stride, pd_stat.size, pd_raw_data[0],
                     pd_raw_data[1], pd_data.pd_stat[i].raw_data);
      if (len > 0) {
        pd_vc_str = pd_vc_str + str_tmp;
      }
    }

    len = snprintf(str_tmp, sizeof(str_tmp),
                   "@AF:%d min_pos:%d max_pos:%d search:%d rois:%d ",
                   af_info.frame_number, af_info.search_range_inf,
                   af_info.search_range_mac, af_info.is_af_search,
                   af_info.afasst_roi_num);
    if (len > 0) {
      pd_vc_str = pd_vc_str + str_tmp;
    }
    len = snprintf(
        str_tmp, sizeof(str_tmp),
        "@AE stable:%d exp_time:%" PRId64
        " AGain:%d iso:%d lv:%d @GYRO "
        "data:%d/%d/%d/%d/%" PRId64 " @ACC data:%d/%d/%d/%d/%" PRId64
        " @SENSOR "
        "pixel_clk:%d line_length:%d master_dev:%d subsample:%d/%d\n",
        p_analysis_data->is_ae_stable, p_analysis_data->exposure_time,
        p_analysis_data->afe_gain, p_analysis_data->iso, p_analysis_data->lv,
        p_analysis_data->gyro_data[0], p_analysis_data->gyro_data[1],
        p_analysis_data->gyro_data[2], p_analysis_data->gyro_scale,
        p_analysis_data->gyro_time_stamp, p_analysis_data->acce_data[0],
        p_analysis_data->acce_data[1], p_analysis_data->acce_data[2],
        p_analysis_data->acce_scale, p_analysis_data->acce_time_stamp,
        m_sensor_pixel_clock, m_sensor_line_length,
        p_analysis_data->is_master_dev, p_analysis_data->is_subsample_mode,
        p_analysis_data->is_subsample_calc);
    if (len > 0) {
      pd_vc_str = pd_vc_str + str_tmp;
    }
    AFASST_LOGD("%s", pd_vc_str.c_str());
  }

  if (m_debug_enable) {
#define PRINT_ROI_NUM 10
    uint32_t row_log = af_info.afasst_roi_num / PRINT_ROI_NUM;
    uint32_t win_cnt = 0;

    for (uint32_t i = 0; i <= row_log; i++) {
      std::string pd_vc_str;
      char str_tmp[256];
      int len = 0;
      len = snprintf(str_tmp, sizeof(str_tmp), "[%s] dev:%d #(%d) @ROI<%d> ",
                     __FUNCTION__, m_sensor_index,
                     p_analysis_data->magic_number, i);
      if (len) {
        pd_vc_str = pd_vc_str + str_tmp;
      }
      for (uint32_t j = 0;
           (win_cnt < af_info.afasst_roi_num) && (j < PRINT_ROI_NUM);
           j++, win_cnt++) {
        const struct pd_flexible_roi& roi =
            af_info.afasst_roi_info[win_cnt].roi;
        len = snprintf(str_tmp, sizeof(str_tmp),
                       "win:%2d comp_pos:%3d roi:%4d/%4d/%4d/%4d/%2d type:%2d "
                       "md_en:%d roi_id:%3d, ",
                       win_cnt, p_analysis_data->adpt_comp_pos[win_cnt], roi.x,
                       roi.y, roi.width, roi.height, roi.info,
                       af_info.afasst_roi_info[win_cnt].type,
                       af_info.afasst_roi_info[win_cnt].md_enable,
                       af_info.afasst_roi_info[win_cnt].roi_id);
        if (len > 0) {
          pd_vc_str = pd_vc_str + str_tmp;
        }
      }
      AFASST_LOGD("%s", pd_vc_str.c_str());
    }
  }

  p_analysis_data->dbg_verif_dump_raw = 0;
  if (m_dbg_verif_en) {
    if (m_dbg_verif_dump_raw_num > 0) {
      p_analysis_data->dbg_verif_dump_raw = m_dbg_verif_dump_raw_num;
      m_dbg_verif_dump_raw_num--;
      memcpy(p_analysis_data->dbg_verif_dump_ts, m_dbg_verif_dump_ts,
             sizeof(char) * 64);
    }
  }
  if (m_dbg_search_dump_en) {
    memcpy(p_analysis_data->dbg_verif_dump_ts, m_dbg_verif_dump_ts,
           sizeof(char) * 64);
    p_analysis_data->dbg_verif_dump_raw = (af_info.is_af_search) ? 1 : 0;
  }

  /***************************************************************
   * (6) prepare data buffer and post to calculation thread
   ***************************************************************/
  if (m_pIAfAssitFlow) {
    ret = m_pIAfAssitFlow->Calculate(pd_data, p_analysis_data);

    if (ret == S_3A_OK) {
      std::lock_guard<std::mutex> autoLock(m_result_lock);

      ret = m_pIAfAssitFlow->GetResult(&m_result_data);

      if (ret && m_dbg_verif_en) {
        struct pd_result_package* res_data = nullptr;
        if (m_dbg_verif_for_ai) {
          if (m_result_data.pd_res_pkg[AF_ASSIST_TYPE_AI].algo_type != 0) {
            res_data = &m_result_data.pd_res_pkg[AF_ASSIST_TYPE_AI];
          }
        } else {
          if (m_result_data.pd_res_pkg[AF_ASSIST_TYPE_CV].algo_type != 0) {
            res_data = &m_result_data.pd_res_pkg[AF_ASSIST_TYPE_CV];
          }
        }
        if (res_data != nullptr) {
          VerifyPdFlow(&m_pd_analysis_data, res_data);
        }
      }
    }
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::GetResult(int32_t req_id,
                               struct af_assist_output_result** result_data) {
  std::lock_guard<std::mutex> autoLock(m_result_lock);

  // struct af_assist_output_result* result_tmp = &m_result_data;
  *result_data = &m_result_data;

  if (m_tof_info.is_tof_supported) {
    m_result_data.is_ld_support = 1;
    GetLdResult(&m_result_data);
  } else {
    m_result_data.is_ld_support = 0;
  }
  if (m_pd_algo_type == PD_ALGO_NO) {
    m_result_data.is_pd_support = 0;
  } else {
    m_result_data.is_pd_support = 1;
  }

  m_result_data.is_pd_calc = m_is_pd_calc;
  uint32_t buff_num = static_cast<uint32_t>(m_pd_stat_buf.size());
  if (m_dbg_res_log_print &&
      (m_result_data.is_pd_support || m_result_data.pdp_param.used_num > 0)) {
    for (uint32_t i = 0; i < AF_ASSIST_TYPE_NUM; i++) {
      std::string pd_vc_str;
      char str_tmp[256];
      int len = 0;
      struct pd_result_package& pd_res_pkg = m_result_data.pd_res_pkg[i];

      len = snprintf(str_tmp, sizeof(str_tmp), "[%s] dev:%d #(%d) ",
                     __FUNCTION__, m_sensor_index, req_id);
      if (len > 0) {
        pd_vc_str = pd_vc_str + str_tmp;
      }

      uint32_t log_printf = 0;
      if (m_result_data.pdp_param.used_num > 0 && i == AF_ASSIST_TYPE_CV) {
        log_printf = 1;

        len = snprintf(str_tmp, sizeof(str_tmp), "num_pdp:%d ",
                       m_result_data.pdp_param.used_num);
        if (len > 0) {
          pd_vc_str = pd_vc_str + str_tmp;
        }

        for (uint32_t j = 0; j < m_result_data.pdp_param.used_num; j++) {
          len = snprintf(
              str_tmp, sizeof(str_tmp), "VC:%d(%d/%d/%d/%d/%d/%d) ",
              m_result_data.pdp_param.vc_feature[j],
              m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_dir,
              m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_pow,
              m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_spar_pow,
              m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_spar_hei,
              m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_spar_con0,
              m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_spar_con1);
          if (len > 0) {
            pd_vc_str = pd_vc_str + str_tmp;
          }
        }
      }
      len = snprintf(str_tmp, sizeof(str_tmp),
                     "#(%d, %d) algo_type:%d valid:%d buf_num:%d calc:%d "
                     "num_result:%d ",
                     pd_res_pkg.magic_number, pd_res_pkg.data_number,
                     pd_res_pkg.algo_type, pd_res_pkg.data_valid, buff_num,
                     m_result_data.is_pd_calc, pd_res_pkg.roi_number);
      if (len > 0) {
        pd_vc_str = pd_vc_str + str_tmp;
      }
      for (uint32_t j = 0; j < pd_res_pkg.roi_number; j++) {
        struct pd_flexible_roi_result& roi_res = pd_res_pkg.roi_result[j];

        len = snprintf(str_tmp, sizeof(str_tmp),
                       "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64 ") ",
                       roi_res.roi_info.type, roi_res.roi_info.roi_id,
                       roi_res.roi_info.roi.x, roi_res.roi_info.roi.y,
                       roi_res.roi_info.roi.width, roi_res.roi_info.roi.height,
                       roi_res.cur_focus_pos, roi_res.targ_focus_pos,
                       roi_res.confidence, roi_res.phase_difference);
        if (len > 0) {
          pd_vc_str = pd_vc_str + str_tmp;
        }
      }

      if (pd_res_pkg.algo_type != 0 || log_printf != 0)
        AFASST_LOGD("%s", pd_vc_str.c_str());
    }
  }

  m_result_data.stt_done_num = 0;
  for (uint32_t i = 0; i < 6; i++) {
    m_result_data.stt_done_list[i] = 0xffffffffffffffff;
  }
  if (buff_num > 0) {
    if (m_result_data.is_pd_support && m_is_pd_calc) {
      uint32_t list_cnt = 0;
      uint32_t find = 0;
      uint32_t find_idx = 0;
      std::vector<struct pd_stat_buf>::iterator itr;
      for (itr = m_pd_stat_buf.begin(); itr != m_pd_stat_buf.end(); itr++) {
        if (m_result_data.pd_res_pkg[0].drv_frame_id == itr->drv_frame_id) {
          find = 1;
          break;
        }
        find_idx++;
      }
      if (find == 1) {
        uint32_t last_idx = 0;
        std::vector<struct pd_stat_buf>::iterator tmp;
        for (tmp = m_pd_stat_buf.begin(); tmp != m_pd_stat_buf.end(); tmp++) {
          if (m_result_data.pd_res_pkg[0].last_drv_frame_id ==
              tmp->drv_frame_id) {
            if (last_idx > find_idx) {
              itr = tmp;
              AFASST_LOGD("[%s] dev(%d) PD execut too long (%d->%d)",
                          __FUNCTION__, m_sensor_index, find_idx, last_idx);
            }
            break;
          }
          last_idx++;
        }
        for (tmp = m_pd_stat_buf.begin(); tmp != m_pd_stat_buf.end(); tmp++) {
          m_result_data.stt_done_list[list_cnt] = tmp->drv_frame_id;
          list_cnt++;
          if (itr == tmp)
            break;
        }
        m_result_data.stt_done_num = list_cnt;
        tmp = m_pd_stat_buf.begin();
        m_pd_stat_buf.erase(tmp, tmp + list_cnt);
      }
    } else {
      uint32_t list_cnt = 0;
      std::vector<struct pd_stat_buf>::iterator tmp;
      for (tmp = m_pd_stat_buf.begin(); tmp != m_pd_stat_buf.end(); tmp++) {
        m_result_data.stt_done_list[list_cnt] = tmp->drv_frame_id;
        list_cnt++;
      }
      m_result_data.stt_done_num = list_cnt;
      m_pd_stat_buf.clear();
    }
    if (m_pd_stat_buf.size() > 4) {
      if (m_result_data.stt_done_num == 0) {
        uint32_t list_cnt = 0;
        std::vector<struct pd_stat_buf>::iterator tmp;
        for (tmp = m_pd_stat_buf.begin(); tmp != m_pd_stat_buf.end(); tmp++) {
          m_result_data.stt_done_list[list_cnt] = tmp->drv_frame_id;
          list_cnt++;
        }
        m_result_data.stt_done_num = list_cnt;
        m_pd_stat_buf.clear();
        AFASST_LOGE("[%s] dev(%d) PD execut too long", __FUNCTION__,
                    m_sensor_index);
      }
    }
  }

  // Auto Test Flow
  if (m_cat_enable) {
    struct pd_result_package& pd_res_pkg = m_result_data.pd_res_pkg[0];

    if ((m_cat_info.stt_num < pd_res_pkg.magic_number) ||
        (m_cat_info.data_num < pd_res_pkg.data_number)) {
      m_cat_info.calc_cnt++;
    }
    m_cat_info.stt_num = pd_res_pkg.magic_number;
    m_cat_info.data_num = pd_res_pkg.data_number;

    if (m_cat_info.result_cnt == 100) {
      m_cat_info.freq_ratio = m_cat_info.calc_cnt * 100 / m_cat_info.result_cnt;
      m_cat_info.result_cnt = 0;
      m_cat_info.calc_cnt = 0;
      if ((m_cat_info.sensor_mode_support == 0) ||
          (m_cat_info.flow_support == 0)) {
        m_cat_info.freq_ratio = 100;
      }
    }
    AFASST_LOGW(
        "[CAT][AF] sensor_index:%d sensor_support_pd:%d flow_support_pd:%d "
        "pd_error:%d pd_freq:%d",
        m_sensor_index, m_cat_info.sensor_mode_support, m_cat_info.flow_support,
        m_cat_info.error_status, m_cat_info.freq_ratio);

    m_cat_info.result_cnt++;
  }

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::GetResult(int32_t req_id,
                               std::vector<uint8_t>* const output) {
  int32_t ret = 0;

  output->resize(sizeof(struct af_assist_output_result));
  auto p = reinterpret_cast<struct af_assist_output_result*>(output->data());

  if (p) {
    std::lock_guard<std::mutex> autoLock(m_result_lock);
    if (m_tof_info.is_tof_supported) {
      m_result_data.is_ld_support = 1;
      GetLdResult(&m_result_data);
    } else {
      m_result_data.is_ld_support = 0;
    }
    if (m_pd_algo_type == PD_ALGO_NO) {
      m_result_data.is_pd_support = 0;
    } else {
      m_result_data.is_pd_support = 1;
    }

    m_result_data.is_pd_calc = m_is_pd_calc;
    uint32_t buff_num = static_cast<uint32_t>(m_pd_stat_buf.size());
    if (m_dbg_res_log_print &&
        (m_result_data.is_pd_support || m_result_data.pdp_param.used_num > 0)) {
      for (uint32_t i = 0; i < AF_ASSIST_TYPE_NUM; i++) {
        std::string pd_vc_str;
        char str_tmp[256];
        int len = 0;
        struct pd_result_package& pd_res_pkg = m_result_data.pd_res_pkg[i];

        len = snprintf(str_tmp, sizeof(str_tmp), "[%s] dev:%d #(%d) ",
                       __FUNCTION__, m_sensor_index, req_id);
        if (len > 0) {
          pd_vc_str = pd_vc_str + str_tmp;
        }

        uint32_t log_printf = 0;
        if (m_result_data.pdp_param.used_num > 0 && i == AF_ASSIST_TYPE_CV) {
          log_printf = 1;

          len = snprintf(str_tmp, sizeof(str_tmp), "num_pdp:%d ",
                         m_result_data.pdp_param.used_num);
          if (len > 0) {
            pd_vc_str = pd_vc_str + str_tmp;
          }

          for (uint32_t j = 0; j < m_result_data.pdp_param.used_num; j++) {
            len = snprintf(
                str_tmp, sizeof(str_tmp), "VC:%d(%d/%d/%d/%d/%d/%d) ",
                m_result_data.pdp_param.vc_feature[j],
                m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_dir,
                m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_pow,
                m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_spar_pow,
                m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_spar_hei,
                m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_spar_con0,
                m_result_data.pdp_param.mraw_meta[j].mbn_param.mbn_spar_con1);
            if (len > 0) {
              pd_vc_str = pd_vc_str + str_tmp;
            }
          }
        }

        len = snprintf(str_tmp, sizeof(str_tmp),
                       "#(%d, %d) algo_type:%d valid:%d buf_num:%d calc:%d "
                       "num_result:%d ",
                       pd_res_pkg.magic_number, pd_res_pkg.data_number,
                       pd_res_pkg.algo_type, pd_res_pkg.data_valid, buff_num,
                       m_result_data.is_pd_calc, pd_res_pkg.roi_number);
        if (len > 0) {
          pd_vc_str = pd_vc_str + str_tmp;
        }

        for (uint32_t j = 0; j < pd_res_pkg.roi_number; j++) {
          struct pd_flexible_roi_result& roi_res = pd_res_pkg.roi_result[j];

          len =
              snprintf(str_tmp, sizeof(str_tmp),
                       "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64 ") ",
                       roi_res.roi_info.type, roi_res.roi_info.roi_id,
                       roi_res.roi_info.roi.x, roi_res.roi_info.roi.y,
                       roi_res.roi_info.roi.width, roi_res.roi_info.roi.height,
                       roi_res.cur_focus_pos, roi_res.targ_focus_pos,
                       roi_res.confidence, roi_res.phase_difference);
          if (len > 0) {
            pd_vc_str = pd_vc_str + str_tmp;
          }
        }

        if (pd_res_pkg.algo_type != 0 || log_printf != 0)
          AFASST_LOGD("%s", pd_vc_str.c_str());
      }
    }

    m_result_data.stt_done_num = 0;
    for (uint32_t i = 0; i < 6; i++) {
      m_result_data.stt_done_list[i] = 0xffffffffffffffff;
    }
    if (buff_num > 0) {
      if (m_result_data.is_pd_support && m_is_pd_calc) {
        uint32_t list_cnt = 0;
        uint32_t find = 0;
        uint32_t find_idx = 0;
        std::vector<struct pd_stat_buf>::iterator itr;
        for (itr = m_pd_stat_buf.begin(); itr != m_pd_stat_buf.end(); itr++) {
          if (m_result_data.pd_res_pkg[0].drv_frame_id == itr->drv_frame_id) {
            find = 1;
            break;
          }
          find_idx++;
        }
        if (find == 1) {
          uint32_t last_idx = 0;
          std::vector<struct pd_stat_buf>::iterator tmp;
          for (tmp = m_pd_stat_buf.begin(); tmp != m_pd_stat_buf.end(); tmp++) {
            if (m_result_data.pd_res_pkg[0].last_drv_frame_id ==
                tmp->drv_frame_id) {
              if (last_idx > find_idx) {
                itr = tmp;
                AFASST_LOGD("[%s] dev(%d) PD execut too long (%d->%d)",
                            __FUNCTION__, m_sensor_index, find_idx, last_idx);
              }
              break;
            }
            last_idx++;
          }
          for (tmp = m_pd_stat_buf.begin(); tmp != m_pd_stat_buf.end(); tmp++) {
            m_result_data.stt_done_list[list_cnt] = tmp->drv_frame_id;
            list_cnt++;
            if (itr == tmp)
              break;
          }
          m_result_data.stt_done_num = list_cnt;
          tmp = m_pd_stat_buf.begin();
          m_pd_stat_buf.erase(tmp, tmp + list_cnt);
        }
      } else {
        uint32_t list_cnt = 0;
        std::vector<struct pd_stat_buf>::iterator tmp;
        for (tmp = m_pd_stat_buf.begin(); tmp != m_pd_stat_buf.end(); tmp++) {
          m_result_data.stt_done_list[list_cnt] = tmp->drv_frame_id;
          list_cnt++;
        }
        m_result_data.stt_done_num = list_cnt;
        m_pd_stat_buf.clear();
      }
      if (m_pd_stat_buf.size() > 4) {
        if (m_result_data.stt_done_num == 0) {
          uint32_t list_cnt = 0;
          std::vector<struct pd_stat_buf>::iterator tmp;
          for (tmp = m_pd_stat_buf.begin(); tmp != m_pd_stat_buf.end(); tmp++) {
            m_result_data.stt_done_list[list_cnt] = tmp->drv_frame_id;
            list_cnt++;
          }
          m_result_data.stt_done_num = list_cnt;
          m_pd_stat_buf.clear();
          AFASST_LOGE("[%s] dev(%d) PD execut too long", __FUNCTION__,
                      m_sensor_index);
        }
      }
    }
    memcpy(p, &m_result_data, sizeof(struct af_assist_output_result));
  }

  // Auto Test Flow
  if (m_cat_enable) {
    struct pd_result_package& pd_res_pkg = m_result_data.pd_res_pkg[0];

    if ((m_cat_info.stt_num < pd_res_pkg.magic_number) ||
        (m_cat_info.data_num < pd_res_pkg.data_number)) {
      m_cat_info.calc_cnt++;
    }
    m_cat_info.stt_num = pd_res_pkg.magic_number;
    m_cat_info.data_num = pd_res_pkg.data_number;

    if (m_cat_info.result_cnt == 100) {
      m_cat_info.freq_ratio = m_cat_info.calc_cnt * 100 / m_cat_info.result_cnt;
      m_cat_info.result_cnt = 0;
      m_cat_info.calc_cnt = 0;
      if ((m_cat_info.sensor_mode_support == 0) ||
          (m_cat_info.flow_support == 0)) {
        m_cat_info.freq_ratio = 100;
      }
    }
    AFASST_LOGW(
        "[CAT][AF] sensor_index:%d sensor_support_pd:%d flow_support_pd:%d "
        "pd_error:%d pd_freq:%d",
        m_sensor_index, m_cat_info.sensor_mode_support, m_cat_info.flow_support,
        m_cat_info.error_status, m_cat_info.freq_ratio);

    m_cat_info.result_cnt++;
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::GetSensrRegSetting(uint32_t* size, uint16_t** p_register) {
  int32_t ret = 0;

  if (m_pIAfAssitFlow) {
    ret = m_pIAfAssitFlow->GetSensrRegSetting(size, p_register);
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::SetSensrRegSetting(uint32_t* size, uint16_t** p_register) {
  int32_t ret = 0;

  if (m_pIAfAssitFlow) {
    ret = m_pIAfAssitFlow->SetSensrRegSetting(size, p_register);
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::Stop() {
  int32_t ret = 0;

  AFASST_LOGD("[%s] dev(%d) +", __FUNCTION__, m_sensor_index);

  // wait ConfigThread done
  {
    if (m_cfg_thrd_en) {
      AFASST_LOGD("[%s] dev(%d), wait to config thread", __FUNCTION__,
                  m_sensor_index);
      ::sem_wait(&m_cfg_thrd_sem);
    }
    m_cfg_thrd_en = MFALSE;
    int ret = sem_init(&m_cfg_thrd_sem, 0, 1);
    if (ret == 0) {
      int val = 0;
      ::sem_getvalue(&m_cfg_thrd_sem, &val);
      if (val == 1) {
        AFASST_LOGD("[%s] dev(%d) Sem", __FUNCTION__, m_sensor_index);
        m_cfg_thrd_en = MTRUE;
      }
    }
    m_cfg_done = MFALSE;
  }

  std::lock_guard<std::mutex> autoLock(m_stop_lock);
  m_stop = MTRUE;

  if (m_pdi_tbl) {
    delete[] m_pdi_tbl;
    m_pdi_tbl = nullptr;
    m_pdi_tbl_sz = 0;
    m_pdi_tbl_max_sz = 0;
    m_pdo_x_sz = 0;
    m_pdo_y_sz = 0;
  }

  if (m_pIAfAssitFlow) {
    ret = m_pIAfAssitFlow->Stop();
    m_pIAfAssitFlow = nullptr;
  }

  VerifyPdUninit();

  AFASST_LOGD("[%s] dev(%d) -", __FUNCTION__, m_sensor_index);

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::Uninit() {
  AFASST_LOGD("[%s] dev(%d)", __FUNCTION__, m_sensor_index);
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::GetLensAdpCompPos(uint32_t pixel_clk,
                                       uint32_t line_length,
                                       int64_t exp_time,
                                       int64_t sof_timestamp, /* ns */
                                       const struct camera_lens_info& lens_info,
                                       const struct pd_flexible_roi& roi) {
  int32_t pos = 0;
  int32_t log_lv2 = (m_debug_enable >= 2) ? 1 : 0;

  /* checking lens adaptive compensation is working or not */
  if ((0 < exp_time && exp_time < sof_timestamp) &&
      (0 < lens_info.focus_pos && lens_info.focus_pos <= m_af_max_pos) &&
      (0 < lens_info.timestamp) &&
      (0 < lens_info.prev_focus_pos &&
       lens_info.prev_focus_pos <= m_af_max_pos) &&
      (0 < pixel_clk && 0 < line_length)) {
    int64_t ts_exp_start = sof_timestamp - exp_time;                    // ns
    int64_t line_length_time = 1000000000LL * line_length / pixel_clk;  // ns

    //
    int64_t ts_roi_start = ts_exp_start + roi.y * line_length_time;
    int64_t ts_roi_end =
        ts_roi_start + roi.height * line_length_time + exp_time;
    int64_t time_length_roi = ts_roi_end - ts_roi_start;

    //
    int64_t time_length_pre_pos =
        (ts_roi_start < (lens_info.timestamp * 1000LL))
            ? ((lens_info.timestamp * 1000LL) - ts_roi_start)
            : 0;
    time_length_pre_pos = (time_length_pre_pos < time_length_roi)
                              ? time_length_pre_pos
                              : time_length_roi;

    //
    int64_t time_length_cur_pos =
        ((lens_info.timestamp * 1000LL + 12000000LL) < ts_roi_end)
            ? (ts_roi_end - (lens_info.timestamp * 1000LL + 12000000LL))
            : 0;
    time_length_cur_pos = (time_length_cur_pos < time_length_roi)
                              ? time_length_cur_pos
                              : time_length_roi;

    //
    if (time_length_roi &&
        ((time_length_cur_pos + time_length_pre_pos) <= time_length_roi)) {
      int64_t time_length_mving =
          time_length_roi - time_length_cur_pos - time_length_pre_pos;

      //
      pos = ((lens_info.focus_pos * time_length_cur_pos) +
             (lens_info.prev_focus_pos * time_length_pre_pos) +
             ((lens_info.focus_pos + lens_info.prev_focus_pos) / 2) *
                 time_length_mving) /
            time_length_roi;

      AFASST_LOGD_IF(
          log_lv2,
          "[%s] %d->%d, (%" PRIu64 ":%" PRIu64 "/%" PRIu64 "/%" PRIu64
          "). exTime:%" PRIu64 " ts_sof:%" PRId64
          " ns cur_lens_info(%d, %" PRId64 " us) pre_lens_info(%d, %" PRId64
          " us) pixel_clk:%d line_length:%d ts_exp_s:%" PRIu64
          " line_length_time:%" PRIu64 " ts_roi_s:%" PRIu64 " ts_roi_e:%" PRIu64
          " roi:%d/%d/%d/%d",
          __FUNCTION__, lens_info.focus_pos, pos, time_length_roi,
          time_length_pre_pos, time_length_mving, time_length_cur_pos, exp_time,
          sof_timestamp, lens_info.focus_pos, lens_info.timestamp,
          lens_info.prev_focus_pos, lens_info.prev_timestamp, pixel_clk,
          line_length, ts_exp_start, line_length_time, ts_roi_start, ts_roi_end,
          roi.x, roi.y, roi.width, roi.height);
    } else {
      /*should not be happened*/

      pos = (lens_info.prev_focus_pos > 0) ? lens_info.prev_focus_pos
                                           : lens_info.focus_pos;

      AFASST_LOGW("[%s] abnormal(%" PRIu64 "+%" PRIu64 ">%" PRIu64
                  "). exTime:%" PRIu64 " ts_sof:%" PRId64
                  " ns cur_lens_info(%d, %" PRIu64
                  " us) pre_lens_info(%d, %" PRIu64
                  " us) pixel_clk:%d line_length:%d ts_exp_s:%" PRIu64
                  " line_length_time:%" PRIu64 " ts_roi_s:%" PRIu64
                  " ts_roi_e:%" PRIu64 " roi:%d/%d/%d/%d",
                  __FUNCTION__, time_length_pre_pos, time_length_cur_pos,
                  time_length_roi, exp_time, sof_timestamp, lens_info.focus_pos,
                  lens_info.timestamp, lens_info.prev_focus_pos,
                  lens_info.prev_timestamp, pixel_clk, line_length,
                  ts_exp_start, line_length_time, ts_roi_start, ts_roi_end,
                  roi.x, roi.y, roi.width, roi.height);
    }

  } else {
    pos = (lens_info.prev_focus_pos > 0) ? lens_info.prev_focus_pos
                                         : lens_info.focus_pos;

    AFASST_LOGD_IF(
        log_lv2,
        "[%s] %d not working : exp_time:%" PRIu64 " ts_sof:%" PRId64
        " ns cur_lens_info(%d, %" PRIu64 " us) pre_lens_info(%d, %" PRIu64
        " us) pixel_clock:%d line_length:%d",
        __FUNCTION__, lens_info.focus_pos, exp_time, sof_timestamp,
        lens_info.focus_pos, lens_info.timestamp, lens_info.prev_focus_pos,
        lens_info.prev_timestamp, pixel_clk, line_length);
  }

  pos = Boundary(0, pos, m_af_max_pos);

  return pos;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::VerifyPdInit() {
  // create folder for saving debug information.
  if (m_debug_pd_dump || m_debug_enable || m_dbg_verif_en) {
    char folderName[FILE_NAME_BUFFER_SIZE];
    struct timespec t;
    int len = 0;
    t.tv_sec = t.tv_nsec = 0;
    clock_gettime(CLOCK_MONOTONIC, &t);
    len =
        snprintf(m_dbg_verif_dump_ts, sizeof(char) * 64, "%d_0x%04x_mode_%d_%d",
                 m_sensor_id, m_flow_config.pd_profile.sensor_id,
                 m_flow_config.pd_profile.sensor_mode, (int32_t)t.tv_sec);

    if (len > 0) {
      len = snprintf(folderName, FILE_NAME_BUFFER_SIZE, "/data/vendor/pdo/%s",
                     m_dbg_verif_dump_ts);
    }

    //
    if (len > 0) {
      int32_t err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
      if (0 != err && EEXIST != errno) {
        AFASST_LOGW("DBG : fail to create folder");
      } else {
        AFASST_LOGD("DBG : create folder");
      }
    }
  }

  // Get parameters for verification flow :
  // switch for executing flow.
  m_dbg_verif_run = PROPERTY_GET("vendor.debug.pd_verify_flow.run", 0);

  // calculate one step size.
  int32_t rangeL = PROPERTY_GET("vendor.debug.pd_verify_flow.RangeL", -1);
  int32_t rangeH = PROPERTY_GET("vendor.debug.pd_verify_flow.RangeH", -1);
  int32_t stepNum = PROPERTY_GET("vendor.debug.pd_verify_flow.StepNum", 10);
  int32_t offsetDac = PROPERTY_GET("vendor.debug.pd_verify_flow.OffsetDac", 0);

  m_dbg_verif_range_l =
      (rangeL == -1) ? Boundary(0, m_af_inf_pos - offsetDac, m_af_max_pos)
                     : Boundary(0, rangeL, m_af_max_pos);
  m_dbg_verif_range_h =
      (rangeH == -1) ? Boundary(0, m_af_marco_pos + offsetDac, m_af_max_pos)
                     : Boundary(0, rangeH, m_af_max_pos);
  m_dbg_verif_peak_pos = m_dbg_verif_range_l;
  m_dbg_verif_step_size =
      (m_dbg_verif_range_h - m_dbg_verif_range_l) /
      (Boundary(10, stepNum, m_dbg_verif_range_h - m_dbg_verif_range_l));
  m_dbg_verif_data.clear();

  if (m_dbg_verif_res) {
    delete[] m_dbg_verif_res;
    m_dbg_verif_res = nullptr;
  }

  // calculation times for each step
  m_dbg_verif_calc_num =
      DBG_MOVE_LENS_STABLE_FRAME_NUM +
      Boundary(2, PROPERTY_GET("vendor.debug.pd_verify_flow.CalNum", 10), 20);

  // reset parameter
  m_dbg_verif_calc_cnt = 0;
  m_dbg_verif_pd_res_num = -1;

  if (m_dbg_verif_en && m_dbg_verif_step_size > 0) {
    PROPERTY_SET("vendor.debug.afassist.lockae", "0");
    PROPERTY_SET("vendor.debug.af_motor.disable", "1");

    /* Set m_dbg_verif_range_l as initial position*/
    char value[DBG_PROPERTY_VALUE_MAX] = {'\0'};
    int len = 0;
    len = snprintf(value, DBG_PROPERTY_VALUE_MAX, "%d", m_dbg_verif_range_l);
    if (len > 0) {
      PROPERTY_SET("vendor.debug.af_motor.position", value);
    }

    AFASST_LOGD(
        "[%s] DBG : check initial value lockae(%d) Motordisable(%d) "
        "motorPos(%d)",
        __FUNCTION__, PROPERTY_GET("vendor.debug.afassist.lockae", 0),
        PROPERTY_GET("vendor.debug.af_motor.disable", 0),
        PROPERTY_GET("vendor.debug.af_motor.position", 0));
  } else {
    m_dbg_verif_en = 0;
  }

  AFASST_LOGD(
      "[%s] DBG : verification flow enable(%d), step number(%d) step size(%d), "
      "calculation interval(%d frames), range(%d, %d)",
      __FUNCTION__, m_dbg_verif_en, stepNum, m_dbg_verif_step_size,
      m_dbg_verif_calc_num, m_dbg_verif_range_l, m_dbg_verif_range_l);

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::VerifyPdFlow(struct analysis_data* pAnalysisDa,
                                  struct pd_result_package* pResBuf) {
  if (pAnalysisDa && pResBuf) {
    char value[DBG_PROPERTY_VALUE_MAX] = {'\0'};

    int32_t pos = m_dbg_verif_range_l;

    if (m_dbg_verif_run) {
      char fileName[FILE_NAME_BUFFER_SIZE];
      FILE* fp = nullptr;
      int len = 0;

      // lock AE during verification
      PROPERTY_SET("vendor.debug.afassist.lockae", "1");

      if (((pAnalysisDa->is_ae_stable == 0) &&
           (pAnalysisDa->magic_number < 100)) ||
          (pResBuf->roi_number == 0)) {
        AFASST_LOGD(
            "#(%d) [%s] DBG (verification flow) : dev(%d) En(%d) RunFlow(%d) "
            "is_ae_stable(%d) roi_num(%d) wait to verify",
            pAnalysisDa->magic_number, __FUNCTION__, m_sensor_index,
            m_dbg_verif_en, m_dbg_verif_run, pAnalysisDa->is_ae_stable,
            pResBuf->roi_number);
        return 0;
      }

      if (m_dbg_verif_calc_cnt == 0) {
        char folderName[FILE_NAME_BUFFER_SIZE];
        len = snprintf(folderName, FILE_NAME_BUFFER_SIZE, "/data/vendor/pdo/%s",
                       m_dbg_verif_dump_ts);

        //
        if (len > 0) {
          int32_t err = mkdir(folderName, S_IRWXU | S_IRWXG | S_IRWXO);
          if (0 != err && EEXIST != errno) {
            AFASST_LOGW("DBG : fail to create folder");
          } else {
            AFASST_LOGD("DBG : create folder");
          }
        }
      }

      // verification flow
      m_dbg_verif_calc_cnt++;

      pos =
          m_dbg_verif_range_l + (m_dbg_verif_calc_cnt / m_dbg_verif_calc_num) *
                                    (m_dbg_verif_step_size);

      if (pos <= m_dbg_verif_range_h) {
        /* Dump one pd buffer once VCM is stable */
        if ((DBG_MOVE_LENS_STABLE_FRAME_NUM + 1) ==
            (m_dbg_verif_calc_cnt % m_dbg_verif_calc_num)) {
          m_dbg_verif_pd_res_num =
              PROPERTY_GET("vendor.debug.pd_verify_flow.pdresnum", -1);
        }
        /* Queue pd calculation result once VCM is stable */
        if (DBG_MOVE_LENS_STABLE_FRAME_NUM <
            (m_dbg_verif_calc_cnt % m_dbg_verif_calc_num)) {
          struct dbg_pd_verify _data;
          memset(&_data, 0, sizeof(struct dbg_pd_verify));

//
#if 0
          memcpy(&(_data.cal_res), pResBuf,
                 sizeof(struct pd_result_package));
#endif
          uint32_t roi_cnt = 0;
          struct af_assist_debug_info& dbg_info = pAnalysisDa->af_info.dbg_info;
          for (uint32_t idx = 0; idx < pResBuf->roi_number; idx++) {
            if ((pResBuf->roi_result[idx].roi_info.type == 4) &&
                (pResBuf->roi_result[idx].roi_info.roi_id != 0)) {
              uint32_t dbg_roi_num = dbg_info.alt_roi_num;
              for (uint32_t i = 0; i < dbg_roi_num; i++) {
                if (dbg_info.alt_roi_id[i] == 0)
                  break;
                if (dbg_info.alt_roi_id[i] ==
                    pResBuf->roi_result[idx].roi_info.roi_id) {
                  _data.focus_value[roi_cnt] = dbg_info.alt_roi_fv[i];
                  break;
                }
              }
              memcpy(&_data.roi_result[roi_cnt], &pResBuf->roi_result[idx],
                     sizeof(struct pd_flexible_roi_result));
              roi_cnt++;
            }
          }
          _data.roi_number = roi_cnt;
          _data.magic_number = pResBuf->magic_number;
          _data.afe_gain = pAnalysisDa->afe_gain;
          _data.iso = pAnalysisDa->iso;
          _data.exposure_time = pAnalysisDa->exposure_time;
          _data.af_fv = pAnalysisDa->af_info.fv;

          //
          if ((m_dbg_verif_pd_res_num == -1) || (m_dbg_verif_pd_res_num > 0))
            m_dbg_verif_data.push_back(_data);
          if (m_dbg_verif_pd_res_num > 0)
            m_dbg_verif_pd_res_num--;
        }

        /* Dump one pd buffer once VCM is stable */
        if (DBG_MOVE_LENS_STABLE_FRAME_NUM ==
            (m_dbg_verif_calc_cnt % m_dbg_verif_calc_num)) {
          m_dbg_verif_dump_raw_num =
              PROPERTY_GET("vendor.debug.pd_verify_flow.dumprawnum", 1);
        }
      } else {
        //
        len =
            snprintf(fileName, FILE_NAME_BUFFER_SIZE,
                     "/data/vendor/pdo/%s/__pd_verification_0x%x_%d_%s_%s.csv",
                     m_dbg_verif_dump_ts, m_flow_config.pd_profile.sensor_id,
                     m_flow_config.pd_profile.sensor_mode, m_dbg_verif_dump_ts,
                     (m_dbg_verif_for_ai == 1) ? "ai" : "cv");

        if (len > 0) {
          fp = fopen(fileName, "a+");
        }
        if (fp) {
          if (m_dbg_verif_data.size()) {
#define MAX_DUMP_DATA_BUFFER_SIZE 4096
            char dumpDataBuf[MAX_DUMP_DATA_BUFFER_SIZE] = {'\0'};
            char* ptrDumpDataBuf = dumpDataBuf;
            int32_t validBufSz = MAX_DUMP_DATA_BUFFER_SIZE;
            int32_t storedSz = 0;

            //
            uint32_t roi_number = m_dbg_verif_data.at(0).roi_number;
            if (roi_number <= MAX_SIZE_OF_AFASSIST_ROI && 0 < roi_number) {
              //
              if (m_dbg_verif_res) {
                delete[] m_dbg_verif_res;
                m_dbg_verif_res = nullptr;
              }
              m_dbg_verif_res = new struct dbg_linear_regression[roi_number];
              memset(m_dbg_verif_res, 0,
                     sizeof(struct dbg_linear_regression) * roi_number);

              // dump title
              storedSz = snprintf(ptrDumpDataBuf, validBufSz,
                                  "FrmID,ISO,ExpTime,Gain,FV,NumData,");
              if (storedSz > 0) {
                validBufSz -= storedSz;
                ptrDumpDataBuf += storedSz;
              }
              for (uint32_t i = 0; i < roi_number; i++) {
                storedSz =
                    snprintf(ptrDumpDataBuf, validBufSz,
                             "RoiId,CurLens,FV,PD,Confidence,TargetPOS,");
                if (storedSz > 0) {
                  validBufSz -= storedSz;
                  ptrDumpDataBuf += storedSz;
                }
              }
              if (fprintf(fp, "%s\n", dumpDataBuf) < 0) {
                AFASST_LOGD("fprintf fail");
              }

              // dump calculation result
              bool err = false;
              for (std::vector<struct dbg_pd_verify>::iterator itr =
                       m_dbg_verif_data.begin();
                   itr != m_dbg_verif_data.end(); itr++) {
                //
                uint32_t _numROIs = itr->roi_number;

                //
                memset(dumpDataBuf, '\0',
                       sizeof(char) * MAX_DUMP_DATA_BUFFER_SIZE);
                ptrDumpDataBuf = dumpDataBuf;
                validBufSz = MAX_DUMP_DATA_BUFFER_SIZE;
                storedSz = 0;

                //
                storedSz =
                    snprintf(ptrDumpDataBuf, validBufSz,
                             "%d,%d,%" PRIu64 ",%d,%" PRId64 ",%d,",
                             itr->magic_number, itr->iso, itr->exposure_time,
                             itr->afe_gain, itr->af_fv, _numROIs);
                if (storedSz > 0) {
                  validBufSz -= storedSz;
                  ptrDumpDataBuf += storedSz;
                }
                if (roi_number == _numROIs) {
                  for (uint32_t i = 0; i < _numROIs; i++) {
                    //
                    storedSz = snprintf(ptrDumpDataBuf, validBufSz,
                                        "%d,%d,%" PRId64 ",%" PRId64 ",%d,%d,",
                                        itr->roi_result[i].roi_info.roi_id,
                                        itr->roi_result[i].cur_focus_pos,
                                        itr->focus_value[i],
                                        itr->roi_result[i].phase_difference,
                                        itr->roi_result[i].confidence,
                                        itr->roi_result[i].targ_focus_pos);
                    if (storedSz > 0) {
                      validBufSz -= storedSz;
                      ptrDumpDataBuf += storedSz;
                    }
                    if (m_dbg_verif_res[i].fv < itr->focus_value[i]) {
                      m_dbg_verif_res[i].fv = itr->focus_value[i];
                      m_dbg_verif_res[i].fv_peak =
                          itr->roi_result[i].cur_focus_pos;
                    }

                    // data for linear regression
                    double _x =
                        static_cast<double>((itr->roi_result[i].cur_focus_pos));
                    double _y = static_cast<double>(
                        (itr->roi_result[i].phase_difference));

                    m_dbg_verif_res[i].roi_id =
                        itr->roi_result[i].roi_info.roi_id;
                    m_dbg_verif_res[i].s_x += _x;
                    m_dbg_verif_res[i].s_y += _y;
                    m_dbg_verif_res[i].s_xx += _x * _x;
                    m_dbg_verif_res[i].s_xy += _x * _y;
                  }
                } else {
                  storedSz =
                      snprintf(ptrDumpDataBuf, validBufSz,
                               "number of ROIs are change during "
                               "verification!! abort dump data!! (%d != %d)",
                               roi_number, _numROIs);
                  if (storedSz > 0) {
                    validBufSz -= storedSz;
                    ptrDumpDataBuf += storedSz;
                  }
                  //
                  AFASST_LOGE(
                      "DBG : number of ROIs are change during verification!! "
                      "abort dump data!! (%d != %d)",
                      roi_number, _numROIs);

                  //
                  err = true;
                }
                if (fprintf(fp, "%s\n", dumpDataBuf) < 0) {
                  AFASST_LOGD("fprintf fail");
                }
              }

              //
              if (!err) {
                // linear gression
                double n = m_dbg_verif_data.size();
                for (uint32_t i = 0; i < roi_number; i++) {
                  m_dbg_verif_res[i].slope =
                      (n * m_dbg_verif_res[i].s_xy -
                       m_dbg_verif_res[i].s_x * m_dbg_verif_res[i].s_y) /
                      (n * m_dbg_verif_res[i].s_xx -
                       m_dbg_verif_res[i].s_x * m_dbg_verif_res[i].s_x);
                  m_dbg_verif_res[i].intercept =
                      (m_dbg_verif_res[i].s_y -
                       m_dbg_verif_res[i].slope * m_dbg_verif_res[i].s_x) /
                      n;
                }

                // data for r^2 error
                for (std::vector<struct dbg_pd_verify>::iterator itr =
                         m_dbg_verif_data.begin();
                     itr != m_dbg_verif_data.end(); itr++) {
                  for (uint32_t i = 0; i < roi_number; i++) {
                    double _x =
                        static_cast<double>((itr->roi_result[i].cur_focus_pos));
                    double _y = static_cast<double>(
                        (itr->roi_result[i].phase_difference));
                    double _yres = _y - (m_dbg_verif_res[i].slope * _x +
                                         m_dbg_verif_res[i].intercept);
                    double _res = _y - (m_dbg_verif_res[i].s_y / n);
                    m_dbg_verif_res[i].s_yres += (_yres * _yres);
                    m_dbg_verif_res[i].s_res += (_res * _res);
                  }
                }
                for (uint32_t i = 0; i < roi_number; i++) {
                  m_dbg_verif_res[i].Rsqr =
                      (m_dbg_verif_res[i].s_res - m_dbg_verif_res[i].s_yres) /
                      m_dbg_verif_res[i].s_res;
                  m_dbg_verif_res[i].zero_phase = abs(
                      m_dbg_verif_res[i].intercept / m_dbg_verif_res[i].slope);
                }

                // dump linear regression result
                memset(dumpDataBuf, '\0',
                       sizeof(char) * MAX_DUMP_DATA_BUFFER_SIZE);
                ptrDumpDataBuf = dumpDataBuf;
                validBufSz = MAX_DUMP_DATA_BUFFER_SIZE;
                storedSz = 0;

                // title
                storedSz = snprintf(ptrDumpDataBuf, validBufSz,
                                    "\n\nLinear regression "
                                    "result\nRoiId,Slope,Intercept,Rsqr>0.99,"
                                    "ZeroPhase,FvPeak,DiffRatio<2");
                if (storedSz > 0) {
                  validBufSz -= storedSz;
                  ptrDumpDataBuf += storedSz;
                }
                if (fprintf(fp, "%s\n", dumpDataBuf) < 0) {
                  AFASST_LOGD("fprintf fail");
                }
                // result
                m_dbg_verif_peak_pos = 0;
                for (uint32_t i = 0; i < roi_number; i++) {
                  double slope = 1000 / m_dbg_verif_res[i].slope;
                  double pixel_diff_ratio =
                      static_cast<double>(abs(m_dbg_verif_res[i].fv_peak -
                                              m_dbg_verif_res[i].zero_phase)) /
                      slope;

                  memset(dumpDataBuf, '\0',
                         sizeof(char) * MAX_DUMP_DATA_BUFFER_SIZE);
                  ptrDumpDataBuf = dumpDataBuf;
                  validBufSz = MAX_DUMP_DATA_BUFFER_SIZE;
                  storedSz = 0;

                  //
                  storedSz = snprintf(
                      ptrDumpDataBuf, validBufSz, "%d,%f,%f,%f,%d,%d,%f",
                      m_dbg_verif_res[i].roi_id, slope,
                      m_dbg_verif_res[i].intercept, m_dbg_verif_res[i].Rsqr,
                      m_dbg_verif_res[i].zero_phase, m_dbg_verif_res[i].fv_peak,
                      pixel_diff_ratio);
                  if (storedSz > 0) {
                    validBufSz -= storedSz;
                    ptrDumpDataBuf += storedSz;
                  }
                  if (fprintf(fp, "%s\n", dumpDataBuf) < 0) {
                    AFASST_LOGD("fprintf fail");
                  }
                  m_dbg_verif_peak_pos += m_dbg_verif_res[i].fv_peak;
                }
                m_dbg_verif_peak_pos /= roi_number;
              }
            } else {
              AFASST_LOGE(
                  "DBG : dump calculation result fail : number of ROI is wrong "
                  "(%d)",
                  pResBuf->roi_number);
            }

            //
            if (m_dbg_verif_res) {
              delete[] m_dbg_verif_res;
              m_dbg_verif_res = nullptr;
            }

          } else {
            AFASST_LOGE(
                "DBG : dump calculation result fail : no calculation result");
          }

          if (fclose(fp) != 0) {
            AFASST_LOGD("[%s] fclose fail ", __FUNCTION__);
          }
          fp = nullptr;
        } else {
          AFASST_LOGW("[%s] can not dump calculation result to %s (%p) !!",
                      __FUNCTION__, fileName, fp);
        }

        /******************************************************
         * A verification flow is finished.
         * Clear all status and waiting host trigger command.
         ******************************************************/
        PROPERTY_SET("vendor.debug.afassist.lockae", "0");
        PROPERTY_SET("vendor.debug.pd_verify_flow.run", "0");
        m_dbg_verif_run = 0;
        m_dbg_verif_finish = 1;
        m_dbg_verif_calc_cnt = 0;
        m_dbg_verif_data.clear();
        pos = m_dbg_verif_peak_pos;
      }
    } else {
      PROPERTY_SET("vendor.debug.afassist.lockae", "0");

      m_dbg_verif_calc_cnt = 0;
      m_dbg_verif_data.clear();
      pos = m_dbg_verif_peak_pos;

      /* wait host trigger command*/
      m_dbg_verif_run = PROPERTY_GET("vendor.debug.pd_verify_flow.run", 0);

      struct timespec t;
      int len = 0;
      t.tv_sec = t.tv_nsec = 0;
      clock_gettime(CLOCK_MONOTONIC, &t);
      len = snprintf(m_dbg_verif_dump_ts, sizeof(char) * 64,
                     "%d_0x%4x_mode_%d_%d", m_sensor_id,
                     m_flow_config.pd_profile.sensor_id,
                     m_flow_config.pd_profile.sensor_mode, (int32_t)t.tv_sec);
    }

    int len = snprintf(value, DBG_PROPERTY_VALUE_MAX, "%d", pos);
    if (len > 0) {
      PROPERTY_SET("vendor.debug.af_motor.position", value);
    }

    AFASST_LOGD(
        "#(%d) [%s] DBG (verification flow) : dev(%d) En(%d) RunFlow(%d) "
        "is_ae_stable(%d) cnt(%d) calNum(%d) step size(%d) move lens "
        "to(%s/%d), "
        "lock ae request(%d)",
        pAnalysisDa->magic_number, __FUNCTION__, m_sensor_index, m_dbg_verif_en,
        m_dbg_verif_run, pAnalysisDa->is_ae_stable, m_dbg_verif_calc_cnt,
        m_dbg_verif_calc_num, m_dbg_verif_step_size, value,
        PROPERTY_GET("vendor.debug.af_motor.position", 0),
        PROPERTY_GET("vendor.debug.afassist.lockae", 0));
  }

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::VerifyPdUninit() {
  int32_t dbg_verif_disable =
      PROPERTY_GET("vendor.debug.pd_verify_flow.disable", 0);
  if ((m_dbg_verif_en && m_dbg_verif_finish) || dbg_verif_disable) {
    PROPERTY_SET("vendor.debug.pd_verify_flow.run", "0");
    PROPERTY_SET("vendor.debug.pd_verify_flow.enable", "0");
    PROPERTY_SET("vendor.debug.afassist.lockae", "0");
    PROPERTY_SET("vendor.debug.af_motor.disable", "0");
    m_dbg_verif_finish = 0;
  }

  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::Boundary(int32_t min, int32_t value, int32_t max) {
  if (max < min) {
    max = min;
  }
  if (value < min) {
    value = min;
  }
  if (value > max) {
    value = max;
  }
  return value;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::GetLdResult(struct af_assist_output_result* pResBuf) {
  if (pResBuf == nullptr)
    return 0;

  uint32_t num_of_tof = m_tof_info.num_of_rows * m_tof_info.num_of_cols;

  pResBuf->ld_result.num_of_rows = m_tof_info.num_of_rows;
  pResBuf->ld_result.num_of_cols = m_tof_info.num_of_cols;

  if (num_of_tof > NUMBER_OF_MAX_TOF_DATA) {
    AFASST_LOGE("[%s] dev(%d), TOF data too much (%d)", __FUNCTION__,
                m_sensor_index, num_of_tof);
    num_of_tof = NUMBER_OF_MAX_TOF_DATA;
    pResBuf->ld_result.num_of_cols =
        num_of_tof / pResBuf->ld_result.num_of_rows;
  }

  for (uint32_t i = 0; i < num_of_tof; i++) {
    switch (m_tof_info.error_status[i]) {
      case 0:
        pResBuf->ld_result.confidence[i] = 80;
        break;
      case 1:
      case 2:
        pResBuf->ld_result.confidence[i] = 49;
        break;
      default:
        pResBuf->ld_result.confidence[i] = 20;
        break;
    }

    if (m_tof_info.ranging_distance[i] < 70) {
      pResBuf->ld_result.confidence[i] = 20;
    }

    pResBuf->ld_result.focus_pos[i] =
        TransformDistanceToDAC(m_tof_info.ranging_distance[i]);
    pResBuf->ld_result.distance[i] = m_tof_info.ranging_distance[i];
  }
  pResBuf->ld_result.timestamp = m_tof_info.timestamp;

  if (m_debug_enable) {
    uint32_t nums_res =
        pResBuf->ld_result.num_of_cols * pResBuf->ld_result.num_of_rows;
    uint32_t cnt = 0;
    uint32_t cols = 15;
    uint32_t rows = nums_res / cols;

    for (uint32_t i = 0; i <= rows; i++) {
      std::string ld_res_str;
      char str_tmp[256];
      int len = 0;

      len = snprintf(str_tmp, sizeof(str_tmp),
                     "[%s] dev:%d @LD<%d> dac/conf/dist | ", __FUNCTION__,
                     m_sensor_index, i);
      if (len > 0) {
        ld_res_str = ld_res_str + str_tmp;
      }

      for (uint32_t j = 0; (cnt < nums_res) && (j < cols); j++, cnt++) {
        uint32_t x = cnt % pResBuf->ld_result.num_of_cols;
        uint32_t y = cnt / pResBuf->ld_result.num_of_cols;

        len = snprintf(str_tmp, sizeof(str_tmp), "<%d,%d>:%d/%d/%d , ", x, y,
                       pResBuf->ld_result.focus_pos[cnt],
                       pResBuf->ld_result.confidence[cnt],
                       pResBuf->ld_result.distance[cnt]);
        if (len > 0) {
          ld_res_str = ld_res_str + str_tmp;
        }
      }

      len = snprintf(str_tmp, sizeof(str_tmp), "| ts:%" PRId64 "",
                     pResBuf->ld_result.timestamp);
      if (len > 0) {
        ld_res_str = ld_res_str + str_tmp;
      }
      AFASST_LOGD("%s", ld_res_str.c_str());
    }
  }
  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::TransformDistanceToDAC(int32_t distance) {
  if (distance <= 0)
    return 0;

  // set fd_inf and fd_macro to default if there's no data in OTP
  if (m_af_inf_dist <= m_af_marco_dist) {
    m_af_inf_dist = 5000;
    m_af_marco_dist = 100;
  }
  if (m_af_marco_pos <= m_af_inf_pos) {
    m_af_inf_pos = 0;
    m_af_marco_pos = m_af_max_pos;
  }

  if (distance <= m_af_marco_dist)
    return m_af_marco_pos;
  else if (distance >= m_af_inf_dist)
    return m_af_inf_pos;

  int32_t result_dac = 0;
  // data from OTP
  float inf_pos = static_cast<float>(m_af_inf_pos);        // unit:DAC
  float macro_pos = static_cast<float>(m_af_marco_pos);    // unit:DAC
  float inf_dist = static_cast<float>(m_af_inf_dist);      // unit:mm
  float macro_dist = static_cast<float>(m_af_marco_dist);  // unit:mm
  float inf_dist_rev = 0.0;
  float macro_dist_rev = 0.0;
  float cur_dist = 1000.0 / distance;

  inf_dist_rev = 1000.0 / inf_dist;
  macro_dist_rev = 1000.0 / macro_dist;

  // focusDistance -> DAC
  result_dac = (int32_t)(macro_pos + ((cur_dist - macro_dist_rev) /
                                      (inf_dist_rev - macro_dist_rev) *
                                      (inf_pos - macro_pos)));

  return result_dac;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void AfAssistMgr::PdMergeSort(point* src,
                              uint8_t begin,
                              uint8_t end,
                              point* dst) {
  if (end - begin < 2)
    return;

  uint8_t middle = (begin + end) / 2;

  // recursively sort
  PdMergeSort(dst, begin, middle, src);
  PdMergeSort(dst, middle, end, src);

  // merge the resulting
  uint8_t i = begin, j = middle;
  for (uint8_t k = begin; k < end; k++) {
    if (i < middle && (j >= end || src[i] <= src[j])) {
      dst[k] = src[i];
      i = i + 1;
    } else {
      dst[k] = src[j];
      j = j + 1;
    }
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::TransformPdPixelsCoordinate(
    const int32_t& sensor_mode,
    const int32_t& raw_width,
    const int32_t& raw_height,
    const struct pd_block_info& pd_blk_info,
    point* pd_pixels_coordinate) {
  int32_t pitch_x = pd_blk_info.pitch_x;
  int32_t pitch_y = pd_blk_info.pitch_y;
  int32_t nblk_x = pd_blk_info.blk_num_x;
  int32_t nblk_y = pd_blk_info.blk_num_y;
  int32_t pairNum = pd_blk_info.pair_num;
  /* the offset on the left side in full raw */
  int32_t full_lOffx = pd_blk_info.offset_x;
  /* the offset on the top side in full raw */
  int32_t full_lOffy = pd_blk_info.offset_y;

  AFASST_LOGD(
      "SensorMode(%d), pd block info(Offset:%d,%d Pitch:%d,%d PairNum:%d "
      "SubBlk:%d,%d), block number for current sensor mode(%d,%d)",
      sensor_mode, full_lOffx, full_lOffy, pitch_x, pitch_y, pairNum,
      pd_blk_info.sub_blk_w, pd_blk_info.sub_blk_h, nblk_x, nblk_y);

  /*******************************************************************************
   * basic check pd block information.
   *******************************************************************************/
  if ((nblk_x == 0) || (nblk_y == 0) || (pitch_x == 0) || (pitch_y == 0) ||
      (raw_width < (nblk_x * pitch_x)) || (raw_height < (nblk_y * pitch_y))) {
    AFASST_LOGE(
        "block number is not correct (%d) < (%d * %d) or (%d)<(%d * %d)\n",
        raw_width, nblk_x, pitch_x, raw_height, nblk_y, pitch_y);

    return 0;
  }

  /*******************************************************************************
   * Reference crop region and mirrorflip inction to modify PD block
   *information.
   *******************************************************************************/
  // Current image related full size coordinate
  uint32_t crop_idx = sensor_mode;
  if (crop_idx >= MAX_PD_CROP_MODE_NUM) {
    AFASST_LOGE("sensor mode is not correct (%d)\n", sensor_mode);
    crop_idx = 0;
  }
  int32_t crop_x = pd_blk_info.crop[crop_idx][0];
  int32_t crop_y = pd_blk_info.crop[crop_idx][1];

  int32_t raw_lOffx = full_lOffx - crop_x;
  if (crop_x > full_lOffx) {
    double crop_shift_block_x = (static_cast<double>(crop_x - full_lOffx) /
                                 static_cast<double>(pitch_x));
    int shift_block_num = ceil(crop_shift_block_x);
    raw_lOffx = shift_block_num * pitch_x + full_lOffx - crop_x;
    AFASST_LOGD(
        "crop_x(%d), full_lOffx(%d), shift_block_num(%d), "
        "raw_lOffx(%d)",
        crop_x, full_lOffx, shift_block_num, raw_lOffx);
  }
  int32_t raw_lOffy = full_lOffy - crop_y;
  if (crop_y > full_lOffy) {
    double crop_shift_block_y = (static_cast<double>(crop_y - full_lOffy) /
                                 static_cast<double>(pitch_y));
    int shift_block_num = ceil(crop_shift_block_y);
    raw_lOffy = shift_block_num * pitch_y + full_lOffy - crop_y;
    AFASST_LOGD(
        "crop_y(%d), full_lOffy(%d), shift_block_num(%d), "
        "raw_lOffy(%d)",
        crop_y, full_lOffy, shift_block_num, raw_lOffy);
  }

  /*******************************************************************************
   * calculate pd pixels' position by orientation and crop information for
   *general separate function
   *******************************************************************************/
  int32_t cur_lOffx = raw_lOffx;
  int32_t cur_lOffy = raw_lOffy;
  int32_t cur_rOffx = raw_width - cur_lOffx - pitch_x * nblk_x;
  int32_t cur_rOffy = raw_height - cur_lOffy - pitch_y * nblk_y;

  if ((cur_rOffx < 0) || (cur_rOffy < 0)) {
    AFASST_LOGE("cur_rOff(%d, %d) < 0, block number is not correct\n",
                cur_rOffx, cur_rOffy);
    return 0;
  }

  AFASST_LOGD(
      "mirror_flip(%x). block offset for current sensor mode : left side(%d, "
      "%d) right side(%d, %d) crop(%d, %d)\n",
      pd_blk_info.mirror_flip, cur_lOffx, cur_lOffy, cur_rOffx, cur_rOffy,
      crop_x, crop_y);

  for (int32_t Pidx = 0, k = 0; Pidx < pairNum; Pidx++, k += 2) {
    int32_t PosL_X = pd_blk_info.pos_L[Pidx][0] - pd_blk_info.offset_x;
    int32_t PosL_Y = pd_blk_info.pos_L[Pidx][1] - pd_blk_info.offset_y;
    int32_t PosR_X = pd_blk_info.pos_R[Pidx][0] - pd_blk_info.offset_x;
    int32_t PosR_Y = pd_blk_info.pos_R[Pidx][1] - pd_blk_info.offset_y;

    /* mirror*/
    if (pd_blk_info.mirror_flip & 0x1) {
      PosL_X = pitch_x - PosL_X - 1 + cur_rOffx;
      PosR_X = pitch_x - PosR_X - 1 + cur_rOffx;
    } else {
      PosL_X += cur_lOffx;
      PosR_X += cur_lOffx;
    }

    /* flip*/
    if (pd_blk_info.mirror_flip & 0x2) {
      PosL_Y = pitch_y - PosL_Y - 1 + cur_rOffy;
      PosR_Y = pitch_y - PosR_Y - 1 + cur_rOffy;
    } else {
      PosL_Y += cur_lOffy;
      PosR_Y += cur_lOffy;
    }

    /* Final*/
    point LCoordinate(PosL_X, PosL_Y, PD_TYPE_L);
    point RCoordinate(PosR_X, PosR_Y, PD_TYPE_R);

    /* Output*/
    pd_pixels_coordinate[k] = LCoordinate;
    pd_pixels_coordinate[k + 1] = RCoordinate;

    AFASST_LOGD("PDPos [L][%3d %3d]->[%3d %3d], [R][%3d %3d]->[%3d %3d]\n",
                pd_blk_info.pos_L[Pidx][0], pd_blk_info.pos_L[Pidx][1],
                pd_pixels_coordinate[k].x, pd_pixels_coordinate[k].y,
                pd_blk_info.pos_R[Pidx][0], pd_blk_info.pos_R[Pidx][1],
                pd_pixels_coordinate[k + 1].x, pd_pixels_coordinate[k + 1].y);
  }
  return 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::GenPdiTbl(const int32_t& raw_width,
                               const int32_t& raw_height,
                               const int16_t& numblkX,
                               const int16_t& numblkY,
                               const int16_t& pitchX,
                               const int16_t& pitchY,
                               const int16_t& numPixs,
                               point* sortedPixs,
                               const int32_t& pdi_tbl_max_sz,
                               int8_t* pdi_tbl,
                               int32_t* pdi_tbl_sz,
                               int32_t* pdo_x_size,
                               int32_t* pdo_y_size) {
  int32_t ret = 0;

  /*********************
   * calculate table size
   *********************/
  uint32_t tbl_xsz = 0;
  for (uint32_t curIdx = 0, nxtIdx = 0; curIdx < numPixs;) {
    // Define the index range of sorted pixels' array, and y coordinate is the
    // same in this range
    for (nxtIdx = curIdx; nxtIdx < numPixs; nxtIdx++) {
      if (sortedPixs[nxtIdx].y == sortedPixs[curIdx].y)
        continue;
      else
        break;
    }

    AFASST_LOGD("[%s] curIdx(%3d) nxtIdx(%3d) y_coord(%4d)\n", __FUNCTION__,
                curIdx, nxtIdx, sortedPixs[curIdx].y);

    // for each row
    tbl_xsz += 8;

    // for each PD in the row
    for (uint32_t i = curIdx; i < nxtIdx; i++)
      tbl_xsz += 2;

    // next pitch
    curIdx = nxtIdx;
  }
  tbl_xsz *= numblkY;

  if (pdi_tbl_max_sz < tbl_xsz) {
    AFASST_LOGE("[%s] the size of pd table is too samll.\n", __FUNCTION__);
    return ret;
  }

  *pdi_tbl_sz = tbl_xsz;

  AFASST_LOGD("[%s] tbl_xsz(0x%x) numblk(%d,%d) pitch_sz(%d,%d)\n",
              __FUNCTION__, *pdi_tbl_sz, numblkX, numblkY, pitchX, pitchY);

  uint16_t min_pd_area_x = 0xFFFF;
  uint16_t min_pd_area_y = 0xFFFF;
  uint16_t max_pd_area_x = 0x0;
  uint16_t max_pd_area_y = 0x0;

  /*********************
   * generate table information
   *********************/
  uint32_t pdo_ysz = 0;
  uint32_t max_x_num_per_pitch = 0;
  uint32_t table_index = 0;
  uint16_t* ptrTbl = reinterpret_cast<uint16_t*>(pdi_tbl);

  int32_t err = 0;
  // numbers of repeating PD_BLOCK in vertical direction
  for (uint32_t it = 0; it < numblkY; it++) {
    std::string pdi_str;
    char str_tmp[256];
    int len = 0;

    if (it == 0) {
      len = snprintf(str_tmp, sizeof(str_tmp), "[%s] dev:%d, ", __FUNCTION__,
                     m_sensor_index);
      if (len > 0) {
        pdi_str = pdi_str + str_tmp;
      }
    }

    for (uint32_t curIdx = 0, nxtIdx = 0; curIdx < numPixs;) {
      // Define the index range of sorted pixels' array, and y coordinate is the
      // same in this range
      for (nxtIdx = curIdx; nxtIdx < numPixs; nxtIdx++) {
        if (sortedPixs[nxtIdx].y == sortedPixs[curIdx].y)
          continue;
        else
          break;
      }

      // C:  PD table(8: BPC table) XXX:  y coordinate = current_y  XX CX
      uint16_t current_y = sortedPixs[curIdx].y + it * pitchY;
      ptrTbl[table_index++] = 0xC000 | (0x3FFF & current_y);
      pdo_ysz++;

      // 0:  PD table(8: BPC table) XXX:  x coordinate = current_x  XX 0X
      int16_t current_x = sortedPixs[curIdx].x;
      ptrTbl[table_index++] = 0x0000 | (0x3FFF & current_x);

      // 1069 defines the total pixel length between first PD and the last PD.
      // In this case, 1069(HEX) = 4201 pixel width
      uint16_t x_total_distance =
          (numblkX - 1) * pitchX +
          (sortedPixs[nxtIdx - 1].x - sortedPixs[curIdx].x) + 1;
      ptrTbl[table_index++] = 0x0000 | (0x3FFF & x_total_distance);

      // 0001 number of PD types in current line = PNUM(0001) + 1 = 2 PD types
      // (L and R, list in the following lines)
      // from current_idx to index-1 ((index-1)-current_idx+1)  +1 means for the
      // next pitch's first pd; -1: represent 1 for 2 kind of PDs
      uint16_t x_num_per_pitch = nxtIdx - curIdx;
      ptrTbl[table_index++] = 0x0000 | (0x3FFF & (x_num_per_pitch - 1));

      if (it == 0) {
        len = snprintf(str_tmp, sizeof(str_tmp),
                       "pixel: pos(%d, %d) length(%d) pitch(%d), dis: ",
                       current_x, current_y, x_total_distance, x_num_per_pitch);
        if (len > 0) {
          pdi_str = pdi_str + str_tmp;
        }
      }

      // for each PD
      for (uint32_t i = curIdx; i < nxtIdx; i++) {
        // 4008  P1: distance between the first PD and the next PD pixel   (R:4
        // L:0)
        int32_t dis = (i == nxtIdx - 1)
                          ? (pitchX + sortedPixs[curIdx].x) - sortedPixs[i].x
                          : (sortedPixs[i + 1].x - sortedPixs[i].x);

        ptrTbl[table_index++] = sortedPixs[i].type == PD_TYPE_R
                                    ? 0x4000 | (0x3FFF & dis)
                                    : 0x0000 | (0x3FFF & dis);

        if (it == 0) {
          len = snprintf(str_tmp, sizeof(str_tmp), "%d ", dis);
          if (len > 0) {
            pdi_str = pdi_str + str_tmp;
          }
        }

        if (dis < 0 || dis > x_total_distance) {
          uint32_t _cur_x = sortedPixs[i].x;
          uint32_t _cur_y = sortedPixs[i].y;
          uint32_t _nxt_x = (i == nxtIdx - 1) ? pitchX + sortedPixs[curIdx].x
                                              : sortedPixs[i + 1].x;
          uint32_t _nxt_y = (i == nxtIdx - 1) ? pitchY + sortedPixs[curIdx].y
                                              : sortedPixs[i + 1].y;

          AFASST_LOGE(
              "[%s] distance between the current PD [%d,%d] and the next PD "
              "pixel [%d,%d] is %d\n",
              __FUNCTION__, _cur_x, _cur_y, _nxt_x, _nxt_y, dis);

          //
          err = 1;
          break;
        }
      }

      if (it == 0) {
        len = snprintf(str_tmp, sizeof(str_tmp), ", ");
        if (len > 0) {
          pdi_str = pdi_str + str_tmp;
        }
      }

      if (!err) {
        //
        max_x_num_per_pitch = x_num_per_pitch > max_x_num_per_pitch
                                  ? x_num_per_pitch
                                  : max_x_num_per_pitch;

        // Debug information
        min_pd_area_x = (current_x < min_pd_area_x) ? current_x : min_pd_area_x;
        max_pd_area_x =
            (max_pd_area_x < (x_total_distance + sortedPixs[curIdx].x))
                ? x_total_distance + sortedPixs[curIdx].x
                : max_pd_area_x;
        min_pd_area_y = (current_y < min_pd_area_y) ? current_y : min_pd_area_y;
        max_pd_area_y = (max_pd_area_y < current_y) ? current_y : max_pd_area_y;

        //
        curIdx = nxtIdx;
      } else {
        //
        max_x_num_per_pitch = 0;

        //
        min_pd_area_x = 0xFFFF;
        min_pd_area_y = 0xFFFF;
        max_pd_area_x = 0x0;
        max_pd_area_y = 0x0;

        AFASST_LOGE(
            "[%s] generate pd pixel x interval is fail. Please contact image "
            "kernel driver porting owner for checking pd position setting in "
            "pd block information.\n",
            __FUNCTION__);
        break;
      }
    }

    if (it == 0) {
      AFASST_LOGD("%s", pdi_str.c_str());
    }

    //
    if (err) {
      AFASST_LOGE("[%s] generate pd table error.\n", __FUNCTION__);
      break;
    }
  }

  AFASST_LOGD(
      "[%s] maximum x number per pitch(%d) pd_roi:minX(%d), minY(%d), "
      "maxX(%d), maxY(%d) err(%d)\n",
      __FUNCTION__, max_x_num_per_pitch, min_pd_area_x, min_pd_area_y,
      max_pd_area_x, max_pd_area_y, err);

  /* checking HW constraint : (1) pd pixel can not appear at the first line. (2)
   * pd area should less than image size*/
  if ((!err) && (min_pd_area_x < raw_width) && (min_pd_area_y < raw_height)) {
    if (min_pd_area_y == 0) {
      AFASST_LOGE(
          "[%s] PD extraction HW constraint: pd pixel can not appear at the "
          "first line in full size. Please request sensor driver porting owner "
          "to modify sensor driver setting.\n",
          __FUNCTION__);
    }

    // maximum pd pixel in a line (numbers of pixel-1)* 2byte/pixel
    uint32_t x_num_per_row = max_x_num_per_pitch * numblkX;
    uint32_t pdo_xsz = x_num_per_row * 2;

    *pdo_x_size = pdo_xsz;
    *pdo_y_size = pdo_ysz;

    //
    ret = 1;
  } else {
    AFASST_LOGE(
        "[%s] Table can not created because of HW constraint: pd area should "
        "less than image size. Please request sensor driver porting owner to "
        "modify sensor driver setting.\n",
        __FUNCTION__);
  }

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::GetPdiTbl(const int32_t& sensor_mode,
                               const int32_t& raw_width,
                               const int32_t& raw_height,
                               const struct pd_block_info& pd_blk_info,
                               const int32_t& pdi_tbl_max_sz,
                               int8_t* pdi_tbl,
                               int32_t* pdi_tbl_sz,
                               int32_t* pdo_x_size,
                               int32_t* pdo_y_size) {
  int32_t numPair = pd_blk_info.pair_num;
  int32_t numAllPixs = 2 * numPair;

  // allocate resource
  point* allPixs = new point[numAllPixs];
  point* allPixsSorted = new point[numAllPixs];
  memset(allPixs, 0, sizeof(point) * numAllPixs);
  memset(allPixsSorted, 0, sizeof(point) * numAllPixs);

  int32_t ret = TransformPdPixelsCoordinate(sensor_mode, raw_width, raw_height,
                                            pd_blk_info, allPixs);

  if (ret) {
    /* sort pd pixel position from smallest to largest in order to calculate
     * buffer size */
    memcpy(allPixsSorted, allPixs, sizeof(point) * numAllPixs);
    PdMergeSort(allPixs, 0, numAllPixs, allPixsSorted);

    ret = GenPdiTbl(
        raw_width, raw_height, pd_blk_info.blk_num_x, pd_blk_info.blk_num_y,
        pd_blk_info.pitch_x, pd_blk_info.pitch_y, numAllPixs, allPixsSorted,
        pdi_tbl_max_sz, pdi_tbl, pdi_tbl_sz, pdo_x_size, pdo_y_size);
  }

  // delete resource
  delete[] allPixs;
  delete[] allPixsSorted;

  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t AfAssistMgr::GetPdpTuning(struct pd_block_info* pd_blk_info,
                                  int32_t vc_feature,
                                  int32_t dir_tb,
                                  pd_pdp_param* mraw_meta,
                                  uint32_t* pdp_param) {
  int32_t tuning_src = 0;

  struct pd_map_info* p_map_info = nullptr;
  for (uint32_t j = 0; j < 4; j++) {
    if ((vc_feature == pd_blk_info->map_info[j].vc_feature) ||
        ((pd_blk_info->map_info[j].vc_feature == 0) &&
         (pd_blk_info->map_info[j].pd_pattern > 0))) {
      p_map_info = &pd_blk_info->map_info[j];
      break;
    }
  }
  int32_t pdp_hw_verf = PROPERTY_GET("vendor.debug.pdptype.verf", 0);
  if (pdp_hw_verf) {
    tuning_src = 1;
    mraw_meta->mqe_enable = 0;
    mraw_meta->mqe_param.mqe_mode = 0;
    mraw_meta->mobc_enable = 1;
    mraw_meta->mobc_param.mobc_offst0 = 0;
    mraw_meta->mobc_param.mobc_offst1 = 0;
    mraw_meta->mobc_param.mobc_offst2 = 0;
    mraw_meta->mobc_param.mobc_offst3 = 0;
    mraw_meta->mobc_param.mobc_gain0 = 512;
    mraw_meta->mobc_param.mobc_gain1 = 512;
    mraw_meta->mobc_param.mobc_gain2 = 512;
    mraw_meta->mobc_param.mobc_gain3 = 512;
    mraw_meta->sgg_param.sgg_pgn = 0x10;
    mraw_meta->sgg_param.sgg_gmrc_1 = 0x2819100A;
    mraw_meta->sgg_param.sgg_gmrc_2 = 0x00A16640;
    mraw_meta->cpi_param.cpi_th = 920;

    if (pdp_hw_verf == 1) {
      if (dir_tb == 1) {
        mraw_meta->mbn_param.mbn_dir = 1;
        mraw_meta->cpi_param.cpi_dir = 1;
      } else {
        mraw_meta->mbn_param.mbn_dir = 0;
        mraw_meta->cpi_param.cpi_dir = 0;
      }
      mraw_meta->mbn_param.mbn_pow = 2;
      mraw_meta->cpi_param.cpi_pow = 2;
    } else if (pdp_hw_verf == 2) {
      mraw_meta->mbn_param.mbn_dir = 2;
      mraw_meta->cpi_param.cpi_dir = 2;
      mraw_meta->mbn_param.mbn_spar_pow = 1;
      mraw_meta->cpi_param.cpi_spar_pow = 1;
      mraw_meta->mbn_param.mbn_spar_fac = 2;
      mraw_meta->cpi_param.cpi_spar_fac = 2;
    } else if (pdp_hw_verf == 3) {
      mraw_meta->mbn_param.mbn_dir = 3;
      mraw_meta->cpi_param.cpi_dir = 3;
      mraw_meta->mbn_param.mbn_spar_hei = 2;
      mraw_meta->cpi_param.cpi_spar_hei = 2;
      mraw_meta->mbn_param.mbn_spar_con0 = 1;
      mraw_meta->mbn_param.mbn_spar_con1 = 0;
      mraw_meta->cpi_param.cpi_spar_con0 = 1;
      mraw_meta->cpi_param.cpi_spar_con1 = 0;
    }
  } else if (p_map_info) {
    tuning_src = 1;
    mraw_meta->mqe_enable = 0;
    mraw_meta->mqe_param.mqe_mode = 0;
    mraw_meta->mobc_enable = 1;
    mraw_meta->mobc_param.mobc_offst0 = 0;
    mraw_meta->mobc_param.mobc_offst1 = 0;
    mraw_meta->mobc_param.mobc_offst2 = 0;
    mraw_meta->mobc_param.mobc_offst3 = 0;
    mraw_meta->mobc_param.mobc_gain0 = 512;
    mraw_meta->mobc_param.mobc_gain1 = 512;
    mraw_meta->mobc_param.mobc_gain2 = 512;
    mraw_meta->mobc_param.mobc_gain3 = 512;
    mraw_meta->sgg_param.sgg_pgn = 0x10;
    mraw_meta->sgg_param.sgg_gmrc_1 = 0x2819100A;
    mraw_meta->sgg_param.sgg_gmrc_2 = 0x00A16640;
    mraw_meta->cpi_param.cpi_th = 920;
    if (p_map_info->pd_pattern > 0 && dir_tb == 1) {
      mraw_meta->mbn_param.mbn_dir = 1;
      mraw_meta->cpi_param.cpi_dir = 1;
      mraw_meta->mbn_param.mbn_pow = 2;
      mraw_meta->cpi_param.cpi_pow = 2;
    } else if (p_map_info->pd_pattern == 1) {
      mraw_meta->mbn_param.mbn_dir = 0;
      mraw_meta->cpi_param.cpi_dir = 0;
      mraw_meta->mbn_param.mbn_pow = 2;
      mraw_meta->cpi_param.cpi_pow = 2;
    } else if (p_map_info->pd_pattern == 2) {
      int32_t vc_pack_num =
          (pd_blk_info->vc_pack_num > 1) ? pd_blk_info->vc_pack_num : 1;
      mraw_meta->mbn_param.mbn_dir = 2;
      mraw_meta->cpi_param.cpi_dir = 2;
      mraw_meta->mbn_param.mbn_spar_pow = 1;
      mraw_meta->cpi_param.cpi_spar_pow = 1;
      mraw_meta->mbn_param.mbn_spar_fac =
          p_map_info->pd_repetition * vc_pack_num;
      mraw_meta->cpi_param.cpi_spar_fac =
          p_map_info->pd_repetition * vc_pack_num;
    } else if (p_map_info->pd_pattern == 3) {
      mraw_meta->mbn_param.mbn_dir = 3;
      mraw_meta->cpi_param.cpi_dir = 3;
      mraw_meta->mbn_param.mbn_spar_hei = p_map_info->pd_repetition;
      mraw_meta->cpi_param.cpi_spar_hei = p_map_info->pd_repetition;
      uint32_t rept_cnt = 0;
      uint32_t spar_con0[16] = {0};
      uint32_t spar_con1[16] = {0};
      for (uint32_t i = 0; i < p_map_info->pd_repetition; i++) {
        uint32_t rept_calc = 0;
        if (p_map_info->pd_order[i] != p_map_info->pd_order[i + 1]) {
          rept_calc = 1;
          i++;
        } else {
          rept_cnt++;
        }
        if (rept_calc == 1) {
          uint32_t sft = rept_cnt + 1;
          for (uint32_t x = i - sft; x < i; x++) {
            spar_con0[x] = 1;
            spar_con1[x] = 0;
          }
          for (uint32_t x = i; x < i + sft; x++) {
            spar_con0[x] = 0;
            // IMGO/IMGOB opposite (PDP HW DMA issue)
            // spar_con1[x] = (p_map_info->pd_order[x] == 1) ? 0 : 1;
            spar_con1[x] = (p_map_info->pd_order[x] == 0) ? 0 : 1;
          }
          i += rept_cnt;
          rept_cnt = 0;
        }
      }
      mraw_meta->mbn_param.mbn_spar_con0 = 0;
      mraw_meta->mbn_param.mbn_spar_con1 = 0;
      for (uint32_t i = 0; i < p_map_info->pd_repetition; i++) {
        mraw_meta->mbn_param.mbn_spar_con0 |= (spar_con0[i] << i);
        mraw_meta->mbn_param.mbn_spar_con1 |= (spar_con1[i] << i);
      }
      mraw_meta->cpi_param.cpi_spar_con0 = mraw_meta->mbn_param.mbn_spar_con0;
      mraw_meta->cpi_param.cpi_spar_con1 = mraw_meta->mbn_param.mbn_spar_con1;
    }
  } else {
    mraw_meta->mqe_enable = pdp_param[0];
    mraw_meta->mqe_param.mqe_mode = pdp_param[1];
    mraw_meta->mobc_enable = pdp_param[2];
    mraw_meta->mobc_param.mobc_offst0 = pdp_param[3];
    mraw_meta->mobc_param.mobc_offst1 = pdp_param[4];
    mraw_meta->mobc_param.mobc_offst2 = pdp_param[5];
    mraw_meta->mobc_param.mobc_offst3 = pdp_param[6];
    mraw_meta->mobc_param.mobc_gain0 = pdp_param[7];
    mraw_meta->mobc_param.mobc_gain1 = pdp_param[8];
    mraw_meta->mobc_param.mobc_gain2 = pdp_param[9];
    mraw_meta->mobc_param.mobc_gain3 = pdp_param[10];
    mraw_meta->sgg_param.sgg_pgn = pdp_param[11];
    mraw_meta->sgg_param.sgg_gmrc_1 = pdp_param[12];
    mraw_meta->sgg_param.sgg_gmrc_2 = pdp_param[13];
    mraw_meta->mbn_param.mbn_pow = pdp_param[14];
    mraw_meta->mbn_param.mbn_dir = pdp_param[15];
    mraw_meta->cpi_param.cpi_th = pdp_param[16];
    mraw_meta->cpi_param.cpi_pow = pdp_param[17];
    mraw_meta->cpi_param.cpi_dir = pdp_param[18];
    mraw_meta->mbn_param.mbn_spar_hei = pdp_param[19];
    mraw_meta->mbn_param.mbn_spar_pow = pdp_param[20];
    mraw_meta->mbn_param.mbn_spar_fac = pdp_param[21];
    mraw_meta->mbn_param.mbn_spar_con1 = pdp_param[22];
    mraw_meta->mbn_param.mbn_spar_con0 = pdp_param[23];
    mraw_meta->cpi_param.cpi_spar_hei = pdp_param[24];
    mraw_meta->cpi_param.cpi_spar_pow = pdp_param[25];
    mraw_meta->cpi_param.cpi_spar_fac = pdp_param[26];
    mraw_meta->cpi_param.cpi_spar_con1 = pdp_param[27];
    mraw_meta->cpi_param.cpi_spar_con0 = pdp_param[28];
  }

  // mraw_meta->lsc_enable = MFALSE;
  // mraw_meta->lsci_enable = MFALSE;

  return tuning_src;
}

int32_t AfAssistMgr::Process(eAFAssistCtrl process_id,
                             void* data,
                             int32_t data_sz) {
  int32_t ret = 1;

  af_assist_Group* group = reinterpret_cast<af_assist_Group*>(data);

  switch (process_id) {
    case AFASSIST_INIT:
      if (group != nullptr) {
        if (group->number > 0) {
          UtilFuncPtr* func_ptr =
              reinterpret_cast<UtilFuncPtr*>(group->units[0].data);
          int32_t src_sz = group->units[0].size;
          int32_t tar_sz = sizeof(UtilFuncPtr);
          if (tar_sz == src_sz) {
            Init(*func_ptr);
          } else {
            AFASST_LOGE("[%s] no INIT due to the size(%d,%d) is wrong",
                        __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
      break;

    case AFASSIST_CONFIG:
      if (group != nullptr) {
        if (group->number > 0) {
          af_assist_config_info* config_info =
              reinterpret_cast<af_assist_config_info*>(group->units[0].data);
          int32_t src_sz = group->units[0].size;
          int32_t tar_sz = sizeof(af_assist_config_info);
          if (tar_sz == src_sz) {
            Config(*config_info);
          } else {
            AFASST_LOGE("[%s] no CONFIG due to the size(%d,%d) is wrong",
                        __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
      break;

    case AFASSIST_START:
      Start();
      break;

    case AFASSIST_SET_PARAM:
      SetParam();
      break;

    case AFASSIST_CALCULATE:
      if (group != nullptr) {
        if (group->number > 0) {
          af_assist_calc_info* calc_info =
              reinterpret_cast<af_assist_calc_info*>(group->units[0].data);
          int32_t src_sz = group->units[0].size;
          int32_t tar_sz = sizeof(af_assist_calc_info);
          if (tar_sz == src_sz) {
            Calculate(*calc_info);
          } else {
            AFASST_LOGE("[%s] no CALCULATE due to the size(%d,%d) is wrong",
                        __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
      break;

    case AFASSIST_GET_RESULT:
      if (group != nullptr) {
        if (group->number > 1) {
          int32_t* req_id = reinterpret_cast<int32_t*>(group->units[0].data);
          af_assist_output_result** calc_info =
              reinterpret_cast<af_assist_output_result**>(group->units[1].data);
          GetResult(*req_id, calc_info);
        }
      }
      break;

    case AFASSIST_GET_PARAM:
      if (group != nullptr) {
        if (group->number > 0) {
          af_assist_status_param* status_param =
              reinterpret_cast<af_assist_status_param*>(group->units[0].data);
          int32_t src_sz = group->units[0].size;
          int32_t tar_sz = sizeof(af_assist_status_param);
          if (tar_sz == src_sz) {
            GetParam(*status_param);
          } else {
            AFASST_LOGE("[%s] no GET_PARAM due to the size(%d,%d) is wrong",
                        __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
      break;

    case AFASSIST_STOP:
      Stop();
      break;

    case AFASSIST_UNINIT:
      Uninit();
      break;

    default:
      ret = 0;
      break;
  }
  return 0;
}
