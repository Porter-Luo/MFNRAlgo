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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoTuningProvider_DVS_ME"

#include "internal/hw_dpe_dvs_me_tuning.h"

#include <algorithm>
#include <string>

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)

#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }
#define MY_LOGI_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGI(arg);                \
  }
#define MY_LOGW_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGW(arg);                \
  }
#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

HW_DPE_DVS_ME_Tuning::~HW_DPE_DVS_ME_Tuning() {
  for (auto& t : __tuningMap) {
    if (t.second) {
      delete t.second;
    }
  }
}

bool HW_DPE_DVS_ME_Tuning::retrieveTuningParams(
    StereoHAL::TuningQuery_T& query) {
  DPE_Config* dst = reinterpret_cast<DPE_Config*>(
      query.results[StereoHAL::STEREO_TUNING_NAME[StereoHAL::E_TUNING_HW_DPE]]);

  if (NULL == dst) {
    MY_LOGE("Cannot get target");
    return false;
  }

  DVS_ME_CFG* src = NULL;
  StereoHAL::ENUM_STEREO_SCENARIO scenario =
      static_cast<StereoHAL::ENUM_STEREO_SCENARIO>(
          query.intParams[QUERY_KEY_SCENARIO]);
  if (StereoHAL::eSTEREO_SCENARIO_PREVIEW == scenario &&
      __tuningMap.find(QUERY_KEY_PREVIEW) != __tuningMap.end()) {
    src = __tuningMap[QUERY_KEY_PREVIEW];
  } else if (StereoHAL::eSTEREO_SCENARIO_RECORD == scenario &&
             (__tuningMap.find(QUERY_KEY_RECORD) != __tuningMap.end() ||
              __tuningMap.find(QUERY_KEY_PREVIEW) != __tuningMap.end())) {
    if (__tuningMap.find(QUERY_KEY_RECORD) != __tuningMap.end()) {
      src = __tuningMap[QUERY_KEY_RECORD];
    } else {
      src = __tuningMap[QUERY_KEY_PREVIEW];
    }
  } else {
    src = __tuningMap.begin()->second;
  }

  if (NULL == src) {
    MY_LOGE("Cannot get source");
    return false;
  }

  ::memcpy(&(dst->Dpe_DVSSettings.TuningBuf_ME), src, sizeof(REG_DVS_ME_CFG));

  return true;
}

void HW_DPE_DVS_ME_Tuning::_initDefaultValues() {
  static_assert(sizeof(REG_DVS_ME_CFG) == sizeof(DVS_ME_CFG),
                "REG_DVS_ME_CFG Size is incorrect");
  REG_DVS_ME_CFG config;
  config.DVS_ME_00.Bits.c_cand_num = 48;
  config.DVS_ME_00.Bits.c_dv_start_pos = 511;
  config.DVS_ME_00.Bits.c_cen_ws_mode = 1;
  config.DVS_ME_00.Bits.c_cen_color_thd = 1;
  config.DVS_ME_00.Bits.c_cen_avg_ws_mode = 0;
  config.DVS_ME_00.Bits.c_cen_shape_mode = 1;

  config.DVS_ME_01.Bits.c_lut_cen_c00 = 0;
  config.DVS_ME_01.Bits.c_lut_cen_c01 = 44;
  config.DVS_ME_01.Bits.c_lut_cen_c02 = 80;
  config.DVS_ME_01.Bits.c_lut_cen_c03 = 110;

  config.DVS_ME_02.Bits.c_lut_cen_c04 = 135;
  config.DVS_ME_02.Bits.c_lut_cen_c05 = 173;
  config.DVS_ME_02.Bits.c_lut_cen_c06 = 199;
  config.DVS_ME_02.Bits.c_lut_cen_c07 = 217;

  config.DVS_ME_03.Bits.c_lut_cen_c08 = 229;
  config.DVS_ME_03.Bits.c_lut_cen_c09 = 237;

  config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c0 = 110;
  config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c1 = 120;
  config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c2 = 120;
  config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c3 = 99;

  config.DVS_ME_06.Bits.c_lut_conf_c00 = 91;
  config.DVS_ME_06.Bits.c_lut_conf_c01 = 83;
  config.DVS_ME_06.Bits.c_lut_conf_c02 = 77;

  config.DVS_ME_07.Bits.c_lut_conf_c03 = 72;
  config.DVS_ME_07.Bits.c_lut_conf_c04 = 68;
  config.DVS_ME_07.Bits.c_lut_conf_c05 = 64;
  config.DVS_ME_07.Bits.c_lut_conf_c06 = 61;

  config.DVS_ME_08.Bits.c_rpd_en = 1;
  config.DVS_ME_08.Bits.c_rpd_th = 3;
  config.DVS_ME_08.Bits.c_rpd_damp_range = 80;
  config.DVS_ME_08.Bits.c_fpd_en = 1;
  config.DVS_ME_08.Bits.c_fpd_th = 2;
  config.DVS_ME_08.Bits.c_fpd_damp_range = 10;
  config.DVS_ME_08.Bits.c_autotune_conf_th = 1;

  config.DVS_ME_09.Bits.c_lut_p1_c00 = 55;
  config.DVS_ME_09.Bits.c_lut_p1_c01 = 47;
  config.DVS_ME_09.Bits.c_lut_p1_c02 = 40;

  config.DVS_ME_10.Bits.c_lut_p1_c03 = 34;
  config.DVS_ME_10.Bits.c_lut_p1_c04 = 29;
  config.DVS_ME_10.Bits.c_lut_p1_c05 = 25;

  config.DVS_ME_11.Bits.c_lut_p1_c06 = 22;
  config.DVS_ME_11.Bits.c_lut_p1_c07 = 20;
  config.DVS_ME_11.Bits.c_lut_p1_c08 = 20;

  config.DVS_ME_12.Bits.c_lut_p1_c09 = 20;
  config.DVS_ME_12.Bits.c_lut_p1_c10 = 20;
  config.DVS_ME_12.Bits.c_lut_p1_c11 = 20;

  config.DVS_ME_13.Bits.c_lut_p1_c12 = 20;
  config.DVS_ME_13.Bits.c_lut_p1_c13 = 20;
  config.DVS_ME_13.Bits.c_lut_p1_c14 = 20;

  config.DVS_ME_14.Bits.c_lut_p2_c00 = 150;
  config.DVS_ME_14.Bits.c_lut_p2_c01 = 139;
  config.DVS_ME_14.Bits.c_lut_p2_c02 = 129;

  config.DVS_ME_15.Bits.c_lut_p2_c03 = 121;
  config.DVS_ME_15.Bits.c_lut_p2_c04 = 114;
  config.DVS_ME_15.Bits.c_lut_p2_c05 = 108;

  config.DVS_ME_16.Bits.c_lut_p2_c06 = 103;
  config.DVS_ME_16.Bits.c_lut_p2_c07 = 99;
  config.DVS_ME_16.Bits.c_lut_p2_c08 = 96;

  config.DVS_ME_17.Bits.c_lut_p2_c09 = 93;
  config.DVS_ME_17.Bits.c_lut_p2_c10 = 90;
  config.DVS_ME_17.Bits.c_lut_p2_c11 = 87;

  config.DVS_ME_18.Bits.c_lut_p2_c12 = 84;
  config.DVS_ME_18.Bits.c_lut_p2_c13 = 82;
  config.DVS_ME_18.Bits.c_lut_p2_c14 = 80;

  config.DVS_ME_19.Bits.c_lut_p3_c00 = 0;
  config.DVS_ME_19.Bits.c_lut_p3_c01 = 30;
  config.DVS_ME_19.Bits.c_lut_p3_c02 = 300;

  config.DVS_ME_20.Bits.c_lut_p3_c03 = 300;
  config.DVS_ME_20.Bits.c_lut_p3_c04 = 300;
  config.DVS_ME_20.Bits.c_lut_p3_c05 = 300;

  config.DVS_ME_21.Bits.c_lut_p3_c06 = 300;
  config.DVS_ME_21.Bits.c_lut_p3_c07 = 300;

  config.DVS_ME_22.Bits.c_lut_p4_c00 = 0;
  config.DVS_ME_22.Bits.c_lut_p4_c01 = 10;
  config.DVS_ME_22.Bits.c_lut_p4_c02 = 20;

  config.DVS_ME_23.Bits.c_lut_p4_c03 = 120;
  config.DVS_ME_23.Bits.c_lut_p4_c04 = 120;
  config.DVS_ME_23.Bits.c_lut_p4_c05 = 120;

  config.DVS_ME_24.Bits.c_lut_p4_c06 = 120;
  config.DVS_ME_24.Bits.c_lut_p4_c07 = 120;

  config.DVS_ME_25.Bits.c_wgt_dir_0 = 9;
  config.DVS_ME_25.Bits.c_wgt_dir_1 = 7;
  config.DVS_ME_25.Bits.c_wgt_dir_2 = 9;
  config.DVS_ME_25.Bits.c_wgt_dir_3 = 7;
  config.DVS_ME_25.Bits.c_wgt_dir_4 = 9;

  config.DVS_ME_26.Bits.c_compress_2x_en = 1;
  config.DVS_ME_26.Bits.c_apd_en = 1;
  config.DVS_ME_26.Bits.c_apd_th = 6;
  config.DVS_ME_26.Bits.c_apd_chk_ratio = 3;
  config.DVS_ME_26.Bits.c_pattern_for_p3 = 4;

  config.DVS_ME_27.Bits.c_conf_dv_diff = 1;
  config.DVS_ME_27.Bits.c_bypass_p3_thd = 1;
  config.DVS_ME_27.Bits.c_p3_by_conf_rpd = 1;
  config.DVS_ME_27.Bits.c_p3_conf_thd = 0;
  config.DVS_ME_27.Bits.c_conf_cost_diff = 50;

  config.DVS_ME_28.Bits.c_bypass_p4_thd = 1;
  config.DVS_ME_28.Bits.c_p4_max_clr_sft_bit = 4;
  config.DVS_ME_28.Bits.c_p4_clr_sft_bit = 4;
  config.DVS_ME_28.Bits.c_p4_en = 0;
  config.DVS_ME_28.Bits.c_blk_diff_thd = 15;
  config.DVS_ME_28.Bits.c_blk_diff_en = 1;

  config.DVS_ME_29.Bits.c_lut_s_conf_c03 = 15;
  config.DVS_ME_29.Bits.c_lut_s_conf_c04 = 12;
  config.DVS_ME_29.Bits.c_lut_s_conf_c05 = 10;
  config.DVS_ME_29.Bits.c_lut_s_conf_c06 = 9;

  config.DVS_ME_30.Bits.c_lut_s_conf_c00 = 30;
  config.DVS_ME_30.Bits.c_lut_s_conf_c01 = 24;
  config.DVS_ME_30.Bits.c_lut_s_conf_c02 = 19;

  config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c00 = 2;
  config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c01 = 2;
  config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c02 = 3;
  config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c03 = 3;
  config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c04 = 4;
  config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c05 = 5;
  config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c06 = 6;

  config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c00 = 11;
  config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c01 = 11;
  config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c02 = 12;
  config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c03 = 12;
  config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c04 = 13;
  config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c05 = 13;
  config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c06 = 14;

  config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c03 = 21;
  config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c04 = 23;
  config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c05 = 25;
  config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c06 = 27;

  config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c00 = 10;
  config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c01 = 15;
  config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c02 = 18;

  config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c03 = 65;
  config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c04 = 67;
  config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c05 = 68;
  config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c06 = 70;

  config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c00 = 53;
  config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c01 = 58;
  config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c02 = 62;

  config.DVS_ME_37.Bits.c_r_propagate_left_bound = 0;
  config.DVS_ME_37.Bits.c_r_propagate_right_bound = 0;
  config.DVS_ME_37.Bits.c_l_propagate_left_bound = 32;
  config.DVS_ME_37.Bits.c_l_propagate_right_bound = 32;

  config.DVS_ME_38.Bits.c_lut_blk_diff_c04 = 110;
  config.DVS_ME_38.Bits.c_lut_blk_diff_c05 = 160;
  config.DVS_ME_38.Bits.c_lut_blk_diff_c06 = 220;
  config.DVS_ME_38.Bits.c_lut_blk_diff_c07 = 255;

  config.DVS_ME_39.Bits.c_lut_blk_diff_c00 = 0;
  config.DVS_ME_39.Bits.c_lut_blk_diff_c01 = 20;
  config.DVS_ME_39.Bits.c_lut_blk_diff_c02 = 40;
  config.DVS_ME_39.Bits.c_lut_blk_diff_c03 = 70;

  // config.DVS_DEBUG.Bits.c_dvme_ramp_out_en

  // config.DVS_ME_RESERVED.Bits.c_dvs_me_reserved

  // config.DVS_ME_ATPG.Bits.dvs_me_atpg_ct
  // config.DVS_ME_ATPG.Bits.dvs_me_atpg_ob
  // config.DVS_ME_ATPG.Bits.c_dvs_me_dbuf_en

  config.DVS_ME_40.Bits.c_tpd_cc_en = 1;
  config.DVS_ME_40.Bits.c_tpd_opt_en = 1;
  config.DVS_ME_40.Bits.c_tpd_dx_mul_for_dydx_th_c0 = 5;
  config.DVS_ME_40.Bits.c_tpd_dx_mul_for_dydx_th_c1 = 5;
  config.DVS_ME_40.Bits.c_tpd_ada_dy_th_lowerbound_c0 = 3;
  config.DVS_ME_40.Bits.c_tpd_ada_dy_th_lowerbound_c1 = 10;
  config.DVS_ME_40.Bits.c_tpd_luma_mul_for_ada_dy_th_c0 = 1;
  config.DVS_ME_40.Bits.c_tpd_luma_mul_for_ada_dy_th_c1 = 8;
  config.DVS_ME_40.Bits.c_tpd_cc_min_mask_width = 4;

  config.DVS_ME_41.Bits.c_tpd_tolerance_cc_c0 = 0;
  config.DVS_ME_41.Bits.c_tpd_tolerance_cc_c1 = 1;
  config.DVS_ME_41.Bits.c_tpd_tolerance_opt_c0 = 0;
  config.DVS_ME_41.Bits.c_tpd_tolerance_opt_c1 = 0;

  DVS_ME_CFG* tuningBuffer = new DVS_ME_CFG();
  ::memcpy(tuningBuffer, &config, sizeof(config));
  __tuningMap[QUERY_KEY_PREVIEW] = tuningBuffer;
}

void HW_DPE_DVS_ME_Tuning::log(FastLogger& logger, bool inJSON) {
  if (inJSON) {
    return StereoTuningBase::log(logger, inJSON);
  }

  logger.FastLogD("%s", "===== DVS ME Parameters =====");
  for (auto& tuning : __tuningMap) {
    DVS_ME_CFG* tuningBuffer = tuning.second;
    REG_DVS_ME_CFG config;
    ::memcpy(&config, tuningBuffer, sizeof(config));
    logger.FastLogD("Scenario                      %s", tuning.first.c_str())
        .FastLogD("c_cand_num                    %d",
                  config.DVS_ME_00.Bits.c_cand_num)
        .FastLogD("c_dv_start_pos                %d",
                  config.DVS_ME_00.Bits.c_dv_start_pos)
        .FastLogD("c_cen_ws_mode                 %d",
                  config.DVS_ME_00.Bits.c_cen_ws_mode)
        .FastLogD("c_cen_color_thd               %d",
                  config.DVS_ME_00.Bits.c_cen_color_thd)
        .FastLogD("c_cen_avg_ws_mode             %d",
                  config.DVS_ME_00.Bits.c_cen_avg_ws_mode)
        .FastLogD("c_cen_shape_mode              %d",
                  config.DVS_ME_00.Bits.c_cen_shape_mode)
        .FastLogD(
            "c_lut_cen(10)                 [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d, % 3d, % 3d, % 3d]",
            config.DVS_ME_01.Bits.c_lut_cen_c00,
            config.DVS_ME_01.Bits.c_lut_cen_c01,
            config.DVS_ME_01.Bits.c_lut_cen_c02,
            config.DVS_ME_01.Bits.c_lut_cen_c03,
            config.DVS_ME_02.Bits.c_lut_cen_c04,
            config.DVS_ME_02.Bits.c_lut_cen_c05,
            config.DVS_ME_02.Bits.c_lut_cen_c06,
            config.DVS_ME_02.Bits.c_lut_cen_c07,
            config.DVS_ME_03.Bits.c_lut_cen_c08,
            config.DVS_ME_03.Bits.c_lut_cen_c09)
        .FastLogD("c_cen_ft_cmp_wt(4)            [% 3d, % 3d, % 3d, % 3d]",
                  config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c0,
                  config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c1,
                  config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c2,
                  config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c3)
        .FastLogD(
            "c_lut_conf(7)                 [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d]",
            config.DVS_ME_06.Bits.c_lut_conf_c00,
            config.DVS_ME_06.Bits.c_lut_conf_c01,
            config.DVS_ME_06.Bits.c_lut_conf_c02,
            config.DVS_ME_07.Bits.c_lut_conf_c03,
            config.DVS_ME_07.Bits.c_lut_conf_c04,
            config.DVS_ME_07.Bits.c_lut_conf_c05,
            config.DVS_ME_07.Bits.c_lut_conf_c06)
        .FastLogD("c_rpd_en                      %d",
                  config.DVS_ME_08.Bits.c_rpd_en)
        .FastLogD("c_rpd_th                      %d",
                  config.DVS_ME_08.Bits.c_rpd_th)
        .FastLogD("c_rpd_damp_range              %d",
                  config.DVS_ME_08.Bits.c_rpd_damp_range)
        .FastLogD("c_fpd_en                      %d",
                  config.DVS_ME_08.Bits.c_fpd_en)
        .FastLogD("c_fpd_th                      %d",
                  config.DVS_ME_08.Bits.c_fpd_th)
        .FastLogD("c_fpd_damp_range              %d",
                  config.DVS_ME_08.Bits.c_fpd_damp_range)
        .FastLogD("c_autotune_conf_th            %d",
                  config.DVS_ME_08.Bits.c_autotune_conf_th)
        .FastLogD(
            "c_lut_p1(15)                  [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d, % 3d, % 3d, % 3d, % 3d, % 3d, % 3d, % 3d, % 3d]",
            config.DVS_ME_09.Bits.c_lut_p1_c00,
            config.DVS_ME_09.Bits.c_lut_p1_c01,
            config.DVS_ME_09.Bits.c_lut_p1_c02,
            config.DVS_ME_10.Bits.c_lut_p1_c03,
            config.DVS_ME_10.Bits.c_lut_p1_c04,
            config.DVS_ME_10.Bits.c_lut_p1_c05,
            config.DVS_ME_11.Bits.c_lut_p1_c06,
            config.DVS_ME_11.Bits.c_lut_p1_c07,
            config.DVS_ME_11.Bits.c_lut_p1_c08,
            config.DVS_ME_12.Bits.c_lut_p1_c09,
            config.DVS_ME_12.Bits.c_lut_p1_c10,
            config.DVS_ME_12.Bits.c_lut_p1_c11,
            config.DVS_ME_13.Bits.c_lut_p1_c12,
            config.DVS_ME_13.Bits.c_lut_p1_c13,
            config.DVS_ME_13.Bits.c_lut_p1_c14)
        .FastLogD(
            "c_lut_p2(15)                  [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d, % 3d, % 3d, % 3d, % 3d, % 3d, % 3d, % 3d, % 3d]",
            config.DVS_ME_14.Bits.c_lut_p2_c00,
            config.DVS_ME_14.Bits.c_lut_p2_c01,
            config.DVS_ME_14.Bits.c_lut_p2_c02,
            config.DVS_ME_15.Bits.c_lut_p2_c03,
            config.DVS_ME_15.Bits.c_lut_p2_c04,
            config.DVS_ME_15.Bits.c_lut_p2_c05,
            config.DVS_ME_16.Bits.c_lut_p2_c06,
            config.DVS_ME_16.Bits.c_lut_p2_c07,
            config.DVS_ME_16.Bits.c_lut_p2_c08,
            config.DVS_ME_17.Bits.c_lut_p2_c09,
            config.DVS_ME_17.Bits.c_lut_p2_c10,
            config.DVS_ME_17.Bits.c_lut_p2_c11,
            config.DVS_ME_18.Bits.c_lut_p2_c12,
            config.DVS_ME_18.Bits.c_lut_p2_c13,
            config.DVS_ME_18.Bits.c_lut_p2_c14)
        .FastLogD(
            "c_lut_p3(8)                   [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d, % 3d]",
            config.DVS_ME_19.Bits.c_lut_p3_c00,
            config.DVS_ME_19.Bits.c_lut_p3_c01,
            config.DVS_ME_19.Bits.c_lut_p3_c02,
            config.DVS_ME_20.Bits.c_lut_p3_c03,
            config.DVS_ME_20.Bits.c_lut_p3_c04,
            config.DVS_ME_20.Bits.c_lut_p3_c05,
            config.DVS_ME_21.Bits.c_lut_p3_c06,
            config.DVS_ME_21.Bits.c_lut_p3_c07)
        .FastLogD(
            "c_lut_p4(8)                   [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d, % 3d]",
            config.DVS_ME_22.Bits.c_lut_p4_c00,
            config.DVS_ME_22.Bits.c_lut_p4_c01,
            config.DVS_ME_22.Bits.c_lut_p4_c02,
            config.DVS_ME_23.Bits.c_lut_p4_c03,
            config.DVS_ME_23.Bits.c_lut_p4_c04,
            config.DVS_ME_23.Bits.c_lut_p4_c05,
            config.DVS_ME_24.Bits.c_lut_p4_c06,
            config.DVS_ME_24.Bits.c_lut_p4_c07)
        .FastLogD("c_wgt_dir_0                   %d",
                  config.DVS_ME_25.Bits.c_wgt_dir_0)
        .FastLogD("c_wgt_dir_1                   %d",
                  config.DVS_ME_25.Bits.c_wgt_dir_1)
        .FastLogD("c_wgt_dir_2                   %d",
                  config.DVS_ME_25.Bits.c_wgt_dir_2)
        .FastLogD("c_wgt_dir_3                   %d",
                  config.DVS_ME_25.Bits.c_wgt_dir_3)
        .FastLogD("c_wgt_dir_4                   %d",
                  config.DVS_ME_25.Bits.c_wgt_dir_4)
        .FastLogD("c_compress_2x_en              %d",
                  config.DVS_ME_26.Bits.c_compress_2x_en)
        .FastLogD("c_apd_en                      %d",
                  config.DVS_ME_26.Bits.c_apd_en)
        .FastLogD("c_apd_th                      %d",
                  config.DVS_ME_26.Bits.c_apd_th)
        .FastLogD("c_apd_chk_ratio               %d",
                  config.DVS_ME_26.Bits.c_apd_chk_ratio)
        .FastLogD("c_pattern_for_p3              %d",
                  config.DVS_ME_26.Bits.c_pattern_for_p3)
        .FastLogD("c_conf_dv_diff                %d",
                  config.DVS_ME_27.Bits.c_conf_dv_diff)
        .FastLogD("c_bypass_p3_thd               %d",
                  config.DVS_ME_27.Bits.c_bypass_p3_thd)
        .FastLogD("c_p3_by_conf_rpd              %d",
                  config.DVS_ME_27.Bits.c_p3_by_conf_rpd)
        .FastLogD("c_p3_conf_thd                 %d",
                  config.DVS_ME_27.Bits.c_p3_conf_thd)
        .FastLogD("c_conf_cost_diff              %d",
                  config.DVS_ME_27.Bits.c_conf_cost_diff)
        .FastLogD("c_bypass_p4_thd               %d",
                  config.DVS_ME_28.Bits.c_bypass_p4_thd)
        .FastLogD("c_p4_max_clr_sft_bit          %d",
                  config.DVS_ME_28.Bits.c_p4_max_clr_sft_bit)
        .FastLogD("c_p4_clr_sft_bit              %d",
                  config.DVS_ME_28.Bits.c_p4_clr_sft_bit)
        .FastLogD("c_p4_en                       %d",
                  config.DVS_ME_28.Bits.c_p4_en)
        .FastLogD("c_blk_diff_thd                %d",
                  config.DVS_ME_28.Bits.c_blk_diff_thd)
        .FastLogD("c_blk_diff_en                 %d",
                  config.DVS_ME_28.Bits.c_blk_diff_en)
        .FastLogD(
            "c_lut_s_conf(7)               [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d]",
            config.DVS_ME_30.Bits.c_lut_s_conf_c00,
            config.DVS_ME_30.Bits.c_lut_s_conf_c01,
            config.DVS_ME_30.Bits.c_lut_s_conf_c02,
            config.DVS_ME_29.Bits.c_lut_s_conf_c03,
            config.DVS_ME_29.Bits.c_lut_s_conf_c04,
            config.DVS_ME_29.Bits.c_lut_s_conf_c05,
            config.DVS_ME_29.Bits.c_lut_s_conf_c06)
        .FastLogD(
            "c_lut_uq_mode_level_diff(7)   [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d]",
            config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c00,
            config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c01,
            config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c02,
            config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c03,
            config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c04,
            config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c05,
            config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c06)
        .FastLogD(
            "c_lut_s_uq_mode_level_diff(7) [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d]",
            config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c00,
            config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c01,
            config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c02,
            config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c03,
            config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c04,
            config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c05,
            config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c06)
        .FastLogD(
            "c_lut_uq_count_ratio(7)       [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d]",
            config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c00,
            config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c01,
            config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c02,
            config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c03,
            config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c04,
            config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c05,
            config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c06)
        .FastLogD(
            "c_lut_s_uq_count_ratio(7)     [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d]",
            config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c00,
            config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c01,
            config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c02,
            config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c03,
            config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c04,
            config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c05,
            config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c06)
        .FastLogD("c_r_propagate_left_bound      %d",
                  config.DVS_ME_37.Bits.c_r_propagate_left_bound)
        .FastLogD("c_r_propagate_right_bound     %d",
                  config.DVS_ME_37.Bits.c_r_propagate_right_bound)
        .FastLogD("c_l_propagate_left_bound      %d",
                  config.DVS_ME_37.Bits.c_l_propagate_left_bound)
        .FastLogD("c_l_propagate_right_bound     %d",
                  config.DVS_ME_37.Bits.c_l_propagate_right_bound)
        .FastLogD(
            "c_lut_blk_diff(8)             [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d, % 3d]",
            config.DVS_ME_39.Bits.c_lut_blk_diff_c00,
            config.DVS_ME_39.Bits.c_lut_blk_diff_c01,
            config.DVS_ME_39.Bits.c_lut_blk_diff_c02,
            config.DVS_ME_39.Bits.c_lut_blk_diff_c03,
            config.DVS_ME_38.Bits.c_lut_blk_diff_c04,
            config.DVS_ME_38.Bits.c_lut_blk_diff_c05,
            config.DVS_ME_38.Bits.c_lut_blk_diff_c06,
            config.DVS_ME_38.Bits.c_lut_blk_diff_c07)
        .FastLogD("c_tpd_cc_en                   %d",
                  config.DVS_ME_40.Bits.c_tpd_cc_en)
        .FastLogD("c_tpd_opt_en                  %d",
                  config.DVS_ME_40.Bits.c_tpd_opt_en)
        .FastLogD("c_tpd_dx_mul_for_dydx_th      [%d, %d]",
                  config.DVS_ME_40.Bits.c_tpd_dx_mul_for_dydx_th_c0,
                  config.DVS_ME_40.Bits.c_tpd_dx_mul_for_dydx_th_c1)
        .FastLogD("c_tpd_ada_dy_th_lowerbound    [%d, %d]",
                  config.DVS_ME_40.Bits.c_tpd_ada_dy_th_lowerbound_c0,
                  config.DVS_ME_40.Bits.c_tpd_ada_dy_th_lowerbound_c1)
        .FastLogD("c_tpd_luma_mul_for_ada_dy_th  [%d, %d]",
                  config.DVS_ME_40.Bits.c_tpd_luma_mul_for_ada_dy_th_c0,
                  config.DVS_ME_40.Bits.c_tpd_luma_mul_for_ada_dy_th_c1)
        .FastLogD("c_tpd_cc_min_mask_width       %d",
                  config.DVS_ME_40.Bits.c_tpd_cc_min_mask_width)
        .FastLogD("c_tpd_tolerance_cc            [%d %d]",
                  config.DVS_ME_41.Bits.c_tpd_tolerance_cc_c0,
                  config.DVS_ME_41.Bits.c_tpd_tolerance_cc_c1)
        .FastLogD("c_tpd_tolerance_opt_c0        [%d, %d]",
                  config.DVS_ME_41.Bits.c_tpd_tolerance_opt_c0,
                  config.DVS_ME_41.Bits.c_tpd_tolerance_opt_c1)
        .FastLogD("%s", "-----------------------------");
  }
  logger.print();
}

void HW_DPE_DVS_ME_Tuning::__parseME00(REG_DVS_ME_CFG& config,
                                       const _JSON_TYPE& tuningValues) {
  config.DVS_ME_00.Bits.c_cand_num = _getInt(tuningValues, "c_cand_num");
  config.DVS_ME_00.Bits.c_dv_start_pos =
      _getInt(tuningValues, "c_dv_start_pos");
  config.DVS_ME_00.Bits.c_cen_ws_mode = _getInt(tuningValues, "c_cen_ws_mode");
  config.DVS_ME_00.Bits.c_cen_color_thd =
      _getInt(tuningValues, "c_cen_color_thd");
  config.DVS_ME_00.Bits.c_cen_avg_ws_mode =
      _getInt(tuningValues, "c_cen_avg_ws_mode");
  config.DVS_ME_00.Bits.c_cen_shape_mode =
      _getInt(tuningValues, "c_cen_shape_mode");

  if (_checkArrayAndSize(tuningValues, "c_lut_cen", 10)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_cen"];
    config.DVS_ME_01.Bits.c_lut_cen_c00 = arrayValue[0];
    config.DVS_ME_01.Bits.c_lut_cen_c01 = arrayValue[1];
    config.DVS_ME_01.Bits.c_lut_cen_c02 = arrayValue[2];
    config.DVS_ME_01.Bits.c_lut_cen_c03 = arrayValue[3];
    config.DVS_ME_02.Bits.c_lut_cen_c04 = arrayValue[4];
    config.DVS_ME_02.Bits.c_lut_cen_c05 = arrayValue[5];
    config.DVS_ME_02.Bits.c_lut_cen_c06 = arrayValue[6];
    config.DVS_ME_02.Bits.c_lut_cen_c07 = arrayValue[7];
    config.DVS_ME_03.Bits.c_lut_cen_c08 = arrayValue[8];
    config.DVS_ME_03.Bits.c_lut_cen_c09 = arrayValue[9];
  } else {
    config.DVS_ME_01.Bits.c_lut_cen_c00 =
        _getInt(tuningValues, "c_lut_cen_c00");
    config.DVS_ME_01.Bits.c_lut_cen_c01 =
        _getInt(tuningValues, "c_lut_cen_c01");
    config.DVS_ME_01.Bits.c_lut_cen_c02 =
        _getInt(tuningValues, "c_lut_cen_c02");
    config.DVS_ME_01.Bits.c_lut_cen_c03 =
        _getInt(tuningValues, "c_lut_cen_c03");
    config.DVS_ME_02.Bits.c_lut_cen_c04 =
        _getInt(tuningValues, "c_lut_cen_c04");
    config.DVS_ME_02.Bits.c_lut_cen_c05 =
        _getInt(tuningValues, "c_lut_cen_c05");
    config.DVS_ME_02.Bits.c_lut_cen_c06 =
        _getInt(tuningValues, "c_lut_cen_c06");
    config.DVS_ME_02.Bits.c_lut_cen_c07 =
        _getInt(tuningValues, "c_lut_cen_c07");
    config.DVS_ME_03.Bits.c_lut_cen_c08 =
        _getInt(tuningValues, "c_lut_cen_c08");
    config.DVS_ME_03.Bits.c_lut_cen_c09 =
        _getInt(tuningValues, "c_lut_cen_c09");
  }

  if (_checkArrayAndSize(tuningValues, "c_cen_ft_cmp_wt", 4)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_cen_ft_cmp_wt"];
    config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c0 = arrayValue[0];
    config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c1 = arrayValue[1];
    config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c2 = arrayValue[2];
    config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c3 = arrayValue[3];
  } else {
    config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c0 =
        _getInt(tuningValues, "c_cen_ft_cmp_wt_c0");
    config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c1 =
        _getInt(tuningValues, "c_cen_ft_cmp_wt_c1");
    config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c2 =
        _getInt(tuningValues, "c_cen_ft_cmp_wt_c2");
    config.DVS_ME_04.Bits.c_cen_ft_cmp_wt_c3 =
        _getInt(tuningValues, "c_cen_ft_cmp_wt_c3");
  }

  if (_checkArrayAndSize(tuningValues, "c_lut_conf", 7)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_conf"];
    config.DVS_ME_06.Bits.c_lut_conf_c00 = arrayValue[0];
    config.DVS_ME_06.Bits.c_lut_conf_c01 = arrayValue[1];
    config.DVS_ME_06.Bits.c_lut_conf_c02 = arrayValue[2];
    config.DVS_ME_07.Bits.c_lut_conf_c03 = arrayValue[3];
    config.DVS_ME_07.Bits.c_lut_conf_c04 = arrayValue[4];
    config.DVS_ME_07.Bits.c_lut_conf_c05 = arrayValue[5];
    config.DVS_ME_07.Bits.c_lut_conf_c06 = arrayValue[6];
  } else {
    config.DVS_ME_06.Bits.c_lut_conf_c00 =
        _getInt(tuningValues, "c_lut_conf_c00");
    config.DVS_ME_06.Bits.c_lut_conf_c01 =
        _getInt(tuningValues, "c_lut_conf_c01");
    config.DVS_ME_06.Bits.c_lut_conf_c02 =
        _getInt(tuningValues, "c_lut_conf_c02");
    config.DVS_ME_07.Bits.c_lut_conf_c03 =
        _getInt(tuningValues, "c_lut_conf_c03");
    config.DVS_ME_07.Bits.c_lut_conf_c04 =
        _getInt(tuningValues, "c_lut_conf_c04");
    config.DVS_ME_07.Bits.c_lut_conf_c05 =
        _getInt(tuningValues, "c_lut_conf_c05");
    config.DVS_ME_07.Bits.c_lut_conf_c06 =
        _getInt(tuningValues, "c_lut_conf_c06");
  }

  config.DVS_ME_08.Bits.c_rpd_en = _getInt(tuningValues, "c_rpd_en");
  config.DVS_ME_08.Bits.c_rpd_th = _getInt(tuningValues, "c_rpd_th");
  config.DVS_ME_08.Bits.c_rpd_damp_range =
      _getInt(tuningValues, "c_rpd_damp_range");
  config.DVS_ME_08.Bits.c_fpd_en = _getInt(tuningValues, "c_fpd_en");
  config.DVS_ME_08.Bits.c_fpd_th = _getInt(tuningValues, "c_fpd_th");
  config.DVS_ME_08.Bits.c_fpd_damp_range =
      _getInt(tuningValues, "c_fpd_damp_range");
  config.DVS_ME_08.Bits.c_autotune_conf_th =
      _getInt(tuningValues, "c_autotune_conf_th");

  if (_checkArrayAndSize(tuningValues, "c_lut_p1", 15)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_p1"];
    config.DVS_ME_09.Bits.c_lut_p1_c00 = arrayValue[0];
    config.DVS_ME_09.Bits.c_lut_p1_c01 = arrayValue[1];
    config.DVS_ME_09.Bits.c_lut_p1_c02 = arrayValue[2];
    config.DVS_ME_10.Bits.c_lut_p1_c03 = arrayValue[3];
    config.DVS_ME_10.Bits.c_lut_p1_c04 = arrayValue[4];
    config.DVS_ME_10.Bits.c_lut_p1_c05 = arrayValue[5];
    config.DVS_ME_11.Bits.c_lut_p1_c06 = arrayValue[6];
    config.DVS_ME_11.Bits.c_lut_p1_c07 = arrayValue[7];
    config.DVS_ME_11.Bits.c_lut_p1_c08 = arrayValue[8];
    config.DVS_ME_12.Bits.c_lut_p1_c09 = arrayValue[9];
    config.DVS_ME_12.Bits.c_lut_p1_c10 = arrayValue[10];
    config.DVS_ME_12.Bits.c_lut_p1_c11 = arrayValue[11];
    config.DVS_ME_13.Bits.c_lut_p1_c12 = arrayValue[12];
    config.DVS_ME_13.Bits.c_lut_p1_c13 = arrayValue[13];
    config.DVS_ME_13.Bits.c_lut_p1_c14 = arrayValue[14];
  } else {
    config.DVS_ME_09.Bits.c_lut_p1_c00 = _getInt(tuningValues, "c_lut_p1_c00");
    config.DVS_ME_09.Bits.c_lut_p1_c01 = _getInt(tuningValues, "c_lut_p1_c01");
    config.DVS_ME_09.Bits.c_lut_p1_c02 = _getInt(tuningValues, "c_lut_p1_c02");
    config.DVS_ME_10.Bits.c_lut_p1_c03 = _getInt(tuningValues, "c_lut_p1_c03");
    config.DVS_ME_10.Bits.c_lut_p1_c04 = _getInt(tuningValues, "c_lut_p1_c04");
    config.DVS_ME_10.Bits.c_lut_p1_c05 = _getInt(tuningValues, "c_lut_p1_c05");
    config.DVS_ME_11.Bits.c_lut_p1_c06 = _getInt(tuningValues, "c_lut_p1_c06");
    config.DVS_ME_11.Bits.c_lut_p1_c07 = _getInt(tuningValues, "c_lut_p1_c07");
    config.DVS_ME_11.Bits.c_lut_p1_c08 = _getInt(tuningValues, "c_lut_p1_c08");
    config.DVS_ME_12.Bits.c_lut_p1_c09 = _getInt(tuningValues, "c_lut_p1_c09");
    config.DVS_ME_12.Bits.c_lut_p1_c10 = _getInt(tuningValues, "c_lut_p1_c10");
    config.DVS_ME_12.Bits.c_lut_p1_c11 = _getInt(tuningValues, "c_lut_p1_c11");
    config.DVS_ME_13.Bits.c_lut_p1_c12 = _getInt(tuningValues, "c_lut_p1_c12");
    config.DVS_ME_13.Bits.c_lut_p1_c13 = _getInt(tuningValues, "c_lut_p1_c13");
    config.DVS_ME_13.Bits.c_lut_p1_c14 = _getInt(tuningValues, "c_lut_p1_c14");
  }

  if (_checkArrayAndSize(tuningValues, "c_lut_p2", 15)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_p2"];
    config.DVS_ME_14.Bits.c_lut_p2_c00 = arrayValue[0];
    config.DVS_ME_14.Bits.c_lut_p2_c01 = arrayValue[1];
    config.DVS_ME_14.Bits.c_lut_p2_c02 = arrayValue[2];
    config.DVS_ME_15.Bits.c_lut_p2_c03 = arrayValue[3];
    config.DVS_ME_15.Bits.c_lut_p2_c04 = arrayValue[4];
    config.DVS_ME_15.Bits.c_lut_p2_c05 = arrayValue[5];
    config.DVS_ME_16.Bits.c_lut_p2_c06 = arrayValue[6];
    config.DVS_ME_16.Bits.c_lut_p2_c07 = arrayValue[7];
    config.DVS_ME_16.Bits.c_lut_p2_c08 = arrayValue[8];
    config.DVS_ME_17.Bits.c_lut_p2_c09 = arrayValue[9];
    config.DVS_ME_17.Bits.c_lut_p2_c10 = arrayValue[10];
    config.DVS_ME_17.Bits.c_lut_p2_c11 = arrayValue[11];
    config.DVS_ME_18.Bits.c_lut_p2_c12 = arrayValue[12];
    config.DVS_ME_18.Bits.c_lut_p2_c13 = arrayValue[13];
    config.DVS_ME_18.Bits.c_lut_p2_c14 = arrayValue[14];
  } else {
    config.DVS_ME_14.Bits.c_lut_p2_c00 = _getInt(tuningValues, "c_lut_p2_c00");
    config.DVS_ME_14.Bits.c_lut_p2_c01 = _getInt(tuningValues, "c_lut_p2_c01");
    config.DVS_ME_14.Bits.c_lut_p2_c02 = _getInt(tuningValues, "c_lut_p2_c02");
    config.DVS_ME_15.Bits.c_lut_p2_c03 = _getInt(tuningValues, "c_lut_p2_c03");
    config.DVS_ME_15.Bits.c_lut_p2_c04 = _getInt(tuningValues, "c_lut_p2_c04");
    config.DVS_ME_15.Bits.c_lut_p2_c05 = _getInt(tuningValues, "c_lut_p2_c05");
    config.DVS_ME_16.Bits.c_lut_p2_c06 = _getInt(tuningValues, "c_lut_p2_c06");
    config.DVS_ME_16.Bits.c_lut_p2_c07 = _getInt(tuningValues, "c_lut_p2_c07");
    config.DVS_ME_16.Bits.c_lut_p2_c08 = _getInt(tuningValues, "c_lut_p2_c08");
    config.DVS_ME_17.Bits.c_lut_p2_c09 = _getInt(tuningValues, "c_lut_p2_c09");
    config.DVS_ME_17.Bits.c_lut_p2_c10 = _getInt(tuningValues, "c_lut_p2_c10");
    config.DVS_ME_17.Bits.c_lut_p2_c11 = _getInt(tuningValues, "c_lut_p2_c11");
    config.DVS_ME_18.Bits.c_lut_p2_c12 = _getInt(tuningValues, "c_lut_p2_c12");
    config.DVS_ME_18.Bits.c_lut_p2_c13 = _getInt(tuningValues, "c_lut_p2_c13");
    config.DVS_ME_18.Bits.c_lut_p2_c14 = _getInt(tuningValues, "c_lut_p2_c14");
  }

  if (_checkArrayAndSize(tuningValues, "c_lut_p3", 8)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_p3"];
    config.DVS_ME_19.Bits.c_lut_p3_c00 = arrayValue[0];
    config.DVS_ME_19.Bits.c_lut_p3_c01 = arrayValue[1];
    config.DVS_ME_19.Bits.c_lut_p3_c02 = arrayValue[2];
    config.DVS_ME_20.Bits.c_lut_p3_c03 = arrayValue[3];
    config.DVS_ME_20.Bits.c_lut_p3_c04 = arrayValue[4];
    config.DVS_ME_20.Bits.c_lut_p3_c05 = arrayValue[5];
    config.DVS_ME_21.Bits.c_lut_p3_c06 = arrayValue[6];
    config.DVS_ME_21.Bits.c_lut_p3_c07 = arrayValue[7];
  } else {
    config.DVS_ME_19.Bits.c_lut_p3_c00 = _getInt(tuningValues, "c_lut_p3_c00");
    config.DVS_ME_19.Bits.c_lut_p3_c01 = _getInt(tuningValues, "c_lut_p3_c01");
    config.DVS_ME_19.Bits.c_lut_p3_c02 = _getInt(tuningValues, "c_lut_p3_c02");
    config.DVS_ME_20.Bits.c_lut_p3_c03 = _getInt(tuningValues, "c_lut_p3_c03");
    config.DVS_ME_20.Bits.c_lut_p3_c04 = _getInt(tuningValues, "c_lut_p3_c04");
    config.DVS_ME_20.Bits.c_lut_p3_c05 = _getInt(tuningValues, "c_lut_p3_c05");
    config.DVS_ME_21.Bits.c_lut_p3_c06 = _getInt(tuningValues, "c_lut_p3_c06");
    config.DVS_ME_21.Bits.c_lut_p3_c07 = _getInt(tuningValues, "c_lut_p3_c07");
  }

  if (_checkArrayAndSize(tuningValues, "c_lut_p4", 8)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_p4"];
    config.DVS_ME_22.Bits.c_lut_p4_c00 = arrayValue[0];
    config.DVS_ME_22.Bits.c_lut_p4_c01 = arrayValue[1];
    config.DVS_ME_22.Bits.c_lut_p4_c02 = arrayValue[2];
    config.DVS_ME_23.Bits.c_lut_p4_c03 = arrayValue[3];
    config.DVS_ME_23.Bits.c_lut_p4_c04 = arrayValue[4];
    config.DVS_ME_23.Bits.c_lut_p4_c05 = arrayValue[5];
    config.DVS_ME_24.Bits.c_lut_p4_c06 = arrayValue[6];
    config.DVS_ME_24.Bits.c_lut_p4_c07 = arrayValue[7];
  } else {
    config.DVS_ME_22.Bits.c_lut_p4_c00 = _getInt(tuningValues, "c_lut_p4_c00");
    config.DVS_ME_22.Bits.c_lut_p4_c01 = _getInt(tuningValues, "c_lut_p4_c01");
    config.DVS_ME_22.Bits.c_lut_p4_c02 = _getInt(tuningValues, "c_lut_p4_c02");
    config.DVS_ME_23.Bits.c_lut_p4_c03 = _getInt(tuningValues, "c_lut_p4_c03");
    config.DVS_ME_23.Bits.c_lut_p4_c04 = _getInt(tuningValues, "c_lut_p4_c04");
    config.DVS_ME_23.Bits.c_lut_p4_c05 = _getInt(tuningValues, "c_lut_p4_c05");
    config.DVS_ME_24.Bits.c_lut_p4_c06 = _getInt(tuningValues, "c_lut_p4_c06");
    config.DVS_ME_24.Bits.c_lut_p4_c07 = _getInt(tuningValues, "c_lut_p4_c07");
  }
}

void HW_DPE_DVS_ME_Tuning::__parseME25(REG_DVS_ME_CFG& config,
                                       const _JSON_TYPE& tuningValues) {
  config.DVS_ME_25.Bits.c_wgt_dir_0 = _getInt(tuningValues, "c_wgt_dir_0");
  config.DVS_ME_25.Bits.c_wgt_dir_1 = _getInt(tuningValues, "c_wgt_dir_1");
  config.DVS_ME_25.Bits.c_wgt_dir_2 = _getInt(tuningValues, "c_wgt_dir_2");
  config.DVS_ME_25.Bits.c_wgt_dir_3 = _getInt(tuningValues, "c_wgt_dir_3");
  config.DVS_ME_25.Bits.c_wgt_dir_4 = _getInt(tuningValues, "c_wgt_dir_4");

  config.DVS_ME_26.Bits.c_compress_2x_en =
      _getInt(tuningValues, "c_compress_2x_en");
  config.DVS_ME_26.Bits.c_apd_en = _getInt(tuningValues, "c_apd_en");
  config.DVS_ME_26.Bits.c_apd_th = _getInt(tuningValues, "c_apd_th");
  config.DVS_ME_26.Bits.c_apd_chk_ratio =
      _getInt(tuningValues, "c_apd_chk_ratio");
  config.DVS_ME_26.Bits.c_pattern_for_p3 =
      _getInt(tuningValues, "c_pattern_for_p3");

  config.DVS_ME_27.Bits.c_conf_dv_diff =
      _getInt(tuningValues, "c_conf_dv_diff");
  config.DVS_ME_27.Bits.c_bypass_p3_thd =
      _getInt(tuningValues, "c_bypass_p3_thd");
  config.DVS_ME_27.Bits.c_p3_by_conf_rpd =
      _getInt(tuningValues, "c_p3_by_conf_rpd");
  config.DVS_ME_27.Bits.c_p3_conf_thd = _getInt(tuningValues, "c_p3_conf_thd");
  config.DVS_ME_27.Bits.c_conf_cost_diff =
      _getInt(tuningValues, "c_conf_cost_diff");

  config.DVS_ME_28.Bits.c_bypass_p4_thd =
      _getInt(tuningValues, "c_bypass_p4_thd");
  config.DVS_ME_28.Bits.c_p4_max_clr_sft_bit =
      _getInt(tuningValues, "c_p4_max_clr_sft_bit");
  config.DVS_ME_28.Bits.c_p4_clr_sft_bit =
      _getInt(tuningValues, "c_p4_clr_sft_bit");
  config.DVS_ME_28.Bits.c_p4_en = _getInt(tuningValues, "c_p4_en");
  config.DVS_ME_28.Bits.c_blk_diff_thd =
      _getInt(tuningValues, "c_blk_diff_thd");
  config.DVS_ME_28.Bits.c_blk_diff_en = _getInt(tuningValues, "c_blk_diff_en");

  if (_checkArrayAndSize(tuningValues, "c_lut_s_conf", 7)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_s_conf"];
    config.DVS_ME_30.Bits.c_lut_s_conf_c00 = arrayValue[0];
    config.DVS_ME_30.Bits.c_lut_s_conf_c01 = arrayValue[1];
    config.DVS_ME_30.Bits.c_lut_s_conf_c02 = arrayValue[2];
    config.DVS_ME_29.Bits.c_lut_s_conf_c03 = arrayValue[3];
    config.DVS_ME_29.Bits.c_lut_s_conf_c04 = arrayValue[4];
    config.DVS_ME_29.Bits.c_lut_s_conf_c05 = arrayValue[5];
    config.DVS_ME_29.Bits.c_lut_s_conf_c06 = arrayValue[6];
  } else {
    config.DVS_ME_30.Bits.c_lut_s_conf_c00 =
        _getInt(tuningValues, "c_lut_s_conf_c00");
    config.DVS_ME_30.Bits.c_lut_s_conf_c01 =
        _getInt(tuningValues, "c_lut_s_conf_c01");
    config.DVS_ME_30.Bits.c_lut_s_conf_c02 =
        _getInt(tuningValues, "c_lut_s_conf_c02");
    config.DVS_ME_29.Bits.c_lut_s_conf_c03 =
        _getInt(tuningValues, "c_lut_s_conf_c03");
    config.DVS_ME_29.Bits.c_lut_s_conf_c04 =
        _getInt(tuningValues, "c_lut_s_conf_c04");
    config.DVS_ME_29.Bits.c_lut_s_conf_c05 =
        _getInt(tuningValues, "c_lut_s_conf_c05");
    config.DVS_ME_29.Bits.c_lut_s_conf_c06 =
        _getInt(tuningValues, "c_lut_s_conf_c06");
  }

  if (_checkArrayAndSize(tuningValues, "c_lut_uq_mode_level_diff", 7)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_uq_mode_level_diff"];
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c00 = arrayValue[0];
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c01 = arrayValue[1];
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c02 = arrayValue[2];
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c03 = arrayValue[3];
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c04 = arrayValue[4];
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c05 = arrayValue[5];
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c06 = arrayValue[6];
  } else {
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c00 =
        _getInt(tuningValues, "c_lut_uq_mode_level_diff_c00");
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c01 =
        _getInt(tuningValues, "c_lut_uq_mode_level_diff_c01");
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c02 =
        _getInt(tuningValues, "c_lut_uq_mode_level_diff_c02");
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c03 =
        _getInt(tuningValues, "c_lut_uq_mode_level_diff_c03");
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c04 =
        _getInt(tuningValues, "c_lut_uq_mode_level_diff_c04");
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c05 =
        _getInt(tuningValues, "c_lut_uq_mode_level_diff_c05");
    config.DVS_ME_31.Bits.c_lut_uq_mode_level_diff_c06 =
        _getInt(tuningValues, "c_lut_uq_mode_level_diff_c06");
  }

  if (_checkArrayAndSize(tuningValues, "c_lut_s_uq_mode_level_diff", 7)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_s_uq_mode_level_diff"];
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c00 = arrayValue[0];
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c01 = arrayValue[1];
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c02 = arrayValue[2];
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c03 = arrayValue[3];
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c04 = arrayValue[4];
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c05 = arrayValue[5];
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c06 = arrayValue[6];
  } else {
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c00 =
        _getInt(tuningValues, "c_lut_s_uq_mode_level_diff_c00");
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c01 =
        _getInt(tuningValues, "c_lut_s_uq_mode_level_diff_c01");
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c02 =
        _getInt(tuningValues, "c_lut_s_uq_mode_level_diff_c02");
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c03 =
        _getInt(tuningValues, "c_lut_s_uq_mode_level_diff_c03");
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c04 =
        _getInt(tuningValues, "c_lut_s_uq_mode_level_diff_c04");
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c05 =
        _getInt(tuningValues, "c_lut_s_uq_mode_level_diff_c05");
    config.DVS_ME_32.Bits.c_lut_s_uq_mode_level_diff_c06 =
        _getInt(tuningValues, "c_lut_s_uq_mode_level_diff_c06");
  }

  if (_checkArrayAndSize(tuningValues, "c_lut_uq_count_ratio", 7)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_uq_count_ratio"];
    config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c00 = arrayValue[0];
    config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c01 = arrayValue[1];
    config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c02 = arrayValue[2];
    config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c03 = arrayValue[3];
    config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c04 = arrayValue[4];
    config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c05 = arrayValue[5];
    config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c06 = arrayValue[6];
  } else {
    config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c00 =
        _getInt(tuningValues, "c_lut_uq_count_ratio_c00");
    config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c01 =
        _getInt(tuningValues, "c_lut_uq_count_ratio_c01");
    config.DVS_ME_34.Bits.c_lut_uq_count_ratio_c02 =
        _getInt(tuningValues, "c_lut_uq_count_ratio_c02");
    config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c03 =
        _getInt(tuningValues, "c_lut_uq_count_ratio_c03");
    config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c04 =
        _getInt(tuningValues, "c_lut_uq_count_ratio_c04");
    config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c05 =
        _getInt(tuningValues, "c_lut_uq_count_ratio_c05");
    config.DVS_ME_33.Bits.c_lut_uq_count_ratio_c06 =
        _getInt(tuningValues, "c_lut_uq_count_ratio_c06");
  }

  if (_checkArrayAndSize(tuningValues, "c_lut_s_uq_count_ratio", 7)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_s_uq_count_ratio"];
    config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c00 = arrayValue[0];
    config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c01 = arrayValue[1];
    config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c02 = arrayValue[2];
    config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c03 = arrayValue[3];
    config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c04 = arrayValue[4];
    config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c05 = arrayValue[5];
    config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c06 = arrayValue[6];
  } else {
    config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c00 =
        _getInt(tuningValues, "c_lut_s_uq_count_ratio_c00");
    config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c01 =
        _getInt(tuningValues, "c_lut_s_uq_count_ratio_c01");
    config.DVS_ME_36.Bits.c_lut_s_uq_count_ratio_c02 =
        _getInt(tuningValues, "c_lut_s_uq_count_ratio_c02");
    config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c03 =
        _getInt(tuningValues, "c_lut_s_uq_count_ratio_c03");
    config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c04 =
        _getInt(tuningValues, "c_lut_s_uq_count_ratio_c04");
    config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c05 =
        _getInt(tuningValues, "c_lut_s_uq_count_ratio_c05");
    config.DVS_ME_35.Bits.c_lut_s_uq_count_ratio_c06 =
        _getInt(tuningValues, "c_lut_s_uq_count_ratio_c06");
  }

  config.DVS_ME_37.Bits.c_r_propagate_left_bound =
      _getInt(tuningValues, "c_r_propagate_left_bound");
  config.DVS_ME_37.Bits.c_r_propagate_right_bound =
      _getInt(tuningValues, "c_r_propagate_right_bound");
  config.DVS_ME_37.Bits.c_l_propagate_left_bound =
      _getInt(tuningValues, "c_l_propagate_left_bound");
  config.DVS_ME_37.Bits.c_l_propagate_right_bound =
      _getInt(tuningValues, "c_l_propagate_right_bound");

  if (_checkArrayAndSize(tuningValues, "c_lut_blk_diff", 8)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_lut_blk_diff"];
    config.DVS_ME_39.Bits.c_lut_blk_diff_c00 = arrayValue[0];
    config.DVS_ME_39.Bits.c_lut_blk_diff_c01 = arrayValue[1];
    config.DVS_ME_39.Bits.c_lut_blk_diff_c02 = arrayValue[2];
    config.DVS_ME_39.Bits.c_lut_blk_diff_c03 = arrayValue[3];
    config.DVS_ME_38.Bits.c_lut_blk_diff_c04 = arrayValue[4];
    config.DVS_ME_38.Bits.c_lut_blk_diff_c05 = arrayValue[5];
    config.DVS_ME_38.Bits.c_lut_blk_diff_c06 = arrayValue[6];
    config.DVS_ME_38.Bits.c_lut_blk_diff_c07 = arrayValue[7];
  } else {
    config.DVS_ME_39.Bits.c_lut_blk_diff_c00 =
        _getInt(tuningValues, "c_lut_blk_diff_c00");
    config.DVS_ME_39.Bits.c_lut_blk_diff_c01 =
        _getInt(tuningValues, "c_lut_blk_diff_c01");
    config.DVS_ME_39.Bits.c_lut_blk_diff_c02 =
        _getInt(tuningValues, "c_lut_blk_diff_c02");
    config.DVS_ME_39.Bits.c_lut_blk_diff_c03 =
        _getInt(tuningValues, "c_lut_blk_diff_c03");
    config.DVS_ME_38.Bits.c_lut_blk_diff_c04 =
        _getInt(tuningValues, "c_lut_blk_diff_c04");
    config.DVS_ME_38.Bits.c_lut_blk_diff_c05 =
        _getInt(tuningValues, "c_lut_blk_diff_c05");
    config.DVS_ME_38.Bits.c_lut_blk_diff_c06 =
        _getInt(tuningValues, "c_lut_blk_diff_c06");
    config.DVS_ME_38.Bits.c_lut_blk_diff_c07 =
        _getInt(tuningValues, "c_lut_blk_diff_c07");
  }

  config.DVS_ME_40.Bits.c_tpd_cc_en = _getInt(tuningValues, "c_tpd_cc_en");
  config.DVS_ME_40.Bits.c_tpd_opt_en = _getInt(tuningValues, "c_tpd_opt_en");
  if (_checkArrayAndSize(tuningValues, "c_tpd_dx_mul_for_dydx_th", 2)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_tpd_dx_mul_for_dydx_th"];
    config.DVS_ME_40.Bits.c_tpd_dx_mul_for_dydx_th_c0 = arrayValue[0];
    config.DVS_ME_40.Bits.c_tpd_dx_mul_for_dydx_th_c1 = arrayValue[1];
  } else {
    config.DVS_ME_40.Bits.c_tpd_dx_mul_for_dydx_th_c0 =
        _getInt(tuningValues, "c_tpd_dx_mul_for_dydx_th_c0");
    config.DVS_ME_40.Bits.c_tpd_dx_mul_for_dydx_th_c1 =
        _getInt(tuningValues, "c_tpd_dx_mul_for_dydx_th_c1");
  }

  if (_checkArrayAndSize(tuningValues, "c_tpd_ada_dy_th_lowerbound", 2)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_tpd_ada_dy_th_lowerbound"];
    config.DVS_ME_40.Bits.c_tpd_ada_dy_th_lowerbound_c0 = arrayValue[0];
    config.DVS_ME_40.Bits.c_tpd_ada_dy_th_lowerbound_c1 = arrayValue[1];
  } else {
    config.DVS_ME_40.Bits.c_tpd_ada_dy_th_lowerbound_c0 =
        _getInt(tuningValues, "c_tpd_ada_dy_th_lowerbound_c0");
    config.DVS_ME_40.Bits.c_tpd_ada_dy_th_lowerbound_c1 =
        _getInt(tuningValues, "c_tpd_ada_dy_th_lowerbound_c1");
  }

  if (_checkArrayAndSize(tuningValues, "c_tpd_luma_mul_for_ada_dy_th", 2)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_tpd_luma_mul_for_ada_dy_th"];
    config.DVS_ME_40.Bits.c_tpd_luma_mul_for_ada_dy_th_c0 = arrayValue[0];
    config.DVS_ME_40.Bits.c_tpd_luma_mul_for_ada_dy_th_c1 = arrayValue[1];
  } else {
    config.DVS_ME_40.Bits.c_tpd_luma_mul_for_ada_dy_th_c0 =
        _getInt(tuningValues, "c_tpd_luma_mul_for_ada_dy_th_c0");
    config.DVS_ME_40.Bits.c_tpd_luma_mul_for_ada_dy_th_c1 =
        _getInt(tuningValues, "c_tpd_luma_mul_for_ada_dy_th_c1");
  }
  config.DVS_ME_40.Bits.c_tpd_cc_min_mask_width =
      _getInt(tuningValues, "c_tpd_cc_min_mask_width");

  if (_checkArrayAndSize(tuningValues, "c_tpd_tolerance_cc", 2)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_tpd_tolerance_cc"];
    config.DVS_ME_41.Bits.c_tpd_tolerance_cc_c0 = arrayValue[0];
    config.DVS_ME_41.Bits.c_tpd_tolerance_cc_c1 = arrayValue[1];
  } else {
    config.DVS_ME_41.Bits.c_tpd_tolerance_cc_c0 =
        _getInt(tuningValues, "c_tpd_tolerance_cc_c0");
    config.DVS_ME_41.Bits.c_tpd_tolerance_cc_c1 =
        _getInt(tuningValues, "c_tpd_tolerance_cc_c1");
  }

  if (_checkArrayAndSize(tuningValues, "c_tpd_tolerance_opt", 2)) {
    const _JSON_TYPE& arrayValue = tuningValues["c_tpd_tolerance_opt"];
    config.DVS_ME_41.Bits.c_tpd_tolerance_opt_c0 = arrayValue[0];
    config.DVS_ME_41.Bits.c_tpd_tolerance_opt_c1 = arrayValue[1];
  } else {
    config.DVS_ME_41.Bits.c_tpd_tolerance_opt_c0 =
        _getInt(tuningValues, "c_tpd_tolerance_opt_c0");
    config.DVS_ME_41.Bits.c_tpd_tolerance_opt_c1 =
        _getInt(tuningValues, "c_tpd_tolerance_opt_c1");
  }
}

void HW_DPE_DVS_ME_Tuning::_loadValuesFromDocument(
    const _JSON_TYPE& dpeValues) {
  for (auto& tuning : dpeValues) {
    DVS_ME_CFG* tuningBuffer = NULL;
    std::string scenarioKey = tuning[VALUE_KEY_PARAMETERS][QUERY_KEY_SCENARIO];
    if (__tuningMap.find(scenarioKey) == __tuningMap.end()) {
      tuningBuffer = new DVS_ME_CFG();
      __tuningMap[scenarioKey] = tuningBuffer;
    } else {
      tuningBuffer = __tuningMap[scenarioKey];
    }

    StereoHAL::ENUM_STEREO_SCENARIO scenario =
        StereoHAL::eSTEREO_SCENARIO_PREVIEW;
    std::transform(scenarioKey.begin(), scenarioKey.end(), scenarioKey.begin(),
                   ::tolower);
    if (std::string::npos != scenarioKey.find("cap")) {
      scenario = StereoHAL::eSTEREO_SCENARIO_CAPTURE;
    } else if (std::string::npos != scenarioKey.find("record") ||
               std::string::npos != scenarioKey.find("video")) {
      scenario = StereoHAL::eSTEREO_SCENARIO_RECORD;
    }

    const _JSON_TYPE& tuningValues = tuning[VALUE_KEY_VALUES];
    REG_DVS_ME_CFG config;
    __parseME00(config, tuningValues);
    __parseME25(config, tuningValues);
    ::memcpy(tuningBuffer, &config, sizeof(config));
  }
}
