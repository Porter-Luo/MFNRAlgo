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
#ifndef AAA_COMMON_AF_ASSIST_MGR_ISP71_INCLUDE_IAFASSISTPARAM_H_
#define AAA_COMMON_AF_ASSIST_MGR_ISP71_INCLUDE_IAFASSISTPARAM_H_

#ifndef MUINT32
typedef unsigned int MUINT32;
#endif
#include <stdint.h>
#include <dbg_af_param.h>

/*******************************************************************************
 * aaa_mgr_public_if
 *******************************************************************************/

#define IAFASSISTPARAM_VER "IAFASSISTPARAM_ISP71_230202"

#define STRING_DEBUG_INFO_SIZE 0x800

#define STT_BUF_DEPTH (6)

#define AFASST_MAX_DEBUG_FV_OUT_NUM 16
struct af_assist_debug_info {
  uint32_t alt_roi_num; /* Auto Linearity Testing */
  int32_t alt_roi_id[AFASST_MAX_DEBUG_FV_OUT_NUM];
  int64_t alt_roi_fv[AFASST_MAX_DEBUG_FV_OUT_NUM];
};
struct pd_flexible_roi {
  int32_t x;      /*!< ROI X. */
  int32_t y;      /*!< ROI Y. */
  int32_t width;  /*!< ROI Width. */
  int32_t height; /*!< ROI Height. */
  int32_t info;   /*!< Reserved. */
};
struct pd_fixed_roi {
  int32_t x;
  int32_t y;
  int32_t width;
  int32_t height;
  int32_t sub_blk_x;
  int32_t sub_blk_y;
};
struct pd_roi_info {
  int32_t type; /*!< Type of PD calculated ROI. */
  int32_t md_enable;
  int32_t roi_id;
  struct pd_flexible_roi roi; /*!< PD calculated ROI. */
};
struct pd_target_info {
  int32_t targ_pos;
  int32_t conf_lvl;
  int32_t sat_rat;
  int32_t conf_ext;
};
struct pd_fd_info {
  int32_t x;
  int32_t y;
  int32_t width;
  int32_t height;
  int32_t rip;
};
struct pd_md_info {
  uint32_t map[8];
  int32_t map_x_num;
  int32_t map_y_num;
  int32_t sbj_area_conf;
};
struct pd_mdot_result {
  uint32_t map[8];
  int32_t map_width;
  int32_t map_height;
  int32_t sbj_lens_pos;
  int32_t sbj_lens_pos_conf;
  int32_t sbj_area_conf;
  struct area {
    int32_t x0;
    int32_t y0;
    int32_t x1;
    int32_t y1;
  } active, subject;
  int32_t sbj_en;
};
struct pd_fixed_roi_result {
  struct pd_fixed_roi fixed_roi;
  int32_t focus_lens_pos[512];
  int32_t conf_lv[512];
  float pd_value[512];
};
struct pd_flexible_roi_result {
  int32_t cur_focus_pos;
  int32_t targ_focus_pos;
  uint32_t confidence;
  uint64_t confidence_level;
  int64_t phase_difference;
  int32_t saturation_percent;
  int32_t confidence_ext;
  int32_t conf_idx[2];
  int32_t md_detected;
  struct pd_roi_info roi_info;
  struct pd_target_info bg_targ;
  struct pd_target_info fg_targ;
  struct pd_md_info md_map;
};
#define MAX_SIZE_OF_AFASSIST_ROI 36
struct pd_result_package {
  uint32_t updated;
  uint32_t algo_type;
  uint32_t magic_number;
  uint32_t data_number;
  uint64_t drv_frame_id;
  uint64_t last_drv_frame_id;
  uint32_t data_valid;
  int64_t sof_timestamp;
  uint32_t roi_number;
  struct pd_flexible_roi_result roi_result[MAX_SIZE_OF_AFASSIST_ROI];
  struct pd_mdot_result mdot_res;
  struct pd_fixed_roi_result fixed_roi_res;
};
#define NUMBER_OF_MAX_TOF_DATA 16
struct ld_result_package {
  int32_t num_of_rows; /* Max : 8 */
  int32_t num_of_cols; /* Max : 8 */
  int32_t focus_pos[NUMBER_OF_MAX_TOF_DATA];
  int32_t distance[NUMBER_OF_MAX_TOF_DATA];
  int32_t confidence[NUMBER_OF_MAX_TOF_DATA];
  int64_t timestamp;
};
////////////////////////////////////////////////////////
struct pd_pdp_mqe_param {
  uint32_t mqe_mode;
};
struct pd_pdp_mobc_param {
  uint32_t mobc_offst0;
  uint32_t mobc_offst1;
  uint32_t mobc_offst2;
  uint32_t mobc_offst3;
  uint32_t mobc_gain0;
  uint32_t mobc_gain1;
  uint32_t mobc_gain2;
  uint32_t mobc_gain3;
};
struct pd_pdp_sgg_param {
  uint32_t sgg_pgn;
  uint32_t sgg_gmrc_1;
  uint32_t sgg_gmrc_2;
};
struct pd_pdp_mbn_param {
  uint32_t mbn_hei;
  uint32_t mbn_pow;
  uint32_t mbn_dir;
  uint32_t mbn_spar_hei;
  uint32_t mbn_spar_pow;
  uint32_t mbn_spar_fac;
  uint32_t mbn_spar_con1;
  uint32_t mbn_spar_con0;
};
struct pd_pdp_cpi_param {
  uint32_t cpi_th;
  uint32_t cpi_pow;
  uint32_t cpi_dir;
  uint32_t cpi_spar_hei;
  uint32_t cpi_spar_pow;
  uint32_t cpi_spar_fac;
  uint32_t cpi_spar_con1;
  uint32_t cpi_spar_con0;
};
struct pd_pdp_crop_param {
  uint32_t crop_x_start;
  uint32_t crop_x_end;
  uint32_t crop_y_start;
  uint32_t crop_y_end;
};
struct pd_pdp_plsc_param {
  uint32_t plsc_cfg[47];
};
struct pd_pdp_param {
  int8_t mqe_enable;
  int8_t mobc_enable;
  int8_t plsc_enable;

  struct pd_pdp_crop_param crop_param;
  struct pd_pdp_mqe_param mqe_param;
  struct pd_pdp_mobc_param mobc_param;
  struct pd_pdp_sgg_param sgg_param;
  struct pd_pdp_mbn_param mbn_param;
  struct pd_pdp_cpi_param cpi_param;
  struct pd_pdp_plsc_param plsc_param;
};
#define AF_ASSIST_TYPE_NUM 2
#define MTK_PDP_PARAM_NUM 4
struct pd_pdp_param_pkg {
  uint32_t used_num;
  uint32_t vc_feature[MTK_PDP_PARAM_NUM];
  pd_pdp_param mraw_meta[MTK_PDP_PARAM_NUM];
};
#define PDI_TBL_MAX_SIZE 65536 /* IPC */
struct pd_pde_param {
  uint32_t pdi_max_size;
  uint32_t pdo_max_size;
  uint32_t pdo_x_size;
  uint32_t pdo_y_size;
  uint32_t pd_table_offset;
};
struct pd_pde_param_pkg {
  uint32_t pde_enable;
  struct pd_pde_param pde_param;
  uint8_t pdi_tbl[PDI_TBL_MAX_SIZE];
};
struct PD_DEBUG_DATA_T {
  uint8_t dbg_data[STRING_DEBUG_INFO_SIZE];
  // uint32_t dbg_value[STRING_DEBUG_INFO_SIZE / 4];
};
/* struct PD_DEBUG_INFO_T {
  uint32_t u4FieldID;
  uint32_t u4FieldValue;
}; */
struct af_assist_output_result {
  int32_t is_pd_support;
  int32_t is_pd_calc;
  struct pd_result_package pd_res_pkg[AF_ASSIST_TYPE_NUM];
  int32_t is_ld_support;
  struct ld_result_package ld_result;
  // Sensor's PD setting
  uint32_t pd_reg_size;
  uint16_t* p_pd_register;
  // PDP HW config
  pd_pdp_param_pkg pdp_param;
  // PDE HW config
  pd_pde_param_pkg pde_param;
  // EXIF
  PD_DEBUG_DATA_T exif_debug_data;
  AF_DEBUG_INFO_T exif_debug_info;
  uint64_t stt_done_list[STT_BUF_DEPTH];
  uint8_t stt_done_num = 0;
};
struct af_assist_output_data {
  int32_t is_pd_support;
  int32_t is_pd_calc;
  struct pd_result_package pd_res_pkg[AF_ASSIST_TYPE_NUM];
  int32_t is_ld_support;
  struct ld_result_package ld_result;
  AF_DEBUG_INFO_T exif_debug_info;
};
struct af_assist_output_data_t {
  struct af_assist_output_data afasst_data;
};
#endif  // AAA_COMMON_AF_ASSIST_MGR_ISP71_INCLUDE_IAFASSISTPARAM_H_
