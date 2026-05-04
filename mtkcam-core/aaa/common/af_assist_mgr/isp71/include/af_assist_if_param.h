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
#ifndef AAA_COMMON_AF_ASSIST_MGR_ISP71_INCLUDE_AF_ASSIST_IF_PARAM_H_
#define AAA_COMMON_AF_ASSIST_MGR_ISP71_INCLUDE_AF_ASSIST_IF_PARAM_H_

#include <IAfAssistParam.h>
#include <stdint.h>
#include <vector>

/*******************************************************************************
 *
 *******************************************************************************/

typedef struct af_assist_Unit {
  int32_t type;
  void* data;
  int32_t size;
} af_assist_Unit;

typedef struct af_assist_Group {
  int32_t number;
  af_assist_Unit* units;
} af_assist_Group;

struct UtilFuncPtr {
  int32_t (*PropertyGet)(const char* key, int32_t value);
  int32_t (*PropertySet)(const char* key, const char* value);
  void (*LogOut)(int32_t level, const char* tag, const char* str);
  int policy;
  int priority;
  bool (*setThreadPriority)(int policy, int priority);
  bool (*getThreadPriority)(int& policy, int& priority);
};

#define PD_CALIB_DATA_SIZE 7168
struct camera_calib_data {
  int32_t focus_range_bits;
  int32_t focus_inf_pos;
  int32_t focus_inf_dist;
  int32_t focus_macro_pos;
  int32_t focus_macro_dist;
  uint8_t pd_calib_data[PD_CALIB_DATA_SIZE];
  uint32_t pd_calib_data_size;
};

#define MAX_PD_POS_PAIR_NUM 16
#define MAX_PD_CROP_MODE_NUM 36
#define MAX_PD_PATTERN_ORDER 16
struct pd_map_info {
  int32_t vc_feature;
  int32_t pd_pattern;
  int32_t bin_fac_x;
  int32_t bin_fac_y;
  int32_t pd_repetition;
  int32_t pd_order[MAX_PD_PATTERN_ORDER];
};
struct pd_block_info {
  /* start offset of first PD block in full raw */
  int32_t offset_x;
  int32_t offset_y;
  /* PD block pitch */
  int32_t pitch_x;
  int32_t pitch_y;
  int32_t pair_num;      /* PD pair num in one block */
  int32_t sub_blk_w;  /* sub block width (one PD pair in one sub block) */
  int32_t sub_blk_h; /* sub block height */
  /* left pd pixel position in one block*/
  int32_t pos_L[MAX_PD_POS_PAIR_NUM][2];
  /* right pd pixel position in one block*/
  int32_t pos_R[MAX_PD_POS_PAIR_NUM][2];
  /* 0:IMAGE_NORMAL,1:IMAGE_H_MIRROR,2:IMAGE_V_MIRROR,3:IMAGE_HV_MIRROR */
  int32_t mirror_flip;
  int32_t blk_num_x;
  int32_t blk_num_y;
  /* 1: 1st line is long exposure, 0: 1st line is short exposure */
  int32_t long_expo_first;
  /* [scenario][crop] -> (xcrop, ycrop) */
  int32_t crop[MAX_PD_CROP_MODE_NUM][2];
  int32_t volume_x;
  int32_t volume_y;
  int32_t full_raw_w;
  int32_t full_raw_h;
  int32_t vc_pack_num;
  int32_t mode_index;
  int32_t no_transpose;
  int32_t pdaf_type;
  struct pd_map_info map_info[4];
};

struct pd_vc_info {
  uint32_t VC_FEATURE;
  uint32_t VC_ID;
  uint32_t VC_DataType;
  uint32_t VC_SIZEH_PIXEL;
  uint32_t VC_SIZEV;
  uint32_t VC_SIZEH_BYTE;
  uint32_t DT_REMAP_TO_TYPE;
  uint32_t VC_DATA_BIT;
  uint32_t VC_VALID_BIT;
};

struct afassist_vc_pdp_info {
  uint32_t crp_pos_x;
  uint32_t crp_pos_y;
  uint32_t crp_sz_w;
  uint32_t crp_sz_h;
  uint32_t mbn_pow;
  uint32_t mbn_dir;
  uint32_t mbn_spar_hei;
  uint32_t mbn_spar_pow;
  uint32_t mbn_spar_fac;
  uint32_t mbn_spar_con1;
  uint32_t mbn_spar_con0;
};

struct afassist_vc_buf_info {
  uint32_t feature;
  uint32_t channel_id;
  uint32_t data_type;
  uint32_t exp_lv;
  uint32_t width;
  uint32_t height;
  uint32_t pdp_en;
  struct afassist_vc_pdp_info pdp_parm;
};

struct sensor_crop_windows_info {
  int32_t full_w;
  int32_t full_h;
  int32_t x0_offset;
  int32_t y0_offset;
  int32_t w0_size;
  int32_t h0_size;
  int32_t scale_w;
  int32_t scale_h;
  int32_t x1_offset;
  int32_t y1_offset;
  int32_t w1_size;
  int32_t h1_size;
  int32_t x2_tg_offset;
  int32_t y2_tg_offset;
  int32_t w2_tg_size;
  int32_t h2_tg_size;
};

#define PD_VC_INFO_MAX_NUM 6
struct camera_sensor_info {
  int32_t sensor_id;
  int32_t sensor_mode;
  int32_t is_sensor_mode_support_pd;
  struct pd_block_info pd_block_info;
  uint32_t pd_vc_info_num;
  struct pd_vc_info pd_vc_info[PD_VC_INFO_MAX_NUM];
  struct afassist_vc_buf_info vc_buf_info[PD_VC_INFO_MAX_NUM];
  struct sensor_crop_windows_info sensor_crop_win_info;
  uint32_t sensor_pixel_clk_freq;
  uint32_t sensor_line_length;
  uint32_t sensor_frame_length;
  uint32_t sensor_mirror_flip;

  /* sensor static information */
  int32_t capture_width;
  int32_t capture_height;
  int32_t pd_support_type;
  int32_t tg_width;
  int32_t tg_height;
};

struct camera_lens_info {
  int32_t focus_pos;
  int64_t timestamp;
  int32_t prev_focus_pos;
  int64_t prev_timestamp;
};

struct afassist_tuning_info {
  // tuning param by db key
  int32_t db_key_sensor_id;
  int32_t db_key_action;
  int32_t db_key_project;
  int32_t db_key_sensor_mode;
  int32_t db_key_custom_00;
  int32_t db_key_app;
  int32_t db_camera_module;
  int32_t db_custom_feature;
  int32_t db_custom_feature2;
  int32_t db_sensor_feature;
  int32_t db_feature;
};

struct af_assist_config_info {
  uint64_t request_id;
  struct camera_calib_data calib_data;
  struct camera_sensor_info sensor_info;
  struct afassist_tuning_info tuning_info;
  const char* tuning_db_path;
};

struct pd_stat_fmt {
  uint32_t stat_type; /* 0 : camsv, 1 : pdp, 2 : pdo */
  uint32_t vc_feature;
  uint32_t w;
  uint32_t h;
  uint32_t stride;
  uint32_t size;
  uint32_t raw_h;
  int32_t fd;
  const void* raw_data;
};

struct pd_stat_buf {
  uint32_t req_id;
  uint32_t stt_id;
  uint32_t pd_stat_num;
  uint64_t drv_frame_id;
  const void* raw_data;
};

struct mtk_statistic_pd {
  uint32_t magic_number;
  uint32_t pd_stat_num;
  struct pd_stat_fmt pd_stat[PD_VC_INFO_MAX_NUM];
  int64_t timestamp;
  uint64_t drv_frame_id;
};

struct af_assist_status_param {
  int32_t config_done;
};

#if 0  // move to aaa_mgr_public_if.h
struct pd_flexible_roi {
  int32_t x;      /*!< ROI X. */
  int32_t y;      /*!< ROI Y. */
  int32_t width;  /*!< ROI Width. */
  int32_t height; /*!< ROI Height. */
  int32_t info;   /*!< Reserved. */
};

struct pd_roi_info {
  int32_t type;              /*!< Type of PD calculated ROI. */
  struct pd_flexible_roi roi; /*!< PD calculated ROI. */
};
#endif

// #define AF_PD_WIN_NUM 64

struct afasst_af_info {
  int32_t frame_number;
  uint32_t afasst_roi_num;
  struct pd_roi_info afasst_roi_info[MAX_SIZE_OF_AFASSIST_ROI];
  struct pd_fd_info afasst_fd_info;
  struct pd_fixed_roi afasst_fixed_roi;
  int32_t gmv_x;
  int32_t gmv_y;
  int32_t gmv_conf_x;
  int32_t gmv_conf_y;
  int32_t gmv_max;
  int32_t search_range_inf;
  int32_t search_range_mac;
  int32_t is_af_search;
  int64_t fv;
  struct af_assist_debug_info dbg_info;
};

struct afasst_ae_info {
  int32_t exposure_level;
  int32_t afe_gain;
  int32_t iso;
  int32_t is_ae_stable;
  int32_t exposure_time;
  int32_t lv;
  int32_t frame_rate;
};

struct sensor_provider_info {
  int32_t gyro_data[3];
  int64_t gyro_timestamp;
  int32_t acce_data[3];
  int64_t acce_timestamp;
};

// #define NUMBER_OF_MAX_TOF_DATA 64
struct mtk_camera_tof_info {
  int32_t is_tof_supported;
  int32_t num_of_rows; /* Max : 8 */
  int32_t num_of_cols; /* Max : 8 */
  int32_t ranging_distance[NUMBER_OF_MAX_TOF_DATA];
  int32_t dmax_distance[NUMBER_OF_MAX_TOF_DATA];
  int32_t error_status[NUMBER_OF_MAX_TOF_DATA];
  int32_t maximal_distance; /* Operating Range Distance */
  int64_t timestamp;
};

struct afasst_aiseg_info {
  int32_t enable_status;
  int32_t request_id;
  int32_t buffer_width;
  int32_t buffer_height;
  int32_t buffer_size;
  int32_t semantic_class;
  int32_t person_class;
  int32_t coordinate_x;
  int32_t coordinate_y;
  int32_t coordinate_width;
  int32_t coordinate_height;
  const void* semantic_addr;
  const void* person_addr;
};

struct af_assist_calc_info {
  struct mtk_statistic_pd pd_data;
  struct afassist_tuning_info tuning_info;
  struct sensor_provider_info sp_info;
  struct camera_lens_info lens_info;
  struct mtk_camera_tof_info tof_info;
  struct afasst_ae_info ae_info;
  struct afasst_af_info af_info;
  struct afasst_aiseg_info aiseg_info;
  int32_t is_master_dev;  // -1 : not multicam, 0 : slave_dev, 1 : master_dev
  int32_t is_subsample_mode;  // subsample flow
  int32_t is_subsample_calc;  // subsample flow
};

#if 0  // move to aaa_mgr_public_if.h
struct pd_flexible_roi_result {
  int32_t cur_focus_pos;
  int32_t targ_focus_pos;
  uint32_t confidence;
  uint64_t confidence_level;
  int64_t phase_difference;
  int32_t saturation_percent;
  int32_t confidence_ext;
  struct pd_roi_info roi_info;
};

#define MAX_SIZE_OF_AFASSIST_ROI 36

//
struct pd_result_package {
  uint32_t updated;
  uint32_t algo_type;
  uint32_t magic_number;
  int64_t sof_timestamp;
  uint32_t roi_number;
  struct pd_flexible_roi_result roi_result[MAX_SIZE_OF_AFASSIST_ROI];
};
#endif

#define AF_ASSIST_TYPE_CV 0
#define AF_ASSIST_TYPE_AI 1
#if 0  // move to aaa_mgr_public_if.h
#define AF_ASSIST_TYPE_NUM 2

struct ld_result_package {
  int32_t num_of_rows; /* Max : 8 */
  int32_t num_of_cols; /* Max : 8 */
  int32_t focus_pos[NUMBER_OF_MAX_TOF_DATA];
  int32_t distance[NUMBER_OF_MAX_TOF_DATA];
  int32_t confidence[NUMBER_OF_MAX_TOF_DATA];
  int64_t timestamp;
};

struct af_assist_output_result {
  struct pd_result_package pd_res_pkg[AF_ASSIST_TYPE_NUM];
  struct ld_result_package ld_result;
};
#endif

#endif  // AAA_COMMON_AF_ASSIST_MGR_ISP71_INCLUDE_AF_ASSIST_IF_PARAM_H_
