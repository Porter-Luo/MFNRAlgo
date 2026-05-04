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
#ifndef AAA_COMMON_INCLUDE_AAA_MGR_COMMON_IF_H_
#define AAA_COMMON_INCLUDE_AAA_MGR_COMMON_IF_H_


// #include <camsys/mtk_cam_3a_user.h>
#include <camsys/mtk_cam_metabuf.h>

#include <../../libcamera_3a/libaf_v2_lib/lib3a.af.core/v2_0/include/dbg_af_param.h>
#include <mgr_3a_adapter/MgrOutputCtrl.h>
#include <IAfAssistParam.h>
#include <stdint.h>
#include <string>
#include <vector>

//--- AfAssist ---//
#define AF_ASSIST_TYPE_NUM 2
#define MTK_PDP_PARAM_NUM 4
struct mtk_pdp_param {
  uint32_t used_num;
  uint32_t vc_feature[MTK_PDP_PARAM_NUM];
  mtk_cam_uapi_meta_mraw_stats_cfg mraw_meta[MTK_PDP_PARAM_NUM];
};
#define PDI_TBL_MAX_SIZE 65536 /* IPC */
struct mtk_pde_param {
  uint32_t pde_enable;
  struct mtk_cam_uapi_pde_param pde_param;
  uint8_t pdi_tbl[PDI_TBL_MAX_SIZE];
};
struct af_assist_output_info {
  struct af_assist_output_data_t afasst_data_t;
  // struct af_assist_output_data afasst_data;
  // 3A HAL request
  struct pd_mdot_result mdot_result;
  // Sensor's PD setting
  uint32_t pd_reg_size;
  uint16_t* p_pd_register;
  // PD Debug Info
  uint32_t pd_dbg_info;
  // PDP HW config
  mtk_pdp_param pdp_param;
  // PDE HW config
  mtk_pde_param pde_param;
  // EXIF
  PD_DEBUG_DATA_T exif_debug_data;
  // AF_DEBUG_INFO_T exif_debug_info;
  uint64_t stt_done_list[STT_BUF_DEPTH];
  uint8_t stt_done_num = 0;
  void* af_assist_output_info_custom = nullptr;
};
struct af_assist_static_info {};
struct af_assist_output_ctrl : public MgrOutputCtrl<af_assist_output_info,
                                                    AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "AfAssit"; }
};

//--- AF ---//
struct af_static_info {};
struct af_output_info {
  // Static info
  int32_t s_is_af_support;
  uint32_t s_fnumber;
  uint32_t s_focal_length;
  int32_t s_is_afthread_enable;
  int32_t s_is_afhw_enable_p1;
  int32_t s_crp_r1_sel_1;

  int32_t s_last_focus_pos;
  int32_t s_af_table_step_count;
  int32_t s_af_table_min_pos;
  int32_t s_af_table_max_pos;
  int32_t s_af_table[30];  // void* s_af_table;

  // FSC_DAC_INIT_INFO_T fscInitInfo;
  int32_t fscinfo_macro_to_inf_ratio;
  int32_t fscinfo_dac_inf;
  int32_t fscinfo_dac_macro;
  int32_t fscinfo_damping_time;
  int32_t fscinfo_readout_time_us;
  int32_t fscinfo_init_dac;
  int32_t fscinfo_af_table_start;
  int32_t fscinfo_af_table_end;
  // FSC_FRM_INFO_T fscInfo;
  int32_t fscinfo_stt_num;
  int32_t fscinfo_set_count;  // 0~2
  int32_t fscinfo_dac_info_from[2];
  int32_t fscinfo_dac_info_to[2];
  int32_t fscinfo_dac_info_percent[2];

  // TO_BE_REMOVE_START
  // DAF_TBL_STRUCT* dafTbl;
  uint32_t dafinfo_dac_min;
  uint32_t dafinfo_dac_max;
  uint32_t dafinfo_dac_inf;
  uint32_t dafinfo_dac_marco;
  uint32_t dafinfo_distance_inf;
  uint32_t dafinfo_distance_marco;
  // TO_BE_REMOVE_END
  // REPLACE ABOVE DATA
  int32_t ref_dac_min;       // possible minimum dac
  int32_t ref_dac_max;       // possible maximum dac
  int32_t ref_cur_dac;       // res_lens_position
  int32_t ref_posture_dac;   // af position after posture compensate
  int32_t ref_is_af_stable;  // is af search done
  int32_t ref_roi_left;      // af roi start_x
  int32_t ref_roi_top;       // af roi start_y
  int32_t ref_roi_right;     // af roi end_x
  int32_t ref_roi_bottom;    // af roi end_y
  int32_t ref_roi_type;      // af roi type (center / face / etc.)

  // HW config
  mtk_cam_uapi_af_param af_stat_config;
  mtk_cam_uapi_af_param af_stat_config_w;

  // AF results
  int32_t af_state;
  int32_t res_result_num;
  int32_t res_af_mode;
  int32_t res_af_regions[7];  // type, num, L, T, R, B, isFDAF
  int32_t res_af_scenechange;
  int32_t res_is_focus_finish;
  int32_t res_is_focused;
  uint64_t res_focus_value;

  int32_t res_lens_state;
  float res_lens_focus_distance;
  float res_lens_focus_range_near;
  float res_lens_focus_range_far;
  int32_t res_lens_position;

  int32_t res_lock_ae_req;           // legacy ; to remove?
  int32_t res_caf_searching;         // 1: during contrast AF search ; 0: Else
  int32_t res_caf_req_diffev_x1000;  // request AE keep EV during contrastAF

  // Lens control
  uint32_t focus_move_next_pos;  // m_pMcuDrv->moveMCU
  // add Optical zoom IO
  int32_t focus_excitation;
  int32_t focus_move_speed;
  int32_t focus_range_inf;
  int32_t focus_range_mac;
  int32_t zoom_move_next_pos;
  int32_t zoom_excitation;
  int32_t zoom_move_speed;
  int32_t zoom_range_wide;
  int32_t zoom_range_tele;

  // EXIF
  AF_DEBUG_INFO_T exif_debug_info;  // to extend structure

  // AfAssist data
  int32_t afasst_subsampling;
  int32_t frame_number;
  uint32_t afasst_roi_num;
  struct pd_roi_info afasst_roi_info[MAX_SIZE_OF_AFASSIST_ROI];
  struct pd_fixed_roi afasst_fixed_roi;
  uint32_t afasst_fdinfo_x;
  uint32_t afasst_fdinfo_y;
  uint32_t afasst_fdinfo_w;
  uint32_t afasst_fdinfo_h;
  uint32_t afasst_fdinfo_rip;
  struct af_assist_debug_info afasst_dbg_info;

  // Misc
  // MINT32 gyroValue[3];
  int32_t gmv_x;
  int32_t gmv_y;
  int32_t gmv_conf_x;
  int32_t gmv_conf_y;
  int32_t gmv_max;
  int32_t search_range_inf;
  int32_t search_range_mac;
  int32_t is_af_search;

  // Custom output, defined in custom_af_param_if.h
  void* af_output_info_custom = nullptr;  // af_output_info_custom_t
};

struct af_output_ctrl : public MgrOutputCtrl<af_output_info,
                                             AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "AF"; }
};

#endif  // AAA_COMMON_INCLUDE_AAA_MGR_COMMON_IF_H_
