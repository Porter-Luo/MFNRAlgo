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
#ifndef AAA_TONE_MGR_COMMON_TONE_MGR_STRUCT_H_
#define AAA_TONE_MGR_COMMON_TONE_MGR_STRUCT_H_

// Other Headers
#include <camsys/mtk_cam_metabuf.h>
#include <me_tcy_isp_info.h>
#include <ltm_isp_info.h>
// dynamic algo
#include <stat_common.h>
#include <cpu_ltm_algo_ctrl.h>
// custom
#include <isp_tuning_cam_info.h>
#include <mgr_3a_adapter/MgrOutputCtrl.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_flow_params.h>

// NDD
#include <mtkcam-interfaces/utils/ndd/INdd.h>

// C/C++ Headers
#include <cstdint>
#include <vector>
#include <string>

struct tone_static_info {};

struct tone_init_info {
  uint32_t mock_mode;
};

struct tone_start_info {};

struct tone_camsys_info {
  bool is_change;
  uint32_t frz_width;
  uint32_t frz_height;
  void* p_ae_pipe_info_addr;
  uint32_t ae_pipe_info_size;
  bool is_first_n_frame_enq;
  uint32_t ae_fus_num;
  int32_t ae_hdr_ratio;
};

struct tone_config_info {
  bool isp_hdr_en;
  int32_t ActWinXStart;
  int32_t ActWinXEnd;
  int32_t ActWinYStart;
  int32_t ActWinYEnd;
  bool is_subsample_mode;
  bool is_rgbw_plane;
  uint32_t tg_width;
  uint32_t tg_height;
  uint32_t bin_sum_ratio;
};

struct tone_fov_result {
  uint32_t sensor_index;
  int32_t magic_num;
  int32_t left;
  int32_t right;
  int32_t bottom;
  int32_t top;
  uint32_t full_width;
  uint32_t full_height;
};

struct tone_input_info {
  bool isp_hdr_en;
  // DB mapping
  uint32_t sen_dev_id;
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 mapping_info;
  // seamless crop info
  bool is_seamless;
  NSCam::MSize before_crop_size;
  NSCam::MSize after_crop_size;
  uint32_t bin_sum_ratio;
  // App Zoom ROI
  int32_t zoom_ofst_x;
  int32_t zoom_ofst_y;
  int32_t zoom_width;
  int32_t zoom_height;
  // Stt Zoom ROI
  int32_t stt_zoom_ofst_x;
  int32_t stt_zoom_ofst_y;
  int32_t stt_zoom_width;
  int32_t stt_zoom_height;
  // gyro info
  std::array<float, 3> gyroValue;
  std::array<float, 3> acceValue;
  // sync info
  uint32_t sync2a_mode;
  // req num
  int32_t isp_request_num;
  // fov result
  tone_fov_result stt_fov_result;
  tone_fov_result app_fov_result;
  int32_t stt_zoom_ratio;
  int32_t app_zoom_ratio;
};

struct tone_calc_info {
  uint32_t vhdr_state;
  int32_t isp_request_num;
  bool is_Normal_Cap;  // non-ZSD Cap
  bool is_HQC_Cap;
  bool is_flashed_Stt;
  uint32_t flashStatus;
  uint32_t sttFlashStatus;
  uint32_t flash3aAction;
  bool is_rgbw_plane;
  bool is_APP_manual;

  /* Statistics */
  int32_t stt_req_id;
  const mtk_cam_uapi_meta_raw_stats_0* stt_buf;
  uint32_t stt_bin_sum_ratio;

  /* From STT Mgr */
  const aaa_stat_raw_data* stat_raw_data;
  const mtk_buf_ae_info* ae_stat_info;

  /* AE Info*/
  ae_isp_info_t ae_info;
  void* p_ae_pipe_info_addr;
  uint32_t ae_pipe_info_size;

  /* LTM Multicam Sync Info*/
  bool is_slave;

  // LSC info
  int32_t tsf_req_num;
  int32_t ra_req_num;
  const void* p_tsf_table_addr;
  int32_t i4GridX;
  int32_t i4GridY;
  uint32_t lsc_ra;

  // AI Seg
  int32_t ai_request_id;
  int32_t ai_is_enabled;
  int32_t ai_map_width;
  int32_t ai_map_height;
  int32_t ai_map_size;
  const void* ai_semantic_map;
  const void* ai_person_map;

  // exp
  int32_t sensor_sensitivity;
  int64_t sensor_exposure;
};

struct tone_output_info {
  // For 3A Metabuf
  // ltm
  struct mtk_cam_uapi_ltms_param_prot ltms_param;
  struct mtk_cam_uapi_regmap_raw_ltms ltms_r1;
  struct mtk_cam_uapi_regmap_raw_ltm ltm_r1;
  struct mtk_cam_uapi_ltms_param_prot ltms_param_w;
  struct mtk_cam_uapi_regmap_raw_ltms ltms_r1_w;
  struct mtk_cam_uapi_regmap_raw_ltm ltm_r1_w;
  // me
  struct mtk_cam_uapi_regmap_raw_tcy tcy_r2;

  // output info
  struct ltm_isp_info_t ltm_isp_info;
  struct ltm_meta_info_t ltm_meta_info;
  struct ltm_meta_info_t ltm_meta_info_w;
  struct ltm_to_awb_info ltm_awb_info;
  struct me_tcy_isp_info_t me_tcy_isp_info;

  // LTM ALG DATA
  void* p_ltm_alg_data;
  int32_t ltm_alg_data_size;
  // ME TCY NDD DATA
  void* p_me_tcy_in_workbuf_data;
  int32_t me_tcy_in_workbuf_data_size;
  void* p_me_tcy_fst_o_data;
  int32_t me_tcy_fst_o_data_size;
  void* p_tcyso;
  int32_t tcyso_size;

  // info for stt
  uint32_t bin_sum_ratio;
  void* tone_output_info_custom = nullptr;
};

struct tone_stop_info {};

struct tone_uninit_info {};

struct tone_output_ctrl : public MgrOutputCtrl<tone_output_info,
                                               AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "TONE"; }
};

#endif  // AAA_TONE_MGR_COMMON_TONE_MGR_STRUCT_H_
