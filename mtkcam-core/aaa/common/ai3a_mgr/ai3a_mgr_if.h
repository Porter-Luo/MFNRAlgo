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

/**
 * @file ai3a_mgr_if.h
 * @brief AI3A manager interface
 */

#ifndef AAA_COMMON_AI3A_MGR_AI3A_MGR_IF_H_
#define AAA_COMMON_AI3A_MGR_AI3A_MGR_IF_H_

// #include <public/kernel_header/mtk_cam_metabuf.h>
#include <stdint.h>
#include <vector>
#include <memory>
#include "mtkcam-core/aaa/common/include/aaa_mgr_public_if.h"
// feature db
#include "hardware/libcamera_3a/libcommon_lib/lib3a.feature/aaa_feature/include/feature_ctrl_if.h"

#define P1GGM_AE_HISTOGRAM_BIN 256

typedef enum { E_AI3ACTRL_MAX = 0 } EAI3Actrl_enum;

struct seg_info_t {
  uint64_t ai3ao_req_id;
  const void* ai3ao_buf;
  int32_t ai3ao_fd;
  ai3ao_t ai3ao_cfg;
};

struct aao_info_t {
  uint32_t aao_magic_num;
  const aaa_stat_raw_data* hls_raw_data;
  std::shared_ptr<const std::vector<uint8_t>> sp;
  int32_t window_num_x;
  int32_t window_num_y;
  int32_t aao_stride;
  int32_t linear_mode;
  int32_t aao_size_w;
  int32_t aao_size_h;
};

struct p1ggm_ae_info_t {
  int32_t light_value_x10;  // i4LightValue_x10;
  int32_t flare_offset;     // i2FlareOffset;
  uint32_t histogram[P1GGM_AE_HISTOGRAM_BIN];
  // u4Histogrm[P1GGM_AE_HISTOGRAM_BIN];
  int32_t ae_stable;  // bAEStable;
  int32_t ev_ratio;   // u4EVRatio;
  int32_t delta_idx;  // i4deltaIndex;
};

struct ai3a_init_info_t {
  int32_t sensor_idx;
  int32_t sensor_dev;
  const char *db_path;
};

struct ai3a_uninit_info_t {};

struct ai3a_start_info_t {
  int32_t db_sensor_id;
  int32_t db_action;
  int32_t db_project;
  int32_t db_sensor_mode;
  int32_t db_custom_00;
  int32_t db_app;
  int32_t db_camera_module;
  int32_t db_sensor_feature;
  int32_t db_custom_feature;
  int32_t db_app_size;
  FeatureUtil_Handle db_handle;
  const char *db_path;
  int32_t p1_map_valid_num;
  int32_t p2_map_valid_num;
};

struct ai3a_stop_info_t {};

struct ai3a_input_info_t {
  int32_t master_idx;
  int32_t max_fps;
  bool fd_enable;
  void* faces;
  int32_t tg_size_w;
  int32_t tg_size_h;
};

struct ai3a_config_info_t {
  int32_t aov_enable;
  int32_t tg_size_w;
  int32_t tg_size_h;
  int32_t sensor_ori;
  uint8_t facing;
};

// ME for AISeg
struct ai3a_me_buf_info_t {
  void* p_buf;            // me buffer address
  int32_t fd;             // me buffer fd
  uint32_t buf_size;      // me buffer size
  uint32_t buf_strides;   // me buffer strides
  uint32_t data_width;    // me data width
  uint32_t data_height;   // me data height
};

struct ai3a_me_result_t {
  bool is_valid;                 // is me result valid or not
  uint32_t mag_num;              // magic number
  uint64_t time_stamp;           // timestamp
  ai3a_me_buf_info_t mei_L1;    // layer 1 input Y buffer
  ai3a_me_buf_info_t mv_L0;     // layer 0 mv buffer
  ai3a_me_buf_info_t mv_L1;     // layer 1 mv buffer
  ai3a_me_buf_info_t conf;      // confidence
  ai3a_me_buf_info_t fmb_L0;    // layer 0 fmb buffer
};

struct ai3a_calc_info_t {
  int32_t sensor_idx;
  int32_t master_idx;
  uint32_t magic_num;
  int32_t iso;
  int32_t exposure_time;
  seg_info_t seg_info;
  aao_info_t aao_info;
  p1ggm_ae_info_t p1ggm_info;
  // Cache
  int32_t cache_enable;
  int32_t cache_hit;
  // ME info
  ai3a_me_result_t ME_info;
  uint64_t r_avg_sum = 0;
  uint64_t gr_avg_sum = 0;
  uint64_t gb_avg_sum = 0;
  uint64_t b_avg_sum = 0;
  int32_t segcache_hit = 0;
  int32_t motionpixel = 0;
  int32_t me_valid = 0;
  // sensor orientation
  int32_t sensor_ori;
  uint8_t facing;
};

struct AIAWB_INFO_T {
  MINT32 i4SensorDev;
  // GA
  MINT32 i4GAenable;
  MUINT32 u4MagicNum_GA;
  MVOID* p_ga_buf;
  MINT32 i4ga_bufsize;
  // SA
  MINT32 i4SAenable;
  MUINT32 u4MagicNum_SA;
  MUINT32 i4orientation;
  MVOID* p_sa_buf;
  MINT32 i4sa_bufsize;
  MINT32 i4sa_dumpsize;
  MINT32 i4OutputValid;
  uint32_t aao_magic_num;
  // FS
  fs_output_t fs_output;
};

class IAi3aMgr {
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  IAi3aMgr(IAi3aMgr const&);
  IAi3aMgr& operator=(IAi3aMgr const&);

 public:
  IAi3aMgr() {}
  ~IAi3aMgr() {}

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static IAi3aMgr& GetInstance();
  int32_t Init(int32_t idx, const ai3a_init_info_t& ai3a_init_info);
  int32_t Uninit(int32_t idx, const ai3a_uninit_info_t& ai3a_uninit_info);
  int32_t Start(int32_t idx, const ai3a_start_info_t& ai3a_start_info);
  int32_t Stop(int32_t idx, const ai3a_stop_info_t& ai3a_stop_info);
  int32_t Config(int32_t idx, const ai3a_config_info_t& ai3a_config_info);
  int32_t LightWeightReConfig(int32_t idx, const ai3a_config_info_t&
                              ai3a_config_info);
  int32_t SetParam(int32_t idx, const ai3a_input_info_t& ai3a_input_info);
  int32_t DoCalculation(int32_t idx, const ai3a_calc_info_t& ai3a_calc_info);
  int32_t GetResult(int32_t idx, std::vector<uint8_t>* const output);
  int32_t AI3ACtrl(int32_t idx, EAI3Actrl_enum cmd, void* p_in, void* p_out);
  int32_t GetStaticInfo(int32_t idx, ai3a_static_info* static_info);
  int32_t ManualSetOrientation(int32_t idx, const int32_t enable,
                                    const int32_t orientation);
  int32_t ManualSetAIAWB(int32_t idx, const int32_t manual,
                               const int32_t enable);
  int32_t MEdbInit(int32_t idx, const ai3a_init_info_t& ai3a_init_info);
  int32_t MEStart(int32_t idx, const ai3a_start_info_t& ai3a_start_info);
  int32_t MEInit(int32_t idx, const ai3a_calc_info_t& ai3a_calc_info);
  int32_t MEStop(int32_t idx, const ai3a_stop_info_t& ai3a_stop_info);
  int32_t MERun(int32_t idx, const ai3a_calc_info_t& ai3a_calc_info);
  int32_t getAi3aIspInfo(int32_t idx, ai3a_isp_info_t &ai3a_isp_info);
};
#endif  // AAA_COMMON_AI3A_MGR_AI3A_MGR_IF_H_
