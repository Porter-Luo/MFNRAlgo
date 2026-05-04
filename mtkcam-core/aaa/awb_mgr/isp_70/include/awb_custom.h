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

/*
**
** Copyright 2008, The Android Open Source Project
**
** Licensed under the Apache License, Version 2.0 (the "License");
** you may not use this file except in compliance with the License.
** You may obtain a copy of the License at
**
**     http://www.apache.org/licenses/LICENSE-2.0
**
** Unless required by applicable law or agreed to in writing, software
** distributed under the License is distributed on an "AS IS" BASIS,
** WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
** See the License for the specific language governing permissions and
** limitations under the License.
*/
#ifndef AAA_AWB_MGR_ISP_70_INCLUDE_AWB_CUSTOM_H_
#define AAA_AWB_MGR_ISP_70_INCLUDE_AWB_CUSTOM_H_

#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <stat_param_v7_0.h>
#include <IAwbParam.h>
#include <memory>
#include <vector>

// for stat config
#include "mtkcam-core/aaa/common/include/awb_mgr_public_if.h"
#include "mtkcam-core/aaa/common/include/stt_mgr_public_if.h"
#include "mtkcam-core/aaa/common/include/ai3a_mgr_public_if.h"

#define TNC_GTM_SIZE                (17)
#define MAX_OFFLINE_METER_AREAS     (2)    /*!< Max number of face in Offline*/

typedef enum {
  AWB_SPEED_CTRL_LEVEL_MIN = 0,
  AWB_SPEED_CTRL_LEVEL_N5,  // Level -5, slower than tuning parameter(Slowest)
  AWB_SPEED_CTRL_LEVEL_N4,  // Level -4, slower than tuning parameter
  AWB_SPEED_CTRL_LEVEL_N3,  // Level -3, slower than tuning parameter
  AWB_SPEED_CTRL_LEVEL_N2,  // Level -2, slower than tuning parameter
  AWB_SPEED_CTRL_LEVEL_N1,  // Level -1, slower than tuning parameter
  AWB_SPEED_CTRL_OFF,       // Keep setting from tuning parameter
  AWB_SPEED_CTRL_LEVEL_1,   // Level 1, faster than tuning parameter
  AWB_SPEED_CTRL_LEVEL_2,   // Level 2, faster than tuning parameter
  AWB_SPEED_CTRL_LEVEL_3,   // Level 3, faster than tuning parameter
  AWB_SPEED_CTRL_LEVEL_4,   // Level 4, faster than tuning parameter
  AWB_SPEED_CTRL_LEVEL_5,   // Level 5, faster than tuning parameter(Fatest)
  AWB_SPEED_CTRL_LEVEL_MAX
} AWB_SPEED_CTRL_T;

typedef enum {
  AWB_CALCULATE_START = 0,
  AWB_CALCULATE_CUSTOM_START,
  AWB_CALCULATE_CUSTOM_DONE,
  AWB_CALCULATE_AIAWB_START,
  AWB_CALCULATE_AIAWB_DONE,
  AWB_CALCULATE_AWB_START,
  AWB_CALCULATE_AWB_DONE,
  AWB_CALCULATE_DONE
} AWB_CALCULATE_STATUS;

typedef enum {
  EXP_MODE_NE = 0,
  EXP_MODE_SE,
  EXP_MODE_NUM = 2,
} EXP_MODE_T;

struct awb_init_info_t {
  bool is_offline;
  int32_t sensor_idx;
  int32_t sensor_dev;
  const char *db_path;
};

struct awb_uninit_info_t {};

struct awb_start_info_t {
  int32_t ai3a_enable;
  int32_t aiseg_enable;
};

struct awb_stop_info_t {};

struct awb_camcal_data_t {
  int32_t gain_set_num;
  awb_gain_t gold_gain_high;
  awb_gain_t unit_gain_high;
  awb_gain_t gold_gain_mid;
  awb_gain_t unit_gain_mid;
  awb_gain_t gold_gain_low;
  awb_gain_t unit_gain_low;
};

struct awb_config_info_t {
  int32_t sensor_mode;
  awb_camcal_data_t camcal_data;  // CAM_CAL_DATA_STRUCT : GetCamCalData
  void* moon_config;              // moon_config_t
  // ++ AWB Sync
  int32_t feature_mode;
  // ++ AWB Sync end
  int32_t aov_enable;
  int32_t ae_target_mode;
  int32_t ae_valid_exp;
  int32_t sm_subsamples;          // slow motion HW subsample count

  // DB key
  int32_t db_sensor_id;
  int32_t db_action;
  int32_t db_project;
  int32_t db_sensor_mode;
  int32_t db_custom_00;
  int32_t db_app;
  int32_t db_flash;
  int32_t db_camera_module;
  int32_t db_sensor_feature;
  int32_t db_custom_feature;
  int32_t db_custom_feature2;
  int32_t db_feature;
  int32_t db_yuvsize;
  int32_t db_fps;

  // Customize
  int32_t sensor_tg_width;
  int32_t sensor_tg_height;
};

struct awb_input_info_t {
  int32_t awb_lock;
  int32_t awb_mode;
  int32_t nvram_idx;
  int32_t strobe_nvram_idx;
  int32_t flash_cali_nvram_idx;
  int32_t mwb_cct;  // setMWBColorTemperature
  int32_t zoom_x_offset;
  int32_t zoom_y_offset;
  int32_t zoom_width;
  int32_t zoom_height;
  int32_t tg_size_w;
  int32_t tg_size_h;
  int32_t color_correct_mode;
  float color_correct_gain[4];
  int32_t tonemap_mode;
  int32_t max_fps;
  int32_t ae_target_mode;  // eAETargetMODE
  int32_t ae_valid_exp;    // valid exp number
  int32_t is_mainflash_on;
  int32_t is_mono;
  bool fd_enable;
  bool fd_ready;
  void* faces;
  // ++ AWB Sync
  int32_t zoom_ratio;
  int32_t sync2a_mode;
  int32_t master_idx;
  int32_t awb_master_idx;
  int32_t i4IsLowFps;
  // ++ AWB Sync end

  // GTM setting
  int32_t tnc_gtm_curve_domain;
  int32_t tnc_gtm_lftc_y[TNC_GTM_SIZE];

  // Customize
  int32_t warmstart_enable;
  mtk_camera_metadata_enum_awb_speed_t speed_ctrl;

  // DB key
  int32_t db_sensor_id;
  int32_t db_action;
  int32_t db_project;
  int32_t db_sensor_mode;
  int32_t db_custom_00;
  int32_t db_app;
  int32_t db_flash;
  int32_t db_camera_module;
  int32_t db_sensor_feature;
  int32_t db_custom_feature;
  int32_t db_custom_feature2;
  int32_t db_feature;
  int32_t db_yuvsize;
  int32_t db_fps;

  // Flash calibration
  int32_t set_default_pregain;

  // Color info
  awb_color_sensor_info color_info[2];

  // AI shutter
  int32_t exp_mode;
};

struct awb_calc_info_t {
  int32_t magic_num;
  int32_t stt_num;
  int32_t is_capture;
  int32_t ae_stable;
  int32_t scene_lv;
  const void* aao_buf;
  int32_t aao_width;
  int32_t aao_height;
  bool is_dummy_request;
  // High level stat
  const void* hls_raw_stat;
  std::shared_ptr<const std::vector<uint8_t>> sp;
  std::shared_ptr<const std::vector<uint8_t>> fs_sp;
  uint32_t exposure_time;
  // HDR info
  uint32_t ae_mid_tone_gain;
  uint32_t hdr_ratio;
  int32_t hdr_mode;
  // AIAWB info
  ai3a_output_info ai3a_output;
  // DGN gain (NE)
  uint32_t dgn_gain;
  // AIMA cache
  int32_t cache_enable;
  int32_t cache_hit;
  // AI shutter
  int32_t shutter;
  int32_t iso;
  // flash
  int32_t flash_oneshot;        //  0:n/a 1:oneshot 2:smooth
  // AISeg hal info
  uint32_t semantic_class_ver;  // label class by version
  uint32_t person_class_ver;    // label class by version

  // seamless remosaic capture2preview
  int32_t is_seamless_cap;
  int32_t previous_is_seamless_cap;

  // Offline AWB EXIF
  AWB_DEBUG_INFO_T *p_dbg_info;
  AWB_DEBUG_DATA_T *p_dbg_data;
};

struct awb_post_calc_info_t {
  awb_gain_t flash_awb_gain;
  int32_t update_flash_setting;  // 0:no update, 1:p1, 2:p2
  int32_t private_info[39];      // For multi-wb setting

  // Customize
  void *custom_flash_info;
};

struct AWB_AAO_CONFIG_Param_T {
  MUINT32 width;
  MUINT32 height;
  MUINT32 offset_x;
  MUINT32 offset_y;
  MUINT32 size_x;
  MUINT32 size_y;
  MUINT32 num_x;
  MUINT32 num_y;
  MUINT32 AAOStride;
  AWB_AAO_CONFIG_Param_T()
      : width(0),
        height(0),
        offset_x(0),
        offset_y(0),
        size_x(0),
        size_y(0),
        num_x(0),
        num_y(0),
        AAOStride(0) {}
};

struct multiwb_remap_in_t {
  int32_t hdr_en;  // 0: disable, 1: enable
  int32_t sensor_idx;
  int32_t se_iso;
  int32_t se_shutter;
  int32_t ne_iso;
  int32_t ne_shutter;
  int32_t bit_depth;  // The result of DGN output after AI Fusion

  // BSS AWB result
  awb_gain_t bss_awbgain;
  int32_t bss_debug_info[39];

  // BSS AWB EXIF
  AWB_DEBUG_INFO_T *p_dbg_info;
  multiwb_remap_in_t()
      : hdr_en(0),
        sensor_idx(0),
        se_iso(0),
        se_shutter(0),
        ne_iso(0),
        ne_shutter(0),
        bit_depth(0),
        p_dbg_info(NULL) {
    // Initailize
    bss_awbgain = {512, 512, 512};
  }
};

struct multiwb_remap_out_t {
  // AWB result
  awb_gain_t awbgain;
  int32_t debug_info[39];
};

struct offline_fd_info_t {
  awb_meter_area_t areas[MAX_OFFLINE_METER_AREAS];  /*!<awb metering area */
  uint32_t count;
  dl_portrait_info port_info;                   /*!<portrait information */

  // -----Not Related to MTK AWB algo and won't maintain this part----- //
  int32_t ml_gender_dbg_info;                   /*!<gender debug information */
  // ------------------------------------------------------------------ //
  int32_t scene_outdoor_prob;
  int32_t race_idx[MAX_OFFLINE_METER_AREAS];
  int32_t race_cv[MAX_OFFLINE_METER_AREAS][AWB_RACE_NUM];
  int32_t genderNum;
  int32_t poseNum;
  int32_t landmarkNum;
};

struct mtk_3a_area {
  int32_t left;
  int32_t top;
  int32_t right;
  int32_t bottom;
  int32_t weight;
};

struct offline_info_t {
  // for stt
  aa_config_v7_1 stt_cfg;
  // ColorSensorInfo
  awb_color_sensor_info color_info[2];
  // GTM setting/tnc
  int32_t tnc_gtm_curve_domain;
  int32_t tnc_gtm_lftc_y[TNC_GTM_SIZE];
  // ae_info
  int32_t scene_lv;
  uint32_t exposure_time;
  // stt
  uint32_t hdr_ratio;
  const void *hls_raw_stat;
  // HDR info
  uint32_t ae_mid_tone_gain;
  uint32_t dgn_gain;
  int32_t stt_num;
  int32_t aao_width;
  int32_t aao_height;
  // AI shutter
  int32_t shutter;
  int32_t iso;

  int32_t sensor_idx;
  uint32_t sensor_dev;
  int32_t db_sensor_id;
  awb_camcal_data_t cal_aa;
  awb_pre_config_info_t awb_pre_config;  // Mgr3AParam.h AwbInfo
  uint32_t sensor_mode;
  int32_t ae_target_mode;
  int32_t ae_valid_exp;
  uint64_t request_id;
  uint8_t awb_lock;
  uint8_t awb_mode;
  uint8_t mwb_cct;
  mtk_3a_area prv_crop_region;  // zoom
  int32_t tg_size_w;
  int32_t tg_size_h;
  int32_t ae_max_fps;
  offline_fd_info_t AWBFDArea;
  bool is_fd_ready;
  bool is_fd_enable;
  bool awb_default_pregain1;
};

#endif  // AAA_AWB_MGR_ISP_70_INCLUDE_AWB_CUSTOM_H_
