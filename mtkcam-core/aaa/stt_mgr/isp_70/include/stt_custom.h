/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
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
#ifndef AAA_STT_MGR_ISP_70_INCLUDE_STT_CUSTOM_H_
#define AAA_STT_MGR_ISP_70_INCLUDE_STT_CUSTOM_H_

// for aa_config_v7_0
#include <stat_param_v7_0.h>

// for stat config
#include <cct/types.h>
#include "mtkcam-core/aaa/common/include/stt_mgr_public_if.h"

// for NDD
#include "mtkcam-interfaces/utils/ndd/INdd.h"

#define LIGHT_AREA_NUM (10)

typedef enum {
  RAW_FMT_LSB = 0,
  RAW_FMT_MSB
}E_RAW_FORMAT;

struct stt_init_info{
  int32_t sensor_dev;
};

struct stt_uninit_info{
};

struct stt_start_info{
};

struct stt_stop_info{
};

struct stt_config_info{
  int32_t sensor_mode;
  bool is_subsample_mode;
  uint32_t bin_width;
  uint32_t bin_height;
  int32_t aao_numx;
  int32_t aao_numy;
};

struct stt_input_info{
  bool is_dummy_request;
  int32_t magic_num;
  int32_t subsample_sync;
  int32_t awb_gain_r;  // current gain
  int32_t awb_gain_g;  // current gain
  int32_t awb_gain_b;  // current gain
  uint32_t hdr_wb_method;
};

struct stt_calc_info{
  uint32_t qbn_acc;
  int32_t aao_width;
  int32_t aao_height;
  uint32_t aao_enable;
  uint32_t ltm_enable;
  uint32_t tsf_enable;
  uint32_t aaho_enable;
  uint32_t aao_enable_w;
  uint32_t aaho_enable_w;
  int32_t ltm_blk_numx;
  int32_t ltm_blk_numy;
  // HDR info
  uint32_t hdr_mode;
  uint32_t hdr_ratio;
  // AE info
  uint32_t hist_count;
  uint32_t bin_mode_le;
  uint32_t bin_mode_se;
  uint32_t hist_start_ratio_x[MAX_HIST_WIN_CFG];
  uint32_t hist_end_ratio_x[MAX_HIST_WIN_CFG];
  uint32_t hist_start_ratio_y[MAX_HIST_WIN_CFG];
  uint32_t hist_end_ratio_y[MAX_HIST_WIN_CFG];
  uint32_t hist_out_mode[MAX_HIST_WIN_CFG];
  uint32_t hist_le_se_output_bin;
  const MVOID* paai_map;
  const mtk_buf_ae_info* pae_info;
};

// only suppoer bayer pattern
struct offline_stat_info {
  int32_t sensor_idx;
  int32_t xsize;        // Raw Width
  int32_t ysize;        // Raw Height
  int32_t bytes_pixel;  // Raw bytes per pixrl, ex: 1/2/4 bytes
  int32_t bits_depth;   // Raw data bit depth, ex: 14/16/22 bits
  int32_t bayer_order;  // Raw Color Order
  int32_t packed;       // 0: Unpacked Raw; 1: Packed Raw
  int32_t stride_size;  // Raw stride size
  void* image;          // Raw Data buf
  E_RAW_FORMAT format;  // Raw Format

  // statistics Buffer
  void* stat;
  void* aa_csr;         // AA Config
  int32_t stat_size;
  int32_t current_awbgain_r;
  int32_t current_awbgain_g;
  int32_t current_awbgain_b;

  // NDD
  NSCam::TuningUtils::NddData ndd_data;
};
#endif  // AAA_STT_MGR_ISP_70_INCLUDE_STT_CUSTOM_H_
