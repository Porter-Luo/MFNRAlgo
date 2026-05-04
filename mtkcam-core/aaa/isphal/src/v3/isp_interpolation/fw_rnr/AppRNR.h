/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 */
/* MediaTek Inc. (C) 2022. All rights reserved.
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
  ** Copyright 2022, The Android Open Source Project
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
#ifndef AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_RNR_APPRNR_H_
#define AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_RNR_APPRNR_H_

#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <memory>

#include "fw_rnr/MTKRNR.h"

struct VST_MODEL {
  double a1 = 0, a0 = 0;
  int32_t a2 = 0;
  uint32_t range = 0;
  uint16_t offset = 0;
  uint16_t vst_std = 0;
};

struct VST_MODEL_INFO {
  uint32_t vst_mode = 0;
  double model_a1[2] = {0, 0};
  double model_a0[2] = {0, 0};
  VST_MODEL model[10];
};

struct NR_STRENGTH_SCALING {
  uint16_t luma_strength = 64;
  uint16_t chroma_strength = 64;
  uint16_t luma_strength_E[3] = {64, 64, 64};
  uint16_t chroma_strength_E[3] = {64, 64, 64};
};
struct NR_SETTING {
  uint8_t slk_en = 0;
  uint8_t vhdr_nr_mode = 0;
  uint8_t vhdr_use_hdr_ratio = 0;
  uint16_t reduction_ratio = 324;  // 1x = 512, (STD defaut RNR)/(STD w/o RNR)
  uint8_t chroma_nr_strength = 64;  // 1x = 64
  // chroma NR is reduced by half if sensor gain > TH
  uint16_t chroma_nr_sensor_gain_th = 65535;

  NR_STRENGTH_SCALING nr_strength[10];

  uint8_t slk_x[5] = {96, 128, 160, 192, 224};
  uint8_t slk_nr_strength[5] = {32, 32, 32, 32, 32};  // 1x = 32

  // used when vhdr_use_hdr_ratio = 1
  uint32_t hdr_ratio_th0 = 1000;
  uint32_t hdr_ratio_th1 = 1000;
  uint32_t hdr_ratio_max_nr_strenth = 64;
};

const uint32_t AE_SENSOR_GAIN_BASE = 1024;
const uint32_t AE_CG_GAIN_BASE = 1024;
const uint32_t AE_SHUTTER_TO_US_BASE = 1000;
const uint32_t AE_SHUTTER_TO_MS_BASE = AE_SHUTTER_TO_US_BASE * 1000;
const uint32_t AE_SHUTTER_TO_S_BASE = AE_SHUTTER_TO_MS_BASE * 1000;
const uint32_t AE_EXPOSURE_RATIO_BASE = 1000;

const uint32_t LUMA_NR_STRENGTH_BITS = 6;
const uint32_t LUMA_NR_STRENGTH_BASE = 1 << LUMA_NR_STRENGTH_BITS;
const uint32_t CHROMA_NR_STRENGTH_BITS = 6;
const uint32_t CHROMA_NR_STRENGTH_BASE = 1 << CHROMA_NR_STRENGTH_BITS;

const uint32_t SLK_STRENGTH_BASE = 32;

const uint32_t NOISE_RATIO_BITS = 9;
const uint32_t NOISE_RATIO_BASE = 1 << NOISE_RATIO_BITS;

struct EXP_INFO {
  uint64_t Shutter;          // microsecond
  uint32_t Sensor_Gain;      // 1x = 1024
  uint32_t Conversion_Gain;  // 1x = 1024

  EXP_INFO() {
    Shutter = AE_SHUTTER_TO_US_BASE;
    Sensor_Gain = AE_SENSOR_GAIN_BASE;
    Conversion_Gain = AE_CG_GAIN_BASE;
  }
};

typedef struct {
  EXP_INFO EXP_info[4];
  uint32_t EXP_num;
  uint32_t HDR_ratio[4][4];
} RNR_AE_INFO_STRUCT;

typedef isp_fwrnr_Param RNR_CFG_INFO_STRUCT, *p_RNR_CFG_INFO_STRUCT;

enum SENSOR_FEATURE_MODE {
  SFM_Off = 0,
  SFM_mHDR,
  SFM_ms_2exp_se_ne,
  SFM_stg_2exp_ne_se,
  SFM_stg_3exp_ne_me_se,
  SFM_fc_2exp_quad,
  SFM_fc_3exp_quad,
  SFM_fmtfc_2exp_ne_se,
  SFM_fmtfc_3exp_ne_me_se,
  SFM_rcfg_1exp_ne,
  SFM_ms_2exp_ne_se,
  SFM_dcg_2exp_dcg12,
  SFM_dcg_2exp_dcg14,
  SFM_dcg_2exp_hcg_lcg,
  SFM_dcg_3exp_dcg12_sge,
  SFM_dcg_3exp_dcg14_sge,
  SFM_dcg_3exp_sge_dcg12,
  SFM_dcg_3exp_sge_dcg14,
  SFM_dcg_3exp_hcg_lcg_sge,
  SFM_dcg_3exp_sge_hcg_lcg,
  SFM_qdo14_4exp_mqd12_mqd12,
  SFM_qdo14_4exp_mqd14_mqd14,
  SFM_qdo14_3exp_ne_mqd12,
  SFM_qdol4_3exp_ne_mqd14,
  SFM_qdol4_3exp_mqd12_se,
  SFM_qdol4_3exp_mqd14_se,
  SFM_fc_2exp_mqd12,
  SFM_fc_2exp_mqd14,
  SFM_Num
};

struct st_VST_LUT {
  uint16_t VST_X[17] = {0};
  uint16_t VST_Y[17] = {0};
  uint16_t IVST_X[10] = {0};
  uint16_t IVST_Y[10] = {0};
  uint32_t fwd_slope[16] = {0};  // Q5.13
  uint32_t inv_slope[16] = {0};  // Q1.13
};

/***************************************************************
 * Class Definition
 ****************************************************************/
class AppRNR : public MTKRNR {
 public:
  // static MTKRNR* getInstance();
  static std::shared_ptr<MTKRNR> getInstance();
  virtual void destroyInstance();

  AppRNR();
  virtual ~AppRNR();

  int32_t RNR_SetParam(uint32_t FeatureID, void* pRNR_Input);
  int32_t RNR_Main(void* pRNR_Output,
                   uint32_t& NoiseRatio_Estimate,
                   const int output_type = -1, const int dump_exif = 1);

 private:
  void Init_AE_Info(const RNR_INPUT_AE_INFO_T& AEInfo);
  void Init_RNR_Info(const isp_fwrnr_Param& RNRInfo);

  // compute VST parameter
  // compute shrinkage table parameters
  void Set_non_VHDR_mode_registers();
  void Set_VHDR_mode_registers();
  void Set_transparent_mode_registers();
  void WriteBackReg(void* pRNR_Output, const int output_type);
  uint32_t Estimate_NR_ratio(const uint16_t nr_strength);
  void WriteRNRExifInfo(const int output_type);

  uint32_t Get_nearest_sensor_gain_id(const uint32_t sensor_gain);
  void Get_Poisson_Gaussian_parameters(double& noise_a1,
                                       double& noise_a0,
                                       const uint32_t gain);
  void Get_VST_approx_parameters(uint32_t& vst_std,
                                 int& vst_a2,
                                 uint32_t& vst_offset,
                                 uint32_t& vst_range,
                                 const uint32_t sensor_gain,
                                 const uint32_t sensor_gain_id);
  void Set_VST_HW_parameters(const int32_t vst_a2,
                             const uint32_t vst_offset,
                             const uint32_t vst_range);
  void Set_LCC_parameters(const uint32_t base_std,
                          const uint16_t chroma_nr_strength);
  void Estimate_NR_strength(uint16_t& nr_strength,
                            const double target_noise_level,
                            const double current_noise_level);
  float NR_strength_by_HDR_ratio(const uint32_t hdr_ratio);
  uint32_t Aggregate_VHDR_NR_strength(const uint32_t base_strength,
                                      const uint32_t exposure_strength,
                                      const uint32_t hdr_ratio);

  uint32_t rnr_mode = 0;
  uint32_t num_of_frames = 0;
  uint32_t target_frame_id = 0;
  uint32_t bit_depth[3];
  uint32_t sensorFeatureMode = 0;

  RNR_AE_INFO_STRUCT AE_Info;

  VST_MODEL_INFO VST_Info;
  NR_SETTING Tuning_Info;

  // HW registers info.
  static const uint8_t NUM_SHRINKAGE_FUNS = 5;
  static const uint8_t NUM_SHRINKAGE_SEGMENTS = 4;
  static const uint8_t NUM_VST_SEGMENTS = 16;
  static const uint8_t VST_SLOPE_PRECISION_BITS = 13;
  static const uint8_t SHRINKAGE_SLOPE_PRECISION_BITS = 8;
  static const uint8_t SHRINKAGE_wi_PRECISION_BITS = 6;
  static const uint32_t MAX_VST_SLOPE = (1 << 18) - 1;
  static const uint32_t MAX_IVST_SLOPE = (1 << 14) - 1;


  uint8_t HW_TRANSPARENT_MODE_EN = 0;
  uint16_t HW_LC_TH[3] = {0};  // Thresholds of (L, C1, C2)
  st_VST_LUT HW_VST_LUT;
  uint8_t HW_GN_X[NUM_SHRINKAGE_FUNS][5] = { {0} };
  uint32_t HW_GN_Y[NUM_SHRINKAGE_FUNS][5] = { {0} };
  uint32_t HW_GN_SLP[NUM_SHRINKAGE_FUNS][4] = { {0} };
  uint8_t HW_SLK_EN = 0;

  // Output parameters for later ISP modules
  uint32_t Estimated_NoiseRatio = 0;

  uint32_t logEstimated_NoiseRatio[3] = {0, 0, 0};

  rnr_exif_info* prnr_exif_info = {NULL};

  // Debug controls
  int32_t m_logLevel;
  int32_t m_logInput;
  int32_t m_debug_mode;
};

#endif  // AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_RNR_APPRNR_H_
