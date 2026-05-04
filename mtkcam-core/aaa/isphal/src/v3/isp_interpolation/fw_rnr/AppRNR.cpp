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

#define LOG_TAG "AppRNR"

#define MTK_LOG_ENABLE 1

#include "fw_rnr/AppRNR.h"

#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer

#include <vector>
#include <cmath>
#include <cstdlib>
#include <string>
#include <algorithm>
#include <memory>

#define RNRVERSION "v1.4"
#define RNRVERSION_DIGIT 100

using std::vector;
using std::fill_n;

std::shared_ptr<MTKRNR> AppRNR::getInstance() {
    HAL_LLD1("[%s] getInstance\n", LOG_TAG);
    std::shared_ptr<MTKRNR> pAppRNR = nullptr;

    if (pAppRNR == nullptr) {
        pAppRNR = std::make_shared<AppRNR>();
    }

    // #if !defined(SIM_MAIN) && !defined(CMODEL_LINUX)
    // int anti_clone_result = utilDrvb();
    // #endif

    return pAppRNR;
}

void AppRNR::destroyInstance() {
  HAL_LLD1("[%s] destroyInstance\n", LOG_TAG);
  delete this;
}

AppRNR::AppRNR() {
  // #if defined(SIM_MAIN) || defined(CMODEL_LINUX)
  m_logLevel = mtk::isphal::GET_PROP("vendor.debug.rnr.log_level", 0);
  m_logInput = mtk::isphal::GET_PROP("vendor.debug.rnr.log_input", 0);
  m_debug_mode = mtk::isphal::GET_PROP("vendor.debug.rnr.debug_mode", 0);

  HAL_LLD1("[%s] Constructor AppRNR\n", LOG_TAG);
  HAL_LLD1("[%s] AppRNR version: %s\n", LOG_TAG, RNRVERSION);
}

AppRNR::~AppRNR() {
  HAL_LLD1("[%s] destructor AppRNR\n", LOG_TAG);
}

int AppRNR::RNR_SetParam(uint32_t FeatureID, void* pRNR_Input) {
  int RetCode = S_RNR_OK;

  HAL_LLD2_IF(m_logLevel, "[%s] RNR_SetParam (%d)\n", LOG_TAG, FeatureID);

  switch (FeatureID) {
    case RNR_FEATURE_SET_RNR_INFO:
      if (pRNR_Input == NULL) {
        RetCode = E_RNR_NULL_OBJECT;
        HAL_LLE2_IF(m_logLevel,
            "[%s] RNR_SetParam RNR_FEATURE_SET_RNR_INFO is NULL\n", LOG_TAG);
      } else {
        RNR_INPUT_STRUCT& rnr_info =
            *reinterpret_cast<RNR_INPUT_STRUCT*>(pRNR_Input);
        rnr_mode = rnr_info.mode;
        num_of_frames = rnr_info.frame_num;
        target_frame_id = rnr_info.target_frame_id;

        for (int k = 0; k < num_of_frames; k++)
          bit_depth[k] = rnr_info.bit_depth[k];

        sensorFeatureMode = rnr_info.sensorFeatureMode;

        if (rnr_mode != 2) {
          // not transparent mode
          Init_AE_Info(rnr_info.AEInfo);
          Init_RNR_Info(rnr_info.RNRInfo);
        }
      }
      break;

    case RNR_FEATURE_SET_RNR_EXIF_INFO_PTR:
      prnr_exif_info = reinterpret_cast<rnr_exif_info*>(pRNR_Input);
      HAL_LLD2_IF(m_logLevel, "[%s] RNR_SetParam prnr_exif_info: (%p)\n",
             LOG_TAG, prnr_exif_info);
      break;

    default:
      HAL_LLE2_IF(m_logLevel,
            "[%s] RNR_SetParam Unknown featureID (%d)\n", LOG_TAG, FeatureID);
      RetCode = E_RNR_WRONG_CMD_ID;
  }

  return RetCode;
}

int AppRNR::RNR_Main(void* pRNR_Output,
                     uint32_t& NoiseRatio_Estimate,
                     const int output_type, const int dump_exif) {
  int RetCode = S_RNR_OK;

  HAL_LLD2_IF(m_logLevel, "[%s] RNR_Main (%s)\n", LOG_TAG, RNRVERSION);
  HAL_LLD2_IF(m_logLevel, "[%s] output_type (%d)\n", LOG_TAG, output_type);
  HAL_LLD2_IF(m_logLevel, "[%s] rnr_mode (%d)\n", LOG_TAG, rnr_mode);

  if (rnr_mode == 0) {
    // Non-VHDR mode
    Set_non_VHDR_mode_registers();
  } else if (rnr_mode == 1) {
    // VHDR mode
    Set_VHDR_mode_registers();
  } else if (rnr_mode == 2) {
    // Transparent mode
    Set_transparent_mode_registers();
  }

  HAL_LLD2_IF(m_logLevel,
           "[%s] Estimated Noise Ratio [%d]: (%d, %f)\n", LOG_TAG,
      target_frame_id, Estimated_NoiseRatio,
      static_cast<float>(Estimated_NoiseRatio)/NOISE_RATIO_BASE);

  NoiseRatio_Estimate = Estimated_NoiseRatio;

  WriteBackReg(pRNR_Output, output_type);

  HAL_LLD2_IF(m_logLevel, "[%s] Write EXIF Info. (%d)\n", LOG_TAG, dump_exif);

  logEstimated_NoiseRatio[target_frame_id] = Estimated_NoiseRatio;

  if (dump_exif == 1)

    WriteRNRExifInfo(output_type);

  return RetCode;
}

void AppRNR::Init_AE_Info(const RNR_INPUT_AE_INFO_T& AEInfo) {
  for (int k = 0; k < 4; k++)
    for (int h = 0; h < 4; h++)
      AE_Info.HDR_ratio[k][h] = AE_EXPOSURE_RATIO_BASE;

  AE_Info.EXP_num = AEInfo.FW_RNR_AE_EXP_NUM;

  if (AE_Info.EXP_num >= 1) {
    AE_Info.EXP_info[0].Shutter = AEInfo.FW_RNR_AE_E0_SHUTTER;
    AE_Info.EXP_info[0].Sensor_Gain = AEInfo.FW_RNR_AE_E0_SENSOR_GAIN;
    AE_Info.EXP_info[0].Conversion_Gain = AEInfo.FW_RNR_AE_E0_CG_GAIN;

    HAL_LLD2_IF(m_logLevel,
           "[%s] Init_AE_Info : AEInfo(0x%p)\n", LOG_TAG, &AEInfo);
    HAL_LLD2_IF(m_logLevel,
        "[%s] EXP_num(%d) EXP_info[0].Shutter (%lld) Sensor_Gain (%d)"
        " Conversion_Gain(%d)\n",
        LOG_TAG, AE_Info.EXP_num, AE_Info.EXP_info[0].Shutter,
        AE_Info.EXP_info[0].Sensor_Gain, AE_Info.EXP_info[0].Conversion_Gain);
  }

  if (AE_Info.EXP_num >= 2) {
    AE_Info.EXP_info[1].Shutter = AEInfo.FW_RNR_AE_E1_SHUTTER;
    AE_Info.EXP_info[1].Sensor_Gain = AEInfo.FW_RNR_AE_E1_SENSOR_GAIN;
    AE_Info.EXP_info[1].Conversion_Gain = AEInfo.FW_RNR_AE_E1_CG_GAIN;

    AE_Info.HDR_ratio[0][1] = AEInfo.FW_RNR_AE_RATIO_E0_E1;

    HAL_LLD2_IF(m_logLevel,
           "[%s] Init_AE_Info : AEInfo(0x%p)\n", LOG_TAG, &AEInfo);
    HAL_LLD2_IF(m_logLevel,
        "[%s] EXP_num(%d) EXP_info[1].Shutter (%lld) Sensor_Gain (%d)"
        " Conversion_Gain(%d)\n",
        LOG_TAG, AE_Info.EXP_num, AE_Info.EXP_info[1].Shutter,
        AE_Info.EXP_info[1].Sensor_Gain, AE_Info.EXP_info[1].Conversion_Gain);
  }

  if (AE_Info.EXP_num >= 3) {
    AE_Info.EXP_info[2].Shutter = AEInfo.FW_RNR_AE_E2_SHUTTER;
    AE_Info.EXP_info[2].Sensor_Gain = AEInfo.FW_RNR_AE_E2_SENSOR_GAIN;
    AE_Info.EXP_info[2].Conversion_Gain = AEInfo.FW_RNR_AE_E2_CG_GAIN;

    AE_Info.HDR_ratio[0][2] = AEInfo.FW_RNR_AE_RATIO_E0_E2;
    AE_Info.HDR_ratio[1][2] = AEInfo.FW_RNR_AE_RATIO_E1_E2;

    HAL_LLD2_IF(m_logLevel,
           "[%s] Init_AE_Info : AEInfo(0x%p)\n", LOG_TAG, &AEInfo);
    HAL_LLD2_IF(m_logLevel,
        "[%s] EXP_num(%d) EXP_info[2].Shutter (%lld) Sensor_Gain (%d)"
        " Conversion_Gain(%d)\n",
        LOG_TAG, AE_Info.EXP_num, AE_Info.EXP_info[2].Shutter,
        AE_Info.EXP_info[2].Sensor_Gain, AE_Info.EXP_info[2].Conversion_Gain);
  }

  if (AE_Info.EXP_num >= 4) {
    AE_Info.EXP_info[3].Shutter = AEInfo.FW_RNR_AE_E3_SHUTTER;
    AE_Info.EXP_info[3].Sensor_Gain = AEInfo.FW_RNR_AE_E3_SENSOR_GAIN;
    AE_Info.EXP_info[3].Conversion_Gain = AEInfo.FW_RNR_AE_E3_CG_GAIN;

    AE_Info.HDR_ratio[0][3] = AEInfo.FW_RNR_AE_RATIO_E0_E3;
    AE_Info.HDR_ratio[1][3] = AEInfo.FW_RNR_AE_RATIO_E1_E3;
    AE_Info.HDR_ratio[2][3] = AEInfo.FW_RNR_AE_RATIO_E2_E3;

    HAL_LLD2_IF(m_logLevel,
           "[%s] Init_AE_Info : AEInfo(0x%p)\n", LOG_TAG, &AEInfo);
    HAL_LLD2_IF(m_logLevel,
        "[%s] EXP_num(%d) EXP_info[3].Shutter (%lld) Sensor_Gain (%d) "
        "Conversion_Gain(%d)\n",
        LOG_TAG, AE_Info.EXP_num, AE_Info.EXP_info[3].Shutter,
        AE_Info.EXP_info[3].Sensor_Gain, AE_Info.EXP_info[3].Conversion_Gain);
  }
}

#define ASSIGN_VST_PARAMS(out, in, index)            \
  {                                                  \
    out[index].a1 = in.FW_RNR_VST_A1_##index;       \
    out[index].a0 = in.FW_RNR_VST_A0_##index;       \
    out[index].a2 = in.FW_RNR_VST_A2_##index;       \
    out[index].range = in.FW_RNR_VST_RNG_##index;   \
    out[index].offset = in.FW_RNR_VST_OFST_##index; \
    out[index].vst_std = in.FW_RNR_VST_STD_##index; \
  }

#define REVERSED_ASSIGN_VST_PARAMS(out, in, index)  \
  {                                                 \
    fnm = static_cast<float>(in[index].a1);         \
    out.FW_RNR_VST_A1_##index = *reinterpret_cast<int*>(&fnm);   \
    fnm = static_cast<float>(in[index].a0);         \
    out.FW_RNR_VST_A0_##index = *reinterpret_cast<int*>(&fnm);   \
    out.FW_RNR_VST_A2_##index = in[index].a2;       \
    out.FW_RNR_VST_RNG_##index = in[index].range;   \
    out.FW_RNR_VST_OFST_##index = in[index].offset; \
    out.FW_RNR_VST_STD_##index = in[index].vst_std; \
  }

#define ASSIGN_NR_PARAMS(out, in, index)                          \
  {                                                               \
    out[index].luma_strength = in.FW_RNR_L_STR_##index;           \
    out[index].chroma_strength = in.FW_RNR_C_STR_##index;         \
    out[index].luma_strength_E[0] = in.FW_RNR_E0_L_STR_##index;   \
    out[index].chroma_strength_E[0] = in.FW_RNR_E0_C_STR_##index; \
    out[index].luma_strength_E[1] = in.FW_RNR_E1_L_STR_##index;   \
    out[index].chroma_strength_E[1] = in.FW_RNR_E1_C_STR_##index; \
    out[index].luma_strength_E[2] = in.FW_RNR_E2_L_STR_##index;   \
    out[index].chroma_strength_E[2] = in.FW_RNR_E2_C_STR_##index; \
  }

#define REVERSED_ASSIGN_NR_PARAMS(out, in, index)                 \
  {                                                               \
    out.FW_RNR_L_STR_##index = in[index].luma_strength;           \
    out.FW_RNR_C_STR_##index = in[index].chroma_strength;         \
    out.FW_RNR_E0_L_STR_##index = in[index].luma_strength_E[0];   \
    out.FW_RNR_E0_C_STR_##index = in[index].chroma_strength_E[0]; \
    out.FW_RNR_E1_L_STR_##index = in[index].luma_strength_E[1];   \
    out.FW_RNR_E1_C_STR_##index = in[index].chroma_strength_E[1]; \
    out.FW_RNR_E2_L_STR_##index = in[index].luma_strength_E[2];   \
    out.FW_RNR_E2_C_STR_##index = in[index].chroma_strength_E[2]; \
  }

void AppRNR::Init_RNR_Info(const isp_fwrnr_Param& RNRInfo) {
  // Setup calibrated VST parameters
  VST_Info.vst_mode = RNRInfo.FW_RNR_VST_MODE;

  VST_Info.model_a1[1] = RNRInfo.FW_RNR_VST_M1;
  VST_Info.model_a1[0] = RNRInfo.FW_RNR_VST_C1;

  VST_Info.model_a0[1] = RNRInfo.FW_RNR_VST_M0;
  VST_Info.model_a0[0] = RNRInfo.FW_RNR_VST_C0;

  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 0);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 1);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 2);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 3);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 4);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 5);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 6);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 7);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 8);
  ASSIGN_VST_PARAMS(VST_Info.model, RNRInfo, 9);

  // Setup tuning parameters
  Tuning_Info.slk_en = RNRInfo.FW_RNR_SLK_EN;
  Tuning_Info.vhdr_nr_mode = RNRInfo.FW_RNR_VHDR_NR_MODE;
  Tuning_Info.vhdr_use_hdr_ratio = RNRInfo.FW_RNR_VHDR_USE_HDR_RATIO;
  Tuning_Info.reduction_ratio = RNRInfo.FW_RNR_REDUCTION_RAT;

  Tuning_Info.chroma_nr_strength = RNRInfo.FW_RNR_C_RAT;
  Tuning_Info.chroma_nr_sensor_gain_th = RNRInfo.FW_RNR_C_GAIN_TH;

  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 0);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 1);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 2);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 3);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 4);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 5);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 6);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 7);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 8);
  ASSIGN_NR_PARAMS(Tuning_Info.nr_strength, RNRInfo, 9);

  Tuning_Info.slk_x[0] = RNRInfo.FW_RNR_SPT_X0;
  Tuning_Info.slk_x[1] = RNRInfo.FW_RNR_SPT_X1;
  Tuning_Info.slk_x[2] = RNRInfo.FW_RNR_SPT_X2;
  Tuning_Info.slk_x[3] = RNRInfo.FW_RNR_SPT_X3;
  Tuning_Info.slk_x[4] = RNRInfo.FW_RNR_SPT_X4;

  Tuning_Info.slk_nr_strength[0] = RNRInfo.FW_RNR_SPT_RAT0;
  Tuning_Info.slk_nr_strength[1] = RNRInfo.FW_RNR_SPT_RAT1;
  Tuning_Info.slk_nr_strength[2] = RNRInfo.FW_RNR_SPT_RAT2;
  Tuning_Info.slk_nr_strength[3] = RNRInfo.FW_RNR_SPT_RAT3;
  Tuning_Info.slk_nr_strength[4] = RNRInfo.FW_RNR_SPT_RAT4;

  Tuning_Info.hdr_ratio_th0 = RNRInfo.FW_RNR_NR_RSV1;
  Tuning_Info.hdr_ratio_th1 = RNRInfo.FW_RNR_NR_RSV2;
  Tuning_Info.hdr_ratio_max_nr_strenth = RNRInfo.FW_RNR_NR_RSV3;
}

uint32_t AppRNR::Get_nearest_sensor_gain_id(const uint32_t sensor_gain) {
  int min_diff = INT_MAX;
  int min_id = -1;

  int sensor_gain_list[10] = {1024,  2048,  4096,  8192,  16384,
                              24576, 32768, 40960, 49152, 65536};

  for (int k = 0; k < 10; k++) {
    if (abs(static_cast<int>(sensor_gain) - sensor_gain_list[k]) < min_diff) {
      min_id = k;
      min_diff = abs(static_cast<int>(sensor_gain) - sensor_gain_list[k]);
    }
  }

  return (uint32_t)min_id;
}

void AppRNR::Get_Poisson_Gaussian_parameters(double& noise_a1,
                                             double& noise_a0,
                                             const uint32_t gain) {
  noise_a1 =
      VST_Info.model_a1[1] * static_cast<double>(gain) / AE_SENSOR_GAIN_BASE +
      VST_Info.model_a1[0];
  noise_a0 =
      VST_Info.model_a0[1] * static_cast<double>(gain) / AE_SENSOR_GAIN_BASE +
      VST_Info.model_a0[0];
}

void AppRNR::Get_VST_approx_parameters(uint32_t& vst_std,
                                       int& vst_a2,
                                       uint32_t& vst_offset,
                                       uint32_t& vst_range,
                                       const uint32_t sensor_gain,
                                       const uint32_t sensor_gain_id) {
  double vst_a1, vst_a0;

  if (VST_Info.vst_mode == 0) {
    Get_Poisson_Gaussian_parameters(vst_a1, vst_a0, sensor_gain);

    // align to 16-bit parameter
    vst_a1 = vst_a1 * 65535;
    vst_a0 = vst_a0 * 4294836225;  // 4294836225 = 65535^2

    vst_a2 = static_cast<int>(3. * vst_a1 / 8. + (vst_a0 / vst_a1) + 0.5);

    // prevent a2 being too small (when it's negative) that intensities
    // near OB level would be clipped
    // vst_a2 = std::max(vst_a2, inParams.vst_a2_min);

    if (vst_a2 >= 0) {
      vst_offset =
          static_cast<uint32_t>(2 * sqrt(static_cast<double>(vst_a2)) /
              sqrt(static_cast<double>(vst_a1)) + 0.5);

      vst_range = static_cast<uint32_t>(
        2 * (sqrt(65535. + vst_a2) - sqrt(static_cast<double>(vst_a2))) /
        sqrt(vst_a1) + 0.5);

      vst_std = static_cast<uint32_t>(65535. / vst_range + 0.5);
    } else {
      vst_offset = 0;   // vst_offset = VST(0)

      vst_range =
          static_cast<uint32_t>(2 * sqrt(65535 + vst_a2) / sqrt(vst_a1) + 0.5);

      vst_std = static_cast<uint32_t>(65535. / vst_range + 0.5);
    }
  } else {
    vst_a2 = VST_Info.model[sensor_gain_id].a2;

    vst_offset = VST_Info.model[sensor_gain_id].offset;

    vst_range = VST_Info.model[sensor_gain_id].range;

    vst_std = VST_Info.model[sensor_gain_id].vst_std;
  }
}

void AppRNR::Set_VST_HW_parameters(const int32_t vst_a2,
                                   const uint32_t vst_offset,
                                   const uint32_t vst_range) {
  const vector<int> PW_SQRT_X = {0,     55,    416,   1156,  2608,  4008,
                                 7214,  8864,  11712, 15276, 22101, 26185,
                                 31425, 35648, 52341, 65512, 65535};

  const vector<double> PW_SQRT_Y = {
      0,          8.73853622, 20.9845696, 34.6481138, 51.4287707, 63.6636149,
      85.3772155, 94.2354641, 108.370154, 123.926256, 148.987986, 161.897522,
      177.268386, 189.386056, 229.386018, 255.024984, 255.998047};

  const uint32_t PRECISION_FACTOR = 1 << VST_SLOPE_PRECISION_BITS;

  const int MAX_VST_VAL = 65535;

  int x_new, y_new;

  if (vst_a2 >= 0) {
    HW_VST_LUT.VST_X[0] = 0;
    HW_VST_LUT.VST_Y[0] = 0;

    int q = 1;
    for (int k = q; k < 16; k++) {
        if (PW_SQRT_X[k] <= vst_a2 || PW_SQRT_Y[k] <= vst_offset)
          q++;
    }

    HAL_LLD2_IF(m_logLevel, "[%s][Set_VST_HW_param] seg (q): (%d)\n",
             LOG_TAG, q);

    HW_VST_LUT.VST_X[q] = PW_SQRT_X[q] - vst_a2;  // > 0
    HW_VST_LUT.VST_Y[q] = std::min(static_cast<uint32_t>(MAX_VST_VAL),
                   static_cast<uint32_t>(MAX_VST_VAL *
                   (PW_SQRT_Y[q] - vst_offset) / vst_range + 0.5));

    // interpolate (q - 1) points between 0 and q-th point
    // linear interpolation between
    // (0, 0) and (break_x[q], break_y[q])
    double inc_x = static_cast<double>(HW_VST_LUT.VST_X[q]) / q;
    double inc_y = static_cast<double>(HW_VST_LUT.VST_Y[q]) / q;
    for (int k = 1; k < q; k++) {
      HW_VST_LUT.VST_X[k] =
                  static_cast<uint32_t>(HW_VST_LUT.VST_X[k - 1] + inc_x + 0.5);
      HW_VST_LUT.VST_Y[k] =
                  static_cast<uint32_t>(HW_VST_LUT.VST_Y[k - 1] + inc_y + 0.5);
    }

    for (int k = q + 1; k < 16; k++) {
      x_new = PW_SQRT_X[k] - vst_a2;
      y_new = static_cast<uint32_t>
              (MAX_VST_VAL * (PW_SQRT_Y[k] - vst_offset) / vst_range + 0.5);
      if (x_new >= MAX_VST_VAL || y_new >= MAX_VST_VAL) {
        // linear interpolation between
        // (break_x[k-1], break_y[k-1]) and (65535, 65535)
        double inc_x = (MAX_VST_VAL - HW_VST_LUT.VST_X[k - 1]) / (17. - k);
        double inc_y = (MAX_VST_VAL - HW_VST_LUT.VST_Y[k - 1]) / (17. - k);

        for (int p = k; p < 16; p++) {
          HW_VST_LUT.VST_X[p] =
            static_cast<uint32_t>(HW_VST_LUT.VST_X[p - 1] + inc_x + 0.5);
          HW_VST_LUT.VST_Y[p] =
            static_cast<uint32_t>(HW_VST_LUT.VST_Y[p - 1] + inc_y + 0.5);
        }

        break;
      } else {
        HW_VST_LUT.VST_X[k] = x_new;
        HW_VST_LUT.VST_Y[k] = y_new;
      }
    }
  } else {
    for (int k = 0; k < 16; k++) {
      x_new = PW_SQRT_X[k] - vst_a2;
      y_new = static_cast<uint32_t>
           (MAX_VST_VAL * (PW_SQRT_Y[k] - vst_offset) / vst_range + 0.5);

      if (x_new >= MAX_VST_VAL || y_new >= MAX_VST_VAL) {
        if (k == 0) {
            HAL_LLE2_IF(m_logLevel,
                "[%s] Error: Set_VST_HW_parameters (k == 0)\n", LOG_TAG);
            // something wrong, show error message, set default and stop
             for (int q = 0; q < 16; q++) {
               HW_VST_LUT.VST_X[q] = PW_SQRT_X[q];
               HW_VST_LUT.VST_Y[q] = static_cast<uint32_t>
                 (MAX_VST_VAL * (PW_SQRT_Y[q] - vst_offset) / vst_range + 0.5);
             }
             break;
         }
         // linear interpolation between
         // (break_x[k-1], break_y[k-1]) and (65535, 65535)
         double inc_x = (MAX_VST_VAL - HW_VST_LUT.VST_X[k - 1]) / (17. - k);
         double inc_y = (MAX_VST_VAL - HW_VST_LUT.VST_Y[k - 1]) / (17. - k);

         for (int p = k; p < 16; p++) {
             HW_VST_LUT.VST_X[p] =
                static_cast<uint32_t>(HW_VST_LUT.VST_X[p - 1] + inc_x + 0.5);
             HW_VST_LUT.VST_Y[p] =
                static_cast<uint32_t>(HW_VST_LUT.VST_Y[p - 1] + inc_y + 0.5);
         }

         break;
      } else {
         HW_VST_LUT.VST_X[k] = x_new;
         HW_VST_LUT.VST_Y[k] = y_new;
      }
    }
  }

  HW_VST_LUT.VST_X[0] = 0;
  HW_VST_LUT.VST_Y[0] = 0;
  HW_VST_LUT.VST_X[16] = 65535;
  HW_VST_LUT.VST_Y[16] = 65535;

  // Slope of the first segment: ensure the slope does not exceed Q5.13
  if ((HW_VST_LUT.VST_Y[1] - HW_VST_LUT.VST_Y[0]) >=
      ((HW_VST_LUT.VST_X[1] - HW_VST_LUT.VST_X[0]) << 5))

    HW_VST_LUT.VST_X[0] = static_cast<uint32_t>(
        HW_VST_LUT.VST_X[1] -
        (HW_VST_LUT.VST_Y[1] - HW_VST_LUT.VST_Y[0]) / 31.9921875);

  for (int k = 0; k < 16; k++) {
    HW_VST_LUT.fwd_slope[k] = static_cast<int32_t>(
        static_cast<double>(PRECISION_FACTOR) *
            (HW_VST_LUT.VST_Y[k + 1] - HW_VST_LUT.VST_Y[k]) /
            (HW_VST_LUT.VST_X[k + 1] - HW_VST_LUT.VST_X[k]) +
        0.5);
    HW_VST_LUT.inv_slope[k] = static_cast<int32_t>(
        static_cast<double>(PRECISION_FACTOR) *
            (HW_VST_LUT.VST_X[k + 1] - HW_VST_LUT.VST_X[k]) /
            (HW_VST_LUT.VST_Y[k + 1] - HW_VST_LUT.VST_Y[k]) +
        0.5);

    HW_VST_LUT.fwd_slope[k] = std::min(HW_VST_LUT.fwd_slope[k], MAX_VST_SLOPE);
    HW_VST_LUT.inv_slope[k] = std::min(HW_VST_LUT.inv_slope[k], MAX_IVST_SLOPE);

    HAL_LLD2_IF(m_logLevel, "[%s][Set_VST_HW_param] (%d, %d)\n",
        LOG_TAG, HW_VST_LUT.VST_X[k], HW_VST_LUT.VST_Y[k]);
  }

  for (int k = 0; k < 10; k++) {
    HW_VST_LUT.IVST_X[k] = HW_VST_LUT.VST_Y[k];
    HW_VST_LUT.IVST_Y[k] = HW_VST_LUT.VST_X[k];
  }
}

void AppRNR::Set_LCC_parameters(const uint32_t base_std,
                                const uint16_t chroma_nr_strength) {
  const float std_gain[3] = {0.375, 0.265, 0.626};
  const float shrinkage_gain[5] = {26.06044, 19.37167, 9.739394, 6.225468,
                                   1.436564};
  const uint32_t SHRINKAGE_PRECISION_BASE = 1 << SHRINKAGE_wi_PRECISION_BITS;
  const uint32_t SHRINKAGE_SLOPE_PRECISION_BASE =
      1 << SHRINKAGE_SLOPE_PRECISION_BITS;

  float shrinkage_s, slk_slp[4] = { 0 };

  const uint8_t* slk_x = Tuning_Info.slk_x;
  const uint8_t* slk_nr_strength = Tuning_Info.slk_nr_strength;

  // Set chroma denoising parameters
  HW_LC_TH[0] = static_cast<uint16_t>(std::min(65535.,
      base_std * std_gain[2] * chroma_nr_strength
      / CHROMA_NR_STRENGTH_BASE + 0.5));
  HW_LC_TH[1] = static_cast<uint16_t>(std::min(65535.,
      base_std * std_gain[0] * chroma_nr_strength
      / CHROMA_NR_STRENGTH_BASE + 0.5));
  HW_LC_TH[2] = static_cast<uint16_t>(std::min(65535.,
      base_std * std_gain[1] * chroma_nr_strength
      / CHROMA_NR_STRENGTH_BASE + 0.5));

  HAL_LLD2_IF(m_logLevel, "[%s][Set_LCC_params] LCC: (%d, %d, %d)\n", LOG_TAG,
      HW_LC_TH[0], HW_LC_TH[1], HW_LC_TH[2]);

  // Set luma shrinkage parameters
  if (Tuning_Info.slk_en != 0) {
    for (int idx = 0; idx < 4; idx++) {
      slk_slp[idx] =
          static_cast<float>(slk_nr_strength[idx + 1] - slk_nr_strength[idx]) /
          (slk_x[idx + 1] - slk_x[idx]) / SLK_STRENGTH_BASE;
    }
  }

  HAL_LLD2_IF(m_logLevel, "[%s][Set_LCC_params] slk x: (%d, %d, %d, %d, %d)\n",
      LOG_TAG, slk_x[0], slk_x[1], slk_x[2], slk_x[3], slk_x[4]);

  for (int k = 0; k < 5; k++) {
    shrinkage_s = shrinkage_gain[k] * base_std * SHRINKAGE_PRECISION_BASE;

  HAL_LLD2_IF(m_logLevel, "[%s][Set_LCC_params] Shrinkage[%d]: %f\n",
                 LOG_TAG, k, shrinkage_s);

    if (Tuning_Info.slk_en == 0) {
      for (int idx = 0; idx < 5; idx++) {
        HW_GN_X[k][idx] = slk_x[idx];
        HW_GN_Y[k][idx] =
            static_cast<uint32_t>(shrinkage_s + 0.5);
      }
      HW_GN_SLP[k][0] = HW_GN_SLP[k][1] = HW_GN_SLP[k][2] = HW_GN_SLP[k][3] = 0;
    } else {
      for (int idx = 0; idx < 5; idx++) {
        HW_GN_X[k][idx] = slk_x[idx];
        HW_GN_Y[k][idx] = static_cast<uint32_t>(
            shrinkage_s * slk_nr_strength[idx] / SLK_STRENGTH_BASE + 0.5);
      }

      for (int idx = 0; idx < 4; idx++) {
        HW_GN_SLP[k][idx] = static_cast<uint32_t>(
            shrinkage_s * slk_slp[idx] * SHRINKAGE_SLOPE_PRECISION_BASE + 0.5);
      }
    }
  }
}

void AppRNR::Estimate_NR_strength(uint16_t& nr_strength,
                                  const double target_noise_level,
                                  const double current_noise_level) {
  double est_strength;
  uint16_t rat;

  if (target_noise_level >= current_noise_level) {
    // target noise level is higher than the current one, no denoising
    nr_strength = 0;
    Estimated_NoiseRatio = NOISE_RATIO_BASE;
  } else {
    // let sigma1 = the expected noise level when RNR is at 1x strength
    // sigma1 = (current_noise_level *
    //          Tuning_Info.reduction_ratio +
    //                  (1 << (NOISE_RATIO_BITS - 1))) >> NOISE_RATIO_BITS
    // target_strength = (current_noise_level - target_noise_level) /
    //                                      (current_noise_level - sigma1)
    // target_strength = (current_noise_level - target_noise_level) /
    //                                          current_noise_level /
    //              ((1 << NOISE_RATIO_BITS)- Tuning_Info.reduction_ratio)
    // strength = (sigma_current - sigma_target) /
    //                                           (sigma_current - sigma_1)
    rat = NOISE_RATIO_BASE - Tuning_Info.reduction_ratio;

    est_strength =
        static_cast<double>(current_noise_level - target_noise_level) /
        (current_noise_level * rat) * NOISE_RATIO_BASE;

    Estimated_NoiseRatio = static_cast<uint16_t>(
      std::max<double>(0, NOISE_RATIO_BASE - est_strength * rat + 0.5));

    // to fixed point representation
    nr_strength = static_cast<uint16_t>
        (est_strength * LUMA_NR_STRENGTH_BASE + 0.5);
  }
}

float AppRNR::NR_strength_by_HDR_ratio(const uint32_t hdr_ratio) {
  float nr_strength = 1;

  uint32_t& t0 = Tuning_Info.hdr_ratio_th0;
  uint32_t& t1 = Tuning_Info.hdr_ratio_th1;
  float max_strength = static_cast<float>
           (Tuning_Info.hdr_ratio_max_nr_strenth) / LUMA_NR_STRENGTH_BASE;

  float slope;
  int x;

  if (Tuning_Info.vhdr_use_hdr_ratio) {
     x = hdr_ratio - t0;

     if (x > 0) {
        slope = static_cast<float>(max_strength - 1) / (t1 - t0);

        nr_strength = std::min(1.f + slope * x, max_strength);
     }
  }

  return nr_strength;
}

uint32_t AppRNR::Aggregate_VHDR_NR_strength(const uint32_t base_strength,
    const uint32_t exposure_strength,
    const uint32_t hdr_ratio) {
  float nr_strength = static_cast<float>(base_strength)/ LUMA_NR_STRENGTH_BASE;

  float nr_strength_exp = static_cast<float>(exposure_strength)
                                                       / LUMA_NR_STRENGTH_BASE;
  float nr_strength_hdr = NR_strength_by_HDR_ratio(hdr_ratio);

  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Aggregate NR strength: (%f, %f, %f)\n",
      LOG_TAG, nr_strength, nr_strength_exp, nr_strength_hdr);

  nr_strength = nr_strength * nr_strength_exp * nr_strength_hdr
                                                       * LUMA_NR_STRENGTH_BASE;
  return static_cast<uint32_t>(nr_strength + 0.5);
}

void AppRNR::Set_non_VHDR_mode_registers() {
  // Non-VHDR mode: always assume 1 exposure
  const uint8_t exposure_id = 0;

  uint32_t sensor_gain, sensor_gain_id;

  int vst_a2;
  uint32_t vst_offset, vst_range;
  uint32_t vst_std, effective_std;

  uint32_t bpp_scale_down_factor;
  uint32_t chroma_nr_strength;

  sensor_gain = AE_Info.EXP_info[exposure_id].Sensor_Gain;

  sensor_gain_id = Get_nearest_sensor_gain_id(sensor_gain);

  HAL_LLD2_IF(m_logLevel, "[%s][Non_VHDR] Sensor gain: %d (%d)\n",
                                        LOG_TAG, sensor_gain, sensor_gain_id);

  Get_VST_approx_parameters(vst_std, vst_a2, vst_offset, vst_range, sensor_gain,
                            sensor_gain_id);

  Set_VST_HW_parameters(vst_a2, vst_offset, vst_range);

  // VST is conducted at 16bpp, scale down the vst_std to match the
  // input image bpp
  bpp_scale_down_factor = static_cast<uint32_t>(pow(2, 16 - bit_depth[0]));

  HAL_LLD2_IF(m_logLevel, "[%s][Non_VHDR] BPP down factor: %d\n",
                                            LOG_TAG, bpp_scale_down_factor);

  effective_std = static_cast<uint32_t>(
      static_cast<double>(vst_std) *
          Tuning_Info.nr_strength[sensor_gain_id].luma_strength /
          (bpp_scale_down_factor << LUMA_NR_STRENGTH_BITS) +
      0.5);

  chroma_nr_strength = Tuning_Info.nr_strength[sensor_gain_id].chroma_strength;

  if (sensor_gain > Tuning_Info.chroma_nr_sensor_gain_th)

    chroma_nr_strength = (chroma_nr_strength * Tuning_Info.chroma_nr_strength +
                          (1 << (CHROMA_NR_STRENGTH_BITS - 1))) >>
                         CHROMA_NR_STRENGTH_BITS;

  HAL_LLD2_IF(m_logLevel, "[%s][Non_VHDR] Chroma NR strength: %d\n",
            LOG_TAG, chroma_nr_strength);

  Set_LCC_parameters(effective_std, chroma_nr_strength);

  Estimated_NoiseRatio =
      Estimate_NR_ratio(Tuning_Info.nr_strength[sensor_gain_id].luma_strength);
}

void AppRNR::Set_VHDR_mode_registers() {
  uint8_t SE_frame_id;
  uint8_t exposure_id, SE_exposure_id;

  uint32_t sensor_gain, sensor_gain_id;

  int vst_a2;
  uint32_t vst_offset, vst_range;
  uint32_t vst_std, effective_std;
  uint16_t effective_nr_strength;

  uint32_t bpp_scale_down_factor;
  uint32_t chroma_nr_strength;

  // set exposure_id and SE_frame_id according to sensor feature mode
  switch (sensorFeatureMode) {
  case SFM_ms_2exp_se_ne:
  case SFM_stg_2exp_ne_se:
  case SFM_stg_3exp_ne_me_se:
  case SFM_fc_2exp_quad:
  case SFM_fc_3exp_quad:
  case SFM_fmtfc_2exp_ne_se:
  case SFM_fmtfc_3exp_ne_me_se:
  case SFM_ms_2exp_ne_se:
  case SFM_dcg_2exp_hcg_lcg:
  case SFM_dcg_3exp_hcg_lcg_sge:
      exposure_id = target_frame_id;
      SE_exposure_id = num_of_frames - 1;
      HAL_LLD2_IF(m_logLevel,
          "[%s][VHDR] Exposure numbers == Frame numbers\n", LOG_TAG);
      break;
  case SFM_dcg_3exp_dcg12_sge:
  case SFM_dcg_3exp_dcg14_sge:
      if (target_frame_id == 0)
          exposure_id = 0;
      else
          exposure_id = 2;
      SE_exposure_id = 2;
      HAL_LLD2_IF(m_logLevel,
          "[%s][VHDR] 3exp, 2frm: Sensor merge E0 and E1\n", LOG_TAG);
      break;
  case SFM_qdo14_4exp_mqd12_mqd12:
  case SFM_qdo14_4exp_mqd14_mqd14:
      if (target_frame_id == 0)
          exposure_id = 0;
      else
          exposure_id = 2;
      SE_exposure_id = 2;
      HAL_LLD2_IF(m_logLevel,
          "[%s][VHDR] 4exp, 2frm: Sensor merge (E0, E1) and (E2, E3)\n",
                                                                      LOG_TAG);
      break;
  default:
      HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Unmatched feature mode\n", LOG_TAG);
      exposure_id = target_frame_id;
      SE_exposure_id = num_of_frames - 1;
  }

  SE_frame_id = num_of_frames - 1;

  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Target exposure id: %d\n",
                                                         LOG_TAG, exposure_id);
  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] SE exposure id: %d\n",
                                                      LOG_TAG, SE_exposure_id);
  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] SE frame id: %d\n",
                                                         LOG_TAG, SE_frame_id);

  // VST is conducted at 16bpp, scale down the vst_std to match the input
  // image bpp
  bpp_scale_down_factor =
              static_cast<uint32_t>(pow(2, 16 - bit_depth[target_frame_id]));

  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] BPP down factor: %d\n",
   LOG_TAG, bpp_scale_down_factor);

  sensor_gain = AE_Info.EXP_info[exposure_id].Sensor_Gain;

  sensor_gain_id = Get_nearest_sensor_gain_id(sensor_gain);

  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Sensor gain: %d (%d)\n",
                                         LOG_TAG, sensor_gain, sensor_gain_id);

  Get_VST_approx_parameters(vst_std, vst_a2, vst_offset, vst_range, sensor_gain,
                            sensor_gain_id);

  Set_VST_HW_parameters(vst_a2, vst_offset, vst_range);

  // Independent mode or current frame is SE; denoise SE by using the
  // maximum appropriate strength
  effective_nr_strength = Aggregate_VHDR_NR_strength(
      Tuning_Info.nr_strength[sensor_gain_id].luma_strength,
      Tuning_Info.nr_strength[sensor_gain_id].luma_strength_E[target_frame_id],
      AE_Info.HDR_ratio[0][exposure_id]);

  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Effective NR strength: %d\n",
      LOG_TAG, effective_nr_strength);

  if (Tuning_Info.vhdr_nr_mode == 1 && target_frame_id != SE_frame_id) {
    double vst_a1[2], vst_a0[2];
    uint32_t SE_sensor_gain_id = 0;
    double noise_level[2];
    double hdr_gain;
    uint16_t SE_effective_nr_strength;
    const double nominal_ob = 0.0625;  // 64/1024
    const double ref_intensity = 0.5;
    double SE_ref_intensity, C_ref_intensity;

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Auto adjustment On\n", LOG_TAG);

    // scale denoising strength according to SE
    // 1. Obtain the noise model of the current frame and the model of the
    //    SE frame
    if (VST_Info.vst_mode == 0) {
      Get_Poisson_Gaussian_parameters(vst_a1[1], vst_a0[1], sensor_gain);
      Get_Poisson_Gaussian_parameters(
          vst_a1[0], vst_a0[0], AE_Info.EXP_info[SE_exposure_id].Sensor_Gain);
    } else {
      vst_a1[1] = VST_Info.model[sensor_gain_id].a1;
      vst_a0[1] = VST_Info.model[sensor_gain_id].a0;

      SE_sensor_gain_id = Get_nearest_sensor_gain_id(
                                AE_Info.EXP_info[SE_exposure_id].Sensor_Gain);
      vst_a1[0] = VST_Info.model[SE_sensor_gain_id].a1;
      vst_a0[0] = VST_Info.model[SE_sensor_gain_id].a0;
    }

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] VHDR NR Mode: 1\n", LOG_TAG);
    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] SE sensor gain: %d\n", LOG_TAG,
                                AE_Info.EXP_info[SE_exposure_id].Sensor_Gain);
    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] SE sensor gain id: %d\n", LOG_TAG,
                                                           SE_sensor_gain_id);
    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Target noise: (%f, %f)\n", LOG_TAG,
        vst_a1[1], vst_a0[1]);
    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] SE noise: (%f, %f)\n", LOG_TAG,
                                vst_a1[0], vst_a0[0]);

    // 2. Estimate SE's noise level after denoising and applying HDR gain
    //    (ref_std)
    // ratio = LE / SE
    hdr_gain = static_cast<double>(AE_Info.HDR_ratio[0][SE_exposure_id]) /
                                                        AE_EXPOSURE_RATIO_BASE;

    SE_ref_intensity = (ref_intensity - nominal_ob) / hdr_gain + nominal_ob;

    noise_level[0] = sqrt(vst_a1[0] * SE_ref_intensity + vst_a0[0]);

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] SE HDR gain: %f\n", LOG_TAG, hdr_gain);
    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] SE ref. intensity: %f\n", LOG_TAG,
                                                            SE_ref_intensity);

    SE_effective_nr_strength = Aggregate_VHDR_NR_strength(
        Tuning_Info.nr_strength[SE_sensor_gain_id].luma_strength,
        Tuning_Info.nr_strength[SE_sensor_gain_id].luma_strength_E[SE_frame_id],
        AE_Info.HDR_ratio[0][SE_exposure_id]);

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Effective SE strength: %d\n", LOG_TAG,
        SE_effective_nr_strength);

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Init. SE noise level: %f\n", LOG_TAG,
                                                             noise_level[0]);

    noise_level[0] =
      noise_level[0] * Estimate_NR_ratio(SE_effective_nr_strength)
        * hdr_gain / NOISE_RATIO_BASE;

    // 3. Obtain the noise level of the current frame before denoising
    // ratio = LE / current exposure
    if (exposure_id == 0)
        hdr_gain = 1;
    else
        hdr_gain = static_cast<double>(AE_Info.HDR_ratio[0][exposure_id]) /
                                                        AE_EXPOSURE_RATIO_BASE;

    C_ref_intensity = (ref_intensity - nominal_ob) / hdr_gain + nominal_ob;

    noise_level[1] =
        sqrt(vst_a1[1] * C_ref_intensity + vst_a0[1]) * hdr_gain;

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Target HDR gain: %f\n",
                                                            LOG_TAG, hdr_gain);
    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Target intensity: %f\n",
                                                     LOG_TAG, C_ref_intensity);

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Noise level (src, dst): (%f, %f)\n",
        LOG_TAG, noise_level[1], noise_level[0]);

    // 4. Calculate the reducation ratio to match the noise level of the
    //    denoised SE, and derive the denoising strength
    Estimate_NR_strength(effective_nr_strength, noise_level[0], noise_level[1]);

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Auto refined NR strength: %d (%f)\n",
        LOG_TAG, effective_nr_strength,
        static_cast<float>(effective_nr_strength) / LUMA_NR_STRENGTH_BASE);
  }

  // Compute the NR ratio
  Estimated_NoiseRatio = Estimate_NR_ratio(effective_nr_strength);

  chroma_nr_strength = Tuning_Info.nr_strength[sensor_gain_id].chroma_strength;

  chroma_nr_strength = ((chroma_nr_strength *
    Tuning_Info.nr_strength[sensor_gain_id].chroma_strength_E[target_frame_id])
      + (CHROMA_NR_STRENGTH_BASE >> 1)) >> CHROMA_NR_STRENGTH_BITS;

  if (sensor_gain > Tuning_Info.chroma_nr_sensor_gain_th)

    chroma_nr_strength = (chroma_nr_strength * Tuning_Info.chroma_nr_strength +
                          (1 << (CHROMA_NR_STRENGTH_BITS - 1))) >>
                         CHROMA_NR_STRENGTH_BITS;

  effective_std = static_cast<uint32_t>(
      static_cast<double>(vst_std) * effective_nr_strength /
          (bpp_scale_down_factor << LUMA_NR_STRENGTH_BITS) + 0.5);

  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] STD: (%d, %d)\n", LOG_TAG,
                                                      vst_std, effective_std);

  HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Chroma NR strength: %d\n",
            LOG_TAG, chroma_nr_strength);

  Set_LCC_parameters(effective_std, chroma_nr_strength);
}

void AppRNR::Set_transparent_mode_registers() {
  const uint16_t pts[17] = {0,     4096,  8192,  12288, 16384, 20480,
                            24576, 28672, 32768, 36864, 40960, 45056,
                            49152, 53248, 57344, 61440, 65535};
  const uint32_t const_slope = (1 << VST_SLOPE_PRECISION_BITS);

  HW_TRANSPARENT_MODE_EN = 1;

  for (int k = 0; k < 17; k++) {
    HW_VST_LUT.VST_X[k] = pts[k];
    HW_VST_LUT.VST_Y[k] = pts[k];

    if (k < 10) {
      HW_VST_LUT.IVST_X[k] = pts[k];
      HW_VST_LUT.IVST_Y[k] = pts[k];
    }
  }

  fill_n(HW_VST_LUT.fwd_slope, 16, const_slope);
  fill_n(HW_VST_LUT.inv_slope, 16, const_slope);
}

#define WriteBack_variaible_array_mapping(dst, src, index) \
  dst##index = src[index];

#define WriteBack_VST_Control_Points(dst, src)                                \
  {                                                                           \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 0)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 0)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 1)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 1)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 2)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 2)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 3)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 3)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 4)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 4)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 5)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 5)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 6)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 6)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 7)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 7)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 8)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 8)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 9)                  \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 9)                  \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 10)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 10)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 11)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 11)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 12)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 12)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 13)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 13)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 14)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 14)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 15)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 15)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.VST_X, 16)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.VST_Y, 16)                 \
  }

#define WriteBack_IVST_Control_Points(dst, src)                               \
  {                                                                           \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 0)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 0)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 1)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 1)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 2)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 2)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 3)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 3)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 4)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 4)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 5)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 5)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 6)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 6)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 7)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 7)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 8)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 8)                 \
    WriteBack_variaible_array_mapping(dst##_X, src.IVST_X, 9)                 \
    WriteBack_variaible_array_mapping(dst##_Y, src.IVST_Y, 9)                 \
  }

#define WriteBack_VST_SLPS(dst, src)                                          \
  {                                                                           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 0)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 0)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 1)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 1)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 2)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 2)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 3)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 3)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 4)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 4)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 5)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 5)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 6)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 6)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 7)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 7)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 8)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 8)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 9)            \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 9)           \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 10)           \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 10)          \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 11)           \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 11)          \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 12)           \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 12)          \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 13)           \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 13)          \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 14)           \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 14)          \
    WriteBack_variaible_array_mapping(dst##_SLP, src.fwd_slope, 15)           \
    WriteBack_variaible_array_mapping(dst##_ISLP, src.inv_slope, 15)          \
  }

#define WriteBack_Shrinkage_Table(dst, src, index)                            \
  {                                                                           \
    WriteBack_variaible_array_mapping(dst##index##_X, src##_X[index], 0)      \
    WriteBack_variaible_array_mapping(dst##index##_Y, src##_Y[index], 0)      \
    WriteBack_variaible_array_mapping(dst##index##_X, src##_X[index], 1)      \
    WriteBack_variaible_array_mapping(dst##index##_Y, src##_Y[index], 1)      \
    WriteBack_variaible_array_mapping(dst##index##_X, src##_X[index], 2)      \
    WriteBack_variaible_array_mapping(dst##index##_Y, src##_Y[index], 2)      \
    WriteBack_variaible_array_mapping(dst##index##_X, src##_X[index], 3)      \
    WriteBack_variaible_array_mapping(dst##index##_Y, src##_Y[index], 3)      \
    WriteBack_variaible_array_mapping(dst##index##_X, src##_X[index], 4)      \
    WriteBack_variaible_array_mapping(dst##index##_Y, src##_Y[index], 4)      \
    WriteBack_variaible_array_mapping(dst##index##_SLP, src##_SLP[index], 0)  \
    WriteBack_variaible_array_mapping(dst##index##_SLP, src##_SLP[index], 1)  \
    WriteBack_variaible_array_mapping(dst##index##_SLP, src##_SLP[index], 2)  \
    WriteBack_variaible_array_mapping(dst##index##_SLP, src##_SLP[index], 3)  \
  }

void AppRNR::WriteBackReg(void* pRNR_Output, const int output_type) {
#if EN_RNR_R1 || EN_RNR_R2 || EN_RNR_R3 || EN_RNR_T1
  if (output_type == -1) {
    RNR_OUTPUT_STRUCT& out = *reinterpret_cast<RNR_OUTPUT_STRUCT*>(pRNR_Output);
    out.RNR_TH_L = HW_LC_TH[0];
    out.RNR_TH_C1 = HW_LC_TH[1];
    out.RNR_TH_C2 = HW_LC_TH[2];

    WriteBack_VST_Control_Points(out.RNR_VST, HW_VST_LUT);
    WriteBack_IVST_Control_Points(out.RNR_IVST, HW_VST_LUT);

    WriteBack_VST_SLPS(out.RNR_VST, HW_VST_LUT);

    WriteBack_Shrinkage_Table(out.RNR_GN, HW_GN, 0);
    WriteBack_Shrinkage_Table(out.RNR_GN, HW_GN, 1);
    WriteBack_Shrinkage_Table(out.RNR_GN, HW_GN, 2);
    WriteBack_Shrinkage_Table(out.RNR_GN, HW_GN, 3);
    WriteBack_Shrinkage_Table(out.RNR_GN, HW_GN, 4);

    out.RNR_TRANSPARENT_MODE_EN = HW_TRANSPARENT_MODE_EN;
    out.RNR_SLK_EN = HW_SLK_EN;

    out.RNR_NR_RATIO = Estimated_NoiseRatio;
  } else if (output_type == 0) {
    mtk_cam_uapi_regmap_raw_rnr& out =
        *reinterpret_cast<mtk_cam_uapi_regmap_raw_rnr*>(pRNR_Output);
    out.RNR_NR_TH0.bits.RNR_TH_L = HW_LC_TH[0];
    out.RNR_NR_TH0.bits.RNR_TH_C1 = HW_LC_TH[1];
    out.RNR_NR_TH1.bits.RNR_TH_C2 = HW_LC_TH[2];
    out.RNR_VST_PT00.bits.RNR_VST_X0 = HW_VST_LUT.VST_X[0];
    out.RNR_VST_PT00.bits.RNR_VST_Y0 = HW_VST_LUT.VST_Y[0];
    out.RNR_VST_PT01.bits.RNR_VST_X1 = HW_VST_LUT.VST_X[1];
    out.RNR_VST_PT01.bits.RNR_VST_Y1 = HW_VST_LUT.VST_Y[1];
    out.RNR_VST_PT02.bits.RNR_VST_X2 = HW_VST_LUT.VST_X[2];
    out.RNR_VST_PT02.bits.RNR_VST_Y2 = HW_VST_LUT.VST_Y[2];
    out.RNR_VST_PT03.bits.RNR_VST_X3 = HW_VST_LUT.VST_X[3];
    out.RNR_VST_PT03.bits.RNR_VST_Y3 = HW_VST_LUT.VST_Y[3];
    out.RNR_VST_PT04.bits.RNR_VST_X4 = HW_VST_LUT.VST_X[4];
    out.RNR_VST_PT04.bits.RNR_VST_Y4 = HW_VST_LUT.VST_Y[4];
    out.RNR_VST_PT05.bits.RNR_VST_X5 = HW_VST_LUT.VST_X[5];
    out.RNR_VST_PT05.bits.RNR_VST_Y5 = HW_VST_LUT.VST_Y[5];
    out.RNR_VST_PT06.bits.RNR_VST_X6 = HW_VST_LUT.VST_X[6];
    out.RNR_VST_PT06.bits.RNR_VST_Y6 = HW_VST_LUT.VST_Y[6];
    out.RNR_VST_PT07.bits.RNR_VST_X7 = HW_VST_LUT.VST_X[7];
    out.RNR_VST_PT07.bits.RNR_VST_Y7 = HW_VST_LUT.VST_Y[7];
    out.RNR_VST_PT08.bits.RNR_VST_X8 = HW_VST_LUT.VST_X[8];
    out.RNR_VST_PT08.bits.RNR_VST_Y8 = HW_VST_LUT.VST_Y[8];
    out.RNR_VST_PT09.bits.RNR_VST_X9 = HW_VST_LUT.VST_X[9];
    out.RNR_VST_PT09.bits.RNR_VST_Y9 = HW_VST_LUT.VST_Y[9];
    out.RNR_VST_PT10.bits.RNR_VST_X10 = HW_VST_LUT.VST_X[10];
    out.RNR_VST_PT10.bits.RNR_VST_Y10 = HW_VST_LUT.VST_Y[10];
    out.RNR_VST_PT11.bits.RNR_VST_X11 = HW_VST_LUT.VST_X[11];
    out.RNR_VST_PT11.bits.RNR_VST_Y11 = HW_VST_LUT.VST_Y[11];
    out.RNR_VST_PT12.bits.RNR_VST_X12 = HW_VST_LUT.VST_X[12];
    out.RNR_VST_PT12.bits.RNR_VST_Y12 = HW_VST_LUT.VST_Y[12];
    out.RNR_VST_PT13.bits.RNR_VST_X13 = HW_VST_LUT.VST_X[13];
    out.RNR_VST_PT13.bits.RNR_VST_Y13 = HW_VST_LUT.VST_Y[13];
    out.RNR_VST_PT14.bits.RNR_VST_X14 = HW_VST_LUT.VST_X[14];
    out.RNR_VST_PT14.bits.RNR_VST_Y14 = HW_VST_LUT.VST_Y[14];
    out.RNR_VST_PT15.bits.RNR_VST_X15 = HW_VST_LUT.VST_X[15];
    out.RNR_VST_PT15.bits.RNR_VST_Y15 = HW_VST_LUT.VST_Y[15];
    out.RNR_VST_PT16.bits.RNR_VST_X16 = HW_VST_LUT.VST_X[16];
    out.RNR_VST_PT16.bits.RNR_VST_Y16 = HW_VST_LUT.VST_Y[16];
    out.RNR_IVST_PT00.bits.RNR_IVST_X0 = HW_VST_LUT.VST_Y[0];
    out.RNR_IVST_PT00.bits.RNR_IVST_Y0 = HW_VST_LUT.VST_X[0];
    out.RNR_IVST_PT01.bits.RNR_IVST_X1 = HW_VST_LUT.VST_Y[1];
    out.RNR_IVST_PT01.bits.RNR_IVST_Y1 = HW_VST_LUT.VST_X[1];
    out.RNR_IVST_PT02.bits.RNR_IVST_X2 = HW_VST_LUT.VST_Y[2];
    out.RNR_IVST_PT02.bits.RNR_IVST_Y2 = HW_VST_LUT.VST_X[2];
    out.RNR_IVST_PT03.bits.RNR_IVST_X3 = HW_VST_LUT.VST_Y[3];
    out.RNR_IVST_PT03.bits.RNR_IVST_Y3 = HW_VST_LUT.VST_X[3];
    out.RNR_IVST_PT04.bits.RNR_IVST_X4 = HW_VST_LUT.VST_Y[4];
    out.RNR_IVST_PT04.bits.RNR_IVST_Y4 = HW_VST_LUT.VST_X[4];
    out.RNR_IVST_PT05.bits.RNR_IVST_X5 = HW_VST_LUT.VST_Y[5];
    out.RNR_IVST_PT05.bits.RNR_IVST_Y5 = HW_VST_LUT.VST_X[5];
    out.RNR_IVST_PT06.bits.RNR_IVST_X6 = HW_VST_LUT.VST_Y[6];
    out.RNR_IVST_PT06.bits.RNR_IVST_Y6 = HW_VST_LUT.VST_X[6];
    out.RNR_IVST_PT07.bits.RNR_IVST_X7 = HW_VST_LUT.VST_Y[7];
    out.RNR_IVST_PT07.bits.RNR_IVST_Y7 = HW_VST_LUT.VST_X[7];
    out.RNR_IVST_PT08.bits.RNR_IVST_X8 = HW_VST_LUT.VST_Y[8];
    out.RNR_IVST_PT08.bits.RNR_IVST_Y8 = HW_VST_LUT.VST_X[8];
    out.RNR_IVST_PT09.bits.RNR_IVST_X9 = HW_VST_LUT.VST_Y[9];
    out.RNR_IVST_PT09.bits.RNR_IVST_Y9 = HW_VST_LUT.VST_X[9];
    out.RNR_VST_SLP00.bits.RNR_VST_SLP0 = HW_VST_LUT.fwd_slope[0];
    out.RNR_VST_SLP00.bits.RNR_VST_ISLP0 = HW_VST_LUT.inv_slope[0];
    out.RNR_VST_SLP01.bits.RNR_VST_SLP1 = HW_VST_LUT.fwd_slope[1];
    out.RNR_VST_SLP01.bits.RNR_VST_ISLP1 = HW_VST_LUT.inv_slope[1];
    out.RNR_VST_SLP02.bits.RNR_VST_SLP2 = HW_VST_LUT.fwd_slope[2];
    out.RNR_VST_SLP02.bits.RNR_VST_ISLP2 = HW_VST_LUT.inv_slope[2];
    out.RNR_VST_SLP03.bits.RNR_VST_SLP3 = HW_VST_LUT.fwd_slope[3];
    out.RNR_VST_SLP03.bits.RNR_VST_ISLP3 = HW_VST_LUT.inv_slope[3];
    out.RNR_VST_SLP04.bits.RNR_VST_SLP4 = HW_VST_LUT.fwd_slope[4];
    out.RNR_VST_SLP04.bits.RNR_VST_ISLP4 = HW_VST_LUT.inv_slope[4];
    out.RNR_VST_SLP05.bits.RNR_VST_SLP5 = HW_VST_LUT.fwd_slope[5];
    out.RNR_VST_SLP05.bits.RNR_VST_ISLP5 = HW_VST_LUT.inv_slope[5];
    out.RNR_VST_SLP06.bits.RNR_VST_SLP6 = HW_VST_LUT.fwd_slope[6];
    out.RNR_VST_SLP06.bits.RNR_VST_ISLP6 = HW_VST_LUT.inv_slope[6];
    out.RNR_VST_SLP07.bits.RNR_VST_SLP7 = HW_VST_LUT.fwd_slope[7];
    out.RNR_VST_SLP07.bits.RNR_VST_ISLP7 = HW_VST_LUT.inv_slope[7];
    out.RNR_VST_SLP08.bits.RNR_VST_SLP8 = HW_VST_LUT.fwd_slope[8];
    out.RNR_VST_SLP08.bits.RNR_VST_ISLP8 = HW_VST_LUT.inv_slope[8];
    out.RNR_VST_SLP09.bits.RNR_VST_SLP9 = HW_VST_LUT.fwd_slope[9];
    out.RNR_VST_SLP09.bits.RNR_VST_ISLP9 = HW_VST_LUT.inv_slope[9];
    out.RNR_VST_SLP10.bits.RNR_VST_SLP10 = HW_VST_LUT.fwd_slope[10];
    out.RNR_VST_SLP10.bits.RNR_VST_ISLP10 = HW_VST_LUT.inv_slope[10];
    out.RNR_VST_SLP11.bits.RNR_VST_SLP11 = HW_VST_LUT.fwd_slope[11];
    out.RNR_VST_SLP11.bits.RNR_VST_ISLP11 = HW_VST_LUT.inv_slope[11];
    out.RNR_VST_SLP12.bits.RNR_VST_SLP12 = HW_VST_LUT.fwd_slope[12];
    out.RNR_VST_SLP12.bits.RNR_VST_ISLP12 = HW_VST_LUT.inv_slope[12];
    out.RNR_VST_SLP13.bits.RNR_VST_SLP13 = HW_VST_LUT.fwd_slope[13];
    out.RNR_VST_SLP13.bits.RNR_VST_ISLP13 = HW_VST_LUT.inv_slope[13];
    out.RNR_VST_SLP14.bits.RNR_VST_SLP14 = HW_VST_LUT.fwd_slope[14];
    out.RNR_VST_SLP14.bits.RNR_VST_ISLP14 = HW_VST_LUT.inv_slope[14];
    out.RNR_VST_SLP15.bits.RNR_VST_SLP15 = HW_VST_LUT.fwd_slope[15];
    out.RNR_VST_SLP15.bits.RNR_VST_ISLP15 = HW_VST_LUT.inv_slope[15];
    out.RNR_STR_LUT00.bits.RNR_GN0_X0 = HW_GN_X[0][0];
    out.RNR_STR_LUT00.bits.RNR_GN0_Y0 = HW_GN_Y[0][0];
    out.RNR_STR_LUT01.bits.RNR_GN0_X1 = HW_GN_X[0][1];
    out.RNR_STR_LUT01.bits.RNR_GN0_Y1 = HW_GN_Y[0][1];
    out.RNR_STR_LUT02.bits.RNR_GN0_X2 = HW_GN_X[0][2];
    out.RNR_STR_LUT02.bits.RNR_GN0_Y2 = HW_GN_Y[0][2];
    out.RNR_STR_LUT03.bits.RNR_GN0_X3 = HW_GN_X[0][3];
    out.RNR_STR_LUT03.bits.RNR_GN0_Y3 = HW_GN_Y[0][3];
    out.RNR_STR_LUT04.bits.RNR_GN0_X4 = HW_GN_X[0][4];
    out.RNR_STR_LUT04.bits.RNR_GN0_Y4 = HW_GN_Y[0][4];
    out.RNR_STR_LUT05.bits.RNR_GN0_SLP0 = HW_GN_SLP[0][0];
    out.RNR_STR_LUT06.bits.RNR_GN0_SLP1 = HW_GN_SLP[0][1];
    out.RNR_STR_LUT07.bits.RNR_GN0_SLP2 = HW_GN_SLP[0][2];
    out.RNR_STR_LUT08.bits.RNR_GN0_SLP3 = HW_GN_SLP[0][3];
    out.RNR_STR_LUT10.bits.RNR_GN1_X0 = HW_GN_X[1][0];
    out.RNR_STR_LUT10.bits.RNR_GN1_Y0 = HW_GN_Y[1][0];
    out.RNR_STR_LUT11.bits.RNR_GN1_X1 = HW_GN_X[1][1];
    out.RNR_STR_LUT11.bits.RNR_GN1_Y1 = HW_GN_Y[1][1];
    out.RNR_STR_LUT12.bits.RNR_GN1_X2 = HW_GN_X[1][2];
    out.RNR_STR_LUT12.bits.RNR_GN1_Y2 = HW_GN_Y[1][2];
    out.RNR_STR_LUT13.bits.RNR_GN1_X3 = HW_GN_X[1][3];
    out.RNR_STR_LUT13.bits.RNR_GN1_Y3 = HW_GN_Y[1][3];
    out.RNR_STR_LUT14.bits.RNR_GN1_X4 = HW_GN_X[1][4];
    out.RNR_STR_LUT14.bits.RNR_GN1_Y4 = HW_GN_Y[1][4];
    out.RNR_STR_LUT15.bits.RNR_GN1_SLP0 = HW_GN_SLP[1][0];
    out.RNR_STR_LUT16.bits.RNR_GN1_SLP1 = HW_GN_SLP[1][1];
    out.RNR_STR_LUT17.bits.RNR_GN1_SLP2 = HW_GN_SLP[1][2];
    out.RNR_STR_LUT18.bits.RNR_GN1_SLP3 = HW_GN_SLP[1][3];
    out.RNR_STR_LUT20.bits.RNR_GN2_X0 = HW_GN_X[2][0];
    out.RNR_STR_LUT20.bits.RNR_GN2_Y0 = HW_GN_Y[2][0];
    out.RNR_STR_LUT21.bits.RNR_GN2_X1 = HW_GN_X[2][1];
    out.RNR_STR_LUT21.bits.RNR_GN2_Y1 = HW_GN_Y[2][1];
    out.RNR_STR_LUT22.bits.RNR_GN2_X2 = HW_GN_X[2][2];
    out.RNR_STR_LUT22.bits.RNR_GN2_Y2 = HW_GN_Y[2][2];
    out.RNR_STR_LUT23.bits.RNR_GN2_X3 = HW_GN_X[2][3];
    out.RNR_STR_LUT23.bits.RNR_GN2_Y3 = HW_GN_Y[2][3];
    out.RNR_STR_LUT24.bits.RNR_GN2_X4 = HW_GN_X[2][4];
    out.RNR_STR_LUT24.bits.RNR_GN2_Y4 = HW_GN_Y[2][4];
    out.RNR_STR_LUT25.bits.RNR_GN2_SLP0 = HW_GN_SLP[2][0];
    out.RNR_STR_LUT26.bits.RNR_GN2_SLP1 = HW_GN_SLP[2][1];
    out.RNR_STR_LUT27.bits.RNR_GN2_SLP2 = HW_GN_SLP[2][2];
    out.RNR_STR_LUT28.bits.RNR_GN2_SLP3 = HW_GN_SLP[2][3];
    out.RNR_STR_LUT30.bits.RNR_GN3_X0 = HW_GN_X[3][0];
    out.RNR_STR_LUT30.bits.RNR_GN3_Y0 = HW_GN_Y[3][0];
    out.RNR_STR_LUT31.bits.RNR_GN3_X1 = HW_GN_X[3][1];
    out.RNR_STR_LUT31.bits.RNR_GN3_Y1 = HW_GN_Y[3][1];
    out.RNR_STR_LUT32.bits.RNR_GN3_X2 = HW_GN_X[3][2];
    out.RNR_STR_LUT32.bits.RNR_GN3_Y2 = HW_GN_Y[3][2];
    out.RNR_STR_LUT33.bits.RNR_GN3_X3 = HW_GN_X[3][3];
    out.RNR_STR_LUT33.bits.RNR_GN3_Y3 = HW_GN_Y[3][3];
    out.RNR_STR_LUT34.bits.RNR_GN3_X4 = HW_GN_X[3][4];
    out.RNR_STR_LUT34.bits.RNR_GN3_Y4 = HW_GN_Y[3][4];
    out.RNR_STR_LUT35.bits.RNR_GN3_SLP0 = HW_GN_SLP[3][0];
    out.RNR_STR_LUT36.bits.RNR_GN3_SLP1 = HW_GN_SLP[3][1];
    out.RNR_STR_LUT37.bits.RNR_GN3_SLP2 = HW_GN_SLP[3][2];
    out.RNR_STR_LUT38.bits.RNR_GN3_SLP3 = HW_GN_SLP[3][3];
    out.RNR_STR_LUT40.bits.RNR_GN4_X0 = HW_GN_X[4][0];
    out.RNR_STR_LUT40.bits.RNR_GN4_Y0 = HW_GN_Y[4][0];
    out.RNR_STR_LUT41.bits.RNR_GN4_X1 = HW_GN_X[4][1];
    out.RNR_STR_LUT41.bits.RNR_GN4_Y1 = HW_GN_Y[4][1];
    out.RNR_STR_LUT42.bits.RNR_GN4_X2 = HW_GN_X[4][2];
    out.RNR_STR_LUT42.bits.RNR_GN4_Y2 = HW_GN_Y[4][2];
    out.RNR_STR_LUT43.bits.RNR_GN4_X3 = HW_GN_X[4][3];
    out.RNR_STR_LUT43.bits.RNR_GN4_Y3 = HW_GN_Y[4][3];
    out.RNR_STR_LUT44.bits.RNR_GN4_X4 = HW_GN_X[4][4];
    out.RNR_STR_LUT44.bits.RNR_GN4_Y4 = HW_GN_Y[4][4];
    out.RNR_STR_LUT45.bits.RNR_GN4_SLP0 = HW_GN_SLP[4][0];
    out.RNR_STR_LUT46.bits.RNR_GN4_SLP1 = HW_GN_SLP[4][1];
    out.RNR_STR_LUT47.bits.RNR_GN4_SLP2 = HW_GN_SLP[4][2];
    out.RNR_STR_LUT48.bits.RNR_GN4_SLP3 = HW_GN_SLP[4][3];
  } else {
    mtk_img_uapi_regmap_raw_rnr& out =
        *reinterpret_cast<mtk_img_uapi_regmap_raw_rnr*>(pRNR_Output);
    out.RNR_NR_TH0.bits.RNR_TH_L = HW_LC_TH[0];
    out.RNR_NR_TH0.bits.RNR_TH_C1 = HW_LC_TH[1];
    out.RNR_NR_TH1.bits.RNR_TH_C2 = HW_LC_TH[2];
    out.RNR_VST_PT00.bits.RNR_VST_X0 = HW_VST_LUT.VST_X[0];
    out.RNR_VST_PT00.bits.RNR_VST_Y0 = HW_VST_LUT.VST_Y[0];
    out.RNR_VST_PT01.bits.RNR_VST_X1 = HW_VST_LUT.VST_X[1];
    out.RNR_VST_PT01.bits.RNR_VST_Y1 = HW_VST_LUT.VST_Y[1];
    out.RNR_VST_PT02.bits.RNR_VST_X2 = HW_VST_LUT.VST_X[2];
    out.RNR_VST_PT02.bits.RNR_VST_Y2 = HW_VST_LUT.VST_Y[2];
    out.RNR_VST_PT03.bits.RNR_VST_X3 = HW_VST_LUT.VST_X[3];
    out.RNR_VST_PT03.bits.RNR_VST_Y3 = HW_VST_LUT.VST_Y[3];
    out.RNR_VST_PT04.bits.RNR_VST_X4 = HW_VST_LUT.VST_X[4];
    out.RNR_VST_PT04.bits.RNR_VST_Y4 = HW_VST_LUT.VST_Y[4];
    out.RNR_VST_PT05.bits.RNR_VST_X5 = HW_VST_LUT.VST_X[5];
    out.RNR_VST_PT05.bits.RNR_VST_Y5 = HW_VST_LUT.VST_Y[5];
    out.RNR_VST_PT06.bits.RNR_VST_X6 = HW_VST_LUT.VST_X[6];
    out.RNR_VST_PT06.bits.RNR_VST_Y6 = HW_VST_LUT.VST_Y[6];
    out.RNR_VST_PT07.bits.RNR_VST_X7 = HW_VST_LUT.VST_X[7];
    out.RNR_VST_PT07.bits.RNR_VST_Y7 = HW_VST_LUT.VST_Y[7];
    out.RNR_VST_PT08.bits.RNR_VST_X8 = HW_VST_LUT.VST_X[8];
    out.RNR_VST_PT08.bits.RNR_VST_Y8 = HW_VST_LUT.VST_Y[8];
    out.RNR_VST_PT09.bits.RNR_VST_X9 = HW_VST_LUT.VST_X[9];
    out.RNR_VST_PT09.bits.RNR_VST_Y9 = HW_VST_LUT.VST_Y[9];
    out.RNR_VST_PT10.bits.RNR_VST_X10 = HW_VST_LUT.VST_X[10];
    out.RNR_VST_PT10.bits.RNR_VST_Y10 = HW_VST_LUT.VST_Y[10];
    out.RNR_VST_PT11.bits.RNR_VST_X11 = HW_VST_LUT.VST_X[11];
    out.RNR_VST_PT11.bits.RNR_VST_Y11 = HW_VST_LUT.VST_Y[11];
    out.RNR_VST_PT12.bits.RNR_VST_X12 = HW_VST_LUT.VST_X[12];
    out.RNR_VST_PT12.bits.RNR_VST_Y12 = HW_VST_LUT.VST_Y[12];
    out.RNR_VST_PT13.bits.RNR_VST_X13 = HW_VST_LUT.VST_X[13];
    out.RNR_VST_PT13.bits.RNR_VST_Y13 = HW_VST_LUT.VST_Y[13];
    out.RNR_VST_PT14.bits.RNR_VST_X14 = HW_VST_LUT.VST_X[14];
    out.RNR_VST_PT14.bits.RNR_VST_Y14 = HW_VST_LUT.VST_Y[14];
    out.RNR_VST_PT15.bits.RNR_VST_X15 = HW_VST_LUT.VST_X[15];
    out.RNR_VST_PT15.bits.RNR_VST_Y15 = HW_VST_LUT.VST_Y[15];
    out.RNR_VST_PT16.bits.RNR_VST_X16 = HW_VST_LUT.VST_X[16];
    out.RNR_VST_PT16.bits.RNR_VST_Y16 = HW_VST_LUT.VST_Y[16];
    out.RNR_IVST_PT00.bits.RNR_IVST_X0 = HW_VST_LUT.VST_Y[0];
    out.RNR_IVST_PT00.bits.RNR_IVST_Y0 = HW_VST_LUT.VST_X[0];
    out.RNR_IVST_PT01.bits.RNR_IVST_X1 = HW_VST_LUT.VST_Y[1];
    out.RNR_IVST_PT01.bits.RNR_IVST_Y1 = HW_VST_LUT.VST_X[1];
    out.RNR_IVST_PT02.bits.RNR_IVST_X2 = HW_VST_LUT.VST_Y[2];
    out.RNR_IVST_PT02.bits.RNR_IVST_Y2 = HW_VST_LUT.VST_X[2];
    out.RNR_IVST_PT03.bits.RNR_IVST_X3 = HW_VST_LUT.VST_Y[3];
    out.RNR_IVST_PT03.bits.RNR_IVST_Y3 = HW_VST_LUT.VST_X[3];
    out.RNR_IVST_PT04.bits.RNR_IVST_X4 = HW_VST_LUT.VST_Y[4];
    out.RNR_IVST_PT04.bits.RNR_IVST_Y4 = HW_VST_LUT.VST_X[4];
    out.RNR_IVST_PT05.bits.RNR_IVST_X5 = HW_VST_LUT.VST_Y[5];
    out.RNR_IVST_PT05.bits.RNR_IVST_Y5 = HW_VST_LUT.VST_X[5];
    out.RNR_IVST_PT06.bits.RNR_IVST_X6 = HW_VST_LUT.VST_Y[6];
    out.RNR_IVST_PT06.bits.RNR_IVST_Y6 = HW_VST_LUT.VST_X[6];
    out.RNR_IVST_PT07.bits.RNR_IVST_X7 = HW_VST_LUT.VST_Y[7];
    out.RNR_IVST_PT07.bits.RNR_IVST_Y7 = HW_VST_LUT.VST_X[7];
    out.RNR_IVST_PT08.bits.RNR_IVST_X8 = HW_VST_LUT.VST_Y[8];
    out.RNR_IVST_PT08.bits.RNR_IVST_Y8 = HW_VST_LUT.VST_X[8];
    out.RNR_IVST_PT09.bits.RNR_IVST_X9 = HW_VST_LUT.VST_Y[9];
    out.RNR_IVST_PT09.bits.RNR_IVST_Y9 = HW_VST_LUT.VST_X[9];
    out.RNR_VST_SLP00.bits.RNR_VST_SLP0 = HW_VST_LUT.fwd_slope[0];
    out.RNR_VST_SLP00.bits.RNR_VST_ISLP0 = HW_VST_LUT.inv_slope[0];
    out.RNR_VST_SLP01.bits.RNR_VST_SLP1 = HW_VST_LUT.fwd_slope[1];
    out.RNR_VST_SLP01.bits.RNR_VST_ISLP1 = HW_VST_LUT.inv_slope[1];
    out.RNR_VST_SLP02.bits.RNR_VST_SLP2 = HW_VST_LUT.fwd_slope[2];
    out.RNR_VST_SLP02.bits.RNR_VST_ISLP2 = HW_VST_LUT.inv_slope[2];
    out.RNR_VST_SLP03.bits.RNR_VST_SLP3 = HW_VST_LUT.fwd_slope[3];
    out.RNR_VST_SLP03.bits.RNR_VST_ISLP3 = HW_VST_LUT.inv_slope[3];
    out.RNR_VST_SLP04.bits.RNR_VST_SLP4 = HW_VST_LUT.fwd_slope[4];
    out.RNR_VST_SLP04.bits.RNR_VST_ISLP4 = HW_VST_LUT.inv_slope[4];
    out.RNR_VST_SLP05.bits.RNR_VST_SLP5 = HW_VST_LUT.fwd_slope[5];
    out.RNR_VST_SLP05.bits.RNR_VST_ISLP5 = HW_VST_LUT.inv_slope[5];
    out.RNR_VST_SLP06.bits.RNR_VST_SLP6 = HW_VST_LUT.fwd_slope[6];
    out.RNR_VST_SLP06.bits.RNR_VST_ISLP6 = HW_VST_LUT.inv_slope[6];
    out.RNR_VST_SLP07.bits.RNR_VST_SLP7 = HW_VST_LUT.fwd_slope[7];
    out.RNR_VST_SLP07.bits.RNR_VST_ISLP7 = HW_VST_LUT.inv_slope[7];
    out.RNR_VST_SLP08.bits.RNR_VST_SLP8 = HW_VST_LUT.fwd_slope[8];
    out.RNR_VST_SLP08.bits.RNR_VST_ISLP8 = HW_VST_LUT.inv_slope[8];
    out.RNR_VST_SLP09.bits.RNR_VST_SLP9 = HW_VST_LUT.fwd_slope[9];
    out.RNR_VST_SLP09.bits.RNR_VST_ISLP9 = HW_VST_LUT.inv_slope[9];
    out.RNR_VST_SLP10.bits.RNR_VST_SLP10 = HW_VST_LUT.fwd_slope[10];
    out.RNR_VST_SLP10.bits.RNR_VST_ISLP10 = HW_VST_LUT.inv_slope[10];
    out.RNR_VST_SLP11.bits.RNR_VST_SLP11 = HW_VST_LUT.fwd_slope[11];
    out.RNR_VST_SLP11.bits.RNR_VST_ISLP11 = HW_VST_LUT.inv_slope[11];
    out.RNR_VST_SLP12.bits.RNR_VST_SLP12 = HW_VST_LUT.fwd_slope[12];
    out.RNR_VST_SLP12.bits.RNR_VST_ISLP12 = HW_VST_LUT.inv_slope[12];
    out.RNR_VST_SLP13.bits.RNR_VST_SLP13 = HW_VST_LUT.fwd_slope[13];
    out.RNR_VST_SLP13.bits.RNR_VST_ISLP13 = HW_VST_LUT.inv_slope[13];
    out.RNR_VST_SLP14.bits.RNR_VST_SLP14 = HW_VST_LUT.fwd_slope[14];
    out.RNR_VST_SLP14.bits.RNR_VST_ISLP14 = HW_VST_LUT.inv_slope[14];
    out.RNR_VST_SLP15.bits.RNR_VST_SLP15 = HW_VST_LUT.fwd_slope[15];
    out.RNR_VST_SLP15.bits.RNR_VST_ISLP15 = HW_VST_LUT.inv_slope[15];
    out.RNR_STR_LUT00.bits.RNR_GN0_X0 = HW_GN_X[0][0];
    out.RNR_STR_LUT00.bits.RNR_GN0_Y0 = HW_GN_Y[0][0];
    out.RNR_STR_LUT01.bits.RNR_GN0_X1 = HW_GN_X[0][1];
    out.RNR_STR_LUT01.bits.RNR_GN0_Y1 = HW_GN_Y[0][1];
    out.RNR_STR_LUT02.bits.RNR_GN0_X2 = HW_GN_X[0][2];
    out.RNR_STR_LUT02.bits.RNR_GN0_Y2 = HW_GN_Y[0][2];
    out.RNR_STR_LUT03.bits.RNR_GN0_X3 = HW_GN_X[0][3];
    out.RNR_STR_LUT03.bits.RNR_GN0_Y3 = HW_GN_Y[0][3];
    out.RNR_STR_LUT04.bits.RNR_GN0_X4 = HW_GN_X[0][4];
    out.RNR_STR_LUT04.bits.RNR_GN0_Y4 = HW_GN_Y[0][4];
    out.RNR_STR_LUT05.bits.RNR_GN0_SLP0 = HW_GN_SLP[0][0];
    out.RNR_STR_LUT06.bits.RNR_GN0_SLP1 = HW_GN_SLP[0][1];
    out.RNR_STR_LUT07.bits.RNR_GN0_SLP2 = HW_GN_SLP[0][2];
    out.RNR_STR_LUT08.bits.RNR_GN0_SLP3 = HW_GN_SLP[0][3];
    out.RNR_STR_LUT10.bits.RNR_GN1_X0 = HW_GN_X[1][0];
    out.RNR_STR_LUT10.bits.RNR_GN1_Y0 = HW_GN_Y[1][0];
    out.RNR_STR_LUT11.bits.RNR_GN1_X1 = HW_GN_X[1][1];
    out.RNR_STR_LUT11.bits.RNR_GN1_Y1 = HW_GN_Y[1][1];
    out.RNR_STR_LUT12.bits.RNR_GN1_X2 = HW_GN_X[1][2];
    out.RNR_STR_LUT12.bits.RNR_GN1_Y2 = HW_GN_Y[1][2];
    out.RNR_STR_LUT13.bits.RNR_GN1_X3 = HW_GN_X[1][3];
    out.RNR_STR_LUT13.bits.RNR_GN1_Y3 = HW_GN_Y[1][3];
    out.RNR_STR_LUT14.bits.RNR_GN1_X4 = HW_GN_X[1][4];
    out.RNR_STR_LUT14.bits.RNR_GN1_Y4 = HW_GN_Y[1][4];
    out.RNR_STR_LUT15.bits.RNR_GN1_SLP0 = HW_GN_SLP[1][0];
    out.RNR_STR_LUT16.bits.RNR_GN1_SLP1 = HW_GN_SLP[1][1];
    out.RNR_STR_LUT17.bits.RNR_GN1_SLP2 = HW_GN_SLP[1][2];
    out.RNR_STR_LUT18.bits.RNR_GN1_SLP3 = HW_GN_SLP[1][3];
    out.RNR_STR_LUT20.bits.RNR_GN2_X0 = HW_GN_X[2][0];
    out.RNR_STR_LUT20.bits.RNR_GN2_Y0 = HW_GN_Y[2][0];
    out.RNR_STR_LUT21.bits.RNR_GN2_X1 = HW_GN_X[2][1];
    out.RNR_STR_LUT21.bits.RNR_GN2_Y1 = HW_GN_Y[2][1];
    out.RNR_STR_LUT22.bits.RNR_GN2_X2 = HW_GN_X[2][2];
    out.RNR_STR_LUT22.bits.RNR_GN2_Y2 = HW_GN_Y[2][2];
    out.RNR_STR_LUT23.bits.RNR_GN2_X3 = HW_GN_X[2][3];
    out.RNR_STR_LUT23.bits.RNR_GN2_Y3 = HW_GN_Y[2][3];
    out.RNR_STR_LUT24.bits.RNR_GN2_X4 = HW_GN_X[2][4];
    out.RNR_STR_LUT24.bits.RNR_GN2_Y4 = HW_GN_Y[2][4];
    out.RNR_STR_LUT25.bits.RNR_GN2_SLP0 = HW_GN_SLP[2][0];
    out.RNR_STR_LUT26.bits.RNR_GN2_SLP1 = HW_GN_SLP[2][1];
    out.RNR_STR_LUT27.bits.RNR_GN2_SLP2 = HW_GN_SLP[2][2];
    out.RNR_STR_LUT28.bits.RNR_GN2_SLP3 = HW_GN_SLP[2][3];
    out.RNR_STR_LUT30.bits.RNR_GN3_X0 = HW_GN_X[3][0];
    out.RNR_STR_LUT30.bits.RNR_GN3_Y0 = HW_GN_Y[3][0];
    out.RNR_STR_LUT31.bits.RNR_GN3_X1 = HW_GN_X[3][1];
    out.RNR_STR_LUT31.bits.RNR_GN3_Y1 = HW_GN_Y[3][1];
    out.RNR_STR_LUT32.bits.RNR_GN3_X2 = HW_GN_X[3][2];
    out.RNR_STR_LUT32.bits.RNR_GN3_Y2 = HW_GN_Y[3][2];
    out.RNR_STR_LUT33.bits.RNR_GN3_X3 = HW_GN_X[3][3];
    out.RNR_STR_LUT33.bits.RNR_GN3_Y3 = HW_GN_Y[3][3];
    out.RNR_STR_LUT34.bits.RNR_GN3_X4 = HW_GN_X[3][4];
    out.RNR_STR_LUT34.bits.RNR_GN3_Y4 = HW_GN_Y[3][4];
    out.RNR_STR_LUT35.bits.RNR_GN3_SLP0 = HW_GN_SLP[3][0];
    out.RNR_STR_LUT36.bits.RNR_GN3_SLP1 = HW_GN_SLP[3][1];
    out.RNR_STR_LUT37.bits.RNR_GN3_SLP2 = HW_GN_SLP[3][2];
    out.RNR_STR_LUT38.bits.RNR_GN3_SLP3 = HW_GN_SLP[3][3];
    out.RNR_STR_LUT40.bits.RNR_GN4_X0 = HW_GN_X[4][0];
    out.RNR_STR_LUT40.bits.RNR_GN4_Y0 = HW_GN_Y[4][0];
    out.RNR_STR_LUT41.bits.RNR_GN4_X1 = HW_GN_X[4][1];
    out.RNR_STR_LUT41.bits.RNR_GN4_Y1 = HW_GN_Y[4][1];
    out.RNR_STR_LUT42.bits.RNR_GN4_X2 = HW_GN_X[4][2];
    out.RNR_STR_LUT42.bits.RNR_GN4_Y2 = HW_GN_Y[4][2];
    out.RNR_STR_LUT43.bits.RNR_GN4_X3 = HW_GN_X[4][3];
    out.RNR_STR_LUT43.bits.RNR_GN4_Y3 = HW_GN_Y[4][3];
    out.RNR_STR_LUT44.bits.RNR_GN4_X4 = HW_GN_X[4][4];
    out.RNR_STR_LUT44.bits.RNR_GN4_Y4 = HW_GN_Y[4][4];
    out.RNR_STR_LUT45.bits.RNR_GN4_SLP0 = HW_GN_SLP[4][0];
    out.RNR_STR_LUT46.bits.RNR_GN4_SLP1 = HW_GN_SLP[4][1];
    out.RNR_STR_LUT47.bits.RNR_GN4_SLP2 = HW_GN_SLP[4][2];
    out.RNR_STR_LUT48.bits.RNR_GN4_SLP3 = HW_GN_SLP[4][3];
  }
#endif
}

// Estimate noise reduction ratio according to nr_strength,
// where nr_strength is Q10.6 (1x = 64)
uint32_t AppRNR::Estimate_NR_ratio(const uint16_t nr_strength) {
  const uint32_t Y0 = NOISE_RATIO_BASE;
  const uint32_t Y1 = Tuning_Info.reduction_ratio;

  int est;

  // Must: (Y0 - Y1) >= 0
  est = Y0 - (((Y0 - Y1) * nr_strength + (1 << (LUMA_NR_STRENGTH_BITS - 1))) >>
              LUMA_NR_STRENGTH_BITS);

  if (est <= 0)

    est = 1;

  return est;
}

void AppRNR::WriteRNRExifInfo(const int output_type) {
  float fnm;
  const uint64_t max_shutter = ((uint64_t)1 << 32) - 1;

  if (prnr_exif_info) {
    rnr_exif_info::stFW_RNR_AE_INFO&
                          ExifAEInfo = prnr_exif_info->FW_RNR_AE_INFO;
    rnr_exif_info::stFW_RNR_VST& ExifVST = prnr_exif_info->FW_RNR_VST;
    rnr_exif_info::stFW_RNR_NR_TUNING& ExifTuning =
        prnr_exif_info->FW_RNR_NR_TUNING;

    prnr_exif_info->FW_RNR_VERSION = RNRVERSION_DIGIT;
    prnr_exif_info->FW_RNR_EN = 1;
    prnr_exif_info->FW_RNR_OUTPUT_TYPE = output_type;
    prnr_exif_info->FW_RNR_MODE = rnr_mode;
    prnr_exif_info->FW_RNR_VHDR_SENSOR_FEATURE_MODE = sensorFeatureMode;
    prnr_exif_info->FW_RNR_FRAME_NUM = num_of_frames;
    prnr_exif_info->FW_RNR_TARGET_FRAME_ID = target_frame_id;
    if (target_frame_id == 0)
      prnr_exif_info->FW_RNR_BIT_DEPTH_0 = bit_depth[0];
    else if (target_frame_id == 1)
      prnr_exif_info->FW_RNR_BIT_DEPTH_1 = bit_depth[1];
    else
      prnr_exif_info->FW_RNR_BIT_DEPTH_2 = bit_depth[2];

    ExifAEInfo = prnr_exif_info->FW_RNR_AE_INFO;
    ExifAEInfo.FW_RNR_AE_EXP_NUM = AE_Info.EXP_num;
    ExifAEInfo.FW_RNR_AE_E0_SHUTTER =
        std::min(AE_Info.EXP_info[0].Shutter, max_shutter);
    ExifAEInfo.FW_RNR_AE_E0_SENSOR_GAIN = AE_Info.EXP_info[0].Sensor_Gain;
    ExifAEInfo.FW_RNR_AE_E0_CG_GAIN = AE_Info.EXP_info[0].Conversion_Gain;
    ExifAEInfo.FW_RNR_AE_E1_SHUTTER =
        std::min(AE_Info.EXP_info[1].Shutter, max_shutter);
    ExifAEInfo.FW_RNR_AE_E1_SENSOR_GAIN = AE_Info.EXP_info[1].Sensor_Gain;
    ExifAEInfo.FW_RNR_AE_E1_CG_GAIN = AE_Info.EXP_info[1].Conversion_Gain;
    ExifAEInfo.FW_RNR_AE_E2_SHUTTER =
        std::min(AE_Info.EXP_info[2].Shutter, max_shutter);
    ExifAEInfo.FW_RNR_AE_E2_SENSOR_GAIN = AE_Info.EXP_info[2].Sensor_Gain;
    ExifAEInfo.FW_RNR_AE_E2_CG_GAIN = AE_Info.EXP_info[2].Conversion_Gain;
    ExifAEInfo.FW_RNR_AE_E3_SHUTTER =
        std::min(AE_Info.EXP_info[3].Shutter, max_shutter);
    ExifAEInfo.FW_RNR_AE_E3_SENSOR_GAIN = AE_Info.EXP_info[3].Sensor_Gain;
    ExifAEInfo.FW_RNR_AE_E3_CG_GAIN = AE_Info.EXP_info[3].Conversion_Gain;
    ExifAEInfo.FW_RNR_AE_RATIO_E0_E1 = AE_Info.HDR_ratio[0][1];
    ExifAEInfo.FW_RNR_AE_RATIO_E0_E2 = AE_Info.HDR_ratio[0][2];
    ExifAEInfo.FW_RNR_AE_RATIO_E0_E3 = AE_Info.HDR_ratio[0][3];
    ExifAEInfo.FW_RNR_AE_RATIO_E1_E2 = AE_Info.HDR_ratio[1][2];
    ExifAEInfo.FW_RNR_AE_RATIO_E1_E3 = AE_Info.HDR_ratio[1][3];
    ExifAEInfo.FW_RNR_AE_RATIO_E2_E3 = AE_Info.HDR_ratio[2][3];

    ExifVST.FW_RNR_VST_MODE = VST_Info.vst_mode;
    fnm = static_cast<float>(VST_Info.model_a1[1]);
    ExifVST.FW_RNR_VST_M1 = *reinterpret_cast<int*>(&fnm);
    fnm = static_cast<float>(VST_Info.model_a1[0]);
    ExifVST.FW_RNR_VST_C1 = *reinterpret_cast<int*>(&fnm);
    fnm = static_cast<float>(VST_Info.model_a0[1]);
    ExifVST.FW_RNR_VST_M0 = *reinterpret_cast<int*>(&fnm);
    fnm = static_cast<float>(VST_Info.model_a0[0]);
    ExifVST.FW_RNR_VST_C0 = *reinterpret_cast<int*>(&fnm);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 0)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 1)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 2)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 3)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 4)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 5)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 6)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 7)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 8)
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, VST_Info.model, 9)

    ExifTuning.FW_RNR_SLK_EN = Tuning_Info.slk_en;
    ExifTuning.FW_RNR_VHDR_NR_MODE = Tuning_Info.vhdr_nr_mode;
    ExifTuning.FW_RNR_VHDR_USE_HDR_RATIO = Tuning_Info.vhdr_use_hdr_ratio;
    ExifTuning.FW_RNR_REDUCTION_RAT = Tuning_Info.reduction_ratio;
    ExifTuning.FW_RNR_CTRL_RSV0 = 0;
    ExifTuning.FW_RNR_C_RAT = Tuning_Info.chroma_nr_strength;
    ExifTuning.FW_RNR_C_GAIN_TH = Tuning_Info.chroma_nr_sensor_gain_th;
    ExifTuning.FW_RNR_NR_RSV0 = 0;

    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 0)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 1)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 2)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 3)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 4)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 5)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 6)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 7)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 8)
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, Tuning_Info.nr_strength, 9)
    ExifTuning.FW_RNR_SPT_X0 = Tuning_Info.slk_x[0];
    ExifTuning.FW_RNR_SPT_X1 = Tuning_Info.slk_x[1];
    ExifTuning.FW_RNR_SPT_X2 = Tuning_Info.slk_x[2];
    ExifTuning.FW_RNR_SPT_X3 = Tuning_Info.slk_x[3];
    ExifTuning.FW_RNR_SPT_X4 = Tuning_Info.slk_x[4];
    ExifTuning.FW_RNR_SPT_RAT0 = Tuning_Info.slk_nr_strength[0];
    ExifTuning.FW_RNR_SPT_RAT1 = Tuning_Info.slk_nr_strength[1];
    ExifTuning.FW_RNR_SPT_RAT2 = Tuning_Info.slk_nr_strength[2];
    ExifTuning.FW_RNR_SPT_RAT3 = Tuning_Info.slk_nr_strength[3];
    ExifTuning.FW_RNR_SPT_RAT4 = Tuning_Info.slk_nr_strength[4];
    ExifTuning.FW_RNR_NR_RSV1 = Tuning_Info.hdr_ratio_th0;
    ExifTuning.FW_RNR_NR_RSV2 = Tuning_Info.hdr_ratio_th1;
    ExifTuning.FW_RNR_NR_RSV3 = Tuning_Info.hdr_ratio_max_nr_strenth;
    ExifTuning.FW_RNR_NR_RSV4 = 0;
    ExifTuning.FW_RNR_NR_RSV5 = 0;
    ExifTuning.FW_RNR_NR_RSV6 = 0;
    ExifTuning.FW_RNR_NR_RSV7 = 0;
    ExifTuning.FW_RNR_NR_RSV8 = 0;
    ExifTuning.FW_RNR_NR_RSV9 = 0;
    ExifTuning.FW_RNR_NR_RSV10 = 0;
    ExifTuning.FW_RNR_NR_RSV11 = 0;
    ExifTuning.FW_RNR_NR_RSV12 = 0;
    ExifTuning.FW_RNR_NR_RSV13 = 0;
    ExifTuning.FW_RNR_NR_RSV14 = 0;
    ExifTuning.FW_RNR_NR_RSV15 = 0;
    ExifTuning.FW_RNR_NR_RSV16 = 0;
    ExifTuning.FW_RNR_NR_RSV17 = 0;
    ExifTuning.FW_RNR_NR_RSV18 = 0;
    ExifTuning.FW_RNR_NR_RSV19 = 0;
    ExifTuning.FW_RNR_NR_RSV20 = 0;
    ExifTuning.FW_RNR_NR_RSV21 = 0;
    ExifTuning.FW_RNR_NR_RSV22 = 0;
    ExifTuning.FW_RNR_NR_RSV23 = 0;
    ExifTuning.FW_RNR_NR_RSV24 = 0;
    ExifTuning.FW_RNR_NR_RSV25 = 0;
    ExifTuning.FW_RNR_NR_RSV26 = 0;
    ExifTuning.FW_RNR_NR_RSV27 = 0;
    ExifTuning.FW_RNR_NR_RSV28 = 0;
    ExifTuning.FW_RNR_NR_RSV29 = 0;
    ExifTuning.FW_RNR_NR_RSV30 = 0;
    ExifTuning.FW_RNR_NR_RSV31 = 0;

    ExifTuning.FW_RNR_NR_RATIO_EST0 = logEstimated_NoiseRatio[0];
    ExifTuning.FW_RNR_NR_RATIO_EST1 = logEstimated_NoiseRatio[1];
    ExifTuning.FW_RNR_NR_RATIO_EST2 = logEstimated_NoiseRatio[2];

    prnr_exif_info = NULL;
  }
}
