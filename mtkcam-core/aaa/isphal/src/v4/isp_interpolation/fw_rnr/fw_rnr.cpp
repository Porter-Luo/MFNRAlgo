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
 /* MediaTek Inc. (C) 2023. All rights reserved.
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

#define LOG_TAG "FwRNR"

#include "fw_rnr/fw_rnr.h"
#include "fw_rnr/fw_rnr_int.h"

#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <camsys/mtk_cam_metabuf.h>  // metabuffer
#include <imgsys/mtk_img_metabuf.h>  // metabuffer

#include <math.h>  // pow
#include <algorithm>  // max

#define RNRVERSION "v2.0"
#define RNRVERSION_DIGIT 200

int m_logLevel = 0;
int m_logInput = 0;
int m_debug_mode = 0;

uint32_t Get_nearest_sensor_gain_id(const uint32_t sensor_gain) {
    int min_diff = INT_MAX;
    int min_id = -1;

    int sensor_gain_list[10] = { 1024,  2048,  4096,  8192,  16384,
                                24576, 32768, 40960, 49152, 65536 };

    for (int k = 0; k < 10; k++) {
        int diff = abs(static_cast<int>(sensor_gain) - sensor_gain_list[k]);
        if (diff < min_diff) {
            min_id = k;
            min_diff = diff;
        }
    }

    return (uint32_t)min_id;
}

#define ASSIGN_VST_XY(out, in, adrs, rs_bits, mv, index)                      \
{                                                                             \
    out##_X##index = static_cast<uint32_t>(mtk_fwrnr::round(                  \
                                    static_cast<int>(in[adrs + 2 * index]),   \
                                    rs_bits));                                \
    out##_Y##index = static_cast<uint32_t>(mtk_fwrnr::round(                  \
                                static_cast<int>(in[adrs + 2 * index + 1]),   \
                                    rs_bits));                                \
    out##_X##index = std::min(out##_X##index, mv);                            \
    out##_Y##index = std::min(out##_Y##index, mv);                            \
    HAL_LLD2_IF(m_logLevel, "[%s][VST%02d]: (%d, %d)\n",                      \
                LOG_TAG, index, out##_X##index, out##_Y##index);              \
}

#define ASSIGN_VST_SLP(out, in, index0, index1)                               \
{                                                                             \
    out##_SLP##index0 = compute_VST_SLP(in##_X##index0, in##_Y##index0,       \
                                        in##_X##index1, in##_Y##index1,       \
                                        index0);                              \
}

#define ASSIGN_VST_ISLP0(out, in, index0, index1)                             \
{                                                                             \
    out##_ISLP##index0 = compute_VST_ISLP(in##_X##index0, in##_Y##index0,     \
                                          in##_X##index1, in##_Y##index1);    \
}

#define ASSIGN_VST_ISLP1(out, in0, in1, index0, index1)                       \
{                                                                             \
    out##_ISLP##index0 = compute_VST_ISLP(in0##_X##index0, in0##_Y##index0,   \
                                          in1##_Y##index1, in1##_X##index1);  \
}

#define ASSIGN_VST_ISLP2(out, in, index0, index1)                             \
{                                                                             \
    out##_ISLP##index0 = compute_VST_ISLP(in##_Y##index0, in##_X##index0,     \
                                          in##_Y##index1, in##_X##index1);    \
}

inline uint32_t compute_VST_SLP(uint32_t x0,
                           uint32_t y0,
                           uint32_t x1,
                           uint32_t y1,
                           int index) {
    const double base[16] = { 4096., 16384., 32768., 32768., 65536.,
            65536., 131072., 131072., 131072., 131072., 131072., 131072.,
            262144., 262144., 262144., 262144. };
    const uint32_t max_slp = 262143;
    uint32_t slp = 0;

    slp = static_cast<uint32_t>((base[index] * (y1 - y0)) / (x1 - x0) + 0.5);
    slp = std::min(slp, max_slp);

    HAL_LLD2_IF(m_logLevel, "[%s][VST_SLP%d]: %d\n", LOG_TAG, index, slp);

    return slp;
}

inline uint32_t compute_VST_ISLP(uint32_t& x0, uint32_t y0,
    uint32_t x1, uint32_t y1) {
    const double base = 131072.0;
    const uint32_t max_slp = 262143;
    uint32_t slp = 0;

    slp = static_cast<uint32_t>((base * (y1 - y0)) / (x1 - x0) + 0.5);
    slp = std::min(slp, max_slp);

    return slp;
}

uint32_t Set_VST_HW_parameters(const RNR_INPUT_STRUCT& in_params,
                               const uint32_t sensor_gain_id,
                                     RNR_OUTPUT_STRUCT& out_params) {
    int vst_std;
    const int dst_bpp = (in_params.target_frame_id < 3) ?
      in_params.bit_depth[in_params.target_frame_id] :
      in_params.bit_depth[0];
    int sbits = 16 - dst_bpp;
    const uint32_t max_val = static_cast<int>(pow(2, dst_bpp)) - 1;
    const uint32_t*
        db_data = (const uint32_t*)in_params.RNRTbl->FW_RNR_MODEL_LUT;

    HAL_LLD2_IF(m_logLevel, "[%s][Non_VHDR] BPP shifts: %d\n",
        LOG_TAG, sbits);

    int db_offset = sensor_gain_id * 87;
    vst_std = static_cast<int>(db_data[db_offset + 86]);
    vst_std = mtk_fwrnr::round(vst_std, sbits);

    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 0);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 1);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 2);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 3);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 4);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 5);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 6);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 7);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 8);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 9);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 10);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 11);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 12);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 13);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 14);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 15);
    ASSIGN_VST_XY(out_params.RNR_VST0, db_data, db_offset, sbits, max_val, 16);

    db_offset = sensor_gain_id * 87 + 17 * 2;
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 0);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 1);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 2);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 3);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 4);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 5);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 6);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 7);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 8);
    ASSIGN_VST_XY(out_params.RNR_IVST0, db_data, db_offset, sbits, max_val, 9);

    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 0, 1);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 1, 2);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 2, 3);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 3, 4);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 4, 5);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 5, 6);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 6, 7);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 7, 8);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 8, 9);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 9, 10);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 10, 11);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 11, 12);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 12, 13);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 13, 14);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 14, 15);
    ASSIGN_VST_SLP(out_params.RNR_VST0, out_params.RNR_VST0, 15, 16);

    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 0, 1);
    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 1, 2);
    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 2, 3);
    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 3, 4);
    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 4, 5);
    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 5, 6);
    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 6, 7);
    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 7, 8);
    ASSIGN_VST_ISLP0(out_params.RNR_VST0, out_params.RNR_IVST0, 8, 9);
    ASSIGN_VST_ISLP1(out_params.RNR_VST0, out_params.RNR_IVST0,
                     out_params.RNR_VST0, 9, 10);
    ASSIGN_VST_ISLP2(out_params.RNR_VST0, out_params.RNR_VST0, 10, 11);
    ASSIGN_VST_ISLP2(out_params.RNR_VST0, out_params.RNR_VST0, 11, 12);
    ASSIGN_VST_ISLP2(out_params.RNR_VST0, out_params.RNR_VST0, 12, 13);
    ASSIGN_VST_ISLP2(out_params.RNR_VST0, out_params.RNR_VST0, 13, 14);
    ASSIGN_VST_ISLP2(out_params.RNR_VST0, out_params.RNR_VST0, 14, 15);
    ASSIGN_VST_ISLP2(out_params.RNR_VST0, out_params.RNR_VST0, 15, 16);

    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP0]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP0);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP1]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP1);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP2]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP2);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP3]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP3);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP4]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP4);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP5]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP5);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP6]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP6);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP7]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP7);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP8]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP8);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP9]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP9);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP10]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP10);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP11]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP11);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP12]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP12);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP13]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP13);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP14]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP14);
    HAL_LLD2_IF(m_logLevel, "[%s][VST_ISLP15]: %d\n", LOG_TAG,
        out_params.RNR_VST0_ISLP15);

    return static_cast<uint32_t>(vst_std);
}

// Return target noise ratio decrease (normalized by NOISE_RATIO_BASE)
inline void Get_target_noise_ratio(uint16_t& target_noise_ratio,
                                   const RNR_INPUT_STRUCT& in_params,
                        const int sensor_gain_id,
                                   const int32_t exposure_id = -1) {
    const isp_fwrnr_Param& tuning = *in_params.RNRInfo;

    switch (sensor_gain_id) {
    case 0:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_0;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_0;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_0;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_0;
        break;
    case 1:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_1;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_1;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_1;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_1;
        break;
    case 2:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_2;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_2;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_2;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_2;
        break;
    case 3:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_3;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_3;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_3;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_3;
        break;
    case 4:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_4;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_4;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_4;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_4;
        break;
    case 5:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_5;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_5;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_5;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_5;
        break;
    case 6:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_6;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_6;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_6;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_6;
        break;
    case 7:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_7;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_7;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_7;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_7;
        break;
    case 8:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_8;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_8;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_8;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_8;
        break;
    case 9:
        if (exposure_id == -1)
            target_noise_ratio = tuning.FW_RNR_C_STR_9;
        else if (exposure_id == 0)
            target_noise_ratio = tuning.FW_RNR_E0_L_STR_9;
        else if (exposure_id == 1)
            target_noise_ratio = tuning.FW_RNR_E0_C_STR_9;
        else
            target_noise_ratio = tuning.FW_RNR_E1_L_STR_9;
        break;
    default:
        target_noise_ratio = 0;   // No NR
        break;
    }
}

void Set_HW_LCC_parameters(const RNR_INPUT_STRUCT& in_params,
                           const uint32_t vst_std,
                           const float str_L,
                           const float str_C,
                           RNR_OUTPUT_STRUCT& out_params) {
    const float std_gain[3] = { 0.375, 0.265, 0.626 };
    const float shrinkage_gain[5] = { 26.06044, 19.37167, 9.739394, 6.225468,
                                     1.436564 };

    const uint32_t SHRINKAGE_PREC_BASE = 1 << SHRINKAGE_wi_PRECISION_BITS;

    out_params.RNR_TH_C1 = static_cast<uint32_t>(
        std::min(65535.f, vst_std * std_gain[0] * str_C));
    out_params.RNR_TH_C2 = static_cast<uint32_t>(
        std::min(65535.f, vst_std * std_gain[1] * str_C));
    out_params.RNR_TH_L = static_cast<uint32_t>(
        std::min(65535.f, vst_std * std_gain[2] * str_C));

    HAL_LLD2_IF(m_logLevel, "[%s][Set_LCC_params] LCC: (%d, %d, %d)\n",
        LOG_TAG,
        out_params.RNR_TH_C1, out_params.RNR_TH_C2, out_params.RNR_TH_L);

    out_params.RNR_L_S0 = static_cast<uint32_t>(
        std::min(16777215.f,
            SHRINKAGE_PREC_BASE * vst_std * str_L * shrinkage_gain[0]));
    out_params.RNR_L_S1 = static_cast<uint32_t>(
        std::min(16777215.f,
            SHRINKAGE_PREC_BASE * vst_std * str_L * shrinkage_gain[1]));
    out_params.RNR_L_S2 = static_cast<uint32_t>(
        std::min(16777215.f,
            SHRINKAGE_PREC_BASE * vst_std * str_L * shrinkage_gain[2]));
    out_params.RNR_L_S3 = static_cast<uint32_t>(
        std::min(16777215.f,
            SHRINKAGE_PREC_BASE * vst_std * str_L * shrinkage_gain[3]));
    out_params.RNR_L_S4 = static_cast<uint32_t>(
        std::min(16777215.f,
            SHRINKAGE_PREC_BASE * vst_std * str_L * shrinkage_gain[4]));

    HAL_LLD2_IF(m_logLevel, "[%s][Set_LCC_params] L_S: (%d, %d, %d, %d, %d)\n",
        LOG_TAG, out_params.RNR_L_S0, out_params.RNR_L_S1, out_params.RNR_L_S2,
        out_params.RNR_L_S3, out_params.RNR_L_S4);
}

// target_NR_ratio: STD_after_NR / STD_before_NR
void Get_NR_STR(const RNR_INPUT_STRUCT& in_params,
    const uint16_t target_NR_ratio,
    const uint32_t sensor_gain_id,
    float& nr_strength, float& cnr_strength) {
    const uint32_t*
        db_data = (const uint32_t*)in_params.RNRTbl->FW_RNR_MODEL_LUT;

    float a, c;

    static_assert(sizeof(float) == sizeof(db_data[0]), "Incorrect float size");
    memcpy(&a, &db_data[1740 + sensor_gain_id * 2], sizeof(float));
    memcpy(&c, &db_data[1740 + sensor_gain_id * 2 + 1], sizeof(float));

    HAL_LLD2_IF(m_logLevel, "[%s][Get_NR_STR] (a, c) = (%f, %f)\n",
        LOG_TAG, a, c);

    const isp_fwrnr_Param& tuning = *in_params.RNRInfo;
    int cnr_flag = 0;
    switch (sensor_gain_id) {
    case 0:
        cnr_flag = tuning.FW_RNR_VST_OFST_0;
        break;
    case 1:
        cnr_flag = tuning.FW_RNR_VST_OFST_1;
        break;
    case 2:
        cnr_flag = tuning.FW_RNR_VST_OFST_2;
        break;
    case 3:
        cnr_flag = tuning.FW_RNR_VST_OFST_3;
        break;
    case 4:
        cnr_flag = tuning.FW_RNR_VST_OFST_4;
        break;
    case 5:
        cnr_flag = tuning.FW_RNR_VST_OFST_5;
        break;
    case 6:
        cnr_flag = tuning.FW_RNR_VST_OFST_6;
        break;
    case 7:
        cnr_flag = tuning.FW_RNR_VST_OFST_7;
        break;
    case 8:
        cnr_flag = tuning.FW_RNR_VST_OFST_8;
        break;
    case 9:
        cnr_flag = tuning.FW_RNR_VST_OFST_9;
        break;
    default:
        break;
    }

    float r = static_cast<float>(target_NR_ratio) / NOISE_RATIO_BASE;

    nr_strength = (r - 1) * (a * r - c);

    nr_strength = std::max(nr_strength, 0.f);

    // setup cnr_strength
    cnr_strength = nr_strength;

    if (cnr_flag == 1)

        cnr_strength = nr_strength / 2;
}

void Set_non_VHDR_mode_registers(const RNR_INPUT_STRUCT& in_params,
                                       RNR_OUTPUT_STRUCT& out_params,
                                       uint16_t& nr_ratio,
                                       uint16_t& strength_est) {
    // Non-VHDR mode: always assume 1 exposure
    const uint8_t exposure_id = 0;
    uint32_t sensor_gain_id = 0;
    uint32_t vst_std = 0;
    const RNR_INPUT_AE_INFO_T& AE_Info = in_params.AEInfo;
    const isp_fwrnr_Param& tuning = *in_params.RNRInfo;
    const uint32_t sensor_gain = AE_Info.FW_RNR_AE_E0_SENSOR_GAIN;

    sensor_gain_id = Get_nearest_sensor_gain_id(sensor_gain);

    HAL_LLD2_IF(m_logLevel, "[%s][Non_VHDR] Sensor gain: %d (%d)\n",
        LOG_TAG, sensor_gain, sensor_gain_id);

    vst_std = Set_VST_HW_parameters(in_params, sensor_gain_id, out_params);

    Get_target_noise_ratio(nr_ratio, in_params, sensor_gain_id, -1);

    // convert to target noise ratio
    nr_ratio = NOISE_RATIO_BASE - nr_ratio;

    float nr_strength = 0, cnr_strength = 0;

    if (nr_ratio < NOISE_RATIO_BASE)

        Get_NR_STR(in_params, nr_ratio, sensor_gain_id,
            nr_strength, cnr_strength);

    HAL_LLD2_IF(m_logLevel, "[%s][Non_VHDR] NR strength: (%f)\n",
        LOG_TAG, nr_strength);

    Set_HW_LCC_parameters(in_params, vst_std,
        nr_strength, cnr_strength, out_params);

    strength_est = static_cast<uint16_t>(nr_strength * NOISE_RATIO_BASE + 0.5);
}

void Set_VHDR_mode_registers(const RNR_INPUT_STRUCT& in_params,
                                   RNR_OUTPUT_STRUCT& out_params,
                                   uint16_t& nr_ratio,
                                   uint16_t& strength_est) {
    // VHDR mode
    uint32_t vst_std;

    const uint32_t sensorFeatureMode = in_params.sensorFeatureMode;
    const uint32_t target_frame_id = in_params.target_frame_id;
    const uint32_t num_of_frames = in_params.frame_num;

    uint8_t exposure_id = 0;
    uint32_t sensor_gain = 1024, sensor_gain_id = 0;

    const RNR_INPUT_AE_INFO_T& AE_Info = in_params.AEInfo;
    const isp_fwrnr_Param& tuning = *in_params.RNRInfo;

    // set exposure_id and SE_frame_id according to sensor feature mode
    switch (sensorFeatureMode) {
    case SFM_ms_2exp_se_ne:
    case SFM_stg_2exp_ne_se:
    case SFM_stg_3exp_ne_me_se:
    case SFM_fmtfc_2exp_ne_se:
    case SFM_fmtfc_3exp_ne_me_se:
    case SFM_ms_2exp_ne_se:
    case SFM_dcg_2exp_hcg_lcg:
    case SFM_dcg_3exp_hcg_lcg_sge:
    case SFM_dcg_3exp_sge_hcg_lcg:
    case SFM_lbmf_2exp_se_ne:
    case SFM_lbmf_2exp_ne_se:
    case SFM_lbmf_3exp_se_me_ne:
    case SFM_lbmf_3exp_ne_me_se:
    case SFM_tcg_3exp_hcg_mcg_lcg:
        exposure_id = target_frame_id;
        HAL_LLD2_IF(m_logLevel,
            "[%s][VHDR] Exposure numbers == Frame numbers\n", LOG_TAG);
        break;
    case SFM_dcg_3exp_dcg12_sge:
    case SFM_dcg_3exp_dcg14_sge:
    case SFM_dcg_3exp_sge_dcg12:
    case SFM_dcg_3exp_sge_dcg14:
    case SFM_qdo14_3exp_ne_mqd12:
    case SFM_qdol4_3exp_ne_mqd14:
    case SFM_qdol4_3exp_mqd12_se:
    case SFM_qdol4_3exp_mqd14_se:
        if (target_frame_id == 0)
            exposure_id = 0;
        else
            exposure_id = 2;
        HAL_LLD2_IF(m_logLevel,
            "[%s][VHDR] 3exp, 2frm: Sensor merge E0 and E1\n", LOG_TAG);
        break;
    case SFM_qdo14_4exp_mqd12_mqd12:
    case SFM_qdo14_4exp_mqd14_mqd14:
        if (target_frame_id == 0)
            exposure_id = 0;
        else
            exposure_id = 2;
        HAL_LLD2_IF(m_logLevel,
            "[%s][VHDR] 4exp, 2frm: Sensor merge (E0, E1) and (E2, E3)\n",
            LOG_TAG);
        break;
    default:
       HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Unmatched feature mode\n", LOG_TAG);
        exposure_id = target_frame_id;
    }

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Target exposure id: %d\n",
                                                         LOG_TAG, exposure_id);

    switch (exposure_id) {
    case 0:
        sensor_gain = in_params.AEInfo.FW_RNR_AE_E0_SENSOR_GAIN;
        break;
    case 1:
        sensor_gain = in_params.AEInfo.FW_RNR_AE_E1_SENSOR_GAIN;
        break;
    case 2:
        sensor_gain = in_params.AEInfo.FW_RNR_AE_E2_SENSOR_GAIN;
        break;
    case 3:
        sensor_gain = in_params.AEInfo.FW_RNR_AE_E3_SENSOR_GAIN;
        break;
    default:
        break;
    }

    sensor_gain_id = Get_nearest_sensor_gain_id(sensor_gain);

    HAL_LLD2_IF(m_logLevel, "[%s][Non_VHDR] Sensor gain: %d (%d)\n",
        LOG_TAG, sensor_gain, sensor_gain_id);

    vst_std = Set_VST_HW_parameters(in_params, sensor_gain_id, out_params);

    Get_target_noise_ratio(nr_ratio, in_params, sensor_gain_id, exposure_id);

    // if more than 1 frames and not the longest exposure
    // adjust denoising strength according to HDR ratio
    if ((exposure_id != 0) && (num_of_frames != 1)) {
        uint32_t hdr_ratio = 0;
        uint16_t max_nr_ratio_drop = 0;
        float slope = 0;
        uint16_t th0, th1;

        switch (sensor_gain_id) {
        case 0:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_0;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_0;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_0;
            break;
        case 1:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_1;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_1;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_1;
            break;
        case 2:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_2;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_2;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_2;
            break;
        case 3:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_3;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_3;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_3;
            break;
        case 4:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_4;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_4;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_4;
            break;
        case 5:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_5;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_5;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_5;
            break;
        case 6:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_6;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_6;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_6;
            break;
        case 7:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_7;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_7;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_7;
            break;
        case 8:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_8;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_8;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_8;
            break;
        case 9:
            max_nr_ratio_drop = in_params.RNRInfo->FW_RNR_E1_C_STR_9;
            th0 = in_params.RNRInfo->FW_RNR_E2_L_STR_9;
            th1 = in_params.RNRInfo->FW_RNR_E2_C_STR_9;
            break;
        default:
            th0 = 0;
            th1 = 0;
            break;
        }

        if (exposure_id == 1)
            hdr_ratio = in_params.AEInfo.FW_RNR_AE_RATIO_E0_E1;
        else if (exposure_id == 2)
            hdr_ratio = in_params.AEInfo.FW_RNR_AE_RATIO_E0_E2;
        else
            hdr_ratio = in_params.AEInfo.FW_RNR_AE_RATIO_E0_E3;

        if ((th0 != 0) && (th1 != 0)) {
            if (th0 != th1)
                slope = static_cast<float>
                           (max_nr_ratio_drop - nr_ratio) / (th1 - th0);

            if (hdr_ratio >= th1) {
                nr_ratio = max_nr_ratio_drop;
            } else if (hdr_ratio >= th0) {
                nr_ratio = nr_ratio +
                    (uint16_t)((hdr_ratio - th0) * slope + 0.5);
            }
            nr_ratio = std::min(nr_ratio, max_nr_ratio_drop);
        }
    }

    // convert from noise ratio drop to target noise ratio
    nr_ratio = std::max(NOISE_RATIO_BASE - nr_ratio, (uint32_t)0);

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR] Target noise ratio: (%d)\n",
        LOG_TAG, nr_ratio);

    // Target noise ratio to denoising strength
    float nr_strength = 0, cnr_strength = 0;

    Get_NR_STR(in_params, nr_ratio, sensor_gain_id,
        nr_strength, cnr_strength);

    HAL_LLD2_IF(m_logLevel, "[%s][VHDR][E%d] NR strength: %f\n",
        LOG_TAG, exposure_id, nr_strength);

    Set_HW_LCC_parameters(in_params, vst_std,
        nr_strength, cnr_strength, out_params);

    strength_est = static_cast<uint16_t>(nr_strength * NOISE_RATIO_BASE + 0.5);
}

void Set_transparent_mode_registers(const RNR_INPUT_STRUCT& in_params,
                                    RNR_OUTPUT_STRUCT& out_params,
                                    uint16_t& nr_ratio) {
    // Transparent mode
    const int frame_id = in_params.target_frame_id;

    uint32_t max_val = static_cast<uint32_t>(
                            pow(2, in_params.bit_depth[frame_id]) - 1);

    uint32_t disp = static_cast<uint32_t>(
                            pow(2, in_params.bit_depth[frame_id] - 4));

    out_params.RNR_VST0_X0 = out_params.RNR_IVST0_X0 = 0;
    out_params.RNR_VST0_Y0 = out_params.RNR_IVST0_Y0 = 0;
    out_params.RNR_VST0_X1 = out_params.RNR_IVST0_X1 = disp;
    out_params.RNR_VST0_Y1 = out_params.RNR_IVST0_Y1 = disp;
    out_params.RNR_VST0_X2 = out_params.RNR_IVST0_X2 = disp * 2;
    out_params.RNR_VST0_Y2 = out_params.RNR_IVST0_Y2 = disp * 2;
    out_params.RNR_VST0_X3 = out_params.RNR_IVST0_X3 = disp * 3;
    out_params.RNR_VST0_Y3 = out_params.RNR_IVST0_Y3 = disp * 3;
    out_params.RNR_VST0_X4 = out_params.RNR_IVST0_X4 = disp * 4;
    out_params.RNR_VST0_Y4 = out_params.RNR_IVST0_Y4 = disp * 4;
    out_params.RNR_VST0_X5 = out_params.RNR_IVST0_X5 = disp * 5;
    out_params.RNR_VST0_Y5 = out_params.RNR_IVST0_Y5 = disp * 5;
    out_params.RNR_VST0_X6 = out_params.RNR_IVST0_X6 = disp * 6;
    out_params.RNR_VST0_Y6 = out_params.RNR_IVST0_Y6 = disp * 6;
    out_params.RNR_VST0_X7 = out_params.RNR_IVST0_X7 = disp * 7;
    out_params.RNR_VST0_Y7 = out_params.RNR_IVST0_Y7 = disp * 7;
    out_params.RNR_VST0_X8 = out_params.RNR_IVST0_X8 = disp * 8;
    out_params.RNR_VST0_Y8 = out_params.RNR_IVST0_Y8 = disp * 8;
    out_params.RNR_VST0_X9 = out_params.RNR_IVST0_X9 = disp * 9;
    out_params.RNR_VST0_Y9 = out_params.RNR_IVST0_Y9 = disp * 9;
    out_params.RNR_VST0_X10 = disp * 10;
    out_params.RNR_VST0_Y10 = disp * 10;
    out_params.RNR_VST0_X11 = disp * 11;
    out_params.RNR_VST0_Y11 = disp * 11;
    out_params.RNR_VST0_X12 = disp * 12;
    out_params.RNR_VST0_Y12 = disp * 12;
    out_params.RNR_VST0_X13 = disp * 13;
    out_params.RNR_VST0_Y13 = disp * 13;
    out_params.RNR_VST0_X14 = disp * 14;
    out_params.RNR_VST0_Y14 = disp * 14;
    out_params.RNR_VST0_X15 = disp * 15;
    out_params.RNR_VST0_Y15 = disp * 15;
    out_params.RNR_VST0_X16 = max_val;
    out_params.RNR_VST0_Y16 = max_val;

    out_params.RNR_VST0_SLP0  = 4096;
    out_params.RNR_VST0_ISLP0 = 131072;
    out_params.RNR_VST0_SLP1  = 16384;
    out_params.RNR_VST0_ISLP1 = 131072;
    out_params.RNR_VST0_SLP2  = 32768;
    out_params.RNR_VST0_ISLP2 = 131072;
    out_params.RNR_VST0_SLP3  = 32768;
    out_params.RNR_VST0_ISLP3 = 131072;
    out_params.RNR_VST0_SLP4  = 65536;
    out_params.RNR_VST0_ISLP4 = 131072;
    out_params.RNR_VST0_SLP5  = 65536;
    out_params.RNR_VST0_ISLP5 = 131072;
    out_params.RNR_VST0_SLP6  = 131072;
    out_params.RNR_VST0_ISLP6 = 131072;
    out_params.RNR_VST0_SLP7  = 131072;
    out_params.RNR_VST0_ISLP7 = 131072;
    out_params.RNR_VST0_SLP8  = 131072;
    out_params.RNR_VST0_ISLP8 = 131072;
    out_params.RNR_VST0_SLP9  = 131072;
    out_params.RNR_VST0_ISLP9 = 131072;
    out_params.RNR_VST0_SLP10 = 131072;
    out_params.RNR_VST0_ISLP10 = 131072;
    out_params.RNR_VST0_SLP11  = 131072;
    out_params.RNR_VST0_ISLP11 = 131072;
    out_params.RNR_VST0_SLP12  = 262143;
    out_params.RNR_VST0_ISLP12 = 131072;
    out_params.RNR_VST0_SLP13  = 262143;
    out_params.RNR_VST0_ISLP13 = 131072;
    out_params.RNR_VST0_SLP14  = 262143;
    out_params.RNR_VST0_ISLP14 = 131072;
    out_params.RNR_VST0_SLP15  = 262143;
    out_params.RNR_VST0_ISLP15 = 131072;

    out_params.RNR_TH_C1 = 0;
    out_params.RNR_TH_C2 = 0;
    out_params.RNR_TH_L  = 0;
    out_params.RNR_L_S0 = 0;
    out_params.RNR_L_S1 = 0;
    out_params.RNR_L_S2 = 0;
    out_params.RNR_L_S3 = 0;
    out_params.RNR_L_S4 = 0;
    out_params.RNR_TRANSPARENT_MODE_EN = 1;

    nr_ratio = NOISE_RATIO_BASE;
}

void WriteBackReg(void* pRNR_Output, RNR_OUTPUT_STRUCT& out_params,
    const int output_type) {
#if EN_RNR_R1 || EN_RNR_R2 || EN_RNR_R3 || EN_RNR_T1
    if (output_type == -1) {
        RNR_OUTPUT_STRUCT& out
                    = *reinterpret_cast<RNR_OUTPUT_STRUCT*>(pRNR_Output);

        out = out_params;
    } else if (output_type == 0) {
        mtk_cam_uapi_regmap_raw_rnr& out =
            *reinterpret_cast<mtk_cam_uapi_regmap_raw_rnr*>(pRNR_Output);
        out.RNR_NR_TH0.bits.RNR_TH_L = out_params.RNR_TH_L;
        out.RNR_NR_TH1.bits.RNR_TH_C1 = out_params.RNR_TH_C1;
        out.RNR_NR_TH2.bits.RNR_TH_C2 = out_params.RNR_TH_C2;
        out.RNR_VST0_PT00.bits.RNR_VST0_X0 = out_params.RNR_VST0_X0;
        out.RNR_VST0_PT01.bits.RNR_VST0_Y0 = out_params.RNR_VST0_Y0;
        out.RNR_VST0_PT02.bits.RNR_VST0_X1 = out_params.RNR_VST0_X1;
        out.RNR_VST0_PT03.bits.RNR_VST0_Y1 = out_params.RNR_VST0_Y1;
        out.RNR_VST0_PT04.bits.RNR_VST0_X2 = out_params.RNR_VST0_X2;
        out.RNR_VST0_PT05.bits.RNR_VST0_Y2 = out_params.RNR_VST0_Y2;
        out.RNR_VST0_PT06.bits.RNR_VST0_X3 = out_params.RNR_VST0_X3;
        out.RNR_VST0_PT07.bits.RNR_VST0_Y3 = out_params.RNR_VST0_Y3;
        out.RNR_VST0_PT08.bits.RNR_VST0_X4 = out_params.RNR_VST0_X4;
        out.RNR_VST0_PT09.bits.RNR_VST0_Y4 = out_params.RNR_VST0_Y4;
        out.RNR_VST0_PT10.bits.RNR_VST0_X5 = out_params.RNR_VST0_X5;
        out.RNR_VST0_PT11.bits.RNR_VST0_Y5 = out_params.RNR_VST0_Y5;
        out.RNR_VST0_PT12.bits.RNR_VST0_X6 = out_params.RNR_VST0_X6;
        out.RNR_VST0_PT13.bits.RNR_VST0_Y6 = out_params.RNR_VST0_Y6;
        out.RNR_VST0_PT14.bits.RNR_VST0_X7 = out_params.RNR_VST0_X7;
        out.RNR_VST0_PT15.bits.RNR_VST0_Y7 = out_params.RNR_VST0_Y7;
        out.RNR_VST0_PT16.bits.RNR_VST0_X8 = out_params.RNR_VST0_X8;
        out.RNR_VST0_PT17.bits.RNR_VST0_Y8 = out_params.RNR_VST0_Y8;
        out.RNR_VST0_PT18.bits.RNR_VST0_X9 = out_params.RNR_VST0_X9;
        out.RNR_VST0_PT19.bits.RNR_VST0_Y9 = out_params.RNR_VST0_Y9;
        out.RNR_VST0_PT20.bits.RNR_VST0_X10 = out_params.RNR_VST0_X10;
        out.RNR_VST0_PT21.bits.RNR_VST0_Y10 = out_params.RNR_VST0_Y10;
        out.RNR_VST0_PT22.bits.RNR_VST0_X11 = out_params.RNR_VST0_X11;
        out.RNR_VST0_PT23.bits.RNR_VST0_Y11 = out_params.RNR_VST0_Y11;
        out.RNR_VST0_PT24.bits.RNR_VST0_X12 = out_params.RNR_VST0_X12;
        out.RNR_VST0_PT25.bits.RNR_VST0_Y12 = out_params.RNR_VST0_Y12;
        out.RNR_VST0_PT26.bits.RNR_VST0_X13 = out_params.RNR_VST0_X13;
        out.RNR_VST0_PT27.bits.RNR_VST0_Y13 = out_params.RNR_VST0_Y13;
        out.RNR_VST0_PT28.bits.RNR_VST0_X14 = out_params.RNR_VST0_X14;
        out.RNR_VST0_PT29.bits.RNR_VST0_Y14 = out_params.RNR_VST0_Y14;
        out.RNR_VST0_PT30.bits.RNR_VST0_X15 = out_params.RNR_VST0_X15;
        out.RNR_VST0_PT31.bits.RNR_VST0_Y15 = out_params.RNR_VST0_Y15;
        out.RNR_VST0_PT32.bits.RNR_VST0_X16 = out_params.RNR_VST0_X16;
        out.RNR_VST0_PT33.bits.RNR_VST0_Y16 = out_params.RNR_VST0_Y16;
        out.RNR_IVST0_PT00.bits.RNR_IVST0_X0 = out_params.RNR_IVST0_X0;
        out.RNR_IVST0_PT01.bits.RNR_IVST0_Y0 = out_params.RNR_IVST0_Y0;
        out.RNR_IVST0_PT02.bits.RNR_IVST0_X1 = out_params.RNR_IVST0_X1;
        out.RNR_IVST0_PT03.bits.RNR_IVST0_Y1 = out_params.RNR_IVST0_Y1;
        out.RNR_IVST0_PT04.bits.RNR_IVST0_X2 = out_params.RNR_IVST0_X2;
        out.RNR_IVST0_PT05.bits.RNR_IVST0_Y2 = out_params.RNR_IVST0_Y2;
        out.RNR_IVST0_PT06.bits.RNR_IVST0_X3 = out_params.RNR_IVST0_X3;
        out.RNR_IVST0_PT07.bits.RNR_IVST0_Y3 = out_params.RNR_IVST0_Y3;
        out.RNR_IVST0_PT08.bits.RNR_IVST0_X4 = out_params.RNR_IVST0_X4;
        out.RNR_IVST0_PT09.bits.RNR_IVST0_Y4 = out_params.RNR_IVST0_Y4;
        out.RNR_IVST0_PT10.bits.RNR_IVST0_X5 = out_params.RNR_IVST0_X5;
        out.RNR_IVST0_PT11.bits.RNR_IVST0_Y5 = out_params.RNR_IVST0_Y5;
        out.RNR_IVST0_PT12.bits.RNR_IVST0_X6 = out_params.RNR_IVST0_X6;
        out.RNR_IVST0_PT13.bits.RNR_IVST0_Y6 = out_params.RNR_IVST0_Y6;
        out.RNR_IVST0_PT14.bits.RNR_IVST0_X7 = out_params.RNR_IVST0_X7;
        out.RNR_IVST0_PT15.bits.RNR_IVST0_Y7 = out_params.RNR_IVST0_Y7;
        out.RNR_IVST0_PT16.bits.RNR_IVST0_X8 = out_params.RNR_IVST0_X8;
        out.RNR_IVST0_PT17.bits.RNR_IVST0_Y8 = out_params.RNR_IVST0_Y8;
        out.RNR_IVST0_PT18.bits.RNR_IVST0_X9 = out_params.RNR_IVST0_X9;
        out.RNR_IVST0_PT19.bits.RNR_IVST0_Y9 = out_params.RNR_IVST0_Y9;
        out.RNR_VST0_SLP00.bits.RNR_VST0_SLP0 = out_params.RNR_VST0_SLP0;
        out.RNR_VST0_SLP01.bits.RNR_VST0_ISLP0 = out_params.RNR_VST0_ISLP0;
        out.RNR_VST0_SLP02.bits.RNR_VST0_SLP1 = out_params.RNR_VST0_SLP1;
        out.RNR_VST0_SLP03.bits.RNR_VST0_ISLP1 = out_params.RNR_VST0_ISLP1;
        out.RNR_VST0_SLP04.bits.RNR_VST0_SLP2 = out_params.RNR_VST0_SLP2;
        out.RNR_VST0_SLP05.bits.RNR_VST0_ISLP2 = out_params.RNR_VST0_ISLP2;
        out.RNR_VST0_SLP06.bits.RNR_VST0_SLP3 = out_params.RNR_VST0_SLP3;
        out.RNR_VST0_SLP07.bits.RNR_VST0_ISLP3 = out_params.RNR_VST0_ISLP3;
        out.RNR_VST0_SLP08.bits.RNR_VST0_SLP4 = out_params.RNR_VST0_SLP4;
        out.RNR_VST0_SLP09.bits.RNR_VST0_ISLP4 = out_params.RNR_VST0_ISLP4;
        out.RNR_VST0_SLP10.bits.RNR_VST0_SLP5 = out_params.RNR_VST0_SLP5;
        out.RNR_VST0_SLP11.bits.RNR_VST0_ISLP5 = out_params.RNR_VST0_ISLP5;
        out.RNR_VST0_SLP12.bits.RNR_VST0_SLP6 = out_params.RNR_VST0_SLP6;
        out.RNR_VST0_SLP13.bits.RNR_VST0_ISLP6 = out_params.RNR_VST0_ISLP6;
        out.RNR_VST0_SLP14.bits.RNR_VST0_SLP7 = out_params.RNR_VST0_SLP7;
        out.RNR_VST0_SLP15.bits.RNR_VST0_ISLP7 = out_params.RNR_VST0_ISLP7;
        out.RNR_VST0_SLP16.bits.RNR_VST0_SLP8 = out_params.RNR_VST0_SLP8;
        out.RNR_VST0_SLP17.bits.RNR_VST0_ISLP8 = out_params.RNR_VST0_ISLP8;
        out.RNR_VST0_SLP18.bits.RNR_VST0_SLP9 = out_params.RNR_VST0_SLP9;
        out.RNR_VST0_SLP19.bits.RNR_VST0_ISLP9 = out_params.RNR_VST0_ISLP9;
        out.RNR_VST0_SLP20.bits.RNR_VST0_SLP10 = out_params.RNR_VST0_SLP10;
        out.RNR_VST0_SLP21.bits.RNR_VST0_ISLP10 = out_params.RNR_VST0_ISLP10;
        out.RNR_VST0_SLP22.bits.RNR_VST0_SLP11 = out_params.RNR_VST0_SLP11;
        out.RNR_VST0_SLP23.bits.RNR_VST0_ISLP11 = out_params.RNR_VST0_ISLP11;
        out.RNR_VST0_SLP24.bits.RNR_VST0_SLP12 = out_params.RNR_VST0_SLP12;
        out.RNR_VST0_SLP25.bits.RNR_VST0_ISLP12 = out_params.RNR_VST0_ISLP12;
        out.RNR_VST0_SLP26.bits.RNR_VST0_SLP13 = out_params.RNR_VST0_SLP13;
        out.RNR_VST0_SLP27.bits.RNR_VST0_ISLP13 = out_params.RNR_VST0_ISLP13;
        out.RNR_VST0_SLP28.bits.RNR_VST0_SLP14 = out_params.RNR_VST0_SLP14;
        out.RNR_VST0_SLP29.bits.RNR_VST0_ISLP14 = out_params.RNR_VST0_ISLP14;
        out.RNR_VST0_SLP30.bits.RNR_VST0_SLP15 = out_params.RNR_VST0_SLP15;
        out.RNR_VST0_SLP31.bits.RNR_VST0_ISLP15 = out_params.RNR_VST0_ISLP15;

        out.RNR_NR_STRENGTH0.bits.RNR_L_S0 = out_params.RNR_L_S0;
        out.RNR_NR_STRENGTH1.bits.RNR_L_S1 = out_params.RNR_L_S1;
        out.RNR_NR_STRENGTH2.bits.RNR_L_S2 = out_params.RNR_L_S2;
        out.RNR_NR_STRENGTH3.bits.RNR_L_S3 = out_params.RNR_L_S3;
        out.RNR_NR_STRENGTH4.bits.RNR_L_S4 = out_params.RNR_L_S4;

        out.RNR_MODE_EN.bits.RNR_TRANSPARENT_MODE_EN =
                                         out_params.RNR_TRANSPARENT_MODE_EN;
        out.RNR_MODE_EN.bits.RNR_CFLT_MODE =
                                         out_params.RNR_CFLT_MODE;
        out.RNR_MODE_EN.bits.RNR_W_MODE = out_params.RNR_W_MODE;
    } else {
        mtk_img_uapi_regmap_raw_rnr& out =
            *reinterpret_cast<mtk_img_uapi_regmap_raw_rnr*>(pRNR_Output);

        out.RNR_NR_TH0.bits.RNR_TH_L = out_params.RNR_TH_L;
        out.RNR_NR_TH1.bits.RNR_TH_C1 = out_params.RNR_TH_C1;
        out.RNR_NR_TH2.bits.RNR_TH_C2 = out_params.RNR_TH_C2;

        out.RNR_VST0_PT00.bits.RNR_VST0_X0 = out_params.RNR_VST0_X0;
        out.RNR_VST0_PT01.bits.RNR_VST0_Y0 = out_params.RNR_VST0_Y0;
        out.RNR_VST0_PT02.bits.RNR_VST0_X1 = out_params.RNR_VST0_X1;
        out.RNR_VST0_PT03.bits.RNR_VST0_Y1 = out_params.RNR_VST0_Y1;
        out.RNR_VST0_PT04.bits.RNR_VST0_X2 = out_params.RNR_VST0_X2;
        out.RNR_VST0_PT05.bits.RNR_VST0_Y2 = out_params.RNR_VST0_Y2;
        out.RNR_VST0_PT06.bits.RNR_VST0_X3 = out_params.RNR_VST0_X3;
        out.RNR_VST0_PT07.bits.RNR_VST0_Y3 = out_params.RNR_VST0_Y3;
        out.RNR_VST0_PT08.bits.RNR_VST0_X4 = out_params.RNR_VST0_X4;
        out.RNR_VST0_PT09.bits.RNR_VST0_Y4 = out_params.RNR_VST0_Y4;
        out.RNR_VST0_PT10.bits.RNR_VST0_X5 = out_params.RNR_VST0_X5;
        out.RNR_VST0_PT11.bits.RNR_VST0_Y5 = out_params.RNR_VST0_Y5;
        out.RNR_VST0_PT12.bits.RNR_VST0_X6 = out_params.RNR_VST0_X6;
        out.RNR_VST0_PT13.bits.RNR_VST0_Y6 = out_params.RNR_VST0_Y6;
        out.RNR_VST0_PT14.bits.RNR_VST0_X7 = out_params.RNR_VST0_X7;
        out.RNR_VST0_PT15.bits.RNR_VST0_Y7 = out_params.RNR_VST0_Y7;
        out.RNR_VST0_PT16.bits.RNR_VST0_X8 = out_params.RNR_VST0_X8;
        out.RNR_VST0_PT17.bits.RNR_VST0_Y8 = out_params.RNR_VST0_Y8;
        out.RNR_VST0_PT18.bits.RNR_VST0_X9 = out_params.RNR_VST0_X9;
        out.RNR_VST0_PT19.bits.RNR_VST0_Y9 = out_params.RNR_VST0_Y9;
        out.RNR_VST0_PT20.bits.RNR_VST0_X10 = out_params.RNR_VST0_X10;
        out.RNR_VST0_PT21.bits.RNR_VST0_Y10 = out_params.RNR_VST0_Y10;
        out.RNR_VST0_PT22.bits.RNR_VST0_X11 = out_params.RNR_VST0_X11;
        out.RNR_VST0_PT23.bits.RNR_VST0_Y11 = out_params.RNR_VST0_Y11;
        out.RNR_VST0_PT24.bits.RNR_VST0_X12 = out_params.RNR_VST0_X12;
        out.RNR_VST0_PT25.bits.RNR_VST0_Y12 = out_params.RNR_VST0_Y12;
        out.RNR_VST0_PT26.bits.RNR_VST0_X13 = out_params.RNR_VST0_X13;
        out.RNR_VST0_PT27.bits.RNR_VST0_Y13 = out_params.RNR_VST0_Y13;
        out.RNR_VST0_PT28.bits.RNR_VST0_X14 = out_params.RNR_VST0_X14;
        out.RNR_VST0_PT29.bits.RNR_VST0_Y14 = out_params.RNR_VST0_Y14;
        out.RNR_VST0_PT30.bits.RNR_VST0_X15 = out_params.RNR_VST0_X15;
        out.RNR_VST0_PT31.bits.RNR_VST0_Y15 = out_params.RNR_VST0_Y15;
        out.RNR_VST0_PT32.bits.RNR_VST0_X16 = out_params.RNR_VST0_X16;
        out.RNR_VST0_PT33.bits.RNR_VST0_Y16 = out_params.RNR_VST0_Y16;
        out.RNR_IVST0_PT00.bits.RNR_IVST0_X0 = out_params.RNR_IVST0_X0;
        out.RNR_IVST0_PT01.bits.RNR_IVST0_Y0 = out_params.RNR_IVST0_Y0;
        out.RNR_IVST0_PT02.bits.RNR_IVST0_X1 = out_params.RNR_IVST0_X1;
        out.RNR_IVST0_PT03.bits.RNR_IVST0_Y1 = out_params.RNR_IVST0_Y1;
        out.RNR_IVST0_PT04.bits.RNR_IVST0_X2 = out_params.RNR_IVST0_X2;
        out.RNR_IVST0_PT05.bits.RNR_IVST0_Y2 = out_params.RNR_IVST0_Y2;
        out.RNR_IVST0_PT06.bits.RNR_IVST0_X3 = out_params.RNR_IVST0_X3;
        out.RNR_IVST0_PT07.bits.RNR_IVST0_Y3 = out_params.RNR_IVST0_Y3;
        out.RNR_IVST0_PT08.bits.RNR_IVST0_X4 = out_params.RNR_IVST0_X4;
        out.RNR_IVST0_PT09.bits.RNR_IVST0_Y4 = out_params.RNR_IVST0_Y4;
        out.RNR_IVST0_PT10.bits.RNR_IVST0_X5 = out_params.RNR_IVST0_X5;
        out.RNR_IVST0_PT11.bits.RNR_IVST0_Y5 = out_params.RNR_IVST0_Y5;
        out.RNR_IVST0_PT12.bits.RNR_IVST0_X6 = out_params.RNR_IVST0_X6;
        out.RNR_IVST0_PT13.bits.RNR_IVST0_Y6 = out_params.RNR_IVST0_Y6;
        out.RNR_IVST0_PT14.bits.RNR_IVST0_X7 = out_params.RNR_IVST0_X7;
        out.RNR_IVST0_PT15.bits.RNR_IVST0_Y7 = out_params.RNR_IVST0_Y7;
        out.RNR_IVST0_PT16.bits.RNR_IVST0_X8 = out_params.RNR_IVST0_X8;
        out.RNR_IVST0_PT17.bits.RNR_IVST0_Y8 = out_params.RNR_IVST0_Y8;
        out.RNR_IVST0_PT18.bits.RNR_IVST0_X9 = out_params.RNR_IVST0_X9;
        out.RNR_IVST0_PT19.bits.RNR_IVST0_Y9 = out_params.RNR_IVST0_Y9;
        out.RNR_VST0_SLP00.bits.RNR_VST0_SLP0 = out_params.RNR_VST0_SLP0;
        out.RNR_VST0_SLP01.bits.RNR_VST0_ISLP0 = out_params.RNR_VST0_ISLP0;
        out.RNR_VST0_SLP02.bits.RNR_VST0_SLP1 = out_params.RNR_VST0_SLP1;
        out.RNR_VST0_SLP03.bits.RNR_VST0_ISLP1 = out_params.RNR_VST0_ISLP1;
        out.RNR_VST0_SLP04.bits.RNR_VST0_SLP2 = out_params.RNR_VST0_SLP2;
        out.RNR_VST0_SLP05.bits.RNR_VST0_ISLP2 = out_params.RNR_VST0_ISLP2;
        out.RNR_VST0_SLP06.bits.RNR_VST0_SLP3 = out_params.RNR_VST0_SLP3;
        out.RNR_VST0_SLP07.bits.RNR_VST0_ISLP3 = out_params.RNR_VST0_ISLP3;
        out.RNR_VST0_SLP08.bits.RNR_VST0_SLP4 = out_params.RNR_VST0_SLP4;
        out.RNR_VST0_SLP09.bits.RNR_VST0_ISLP4 = out_params.RNR_VST0_ISLP4;
        out.RNR_VST0_SLP10.bits.RNR_VST0_SLP5 = out_params.RNR_VST0_SLP5;
        out.RNR_VST0_SLP11.bits.RNR_VST0_ISLP5 = out_params.RNR_VST0_ISLP5;
        out.RNR_VST0_SLP12.bits.RNR_VST0_SLP6 = out_params.RNR_VST0_SLP6;
        out.RNR_VST0_SLP13.bits.RNR_VST0_ISLP6 = out_params.RNR_VST0_ISLP6;
        out.RNR_VST0_SLP14.bits.RNR_VST0_SLP7 = out_params.RNR_VST0_SLP7;
        out.RNR_VST0_SLP15.bits.RNR_VST0_ISLP7 = out_params.RNR_VST0_ISLP7;
        out.RNR_VST0_SLP16.bits.RNR_VST0_SLP8 = out_params.RNR_VST0_SLP8;
        out.RNR_VST0_SLP17.bits.RNR_VST0_ISLP8 = out_params.RNR_VST0_ISLP8;
        out.RNR_VST0_SLP18.bits.RNR_VST0_SLP9 = out_params.RNR_VST0_SLP9;
        out.RNR_VST0_SLP19.bits.RNR_VST0_ISLP9 = out_params.RNR_VST0_ISLP9;
        out.RNR_VST0_SLP20.bits.RNR_VST0_SLP10 = out_params.RNR_VST0_SLP10;
        out.RNR_VST0_SLP21.bits.RNR_VST0_ISLP10 = out_params.RNR_VST0_ISLP10;
        out.RNR_VST0_SLP22.bits.RNR_VST0_SLP11 = out_params.RNR_VST0_SLP11;
        out.RNR_VST0_SLP23.bits.RNR_VST0_ISLP11 = out_params.RNR_VST0_ISLP11;
        out.RNR_VST0_SLP24.bits.RNR_VST0_SLP12 = out_params.RNR_VST0_SLP12;
        out.RNR_VST0_SLP25.bits.RNR_VST0_ISLP12 = out_params.RNR_VST0_ISLP12;
        out.RNR_VST0_SLP26.bits.RNR_VST0_SLP13 = out_params.RNR_VST0_SLP13;
        out.RNR_VST0_SLP27.bits.RNR_VST0_ISLP13 = out_params.RNR_VST0_ISLP13;
        out.RNR_VST0_SLP28.bits.RNR_VST0_SLP14 = out_params.RNR_VST0_SLP14;
        out.RNR_VST0_SLP29.bits.RNR_VST0_ISLP14 = out_params.RNR_VST0_ISLP14;
        out.RNR_VST0_SLP30.bits.RNR_VST0_SLP15 = out_params.RNR_VST0_SLP15;
        out.RNR_VST0_SLP31.bits.RNR_VST0_ISLP15 = out_params.RNR_VST0_ISLP15;

        out.RNR_NR_STRENGTH0.bits.RNR_L_S0 = out_params.RNR_L_S0;
        out.RNR_NR_STRENGTH1.bits.RNR_L_S1 = out_params.RNR_L_S1;
        out.RNR_NR_STRENGTH2.bits.RNR_L_S2 = out_params.RNR_L_S2;
        out.RNR_NR_STRENGTH3.bits.RNR_L_S3 = out_params.RNR_L_S3;
        out.RNR_NR_STRENGTH4.bits.RNR_L_S4 = out_params.RNR_L_S4;

        out.RNR_MODE_EN.bits.RNR_TRANSPARENT_MODE_EN
                                   = out_params.RNR_TRANSPARENT_MODE_EN;
        out.RNR_MODE_EN.bits.RNR_CFLT_MODE = out_params.RNR_CFLT_MODE;
        out.RNR_MODE_EN.bits.RNR_W_MODE = out_params.RNR_W_MODE;
    }
#endif
}

#define REVERSED_ASSIGN_VST_PARAMS(out, in, index)  \
  {                                                 \
    out.FW_RNR_VST_A1_##index = in->FW_RNR_VST_A1_##index;   \
    out.FW_RNR_VST_A0_##index = in->FW_RNR_VST_A0_##index;   \
    out.FW_RNR_VST_A2_##index = in->FW_RNR_VST_A2_##index;   \
    out.FW_RNR_VST_RNG_##index = in->FW_RNR_VST_RNG_##index; \
    out.FW_RNR_VST_OFST_##index = in->FW_RNR_VST_OFST_##index;  \
    out.FW_RNR_VST_STD_##index = in->FW_RNR_VST_STD_##index; \
  }


#define REVERSED_ASSIGN_NR_PARAMS(out, in, index)                 \
  {                                                               \
    out.FW_RNR_L_STR_##index = in->FW_RNR_L_STR_##index;           \
    out.FW_RNR_C_STR_##index = in->FW_RNR_C_STR_##index;           \
    out.FW_RNR_E0_L_STR_##index = in->FW_RNR_E0_L_STR_##index;     \
    out.FW_RNR_E0_C_STR_##index = in->FW_RNR_E0_C_STR_##index;     \
    out.FW_RNR_E1_L_STR_##index = in->FW_RNR_E1_L_STR_##index;     \
    out.FW_RNR_E1_C_STR_##index = in->FW_RNR_E1_C_STR_##index;     \
    out.FW_RNR_E2_L_STR_##index = in->FW_RNR_E2_L_STR_##index;     \
    out.FW_RNR_E2_C_STR_##index = in->FW_RNR_E2_C_STR_##index;     \
  }

void WriteRNRExifInfo(rnr_exif_info* exif_info,
                      const RNR_INPUT_STRUCT& in_params,
                      const int output_type) {
    float fnm;
    const uint64_t max_shutter = ((uint64_t)1 << 32) - 1;

    rnr_exif_info::stFW_RNR_AE_INFO& ExifAEInfo = exif_info->FW_RNR_AE_INFO;
    rnr_exif_info::stFW_RNR_VST& ExifVST = exif_info->FW_RNR_VST;
    rnr_exif_info::stFW_RNR_NR_TUNING& ExifTuning =
                                     exif_info->FW_RNR_NR_TUNING;

    exif_info->FW_RNR_VERSION = RNRVERSION_DIGIT;
    exif_info->FW_RNR_EN = 1;
    exif_info->FW_RNR_OUTPUT_TYPE = output_type;
    exif_info->FW_RNR_MODE = in_params.mode;
    exif_info->FW_RNR_VHDR_SENSOR_FEATURE_MODE = in_params.sensorFeatureMode;
    exif_info->FW_RNR_FRAME_NUM = in_params.frame_num;
    exif_info->FW_RNR_TARGET_FRAME_ID = in_params.target_frame_id;
    if (in_params.target_frame_id == 0)
        exif_info->FW_RNR_BIT_DEPTH_0 = in_params.bit_depth[0];
    else if (in_params.target_frame_id == 1)
        exif_info->FW_RNR_BIT_DEPTH_1 = in_params.bit_depth[1];
    else
        exif_info->FW_RNR_BIT_DEPTH_2 = in_params.bit_depth[2];

    const RNR_INPUT_AE_INFO_T& AEInfo = in_params.AEInfo;

    ExifAEInfo.FW_RNR_AE_EXP_NUM = AEInfo.FW_RNR_AE_EXP_NUM;
    ExifAEInfo.FW_RNR_AE_E0_SHUTTER =
        std::min(AEInfo.FW_RNR_AE_E0_SHUTTER, max_shutter);
    ExifAEInfo.FW_RNR_AE_E0_SENSOR_GAIN = AEInfo.FW_RNR_AE_E0_SENSOR_GAIN;
    ExifAEInfo.FW_RNR_AE_E0_CG_GAIN = AEInfo.FW_RNR_AE_E0_CG_GAIN;
    ExifAEInfo.FW_RNR_AE_E1_SHUTTER =
        std::min(AEInfo.FW_RNR_AE_E1_SHUTTER, max_shutter);
    ExifAEInfo.FW_RNR_AE_E1_SENSOR_GAIN = AEInfo.FW_RNR_AE_E1_SENSOR_GAIN;
    ExifAEInfo.FW_RNR_AE_E1_CG_GAIN = AEInfo.FW_RNR_AE_E1_CG_GAIN;
    ExifAEInfo.FW_RNR_AE_E2_SHUTTER =
        std::min(AEInfo.FW_RNR_AE_E2_SHUTTER, max_shutter);
    ExifAEInfo.FW_RNR_AE_E2_SENSOR_GAIN = AEInfo.FW_RNR_AE_E2_SENSOR_GAIN;
    ExifAEInfo.FW_RNR_AE_E2_CG_GAIN = AEInfo.FW_RNR_AE_E2_CG_GAIN;
    ExifAEInfo.FW_RNR_AE_E3_SHUTTER =
        std::min(AEInfo.FW_RNR_AE_E3_SHUTTER, max_shutter);
    ExifAEInfo.FW_RNR_AE_E3_SENSOR_GAIN = AEInfo.FW_RNR_AE_E3_SENSOR_GAIN;
    ExifAEInfo.FW_RNR_AE_E3_CG_GAIN = AEInfo.FW_RNR_AE_E3_CG_GAIN;
    ExifAEInfo.FW_RNR_AE_RATIO_E0_E1 = AEInfo.FW_RNR_AE_RATIO_E0_E1;
    ExifAEInfo.FW_RNR_AE_RATIO_E0_E2 = AEInfo.FW_RNR_AE_RATIO_E0_E2;
    ExifAEInfo.FW_RNR_AE_RATIO_E0_E3 = AEInfo.FW_RNR_AE_RATIO_E0_E3;
    ExifAEInfo.FW_RNR_AE_RATIO_E1_E2 = AEInfo.FW_RNR_AE_RATIO_E1_E2;
    ExifAEInfo.FW_RNR_AE_RATIO_E1_E3 = AEInfo.FW_RNR_AE_RATIO_E1_E3;
    ExifAEInfo.FW_RNR_AE_RATIO_E2_E3 = AEInfo.FW_RNR_AE_RATIO_E2_E3;

    ExifVST.FW_RNR_VST_MODE = in_params.RNRInfo->FW_RNR_VST_MODE;
    ExifVST.FW_RNR_VST_M1 = in_params.RNRInfo->FW_RNR_VST_M1;
    ExifVST.FW_RNR_VST_C1 = in_params.RNRInfo->FW_RNR_VST_C1;
    ExifVST.FW_RNR_VST_M0 = in_params.RNRInfo->FW_RNR_VST_M0;
    ExifVST.FW_RNR_VST_C0 = in_params.RNRInfo->FW_RNR_VST_C0;

    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 0);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 1);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 2);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 3);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 4);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 5);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 6);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 7);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 8);
    REVERSED_ASSIGN_VST_PARAMS(ExifVST, in_params.RNRInfo, 9);

    ExifTuning.FW_RNR_VHDR_NR_MODE = in_params.RNRInfo->FW_RNR_VHDR_NR_MODE;
    ExifTuning.FW_RNR_VHDR_USE_HDR_RATIO =
        in_params.RNRInfo->FW_RNR_VHDR_USE_HDR_RATIO;
    ExifTuning.FW_RNR_REDUCTION_RAT = in_params.RNRInfo->FW_RNR_REDUCTION_RAT;
    ExifTuning.FW_RNR_CTRL_RSV0 = in_params.RNRInfo->FW_RNR_CTRL_RSV0;
    ExifTuning.FW_RNR_C_RAT = in_params.RNRInfo->FW_RNR_C_RAT;
    ExifTuning.FW_RNR_C_GAIN_TH = in_params.RNRInfo->FW_RNR_C_GAIN_TH;
    ExifTuning.FW_RNR_NR_RSV0 = in_params.RNRInfo->FW_RNR_NR_RSV0;

    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 0);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 1);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 2);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 3);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 4);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 5);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 6);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 7);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 8);
    REVERSED_ASSIGN_NR_PARAMS(ExifTuning, in_params.RNRInfo, 9);

    ExifTuning.FW_RNR_HDR_RATIO_TH0 = in_params.RNRInfo->FW_RNR_HDR_RATIO_TH0;
    ExifTuning.FW_RNR_HDR_RATIO_TH1 = in_params.RNRInfo->FW_RNR_HDR_RATIO_TH1;
    ExifTuning.FW_RNR_HDR_RATIO_MAX_STR =
        in_params.RNRInfo->FW_RNR_HDR_RATIO_MAX_STR;

    ExifTuning.FW_RNR_NR_RSV1 = 0;
    ExifTuning.FW_RNR_NR_RSV2 = 0;
    ExifTuning.FW_RNR_NR_RSV3 = 0;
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
}

int fwRNRCore(const RNR_INPUT_STRUCT& in_params,
                              void* pRNR_Output,
                              uint32_t& NoiseRatio_Estimate,
                              const int output_type,
                              const int dump_exif,
                              rnr_exif_info* exif_info) {
    int RetCode = S_RNR_OK;

    m_logLevel = mtk::isphal::GET_PROP("vendor.debug.rnr.log.level", 0);

    RNR_OUTPUT_STRUCT out_params = {};

    HAL_LLD2_IF(m_logLevel, "[%s] FW RNR_Main (%s)\n", LOG_TAG, RNRVERSION);
    HAL_LLD2_IF(m_logLevel, "[%s] output_type (%d)\n", LOG_TAG, output_type);
    HAL_LLD2_IF(m_logLevel, "[%s] rnr_mode (%d)\n", LOG_TAG, in_params.mode);

    uint16_t nr_ratio = NOISE_RATIO_BASE;

    uint16_t nr_str_est = 0;

    out_params.RNR_W_MODE = 0;

    if (in_params.mode == 0) {
        // Non-VHDR mode
        Set_non_VHDR_mode_registers(in_params, out_params,
                                    nr_ratio, nr_str_est);
        out_params.RNR_TRANSPARENT_MODE_EN =
                          (in_params.RNRInfo->FW_RNR_CTRL_RSV0 & 0x1);
        out_params.RNR_W_MODE = (in_params.w_mode & 0x4) >> 2;
    } else if (in_params.mode == 1) {
        // VHDR mode
        Set_VHDR_mode_registers(in_params, out_params, nr_ratio, nr_str_est);

        if (in_params.target_frame_id == 0) {
            out_params.RNR_TRANSPARENT_MODE_EN =
                      (in_params.RNRInfo->FW_RNR_CTRL_RSV0 & 0x1);
            out_params.RNR_W_MODE = (in_params.w_mode & 0x4) >> 2;
        } else if (in_params.target_frame_id == 1) {
            out_params.RNR_TRANSPARENT_MODE_EN =
                      (in_params.RNRInfo->FW_RNR_CTRL_RSV0 & 0x2);
            out_params.RNR_W_MODE = (in_params.w_mode & 0x2) >> 1;
        } else {
            out_params.RNR_TRANSPARENT_MODE_EN =
                      (in_params.RNRInfo->FW_RNR_CTRL_RSV0 & 0x4);
            out_params.RNR_W_MODE = (in_params.w_mode & 0x1);
        }
    } else if (in_params.mode == 2) {
        // Transparent mode
        Set_transparent_mode_registers(in_params, out_params, nr_ratio);
        out_params.RNR_TRANSPARENT_MODE_EN = 1;
    }

    out_params.RNR_CFLT_MODE = in_params.RNRInfo->FW_RNR_NR_RSV0;

    NoiseRatio_Estimate = nr_ratio;

    out_params.RNR_NR_RATIO = nr_ratio;

    HAL_LLD2_IF(m_logLevel, "[%s] Noise ratio after NR (%d)\n",
        LOG_TAG, NoiseRatio_Estimate);

    WriteBackReg(pRNR_Output, out_params, output_type);

    HAL_LLD2_IF(m_logLevel, "[%s] Write EXIF Info. (%d)\n", LOG_TAG, dump_exif);

    // *logEstimated_NoiseRatio[target_frame_id] = Estimated_NoiseRatio;

    if (dump_exif == 1) {
        WriteRNRExifInfo(exif_info, in_params, output_type);

        if (in_params.target_frame_id == 0) {
            exif_info->FW_RNR_NR_TUNING.FW_RNR_NR_RATIO_EST0 =
                                                   NoiseRatio_Estimate;
            exif_info->FW_RNR_NR_TUNING.FW_RNR_NR_STR_EST0 = nr_str_est;
        } else if (in_params.target_frame_id == 1) {
            exif_info->FW_RNR_NR_TUNING.FW_RNR_NR_RATIO_EST1 =
                                                   NoiseRatio_Estimate;
            exif_info->FW_RNR_NR_TUNING.FW_RNR_NR_STR_EST1 = nr_str_est;
        } else {
            exif_info->FW_RNR_NR_TUNING.FW_RNR_NR_RATIO_EST2 =
                                                   NoiseRatio_Estimate;
            exif_info->FW_RNR_NR_TUNING.FW_RNR_NR_STR_EST2 = nr_str_est;
        }
    }

    HAL_LLD2_IF(m_logLevel, "[%s] End of RNR FW core!\n", LOG_TAG);

    return RetCode;
}
