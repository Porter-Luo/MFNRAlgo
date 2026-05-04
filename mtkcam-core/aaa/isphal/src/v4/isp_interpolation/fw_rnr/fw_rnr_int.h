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
#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_RNR_FW_RNR_INT_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_RNR_FW_RNR_INT_H_

#define ERRCODE(modid, errid)                                         \
  (static_cast<int>(static_cast<unsigned int>(0x80000000) |           \
                    static_cast<unsigned int>((modid & 0x7f) << 24) | \
                    static_cast<unsigned int>(errid & 0xffff)))

#define OKCODE(modid, okid)                                           \
  (static_cast<int>(static_cast<unsigned int>(0x00000000) |           \
                    static_cast<unsigned int>((modid & 0x7f) << 24) | \
                    static_cast<unsigned int>(okid & 0xffff)))

#define SUCCEEDED(Status) (static_cast<int>(Status) >= 0)
#define FAILED(Status) (static_cast<int>(Status) < 0)
#define MODULE_MTK_RNR (0)  // Temp value
#define MTK_RNR_OKCODE(errid) OKCODE(MODULE_MTK_RNR, errid)
#define S_RNR_OK MTK_RNR_OKCODE(0x0000)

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

const uint8_t  SHRINKAGE_wi_PRECISION_BITS = 6;

const uint32_t NOISE_RATIO_BITS = 9;
const uint32_t NOISE_RATIO_BASE = 1 << NOISE_RATIO_BITS;

struct st_VST_LUT {
    uint32_t VST_X[17] = { 0 };
    uint32_t VST_Y[17] = { 0 };
    uint32_t IVST_X[10] = { 0 };
    uint32_t IVST_Y[10] = { 0 };
    uint32_t fwd_slope[16] = { 0 };
    uint32_t inv_slope[16] = { 0 };
};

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
    SFM_lbmf_2exp_se_ne,
    SFM_lbmf_2exp_ne_se,
    SFM_lbmf_3exp_se_me_ne,
    SFM_lbmf_3exp_ne_me_se,
    SFM_tcg_3exp_hcg_mcg_lcg,
    SFM_tcg_3exp_tcg16,
    SFM_tcg_3exp_tcg18,
    SFM_Num
};

namespace mtk_fwrnr {
struct RoundMode {
    enum Mode {
        FLOOR = 0,
        CEIL,
        TO_ZERO,
        TO_INF,
        HALF_DOWN,
        HALF_UP,
        HALF_TO_ZERO,
        HALF_TO_INF,
        HALF_TO_EVEN,
        ROUND_MODE_COUNT
    };
};
template <class T>
T round(T num, int shift, RoundMode::Mode mode = RoundMode::HALF_TO_INF) {
    // Note: Make sure that both operands of a shift operator are non-negative.
    bool neg = (num < 0);
    if (neg) {
        num = -num;
    }
    T ret = 0;
    if (shift == 0) {
        ret = num;
    } else if (shift < 0) {
        ret = num << (-shift);
    } else if (shift >= sizeof(T) * 8) {
        ret = 0;
    } else {
        switch (mode) {
        case RoundMode::FLOOR:
            if (neg) mode = RoundMode::CEIL;
            break;
        case RoundMode::CEIL:
            if (neg) mode = RoundMode::FLOOR;
            break;
        case RoundMode::TO_ZERO:
            mode = RoundMode::FLOOR;
            break;
        case RoundMode::TO_INF:
            mode = RoundMode::CEIL;
            break;
        case RoundMode::HALF_DOWN:
            if (neg) mode = RoundMode::HALF_UP;
            break;
        case RoundMode::HALF_UP:
            if (neg) mode = RoundMode::HALF_DOWN;
            break;
        case RoundMode::HALF_TO_ZERO:
            mode = RoundMode::HALF_DOWN;
            break;
        case RoundMode::HALF_TO_INF:
            mode = RoundMode::HALF_UP;
            break;
        case RoundMode::HALF_TO_EVEN:
            mode = (num & (((T)1) << shift))
                ? RoundMode::HALF_UP
                : RoundMode::HALF_DOWN;
            break;
        default:  // Do nothing
            break;
        }
        T inc = 0;
        switch (mode) {
        case RoundMode::FLOOR:
            inc = 0;
            break;
        case RoundMode::CEIL:
            inc = (((T)1) << shift) - 1;
            break;
        case RoundMode::HALF_DOWN:
            inc = ((((T)1) << shift) - 1) >> 1;
            break;
        case RoundMode::HALF_UP:
            inc = (((T)1) << shift) >> 1;
            break;
        default:  // Do nothing
            break;
        }
        ret = (num + inc) >> shift;
    }
    return (neg) ? -ret : ret;
}

}  // namespace mtk_fwrnr

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_RNR_FW_RNR_INT_H_
