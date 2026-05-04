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

#define LOG_TAG "FWOBC"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOG
#include <Log_util.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

#include <cmath>
#include "fw_obc/fw_obc.h"

#define FWOBC_clip(val_in, val_lwb, val_upb) \
  (((val_in) < (val_lwb)) ? (val_lwb) :      \
    (((val_in) > (val_upb)) ? (val_upb) : (val_in)))

#define FWOBC_UPDATE_INPUT_STRUCT(input, channel)          \
  input_struct_##channel.shutter = input->shutter_time;    \
  input_struct_##channel.afe_gain = input->sensor_gain;    \
  input_struct_##channel.op_bit = input->bit_o;            \
  input_struct_##channel.calib_bit =                       \
    input->ispFwobcPn1Param->FW_OBC_PN1_CALIB_BIT;         \
  input_struct_##channel.max_shutter =                     \
    input->ispFwobcPn1Param->FW_OBC_PN1_MAX_SHUTTER;       \
  input_struct_##channel.max_gain =                        \
    input->ispFwobcPn1Param->FW_OBC_PN1_MAX_GAIN;          \
  input_struct_##channel.coef_00 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_00;    \
  input_struct_##channel.coef_10 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_10;    \
  input_struct_##channel.coef_20 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_20;    \
  input_struct_##channel.coef_30 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_30;    \
  input_struct_##channel.coef_01 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_01;    \
  input_struct_##channel.coef_11 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_11;    \
  input_struct_##channel.coef_21 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_21;    \
  input_struct_##channel.coef_31 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_31;    \
  input_struct_##channel.coef_02 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_02;    \
  input_struct_##channel.coef_12 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_12;    \
  input_struct_##channel.coef_22 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_22;    \
  input_struct_##channel.coef_32 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_32;    \
  input_struct_##channel.coef_03 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_03;    \
  input_struct_##channel.coef_13 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_13;    \
  input_struct_##channel.coef_23 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_23;    \
  input_struct_##channel.coef_33 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_33;    \
  input_struct_##channel.coef_04 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_04;    \
  input_struct_##channel.coef_14 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_14;    \
  input_struct_##channel.coef_24 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_24;    \
  input_struct_##channel.coef_34 =                         \
    input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_34;    \
  input_struct_##channel.comp_value =                      \
    input->ispFwobcParam->FW_OBC_PN1_COMP_##channel;       \
  input_struct_##channel.comp_bit =                        \
    input->ispFwobcParam->FW_OBC_PN1_COMP_BIT;

#define FWOBC_UPDATE_EXIF_CH(PN, channel)                     \
  exifPtr->SW_OBC_##PN##_##channel##_00 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_00);   \
  exifPtr->SW_OBC_##PN##_##channel##_10 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_10);   \
  exifPtr->SW_OBC_##PN##_##channel##_20 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_20);   \
  exifPtr->SW_OBC_##PN##_##channel##_30 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_30);   \
  exifPtr->SW_OBC_##PN##_##channel##_01 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_01);   \
  exifPtr->SW_OBC_##PN##_##channel##_11 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_11);   \
  exifPtr->SW_OBC_##PN##_##channel##_21 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_21);   \
  exifPtr->SW_OBC_##PN##_##channel##_31 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_31);   \
  exifPtr->SW_OBC_##PN##_##channel##_02 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_02);   \
  exifPtr->SW_OBC_##PN##_##channel##_12 =                     \
    *reinterpret_cast<int32_t*>(                              \
      &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_12);   \
  exifPtr->SW_OBC_##PN##_##channel##_22 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_22); \
  exifPtr->SW_OBC_##PN##_##channel##_32 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_32); \
  exifPtr->SW_OBC_##PN##_##channel##_03 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_03); \
  exifPtr->SW_OBC_##PN##_##channel##_13 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_13); \
  exifPtr->SW_OBC_##PN##_##channel##_23 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_23); \
  exifPtr->SW_OBC_##PN##_##channel##_33 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_33); \
  exifPtr->SW_OBC_##PN##_##channel##_04 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_04); \
  exifPtr->SW_OBC_##PN##_##channel##_14 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_14); \
  exifPtr->SW_OBC_##PN##_##channel##_24 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_24); \
  exifPtr->SW_OBC_##PN##_##channel##_34 =                     \
    *reinterpret_cast<int32_t*>(                              \
        &input->ispFwobcPn1Param->FW_OBC_PN1_##channel##_34);

#define UPDATE_PN_EXIF_ALL(PN)                                                 \
  exifPtr->SW_OBC_##PN##_EN = input->ispFwobcParam->FW_OBC_PN1_EN;             \
  exifPtr->SW_OBC_##PN##_COMP_R = input->ispFwobcParam->FW_OBC_PN1_COMP_R;     \
  exifPtr->SW_OBC_##PN##_COMP_GR = input->ispFwobcParam->FW_OBC_PN1_COMP_GR;   \
  exifPtr->SW_OBC_##PN##_COMP_GB = input->ispFwobcParam->FW_OBC_PN1_COMP_GB;   \
  exifPtr->SW_OBC_##PN##_COMP_B = input->ispFwobcParam->FW_OBC_PN1_COMP_B;     \
  exifPtr->SW_OBC_##PN##_COMP_BIT = input->ispFwobcParam->FW_OBC_PN1_COMP_BIT; \
  exifPtr->SW_OBC_##PN##_CALIB_BIT =                                           \
            input->ispFwobcPn1Param->FW_OBC_PN1_CALIB_BIT;                     \
  exifPtr->SW_OBC_##PN##_MAX_SHUTTER =                                         \
            input->ispFwobcPn1Param->FW_OBC_PN1_MAX_SHUTTER;                   \
  exifPtr->SW_OBC_##PN##_MAX_GAIN =                                            \
            input->ispFwobcPn1Param->FW_OBC_PN1_MAX_GAIN;                      \
  exifPtr->SW_OBC_##PN##_MAX_OFFSET_R =                                        \
            input->ispFwobcPn1Param->FW_OBC_PN1_MAX_OFFSET_R;                  \
  exifPtr->SW_OBC_##PN##_MAX_OFFSET_GR =                                       \
            input->ispFwobcPn1Param->FW_OBC_PN1_MAX_OFFSET_GR;                 \
  exifPtr->SW_OBC_##PN##_MAX_OFFSET_GB =                                       \
            input->ispFwobcPn1Param->FW_OBC_PN1_MAX_OFFSET_GB;                 \
  exifPtr->SW_OBC_##PN##_MAX_OFFSET_B =                                        \
            input->ispFwobcPn1Param->FW_OBC_PN1_MAX_OFFSET_B;                  \
  FWOBC_UPDATE_EXIF_CH(PN, R)                                                  \
  FWOBC_UPDATE_EXIF_CH(PN, GR)                                                 \
  FWOBC_UPDATE_EXIF_CH(PN, GB)                                                 \
  FWOBC_UPDATE_EXIF_CH(PN, B)

#define WRITE_DEBUG_LOG(PN)                                                    \
    FWOBC_LOG_IF(fwobc_m_logLevel, "[%s][%s] FW_OBC_%s_EN: %d \n",             \
        LOG_TAG, #PN, #PN, input->ispFwobcParam->FW_OBC_PN1_EN);               \
    FWOBC_LOG_IF(fwobc_m_logLevel, "[%s][%s] OBC_OFST_TUNE_R %d \n",           \
        LOG_TAG, #PN, output_struct_R->out_ofst_tune);                         \
    FWOBC_LOG_IF(fwobc_m_logLevel, "[%s][%s] OBC_OFST_TUNE_GR %d \n",          \
        LOG_TAG, #PN, output_struct_GR->out_ofst_tune);                        \
    FWOBC_LOG_IF(fwobc_m_logLevel, "[%s][%s] OBC_OFST_TUNE_GB %d \n",          \
        LOG_TAG, #PN, output_struct_GB->out_ofst_tune);                        \
    FWOBC_LOG_IF(fwobc_m_logLevel, "[%s][%s] OBC_OFST_TUNE_B %d \n",           \
        LOG_TAG, #PN, output_struct_B->out_ofst_tune);                         \
    FWOBC_LOG_IF(fwobc_m_logLevel, "[%s][%s] OBC_TUNE_BIT %d \n",              \
        LOG_TAG, #PN, output_struct_R->out_tune_bit);                          \

IspFWOBC::IspFWOBC() {}
IspFWOBC::~IspFWOBC() {}

void IspFWOBC::fwobc_core(const FW_OBC_INPUT_INFO_T* input,
                          isp_obc_Param* ispObcParam) {
    assert(input->ispFwobcParam != NULL);
    assert(input->ispFwobcPn1Param != NULL);
    assert(input->ispObcParam != NULL);

    FW_OBC_IN_PARAM input_struct_R, input_struct_GR,
                    input_struct_GB, input_struct_B;
    FW_OBC_OUT_PARAM output_struct_R, output_struct_GR,
                     output_struct_GB, output_struct_B;

    // Update parameters into structure
    FWOBC_UPDATE_INPUT_STRUCT(input, R);
    FWOBC_UPDATE_INPUT_STRUCT(input, GR);
    FWOBC_UPDATE_INPUT_STRUCT(input, GB);
    FWOBC_UPDATE_INPUT_STRUCT(input, B);

    // FWOBC Calculation
    fwobc_single_ch(&input_struct_R, &output_struct_R);
    fwobc_single_ch(&input_struct_GR, &output_struct_GR);
    fwobc_single_ch(&input_struct_GB, &output_struct_GB);
    fwobc_single_ch(&input_struct_B, &output_struct_B);

    // Update to offset registers
    ispObcParam->OBC_OFST_TUNE_R = output_struct_R.out_ofst_tune;
    ispObcParam->OBC_OFST_TUNE_GR = output_struct_GR.out_ofst_tune;
    ispObcParam->OBC_OFST_TUNE_GB = output_struct_GB.out_ofst_tune;
    ispObcParam->OBC_OFST_TUNE_B = output_struct_B.out_ofst_tune;
    ispObcParam->OBC_TUNE_BIT = output_struct_R.out_tune_bit;

    // Write FWOBC EXIF
    fwobc_write_exif(input);

    // Write debug log
    fwobc_debug_log(input, &output_struct_R, &output_struct_GR,
                    &output_struct_GB, &output_struct_B);

    return;
}



void IspFWOBC::fwobc_single_ch(const FW_OBC_IN_PARAM* input,
                               FW_OBC_OUT_PARAM* output) {
    int calib_bit_diff, comp_bit_diff;
    int comp_value_shift;
    float current_shutter, current_gain;
    float x, x2, x3;
    float y, xy, x2y, x3y;
    float y2, xy2, x2y2, x3y2;
    float y3, xy3, x2y3, x3y3;
    float y4, xy4, x2y4, x3y4;
    float obc_ofst_fp;

    // Normalize shutter & gain
    // shutter: ns; max_shutter: us
    current_shutter = static_cast<float>(input->shutter) /
                      static_cast<float>(input->max_shutter * 1000);
    current_gain = static_cast<float>(input->afe_gain) /
                   static_cast<float>(input->max_gain);
    current_shutter = FWOBC_clip(current_shutter, 0, 1);
    current_gain = FWOBC_clip(current_gain, 0, 1);

    // Calculate tuning compensation value
    comp_bit_diff  = input->op_bit - input->comp_bit;
    calib_bit_diff = input->op_bit - input->calib_bit;

    if ((comp_bit_diff > 0) || (comp_bit_diff == 0)) {
        comp_value_shift = input->comp_value << comp_bit_diff;
    } else {
        comp_value_shift =
          (input->comp_value + (1 << (-comp_bit_diff - 1))) >> (-comp_bit_diff);
    }

    // Dynamic OBC calculation
    x = current_shutter;
    y = current_gain;
    x2 = current_shutter * current_shutter;
    x3 = x2 * current_shutter;
    y2 = current_gain * current_gain;
    y3 = y2 * current_gain;
    y4 = y3 * current_gain;
    xy = current_shutter * current_gain;
    x2y = x2 * current_gain;
    x3y = x3 * current_gain;
    xy2 = xy * current_gain;
    x2y2 = x2y * current_gain;
    x3y2 = x3y * current_gain;
    xy3 = xy2 * current_gain;
    x2y3 = x2y2 * current_gain;
    x3y3 = x3y2 * current_gain;
    xy4 = xy3 * current_gain;
    x2y4 = x2y3 * current_gain;
    x3y4 = x3y3 * current_gain;

    obc_ofst_fp = (input->coef_00 + input->coef_10 * x + input->coef_20 * x2
        + input->coef_30 * x3
        + input->coef_01 * y  + input->coef_11 * xy  + input->coef_21 * x2y
        + input->coef_31 * x3y
        + input->coef_02 * y2 + input->coef_12 * xy2 + input->coef_22 * x2y2
        + input->coef_32 * x3y2
        + input->coef_03 * y3 + input->coef_13 * xy3 + input->coef_23 * x2y3
        + input->coef_33 * x3y3
        + input->coef_04 * y4 + input->coef_14 * xy4 + input->coef_24 * x2y4
        + input->coef_34 * x3y4) * pow(2, calib_bit_diff);

    // Final output
    output->out_ofst_tune =
      FWOBC_clip(static_cast<int>(round(obc_ofst_fp * 1000)) + comp_value_shift,
                 -2097151000, 0);
    output->out_tune_bit = input->op_bit;

    return;
}

void IspFWOBC::fwobc_write_exif(const FW_OBC_INPUT_INFO_T* input) {
    SW_OBC_EXIF* exifPtr = reinterpret_cast<SW_OBC_EXIF*>(input->fwobcExif);

    if (!exifPtr) {
      return;
    }

    if (input->frame_num == 0) {
        // PN1
        UPDATE_PN_EXIF_ALL(PN1)
    } else if (input->frame_num == 1) {
        // PN2
        UPDATE_PN_EXIF_ALL(PN2)
    } else {
        // PN3
        UPDATE_PN_EXIF_ALL(PN3)
    }
    return;
}

void IspFWOBC::fwobc_debug_log(const FW_OBC_INPUT_INFO_T* input,
                         const FW_OBC_OUT_PARAM* output_struct_R,
                         const FW_OBC_OUT_PARAM* output_struct_GR,
                         const FW_OBC_OUT_PARAM* output_struct_GB,
                         const FW_OBC_OUT_PARAM* output_struct_B) {
    int fwobc_m_logLevel
        = mtk::isphal::GET_PROP("vendor.debug.fwobc.log.level", 0);
    if (input->frame_num == 0) {
        // PN1
        WRITE_DEBUG_LOG(PN1)
    } else if (input->frame_num == 1) {
        // PN2
        WRITE_DEBUG_LOG(PN2)
    } else {
        // PN3
        WRITE_DEBUG_LOG(PN3)
    }
    return;
}
