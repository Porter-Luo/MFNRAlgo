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
  * ACKNOWLEDGES
  * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
  * PROPER LICENSES
  * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
  * ANY MEDIATEK
  * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
  * PARTICULAR
  * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
  * ENTIRE AND
  * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
  * WILL BE,
  * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
  * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
  * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
  *
  * The following software/firmware and/or related documentation ("MediaTek
  * Software")
  * have been modified by MediaTek Inc. All revisions are subject to any
  * receiver's
  * applicable license agreements with MediaTek Inc.
  */

#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_OBC_FW_OBC_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_OBC_FW_OBC_H_

#include <MediaTypes.h>
#include <assert.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "BasicModule/auto/isp/isp_db_Type.h"

#define FWOBC_LOG_IF(cond, ...) \
    do { if ( (cond) ) { CAM_ULOGMD(__VA_ARGS__); } } \
while(0) \

typedef struct _fw_obc_in_param {
    // SW input
    int shutter;  // ns, from AE tag
    int afe_gain;  // 1024 base
    int op_bit;

    // Calibration DB
    int calib_bit;
    int max_shutter;  // us, from DB
    int max_gain;  // 1024 base
    float coef_00;
    float coef_10;
    float coef_20;
    float coef_30;
    float coef_01;
    float coef_11;
    float coef_21;
    float coef_31;
    float coef_02;
    float coef_12;
    float coef_22;
    float coef_32;
    float coef_03;
    float coef_13;
    float coef_23;
    float coef_33;
    float coef_04;
    float coef_14;
    float coef_24;
    float coef_34;

    // Tuning Compensation
    int comp_value;
    int comp_bit;
} FW_OBC_IN_PARAM;

typedef struct _fw_obc_out_param {
    int out_ofst_tune;  // 1000 base, negative
    int out_tune_bit;
} FW_OBC_OUT_PARAM;

typedef struct _sw_obc_exif {
    int32_t SW_OBC_PN1_R_00;
    int32_t SW_OBC_PN1_R_10;
    int32_t SW_OBC_PN1_R_20;
    int32_t SW_OBC_PN1_R_30;
    int32_t SW_OBC_PN1_R_01;
    int32_t SW_OBC_PN1_R_11;
    int32_t SW_OBC_PN1_R_21;
    int32_t SW_OBC_PN1_R_31;
    int32_t SW_OBC_PN1_R_02;
    int32_t SW_OBC_PN1_R_12;
    int32_t SW_OBC_PN1_R_22;
    int32_t SW_OBC_PN1_R_32;
    int32_t SW_OBC_PN1_R_03;
    int32_t SW_OBC_PN1_R_13;
    int32_t SW_OBC_PN1_R_23;
    int32_t SW_OBC_PN1_R_33;
    int32_t SW_OBC_PN1_R_04;
    int32_t SW_OBC_PN1_R_14;
    int32_t SW_OBC_PN1_R_24;
    int32_t SW_OBC_PN1_R_34;
    int32_t SW_OBC_PN1_GR_00;
    int32_t SW_OBC_PN1_GR_10;
    int32_t SW_OBC_PN1_GR_20;
    int32_t SW_OBC_PN1_GR_30;
    int32_t SW_OBC_PN1_GR_01;
    int32_t SW_OBC_PN1_GR_11;
    int32_t SW_OBC_PN1_GR_21;
    int32_t SW_OBC_PN1_GR_31;
    int32_t SW_OBC_PN1_GR_02;
    int32_t SW_OBC_PN1_GR_12;
    int32_t SW_OBC_PN1_GR_22;
    int32_t SW_OBC_PN1_GR_32;
    int32_t SW_OBC_PN1_GR_03;
    int32_t SW_OBC_PN1_GR_13;
    int32_t SW_OBC_PN1_GR_23;
    int32_t SW_OBC_PN1_GR_33;
    int32_t SW_OBC_PN1_GR_04;
    int32_t SW_OBC_PN1_GR_14;
    int32_t SW_OBC_PN1_GR_24;
    int32_t SW_OBC_PN1_GR_34;
    int32_t SW_OBC_PN1_GB_00;
    int32_t SW_OBC_PN1_GB_10;
    int32_t SW_OBC_PN1_GB_20;
    int32_t SW_OBC_PN1_GB_30;
    int32_t SW_OBC_PN1_GB_01;
    int32_t SW_OBC_PN1_GB_11;
    int32_t SW_OBC_PN1_GB_21;
    int32_t SW_OBC_PN1_GB_31;
    int32_t SW_OBC_PN1_GB_02;
    int32_t SW_OBC_PN1_GB_12;
    int32_t SW_OBC_PN1_GB_22;
    int32_t SW_OBC_PN1_GB_32;
    int32_t SW_OBC_PN1_GB_03;
    int32_t SW_OBC_PN1_GB_13;
    int32_t SW_OBC_PN1_GB_23;
    int32_t SW_OBC_PN1_GB_33;
    int32_t SW_OBC_PN1_GB_04;
    int32_t SW_OBC_PN1_GB_14;
    int32_t SW_OBC_PN1_GB_24;
    int32_t SW_OBC_PN1_GB_34;
    int32_t SW_OBC_PN1_B_00;
    int32_t SW_OBC_PN1_B_10;
    int32_t SW_OBC_PN1_B_20;
    int32_t SW_OBC_PN1_B_30;
    int32_t SW_OBC_PN1_B_01;
    int32_t SW_OBC_PN1_B_11;
    int32_t SW_OBC_PN1_B_21;
    int32_t SW_OBC_PN1_B_31;
    int32_t SW_OBC_PN1_B_02;
    int32_t SW_OBC_PN1_B_12;
    int32_t SW_OBC_PN1_B_22;
    int32_t SW_OBC_PN1_B_32;
    int32_t SW_OBC_PN1_B_03;
    int32_t SW_OBC_PN1_B_13;
    int32_t SW_OBC_PN1_B_23;
    int32_t SW_OBC_PN1_B_33;
    int32_t SW_OBC_PN1_B_04;
    int32_t SW_OBC_PN1_B_14;
    int32_t SW_OBC_PN1_B_24;
    int32_t SW_OBC_PN1_B_34;
    uint32_t SW_OBC_PN1_CALIB_BIT;
    uint32_t SW_OBC_PN1_MAX_SHUTTER;
    uint32_t SW_OBC_PN1_MAX_GAIN;
    int32_t SW_OBC_PN1_MAX_OFFSET_R;
    int32_t SW_OBC_PN1_MAX_OFFSET_GR;
    int32_t SW_OBC_PN1_MAX_OFFSET_GB;
    int32_t SW_OBC_PN1_MAX_OFFSET_B;
    int32_t SW_OBC_PN2_R_00;
    int32_t SW_OBC_PN2_R_10;
    int32_t SW_OBC_PN2_R_20;
    int32_t SW_OBC_PN2_R_30;
    int32_t SW_OBC_PN2_R_01;
    int32_t SW_OBC_PN2_R_11;
    int32_t SW_OBC_PN2_R_21;
    int32_t SW_OBC_PN2_R_31;
    int32_t SW_OBC_PN2_R_02;
    int32_t SW_OBC_PN2_R_12;
    int32_t SW_OBC_PN2_R_22;
    int32_t SW_OBC_PN2_R_32;
    int32_t SW_OBC_PN2_R_03;
    int32_t SW_OBC_PN2_R_13;
    int32_t SW_OBC_PN2_R_23;
    int32_t SW_OBC_PN2_R_33;
    int32_t SW_OBC_PN2_R_04;
    int32_t SW_OBC_PN2_R_14;
    int32_t SW_OBC_PN2_R_24;
    int32_t SW_OBC_PN2_R_34;
    int32_t SW_OBC_PN2_GR_00;
    int32_t SW_OBC_PN2_GR_10;
    int32_t SW_OBC_PN2_GR_20;
    int32_t SW_OBC_PN2_GR_30;
    int32_t SW_OBC_PN2_GR_01;
    int32_t SW_OBC_PN2_GR_11;
    int32_t SW_OBC_PN2_GR_21;
    int32_t SW_OBC_PN2_GR_31;
    int32_t SW_OBC_PN2_GR_02;
    int32_t SW_OBC_PN2_GR_12;
    int32_t SW_OBC_PN2_GR_22;
    int32_t SW_OBC_PN2_GR_32;
    int32_t SW_OBC_PN2_GR_03;
    int32_t SW_OBC_PN2_GR_13;
    int32_t SW_OBC_PN2_GR_23;
    int32_t SW_OBC_PN2_GR_33;
    int32_t SW_OBC_PN2_GR_04;
    int32_t SW_OBC_PN2_GR_14;
    int32_t SW_OBC_PN2_GR_24;
    int32_t SW_OBC_PN2_GR_34;
    int32_t SW_OBC_PN2_GB_00;
    int32_t SW_OBC_PN2_GB_10;
    int32_t SW_OBC_PN2_GB_20;
    int32_t SW_OBC_PN2_GB_30;
    int32_t SW_OBC_PN2_GB_01;
    int32_t SW_OBC_PN2_GB_11;
    int32_t SW_OBC_PN2_GB_21;
    int32_t SW_OBC_PN2_GB_31;
    int32_t SW_OBC_PN2_GB_02;
    int32_t SW_OBC_PN2_GB_12;
    int32_t SW_OBC_PN2_GB_22;
    int32_t SW_OBC_PN2_GB_32;
    int32_t SW_OBC_PN2_GB_03;
    int32_t SW_OBC_PN2_GB_13;
    int32_t SW_OBC_PN2_GB_23;
    int32_t SW_OBC_PN2_GB_33;
    int32_t SW_OBC_PN2_GB_04;
    int32_t SW_OBC_PN2_GB_14;
    int32_t SW_OBC_PN2_GB_24;
    int32_t SW_OBC_PN2_GB_34;
    int32_t SW_OBC_PN2_B_00;
    int32_t SW_OBC_PN2_B_10;
    int32_t SW_OBC_PN2_B_20;
    int32_t SW_OBC_PN2_B_30;
    int32_t SW_OBC_PN2_B_01;
    int32_t SW_OBC_PN2_B_11;
    int32_t SW_OBC_PN2_B_21;
    int32_t SW_OBC_PN2_B_31;
    int32_t SW_OBC_PN2_B_02;
    int32_t SW_OBC_PN2_B_12;
    int32_t SW_OBC_PN2_B_22;
    int32_t SW_OBC_PN2_B_32;
    int32_t SW_OBC_PN2_B_03;
    int32_t SW_OBC_PN2_B_13;
    int32_t SW_OBC_PN2_B_23;
    int32_t SW_OBC_PN2_B_33;
    int32_t SW_OBC_PN2_B_04;
    int32_t SW_OBC_PN2_B_14;
    int32_t SW_OBC_PN2_B_24;
    int32_t SW_OBC_PN2_B_34;
    uint32_t SW_OBC_PN2_CALIB_BIT;
    uint32_t SW_OBC_PN2_MAX_SHUTTER;
    uint32_t SW_OBC_PN2_MAX_GAIN;
    int32_t SW_OBC_PN2_MAX_OFFSET_R;
    int32_t SW_OBC_PN2_MAX_OFFSET_GR;
    int32_t SW_OBC_PN2_MAX_OFFSET_GB;
    int32_t SW_OBC_PN2_MAX_OFFSET_B;
    int32_t SW_OBC_PN3_R_00;
    int32_t SW_OBC_PN3_R_10;
    int32_t SW_OBC_PN3_R_20;
    int32_t SW_OBC_PN3_R_30;
    int32_t SW_OBC_PN3_R_01;
    int32_t SW_OBC_PN3_R_11;
    int32_t SW_OBC_PN3_R_21;
    int32_t SW_OBC_PN3_R_31;
    int32_t SW_OBC_PN3_R_02;
    int32_t SW_OBC_PN3_R_12;
    int32_t SW_OBC_PN3_R_22;
    int32_t SW_OBC_PN3_R_32;
    int32_t SW_OBC_PN3_R_03;
    int32_t SW_OBC_PN3_R_13;
    int32_t SW_OBC_PN3_R_23;
    int32_t SW_OBC_PN3_R_33;
    int32_t SW_OBC_PN3_R_04;
    int32_t SW_OBC_PN3_R_14;
    int32_t SW_OBC_PN3_R_24;
    int32_t SW_OBC_PN3_R_34;
    int32_t SW_OBC_PN3_GR_00;
    int32_t SW_OBC_PN3_GR_10;
    int32_t SW_OBC_PN3_GR_20;
    int32_t SW_OBC_PN3_GR_30;
    int32_t SW_OBC_PN3_GR_01;
    int32_t SW_OBC_PN3_GR_11;
    int32_t SW_OBC_PN3_GR_21;
    int32_t SW_OBC_PN3_GR_31;
    int32_t SW_OBC_PN3_GR_02;
    int32_t SW_OBC_PN3_GR_12;
    int32_t SW_OBC_PN3_GR_22;
    int32_t SW_OBC_PN3_GR_32;
    int32_t SW_OBC_PN3_GR_03;
    int32_t SW_OBC_PN3_GR_13;
    int32_t SW_OBC_PN3_GR_23;
    int32_t SW_OBC_PN3_GR_33;
    int32_t SW_OBC_PN3_GR_04;
    int32_t SW_OBC_PN3_GR_14;
    int32_t SW_OBC_PN3_GR_24;
    int32_t SW_OBC_PN3_GR_34;
    int32_t SW_OBC_PN3_GB_00;
    int32_t SW_OBC_PN3_GB_10;
    int32_t SW_OBC_PN3_GB_20;
    int32_t SW_OBC_PN3_GB_30;
    int32_t SW_OBC_PN3_GB_01;
    int32_t SW_OBC_PN3_GB_11;
    int32_t SW_OBC_PN3_GB_21;
    int32_t SW_OBC_PN3_GB_31;
    int32_t SW_OBC_PN3_GB_02;
    int32_t SW_OBC_PN3_GB_12;
    int32_t SW_OBC_PN3_GB_22;
    int32_t SW_OBC_PN3_GB_32;
    int32_t SW_OBC_PN3_GB_03;
    int32_t SW_OBC_PN3_GB_13;
    int32_t SW_OBC_PN3_GB_23;
    int32_t SW_OBC_PN3_GB_33;
    int32_t SW_OBC_PN3_GB_04;
    int32_t SW_OBC_PN3_GB_14;
    int32_t SW_OBC_PN3_GB_24;
    int32_t SW_OBC_PN3_GB_34;
    int32_t SW_OBC_PN3_B_00;
    int32_t SW_OBC_PN3_B_10;
    int32_t SW_OBC_PN3_B_20;
    int32_t SW_OBC_PN3_B_30;
    int32_t SW_OBC_PN3_B_01;
    int32_t SW_OBC_PN3_B_11;
    int32_t SW_OBC_PN3_B_21;
    int32_t SW_OBC_PN3_B_31;
    int32_t SW_OBC_PN3_B_02;
    int32_t SW_OBC_PN3_B_12;
    int32_t SW_OBC_PN3_B_22;
    int32_t SW_OBC_PN3_B_32;
    int32_t SW_OBC_PN3_B_03;
    int32_t SW_OBC_PN3_B_13;
    int32_t SW_OBC_PN3_B_23;
    int32_t SW_OBC_PN3_B_33;
    int32_t SW_OBC_PN3_B_04;
    int32_t SW_OBC_PN3_B_14;
    int32_t SW_OBC_PN3_B_24;
    int32_t SW_OBC_PN3_B_34;
    uint32_t SW_OBC_PN3_CALIB_BIT;
    uint32_t SW_OBC_PN3_MAX_SHUTTER;
    uint32_t SW_OBC_PN3_MAX_GAIN;
    int32_t SW_OBC_PN3_MAX_OFFSET_R;
    int32_t SW_OBC_PN3_MAX_OFFSET_GR;
    int32_t SW_OBC_PN3_MAX_OFFSET_GB;
    int32_t SW_OBC_PN3_MAX_OFFSET_B;
    uint32_t SW_OBC_PN1_EN;
    uint32_t SW_OBC_PN2_EN;
    uint32_t SW_OBC_PN3_EN;
    int32_t SW_OBC_PN1_COMP_R;
    int32_t SW_OBC_PN1_COMP_GR;
    int32_t SW_OBC_PN1_COMP_GB;
    int32_t SW_OBC_PN1_COMP_B;
    uint32_t SW_OBC_PN1_COMP_BIT;
    int32_t SW_OBC_PN2_COMP_R;
    int32_t SW_OBC_PN2_COMP_GR;
    int32_t SW_OBC_PN2_COMP_GB;
    int32_t SW_OBC_PN2_COMP_B;
    uint32_t SW_OBC_PN2_COMP_BIT;
    int32_t SW_OBC_PN3_COMP_R;
    int32_t SW_OBC_PN3_COMP_GR;
    int32_t SW_OBC_PN3_COMP_GB;
    int32_t SW_OBC_PN3_COMP_B;
    uint32_t SW_OBC_PN3_COMP_BIT;
    uint32_t SW_OBC_GAIN_OB;
    uint32_t SW_OBC_R1A_SW_GRAY_SYNC;
    uint32_t SW_OBC_R2A_SW_GRAY_SYNC;
    uint32_t SW_OBC_R3A_SW_GRAY_SYNC;
    uint32_t SW_OBC_T1A_SW_GRAY_SYNC;
    uint32_t SW_OBC_SENSOR_MAX_R1;
    uint32_t SW_OBC_SENSOR_MAX_R2;
    uint32_t SW_OBC_SENSOR_MAX_R3;
    uint32_t SW_OBC_SENSOR_MAX_T1;
    uint32_t SW_OBC_PEDESTAL_R1;
    uint32_t SW_OBC_PEDESTAL_R2;
    uint32_t SW_OBC_PEDESTAL_R3;
    uint32_t SW_OBC_PEDESTAL_T1;
    int32_t SW_OBC_TUNE_R_R1;
    int32_t SW_OBC_TUNE_GR_R1;
    int32_t SW_OBC_TUNE_GB_R1;
    int32_t SW_OBC_TUNE_B_R1;
    uint32_t SW_OBC_TUNE_BIT_R1;
    int32_t SW_OBC_TUNE_R_R2;
    int32_t SW_OBC_TUNE_GR_R2;
    int32_t SW_OBC_TUNE_GB_R2;
    int32_t SW_OBC_TUNE_B_R2;
    uint32_t SW_OBC_TUNE_BIT_R2;
    int32_t SW_OBC_TUNE_R_R3;
    int32_t SW_OBC_TUNE_GR_R3;
    int32_t SW_OBC_TUNE_GB_R3;
    int32_t SW_OBC_TUNE_B_R3;
    uint32_t SW_OBC_TUNE_BIT_R3;
    int32_t SW_OBC_TUNE_R_T1;
    int32_t SW_OBC_TUNE_GR_T1;
    int32_t SW_OBC_TUNE_GB_T1;
    int32_t SW_OBC_TUNE_B_T1;
    uint32_t SW_OBC_TUNE_BIT_T1;
    int32_t SW_OBC_OP_R_R1;
    int32_t SW_OBC_OP_GR_R1;
    int32_t SW_OBC_OP_GB_R1;
    int32_t SW_OBC_OP_B_R1;
    int32_t SW_OBC_OP_R_R2;
    int32_t SW_OBC_OP_GR_R2;
    int32_t SW_OBC_OP_GB_R2;
    int32_t SW_OBC_OP_B_R2;
    int32_t SW_OBC_OP_R_R3;
    int32_t SW_OBC_OP_GR_R3;
    int32_t SW_OBC_OP_GB_R3;
    int32_t SW_OBC_OP_B_R3;
    int32_t SW_OBC_OP_R_T1;
    int32_t SW_OBC_OP_GR_T1;
    int32_t SW_OBC_OP_GB_T1;
    int32_t SW_OBC_OP_B_T1;
    uint32_t SW_OBC_SENSOR_BIT_R1;
    uint32_t SW_OBC_OP_BIT_R1;
    uint32_t SW_OBC_SENSOR_BIT_R2;
    uint32_t SW_OBC_OP_BIT_R2;
    uint32_t SW_OBC_SENSOR_BIT_R3;
    uint32_t SW_OBC_OP_BIT_R3;
    uint32_t SW_OBC_SENSOR_BIT_T1;
    uint32_t SW_OBC_OP_BIT_T1;
} SW_OBC_EXIF;

struct FW_OBC_INPUT_INFO_T {
  isp_fwobc_Param* ispFwobcParam;
  isp_fwobcpn1_Param* ispFwobcPn1Param;
  int frame_num;
  int shutter_time;
  int sensor_gain;
  int bit_o;
  void* fwobcExif;
};

class IspFWOBC {
 public:
    IspFWOBC();
    virtual ~IspFWOBC();
    void fwobc_core(const FW_OBC_INPUT_INFO_T* input,
                    isp_obc_Param* ispObcParam);
 private:
    void fwobc_single_ch(const FW_OBC_IN_PARAM* input,
                         FW_OBC_OUT_PARAM* output);
    void fwobc_write_exif(const FW_OBC_INPUT_INFO_T* input);
    void fwobc_debug_log(const FW_OBC_INPUT_INFO_T* input,
                         const FW_OBC_OUT_PARAM* output_struct_R,
                         const FW_OBC_OUT_PARAM* output_struct_GR,
                         const FW_OBC_OUT_PARAM* output_struct_GB,
                         const FW_OBC_OUT_PARAM* output_struct_B);
};

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_OBC_FW_OBC_H_
