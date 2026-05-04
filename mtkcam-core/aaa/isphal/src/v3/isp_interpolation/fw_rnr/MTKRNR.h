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
#ifndef AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_RNR_MTKRNR_H_
#define AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_RNR_MTKRNR_H_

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
#define MTK_RNR_ERRCODE(errid) ERRCODE(MODULE_MTK_RNR, errid)

#define S_RNR_OK MTK_RNR_OKCODE(0x0000)

#define E_RNR_NEED_OVERWRITE MTK_RNR_ERRCODE(0x0001)
#define E_RNR_NULL_OBJECT MTK_RNR_ERRCODE(0x0002)
#define E_RNR_WRONG_STATE MTK_RNR_ERRCODE(0x0003)
#define E_RNR_WRONG_CMD_ID MTK_RNR_ERRCODE(0x0004)
#define E_RNR_WRONG_CMD_PARAM MTK_RNR_ERRCODE(0x0005)
#define E_RNR_INSUFF_WORK_BUFF MTK_RNR_ERRCODE(0x0006)
#define E_RNR_EGL_CONFIG MTK_RNR_ERRCODE(0x0007)

#define E_RNR_ERR MTK_RNR_ERRCODE(0x0100)

#define CLASS_DECLSPEC

// DB
#include <BasicModule/auto/isp/isp_db_Type.h>

#include <memory>

typedef struct {
  uint32_t FW_RNR_AE_EXP_NUM;

  uint64_t FW_RNR_AE_E0_SHUTTER;
  uint32_t FW_RNR_AE_E0_SENSOR_GAIN;
  uint32_t FW_RNR_AE_E0_CG_GAIN;

  uint64_t FW_RNR_AE_E1_SHUTTER;
  uint32_t FW_RNR_AE_E1_SENSOR_GAIN;
  uint32_t FW_RNR_AE_E1_CG_GAIN;

  uint64_t FW_RNR_AE_E2_SHUTTER;
  uint32_t FW_RNR_AE_E2_SENSOR_GAIN;
  uint32_t FW_RNR_AE_E2_CG_GAIN;

  uint64_t FW_RNR_AE_E3_SHUTTER;
  uint32_t FW_RNR_AE_E3_SENSOR_GAIN;
  uint32_t FW_RNR_AE_E3_CG_GAIN;

  uint32_t FW_RNR_AE_RATIO_E0_E1;
  uint32_t FW_RNR_AE_RATIO_E0_E2;
  uint32_t FW_RNR_AE_RATIO_E0_E3;
  uint32_t FW_RNR_AE_RATIO_E1_E2;
  uint32_t FW_RNR_AE_RATIO_E1_E3;
  uint32_t FW_RNR_AE_RATIO_E2_E3;
} RNR_INPUT_AE_INFO_T;

typedef struct stRNR_INPUT_STRUCT {
  uint32_t mode;  // 0: non-VHDR; 1: VHDR; 2: Transparent mode
  uint32_t sensorFeatureMode;
  uint32_t frame_num;
  uint32_t target_frame_id;
  uint32_t bit_depth[3];

  RNR_INPUT_AE_INFO_T AEInfo;
  isp_fwrnr_Param RNRInfo;  // tuning parameters from DB
} RNR_INPUT_STRUCT;

typedef struct {
  uint32_t RNR_TH_L;
  uint32_t RNR_TH_C1;
  uint32_t RNR_TH_C2;
  uint32_t RNR_VST_X0;
  uint32_t RNR_VST_Y0;
  uint32_t RNR_VST_X1;
  uint32_t RNR_VST_Y1;
  uint32_t RNR_VST_X2;
  uint32_t RNR_VST_Y2;
  uint32_t RNR_VST_X3;
  uint32_t RNR_VST_Y3;
  uint32_t RNR_VST_X4;
  uint32_t RNR_VST_Y4;
  uint32_t RNR_VST_X5;
  uint32_t RNR_VST_Y5;
  uint32_t RNR_VST_X6;
  uint32_t RNR_VST_Y6;
  uint32_t RNR_VST_X7;
  uint32_t RNR_VST_Y7;
  uint32_t RNR_VST_X8;
  uint32_t RNR_VST_Y8;
  uint32_t RNR_VST_X9;
  uint32_t RNR_VST_Y9;
  uint32_t RNR_VST_X10;
  uint32_t RNR_VST_Y10;
  uint32_t RNR_VST_X11;
  uint32_t RNR_VST_Y11;
  uint32_t RNR_VST_X12;
  uint32_t RNR_VST_Y12;
  uint32_t RNR_VST_X13;
  uint32_t RNR_VST_Y13;
  uint32_t RNR_VST_X14;
  uint32_t RNR_VST_Y14;
  uint32_t RNR_VST_X15;
  uint32_t RNR_VST_Y15;
  uint32_t RNR_VST_X16;
  uint32_t RNR_VST_Y16;

  uint32_t RNR_IVST_X0;
  uint32_t RNR_IVST_Y0;
  uint32_t RNR_IVST_X1;
  uint32_t RNR_IVST_Y1;
  uint32_t RNR_IVST_X2;
  uint32_t RNR_IVST_Y2;
  uint32_t RNR_IVST_X3;
  uint32_t RNR_IVST_Y3;
  uint32_t RNR_IVST_X4;
  uint32_t RNR_IVST_Y4;
  uint32_t RNR_IVST_X5;
  uint32_t RNR_IVST_Y5;
  uint32_t RNR_IVST_X6;
  uint32_t RNR_IVST_Y6;
  uint32_t RNR_IVST_X7;
  uint32_t RNR_IVST_Y7;
  uint32_t RNR_IVST_X8;
  uint32_t RNR_IVST_Y8;
  uint32_t RNR_IVST_X9;
  uint32_t RNR_IVST_Y9;

  uint32_t RNR_VST_SLP0;
  uint32_t RNR_VST_ISLP0;
  uint32_t RNR_VST_SLP1;
  uint32_t RNR_VST_ISLP1;
  uint32_t RNR_VST_SLP2;
  uint32_t RNR_VST_ISLP2;
  uint32_t RNR_VST_SLP3;
  uint32_t RNR_VST_ISLP3;
  uint32_t RNR_VST_SLP4;
  uint32_t RNR_VST_ISLP4;
  uint32_t RNR_VST_SLP5;
  uint32_t RNR_VST_ISLP5;
  uint32_t RNR_VST_SLP6;
  uint32_t RNR_VST_ISLP6;
  uint32_t RNR_VST_SLP7;
  uint32_t RNR_VST_ISLP7;
  uint32_t RNR_VST_SLP8;
  uint32_t RNR_VST_ISLP8;
  uint32_t RNR_VST_SLP9;
  uint32_t RNR_VST_ISLP9;
  uint32_t RNR_VST_SLP10;
  uint32_t RNR_VST_ISLP10;
  uint32_t RNR_VST_SLP11;
  uint32_t RNR_VST_ISLP11;
  uint32_t RNR_VST_SLP12;
  uint32_t RNR_VST_ISLP12;
  uint32_t RNR_VST_SLP13;
  uint32_t RNR_VST_ISLP13;
  uint32_t RNR_VST_SLP14;
  uint32_t RNR_VST_ISLP14;
  uint32_t RNR_VST_SLP15;
  uint32_t RNR_VST_ISLP15;

  uint8_t RNR_GN0_X0;
  uint32_t RNR_GN0_Y0;
  uint8_t RNR_GN0_X1;
  uint32_t RNR_GN0_Y1;
  uint8_t RNR_GN0_X2;
  uint32_t RNR_GN0_Y2;
  uint8_t RNR_GN0_X3;
  uint32_t RNR_GN0_Y3;
  uint8_t RNR_GN0_X4;
  uint32_t RNR_GN0_Y4;
  uint32_t RNR_GN0_SLP0;
  uint32_t RNR_GN0_SLP1;
  uint32_t RNR_GN0_SLP2;
  uint32_t RNR_GN0_SLP3;
  uint8_t RNR_GN1_X0;
  uint32_t RNR_GN1_Y0;
  uint8_t RNR_GN1_X1;
  uint32_t RNR_GN1_Y1;
  uint8_t RNR_GN1_X2;
  uint32_t RNR_GN1_Y2;
  uint8_t RNR_GN1_X3;
  uint32_t RNR_GN1_Y3;
  uint8_t RNR_GN1_X4;
  uint32_t RNR_GN1_Y4;
  uint32_t RNR_GN1_SLP0;
  uint32_t RNR_GN1_SLP1;
  uint32_t RNR_GN1_SLP2;
  uint32_t RNR_GN1_SLP3;
  uint8_t RNR_GN2_X0;
  uint32_t RNR_GN2_Y0;
  uint8_t RNR_GN2_X1;
  uint32_t RNR_GN2_Y1;
  uint8_t RNR_GN2_X2;
  uint32_t RNR_GN2_Y2;
  uint8_t RNR_GN2_X3;
  uint32_t RNR_GN2_Y3;
  uint8_t RNR_GN2_X4;
  uint32_t RNR_GN2_Y4;
  uint32_t RNR_GN2_SLP0;
  uint32_t RNR_GN2_SLP1;
  uint32_t RNR_GN2_SLP2;
  uint32_t RNR_GN2_SLP3;
  uint8_t RNR_GN3_X0;
  uint32_t RNR_GN3_Y0;
  uint8_t RNR_GN3_X1;
  uint32_t RNR_GN3_Y1;
  uint8_t RNR_GN3_X2;
  uint32_t RNR_GN3_Y2;
  uint8_t RNR_GN3_X3;
  uint32_t RNR_GN3_Y3;
  uint8_t RNR_GN3_X4;
  uint32_t RNR_GN3_Y4;
  uint32_t RNR_GN3_SLP0;
  uint32_t RNR_GN3_SLP1;
  uint32_t RNR_GN3_SLP2;
  uint32_t RNR_GN3_SLP3;
  uint8_t RNR_GN4_X0;
  uint32_t RNR_GN4_Y0;
  uint8_t RNR_GN4_X1;
  uint32_t RNR_GN4_Y1;
  uint8_t RNR_GN4_X2;
  uint32_t RNR_GN4_Y2;
  uint8_t RNR_GN4_X3;
  uint32_t RNR_GN4_Y3;
  uint8_t RNR_GN4_X4;
  uint32_t RNR_GN4_Y4;
  uint32_t RNR_GN4_SLP0;
  uint32_t RNR_GN4_SLP1;
  uint32_t RNR_GN4_SLP2;
  uint32_t RNR_GN4_SLP3;

  uint32_t RNR_TRANSPARENT_MODE_EN;
  uint32_t RNR_SLK_EN;

  uint32_t RNR_NR_RATIO;  // noise reduction ratio to FUS
} RNR_OUTPUT_STRUCT;

typedef enum {
  RNR_FEATURE_BEGIN = 0,

  RNR_FEATURE_SET_RNR_INFO,
  RNR_FEATURE_SET_RNR_EXIF_INFO_PTR,
  RNR_FEATURE_MAX
} RNR_FEATURE_ENUM;

struct rnr_exif_info {
    int32_t FW_RNR_VERSION;
  int32_t FW_RNR_EN;
  int32_t FW_RNR_OUTPUT_TYPE;
  int32_t FW_RNR_MODE;
  int32_t FW_RNR_VHDR_SENSOR_FEATURE_MODE;
  int32_t FW_RNR_FRAME_NUM;
  int32_t FW_RNR_TARGET_FRAME_ID;
  int32_t FW_RNR_BIT_DEPTH_0;
  int32_t FW_RNR_BIT_DEPTH_1;
  int32_t FW_RNR_BIT_DEPTH_2;

  struct stFW_RNR_AE_INFO {
    int32_t FW_RNR_AE_EXP_NUM;
    int32_t FW_RNR_AE_E0_SENSOR_GAIN;
    int32_t FW_RNR_AE_E0_SHUTTER;
    int32_t FW_RNR_AE_E0_CG_GAIN;
    int32_t FW_RNR_AE_E1_SENSOR_GAIN;
    int32_t FW_RNR_AE_E1_SHUTTER;
    int32_t FW_RNR_AE_E1_CG_GAIN;
    int32_t FW_RNR_AE_E2_SENSOR_GAIN;
    int32_t FW_RNR_AE_E2_SHUTTER;
    int32_t FW_RNR_AE_E2_CG_GAIN;
    int32_t FW_RNR_AE_E3_SENSOR_GAIN;
    int32_t FW_RNR_AE_E3_SHUTTER;
    int32_t FW_RNR_AE_E3_CG_GAIN;
    int32_t FW_RNR_AE_RATIO_E0_E1;
    int32_t FW_RNR_AE_RATIO_E0_E2;
    int32_t FW_RNR_AE_RATIO_E0_E3;
    int32_t FW_RNR_AE_RATIO_E1_E2;
    int32_t FW_RNR_AE_RATIO_E1_E3;
    int32_t FW_RNR_AE_RATIO_E2_E3;
  } FW_RNR_AE_INFO;

  struct stFW_RNR_VST {
    int32_t FW_RNR_VST_MODE;
    int32_t FW_RNR_VST_M1;
    int32_t FW_RNR_VST_C1;
    int32_t FW_RNR_VST_M0;
    int32_t FW_RNR_VST_C0;
    int32_t FW_RNR_VST_A1_0;
    int32_t FW_RNR_VST_A0_0;
    int32_t FW_RNR_VST_A2_0;
    int32_t FW_RNR_VST_RNG_0;
    int32_t FW_RNR_VST_OFST_0;
    int32_t FW_RNR_VST_STD_0;
    int32_t FW_RNR_VST_A1_1;
    int32_t FW_RNR_VST_A0_1;
    int32_t FW_RNR_VST_A2_1;
    int32_t FW_RNR_VST_RNG_1;
    int32_t FW_RNR_VST_OFST_1;
    int32_t FW_RNR_VST_STD_1;
    int32_t FW_RNR_VST_A1_2;
    int32_t FW_RNR_VST_A0_2;
    int32_t FW_RNR_VST_A2_2;
    int32_t FW_RNR_VST_RNG_2;
    int32_t FW_RNR_VST_OFST_2;
    int32_t FW_RNR_VST_STD_2;
    int32_t FW_RNR_VST_A1_3;
    int32_t FW_RNR_VST_A0_3;
    int32_t FW_RNR_VST_A2_3;
    int32_t FW_RNR_VST_RNG_3;
    int32_t FW_RNR_VST_OFST_3;
    int32_t FW_RNR_VST_STD_3;
    int32_t FW_RNR_VST_A1_4;
    int32_t FW_RNR_VST_A0_4;
    int32_t FW_RNR_VST_A2_4;
    int32_t FW_RNR_VST_RNG_4;
    int32_t FW_RNR_VST_OFST_4;
    int32_t FW_RNR_VST_STD_4;
    int32_t FW_RNR_VST_A1_5;
    int32_t FW_RNR_VST_A0_5;
    int32_t FW_RNR_VST_A2_5;
    int32_t FW_RNR_VST_RNG_5;
    int32_t FW_RNR_VST_OFST_5;
    int32_t FW_RNR_VST_STD_5;
    int32_t FW_RNR_VST_A1_6;
    int32_t FW_RNR_VST_A0_6;
    int32_t FW_RNR_VST_A2_6;
    int32_t FW_RNR_VST_RNG_6;
    int32_t FW_RNR_VST_OFST_6;
    int32_t FW_RNR_VST_STD_6;
    int32_t FW_RNR_VST_A1_7;
    int32_t FW_RNR_VST_A0_7;
    int32_t FW_RNR_VST_A2_7;
    int32_t FW_RNR_VST_RNG_7;
    int32_t FW_RNR_VST_OFST_7;
    int32_t FW_RNR_VST_STD_7;
    int32_t FW_RNR_VST_A1_8;
    int32_t FW_RNR_VST_A0_8;
    int32_t FW_RNR_VST_A2_8;
    int32_t FW_RNR_VST_RNG_8;
    int32_t FW_RNR_VST_OFST_8;
    int32_t FW_RNR_VST_STD_8;
    int32_t FW_RNR_VST_A1_9;
    int32_t FW_RNR_VST_A0_9;
    int32_t FW_RNR_VST_A2_9;
    int32_t FW_RNR_VST_RNG_9;
    int32_t FW_RNR_VST_OFST_9;
    int32_t FW_RNR_VST_STD_9;
  } FW_RNR_VST;

  struct stFW_RNR_NR_TUNING {
    int32_t FW_RNR_SLK_EN;
    int32_t FW_RNR_VHDR_NR_MODE;
    int32_t FW_RNR_VHDR_USE_HDR_RATIO;
    int32_t FW_RNR_REDUCTION_RAT;
    int32_t FW_RNR_CTRL_RSV0;
    int32_t FW_RNR_C_RAT;
    int32_t FW_RNR_C_GAIN_TH;
    int32_t FW_RNR_NR_RSV0;
    int32_t FW_RNR_L_STR_0;
    int32_t FW_RNR_C_STR_0;
    int32_t FW_RNR_E0_L_STR_0;
    int32_t FW_RNR_E0_C_STR_0;
    int32_t FW_RNR_E1_L_STR_0;
    int32_t FW_RNR_E1_C_STR_0;
    int32_t FW_RNR_E2_L_STR_0;
    int32_t FW_RNR_E2_C_STR_0;
    int32_t FW_RNR_L_STR_1;
    int32_t FW_RNR_C_STR_1;
    int32_t FW_RNR_E0_L_STR_1;
    int32_t FW_RNR_E0_C_STR_1;
    int32_t FW_RNR_E1_L_STR_1;
    int32_t FW_RNR_E1_C_STR_1;
    int32_t FW_RNR_E2_L_STR_1;
    int32_t FW_RNR_E2_C_STR_1;
    int32_t FW_RNR_L_STR_2;
    int32_t FW_RNR_C_STR_2;
    int32_t FW_RNR_E0_L_STR_2;
    int32_t FW_RNR_E0_C_STR_2;
    int32_t FW_RNR_E1_L_STR_2;
    int32_t FW_RNR_E1_C_STR_2;
    int32_t FW_RNR_E2_L_STR_2;
    int32_t FW_RNR_E2_C_STR_2;
    int32_t FW_RNR_L_STR_3;
    int32_t FW_RNR_C_STR_3;
    int32_t FW_RNR_E0_L_STR_3;
    int32_t FW_RNR_E0_C_STR_3;
    int32_t FW_RNR_E1_L_STR_3;
    int32_t FW_RNR_E1_C_STR_3;
    int32_t FW_RNR_E2_L_STR_3;
    int32_t FW_RNR_E2_C_STR_3;
    int32_t FW_RNR_L_STR_4;
    int32_t FW_RNR_C_STR_4;
    int32_t FW_RNR_E0_L_STR_4;
    int32_t FW_RNR_E0_C_STR_4;
    int32_t FW_RNR_E1_L_STR_4;
    int32_t FW_RNR_E1_C_STR_4;
    int32_t FW_RNR_E2_L_STR_4;
    int32_t FW_RNR_E2_C_STR_4;
    int32_t FW_RNR_L_STR_5;
    int32_t FW_RNR_C_STR_5;
    int32_t FW_RNR_E0_L_STR_5;
    int32_t FW_RNR_E0_C_STR_5;
    int32_t FW_RNR_E1_L_STR_5;
    int32_t FW_RNR_E1_C_STR_5;
    int32_t FW_RNR_E2_L_STR_5;
    int32_t FW_RNR_E2_C_STR_5;
    int32_t FW_RNR_L_STR_6;
    int32_t FW_RNR_C_STR_6;
    int32_t FW_RNR_E0_L_STR_6;
    int32_t FW_RNR_E0_C_STR_6;
    int32_t FW_RNR_E1_L_STR_6;
    int32_t FW_RNR_E1_C_STR_6;
    int32_t FW_RNR_E2_L_STR_6;
    int32_t FW_RNR_E2_C_STR_6;
    int32_t FW_RNR_L_STR_7;
    int32_t FW_RNR_C_STR_7;
    int32_t FW_RNR_E0_L_STR_7;
    int32_t FW_RNR_E0_C_STR_7;
    int32_t FW_RNR_E1_L_STR_7;
    int32_t FW_RNR_E1_C_STR_7;
    int32_t FW_RNR_E2_L_STR_7;
    int32_t FW_RNR_E2_C_STR_7;
    int32_t FW_RNR_L_STR_8;
    int32_t FW_RNR_C_STR_8;
    int32_t FW_RNR_E0_L_STR_8;
    int32_t FW_RNR_E0_C_STR_8;
    int32_t FW_RNR_E1_L_STR_8;
    int32_t FW_RNR_E1_C_STR_8;
    int32_t FW_RNR_E2_L_STR_8;
    int32_t FW_RNR_E2_C_STR_8;
    int32_t FW_RNR_L_STR_9;
    int32_t FW_RNR_C_STR_9;
    int32_t FW_RNR_E0_L_STR_9;
    int32_t FW_RNR_E0_C_STR_9;
    int32_t FW_RNR_E1_L_STR_9;
    int32_t FW_RNR_E1_C_STR_9;
    int32_t FW_RNR_E2_L_STR_9;
    int32_t FW_RNR_E2_C_STR_9;
    int32_t FW_RNR_SPT_X0;
    int32_t FW_RNR_SPT_X1;
    int32_t FW_RNR_SPT_X2;
    int32_t FW_RNR_SPT_X3;
    int32_t FW_RNR_SPT_X4;
    int32_t FW_RNR_SPT_RAT0;
    int32_t FW_RNR_SPT_RAT1;
    int32_t FW_RNR_SPT_RAT2;
    int32_t FW_RNR_SPT_RAT3;
    int32_t FW_RNR_SPT_RAT4;
    int32_t FW_RNR_NR_RATIO_EST0;
    int32_t FW_RNR_NR_RATIO_EST1;
    int32_t FW_RNR_NR_RATIO_EST2;
    int32_t FW_RNR_ER_MAPPING;
    int32_t FW_RNR_NR_RSV1;
    int32_t FW_RNR_NR_RSV2;
    int32_t FW_RNR_NR_RSV3;
    int32_t FW_RNR_NR_RSV4;
    int32_t FW_RNR_NR_RSV5;
    int32_t FW_RNR_NR_RSV6;
    int32_t FW_RNR_NR_RSV7;
    int32_t FW_RNR_NR_RSV8;
    int32_t FW_RNR_NR_RSV9;
    int32_t FW_RNR_NR_RSV10;
    int32_t FW_RNR_NR_RSV11;
    int32_t FW_RNR_NR_RSV12;
    int32_t FW_RNR_NR_RSV13;
    int32_t FW_RNR_NR_RSV14;
    int32_t FW_RNR_NR_RSV15;
    int32_t FW_RNR_NR_RSV16;
    int32_t FW_RNR_NR_RSV17;
    int32_t FW_RNR_NR_RSV18;
    int32_t FW_RNR_NR_RSV19;
    int32_t FW_RNR_NR_RSV20;
    int32_t FW_RNR_NR_RSV21;
    int32_t FW_RNR_NR_RSV22;
    int32_t FW_RNR_NR_RSV23;
    int32_t FW_RNR_NR_RSV24;
    int32_t FW_RNR_NR_RSV25;
    int32_t FW_RNR_NR_RSV26;
    int32_t FW_RNR_NR_RSV27;
    int32_t FW_RNR_NR_RSV28;
    int32_t FW_RNR_NR_RSV29;
    int32_t FW_RNR_NR_RSV30;
    int32_t FW_RNR_NR_RSV31;
  } FW_RNR_NR_TUNING;
};
/********************************************************************************
 *
 *********************************************************************************/
class CLASS_DECLSPEC MTKRNR {
 public:
  // static MTKRNR* createInstance();
  static std::shared_ptr<MTKRNR> createInstance();
  virtual void destroyInstance() = 0;

  virtual ~MTKRNR(){};

  // Process Control
  virtual int32_t RNR_SetParam(uint32_t FeatureID, void*);
  virtual int32_t RNR_Main(void* pRNR_Output,
                           uint32_t& NoiseRatio_Estimate,
                           const int output_type = -1,
                           const int dump_exif = 1);

 private:
};
#endif  // AAA_ISPHAL_SRC_V3_ISP_INTERPOLATION_FW_RNR_MTKRNR_H_
