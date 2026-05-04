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
#include <cstdint>
#ifndef AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_CCM_INTERPOLATION_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_CCM_INTERPOLATION_H_

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <camera_custom_nvram.h>

typedef unsigned int MUINT32;
typedef uint16_t MUINT16;
typedef unsigned char MUINT8;
typedef signed int MINT32;
typedef int16_t MINT16;
typedef signed char MINT8;
typedef int MBOOL;
typedef float MFLOAT;
typedef void MVOID;

typedef struct {
  MINT16 i4R;
  MINT16 i4B;
  MINT16 i4G;
} AWB_GAIN_t;

typedef struct {
  MINT32 M11[2][10];
  MINT32 M12[2][10];
  MINT32 M13[2][10];
  MINT32 M21[2][10];
  MINT32 M22[2][10];
  MINT32 M23[2][10];
  MINT32 M31[2][10];
  MINT32 M32[2][10];
  MINT32 M33[2][10];
} ISP_CCM_2D_T;

typedef struct {
  MINT32 M11;
  MINT32 M12;
  MINT32 M13;
  MINT32 M21;
  MINT32 M22;
  MINT32 M23;
  MINT32 M31;
  MINT32 M32;
  MINT32 M33;
} ISP_CCM_T;

typedef struct {
  MINT16 RealLV;             // i4RealLightValue_x10
  MINT16 AWB_NoPrefGain[3];  // a_rAWBOutput.rAWBSyncInput_N3D.rAwbGainNoPref
  MINT16 NoPrefCCT;          // a_rAWBOutput.rAWBInfo.i4CCT
  MUINT16 CCM_ACC;
} CCM_Info;

typedef struct {
  MUINT32 CCM_ALGO_VER;
  MUINT32 CCM_Param_VER;
  MUINT32 CCM_UpperLV;
  MUINT32 CCM_LowerLV;
  MUINT32 CCM_RealLV;
  MUINT32 CCM_input_Rgain;
  MUINT32 CCM_input_Bgain;
  MUINT32 CCM_final_Rgain;
  MUINT32 CCM_final_Bgain;
  MUINT32 CCM_COEF1;
  MUINT32 CCM_COEF2;
  MUINT32 CCM_COEF3;
  MUINT32 CCM_CNV_00;
  MUINT32 CCM_CNV_01;
  MUINT32 CCM_CNV_02;
  MUINT32 CCM_CNV_10;
  MUINT32 CCM_CNV_11;
  MUINT32 CCM_CNV_12;
  MUINT32 CCM_CNV_20;
  MUINT32 CCM_CNV_21;
  MUINT32 CCM_CNV_22;
  MUINT32 CCM_SmoothCCM_flag;  // 0: no 1: apply SmoothCCM
} CCM_EXIF_INFO;

MVOID ISP_INTERPOLATION_CCM(ISP_CCM_T& rCCMOutput,
                            MINT16 UpperLV,
                            MINT16 LowerLV,
                            MINT16 HQC_Flag,
                            CCM_Info const& rColorInfo,
                            const isp_ccm_Param& rCCMOUpper,
                            const isp_ccm_Param& rCCMOLower,
                            ISP_CCM_T* pSmoothCCM_Record,
                            CCM_EXIF_INFO* pExif_info);
#endif  // AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_CCM_INTERPOLATION_H_
