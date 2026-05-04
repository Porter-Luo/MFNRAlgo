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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FACENR_INTERPOLATION_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FACENR_INTERPOLATION_H_

#include <ispblocks/IspBlockControls.h>
#include <isphal/IspControls.h>
#include "BasicModule/auto/isp/isp_db_Type.h"

#define APLHA_MAP_SIZE 320 * 320

struct FaceNR_EXIF_INFO {
  int32_t SNR_FD_TBL_EN;
  int32_t SNR_FD_TBL_M_GAIN;
  int32_t SNR_FD_TBL_F_GAIN;
  int32_t SNR_FD_TBL_Y_GAIN;
  int32_t SNR_FD_TBL_U_GAIN;
  int32_t SNR_FD_TBL_V_GAIN;
  int32_t SNR_FD_TBL_Y_Range;
  int32_t SNR_FD_TBL_U_Range;
  int32_t SNR_FD_TBL_V_Range;
  int32_t SNR_FD_MAP_EN;
  int32_t SNR_FD_MAP_MAX_GAIN;
  int32_t SNR_FD_MAP_M_GAIN;
  int32_t SNR_FD_MAP_F_GAIN;
  int32_t SNR_FD_MAP_U_GAIN;
  int32_t SNR_FD_MAP_W_R;
  int32_t SNR_FD_MAP_H_R;
  int32_t SNR_FD_MAP_DOWN;
  int32_t SNR_FD_MAP_Y_RANGE;
  int32_t SNR_FD_MAP_U_RANGE;
  int32_t SNR_FD_MAP_V_RANGE;
  int32_t SNR_FD_MAP_EYES_EN;
  int32_t SNR_FD_MAP_EYES_SIZE_R;
  int32_t SNR_FD_MAP_EYES_CV_TH0;
  int32_t SNR_FD_MAP_EYES_CV_TH1;
  int32_t SNR_FD_MAP_SIZE_TH0;
  int32_t SNR_FD_MAP_SIZE_TH1;
  int32_t SNR_FD_MAP_SIZE_GAIN1;
  int32_t SNR_FD_MAP_GENDER_BAL_EN;
  int32_t SNR_FD_TCY0;
  int32_t SNR_FD_TCY1;
  int32_t SNR_FD_TCY2;
  int32_t SNR_FD_TCY3;
  int32_t SNR_FD_TCY4;
  int32_t SNR_FD_TCY5;
  int32_t SNR_FD_TCY6;
  int32_t SNR_FD_TCY7;
  int32_t SNR_FD_TCY8;
  int32_t SNR_FD_TCY9;
  int32_t SNR_FD_TCY10;
  int32_t SNR_FD_TCY11;
  int32_t SNR_FD_TCY12;
  int32_t SNR_FD_TCY13;
  int32_t SNR_FD_TCY14;
  int32_t SNR_FD_TCY15;
  int32_t SNR_FD_TCY16;
  int32_t SNR_FD_TCY17;
  int32_t SNR_FD_TCY18;
  int32_t SNR_FD_TCY19;
  int32_t SNR_FD_TCY20;
  int32_t SNR_FD_TCY21;
  int32_t SNR_FD_TCY22;
  int32_t SNR_FD_TCY23;
  int32_t SNR_FD_TCY24;
  int32_t SNR_FD_TCY25;
  int32_t SNR_FD_TCY26;
  int32_t SNR_FD_TCY27;
  int32_t SNR_FD_TCY28;
  int32_t SNR_FD_TCY29;
  int32_t SNR_FD_TCY30;
  int32_t SNR_FD_TCY31;
  int32_t SNR_FD_TCY32;
  int32_t SNR_FD_TCY33;
  int32_t SNR_FD_TCY34;
  int32_t SNR_FD_TCY35;
  int32_t SNR_FD_TCY36;
  int32_t SNR_FD_TCY37;
  int32_t SNR_FD_TCY38;
  int32_t SNR_FD_TCY39;
  int32_t SNR_FD_TCY40;
  int32_t SNR_FD_TCY41;
  int32_t SNR_FD_TCY42;
  int32_t SNR_FD_TCY43;
  int32_t SNR_FD_TCY44;
  int32_t SNR_FD_TCY45;
  int32_t SNR_FD_TCY46;
  int32_t SNR_FD_TCY47;
  int32_t SNR_FD_TCY48;
  int32_t SNR_FD_TCY49;
  int32_t SNR_FD_TCY50;
  int32_t SNR_FD_TCY51;
  int32_t SNR_FD_TCY52;
  int32_t SNR_FD_TCY53;
  int32_t SNR_FD_TCY54;
  int32_t SNR_FD_TCY55;
  int32_t SNR_FD_TCY56;
  int32_t SNR_FD_TCY57;
  int32_t SNR_FD_TCY58;
  int32_t SNR_FD_TCY59;
  int32_t SNR_FD_TCY60;
  int32_t SNR_FD_TCY61;
  int32_t SNR_FD_TCY62;
  int32_t SNR_FD_TCY63;
  int32_t SW_SNR_FD_TCY_U;
  int32_t SW_SNR_FD_TCY_V;
  int32_t rsv1;
  int32_t rsv2;
  int32_t rsv3;
  int32_t rsv4;
  int32_t rsv5;
  int32_t rsv6;
  int32_t rsv7;
  int32_t rsv8;
  int32_t rsv9;
  int32_t rsv10;
  int32_t rsv11;
  int32_t rsv12;
};

MVOID Face_Color_Remapping(
    const mtk::isphal::CAMERA_TUNING_FD_INFO_T& rFdInfoOut,
    MUINT32 u4IsGmaCurveSame);

MVOID SNR_FD_ALPHA_MAP(
    mtk::isphal::CAMERA_TUNING_FD_INFO_T const& rFdInfo,
    mtk::isphal::v1_0::IspBlockControl const& ctrl,
    isp_fwsnr_Param& rFD_SNR,
    MUINT8 alphamap[APLHA_MAP_SIZE],  // in & out
    ISP_NVRAM_SNR_SKIN_T& rsnr_skin,
    MUINT32 snri_x_size,
    MUINT32 snri_y_size);

MVOID fwAlgoCalculate_FaceNR(mtk::isphal::v1_0::IspBlockControl const& ctrl,
             isp_fwsnr_Param& rSmoothFD_SNR,    // SW param input
             isp_snrtbl_Param& rSmoothANR_TBL,  // input & output
             ISP_NVRAM_SNR_SKIN_T& rSNR_SKIN,   // output
             MUINT32 snri_x_size,
             MUINT32 snri_y_size,
             MUINT8 snri_alpha_map[APLHA_MAP_SIZE],  // int* snri_alpha_map,
             MUINT32 u4IsGmaCurveSame,
             FaceNR_EXIF_INFO* rFaceNR);

MVOID ISP_INTERPOLATION_SNR_FD(MUINT32 u4RealISO,   // Real ISO
                               MUINT32 u4UpperISO,  // Upper ISO
                               MUINT32 u4LowerISO,  // Lower ISO
                               isp_fwsnr_Param const& rUpperLowerFaceNR,
                               isp_fwsnr_Param const& rLowerLowerFaceNR,
                               isp_fwsnr_Param& rSnrFd,
                               FaceNR_EXIF_INFO* rFaceNR);

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FACENR_INTERPOLATION_H_
