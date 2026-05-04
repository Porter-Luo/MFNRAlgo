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
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.7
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

#define LOG_TAG "facenr_interpolation"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaa_log.h>
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <camera_custom_nvram.h>
#include <facenr_interpolation.h>
#include <isphal/IspControls.h>
#include <math.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <stdlib.h>
#include <utilSystrace.h>

#define GGM_TABLE_SIZE 64
#define CLIP(a, b, c) ((a < b) ? b : ((a > c) ? c : a))

#define INTER_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define FaceNR_LOG_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      INTER_LOGD(__VA_ARGS__);   \
    }                            \
  } while (0)

MBOOL bFaceMapDebug = MFALSE;
MUINT16 g_Smooth_FaceNR_Ver = 120;  // V1.20

typedef struct {
  MINT32 YUVsts[15][5];  // face statistic data, only first five face valid
  MINT8 fld_GenderLabel[15];
  MINT32 fld_rip[15];
  MINT32 rect[15][4];
  MINT32 GenderNum;
  MINT32 LandmarkNum;
  MINT32 Face_Leye[15][4];
  MINT32 Face_Reye[15][4];
  MINT32 Landmark_CV[15];
  MINT32 FaceNum;
  MINT32 FD_Source;
  uint32_t TCY_UV_gain;
  uint32_t TCY_Y_curve[32];
} SNR_FD_Info_T;

MINT32 MIN(MINT32 a, MINT32 b) {
  MINT32 output = 0;

  if (a < b) {
    output = a;
  } else {
    output = b;
  }

  return output;
}

MINT32 MAX(MINT32 a, MINT32 b) {
  MINT32 output = 0;

  if (a > b) {
    output = a;
  } else {
    output = b;
  }

  return output;
}

typedef struct {
  int x;
  int y;
  int w;
  int h;
} FaceRect;

MINT32 Interpolation_1D(double Ratio_Lo,
                        double Ratio_Up,
                        MINT32 PARAMpre,
                        MINT32 PARAMpos,
                        MINT32 Method) {
  MINT32 InterPARAM = 0;

  switch (Method) {
    case 1:
      if (Ratio_Lo > Ratio_Up) {
        InterPARAM = PARAMpre;
      } else {
        InterPARAM = PARAMpos;
      }

      break;
    case 0:
    default:
      double temp = (Ratio_Lo * PARAMpre + Ratio_Up * PARAMpos);
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
  }

  return InterPARAM;
}

MVOID ISP_INTERPOLATION_SNR_FD(
    MUINT32 u4RealISO,                         // Real ISO
    MUINT32 u4UpperISO,                        // Upper ISO
    MUINT32 u4LowerISO,                        // Lower ISO
    isp_fwsnr_Param const& rUpperLowerFaceNR,  // settings for upper ISO lower
    isp_fwsnr_Param const& rLowerLowerFaceNR,  // settings for lower ISO lower
    isp_fwsnr_Param& rSnrFd,
    FaceNR_EXIF_INFO* rFaceNR) {
  MBOOL bSmoothSNRFDDebug = MFALSE;
  getPropInt("vendor.debug.smooth_snr_fd.enable", &bSmoothSNRFDDebug, 0);

  MINT32 pre_TBL_EN = rUpperLowerFaceNR.SNR_FD_TBL_EN;
  MINT32 pre_TBL_M_GAIN = rUpperLowerFaceNR.SNR_FD_TBL_M_GAIN;
  MINT32 pre_TBL_F_GAIN = rUpperLowerFaceNR.SNR_FD_TBL_F_GAIN;
  MINT32 pre_TBL_Y_GAIN = rUpperLowerFaceNR.SNR_FD_TBL_Y_GAIN;
  MINT32 pre_TBL_U_GAIN = rUpperLowerFaceNR.SNR_FD_TBL_U_GAIN;
  MINT32 pre_TBL_V_GAIN = rUpperLowerFaceNR.SNR_FD_TBL_V_GAIN;
  MINT32 pre_TBL_Y_Range = rUpperLowerFaceNR.SNR_FD_TBL_Y_RANGE;
  MINT32 pre_TBL_U_Range = rUpperLowerFaceNR.SNR_FD_TBL_U_RANGE;
  MINT32 pre_TBL_V_Range = rUpperLowerFaceNR.SNR_FD_TBL_V_RANGE;
  MINT32 pre_MAP_EN = rUpperLowerFaceNR.SNR_FD_MAP_EN;
  MINT32 pre_MAP_MAX_GAIN = rUpperLowerFaceNR.SNR_FD_MAP_MAX_GAIN;
  MINT32 pre_MAP_M_GAIN = rUpperLowerFaceNR.SNR_FD_MAP_M_GAIN;
  MINT32 pre_MAP_F_GAIN = rUpperLowerFaceNR.SNR_FD_MAP_F_GAIN;
  MINT32 pre_MAP_U_GAIN = rUpperLowerFaceNR.SNR_FD_MAP_U_GAIN;
  MINT32 pre_MAP_W_R = rUpperLowerFaceNR.SNR_FD_MAP_W_R;
  MINT32 pre_MAP_H_R = rUpperLowerFaceNR.SNR_FD_MAP_H_R;
  MINT32 pre_MAP_DOWN = rUpperLowerFaceNR.SNR_FD_MAP_DOWN;
  MINT32 pre_MAP_Y_RANGE = rUpperLowerFaceNR.SNR_FD_MAP_Y_RANGE;
  MINT32 pre_MAP_U_RANGE = rUpperLowerFaceNR.SNR_FD_MAP_U_RANGE;
  MINT32 pre_MAP_V_RANGE = rUpperLowerFaceNR.SNR_FD_MAP_V_RANGE;
  MINT32 pre_MAP_EYES_EN = rUpperLowerFaceNR.SNR_FD_MAP_EYES_EN;
  MINT32 pre_MAP_EYES_SIZE_R = rUpperLowerFaceNR.SNR_FD_MAP_EYES_SIZE_R;
  MINT32 pre_MAP_EYES_CV_TH0 = rUpperLowerFaceNR.SNR_FD_MAP_EYES_CV_TH0;
  MINT32 pre_MAP_EYES_CV_TH1 = rUpperLowerFaceNR.SNR_FD_MAP_EYES_CV_TH1;
  MINT32 pre_MAP_SIZE_TH0 = rUpperLowerFaceNR.SNR_FD_MAP_SIZE_TH0;
  MINT32 pre_MAP_SIZE_TH1 = rUpperLowerFaceNR.SNR_FD_MAP_SIZE_TH1;
  MINT32 pre_MAP_SIZE_GAIN1 = rUpperLowerFaceNR.SNR_FD_MAP_SIZE_GAIN1;
  MINT32 pre_MAP_GENDER_BAL_EN = rUpperLowerFaceNR.SNR_FD_MAP_GENDER_BAL_EN;

  MINT32 pos_TBL_EN = rLowerLowerFaceNR.SNR_FD_TBL_EN;
  MINT32 pos_TBL_M_GAIN = rLowerLowerFaceNR.SNR_FD_TBL_M_GAIN;
  MINT32 pos_TBL_F_GAIN = rLowerLowerFaceNR.SNR_FD_TBL_F_GAIN;
  MINT32 pos_TBL_Y_GAIN = rLowerLowerFaceNR.SNR_FD_TBL_Y_GAIN;
  MINT32 pos_TBL_U_GAIN = rLowerLowerFaceNR.SNR_FD_TBL_U_GAIN;
  MINT32 pos_TBL_V_GAIN = rLowerLowerFaceNR.SNR_FD_TBL_V_GAIN;
  MINT32 pos_TBL_Y_Range = rLowerLowerFaceNR.SNR_FD_TBL_Y_RANGE;
  MINT32 pos_TBL_U_Range = rLowerLowerFaceNR.SNR_FD_TBL_U_RANGE;
  MINT32 pos_TBL_V_Range = rLowerLowerFaceNR.SNR_FD_TBL_V_RANGE;
  MINT32 pos_MAP_EN = rLowerLowerFaceNR.SNR_FD_MAP_EN;
  MINT32 pos_MAP_MAX_GAIN = rLowerLowerFaceNR.SNR_FD_MAP_MAX_GAIN;
  MINT32 pos_MAP_M_GAIN = rLowerLowerFaceNR.SNR_FD_MAP_M_GAIN;
  MINT32 pos_MAP_F_GAIN = rLowerLowerFaceNR.SNR_FD_MAP_F_GAIN;
  MINT32 pos_MAP_U_GAIN = rLowerLowerFaceNR.SNR_FD_MAP_U_GAIN;
  MINT32 pos_MAP_W_R = rLowerLowerFaceNR.SNR_FD_MAP_W_R;
  MINT32 pos_MAP_H_R = rLowerLowerFaceNR.SNR_FD_MAP_H_R;
  MINT32 pos_MAP_DOWN = rLowerLowerFaceNR.SNR_FD_MAP_DOWN;
  MINT32 pos_MAP_Y_RANGE = rLowerLowerFaceNR.SNR_FD_MAP_Y_RANGE;
  MINT32 pos_MAP_U_RANGE = rLowerLowerFaceNR.SNR_FD_MAP_U_RANGE;
  MINT32 pos_MAP_V_RANGE = rLowerLowerFaceNR.SNR_FD_MAP_V_RANGE;
  MINT32 pos_MAP_EYES_EN = rLowerLowerFaceNR.SNR_FD_MAP_EYES_EN;
  MINT32 pos_MAP_EYES_SIZE_R = rLowerLowerFaceNR.SNR_FD_MAP_EYES_SIZE_R;
  MINT32 pos_MAP_EYES_CV_TH0 = rLowerLowerFaceNR.SNR_FD_MAP_EYES_CV_TH0;
  MINT32 pos_MAP_EYES_CV_TH1 = rLowerLowerFaceNR.SNR_FD_MAP_EYES_CV_TH1;
  MINT32 pos_MAP_SIZE_TH0 = rLowerLowerFaceNR.SNR_FD_MAP_SIZE_TH0;
  MINT32 pos_MAP_SIZE_TH1 = rLowerLowerFaceNR.SNR_FD_MAP_SIZE_TH1;
  MINT32 pos_MAP_SIZE_GAIN1 = rLowerLowerFaceNR.SNR_FD_MAP_SIZE_GAIN1;
  MINT32 pos_MAP_GENDER_BAL_EN = rLowerLowerFaceNR.SNR_FD_MAP_GENDER_BAL_EN;

  // interpolation initial

  double RATIO_ISO_lo = 0;
  double RATIO_ISO_up = 0;

  // protection for out-of-bound
  FaceNR_LOG_IF(bSmoothSNRFDDebug,
                "u4RealISO : %d  u4LowerISO :  %d  u4UpperISO : %d\n",
                u4RealISO, u4LowerISO, u4UpperISO);

  if (u4RealISO <= u4LowerISO) {
    RATIO_ISO_lo = 1;
  } else if (u4RealISO >= u4UpperISO) {
    RATIO_ISO_lo = 0;
  } else {
    RATIO_ISO_lo = (u4UpperISO - u4RealISO) / (u4UpperISO - u4LowerISO);
  }

  RATIO_ISO_up = 1.0 - RATIO_ISO_lo;
  FaceNR_LOG_IF(bSmoothSNRFDDebug, "RATIO_ISO_lo : %f  RATIO_ISO_up : %f\n",
                RATIO_ISO_lo, RATIO_ISO_up);
  // interpolation core
  MINT32 TBL_EN =
      Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up, pre_TBL_EN, pos_TBL_EN, 1);
  MINT32 TBL_M_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                       pre_TBL_M_GAIN, pos_TBL_M_GAIN, 0);
  MINT32 TBL_F_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                       pre_TBL_F_GAIN, pos_TBL_F_GAIN, 0);
  MINT32 TBL_Y_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                       pre_TBL_Y_GAIN, pos_TBL_Y_GAIN, 0);
  MINT32 TBL_U_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                       pre_TBL_U_GAIN, pos_TBL_U_GAIN, 0);
  MINT32 TBL_V_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                       pre_TBL_V_GAIN, pos_TBL_V_GAIN, 0);
  MINT32 TBL_Y_Range = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                        pre_TBL_Y_Range, pos_TBL_Y_Range, 0);
  MINT32 TBL_U_Range = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                        pre_TBL_U_Range, pos_TBL_U_Range, 0);
  MINT32 TBL_V_Range = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                        pre_TBL_V_Range, pos_TBL_V_Range, 0);
  MINT32 MAP_EN =
      Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_EN, pos_MAP_EN, 1);
  MINT32 MAP_MAX_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                         pre_MAP_MAX_GAIN, pos_MAP_MAX_GAIN, 0);
  MINT32 MAP_M_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                       pre_MAP_M_GAIN, pos_MAP_M_GAIN, 0);
  MINT32 MAP_F_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                       pre_MAP_F_GAIN, pos_MAP_F_GAIN, 0);
  MINT32 MAP_W_R =
      Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_W_R, pos_MAP_W_R, 0);
  MINT32 MAP_H_R =
      Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_H_R, pos_MAP_H_R, 0);
  MINT32 MAP_DOWN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_DOWN,
                                     pos_MAP_DOWN, 0);
  MINT32 MAP_Y_RANGE = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                        pre_MAP_Y_RANGE, pos_MAP_Y_RANGE, 0);
  MINT32 MAP_U_RANGE = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                        pre_MAP_U_RANGE, pos_MAP_U_RANGE, 0);
  MINT32 MAP_V_RANGE = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                        pre_MAP_V_RANGE, pos_MAP_V_RANGE, 0);
  MINT32 MAP_EYES_EN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                        pre_MAP_EYES_EN, pos_MAP_EYES_EN, 1);
  MINT32 MAP_EYES_SIZE_R = Interpolation_1D(
      RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_EYES_SIZE_R, pos_MAP_EYES_SIZE_R, 0);
  MINT32 MAP_EYES_CV_TH0 = Interpolation_1D(
      RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_EYES_CV_TH0, pos_MAP_EYES_CV_TH0, 0);
  MINT32 MAP_EYES_CV_TH1 = Interpolation_1D(
      RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_EYES_CV_TH1, pos_MAP_EYES_CV_TH1, 0);
  MINT32 MAP_SIZE_TH0 = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                         pre_MAP_SIZE_TH0, pos_MAP_SIZE_TH0, 0);
  MINT32 MAP_SIZE_TH1 = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                         pre_MAP_SIZE_TH1, pos_MAP_SIZE_TH1, 0);
  MINT32 MAP_SIZE_GAIN1 = Interpolation_1D(
      RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_SIZE_GAIN1, pos_MAP_SIZE_GAIN1, 0);
  MINT32 MAP_GENDER_BAL_EN =
      Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up, pre_MAP_GENDER_BAL_EN,
                       pos_MAP_GENDER_BAL_EN, 1);
  MINT32 MAP_U_GAIN = Interpolation_1D(RATIO_ISO_lo, RATIO_ISO_up,
                                       pre_MAP_U_GAIN, pos_MAP_U_GAIN, 0);
  // interpolation result assignment
  rSnrFd.SNR_FD_TBL_EN = 0;
  rSnrFd.SNR_FD_TBL_M_GAIN = TBL_M_GAIN;
  rSnrFd.SNR_FD_TBL_F_GAIN = TBL_F_GAIN;
  rSnrFd.SNR_FD_TBL_Y_GAIN = TBL_Y_GAIN;
  rSnrFd.SNR_FD_TBL_U_GAIN = TBL_U_GAIN;
  rSnrFd.SNR_FD_TBL_V_GAIN = TBL_V_GAIN;
  rSnrFd.SNR_FD_TBL_Y_RANGE = TBL_Y_Range;
  rSnrFd.SNR_FD_TBL_U_RANGE = TBL_U_Range;
  rSnrFd.SNR_FD_TBL_V_RANGE = TBL_V_Range;
  rSnrFd.SNR_FD_MAP_EN = MAP_EN;
  rSnrFd.SNR_FD_MAP_MAX_GAIN = MAP_MAX_GAIN;
  rSnrFd.SNR_FD_MAP_M_GAIN = MAP_M_GAIN;
  rSnrFd.SNR_FD_MAP_F_GAIN = MAP_F_GAIN;
  rSnrFd.SNR_FD_MAP_U_GAIN = MAP_U_GAIN;
  rSnrFd.SNR_FD_MAP_W_R = MAP_W_R;
  rSnrFd.SNR_FD_MAP_H_R = MAP_H_R;
  rSnrFd.SNR_FD_MAP_DOWN = MAP_DOWN;
  rSnrFd.SNR_FD_MAP_Y_RANGE = MAP_Y_RANGE;
  rSnrFd.SNR_FD_MAP_U_RANGE = MAP_U_RANGE;
  rSnrFd.SNR_FD_MAP_V_RANGE = MAP_V_RANGE;
  rSnrFd.SNR_FD_MAP_EYES_EN = MAP_EYES_EN;
  rSnrFd.SNR_FD_MAP_EYES_SIZE_R = MAP_EYES_SIZE_R;
  rSnrFd.SNR_FD_MAP_EYES_CV_TH0 = MAP_EYES_CV_TH0;
  rSnrFd.SNR_FD_MAP_EYES_CV_TH1 = MAP_EYES_CV_TH1;
  rSnrFd.SNR_FD_MAP_SIZE_TH0 = MAP_SIZE_TH0;
  rSnrFd.SNR_FD_MAP_SIZE_TH1 = MAP_SIZE_TH1;
  rSnrFd.SNR_FD_MAP_SIZE_GAIN1 = MAP_SIZE_GAIN1;
  rSnrFd.SNR_FD_MAP_GENDER_BAL_EN = MAP_GENDER_BAL_EN;

  if (rFaceNR != nullptr) {
    rFaceNR->SNR_FD_TBL_EN = 0;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_EN : %d\n",
                  rFaceNR->SNR_FD_TBL_EN);
    rFaceNR->SNR_FD_TBL_M_GAIN = TBL_M_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_M_GAIN : %d\n",
                  rFaceNR->SNR_FD_TBL_M_GAIN);
    rFaceNR->SNR_FD_TBL_F_GAIN = TBL_F_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_F_GAIN : %d\n",
                  rFaceNR->SNR_FD_TBL_F_GAIN);
    rFaceNR->SNR_FD_TBL_Y_GAIN = TBL_Y_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_Y_GAIN : %d\n",
                  rFaceNR->SNR_FD_TBL_Y_GAIN);
    rFaceNR->SNR_FD_TBL_U_GAIN = TBL_U_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_U_GAIN : %d\n",
                  rFaceNR->SNR_FD_TBL_U_GAIN);
    rFaceNR->SNR_FD_TBL_V_GAIN = TBL_V_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_V_GAIN : %d\n",
                  rFaceNR->SNR_FD_TBL_V_GAIN);
    rFaceNR->SNR_FD_TBL_Y_Range = TBL_Y_Range;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_Y_Range : %d\n",
                  rFaceNR->SNR_FD_TBL_Y_Range);
    rFaceNR->SNR_FD_TBL_U_Range = TBL_U_Range;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_U_Range : %d\n",
                  rFaceNR->SNR_FD_TBL_U_Range);
    rFaceNR->SNR_FD_TBL_V_Range = TBL_V_Range;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_TBL_V_Range : %d\n",
                  rFaceNR->SNR_FD_TBL_V_Range);
    rFaceNR->SNR_FD_MAP_EN = MAP_EN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_EN : %d\n",
                  rFaceNR->SNR_FD_MAP_EN);
    rFaceNR->SNR_FD_MAP_MAX_GAIN = MAP_MAX_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_MAX_GAIN : %d\n",
                  rFaceNR->SNR_FD_MAP_MAX_GAIN);
    rFaceNR->SNR_FD_MAP_M_GAIN = MAP_M_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_M_GAIN : %d\n",
                  rFaceNR->SNR_FD_MAP_M_GAIN);
    rFaceNR->SNR_FD_MAP_F_GAIN = MAP_F_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_F_GAIN : %d\n",
                  rFaceNR->SNR_FD_MAP_F_GAIN);
    rFaceNR->SNR_FD_MAP_U_GAIN = MAP_U_GAIN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_U_GAIN : %d\n",
                  rFaceNR->SNR_FD_MAP_U_GAIN);
    rFaceNR->SNR_FD_MAP_W_R = MAP_W_R;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_W_R : %d\n",
                  rFaceNR->SNR_FD_MAP_W_R);
    rFaceNR->SNR_FD_MAP_H_R = MAP_H_R;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_H_R : %d\n",
                  rFaceNR->SNR_FD_MAP_H_R);
    rFaceNR->SNR_FD_MAP_DOWN = MAP_DOWN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_DOWN : %d\n",
                  rFaceNR->SNR_FD_MAP_DOWN);
    rFaceNR->SNR_FD_MAP_Y_RANGE = MAP_Y_RANGE;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_Y_RANGE : %d\n",
                  rFaceNR->SNR_FD_MAP_Y_RANGE);
    rFaceNR->SNR_FD_MAP_U_RANGE = MAP_U_RANGE;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_U_RANGE : %d\n",
                  rFaceNR->SNR_FD_MAP_U_RANGE);
    rFaceNR->SNR_FD_MAP_V_RANGE = MAP_V_RANGE;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_V_RANGE : %d\n",
                  rFaceNR->SNR_FD_MAP_V_RANGE);
    rFaceNR->SNR_FD_MAP_EYES_EN = MAP_EYES_EN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_EYES_EN : %d\n",
                  rFaceNR->SNR_FD_MAP_EYES_EN);
    rFaceNR->SNR_FD_MAP_EYES_SIZE_R = MAP_EYES_SIZE_R;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_EYES_SIZE_R : %d\n",
                  rFaceNR->SNR_FD_MAP_EYES_SIZE_R);
    rFaceNR->SNR_FD_MAP_EYES_CV_TH0 = MAP_EYES_CV_TH0;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_EYES_CV_TH0 : %d\n",
                  rFaceNR->SNR_FD_MAP_EYES_CV_TH0);
    rFaceNR->SNR_FD_MAP_EYES_CV_TH1 = MAP_EYES_CV_TH1;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_EYES_CV_TH1 : %d\n",
                  rFaceNR->SNR_FD_MAP_EYES_CV_TH1);
    rFaceNR->SNR_FD_MAP_SIZE_TH0 = MAP_SIZE_TH0;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_SIZE_TH0 : %d\n",
                  rFaceNR->SNR_FD_MAP_SIZE_TH0);
    rFaceNR->SNR_FD_MAP_SIZE_TH1 = MAP_SIZE_TH1;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_SIZE_TH1 : %d\n",
                  rFaceNR->SNR_FD_MAP_SIZE_TH1);
    rFaceNR->SNR_FD_MAP_SIZE_GAIN1 = MAP_SIZE_GAIN1;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_SIZE_GAIN1 : %d\n",
                  rFaceNR->SNR_FD_MAP_SIZE_GAIN1);
    rFaceNR->SNR_FD_MAP_GENDER_BAL_EN = MAP_GENDER_BAL_EN;
    FaceNR_LOG_IF(bSmoothSNRFDDebug, "SNR_FD_MAP_GENDER_BAL_EN : %d\n",
                  rFaceNR->SNR_FD_MAP_GENDER_BAL_EN);
  }
}

MVOID Face_Color_Remapping(SNR_FD_Info_T& rFdInfoOut,
                           FaceNR_EXIF_INFO* rFaceNR) {
  MBOOL bFaceMapDebug = MFALSE;
  getPropInt("vendor.debug.FaceAlphamap.enable", &bFaceMapDebug, 0);

  MINT8 y_pos = 0;
  MINT8 y_idx = 1;
  MINT8 idx = 0;
  MINT16 dist_a = 0;
  MINT16 dist_b = 0;
  MINT16 dist = 0;
  MINT16 Y_UP = 0, Y_LO = 0, Y_UP_linear = 0, Y_LO_linear = 0;
  MINT8 U_Ratio = 1;
  MINT8 V_Ratio = 1;
  MINT32 FD_TCY_pack[32] = {0};
  MINT16 FD_TCY_unpack[GGM_TABLE_SIZE] = {0};

  for (int i = 0; i < 32; i++) {
    FD_TCY_pack[i] = rFdInfoOut.TCY_Y_curve[i];
  }
  const int fd_color_num = MIN(rFdInfoOut.FaceNum, 3);

  U_Ratio = rFdInfoOut.TCY_UV_gain >> 8;
  V_Ratio = rFdInfoOut.TCY_UV_gain - (static_cast<int>(U_Ratio) << 8);
  FaceNR_LOG_IF(bFaceMapDebug,
                "TCY_UV_gain : %d, Unpack U_Ratio : %d, V_Ratio: %d\n",
                rFdInfoOut.TCY_UV_gain, U_Ratio, V_Ratio);


  for (int i = 0; i < 32; i++) {
    FD_TCY_unpack[idx + 1] = FD_TCY_pack[i] >> 16;
    FD_TCY_unpack[idx] = FD_TCY_pack[i] - (FD_TCY_unpack[idx + 1] << 16);
    idx += 2;
  }
  // Save TCY to swtag
  if (rFaceNR != nullptr) {
    rFaceNR->SNR_FD_TCY0 = FD_TCY_unpack[0];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY0 : %d\n", rFaceNR->SNR_FD_TCY0);

    rFaceNR->SNR_FD_TCY1 = FD_TCY_unpack[1];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY1 : %d\n", rFaceNR->SNR_FD_TCY1);

    rFaceNR->SNR_FD_TCY2 = FD_TCY_unpack[2];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY2 : %d\n", rFaceNR->SNR_FD_TCY2);

    rFaceNR->SNR_FD_TCY3 = FD_TCY_unpack[3];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY3 : %d\n", rFaceNR->SNR_FD_TCY3);

    rFaceNR->SNR_FD_TCY4 = FD_TCY_unpack[4];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY4 : %d\n", rFaceNR->SNR_FD_TCY4);

    rFaceNR->SNR_FD_TCY5 = FD_TCY_unpack[5];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY5 : %d\n", rFaceNR->SNR_FD_TCY5);

    rFaceNR->SNR_FD_TCY6 = FD_TCY_unpack[6];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY6 : %d\n", rFaceNR->SNR_FD_TCY6);

    rFaceNR->SNR_FD_TCY7 = FD_TCY_unpack[7];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY7 : %d\n", rFaceNR->SNR_FD_TCY7);

    rFaceNR->SNR_FD_TCY8 = FD_TCY_unpack[8];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY8 : %d\n", rFaceNR->SNR_FD_TCY8);

    rFaceNR->SNR_FD_TCY9 = FD_TCY_unpack[9];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY9 : %d\n", rFaceNR->SNR_FD_TCY9);

    rFaceNR->SNR_FD_TCY10 = FD_TCY_unpack[10];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY10 : %d\n", rFaceNR->SNR_FD_TCY10);

    rFaceNR->SNR_FD_TCY11 = FD_TCY_unpack[11];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY11 : %d\n", rFaceNR->SNR_FD_TCY11);

    rFaceNR->SNR_FD_TCY12 = FD_TCY_unpack[12];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY12 : %d\n", rFaceNR->SNR_FD_TCY12);

    rFaceNR->SNR_FD_TCY13 = FD_TCY_unpack[13];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY13 : %d\n", rFaceNR->SNR_FD_TCY13);

    rFaceNR->SNR_FD_TCY14 = FD_TCY_unpack[14];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY14 : %d\n", rFaceNR->SNR_FD_TCY14);

    rFaceNR->SNR_FD_TCY15 = FD_TCY_unpack[15];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY15 : %d\n", rFaceNR->SNR_FD_TCY15);

    rFaceNR->SNR_FD_TCY16 = FD_TCY_unpack[16];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY16 : %d\n", rFaceNR->SNR_FD_TCY16);

    rFaceNR->SNR_FD_TCY17 = FD_TCY_unpack[17];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY17 : %d\n", rFaceNR->SNR_FD_TCY17);

    rFaceNR->SNR_FD_TCY18 = FD_TCY_unpack[18];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY18 : %d\n", rFaceNR->SNR_FD_TCY18);

    rFaceNR->SNR_FD_TCY19 = FD_TCY_unpack[19];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY19 : %d\n", rFaceNR->SNR_FD_TCY19);

    rFaceNR->SNR_FD_TCY20 = FD_TCY_unpack[20];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY20 : %d\n", rFaceNR->SNR_FD_TCY20);

    rFaceNR->SNR_FD_TCY21 = FD_TCY_unpack[21];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY21 : %d\n", rFaceNR->SNR_FD_TCY21);

    rFaceNR->SNR_FD_TCY22 = FD_TCY_unpack[22];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY22 : %d\n", rFaceNR->SNR_FD_TCY22);

    rFaceNR->SNR_FD_TCY23 = FD_TCY_unpack[23];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY23 : %d\n", rFaceNR->SNR_FD_TCY23);

    rFaceNR->SNR_FD_TCY24 = FD_TCY_unpack[24];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY24 : %d\n", rFaceNR->SNR_FD_TCY24);

    rFaceNR->SNR_FD_TCY25 = FD_TCY_unpack[25];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY25 : %d\n", rFaceNR->SNR_FD_TCY25);

    rFaceNR->SNR_FD_TCY26 = FD_TCY_unpack[26];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY26 : %d\n", rFaceNR->SNR_FD_TCY26);

    rFaceNR->SNR_FD_TCY27 = FD_TCY_unpack[27];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY27 : %d\n", rFaceNR->SNR_FD_TCY27);

    rFaceNR->SNR_FD_TCY28 = FD_TCY_unpack[28];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY28 : %d\n", rFaceNR->SNR_FD_TCY28);

    rFaceNR->SNR_FD_TCY29 = FD_TCY_unpack[29];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY29 : %d\n", rFaceNR->SNR_FD_TCY29);

    rFaceNR->SNR_FD_TCY30 = FD_TCY_unpack[30];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY30 : %d\n", rFaceNR->SNR_FD_TCY30);

    rFaceNR->SNR_FD_TCY31 = FD_TCY_unpack[31];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY31 : %d\n", rFaceNR->SNR_FD_TCY31);

    rFaceNR->SNR_FD_TCY32 = FD_TCY_unpack[32];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY32 : %d\n", rFaceNR->SNR_FD_TCY32);

    rFaceNR->SNR_FD_TCY33 = FD_TCY_unpack[33];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY33 : %d\n", rFaceNR->SNR_FD_TCY33);

    rFaceNR->SNR_FD_TCY34 = FD_TCY_unpack[34];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY34 : %d\n", rFaceNR->SNR_FD_TCY34);

    rFaceNR->SNR_FD_TCY35 = FD_TCY_unpack[35];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY35 : %d\n", rFaceNR->SNR_FD_TCY35);

    rFaceNR->SNR_FD_TCY36 = FD_TCY_unpack[36];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY36 : %d\n", rFaceNR->SNR_FD_TCY36);

    rFaceNR->SNR_FD_TCY37 = FD_TCY_unpack[37];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY37 : %d\n", rFaceNR->SNR_FD_TCY37);

    rFaceNR->SNR_FD_TCY38 = FD_TCY_unpack[38];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY38 : %d\n", rFaceNR->SNR_FD_TCY38);

    rFaceNR->SNR_FD_TCY39 = FD_TCY_unpack[39];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY39 : %d\n", rFaceNR->SNR_FD_TCY39);

    rFaceNR->SNR_FD_TCY40 = FD_TCY_unpack[40];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY40 : %d\n", rFaceNR->SNR_FD_TCY40);

    rFaceNR->SNR_FD_TCY41 = FD_TCY_unpack[41];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY41 : %d\n", rFaceNR->SNR_FD_TCY41);

    rFaceNR->SNR_FD_TCY42 = FD_TCY_unpack[42];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY42 : %d\n", rFaceNR->SNR_FD_TCY42);

    rFaceNR->SNR_FD_TCY43 = FD_TCY_unpack[43];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY43 : %d\n", rFaceNR->SNR_FD_TCY43);

    rFaceNR->SNR_FD_TCY44 = FD_TCY_unpack[44];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY44 : %d\n", rFaceNR->SNR_FD_TCY44);

    rFaceNR->SNR_FD_TCY45 = FD_TCY_unpack[45];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY45 : %d\n", rFaceNR->SNR_FD_TCY45);

    rFaceNR->SNR_FD_TCY46 = FD_TCY_unpack[46];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY46 : %d\n", rFaceNR->SNR_FD_TCY46);

    rFaceNR->SNR_FD_TCY47 = FD_TCY_unpack[47];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY47 : %d\n", rFaceNR->SNR_FD_TCY47);

    rFaceNR->SNR_FD_TCY48 = FD_TCY_unpack[48];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY48 : %d\n", rFaceNR->SNR_FD_TCY48);

    rFaceNR->SNR_FD_TCY49 = FD_TCY_unpack[49];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY49 : %d\n", rFaceNR->SNR_FD_TCY49);

    rFaceNR->SNR_FD_TCY50 = FD_TCY_unpack[50];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY50 : %d\n", rFaceNR->SNR_FD_TCY50);

    rFaceNR->SNR_FD_TCY51 = FD_TCY_unpack[51];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY51 : %d\n", rFaceNR->SNR_FD_TCY51);

    rFaceNR->SNR_FD_TCY52 = FD_TCY_unpack[52];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY52 : %d\n", rFaceNR->SNR_FD_TCY52);

    rFaceNR->SNR_FD_TCY53 = FD_TCY_unpack[53];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY53 : %d\n", rFaceNR->SNR_FD_TCY53);

    rFaceNR->SNR_FD_TCY54 = FD_TCY_unpack[54];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY54 : %d\n", rFaceNR->SNR_FD_TCY54);

    rFaceNR->SNR_FD_TCY55 = FD_TCY_unpack[55];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY55 : %d\n", rFaceNR->SNR_FD_TCY55);

    rFaceNR->SNR_FD_TCY56 = FD_TCY_unpack[56];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY56 : %d\n", rFaceNR->SNR_FD_TCY56);

    rFaceNR->SNR_FD_TCY57 = FD_TCY_unpack[57];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY57 : %d\n", rFaceNR->SNR_FD_TCY57);

    rFaceNR->SNR_FD_TCY58 = FD_TCY_unpack[58];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY58 : %d\n", rFaceNR->SNR_FD_TCY58);

    rFaceNR->SNR_FD_TCY59 = FD_TCY_unpack[59];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY59 : %d\n", rFaceNR->SNR_FD_TCY59);

    rFaceNR->SNR_FD_TCY60 = FD_TCY_unpack[60];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY60 : %d\n", rFaceNR->SNR_FD_TCY60);

    rFaceNR->SNR_FD_TCY61 = FD_TCY_unpack[61];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY61 : %d\n", rFaceNR->SNR_FD_TCY61);

    rFaceNR->SNR_FD_TCY62 = FD_TCY_unpack[62];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY62 : %d\n", rFaceNR->SNR_FD_TCY62);

    rFaceNR->SNR_FD_TCY63 = FD_TCY_unpack[63];
    FaceNR_LOG_IF(bFaceMapDebug, "SNR_FD_TCY63 : %d\n", rFaceNR->SNR_FD_TCY63);

    rFaceNR->SW_SNR_FD_TCY_U = U_Ratio;
    FaceNR_LOG_IF(bFaceMapDebug, "U_Ratio : %d\n", rFaceNR->SW_SNR_FD_TCY_U);

    rFaceNR->SW_SNR_FD_TCY_V = V_Ratio;
    FaceNR_LOG_IF(bFaceMapDebug, "V_Ratio : %d\n", rFaceNR->SW_SNR_FD_TCY_V);
  }

  for (int i = 0; i < fd_color_num; i++) {
    FaceNR_LOG_IF(bFaceMapDebug, "[%s()] FD_Ori_YUV[%d]: %d, %d, %d, %d, %d\n",
                  __FUNCTION__, i, rFdInfoOut.YUVsts[i][0],
                  rFdInfoOut.YUVsts[i][1], rFdInfoOut.YUVsts[i][2],
                  rFdInfoOut.YUVsts[i][3], rFdInfoOut.YUVsts[i][4]);
  }

  for (int face_idx = 0; face_idx < fd_color_num; face_idx++) {
    MINT16 dst_y = rFdInfoOut.YUVsts[face_idx][0];
    MINT16 dst_u = rFdInfoOut.YUVsts[face_idx][1];
    MINT16 dst_v = rFdInfoOut.YUVsts[face_idx][2];
    // protection for cross-border
    if (dst_y == 0) {
      rFdInfoOut.YUVsts[face_idx][0] = 0;
      int temp_u = (static_cast<int>(dst_u / U_Ratio)) << 4;
      int temp_v = (static_cast<int>(dst_v / V_Ratio)) << 4;
      rFdInfoOut.YUVsts[face_idx][1] = CLIP(temp_u, 0, 255);
      rFdInfoOut.YUVsts[face_idx][2] = CLIP(temp_v, 0, 255);
      break;
    }
    // not zero
    MINT16 y_10bit = dst_y << 2;
    y_pos = dst_y >> 2;

    if (FD_TCY_unpack[y_pos] > y_10bit && FD_TCY_unpack[0] <= y_10bit) {
      for (int i = 1; i < y_pos; i++) {
        if (FD_TCY_unpack[y_pos - i] <= y_10bit) {
          Y_LO = FD_TCY_unpack[y_pos - i];
          y_idx = y_pos - i;
          break;
        }
      }
      Y_UP = FD_TCY_unpack[y_idx+1];
      Y_LO_linear = y_idx << 2;
      Y_UP_linear = (y_idx+1) << 2;
      dist_a = Y_UP - y_10bit;
      dist_b = y_10bit - Y_LO;
      dist = Y_UP - Y_LO;
      dst_y = Y_LO_linear * dist_a / dist + Y_UP_linear * dist_b / dist;
    } else if (FD_TCY_unpack[y_pos] < y_10bit && FD_TCY_unpack[63] >= y_10bit) {
      for (int i = 1; i < 64-y_pos; i++) {
        if (FD_TCY_unpack[y_pos + i] >= y_10bit) {
          Y_UP = FD_TCY_unpack[y_pos + i];
          y_idx = y_pos + i;
          break;
        }
      }
      Y_LO = FD_TCY_unpack[y_idx -1];
      Y_UP_linear = y_idx << 2;
      Y_LO_linear = (y_idx-1)<< 2;
      dist_a = Y_UP - y_10bit;
      dist_b = y_10bit - Y_LO;
      dist = Y_UP - Y_LO;
      dst_y = Y_LO_linear * dist_a / dist + Y_UP_linear * dist_b / dist;
    }

    rFdInfoOut.YUVsts[face_idx][0] = CLIP(dst_y, 0, 255);
    int temp_u = (static_cast<int>(dst_u / U_Ratio)) << 4;
    int temp_v = (static_cast<int>(dst_v / V_Ratio)) << 4;
    rFdInfoOut.YUVsts[face_idx][1] = CLIP(temp_u, 0, 255);
    rFdInfoOut.YUVsts[face_idx][2] = CLIP(temp_v, 0, 255);
  }
  for (int i = 0; i < fd_color_num; i++) {
    FaceNR_LOG_IF(bFaceMapDebug, "[%s()] FD_AFT_YUV[%d]: %d, %d, %d, %d, %d\n",
                  __FUNCTION__, i, rFdInfoOut.YUVsts[i][0],
                  rFdInfoOut.YUVsts[i][1], rFdInfoOut.YUVsts[i][2],
                  rFdInfoOut.YUVsts[i][3], rFdInfoOut.YUVsts[i][4]);
  }
}

MVOID SNR_FD_ALPHA_MAP(SNR_FD_Info_T const& rFdInfo,
                       mtk::isphal::v1_0::IspBlockControl const& ctrl,
                       isp_fwsnr_Param& rFD_SNR,
                       MUINT8 alphamap[APLHA_MAP_SIZE],  // in & out
                       ISP_NVRAM_SNR_SKIN_T& rsnr_skin,
                       MUINT32 snri_x_size,
                       MUINT32 snri_y_size) {
  MBOOL bFaceMapDebug = MFALSE;
  getPropInt("vendor.debug.FaceAlphamap.enable", &bFaceMapDebug, 0);
  MBOOL bEyeMapDebug = MFALSE;
  getPropInt("vendor.debug.bEyeMapDebug.enable", &bEyeMapDebug, 1);
  MBOOL bFaceAutoTestDebug = MFALSE;
  getPropInt("vendor.autotesttool.enable", &bFaceAutoTestDebug, 1);

  if (rFD_SNR.SNR_FD_MAP_EN == 0) {
    return;
  }

  int MapWidth;
  int MapHeight;
  MINT32 rrz_in_w = ctrl.base_imgsys->rCropRzInfo.imgsys_in_size.width();
  MINT32 rrz_in_h = ctrl.base_imgsys->rCropRzInfo.imgsys_in_size.height();
  FaceNR_LOG_IF(bFaceMapDebug, "[%s()] rrz_in_w: %d, rrz_in_h = %d\n",
                __FUNCTION__, rrz_in_w, rrz_in_h);
  FaceNR_LOG_IF(bFaceMapDebug,
                "[%s()] MAP_MAX_GAIN: %d, MAP_F_GAIN = %d, MAP_M_GAIN = %d\n",
                __FUNCTION__, rFD_SNR.SNR_FD_MAP_MAX_GAIN,
                rFD_SNR.SNR_FD_MAP_F_GAIN, rFD_SNR.SNR_FD_MAP_M_GAIN);
  FaceNR_LOG_IF(bFaceMapDebug,
                "[%s()] MAP_W_R: %d, MAP_H_R = %d, MAP_DOWN = %d\n",
                __FUNCTION__, rFD_SNR.SNR_FD_MAP_W_R, rFD_SNR.SNR_FD_MAP_H_R,
                rFD_SNR.SNR_FD_MAP_DOWN);
  FaceNR_LOG_IF(bFaceMapDebug,
                "[%s()] MAP_Y_RANGE: %d, MAP_U_RANGE = %d, MAP_V_RANGE = %d\n",
                __FUNCTION__, rFD_SNR.SNR_FD_MAP_Y_RANGE,
                rFD_SNR.SNR_FD_MAP_U_RANGE, rFD_SNR.SNR_FD_MAP_V_RANGE);
  FaceNR_LOG_IF(bFaceMapDebug,
                "[%s()] MAP_EYES_EN: %d, EYES_SIZE_R = %d, EYES_CV_TH0 = %d, "
                "EYES_CV_TH1 = %d\n",
                __FUNCTION__, rFD_SNR.SNR_FD_MAP_EYES_EN,
                rFD_SNR.SNR_FD_MAP_EYES_SIZE_R, rFD_SNR.SNR_FD_MAP_EYES_CV_TH0,
                rFD_SNR.SNR_FD_MAP_EYES_CV_TH1);
  FaceNR_LOG_IF(
      bFaceMapDebug,
      "[%s()] MAP_SIZE_TH0: %d, MAP_SIZE_TH1 = %d, MAP_SIZE_GAIN1 = %d\n",
      __FUNCTION__, rFD_SNR.SNR_FD_MAP_SIZE_TH0, rFD_SNR.SNR_FD_MAP_SIZE_TH1,
      rFD_SNR.SNR_FD_MAP_SIZE_GAIN1);
  FaceNR_LOG_IF(bFaceMapDebug, "[%s()] GENDER_BAL_EN: %d, MAP_U_GAIN = %d\n",
                __FUNCTION__, rFD_SNR.SNR_FD_MAP_GENDER_BAL_EN,
                rFD_SNR.SNR_FD_MAP_U_GAIN);
  FaceNR_LOG_IF(
      bFaceMapDebug, "[%s()] FaceNum: %d, GenderNum = %d, LandmarkNum = %d\n",
      __FUNCTION__, rFdInfo.FaceNum, rFdInfo.GenderNum, rFdInfo.LandmarkNum);
  for (int i = 0; i < rFdInfo.FaceNum; i++) {
    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] faceIdx : %d, Ymean: %d, Umean: %d, Vmean: %d, Y5: "
                  "%d, Gender: %d\n",
                  __FUNCTION__, i, rFdInfo.YUVsts[i][0], rFdInfo.YUVsts[i][1],
                  rFdInfo.YUVsts[i][2], rFdInfo.YUVsts[i][3],
                  rFdInfo.fld_GenderLabel[i]);
    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] faceIdx : %d, Rec_x0: %d, Rec_y0: %d, Rec_x1: %d, "
                  "Rec_y1: %d, rip: %d\n",
                  __FUNCTION__, i, rFdInfo.rect[i][0], rFdInfo.rect[i][1],
                  rFdInfo.rect[i][2], rFdInfo.rect[i][3], rFdInfo.fld_rip[i]);
    FaceNR_LOG_IF(bFaceAutoTestDebug,
                  "[CAT][ISP_FaceIQ] rrz_in_w:%d rrz_in_h:%d Rec_x0:%d "
                  "Rec_y0:%d Rec_x1:%d Rec_y1:%d\n",
                  rrz_in_w, rrz_in_h, rFdInfo.rect[i][0], rFdInfo.rect[i][1],
                  rFdInfo.rect[i][2], rFdInfo.rect[i][3]);
    if (i < rFdInfo.LandmarkNum) {
      FaceNR_LOG_IF(bFaceMapDebug,
                    "[%s()] faceIdx : %d, Leye_x0: %d, Leye_y0: %d, Leye_x1: "
                    "%d, Leye_y1: %d\n",
                    __FUNCTION__, i, rFdInfo.Face_Leye[i][0],
                    rFdInfo.Face_Leye[i][1], rFdInfo.Face_Leye[i][2],
                    rFdInfo.Face_Leye[i][3]);
      FaceNR_LOG_IF(bFaceMapDebug,
                    "[%s()] faceIdx : %d, Reye_x0: %d, Reye_y0: %d, Reye_x1: "
                    "%d, Reye_y1: %d\n",
                    __FUNCTION__, i, rFdInfo.Face_Reye[i][0],
                    rFdInfo.Face_Reye[i][1], rFdInfo.Face_Reye[i][2],
                    rFdInfo.Face_Reye[i][3]);
    }
  }

  if (rrz_in_h >= rrz_in_w) {
    MapHeight = snri_x_size;
    MapWidth = snri_y_size;
  } else {
    MapWidth = snri_x_size;
    MapHeight = snri_y_size;
  }

  if (alphamap == NULL || MapWidth == 0 || MapHeight == 0) {
    FaceNR_LOG_IF(bFaceMapDebug, "[%s()] MapWidth: %d, MapHeight = %d\n",
                  __FUNCTION__, MapHeight, MapWidth);
    return;
  }

  // unsigned char *p_face_map = alphamap;
  const int map_width = MapWidth;
  const int map_height = MapHeight;

  FaceNR_LOG_IF(bFaceMapDebug, "[%s()] map_width: %d, map_height = %d\n",
                __FUNCTION__, map_width, map_height);

  // char *p_face_map = (char *) alphamap->getBufVA(0);
  // MUINT8 *p_face_map = (int *) alphamap->getBufVA(0);;
  /*
  if (rrz_in_w == 0 || rrz_in_h == 0 ||
      rrz_out_w == 0 || rrz_out_h == 0 )
  {
      memset(p_face_map, 0, map_width * map_height * sizeof(unsigned char));
      return;
  }
  */
  // Reset all output
  memset(alphamap, 0, map_width * map_height * sizeof(unsigned char));

  rsnr_skin.skin_con.bits.SNR_SKIN_GAIN_LO = 16;
  rsnr_skin.skin_con.bits.SNR_SKIN_GAIN_HI = 16;

  rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THH = 255;
  rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THL = 255;
  rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THSL = 255;
  rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THH = 255;
  rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THL = 255;
  rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THSL = 255;
  rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THH = 255;
  rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THL = 255;
  rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THSL = 255;
  rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THH = 255;
  rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THL = 255;
  rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THSL = 255;
  rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THH = 255;
  rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THL = 255;
  rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THSL = 255;
  rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THH = 255;
  rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THL = 255;
  rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THSL = 255;
  rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THH = 255;
  rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THL = 255;
  rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THSL = 255;
  rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THH = 255;
  rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THL = 255;
  rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THSL = 255;
  rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THL = 255;
  rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THH = 255;
  rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THSL = 255;

  // Return if no face
  if (rFdInfo.FaceNum == 0 || 16 == rFD_SNR.SNR_FD_MAP_MAX_GAIN) {
    return;
  }

  // const int in_width = rrz_out_w;
  // const int in_height = rrz_out_h;

  int face_max_anchor, face_m_value, face_f_value, face_u_value;
  int face_m_nr_tmp, face_f_nr_tmp, face_u_nr_tmp;
  if (rFD_SNR.SNR_FD_MAP_M_GAIN > 16 || rFD_SNR.SNR_FD_MAP_F_GAIN > 16) {
    int face_m_nr_str, face_f_nr_str, face_u_nr_str;
    face_max_anchor = CLIP(rFD_SNR.SNR_FD_MAP_MAX_GAIN, 16, 64);
    face_m_nr_str = CLIP(rFD_SNR.SNR_FD_MAP_M_GAIN, 16, 64);
    face_f_nr_str = CLIP(rFD_SNR.SNR_FD_MAP_F_GAIN, 16, 64);
    face_u_nr_str =
        CLIP(rFD_SNR.SNR_FD_MAP_U_GAIN, MIN(face_m_nr_str, face_f_nr_str),
             MAX(face_m_nr_str, face_f_nr_str));
    face_m_nr_tmp = 256 * (face_m_nr_str - 16);
    face_f_nr_tmp = 256 * (face_f_nr_str - 16);
    face_u_nr_tmp = 256 * (face_u_nr_str - 16);
    face_m_value =
        (face_max_anchor > 16) ? (face_m_nr_tmp / (face_max_anchor - 16)) : 255;
    face_f_value =
        (face_max_anchor > 16) ? (face_f_nr_tmp / (face_max_anchor - 16)) : 255;
    face_u_value =
        (face_max_anchor > 16) ? (face_m_value / (face_max_anchor - 16)) : 255;
  } else {
    int face_m_nr_str, face_f_nr_str, face_u_nr_str;
    face_max_anchor = 0;
    face_m_nr_str = rFD_SNR.SNR_FD_MAP_M_GAIN;
    face_f_nr_str = rFD_SNR.SNR_FD_MAP_F_GAIN;
    face_u_nr_str =
        CLIP(rFD_SNR.SNR_FD_MAP_U_GAIN, MIN(face_m_nr_str, face_f_nr_str),
             MAX(face_m_nr_str, face_f_nr_str));
    face_m_nr_tmp = 256 * (face_m_nr_str - 16);
    face_f_nr_tmp = 256 * (face_f_nr_str - 16);
    face_u_nr_tmp = 256 * (face_u_nr_str - 16);
    face_m_value = face_m_nr_tmp / (face_max_anchor - 16);
    face_f_value = face_f_nr_tmp / (face_max_anchor - 16);
    face_u_value = face_u_nr_tmp / (face_max_anchor - 16);
  }

  face_m_value = CLIP(face_m_value, 0, 255);
  face_f_value = CLIP(face_f_value, 0, 255);

  // Set both gender strength to unknown when max gender detection is less than
  // face number
  if (rFD_SNR.SNR_FD_MAP_GENDER_BAL_EN && rFdInfo.FaceNum > rFdInfo.GenderNum) {
    face_m_value = face_u_value;
    face_f_value = face_u_value;
  }

  rsnr_skin.skin_con.bits.SNR_SKIN_GAIN_LO = 16;
  rsnr_skin.skin_con.bits.SNR_SKIN_GAIN_HI = face_max_anchor;

  FaceNR_LOG_IF(bFaceMapDebug,
                "[%s()] SNR_SKIN_GAIN_LO: %d, SNR_SKIN_GAIN_HI = %d\n",
                __FUNCTION__, rsnr_skin.skin_con.bits.SNR_SKIN_GAIN_LO,
                rsnr_skin.skin_con.bits.SNR_SKIN_GAIN_HI);
  FaceNR_LOG_IF(
      bFaceMapDebug,
      "[%s()] face_m_value: %d, face_f_value = %d, face_U_value: %d\n",
      __FUNCTION__, face_m_value, face_f_value, face_u_value);

  for (int face_idx = 0; face_idx < rFdInfo.FaceNum; face_idx++) {
    // Get moving face direction by capture orientation
    // Face RIP : rotation in plane 0~ 11
    int face_ratio_w = 16;
    int face_ratio_h = 16;
    int face_ratio_shift_x = 0;
    int face_ratio_shift_y = 0;
    if (11 == rFdInfo.fld_rip[face_idx] || 0 == rFdInfo.fld_rip[face_idx] ||
        1 == rFdInfo.fld_rip[face_idx]) {
      face_ratio_w = rFD_SNR.SNR_FD_MAP_W_R;
      face_ratio_h = rFD_SNR.SNR_FD_MAP_H_R;
      face_ratio_shift_x = 0;
      face_ratio_shift_y = rFD_SNR.SNR_FD_MAP_DOWN;
    } else if (2 == rFdInfo.fld_rip[face_idx] ||
               3 == rFdInfo.fld_rip[face_idx] ||
               4 == rFdInfo.fld_rip[face_idx]) {
      face_ratio_w = rFD_SNR.SNR_FD_MAP_H_R;
      face_ratio_h = rFD_SNR.SNR_FD_MAP_W_R;
      face_ratio_shift_x = -rFD_SNR.SNR_FD_MAP_DOWN;
      face_ratio_shift_y = 0;
    } else if (5 == rFdInfo.fld_rip[face_idx] ||
               6 == rFdInfo.fld_rip[face_idx] ||
               7 == rFdInfo.fld_rip[face_idx]) {
      face_ratio_w = rFD_SNR.SNR_FD_MAP_W_R;
      face_ratio_h = rFD_SNR.SNR_FD_MAP_H_R;
      face_ratio_shift_x = 0;
      face_ratio_shift_y = -rFD_SNR.SNR_FD_MAP_DOWN;
    } else if (8 == rFdInfo.fld_rip[face_idx] ||
               9 == rFdInfo.fld_rip[face_idx] ||
               10 == rFdInfo.fld_rip[face_idx]) {
      face_ratio_w = rFD_SNR.SNR_FD_MAP_H_R;
      face_ratio_h = rFD_SNR.SNR_FD_MAP_W_R;
      face_ratio_shift_x = rFD_SNR.SNR_FD_MAP_DOWN;
      face_ratio_shift_y = 0;
    }

    FaceRect rect;
    rect.x = rFdInfo.rect[face_idx][0];
    rect.y = rFdInfo.rect[face_idx][1];
    rect.w = MAX(rFdInfo.rect[face_idx][2] - rFdInfo.rect[face_idx][0],
                 0);  // face width
    rect.h = MAX(rFdInfo.rect[face_idx][3] - rFdInfo.rect[face_idx][1],
                 0);  // face height
    float rect_size_tmp = static_cast<float>(rect.w * rect.h);
    int rect_size = static_cast<int>(sqrtf(rect_size_tmp) + 0.5f);  // face area
    int face_size_gain0 = 16;
    int face_size_gain1 = rFD_SNR.SNR_FD_MAP_SIZE_GAIN1;
    int face_size_gain = face_size_gain0;
    int face_size_th0 = MAX(rFD_SNR.SNR_FD_MAP_SIZE_TH0, 1);  // 300
    int face_size_th1 = (rFD_SNR.SNR_FD_MAP_SIZE_TH1 < (face_size_th0 - 1))?
                rFD_SNR.SNR_FD_MAP_SIZE_TH1:(face_size_th0 - 1);
    // because rFD_SNR.SNR_FD_MAP_SIZE_TH1 is unsigned
    // CLIP(rFD_SNR.SNR_FD_MAP_SIZE_TH1, 0, face_size_th0 - 1);  // 200

    // base on face size to set the gain
    if (rect_size < face_size_th1) {
      face_size_gain = face_size_gain1;
    } else if (rect_size < face_size_th0) {
      face_size_gain = (face_size_gain0 * (rect_size - face_size_th1) +
                        face_size_gain1 * (face_size_th0 - rect_size)) /
                       (face_size_th0 - face_size_th1);
    } else {
      face_size_gain = face_size_gain0;
    }

    FaceNR_LOG_IF(bFaceMapDebug, "[%s()] face_size_gain: %d\n", __FUNCTION__,
                  face_size_gain);

    int rect_x0 = rect.x;
    int rect_x1 = rect.x + rect.w;
    int rect_y0 = rect.y;
    int rect_y1 = rect.y + rect.h;

    FaceNR_LOG_IF(
        bFaceMapDebug,
        "[%s()] rect_x0: %d, rect_x1: %d, rect_y0 = %d, rect_y1 = %d\n",
        __FUNCTION__, rect_x0, rect_x1, rect_y0, rect_y1);

    // rect_x0 = (int)((float)rect_x0 * map_width / rrz_in_w + 0.5f);  // face
    // rect on the map rect_x1 = (int)((float)rect_x1 * map_width / rrz_in_w +
    // 0.5f); rect_y0 = (int)((float)rect_y0 * map_height / rrz_in_h + 0.5f);
    // rect_y1 = (int)((float)rect_y1 * map_height / rrz_in_h + 0.5f);

    rect_x0 = rect_x0 * map_width / rrz_in_w;  // face rect on the map
    rect_x1 = rect_x1 * map_width / rrz_in_w;
    rect_y0 = rect_y0 * map_height / rrz_in_h;
    rect_y1 = rect_y1 * map_height / rrz_in_h;

    FaceNR_LOG_IF(
        bFaceMapDebug,
        "[%s()] Map rect_x0: %d, rect_x1: %d, rect_y0 = %d, rect_y1 = %d\n",
        __FUNCTION__, rect_x0, rect_x1, rect_y0, rect_y1);

    if (rect_x0 >= rect_x1 || rect_y0 >= rect_y1)
      continue;

    int gender = rFdInfo.fld_GenderLabel[face_idx];
    int face_value = 0;
    if (1 == gender) {
      face_value = face_m_value;
    } else if (2 == gender) {
      face_value = face_f_value;
    } else {
      face_value = face_u_value;
    }

    face_value = face_value * face_size_gain / 16;

    int rect_cx = (rect_x0 + rect_x1 + 1) >> 1;  // face center point
    int rect_cy = (rect_y0 + rect_y1 + 1) >> 1;
    int rect_rx = rect_cx - rect_x0;  // face map radius
    int rect_ry = rect_cy - rect_y0;
    // refine the center for the neck
    rect_cx = CLIP(rect_cx + static_cast<int>(rect_rx *
        (face_ratio_shift_x / 16.f)), rect_x0, rect_x1);
    rect_cy = CLIP(rect_cy + static_cast<int>(rect_ry *
        (face_ratio_shift_y / 16.f)), rect_y0, rect_y1);

    rect_rx = rect_rx * face_ratio_w / 16;
    rect_ry = rect_ry * face_ratio_h / 16;

    int rect_rx2 = rect_rx * rect_rx;
    int rect_ry2 = rect_ry * rect_ry;
    uint64_t rect_th = static_cast<uint64_t>(2 * rect_rx2) *
        static_cast<uint64_t>(rect_ry2);
    FaceNR_LOG_IF(
        bFaceMapDebug,
        "[%s()] face_idx: %d, rect_rx2: %d, rect_ry2 = %d, rect_th = %llu\n",
        __FUNCTION__, face_idx, rect_rx2, rect_ry2, rect_th);

    if (rect_th <= 0)
      continue;

    // int cv_th0 = CLIP(rFD_SNR.SNR_FD_MAP_EYES_CV_TH0, 0, 99); Coverity
    int cv_th0 = (rFD_SNR.SNR_FD_MAP_EYES_CV_TH0 > 99)?
        99 :　rFD_SNR.SNR_FD_MAP_EYES_CV_TH0;  //  20
    int cv_th1 = CLIP(rFD_SNR.SNR_FD_MAP_EYES_CV_TH1, cv_th0 + 1, 100);  // 40
    int face_cv = rFdInfo.Landmark_CV[face_idx];  // score of face
    int eye_protect_str = 256;
    if (face_cv < cv_th0) {
      eye_protect_str = 0;
    } else if (face_cv < cv_th1) {
      eye_protect_str =
          256 * (rFdInfo.Landmark_CV[face_idx] - cv_th0) / (cv_th1 - cv_th0);
    }

    int eyes_en = rFD_SNR.SNR_FD_MAP_EYES_EN;
    float map_width_ratio = static_cast<float>(map_width) /
        static_cast<float>(rrz_in_w);
    // eyes rec on face map
    float eye_l_x0 = static_cast<float>(rFdInfo.Face_Leye[face_idx][0] *
                                        map_width_ratio);
    float eye_l_y0 = static_cast<float>(rFdInfo.Face_Leye[face_idx][1] *
                                        map_width_ratio);
    float eye_l_x1 = static_cast<float>(rFdInfo.Face_Leye[face_idx][2] *
                                        map_width_ratio);
    float eye_l_y1 = static_cast<float>(rFdInfo.Face_Leye[face_idx][3] *
                                        map_width_ratio);
    float eye_r_x0 = static_cast<float>(rFdInfo.Face_Reye[face_idx][0] *
                                        map_width_ratio);
    float eye_r_y0 = static_cast<float>(rFdInfo.Face_Reye[face_idx][1] *
                                        map_width_ratio);
    float eye_r_x1 = static_cast<float>(rFdInfo.Face_Reye[face_idx][2] *
                                        map_width_ratio);
    float eye_r_y1 = static_cast<float>(rFdInfo.Face_Reye[face_idx][3] *
                                        map_width_ratio);
    float eye_l_cx = (eye_l_x0 + eye_l_x1) * 0.5f;  // eye center
    float eye_l_cy = (eye_l_y0 + eye_l_y1) * 0.5f;
    float eye_r_cx = (eye_r_x0 + eye_r_x1) * 0.5f;
    float eye_r_cy = (eye_r_y0 + eye_r_y1) * 0.5f;
    float eye_l_r2 =
        sqrtf((eye_l_cx - eye_l_x0) * (eye_l_cx - eye_l_x0) +
              (eye_l_cy - eye_l_y0) * (eye_l_cy - eye_l_y0));  // eyes radius
    float eye_r_r2 = sqrtf((eye_r_cx - eye_r_x0) * (eye_r_cx - eye_r_x0) +
                           (eye_r_cy - eye_r_y0) * (eye_r_cy - eye_r_y0));
    eye_l_r2 = eye_l_r2 * (1.f + rFD_SNR.SNR_FD_MAP_EYES_SIZE_R / 16.f);
    eye_r_r2 = eye_r_r2 * (1.f + rFD_SNR.SNR_FD_MAP_EYES_SIZE_R / 16.f);

    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] face_idx: %d, eye_l_x0: %f, eye_l_y0 = %f, eye_l_x1 "
                  "= %f, eye_l_y1 = %f\n",
                  __FUNCTION__, face_idx, eye_l_x0, eye_l_y0, eye_l_x1,
                  eye_l_y1);
    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] face_idx: %d, eye_r_x0: %f, eye_r_y0 = %f, eye_r_x1 "
                  "= %f, eye_r_y1 = %f\n",
                  __FUNCTION__, face_idx, eye_r_x0, eye_r_y0, eye_r_x1,
                  eye_r_y1);
    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] face_idx: %d, eye_l_r2: %f, eye_r_r2 = %f\n",
                  __FUNCTION__, face_idx, eye_l_r2, eye_r_r2);

    int fathor_size = 2;
    int fathor_step = (face_value + fathor_size / 2) / fathor_size;
    int eye_fathor_step = fathor_step;
    // char *p_face_scan = p_face_map;
    int map_idx = 0;

    // gen face alpha map
    // for (int i = 0; i < map_height; i++) {
    // for (int j = 0; j < map_width; j++) {
    int boundary_i0 = CLIP(rect_cy - 2.5 * rect_ry - 1, 0, map_height);
    int boundary_i1 = CLIP(rect_cy + 2.5 * rect_ry + 1, 0, map_height);
    int boundary_j0 = CLIP(rect_cx - 2.5 * rect_rx - 1, 0, map_width);
    int boundary_j1 = CLIP(rect_cx + 2.5 * rect_rx + 1, 0, map_width);
    if (boundary_i0 > 0) {
      map_idx += map_width * (boundary_i0 - 1);
    }

    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] boundary_i0: %d, boundary_i1: %d, boundary_j0 = %d, "
                  "boundary_j1 = %d\n",
                  __FUNCTION__, boundary_i0, boundary_i1, boundary_j0,
                  boundary_j1);
    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] rect_th: %llu, fathor_size: %d, fathor_step = %d, "
                  "face_value = %d, eye_protect_str = %d \n",
                  __FUNCTION__, rect_th, fathor_size, fathor_step, face_value,
                  eye_protect_str);

    for (int i = boundary_i0; i < boundary_i1; i++) {
      for (int j = boundary_j0; j < boundary_j1; j++) {
        int dy = (i - rect_cy);
        int dx = (j - rect_cx);

        uint64_t dist = (static_cast<uint64_t>(rect_ry2)) * dx * dx +
                        (static_cast<uint64_t>(rect_rx2)) * dy *
                            dy;  // the dist between pixel and center

        uint64_t prob = 0;
        if (dist < rect_th) {
          prob = face_value;
        } else {
          // prob = CLIP(face_value - (dist - rect_th) * fathor_step / rect_th,
          // 0,255);
          uint64_t diff = (dist - rect_th) * fathor_step / rect_th;
          if (face_value > diff)
            prob = face_value - diff;
          else
            prob = 0;
          /*FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] face_value: %d, prob: %d, dist: %llu, rect_th = %llu,
             diff = % llu, fathor_step "
                  "= %d, fathor_size = %d\n",
                  __FUNCTION__, face_value, prob, dist, rect_th, diff,
             fathor_step, fathor_size);*/
        }

        // eyes_en = bEyeMapDebug;
        if ((face_idx < rFdInfo.LandmarkNum) && eyes_en && (prob > 0) &&
            (eye_protect_str > 0)) {
          int new_prob = prob;
          int dy_eye_l = (i - eye_l_cy);
          int dx_eye_l = (j - eye_l_cx);
          float dis_eye_l = sqrtf(dy_eye_l * dy_eye_l + dx_eye_l * dx_eye_l);

          if (dis_eye_l <= eye_l_r2) {
            int prob_eye = static_cast<int>(
                (eye_l_r2 - dis_eye_l) * eye_fathor_step + 0.5f);
            new_prob = MAX(new_prob - prob_eye, 0);
          }

          int dy_eye_r = (i - eye_r_cy);
          int dx_eye_r = (j - eye_r_cx);
          float dis_eye_r = sqrtf(dy_eye_r * dy_eye_r + dx_eye_r * dx_eye_r);

          if (dis_eye_r <= eye_r_r2) {
            int prob_eye = static_cast<int>(
                (eye_r_r2 - dis_eye_r) * eye_fathor_step + 0.5f);
            new_prob = MAX(new_prob - prob_eye, 0);
          }

          prob = (new_prob * eye_protect_str + prob * (256 - eye_protect_str) +
                  128) >> 8;
        }
        // p_face_scan[j] = (char)MAX(prob, p_face_scan[j]);
        if (prob > alphamap[map_idx + j])
          alphamap[map_idx + j] = prob;
      }
      map_idx += map_width;
      // p_face_scan += map_width;
    }

    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] @@**** 0516 version ****@@\n",
                  __FUNCTION__);
    FaceNR_LOG_IF(bFaceMapDebug,
                  "[%s()] @@****rFD_SNR.SNR_FD_MAP_Y_RANGE: %d ****@@\n",
                  __FUNCTION__, rFD_SNR.SNR_FD_MAP_Y_RANGE);

    if (face_idx < 3) {
      int face_y = rFdInfo.YUVsts[face_idx][0];
      int face_u = rFdInfo.YUVsts[face_idx][1];
      int face_v = rFdInfo.YUVsts[face_idx][2];

      int color_range_y = rFD_SNR.SNR_FD_MAP_Y_RANGE;
      const int color_range_u = rFD_SNR.SNR_FD_MAP_U_RANGE;
      const int color_range_v = rFD_SNR.SNR_FD_MAP_V_RANGE;
      int color_range_y_stats =
          8 * (rFdInfo.YUVsts[face_idx][0] - rFdInfo.YUVsts[face_idx][3]) / 10;
      color_range_y = MAX(color_range_y_stats, color_range_y);

      int y_thh = face_y + (color_range_y / 2);
      int y_thl = face_y - (color_range_y / 2);
      int y_thsl = (color_range_y > 0) ? static_cast<int>
        (256.0 * static_cast<float>(64.0 / color_range_y) + 0.5f) : 64;
      y_thh = CLIP(y_thh, 0, 255);
      y_thl = CLIP(y_thl, 0, 255);
      y_thsl = CLIP(y_thsl, 0, 128);

      int u_thh = face_u + (color_range_u / 2);
      int u_thl = face_u - (color_range_u / 2);
      int u_thsl = (color_range_u > 0) ? static_cast<int>
        (256.0 * static_cast<float>(64.0 / color_range_u) + 0.5f) : 64;
      u_thh = CLIP(u_thh, 0, 255);
      u_thl = CLIP(u_thl, 0, 255);
      u_thsl = CLIP(u_thsl, 0, 128);

      int v_thh = face_v + (color_range_v / 2);
      int v_thl = face_v - (color_range_v / 2);
      int v_thsl = (color_range_v > 0) ? static_cast<int>
        (256.0 * static_cast<float>(64.0 / color_range_v) + 0.5f) : 64;
      v_thh = CLIP(v_thh, 0, 255);
      v_thl = CLIP(v_thl, 0, 255);
      v_thsl = CLIP(v_thsl, 0, 128);

      if (0 == face_idx) {
        rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THH = y_thh;
        rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THL = y_thl;
        rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THSL = y_thsl;
        rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THH = u_thh;
        rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THL = u_thl;
        rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THSL = u_thsl;
        rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THH = v_thh;
        rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THL = v_thl;
        rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THSL = v_thsl;
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_Y_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_Y_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_Y_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_y.bits.SNR_SKIN1_Y_THSL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_U_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_U_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_U_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_u.bits.SNR_SKIN1_U_THSL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_V_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_V_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN1_V_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin1_v.bits.SNR_SKIN1_V_THSL);
      } else if (1 == face_idx) {
        rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THH = y_thh;
        rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THL = y_thl;
        rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THSL = y_thsl;
        rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THH = u_thh;
        rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THL = u_thl;
        rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THSL = u_thsl;
        rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THH = v_thh;
        rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THL = v_thl;
        rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THSL = v_thsl;
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_Y_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_Y_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_Y_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_y.bits.SNR_SKIN2_Y_THSL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_U_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_U_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_U_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_u.bits.SNR_SKIN2_U_THSL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_V_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_V_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN2_V_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin2_v.bits.SNR_SKIN2_V_THSL);
      } else if (2 == face_idx) {
        rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THH = y_thh;
        rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THL = y_thl;
        rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THSL = y_thsl;
        rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THH = u_thh;
        rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THL = u_thl;
        rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THSL = u_thsl;
        rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THH = v_thh;
        rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THL = v_thl;
        rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THSL = v_thsl;
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_Y_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_Y_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_Y_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_y.bits.SNR_SKIN3_Y_THSL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_U_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_U_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_U_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_u.bits.SNR_SKIN3_U_THSL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_V_THH: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THH);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_V_THL: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THL);
        FaceNR_LOG_IF(bFaceMapDebug, "[%s()] SNR_SKIN3_V_THSL: %d\n",
                      __FUNCTION__, rsnr_skin.skin3_v.bits.SNR_SKIN3_V_THSL);
      }
    }
  }
}

MVOID fwAlgoCalculate_FaceNR(mtk::isphal::v1_0::IspBlockControl const& ctrl,
             isp_fwsnr_Param& rSmoothFD_SNR,    // SW param input
             isp_snrtbl_Param& rSmoothANR_TBL,  // input & output
             ISP_NVRAM_SNR_SKIN_T& rSNR_SKIN,   // output
             MUINT32 snri_x_size,
             MUINT32 snri_y_size,
             MUINT8 snri_alpha_map[APLHA_MAP_SIZE],
             MUINT32 u4IsGmaCurveSame,
             FaceNR_EXIF_INFO* rFaceNR) {
  rSNR_SKIN.skin_con.bits.SNR_SKIN_LINK = 1;
  rSNR_SKIN.skin_con.bits.SNR_SKIN_GAIN_LO = 16;
  rSNR_SKIN.skin_con.bits.SNR_SKIN_GAIN_HI = 16;

  rSNR_SKIN.skin1_y.bits.SNR_SKIN1_Y_THH = 255;
  rSNR_SKIN.skin1_y.bits.SNR_SKIN1_Y_THL = 255;
  rSNR_SKIN.skin1_y.bits.SNR_SKIN1_Y_THSL = 255;
  rSNR_SKIN.skin1_u.bits.SNR_SKIN1_U_THH = 255;
  rSNR_SKIN.skin1_u.bits.SNR_SKIN1_U_THL = 255;
  rSNR_SKIN.skin1_u.bits.SNR_SKIN1_U_THSL = 255;
  rSNR_SKIN.skin1_v.bits.SNR_SKIN1_V_THH = 255;
  rSNR_SKIN.skin1_v.bits.SNR_SKIN1_V_THL = 255;
  rSNR_SKIN.skin1_v.bits.SNR_SKIN1_V_THSL = 255;
  rSNR_SKIN.skin2_y.bits.SNR_SKIN2_Y_THH = 255;
  rSNR_SKIN.skin2_y.bits.SNR_SKIN2_Y_THL = 255;
  rSNR_SKIN.skin2_y.bits.SNR_SKIN2_Y_THSL = 255;
  rSNR_SKIN.skin2_u.bits.SNR_SKIN2_U_THH = 255;
  rSNR_SKIN.skin2_u.bits.SNR_SKIN2_U_THL = 255;
  rSNR_SKIN.skin2_u.bits.SNR_SKIN2_U_THSL = 255;
  rSNR_SKIN.skin2_v.bits.SNR_SKIN2_V_THH = 255;
  rSNR_SKIN.skin2_v.bits.SNR_SKIN2_V_THL = 255;
  rSNR_SKIN.skin2_v.bits.SNR_SKIN2_V_THSL = 255;
  rSNR_SKIN.skin3_y.bits.SNR_SKIN3_Y_THH = 255;
  rSNR_SKIN.skin3_y.bits.SNR_SKIN3_Y_THL = 255;
  rSNR_SKIN.skin3_y.bits.SNR_SKIN3_Y_THSL = 255;
  rSNR_SKIN.skin3_u.bits.SNR_SKIN3_U_THH = 255;
  rSNR_SKIN.skin3_u.bits.SNR_SKIN3_U_THL = 255;
  rSNR_SKIN.skin3_u.bits.SNR_SKIN3_U_THSL = 255;
  rSNR_SKIN.skin3_v.bits.SNR_SKIN3_V_THL = 255;
  rSNR_SKIN.skin3_v.bits.SNR_SKIN3_V_THH = 255;
  rSNR_SKIN.skin3_v.bits.SNR_SKIN3_V_THSL = 255;

  if (ctrl.base_imgsys->rFdInfo_p2Domain.FaceNum == 0 ||
      rSmoothFD_SNR.SNR_FD_MAP_EN == 0)  {
    return;
  }
  // FW_SNR Capture Only
  if (!ctrl.base_imgsys->is_capture)
    return;

  getPropInt("vendor.debug.FaceAlphamap.enable", &bFaceMapDebug, 0);
  SNR_FD_Info_T FD_Info_local;

  MINT32 check_zero = 0;
  for (int i = 0; i < 15; i++) {
    for (int j = 0; j < 5; j++) {
      FD_Info_local.YUVsts[i][j] =
          ctrl.base_imgsys->rFdInfo_p2Domain.YUVsts[i][j];
      check_zero |= ctrl.base_imgsys->rFdInfo_p2Domain.YUVsts[i][j];
      if (j < 4) {
        FD_Info_local.rect[i][j] =
            ctrl.base_imgsys->rFdInfo_p2Domain.rect[i][j];
        FD_Info_local.Face_Leye[i][j] =
            ctrl.base_imgsys->rFdInfo_p2Domain.Face_Leye[i][j];
        FD_Info_local.Face_Reye[i][j] =
            ctrl.base_imgsys->rFdInfo_p2Domain.Face_Reye[i][j];
      }
    }
    FD_Info_local.fld_GenderLabel[i] =
        ctrl.base_imgsys->rFdInfo_p2Domain.fld_GenderLabel[i];
    FD_Info_local.fld_rip[i] = ctrl.base_imgsys->rFdInfo_p2Domain.fld_rip[i];
    FD_Info_local.Landmark_CV[i] =
        ctrl.base_imgsys->rFdInfo_p2Domain.Landmark_CV[i];
  }

  if (check_zero == 0) {
    FaceNR_LOG_IF(bFaceMapDebug, "all YUVsts is 0, do not do FaceNR");
    return;
  }
  FD_Info_local.GenderNum = ctrl.base_imgsys->rFdInfo_p2Domain.GenderNum;
  FD_Info_local.LandmarkNum = ctrl.base_imgsys->rFdInfo_p2Domain.LandmarkNum;
  FD_Info_local.FaceNum = ctrl.base_imgsys->rFdInfo_p2Domain.FaceNum;
  FD_Info_local.FD_Source = ctrl.base_imgsys->rFdInfo_p2Domain.FD_source;
  FD_Info_local.TCY_UV_gain = ctrl.base_imgsys->rFdInfo_p2Domain.tcy_uv_gain;

  check_zero = 0;
  for (int i = 0; i < 32; i++) {
    FD_Info_local.TCY_Y_curve[i] =
        ctrl.base_imgsys->rFdInfo_p2Domain.tcy_y_curve[i];
        check_zero |= ctrl.base_imgsys->rFdInfo_p2Domain.tcy_y_curve[i];
  }
  if (check_zero == 0) {
    FaceNR_LOG_IF(bFaceMapDebug, "all tcy_y_curve is 0, do not do FaceNR");
    return;
  }
  Face_Color_Remapping(FD_Info_local, rFaceNR);  // FaceGGM = TCY
  SNR_FD_ALPHA_MAP(FD_Info_local, ctrl, rSmoothFD_SNR, snri_alpha_map,
                   rSNR_SKIN, snri_x_size, snri_y_size);
}
