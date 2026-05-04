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
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER 
ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO 
SUCH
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
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED 
HEREUNDER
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

#define LOG_TAG "isp_interpolation"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <isp_interpolation.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <stdlib.h>
//  #include <cutils/log.h>
#include <math.h>
#include <aaa_types.h>
#include <aaa_log.h>
#include <camera_custom_nvram.h>
//  #include <isp_interpolation_v2.h>
#include <isp_interpInfo_db.h>
#include <isp_feature.h>
#include <utilSystrace.h>
//  #include <mtkcam/utils/imgbuf/IImageBuffer.h>
//  #include <mtkcam/utils/imgbuf/IIonImageBufferHeap.h>
#include <isphalimp/utils/Properties.h>  //  mtk::isphal::GET_PROP
#include <isphal/IspControls.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "BasicModule/auto/isp/isp_db_Type.h"


#define INTER_LOGD(fmt, arg...) \
  do {                          \
    CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg); \
  } while (0)

#define INTER_LOGE(fmt, arg...) \
  do {                          \
    CAM_ULOGE(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg); \
  } while (0)

#define INTER_LOG_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      INTER_LOGD(__VA_ARGS__);  \
    }                           \
  } while (0)

#define INTER_LOGE_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      INTER_LOGE(__VA_ARGS__);   \
    }                            \
  } while (0)

static MINT32 InterParam_1D(double Ratio_Lo,
         double Ratio_Up,
         MINT32 PARAMpre,
         MINT32 PARAMpos,
         MINT32 Method) {
  MINT32 InterPARAM = 0;
  double temp = 0.0;

  switch (Method) {
    case 1:
      if (Ratio_Lo > Ratio_Up) {
        InterPARAM = PARAMpre;
      } else {
        InterPARAM = PARAMpos;
      }

      break;
    case 0:
      temp = (Ratio_Lo * PARAMpre + Ratio_Up * PARAMpos);
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
    default:
      InterPARAM = PARAMpre;
      break;
  }

  return InterPARAM;
}

static MINT32 Convert2Neg(MINT32 Input, MINT32 Range) {
  MINT32 value = 0;
  if (Input < Range / 2) {
    value = Input;
  } else {
    value = Input - Range;
  }

  return value;
}

static MINT32 Convert2Pos(MINT32 Input, MINT32 Range) {
  MINT32 value = 0;
  if (Input >= 0) {
    value = Input;
  } else {
    value = Input + Range;
  }

  return value;
}

static void print_1D_PARM_LOG(bool cond, const char *reg_name,
    int out, int lo, int up) {

    do {
        if (cond) {
          INTER_LOGD("%s[S,L,U] = %d, %d, %d\n",
              reg_name, out, lo, up);
        }
    } while (0);
}

static void print_1D_PARM_LOGE(bool cond, const char *reg_name,
    int out, int lo, int up) {
    do {
        if (cond) {
          INTER_LOGE("%s[S,L,U] = %d, %d, %d\n",
              reg_name, out, lo, up);
        }
    } while (0);
}

static void print_1D_PARM_LOGE_EXT(bool cond, const char *reg_name,
    double RATIO_lo, int out, int lo, int up) {
    do {
        if (cond) {
          INTER_LOGE("%s[S,L,U][%.3f] = %d, %d, %d\n",
              reg_name, RATIO_lo, out, lo, up);
        }
    } while (0);
}

#define DEC_1D_USIG_CAL(OUTPUT, LOWER, UPPER, \
    RATIO_LO, RATIO_UP, GROUP, NAME, METHOD) \
  { \
    OUTPUT.NAME = InterParam_1D(RATIO_LO, RATIO_UP, \
        LOWER.NAME, UPPER.NAME, METHOD); \
  }

#define DEC_1D_SIGN_CAL(OUTPUT, LOWER, UPPER, \
    RATIO_LO, RATIO_UP, GROUP, NAME, \
    METHOD, SIGN_RNG) \
  { \
    OUTPUT.NAME = Convert2Pos(\
        (InterParam_1D(RATIO_LO, RATIO_UP, \
        Convert2Neg(LOWER.NAME, SIGN_RNG), \
        Convert2Neg(UPPER.NAME, SIGN_RNG), \
        METHOD)), SIGN_RNG); \
  }

#define DEC_1D_PARM_LOG(OUTPUT, LOWER, UPPER, \
    RATIO_LO, RATIO_UP, GROUP, NAME) \
  { \
      print_1D_PARM_LOG((GROUP), #NAME, \
        OUTPUT.NAME, \
        LOWER.NAME,  \
        UPPER.NAME); \
  }

#define DEC_1D_PARM_LOGE(OUTPUT, LOWER, UPPER, \
    RATIO_LO, RATIO_UP, GROUP, NAME) \
  { \
      print_1D_PARM_LOGE((GROUP), #NAME, \
        OUTPUT.NAME, \
        LOWER.NAME,  \
        UPPER.NAME); \
  }

#define DEC_1D_PARM_LOGE_EXT(OUTPUT, LOWER, UPPER, \
    RATIO_LO, RATIO_UP, GROUP, NAME) \
  { \
      print_1D_PARM_LOGE_EXT((GROUP), #NAME, RATIO_LO, \
        OUTPUT.NAME, \
        LOWER.NAME,  \
        UPPER.NAME); \
  }

MVOID Tripod_Smooth_SNR_0(
                double RATIO_lo,
                isp_snr_Param const& rUpperSNR,
                isp_snr_Param const& rLowerSNR,
                isp_snr_Param& rSmoothSNR) {
    // Smooth Ratio
    // SNR settings for current frame
    // SNR settings for previous frame
    // Output
    uint32_t DB_enable_SNR =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_snr.enable", 0);

    INTER_LOG_IF(DB_enable_SNR,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    double RATIO_up = 0;

    RATIO_up = 1.0 - RATIO_lo;

    // pre / post value assignment
    MINT32 SNR_SLK_X1 =\
rSmoothSNR.SNR_SLK_X1;
MINT32 SNR_SLK_X2 =\
rSmoothSNR.SNR_SLK_X2;
MINT32 SNR_SLK_X3 =\
rSmoothSNR.SNR_SLK_X3;
MINT32 SNR_SLK_GAIN0 =\
rSmoothSNR.SNR_SLK_GAIN0;
MINT32 SNR_SLK_GAIN1 =\
rSmoothSNR.SNR_SLK_GAIN1;
MINT32 SNR_SLK_GAIN2 =\
rSmoothSNR.SNR_SLK_GAIN2;
MINT32 SNR_SLK_GAIN3 =\
rSmoothSNR.SNR_SLK_GAIN3;
MINT32 SNR_Y_CPX1 =\
rSmoothSNR.SNR_Y_CPX1;
MINT32 SNR_Y_CPX2 =\
rSmoothSNR.SNR_Y_CPX2;
MINT32 SNR_Y_CPX3 =\
rSmoothSNR.SNR_Y_CPX3;
MINT32 SNR_Y_CPX4 =\
rSmoothSNR.SNR_Y_CPX4;
MINT32 SNR_Y_CPX5 =\
rSmoothSNR.SNR_Y_CPX5;
MINT32 SNR_Y_CPX6 =\
rSmoothSNR.SNR_Y_CPX6;
MINT32 SNR_Y_CPX7 =\
rSmoothSNR.SNR_Y_CPX7;
MINT32 SNR_Y_CPX8 =\
rSmoothSNR.SNR_Y_CPX8;
MINT32 SNR_Y_SCALE_CPY0 =\
rSmoothSNR.SNR_Y_SCALE_CPY0;
MINT32 SNR_Y_SCALE_CPY1 =\
rSmoothSNR.SNR_Y_SCALE_CPY1;
MINT32 SNR_Y_SCALE_CPY2 =\
rSmoothSNR.SNR_Y_SCALE_CPY2;
MINT32 SNR_Y_SCALE_CPY3 =\
rSmoothSNR.SNR_Y_SCALE_CPY3;
MINT32 SNR_Y_SCALE_CPY4 =\
rSmoothSNR.SNR_Y_SCALE_CPY4;
MINT32 SNR_Y_SCALE_CPY5 =\
rSmoothSNR.SNR_Y_SCALE_CPY5;
MINT32 SNR_Y_SCALE_CPY6 =\
rSmoothSNR.SNR_Y_SCALE_CPY6;
MINT32 SNR_Y_SCALE_CPY7 =\
rSmoothSNR.SNR_Y_SCALE_CPY7;
MINT32 SNR_Y_SCALE_CPY8 =\
rSmoothSNR.SNR_Y_SCALE_CPY8;
MINT32 SNR_Y_HF_ACT_X1 =\
rSmoothSNR.SNR_Y_HF_ACT_X1;
MINT32 SNR_Y_HF_ACT_X2 =\
rSmoothSNR.SNR_Y_HF_ACT_X2;
MINT32 SNR_Y_HF_ACT_X3 =\
rSmoothSNR.SNR_Y_HF_ACT_X3;
MINT32 SNR_Y_HF_ACT_X4 =\
rSmoothSNR.SNR_Y_HF_ACT_X4;
MINT32 SNR_Y_HF_ACT_Y0 =\
rSmoothSNR.SNR_Y_HF_ACT_Y0;
MINT32 SNR_Y_HF_ACT_Y1 =\
rSmoothSNR.SNR_Y_HF_ACT_Y1;
MINT32 SNR_Y_HF_ACT_Y2 =\
rSmoothSNR.SNR_Y_HF_ACT_Y2;
MINT32 SNR_Y_HF_ACT_Y3 =\
rSmoothSNR.SNR_Y_HF_ACT_Y3;
MINT32 SNR_Y_HF_ACT_Y4 =\
rSmoothSNR.SNR_Y_HF_ACT_Y4;
MINT32 SNR_Y_HF_LUMA_X1 =\
rSmoothSNR.SNR_Y_HF_LUMA_X1;
MINT32 SNR_Y_HF_LUMA_X2 =\
rSmoothSNR.SNR_Y_HF_LUMA_X2;
MINT32 SNR_Y_HF_LUMA_X3 =\
rSmoothSNR.SNR_Y_HF_LUMA_X3;
MINT32 SNR_Y_HF_LUMA_X4 =\
rSmoothSNR.SNR_Y_HF_LUMA_X4;
MINT32 SNR_Y_HF_LUMA_Y0 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y0;
MINT32 SNR_Y_HF_LUMA_Y1 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y1;
MINT32 SNR_Y_HF_LUMA_Y2 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y2;
MINT32 SNR_Y_HF_LUMA_Y3 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y3;
MINT32 SNR_Y_HF_LUMA_Y4 =\
rSmoothSNR.SNR_Y_HF_LUMA_Y4;

// Slope Calculation
MINT32 SNR_SLK_SP0 = 0;
MINT32 SNR_SLK_SP1 = 0;
MINT32 SNR_SLK_SP2 = 0;
{
  double S0 = (SNR_SLK_X1 == 0) ? 0 : \
    128 * (SNR_SLK_GAIN1 - SNR_SLK_GAIN0) / (SNR_SLK_X1 - 0);
  double S1 = (SNR_SLK_X2 == SNR_SLK_X1) ? 0 : \
    128 * (SNR_SLK_GAIN2 - SNR_SLK_GAIN1) / (SNR_SLK_X2 - SNR_SLK_X1);
  double S2 = (SNR_SLK_X3 == SNR_SLK_X2) ? 0 : \
    128 * (SNR_SLK_GAIN3 - SNR_SLK_GAIN2) / (SNR_SLK_X3 - SNR_SLK_X2);

  S0 = (S0 > 31) ? 31 : ((S0 < -31) ? -31 : S0);
  S1 = (S1 > 31) ? 31 : ((S1 < -31) ? -31 : S1);
  S2 = (S2 > 31) ? 31 : ((S2 < -31) ? -31 : S2);

  SNR_SLK_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
  SNR_SLK_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
  SNR_SLK_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
SNR_SLK_SP0 =\
Convert2Pos(SNR_SLK_SP0, 64);
SNR_SLK_SP1 =\
Convert2Pos(SNR_SLK_SP1, 64);
SNR_SLK_SP2 =\
Convert2Pos(SNR_SLK_SP2, 64);
    rSmoothSNR.SNR_SLK_SP0 =\
SNR_SLK_SP0;
    rSmoothSNR.SNR_SLK_SP1 =\
SNR_SLK_SP1;
    rSmoothSNR.SNR_SLK_SP2 =\
SNR_SLK_SP2;

MINT32 SNR_Y_SCALE_SP0 = 0;
MINT32 SNR_Y_SCALE_SP1 = 0;
MINT32 SNR_Y_SCALE_SP2 = 0;
MINT32 SNR_Y_SCALE_SP3 = 0;
MINT32 SNR_Y_SCALE_SP4 = 0;
MINT32 SNR_Y_SCALE_SP5 = 0;
MINT32 SNR_Y_SCALE_SP6 = 0;
MINT32 SNR_Y_SCALE_SP7 = 0;
{
  double S0 = (SNR_Y_CPX1 == 0) ? 0 : \
    128 * (SNR_Y_SCALE_CPY1 - SNR_Y_SCALE_CPY0) / (SNR_Y_CPX1 - 0);
  double S1 = (SNR_Y_CPX2 == SNR_Y_CPX1) ? 0 : \
    128 * (SNR_Y_SCALE_CPY2 - SNR_Y_SCALE_CPY1) / (SNR_Y_CPX2 - SNR_Y_CPX1);
  double S2 = (SNR_Y_CPX3 == SNR_Y_CPX2) ? 0 : \
    128 * (SNR_Y_SCALE_CPY3 - SNR_Y_SCALE_CPY2) / (SNR_Y_CPX3 - SNR_Y_CPX2);
  double S3 = (SNR_Y_CPX4 == SNR_Y_CPX3) ? 0 : \
    128 * (SNR_Y_SCALE_CPY4 - SNR_Y_SCALE_CPY3) / (SNR_Y_CPX4 - SNR_Y_CPX3);
  double S4 = (SNR_Y_CPX5 == SNR_Y_CPX4) ? 0 : \
    128 * (SNR_Y_SCALE_CPY5 - SNR_Y_SCALE_CPY4) / (SNR_Y_CPX5 - SNR_Y_CPX4);
  double S5 = (SNR_Y_CPX6 == SNR_Y_CPX5) ? 0 : \
    128 * (SNR_Y_SCALE_CPY6 - SNR_Y_SCALE_CPY5) / (SNR_Y_CPX6 - SNR_Y_CPX5);
  double S6 = (SNR_Y_CPX7 == SNR_Y_CPX6) ? 0 : \
    128 * (SNR_Y_SCALE_CPY7 - SNR_Y_SCALE_CPY6) / (SNR_Y_CPX7 - SNR_Y_CPX6);
  double S7 = (SNR_Y_CPX8 == SNR_Y_CPX7) ? 0 : \
    128 * (SNR_Y_SCALE_CPY8 - SNR_Y_SCALE_CPY7) / (SNR_Y_CPX8 - SNR_Y_CPX7);

  S0 = (S0 > 15) ? 15 : ((S0 < -15) ? -15 : S0);
  S1 = (S1 > 15) ? 15 : ((S1 < -15) ? -15 : S1);
  S2 = (S2 > 15) ? 15 : ((S2 < -15) ? -15 : S2);
  S3 = (S3 > 15) ? 15 : ((S3 < -15) ? -15 : S3);
  S4 = (S4 > 15) ? 15 : ((S4 < -15) ? -15 : S4);
  S5 = (S5 > 15) ? 15 : ((S5 < -15) ? -15 : S5);
  S6 = (S6 > 15) ? 15 : ((S6 < -15) ? -15 : S6);
  S7 = (S7 > 15) ? 15 : ((S7 < -15) ? -15 : S7);

  SNR_Y_SCALE_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
  SNR_Y_SCALE_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
  SNR_Y_SCALE_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
  SNR_Y_SCALE_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
  SNR_Y_SCALE_SP4 = (S4 > 0) ? (MINT32)(S4 + 0.5) : (MINT32)(S4 - 0.5);
  SNR_Y_SCALE_SP5 = (S5 > 0) ? (MINT32)(S5 + 0.5) : (MINT32)(S5 - 0.5);
  SNR_Y_SCALE_SP6 = (S6 > 0) ? (MINT32)(S6 + 0.5) : (MINT32)(S6 - 0.5);
  SNR_Y_SCALE_SP7 = (S7 > 0) ? (MINT32)(S7 + 0.5) : (MINT32)(S7 - 0.5);
}
SNR_Y_SCALE_SP0 =\
Convert2Pos(SNR_Y_SCALE_SP0, 32);
SNR_Y_SCALE_SP1 =\
Convert2Pos(SNR_Y_SCALE_SP1, 32);
SNR_Y_SCALE_SP2 =\
Convert2Pos(SNR_Y_SCALE_SP2, 32);
SNR_Y_SCALE_SP3 =\
Convert2Pos(SNR_Y_SCALE_SP3, 32);
SNR_Y_SCALE_SP4 =\
Convert2Pos(SNR_Y_SCALE_SP4, 32);
SNR_Y_SCALE_SP5 =\
Convert2Pos(SNR_Y_SCALE_SP5, 32);
SNR_Y_SCALE_SP6 =\
Convert2Pos(SNR_Y_SCALE_SP6, 32);
SNR_Y_SCALE_SP7 =\
Convert2Pos(SNR_Y_SCALE_SP7, 32);
    rSmoothSNR.SNR_Y_SCALE_SP0 =\
SNR_Y_SCALE_SP0;
    rSmoothSNR.SNR_Y_SCALE_SP1 =\
SNR_Y_SCALE_SP1;
    rSmoothSNR.SNR_Y_SCALE_SP2 =\
SNR_Y_SCALE_SP2;
    rSmoothSNR.SNR_Y_SCALE_SP3 =\
SNR_Y_SCALE_SP3;
    rSmoothSNR.SNR_Y_SCALE_SP4 =\
SNR_Y_SCALE_SP4;
    rSmoothSNR.SNR_Y_SCALE_SP5 =\
SNR_Y_SCALE_SP5;
    rSmoothSNR.SNR_Y_SCALE_SP6 =\
SNR_Y_SCALE_SP6;
    rSmoothSNR.SNR_Y_SCALE_SP7 =\
SNR_Y_SCALE_SP7;

MINT32 SNR_Y_HF_ACT_SP0 = 0;
MINT32 SNR_Y_HF_ACT_SP1 = 0;
MINT32 SNR_Y_HF_ACT_SP2 = 0;
MINT32 SNR_Y_HF_ACT_SP3 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = SNR_Y_HF_ACT_X1;
MINT32 x2 = SNR_Y_HF_ACT_X2;
MINT32 x3 = SNR_Y_HF_ACT_X3;
MINT32 x4 = SNR_Y_HF_ACT_X4;
MINT32 y0 = SNR_Y_HF_ACT_Y0;
MINT32 y1 = SNR_Y_HF_ACT_Y1;
MINT32 y2 = SNR_Y_HF_ACT_Y2;
MINT32 y3 = SNR_Y_HF_ACT_Y3;
MINT32 y4 = SNR_Y_HF_ACT_Y4;
double slope_prc = 8;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);
double S3 = (x4 == x3) ? 0 : slope_prc * (y4 - y3) / (x4 - x3);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);
S3 = (S3 > slope_max) ? slope_max : ((S3 < slope_min) ? slope_min : S3);

SNR_Y_HF_ACT_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNR_Y_HF_ACT_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNR_Y_HF_ACT_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
SNR_Y_HF_ACT_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
}
SNR_Y_HF_ACT_SP0 =\
Convert2Pos(SNR_Y_HF_ACT_SP0, 64);
SNR_Y_HF_ACT_SP1 =\
Convert2Pos(SNR_Y_HF_ACT_SP1, 64);
SNR_Y_HF_ACT_SP2 =\
Convert2Pos(SNR_Y_HF_ACT_SP2, 64);
SNR_Y_HF_ACT_SP3 =\
Convert2Pos(SNR_Y_HF_ACT_SP3, 64);
    rSmoothSNR.SNR_Y_HF_ACT_SP0 =\
SNR_Y_HF_ACT_SP0;
    rSmoothSNR.SNR_Y_HF_ACT_SP1 =\
SNR_Y_HF_ACT_SP1;
    rSmoothSNR.SNR_Y_HF_ACT_SP2 =\
SNR_Y_HF_ACT_SP2;
    rSmoothSNR.SNR_Y_HF_ACT_SP3 =\
SNR_Y_HF_ACT_SP3;

MINT32 SNR_Y_HF_LUMA_SP0 = 0;
MINT32 SNR_Y_HF_LUMA_SP1 = 0;
MINT32 SNR_Y_HF_LUMA_SP2 = 0;
MINT32 SNR_Y_HF_LUMA_SP3 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = SNR_Y_HF_LUMA_X1;
MINT32 x2 = SNR_Y_HF_LUMA_X2;
MINT32 x3 = SNR_Y_HF_LUMA_X3;
MINT32 x4 = SNR_Y_HF_LUMA_X4;

MINT32 y0 = SNR_Y_HF_LUMA_Y0;
MINT32 y1 = SNR_Y_HF_LUMA_Y1;
MINT32 y2 = SNR_Y_HF_LUMA_Y2;
MINT32 y3 = SNR_Y_HF_LUMA_Y3;
MINT32 y4 = SNR_Y_HF_LUMA_Y4;

double slope_prc = 8;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);
double S3 = (x4 == x3) ? 0 : slope_prc * (y4 - y3) / (x4 - x3);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);
S3 = (S3 > slope_max) ? slope_max : ((S3 < slope_min) ? slope_min : S3);

SNR_Y_HF_LUMA_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNR_Y_HF_LUMA_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNR_Y_HF_LUMA_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
SNR_Y_HF_LUMA_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
}
SNR_Y_HF_LUMA_SP0 =\
Convert2Pos(SNR_Y_HF_LUMA_SP0, 64);
SNR_Y_HF_LUMA_SP1 =\
Convert2Pos(SNR_Y_HF_LUMA_SP1, 64);
SNR_Y_HF_LUMA_SP2 =\
Convert2Pos(SNR_Y_HF_LUMA_SP2, 64);
SNR_Y_HF_LUMA_SP3 =\
Convert2Pos(SNR_Y_HF_LUMA_SP3, 64);
    rSmoothSNR.SNR_Y_HF_LUMA_SP0 =\
SNR_Y_HF_LUMA_SP0;
    rSmoothSNR.SNR_Y_HF_LUMA_SP1 =\
SNR_Y_HF_LUMA_SP1;
    rSmoothSNR.SNR_Y_HF_LUMA_SP2 =\
SNR_Y_HF_LUMA_SP2;
    rSmoothSNR.SNR_Y_HF_LUMA_SP3 =\
SNR_Y_HF_LUMA_SP3;

    // logging
        INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_SLK_SP0 = %d, %d, %d", \
rLowerSNR.SNR_SLK_SP0, \
rSmoothSNR.SNR_SLK_SP0, \
rUpperSNR.SNR_SLK_SP0);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_SLK_SP1 = %d, %d, %d", \
rLowerSNR.SNR_SLK_SP1, \
rSmoothSNR.SNR_SLK_SP1, \
rUpperSNR.SNR_SLK_SP1);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_SLK_SP2 = %d, %d, %d", \
rLowerSNR.SNR_SLK_SP2, \
rSmoothSNR.SNR_SLK_SP2, \
rUpperSNR.SNR_SLK_SP2);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP0 = %d, %d, %d", \
rLowerSNR.SNR_Y_SCALE_SP0, \
rSmoothSNR.SNR_Y_SCALE_SP0, \
rUpperSNR.SNR_Y_SCALE_SP0);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP1 = %d, %d, %d", \
rLowerSNR.SNR_Y_SCALE_SP1, \
rSmoothSNR.SNR_Y_SCALE_SP1, \
rUpperSNR.SNR_Y_SCALE_SP1);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP2 = %d, %d, %d", \
rLowerSNR.SNR_Y_SCALE_SP2, \
rSmoothSNR.SNR_Y_SCALE_SP2, \
rUpperSNR.SNR_Y_SCALE_SP2);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP3 = %d, %d, %d", \
rLowerSNR.SNR_Y_SCALE_SP3, \
rSmoothSNR.SNR_Y_SCALE_SP3, \
rUpperSNR.SNR_Y_SCALE_SP3);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP4 = %d, %d, %d", \
rLowerSNR.SNR_Y_SCALE_SP4, \
rSmoothSNR.SNR_Y_SCALE_SP4, \
rUpperSNR.SNR_Y_SCALE_SP4);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP5 = %d, %d, %d", \
rLowerSNR.SNR_Y_SCALE_SP5, \
rSmoothSNR.SNR_Y_SCALE_SP5, \
rUpperSNR.SNR_Y_SCALE_SP5);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP6 = %d, %d, %d", \
rLowerSNR.SNR_Y_SCALE_SP6, \
rSmoothSNR.SNR_Y_SCALE_SP6, \
rUpperSNR.SNR_Y_SCALE_SP6);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_SCALE_SP7 = %d, %d, %d", \
rLowerSNR.SNR_Y_SCALE_SP7, \
rSmoothSNR.SNR_Y_SCALE_SP7, \
rUpperSNR.SNR_Y_SCALE_SP7);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_ACT_SP0 = %d, %d, %d", \
rLowerSNR.SNR_Y_HF_ACT_SP0, \
rSmoothSNR.SNR_Y_HF_ACT_SP0, \
rUpperSNR.SNR_Y_HF_ACT_SP0);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_ACT_SP1 = %d, %d, %d", \
rLowerSNR.SNR_Y_HF_ACT_SP1, \
rSmoothSNR.SNR_Y_HF_ACT_SP1, \
rUpperSNR.SNR_Y_HF_ACT_SP1);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_ACT_SP2 = %d, %d, %d", \
rLowerSNR.SNR_Y_HF_ACT_SP2, \
rSmoothSNR.SNR_Y_HF_ACT_SP2, \
rUpperSNR.SNR_Y_HF_ACT_SP2);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_ACT_SP3 = %d, %d, %d", \
rLowerSNR.SNR_Y_HF_ACT_SP3, \
rSmoothSNR.SNR_Y_HF_ACT_SP3, \
rUpperSNR.SNR_Y_HF_ACT_SP3);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_LUMA_SP0 = %d, %d, %d", \
rLowerSNR.SNR_Y_HF_LUMA_SP0, \
rSmoothSNR.SNR_Y_HF_LUMA_SP0, \
rUpperSNR.SNR_Y_HF_LUMA_SP0);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_LUMA_SP1 = %d, %d, %d", \
rLowerSNR.SNR_Y_HF_LUMA_SP1, \
rSmoothSNR.SNR_Y_HF_LUMA_SP1, \
rUpperSNR.SNR_Y_HF_LUMA_SP1);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_LUMA_SP2 = %d, %d, %d", \
rLowerSNR.SNR_Y_HF_LUMA_SP2, \
rSmoothSNR.SNR_Y_HF_LUMA_SP2, \
rUpperSNR.SNR_Y_HF_LUMA_SP2);
    INTER_LOG_IF(DB_enable_SNR, \
"[L,S,U]SNR_Y_HF_LUMA_SP3 = %d, %d, %d", \
rLowerSNR.SNR_Y_HF_LUMA_SP3, \
rSmoothSNR.SNR_Y_HF_LUMA_SP3, \
rUpperSNR.SNR_Y_HF_LUMA_SP3);
}

// interpolation core
#define FOR_SNR_ELEMENTS_INTPL(a, b, c, d, e, f) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TBL_V1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TBL_U1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TBL_Y1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TBL_V0, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TBL_U0, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TBL_Y0, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TABLE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TBL_BASE_STD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TBL_PRC, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_ENY, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_ENC, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L1_RNG_RAT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L2_RNG_RAT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L3_RNG_RAT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L1_RNG_RAT_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L2_RNG_RAT_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L3_RNG_RAT_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_IPC_VAR_TH0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_IPC_VAR_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_IPC_VAR_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_IPC_EDGE_TH0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_IPC_EDGE_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_IPC_EDGE_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_FLT1_IDX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_FLT2_IDX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_FLT3_IDX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L0_STD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L1_STD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L2_STD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L3_STD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L3_OFF, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_SLOPE_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_SLOPE_H_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_SLOPE_V_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_STD_ADAPTIVE_L0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_STD_ADAPTIVE_L1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_STD_ADAPTIVE_L2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_STD_ADAPTIVE_L3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_STD_TO_ACT_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_ACT_TO_STD_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_FLT_IDX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_STD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_REF_Y_STD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_REF_Y_EDGE_STD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_STD_V_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_STD_V_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_ALPHA_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_ALPHA_TH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_ALPHA_TH3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_ALPHA_TH4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_SLK_LINK, 0) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, SNR_SLK_SP3, 0, 64) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_SLK_C_GAIN, 0) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, SNR_Y_SCALE_SP8, 0, 32) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_SM_EDGE_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_SM_EDGE_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_SM_EDGE_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_SM_EDGE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_SM_EDGE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_SM_EDGE_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_NLM_EDGE_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_NLM_EDGE_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_NLM_ACT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_NLM_ACT_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_IM_DECT_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_IM_ACT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_IM_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_PFLT_IDX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_CEN_GAIN_HI_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_CEN_GAIN_LO_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_CEN_GAIN_HI_TH_LPF, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_CEN_GAIN_LO_TH_LPF, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_ACT_CEN_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_ACT_CEN_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_ACT_CEN_OFT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_VERT_SIGMA, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_VERT_ACT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_ACT_DIF_LO_TH, 0) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, SNR_ACT_DIF_GAIN, 0, 16) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_ACT_DIF_HI_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_FLT_RNG_ACC, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_FLT_RNG1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_FLT_RNG2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_FLT_RNG3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_FLT_RNG4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_RSV1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L0_HF_W, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L1_HF_W, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L2_HF_W, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_L3_HF_W, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_HF_BAL_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_HF_BAL_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_HF_CLIP, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_HF_CORE_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_Y_HF_CORE_TH, 0) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, SNR_Y_HF_ACT_SP4, 0, 64) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, SNR_Y_HF_LUMA_SP4, 0, 64) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_C_BLD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, SNR_TNR_LINK, 0) \

// interpolation log
#define FOR_SNR_ELEMENTS_LOG(a, b, c, d, e, f) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TBL_V1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TBL_U1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TBL_Y1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TBL_V0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TBL_U0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TBL_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TABLE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TBL_BASE_STD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TBL_PRC) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_ENY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_ENC) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L1_RNG_RAT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L2_RNG_RAT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L3_RNG_RAT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L1_RNG_RAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L2_RNG_RAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L3_RNG_RAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_IPC_VAR_TH0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_IPC_VAR_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_IPC_VAR_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_IPC_EDGE_TH0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_IPC_EDGE_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_IPC_EDGE_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_FLT1_IDX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_FLT2_IDX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_FLT3_IDX) \
  DEC_1D_PARM_LOGE(a, b, c, d, e, f, SNR_Y_L0_STD) \
  DEC_1D_PARM_LOGE(a, b, c, d, e, f, SNR_Y_L1_STD) \
  DEC_1D_PARM_LOGE(a, b, c, d, e, f, SNR_Y_L2_STD) \
  DEC_1D_PARM_LOGE(a, b, c, d, e, f, SNR_Y_L3_STD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L3_OFF) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_SLOPE_MODE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_SLOPE_H_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_SLOPE_V_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_STD_ADAPTIVE_L0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_STD_ADAPTIVE_L1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_STD_ADAPTIVE_L2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_STD_ADAPTIVE_L3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_STD_TO_ACT_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_ACT_TO_STD_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_FLT_IDX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_STD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_REF_Y_STD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_REF_Y_EDGE_STD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_STD_V_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_STD_V_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_ALPHA_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_ALPHA_TH2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_ALPHA_TH3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_ALPHA_TH4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_SLK_LINK) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_SLK_SP3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_SLK_C_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_SCALE_SP8) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_SM_EDGE_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_SM_EDGE_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_SM_EDGE_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_SM_EDGE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_SM_EDGE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_SM_EDGE_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_NLM_EDGE_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_NLM_EDGE_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_NLM_ACT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_NLM_ACT_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_IM_DECT_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_IM_ACT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_IM_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_PFLT_IDX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_CEN_GAIN_HI_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_CEN_GAIN_LO_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_CEN_GAIN_HI_TH_LPF) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_CEN_GAIN_LO_TH_LPF) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_ACT_CEN_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_ACT_CEN_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_ACT_CEN_OFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_VERT_SIGMA) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_VERT_ACT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_ACT_DIF_LO_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_ACT_DIF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_ACT_DIF_HI_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_FLT_RNG_ACC) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_FLT_RNG1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_FLT_RNG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_FLT_RNG3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_FLT_RNG4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_RSV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L0_HF_W) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L1_HF_W) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L2_HF_W) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_L3_HF_W) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_HF_BAL_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_HF_BAL_MODE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_HF_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_HF_CORE_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_HF_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_HF_ACT_SP4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_Y_HF_LUMA_SP4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_C_BLD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, SNR_TNR_LINK) \

MVOID Tripod_Smooth_SNR(
                double RATIO,
                isp_snr_Param const& rUpperSNR,
                isp_snr_Param const& rLowerSNR,
                isp_snr_Param& rSmoothSNR) {
    // Smooth Ratio
    // SNR settings for current frame
    // SNR settings for previous frame
    // Output
    uint32_t DB_enable_SNR =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_snr.enable", 0);

    double RATIO_lo = 0;
    double RATIO_up = RATIO;

    RATIO_lo = 1.0 - RATIO_up;

    INTER_LOGE_IF(DB_enable_SNR,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    FOR_SNR_ELEMENTS_INTPL(rSmoothSNR, rLowerSNR, rUpperSNR, \
        RATIO_lo, RATIO_up, 1)

    // log
    if (DB_enable_SNR) {
        FOR_SNR_ELEMENTS_LOG(rSmoothSNR, rLowerSNR, rUpperSNR, \
          RATIO_lo, RATIO_up, DB_enable_SNR)
    }

    // DEC_1D_PARM_LOGE_EXT(rSmoothSNR, rLowerSNR, rUpperSNR, \
    //    RATIO_lo, RATIO_up, 1)
    // DEC_1D_PARM_LOGE_EXT(rSmoothSNR, rLowerSNR, rUpperSNR, \
    //    RATIO_lo, RATIO_up, 1)
    // DEC_1D_PARM_LOGE_EXT(rSmoothSNR, rLowerSNR, rUpperSNR, \
    //    RATIO_lo, RATIO_up, 1)
    // DEC_1D_PARM_LOGE_EXT(rSmoothSNR, rLowerSNR, rUpperSNR, \
    //    RATIO_lo, RATIO_up, 1)

    Tripod_Smooth_SNR_0(\
RATIO_lo, \
rUpperSNR, \
rLowerSNR, \
rSmoothSNR);
}
