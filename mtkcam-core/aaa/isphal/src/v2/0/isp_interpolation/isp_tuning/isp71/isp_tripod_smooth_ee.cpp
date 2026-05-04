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

#define INTER_LOG_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      INTER_LOGD(__VA_ARGS__);  \
    }                           \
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

MVOID Tripod_Smooth_EE_0(
                double RATIO_lo,
                isp_ee_Param const& rUpperEE,
                isp_ee_Param const& rLowerEE,
                isp_ee_Param& rSmoothEE) {
    // Smooth Ratio
    // EE settings for current frame
    // EE settings for previous frame
    // Output
    uint32_t DB_enable_EE =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_ee.enable", 0);

    INTER_LOG_IF(DB_enable_EE,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    double RATIO_up = 0;

    RATIO_up = 1.0 - RATIO_lo;

    // pre / post value assignment
    MINT32 EE_GLUT_X1 =\
rSmoothEE.EE_GLUT_X1;
MINT32 EE_GLUT_X2 =\
rSmoothEE.EE_GLUT_X2;
MINT32 EE_GLUT_X3 =\
rSmoothEE.EE_GLUT_X3;
MINT32 EE_GLUT_X4 =\
rSmoothEE.EE_GLUT_X4;
MINT32 EE_GLUT_Y1 =\
rSmoothEE.EE_GLUT_Y1;
MINT32 EE_GLUT_Y2 =\
rSmoothEE.EE_GLUT_Y2;
MINT32 EE_GLUT_Y3 =\
rSmoothEE.EE_GLUT_Y3;
MINT32 EE_GLUT_Y4 =\
rSmoothEE.EE_GLUT_Y4;

// find pseudo Y5 by Y4 & S5 by manual added
MINT32 pre_EE_GLUT_S5 =\
rLowerEE.EE_GLUT_S5;
MINT32 pos_EE_GLUT_S5 =\
rUpperEE.EE_GLUT_S5;

pre_EE_GLUT_S5 =\
Convert2Neg(pre_EE_GLUT_S5, 256);
pos_EE_GLUT_S5 =\
Convert2Neg(pos_EE_GLUT_S5, 256);

MINT32 pre_S5_sign =\
(pre_EE_GLUT_S5 >= 0) ? 1 : -1;
MINT32 pre_EE_GLUT_Y5 =\
rLowerEE.EE_GLUT_Y4 + (pre_EE_GLUT_S5 *
(255 - rLowerEE.EE_GLUT_X4) + 8 * pre_S5_sign) / 16;
MINT32 pos_S5_sign =\
(pos_EE_GLUT_S5 >= 0) ? 1 : -1;
MINT32 pos_EE_GLUT_Y5 =\
rUpperEE.EE_GLUT_Y4 + (pos_EE_GLUT_S5 *
(255 - rUpperEE.EE_GLUT_X4) + 8 * pos_S5_sign) / 16;
MINT32 EE_GLUT_Y5 = \
InterParam_1D(RATIO_lo, \
RATIO_up, \
pre_EE_GLUT_Y5, \
pos_EE_GLUT_Y5, \
0);

// Slope Calculation
MINT32 EE_GLUT_S1 = 0;
MINT32 EE_GLUT_S2 = 0;
MINT32 EE_GLUT_S3 = 0;
MINT32 EE_GLUT_S4 = 0;
MINT32 EE_GLUT_S5 = 0;
{
    MINT32 S1 = (EE_GLUT_X1 == 0) ? 0 : \
        (MINT32)(static_cast<double>(EE_GLUT_Y1 << 4) / \
        static_cast<double>(EE_GLUT_X1) + 0.5);

    EE_GLUT_S1 = (S1 > 127) ? 127 : S1;

    if ((EE_GLUT_Y2 - EE_GLUT_Y1) > 0) {
        MINT32 S2 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y2 - EE_GLUT_Y1) << 4) / \
            static_cast<double>(EE_GLUT_X2 - EE_GLUT_X1) + 0.5);
        EE_GLUT_S2 = (S2 > 127) ? 127 : S2;
    } else {
        MINT32 S2 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y2 - EE_GLUT_Y1) << 4) / \
            static_cast<double>(EE_GLUT_X2 - EE_GLUT_X1) - 0.5);
        EE_GLUT_S2 = (S2 < -128) ? -128 : S2;
    }

    if ((EE_GLUT_Y3 - EE_GLUT_Y2) > 0) {
        MINT32 S3 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y3 - EE_GLUT_Y2) << 4) / \
            static_cast<double>(EE_GLUT_X3 - EE_GLUT_X2) + 0.5);
        EE_GLUT_S3 = (S3 > 127) ? 127 : S3;
    } else {
        MINT32 S3 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y3 - EE_GLUT_Y2) << 4) / \
            static_cast<double>(EE_GLUT_X3 - EE_GLUT_X2) - 0.5);
        EE_GLUT_S3 = (S3 < -128) ? -128 : S3;
    }

    if ((EE_GLUT_Y4 - EE_GLUT_Y3) > 0) {
        MINT32 S4 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y4 - EE_GLUT_Y3) << 4) / \
            static_cast<double>(EE_GLUT_X4 - EE_GLUT_X3) + 0.5);
        EE_GLUT_S4 = (S4 > 127) ? 127 : S4;
    } else {
        MINT32 S4 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y4 - EE_GLUT_Y3) << 4) / \
            static_cast<double>(EE_GLUT_X4 - EE_GLUT_X3) - 0.5);
        EE_GLUT_S4 = (S4 < -128) ? -128 : S4;
    }

    if ((EE_GLUT_Y5 - EE_GLUT_Y4) > 0) {
        MINT32 S5 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y5 - EE_GLUT_Y4) << 4) / \
            static_cast<double>(255 - EE_GLUT_X4) + 0.5);
        EE_GLUT_S5 = (S5 > 127) ? 127 : S5;
    } else {
        MINT32 S5 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y5 - EE_GLUT_Y4) << 4) / \
            static_cast<double>(255 - EE_GLUT_X4) - 0.5);
        EE_GLUT_S5 = (S5 < -128) ? -128 : S5;
    }
}
EE_GLUT_S1 =\
Convert2Pos(EE_GLUT_S1, 256);
EE_GLUT_S2 =\
Convert2Pos(EE_GLUT_S2, 256);
EE_GLUT_S3 =\
Convert2Pos(EE_GLUT_S3, 256);
EE_GLUT_S4 =\
Convert2Pos(EE_GLUT_S4, 256);
    rSmoothEE.EE_GLUT_S1 =\
EE_GLUT_S1;
    rSmoothEE.EE_GLUT_S2 =\
EE_GLUT_S2;
    rSmoothEE.EE_GLUT_S3 =\
EE_GLUT_S3;
    rSmoothEE.EE_GLUT_S4 =\
EE_GLUT_S4;

    // logging
        INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S1 = %d, %d, %d", \
rLowerEE.EE_GLUT_S1, \
rSmoothEE.EE_GLUT_S1, \
rUpperEE.EE_GLUT_S1);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S2 = %d, %d, %d", \
rLowerEE.EE_GLUT_S2, \
rSmoothEE.EE_GLUT_S2, \
rUpperEE.EE_GLUT_S2);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S3 = %d, %d, %d", \
rLowerEE.EE_GLUT_S3, \
rSmoothEE.EE_GLUT_S3, \
rUpperEE.EE_GLUT_S3);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S4 = %d, %d, %d", \
rLowerEE.EE_GLUT_S4, \
rSmoothEE.EE_GLUT_S4, \
rUpperEE.EE_GLUT_S4);
}

// interpolation core
#define FOR_EE_ELEMENTS_INTPL(a, b, c, d, e, f) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H1_DI_BLND_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H2_DI_BLND_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H3_DI_BLND_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H1_DI_BLND_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H2_DI_BLND_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H3_DI_BLND_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_HX_ISO_BLND_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H1_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H2_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H3_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_FLT_CORE_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H1_FLT_CORE_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H2_FLT_CORE_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_H3_FLT_CORE_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MOD_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MOD_Y0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MOD_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MOD_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MOD_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MOD_Y4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MOD_Y5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MOD_Y6, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_GLUT_LINK_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_SLNK_GN_Y0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_SLNK_GN_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_SLNK_GN_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MAXI, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_MINI, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_CNTST_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_LUMA_LMT_DIFF, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CHR_MAXI, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CHR_MINI, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CHR_CNTST_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CE_SLMOD_EN, 1) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, EE_CE_SLMOD_Y1, 0, 16) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, EE_CE_SLMOD_Y2, 0, 16) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_GLUT_TH_OVR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_GLUT_TH_UND, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_GLUT_TH_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_GLUT_SL_DEC_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_DOT_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_DOT_REDUC_AMNT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_OVRSH_CLIP_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_RESP_SMO_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_RESP_CLIP_LUMA_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_RESP_CLIP_LUMA_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_RESP_CLIP_LUMA_SPC_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_RESP_CLIP, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_MASTER_GN_POS, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_MASTER_GN_NEG, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_ST_LB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_ST_UB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_ST_OFST_RESP, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_ST_SL_RESP, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_ST_OFST_CE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_ST_SL_CE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CBOOST_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CBOOST_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CBOOST_LMT_L, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CBOOST_LMT_U, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CBOOST_YOFFSET_SEL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CBOOST_YOFFSET, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_CBOOST_YCONST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC_EDS_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC_EDS_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_EDS_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_LUMA_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_LUMA_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_LUMA_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_HUE_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_HUE_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_HUE_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_SAT_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_SAT_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_SAT_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_CONF_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_EDGE_THR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_EDGE_SLOPE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_EDGE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_LPF_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC1_LPF_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_EDS_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_LUMA_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_LUMA_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_LUMA_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_HUE_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_HUE_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_HUE_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_SAT_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_SAT_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_SAT_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_CONF_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_EDGE_THR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_EDGE_SLOPE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_EDGE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_LPF_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC2_LPF_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_EDS_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_LUMA_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_LUMA_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_LUMA_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_HUE_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_HUE_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_HUE_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_SAT_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_SAT_THH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_SAT_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_CONF_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_EDGE_THR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_EDGE_SLOPE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_EDGE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_LPF_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, EE_PBC3_LPF_GAIN, 0) \

// interpolation log
#define FOR_EE_ELEMENTS_LOG(a, b, c, d, e, f) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H1_DI_BLND_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H2_DI_BLND_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H3_DI_BLND_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H1_DI_BLND_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H2_DI_BLND_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H3_DI_BLND_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_HX_ISO_BLND_RAT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H1_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H2_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H3_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_FLT_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H1_FLT_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H2_FLT_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_H3_FLT_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MOD_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MOD_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MOD_Y1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MOD_Y2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MOD_Y3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MOD_Y4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MOD_Y5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MOD_Y6) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_GLUT_LINK_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_SLNK_GN_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_SLNK_GN_Y1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_SLNK_GN_Y2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MAXI) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_MINI) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_CNTST_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_LUMA_LMT_DIFF) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CHR_MAXI) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CHR_MINI) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CHR_CNTST_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CE_SLMOD_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CE_SLMOD_Y1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CE_SLMOD_Y2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_GLUT_TH_OVR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_GLUT_TH_UND) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_GLUT_TH_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_GLUT_SL_DEC_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_DOT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_DOT_REDUC_AMNT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_OVRSH_CLIP_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_RESP_SMO_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_RESP_CLIP_LUMA_UPB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_RESP_CLIP_LUMA_LWB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_RESP_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_MASTER_GN_POS) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_MASTER_GN_NEG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_ST_LB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_ST_UB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_ST_OFST_RESP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_ST_SL_RESP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_ST_OFST_CE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_ST_SL_CE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CBOOST_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CBOOST_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CBOOST_LMT_L) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CBOOST_LMT_U) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CBOOST_YOFFSET_SEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CBOOST_YOFFSET) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_CBOOST_YCONST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC_EDS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC_EDS_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_EDS_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_LUMA_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_LUMA_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_LUMA_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_HUE_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_HUE_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_HUE_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_SAT_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_SAT_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_SAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_CONF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_EDGE_THR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_EDGE_SLOPE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_LPF_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC1_LPF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_EDS_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_LUMA_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_LUMA_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_LUMA_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_HUE_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_HUE_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_HUE_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_SAT_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_SAT_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_SAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_CONF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_EDGE_THR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_EDGE_SLOPE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_LPF_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC2_LPF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_EDS_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_LUMA_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_LUMA_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_LUMA_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_HUE_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_HUE_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_HUE_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_SAT_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_SAT_THH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_SAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_CONF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_EDGE_THR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_EDGE_SLOPE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_LPF_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, EE_PBC3_LPF_GAIN) \

MVOID Tripod_Smooth_EE(
                double RATIO,
                isp_ee_Param const& rUpperEE,
                isp_ee_Param const& rLowerEE,
                isp_ee_Param& rSmoothEE) {
    // Smooth Ratio
    // EE settings for current frame
    // EE settings for previous frame
    // Output
    uint32_t DB_enable_EE =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_ee.enable", 0);

    double RATIO_lo = 0;
    double RATIO_up = RATIO;

    RATIO_lo = 1.0 - RATIO_up;

    INTER_LOG_IF(DB_enable_EE,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    FOR_EE_ELEMENTS_INTPL(rSmoothEE, rLowerEE, rUpperEE, \
        RATIO_lo, RATIO_up, 1)

    // log
    if (DB_enable_EE) {
        FOR_EE_ELEMENTS_LOG(rSmoothEE, rLowerEE, rUpperEE, \
          RATIO_lo, RATIO_up, DB_enable_EE)
    }

    Tripod_Smooth_EE_0(\
RATIO_lo, \
rUpperEE, \
rLowerEE, \
rSmoothEE);
}
