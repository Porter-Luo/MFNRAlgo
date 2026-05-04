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

// interpolation core
#define FOR_SW_TNR_ELEMENTS_INTPL(a, b, c, d, e, f) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_SCALE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_RATIO1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_RATIO2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_RATIO3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_RATIO4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_RATIO5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ACCU_SCALE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ACCU_RATIO0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ACCU_RATIO1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ACCU_RATIO2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ACCU_RATIO3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ACCU_RATIO4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_THD2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_THD3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_THD4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_THD5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_THD2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_THD3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_THD4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_THD5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_VAR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_THD2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_THD3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_THD4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_THD5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_VAR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_THD2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_THD3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_THD4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_THD5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_VAR_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_VAR_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BC_RANGE_DFT_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BC_RATE_INV_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BC_RANGE_DFT_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BC_RATE_INV_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LE_GAMMA0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LE_GAMMA1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LE_GAMMA2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LE_GAMMA3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LE_GAMMA4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LE_GAMMA5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LE_GAMMA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EG_VAR_SCALE_INDEX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EG_VAR_SCALE_VALUE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EG_VAR_SCALE_RATE_INV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EG_TD_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EC_LIMIT_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EC_PRE_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EC_CUR_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EC_UV_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EC_DOWN_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GF_LUMA_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GF_LUMA_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GF_EXP_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GF_EXP_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GF_THD_RATE_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GF_ALP_RATE_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GF_SCALE_DEG, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DE_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DE_GRA_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DE_FRE_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DE_SAD_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_SLOPE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_SLOPE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_SLOPE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_SLOPE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_SLOPE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_SLOPE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_DEGRA_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_CONF_FD_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_LFA_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_RATE_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_RATE_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD1_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD2_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD1_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD2_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD1_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD2_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD1_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD2_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD1_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD2_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD1_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_AA_THD2_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_SLK_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_SLK_RATE_INV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_SLOPE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_SLOPE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_SLOPE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_SLOPE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_SLOPE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_SLOPE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_DEGRA_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_UV_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_4DIR_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_4DIR_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_CONF_GD_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_RATE_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_RATE_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD1_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD2_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD1_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD2_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD1_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD2_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD1_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD2_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD1_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD2_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD1_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_AA_THD2_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_SLK_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_SLK_RATE_INV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_SLOPE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_SLOPE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_SLOPE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_SLOPE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_SLOPE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_SLOPE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_DEGRA_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_UV_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_PR_RATE_DFT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_PR_MEMA_WT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_PR_MVP_WT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AVG_WT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AVG_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AVG_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_LIMIT_RATE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_LIMIT_RATE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_LIMIT_RATE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_LIMIT_RATE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_LIMIT_RATE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_LIMIT_RATE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_DEGRA_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_UV_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_XD_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_XD_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_XD_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_XD_DOWN_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_CONF_MD_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_RATE_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_RATE_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD1_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD2_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD1_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD2_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD1_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD2_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD1_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD2_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD1_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD2_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD1_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_AA_THD2_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_SLK_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_SLK_RATE_INV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_SLK_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_SLK_RATE_INV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MEMA_PR_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MEMA_THD_DFT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_CM_ACCU_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ACCU_CM_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ACCU_ME_WEIGHT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ER_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ER_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LC_THD_MAX0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LC_THD_MAX1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LC_THD_MAX2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LC_THD_MAX3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LC_THD_MAX4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_SL_THD_MAX0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_SL_THD_MAX1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_SL_THD_MAX2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_SL_THD_MAX3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_SL_THD_MAX4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_AB_THD_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_PR_THD_MAX0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_PR_THD_MAX1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_PR_THD_MAX2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_PR_THD_MAX3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_PR_THD_MAX4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_DOWN_RATE_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_DOWN_RATE_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_AB_GF_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_STD_EST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_STD_DOWN_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_STD_TARGET, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_STD_PRECISION, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_FORCE_ALPHA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_FORCE_ALPHA_CLIP, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_LB0_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_LB1_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_LB2_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_LB3_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_LB0_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_LB1_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_LB2_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_LB3_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_EDGE_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_EDGE_INV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_EDGE_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_CONF_EDGE_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_CONF_TEXT_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_STD_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_STD_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_STD_DOWN_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_ALPHA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_LUMA_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_LUMA_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_LUMA_RATE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_LUMA_RATE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_EDGE_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_EDGE_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_EDGE_RATE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_EDGE_RATE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_STD_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_STD_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_BM_MUL_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_BM_MUL_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_00, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_01, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_11, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_02, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_12, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_22, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_NN_SCALE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_RATE_DFT_S0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_RATE_DFT_S1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_RATE_DFT_S2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_RATE_DFT_S3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_RATE_DFT_S4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_RATE_DFT_S5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_ALPHA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_EDGE_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FM_EDGE_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FUS_SS_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LE_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GF_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_EG_4DIR_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DS_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MVP_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MEMA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DE_SS_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_CM_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_LC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_SLK_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ER_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_AB_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BP_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VB_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_DMA_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_BLD_PR_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_ONE_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_STNLM_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_MAX_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_MIN_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_MAX_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_MIN_UV, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_Y0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_Y4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_Y5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_UV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_UV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_UV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_UV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_UV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_ALPHA_RATE_UV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FB_ROLL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FB_LE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FB_XD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FB_LC, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FB_BD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FB_DMA, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FB_STNLM, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD0_SCALE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD1_SCALE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD2_SCALE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD3_SCALE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD0_SCALE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD1_SCALE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD2_SCALE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD3_SCALE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD0_SCALE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD1_SCALE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD2_SCALE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD3_SCALE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD0_SCALE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD1_SCALE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD2_SCALE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD3_SCALE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD0_SCALE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD1_SCALE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD2_SCALE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD3_SCALE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD0_SCALE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD1_SCALE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD2_SCALE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_THD3_SCALE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_UB_SCALE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_UB_SCALE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_UB_SCALE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_UB_SCALE3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_UB_SCALE4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_VAR_UB_SCALE5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_KERNEL_C0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_KERNEL_C1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_KERNEL_C2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_KERNEL_C3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_KERNEL_C4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_FD_KERNEL_C5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_VAR0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_VAR1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_VAR2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_VAR3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_VAR4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_GD_VAR5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_VAR0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_VAR1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_VAR2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_VAR3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_VAR4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MD_VAR5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_Y_VAR0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_Y_VAR1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_Y_VAR2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_Y_VAR3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_Y_VAR4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_Y_VAR5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_UV_VAR0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_UV_VAR1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_UV_VAR2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_UV_VAR3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_UV_VAR4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RD_UV_VAR5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_THD2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_THD3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_THD4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_MS_ROLL_THD5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_A0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_A1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_A2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_A3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_B0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_B1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_B2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_B3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_C0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_C1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_C2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_C3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_D0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_D1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_D2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_D3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_E0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_E1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_E2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_E3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_F0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_F1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_F2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_F3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_G0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_G1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_G2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_G3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_H0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_H1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_H2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, TNR_RSV_H3, 0) \

// interpolation log
#define FOR_SW_TNR_ELEMENTS_LOG(a, b, c, d, e, f) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_SCALE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_RATIO1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_RATIO2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_RATIO3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_RATIO4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_RATIO5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ACCU_SCALE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ACCU_RATIO0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ACCU_RATIO1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ACCU_RATIO2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ACCU_RATIO3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ACCU_RATIO4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_THD3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_THD4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_THD5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_THD3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_THD4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_THD5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_VAR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_THD3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_THD4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_THD5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_VAR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_THD3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_THD4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_THD5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_VAR_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_VAR_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BC_RANGE_DFT_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BC_RATE_INV_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BC_RANGE_DFT_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BC_RATE_INV_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LE_GAMMA0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LE_GAMMA1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LE_GAMMA2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LE_GAMMA3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LE_GAMMA4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LE_GAMMA5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LE_GAMMA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EG_VAR_SCALE_INDEX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EG_VAR_SCALE_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EG_VAR_SCALE_RATE_INV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EG_TD_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EC_LIMIT_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EC_PRE_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EC_CUR_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EC_UV_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EC_DOWN_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GF_LUMA_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GF_LUMA_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GF_EXP_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GF_EXP_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GF_THD_RATE_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GF_ALP_RATE_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GF_SCALE_DEG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DE_MODE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DE_GRA_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DE_FRE_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DE_SAD_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_SLOPE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_SLOPE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_SLOPE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_SLOPE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_SLOPE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_SLOPE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_DEGRA_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_CONF_FD_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_LFA_MODE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_RATE_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_RATE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD1_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD2_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD1_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD2_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD1_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD2_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD1_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD2_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD1_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD2_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD1_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_AA_THD2_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_SLK_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_SLK_RATE_INV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_SLOPE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_SLOPE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_SLOPE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_SLOPE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_SLOPE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_SLOPE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_DEGRA_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_UV_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_4DIR_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_4DIR_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_CONF_GD_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_RATE_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_RATE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD1_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD2_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD1_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD2_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD1_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD2_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD1_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD2_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD1_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD2_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD1_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_AA_THD2_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_SLK_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_SLK_RATE_INV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_SLOPE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_SLOPE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_SLOPE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_SLOPE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_SLOPE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_SLOPE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_DEGRA_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_UV_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_PR_RATE_DFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_PR_MEMA_WT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_PR_MVP_WT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AVG_WT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AVG_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AVG_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_LIMIT_RATE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_LIMIT_RATE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_LIMIT_RATE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_LIMIT_RATE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_LIMIT_RATE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_LIMIT_RATE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_DEGRA_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_UV_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_XD_MODE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_XD_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_XD_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_XD_DOWN_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_CONF_MD_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_RATE_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_RATE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD1_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD2_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD1_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD2_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD1_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD2_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD1_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD2_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD1_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD2_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD1_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_AA_THD2_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_SLK_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_SLK_RATE_INV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_SLK_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_SLK_RATE_INV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MEMA_PR_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MEMA_THD_DFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_CM_ACCU_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ACCU_CM_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ACCU_ME_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_Y_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_Y_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_Y_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_Y_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_L_UV_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD0_H_UV_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_L_UV_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BD_THD1_H_UV_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ER_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ER_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LC_THD_MAX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LC_THD_MAX1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LC_THD_MAX2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LC_THD_MAX3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LC_THD_MAX4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_SL_THD_MAX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_SL_THD_MAX1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_SL_THD_MAX2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_SL_THD_MAX3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_SL_THD_MAX4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_AB_THD_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_PR_THD_MAX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_PR_THD_MAX1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_PR_THD_MAX2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_PR_THD_MAX3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_PR_THD_MAX4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_DOWN_RATE_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_DOWN_RATE_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_AB_GF_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_STD_EST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_STD_DOWN_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_STD_TARGET) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_STD_PRECISION) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_FORCE_ALPHA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_FORCE_ALPHA_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_LB0_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_LB1_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_LB2_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_LB3_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_LB0_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_LB1_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_LB2_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_LB3_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_EDGE_INV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_EDGE_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_CONF_EDGE_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_CONF_TEXT_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_ALPHA_MAX5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_STD_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_STD_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_STD_DOWN_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_ALPHA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_LUMA_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_LUMA_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_LUMA_RATE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_LUMA_RATE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_EDGE_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_EDGE_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_EDGE_RATE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_EDGE_RATE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_STD_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_STD_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_BM_MUL_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_BM_MUL_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_00) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_01) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_11) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_02) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_12) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_BM_ARRAY_22) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_NN_SCALE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_RATE_DFT_S0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_RATE_DFT_S1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_RATE_DFT_S2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_RATE_DFT_S3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_RATE_DFT_S4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_RATE_DFT_S5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_ALPHA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FM_EDGE_MODE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FUS_SS_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BC_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GF_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_EG_4DIR_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DS_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MVP_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MEMA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DE_SS_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_CM_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_LC_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_SLK_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ER_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_AB_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BP_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VB_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_DMA_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_BLD_PR_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_ONE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_STNLM_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_MAX_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_MIN_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_MAX_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_MIN_UV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_Y1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_Y2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_Y3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_Y4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_Y5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_UV0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_UV1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_UV2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_UV3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_UV4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_ALPHA_RATE_UV5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FB_ROLL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FB_LE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FB_XD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FB_LC) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FB_BD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FB_DMA) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FB_STNLM) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD0_SCALE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD1_SCALE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD2_SCALE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD3_SCALE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD0_SCALE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD1_SCALE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD2_SCALE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD3_SCALE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD0_SCALE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD1_SCALE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD2_SCALE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD3_SCALE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD0_SCALE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD1_SCALE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD2_SCALE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD3_SCALE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD0_SCALE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD1_SCALE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD2_SCALE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD3_SCALE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD0_SCALE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD1_SCALE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD2_SCALE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_THD3_SCALE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_UB_SCALE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_UB_SCALE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_UB_SCALE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_UB_SCALE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_UB_SCALE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_VAR_UB_SCALE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_KERNEL_C0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_KERNEL_C1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_KERNEL_C2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_KERNEL_C3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_KERNEL_C4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_FD_KERNEL_C5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_VAR0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_VAR1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_VAR2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_VAR3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_VAR4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_GD_VAR5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_VAR0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_VAR1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_VAR2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_VAR3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_VAR4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MD_VAR5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_Y_VAR0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_Y_VAR1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_Y_VAR2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_Y_VAR3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_Y_VAR4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_Y_VAR5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_UV_VAR0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_UV_VAR1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_UV_VAR2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_UV_VAR3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_UV_VAR4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RD_UV_VAR5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_THD3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_THD4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_MS_ROLL_THD5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_A0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_A1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_A2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_A3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_B0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_B1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_B2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_B3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_C0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_C1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_C2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_C3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_D0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_D1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_D2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_D3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_E0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_E1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_E2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_E3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_F0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_F1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_F2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_F3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_G0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_G1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_G2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_G3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_H0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_H1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_H2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, TNR_RSV_H3) \

MVOID Tripod_Smooth_SW_TNR(
                double RATIO,
                isp_swtnr_Param const& rUpperSW_TNR,
                isp_swtnr_Param const& rLowerSW_TNR,
                isp_swtnr_Param& rSmoothSW_TNR) {
    // Smooth Ratio
    // SW_TNR settings for current frame
    // SW_TNR settings for previous frame
    // Output
    uint32_t DB_enable_SW_TNR =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_swtnr.enable", 0);

    double RATIO_lo = 0;
    double RATIO_up = RATIO;

    RATIO_lo = 1.0 - RATIO_up;

    INTER_LOG_IF(DB_enable_SW_TNR,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    FOR_SW_TNR_ELEMENTS_INTPL(rSmoothSW_TNR, \
        rLowerSW_TNR, \
        rUpperSW_TNR, \
        RATIO_lo, RATIO_up, 1)

    // log
    if (DB_enable_SW_TNR) {
        FOR_SW_TNR_ELEMENTS_LOG(rSmoothSW_TNR, \
          rLowerSW_TNR, \
          rUpperSW_TNR, \
          RATIO_lo, RATIO_up, DB_enable_SW_TNR)
    }
}
