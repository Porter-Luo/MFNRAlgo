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
#define FOR_DM_ELEMENTS_INTPL(a, b, c, d, e, f) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_SCDG_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CD_KNL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CDG_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CDG_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CDG_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CD_SLC, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CD_SLL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_L0_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_L0_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HL_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_L1_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_L1_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_L2_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_L2_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_DN_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LM_Y0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LM_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LM_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LM_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LM_Y4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LM_Y5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_SL_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_SL_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_SL_HR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_SL_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HT_GN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HT_GN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HD_GN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HD_GN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CORE_TH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_XTK_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_XTK_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_XTK_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_N0_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_N1_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_N2_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_N0_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_N1_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_N2_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_NSL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_NGR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HA_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H1_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H2_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H3_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HI_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CORE_TH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H1_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H1_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H2_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H2_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H3_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_H3_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HSLR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HSLL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_OV_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_UN_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_CLIP_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_P1_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_P1_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LR_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HFRB_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HD_GN3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_P1_BLD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_P2_CLIP, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_SPARE_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_SPARE_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LPG_LTH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LPG_GTH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_INT_CDTH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_INT_LTH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HNEG_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HPOS_GN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LMT_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LMT_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_LMT_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_RCDM_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HFD_DGRD_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HFD_DGRD_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HFD_CDG_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HFD_CDG_SL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HFD_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DM_HFD_CCG_TH, 0) \

// interpolation log
#define FOR_DM_ELEMENTS_LOG(a, b, c, d, e, f) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_SCDG_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CD_KNL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CDG_RAT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CDG_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CDG_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CD_SLC) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CD_SLL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_L0_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_L0_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HL_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_L1_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_L1_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_L2_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_L2_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_DN_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LM_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LM_Y1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LM_Y2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LM_Y3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LM_Y4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LM_Y5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_SL_Y1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_SL_Y2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_SL_HR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_SL_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HT_GN1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HT_GN2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HD_GN1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HD_GN2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CORE_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_XTK_RAT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_XTK_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_XTK_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_N0_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_N1_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_N2_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_N0_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_N1_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_N2_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_NSL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_NGR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HA_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H1_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H2_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H3_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HI_RAT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CORE_TH2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H1_LWB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H1_UPB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H2_LWB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H2_UPB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H3_LWB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_H3_UPB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HSLR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HSLL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_OV_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_UN_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_CLIP_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_P1_LWB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_P1_UPB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LR_RAT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HFRB_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HD_GN3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_P1_BLD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_P2_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_SPARE_2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_SPARE_3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LPG_LTH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LPG_GTH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_INT_CDTH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_INT_LTH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HNEG_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HPOS_GN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LMT_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LMT_LWB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_LMT_UPB) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_RCDM_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HFD_DGRD_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HFD_DGRD_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HFD_CDG_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HFD_CDG_SL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HFD_STR) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DM_HFD_CCG_TH) \

MVOID Tripod_Smooth_DM(
                double RATIO,
                isp_dm_Param const& rUpperDM,
                isp_dm_Param const& rLowerDM,
                isp_dm_Param& rSmoothDM) {
    // Smooth Ratio
    // DM settings for current frame
    // DM settings for previous frame
    // Output
    uint32_t DB_enable_DM =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_dm.enable", 0);

    double RATIO_lo = 0;
    double RATIO_up = RATIO;

    RATIO_lo = 1.0 - RATIO_up;

    INTER_LOG_IF(DB_enable_DM,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    FOR_DM_ELEMENTS_INTPL(rSmoothDM, rLowerDM, rUpperDM, \
        RATIO_lo, RATIO_up, 1)

    // log
    if (DB_enable_DM) {
        FOR_DM_ELEMENTS_LOG(rSmoothDM, rLowerDM, rUpperDM, \
          RATIO_lo, RATIO_up, DB_enable_DM)
    }
}
