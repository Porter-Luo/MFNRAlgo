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
#define FOR_FW_MM_ELEMENTS_INTPL(a, b, c, d, e, f) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_GYRO_MV_TO_HMGF_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_INL_VAR_NONCONF_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_GYRO_MODE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_FMB_BLK_LVL_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_X0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_Y0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_X1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_Y1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_X2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_Y2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_OR_MEAN_MV_VAR_MULTI, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_RANSAC_ITER_MAX, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_RANSAC_ITER_MIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_RANSAC_STOP_INL_RTO_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_STILL_HMGF_INL_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_RANSAC_HMGF_INL_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_REPEC_HMGF_INL_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_CNT_LX0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_CNT_LX1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_CNT_HX0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_CNT_HX1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_RTO_LX0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_RTO_LX1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_RTO_HX0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_RTO_HX1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_INL_VAR_X0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_INL_VAR_X1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_GYRO_STILL_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_GYRO_MATCH_CLUSTER_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_RSV0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FW_ME_MM_RSV1, 1) \

// interpolation log
#define FOR_FW_MM_ELEMENTS_LOG(a, b, c, d, e, f) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_GYRO_MV_TO_HMGF_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_INL_VAR_NONCONF_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_GYRO_MODE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_FMB_BLK_LVL_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_X0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_X1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_Y1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_X2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_OR_ROUGH_MV_DIFF_Y2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_OR_MEAN_MV_VAR_MULTI) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_RANSAC_ITER_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_RANSAC_ITER_MIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_RANSAC_STOP_INL_RTO_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_STILL_HMGF_INL_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_RANSAC_HMGF_INL_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_REPEC_HMGF_INL_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_CNT_LX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_CNT_LX1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_CNT_HX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_CNT_HX1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_RTO_LX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_RTO_LX1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_RTO_HX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_CONF_INLIER_RTO_HX1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_INL_VAR_X0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_INL_VAR_X1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_GYRO_STILL_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_GYRO_MATCH_CLUSTER_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FW_ME_MM_RSV1) \

MVOID Tripod_Smooth_FW_MM(
                double RATIO,
                isp_fwmm_Param const& rUpperFW_MM,
                isp_fwmm_Param const& rLowerFW_MM,
                isp_fwmm_Param& rSmoothFW_MM) {
    // Smooth Ratio
    // FW_MM settings for current frame
    // FW_MM settings for previous frame
    // Output
    uint32_t DB_enable_FW_MM =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_fwmm.enable", 0);

    double RATIO_lo = 0;
    double RATIO_up = RATIO;

    RATIO_lo = 1.0 - RATIO_up;

    INTER_LOG_IF(DB_enable_FW_MM,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    FOR_FW_MM_ELEMENTS_INTPL(rSmoothFW_MM, \
        rLowerFW_MM, \
        rUpperFW_MM, \
        RATIO_lo, RATIO_up, 1)

    // log
    if (DB_enable_FW_MM) {
        FOR_FW_MM_ELEMENTS_LOG(rSmoothFW_MM, \
          rLowerFW_MM, \
          rUpperFW_MM, \
          RATIO_lo, RATIO_up, DB_enable_FW_MM)
    }
}

// interpolation core
#define FOR_FW_ME_CFG_BS_ELEMENTS_INTPL(a, b, c, d, e, f) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV1_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV2_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV3_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV4_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_RESP_THL_1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_RESP_THL_2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_DS16_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_BLK_LVL_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_RESP_SHIFT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_RESP_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_CENSUS_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_CENSUS_OFST, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV1_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV2_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV3_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV4_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV5_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV6_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV7_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_GAIN_LOG2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV1_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV1_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV2_LV, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV1_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV2_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV3_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV4_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV5_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV6_TH, 2, 65536) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV7_TH, 2, 65536) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_L0_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_L0_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_AC_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_AC_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_L1_STIL_SAD_STP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TCY_STR_LV5_L1_STIL_SAD_THL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_HARRIS_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_EDGE_NOISE_TOL_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_EDGE_MAX_NOISE_TOL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_CUR_HOR_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_CUR_VER_EDGE_RATIO, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_LUMA_CMPS_FUNC, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_LUMA_CMPS_COR_QUARTER, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_LUMA_CMPS_WT_BIN_TH1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_LUMA_CMPS_WT_BIN_TH2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_SORT_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_CAND_NUM_UP, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_MED_NZBLK_SEL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD2MVP_ANTINOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_HARRIS_CORN_FORCE, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_FORCE_HARRIS_RESP_VALUE, 2, 131072) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_VARIANCE_FORCE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FORCE_VARIANCE_VALUE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CORNER_LEVEL_FORCE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FORCE_CORNER_LEVEL_VALUE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_STILL_REGION_FORCE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FORCE_STILRGN_FCTR_VALUE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_COST_APL_THL_APPLY, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_COST_APL_STP_APPLY, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_COST_APL_THL_NAPPLY, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_COST_APL_STP_NAPPLY, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_COST_APL_APPLY_WT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_BLENDING_FORCE_MODE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_BLENDING_FORCE_WT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_H1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_H2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_H3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_H4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_H5, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_V1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_V2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_V3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_V4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RNDTBL_V5, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_MV_AVGCAND_DIFF_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_MV_RAND_X_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_MV_RAND_Y_GAIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_H1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_H2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_H3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_H4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_H5, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_V1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_V2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_V3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_V4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RNDTBL_V5, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_CENSUS_TH0, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_CENSUS_TH1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_CENSUS_TH2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_CENSUS_TH3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_VAR_LEVEL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_FLAT_BLK_VAR_LEVEL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_PROP_HISTOGRAM_MV_MARGIN_X, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_PROP_HISTOGRAM_MV_MARGIN_Y, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_CONSTANT_PNLTY, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_PROP_MV_PNLTY_LEVEL_SCALE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE0, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE5, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE6, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE7, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_CENSUS_TH0, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_CENSUS_TH1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_CENSUS_TH2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_CENSUS_TH3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_VAR_LEVEL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_FLAT_BLK_VAR_LEVEL, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_PROP_HISTOGRAM_MV_MARGIN_X, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_PROP_HISTOGRAM_MV_MARGIN_Y, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_CONSTANT_PNLTY, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_PROP_MV_PNLTY_LEVEL_SCALE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE0, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE5, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE6, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE7, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MAX_S0_TEMP_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MAX_TEMP_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MAX_SPAT_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_HIER_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ASSIST_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TEMP_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_S0_TEMP_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_NON_PROP_SPAT_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FLAT_BLK_SPAT_WEIGHT1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FLAT_BLK_SPAT_WEIGHT2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FLAT_BLK_SPAT_WEIGHT3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FLAT_BLK_SPAT_WEIGHT4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TEXTURE_BLK_SPAT_WEIGHT1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TEXTURE_BLK_SPAT_WEIGHT2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TEXTURE_BLK_SPAT_WEIGHT3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TEXTURE_BLK_SPAT_WEIGHT4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH0, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH1, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH2, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH3, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH4, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH5, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH6, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH7, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_WEIGHT_NORMALIZE, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_HIER_CAND_USED, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TEMP_WEIGHT_ADJUST_HIER, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SPAT_WEIGHT_ADJUST_HIER, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ADDITIONAL_WEIGHT_HIER, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_HIER_CAND_MARGIN_X, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_HIER_CAND_MARGIN_Y, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_NUM_HISTO_MV_USED, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_ASSIST_CAND_USED, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_TEMP_WEIGHT_ADJUST_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SPAT_WEIGHT_ADJUST_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ADDITIONAL_WEIGHT_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_ADDITIONAL_WEIGHT_SCALE1_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_ADDITIONAL_WEIGHT_SCALE2_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_ADDITIONAL_WEIGHT_SCALE3_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_HISTOGRAM_MV_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_MMG_DISTANCE_MARGIN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_DISTANCE_SCALE1_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_DISTANCE_SCALE2_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_PROP_DISTANCE_SCALE3_MMG, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_SAD_SUM_DENOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_AC_SAD_SUM_DENOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_SAD_SUM_DENOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_AC_SAD_SUM_DENOISE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_GMM_NORMAL_TRANSLATION_BLEND_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_GMM_NORMAL_EN, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_GMM_NORMAL_TRANSLATION_MVX, 2, 2048) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_GMM_NORMAL_TRANSLATION_MVY, 2, 512) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_GMM_NORMAL_TRANSLATION_BLEND_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_GMM_NORMAL_BLENDING_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_NORMAL_MV_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_NORMAL_MV_BLK_EDGE_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_NORMAL_MV_FIL_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_NORMAL_SAD_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_GMM_FORCE0_TRANSLATION_BLEND_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_GMM_FORCE0_EN, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_GMM_FORCE0_TRANSLATION_MVX, 2, 2048) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_GMM_FORCE0_TRANSLATION_MVY, 2, 512) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_GMM_FORCE0_TRANSLATION_BLEND_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_GMM_FORCE0_BLENDING_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_FORCE0_MV_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_FORCE0_MV_BLK_EDGE_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_FORCE0_MV_FIL_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_FORCE0_SAD_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_GMM_MMGMV_TRANSLATION_BLEND_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_GMM_MMGMV_EN, 2) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_GMM_MMGMV_TRANSLATION_MVX, 2, 2048) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_GMM_MMGMV_TRANSLATION_MVY, 2, 512) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_GMM_MMGMV_TRANSLATION_BLEND_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_GMM_MMGMV_BLENDING_WEIGHT, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MMGMV_MV_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MMGMV_MV_BLK_EDGE_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MMGMV_MV_FIL_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MMGMV_SAD_MAX, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_FIL_TH, 2) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_FIL_STEP, 2) \

// interpolation log
#define FOR_FW_ME_CFG_BS_ELEMENTS_LOG(a, b, c, d, e, f) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV1_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV1_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV2_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV2_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV3_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV3_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV4_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV4_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_RESP_THL_1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_RESP_THL_2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_DS16_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_BLK_LVL_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_RESP_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_RESP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_CENSUS_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_FMB_CENSUS_OFST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_VAR2CORNER_GAIN_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV1_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV2_LV) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV1_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV2_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV3_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV4_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV5_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV6_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV7_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_L0_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_L0_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L0_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_AC_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_AC_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_L1_STIL_SAD_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TCY_STR_LV5_L1_STIL_SAD_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_HARRIS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_EDGE_NOISE_TOL_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_EDGE_MAX_NOISE_TOL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_CUR_HOR_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_TCY_STR_LV5_L1_STIL_CUR_VER_EDGE_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_LUMA_CMPS_FUNC) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_LUMA_CMPS_COR_QUARTER) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_LUMA_CMPS_WT_BIN_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_LUMA_CMPS_WT_BIN_TH2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_SORT_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_CAND_NUM_UP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_MED_NZBLK_SEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD2MVP_ANTINOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_HARRIS_CORN_FORCE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FORCE_HARRIS_RESP_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_VARIANCE_FORCE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FORCE_VARIANCE_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CORNER_LEVEL_FORCE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FORCE_CORNER_LEVEL_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_STILL_REGION_FORCE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FORCE_STILRGN_FCTR_VALUE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_COST_APL_THL_APPLY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_COST_APL_STP_APPLY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_COST_APL_THL_NAPPLY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_COST_APL_STP_NAPPLY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_COST_APL_APPLY_WT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_BLENDING_FORCE_MODE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_BLENDING_FORCE_WT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_H1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_H2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_H3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_H4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_H5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_V1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_V2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_V3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_V4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RNDTBL_V5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_MV_AVGCAND_DIFF_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_MV_RAND_X_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_MV_RAND_Y_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_H1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_H2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_H3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_H4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_H5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_V1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_V2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_V3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_V4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RNDTBL_V5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_CENSUS_TH0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_CENSUS_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_CENSUS_TH2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_CENSUS_TH3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_PROP_TEXTURE_BLK_VAR_LEVEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_FLAT_BLK_VAR_LEVEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_PROP_HISTOGRAM_MV_MARGIN_X) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_PROP_HISTOGRAM_MV_MARGIN_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_CONSTANT_PNLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_PROP_MV_PNLTY_LEVEL_SCALE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE6) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PROP_MV_PNLTY_SCALE7) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_CENSUS_TH0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_CENSUS_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_CENSUS_TH2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_CENSUS_TH3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_PROP_TEXTURE_BLK_VAR_LEVEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_FLAT_BLK_VAR_LEVEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_PROP_HISTOGRAM_MV_MARGIN_X) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_PROP_HISTOGRAM_MV_MARGIN_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_CONSTANT_PNLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_PROP_MV_PNLTY_LEVEL_SCALE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE6) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PROP_MV_PNLTY_SCALE7) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MAX_S0_TEMP_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MAX_TEMP_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MAX_SPAT_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_HIER_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ASSIST_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TEMP_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_S0_TEMP_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_NON_PROP_SPAT_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FLAT_BLK_SPAT_WEIGHT1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FLAT_BLK_SPAT_WEIGHT2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FLAT_BLK_SPAT_WEIGHT3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FLAT_BLK_SPAT_WEIGHT4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TEXTURE_BLK_SPAT_WEIGHT1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TEXTURE_BLK_SPAT_WEIGHT2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TEXTURE_BLK_SPAT_WEIGHT3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TEXTURE_BLK_SPAT_WEIGHT4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH6) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MV_PNLTY_WEIGHT_TH7) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_WEIGHT_NORMALIZE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_HIER_CAND_USED) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TEMP_WEIGHT_ADJUST_HIER) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SPAT_WEIGHT_ADJUST_HIER) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ADDITIONAL_WEIGHT_HIER) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_HIER_CAND_MARGIN_X) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_HIER_CAND_MARGIN_Y) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_NUM_HISTO_MV_USED) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_ASSIST_CAND_USED) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_TEMP_WEIGHT_ADJUST_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SPAT_WEIGHT_ADJUST_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ADDITIONAL_WEIGHT_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_ADDITIONAL_WEIGHT_SCALE1_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_ADDITIONAL_WEIGHT_SCALE2_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_ADDITIONAL_WEIGHT_SCALE3_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_HISTOGRAM_MV_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_MMG_DISTANCE_MARGIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_DISTANCE_SCALE1_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_DISTANCE_SCALE2_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_PROP_DISTANCE_SCALE3_MMG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_SAD_SUM_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_AC_SAD_SUM_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_SAD_SUM_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_AC_SAD_SUM_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_GMM_NORMAL_TRANSLATION_BLEND_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_NORMAL_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_NORMAL_TRANSLATION_MVX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_NORMAL_TRANSLATION_MVY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_GMM_NORMAL_TRANSLATION_BLEND_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_NORMAL_BLENDING_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_NORMAL_MV_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_NORMAL_MV_BLK_EDGE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_NORMAL_MV_FIL_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_NORMAL_SAD_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_GMM_FORCE0_TRANSLATION_BLEND_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_FORCE0_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_FORCE0_TRANSLATION_MVX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_FORCE0_TRANSLATION_MVY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_GMM_FORCE0_TRANSLATION_BLEND_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_FORCE0_BLENDING_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_FORCE0_MV_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_FORCE0_MV_BLK_EDGE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_FORCE0_MV_FIL_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_FORCE0_SAD_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_GMM_MMGMV_TRANSLATION_BLEND_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_MMGMV_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_MMGMV_TRANSLATION_MVX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_MMGMV_TRANSLATION_MVY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_GMM_MMGMV_TRANSLATION_BLEND_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_GMM_MMGMV_BLENDING_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MMGMV_MV_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MMGMV_MV_BLK_EDGE_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MMGMV_MV_FIL_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MMGMV_SAD_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_FIL_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_FIL_STEP) \

MVOID Tripod_Smooth_FW_ME_CFG_BS(
                double RATIO,
                isp_fwmecfgbs_Param const& rUpperFW_ME_CFG_BS,
                isp_fwmecfgbs_Param const& rLowerFW_ME_CFG_BS,
                isp_fwmecfgbs_Param& rSmoothFW_ME_CFG_BS) {
    // Smooth Ratio
    // FW_ME_CFG_BS settings for current frame
    // FW_ME_CFG_BS settings for previous frame
    // Output
    uint32_t DB_enable_FW_ME_CFG_BS =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_fwmecfgbs.enable", 0);

    double RATIO_lo = 0;
    double RATIO_up = RATIO;

    RATIO_lo = 1.0 - RATIO_up;

    INTER_LOG_IF(DB_enable_FW_ME_CFG_BS,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    FOR_FW_ME_CFG_BS_ELEMENTS_INTPL(rSmoothFW_ME_CFG_BS, \
        rLowerFW_ME_CFG_BS, \
        rUpperFW_ME_CFG_BS, \
        RATIO_lo, RATIO_up, 1)

    // log
    if (DB_enable_FW_ME_CFG_BS) {
        FOR_FW_ME_CFG_BS_ELEMENTS_LOG(rSmoothFW_ME_CFG_BS, \
          rLowerFW_ME_CFG_BS, \
          rUpperFW_ME_CFG_BS, \
          RATIO_lo, RATIO_up, DB_enable_FW_ME_CFG_BS)
    }
}

// interpolation core
#define FOR_FW_ME_ELEMENTS_INTPL(a, b, c, d, e, f) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FB_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FB_HANDHELD_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, FB_GMM_MAPPING_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, AVG_SAD_OFFSET, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DURATION_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, DEGRADE_RATE, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, HIGH_MVVAR_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, BG_MVVAR_L_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, BG_MVVAR_M_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, BG_MVVAR_H_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, BG_MVVAR_THD_PLUS, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, WPE_BW_DECT_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, WPE_BW_RSV0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, WPE_BW_RSV1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, WPE_BW_RSV2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, WPE_BW_RSV3, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, WPE_BW_RSV4, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV3, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV4, 1) \

// interpolation log
#define FOR_FW_ME_ELEMENTS_LOG(a, b, c, d, e, f) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FB_MODE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FB_HANDHELD_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, FB_GMM_MAPPING_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, AVG_SAD_OFFSET) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DURATION_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, DEGRADE_RATE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, HIGH_MVVAR_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, BG_MVVAR_L_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, BG_MVVAR_M_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, BG_MVVAR_H_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, BG_MVVAR_THD_PLUS) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, WPE_BW_DECT_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, WPE_BW_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, WPE_BW_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, WPE_BW_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, WPE_BW_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, WPE_BW_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV4) \

MVOID Tripod_Smooth_FW_ME(
                double RATIO,
                isp_fwme_Param const& rUpperFW_ME,
                isp_fwme_Param const& rLowerFW_ME,
                isp_fwme_Param& rSmoothFW_ME) {
    // Smooth Ratio
    // FW_ME settings for current frame
    // FW_ME settings for previous frame
    // Output
    uint32_t DB_enable_FW_ME =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_fwme.enable", 0);

    double RATIO_lo = 0;
    double RATIO_up = RATIO;

    RATIO_lo = 1.0 - RATIO_up;

    INTER_LOG_IF(DB_enable_FW_ME,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    FOR_FW_ME_ELEMENTS_INTPL(rSmoothFW_ME, rLowerFW_ME, rUpperFW_ME, \
        RATIO_lo, RATIO_up, 1)

    // log
    if (DB_enable_FW_ME) {
        FOR_FW_ME_ELEMENTS_LOG(rSmoothFW_ME, rLowerFW_ME, rUpperFW_ME, \
          RATIO_lo, RATIO_up, DB_enable_FW_ME)
    }
}

// interpolation core
#define FOR_FW_ME_CFG_BI_ELEMENTS_INTPL(a, b, c, d, e, f) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SLK_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FNL_MV_FLT_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_SAD_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_EDGE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_FLT_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_RM_OTL_BYPASS, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_DLT_BYPASS, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_LPF_BYPASS, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_FORCE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_FORCE_VAL, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ZERO_CANDIDATE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_AVGE_CANDIDATE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_HIER_CANDIDATE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_PNLTY_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ADAPTIVE_ZERO_PNLTY_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ADAPTIVE_AVGE_PNLTY_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ADAPTIVE_TEMP_PNLTY_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ADAPTIVE_RAND_PNLTY_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_ADAPTIVE_HIER_PNLTY_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_COST_VAR_THL_SHIFT, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_COST_VAR_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_COST_VAR_STP, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_VAR_COR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_EDGE_PENLTY_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_SAD_COR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_AC_SAD_COR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_CENSUS_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RAND_SAD_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RND_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_RND_PENLTY_HARRIS_WT, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_AVG_PENLTY_CTRL_DIST, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_AVG_PENLTY_CTRL_FLAT, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_AVG_1ST_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_AVG_2ND_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_TMPR_SAD_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_TMPR_SAD_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_TMPR_2ND_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_HIER_SAD_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_HIER_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_MVPNLTY_SEL, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_MVPNLTY_CLIP_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_MVPNLTY_CLIP_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_COST_VAR_THL_SHIFT, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_COST_VAR_THL, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_COST_VAR_STP, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_VAR_COR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_EDGE_PENLTY_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_SAD_COR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_AC_SAD_COR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_CENSUS_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RAND_SAD_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RND_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_RND_PENLTY_HARRIS_WT, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_AVG_PENLTY_CTRL_DIST, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_AVG_PENLTY_CTRL_FLAT, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_AVG_1ST_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_AVG_2ND_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_TMPR_SAD_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_TMPR_SAD_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_TMPR_2ND_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_MVPNLTY_SEL, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_MVPNLTY_CLIP_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_MVPNLTY_CLIP_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_MV_AVGCAND_DIFF_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_MV_RAND_X_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_MV_RAND_Y_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_VER_SRCH_RNG, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_HOR_SRCH_RNG, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_VER_SRCH_RNG, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_HOR_SRCH_RNG, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MVP_MMG_VER_SRCH_RNG, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MVP_MMG_HOR_SRCH_RNG, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FMB_HIER_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_CLUSTER_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_FLAT_SCORE, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_OUTLIER_VAL, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_OUTLIER_SCOREX0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_OUTLIER_SCOREY0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_INLIER_SCOREX0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_INLIER_SCOREY0, 1) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_B, 1, 1024) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_B_X0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_B_Y0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_C1_X0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_C2_X0, 1) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_C1, 1, 1024) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_C1_Y0, 1) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_C2, 1, 1024) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_C2_Y0, 1) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_CSCORE, 1, 1024) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_D, 1, 1024) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_LCNF_D_Y0, 1) \
  DEC_1D_SIGN_CAL(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_DSCORE, 1, 1024) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_WD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_TH, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_EXT_THD0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_EXT_THD1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_EXT_THD2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_COP_THD0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_COP_THD1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_COP_THD2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_TH, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MV_STEP, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_OLT_CNT_TH, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_OLT_IDX_TH, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_DIL_CNT_TH, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_DIL_DST2ADJ_TH, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_DIL_DST1ADJ_TH, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_IDX2VAL_OFS, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_IDX2VAL_SLP, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FRM_LEV_HAR_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FRM_LEV_FMB_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_FRM_LEV_MV_VAR_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_OFS, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_MVIDX_BLD_WEIGHT, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_3, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_4, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_5, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_6, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_7, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_8, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_9, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_10, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_11, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_12, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_13, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_14, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_15, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_16, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_SAD_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_SAD_STEP, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_SAD_MVVAR_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_CONF_SAD_DOG, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_STEP_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_STEP_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_STEP_THD2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_STEP_THD3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_STEP_THD4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_THD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_THD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_THD2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_THD3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_SAD_THD4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_HAR_TH0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_HAR_TH1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_MIN_MVFLT_WT, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_FLT_TB_SEL, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_00, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_01, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_02, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_03, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_04, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_05, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_06, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_07, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_08, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_HARRIS_K, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_ZERO_SAD_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_TCY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_LOG2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_64, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_128, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_192, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_256, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_32, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_64, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_96, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_128, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_160, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_192, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_224, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L0_BLK_STILL_RGN_DENOISE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L0_BLK_DENOISE_EDGE_MATCH_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_HARRIS_K, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_ZERO_SAD_PENLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_TCY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_LOG2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_64, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_128, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_192, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_256, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_32, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_64, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_96, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_128, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_160, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_192, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_224, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_L1_BLK_STILL_RGN_DENOISE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, \
    ME_L1_BLK_DENOISE_EDGE_MATCH_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MV_CLUSTER_FMB_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MV_PNLTY_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_CAND_PNLTY, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_GLB_CONF_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_PNLTY_CLIP_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_SLK_SLOPE, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_SLK_X0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_MV_THD, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV0, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV1, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV2, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV3, 1) \
  DEC_1D_USIG_CAL(a, b, c, d, e, f, RSV4, 1) \

// interpolation log
#define FOR_FW_ME_CFG_BI_ELEMENTS_LOG(a, b, c, d, e, f) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SLK_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FNL_MV_FLT_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_SAD_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_FLT_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_RM_OTL_BYPASS) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_DLT_BYPASS) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_LPF_BYPASS) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_FORCE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_FORCE_VAL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ZERO_CANDIDATE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_AVGE_CANDIDATE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_HIER_CANDIDATE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_PNLTY_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ADAPTIVE_ZERO_PNLTY_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ADAPTIVE_AVGE_PNLTY_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ADAPTIVE_TEMP_PNLTY_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ADAPTIVE_RAND_PNLTY_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_ADAPTIVE_HIER_PNLTY_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_COST_VAR_THL_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_COST_VAR_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_COST_VAR_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_VAR_COR_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_EDGE_PENLTY_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_SAD_COR_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_AC_SAD_COR_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_CENSUS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RAND_SAD_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RND_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_RND_PENLTY_HARRIS_WT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_AVG_PENLTY_CTRL_DIST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_AVG_PENLTY_CTRL_FLAT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_AVG_1ST_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_AVG_2ND_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_TMPR_SAD_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_TMPR_SAD_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_TMPR_2ND_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_HIER_SAD_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_HIER_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_MVPNLTY_SEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_MVPNLTY_CLIP_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_MVPNLTY_CLIP_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_COST_VAR_THL_SHIFT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_COST_VAR_THL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_COST_VAR_STP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_VAR_COR_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_EDGE_PENLTY_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_SAD_COR_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_AC_SAD_COR_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_CENSUS_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RAND_SAD_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RND_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_RND_PENLTY_HARRIS_WT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_AVG_PENLTY_CTRL_DIST) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_AVG_PENLTY_CTRL_FLAT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_AVG_1ST_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_AVG_2ND_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_TMPR_SAD_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_TMPR_SAD_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_TMPR_2ND_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_MVPNLTY_SEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_MVPNLTY_CLIP_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_MVPNLTY_CLIP_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_MV_AVGCAND_DIFF_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_MV_RAND_X_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_MV_RAND_Y_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_VER_SRCH_RNG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_HOR_SRCH_RNG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_VER_SRCH_RNG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_HOR_SRCH_RNG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MVP_MMG_VER_SRCH_RNG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MVP_MMG_HOR_SRCH_RNG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FMB_HIER_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_CLUSTER_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_FLAT_SCORE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_OUTLIER_VAL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_OUTLIER_SCOREX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_OUTLIER_SCOREY0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_INLIER_SCOREX0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_INLIER_SCOREY0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_B) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_B_X0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_B_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_C1_X0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_C2_X0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_C1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_C1_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_C2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_C2_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_CSCORE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_D) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_D_Y0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_LCNF_SLOPE_DSCORE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_WD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_EXT_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_EXT_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_EXT_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_COP_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_COP_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_BLK_EDGE_COP_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MV_STEP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_OLT_CNT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_OLT_IDX_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_DIL_CNT_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_DIL_DST2ADJ_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_DIL_DST1ADJ_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_IDX2VAL_OFS) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_IDX2VAL_SLP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FRM_LEV_HAR_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FRM_LEV_FMB_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_FRM_LEV_MV_VAR_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_OFS) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_MVIDX_BLD_WEIGHT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_6) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_7) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_8) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_9) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_10) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_11) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_12) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_13) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_14) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_15) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_HARRIS_LUT_16) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_SAD_TH) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_SAD_STEP) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_SAD_MVVAR_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_CONF_SAD_DOG) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_STEP_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_STEP_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_STEP_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_STEP_THD3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_STEP_THD4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_THD0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_THD1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_THD2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_THD3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_SAD_THD4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_HAR_TH0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_HAR_TH1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_MIN_MVFLT_WT) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_FLT_TB_SEL) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_00) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_01) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_02) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_03) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_04) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_05) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_06) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_07) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_BLD_SLF_WT_08) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_PNLTY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_HARRIS_K) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_ZERO_SAD_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_TCY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_64) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_128) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_192) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_VAR_SLK_256) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_32) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_64) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_96) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_128) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_160) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_192) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_224) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_DENOISE_RESP_SLK_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L0_BLK_STILL_RGN_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L0_BLK_DENOISE_EDGE_MATCH_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_PNLTY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_HARRIS_K) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_ZERO_SAD_PENLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_TCY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_LOG2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_64) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_128) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_192) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_VAR_SLK_256) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_32) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_64) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_96) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_128) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_160) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_192) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_224) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_DENOISE_RESP_SLK_MAX) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_L1_BLK_STILL_RGN_DENOISE_EN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, \
    ME_L1_BLK_DENOISE_EDGE_MATCH_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MV_CLUSTER_FMB_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MV_PNLTY_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_CAND_PNLTY) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_GLB_CONF_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_PNLTY_CLIP_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_SLK_SLOPE) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_SLK_X0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_MV_THD) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV4) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV5) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV6) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV7) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV8) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV9) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV10) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV11) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV12) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, ME_MMG_MATCH_SAD_THD_LV13) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV0) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV1) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV2) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV3) \
  DEC_1D_PARM_LOG(a, b, c, d, e, f, RSV4) \

MVOID Tripod_Smooth_FW_ME_CFG_BI(
                double RATIO,
                isp_fwmecfgbi_Param const& rUpperFW_ME_CFG_BI,
                isp_fwmecfgbi_Param const& rLowerFW_ME_CFG_BI,
                isp_fwmecfgbi_Param& rSmoothFW_ME_CFG_BI) {
    // Smooth Ratio
    // FW_ME_CFG_BI settings for current frame
    // FW_ME_CFG_BI settings for previous frame
    // Output
    uint32_t DB_enable_FW_ME_CFG_BI =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_fwmecfgbi.enable", 0);

    double RATIO_lo = 0;
    double RATIO_up = RATIO;

    RATIO_lo = 1.0 - RATIO_up;

    INTER_LOG_IF(DB_enable_FW_ME_CFG_BI,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    FOR_FW_ME_CFG_BI_ELEMENTS_INTPL(rSmoothFW_ME_CFG_BI, \
        rLowerFW_ME_CFG_BI, \
        rUpperFW_ME_CFG_BI, \
        RATIO_lo, RATIO_up, 1)

    // log
    if (DB_enable_FW_ME_CFG_BI) {
        FOR_FW_ME_CFG_BI_ELEMENTS_LOG(rSmoothFW_ME_CFG_BI, \
          rLowerFW_ME_CFG_BI, \
          rUpperFW_ME_CFG_BI, \
          RATIO_lo, RATIO_up, DB_enable_FW_ME_CFG_BI)
    }
}
