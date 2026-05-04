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

#include <isp_interpolation_comm.h>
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
#include <temporal_smooth_history.h>
#include <isp_feature.h>
#include <utilSystrace.h>
//  #include <mtkcam/utils/imgbuf/IImageBuffer.h>
//  #include <mtkcam/utils/imgbuf/IIonImageBufferHeap.h>
#include <isphalimp/utils/Properties.h>  //  mtk::isphal::GET_PROP
#include <isphal/IspControls.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "BasicModule/auto/isp/isp_db_Type.h"

//   "return value": Interpolated register value
//   "ISO":          ISO value of current image
//   "ISOpre":       A pre-defined ISO (100, 200, 400, ...) who is the cloeset
//   but smaller than or equal to "ISO"
//   "ISOpos":       A pre-defined ISO (100, 200, 400, ...) who is the cloeset
//   but larger than or equal to "ISO"
//   "PARAMpre":     Corresponding register value from "ISOpre"
//   "PARAMpos":     Corresponding register value from "ISOpos"
//   "Method:        0 for linear interpolation, 1 for closest one

MINT32 InterParam1D(double Ratio_Lo,
         double Ratio_Up,
         MINT32 PARAMpre,
         MINT32 PARAMpos,
         MINT32 Method) {
  MINT32 InterPARAM = 0;
  // double temp = 0.0;

  switch (Method) {
    case 1: {
      if (Ratio_Lo > Ratio_Up) {
        InterPARAM = PARAMpre;
      } else {
        InterPARAM = PARAMpos;
      }
      break;
    }
    case 0: {
      if (PARAMpre == PARAMpos) {
          InterPARAM = PARAMpre;
          break;
      }
      double temp = (Ratio_Lo * PARAMpre + Ratio_Up * PARAMpos);
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
    }
    default:
      InterPARAM = PARAMpre;
      break;
  }

  return InterPARAM;
}

MINT32 InterParam2D(double RATIO_ISO_lo,
         double RATIO_ISO_up,
         double RATIO_Zoom_lo,
         double RATIO_Zoom_up,
         MINT32 PARAM_L_L,
         MINT32 PARAM_L_U,
         MINT32 PARAM_U_L,
         MINT32 PARAM_U_U,
         MINT32 Method) {
  MINT32 InterPARAM = 0;
  // double tempZoom_L = 0.0;
  // double tempZoom_U = 0.0;
  // double temp = 0.0;

  switch (Method) {
    case 5: {
        if (RATIO_Zoom_lo > RATIO_Zoom_up) {
          if (RATIO_ISO_lo > RATIO_ISO_up) {
            InterPARAM = PARAM_L_L;
          } else {
            InterPARAM = PARAM_U_L;
          }
        } else {
        if (RATIO_ISO_lo > RATIO_ISO_up) {
          InterPARAM = PARAM_L_U;
        } else {
          InterPARAM = PARAM_U_U;
        }
      }
      break;
    }
    case 4: {
      if ((PARAM_L_L == PARAM_L_U) && (PARAM_L_U == PARAM_U_L) &&
          (PARAM_U_L == PARAM_U_U)) {
          InterPARAM = PARAM_L_L;
          break;
      }
      double tempZoom_L = (RATIO_ISO_lo * PARAM_L_L + RATIO_ISO_up * PARAM_U_L);
      double tempZoom_U = (RATIO_ISO_lo * PARAM_L_U + RATIO_ISO_up * PARAM_U_U);
      double temp = (RATIO_Zoom_lo * tempZoom_L + RATIO_Zoom_up * tempZoom_U);
/*
      double temp = (Ratio_L_L * PARAM_L_L + Ratio_L_U * PARAM_L_U +
         Ratio_U_L * PARAM_U_L + Ratio_U_U * PARAM_U_U);
*/
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
    }
    default:
      InterPARAM = PARAM_L_L;
      break;
  }

  return InterPARAM;
}

MFLOAT InterFloatParam1D(double Ratio_Lo,
         double Ratio_Up,
         MFLOAT PARAMpre,
         MFLOAT PARAMpos,
         MINT32 Method) {
  MFLOAT InterPARAM = 0;
  // double temp = 0.0;

  switch (Method) {
    case 1: {
      if (Ratio_Lo > Ratio_Up) {
        InterPARAM = PARAMpre;
      } else {
        InterPARAM = PARAMpos;
      }
      break;
    }
    case 0: {
      if (PARAMpre == PARAMpos) {
          InterPARAM = PARAMpre;
          break;
      }
      double temp = (Ratio_Lo * PARAMpre + Ratio_Up * PARAMpos);
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
    }
    default:
      InterPARAM = PARAMpre;
      break;
  }

  return InterPARAM;
}

MFLOAT InterFloatParam2D(double RATIO_ISO_lo,
         double RATIO_ISO_up,
         double RATIO_Zoom_lo,
         double RATIO_Zoom_up,
         MFLOAT PARAM_L_L,
         MFLOAT PARAM_L_U,
         MFLOAT PARAM_U_L,
         MFLOAT PARAM_U_U,
         MINT32 Method) {
  MFLOAT InterPARAM = 0;
  // double tempZoom_L = 0.0;
  // double tempZoom_U = 0.0;
  // double temp = 0.0;

  switch (Method) {
    case 5: {
        if (RATIO_Zoom_lo > RATIO_Zoom_up) {
          if (RATIO_ISO_lo > RATIO_ISO_up) {
            InterPARAM = PARAM_L_L;
          } else {
            InterPARAM = PARAM_U_L;
          }
        } else {
        if (RATIO_ISO_lo > RATIO_ISO_up) {
          InterPARAM = PARAM_L_U;
        } else {
          InterPARAM = PARAM_U_U;
        }
      }
      break;
    }
    case 4: {
      if ((PARAM_L_L == PARAM_L_U) && (PARAM_L_U == PARAM_U_L) &&
          (PARAM_U_L == PARAM_U_U)) {
          InterPARAM = PARAM_L_L;
          break;
      }
      double tempZoom_L = (RATIO_ISO_lo * PARAM_L_L + RATIO_ISO_up * PARAM_U_L);
      double tempZoom_U = (RATIO_ISO_lo * PARAM_L_U + RATIO_ISO_up * PARAM_U_U);
      double temp = (RATIO_Zoom_lo * tempZoom_L + RATIO_Zoom_up * tempZoom_U);
/*
      double temp = (Ratio_L_L * PARAM_L_L + Ratio_L_U * PARAM_L_U +
         Ratio_U_L * PARAM_U_L + Ratio_U_U * PARAM_U_U);
*/
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
    }
    default:
      InterPARAM = PARAM_L_L;
      break;
  }

  return InterPARAM;
}

double InterDoubleParam1D(double Ratio_Lo,
         double Ratio_Up,
         double PARAMpre,
         double PARAMpos,
         MINT32 Method) {
  double InterPARAM = 0;
  // double temp = 0.0;

  switch (Method) {
    case 1: {
      if (Ratio_Lo > Ratio_Up) {
        InterPARAM = PARAMpre;
      } else {
        InterPARAM = PARAMpos;
      }
      break;
    }
    case 0: {
      if (PARAMpre == PARAMpos) {
          InterPARAM = PARAMpre;
          break;
      }
      double temp = (Ratio_Lo * PARAMpre + Ratio_Up * PARAMpos);
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
    }
    default:
      InterPARAM = PARAMpre;
      break;
  }

  return InterPARAM;
}

double InterDoubleParam2D(double RATIO_ISO_lo,
         double RATIO_ISO_up,
         double RATIO_Zoom_lo,
         double RATIO_Zoom_up,
         double PARAM_L_L,
         double PARAM_L_U,
         double PARAM_U_L,
         double PARAM_U_U,
         MINT32 Method) {
  double InterPARAM = 0;
  // double tempZoom_L = 0.0;
  // double tempZoom_U = 0.0;
  // double temp = 0.0;

  switch (Method) {
    case 5: {
        if (RATIO_Zoom_lo > RATIO_Zoom_up) {
          if (RATIO_ISO_lo > RATIO_ISO_up) {
            InterPARAM = PARAM_L_L;
          } else {
            InterPARAM = PARAM_U_L;
          }
        } else {
        if (RATIO_ISO_lo > RATIO_ISO_up) {
          InterPARAM = PARAM_L_U;
        } else {
          InterPARAM = PARAM_U_U;
        }
      }
      break;
    }
    case 4: {
      if ((PARAM_L_L == PARAM_L_U) && (PARAM_L_U == PARAM_U_L) &&
          (PARAM_U_L == PARAM_U_U)) {
          InterPARAM = PARAM_L_L;
          break;
      }
      double tempZoom_L = (RATIO_ISO_lo * PARAM_L_L + RATIO_ISO_up * PARAM_U_L);
      double tempZoom_U = (RATIO_ISO_lo * PARAM_L_U + RATIO_ISO_up * PARAM_U_U);
      double temp = (RATIO_Zoom_lo * tempZoom_L + RATIO_Zoom_up * tempZoom_U);
/*
      double temp = (Ratio_L_L * PARAM_L_L + Ratio_L_U * PARAM_L_U +
         Ratio_U_L * PARAM_U_L + Ratio_U_U * PARAM_U_U);
*/
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
    }
    default:
      InterPARAM = PARAM_L_L;
      break;
  }

  return InterPARAM;
}

double InterParam3D(
    double RATIO_ISO_lo,
    double RATIO_ISO_up,
    double RATIO_Zoom_lo,
    double RATIO_Zoom_up,
    double RATIO_Gain_lo,
    double RATIO_Gain_up,
    MINT32 PARAM_L_L_L,
    MINT32 PARAM_L_U_L,
    MINT32 PARAM_U_L_L,
    MINT32 PARAM_U_U_L,
    MINT32 PARAM_L_L_U,
    MINT32 PARAM_L_U_U,
    MINT32 PARAM_U_L_U,
    MINT32 PARAM_U_U_U,
    MINT32 Method) {
  MINT32 InterPARAM = 0;

  switch (Method) {
    case 1:
    case 5:
    case 7: {
        if (RATIO_Gain_lo > RATIO_Gain_up) {
          if (RATIO_Zoom_lo > RATIO_Zoom_up) {
            if (RATIO_ISO_lo > RATIO_ISO_up) {
              InterPARAM = PARAM_L_L_L;
            } else {
              InterPARAM = PARAM_U_L_L;
            }
          } else {
            if (RATIO_ISO_lo > RATIO_ISO_up) {
              InterPARAM = PARAM_L_U_L;
            } else {
              InterPARAM = PARAM_U_U_L;
            }
          }
      } else {
          if (RATIO_Zoom_lo > RATIO_Zoom_up) {
            if (RATIO_ISO_lo > RATIO_ISO_up) {
              InterPARAM = PARAM_L_L_U;
            } else {
              InterPARAM = PARAM_U_L_U;
            }
          } else {
            if (RATIO_ISO_lo > RATIO_ISO_up) {
              InterPARAM = PARAM_L_U_U;
            } else {
              InterPARAM = PARAM_U_U_U;
            }
          }
      }
      break;
    }
    case 0:
    case 4:
    case 8: {
      if ((PARAM_L_L_L == PARAM_L_U_L) && (PARAM_L_U_L == PARAM_U_L_L) &&
          (PARAM_U_L_L == PARAM_U_U_L) && (PARAM_U_U_L == PARAM_L_L_U) &&
          (PARAM_L_L_U == PARAM_L_U_U) && (PARAM_L_U_U == PARAM_U_L_U) &&
          (PARAM_U_L_U == PARAM_U_U_U)) {
          InterPARAM = PARAM_L_L_L;
          break;
      }
      double tempZoom_LL = \
        (RATIO_ISO_lo * PARAM_L_L_L + RATIO_ISO_up * PARAM_U_L_L);
      double tempZoom_UL = \
        (RATIO_ISO_lo * PARAM_L_U_L + RATIO_ISO_up * PARAM_U_U_L);
      double tempZoom_LU = \
        (RATIO_ISO_lo * PARAM_L_L_U + RATIO_ISO_up * PARAM_U_L_U);
      double tempZoom_UU = \
        (RATIO_ISO_lo * PARAM_L_U_U + RATIO_ISO_up * PARAM_U_U_U);
      double tempL = \
        (RATIO_Zoom_lo * tempZoom_LL + RATIO_Zoom_up * tempZoom_UL);
      double tempU = \
        (RATIO_Zoom_lo * tempZoom_LU + RATIO_Zoom_up * tempZoom_UU);

      double temp = (RATIO_Gain_lo * tempL + RATIO_Gain_up * tempU);
      InterPARAM = (temp > 0) ? (MINT32)(temp + 0.5) : (MINT32)(temp - 0.5);
      break;
    }
    default:
      InterPARAM = PARAM_L_L_L;
      break;
  }

  return InterPARAM;
}

MINT32 InterCalculateLUTSP(MINT32 X0,
          MINT32 X1,
          MINT32 Y0,
          MINT32 Y1,
          MINT32 slope_base,
          MINT32 max_slope,
          MINT32 min_slope) {
  MINT32 slope;
  MINT32 dividor = X1 - X0;
  // dividor = (dividor > 1) ? dividor : 1;

  double slope_d = (dividor == 0 ? 0.0 : \
     static_cast<double>((Y1 - Y0) * slope_base) / dividor);
  if (slope_d > 0.0) {
    slope = (MINT32)(slope_d + 0.5);
  } else {
    slope = (MINT32)(slope_d - 0.5);
  }

  slope = (slope > max_slope) ? max_slope : slope;
  slope = (slope < min_slope) ? min_slope : slope;

  return slope;
}

MINT32 InterConvert2Neg(MINT32 Input, MINT32 Range) {
  MINT32 value = 0;
  if (Input < Range / 2) {
    value = Input;
  } else {
    value = Input - Range;
  }

  return value;
}

MINT32 InterConvert2Pos(MINT32 Input, MINT32 Range) {
  MINT32 value = 0;
  if (Input >= 0) {
    value = Input;
  } else {
    value = Input + Range;
  }

  return value;
}

void print_Inter1dParamLog(const char *reg_name,
    int out, int lo, int up) {
    do {
       INTER_LOGD("%s[S,L,U] = %d, %d, %d\n",
           reg_name, out, lo, up);
    } while (0);
}

void print_Inter2dParamLog(const char *reg_name,
    int out, int ll, int ul, int lu, int uu) {
    do {
       INTER_LOGD("%s[S,LL,UL,LU,UU] = %d, %d, %d, %d, %d\n",
           reg_name, out, ll, ul, lu, uu);
    } while (0);
}

void print_InterFloat1dParamLog(const char *reg_name,
    MFLOAT out, MFLOAT lo, MFLOAT up) {
    do {
      INTER_LOGD("%s[S,L,U] = %.2f, %.2f, %.2f\n",  \
        reg_name, out, lo, up); \
    } while (0);
}

void print_InterFloat2dParamLog(const char *reg_name,
    MFLOAT out, MFLOAT ll, MFLOAT ul, MFLOAT lu, MFLOAT uu) {
    do {
       INTER_LOGD("%s[S,LL,UL,LU,UU] = %.2f, %.2f, %.2f, %.2f, %.2f\n",
           reg_name, out, ll, ul, lu, uu);
    } while (0);
}

void print_InterDouble1dParamLog(const char *reg_name,
    double out, double lo, double up) {
    do {
      INTER_LOGD("%s[S,L,U] = %.4lf, %.4lf, %.4lf\n",  \
        reg_name, out, lo, up); \
    } while (0);
}

void print_InterDouble2dParamLog(const char *reg_name,
    double out, double ll, double ul, double lu, double uu) {
    do {
       INTER_LOGD("%s[S,LL,UL,LU,UU] = %.4lf, %.4lf, %.4lf, %.4lf, %.4lf\n",
           reg_name, out, ll, ul, lu, uu);
    } while (0);
}

#define INTPL_3DLOG_STRING \
  "%s[S,LLL,ULL,LUL,UUL,LLU,ULU,LUU,UUU]= %d, %d, %d, %d, %d, %d, %d, %d, %d\n"

void print_Inter3dParamLog(const char *reg_name,
    int out, int lll, int ull, int lul, int uul,
    int llu, int ulu, int luu, int uuu) {
    do {
       INTER_LOGD(INTPL_3DLOG_STRING,
           reg_name, out, lll, ull, lul, uul, llu, ulu, luu, uuu);
    } while (0);
}

#define N7bit 128
#define N8bit 256
#define N10bit 1024
#define N12bit 4096

#define RatioTableSize 17

MVOID Smooth_TONEGAIN(
  void* tonegainInfo,  // input
  tone_gain_output& rOutputToneGain) {  // Output
    int32_t DB_debug_ToneGain =
        mtk::isphal::GET_PROP
        ("vendor.debug.smooth_ToneGain.debug", -1);
    uint32_t DB_enable_ToneGain =
        mtk::isphal::GET_PROP
        ("vendor.debug.smooth_ToneGain.enable", 0);

  if (tonegainInfo == nullptr) {
    INTER_LOG_IF(DB_enable_ToneGain, \
      "Error infor: tonegain information = nullptr");
    return;
  }

    unsigned int i = 0, j = 0;
    MINT32 *p = reinterpret_cast<MINT32 *>(tonegainInfo);
    MINT32 hist_size  = *p++;
    MINT32 gma_size   = *p++;
    MINT32 curve_size = *p++;
    MINT32 *luma_histg = p;
    MINT32 *tncs_gamma = luma_histg + hist_size;
    MINT32 *gtm_curvey = tncs_gamma + gma_size;

    int iTmp = 0;
    int luma_hist_10[N10bit] = {};
    int luma_hist_10_NEW[N10bit] = {};
    int luma_hist_12[N12bit] = {};

    // gtm curve from Log domain to linear
    // Y = 10 ^ (( X * 3699 / 4095 ) / 1024 ), using gtm curve input to  X
    if (curve_size != RatioTableSize) {
        INTER_LOG_IF(DB_enable_ToneGain, \
                     "[%s():%d] curve_size = %d\n", \
                     __FUNCTION__, __LINE__, \
                     curve_size);
        return;
    }

    // inverse to linear
    // luma hist 7bit shift to 10 bit
    for (i = 0; i < N7bit; i++) {
        luma_hist_10[i * 8] = luma_histg[i];
    }

    // inverse gamma
    for (i = 0, j = 0, iTmp = 0; i < N10bit; i++) {
        // i is hist index
        iTmp = iTmp + luma_hist_10[i];
        if (i == tncs_gamma[j]) {
            luma_hist_10_NEW[i] = iTmp;
            iTmp = 0;
            j++;
        }
    }

    static struct {
        int y;
        int x;
        double ratio;
    } fRatioTable[RatioTableSize] = {
        {   0,    1, 1.00},
        { 256,    2, 1.00},
        { 512,    3, 1.00},
        { 768,    5, 1.00},
        {1024,    8, 1.00},
        {1280,   13, 1.00},
        {1536,   23, 1.00},
        {1792,   38, 1.00},
        {2048,   64, 1.00},
        {2304,  108, 1.00},
        {2560,  181, 1.00},
        {2816,  305, 1.00},
        {3119,  513, 1.10},
        {3446,  862, 1.27},
        {3713, 1451, 1.30},
        {3905, 2440, 1.14},
        {4095, 4095, 1.00}
    };

    for (i = 0; i < RatioTableSize; i++) {
        int adiff = abs(fRatioTable[i].y - gtm_curvey[i]);
        if (adiff != 0 && adiff > 64) {
            double y;
            y = (pow(10, \
                ((static_cast<double>(gtm_curvey[i]) * 3699 / 4095) \
                / 1024)));
            INTER_LOG_IF(DB_enable_ToneGain, \
              "[%s():%d] update ratio[%d][%4d->%4d]\n", \
              __FUNCTION__, __LINE__, \
              i, fRatioTable[i].y, gtm_curvey[i]);
            fRatioTable[i].ratio = y / fRatioTable[i].x;
            fRatioTable[i].y = gtm_curvey[i];
        }
    }

    // Tone Gain
    for (i = 0; i < N10bit; i++) {
        unsigned int idx12 = i * 4;
        // idx12 = idx12 <  N12bit-1 ? idx12 : N12bit-1;
        luma_hist_12[idx12] = luma_hist_10_NEW[i];
    }

    int a_value = 0;
    double TotalPixelRatio = 0.0;
    int TotalPixelNumber = 0;
    int iAvgToneGain = 0;
    double fMaxToneGain = 0.0;

    int iMaxToneGain = 0;
    int iFinallyToneGain = 0;
    int wmax = 100;
    int w = 50;

    for (i = 0, j = 0; i < N12bit && j < RatioTableSize; i++) {
        iTmp = iTmp + luma_hist_12[i];
        if (i == a_value) {
            if (fMaxToneGain < fRatioTable[j].ratio) {
                fMaxToneGain = fRatioTable[j].ratio;
            }
            TotalPixelRatio = TotalPixelRatio + (fRatioTable[j].ratio * iTmp);

            a_value = a_value + 256;
            iTmp = 0;
            j = j < RatioTableSize-2 ? j+1 : RatioTableSize-1;
        }
        TotalPixelNumber = TotalPixelNumber + luma_hist_12[i];
    }

    iAvgToneGain = static_cast<int>(TotalPixelRatio / TotalPixelNumber);
    iMaxToneGain = static_cast<int>(fMaxToneGain);

    wmax = 100;
    w = 50;

    iFinallyToneGain = static_cast<int>((iMaxToneGain * (wmax - w)) + \
                                        (iAvgToneGain * (w))) / wmax;

    INTER_LOG_IF(DB_enable_ToneGain, \
      "[%s():%d] TotalRatio = %f, TotalPixel=%d, iAvgGain=%d, iMaxGain=%d\n", \
      __FUNCTION__, __LINE__, \
      TotalPixelRatio, TotalPixelNumber, \
      iAvgToneGain, iMaxToneGain);

    if (iFinallyToneGain > iMaxToneGain) {
        iFinallyToneGain = iMaxToneGain;
    }

    if (DB_debug_ToneGain == -1) {
        if (iFinallyToneGain < 0) {
            iFinallyToneGain = 0;
        }
        if (iFinallyToneGain > 3) {
            iFinallyToneGain = 3;
        }
        rOutputToneGain.u4ToneGain = iFinallyToneGain * 5;
    } else if (DB_debug_ToneGain >= 0) {
        rOutputToneGain.u4ToneGain = DB_debug_ToneGain;
    } else {
        rOutputToneGain.u4ToneGain = iFinallyToneGain;
    }

    INTER_LOG_IF(DB_enable_ToneGain, \
        "[%s():%d] output: ToneGain = %d\n", \
        __FUNCTION__, __LINE__, \
        rOutputToneGain.u4ToneGain);
}

//  ISP7sp interpolation function
#if 1
MVOID ISP_INTERPOLATION(
        EModuleDB_T module,
        void* interpInfo,
        void* output,
        bool is_3d_intpl) {
  #if 0
  INTER_LOGD("ISP_INTERPOLATION(%d) EModuleDB_EE:%d\n", \
      (MINT32)module, (MINT32)EModuleDB_EE);
  #endif
  if (interpInfo == NULL) {
    INTER_LOGE("Error info: interpolation information = nullptr");
    return;
  }
  if (output == NULL) {
    INTER_LOGE("Error info: interpolation output = nullptr");
    return;
  }

  switch (module) {
/*
    case EModuleDB_AIISP_ISO_FEFM: {
     #ifndef AIISP_ISO_FEFM_USE_META_BUFFER
      _SMOOTH_INTPL(AIISP_ISO_FEFM_interpInfo_T, \
        isp_aiispisofefm_Param, \
        Smooth_AIISP_ISO_FEFM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AIISP_ISO_FEFM, AIISP_ISO_FEFM_interpInfo_T, \
        isp_aiispisofefm_Param, \
        Smooth_AIISP_ISO_FEFM, \
        interpInfo, output)
     #endif
      break;
      }
    case EModuleDB_AIISP_ISO_SWME: {
     #ifndef AIISP_ISO_SWME_USE_META_BUFFER
      _SMOOTH_INTPL(AIISP_ISO_SWME_interpInfo_T, \
        isp_aiispisoswme_Param, \
        Smooth_AIISP_ISO_SWME, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AIISP_ISO_SWME, AIISP_ISO_SWME_interpInfo_T, \
        isp_aiispisoswme_Param, \
        Smooth_AIISP_ISO_SWME, \
        interpInfo, output)
     #endif
      break;
      }
*/
    case EModuleDB_AIISP_EV: {
     #ifndef AIISP_EV_USE_META_BUFFER
      _SMOOTH_INTPL(AIISP_EV_interpInfo_T, \
        isp_aiispev_Param, \
        Smooth_AIISP_EV, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AIISP_EV, AIISP_EV_interpInfo_T, \
        isp_aiispev_Param, \
        Smooth_AIISP_EV, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_AIISP_ISO_APU_Part1: {
     #ifndef AIISP_ISO_APU_Part1_USE_META_BUFFER
      _SMOOTH_INTPL(AIISP_ISO_APU_Part1_interpInfo_T, \
        isp_aiispisoapupart1_Param, \
        Smooth_AIISP_ISO_APU_Part1, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AIISP_ISO_APU_Part1, \
        AIISP_ISO_APU_Part1_interpInfo_T, \
        isp_aiispisoapupart1_Param, \
        Smooth_AIISP_ISO_APU_Part1, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_AIISP_ISO_APU_Part2: {
     #ifndef AIISP_ISO_APU_Part2_USE_META_BUFFER
      _SMOOTH_INTPL(AIISP_ISO_APU_Part2_interpInfo_T, \
        isp_aiispisoapupart2_Param, \
        Smooth_AIISP_ISO_APU_Part2, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AIISP_ISO_APU_Part2, \
        AIISP_ISO_APU_Part2_interpInfo_T, \
        isp_aiispisoapupart2_Param, \
        Smooth_AIISP_ISO_APU_Part2, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_AIISP_ISO_APU_Part3: {
     #ifndef AIISP_ISO_APU_Part3_USE_META_BUFFER
      _SMOOTH_INTPL(AIISP_ISO_APU_Part3_interpInfo_T, \
        isp_aiispisoapupart3_Param, \
        Smooth_AIISP_ISO_APU_Part3, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AIISP_ISO_APU_Part3, \
        AIISP_ISO_APU_Part3_interpInfo_T, \
        isp_aiispisoapupart3_Param, \
        Smooth_AIISP_ISO_APU_Part3, \
        interpInfo, output)
     #endif
      break;
      }
    case EModuleDB_AIISP_ISO_PostSW: {
     #ifndef AIISP_ISO_PostSW_USE_META_BUFFER
      _SMOOTH_INTPL(AIISP_ISO_PostSW_interpInfo_T, \
        isp_aiispisopostsw_Param, \
        Smooth_AIISP_ISO_PostSW, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AIISP_ISO_PostSW, AIISP_ISO_PostSW_interpInfo_T, \
        isp_aiispisopostsw_Param, \
        Smooth_AIISP_ISO_PostSW, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_AIISP_LV_Pre: {
     #ifndef AIISP_LV_Pre_USE_META_BUFFER
      _SMOOTH_INTPL(AIISP_LV_Pre_interpInfo_T, \
        isp_aiisplvpre_Param, \
        Smooth_AIISP_LV_Pre, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AIISP_LV_Pre, AIISP_LV_Pre_interpInfo_T, \
        isp_aiisplvpre_Param, \
        Smooth_AIISP_LV_Pre, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_AKS: {
#if EN_AKS_D1
     #ifndef AKS_USE_META_BUFFER
      _SMOOTH_INTPL(AKS_interpInfo_T, \
        isp_aks_Param, \
        Smooth_AKS, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(AKS, AKS_interpInfo_T, \
        isp_aks_Param, \
        Smooth_AKS, \
        interpInfo, output)
     #endif
#endif
      break;
      }

    case EModuleDB_BPC_BPC: {
     #ifndef BPC_BPC_USE_META_BUFFER
      _SMOOTH_INTPL(BPC_BPC_interpInfo_T, \
        isp_bpcbpc_Param, \
        Smooth_BPC_BPC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(BPC_BPC, BPC_BPC_interpInfo_T, \
        isp_bpcbpc_Param, \
        Smooth_BPC_BPC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_BPC_CT: {
     #ifndef BPC_CT_USE_META_BUFFER
      _SMOOTH_INTPL(BPC_CT_interpInfo_T, \
        isp_bpcct_Param, \
        Smooth_BPC_CT, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(BPC_CT, BPC_CT_interpInfo_T, \
        isp_bpcct_Param, \
        Smooth_BPC_CT, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_BPC_PDC: {
     #ifndef BPC_PDC_USE_META_BUFFER
      _SMOOTH_INTPL(BPC_PDC_interpInfo_T, \
        isp_bpcpdc_Param, \
        Smooth_BPC_PDC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(BPC_PDC, BPC_PDC_interpInfo_T, \
        isp_bpcpdc_Param, \
        Smooth_BPC_PDC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_BSS: {
     #ifndef BSS_USE_META_BUFFER
      _SMOOTH_INTPL(BSS_interpInfo_T, \
        isp_bss_Param, \
        Smooth_BSS, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(BSS, BSS_interpInfo_T, \
        isp_bss_Param, \
        Smooth_BSS, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_CNR_ABF: {
     #ifndef CNR_ABF_USE_META_BUFFER
      _SMOOTH_INTPL(CNR_ABF_interpInfo_T, \
        isp_cnrabf_Param, \
        Smooth_CNR_ABF, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(CNR_ABF, CNR_ABF_interpInfo_T, \
        isp_cnrabf_Param, \
        Smooth_CNR_ABF, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_CNR_CNR: {
     #ifndef CNR_CNR_USE_META_BUFFER
      _SMOOTH_INTPL(CNR_CNR_interpInfo_T, \
        isp_cnrcnr_Param, \
        Smooth_CNR_CNR, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(CNR_CNR, CNR_CNR_interpInfo_T, \
        isp_cnrcnr_Param, \
        Smooth_CNR_CNR, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_DM: {
     #ifndef DM_USE_META_BUFFER
      _SMOOTH_INTPL_TRIPOD(DM_interpInfo_T, \
        isp_dm_Param, \
        Smooth_DM, \
        DM_history,
        dm_Param, \
        Tripod_Smooth_DM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_TRIPOD_META(DM, DM_interpInfo_T, \
        isp_dm_Param, \
        Smooth_DM, \
        DM_history,
        dm_Param, \
        Tripod_Smooth_DM, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_DRZ8T: {
     #ifndef DRZ8T_USE_META_BUFFER
      _SMOOTH_INTPL(DRZ8T_interpInfo_T, \
        isp_drz8t_Param, \
        Smooth_DRZ8T, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(DRZ8T, DRZ8T_interpInfo_T, \
        isp_drz8t_Param, \
        Smooth_DRZ8T, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_DRZF2N: {
     #ifndef DRZF2N_USE_META_BUFFER
      _SMOOTH_INTPL(DRZF2N_interpInfo_T, \
        isp_drzf2n_Param, \
        Smooth_DRZF2N, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(DRZF2N, DRZF2N_interpInfo_T, \
        isp_drzf2n_Param, \
        Smooth_DRZF2N, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_SW_DRZH2N: {
     #ifndef SW_DRZH2N_USE_META_BUFFER
      _SMOOTH_INTPL(SW_DRZH2N_interpInfo_T, \
        isp_swdrzh2n_Param, \
        Smooth_SW_DRZH2N, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(SW_DRZH2N, SW_DRZH2N_interpInfo_T, \
        isp_swdrzh2n_Param, \
        Smooth_SW_DRZH2N, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_DRZS4N: {
     #ifndef DRZS4N_USE_META_BUFFER
      _SMOOTH_INTPL(DRZS4N_interpInfo_T, \
        isp_drzs4n_Param, \
        Smooth_DRZS4N, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(DRZS4N, DRZS4N_interpInfo_T, \
        isp_drzs4n_Param, \
        Smooth_DRZS4N, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_DRZS8T: {
     #ifndef DRZS8T_USE_META_BUFFER
      _SMOOTH_INTPL(DRZS8T_interpInfo_T, \
        isp_drzs8t_Param, \
        Smooth_DRZS8T, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(DRZS8T, DRZS8T_interpInfo_T, \
        isp_drzs8t_Param, \
        Smooth_DRZS8T, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_EE: {
      if (!is_3d_intpl) {
      #ifndef EE_USE_META_BUFFER
        _SMOOTH_INTPL_TRIPOD(EE_interpInfo_T, \
          isp_ee_Param, \
          Smooth_EE, \
          EE_history,
          ee_Param, \
          Tripod_Smooth_EE, \
          interpInfo, output)
      #else
        _SMOOTH_INTPL_TRIPOD_META(EE, EE_interpInfo_T, \
          isp_ee_Param, \
          Smooth_EE, \
          EE_history,
          ee_Param, \
          Tripod_Smooth_EE, \
          interpInfo, output)
      #endif
      } else {
      #ifndef EE_USE_META_BUFFER
        _SMOOTH_3DINTPL_TRIPOD(EE_3DinterpInfo_T, \
          isp_ee_Param, \
          Smooth_3DIntpl_EE, \
          EE_history, \
          ee_Param, \
          Tripod_Smooth_EE, \
          interpInfo, output)
      #else
        _SMOOTH_3DINTPL_TRIPOD_META(EE, EE_3DinterpInfo_T, \
          isp_ee_Param, \
          Smooth_3DIntpl_EE, \
          EE_history, \
          ee_Param, \
          Tripod_Smooth_EE, \
          interpInfo, output)
      #endif
      }
      break;
    }


    case EModuleDB_FW_CSEE: {
     #ifndef FW_CSEE_USE_META_BUFFER
      _SMOOTH_INTPL(FW_CSEE_interpInfo_T, \
        isp_fwcsee_Param, \
        Smooth_FW_CSEE, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_CSEE, FW_CSEE_interpInfo_T, \
        isp_fwcsee_Param, \
        Smooth_FW_CSEE, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_FUS: {
     #ifndef FW_FUS_USE_META_BUFFER
      _SMOOTH_INTPL(FW_FUS_interpInfo_T, \
        isp_fwfus_Param, \
        Smooth_FW_FUS, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_FUS, FW_FUS_interpInfo_T, \
        isp_fwfus_Param, \
        Smooth_FW_FUS, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_FUS_NM: {
     #ifndef FW_FUS_NM_USE_META_BUFFER
      _SMOOTH_INTPL(FW_FUS_NM_interpInfo_T, \
        isp_fwfusnm_Param, \
        Smooth_FW_FUS_NM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_FUS_NM, FW_FUS_NM_interpInfo_T, \
        isp_fwfusnm_Param, \
        Smooth_FW_FUS_NM, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_HDBPC: {
     #ifndef HDBPC_USE_META_BUFFER
      _SMOOTH_INTPL(HDBPC_interpInfo_T, \
        isp_hdbpc_Param, \
        Smooth_HDBPC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(HDBPC, HDBPC_interpInfo_T, \
        isp_hdbpc_Param, \
        Smooth_HDBPC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_HDQMLS: {
     #ifndef HDQMLS_USE_META_BUFFER
      _SMOOTH_INTPL(HDQMLS_interpInfo_T, \
        isp_hdqmls_Param, \
        Smooth_HDQMLS, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(HDQMLS, HDQMLS_interpInfo_T, \
        isp_hdqmls_Param, \
        Smooth_HDQMLS, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_HDRM: {
     #ifndef HDRM_USE_META_BUFFER
      _SMOOTH_INTPL(HDRM_interpInfo_T, \
        isp_hdrm_Param, \
        Smooth_HDRM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(HDRM, HDRM_interpInfo_T, \
        isp_hdrm_Param, \
        Smooth_HDRM, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_HG: {
     #ifndef HG_USE_META_BUFFER
      _SMOOTH_INTPL(HG_interpInfo_T, \
        isp_hg_Param, \
        Smooth_HG, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(HG, HG_interpInfo_T, \
        isp_hg_Param, \
        Smooth_HG, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_RA: {
     #ifndef FW_RA_USE_META_BUFFER
      _SMOOTH_INTPL_RA(FW_RA_interpInfo_T, \
        isp_fwra_Param, \
        Smooth_FW_RA_LV, \
        Smooth_FW_RA, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_RA_META(FW_RA, FW_RA_interpInfo_T, \
        isp_fwra_Param, \
        Smooth_FW_RA_LV, \
        Smooth_FW_RA, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_LSC: {
     #ifndef LSC_USE_META_BUFFER
      _SMOOTH_INTPL(LSC_interpInfo_T, \
        isp_lsc_Param, \
        Smooth_LSC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(LSC, LSC_interpInfo_T, \
        isp_lsc_Param, \
        Smooth_LSC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_LSC_CONFIG: {
     #ifndef LSC_CONFIG_USE_META_BUFFER
      _SMOOTH_INTPL(LSC_CONFIG_interpInfo_T, \
        isp_lscconfig_Param, \
        Smooth_LSC_CONFIG, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(LSC_CONFIG, LSC_CONFIG_interpInfo_T, \
        isp_lscconfig_Param, \
        Smooth_LSC_CONFIG, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_LSC_OTP_CONFIG: {
     #ifndef LSC_OTP_CONFIG_USE_META_BUFFER
      _SMOOTH_INTPL(LSC_OTP_CONFIG_interpInfo_T, \
        isp_lscotpconfig_Param, \
        Smooth_LSC_OTP_CONFIG, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(LSC_OTP_CONFIG, LSC_OTP_CONFIG_interpInfo_T, \
        isp_lscotpconfig_Param, \
        Smooth_LSC_OTP_CONFIG, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_LSC_ZOOM: {
     #ifndef LSC_ZOOM_USE_META_BUFFER
      _SMOOTH_INTPL(LSC_ZOOM_interpInfo_T, \
        isp_lsczoom_Param, \
        Smooth_LSC_ZOOM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(LSC_ZOOM, LSC_ZOOM_interpInfo_T, \
        isp_lsczoom_Param, \
        Smooth_LSC_ZOOM, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_MEMM: {
#if EN_MM_E1
#if !EN_FWMM
     #ifndef MEMM_USE_META_BUFFER
      _SMOOTH_INTPL(MEMM_interpInfo_T, \
        isp_memm_Param, \
        Smooth_MEMM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(MEMM, MEMM_interpInfo_T, \
        isp_memm_Param, \
        Smooth_MEMM, \
        interpInfo, output)
     #endif
#endif
#endif
      break;
      }

    case EModuleDB_FW_ICGYRO: {
     #ifndef FW_ICGYRO_USE_META_BUFFER
      _SMOOTH_INTPL(FW_ICGYRO_interpInfo_T, \
        isp_fwicgyro_Param, \
        Smooth_FW_ICGYRO, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_ICGYRO, FW_ICGYRO_interpInfo_T, \
        isp_fwicgyro_Param, \
        Smooth_FW_ICGYRO, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_ME: {
     #ifndef FW_ME_USE_META_BUFFER
      _SMOOTH_INTPL_TRIPOD(FW_ME_interpInfo_T, \
        isp_fwme_Param, \
        Smooth_FW_ME, \
        FW_ME_history, \
        fwme_Param, \
        Tripod_Smooth_FW_ME, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_TRIPOD_META(FW_ME, FW_ME_interpInfo_T, \
        isp_fwme_Param, \
        Smooth_FW_ME, \
        FW_ME_history, \
        fwme_Param, \
        Tripod_Smooth_FW_ME, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_ME_CFG_BI: {
     #ifndef FW_ME_CFG_BI_USE_META_BUFFER
      _SMOOTH_INTPL(FW_ME_CFG_BI_interpInfo_T, \
        isp_fwmecfgbi_Param, \
        Smooth_FW_ME_CFG_BI, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_ME_CFG_BI, FW_ME_CFG_BI_interpInfo_T, \
        isp_fwmecfgbi_Param, \
        Smooth_FW_ME_CFG_BI, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_ME_CFG_BS: {
     #ifndef FW_ME_CFG_BS_USE_META_BUFFER
      _SMOOTH_INTPL(FW_ME_CFG_BS_interpInfo_T, \
        isp_fwmecfgbs_Param, \
        Smooth_FW_ME_CFG_BS, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_ME_CFG_BS, FW_ME_CFG_BS_interpInfo_T, \
        isp_fwmecfgbs_Param, \
        Smooth_FW_ME_CFG_BS, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_MM: {
     #ifndef FW_MM_USE_META_BUFFER
      _SMOOTH_INTPL(FW_MM_interpInfo_T, \
        isp_fwmm_Param, \
        Smooth_FW_MM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_MM, FW_MM_interpInfo_T, \
        isp_fwmm_Param, \
        Smooth_FW_MM, \
        interpInfo, output)
     #endif
      break;
      }
#if 0
    case EModuleDB_LPNR: {
     #ifndef LPNR_USE_META_BUFFER
      _SMOOTH_INTPL(LPNR_interpInfo_T, \
        isp_lpnr_Param, \
        Smooth_LPNR, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(LPNR, LPNR_interpInfo_T, \
        isp_lpnr_Param, \
        Smooth_LPNR, \
        interpInfo, output)
     #endif
      break;
      }
#endif
    case EModuleDB_LPNR_THRES: {
     #ifndef LPNR_THRES_USE_META_BUFFER
      _SMOOTH_INTPL(LPNR_THRES_interpInfo_T, \
        isp_lpnrthres_Param, \
        Smooth_LPNR_THRES, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(LPNR_THRES, LPNR_THRES_interpInfo_T, \
        isp_lpnrthres_Param, \
        Smooth_LPNR_THRES, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_MSYUV_MSABF: {
     #ifndef MSYUV_MSABF_USE_META_BUFFER
      _SMOOTH_INTPL(MSYUV_MSABF_interpInfo_T, \
        isp_msyuvmsabf_Param, \
        Smooth_MSYUV_MSABF, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(MSYUV_MSABF, MSYUV_MSABF_interpInfo_T, \
        isp_msyuvmsabf_Param, \
        Smooth_MSYUV_MSABF, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_MSYUV_MSCNR: {
     #ifndef MSYUV_MSCNR_USE_META_BUFFER
      _SMOOTH_INTPL(MSYUV_MSCNR_interpInfo_T, \
        isp_msyuvmscnr_Param, \
        Smooth_MSYUV_MSCNR, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(MSYUV_MSCNR, MSYUV_MSCNR_interpInfo_T, \
        isp_msyuvmscnr_Param, \
        Smooth_MSYUV_MSCNR, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_MSYUV_MSCNT: {
     #ifndef MSYUV_MSCNT_USE_META_BUFFER
      _SMOOTH_INTPL(MSYUV_MSCNT_interpInfo_T, \
        isp_msyuvmscnt_Param, \
        Smooth_MSYUV_MSCNT, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(MSYUV_MSCNT, MSYUV_MSCNT_interpInfo_T, \
        isp_msyuvmscnt_Param, \
        Smooth_MSYUV_MSCNT, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_MSYUV_MSEE: {
     #ifndef MSYUV_MSEE_USE_META_BUFFER
      _SMOOTH_INTPL(MSYUV_MSEE_interpInfo_T, \
        isp_msyuvmsee_Param, \
        Smooth_MSYUV_MSEE, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(MSYUV_MSEE, MSYUV_MSEE_interpInfo_T, \
        isp_msyuvmsee_Param, \
        Smooth_MSYUV_MSEE, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_MSYUV_MSSNR: {
     #ifndef MSYUV_MSSNR_USE_META_BUFFER
      _SMOOTH_INTPL(MSYUV_MSSNR_interpInfo_T, \
        isp_msyuvmssnr_Param, \
        Smooth_MSYUV_MSSNR, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(MSYUV_MSSNR, MSYUV_MSSNR_interpInfo_T, \
        isp_msyuvmssnr_Param, \
        Smooth_MSYUV_MSSNR, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_MSYUV_MSSNRS: {
     #ifndef MSYUV_MSSNRS_USE_META_BUFFER
      _SMOOTH_INTPL(MSYUV_MSSNRS_interpInfo_T, \
        isp_msyuvmssnrs_Param, \
        Smooth_MSYUV_MSSNRS, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(MSYUV_MSSNRS, MSYUV_MSSNRS_interpInfo_T, \
        isp_msyuvmssnrs_Param, \
        Smooth_MSYUV_MSSNRS, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_NBPC: {
     #ifndef NBPC_USE_META_BUFFER
      _SMOOTH_INTPL(NBPC_interpInfo_T, \
        isp_nbpc_Param, \
        Smooth_NBPC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(NBPC, NBPC_interpInfo_T, \
        isp_nbpc_Param, \
        Smooth_NBPC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_NRM: {
     #ifndef NRM_USE_META_BUFFER
      _SMOOTH_INTPL(NRM_interpInfo_T, \
        isp_nrm_Param, \
        Smooth_NRM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(NRM, NRM_interpInfo_T, \
        isp_nrm_Param, \
        Smooth_NRM, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_OBC: {
     #ifndef FW_OBC_USE_META_BUFFER
      _SMOOTH_INTPL(FW_OBC_interpInfo_T, \
        isp_fwobc_Param, \
        Smooth_FW_OBC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_OBC, FW_OBC_interpInfo_T, \
        isp_fwobc_Param, \
        Smooth_FW_OBC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_OBC_PN1: {
     #ifndef FW_OBC_PN1_USE_META_BUFFER
      _SMOOTH_INTPL(FW_OBC_PN1_interpInfo_T, \
        isp_fwobcpn1_Param, \
        Smooth_FW_OBC_PN1, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_OBC_PN1, FW_OBC_PN1_interpInfo_T, \
        isp_fwobcpn1_Param, \
        Smooth_FW_OBC_PN1, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_OBC_PN2: {
     #ifndef FW_OBC_PN2_USE_META_BUFFER
      _SMOOTH_INTPL(FW_OBC_PN2_interpInfo_T, \
        isp_fwobcpn2_Param, \
        Smooth_FW_OBC_PN2, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_OBC_PN2, FW_OBC_PN2_interpInfo_T, \
        isp_fwobcpn2_Param, \
        Smooth_FW_OBC_PN2, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_OBC_PN3: {
     #ifndef FW_OBC_PN3_USE_META_BUFFER
      _SMOOTH_INTPL(FW_OBC_PN3_interpInfo_T, \
        isp_fwobcpn3_Param, \
        Smooth_FW_OBC_PN3, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_OBC_PN3, FW_OBC_PN3_interpInfo_T, \
        isp_fwobcpn3_Param, \
        Smooth_FW_OBC_PN3, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_OBC: {
     #ifndef OBC_USE_META_BUFFER
      _SMOOTH_INTPL(OBC_interpInfo_T, \
        isp_obc_Param, \
        Smooth_OBC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(OBC, OBC_interpInfo_T, \
        isp_obc_Param, \
        Smooth_OBC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_QBPC: {
     #ifndef QBPC_USE_META_BUFFER
      _SMOOTH_INTPL(QBPC_interpInfo_T, \
        isp_qbpc_Param, \
        Smooth_QBPC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(QBPC, QBPC_interpInfo_T, \
        isp_qbpc_Param, \
        Smooth_QBPC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_QMLS: {
     #ifndef QMLS_USE_META_BUFFER
      _SMOOTH_INTPL(QMLS_interpInfo_T, \
        isp_qmls_Param, \
        Smooth_QMLS, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(QMLS, QMLS_interpInfo_T, \
        isp_qmls_Param, \
        Smooth_QMLS, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_ISZ_INFO: {
     #ifndef ISZ_INFO_USE_META_BUFFER
      _SMOOTH_INTPL(ISZ_INFO_interpInfo_T, \
        isp_iszinfo_Param, \
        Smooth_ISZ_INFO, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(ISZ_INFO, ISZ_INFO_interpInfo_T, \
        isp_iszinfo_Param, \
        Smooth_ISZ_INFO, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_QRM: {
#if EN_QRM_R1 || EN_QRM_T1
     #ifndef QRM_USE_META_BUFFER
      _SMOOTH_INTPL(QRM_interpInfo_T, \
        isp_qrm_Param, \
        Smooth_QRM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(QRM, QRM_interpInfo_T, \
        isp_qrm_Param, \
        Smooth_QRM, \
        interpInfo, output)
     #endif
#endif
      break;
      }

    case EModuleDB_REC: {
     #ifndef REC_USE_META_BUFFER
      _SMOOTH_INTPL(REC_interpInfo_T, \
        isp_rec_Param, \
        Smooth_REC, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(REC, REC_interpInfo_T, \
        isp_rec_Param, \
        Smooth_REC, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_RGBWM: {
     #ifndef RGBWM_USE_META_BUFFER
      _SMOOTH_INTPL(RGBWM_interpInfo_T, \
        isp_rgbwm_Param, \
        Smooth_RGBWM, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(RGBWM, RGBWM_interpInfo_T, \
        isp_rgbwm_Param, \
        Smooth_RGBWM, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_SNRS: {
     #ifndef SNRS_USE_META_BUFFER
      _SMOOTH_INTPL(SNRS_interpInfo_T, \
        isp_snrs_Param, \
        Smooth_SNRS, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(SNRS, SNRS_interpInfo_T, \
        isp_snrs_Param, \
        Smooth_SNRS, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_SNRS_TBL: {
     #ifndef SNRS_TBL_USE_META_BUFFER
      _SMOOTH_INTPL(SNRS_TBL_interpInfo_T, \
        isp_snrstbl_Param, \
        Smooth_SNRS_TBL, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(SNRS_TBL, SNRS_TBL_interpInfo_T, \
        isp_snrstbl_Param, \
        Smooth_SNRS_TBL, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_CSSNR: {
     #ifndef FW_CSSNR_USE_META_BUFFER
      _SMOOTH_INTPL(FW_CSSNR_interpInfo_T, \
        isp_fwcssnr_Param, \
        Smooth_FW_CSSNR, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_CSSNR, FW_CSSNR_interpInfo_T, \
        isp_fwcssnr_Param, \
        Smooth_FW_CSSNR, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_SNR: {
      if (!is_3d_intpl) {
      #ifndef SNR_USE_META_BUFFER
        _SMOOTH_INTPL_TRIPOD(SNR_interpInfo_T, \
          isp_snr_Param, \
          Smooth_SNR, \
          SNR_history, \
          snr_Param, \
          Tripod_Smooth_SNR, \
          interpInfo, output)
      #else
        _SMOOTH_INTPL_TRIPOD_META(SNR, SNR_interpInfo_T, \
          isp_snr_Param, \
          Smooth_SNR, \
          SNR_history, \
          snr_Param, \
          Tripod_Smooth_SNR, \
          interpInfo, output)
      #endif
      } else {
      #ifndef SNR_USE_META_BUFFER
        _SMOOTH_3DINTPL_TRIPOD(SNR_3DinterpInfo_T, \
          isp_snr_Param, \
          Smooth_3DIntpl_SNR, \
          SNR_history, \
          snr_Param, \
          Tripod_Smooth_SNR, \
          interpInfo, output)
      #else
        _SMOOTH_3DINTPL_TRIPOD_META(SNR, SNR_3DinterpInfo_T, \
          isp_snr_Param, \
          Smooth_3DIntpl_SNR, \
          SNR_history, \
          snr_Param, \
          Tripod_Smooth_SNR, \
          interpInfo, output)
      #endif
      }
      break;
    }

    case EModuleDB_SNR_CNT: {
     #ifndef SNR_CNT_USE_META_BUFFER
      _SMOOTH_INTPL(SNR_CNT_interpInfo_T, \
        isp_snrcnt_Param, \
        Smooth_SNR_CNT, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(SNR_CNT, SNR_CNT_interpInfo_T, \
        isp_snrcnt_Param, \
        Smooth_SNR_CNT, \
        interpInfo, output)
     #endif
      break;
      }
#if 0
    case EModuleDB_SNR_FD: {
     #ifndef SNR_FD_USE_META_BUFFER
      _SMOOTH_INTPL(SNR_FD_interpInfo_T, \
        isp_snrfd_Param, \
        Smooth_SNR_FD, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(SNR_FD, SNR_FD_interpInfo_T, \
        isp_snrfd_Param, \
        Smooth_SNR_FD, \
        interpInfo, output)
     #endif
      break;
      }
#endif
    case EModuleDB_SNR_TBL: {
     #ifndef SNR_TBL_USE_META_BUFFER
      _SMOOTH_INTPL(SNR_TBL_interpInfo_T, \
        isp_snrtbl_Param, \
        Smooth_SNR_TBL, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(SNR_TBL, SNR_TBL_interpInfo_T, \
        isp_snrtbl_Param, \
        Smooth_SNR_TBL, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_SW_ME: {
     #ifndef SW_ME_USE_META_BUFFER
      _SMOOTH_INTPL(SW_ME_interpInfo_T, \
        isp_swme_Param, \
        Smooth_SW_ME, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(SW_ME, SW_ME_interpInfo_T, \
        isp_swme_Param, \
        Smooth_SW_ME, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_FW_ME_TCY: {
     #ifndef FW_ME_TCY_USE_META_BUFFER
      _SMOOTH_INTPL(FW_ME_TCY_interpInfo_T, \
        isp_fwmetcy_Param, \
        Smooth_FW_ME_TCY, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(FW_ME_TCY, FW_ME_TCY_interpInfo_T, \
        isp_fwmetcy_Param, \
        Smooth_FW_ME_TCY, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_TDSHP: {
#if EN_TDSHP_P1A || EN_TDSHP_P1B
     #ifndef TDSHP_USE_META_BUFFER
      _SMOOTH_INTPL_RATIO(TDSHP_interpInfo_T, \
        isp_tdshp_Param, \
        Smooth_TDSHP, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_RATIO_META(TDSHP, TDSHP_interpInfo_T, \
        isp_tdshp_Param, \
        Smooth_TDSHP, \
        interpInfo, output)
     #endif
#endif
      break;
      }

    case EModuleDB_TDSHP_HFG: {
#if EN_TDSHP_P1A || EN_TDSHP_P1B
     #ifndef TDSHP_HFG_USE_META_BUFFER
      _SMOOTH_INTPL(TDSHP_HFG_interpInfo_T, \
        isp_tdshphfg_Param, \
        Smooth_TDSHP_HFG, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(TDSHP_HFG, TDSHP_HFG_interpInfo_T, \
        isp_tdshphfg_Param, \
        Smooth_TDSHP_HFG, \
        interpInfo, output)
     #endif
#endif
      break;
      }

    case EModuleDB_TNC_HFE: {
     #ifndef TNC_HFE_USE_META_BUFFER
      _SMOOTH_INTPL(TNC_HFE_interpInfo_T, \
        isp_tnchfe_Param, \
        Smooth_TNC_HFE, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(TNC_HFE, TNC_HFE_interpInfo_T, \
        isp_tnchfe_Param, \
        Smooth_TNC_HFE, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_TNC_HFR: {
     #ifndef TNC_HFR_USE_META_BUFFER
      _SMOOTH_INTPL(TNC_HFR_interpInfo_T, \
        isp_tnchfr_Param, \
        Smooth_TNC_HFR, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(TNC_HFR, TNC_HFR_interpInfo_T, \
        isp_tnchfr_Param, \
        Smooth_TNC_HFR, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_SW_TNR: {
     #ifndef SW_TNR_USE_META_BUFFER
      _SMOOTH_INTPL_TRIPOD(SW_TNR_interpInfo_T, \
        isp_swtnr_Param, \
        Smooth_SW_TNR, \
        SW_TNR_history, \
        swtnr_Param, \
        Tripod_Smooth_SW_TNR, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_TRIPOD_META(SW_TNR, SW_TNR_interpInfo_T, \
        isp_swtnr_Param, \
        Smooth_SW_TNR, \
        SW_TNR_history, \
        swtnr_Param, \
        Tripod_Smooth_SW_TNR, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_URZ6T: {
     #ifndef URZ6T_USE_META_BUFFER
      _SMOOTH_INTPL_RATIO(URZ6T_interpInfo_T, \
        isp_urz6t_Param, \
        Smooth_URZ6T, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_RATIO_META(URZ6T, URZ6T_interpInfo_T, \
        isp_urz6t_Param, \
        Smooth_URZ6T, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_SW_VHDR: {
     #ifndef SW_VHDR_USE_META_BUFFER
      _SMOOTH_INTPL(SW_VHDR_interpInfo_T, \
        isp_swvhdr_Param, \
        Smooth_SW_VHDR, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(SW_VHDR, SW_VHDR_interpInfo_T, \
        isp_swvhdr_Param, \
        Smooth_SW_VHDR, \
        interpInfo, output)
     #endif
      break;
      }

    case EModuleDB_WPE: {
     #ifndef WPE_USE_META_BUFFER
      _SMOOTH_INTPL(WPE_interpInfo_T, \
        isp_wpe_Param, \
        Smooth_WPE, \
        interpInfo, output)
     #else
      _SMOOTH_INTPL_META(WPE, WPE_interpInfo_T, \
        isp_wpe_Param, \
        Smooth_WPE, \
        interpInfo, output)
     #endif
      break;
      }
  }
}

#endif
