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

#define N7bit 128
#define N8bit 256
#define N10bit 1024
#define N12bit 4096

#define RatioTableSize 17

MVOID Smooth_TONEGAIN(
  void* tonegainInfo,  // input
  tone_gain_output& rOutputToneGain) {  // Output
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
    if (iFinallyToneGain < 0) {
        iFinallyToneGain = 0;
    }
    if (iFinallyToneGain > 3) {
        iFinallyToneGain = 3;
    }
    rOutputToneGain.u4ToneGain = iFinallyToneGain * 5;

    INTER_LOG_IF(DB_enable_ToneGain, \
        "[%s():%d] output: ToneGain = %d\n", \
        __FUNCTION__, __LINE__, \
        rOutputToneGain.u4ToneGain);
}


#define INTPL_FUNC_ARRAY(FUNC_PTR_ARRAY, FUNC_PTR_ARRAY_SIZE, PARAM_TYPE) \
    void(*FUNC_PTR_ARRAY[FUNC_PTR_ARRAY_SIZE])(\
    MUINT32, MUINT32, \
    MUINT32, MUINT32, \
    MUINT32, MUINT32, \
    PARAM_TYPE const&, \
    PARAM_TYPE const&, \
    PARAM_TYPE const&, \
    PARAM_TYPE const&, \
    PARAM_TYPE&)

INTPL_FUNC_ARRAY(WPE_FUNC_ARRAY, 3, isp_wpe_Param) = {};

//  ISP7s interpolation function
#if 1
MVOID ISP_INTERPOLATION(EModuleDB_T module, void* interpInfo, void* output) {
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
    case EModuleDB_AIISP_ISO_DRC: {
      SMOOTH_INTPL(AIISP_ISO_DRC_interpInfo_T, \
        isp_aiispisodrc_Param, \
        Smooth_AIISP_ISO_DRC, \
        interpInfo, output)
      break;
      }
    case EModuleDB_AIISP_ISO_APU_Part1: {
      SMOOTH_INTPL(AIISP_ISO_APU_Part1_interpInfo_T, \
        isp_aiispisoapupart1_Param, \
        Smooth_AIISP_ISO_APU_Part1, \
        interpInfo, output)
      break;
      }
    case EModuleDB_AIISP_ISO_APU_Part2: {
      SMOOTH_INTPL(AIISP_ISO_APU_Part2_interpInfo_T, \
        isp_aiispisoapupart2_Param, \
        Smooth_AIISP_ISO_APU_Part2, \
        interpInfo, output)
      break;
      }
    case EModuleDB_AIISP_ISO_APU_Part3: {
      SMOOTH_INTPL(AIISP_ISO_APU_Part3_interpInfo_T, \
        isp_aiispisoapupart3_Param, \
        Smooth_AIISP_ISO_APU_Part3, \
        interpInfo, output)
      break;
      }
    case EModuleDB_AIISP_ISO_PostSW: {
      SMOOTH_INTPL(AIISP_ISO_PostSW_interpInfo_T, \
        isp_aiispisopostsw_Param, \
        Smooth_AIISP_ISO_PostSW, \
        interpInfo, output)
      break;
      }
    case EModuleDB_AIISP_LV_Pre: {
      SMOOTH_INTPL(AIISP_LV_Pre_interpInfo_T, \
        isp_aiisplvpre_Param, \
        Smooth_AIISP_LV_Pre, \
        interpInfo, output)
      break;
      }
    case EModuleDB_AIISP_EV: {
      SMOOTH_INTPL(AIISP_EV_interpInfo_T, \
        isp_aiispev_Param, \
        Smooth_AIISP_EV, \
        interpInfo, output)
      break;
      }
/*
    case EModuleDB_AIISP_DRC_TBL1: {
      SMOOTH_INTPL(AIISP_DRC_TBL1_interpInfo_T, \
        isp_aiispdrctbl1_Param, \
        Smooth_AIISP_DRC_TBL1, \
        interpInfo, output)
      break;
      }
    case EModuleDB_AIISP_DRC_TBL2: {
      SMOOTH_INTPL(AIISP_DRC_TBL2_interpInfo_T, \
        isp_aiispdrctbl2_Param, \
        Smooth_AIISP_DRC_TBL2, \
        interpInfo, output)
      break;
      }
*/
    case EModuleDB_AKS: {
      SMOOTH_INTPL(AKS_interpInfo_T, \
        isp_aks_Param, \
        Smooth_AKS, \
        interpInfo, output)
      break;
      }
    case EModuleDB_BPC_PDC: {
      SMOOTH_INTPL(BPC_PDC_interpInfo_T, \
        isp_bpcpdc_Param, \
        Smooth_BPC_PDC, \
        interpInfo, output)
      break;
      }
    case EModuleDB_BPC_CT: {
      SMOOTH_INTPL(BPC_CT_interpInfo_T, \
        isp_bpcct_Param, \
        Smooth_BPC_CT, \
        interpInfo, output)
      break;
      }
    case EModuleDB_BPC_BPC: {
      SMOOTH_INTPL(BPC_BPC_interpInfo_T, \
        isp_bpcbpc_Param, \
        Smooth_BPC_BPC, \
        interpInfo, output)
      break;
      }
#ifndef ISP_FPGA_UT
    case EModuleDB_BSS: {
      SMOOTH_INTPL(BSS_interpInfo_T, \
        isp_bss_Param, \
        Smooth_BSS, \
        interpInfo, output)
      break;
      }
#endif
    case EModuleDB_CNR_CNR: {
      SMOOTH_INTPL(CNR_CNR_interpInfo_T, \
        isp_cnrcnr_Param, \
        Smooth_CNR_CNR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_CNR_ABF: {
      SMOOTH_INTPL(CNR_ABF_interpInfo_T, \
        isp_cnrabf_Param, \
        Smooth_CNR_ABF, \
        interpInfo, output)
      break;
      }
    case EModuleDB_DM: {
      SMOOTH_INTPL_TRIPOD(DM_interpInfo_T, \
        isp_dm_Param, \
        Smooth_DM, \
        DM_history,
        dm_Param, \
        Tripod_Smooth_DM, \
        interpInfo, output)
      break;
      }
#if 1
    case EModuleDB_DRZ8T: {
      SMOOTH_INTPL(DRZ8T_interpInfo_T, \
        isp_drz8t_Param, \
        Smooth_DRZ8T, \
        interpInfo, output)
      break;
      }
    case EModuleDB_DRZF2N: {
      SMOOTH_INTPL(DRZF2N_interpInfo_T, \
        isp_drzf2n_Param, \
        Smooth_DRZF2N, \
        interpInfo, output)
      break;
      }
    case EModuleDB_SW_DRZH2N: {
      SMOOTH_INTPL(SW_DRZH2N_interpInfo_T, \
        isp_swdrzh2n_Param, \
        Smooth_SW_DRZH2N, \
        interpInfo, output)
      break;
      }
    case EModuleDB_DRZS4N: {
      SMOOTH_INTPL(DRZS4N_interpInfo_T, \
        isp_drzs4n_Param, \
        Smooth_DRZS4N, \
        interpInfo, output)
      break;
      }
    case EModuleDB_DRZS8T: {
      SMOOTH_INTPL(DRZS8T_interpInfo_T, \
        isp_drzs8t_Param, \
        Smooth_DRZS8T, \
        interpInfo, output)
      break;
      }
#endif
    case EModuleDB_EE: {
      SMOOTH_INTPL_TRIPOD(EE_interpInfo_T, \
        isp_ee_Param, \
        Smooth_EE, \
        EE_history, \
        ee_Param, \
        Tripod_Smooth_EE, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_FUS: {
      SMOOTH_INTPL(FW_FUS_interpInfo_T, \
        isp_fwfus_Param, \
        Smooth_FW_FUS, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_FUS_NM: {
      SMOOTH_INTPL(FW_FUS_NM_interpInfo_T, \
        isp_fwfusnm_Param, \
        Smooth_FW_FUS_NM, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_RA: {
      SMOOTH_INTPL_RA(FW_RA_interpInfo_T, \
        isp_fwra_Param, \
        Smooth_FW_RA_LV, \
        Smooth_FW_RA, \
        interpInfo, output)
      break;
      }
    case EModuleDB_LSC_CONFIG: {
      SMOOTH_INTPL(LSC_CONFIG_interpInfo_T, \
        isp_lscconfig_Param, \
        Smooth_LSC_CONFIG, \
        interpInfo, output)
      break;
      }
    case EModuleDB_LSC_ZOOM: {
      SMOOTH_INTPL(LSC_ZOOM_interpInfo_T, \
        isp_lsczoom_Param, \
        Smooth_LSC_ZOOM, \
        interpInfo, output)
      break;
      }
    case EModuleDB_LSC_OTP_CONFIG: {
      SMOOTH_INTPL(LSC_OTP_CONFIG_interpInfo_T, \
        isp_lscotpconfig_Param, \
        Smooth_LSC_OTP_CONFIG, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_MM: {
      SMOOTH_INTPL(FW_MM_interpInfo_T, \
        isp_fwmm_Param, \
        Smooth_FW_MM, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_ME_CFG_BS: {
      SMOOTH_INTPL(FW_ME_CFG_BS_interpInfo_T, \
        isp_fwmecfgbs_Param, \
        Smooth_FW_ME_CFG_BS, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_ME_CFG_BI: {
      SMOOTH_INTPL(FW_ME_CFG_BI_interpInfo_T, \
        isp_fwmecfgbi_Param, \
        Smooth_FW_ME_CFG_BI, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_ME: {
      SMOOTH_INTPL_TRIPOD(FW_ME_interpInfo_T, \
        isp_fwme_Param, \
        Smooth_FW_ME, \
        FW_ME_history, \
        fwme_Param, \
        Tripod_Smooth_FW_ME, \
        interpInfo, output)
      break;
      }
    case EModuleDB_MEMM: {
      SMOOTH_INTPL(MEMM_interpInfo_T, \
        isp_memm_Param, \
        Smooth_MEMM, \
        interpInfo, output)
      break;
      }
    case EModuleDB_LPNR_THRES: {
      SMOOTH_INTPL(LPNR_THRES_interpInfo_T, \
        isp_lpnrthres_Param, \
        Smooth_LPNR_THRES, \
        interpInfo, output)
      break;
      }
    case EModuleDB_MSYUV_MSABF: {
      SMOOTH_INTPL(MSYUV_MSABF_interpInfo_T, \
        isp_msyuvmsabf_Param, \
        Smooth_MSYUV_MSABF, \
        interpInfo, output)
      break;
      }
    case EModuleDB_MSYUV_MSCNR: {
      SMOOTH_INTPL(MSYUV_MSCNR_interpInfo_T, \
        isp_msyuvmscnr_Param, \
        Smooth_MSYUV_MSCNR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_MSYUV_MSCNT: {
      SMOOTH_INTPL(MSYUV_MSCNT_interpInfo_T, \
        isp_msyuvmscnt_Param, \
        Smooth_MSYUV_MSCNT, \
        interpInfo, output)
      break;
      }
    case EModuleDB_MSYUV_MSEE: {
      SMOOTH_INTPL(MSYUV_MSEE_interpInfo_T, \
        isp_msyuvmsee_Param, \
        Smooth_MSYUV_MSEE, \
        interpInfo, output)
      break;
      }
    case EModuleDB_MSYUV_MSSNR: {
      SMOOTH_INTPL(MSYUV_MSSNR_interpInfo_T, \
        isp_msyuvmssnr_Param, \
        Smooth_MSYUV_MSSNR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_MSYUV_MSSNRS: {
      SMOOTH_INTPL(MSYUV_MSSNRS_interpInfo_T, \
        isp_msyuvmssnrs_Param, \
        Smooth_MSYUV_MSSNRS, \
        interpInfo, output)
      break;
      }
#if 1
    case EModuleDB_FW_OBC_PN1_R: {
      SMOOTH_INTPL(OBC_PN1_R_interpInfo_T, \
        isp_fwobcpn1r_Param, \
        Smooth_FW_OBC_PN1_R, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN1_GR: {
      SMOOTH_INTPL(OBC_PN1_GR_interpInfo_T, \
        isp_fwobcpn1gr_Param, \
        Smooth_FW_OBC_PN1_GR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN1_GB: {
      SMOOTH_INTPL(OBC_PN1_GB_interpInfo_T, \
        isp_fwobcpn1gb_Param, \
        Smooth_FW_OBC_PN1_GB, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN1_B: {
      SMOOTH_INTPL(OBC_PN1_B_interpInfo_T, \
        isp_fwobcpn1b_Param, \
        Smooth_FW_OBC_PN1_B, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN2_R: {
      SMOOTH_INTPL(OBC_PN2_R_interpInfo_T, \
        isp_fwobcpn2r_Param, \
        Smooth_FW_OBC_PN2_R, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN2_GR: {
      SMOOTH_INTPL(OBC_PN2_GR_interpInfo_T, \
        isp_fwobcpn2gr_Param, \
        Smooth_FW_OBC_PN2_GR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN2_GB: {
      SMOOTH_INTPL(OBC_PN2_GB_interpInfo_T, \
        isp_fwobcpn2gb_Param, \
        Smooth_FW_OBC_PN2_GB, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN2_B: {
      SMOOTH_INTPL(OBC_PN2_B_interpInfo_T, \
        isp_fwobcpn2b_Param, \
        Smooth_FW_OBC_PN2_B, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN3_R: {
      SMOOTH_INTPL(OBC_PN3_R_interpInfo_T, \
        isp_fwobcpn3r_Param, \
        Smooth_FW_OBC_PN3_R, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN3_GR: {
      SMOOTH_INTPL(OBC_PN3_GR_interpInfo_T, \
        isp_fwobcpn3gr_Param, \
        Smooth_FW_OBC_PN3_GR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN3_GB: {
      SMOOTH_INTPL(OBC_PN3_GB_interpInfo_T, \
        isp_fwobcpn3gb_Param, \
        Smooth_FW_OBC_PN3_GB, \
        interpInfo, output)
      break;
      }
    case EModuleDB_FW_OBC_PN3_B: {
      SMOOTH_INTPL(OBC_PN3_B_interpInfo_T, \
        isp_fwobcpn3b_Param, \
        Smooth_FW_OBC_PN3_B, \
        interpInfo, output)
      break;
      }
#endif
    case EModuleDB_OBC_GRAY: {
      SMOOTH_INTPL(OBC_GRAY_interpInfo_T, \
        isp_obcgray_Param, \
        Smooth_OBC_GRAY, \
        interpInfo, output)
      break;
      }
    case EModuleDB_OBC_OFST: {
      SMOOTH_INTPL(OBC_OFST_interpInfo_T, \
        isp_obcofst_Param, \
        Smooth_OBC_OFST, \
        interpInfo, output)
      break;
      }
    case EModuleDB_QBPC: {
      SMOOTH_INTPL(QBPC_interpInfo_T, \
        isp_qbpc_Param, \
        Smooth_QBPC, \
        interpInfo, output)
      break;
      }
    case EModuleDB_QRM: {
      SMOOTH_INTPL(QRM_interpInfo_T, \
        isp_qrm_Param, \
        Smooth_QRM, \
        interpInfo, output)
      break;
      }
    case EModuleDB_REC: {
      SMOOTH_INTPL(REC_interpInfo_T, \
        isp_rec_Param, \
        Smooth_REC, \
        interpInfo, output)
      break;
      }
    case EModuleDB_RGBWM: {
      SMOOTH_INTPL(RGBWM_interpInfo_T, \
        isp_rgbwm_Param, \
        Smooth_RGBWM, \
        interpInfo, output)
      break;
      }
    case EModuleDB_SNRS: {
      SMOOTH_INTPL(SNRS_interpInfo_T, \
        isp_snrs_Param, \
        Smooth_SNRS, \
        interpInfo, output)
      break;
      }
    case EModuleDB_SNRS_TBL: {
      SMOOTH_INTPL(SNRS_TBL_interpInfo_T, \
        isp_snrstbl_Param, \
        Smooth_SNRS_TBL, \
        interpInfo, output)
      break;
      }
    case EModuleDB_SNR: {
      SMOOTH_INTPL_TRIPOD(SNR_interpInfo_T, \
        isp_snr_Param, \
        Smooth_SNR, \
        SNR_history, \
        snr_Param, \
        Tripod_Smooth_SNR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_SNR_CNT: {
      SMOOTH_INTPL(SNR_CNT_interpInfo_T, \
        isp_snrcnt_Param, \
        Smooth_SNR_CNT, \
        interpInfo, output)
      break;
      }
    case EModuleDB_SNR_TBL: {
      SMOOTH_INTPL(SNR_TBL_interpInfo_T, \
        isp_snrtbl_Param, \
        Smooth_SNR_TBL, \
        interpInfo, output)
      break;
      }
#ifndef ISP_FPGA_UT
    case EModuleDB_SW_ME: {
      SMOOTH_INTPL(SW_ME_interpInfo_T, \
        isp_swme_Param, \
        Smooth_SW_ME, \
        interpInfo, output)
      break;
      }
#endif
    case EModuleDB_FW_ME_TCY: {
      SMOOTH_INTPL(FW_ME_TCY_interpInfo_T, \
        isp_fwmetcy_Param, \
        Smooth_FW_ME_TCY, \
        interpInfo, output)
      break;
      }
    case EModuleDB_HG: {
      SMOOTH_INTPL(HG_interpInfo_T, \
        isp_hg_Param, \
        Smooth_SW_HG, \
        interpInfo, output)
      break;
      }
    case EModuleDB_TDSHP: {
      SMOOTH_INTPL_RATIO(TDSHP_interpInfo_T, \
        isp_tdshp_Param, \
        Smooth_TDSHP, \
        interpInfo, output)
      break;
      }
    case EModuleDB_TDSHP_HFG: {
      SMOOTH_INTPL(TDSHP_HFG_interpInfo_T, \
        isp_tdshphfg_Param, \
        Smooth_TDSHP_HFG, \
        interpInfo, output)
      break;
      }
    case EModuleDB_SW_TNR: {
      SMOOTH_INTPL_TRIPOD(SW_TNR_interpInfo_T, \
        isp_swtnr_Param, \
        Smooth_SW_TNR, \
        SW_TNR_history, \
        swtnr_Param, \
        Tripod_Smooth_SW_TNR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_SW_VHDR: {
      SMOOTH_INTPL(SW_VHDR_interpInfo_T, \
        isp_swvhdr_Param, \
        Smooth_SW_VHDR, \
        interpInfo, output)
      break;
      }
    case EModuleDB_URZ6T: {
      SMOOTH_INTPL_RATIO(URZ6T_interpInfo_T, \
        isp_urz6t_Param, \
        Smooth_URZ6T, \
        interpInfo, output)
      break;
      }
    case EModuleDB_VAINR_APU: {
      SMOOTH_INTPL(VAINR_APU_interpInfo_T, \
        isp_vainrapu_Param, \
        Smooth_VAINR_APU, \
        interpInfo, output)
      break;
      }
    case EModuleDB_VAINR_SYS: {
      SMOOTH_INTPL(VAINR_SYS_interpInfo_T, \
        isp_vainrsys_Param, \
        Smooth_VAINR_SYS, \
        interpInfo, output)
      break;
      }
    #if 1
    case EModuleDB_VAINRA_THRES: {
      SMOOTH_INTPL(VAINRA_THRES_interpInfo_T, \
        isp_vainrathres_Param, \
        Smooth_VAINRA_THRES, \
        interpInfo, output)
      break;
      }
    #endif
    case EModuleDB_WPE: {
      WPE_FUNC_ARRAY[0] = Smooth_WPE_E1A;
      WPE_FUNC_ARRAY[1] = Smooth_WPE_E1B;
      WPE_FUNC_ARRAY[2] = Smooth_WPE_E1C;
      SMOOTH_INTPL_FUNC_ARRAY(WPE_interpInfo_T, \
        isp_wpe_Param, \
        WPE_FUNC_ARRAY, 3, \
        interpInfo, output)
      break;
      }
    case EModuleDB_TNC_HFE: {
      SMOOTH_INTPL(TNC_HFE_interpInfo_T, \
        isp_tnchfe_Param, \
        Smooth_TNC_HFE, \
        interpInfo, output)
      break;
      }
    case EModuleDB_TNC_HFR: {
      SMOOTH_INTPL(TNC_HFR_interpInfo_T, \
        isp_tnchfr_Param, \
        Smooth_TNC_HFR, \
        interpInfo, output)
      break;
      }
  }
}


#endif
