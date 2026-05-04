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

#define LOG_TAG "isp_feature"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <stdlib.h>
// #include <cutils/log.h>
#include <math.h>
#include <aaa_types.h>
#include <aaa_log.h>
#include <camera_custom_nvram.h>
#include <isp_feature.h>
#include <isphal/IspControls.h>

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

std::atomic<uint64_t> g_ndg_random_seed = (uint64_t)std::time(nullptr);

#define INTER_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)
#define INTER_LOGW(fmt, arg...) \
  CAM_ULOGW(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)
#define INTER_LOGE(fmt, arg...) \
  CAM_ULOGE(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define INTER_LOG_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      INTER_LOGD(__VA_ARGS__);  \
    }                           \
  } while (0)
#define INTER_LOGW_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      INTER_LOGW(__VA_ARGS__);   \
    }                            \
  } while (0)
#define INTER_LOGE_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      INTER_LOGE(__VA_ARGS__);   \
    }                            \
  } while (0)

#define PI 3.14159265358979323846

typedef struct {
  MINT32 Race;
  MINT32 Y_Center;
  MINT32 S_Center;
  MINT32 H_Center;
} FaceInput_T;

typedef struct {
  MINT32 Luma_Start;
  MINT32 Luma_End;
  MINT32 Luma_Offset;
  MINT32 Sat_Start;
  MINT32 Sat_End;
  MINT32 Sat_Offset;
  MINT32 Hue_Start;
  MINT32 Hue_End;
  MINT32 Hue_Offset;
} MemoryColorMappingInput_T;

typedef struct {
  MINT32 L;
  MINT32 U;
  MINT32 POINT0;
  MINT32 POINT1;
  MINT32 POINT2;
  MINT32 POINT3;
  MINT32 POINT4;
  MINT32 SLOPE0;
  MINT32 SLOPE1;
  MINT32 SLOPE2;
  MINT32 SLOPE3;
  MINT32 SLOPE4;
  MINT32 SLOPE5;
  MINT32 WGT_LSLOPE;
  MINT32 WGT_USLOPE;
} MemoryColorCurve_T;

typedef struct {
  MemoryColorCurve_T Y;
  MemoryColorCurve_T S;
  MemoryColorCurve_T H;
} MemoryColorMappingOutput_T;

//  "return value": Interpolated register value
//  "ISO":          ISO value of current image
//  "ISOpre":       A pre-defined ISO (100, 200, 400, ...) who is the cloeset
//  but smaller than or equal to "ISO"
//  "ISOpos":       A pre-defined ISO (100, 200, 400, ...) who is the cloeset
//  but larger than or equal to "ISO"
//  "PARAMpre":     Corresponding register value from "ISOpre"
//  "PARAMpos":     Corresponding register value from "ISOpos"
//  "Method:        0 for linear interpolation, 1 for closest one

MINT32 Clip(MINT32 input, MINT32 upper, MINT32 lower) {
  MINT32 output = 0;
  MINT32 max = 0, min = 0;

  if (upper < lower) {
    max = lower;
    min = upper;
  } else {
    max = upper;
    min = lower;
  }

  if (input > max)
    output = max;
  else if (input < min)
    output = min;
  else
    output = input;

  return output;
}

static MINT32 MIN(MINT32 a, MINT32 b) {
  MINT32 output = 0;

  if (a < b) {
    output = a;
  } else {
    output = b;
  }

  return output;
}

static MINT32 MAX(MINT32 a, MINT32 b) {
  MINT32 output = 0;

  if (a > b) {
    output = a;
  } else {
    output = b;
  }

  return output;
}

MVOID FD2FaceIn(mtk::isphal::CAMERA_TUNING_FD_INFO_T const& rFdInfo,
                FaceInput_T& rFaceInput) {
  // Race classification

  rFaceInput.Race = 1;

  MINT32 YMean = 0;
  MINT32 UMean = 0;
  MINT32 VMean = 0;
  MINT32 Y5 = 0;
  MINT32 Y95 = 0;

  MINT32 SCenter = 0;
  MINT32 HCenter = 0;

  if ((rFdInfo.FaceNum) > 0) {
    for (int i = 0; i < (rFdInfo.FaceNum); i++) {
      YMean = rFdInfo.YUVsts[i][0];
      UMean = rFdInfo.YUVsts[i][1];
      VMean = rFdInfo.YUVsts[i][2];
      Y5 = rFdInfo.YUVsts[i][3];
      Y95 = rFdInfo.YUVsts[i][4];

      SCenter = (MINT32)(sqrt(((UMean - 128) * (UMean - 128)) +
                              ((VMean - 128) * (VMean - 128))));
      HCenter = ((MINT32)((atan2(static_cast<double>(VMean - 128),
                    static_cast<double>(UMean - 128)) *
                    180 / PI) +
                    360) %
                    360);

        if ((90 <= HCenter) && (HCenter <= 160)) {
        break;
      }
    }
  }

  rFaceInput.Y_Center = (Y5 + Y95) / 2;
  rFaceInput.S_Center = SCenter;
  rFaceInput.H_Center = HCenter;
}

MVOID Face2MCPara(FaceInput_T const& rFaceInput,
                  ISP_NVRAM_FD_COLOR_PARAM_T const& FD_Para,
                  MemoryColorMappingInput_T& rMCMappingIn) {
  MINT32 Race_Idx = 1;
  MINT32 Y_Center = 25;
  MINT32 Y_Range = 50;
  MINT32 Y_Offset = 5;
  MINT32 S_Center = 25;
  MINT32 S_Range = 50;
  MINT32 S_Offset = 5;
  MINT32 H_Center = 25;
  MINT32 H_Range = 50;
  MINT32 H_Offset = 5;

  Race_Idx = rFaceInput.Race;
  Y_Center = rFaceInput.Y_Center;
  S_Center = rFaceInput.S_Center;
  H_Center = rFaceInput.H_Center;

  switch (Race_Idx) {
    case 1:
      Y_Range = FD_Para.u4Range_W1_Y;
      S_Range = FD_Para.u4Range_W1_S;
      H_Range = FD_Para.u4Range_W1_H;
      Y_Offset = FD_Para.u4Offset_W1_Y - 128;
      S_Offset = FD_Para.u4Offset_W1_S - 128;
      H_Offset = FD_Para.u4Offset_W1_H - 128;
      break;
    case 2:
      Y_Range = FD_Para.u4Range_W2_Y;
      S_Range = FD_Para.u4Range_W2_S;
      H_Range = FD_Para.u4Range_W2_H;
      Y_Offset = FD_Para.u4Offset_W2_Y - 128;
      S_Offset = FD_Para.u4Offset_W2_S - 128;
      H_Offset = FD_Para.u4Offset_W2_H - 128;
      break;
    case 3:
      Y_Range = FD_Para.u4Range_W3_Y;
      S_Range = FD_Para.u4Range_W3_S;
      H_Range = FD_Para.u4Range_W3_H;
      Y_Offset = FD_Para.u4Offset_W3_Y - 128;
      S_Offset = FD_Para.u4Offset_W3_S - 128;
      H_Offset = FD_Para.u4Offset_W3_H - 128;
      break;
    default:
      break;
  }

  MINT32 Luma_Start = 0;
  MINT32 Luma_End = 50;
  MINT32 Luma_Offset = 5;
  MINT32 Sat_Start = 0;
  MINT32 Sat_End = 50;
  MINT32 Sat_Offset = 5;
  MINT32 Hue_Start = 0;
  MINT32 Hue_End = 50;
  MINT32 Hue_Offset = 5;

  Luma_Start = Clip((Y_Center - Y_Range / 2), 255, 0);
  Luma_End = Clip((Y_Center + Y_Range / 2), 255, 0);
  Luma_Offset = Y_Offset;

  Sat_Start = Clip((S_Center - S_Range / 2), 127, 0);
  Sat_End = Clip((S_Center + S_Range / 2), 127, 0);
  Sat_Offset = S_Offset;

  Hue_Start = Clip((H_Center - H_Range / 2), 360, -360);
  Hue_Start = Hue_Start > 0 ? Hue_Start : Hue_Start + 360;
  Hue_End = Clip((H_Center + H_Range / 2), 720, 0);
  Hue_End = Hue_End < 360 ? Hue_End : Hue_End - 360;
  Hue_Offset = H_Offset;

  rMCMappingIn.Luma_Start = Luma_Start;
  rMCMappingIn.Luma_End = Luma_End;
  rMCMappingIn.Luma_Offset = Luma_Offset;
  rMCMappingIn.Sat_Start = Sat_Start;
  rMCMappingIn.Sat_End = Sat_End;
  rMCMappingIn.Sat_Offset = Sat_Offset;
  rMCMappingIn.Hue_Start = Hue_Start;
  rMCMappingIn.Hue_End = Hue_End;
  rMCMappingIn.Hue_Offset = Hue_Offset;
}

MVOID MC_Mapping(MemoryColorMappingInput_T const& rParam,
                 MemoryColorMappingOutput_T& rMCMappingOut) {
  MINT32 Y_Scale = 1023;
  MINT32 S_Scale = 127;
  MINT32 H_Scale = 1023;

  MINT32 Y_In_Range = 255;
  MINT32 S_In_Range = 127;
  MINT32 H_In_Range = 360;

  MINT32 Y_WGT_Scale = 8192;
  MINT32 S_WGT_Scale = 2048;
  MINT32 H_WGT_Scale = 1024;

  MINT32 Slope_Scale = 128;

  MINT32 Luma_Start = rParam.Luma_Start;
  MINT32 Luma_End = rParam.Luma_End;
  MINT32 Luma_Offset = rParam.Luma_Offset;
  MINT32 Sat_Start = rParam.Sat_Start;
  MINT32 Sat_End = rParam.Sat_End;
  MINT32 Sat_Offset = rParam.Sat_Offset;
  MINT32 Hue_Start = rParam.Hue_Start;
  MINT32 Hue_End = rParam.Hue_End;
  MINT32 Hue_Offset = rParam.Hue_Offset;

  if (Hue_End < Hue_Start) {
    Hue_End = Hue_End + 360;
  }

  MINT32 Y_Gap = (Luma_End - Luma_Start);
  MINT32 S_Gap = (Sat_End - Sat_Start);
  MINT32 H_Gap = (Hue_End - Hue_Start);

  Y_Gap = MAX(Y_Gap, 1);
  S_Gap = MAX(S_Gap, 1);
  H_Gap = MAX(H_Gap, 1);

  rMCMappingOut.Y.SLOPE0 =
      (Slope_Scale + Slope_Scale * Luma_Offset * 2 / Y_Gap);
  rMCMappingOut.Y.SLOPE1 =
      (Slope_Scale + Slope_Scale * Luma_Offset * 2 / Y_Gap);
  rMCMappingOut.Y.SLOPE2 =
      (Slope_Scale + Slope_Scale * Luma_Offset * 2 / Y_Gap);
  rMCMappingOut.Y.SLOPE3 =
      (Slope_Scale - Slope_Scale * Luma_Offset * 2 / Y_Gap);
  rMCMappingOut.Y.SLOPE4 =
      (Slope_Scale - Slope_Scale * Luma_Offset * 2 / Y_Gap);
  rMCMappingOut.Y.SLOPE5 =
      (Slope_Scale - Slope_Scale * Luma_Offset * 2 / Y_Gap);

  rMCMappingOut.Y.L = Luma_Start * Y_Scale / Y_In_Range;
  rMCMappingOut.Y.POINT0 = (Luma_Start + Y_Gap / 6) * Y_Scale / Y_In_Range;
  rMCMappingOut.Y.POINT1 = (Luma_Start + Y_Gap * 2 / 6) * Y_Scale / Y_In_Range;
  rMCMappingOut.Y.POINT2 = (Luma_Start + Y_Gap * 3 / 6) * Y_Scale / Y_In_Range;
  rMCMappingOut.Y.POINT3 = (Luma_Start + Y_Gap * 4 / 6) * Y_Scale / Y_In_Range;
  rMCMappingOut.Y.POINT4 = (Luma_Start + Y_Gap * 5 / 6) * Y_Scale / Y_In_Range;
  rMCMappingOut.Y.U = Luma_End * Y_Scale / Y_In_Range;

  rMCMappingOut.Y.WGT_LSLOPE =
      Y_WGT_Scale / (rMCMappingOut.Y.POINT2 - rMCMappingOut.Y.L);
  rMCMappingOut.Y.WGT_USLOPE =
      Y_WGT_Scale / (rMCMappingOut.Y.U - rMCMappingOut.Y.POINT2);

  rMCMappingOut.S.SLOPE0 = (Slope_Scale + Slope_Scale * Sat_Offset * 2 / S_Gap);
  rMCMappingOut.S.SLOPE1 = (Slope_Scale + Slope_Scale * Sat_Offset * 2 / S_Gap);
  rMCMappingOut.S.SLOPE2 = (Slope_Scale + Slope_Scale * Sat_Offset * 2 / S_Gap);
  rMCMappingOut.S.SLOPE3 = (Slope_Scale - Slope_Scale * Sat_Offset * 2 / S_Gap);
  rMCMappingOut.S.SLOPE4 = (Slope_Scale - Slope_Scale * Sat_Offset * 2 / S_Gap);
  rMCMappingOut.S.SLOPE5 = (Slope_Scale - Slope_Scale * Sat_Offset * 2 / S_Gap);

  rMCMappingOut.S.L = Sat_Start * S_Scale / S_In_Range;
  rMCMappingOut.S.POINT0 = (Sat_Start + S_Gap / 6) * S_Scale / S_In_Range;
  rMCMappingOut.S.POINT1 = (Sat_Start + S_Gap * 2 / 6) * S_Scale / S_In_Range;
  rMCMappingOut.S.POINT2 = (Sat_Start + S_Gap * 3 / 6) * S_Scale / S_In_Range;
  rMCMappingOut.S.POINT3 = (Sat_Start + S_Gap * 4 / 6) * S_Scale / S_In_Range;
  rMCMappingOut.S.POINT4 = (Sat_Start + S_Gap * 5 / 6) * S_Scale / S_In_Range;
  rMCMappingOut.S.U = Sat_End * S_Scale / S_In_Range;

  rMCMappingOut.S.WGT_LSLOPE =
      S_WGT_Scale / (rMCMappingOut.S.POINT2 - rMCMappingOut.S.L);
  rMCMappingOut.S.WGT_USLOPE =
      S_WGT_Scale / (rMCMappingOut.S.U - rMCMappingOut.S.POINT2);

  rMCMappingOut.H.SLOPE0 = (Slope_Scale + Slope_Scale * Hue_Offset * 2 / H_Gap);
  rMCMappingOut.H.SLOPE1 = (Slope_Scale + Slope_Scale * Hue_Offset * 2 / H_Gap);
  rMCMappingOut.H.SLOPE2 = (Slope_Scale + Slope_Scale * Hue_Offset * 2 / H_Gap);
  rMCMappingOut.H.SLOPE3 = (Slope_Scale - Slope_Scale * Hue_Offset * 2 / H_Gap);
  rMCMappingOut.H.SLOPE4 = (Slope_Scale - Slope_Scale * Hue_Offset * 2 / H_Gap);
  rMCMappingOut.H.SLOPE5 = (Slope_Scale - Slope_Scale * Hue_Offset * 2 / H_Gap);

  rMCMappingOut.H.L = Hue_Start * H_Scale / H_In_Range;
  rMCMappingOut.H.POINT0 =
      (Hue_Start + H_Gap / 6) < 360
          ? (Hue_Start + H_Gap / 6) * H_Scale / H_In_Range
          : (Hue_Start + H_Gap / 6 - 360) * H_Scale / H_In_Range;
  rMCMappingOut.H.POINT1 =
      (Hue_Start + H_Gap * 2 / 6) < 360
          ? (Hue_Start + H_Gap * 2 / 6) * H_Scale / H_In_Range
          : (Hue_Start + H_Gap * 2 / 6 - 360) * H_Scale / H_In_Range;
  rMCMappingOut.H.POINT2 =
      (Hue_Start + H_Gap * 3 / 6) < 360
          ? (Hue_Start + H_Gap * 3 / 6) * H_Scale / H_In_Range
          : (Hue_Start + H_Gap * 3 / 6 - 360) * H_Scale / H_In_Range;
  rMCMappingOut.H.POINT3 =
      (Hue_Start + H_Gap * 4 / 6) < 360
          ? (Hue_Start + H_Gap * 4 / 6) * H_Scale / H_In_Range
          : (Hue_Start + H_Gap * 4 / 6 - 360) * H_Scale / H_In_Range;
  rMCMappingOut.H.POINT4 =
      (Hue_Start + H_Gap * 5 / 6) < 360
          ? (Hue_Start + H_Gap * 5 / 6) * H_Scale / H_In_Range
          : (Hue_Start + H_Gap * 5 / 6 - 360) * H_Scale / H_In_Range;
  rMCMappingOut.H.U = Hue_End * H_Scale / H_In_Range;

  if (rMCMappingOut.H.POINT2 > rMCMappingOut.H.L) {
    rMCMappingOut.H.WGT_LSLOPE =
        H_WGT_Scale / (rMCMappingOut.H.POINT2 - rMCMappingOut.H.L);
  } else {
    rMCMappingOut.H.WGT_LSLOPE =
        H_WGT_Scale / (rMCMappingOut.H.POINT2 + 360 * H_Scale / H_In_Range -
                       rMCMappingOut.H.L);
  }

  if (rMCMappingOut.H.U > rMCMappingOut.H.POINT2) {
    rMCMappingOut.H.WGT_USLOPE =
        H_WGT_Scale / (rMCMappingOut.H.U - rMCMappingOut.H.POINT2);
  } else {
    rMCMappingOut.H.WGT_USLOPE =
        H_WGT_Scale / (rMCMappingOut.H.U + 360 * H_Scale / H_In_Range -
                       rMCMappingOut.H.POINT2);
  }
}

uint16_t fwAlgoCalculateNDG() {
  srand(++g_ndg_random_seed);
  return rand();
}
