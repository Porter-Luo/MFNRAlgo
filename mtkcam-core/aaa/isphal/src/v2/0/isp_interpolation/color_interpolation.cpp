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
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANLOG_ColorInfoTIES,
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

#define LOG_TAG "color_interpolation"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaa_log.h>
#include <aaa_types.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <camera_custom_nvram.h>
#include <color_interpolation.h>
// #include <isp_feature.h>
#include <isp_tuning_cam_info.h>
#include <ispif_fw_db.h>
#include <math.h>
#include <mtkcam/utils/std/Trace.h>
#include <stdlib.h>
#include <utilSystrace.h>

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <type_traits>

template <class A, class B, class C>
struct PureTypesCheck {
  using T_1 = typename std::remove_pointer<A>::type;
  using T_2 = typename std::remove_pointer<B>::type;
  using T_3 = typename std::remove_pointer<C>::type;
  constexpr static bool isSameSize() {
    return sizeof(T_1) == sizeof(T_2) && sizeof(T_2) == sizeof(T_3);
  }
};

#define INTER_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define COLOR_LOG_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      INTER_LOGD(__VA_ARGS__);  \
    }                           \
  } while (0)

#define C3D_IN_MSB 3                     // 3DLUT size ( 3: 9x9x9, 4: 17x17x17 )
#define C3D_SIZ ((1 << C3D_IN_MSB) + 1)  // don't change : 9, 17, 33, ...
#define TBL_SIZE C3D_SIZ* C3D_SIZ* C3D_SIZ  // Table size
#define TBL_ELM_SIZE \
  C3D_SIZ* C3D_SIZ* C3D_SIZ * 3  // Table element size: C3D_SIZ * C3D_SIZ *
                                 // C3D_SIZ * (R + G + B) channels

MUINT16 g_Smooth_Color_Ver = 110;
// ISP7 V1.10: (ISP7.1) algo assign hw reg directly, (ISP7.0:MT8195) reamian

MBOOL bfwcolorparamDump = MFALSE;  // adb cmd for dump fwcolor param
MBOOL debugDump = MFALSE;  // Enable dump debug: include basic infomation
MBOOL bSmoothColorOutDebug = MFALSE;  // Enable smoothcolor output debug dump

// macro to assign field to destination
#define __COLOR_ASSIGN_EXIF__(dest, src, tagd, tags) \
  *reinterpret_cast<uint32_t*>(&dest->tagd) = static_cast<uint32_t>(src.tags)

// shorter alias of `COLOR_ASSIGN_EXIF`
#ifndef _M
#define _M(D, S, TD, TS) __COLOR_ASSIGN_EXIF__(D, S, TD, TS)
#endif

typedef struct {
  MBOOL bIsInitial;          // True if is firstboot
  MBOOL bIsCapture;          // True if is capture
  MBOOL bEnableLSP;          // Enable LSP
  MUINT32 u4LVOfst;          // DC offset
  MUINT32 u4RealMired;       // Real Mired CT
  MUINT32 u4UpperMired;      // Upper Mired CT
  MUINT32 u4LowerMired;      // Lower Mired CT
  MINT32 i4RealLV;           // Real LV
  MINT32 i4UpperLV;          // Upper LV
  MINT32 i4LowerLV;          // Real LV
  MUINT32 u4LumStep;         // IIR LUM SPEED
  MUINT32 u4SatStep;         // IIR SAT SPEED
  MUINT32 u4HueStep;         // IIR HUE SPEED
  MUINT32 u4CapSmoothEN;     // Capture smooth enable
  MUINT32 u4C3DModeSel;      // C3D_MODE_SEL (0:9x9x9 1:17x17x17)
  MUINT32 u4AdvanceMode;     // Tuning Mode Sel (0: YSH, 1: DLUV)
} ISP_SMOOTH_COLOR_PARAM_T;  // structure for smoothcolor parameter

typedef struct _PIECEWISE_LINEAR_CURVE {  // PIECEWISE_LINEAR_CURVE
  MINT32 Input[7];  // Input[i] => HW register POINTi (i=1~5), Input[0]:L,
                    // Input[6]:U
  MINT32 Otput[7];  // Otput[i] => not HW register             Input[0]:L,
                    // Input[6]:U
  MINT32 Slope[6];  // Slope[i] => HW register SLOPEi (i=0~5)
  MINT32 WgtLS;     // WGT_LSLOPE
  MINT32 WgtUS;     // WGT_USLOPE
} PIECEWISE_LINEAR_CURVE;  // PIECEWISE_LINEAR_CURVE structure define

typedef struct _WINDOW {     // Window structure
  PIECEWISE_LINEAR_CURVE R;  // Window R
  PIECEWISE_LINEAR_CURVE G;  // Window G
  PIECEWISE_LINEAR_CURVE B;  // Window B
} WINDOW;                    // WINDOW structure define

MINT32 ClipInt32(MINT32 input, MINT32 upper, MINT32 lower) {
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

/*
 * This function do IIR
 */
MUINT32 IIR(MUINT32 current, MUINT32 target, MUINT32 step) {
  MINT32 delta = current - target;
  if (abs(delta) > step) {
    if (current > target) {
      current = current - step;
    } else if (current < target) {
      current = current + step;
    }
  } else {
    current = target;
  }

  return current;
}

/*
 * This function check if mired CT is boundary
 */
MBOOL IsMiredBoundary(MUINT32 u4RealMired,
                      MUINT32 u4UpperMired,
                      MUINT32 u4LowerMired) {
  if (u4UpperMired == u4LowerMired || u4RealMired == 0 || u4UpperMired == 0 ||
      u4LowerMired == 0)  // Mired Boundary
    return MTRUE;
  else
    return MFALSE;
}

/*
 * This function check if LV is boundary
 */
MBOOL IsLVBoundary(MINT32 i4RealLV, MINT32 i4UpperLV, MINT32 i4LowerLV) {
  if (i4UpperLV == i4LowerLV)  // LV Boundary
    return MTRUE;
  else
    return MFALSE;
}

/*
 * This function do mired CT interpolation
 */
MINT32 InterParamByMired(MUINT32 u4RealMired,
                         MUINT32 u4UpperMired,
                         MUINT32 u4LowerMired,
                         MINT32 i4ParamUpperMired,
                         MINT32 i4ParamLowerMired) {
  MINT32 i4ParamRealMired = 0;
  MUINT32 u4HalfMired = (u4LowerMired - u4UpperMired) >>
                        1;  // for rounding, Note : LowerCT < RealCT < UpperCT
                            // => LowerMired > RealMired > UpperMired

  if (IsMiredBoundary(u4RealMired, u4UpperMired, u4LowerMired)) {
    i4ParamRealMired = i4ParamUpperMired;
  } else {
    if (i4ParamLowerMired < i4ParamUpperMired)
      i4ParamRealMired =
          i4ParamUpperMired - ((i4ParamUpperMired - i4ParamLowerMired) *
                                   (u4RealMired - u4UpperMired) +
                               u4HalfMired) /
                                  (u4LowerMired - u4UpperMired);
    else
      i4ParamRealMired =
          i4ParamUpperMired + ((i4ParamLowerMired - i4ParamUpperMired) *
                                   (u4RealMired - u4UpperMired) +
                               u4HalfMired) /
                                  (u4LowerMired - u4UpperMired);
  }

  return i4ParamRealMired;
}

/*
 * This function do LV interpolation
 */
MINT32 InterParamByLV(MINT32 i4RealLV,
                      MINT32 i4UpperLV,
                      MINT32 i4LowerLV,
                      MINT32 i4ParamUpperLV,
                      MINT32 i4ParamLowerLV) {
  MINT32 i4ParamRealLV = 0;
  MINT32 i4HalfLV = (i4UpperLV - i4LowerLV) >> 1;  // for rounding

  if (IsLVBoundary(i4RealLV, i4UpperLV, i4LowerLV)) {
    i4ParamRealLV = i4ParamLowerLV;
  } else {
    if (i4ParamUpperLV < i4ParamLowerLV)
      i4ParamRealLV = i4ParamLowerLV - ((i4ParamLowerLV - i4ParamUpperLV) *
                                            (i4RealLV - i4LowerLV) +
                                        i4HalfLV) /
                                           (i4UpperLV - i4LowerLV);
    else
      i4ParamRealLV = i4ParamLowerLV + ((i4ParamUpperLV - i4ParamLowerLV) *
                                            (i4RealLV - i4LowerLV) +
                                        i4HalfLV) /
                                           (i4UpperLV - i4LowerLV);
  }
  return i4ParamRealLV;
}

/*
 * This function do interpolation interpolation by 2 direction which are CT and
 * LV Fistly, do CT direction and then LV direction
 */
MINT32 InterParam_Color(MINT32 i4RealLV,
                        MINT32 i4UpperLV,
                        MINT32 i4LowerLV,
                        MUINT32 u4RealMired,
                        MUINT32 u4UpperMired,
                        MUINT32 u4LowerMired,
                        MINT32 i4ParamLvLoMiredLo,
                        MINT32 i4ParamLvLoMiredUp,
                        MINT32 i4ParamLvUpMiredLo,
                        MINT32 i4ParamLvUpMiredUp) {
  MINT32 i4ParamRealMiredUpperLV = 0;
  MINT32 i4ParamRealMiredLowerLV = 0;
  MINT32 i4ParamRealMiredRealLV = 0;

  i4ParamRealMiredLowerLV =
      InterParamByMired(u4RealMired, u4UpperMired, u4LowerMired,
                        i4ParamLvLoMiredUp, i4ParamLvLoMiredLo);
  i4ParamRealMiredUpperLV =
      InterParamByMired(u4RealMired, u4UpperMired, u4LowerMired,
                        i4ParamLvUpMiredUp, i4ParamLvUpMiredLo);

  i4ParamRealMiredRealLV =
      InterParamByLV(i4RealLV, i4UpperLV, i4LowerLV, i4ParamRealMiredUpperLV,
                     i4ParamRealMiredLowerLV);

  return i4ParamRealMiredRealLV;
}

/*
 * This function assign TNC LMC as LL table when bIsInitial
 * to speed up IIR convergence
 */
MVOID Assign_TNC_LMC(isp_color_Param const& LV_Lo_CT_Lo_Tbl,
                     mtk_img_uapi_regmap_raw_tnc& rSmoothColor_Prv) {
    // set rSmoothColor_Prv.TNC_LMC as LL setting when bIsInitial
    rSmoothColor_Prv.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_L;
    rSmoothColor_Prv.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_POINT0;
    rSmoothColor_Prv.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_POINT1;
    rSmoothColor_Prv.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_POINT2;
    rSmoothColor_Prv.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_POINT3;
    rSmoothColor_Prv.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_POINT4;
    rSmoothColor_Prv.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_U;
    rSmoothColor_Prv.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_R_WGT_USLOPE;
    rSmoothColor_Prv.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_L;
    rSmoothColor_Prv.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_POINT0;
    rSmoothColor_Prv.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_POINT1;
    rSmoothColor_Prv.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_POINT2;
    rSmoothColor_Prv.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_POINT3;
    rSmoothColor_Prv.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_POINT4;
    rSmoothColor_Prv.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_U;
    rSmoothColor_Prv.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_G_WGT_USLOPE;
    rSmoothColor_Prv.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_L;
    rSmoothColor_Prv.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_POINT0;
    rSmoothColor_Prv.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_POINT1;
    rSmoothColor_Prv.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_POINT2;
    rSmoothColor_Prv.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_POINT3;
    rSmoothColor_Prv.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_POINT4;
    rSmoothColor_Prv.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_U;
    rSmoothColor_Prv.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W1_B_WGT_USLOPE;

    rSmoothColor_Prv.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_L;
    rSmoothColor_Prv.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_POINT0;
    rSmoothColor_Prv.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_POINT1;
    rSmoothColor_Prv.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_POINT2;
    rSmoothColor_Prv.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_POINT3;
    rSmoothColor_Prv.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_POINT4;
    rSmoothColor_Prv.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_U;
    rSmoothColor_Prv.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_R_WGT_USLOPE;
    rSmoothColor_Prv.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_L;
    rSmoothColor_Prv.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_POINT0;
    rSmoothColor_Prv.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_POINT1;
    rSmoothColor_Prv.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_POINT2;
    rSmoothColor_Prv.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_POINT3;
    rSmoothColor_Prv.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_POINT4;
    rSmoothColor_Prv.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_U;
    rSmoothColor_Prv.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_G_WGT_USLOPE;
    rSmoothColor_Prv.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_L;
    rSmoothColor_Prv.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_POINT0;
    rSmoothColor_Prv.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_POINT1;
    rSmoothColor_Prv.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_POINT2;
    rSmoothColor_Prv.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_POINT3;
    rSmoothColor_Prv.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_POINT4;
    rSmoothColor_Prv.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_U;
    rSmoothColor_Prv.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W2_B_WGT_USLOPE;

    rSmoothColor_Prv.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_L;
    rSmoothColor_Prv.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_POINT0;
    rSmoothColor_Prv.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_POINT1;
    rSmoothColor_Prv.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_POINT2;
    rSmoothColor_Prv.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_POINT3;
    rSmoothColor_Prv.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_POINT4;
    rSmoothColor_Prv.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_U;
    rSmoothColor_Prv.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_R_WGT_USLOPE;
    rSmoothColor_Prv.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_L;
    rSmoothColor_Prv.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_POINT0;
    rSmoothColor_Prv.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_POINT1;
    rSmoothColor_Prv.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_POINT2;
    rSmoothColor_Prv.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_POINT3;
    rSmoothColor_Prv.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_POINT4;
    rSmoothColor_Prv.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_U;
    rSmoothColor_Prv.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_G_WGT_USLOPE;
    rSmoothColor_Prv.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_L =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_L;
    rSmoothColor_Prv.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_POINT0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_POINT0;
    rSmoothColor_Prv.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_POINT1;
    rSmoothColor_Prv.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_POINT2;
    rSmoothColor_Prv.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_POINT3;
    rSmoothColor_Prv.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_POINT4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_POINT4;
    rSmoothColor_Prv.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_U =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_U;
    rSmoothColor_Prv.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE0 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_SLOPE0;
    rSmoothColor_Prv.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE1 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_SLOPE1;
    rSmoothColor_Prv.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE2 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_SLOPE2;
    rSmoothColor_Prv.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE3 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_SLOPE3;
    rSmoothColor_Prv.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE4 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_SLOPE4;
    rSmoothColor_Prv.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE5 =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_SLOPE5;
    rSmoothColor_Prv.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_LSLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_WGT_LSLOPE;
    rSmoothColor_Prv.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_USLOPE =
        LV_Lo_CT_Lo_Tbl.TNC_LMC_W3_B_WGT_USLOPE;
}

#if defined(ISP_HAL_MT8195)
// Read previous LMC TBL
MVOID Read_Prv_TBL(WINDOW& Final_W1,
                   WINDOW& Final_W2,
                   WINDOW& Final_W3,
                   ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL) {
  Final_W1.R.Input[0] = rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_L;
  Final_W1.R.Input[1] = rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_POINT0;
  Final_W1.R.Input[2] = rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT1;
  Final_W1.R.Input[3] = rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT2;
  Final_W1.R.Input[4] = rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT3;
  Final_W1.R.Input[5] = rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_POINT4;
  Final_W1.R.Input[6] = rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_U;
  Final_W1.R.Slope[0] = rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_SLOPE0;
  Final_W1.R.Slope[1] = rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_SLOPE1;
  Final_W1.R.Slope[2] = rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE2;
  Final_W1.R.Slope[3] = rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE3;
  Final_W1.R.Slope[4] = rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE4;
  Final_W1.R.Slope[5] = rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE5;
  Final_W1.R.WgtLS = rSmoothCOLOR_TBL.lmc_w1_r_4.bits.TNC_LMC_W1_R_WGT_LSLOPE;
  Final_W1.R.WgtUS = rSmoothCOLOR_TBL.lmc_w1_r_4.bits.TNC_LMC_W1_R_WGT_USLOPE;
  Final_W1.G.Input[0] = rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_L;
  Final_W1.G.Input[1] = rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_POINT0;
  Final_W1.G.Input[2] = rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT1;
  Final_W1.G.Input[3] = rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT2;
  Final_W1.G.Input[4] = rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT3;
  Final_W1.G.Input[5] = rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_POINT4;
  Final_W1.G.Input[6] = rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_U;
  Final_W1.G.Slope[0] = rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_SLOPE0;
  Final_W1.G.Slope[1] = rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_SLOPE1;
  Final_W1.G.Slope[2] = rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE2;
  Final_W1.G.Slope[3] = rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE3;
  Final_W1.G.Slope[4] = rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE4;
  Final_W1.G.Slope[5] = rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE5;
  Final_W1.G.WgtLS = rSmoothCOLOR_TBL.lmc_w1_g_4.bits.TNC_LMC_W1_G_WGT_LSLOPE;
  Final_W1.G.WgtUS = rSmoothCOLOR_TBL.lmc_w1_g_4.bits.TNC_LMC_W1_G_WGT_USLOPE;
  Final_W1.B.Input[0] = rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_L;
  Final_W1.B.Input[1] = rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_POINT0;
  Final_W1.B.Input[2] = rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT1;
  Final_W1.B.Input[3] = rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT2;
  Final_W1.B.Input[4] = rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT3;
  Final_W1.B.Input[5] = rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_POINT4;
  Final_W1.B.Input[6] = rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_U;
  Final_W1.B.Slope[0] = rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_SLOPE0;
  Final_W1.B.Slope[1] = rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_SLOPE1;
  Final_W1.B.Slope[2] = rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE2;
  Final_W1.B.Slope[3] = rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE3;
  Final_W1.B.Slope[4] = rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE4;
  Final_W1.B.Slope[5] = rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE5;
  Final_W1.B.WgtLS = rSmoothCOLOR_TBL.lmc_w1_b_4.bits.TNC_LMC_W1_B_WGT_LSLOPE;
  Final_W1.B.WgtUS = rSmoothCOLOR_TBL.lmc_w1_b_4.bits.TNC_LMC_W1_B_WGT_USLOPE;

  Final_W2.R.Input[0] = rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_L;
  Final_W2.R.Input[1] = rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_POINT0;
  Final_W2.R.Input[2] = rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT1;
  Final_W2.R.Input[3] = rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT2;
  Final_W2.R.Input[4] = rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT3;
  Final_W2.R.Input[5] = rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_POINT4;
  Final_W2.R.Input[6] = rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_U;
  Final_W2.R.Slope[0] = rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_SLOPE0;
  Final_W2.R.Slope[1] = rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_SLOPE1;
  Final_W2.R.Slope[2] = rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE2;
  Final_W2.R.Slope[3] = rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE3;
  Final_W2.R.Slope[4] = rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE4;
  Final_W2.R.Slope[5] = rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE5;
  Final_W2.R.WgtLS = rSmoothCOLOR_TBL.lmc_w2_r_4.bits.TNC_LMC_W2_R_WGT_LSLOPE;
  Final_W2.R.WgtUS = rSmoothCOLOR_TBL.lmc_w2_r_4.bits.TNC_LMC_W2_R_WGT_USLOPE;
  Final_W2.G.Input[0] = rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_L;
  Final_W2.G.Input[1] = rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_POINT0;
  Final_W2.G.Input[2] = rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT1;
  Final_W2.G.Input[3] = rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT2;
  Final_W2.G.Input[4] = rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT3;
  Final_W2.G.Input[5] = rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_POINT4;
  Final_W2.G.Input[6] = rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_U;
  Final_W2.G.Slope[0] = rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_SLOPE0;
  Final_W2.G.Slope[1] = rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_SLOPE1;
  Final_W2.G.Slope[2] = rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE2;
  Final_W2.G.Slope[3] = rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE3;
  Final_W2.G.Slope[4] = rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE4;
  Final_W2.G.Slope[5] = rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE5;
  Final_W2.G.WgtLS = rSmoothCOLOR_TBL.lmc_w2_g_4.bits.TNC_LMC_W2_G_WGT_LSLOPE;
  Final_W2.G.WgtUS = rSmoothCOLOR_TBL.lmc_w2_g_4.bits.TNC_LMC_W2_G_WGT_USLOPE;
  Final_W2.B.Input[0] = rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_L;
  Final_W2.B.Input[1] = rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_POINT0;
  Final_W2.B.Input[2] = rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT1;
  Final_W2.B.Input[3] = rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT2;
  Final_W2.B.Input[4] = rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT3;
  Final_W2.B.Input[5] = rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_POINT4;
  Final_W2.B.Input[6] = rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_U;
  Final_W2.B.Slope[0] = rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_SLOPE0;
  Final_W2.B.Slope[1] = rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_SLOPE1;
  Final_W2.B.Slope[2] = rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE2;
  Final_W2.B.Slope[3] = rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE3;
  Final_W2.B.Slope[4] = rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE4;
  Final_W2.B.Slope[5] = rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE5;
  Final_W2.B.WgtLS = rSmoothCOLOR_TBL.lmc_w2_b_4.bits.TNC_LMC_W2_B_WGT_LSLOPE;
  Final_W2.B.WgtUS = rSmoothCOLOR_TBL.lmc_w2_b_4.bits.TNC_LMC_W2_B_WGT_USLOPE;

  Final_W3.R.Input[0] = rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_L;
  Final_W3.R.Input[1] = rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_POINT0;
  Final_W3.R.Input[2] = rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT1;
  Final_W3.R.Input[3] = rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT2;
  Final_W3.R.Input[4] = rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT3;
  Final_W3.R.Input[5] = rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_POINT4;
  Final_W3.R.Input[6] = rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_U;
  Final_W3.R.Slope[0] = rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_SLOPE0;
  Final_W3.R.Slope[1] = rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_SLOPE1;
  Final_W3.R.Slope[2] = rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE2;
  Final_W3.R.Slope[3] = rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE3;
  Final_W3.R.Slope[4] = rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE4;
  Final_W3.R.Slope[5] = rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE5;
  Final_W3.R.WgtLS = rSmoothCOLOR_TBL.lmc_w3_r_4.bits.TNC_LMC_W3_R_WGT_LSLOPE;
  Final_W3.R.WgtUS = rSmoothCOLOR_TBL.lmc_w3_r_4.bits.TNC_LMC_W3_R_WGT_USLOPE;
  Final_W3.G.Input[0] = rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_L;
  Final_W3.G.Input[1] = rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_POINT0;
  Final_W3.G.Input[2] = rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT1;
  Final_W3.G.Input[3] = rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT2;
  Final_W3.G.Input[4] = rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT3;
  Final_W3.G.Input[5] = rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_POINT4;
  Final_W3.G.Input[6] = rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_U;
  Final_W3.G.Slope[0] = rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_SLOPE0;
  Final_W3.G.Slope[1] = rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_SLOPE1;
  Final_W3.G.Slope[2] = rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE2;
  Final_W3.G.Slope[3] = rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE3;
  Final_W3.G.Slope[4] = rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE4;
  Final_W3.G.Slope[5] = rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE5;
  Final_W3.G.WgtLS = rSmoothCOLOR_TBL.lmc_w3_g_4.bits.TNC_LMC_W3_G_WGT_LSLOPE;
  Final_W3.G.WgtUS = rSmoothCOLOR_TBL.lmc_w3_g_4.bits.TNC_LMC_W3_G_WGT_USLOPE;
  Final_W3.B.Input[0] = rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_L;
  Final_W3.B.Input[1] = rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_POINT0;
  Final_W3.B.Input[2] = rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT1;
  Final_W3.B.Input[3] = rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT2;
  Final_W3.B.Input[4] = rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT3;
  Final_W3.B.Input[5] = rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_POINT4;
  Final_W3.B.Input[6] = rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_U;
  Final_W3.B.Slope[0] = rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_SLOPE0;
  Final_W3.B.Slope[1] = rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_SLOPE1;
  Final_W3.B.Slope[2] = rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE2;
  Final_W3.B.Slope[3] = rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE3;
  Final_W3.B.Slope[4] = rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE4;
  Final_W3.B.Slope[5] = rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE5;
  Final_W3.B.WgtLS = rSmoothCOLOR_TBL.lmc_w3_b_4.bits.TNC_LMC_W3_B_WGT_LSLOPE;
  Final_W3.B.WgtUS = rSmoothCOLOR_TBL.lmc_w3_b_4.bits.TNC_LMC_W3_B_WGT_USLOPE;
}
#endif

// Read previous LMC TBL
MVOID Read_Prv_TBL_DRV(WINDOW& Final_W1,
                       WINDOW& Final_W2,
                       WINDOW& Final_W3,
                       mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL) {
  Final_W1.R.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_L;
  Final_W1.R.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_POINT0;
  Final_W1.R.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT1;
  Final_W1.R.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT2;
  Final_W1.R.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT3;
  Final_W1.R.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_POINT4;
  Final_W1.R.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_U;
  Final_W1.R.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE0;
  Final_W1.R.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE1;
  Final_W1.R.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE2;
  Final_W1.R.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE3;
  Final_W1.R.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE4;
  Final_W1.R.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE5;
  Final_W1.R.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_LSLOPE;
  Final_W1.R.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_USLOPE;
  Final_W1.G.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_L;
  Final_W1.G.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_POINT0;
  Final_W1.G.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT1;
  Final_W1.G.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT2;
  Final_W1.G.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT3;
  Final_W1.G.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_POINT4;
  Final_W1.G.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_U;
  Final_W1.G.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE0;
  Final_W1.G.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE1;
  Final_W1.G.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE2;
  Final_W1.G.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE3;
  Final_W1.G.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE4;
  Final_W1.G.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE5;
  Final_W1.G.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_LSLOPE;
  Final_W1.G.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_USLOPE;
  Final_W1.B.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_L;
  Final_W1.B.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_POINT0;
  Final_W1.B.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT1;
  Final_W1.B.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT2;
  Final_W1.B.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT3;
  Final_W1.B.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_POINT4;
  Final_W1.B.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_U;
  Final_W1.B.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE0;
  Final_W1.B.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE1;
  Final_W1.B.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE2;
  Final_W1.B.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE3;
  Final_W1.B.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE4;
  Final_W1.B.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE5;
  Final_W1.B.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_LSLOPE;
  Final_W1.B.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_USLOPE;

  Final_W2.R.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_L;
  Final_W2.R.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_POINT0;
  Final_W2.R.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT1;
  Final_W2.R.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT2;
  Final_W2.R.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT3;
  Final_W2.R.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_POINT4;
  Final_W2.R.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_U;
  Final_W2.R.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE0;
  Final_W2.R.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE1;
  Final_W2.R.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE2;
  Final_W2.R.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE3;
  Final_W2.R.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE4;
  Final_W2.R.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE5;
  Final_W2.R.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_LSLOPE;
  Final_W2.R.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_USLOPE;
  Final_W2.G.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_L;
  Final_W2.G.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_POINT0;
  Final_W2.G.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT1;
  Final_W2.G.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT2;
  Final_W2.G.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT3;
  Final_W2.G.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_POINT4;
  Final_W2.G.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_U;
  Final_W2.G.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE0;
  Final_W2.G.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE1;
  Final_W2.G.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE2;
  Final_W2.G.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE3;
  Final_W2.G.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE4;
  Final_W2.G.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE5;
  Final_W2.G.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_LSLOPE;
  Final_W2.G.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_USLOPE;
  Final_W2.B.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_L;
  Final_W2.B.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_POINT0;
  Final_W2.B.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT1;
  Final_W2.B.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT2;
  Final_W2.B.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT3;
  Final_W2.B.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_POINT4;
  Final_W2.B.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_U;
  Final_W2.B.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE0;
  Final_W2.B.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE1;
  Final_W2.B.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE2;
  Final_W2.B.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE3;
  Final_W2.B.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE4;
  Final_W2.B.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE5;
  Final_W2.B.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_LSLOPE;
  Final_W2.B.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_USLOPE;

  Final_W3.R.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_L;
  Final_W3.R.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_POINT0;
  Final_W3.R.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT1;
  Final_W3.R.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT2;
  Final_W3.R.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT3;
  Final_W3.R.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_POINT4;
  Final_W3.R.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_U;
  Final_W3.R.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE0;
  Final_W3.R.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE1;
  Final_W3.R.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE2;
  Final_W3.R.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE3;
  Final_W3.R.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE4;
  Final_W3.R.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE5;
  Final_W3.R.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_LSLOPE;
  Final_W3.R.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_USLOPE;
  Final_W3.G.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_L;
  Final_W3.G.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_POINT0;
  Final_W3.G.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT1;
  Final_W3.G.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT2;
  Final_W3.G.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT3;
  Final_W3.G.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_POINT4;
  Final_W3.G.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_U;
  Final_W3.G.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE0;
  Final_W3.G.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE1;
  Final_W3.G.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE2;
  Final_W3.G.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE3;
  Final_W3.G.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE4;
  Final_W3.G.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE5;
  Final_W3.G.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_LSLOPE;
  Final_W3.G.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_USLOPE;
  Final_W3.B.Input[0] = rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_L;
  Final_W3.B.Input[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_POINT0;
  Final_W3.B.Input[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT1;
  Final_W3.B.Input[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT2;
  Final_W3.B.Input[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT3;
  Final_W3.B.Input[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_POINT4;
  Final_W3.B.Input[6] = rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_U;
  Final_W3.B.Slope[0] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE0;
  Final_W3.B.Slope[1] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE1;
  Final_W3.B.Slope[2] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE2;
  Final_W3.B.Slope[3] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE3;
  Final_W3.B.Slope[4] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE4;
  Final_W3.B.Slope[5] =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE5;
  Final_W3.B.WgtLS =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_LSLOPE;
  Final_W3.B.WgtUS =
      rSmoothCOLOR_TBL.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_USLOPE;
}

// Write Final FWLMC TBL to SmoothFWLMC
MVOID Read_FWLMC_TBL_Prv(WINDOW& Final_W1,
                         WINDOW& Final_W2,
                         WINDOW& Final_W3,
                         isp_fwlmc_Param& SmoothFWLMC) {
  // Final_W1
  Final_W1.R.Input[0] = SmoothFWLMC.FW_LMC_H_W1_L;
  Final_W1.R.Input[1] = SmoothFWLMC.FW_LMC_H_W1_POINT0;
  Final_W1.R.Input[2] = SmoothFWLMC.FW_LMC_H_W1_POINT1;
  Final_W1.R.Input[3] = SmoothFWLMC.FW_LMC_H_W1_POINT2;
  Final_W1.R.Input[4] = SmoothFWLMC.FW_LMC_H_W1_POINT3;
  Final_W1.R.Input[5] = SmoothFWLMC.FW_LMC_H_W1_POINT4;
  Final_W1.R.Input[6] = SmoothFWLMC.FW_LMC_H_W1_U;

  // deal with Hue crossing 0 degree if 0 (360) degree = 1024 code
  MUINT32 i = 0;
  for (i = 0; i < 6; i++) {
    if (Final_W1.R.Input[i + 1] < Final_W1.R.Input[i]) {
      Final_W1.R.Input[i + 1] = Final_W1.R.Input[i + 1] + 1024;

      COLOR_LOG_IF(debugDump,
                   "[%s()] Read_FWLMC_TBL_Prv Final_W1 Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, Final_W1.R.Input[i],
                   Final_W1.R.Input[i + 1] - 1024, Final_W1.R.Input[i + 1]);
    }
  }

  Final_W1.R.Slope[0] = SmoothFWLMC.FW_LMC_H_W1_SLOPE0;
  Final_W1.R.Slope[1] = SmoothFWLMC.FW_LMC_H_W1_SLOPE1;
  Final_W1.R.Slope[2] = SmoothFWLMC.FW_LMC_H_W1_SLOPE2;
  Final_W1.R.Slope[3] = SmoothFWLMC.FW_LMC_H_W1_SLOPE3;
  Final_W1.R.Slope[4] = SmoothFWLMC.FW_LMC_H_W1_SLOPE4;
  Final_W1.R.Slope[5] = SmoothFWLMC.FW_LMC_H_W1_SLOPE5;
  Final_W1.R.WgtLS = SmoothFWLMC.FW_LMC_H_W1_WGT_LSLOPE;
  Final_W1.R.WgtUS = SmoothFWLMC.FW_LMC_H_W1_WGT_USLOPE;
  Final_W1.G.Input[0] = SmoothFWLMC.FW_LMC_Y_W1_L;
  Final_W1.G.Input[1] = SmoothFWLMC.FW_LMC_Y_W1_POINT0;
  Final_W1.G.Input[2] = SmoothFWLMC.FW_LMC_Y_W1_POINT1;
  Final_W1.G.Input[3] = SmoothFWLMC.FW_LMC_Y_W1_POINT2;
  Final_W1.G.Input[4] = SmoothFWLMC.FW_LMC_Y_W1_POINT3;
  Final_W1.G.Input[5] = SmoothFWLMC.FW_LMC_Y_W1_POINT4;
  Final_W1.G.Input[6] = SmoothFWLMC.FW_LMC_Y_W1_U;
  Final_W1.G.Slope[0] = SmoothFWLMC.FW_LMC_Y_W1_SLOPE0;
  Final_W1.G.Slope[1] = SmoothFWLMC.FW_LMC_Y_W1_SLOPE1;
  Final_W1.G.Slope[2] = SmoothFWLMC.FW_LMC_Y_W1_SLOPE2;
  Final_W1.G.Slope[3] = SmoothFWLMC.FW_LMC_Y_W1_SLOPE3;
  Final_W1.G.Slope[4] = SmoothFWLMC.FW_LMC_Y_W1_SLOPE4;
  Final_W1.G.Slope[5] = SmoothFWLMC.FW_LMC_Y_W1_SLOPE5;
  Final_W1.G.WgtLS = SmoothFWLMC.FW_LMC_Y_W1_WGT_LSLOPE;
  Final_W1.G.WgtUS = SmoothFWLMC.FW_LMC_Y_W1_WGT_USLOPE;
  Final_W1.B.Input[0] = SmoothFWLMC.FW_LMC_S_W1_L;
  Final_W1.B.Input[1] = SmoothFWLMC.FW_LMC_S_W1_POINT0;
  Final_W1.B.Input[2] = SmoothFWLMC.FW_LMC_S_W1_POINT1;
  Final_W1.B.Input[3] = SmoothFWLMC.FW_LMC_S_W1_POINT2;
  Final_W1.B.Input[4] = SmoothFWLMC.FW_LMC_S_W1_POINT3;
  Final_W1.B.Input[5] = SmoothFWLMC.FW_LMC_S_W1_POINT4;
  Final_W1.B.Input[6] = SmoothFWLMC.FW_LMC_S_W1_U;
  Final_W1.B.Slope[0] = SmoothFWLMC.FW_LMC_S_W1_SLOPE0;
  Final_W1.B.Slope[1] = SmoothFWLMC.FW_LMC_S_W1_SLOPE1;
  Final_W1.B.Slope[2] = SmoothFWLMC.FW_LMC_S_W1_SLOPE2;
  Final_W1.B.Slope[3] = SmoothFWLMC.FW_LMC_S_W1_SLOPE3;
  Final_W1.B.Slope[4] = SmoothFWLMC.FW_LMC_S_W1_SLOPE4;
  Final_W1.B.Slope[5] = SmoothFWLMC.FW_LMC_S_W1_SLOPE5;
  Final_W1.B.WgtLS = SmoothFWLMC.FW_LMC_S_W1_WGT_LSLOPE;
  Final_W1.B.WgtUS = SmoothFWLMC.FW_LMC_S_W1_WGT_USLOPE;

  // Final_W2
  Final_W2.R.Input[0] = SmoothFWLMC.FW_LMC_H_W2_L;
  Final_W2.R.Input[1] = SmoothFWLMC.FW_LMC_H_W2_POINT0;
  Final_W2.R.Input[2] = SmoothFWLMC.FW_LMC_H_W2_POINT1;
  Final_W2.R.Input[3] = SmoothFWLMC.FW_LMC_H_W2_POINT2;
  Final_W2.R.Input[4] = SmoothFWLMC.FW_LMC_H_W2_POINT3;
  Final_W2.R.Input[5] = SmoothFWLMC.FW_LMC_H_W2_POINT4;
  Final_W2.R.Input[6] = SmoothFWLMC.FW_LMC_H_W2_U;

  // deal with Hue crossing 0 degree
  for (i = 0; i < 6; i++) {
    if (Final_W2.R.Input[i + 1] < Final_W2.R.Input[i]) {
      Final_W2.R.Input[i + 1] = Final_W2.R.Input[i + 1] + 1024;

      COLOR_LOG_IF(debugDump,
                   "[%s()] Read_FWLMC_TBL_Prv Final_W2 Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, Final_W2.R.Input[i],
                   Final_W2.R.Input[i + 1] - 1024, Final_W2.R.Input[i + 1]);
    }
  }

  Final_W2.R.Slope[0] = SmoothFWLMC.FW_LMC_H_W2_SLOPE0;
  Final_W2.R.Slope[1] = SmoothFWLMC.FW_LMC_H_W2_SLOPE1;
  Final_W2.R.Slope[2] = SmoothFWLMC.FW_LMC_H_W2_SLOPE2;
  Final_W2.R.Slope[3] = SmoothFWLMC.FW_LMC_H_W2_SLOPE3;
  Final_W2.R.Slope[4] = SmoothFWLMC.FW_LMC_H_W2_SLOPE4;
  Final_W2.R.Slope[5] = SmoothFWLMC.FW_LMC_H_W2_SLOPE5;
  Final_W2.R.WgtLS = SmoothFWLMC.FW_LMC_H_W2_WGT_LSLOPE;
  Final_W2.R.WgtUS = SmoothFWLMC.FW_LMC_H_W2_WGT_USLOPE;
  Final_W2.G.Input[0] = SmoothFWLMC.FW_LMC_Y_W2_L;
  Final_W2.G.Input[1] = SmoothFWLMC.FW_LMC_Y_W2_POINT0;
  Final_W2.G.Input[2] = SmoothFWLMC.FW_LMC_Y_W2_POINT1;
  Final_W2.G.Input[3] = SmoothFWLMC.FW_LMC_Y_W2_POINT2;
  Final_W2.G.Input[4] = SmoothFWLMC.FW_LMC_Y_W2_POINT3;
  Final_W2.G.Input[5] = SmoothFWLMC.FW_LMC_Y_W2_POINT4;
  Final_W2.G.Input[6] = SmoothFWLMC.FW_LMC_Y_W2_U;
  Final_W2.G.Slope[0] = SmoothFWLMC.FW_LMC_Y_W2_SLOPE0;
  Final_W2.G.Slope[1] = SmoothFWLMC.FW_LMC_Y_W2_SLOPE1;
  Final_W2.G.Slope[2] = SmoothFWLMC.FW_LMC_Y_W2_SLOPE2;
  Final_W2.G.Slope[3] = SmoothFWLMC.FW_LMC_Y_W2_SLOPE3;
  Final_W2.G.Slope[4] = SmoothFWLMC.FW_LMC_Y_W2_SLOPE4;
  Final_W2.G.Slope[5] = SmoothFWLMC.FW_LMC_Y_W2_SLOPE5;
  Final_W2.G.WgtLS = SmoothFWLMC.FW_LMC_Y_W2_WGT_LSLOPE;
  Final_W2.G.WgtUS = SmoothFWLMC.FW_LMC_Y_W2_WGT_USLOPE;
  Final_W2.B.Input[0] = SmoothFWLMC.FW_LMC_S_W2_L;
  Final_W2.B.Input[1] = SmoothFWLMC.FW_LMC_S_W2_POINT0;
  Final_W2.B.Input[2] = SmoothFWLMC.FW_LMC_S_W2_POINT1;
  Final_W2.B.Input[3] = SmoothFWLMC.FW_LMC_S_W2_POINT2;
  Final_W2.B.Input[4] = SmoothFWLMC.FW_LMC_S_W2_POINT3;
  Final_W2.B.Input[5] = SmoothFWLMC.FW_LMC_S_W2_POINT4;
  Final_W2.B.Input[6] = SmoothFWLMC.FW_LMC_S_W2_U;
  Final_W2.B.Slope[0] = SmoothFWLMC.FW_LMC_S_W2_SLOPE0;
  Final_W2.B.Slope[1] = SmoothFWLMC.FW_LMC_S_W2_SLOPE1;
  Final_W2.B.Slope[2] = SmoothFWLMC.FW_LMC_S_W2_SLOPE2;
  Final_W2.B.Slope[3] = SmoothFWLMC.FW_LMC_S_W2_SLOPE3;
  Final_W2.B.Slope[4] = SmoothFWLMC.FW_LMC_S_W2_SLOPE4;
  Final_W2.B.Slope[5] = SmoothFWLMC.FW_LMC_S_W2_SLOPE5;
  Final_W2.B.WgtLS = SmoothFWLMC.FW_LMC_S_W2_WGT_LSLOPE;
  Final_W2.B.WgtUS = SmoothFWLMC.FW_LMC_S_W2_WGT_USLOPE;

  // Final_W3
  Final_W3.R.Input[0] = SmoothFWLMC.FW_LMC_H_W3_L;
  Final_W3.R.Input[1] = SmoothFWLMC.FW_LMC_H_W3_POINT0;
  Final_W3.R.Input[2] = SmoothFWLMC.FW_LMC_H_W3_POINT1;
  Final_W3.R.Input[3] = SmoothFWLMC.FW_LMC_H_W3_POINT2;
  Final_W3.R.Input[4] = SmoothFWLMC.FW_LMC_H_W3_POINT3;
  Final_W3.R.Input[5] = SmoothFWLMC.FW_LMC_H_W3_POINT4;
  Final_W3.R.Input[6] = SmoothFWLMC.FW_LMC_H_W3_U;

  // deal with Hue crossing 0 degree
  for (i = 0; i < 6; i++) {
    if (Final_W3.R.Input[i + 1] < Final_W3.R.Input[i]) {
      Final_W3.R.Input[i + 1] = Final_W3.R.Input[i + 1] + 1024;

      COLOR_LOG_IF(debugDump,
                   "[%s()] Read_FWLMC_TBL_Prv Final_W3 Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, Final_W3.R.Input[i],
                   Final_W3.R.Input[i + 1] - 1024, Final_W3.R.Input[i + 1]);
    }
  }

  Final_W3.R.Slope[0] = SmoothFWLMC.FW_LMC_H_W3_SLOPE0;
  Final_W3.R.Slope[1] = SmoothFWLMC.FW_LMC_H_W3_SLOPE1;
  Final_W3.R.Slope[2] = SmoothFWLMC.FW_LMC_H_W3_SLOPE2;
  Final_W3.R.Slope[3] = SmoothFWLMC.FW_LMC_H_W3_SLOPE3;
  Final_W3.R.Slope[4] = SmoothFWLMC.FW_LMC_H_W3_SLOPE4;
  Final_W3.R.Slope[5] = SmoothFWLMC.FW_LMC_H_W3_SLOPE5;
  Final_W3.R.WgtLS = SmoothFWLMC.FW_LMC_H_W3_WGT_LSLOPE;
  Final_W3.R.WgtUS = SmoothFWLMC.FW_LMC_H_W3_WGT_USLOPE;
  Final_W3.G.Input[0] = SmoothFWLMC.FW_LMC_Y_W3_L;
  Final_W3.G.Input[1] = SmoothFWLMC.FW_LMC_Y_W3_POINT0;
  Final_W3.G.Input[2] = SmoothFWLMC.FW_LMC_Y_W3_POINT1;
  Final_W3.G.Input[3] = SmoothFWLMC.FW_LMC_Y_W3_POINT2;
  Final_W3.G.Input[4] = SmoothFWLMC.FW_LMC_Y_W3_POINT3;
  Final_W3.G.Input[5] = SmoothFWLMC.FW_LMC_Y_W3_POINT4;
  Final_W3.G.Input[6] = SmoothFWLMC.FW_LMC_Y_W3_U;
  Final_W3.G.Slope[0] = SmoothFWLMC.FW_LMC_Y_W3_SLOPE0;
  Final_W3.G.Slope[1] = SmoothFWLMC.FW_LMC_Y_W3_SLOPE1;
  Final_W3.G.Slope[2] = SmoothFWLMC.FW_LMC_Y_W3_SLOPE2;
  Final_W3.G.Slope[3] = SmoothFWLMC.FW_LMC_Y_W3_SLOPE3;
  Final_W3.G.Slope[4] = SmoothFWLMC.FW_LMC_Y_W3_SLOPE4;
  Final_W3.G.Slope[5] = SmoothFWLMC.FW_LMC_Y_W3_SLOPE5;
  Final_W3.G.WgtLS = SmoothFWLMC.FW_LMC_Y_W3_WGT_LSLOPE;
  Final_W3.G.WgtUS = SmoothFWLMC.FW_LMC_Y_W3_WGT_USLOPE;
  Final_W3.B.Input[0] = SmoothFWLMC.FW_LMC_S_W3_L;
  Final_W3.B.Input[1] = SmoothFWLMC.FW_LMC_S_W3_POINT0;
  Final_W3.B.Input[2] = SmoothFWLMC.FW_LMC_S_W3_POINT1;
  Final_W3.B.Input[3] = SmoothFWLMC.FW_LMC_S_W3_POINT2;
  Final_W3.B.Input[4] = SmoothFWLMC.FW_LMC_S_W3_POINT3;
  Final_W3.B.Input[5] = SmoothFWLMC.FW_LMC_S_W3_POINT4;
  Final_W3.B.Input[6] = SmoothFWLMC.FW_LMC_S_W3_U;
  Final_W3.B.Slope[0] = SmoothFWLMC.FW_LMC_S_W3_SLOPE0;
  Final_W3.B.Slope[1] = SmoothFWLMC.FW_LMC_S_W3_SLOPE1;
  Final_W3.B.Slope[2] = SmoothFWLMC.FW_LMC_S_W3_SLOPE2;
  Final_W3.B.Slope[3] = SmoothFWLMC.FW_LMC_S_W3_SLOPE3;
  Final_W3.B.Slope[4] = SmoothFWLMC.FW_LMC_S_W3_SLOPE4;
  Final_W3.B.Slope[5] = SmoothFWLMC.FW_LMC_S_W3_SLOPE5;
  Final_W3.B.WgtLS = SmoothFWLMC.FW_LMC_S_W3_WGT_LSLOPE;
  Final_W3.B.WgtUS = SmoothFWLMC.FW_LMC_S_W3_WGT_USLOPE;
}

#if defined(ISP_HAL_MT8195)
// Write Final LMC TBL to rSmoothCOLOR_TBL
MVOID Write_Final_TBL(WINDOW& Final_W1,
                      WINDOW& Final_W2,
                      WINDOW& Final_W3,
                      ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL) {
  rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_L = Final_W1.R.Input[0];
  rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_POINT0 = Final_W1.R.Input[1];
  rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT1 = Final_W1.R.Input[2];
  rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT2 = Final_W1.R.Input[3];
  rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT3 = Final_W1.R.Input[4];
  rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_POINT4 = Final_W1.R.Input[5];
  rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_U = Final_W1.R.Input[6];
  rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_SLOPE0 = Final_W1.R.Slope[0];
  rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_SLOPE1 = Final_W1.R.Slope[1];
  rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE2 = Final_W1.R.Slope[2];
  rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE3 = Final_W1.R.Slope[3];
  rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE4 = Final_W1.R.Slope[4];
  rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE5 = Final_W1.R.Slope[5];
  rSmoothCOLOR_TBL.lmc_w1_r_4.bits.TNC_LMC_W1_R_WGT_LSLOPE = Final_W1.R.WgtLS;
  rSmoothCOLOR_TBL.lmc_w1_r_4.bits.TNC_LMC_W1_R_WGT_USLOPE = Final_W1.R.WgtUS;
  rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_L = Final_W1.G.Input[0];
  rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_POINT0 = Final_W1.G.Input[1];
  rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT1 = Final_W1.G.Input[2];
  rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT2 = Final_W1.G.Input[3];
  rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT3 = Final_W1.G.Input[4];
  rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_POINT4 = Final_W1.G.Input[5];
  rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_U = Final_W1.G.Input[6];
  rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_SLOPE0 = Final_W1.G.Slope[0];
  rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_SLOPE1 = Final_W1.G.Slope[1];
  rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE2 = Final_W1.G.Slope[2];
  rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE3 = Final_W1.G.Slope[3];
  rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE4 = Final_W1.G.Slope[4];
  rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE5 = Final_W1.G.Slope[5];
  rSmoothCOLOR_TBL.lmc_w1_g_4.bits.TNC_LMC_W1_G_WGT_LSLOPE = Final_W1.G.WgtLS;
  rSmoothCOLOR_TBL.lmc_w1_g_4.bits.TNC_LMC_W1_G_WGT_USLOPE = Final_W1.G.WgtUS;
  rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_L = Final_W1.B.Input[0];
  rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_POINT0 = Final_W1.B.Input[1];
  rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT1 = Final_W1.B.Input[2];
  rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT2 = Final_W1.B.Input[3];
  rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT3 = Final_W1.B.Input[4];
  rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_POINT4 = Final_W1.B.Input[5];
  rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_U = Final_W1.B.Input[6];
  rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_SLOPE0 = Final_W1.B.Slope[0];
  rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_SLOPE1 = Final_W1.B.Slope[1];
  rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE2 = Final_W1.B.Slope[2];
  rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE3 = Final_W1.B.Slope[3];
  rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE4 = Final_W1.B.Slope[4];
  rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE5 = Final_W1.B.Slope[5];
  rSmoothCOLOR_TBL.lmc_w1_b_4.bits.TNC_LMC_W1_B_WGT_LSLOPE = Final_W1.B.WgtLS;
  rSmoothCOLOR_TBL.lmc_w1_b_4.bits.TNC_LMC_W1_B_WGT_USLOPE = Final_W1.B.WgtUS;

  rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_L = Final_W2.R.Input[0];
  rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_POINT0 = Final_W2.R.Input[1];
  rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT1 = Final_W2.R.Input[2];
  rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT2 = Final_W2.R.Input[3];
  rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT3 = Final_W2.R.Input[4];
  rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_POINT4 = Final_W2.R.Input[5];
  rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_U = Final_W2.R.Input[6];
  rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_SLOPE0 = Final_W2.R.Slope[0];
  rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_SLOPE1 = Final_W2.R.Slope[1];
  rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE2 = Final_W2.R.Slope[2];
  rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE3 = Final_W2.R.Slope[3];
  rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE4 = Final_W2.R.Slope[4];
  rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE5 = Final_W2.R.Slope[5];
  rSmoothCOLOR_TBL.lmc_w2_r_4.bits.TNC_LMC_W2_R_WGT_LSLOPE = Final_W2.R.WgtLS;
  rSmoothCOLOR_TBL.lmc_w2_r_4.bits.TNC_LMC_W2_R_WGT_USLOPE = Final_W2.R.WgtUS;
  rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_L = Final_W2.G.Input[0];
  rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_POINT0 = Final_W2.G.Input[1];
  rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT1 = Final_W2.G.Input[2];
  rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT2 = Final_W2.G.Input[3];
  rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT3 = Final_W2.G.Input[4];
  rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_POINT4 = Final_W2.G.Input[5];
  rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_U = Final_W2.G.Input[6];
  rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_SLOPE0 = Final_W2.G.Slope[0];
  rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_SLOPE1 = Final_W2.G.Slope[1];
  rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE2 = Final_W2.G.Slope[2];
  rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE3 = Final_W2.G.Slope[3];
  rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE4 = Final_W2.G.Slope[4];
  rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE5 = Final_W2.G.Slope[5];
  rSmoothCOLOR_TBL.lmc_w2_g_4.bits.TNC_LMC_W2_G_WGT_LSLOPE = Final_W2.G.WgtLS;
  rSmoothCOLOR_TBL.lmc_w2_g_4.bits.TNC_LMC_W2_G_WGT_USLOPE = Final_W2.G.WgtUS;
  rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_L = Final_W2.B.Input[0];
  rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_POINT0 = Final_W2.B.Input[1];
  rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT1 = Final_W2.B.Input[2];
  rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT2 = Final_W2.B.Input[3];
  rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT3 = Final_W2.B.Input[4];
  rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_POINT4 = Final_W2.B.Input[5];
  rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_U = Final_W2.B.Input[6];
  rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_SLOPE0 = Final_W2.B.Slope[0];
  rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_SLOPE1 = Final_W2.B.Slope[1];
  rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE2 = Final_W2.B.Slope[2];
  rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE3 = Final_W2.B.Slope[3];
  rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE4 = Final_W2.B.Slope[4];
  rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE5 = Final_W2.B.Slope[5];
  rSmoothCOLOR_TBL.lmc_w2_b_4.bits.TNC_LMC_W2_B_WGT_LSLOPE = Final_W2.B.WgtLS;
  rSmoothCOLOR_TBL.lmc_w2_b_4.bits.TNC_LMC_W2_B_WGT_USLOPE = Final_W2.B.WgtUS;

  rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_L = Final_W3.R.Input[0];
  rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_POINT0 = Final_W3.R.Input[1];
  rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT1 = Final_W3.R.Input[2];
  rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT2 = Final_W3.R.Input[3];
  rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT3 = Final_W3.R.Input[4];
  rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_POINT4 = Final_W3.R.Input[5];
  rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_U = Final_W3.R.Input[6];
  rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_SLOPE0 = Final_W3.R.Slope[0];
  rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_SLOPE1 = Final_W3.R.Slope[1];
  rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE2 = Final_W3.R.Slope[2];
  rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE3 = Final_W3.R.Slope[3];
  rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE4 = Final_W3.R.Slope[4];
  rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE5 = Final_W3.R.Slope[5];
  rSmoothCOLOR_TBL.lmc_w3_r_4.bits.TNC_LMC_W3_R_WGT_LSLOPE = Final_W3.R.WgtLS;
  rSmoothCOLOR_TBL.lmc_w3_r_4.bits.TNC_LMC_W3_R_WGT_USLOPE = Final_W3.R.WgtUS;
  rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_L = Final_W3.G.Input[0];
  rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_POINT0 = Final_W3.G.Input[1];
  rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT1 = Final_W3.G.Input[2];
  rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT2 = Final_W3.G.Input[3];
  rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT3 = Final_W3.G.Input[4];
  rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_POINT4 = Final_W3.G.Input[5];
  rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_U = Final_W3.G.Input[6];
  rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_SLOPE0 = Final_W3.G.Slope[0];
  rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_SLOPE1 = Final_W3.G.Slope[1];
  rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE2 = Final_W3.G.Slope[2];
  rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE3 = Final_W3.G.Slope[3];
  rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE4 = Final_W3.G.Slope[4];
  rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE5 = Final_W3.G.Slope[5];
  rSmoothCOLOR_TBL.lmc_w3_g_4.bits.TNC_LMC_W3_G_WGT_LSLOPE = Final_W3.G.WgtLS;
  rSmoothCOLOR_TBL.lmc_w3_g_4.bits.TNC_LMC_W3_G_WGT_USLOPE = Final_W3.G.WgtUS;
  rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_L = Final_W3.B.Input[0];
  rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_POINT0 = Final_W3.B.Input[1];
  rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT1 = Final_W3.B.Input[2];
  rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT2 = Final_W3.B.Input[3];
  rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT3 = Final_W3.B.Input[4];
  rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_POINT4 = Final_W3.B.Input[5];
  rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_U = Final_W3.B.Input[6];
  rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_SLOPE0 = Final_W3.B.Slope[0];
  rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_SLOPE1 = Final_W3.B.Slope[1];
  rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE2 = Final_W3.B.Slope[2];
  rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE3 = Final_W3.B.Slope[3];
  rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE4 = Final_W3.B.Slope[4];
  rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE5 = Final_W3.B.Slope[5];
  rSmoothCOLOR_TBL.lmc_w3_b_4.bits.TNC_LMC_W3_B_WGT_LSLOPE = Final_W3.B.WgtLS;
  rSmoothCOLOR_TBL.lmc_w3_b_4.bits.TNC_LMC_W3_B_WGT_USLOPE = Final_W3.B.WgtUS;
}
#endif

// Write Final LMC TBL to rSmoothCOLOR_TBL
MVOID Write_Final_TBL_DRV(WINDOW& Final_W1,
                          WINDOW& Final_W2,
                          WINDOW& Final_W3,
                          mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL) {
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_L = Final_W1.R.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_POINT0 =
      Final_W1.R.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT1 =
      Final_W1.R.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT2 =
      Final_W1.R.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT3 =
      Final_W1.R.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_POINT4 =
      Final_W1.R.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_U = Final_W1.R.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE0 =
      Final_W1.R.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE1 =
      Final_W1.R.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE2 =
      Final_W1.R.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE3 =
      Final_W1.R.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE4 =
      Final_W1.R.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE5 =
      Final_W1.R.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_LSLOPE =
      Final_W1.R.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_USLOPE =
      Final_W1.R.WgtUS;
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_L = Final_W1.G.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_POINT0 =
      Final_W1.G.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT1 =
      Final_W1.G.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT2 =
      Final_W1.G.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT3 =
      Final_W1.G.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_POINT4 =
      Final_W1.G.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_U = Final_W1.G.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE0 =
      Final_W1.G.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE1 =
      Final_W1.G.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE2 =
      Final_W1.G.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE3 =
      Final_W1.G.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE4 =
      Final_W1.G.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE5 =
      Final_W1.G.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_LSLOPE =
      Final_W1.G.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_USLOPE =
      Final_W1.G.WgtUS;
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_L = Final_W1.B.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_POINT0 =
      Final_W1.B.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT1 =
      Final_W1.B.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT2 =
      Final_W1.B.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT3 =
      Final_W1.B.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_POINT4 =
      Final_W1.B.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_U = Final_W1.B.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE0 =
      Final_W1.B.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE1 =
      Final_W1.B.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE2 =
      Final_W1.B.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE3 =
      Final_W1.B.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE4 =
      Final_W1.B.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE5 =
      Final_W1.B.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_LSLOPE =
      Final_W1.B.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_USLOPE =
      Final_W1.B.WgtUS;

  rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_L = Final_W2.R.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_POINT0 =
      Final_W2.R.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT1 =
      Final_W2.R.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT2 =
      Final_W2.R.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT3 =
      Final_W2.R.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_POINT4 =
      Final_W2.R.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_U = Final_W2.R.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE0 =
      Final_W2.R.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE1 =
      Final_W2.R.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE2 =
      Final_W2.R.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE3 =
      Final_W2.R.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE4 =
      Final_W2.R.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE5 =
      Final_W2.R.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_LSLOPE =
      Final_W2.R.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_USLOPE =
      Final_W2.R.WgtUS;
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_L = Final_W2.G.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_POINT0 =
      Final_W2.G.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT1 =
      Final_W2.G.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT2 =
      Final_W2.G.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT3 =
      Final_W2.G.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_POINT4 =
      Final_W2.G.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_U = Final_W2.G.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE0 =
      Final_W2.G.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE1 =
      Final_W2.G.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE2 =
      Final_W2.G.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE3 =
      Final_W2.G.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE4 =
      Final_W2.G.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE5 =
      Final_W2.G.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_LSLOPE =
      Final_W2.G.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_USLOPE =
      Final_W2.G.WgtUS;
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_L = Final_W2.B.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_POINT0 =
      Final_W2.B.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT1 =
      Final_W2.B.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT2 =
      Final_W2.B.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT3 =
      Final_W2.B.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_POINT4 =
      Final_W2.B.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_U = Final_W2.B.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE0 =
      Final_W2.B.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE1 =
      Final_W2.B.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE2 =
      Final_W2.B.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE3 =
      Final_W2.B.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE4 =
      Final_W2.B.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE5 =
      Final_W2.B.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_LSLOPE =
      Final_W2.B.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_USLOPE =
      Final_W2.B.WgtUS;

  rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_L = Final_W3.R.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_POINT0 =
      Final_W3.R.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT1 =
      Final_W3.R.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT2 =
      Final_W3.R.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT3 =
      Final_W3.R.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_POINT4 =
      Final_W3.R.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_U = Final_W3.R.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE0 =
      Final_W3.R.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE1 =
      Final_W3.R.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE2 =
      Final_W3.R.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE3 =
      Final_W3.R.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE4 =
      Final_W3.R.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE5 =
      Final_W3.R.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_LSLOPE =
      Final_W3.R.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_USLOPE =
      Final_W3.R.WgtUS;
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_L = Final_W3.G.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_POINT0 =
      Final_W3.G.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT1 =
      Final_W3.G.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT2 =
      Final_W3.G.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT3 =
      Final_W3.G.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_POINT4 =
      Final_W3.G.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_U = Final_W3.G.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE0 =
      Final_W3.G.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE1 =
      Final_W3.G.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE2 =
      Final_W3.G.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE3 =
      Final_W3.G.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE4 =
      Final_W3.G.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE5 =
      Final_W3.G.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_LSLOPE =
      Final_W3.G.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_USLOPE =
      Final_W3.G.WgtUS;
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_L = Final_W3.B.Input[0];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_POINT0 =
      Final_W3.B.Input[1];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT1 =
      Final_W3.B.Input[2];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT2 =
      Final_W3.B.Input[3];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT3 =
      Final_W3.B.Input[4];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_POINT4 =
      Final_W3.B.Input[5];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_U = Final_W3.B.Input[6];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE0 =
      Final_W3.B.Slope[0];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE1 =
      Final_W3.B.Slope[1];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE2 =
      Final_W3.B.Slope[2];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE3 =
      Final_W3.B.Slope[3];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE4 =
      Final_W3.B.Slope[4];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE5 =
      Final_W3.B.Slope[5];
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_LSLOPE =
      Final_W3.B.WgtLS;
  rSmoothCOLOR_TBL.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_USLOPE =
      Final_W3.B.WgtUS;
}

// Write Final FWLMC TBL to SmoothFWLMC
MVOID Write_Final_FWLMC_TBL(WINDOW& Final_W1,
                            WINDOW& Final_W2,
                            WINDOW& Final_W3,
                            isp_fwlmc_Param& SmoothFWLMC) {
  // deal with Hue crossing 0
  MUINT32 i = 0;
  for (i = 0; i < 7; i++) {
    if (Final_W1.R.Input[i] >= 1024) {
      Final_W1.R.Input[i] = Final_W1.R.Input[i] - 1024;
      COLOR_LOG_IF(
          debugDump, "[%s()] Final_W1.R.Input[%d] = %d >= 1024, Final: %d\n",
          __FUNCTION__, i, Final_W1.R.Input[i] + 1024, Final_W1.R.Input[i]);
    }
  }

  SmoothFWLMC.FW_LMC_H_W1_L = Final_W1.R.Input[0];
  SmoothFWLMC.FW_LMC_H_W1_POINT0 = Final_W1.R.Input[1];
  SmoothFWLMC.FW_LMC_H_W1_POINT1 = Final_W1.R.Input[2];
  SmoothFWLMC.FW_LMC_H_W1_POINT2 = Final_W1.R.Input[3];
  SmoothFWLMC.FW_LMC_H_W1_POINT3 = Final_W1.R.Input[4];
  SmoothFWLMC.FW_LMC_H_W1_POINT4 = Final_W1.R.Input[5];
  SmoothFWLMC.FW_LMC_H_W1_U = Final_W1.R.Input[6];
  SmoothFWLMC.FW_LMC_H_W1_SLOPE0 = Final_W1.R.Slope[0];
  SmoothFWLMC.FW_LMC_H_W1_SLOPE1 = Final_W1.R.Slope[1];
  SmoothFWLMC.FW_LMC_H_W1_SLOPE2 = Final_W1.R.Slope[2];
  SmoothFWLMC.FW_LMC_H_W1_SLOPE3 = Final_W1.R.Slope[3];
  SmoothFWLMC.FW_LMC_H_W1_SLOPE4 = Final_W1.R.Slope[4];
  SmoothFWLMC.FW_LMC_H_W1_SLOPE5 = Final_W1.R.Slope[5];
  SmoothFWLMC.FW_LMC_H_W1_WGT_LSLOPE = Final_W1.R.WgtLS;
  SmoothFWLMC.FW_LMC_H_W1_WGT_USLOPE = Final_W1.R.WgtUS;
  SmoothFWLMC.FW_LMC_Y_W1_L = Final_W1.G.Input[0];
  SmoothFWLMC.FW_LMC_Y_W1_POINT0 = Final_W1.G.Input[1];
  SmoothFWLMC.FW_LMC_Y_W1_POINT1 = Final_W1.G.Input[2];
  SmoothFWLMC.FW_LMC_Y_W1_POINT2 = Final_W1.G.Input[3];
  SmoothFWLMC.FW_LMC_Y_W1_POINT3 = Final_W1.G.Input[4];
  SmoothFWLMC.FW_LMC_Y_W1_POINT4 = Final_W1.G.Input[5];
  SmoothFWLMC.FW_LMC_Y_W1_U = Final_W1.G.Input[6];
  SmoothFWLMC.FW_LMC_Y_W1_SLOPE0 = Final_W1.G.Slope[0];
  SmoothFWLMC.FW_LMC_Y_W1_SLOPE1 = Final_W1.G.Slope[1];
  SmoothFWLMC.FW_LMC_Y_W1_SLOPE2 = Final_W1.G.Slope[2];
  SmoothFWLMC.FW_LMC_Y_W1_SLOPE3 = Final_W1.G.Slope[3];
  SmoothFWLMC.FW_LMC_Y_W1_SLOPE4 = Final_W1.G.Slope[4];
  SmoothFWLMC.FW_LMC_Y_W1_SLOPE5 = Final_W1.G.Slope[5];
  SmoothFWLMC.FW_LMC_Y_W1_WGT_LSLOPE = Final_W1.G.WgtLS;
  SmoothFWLMC.FW_LMC_Y_W1_WGT_USLOPE = Final_W1.G.WgtUS;
  SmoothFWLMC.FW_LMC_S_W1_L = Final_W1.B.Input[0];
  SmoothFWLMC.FW_LMC_S_W1_POINT0 = Final_W1.B.Input[1];
  SmoothFWLMC.FW_LMC_S_W1_POINT1 = Final_W1.B.Input[2];
  SmoothFWLMC.FW_LMC_S_W1_POINT2 = Final_W1.B.Input[3];
  SmoothFWLMC.FW_LMC_S_W1_POINT3 = Final_W1.B.Input[4];
  SmoothFWLMC.FW_LMC_S_W1_POINT4 = Final_W1.B.Input[5];
  SmoothFWLMC.FW_LMC_S_W1_U = Final_W1.B.Input[6];
  SmoothFWLMC.FW_LMC_S_W1_SLOPE0 = Final_W1.B.Slope[0];
  SmoothFWLMC.FW_LMC_S_W1_SLOPE1 = Final_W1.B.Slope[1];
  SmoothFWLMC.FW_LMC_S_W1_SLOPE2 = Final_W1.B.Slope[2];
  SmoothFWLMC.FW_LMC_S_W1_SLOPE3 = Final_W1.B.Slope[3];
  SmoothFWLMC.FW_LMC_S_W1_SLOPE4 = Final_W1.B.Slope[4];
  SmoothFWLMC.FW_LMC_S_W1_SLOPE5 = Final_W1.B.Slope[5];
  SmoothFWLMC.FW_LMC_S_W1_WGT_LSLOPE = Final_W1.B.WgtLS;
  SmoothFWLMC.FW_LMC_S_W1_WGT_USLOPE = Final_W1.B.WgtUS;

  // deal with Hue crossing 0
  for (i = 0; i < 7; i++) {
    if (Final_W2.R.Input[i] >= 1024) {
      Final_W2.R.Input[i] = Final_W2.R.Input[i] - 1024;
      COLOR_LOG_IF(
          debugDump, "[%s()] Final_W2.R.Input[%d] = %d >= 1024, Final: %d\n",
          __FUNCTION__, i, Final_W2.R.Input[i] + 1024, Final_W2.R.Input[i]);
    }
  }
  SmoothFWLMC.FW_LMC_H_W2_L = Final_W2.R.Input[0];
  SmoothFWLMC.FW_LMC_H_W2_POINT0 = Final_W2.R.Input[1];
  SmoothFWLMC.FW_LMC_H_W2_POINT1 = Final_W2.R.Input[2];
  SmoothFWLMC.FW_LMC_H_W2_POINT2 = Final_W2.R.Input[3];
  SmoothFWLMC.FW_LMC_H_W2_POINT3 = Final_W2.R.Input[4];
  SmoothFWLMC.FW_LMC_H_W2_POINT4 = Final_W2.R.Input[5];
  SmoothFWLMC.FW_LMC_H_W2_U = Final_W2.R.Input[6];
  SmoothFWLMC.FW_LMC_H_W2_SLOPE0 = Final_W2.R.Slope[0];
  SmoothFWLMC.FW_LMC_H_W2_SLOPE1 = Final_W2.R.Slope[1];
  SmoothFWLMC.FW_LMC_H_W2_SLOPE2 = Final_W2.R.Slope[2];
  SmoothFWLMC.FW_LMC_H_W2_SLOPE3 = Final_W2.R.Slope[3];
  SmoothFWLMC.FW_LMC_H_W2_SLOPE4 = Final_W2.R.Slope[4];
  SmoothFWLMC.FW_LMC_H_W2_SLOPE5 = Final_W2.R.Slope[5];
  SmoothFWLMC.FW_LMC_H_W2_WGT_LSLOPE = Final_W2.R.WgtLS;
  SmoothFWLMC.FW_LMC_H_W2_WGT_USLOPE = Final_W2.R.WgtUS;
  SmoothFWLMC.FW_LMC_Y_W2_L = Final_W2.G.Input[0];
  SmoothFWLMC.FW_LMC_Y_W2_POINT0 = Final_W2.G.Input[1];
  SmoothFWLMC.FW_LMC_Y_W2_POINT1 = Final_W2.G.Input[2];
  SmoothFWLMC.FW_LMC_Y_W2_POINT2 = Final_W2.G.Input[3];
  SmoothFWLMC.FW_LMC_Y_W2_POINT3 = Final_W2.G.Input[4];
  SmoothFWLMC.FW_LMC_Y_W2_POINT4 = Final_W2.G.Input[5];
  SmoothFWLMC.FW_LMC_Y_W2_U = Final_W2.G.Input[6];
  SmoothFWLMC.FW_LMC_Y_W2_SLOPE0 = Final_W2.G.Slope[0];
  SmoothFWLMC.FW_LMC_Y_W2_SLOPE1 = Final_W2.G.Slope[1];
  SmoothFWLMC.FW_LMC_Y_W2_SLOPE2 = Final_W2.G.Slope[2];
  SmoothFWLMC.FW_LMC_Y_W2_SLOPE3 = Final_W2.G.Slope[3];
  SmoothFWLMC.FW_LMC_Y_W2_SLOPE4 = Final_W2.G.Slope[4];
  SmoothFWLMC.FW_LMC_Y_W2_SLOPE5 = Final_W2.G.Slope[5];
  SmoothFWLMC.FW_LMC_Y_W2_WGT_LSLOPE = Final_W2.G.WgtLS;
  SmoothFWLMC.FW_LMC_Y_W2_WGT_USLOPE = Final_W2.G.WgtUS;
  SmoothFWLMC.FW_LMC_S_W2_L = Final_W2.B.Input[0];
  SmoothFWLMC.FW_LMC_S_W2_POINT0 = Final_W2.B.Input[1];
  SmoothFWLMC.FW_LMC_S_W2_POINT1 = Final_W2.B.Input[2];
  SmoothFWLMC.FW_LMC_S_W2_POINT2 = Final_W2.B.Input[3];
  SmoothFWLMC.FW_LMC_S_W2_POINT3 = Final_W2.B.Input[4];
  SmoothFWLMC.FW_LMC_S_W2_POINT4 = Final_W2.B.Input[5];
  SmoothFWLMC.FW_LMC_S_W2_U = Final_W2.B.Input[6];
  SmoothFWLMC.FW_LMC_S_W2_SLOPE0 = Final_W2.B.Slope[0];
  SmoothFWLMC.FW_LMC_S_W2_SLOPE1 = Final_W2.B.Slope[1];
  SmoothFWLMC.FW_LMC_S_W2_SLOPE2 = Final_W2.B.Slope[2];
  SmoothFWLMC.FW_LMC_S_W2_SLOPE3 = Final_W2.B.Slope[3];
  SmoothFWLMC.FW_LMC_S_W2_SLOPE4 = Final_W2.B.Slope[4];
  SmoothFWLMC.FW_LMC_S_W2_SLOPE5 = Final_W2.B.Slope[5];
  SmoothFWLMC.FW_LMC_S_W2_WGT_LSLOPE = Final_W2.B.WgtLS;
  SmoothFWLMC.FW_LMC_S_W2_WGT_USLOPE = Final_W2.B.WgtUS;

  // deal with Hue crossing 0
  for (i = 0; i < 7; i++) {
    if (Final_W3.R.Input[i] >= 1024) {
      Final_W3.R.Input[i] = Final_W3.R.Input[i] - 1024;
      COLOR_LOG_IF(
          debugDump, "[%s()] Final_W3.R.Input[%d] = %d >= 1024, Final: %d\n",
          __FUNCTION__, i, Final_W3.R.Input[i] + 1024, Final_W3.R.Input[i]);
    }
  }
  SmoothFWLMC.FW_LMC_H_W3_L = Final_W3.R.Input[0];
  SmoothFWLMC.FW_LMC_H_W3_POINT0 = Final_W3.R.Input[1];
  SmoothFWLMC.FW_LMC_H_W3_POINT1 = Final_W3.R.Input[2];
  SmoothFWLMC.FW_LMC_H_W3_POINT2 = Final_W3.R.Input[3];
  SmoothFWLMC.FW_LMC_H_W3_POINT3 = Final_W3.R.Input[4];
  SmoothFWLMC.FW_LMC_H_W3_POINT4 = Final_W3.R.Input[5];
  SmoothFWLMC.FW_LMC_H_W3_U = Final_W3.R.Input[6];
  SmoothFWLMC.FW_LMC_H_W3_SLOPE0 = Final_W3.R.Slope[0];
  SmoothFWLMC.FW_LMC_H_W3_SLOPE1 = Final_W3.R.Slope[1];
  SmoothFWLMC.FW_LMC_H_W3_SLOPE2 = Final_W3.R.Slope[2];
  SmoothFWLMC.FW_LMC_H_W3_SLOPE3 = Final_W3.R.Slope[3];
  SmoothFWLMC.FW_LMC_H_W3_SLOPE4 = Final_W3.R.Slope[4];
  SmoothFWLMC.FW_LMC_H_W3_SLOPE5 = Final_W3.R.Slope[5];
  SmoothFWLMC.FW_LMC_H_W3_WGT_LSLOPE = Final_W3.R.WgtLS;
  SmoothFWLMC.FW_LMC_H_W3_WGT_USLOPE = Final_W3.R.WgtUS;
  SmoothFWLMC.FW_LMC_Y_W3_L = Final_W3.G.Input[0];
  SmoothFWLMC.FW_LMC_Y_W3_POINT0 = Final_W3.G.Input[1];
  SmoothFWLMC.FW_LMC_Y_W3_POINT1 = Final_W3.G.Input[2];
  SmoothFWLMC.FW_LMC_Y_W3_POINT2 = Final_W3.G.Input[3];
  SmoothFWLMC.FW_LMC_Y_W3_POINT3 = Final_W3.G.Input[4];
  SmoothFWLMC.FW_LMC_Y_W3_POINT4 = Final_W3.G.Input[5];
  SmoothFWLMC.FW_LMC_Y_W3_U = Final_W3.G.Input[6];
  SmoothFWLMC.FW_LMC_Y_W3_SLOPE0 = Final_W3.G.Slope[0];
  SmoothFWLMC.FW_LMC_Y_W3_SLOPE1 = Final_W3.G.Slope[1];
  SmoothFWLMC.FW_LMC_Y_W3_SLOPE2 = Final_W3.G.Slope[2];
  SmoothFWLMC.FW_LMC_Y_W3_SLOPE3 = Final_W3.G.Slope[3];
  SmoothFWLMC.FW_LMC_Y_W3_SLOPE4 = Final_W3.G.Slope[4];
  SmoothFWLMC.FW_LMC_Y_W3_SLOPE5 = Final_W3.G.Slope[5];
  SmoothFWLMC.FW_LMC_Y_W3_WGT_LSLOPE = Final_W3.G.WgtLS;
  SmoothFWLMC.FW_LMC_Y_W3_WGT_USLOPE = Final_W3.G.WgtUS;
  SmoothFWLMC.FW_LMC_S_W3_L = Final_W3.B.Input[0];
  SmoothFWLMC.FW_LMC_S_W3_POINT0 = Final_W3.B.Input[1];
  SmoothFWLMC.FW_LMC_S_W3_POINT1 = Final_W3.B.Input[2];
  SmoothFWLMC.FW_LMC_S_W3_POINT2 = Final_W3.B.Input[3];
  SmoothFWLMC.FW_LMC_S_W3_POINT3 = Final_W3.B.Input[4];
  SmoothFWLMC.FW_LMC_S_W3_POINT4 = Final_W3.B.Input[5];
  SmoothFWLMC.FW_LMC_S_W3_U = Final_W3.B.Input[6];
  SmoothFWLMC.FW_LMC_S_W3_SLOPE0 = Final_W3.B.Slope[0];
  SmoothFWLMC.FW_LMC_S_W3_SLOPE1 = Final_W3.B.Slope[1];
  SmoothFWLMC.FW_LMC_S_W3_SLOPE2 = Final_W3.B.Slope[2];
  SmoothFWLMC.FW_LMC_S_W3_SLOPE3 = Final_W3.B.Slope[3];
  SmoothFWLMC.FW_LMC_S_W3_SLOPE4 = Final_W3.B.Slope[4];
  SmoothFWLMC.FW_LMC_S_W3_SLOPE5 = Final_W3.B.Slope[5];
  SmoothFWLMC.FW_LMC_S_W3_WGT_LSLOPE = Final_W3.B.WgtLS;
  SmoothFWLMC.FW_LMC_S_W3_WGT_USLOPE = Final_W3.B.WgtUS;
}

// Read 4 LMC table
MVOID Read_LMC_TBL_DB(WINDOW& W1_LMC_TBL,
                      WINDOW& W2_LMC_TBL,
                      WINDOW& W3_LMC_TBL,
                      isp_color_Param const& rTBL_LMC) {
  W1_LMC_TBL.R.Input[0] = rTBL_LMC.TNC_LMC_W1_R_L;
  W1_LMC_TBL.R.Input[1] = rTBL_LMC.TNC_LMC_W1_R_POINT0;
  W1_LMC_TBL.R.Input[2] = rTBL_LMC.TNC_LMC_W1_R_POINT1;
  W1_LMC_TBL.R.Input[3] = rTBL_LMC.TNC_LMC_W1_R_POINT2;
  W1_LMC_TBL.R.Input[4] = rTBL_LMC.TNC_LMC_W1_R_POINT3;
  W1_LMC_TBL.R.Input[5] = rTBL_LMC.TNC_LMC_W1_R_POINT4;
  W1_LMC_TBL.R.Input[6] = rTBL_LMC.TNC_LMC_W1_R_U;
  W1_LMC_TBL.R.Slope[0] = rTBL_LMC.TNC_LMC_W1_R_SLOPE0;
  W1_LMC_TBL.R.Slope[1] = rTBL_LMC.TNC_LMC_W1_R_SLOPE1;
  W1_LMC_TBL.R.Slope[2] = rTBL_LMC.TNC_LMC_W1_R_SLOPE2;
  W1_LMC_TBL.R.Slope[3] = rTBL_LMC.TNC_LMC_W1_R_SLOPE3;
  W1_LMC_TBL.R.Slope[4] = rTBL_LMC.TNC_LMC_W1_R_SLOPE4;
  W1_LMC_TBL.R.Slope[5] = rTBL_LMC.TNC_LMC_W1_R_SLOPE5;
  W1_LMC_TBL.R.WgtLS = rTBL_LMC.TNC_LMC_W1_R_WGT_LSLOPE;
  W1_LMC_TBL.R.WgtUS = rTBL_LMC.TNC_LMC_W1_R_WGT_USLOPE;
  W1_LMC_TBL.G.Input[0] = rTBL_LMC.TNC_LMC_W1_G_L;
  W1_LMC_TBL.G.Input[1] = rTBL_LMC.TNC_LMC_W1_G_POINT0;
  W1_LMC_TBL.G.Input[2] = rTBL_LMC.TNC_LMC_W1_G_POINT1;
  W1_LMC_TBL.G.Input[3] = rTBL_LMC.TNC_LMC_W1_G_POINT2;
  W1_LMC_TBL.G.Input[4] = rTBL_LMC.TNC_LMC_W1_G_POINT3;
  W1_LMC_TBL.G.Input[5] = rTBL_LMC.TNC_LMC_W1_G_POINT4;
  W1_LMC_TBL.G.Input[6] = rTBL_LMC.TNC_LMC_W1_G_U;
  W1_LMC_TBL.G.Slope[0] = rTBL_LMC.TNC_LMC_W1_G_SLOPE0;
  W1_LMC_TBL.G.Slope[1] = rTBL_LMC.TNC_LMC_W1_G_SLOPE1;
  W1_LMC_TBL.G.Slope[2] = rTBL_LMC.TNC_LMC_W1_G_SLOPE2;
  W1_LMC_TBL.G.Slope[3] = rTBL_LMC.TNC_LMC_W1_G_SLOPE3;
  W1_LMC_TBL.G.Slope[4] = rTBL_LMC.TNC_LMC_W1_G_SLOPE4;
  W1_LMC_TBL.G.Slope[5] = rTBL_LMC.TNC_LMC_W1_G_SLOPE5;
  W1_LMC_TBL.G.WgtLS = rTBL_LMC.TNC_LMC_W1_G_WGT_LSLOPE;
  W1_LMC_TBL.G.WgtUS = rTBL_LMC.TNC_LMC_W1_G_WGT_USLOPE;
  W1_LMC_TBL.B.Input[0] = rTBL_LMC.TNC_LMC_W1_B_L;
  W1_LMC_TBL.B.Input[1] = rTBL_LMC.TNC_LMC_W1_B_POINT0;
  W1_LMC_TBL.B.Input[2] = rTBL_LMC.TNC_LMC_W1_B_POINT1;
  W1_LMC_TBL.B.Input[3] = rTBL_LMC.TNC_LMC_W1_B_POINT2;
  W1_LMC_TBL.B.Input[4] = rTBL_LMC.TNC_LMC_W1_B_POINT3;
  W1_LMC_TBL.B.Input[5] = rTBL_LMC.TNC_LMC_W1_B_POINT4;
  W1_LMC_TBL.B.Input[6] = rTBL_LMC.TNC_LMC_W1_B_U;
  W1_LMC_TBL.B.Slope[0] = rTBL_LMC.TNC_LMC_W1_B_SLOPE0;
  W1_LMC_TBL.B.Slope[1] = rTBL_LMC.TNC_LMC_W1_B_SLOPE1;
  W1_LMC_TBL.B.Slope[2] = rTBL_LMC.TNC_LMC_W1_B_SLOPE2;
  W1_LMC_TBL.B.Slope[3] = rTBL_LMC.TNC_LMC_W1_B_SLOPE3;
  W1_LMC_TBL.B.Slope[4] = rTBL_LMC.TNC_LMC_W1_B_SLOPE4;
  W1_LMC_TBL.B.Slope[5] = rTBL_LMC.TNC_LMC_W1_B_SLOPE5;
  W1_LMC_TBL.B.WgtLS = rTBL_LMC.TNC_LMC_W1_B_WGT_LSLOPE;
  W1_LMC_TBL.B.WgtUS = rTBL_LMC.TNC_LMC_W1_B_WGT_USLOPE;

  W2_LMC_TBL.R.Input[0] = rTBL_LMC.TNC_LMC_W2_R_L;
  W2_LMC_TBL.R.Input[1] = rTBL_LMC.TNC_LMC_W2_R_POINT0;
  W2_LMC_TBL.R.Input[2] = rTBL_LMC.TNC_LMC_W2_R_POINT1;
  W2_LMC_TBL.R.Input[3] = rTBL_LMC.TNC_LMC_W2_R_POINT2;
  W2_LMC_TBL.R.Input[4] = rTBL_LMC.TNC_LMC_W2_R_POINT3;
  W2_LMC_TBL.R.Input[5] = rTBL_LMC.TNC_LMC_W2_R_POINT4;
  W2_LMC_TBL.R.Input[6] = rTBL_LMC.TNC_LMC_W2_R_U;
  W2_LMC_TBL.R.Slope[0] = rTBL_LMC.TNC_LMC_W2_R_SLOPE0;
  W2_LMC_TBL.R.Slope[1] = rTBL_LMC.TNC_LMC_W2_R_SLOPE1;
  W2_LMC_TBL.R.Slope[2] = rTBL_LMC.TNC_LMC_W2_R_SLOPE2;
  W2_LMC_TBL.R.Slope[3] = rTBL_LMC.TNC_LMC_W2_R_SLOPE3;
  W2_LMC_TBL.R.Slope[4] = rTBL_LMC.TNC_LMC_W2_R_SLOPE4;
  W2_LMC_TBL.R.Slope[5] = rTBL_LMC.TNC_LMC_W2_R_SLOPE5;
  W2_LMC_TBL.R.WgtLS = rTBL_LMC.TNC_LMC_W2_R_WGT_LSLOPE;
  W2_LMC_TBL.R.WgtUS = rTBL_LMC.TNC_LMC_W2_R_WGT_USLOPE;
  W2_LMC_TBL.G.Input[0] = rTBL_LMC.TNC_LMC_W2_G_L;
  W2_LMC_TBL.G.Input[1] = rTBL_LMC.TNC_LMC_W2_G_POINT0;
  W2_LMC_TBL.G.Input[2] = rTBL_LMC.TNC_LMC_W2_G_POINT1;
  W2_LMC_TBL.G.Input[3] = rTBL_LMC.TNC_LMC_W2_G_POINT2;
  W2_LMC_TBL.G.Input[4] = rTBL_LMC.TNC_LMC_W2_G_POINT3;
  W2_LMC_TBL.G.Input[5] = rTBL_LMC.TNC_LMC_W2_G_POINT4;
  W2_LMC_TBL.G.Input[6] = rTBL_LMC.TNC_LMC_W2_G_U;
  W2_LMC_TBL.G.Slope[0] = rTBL_LMC.TNC_LMC_W2_G_SLOPE0;
  W2_LMC_TBL.G.Slope[1] = rTBL_LMC.TNC_LMC_W2_G_SLOPE1;
  W2_LMC_TBL.G.Slope[2] = rTBL_LMC.TNC_LMC_W2_G_SLOPE2;
  W2_LMC_TBL.G.Slope[3] = rTBL_LMC.TNC_LMC_W2_G_SLOPE3;
  W2_LMC_TBL.G.Slope[4] = rTBL_LMC.TNC_LMC_W2_G_SLOPE4;
  W2_LMC_TBL.G.Slope[5] = rTBL_LMC.TNC_LMC_W2_G_SLOPE5;
  W2_LMC_TBL.G.WgtLS = rTBL_LMC.TNC_LMC_W2_G_WGT_LSLOPE;
  W2_LMC_TBL.G.WgtUS = rTBL_LMC.TNC_LMC_W2_G_WGT_USLOPE;
  W2_LMC_TBL.B.Input[0] = rTBL_LMC.TNC_LMC_W2_B_L;
  W2_LMC_TBL.B.Input[1] = rTBL_LMC.TNC_LMC_W2_B_POINT0;
  W2_LMC_TBL.B.Input[2] = rTBL_LMC.TNC_LMC_W2_B_POINT1;
  W2_LMC_TBL.B.Input[3] = rTBL_LMC.TNC_LMC_W2_B_POINT2;
  W2_LMC_TBL.B.Input[4] = rTBL_LMC.TNC_LMC_W2_B_POINT3;
  W2_LMC_TBL.B.Input[5] = rTBL_LMC.TNC_LMC_W2_B_POINT4;
  W2_LMC_TBL.B.Input[6] = rTBL_LMC.TNC_LMC_W2_B_U;
  W2_LMC_TBL.B.Slope[0] = rTBL_LMC.TNC_LMC_W2_B_SLOPE0;
  W2_LMC_TBL.B.Slope[1] = rTBL_LMC.TNC_LMC_W2_B_SLOPE1;
  W2_LMC_TBL.B.Slope[2] = rTBL_LMC.TNC_LMC_W2_B_SLOPE2;
  W2_LMC_TBL.B.Slope[3] = rTBL_LMC.TNC_LMC_W2_B_SLOPE3;
  W2_LMC_TBL.B.Slope[4] = rTBL_LMC.TNC_LMC_W2_B_SLOPE4;
  W2_LMC_TBL.B.Slope[5] = rTBL_LMC.TNC_LMC_W2_B_SLOPE5;
  W2_LMC_TBL.B.WgtLS = rTBL_LMC.TNC_LMC_W2_B_WGT_LSLOPE;
  W2_LMC_TBL.B.WgtUS = rTBL_LMC.TNC_LMC_W2_B_WGT_USLOPE;

  W3_LMC_TBL.R.Input[0] = rTBL_LMC.TNC_LMC_W3_R_L;
  W3_LMC_TBL.R.Input[1] = rTBL_LMC.TNC_LMC_W3_R_POINT0;
  W3_LMC_TBL.R.Input[2] = rTBL_LMC.TNC_LMC_W3_R_POINT1;
  W3_LMC_TBL.R.Input[3] = rTBL_LMC.TNC_LMC_W3_R_POINT2;
  W3_LMC_TBL.R.Input[4] = rTBL_LMC.TNC_LMC_W3_R_POINT3;
  W3_LMC_TBL.R.Input[5] = rTBL_LMC.TNC_LMC_W3_R_POINT4;
  W3_LMC_TBL.R.Input[6] = rTBL_LMC.TNC_LMC_W3_R_U;
  W3_LMC_TBL.R.Slope[0] = rTBL_LMC.TNC_LMC_W3_R_SLOPE0;
  W3_LMC_TBL.R.Slope[1] = rTBL_LMC.TNC_LMC_W3_R_SLOPE1;
  W3_LMC_TBL.R.Slope[2] = rTBL_LMC.TNC_LMC_W3_R_SLOPE2;
  W3_LMC_TBL.R.Slope[3] = rTBL_LMC.TNC_LMC_W3_R_SLOPE3;
  W3_LMC_TBL.R.Slope[4] = rTBL_LMC.TNC_LMC_W3_R_SLOPE4;
  W3_LMC_TBL.R.Slope[5] = rTBL_LMC.TNC_LMC_W3_R_SLOPE5;
  W3_LMC_TBL.R.WgtLS = rTBL_LMC.TNC_LMC_W3_R_WGT_LSLOPE;
  W3_LMC_TBL.R.WgtUS = rTBL_LMC.TNC_LMC_W3_R_WGT_USLOPE;
  W3_LMC_TBL.G.Input[0] = rTBL_LMC.TNC_LMC_W3_G_L;
  W3_LMC_TBL.G.Input[1] = rTBL_LMC.TNC_LMC_W3_G_POINT0;
  W3_LMC_TBL.G.Input[2] = rTBL_LMC.TNC_LMC_W3_G_POINT1;
  W3_LMC_TBL.G.Input[3] = rTBL_LMC.TNC_LMC_W3_G_POINT2;
  W3_LMC_TBL.G.Input[4] = rTBL_LMC.TNC_LMC_W3_G_POINT3;
  W3_LMC_TBL.G.Input[5] = rTBL_LMC.TNC_LMC_W3_G_POINT4;
  W3_LMC_TBL.G.Input[6] = rTBL_LMC.TNC_LMC_W3_G_U;
  W3_LMC_TBL.G.Slope[0] = rTBL_LMC.TNC_LMC_W3_G_SLOPE0;
  W3_LMC_TBL.G.Slope[1] = rTBL_LMC.TNC_LMC_W3_G_SLOPE1;
  W3_LMC_TBL.G.Slope[2] = rTBL_LMC.TNC_LMC_W3_G_SLOPE2;
  W3_LMC_TBL.G.Slope[3] = rTBL_LMC.TNC_LMC_W3_G_SLOPE3;
  W3_LMC_TBL.G.Slope[4] = rTBL_LMC.TNC_LMC_W3_G_SLOPE4;
  W3_LMC_TBL.G.Slope[5] = rTBL_LMC.TNC_LMC_W3_G_SLOPE5;
  W3_LMC_TBL.G.WgtLS = rTBL_LMC.TNC_LMC_W3_G_WGT_LSLOPE;
  W3_LMC_TBL.G.WgtUS = rTBL_LMC.TNC_LMC_W3_G_WGT_USLOPE;
  W3_LMC_TBL.B.Input[0] = rTBL_LMC.TNC_LMC_W3_B_L;
  W3_LMC_TBL.B.Input[1] = rTBL_LMC.TNC_LMC_W3_B_POINT0;
  W3_LMC_TBL.B.Input[2] = rTBL_LMC.TNC_LMC_W3_B_POINT1;
  W3_LMC_TBL.B.Input[3] = rTBL_LMC.TNC_LMC_W3_B_POINT2;
  W3_LMC_TBL.B.Input[4] = rTBL_LMC.TNC_LMC_W3_B_POINT3;
  W3_LMC_TBL.B.Input[5] = rTBL_LMC.TNC_LMC_W3_B_POINT4;
  W3_LMC_TBL.B.Input[6] = rTBL_LMC.TNC_LMC_W3_B_U;
  W3_LMC_TBL.B.Slope[0] = rTBL_LMC.TNC_LMC_W3_B_SLOPE0;
  W3_LMC_TBL.B.Slope[1] = rTBL_LMC.TNC_LMC_W3_B_SLOPE1;
  W3_LMC_TBL.B.Slope[2] = rTBL_LMC.TNC_LMC_W3_B_SLOPE2;
  W3_LMC_TBL.B.Slope[3] = rTBL_LMC.TNC_LMC_W3_B_SLOPE3;
  W3_LMC_TBL.B.Slope[4] = rTBL_LMC.TNC_LMC_W3_B_SLOPE4;
  W3_LMC_TBL.B.Slope[5] = rTBL_LMC.TNC_LMC_W3_B_SLOPE5;
  W3_LMC_TBL.B.WgtLS = rTBL_LMC.TNC_LMC_W3_B_WGT_LSLOPE;
  W3_LMC_TBL.B.WgtUS = rTBL_LMC.TNC_LMC_W3_B_WGT_USLOPE;
}

// Read 4 FWLMC table
MVOID Read_FWLMC_TBL_DB(WINDOW& W1_LMC_TBL,
                        WINDOW& W2_LMC_TBL,
                        WINDOW& W3_LMC_TBL,
                        isp_fwlmc_Param const& rTBL_LMC) {
  // for FWLMC R, G, B represents Hue, Luma and Saturation
  W1_LMC_TBL.R.Input[0] = rTBL_LMC.FW_LMC_H_W1_L;
  W1_LMC_TBL.R.Input[1] = rTBL_LMC.FW_LMC_H_W1_POINT0;
  W1_LMC_TBL.R.Input[2] = rTBL_LMC.FW_LMC_H_W1_POINT1;
  W1_LMC_TBL.R.Input[3] = rTBL_LMC.FW_LMC_H_W1_POINT2;
  W1_LMC_TBL.R.Input[4] = rTBL_LMC.FW_LMC_H_W1_POINT3;
  W1_LMC_TBL.R.Input[5] = rTBL_LMC.FW_LMC_H_W1_POINT4;
  W1_LMC_TBL.R.Input[6] = rTBL_LMC.FW_LMC_H_W1_U;

  // deal with Hue crossing 0 degree if 0 (360) degree = 1024 code
  MUINT32 i = 0;
  for (i = 0; i < 6; i++) {
    if (W1_LMC_TBL.R.Input[i + 1] < W1_LMC_TBL.R.Input[i]) {
      W1_LMC_TBL.R.Input[i + 1] = W1_LMC_TBL.R.Input[i + 1] + 1024;

      COLOR_LOG_IF(debugDump,
                   "[%s()] Read_FWLMC_TBL_DB W1_LMC_TBL Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, W1_LMC_TBL.R.Input[i],
                   W1_LMC_TBL.R.Input[i + 1] - 1024, W1_LMC_TBL.R.Input[i + 1]);
    }
  }

  W1_LMC_TBL.R.Slope[0] = rTBL_LMC.FW_LMC_H_W1_SLOPE0;
  W1_LMC_TBL.R.Slope[1] = rTBL_LMC.FW_LMC_H_W1_SLOPE1;
  W1_LMC_TBL.R.Slope[2] = rTBL_LMC.FW_LMC_H_W1_SLOPE2;
  W1_LMC_TBL.R.Slope[3] = rTBL_LMC.FW_LMC_H_W1_SLOPE3;
  W1_LMC_TBL.R.Slope[4] = rTBL_LMC.FW_LMC_H_W1_SLOPE4;
  W1_LMC_TBL.R.Slope[5] = rTBL_LMC.FW_LMC_H_W1_SLOPE5;
  W1_LMC_TBL.R.WgtLS = rTBL_LMC.FW_LMC_H_W1_WGT_LSLOPE;
  W1_LMC_TBL.R.WgtUS = rTBL_LMC.FW_LMC_H_W1_WGT_USLOPE;
  W1_LMC_TBL.G.Input[0] = rTBL_LMC.FW_LMC_Y_W1_L;
  W1_LMC_TBL.G.Input[1] = rTBL_LMC.FW_LMC_Y_W1_POINT0;
  W1_LMC_TBL.G.Input[2] = rTBL_LMC.FW_LMC_Y_W1_POINT1;
  W1_LMC_TBL.G.Input[3] = rTBL_LMC.FW_LMC_Y_W1_POINT2;
  W1_LMC_TBL.G.Input[4] = rTBL_LMC.FW_LMC_Y_W1_POINT3;
  W1_LMC_TBL.G.Input[5] = rTBL_LMC.FW_LMC_Y_W1_POINT4;
  W1_LMC_TBL.G.Input[6] = rTBL_LMC.FW_LMC_Y_W1_U;
  W1_LMC_TBL.G.Slope[0] = rTBL_LMC.FW_LMC_Y_W1_SLOPE0;
  W1_LMC_TBL.G.Slope[1] = rTBL_LMC.FW_LMC_Y_W1_SLOPE1;
  W1_LMC_TBL.G.Slope[2] = rTBL_LMC.FW_LMC_Y_W1_SLOPE2;
  W1_LMC_TBL.G.Slope[3] = rTBL_LMC.FW_LMC_Y_W1_SLOPE3;
  W1_LMC_TBL.G.Slope[4] = rTBL_LMC.FW_LMC_Y_W1_SLOPE4;
  W1_LMC_TBL.G.Slope[5] = rTBL_LMC.FW_LMC_Y_W1_SLOPE5;
  W1_LMC_TBL.G.WgtLS = rTBL_LMC.FW_LMC_Y_W1_WGT_LSLOPE;
  W1_LMC_TBL.G.WgtUS = rTBL_LMC.FW_LMC_Y_W1_WGT_USLOPE;
  W1_LMC_TBL.B.Input[0] = rTBL_LMC.FW_LMC_S_W1_L;
  W1_LMC_TBL.B.Input[1] = rTBL_LMC.FW_LMC_S_W1_POINT0;
  W1_LMC_TBL.B.Input[2] = rTBL_LMC.FW_LMC_S_W1_POINT1;
  W1_LMC_TBL.B.Input[3] = rTBL_LMC.FW_LMC_S_W1_POINT2;
  W1_LMC_TBL.B.Input[4] = rTBL_LMC.FW_LMC_S_W1_POINT3;
  W1_LMC_TBL.B.Input[5] = rTBL_LMC.FW_LMC_S_W1_POINT4;
  W1_LMC_TBL.B.Input[6] = rTBL_LMC.FW_LMC_S_W1_U;
  W1_LMC_TBL.B.Slope[0] = rTBL_LMC.FW_LMC_S_W1_SLOPE0;
  W1_LMC_TBL.B.Slope[1] = rTBL_LMC.FW_LMC_S_W1_SLOPE1;
  W1_LMC_TBL.B.Slope[2] = rTBL_LMC.FW_LMC_S_W1_SLOPE2;
  W1_LMC_TBL.B.Slope[3] = rTBL_LMC.FW_LMC_S_W1_SLOPE3;
  W1_LMC_TBL.B.Slope[4] = rTBL_LMC.FW_LMC_S_W1_SLOPE4;
  W1_LMC_TBL.B.Slope[5] = rTBL_LMC.FW_LMC_S_W1_SLOPE5;
  W1_LMC_TBL.B.WgtLS = rTBL_LMC.FW_LMC_S_W1_WGT_LSLOPE;
  W1_LMC_TBL.B.WgtUS = rTBL_LMC.FW_LMC_S_W1_WGT_USLOPE;

  W2_LMC_TBL.R.Input[0] = rTBL_LMC.FW_LMC_H_W2_L;
  W2_LMC_TBL.R.Input[1] = rTBL_LMC.FW_LMC_H_W2_POINT0;
  W2_LMC_TBL.R.Input[2] = rTBL_LMC.FW_LMC_H_W2_POINT1;
  W2_LMC_TBL.R.Input[3] = rTBL_LMC.FW_LMC_H_W2_POINT2;
  W2_LMC_TBL.R.Input[4] = rTBL_LMC.FW_LMC_H_W2_POINT3;
  W2_LMC_TBL.R.Input[5] = rTBL_LMC.FW_LMC_H_W2_POINT4;
  W2_LMC_TBL.R.Input[6] = rTBL_LMC.FW_LMC_H_W2_U;

  // deal with Hue crossing 0 degree
  for (i = 0; i < 6; i++) {
    if (W2_LMC_TBL.R.Input[i + 1] < W2_LMC_TBL.R.Input[i]) {
      W2_LMC_TBL.R.Input[i + 1] = W2_LMC_TBL.R.Input[i + 1] + 1024;

      COLOR_LOG_IF(debugDump,
                   "[%s()] Read_FWLMC_TBL_DB W1_LMC_TBL Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, W2_LMC_TBL.R.Input[i],
                   W2_LMC_TBL.R.Input[i + 1] - 1024, W2_LMC_TBL.R.Input[i + 1]);
    }
  }

  W2_LMC_TBL.R.Slope[0] = rTBL_LMC.FW_LMC_H_W2_SLOPE0;
  W2_LMC_TBL.R.Slope[1] = rTBL_LMC.FW_LMC_H_W2_SLOPE1;
  W2_LMC_TBL.R.Slope[2] = rTBL_LMC.FW_LMC_H_W2_SLOPE2;
  W2_LMC_TBL.R.Slope[3] = rTBL_LMC.FW_LMC_H_W2_SLOPE3;
  W2_LMC_TBL.R.Slope[4] = rTBL_LMC.FW_LMC_H_W2_SLOPE4;
  W2_LMC_TBL.R.Slope[5] = rTBL_LMC.FW_LMC_H_W2_SLOPE5;
  W2_LMC_TBL.R.WgtLS = rTBL_LMC.FW_LMC_H_W2_WGT_LSLOPE;
  W2_LMC_TBL.R.WgtUS = rTBL_LMC.FW_LMC_H_W2_WGT_USLOPE;
  W2_LMC_TBL.G.Input[0] = rTBL_LMC.FW_LMC_Y_W2_L;
  W2_LMC_TBL.G.Input[1] = rTBL_LMC.FW_LMC_Y_W2_POINT0;
  W2_LMC_TBL.G.Input[2] = rTBL_LMC.FW_LMC_Y_W2_POINT1;
  W2_LMC_TBL.G.Input[3] = rTBL_LMC.FW_LMC_Y_W2_POINT2;
  W2_LMC_TBL.G.Input[4] = rTBL_LMC.FW_LMC_Y_W2_POINT3;
  W2_LMC_TBL.G.Input[5] = rTBL_LMC.FW_LMC_Y_W2_POINT4;
  W2_LMC_TBL.G.Input[6] = rTBL_LMC.FW_LMC_Y_W2_U;
  W2_LMC_TBL.G.Slope[0] = rTBL_LMC.FW_LMC_Y_W2_SLOPE0;
  W2_LMC_TBL.G.Slope[1] = rTBL_LMC.FW_LMC_Y_W2_SLOPE1;
  W2_LMC_TBL.G.Slope[2] = rTBL_LMC.FW_LMC_Y_W2_SLOPE2;
  W2_LMC_TBL.G.Slope[3] = rTBL_LMC.FW_LMC_Y_W2_SLOPE3;
  W2_LMC_TBL.G.Slope[4] = rTBL_LMC.FW_LMC_Y_W2_SLOPE4;
  W2_LMC_TBL.G.Slope[5] = rTBL_LMC.FW_LMC_Y_W2_SLOPE5;
  W2_LMC_TBL.G.WgtLS = rTBL_LMC.FW_LMC_Y_W2_WGT_LSLOPE;
  W2_LMC_TBL.G.WgtUS = rTBL_LMC.FW_LMC_Y_W2_WGT_USLOPE;
  W2_LMC_TBL.B.Input[0] = rTBL_LMC.FW_LMC_S_W2_L;
  W2_LMC_TBL.B.Input[1] = rTBL_LMC.FW_LMC_S_W2_POINT0;
  W2_LMC_TBL.B.Input[2] = rTBL_LMC.FW_LMC_S_W2_POINT1;
  W2_LMC_TBL.B.Input[3] = rTBL_LMC.FW_LMC_S_W2_POINT2;
  W2_LMC_TBL.B.Input[4] = rTBL_LMC.FW_LMC_S_W2_POINT3;
  W2_LMC_TBL.B.Input[5] = rTBL_LMC.FW_LMC_S_W2_POINT4;
  W2_LMC_TBL.B.Input[6] = rTBL_LMC.FW_LMC_S_W2_U;
  W2_LMC_TBL.B.Slope[0] = rTBL_LMC.FW_LMC_S_W2_SLOPE0;
  W2_LMC_TBL.B.Slope[1] = rTBL_LMC.FW_LMC_S_W2_SLOPE1;
  W2_LMC_TBL.B.Slope[2] = rTBL_LMC.FW_LMC_S_W2_SLOPE2;
  W2_LMC_TBL.B.Slope[3] = rTBL_LMC.FW_LMC_S_W2_SLOPE3;
  W2_LMC_TBL.B.Slope[4] = rTBL_LMC.FW_LMC_S_W2_SLOPE4;
  W2_LMC_TBL.B.Slope[5] = rTBL_LMC.FW_LMC_S_W2_SLOPE5;
  W2_LMC_TBL.B.WgtLS = rTBL_LMC.FW_LMC_S_W2_WGT_LSLOPE;
  W2_LMC_TBL.B.WgtUS = rTBL_LMC.FW_LMC_S_W2_WGT_USLOPE;

  W3_LMC_TBL.R.Input[0] = rTBL_LMC.FW_LMC_H_W3_L;
  W3_LMC_TBL.R.Input[1] = rTBL_LMC.FW_LMC_H_W3_POINT0;
  W3_LMC_TBL.R.Input[2] = rTBL_LMC.FW_LMC_H_W3_POINT1;
  W3_LMC_TBL.R.Input[3] = rTBL_LMC.FW_LMC_H_W3_POINT2;
  W3_LMC_TBL.R.Input[4] = rTBL_LMC.FW_LMC_H_W3_POINT3;
  W3_LMC_TBL.R.Input[5] = rTBL_LMC.FW_LMC_H_W3_POINT4;
  W3_LMC_TBL.R.Input[6] = rTBL_LMC.FW_LMC_H_W3_U;

  // deal with Hue crossing 0 degree
  for (i = 0; i < 6; i++) {
    if (W3_LMC_TBL.R.Input[i + 1] < W3_LMC_TBL.R.Input[i]) {
      W3_LMC_TBL.R.Input[i + 1] = W3_LMC_TBL.R.Input[i + 1] + 1024;

      COLOR_LOG_IF(debugDump,
                   "[%s()] Read_FWLMC_TBL_DB W1_LMC_TBL Input[%d], Input[%d] = "
                   "%d %d, => %d\n",
                   __FUNCTION__, i, i + 1, W3_LMC_TBL.R.Input[i],
                   W3_LMC_TBL.R.Input[i + 1] - 1024, W3_LMC_TBL.R.Input[i + 1]);
    }
  }

  W3_LMC_TBL.R.Slope[0] = rTBL_LMC.FW_LMC_H_W3_SLOPE0;
  W3_LMC_TBL.R.Slope[1] = rTBL_LMC.FW_LMC_H_W3_SLOPE1;
  W3_LMC_TBL.R.Slope[2] = rTBL_LMC.FW_LMC_H_W3_SLOPE2;
  W3_LMC_TBL.R.Slope[3] = rTBL_LMC.FW_LMC_H_W3_SLOPE3;
  W3_LMC_TBL.R.Slope[4] = rTBL_LMC.FW_LMC_H_W3_SLOPE4;
  W3_LMC_TBL.R.Slope[5] = rTBL_LMC.FW_LMC_H_W3_SLOPE5;
  W3_LMC_TBL.R.WgtLS = rTBL_LMC.FW_LMC_H_W3_WGT_LSLOPE;
  W3_LMC_TBL.R.WgtUS = rTBL_LMC.FW_LMC_H_W3_WGT_USLOPE;
  W3_LMC_TBL.G.Input[0] = rTBL_LMC.FW_LMC_Y_W3_L;
  W3_LMC_TBL.G.Input[1] = rTBL_LMC.FW_LMC_Y_W3_POINT0;
  W3_LMC_TBL.G.Input[2] = rTBL_LMC.FW_LMC_Y_W3_POINT1;
  W3_LMC_TBL.G.Input[3] = rTBL_LMC.FW_LMC_Y_W3_POINT2;
  W3_LMC_TBL.G.Input[4] = rTBL_LMC.FW_LMC_Y_W3_POINT3;
  W3_LMC_TBL.G.Input[5] = rTBL_LMC.FW_LMC_Y_W3_POINT4;
  W3_LMC_TBL.G.Input[6] = rTBL_LMC.FW_LMC_Y_W3_U;
  W3_LMC_TBL.G.Slope[0] = rTBL_LMC.FW_LMC_Y_W3_SLOPE0;
  W3_LMC_TBL.G.Slope[1] = rTBL_LMC.FW_LMC_Y_W3_SLOPE1;
  W3_LMC_TBL.G.Slope[2] = rTBL_LMC.FW_LMC_Y_W3_SLOPE2;
  W3_LMC_TBL.G.Slope[3] = rTBL_LMC.FW_LMC_Y_W3_SLOPE3;
  W3_LMC_TBL.G.Slope[4] = rTBL_LMC.FW_LMC_Y_W3_SLOPE4;
  W3_LMC_TBL.G.Slope[5] = rTBL_LMC.FW_LMC_Y_W3_SLOPE5;
  W3_LMC_TBL.G.WgtLS = rTBL_LMC.FW_LMC_Y_W3_WGT_LSLOPE;
  W3_LMC_TBL.G.WgtUS = rTBL_LMC.FW_LMC_Y_W3_WGT_USLOPE;
  W3_LMC_TBL.B.Input[0] = rTBL_LMC.FW_LMC_S_W3_L;
  W3_LMC_TBL.B.Input[1] = rTBL_LMC.FW_LMC_S_W3_POINT0;
  W3_LMC_TBL.B.Input[2] = rTBL_LMC.FW_LMC_S_W3_POINT1;
  W3_LMC_TBL.B.Input[3] = rTBL_LMC.FW_LMC_S_W3_POINT2;
  W3_LMC_TBL.B.Input[4] = rTBL_LMC.FW_LMC_S_W3_POINT3;
  W3_LMC_TBL.B.Input[5] = rTBL_LMC.FW_LMC_S_W3_POINT4;
  W3_LMC_TBL.B.Input[6] = rTBL_LMC.FW_LMC_S_W3_U;
  W3_LMC_TBL.B.Slope[0] = rTBL_LMC.FW_LMC_S_W3_SLOPE0;
  W3_LMC_TBL.B.Slope[1] = rTBL_LMC.FW_LMC_S_W3_SLOPE1;
  W3_LMC_TBL.B.Slope[2] = rTBL_LMC.FW_LMC_S_W3_SLOPE2;
  W3_LMC_TBL.B.Slope[3] = rTBL_LMC.FW_LMC_S_W3_SLOPE3;
  W3_LMC_TBL.B.Slope[4] = rTBL_LMC.FW_LMC_S_W3_SLOPE4;
  W3_LMC_TBL.B.Slope[5] = rTBL_LMC.FW_LMC_S_W3_SLOPE5;
  W3_LMC_TBL.B.WgtLS = rTBL_LMC.FW_LMC_S_W3_WGT_LSLOPE;
  W3_LMC_TBL.B.WgtUS = rTBL_LMC.FW_LMC_S_W3_WGT_USLOPE;
}

// fix start & end point
MVOID Fix_Start_End_Point(WINDOW& W1_LvLoMiredLo,
                          WINDOW& W2_LvLoMiredLo,
                          WINDOW& W3_LvLoMiredLo,
                          WINDOW& W1_LvLoMiredUp,
                          WINDOW& W2_LvLoMiredUp,
                          WINDOW& W3_LvLoMiredUp,
                          WINDOW& W1_LvUpMiredLo,
                          WINDOW& W2_LvUpMiredLo,
                          WINDOW& W3_LvUpMiredLo,
                          WINDOW& W1_LvUpMiredUp,
                          WINDOW& W2_LvUpMiredUp,
                          WINDOW& W3_LvUpMiredUp,
                          WINDOW& W1,
                          WINDOW& W2,
                          WINDOW& W3) {
  W1_LvLoMiredLo.R.Otput[0] = W1_LvLoMiredLo.R.Input[0];
  W1_LvLoMiredLo.G.Otput[0] = W1_LvLoMiredLo.G.Input[0];
  W1_LvLoMiredLo.B.Otput[0] = W1_LvLoMiredLo.B.Input[0];
  W2_LvLoMiredLo.R.Otput[0] = W2_LvLoMiredLo.R.Input[0];
  W2_LvLoMiredLo.G.Otput[0] = W2_LvLoMiredLo.G.Input[0];
  W2_LvLoMiredLo.B.Otput[0] = W2_LvLoMiredLo.B.Input[0];
  W3_LvLoMiredLo.R.Otput[0] = W3_LvLoMiredLo.R.Input[0];
  W3_LvLoMiredLo.G.Otput[0] = W3_LvLoMiredLo.G.Input[0];
  W3_LvLoMiredLo.B.Otput[0] = W3_LvLoMiredLo.B.Input[0];

  W1_LvLoMiredUp.R.Otput[0] = W1_LvLoMiredUp.R.Input[0];
  W1_LvLoMiredUp.G.Otput[0] = W1_LvLoMiredUp.G.Input[0];
  W1_LvLoMiredUp.B.Otput[0] = W1_LvLoMiredUp.B.Input[0];
  W2_LvLoMiredUp.R.Otput[0] = W2_LvLoMiredUp.R.Input[0];
  W2_LvLoMiredUp.G.Otput[0] = W2_LvLoMiredUp.G.Input[0];
  W2_LvLoMiredUp.B.Otput[0] = W2_LvLoMiredUp.B.Input[0];
  W3_LvLoMiredUp.R.Otput[0] = W3_LvLoMiredUp.R.Input[0];
  W3_LvLoMiredUp.G.Otput[0] = W3_LvLoMiredUp.G.Input[0];
  W3_LvLoMiredUp.B.Otput[0] = W3_LvLoMiredUp.B.Input[0];

  W1_LvUpMiredLo.R.Otput[0] = W1_LvUpMiredLo.R.Input[0];
  W1_LvUpMiredLo.G.Otput[0] = W1_LvUpMiredLo.G.Input[0];
  W1_LvUpMiredLo.B.Otput[0] = W1_LvUpMiredLo.B.Input[0];
  W2_LvUpMiredLo.R.Otput[0] = W2_LvUpMiredLo.R.Input[0];
  W2_LvUpMiredLo.G.Otput[0] = W2_LvUpMiredLo.G.Input[0];
  W2_LvUpMiredLo.B.Otput[0] = W2_LvUpMiredLo.B.Input[0];
  W3_LvUpMiredLo.R.Otput[0] = W3_LvUpMiredLo.R.Input[0];
  W3_LvUpMiredLo.G.Otput[0] = W3_LvUpMiredLo.G.Input[0];
  W3_LvUpMiredLo.B.Otput[0] = W3_LvUpMiredLo.B.Input[0];

  W1_LvUpMiredUp.R.Otput[0] = W1_LvUpMiredUp.R.Input[0];
  W1_LvUpMiredUp.G.Otput[0] = W1_LvUpMiredUp.G.Input[0];
  W1_LvUpMiredUp.B.Otput[0] = W1_LvUpMiredUp.B.Input[0];
  W2_LvUpMiredUp.R.Otput[0] = W2_LvUpMiredUp.R.Input[0];
  W2_LvUpMiredUp.G.Otput[0] = W2_LvUpMiredUp.G.Input[0];
  W2_LvUpMiredUp.B.Otput[0] = W2_LvUpMiredUp.B.Input[0];
  W3_LvUpMiredUp.R.Otput[0] = W3_LvUpMiredUp.R.Input[0];
  W3_LvUpMiredUp.G.Otput[0] = W3_LvUpMiredUp.G.Input[0];
  W3_LvUpMiredUp.B.Otput[0] = W3_LvUpMiredUp.B.Input[0];

  W1.R.Otput[0] = W1.R.Input[0];
  W1.G.Otput[0] = W1.G.Input[0];
  W1.B.Otput[0] = W1.B.Input[0];
  W2.R.Otput[0] = W2.R.Input[0];
  W2.G.Otput[0] = W2.G.Input[0];
  W2.B.Otput[0] = W2.B.Input[0];
  W3.R.Otput[0] = W3.R.Input[0];
  W3.G.Otput[0] = W3.G.Input[0];
  W3.B.Otput[0] = W3.B.Input[0];

  // fix end point
  W1_LvLoMiredLo.R.Otput[6] = W1_LvLoMiredLo.R.Input[6];
  W1_LvLoMiredLo.G.Otput[6] = W1_LvLoMiredLo.G.Input[6];
  W1_LvLoMiredLo.B.Otput[6] = W1_LvLoMiredLo.B.Input[6];
  W2_LvLoMiredLo.R.Otput[6] = W2_LvLoMiredLo.R.Input[6];
  W2_LvLoMiredLo.G.Otput[6] = W2_LvLoMiredLo.G.Input[6];
  W2_LvLoMiredLo.B.Otput[6] = W2_LvLoMiredLo.B.Input[6];
  W3_LvLoMiredLo.R.Otput[6] = W3_LvLoMiredLo.R.Input[6];
  W3_LvLoMiredLo.G.Otput[6] = W3_LvLoMiredLo.G.Input[6];
  W3_LvLoMiredLo.B.Otput[6] = W3_LvLoMiredLo.B.Input[6];

  W1_LvLoMiredUp.R.Otput[6] = W1_LvLoMiredUp.R.Input[6];
  W1_LvLoMiredUp.G.Otput[6] = W1_LvLoMiredUp.G.Input[6];
  W1_LvLoMiredUp.B.Otput[6] = W1_LvLoMiredUp.B.Input[6];
  W2_LvLoMiredUp.R.Otput[6] = W2_LvLoMiredUp.R.Input[6];
  W2_LvLoMiredUp.G.Otput[6] = W2_LvLoMiredUp.G.Input[6];
  W2_LvLoMiredUp.B.Otput[6] = W2_LvLoMiredUp.B.Input[6];
  W3_LvLoMiredUp.R.Otput[6] = W3_LvLoMiredUp.R.Input[6];
  W3_LvLoMiredUp.G.Otput[6] = W3_LvLoMiredUp.G.Input[6];
  W3_LvLoMiredUp.B.Otput[6] = W3_LvLoMiredUp.B.Input[6];

  W1_LvUpMiredLo.R.Otput[6] = W1_LvUpMiredLo.R.Input[6];
  W1_LvUpMiredLo.G.Otput[6] = W1_LvUpMiredLo.G.Input[6];
  W1_LvUpMiredLo.B.Otput[6] = W1_LvUpMiredLo.B.Input[6];
  W2_LvUpMiredLo.R.Otput[6] = W2_LvUpMiredLo.R.Input[6];
  W2_LvUpMiredLo.G.Otput[6] = W2_LvUpMiredLo.G.Input[6];
  W2_LvUpMiredLo.B.Otput[6] = W2_LvUpMiredLo.B.Input[6];
  W3_LvUpMiredLo.R.Otput[6] = W3_LvUpMiredLo.R.Input[6];
  W3_LvUpMiredLo.G.Otput[6] = W3_LvUpMiredLo.G.Input[6];
  W3_LvUpMiredLo.B.Otput[6] = W3_LvUpMiredLo.B.Input[6];

  W1_LvUpMiredUp.R.Otput[6] = W1_LvUpMiredUp.R.Input[6];
  W1_LvUpMiredUp.G.Otput[6] = W1_LvUpMiredUp.G.Input[6];
  W1_LvUpMiredUp.B.Otput[6] = W1_LvUpMiredUp.B.Input[6];
  W2_LvUpMiredUp.R.Otput[6] = W2_LvUpMiredUp.R.Input[6];
  W2_LvUpMiredUp.G.Otput[6] = W2_LvUpMiredUp.G.Input[6];
  W2_LvUpMiredUp.B.Otput[6] = W2_LvUpMiredUp.B.Input[6];
  W3_LvUpMiredUp.R.Otput[6] = W3_LvUpMiredUp.R.Input[6];
  W3_LvUpMiredUp.G.Otput[6] = W3_LvUpMiredUp.G.Input[6];
  W3_LvUpMiredUp.B.Otput[6] = W3_LvUpMiredUp.B.Input[6];

  W1.R.Otput[6] = W1.R.Input[6];
  W1.G.Otput[6] = W1.G.Input[6];
  W1.B.Otput[6] = W1.B.Input[6];
  W2.R.Otput[6] = W2.R.Input[6];
  W2.G.Otput[6] = W2.G.Input[6];
  W2.B.Otput[6] = W2.B.Input[6];
  W3.R.Otput[6] = W3.R.Input[6];
  W3.G.Otput[6] = W3.G.Input[6];
  W3.B.Otput[6] = W3.B.Input[6];
}

#if defined(ISP_HAL_MT8195)
// LMC init function
MVOID LMC_DB_INIT(isp_color_Param const& rTBL_LV_Lo_CT_Lo,
                  ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL) {
  // 1. some control register need to force specific value
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_INK_EN = 0;       // set ink = 0
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_INK_EN = 0;       // set ink = 0
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W3_INK_EN = 0;       // set ink = 0
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_INK_DELTA_MODE = 0;  // set ink = 0
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_INK_CH = 0;          // set ink = 0
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_CG_DISABLE = 0;      // set CG = 0

  // 2. some control register need to align rTBL_LV_Lo_CT_Lo
  // rSmoothCOLOR_TBL.lmc_cfg.bits.COLOR_cm_bypass      =
  // rTBL_LV_Lo_CT_Lo.lmc_cfg.bits.COLOR_cm_bypass;
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_EN =      // assign w1 en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W1_EN;                // assign w1 en
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_WGT_EN =  // assign w1 WGT en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W1_WGT_EN;            // assign w1 WGT en
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_EN =      // assign w2 en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W2_EN;                // assign w2 en
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_WGT_EN =  // assign w2 WGT en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W2_WGT_EN;            // assign w2 WGT en
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W3_EN =      // assign w3 en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W3_EN;                // assign w3 en
  rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W3_WGT_EN =  // assign w3 WGT en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W3_WGT_EN;            // assign w3 WGT en
}
#endif

// LMC init function
MVOID LMC_DB_INIT_DRV(isp_color_Param const& rTBL_LV_Lo_CT_Lo,
                      mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL) {
  // 1. some control register need to force specific value
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_INK_EN = 0;       // set ink = 0
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_INK_EN = 0;       // set ink = 0
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W3_INK_EN = 0;       // set ink = 0
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_INK_DELTA_MODE = 0;  // set ink = 0
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_INK_CH = 0;          // set ink = 0
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_CG_DISABLE = 0;      // set CG = 0

  // 2. some control register need to align rTBL_LV_Lo_CT_Lo
  // rSmoothCOLOR_TBL.lmc_cfg.bits.COLOR_cm_bypass      =
  // rTBL_LV_Lo_CT_Lo.lmc_cfg.bits.COLOR_cm_bypass;
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_EN =      // assign w1 en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W1_EN;                    // assign w1 en
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_WGT_EN =  // assign w1 WGT en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W1_WGT_EN;                // assign w1 WGT en
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_EN =      // assign w2 en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W2_EN;                    // assign w2 en
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_WGT_EN =  // assign w2 WGT en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W2_WGT_EN;                // assign w2 WGT en
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W3_EN =      // assign w3 en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W3_EN;                    // assign w3 en
  rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W3_WGT_EN =  // assign w3 WGT en
      rTBL_LV_Lo_CT_Lo.TNC_LMC_W3_WGT_EN;                // assign w3 WGT en
}

#if defined(ISP_HAL_MT8195)
// LMC result log function
MVOID LMC_DB_LOG(ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL, MBOOL bSmoothLMCDebug) {
  // debug info
  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_EN/WGT_EN/INK_EN"
               " = %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_EN,
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_WGT_EN,
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_INK_EN);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_EN/WGT_EN/INK_EN"
               " = %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_EN,
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_WGT_EN,
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_INK_EN);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_EN/WGT_EN/INK_EN"
               " = %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W3_EN,
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W3_WGT_EN,
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W3_INK_EN);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_R_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_L,
               rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_POINT0,
               rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT1,
               rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT2,
               rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT3,
               rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_POINT4,
               rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_R_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W1_R_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w1_r_4.bits.TNC_LMC_W1_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w1_r_4.bits.TNC_LMC_W1_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_G_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_L,
               rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_POINT0,
               rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT1,
               rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT2,
               rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT3,
               rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_POINT4,
               rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_G_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W1_G_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w1_g_4.bits.TNC_LMC_W1_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w1_g_4.bits.TNC_LMC_W1_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_B_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_L,
               rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_POINT0,
               rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT1,
               rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT2,
               rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT3,
               rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_POINT4,
               rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_B_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W1_B_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w1_b_4.bits.TNC_LMC_W1_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w1_b_4.bits.TNC_LMC_W1_B_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_R_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_L,
               rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_POINT0,
               rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT1,
               rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT2,
               rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT3,
               rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_POINT4,
               rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_R_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W2_R_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w2_r_4.bits.TNC_LMC_W2_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w2_r_4.bits.TNC_LMC_W2_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_G_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_L,
               rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_POINT0,
               rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT1,
               rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT2,
               rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT3,
               rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_POINT4,
               rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_G_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W2_G_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w2_g_4.bits.TNC_LMC_W2_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w2_g_4.bits.TNC_LMC_W2_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_B_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_L,
               rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_POINT0,
               rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT1,
               rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT2,
               rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT3,
               rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_POINT4,
               rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_B_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W2_B_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w2_b_4.bits.TNC_LMC_W2_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w2_b_4.bits.TNC_LMC_W2_B_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_R_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_L,
               rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_POINT0,
               rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT1,
               rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT2,
               rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT3,
               rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_POINT4,
               rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_R_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W3_R_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w3_r_4.bits.TNC_LMC_W3_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w3_r_4.bits.TNC_LMC_W3_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_G_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_L,
               rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_POINT0,
               rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT1,
               rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT2,
               rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT3,
               rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_POINT4,
               rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_G_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W3_G_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w3_g_4.bits.TNC_LMC_W3_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w3_g_4.bits.TNC_LMC_W3_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_B_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_L,
               rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_POINT0,
               rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT1,
               rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT2,
               rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT3,
               rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_POINT4,
               rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_B_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W3_B_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w3_b_4.bits.TNC_LMC_W3_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w3_b_4.bits.TNC_LMC_W3_B_WGT_USLOPE);
}
#endif

// LMC result log function
MVOID LMC_DB_LOG_DRV(mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL,
                     MBOOL bSmoothLMCDebug) {
  // debug info
  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_EN/WGT_EN/INK_EN"
               " = %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_EN,
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_WGT_EN,
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_INK_EN);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_EN/WGT_EN/INK_EN"
               " = %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_EN,
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_WGT_EN,
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_INK_EN);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_EN/WGT_EN/INK_EN"
               " = %d %d %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W3_EN,
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W3_WGT_EN,
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W3_INK_EN);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_R_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_L,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_R_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W1_R_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_G_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_L,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_G_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W1_G_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_B_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_L,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W1_B_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W1_B_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_R_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_L,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_R_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W2_R_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_G_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_L,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_G_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W2_G_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_B_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_L,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W2_B_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W2_B_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_R_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_L,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_R_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W3_R_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_G_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_L,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_G_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W3_G_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_B_L/0/1/2/3/4/U"
               " POINT= %d %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_L,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_U);

  COLOR_LOG_IF(bSmoothLMCDebug,
               "[%s()] SmoothLMC result W3_B_SLOPE 0/1/2/3/4/5"
               " = %d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE5);

  COLOR_LOG_IF(bSmoothLMCDebug, "[%s()] SmoothLMC result W3_B_WGT_L/U= %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_USLOPE);
}

#if defined(ISP_HAL_MT8195)
/*
 * This function do LMC interpolation for DB format
 * Where input includes SmoothColor parameter, 4 color tbl, SmoothColor output,
 * IIR_EN Output: rSmoothCOLOR_TBL Note: ISP7.0/ISP7.1 LMC is RGB domain but
 * ISP6s and before and ISP7S and after are YUV(YSH) domain
 */
MVOID InterParamLMC_DB(ISP_SMOOTH_COLOR_PARAM_T& rParam,
                       isp_color_Param const& rTBL_LV_Lo_CT_Lo,
                       isp_color_Param const& rTBL_LV_Lo_CT_Up,
                       isp_color_Param const& rTBL_LV_Up_CT_Lo,
                       isp_color_Param const& rTBL_LV_Up_CT_Up,
                       ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL,
                       MBOOL IIR_EN) {
  COLOR_LOG_IF(debugDump, "[%s()] Start!\n", __FUNCTION__);
  MBOOL bSmoothLMCDebug = MFALSE;  // Ture: Dump LMC setting
  // 1: dump, 0: dont dump
  getPropInt("vendor.debug.smooth_color.lmc_dump", &bSmoothLMCDebug, 0);

  COLOR_LOG_IF(
      bSmoothLMCDebug,
      "[%s()] u4RealMired = %d, u4UpperMired = %d, "
      "u4LowerMired = %d, i4RealLV = %d, i4UpperLV = %d, i4LowerLV = %d\n",
      __FUNCTION__, rParam.u4RealMired, rParam.u4UpperMired,
      rParam.u4LowerMired, rParam.i4RealLV, rParam.i4UpperLV, rParam.i4LowerLV);

  /*--- Initialize Parameter ---*/
  MUINT32 i = 0;
  // True if bIsCapture or bIsInitial
  MBOOL IsCapture = (rParam.bIsCapture | rParam.bIsInitial);
  MUINT32 u4RealMired = rParam.u4RealMired;    // Real Mired CT
  MUINT32 u4UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  MUINT32 u4LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  MINT32 i4RealLV = rParam.i4RealLV;           // Real LV
  MINT32 i4UpperLV = rParam.i4UpperLV;         // Upper LV
  MINT32 i4LowerLV = rParam.i4LowerLV;         // Lower LV
  MUINT32 u4HueStep = rParam.u4HueStep;        // IIR HUE SPEED
  MUINT32 u4SatStep = rParam.u4SatStep;        // IIR SAT SPEED
  MUINT32 u4LumStep = rParam.u4LumStep;        // IIR LUMA SPEED

  // 4 input table, tmp and final W1
  WINDOW W1_LvLoMiredLo = {0};
  WINDOW W1_LvLoMiredUp = {0};
  WINDOW W1_LvUpMiredLo = {0};
  WINDOW W1_LvUpMiredUp = {0};
  WINDOW W1 = {0};
  WINDOW Final_W1 = {0};

  // 4 input table, tmp and final W2
  WINDOW W2_LvLoMiredLo = {0};
  WINDOW W2_LvLoMiredUp = {0};
  WINDOW W2_LvUpMiredLo = {0};
  WINDOW W2_LvUpMiredUp = {0};
  WINDOW W2 = {0};
  WINDOW Final_W2 = {0};

  // 4 input table, tmp and final W3
  WINDOW W3_LvLoMiredLo = {0};
  WINDOW W3_LvLoMiredUp = {0};
  WINDOW W3_LvUpMiredLo = {0};
  WINDOW W3_LvUpMiredUp = {0};
  WINDOW W3 = {0};
  WINDOW Final_W3 = {0};

  // ISP_NVRAM_COLOR_CM_CONTROL_T => move to InterParam3DLUT outside ?
  // some control registers force specific value or align rTBL_LV_Lo_CT_Lo
  LMC_DB_INIT(rTBL_LV_Lo_CT_Lo, rSmoothCOLOR_TBL);

  // Read previous table
  Read_Prv_TBL(Final_W1, Final_W2, Final_W3, rSmoothCOLOR_TBL);

  // Read Table : LV Lower CT Lower
  Read_LMC_TBL_DB(W1_LvLoMiredLo, W2_LvLoMiredLo, W3_LvLoMiredLo,
                  rTBL_LV_Lo_CT_Lo);
  // Read Table : LV Lower CT Upper
  Read_LMC_TBL_DB(W1_LvLoMiredUp, W2_LvLoMiredUp, W3_LvLoMiredUp,
                  rTBL_LV_Lo_CT_Up);
  // Read Table : LV Upper CT Lower
  Read_LMC_TBL_DB(W1_LvUpMiredLo, W2_LvUpMiredLo, W3_LvUpMiredLo,
                  rTBL_LV_Up_CT_Lo);
  // Read Table : LV Upper CT Upper
  Read_LMC_TBL_DB(W1_LvUpMiredUp, W2_LvUpMiredUp, W3_LvUpMiredUp,
                  rTBL_LV_Up_CT_Up);

  // W1/W2/W3 R/G/B WgtLS Interpolation
  W1.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.R.WgtLS, W1_LvLoMiredUp.R.WgtLS,
                                W1_LvUpMiredLo.R.WgtLS, W1_LvUpMiredUp.R.WgtLS);
  W1.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.G.WgtLS, W1_LvLoMiredUp.G.WgtLS,
                                W1_LvUpMiredLo.G.WgtLS, W1_LvUpMiredUp.G.WgtLS);
  W1.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.B.WgtLS, W1_LvLoMiredUp.B.WgtLS,
                                W1_LvUpMiredLo.B.WgtLS, W1_LvUpMiredUp.B.WgtLS);
  W2.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.R.WgtLS, W2_LvLoMiredUp.R.WgtLS,
                                W2_LvUpMiredLo.R.WgtLS, W2_LvUpMiredUp.R.WgtLS);
  W2.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.G.WgtLS, W2_LvLoMiredUp.G.WgtLS,
                                W2_LvUpMiredLo.G.WgtLS, W2_LvUpMiredUp.G.WgtLS);
  W2.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.B.WgtLS, W2_LvLoMiredUp.B.WgtLS,
                                W2_LvUpMiredLo.B.WgtLS, W2_LvUpMiredUp.B.WgtLS);
  W3.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.R.WgtLS, W3_LvLoMiredUp.R.WgtLS,
                                W3_LvUpMiredLo.R.WgtLS, W3_LvUpMiredUp.R.WgtLS);
  W3.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.G.WgtLS, W3_LvLoMiredUp.G.WgtLS,
                                W3_LvUpMiredLo.G.WgtLS, W3_LvUpMiredUp.G.WgtLS);
  W3.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.B.WgtLS, W3_LvLoMiredUp.B.WgtLS,
                                W3_LvUpMiredLo.B.WgtLS, W3_LvUpMiredUp.B.WgtLS);

  // W1/W2/W3 R/G/B WgtUS Interpolation
  W1.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.R.WgtUS, W1_LvLoMiredUp.R.WgtUS,
                                W1_LvUpMiredLo.R.WgtUS, W1_LvUpMiredUp.R.WgtUS);
  W1.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.G.WgtUS, W1_LvLoMiredUp.G.WgtUS,
                                W1_LvUpMiredLo.G.WgtUS, W1_LvUpMiredUp.G.WgtUS);
  W1.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.B.WgtUS, W1_LvLoMiredUp.B.WgtUS,
                                W1_LvUpMiredLo.B.WgtUS, W1_LvUpMiredUp.B.WgtUS);
  W2.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.R.WgtUS, W2_LvLoMiredUp.R.WgtUS,
                                W2_LvUpMiredLo.R.WgtUS, W2_LvUpMiredUp.R.WgtUS);
  W2.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.G.WgtUS, W2_LvLoMiredUp.G.WgtUS,
                                W2_LvUpMiredLo.G.WgtUS, W2_LvUpMiredUp.G.WgtUS);
  W2.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.B.WgtUS, W2_LvLoMiredUp.B.WgtUS,
                                W2_LvUpMiredLo.B.WgtUS, W2_LvUpMiredUp.B.WgtUS);
  W3.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.R.WgtUS, W3_LvLoMiredUp.R.WgtUS,
                                W3_LvUpMiredLo.R.WgtUS, W3_LvUpMiredUp.R.WgtUS);
  W3.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.G.WgtUS, W3_LvLoMiredUp.G.WgtUS,
                                W3_LvUpMiredLo.G.WgtUS, W3_LvUpMiredUp.G.WgtUS);
  W3.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.B.WgtUS, W3_LvLoMiredUp.B.WgtUS,
                                W3_LvUpMiredLo.B.WgtUS, W3_LvUpMiredUp.B.WgtUS);

  // W1/W2/W3 R/G/B Input[i] i=0~6 Interpolation
  for (i = 0; i < 7; i++) {
    W1.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.R.Input[i], W1_LvLoMiredUp.R.Input[i],
        W1_LvUpMiredLo.R.Input[i], W1_LvUpMiredUp.R.Input[i]);
    W1.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.G.Input[i], W1_LvLoMiredUp.G.Input[i],
        W1_LvUpMiredLo.G.Input[i], W1_LvUpMiredUp.G.Input[i]);
    W1.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.B.Input[i], W1_LvLoMiredUp.B.Input[i],
        W1_LvUpMiredLo.B.Input[i], W1_LvUpMiredUp.B.Input[i]);
    W2.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.R.Input[i], W2_LvLoMiredUp.R.Input[i],
        W2_LvUpMiredLo.R.Input[i], W2_LvUpMiredUp.R.Input[i]);
    W2.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.G.Input[i], W2_LvLoMiredUp.G.Input[i],
        W2_LvUpMiredLo.G.Input[i], W2_LvUpMiredUp.G.Input[i]);
    W2.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.B.Input[i], W2_LvLoMiredUp.B.Input[i],
        W2_LvUpMiredLo.B.Input[i], W2_LvUpMiredUp.B.Input[i]);
    W3.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.R.Input[i], W3_LvLoMiredUp.R.Input[i],
        W3_LvUpMiredLo.R.Input[i], W3_LvUpMiredUp.R.Input[i]);
    W3.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.G.Input[i], W3_LvLoMiredUp.G.Input[i],
        W3_LvUpMiredLo.G.Input[i], W3_LvUpMiredUp.G.Input[i]);
    W3.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.B.Input[i], W3_LvLoMiredUp.B.Input[i],
        W3_LvUpMiredLo.B.Input[i], W3_LvUpMiredUp.B.Input[i]);
  }

  // fix start & end point
  Fix_Start_End_Point(W1_LvLoMiredLo, W2_LvLoMiredLo, W3_LvLoMiredLo,
                      W1_LvLoMiredUp, W2_LvLoMiredUp, W3_LvLoMiredUp,
                      W1_LvUpMiredLo, W2_LvUpMiredLo, W3_LvUpMiredLo,
                      W1_LvUpMiredUp, W2_LvUpMiredUp, W3_LvUpMiredUp,
                      W1, W2, W3);

  // Get W1/W2/W3 R/G/B Otput[i] i=1~5
  for (i = 0; i < 5; i++) {
    // get 4 Otput[i] i=1~5 from Otput[i+1] = Otput[i] +
    // (Input[i+1]-Input[i])*Slope[i]/128, then interpolate unique Otput[i]
    // i=1~5
    W1_LvLoMiredLo.R.Otput[i + 1] = W1_LvLoMiredLo.R.Otput[i] +
        (((W1_LvLoMiredLo.R.Input[i + 1] - W1_LvLoMiredLo.R.Input[i]) *
              W1_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W1_LvLoMiredLo.G.Otput[i + 1] = W1_LvLoMiredLo.G.Otput[i] +
        (((W1_LvLoMiredLo.G.Input[i + 1] - W1_LvLoMiredLo.G.Input[i]) *
              W1_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W1_LvLoMiredLo.B.Otput[i + 1] = W1_LvLoMiredLo.B.Otput[i] +
        (((W1_LvLoMiredLo.B.Input[i + 1] - W1_LvLoMiredLo.B.Input[i]) *
              W1_LvLoMiredLo.B.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.R.Otput[i + 1] = W2_LvLoMiredLo.R.Otput[i] +
        (((W2_LvLoMiredLo.R.Input[i + 1] - W2_LvLoMiredLo.R.Input[i]) *
              W2_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.G.Otput[i + 1] = W2_LvLoMiredLo.G.Otput[i] +
        (((W2_LvLoMiredLo.G.Input[i + 1] - W2_LvLoMiredLo.G.Input[i]) *
              W2_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.B.Otput[i + 1] = W2_LvLoMiredLo.B.Otput[i] +
        (((W2_LvLoMiredLo.B.Input[i + 1] - W2_LvLoMiredLo.B.Input[i]) *
              W2_LvLoMiredLo.B.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.R.Otput[i + 1] = W3_LvLoMiredLo.R.Otput[i] +
        (((W3_LvLoMiredLo.R.Input[i + 1] - W3_LvLoMiredLo.R.Input[i]) *
              W3_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.G.Otput[i + 1] = W3_LvLoMiredLo.G.Otput[i] +
        (((W3_LvLoMiredLo.G.Input[i + 1] - W3_LvLoMiredLo.G.Input[i]) *
              W3_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.B.Otput[i + 1] = W3_LvLoMiredLo.B.Otput[i] +
        (((W3_LvLoMiredLo.B.Input[i + 1] - W3_LvLoMiredLo.B.Input[i]) *
              W3_LvLoMiredLo.B.Slope[i] + 64) >> 7);

    W1_LvLoMiredUp.R.Otput[i + 1] = W1_LvLoMiredUp.R.Otput[i] +
        (((W1_LvLoMiredUp.R.Input[i + 1] - W1_LvLoMiredUp.R.Input[i]) *
              W1_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W1_LvLoMiredUp.G.Otput[i + 1] = W1_LvLoMiredUp.G.Otput[i] +
        (((W1_LvLoMiredUp.G.Input[i + 1] - W1_LvLoMiredUp.G.Input[i]) *
              W1_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W1_LvLoMiredUp.B.Otput[i + 1] = W1_LvLoMiredUp.B.Otput[i] +
        (((W1_LvLoMiredUp.B.Input[i + 1] - W1_LvLoMiredUp.B.Input[i]) *
              W1_LvLoMiredUp.B.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.R.Otput[i + 1] = W2_LvLoMiredUp.R.Otput[i] +
        (((W2_LvLoMiredUp.R.Input[i + 1] - W2_LvLoMiredUp.R.Input[i]) *
              W2_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.G.Otput[i + 1] = W2_LvLoMiredUp.G.Otput[i] +
        (((W2_LvLoMiredUp.G.Input[i + 1] - W2_LvLoMiredUp.G.Input[i]) *
              W2_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.B.Otput[i + 1] = W2_LvLoMiredUp.B.Otput[i] +
        (((W2_LvLoMiredUp.B.Input[i + 1] - W2_LvLoMiredUp.B.Input[i]) *
              W2_LvLoMiredUp.B.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.R.Otput[i + 1] = W3_LvLoMiredUp.R.Otput[i] +
        (((W3_LvLoMiredUp.R.Input[i + 1] - W3_LvLoMiredUp.R.Input[i]) *
              W3_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.G.Otput[i + 1] = W3_LvLoMiredUp.G.Otput[i] +
        (((W3_LvLoMiredUp.G.Input[i + 1] - W3_LvLoMiredUp.G.Input[i]) *
              W3_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.B.Otput[i + 1] = W3_LvLoMiredUp.B.Otput[i] +
        (((W3_LvLoMiredUp.B.Input[i + 1] - W3_LvLoMiredUp.B.Input[i]) *
              W3_LvLoMiredUp.B.Slope[i] + 64) >> 7);

    W1_LvUpMiredLo.R.Otput[i + 1] = W1_LvUpMiredLo.R.Otput[i] +
        (((W1_LvUpMiredLo.R.Input[i + 1] - W1_LvUpMiredLo.R.Input[i]) *
              W1_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W1_LvUpMiredLo.G.Otput[i + 1] = W1_LvUpMiredLo.G.Otput[i] +
        (((W1_LvUpMiredLo.G.Input[i + 1] - W1_LvUpMiredLo.G.Input[i]) *
              W1_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W1_LvUpMiredLo.B.Otput[i + 1] = W1_LvUpMiredLo.B.Otput[i] +
        (((W1_LvUpMiredLo.B.Input[i + 1] - W1_LvUpMiredLo.B.Input[i]) *
              W1_LvUpMiredLo.B.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.R.Otput[i + 1] = W2_LvUpMiredLo.R.Otput[i] +
        (((W2_LvUpMiredLo.R.Input[i + 1] - W2_LvUpMiredLo.R.Input[i]) *
              W2_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.G.Otput[i + 1] = W2_LvUpMiredLo.G.Otput[i] +
        (((W2_LvUpMiredLo.G.Input[i + 1] - W2_LvUpMiredLo.G.Input[i]) *
              W2_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.B.Otput[i + 1] = W2_LvUpMiredLo.B.Otput[i] +
        (((W2_LvUpMiredLo.B.Input[i + 1] - W2_LvUpMiredLo.B.Input[i]) *
              W2_LvUpMiredLo.B.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.R.Otput[i + 1] = W3_LvUpMiredLo.R.Otput[i] +
        (((W3_LvUpMiredLo.R.Input[i + 1] - W3_LvUpMiredLo.R.Input[i]) *
              W3_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.G.Otput[i + 1] = W3_LvUpMiredLo.G.Otput[i] +
        (((W3_LvUpMiredLo.G.Input[i + 1] - W3_LvUpMiredLo.G.Input[i]) *
              W3_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.B.Otput[i + 1] = W3_LvUpMiredLo.B.Otput[i] +
        (((W3_LvUpMiredLo.B.Input[i + 1] - W3_LvUpMiredLo.B.Input[i]) *
              W3_LvUpMiredLo.B.Slope[i] + 64) >> 7);

    W1_LvUpMiredUp.R.Otput[i + 1] = W1_LvUpMiredUp.R.Otput[i] +
        (((W1_LvUpMiredUp.R.Input[i + 1] - W1_LvUpMiredUp.R.Input[i]) *
              W1_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W1_LvUpMiredUp.G.Otput[i + 1] = W1_LvUpMiredUp.G.Otput[i] +
        (((W1_LvUpMiredUp.G.Input[i + 1] - W1_LvUpMiredUp.G.Input[i]) *
              W1_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W1_LvUpMiredUp.B.Otput[i + 1] = W1_LvUpMiredUp.B.Otput[i] +
        (((W1_LvUpMiredUp.B.Input[i + 1] - W1_LvUpMiredUp.B.Input[i]) *
              W1_LvUpMiredUp.B.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.R.Otput[i + 1] = W2_LvUpMiredUp.R.Otput[i] +
        (((W2_LvUpMiredUp.R.Input[i + 1] - W2_LvUpMiredUp.R.Input[i]) *
              W2_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.G.Otput[i + 1] = W2_LvUpMiredUp.G.Otput[i] +
        (((W2_LvUpMiredUp.G.Input[i + 1] - W2_LvUpMiredUp.G.Input[i]) *
              W2_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.B.Otput[i + 1] = W2_LvUpMiredUp.B.Otput[i] +
        (((W2_LvUpMiredUp.B.Input[i + 1] - W2_LvUpMiredUp.B.Input[i]) *
              W2_LvUpMiredUp.B.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.R.Otput[i + 1] = W3_LvUpMiredUp.R.Otput[i] +
        (((W3_LvUpMiredUp.R.Input[i + 1] - W3_LvUpMiredUp.R.Input[i]) *
              W3_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.G.Otput[i + 1] = W3_LvUpMiredUp.G.Otput[i] +
        (((W3_LvUpMiredUp.G.Input[i + 1] - W3_LvUpMiredUp.G.Input[i]) *
              W3_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.B.Otput[i + 1] = W3_LvUpMiredUp.B.Otput[i] +
        (((W3_LvUpMiredUp.B.Input[i + 1] - W3_LvUpMiredUp.B.Input[i]) *
              W3_LvUpMiredUp.B.Slope[i] + 64) >> 7);

    W1.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.R.Otput[i + 1], W1_LvLoMiredUp.R.Otput[i + 1],
        W1_LvUpMiredLo.R.Otput[i + 1], W1_LvUpMiredUp.R.Otput[i + 1]);
    W1.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.G.Otput[i + 1], W1_LvLoMiredUp.G.Otput[i + 1],
        W1_LvUpMiredLo.G.Otput[i + 1], W1_LvUpMiredUp.G.Otput[i + 1]);
    W1.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.B.Otput[i + 1], W1_LvLoMiredUp.B.Otput[i + 1],
        W1_LvUpMiredLo.B.Otput[i + 1], W1_LvUpMiredUp.B.Otput[i + 1]);
    W2.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.R.Otput[i + 1], W2_LvLoMiredUp.R.Otput[i + 1],
        W2_LvUpMiredLo.R.Otput[i + 1], W2_LvUpMiredUp.R.Otput[i + 1]);
    W2.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.G.Otput[i + 1], W2_LvLoMiredUp.G.Otput[i + 1],
        W2_LvUpMiredLo.G.Otput[i + 1], W2_LvUpMiredUp.G.Otput[i + 1]);
    W2.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.B.Otput[i + 1], W2_LvLoMiredUp.B.Otput[i + 1],
        W2_LvUpMiredLo.B.Otput[i + 1], W2_LvUpMiredUp.B.Otput[i + 1]);
    W3.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.R.Otput[i + 1], W3_LvLoMiredUp.R.Otput[i + 1],
        W3_LvUpMiredLo.R.Otput[i + 1], W3_LvUpMiredUp.R.Otput[i + 1]);
    W3.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.G.Otput[i + 1], W3_LvLoMiredUp.G.Otput[i + 1],
        W3_LvUpMiredLo.G.Otput[i + 1], W3_LvUpMiredUp.G.Otput[i + 1]);
    W3.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.B.Otput[i + 1], W3_LvLoMiredUp.B.Otput[i + 1],
        W3_LvUpMiredLo.B.Otput[i + 1], W3_LvUpMiredUp.B.Otput[i + 1]);
  }

  // Get W1/W2/W3 R/G/B Slope[i] i=0~5
  // -------------------------------------------------------------------------------------------------------
  // We have    : Otput[i+1] = Otput[i] + (Input[i+1] - Input[i])*Slope[i]/128
  // This means : Slope[i] = (Otput[i+1] - Otput[i])*128/(Input[i+1] - Input[i])
  // -------------------------------------------------------------------------------------------------------
  for (i = 0; i < 6; i++) {
    if (W1.R.Input[i + 1] == W1.R.Input[i]) {  // to avoid divide zero
      W1.R.Slope[i] = 128;
    } else if (W1.R.Otput[i + 1] == W1.R.Otput[i]) {
      W1.R.Slope[i] = 0;
    } else {  // ((W1.R.Input[i+1] - W1.R.Input[i])>>1) for rounding
      W1.R.Slope[i] = (((W1.R.Otput[i + 1] - W1.R.Otput[i]) << 7) +
                       ((W1.R.Input[i + 1] - W1.R.Input[i]) >> 1)) /
                      (W1.R.Input[i + 1] - W1.R.Input[i]);
    }

    if (W1.G.Input[i + 1] == W1.G.Input[i]) {  // to avoid divide zero
      W1.G.Slope[i] = 128;
    } else if (W1.G.Otput[i + 1] == W1.G.Otput[i]) {
      W1.G.Slope[i] = 0;
    } else {  // ((W1.G.Input[i+1] - W1.G.Input[i])>>1) for rounding
      W1.G.Slope[i] = (((W1.G.Otput[i + 1] - W1.G.Otput[i]) << 7) +
                       ((W1.G.Input[i + 1] - W1.G.Input[i]) >> 1)) /
                      (W1.G.Input[i + 1] - W1.G.Input[i]);
    }

    if (W1.B.Input[i + 1] == W1.B.Input[i]) {  // to avoid divide zero
      W1.B.Slope[i] = 128;
    } else if (W1.B.Otput[i + 1] == W1.B.Otput[i]) {
      W1.B.Slope[i] = 0;
    } else {  // ((W1.B.Input[i+1] - W1.B.Input[i])>>1) for rounding
      W1.B.Slope[i] = (((W1.B.Otput[i + 1] - W1.B.Otput[i]) << 7) +
                       ((W1.B.Input[i + 1] - W1.B.Input[i]) >> 1)) /
                      (W1.B.Input[i + 1] - W1.B.Input[i]);
    }

    if (W2.R.Input[i + 1] == W2.R.Input[i]) {  // to avoid divide zero
      W2.R.Slope[i] = 128;
    } else if (W2.R.Otput[i + 1] == W2.R.Otput[i]) {
      W2.R.Slope[i] = 0;
    } else {  // ((W2.R.Input[i+1] - W2.R.Input[i])>>1) for rounding
      W2.R.Slope[i] = (((W2.R.Otput[i + 1] - W2.R.Otput[i]) << 7) +
                       ((W2.R.Input[i + 1] - W2.R.Input[i]) >> 1)) /
                      (W2.R.Input[i + 1] - W2.R.Input[i]);
    }

    if (W2.G.Input[i + 1] == W2.G.Input[i]) {  // to avoid divide zero
      W2.G.Slope[i] = 128;
    } else if (W2.G.Otput[i + 1] == W2.G.Otput[i]) {
      W2.G.Slope[i] = 0;
    } else {  // ((W2.G.Input[i+1] - W2.G.Input[i])>>1) for rounding
      W2.G.Slope[i] = (((W2.G.Otput[i + 1] - W2.G.Otput[i]) << 7) +
                       ((W2.G.Input[i + 1] - W2.G.Input[i]) >> 1)) /
                      (W2.G.Input[i + 1] - W2.G.Input[i]);
    }

    if (W2.B.Input[i + 1] == W2.B.Input[i]) {  // to avoid divide zero
      W2.B.Slope[i] = 128;
    } else if (W2.B.Otput[i + 1] == W2.B.Otput[i]) {
      W2.B.Slope[i] = 0;
    } else {  // ((W2.B.Input[i+1] - W2.B.Input[i])>>1) for rounding
      W2.B.Slope[i] = (((W2.B.Otput[i + 1] - W2.B.Otput[i]) << 7) +
                       ((W2.B.Input[i + 1] - W2.B.Input[i]) >> 1)) /
                      (W2.B.Input[i + 1] - W2.B.Input[i]);
    }

    if (W3.R.Input[i + 1] == W3.R.Input[i]) {  // to avoid divide zero
      W3.R.Slope[i] = 128;
    } else if (W3.R.Otput[i + 1] == W3.R.Otput[i]) {
      W3.R.Slope[i] = 0;
    } else {  // ((W3.R.Input[i+1] - W3.R.Input[i])>>1) for rounding
      W3.R.Slope[i] = (((W3.R.Otput[i + 1] - W3.R.Otput[i]) << 7) +
                       ((W3.R.Input[i + 1] - W3.R.Input[i]) >> 1)) /
                      (W3.R.Input[i + 1] - W3.R.Input[i]);
    }

    if (W3.G.Input[i + 1] == W3.G.Input[i]) {  // to avoid divide zero
      W3.G.Slope[i] = 128;
    } else if (W3.G.Otput[i + 1] == W3.G.Otput[i]) {
      W3.G.Slope[i] = 0;
    } else {  // ((W3.G.Input[i+1] - W3.G.Input[i])>>1) for rounding
      W3.G.Slope[i] = (((W3.G.Otput[i + 1] - W3.G.Otput[i]) << 7) +
                       ((W3.G.Input[i + 1] - W3.G.Input[i]) >> 1)) /
                      (W3.G.Input[i + 1] - W3.G.Input[i]);
    }
    if (W3.B.Input[i + 1] == W3.B.Input[i]) {  // to avoid divide zero
      W3.B.Slope[i] = 128;
    } else if (W3.B.Otput[i + 1] == W3.B.Otput[i]) {
      W3.B.Slope[i] = 0;
    } else {  // ((W3.B.Input[i+1] - W3.B.Input[i])>>1) for rounding
      W3.B.Slope[i] = (((W3.B.Otput[i + 1] - W3.B.Otput[i]) << 7) +
                       ((W3.B.Input[i + 1] - W3.B.Input[i]) >> 1)) /
                      (W3.B.Input[i + 1] - W3.B.Input[i]);
    }
    W1.R.Slope[i] = ClipInt32(W1.R.Slope[i], 255, 0);  // clip 0~255
    W1.G.Slope[i] = ClipInt32(W1.G.Slope[i], 255, 0);  // clip 0~255
    W1.B.Slope[i] = ClipInt32(W1.B.Slope[i], 255, 0);  // clip 0~255
    W2.R.Slope[i] = ClipInt32(W2.R.Slope[i], 255, 0);  // clip 0~255
    W2.G.Slope[i] = ClipInt32(W2.G.Slope[i], 255, 0);  // clip 0~255
    W2.B.Slope[i] = ClipInt32(W2.B.Slope[i], 255, 0);  // clip 0~255
    W3.R.Slope[i] = ClipInt32(W3.R.Slope[i], 255, 0);  // clip 0~255
    W3.G.Slope[i] = ClipInt32(W3.G.Slope[i], 255, 0);  // clip 0~255
    W3.B.Slope[i] = ClipInt32(W3.B.Slope[i], 255, 0);  // clip 0~255
  }
  if ((IsCapture == MTRUE) || (IIR_EN == MFALSE)) {
    for (i = 0; i < 7; i++) {
      Final_W1.R.Input[i] = W1.R.Input[i];  // Final W1
      Final_W1.G.Input[i] = W1.G.Input[i];  // Final W1
      Final_W1.B.Input[i] = W1.B.Input[i];  // Final W1
      Final_W2.R.Input[i] = W2.R.Input[i];  // Final W2
      Final_W2.G.Input[i] = W2.G.Input[i];  // Final W2
      Final_W2.B.Input[i] = W2.B.Input[i];  // Final W2
      Final_W3.R.Input[i] = W3.R.Input[i];  // Final W3
      Final_W3.G.Input[i] = W3.G.Input[i];  // Final W3
      Final_W3.B.Input[i] = W3.B.Input[i];  // Final W3
    }
    for (i = 0; i < 6; i++) {
      Final_W1.R.Slope[i] = W1.R.Slope[i];  // Final W1
      Final_W1.G.Slope[i] = W1.G.Slope[i];  // Final W1
      Final_W1.B.Slope[i] = W1.B.Slope[i];  // Final W1
      Final_W2.R.Slope[i] = W2.R.Slope[i];  // Final W2
      Final_W2.G.Slope[i] = W2.G.Slope[i];  // Final W2
      Final_W2.B.Slope[i] = W2.B.Slope[i];  // Final W2
      Final_W3.R.Slope[i] = W3.R.Slope[i];  // Final W3
      Final_W3.G.Slope[i] = W3.G.Slope[i];  // Final W3
      Final_W3.B.Slope[i] = W3.B.Slope[i];  // Final W3
    }
    Final_W1.R.WgtLS = W1.R.WgtLS;  // Final W1
    Final_W1.G.WgtLS = W1.G.WgtLS;  // Final W1
    Final_W1.B.WgtLS = W1.B.WgtLS;  // Final W1
    Final_W2.R.WgtLS = W2.R.WgtLS;  // Final W2
    Final_W2.G.WgtLS = W2.G.WgtLS;  // Final W2
    Final_W2.B.WgtLS = W2.B.WgtLS;  // Final W2
    Final_W3.R.WgtLS = W3.R.WgtLS;  // Final W3
    Final_W3.G.WgtLS = W3.G.WgtLS;  // Final W3
    Final_W3.B.WgtLS = W3.B.WgtLS;  // Final W3

    Final_W1.R.WgtUS = W1.R.WgtUS;  // Final W1
    Final_W1.G.WgtUS = W1.G.WgtUS;  // Final W1
    Final_W1.B.WgtUS = W1.B.WgtUS;  // Final W1
    Final_W2.R.WgtUS = W2.R.WgtUS;  // Final W2
    Final_W2.G.WgtUS = W2.G.WgtUS;  // Final W2
    Final_W2.B.WgtUS = W2.B.WgtUS;  // Final W2
    Final_W3.R.WgtUS = W3.R.WgtUS;  // Final W3
    Final_W3.G.WgtUS = W3.G.WgtUS;  // Final W3
    Final_W3.B.WgtUS = W3.B.WgtUS;  // Final W3
  } else {
    for (i = 0; i < 7; i++) {
      Final_W1.R.Input[i] = IIR(Final_W1.R.Input[i], W1.R.Input[i], u4HueStep);
      Final_W1.G.Input[i] = IIR(Final_W1.G.Input[i], W1.G.Input[i], u4LumStep);
      Final_W1.B.Input[i] = IIR(Final_W1.B.Input[i], W1.B.Input[i], u4SatStep);
      Final_W2.R.Input[i] = IIR(Final_W2.R.Input[i], W2.R.Input[i], u4HueStep);
      Final_W2.G.Input[i] = IIR(Final_W2.G.Input[i], W2.G.Input[i], u4LumStep);
      Final_W2.B.Input[i] = IIR(Final_W2.B.Input[i], W2.B.Input[i], u4SatStep);
      Final_W3.R.Input[i] = IIR(Final_W3.R.Input[i], W3.R.Input[i], u4HueStep);
      Final_W3.G.Input[i] = IIR(Final_W3.G.Input[i], W3.G.Input[i], u4LumStep);
      Final_W3.B.Input[i] = IIR(Final_W3.B.Input[i], W3.B.Input[i], u4SatStep);
    }
    for (i = 0; i < 6; i++) {
      Final_W1.R.Slope[i] = IIR(Final_W1.R.Slope[i], W1.R.Slope[i], u4HueStep);
      Final_W1.G.Slope[i] = IIR(Final_W1.G.Slope[i], W1.G.Slope[i], u4LumStep);
      Final_W1.B.Slope[i] = IIR(Final_W1.B.Slope[i], W1.B.Slope[i], u4SatStep);
      Final_W2.R.Slope[i] = IIR(Final_W2.R.Slope[i], W2.R.Slope[i], u4HueStep);
      Final_W2.G.Slope[i] = IIR(Final_W2.G.Slope[i], W2.G.Slope[i], u4LumStep);
      Final_W2.B.Slope[i] = IIR(Final_W2.B.Slope[i], W2.B.Slope[i], u4SatStep);
      Final_W3.R.Slope[i] = IIR(Final_W3.R.Slope[i], W3.R.Slope[i], u4HueStep);
      Final_W3.G.Slope[i] = IIR(Final_W3.G.Slope[i], W3.G.Slope[i], u4LumStep);
      Final_W3.B.Slope[i] = IIR(Final_W3.B.Slope[i], W3.B.Slope[i], u4SatStep);
    }
    Final_W1.R.WgtLS = IIR(Final_W1.R.WgtLS, W1.R.WgtLS, u4HueStep);
    Final_W1.G.WgtLS = IIR(Final_W1.G.WgtLS, W1.G.WgtLS, u4LumStep);
    Final_W1.B.WgtLS = IIR(Final_W1.B.WgtLS, W1.B.WgtLS, u4SatStep);
    Final_W2.R.WgtLS = IIR(Final_W2.R.WgtLS, W2.R.WgtLS, u4HueStep);
    Final_W2.G.WgtLS = IIR(Final_W2.G.WgtLS, W2.G.WgtLS, u4LumStep);
    Final_W2.B.WgtLS = IIR(Final_W2.B.WgtLS, W2.B.WgtLS, u4SatStep);
    Final_W3.R.WgtLS = IIR(Final_W3.R.WgtLS, W3.R.WgtLS, u4HueStep);
    Final_W3.G.WgtLS = IIR(Final_W3.G.WgtLS, W3.G.WgtLS, u4LumStep);
    Final_W3.B.WgtLS = IIR(Final_W3.B.WgtLS, W3.B.WgtLS, u4SatStep);
    Final_W1.R.WgtUS = IIR(Final_W1.R.WgtUS, W1.R.WgtUS, u4HueStep);
    Final_W1.G.WgtUS = IIR(Final_W1.G.WgtUS, W1.G.WgtUS, u4LumStep);
    Final_W1.B.WgtUS = IIR(Final_W1.B.WgtUS, W1.B.WgtUS, u4SatStep);
    Final_W2.R.WgtUS = IIR(Final_W2.R.WgtUS, W2.R.WgtUS, u4HueStep);
    Final_W2.G.WgtUS = IIR(Final_W2.G.WgtUS, W2.G.WgtUS, u4LumStep);
    Final_W2.B.WgtUS = IIR(Final_W2.B.WgtUS, W2.B.WgtUS, u4SatStep);
    Final_W3.R.WgtUS = IIR(Final_W3.R.WgtUS, W3.R.WgtUS, u4HueStep);
    Final_W3.G.WgtUS = IIR(Final_W3.G.WgtUS, W3.G.WgtUS, u4LumStep);
    Final_W3.B.WgtUS = IIR(Final_W3.B.WgtUS, W3.B.WgtUS, u4SatStep);
  }

  // Write Final TBL to rSmoothCOLOR_TBL
  Write_Final_TBL(Final_W1, Final_W2, Final_W3, rSmoothCOLOR_TBL);

  if (bSmoothLMCDebug) {
    LMC_DB_LOG(rSmoothCOLOR_TBL, bSmoothLMCDebug);
  }
  COLOR_LOG_IF(debugDump, "[%s()] Finish!\n", __FUNCTION__);
}
#endif

/*
 * This function do LMC interpolation for DB format and assign value from alg
 * Where input includes SmoothColor parameter, 4 color tbl, SmoothColor output,
 * IIR_EN Output: rSmoothCOLOR_TBL Note: ISP7.0/ISP7.1 LMC is RGB domain but
 * ISP6s and before and ISP7S and after are YUV(YSH) domain
 * rSmoothCOLOR_TBL define from drv
 */
MVOID InterParamLMC_DB_DRV(ISP_SMOOTH_COLOR_PARAM_T& rParam,
                           isp_color_Param const& rTBL_LV_Lo_CT_Lo,
                           isp_color_Param const& rTBL_LV_Lo_CT_Up,
                           isp_color_Param const& rTBL_LV_Up_CT_Lo,
                           isp_color_Param const& rTBL_LV_Up_CT_Up,
                           mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL,
                           MBOOL IIR_EN) {
  COLOR_LOG_IF(debugDump, "[%s()] Start!\n", __FUNCTION__);
  // debugDump for necessary log during intermediate steps

  MBOOL bSmoothLMCDebug = MFALSE;  // Ture: Dump LMC setting
  // 1: dump, 0: dont dump
  getPropInt("vendor.debug.smooth_color.lmc_dump", &bSmoothLMCDebug, 0);

  COLOR_LOG_IF(bSmoothLMCDebug,
      "[%s()] u4RealMired = %d, u4UpperMired = %d, "
      "u4LowerMired = %d, i4RealLV = %d, i4UpperLV = %d, i4LowerLV = %d\n",
      __FUNCTION__, rParam.u4RealMired, rParam.u4UpperMired,
      rParam.u4LowerMired, rParam.i4RealLV, rParam.i4UpperLV, rParam.i4LowerLV);

  /*--- Initialize Parameter ---*/
  MUINT32 i = 0;
  // True if bIsCapture or bIsInitial
  MBOOL IsCapture = (rParam.bIsCapture | rParam.bIsInitial);
  MUINT32 u4RealMired = rParam.u4RealMired;    // Real Mired CT
  MUINT32 u4UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  MUINT32 u4LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  MINT32 i4RealLV = rParam.i4RealLV;           // Real LV
  MINT32 i4UpperLV = rParam.i4UpperLV;         // Upper LV
  MINT32 i4LowerLV = rParam.i4LowerLV;         // Lower LV
  MUINT32 u4HueStep = rParam.u4HueStep;        // IIR HUE SPEED
  MUINT32 u4SatStep = rParam.u4SatStep;        // IIR SAT SPEED
  MUINT32 u4LumStep = rParam.u4LumStep;        // IIR LUMA SPEED

  // 4 input table, tmp and final W1
  WINDOW W1_LvLoMiredLo = {0};
  WINDOW W1_LvLoMiredUp = {0};
  WINDOW W1_LvUpMiredLo = {0};
  WINDOW W1_LvUpMiredUp = {0};
  WINDOW W1 = {0};
  WINDOW Final_W1 = {0};

  // 4 input table, tmp and final W2
  WINDOW W2_LvLoMiredLo = {0};
  WINDOW W2_LvLoMiredUp = {0};
  WINDOW W2_LvUpMiredLo = {0};
  WINDOW W2_LvUpMiredUp = {0};
  WINDOW W2 = {0};
  WINDOW Final_W2 = {0};

  // 4 input table, tmp and final W3
  WINDOW W3_LvLoMiredLo = {0};
  WINDOW W3_LvLoMiredUp = {0};
  WINDOW W3_LvUpMiredLo = {0};
  WINDOW W3_LvUpMiredUp = {0};
  WINDOW W3 = {0};
  WINDOW Final_W3 = {0};

  // ISP_NVRAM_COLOR_CM_CONTROL_T => move to InterParam3DLUT outside ?
  // some control registers force specific value or align rTBL_LV_Lo_CT_Lo
  LMC_DB_INIT_DRV(rTBL_LV_Lo_CT_Lo, rSmoothCOLOR_TBL);

  // Read previous table
  Read_Prv_TBL_DRV(Final_W1, Final_W2, Final_W3, rSmoothCOLOR_TBL);

  // Read Table : LV Lower CT Lower
  Read_LMC_TBL_DB(W1_LvLoMiredLo, W2_LvLoMiredLo, W3_LvLoMiredLo,
                  rTBL_LV_Lo_CT_Lo);
  // Read Table : LV Lower CT Upper
  Read_LMC_TBL_DB(W1_LvLoMiredUp, W2_LvLoMiredUp, W3_LvLoMiredUp,
                  rTBL_LV_Lo_CT_Up);
  // Read Table : LV Upper CT Lower
  Read_LMC_TBL_DB(W1_LvUpMiredLo, W2_LvUpMiredLo, W3_LvUpMiredLo,
                  rTBL_LV_Up_CT_Lo);
  // Read Table : LV Upper CT Upper
  Read_LMC_TBL_DB(W1_LvUpMiredUp, W2_LvUpMiredUp, W3_LvUpMiredUp,
                  rTBL_LV_Up_CT_Up);

  // W1/W2/W3 R/G/B WgtLS Interpolation
  W1.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.R.WgtLS, W1_LvLoMiredUp.R.WgtLS,
                                W1_LvUpMiredLo.R.WgtLS, W1_LvUpMiredUp.R.WgtLS);
  W1.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.G.WgtLS, W1_LvLoMiredUp.G.WgtLS,
                                W1_LvUpMiredLo.G.WgtLS, W1_LvUpMiredUp.G.WgtLS);
  W1.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.B.WgtLS, W1_LvLoMiredUp.B.WgtLS,
                                W1_LvUpMiredLo.B.WgtLS, W1_LvUpMiredUp.B.WgtLS);
  W2.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.R.WgtLS, W2_LvLoMiredUp.R.WgtLS,
                                W2_LvUpMiredLo.R.WgtLS, W2_LvUpMiredUp.R.WgtLS);
  W2.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.G.WgtLS, W2_LvLoMiredUp.G.WgtLS,
                                W2_LvUpMiredLo.G.WgtLS, W2_LvUpMiredUp.G.WgtLS);
  W2.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.B.WgtLS, W2_LvLoMiredUp.B.WgtLS,
                                W2_LvUpMiredLo.B.WgtLS, W2_LvUpMiredUp.B.WgtLS);
  W3.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.R.WgtLS, W3_LvLoMiredUp.R.WgtLS,
                                W3_LvUpMiredLo.R.WgtLS, W3_LvUpMiredUp.R.WgtLS);
  W3.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.G.WgtLS, W3_LvLoMiredUp.G.WgtLS,
                                W3_LvUpMiredLo.G.WgtLS, W3_LvUpMiredUp.G.WgtLS);
  W3.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.B.WgtLS, W3_LvLoMiredUp.B.WgtLS,
                                W3_LvUpMiredLo.B.WgtLS, W3_LvUpMiredUp.B.WgtLS);

  // W1/W2/W3 R/G/B WgtUS Interpolation
  W1.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.R.WgtUS, W1_LvLoMiredUp.R.WgtUS,
                                W1_LvUpMiredLo.R.WgtUS, W1_LvUpMiredUp.R.WgtUS);
  W1.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.G.WgtUS, W1_LvLoMiredUp.G.WgtUS,
                                W1_LvUpMiredLo.G.WgtUS, W1_LvUpMiredUp.G.WgtUS);
  W1.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.B.WgtUS, W1_LvLoMiredUp.B.WgtUS,
                                W1_LvUpMiredLo.B.WgtUS, W1_LvUpMiredUp.B.WgtUS);
  W2.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.R.WgtUS, W2_LvLoMiredUp.R.WgtUS,
                                W2_LvUpMiredLo.R.WgtUS, W2_LvUpMiredUp.R.WgtUS);
  W2.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.G.WgtUS, W2_LvLoMiredUp.G.WgtUS,
                                W2_LvUpMiredLo.G.WgtUS, W2_LvUpMiredUp.G.WgtUS);
  W2.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.B.WgtUS, W2_LvLoMiredUp.B.WgtUS,
                                W2_LvUpMiredLo.B.WgtUS, W2_LvUpMiredUp.B.WgtUS);
  W3.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.R.WgtUS, W3_LvLoMiredUp.R.WgtUS,
                                W3_LvUpMiredLo.R.WgtUS, W3_LvUpMiredUp.R.WgtUS);
  W3.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.G.WgtUS, W3_LvLoMiredUp.G.WgtUS,
                                W3_LvUpMiredLo.G.WgtUS, W3_LvUpMiredUp.G.WgtUS);
  W3.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.B.WgtUS, W3_LvLoMiredUp.B.WgtUS,
                                W3_LvUpMiredLo.B.WgtUS, W3_LvUpMiredUp.B.WgtUS);

  // W1/W2/W3 R/G/B Input[i] i=0~6 Interpolation
  for (i = 0; i < 7; i++) {
    W1.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.R.Input[i], W1_LvLoMiredUp.R.Input[i],
        W1_LvUpMiredLo.R.Input[i], W1_LvUpMiredUp.R.Input[i]);
    W1.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.G.Input[i], W1_LvLoMiredUp.G.Input[i],
        W1_LvUpMiredLo.G.Input[i], W1_LvUpMiredUp.G.Input[i]);
    W1.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.B.Input[i], W1_LvLoMiredUp.B.Input[i],
        W1_LvUpMiredLo.B.Input[i], W1_LvUpMiredUp.B.Input[i]);
    W2.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.R.Input[i], W2_LvLoMiredUp.R.Input[i],
        W2_LvUpMiredLo.R.Input[i], W2_LvUpMiredUp.R.Input[i]);
    W2.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.G.Input[i], W2_LvLoMiredUp.G.Input[i],
        W2_LvUpMiredLo.G.Input[i], W2_LvUpMiredUp.G.Input[i]);
    W2.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.B.Input[i], W2_LvLoMiredUp.B.Input[i],
        W2_LvUpMiredLo.B.Input[i], W2_LvUpMiredUp.B.Input[i]);
    W3.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.R.Input[i], W3_LvLoMiredUp.R.Input[i],
        W3_LvUpMiredLo.R.Input[i], W3_LvUpMiredUp.R.Input[i]);
    W3.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.G.Input[i], W3_LvLoMiredUp.G.Input[i],
        W3_LvUpMiredLo.G.Input[i], W3_LvUpMiredUp.G.Input[i]);
    W3.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.B.Input[i], W3_LvLoMiredUp.B.Input[i],
        W3_LvUpMiredLo.B.Input[i], W3_LvUpMiredUp.B.Input[i]);
  }

  // fix start & end point
  Fix_Start_End_Point(W1_LvLoMiredLo, W2_LvLoMiredLo, W3_LvLoMiredLo,
                      W1_LvLoMiredUp, W2_LvLoMiredUp, W3_LvLoMiredUp,
                      W1_LvUpMiredLo, W2_LvUpMiredLo, W3_LvUpMiredLo,
                      W1_LvUpMiredUp, W2_LvUpMiredUp, W3_LvUpMiredUp,
                      W1, W2, W3);

  // Get W1/W2/W3 R/G/B Otput[i] i=1~5
  for (i = 0; i < 5; i++) {
    // get 4 Otput[i] i=1~5 from Otput[i+1] = Otput[i] +
    // (Input[i+1]-Input[i])*Slope[i]/128, then interpolate unique Otput[i]
    // i=1~5
    W1_LvLoMiredLo.R.Otput[i + 1] = W1_LvLoMiredLo.R.Otput[i] +
        (((W1_LvLoMiredLo.R.Input[i + 1] - W1_LvLoMiredLo.R.Input[i]) *
              W1_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W1_LvLoMiredLo.G.Otput[i + 1] = W1_LvLoMiredLo.G.Otput[i] +
        (((W1_LvLoMiredLo.G.Input[i + 1] - W1_LvLoMiredLo.G.Input[i]) *
              W1_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W1_LvLoMiredLo.B.Otput[i + 1] = W1_LvLoMiredLo.B.Otput[i] +
        (((W1_LvLoMiredLo.B.Input[i + 1] - W1_LvLoMiredLo.B.Input[i]) *
              W1_LvLoMiredLo.B.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.R.Otput[i + 1] = W2_LvLoMiredLo.R.Otput[i] +
        (((W2_LvLoMiredLo.R.Input[i + 1] - W2_LvLoMiredLo.R.Input[i]) *
              W2_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.G.Otput[i + 1] = W2_LvLoMiredLo.G.Otput[i] +
        (((W2_LvLoMiredLo.G.Input[i + 1] - W2_LvLoMiredLo.G.Input[i]) *
              W2_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.B.Otput[i + 1] = W2_LvLoMiredLo.B.Otput[i] +
        (((W2_LvLoMiredLo.B.Input[i + 1] - W2_LvLoMiredLo.B.Input[i]) *
              W2_LvLoMiredLo.B.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.R.Otput[i + 1] = W3_LvLoMiredLo.R.Otput[i] +
        (((W3_LvLoMiredLo.R.Input[i + 1] - W3_LvLoMiredLo.R.Input[i]) *
              W3_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.G.Otput[i + 1] = W3_LvLoMiredLo.G.Otput[i] +
        (((W3_LvLoMiredLo.G.Input[i + 1] - W3_LvLoMiredLo.G.Input[i]) *
              W3_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.B.Otput[i + 1] = W3_LvLoMiredLo.B.Otput[i] +
        (((W3_LvLoMiredLo.B.Input[i + 1] - W3_LvLoMiredLo.B.Input[i]) *
              W3_LvLoMiredLo.B.Slope[i] + 64) >> 7);

    W1_LvLoMiredUp.R.Otput[i + 1] = W1_LvLoMiredUp.R.Otput[i] +
        (((W1_LvLoMiredUp.R.Input[i + 1] - W1_LvLoMiredUp.R.Input[i]) *
              W1_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W1_LvLoMiredUp.G.Otput[i + 1] = W1_LvLoMiredUp.G.Otput[i] +
        (((W1_LvLoMiredUp.G.Input[i + 1] - W1_LvLoMiredUp.G.Input[i]) *
              W1_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W1_LvLoMiredUp.B.Otput[i + 1] = W1_LvLoMiredUp.B.Otput[i] +
        (((W1_LvLoMiredUp.B.Input[i + 1] - W1_LvLoMiredUp.B.Input[i]) *
              W1_LvLoMiredUp.B.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.R.Otput[i + 1] = W2_LvLoMiredUp.R.Otput[i] +
        (((W2_LvLoMiredUp.R.Input[i + 1] - W2_LvLoMiredUp.R.Input[i]) *
              W2_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.G.Otput[i + 1] = W2_LvLoMiredUp.G.Otput[i] +
        (((W2_LvLoMiredUp.G.Input[i + 1] - W2_LvLoMiredUp.G.Input[i]) *
              W2_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.B.Otput[i + 1] = W2_LvLoMiredUp.B.Otput[i] +
        (((W2_LvLoMiredUp.B.Input[i + 1] - W2_LvLoMiredUp.B.Input[i]) *
              W2_LvLoMiredUp.B.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.R.Otput[i + 1] = W3_LvLoMiredUp.R.Otput[i] +
        (((W3_LvLoMiredUp.R.Input[i + 1] - W3_LvLoMiredUp.R.Input[i]) *
              W3_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.G.Otput[i + 1] = W3_LvLoMiredUp.G.Otput[i] +
        (((W3_LvLoMiredUp.G.Input[i + 1] - W3_LvLoMiredUp.G.Input[i]) *
              W3_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.B.Otput[i + 1] = W3_LvLoMiredUp.B.Otput[i] +
        (((W3_LvLoMiredUp.B.Input[i + 1] - W3_LvLoMiredUp.B.Input[i]) *
              W3_LvLoMiredUp.B.Slope[i] + 64) >> 7);

    W1_LvUpMiredLo.R.Otput[i + 1] = W1_LvUpMiredLo.R.Otput[i] +
        (((W1_LvUpMiredLo.R.Input[i + 1] - W1_LvUpMiredLo.R.Input[i]) *
              W1_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W1_LvUpMiredLo.G.Otput[i + 1] = W1_LvUpMiredLo.G.Otput[i] +
        (((W1_LvUpMiredLo.G.Input[i + 1] - W1_LvUpMiredLo.G.Input[i]) *
              W1_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W1_LvUpMiredLo.B.Otput[i + 1] = W1_LvUpMiredLo.B.Otput[i] +
        (((W1_LvUpMiredLo.B.Input[i + 1] - W1_LvUpMiredLo.B.Input[i]) *
              W1_LvUpMiredLo.B.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.R.Otput[i + 1] = W2_LvUpMiredLo.R.Otput[i] +
        (((W2_LvUpMiredLo.R.Input[i + 1] - W2_LvUpMiredLo.R.Input[i]) *
              W2_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.G.Otput[i + 1] = W2_LvUpMiredLo.G.Otput[i] +
        (((W2_LvUpMiredLo.G.Input[i + 1] - W2_LvUpMiredLo.G.Input[i]) *
              W2_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.B.Otput[i + 1] = W2_LvUpMiredLo.B.Otput[i] +
        (((W2_LvUpMiredLo.B.Input[i + 1] - W2_LvUpMiredLo.B.Input[i]) *
              W2_LvUpMiredLo.B.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.R.Otput[i + 1] = W3_LvUpMiredLo.R.Otput[i] +
        (((W3_LvUpMiredLo.R.Input[i + 1] - W3_LvUpMiredLo.R.Input[i]) *
              W3_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.G.Otput[i + 1] = W3_LvUpMiredLo.G.Otput[i] +
        (((W3_LvUpMiredLo.G.Input[i + 1] - W3_LvUpMiredLo.G.Input[i]) *
              W3_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.B.Otput[i + 1] = W3_LvUpMiredLo.B.Otput[i] +
        (((W3_LvUpMiredLo.B.Input[i + 1] - W3_LvUpMiredLo.B.Input[i]) *
              W3_LvUpMiredLo.B.Slope[i] + 64) >> 7);

    W1_LvUpMiredUp.R.Otput[i + 1] = W1_LvUpMiredUp.R.Otput[i] +
        (((W1_LvUpMiredUp.R.Input[i + 1] - W1_LvUpMiredUp.R.Input[i]) *
              W1_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W1_LvUpMiredUp.G.Otput[i + 1] = W1_LvUpMiredUp.G.Otput[i] +
        (((W1_LvUpMiredUp.G.Input[i + 1] - W1_LvUpMiredUp.G.Input[i]) *
              W1_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W1_LvUpMiredUp.B.Otput[i + 1] = W1_LvUpMiredUp.B.Otput[i] +
        (((W1_LvUpMiredUp.B.Input[i + 1] - W1_LvUpMiredUp.B.Input[i]) *
              W1_LvUpMiredUp.B.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.R.Otput[i + 1] = W2_LvUpMiredUp.R.Otput[i] +
        (((W2_LvUpMiredUp.R.Input[i + 1] - W2_LvUpMiredUp.R.Input[i]) *
              W2_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.G.Otput[i + 1] = W2_LvUpMiredUp.G.Otput[i] +
        (((W2_LvUpMiredUp.G.Input[i + 1] - W2_LvUpMiredUp.G.Input[i]) *
              W2_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.B.Otput[i + 1] = W2_LvUpMiredUp.B.Otput[i] +
        (((W2_LvUpMiredUp.B.Input[i + 1] - W2_LvUpMiredUp.B.Input[i]) *
              W2_LvUpMiredUp.B.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.R.Otput[i + 1] = W3_LvUpMiredUp.R.Otput[i] +
        (((W3_LvUpMiredUp.R.Input[i + 1] - W3_LvUpMiredUp.R.Input[i]) *
              W3_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.G.Otput[i + 1] = W3_LvUpMiredUp.G.Otput[i] +
        (((W3_LvUpMiredUp.G.Input[i + 1] - W3_LvUpMiredUp.G.Input[i]) *
              W3_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.B.Otput[i + 1] = W3_LvUpMiredUp.B.Otput[i] +
        (((W3_LvUpMiredUp.B.Input[i + 1] - W3_LvUpMiredUp.B.Input[i]) *
              W3_LvUpMiredUp.B.Slope[i] + 64) >> 7);

    W1.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.R.Otput[i + 1], W1_LvLoMiredUp.R.Otput[i + 1],
        W1_LvUpMiredLo.R.Otput[i + 1], W1_LvUpMiredUp.R.Otput[i + 1]);
    W1.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.G.Otput[i + 1], W1_LvLoMiredUp.G.Otput[i + 1],
        W1_LvUpMiredLo.G.Otput[i + 1], W1_LvUpMiredUp.G.Otput[i + 1]);
    W1.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.B.Otput[i + 1], W1_LvLoMiredUp.B.Otput[i + 1],
        W1_LvUpMiredLo.B.Otput[i + 1], W1_LvUpMiredUp.B.Otput[i + 1]);
    W2.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.R.Otput[i + 1], W2_LvLoMiredUp.R.Otput[i + 1],
        W2_LvUpMiredLo.R.Otput[i + 1], W2_LvUpMiredUp.R.Otput[i + 1]);
    W2.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.G.Otput[i + 1], W2_LvLoMiredUp.G.Otput[i + 1],
        W2_LvUpMiredLo.G.Otput[i + 1], W2_LvUpMiredUp.G.Otput[i + 1]);
    W2.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.B.Otput[i + 1], W2_LvLoMiredUp.B.Otput[i + 1],
        W2_LvUpMiredLo.B.Otput[i + 1], W2_LvUpMiredUp.B.Otput[i + 1]);
    W3.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.R.Otput[i + 1], W3_LvLoMiredUp.R.Otput[i + 1],
        W3_LvUpMiredLo.R.Otput[i + 1], W3_LvUpMiredUp.R.Otput[i + 1]);
    W3.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.G.Otput[i + 1], W3_LvLoMiredUp.G.Otput[i + 1],
        W3_LvUpMiredLo.G.Otput[i + 1], W3_LvUpMiredUp.G.Otput[i + 1]);
    W3.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.B.Otput[i + 1], W3_LvLoMiredUp.B.Otput[i + 1],
        W3_LvUpMiredLo.B.Otput[i + 1], W3_LvUpMiredUp.B.Otput[i + 1]);
  }

  // Get W1/W2/W3 R/G/B Slope[i] i=0~5
  // -------------------------------------------------------------------------------------------------------
  // We have    : Otput[i+1] = Otput[i] + (Input[i+1] - Input[i])*Slope[i]/128
  // This means : Slope[i] = (Otput[i+1] - Otput[i])*128/(Input[i+1] - Input[i])
  // -------------------------------------------------------------------------------------------------------
  for (i = 0; i < 6; i++) {
    if (W1.R.Input[i + 1] == W1.R.Input[i]) {  // to avoid divide zero
      W1.R.Slope[i] = 128;
    } else if (W1.R.Otput[i + 1] == W1.R.Otput[i]) {
      W1.R.Slope[i] = 0;
    } else {  // ((W1.R.Input[i+1] - W1.R.Input[i])>>1) for rounding
      W1.R.Slope[i] = (((W1.R.Otput[i + 1] - W1.R.Otput[i]) << 7) +
                       ((W1.R.Input[i + 1] - W1.R.Input[i]) >> 1)) /
                      (W1.R.Input[i + 1] - W1.R.Input[i]);
    }

    if (W1.G.Input[i + 1] == W1.G.Input[i]) {  // to avoid divide zero
      W1.G.Slope[i] = 128;
    } else if (W1.G.Otput[i + 1] == W1.G.Otput[i]) {
      W1.G.Slope[i] = 0;
    } else {  // ((W1.G.Input[i+1] - W1.G.Input[i])>>1) for rounding
      W1.G.Slope[i] = (((W1.G.Otput[i + 1] - W1.G.Otput[i]) << 7) +
                       ((W1.G.Input[i + 1] - W1.G.Input[i]) >> 1)) /
                      (W1.G.Input[i + 1] - W1.G.Input[i]);
    }

    if (W1.B.Input[i + 1] == W1.B.Input[i]) {  // to avoid divide zero
      W1.B.Slope[i] = 128;
    } else if (W1.B.Otput[i + 1] == W1.B.Otput[i]) {
      W1.B.Slope[i] = 0;
    } else {  // ((W1.B.Input[i+1] - W1.B.Input[i])>>1) for rounding
      W1.B.Slope[i] = (((W1.B.Otput[i + 1] - W1.B.Otput[i]) << 7) +
                       ((W1.B.Input[i + 1] - W1.B.Input[i]) >> 1)) /
                      (W1.B.Input[i + 1] - W1.B.Input[i]);
    }

    if (W2.R.Input[i + 1] == W2.R.Input[i]) {  // to avoid divide zero
      W2.R.Slope[i] = 128;
    } else if (W2.R.Otput[i + 1] == W2.R.Otput[i]) {
      W2.R.Slope[i] = 0;
    } else {  // ((W2.R.Input[i+1] - W2.R.Input[i])>>1) for rounding
      W2.R.Slope[i] = (((W2.R.Otput[i + 1] - W2.R.Otput[i]) << 7) +
                       ((W2.R.Input[i + 1] - W2.R.Input[i]) >> 1)) /
                      (W2.R.Input[i + 1] - W2.R.Input[i]);
    }

    if (W2.G.Input[i + 1] == W2.G.Input[i]) {  // to avoid divide zero
      W2.G.Slope[i] = 128;
    } else if (W2.G.Otput[i + 1] == W2.G.Otput[i]) {
      W2.G.Slope[i] = 0;
    } else {  // ((W2.G.Input[i+1] - W2.G.Input[i])>>1) for rounding
      W2.G.Slope[i] = (((W2.G.Otput[i + 1] - W2.G.Otput[i]) << 7) +
                       ((W2.G.Input[i + 1] - W2.G.Input[i]) >> 1)) /
                      (W2.G.Input[i + 1] - W2.G.Input[i]);
    }

    if (W2.B.Input[i + 1] == W2.B.Input[i]) {  // to avoid divide zero
      W2.B.Slope[i] = 128;
    } else if (W2.B.Otput[i + 1] == W2.B.Otput[i]) {
      W2.B.Slope[i] = 0;
    } else {  // ((W2.B.Input[i+1] - W2.B.Input[i])>>1) for rounding
      W2.B.Slope[i] = (((W2.B.Otput[i + 1] - W2.B.Otput[i]) << 7) +
                       ((W2.B.Input[i + 1] - W2.B.Input[i]) >> 1)) /
                      (W2.B.Input[i + 1] - W2.B.Input[i]);
    }

    if (W3.R.Input[i + 1] == W3.R.Input[i]) {  // to avoid divide zero
      W3.R.Slope[i] = 128;
    } else if (W3.R.Otput[i + 1] == W3.R.Otput[i]) {
      W3.R.Slope[i] = 0;
    } else {  // ((W3.R.Input[i+1] - W3.R.Input[i])>>1) for rounding
      W3.R.Slope[i] = (((W3.R.Otput[i + 1] - W3.R.Otput[i]) << 7) +
                       ((W3.R.Input[i + 1] - W3.R.Input[i]) >> 1)) /
                      (W3.R.Input[i + 1] - W3.R.Input[i]);
    }

    if (W3.G.Input[i + 1] == W3.G.Input[i]) {  // to avoid divide zero
      W3.G.Slope[i] = 128;
    } else if (W3.G.Otput[i + 1] == W3.G.Otput[i]) {
      W3.G.Slope[i] = 0;
    } else {  // ((W3.G.Input[i+1] - W3.G.Input[i])>>1) for rounding
      W3.G.Slope[i] = (((W3.G.Otput[i + 1] - W3.G.Otput[i]) << 7) +
                       ((W3.G.Input[i + 1] - W3.G.Input[i]) >> 1)) /
                      (W3.G.Input[i + 1] - W3.G.Input[i]);
    }
    if (W3.B.Input[i + 1] == W3.B.Input[i]) {  // to avoid divide zero
      W3.B.Slope[i] = 128;
    } else if (W3.B.Otput[i + 1] == W3.B.Otput[i]) {
      W3.B.Slope[i] = 0;
    } else {  // ((W3.B.Input[i+1] - W3.B.Input[i])>>1) for rounding
      W3.B.Slope[i] = (((W3.B.Otput[i + 1] - W3.B.Otput[i]) << 7) +
                       ((W3.B.Input[i + 1] - W3.B.Input[i]) >> 1)) /
                      (W3.B.Input[i + 1] - W3.B.Input[i]);
    }
    W1.R.Slope[i] = ClipInt32(W1.R.Slope[i], 255, 0);  // clip 0~255
    W1.G.Slope[i] = ClipInt32(W1.G.Slope[i], 255, 0);  // clip 0~255
    W1.B.Slope[i] = ClipInt32(W1.B.Slope[i], 255, 0);  // clip 0~255
    W2.R.Slope[i] = ClipInt32(W2.R.Slope[i], 255, 0);  // clip 0~255
    W2.G.Slope[i] = ClipInt32(W2.G.Slope[i], 255, 0);  // clip 0~255
    W2.B.Slope[i] = ClipInt32(W2.B.Slope[i], 255, 0);  // clip 0~255
    W3.R.Slope[i] = ClipInt32(W3.R.Slope[i], 255, 0);  // clip 0~255
    W3.G.Slope[i] = ClipInt32(W3.G.Slope[i], 255, 0);  // clip 0~255
    W3.B.Slope[i] = ClipInt32(W3.B.Slope[i], 255, 0);  // clip 0~255
  }
  if ((IsCapture == MTRUE) || (IIR_EN == MFALSE)) {
    for (i = 0; i < 7; i++) {
      Final_W1.R.Input[i] = W1.R.Input[i];  // Final W1
      Final_W1.G.Input[i] = W1.G.Input[i];  // Final W1
      Final_W1.B.Input[i] = W1.B.Input[i];  // Final W1
      Final_W2.R.Input[i] = W2.R.Input[i];  // Final W2
      Final_W2.G.Input[i] = W2.G.Input[i];  // Final W2
      Final_W2.B.Input[i] = W2.B.Input[i];  // Final W2
      Final_W3.R.Input[i] = W3.R.Input[i];  // Final W3
      Final_W3.G.Input[i] = W3.G.Input[i];  // Final W3
      Final_W3.B.Input[i] = W3.B.Input[i];  // Final W3
    }
    for (i = 0; i < 6; i++) {
      Final_W1.R.Slope[i] = W1.R.Slope[i];  // Final W1
      Final_W1.G.Slope[i] = W1.G.Slope[i];  // Final W1
      Final_W1.B.Slope[i] = W1.B.Slope[i];  // Final W1
      Final_W2.R.Slope[i] = W2.R.Slope[i];  // Final W2
      Final_W2.G.Slope[i] = W2.G.Slope[i];  // Final W2
      Final_W2.B.Slope[i] = W2.B.Slope[i];  // Final W2
      Final_W3.R.Slope[i] = W3.R.Slope[i];  // Final W3
      Final_W3.G.Slope[i] = W3.G.Slope[i];  // Final W3
      Final_W3.B.Slope[i] = W3.B.Slope[i];  // Final W3
    }
    Final_W1.R.WgtLS = W1.R.WgtLS;  // Final W1
    Final_W1.G.WgtLS = W1.G.WgtLS;  // Final W1
    Final_W1.B.WgtLS = W1.B.WgtLS;  // Final W1
    Final_W2.R.WgtLS = W2.R.WgtLS;  // Final W2
    Final_W2.G.WgtLS = W2.G.WgtLS;  // Final W2
    Final_W2.B.WgtLS = W2.B.WgtLS;  // Final W2
    Final_W3.R.WgtLS = W3.R.WgtLS;  // Final W3
    Final_W3.G.WgtLS = W3.G.WgtLS;  // Final W3
    Final_W3.B.WgtLS = W3.B.WgtLS;  // Final W3

    Final_W1.R.WgtUS = W1.R.WgtUS;  // Final W1
    Final_W1.G.WgtUS = W1.G.WgtUS;  // Final W1
    Final_W1.B.WgtUS = W1.B.WgtUS;  // Final W1
    Final_W2.R.WgtUS = W2.R.WgtUS;  // Final W2
    Final_W2.G.WgtUS = W2.G.WgtUS;  // Final W2
    Final_W2.B.WgtUS = W2.B.WgtUS;  // Final W2
    Final_W3.R.WgtUS = W3.R.WgtUS;  // Final W3
    Final_W3.G.WgtUS = W3.G.WgtUS;  // Final W3
    Final_W3.B.WgtUS = W3.B.WgtUS;  // Final W3

    COLOR_LOG_IF(bSmoothLMCDebug,
                 "[%s()] Don't do IIR! IsCapture = %d, IIR_EN = %d\n",
                 __FUNCTION__, IsCapture, IIR_EN);
  } else {
    for (i = 0; i < 7; i++) {
      Final_W1.R.Input[i] = IIR(Final_W1.R.Input[i], W1.R.Input[i], u4HueStep);
      Final_W1.G.Input[i] = IIR(Final_W1.G.Input[i], W1.G.Input[i], u4LumStep);
      Final_W1.B.Input[i] = IIR(Final_W1.B.Input[i], W1.B.Input[i], u4SatStep);
      Final_W2.R.Input[i] = IIR(Final_W2.R.Input[i], W2.R.Input[i], u4HueStep);
      Final_W2.G.Input[i] = IIR(Final_W2.G.Input[i], W2.G.Input[i], u4LumStep);
      Final_W2.B.Input[i] = IIR(Final_W2.B.Input[i], W2.B.Input[i], u4SatStep);
      Final_W3.R.Input[i] = IIR(Final_W3.R.Input[i], W3.R.Input[i], u4HueStep);
      Final_W3.G.Input[i] = IIR(Final_W3.G.Input[i], W3.G.Input[i], u4LumStep);
      Final_W3.B.Input[i] = IIR(Final_W3.B.Input[i], W3.B.Input[i], u4SatStep);
    }
    for (i = 0; i < 6; i++) {
      Final_W1.R.Slope[i] = IIR(Final_W1.R.Slope[i], W1.R.Slope[i], u4HueStep);
      Final_W1.G.Slope[i] = IIR(Final_W1.G.Slope[i], W1.G.Slope[i], u4LumStep);
      Final_W1.B.Slope[i] = IIR(Final_W1.B.Slope[i], W1.B.Slope[i], u4SatStep);
      Final_W2.R.Slope[i] = IIR(Final_W2.R.Slope[i], W2.R.Slope[i], u4HueStep);
      Final_W2.G.Slope[i] = IIR(Final_W2.G.Slope[i], W2.G.Slope[i], u4LumStep);
      Final_W2.B.Slope[i] = IIR(Final_W2.B.Slope[i], W2.B.Slope[i], u4SatStep);
      Final_W3.R.Slope[i] = IIR(Final_W3.R.Slope[i], W3.R.Slope[i], u4HueStep);
      Final_W3.G.Slope[i] = IIR(Final_W3.G.Slope[i], W3.G.Slope[i], u4LumStep);
      Final_W3.B.Slope[i] = IIR(Final_W3.B.Slope[i], W3.B.Slope[i], u4SatStep);
    }
    Final_W1.R.WgtLS = IIR(Final_W1.R.WgtLS, W1.R.WgtLS, u4HueStep);
    Final_W1.G.WgtLS = IIR(Final_W1.G.WgtLS, W1.G.WgtLS, u4LumStep);
    Final_W1.B.WgtLS = IIR(Final_W1.B.WgtLS, W1.B.WgtLS, u4SatStep);
    Final_W2.R.WgtLS = IIR(Final_W2.R.WgtLS, W2.R.WgtLS, u4HueStep);
    Final_W2.G.WgtLS = IIR(Final_W2.G.WgtLS, W2.G.WgtLS, u4LumStep);
    Final_W2.B.WgtLS = IIR(Final_W2.B.WgtLS, W2.B.WgtLS, u4SatStep);
    Final_W3.R.WgtLS = IIR(Final_W3.R.WgtLS, W3.R.WgtLS, u4HueStep);
    Final_W3.G.WgtLS = IIR(Final_W3.G.WgtLS, W3.G.WgtLS, u4LumStep);
    Final_W3.B.WgtLS = IIR(Final_W3.B.WgtLS, W3.B.WgtLS, u4SatStep);
    Final_W1.R.WgtUS = IIR(Final_W1.R.WgtUS, W1.R.WgtUS, u4HueStep);
    Final_W1.G.WgtUS = IIR(Final_W1.G.WgtUS, W1.G.WgtUS, u4LumStep);
    Final_W1.B.WgtUS = IIR(Final_W1.B.WgtUS, W1.B.WgtUS, u4SatStep);
    Final_W2.R.WgtUS = IIR(Final_W2.R.WgtUS, W2.R.WgtUS, u4HueStep);
    Final_W2.G.WgtUS = IIR(Final_W2.G.WgtUS, W2.G.WgtUS, u4LumStep);
    Final_W2.B.WgtUS = IIR(Final_W2.B.WgtUS, W2.B.WgtUS, u4SatStep);
    Final_W3.R.WgtUS = IIR(Final_W3.R.WgtUS, W3.R.WgtUS, u4HueStep);
    Final_W3.G.WgtUS = IIR(Final_W3.G.WgtUS, W3.G.WgtUS, u4LumStep);
    Final_W3.B.WgtUS = IIR(Final_W3.B.WgtUS, W3.B.WgtUS, u4SatStep);

    COLOR_LOG_IF(bSmoothLMCDebug,
                 "[%s()] Do IIR! IsCapture = %d, IIR_EN = %d, IIR Step = %d\n",
                 __FUNCTION__, IsCapture, IIR_EN, u4LumStep);
  }

  // Write Final TBL to rSmoothCOLOR_TBL
  Write_Final_TBL_DRV(Final_W1, Final_W2, Final_W3, rSmoothCOLOR_TBL);

  if (bSmoothLMCDebug) {
    LMC_DB_LOG_DRV(rSmoothCOLOR_TBL, bSmoothLMCDebug);
  }

  COLOR_LOG_IF(debugDump, "[%s()] Finish!\n", __FUNCTION__);
}

/*
 * This function do FWLMC interpolation for DB format
 * Where input includes SmoothColor parameter, 4 color tbl and calculate result
 * Note: ISP7.0/ISP7.1 LMC is RGB domain but
 * ISP6s and before and ISP7S and after are YUV(YSH) domain
 */
MVOID InterFWLMC_DB(ISP_SMOOTH_COLOR_PARAM_T& rParam,
                    const isp_fwlmc_Param& rTBL_LV_Lo_CT_Lo,
                    const isp_fwlmc_Param& rTBL_LV_Lo_CT_Up,
                    const isp_fwlmc_Param& rTBL_LV_Up_CT_Lo,
                    const isp_fwlmc_Param& rTBL_LV_Up_CT_Up,
                    isp_fwlmc_Param& SmoothFWLMC, MBOOL IIR_EN) {
  COLOR_LOG_IF(debugDump, "[%s()] Start! \n", __FUNCTION__);

  MBOOL LVMiredDumpFWLCM = MFALSE;  // Ture: Dump LMC setting
  // 1: dump, 0: dont dump
  getPropInt("vendor.debug.smooth_color.dump.fwlcm", &LVMiredDumpFWLCM, 0);

  /*--- Initialize Parameter ---*/
  MUINT32 i = 0;
  // True if bIsCapture or bIsInitial
  MBOOL IsCapture = (rParam.bIsCapture | rParam.bIsInitial);
  MUINT32 u4RealMired = rParam.u4RealMired;    // Real Mired CT
  MUINT32 u4UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  MUINT32 u4LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  MINT32 i4RealLV = rParam.i4RealLV;           // Real LV
  MINT32 i4UpperLV = rParam.i4UpperLV;         // Upper LV
  MINT32 i4LowerLV = rParam.i4LowerLV;         // Lower LV
  MUINT32 u4HueStep = rParam.u4HueStep;        // IIR HUE SPEED
  MUINT32 u4SatStep = rParam.u4SatStep;        // IIR SAT SPEED
  MUINT32 u4LumStep = rParam.u4LumStep;        // IIR LUMA SPEED

  // 4 input table, tmp and final W1
  WINDOW W1_LvLoMiredLo = {0};
  WINDOW W1_LvLoMiredUp = {0};
  WINDOW W1_LvUpMiredLo = {0};
  WINDOW W1_LvUpMiredUp = {0};
  WINDOW W1 = {0};
  WINDOW Final_W1 = {0};

  // 4 input table, tmp and final W2
  WINDOW W2_LvLoMiredLo = {0};
  WINDOW W2_LvLoMiredUp = {0};
  WINDOW W2_LvUpMiredLo = {0};
  WINDOW W2_LvUpMiredUp = {0};
  WINDOW W2 = {0};
  WINDOW Final_W2 = {0};

  // 4 input table, tmp and final W3
  WINDOW W3_LvLoMiredLo = {0};
  WINDOW W3_LvLoMiredUp = {0};
  WINDOW W3_LvUpMiredLo = {0};
  WINDOW W3_LvUpMiredUp = {0};
  WINDOW W3 = {0};
  WINDOW Final_W3 = {0};

  // 1. some control register need to force specific value
  SmoothFWLMC.FW_LMC_W1_INK_EN = 0;  // set ink = 0
  SmoothFWLMC.FW_LMC_W2_INK_EN = 0;  // set ink = 0
  SmoothFWLMC.FW_LMC_W3_INK_EN = 0;  // set ink = 0

  // 2. some control register need to align rTBL_LV_Lo_CT_Lo

  SmoothFWLMC.FW_LMC_W1_EN =              // assign w1 en
      rTBL_LV_Lo_CT_Lo.FW_LMC_W1_EN;      // assign w1 en
  SmoothFWLMC.FW_LMC_W1_WGT_EN =          // assign w1 WGT en
      rTBL_LV_Lo_CT_Lo.FW_LMC_W1_WGT_EN;  // assign w1 WGT en
  SmoothFWLMC.FW_LMC_W2_EN =              // assign w2 en
      rTBL_LV_Lo_CT_Lo.FW_LMC_W2_EN;      // assign w2 en
  SmoothFWLMC.FW_LMC_W2_WGT_EN =          // assign w2 WGT en
      rTBL_LV_Lo_CT_Lo.FW_LMC_W2_WGT_EN;  // assign w2 WGT en
  SmoothFWLMC.FW_LMC_W3_EN =              // assign w3 en
      rTBL_LV_Lo_CT_Lo.FW_LMC_W3_EN;      // assign w3 en
  SmoothFWLMC.FW_LMC_W3_WGT_EN =          // assign w3 WGT en
      rTBL_LV_Lo_CT_Lo.FW_LMC_W3_WGT_EN;  // assign w3 WGT en

  /*** Do FWLMC interpolation ***/
  // Read Previous FWLMC TBL from SmoothFWLMC
  Read_FWLMC_TBL_Prv(Final_W1, Final_W2, Final_W3, SmoothFWLMC);

  COLOR_LOG_IF(debugDump, "[%s()] rTBL_LV_Lo_CT_Lo\n", __FUNCTION__);
  // Read Table : LV Lower CT Lower
  Read_FWLMC_TBL_DB(W1_LvLoMiredLo, W2_LvLoMiredLo, W3_LvLoMiredLo,
                    rTBL_LV_Lo_CT_Lo);
  COLOR_LOG_IF(debugDump, "[%s()] rTBL_LV_Lo_CT_Up\n", __FUNCTION__);
  // Read Table : LV Lower CT Upper
  Read_FWLMC_TBL_DB(W1_LvLoMiredUp, W2_LvLoMiredUp, W3_LvLoMiredUp,
                    rTBL_LV_Lo_CT_Up);
  COLOR_LOG_IF(debugDump, "[%s()] rTBL_LV_Up_CT_Lo\n", __FUNCTION__);
  // Read Table : LV Upper CT Lower
  Read_FWLMC_TBL_DB(W1_LvUpMiredLo, W2_LvUpMiredLo, W3_LvUpMiredLo,
                    rTBL_LV_Up_CT_Lo);
  COLOR_LOG_IF(debugDump, "[%s()] rTBL_LV_Up_CT_Up\n", __FUNCTION__);
  // Read Table : LV Upper CT Upper
  Read_FWLMC_TBL_DB(W1_LvUpMiredUp, W2_LvUpMiredUp, W3_LvUpMiredUp,
                    rTBL_LV_Up_CT_Up);

  // W1/W2/W3 R/G/B WgtLS Interpolation
  W1.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.R.WgtLS, W1_LvLoMiredUp.R.WgtLS,
                                W1_LvUpMiredLo.R.WgtLS, W1_LvUpMiredUp.R.WgtLS);
  W1.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.G.WgtLS, W1_LvLoMiredUp.G.WgtLS,
                                W1_LvUpMiredLo.G.WgtLS, W1_LvUpMiredUp.G.WgtLS);
  W1.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.B.WgtLS, W1_LvLoMiredUp.B.WgtLS,
                                W1_LvUpMiredLo.B.WgtLS, W1_LvUpMiredUp.B.WgtLS);
  W2.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.R.WgtLS, W2_LvLoMiredUp.R.WgtLS,
                                W2_LvUpMiredLo.R.WgtLS, W2_LvUpMiredUp.R.WgtLS);
  W2.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.G.WgtLS, W2_LvLoMiredUp.G.WgtLS,
                                W2_LvUpMiredLo.G.WgtLS, W2_LvUpMiredUp.G.WgtLS);
  W2.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.B.WgtLS, W2_LvLoMiredUp.B.WgtLS,
                                W2_LvUpMiredLo.B.WgtLS, W2_LvUpMiredUp.B.WgtLS);
  W3.R.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.R.WgtLS, W3_LvLoMiredUp.R.WgtLS,
                                W3_LvUpMiredLo.R.WgtLS, W3_LvUpMiredUp.R.WgtLS);
  W3.G.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.G.WgtLS, W3_LvLoMiredUp.G.WgtLS,
                                W3_LvUpMiredLo.G.WgtLS, W3_LvUpMiredUp.G.WgtLS);
  W3.B.WgtLS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.B.WgtLS, W3_LvLoMiredUp.B.WgtLS,
                                W3_LvUpMiredLo.B.WgtLS, W3_LvUpMiredUp.B.WgtLS);

  // W1/W2/W3 R/G/B WgtUS Interpolation
  W1.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.R.WgtUS, W1_LvLoMiredUp.R.WgtUS,
                                W1_LvUpMiredLo.R.WgtUS, W1_LvUpMiredUp.R.WgtUS);
  W1.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.G.WgtUS, W1_LvLoMiredUp.G.WgtUS,
                                W1_LvUpMiredLo.G.WgtUS, W1_LvUpMiredUp.G.WgtUS);
  W1.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W1_LvLoMiredLo.B.WgtUS, W1_LvLoMiredUp.B.WgtUS,
                                W1_LvUpMiredLo.B.WgtUS, W1_LvUpMiredUp.B.WgtUS);
  W2.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.R.WgtUS, W2_LvLoMiredUp.R.WgtUS,
                                W2_LvUpMiredLo.R.WgtUS, W2_LvUpMiredUp.R.WgtUS);
  W2.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.G.WgtUS, W2_LvLoMiredUp.G.WgtUS,
                                W2_LvUpMiredLo.G.WgtUS, W2_LvUpMiredUp.G.WgtUS);
  W2.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W2_LvLoMiredLo.B.WgtUS, W2_LvLoMiredUp.B.WgtUS,
                                W2_LvUpMiredLo.B.WgtUS, W2_LvUpMiredUp.B.WgtUS);
  W3.R.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.R.WgtUS, W3_LvLoMiredUp.R.WgtUS,
                                W3_LvUpMiredLo.R.WgtUS, W3_LvUpMiredUp.R.WgtUS);
  W3.G.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.G.WgtUS, W3_LvLoMiredUp.G.WgtUS,
                                W3_LvUpMiredLo.G.WgtUS, W3_LvUpMiredUp.G.WgtUS);
  W3.B.WgtUS = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                u4UpperMired, u4LowerMired,
                                W3_LvLoMiredLo.B.WgtUS, W3_LvLoMiredUp.B.WgtUS,
                                W3_LvUpMiredLo.B.WgtUS, W3_LvUpMiredUp.B.WgtUS);

  // W1/W2/W3 R/G/B Input[i] i=0~6 Interpolation
  for (i = 0; i < 7; i++) {
    W1.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.R.Input[i], W1_LvLoMiredUp.R.Input[i],
        W1_LvUpMiredLo.R.Input[i], W1_LvUpMiredUp.R.Input[i]);
    W1.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.G.Input[i], W1_LvLoMiredUp.G.Input[i],
        W1_LvUpMiredLo.G.Input[i], W1_LvUpMiredUp.G.Input[i]);
    W1.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.B.Input[i], W1_LvLoMiredUp.B.Input[i],
        W1_LvUpMiredLo.B.Input[i], W1_LvUpMiredUp.B.Input[i]);
    W2.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.R.Input[i], W2_LvLoMiredUp.R.Input[i],
        W2_LvUpMiredLo.R.Input[i], W2_LvUpMiredUp.R.Input[i]);
    W2.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.G.Input[i], W2_LvLoMiredUp.G.Input[i],
        W2_LvUpMiredLo.G.Input[i], W2_LvUpMiredUp.G.Input[i]);
    W2.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.B.Input[i], W2_LvLoMiredUp.B.Input[i],
        W2_LvUpMiredLo.B.Input[i], W2_LvUpMiredUp.B.Input[i]);
    W3.R.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.R.Input[i], W3_LvLoMiredUp.R.Input[i],
        W3_LvUpMiredLo.R.Input[i], W3_LvUpMiredUp.R.Input[i]);
    W3.G.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.G.Input[i], W3_LvLoMiredUp.G.Input[i],
        W3_LvUpMiredLo.G.Input[i], W3_LvUpMiredUp.G.Input[i]);
    W3.B.Input[i] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.B.Input[i], W3_LvLoMiredUp.B.Input[i],
        W3_LvUpMiredLo.B.Input[i], W3_LvUpMiredUp.B.Input[i]);
  }

  // fix start & end point
  Fix_Start_End_Point(W1_LvLoMiredLo, W2_LvLoMiredLo, W3_LvLoMiredLo,
                      W1_LvLoMiredUp, W2_LvLoMiredUp, W3_LvLoMiredUp,
                      W1_LvUpMiredLo, W2_LvUpMiredLo, W3_LvUpMiredLo,
           W1_LvUpMiredUp, W2_LvUpMiredUp, W3_LvUpMiredUp, W1, W2, W3);

  // Get W1/W2/W3 R/G/B Otput[i] i=1~5
  for (i = 0; i < 5; i++) {
    // get 4 Otput[i] i=1~5 from Otput[i+1] = Otput[i] +
    // (Input[i+1]-Input[i])*Slope[i]/128, then interpolate unique Otput[i]
    // i=1~5
    W1_LvLoMiredLo.R.Otput[i + 1] = W1_LvLoMiredLo.R.Otput[i] +
        (((W1_LvLoMiredLo.R.Input[i + 1] - W1_LvLoMiredLo.R.Input[i]) *
              W1_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W1_LvLoMiredLo.G.Otput[i + 1] = W1_LvLoMiredLo.G.Otput[i] +
        (((W1_LvLoMiredLo.G.Input[i + 1] - W1_LvLoMiredLo.G.Input[i]) *
              W1_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W1_LvLoMiredLo.B.Otput[i + 1] = W1_LvLoMiredLo.B.Otput[i] +
        (((W1_LvLoMiredLo.B.Input[i + 1] - W1_LvLoMiredLo.B.Input[i]) *
              W1_LvLoMiredLo.B.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.R.Otput[i + 1] = W2_LvLoMiredLo.R.Otput[i] +
        (((W2_LvLoMiredLo.R.Input[i + 1] - W2_LvLoMiredLo.R.Input[i]) *
              W2_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.G.Otput[i + 1] = W2_LvLoMiredLo.G.Otput[i] +
        (((W2_LvLoMiredLo.G.Input[i + 1] - W2_LvLoMiredLo.G.Input[i]) *
              W2_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W2_LvLoMiredLo.B.Otput[i + 1] = W2_LvLoMiredLo.B.Otput[i] +
        (((W2_LvLoMiredLo.B.Input[i + 1] - W2_LvLoMiredLo.B.Input[i]) *
              W2_LvLoMiredLo.B.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.R.Otput[i + 1] = W3_LvLoMiredLo.R.Otput[i] +
        (((W3_LvLoMiredLo.R.Input[i + 1] - W3_LvLoMiredLo.R.Input[i]) *
              W3_LvLoMiredLo.R.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.G.Otput[i + 1] = W3_LvLoMiredLo.G.Otput[i] +
        (((W3_LvLoMiredLo.G.Input[i + 1] - W3_LvLoMiredLo.G.Input[i]) *
              W3_LvLoMiredLo.G.Slope[i] + 64) >> 7);
    W3_LvLoMiredLo.B.Otput[i + 1] = W3_LvLoMiredLo.B.Otput[i] +
        (((W3_LvLoMiredLo.B.Input[i + 1] - W3_LvLoMiredLo.B.Input[i]) *
              W3_LvLoMiredLo.B.Slope[i] + 64) >> 7);

    W1_LvLoMiredUp.R.Otput[i + 1] = W1_LvLoMiredUp.R.Otput[i] +
        (((W1_LvLoMiredUp.R.Input[i + 1] - W1_LvLoMiredUp.R.Input[i]) *
              W1_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W1_LvLoMiredUp.G.Otput[i + 1] = W1_LvLoMiredUp.G.Otput[i] +
        (((W1_LvLoMiredUp.G.Input[i + 1] - W1_LvLoMiredUp.G.Input[i]) *
              W1_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W1_LvLoMiredUp.B.Otput[i + 1] = W1_LvLoMiredUp.B.Otput[i] +
        (((W1_LvLoMiredUp.B.Input[i + 1] - W1_LvLoMiredUp.B.Input[i]) *
              W1_LvLoMiredUp.B.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.R.Otput[i + 1] = W2_LvLoMiredUp.R.Otput[i] +
        (((W2_LvLoMiredUp.R.Input[i + 1] - W2_LvLoMiredUp.R.Input[i]) *
              W2_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.G.Otput[i + 1] = W2_LvLoMiredUp.G.Otput[i] +
        (((W2_LvLoMiredUp.G.Input[i + 1] - W2_LvLoMiredUp.G.Input[i]) *
              W2_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W2_LvLoMiredUp.B.Otput[i + 1] = W2_LvLoMiredUp.B.Otput[i] +
        (((W2_LvLoMiredUp.B.Input[i + 1] - W2_LvLoMiredUp.B.Input[i]) *
              W2_LvLoMiredUp.B.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.R.Otput[i + 1] = W3_LvLoMiredUp.R.Otput[i] +
        (((W3_LvLoMiredUp.R.Input[i + 1] - W3_LvLoMiredUp.R.Input[i]) *
              W3_LvLoMiredUp.R.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.G.Otput[i + 1] = W3_LvLoMiredUp.G.Otput[i] +
        (((W3_LvLoMiredUp.G.Input[i + 1] - W3_LvLoMiredUp.G.Input[i]) *
              W3_LvLoMiredUp.G.Slope[i] + 64) >> 7);
    W3_LvLoMiredUp.B.Otput[i + 1] = W3_LvLoMiredUp.B.Otput[i] +
        (((W3_LvLoMiredUp.B.Input[i + 1] - W3_LvLoMiredUp.B.Input[i]) *
              W3_LvLoMiredUp.B.Slope[i] + 64) >> 7);

    W1_LvUpMiredLo.R.Otput[i + 1] = W1_LvUpMiredLo.R.Otput[i] +
        (((W1_LvUpMiredLo.R.Input[i + 1] - W1_LvUpMiredLo.R.Input[i]) *
              W1_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W1_LvUpMiredLo.G.Otput[i + 1] = W1_LvUpMiredLo.G.Otput[i] +
        (((W1_LvUpMiredLo.G.Input[i + 1] - W1_LvUpMiredLo.G.Input[i]) *
              W1_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W1_LvUpMiredLo.B.Otput[i + 1] = W1_LvUpMiredLo.B.Otput[i] +
        (((W1_LvUpMiredLo.B.Input[i + 1] - W1_LvUpMiredLo.B.Input[i]) *
              W1_LvUpMiredLo.B.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.R.Otput[i + 1] = W2_LvUpMiredLo.R.Otput[i] +
        (((W2_LvUpMiredLo.R.Input[i + 1] - W2_LvUpMiredLo.R.Input[i]) *
              W2_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.G.Otput[i + 1] = W2_LvUpMiredLo.G.Otput[i] +
        (((W2_LvUpMiredLo.G.Input[i + 1] - W2_LvUpMiredLo.G.Input[i]) *
              W2_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W2_LvUpMiredLo.B.Otput[i + 1] = W2_LvUpMiredLo.B.Otput[i] +
        (((W2_LvUpMiredLo.B.Input[i + 1] - W2_LvUpMiredLo.B.Input[i]) *
              W2_LvUpMiredLo.B.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.R.Otput[i + 1] = W3_LvUpMiredLo.R.Otput[i] +
        (((W3_LvUpMiredLo.R.Input[i + 1] - W3_LvUpMiredLo.R.Input[i]) *
              W3_LvUpMiredLo.R.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.G.Otput[i + 1] = W3_LvUpMiredLo.G.Otput[i] +
        (((W3_LvUpMiredLo.G.Input[i + 1] - W3_LvUpMiredLo.G.Input[i]) *
              W3_LvUpMiredLo.G.Slope[i] + 64) >> 7);
    W3_LvUpMiredLo.B.Otput[i + 1] = W3_LvUpMiredLo.B.Otput[i] +
        (((W3_LvUpMiredLo.B.Input[i + 1] - W3_LvUpMiredLo.B.Input[i]) *
              W3_LvUpMiredLo.B.Slope[i] + 64) >> 7);

    W1_LvUpMiredUp.R.Otput[i + 1] = W1_LvUpMiredUp.R.Otput[i] +
        (((W1_LvUpMiredUp.R.Input[i + 1] - W1_LvUpMiredUp.R.Input[i]) *
              W1_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W1_LvUpMiredUp.G.Otput[i + 1] = W1_LvUpMiredUp.G.Otput[i] +
        (((W1_LvUpMiredUp.G.Input[i + 1] - W1_LvUpMiredUp.G.Input[i]) *
              W1_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W1_LvUpMiredUp.B.Otput[i + 1] = W1_LvUpMiredUp.B.Otput[i] +
        (((W1_LvUpMiredUp.B.Input[i + 1] - W1_LvUpMiredUp.B.Input[i]) *
              W1_LvUpMiredUp.B.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.R.Otput[i + 1] = W2_LvUpMiredUp.R.Otput[i] +
        (((W2_LvUpMiredUp.R.Input[i + 1] - W2_LvUpMiredUp.R.Input[i]) *
              W2_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.G.Otput[i + 1] = W2_LvUpMiredUp.G.Otput[i] +
        (((W2_LvUpMiredUp.G.Input[i + 1] - W2_LvUpMiredUp.G.Input[i]) *
              W2_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W2_LvUpMiredUp.B.Otput[i + 1] = W2_LvUpMiredUp.B.Otput[i] +
        (((W2_LvUpMiredUp.B.Input[i + 1] - W2_LvUpMiredUp.B.Input[i]) *
              W2_LvUpMiredUp.B.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.R.Otput[i + 1] = W3_LvUpMiredUp.R.Otput[i] +
        (((W3_LvUpMiredUp.R.Input[i + 1] - W3_LvUpMiredUp.R.Input[i]) *
              W3_LvUpMiredUp.R.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.G.Otput[i + 1] = W3_LvUpMiredUp.G.Otput[i] +
        (((W3_LvUpMiredUp.G.Input[i + 1] - W3_LvUpMiredUp.G.Input[i]) *
              W3_LvUpMiredUp.G.Slope[i] + 64) >> 7);
    W3_LvUpMiredUp.B.Otput[i + 1] = W3_LvUpMiredUp.B.Otput[i] +
        (((W3_LvUpMiredUp.B.Input[i + 1] - W3_LvUpMiredUp.B.Input[i]) *
              W3_LvUpMiredUp.B.Slope[i] + 64) >> 7);

    W1.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.R.Otput[i + 1], W1_LvLoMiredUp.R.Otput[i + 1],
        W1_LvUpMiredLo.R.Otput[i + 1], W1_LvUpMiredUp.R.Otput[i + 1]);
    W1.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.G.Otput[i + 1], W1_LvLoMiredUp.G.Otput[i + 1],
        W1_LvUpMiredLo.G.Otput[i + 1], W1_LvUpMiredUp.G.Otput[i + 1]);
    W1.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W1_LvLoMiredLo.B.Otput[i + 1], W1_LvLoMiredUp.B.Otput[i + 1],
        W1_LvUpMiredLo.B.Otput[i + 1], W1_LvUpMiredUp.B.Otput[i + 1]);
    W2.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.R.Otput[i + 1], W2_LvLoMiredUp.R.Otput[i + 1],
        W2_LvUpMiredLo.R.Otput[i + 1], W2_LvUpMiredUp.R.Otput[i + 1]);
    W2.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.G.Otput[i + 1], W2_LvLoMiredUp.G.Otput[i + 1],
        W2_LvUpMiredLo.G.Otput[i + 1], W2_LvUpMiredUp.G.Otput[i + 1]);
    W2.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W2_LvLoMiredLo.B.Otput[i + 1], W2_LvLoMiredUp.B.Otput[i + 1],
        W2_LvUpMiredLo.B.Otput[i + 1], W2_LvUpMiredUp.B.Otput[i + 1]);
    W3.R.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.R.Otput[i + 1], W3_LvLoMiredUp.R.Otput[i + 1],
        W3_LvUpMiredLo.R.Otput[i + 1], W3_LvUpMiredUp.R.Otput[i + 1]);
    W3.G.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.G.Otput[i + 1], W3_LvLoMiredUp.G.Otput[i + 1],
        W3_LvUpMiredLo.G.Otput[i + 1], W3_LvUpMiredUp.G.Otput[i + 1]);
    W3.B.Otput[i + 1] = InterParam_Color(
        i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired, u4LowerMired,
        W3_LvLoMiredLo.B.Otput[i + 1], W3_LvLoMiredUp.B.Otput[i + 1],
        W3_LvUpMiredLo.B.Otput[i + 1], W3_LvUpMiredUp.B.Otput[i + 1]);
  }

  // Get W1/W2/W3 R/G/B Slope[i] i=0~5
  // -------------------------------------------------------------------------------------------------------
  // We have    : Otput[i+1] = Otput[i] + (Input[i+1] - Input[i])*Slope[i]/128
  // This means : Slope[i] = (Otput[i+1] - Otput[i])*128/(Input[i+1] - Input[i])
  // -------------------------------------------------------------------------------------------------------
  for (i = 0; i < 6; i++) {
    if (W1.R.Input[i + 1] == W1.R.Input[i]) {  // to avoid divide zero
      W1.R.Slope[i] = 128;
    } else if (W1.R.Otput[i + 1] == W1.R.Otput[i]) {
      W1.R.Slope[i] = 0;
    } else {  // ((W1.R.Input[i+1] - W1.R.Input[i])>>1) for rounding
      W1.R.Slope[i] = (((W1.R.Otput[i + 1] - W1.R.Otput[i]) << 7) +
                       ((W1.R.Input[i + 1] - W1.R.Input[i]) >> 1)) /
                      (W1.R.Input[i + 1] - W1.R.Input[i]);}

    if (W1.G.Input[i + 1] == W1.G.Input[i]) {  // to avoid divide zero
      W1.G.Slope[i] = 128;
    } else if (W1.G.Otput[i + 1] == W1.G.Otput[i]) {
      W1.G.Slope[i] = 0;
    } else {  // ((W1.G.Input[i+1] - W1.G.Input[i])>>1) for rounding
      W1.G.Slope[i] = (((W1.G.Otput[i + 1] - W1.G.Otput[i]) << 7) +
                       ((W1.G.Input[i + 1] - W1.G.Input[i]) >> 1)) /
                      (W1.G.Input[i + 1] - W1.G.Input[i]);}

    if (W1.B.Input[i + 1] == W1.B.Input[i]) {  // to avoid divide zero
      W1.B.Slope[i] = 128;
    } else if (W1.B.Otput[i + 1] == W1.B.Otput[i]) {
      W1.B.Slope[i] = 0;
    } else {  // ((W1.B.Input[i+1] - W1.B.Input[i])>>1) for rounding
      W1.B.Slope[i] = (((W1.B.Otput[i + 1] - W1.B.Otput[i]) << 7) +
                       ((W1.B.Input[i + 1] - W1.B.Input[i]) >> 1)) /
                      (W1.B.Input[i + 1] - W1.B.Input[i]);
    }

    if (W2.R.Input[i + 1] == W2.R.Input[i]) {  // to avoid divide zero
      W2.R.Slope[i] = 128;
    } else if (W2.R.Otput[i + 1] == W2.R.Otput[i]) {
      W2.R.Slope[i] = 0;
    } else {  // ((W2.R.Input[i+1] - W2.R.Input[i])>>1) for rounding
      W2.R.Slope[i] = (((W2.R.Otput[i + 1] - W2.R.Otput[i]) << 7) +
                       ((W2.R.Input[i + 1] - W2.R.Input[i]) >> 1)) /
                      (W2.R.Input[i + 1] - W2.R.Input[i]);
    }

    if (W2.G.Input[i + 1] == W2.G.Input[i]) {  // to avoid divide zero
      W2.G.Slope[i] = 128;
    } else if (W2.G.Otput[i + 1] == W2.G.Otput[i]) {
      W2.G.Slope[i] = 0;
    } else {  // ((W2.G.Input[i+1] - W2.G.Input[i])>>1) for rounding
      W2.G.Slope[i] = (((W2.G.Otput[i + 1] - W2.G.Otput[i]) << 7) +
                       ((W2.G.Input[i + 1] - W2.G.Input[i]) >> 1)) /
                      (W2.G.Input[i + 1] - W2.G.Input[i]);
    }

    if (W2.B.Input[i + 1] == W2.B.Input[i]) {  // to avoid divide zero
      W2.B.Slope[i] = 128;
    } else if (W2.B.Otput[i + 1] == W2.B.Otput[i]) {
      W2.B.Slope[i] = 0;
    } else {  // ((W2.B.Input[i+1] - W2.B.Input[i])>>1) for rounding
      W2.B.Slope[i] = (((W2.B.Otput[i + 1] - W2.B.Otput[i]) << 7) +
                       ((W2.B.Input[i + 1] - W2.B.Input[i]) >> 1)) /
                      (W2.B.Input[i + 1] - W2.B.Input[i]);
    }

    if (W3.R.Input[i + 1] == W3.R.Input[i]) {  // to avoid divide zero
      W3.R.Slope[i] = 128;
    } else if (W3.R.Otput[i + 1] == W3.R.Otput[i]) {
      W3.R.Slope[i] = 0;
    } else {  // ((W3.R.Input[i+1] - W3.R.Input[i])>>1) for rounding
      W3.R.Slope[i] = (((W3.R.Otput[i + 1] - W3.R.Otput[i]) << 7) +
                       ((W3.R.Input[i + 1] - W3.R.Input[i]) >> 1)) /
                      (W3.R.Input[i + 1] - W3.R.Input[i]);
    }

    if (W3.G.Input[i + 1] == W3.G.Input[i]) {  // to avoid divide zero
      W3.G.Slope[i] = 128;
    } else if (W3.G.Otput[i + 1] == W3.G.Otput[i]) {
      W3.G.Slope[i] = 0;
    } else {  // ((W3.G.Input[i+1] - W3.G.Input[i])>>1) for rounding
      W3.G.Slope[i] = (((W3.G.Otput[i + 1] - W3.G.Otput[i]) << 7) +
                       ((W3.G.Input[i + 1] - W3.G.Input[i]) >> 1)) /
                      (W3.G.Input[i + 1] - W3.G.Input[i]);
    }
    if (W3.B.Input[i + 1] == W3.B.Input[i]) {  // to avoid divide zero
      W3.B.Slope[i] = 128;
    } else if (W3.B.Otput[i + 1] == W3.B.Otput[i]) {
      W3.B.Slope[i] = 0;
    } else {  // ((W3.B.Input[i+1] - W3.B.Input[i])>>1) for rounding
      W3.B.Slope[i] = (((W3.B.Otput[i + 1] - W3.B.Otput[i]) << 7) +
                       ((W3.B.Input[i + 1] - W3.B.Input[i]) >> 1)) /
                      (W3.B.Input[i + 1] - W3.B.Input[i]);
    }
    W1.R.Slope[i] = ClipInt32(W1.R.Slope[i], 255, 0);  // clip 0~255
    W1.G.Slope[i] = ClipInt32(W1.G.Slope[i], 255, 0);  // clip 0~255
    W1.B.Slope[i] = ClipInt32(W1.B.Slope[i], 255, 0);  // clip 0~255
    W2.R.Slope[i] = ClipInt32(W2.R.Slope[i], 255, 0);  // clip 0~255
    W2.G.Slope[i] = ClipInt32(W2.G.Slope[i], 255, 0);  // clip 0~255
    W2.B.Slope[i] = ClipInt32(W2.B.Slope[i], 255, 0);  // clip 0~255
    W3.R.Slope[i] = ClipInt32(W3.R.Slope[i], 255, 0);  // clip 0~255
    W3.G.Slope[i] = ClipInt32(W3.G.Slope[i], 255, 0);  // clip 0~255
    W3.B.Slope[i] = ClipInt32(W3.B.Slope[i], 255, 0);  // clip 0~255
  }
  if ((IsCapture == MTRUE) || (IIR_EN == MFALSE)) {
    for (i = 0; i < 7; i++) {
      Final_W1.R.Input[i] = W1.R.Input[i];  // Final W1
      Final_W1.G.Input[i] = W1.G.Input[i];  // Final W1
      Final_W1.B.Input[i] = W1.B.Input[i];  // Final W1
      Final_W2.R.Input[i] = W2.R.Input[i];  // Final W2
      Final_W2.G.Input[i] = W2.G.Input[i];  // Final W2
      Final_W2.B.Input[i] = W2.B.Input[i];  // Final W2
      Final_W3.R.Input[i] = W3.R.Input[i];  // Final W3
      Final_W3.G.Input[i] = W3.G.Input[i];  // Final W3
      Final_W3.B.Input[i] = W3.B.Input[i];  // Final W3
    }
    for (i = 0; i < 6; i++) {
      Final_W1.R.Slope[i] = W1.R.Slope[i];  // Final W1
      Final_W1.G.Slope[i] = W1.G.Slope[i];  // Final W1
      Final_W1.B.Slope[i] = W1.B.Slope[i];  // Final W1
      Final_W2.R.Slope[i] = W2.R.Slope[i];  // Final W2
      Final_W2.G.Slope[i] = W2.G.Slope[i];  // Final W2
      Final_W2.B.Slope[i] = W2.B.Slope[i];  // Final W2
      Final_W3.R.Slope[i] = W3.R.Slope[i];  // Final W3
      Final_W3.G.Slope[i] = W3.G.Slope[i];  // Final W3
      Final_W3.B.Slope[i] = W3.B.Slope[i];  // Final W3
    }
    Final_W1.R.WgtLS = W1.R.WgtLS;  // Final W1
    Final_W1.G.WgtLS = W1.G.WgtLS;  // Final W1
    Final_W1.B.WgtLS = W1.B.WgtLS;  // Final W1
    Final_W2.R.WgtLS = W2.R.WgtLS;  // Final W2
    Final_W2.G.WgtLS = W2.G.WgtLS;  // Final W2
    Final_W2.B.WgtLS = W2.B.WgtLS;  // Final W2
    Final_W3.R.WgtLS = W3.R.WgtLS;  // Final W3
    Final_W3.G.WgtLS = W3.G.WgtLS;  // Final W3
    Final_W3.B.WgtLS = W3.B.WgtLS;  // Final W3

    Final_W1.R.WgtUS = W1.R.WgtUS;  // Final W1
    Final_W1.G.WgtUS = W1.G.WgtUS;  // Final W1
    Final_W1.B.WgtUS = W1.B.WgtUS;  // Final W1
    Final_W2.R.WgtUS = W2.R.WgtUS;  // Final W2
    Final_W2.G.WgtUS = W2.G.WgtUS;  // Final W2
    Final_W2.B.WgtUS = W2.B.WgtUS;  // Final W2
    Final_W3.R.WgtUS = W3.R.WgtUS;  // Final W3
    Final_W3.G.WgtUS = W3.G.WgtUS;  // Final W3
    Final_W3.B.WgtUS = W3.B.WgtUS;  // Final W3
  } else {
    for (i = 0; i < 7; i++) {
      Final_W1.R.Input[i] = IIR(Final_W1.R.Input[i], W1.R.Input[i], u4HueStep);
      Final_W1.G.Input[i] = IIR(Final_W1.G.Input[i], W1.G.Input[i], u4LumStep);
      Final_W1.B.Input[i] = IIR(Final_W1.B.Input[i], W1.B.Input[i], u4SatStep);
      Final_W2.R.Input[i] = IIR(Final_W2.R.Input[i], W2.R.Input[i], u4HueStep);
      Final_W2.G.Input[i] = IIR(Final_W2.G.Input[i], W2.G.Input[i], u4LumStep);
      Final_W2.B.Input[i] = IIR(Final_W2.B.Input[i], W2.B.Input[i], u4SatStep);
      Final_W3.R.Input[i] = IIR(Final_W3.R.Input[i], W3.R.Input[i], u4HueStep);
      Final_W3.G.Input[i] = IIR(Final_W3.G.Input[i], W3.G.Input[i], u4LumStep);
      Final_W3.B.Input[i] = IIR(Final_W3.B.Input[i], W3.B.Input[i], u4SatStep);
    }
    for (i = 0; i < 6; i++) {
      Final_W1.R.Slope[i] = IIR(Final_W1.R.Slope[i], W1.R.Slope[i], u4HueStep);
      Final_W1.G.Slope[i] = IIR(Final_W1.G.Slope[i], W1.G.Slope[i], u4LumStep);
      Final_W1.B.Slope[i] = IIR(Final_W1.B.Slope[i], W1.B.Slope[i], u4SatStep);
      Final_W2.R.Slope[i] = IIR(Final_W2.R.Slope[i], W2.R.Slope[i], u4HueStep);
      Final_W2.G.Slope[i] = IIR(Final_W2.G.Slope[i], W2.G.Slope[i], u4LumStep);
      Final_W2.B.Slope[i] = IIR(Final_W2.B.Slope[i], W2.B.Slope[i], u4SatStep);
      Final_W3.R.Slope[i] = IIR(Final_W3.R.Slope[i], W3.R.Slope[i], u4HueStep);
      Final_W3.G.Slope[i] = IIR(Final_W3.G.Slope[i], W3.G.Slope[i], u4LumStep);
      Final_W3.B.Slope[i] = IIR(Final_W3.B.Slope[i], W3.B.Slope[i], u4SatStep);
    }
    Final_W1.R.WgtLS = IIR(Final_W1.R.WgtLS, W1.R.WgtLS, u4HueStep);
    Final_W1.G.WgtLS = IIR(Final_W1.G.WgtLS, W1.G.WgtLS, u4LumStep);
    Final_W1.B.WgtLS = IIR(Final_W1.B.WgtLS, W1.B.WgtLS, u4SatStep);
    Final_W2.R.WgtLS = IIR(Final_W2.R.WgtLS, W2.R.WgtLS, u4HueStep);
    Final_W2.G.WgtLS = IIR(Final_W2.G.WgtLS, W2.G.WgtLS, u4LumStep);
    Final_W2.B.WgtLS = IIR(Final_W2.B.WgtLS, W2.B.WgtLS, u4SatStep);
    Final_W3.R.WgtLS = IIR(Final_W3.R.WgtLS, W3.R.WgtLS, u4HueStep);
    Final_W3.G.WgtLS = IIR(Final_W3.G.WgtLS, W3.G.WgtLS, u4LumStep);
    Final_W3.B.WgtLS = IIR(Final_W3.B.WgtLS, W3.B.WgtLS, u4SatStep);
    Final_W1.R.WgtUS = IIR(Final_W1.R.WgtUS, W1.R.WgtUS, u4HueStep);
    Final_W1.G.WgtUS = IIR(Final_W1.G.WgtUS, W1.G.WgtUS, u4LumStep);
    Final_W1.B.WgtUS = IIR(Final_W1.B.WgtUS, W1.B.WgtUS, u4SatStep);
    Final_W2.R.WgtUS = IIR(Final_W2.R.WgtUS, W2.R.WgtUS, u4HueStep);
    Final_W2.G.WgtUS = IIR(Final_W2.G.WgtUS, W2.G.WgtUS, u4LumStep);
    Final_W2.B.WgtUS = IIR(Final_W2.B.WgtUS, W2.B.WgtUS, u4SatStep);
    Final_W3.R.WgtUS = IIR(Final_W3.R.WgtUS, W3.R.WgtUS, u4HueStep);
    Final_W3.G.WgtUS = IIR(Final_W3.G.WgtUS, W3.G.WgtUS, u4LumStep);
    Final_W3.B.WgtUS = IIR(Final_W3.B.WgtUS, W3.B.WgtUS, u4SatStep);
  }

  // Write Final FWLMC TBL to SmoothFWLMC
  Write_Final_FWLMC_TBL(Final_W1, Final_W2, Final_W3, SmoothFWLMC);
  COLOR_LOG_IF(debugDump, "[%s()] Finish! \n", __FUNCTION__);
}

// Assign Final_HUE_GAIN from SmoothFWCOLOR previous
MVOID Read_HG_TBL_Prv(MUINT32 FWCOLOR_H_TBL[5][36],
                      isp_fwcolor_Param& SmoothFWCOLOR) {
  // Gain1
  FWCOLOR_H_TBL[0][0] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_0;
  FWCOLOR_H_TBL[0][1] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_1;
  FWCOLOR_H_TBL[0][2] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_2;
  FWCOLOR_H_TBL[0][3] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_3;
  FWCOLOR_H_TBL[0][4] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_4;
  FWCOLOR_H_TBL[0][5] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_5;
  FWCOLOR_H_TBL[0][6] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_6;
  FWCOLOR_H_TBL[0][7] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_7;
  FWCOLOR_H_TBL[0][8] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_8;
  FWCOLOR_H_TBL[0][9] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_9;
  FWCOLOR_H_TBL[0][10] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_10;
  FWCOLOR_H_TBL[0][11] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_11;
  FWCOLOR_H_TBL[0][12] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_12;
  FWCOLOR_H_TBL[0][13] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_13;
  FWCOLOR_H_TBL[0][14] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_14;
  FWCOLOR_H_TBL[0][15] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_15;
  FWCOLOR_H_TBL[0][16] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_16;
  FWCOLOR_H_TBL[0][17] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_17;
  FWCOLOR_H_TBL[0][18] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_18;
  FWCOLOR_H_TBL[0][19] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_19;
  FWCOLOR_H_TBL[0][20] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_20;
  FWCOLOR_H_TBL[0][21] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_21;
  FWCOLOR_H_TBL[0][22] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_22;
  FWCOLOR_H_TBL[0][23] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_23;
  FWCOLOR_H_TBL[0][24] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_24;
  FWCOLOR_H_TBL[0][25] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_25;
  FWCOLOR_H_TBL[0][26] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_26;
  FWCOLOR_H_TBL[0][27] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_27;
  FWCOLOR_H_TBL[0][28] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_28;
  FWCOLOR_H_TBL[0][29] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_29;
  FWCOLOR_H_TBL[0][30] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_30;
  FWCOLOR_H_TBL[0][31] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_31;
  FWCOLOR_H_TBL[0][32] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_32;
  FWCOLOR_H_TBL[0][33] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_33;
  FWCOLOR_H_TBL[0][34] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_34;
  FWCOLOR_H_TBL[0][35] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_35;

  // Gain2
  FWCOLOR_H_TBL[1][0] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_0;
  FWCOLOR_H_TBL[1][1] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_1;
  FWCOLOR_H_TBL[1][2] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_2;
  FWCOLOR_H_TBL[1][3] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_3;
  FWCOLOR_H_TBL[1][4] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_4;
  FWCOLOR_H_TBL[1][5] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_5;
  FWCOLOR_H_TBL[1][6] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_6;
  FWCOLOR_H_TBL[1][7] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_7;
  FWCOLOR_H_TBL[1][8] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_8;
  FWCOLOR_H_TBL[1][9] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_9;
  FWCOLOR_H_TBL[1][10] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_10;
  FWCOLOR_H_TBL[1][11] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_11;
  FWCOLOR_H_TBL[1][12] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_12;
  FWCOLOR_H_TBL[1][13] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_13;
  FWCOLOR_H_TBL[1][14] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_14;
  FWCOLOR_H_TBL[1][15] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_15;
  FWCOLOR_H_TBL[1][16] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_16;
  FWCOLOR_H_TBL[1][17] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_17;
  FWCOLOR_H_TBL[1][18] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_18;
  FWCOLOR_H_TBL[1][19] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_19;
  FWCOLOR_H_TBL[1][20] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_20;
  FWCOLOR_H_TBL[1][21] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_21;
  FWCOLOR_H_TBL[1][22] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_22;
  FWCOLOR_H_TBL[1][23] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_23;
  FWCOLOR_H_TBL[1][24] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_24;
  FWCOLOR_H_TBL[1][25] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_25;
  FWCOLOR_H_TBL[1][26] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_26;
  FWCOLOR_H_TBL[1][27] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_27;
  FWCOLOR_H_TBL[1][28] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_28;
  FWCOLOR_H_TBL[1][29] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_29;
  FWCOLOR_H_TBL[1][30] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_30;
  FWCOLOR_H_TBL[1][31] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_31;
  FWCOLOR_H_TBL[1][32] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_32;
  FWCOLOR_H_TBL[1][33] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_33;
  FWCOLOR_H_TBL[1][34] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_34;
  FWCOLOR_H_TBL[1][35] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_35;

  // Gain3
  FWCOLOR_H_TBL[2][0] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_0;
  FWCOLOR_H_TBL[2][1] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_1;
  FWCOLOR_H_TBL[2][2] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_2;
  FWCOLOR_H_TBL[2][3] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_3;
  FWCOLOR_H_TBL[2][4] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_4;
  FWCOLOR_H_TBL[2][5] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_5;
  FWCOLOR_H_TBL[2][6] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_6;
  FWCOLOR_H_TBL[2][7] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_7;
  FWCOLOR_H_TBL[2][8] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_8;
  FWCOLOR_H_TBL[2][9] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_9;
  FWCOLOR_H_TBL[2][10] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_10;
  FWCOLOR_H_TBL[2][11] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_11;
  FWCOLOR_H_TBL[2][12] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_12;
  FWCOLOR_H_TBL[2][13] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_13;
  FWCOLOR_H_TBL[2][14] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_14;
  FWCOLOR_H_TBL[2][15] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_15;
  FWCOLOR_H_TBL[2][16] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_16;
  FWCOLOR_H_TBL[2][17] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_17;
  FWCOLOR_H_TBL[2][18] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_18;
  FWCOLOR_H_TBL[2][19] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_19;
  FWCOLOR_H_TBL[2][20] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_20;
  FWCOLOR_H_TBL[2][21] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_21;
  FWCOLOR_H_TBL[2][22] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_22;
  FWCOLOR_H_TBL[2][23] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_23;
  FWCOLOR_H_TBL[2][24] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_24;
  FWCOLOR_H_TBL[2][25] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_25;
  FWCOLOR_H_TBL[2][26] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_26;
  FWCOLOR_H_TBL[2][27] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_27;
  FWCOLOR_H_TBL[2][28] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_28;
  FWCOLOR_H_TBL[2][29] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_29;
  FWCOLOR_H_TBL[2][30] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_30;
  FWCOLOR_H_TBL[2][31] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_31;
  FWCOLOR_H_TBL[2][32] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_32;
  FWCOLOR_H_TBL[2][33] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_33;
  FWCOLOR_H_TBL[2][34] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_34;
  FWCOLOR_H_TBL[2][35] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_35;

  // Gain4
  FWCOLOR_H_TBL[3][0] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_0;
  FWCOLOR_H_TBL[3][1] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_1;
  FWCOLOR_H_TBL[3][2] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_2;
  FWCOLOR_H_TBL[3][3] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_3;
  FWCOLOR_H_TBL[3][4] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_4;
  FWCOLOR_H_TBL[3][5] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_5;
  FWCOLOR_H_TBL[3][6] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_6;
  FWCOLOR_H_TBL[3][7] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_7;
  FWCOLOR_H_TBL[3][8] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_8;
  FWCOLOR_H_TBL[3][9] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_9;
  FWCOLOR_H_TBL[3][10] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_10;
  FWCOLOR_H_TBL[3][11] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_11;
  FWCOLOR_H_TBL[3][12] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_12;
  FWCOLOR_H_TBL[3][13] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_13;
  FWCOLOR_H_TBL[3][14] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_14;
  FWCOLOR_H_TBL[3][15] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_15;
  FWCOLOR_H_TBL[3][16] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_16;
  FWCOLOR_H_TBL[3][17] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_17;
  FWCOLOR_H_TBL[3][18] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_18;
  FWCOLOR_H_TBL[3][19] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_19;
  FWCOLOR_H_TBL[3][20] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_20;
  FWCOLOR_H_TBL[3][21] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_21;
  FWCOLOR_H_TBL[3][22] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_22;
  FWCOLOR_H_TBL[3][23] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_23;
  FWCOLOR_H_TBL[3][24] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_24;
  FWCOLOR_H_TBL[3][25] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_25;
  FWCOLOR_H_TBL[3][26] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_26;
  FWCOLOR_H_TBL[3][27] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_27;
  FWCOLOR_H_TBL[3][28] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_28;
  FWCOLOR_H_TBL[3][29] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_29;
  FWCOLOR_H_TBL[3][30] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_30;
  FWCOLOR_H_TBL[3][31] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_31;
  FWCOLOR_H_TBL[3][32] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_32;
  FWCOLOR_H_TBL[3][33] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_33;
  FWCOLOR_H_TBL[3][34] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_34;
  FWCOLOR_H_TBL[3][35] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_35;

  // Gain5
  FWCOLOR_H_TBL[4][0] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_0;
  FWCOLOR_H_TBL[4][1] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_1;
  FWCOLOR_H_TBL[4][2] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_2;
  FWCOLOR_H_TBL[4][3] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_3;
  FWCOLOR_H_TBL[4][4] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_4;
  FWCOLOR_H_TBL[4][5] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_5;
  FWCOLOR_H_TBL[4][6] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_6;
  FWCOLOR_H_TBL[4][7] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_7;
  FWCOLOR_H_TBL[4][8] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_8;
  FWCOLOR_H_TBL[4][9] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_9;
  FWCOLOR_H_TBL[4][10] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_10;
  FWCOLOR_H_TBL[4][11] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_11;
  FWCOLOR_H_TBL[4][12] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_12;
  FWCOLOR_H_TBL[4][13] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_13;
  FWCOLOR_H_TBL[4][14] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_14;
  FWCOLOR_H_TBL[4][15] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_15;
  FWCOLOR_H_TBL[4][16] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_16;
  FWCOLOR_H_TBL[4][17] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_17;
  FWCOLOR_H_TBL[4][18] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_18;
  FWCOLOR_H_TBL[4][19] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_19;
  FWCOLOR_H_TBL[4][20] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_20;
  FWCOLOR_H_TBL[4][21] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_21;
  FWCOLOR_H_TBL[4][22] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_22;
  FWCOLOR_H_TBL[4][23] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_23;
  FWCOLOR_H_TBL[4][24] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_24;
  FWCOLOR_H_TBL[4][25] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_25;
  FWCOLOR_H_TBL[4][26] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_26;
  FWCOLOR_H_TBL[4][27] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_27;
  FWCOLOR_H_TBL[4][28] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_28;
  FWCOLOR_H_TBL[4][29] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_29;
  FWCOLOR_H_TBL[4][30] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_30;
  FWCOLOR_H_TBL[4][31] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_31;
  FWCOLOR_H_TBL[4][32] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_32;
  FWCOLOR_H_TBL[4][33] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_33;
  FWCOLOR_H_TBL[4][34] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_34;
  FWCOLOR_H_TBL[4][35] = SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_35;
}

// Read 4 FWCOLOR Hue gain table
MVOID Read_HG_TBL_DB(MUINT32 FWCOLOR_H_TBL[5][36],
                     isp_fwcolor_Param const& rTBL_FWCOLOR) {
  FWCOLOR_H_TBL[0][0] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_0;
  FWCOLOR_H_TBL[0][1] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_1;
  FWCOLOR_H_TBL[0][2] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_2;
  FWCOLOR_H_TBL[0][3] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_3;
  FWCOLOR_H_TBL[0][4] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_4;
  FWCOLOR_H_TBL[0][5] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_5;
  FWCOLOR_H_TBL[0][6] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_6;
  FWCOLOR_H_TBL[0][7] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_7;
  FWCOLOR_H_TBL[0][8] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_8;
  FWCOLOR_H_TBL[0][9] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_9;
  FWCOLOR_H_TBL[0][10] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_10;
  FWCOLOR_H_TBL[0][11] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_11;
  FWCOLOR_H_TBL[0][12] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_12;
  FWCOLOR_H_TBL[0][13] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_13;
  FWCOLOR_H_TBL[0][14] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_14;
  FWCOLOR_H_TBL[0][15] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_15;
  FWCOLOR_H_TBL[0][16] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_16;
  FWCOLOR_H_TBL[0][17] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_17;
  FWCOLOR_H_TBL[0][18] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_18;
  FWCOLOR_H_TBL[0][19] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_19;
  FWCOLOR_H_TBL[0][20] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_20;
  FWCOLOR_H_TBL[0][21] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_21;
  FWCOLOR_H_TBL[0][22] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_22;
  FWCOLOR_H_TBL[0][23] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_23;
  FWCOLOR_H_TBL[0][24] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_24;
  FWCOLOR_H_TBL[0][25] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_25;
  FWCOLOR_H_TBL[0][26] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_26;
  FWCOLOR_H_TBL[0][27] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_27;
  FWCOLOR_H_TBL[0][28] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_28;
  FWCOLOR_H_TBL[0][29] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_29;
  FWCOLOR_H_TBL[0][30] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_30;
  FWCOLOR_H_TBL[0][31] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_31;
  FWCOLOR_H_TBL[0][32] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_32;
  FWCOLOR_H_TBL[0][33] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_33;
  FWCOLOR_H_TBL[0][34] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_34;
  FWCOLOR_H_TBL[0][35] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_35;

  FWCOLOR_H_TBL[1][0] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_0;
  FWCOLOR_H_TBL[1][1] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_1;
  FWCOLOR_H_TBL[1][2] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_2;
  FWCOLOR_H_TBL[1][3] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_3;
  FWCOLOR_H_TBL[1][4] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_4;
  FWCOLOR_H_TBL[1][5] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_5;
  FWCOLOR_H_TBL[1][6] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_6;
  FWCOLOR_H_TBL[1][7] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_7;
  FWCOLOR_H_TBL[1][8] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_8;
  FWCOLOR_H_TBL[1][9] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_9;
  FWCOLOR_H_TBL[1][10] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_10;
  FWCOLOR_H_TBL[1][11] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_11;
  FWCOLOR_H_TBL[1][12] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_12;
  FWCOLOR_H_TBL[1][13] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_13;
  FWCOLOR_H_TBL[1][14] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_14;
  FWCOLOR_H_TBL[1][15] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_15;
  FWCOLOR_H_TBL[1][16] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_16;
  FWCOLOR_H_TBL[1][17] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_17;
  FWCOLOR_H_TBL[1][18] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_18;
  FWCOLOR_H_TBL[1][19] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_19;
  FWCOLOR_H_TBL[1][20] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_20;
  FWCOLOR_H_TBL[1][21] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_21;
  FWCOLOR_H_TBL[1][22] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_22;
  FWCOLOR_H_TBL[1][23] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_23;
  FWCOLOR_H_TBL[1][24] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_24;
  FWCOLOR_H_TBL[1][25] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_25;
  FWCOLOR_H_TBL[1][26] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_26;
  FWCOLOR_H_TBL[1][27] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_27;
  FWCOLOR_H_TBL[1][28] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_28;
  FWCOLOR_H_TBL[1][29] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_29;
  FWCOLOR_H_TBL[1][30] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_30;
  FWCOLOR_H_TBL[1][31] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_31;
  FWCOLOR_H_TBL[1][32] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_32;
  FWCOLOR_H_TBL[1][33] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_33;
  FWCOLOR_H_TBL[1][34] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_34;
  FWCOLOR_H_TBL[1][35] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_35;

  FWCOLOR_H_TBL[2][0] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_0;
  FWCOLOR_H_TBL[2][1] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_1;
  FWCOLOR_H_TBL[2][2] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_2;
  FWCOLOR_H_TBL[2][3] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_3;
  FWCOLOR_H_TBL[2][4] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_4;
  FWCOLOR_H_TBL[2][5] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_5;
  FWCOLOR_H_TBL[2][6] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_6;
  FWCOLOR_H_TBL[2][7] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_7;
  FWCOLOR_H_TBL[2][8] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_8;
  FWCOLOR_H_TBL[2][9] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_9;
  FWCOLOR_H_TBL[2][10] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_10;
  FWCOLOR_H_TBL[2][11] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_11;
  FWCOLOR_H_TBL[2][12] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_12;
  FWCOLOR_H_TBL[2][13] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_13;
  FWCOLOR_H_TBL[2][14] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_14;
  FWCOLOR_H_TBL[2][15] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_15;
  FWCOLOR_H_TBL[2][16] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_16;
  FWCOLOR_H_TBL[2][17] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_17;
  FWCOLOR_H_TBL[2][18] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_18;
  FWCOLOR_H_TBL[2][19] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_19;
  FWCOLOR_H_TBL[2][20] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_20;
  FWCOLOR_H_TBL[2][21] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_21;
  FWCOLOR_H_TBL[2][22] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_22;
  FWCOLOR_H_TBL[2][23] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_23;
  FWCOLOR_H_TBL[2][24] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_24;
  FWCOLOR_H_TBL[2][25] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_25;
  FWCOLOR_H_TBL[2][26] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_26;
  FWCOLOR_H_TBL[2][27] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_27;
  FWCOLOR_H_TBL[2][28] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_28;
  FWCOLOR_H_TBL[2][29] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_29;
  FWCOLOR_H_TBL[2][30] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_30;
  FWCOLOR_H_TBL[2][31] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_31;
  FWCOLOR_H_TBL[2][32] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_32;
  FWCOLOR_H_TBL[2][33] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_33;
  FWCOLOR_H_TBL[2][34] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_34;
  FWCOLOR_H_TBL[2][35] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_35;

  FWCOLOR_H_TBL[3][0] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_0;
  FWCOLOR_H_TBL[3][1] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_1;
  FWCOLOR_H_TBL[3][2] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_2;
  FWCOLOR_H_TBL[3][3] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_3;
  FWCOLOR_H_TBL[3][4] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_4;
  FWCOLOR_H_TBL[3][5] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_5;
  FWCOLOR_H_TBL[3][6] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_6;
  FWCOLOR_H_TBL[3][7] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_7;
  FWCOLOR_H_TBL[3][8] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_8;
  FWCOLOR_H_TBL[3][9] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_9;
  FWCOLOR_H_TBL[3][10] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_10;
  FWCOLOR_H_TBL[3][11] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_11;
  FWCOLOR_H_TBL[3][12] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_12;
  FWCOLOR_H_TBL[3][13] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_13;
  FWCOLOR_H_TBL[3][14] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_14;
  FWCOLOR_H_TBL[3][15] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_15;
  FWCOLOR_H_TBL[3][16] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_16;
  FWCOLOR_H_TBL[3][17] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_17;
  FWCOLOR_H_TBL[3][18] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_18;
  FWCOLOR_H_TBL[3][19] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_19;
  FWCOLOR_H_TBL[3][20] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_20;
  FWCOLOR_H_TBL[3][21] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_21;
  FWCOLOR_H_TBL[3][22] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_22;
  FWCOLOR_H_TBL[3][23] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_23;
  FWCOLOR_H_TBL[3][24] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_24;
  FWCOLOR_H_TBL[3][25] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_25;
  FWCOLOR_H_TBL[3][26] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_26;
  FWCOLOR_H_TBL[3][27] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_27;
  FWCOLOR_H_TBL[3][28] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_28;
  FWCOLOR_H_TBL[3][29] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_29;
  FWCOLOR_H_TBL[3][30] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_30;
  FWCOLOR_H_TBL[3][31] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_31;
  FWCOLOR_H_TBL[3][32] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_32;
  FWCOLOR_H_TBL[3][33] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_33;
  FWCOLOR_H_TBL[3][34] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_34;
  FWCOLOR_H_TBL[3][35] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_35;

  FWCOLOR_H_TBL[4][0] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_0;
  FWCOLOR_H_TBL[4][1] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_1;
  FWCOLOR_H_TBL[4][2] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_2;
  FWCOLOR_H_TBL[4][3] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_3;
  FWCOLOR_H_TBL[4][4] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_4;
  FWCOLOR_H_TBL[4][5] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_5;
  FWCOLOR_H_TBL[4][6] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_6;
  FWCOLOR_H_TBL[4][7] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_7;
  FWCOLOR_H_TBL[4][8] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_8;
  FWCOLOR_H_TBL[4][9] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_9;
  FWCOLOR_H_TBL[4][10] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_10;
  FWCOLOR_H_TBL[4][11] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_11;
  FWCOLOR_H_TBL[4][12] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_12;
  FWCOLOR_H_TBL[4][13] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_13;
  FWCOLOR_H_TBL[4][14] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_14;
  FWCOLOR_H_TBL[4][15] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_15;
  FWCOLOR_H_TBL[4][16] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_16;
  FWCOLOR_H_TBL[4][17] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_17;
  FWCOLOR_H_TBL[4][18] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_18;
  FWCOLOR_H_TBL[4][19] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_19;
  FWCOLOR_H_TBL[4][20] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_20;
  FWCOLOR_H_TBL[4][21] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_21;
  FWCOLOR_H_TBL[4][22] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_22;
  FWCOLOR_H_TBL[4][23] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_23;
  FWCOLOR_H_TBL[4][24] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_24;
  FWCOLOR_H_TBL[4][25] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_25;
  FWCOLOR_H_TBL[4][26] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_26;
  FWCOLOR_H_TBL[4][27] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_27;
  FWCOLOR_H_TBL[4][28] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_28;
  FWCOLOR_H_TBL[4][29] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_29;
  FWCOLOR_H_TBL[4][30] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_30;
  FWCOLOR_H_TBL[4][31] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_31;
  FWCOLOR_H_TBL[4][32] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_32;
  FWCOLOR_H_TBL[4][33] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_33;
  FWCOLOR_H_TBL[4][34] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_34;
  FWCOLOR_H_TBL[4][35] = rTBL_FWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_35;
}

// Assign Final_SAT_GAIN 0~12 table from SmoothFWCOLORSAT previous
MVOID Read_SG_TBL_Prv(MUINT32 FWCOLOR_S_TBL[15][36],
                      isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  // Gain1
  FWCOLOR_S_TBL[0][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_0;
  FWCOLOR_S_TBL[0][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_1;
  FWCOLOR_S_TBL[0][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_2;
  FWCOLOR_S_TBL[0][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_3;
  FWCOLOR_S_TBL[0][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_4;
  FWCOLOR_S_TBL[0][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_5;
  FWCOLOR_S_TBL[0][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_6;
  FWCOLOR_S_TBL[0][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_7;
  FWCOLOR_S_TBL[0][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_8;
  FWCOLOR_S_TBL[0][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_9;
  FWCOLOR_S_TBL[0][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_10;
  FWCOLOR_S_TBL[0][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_11;
  FWCOLOR_S_TBL[0][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_12;
  FWCOLOR_S_TBL[0][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_13;
  FWCOLOR_S_TBL[0][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_14;
  FWCOLOR_S_TBL[0][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_15;
  FWCOLOR_S_TBL[0][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_16;
  FWCOLOR_S_TBL[0][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_17;
  FWCOLOR_S_TBL[0][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_18;
  FWCOLOR_S_TBL[0][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_19;
  FWCOLOR_S_TBL[0][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_20;
  FWCOLOR_S_TBL[0][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_21;
  FWCOLOR_S_TBL[0][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_22;
  FWCOLOR_S_TBL[0][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_23;
  FWCOLOR_S_TBL[0][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_24;
  FWCOLOR_S_TBL[0][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_25;
  FWCOLOR_S_TBL[0][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_26;
  FWCOLOR_S_TBL[0][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_27;
  FWCOLOR_S_TBL[0][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_28;
  FWCOLOR_S_TBL[0][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_29;
  FWCOLOR_S_TBL[0][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_30;
  FWCOLOR_S_TBL[0][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_31;
  FWCOLOR_S_TBL[0][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_32;
  FWCOLOR_S_TBL[0][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_33;
  FWCOLOR_S_TBL[0][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_34;
  FWCOLOR_S_TBL[0][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_35;

  // Gain2
  FWCOLOR_S_TBL[1][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_0;
  FWCOLOR_S_TBL[1][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_1;
  FWCOLOR_S_TBL[1][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_2;
  FWCOLOR_S_TBL[1][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_3;
  FWCOLOR_S_TBL[1][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_4;
  FWCOLOR_S_TBL[1][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_5;
  FWCOLOR_S_TBL[1][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_6;
  FWCOLOR_S_TBL[1][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_7;
  FWCOLOR_S_TBL[1][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_8;
  FWCOLOR_S_TBL[1][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_9;
  FWCOLOR_S_TBL[1][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_10;
  FWCOLOR_S_TBL[1][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_11;
  FWCOLOR_S_TBL[1][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_12;
  FWCOLOR_S_TBL[1][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_13;
  FWCOLOR_S_TBL[1][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_14;
  FWCOLOR_S_TBL[1][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_15;
  FWCOLOR_S_TBL[1][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_16;
  FWCOLOR_S_TBL[1][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_17;
  FWCOLOR_S_TBL[1][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_18;
  FWCOLOR_S_TBL[1][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_19;
  FWCOLOR_S_TBL[1][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_20;
  FWCOLOR_S_TBL[1][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_21;
  FWCOLOR_S_TBL[1][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_22;
  FWCOLOR_S_TBL[1][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_23;
  FWCOLOR_S_TBL[1][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_24;
  FWCOLOR_S_TBL[1][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_25;
  FWCOLOR_S_TBL[1][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_26;
  FWCOLOR_S_TBL[1][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_27;
  FWCOLOR_S_TBL[1][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_28;
  FWCOLOR_S_TBL[1][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_29;
  FWCOLOR_S_TBL[1][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_30;
  FWCOLOR_S_TBL[1][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_31;
  FWCOLOR_S_TBL[1][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_32;
  FWCOLOR_S_TBL[1][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_33;
  FWCOLOR_S_TBL[1][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_34;
  FWCOLOR_S_TBL[1][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_35;

  // Gain3
  FWCOLOR_S_TBL[2][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_0;
  FWCOLOR_S_TBL[2][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_1;
  FWCOLOR_S_TBL[2][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_2;
  FWCOLOR_S_TBL[2][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_3;
  FWCOLOR_S_TBL[2][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_4;
  FWCOLOR_S_TBL[2][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_5;
  FWCOLOR_S_TBL[2][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_6;
  FWCOLOR_S_TBL[2][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_7;
  FWCOLOR_S_TBL[2][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_8;
  FWCOLOR_S_TBL[2][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_9;
  FWCOLOR_S_TBL[2][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_10;
  FWCOLOR_S_TBL[2][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_11;
  FWCOLOR_S_TBL[2][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_12;
  FWCOLOR_S_TBL[2][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_13;
  FWCOLOR_S_TBL[2][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_14;
  FWCOLOR_S_TBL[2][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_15;
  FWCOLOR_S_TBL[2][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_16;
  FWCOLOR_S_TBL[2][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_17;
  FWCOLOR_S_TBL[2][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_18;
  FWCOLOR_S_TBL[2][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_19;
  FWCOLOR_S_TBL[2][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_20;
  FWCOLOR_S_TBL[2][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_21;
  FWCOLOR_S_TBL[2][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_22;
  FWCOLOR_S_TBL[2][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_23;
  FWCOLOR_S_TBL[2][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_24;
  FWCOLOR_S_TBL[2][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_25;
  FWCOLOR_S_TBL[2][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_26;
  FWCOLOR_S_TBL[2][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_27;
  FWCOLOR_S_TBL[2][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_28;
  FWCOLOR_S_TBL[2][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_29;
  FWCOLOR_S_TBL[2][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_30;
  FWCOLOR_S_TBL[2][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_31;
  FWCOLOR_S_TBL[2][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_32;
  FWCOLOR_S_TBL[2][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_33;
  FWCOLOR_S_TBL[2][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_34;
  FWCOLOR_S_TBL[2][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_35;

  // Gain4
  FWCOLOR_S_TBL[3][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_0;
  FWCOLOR_S_TBL[3][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_1;
  FWCOLOR_S_TBL[3][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_2;
  FWCOLOR_S_TBL[3][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_3;
  FWCOLOR_S_TBL[3][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_4;
  FWCOLOR_S_TBL[3][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_5;
  FWCOLOR_S_TBL[3][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_6;
  FWCOLOR_S_TBL[3][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_7;
  FWCOLOR_S_TBL[3][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_8;
  FWCOLOR_S_TBL[3][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_9;
  FWCOLOR_S_TBL[3][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_10;
  FWCOLOR_S_TBL[3][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_11;
  FWCOLOR_S_TBL[3][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_12;
  FWCOLOR_S_TBL[3][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_13;
  FWCOLOR_S_TBL[3][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_14;
  FWCOLOR_S_TBL[3][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_15;
  FWCOLOR_S_TBL[3][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_16;
  FWCOLOR_S_TBL[3][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_17;
  FWCOLOR_S_TBL[3][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_18;
  FWCOLOR_S_TBL[3][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_19;
  FWCOLOR_S_TBL[3][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_20;
  FWCOLOR_S_TBL[3][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_21;
  FWCOLOR_S_TBL[3][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_22;
  FWCOLOR_S_TBL[3][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_23;
  FWCOLOR_S_TBL[3][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_24;
  FWCOLOR_S_TBL[3][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_25;
  FWCOLOR_S_TBL[3][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_26;
  FWCOLOR_S_TBL[3][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_27;
  FWCOLOR_S_TBL[3][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_28;
  FWCOLOR_S_TBL[3][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_29;
  FWCOLOR_S_TBL[3][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_30;
  FWCOLOR_S_TBL[3][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_31;
  FWCOLOR_S_TBL[3][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_32;
  FWCOLOR_S_TBL[3][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_33;
  FWCOLOR_S_TBL[3][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_34;
  FWCOLOR_S_TBL[3][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_35;

  // Gain5
  FWCOLOR_S_TBL[4][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_0;
  FWCOLOR_S_TBL[4][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_1;
  FWCOLOR_S_TBL[4][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_2;
  FWCOLOR_S_TBL[4][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_3;
  FWCOLOR_S_TBL[4][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_4;
  FWCOLOR_S_TBL[4][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_5;
  FWCOLOR_S_TBL[4][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_6;
  FWCOLOR_S_TBL[4][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_7;
  FWCOLOR_S_TBL[4][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_8;
  FWCOLOR_S_TBL[4][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_9;
  FWCOLOR_S_TBL[4][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_10;
  FWCOLOR_S_TBL[4][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_11;
  FWCOLOR_S_TBL[4][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_12;
  FWCOLOR_S_TBL[4][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_13;
  FWCOLOR_S_TBL[4][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_14;
  FWCOLOR_S_TBL[4][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_15;
  FWCOLOR_S_TBL[4][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_16;
  FWCOLOR_S_TBL[4][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_17;
  FWCOLOR_S_TBL[4][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_18;
  FWCOLOR_S_TBL[4][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_19;
  FWCOLOR_S_TBL[4][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_20;
  FWCOLOR_S_TBL[4][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_21;
  FWCOLOR_S_TBL[4][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_22;
  FWCOLOR_S_TBL[4][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_23;
  FWCOLOR_S_TBL[4][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_24;
  FWCOLOR_S_TBL[4][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_25;
  FWCOLOR_S_TBL[4][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_26;
  FWCOLOR_S_TBL[4][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_27;
  FWCOLOR_S_TBL[4][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_28;
  FWCOLOR_S_TBL[4][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_29;
  FWCOLOR_S_TBL[4][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_30;
  FWCOLOR_S_TBL[4][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_31;
  FWCOLOR_S_TBL[4][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_32;
  FWCOLOR_S_TBL[4][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_33;
  FWCOLOR_S_TBL[4][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_34;
  FWCOLOR_S_TBL[4][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_35;

  // Gain6
  FWCOLOR_S_TBL[5][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_0;
  FWCOLOR_S_TBL[5][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_1;
  FWCOLOR_S_TBL[5][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_2;
  FWCOLOR_S_TBL[5][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_3;
  FWCOLOR_S_TBL[5][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_4;
  FWCOLOR_S_TBL[5][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_5;
  FWCOLOR_S_TBL[5][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_6;
  FWCOLOR_S_TBL[5][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_7;
  FWCOLOR_S_TBL[5][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_8;
  FWCOLOR_S_TBL[5][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_9;
  FWCOLOR_S_TBL[5][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_10;
  FWCOLOR_S_TBL[5][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_11;
  FWCOLOR_S_TBL[5][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_12;
  FWCOLOR_S_TBL[5][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_13;
  FWCOLOR_S_TBL[5][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_14;
  FWCOLOR_S_TBL[5][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_15;
  FWCOLOR_S_TBL[5][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_16;
  FWCOLOR_S_TBL[5][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_17;
  FWCOLOR_S_TBL[5][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_18;
  FWCOLOR_S_TBL[5][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_19;
  FWCOLOR_S_TBL[5][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_20;
  FWCOLOR_S_TBL[5][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_21;
  FWCOLOR_S_TBL[5][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_22;
  FWCOLOR_S_TBL[5][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_23;
  FWCOLOR_S_TBL[5][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_24;
  FWCOLOR_S_TBL[5][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_25;
  FWCOLOR_S_TBL[5][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_26;
  FWCOLOR_S_TBL[5][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_27;
  FWCOLOR_S_TBL[5][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_28;
  FWCOLOR_S_TBL[5][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_29;
  FWCOLOR_S_TBL[5][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_30;
  FWCOLOR_S_TBL[5][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_31;
  FWCOLOR_S_TBL[5][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_32;
  FWCOLOR_S_TBL[5][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_33;
  FWCOLOR_S_TBL[5][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_34;
  FWCOLOR_S_TBL[5][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_35;

  // Gain7
  FWCOLOR_S_TBL[6][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_0;
  FWCOLOR_S_TBL[6][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_1;
  FWCOLOR_S_TBL[6][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_2;
  FWCOLOR_S_TBL[6][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_3;
  FWCOLOR_S_TBL[6][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_4;
  FWCOLOR_S_TBL[6][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_5;
  FWCOLOR_S_TBL[6][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_6;
  FWCOLOR_S_TBL[6][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_7;
  FWCOLOR_S_TBL[6][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_8;
  FWCOLOR_S_TBL[6][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_9;
  FWCOLOR_S_TBL[6][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_10;
  FWCOLOR_S_TBL[6][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_11;
  FWCOLOR_S_TBL[6][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_12;
  FWCOLOR_S_TBL[6][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_13;
  FWCOLOR_S_TBL[6][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_14;
  FWCOLOR_S_TBL[6][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_15;
  FWCOLOR_S_TBL[6][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_16;
  FWCOLOR_S_TBL[6][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_17;
  FWCOLOR_S_TBL[6][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_18;
  FWCOLOR_S_TBL[6][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_19;
  FWCOLOR_S_TBL[6][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_20;
  FWCOLOR_S_TBL[6][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_21;
  FWCOLOR_S_TBL[6][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_22;
  FWCOLOR_S_TBL[6][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_23;
  FWCOLOR_S_TBL[6][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_24;
  FWCOLOR_S_TBL[6][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_25;
  FWCOLOR_S_TBL[6][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_26;
  FWCOLOR_S_TBL[6][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_27;
  FWCOLOR_S_TBL[6][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_28;
  FWCOLOR_S_TBL[6][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_29;
  FWCOLOR_S_TBL[6][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_30;
  FWCOLOR_S_TBL[6][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_31;
  FWCOLOR_S_TBL[6][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_32;
  FWCOLOR_S_TBL[6][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_33;
  FWCOLOR_S_TBL[6][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_34;
  FWCOLOR_S_TBL[6][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_35;

  // Gain8
  FWCOLOR_S_TBL[7][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_0;
  FWCOLOR_S_TBL[7][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_1;
  FWCOLOR_S_TBL[7][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_2;
  FWCOLOR_S_TBL[7][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_3;
  FWCOLOR_S_TBL[7][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_4;
  FWCOLOR_S_TBL[7][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_5;
  FWCOLOR_S_TBL[7][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_6;
  FWCOLOR_S_TBL[7][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_7;
  FWCOLOR_S_TBL[7][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_8;
  FWCOLOR_S_TBL[7][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_9;
  FWCOLOR_S_TBL[7][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_10;
  FWCOLOR_S_TBL[7][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_11;
  FWCOLOR_S_TBL[7][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_12;
  FWCOLOR_S_TBL[7][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_13;
  FWCOLOR_S_TBL[7][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_14;
  FWCOLOR_S_TBL[7][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_15;
  FWCOLOR_S_TBL[7][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_16;
  FWCOLOR_S_TBL[7][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_17;
  FWCOLOR_S_TBL[7][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_18;
  FWCOLOR_S_TBL[7][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_19;
  FWCOLOR_S_TBL[7][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_20;
  FWCOLOR_S_TBL[7][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_21;
  FWCOLOR_S_TBL[7][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_22;
  FWCOLOR_S_TBL[7][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_23;
  FWCOLOR_S_TBL[7][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_24;
  FWCOLOR_S_TBL[7][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_25;
  FWCOLOR_S_TBL[7][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_26;
  FWCOLOR_S_TBL[7][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_27;
  FWCOLOR_S_TBL[7][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_28;
  FWCOLOR_S_TBL[7][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_29;
  FWCOLOR_S_TBL[7][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_30;
  FWCOLOR_S_TBL[7][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_31;
  FWCOLOR_S_TBL[7][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_32;
  FWCOLOR_S_TBL[7][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_33;
  FWCOLOR_S_TBL[7][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_34;
  FWCOLOR_S_TBL[7][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_35;

  // Gain9
  FWCOLOR_S_TBL[8][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_0;
  FWCOLOR_S_TBL[8][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_1;
  FWCOLOR_S_TBL[8][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_2;
  FWCOLOR_S_TBL[8][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_3;
  FWCOLOR_S_TBL[8][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_4;
  FWCOLOR_S_TBL[8][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_5;
  FWCOLOR_S_TBL[8][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_6;
  FWCOLOR_S_TBL[8][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_7;
  FWCOLOR_S_TBL[8][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_8;
  FWCOLOR_S_TBL[8][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_9;
  FWCOLOR_S_TBL[8][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_10;
  FWCOLOR_S_TBL[8][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_11;
  FWCOLOR_S_TBL[8][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_12;
  FWCOLOR_S_TBL[8][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_13;
  FWCOLOR_S_TBL[8][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_14;
  FWCOLOR_S_TBL[8][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_15;
  FWCOLOR_S_TBL[8][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_16;
  FWCOLOR_S_TBL[8][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_17;
  FWCOLOR_S_TBL[8][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_18;
  FWCOLOR_S_TBL[8][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_19;
  FWCOLOR_S_TBL[8][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_20;
  FWCOLOR_S_TBL[8][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_21;
  FWCOLOR_S_TBL[8][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_22;
  FWCOLOR_S_TBL[8][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_23;
  FWCOLOR_S_TBL[8][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_24;
  FWCOLOR_S_TBL[8][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_25;
  FWCOLOR_S_TBL[8][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_26;
  FWCOLOR_S_TBL[8][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_27;
  FWCOLOR_S_TBL[8][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_28;
  FWCOLOR_S_TBL[8][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_29;
  FWCOLOR_S_TBL[8][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_30;
  FWCOLOR_S_TBL[8][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_31;
  FWCOLOR_S_TBL[8][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_32;
  FWCOLOR_S_TBL[8][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_33;
  FWCOLOR_S_TBL[8][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_34;
  FWCOLOR_S_TBL[8][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_35;

  // Gain10
  FWCOLOR_S_TBL[9][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_0;
  FWCOLOR_S_TBL[9][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_1;
  FWCOLOR_S_TBL[9][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_2;
  FWCOLOR_S_TBL[9][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_3;
  FWCOLOR_S_TBL[9][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_4;
  FWCOLOR_S_TBL[9][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_5;
  FWCOLOR_S_TBL[9][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_6;
  FWCOLOR_S_TBL[9][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_7;
  FWCOLOR_S_TBL[9][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_8;
  FWCOLOR_S_TBL[9][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_9;
  FWCOLOR_S_TBL[9][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_10;
  FWCOLOR_S_TBL[9][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_11;
  FWCOLOR_S_TBL[9][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_12;
  FWCOLOR_S_TBL[9][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_13;
  FWCOLOR_S_TBL[9][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_14;
  FWCOLOR_S_TBL[9][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_15;
  FWCOLOR_S_TBL[9][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_16;
  FWCOLOR_S_TBL[9][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_17;
  FWCOLOR_S_TBL[9][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_18;
  FWCOLOR_S_TBL[9][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_19;
  FWCOLOR_S_TBL[9][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_20;
  FWCOLOR_S_TBL[9][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_21;
  FWCOLOR_S_TBL[9][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_22;
  FWCOLOR_S_TBL[9][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_23;
  FWCOLOR_S_TBL[9][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_24;
  FWCOLOR_S_TBL[9][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_25;
  FWCOLOR_S_TBL[9][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_26;
  FWCOLOR_S_TBL[9][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_27;
  FWCOLOR_S_TBL[9][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_28;
  FWCOLOR_S_TBL[9][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_29;
  FWCOLOR_S_TBL[9][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_30;
  FWCOLOR_S_TBL[9][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_31;
  FWCOLOR_S_TBL[9][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_32;
  FWCOLOR_S_TBL[9][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_33;
  FWCOLOR_S_TBL[9][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_34;
  FWCOLOR_S_TBL[9][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_35;

  // Gain11
  FWCOLOR_S_TBL[10][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_0;
  FWCOLOR_S_TBL[10][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_1;
  FWCOLOR_S_TBL[10][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_2;
  FWCOLOR_S_TBL[10][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_3;
  FWCOLOR_S_TBL[10][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_4;
  FWCOLOR_S_TBL[10][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_5;
  FWCOLOR_S_TBL[10][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_6;
  FWCOLOR_S_TBL[10][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_7;
  FWCOLOR_S_TBL[10][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_8;
  FWCOLOR_S_TBL[10][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_9;
  FWCOLOR_S_TBL[10][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_10;
  FWCOLOR_S_TBL[10][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_11;
  FWCOLOR_S_TBL[10][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_12;
  FWCOLOR_S_TBL[10][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_13;
  FWCOLOR_S_TBL[10][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_14;
  FWCOLOR_S_TBL[10][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_15;
  FWCOLOR_S_TBL[10][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_16;
  FWCOLOR_S_TBL[10][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_17;
  FWCOLOR_S_TBL[10][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_18;
  FWCOLOR_S_TBL[10][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_19;
  FWCOLOR_S_TBL[10][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_20;
  FWCOLOR_S_TBL[10][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_21;
  FWCOLOR_S_TBL[10][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_22;
  FWCOLOR_S_TBL[10][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_23;
  FWCOLOR_S_TBL[10][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_24;
  FWCOLOR_S_TBL[10][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_25;
  FWCOLOR_S_TBL[10][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_26;
  FWCOLOR_S_TBL[10][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_27;
  FWCOLOR_S_TBL[10][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_28;
  FWCOLOR_S_TBL[10][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_29;
  FWCOLOR_S_TBL[10][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_30;
  FWCOLOR_S_TBL[10][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_31;
  FWCOLOR_S_TBL[10][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_32;
  FWCOLOR_S_TBL[10][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_33;
  FWCOLOR_S_TBL[10][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_34;
  FWCOLOR_S_TBL[10][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_35;

  // Gain12
  FWCOLOR_S_TBL[11][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_0;
  FWCOLOR_S_TBL[11][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_1;
  FWCOLOR_S_TBL[11][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_2;
  FWCOLOR_S_TBL[11][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_3;
  FWCOLOR_S_TBL[11][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_4;
  FWCOLOR_S_TBL[11][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_5;
  FWCOLOR_S_TBL[11][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_6;
  FWCOLOR_S_TBL[11][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_7;
  FWCOLOR_S_TBL[11][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_8;
  FWCOLOR_S_TBL[11][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_9;
  FWCOLOR_S_TBL[11][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_10;
  FWCOLOR_S_TBL[11][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_11;
  FWCOLOR_S_TBL[11][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_12;
  FWCOLOR_S_TBL[11][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_13;
  FWCOLOR_S_TBL[11][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_14;
  FWCOLOR_S_TBL[11][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_15;
  FWCOLOR_S_TBL[11][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_16;
  FWCOLOR_S_TBL[11][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_17;
  FWCOLOR_S_TBL[11][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_18;
  FWCOLOR_S_TBL[11][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_19;
  FWCOLOR_S_TBL[11][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_20;
  FWCOLOR_S_TBL[11][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_21;
  FWCOLOR_S_TBL[11][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_22;
  FWCOLOR_S_TBL[11][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_23;
  FWCOLOR_S_TBL[11][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_24;
  FWCOLOR_S_TBL[11][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_25;
  FWCOLOR_S_TBL[11][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_26;
  FWCOLOR_S_TBL[11][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_27;
  FWCOLOR_S_TBL[11][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_28;
  FWCOLOR_S_TBL[11][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_29;
  FWCOLOR_S_TBL[11][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_30;
  FWCOLOR_S_TBL[11][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_31;
  FWCOLOR_S_TBL[11][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_32;
  FWCOLOR_S_TBL[11][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_33;
  FWCOLOR_S_TBL[11][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_34;
  FWCOLOR_S_TBL[11][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_35;

  // Gain13
  FWCOLOR_S_TBL[12][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_0;
  FWCOLOR_S_TBL[12][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_1;
  FWCOLOR_S_TBL[12][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_2;
  FWCOLOR_S_TBL[12][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_3;
  FWCOLOR_S_TBL[12][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_4;
  FWCOLOR_S_TBL[12][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_5;
  FWCOLOR_S_TBL[12][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_6;
  FWCOLOR_S_TBL[12][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_7;
  FWCOLOR_S_TBL[12][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_8;
  FWCOLOR_S_TBL[12][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_9;
  FWCOLOR_S_TBL[12][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_10;
  FWCOLOR_S_TBL[12][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_11;
  FWCOLOR_S_TBL[12][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_12;
  FWCOLOR_S_TBL[12][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_13;
  FWCOLOR_S_TBL[12][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_14;
  FWCOLOR_S_TBL[12][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_15;
  FWCOLOR_S_TBL[12][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_16;
  FWCOLOR_S_TBL[12][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_17;
  FWCOLOR_S_TBL[12][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_18;
  FWCOLOR_S_TBL[12][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_19;
  FWCOLOR_S_TBL[12][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_20;
  FWCOLOR_S_TBL[12][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_21;
  FWCOLOR_S_TBL[12][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_22;
  FWCOLOR_S_TBL[12][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_23;
  FWCOLOR_S_TBL[12][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_24;
  FWCOLOR_S_TBL[12][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_25;
  FWCOLOR_S_TBL[12][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_26;
  FWCOLOR_S_TBL[12][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_27;
  FWCOLOR_S_TBL[12][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_28;
  FWCOLOR_S_TBL[12][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_29;
  FWCOLOR_S_TBL[12][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_30;
  FWCOLOR_S_TBL[12][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_31;
  FWCOLOR_S_TBL[12][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_32;
  FWCOLOR_S_TBL[12][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_33;
  FWCOLOR_S_TBL[12][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_34;
  FWCOLOR_S_TBL[12][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_35;
}

// Assign Final_SAT_GAIN [13], [14] table from SmoothFWCOLORSAT previous
MVOID Read_SG_TBL_Prv_2(MUINT32 FWCOLOR_S_TBL[15][36],
                        isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  // Gain14
  FWCOLOR_S_TBL[13][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_0;
  FWCOLOR_S_TBL[13][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_1;
  FWCOLOR_S_TBL[13][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_2;
  FWCOLOR_S_TBL[13][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_3;
  FWCOLOR_S_TBL[13][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_4;
  FWCOLOR_S_TBL[13][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_5;
  FWCOLOR_S_TBL[13][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_6;
  FWCOLOR_S_TBL[13][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_7;
  FWCOLOR_S_TBL[13][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_8;
  FWCOLOR_S_TBL[13][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_9;
  FWCOLOR_S_TBL[13][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_10;
  FWCOLOR_S_TBL[13][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_11;
  FWCOLOR_S_TBL[13][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_12;
  FWCOLOR_S_TBL[13][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_13;
  FWCOLOR_S_TBL[13][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_14;
  FWCOLOR_S_TBL[13][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_15;
  FWCOLOR_S_TBL[13][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_16;
  FWCOLOR_S_TBL[13][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_17;
  FWCOLOR_S_TBL[13][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_18;
  FWCOLOR_S_TBL[13][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_19;
  FWCOLOR_S_TBL[13][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_20;
  FWCOLOR_S_TBL[13][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_21;
  FWCOLOR_S_TBL[13][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_22;
  FWCOLOR_S_TBL[13][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_23;
  FWCOLOR_S_TBL[13][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_24;
  FWCOLOR_S_TBL[13][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_25;
  FWCOLOR_S_TBL[13][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_26;
  FWCOLOR_S_TBL[13][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_27;
  FWCOLOR_S_TBL[13][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_28;
  FWCOLOR_S_TBL[13][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_29;
  FWCOLOR_S_TBL[13][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_30;
  FWCOLOR_S_TBL[13][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_31;
  FWCOLOR_S_TBL[13][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_32;
  FWCOLOR_S_TBL[13][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_33;
  FWCOLOR_S_TBL[13][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_34;
  FWCOLOR_S_TBL[13][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_35;

  // Gain15
  FWCOLOR_S_TBL[14][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_0;
  FWCOLOR_S_TBL[14][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_1;
  FWCOLOR_S_TBL[14][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_2;
  FWCOLOR_S_TBL[14][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_3;
  FWCOLOR_S_TBL[14][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_4;
  FWCOLOR_S_TBL[14][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_5;
  FWCOLOR_S_TBL[14][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_6;
  FWCOLOR_S_TBL[14][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_7;
  FWCOLOR_S_TBL[14][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_8;
  FWCOLOR_S_TBL[14][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_9;
  FWCOLOR_S_TBL[14][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_10;
  FWCOLOR_S_TBL[14][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_11;
  FWCOLOR_S_TBL[14][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_12;
  FWCOLOR_S_TBL[14][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_13;
  FWCOLOR_S_TBL[14][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_14;
  FWCOLOR_S_TBL[14][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_15;
  FWCOLOR_S_TBL[14][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_16;
  FWCOLOR_S_TBL[14][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_17;
  FWCOLOR_S_TBL[14][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_18;
  FWCOLOR_S_TBL[14][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_19;
  FWCOLOR_S_TBL[14][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_20;
  FWCOLOR_S_TBL[14][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_21;
  FWCOLOR_S_TBL[14][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_22;
  FWCOLOR_S_TBL[14][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_23;
  FWCOLOR_S_TBL[14][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_24;
  FWCOLOR_S_TBL[14][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_25;
  FWCOLOR_S_TBL[14][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_26;
  FWCOLOR_S_TBL[14][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_27;
  FWCOLOR_S_TBL[14][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_28;
  FWCOLOR_S_TBL[14][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_29;
  FWCOLOR_S_TBL[14][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_30;
  FWCOLOR_S_TBL[14][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_31;
  FWCOLOR_S_TBL[14][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_32;
  FWCOLOR_S_TBL[14][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_33;
  FWCOLOR_S_TBL[14][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_34;
  FWCOLOR_S_TBL[14][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_35;
}

// Read 4 FWCOLORSAT Saturation gain 0~12 table
MVOID Read_SG_TBL_DB(MUINT32 FWCOLOR_S_TBL[15][36],
                     isp_fwcolorsat_Param const& rTBL_FWCOLOR) {
  FWCOLOR_S_TBL[0][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_0;
  FWCOLOR_S_TBL[0][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_1;
  FWCOLOR_S_TBL[0][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_2;
  FWCOLOR_S_TBL[0][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_3;
  FWCOLOR_S_TBL[0][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_4;
  FWCOLOR_S_TBL[0][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_5;
  FWCOLOR_S_TBL[0][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_6;
  FWCOLOR_S_TBL[0][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_7;
  FWCOLOR_S_TBL[0][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_8;
  FWCOLOR_S_TBL[0][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_9;
  FWCOLOR_S_TBL[0][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_10;
  FWCOLOR_S_TBL[0][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_11;
  FWCOLOR_S_TBL[0][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_12;
  FWCOLOR_S_TBL[0][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_13;
  FWCOLOR_S_TBL[0][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_14;
  FWCOLOR_S_TBL[0][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_15;
  FWCOLOR_S_TBL[0][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_16;
  FWCOLOR_S_TBL[0][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_17;
  FWCOLOR_S_TBL[0][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_18;
  FWCOLOR_S_TBL[0][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_19;
  FWCOLOR_S_TBL[0][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_20;
  FWCOLOR_S_TBL[0][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_21;
  FWCOLOR_S_TBL[0][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_22;
  FWCOLOR_S_TBL[0][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_23;
  FWCOLOR_S_TBL[0][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_24;
  FWCOLOR_S_TBL[0][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_25;
  FWCOLOR_S_TBL[0][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_26;
  FWCOLOR_S_TBL[0][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_27;
  FWCOLOR_S_TBL[0][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_28;
  FWCOLOR_S_TBL[0][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_29;
  FWCOLOR_S_TBL[0][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_30;
  FWCOLOR_S_TBL[0][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_31;
  FWCOLOR_S_TBL[0][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_32;
  FWCOLOR_S_TBL[0][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_33;
  FWCOLOR_S_TBL[0][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_34;
  FWCOLOR_S_TBL[0][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN1_TO_HUE_35;

  FWCOLOR_S_TBL[1][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_0;
  FWCOLOR_S_TBL[1][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_1;
  FWCOLOR_S_TBL[1][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_2;
  FWCOLOR_S_TBL[1][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_3;
  FWCOLOR_S_TBL[1][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_4;
  FWCOLOR_S_TBL[1][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_5;
  FWCOLOR_S_TBL[1][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_6;
  FWCOLOR_S_TBL[1][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_7;
  FWCOLOR_S_TBL[1][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_8;
  FWCOLOR_S_TBL[1][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_9;
  FWCOLOR_S_TBL[1][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_10;
  FWCOLOR_S_TBL[1][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_11;
  FWCOLOR_S_TBL[1][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_12;
  FWCOLOR_S_TBL[1][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_13;
  FWCOLOR_S_TBL[1][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_14;
  FWCOLOR_S_TBL[1][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_15;
  FWCOLOR_S_TBL[1][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_16;
  FWCOLOR_S_TBL[1][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_17;
  FWCOLOR_S_TBL[1][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_18;
  FWCOLOR_S_TBL[1][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_19;
  FWCOLOR_S_TBL[1][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_20;
  FWCOLOR_S_TBL[1][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_21;
  FWCOLOR_S_TBL[1][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_22;
  FWCOLOR_S_TBL[1][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_23;
  FWCOLOR_S_TBL[1][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_24;
  FWCOLOR_S_TBL[1][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_25;
  FWCOLOR_S_TBL[1][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_26;
  FWCOLOR_S_TBL[1][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_27;
  FWCOLOR_S_TBL[1][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_28;
  FWCOLOR_S_TBL[1][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_29;
  FWCOLOR_S_TBL[1][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_30;
  FWCOLOR_S_TBL[1][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_31;
  FWCOLOR_S_TBL[1][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_32;
  FWCOLOR_S_TBL[1][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_33;
  FWCOLOR_S_TBL[1][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_34;
  FWCOLOR_S_TBL[1][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN2_TO_HUE_35;

  FWCOLOR_S_TBL[2][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_0;
  FWCOLOR_S_TBL[2][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_1;
  FWCOLOR_S_TBL[2][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_2;
  FWCOLOR_S_TBL[2][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_3;
  FWCOLOR_S_TBL[2][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_4;
  FWCOLOR_S_TBL[2][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_5;
  FWCOLOR_S_TBL[2][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_6;
  FWCOLOR_S_TBL[2][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_7;
  FWCOLOR_S_TBL[2][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_8;
  FWCOLOR_S_TBL[2][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_9;
  FWCOLOR_S_TBL[2][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_10;
  FWCOLOR_S_TBL[2][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_11;
  FWCOLOR_S_TBL[2][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_12;
  FWCOLOR_S_TBL[2][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_13;
  FWCOLOR_S_TBL[2][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_14;
  FWCOLOR_S_TBL[2][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_15;
  FWCOLOR_S_TBL[2][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_16;
  FWCOLOR_S_TBL[2][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_17;
  FWCOLOR_S_TBL[2][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_18;
  FWCOLOR_S_TBL[2][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_19;
  FWCOLOR_S_TBL[2][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_20;
  FWCOLOR_S_TBL[2][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_21;
  FWCOLOR_S_TBL[2][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_22;
  FWCOLOR_S_TBL[2][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_23;
  FWCOLOR_S_TBL[2][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_24;
  FWCOLOR_S_TBL[2][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_25;
  FWCOLOR_S_TBL[2][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_26;
  FWCOLOR_S_TBL[2][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_27;
  FWCOLOR_S_TBL[2][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_28;
  FWCOLOR_S_TBL[2][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_29;
  FWCOLOR_S_TBL[2][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_30;
  FWCOLOR_S_TBL[2][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_31;
  FWCOLOR_S_TBL[2][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_32;
  FWCOLOR_S_TBL[2][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_33;
  FWCOLOR_S_TBL[2][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_34;
  FWCOLOR_S_TBL[2][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN3_TO_HUE_35;

  FWCOLOR_S_TBL[3][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_0;
  FWCOLOR_S_TBL[3][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_1;
  FWCOLOR_S_TBL[3][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_2;
  FWCOLOR_S_TBL[3][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_3;
  FWCOLOR_S_TBL[3][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_4;
  FWCOLOR_S_TBL[3][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_5;
  FWCOLOR_S_TBL[3][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_6;
  FWCOLOR_S_TBL[3][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_7;
  FWCOLOR_S_TBL[3][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_8;
  FWCOLOR_S_TBL[3][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_9;
  FWCOLOR_S_TBL[3][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_10;
  FWCOLOR_S_TBL[3][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_11;
  FWCOLOR_S_TBL[3][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_12;
  FWCOLOR_S_TBL[3][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_13;
  FWCOLOR_S_TBL[3][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_14;
  FWCOLOR_S_TBL[3][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_15;
  FWCOLOR_S_TBL[3][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_16;
  FWCOLOR_S_TBL[3][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_17;
  FWCOLOR_S_TBL[3][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_18;
  FWCOLOR_S_TBL[3][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_19;
  FWCOLOR_S_TBL[3][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_20;
  FWCOLOR_S_TBL[3][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_21;
  FWCOLOR_S_TBL[3][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_22;
  FWCOLOR_S_TBL[3][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_23;
  FWCOLOR_S_TBL[3][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_24;
  FWCOLOR_S_TBL[3][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_25;
  FWCOLOR_S_TBL[3][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_26;
  FWCOLOR_S_TBL[3][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_27;
  FWCOLOR_S_TBL[3][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_28;
  FWCOLOR_S_TBL[3][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_29;
  FWCOLOR_S_TBL[3][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_30;
  FWCOLOR_S_TBL[3][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_31;
  FWCOLOR_S_TBL[3][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_32;
  FWCOLOR_S_TBL[3][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_33;
  FWCOLOR_S_TBL[3][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_34;
  FWCOLOR_S_TBL[3][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN4_TO_HUE_35;

  FWCOLOR_S_TBL[4][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_0;
  FWCOLOR_S_TBL[4][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_1;
  FWCOLOR_S_TBL[4][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_2;
  FWCOLOR_S_TBL[4][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_3;
  FWCOLOR_S_TBL[4][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_4;
  FWCOLOR_S_TBL[4][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_5;
  FWCOLOR_S_TBL[4][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_6;
  FWCOLOR_S_TBL[4][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_7;
  FWCOLOR_S_TBL[4][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_8;
  FWCOLOR_S_TBL[4][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_9;
  FWCOLOR_S_TBL[4][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_10;
  FWCOLOR_S_TBL[4][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_11;
  FWCOLOR_S_TBL[4][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_12;
  FWCOLOR_S_TBL[4][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_13;
  FWCOLOR_S_TBL[4][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_14;
  FWCOLOR_S_TBL[4][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_15;
  FWCOLOR_S_TBL[4][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_16;
  FWCOLOR_S_TBL[4][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_17;
  FWCOLOR_S_TBL[4][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_18;
  FWCOLOR_S_TBL[4][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_19;
  FWCOLOR_S_TBL[4][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_20;
  FWCOLOR_S_TBL[4][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_21;
  FWCOLOR_S_TBL[4][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_22;
  FWCOLOR_S_TBL[4][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_23;
  FWCOLOR_S_TBL[4][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_24;
  FWCOLOR_S_TBL[4][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_25;
  FWCOLOR_S_TBL[4][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_26;
  FWCOLOR_S_TBL[4][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_27;
  FWCOLOR_S_TBL[4][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_28;
  FWCOLOR_S_TBL[4][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_29;
  FWCOLOR_S_TBL[4][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_30;
  FWCOLOR_S_TBL[4][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_31;
  FWCOLOR_S_TBL[4][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_32;
  FWCOLOR_S_TBL[4][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_33;
  FWCOLOR_S_TBL[4][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_34;
  FWCOLOR_S_TBL[4][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN5_TO_HUE_35;

  FWCOLOR_S_TBL[5][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_0;
  FWCOLOR_S_TBL[5][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_1;
  FWCOLOR_S_TBL[5][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_2;
  FWCOLOR_S_TBL[5][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_3;
  FWCOLOR_S_TBL[5][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_4;
  FWCOLOR_S_TBL[5][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_5;
  FWCOLOR_S_TBL[5][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_6;
  FWCOLOR_S_TBL[5][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_7;
  FWCOLOR_S_TBL[5][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_8;
  FWCOLOR_S_TBL[5][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_9;
  FWCOLOR_S_TBL[5][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_10;
  FWCOLOR_S_TBL[5][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_11;
  FWCOLOR_S_TBL[5][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_12;
  FWCOLOR_S_TBL[5][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_13;
  FWCOLOR_S_TBL[5][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_14;
  FWCOLOR_S_TBL[5][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_15;
  FWCOLOR_S_TBL[5][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_16;
  FWCOLOR_S_TBL[5][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_17;
  FWCOLOR_S_TBL[5][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_18;
  FWCOLOR_S_TBL[5][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_19;
  FWCOLOR_S_TBL[5][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_20;
  FWCOLOR_S_TBL[5][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_21;
  FWCOLOR_S_TBL[5][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_22;
  FWCOLOR_S_TBL[5][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_23;
  FWCOLOR_S_TBL[5][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_24;
  FWCOLOR_S_TBL[5][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_25;
  FWCOLOR_S_TBL[5][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_26;
  FWCOLOR_S_TBL[5][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_27;
  FWCOLOR_S_TBL[5][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_28;
  FWCOLOR_S_TBL[5][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_29;
  FWCOLOR_S_TBL[5][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_30;
  FWCOLOR_S_TBL[5][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_31;
  FWCOLOR_S_TBL[5][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_32;
  FWCOLOR_S_TBL[5][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_33;
  FWCOLOR_S_TBL[5][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_34;
  FWCOLOR_S_TBL[5][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN6_TO_HUE_35;

  FWCOLOR_S_TBL[6][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_0;
  FWCOLOR_S_TBL[6][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_1;
  FWCOLOR_S_TBL[6][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_2;
  FWCOLOR_S_TBL[6][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_3;
  FWCOLOR_S_TBL[6][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_4;
  FWCOLOR_S_TBL[6][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_5;
  FWCOLOR_S_TBL[6][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_6;
  FWCOLOR_S_TBL[6][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_7;
  FWCOLOR_S_TBL[6][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_8;
  FWCOLOR_S_TBL[6][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_9;
  FWCOLOR_S_TBL[6][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_10;
  FWCOLOR_S_TBL[6][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_11;
  FWCOLOR_S_TBL[6][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_12;
  FWCOLOR_S_TBL[6][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_13;
  FWCOLOR_S_TBL[6][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_14;
  FWCOLOR_S_TBL[6][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_15;
  FWCOLOR_S_TBL[6][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_16;
  FWCOLOR_S_TBL[6][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_17;
  FWCOLOR_S_TBL[6][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_18;
  FWCOLOR_S_TBL[6][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_19;
  FWCOLOR_S_TBL[6][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_20;
  FWCOLOR_S_TBL[6][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_21;
  FWCOLOR_S_TBL[6][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_22;
  FWCOLOR_S_TBL[6][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_23;
  FWCOLOR_S_TBL[6][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_24;
  FWCOLOR_S_TBL[6][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_25;
  FWCOLOR_S_TBL[6][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_26;
  FWCOLOR_S_TBL[6][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_27;
  FWCOLOR_S_TBL[6][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_28;
  FWCOLOR_S_TBL[6][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_29;
  FWCOLOR_S_TBL[6][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_30;
  FWCOLOR_S_TBL[6][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_31;
  FWCOLOR_S_TBL[6][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_32;
  FWCOLOR_S_TBL[6][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_33;
  FWCOLOR_S_TBL[6][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_34;
  FWCOLOR_S_TBL[6][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN7_TO_HUE_35;

  FWCOLOR_S_TBL[7][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_0;
  FWCOLOR_S_TBL[7][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_1;
  FWCOLOR_S_TBL[7][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_2;
  FWCOLOR_S_TBL[7][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_3;
  FWCOLOR_S_TBL[7][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_4;
  FWCOLOR_S_TBL[7][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_5;
  FWCOLOR_S_TBL[7][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_6;
  FWCOLOR_S_TBL[7][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_7;
  FWCOLOR_S_TBL[7][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_8;
  FWCOLOR_S_TBL[7][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_9;
  FWCOLOR_S_TBL[7][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_10;
  FWCOLOR_S_TBL[7][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_11;
  FWCOLOR_S_TBL[7][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_12;
  FWCOLOR_S_TBL[7][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_13;
  FWCOLOR_S_TBL[7][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_14;
  FWCOLOR_S_TBL[7][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_15;
  FWCOLOR_S_TBL[7][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_16;
  FWCOLOR_S_TBL[7][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_17;
  FWCOLOR_S_TBL[7][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_18;
  FWCOLOR_S_TBL[7][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_19;
  FWCOLOR_S_TBL[7][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_20;
  FWCOLOR_S_TBL[7][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_21;
  FWCOLOR_S_TBL[7][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_22;
  FWCOLOR_S_TBL[7][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_23;
  FWCOLOR_S_TBL[7][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_24;
  FWCOLOR_S_TBL[7][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_25;
  FWCOLOR_S_TBL[7][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_26;
  FWCOLOR_S_TBL[7][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_27;
  FWCOLOR_S_TBL[7][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_28;
  FWCOLOR_S_TBL[7][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_29;
  FWCOLOR_S_TBL[7][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_30;
  FWCOLOR_S_TBL[7][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_31;
  FWCOLOR_S_TBL[7][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_32;
  FWCOLOR_S_TBL[7][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_33;
  FWCOLOR_S_TBL[7][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_34;
  FWCOLOR_S_TBL[7][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN8_TO_HUE_35;

  FWCOLOR_S_TBL[8][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_0;
  FWCOLOR_S_TBL[8][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_1;
  FWCOLOR_S_TBL[8][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_2;
  FWCOLOR_S_TBL[8][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_3;
  FWCOLOR_S_TBL[8][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_4;
  FWCOLOR_S_TBL[8][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_5;
  FWCOLOR_S_TBL[8][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_6;
  FWCOLOR_S_TBL[8][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_7;
  FWCOLOR_S_TBL[8][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_8;
  FWCOLOR_S_TBL[8][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_9;
  FWCOLOR_S_TBL[8][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_10;
  FWCOLOR_S_TBL[8][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_11;
  FWCOLOR_S_TBL[8][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_12;
  FWCOLOR_S_TBL[8][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_13;
  FWCOLOR_S_TBL[8][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_14;
  FWCOLOR_S_TBL[8][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_15;
  FWCOLOR_S_TBL[8][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_16;
  FWCOLOR_S_TBL[8][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_17;
  FWCOLOR_S_TBL[8][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_18;
  FWCOLOR_S_TBL[8][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_19;
  FWCOLOR_S_TBL[8][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_20;
  FWCOLOR_S_TBL[8][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_21;
  FWCOLOR_S_TBL[8][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_22;
  FWCOLOR_S_TBL[8][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_23;
  FWCOLOR_S_TBL[8][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_24;
  FWCOLOR_S_TBL[8][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_25;
  FWCOLOR_S_TBL[8][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_26;
  FWCOLOR_S_TBL[8][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_27;
  FWCOLOR_S_TBL[8][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_28;
  FWCOLOR_S_TBL[8][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_29;
  FWCOLOR_S_TBL[8][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_30;
  FWCOLOR_S_TBL[8][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_31;
  FWCOLOR_S_TBL[8][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_32;
  FWCOLOR_S_TBL[8][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_33;
  FWCOLOR_S_TBL[8][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_34;
  FWCOLOR_S_TBL[8][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN9_TO_HUE_35;

  FWCOLOR_S_TBL[9][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_0;
  FWCOLOR_S_TBL[9][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_1;
  FWCOLOR_S_TBL[9][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_2;
  FWCOLOR_S_TBL[9][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_3;
  FWCOLOR_S_TBL[9][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_4;
  FWCOLOR_S_TBL[9][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_5;
  FWCOLOR_S_TBL[9][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_6;
  FWCOLOR_S_TBL[9][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_7;
  FWCOLOR_S_TBL[9][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_8;
  FWCOLOR_S_TBL[9][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_9;
  FWCOLOR_S_TBL[9][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_10;
  FWCOLOR_S_TBL[9][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_11;
  FWCOLOR_S_TBL[9][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_12;
  FWCOLOR_S_TBL[9][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_13;
  FWCOLOR_S_TBL[9][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_14;
  FWCOLOR_S_TBL[9][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_15;
  FWCOLOR_S_TBL[9][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_16;
  FWCOLOR_S_TBL[9][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_17;
  FWCOLOR_S_TBL[9][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_18;
  FWCOLOR_S_TBL[9][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_19;
  FWCOLOR_S_TBL[9][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_20;
  FWCOLOR_S_TBL[9][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_21;
  FWCOLOR_S_TBL[9][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_22;
  FWCOLOR_S_TBL[9][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_23;
  FWCOLOR_S_TBL[9][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_24;
  FWCOLOR_S_TBL[9][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_25;
  FWCOLOR_S_TBL[9][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_26;
  FWCOLOR_S_TBL[9][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_27;
  FWCOLOR_S_TBL[9][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_28;
  FWCOLOR_S_TBL[9][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_29;
  FWCOLOR_S_TBL[9][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_30;
  FWCOLOR_S_TBL[9][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_31;
  FWCOLOR_S_TBL[9][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_32;
  FWCOLOR_S_TBL[9][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_33;
  FWCOLOR_S_TBL[9][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_34;
  FWCOLOR_S_TBL[9][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN10_TO_HUE_35;

  FWCOLOR_S_TBL[10][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_0;
  FWCOLOR_S_TBL[10][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_1;
  FWCOLOR_S_TBL[10][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_2;
  FWCOLOR_S_TBL[10][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_3;
  FWCOLOR_S_TBL[10][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_4;
  FWCOLOR_S_TBL[10][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_5;
  FWCOLOR_S_TBL[10][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_6;
  FWCOLOR_S_TBL[10][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_7;
  FWCOLOR_S_TBL[10][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_8;
  FWCOLOR_S_TBL[10][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_9;
  FWCOLOR_S_TBL[10][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_10;
  FWCOLOR_S_TBL[10][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_11;
  FWCOLOR_S_TBL[10][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_12;
  FWCOLOR_S_TBL[10][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_13;
  FWCOLOR_S_TBL[10][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_14;
  FWCOLOR_S_TBL[10][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_15;
  FWCOLOR_S_TBL[10][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_16;
  FWCOLOR_S_TBL[10][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_17;
  FWCOLOR_S_TBL[10][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_18;
  FWCOLOR_S_TBL[10][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_19;
  FWCOLOR_S_TBL[10][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_20;
  FWCOLOR_S_TBL[10][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_21;
  FWCOLOR_S_TBL[10][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_22;
  FWCOLOR_S_TBL[10][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_23;
  FWCOLOR_S_TBL[10][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_24;
  FWCOLOR_S_TBL[10][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_25;
  FWCOLOR_S_TBL[10][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_26;
  FWCOLOR_S_TBL[10][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_27;
  FWCOLOR_S_TBL[10][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_28;
  FWCOLOR_S_TBL[10][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_29;
  FWCOLOR_S_TBL[10][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_30;
  FWCOLOR_S_TBL[10][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_31;
  FWCOLOR_S_TBL[10][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_32;
  FWCOLOR_S_TBL[10][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_33;
  FWCOLOR_S_TBL[10][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_34;
  FWCOLOR_S_TBL[10][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN11_TO_HUE_35;

  FWCOLOR_S_TBL[11][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_0;
  FWCOLOR_S_TBL[11][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_1;
  FWCOLOR_S_TBL[11][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_2;
  FWCOLOR_S_TBL[11][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_3;
  FWCOLOR_S_TBL[11][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_4;
  FWCOLOR_S_TBL[11][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_5;
  FWCOLOR_S_TBL[11][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_6;
  FWCOLOR_S_TBL[11][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_7;
  FWCOLOR_S_TBL[11][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_8;
  FWCOLOR_S_TBL[11][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_9;
  FWCOLOR_S_TBL[11][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_10;
  FWCOLOR_S_TBL[11][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_11;
  FWCOLOR_S_TBL[11][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_12;
  FWCOLOR_S_TBL[11][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_13;
  FWCOLOR_S_TBL[11][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_14;
  FWCOLOR_S_TBL[11][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_15;
  FWCOLOR_S_TBL[11][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_16;
  FWCOLOR_S_TBL[11][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_17;
  FWCOLOR_S_TBL[11][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_18;
  FWCOLOR_S_TBL[11][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_19;
  FWCOLOR_S_TBL[11][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_20;
  FWCOLOR_S_TBL[11][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_21;
  FWCOLOR_S_TBL[11][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_22;
  FWCOLOR_S_TBL[11][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_23;
  FWCOLOR_S_TBL[11][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_24;
  FWCOLOR_S_TBL[11][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_25;
  FWCOLOR_S_TBL[11][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_26;
  FWCOLOR_S_TBL[11][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_27;
  FWCOLOR_S_TBL[11][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_28;
  FWCOLOR_S_TBL[11][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_29;
  FWCOLOR_S_TBL[11][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_30;
  FWCOLOR_S_TBL[11][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_31;
  FWCOLOR_S_TBL[11][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_32;
  FWCOLOR_S_TBL[11][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_33;
  FWCOLOR_S_TBL[11][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_34;
  FWCOLOR_S_TBL[11][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN12_TO_HUE_35;

  FWCOLOR_S_TBL[12][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_0;
  FWCOLOR_S_TBL[12][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_1;
  FWCOLOR_S_TBL[12][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_2;
  FWCOLOR_S_TBL[12][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_3;
  FWCOLOR_S_TBL[12][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_4;
  FWCOLOR_S_TBL[12][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_5;
  FWCOLOR_S_TBL[12][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_6;
  FWCOLOR_S_TBL[12][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_7;
  FWCOLOR_S_TBL[12][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_8;
  FWCOLOR_S_TBL[12][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_9;
  FWCOLOR_S_TBL[12][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_10;
  FWCOLOR_S_TBL[12][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_11;
  FWCOLOR_S_TBL[12][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_12;
  FWCOLOR_S_TBL[12][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_13;
  FWCOLOR_S_TBL[12][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_14;
  FWCOLOR_S_TBL[12][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_15;
  FWCOLOR_S_TBL[12][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_16;
  FWCOLOR_S_TBL[12][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_17;
  FWCOLOR_S_TBL[12][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_18;
  FWCOLOR_S_TBL[12][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_19;
  FWCOLOR_S_TBL[12][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_20;
  FWCOLOR_S_TBL[12][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_21;
  FWCOLOR_S_TBL[12][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_22;
  FWCOLOR_S_TBL[12][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_23;
  FWCOLOR_S_TBL[12][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_24;
  FWCOLOR_S_TBL[12][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_25;
  FWCOLOR_S_TBL[12][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_26;
  FWCOLOR_S_TBL[12][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_27;
  FWCOLOR_S_TBL[12][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_28;
  FWCOLOR_S_TBL[12][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_29;
  FWCOLOR_S_TBL[12][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_30;
  FWCOLOR_S_TBL[12][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_31;
  FWCOLOR_S_TBL[12][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_32;
  FWCOLOR_S_TBL[12][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_33;
  FWCOLOR_S_TBL[12][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_34;
  FWCOLOR_S_TBL[12][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN13_TO_HUE_35;
}

// Read 4 FWCOLORSAT Saturation gain 13, 14 table
MVOID Read_SG_TBL_DB_2(MUINT32 FWCOLOR_S_TBL[15][36],
                       isp_fwcolorsat_Param const& rTBL_FWCOLOR) {
  FWCOLOR_S_TBL[13][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_0;
  FWCOLOR_S_TBL[13][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_1;
  FWCOLOR_S_TBL[13][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_2;
  FWCOLOR_S_TBL[13][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_3;
  FWCOLOR_S_TBL[13][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_4;
  FWCOLOR_S_TBL[13][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_5;
  FWCOLOR_S_TBL[13][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_6;
  FWCOLOR_S_TBL[13][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_7;
  FWCOLOR_S_TBL[13][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_8;
  FWCOLOR_S_TBL[13][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_9;
  FWCOLOR_S_TBL[13][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_10;
  FWCOLOR_S_TBL[13][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_11;
  FWCOLOR_S_TBL[13][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_12;
  FWCOLOR_S_TBL[13][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_13;
  FWCOLOR_S_TBL[13][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_14;
  FWCOLOR_S_TBL[13][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_15;
  FWCOLOR_S_TBL[13][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_16;
  FWCOLOR_S_TBL[13][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_17;
  FWCOLOR_S_TBL[13][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_18;
  FWCOLOR_S_TBL[13][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_19;
  FWCOLOR_S_TBL[13][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_20;
  FWCOLOR_S_TBL[13][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_21;
  FWCOLOR_S_TBL[13][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_22;
  FWCOLOR_S_TBL[13][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_23;
  FWCOLOR_S_TBL[13][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_24;
  FWCOLOR_S_TBL[13][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_25;
  FWCOLOR_S_TBL[13][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_26;
  FWCOLOR_S_TBL[13][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_27;
  FWCOLOR_S_TBL[13][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_28;
  FWCOLOR_S_TBL[13][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_29;
  FWCOLOR_S_TBL[13][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_30;
  FWCOLOR_S_TBL[13][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_31;
  FWCOLOR_S_TBL[13][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_32;
  FWCOLOR_S_TBL[13][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_33;
  FWCOLOR_S_TBL[13][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_34;
  FWCOLOR_S_TBL[13][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN14_TO_HUE_35;

  FWCOLOR_S_TBL[14][0] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_0;
  FWCOLOR_S_TBL[14][1] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_1;
  FWCOLOR_S_TBL[14][2] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_2;
  FWCOLOR_S_TBL[14][3] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_3;
  FWCOLOR_S_TBL[14][4] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_4;
  FWCOLOR_S_TBL[14][5] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_5;
  FWCOLOR_S_TBL[14][6] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_6;
  FWCOLOR_S_TBL[14][7] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_7;
  FWCOLOR_S_TBL[14][8] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_8;
  FWCOLOR_S_TBL[14][9] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_9;
  FWCOLOR_S_TBL[14][10] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_10;
  FWCOLOR_S_TBL[14][11] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_11;
  FWCOLOR_S_TBL[14][12] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_12;
  FWCOLOR_S_TBL[14][13] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_13;
  FWCOLOR_S_TBL[14][14] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_14;
  FWCOLOR_S_TBL[14][15] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_15;
  FWCOLOR_S_TBL[14][16] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_16;
  FWCOLOR_S_TBL[14][17] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_17;
  FWCOLOR_S_TBL[14][18] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_18;
  FWCOLOR_S_TBL[14][19] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_19;
  FWCOLOR_S_TBL[14][20] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_20;
  FWCOLOR_S_TBL[14][21] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_21;
  FWCOLOR_S_TBL[14][22] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_22;
  FWCOLOR_S_TBL[14][23] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_23;
  FWCOLOR_S_TBL[14][24] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_24;
  FWCOLOR_S_TBL[14][25] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_25;
  FWCOLOR_S_TBL[14][26] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_26;
  FWCOLOR_S_TBL[14][27] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_27;
  FWCOLOR_S_TBL[14][28] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_28;
  FWCOLOR_S_TBL[14][29] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_29;
  FWCOLOR_S_TBL[14][30] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_30;
  FWCOLOR_S_TBL[14][31] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_31;
  FWCOLOR_S_TBL[14][32] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_32;
  FWCOLOR_S_TBL[14][33] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_33;
  FWCOLOR_S_TBL[14][34] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_34;
  FWCOLOR_S_TBL[14][35] = rTBL_FWCOLOR.FW_COLOR_SAT_GAIN15_TO_HUE_35;
}

// Assign Final_HUE_POINT from SmoothFWCOLOR previous
MVOID Read_HP_TBL_Prv(MUINT32 FWCOLOR_HP_TBL[4][36],
                      isp_fwcolor_Param& SmoothFWCOLOR) {
  // Point1
  FWCOLOR_HP_TBL[0][0] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_0;
  FWCOLOR_HP_TBL[0][1] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_1;
  FWCOLOR_HP_TBL[0][2] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_2;
  FWCOLOR_HP_TBL[0][3] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_3;
  FWCOLOR_HP_TBL[0][4] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_4;
  FWCOLOR_HP_TBL[0][5] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_5;
  FWCOLOR_HP_TBL[0][6] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_6;
  FWCOLOR_HP_TBL[0][7] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_7;
  FWCOLOR_HP_TBL[0][8] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_8;
  FWCOLOR_HP_TBL[0][9] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_9;
  FWCOLOR_HP_TBL[0][10] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_10;
  FWCOLOR_HP_TBL[0][11] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_11;
  FWCOLOR_HP_TBL[0][12] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_12;
  FWCOLOR_HP_TBL[0][13] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_13;
  FWCOLOR_HP_TBL[0][14] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_14;
  FWCOLOR_HP_TBL[0][15] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_15;
  FWCOLOR_HP_TBL[0][16] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_16;
  FWCOLOR_HP_TBL[0][17] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_17;
  FWCOLOR_HP_TBL[0][18] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_18;
  FWCOLOR_HP_TBL[0][19] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_19;
  FWCOLOR_HP_TBL[0][20] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_20;
  FWCOLOR_HP_TBL[0][21] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_21;
  FWCOLOR_HP_TBL[0][22] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_22;
  FWCOLOR_HP_TBL[0][23] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_23;
  FWCOLOR_HP_TBL[0][24] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_24;
  FWCOLOR_HP_TBL[0][25] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_25;
  FWCOLOR_HP_TBL[0][26] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_26;
  FWCOLOR_HP_TBL[0][27] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_27;
  FWCOLOR_HP_TBL[0][28] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_28;
  FWCOLOR_HP_TBL[0][29] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_29;
  FWCOLOR_HP_TBL[0][30] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_30;
  FWCOLOR_HP_TBL[0][31] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_31;
  FWCOLOR_HP_TBL[0][32] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_32;
  FWCOLOR_HP_TBL[0][33] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_33;
  FWCOLOR_HP_TBL[0][34] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_34;
  FWCOLOR_HP_TBL[0][35] = SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_35;

  // Point2
  FWCOLOR_HP_TBL[1][0] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_0;
  FWCOLOR_HP_TBL[1][1] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_1;
  FWCOLOR_HP_TBL[1][2] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_2;
  FWCOLOR_HP_TBL[1][3] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_3;
  FWCOLOR_HP_TBL[1][4] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_4;
  FWCOLOR_HP_TBL[1][5] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_5;
  FWCOLOR_HP_TBL[1][6] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_6;
  FWCOLOR_HP_TBL[1][7] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_7;
  FWCOLOR_HP_TBL[1][8] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_8;
  FWCOLOR_HP_TBL[1][9] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_9;
  FWCOLOR_HP_TBL[1][10] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_10;
  FWCOLOR_HP_TBL[1][11] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_11;
  FWCOLOR_HP_TBL[1][12] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_12;
  FWCOLOR_HP_TBL[1][13] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_13;
  FWCOLOR_HP_TBL[1][14] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_14;
  FWCOLOR_HP_TBL[1][15] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_15;
  FWCOLOR_HP_TBL[1][16] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_16;
  FWCOLOR_HP_TBL[1][17] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_17;
  FWCOLOR_HP_TBL[1][18] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_18;
  FWCOLOR_HP_TBL[1][19] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_19;
  FWCOLOR_HP_TBL[1][20] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_20;
  FWCOLOR_HP_TBL[1][21] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_21;
  FWCOLOR_HP_TBL[1][22] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_22;
  FWCOLOR_HP_TBL[1][23] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_23;
  FWCOLOR_HP_TBL[1][24] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_24;
  FWCOLOR_HP_TBL[1][25] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_25;
  FWCOLOR_HP_TBL[1][26] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_26;
  FWCOLOR_HP_TBL[1][27] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_27;
  FWCOLOR_HP_TBL[1][28] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_28;
  FWCOLOR_HP_TBL[1][29] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_29;
  FWCOLOR_HP_TBL[1][30] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_30;
  FWCOLOR_HP_TBL[1][31] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_31;
  FWCOLOR_HP_TBL[1][32] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_32;
  FWCOLOR_HP_TBL[1][33] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_33;
  FWCOLOR_HP_TBL[1][34] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_34;
  FWCOLOR_HP_TBL[1][35] = SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_35;

  // Point3, Point4 not use
}

// Read 4 FWCOLOR Hue point table
MVOID Read_HP_TBL_DB(MUINT32 FWCOLOR_HP_TBL[2][36],
                     isp_fwcolor_Param const& rTBL_FWCOLOR) {
  FWCOLOR_HP_TBL[0][0] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_0;
  FWCOLOR_HP_TBL[0][1] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_1;
  FWCOLOR_HP_TBL[0][2] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_2;
  FWCOLOR_HP_TBL[0][3] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_3;
  FWCOLOR_HP_TBL[0][4] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_4;
  FWCOLOR_HP_TBL[0][5] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_5;
  FWCOLOR_HP_TBL[0][6] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_6;
  FWCOLOR_HP_TBL[0][7] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_7;
  FWCOLOR_HP_TBL[0][8] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_8;
  FWCOLOR_HP_TBL[0][9] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_9;
  FWCOLOR_HP_TBL[0][10] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_10;
  FWCOLOR_HP_TBL[0][11] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_11;
  FWCOLOR_HP_TBL[0][12] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_12;
  FWCOLOR_HP_TBL[0][13] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_13;
  FWCOLOR_HP_TBL[0][14] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_14;
  FWCOLOR_HP_TBL[0][15] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_15;
  FWCOLOR_HP_TBL[0][16] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_16;
  FWCOLOR_HP_TBL[0][17] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_17;
  FWCOLOR_HP_TBL[0][18] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_18;
  FWCOLOR_HP_TBL[0][19] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_19;
  FWCOLOR_HP_TBL[0][20] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_20;
  FWCOLOR_HP_TBL[0][21] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_21;
  FWCOLOR_HP_TBL[0][22] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_22;
  FWCOLOR_HP_TBL[0][23] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_23;
  FWCOLOR_HP_TBL[0][24] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_24;
  FWCOLOR_HP_TBL[0][25] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_25;
  FWCOLOR_HP_TBL[0][26] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_26;
  FWCOLOR_HP_TBL[0][27] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_27;
  FWCOLOR_HP_TBL[0][28] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_28;
  FWCOLOR_HP_TBL[0][29] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_29;
  FWCOLOR_HP_TBL[0][30] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_30;
  FWCOLOR_HP_TBL[0][31] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_31;
  FWCOLOR_HP_TBL[0][32] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_32;
  FWCOLOR_HP_TBL[0][33] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_33;
  FWCOLOR_HP_TBL[0][34] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_34;
  FWCOLOR_HP_TBL[0][35] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT1_HUE_35;

  FWCOLOR_HP_TBL[1][0] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_0;
  FWCOLOR_HP_TBL[1][1] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_1;
  FWCOLOR_HP_TBL[1][2] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_2;
  FWCOLOR_HP_TBL[1][3] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_3;
  FWCOLOR_HP_TBL[1][4] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_4;
  FWCOLOR_HP_TBL[1][5] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_5;
  FWCOLOR_HP_TBL[1][6] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_6;
  FWCOLOR_HP_TBL[1][7] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_7;
  FWCOLOR_HP_TBL[1][8] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_8;
  FWCOLOR_HP_TBL[1][9] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_9;
  FWCOLOR_HP_TBL[1][10] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_10;
  FWCOLOR_HP_TBL[1][11] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_11;
  FWCOLOR_HP_TBL[1][12] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_12;
  FWCOLOR_HP_TBL[1][13] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_13;
  FWCOLOR_HP_TBL[1][14] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_14;
  FWCOLOR_HP_TBL[1][15] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_15;
  FWCOLOR_HP_TBL[1][16] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_16;
  FWCOLOR_HP_TBL[1][17] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_17;
  FWCOLOR_HP_TBL[1][18] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_18;
  FWCOLOR_HP_TBL[1][19] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_19;
  FWCOLOR_HP_TBL[1][20] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_20;
  FWCOLOR_HP_TBL[1][21] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_21;
  FWCOLOR_HP_TBL[1][22] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_22;
  FWCOLOR_HP_TBL[1][23] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_23;
  FWCOLOR_HP_TBL[1][24] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_24;
  FWCOLOR_HP_TBL[1][25] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_25;
  FWCOLOR_HP_TBL[1][26] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_26;
  FWCOLOR_HP_TBL[1][27] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_27;
  FWCOLOR_HP_TBL[1][28] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_28;
  FWCOLOR_HP_TBL[1][29] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_29;
  FWCOLOR_HP_TBL[1][30] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_30;
  FWCOLOR_HP_TBL[1][31] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_31;
  FWCOLOR_HP_TBL[1][32] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_32;
  FWCOLOR_HP_TBL[1][33] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_33;
  FWCOLOR_HP_TBL[1][34] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_34;
  FWCOLOR_HP_TBL[1][35] = rTBL_FWCOLOR.FW_COLOR_HUE_POINT2_HUE_35;
}

// Assign Final_SAT_POINT from SmoothFWCOLORSAT previous
MVOID Read_SP_TBL_Prv(MUINT32 FWCOLOR_SP_TBL[4][36],
                      isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  // Point1
  FWCOLOR_SP_TBL[0][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_0;
  FWCOLOR_SP_TBL[0][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_1;
  FWCOLOR_SP_TBL[0][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_2;
  FWCOLOR_SP_TBL[0][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_3;
  FWCOLOR_SP_TBL[0][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_4;
  FWCOLOR_SP_TBL[0][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_5;
  FWCOLOR_SP_TBL[0][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_6;
  FWCOLOR_SP_TBL[0][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_7;
  FWCOLOR_SP_TBL[0][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_8;
  FWCOLOR_SP_TBL[0][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_9;
  FWCOLOR_SP_TBL[0][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_10;
  FWCOLOR_SP_TBL[0][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_11;
  FWCOLOR_SP_TBL[0][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_12;
  FWCOLOR_SP_TBL[0][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_13;
  FWCOLOR_SP_TBL[0][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_14;
  FWCOLOR_SP_TBL[0][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_15;
  FWCOLOR_SP_TBL[0][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_16;
  FWCOLOR_SP_TBL[0][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_17;
  FWCOLOR_SP_TBL[0][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_18;
  FWCOLOR_SP_TBL[0][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_19;
  FWCOLOR_SP_TBL[0][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_20;
  FWCOLOR_SP_TBL[0][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_21;
  FWCOLOR_SP_TBL[0][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_22;
  FWCOLOR_SP_TBL[0][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_23;
  FWCOLOR_SP_TBL[0][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_24;
  FWCOLOR_SP_TBL[0][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_25;
  FWCOLOR_SP_TBL[0][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_26;
  FWCOLOR_SP_TBL[0][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_27;
  FWCOLOR_SP_TBL[0][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_28;
  FWCOLOR_SP_TBL[0][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_29;
  FWCOLOR_SP_TBL[0][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_30;
  FWCOLOR_SP_TBL[0][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_31;
  FWCOLOR_SP_TBL[0][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_32;
  FWCOLOR_SP_TBL[0][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_33;
  FWCOLOR_SP_TBL[0][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_34;
  FWCOLOR_SP_TBL[0][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_35;

  // Point2
  FWCOLOR_SP_TBL[1][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_0;
  FWCOLOR_SP_TBL[1][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_1;
  FWCOLOR_SP_TBL[1][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_2;
  FWCOLOR_SP_TBL[1][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_3;
  FWCOLOR_SP_TBL[1][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_4;
  FWCOLOR_SP_TBL[1][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_5;
  FWCOLOR_SP_TBL[1][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_6;
  FWCOLOR_SP_TBL[1][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_7;
  FWCOLOR_SP_TBL[1][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_8;
  FWCOLOR_SP_TBL[1][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_9;
  FWCOLOR_SP_TBL[1][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_10;
  FWCOLOR_SP_TBL[1][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_11;
  FWCOLOR_SP_TBL[1][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_12;
  FWCOLOR_SP_TBL[1][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_13;
  FWCOLOR_SP_TBL[1][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_14;
  FWCOLOR_SP_TBL[1][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_15;
  FWCOLOR_SP_TBL[1][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_16;
  FWCOLOR_SP_TBL[1][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_17;
  FWCOLOR_SP_TBL[1][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_18;
  FWCOLOR_SP_TBL[1][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_19;
  FWCOLOR_SP_TBL[1][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_20;
  FWCOLOR_SP_TBL[1][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_21;
  FWCOLOR_SP_TBL[1][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_22;
  FWCOLOR_SP_TBL[1][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_23;
  FWCOLOR_SP_TBL[1][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_24;
  FWCOLOR_SP_TBL[1][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_25;
  FWCOLOR_SP_TBL[1][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_26;
  FWCOLOR_SP_TBL[1][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_27;
  FWCOLOR_SP_TBL[1][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_28;
  FWCOLOR_SP_TBL[1][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_29;
  FWCOLOR_SP_TBL[1][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_30;
  FWCOLOR_SP_TBL[1][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_31;
  FWCOLOR_SP_TBL[1][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_32;
  FWCOLOR_SP_TBL[1][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_33;
  FWCOLOR_SP_TBL[1][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_34;
  FWCOLOR_SP_TBL[1][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_35;

  // Point3
  FWCOLOR_SP_TBL[2][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_0;
  FWCOLOR_SP_TBL[2][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_1;
  FWCOLOR_SP_TBL[2][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_2;
  FWCOLOR_SP_TBL[2][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_3;
  FWCOLOR_SP_TBL[2][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_4;
  FWCOLOR_SP_TBL[2][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_5;
  FWCOLOR_SP_TBL[2][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_6;
  FWCOLOR_SP_TBL[2][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_7;
  FWCOLOR_SP_TBL[2][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_8;
  FWCOLOR_SP_TBL[2][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_9;
  FWCOLOR_SP_TBL[2][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_10;
  FWCOLOR_SP_TBL[2][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_11;
  FWCOLOR_SP_TBL[2][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_12;
  FWCOLOR_SP_TBL[2][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_13;
  FWCOLOR_SP_TBL[2][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_14;
  FWCOLOR_SP_TBL[2][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_15;
  FWCOLOR_SP_TBL[2][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_16;
  FWCOLOR_SP_TBL[2][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_17;
  FWCOLOR_SP_TBL[2][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_18;
  FWCOLOR_SP_TBL[2][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_19;
  FWCOLOR_SP_TBL[2][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_20;
  FWCOLOR_SP_TBL[2][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_21;
  FWCOLOR_SP_TBL[2][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_22;
  FWCOLOR_SP_TBL[2][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_23;
  FWCOLOR_SP_TBL[2][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_24;
  FWCOLOR_SP_TBL[2][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_25;
  FWCOLOR_SP_TBL[2][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_26;
  FWCOLOR_SP_TBL[2][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_27;
  FWCOLOR_SP_TBL[2][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_28;
  FWCOLOR_SP_TBL[2][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_29;
  FWCOLOR_SP_TBL[2][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_30;
  FWCOLOR_SP_TBL[2][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_31;
  FWCOLOR_SP_TBL[2][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_32;
  FWCOLOR_SP_TBL[2][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_33;
  FWCOLOR_SP_TBL[2][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_34;
  FWCOLOR_SP_TBL[2][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_35;

  // Point4
  FWCOLOR_SP_TBL[3][0] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_0;
  FWCOLOR_SP_TBL[3][1] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_1;
  FWCOLOR_SP_TBL[3][2] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_2;
  FWCOLOR_SP_TBL[3][3] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_3;
  FWCOLOR_SP_TBL[3][4] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_4;
  FWCOLOR_SP_TBL[3][5] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_5;
  FWCOLOR_SP_TBL[3][6] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_6;
  FWCOLOR_SP_TBL[3][7] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_7;
  FWCOLOR_SP_TBL[3][8] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_8;
  FWCOLOR_SP_TBL[3][9] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_9;
  FWCOLOR_SP_TBL[3][10] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_10;
  FWCOLOR_SP_TBL[3][11] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_11;
  FWCOLOR_SP_TBL[3][12] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_12;
  FWCOLOR_SP_TBL[3][13] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_13;
  FWCOLOR_SP_TBL[3][14] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_14;
  FWCOLOR_SP_TBL[3][15] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_15;
  FWCOLOR_SP_TBL[3][16] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_16;
  FWCOLOR_SP_TBL[3][17] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_17;
  FWCOLOR_SP_TBL[3][18] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_18;
  FWCOLOR_SP_TBL[3][19] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_19;
  FWCOLOR_SP_TBL[3][20] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_20;
  FWCOLOR_SP_TBL[3][21] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_21;
  FWCOLOR_SP_TBL[3][22] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_22;
  FWCOLOR_SP_TBL[3][23] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_23;
  FWCOLOR_SP_TBL[3][24] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_24;
  FWCOLOR_SP_TBL[3][25] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_25;
  FWCOLOR_SP_TBL[3][26] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_26;
  FWCOLOR_SP_TBL[3][27] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_27;
  FWCOLOR_SP_TBL[3][28] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_28;
  FWCOLOR_SP_TBL[3][29] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_29;
  FWCOLOR_SP_TBL[3][30] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_30;
  FWCOLOR_SP_TBL[3][31] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_31;
  FWCOLOR_SP_TBL[3][32] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_32;
  FWCOLOR_SP_TBL[3][33] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_33;
  FWCOLOR_SP_TBL[3][34] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_34;
  FWCOLOR_SP_TBL[3][35] = SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_35;
}

// Read 4 FWCOLORSAT Saturation point table
MVOID Read_SP_TBL_DB(MUINT32 FWCOLOR_SP_TBL[4][36],
                     isp_fwcolorsat_Param const& rTBL_FWCOLOR) {
  FWCOLOR_SP_TBL[0][0] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_0;
  FWCOLOR_SP_TBL[0][1] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_1;
  FWCOLOR_SP_TBL[0][2] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_2;
  FWCOLOR_SP_TBL[0][3] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_3;
  FWCOLOR_SP_TBL[0][4] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_4;
  FWCOLOR_SP_TBL[0][5] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_5;
  FWCOLOR_SP_TBL[0][6] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_6;
  FWCOLOR_SP_TBL[0][7] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_7;
  FWCOLOR_SP_TBL[0][8] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_8;
  FWCOLOR_SP_TBL[0][9] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_9;
  FWCOLOR_SP_TBL[0][10] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_10;
  FWCOLOR_SP_TBL[0][11] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_11;
  FWCOLOR_SP_TBL[0][12] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_12;
  FWCOLOR_SP_TBL[0][13] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_13;
  FWCOLOR_SP_TBL[0][14] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_14;
  FWCOLOR_SP_TBL[0][15] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_15;
  FWCOLOR_SP_TBL[0][16] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_16;
  FWCOLOR_SP_TBL[0][17] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_17;
  FWCOLOR_SP_TBL[0][18] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_18;
  FWCOLOR_SP_TBL[0][19] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_19;
  FWCOLOR_SP_TBL[0][20] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_20;
  FWCOLOR_SP_TBL[0][21] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_21;
  FWCOLOR_SP_TBL[0][22] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_22;
  FWCOLOR_SP_TBL[0][23] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_23;
  FWCOLOR_SP_TBL[0][24] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_24;
  FWCOLOR_SP_TBL[0][25] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_25;
  FWCOLOR_SP_TBL[0][26] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_26;
  FWCOLOR_SP_TBL[0][27] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_27;
  FWCOLOR_SP_TBL[0][28] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_28;
  FWCOLOR_SP_TBL[0][29] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_29;
  FWCOLOR_SP_TBL[0][30] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_30;
  FWCOLOR_SP_TBL[0][31] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_31;
  FWCOLOR_SP_TBL[0][32] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_32;
  FWCOLOR_SP_TBL[0][33] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_33;
  FWCOLOR_SP_TBL[0][34] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_34;
  FWCOLOR_SP_TBL[0][35] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT1_HUE_35;

  FWCOLOR_SP_TBL[1][0] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_0;
  FWCOLOR_SP_TBL[1][1] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_1;
  FWCOLOR_SP_TBL[1][2] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_2;
  FWCOLOR_SP_TBL[1][3] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_3;
  FWCOLOR_SP_TBL[1][4] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_4;
  FWCOLOR_SP_TBL[1][5] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_5;
  FWCOLOR_SP_TBL[1][6] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_6;
  FWCOLOR_SP_TBL[1][7] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_7;
  FWCOLOR_SP_TBL[1][8] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_8;
  FWCOLOR_SP_TBL[1][9] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_9;
  FWCOLOR_SP_TBL[1][10] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_10;
  FWCOLOR_SP_TBL[1][11] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_11;
  FWCOLOR_SP_TBL[1][12] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_12;
  FWCOLOR_SP_TBL[1][13] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_13;
  FWCOLOR_SP_TBL[1][14] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_14;
  FWCOLOR_SP_TBL[1][15] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_15;
  FWCOLOR_SP_TBL[1][16] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_16;
  FWCOLOR_SP_TBL[1][17] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_17;
  FWCOLOR_SP_TBL[1][18] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_18;
  FWCOLOR_SP_TBL[1][19] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_19;
  FWCOLOR_SP_TBL[1][20] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_20;
  FWCOLOR_SP_TBL[1][21] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_21;
  FWCOLOR_SP_TBL[1][22] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_22;
  FWCOLOR_SP_TBL[1][23] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_23;
  FWCOLOR_SP_TBL[1][24] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_24;
  FWCOLOR_SP_TBL[1][25] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_25;
  FWCOLOR_SP_TBL[1][26] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_26;
  FWCOLOR_SP_TBL[1][27] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_27;
  FWCOLOR_SP_TBL[1][28] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_28;
  FWCOLOR_SP_TBL[1][29] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_29;
  FWCOLOR_SP_TBL[1][30] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_30;
  FWCOLOR_SP_TBL[1][31] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_31;
  FWCOLOR_SP_TBL[1][32] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_32;
  FWCOLOR_SP_TBL[1][33] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_33;
  FWCOLOR_SP_TBL[1][34] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_34;
  FWCOLOR_SP_TBL[1][35] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT2_HUE_35;

  FWCOLOR_SP_TBL[2][0] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_0;
  FWCOLOR_SP_TBL[2][1] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_1;
  FWCOLOR_SP_TBL[2][2] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_2;
  FWCOLOR_SP_TBL[2][3] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_3;
  FWCOLOR_SP_TBL[2][4] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_4;
  FWCOLOR_SP_TBL[2][5] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_5;
  FWCOLOR_SP_TBL[2][6] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_6;
  FWCOLOR_SP_TBL[2][7] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_7;
  FWCOLOR_SP_TBL[2][8] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_8;
  FWCOLOR_SP_TBL[2][9] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_9;
  FWCOLOR_SP_TBL[2][10] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_10;
  FWCOLOR_SP_TBL[2][11] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_11;
  FWCOLOR_SP_TBL[2][12] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_12;
  FWCOLOR_SP_TBL[2][13] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_13;
  FWCOLOR_SP_TBL[2][14] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_14;
  FWCOLOR_SP_TBL[2][15] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_15;
  FWCOLOR_SP_TBL[2][16] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_16;
  FWCOLOR_SP_TBL[2][17] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_17;
  FWCOLOR_SP_TBL[2][18] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_18;
  FWCOLOR_SP_TBL[2][19] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_19;
  FWCOLOR_SP_TBL[2][20] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_20;
  FWCOLOR_SP_TBL[2][21] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_21;
  FWCOLOR_SP_TBL[2][22] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_22;
  FWCOLOR_SP_TBL[2][23] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_23;
  FWCOLOR_SP_TBL[2][24] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_24;
  FWCOLOR_SP_TBL[2][25] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_25;
  FWCOLOR_SP_TBL[2][26] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_26;
  FWCOLOR_SP_TBL[2][27] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_27;
  FWCOLOR_SP_TBL[2][28] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_28;
  FWCOLOR_SP_TBL[2][29] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_29;
  FWCOLOR_SP_TBL[2][30] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_30;
  FWCOLOR_SP_TBL[2][31] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_31;
  FWCOLOR_SP_TBL[2][32] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_32;
  FWCOLOR_SP_TBL[2][33] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_33;
  FWCOLOR_SP_TBL[2][34] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_34;
  FWCOLOR_SP_TBL[2][35] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT3_HUE_35;

  FWCOLOR_SP_TBL[3][0] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_0;
  FWCOLOR_SP_TBL[3][1] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_1;
  FWCOLOR_SP_TBL[3][2] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_2;
  FWCOLOR_SP_TBL[3][3] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_3;
  FWCOLOR_SP_TBL[3][4] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_4;
  FWCOLOR_SP_TBL[3][5] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_5;
  FWCOLOR_SP_TBL[3][6] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_6;
  FWCOLOR_SP_TBL[3][7] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_7;
  FWCOLOR_SP_TBL[3][8] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_8;
  FWCOLOR_SP_TBL[3][9] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_9;
  FWCOLOR_SP_TBL[3][10] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_10;
  FWCOLOR_SP_TBL[3][11] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_11;
  FWCOLOR_SP_TBL[3][12] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_12;
  FWCOLOR_SP_TBL[3][13] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_13;
  FWCOLOR_SP_TBL[3][14] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_14;
  FWCOLOR_SP_TBL[3][15] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_15;
  FWCOLOR_SP_TBL[3][16] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_16;
  FWCOLOR_SP_TBL[3][17] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_17;
  FWCOLOR_SP_TBL[3][18] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_18;
  FWCOLOR_SP_TBL[3][19] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_19;
  FWCOLOR_SP_TBL[3][20] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_20;
  FWCOLOR_SP_TBL[3][21] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_21;
  FWCOLOR_SP_TBL[3][22] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_22;
  FWCOLOR_SP_TBL[3][23] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_23;
  FWCOLOR_SP_TBL[3][24] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_24;
  FWCOLOR_SP_TBL[3][25] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_25;
  FWCOLOR_SP_TBL[3][26] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_26;
  FWCOLOR_SP_TBL[3][27] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_27;
  FWCOLOR_SP_TBL[3][28] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_28;
  FWCOLOR_SP_TBL[3][29] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_29;
  FWCOLOR_SP_TBL[3][30] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_30;
  FWCOLOR_SP_TBL[3][31] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_31;
  FWCOLOR_SP_TBL[3][32] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_32;
  FWCOLOR_SP_TBL[3][33] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_33;
  FWCOLOR_SP_TBL[3][34] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_34;
  FWCOLOR_SP_TBL[3][35] = rTBL_FWCOLOR.FW_COLOR_SAT_POINT4_HUE_35;

  // SAT_POINT5 currently not use
}
// Write 4 FWCOLOR Hue gain table
MVOID Write_HG_TBL_DB(MUINT32 FWCOLOR_H_TBL[5][36],
                      isp_fwcolor_Param& SmoothFWCOLOR) {
  // Gain1
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_0 = FWCOLOR_H_TBL[0][0];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_1 = FWCOLOR_H_TBL[0][1];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_2 = FWCOLOR_H_TBL[0][2];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_3 = FWCOLOR_H_TBL[0][3];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_4 = FWCOLOR_H_TBL[0][4];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_5 = FWCOLOR_H_TBL[0][5];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_6 = FWCOLOR_H_TBL[0][6];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_7 = FWCOLOR_H_TBL[0][7];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_8 = FWCOLOR_H_TBL[0][8];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_9 = FWCOLOR_H_TBL[0][9];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_10 = FWCOLOR_H_TBL[0][10];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_11 = FWCOLOR_H_TBL[0][11];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_12 = FWCOLOR_H_TBL[0][12];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_13 = FWCOLOR_H_TBL[0][13];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_14 = FWCOLOR_H_TBL[0][14];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_15 = FWCOLOR_H_TBL[0][15];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_16 = FWCOLOR_H_TBL[0][16];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_17 = FWCOLOR_H_TBL[0][17];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_18 = FWCOLOR_H_TBL[0][18];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_19 = FWCOLOR_H_TBL[0][19];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_20 = FWCOLOR_H_TBL[0][20];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_21 = FWCOLOR_H_TBL[0][21];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_22 = FWCOLOR_H_TBL[0][22];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_23 = FWCOLOR_H_TBL[0][23];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_24 = FWCOLOR_H_TBL[0][24];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_25 = FWCOLOR_H_TBL[0][25];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_26 = FWCOLOR_H_TBL[0][26];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_27 = FWCOLOR_H_TBL[0][27];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_28 = FWCOLOR_H_TBL[0][28];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_29 = FWCOLOR_H_TBL[0][29];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_30 = FWCOLOR_H_TBL[0][30];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_31 = FWCOLOR_H_TBL[0][31];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_32 = FWCOLOR_H_TBL[0][32];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_33 = FWCOLOR_H_TBL[0][33];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_34 = FWCOLOR_H_TBL[0][34];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_35 = FWCOLOR_H_TBL[0][35];

  // Gain2
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_0 = FWCOLOR_H_TBL[1][0];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_1 = FWCOLOR_H_TBL[1][1];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_2 = FWCOLOR_H_TBL[1][2];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_3 = FWCOLOR_H_TBL[1][3];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_4 = FWCOLOR_H_TBL[1][4];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_5 = FWCOLOR_H_TBL[1][5];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_6 = FWCOLOR_H_TBL[1][6];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_7 = FWCOLOR_H_TBL[1][7];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_8 = FWCOLOR_H_TBL[1][8];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_9 = FWCOLOR_H_TBL[1][9];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_10 = FWCOLOR_H_TBL[1][10];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_11 = FWCOLOR_H_TBL[1][11];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_12 = FWCOLOR_H_TBL[1][12];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_13 = FWCOLOR_H_TBL[1][13];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_14 = FWCOLOR_H_TBL[1][14];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_15 = FWCOLOR_H_TBL[1][15];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_16 = FWCOLOR_H_TBL[1][16];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_17 = FWCOLOR_H_TBL[1][17];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_18 = FWCOLOR_H_TBL[1][18];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_19 = FWCOLOR_H_TBL[1][19];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_20 = FWCOLOR_H_TBL[1][20];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_21 = FWCOLOR_H_TBL[1][21];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_22 = FWCOLOR_H_TBL[1][22];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_23 = FWCOLOR_H_TBL[1][23];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_24 = FWCOLOR_H_TBL[1][24];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_25 = FWCOLOR_H_TBL[1][25];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_26 = FWCOLOR_H_TBL[1][26];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_27 = FWCOLOR_H_TBL[1][27];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_28 = FWCOLOR_H_TBL[1][28];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_29 = FWCOLOR_H_TBL[1][29];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_30 = FWCOLOR_H_TBL[1][30];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_31 = FWCOLOR_H_TBL[1][31];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_32 = FWCOLOR_H_TBL[1][32];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_33 = FWCOLOR_H_TBL[1][33];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_34 = FWCOLOR_H_TBL[1][34];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_35 = FWCOLOR_H_TBL[1][35];

  // Gain3
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_0 = FWCOLOR_H_TBL[2][0];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_1 = FWCOLOR_H_TBL[2][1];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_2 = FWCOLOR_H_TBL[2][2];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_3 = FWCOLOR_H_TBL[2][3];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_4 = FWCOLOR_H_TBL[2][4];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_5 = FWCOLOR_H_TBL[2][5];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_6 = FWCOLOR_H_TBL[2][6];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_7 = FWCOLOR_H_TBL[2][7];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_8 = FWCOLOR_H_TBL[2][8];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_9 = FWCOLOR_H_TBL[2][9];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_10 = FWCOLOR_H_TBL[2][10];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_11 = FWCOLOR_H_TBL[2][11];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_12 = FWCOLOR_H_TBL[2][12];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_13 = FWCOLOR_H_TBL[2][13];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_14 = FWCOLOR_H_TBL[2][14];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_15 = FWCOLOR_H_TBL[2][15];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_16 = FWCOLOR_H_TBL[2][16];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_17 = FWCOLOR_H_TBL[2][17];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_18 = FWCOLOR_H_TBL[2][18];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_19 = FWCOLOR_H_TBL[2][19];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_20 = FWCOLOR_H_TBL[2][20];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_21 = FWCOLOR_H_TBL[2][21];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_22 = FWCOLOR_H_TBL[2][22];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_23 = FWCOLOR_H_TBL[2][23];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_24 = FWCOLOR_H_TBL[2][24];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_25 = FWCOLOR_H_TBL[2][25];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_26 = FWCOLOR_H_TBL[2][26];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_27 = FWCOLOR_H_TBL[2][27];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_28 = FWCOLOR_H_TBL[2][28];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_29 = FWCOLOR_H_TBL[2][29];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_30 = FWCOLOR_H_TBL[2][30];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_31 = FWCOLOR_H_TBL[2][31];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_32 = FWCOLOR_H_TBL[2][32];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_33 = FWCOLOR_H_TBL[2][33];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_34 = FWCOLOR_H_TBL[2][34];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_35 = FWCOLOR_H_TBL[2][35];

  // Gain4
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_0 = FWCOLOR_H_TBL[3][0];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_1 = FWCOLOR_H_TBL[3][1];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_2 = FWCOLOR_H_TBL[3][2];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_3 = FWCOLOR_H_TBL[3][3];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_4 = FWCOLOR_H_TBL[3][4];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_5 = FWCOLOR_H_TBL[3][5];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_6 = FWCOLOR_H_TBL[3][6];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_7 = FWCOLOR_H_TBL[3][7];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_8 = FWCOLOR_H_TBL[3][8];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_9 = FWCOLOR_H_TBL[3][9];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_10 = FWCOLOR_H_TBL[3][10];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_11 = FWCOLOR_H_TBL[3][11];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_12 = FWCOLOR_H_TBL[3][12];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_13 = FWCOLOR_H_TBL[3][13];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_14 = FWCOLOR_H_TBL[3][14];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_15 = FWCOLOR_H_TBL[3][15];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_16 = FWCOLOR_H_TBL[3][16];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_17 = FWCOLOR_H_TBL[3][17];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_18 = FWCOLOR_H_TBL[3][18];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_19 = FWCOLOR_H_TBL[3][19];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_20 = FWCOLOR_H_TBL[3][20];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_21 = FWCOLOR_H_TBL[3][21];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_22 = FWCOLOR_H_TBL[3][22];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_23 = FWCOLOR_H_TBL[3][23];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_24 = FWCOLOR_H_TBL[3][24];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_25 = FWCOLOR_H_TBL[3][25];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_26 = FWCOLOR_H_TBL[3][26];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_27 = FWCOLOR_H_TBL[3][27];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_28 = FWCOLOR_H_TBL[3][28];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_29 = FWCOLOR_H_TBL[3][29];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_30 = FWCOLOR_H_TBL[3][30];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_31 = FWCOLOR_H_TBL[3][31];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_32 = FWCOLOR_H_TBL[3][32];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_33 = FWCOLOR_H_TBL[3][33];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_34 = FWCOLOR_H_TBL[3][34];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_35 = FWCOLOR_H_TBL[3][35];

  // Gain5
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_0 = FWCOLOR_H_TBL[4][0];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_1 = FWCOLOR_H_TBL[4][1];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_2 = FWCOLOR_H_TBL[4][2];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_3 = FWCOLOR_H_TBL[4][3];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_4 = FWCOLOR_H_TBL[4][4];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_5 = FWCOLOR_H_TBL[4][5];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_6 = FWCOLOR_H_TBL[4][6];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_7 = FWCOLOR_H_TBL[4][7];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_8 = FWCOLOR_H_TBL[4][8];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_9 = FWCOLOR_H_TBL[4][9];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_10 = FWCOLOR_H_TBL[4][10];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_11 = FWCOLOR_H_TBL[4][11];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_12 = FWCOLOR_H_TBL[4][12];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_13 = FWCOLOR_H_TBL[4][13];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_14 = FWCOLOR_H_TBL[4][14];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_15 = FWCOLOR_H_TBL[4][15];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_16 = FWCOLOR_H_TBL[4][16];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_17 = FWCOLOR_H_TBL[4][17];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_18 = FWCOLOR_H_TBL[4][18];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_19 = FWCOLOR_H_TBL[4][19];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_20 = FWCOLOR_H_TBL[4][20];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_21 = FWCOLOR_H_TBL[4][21];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_22 = FWCOLOR_H_TBL[4][22];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_23 = FWCOLOR_H_TBL[4][23];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_24 = FWCOLOR_H_TBL[4][24];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_25 = FWCOLOR_H_TBL[4][25];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_26 = FWCOLOR_H_TBL[4][26];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_27 = FWCOLOR_H_TBL[4][27];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_28 = FWCOLOR_H_TBL[4][28];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_29 = FWCOLOR_H_TBL[4][29];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_30 = FWCOLOR_H_TBL[4][30];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_31 = FWCOLOR_H_TBL[4][31];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_32 = FWCOLOR_H_TBL[4][32];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_33 = FWCOLOR_H_TBL[4][33];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_34 = FWCOLOR_H_TBL[4][34];
  SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_35 = FWCOLOR_H_TBL[4][35];
}

// Write Final FWCOLORSAT Saturation gain 0~12 table to db
MVOID Write_SG_TBL_DB(MUINT32 FWCOLOR_S_TBL[15][36],
                      isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  // Gain1
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_0 = FWCOLOR_S_TBL[0][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_1 = FWCOLOR_S_TBL[0][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_2 = FWCOLOR_S_TBL[0][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_3 = FWCOLOR_S_TBL[0][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_4 = FWCOLOR_S_TBL[0][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_5 = FWCOLOR_S_TBL[0][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_6 = FWCOLOR_S_TBL[0][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_7 = FWCOLOR_S_TBL[0][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_8 = FWCOLOR_S_TBL[0][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_9 = FWCOLOR_S_TBL[0][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_10 = FWCOLOR_S_TBL[0][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_11 = FWCOLOR_S_TBL[0][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_12 = FWCOLOR_S_TBL[0][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_13 = FWCOLOR_S_TBL[0][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_14 = FWCOLOR_S_TBL[0][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_15 = FWCOLOR_S_TBL[0][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_16 = FWCOLOR_S_TBL[0][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_17 = FWCOLOR_S_TBL[0][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_18 = FWCOLOR_S_TBL[0][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_19 = FWCOLOR_S_TBL[0][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_20 = FWCOLOR_S_TBL[0][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_21 = FWCOLOR_S_TBL[0][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_22 = FWCOLOR_S_TBL[0][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_23 = FWCOLOR_S_TBL[0][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_24 = FWCOLOR_S_TBL[0][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_25 = FWCOLOR_S_TBL[0][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_26 = FWCOLOR_S_TBL[0][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_27 = FWCOLOR_S_TBL[0][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_28 = FWCOLOR_S_TBL[0][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_29 = FWCOLOR_S_TBL[0][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_30 = FWCOLOR_S_TBL[0][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_31 = FWCOLOR_S_TBL[0][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_32 = FWCOLOR_S_TBL[0][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_33 = FWCOLOR_S_TBL[0][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_34 = FWCOLOR_S_TBL[0][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_35 = FWCOLOR_S_TBL[0][35];

  // Gain2
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_0 = FWCOLOR_S_TBL[1][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_1 = FWCOLOR_S_TBL[1][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_2 = FWCOLOR_S_TBL[1][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_3 = FWCOLOR_S_TBL[1][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_4 = FWCOLOR_S_TBL[1][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_5 = FWCOLOR_S_TBL[1][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_6 = FWCOLOR_S_TBL[1][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_7 = FWCOLOR_S_TBL[1][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_8 = FWCOLOR_S_TBL[1][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_9 = FWCOLOR_S_TBL[1][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_10 = FWCOLOR_S_TBL[1][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_11 = FWCOLOR_S_TBL[1][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_12 = FWCOLOR_S_TBL[1][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_13 = FWCOLOR_S_TBL[1][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_14 = FWCOLOR_S_TBL[1][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_15 = FWCOLOR_S_TBL[1][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_16 = FWCOLOR_S_TBL[1][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_17 = FWCOLOR_S_TBL[1][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_18 = FWCOLOR_S_TBL[1][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_19 = FWCOLOR_S_TBL[1][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_20 = FWCOLOR_S_TBL[1][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_21 = FWCOLOR_S_TBL[1][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_22 = FWCOLOR_S_TBL[1][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_23 = FWCOLOR_S_TBL[1][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_24 = FWCOLOR_S_TBL[1][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_25 = FWCOLOR_S_TBL[1][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_26 = FWCOLOR_S_TBL[1][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_27 = FWCOLOR_S_TBL[1][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_28 = FWCOLOR_S_TBL[1][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_29 = FWCOLOR_S_TBL[1][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_30 = FWCOLOR_S_TBL[1][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_31 = FWCOLOR_S_TBL[1][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_32 = FWCOLOR_S_TBL[1][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_33 = FWCOLOR_S_TBL[1][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_34 = FWCOLOR_S_TBL[1][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_35 = FWCOLOR_S_TBL[1][35];

  // Gain3
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_0 = FWCOLOR_S_TBL[2][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_1 = FWCOLOR_S_TBL[2][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_2 = FWCOLOR_S_TBL[2][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_3 = FWCOLOR_S_TBL[2][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_4 = FWCOLOR_S_TBL[2][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_5 = FWCOLOR_S_TBL[2][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_6 = FWCOLOR_S_TBL[2][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_7 = FWCOLOR_S_TBL[2][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_8 = FWCOLOR_S_TBL[2][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_9 = FWCOLOR_S_TBL[2][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_10 = FWCOLOR_S_TBL[2][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_11 = FWCOLOR_S_TBL[2][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_12 = FWCOLOR_S_TBL[2][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_13 = FWCOLOR_S_TBL[2][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_14 = FWCOLOR_S_TBL[2][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_15 = FWCOLOR_S_TBL[2][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_16 = FWCOLOR_S_TBL[2][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_17 = FWCOLOR_S_TBL[2][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_18 = FWCOLOR_S_TBL[2][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_19 = FWCOLOR_S_TBL[2][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_20 = FWCOLOR_S_TBL[2][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_21 = FWCOLOR_S_TBL[2][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_22 = FWCOLOR_S_TBL[2][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_23 = FWCOLOR_S_TBL[2][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_24 = FWCOLOR_S_TBL[2][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_25 = FWCOLOR_S_TBL[2][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_26 = FWCOLOR_S_TBL[2][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_27 = FWCOLOR_S_TBL[2][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_28 = FWCOLOR_S_TBL[2][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_29 = FWCOLOR_S_TBL[2][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_30 = FWCOLOR_S_TBL[2][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_31 = FWCOLOR_S_TBL[2][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_32 = FWCOLOR_S_TBL[2][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_33 = FWCOLOR_S_TBL[2][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_34 = FWCOLOR_S_TBL[2][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_35 = FWCOLOR_S_TBL[2][35];

  // Gain4
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_0 = FWCOLOR_S_TBL[3][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_1 = FWCOLOR_S_TBL[3][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_2 = FWCOLOR_S_TBL[3][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_3 = FWCOLOR_S_TBL[3][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_4 = FWCOLOR_S_TBL[3][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_5 = FWCOLOR_S_TBL[3][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_6 = FWCOLOR_S_TBL[3][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_7 = FWCOLOR_S_TBL[3][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_8 = FWCOLOR_S_TBL[3][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_9 = FWCOLOR_S_TBL[3][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_10 = FWCOLOR_S_TBL[3][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_11 = FWCOLOR_S_TBL[3][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_12 = FWCOLOR_S_TBL[3][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_13 = FWCOLOR_S_TBL[3][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_14 = FWCOLOR_S_TBL[3][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_15 = FWCOLOR_S_TBL[3][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_16 = FWCOLOR_S_TBL[3][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_17 = FWCOLOR_S_TBL[3][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_18 = FWCOLOR_S_TBL[3][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_19 = FWCOLOR_S_TBL[3][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_20 = FWCOLOR_S_TBL[3][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_21 = FWCOLOR_S_TBL[3][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_22 = FWCOLOR_S_TBL[3][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_23 = FWCOLOR_S_TBL[3][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_24 = FWCOLOR_S_TBL[3][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_25 = FWCOLOR_S_TBL[3][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_26 = FWCOLOR_S_TBL[3][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_27 = FWCOLOR_S_TBL[3][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_28 = FWCOLOR_S_TBL[3][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_29 = FWCOLOR_S_TBL[3][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_30 = FWCOLOR_S_TBL[3][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_31 = FWCOLOR_S_TBL[3][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_32 = FWCOLOR_S_TBL[3][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_33 = FWCOLOR_S_TBL[3][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_34 = FWCOLOR_S_TBL[3][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_35 = FWCOLOR_S_TBL[3][35];

  // Gain5
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_0 = FWCOLOR_S_TBL[4][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_1 = FWCOLOR_S_TBL[4][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_2 = FWCOLOR_S_TBL[4][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_3 = FWCOLOR_S_TBL[4][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_4 = FWCOLOR_S_TBL[4][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_5 = FWCOLOR_S_TBL[4][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_6 = FWCOLOR_S_TBL[4][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_7 = FWCOLOR_S_TBL[4][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_8 = FWCOLOR_S_TBL[4][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_9 = FWCOLOR_S_TBL[4][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_10 = FWCOLOR_S_TBL[4][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_11 = FWCOLOR_S_TBL[4][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_12 = FWCOLOR_S_TBL[4][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_13 = FWCOLOR_S_TBL[4][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_14 = FWCOLOR_S_TBL[4][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_15 = FWCOLOR_S_TBL[4][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_16 = FWCOLOR_S_TBL[4][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_17 = FWCOLOR_S_TBL[4][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_18 = FWCOLOR_S_TBL[4][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_19 = FWCOLOR_S_TBL[4][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_20 = FWCOLOR_S_TBL[4][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_21 = FWCOLOR_S_TBL[4][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_22 = FWCOLOR_S_TBL[4][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_23 = FWCOLOR_S_TBL[4][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_24 = FWCOLOR_S_TBL[4][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_25 = FWCOLOR_S_TBL[4][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_26 = FWCOLOR_S_TBL[4][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_27 = FWCOLOR_S_TBL[4][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_28 = FWCOLOR_S_TBL[4][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_29 = FWCOLOR_S_TBL[4][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_30 = FWCOLOR_S_TBL[4][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_31 = FWCOLOR_S_TBL[4][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_32 = FWCOLOR_S_TBL[4][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_33 = FWCOLOR_S_TBL[4][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_34 = FWCOLOR_S_TBL[4][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_35 = FWCOLOR_S_TBL[4][35];

  // Gain6
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_0 = FWCOLOR_S_TBL[5][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_1 = FWCOLOR_S_TBL[5][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_2 = FWCOLOR_S_TBL[5][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_3 = FWCOLOR_S_TBL[5][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_4 = FWCOLOR_S_TBL[5][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_5 = FWCOLOR_S_TBL[5][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_6 = FWCOLOR_S_TBL[5][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_7 = FWCOLOR_S_TBL[5][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_8 = FWCOLOR_S_TBL[5][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_9 = FWCOLOR_S_TBL[5][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_10 = FWCOLOR_S_TBL[5][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_11 = FWCOLOR_S_TBL[5][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_12 = FWCOLOR_S_TBL[5][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_13 = FWCOLOR_S_TBL[5][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_14 = FWCOLOR_S_TBL[5][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_15 = FWCOLOR_S_TBL[5][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_16 = FWCOLOR_S_TBL[5][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_17 = FWCOLOR_S_TBL[5][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_18 = FWCOLOR_S_TBL[5][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_19 = FWCOLOR_S_TBL[5][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_20 = FWCOLOR_S_TBL[5][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_21 = FWCOLOR_S_TBL[5][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_22 = FWCOLOR_S_TBL[5][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_23 = FWCOLOR_S_TBL[5][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_24 = FWCOLOR_S_TBL[5][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_25 = FWCOLOR_S_TBL[5][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_26 = FWCOLOR_S_TBL[5][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_27 = FWCOLOR_S_TBL[5][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_28 = FWCOLOR_S_TBL[5][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_29 = FWCOLOR_S_TBL[5][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_30 = FWCOLOR_S_TBL[5][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_31 = FWCOLOR_S_TBL[5][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_32 = FWCOLOR_S_TBL[5][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_33 = FWCOLOR_S_TBL[5][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_34 = FWCOLOR_S_TBL[5][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_35 = FWCOLOR_S_TBL[5][35];

  // Gain7
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_0 = FWCOLOR_S_TBL[6][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_1 = FWCOLOR_S_TBL[6][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_2 = FWCOLOR_S_TBL[6][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_3 = FWCOLOR_S_TBL[6][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_4 = FWCOLOR_S_TBL[6][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_5 = FWCOLOR_S_TBL[6][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_6 = FWCOLOR_S_TBL[6][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_7 = FWCOLOR_S_TBL[6][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_8 = FWCOLOR_S_TBL[6][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_9 = FWCOLOR_S_TBL[6][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_10 = FWCOLOR_S_TBL[6][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_11 = FWCOLOR_S_TBL[6][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_12 = FWCOLOR_S_TBL[6][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_13 = FWCOLOR_S_TBL[6][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_14 = FWCOLOR_S_TBL[6][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_15 = FWCOLOR_S_TBL[6][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_16 = FWCOLOR_S_TBL[6][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_17 = FWCOLOR_S_TBL[6][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_18 = FWCOLOR_S_TBL[6][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_19 = FWCOLOR_S_TBL[6][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_20 = FWCOLOR_S_TBL[6][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_21 = FWCOLOR_S_TBL[6][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_22 = FWCOLOR_S_TBL[6][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_23 = FWCOLOR_S_TBL[6][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_24 = FWCOLOR_S_TBL[6][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_25 = FWCOLOR_S_TBL[6][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_26 = FWCOLOR_S_TBL[6][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_27 = FWCOLOR_S_TBL[6][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_28 = FWCOLOR_S_TBL[6][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_29 = FWCOLOR_S_TBL[6][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_30 = FWCOLOR_S_TBL[6][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_31 = FWCOLOR_S_TBL[6][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_32 = FWCOLOR_S_TBL[6][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_33 = FWCOLOR_S_TBL[6][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_34 = FWCOLOR_S_TBL[6][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_35 = FWCOLOR_S_TBL[6][35];

  // Gain8
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_0 = FWCOLOR_S_TBL[7][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_1 = FWCOLOR_S_TBL[7][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_2 = FWCOLOR_S_TBL[7][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_3 = FWCOLOR_S_TBL[7][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_4 = FWCOLOR_S_TBL[7][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_5 = FWCOLOR_S_TBL[7][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_6 = FWCOLOR_S_TBL[7][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_7 = FWCOLOR_S_TBL[7][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_8 = FWCOLOR_S_TBL[7][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_9 = FWCOLOR_S_TBL[7][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_10 = FWCOLOR_S_TBL[7][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_11 = FWCOLOR_S_TBL[7][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_12 = FWCOLOR_S_TBL[7][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_13 = FWCOLOR_S_TBL[7][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_14 = FWCOLOR_S_TBL[7][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_15 = FWCOLOR_S_TBL[7][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_16 = FWCOLOR_S_TBL[7][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_17 = FWCOLOR_S_TBL[7][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_18 = FWCOLOR_S_TBL[7][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_19 = FWCOLOR_S_TBL[7][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_20 = FWCOLOR_S_TBL[7][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_21 = FWCOLOR_S_TBL[7][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_22 = FWCOLOR_S_TBL[7][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_23 = FWCOLOR_S_TBL[7][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_24 = FWCOLOR_S_TBL[7][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_25 = FWCOLOR_S_TBL[7][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_26 = FWCOLOR_S_TBL[7][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_27 = FWCOLOR_S_TBL[7][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_28 = FWCOLOR_S_TBL[7][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_29 = FWCOLOR_S_TBL[7][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_30 = FWCOLOR_S_TBL[7][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_31 = FWCOLOR_S_TBL[7][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_32 = FWCOLOR_S_TBL[7][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_33 = FWCOLOR_S_TBL[7][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_34 = FWCOLOR_S_TBL[7][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_35 = FWCOLOR_S_TBL[7][35];

  // Gain9
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_0 = FWCOLOR_S_TBL[8][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_1 = FWCOLOR_S_TBL[8][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_2 = FWCOLOR_S_TBL[8][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_3 = FWCOLOR_S_TBL[8][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_4 = FWCOLOR_S_TBL[8][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_5 = FWCOLOR_S_TBL[8][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_6 = FWCOLOR_S_TBL[8][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_7 = FWCOLOR_S_TBL[8][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_8 = FWCOLOR_S_TBL[8][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_9 = FWCOLOR_S_TBL[8][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_10 = FWCOLOR_S_TBL[8][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_11 = FWCOLOR_S_TBL[8][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_12 = FWCOLOR_S_TBL[8][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_13 = FWCOLOR_S_TBL[8][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_14 = FWCOLOR_S_TBL[8][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_15 = FWCOLOR_S_TBL[8][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_16 = FWCOLOR_S_TBL[8][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_17 = FWCOLOR_S_TBL[8][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_18 = FWCOLOR_S_TBL[8][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_19 = FWCOLOR_S_TBL[8][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_20 = FWCOLOR_S_TBL[8][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_21 = FWCOLOR_S_TBL[8][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_22 = FWCOLOR_S_TBL[8][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_23 = FWCOLOR_S_TBL[8][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_24 = FWCOLOR_S_TBL[8][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_25 = FWCOLOR_S_TBL[8][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_26 = FWCOLOR_S_TBL[8][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_27 = FWCOLOR_S_TBL[8][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_28 = FWCOLOR_S_TBL[8][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_29 = FWCOLOR_S_TBL[8][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_30 = FWCOLOR_S_TBL[8][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_31 = FWCOLOR_S_TBL[8][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_32 = FWCOLOR_S_TBL[8][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_33 = FWCOLOR_S_TBL[8][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_34 = FWCOLOR_S_TBL[8][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_35 = FWCOLOR_S_TBL[8][35];

  // Gain10
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_0 = FWCOLOR_S_TBL[9][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_1 = FWCOLOR_S_TBL[9][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_2 = FWCOLOR_S_TBL[9][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_3 = FWCOLOR_S_TBL[9][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_4 = FWCOLOR_S_TBL[9][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_5 = FWCOLOR_S_TBL[9][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_6 = FWCOLOR_S_TBL[9][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_7 = FWCOLOR_S_TBL[9][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_8 = FWCOLOR_S_TBL[9][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_9 = FWCOLOR_S_TBL[9][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_10 = FWCOLOR_S_TBL[9][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_11 = FWCOLOR_S_TBL[9][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_12 = FWCOLOR_S_TBL[9][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_13 = FWCOLOR_S_TBL[9][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_14 = FWCOLOR_S_TBL[9][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_15 = FWCOLOR_S_TBL[9][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_16 = FWCOLOR_S_TBL[9][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_17 = FWCOLOR_S_TBL[9][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_18 = FWCOLOR_S_TBL[9][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_19 = FWCOLOR_S_TBL[9][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_20 = FWCOLOR_S_TBL[9][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_21 = FWCOLOR_S_TBL[9][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_22 = FWCOLOR_S_TBL[9][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_23 = FWCOLOR_S_TBL[9][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_24 = FWCOLOR_S_TBL[9][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_25 = FWCOLOR_S_TBL[9][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_26 = FWCOLOR_S_TBL[9][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_27 = FWCOLOR_S_TBL[9][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_28 = FWCOLOR_S_TBL[9][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_29 = FWCOLOR_S_TBL[9][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_30 = FWCOLOR_S_TBL[9][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_31 = FWCOLOR_S_TBL[9][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_32 = FWCOLOR_S_TBL[9][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_33 = FWCOLOR_S_TBL[9][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_34 = FWCOLOR_S_TBL[9][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_35 = FWCOLOR_S_TBL[9][35];

  // Gain11
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_0 = FWCOLOR_S_TBL[10][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_1 = FWCOLOR_S_TBL[10][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_2 = FWCOLOR_S_TBL[10][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_3 = FWCOLOR_S_TBL[10][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_4 = FWCOLOR_S_TBL[10][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_5 = FWCOLOR_S_TBL[10][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_6 = FWCOLOR_S_TBL[10][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_7 = FWCOLOR_S_TBL[10][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_8 = FWCOLOR_S_TBL[10][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_9 = FWCOLOR_S_TBL[10][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_10 = FWCOLOR_S_TBL[10][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_11 = FWCOLOR_S_TBL[10][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_12 = FWCOLOR_S_TBL[10][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_13 = FWCOLOR_S_TBL[10][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_14 = FWCOLOR_S_TBL[10][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_15 = FWCOLOR_S_TBL[10][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_16 = FWCOLOR_S_TBL[10][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_17 = FWCOLOR_S_TBL[10][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_18 = FWCOLOR_S_TBL[10][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_19 = FWCOLOR_S_TBL[10][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_20 = FWCOLOR_S_TBL[10][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_21 = FWCOLOR_S_TBL[10][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_22 = FWCOLOR_S_TBL[10][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_23 = FWCOLOR_S_TBL[10][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_24 = FWCOLOR_S_TBL[10][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_25 = FWCOLOR_S_TBL[10][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_26 = FWCOLOR_S_TBL[10][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_27 = FWCOLOR_S_TBL[10][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_28 = FWCOLOR_S_TBL[10][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_29 = FWCOLOR_S_TBL[10][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_30 = FWCOLOR_S_TBL[10][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_31 = FWCOLOR_S_TBL[10][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_32 = FWCOLOR_S_TBL[10][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_33 = FWCOLOR_S_TBL[10][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_34 = FWCOLOR_S_TBL[10][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_35 = FWCOLOR_S_TBL[10][35];

  // Gain12
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_0 = FWCOLOR_S_TBL[11][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_1 = FWCOLOR_S_TBL[11][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_2 = FWCOLOR_S_TBL[11][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_3 = FWCOLOR_S_TBL[11][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_4 = FWCOLOR_S_TBL[11][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_5 = FWCOLOR_S_TBL[11][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_6 = FWCOLOR_S_TBL[11][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_7 = FWCOLOR_S_TBL[11][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_8 = FWCOLOR_S_TBL[11][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_9 = FWCOLOR_S_TBL[11][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_10 = FWCOLOR_S_TBL[11][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_11 = FWCOLOR_S_TBL[11][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_12 = FWCOLOR_S_TBL[11][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_13 = FWCOLOR_S_TBL[11][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_14 = FWCOLOR_S_TBL[11][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_15 = FWCOLOR_S_TBL[11][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_16 = FWCOLOR_S_TBL[11][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_17 = FWCOLOR_S_TBL[11][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_18 = FWCOLOR_S_TBL[11][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_19 = FWCOLOR_S_TBL[11][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_20 = FWCOLOR_S_TBL[11][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_21 = FWCOLOR_S_TBL[11][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_22 = FWCOLOR_S_TBL[11][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_23 = FWCOLOR_S_TBL[11][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_24 = FWCOLOR_S_TBL[11][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_25 = FWCOLOR_S_TBL[11][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_26 = FWCOLOR_S_TBL[11][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_27 = FWCOLOR_S_TBL[11][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_28 = FWCOLOR_S_TBL[11][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_29 = FWCOLOR_S_TBL[11][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_30 = FWCOLOR_S_TBL[11][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_31 = FWCOLOR_S_TBL[11][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_32 = FWCOLOR_S_TBL[11][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_33 = FWCOLOR_S_TBL[11][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_34 = FWCOLOR_S_TBL[11][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_35 = FWCOLOR_S_TBL[11][35];

  // Gain13
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_0 = FWCOLOR_S_TBL[12][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_1 = FWCOLOR_S_TBL[12][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_2 = FWCOLOR_S_TBL[12][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_3 = FWCOLOR_S_TBL[12][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_4 = FWCOLOR_S_TBL[12][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_5 = FWCOLOR_S_TBL[12][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_6 = FWCOLOR_S_TBL[12][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_7 = FWCOLOR_S_TBL[12][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_8 = FWCOLOR_S_TBL[12][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_9 = FWCOLOR_S_TBL[12][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_10 = FWCOLOR_S_TBL[12][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_11 = FWCOLOR_S_TBL[12][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_12 = FWCOLOR_S_TBL[12][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_13 = FWCOLOR_S_TBL[12][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_14 = FWCOLOR_S_TBL[12][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_15 = FWCOLOR_S_TBL[12][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_16 = FWCOLOR_S_TBL[12][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_17 = FWCOLOR_S_TBL[12][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_18 = FWCOLOR_S_TBL[12][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_19 = FWCOLOR_S_TBL[12][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_20 = FWCOLOR_S_TBL[12][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_21 = FWCOLOR_S_TBL[12][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_22 = FWCOLOR_S_TBL[12][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_23 = FWCOLOR_S_TBL[12][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_24 = FWCOLOR_S_TBL[12][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_25 = FWCOLOR_S_TBL[12][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_26 = FWCOLOR_S_TBL[12][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_27 = FWCOLOR_S_TBL[12][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_28 = FWCOLOR_S_TBL[12][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_29 = FWCOLOR_S_TBL[12][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_30 = FWCOLOR_S_TBL[12][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_31 = FWCOLOR_S_TBL[12][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_32 = FWCOLOR_S_TBL[12][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_33 = FWCOLOR_S_TBL[12][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_34 = FWCOLOR_S_TBL[12][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_35 = FWCOLOR_S_TBL[12][35];
}

// Write Final FWCOLORSAT Saturation gain 13, 14 table to db
MVOID Write_SG_TBL_DB_2(MUINT32 FWCOLOR_S_TBL[15][36],
                        isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  // Gain13
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_0 = FWCOLOR_S_TBL[13][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_1 = FWCOLOR_S_TBL[13][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_2 = FWCOLOR_S_TBL[13][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_3 = FWCOLOR_S_TBL[13][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_4 = FWCOLOR_S_TBL[13][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_5 = FWCOLOR_S_TBL[13][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_6 = FWCOLOR_S_TBL[13][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_7 = FWCOLOR_S_TBL[13][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_8 = FWCOLOR_S_TBL[13][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_9 = FWCOLOR_S_TBL[13][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_10 = FWCOLOR_S_TBL[13][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_11 = FWCOLOR_S_TBL[13][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_12 = FWCOLOR_S_TBL[13][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_13 = FWCOLOR_S_TBL[13][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_14 = FWCOLOR_S_TBL[13][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_15 = FWCOLOR_S_TBL[13][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_16 = FWCOLOR_S_TBL[13][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_17 = FWCOLOR_S_TBL[13][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_18 = FWCOLOR_S_TBL[13][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_19 = FWCOLOR_S_TBL[13][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_20 = FWCOLOR_S_TBL[13][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_21 = FWCOLOR_S_TBL[13][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_22 = FWCOLOR_S_TBL[13][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_23 = FWCOLOR_S_TBL[13][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_24 = FWCOLOR_S_TBL[13][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_25 = FWCOLOR_S_TBL[13][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_26 = FWCOLOR_S_TBL[13][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_27 = FWCOLOR_S_TBL[13][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_28 = FWCOLOR_S_TBL[13][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_29 = FWCOLOR_S_TBL[13][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_30 = FWCOLOR_S_TBL[13][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_31 = FWCOLOR_S_TBL[13][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_32 = FWCOLOR_S_TBL[13][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_33 = FWCOLOR_S_TBL[13][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_34 = FWCOLOR_S_TBL[13][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_35 = FWCOLOR_S_TBL[13][35];

  // Gain13
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_0 = FWCOLOR_S_TBL[14][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_1 = FWCOLOR_S_TBL[14][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_2 = FWCOLOR_S_TBL[14][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_3 = FWCOLOR_S_TBL[14][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_4 = FWCOLOR_S_TBL[14][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_5 = FWCOLOR_S_TBL[14][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_6 = FWCOLOR_S_TBL[14][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_7 = FWCOLOR_S_TBL[14][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_8 = FWCOLOR_S_TBL[14][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_9 = FWCOLOR_S_TBL[14][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_10 = FWCOLOR_S_TBL[14][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_11 = FWCOLOR_S_TBL[14][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_12 = FWCOLOR_S_TBL[14][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_13 = FWCOLOR_S_TBL[14][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_14 = FWCOLOR_S_TBL[14][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_15 = FWCOLOR_S_TBL[14][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_16 = FWCOLOR_S_TBL[14][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_17 = FWCOLOR_S_TBL[14][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_18 = FWCOLOR_S_TBL[14][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_19 = FWCOLOR_S_TBL[14][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_20 = FWCOLOR_S_TBL[14][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_21 = FWCOLOR_S_TBL[14][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_22 = FWCOLOR_S_TBL[14][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_23 = FWCOLOR_S_TBL[14][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_24 = FWCOLOR_S_TBL[14][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_25 = FWCOLOR_S_TBL[14][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_26 = FWCOLOR_S_TBL[14][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_27 = FWCOLOR_S_TBL[14][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_28 = FWCOLOR_S_TBL[14][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_29 = FWCOLOR_S_TBL[14][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_30 = FWCOLOR_S_TBL[14][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_31 = FWCOLOR_S_TBL[14][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_32 = FWCOLOR_S_TBL[14][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_33 = FWCOLOR_S_TBL[14][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_34 = FWCOLOR_S_TBL[14][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_35 = FWCOLOR_S_TBL[14][35];
}

// Write Final FWCOLOR Hue Point table to db
MVOID Write_HP_TBL_DB(MUINT32 FWCOLOR_HP_TBL[4][36],
                      isp_fwcolor_Param& SmoothFWCOLOR) {
  // Point1
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_0 = FWCOLOR_HP_TBL[0][0];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_1 = FWCOLOR_HP_TBL[0][1];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_2 = FWCOLOR_HP_TBL[0][2];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_3 = FWCOLOR_HP_TBL[0][3];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_4 = FWCOLOR_HP_TBL[0][4];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_5 = FWCOLOR_HP_TBL[0][5];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_6 = FWCOLOR_HP_TBL[0][6];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_7 = FWCOLOR_HP_TBL[0][7];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_8 = FWCOLOR_HP_TBL[0][8];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_9 = FWCOLOR_HP_TBL[0][9];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_10 = FWCOLOR_HP_TBL[0][10];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_11 = FWCOLOR_HP_TBL[0][11];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_12 = FWCOLOR_HP_TBL[0][12];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_13 = FWCOLOR_HP_TBL[0][13];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_14 = FWCOLOR_HP_TBL[0][14];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_15 = FWCOLOR_HP_TBL[0][15];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_16 = FWCOLOR_HP_TBL[0][16];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_17 = FWCOLOR_HP_TBL[0][17];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_18 = FWCOLOR_HP_TBL[0][18];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_19 = FWCOLOR_HP_TBL[0][19];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_20 = FWCOLOR_HP_TBL[0][20];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_21 = FWCOLOR_HP_TBL[0][21];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_22 = FWCOLOR_HP_TBL[0][22];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_23 = FWCOLOR_HP_TBL[0][23];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_24 = FWCOLOR_HP_TBL[0][24];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_25 = FWCOLOR_HP_TBL[0][25];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_26 = FWCOLOR_HP_TBL[0][26];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_27 = FWCOLOR_HP_TBL[0][27];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_28 = FWCOLOR_HP_TBL[0][28];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_29 = FWCOLOR_HP_TBL[0][29];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_30 = FWCOLOR_HP_TBL[0][30];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_31 = FWCOLOR_HP_TBL[0][31];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_32 = FWCOLOR_HP_TBL[0][32];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_33 = FWCOLOR_HP_TBL[0][33];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_34 = FWCOLOR_HP_TBL[0][34];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_35 = FWCOLOR_HP_TBL[0][35];

  // Point2
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_0 = FWCOLOR_HP_TBL[1][0];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_1 = FWCOLOR_HP_TBL[1][1];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_2 = FWCOLOR_HP_TBL[1][2];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_3 = FWCOLOR_HP_TBL[1][3];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_4 = FWCOLOR_HP_TBL[1][4];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_5 = FWCOLOR_HP_TBL[1][5];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_6 = FWCOLOR_HP_TBL[1][6];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_7 = FWCOLOR_HP_TBL[1][7];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_8 = FWCOLOR_HP_TBL[1][8];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_9 = FWCOLOR_HP_TBL[1][9];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_10 = FWCOLOR_HP_TBL[1][10];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_11 = FWCOLOR_HP_TBL[1][11];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_12 = FWCOLOR_HP_TBL[1][12];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_13 = FWCOLOR_HP_TBL[1][13];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_14 = FWCOLOR_HP_TBL[1][14];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_15 = FWCOLOR_HP_TBL[1][15];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_16 = FWCOLOR_HP_TBL[1][16];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_17 = FWCOLOR_HP_TBL[1][17];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_18 = FWCOLOR_HP_TBL[1][18];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_19 = FWCOLOR_HP_TBL[1][19];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_20 = FWCOLOR_HP_TBL[1][20];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_21 = FWCOLOR_HP_TBL[1][21];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_22 = FWCOLOR_HP_TBL[1][22];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_23 = FWCOLOR_HP_TBL[1][23];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_24 = FWCOLOR_HP_TBL[1][24];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_25 = FWCOLOR_HP_TBL[1][25];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_26 = FWCOLOR_HP_TBL[1][26];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_27 = FWCOLOR_HP_TBL[1][27];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_28 = FWCOLOR_HP_TBL[1][28];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_29 = FWCOLOR_HP_TBL[1][29];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_30 = FWCOLOR_HP_TBL[1][30];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_31 = FWCOLOR_HP_TBL[1][31];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_32 = FWCOLOR_HP_TBL[1][32];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_33 = FWCOLOR_HP_TBL[1][33];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_34 = FWCOLOR_HP_TBL[1][34];
  SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_35 = FWCOLOR_HP_TBL[1][35];

  // Point3, Point4 not use
}

// Write Final FWCOLORSAT Sat Point table to db
MVOID Write_SP_TBL_DB(MUINT32 FWCOLOR_SP_TBL[4][36],
                      isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  // Point1
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_0 = FWCOLOR_SP_TBL[0][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_1 = FWCOLOR_SP_TBL[0][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_2 = FWCOLOR_SP_TBL[0][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_3 = FWCOLOR_SP_TBL[0][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_4 = FWCOLOR_SP_TBL[0][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_5 = FWCOLOR_SP_TBL[0][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_6 = FWCOLOR_SP_TBL[0][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_7 = FWCOLOR_SP_TBL[0][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_8 = FWCOLOR_SP_TBL[0][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_9 = FWCOLOR_SP_TBL[0][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_10 = FWCOLOR_SP_TBL[0][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_11 = FWCOLOR_SP_TBL[0][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_12 = FWCOLOR_SP_TBL[0][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_13 = FWCOLOR_SP_TBL[0][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_14 = FWCOLOR_SP_TBL[0][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_15 = FWCOLOR_SP_TBL[0][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_16 = FWCOLOR_SP_TBL[0][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_17 = FWCOLOR_SP_TBL[0][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_18 = FWCOLOR_SP_TBL[0][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_19 = FWCOLOR_SP_TBL[0][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_20 = FWCOLOR_SP_TBL[0][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_21 = FWCOLOR_SP_TBL[0][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_22 = FWCOLOR_SP_TBL[0][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_23 = FWCOLOR_SP_TBL[0][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_24 = FWCOLOR_SP_TBL[0][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_25 = FWCOLOR_SP_TBL[0][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_26 = FWCOLOR_SP_TBL[0][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_27 = FWCOLOR_SP_TBL[0][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_28 = FWCOLOR_SP_TBL[0][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_29 = FWCOLOR_SP_TBL[0][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_30 = FWCOLOR_SP_TBL[0][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_31 = FWCOLOR_SP_TBL[0][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_32 = FWCOLOR_SP_TBL[0][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_33 = FWCOLOR_SP_TBL[0][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_34 = FWCOLOR_SP_TBL[0][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_35 = FWCOLOR_SP_TBL[0][35];

  // Point2
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_0 = FWCOLOR_SP_TBL[1][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_1 = FWCOLOR_SP_TBL[1][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_2 = FWCOLOR_SP_TBL[1][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_3 = FWCOLOR_SP_TBL[1][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_4 = FWCOLOR_SP_TBL[1][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_5 = FWCOLOR_SP_TBL[1][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_6 = FWCOLOR_SP_TBL[1][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_7 = FWCOLOR_SP_TBL[1][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_8 = FWCOLOR_SP_TBL[1][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_9 = FWCOLOR_SP_TBL[1][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_10 = FWCOLOR_SP_TBL[1][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_11 = FWCOLOR_SP_TBL[1][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_12 = FWCOLOR_SP_TBL[1][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_13 = FWCOLOR_SP_TBL[1][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_14 = FWCOLOR_SP_TBL[1][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_15 = FWCOLOR_SP_TBL[1][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_16 = FWCOLOR_SP_TBL[1][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_17 = FWCOLOR_SP_TBL[1][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_18 = FWCOLOR_SP_TBL[1][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_19 = FWCOLOR_SP_TBL[1][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_20 = FWCOLOR_SP_TBL[1][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_21 = FWCOLOR_SP_TBL[1][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_22 = FWCOLOR_SP_TBL[1][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_23 = FWCOLOR_SP_TBL[1][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_24 = FWCOLOR_SP_TBL[1][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_25 = FWCOLOR_SP_TBL[1][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_26 = FWCOLOR_SP_TBL[1][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_27 = FWCOLOR_SP_TBL[1][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_28 = FWCOLOR_SP_TBL[1][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_29 = FWCOLOR_SP_TBL[1][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_30 = FWCOLOR_SP_TBL[1][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_31 = FWCOLOR_SP_TBL[1][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_32 = FWCOLOR_SP_TBL[1][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_33 = FWCOLOR_SP_TBL[1][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_34 = FWCOLOR_SP_TBL[1][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_35 = FWCOLOR_SP_TBL[1][35];

  // Point3
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_0 = FWCOLOR_SP_TBL[2][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_1 = FWCOLOR_SP_TBL[2][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_2 = FWCOLOR_SP_TBL[2][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_3 = FWCOLOR_SP_TBL[2][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_4 = FWCOLOR_SP_TBL[2][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_5 = FWCOLOR_SP_TBL[2][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_6 = FWCOLOR_SP_TBL[2][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_7 = FWCOLOR_SP_TBL[2][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_8 = FWCOLOR_SP_TBL[2][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_9 = FWCOLOR_SP_TBL[2][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_10 = FWCOLOR_SP_TBL[2][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_11 = FWCOLOR_SP_TBL[2][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_12 = FWCOLOR_SP_TBL[2][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_13 = FWCOLOR_SP_TBL[2][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_14 = FWCOLOR_SP_TBL[2][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_15 = FWCOLOR_SP_TBL[2][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_16 = FWCOLOR_SP_TBL[2][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_17 = FWCOLOR_SP_TBL[2][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_18 = FWCOLOR_SP_TBL[2][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_19 = FWCOLOR_SP_TBL[2][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_20 = FWCOLOR_SP_TBL[2][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_21 = FWCOLOR_SP_TBL[2][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_22 = FWCOLOR_SP_TBL[2][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_23 = FWCOLOR_SP_TBL[2][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_24 = FWCOLOR_SP_TBL[2][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_25 = FWCOLOR_SP_TBL[2][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_26 = FWCOLOR_SP_TBL[2][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_27 = FWCOLOR_SP_TBL[2][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_28 = FWCOLOR_SP_TBL[2][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_29 = FWCOLOR_SP_TBL[2][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_30 = FWCOLOR_SP_TBL[2][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_31 = FWCOLOR_SP_TBL[2][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_32 = FWCOLOR_SP_TBL[2][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_33 = FWCOLOR_SP_TBL[2][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_34 = FWCOLOR_SP_TBL[2][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_35 = FWCOLOR_SP_TBL[2][35];

  // Point4
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_0 = FWCOLOR_SP_TBL[3][0];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_1 = FWCOLOR_SP_TBL[3][1];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_2 = FWCOLOR_SP_TBL[3][2];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_3 = FWCOLOR_SP_TBL[3][3];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_4 = FWCOLOR_SP_TBL[3][4];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_5 = FWCOLOR_SP_TBL[3][5];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_6 = FWCOLOR_SP_TBL[3][6];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_7 = FWCOLOR_SP_TBL[3][7];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_8 = FWCOLOR_SP_TBL[3][8];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_9 = FWCOLOR_SP_TBL[3][9];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_10 = FWCOLOR_SP_TBL[3][10];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_11 = FWCOLOR_SP_TBL[3][11];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_12 = FWCOLOR_SP_TBL[3][12];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_13 = FWCOLOR_SP_TBL[3][13];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_14 = FWCOLOR_SP_TBL[3][14];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_15 = FWCOLOR_SP_TBL[3][15];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_16 = FWCOLOR_SP_TBL[3][16];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_17 = FWCOLOR_SP_TBL[3][17];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_18 = FWCOLOR_SP_TBL[3][18];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_19 = FWCOLOR_SP_TBL[3][19];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_20 = FWCOLOR_SP_TBL[3][20];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_21 = FWCOLOR_SP_TBL[3][21];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_22 = FWCOLOR_SP_TBL[3][22];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_23 = FWCOLOR_SP_TBL[3][23];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_24 = FWCOLOR_SP_TBL[3][24];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_25 = FWCOLOR_SP_TBL[3][25];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_26 = FWCOLOR_SP_TBL[3][26];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_27 = FWCOLOR_SP_TBL[3][27];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_28 = FWCOLOR_SP_TBL[3][28];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_29 = FWCOLOR_SP_TBL[3][29];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_30 = FWCOLOR_SP_TBL[3][30];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_31 = FWCOLOR_SP_TBL[3][31];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_32 = FWCOLOR_SP_TBL[3][32];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_33 = FWCOLOR_SP_TBL[3][33];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_34 = FWCOLOR_SP_TBL[3][34];
  SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_35 = FWCOLOR_SP_TBL[3][35];
}

/*
 * This is the function do FWCOLOR (hue only) interpolation for DB format
 * Where input includes SmoothColor parameter, 4 C3D tbl, SmoothFWCOLOR output
 */
MVOID InterFWCOLOR_DB(ISP_SMOOTH_COLOR_PARAM_T& rParam,
                      isp_fwcolor_Param const& rTBL_LV_Lo_CT_Lo,
                      isp_fwcolor_Param const& rTBL_LV_Lo_CT_Up,
                      isp_fwcolor_Param const& rTBL_LV_Up_CT_Lo,
                      isp_fwcolor_Param const& rTBL_LV_Up_CT_Up,
                      isp_fwcolor_Param& SmoothFWCOLOR,
                      MBOOL IIR_EN) {
  COLOR_LOG_IF(debugDump, "[%s()] Start!\n", __FUNCTION__);
  MUINT32 i, j;
  MUINT32 point_LvLoMiredLo[2][36] = {0};
  MUINT32 point_LvLoMiredUp[2][36] = {0};
  MUINT32 point_LvUpMiredLo[2][36] = {0};
  MUINT32 point_LvUpMiredUp[2][36] = {0};
  MUINT32 point_hue[2][36] = {0};
  MUINT32 Final_point[2][36] = {0};
  MUINT32 hue2hue_LvLoMiredLo[5][36] = {0};
  MUINT32 hue2hue_LvLoMiredUp[5][36] = {0};
  MUINT32 hue2hue_LvUpMiredLo[5][36] = {0};
  MUINT32 hue2hue_LvUpMiredUp[5][36] = {0};
  MUINT32 hue2hue[5][36] = {0};
  MUINT32 Final_hue2hue[5][36] = {0};

  MBOOL IsCapture = (rParam.bIsCapture | rParam.bIsInitial);
  MUINT32 u4RealMired = rParam.u4RealMired;
  MUINT32 u4UpperMired = rParam.u4UpperMired;
  MUINT32 u4LowerMired = rParam.u4LowerMired;
  MINT32 i4RealLV = rParam.i4RealLV;
  MINT32 i4UpperLV = rParam.i4UpperLV;
  MINT32 i4LowerLV = rParam.i4LowerLV;
  MUINT32 u4LumStep = rParam.u4LumStep;  // IIR LUM SPEED
  MUINT32 u4SatStep = rParam.u4SatStep;  // IIR SAT SPEED
  MUINT32 u4HueStep = rParam.u4HueStep;  // IIR HUE SPEED

  // Some control register need to align rTBL_LV_Lo_CT_Lo
  SmoothFWCOLOR.FW_COLOR_HG_LUMA_EN = rTBL_LV_Lo_CT_Lo.FW_COLOR_HG_LUMA_EN;
  SmoothFWCOLOR.FW_COLOR_SG_LUMA_EN = rTBL_LV_Lo_CT_Lo.FW_COLOR_SG_LUMA_EN;

  /*** Do global Hue and Sat interpolation ***/
  // read 4 global hue gain table from DB
  MUINT32 globalhue_LL = rTBL_LV_Lo_CT_Lo.FW_COLOR_G_HUE;
  MUINT32 globalhue_LU = rTBL_LV_Lo_CT_Up.FW_COLOR_G_HUE;
  MUINT32 globalhue_UL = rTBL_LV_Up_CT_Lo.FW_COLOR_G_HUE;
  MUINT32 globalhue_UU = rTBL_LV_Up_CT_Up.FW_COLOR_G_HUE;

  // read Previous global hue gain
  MUINT32 Final_globalhue = SmoothFWCOLOR.FW_COLOR_G_HUE;

  // global Hue interpolation
  MUINT32 G_hue = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                   u4UpperMired, u4LowerMired, globalhue_LL,
                                   globalhue_LU, globalhue_UL, globalhue_UU);

  // read 4 global sat gain table from DB
  MUINT32 globalsat_LL = rTBL_LV_Lo_CT_Lo.FW_COLOR_G_SATURATION;
  MUINT32 globalsat_LU = rTBL_LV_Lo_CT_Up.FW_COLOR_G_SATURATION;
  MUINT32 globalsat_UL = rTBL_LV_Up_CT_Lo.FW_COLOR_G_SATURATION;
  MUINT32 globalsat_UU = rTBL_LV_Up_CT_Up.FW_COLOR_G_SATURATION;

  // read Previous global sat gain
  MUINT32 Final_globalsat = SmoothFWCOLOR.FW_COLOR_G_SATURATION;

  // global sat interpolation
  MUINT32 G_sat = InterParam_Color(i4RealLV, i4UpperLV, i4LowerLV, u4RealMired,
                                   u4UpperMired, u4LowerMired, globalsat_LL,
                                   globalsat_LU, globalsat_UL, globalsat_UU);

  // IIR Process (Support for MT6983 and after)
  if ((IsCapture == MTRUE) || (IIR_EN == MFALSE)) {
    Final_globalhue = G_hue;
    Final_globalsat = G_sat;
  } else {
    Final_globalhue = IIR(Final_globalhue, G_hue, u4HueStep);
    Final_globalsat = IIR(Final_globalsat, G_sat, u4SatStep);
  }

  // write this frame global hue and sat to global result
  SmoothFWCOLOR.FW_COLOR_G_HUE = Final_globalhue;
  SmoothFWCOLOR.FW_COLOR_G_SATURATION = Final_globalsat;

  /*** Do Hue Gain interpolation ***/
  // read Previous Hue gain
  Read_HG_TBL_Prv(Final_hue2hue, SmoothFWCOLOR);

  // read Hue gain table to hue gain array
  Read_HG_TBL_DB(hue2hue_LvLoMiredLo, rTBL_LV_Lo_CT_Lo);
  Read_HG_TBL_DB(hue2hue_LvLoMiredUp, rTBL_LV_Lo_CT_Up);
  Read_HG_TBL_DB(hue2hue_LvUpMiredLo, rTBL_LV_Up_CT_Lo);
  Read_HG_TBL_DB(hue2hue_LvUpMiredUp, rTBL_LV_Up_CT_Up);

  for (i = 0; i < 5; i++) {
    for (j = 0; j < 36; j++) {
      hue2hue[i][j] = InterParam_Color(
          i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired,
          u4LowerMired, hue2hue_LvLoMiredLo[i][j], hue2hue_LvLoMiredUp[i][j],
          hue2hue_LvUpMiredLo[i][j], hue2hue_LvUpMiredUp[i][j]);

      // IIR Process (Support for MT6983 and after)
      if ((IsCapture == MTRUE) || (IIR_EN) == MFALSE)
        Final_hue2hue[i][j] = hue2hue[i][j];
      else
        Final_hue2hue[i][j] =
            IIR(Final_hue2hue[i][j], hue2hue[i][j], u4HueStep);
    }
  }

  // write this frame hue to hue result
  Write_HG_TBL_DB(Final_hue2hue, SmoothFWCOLOR);

  /*** Do Hue Point interpolation ***/
  // read Previous and DB Hue table to hue array
  Read_HP_TBL_Prv(Final_point, SmoothFWCOLOR);

  // read Hue point table to hue point array
  Read_HP_TBL_DB(point_LvLoMiredLo, rTBL_LV_Lo_CT_Lo);
  Read_HP_TBL_DB(point_LvLoMiredUp, rTBL_LV_Lo_CT_Up);
  Read_HP_TBL_DB(point_LvUpMiredLo, rTBL_LV_Up_CT_Lo);
  Read_HP_TBL_DB(point_LvUpMiredUp, rTBL_LV_Up_CT_Up);

  for (i = 0; i < 2; i++) {
    for (j = 0; j < 36; j++) {
      point_hue[i][j] = InterParam_Color(
          i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired,
          u4LowerMired, point_LvLoMiredLo[i][j], point_LvLoMiredUp[i][j],
          point_LvUpMiredLo[i][j], point_LvUpMiredUp[i][j]);

      if ((IsCapture == MTRUE) || (IIR_EN) == MFALSE)
        Final_point[i][j] = point_hue[i][j];
      else
        Final_point[i][j] = IIR(Final_point[i][j], point_hue[i][j], u4HueStep);
    }
  }

  // write this frame hue point result
  Write_HP_TBL_DB(Final_point, SmoothFWCOLOR);
  COLOR_LOG_IF(debugDump, "[%s()] Finish!\n", __FUNCTION__);
}

/*
 * This is the function do FWCOLORSAT (sat only) interpolation for DB format
 * Where input includes SmoothColor parameter, 4 C3D tbl, SmoothFWCOLORSAT
 * output
 */
MVOID InterFWCOLORSAT_DB(ISP_SMOOTH_COLOR_PARAM_T& rParam,
                         isp_fwcolorsat_Param const& rTBL_LV_Lo_CT_Lo,
                         isp_fwcolorsat_Param const& rTBL_LV_Lo_CT_Up,
                         isp_fwcolorsat_Param const& rTBL_LV_Up_CT_Lo,
                         isp_fwcolorsat_Param const& rTBL_LV_Up_CT_Up,
                         isp_fwcolorsat_Param& SmoothFWCOLORSAT,
                         MBOOL IIR_EN) {
  COLOR_LOG_IF(debugDump, "[%s()] Start!\n", __FUNCTION__);
  MUINT32 i, j;
  MUINT32 point_LvLoMiredLo[4][36] = {0};
  MUINT32 point_LvLoMiredUp[4][36] = {0};
  MUINT32 point_LvUpMiredLo[4][36] = {0};
  MUINT32 point_LvUpMiredUp[4][36] = {0};
  MUINT32 point_sat[4][36] = {0};
  MUINT32 Final_point[4][36] = {0};

  MUINT32 hue2sat_LvLoMiredLo[15][36] = {0};
  MUINT32 hue2sat_LvLoMiredUp[15][36] = {0};
  MUINT32 hue2sat_LvUpMiredLo[15][36] = {0};
  MUINT32 hue2sat_LvUpMiredUp[15][36] = {0};
  MUINT32 hue2sat[15][36] = {0};
  MUINT32 Final_hue2sat[15][36] = {0};

  MBOOL IsCapture = (rParam.bIsCapture | rParam.bIsInitial);
  MUINT32 u4RealMired = rParam.u4RealMired;
  MUINT32 u4UpperMired = rParam.u4UpperMired;
  MUINT32 u4LowerMired = rParam.u4LowerMired;
  MINT32 i4RealLV = rParam.i4RealLV;
  MINT32 i4UpperLV = rParam.i4UpperLV;
  MINT32 i4LowerLV = rParam.i4LowerLV;
  MUINT32 u4LumStep = rParam.u4LumStep;  // IIR LUM SPEED
  MUINT32 u4SatStep = rParam.u4SatStep;  // IIR SAT SPEED
  MUINT32 u4HueStep = rParam.u4HueStep;  // IIR HUE SPEED

  /*** Do Sat Gain interpolation ***/
  // read Previous Sat gain
  Read_SG_TBL_Prv(Final_hue2sat, SmoothFWCOLORSAT);
  Read_SG_TBL_Prv_2(Final_hue2sat, SmoothFWCOLORSAT);

  // read Sat table to sat gain array
  Read_SG_TBL_DB(hue2sat_LvLoMiredLo, rTBL_LV_Lo_CT_Lo);    // read array 0~12
  Read_SG_TBL_DB_2(hue2sat_LvLoMiredLo, rTBL_LV_Lo_CT_Lo);  // read 13, 14
  Read_SG_TBL_DB(hue2sat_LvLoMiredUp, rTBL_LV_Lo_CT_Up);
  Read_SG_TBL_DB_2(hue2sat_LvLoMiredUp, rTBL_LV_Lo_CT_Up);  // read 13, 14
  Read_SG_TBL_DB(hue2sat_LvUpMiredLo, rTBL_LV_Up_CT_Lo);
  Read_SG_TBL_DB_2(hue2sat_LvUpMiredLo, rTBL_LV_Up_CT_Lo);  // read 13, 14
  Read_SG_TBL_DB(hue2sat_LvUpMiredUp, rTBL_LV_Up_CT_Up);
  Read_SG_TBL_DB_2(hue2sat_LvUpMiredUp, rTBL_LV_Up_CT_Up);  // read 13, 14

  for (i = 0; i < 15; i++) {
    for (j = 0; j < 36; j++) {
      hue2sat[i][j] = InterParam_Color(
          i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired,
          u4LowerMired, hue2sat_LvLoMiredLo[i][j], hue2sat_LvLoMiredUp[i][j],
          hue2sat_LvUpMiredLo[i][j], hue2sat_LvUpMiredUp[i][j]);

      // IIR Process (Support for MT6983 and after)
      if ((IsCapture == MTRUE) || (IIR_EN) == MFALSE)
        Final_hue2sat[i][j] = hue2sat[i][j];
      else
        Final_hue2sat[i][j] =
            IIR(Final_hue2sat[i][j], hue2sat[i][j], u4SatStep);
    }
  }
  Write_SG_TBL_DB(Final_hue2sat, SmoothFWCOLORSAT);
  Write_SG_TBL_DB_2(Final_hue2sat, SmoothFWCOLORSAT);

  /*** Do Sat Point interpolation ***/
  // read Previous Sat point
  Read_SP_TBL_Prv(Final_point, SmoothFWCOLORSAT);

  // read Sat point table to sat point array
  Read_SP_TBL_DB(point_LvLoMiredLo, rTBL_LV_Lo_CT_Lo);
  Read_SP_TBL_DB(point_LvLoMiredUp, rTBL_LV_Lo_CT_Up);
  Read_SP_TBL_DB(point_LvUpMiredLo, rTBL_LV_Up_CT_Lo);
  Read_SP_TBL_DB(point_LvUpMiredUp, rTBL_LV_Up_CT_Up);

  for (i = 0; i < 4; i++) {
    for (j = 0; j < 36; j++) {
      point_sat[i][j] = InterParam_Color(
          i4RealLV, i4UpperLV, i4LowerLV, u4RealMired, u4UpperMired,
          u4LowerMired, point_LvLoMiredLo[i][j], point_LvLoMiredUp[i][j],
          point_LvUpMiredLo[i][j], point_LvUpMiredUp[i][j]);

      if ((IsCapture == MTRUE) || (IIR_EN) == MFALSE)
        Final_point[i][j] = point_sat[i][j];
      else
        Final_point[i][j] = IIR(Final_point[i][j], point_sat[i][j], u4SatStep);
    }
  }
  Write_SP_TBL_DB(Final_point, SmoothFWCOLORSAT);
  COLOR_LOG_IF(debugDump, "[%s()] Finish!\n", __FUNCTION__);
}

/*
 * This is the function do C3D interpolation for DB format with 9x9x9 PackRGB
 * InterParamC3D_DB_MODE0 excuted for MT6983 and after for TNC_MODE_SEL = 0
 * Where input includes SmoothColor parameter, 4 C3D tbl, SmoothColor output,
 * IIR_EN Output: rSmoothCOLOR_TBL
 */
MVOID InterParamC3D_DB_MODE0(ISP_SMOOTH_COLOR_PARAM_T& rParam,
                             isp_c3dlut_Param const& rTBL_LV_Lo_CT_Lo,
                             isp_c3dlut_Param const& rTBL_LV_Lo_CT_Up,
                             isp_c3dlut_Param const& rTBL_LV_Up_CT_Lo,
                             isp_c3dlut_Param const& rTBL_LV_Up_CT_Up,
                             mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL,
                             MBOOL IIR_EN) {
  COLOR_LOG_IF(debugDump, "[%s()] Start!\n", __FUNCTION__);
  // debugDump for necessary log during intermediate steps

  MBOOL bSmoothC3DDebug = MFALSE;  // dump c3d result
  getPropInt("vendor.debug.smooth_color.c3d_dump", &bSmoothC3DDebug, 0);

  MBOOL IsCapture = (rParam.bIsCapture |
                     rParam.bIsInitial);     // True if bIsCapture or bIsInitial
  MUINT32 u4RealMired = rParam.u4RealMired;  // Real Mired CT
  MUINT32 u4UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  MUINT32 u4LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  MINT32 i4RealLV = rParam.i4RealLV;           // Real LV
  MINT32 i4UpperLV = rParam.i4UpperLV;         // Upper LV
  MINT32 i4LowerLV = rParam.i4LowerLV;         // Lower LV
  MUINT32 u4HueStep = rParam.u4HueStep;        // IIR HUE SPEED
  MUINT32 u4SatStep = rParam.u4SatStep;        // IIR SAT SPEED
  MUINT32 u4LumStep = rParam.u4LumStep;        // IIR LUMA SPEED

  MINT32 cnt = 0;  // for number cnt

  COLOR_LOG_IF(
      bSmoothC3DDebug,
      "[%s()] u4RealCT = %d, u4LowerCT = %d, "
      "u4UpperCT = %d, i4RealLV = %d, i4LowerLV = %d, i4UpperLV = %d\n",
      __FUNCTION__, u4RealMired, u4LowerMired, u4UpperMired, i4RealLV,
      i4LowerLV, i4UpperLV);

  MUINT32 C3D_TMP[TBL_ELM_SIZE] = {0};    // Record Non-IIR C3D Result
  MUINT32 C3D_Final[TBL_ELM_SIZE] = {0};  // Final C3D Result

  cnt = 0;
  for (int i = 0; i < TBL_SIZE; ++i) {
    C3D_Final[cnt + 0] = rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_R;
    C3D_Final[cnt + 1] = rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_G;
    C3D_Final[cnt + 2] = rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_B;
    cnt = 3 * (i + 1);  // cnt +3 for each round
  }

  MINT32 i4NormalizeBit = 20;                   // ratio is 20 bit precision
  MINT32 i4NormalizeFul = 1 << i4NormalizeBit;  // maximum value
  MINT32 i4NormalizeHaf = i4NormalizeFul >> 1;  // for rounding

  double RealMired = rParam.u4RealMired;    // Real Mired CT
  double UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  double LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  double RealLV = rParam.i4RealLV;          // Real LV
  double UpperLV = rParam.i4UpperLV;        // Upper LV
  double LowerLV = rParam.i4LowerLV;        // Lower LV

  // FacCT/LV calavoid: divided 0
  double d8FacCT = ((MUINT32)LowerMired == (MUINT32)UpperMired)
                       ? 0
                       : (RealMired - UpperMired) / (LowerMired - UpperMired);
  double d8FacLV = ((MUINT32)UpperLV == (MUINT32)LowerLV)
                       ? 0
                       : (RealLV - LowerLV) / (UpperLV - LowerLV);
  COLOR_LOG_IF(bSmoothC3DDebug, "[%s()] d8FacCT = %f, d8FacLV = %f\n",
               __FUNCTION__, d8FacCT, d8FacLV);

  double d8FacLU = (1 - d8FacCT) * (1 - d8FacLV);  // FacLU calcute
  double d8FacLL = d8FacCT * (1 - d8FacLV);        // FacLL calcute
  double d8FacUU = (1 - d8FacCT) * d8FacLV;        // FacUU calcute
  double d8FacUL = d8FacCT * d8FacLV;              // FacUL calcute
  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] d8FacLU = %f, d8FacLL = %f, d8FacUU = %f,"
               " d8FacUL = %f\n",
               __FUNCTION__, d8FacLU, d8FacLL, d8FacUU, d8FacUL);

  MINT32 i4FacLL =                               // integer FacLL calcute
      (MINT32)(d8FacLL * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacLU =                               // integer FacLU calcute
      (MINT32)(d8FacLU * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacUL =                               // integer FacUL calcute
      (MINT32)(d8FacUL * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacUU =                               // integer FacUU calcute
      i4NormalizeFul - i4FacLL - i4FacLU -       // FacUU = Norm - LL - LU - UL
      i4FacUL;  // Note : i4FacLL + i4FacLU + i4FacUL + i4FacUU = i4NormalizeFul
  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] i4FacLL = %d, i4FacLU = %d, i4FacUL = %d,"
               " i4FacUU = %d\n",
               __FUNCTION__, i4FacLL, i4FacLU, i4FacUL, i4FacUU);

  cnt = 0;  // reset cnt number
  // PackRGB: B(20~29b)G(10~19b)R(0~9b) in int32 for MT6983 and after
  for (int i = 0; i < TBL_SIZE; i++) {  // C3D tbl interpolation
    C3D_TMP[cnt + 0] = ((rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[i] & 0x3FF) * i4FacLL +
                        (rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[i] & 0x3FF) * i4FacLU +
                        (rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[i] & 0x3FF) * i4FacUL +
                        (rTBL_LV_Up_CT_Up.TNC_C3D_LUT[i] & 0x3FF) * i4FacUU +
                        i4NormalizeHaf) >>
                       i4NormalizeBit;  // R chl
    C3D_TMP[cnt + 1] =
        (((rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[i] >> 10) & 0x3FF) * i4FacLL +
         ((rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[i] >> 10) & 0x3FF) * i4FacLU +
         ((rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[i] >> 10) & 0x3FF) * i4FacUL +
         ((rTBL_LV_Up_CT_Up.TNC_C3D_LUT[i] >> 10) & 0x3FF) * i4FacUU +
         i4NormalizeHaf) >>
        i4NormalizeBit;  // G chl
    C3D_TMP[cnt + 2] =
        (((rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[i] >> 20) & 0x3FF) * i4FacLL +
         ((rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[i] >> 20) & 0x3FF) * i4FacLU +
         ((rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[i] >> 20) & 0x3FF) * i4FacUL +
         ((rTBL_LV_Up_CT_Up.TNC_C3D_LUT[i] >> 20) & 0x3FF) * i4FacUU +
         i4NormalizeHaf) >>
        i4NormalizeBit;  // B chl
    cnt = 3 * (i + 1);   // cnt +3 for each round
  }

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] rTBL_LV_Lo_CT_Lo[728] R/G/B = %d %d %d\n", __FUNCTION__,
               rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[728] & 0x3FF,
               (rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[728] >> 10) & 0x3FF,
               (rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[728] >> 20) & 0x3FF);

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] rTBL_LV_Lo_CT_Up[728] R/G/B = %d %d %d\n", __FUNCTION__,
               rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[728] & 0x3FF,
               (rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[728] >> 10) & 0x3FF,
               (rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[728] >> 20) & 0x3FF);

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] rTBL_LV_Up_CT_Lo[728] R/G/B = %d %d %d\n", __FUNCTION__,
               rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[728] & 0x3FF,
               (rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[728] >> 10) & 0x3FF,
               (rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[728] >> 20) & 0x3FF);

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] rTBL_LV_Up_CT_Up[728] R/G/B = %d %d %d\n", __FUNCTION__,
               rTBL_LV_Up_CT_Up.TNC_C3D_LUT[728] & 0x3FF,
               (rTBL_LV_Up_CT_Up.TNC_C3D_LUT[728] >> 10) & 0x3FF,
               (rTBL_LV_Up_CT_Up.TNC_C3D_LUT[728] >> 20) & 0x3FF);

  if ((IsCapture == MTRUE) || (IIR_EN == MFALSE)) {
    // if capture or IIR disable, dont do IIR
    for (int i = 0; i < TBL_ELM_SIZE; i++) {
      C3D_Final[i] = C3D_TMP[i];
    }
    COLOR_LOG_IF(bSmoothC3DDebug,
                 "[%s()] Don't do IIR! IsCapture = %d, IIR_EN = %d\n",
                 __FUNCTION__, IsCapture, IIR_EN);

  } else {  // else: do IIR
    for (int i = 0; i < TBL_ELM_SIZE; i++) {
      C3D_Final[i] = IIR(C3D_Final[i], C3D_TMP[i], u4LumStep);
    }
    COLOR_LOG_IF(bSmoothC3DDebug,
                 "[%s()] Do IIR! IsCapture = %d, IIR_EN = %d, IIR Step = %d\n",
                 __FUNCTION__, IsCapture, IIR_EN, u4LumStep);
  }

  cnt = 0;
  for (int i = 0; i < TBL_SIZE; ++i) {
    rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_R = C3D_Final[cnt + 0];
    rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_G = C3D_Final[cnt + 1];
    rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_B = C3D_Final[cnt + 2];

    COLOR_LOG_IF(bSmoothC3DDebug, "[%s()] C3D_TBL RGB = %d %d %d\n",
                 __FUNCTION__, C3D_Final[cnt + 0], C3D_Final[cnt + 1],
                 C3D_Final[cnt + 2]);

    cnt = 3 * (i + 1);
  }
  COLOR_LOG_IF(debugDump, "[%s()] Finish!\n", __FUNCTION__);
}

/*
 * This is the function do C3D interpolation for DB format with 17x17x17 PackRGB
 * InterParamC3D_DB_MODE1 excuted for MT6983 and after for TNC_MODE_SEL = 1
 * Where input includes SmoothColor parameter, 4 C3D tbl, SmoothColor output,
 * IIR_EN Output: rSmoothCOLOR_TBL
 */
MVOID InterParamC3D_DB_MODE1(ISP_SMOOTH_COLOR_PARAM_T& rParam,
                             isp_c3dlut17_Param const& rTBL_LV_Lo_CT_Lo,
                             isp_c3dlut17_Param const& rTBL_LV_Lo_CT_Up,
                             isp_c3dlut17_Param const& rTBL_LV_Up_CT_Lo,
                             isp_c3dlut17_Param const& rTBL_LV_Up_CT_Up,
                             mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL,
                             MBOOL IIR_EN) {
  COLOR_LOG_IF(debugDump, "[%s()] Start!\n", __FUNCTION__);
  // debugDump for necessary log during intermediate steps

  MBOOL bSmoothC3DDebug = MFALSE;  // dump c3d result
  getPropInt("vendor.debug.smooth_color.c3d_dump", &bSmoothC3DDebug, 0);

  MBOOL IsCapture = (rParam.bIsCapture |
                     rParam.bIsInitial);     // True if bIsCapture or bIsInitial
  MUINT32 u4RealMired = rParam.u4RealMired;  // Real Mired CT
  MUINT32 u4UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  MUINT32 u4LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  MINT32 i4RealLV = rParam.i4RealLV;           // Real LV
  MINT32 i4UpperLV = rParam.i4UpperLV;         // Upper LV
  MINT32 i4LowerLV = rParam.i4LowerLV;         // Lower LV
  MUINT32 u4HueStep = rParam.u4HueStep;        // IIR HUE SPEED
  MUINT32 u4SatStep = rParam.u4SatStep;        // IIR SAT SPEED
  MUINT32 u4LumStep = rParam.u4LumStep;        // IIR LUMA SPEED
  MUINT32 u4C3DModeSel = rParam.u4C3DModeSel;  // C3D table size sel
                                               // (0:9x9x9 1:17x17x17)

  MINT32 cnt = 0;  // for number cnt

  COLOR_LOG_IF(
      bSmoothC3DDebug,
      "[%s()] u4RealCT = %d, u4LowerCT = %d, "
      "u4UpperCT = %d, i4RealLV = %d, i4LowerLV = %d, i4UpperLV = %d\n",
      __FUNCTION__, u4RealMired, u4LowerMired, u4UpperMired, i4RealLV,
      i4LowerLV, i4UpperLV);

  MUINT32 c3d_in_msb = (u4C3DModeSel > 0) ? 4 : 3;
  // c3d_in_msb is C3DLUT size with TNC_C3D_MODE_SEL=0 (c3d_in_msb=3, 9x9x9)
  // TNC_C3D_MODE_SEL=1 (c3d_in_msb=4, 17x17x17)

  MUINT32 c3d_size = ((1 << c3d_in_msb) + 1);             // 9, 17, ...
  MUINT32 c3d_tbl_size = c3d_size * c3d_size * c3d_size;  // 729, 4913, ...
  MUINT32 c3d_tbl_elm_size = c3d_size * c3d_size * c3d_size * 3;
  // c3d_tbl_elm_size C3DLUT element size: c3d_size*c3d_size*c3d_size*3(channel)

  COLOR_LOG_IF(bSmoothC3DDebug, "[%s()] c3d_tbl_elm_size = %d\n", __FUNCTION__,
               c3d_tbl_elm_size);

  MUINT32 C3D_TMP[14739] = {0};    // Record Non-IIR C3D Result
  MUINT32 C3D_Final[14739] = {0};  // Final C3D Result

  cnt = 0;
  for (int i = 0; i < c3d_tbl_size; ++i) {
    C3D_Final[cnt + 0] = rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_R;
    C3D_Final[cnt + 1] = rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_G;
    C3D_Final[cnt + 2] = rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_B;
    cnt = 3 * (i + 1);  // cnt +3 for each round
  }

  MINT32 i4NormalizeBit = 20;                   // ratio is 20 bit precision
  MINT32 i4NormalizeFul = 1 << i4NormalizeBit;  // maximum value
  MINT32 i4NormalizeHaf = i4NormalizeFul >> 1;  // for rounding

  double RealMired = rParam.u4RealMired;    // Real Mired CT
  double UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  double LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  double RealLV = rParam.i4RealLV;          // Real LV
  double UpperLV = rParam.i4UpperLV;        // Upper LV
  double LowerLV = rParam.i4LowerLV;        // Lower LV

  // FacCT/LV calavoid: divided 0
  double d8FacCT = ((MUINT32)LowerMired == (MUINT32)UpperMired)
                       ? 0
                       : (RealMired - UpperMired) / (LowerMired - UpperMired);
  double d8FacLV = ((MUINT32)UpperLV == (MUINT32)LowerLV)
                       ? 0
                       : (RealLV - LowerLV) / (UpperLV - LowerLV);
  COLOR_LOG_IF(bSmoothC3DDebug, "[%s()] d8FacCT = %f, d8FacLV = %f\n",
               __FUNCTION__, d8FacCT, d8FacLV);

  double d8FacLU = (1 - d8FacCT) * (1 - d8FacLV);  // FacLU calcute
  double d8FacLL = d8FacCT * (1 - d8FacLV);        // FacLL calcute
  double d8FacUU = (1 - d8FacCT) * d8FacLV;        // FacUU calcute
  double d8FacUL = d8FacCT * d8FacLV;              // FacUL calcute
  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] d8FacLU = %f, d8FacLL = %f, d8FacUU = %f,"
               " d8FacUL = %f\n",
               __FUNCTION__, d8FacLU, d8FacLL, d8FacUU, d8FacUL);

  MINT32 i4FacLL =                               // integer FacLL calcute
      (MINT32)(d8FacLL * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacLU =                               // integer FacLU calcute
      (MINT32)(d8FacLU * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacUL =                               // integer FacUL calcute
      (MINT32)(d8FacUL * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacUU =                               // integer FacUU calcute
      i4NormalizeFul - i4FacLL - i4FacLU -       // FacUU = Norm - LL - LU - UL
      i4FacUL;  // Note : i4FacLL + i4FacLU + i4FacUL + i4FacUU = i4NormalizeFul
  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] i4FacLL = %d, i4FacLU = %d, i4FacUL = %d,"
               " i4FacUU = %d\n",
               __FUNCTION__, i4FacLL, i4FacLU, i4FacUL, i4FacUU);

  cnt = 0;  // reset cnt number
  // PackRGB: B(20~29b)G(10~19b)R(0~9b) in int32 for MT6983 and after
  for (int i = 0; i < c3d_tbl_size; i++) {  // C3D tbl interpolation
    C3D_TMP[cnt + 0] = ((rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT_17[i] & 0x3FF) * i4FacLL +
                        (rTBL_LV_Lo_CT_Up.TNC_C3D_LUT_17[i] & 0x3FF) * i4FacLU +
                        (rTBL_LV_Up_CT_Lo.TNC_C3D_LUT_17[i] & 0x3FF) * i4FacUL +
                        (rTBL_LV_Up_CT_Up.TNC_C3D_LUT_17[i] & 0x3FF) * i4FacUU +
                        i4NormalizeHaf) >>
                       i4NormalizeBit;  // R chl
    C3D_TMP[cnt + 1] =
        (((rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT_17[i] >> 10) & 0x3FF) * i4FacLL +
         ((rTBL_LV_Lo_CT_Up.TNC_C3D_LUT_17[i] >> 10) & 0x3FF) * i4FacLU +
         ((rTBL_LV_Up_CT_Lo.TNC_C3D_LUT_17[i] >> 10) & 0x3FF) * i4FacUL +
         ((rTBL_LV_Up_CT_Up.TNC_C3D_LUT_17[i] >> 10) & 0x3FF) * i4FacUU +
         i4NormalizeHaf) >>
        i4NormalizeBit;  // G chl
    C3D_TMP[cnt + 2] =
        (((rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT_17[i] >> 20) & 0x3FF) * i4FacLL +
         ((rTBL_LV_Lo_CT_Up.TNC_C3D_LUT_17[i] >> 20) & 0x3FF) * i4FacLU +
         ((rTBL_LV_Up_CT_Lo.TNC_C3D_LUT_17[i] >> 20) & 0x3FF) * i4FacUL +
         ((rTBL_LV_Up_CT_Up.TNC_C3D_LUT_17[i] >> 20) & 0x3FF) * i4FacUU +
         i4NormalizeHaf) >>
        i4NormalizeBit;  // B chl
    cnt = 3 * (i + 1);   // cnt +3 for each round
  }

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] rTBL_LV_Lo_CT_Lo[4912] R/G/B = %d %d %d\n", __FUNCTION__,
               rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT_17[4912] & 0x3FF,
               (rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT_17[4912] >> 10) & 0x3FF,
               (rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT_17[4912] >> 20) & 0x3FF);

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] rTBL_LV_Lo_CT_Up[4912] R/G/B = %d %d %d\n", __FUNCTION__,
               rTBL_LV_Lo_CT_Up.TNC_C3D_LUT_17[4912] & 0x3FF,
               (rTBL_LV_Lo_CT_Up.TNC_C3D_LUT_17[4912] >> 10) & 0x3FF,
               (rTBL_LV_Lo_CT_Up.TNC_C3D_LUT_17[4912] >> 20) & 0x3FF);

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] rTBL_LV_Up_CT_Lo[4912] R/G/B = %d %d %d\n", __FUNCTION__,
               rTBL_LV_Up_CT_Lo.TNC_C3D_LUT_17[4912] & 0x3FF,
               (rTBL_LV_Up_CT_Lo.TNC_C3D_LUT_17[4912] >> 10) & 0x3FF,
               (rTBL_LV_Up_CT_Lo.TNC_C3D_LUT_17[4912] >> 20) & 0x3FF);

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] rTBL_LV_Up_CT_Up[4912] R/G/B = %d %d %d\n", __FUNCTION__,
               rTBL_LV_Up_CT_Up.TNC_C3D_LUT_17[4912] & 0x3FF,
               (rTBL_LV_Up_CT_Up.TNC_C3D_LUT_17[4912] >> 10) & 0x3FF,
               (rTBL_LV_Up_CT_Up.TNC_C3D_LUT_17[4912] >> 20) & 0x3FF);

  if ((IsCapture == MTRUE) || (IIR_EN == MFALSE)) {
    // if capture or IIR disable, dont do IIR
    for (int i = 0; i < c3d_tbl_elm_size; i++) {
      C3D_Final[i] = C3D_TMP[i];
    }
    COLOR_LOG_IF(bSmoothC3DDebug,
                 "[%s()] Don't do IIR! IsCapture = %d, IIR_EN = %d\n",
                 __FUNCTION__, IsCapture, IIR_EN);
  } else {  // else: do IIR
    for (int i = 0; i < c3d_tbl_elm_size; i++) {
      C3D_Final[i] = IIR(C3D_Final[i], C3D_TMP[i], u4LumStep);
    }
    COLOR_LOG_IF(bSmoothC3DDebug,
                 "[%s()] Do IIR! IsCapture = %d, IIR_EN = %d, IIR Step = %d\n",
                 __FUNCTION__, IsCapture, IIR_EN, u4LumStep);
  }

  cnt = 0;
  for (int i = 0; i < c3d_tbl_size; ++i) {
    rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_R = C3D_Final[cnt + 0];
    rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_G = C3D_Final[cnt + 1];
    rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_B = C3D_Final[cnt + 2];

    COLOR_LOG_IF(bSmoothC3DDebug, "[%s()] C3D_TBL_17 RGB = %d %d %d\n",
                 __FUNCTION__, C3D_Final[cnt + 0], C3D_Final[cnt + 1],
                 C3D_Final[cnt + 2]);

    cnt = 3 * (i + 1);
  }
  COLOR_LOG_IF(debugDump, "[%s()] Finish!\n", __FUNCTION__);
}

#if defined(ISP_HAL_MT8195)
/*
 * This is the function do C3D interpolation for DB format
 * Where input includes SmoothColor parameter, 4 C3D tbl, SmoothColor output,
 * IIR_EN Output: rSmoothCOLOR_TBL
 */
MVOID InterParamC3D_DB(ISP_SMOOTH_COLOR_PARAM_T& rParam,
                       isp_c3dlut_Param const& rTBL_LV_Lo_CT_Lo,
                       isp_c3dlut_Param const& rTBL_LV_Lo_CT_Up,
                       isp_c3dlut_Param const& rTBL_LV_Up_CT_Lo,
                       isp_c3dlut_Param const& rTBL_LV_Up_CT_Up,
                       ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL,
                       MBOOL IIR_EN) {
  MBOOL bSmoothC3DDebug = MFALSE;  // dump c3d result
  getPropInt("vendor.debug.smooth_color.c3d_dump", &bSmoothC3DDebug, 0);

  MBOOL IsCapture = (rParam.bIsCapture |
                     rParam.bIsInitial);     // True if bIsCapture or bIsInitial
  MUINT32 u4RealMired = rParam.u4RealMired;  // Real Mired CT
  MUINT32 u4UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  MUINT32 u4LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  MINT32 i4RealLV = rParam.i4RealLV;           // Real LV
  MINT32 i4UpperLV = rParam.i4UpperLV;         // Upper LV
  MINT32 i4LowerLV = rParam.i4LowerLV;         // Lower LV
  MUINT32 u4HueStep = rParam.u4HueStep;        // IIR HUE SPEED
  MUINT32 u4SatStep = rParam.u4SatStep;        // IIR SAT SPEED
  MUINT32 u4LumStep = rParam.u4LumStep;        // IIR LUMA SPEED

  MINT32 cnt = 0;  // for number cnt

  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] u4RealCT = %d, u4LowerCT = %d, "
               "u4UpperCT = %d, i4RealLV = %d, i4LowerLV = %d, i4UpperLV = %d",
               __FUNCTION__, u4RealMired, u4LowerMired, u4UpperMired, i4RealLV,
               i4LowerLV, i4UpperLV);

  MUINT32 C3D_TMP[TBL_ELM_SIZE] = {0};    // Record Non-IIR C3D Result
  MUINT32 C3D_Final[TBL_ELM_SIZE] = {0};  // Final C3D Result

  cnt = 0;
  for (int i = 0; i < TBL_SIZE; ++i) {
    C3D_Final[cnt + 0] = rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_R;
    C3D_Final[cnt + 1] = rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_G;
    C3D_Final[cnt + 2] = rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_B;
    cnt = 3 * (i + 1);  // cnt +3 for each round
  }

  MINT32 i4NormalizeBit = 20;                   // ratio is 20 bit precision
  MINT32 i4NormalizeFul = 1 << i4NormalizeBit;  // maximum value
  MINT32 i4NormalizeHaf = i4NormalizeFul >> 1;  // for rounding

  double RealMired = rParam.u4RealMired;    // Real Mired CT
  double UpperMired = rParam.u4UpperMired;  // Upper Mired CT
  double LowerMired = rParam.u4LowerMired;  // Lower Mired CT
  double RealLV = rParam.i4RealLV;          // Real LV
  double UpperLV = rParam.i4UpperLV;        // Upper LV
  double LowerLV = rParam.i4LowerLV;        // Lower LV

  // FacCT/LV calavoid: divided 0
  double d8FacCT = ((MUINT32)LowerMired == (MUINT32)UpperMired)
                       ? 0
                       : (RealMired - UpperMired) / (LowerMired - UpperMired);
  double d8FacLV = ((MUINT32)UpperLV == (MUINT32)LowerLV)
                       ? 0
                       : (RealLV - LowerLV) / (UpperLV - LowerLV);
  COLOR_LOG_IF(bSmoothC3DDebug, "[%s()] d8FacCT = %f, d8FacLV = %f",
               __FUNCTION__, d8FacCT, d8FacLV);

  double d8FacLU = (1 - d8FacCT) * (1 - d8FacLV);  // FacLU calcute
  double d8FacLL = d8FacCT * (1 - d8FacLV);        // FacLL calcute
  double d8FacUU = (1 - d8FacCT) * d8FacLV;        // FacUU calcute
  double d8FacUL = d8FacCT * d8FacLV;              // FacUL calcute
  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] d8FacLU = %f, d8FacLL = %f, d8FacUU = %f,"
               " d8FacUL = %f",
               __FUNCTION__, d8FacLU, d8FacLL, d8FacUU, d8FacUL);

  MINT32 i4FacLL =                               // integer FacLL calcute
      (MINT32)(d8FacLL * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacLU =                               // integer FacLU calcute
      (MINT32)(d8FacLU * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacUL =                               // integer FacUL calcute
      (MINT32)(d8FacUL * i4NormalizeFul + 0.5);  // + 0.5 for rounding
  MINT32 i4FacUU =                               // integer FacUU calcute
      i4NormalizeFul - i4FacLL - i4FacLU -       // FacUU = Norm - LL - LU - UL
      i4FacUL;  // Note : i4FacLL + i4FacLU + i4FacUL + i4FacUU = i4NormalizeFul
  COLOR_LOG_IF(bSmoothC3DDebug,
               "[%s()] i4FacLL = %d, i4FacLU = %d, i4FacUL = %d,"
               " i4FacUU = %d",
               __FUNCTION__, i4FacLL, i4FacLU, i4FacUL, i4FacUU);

  cnt = 0;                              // reset cnt number
  for (int i = 0; i < TBL_SIZE; i++) {  // C3D tbl interpolation
    C3D_TMP[cnt + 0] =
        (rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[cnt + 0] * i4FacLL +
         rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[cnt + 0] * i4FacLU +
         rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[cnt + 0] * i4FacUL +
         rTBL_LV_Up_CT_Up.TNC_C3D_LUT[cnt + 0] * i4FacUU + i4NormalizeHaf) >>
        i4NormalizeBit;  // R chl
    C3D_TMP[cnt + 1] =
        (rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[cnt + 1] * i4FacLL +
         rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[cnt + 1] * i4FacLU +
         rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[cnt + 1] * i4FacUL +
         rTBL_LV_Up_CT_Up.TNC_C3D_LUT[cnt + 1] * i4FacUU + i4NormalizeHaf) >>
        i4NormalizeBit;  // G chl
    C3D_TMP[cnt + 2] =
        (rTBL_LV_Lo_CT_Lo.TNC_C3D_LUT[cnt + 2] * i4FacLL +
         rTBL_LV_Lo_CT_Up.TNC_C3D_LUT[cnt + 2] * i4FacLU +
         rTBL_LV_Up_CT_Lo.TNC_C3D_LUT[cnt + 2] * i4FacUL +
         rTBL_LV_Up_CT_Up.TNC_C3D_LUT[cnt + 2] * i4FacUU + i4NormalizeHaf) >>
        i4NormalizeBit;  // B chl
    cnt = 3 * (i + 1);   // cnt +3 for each round
  }

  if ((IsCapture == MTRUE) || (IIR_EN == MFALSE)) {
    // if capture or IIR disable, dont do IIR
    for (int i = 0; i < TBL_ELM_SIZE; i++) {
      C3D_Final[i] = C3D_TMP[i];
    }
  } else {  // else: do IIR
    for (int i = 0; i < TBL_ELM_SIZE; i++) {
      C3D_Final[i] = IIR(C3D_Final[i], C3D_TMP[i], u4LumStep);
    }
  }

  cnt = 0;
  for (int i = 0; i < TBL_SIZE; ++i) {
    rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_R = C3D_Final[cnt + 0];
    rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_G = C3D_Final[cnt + 1];
    rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_B = C3D_Final[cnt + 2];

    COLOR_LOG_IF(bSmoothC3DDebug, "[%s()] C3D_TBL RGB = %d %d %d\n",
                 __FUNCTION__, C3D_Final[cnt + 0], C3D_Final[cnt + 1],
                 C3D_Final[cnt + 2]);

    cnt = 3 * (i + 1);
  }
}
#endif

/*
 * This is the function do Assign EXIF INFO of FWLMC
 */
MVOID EXIF_INFO_ASSIGN_FWLMC(COLOR_EXIF_INFO* pExif_info,
                             isp_fwlmc_Param& SmoothFWLMC) {
  pExif_info->COLOR_FW_LMC_W1_EN = SmoothFWLMC.FW_LMC_W1_EN;
  pExif_info->COLOR_FW_LMC_W2_EN = SmoothFWLMC.FW_LMC_W2_EN;
  pExif_info->COLOR_FW_LMC_W3_EN = SmoothFWLMC.FW_LMC_W3_EN;
  pExif_info->COLOR_FW_LMC_W1_INK_EN = SmoothFWLMC.FW_LMC_W1_INK_EN;
  pExif_info->COLOR_FW_LMC_W2_INK_EN = SmoothFWLMC.FW_LMC_W2_INK_EN;
  pExif_info->COLOR_FW_LMC_W3_INK_EN = SmoothFWLMC.FW_LMC_W3_INK_EN;
  pExif_info->COLOR_FW_LMC_W1_WGT_EN = SmoothFWLMC.FW_LMC_W1_WGT_EN;
  pExif_info->COLOR_FW_LMC_W2_WGT_EN = SmoothFWLMC.FW_LMC_W2_WGT_EN;
  pExif_info->COLOR_FW_LMC_W3_WGT_EN = SmoothFWLMC.FW_LMC_W3_WGT_EN;
  pExif_info->COLOR_FW_LMC_CFG_0_rsv_9 = SmoothFWLMC.FW_LMC_CFG_0_rsv_9;
  pExif_info->COLOR_FW_LMC_H_W1_POINT1 = SmoothFWLMC.FW_LMC_H_W1_POINT1;
  pExif_info->COLOR_FW_LMC_H_W1_POINT0 = SmoothFWLMC.FW_LMC_H_W1_POINT0;
  pExif_info->COLOR_FW_LMC_H_W1_L = SmoothFWLMC.FW_LMC_H_W1_L;
  pExif_info->COLOR_FW_LMC_W1_H_0_rsv_30 = SmoothFWLMC.FW_LMC_W1_H_0_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W1_POINT4 = SmoothFWLMC.FW_LMC_H_W1_POINT4;
  pExif_info->COLOR_FW_LMC_H_W1_POINT3 = SmoothFWLMC.FW_LMC_H_W1_POINT3;
  pExif_info->COLOR_FW_LMC_H_W1_POINT2 = SmoothFWLMC.FW_LMC_H_W1_POINT2;
  pExif_info->COLOR_FW_LMC_W1_H_1_rsv_30 = SmoothFWLMC.FW_LMC_W1_H_1_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W1_SLOPE1 = SmoothFWLMC.FW_LMC_H_W1_SLOPE1;
  pExif_info->COLOR_FW_LMC_H_W1_SLOPE0 = SmoothFWLMC.FW_LMC_H_W1_SLOPE0;
  pExif_info->COLOR_FW_LMC_H_W1_U = SmoothFWLMC.FW_LMC_H_W1_U;
  pExif_info->COLOR_FW_LMC_W1_H_2_rsv_30 = SmoothFWLMC.FW_LMC_W1_H_2_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W1_SLOPE5 = SmoothFWLMC.FW_LMC_H_W1_SLOPE5;
  pExif_info->COLOR_FW_LMC_H_W1_SLOPE4 = SmoothFWLMC.FW_LMC_H_W1_SLOPE4;
  pExif_info->COLOR_FW_LMC_H_W1_SLOPE3 = SmoothFWLMC.FW_LMC_H_W1_SLOPE3;
  pExif_info->COLOR_FW_LMC_H_W1_SLOPE2 = SmoothFWLMC.FW_LMC_H_W1_SLOPE2;
  pExif_info->COLOR_FW_LMC_Y_W1_POINT1 = SmoothFWLMC.FW_LMC_Y_W1_POINT1;
  pExif_info->COLOR_FW_LMC_Y_W1_POINT0 = SmoothFWLMC.FW_LMC_Y_W1_POINT0;
  pExif_info->COLOR_FW_LMC_Y_W1_L = SmoothFWLMC.FW_LMC_Y_W1_L;
  pExif_info->COLOR_FW_LMC_W1_Y_0_rsv_30 = SmoothFWLMC.FW_LMC_W1_Y_0_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W1_POINT4 = SmoothFWLMC.FW_LMC_Y_W1_POINT4;
  pExif_info->COLOR_FW_LMC_Y_W1_POINT3 = SmoothFWLMC.FW_LMC_Y_W1_POINT3;
  pExif_info->COLOR_FW_LMC_Y_W1_POINT2 = SmoothFWLMC.FW_LMC_Y_W1_POINT2;
  pExif_info->COLOR_FW_LMC_W1_Y_1_rsv_30 = SmoothFWLMC.FW_LMC_W1_Y_1_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W1_SLOPE1 = SmoothFWLMC.FW_LMC_Y_W1_SLOPE1;
  pExif_info->COLOR_FW_LMC_Y_W1_SLOPE0 = SmoothFWLMC.FW_LMC_Y_W1_SLOPE0;
  pExif_info->COLOR_FW_LMC_Y_W1_U = SmoothFWLMC.FW_LMC_Y_W1_U;
  pExif_info->COLOR_FW_LMC_W1_Y_2_rsv_30 = SmoothFWLMC.FW_LMC_W1_Y_2_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W1_SLOPE5 = SmoothFWLMC.FW_LMC_Y_W1_SLOPE5;
  pExif_info->COLOR_FW_LMC_Y_W1_SLOPE4 = SmoothFWLMC.FW_LMC_Y_W1_SLOPE4;
  pExif_info->COLOR_FW_LMC_Y_W1_SLOPE3 = SmoothFWLMC.FW_LMC_Y_W1_SLOPE3;
  pExif_info->COLOR_FW_LMC_Y_W1_SLOPE2 = SmoothFWLMC.FW_LMC_Y_W1_SLOPE2;
  pExif_info->COLOR_FW_LMC_S_W1_POINT1 = SmoothFWLMC.FW_LMC_S_W1_POINT1;
  pExif_info->COLOR_FW_LMC_S_W1_POINT0 = SmoothFWLMC.FW_LMC_S_W1_POINT0;
  pExif_info->COLOR_FW_LMC_S_W1_L = SmoothFWLMC.FW_LMC_S_W1_L;
  pExif_info->COLOR_FW_LMC_W1_S_0_rsv_30 = SmoothFWLMC.FW_LMC_W1_S_0_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W1_POINT4 = SmoothFWLMC.FW_LMC_S_W1_POINT4;
  pExif_info->COLOR_FW_LMC_S_W1_POINT3 = SmoothFWLMC.FW_LMC_S_W1_POINT3;
  pExif_info->COLOR_FW_LMC_S_W1_POINT2 = SmoothFWLMC.FW_LMC_S_W1_POINT2;
  pExif_info->COLOR_FW_LMC_W1_S_1_rsv_30 = SmoothFWLMC.FW_LMC_W1_S_1_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W1_SLOPE1 = SmoothFWLMC.FW_LMC_S_W1_SLOPE1;
  pExif_info->COLOR_FW_LMC_S_W1_SLOPE0 = SmoothFWLMC.FW_LMC_S_W1_SLOPE0;
  pExif_info->COLOR_FW_LMC_S_W1_U = SmoothFWLMC.FW_LMC_S_W1_U;
  pExif_info->COLOR_FW_LMC_W1_S_2_rsv_30 = SmoothFWLMC.FW_LMC_W1_S_2_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W1_SLOPE5 = SmoothFWLMC.FW_LMC_S_W1_SLOPE5;
  pExif_info->COLOR_FW_LMC_S_W1_SLOPE4 = SmoothFWLMC.FW_LMC_S_W1_SLOPE4;
  pExif_info->COLOR_FW_LMC_S_W1_SLOPE3 = SmoothFWLMC.FW_LMC_S_W1_SLOPE3;
  pExif_info->COLOR_FW_LMC_S_W1_SLOPE2 = SmoothFWLMC.FW_LMC_S_W1_SLOPE2;
  pExif_info->COLOR_FW_LMC_Y_W1_WGT_LSLOPE = SmoothFWLMC.FW_LMC_Y_W1_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_H_W1_WGT_USLOPE = SmoothFWLMC.FW_LMC_H_W1_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_H_W1_WGT_LSLOPE = SmoothFWLMC.FW_LMC_H_W1_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_W1_WGT_0_rsv_30 = SmoothFWLMC.FW_LMC_W1_WGT_0_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W1_WGT_USLOPE = SmoothFWLMC.FW_LMC_S_W1_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_S_W1_WGT_LSLOPE = SmoothFWLMC.FW_LMC_S_W1_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_Y_W1_WGT_USLOPE = SmoothFWLMC.FW_LMC_Y_W1_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_W1_WGT_1_rsv_30 = SmoothFWLMC.FW_LMC_W1_WGT_1_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W2_POINT1 = SmoothFWLMC.FW_LMC_H_W2_POINT1;
  pExif_info->COLOR_FW_LMC_H_W2_POINT0 = SmoothFWLMC.FW_LMC_H_W2_POINT0;
  pExif_info->COLOR_FW_LMC_H_W2_L = SmoothFWLMC.FW_LMC_H_W2_L;
  pExif_info->COLOR_FW_LMC_W2_H_0_rsv_30 = SmoothFWLMC.FW_LMC_W2_H_0_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W2_POINT4 = SmoothFWLMC.FW_LMC_H_W2_POINT4;
  pExif_info->COLOR_FW_LMC_H_W2_POINT3 = SmoothFWLMC.FW_LMC_H_W2_POINT3;
  pExif_info->COLOR_FW_LMC_H_W2_POINT2 = SmoothFWLMC.FW_LMC_H_W2_POINT2;
  pExif_info->COLOR_FW_LMC_W2_H_1_rsv_30 = SmoothFWLMC.FW_LMC_W2_H_1_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W2_SLOPE1 = SmoothFWLMC.FW_LMC_H_W2_SLOPE1;
  pExif_info->COLOR_FW_LMC_H_W2_SLOPE0 = SmoothFWLMC.FW_LMC_H_W2_SLOPE0;
  pExif_info->COLOR_FW_LMC_H_W2_U = SmoothFWLMC.FW_LMC_H_W2_U;
  pExif_info->COLOR_FW_LMC_W2_H_2_rsv_30 = SmoothFWLMC.FW_LMC_W2_H_2_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W2_SLOPE5 = SmoothFWLMC.FW_LMC_H_W2_SLOPE5;
  pExif_info->COLOR_FW_LMC_H_W2_SLOPE4 = SmoothFWLMC.FW_LMC_H_W2_SLOPE4;
  pExif_info->COLOR_FW_LMC_H_W2_SLOPE3 = SmoothFWLMC.FW_LMC_H_W2_SLOPE3;
  pExif_info->COLOR_FW_LMC_H_W2_SLOPE2 = SmoothFWLMC.FW_LMC_H_W2_SLOPE2;
  pExif_info->COLOR_FW_LMC_Y_W2_POINT1 = SmoothFWLMC.FW_LMC_Y_W2_POINT1;
  pExif_info->COLOR_FW_LMC_Y_W2_POINT0 = SmoothFWLMC.FW_LMC_Y_W2_POINT0;
  pExif_info->COLOR_FW_LMC_Y_W2_L = SmoothFWLMC.FW_LMC_Y_W2_L;
  pExif_info->COLOR_FW_LMC_W2_Y_0_rsv_30 = SmoothFWLMC.FW_LMC_W2_Y_0_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W2_POINT4 = SmoothFWLMC.FW_LMC_Y_W2_POINT4;
  pExif_info->COLOR_FW_LMC_Y_W2_POINT3 = SmoothFWLMC.FW_LMC_Y_W2_POINT3;
  pExif_info->COLOR_FW_LMC_Y_W2_POINT2 = SmoothFWLMC.FW_LMC_Y_W2_POINT2;
  pExif_info->COLOR_FW_LMC_W2_Y_1_rsv_30 = SmoothFWLMC.FW_LMC_W2_Y_1_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W2_SLOPE1 = SmoothFWLMC.FW_LMC_Y_W2_SLOPE1;
  pExif_info->COLOR_FW_LMC_Y_W2_SLOPE0 = SmoothFWLMC.FW_LMC_Y_W2_SLOPE0;
  pExif_info->COLOR_FW_LMC_Y_W2_U = SmoothFWLMC.FW_LMC_Y_W2_U;
  pExif_info->COLOR_FW_LMC_W2_Y_2_rsv_30 = SmoothFWLMC.FW_LMC_W2_Y_2_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W2_SLOPE5 = SmoothFWLMC.FW_LMC_Y_W2_SLOPE5;
  pExif_info->COLOR_FW_LMC_Y_W2_SLOPE4 = SmoothFWLMC.FW_LMC_Y_W2_SLOPE4;
  pExif_info->COLOR_FW_LMC_Y_W2_SLOPE3 = SmoothFWLMC.FW_LMC_Y_W2_SLOPE3;
  pExif_info->COLOR_FW_LMC_Y_W2_SLOPE2 = SmoothFWLMC.FW_LMC_Y_W2_SLOPE2;
  pExif_info->COLOR_FW_LMC_S_W2_POINT1 = SmoothFWLMC.FW_LMC_S_W2_POINT1;
  pExif_info->COLOR_FW_LMC_S_W2_POINT0 = SmoothFWLMC.FW_LMC_S_W2_POINT0;
  pExif_info->COLOR_FW_LMC_S_W2_L = SmoothFWLMC.FW_LMC_S_W2_L;
  pExif_info->COLOR_FW_LMC_W2_S_0_rsv_30 = SmoothFWLMC.FW_LMC_W2_S_0_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W2_POINT4 = SmoothFWLMC.FW_LMC_S_W2_POINT4;
  pExif_info->COLOR_FW_LMC_S_W2_POINT3 = SmoothFWLMC.FW_LMC_S_W2_POINT3;
  pExif_info->COLOR_FW_LMC_S_W2_POINT2 = SmoothFWLMC.FW_LMC_S_W2_POINT2;
  pExif_info->COLOR_FW_LMC_W2_S_1_rsv_30 = SmoothFWLMC.FW_LMC_W2_S_1_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W2_SLOPE1 = SmoothFWLMC.FW_LMC_S_W2_SLOPE1;
  pExif_info->COLOR_FW_LMC_S_W2_SLOPE0 = SmoothFWLMC.FW_LMC_S_W2_SLOPE0;
  pExif_info->COLOR_FW_LMC_S_W2_U = SmoothFWLMC.FW_LMC_S_W2_U;
  pExif_info->COLOR_FW_LMC_W2_S_2_rsv_30 = SmoothFWLMC.FW_LMC_W2_S_2_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W2_SLOPE5 = SmoothFWLMC.FW_LMC_S_W2_SLOPE5;
  pExif_info->COLOR_FW_LMC_S_W2_SLOPE4 = SmoothFWLMC.FW_LMC_S_W2_SLOPE4;
  pExif_info->COLOR_FW_LMC_S_W2_SLOPE3 = SmoothFWLMC.FW_LMC_S_W2_SLOPE3;
  pExif_info->COLOR_FW_LMC_S_W2_SLOPE2 = SmoothFWLMC.FW_LMC_S_W2_SLOPE2;
  pExif_info->COLOR_FW_LMC_Y_W2_WGT_LSLOPE = SmoothFWLMC.FW_LMC_Y_W2_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_H_W2_WGT_USLOPE = SmoothFWLMC.FW_LMC_H_W2_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_H_W2_WGT_LSLOPE = SmoothFWLMC.FW_LMC_H_W2_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_W2_WGT_0_rsv_30 = SmoothFWLMC.FW_LMC_W2_WGT_0_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W2_WGT_USLOPE = SmoothFWLMC.FW_LMC_S_W2_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_S_W2_WGT_LSLOPE = SmoothFWLMC.FW_LMC_S_W2_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_Y_W2_WGT_USLOPE = SmoothFWLMC.FW_LMC_Y_W2_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_W2_WGT_1_rsv_30 = SmoothFWLMC.FW_LMC_W2_WGT_1_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W3_POINT1 = SmoothFWLMC.FW_LMC_H_W3_POINT1;
  pExif_info->COLOR_FW_LMC_H_W3_POINT0 = SmoothFWLMC.FW_LMC_H_W3_POINT0;
  pExif_info->COLOR_FW_LMC_H_W3_L = SmoothFWLMC.FW_LMC_H_W3_L;
  pExif_info->COLOR_FW_LMC_W3_H_0_rsv_30 = SmoothFWLMC.FW_LMC_W3_H_0_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W3_POINT4 = SmoothFWLMC.FW_LMC_H_W3_POINT4;
  pExif_info->COLOR_FW_LMC_H_W3_POINT3 = SmoothFWLMC.FW_LMC_H_W3_POINT3;
  pExif_info->COLOR_FW_LMC_H_W3_POINT2 = SmoothFWLMC.FW_LMC_H_W3_POINT2;
  pExif_info->COLOR_FW_LMC_W3_H_1_rsv_30 = SmoothFWLMC.FW_LMC_W3_H_1_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W3_SLOPE1 = SmoothFWLMC.FW_LMC_H_W3_SLOPE1;
  pExif_info->COLOR_FW_LMC_H_W3_SLOPE0 = SmoothFWLMC.FW_LMC_H_W3_SLOPE0;
  pExif_info->COLOR_FW_LMC_H_W3_U = SmoothFWLMC.FW_LMC_H_W3_U;
  pExif_info->COLOR_FW_LMC_W3_H_2_rsv_30 = SmoothFWLMC.FW_LMC_W3_H_2_rsv_30;
  pExif_info->COLOR_FW_LMC_H_W3_SLOPE5 = SmoothFWLMC.FW_LMC_H_W3_SLOPE5;
  pExif_info->COLOR_FW_LMC_H_W3_SLOPE4 = SmoothFWLMC.FW_LMC_H_W3_SLOPE4;
  pExif_info->COLOR_FW_LMC_H_W3_SLOPE3 = SmoothFWLMC.FW_LMC_H_W3_SLOPE3;
  pExif_info->COLOR_FW_LMC_H_W3_SLOPE2 = SmoothFWLMC.FW_LMC_H_W3_SLOPE2;
  pExif_info->COLOR_FW_LMC_Y_W3_POINT1 = SmoothFWLMC.FW_LMC_Y_W3_POINT1;
  pExif_info->COLOR_FW_LMC_Y_W3_POINT0 = SmoothFWLMC.FW_LMC_Y_W3_POINT0;
  pExif_info->COLOR_FW_LMC_Y_W3_L = SmoothFWLMC.FW_LMC_Y_W3_L;
  pExif_info->COLOR_FW_LMC_W3_Y_0_rsv_30 = SmoothFWLMC.FW_LMC_W3_Y_0_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W3_POINT4 = SmoothFWLMC.FW_LMC_Y_W3_POINT4;
  pExif_info->COLOR_FW_LMC_Y_W3_POINT3 = SmoothFWLMC.FW_LMC_Y_W3_POINT3;
  pExif_info->COLOR_FW_LMC_Y_W3_POINT2 = SmoothFWLMC.FW_LMC_Y_W3_POINT2;
  pExif_info->COLOR_FW_LMC_W3_Y_1_rsv_30 = SmoothFWLMC.FW_LMC_W3_Y_1_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W3_SLOPE1 = SmoothFWLMC.FW_LMC_Y_W3_SLOPE1;
  pExif_info->COLOR_FW_LMC_Y_W3_SLOPE0 = SmoothFWLMC.FW_LMC_Y_W3_SLOPE0;
  pExif_info->COLOR_FW_LMC_Y_W3_U = SmoothFWLMC.FW_LMC_Y_W3_U;
  pExif_info->COLOR_FW_LMC_W3_Y_2_rsv_30 = SmoothFWLMC.FW_LMC_W3_Y_2_rsv_30;
  pExif_info->COLOR_FW_LMC_Y_W3_SLOPE5 = SmoothFWLMC.FW_LMC_Y_W3_SLOPE5;
  pExif_info->COLOR_FW_LMC_Y_W3_SLOPE4 = SmoothFWLMC.FW_LMC_Y_W3_SLOPE4;
  pExif_info->COLOR_FW_LMC_Y_W3_SLOPE3 = SmoothFWLMC.FW_LMC_Y_W3_SLOPE3;
  pExif_info->COLOR_FW_LMC_Y_W3_SLOPE2 = SmoothFWLMC.FW_LMC_Y_W3_SLOPE2;
  pExif_info->COLOR_FW_LMC_S_W3_POINT1 = SmoothFWLMC.FW_LMC_S_W3_POINT1;
  pExif_info->COLOR_FW_LMC_S_W3_POINT0 = SmoothFWLMC.FW_LMC_S_W3_POINT0;
  pExif_info->COLOR_FW_LMC_S_W3_L = SmoothFWLMC.FW_LMC_S_W3_L;
  pExif_info->COLOR_FW_LMC_W3_S_0_rsv_30 = SmoothFWLMC.FW_LMC_W3_S_0_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W3_POINT4 = SmoothFWLMC.FW_LMC_S_W3_POINT4;
  pExif_info->COLOR_FW_LMC_S_W3_POINT3 = SmoothFWLMC.FW_LMC_S_W3_POINT3;
  pExif_info->COLOR_FW_LMC_S_W3_POINT2 = SmoothFWLMC.FW_LMC_S_W3_POINT2;
  pExif_info->COLOR_FW_LMC_W3_S_1_rsv_30 = SmoothFWLMC.FW_LMC_W3_S_1_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W3_SLOPE1 = SmoothFWLMC.FW_LMC_S_W3_SLOPE1;
  pExif_info->COLOR_FW_LMC_S_W3_SLOPE0 = SmoothFWLMC.FW_LMC_S_W3_SLOPE0;
  pExif_info->COLOR_FW_LMC_S_W3_U = SmoothFWLMC.FW_LMC_S_W3_U;
  pExif_info->COLOR_FW_LMC_W3_S_2_rsv_30 = SmoothFWLMC.FW_LMC_W3_S_2_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W3_SLOPE5 = SmoothFWLMC.FW_LMC_S_W3_SLOPE5;
  pExif_info->COLOR_FW_LMC_S_W3_SLOPE4 = SmoothFWLMC.FW_LMC_S_W3_SLOPE4;
  pExif_info->COLOR_FW_LMC_S_W3_SLOPE3 = SmoothFWLMC.FW_LMC_S_W3_SLOPE3;
  pExif_info->COLOR_FW_LMC_S_W3_SLOPE2 = SmoothFWLMC.FW_LMC_S_W3_SLOPE2;
  pExif_info->COLOR_FW_LMC_Y_W3_WGT_LSLOPE = SmoothFWLMC.FW_LMC_Y_W3_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_H_W3_WGT_USLOPE = SmoothFWLMC.FW_LMC_H_W3_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_H_W3_WGT_LSLOPE = SmoothFWLMC.FW_LMC_H_W3_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_W3_WGT_0_rsv_30 = SmoothFWLMC.FW_LMC_W3_WGT_0_rsv_30;
  pExif_info->COLOR_FW_LMC_S_W3_WGT_USLOPE = SmoothFWLMC.FW_LMC_S_W3_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_S_W3_WGT_LSLOPE = SmoothFWLMC.FW_LMC_S_W3_WGT_LSLOPE;
  pExif_info->COLOR_FW_LMC_Y_W3_WGT_USLOPE = SmoothFWLMC.FW_LMC_Y_W3_WGT_USLOPE;
  pExif_info->COLOR_FW_LMC_W3_WGT_1_rsv_30 = SmoothFWLMC.FW_LMC_W3_WGT_1_rsv_30;
}
/*
 * This is the function do Assign EXIF INFO of FWCOLORSAT
 * GAIN1~GAIN7
 */
MVOID EXIF_INFO_ASSIGN_FWCOLORSAT_1(COLOR_EXIF_INFO* pExif_info,
                                    isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  // _M(D, S, TD, TS): macro to assign uint8 field to Exif destination int32
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_3,
     FW_COLOR_SAT_GAIN1_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_2,
     FW_COLOR_SAT_GAIN1_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_1,
     FW_COLOR_SAT_GAIN1_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_0,
     FW_COLOR_SAT_GAIN1_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_7,
     FW_COLOR_SAT_GAIN1_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_6,
     FW_COLOR_SAT_GAIN1_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_5,
     FW_COLOR_SAT_GAIN1_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_4,
     FW_COLOR_SAT_GAIN1_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_11,
     FW_COLOR_SAT_GAIN1_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_10,
     FW_COLOR_SAT_GAIN1_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_9,
     FW_COLOR_SAT_GAIN1_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_8,
     FW_COLOR_SAT_GAIN1_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_15,
     FW_COLOR_SAT_GAIN1_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_14,
     FW_COLOR_SAT_GAIN1_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_13,
     FW_COLOR_SAT_GAIN1_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_12,
     FW_COLOR_SAT_GAIN1_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_19,
     FW_COLOR_SAT_GAIN1_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_18,
     FW_COLOR_SAT_GAIN1_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_17,
     FW_COLOR_SAT_GAIN1_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_16,
     FW_COLOR_SAT_GAIN1_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_23,
     FW_COLOR_SAT_GAIN1_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_22,
     FW_COLOR_SAT_GAIN1_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_21,
     FW_COLOR_SAT_GAIN1_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_20,
     FW_COLOR_SAT_GAIN1_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_27,
     FW_COLOR_SAT_GAIN1_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_26,
     FW_COLOR_SAT_GAIN1_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_25,
     FW_COLOR_SAT_GAIN1_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_24,
     FW_COLOR_SAT_GAIN1_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_31,
     FW_COLOR_SAT_GAIN1_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_30,
     FW_COLOR_SAT_GAIN1_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_29,
     FW_COLOR_SAT_GAIN1_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_28,
     FW_COLOR_SAT_GAIN1_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_35,
     FW_COLOR_SAT_GAIN1_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_34,
     FW_COLOR_SAT_GAIN1_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_33,
     FW_COLOR_SAT_GAIN1_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_32,
     FW_COLOR_SAT_GAIN1_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_3,
     FW_COLOR_SAT_GAIN2_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_2,
     FW_COLOR_SAT_GAIN2_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_1,
     FW_COLOR_SAT_GAIN2_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_0,
     FW_COLOR_SAT_GAIN2_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_7,
     FW_COLOR_SAT_GAIN2_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_6,
     FW_COLOR_SAT_GAIN2_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_5,
     FW_COLOR_SAT_GAIN2_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_4,
     FW_COLOR_SAT_GAIN2_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_11,
     FW_COLOR_SAT_GAIN2_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_10,
     FW_COLOR_SAT_GAIN2_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_9,
     FW_COLOR_SAT_GAIN2_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_8,
     FW_COLOR_SAT_GAIN2_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_15,
     FW_COLOR_SAT_GAIN2_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_14,
     FW_COLOR_SAT_GAIN2_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_13,
     FW_COLOR_SAT_GAIN2_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_12,
     FW_COLOR_SAT_GAIN2_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_19,
     FW_COLOR_SAT_GAIN2_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_18,
     FW_COLOR_SAT_GAIN2_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_17,
     FW_COLOR_SAT_GAIN2_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_16,
     FW_COLOR_SAT_GAIN2_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_23,
     FW_COLOR_SAT_GAIN2_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_22,
     FW_COLOR_SAT_GAIN2_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_21,
     FW_COLOR_SAT_GAIN2_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_20,
     FW_COLOR_SAT_GAIN2_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_27,
     FW_COLOR_SAT_GAIN2_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_26,
     FW_COLOR_SAT_GAIN2_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_25,
     FW_COLOR_SAT_GAIN2_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_24,
     FW_COLOR_SAT_GAIN2_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_31,
     FW_COLOR_SAT_GAIN2_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_30,
     FW_COLOR_SAT_GAIN2_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_29,
     FW_COLOR_SAT_GAIN2_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_28,
     FW_COLOR_SAT_GAIN2_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_35,
     FW_COLOR_SAT_GAIN2_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_34,
     FW_COLOR_SAT_GAIN2_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_33,
     FW_COLOR_SAT_GAIN2_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_32,
     FW_COLOR_SAT_GAIN2_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_3,
     FW_COLOR_SAT_GAIN3_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_2,
     FW_COLOR_SAT_GAIN3_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_1,
     FW_COLOR_SAT_GAIN3_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_0,
     FW_COLOR_SAT_GAIN3_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_7,
     FW_COLOR_SAT_GAIN3_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_6,
     FW_COLOR_SAT_GAIN3_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_5,
     FW_COLOR_SAT_GAIN3_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_4,
     FW_COLOR_SAT_GAIN3_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_11,
     FW_COLOR_SAT_GAIN3_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_10,
     FW_COLOR_SAT_GAIN3_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_9,
     FW_COLOR_SAT_GAIN3_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_8,
     FW_COLOR_SAT_GAIN3_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_15,
     FW_COLOR_SAT_GAIN3_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_14,
     FW_COLOR_SAT_GAIN3_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_13,
     FW_COLOR_SAT_GAIN3_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_12,
     FW_COLOR_SAT_GAIN3_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_19,
     FW_COLOR_SAT_GAIN3_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_18,
     FW_COLOR_SAT_GAIN3_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_17,
     FW_COLOR_SAT_GAIN3_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_16,
     FW_COLOR_SAT_GAIN3_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_23,
     FW_COLOR_SAT_GAIN3_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_22,
     FW_COLOR_SAT_GAIN3_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_21,
     FW_COLOR_SAT_GAIN3_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_20,
     FW_COLOR_SAT_GAIN3_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_27,
     FW_COLOR_SAT_GAIN3_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_26,
     FW_COLOR_SAT_GAIN3_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_25,
     FW_COLOR_SAT_GAIN3_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_24,
     FW_COLOR_SAT_GAIN3_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_31,
     FW_COLOR_SAT_GAIN3_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_30,
     FW_COLOR_SAT_GAIN3_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_29,
     FW_COLOR_SAT_GAIN3_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_28,
     FW_COLOR_SAT_GAIN3_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_35,
     FW_COLOR_SAT_GAIN3_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_34,
     FW_COLOR_SAT_GAIN3_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_33,
     FW_COLOR_SAT_GAIN3_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_32,
     FW_COLOR_SAT_GAIN3_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_3,
     FW_COLOR_SAT_GAIN4_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_2,
     FW_COLOR_SAT_GAIN4_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_1,
     FW_COLOR_SAT_GAIN4_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_0,
     FW_COLOR_SAT_GAIN4_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_7,
     FW_COLOR_SAT_GAIN4_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_6,
     FW_COLOR_SAT_GAIN4_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_5,
     FW_COLOR_SAT_GAIN4_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_4,
     FW_COLOR_SAT_GAIN4_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_11,
     FW_COLOR_SAT_GAIN4_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_10,
     FW_COLOR_SAT_GAIN4_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_9,
     FW_COLOR_SAT_GAIN4_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_8,
     FW_COLOR_SAT_GAIN4_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_15,
     FW_COLOR_SAT_GAIN4_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_14,
     FW_COLOR_SAT_GAIN4_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_13,
     FW_COLOR_SAT_GAIN4_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_12,
     FW_COLOR_SAT_GAIN4_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_19,
     FW_COLOR_SAT_GAIN4_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_18,
     FW_COLOR_SAT_GAIN4_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_17,
     FW_COLOR_SAT_GAIN4_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_16,
     FW_COLOR_SAT_GAIN4_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_23,
     FW_COLOR_SAT_GAIN4_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_22,
     FW_COLOR_SAT_GAIN4_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_21,
     FW_COLOR_SAT_GAIN4_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_20,
     FW_COLOR_SAT_GAIN4_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_27,
     FW_COLOR_SAT_GAIN4_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_26,
     FW_COLOR_SAT_GAIN4_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_25,
     FW_COLOR_SAT_GAIN4_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_24,
     FW_COLOR_SAT_GAIN4_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_31,
     FW_COLOR_SAT_GAIN4_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_30,
     FW_COLOR_SAT_GAIN4_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_29,
     FW_COLOR_SAT_GAIN4_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_28,
     FW_COLOR_SAT_GAIN4_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_35,
     FW_COLOR_SAT_GAIN4_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_34,
     FW_COLOR_SAT_GAIN4_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_33,
     FW_COLOR_SAT_GAIN4_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_32,
     FW_COLOR_SAT_GAIN4_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_3,
     FW_COLOR_SAT_GAIN5_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_2,
     FW_COLOR_SAT_GAIN5_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_1,
     FW_COLOR_SAT_GAIN5_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_0,
     FW_COLOR_SAT_GAIN5_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_7,
     FW_COLOR_SAT_GAIN5_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_6,
     FW_COLOR_SAT_GAIN5_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_5,
     FW_COLOR_SAT_GAIN5_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_4,
     FW_COLOR_SAT_GAIN5_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_11,
     FW_COLOR_SAT_GAIN5_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_10,
     FW_COLOR_SAT_GAIN5_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_9,
     FW_COLOR_SAT_GAIN5_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_8,
     FW_COLOR_SAT_GAIN5_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_15,
     FW_COLOR_SAT_GAIN5_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_14,
     FW_COLOR_SAT_GAIN5_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_13,
     FW_COLOR_SAT_GAIN5_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_12,
     FW_COLOR_SAT_GAIN5_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_19,
     FW_COLOR_SAT_GAIN5_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_18,
     FW_COLOR_SAT_GAIN5_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_17,
     FW_COLOR_SAT_GAIN5_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_16,
     FW_COLOR_SAT_GAIN5_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_23,
     FW_COLOR_SAT_GAIN5_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_22,
     FW_COLOR_SAT_GAIN5_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_21,
     FW_COLOR_SAT_GAIN5_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_20,
     FW_COLOR_SAT_GAIN5_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_27,
     FW_COLOR_SAT_GAIN5_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_26,
     FW_COLOR_SAT_GAIN5_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_25,
     FW_COLOR_SAT_GAIN5_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_24,
     FW_COLOR_SAT_GAIN5_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_31,
     FW_COLOR_SAT_GAIN5_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_30,
     FW_COLOR_SAT_GAIN5_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_29,
     FW_COLOR_SAT_GAIN5_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_28,
     FW_COLOR_SAT_GAIN5_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_35,
     FW_COLOR_SAT_GAIN5_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_34,
     FW_COLOR_SAT_GAIN5_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_33,
     FW_COLOR_SAT_GAIN5_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_32,
     FW_COLOR_SAT_GAIN5_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_3,
     FW_COLOR_SAT_GAIN6_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_2,
     FW_COLOR_SAT_GAIN6_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_1,
     FW_COLOR_SAT_GAIN6_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_0,
     FW_COLOR_SAT_GAIN6_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_7,
     FW_COLOR_SAT_GAIN6_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_6,
     FW_COLOR_SAT_GAIN6_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_5,
     FW_COLOR_SAT_GAIN6_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_4,
     FW_COLOR_SAT_GAIN6_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_11,
     FW_COLOR_SAT_GAIN6_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_10,
     FW_COLOR_SAT_GAIN6_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_9,
     FW_COLOR_SAT_GAIN6_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_8,
     FW_COLOR_SAT_GAIN6_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_15,
     FW_COLOR_SAT_GAIN6_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_14,
     FW_COLOR_SAT_GAIN6_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_13,
     FW_COLOR_SAT_GAIN6_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_12,
     FW_COLOR_SAT_GAIN6_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_19,
     FW_COLOR_SAT_GAIN6_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_18,
     FW_COLOR_SAT_GAIN6_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_17,
     FW_COLOR_SAT_GAIN6_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_16,
     FW_COLOR_SAT_GAIN6_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_23,
     FW_COLOR_SAT_GAIN6_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_22,
     FW_COLOR_SAT_GAIN6_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_21,
     FW_COLOR_SAT_GAIN6_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_20,
     FW_COLOR_SAT_GAIN6_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_27,
     FW_COLOR_SAT_GAIN6_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_26,
     FW_COLOR_SAT_GAIN6_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_25,
     FW_COLOR_SAT_GAIN6_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_24,
     FW_COLOR_SAT_GAIN6_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_31,
     FW_COLOR_SAT_GAIN6_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_30,
     FW_COLOR_SAT_GAIN6_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_29,
     FW_COLOR_SAT_GAIN6_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_28,
     FW_COLOR_SAT_GAIN6_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_35,
     FW_COLOR_SAT_GAIN6_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_34,
     FW_COLOR_SAT_GAIN6_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_33,
     FW_COLOR_SAT_GAIN6_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_32,
     FW_COLOR_SAT_GAIN6_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_3,
     FW_COLOR_SAT_GAIN7_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_2,
     FW_COLOR_SAT_GAIN7_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_1,
     FW_COLOR_SAT_GAIN7_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_0,
     FW_COLOR_SAT_GAIN7_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_7,
     FW_COLOR_SAT_GAIN7_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_6,
     FW_COLOR_SAT_GAIN7_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_5,
     FW_COLOR_SAT_GAIN7_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_4,
     FW_COLOR_SAT_GAIN7_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_11,
     FW_COLOR_SAT_GAIN7_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_10,
     FW_COLOR_SAT_GAIN7_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_9,
     FW_COLOR_SAT_GAIN7_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_8,
     FW_COLOR_SAT_GAIN7_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_15,
     FW_COLOR_SAT_GAIN7_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_14,
     FW_COLOR_SAT_GAIN7_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_13,
     FW_COLOR_SAT_GAIN7_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_12,
     FW_COLOR_SAT_GAIN7_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_19,
     FW_COLOR_SAT_GAIN7_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_18,
     FW_COLOR_SAT_GAIN7_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_17,
     FW_COLOR_SAT_GAIN7_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_16,
     FW_COLOR_SAT_GAIN7_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_23,
     FW_COLOR_SAT_GAIN7_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_22,
     FW_COLOR_SAT_GAIN7_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_21,
     FW_COLOR_SAT_GAIN7_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_20,
     FW_COLOR_SAT_GAIN7_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_27,
     FW_COLOR_SAT_GAIN7_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_26,
     FW_COLOR_SAT_GAIN7_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_25,
     FW_COLOR_SAT_GAIN7_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_24,
     FW_COLOR_SAT_GAIN7_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_31,
     FW_COLOR_SAT_GAIN7_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_30,
     FW_COLOR_SAT_GAIN7_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_29,
     FW_COLOR_SAT_GAIN7_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_28,
     FW_COLOR_SAT_GAIN7_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_35,
     FW_COLOR_SAT_GAIN7_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_34,
     FW_COLOR_SAT_GAIN7_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_33,
     FW_COLOR_SAT_GAIN7_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_32,
     FW_COLOR_SAT_GAIN7_TO_HUE_32);

  COLOR_LOG_IF(debugDump, "[%s()] TEST FWCOLORSAT", __FUNCTION__);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G1 HUE3 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_3);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G1 HUE2 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_2);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G7 HUE32 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_32);
}

/*
 * This is the function do Assign EXIF INFO of FWCOLORSAT
 * GAIN8~GAIN14
 */
MVOID EXIF_INFO_ASSIGN_FWCOLORSAT_2(COLOR_EXIF_INFO* pExif_info,
                                    isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_3,
     FW_COLOR_SAT_GAIN8_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_2,
     FW_COLOR_SAT_GAIN8_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_1,
     FW_COLOR_SAT_GAIN8_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_0,
     FW_COLOR_SAT_GAIN8_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_7,
     FW_COLOR_SAT_GAIN8_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_6,
     FW_COLOR_SAT_GAIN8_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_5,
     FW_COLOR_SAT_GAIN8_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_4,
     FW_COLOR_SAT_GAIN8_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_11,
     FW_COLOR_SAT_GAIN8_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_10,
     FW_COLOR_SAT_GAIN8_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_9,
     FW_COLOR_SAT_GAIN8_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_8,
     FW_COLOR_SAT_GAIN8_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_15,
     FW_COLOR_SAT_GAIN8_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_14,
     FW_COLOR_SAT_GAIN8_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_13,
     FW_COLOR_SAT_GAIN8_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_12,
     FW_COLOR_SAT_GAIN8_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_19,
     FW_COLOR_SAT_GAIN8_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_18,
     FW_COLOR_SAT_GAIN8_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_17,
     FW_COLOR_SAT_GAIN8_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_16,
     FW_COLOR_SAT_GAIN8_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_23,
     FW_COLOR_SAT_GAIN8_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_22,
     FW_COLOR_SAT_GAIN8_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_21,
     FW_COLOR_SAT_GAIN8_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_20,
     FW_COLOR_SAT_GAIN8_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_27,
     FW_COLOR_SAT_GAIN8_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_26,
     FW_COLOR_SAT_GAIN8_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_25,
     FW_COLOR_SAT_GAIN8_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_24,
     FW_COLOR_SAT_GAIN8_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_31,
     FW_COLOR_SAT_GAIN8_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_30,
     FW_COLOR_SAT_GAIN8_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_29,
     FW_COLOR_SAT_GAIN8_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_28,
     FW_COLOR_SAT_GAIN8_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_35,
     FW_COLOR_SAT_GAIN8_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_34,
     FW_COLOR_SAT_GAIN8_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_33,
     FW_COLOR_SAT_GAIN8_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_32,
     FW_COLOR_SAT_GAIN8_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_3,
     FW_COLOR_SAT_GAIN9_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_2,
     FW_COLOR_SAT_GAIN9_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_1,
     FW_COLOR_SAT_GAIN9_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_0,
     FW_COLOR_SAT_GAIN9_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_7,
     FW_COLOR_SAT_GAIN9_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_6,
     FW_COLOR_SAT_GAIN9_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_5,
     FW_COLOR_SAT_GAIN9_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_4,
     FW_COLOR_SAT_GAIN9_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_11,
     FW_COLOR_SAT_GAIN9_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_10,
     FW_COLOR_SAT_GAIN9_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_9,
     FW_COLOR_SAT_GAIN9_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_8,
     FW_COLOR_SAT_GAIN9_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_15,
     FW_COLOR_SAT_GAIN9_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_14,
     FW_COLOR_SAT_GAIN9_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_13,
     FW_COLOR_SAT_GAIN9_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_12,
     FW_COLOR_SAT_GAIN9_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_19,
     FW_COLOR_SAT_GAIN9_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_18,
     FW_COLOR_SAT_GAIN9_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_17,
     FW_COLOR_SAT_GAIN9_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_16,
     FW_COLOR_SAT_GAIN9_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_23,
     FW_COLOR_SAT_GAIN9_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_22,
     FW_COLOR_SAT_GAIN9_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_21,
     FW_COLOR_SAT_GAIN9_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_20,
     FW_COLOR_SAT_GAIN9_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_27,
     FW_COLOR_SAT_GAIN9_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_26,
     FW_COLOR_SAT_GAIN9_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_25,
     FW_COLOR_SAT_GAIN9_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_24,
     FW_COLOR_SAT_GAIN9_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_31,
     FW_COLOR_SAT_GAIN9_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_30,
     FW_COLOR_SAT_GAIN9_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_29,
     FW_COLOR_SAT_GAIN9_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_28,
     FW_COLOR_SAT_GAIN9_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_35,
     FW_COLOR_SAT_GAIN9_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_34,
     FW_COLOR_SAT_GAIN9_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_33,
     FW_COLOR_SAT_GAIN9_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_32,
     FW_COLOR_SAT_GAIN9_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_3,
     FW_COLOR_SAT_GAIN10_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_2,
     FW_COLOR_SAT_GAIN10_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_1,
     FW_COLOR_SAT_GAIN10_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_0,
     FW_COLOR_SAT_GAIN10_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_7,
     FW_COLOR_SAT_GAIN10_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_6,
     FW_COLOR_SAT_GAIN10_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_5,
     FW_COLOR_SAT_GAIN10_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_4,
     FW_COLOR_SAT_GAIN10_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_11,
     FW_COLOR_SAT_GAIN10_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_10,
     FW_COLOR_SAT_GAIN10_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_9,
     FW_COLOR_SAT_GAIN10_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_8,
     FW_COLOR_SAT_GAIN10_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_15,
     FW_COLOR_SAT_GAIN10_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_14,
     FW_COLOR_SAT_GAIN10_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_13,
     FW_COLOR_SAT_GAIN10_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_12,
     FW_COLOR_SAT_GAIN10_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_19,
     FW_COLOR_SAT_GAIN10_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_18,
     FW_COLOR_SAT_GAIN10_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_17,
     FW_COLOR_SAT_GAIN10_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_16,
     FW_COLOR_SAT_GAIN10_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_23,
     FW_COLOR_SAT_GAIN10_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_22,
     FW_COLOR_SAT_GAIN10_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_21,
     FW_COLOR_SAT_GAIN10_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_20,
     FW_COLOR_SAT_GAIN10_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_27,
     FW_COLOR_SAT_GAIN10_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_26,
     FW_COLOR_SAT_GAIN10_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_25,
     FW_COLOR_SAT_GAIN10_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_24,
     FW_COLOR_SAT_GAIN10_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_31,
     FW_COLOR_SAT_GAIN10_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_30,
     FW_COLOR_SAT_GAIN10_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_29,
     FW_COLOR_SAT_GAIN10_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_28,
     FW_COLOR_SAT_GAIN10_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_35,
     FW_COLOR_SAT_GAIN10_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_34,
     FW_COLOR_SAT_GAIN10_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_33,
     FW_COLOR_SAT_GAIN10_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_32,
     FW_COLOR_SAT_GAIN10_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_3,
     FW_COLOR_SAT_GAIN11_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_2,
     FW_COLOR_SAT_GAIN11_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_1,
     FW_COLOR_SAT_GAIN11_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_0,
     FW_COLOR_SAT_GAIN11_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_7,
     FW_COLOR_SAT_GAIN11_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_6,
     FW_COLOR_SAT_GAIN11_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_5,
     FW_COLOR_SAT_GAIN11_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_4,
     FW_COLOR_SAT_GAIN11_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_11,
     FW_COLOR_SAT_GAIN11_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_10,
     FW_COLOR_SAT_GAIN11_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_9,
     FW_COLOR_SAT_GAIN11_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_8,
     FW_COLOR_SAT_GAIN11_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_15,
     FW_COLOR_SAT_GAIN11_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_14,
     FW_COLOR_SAT_GAIN11_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_13,
     FW_COLOR_SAT_GAIN11_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_12,
     FW_COLOR_SAT_GAIN11_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_19,
     FW_COLOR_SAT_GAIN11_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_18,
     FW_COLOR_SAT_GAIN11_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_17,
     FW_COLOR_SAT_GAIN11_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_16,
     FW_COLOR_SAT_GAIN11_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_23,
     FW_COLOR_SAT_GAIN11_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_22,
     FW_COLOR_SAT_GAIN11_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_21,
     FW_COLOR_SAT_GAIN11_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_20,
     FW_COLOR_SAT_GAIN11_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_27,
     FW_COLOR_SAT_GAIN11_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_26,
     FW_COLOR_SAT_GAIN11_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_25,
     FW_COLOR_SAT_GAIN11_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_24,
     FW_COLOR_SAT_GAIN11_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_31,
     FW_COLOR_SAT_GAIN11_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_30,
     FW_COLOR_SAT_GAIN11_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_29,
     FW_COLOR_SAT_GAIN11_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_28,
     FW_COLOR_SAT_GAIN11_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_35,
     FW_COLOR_SAT_GAIN11_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_34,
     FW_COLOR_SAT_GAIN11_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_33,
     FW_COLOR_SAT_GAIN11_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_32,
     FW_COLOR_SAT_GAIN11_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_3,
     FW_COLOR_SAT_GAIN12_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_2,
     FW_COLOR_SAT_GAIN12_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_1,
     FW_COLOR_SAT_GAIN12_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_0,
     FW_COLOR_SAT_GAIN12_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_7,
     FW_COLOR_SAT_GAIN12_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_6,
     FW_COLOR_SAT_GAIN12_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_5,
     FW_COLOR_SAT_GAIN12_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_4,
     FW_COLOR_SAT_GAIN12_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_11,
     FW_COLOR_SAT_GAIN12_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_10,
     FW_COLOR_SAT_GAIN12_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_9,
     FW_COLOR_SAT_GAIN12_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_8,
     FW_COLOR_SAT_GAIN12_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_15,
     FW_COLOR_SAT_GAIN12_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_14,
     FW_COLOR_SAT_GAIN12_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_13,
     FW_COLOR_SAT_GAIN12_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_12,
     FW_COLOR_SAT_GAIN12_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_19,
     FW_COLOR_SAT_GAIN12_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_18,
     FW_COLOR_SAT_GAIN12_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_17,
     FW_COLOR_SAT_GAIN12_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_16,
     FW_COLOR_SAT_GAIN12_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_23,
     FW_COLOR_SAT_GAIN12_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_22,
     FW_COLOR_SAT_GAIN12_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_21,
     FW_COLOR_SAT_GAIN12_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_20,
     FW_COLOR_SAT_GAIN12_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_27,
     FW_COLOR_SAT_GAIN12_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_26,
     FW_COLOR_SAT_GAIN12_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_25,
     FW_COLOR_SAT_GAIN12_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_24,
     FW_COLOR_SAT_GAIN12_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_31,
     FW_COLOR_SAT_GAIN12_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_30,
     FW_COLOR_SAT_GAIN12_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_29,
     FW_COLOR_SAT_GAIN12_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_28,
     FW_COLOR_SAT_GAIN12_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_35,
     FW_COLOR_SAT_GAIN12_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_34,
     FW_COLOR_SAT_GAIN12_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_33,
     FW_COLOR_SAT_GAIN12_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_32,
     FW_COLOR_SAT_GAIN12_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_3,
     FW_COLOR_SAT_GAIN13_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_2,
     FW_COLOR_SAT_GAIN13_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_1,
     FW_COLOR_SAT_GAIN13_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_0,
     FW_COLOR_SAT_GAIN13_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_7,
     FW_COLOR_SAT_GAIN13_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_6,
     FW_COLOR_SAT_GAIN13_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_5,
     FW_COLOR_SAT_GAIN13_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_4,
     FW_COLOR_SAT_GAIN13_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_11,
     FW_COLOR_SAT_GAIN13_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_10,
     FW_COLOR_SAT_GAIN13_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_9,
     FW_COLOR_SAT_GAIN13_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_8,
     FW_COLOR_SAT_GAIN13_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_15,
     FW_COLOR_SAT_GAIN13_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_14,
     FW_COLOR_SAT_GAIN13_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_13,
     FW_COLOR_SAT_GAIN13_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_12,
     FW_COLOR_SAT_GAIN13_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_19,
     FW_COLOR_SAT_GAIN13_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_18,
     FW_COLOR_SAT_GAIN13_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_17,
     FW_COLOR_SAT_GAIN13_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_16,
     FW_COLOR_SAT_GAIN13_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_23,
     FW_COLOR_SAT_GAIN13_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_22,
     FW_COLOR_SAT_GAIN13_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_21,
     FW_COLOR_SAT_GAIN13_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_20,
     FW_COLOR_SAT_GAIN13_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_27,
     FW_COLOR_SAT_GAIN13_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_26,
     FW_COLOR_SAT_GAIN13_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_25,
     FW_COLOR_SAT_GAIN13_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_24,
     FW_COLOR_SAT_GAIN13_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_31,
     FW_COLOR_SAT_GAIN13_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_30,
     FW_COLOR_SAT_GAIN13_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_29,
     FW_COLOR_SAT_GAIN13_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_28,
     FW_COLOR_SAT_GAIN13_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_35,
     FW_COLOR_SAT_GAIN13_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_34,
     FW_COLOR_SAT_GAIN13_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_33,
     FW_COLOR_SAT_GAIN13_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_32,
     FW_COLOR_SAT_GAIN13_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_3,
     FW_COLOR_SAT_GAIN14_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_2,
     FW_COLOR_SAT_GAIN14_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_1,
     FW_COLOR_SAT_GAIN14_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_0,
     FW_COLOR_SAT_GAIN14_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_7,
     FW_COLOR_SAT_GAIN14_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_6,
     FW_COLOR_SAT_GAIN14_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_5,
     FW_COLOR_SAT_GAIN14_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_4,
     FW_COLOR_SAT_GAIN14_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_11,
     FW_COLOR_SAT_GAIN14_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_10,
     FW_COLOR_SAT_GAIN14_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_9,
     FW_COLOR_SAT_GAIN14_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_8,
     FW_COLOR_SAT_GAIN14_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_15,
     FW_COLOR_SAT_GAIN14_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_14,
     FW_COLOR_SAT_GAIN14_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_13,
     FW_COLOR_SAT_GAIN14_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_12,
     FW_COLOR_SAT_GAIN14_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_19,
     FW_COLOR_SAT_GAIN14_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_18,
     FW_COLOR_SAT_GAIN14_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_17,
     FW_COLOR_SAT_GAIN14_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_16,
     FW_COLOR_SAT_GAIN14_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_23,
     FW_COLOR_SAT_GAIN14_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_22,
     FW_COLOR_SAT_GAIN14_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_21,
     FW_COLOR_SAT_GAIN14_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_20,
     FW_COLOR_SAT_GAIN14_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_27,
     FW_COLOR_SAT_GAIN14_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_26,
     FW_COLOR_SAT_GAIN14_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_25,
     FW_COLOR_SAT_GAIN14_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_24,
     FW_COLOR_SAT_GAIN14_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_31,
     FW_COLOR_SAT_GAIN14_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_30,
     FW_COLOR_SAT_GAIN14_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_29,
     FW_COLOR_SAT_GAIN14_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_28,
     FW_COLOR_SAT_GAIN14_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_35,
     FW_COLOR_SAT_GAIN14_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_34,
     FW_COLOR_SAT_GAIN14_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_33,
     FW_COLOR_SAT_GAIN14_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_32,
     FW_COLOR_SAT_GAIN14_TO_HUE_32);

  COLOR_LOG_IF(debugDump, "[%s()] TEST FWCOLORSAT 2", __FUNCTION__);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G8 HUE3 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_3);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G14 HUE33 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_33);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G14 HUE32 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_32);
}

/*
 * This is the function do Assign EXIF INFO of FWCOLORSAT
 * GAIN15 and POINT1~5
 */
MVOID EXIF_INFO_ASSIGN_FWCOLORSAT_3(COLOR_EXIF_INFO* pExif_info,
                                    isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_3,
     FW_COLOR_SAT_GAIN15_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_2,
     FW_COLOR_SAT_GAIN15_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_1,
     FW_COLOR_SAT_GAIN15_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_0,
     FW_COLOR_SAT_GAIN15_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_7,
     FW_COLOR_SAT_GAIN15_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_6,
     FW_COLOR_SAT_GAIN15_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_5,
     FW_COLOR_SAT_GAIN15_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_4,
     FW_COLOR_SAT_GAIN15_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_11,
     FW_COLOR_SAT_GAIN15_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_10,
     FW_COLOR_SAT_GAIN15_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_9,
     FW_COLOR_SAT_GAIN15_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_8,
     FW_COLOR_SAT_GAIN15_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_15,
     FW_COLOR_SAT_GAIN15_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_14,
     FW_COLOR_SAT_GAIN15_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_13,
     FW_COLOR_SAT_GAIN15_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_12,
     FW_COLOR_SAT_GAIN15_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_19,
     FW_COLOR_SAT_GAIN15_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_18,
     FW_COLOR_SAT_GAIN15_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_17,
     FW_COLOR_SAT_GAIN15_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_16,
     FW_COLOR_SAT_GAIN15_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_23,
     FW_COLOR_SAT_GAIN15_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_22,
     FW_COLOR_SAT_GAIN15_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_21,
     FW_COLOR_SAT_GAIN15_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_20,
     FW_COLOR_SAT_GAIN15_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_27,
     FW_COLOR_SAT_GAIN15_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_26,
     FW_COLOR_SAT_GAIN15_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_25,
     FW_COLOR_SAT_GAIN15_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_24,
     FW_COLOR_SAT_GAIN15_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_31,
     FW_COLOR_SAT_GAIN15_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_30,
     FW_COLOR_SAT_GAIN15_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_29,
     FW_COLOR_SAT_GAIN15_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_28,
     FW_COLOR_SAT_GAIN15_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_35,
     FW_COLOR_SAT_GAIN15_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_34,
     FW_COLOR_SAT_GAIN15_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_33,
     FW_COLOR_SAT_GAIN15_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_32,
     FW_COLOR_SAT_GAIN15_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_3,
     FW_COLOR_SAT_POINT1_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_2,
     FW_COLOR_SAT_POINT1_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_1,
     FW_COLOR_SAT_POINT1_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_0,
     FW_COLOR_SAT_POINT1_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_7,
     FW_COLOR_SAT_POINT1_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_6,
     FW_COLOR_SAT_POINT1_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_5,
     FW_COLOR_SAT_POINT1_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_4,
     FW_COLOR_SAT_POINT1_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_11,
     FW_COLOR_SAT_POINT1_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_10,
     FW_COLOR_SAT_POINT1_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_9,
     FW_COLOR_SAT_POINT1_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_8,
     FW_COLOR_SAT_POINT1_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_15,
     FW_COLOR_SAT_POINT1_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_14,
     FW_COLOR_SAT_POINT1_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_13,
     FW_COLOR_SAT_POINT1_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_12,
     FW_COLOR_SAT_POINT1_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_19,
     FW_COLOR_SAT_POINT1_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_18,
     FW_COLOR_SAT_POINT1_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_17,
     FW_COLOR_SAT_POINT1_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_16,
     FW_COLOR_SAT_POINT1_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_23,
     FW_COLOR_SAT_POINT1_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_22,
     FW_COLOR_SAT_POINT1_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_21,
     FW_COLOR_SAT_POINT1_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_20,
     FW_COLOR_SAT_POINT1_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_27,
     FW_COLOR_SAT_POINT1_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_26,
     FW_COLOR_SAT_POINT1_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_25,
     FW_COLOR_SAT_POINT1_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_24,
     FW_COLOR_SAT_POINT1_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_31,
     FW_COLOR_SAT_POINT1_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_30,
     FW_COLOR_SAT_POINT1_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_29,
     FW_COLOR_SAT_POINT1_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_28,
     FW_COLOR_SAT_POINT1_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_35,
     FW_COLOR_SAT_POINT1_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_34,
     FW_COLOR_SAT_POINT1_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_33,
     FW_COLOR_SAT_POINT1_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT1_HUE_32,
     FW_COLOR_SAT_POINT1_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_3,
     FW_COLOR_SAT_POINT2_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_2,
     FW_COLOR_SAT_POINT2_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_1,
     FW_COLOR_SAT_POINT2_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_0,
     FW_COLOR_SAT_POINT2_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_7,
     FW_COLOR_SAT_POINT2_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_6,
     FW_COLOR_SAT_POINT2_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_5,
     FW_COLOR_SAT_POINT2_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_4,
     FW_COLOR_SAT_POINT2_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_11,
     FW_COLOR_SAT_POINT2_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_10,
     FW_COLOR_SAT_POINT2_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_9,
     FW_COLOR_SAT_POINT2_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_8,
     FW_COLOR_SAT_POINT2_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_15,
     FW_COLOR_SAT_POINT2_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_14,
     FW_COLOR_SAT_POINT2_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_13,
     FW_COLOR_SAT_POINT2_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_12,
     FW_COLOR_SAT_POINT2_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_19,
     FW_COLOR_SAT_POINT2_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_18,
     FW_COLOR_SAT_POINT2_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_17,
     FW_COLOR_SAT_POINT2_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_16,
     FW_COLOR_SAT_POINT2_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_23,
     FW_COLOR_SAT_POINT2_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_22,
     FW_COLOR_SAT_POINT2_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_21,
     FW_COLOR_SAT_POINT2_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_20,
     FW_COLOR_SAT_POINT2_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_27,
     FW_COLOR_SAT_POINT2_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_26,
     FW_COLOR_SAT_POINT2_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_25,
     FW_COLOR_SAT_POINT2_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_24,
     FW_COLOR_SAT_POINT2_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_31,
     FW_COLOR_SAT_POINT2_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_30,
     FW_COLOR_SAT_POINT2_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_29,
     FW_COLOR_SAT_POINT2_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_28,
     FW_COLOR_SAT_POINT2_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_35,
     FW_COLOR_SAT_POINT2_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_34,
     FW_COLOR_SAT_POINT2_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_33,
     FW_COLOR_SAT_POINT2_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT2_HUE_32,
     FW_COLOR_SAT_POINT2_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_3,
     FW_COLOR_SAT_POINT3_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_2,
     FW_COLOR_SAT_POINT3_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_1,
     FW_COLOR_SAT_POINT3_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_0,
     FW_COLOR_SAT_POINT3_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_7,
     FW_COLOR_SAT_POINT3_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_6,
     FW_COLOR_SAT_POINT3_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_5,
     FW_COLOR_SAT_POINT3_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_4,
     FW_COLOR_SAT_POINT3_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_11,
     FW_COLOR_SAT_POINT3_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_10,
     FW_COLOR_SAT_POINT3_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_9,
     FW_COLOR_SAT_POINT3_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_8,
     FW_COLOR_SAT_POINT3_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_15,
     FW_COLOR_SAT_POINT3_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_14,
     FW_COLOR_SAT_POINT3_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_13,
     FW_COLOR_SAT_POINT3_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_12,
     FW_COLOR_SAT_POINT3_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_19,
     FW_COLOR_SAT_POINT3_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_18,
     FW_COLOR_SAT_POINT3_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_17,
     FW_COLOR_SAT_POINT3_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_16,
     FW_COLOR_SAT_POINT3_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_23,
     FW_COLOR_SAT_POINT3_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_22,
     FW_COLOR_SAT_POINT3_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_21,
     FW_COLOR_SAT_POINT3_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_20,
     FW_COLOR_SAT_POINT3_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_27,
     FW_COLOR_SAT_POINT3_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_26,
     FW_COLOR_SAT_POINT3_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_25,
     FW_COLOR_SAT_POINT3_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_24,
     FW_COLOR_SAT_POINT3_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_31,
     FW_COLOR_SAT_POINT3_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_30,
     FW_COLOR_SAT_POINT3_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_29,
     FW_COLOR_SAT_POINT3_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_28,
     FW_COLOR_SAT_POINT3_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_35,
     FW_COLOR_SAT_POINT3_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_34,
     FW_COLOR_SAT_POINT3_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_33,
     FW_COLOR_SAT_POINT3_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT3_HUE_32,
     FW_COLOR_SAT_POINT3_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_3,
     FW_COLOR_SAT_POINT4_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_2,
     FW_COLOR_SAT_POINT4_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_1,
     FW_COLOR_SAT_POINT4_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_0,
     FW_COLOR_SAT_POINT4_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_7,
     FW_COLOR_SAT_POINT4_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_6,
     FW_COLOR_SAT_POINT4_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_5,
     FW_COLOR_SAT_POINT4_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_4,
     FW_COLOR_SAT_POINT4_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_11,
     FW_COLOR_SAT_POINT4_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_10,
     FW_COLOR_SAT_POINT4_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_9,
     FW_COLOR_SAT_POINT4_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_8,
     FW_COLOR_SAT_POINT4_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_15,
     FW_COLOR_SAT_POINT4_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_14,
     FW_COLOR_SAT_POINT4_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_13,
     FW_COLOR_SAT_POINT4_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_12,
     FW_COLOR_SAT_POINT4_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_19,
     FW_COLOR_SAT_POINT4_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_18,
     FW_COLOR_SAT_POINT4_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_17,
     FW_COLOR_SAT_POINT4_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_16,
     FW_COLOR_SAT_POINT4_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_23,
     FW_COLOR_SAT_POINT4_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_22,
     FW_COLOR_SAT_POINT4_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_21,
     FW_COLOR_SAT_POINT4_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_20,
     FW_COLOR_SAT_POINT4_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_27,
     FW_COLOR_SAT_POINT4_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_26,
     FW_COLOR_SAT_POINT4_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_25,
     FW_COLOR_SAT_POINT4_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_24,
     FW_COLOR_SAT_POINT4_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_31,
     FW_COLOR_SAT_POINT4_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_30,
     FW_COLOR_SAT_POINT4_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_29,
     FW_COLOR_SAT_POINT4_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_28,
     FW_COLOR_SAT_POINT4_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_35,
     FW_COLOR_SAT_POINT4_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_34,
     FW_COLOR_SAT_POINT4_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_33,
     FW_COLOR_SAT_POINT4_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT4_HUE_32,
     FW_COLOR_SAT_POINT4_HUE_32);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_3,
     FW_COLOR_SAT_POINT5_HUE_3);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_2,
     FW_COLOR_SAT_POINT5_HUE_2);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_1,
     FW_COLOR_SAT_POINT5_HUE_1);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_0,
     FW_COLOR_SAT_POINT5_HUE_0);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_7,
     FW_COLOR_SAT_POINT5_HUE_7);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_6,
     FW_COLOR_SAT_POINT5_HUE_6);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_5,
     FW_COLOR_SAT_POINT5_HUE_5);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_4,
     FW_COLOR_SAT_POINT5_HUE_4);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_11,
     FW_COLOR_SAT_POINT5_HUE_11);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_10,
     FW_COLOR_SAT_POINT5_HUE_10);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_9,
     FW_COLOR_SAT_POINT5_HUE_9);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_8,
     FW_COLOR_SAT_POINT5_HUE_8);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_15,
     FW_COLOR_SAT_POINT5_HUE_15);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_14,
     FW_COLOR_SAT_POINT5_HUE_14);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_13,
     FW_COLOR_SAT_POINT5_HUE_13);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_12,
     FW_COLOR_SAT_POINT5_HUE_12);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_19,
     FW_COLOR_SAT_POINT5_HUE_19);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_18,
     FW_COLOR_SAT_POINT5_HUE_18);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_17,
     FW_COLOR_SAT_POINT5_HUE_17);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_16,
     FW_COLOR_SAT_POINT5_HUE_16);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_23,
     FW_COLOR_SAT_POINT5_HUE_23);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_22,
     FW_COLOR_SAT_POINT5_HUE_22);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_21,
     FW_COLOR_SAT_POINT5_HUE_21);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_20,
     FW_COLOR_SAT_POINT5_HUE_20);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_27,
     FW_COLOR_SAT_POINT5_HUE_27);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_26,
     FW_COLOR_SAT_POINT5_HUE_26);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_25,
     FW_COLOR_SAT_POINT5_HUE_25);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_24,
     FW_COLOR_SAT_POINT5_HUE_24);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_31,
     FW_COLOR_SAT_POINT5_HUE_31);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_30,
     FW_COLOR_SAT_POINT5_HUE_30);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_29,
     FW_COLOR_SAT_POINT5_HUE_29);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_28,
     FW_COLOR_SAT_POINT5_HUE_28);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_35,
     FW_COLOR_SAT_POINT5_HUE_35);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_34,
     FW_COLOR_SAT_POINT5_HUE_34);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_33,
     FW_COLOR_SAT_POINT5_HUE_33);
  _M(pExif_info, SmoothFWCOLORSAT, COLOR_FW_COLOR_SAT_POINT5_HUE_32,
     FW_COLOR_SAT_POINT5_HUE_32);

  COLOR_LOG_IF(debugDump, "[%s()] TEST FWCOLORSAT 3", __FUNCTION__);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G15 HUE3 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_3);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT P1 HUE3 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_POINT1_HUE_3);
  COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT P5 HUE32 = %d\n",
               __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_POINT5_HUE_32);
}

/*
 * This is the function do Assign EXIF INFO of FWCOLOR
 * include Hue Gain, Hue Point and Luma Gain
 */
MVOID EXIF_INFO_ASSIGN_FWCOLOR(COLOR_EXIF_INFO* pExif_info,
                               isp_fwcolor_Param& SmoothFWCOLOR) {
  // _M(D, S, TD, TS): macro to assign uint8 field to Exif destination int32
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_3,
     FW_COLOR_HUE_GAIN1_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_2,
     FW_COLOR_HUE_GAIN1_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_1,
     FW_COLOR_HUE_GAIN1_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_0,
     FW_COLOR_HUE_GAIN1_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_7,
     FW_COLOR_HUE_GAIN1_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_6,
     FW_COLOR_HUE_GAIN1_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_5,
     FW_COLOR_HUE_GAIN1_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_4,
     FW_COLOR_HUE_GAIN1_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_11,
     FW_COLOR_HUE_GAIN1_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_10,
     FW_COLOR_HUE_GAIN1_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_9,
     FW_COLOR_HUE_GAIN1_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_8,
     FW_COLOR_HUE_GAIN1_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_15,
     FW_COLOR_HUE_GAIN1_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_14,
     FW_COLOR_HUE_GAIN1_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_13,
     FW_COLOR_HUE_GAIN1_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_12,
     FW_COLOR_HUE_GAIN1_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_19,
     FW_COLOR_HUE_GAIN1_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_18,
     FW_COLOR_HUE_GAIN1_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_17,
     FW_COLOR_HUE_GAIN1_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_16,
     FW_COLOR_HUE_GAIN1_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_23,
     FW_COLOR_HUE_GAIN1_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_22,
     FW_COLOR_HUE_GAIN1_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_21,
     FW_COLOR_HUE_GAIN1_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_20,
     FW_COLOR_HUE_GAIN1_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_27,
     FW_COLOR_HUE_GAIN1_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_26,
     FW_COLOR_HUE_GAIN1_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_25,
     FW_COLOR_HUE_GAIN1_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_24,
     FW_COLOR_HUE_GAIN1_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_31,
     FW_COLOR_HUE_GAIN1_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_30,
     FW_COLOR_HUE_GAIN1_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_29,
     FW_COLOR_HUE_GAIN1_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_28,
     FW_COLOR_HUE_GAIN1_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_35,
     FW_COLOR_HUE_GAIN1_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_34,
     FW_COLOR_HUE_GAIN1_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_33,
     FW_COLOR_HUE_GAIN1_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_32,
     FW_COLOR_HUE_GAIN1_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_3,
     FW_COLOR_HUE_GAIN2_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_2,
     FW_COLOR_HUE_GAIN2_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_1,
     FW_COLOR_HUE_GAIN2_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_0,
     FW_COLOR_HUE_GAIN2_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_7,
     FW_COLOR_HUE_GAIN2_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_6,
     FW_COLOR_HUE_GAIN2_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_5,
     FW_COLOR_HUE_GAIN2_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_4,
     FW_COLOR_HUE_GAIN2_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_11,
     FW_COLOR_HUE_GAIN2_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_10,
     FW_COLOR_HUE_GAIN2_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_9,
     FW_COLOR_HUE_GAIN2_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_8,
     FW_COLOR_HUE_GAIN2_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_15,
     FW_COLOR_HUE_GAIN2_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_14,
     FW_COLOR_HUE_GAIN2_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_13,
     FW_COLOR_HUE_GAIN2_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_12,
     FW_COLOR_HUE_GAIN2_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_19,
     FW_COLOR_HUE_GAIN2_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_18,
     FW_COLOR_HUE_GAIN2_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_17,
     FW_COLOR_HUE_GAIN2_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_16,
     FW_COLOR_HUE_GAIN2_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_23,
     FW_COLOR_HUE_GAIN2_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_22,
     FW_COLOR_HUE_GAIN2_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_21,
     FW_COLOR_HUE_GAIN2_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_20,
     FW_COLOR_HUE_GAIN2_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_27,
     FW_COLOR_HUE_GAIN2_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_26,
     FW_COLOR_HUE_GAIN2_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_25,
     FW_COLOR_HUE_GAIN2_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_24,
     FW_COLOR_HUE_GAIN2_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_31,
     FW_COLOR_HUE_GAIN2_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_30,
     FW_COLOR_HUE_GAIN2_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_29,
     FW_COLOR_HUE_GAIN2_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_28,
     FW_COLOR_HUE_GAIN2_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_35,
     FW_COLOR_HUE_GAIN2_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_34,
     FW_COLOR_HUE_GAIN2_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_33,
     FW_COLOR_HUE_GAIN2_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_32,
     FW_COLOR_HUE_GAIN2_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_3,
     FW_COLOR_HUE_GAIN3_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_2,
     FW_COLOR_HUE_GAIN3_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_1,
     FW_COLOR_HUE_GAIN3_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_0,
     FW_COLOR_HUE_GAIN3_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_7,
     FW_COLOR_HUE_GAIN3_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_6,
     FW_COLOR_HUE_GAIN3_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_5,
     FW_COLOR_HUE_GAIN3_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_4,
     FW_COLOR_HUE_GAIN3_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_11,
     FW_COLOR_HUE_GAIN3_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_10,
     FW_COLOR_HUE_GAIN3_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_9,
     FW_COLOR_HUE_GAIN3_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_8,
     FW_COLOR_HUE_GAIN3_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_15,
     FW_COLOR_HUE_GAIN3_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_14,
     FW_COLOR_HUE_GAIN3_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_13,
     FW_COLOR_HUE_GAIN3_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_12,
     FW_COLOR_HUE_GAIN3_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_19,
     FW_COLOR_HUE_GAIN3_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_18,
     FW_COLOR_HUE_GAIN3_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_17,
     FW_COLOR_HUE_GAIN3_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_16,
     FW_COLOR_HUE_GAIN3_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_23,
     FW_COLOR_HUE_GAIN3_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_22,
     FW_COLOR_HUE_GAIN3_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_21,
     FW_COLOR_HUE_GAIN3_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_20,
     FW_COLOR_HUE_GAIN3_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_27,
     FW_COLOR_HUE_GAIN3_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_26,
     FW_COLOR_HUE_GAIN3_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_25,
     FW_COLOR_HUE_GAIN3_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_24,
     FW_COLOR_HUE_GAIN3_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_31,
     FW_COLOR_HUE_GAIN3_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_30,
     FW_COLOR_HUE_GAIN3_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_29,
     FW_COLOR_HUE_GAIN3_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_28,
     FW_COLOR_HUE_GAIN3_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_35,
     FW_COLOR_HUE_GAIN3_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_34,
     FW_COLOR_HUE_GAIN3_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_33,
     FW_COLOR_HUE_GAIN3_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_32,
     FW_COLOR_HUE_GAIN3_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_3,
     FW_COLOR_HUE_GAIN4_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_2,
     FW_COLOR_HUE_GAIN4_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_1,
     FW_COLOR_HUE_GAIN4_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_0,
     FW_COLOR_HUE_GAIN4_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_7,
     FW_COLOR_HUE_GAIN4_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_6,
     FW_COLOR_HUE_GAIN4_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_5,
     FW_COLOR_HUE_GAIN4_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_4,
     FW_COLOR_HUE_GAIN4_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_11,
     FW_COLOR_HUE_GAIN4_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_10,
     FW_COLOR_HUE_GAIN4_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_9,
     FW_COLOR_HUE_GAIN4_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_8,
     FW_COLOR_HUE_GAIN4_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_15,
     FW_COLOR_HUE_GAIN4_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_14,
     FW_COLOR_HUE_GAIN4_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_13,
     FW_COLOR_HUE_GAIN4_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_12,
     FW_COLOR_HUE_GAIN4_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_19,
     FW_COLOR_HUE_GAIN4_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_18,
     FW_COLOR_HUE_GAIN4_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_17,
     FW_COLOR_HUE_GAIN4_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_16,
     FW_COLOR_HUE_GAIN4_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_23,
     FW_COLOR_HUE_GAIN4_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_22,
     FW_COLOR_HUE_GAIN4_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_21,
     FW_COLOR_HUE_GAIN4_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_20,
     FW_COLOR_HUE_GAIN4_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_27,
     FW_COLOR_HUE_GAIN4_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_26,
     FW_COLOR_HUE_GAIN4_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_25,
     FW_COLOR_HUE_GAIN4_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_24,
     FW_COLOR_HUE_GAIN4_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_31,
     FW_COLOR_HUE_GAIN4_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_30,
     FW_COLOR_HUE_GAIN4_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_29,
     FW_COLOR_HUE_GAIN4_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_28,
     FW_COLOR_HUE_GAIN4_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_35,
     FW_COLOR_HUE_GAIN4_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_34,
     FW_COLOR_HUE_GAIN4_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_33,
     FW_COLOR_HUE_GAIN4_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_32,
     FW_COLOR_HUE_GAIN4_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_3,
     FW_COLOR_HUE_GAIN5_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_2,
     FW_COLOR_HUE_GAIN5_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_1,
     FW_COLOR_HUE_GAIN5_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_0,
     FW_COLOR_HUE_GAIN5_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_7,
     FW_COLOR_HUE_GAIN5_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_6,
     FW_COLOR_HUE_GAIN5_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_5,
     FW_COLOR_HUE_GAIN5_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_4,
     FW_COLOR_HUE_GAIN5_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_11,
     FW_COLOR_HUE_GAIN5_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_10,
     FW_COLOR_HUE_GAIN5_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_9,
     FW_COLOR_HUE_GAIN5_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_8,
     FW_COLOR_HUE_GAIN5_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_15,
     FW_COLOR_HUE_GAIN5_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_14,
     FW_COLOR_HUE_GAIN5_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_13,
     FW_COLOR_HUE_GAIN5_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_12,
     FW_COLOR_HUE_GAIN5_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_19,
     FW_COLOR_HUE_GAIN5_TO_HUE_19);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_18,
     FW_COLOR_HUE_GAIN5_TO_HUE_18);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_17,
     FW_COLOR_HUE_GAIN5_TO_HUE_17);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_16,
     FW_COLOR_HUE_GAIN5_TO_HUE_16);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_23,
     FW_COLOR_HUE_GAIN5_TO_HUE_23);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_22,
     FW_COLOR_HUE_GAIN5_TO_HUE_22);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_21,
     FW_COLOR_HUE_GAIN5_TO_HUE_21);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_20,
     FW_COLOR_HUE_GAIN5_TO_HUE_20);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_27,
     FW_COLOR_HUE_GAIN5_TO_HUE_27);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_26,
     FW_COLOR_HUE_GAIN5_TO_HUE_26);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_25,
     FW_COLOR_HUE_GAIN5_TO_HUE_25);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_24,
     FW_COLOR_HUE_GAIN5_TO_HUE_24);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_31,
     FW_COLOR_HUE_GAIN5_TO_HUE_31);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_30,
     FW_COLOR_HUE_GAIN5_TO_HUE_30);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_29,
     FW_COLOR_HUE_GAIN5_TO_HUE_29);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_28,
     FW_COLOR_HUE_GAIN5_TO_HUE_28);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_35,
     FW_COLOR_HUE_GAIN5_TO_HUE_35);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_34,
     FW_COLOR_HUE_GAIN5_TO_HUE_34);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_33,
     FW_COLOR_HUE_GAIN5_TO_HUE_33);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_32,
     FW_COLOR_HUE_GAIN5_TO_HUE_32);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_3,
     FW_COLOR_HUE_POINT1_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_2,
     FW_COLOR_HUE_POINT1_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_1,
     FW_COLOR_HUE_POINT1_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_0,
     FW_COLOR_HUE_POINT1_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_7,
     FW_COLOR_HUE_POINT1_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_6,
     FW_COLOR_HUE_POINT1_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_5,
     FW_COLOR_HUE_POINT1_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_4,
     FW_COLOR_HUE_POINT1_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_11,
     FW_COLOR_HUE_POINT1_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_10,
     FW_COLOR_HUE_POINT1_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_9,
     FW_COLOR_HUE_POINT1_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_8,
     FW_COLOR_HUE_POINT1_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_15,
     FW_COLOR_HUE_POINT1_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_14,
     FW_COLOR_HUE_POINT1_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_13,
     FW_COLOR_HUE_POINT1_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_12,
     FW_COLOR_HUE_POINT1_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_19,
     FW_COLOR_HUE_POINT1_HUE_19);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_18,
     FW_COLOR_HUE_POINT1_HUE_18);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_17,
     FW_COLOR_HUE_POINT1_HUE_17);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_16,
     FW_COLOR_HUE_POINT1_HUE_16);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_23,
     FW_COLOR_HUE_POINT1_HUE_23);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_22,
     FW_COLOR_HUE_POINT1_HUE_22);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_21,
     FW_COLOR_HUE_POINT1_HUE_21);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_20,
     FW_COLOR_HUE_POINT1_HUE_20);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_27,
     FW_COLOR_HUE_POINT1_HUE_27);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_26,
     FW_COLOR_HUE_POINT1_HUE_26);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_25,
     FW_COLOR_HUE_POINT1_HUE_25);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_24,
     FW_COLOR_HUE_POINT1_HUE_24);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_31,
     FW_COLOR_HUE_POINT1_HUE_31);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_30,
     FW_COLOR_HUE_POINT1_HUE_30);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_29,
     FW_COLOR_HUE_POINT1_HUE_29);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_28,
     FW_COLOR_HUE_POINT1_HUE_28);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_35,
     FW_COLOR_HUE_POINT1_HUE_35);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_34,
     FW_COLOR_HUE_POINT1_HUE_34);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_33,
     FW_COLOR_HUE_POINT1_HUE_33);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT1_HUE_32,
     FW_COLOR_HUE_POINT1_HUE_32);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_3,
     FW_COLOR_HUE_POINT2_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_2,
     FW_COLOR_HUE_POINT2_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_1,
     FW_COLOR_HUE_POINT2_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_0,
     FW_COLOR_HUE_POINT2_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_7,
     FW_COLOR_HUE_POINT2_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_6,
     FW_COLOR_HUE_POINT2_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_5,
     FW_COLOR_HUE_POINT2_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_4,
     FW_COLOR_HUE_POINT2_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_11,
     FW_COLOR_HUE_POINT2_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_10,
     FW_COLOR_HUE_POINT2_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_9,
     FW_COLOR_HUE_POINT2_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_8,
     FW_COLOR_HUE_POINT2_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_15,
     FW_COLOR_HUE_POINT2_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_14,
     FW_COLOR_HUE_POINT2_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_13,
     FW_COLOR_HUE_POINT2_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_12,
     FW_COLOR_HUE_POINT2_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_19,
     FW_COLOR_HUE_POINT2_HUE_19);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_18,
     FW_COLOR_HUE_POINT2_HUE_18);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_17,
     FW_COLOR_HUE_POINT2_HUE_17);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_16,
     FW_COLOR_HUE_POINT2_HUE_16);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_23,
     FW_COLOR_HUE_POINT2_HUE_23);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_22,
     FW_COLOR_HUE_POINT2_HUE_22);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_21,
     FW_COLOR_HUE_POINT2_HUE_21);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_20,
     FW_COLOR_HUE_POINT2_HUE_20);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_27,
     FW_COLOR_HUE_POINT2_HUE_27);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_26,
     FW_COLOR_HUE_POINT2_HUE_26);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_25,
     FW_COLOR_HUE_POINT2_HUE_25);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_24,
     FW_COLOR_HUE_POINT2_HUE_24);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_31,
     FW_COLOR_HUE_POINT2_HUE_31);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_30,
     FW_COLOR_HUE_POINT2_HUE_30);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_29,
     FW_COLOR_HUE_POINT2_HUE_29);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_28,
     FW_COLOR_HUE_POINT2_HUE_28);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_35,
     FW_COLOR_HUE_POINT2_HUE_35);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_34,
     FW_COLOR_HUE_POINT2_HUE_34);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_33,
     FW_COLOR_HUE_POINT2_HUE_33);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT2_HUE_32,
     FW_COLOR_HUE_POINT2_HUE_32);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_3,
     FW_COLOR_HUE_POINT3_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_2,
     FW_COLOR_HUE_POINT3_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_1,
     FW_COLOR_HUE_POINT3_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_0,
     FW_COLOR_HUE_POINT3_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_7,
     FW_COLOR_HUE_POINT3_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_6,
     FW_COLOR_HUE_POINT3_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_5,
     FW_COLOR_HUE_POINT3_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_4,
     FW_COLOR_HUE_POINT3_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_11,
     FW_COLOR_HUE_POINT3_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_10,
     FW_COLOR_HUE_POINT3_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_9,
     FW_COLOR_HUE_POINT3_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_8,
     FW_COLOR_HUE_POINT3_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_15,
     FW_COLOR_HUE_POINT3_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_14,
     FW_COLOR_HUE_POINT3_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_13,
     FW_COLOR_HUE_POINT3_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_12,
     FW_COLOR_HUE_POINT3_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_19,
     FW_COLOR_HUE_POINT3_HUE_19);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_18,
     FW_COLOR_HUE_POINT3_HUE_18);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_17,
     FW_COLOR_HUE_POINT3_HUE_17);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_16,
     FW_COLOR_HUE_POINT3_HUE_16);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_23,
     FW_COLOR_HUE_POINT3_HUE_23);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_22,
     FW_COLOR_HUE_POINT3_HUE_22);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_21,
     FW_COLOR_HUE_POINT3_HUE_21);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_20,
     FW_COLOR_HUE_POINT3_HUE_20);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_27,
     FW_COLOR_HUE_POINT3_HUE_27);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_26,
     FW_COLOR_HUE_POINT3_HUE_26);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_25,
     FW_COLOR_HUE_POINT3_HUE_25);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_24,
     FW_COLOR_HUE_POINT3_HUE_24);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_31,
     FW_COLOR_HUE_POINT3_HUE_31);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_30,
     FW_COLOR_HUE_POINT3_HUE_30);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_29,
     FW_COLOR_HUE_POINT3_HUE_29);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_28,
     FW_COLOR_HUE_POINT3_HUE_28);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_35,
     FW_COLOR_HUE_POINT3_HUE_35);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_34,
     FW_COLOR_HUE_POINT3_HUE_34);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_33,
     FW_COLOR_HUE_POINT3_HUE_33);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_HUE_POINT3_HUE_32,
     FW_COLOR_HUE_POINT3_HUE_32);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_3,
     FW_COLOR_LUMA_GAIN1_TO_HUE_3);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_2,
     FW_COLOR_LUMA_GAIN1_TO_HUE_2);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_1,
     FW_COLOR_LUMA_GAIN1_TO_HUE_1);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_0,
     FW_COLOR_LUMA_GAIN1_TO_HUE_0);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_7,
     FW_COLOR_LUMA_GAIN1_TO_HUE_7);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_6,
     FW_COLOR_LUMA_GAIN1_TO_HUE_6);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_5,
     FW_COLOR_LUMA_GAIN1_TO_HUE_5);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_4,
     FW_COLOR_LUMA_GAIN1_TO_HUE_4);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_11,
     FW_COLOR_LUMA_GAIN1_TO_HUE_11);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_10,
     FW_COLOR_LUMA_GAIN1_TO_HUE_10);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_9,
     FW_COLOR_LUMA_GAIN1_TO_HUE_9);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_8,
     FW_COLOR_LUMA_GAIN1_TO_HUE_8);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_15,
     FW_COLOR_LUMA_GAIN1_TO_HUE_15);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_14,
     FW_COLOR_LUMA_GAIN1_TO_HUE_14);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_13,
     FW_COLOR_LUMA_GAIN1_TO_HUE_13);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_12,
     FW_COLOR_LUMA_GAIN1_TO_HUE_12);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_G_SATURATION,
     FW_COLOR_G_SATURATION);
  _M(pExif_info, SmoothFWCOLOR, COLOR_FW_COLOR_G_HUE, FW_COLOR_G_HUE);
}

/*
 * This is the function Print LOG of FWLMC
 */
MVOID LOG_FWLMC(isp_fwlmc_Param& SmoothFWLMC) {
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W1_EN: %d\n",
               SmoothFWLMC.FW_LMC_W1_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W2_EN: %d\n",
               SmoothFWLMC.FW_LMC_W2_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W3_EN: %d\n",
               SmoothFWLMC.FW_LMC_W3_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W1_INK_EN: %d\n",
               SmoothFWLMC.FW_LMC_W1_INK_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W2_INK_EN: %d\n",
               SmoothFWLMC.FW_LMC_W2_INK_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W3_INK_EN: %d\n",
               SmoothFWLMC.FW_LMC_W3_INK_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W1_WGT_EN: %d\n",
               SmoothFWLMC.FW_LMC_W1_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W2_WGT_EN: %d\n",
               SmoothFWLMC.FW_LMC_W2_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_W3_WGT_EN: %d\n",
               SmoothFWLMC.FW_LMC_W3_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_CFG_0_rsv_9: %d\n",
               SmoothFWLMC.FW_LMC_CFG_0_rsv_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_H_W1_L: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_H_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_H_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_H_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_H_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_H_W1_U: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_H_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_H_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_L: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_Y_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_Y_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_Y_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_Y_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_U: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_Y_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_Y_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_S_W1_L: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_S_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_S_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_S_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_S_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_S_W1_U: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_S_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_S_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W1_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_H_W1_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_WGT_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_WGT_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W1_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_S_W1_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W1_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_Y_W1_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W1_WGT_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W1_WGT_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_H_W2_L: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_H_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_H_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_H_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_H_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_H_W2_U: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_H_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_H_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_L: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_Y_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_Y_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_Y_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_Y_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_U: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_Y_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_Y_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_S_W2_L: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_S_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_S_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_S_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_S_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_S_W2_U: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_S_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_S_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W2_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_H_W2_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_WGT_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_WGT_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W2_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_S_W2_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W2_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_Y_W2_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W2_WGT_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W2_WGT_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_H_W3_L: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_H_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_H_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_H_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_H_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_H_W3_U: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_H_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_H_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_L: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_Y_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_Y_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_Y_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_Y_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_U: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_Y_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_Y_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_POINT1: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_POINT1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_POINT0: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_POINT0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_S_W3_L: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_L);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_S_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_S_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_POINT4: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_POINT4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_POINT3: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_POINT3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_POINT2: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_POINT2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_S_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_S_1_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_SLOPE1: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_SLOPE1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_SLOPE0: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_SLOPE0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_LMC_S_W3_U: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_U);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_S_2_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_S_2_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_SLOPE5: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_SLOPE5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_SLOPE4: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_SLOPE4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_SLOPE3: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_SLOPE3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_SLOPE2: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_SLOPE2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_H_W3_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_H_W3_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_WGT_0_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_WGT_0_rsv_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_S_W3_WGT_LSLOPE: %d\n",
               SmoothFWLMC.FW_LMC_S_W3_WGT_LSLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_Y_W3_WGT_USLOPE: %d\n",
               SmoothFWLMC.FW_LMC_Y_W3_WGT_USLOPE);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_LMC_W3_WGT_1_rsv_30: %d\n",
               SmoothFWLMC.FW_LMC_W3_WGT_1_rsv_30);
}

/*
 * This is the function Print LOG of FWCOLORSAT
 * GAIN1~GAINx
 */
MVOID LOG_FWCOLORSAT(isp_fwcolorsat_Param& SmoothFWCOLORSAT) {
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN2_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN2_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN3_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN3_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN4_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN4_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN5_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN5_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN6_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN6_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN8_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN8_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN9_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN9_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN10_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN10_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN11_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN11_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN12_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN12_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN13_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN13_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN14_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN14_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_GAIN15_TO_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN15_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT1_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT1_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT2_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT2_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT3_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT3_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT4_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT4_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_3: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_2: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_1: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_0: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_7: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_6: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_5: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_4: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_11: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_10: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_9: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_8: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_15: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_14: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_13: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_12: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_19: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_18: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_17: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_16: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_23: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_22: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_21: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_20: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_27: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_26: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_25: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_24: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_31: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_30: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_29: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_28: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_35: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_34: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_33: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_SAT_POINT5_HUE_32: %d\n",
               SmoothFWCOLORSAT.FW_COLOR_SAT_POINT5_HUE_32);
}

/*
 * This is the function Print LOG of FWCOLOR
 * include Hue Gain, Hue Point and Luma Gain
 */
MVOID LOG_FWCOLOR(isp_fwcolor_Param& SmoothFWCOLOR) {
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_19: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_18: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_17: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_16: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_23: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_22: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_21: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_20: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_27: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_26: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_25: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_24: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_31: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_30: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_29: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_28: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_35: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_34: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_33: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN1_TO_HUE_32: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN1_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_19: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_18: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_17: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_16: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_23: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_22: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_21: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_20: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_27: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_26: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_25: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_24: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_31: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_30: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_29: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_28: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_35: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_34: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_33: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN2_TO_HUE_32: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN2_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_19: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_18: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_17: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_16: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_23: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_22: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_21: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_20: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_27: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_26: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_25: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_24: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_31: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_30: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_29: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_28: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_35: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_34: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_33: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN3_TO_HUE_32: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN3_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_19: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_18: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_17: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_16: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_23: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_22: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_21: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_20: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_27: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_26: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_25: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_24: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_31: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_30: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_29: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_28: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_35: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_34: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_33: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN4_TO_HUE_32: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN4_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_19: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_18: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_17: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_16: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_23: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_22: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_21: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_20: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_27: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_26: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_25: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_24: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_31: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_30: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_29: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_28: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_35: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_34: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_33: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_32: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_19: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_18: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_17: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_16: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_23: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_22: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_21: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_20: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_27: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_26: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_25: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_24: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_31: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_30: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_29: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_28: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_35: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_34: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_33: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT1_HUE_32: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT1_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_19: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_18: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_17: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_16: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_23: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_22: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_21: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_20: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_27: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_26: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_25: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_24: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_31: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_30: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_29: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_28: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_35: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_34: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_33: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT2_HUE_32: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_32);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_12);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_19: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_19);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_18: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_18);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_17: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_17);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_16: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_16);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_23: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_23);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_22: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_22);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_21: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_21);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_20: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_20);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_27: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_27);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_26: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_26);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_25: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_25);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_24: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_24);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_31: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_31);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_30: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_30);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_29: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_29);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_28: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_28);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_35: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_35);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_34: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_34);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_33: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_33);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_HUE_POINT3_HUE_32: %d\n",
               SmoothFWCOLOR.FW_COLOR_HUE_POINT3_HUE_32);
  /*  // Luma by hue - not print
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_3);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_2);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_1);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_0);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_7: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_7);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_5);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_4);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_11: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_11);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_10: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_10);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_9: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_9);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_8: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_8);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_15: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_15);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_14: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_14);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_13: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_13);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_LUMA_GAIN1_TO_HUE_12: %d\n",
               SmoothFWCOLOR.FW_COLOR_LUMA_GAIN1_TO_HUE_12);
  */
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_COLOR_RSV_0: %d\n",
               SmoothFWCOLOR.FW_COLOR_RSV_0);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_COLOR_RSV_1: %d\n",
               SmoothFWCOLOR.FW_COLOR_RSV_1);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_COLOR_RSV_2: %d\n",
               SmoothFWCOLOR.FW_COLOR_RSV_2);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_COLOR_RSV_3: %d\n",
               SmoothFWCOLOR.FW_COLOR_RSV_3);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_COLOR_RSV_4: %d\n",
               SmoothFWCOLOR.FW_COLOR_RSV_4);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_COLOR_RSV_5: %d\n",
               SmoothFWCOLOR.FW_COLOR_RSV_5);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_COLOR_RSV_6: %d\n",
               SmoothFWCOLOR.FW_COLOR_RSV_6);
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] SW_COLOR_FW_COLOR_G_SATURATION:%d\n",
               SmoothFWCOLOR.FW_COLOR_G_SATURATION);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_FW_COLOR_G_HUE:%d\n",
               SmoothFWCOLOR.FW_COLOR_G_HUE);
}

#if defined(ISP_HAL_MT8195)
/*
 * This is the function Print LOG of C3D table
 */
MVOID LOG_C3DTBL(ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL) {
  for (int i = 0; i < TBL_SIZE; ++i) {
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] TNC_C3D_LUT %d: %u, R G B = %d %d %d\n", (i + 1),
                 rSmoothCOLOR_TBL.c3d_lut[i],
                 rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_R,
                 rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_G,
                 rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_B);
    // C3D log idx start from 1
  }
}
#endif

/*
 * This is the function Print LOG of C3D table for algo assign value version
 */
MVOID LOG_C3DTBL_DRV(mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL,
                     MUINT32 c3dlut_num) {
  for (int i = 0; i < c3dlut_num; ++i) {
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] TNC_C3D_LUT %d: %u, R G B = %d %d %d\n", (i + 1),
                 rSmoothCOLOR_TBL.TNC_C3D_LUT[i].val,
                 rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_R,
                 rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_G,
                 rSmoothCOLOR_TBL.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_B);
    // C3D log idx start from 1
  }
}

#if defined(ISP_HAL_MT8195)
/*
 * This is the function Print LOG of HW COLOR registers
 */
MVOID LOG_COLORLIST(ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL) {
  /*
// C1D - not print
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_000_001: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_000_001.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_002_003: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_002_003.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_004_005: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_004_005.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_006_007: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_006_007.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_008_009: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_008_009.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_010_011: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_010_011.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_012_013: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_012_013.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_014_015: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_014_015.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_016_017: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_016_017.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_018_019: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_018_019.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_020_021: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_020_021.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_022_023: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_022_023.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_024_025: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_024_025.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_026_027: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_026_027.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_028_029: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_028_029.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_030_031: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_030_031.val));
*/
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_WGT_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_INK_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_INK_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_WGT_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_INK_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W2_INK_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_WGT_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_INK_EN: %d\n",
               rSmoothCOLOR_TBL.lmc_cfg.bits.TNC_LMC_W1_INK_EN);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_R_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_L,
               rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_POINT0,
               rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT1,
               rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT2,
               rSmoothCOLOR_TBL.lmc_w1_r_1.bits.TNC_LMC_W1_R_POINT3,
               rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_POINT4,
               rSmoothCOLOR_TBL.lmc_w1_r_0.bits.TNC_LMC_W1_R_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_R_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w1_r_2.bits.TNC_LMC_W1_R_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w1_r_3.bits.TNC_LMC_W1_R_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_R_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_r_4.bits.TNC_LMC_W1_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w1_r_4.bits.TNC_LMC_W1_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_G_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_L,
               rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_POINT0,
               rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT1,
               rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT2,
               rSmoothCOLOR_TBL.lmc_w1_g_1.bits.TNC_LMC_W1_G_POINT3,
               rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_POINT4,
               rSmoothCOLOR_TBL.lmc_w1_g_0.bits.TNC_LMC_W1_G_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_G_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w1_g_2.bits.TNC_LMC_W1_G_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w1_g_3.bits.TNC_LMC_W1_G_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_G_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_g_4.bits.TNC_LMC_W1_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w1_g_4.bits.TNC_LMC_W1_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_B_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_L,
               rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_POINT0,
               rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT1,
               rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT2,
               rSmoothCOLOR_TBL.lmc_w1_b_1.bits.TNC_LMC_W1_B_POINT3,
               rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_POINT4,
               rSmoothCOLOR_TBL.lmc_w1_b_0.bits.TNC_LMC_W1_B_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_B_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w1_b_2.bits.TNC_LMC_W1_B_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w1_b_3.bits.TNC_LMC_W1_B_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_B_WGT_L/U= %d %d\n",
               rSmoothCOLOR_TBL.lmc_w1_b_4.bits.TNC_LMC_W1_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w1_b_4.bits.TNC_LMC_W1_B_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_R_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_L,
               rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_POINT0,
               rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT1,
               rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT2,
               rSmoothCOLOR_TBL.lmc_w2_r_1.bits.TNC_LMC_W2_R_POINT3,
               rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_POINT4,
               rSmoothCOLOR_TBL.lmc_w2_r_0.bits.TNC_LMC_W2_R_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_R_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w2_r_2.bits.TNC_LMC_W2_R_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w2_r_3.bits.TNC_LMC_W2_R_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_R_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.lmc_w2_r_4.bits.TNC_LMC_W2_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w2_r_4.bits.TNC_LMC_W2_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_G_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_L,
               rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_POINT0,
               rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT1,
               rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT2,
               rSmoothCOLOR_TBL.lmc_w2_g_1.bits.TNC_LMC_W2_G_POINT3,
               rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_POINT4,
               rSmoothCOLOR_TBL.lmc_w2_g_0.bits.TNC_LMC_W2_G_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_G_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w2_g_2.bits.TNC_LMC_W2_G_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w2_g_3.bits.TNC_LMC_W2_G_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_G_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.lmc_w2_g_4.bits.TNC_LMC_W2_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w2_g_4.bits.TNC_LMC_W2_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_B_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_L,
               rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_POINT0,
               rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT1,
               rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT2,
               rSmoothCOLOR_TBL.lmc_w2_b_1.bits.TNC_LMC_W2_B_POINT3,
               rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_POINT4,
               rSmoothCOLOR_TBL.lmc_w2_b_0.bits.TNC_LMC_W2_B_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_B_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               __FUNCTION__,
               rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w2_b_2.bits.TNC_LMC_W2_B_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w2_b_3.bits.TNC_LMC_W2_B_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_B_WGT_L/U= %d %d\n",
               rSmoothCOLOR_TBL.lmc_w2_b_4.bits.TNC_LMC_W2_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w2_b_4.bits.TNC_LMC_W2_B_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_R_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_L,
               rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_POINT0,
               rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT1,
               rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT2,
               rSmoothCOLOR_TBL.lmc_w3_r_1.bits.TNC_LMC_W3_R_POINT3,
               rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_POINT4,
               rSmoothCOLOR_TBL.lmc_w3_r_0.bits.TNC_LMC_W3_R_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_R_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w3_r_2.bits.TNC_LMC_W3_R_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w3_r_3.bits.TNC_LMC_W3_R_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_R_WGT_L/U= %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_r_4.bits.TNC_LMC_W3_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w3_r_4.bits.TNC_LMC_W3_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_G_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_L,
               rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_POINT0,
               rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT1,
               rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT2,
               rSmoothCOLOR_TBL.lmc_w3_g_1.bits.TNC_LMC_W3_G_POINT3,
               rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_POINT4,
               rSmoothCOLOR_TBL.lmc_w3_g_0.bits.TNC_LMC_W3_G_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_G_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w3_g_2.bits.TNC_LMC_W3_G_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w3_g_3.bits.TNC_LMC_W3_G_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_G_WGT_L/U= %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_g_4.bits.TNC_LMC_W3_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w3_g_4.bits.TNC_LMC_W3_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_B_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_L,
               rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_POINT0,
               rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT1,
               rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT2,
               rSmoothCOLOR_TBL.lmc_w3_b_1.bits.TNC_LMC_W3_B_POINT3,
               rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_POINT4,
               rSmoothCOLOR_TBL.lmc_w3_b_0.bits.TNC_LMC_W3_B_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_B_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_SLOPE0,
               rSmoothCOLOR_TBL.lmc_w3_b_2.bits.TNC_LMC_W3_B_SLOPE1,
               rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE2,
               rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE3,
               rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE4,
               rSmoothCOLOR_TBL.lmc_w3_b_3.bits.TNC_LMC_W3_B_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_B_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.lmc_w3_b_4.bits.TNC_LMC_W3_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.lmc_w3_b_4.bits.TNC_LMC_W3_B_WGT_USLOPE);

  /*
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_CFG: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_cfg.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_R_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_r_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_R_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_r_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_R_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_r_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_R_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_r_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_R_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_r_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_G_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_g_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_G_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_g_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_G_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_g_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_G_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_g_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_G_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_g_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_B_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_b_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_B_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_b_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_B_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_b_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_B_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_b_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_B_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w1_b_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_R_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_r_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_R_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_r_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_R_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_r_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_R_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_r_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_R_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_r_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_G_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_g_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_G_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_g_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_G_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_g_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_G_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_g_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_G_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_g_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_B_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_b_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_B_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_b_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_B_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_b_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_B_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_b_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_B_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w2_b_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_R_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_r_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_R_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_r_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_R_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_r_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_R_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_r_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_R_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_r_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_G_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_g_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_G_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_g_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_G_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_g_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_G_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_g_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_G_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_g_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_B_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_b_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_B_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_b_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_B_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_b_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_B_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_b_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_B_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.lmc_w3_b_4.val));
  */

  /*
  // Color 3.0 - not print
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CFG_MAIN: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cfg_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_C_BOOST_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_c_boost_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_C_BOOST_MAIN_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_c_boost_main_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_LUMA_ADJ: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_luma_adj.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_G_PIC_ADJ_MAIN_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_g_pic_adj_main_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_G_PIC_ADJ_MAIN_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_g_pic_adj_main_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_Y_SLOPE_1_0_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_y_slope_1_0_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_Y_SLOPE_3_2_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_y_slope_3_2_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_Y_SLOPE_5_4_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_y_slope_5_4_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_Y_SLOPE_7_6_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_y_slope_7_6_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_Y_SLOPE_9_8_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_y_slope_9_8_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_Y_SLOPE_11_10_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_y_slope_11_10_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_Y_SLOPE_13_12_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_y_slope_13_12_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_Y_SLOPE_15_14_MAIN: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_y_slope_15_14_main.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_LOCAL_HUE_CD_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_local_hue_cd_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_LOCAL_HUE_CD_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_local_hue_cd_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_LOCAL_HUE_CD_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_local_hue_cd_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_LOCAL_HUE_CD_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_local_hue_cd_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_LOCAL_HUE_CD_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_local_hue_cd_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain1_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain1_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain1_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain1_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain1_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain2_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain2_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain2_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain2_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain2_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain3_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain3_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain3_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain3_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_gain3_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT1_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point1_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT1_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point1_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT1_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point1_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT1_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point1_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT1_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point1_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT2_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point2_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT2_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point2_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT2_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point2_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT2_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point2_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug,
      "[SCOLOR] TNC_DIP_COLOR_PARTIAL_SAT_POINT2_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_partial_sat_point2_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y0_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y0_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y0_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y0_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y0_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y0_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y0_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y0_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y0_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y0_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y64_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y64_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y64_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y64_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y64_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y64_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y64_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y64_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y64_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y64_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y128_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y128_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y128_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y128_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y128_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y128_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y128_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y128_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y128_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y128_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y192_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y192_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y192_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y192_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y192_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y192_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y192_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y192_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y192_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y192_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y256_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y256_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y256_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y256_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y256_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y256_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y256_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y256_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_S_GAIN_BY_Y256_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_s_gain_by_y256_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_LSP_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_lsp_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_LSP_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_lsp_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_CONTROL: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_control.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_HUE_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_hue_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_HUE_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_hue_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_HUE_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_hue_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_HUE_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_hue_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_HUE_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_hue_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W1_LUMA_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_luma_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W1_LUMA_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_luma_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W1_LUMA_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_luma_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W1_LUMA_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_luma_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W1_LUMA_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_luma_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_SAT_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_sat_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_SAT_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_sat_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_SAT_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_sat_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_SAT_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_sat_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W1_SAT_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w1_sat_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_HUE_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_hue_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_HUE_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_hue_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_HUE_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_hue_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_HUE_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_hue_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_HUE_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_hue_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W2_LUMA_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_luma_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W2_LUMA_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_luma_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W2_LUMA_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_luma_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W2_LUMA_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_luma_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W2_LUMA_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_luma_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_SAT_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_sat_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_SAT_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_sat_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_SAT_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_sat_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_SAT_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_sat_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W2_SAT_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w2_sat_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_HUE_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_hue_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_HUE_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_hue_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_HUE_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_hue_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_HUE_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_hue_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_HUE_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_hue_4.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W3_LUMA_0: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_luma_0.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W3_LUMA_1: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_luma_1.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W3_LUMA_2: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_luma_2.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W3_LUMA_3: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_luma_3.val));
  COLOR_LOG_IF(
      bSmoothColorOutDebug, "[SCOLOR] TNC_DIP_COLOR_CM_W3_LUMA_4: %u\n",
      static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_luma_4.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_SAT_0: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_sat_0.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_SAT_1: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_sat_1.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_SAT_2: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_sat_2.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_SAT_3: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_sat_3.val));
  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_DIP_COLOR_CM_W3_SAT_4: %u\n",
               static_cast<UINT32>(rSmoothCOLOR_TBL.dip_color_cm_w3_sat_4.val));
  */
}
#endif

/*
 * This is the function Print LOG of HW COLOR registers
 */
MVOID LOG_COLORLIST_DRV(mtk_img_uapi_regmap_raw_tnc& rSmoothCOLOR_TBL) {
  /*
// C1D - not print
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_000_001: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_000_001.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_002_003: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_002_003.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_004_005: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_004_005.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_006_007: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_006_007.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_008_009: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_008_009.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_010_011: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_010_011.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_012_013: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_012_013.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_014_015: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_014_015.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_016_017: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_016_017.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_018_019: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_018_019.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_020_021: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_020_021.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_022_023: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_022_023.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_024_025: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_024_025.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_026_027: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_026_027.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_028_029: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_028_029.val));
COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_C1D_030_031: %u\n",
         static_cast<UINT32>(rSmoothCOLOR_TBL.c3d_c1d_030_031.val));
*/
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_WGT_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_INK_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_INK_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_WGT_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_INK_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W2_INK_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_WGT_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_WGT_EN);
  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_INK_EN: %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_CFG.bits.TNC_LMC_W1_INK_EN);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_R_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_L,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_R_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_R_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_G_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_L,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_G_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_G_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_B_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_L,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W1_B_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W1_B_WGT_L/U= %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_R_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_L,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_R_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_R_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_G_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_L,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_G_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_G_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_B_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_L,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W2_B_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W2_B_WGT_L/U= %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_R_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_L,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_R_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_R_WGT_L/U= %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_G_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_L,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_G_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_G_WGT_L/U= %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_USLOPE);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_B_L/0/1/2/3/4/U"
               " POINT: %d %d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_L,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_POINT0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_POINT4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_U);

  COLOR_LOG_IF(bSmoothColorOutDebug,
               "[SCOLOR] TNC_LMC_W3_B_SLOPE 0/1/2/3/4/5: "
               "%d %d %d %d %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE0,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE1,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE2,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE3,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE4,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE5);

  COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_LMC_W3_B_WGT_L/U: %d %d\n",
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_LSLOPE,
               rSmoothCOLOR_TBL.TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_USLOPE);
}

MVOID LOG_ColorInfo(Color_Info& rColorInfo,
                    const isp_colorparam_Param& ParamsInRam) {
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] rColorInfo "
                 "SW_COLOR_COLOR_EN: %d\n",
                 rColorInfo.u4TNC_COLOR_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] rColorInfo "
                 "SW_COLOR_C3D_EN: %d\n",
                 rColorInfo.u4TNC_C3D_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] rColorInfo "
                 "SW_COLOR_LMC_EN: %d\n",
                 rColorInfo.u4TNC_LMC_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] rColorInfo "
                 "SW_COLOR_NO_PREF_CCT: %d\n",
                 rColorInfo.NoPrefCCT);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] rColorInfo "
                 "SW_COLOR_NO_PREFGAIN_0: %d\n",
                 rColorInfo.AWB_NoPrefGain[0]);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] rColorInfo "
                 "SW_COLOR_NO_PREFGAIN_1: %d\n",
                 rColorInfo.AWB_NoPrefGain[1]);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] rColorInfo "
                 "SW_COLOR_NO_PREFGAIN_2: %d\n",
                 rColorInfo.AWB_NoPrefGain[2]);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] rColorInfo SW_COLOR_REAL_LV: "
                 " %d\n",
                 rColorInfo.RealLV);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_NVRAM_VER: %d\n",
                 ParamsInRam.COLOR_PARAM_VER);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LUM_SPEED: %d\n",
                 ParamsInRam.COLOR_PARAM_LUM_SPD);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_HUE_SPEED: %d\n",
                 ParamsInRam.COLOR_PARAM_HUE_SPD);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_SAT_SPEED: %d\n",
                 ParamsInRam.COLOR_PARAM_SAT_SPD);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LSP_LV_TH: %d\n",
                 ParamsInRam.COLOR_PARAM_LV_TH);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_CAP_SMOOTH_EN: %d\n",
                 ParamsInRam.COLOR_PARAM_CAP_SMOOTH_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_RSV0: %d\n",
                 ParamsInRam.COLOR_PARAM_RSV_0);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_RSV1: %d\n",
                 ParamsInRam.COLOR_PARAM_RSV_1);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_RSV2: %d\n",
                 ParamsInRam.COLOR_PARAM_RSV_2);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_RSV3: %d\n",
                 ParamsInRam.COLOR_PARAM_RSV_3);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] SW_COLOR_FW_COLOR_TUNING_MODE: %d\n",
                 ParamsInRam.FW_COLOR_ADVANCE_MODE);
}

MVOID Check_TNC_C3D_pTNC(mtk_img_uapi_regmap_raw_tnc* pTNC,
                         MUINT32 c3dlut_num) {
    COLOR_LOG_IF(debugDump, "[%s()] RD check C3D final driver registers log\n",
                 __FUNCTION__);
    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC C1D 000~007 result ="
                 " %d, %d, %d, %d, %d, %d, %d, %d\n",
                 __FUNCTION__, pTNC->TNC_C3D_C1D_000_001.bits.TNC_C1D_000,
                 pTNC->TNC_C3D_C1D_000_001.bits.TNC_C1D_001,
                 pTNC->TNC_C3D_C1D_002_003.bits.TNC_C1D_002,
                 pTNC->TNC_C3D_C1D_002_003.bits.TNC_C1D_003,
                 pTNC->TNC_C3D_C1D_004_005.bits.TNC_C1D_004,
                 pTNC->TNC_C3D_C1D_004_005.bits.TNC_C1D_005,
                 pTNC->TNC_C3D_C1D_006_007.bits.TNC_C1D_006,
                 pTNC->TNC_C3D_C1D_006_007.bits.TNC_C1D_007);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC C1D 008~015 result ="
                 " %d, %d, %d, %d, %d, %d, %d, %d\n",
                 __FUNCTION__, pTNC->TNC_C3D_C1D_008_009.bits.TNC_C1D_008,
                 pTNC->TNC_C3D_C1D_008_009.bits.TNC_C1D_009,
                 pTNC->TNC_C3D_C1D_010_011.bits.TNC_C1D_010,
                 pTNC->TNC_C3D_C1D_010_011.bits.TNC_C1D_011,
                 pTNC->TNC_C3D_C1D_012_013.bits.TNC_C1D_012,
                 pTNC->TNC_C3D_C1D_012_013.bits.TNC_C1D_013,
                 pTNC->TNC_C3D_C1D_014_015.bits.TNC_C1D_014,
                 pTNC->TNC_C3D_C1D_014_015.bits.TNC_C1D_015);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC C1D 016~023 result ="
                 " %d, %d, %d, %d, %d, %d, %d, %d\n",
                 __FUNCTION__, pTNC->TNC_C3D_C1D_016_017.bits.TNC_C1D_016,
                 pTNC->TNC_C3D_C1D_016_017.bits.TNC_C1D_017,
                 pTNC->TNC_C3D_C1D_018_019.bits.TNC_C1D_018,
                 pTNC->TNC_C3D_C1D_018_019.bits.TNC_C1D_019,
                 pTNC->TNC_C3D_C1D_020_021.bits.TNC_C1D_020,
                 pTNC->TNC_C3D_C1D_020_021.bits.TNC_C1D_021,
                 pTNC->TNC_C3D_C1D_022_023.bits.TNC_C1D_022,
                 pTNC->TNC_C3D_C1D_022_023.bits.TNC_C1D_023);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC C1D 024~031 result ="
                 " %d, %d, %d, %d, %d, %d, %d, %d\n",
                 __FUNCTION__, pTNC->TNC_C3D_C1D_024_025.bits.TNC_C1D_024,
                 pTNC->TNC_C3D_C1D_024_025.bits.TNC_C1D_025,
                 pTNC->TNC_C3D_C1D_026_027.bits.TNC_C1D_026,
                 pTNC->TNC_C3D_C1D_026_027.bits.TNC_C1D_027,
                 pTNC->TNC_C3D_C1D_028_029.bits.TNC_C1D_028,
                 pTNC->TNC_C3D_C1D_028_029.bits.TNC_C1D_029,
                 pTNC->TNC_C3D_C1D_030_031.bits.TNC_C1D_030,
                 pTNC->TNC_C3D_C1D_030_031.bits.TNC_C1D_031);

    for (int i = 0; i < c3dlut_num; ++i) {
      COLOR_LOG_IF(debugDump, "[%s()] pTNC C3D result %d R G B = %d %d %d\n",
                   __FUNCTION__, i, pTNC->TNC_C3D_LUT[i].bits.TNC_C3D_LUT_R,
                   pTNC->TNC_C3D_LUT[i].bits.TNC_C3D_LUT_G,
                   pTNC->TNC_C3D_LUT[i].bits.TNC_C3D_LUT_B);
    }
}

MVOID Check_TNC_LMC_pTNC(mtk_img_uapi_regmap_raw_tnc* pTNC) {
    COLOR_LOG_IF(debugDump, "[%s()] RD check LMC final driver registers log\n",
                 __FUNCTION__);
    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W1_EN/WGT_EN/INK_EN"
                 " = %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_CFG.bits.TNC_LMC_W1_EN,
                 pTNC->TNC_LMC_CFG.bits.TNC_LMC_W1_WGT_EN,
                 pTNC->TNC_LMC_CFG.bits.TNC_LMC_W1_INK_EN);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W2_EN/WGT_EN/INK_EN"
                 " = %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_CFG.bits.TNC_LMC_W2_EN,
                 pTNC->TNC_LMC_CFG.bits.TNC_LMC_W2_WGT_EN,
                 pTNC->TNC_LMC_CFG.bits.TNC_LMC_W2_INK_EN);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W3_EN/WGT_EN/INK_EN"
                 " = %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_CFG.bits.TNC_LMC_W3_EN,
                 pTNC->TNC_LMC_CFG.bits.TNC_LMC_W3_WGT_EN,
                 pTNC->TNC_LMC_CFG.bits.TNC_LMC_W3_INK_EN);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W1_R_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_L,
                 pTNC->TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_POINT0,
                 pTNC->TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT1,
                 pTNC->TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT2,
                 pTNC->TNC_LMC_W1_R_1.bits.TNC_LMC_W1_R_POINT3,
                 pTNC->TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_POINT4,
                 pTNC->TNC_LMC_W1_R_0.bits.TNC_LMC_W1_R_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W1_R_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE0,
                 pTNC->TNC_LMC_W1_R_2.bits.TNC_LMC_W1_R_SLOPE1,
                 pTNC->TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE2,
                 pTNC->TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE3,
                 pTNC->TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE4,
                 pTNC->TNC_LMC_W1_R_3.bits.TNC_LMC_W1_R_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W1_R_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_LSLOPE,
                 pTNC->TNC_LMC_W1_R_4.bits.TNC_LMC_W1_R_WGT_USLOPE);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W1_G_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_L,
                 pTNC->TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_POINT0,
                 pTNC->TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT1,
                 pTNC->TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT2,
                 pTNC->TNC_LMC_W1_G_1.bits.TNC_LMC_W1_G_POINT3,
                 pTNC->TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_POINT4,
                 pTNC->TNC_LMC_W1_G_0.bits.TNC_LMC_W1_G_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W1_G_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE0,
                 pTNC->TNC_LMC_W1_G_2.bits.TNC_LMC_W1_G_SLOPE1,
                 pTNC->TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE2,
                 pTNC->TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE3,
                 pTNC->TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE4,
                 pTNC->TNC_LMC_W1_G_3.bits.TNC_LMC_W1_G_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W1_G_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_LSLOPE,
                 pTNC->TNC_LMC_W1_G_4.bits.TNC_LMC_W1_G_WGT_USLOPE);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W1_B_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_L,
                 pTNC->TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_POINT0,
                 pTNC->TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT1,
                 pTNC->TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT2,
                 pTNC->TNC_LMC_W1_B_1.bits.TNC_LMC_W1_B_POINT3,
                 pTNC->TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_POINT4,
                 pTNC->TNC_LMC_W1_B_0.bits.TNC_LMC_W1_B_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W1_B_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE0,
                 pTNC->TNC_LMC_W1_B_2.bits.TNC_LMC_W1_B_SLOPE1,
                 pTNC->TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE2,
                 pTNC->TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE3,
                 pTNC->TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE4,
                 pTNC->TNC_LMC_W1_B_3.bits.TNC_LMC_W1_B_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W1_B_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_LSLOPE,
                 pTNC->TNC_LMC_W1_B_4.bits.TNC_LMC_W1_B_WGT_USLOPE);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W2_R_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_L,
                 pTNC->TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_POINT0,
                 pTNC->TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT1,
                 pTNC->TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT2,
                 pTNC->TNC_LMC_W2_R_1.bits.TNC_LMC_W2_R_POINT3,
                 pTNC->TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_POINT4,
                 pTNC->TNC_LMC_W2_R_0.bits.TNC_LMC_W2_R_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W2_R_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE0,
                 pTNC->TNC_LMC_W2_R_2.bits.TNC_LMC_W2_R_SLOPE1,
                 pTNC->TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE2,
                 pTNC->TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE3,
                 pTNC->TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE4,
                 pTNC->TNC_LMC_W2_R_3.bits.TNC_LMC_W2_R_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W2_R_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_LSLOPE,
                 pTNC->TNC_LMC_W2_R_4.bits.TNC_LMC_W2_R_WGT_USLOPE);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W2_G_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_L,
                 pTNC->TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_POINT0,
                 pTNC->TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT1,
                 pTNC->TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT2,
                 pTNC->TNC_LMC_W2_G_1.bits.TNC_LMC_W2_G_POINT3,
                 pTNC->TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_POINT4,
                 pTNC->TNC_LMC_W2_G_0.bits.TNC_LMC_W2_G_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W2_G_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE0,
                 pTNC->TNC_LMC_W2_G_2.bits.TNC_LMC_W2_G_SLOPE1,
                 pTNC->TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE2,
                 pTNC->TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE3,
                 pTNC->TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE4,
                 pTNC->TNC_LMC_W2_G_3.bits.TNC_LMC_W2_G_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W2_G_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_LSLOPE,
                 pTNC->TNC_LMC_W2_G_4.bits.TNC_LMC_W2_G_WGT_USLOPE);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W2_B_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_L,
                 pTNC->TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_POINT0,
                 pTNC->TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT1,
                 pTNC->TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT2,
                 pTNC->TNC_LMC_W2_B_1.bits.TNC_LMC_W2_B_POINT3,
                 pTNC->TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_POINT4,
                 pTNC->TNC_LMC_W2_B_0.bits.TNC_LMC_W2_B_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W2_B_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE0,
                 pTNC->TNC_LMC_W2_B_2.bits.TNC_LMC_W2_B_SLOPE1,
                 pTNC->TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE2,
                 pTNC->TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE3,
                 pTNC->TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE4,
                 pTNC->TNC_LMC_W2_B_3.bits.TNC_LMC_W2_B_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W2_B_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_LSLOPE,
                 pTNC->TNC_LMC_W2_B_4.bits.TNC_LMC_W2_B_WGT_USLOPE);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W3_R_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_L,
                 pTNC->TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_POINT0,
                 pTNC->TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT1,
                 pTNC->TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT2,
                 pTNC->TNC_LMC_W3_R_1.bits.TNC_LMC_W3_R_POINT3,
                 pTNC->TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_POINT4,
                 pTNC->TNC_LMC_W3_R_0.bits.TNC_LMC_W3_R_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W3_R_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE0,
                 pTNC->TNC_LMC_W3_R_2.bits.TNC_LMC_W3_R_SLOPE1,
                 pTNC->TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE2,
                 pTNC->TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE3,
                 pTNC->TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE4,
                 pTNC->TNC_LMC_W3_R_3.bits.TNC_LMC_W3_R_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W3_R_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_LSLOPE,
                 pTNC->TNC_LMC_W3_R_4.bits.TNC_LMC_W3_R_WGT_USLOPE);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W3_G_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_L,
                 pTNC->TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_POINT0,
                 pTNC->TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT1,
                 pTNC->TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT2,
                 pTNC->TNC_LMC_W3_G_1.bits.TNC_LMC_W3_G_POINT3,
                 pTNC->TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_POINT4,
                 pTNC->TNC_LMC_W3_G_0.bits.TNC_LMC_W3_G_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W3_G_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE0,
                 pTNC->TNC_LMC_W3_G_2.bits.TNC_LMC_W3_G_SLOPE1,
                 pTNC->TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE2,
                 pTNC->TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE3,
                 pTNC->TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE4,
                 pTNC->TNC_LMC_W3_G_3.bits.TNC_LMC_W3_G_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W3_G_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_LSLOPE,
                 pTNC->TNC_LMC_W3_G_4.bits.TNC_LMC_W3_G_WGT_USLOPE);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W3_B_L/0/1/2/3/4/U"
                 " POINT= %d %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_L,
                 pTNC->TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_POINT0,
                 pTNC->TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT1,
                 pTNC->TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT2,
                 pTNC->TNC_LMC_W3_B_1.bits.TNC_LMC_W3_B_POINT3,
                 pTNC->TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_POINT4,
                 pTNC->TNC_LMC_W3_B_0.bits.TNC_LMC_W3_B_U);

    COLOR_LOG_IF(debugDump,
                 "[%s()] pTNC result W3_B_SLOPE 0/1/2/3/4/5"
                 " = %d %d %d %d %d %d\n",
                 __FUNCTION__, pTNC->TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE0,
                 pTNC->TNC_LMC_W3_B_2.bits.TNC_LMC_W3_B_SLOPE1,
                 pTNC->TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE2,
                 pTNC->TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE3,
                 pTNC->TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE4,
                 pTNC->TNC_LMC_W3_B_3.bits.TNC_LMC_W3_B_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC result W3_B_WGT_L/U= %d %d\n",
                 __FUNCTION__,
                 pTNC->TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_LSLOPE,
                 pTNC->TNC_LMC_W3_B_4.bits.TNC_LMC_W3_B_WGT_USLOPE);
}

#if defined(ISP_HAL_MT8195)
/*
 * This is the function do SmoothCOLOR for db version.
 * SmoothCOLOR_DB excuted for MT8195
 * Where interface include IsCapture, CT, LV, Colorinfo, FDinfo, 4 color tbl,
 * color param, SmoothColor output, TNC_GGM_BEDORE_C3D setting, FW_COLOR result,
 * FW_LMC result, SmoothColor version, rFirstTimeBoot, previous frame result
 * output: rSmoothCOLOR_TBL, rTNC_GGM_BEFORE_C3D, rSmoothCOLOR_FWCOLOR,
 * rSmoothCOLOR_FWLMC, rSmoothColor_Prv
 */
MVOID SmoothCOLOR_DB(
    MBOOL IsCapture,         // Scenario
    MUINT32 u4UpperCT,       // Upper CT
    MUINT32 u4LowerCT,       // Lower CT
    MINT32 i4UpperLV,        // Upper LV
    MINT32 i4LowerLV,        // Lower LC
    Color_Info& rColorInfo,  // Including CCT, RealLV & AWB gain
    mtk::isphal::CAMERA_TUNING_FD_INFO_T const& rFdInfo,  // FDInfo structure
    const ISP_DB_COLOR_STRUCT(
        rNVRAM_COLORS_LV_Lo_CT_Lo),  // NVRAM Color Table, define in
                                     // ispis_fw_db.h
    const ISP_DB_COLOR_STRUCT(
        rNVRAM_COLORS_LV_Lo_CT_Up),  // NVRAM Color Table, define in
                                     // ispis_fw_db.h
    const ISP_DB_COLOR_STRUCT(
        rNVRAM_COLORS_LV_Up_CT_Lo),  // NVRAM Color Table, define in
                                     // ispis_fw_db.h
    const ISP_DB_COLOR_STRUCT(
        rNVRAM_COLORS_LV_Up_CT_Up),          // NVRAM Color Table, define in
                                             // ispis_fw_db.h
    const isp_colorparam_Param* Para_Color,  // Color Param
    ISP_NVRAM_TNC_T& rSmoothCOLOR_TBL,  // SmoothCOLOR output: write to TNC HW
    MUINT32& rTNC_GGM_BEFORE_C3D,  // TNC_GGM_BEFORE_C3D output: default = 1,
                                   // write to TNC HW
    MUINT16& rVer,                 // smoothcolor version
    MBOOL& rFirstTimeBoot,         // True if first time call smoothcolor
    ISP_NVRAM_TNC_T& rSmoothColor_Prv,  // Previous frame
    COLOR_EXIF_INFO* pExif_info) {
  /*
   * SET ADB CMD
   */
  // Caculate fw register interpolation if bfwcolorparamDump is true
  getPropInt("vendor.debug.fwcolorparam.dump", &bfwcolorparamDump, 0);
  // Print smoothcolor final output if bSmoothColorOutDebug is true
  getPropInt("vendor.debug.smoothcolorfout.dump", &bSmoothColorOutDebug, 0);
  // Dump smoothcolor intermediate result debug info if debugDump is true
  getPropInt("vendor.debug.smoothcolorinter.dump", &debugDump, 0);

  MBOOL SColorUnitTest = MFALSE;  // SmoothCOLOR Unit Test On/Off
  getPropInt("vendor.debug.smooth_color.ut", &SColorUnitTest, 0);

  MBOOL IsLock = MFALSE;  // Force lock smooth color
  getPropInt("vendor.debug.smooth_color.lock", &IsLock, 0);

  /*
   * Read Color parameters of SmoothColor
   */
  const isp_colorparam_Param& ParamsInRam = *Para_Color;

  /*
   * Read 4 table of CT LV endpoint
   */
  // Reference LL/LU/UL/UU C3D tbl
  const isp_c3dlut_Param& LV_Lo_CT_Lo_C3D_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.C3D_TBL);
  const isp_c3dlut_Param& LV_Lo_CT_Up_C3D_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.C3D_TBL);
  const isp_c3dlut_Param& LV_Up_CT_Lo_C3D_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.C3D_TBL);
  const isp_c3dlut_Param& LV_Up_CT_Up_C3D_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Up.C3D_TBL);

  // Reference LL/LU/UL/LL color table
  const isp_color_Param& LV_Lo_CT_Lo_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.COLOR_TBL);
  const isp_color_Param& LV_Lo_CT_Up_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.COLOR_TBL);
  const isp_color_Param& LV_Up_CT_Lo_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.COLOR_TBL);
  const isp_color_Param& LV_Up_CT_Up_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.COLOR_TBL);

  // Reference FWCOLOR table
  const isp_fwcolor_Param& LV_Lo_CT_Lo_FWCOLOR_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLOR_ENG);
  const isp_fwcolor_Param& LV_Lo_CT_Up_FWCOLOR_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.FW_COLOR_ENG);
  const isp_fwcolor_Param& LV_Up_CT_Lo_FWCOLOR_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.FW_COLOR_ENG);
  const isp_fwcolor_Param& LV_Up_CT_Up_FWCOLOR_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Up.FW_COLOR_ENG);

  // Reference FWCOLORSAT table
  const isp_fwcolorsat_Param& LV_Lo_CT_Lo_FWCOLORSAT_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLORSAT_ENG);
  const isp_fwcolorsat_Param& LV_Lo_CT_Up_FWCOLORSAT_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.FW_COLORSAT_ENG);
  const isp_fwcolorsat_Param& LV_Up_CT_Lo_FWCOLORSAT_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.FW_COLORSAT_ENG);
  const isp_fwcolorsat_Param& LV_Up_CT_Up_FWCOLORSAT_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Up.FW_COLORSAT_ENG);

  // Reference FWLMC table
  const isp_fwlmc_Param& LV_Lo_CT_Lo_FWLMC_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_LMC_ENG);
  const isp_fwlmc_Param& LV_Lo_CT_Up_FWLMC_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.FW_LMC_ENG);
  const isp_fwlmc_Param& LV_Up_CT_Lo_FWLMC_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.FW_LMC_ENG);
  const isp_fwlmc_Param& LV_Up_CT_Up_FWLMC_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Up.FW_LMC_ENG);

  /*
   * Memory Copy of FW Registers final result from LL tbl
   */
  isp_fwcolor_Param SmoothFWCOLOR;        // record smoothFWCOLOR final result
  isp_fwcolorsat_Param SmoothFWCOLORSAT;  // record smoothFWCOLOR final result
  isp_fwlmc_Param SmoothFWLMC;            // record smoothFWLMC final result

  // MemoryCopy for Final FWCOLOR tbl
  memcpy(&SmoothFWCOLOR, rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLOR_ENG,
         sizeof(isp_fwcolor_Param));
  // double check these 3 types size when build time
  static_assert(PureTypesCheck<decltype(SmoothFWCOLOR),
                               decltype(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLOR_ENG),
                               isp_fwcolor_Param>::isSameSize(),
                "SmoothFWCOLOR size wrong");

  // MemoryCopy for Final FWCOLORSAT tbl
  memcpy(&SmoothFWCOLORSAT, rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLORSAT_ENG,
         sizeof(isp_fwcolorsat_Param));
  // double check these 3 types size when build time
  static_assert(
      PureTypesCheck<decltype(SmoothFWCOLORSAT),
                     decltype(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLORSAT_ENG),
                     isp_fwcolorsat_Param>::isSameSize(),
      "SmoothFWCOLORSAT size wrong");

  // MemoryCopy for Final FWLMC tbl
  memcpy(&SmoothFWLMC, rNVRAM_COLORS_LV_Lo_CT_Lo.FW_LMC_ENG,
         sizeof(isp_fwlmc_Param));
  // double check these 3 types size when build time
  static_assert(PureTypesCheck<decltype(SmoothFWLMC),
                               decltype(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_LMC_ENG),
                               isp_fwlmc_Param>::isSameSize(),
                "SmoothFWLMC size wrong");

  /*
   * Initialize Parameter
   */
  MUINT32 u4RealCT = rColorInfo.NoPrefCCT;
  // a_rAWBOutput.rAWBInfo.i4CCT (No Pref CT)
  MINT32 i4RealLV = rColorInfo.RealLV;  // i4RealLightValue_x10 (LV is signed)
  MUINT32 u4C3DEn = rColorInfo.u4TNC_C3D_EN;  // 1: C3D enable, 0: disable
  MUINT32 u4LMCEn = rColorInfo.u4TNC_LMC_EN;  // 1: LMC enable, 0: disable
  MUINT32 u4COLOR30En = rColorInfo.u4TNC_COLOR_EN;
  // 1: COLOR3.0 enable, 0: disable
  MUINT32 u4FRAMEID = rColorInfo.u4frameid;

  rVer = g_Smooth_Color_Ver;  // version

  ISP_SMOOTH_COLOR_PARAM_T Param;  // self-define Color Param for sub-func cal
  Param.bIsInitial = rFirstTimeBoot;                  // True if is firstboot
  Param.bIsCapture = IsCapture;                       // True if is capture
  Param.u4LumStep = ParamsInRam.COLOR_PARAM_LUM_SPD;  // IIR LUM SPEED
  Param.u4SatStep = ParamsInRam.COLOR_PARAM_SAT_SPD;  // IIR SAT SPEED
  Param.u4HueStep = ParamsInRam.COLOR_PARAM_HUE_SPD;  // IIR HUE SPEED
  Param.u4CapSmoothEN = ParamsInRam.COLOR_PARAM_CAP_SMOOTH_EN;
  // Capture smooth enable, default enable

  /*
   * Log to check infomation
   */
  COLOR_LOG_IF(debugDump, "[%s()] u4FRAMEID = %d, bIsCapture = %d",
               __FUNCTION__, u4FRAMEID, Param.bIsCapture);
  COLOR_LOG_IF(debugDump,
               "[%s()] u4RealCT = %d, u4LowerCT = %d, u4UpperCT = %d, i4RealLV "
               "= %d, i4LowerLV = %d, i4UpperLV = %d\n",
               __FUNCTION__, u4RealCT, u4LowerCT, u4UpperCT, i4RealLV,
               i4LowerLV, i4UpperLV);
  COLOR_LOG_IF(debugDump, "[%s()] rColorInfo C3D/LMC/COLOR30 EN = %d, %d, %d",
               __FUNCTION__, u4C3DEn, u4LMCEn, u4COLOR30En);

  /*
   * Assign parameter
   */
  // set first frame
  if (Param.bIsInitial == MTRUE) {
    // ALOGE("Smoothcolor_DB first time");
    MINT32 cnt = 0;
    for (int i = 0; i < TBL_SIZE; ++i) {
      rSmoothColor_Prv.c3d_lut[i].bits.TNC_C3D_LUT_R =
          LV_Lo_CT_Lo_C3D_Tbl.TNC_C3D_LUT[cnt + 0];
      rSmoothColor_Prv.c3d_lut[i].bits.TNC_C3D_LUT_G =
          LV_Lo_CT_Lo_C3D_Tbl.TNC_C3D_LUT[cnt + 1];
      rSmoothColor_Prv.c3d_lut[i].bits.TNC_C3D_LUT_B =
          LV_Lo_CT_Lo_C3D_Tbl.TNC_C3D_LUT[cnt + 2];
      cnt = 3 * (i + 1);  // cnt +3 for each round
    }
  }

  if (SColorUnitTest == 1) {
    //--- if unit test, menu LV/CT for UT ---//

    Param.u4RealMired = 1000000 / 5000;   // Real Mired CT
    Param.u4UpperMired = 1000000 / 5500;  // Upper Mired CT
    Param.u4LowerMired = 1000000 / 4000;  // Lower Mired CT

    Param.i4RealLV = 60;    // Real LV
    Param.i4UpperLV = 100;  // Upper LV
    Param.i4LowerLV = 50;   // Lower LV

  } else {
    //--- else real phone setting ---//
    // Mired color temperature
    if (u4RealCT == 0)
      u4RealCT = 1;  // avoid divide to 0
    if (u4UpperCT == 0)
      u4UpperCT = 1;  // avoid divide to 0
    if (u4LowerCT == 0)
      u4LowerCT = 1;  // avoid divide to 0

    Param.u4RealMired = 1000000 / u4RealCT;    // Real Mired CT
    Param.u4UpperMired = 1000000 / u4UpperCT;  // Upper Mired CT
    Param.u4LowerMired = 1000000 / u4LowerCT;  // Lower Mired CT

    Param.i4RealLV = i4RealLV;    // Real LV
    Param.i4LowerLV = i4LowerLV;  // Lower LV
    Param.i4UpperLV = i4UpperLV;  // Upper LV
  }

  /*
   * Interpolation start
   */
  if (IsLock == 1) {
    //--- if force lock, don't do SmoothColor interpolation ---//
    COLOR_LOG_IF(debugDump, "[%s()] Force Lock SmoothColor!!\n", __FUNCTION__);
  } else {
    //-- if SmoothColor is enable, do SmoohtColor --//
    /*
     * InterParam***_DB for HW register interpolation parsing from DB
     * InterFW***_DB for SW register interpolation parsing from DB
     */

    // C3D Interpolation Function
    // if (u4C3DEn==1)
    InterParamC3D_DB(Param, LV_Lo_CT_Lo_C3D_Tbl, LV_Lo_CT_Up_C3D_Tbl,
                     LV_Up_CT_Lo_C3D_Tbl, LV_Up_CT_Up_C3D_Tbl, rSmoothColor_Prv,
                     1);

    // LMC Interpolation Function W1/W2/W3
    // if (u4LMCEn==1)
    InterParamLMC_DB(Param, LV_Lo_CT_Lo_Tbl, LV_Lo_CT_Up_Tbl, LV_Up_CT_Lo_Tbl,
                     LV_Up_CT_Up_Tbl, rSmoothColor_Prv, 1);

    if (bfwcolorparamDump) {
      //--- if bfwcolorparamDump is True, do SW registers interpolation ---//
      /*
       * Enable do fwcolor interpolation and dump fwcolor param in EXIF
       * otherwise: don't cal for saving performance and EXIF get LL tbl value
       */
      COLOR_LOG_IF(debugDump, "[%s()] bfwcolorparamDump = True\n",
                   __FUNCTION__);
      // FWCOLOR Interpolation Function: MT8195 not support IIR
      InterFWCOLOR_DB(Param, LV_Lo_CT_Lo_FWCOLOR_Tbl, LV_Lo_CT_Up_FWCOLOR_Tbl,
                      LV_Up_CT_Lo_FWCOLOR_Tbl, LV_Up_CT_Up_FWCOLOR_Tbl,
                      SmoothFWCOLOR, 0);

      // FWCOLORSAT Interpolation Function: MT8195 not support IIR
      InterFWCOLORSAT_DB(Param, LV_Lo_CT_Lo_FWCOLORSAT_Tbl,
                         LV_Lo_CT_Up_FWCOLORSAT_Tbl, LV_Up_CT_Lo_FWCOLORSAT_Tbl,
                         LV_Up_CT_Up_FWCOLORSAT_Tbl, SmoothFWCOLORSAT, 0);

      // FWLMC Interpolation Function: MT8195 not support IIR
      InterFWLMC_DB(Param, LV_Lo_CT_Lo_FWLMC_Tbl, LV_Lo_CT_Up_FWLMC_Tbl,
                    LV_Up_CT_Lo_FWLMC_Tbl, LV_Up_CT_Up_FWLMC_Tbl, SmoothFWLMC,
                    0);
    }
    // COLOR 3.0 Interpolation Function
    // if (u4COLOR30En==1){
    // Global Saturation/Brightness/Contrast
    // InterParamGlobal(Param, LV_Lo_CT_Lo_Tbl, LV_Lo_CT_Up_Tbl,
    // LV_Up_CT_Lo_Tbl, LV_Up_CT_Up_Tbl, rSmoothColor_Prv, 1);

    // Partial Y
    // InterParamPartialY(Param, LV_Lo_CT_Lo_Tbl, LV_Lo_CT_Up_Tbl,
    // LV_Up_CT_Lo_Tbl, LV_Up_CT_Up_Tbl, rSmoothColor_Prv, 1);

    // Partial Hue
    // InterParamPartialH(Param, LV_Lo_CT_Lo_Tbl, LV_Lo_CT_Up_Tbl,
    // LV_Up_CT_Lo_Tbl, LV_Up_CT_Up_Tbl, rSmoothColor_Prv, 1);

    // Partial Sat
    // InterParamPartialS(Param, LV_Lo_CT_Lo_Tbl, LV_Lo_CT_Up_Tbl,
    // LV_Up_CT_Lo_Tbl, LV_Up_CT_Up_Tbl, rSmoothColor_Prv, 1);

    // S gain by Y
    // InterParamSGainByY(Param, LV_Lo_CT_Lo_Tbl, LV_Lo_CT_Up_Tbl,
    // LV_Up_CT_Lo_Tbl, LV_Up_CT_Up_Tbl, rSmoothColor_Prv, 1);

    // LSP
    // InterParamLSP(Param, LV_Lo_CT_Lo_Tbl, LV_Lo_CT_Up_Tbl, LV_Up_CT_Lo_Tbl,
    // LV_Up_CT_Up_Tbl, rSmoothColor_Prv, 1);
    // }
  }

  memcpy(&rSmoothCOLOR_TBL, &rSmoothColor_Prv, sizeof(ISP_NVRAM_TNC_T));
  // rSmoothCOLOR represent current frame result, copy from rSmoothColor_Prv
  // rSmoothColor_Prv record for IIR

  if (debugDump) {
    for (int i = 0; i < TBL_SIZE; ++i) {
      COLOR_LOG_IF(
          debugDump, "[%s()] rSmoothCOLOR_TBL C3D result %d R G B = %d %d %d\n",
          __FUNCTION__, i, rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_R,
          rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_G,
          rSmoothCOLOR_TBL.c3d_lut[i].bits.TNC_C3D_LUT_B);
    }
  }

  /*
   * Force some control registers to specific value
   */
  // return register TNC_GGM_BEFORE_C3D = 1
  rTNC_GGM_BEFORE_C3D = 1;
  // return C1D table
  rSmoothCOLOR_TBL.c3d_c1d_000_001.bits.TNC_C1D_000 = 0;
  rSmoothCOLOR_TBL.c3d_c1d_000_001.bits.TNC_C1D_001 = 256;
  rSmoothCOLOR_TBL.c3d_c1d_002_003.bits.TNC_C1D_002 = 512;
  rSmoothCOLOR_TBL.c3d_c1d_002_003.bits.TNC_C1D_003 = 768;
  rSmoothCOLOR_TBL.c3d_c1d_004_005.bits.TNC_C1D_004 = 1024;
  rSmoothCOLOR_TBL.c3d_c1d_004_005.bits.TNC_C1D_005 = 1280;
  rSmoothCOLOR_TBL.c3d_c1d_006_007.bits.TNC_C1D_006 = 1536;
  rSmoothCOLOR_TBL.c3d_c1d_006_007.bits.TNC_C1D_007 = 1792;
  rSmoothCOLOR_TBL.c3d_c1d_008_009.bits.TNC_C1D_008 = 2048;
  rSmoothCOLOR_TBL.c3d_c1d_008_009.bits.TNC_C1D_009 = 2304;
  rSmoothCOLOR_TBL.c3d_c1d_010_011.bits.TNC_C1D_010 = 2560;
  rSmoothCOLOR_TBL.c3d_c1d_010_011.bits.TNC_C1D_011 = 2816;
  rSmoothCOLOR_TBL.c3d_c1d_012_013.bits.TNC_C1D_012 = 3072;
  rSmoothCOLOR_TBL.c3d_c1d_012_013.bits.TNC_C1D_013 = 3328;
  rSmoothCOLOR_TBL.c3d_c1d_014_015.bits.TNC_C1D_014 = 3584;
  rSmoothCOLOR_TBL.c3d_c1d_014_015.bits.TNC_C1D_015 = 3840;
  rSmoothCOLOR_TBL.c3d_c1d_016_017.bits.TNC_C1D_016 = 4096;
  rSmoothCOLOR_TBL.c3d_c1d_016_017.bits.TNC_C1D_017 = 4608;
  rSmoothCOLOR_TBL.c3d_c1d_018_019.bits.TNC_C1D_018 = 5120;
  rSmoothCOLOR_TBL.c3d_c1d_018_019.bits.TNC_C1D_019 = 5632;
  rSmoothCOLOR_TBL.c3d_c1d_020_021.bits.TNC_C1D_020 = 6144;
  rSmoothCOLOR_TBL.c3d_c1d_020_021.bits.TNC_C1D_021 = 6656;
  rSmoothCOLOR_TBL.c3d_c1d_022_023.bits.TNC_C1D_022 = 7168;
  rSmoothCOLOR_TBL.c3d_c1d_022_023.bits.TNC_C1D_023 = 7680;
  rSmoothCOLOR_TBL.c3d_c1d_024_025.bits.TNC_C1D_024 = 8192;
  rSmoothCOLOR_TBL.c3d_c1d_024_025.bits.TNC_C1D_025 = 9216;
  rSmoothCOLOR_TBL.c3d_c1d_026_027.bits.TNC_C1D_026 = 10240;
  rSmoothCOLOR_TBL.c3d_c1d_026_027.bits.TNC_C1D_027 = 11264;
  rSmoothCOLOR_TBL.c3d_c1d_028_029.bits.TNC_C1D_028 = 12288;
  rSmoothCOLOR_TBL.c3d_c1d_028_029.bits.TNC_C1D_029 = 13312;
  rSmoothCOLOR_TBL.c3d_c1d_030_031.bits.TNC_C1D_030 = 14336;
  rSmoothCOLOR_TBL.c3d_c1d_030_031.bits.TNC_C1D_031 = 15360;

  COLOR_LOG_IF(debugDump,
               "[%s()] rSmoothCOLOR_TBL C1D 000~007 result ="
               " %d, %d, %d, %d, %d, %d, %d, %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.c3d_c1d_000_001.bits.TNC_C1D_000,
               rSmoothCOLOR_TBL.c3d_c1d_000_001.bits.TNC_C1D_001,
               rSmoothCOLOR_TBL.c3d_c1d_002_003.bits.TNC_C1D_002,
               rSmoothCOLOR_TBL.c3d_c1d_002_003.bits.TNC_C1D_003,
               rSmoothCOLOR_TBL.c3d_c1d_004_005.bits.TNC_C1D_004,
               rSmoothCOLOR_TBL.c3d_c1d_004_005.bits.TNC_C1D_005,
               rSmoothCOLOR_TBL.c3d_c1d_006_007.bits.TNC_C1D_006,
               rSmoothCOLOR_TBL.c3d_c1d_006_007.bits.TNC_C1D_007);

  COLOR_LOG_IF(debugDump,
               "[%s()] rSmoothCOLOR_TBL C1D 008~015 result ="
               " %d, %d, %d, %d, %d, %d, %d, %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.c3d_c1d_008_009.bits.TNC_C1D_008,
               rSmoothCOLOR_TBL.c3d_c1d_008_009.bits.TNC_C1D_009,
               rSmoothCOLOR_TBL.c3d_c1d_010_011.bits.TNC_C1D_010,
               rSmoothCOLOR_TBL.c3d_c1d_010_011.bits.TNC_C1D_011,
               rSmoothCOLOR_TBL.c3d_c1d_012_013.bits.TNC_C1D_012,
               rSmoothCOLOR_TBL.c3d_c1d_012_013.bits.TNC_C1D_013,
               rSmoothCOLOR_TBL.c3d_c1d_014_015.bits.TNC_C1D_014,
               rSmoothCOLOR_TBL.c3d_c1d_014_015.bits.TNC_C1D_015);

  COLOR_LOG_IF(debugDump,
               "[%s()] rSmoothCOLOR_TBL C1D 016~023 result ="
               " %d, %d, %d, %d, %d, %d, %d, %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.c3d_c1d_016_017.bits.TNC_C1D_016,
               rSmoothCOLOR_TBL.c3d_c1d_016_017.bits.TNC_C1D_017,
               rSmoothCOLOR_TBL.c3d_c1d_018_019.bits.TNC_C1D_018,
               rSmoothCOLOR_TBL.c3d_c1d_018_019.bits.TNC_C1D_019,
               rSmoothCOLOR_TBL.c3d_c1d_020_021.bits.TNC_C1D_020,
               rSmoothCOLOR_TBL.c3d_c1d_020_021.bits.TNC_C1D_021,
               rSmoothCOLOR_TBL.c3d_c1d_022_023.bits.TNC_C1D_022,
               rSmoothCOLOR_TBL.c3d_c1d_022_023.bits.TNC_C1D_023);

  COLOR_LOG_IF(debugDump,
               "[%s()] rSmoothCOLOR_TBL C1D 024~031 result ="
               " %d, %d, %d, %d, %d, %d, %d, %d\n",
               __FUNCTION__, rSmoothCOLOR_TBL.c3d_c1d_024_025.bits.TNC_C1D_024,
               rSmoothCOLOR_TBL.c3d_c1d_024_025.bits.TNC_C1D_025,
               rSmoothCOLOR_TBL.c3d_c1d_026_027.bits.TNC_C1D_026,
               rSmoothCOLOR_TBL.c3d_c1d_026_027.bits.TNC_C1D_027,
               rSmoothCOLOR_TBL.c3d_c1d_028_029.bits.TNC_C1D_028,
               rSmoothCOLOR_TBL.c3d_c1d_028_029.bits.TNC_C1D_029,
               rSmoothCOLOR_TBL.c3d_c1d_030_031.bits.TNC_C1D_030,
               rSmoothCOLOR_TBL.c3d_c1d_030_031.bits.TNC_C1D_031);

  /*
   * Set some registers to new status
   */
  rFirstTimeBoot = MFALSE;  // Clear initialize flag

  /*
   * Set sw_tag value
   */
  if (pExif_info) {
    pExif_info->COLOR_FRAME_ID = rColorInfo.u4frameid;
    pExif_info->COLOR_ALGO_VER = rVer;         // algo version
    pExif_info->COLOR_IS_CAPTURE = IsCapture;  // True if is capture
    pExif_info->COLOR_UP_CT = u4UpperCT;       // Upper CT
    pExif_info->COLOR_LOW_CT = u4LowerCT;      // Lower CT
    pExif_info->COLOR_UP_LV = i4UpperLV;       // Upper LV
    pExif_info->COLOR_LOW_LV = i4LowerLV;      // Lower LC
    // 1: COLOR3.0 enable, 0: disable
    pExif_info->COLOR_COLOR_EN = rColorInfo.u4TNC_COLOR_EN;
    // 1: C3D enable, 0: disable
    pExif_info->COLOR_C3D_EN = rColorInfo.u4TNC_C3D_EN;
    // 1: LMC enable, 0: disable
    pExif_info->COLOR_LMC_EN = rColorInfo.u4TNC_LMC_EN;
    // global-desaturate ratio from AWB
    pExif_info->COLOR_STAT_RATIO = rColorInfo.stat_ratio;
    // a_rAWBOutput.rAWBInfo.i4CCT (No Pref CT)
    pExif_info->COLOR_NO_PREF_CCT = rColorInfo.NoPrefCCT;
    // a_rAWBOutput.rAWBSyncInput_N3D.rAwbGainNoPref R gain
    pExif_info->COLOR_NO_PREFGAIN_0 = rColorInfo.AWB_NoPrefGain[0];
    // a_rAWBOutput.rAWBSyncInput_N3D.rAwbGainNoPref G gain
    pExif_info->COLOR_NO_PREFGAIN_1 = rColorInfo.AWB_NoPrefGain[1];
    // a_rAWBOutput.rAWBSyncInput_N3D.rAwbGainNoPref B gain
    pExif_info->COLOR_NO_PREFGAIN_2 = rColorInfo.AWB_NoPrefGain[2];
    // i4RealLightValue_x10 (LV is signed)
    pExif_info->COLOR_REAL_LV = rColorInfo.RealLV;
    pExif_info->COLOR_NVRAM_VER = ParamsInRam.COLOR_PARAM_VER;  // default 0
    // IIR LUM SPD
    pExif_info->COLOR_LUM_SPEED = ParamsInRam.COLOR_PARAM_LUM_SPD;
    // IIR HUE SPD
    pExif_info->COLOR_HUE_SPEED = ParamsInRam.COLOR_PARAM_HUE_SPD;
    // IIR SAT SPD
    pExif_info->COLOR_SAT_SPEED = ParamsInRam.COLOR_PARAM_SAT_SPD;
    // Capture smooth enable
    pExif_info->COLOR_CAP_SMOOTH_EN = ParamsInRam.COLOR_PARAM_CAP_SMOOTH_EN;

    EXIF_INFO_ASSIGN_FWLMC(pExif_info, SmoothFWLMC);  // FWLMC assign to Exif

    // Assign FWCOLOR rersult to COLOR_EXIF_INFO for those registers are uint8
    // use _M(D, S, TD, TS): macro to assign uint8 field to destination int32
    EXIF_INFO_ASSIGN_FWCOLORSAT_1(pExif_info, SmoothFWCOLORSAT);  // SAT G1~G7
    EXIF_INFO_ASSIGN_FWCOLORSAT_2(pExif_info, SmoothFWCOLORSAT);  // SAT G8~G14
    EXIF_INFO_ASSIGN_FWCOLORSAT_3(pExif_info, SmoothFWCOLORSAT);  // SAT G15 POI
    EXIF_INFO_ASSIGN_FWCOLOR(pExif_info, SmoothFWCOLOR);          // Hue & Luma

    // pExif_info->COLOR_FW_COLOR_TUNING_MODE =
    // SmoothFWCOLOR.FW_COLOR_TUNING_MODE;
    pExif_info->COLOR_FW_COLOR_TUNING_MODE = 0;  // fix 0 for MT8195, only YSH
    pExif_info->COLOR_FW_COLOR_HG_LUMA_EN = 0;
    pExif_info->COLOR_FW_COLOR_SG_LUMA_EN = 0;
    // HG_EN/SG_EN fix 0 because it only exist in MT6983 and after chip DB param
    pExif_info->COLOR_FW_COLOR_RSV_0 = SmoothFWCOLOR.FW_COLOR_RSV_0;  // RSV bit
    pExif_info->COLOR_FW_COLOR_RSV_1 = SmoothFWCOLOR.FW_COLOR_RSV_1;
    pExif_info->COLOR_FW_COLOR_RSV_2 = SmoothFWCOLOR.FW_COLOR_RSV_2;
    pExif_info->COLOR_FW_COLOR_RSV_3 = SmoothFWCOLOR.FW_COLOR_RSV_3;
    pExif_info->COLOR_FW_COLOR_RSV_4 = SmoothFWCOLOR.FW_COLOR_RSV_4;
    pExif_info->COLOR_FW_COLOR_RSV_5 = SmoothFWCOLOR.FW_COLOR_RSV_5;
    pExif_info->COLOR_FW_COLOR_RSV_6 = SmoothFWCOLOR.FW_COLOR_RSV_6;

    // Print log to check sw tag has been written
    COLOR_LOG_IF(debugDump, "[%s()] check pExif_info", __FUNCTION__);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC W1 EN   = %d\n", __FUNCTION__,
                 SmoothFWLMC.FW_LMC_W1_EN);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWLMC W1 EN  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_W1_EN);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC CFG 0 rsv 9 = %d\n", __FUNCTION__,
                 SmoothFWLMC.FW_LMC_CFG_0_rsv_9);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWLMC CFG 0 rsv 9  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_CFG_0_rsv_9);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC H W1 P1 = %d\n", __FUNCTION__,
                 SmoothFWLMC.FW_LMC_H_W1_POINT1);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWLMC H W1 P1  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_H_W1_POINT1);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC H W1 P0   = %d\n", __FUNCTION__,
                 SmoothFWLMC.FW_LMC_H_W1_POINT0);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWLMC H W1 P0  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_H_W1_POINT0);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC S W3 SL5   = %d\n", __FUNCTION__,
                 SmoothFWLMC.FW_LMC_S_W3_SLOPE5);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWLMC S W3 SL5  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_S_W3_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC W3 WGT1_rsv_30   = %d\n",
                 __FUNCTION__, SmoothFWLMC.FW_LMC_W3_WGT_1_rsv_30);

    COLOR_LOG_IF(debugDump,
                 "[%s()] EXIF COLOR INFO FWLMC W3 WGT1_rsv_30 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_W3_WGT_1_rsv_30);

    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO IsCapture = %d\n",
                 __FUNCTION__, pExif_info->COLOR_IS_CAPTURE);
    COLOR_LOG_IF(debugDump,
                 "[%s()] EXIF COLOR INFO u4UpperCT, u4LowerCT,"
                 " i4UpperLV, i4LowerLV = %d, %d, %d, %d\n",
                 __FUNCTION__, pExif_info->COLOR_UP_CT,
                 pExif_info->COLOR_LOW_CT, pExif_info->COLOR_UP_LV,
                 pExif_info->COLOR_LOW_LV);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO COLOR30 EN = %d\n",
                 __FUNCTION__, pExif_info->COLOR_COLOR_EN);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO C3D EN = %d\n",
                 __FUNCTION__, pExif_info->COLOR_C3D_EN);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO LMC EN = %d\n",
                 __FUNCTION__, pExif_info->COLOR_LMC_EN);

    COLOR_LOG_IF(debugDump, "[%s()] TEST FWCOLORSAT", __FUNCTION__);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G1 HUE3 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_3);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR SAT G1 HUE2 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_2);
    COLOR_LOG_IF(debugDump,
                 "[%s()] EXIF COLOR INFO FWCOLOR SAT G7 HUE32 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_32);

    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWCOLOR HUE P2 HUE0 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_HUE_POINT2_HUE_0);

    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWLMC W1 EN  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_W1_EN);

    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWLMC H W1 P1  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_H_W1_POINT1);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO FWLMC S W3 SL5  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_S_W3_SLOPE5);

    COLOR_LOG_IF(debugDump,
                 "[%s()] EXIF COLOR INFO FWLMC W3 WGT1_rsv_30 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_LMC_W3_WGT_1_rsv_30);

    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO Global Hue  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_RSV_0);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO Global Sat  = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_RSV_1);
  }

  /*
   * Print algo final output LOG if bSmoothColorOutDebug is true
   * Should be the same as NDD .reg and .ispinfo
   */
  if (bSmoothColorOutDebug) {
    COLOR_LOG_IF(bSmoothColorOutDebug, "Print SmoothColor Log for HW reg \n");
    LOG_C3DTBL(rSmoothCOLOR_TBL);     // C3D table
    LOG_COLORLIST(rSmoothCOLOR_TBL);  // color list: LMC and MODE_SEL
                                      // C1D and COLOR30 - not print
    COLOR_LOG_IF(bSmoothColorOutDebug, "Print SmoothColor Log for SW reg \n");
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] COLOR_FRAME_ID: %d\n",
                 rColorInfo.u4frameid);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_ALGO_VER: %d\n",
                 rVer);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_IS_CAPTURE: %d\n",
                 IsCapture);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_UP_CT: %d\n",
                 u4UpperCT);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LOW_CT: %d\n",
                 u4LowerCT);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_UP_LV: %d\n",
                 i4UpperLV);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LOW_LV: %d\n",
                 i4LowerLV);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_COLOR_EN: %d\n",
                 rColorInfo.u4TNC_COLOR_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_C3D_EN: %d\n",
                 rColorInfo.u4TNC_C3D_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LMC_EN: %d\n",
                 rColorInfo.u4TNC_LMC_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_STAT_RATIO: %d\n",
                 rColorInfo.stat_ratio);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_NO_PREF_CCT: %d\n",
                 rColorInfo.NoPrefCCT);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_NO_PREFGAIN_0: %d\n",
                 rColorInfo.AWB_NoPrefGain[0]);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_NO_PREFGAIN_1: %d\n",
                 rColorInfo.AWB_NoPrefGain[1]);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_NO_PREFGAIN_2: %d\n",
                 rColorInfo.AWB_NoPrefGain[2]);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_REAL_LV: %d\n",
                 rColorInfo.RealLV);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_NVRAM_VER: %d\n",
                 ParamsInRam.COLOR_PARAM_VER);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LUM_SPEED: %d\n",
                 ParamsInRam.COLOR_PARAM_LUM_SPD);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_HUE_SPEED: %d\n",
                 ParamsInRam.COLOR_PARAM_HUE_SPD);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_SAT_SPEED: %d\n",
                 ParamsInRam.COLOR_PARAM_SAT_SPD);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LSP_LV_TH: %d\n",
                 ParamsInRam.COLOR_PARAM_LV_TH);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_CAP_SMOOTH_EN: %d\n",
                 ParamsInRam.COLOR_PARAM_CAP_SMOOTH_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_RSV0: %d\n",
                 ParamsInRam.COLOR_PARAM_RSV_0);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_RSV1: %d\n",
                 ParamsInRam.COLOR_PARAM_RSV_1);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_RSV2: %d\n",
                 ParamsInRam.COLOR_PARAM_RSV_2);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_RSV3: %d\n",
                 ParamsInRam.COLOR_PARAM_RSV_3);
    LOG_FWLMC(SmoothFWLMC);            // LOG FWLMC
    LOG_FWCOLORSAT(SmoothFWCOLORSAT);  // LOG FWCOLORSAT
    LOG_FWCOLOR(SmoothFWCOLOR);        // LOG FWCOLOR
  }
}
#endif

/*
 * This is the function do SmoothCOLOR for db version.
 * SmoothCOLOR_DB_2MODE is for MT6983 and after chip.
 * Due to C3D support 2 Mode_Sel
 * Where interface include IsCapture, CT, LV, Colorinfo, FDinfo, 4 color tbl,
 * color param, SmoothColor output, TNC_GGM_BEDORE_C3D setting, FW_COLOR result,
 * FW_LMC result, SmoothColor version, rFirstTimeBoot, previous frame result
 * output: rSmoothCOLOR_TBL, rTNC_GGM_BEFORE_C3D, rSmoothCOLOR_FWCOLOR,
 * rSmoothCOLOR_FWLMC, rSmoothColor_Prv
 */
MVOID SmoothCOLOR_DB_2MODE(
    MBOOL IsCapture,         // Scenario
    MUINT32 u4UpperCT,       // Upper CT
    MUINT32 u4LowerCT,       // Lower CT
    MINT32 i4UpperLV,        // Upper LV
    MINT32 i4LowerLV,        // Lower LV
    Color_Info& rColorInfo,  // Including CCT, RealLV & AWB gain
    mtk::isphal::CAMERA_TUNING_FD_INFO_T const& rFdInfo,  // FDInfo structure
    const ISP_DB_COLOR_2MODE_STRUCT(
        rNVRAM_COLORS_LV_Lo_CT_Lo),  // DB Color Table, define in
                                     // ispis_fw_db.h
    const ISP_DB_COLOR_2MODE_STRUCT(
        rNVRAM_COLORS_LV_Lo_CT_Up),  // DB Color Table, define in
                                     // ispis_fw_db.h
    const ISP_DB_COLOR_2MODE_STRUCT(
        rNVRAM_COLORS_LV_Up_CT_Lo),  // DB Color Table, define in
                                     // ispis_fw_db.h
    const ISP_DB_COLOR_2MODE_STRUCT(
        rNVRAM_COLORS_LV_Up_CT_Up),          // DB Color Table, define in
                                             // ispis_fw_db.h
    const isp_colorparam_Param* Para_Color,  // Color Param
    mtk_img_uapi_regmap_raw_tnc* pTNC,  // SmoothColor Output: write to HW reg
    MBOOL& rFirstTimeBoot,              // True if first time call smoothcolor
    mtk_img_uapi_regmap_raw_tnc* pTNC_Prv,      // Previous frame HW reg
    COLOR_EXIF_INFO* pExif_info,                // Color sw tag
    ISP_COLOR_SWREG_PREV_STRUCT* pSWreg_Prv) {  // Previous frame SW reg

  /*
   * SET ADB CMD
   */
  // Caculate fw register interpolation if bfwcolorparamDump is true
  getPropInt("vendor.debug.fwcolorparam.dump", &bfwcolorparamDump, 0);
  // Print smoothcolor final output if bSmoothColorOutDebug is true (user debug)
  getPropInt("vendor.debug.smoothcolorfout.dump", &bSmoothColorOutDebug, 0);
  // Dump smoothcolor intermediate result debug info if debugDump is true
  getPropInt("vendor.debug.smoothcolorinter.dump", &debugDump,
             0);  // necessary log for intermediate steps

  MBOOL SColorUnitTest = MFALSE;  // SmoothCOLOR Unit Test On/Off
  getPropInt("vendor.debug.smooth_color.ut", &SColorUnitTest, 0);

  MBOOL IsLock = MFALSE;  // Force lock smooth color
  getPropInt("vendor.debug.smooth_color.lock", &IsLock, 0);

  /*
   * Read Color parameters of SmoothColor
   */
  const isp_colorparam_Param& ParamsInRam = *Para_Color;

  /*
   * Read 4 table of CT LV endpoint
   */
  // Reference LL/LU/UL/UU C3D tbl: 9x9x9
  const isp_c3dlut_Param& LV_Lo_CT_Lo_C3D_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.C3D_TBL);
  const isp_c3dlut_Param& LV_Lo_CT_Up_C3D_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.C3D_TBL);
  const isp_c3dlut_Param& LV_Up_CT_Lo_C3D_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.C3D_TBL);
  const isp_c3dlut_Param& LV_Up_CT_Up_C3D_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Up.C3D_TBL);

  // Reference LL/LU/UL/UU C3D tbl: 17x17x17
  const isp_c3dlut17_Param& LV_Lo_CT_Lo_C3D_Tbl_17 =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.C3D_TBL_17);
  const isp_c3dlut17_Param& LV_Lo_CT_Up_C3D_Tbl_17 =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.C3D_TBL_17);
  const isp_c3dlut17_Param& LV_Up_CT_Lo_C3D_Tbl_17 =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.C3D_TBL_17);
  const isp_c3dlut17_Param& LV_Up_CT_Up_C3D_Tbl_17 =
      *(rNVRAM_COLORS_LV_Up_CT_Up.C3D_TBL_17);

  // Reference LL/LU/UL/LL color table
  const isp_color_Param& LV_Lo_CT_Lo_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.COLOR_TBL);
  const isp_color_Param& LV_Lo_CT_Up_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.COLOR_TBL);
  const isp_color_Param& LV_Up_CT_Lo_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.COLOR_TBL);
  const isp_color_Param& LV_Up_CT_Up_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.COLOR_TBL);

  // Reference FWCOLOR table
  const isp_fwcolor_Param& LV_Lo_CT_Lo_FWCOLOR_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLOR_ENG);
  const isp_fwcolor_Param& LV_Lo_CT_Up_FWCOLOR_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.FW_COLOR_ENG);
  const isp_fwcolor_Param& LV_Up_CT_Lo_FWCOLOR_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.FW_COLOR_ENG);
  const isp_fwcolor_Param& LV_Up_CT_Up_FWCOLOR_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Up.FW_COLOR_ENG);

  // Reference FWCOLORSAT table
  const isp_fwcolorsat_Param& LV_Lo_CT_Lo_FWCOLORSAT_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLORSAT_ENG);
  const isp_fwcolorsat_Param& LV_Lo_CT_Up_FWCOLORSAT_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.FW_COLORSAT_ENG);
  const isp_fwcolorsat_Param& LV_Up_CT_Lo_FWCOLORSAT_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.FW_COLORSAT_ENG);
  const isp_fwcolorsat_Param& LV_Up_CT_Up_FWCOLORSAT_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Up.FW_COLORSAT_ENG);

  // Reference FWLMC table
  const isp_fwlmc_Param& LV_Lo_CT_Lo_FWLMC_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_LMC_ENG);
  const isp_fwlmc_Param& LV_Lo_CT_Up_FWLMC_Tbl =
      *(rNVRAM_COLORS_LV_Lo_CT_Up.FW_LMC_ENG);
  const isp_fwlmc_Param& LV_Up_CT_Lo_FWLMC_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Lo.FW_LMC_ENG);
  const isp_fwlmc_Param& LV_Up_CT_Up_FWLMC_Tbl =
      *(rNVRAM_COLORS_LV_Up_CT_Up.FW_LMC_ENG);

  // Reference Previous frame
  mtk_img_uapi_regmap_raw_tnc& rSmoothColor_Prv = *pTNC_Prv;

  /*
   * Memory Copy of FW Registers final result from LL tbl
   * for bfwcolorparamDump = 0, dont cal fwcolor interpolation
   */
  // Reference Previous frame sw reg
  // record smoothFWCOLOR final result
  isp_fwcolor_Param& SmoothFWCOLOR = pSWreg_Prv->pSmoothFWCOLOR_Prv;
  // record smoothFWCOLOR final result
  isp_fwcolorsat_Param& SmoothFWCOLORSAT = pSWreg_Prv->pSmoothFWCOLORSAT_Prv;
  // record smoothFWLMC final result
  isp_fwlmc_Param& SmoothFWLMC = pSWreg_Prv->pSmoothFWLMC_Prv;

  /*
   * Initialize Parameter
   */
  MUINT32 u4RealCT = rColorInfo.NoPrefCCT;
  // a_rAWBOutput.rAWBInfo.i4CCT (No Pref CT)
  MINT32 i4RealLV = rColorInfo.RealLV;  // i4RealLightValue_x10 (LV is signed)
  MUINT32 u4C3DEn = rColorInfo.u4TNC_C3D_EN;  // 1: C3D enable, 0: disable
  MUINT32 u4LMCEn = rColorInfo.u4TNC_LMC_EN;  // 1: LMC enable, 0: disable
  MUINT32 u4COLOR30En = rColorInfo.u4TNC_COLOR_EN;
  // 1: COLOR3.0 enable, 0: disable
  MUINT32 u4FRAMEID = rColorInfo.u4frameid;
  MUINT16 rVer = g_Smooth_Color_Ver;  // version

  ISP_SMOOTH_COLOR_PARAM_T Param;  // self-define Color Param for sub-func cal
  Param.bIsInitial = rFirstTimeBoot;                  // True if is firstboot
  Param.bIsCapture = IsCapture;                       // True if is capture
  Param.u4LumStep = ParamsInRam.COLOR_PARAM_LUM_SPD;  // IIR LUM SPEED
  Param.u4SatStep = ParamsInRam.COLOR_PARAM_SAT_SPD;  // IIR SAT SPEED
  Param.u4HueStep = ParamsInRam.COLOR_PARAM_HUE_SPD;  // IIR HUE SPEED
  Param.u4CapSmoothEN = ParamsInRam.COLOR_PARAM_CAP_SMOOTH_EN;
  // Capture smooth enable, default enable
  Param.u4C3DModeSel = ParamsInRam.TNC_C3D_MODE_SEL;
  // C3D table size sel (0:9x9x9 1:17x17x17)
  Param.u4AdvanceMode = ParamsInRam.FW_COLOR_ADVANCE_MODE;
  // Tuning mode (0: YSH, 1: DLUV)

  MUINT32 c3dlut_num;

  if (Param.u4C3DModeSel == 0) {
    c3dlut_num = 729;
  } else {
    c3dlut_num = 4913;
  }

  /*
   * Log to check infomation
   */
  COLOR_LOG_IF(debugDump, "[%s()] u4FRAMEID = %d, bIsCapture = %d",
               __FUNCTION__, u4FRAMEID, Param.bIsCapture);
  COLOR_LOG_IF(debugDump,
               "[%s()] u4RealCT = %d, u4LowerCT = %d, u4UpperCT = %d, i4RealLV "
               "= %d, i4LowerLV = %d, i4UpperLV = %d from flow\n",
               __FUNCTION__, u4RealCT, u4LowerCT, u4UpperCT, i4RealLV,
               i4LowerLV, i4UpperLV);
  COLOR_LOG_IF(debugDump, "[%s()] rColorInfo C3D/LMC/COLOR30 EN = %d, %d, %d",
               __FUNCTION__, u4C3DEn, u4LMCEn, u4COLOR30En);
  COLOR_LOG_IF(debugDump, "[%s()] u4C3DModeSel = %d, u4AdvanceMode = %d",
               __FUNCTION__, Param.u4C3DModeSel, Param.u4AdvanceMode);

  /*
   * Assign parameter
   */
  // set first frame to spped up IIR convergence
  if (Param.bIsInitial == MTRUE) {
    // set rSmoothColor_Prv.TNC_C3D_LUT as LL setting when bIsInitial
    if (Param.u4C3DModeSel == 0) {
        for (int i = 0; i < c3dlut_num; ++i) {
          rSmoothColor_Prv.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_R =
              LV_Lo_CT_Lo_C3D_Tbl.TNC_C3D_LUT[i] & 0x3FF;
          rSmoothColor_Prv.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_G =
              (LV_Lo_CT_Lo_C3D_Tbl.TNC_C3D_LUT[i] >> 10) & 0x3FF;
          rSmoothColor_Prv.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_B =
              (LV_Lo_CT_Lo_C3D_Tbl.TNC_C3D_LUT[i] >> 20) & 0x3FF;
        }
    } else {
        for (int i = 0; i < c3dlut_num; ++i) {
          rSmoothColor_Prv.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_R =
              LV_Lo_CT_Lo_C3D_Tbl_17.TNC_C3D_LUT_17[i] & 0x3FF;
          rSmoothColor_Prv.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_G =
              (LV_Lo_CT_Lo_C3D_Tbl_17.TNC_C3D_LUT_17[i] >> 10) & 0x3FF;
          rSmoothColor_Prv.TNC_C3D_LUT[i].bits.TNC_C3D_LUT_B =
              (LV_Lo_CT_Lo_C3D_Tbl_17.TNC_C3D_LUT_17[i] >> 20) & 0x3FF;
        }
    }

    Assign_TNC_LMC(LV_Lo_CT_Lo_Tbl, rSmoothColor_Prv);

    // set SmoothFWCOLOR, SmoothFWCOLORSAT, SmoothFWLMC as LL setting when
    // bIsInitial MemoryCopy for Final FWCOLOR tbl
    memcpy(&SmoothFWCOLOR, rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLOR_ENG,
           sizeof(isp_fwcolor_Param));
    // double check these 3 types size when build time
    static_assert(PureTypesCheck<decltype(SmoothFWCOLOR),
        decltype(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLOR_ENG),
        isp_fwcolor_Param>::isSameSize(), "SmoothFWCOLOR size wrong");

    // MemoryCopy for Final FWCOLORSAT tbl
    memcpy(&SmoothFWCOLORSAT, rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLORSAT_ENG,
           sizeof(isp_fwcolorsat_Param));
    // double check these 3 types size when build time
    static_assert(PureTypesCheck<decltype(SmoothFWCOLORSAT),
        decltype(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_COLORSAT_ENG),
        isp_fwcolorsat_Param>::isSameSize(), "SmoothFWCOLORSAT size wrong");

    // MemoryCopy for Final FWLMC tbl
    memcpy(&SmoothFWLMC, rNVRAM_COLORS_LV_Lo_CT_Lo.FW_LMC_ENG,
           sizeof(isp_fwlmc_Param));
    // double check these 3 types size when build time
    static_assert(PureTypesCheck<decltype(SmoothFWLMC),
        decltype(rNVRAM_COLORS_LV_Lo_CT_Lo.FW_LMC_ENG),
        isp_fwlmc_Param>::isSameSize(), "SmoothFWLMC size wrong");
    COLOR_LOG_IF(debugDump, "[%s()] Initialize as LL DB when bIsInitial\n",
                 __FUNCTION__);
  }

  if (SColorUnitTest == 1) {
    //--- if unit test, menu LV/CT for UT ---//

    Param.u4RealMired = 1000000 / 3891;   // Real Mired CT
    Param.u4UpperMired = 1000000 / 4000;  // Upper Mired CT
    Param.u4LowerMired = 1000000 / 3700;  // Lower Mired CT

    Param.i4RealLV = 73;    // Real LV
    Param.i4UpperLV = 100;  // Upper LV
    Param.i4LowerLV = 50;   // Lower LV

    COLOR_LOG_IF(debugDump, "[%s()] SColorUnitTest mode!!", __FUNCTION__);

    COLOR_LOG_IF(debugDump,
        "[%s()] u4RealMiredCT = %d, u4LowerMiredCT = %d, u4UpperMiredCT = %d, "
        "i4RealLV = %d, i4LowerLV = %d, i4UpperLV = %d\n",
        __FUNCTION__, Param.u4RealMired, Param.u4LowerMired, Param.u4UpperMired,
        Param.i4RealLV, Param.i4LowerLV, Param.i4UpperLV);

  } else {
    //--- else real phone setting ---//
    // Mired color temperature
    if (u4RealCT == 0)
      u4RealCT = 1;  // avoid divide to 0
    if (u4UpperCT == 0)
      u4UpperCT = 1;  // avoid divide to 0
    if (u4LowerCT == 0)
      u4LowerCT = 1;  // avoid divide to 0

    Param.u4RealMired = 1000000 / u4RealCT;    // Real Mired CT
    Param.u4UpperMired = 1000000 / u4UpperCT;  // Upper Mired CT
    Param.u4LowerMired = 1000000 / u4LowerCT;  // Lower Mired CT

    Param.i4RealLV = i4RealLV;    // Real LV
    Param.i4LowerLV = i4LowerLV;  // Lower LV
    Param.i4UpperLV = i4UpperLV;  // Upper LV

    COLOR_LOG_IF(debugDump,
        "[%s()] u4RealMiredCT = %d, u4LowerMiredCT = %d, u4UpperMiredCT = %d, "
        "i4RealLV = %d, i4LowerLV = %d, i4UpperLV = %d\n",
        __FUNCTION__, Param.u4RealMired, Param.u4LowerMired, Param.u4UpperMired,
        Param.i4RealLV, Param.i4LowerLV, Param.i4UpperLV);
  }

  /*
   * Interpolation start
   */
  if (IsLock == 1) {
    //--- if force lock, don't do SmoothColor interpolation ---//
    COLOR_LOG_IF(debugDump, "[%s()] Force Lock SmoothColor!!\n", __FUNCTION__);
  } else {
    //-- if SmoothColor is enable, do SmoohtColor --//
    //
    // InterParam***_DB for HW register interpolation parsing from DB
    // InterFW***_DB for SW register interpolation parsing from DB
    //

    // C3D Interpolation Function
    // ModeSel = 0: cal InterParamC3D_DB_MODE0, 1: InterParamC3D_DB_MODE1
    // if (u4C3DEn==1)
    if (Param.u4C3DModeSel == 0) {
      InterParamC3D_DB_MODE0(Param, LV_Lo_CT_Lo_C3D_Tbl, LV_Lo_CT_Up_C3D_Tbl,
                             LV_Up_CT_Lo_C3D_Tbl, LV_Up_CT_Up_C3D_Tbl,
                             rSmoothColor_Prv, 1);
      COLOR_LOG_IF(debugDump,
                   "[%s()] TNC_D1A_C3D_MODE_SEL = %d "
                   "Excute InterParamC3D_DB_MODE0.\n",
                   __FUNCTION__, Param.u4C3DModeSel);
    } else if (Param.u4C3DModeSel == 1) {
      InterParamC3D_DB_MODE1(Param, LV_Lo_CT_Lo_C3D_Tbl_17,
                             LV_Lo_CT_Up_C3D_Tbl_17, LV_Up_CT_Lo_C3D_Tbl_17,
                             LV_Up_CT_Up_C3D_Tbl_17, rSmoothColor_Prv, 1);
      COLOR_LOG_IF(debugDump, "[%s()] TNC_D1A_C3D_MODE_SEL = %d "
                   "Excute InterParamC3D_DB_MODE1.\n",
                   __FUNCTION__, Param.u4C3DModeSel);
    } else {
      COLOR_LOG_IF(debugDump, "[%s()] TNC_D1A_C3D_MODE_SEL = %d "
                   "Don't excute InterParamC3D "
                   "due to MODE_SEL should be 0 or 1.\n",
                   __FUNCTION__, Param.u4C3DModeSel);
    }

    // LMC Interpolation Function W1/W2/W3, InterParamLMC_DB_DRV: alg assign val
    // if (u4LMCEn==1)
    InterParamLMC_DB_DRV(Param, LV_Lo_CT_Lo_Tbl, LV_Lo_CT_Up_Tbl,
                         LV_Up_CT_Lo_Tbl, LV_Up_CT_Up_Tbl, rSmoothColor_Prv, 1);

    if (bfwcolorparamDump) {
      //--- if bfwcolorparamDump is True, do SW registers interpolation ---//
      //
      // Enable do fwcolor interpolation and dump fwcolor param in EXIF
      // otherwise: don't cal for saving performance and EXIF get LL tbl value
      //
      COLOR_LOG_IF(debugDump, "[%s()] bfwcolorparamDump = True\n",
                   __FUNCTION__);

      // FWCOLOR Interpolation Function: MT6983 and after support IIR
      InterFWCOLOR_DB(Param, LV_Lo_CT_Lo_FWCOLOR_Tbl, LV_Lo_CT_Up_FWCOLOR_Tbl,
                      LV_Up_CT_Lo_FWCOLOR_Tbl, LV_Up_CT_Up_FWCOLOR_Tbl,
                      SmoothFWCOLOR, 1);

      // FWCOLORSAT Interpolation Function: MT6983 and after support IIR
      InterFWCOLORSAT_DB(Param, LV_Lo_CT_Lo_FWCOLORSAT_Tbl,
                         LV_Lo_CT_Up_FWCOLORSAT_Tbl, LV_Up_CT_Lo_FWCOLORSAT_Tbl,
                         LV_Up_CT_Up_FWCOLORSAT_Tbl, SmoothFWCOLORSAT, 1);

      // FWLMC Interpolation Function: MT6983 and after support IIR
      InterFWLMC_DB(Param, LV_Lo_CT_Lo_FWLMC_Tbl, LV_Lo_CT_Up_FWLMC_Tbl,
                 LV_Up_CT_Lo_FWLMC_Tbl, LV_Up_CT_Up_FWLMC_Tbl, SmoothFWLMC, 1);
    }
  }

  // Interpolation End

  /*
   * Force some control registers to specific value
   */
  // return C1D table
  rSmoothColor_Prv.TNC_C3D_C1D_000_001.bits.TNC_C1D_000 = 0;
  rSmoothColor_Prv.TNC_C3D_C1D_000_001.bits.TNC_C1D_001 = 256;
  rSmoothColor_Prv.TNC_C3D_C1D_002_003.bits.TNC_C1D_002 = 512;
  rSmoothColor_Prv.TNC_C3D_C1D_002_003.bits.TNC_C1D_003 = 768;
  rSmoothColor_Prv.TNC_C3D_C1D_004_005.bits.TNC_C1D_004 = 1024;
  rSmoothColor_Prv.TNC_C3D_C1D_004_005.bits.TNC_C1D_005 = 1280;
  rSmoothColor_Prv.TNC_C3D_C1D_006_007.bits.TNC_C1D_006 = 1536;
  rSmoothColor_Prv.TNC_C3D_C1D_006_007.bits.TNC_C1D_007 = 1792;
  rSmoothColor_Prv.TNC_C3D_C1D_008_009.bits.TNC_C1D_008 = 2048;
  rSmoothColor_Prv.TNC_C3D_C1D_008_009.bits.TNC_C1D_009 = 2304;
  rSmoothColor_Prv.TNC_C3D_C1D_010_011.bits.TNC_C1D_010 = 2560;
  rSmoothColor_Prv.TNC_C3D_C1D_010_011.bits.TNC_C1D_011 = 2816;
  rSmoothColor_Prv.TNC_C3D_C1D_012_013.bits.TNC_C1D_012 = 3072;
  rSmoothColor_Prv.TNC_C3D_C1D_012_013.bits.TNC_C1D_013 = 3328;
  rSmoothColor_Prv.TNC_C3D_C1D_014_015.bits.TNC_C1D_014 = 3584;
  rSmoothColor_Prv.TNC_C3D_C1D_014_015.bits.TNC_C1D_015 = 3840;
  rSmoothColor_Prv.TNC_C3D_C1D_016_017.bits.TNC_C1D_016 = 4096;
  rSmoothColor_Prv.TNC_C3D_C1D_016_017.bits.TNC_C1D_017 = 4608;
  rSmoothColor_Prv.TNC_C3D_C1D_018_019.bits.TNC_C1D_018 = 5120;
  rSmoothColor_Prv.TNC_C3D_C1D_018_019.bits.TNC_C1D_019 = 5632;
  rSmoothColor_Prv.TNC_C3D_C1D_020_021.bits.TNC_C1D_020 = 6144;
  rSmoothColor_Prv.TNC_C3D_C1D_020_021.bits.TNC_C1D_021 = 6656;
  rSmoothColor_Prv.TNC_C3D_C1D_022_023.bits.TNC_C1D_022 = 7168;
  rSmoothColor_Prv.TNC_C3D_C1D_022_023.bits.TNC_C1D_023 = 7680;
  rSmoothColor_Prv.TNC_C3D_C1D_024_025.bits.TNC_C1D_024 = 8192;
  rSmoothColor_Prv.TNC_C3D_C1D_024_025.bits.TNC_C1D_025 = 9216;
  rSmoothColor_Prv.TNC_C3D_C1D_026_027.bits.TNC_C1D_026 = 10240;
  rSmoothColor_Prv.TNC_C3D_C1D_026_027.bits.TNC_C1D_027 = 11264;
  rSmoothColor_Prv.TNC_C3D_C1D_028_029.bits.TNC_C1D_028 = 12288;
  rSmoothColor_Prv.TNC_C3D_C1D_028_029.bits.TNC_C1D_029 = 13312;
  rSmoothColor_Prv.TNC_C3D_C1D_030_031.bits.TNC_C1D_030 = 14336;
  rSmoothColor_Prv.TNC_C3D_C1D_030_031.bits.TNC_C1D_031 = 15360;
  // return Mode Sel set from DB
  rSmoothColor_Prv.TNC_C3D_CFG.bits.TNC_C3D_MODE_SEL = Param.u4C3DModeSel;
  // return TNC_GGM_BEFORE_C3D = 1;
  rSmoothColor_Prv.TNC_TNC_CTL.bits.TNC_GGM_BEFORE_C3D = 1;

  /*
   * SmoothColor HW results assign to drv param
   * pTNC represent current frame result, copy from rSmoothColor_Prv
   * rSmoothColor_Prv record for IIR
   */

  if (u4C3DEn) {
    for (int i = 0; i < c3dlut_num; i++) {
      pTNC->TNC_C3D_LUT[i].val = rSmoothColor_Prv.TNC_C3D_LUT[i].val;
    }
    pTNC->TNC_C3D_C1D_000_001.val = rSmoothColor_Prv.TNC_C3D_C1D_000_001.val;
    pTNC->TNC_C3D_C1D_002_003.val = rSmoothColor_Prv.TNC_C3D_C1D_002_003.val;
    pTNC->TNC_C3D_C1D_004_005.val = rSmoothColor_Prv.TNC_C3D_C1D_004_005.val;
    pTNC->TNC_C3D_C1D_006_007.val = rSmoothColor_Prv.TNC_C3D_C1D_006_007.val;
    pTNC->TNC_C3D_C1D_008_009.val = rSmoothColor_Prv.TNC_C3D_C1D_008_009.val;
    pTNC->TNC_C3D_C1D_010_011.val = rSmoothColor_Prv.TNC_C3D_C1D_010_011.val;
    pTNC->TNC_C3D_C1D_012_013.val = rSmoothColor_Prv.TNC_C3D_C1D_012_013.val;
    pTNC->TNC_C3D_C1D_014_015.val = rSmoothColor_Prv.TNC_C3D_C1D_014_015.val;
    pTNC->TNC_C3D_C1D_016_017.val = rSmoothColor_Prv.TNC_C3D_C1D_016_017.val;
    pTNC->TNC_C3D_C1D_018_019.val = rSmoothColor_Prv.TNC_C3D_C1D_018_019.val;
    pTNC->TNC_C3D_C1D_020_021.val = rSmoothColor_Prv.TNC_C3D_C1D_020_021.val;
    pTNC->TNC_C3D_C1D_022_023.val = rSmoothColor_Prv.TNC_C3D_C1D_022_023.val;
    pTNC->TNC_C3D_C1D_024_025.val = rSmoothColor_Prv.TNC_C3D_C1D_024_025.val;
    pTNC->TNC_C3D_C1D_026_027.val = rSmoothColor_Prv.TNC_C3D_C1D_026_027.val;
    pTNC->TNC_C3D_C1D_028_029.val = rSmoothColor_Prv.TNC_C3D_C1D_028_029.val;
    pTNC->TNC_C3D_C1D_030_031.val = rSmoothColor_Prv.TNC_C3D_C1D_030_031.val;

    pTNC->TNC_TNC_CTL.bits.TNC_GGM_BEFORE_C3D = 1;  // GGM_BEFORE_C3D fix 1
    pTNC->TNC_C3D_CFG.bits.TNC_C3D_MODE_SEL =
        rSmoothColor_Prv.TNC_C3D_CFG.bits.TNC_C3D_MODE_SEL;

    // Print log to check drv registers has been written
    COLOR_LOG_IF(debugDump,
                 "[%s()] RD check C3D driver registers has been"
                 " written\n", __FUNCTION__);
    COLOR_LOG_IF(debugDump, "[%s()] rSmoothColor_Prv TNC_C3D_LUT[728] = %u\n",
                 __FUNCTION__, rSmoothColor_Prv.TNC_C3D_LUT[728].val);
    COLOR_LOG_IF(debugDump, "[%s()] pTNC TNC_C3D_LUT[728] = %u\n", __FUNCTION__,
                 pTNC->TNC_C3D_LUT[728].val);

    COLOR_LOG_IF(debugDump, "[%s()] rSmoothColor_Prv TNC_C3D_LUT[4912] = %u\n",
                 __FUNCTION__, rSmoothColor_Prv.TNC_C3D_LUT[4912].val);
    COLOR_LOG_IF(debugDump, "[%s()] pTNC TNC_C3D_LUT[4912] = %u\n",
                 __FUNCTION__, pTNC->TNC_C3D_LUT[4912].val);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC TNC_GGM_BEFORE_C3D = %d\n",
                 __FUNCTION__, pTNC->TNC_TNC_CTL.bits.TNC_GGM_BEFORE_C3D);

    COLOR_LOG_IF(debugDump, "[%s()] pTNC TNC_C3D_MODE_SEL = %d\n", __FUNCTION__,
                 pTNC->TNC_C3D_CFG.bits.TNC_C3D_MODE_SEL);

    Check_TNC_C3D_pTNC(pTNC, c3dlut_num);
  }

  if (u4LMCEn) {
    pTNC->TNC_LMC_CFG.val = rSmoothColor_Prv.TNC_LMC_CFG.val;
    pTNC->TNC_LMC_W1_R_0.val = rSmoothColor_Prv.TNC_LMC_W1_R_0.val;
    pTNC->TNC_LMC_W1_R_1.val = rSmoothColor_Prv.TNC_LMC_W1_R_1.val;
    pTNC->TNC_LMC_W1_R_2.val = rSmoothColor_Prv.TNC_LMC_W1_R_2.val;
    pTNC->TNC_LMC_W1_R_3.val = rSmoothColor_Prv.TNC_LMC_W1_R_3.val;
    pTNC->TNC_LMC_W1_R_4.val = rSmoothColor_Prv.TNC_LMC_W1_R_4.val;
    pTNC->TNC_LMC_W1_G_0.val = rSmoothColor_Prv.TNC_LMC_W1_G_0.val;
    pTNC->TNC_LMC_W1_G_1.val = rSmoothColor_Prv.TNC_LMC_W1_G_1.val;
    pTNC->TNC_LMC_W1_G_2.val = rSmoothColor_Prv.TNC_LMC_W1_G_2.val;
    pTNC->TNC_LMC_W1_G_3.val = rSmoothColor_Prv.TNC_LMC_W1_G_3.val;
    pTNC->TNC_LMC_W1_G_4.val = rSmoothColor_Prv.TNC_LMC_W1_G_4.val;
    pTNC->TNC_LMC_W1_B_0.val = rSmoothColor_Prv.TNC_LMC_W1_B_0.val;
    pTNC->TNC_LMC_W1_B_1.val = rSmoothColor_Prv.TNC_LMC_W1_B_1.val;
    pTNC->TNC_LMC_W1_B_2.val = rSmoothColor_Prv.TNC_LMC_W1_B_2.val;
    pTNC->TNC_LMC_W1_B_3.val = rSmoothColor_Prv.TNC_LMC_W1_B_3.val;
    pTNC->TNC_LMC_W1_B_4.val = rSmoothColor_Prv.TNC_LMC_W1_B_4.val;
    pTNC->TNC_LMC_W2_R_0.val = rSmoothColor_Prv.TNC_LMC_W2_R_0.val;
    pTNC->TNC_LMC_W2_R_1.val = rSmoothColor_Prv.TNC_LMC_W2_R_1.val;
    pTNC->TNC_LMC_W2_R_2.val = rSmoothColor_Prv.TNC_LMC_W2_R_2.val;
    pTNC->TNC_LMC_W2_R_3.val = rSmoothColor_Prv.TNC_LMC_W2_R_3.val;
    pTNC->TNC_LMC_W2_R_4.val = rSmoothColor_Prv.TNC_LMC_W2_R_4.val;
    pTNC->TNC_LMC_W2_G_0.val = rSmoothColor_Prv.TNC_LMC_W2_G_0.val;
    pTNC->TNC_LMC_W2_G_1.val = rSmoothColor_Prv.TNC_LMC_W2_G_1.val;
    pTNC->TNC_LMC_W2_G_2.val = rSmoothColor_Prv.TNC_LMC_W2_G_2.val;
    pTNC->TNC_LMC_W2_G_3.val = rSmoothColor_Prv.TNC_LMC_W2_G_3.val;
    pTNC->TNC_LMC_W2_G_4.val = rSmoothColor_Prv.TNC_LMC_W2_G_4.val;
    pTNC->TNC_LMC_W2_B_0.val = rSmoothColor_Prv.TNC_LMC_W2_B_0.val;
    pTNC->TNC_LMC_W2_B_1.val = rSmoothColor_Prv.TNC_LMC_W2_B_1.val;
    pTNC->TNC_LMC_W2_B_2.val = rSmoothColor_Prv.TNC_LMC_W2_B_2.val;
    pTNC->TNC_LMC_W2_B_3.val = rSmoothColor_Prv.TNC_LMC_W2_B_3.val;
    pTNC->TNC_LMC_W2_B_4.val = rSmoothColor_Prv.TNC_LMC_W2_B_4.val;
    pTNC->TNC_LMC_W3_R_0.val = rSmoothColor_Prv.TNC_LMC_W3_R_0.val;
    pTNC->TNC_LMC_W3_R_1.val = rSmoothColor_Prv.TNC_LMC_W3_R_1.val;
    pTNC->TNC_LMC_W3_R_2.val = rSmoothColor_Prv.TNC_LMC_W3_R_2.val;
    pTNC->TNC_LMC_W3_R_3.val = rSmoothColor_Prv.TNC_LMC_W3_R_3.val;
    pTNC->TNC_LMC_W3_R_4.val = rSmoothColor_Prv.TNC_LMC_W3_R_4.val;
    pTNC->TNC_LMC_W3_G_0.val = rSmoothColor_Prv.TNC_LMC_W3_G_0.val;
    pTNC->TNC_LMC_W3_G_1.val = rSmoothColor_Prv.TNC_LMC_W3_G_1.val;
    pTNC->TNC_LMC_W3_G_2.val = rSmoothColor_Prv.TNC_LMC_W3_G_2.val;
    pTNC->TNC_LMC_W3_G_3.val = rSmoothColor_Prv.TNC_LMC_W3_G_3.val;
    pTNC->TNC_LMC_W3_G_4.val = rSmoothColor_Prv.TNC_LMC_W3_G_4.val;
    pTNC->TNC_LMC_W3_B_0.val = rSmoothColor_Prv.TNC_LMC_W3_B_0.val;
    pTNC->TNC_LMC_W3_B_1.val = rSmoothColor_Prv.TNC_LMC_W3_B_1.val;
    pTNC->TNC_LMC_W3_B_2.val = rSmoothColor_Prv.TNC_LMC_W3_B_2.val;
    pTNC->TNC_LMC_W3_B_3.val = rSmoothColor_Prv.TNC_LMC_W3_B_3.val;
    pTNC->TNC_LMC_W3_B_4.val = rSmoothColor_Prv.TNC_LMC_W3_B_4.val;

    // Print log to check drv registers has been written
    COLOR_LOG_IF(debugDump,
                 "[%s()] RD check LMC driver registers has been"
                 " written\n", __FUNCTION__);

    COLOR_LOG_IF(debugDump, "[%s()] rSmoothCOLOR_TBL TNC_LMC_W1_EN = %d\n",
                 __FUNCTION__, rSmoothColor_Prv.TNC_LMC_CFG.bits.TNC_LMC_W1_EN);
    COLOR_LOG_IF(debugDump, "[%s()] pTNC TNC_LMC_W1_EN = %d\n", __FUNCTION__,
                 pTNC->TNC_LMC_CFG.bits.TNC_LMC_W1_EN);

    COLOR_LOG_IF(debugDump, "[%s()] rSmoothColor_Prv TNC_LMC_W3_G_3 = %u\n",
                 __FUNCTION__, rSmoothColor_Prv.TNC_LMC_W3_G_3.val);
    COLOR_LOG_IF(debugDump, "[%s()] pTNC TNC_LMC_W3_G_3 = %u\n", __FUNCTION__,
                 pTNC->TNC_LMC_W3_G_3.val);

    Check_TNC_LMC_pTNC(pTNC);
  }

  /*
   * Set some registers to new status
   */
  rFirstTimeBoot = MFALSE;  // Clear initialize flag

  /*
   * Set sw_tag value
   */
  if (pExif_info) {
    COLOR_LOG_IF(debugDump, "[%s()] pExif_info = True\n", __FUNCTION__);
    pExif_info->COLOR_FRAME_ID = rColorInfo.u4frameid;
    pExif_info->COLOR_ALGO_VER = rVer;         // algo version
    pExif_info->COLOR_IS_CAPTURE = IsCapture;  // True if is capture
    pExif_info->COLOR_UP_CT = u4UpperCT;       // Upper CT
    pExif_info->COLOR_LOW_CT = u4LowerCT;      // Lower CT
    pExif_info->COLOR_UP_LV = i4UpperLV;       // Upper LV
    pExif_info->COLOR_LOW_LV = i4LowerLV;      // Lower LC
    // 1: COLOR3.0 enable, 0: disable
    pExif_info->COLOR_COLOR_EN = rColorInfo.u4TNC_COLOR_EN;
    // 1: C3D enable, 0: disable
    pExif_info->COLOR_C3D_EN = rColorInfo.u4TNC_C3D_EN;
    // 1: LMC enable, 0: disable
    pExif_info->COLOR_LMC_EN = rColorInfo.u4TNC_LMC_EN;
    // global-desaturate ratio from AWB
    pExif_info->COLOR_STAT_RATIO = rColorInfo.stat_ratio;
    // a_rAWBOutput.rAWBInfo.i4CCT (No Pref CT)
    pExif_info->COLOR_NO_PREF_CCT = rColorInfo.NoPrefCCT;
    // a_rAWBOutput.rAWBSyncInput_N3D.rAwbGainNoPref R gain
    pExif_info->COLOR_NO_PREFGAIN_0 = rColorInfo.AWB_NoPrefGain[0];
    // a_rAWBOutput.rAWBSyncInput_N3D.rAwbGainNoPref G gain
    pExif_info->COLOR_NO_PREFGAIN_1 = rColorInfo.AWB_NoPrefGain[1];
    // a_rAWBOutput.rAWBSyncInput_N3D.rAwbGainNoPref B gain
    pExif_info->COLOR_NO_PREFGAIN_2 = rColorInfo.AWB_NoPrefGain[2];
    // i4RealLightValue_x10 (LV is signed)
    pExif_info->COLOR_REAL_LV = rColorInfo.RealLV;
    pExif_info->COLOR_NVRAM_VER = ParamsInRam.COLOR_PARAM_VER;  // default 0
    // IIR LUM SPD
    pExif_info->COLOR_LUM_SPEED = ParamsInRam.COLOR_PARAM_LUM_SPD;
    // IIR HUE SPD
    pExif_info->COLOR_HUE_SPEED = ParamsInRam.COLOR_PARAM_HUE_SPD;
    // IIR SAT SPD
    pExif_info->COLOR_SAT_SPEED = ParamsInRam.COLOR_PARAM_SAT_SPD;
    // Capture smooth enable
    pExif_info->COLOR_CAP_SMOOTH_EN = ParamsInRam.COLOR_PARAM_CAP_SMOOTH_EN;
    pExif_info->COLOR_FW_COLOR_TUNING_MODE = ParamsInRam.FW_COLOR_ADVANCE_MODE;
    // tuning mode 0: YSH, 1: DLUV

    // Print log to check sw tag has been written
    COLOR_LOG_IF(debugDump, "[%s()] RD check pExif_info has been written\n",
                 __FUNCTION__);

    COLOR_LOG_IF(debugDump, "[%s()] TEST COLOR INFO has been written\n",
                 __FUNCTION__);

    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO IsCapture = %d\n",
                 __FUNCTION__, pExif_info->COLOR_IS_CAPTURE);
    COLOR_LOG_IF(debugDump,
                 "[%s()] EXIF COLOR INFO u4UpperCT, u4LowerCT,"
                 " i4UpperLV, i4LowerLV = %d, %d, %d, %d\n",
                 __FUNCTION__, pExif_info->COLOR_UP_CT,
                 pExif_info->COLOR_LOW_CT, pExif_info->COLOR_UP_LV,
                 pExif_info->COLOR_LOW_LV);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO COLOR30 EN = %d\n",
                 __FUNCTION__, pExif_info->COLOR_COLOR_EN);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO C3D EN = %d\n",
                 __FUNCTION__, pExif_info->COLOR_C3D_EN);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF COLOR INFO LMC EN = %d\n",
                 __FUNCTION__, pExif_info->COLOR_LMC_EN);

    EXIF_INFO_ASSIGN_FWLMC(pExif_info, SmoothFWLMC);  // FWLMC assign to Exif
    // Assign FWCOLOR rersult to COLOR_EXIF_INFO for those registers are uint8
    // use _M(D, S, TD, TS): macro to assign uint8 field to destination int32
    EXIF_INFO_ASSIGN_FWCOLORSAT_1(pExif_info, SmoothFWCOLORSAT);  // SAT G1~G7
    EXIF_INFO_ASSIGN_FWCOLORSAT_2(pExif_info, SmoothFWCOLORSAT);  // SAT G8~G14
    EXIF_INFO_ASSIGN_FWCOLORSAT_3(pExif_info, SmoothFWCOLORSAT);  // SAT G15 POI
    EXIF_INFO_ASSIGN_FWCOLOR(pExif_info, SmoothFWCOLOR);          // Hue & Luma

    pExif_info->COLOR_FW_COLOR_HG_LUMA_EN = SmoothFWCOLOR.FW_COLOR_HG_LUMA_EN;
    pExif_info->COLOR_FW_COLOR_SG_LUMA_EN = SmoothFWCOLOR.FW_COLOR_SG_LUMA_EN;
    // HG_EN/SG_EN only exist in MT6983 and after chip DB param

    pExif_info->COLOR_FW_COLOR_RSV_0 = SmoothFWCOLOR.FW_COLOR_RSV_0;  // RSV bit
    pExif_info->COLOR_FW_COLOR_RSV_1 = SmoothFWCOLOR.FW_COLOR_RSV_1;
    pExif_info->COLOR_FW_COLOR_RSV_2 = SmoothFWCOLOR.FW_COLOR_RSV_2;
    pExif_info->COLOR_FW_COLOR_RSV_3 = SmoothFWCOLOR.FW_COLOR_RSV_3;
    pExif_info->COLOR_FW_COLOR_RSV_4 = SmoothFWCOLOR.FW_COLOR_RSV_4;
    pExif_info->COLOR_FW_COLOR_RSV_5 = SmoothFWCOLOR.FW_COLOR_RSV_5;
    pExif_info->COLOR_FW_COLOR_RSV_6 = SmoothFWCOLOR.FW_COLOR_RSV_6;

    // Print log to check sw tag has been written
    COLOR_LOG_IF(debugDump, "[%s()] TEST FWLMC has been written\n",
                 __FUNCTION__);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC W1 EN = %d\n", __FUNCTION__,
                 SmoothFWLMC.FW_LMC_W1_EN);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWLMC W1 EN = %d\n", __FUNCTION__,
                 pExif_info->COLOR_FW_LMC_W1_EN);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC H W1 P1 = %d\n", __FUNCTION__,
                 SmoothFWLMC.FW_LMC_H_W1_POINT1);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWLMC H W1 P1 = %d\n", __FUNCTION__,
                 pExif_info->COLOR_FW_LMC_H_W1_POINT1);

    COLOR_LOG_IF(debugDump, "[%s()] FWLMC S W3 SL5 = %d\n", __FUNCTION__,
                 SmoothFWLMC.FW_LMC_S_W3_SLOPE5);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWLMC S W3 SL5 = %d\n", __FUNCTION__,
                 pExif_info->COLOR_FW_LMC_S_W3_SLOPE5);

    COLOR_LOG_IF(debugDump, "[%s()] TEST FWCOLORSAT has been written\n",
                 __FUNCTION__);

    COLOR_LOG_IF(debugDump, "[%s()] FWCOLOR SAT G1 HUE3 = %d\n", __FUNCTION__,
                 SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_3);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWCOLOR SAT G1 HUE3 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_3);

    COLOR_LOG_IF(debugDump, "[%s()] FWCOLOR SAT G1 HUE2 = %d\n", __FUNCTION__,
                 SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN1_TO_HUE_2);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWCOLOR SAT G1 HUE2 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN1_TO_HUE_2);

    COLOR_LOG_IF(debugDump, "[%s()] FWCOLOR SAT G7 HUE32 = %d\n", __FUNCTION__,
                 SmoothFWCOLORSAT.FW_COLOR_SAT_GAIN7_TO_HUE_32);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWCOLOR SAT G7 HUE32 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_SAT_GAIN7_TO_HUE_32);

    COLOR_LOG_IF(debugDump, "[%s()] TEST FWCOLOR has been written\n",
                 __FUNCTION__);
    COLOR_LOG_IF(debugDump, "[%s()] FWCOLOR HUE G5 HUE17 = %d\n", __FUNCTION__,
                 SmoothFWCOLOR.FW_COLOR_HUE_GAIN5_TO_HUE_17);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWCOLOR HUE G5 HUE17 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_HUE_GAIN5_TO_HUE_17);

    COLOR_LOG_IF(debugDump, "[%s()] FWCOLOR HUE P2 HUE0 = %d\n", __FUNCTION__,
                 SmoothFWCOLOR.FW_COLOR_HUE_POINT2_HUE_0);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWCOLOR HUE P2 HUE0 = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_HUE_POINT2_HUE_0);

    COLOR_LOG_IF(debugDump, "[%s()] FWCOLOR HUE P2 HUE0 = %d\n", __FUNCTION__,
                 SmoothFWCOLOR.FW_COLOR_G_SATURATION);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWCOLOR G SATURATION = %d\n",
                 __FUNCTION__, pExif_info->COLOR_FW_COLOR_G_SATURATION);
    COLOR_LOG_IF(debugDump, "[%s()] FWCOLOR HUE P2 HUE0 = %d\n", __FUNCTION__,
                 SmoothFWCOLOR.FW_COLOR_G_HUE);
    COLOR_LOG_IF(debugDump, "[%s()] EXIF FWCOLOR G HUE = %d\n", __FUNCTION__,
                 pExif_info->COLOR_FW_COLOR_G_HUE);
  }

  /*
   * Print algo final output LOG if bSmoothColorOutDebug is true for user debug
   * Should be the same as NDD .reg and .ispinfo
   */
  if (bSmoothColorOutDebug) {
    COLOR_LOG_IF(bSmoothColorOutDebug, "Print SmoothColor Log for HW reg! \n");

    LOG_C3DTBL_DRV(rSmoothColor_Prv, c3dlut_num);
    // C3D table algo assign registers
    LOG_COLORLIST_DRV(rSmoothColor_Prv);
    // color list: LMC and MODE_SEL for algo assign registers
    // C1D and COLOR30 - not print

    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] TNC_C3D_MODE_SEL: %d\n",
                 rSmoothColor_Prv.TNC_C3D_CFG.bits.TNC_C3D_MODE_SEL);

    COLOR_LOG_IF(bSmoothColorOutDebug, "Print SmoothColor Log for SW reg! \n");
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] COLOR_FRAME_ID: %d\n",
                 rColorInfo.u4frameid);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_ALGO_VER: %d\n",
                 rVer);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_IS_CAPTURE: %d\n",
                 IsCapture);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_UP_CT: %d\n",
                 u4UpperCT);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LOW_CT: %d\n",
                 u4LowerCT);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_UP_LV: %d\n",
                 i4UpperLV);
    COLOR_LOG_IF(bSmoothColorOutDebug, "[SCOLOR] SW_COLOR_LOW_LV: %d\n",
                 i4LowerLV);

    LOG_ColorInfo(rColorInfo, ParamsInRam);

    LOG_FWLMC(SmoothFWLMC);            // LOG FWLMC
    LOG_FWCOLORSAT(SmoothFWCOLORSAT);  // LOG FWCOLORSAT
    LOG_FWCOLOR(SmoothFWCOLOR);        // LOG FWCOLOR

    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] SW_COLOR_FW_COLOR_HG_LUMA_EN: %d\n",
                 SmoothFWCOLOR.FW_COLOR_HG_LUMA_EN);
    COLOR_LOG_IF(bSmoothColorOutDebug,
                 "[SCOLOR] SW_COLOR_FW_COLOR_SG_LUMA_EN: %d\n",
                 SmoothFWCOLOR.FW_COLOR_SG_LUMA_EN);
  }
}
