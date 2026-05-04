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
#include <math.h>
#include <aaa_types.h>
#include <aaa_log.h>
#include <camera_custom_nvram.h>
#include <isp_interpInfo_db.h>
#include <temporal_smooth_history.h>
#include <isp_feature.h>
#include <utilSystrace.h>
#include <isphalimp/utils/Properties.h>  //  mtk::isphal::GET_PROP
#include <isphal/IspControls.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "BasicModule/auto/isp/isp_db_Type.h"

template <class T>
MVOID Smooth_EE_0(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_ee_Param const& rUpperLowerEE,
    isp_ee_Param const& rLowerLowerEE,
    isp_ee_Param const& rUpperUpperEE,
    isp_ee_Param const& rLowerUpperEE,
    T& rSmoothEE) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // EE settings for upper ISO, lower Zoom
    // EE settings for lower ISO, lower Zoom
    // EE settings for upper ISO, upper Zoom
    // EE settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_EE =
      mtk::isphal::GET_PROP("vendor.debug.smooth_ee.enable", 0);

    INTER_LOG_IF(DB_enable_EE, \
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);
    INTER_LOG_IF(DB_enable_EE, \
                "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
                __FUNCTION__, \
                u4RealZoom, \
                u4UpperZoom, \
                u4LowerZoom);

    // _L_L = Low ISO Low Zoom, _L_U = Low ISO Up Zoom,
    // _U_L = Up ISO Low Zoom, _U_U = Up ISO Up Zoom
    double RATIO_ISO_lo = 0;
    double RATIO_ISO_up = 0;
    double RATIO_Zoom_lo = 0;
    double RATIO_Zoom_up = 0;

    // protection for out-of-bound
    if (u4RealISO <= u4LowerISO) {
        RATIO_ISO_lo = 1;
    } else if (u4RealISO >= u4UpperISO) {
        RATIO_ISO_lo = 0;
    } else {
        RATIO_ISO_lo = static_cast<double>(u4UpperISO - u4RealISO) /
          static_cast<double>(u4UpperISO - u4LowerISO);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    if (u4RealZoom <= u4LowerZoom) {
        RATIO_Zoom_lo = 1;
    } else if (u4RealZoom >= u4UpperZoom) {
        RATIO_Zoom_lo = 0;
    } else {
        RATIO_Zoom_lo = static_cast<double>(u4UpperZoom - u4RealZoom) /
          static_cast<double>(u4UpperZoom - u4LowerZoom);
    }

    RATIO_Zoom_up = 1.0 - RATIO_Zoom_lo;

    // pre load value assignment
    #ifndef EE_USE_META_BUFFER
MINT32 EE_GLUT_Y1 =\
rSmoothEE.EE_GLUT_Y1;
MINT32 EE_GLUT_X1 =\
rSmoothEE.EE_GLUT_X1;
MINT32 EE_GLUT_Y2 =\
rSmoothEE.EE_GLUT_Y2;
MINT32 EE_GLUT_X2 =\
rSmoothEE.EE_GLUT_X2;
MINT32 EE_GLUT_Y3 =\
rSmoothEE.EE_GLUT_Y3;
MINT32 EE_GLUT_X3 =\
rSmoothEE.EE_GLUT_X3;
MINT32 EE_GLUT_Y4 =\
rSmoothEE.EE_GLUT_Y4;
MINT32 EE_GLUT_X4 =\
rSmoothEE.EE_GLUT_X4;
#else
MINT32 EE_GLUT_Y1 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_1, EE_GLUT_Y1);
MINT32 EE_GLUT_X1 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_1, EE_GLUT_X1);
MINT32 EE_GLUT_Y2 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_2, EE_GLUT_Y2);
MINT32 EE_GLUT_X2 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_2, EE_GLUT_X2);
MINT32 EE_GLUT_Y3 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_3, EE_GLUT_Y3);
MINT32 EE_GLUT_X3 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_3, EE_GLUT_X3);
MINT32 EE_GLUT_Y4 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_4, EE_GLUT_Y4);
MINT32 EE_GLUT_X4 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_4, EE_GLUT_X4);
#endif

MINT32 EE_GLUT_X4_L_L = \
rLowerLowerEE.EE_GLUT_X4;
MINT32 EE_GLUT_X4_L_U = \
rLowerUpperEE.EE_GLUT_X4;
MINT32 EE_GLUT_X4_U_L = \
rUpperLowerEE.EE_GLUT_X4;
MINT32 EE_GLUT_X4_U_U = \
rUpperUpperEE.EE_GLUT_X4;

MINT32 EE_GLUT_Y4_L_L = \
rLowerLowerEE.EE_GLUT_Y4;
MINT32 EE_GLUT_Y4_L_U = \
rLowerUpperEE.EE_GLUT_Y4;
MINT32 EE_GLUT_Y4_U_L = \
rUpperLowerEE.EE_GLUT_Y4;
MINT32 EE_GLUT_Y4_U_U = \
rUpperUpperEE.EE_GLUT_Y4;

// find pseudo Y5 by Y4 & S5
MINT32 EE_GLUT_S5_L_L = \
rLowerLowerEE.EE_GLUT_S5;
MINT32 EE_GLUT_S5_L_U = \
rLowerUpperEE.EE_GLUT_S5;
MINT32 EE_GLUT_S5_U_L = \
rUpperLowerEE.EE_GLUT_S5;
MINT32 EE_GLUT_S5_U_U = \
rUpperUpperEE.EE_GLUT_S5;
EE_GLUT_S5_L_L =\
InterConvert2Neg(EE_GLUT_S5_L_L, 256);
EE_GLUT_S5_L_U =\
InterConvert2Neg(EE_GLUT_S5_L_U, 256);
EE_GLUT_S5_U_L =\
InterConvert2Neg(EE_GLUT_S5_U_L, 256);
EE_GLUT_S5_U_U =\
InterConvert2Neg(EE_GLUT_S5_U_U, 256);

MINT32 S5_sign_L_L =\
(EE_GLUT_S5_L_L >= 0) ? 1 : -1;
MINT32 EE_GLUT_Y5_L_L =\
EE_GLUT_Y4_L_L + (EE_GLUT_S5_L_L *
(255 - EE_GLUT_X4_L_L) + 8 * S5_sign_L_L) / 16;
MINT32 S5_sign_L_U =\
(EE_GLUT_S5_L_U >= 0) ? 1 : -1;
MINT32 EE_GLUT_Y5_L_U =\
EE_GLUT_Y4_L_U + (EE_GLUT_S5_L_U *
(255 - EE_GLUT_X4_L_U) + 8 * S5_sign_L_U) / 16;
MINT32 S5_sign_U_L =\
(EE_GLUT_S5_U_L >= 0) ? 1 : -1;
MINT32 EE_GLUT_Y5_U_L =\
EE_GLUT_Y4_U_L + (EE_GLUT_S5_U_L *
(255 - EE_GLUT_X4_U_L) + 8 * S5_sign_U_L) / 16;
MINT32 S5_sign_U_U =\
(EE_GLUT_S5_U_U >= 0) ? 1 : -1;
MINT32 EE_GLUT_Y5_U_U =\
EE_GLUT_Y4_U_U + (EE_GLUT_S5_U_U *
(255 - EE_GLUT_X4_U_U) + 8 * S5_sign_U_U) / 16;

MINT32 EE_GLUT_Y5 = \
    InterParam2D(RATIO_ISO_lo, \
    RATIO_ISO_up, \
    RATIO_Zoom_lo, \
    RATIO_Zoom_up, \
    EE_GLUT_Y5_L_L, \
    EE_GLUT_Y5_L_U, \
    EE_GLUT_Y5_U_L, \
    EE_GLUT_Y5_U_U, \
    4);

    // Slope Calculation
MINT32 EE_GLUT_S1 = 0;
MINT32 EE_GLUT_S2 = 0;
MINT32 EE_GLUT_S3 = 0;
MINT32 EE_GLUT_S4 = 0;
MINT32 EE_GLUT_S5 = 0;
{
    MINT32 S1 = (EE_GLUT_X1 == 0) ? 0 : \
      (MINT32)(static_cast<double>(EE_GLUT_Y1 << 4) /
      static_cast<double>(EE_GLUT_X1) + 0.5);

    EE_GLUT_S1 = (S1 > 127) ? 127 : S1;

    if ((EE_GLUT_Y2 - EE_GLUT_Y1) > 0) {
        MINT32 S2 = \
          (MINT32)(static_cast<double>((EE_GLUT_Y2 - EE_GLUT_Y1) << 4) /
          static_cast<double>(EE_GLUT_X2 - EE_GLUT_X1) + 0.5);
        EE_GLUT_S2 = (S2 > 127) ? 127 : S2;
    } else {
        MINT32 S2 = \
          (MINT32)(static_cast<double>((EE_GLUT_Y2 - EE_GLUT_Y1) << 4) /
          static_cast<double>(EE_GLUT_X2 - EE_GLUT_X1) - 0.5);
        EE_GLUT_S2 = (S2 < -128) ? -128 : S2;
    }

    if ((EE_GLUT_Y3 - EE_GLUT_Y2) > 0) {
        MINT32 S3 = \
          (MINT32)(static_cast<double>((EE_GLUT_Y3 - EE_GLUT_Y2) << 4) /
          static_cast<double>(EE_GLUT_X3 - EE_GLUT_X2) + 0.5);
        EE_GLUT_S3 = (S3 > 127) ? 127 : S3;
    } else {
        MINT32 S3 = \
          (MINT32)(static_cast<double>((EE_GLUT_Y3 - EE_GLUT_Y2) << 4) /
          static_cast<double>(EE_GLUT_X3 - EE_GLUT_X2) - 0.5);
        EE_GLUT_S3 = (S3 < -128) ? -128 : S3;
    }

    if ((EE_GLUT_Y4 - EE_GLUT_Y3) > 0) {
        MINT32 S4 = \
          (MINT32)(static_cast<double>((EE_GLUT_Y4 - EE_GLUT_Y3) << 4) /
          static_cast<double>(EE_GLUT_X4 - EE_GLUT_X3) + 0.5);
        EE_GLUT_S4 = (S4 > 127) ? 127 : S4;
    } else {
        MINT32 S4 = \
          (MINT32)(static_cast<double>((EE_GLUT_Y4 - EE_GLUT_Y3) << 4) /
          static_cast<double>(EE_GLUT_X4 - EE_GLUT_X3) - 0.5);
        EE_GLUT_S4 = (S4 < -128) ? -128 : S4;
    }

    if ((EE_GLUT_Y5 - EE_GLUT_Y4) > 0) {
        MINT32 S5 = \
          (MINT32)(static_cast<double>((EE_GLUT_Y5 - EE_GLUT_Y4) << 4) /
          static_cast<double>(255 - EE_GLUT_X4) + 0.5);
        EE_GLUT_S5 = (S5 > 127) ? 127 : S5;
    } else {
        MINT32 S5 = \
          (MINT32)(static_cast<double>((EE_GLUT_Y5 - EE_GLUT_Y4) << 4) /
          static_cast<double>(255 - EE_GLUT_X4) - 0.5);
        EE_GLUT_S5 = (S5 < -128) ? -128 : S5;
    }
}
    EE_GLUT_S1 =\
InterConvert2Pos(EE_GLUT_S1, 256);
    EE_GLUT_S2 =\
InterConvert2Pos(EE_GLUT_S2, 256);
    EE_GLUT_S3 =\
InterConvert2Pos(EE_GLUT_S3, 256);
    EE_GLUT_S4 =\
InterConvert2Pos(EE_GLUT_S4, 256);
    EE_GLUT_S5 =\
InterConvert2Pos(EE_GLUT_S5, 256);
#ifndef EE_USE_META_BUFFER
    rSmoothEE.EE_GLUT_S1 =\
EE_GLUT_S1;
    rSmoothEE.EE_GLUT_S2 =\
EE_GLUT_S2;
    rSmoothEE.EE_GLUT_S3 =\
EE_GLUT_S3;
    rSmoothEE.EE_GLUT_S4 =\
EE_GLUT_S4;
    rSmoothEE.EE_GLUT_S5 =\
EE_GLUT_S5;
#else
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_1, EE_GLUT_S1) =\
EE_GLUT_S1;
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_2, EE_GLUT_S2) =\
EE_GLUT_S2;
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_3, EE_GLUT_S3) =\
EE_GLUT_S3;
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_4, EE_GLUT_S4) =\
EE_GLUT_S4;
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_5, EE_GLUT_S5) =\
EE_GLUT_S5;
#endif

    // logging
        INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S1 = %d, %d, %d", \
rLowerLowerEE.EE_GLUT_S1, \
EE_GLUT_S1, \
rUpperLowerEE.EE_GLUT_S1);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S2 = %d, %d, %d", \
rLowerLowerEE.EE_GLUT_S2, \
EE_GLUT_S2, \
rUpperLowerEE.EE_GLUT_S2);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S3 = %d, %d, %d", \
rLowerLowerEE.EE_GLUT_S3, \
EE_GLUT_S3, \
rUpperLowerEE.EE_GLUT_S3);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S4 = %d, %d, %d", \
rLowerLowerEE.EE_GLUT_S4, \
EE_GLUT_S4, \
rUpperLowerEE.EE_GLUT_S4);
    INTER_LOG_IF(DB_enable_EE, \
"EE_GLUT_S5" \
"[S,LL,LU,UL,UU] = %d, %d, %d, %d, %d", \
EE_GLUT_S5, \
rLowerLowerEE.EE_GLUT_S5, \
rLowerUpperEE.EE_GLUT_S5, \
rUpperLowerEE.EE_GLUT_S5, \
rUpperUpperEE.EE_GLUT_S5);
}

// interpolation core
#ifndef EE_USE_META_BUFFER
  #define FOR_EE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H3_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H2_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H1_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_HX_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H3_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H2_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H1_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H3_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H2_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H1_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H3_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H2_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_H1_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_LINK_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_SLNK_GN_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_SLNK_GN_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_SLNK_GN_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_SL_DEC_Y, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_TH_MIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_TH_UND, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_GLUT_TH_OVR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_ST_LB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_ST_UB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_ST_OFST_CE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_ST_SL_CE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CHR_MAXI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CHR_MINI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CHR_CNTST_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MAXI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MINI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_CNTST_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_LUMA_LMT_DIFF, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, EE_CE_SLMOD_Y2, 4, 16) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, EE_CE_SLMOD_Y1, 4, 16) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CE_SLMOD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_LMT_L, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_LMT_U, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_YOFFSET_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_YOFFSET, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_YCONST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC_EDS_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC_EDS_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EDS_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LUMA_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LUMA_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LUMA_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_HUE_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_HUE_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_HUE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_SAT_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_SAT_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_SAT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_AI_GAIN_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_AI_GAIN_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_AI_GAIN_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_CONF_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EDGE_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EDGE_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EDGE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LPF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LPF_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EDS_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LUMA_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LUMA_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LUMA_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_HUE_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_HUE_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_HUE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_SAT_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_SAT_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_SAT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_AI_GAIN_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_AI_GAIN_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_AI_GAIN_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_CONF_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EDGE_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EDGE_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EDGE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LPF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LPF_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EDS_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LUMA_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LUMA_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LUMA_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_HUE_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_HUE_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_HUE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_SAT_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_SAT_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_SAT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_AI_GAIN_THL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_AI_GAIN_THH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_AI_GAIN_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_CONF_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EDGE_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EDGE_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EDGE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LPF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LPF_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, EE_AI_GAIN_PBC_LINK, 5) \

#else
  #define FOR_EE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_1, EE_H3_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_1, EE_H2_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_1, EE_H1_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_2, EE_HX_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_2, EE_H3_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_2, EE_H2_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_2, EE_H1_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CORE_CTRL, EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CORE_CTRL, EE_H3_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CORE_CTRL, EE_H2_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CORE_CTRL, EE_H1_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_1, EE_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_1, EE_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_1, EE_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_1, EE_LUMA_MOD_Y6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_SLNK_CTRL, EE_GLUT_LINK_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_1, EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_1, EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_2, EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_2, EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_3, EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_3, EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_4, EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_4, EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_5, EE_GLUT_SL_DEC_Y, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_MIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_UND, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_OVR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ARTIFACT_CTRL, EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ARTIFACT_CTRL, EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ARTIFACT_CTRL, EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ARTIFACT_CTRL, EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_2, EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_2, EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_1, EE_ST_LB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_1, EE_ST_UB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_2, EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_2, EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_2, EE_ST_OFST_CE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_2, EE_ST_SL_CE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_CHR_MAXI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_CHR_MINI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_CHR_CNTST_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_LUMA_MAXI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_LUMA_MINI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_LUMA_CNTST_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_LUMA_LMT_DIFF, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y2, 4, 16) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y1, 4, 16) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_L, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_U, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YCONST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC_EDS_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC_EDS_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC1_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC1_EDS_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC1_LUMA_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_1, EE_PBC1_HUE_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_1, EE_PBC1_HUE_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_2, EE_PBC1_HUE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_CONF_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_0, EE_PBC2_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_0, EE_PBC2_EDS_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_0, EE_PBC2_LUMA_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_1, EE_PBC2_HUE_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_1, EE_PBC2_HUE_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_2, EE_PBC2_HUE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_CONF_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_0, EE_PBC3_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_0, EE_PBC3_EDS_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_0, EE_PBC3_LUMA_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_1, EE_PBC3_HUE_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_1, EE_PBC3_HUE_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_2, EE_PBC3_HUE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_CONF_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    EE_AI_CTRL, EE_AI_GAIN_PBC_LINK, 5) \

#endif

// interpolation log
#ifndef EE_USE_META_BUFFER
  #define FOR_EE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H3_DI_BLND_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H2_DI_BLND_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H1_DI_BLND_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_HX_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H3_DI_BLND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H2_DI_BLND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H1_DI_BLND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H3_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H2_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H1_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H3_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H2_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_H1_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MOD_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_LINK_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_SLNK_GN_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_SLNK_GN_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_SLNK_GN_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_SL_DEC_Y) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_TH_MIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_TH_UND) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_GLUT_TH_OVR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_DOT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_RESP_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_ST_LB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_ST_UB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_ST_OFST_CE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_ST_SL_CE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CHR_MAXI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CHR_MINI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CHR_CNTST_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MAXI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_MINI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_CNTST_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_LUMA_LMT_DIFF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CE_SLMOD_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CE_SLMOD_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CE_SLMOD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_LMT_L) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_LMT_U) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_YOFFSET_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_YOFFSET) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_CBOOST_YCONST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC_EDS_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC_EDS_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EDS_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LUMA_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LUMA_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LUMA_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_HUE_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_HUE_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_HUE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_SAT_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_SAT_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_SAT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_AI_GAIN_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_AI_GAIN_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_AI_GAIN_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_CONF_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EDGE_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EDGE_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_EDGE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LPF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC1_LPF_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EDS_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LUMA_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LUMA_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LUMA_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_HUE_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_HUE_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_HUE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_SAT_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_SAT_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_SAT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_AI_GAIN_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_AI_GAIN_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_AI_GAIN_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_CONF_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EDGE_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EDGE_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_EDGE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LPF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC2_LPF_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EDS_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LUMA_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LUMA_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LUMA_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_HUE_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_HUE_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_HUE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_SAT_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_SAT_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_SAT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_AI_GAIN_THL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_AI_GAIN_THH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_AI_GAIN_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_CONF_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EDGE_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EDGE_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_EDGE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LPF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_PBC3_LPF_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, EE_AI_GAIN_PBC_LINK) \

#else
  #define FOR_EE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_1, EE_H3_DI_BLND_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_1, EE_H2_DI_BLND_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_1, EE_H1_DI_BLND_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_2, EE_HX_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_2, EE_H3_DI_BLND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_2, EE_H2_DI_BLND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_BLND_CTRL_2, EE_H1_DI_BLND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CORE_CTRL, EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CORE_CTRL, EE_H3_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CORE_CTRL, EE_H2_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CORE_CTRL, EE_H1_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, EE_GN_CTRL_1, EE_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, EE_GN_CTRL_1, EE_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, EE_GN_CTRL_1, EE_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_1, EE_LUMA_MOD_Y6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_SLNK_CTRL, EE_GLUT_LINK_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_1, EE_GLUT_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_1, EE_GLUT_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_2, EE_GLUT_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_2, EE_GLUT_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_3, EE_GLUT_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_3, EE_GLUT_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_4, EE_GLUT_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_4, EE_GLUT_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_5, EE_GLUT_SL_DEC_Y) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_MIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_UND) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_OVR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ARTIFACT_CTRL, EE_DOT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ARTIFACT_CTRL, EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ARTIFACT_CTRL, EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ARTIFACT_CTRL, EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_2, EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_GN_CTRL_2, EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, EE_ST_CTRL_1, EE_ST_LB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, EE_ST_CTRL_1, EE_ST_UB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_2, EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_2, EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_2, EE_ST_OFST_CE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_ST_CTRL_2, EE_ST_SL_CE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_CHR_MAXI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_CHR_MINI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_CHR_CNTST_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_LUMA_MAXI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_LUMA_MINI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_LUMA_CNTST_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_CTRL, EE_LUMA_LMT_DIFF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_L) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_U) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YCONST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC_EDS_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC_EDS_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC1_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC1_EDS_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_0, EE_PBC1_LUMA_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_1, EE_PBC1_HUE_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_1, EE_PBC1_HUE_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_2, EE_PBC1_HUE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_CONF_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_0, EE_PBC2_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_0, EE_PBC2_EDS_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_0, EE_PBC2_LUMA_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_1, EE_PBC2_HUE_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_1, EE_PBC2_HUE_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_2, EE_PBC2_HUE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_CONF_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_0, EE_PBC3_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_0, EE_PBC3_EDS_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_0, EE_PBC3_LUMA_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_1, EE_PBC3_HUE_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_1, EE_PBC3_HUE_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_2, EE_PBC3_HUE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_CONF_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    EE_AI_CTRL, EE_AI_GAIN_PBC_LINK) \

#endif

template <class T>
MVOID Smooth_EE(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_ee_Param const& rUpperLowerEE,
    isp_ee_Param const& rLowerLowerEE,
    isp_ee_Param const& rUpperUpperEE,
    isp_ee_Param const& rLowerUpperEE,
    T& rSmoothEE) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // EE settings for upper ISO, lower Zoom
    // EE settings for lower ISO, lower Zoom
    // EE settings for upper ISO, upper Zoom
    // EE settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_EE =
      mtk::isphal::GET_PROP("vendor.debug.smooth_ee.enable", 0);

    INTER_LOG_IF(DB_enable_EE,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_EE, \
        "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
        __FUNCTION__, \
        u4RealZoom, \
        u4UpperZoom, \
        u4LowerZoom);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 0.0;
    double RATIO_Zoom_up = 0.0;

    // protection for out-of-bound
    if (u4RealISO <= u4LowerISO) {
        RATIO_ISO_lo = 1.0;
    } else if (u4RealISO >= u4UpperISO) {
        RATIO_ISO_lo = 0.0;
    } else {
        RATIO_ISO_lo = static_cast<double>(u4UpperISO - u4RealISO) /
          static_cast<double>(u4UpperISO - u4LowerISO);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    if (u4RealZoom <= u4LowerZoom) {
        RATIO_Zoom_lo = 1.0;
    } else if (u4RealZoom >= u4UpperZoom) {
        RATIO_Zoom_lo = 0.0;
    } else {
        RATIO_Zoom_lo = static_cast<double>(u4UpperZoom - u4RealZoom) /
          static_cast<double>(u4UpperZoom - u4LowerZoom);
    }

    RATIO_Zoom_up = 1.0 - RATIO_Zoom_lo;

    FOR_EE_ELEMENTS_INTPL(rSmoothEE, \
      rLowerLowerEE, rUpperLowerEE, \
      rLowerUpperEE, rUpperUpperEE, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_EE != 0) {
      FOR_EE_ELEMENTS_LOG(rSmoothEE, \
        rLowerLowerEE, rUpperLowerEE, \
        rLowerUpperEE, rUpperUpperEE, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_EE)
    }

    Smooth_EE_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerEE, \
      rLowerLowerEE, \
      rUpperUpperEE, \
      rLowerUpperEE, \
      rSmoothEE);
}

// interpolation core
#ifndef EE_USE_META_BUFFER
#define FOR_EE_ELEMENTS_3DINTPL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H3_DI_BLND_OFST, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H2_DI_BLND_OFST, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H1_DI_BLND_OFST, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_HX_ISO_BLND_RAT, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H3_DI_BLND_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H2_DI_BLND_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H1_DI_BLND_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_FLT_CORE_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H3_FLT_CORE_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H2_FLT_CORE_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H1_FLT_CORE_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H3_GN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H2_GN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H1_GN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y6, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y0, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y5, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_LINK_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_SLNK_GN_Y2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_SLNK_GN_Y1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_SLNK_GN_Y0, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_Y1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_X1, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_Y2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_X2, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_Y3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_X3, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_Y4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_X4, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_SL_DEC_Y, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_TH_MIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_TH_UND, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_TH_OVR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_DOT_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_DOT_REDUC_AMNT, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_OVRSH_CLIP_STR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_SMO_STR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_CLIP, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_MASTER_GN_POS, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_MASTER_GN_NEG, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_LB, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_UB, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_OFST_RESP, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_SL_RESP, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_OFST_CE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_SL_CE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CHR_MAXI, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CHR_MINI, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CHR_CNTST_LV, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MAXI, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MINI, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CNTST_LV, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_LMT_DIFF, 4) \
  DEC_3D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SLMOD_Y2, 4, 16) \
  DEC_3D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SLMOD_Y1, 4, 16) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SLMOD_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_LMT_L, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_LMT_U, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_YOFFSET_SEL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_YOFFSET, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_YCONST, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC_EDS_TH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC_EDS_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EDS_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LUMA_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LUMA_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LUMA_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_HUE_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_HUE_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_HUE_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_SAT_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_SAT_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_SAT_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_AI_GAIN_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_AI_GAIN_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_AI_GAIN_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CONF_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EDGE_THR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EDGE_SLOPE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EDGE_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LPF_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LPF_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EDS_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LUMA_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LUMA_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LUMA_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_HUE_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_HUE_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_HUE_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_SAT_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_SAT_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_SAT_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_AI_GAIN_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_AI_GAIN_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_AI_GAIN_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CONF_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EDGE_THR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EDGE_SLOPE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EDGE_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LPF_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LPF_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EDS_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LUMA_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LUMA_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LUMA_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_HUE_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_HUE_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_HUE_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_SAT_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_SAT_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_SAT_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_AI_GAIN_THL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_AI_GAIN_THH, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_AI_GAIN_SL, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CONF_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EDGE_THR, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EDGE_SLOPE, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EDGE_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LPF_EN, 5) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LPF_GAIN, 4) \
  DEC_3D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_AI_GAIN_PBC_LINK, 5) \

#else
#define FOR_EE_ELEMENTS_3DINTPL(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_1, EE_H3_DI_BLND_OFST, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_1, EE_H2_DI_BLND_OFST, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_1, EE_H1_DI_BLND_OFST, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_2, EE_HX_ISO_BLND_RAT, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_2, EE_H3_DI_BLND_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_2, EE_H2_DI_BLND_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_2, EE_H1_DI_BLND_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CORE_CTRL, EE_FLT_CORE_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CORE_CTRL, EE_H3_FLT_CORE_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CORE_CTRL, EE_H2_FLT_CORE_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CORE_CTRL, EE_H1_FLT_CORE_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_1, EE_H3_GN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_1, EE_H2_GN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_1, EE_H1_GN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_1, EE_LUMA_MOD_Y6, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y0, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y5, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_SLNK_CTRL, EE_GLUT_LINK_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y0, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_1, EE_GLUT_Y1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_1, EE_GLUT_X1, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_2, EE_GLUT_Y2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_2, EE_GLUT_X2, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_3, EE_GLUT_Y3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_3, EE_GLUT_X3, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_4, EE_GLUT_Y4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_4, EE_GLUT_X4, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_5, EE_GLUT_SL_DEC_Y, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_MIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_UND, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_OVR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ARTIFACT_CTRL, EE_DOT_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ARTIFACT_CTRL, EE_DOT_REDUC_AMNT, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ARTIFACT_CTRL, EE_OVRSH_CLIP_STR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ARTIFACT_CTRL, EE_RESP_SMO_STR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CLIP_CTRL, EE_RESP_CLIP, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_2, EE_MASTER_GN_POS, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_2, EE_MASTER_GN_NEG, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_1, EE_ST_LB, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_1, EE_ST_UB, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_2, EE_ST_OFST_RESP, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_2, EE_ST_SL_RESP, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_2, EE_ST_OFST_CE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_2, EE_ST_SL_CE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_CHR_MAXI, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_CHR_MINI, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_CHR_CNTST_LV, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_LUMA_MAXI, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_LUMA_MINI, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_LUMA_CNTST_LV, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_LUMA_LMT_DIFF, 4) \
  DEC_3D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y2, 4, 16) \
  DEC_3D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y1, 4, 16) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_1, EE_CBOOST_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_1, EE_CBOOST_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_L, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_U, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET_SEL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YCONST, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC_EDS_TH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC_EDS_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC1_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC1_EDS_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC1_LUMA_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_1, EE_PBC1_HUE_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_1, EE_PBC1_HUE_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_2, EE_PBC1_HUE_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_CONF_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_THR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_SLOPE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_0, EE_PBC2_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_0, EE_PBC2_EDS_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_0, EE_PBC2_LUMA_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_1, EE_PBC2_HUE_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_1, EE_PBC2_HUE_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_2, EE_PBC2_HUE_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_CONF_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_THR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_SLOPE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_0, EE_PBC3_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_0, EE_PBC3_EDS_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_0, EE_PBC3_LUMA_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_1, EE_PBC3_HUE_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_1, EE_PBC3_HUE_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_2, EE_PBC3_HUE_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THH, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_SL, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_CONF_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_THR, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_SLOPE, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_EN, 5) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_GAIN, 4) \
  DEC_3D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_AI_CTRL, EE_AI_GAIN_PBC_LINK, 5) \

#endif

// interpolation log
#ifndef EE_USE_META_BUFFER
#define FOR_EE_ELEMENTS_3DLOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o)\
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H3_DI_BLND_OFST) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H2_DI_BLND_OFST) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H1_DI_BLND_OFST) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_HX_ISO_BLND_RAT) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H3_DI_BLND_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H2_DI_BLND_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H1_DI_BLND_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_FLT_CORE_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H3_FLT_CORE_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H2_FLT_CORE_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H1_FLT_CORE_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H3_GN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H2_GN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_H1_GN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y6) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y5) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MOD_Y3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_LINK_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_SLNK_GN_Y2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_SLNK_GN_Y1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_SLNK_GN_Y0) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_Y1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_X1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_Y2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_X2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_Y3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_X3) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_Y4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_X4) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_SL_DEC_Y) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_TH_MIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_TH_UND) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_TH_OVR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_DOT_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_DOT_REDUC_AMNT) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_OVRSH_CLIP_STR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_SMO_STR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_CLIP_LUMA_UPB) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_CLIP_LUMA_LWB) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_RESP_CLIP) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_MASTER_GN_POS) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_MASTER_GN_NEG) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_LB) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_UB) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_OFST_RESP) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_SL_RESP) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_OFST_CE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_SL_CE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CHR_MAXI) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CHR_MINI) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CHR_CNTST_LV) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MAXI) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_MINI) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CNTST_LV) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_LMT_DIFF) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SLMOD_Y2) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SLMOD_Y1) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SLMOD_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_LMT_L) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_LMT_U) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_YOFFSET_SEL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_YOFFSET) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_YCONST) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC_EDS_TH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC_EDS_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EDS_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LUMA_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LUMA_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LUMA_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_HUE_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_HUE_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_HUE_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_SAT_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_SAT_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_SAT_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_AI_GAIN_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_AI_GAIN_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_AI_GAIN_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CONF_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EDGE_THR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EDGE_SLOPE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_EDGE_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LPF_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_LPF_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EDS_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LUMA_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LUMA_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LUMA_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_HUE_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_HUE_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_HUE_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_SAT_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_SAT_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_SAT_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_AI_GAIN_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_AI_GAIN_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_AI_GAIN_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CONF_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EDGE_THR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EDGE_SLOPE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_EDGE_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LPF_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_LPF_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EDS_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LUMA_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LUMA_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LUMA_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_HUE_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_HUE_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_HUE_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_SAT_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_SAT_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_SAT_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_AI_GAIN_THL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_AI_GAIN_THH) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_AI_GAIN_SL) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CONF_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EDGE_THR) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EDGE_SLOPE) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_EDGE_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LPF_EN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_LPF_GAIN) \
  DEC_3D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_AI_GAIN_PBC_LINK) \

#else
#define FOR_EE_ELEMENTS_3DLOG(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o)\
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_1, EE_H3_DI_BLND_OFST) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_1, EE_H2_DI_BLND_OFST) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_1, EE_H1_DI_BLND_OFST) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_2, EE_HX_ISO_BLND_RAT) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_2, EE_H3_DI_BLND_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_2, EE_H2_DI_BLND_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_BLND_CTRL_2, EE_H1_DI_BLND_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CORE_CTRL, EE_FLT_CORE_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CORE_CTRL, EE_H3_FLT_CORE_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CORE_CTRL, EE_H2_FLT_CORE_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CORE_CTRL, EE_H1_FLT_CORE_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_1, EE_H3_GN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_1, EE_H2_GN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_1, EE_H1_GN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_1, EE_LUMA_MOD_Y6) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_1, EE_LUMA_MOD_Y0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y5) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_CTRL_2, EE_LUMA_MOD_Y3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_SLNK_CTRL, EE_GLUT_LINK_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y0) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_1, EE_GLUT_Y1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_1, EE_GLUT_X1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_2, EE_GLUT_Y2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_2, EE_GLUT_X2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_3, EE_GLUT_Y3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_3, EE_GLUT_X3) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_4, EE_GLUT_Y4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_4, EE_GLUT_X4) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_5, EE_GLUT_SL_DEC_Y) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_MIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_UND) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GLUT_CTRL_6, EE_GLUT_TH_OVR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ARTIFACT_CTRL, EE_DOT_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ARTIFACT_CTRL, EE_DOT_REDUC_AMNT) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ARTIFACT_CTRL, EE_OVRSH_CLIP_STR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ARTIFACT_CTRL, EE_RESP_SMO_STR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_UPB) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_LWB) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CLIP_CTRL, EE_RESP_CLIP) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_2, EE_MASTER_GN_POS) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_GN_CTRL_2, EE_MASTER_GN_NEG) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_1, EE_ST_LB) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_1, EE_ST_UB) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_2, EE_ST_OFST_RESP) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_2, EE_ST_SL_RESP) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_2, EE_ST_OFST_CE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_ST_CTRL_2, EE_ST_SL_CE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_CHR_MAXI) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_CHR_MINI) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_CHR_CNTST_LV) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_LUMA_MAXI) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_LUMA_MINI) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_LUMA_CNTST_LV) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_CTRL, EE_LUMA_LMT_DIFF) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y2) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y1) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_1, EE_CBOOST_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_1, EE_CBOOST_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_L) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_U) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET_SEL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YCONST) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC_EDS_TH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC_EDS_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC1_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC1_EDS_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_0, EE_PBC1_LUMA_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_1, EE_PBC1_HUE_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_1, EE_PBC1_HUE_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_2, EE_PBC1_HUE_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_2, EE_PBC1_SAT_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_CONF_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_THR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_SLOPE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_0, EE_PBC2_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_0, EE_PBC2_EDS_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_0, EE_PBC2_LUMA_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_1, EE_PBC2_HUE_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_1, EE_PBC2_HUE_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_2, EE_PBC2_HUE_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_2, EE_PBC2_SAT_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_CONF_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_THR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_SLOPE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_0, EE_PBC3_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_0, EE_PBC3_EDS_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_0, EE_PBC3_LUMA_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_1, EE_PBC3_HUE_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_1, EE_PBC3_HUE_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_2, EE_PBC3_HUE_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_2, EE_PBC3_SAT_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THH) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_SL) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_CONF_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_THR) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_SLOPE) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_EN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_GAIN) \
  DEC_3D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, \
    EE_AI_CTRL, EE_AI_GAIN_PBC_LINK) \

#endif

template <class T>
MVOID Smooth_3DIntpl_EE(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4RealGain,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    MUINT32 u4UpperGain,
    MUINT32 u4LowerGain,
    isp_ee_Param const& rUpperLowerLowerEE,
    isp_ee_Param const& rLowerLowerLowerEE,
    isp_ee_Param const& rUpperUpperLowerEE,
    isp_ee_Param const& rLowerUpperLowerEE,
    isp_ee_Param const& rUpperLowerUpperEE,
    isp_ee_Param const& rLowerLowerUpperEE,
    isp_ee_Param const& rUpperUpperUpperEE,
    isp_ee_Param const& rLowerUpperUpperEE,
    T& rSmoothEE) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // EE settings for upper ISO, lower Zoom
    // EE settings for lower ISO, lower Zoom
    // EE settings for upper ISO, upper Zoom
    // EE settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_EE =
      mtk::isphal::GET_PROP("vendor.debug.smooth_ee.enable", 0);

    INTER_LOG_IF(DB_enable_EE,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_EE, \
        "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
        __FUNCTION__, \
        u4RealZoom, \
        u4UpperZoom, \
        u4LowerZoom);
    INTER_LOG_IF(DB_enable_EE, \
        "[%s()] u4RealGain: %d, u4UpperGain = %d, u4LowerGain = %d\n", \
        __FUNCTION__, \
        u4RealGain, \
        u4UpperGain, \
        u4LowerGain);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 0.0;
    double RATIO_Zoom_up = 0.0;
    double RATIO_Gain_lo = 0.0;
    double RATIO_Gain_up = 0.0;

    // protection for out-of-bound
    if (u4RealISO <= u4LowerISO) {
        RATIO_ISO_lo = 1.0;
    } else if (u4RealISO >= u4UpperISO) {
        RATIO_ISO_lo = 0.0;
    } else {
        RATIO_ISO_lo = static_cast<double>(u4UpperISO - u4RealISO) /
          static_cast<double>(u4UpperISO - u4LowerISO);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    if (u4RealZoom <= u4LowerZoom) {
        RATIO_Zoom_lo = 1.0;
    } else if (u4RealZoom >= u4UpperZoom) {
        RATIO_Zoom_lo = 0.0;
    } else {
        RATIO_Zoom_lo = static_cast<double>(u4UpperZoom - u4RealZoom) /
          static_cast<double>(u4UpperZoom - u4LowerZoom);
    }

    RATIO_Zoom_up = 1.0 - RATIO_Zoom_lo;

    if (u4RealGain <= u4LowerGain) {
        RATIO_Gain_lo = 1.0;
    } else if (u4RealGain >= u4UpperGain) {
        RATIO_Gain_lo = 0.0;
    } else {
        RATIO_Gain_lo = static_cast<double>(u4UpperGain - u4RealGain) /
          static_cast<double>(u4UpperGain - u4LowerGain);
    }

    RATIO_Gain_up = 1.0 - RATIO_Gain_lo;

    FOR_EE_ELEMENTS_3DINTPL(rSmoothEE, \
      rLowerLowerLowerEE, rUpperLowerLowerEE, \
      rLowerUpperLowerEE, rUpperUpperLowerEE, \
      rLowerLowerUpperEE, rUpperLowerUpperEE, \
      rLowerUpperUpperEE, rUpperUpperUpperEE, \
      RATIO_ISO_lo, RATIO_ISO_up, \
      RATIO_Zoom_lo, RATIO_Zoom_up, \
      RATIO_Gain_lo, RATIO_Gain_up)

    // log
    if (DB_enable_EE != 0) {
      FOR_EE_ELEMENTS_3DLOG(rSmoothEE, \
      rLowerLowerLowerEE, rUpperLowerLowerEE, \
      rLowerUpperLowerEE, rUpperUpperLowerEE, \
      rLowerLowerUpperEE, rUpperLowerUpperEE, \
      rLowerUpperUpperEE, rUpperUpperUpperEE, \
      RATIO_ISO_lo, RATIO_ISO_up, \
      RATIO_Zoom_lo, RATIO_Zoom_up, \
      RATIO_Gain_lo, RATIO_Gain_up)
    }

    Smooth_EE_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerLowerEE, \
      rLowerLowerLowerEE, \
      rUpperUpperLowerEE, \
      rLowerUpperLowerEE, \
      rSmoothEE);
}

// interpolation core
#ifndef FW_CSEE_USE_META_BUFFER
  #define FOR_FW_CSEE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_GLOBAL_GAIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS1, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS2, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS3, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS4, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS5, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS6, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS7, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS8, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS9, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS10, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS11, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS12, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS13, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS14, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS15, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS16, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV16, 0) \

#else
  #define FOR_FW_CSEE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_CSEE_CTL, FW_CSEE_EN, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_GLOBAL_GAIN, FW_CSEE_GLOBAL_GAIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS1, FW_CSEE_SEGM_CLASS1, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS1, FW_CSEE_SEGM_GAIN1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS1, FW_CSEE_SEGM_CV_THH1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS1, FW_CSEE_SEGM_CV_THL1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS2, FW_CSEE_SEGM_CLASS2, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS2, FW_CSEE_SEGM_GAIN2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS2, FW_CSEE_SEGM_CV_THH2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS2, FW_CSEE_SEGM_CV_THL2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS3, FW_CSEE_SEGM_CLASS3, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS3, FW_CSEE_SEGM_GAIN3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS3, FW_CSEE_SEGM_CV_THH3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS3, FW_CSEE_SEGM_CV_THL3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS4, FW_CSEE_SEGM_CLASS4, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS4, FW_CSEE_SEGM_GAIN4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS4, FW_CSEE_SEGM_CV_THH4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS4, FW_CSEE_SEGM_CV_THL4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS5, FW_CSEE_SEGM_CLASS5, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS5, FW_CSEE_SEGM_GAIN5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS5, FW_CSEE_SEGM_CV_THH5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS5, FW_CSEE_SEGM_CV_THL5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS6, FW_CSEE_SEGM_CLASS6, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS6, FW_CSEE_SEGM_GAIN6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS6, FW_CSEE_SEGM_CV_THH6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS6, FW_CSEE_SEGM_CV_THL6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS7, FW_CSEE_SEGM_CLASS7, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS7, FW_CSEE_SEGM_GAIN7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS7, FW_CSEE_SEGM_CV_THH7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS7, FW_CSEE_SEGM_CV_THL7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS8, FW_CSEE_SEGM_CLASS8, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS8, FW_CSEE_SEGM_GAIN8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS8, FW_CSEE_SEGM_CV_THH8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS8, FW_CSEE_SEGM_CV_THL8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS9, FW_CSEE_SEGM_CLASS9, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS9, FW_CSEE_SEGM_GAIN9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS9, FW_CSEE_SEGM_CV_THH9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS9, FW_CSEE_SEGM_CV_THL9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS10, FW_CSEE_SEGM_CLASS10, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS10, FW_CSEE_SEGM_GAIN10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS10, FW_CSEE_SEGM_CV_THH10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS10, FW_CSEE_SEGM_CV_THL10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS11, FW_CSEE_SEGM_CLASS11, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS11, FW_CSEE_SEGM_GAIN11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS11, FW_CSEE_SEGM_CV_THH11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS11, FW_CSEE_SEGM_CV_THL11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS12, FW_CSEE_SEGM_CLASS12, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS12, FW_CSEE_SEGM_GAIN12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS12, FW_CSEE_SEGM_CV_THH12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS12, FW_CSEE_SEGM_CV_THL12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS13, FW_CSEE_SEGM_CLASS13, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS13, FW_CSEE_SEGM_GAIN13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS13, FW_CSEE_SEGM_CV_THH13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS13, FW_CSEE_SEGM_CV_THL13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS14, FW_CSEE_SEGM_CLASS14, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS14, FW_CSEE_SEGM_GAIN14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS14, FW_CSEE_SEGM_CV_THH14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS14, FW_CSEE_SEGM_CV_THL14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS15, FW_CSEE_SEGM_CLASS15, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS15, FW_CSEE_SEGM_GAIN15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS15, FW_CSEE_SEGM_CV_THH15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS15, FW_CSEE_SEGM_CV_THL15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS16, FW_CSEE_SEGM_CLASS16, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS16, FW_CSEE_SEGM_GAIN16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS16, FW_CSEE_SEGM_CV_THH16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS16, FW_CSEE_SEGM_CV_THL16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG1, FW_CSEE_SEGM1_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG1, FW_CSEE_SEGM1_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG1, FW_CSEE_SEGM1_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG1, FW_CSEE_SEGM1_RSV4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG2, FW_CSEE_SEGM1_RSV5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG2, FW_CSEE_SEGM1_RSV6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG2, FW_CSEE_SEGM1_RSV7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG2, FW_CSEE_SEGM1_RSV8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG3, FW_CSEE_SEGM1_RSV9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG3, FW_CSEE_SEGM1_RSV10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG3, FW_CSEE_SEGM1_RSV11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG3, FW_CSEE_SEGM1_RSV12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG4, FW_CSEE_SEGM1_RSV13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG4, FW_CSEE_SEGM1_RSV14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG4, FW_CSEE_SEGM1_RSV15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG4, FW_CSEE_SEGM1_RSV16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG1, FW_CSEE_SEGM2_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG1, FW_CSEE_SEGM2_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG1, FW_CSEE_SEGM2_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG1, FW_CSEE_SEGM2_RSV4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG2, FW_CSEE_SEGM2_RSV5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG2, FW_CSEE_SEGM2_RSV6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG2, FW_CSEE_SEGM2_RSV7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG2, FW_CSEE_SEGM2_RSV8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG3, FW_CSEE_SEGM2_RSV9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG3, FW_CSEE_SEGM2_RSV10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG3, FW_CSEE_SEGM2_RSV11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG3, FW_CSEE_SEGM2_RSV12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSVG4, FW_CSEE_SEGM2_RSV13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSVG4, FW_CSEE_SEGM2_RSV14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSVG4, FW_CSEE_SEGM2_RSV15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSVG4, FW_CSEE_SEGM2_RSV16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV1, FW_CSEE_SEGM3_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV2, FW_CSEE_SEGM3_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV3, FW_CSEE_SEGM3_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV4, FW_CSEE_SEGM3_RSV4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV5, FW_CSEE_SEGM3_RSV5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV6, FW_CSEE_SEGM3_RSV6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV7, FW_CSEE_SEGM3_RSV7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV8, FW_CSEE_SEGM3_RSV8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV9, FW_CSEE_SEGM3_RSV9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV10, FW_CSEE_SEGM3_RSV10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV11, FW_CSEE_SEGM3_RSV11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV12, FW_CSEE_SEGM3_RSV12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV13, FW_CSEE_SEGM3_RSV13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV14, FW_CSEE_SEGM3_RSV14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV15, FW_CSEE_SEGM3_RSV15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV16, FW_CSEE_SEGM3_RSV16, 0) \

#endif

// interpolation log
#ifndef FW_CSEE_USE_META_BUFFER
  #define FOR_FW_CSEE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_GLOBAL_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CLASS16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_GAIN16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THH16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM_CV_THL16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM1_RSV16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM2_RSV16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_CSEE_SEGM3_RSV16) \

#else
  #define FOR_FW_CSEE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_CSEE_CTL, FW_CSEE_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_GLOBAL_GAIN, FW_CSEE_GLOBAL_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS1, FW_CSEE_SEGM_CLASS1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS1, FW_CSEE_SEGM_GAIN1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS1, FW_CSEE_SEGM_CV_THH1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS1, FW_CSEE_SEGM_CV_THL1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS2, FW_CSEE_SEGM_CLASS2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS2, FW_CSEE_SEGM_GAIN2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS2, FW_CSEE_SEGM_CV_THH2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS2, FW_CSEE_SEGM_CV_THL2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS3, FW_CSEE_SEGM_CLASS3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS3, FW_CSEE_SEGM_GAIN3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS3, FW_CSEE_SEGM_CV_THH3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS3, FW_CSEE_SEGM_CV_THL3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS4, FW_CSEE_SEGM_CLASS4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS4, FW_CSEE_SEGM_GAIN4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS4, FW_CSEE_SEGM_CV_THH4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS4, FW_CSEE_SEGM_CV_THL4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS5, FW_CSEE_SEGM_CLASS5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS5, FW_CSEE_SEGM_GAIN5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS5, FW_CSEE_SEGM_CV_THH5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS5, FW_CSEE_SEGM_CV_THL5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS6, FW_CSEE_SEGM_CLASS6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS6, FW_CSEE_SEGM_GAIN6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS6, FW_CSEE_SEGM_CV_THH6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS6, FW_CSEE_SEGM_CV_THL6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS7, FW_CSEE_SEGM_CLASS7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS7, FW_CSEE_SEGM_GAIN7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS7, FW_CSEE_SEGM_CV_THH7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS7, FW_CSEE_SEGM_CV_THL7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS8, FW_CSEE_SEGM_CLASS8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS8, FW_CSEE_SEGM_GAIN8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS8, FW_CSEE_SEGM_CV_THH8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS8, FW_CSEE_SEGM_CV_THL8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS9, FW_CSEE_SEGM_CLASS9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS9, FW_CSEE_SEGM_GAIN9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS9, FW_CSEE_SEGM_CV_THH9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS9, FW_CSEE_SEGM_CV_THL9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS10, FW_CSEE_SEGM_CLASS10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS10, FW_CSEE_SEGM_GAIN10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS10, FW_CSEE_SEGM_CV_THH10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS10, FW_CSEE_SEGM_CV_THL10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS11, FW_CSEE_SEGM_CLASS11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS11, FW_CSEE_SEGM_GAIN11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS11, FW_CSEE_SEGM_CV_THH11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS11, FW_CSEE_SEGM_CV_THL11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS12, FW_CSEE_SEGM_CLASS12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS12, FW_CSEE_SEGM_GAIN12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS12, FW_CSEE_SEGM_CV_THH12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS12, FW_CSEE_SEGM_CV_THL12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS13, FW_CSEE_SEGM_CLASS13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS13, FW_CSEE_SEGM_GAIN13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS13, FW_CSEE_SEGM_CV_THH13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS13, FW_CSEE_SEGM_CV_THL13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS14, FW_CSEE_SEGM_CLASS14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS14, FW_CSEE_SEGM_GAIN14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS14, FW_CSEE_SEGM_CV_THH14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS14, FW_CSEE_SEGM_CV_THL14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS15, FW_CSEE_SEGM_CLASS15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS15, FW_CSEE_SEGM_GAIN15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS15, FW_CSEE_SEGM_CV_THH15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS15, FW_CSEE_SEGM_CV_THL15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS16, FW_CSEE_SEGM_CLASS16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS16, FW_CSEE_SEGM_GAIN16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS16, FW_CSEE_SEGM_CV_THH16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM_CLASS16, FW_CSEE_SEGM_CV_THL16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG1, FW_CSEE_SEGM1_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG1, FW_CSEE_SEGM1_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG1, FW_CSEE_SEGM1_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG1, FW_CSEE_SEGM1_RSV4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG2, FW_CSEE_SEGM1_RSV5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG2, FW_CSEE_SEGM1_RSV6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG2, FW_CSEE_SEGM1_RSV7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG2, FW_CSEE_SEGM1_RSV8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG3, FW_CSEE_SEGM1_RSV9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG3, FW_CSEE_SEGM1_RSV10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG3, FW_CSEE_SEGM1_RSV11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG3, FW_CSEE_SEGM1_RSV12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG4, FW_CSEE_SEGM1_RSV13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG4, FW_CSEE_SEGM1_RSV14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG4, FW_CSEE_SEGM1_RSV15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM1_RSVG4, FW_CSEE_SEGM1_RSV16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG1, FW_CSEE_SEGM2_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG1, FW_CSEE_SEGM2_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG1, FW_CSEE_SEGM2_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG1, FW_CSEE_SEGM2_RSV4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG2, FW_CSEE_SEGM2_RSV5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG2, FW_CSEE_SEGM2_RSV6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG2, FW_CSEE_SEGM2_RSV7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG2, FW_CSEE_SEGM2_RSV8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG3, FW_CSEE_SEGM2_RSV9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG3, FW_CSEE_SEGM2_RSV10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG3, FW_CSEE_SEGM2_RSV11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM2_RSVG3, FW_CSEE_SEGM2_RSV12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSVG4, FW_CSEE_SEGM2_RSV13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSVG4, FW_CSEE_SEGM2_RSV14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSVG4, FW_CSEE_SEGM2_RSV15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSVG4, FW_CSEE_SEGM2_RSV16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV1, FW_CSEE_SEGM3_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV2, FW_CSEE_SEGM3_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV3, FW_CSEE_SEGM3_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV4, FW_CSEE_SEGM3_RSV4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV5, FW_CSEE_SEGM3_RSV5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV6, FW_CSEE_SEGM3_RSV6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV7, FW_CSEE_SEGM3_RSV7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV8, FW_CSEE_SEGM3_RSV8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV9, FW_CSEE_SEGM3_RSV9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV10, FW_CSEE_SEGM3_RSV10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV11, FW_CSEE_SEGM3_RSV11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV12, FW_CSEE_SEGM3_RSV12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV13, FW_CSEE_SEGM3_RSV13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV14, FW_CSEE_SEGM3_RSV14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV15, FW_CSEE_SEGM3_RSV15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_CSEE_SEGM3_RSV16, FW_CSEE_SEGM3_RSV16) \

#endif

template <class T>
MVOID Smooth_FW_CSEE(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwcsee_Param const& rUpperLowerFW_CSEE,
    isp_fwcsee_Param const& rLowerLowerFW_CSEE,
    isp_fwcsee_Param const& rUpperUpperFW_CSEE,
    isp_fwcsee_Param const& rLowerUpperFW_CSEE,
    T& rSmoothFW_CSEE) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_CSEE settings for upper ISO, lower Zoom
    // FW_CSEE settings for lower ISO, lower Zoom
    // FW_CSEE settings for upper ISO, upper Zoom
    // FW_CSEE settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_CSEE =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwcsee.enable", 0);

    INTER_LOG_IF(DB_enable_FW_CSEE,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 1.0;
    double RATIO_Zoom_up = 0.0;

    // protection for out-of-bound
    if (u4RealISO <= u4LowerISO) {
        RATIO_ISO_lo = 1.0;
    } else if (u4RealISO >= u4UpperISO) {
        RATIO_ISO_lo = 0.0;
    } else {
        RATIO_ISO_lo = static_cast<double>(u4UpperISO - u4RealISO) /
          static_cast<double>(u4UpperISO - u4LowerISO);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    FOR_FW_CSEE_ELEMENTS_INTPL(rSmoothFW_CSEE, \
      rLowerLowerFW_CSEE, rUpperLowerFW_CSEE, \
      rLowerUpperFW_CSEE, rUpperUpperFW_CSEE, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_CSEE != 0) {
      FOR_FW_CSEE_ELEMENTS_LOG(rSmoothFW_CSEE, \
        rLowerLowerFW_CSEE, rUpperLowerFW_CSEE, \
        rLowerUpperFW_CSEE, rUpperUpperFW_CSEE, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_CSEE)
    }
}

#ifndef EE_USE_META_BUFFER
template MVOID Smooth_EE_0<isp_ee_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_ee_Param const& rUpperLowerEE,
    isp_ee_Param const& rLowerLowerEE,
    isp_ee_Param const& rUpperUpperEE,
    isp_ee_Param const& rLowerUpperEE,
    isp_ee_Param& rSmoothEE);

template MVOID Smooth_EE<isp_ee_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_ee_Param const& rUpperLowerEE,
    isp_ee_Param const& rLowerLowerEE,
    isp_ee_Param const& rUpperUpperEE,
    isp_ee_Param const& rLowerUpperEE,
    isp_ee_Param& rSmoothEE);

template MVOID Smooth_3DIntpl_EE<isp_ee_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4RealGain,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    MUINT32 u4UpperGain,
    MUINT32 u4LowerGain,
    isp_ee_Param const& rUpperLowerLowerEE,
    isp_ee_Param const& rLowerLowerLowerEE,
    isp_ee_Param const& rUpperUpperLowerEE,
    isp_ee_Param const& rLowerUpperLowerEE,
    isp_ee_Param const& rUpperLowerUpperEE,
    isp_ee_Param const& rLowerLowerUpperEE,
    isp_ee_Param const& rUpperUpperUpperEE,
    isp_ee_Param const& rLowerUpperUpperEE,
    T& rSmoothEE);
#else
SMOOTH_EE_META_TEMPLATE
#endif

#ifndef FW_CSEE_USE_META_BUFFER
template MVOID Smooth_FW_CSEE<isp_fwcsee_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwcsee_Param const& rUpperLowerFW_CSEE,
    isp_fwcsee_Param const& rLowerLowerFW_CSEE,
    isp_fwcsee_Param const& rUpperUpperFW_CSEE,
    isp_fwcsee_Param const& rLowerUpperFW_CSEE,
    isp_fwcsee_Param& rSmoothFW_CSEE);
#else
SMOOTH_FW_CSEE_META_TEMPLATE
#endif
