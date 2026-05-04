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
MVOID Smooth_TNC_HFE_0(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfe_Param const& rUpperLowerTNC_HFE,
    isp_tnchfe_Param const& rLowerLowerTNC_HFE,
    isp_tnchfe_Param const& rUpperUpperTNC_HFE,
    isp_tnchfe_Param const& rLowerUpperTNC_HFE,
    T& rSmoothTNC_HFE) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // TNC_HFE settings for upper ISO, lower Zoom
    // TNC_HFE settings for lower ISO, lower Zoom
    // TNC_HFE settings for upper ISO, upper Zoom
    // TNC_HFE settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_TNC_HFE =
      mtk::isphal::GET_PROP("vendor.debug.smooth_tnchfe.enable", 0);

    INTER_LOG_IF(DB_enable_TNC_HFE, \
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);
    INTER_LOG_IF(DB_enable_TNC_HFE, \
                "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
                __FUNCTION__, \
                u4RealZoom, \
                u4UpperZoom, \
                u4LowerZoom);

    #if 0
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
    #endif

    // pre load value assignment
    #ifndef TNC_HFE_USE_META_BUFFER
MINT32 TNC_HFE_V_RNG1 =\
rSmoothTNC_HFE.TNC_HFE_V_RNG1;
MINT32 TNC_HFE_V_RNG2 =\
rSmoothTNC_HFE.TNC_HFE_V_RNG2;
MINT32 TNC_HFE_V_RNG3 =\
rSmoothTNC_HFE.TNC_HFE_V_RNG3;
MINT32 TNC_HFE_V_RNG4 =\
rSmoothTNC_HFE.TNC_HFE_V_RNG4;
MINT32 TNC_HFE_H_RNG1 =\
rSmoothTNC_HFE.TNC_HFE_H_RNG1;
MINT32 TNC_HFE_H_RNG2 =\
rSmoothTNC_HFE.TNC_HFE_H_RNG2;
MINT32 TNC_HFE_H_RNG3 =\
rSmoothTNC_HFE.TNC_HFE_H_RNG3;
MINT32 TNC_HFE_H_RNG4 =\
rSmoothTNC_HFE.TNC_HFE_H_RNG4;
MINT32 TNC_HFE_Y_CPX1 =\
rSmoothTNC_HFE.TNC_HFE_Y_CPX1;
MINT32 TNC_HFE_Y_CPX2 =\
rSmoothTNC_HFE.TNC_HFE_Y_CPX2;
MINT32 TNC_HFE_Y_CPX3 =\
rSmoothTNC_HFE.TNC_HFE_Y_CPX3;
MINT32 TNC_HFE_Y_CPY0 =\
rSmoothTNC_HFE.TNC_HFE_Y_CPY0;
MINT32 TNC_HFE_Y_CPY1 =\
rSmoothTNC_HFE.TNC_HFE_Y_CPY1;
MINT32 TNC_HFE_Y_CPY2 =\
rSmoothTNC_HFE.TNC_HFE_Y_CPY2;
MINT32 TNC_HFE_Y_CPY3 =\
rSmoothTNC_HFE.TNC_HFE_Y_CPY3;
MINT32 TNC_HFE_BLD_CPY0 =\
rSmoothTNC_HFE.TNC_HFE_BLD_CPY0;
MINT32 TNC_HFE_BLD_CPY1 =\
rSmoothTNC_HFE.TNC_HFE_BLD_CPY1;
MINT32 TNC_HFE_BLD_CPY2 =\
rSmoothTNC_HFE.TNC_HFE_BLD_CPY2;
MINT32 TNC_HFE_BLD_CPY3 =\
rSmoothTNC_HFE.TNC_HFE_BLD_CPY3;
#else
MINT32 TNC_HFE_V_RNG1 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_V_RNG_A, TNC_HFE_V_RNG1);
MINT32 TNC_HFE_V_RNG2 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_V_RNG_A, TNC_HFE_V_RNG2);
MINT32 TNC_HFE_V_RNG3 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_V_RNG_B, TNC_HFE_V_RNG3);
MINT32 TNC_HFE_V_RNG4 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_V_RNG_B, TNC_HFE_V_RNG4);
MINT32 TNC_HFE_H_RNG1 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_H_RNG_A, TNC_HFE_H_RNG1);
MINT32 TNC_HFE_H_RNG2 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_H_RNG_A, TNC_HFE_H_RNG2);
MINT32 TNC_HFE_H_RNG3 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_H_RNG_B, TNC_HFE_H_RNG3);
MINT32 TNC_HFE_H_RNG4 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_H_RNG_B, TNC_HFE_H_RNG4);
MINT32 TNC_HFE_Y_CPX1 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_CPX, TNC_HFE_Y_CPX1);
MINT32 TNC_HFE_Y_CPX2 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_CPX, TNC_HFE_Y_CPX2);
MINT32 TNC_HFE_Y_CPX3 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_CPX, TNC_HFE_Y_CPX3);
MINT32 TNC_HFE_Y_CPY0 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_CPY, TNC_HFE_Y_CPY0);
MINT32 TNC_HFE_Y_CPY1 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_CPY, TNC_HFE_Y_CPY1);
MINT32 TNC_HFE_Y_CPY2 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_CPY, TNC_HFE_Y_CPY2);
MINT32 TNC_HFE_Y_CPY3 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_CPY, TNC_HFE_Y_CPY3);
MINT32 TNC_HFE_BLD_CPY0 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY0);
MINT32 TNC_HFE_BLD_CPY1 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY1);
MINT32 TNC_HFE_BLD_CPY2 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY2);
MINT32 TNC_HFE_BLD_CPY3 =\
GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY3);
#endif

    // Slope Calculation
MINT32 TNC_HFE_Y_SP0 = 0;
MINT32 TNC_HFE_Y_SP1 = 0;
MINT32 TNC_HFE_Y_SP2 = 0;
MINT32 TNC_HFE_BLD_SP0 = 0;
MINT32 TNC_HFE_BLD_SP1 = 0;
MINT32 TNC_HFE_BLD_SP2 = 0;
{
double Y_S0 = (TNC_HFE_Y_CPX1 == 0) ? 0 : \
    32 * (TNC_HFE_Y_CPY1 - TNC_HFE_Y_CPY0) /
    (TNC_HFE_Y_CPX1 - 0);
double Y_S1 = (TNC_HFE_Y_CPX2 == TNC_HFE_Y_CPX1) ? 0 : \
    32 * (TNC_HFE_Y_CPY2 - TNC_HFE_Y_CPY1) /
    (TNC_HFE_Y_CPX2 - TNC_HFE_Y_CPX1);
double Y_S2 = (TNC_HFE_Y_CPX3 == TNC_HFE_Y_CPX2) ? 0 : \
    32 * (TNC_HFE_Y_CPY3 - TNC_HFE_Y_CPY2) /
    (TNC_HFE_Y_CPX3 - TNC_HFE_Y_CPX2);
double BLD_S0 = (TNC_HFE_Y_CPX1 == 0) ? 0 : \
    32 * (TNC_HFE_BLD_CPY1 - TNC_HFE_BLD_CPY0) /
    (TNC_HFE_Y_CPX1 - 0);
double BLD_S1 = (TNC_HFE_Y_CPX2 == TNC_HFE_Y_CPX1) ? 0 : \
    32 * (TNC_HFE_BLD_CPY2 - TNC_HFE_BLD_CPY1) /
    (TNC_HFE_Y_CPX2 - TNC_HFE_Y_CPX1);
double BLD_S2 = (TNC_HFE_Y_CPX3 == TNC_HFE_Y_CPX2) ? 0 : \
    32 * (TNC_HFE_BLD_CPY3 - TNC_HFE_BLD_CPY2) /
    (TNC_HFE_Y_CPX3 - TNC_HFE_Y_CPX2);

Y_S0 = (Y_S0 > 255) ? 255 : ((Y_S0 < 0) ? 0 : Y_S0);
Y_S1 = (Y_S1 > 255) ? 255 : ((Y_S1 < 0) ? 0 : Y_S1);
Y_S2 = (Y_S2 > 255) ? 255 : ((Y_S2 < 0) ? 0 : Y_S2);
BLD_S0 = (BLD_S0 > 16) ? 16 : ((BLD_S0 < 0) ? 0 : BLD_S0);
BLD_S1 = (BLD_S1 > 16) ? 16 : ((BLD_S1 < 0) ? 0 : BLD_S1);
BLD_S2 = (BLD_S2 > 16) ? 16 : ((BLD_S2 < 0) ? 0 : BLD_S2);

TNC_HFE_Y_SP0 = (MINT32)(Y_S0 + 0.5);
TNC_HFE_Y_SP1 = (MINT32)(Y_S1 + 0.5);
TNC_HFE_Y_SP2 = (MINT32)(Y_S2 + 0.5);
TNC_HFE_BLD_SP0 = (MINT32)(BLD_S0 + 0.5);
TNC_HFE_BLD_SP1 = (MINT32)(BLD_S1 + 0.5);
TNC_HFE_BLD_SP2 = (MINT32)(BLD_S2 + 0.5);
}
#ifndef TNC_HFE_USE_META_BUFFER
    rSmoothTNC_HFE.TNC_HFE_Y_SP0 =\
TNC_HFE_Y_SP0;
    rSmoothTNC_HFE.TNC_HFE_Y_SP1 =\
TNC_HFE_Y_SP1;
    rSmoothTNC_HFE.TNC_HFE_Y_SP2 =\
TNC_HFE_Y_SP2;
    rSmoothTNC_HFE.TNC_HFE_BLD_SP0 =\
TNC_HFE_BLD_SP0;
    rSmoothTNC_HFE.TNC_HFE_BLD_SP1 =\
TNC_HFE_BLD_SP1;
    rSmoothTNC_HFE.TNC_HFE_BLD_SP2 =\
TNC_HFE_BLD_SP2;
#else
    GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_SP, TNC_HFE_Y_SP0) =\
TNC_HFE_Y_SP0;
    GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_SP, TNC_HFE_Y_SP1) =\
TNC_HFE_Y_SP1;
    GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_Y_SP, TNC_HFE_Y_SP2) =\
TNC_HFE_Y_SP2;
    GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_BLD_SP, TNC_HFE_BLD_SP0) =\
TNC_HFE_BLD_SP0;
    GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_BLD_SP, TNC_HFE_BLD_SP1) =\
TNC_HFE_BLD_SP1;
    GET_PARAM_FROM_META(rSmoothTNC_HFE, TNC_HFE_BLD_SP, TNC_HFE_BLD_SP2) =\
TNC_HFE_BLD_SP2;
#endif

    // logging
        INTER_LOG_IF(DB_enable_TNC_HFE, \
"[L,S,U]TNC_HFE_Y_SP0 = %d, %d, %d", \
rLowerLowerTNC_HFE.TNC_HFE_Y_SP0, \
TNC_HFE_Y_SP0, \
rUpperLowerTNC_HFE.TNC_HFE_Y_SP0);
    INTER_LOG_IF(DB_enable_TNC_HFE, \
"[L,S,U]TNC_HFE_Y_SP1 = %d, %d, %d", \
rLowerLowerTNC_HFE.TNC_HFE_Y_SP1, \
TNC_HFE_Y_SP1, \
rUpperLowerTNC_HFE.TNC_HFE_Y_SP1);
    INTER_LOG_IF(DB_enable_TNC_HFE, \
"[L,S,U]TNC_HFE_Y_SP2 = %d, %d, %d", \
rLowerLowerTNC_HFE.TNC_HFE_Y_SP2, \
TNC_HFE_Y_SP2, \
rUpperLowerTNC_HFE.TNC_HFE_Y_SP2);
    INTER_LOG_IF(DB_enable_TNC_HFE, \
"[L,S,U]TNC_HFE_BLD_SP0 = %d, %d, %d", \
rLowerLowerTNC_HFE.TNC_HFE_BLD_SP0, \
TNC_HFE_BLD_SP0, \
rUpperLowerTNC_HFE.TNC_HFE_BLD_SP0);
    INTER_LOG_IF(DB_enable_TNC_HFE, \
"[L,S,U]TNC_HFE_BLD_SP1 = %d, %d, %d", \
rLowerLowerTNC_HFE.TNC_HFE_BLD_SP1, \
TNC_HFE_BLD_SP1, \
rUpperLowerTNC_HFE.TNC_HFE_BLD_SP1);
    INTER_LOG_IF(DB_enable_TNC_HFE, \
"[L,S,U]TNC_HFE_BLD_SP2 = %d, %d, %d", \
rLowerLowerTNC_HFE.TNC_HFE_BLD_SP2, \
TNC_HFE_BLD_SP2, \
rUpperLowerTNC_HFE.TNC_HFE_BLD_SP2);
}

// interpolation core
#ifndef TNC_HFE_USE_META_BUFFER
  #define FOR_TNC_HFE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_V_RNG1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_V_RNG2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_V_RNG3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_V_RNG4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_H_RNG1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_H_RNG2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_H_RNG3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_H_RNG4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_SP3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_CPY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_SP3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFE_VERT_SIGMA, 4) \

#else
  #define FOR_TNC_HFE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_V_RNG_A, TNC_HFE_V_RNG1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_V_RNG_A, TNC_HFE_V_RNG2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_V_RNG_B, TNC_HFE_V_RNG3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_V_RNG_B, TNC_HFE_V_RNG4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_H_RNG_A, TNC_HFE_H_RNG1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_H_RNG_A, TNC_HFE_H_RNG2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_H_RNG_B, TNC_HFE_H_RNG3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_H_RNG_B, TNC_HFE_H_RNG4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPX, TNC_HFE_Y_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPX, TNC_HFE_Y_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPX, TNC_HFE_Y_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPY, TNC_HFE_Y_CPY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPY, TNC_HFE_Y_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPY, TNC_HFE_Y_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPY, TNC_HFE_Y_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_SP, TNC_HFE_Y_SP3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_SP, TNC_HFE_BLD_SP3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_PARA, TNC_HFE_VERT_SIGMA, 4) \

#endif

// interpolation log
#ifndef TNC_HFE_USE_META_BUFFER
  #define FOR_TNC_HFE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_V_RNG1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_V_RNG2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_V_RNG3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_V_RNG4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_H_RNG1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_H_RNG2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_H_RNG3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_H_RNG4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_Y_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_BLD_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFE_VERT_SIGMA) \

#else
  #define FOR_TNC_HFE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_V_RNG_A, TNC_HFE_V_RNG1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_V_RNG_A, TNC_HFE_V_RNG2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_V_RNG_B, TNC_HFE_V_RNG3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_V_RNG_B, TNC_HFE_V_RNG4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_H_RNG_A, TNC_HFE_H_RNG1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_H_RNG_A, TNC_HFE_H_RNG2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_H_RNG_B, TNC_HFE_H_RNG3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_H_RNG_B, TNC_HFE_H_RNG4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPX, TNC_HFE_Y_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPX, TNC_HFE_Y_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPX, TNC_HFE_Y_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPY, TNC_HFE_Y_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPY, TNC_HFE_Y_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPY, TNC_HFE_Y_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_CPY, TNC_HFE_Y_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_Y_SP, TNC_HFE_Y_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_CPY, TNC_HFE_BLD_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_BLD_SP, TNC_HFE_BLD_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFE_PARA, TNC_HFE_VERT_SIGMA) \

#endif

template <class T>
MVOID Smooth_TNC_HFE(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfe_Param const& rUpperLowerTNC_HFE,
    isp_tnchfe_Param const& rLowerLowerTNC_HFE,
    isp_tnchfe_Param const& rUpperUpperTNC_HFE,
    isp_tnchfe_Param const& rLowerUpperTNC_HFE,
    T& rSmoothTNC_HFE) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // TNC_HFE settings for upper ISO, lower Zoom
    // TNC_HFE settings for lower ISO, lower Zoom
    // TNC_HFE settings for upper ISO, upper Zoom
    // TNC_HFE settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_TNC_HFE =
      mtk::isphal::GET_PROP("vendor.debug.smooth_tnchfe.enable", 0);

    INTER_LOG_IF(DB_enable_TNC_HFE,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_TNC_HFE, \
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

    FOR_TNC_HFE_ELEMENTS_INTPL(rSmoothTNC_HFE, \
      rLowerLowerTNC_HFE, rUpperLowerTNC_HFE, \
      rLowerUpperTNC_HFE, rUpperUpperTNC_HFE, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_TNC_HFE != 0) {
      FOR_TNC_HFE_ELEMENTS_LOG(rSmoothTNC_HFE, \
        rLowerLowerTNC_HFE, rUpperLowerTNC_HFE, \
        rLowerUpperTNC_HFE, rUpperUpperTNC_HFE, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_TNC_HFE)
    }

    Smooth_TNC_HFE_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerTNC_HFE, \
      rLowerLowerTNC_HFE, \
      rUpperUpperTNC_HFE, \
      rLowerUpperTNC_HFE, \
      rSmoothTNC_HFE);
}
template <class T>
MVOID Smooth_TNC_HFR_0(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfr_Param const& rUpperLowerTNC_HFR,
    isp_tnchfr_Param const& rLowerLowerTNC_HFR,
    isp_tnchfr_Param const& rUpperUpperTNC_HFR,
    isp_tnchfr_Param const& rLowerUpperTNC_HFR,
    T& rSmoothTNC_HFR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // TNC_HFR settings for upper ISO, lower Zoom
    // TNC_HFR settings for lower ISO, lower Zoom
    // TNC_HFR settings for upper ISO, upper Zoom
    // TNC_HFR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_TNC_HFR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_tnchfr.enable", 0);

    INTER_LOG_IF(DB_enable_TNC_HFR, \
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);
    INTER_LOG_IF(DB_enable_TNC_HFR, \
                "[%s()] u4RealZoom: %d, u4UpperZoom = %d, u4LowerZoom = %d\n", \
                __FUNCTION__, \
                u4RealZoom, \
                u4UpperZoom, \
                u4LowerZoom);

    #if 0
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
    #endif

    // pre load value assignment
#ifndef TNC_HFR_USE_META_BUFFER
MINT32 TNC_HFR_A_POS =\
rSmoothTNC_HFR.TNC_HFR_A_POS;
MINT32 TNC_HFR_B_POS =\
rSmoothTNC_HFR.TNC_HFR_B_POS;
#else
MINT32 TNC_HFR_A_POS =\
GET_PARAM_FROM_META(rSmoothTNC_HFR, TNC_HFR_PARA, TNC_HFR_A_POS);
MINT32 TNC_HFR_B_POS =\
GET_PARAM_FROM_META(rSmoothTNC_HFR, TNC_HFR_PARA, TNC_HFR_B_POS);
#endif

    // Slope Calculation
MINT32 TNC_HFR_A_NEG = 0;
{
TNC_HFR_A_NEG = TNC_HFR_A_POS;
}
#ifndef TNC_HFR_USE_META_BUFFER
    rSmoothTNC_HFR.TNC_HFR_A_NEG =\
TNC_HFR_A_NEG;
#else
    GET_PARAM_FROM_META(rSmoothTNC_HFR, TNC_HFR_PARA, TNC_HFR_A_NEG) =\
TNC_HFR_A_NEG;
#endif

MINT32 TNC_HFR_B_NEG = 0;
{
TNC_HFR_B_NEG = TNC_HFR_B_POS;
}
#ifndef TNC_HFR_USE_META_BUFFER
    rSmoothTNC_HFR.TNC_HFR_B_NEG =\
TNC_HFR_B_NEG;
#else
    GET_PARAM_FROM_META(rSmoothTNC_HFR, TNC_HFR_PARA, TNC_HFR_B_NEG) =\
TNC_HFR_B_NEG;
#endif

    // logging
        INTER_LOG_IF(DB_enable_TNC_HFR, \
"[L,S,U]TNC_HFR_A_NEG = %d, %d, %d", \
rLowerLowerTNC_HFR.TNC_HFR_A_NEG, \
TNC_HFR_A_NEG, \
rUpperLowerTNC_HFR.TNC_HFR_A_NEG);
    INTER_LOG_IF(DB_enable_TNC_HFR, \
"[L,S,U]TNC_HFR_B_NEG = %d, %d, %d", \
rLowerLowerTNC_HFR.TNC_HFR_B_NEG, \
TNC_HFR_B_NEG, \
rUpperLowerTNC_HFR.TNC_HFR_B_NEG);
}

// interpolation core
#ifndef TNC_HFR_USE_META_BUFFER
  #define FOR_TNC_HFR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFR_A_POS, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TNC_HFR_B_POS, 4) \

#else
  #define FOR_TNC_HFR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFR_PARA, TNC_HFR_A_POS, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFR_PARA, TNC_HFR_B_POS, 4) \

#endif

// interpolation log
#ifndef TNC_HFR_USE_META_BUFFER
  #define FOR_TNC_HFR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFR_A_POS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TNC_HFR_B_POS) \

#else
  #define FOR_TNC_HFR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFR_PARA, TNC_HFR_A_POS) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TNC_HFR_PARA, TNC_HFR_B_POS) \

#endif

template <class T>
MVOID Smooth_TNC_HFR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfr_Param const& rUpperLowerTNC_HFR,
    isp_tnchfr_Param const& rLowerLowerTNC_HFR,
    isp_tnchfr_Param const& rUpperUpperTNC_HFR,
    isp_tnchfr_Param const& rLowerUpperTNC_HFR,
    T& rSmoothTNC_HFR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // TNC_HFR settings for upper ISO, lower Zoom
    // TNC_HFR settings for lower ISO, lower Zoom
    // TNC_HFR settings for upper ISO, upper Zoom
    // TNC_HFR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_TNC_HFR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_tnchfr.enable", 0);

    INTER_LOG_IF(DB_enable_TNC_HFR,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_TNC_HFR, \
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

    FOR_TNC_HFR_ELEMENTS_INTPL(rSmoothTNC_HFR, \
      rLowerLowerTNC_HFR, rUpperLowerTNC_HFR, \
      rLowerUpperTNC_HFR, rUpperUpperTNC_HFR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_TNC_HFR != 0) {
      FOR_TNC_HFR_ELEMENTS_LOG(rSmoothTNC_HFR, \
        rLowerLowerTNC_HFR, rUpperLowerTNC_HFR, \
        rLowerUpperTNC_HFR, rUpperUpperTNC_HFR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_TNC_HFR)
    }

    Smooth_TNC_HFR_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerTNC_HFR, \
      rLowerLowerTNC_HFR, \
      rUpperUpperTNC_HFR, \
      rLowerUpperTNC_HFR, \
      rSmoothTNC_HFR);
}

#ifndef TNC_HFE_USE_META_BUFFER
template MVOID Smooth_TNC_HFE_0<isp_tnchfe_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfe_Param const& rUpperLowerTNC_HFE,
    isp_tnchfe_Param const& rLowerLowerTNC_HFE,
    isp_tnchfe_Param const& rUpperUpperTNC_HFE,
    isp_tnchfe_Param const& rLowerUpperTNC_HFE,
    isp_tnchfe_Param& rSmoothTNC_HFE);

template MVOID Smooth_TNC_HFE<isp_tnchfe_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfe_Param const& rUpperLowerTNC_HFE,
    isp_tnchfe_Param const& rLowerLowerTNC_HFE,
    isp_tnchfe_Param const& rUpperUpperTNC_HFE,
    isp_tnchfe_Param const& rLowerUpperTNC_HFE,
    isp_tnchfe_Param& rSmoothTNC_HFE);
#else
SMOOTH_TNC_HFE_META_TEMPLATE
#endif

#ifndef TNC_HFR_USE_META_BUFFER
template MVOID Smooth_TNC_HFR_0<isp_tnchfr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfr_Param const& rUpperLowerTNC_HFR,
    isp_tnchfr_Param const& rLowerLowerTNC_HFR,
    isp_tnchfr_Param const& rUpperUpperTNC_HFR,
    isp_tnchfr_Param const& rLowerUpperTNC_HFR,
    isp_tnchfr_Param& rSmoothTNC_HFR);

template MVOID Smooth_TNC_HFR<isp_tnchfr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tnchfr_Param const& rUpperLowerTNC_HFR,
    isp_tnchfr_Param const& rLowerLowerTNC_HFR,
    isp_tnchfr_Param const& rUpperUpperTNC_HFR,
    isp_tnchfr_Param const& rLowerUpperTNC_HFR,
    isp_tnchfr_Param& rSmoothTNC_HFR);
#else
SMOOTH_TNC_HFR_META_TEMPLATE
#endif
