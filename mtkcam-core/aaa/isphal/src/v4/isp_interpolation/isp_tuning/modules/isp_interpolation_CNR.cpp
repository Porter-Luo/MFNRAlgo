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
MVOID Smooth_CNR_ABF_0(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_cnrabf_Param const& rUpperLowerCNR_ABF,
    isp_cnrabf_Param const& rLowerLowerCNR_ABF,
    isp_cnrabf_Param const& rUpperUpperCNR_ABF,
    isp_cnrabf_Param const& rLowerUpperCNR_ABF,
    T& rSmoothCNR_ABF) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // CNR_ABF settings for upper ISO, lower Zoom
    // CNR_ABF settings for lower ISO, lower Zoom
    // CNR_ABF settings for upper ISO, upper Zoom
    // CNR_ABF settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_CNR_ABF =
      mtk::isphal::GET_PROP("vendor.debug.smooth_cnrabf.enable", 0);

    INTER_LOG_IF(DB_enable_CNR_ABF, \
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);
    INTER_LOG_IF(DB_enable_CNR_ABF, \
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
    #ifndef CNR_ABF_USE_META_BUFFER
MINT32 CNR_ABF_Y3 =\
rSmoothCNR_ABF.CNR_ABF_Y3;
MINT32 CNR_ABF_Y2 =\
rSmoothCNR_ABF.CNR_ABF_Y2;
MINT32 CNR_ABF_Y1 =\
rSmoothCNR_ABF.CNR_ABF_Y1;
MINT32 CNR_ABF_Y0 =\
rSmoothCNR_ABF.CNR_ABF_Y0;
MINT32 CNR_ABF_CX3 =\
rSmoothCNR_ABF.CNR_ABF_CX3;
MINT32 CNR_ABF_CX2 =\
rSmoothCNR_ABF.CNR_ABF_CX2;
MINT32 CNR_ABF_CX1 =\
rSmoothCNR_ABF.CNR_ABF_CX1;
MINT32 CNR_ABF_CX0 =\
rSmoothCNR_ABF.CNR_ABF_CX0;
MINT32 CNR_ABF_CY3 =\
rSmoothCNR_ABF.CNR_ABF_CY3;
MINT32 CNR_ABF_CY2 =\
rSmoothCNR_ABF.CNR_ABF_CY2;
MINT32 CNR_ABF_CY1 =\
rSmoothCNR_ABF.CNR_ABF_CY1;
MINT32 CNR_ABF_CY0 =\
rSmoothCNR_ABF.CNR_ABF_CY0;
#else
MINT32 CNR_ABF_Y3 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_YLUT, CNR_ABF_Y3);
MINT32 CNR_ABF_Y2 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_YLUT, CNR_ABF_Y2);
MINT32 CNR_ABF_Y1 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_YLUT, CNR_ABF_Y1);
MINT32 CNR_ABF_Y0 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_YLUT, CNR_ABF_Y0);
MINT32 CNR_ABF_CX3 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CXLUT, CNR_ABF_CX3);
MINT32 CNR_ABF_CX2 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CXLUT, CNR_ABF_CX2);
MINT32 CNR_ABF_CX1 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CXLUT, CNR_ABF_CX1);
MINT32 CNR_ABF_CX0 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CXLUT, CNR_ABF_CX0);
MINT32 CNR_ABF_CY3 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CYLUT, CNR_ABF_CY3);
MINT32 CNR_ABF_CY2 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CYLUT, CNR_ABF_CY2);
MINT32 CNR_ABF_CY1 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CYLUT, CNR_ABF_CY1);
MINT32 CNR_ABF_CY0 =\
GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CYLUT, CNR_ABF_CY0);
#endif

    // Slope Calculation
MINT32 CNR_ABF_Y_SP1 = 0;
{
MINT32 x0 = CNR_ABF_Y2;
MINT32 x1 = CNR_ABF_Y3;

if (x1 <= x0) {
    x0 = (x1 == 0)? 0: (x1-1);
    CNR_ABF_Y2 = x0;
}

CNR_ABF_Y_SP1 = (x1 == x0)? 0: (-511/(x1-x0));
}
    CNR_ABF_Y_SP1 =\
InterConvert2Pos(CNR_ABF_Y_SP1, 1024);
#ifndef CNR_ABF_USE_META_BUFFER
    rSmoothCNR_ABF.CNR_ABF_Y_SP1 =\
CNR_ABF_Y_SP1;
#else
    GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_YSP, CNR_ABF_Y_SP1) =\
CNR_ABF_Y_SP1;
#endif

MINT32 CNR_ABF_Y_SP0 = 0;
{
MINT32 x0 = CNR_ABF_Y0;
MINT32 x1 = CNR_ABF_Y1;

if (x1 <= x0) {
    x0 = (x1 == 0)? 0: (x1-1);
    CNR_ABF_Y0 = x0;
}

CNR_ABF_Y_SP0 = (x1 == x0)? 0 : (511/(x1-x0));
}
    CNR_ABF_Y_SP0 =\
InterConvert2Pos(CNR_ABF_Y_SP0, 1024);
#ifndef CNR_ABF_USE_META_BUFFER
    rSmoothCNR_ABF.CNR_ABF_Y_SP0 =\
CNR_ABF_Y_SP0;
#else
    GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_YSP, CNR_ABF_Y_SP0) =\
CNR_ABF_Y_SP0;
#endif

MINT32 CNR_ABF_CX_SP1 = 0;
{
MINT32 x0 = CNR_ABF_CX2;
MINT32 x1 = CNR_ABF_CX3;

if (x1 <= x0) {
    x0 = (x1 == 0)? 0: (x1-1);
    CNR_ABF_CX2 = x0;
}

CNR_ABF_CX_SP1 = (x1 == x0)? 0: (-511/(x1-x0));
}
    CNR_ABF_CX_SP1 =\
InterConvert2Pos(CNR_ABF_CX_SP1, 1024);
#ifndef CNR_ABF_USE_META_BUFFER
    rSmoothCNR_ABF.CNR_ABF_CX_SP1 =\
CNR_ABF_CX_SP1;
#else
    GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CXSP, CNR_ABF_CX_SP1) =\
CNR_ABF_CX_SP1;
#endif

MINT32 CNR_ABF_CX_SP0 = 0;
{
MINT32 x0 = CNR_ABF_CX0;
MINT32 x1 = CNR_ABF_CX1;

if (x1 <= x0) {
    x0 = (x1 == 0)? 0: (x1-1);
    CNR_ABF_CX0 = x0;
}
CNR_ABF_CX_SP0 = (x1 == x0)? 0: (511/(x1-x0));
}
    CNR_ABF_CX_SP0 =\
InterConvert2Pos(CNR_ABF_CX_SP0, 1024);
#ifndef CNR_ABF_USE_META_BUFFER
    rSmoothCNR_ABF.CNR_ABF_CX_SP0 =\
CNR_ABF_CX_SP0;
#else
    GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CXSP, CNR_ABF_CX_SP0) =\
CNR_ABF_CX_SP0;
#endif

MINT32 CNR_ABF_CY_SP1 = 0;
{
MINT32 x0 = CNR_ABF_CY2;
MINT32 x1 = CNR_ABF_CY3;

if (x1 <= x0) {
    x0 = (x1 == 0)? 0: (x1-1);
    CNR_ABF_CY2 = x0;
}
CNR_ABF_CY_SP1 = (x1 == x0)? 0: (-511/(x1-x0));
}
    CNR_ABF_CY_SP1 =\
InterConvert2Pos(CNR_ABF_CY_SP1, 1024);
#ifndef CNR_ABF_USE_META_BUFFER
    rSmoothCNR_ABF.CNR_ABF_CY_SP1 =\
CNR_ABF_CY_SP1;
#else
    GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CYSP, CNR_ABF_CY_SP1) =\
CNR_ABF_CY_SP1;
#endif

MINT32 CNR_ABF_CY_SP0 = 0;
{
MINT32 x0 = CNR_ABF_CY0;
MINT32 x1 = CNR_ABF_CY1;

if (x1 <= x0) {
    x0 = (x1 == 0)? 0: (x1-1);
    CNR_ABF_CY0 = x0;
}

CNR_ABF_CY_SP0 = (x1 == x0)? 0:(511/(x1-x0));
}
    CNR_ABF_CY_SP0 =\
InterConvert2Pos(CNR_ABF_CY_SP0, 1024);
#ifndef CNR_ABF_USE_META_BUFFER
    rSmoothCNR_ABF.CNR_ABF_CY_SP0 =\
CNR_ABF_CY_SP0;
#else
    GET_PARAM_FROM_META(rSmoothCNR_ABF, CNR_ABF_CYSP, CNR_ABF_CY_SP0) =\
CNR_ABF_CY_SP0;
#endif

    // logging
        INTER_LOG_IF(DB_enable_CNR_ABF, \
"[L,S,U]CNR_ABF_Y_SP1 = %d, %d, %d", \
rLowerLowerCNR_ABF.CNR_ABF_Y_SP1, \
CNR_ABF_Y_SP1, \
rUpperLowerCNR_ABF.CNR_ABF_Y_SP1);
    INTER_LOG_IF(DB_enable_CNR_ABF, \
"[L,S,U]CNR_ABF_Y_SP0 = %d, %d, %d", \
rLowerLowerCNR_ABF.CNR_ABF_Y_SP0, \
CNR_ABF_Y_SP0, \
rUpperLowerCNR_ABF.CNR_ABF_Y_SP0);
    INTER_LOG_IF(DB_enable_CNR_ABF, \
"[L,S,U]CNR_ABF_CX_SP1 = %d, %d, %d", \
rLowerLowerCNR_ABF.CNR_ABF_CX_SP1, \
CNR_ABF_CX_SP1, \
rUpperLowerCNR_ABF.CNR_ABF_CX_SP1);
    INTER_LOG_IF(DB_enable_CNR_ABF, \
"[L,S,U]CNR_ABF_CX_SP0 = %d, %d, %d", \
rLowerLowerCNR_ABF.CNR_ABF_CX_SP0, \
CNR_ABF_CX_SP0, \
rUpperLowerCNR_ABF.CNR_ABF_CX_SP0);
    INTER_LOG_IF(DB_enable_CNR_ABF, \
"[L,S,U]CNR_ABF_CY_SP1 = %d, %d, %d", \
rLowerLowerCNR_ABF.CNR_ABF_CY_SP1, \
CNR_ABF_CY_SP1, \
rUpperLowerCNR_ABF.CNR_ABF_CY_SP1);
    INTER_LOG_IF(DB_enable_CNR_ABF, \
"[L,S,U]CNR_ABF_CY_SP0 = %d, %d, %d", \
rLowerLowerCNR_ABF.CNR_ABF_CY_SP0, \
CNR_ABF_CY_SP0, \
rUpperLowerCNR_ABF.CNR_ABF_CY_SP0);
}

// interpolation core
#ifndef CNR_ABF_USE_META_BUFFER
  #define FOR_CNR_ABF_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_NSR_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_BIL_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_NSR_R1_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_NSR_R2_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_BF_U_OFST, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_R2, 4, 512) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_R1, 4, 512) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CX0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_STHRE_B, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_STHRE_G, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_ABF_STHRE_R, 4) \

#else
  #define FOR_CNR_ABF_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON1, CNR_ABF_NSR_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON1, CNR_ABF_BIL_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON1, CNR_ABF_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON2, CNR_ABF_NSR_R1_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON2, CNR_ABF_NSR_R2_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON2, CNR_ABF_BF_U_OFST, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_RCON, CNR_ABF_R2, 4, 512) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_RCON, CNR_ABF_R1, 4, 512) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_YLUT, CNR_ABF_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_YLUT, CNR_ABF_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_YLUT, CNR_ABF_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_YLUT, CNR_ABF_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CXLUT, CNR_ABF_CX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CXLUT, CNR_ABF_CX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CXLUT, CNR_ABF_CX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CXLUT, CNR_ABF_CX0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CYLUT, CNR_ABF_CY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CYLUT, CNR_ABF_CY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CYLUT, CNR_ABF_CY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CYLUT, CNR_ABF_CY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CLP, CNR_ABF_STHRE_B, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CLP, CNR_ABF_STHRE_G, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CLP, CNR_ABF_STHRE_R, 4) \

#endif

// interpolation log
#ifndef CNR_ABF_USE_META_BUFFER
  #define FOR_CNR_ABF_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_NSR_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_BIL_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_NSR_R1_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_NSR_R2_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_BF_U_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_R2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_R1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CX0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_CY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_STHRE_B) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_STHRE_G) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_ABF_STHRE_R) \

#else
  #define FOR_CNR_ABF_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON1, CNR_ABF_NSR_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON1, CNR_ABF_BIL_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON1, CNR_ABF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON2, CNR_ABF_NSR_R1_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON2, CNR_ABF_NSR_R2_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CON2, CNR_ABF_BF_U_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_RCON, CNR_ABF_R2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_RCON, CNR_ABF_R1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_YLUT, CNR_ABF_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_YLUT, CNR_ABF_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_YLUT, CNR_ABF_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_YLUT, CNR_ABF_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CXLUT, CNR_ABF_CX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CXLUT, CNR_ABF_CX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CXLUT, CNR_ABF_CX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CXLUT, CNR_ABF_CX0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CYLUT, CNR_ABF_CY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CYLUT, CNR_ABF_CY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CYLUT, CNR_ABF_CY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CYLUT, CNR_ABF_CY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CLP, CNR_ABF_STHRE_B) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CLP, CNR_ABF_STHRE_G) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_ABF_CLP, CNR_ABF_STHRE_R) \

#endif

template <class T>
MVOID Smooth_CNR_ABF(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_cnrabf_Param const& rUpperLowerCNR_ABF,
    isp_cnrabf_Param const& rLowerLowerCNR_ABF,
    isp_cnrabf_Param const& rUpperUpperCNR_ABF,
    isp_cnrabf_Param const& rLowerUpperCNR_ABF,
    T& rSmoothCNR_ABF) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // CNR_ABF settings for upper ISO, lower Zoom
    // CNR_ABF settings for lower ISO, lower Zoom
    // CNR_ABF settings for upper ISO, upper Zoom
    // CNR_ABF settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_CNR_ABF =
      mtk::isphal::GET_PROP("vendor.debug.smooth_cnrabf.enable", 0);

    INTER_LOG_IF(DB_enable_CNR_ABF,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_CNR_ABF, \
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

    FOR_CNR_ABF_ELEMENTS_INTPL(rSmoothCNR_ABF, \
      rLowerLowerCNR_ABF, rUpperLowerCNR_ABF, \
      rLowerUpperCNR_ABF, rUpperUpperCNR_ABF, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_CNR_ABF != 0) {
      FOR_CNR_ABF_ELEMENTS_LOG(rSmoothCNR_ABF, \
        rLowerLowerCNR_ABF, rUpperLowerCNR_ABF, \
        rLowerUpperCNR_ABF, rUpperUpperCNR_ABF, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_CNR_ABF)
    }

    Smooth_CNR_ABF_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerCNR_ABF, \
      rLowerLowerCNR_ABF, \
      rUpperUpperCNR_ABF, \
      rLowerUpperCNR_ABF, \
      rSmoothCNR_ABF);
}
template <class T>
MVOID Smooth_CNR_CNR_0(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_cnrcnr_Param const& rUpperLowerCNR_CNR,
    isp_cnrcnr_Param const& rLowerLowerCNR_CNR,
    isp_cnrcnr_Param const& rUpperUpperCNR_CNR,
    isp_cnrcnr_Param const& rLowerUpperCNR_CNR,
    T& rSmoothCNR_CNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // CNR_CNR settings for upper ISO, lower Zoom
    // CNR_CNR settings for lower ISO, lower Zoom
    // CNR_CNR settings for upper ISO, upper Zoom
    // CNR_CNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_CNR_CNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_cnrcnr.enable", 0);

    INTER_LOG_IF(DB_enable_CNR_CNR, \
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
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
    #ifndef CNR_CNR_USE_META_BUFFER
MINT32 CNR_CNR_Y_CPX3 =\
rSmoothCNR_CNR.CNR_CNR_Y_CPX3;
MINT32 CNR_CNR_Y_CPX2 =\
rSmoothCNR_CNR.CNR_CNR_Y_CPX2;
MINT32 CNR_CNR_Y_CPX1 =\
rSmoothCNR_CNR.CNR_CNR_Y_CPX1;
MINT32 CNR_CNR_Y_SCALE_CPY3 =\
rSmoothCNR_CNR.CNR_CNR_Y_SCALE_CPY3;
MINT32 CNR_CNR_Y_SCALE_CPY2 =\
rSmoothCNR_CNR.CNR_CNR_Y_SCALE_CPY2;
MINT32 CNR_CNR_Y_SCALE_CPY1 =\
rSmoothCNR_CNR.CNR_CNR_Y_SCALE_CPY1;
MINT32 CNR_CNR_Y_SCALE_CPY0 =\
rSmoothCNR_CNR.CNR_CNR_Y_SCALE_CPY0;
MINT32 CNR_CNR_SLK_X3 =\
rSmoothCNR_CNR.CNR_CNR_SLK_X3;
MINT32 CNR_CNR_SLK_X2 =\
rSmoothCNR_CNR.CNR_CNR_SLK_X2;
MINT32 CNR_CNR_SLK_X1 =\
rSmoothCNR_CNR.CNR_CNR_SLK_X1;
MINT32 CNR_CNR_SLK_GAIN3 =\
rSmoothCNR_CNR.CNR_CNR_SLK_GAIN3;
MINT32 CNR_CNR_SLK_GAIN2 =\
rSmoothCNR_CNR.CNR_CNR_SLK_GAIN2;
MINT32 CNR_CNR_SLK_GAIN1 =\
rSmoothCNR_CNR.CNR_CNR_SLK_GAIN1;
MINT32 CNR_CNR_SLK_GAIN0 =\
rSmoothCNR_CNR.CNR_CNR_SLK_GAIN0;
MINT32 CNR_CNR_C_LDT_GAIN_COV_Y2 =\
rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_COV_Y2;
MINT32 CNR_CNR_C_LDT_GAIN_COV_Y1 =\
rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_COV_Y1;
MINT32 CNR_CNR_C_LDT_GAIN_COV_X2 =\
rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_COV_X2;
MINT32 CNR_CNR_C_LDT_GAIN_COV_X1 =\
rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_COV_X1;
MINT32 CNR_CNR_C_LDT_GAIN_VAR_Y2 =\
rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_VAR_Y2;
MINT32 CNR_CNR_C_LDT_GAIN_VAR_Y1 =\
rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_VAR_Y1;
MINT32 CNR_CNR_C_LDT_GAIN_VAR_X2 =\
rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_VAR_X2;
MINT32 CNR_CNR_C_LDT_GAIN_VAR_X1 =\
rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_VAR_X1;
MINT32 CNR_SPK_SLK_X1 =\
rSmoothCNR_CNR.CNR_SPK_SLK_X1;
MINT32 CNR_SPK_SLK_X2 =\
rSmoothCNR_CNR.CNR_SPK_SLK_X2;
MINT32 CNR_SPK_SLK_X3 =\
rSmoothCNR_CNR.CNR_SPK_SLK_X3;
MINT32 CNR_SPK_SLK_GAIN0 =\
rSmoothCNR_CNR.CNR_SPK_SLK_GAIN0;
MINT32 CNR_SPK_SLK_GAIN1 =\
rSmoothCNR_CNR.CNR_SPK_SLK_GAIN1;
MINT32 CNR_SPK_SLK_GAIN2 =\
rSmoothCNR_CNR.CNR_SPK_SLK_GAIN2;
MINT32 CNR_SPK_SLK_GAIN3 =\
rSmoothCNR_CNR.CNR_SPK_SLK_GAIN3;
#else
MINT32 CNR_CNR_Y_CPX3 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT1, CNR_CNR_Y_CPX3);
MINT32 CNR_CNR_Y_CPX2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT1, CNR_CNR_Y_CPX2);
MINT32 CNR_CNR_Y_CPX1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT1, CNR_CNR_Y_CPX1);
MINT32 CNR_CNR_Y_SCALE_CPY3 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY3);
MINT32 CNR_CNR_Y_SCALE_CPY2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY2);
MINT32 CNR_CNR_Y_SCALE_CPY1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY1);
MINT32 CNR_CNR_Y_SCALE_CPY0 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY0);
MINT32 CNR_CNR_SLK_X3 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT1, CNR_CNR_SLK_X3);
MINT32 CNR_CNR_SLK_X2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT1, CNR_CNR_SLK_X2);
MINT32 CNR_CNR_SLK_X1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT1, CNR_CNR_SLK_X1);
MINT32 CNR_CNR_SLK_GAIN3 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN3);
MINT32 CNR_CNR_SLK_GAIN2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN2);
MINT32 CNR_CNR_SLK_GAIN1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN1);
MINT32 CNR_CNR_SLK_GAIN0 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN0);
MINT32 CNR_CNR_C_LDT_GAIN_COV_Y2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_Y2);
MINT32 CNR_CNR_C_LDT_GAIN_COV_Y1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_Y1);
MINT32 CNR_CNR_C_LDT_GAIN_COV_X2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_X2);
MINT32 CNR_CNR_C_LDT_GAIN_COV_X1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_X1);
MINT32 CNR_CNR_C_LDT_GAIN_VAR_Y2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_Y2);
MINT32 CNR_CNR_C_LDT_GAIN_VAR_Y1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_Y1);
MINT32 CNR_CNR_C_LDT_GAIN_VAR_X2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_X2);
MINT32 CNR_CNR_C_LDT_GAIN_VAR_X1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_X1);
MINT32 CNR_SPK_SLK_X1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED11, CNR_SPK_SLK_X1);
MINT32 CNR_SPK_SLK_X2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED11, CNR_SPK_SLK_X2);
MINT32 CNR_SPK_SLK_X3 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED11, CNR_SPK_SLK_X3);
MINT32 CNR_SPK_SLK_GAIN0 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED12, CNR_SPK_SLK_GAIN0);
MINT32 CNR_SPK_SLK_GAIN1 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED12, CNR_SPK_SLK_GAIN1);
MINT32 CNR_SPK_SLK_GAIN2 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED12, CNR_SPK_SLK_GAIN2);
MINT32 CNR_SPK_SLK_GAIN3 =\
GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED12, CNR_SPK_SLK_GAIN3);
#endif

    // Slope Calculation
MINT32 CNR_CNR_Y_SCALE_SP2 = 0;
MINT32 CNR_CNR_Y_SCALE_SP1 = 0;
MINT32 CNR_CNR_Y_SCALE_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = CNR_CNR_Y_CPX1;
MINT32 x2 = CNR_CNR_Y_CPX2;
MINT32 x3 = CNR_CNR_Y_CPX3;
MINT32 y0 = CNR_CNR_Y_SCALE_CPY0;
MINT32 y1 = CNR_CNR_Y_SCALE_CPY1;
MINT32 y2 = CNR_CNR_Y_SCALE_CPY2;
MINT32 y3 = CNR_CNR_Y_SCALE_CPY3;
double slope_prc = 128;
MINT32 slope_min = -15;
MINT32 slope_max = 15;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);

CNR_CNR_Y_SCALE_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
CNR_CNR_Y_SCALE_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
CNR_CNR_Y_SCALE_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    CNR_CNR_Y_SCALE_SP2 =\
InterConvert2Pos(CNR_CNR_Y_SCALE_SP2, 32);
    CNR_CNR_Y_SCALE_SP1 =\
InterConvert2Pos(CNR_CNR_Y_SCALE_SP1, 32);
    CNR_CNR_Y_SCALE_SP0 =\
InterConvert2Pos(CNR_CNR_Y_SCALE_SP0, 32);
#ifndef CNR_CNR_USE_META_BUFFER
    rSmoothCNR_CNR.CNR_CNR_Y_SCALE_SP2 =\
CNR_CNR_Y_SCALE_SP2;
    rSmoothCNR_CNR.CNR_CNR_Y_SCALE_SP1 =\
CNR_CNR_Y_SCALE_SP1;
    rSmoothCNR_CNR.CNR_CNR_Y_SCALE_SP0 =\
CNR_CNR_Y_SCALE_SP0;
#else
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT3, CNR_CNR_Y_SCALE_SP2) =\
CNR_CNR_Y_SCALE_SP2;
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT3, CNR_CNR_Y_SCALE_SP1) =\
CNR_CNR_Y_SCALE_SP1;
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_YLUT3, CNR_CNR_Y_SCALE_SP0) =\
CNR_CNR_Y_SCALE_SP0;
#endif

MINT32 CNR_CNR_SLK_SP2 = 0;
MINT32 CNR_CNR_SLK_SP1 = 0;
MINT32 CNR_CNR_SLK_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = CNR_CNR_SLK_X1;
MINT32 x2 = CNR_CNR_SLK_X2;
MINT32 x3 = CNR_CNR_SLK_X3;
MINT32 y0 = CNR_CNR_SLK_GAIN0;
MINT32 y1 = CNR_CNR_SLK_GAIN1;
MINT32 y2 = CNR_CNR_SLK_GAIN2;
MINT32 y3 = CNR_CNR_SLK_GAIN3;
double slope_prc = 128;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);

CNR_CNR_SLK_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
CNR_CNR_SLK_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
CNR_CNR_SLK_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    CNR_CNR_SLK_SP2 =\
InterConvert2Pos(CNR_CNR_SLK_SP2, 64);
    CNR_CNR_SLK_SP1 =\
InterConvert2Pos(CNR_CNR_SLK_SP1, 64);
    CNR_CNR_SLK_SP0 =\
InterConvert2Pos(CNR_CNR_SLK_SP0, 64);
#ifndef CNR_CNR_USE_META_BUFFER
    rSmoothCNR_CNR.CNR_CNR_SLK_SP2 =\
CNR_CNR_SLK_SP2;
    rSmoothCNR_CNR.CNR_CNR_SLK_SP1 =\
CNR_CNR_SLK_SP1;
    rSmoothCNR_CNR.CNR_CNR_SLK_SP0 =\
CNR_CNR_SLK_SP0;
#else
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT3, CNR_CNR_SLK_SP2) =\
CNR_CNR_SLK_SP2;
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT3, CNR_CNR_SLK_SP1) =\
CNR_CNR_SLK_SP1;
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_SLUT3, CNR_CNR_SLK_SP0) =\
CNR_CNR_SLK_SP0;
#endif

MINT32 CNR_CNR_C_LDT_GAIN_COV_SP = 0;
{
MINT32 x1 = CNR_CNR_C_LDT_GAIN_COV_X1;
MINT32 x2 = CNR_CNR_C_LDT_GAIN_COV_X2;
MINT32 y1 = CNR_CNR_C_LDT_GAIN_COV_Y1;
MINT32 y2 = CNR_CNR_C_LDT_GAIN_COV_Y2;
double slope_prc = 16;
MINT32 slope_min = -128;
MINT32 slope_max = 127;

double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);

S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);

CNR_CNR_C_LDT_GAIN_COV_SP = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
}
    CNR_CNR_C_LDT_GAIN_COV_SP =\
InterConvert2Pos(CNR_CNR_C_LDT_GAIN_COV_SP, 256);
#ifndef CNR_CNR_USE_META_BUFFER
    rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_COV_SP =\
CNR_CNR_C_LDT_GAIN_COV_SP;
#else
    GET_PARAM_FROM_META(rSmoothCNR_CNR, \
    CNR_CNR_LLUT3, CNR_CNR_C_LDT_GAIN_COV_SP) =\
CNR_CNR_C_LDT_GAIN_COV_SP;
#endif

MINT32 CNR_CNR_C_LDT_GAIN_VAR_SP = 0;
{
MINT32 x1 = CNR_CNR_C_LDT_GAIN_VAR_X1;
MINT32 x2 = CNR_CNR_C_LDT_GAIN_VAR_X2;
MINT32 y1 = CNR_CNR_C_LDT_GAIN_VAR_Y1;
MINT32 y2 = CNR_CNR_C_LDT_GAIN_VAR_Y2;
double slope_prc = 16;
MINT32 slope_min = -128;
MINT32 slope_max = 127;

double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);

S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);

CNR_CNR_C_LDT_GAIN_VAR_SP = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
}
    CNR_CNR_C_LDT_GAIN_VAR_SP =\
InterConvert2Pos(CNR_CNR_C_LDT_GAIN_VAR_SP, 256);
#ifndef CNR_CNR_USE_META_BUFFER
    rSmoothCNR_CNR.CNR_CNR_C_LDT_GAIN_VAR_SP =\
CNR_CNR_C_LDT_GAIN_VAR_SP;
#else
    GET_PARAM_FROM_META(rSmoothCNR_CNR, \
    CNR_CNR_LLUT3, CNR_CNR_C_LDT_GAIN_VAR_SP) =\
CNR_CNR_C_LDT_GAIN_VAR_SP;
#endif

MINT32 CNR_SPK_SLK_SP0 = 0;
MINT32 CNR_SPK_SLK_SP1 = 0;
MINT32 CNR_SPK_SLK_SP2 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = CNR_SPK_SLK_X1;
MINT32 x2 = CNR_SPK_SLK_X2;
MINT32 x3 = CNR_SPK_SLK_X3;
MINT32 y0 = CNR_SPK_SLK_GAIN0;
MINT32 y1 = CNR_SPK_SLK_GAIN1;
MINT32 y2 = CNR_SPK_SLK_GAIN2;
MINT32 y3 = CNR_SPK_SLK_GAIN3;
double slope_prc = 128;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);

CNR_SPK_SLK_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
CNR_SPK_SLK_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
CNR_SPK_SLK_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    CNR_SPK_SLK_SP0 =\
InterConvert2Pos(CNR_SPK_SLK_SP0, 64);
    CNR_SPK_SLK_SP1 =\
InterConvert2Pos(CNR_SPK_SLK_SP1, 64);
    CNR_SPK_SLK_SP2 =\
InterConvert2Pos(CNR_SPK_SLK_SP2, 64);
#ifndef CNR_CNR_USE_META_BUFFER
    rSmoothCNR_CNR.CNR_SPK_SLK_SP0 =\
CNR_SPK_SLK_SP0;
    rSmoothCNR_CNR.CNR_SPK_SLK_SP1 =\
CNR_SPK_SLK_SP1;
    rSmoothCNR_CNR.CNR_SPK_SLK_SP2 =\
CNR_SPK_SLK_SP2;
#else
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED13, CNR_SPK_SLK_SP0) =\
CNR_SPK_SLK_SP0;
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED13, CNR_SPK_SLK_SP1) =\
CNR_SPK_SLK_SP1;
    GET_PARAM_FROM_META(rSmoothCNR_CNR, CNR_CNR_MED13, CNR_SPK_SLK_SP2) =\
CNR_SPK_SLK_SP2;
#endif

    // logging
        INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_CNR_Y_SCALE_SP2 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_CNR_Y_SCALE_SP2, \
CNR_CNR_Y_SCALE_SP2, \
rUpperLowerCNR_CNR.CNR_CNR_Y_SCALE_SP2);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_CNR_Y_SCALE_SP1 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_CNR_Y_SCALE_SP1, \
CNR_CNR_Y_SCALE_SP1, \
rUpperLowerCNR_CNR.CNR_CNR_Y_SCALE_SP1);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_CNR_Y_SCALE_SP0 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_CNR_Y_SCALE_SP0, \
CNR_CNR_Y_SCALE_SP0, \
rUpperLowerCNR_CNR.CNR_CNR_Y_SCALE_SP0);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_CNR_SLK_SP2 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_CNR_SLK_SP2, \
CNR_CNR_SLK_SP2, \
rUpperLowerCNR_CNR.CNR_CNR_SLK_SP2);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_CNR_SLK_SP1 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_CNR_SLK_SP1, \
CNR_CNR_SLK_SP1, \
rUpperLowerCNR_CNR.CNR_CNR_SLK_SP1);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_CNR_SLK_SP0 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_CNR_SLK_SP0, \
CNR_CNR_SLK_SP0, \
rUpperLowerCNR_CNR.CNR_CNR_SLK_SP0);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_CNR_C_LDT_GAIN_COV_SP = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_CNR_C_LDT_GAIN_COV_SP, \
CNR_CNR_C_LDT_GAIN_COV_SP, \
rUpperLowerCNR_CNR.CNR_CNR_C_LDT_GAIN_COV_SP);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_CNR_C_LDT_GAIN_VAR_SP = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_CNR_C_LDT_GAIN_VAR_SP, \
CNR_CNR_C_LDT_GAIN_VAR_SP, \
rUpperLowerCNR_CNR.CNR_CNR_C_LDT_GAIN_VAR_SP);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_SPK_SLK_SP0 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_SPK_SLK_SP0, \
CNR_SPK_SLK_SP0, \
rUpperLowerCNR_CNR.CNR_SPK_SLK_SP0);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_SPK_SLK_SP1 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_SPK_SLK_SP1, \
CNR_SPK_SLK_SP1, \
rUpperLowerCNR_CNR.CNR_SPK_SLK_SP1);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
"[L,S,U]CNR_SPK_SLK_SP2 = %d, %d, %d", \
rLowerLowerCNR_CNR.CNR_SPK_SLK_SP2, \
CNR_SPK_SLK_SP2, \
rUpperLowerCNR_CNR.CNR_SPK_SLK_SP2);
}

// interpolation core
#ifndef CNR_CNR_USE_META_BUFFER
  #define FOR_CNR_CNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_LINK, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_VIDEO_MODE, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_CPY0, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_SP3, 4, 32) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_GAIN3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_GAIN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_GAIN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_GAIN0, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_SP3, 4, 64) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG_ACC, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_CR_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_CB_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_C_LDT_GAIN_COV_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_C_LDT_GAIN_COV_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_C_LDT_GAIN_COV_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_C_LDT_GAIN_COV_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_C_LDT_GAIN_VAR_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_C_LDT_GAIN_VAR_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_C_LDT_GAIN_VAR_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_C_LDT_GAIN_VAR_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_DITH_V, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_DITH_U, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_MCD_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_MCD_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_COR_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_COR_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_VAR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_OFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_OFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_OFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_LV_CEN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_LV_CEN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_LV_CEN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_BND_TH_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_BND_TH_HI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_BND_TH_LO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_BND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_OUT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_EDG_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_EDG_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_X0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_TH0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_TH1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_SL0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_TH_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LM_WT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_LINK, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_GAIN0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_GAIN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_GAIN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_GAIN3, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_SP3, 4, 64) \

#else
  #define FOR_CNR_CNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CTRL, CNR_CNR_SLK_LINK, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CTRL, CNR_VIDEO_MODE, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CTRL, CNR_SPK_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CTRL, CNR_CNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT1, CNR_CNR_Y_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT1, CNR_CNR_Y_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT1, CNR_CNR_Y_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY0, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT3, CNR_CNR_Y_SCALE_SP3, 4, 32) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT1, CNR_CNR_SLK_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT1, CNR_CNR_SLK_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT1, CNR_CNR_SLK_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN0, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT3, CNR_CNR_SLK_SP3, 4, 64) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG1, CNR_CNR_FLT_RNG2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG1, CNR_CNR_FLT_RNG1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG2, CNR_CNR_FLT_RNG_ACC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG2, CNR_CNR_FLT_RNG4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG2, CNR_CNR_FLT_RNG3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_STD1, CNR_CNR_CR_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_STD1, CNR_CNR_CB_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_STD2, CNR_CNR_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_STD2, CNR_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_DITH_V, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_DITH_U, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_SLK_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_LCL_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_MCD_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_MCD_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_COR_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_COR_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_SCL_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_SCL_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_SCL_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_LCL_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_LCL_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_VAR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_NCL_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_NCL_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_NCL_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED4, CNR_SPK_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED4, CNR_SPK_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED4, CNR_SPK_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED4, CNR_SPK_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED5, CNR_SPK_NCL_OFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED5, CNR_SPK_SCL_OFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED5, CNR_SPK_LCL_OFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED6, CNR_SPK_DK_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED6, CNR_SPK_DK_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED6, CNR_SPK_DK_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED6, CNR_SPK_DK_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED7, CNR_SPK_DK_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED7, CNR_SPK_NCL_LV_CEN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED7, CNR_SPK_SCL_LV_CEN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED7, CNR_SPK_LCL_LV_CEN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_BND_TH_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_BND_TH_HI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_BND_TH_LO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_BND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_OUT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_EDG_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_EDG_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_LINE_X0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_LINE_TH0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_LINE_TH1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED10, CNR_SPK_LINE_SL0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED10, CNR_SPK_LINE_TH_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED10, CNR_SPK_LM_WT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED11, CNR_SPK_SLK_LINK, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED11, CNR_SPK_SLK_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED11, CNR_SPK_SLK_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED11, CNR_SPK_SLK_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED12, CNR_SPK_SLK_GAIN0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED12, CNR_SPK_SLK_GAIN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED12, CNR_SPK_SLK_GAIN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED12, CNR_SPK_SLK_GAIN3, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED13, CNR_SPK_SLK_SP3, 4, 64) \

#endif

// interpolation log
#ifndef CNR_CNR_USE_META_BUFFER
  #define FOR_CNR_CNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_LINK) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_VIDEO_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_Y_SCALE_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_GAIN3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_GAIN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_GAIN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_GAIN0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG_ACC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_FLT_RNG3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_CR_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_CB_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_LDT_GAIN_COV_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_LDT_GAIN_COV_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_LDT_GAIN_COV_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_LDT_GAIN_COV_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_LDT_GAIN_VAR_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_LDT_GAIN_VAR_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_LDT_GAIN_VAR_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_LDT_GAIN_VAR_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_STD_V_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_DITH_V) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_DITH_U) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_SLK_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_CNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_MCD_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_MCD_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_COR_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_COR_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_VAR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_OFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_OFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_OFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_DK_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_NCL_LV_CEN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SCL_LV_CEN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LCL_LV_CEN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_BND_TH_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_BND_TH_HI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_BND_TH_LO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_BND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_OUT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_EDG_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_EDG_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_X0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_TH0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_TH1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_SL0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LINE_TH_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_LM_WT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_LINK) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_GAIN0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_GAIN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_GAIN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_GAIN3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, CNR_SPK_SLK_SP3) \

#else
  #define FOR_CNR_CNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CTRL, CNR_CNR_SLK_LINK) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CTRL, CNR_VIDEO_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CTRL, CNR_SPK_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CTRL, CNR_CNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT1, CNR_CNR_Y_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT1, CNR_CNR_Y_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT1, CNR_CNR_Y_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT2, CNR_CNR_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_YLUT3, CNR_CNR_Y_SCALE_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT1, CNR_CNR_SLK_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT1, CNR_CNR_SLK_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT1, CNR_CNR_SLK_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT2, CNR_CNR_SLK_GAIN0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_SLUT3, CNR_CNR_SLK_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG1, CNR_CNR_FLT_RNG2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG1, CNR_CNR_FLT_RNG1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG2, CNR_CNR_FLT_RNG_ACC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG2, CNR_CNR_FLT_RNG4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_RNG2, CNR_CNR_FLT_RNG3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_STD1, CNR_CNR_CR_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_STD1, CNR_CNR_CB_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_STD2, CNR_CNR_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_STD2, CNR_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT1, CNR_CNR_C_LDT_GAIN_COV_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_LLUT2, CNR_CNR_C_LDT_GAIN_VAR_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_STD_V_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_DITH_V) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_DITH_U) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_SLK_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_CBLD, CNR_CNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_LCL_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_MCD_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_MCD_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_COR_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED1, CNR_SPK_COR_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_SCL_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_SCL_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_SCL_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_LCL_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED2, CNR_SPK_LCL_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_VAR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_NCL_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_NCL_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED3, CNR_SPK_NCL_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED4, CNR_SPK_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED4, CNR_SPK_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED4, CNR_SPK_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED4, CNR_SPK_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED5, CNR_SPK_NCL_OFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED5, CNR_SPK_SCL_OFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED5, CNR_SPK_LCL_OFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED6, CNR_SPK_DK_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED6, CNR_SPK_DK_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED6, CNR_SPK_DK_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED6, CNR_SPK_DK_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED7, CNR_SPK_DK_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED7, CNR_SPK_NCL_LV_CEN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED7, CNR_SPK_SCL_LV_CEN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED7, CNR_SPK_LCL_LV_CEN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_BND_TH_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_BND_TH_HI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_BND_TH_LO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_BND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED8, CNR_SPK_OUT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_EDG_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_EDG_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_LINE_X0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_LINE_TH0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED9, CNR_SPK_LINE_TH1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED10, CNR_SPK_LINE_SL0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED10, CNR_SPK_LINE_TH_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED10, CNR_SPK_LM_WT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED11, CNR_SPK_SLK_LINK) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED11, CNR_SPK_SLK_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED11, CNR_SPK_SLK_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED11, CNR_SPK_SLK_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED12, CNR_SPK_SLK_GAIN0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED12, CNR_SPK_SLK_GAIN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED12, CNR_SPK_SLK_GAIN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED12, CNR_SPK_SLK_GAIN3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    CNR_CNR_MED13, CNR_SPK_SLK_SP3) \

#endif

template <class T>
MVOID Smooth_CNR_CNR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_cnrcnr_Param const& rUpperLowerCNR_CNR,
    isp_cnrcnr_Param const& rLowerLowerCNR_CNR,
    isp_cnrcnr_Param const& rUpperUpperCNR_CNR,
    isp_cnrcnr_Param const& rLowerUpperCNR_CNR,
    T& rSmoothCNR_CNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // CNR_CNR settings for upper ISO, lower Zoom
    // CNR_CNR settings for lower ISO, lower Zoom
    // CNR_CNR settings for upper ISO, upper Zoom
    // CNR_CNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_CNR_CNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_cnrcnr.enable", 0);

    INTER_LOG_IF(DB_enable_CNR_CNR,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_CNR_CNR, \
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

    FOR_CNR_CNR_ELEMENTS_INTPL(rSmoothCNR_CNR, \
      rLowerLowerCNR_CNR, rUpperLowerCNR_CNR, \
      rLowerUpperCNR_CNR, rUpperUpperCNR_CNR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_CNR_CNR != 0) {
      FOR_CNR_CNR_ELEMENTS_LOG(rSmoothCNR_CNR, \
        rLowerLowerCNR_CNR, rUpperLowerCNR_CNR, \
        rLowerUpperCNR_CNR, rUpperUpperCNR_CNR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_CNR_CNR)
    }

    Smooth_CNR_CNR_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerCNR_CNR, \
      rLowerLowerCNR_CNR, \
      rUpperUpperCNR_CNR, \
      rLowerUpperCNR_CNR, \
      rSmoothCNR_CNR);
}

#ifndef CNR_ABF_USE_META_BUFFER
template MVOID Smooth_CNR_ABF_0<isp_cnrabf_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_cnrabf_Param const& rUpperLowerCNR_ABF,
    isp_cnrabf_Param const& rLowerLowerCNR_ABF,
    isp_cnrabf_Param const& rUpperUpperCNR_ABF,
    isp_cnrabf_Param const& rLowerUpperCNR_ABF,
    isp_cnrabf_Param& rSmoothCNR_ABF);

template MVOID Smooth_CNR_ABF<isp_cnrabf_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_cnrabf_Param const& rUpperLowerCNR_ABF,
    isp_cnrabf_Param const& rLowerLowerCNR_ABF,
    isp_cnrabf_Param const& rUpperUpperCNR_ABF,
    isp_cnrabf_Param const& rLowerUpperCNR_ABF,
    isp_cnrabf_Param& rSmoothCNR_ABF);
#else
SMOOTH_CNR_ABF_META_TEMPLATE
#endif

#ifndef CNR_CNR_USE_META_BUFFER
template MVOID Smooth_CNR_CNR_0<isp_cnrcnr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_cnrcnr_Param const& rUpperLowerCNR_CNR,
    isp_cnrcnr_Param const& rLowerLowerCNR_CNR,
    isp_cnrcnr_Param const& rUpperUpperCNR_CNR,
    isp_cnrcnr_Param const& rLowerUpperCNR_CNR,
    isp_cnrcnr_Param& rSmoothCNR_CNR);

template MVOID Smooth_CNR_CNR<isp_cnrcnr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_cnrcnr_Param const& rUpperLowerCNR_CNR,
    isp_cnrcnr_Param const& rLowerLowerCNR_CNR,
    isp_cnrcnr_Param const& rUpperUpperCNR_CNR,
    isp_cnrcnr_Param const& rLowerUpperCNR_CNR,
    isp_cnrcnr_Param& rSmoothCNR_CNR);
#else
SMOOTH_CNR_CNR_META_TEMPLATE
#endif
