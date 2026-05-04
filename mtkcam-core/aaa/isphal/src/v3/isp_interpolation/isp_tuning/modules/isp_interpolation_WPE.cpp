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


#if 1
// interpolation core
#define FOR_WPE_E1A_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, PSP_BORDER_COLOR_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, PSP_BORDER_COLOR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, PSP_BORDER_COLOR2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, PSP_BORDER_COLOR3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, PSP_BORDER_COLOR_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    PSP_BORDER_COLOR2_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    PSP_BORDER_COLOR3_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, WPE_INT_NN_EN, 0) \


// interpolation log
#define FOR_WPE_E1A_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, PSP_BORDER_COLOR_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, PSP_BORDER_COLOR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, PSP_BORDER_COLOR2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, PSP_BORDER_COLOR3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, PSP_BORDER_COLOR_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    PSP_BORDER_COLOR2_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    PSP_BORDER_COLOR3_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, WPE_INT_NN_EN) \


MVOID Smooth_WPE_E1A(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_wpe_Param const& rUpperLowerWPE_E1A,
    isp_wpe_Param const& rLowerLowerWPE_E1A,
    isp_wpe_Param const& rUpperUpperWPE_E1A,
    isp_wpe_Param const& rLowerUpperWPE_E1A,
    isp_wpe_Param& rSmoothWPE_E1A) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // WPE_E1A settings for upper ISO, lower Zoom
    // WPE_E1A settings for lower ISO, lower Zoom
    // WPE_E1A settings for upper ISO, upper Zoom
    // WPE_E1A settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_WPE_E1A =
      mtk::isphal::GET_PROP("vendor.debug.smooth_wpee1a.enable", 0);

    INTER_LOG_IF(DB_enable_WPE_E1A,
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

    FOR_WPE_E1A_ELEMENTS_INTPL(rSmoothWPE_E1A, \
      rLowerLowerWPE_E1A, rUpperLowerWPE_E1A, \
      rLowerUpperWPE_E1A, rUpperUpperWPE_E1A, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_WPE_E1A != 0) {
      FOR_WPE_E1A_ELEMENTS_LOG(rSmoothWPE_E1A, \
        rLowerLowerWPE_E1A, rUpperLowerWPE_E1A, \
        rLowerUpperWPE_E1A, rUpperUpperWPE_E1A, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_WPE_E1A)
    }
}

// interpolation core
#define FOR_WPE_E1B_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, PSP_BORDER_COLOR_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    PSP_BORDER_COLOR2_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    PSP_BORDER_COLOR3_MAP, 0) \


// interpolation log
#define FOR_WPE_E1B_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, PSP_BORDER_COLOR_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    PSP_BORDER_COLOR2_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    PSP_BORDER_COLOR3_MAP) \


MVOID Smooth_WPE_E1B(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_wpe_Param const& rUpperLowerWPE_E1B,
    isp_wpe_Param const& rLowerLowerWPE_E1B,
    isp_wpe_Param const& rUpperUpperWPE_E1B,
    isp_wpe_Param const& rLowerUpperWPE_E1B,
    isp_wpe_Param& rSmoothWPE_E1B) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // WPE_E1B settings for upper ISO, lower Zoom
    // WPE_E1B settings for lower ISO, lower Zoom
    // WPE_E1B settings for upper ISO, upper Zoom
    // WPE_E1B settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_WPE_E1B =
      mtk::isphal::GET_PROP("vendor.debug.smooth_wpee1b.enable", 0);

    INTER_LOG_IF(DB_enable_WPE_E1B,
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

    FOR_WPE_E1B_ELEMENTS_INTPL(rSmoothWPE_E1B, \
      rLowerLowerWPE_E1B, rUpperLowerWPE_E1B, \
      rLowerUpperWPE_E1B, rUpperUpperWPE_E1B, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_WPE_E1B != 0) {
      FOR_WPE_E1B_ELEMENTS_LOG(rSmoothWPE_E1B, \
        rLowerLowerWPE_E1B, rUpperLowerWPE_E1B, \
        rLowerUpperWPE_E1B, rUpperUpperWPE_E1B, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_WPE_E1B)
    }
}

// interpolation core
#define FOR_WPE_E1C_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, PSP_BORDER_COLOR_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    PSP_BORDER_COLOR2_MAP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    PSP_BORDER_COLOR3_MAP, 0) \


// interpolation log
#define FOR_WPE_E1C_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, PSP_BORDER_COLOR_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    PSP_BORDER_COLOR2_MAP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    PSP_BORDER_COLOR3_MAP) \


MVOID Smooth_WPE_E1C(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_wpe_Param const& rUpperLowerWPE_E1C,
    isp_wpe_Param const& rLowerLowerWPE_E1C,
    isp_wpe_Param const& rUpperUpperWPE_E1C,
    isp_wpe_Param const& rLowerUpperWPE_E1C,
    isp_wpe_Param& rSmoothWPE_E1C) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // WPE_E1C settings for upper ISO, lower Zoom
    // WPE_E1C settings for lower ISO, lower Zoom
    // WPE_E1C settings for upper ISO, upper Zoom
    // WPE_E1C settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_WPE_E1C =
      mtk::isphal::GET_PROP("vendor.debug.smooth_wpee1c.enable", 0);

    INTER_LOG_IF(DB_enable_WPE_E1C,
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

    FOR_WPE_E1C_ELEMENTS_INTPL(rSmoothWPE_E1C, \
      rLowerLowerWPE_E1C, rUpperLowerWPE_E1C, \
      rLowerUpperWPE_E1C, rUpperUpperWPE_E1C, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_WPE_E1C != 0) {
      FOR_WPE_E1C_ELEMENTS_LOG(rSmoothWPE_E1C, \
        rLowerLowerWPE_E1C, rUpperLowerWPE_E1C, \
        rLowerUpperWPE_E1C, rUpperUpperWPE_E1C, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_WPE_E1C)
    }
}
#endif
