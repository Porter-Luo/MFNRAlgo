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

#if 0
// interpolation core
#ifndef LPNR_USE_META_BUFFER
  #define FOR_LPNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LPNR_SCALE_NUM, 2) \

#else
  #define FOR_LPNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LPNR_CONTROL, LPNR_SCALE_NUM, 2) \

#endif

// interpolation log
#ifndef LPNR_USE_META_BUFFER
  #define FOR_LPNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LPNR_SCALE_NUM) \

#else
  #define FOR_LPNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LPNR_CONTROL, LPNR_SCALE_NUM) \

#endif

template <class T>
MVOID Smooth_LPNR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lpnr_Param const& rUpperLowerLPNR,
    isp_lpnr_Param const& rLowerLowerLPNR,
    isp_lpnr_Param const& rUpperUpperLPNR,
    isp_lpnr_Param const& rLowerUpperLPNR,
    T& rSmoothLPNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // LPNR settings for upper ISO, lower Zoom
    // LPNR settings for lower ISO, lower Zoom
    // LPNR settings for upper ISO, upper Zoom
    // LPNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_LPNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_lpnr.enable", 0);

    INTER_LOG_IF(DB_enable_LPNR,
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

    FOR_LPNR_ELEMENTS_INTPL(rSmoothLPNR, \
      rLowerLowerLPNR, rUpperLowerLPNR, \
      rLowerUpperLPNR, rUpperUpperLPNR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_LPNR != 0) {
      FOR_LPNR_ELEMENTS_LOG(rSmoothLPNR, \
        rLowerLowerLPNR, rUpperLowerLPNR, \
        rLowerUpperLPNR, rUpperUpperLPNR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_LPNR)
    }
}
#endif

// interpolation core
#ifndef LPNR_THRES_USE_META_BUFFER
  #define FOR_LPNR_THRES_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LPNR_ISO_LOW_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LPNR_ISO_HIGH_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LPNR_TOTAL_SCALE_NUM, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LPNR_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LPNR_RSV1, 0) \

#else
  #define FOR_LPNR_THRES_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LPNR_THRES_LOW, LPNR_ISO_LOW_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LPNR_THRES_HIGH, LPNR_ISO_HIGH_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LPNR_CON, LPNR_TOTAL_SCALE_NUM, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LPNR_CON, LPNR_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LPNR_CON, LPNR_RSV1, 0) \

#endif

// interpolation log
#ifndef LPNR_THRES_USE_META_BUFFER
  #define FOR_LPNR_THRES_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LPNR_ISO_LOW_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LPNR_ISO_HIGH_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LPNR_TOTAL_SCALE_NUM) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LPNR_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LPNR_RSV1) \

#else
  #define FOR_LPNR_THRES_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LPNR_THRES_LOW, LPNR_ISO_LOW_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LPNR_THRES_HIGH, LPNR_ISO_HIGH_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LPNR_CON, LPNR_TOTAL_SCALE_NUM) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LPNR_CON, LPNR_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LPNR_CON, LPNR_RSV1) \

#endif

template <class T>
MVOID Smooth_LPNR_THRES(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lpnrthres_Param const& rUpperLowerLPNR_THRES,
    isp_lpnrthres_Param const& rLowerLowerLPNR_THRES,
    isp_lpnrthres_Param const& rUpperUpperLPNR_THRES,
    isp_lpnrthres_Param const& rLowerUpperLPNR_THRES,
    T& rSmoothLPNR_THRES) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // LPNR_THRES settings for upper ISO, lower Zoom
    // LPNR_THRES settings for lower ISO, lower Zoom
    // LPNR_THRES settings for upper ISO, upper Zoom
    // LPNR_THRES settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_LPNR_THRES =
      mtk::isphal::GET_PROP("vendor.debug.smooth_lpnrthres.enable", 0);

    INTER_LOG_IF(DB_enable_LPNR_THRES,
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

    FOR_LPNR_THRES_ELEMENTS_INTPL(rSmoothLPNR_THRES, \
      rLowerLowerLPNR_THRES, rUpperLowerLPNR_THRES, \
      rLowerUpperLPNR_THRES, rUpperUpperLPNR_THRES, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_LPNR_THRES != 0) {
      FOR_LPNR_THRES_ELEMENTS_LOG(rSmoothLPNR_THRES, \
        rLowerLowerLPNR_THRES, rUpperLowerLPNR_THRES, \
        rLowerUpperLPNR_THRES, rUpperUpperLPNR_THRES, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_LPNR_THRES)
    }
}

#if 0
#ifndef LPNR_USE_META_BUFFER
template MVOID Smooth_LPNR<isp_lpnr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lpnr_Param const& rUpperLowerLPNR,
    isp_lpnr_Param const& rLowerLowerLPNR,
    isp_lpnr_Param const& rUpperUpperLPNR,
    isp_lpnr_Param const& rLowerUpperLPNR,
    isp_lpnr_Param& rSmoothLPNR);
#else
SMOOTH_LPNR_META_TEMPLATE
#endif
#endif

#ifndef LPNR_THRES_USE_META_BUFFER
template MVOID Smooth_LPNR_THRES<isp_lpnrthres_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lpnrthres_Param const& rUpperLowerLPNR_THRES,
    isp_lpnrthres_Param const& rLowerLowerLPNR_THRES,
    isp_lpnrthres_Param const& rUpperUpperLPNR_THRES,
    isp_lpnrthres_Param const& rLowerUpperLPNR_THRES,
    isp_lpnrthres_Param& rSmoothLPNR_THRES);
#else
SMOOTH_LPNR_THRES_META_TEMPLATE
#endif
