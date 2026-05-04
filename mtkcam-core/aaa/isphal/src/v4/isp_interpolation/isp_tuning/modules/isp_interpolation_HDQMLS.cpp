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


// interpolation core
#ifndef HDQMLS_USE_META_BUFFER
  #define FOR_HDQMLS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_STR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_RF_SIGMA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_TH_STD_AOV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_TH_STD_GROUP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_GRAD_FINE_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_GRAD_COARSE_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_TH_DIR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_BLD_GROUP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDQMLS_BLD_CELL, 0) \

#else
  #define FOR_HDQMLS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDQMLS_CTRL_STR, HDQMLS_STR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDQMLS_CTRL1, HDQMLS_RF_SIGMA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDQMLS_CTRL1, HDQMLS_TH_STD_AOV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDQMLS_CTRL1, HDQMLS_TH_STD_GROUP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDQMLS_CTRL1, HDQMLS_GRAD_FINE_RAT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDQMLS_CTRL2, HDQMLS_GRAD_COARSE_RAT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDQMLS_CTRL2, HDQMLS_TH_DIR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDQMLS_CTRL_STR, HDQMLS_BLD_GROUP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDQMLS_CTRL_STR, HDQMLS_BLD_CELL, 0) \

#endif

// interpolation log
#ifndef HDQMLS_USE_META_BUFFER
  #define FOR_HDQMLS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_STR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_RF_SIGMA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_TH_STD_AOV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_TH_STD_GROUP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_GRAD_FINE_RAT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_GRAD_COARSE_RAT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_TH_DIR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_BLD_GROUP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDQMLS_BLD_CELL) \

#else
  #define FOR_HDQMLS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDQMLS_CTRL_STR, HDQMLS_STR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDQMLS_CTRL1, HDQMLS_RF_SIGMA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDQMLS_CTRL1, HDQMLS_TH_STD_AOV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDQMLS_CTRL1, HDQMLS_TH_STD_GROUP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDQMLS_CTRL1, HDQMLS_GRAD_FINE_RAT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDQMLS_CTRL2, HDQMLS_GRAD_COARSE_RAT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDQMLS_CTRL2, HDQMLS_TH_DIR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDQMLS_CTRL_STR, HDQMLS_BLD_GROUP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDQMLS_CTRL_STR, HDQMLS_BLD_CELL) \

#endif

template <class T>
MVOID Smooth_HDQMLS(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_hdqmls_Param const& rUpperLowerHDQMLS,
    isp_hdqmls_Param const& rLowerLowerHDQMLS,
    isp_hdqmls_Param const& rUpperUpperHDQMLS,
    isp_hdqmls_Param const& rLowerUpperHDQMLS,
    T& rSmoothHDQMLS) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // HDQMLS settings for upper ISO, lower Zoom
    // HDQMLS settings for lower ISO, lower Zoom
    // HDQMLS settings for upper ISO, upper Zoom
    // HDQMLS settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_HDQMLS =
      mtk::isphal::GET_PROP("vendor.debug.smooth_hdqmls.enable", 0);

    INTER_LOG_IF(DB_enable_HDQMLS,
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

    FOR_HDQMLS_ELEMENTS_INTPL(rSmoothHDQMLS, \
      rLowerLowerHDQMLS, rUpperLowerHDQMLS, \
      rLowerUpperHDQMLS, rUpperUpperHDQMLS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_HDQMLS != 0) {
      FOR_HDQMLS_ELEMENTS_LOG(rSmoothHDQMLS, \
        rLowerLowerHDQMLS, rUpperLowerHDQMLS, \
        rLowerUpperHDQMLS, rUpperUpperHDQMLS, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_HDQMLS)
    }
}

#ifndef HDQMLS_USE_META_BUFFER
template MVOID Smooth_HDQMLS<isp_hdqmls_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_hdqmls_Param const& rUpperLowerHDQMLS,
    isp_hdqmls_Param const& rLowerLowerHDQMLS,
    isp_hdqmls_Param const& rUpperUpperHDQMLS,
    isp_hdqmls_Param const& rLowerUpperHDQMLS,
    isp_hdqmls_Param& rSmoothHDQMLS);
#else
SMOOTH_HDQMLS_META_TEMPLATE
#endif
