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
#ifndef FW_ME_TCY_USE_META_BUFFER
  #define FOR_FW_ME_TCY_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_MODE_SEL, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_DC_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_AC_GAIN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_MAX_FINE_TUNE_DELTA, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TEMPORAL_SMOOTH_MODE, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TEMPORAL_SMOOTH_PARAM1, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_RSV0, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_RSV1, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_RSV2, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_RSV3, 2) \

#else
  #define FOR_FW_ME_TCY_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG1, FW_ME_TCY_MODE_SEL, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG1, FW_ME_TCY_DC_GAIN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG1, FW_ME_TCY_AC_GAIN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG2, FW_ME_TCY_MAX_FINE_TUNE_DELTA, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG2, FW_ME_TCY_TEMPORAL_SMOOTH_MODE, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG2, FW_ME_TCY_TEMPORAL_SMOOTH_PARAM1, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG3, FW_ME_TCY_RSV0, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG4, FW_ME_TCY_RSV1, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG5, FW_ME_TCY_RSV2, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG6, FW_ME_TCY_RSV3, 2) \

#endif

// interpolation log
#ifndef FW_ME_TCY_USE_META_BUFFER
  #define FOR_FW_ME_TCY_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_MODE_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_DC_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_AC_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_MAX_FINE_TUNE_DELTA) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TEMPORAL_SMOOTH_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TEMPORAL_SMOOTH_PARAM1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_RSV0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, FW_ME_TCY_RSV3) \

#else
  #define FOR_FW_ME_TCY_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG1, FW_ME_TCY_MODE_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG1, FW_ME_TCY_DC_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG1, FW_ME_TCY_AC_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG2, FW_ME_TCY_MAX_FINE_TUNE_DELTA) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG2, FW_ME_TCY_TEMPORAL_SMOOTH_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG2, FW_ME_TCY_TEMPORAL_SMOOTH_PARAM1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG3, FW_ME_TCY_RSV0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG4, FW_ME_TCY_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG5, FW_ME_TCY_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    FW_ME_TCY_TUNING_REG6, FW_ME_TCY_RSV3) \

#endif

template <class T>
MVOID Smooth_FW_ME_TCY(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwmetcy_Param const& rUpperLowerFW_ME_TCY,
    isp_fwmetcy_Param const& rLowerLowerFW_ME_TCY,
    isp_fwmetcy_Param const& rUpperUpperFW_ME_TCY,
    isp_fwmetcy_Param const& rLowerUpperFW_ME_TCY,
    T& rSmoothFW_ME_TCY) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_ME_TCY settings for upper ISO, lower Zoom
    // FW_ME_TCY settings for lower ISO, lower Zoom
    // FW_ME_TCY settings for upper ISO, upper Zoom
    // FW_ME_TCY settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_ME_TCY =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwmetcy.enable", 0);

    INTER_LOG_IF(DB_enable_FW_ME_TCY,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_FW_ME_TCY, \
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

    FOR_FW_ME_TCY_ELEMENTS_INTPL(rSmoothFW_ME_TCY, \
      rLowerLowerFW_ME_TCY, rUpperLowerFW_ME_TCY, \
      rLowerUpperFW_ME_TCY, rUpperUpperFW_ME_TCY, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_ME_TCY != 0) {
      FOR_FW_ME_TCY_ELEMENTS_LOG(rSmoothFW_ME_TCY, \
        rLowerLowerFW_ME_TCY, rUpperLowerFW_ME_TCY, \
        rLowerUpperFW_ME_TCY, rUpperUpperFW_ME_TCY, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_ME_TCY)
    }
}

#ifndef FW_ME_TCY_USE_META_BUFFER
template MVOID Smooth_FW_ME_TCY<isp_fwmetcy_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwmetcy_Param const& rUpperLowerFW_ME_TCY,
    isp_fwmetcy_Param const& rLowerLowerFW_ME_TCY,
    isp_fwmetcy_Param const& rUpperUpperFW_ME_TCY,
    isp_fwmetcy_Param const& rLowerUpperFW_ME_TCY,
    isp_fwmetcy_Param& rSmoothFW_ME_TCY);
#else
SMOOTH_FW_ME_TCY_META_TEMPLATE
#endif
