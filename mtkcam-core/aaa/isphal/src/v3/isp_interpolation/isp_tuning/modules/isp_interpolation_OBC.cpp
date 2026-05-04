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
#define FOR_FW_OBC_PN1_R_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_R_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN_R, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_EN, 1) \


// interpolation log
#define FOR_FW_OBC_PN1_R_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_R_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN_R) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_EN) \


MVOID Smooth_FW_OBC_PN1_R(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1r_Param const& rUpperLowerFW_OBC_PN1_R,
    isp_fwobcpn1r_Param const& rLowerLowerFW_OBC_PN1_R,
    isp_fwobcpn1r_Param const& rUpperUpperFW_OBC_PN1_R,
    isp_fwobcpn1r_Param const& rLowerUpperFW_OBC_PN1_R,
    isp_fwobcpn1r_Param& rSmoothFW_OBC_PN1_R) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN1_R settings for upper ISO, lower Zoom
    // FW_OBC_PN1_R settings for lower ISO, lower Zoom
    // FW_OBC_PN1_R settings for upper ISO, upper Zoom
    // FW_OBC_PN1_R settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN1_R =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn1r.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN1_R,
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

    FOR_FW_OBC_PN1_R_ELEMENTS_INTPL(rSmoothFW_OBC_PN1_R, \
      rLowerLowerFW_OBC_PN1_R, rUpperLowerFW_OBC_PN1_R, \
      rLowerUpperFW_OBC_PN1_R, rUpperUpperFW_OBC_PN1_R, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN1_R != 0) {
    FOR_FW_OBC_PN1_R_ELEMENTS_LOG(rSmoothFW_OBC_PN1_R, \
      rLowerLowerFW_OBC_PN1_R, rUpperLowerFW_OBC_PN1_R, \
      rLowerUpperFW_OBC_PN1_R, rUpperUpperFW_OBC_PN1_R, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN1_R)
    }
}

// interpolation core
#define FOR_FW_OBC_PN1_GB_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GB_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER_GB, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN_GB, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_GB, 1) \


// interpolation log
#define FOR_FW_OBC_PN1_GB_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GB_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN_GB) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_GB) \


MVOID Smooth_FW_OBC_PN1_GB(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1gb_Param const& rUpperLowerFW_OBC_PN1_GB,
    isp_fwobcpn1gb_Param const& rLowerLowerFW_OBC_PN1_GB,
    isp_fwobcpn1gb_Param const& rUpperUpperFW_OBC_PN1_GB,
    isp_fwobcpn1gb_Param const& rLowerUpperFW_OBC_PN1_GB,
    isp_fwobcpn1gb_Param& rSmoothFW_OBC_PN1_GB) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN1_GB settings for upper ISO, lower Zoom
    // FW_OBC_PN1_GB settings for lower ISO, lower Zoom
    // FW_OBC_PN1_GB settings for upper ISO, upper Zoom
    // FW_OBC_PN1_GB settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN1_GB =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn1gb.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN1_GB,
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

    FOR_FW_OBC_PN1_GB_ELEMENTS_INTPL(rSmoothFW_OBC_PN1_GB, \
      rLowerLowerFW_OBC_PN1_GB, rUpperLowerFW_OBC_PN1_GB, \
      rLowerUpperFW_OBC_PN1_GB, rUpperUpperFW_OBC_PN1_GB, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN1_GB != 0) {
    FOR_FW_OBC_PN1_GB_ELEMENTS_LOG(rSmoothFW_OBC_PN1_GB, \
      rLowerLowerFW_OBC_PN1_GB, rUpperLowerFW_OBC_PN1_GB, \
      rLowerUpperFW_OBC_PN1_GB, rUpperUpperFW_OBC_PN1_GB, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN1_GB)
    }
}

// interpolation core
#define FOR_FW_OBC_PN1_GR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_GR_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER_GR, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN_GR, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_GR, 1) \


// interpolation log
#define FOR_FW_OBC_PN1_GR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_GR_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN_GR) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_GR) \


MVOID Smooth_FW_OBC_PN1_GR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1gr_Param const& rUpperLowerFW_OBC_PN1_GR,
    isp_fwobcpn1gr_Param const& rLowerLowerFW_OBC_PN1_GR,
    isp_fwobcpn1gr_Param const& rUpperUpperFW_OBC_PN1_GR,
    isp_fwobcpn1gr_Param const& rLowerUpperFW_OBC_PN1_GR,
    isp_fwobcpn1gr_Param& rSmoothFW_OBC_PN1_GR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN1_GR settings for upper ISO, lower Zoom
    // FW_OBC_PN1_GR settings for lower ISO, lower Zoom
    // FW_OBC_PN1_GR settings for upper ISO, upper Zoom
    // FW_OBC_PN1_GR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN1_GR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn1gr.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN1_GR,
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

    FOR_FW_OBC_PN1_GR_ELEMENTS_INTPL(rSmoothFW_OBC_PN1_GR, \
      rLowerLowerFW_OBC_PN1_GR, rUpperLowerFW_OBC_PN1_GR, \
      rLowerUpperFW_OBC_PN1_GR, rUpperUpperFW_OBC_PN1_GR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN1_GR != 0) {
    FOR_FW_OBC_PN1_GR_ELEMENTS_LOG(rSmoothFW_OBC_PN1_GR, \
      rLowerLowerFW_OBC_PN1_GR, rUpperLowerFW_OBC_PN1_GR, \
      rLowerUpperFW_OBC_PN1_GR, rUpperUpperFW_OBC_PN1_GR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN1_GR)
    }
}

// interpolation core
#define FOR_FW_OBC_PN1_B_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN1_B_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER_B, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN_B, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_B, 1) \


// interpolation log
#define FOR_FW_OBC_PN1_B_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN1_B_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN_B) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_B) \


MVOID Smooth_FW_OBC_PN1_B(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1b_Param const& rUpperLowerFW_OBC_PN1_B,
    isp_fwobcpn1b_Param const& rLowerLowerFW_OBC_PN1_B,
    isp_fwobcpn1b_Param const& rUpperUpperFW_OBC_PN1_B,
    isp_fwobcpn1b_Param const& rLowerUpperFW_OBC_PN1_B,
    isp_fwobcpn1b_Param& rSmoothFW_OBC_PN1_B) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN1_B settings for upper ISO, lower Zoom
    // FW_OBC_PN1_B settings for lower ISO, lower Zoom
    // FW_OBC_PN1_B settings for upper ISO, upper Zoom
    // FW_OBC_PN1_B settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN1_B =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn1b.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN1_B,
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

    FOR_FW_OBC_PN1_B_ELEMENTS_INTPL(rSmoothFW_OBC_PN1_B, \
      rLowerLowerFW_OBC_PN1_B, rUpperLowerFW_OBC_PN1_B, \
      rLowerUpperFW_OBC_PN1_B, rUpperUpperFW_OBC_PN1_B, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN1_B != 0) {
    FOR_FW_OBC_PN1_B_ELEMENTS_LOG(rSmoothFW_OBC_PN1_B, \
      rLowerLowerFW_OBC_PN1_B, rUpperLowerFW_OBC_PN1_B, \
      rLowerUpperFW_OBC_PN1_B, rUpperUpperFW_OBC_PN1_B, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN1_B)
    }
}

// interpolation core
#define FOR_FW_OBC_PN2_R_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_R_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN_R, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_EN, 1) \


// interpolation log
#define FOR_FW_OBC_PN2_R_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_R_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN_R) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_EN) \


MVOID Smooth_FW_OBC_PN2_R(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2r_Param const& rUpperLowerFW_OBC_PN2_R,
    isp_fwobcpn2r_Param const& rLowerLowerFW_OBC_PN2_R,
    isp_fwobcpn2r_Param const& rUpperUpperFW_OBC_PN2_R,
    isp_fwobcpn2r_Param const& rLowerUpperFW_OBC_PN2_R,
    isp_fwobcpn2r_Param& rSmoothFW_OBC_PN2_R) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN2_R settings for upper ISO, lower Zoom
    // FW_OBC_PN2_R settings for lower ISO, lower Zoom
    // FW_OBC_PN2_R settings for upper ISO, upper Zoom
    // FW_OBC_PN2_R settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN2_R =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn2r.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN2_R,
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

    FOR_FW_OBC_PN2_R_ELEMENTS_INTPL(rSmoothFW_OBC_PN2_R, \
      rLowerLowerFW_OBC_PN2_R, rUpperLowerFW_OBC_PN2_R, \
      rLowerUpperFW_OBC_PN2_R, rUpperUpperFW_OBC_PN2_R, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN2_R != 0) {
    FOR_FW_OBC_PN2_R_ELEMENTS_LOG(rSmoothFW_OBC_PN2_R, \
      rLowerLowerFW_OBC_PN2_R, rUpperLowerFW_OBC_PN2_R, \
      rLowerUpperFW_OBC_PN2_R, rUpperUpperFW_OBC_PN2_R, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN2_R)
    }
}

// interpolation core
#define FOR_FW_OBC_PN2_GB_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GB_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER_GB, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN_GB, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_GB, 1) \


// interpolation log
#define FOR_FW_OBC_PN2_GB_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GB_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN_GB) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_GB) \


MVOID Smooth_FW_OBC_PN2_GB(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2gb_Param const& rUpperLowerFW_OBC_PN2_GB,
    isp_fwobcpn2gb_Param const& rLowerLowerFW_OBC_PN2_GB,
    isp_fwobcpn2gb_Param const& rUpperUpperFW_OBC_PN2_GB,
    isp_fwobcpn2gb_Param const& rLowerUpperFW_OBC_PN2_GB,
    isp_fwobcpn2gb_Param& rSmoothFW_OBC_PN2_GB) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN2_GB settings for upper ISO, lower Zoom
    // FW_OBC_PN2_GB settings for lower ISO, lower Zoom
    // FW_OBC_PN2_GB settings for upper ISO, upper Zoom
    // FW_OBC_PN2_GB settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN2_GB =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn2gb.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN2_GB,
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

    FOR_FW_OBC_PN2_GB_ELEMENTS_INTPL(rSmoothFW_OBC_PN2_GB, \
      rLowerLowerFW_OBC_PN2_GB, rUpperLowerFW_OBC_PN2_GB, \
      rLowerUpperFW_OBC_PN2_GB, rUpperUpperFW_OBC_PN2_GB, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN2_GB != 0) {
    FOR_FW_OBC_PN2_GB_ELEMENTS_LOG(rSmoothFW_OBC_PN2_GB, \
      rLowerLowerFW_OBC_PN2_GB, rUpperLowerFW_OBC_PN2_GB, \
      rLowerUpperFW_OBC_PN2_GB, rUpperUpperFW_OBC_PN2_GB, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN2_GB)
    }
}

// interpolation core
#define FOR_FW_OBC_PN2_GR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_GR_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER_GR, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN_GR, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_GR, 1) \


// interpolation log
#define FOR_FW_OBC_PN2_GR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_GR_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN_GR) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_GR) \


MVOID Smooth_FW_OBC_PN2_GR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2gr_Param const& rUpperLowerFW_OBC_PN2_GR,
    isp_fwobcpn2gr_Param const& rLowerLowerFW_OBC_PN2_GR,
    isp_fwobcpn2gr_Param const& rUpperUpperFW_OBC_PN2_GR,
    isp_fwobcpn2gr_Param const& rLowerUpperFW_OBC_PN2_GR,
    isp_fwobcpn2gr_Param& rSmoothFW_OBC_PN2_GR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN2_GR settings for upper ISO, lower Zoom
    // FW_OBC_PN2_GR settings for lower ISO, lower Zoom
    // FW_OBC_PN2_GR settings for upper ISO, upper Zoom
    // FW_OBC_PN2_GR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN2_GR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn2gr.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN2_GR,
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

    FOR_FW_OBC_PN2_GR_ELEMENTS_INTPL(rSmoothFW_OBC_PN2_GR, \
      rLowerLowerFW_OBC_PN2_GR, rUpperLowerFW_OBC_PN2_GR, \
      rLowerUpperFW_OBC_PN2_GR, rUpperUpperFW_OBC_PN2_GR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN2_GR != 0) {
    FOR_FW_OBC_PN2_GR_ELEMENTS_LOG(rSmoothFW_OBC_PN2_GR, \
      rLowerLowerFW_OBC_PN2_GR, rUpperLowerFW_OBC_PN2_GR, \
      rLowerUpperFW_OBC_PN2_GR, rUpperUpperFW_OBC_PN2_GR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN2_GR)
    }
}

// interpolation core
#define FOR_FW_OBC_PN2_B_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN2_B_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER_B, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN_B, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_B, 1) \


// interpolation log
#define FOR_FW_OBC_PN2_B_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN2_B_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN_B) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_B) \


MVOID Smooth_FW_OBC_PN2_B(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2b_Param const& rUpperLowerFW_OBC_PN2_B,
    isp_fwobcpn2b_Param const& rLowerLowerFW_OBC_PN2_B,
    isp_fwobcpn2b_Param const& rUpperUpperFW_OBC_PN2_B,
    isp_fwobcpn2b_Param const& rLowerUpperFW_OBC_PN2_B,
    isp_fwobcpn2b_Param& rSmoothFW_OBC_PN2_B) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN2_B settings for upper ISO, lower Zoom
    // FW_OBC_PN2_B settings for lower ISO, lower Zoom
    // FW_OBC_PN2_B settings for upper ISO, upper Zoom
    // FW_OBC_PN2_B settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN2_B =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn2b.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN2_B,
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

    FOR_FW_OBC_PN2_B_ELEMENTS_INTPL(rSmoothFW_OBC_PN2_B, \
      rLowerLowerFW_OBC_PN2_B, rUpperLowerFW_OBC_PN2_B, \
      rLowerUpperFW_OBC_PN2_B, rUpperUpperFW_OBC_PN2_B, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN2_B != 0) {
    FOR_FW_OBC_PN2_B_ELEMENTS_LOG(rSmoothFW_OBC_PN2_B, \
      rLowerLowerFW_OBC_PN2_B, rUpperLowerFW_OBC_PN2_B, \
      rLowerUpperFW_OBC_PN2_B, rUpperUpperFW_OBC_PN2_B, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN2_B)
    }
}

// interpolation core
#define FOR_FW_OBC_PN3_R_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_R_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN_R, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_EN, 1) \


// interpolation log
#define FOR_FW_OBC_PN3_R_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_R_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN_R) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_EN) \


MVOID Smooth_FW_OBC_PN3_R(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3r_Param const& rUpperLowerFW_OBC_PN3_R,
    isp_fwobcpn3r_Param const& rLowerLowerFW_OBC_PN3_R,
    isp_fwobcpn3r_Param const& rUpperUpperFW_OBC_PN3_R,
    isp_fwobcpn3r_Param const& rLowerUpperFW_OBC_PN3_R,
    isp_fwobcpn3r_Param& rSmoothFW_OBC_PN3_R) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN3_R settings for upper ISO, lower Zoom
    // FW_OBC_PN3_R settings for lower ISO, lower Zoom
    // FW_OBC_PN3_R settings for upper ISO, upper Zoom
    // FW_OBC_PN3_R settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN3_R =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn3r.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN3_R,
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

    FOR_FW_OBC_PN3_R_ELEMENTS_INTPL(rSmoothFW_OBC_PN3_R, \
      rLowerLowerFW_OBC_PN3_R, rUpperLowerFW_OBC_PN3_R, \
      rLowerUpperFW_OBC_PN3_R, rUpperUpperFW_OBC_PN3_R, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN3_R != 0) {
    FOR_FW_OBC_PN3_R_ELEMENTS_LOG(rSmoothFW_OBC_PN3_R, \
      rLowerLowerFW_OBC_PN3_R, rUpperLowerFW_OBC_PN3_R, \
      rLowerUpperFW_OBC_PN3_R, rUpperUpperFW_OBC_PN3_R, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN3_R)
    }
}

// interpolation core
#define FOR_FW_OBC_PN3_GB_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GB_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER_GB, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN_GB, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_GB, 1) \


// interpolation log
#define FOR_FW_OBC_PN3_GB_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GB_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN_GB) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_GB) \


MVOID Smooth_FW_OBC_PN3_GB(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3gb_Param const& rUpperLowerFW_OBC_PN3_GB,
    isp_fwobcpn3gb_Param const& rLowerLowerFW_OBC_PN3_GB,
    isp_fwobcpn3gb_Param const& rUpperUpperFW_OBC_PN3_GB,
    isp_fwobcpn3gb_Param const& rLowerUpperFW_OBC_PN3_GB,
    isp_fwobcpn3gb_Param& rSmoothFW_OBC_PN3_GB) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN3_GB settings for upper ISO, lower Zoom
    // FW_OBC_PN3_GB settings for lower ISO, lower Zoom
    // FW_OBC_PN3_GB settings for upper ISO, upper Zoom
    // FW_OBC_PN3_GB settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN3_GB =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn3gb.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN3_GB,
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

    FOR_FW_OBC_PN3_GB_ELEMENTS_INTPL(rSmoothFW_OBC_PN3_GB, \
      rLowerLowerFW_OBC_PN3_GB, rUpperLowerFW_OBC_PN3_GB, \
      rLowerUpperFW_OBC_PN3_GB, rUpperUpperFW_OBC_PN3_GB, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN3_GB != 0) {
    FOR_FW_OBC_PN3_GB_ELEMENTS_LOG(rSmoothFW_OBC_PN3_GB, \
      rLowerLowerFW_OBC_PN3_GB, rUpperLowerFW_OBC_PN3_GB, \
      rLowerUpperFW_OBC_PN3_GB, rUpperUpperFW_OBC_PN3_GB, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN3_GB)
    }
}

// interpolation core
#define FOR_FW_OBC_PN3_GR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_GR_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER_GR, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN_GR, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_GR, 1) \


// interpolation log
#define FOR_FW_OBC_PN3_GR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_GR_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN_GR) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_GR) \


MVOID Smooth_FW_OBC_PN3_GR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3gr_Param const& rUpperLowerFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rLowerLowerFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rUpperUpperFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param const& rLowerUpperFW_OBC_PN3_GR,
    isp_fwobcpn3gr_Param& rSmoothFW_OBC_PN3_GR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN3_GR settings for upper ISO, lower Zoom
    // FW_OBC_PN3_GR settings for lower ISO, lower Zoom
    // FW_OBC_PN3_GR settings for upper ISO, upper Zoom
    // FW_OBC_PN3_GR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN3_GR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn3gr.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN3_GR,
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

    FOR_FW_OBC_PN3_GR_ELEMENTS_INTPL(rSmoothFW_OBC_PN3_GR, \
      rLowerLowerFW_OBC_PN3_GR, rUpperLowerFW_OBC_PN3_GR, \
      rLowerUpperFW_OBC_PN3_GR, rUpperUpperFW_OBC_PN3_GR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN3_GR != 0) {
    FOR_FW_OBC_PN3_GR_ELEMENTS_LOG(rSmoothFW_OBC_PN3_GR, \
      rLowerLowerFW_OBC_PN3_GR, rUpperLowerFW_OBC_PN3_GR, \
      rLowerUpperFW_OBC_PN3_GR, rUpperUpperFW_OBC_PN3_GR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN3_GR)
    }
}

// interpolation core
#define FOR_FW_OBC_PN3_B_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_00, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_10, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_20, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_30, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_01, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_11, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_21, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_31, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_02, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_12, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_22, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_32, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_03, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_13, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_23, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_33, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_04, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_14, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_24, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, FW_OBC_PN3_B_34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER_B, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN_B, 1) \
  DEC_1D_FLOT_CAL(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_B, 1) \


// interpolation log
#define FOR_FW_OBC_PN3_B_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_00) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_10) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_20) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_30) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_01) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_11) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_21) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_31) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_02) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_12) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_22) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_32) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_03) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_13) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_23) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_33) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_04) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_14) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_24) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, FW_OBC_PN3_B_34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN_B) \
  DEC_1D_FLOT_LOG(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_B) \


MVOID Smooth_FW_OBC_PN3_B(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3b_Param const& rUpperLowerFW_OBC_PN3_B,
    isp_fwobcpn3b_Param const& rLowerLowerFW_OBC_PN3_B,
    isp_fwobcpn3b_Param const& rUpperUpperFW_OBC_PN3_B,
    isp_fwobcpn3b_Param const& rLowerUpperFW_OBC_PN3_B,
    isp_fwobcpn3b_Param& rSmoothFW_OBC_PN3_B) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN3_B settings for upper ISO, lower Zoom
    // FW_OBC_PN3_B settings for lower ISO, lower Zoom
    // FW_OBC_PN3_B settings for upper ISO, upper Zoom
    // FW_OBC_PN3_B settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN3_B =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn3b.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN3_B,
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

    FOR_FW_OBC_PN3_B_ELEMENTS_INTPL(rSmoothFW_OBC_PN3_B, \
      rLowerLowerFW_OBC_PN3_B, rUpperLowerFW_OBC_PN3_B, \
      rLowerUpperFW_OBC_PN3_B, rUpperUpperFW_OBC_PN3_B, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN3_B != 0) {
    FOR_FW_OBC_PN3_B_ELEMENTS_LOG(rSmoothFW_OBC_PN3_B, \
      rLowerLowerFW_OBC_PN3_B, rUpperLowerFW_OBC_PN3_B, \
      rLowerUpperFW_OBC_PN3_B, rUpperUpperFW_OBC_PN3_B, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_FW_OBC_PN3_B)
    }
}

// interpolation core
#define FOR_OBC_OFST_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_R, 0, 4194304) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_GR, 0, 4194304) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_GB, 0, 4194304) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_B, 0, 4194304) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_SH_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_FRA_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_SH_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_FRA_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_SH_GR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_FRA_GR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_SH_GB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_FRA_GB, 0) \


// interpolation log
#define FOR_OBC_OFST_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_SH_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_FRA_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_SH_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_FRA_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_SH_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_FRA_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_SH_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_FRA_GB) \


MVOID Smooth_OBC_OFST(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_obcofst_Param const& rUpperLowerOBC_OFST,
    isp_obcofst_Param const& rLowerLowerOBC_OFST,
    isp_obcofst_Param const& rUpperUpperOBC_OFST,
    isp_obcofst_Param const& rLowerUpperOBC_OFST,
    isp_obcofst_Param& rSmoothOBC_OFST) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // OBC_OFST settings for upper ISO, lower Zoom
    // OBC_OFST settings for lower ISO, lower Zoom
    // OBC_OFST settings for upper ISO, upper Zoom
    // OBC_OFST settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_OBC_OFST =
      mtk::isphal::GET_PROP("vendor.debug.smooth_obcofst.enable", 0);

    INTER_LOG_IF(DB_enable_OBC_OFST,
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

    FOR_OBC_OFST_ELEMENTS_INTPL(rSmoothOBC_OFST, \
      rLowerLowerOBC_OFST, rUpperLowerOBC_OFST, \
      rLowerUpperOBC_OFST, rUpperUpperOBC_OFST, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_OBC_OFST != 0) {
    FOR_OBC_OFST_ELEMENTS_LOG(rSmoothOBC_OFST, \
      rLowerLowerOBC_OFST, rUpperLowerOBC_OFST, \
      rLowerUpperOBC_OFST, rUpperUpperOBC_OFST, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_OBC_OFST)
    }
}

// interpolation core
#define FOR_OBC_GRAY_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_DBS_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_POSTTUNE_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_LUMA_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_GRAY_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_BLD_MXRT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_BLD_LOW, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_BLD_SLP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_SW_GRAY_SYNC, 0) \


// interpolation log
#define FOR_OBC_GRAY_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_DBS_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_POSTTUNE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_LUMA_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_GRAY_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_BLD_MXRT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_BLD_LOW) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_BLD_SLP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_SW_GRAY_SYNC) \


MVOID Smooth_OBC_GRAY(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_obcgray_Param const& rUpperLowerOBC_GRAY,
    isp_obcgray_Param const& rLowerLowerOBC_GRAY,
    isp_obcgray_Param const& rUpperUpperOBC_GRAY,
    isp_obcgray_Param const& rLowerUpperOBC_GRAY,
    isp_obcgray_Param& rSmoothOBC_GRAY) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // OBC_GRAY settings for upper ISO, lower Zoom
    // OBC_GRAY settings for lower ISO, lower Zoom
    // OBC_GRAY settings for upper ISO, upper Zoom
    // OBC_GRAY settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_OBC_GRAY =
      mtk::isphal::GET_PROP("vendor.debug.smooth_obcgray.enable", 0);

    INTER_LOG_IF(DB_enable_OBC_GRAY,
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

    FOR_OBC_GRAY_ELEMENTS_INTPL(rSmoothOBC_GRAY, \
      rLowerLowerOBC_GRAY, rUpperLowerOBC_GRAY, \
      rLowerUpperOBC_GRAY, rUpperUpperOBC_GRAY, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_OBC_GRAY != 0) {
    FOR_OBC_GRAY_ELEMENTS_LOG(rSmoothOBC_GRAY, \
      rLowerLowerOBC_GRAY, rUpperLowerOBC_GRAY, \
      rLowerUpperOBC_GRAY, rUpperUpperOBC_GRAY, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_OBC_GRAY)
    }
}
