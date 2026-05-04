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
#ifndef FW_OBC_USE_META_BUFFER
  #define FOR_FW_OBC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_EN, 1) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN1_COMP_R, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN1_COMP_GR, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN1_COMP_GB, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN1_COMP_B, 1, 1073741824) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_COMP_BIT, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_EN, 1) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN2_COMP_R, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN2_COMP_GR, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN2_COMP_GB, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN2_COMP_B, 1, 1073741824) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_COMP_BIT, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_EN, 1) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN3_COMP_R, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN3_COMP_GR, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN3_COMP_GB, 1, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, FW_OBC_PN3_COMP_B, 1, 1073741824) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_COMP_BIT, 1) \

#else
  #define FOR_FW_OBC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_OBC_PN1_EN, FW_OBC_PN1_EN, 1) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_COMP_R, FW_OBC_PN1_COMP_R, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_COMP_GR, FW_OBC_PN1_COMP_GR, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_COMP_GB, FW_OBC_PN1_COMP_GB, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_COMP_B, FW_OBC_PN1_COMP_B, 1, 1073741824) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_CALIB_BIT, FW_OBC_PN1_COMP_BIT, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_OBC_PN2_EN, FW_OBC_PN2_EN, 1) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_COMP_R, FW_OBC_PN2_COMP_R, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_COMP_GR, FW_OBC_PN2_COMP_GR, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_COMP_GB, FW_OBC_PN2_COMP_GB, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_COMP_B, FW_OBC_PN2_COMP_B, 1, 1073741824) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_CALIB_BIT, FW_OBC_PN2_COMP_BIT, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_OBC_PN3_EN, FW_OBC_PN3_EN, 1) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_COMP_R, FW_OBC_PN3_COMP_R, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_COMP_GR, FW_OBC_PN3_COMP_GR, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_COMP_GB, FW_OBC_PN3_COMP_GB, 1, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_COMP_B, FW_OBC_PN3_COMP_B, 1, 1073741824) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_CALIB_BIT, FW_OBC_PN3_COMP_BIT, 1) \

#endif

// interpolation log
#ifndef FW_OBC_USE_META_BUFFER
  #define FOR_FW_OBC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_COMP_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_COMP_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_COMP_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_COMP_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_COMP_BIT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_COMP_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_COMP_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_COMP_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_COMP_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_COMP_BIT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_COMP_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_COMP_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_COMP_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_COMP_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_COMP_BIT) \

#else
  #define FOR_FW_OBC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_EN, FW_OBC_PN1_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_COMP_R, FW_OBC_PN1_COMP_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_COMP_GR, FW_OBC_PN1_COMP_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_COMP_GB, FW_OBC_PN1_COMP_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_COMP_B, FW_OBC_PN1_COMP_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_CALIB_BIT, FW_OBC_PN1_COMP_BIT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_EN, FW_OBC_PN2_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_COMP_R, FW_OBC_PN2_COMP_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_COMP_GR, FW_OBC_PN2_COMP_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_COMP_GB, FW_OBC_PN2_COMP_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_COMP_B, FW_OBC_PN2_COMP_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_CALIB_BIT, FW_OBC_PN2_COMP_BIT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_EN, FW_OBC_PN3_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_COMP_R, FW_OBC_PN3_COMP_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_COMP_GR, FW_OBC_PN3_COMP_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_COMP_GB, FW_OBC_PN3_COMP_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_COMP_B, FW_OBC_PN3_COMP_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_CALIB_BIT, FW_OBC_PN3_COMP_BIT) \

#endif

template <class T>
MVOID Smooth_FW_OBC(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobc_Param const& rUpperLowerFW_OBC,
    isp_fwobc_Param const& rLowerLowerFW_OBC,
    isp_fwobc_Param const& rUpperUpperFW_OBC,
    isp_fwobc_Param const& rLowerUpperFW_OBC,
    T& rSmoothFW_OBC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC settings for upper ISO, lower Zoom
    // FW_OBC settings for lower ISO, lower Zoom
    // FW_OBC settings for upper ISO, upper Zoom
    // FW_OBC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobc.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC,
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

    FOR_FW_OBC_ELEMENTS_INTPL(rSmoothFW_OBC, \
      rLowerLowerFW_OBC, rUpperLowerFW_OBC, \
      rLowerUpperFW_OBC, rUpperUpperFW_OBC, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC != 0) {
      FOR_FW_OBC_ELEMENTS_LOG(rSmoothFW_OBC, \
        rLowerLowerFW_OBC, rUpperLowerFW_OBC, \
        rLowerUpperFW_OBC, rUpperUpperFW_OBC, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_OBC)
    }
}

// interpolation core
#ifndef FW_OBC_PN1_USE_META_BUFFER
  #define FOR_FW_OBC_PN1_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_CALIB_BIT, 1) \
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
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_MAX_SHUTTER, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_MAX_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_MAX_OFFSET_GR, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_MAX_OFFSET_GB, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN1_MAX_OFFSET_B, 1) \

#else
  #define FOR_FW_OBC_PN1_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_CALIB_BIT, FW_OBC_PN1_CALIB_BIT, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_00, FW_OBC_PN1_R_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_10, FW_OBC_PN1_R_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_20, FW_OBC_PN1_R_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_30, FW_OBC_PN1_R_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_01, FW_OBC_PN1_R_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_11, FW_OBC_PN1_R_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_21, FW_OBC_PN1_R_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_31, FW_OBC_PN1_R_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_02, FW_OBC_PN1_R_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_12, FW_OBC_PN1_R_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_22, FW_OBC_PN1_R_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_32, FW_OBC_PN1_R_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_03, FW_OBC_PN1_R_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_13, FW_OBC_PN1_R_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_23, FW_OBC_PN1_R_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_33, FW_OBC_PN1_R_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_04, FW_OBC_PN1_R_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_14, FW_OBC_PN1_R_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_24, FW_OBC_PN1_R_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_R_34, FW_OBC_PN1_R_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_00, FW_OBC_PN1_GR_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_10, FW_OBC_PN1_GR_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_20, FW_OBC_PN1_GR_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_30, FW_OBC_PN1_GR_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_01, FW_OBC_PN1_GR_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_11, FW_OBC_PN1_GR_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_21, FW_OBC_PN1_GR_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_31, FW_OBC_PN1_GR_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_02, FW_OBC_PN1_GR_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_12, FW_OBC_PN1_GR_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_22, FW_OBC_PN1_GR_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_32, FW_OBC_PN1_GR_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_03, FW_OBC_PN1_GR_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_13, FW_OBC_PN1_GR_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_23, FW_OBC_PN1_GR_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_33, FW_OBC_PN1_GR_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_04, FW_OBC_PN1_GR_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_14, FW_OBC_PN1_GR_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_24, FW_OBC_PN1_GR_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GR_34, FW_OBC_PN1_GR_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_00, FW_OBC_PN1_GB_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_10, FW_OBC_PN1_GB_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_20, FW_OBC_PN1_GB_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_30, FW_OBC_PN1_GB_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_01, FW_OBC_PN1_GB_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_11, FW_OBC_PN1_GB_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_21, FW_OBC_PN1_GB_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_31, FW_OBC_PN1_GB_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_02, FW_OBC_PN1_GB_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_12, FW_OBC_PN1_GB_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_22, FW_OBC_PN1_GB_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_32, FW_OBC_PN1_GB_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_03, FW_OBC_PN1_GB_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_13, FW_OBC_PN1_GB_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_23, FW_OBC_PN1_GB_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_33, FW_OBC_PN1_GB_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_04, FW_OBC_PN1_GB_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_14, FW_OBC_PN1_GB_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_24, FW_OBC_PN1_GB_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_GB_34, FW_OBC_PN1_GB_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_00, FW_OBC_PN1_B_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_10, FW_OBC_PN1_B_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_20, FW_OBC_PN1_B_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_30, FW_OBC_PN1_B_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_01, FW_OBC_PN1_B_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_11, FW_OBC_PN1_B_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_21, FW_OBC_PN1_B_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_31, FW_OBC_PN1_B_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_02, FW_OBC_PN1_B_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_12, FW_OBC_PN1_B_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_22, FW_OBC_PN1_B_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_32, FW_OBC_PN1_B_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_03, FW_OBC_PN1_B_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_13, FW_OBC_PN1_B_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_23, FW_OBC_PN1_B_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_33, FW_OBC_PN1_B_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_04, FW_OBC_PN1_B_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_14, FW_OBC_PN1_B_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_24, FW_OBC_PN1_B_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_B_34, FW_OBC_PN1_B_34, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER, FW_OBC_PN1_MAX_SHUTTER, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN, FW_OBC_PN1_MAX_GAIN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_R, FW_OBC_PN1_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_GR, FW_OBC_PN1_MAX_OFFSET_GR, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_GB, FW_OBC_PN1_MAX_OFFSET_GB, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_B, FW_OBC_PN1_MAX_OFFSET_B, 1) \

#endif

// interpolation log
#ifndef FW_OBC_PN1_USE_META_BUFFER
  #define FOR_FW_OBC_PN1_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_CALIB_BIT) \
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
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_MAX_SHUTTER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_MAX_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_MAX_OFFSET_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_MAX_OFFSET_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN1_MAX_OFFSET_B) \

#else
  #define FOR_FW_OBC_PN1_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_CALIB_BIT, FW_OBC_PN1_CALIB_BIT) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_00, FW_OBC_PN1_R_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_10, FW_OBC_PN1_R_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_20, FW_OBC_PN1_R_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_30, FW_OBC_PN1_R_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_01, FW_OBC_PN1_R_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_11, FW_OBC_PN1_R_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_21, FW_OBC_PN1_R_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_31, FW_OBC_PN1_R_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_02, FW_OBC_PN1_R_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_12, FW_OBC_PN1_R_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_22, FW_OBC_PN1_R_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_32, FW_OBC_PN1_R_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_03, FW_OBC_PN1_R_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_13, FW_OBC_PN1_R_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_23, FW_OBC_PN1_R_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_33, FW_OBC_PN1_R_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_04, FW_OBC_PN1_R_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_14, FW_OBC_PN1_R_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_24, FW_OBC_PN1_R_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_R_34, FW_OBC_PN1_R_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_00, FW_OBC_PN1_GR_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_10, FW_OBC_PN1_GR_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_20, FW_OBC_PN1_GR_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_30, FW_OBC_PN1_GR_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_01, FW_OBC_PN1_GR_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_11, FW_OBC_PN1_GR_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_21, FW_OBC_PN1_GR_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_31, FW_OBC_PN1_GR_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_02, FW_OBC_PN1_GR_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_12, FW_OBC_PN1_GR_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_22, FW_OBC_PN1_GR_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_32, FW_OBC_PN1_GR_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_03, FW_OBC_PN1_GR_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_13, FW_OBC_PN1_GR_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_23, FW_OBC_PN1_GR_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_33, FW_OBC_PN1_GR_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_04, FW_OBC_PN1_GR_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_14, FW_OBC_PN1_GR_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_24, FW_OBC_PN1_GR_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GR_34, FW_OBC_PN1_GR_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_00, FW_OBC_PN1_GB_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_10, FW_OBC_PN1_GB_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_20, FW_OBC_PN1_GB_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_30, FW_OBC_PN1_GB_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_01, FW_OBC_PN1_GB_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_11, FW_OBC_PN1_GB_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_21, FW_OBC_PN1_GB_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_31, FW_OBC_PN1_GB_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_02, FW_OBC_PN1_GB_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_12, FW_OBC_PN1_GB_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_22, FW_OBC_PN1_GB_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_32, FW_OBC_PN1_GB_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_03, FW_OBC_PN1_GB_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_13, FW_OBC_PN1_GB_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_23, FW_OBC_PN1_GB_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_33, FW_OBC_PN1_GB_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_04, FW_OBC_PN1_GB_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_14, FW_OBC_PN1_GB_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_24, FW_OBC_PN1_GB_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_GB_34, FW_OBC_PN1_GB_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_00, FW_OBC_PN1_B_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_10, FW_OBC_PN1_B_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_20, FW_OBC_PN1_B_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_30, FW_OBC_PN1_B_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_01, FW_OBC_PN1_B_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_11, FW_OBC_PN1_B_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_21, FW_OBC_PN1_B_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_31, FW_OBC_PN1_B_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_02, FW_OBC_PN1_B_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_12, FW_OBC_PN1_B_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_22, FW_OBC_PN1_B_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_32, FW_OBC_PN1_B_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_03, FW_OBC_PN1_B_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_13, FW_OBC_PN1_B_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_23, FW_OBC_PN1_B_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_33, FW_OBC_PN1_B_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_04, FW_OBC_PN1_B_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_14, FW_OBC_PN1_B_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_24, FW_OBC_PN1_B_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN1_B_34, FW_OBC_PN1_B_34) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_SHUTTER, FW_OBC_PN1_MAX_SHUTTER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_GAIN, FW_OBC_PN1_MAX_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_R, FW_OBC_PN1_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_GR, FW_OBC_PN1_MAX_OFFSET_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_GB, FW_OBC_PN1_MAX_OFFSET_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN1_MAX_OFFSET_B, FW_OBC_PN1_MAX_OFFSET_B) \

#endif

template <class T>
MVOID Smooth_FW_OBC_PN1(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1_Param const& rUpperLowerFW_OBC_PN1,
    isp_fwobcpn1_Param const& rLowerLowerFW_OBC_PN1,
    isp_fwobcpn1_Param const& rUpperUpperFW_OBC_PN1,
    isp_fwobcpn1_Param const& rLowerUpperFW_OBC_PN1,
    T& rSmoothFW_OBC_PN1) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN1 settings for upper ISO, lower Zoom
    // FW_OBC_PN1 settings for lower ISO, lower Zoom
    // FW_OBC_PN1 settings for upper ISO, upper Zoom
    // FW_OBC_PN1 settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN1 =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn1.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN1,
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

    FOR_FW_OBC_PN1_ELEMENTS_INTPL(rSmoothFW_OBC_PN1, \
      rLowerLowerFW_OBC_PN1, rUpperLowerFW_OBC_PN1, \
      rLowerUpperFW_OBC_PN1, rUpperUpperFW_OBC_PN1, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN1 != 0) {
      FOR_FW_OBC_PN1_ELEMENTS_LOG(rSmoothFW_OBC_PN1, \
        rLowerLowerFW_OBC_PN1, rUpperLowerFW_OBC_PN1, \
        rLowerUpperFW_OBC_PN1, rUpperUpperFW_OBC_PN1, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_OBC_PN1)
    }
}

// interpolation core
#ifndef FW_OBC_PN2_USE_META_BUFFER
  #define FOR_FW_OBC_PN2_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_CALIB_BIT, 1) \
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
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_MAX_SHUTTER, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_MAX_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_MAX_OFFSET_GR, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_MAX_OFFSET_GB, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN2_MAX_OFFSET_B, 1) \

#else
  #define FOR_FW_OBC_PN2_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_CALIB_BIT, FW_OBC_PN2_CALIB_BIT, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_00, FW_OBC_PN2_R_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_10, FW_OBC_PN2_R_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_20, FW_OBC_PN2_R_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_30, FW_OBC_PN2_R_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_01, FW_OBC_PN2_R_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_11, FW_OBC_PN2_R_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_21, FW_OBC_PN2_R_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_31, FW_OBC_PN2_R_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_02, FW_OBC_PN2_R_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_12, FW_OBC_PN2_R_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_22, FW_OBC_PN2_R_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_32, FW_OBC_PN2_R_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_03, FW_OBC_PN2_R_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_13, FW_OBC_PN2_R_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_23, FW_OBC_PN2_R_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_33, FW_OBC_PN2_R_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_04, FW_OBC_PN2_R_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_14, FW_OBC_PN2_R_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_24, FW_OBC_PN2_R_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_R_34, FW_OBC_PN2_R_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_00, FW_OBC_PN2_GR_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_10, FW_OBC_PN2_GR_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_20, FW_OBC_PN2_GR_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_30, FW_OBC_PN2_GR_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_01, FW_OBC_PN2_GR_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_11, FW_OBC_PN2_GR_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_21, FW_OBC_PN2_GR_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_31, FW_OBC_PN2_GR_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_02, FW_OBC_PN2_GR_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_12, FW_OBC_PN2_GR_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_22, FW_OBC_PN2_GR_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_32, FW_OBC_PN2_GR_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_03, FW_OBC_PN2_GR_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_13, FW_OBC_PN2_GR_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_23, FW_OBC_PN2_GR_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_33, FW_OBC_PN2_GR_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_04, FW_OBC_PN2_GR_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_14, FW_OBC_PN2_GR_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_24, FW_OBC_PN2_GR_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GR_34, FW_OBC_PN2_GR_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_00, FW_OBC_PN2_GB_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_10, FW_OBC_PN2_GB_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_20, FW_OBC_PN2_GB_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_30, FW_OBC_PN2_GB_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_01, FW_OBC_PN2_GB_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_11, FW_OBC_PN2_GB_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_21, FW_OBC_PN2_GB_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_31, FW_OBC_PN2_GB_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_02, FW_OBC_PN2_GB_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_12, FW_OBC_PN2_GB_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_22, FW_OBC_PN2_GB_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_32, FW_OBC_PN2_GB_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_03, FW_OBC_PN2_GB_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_13, FW_OBC_PN2_GB_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_23, FW_OBC_PN2_GB_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_33, FW_OBC_PN2_GB_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_04, FW_OBC_PN2_GB_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_14, FW_OBC_PN2_GB_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_24, FW_OBC_PN2_GB_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_GB_34, FW_OBC_PN2_GB_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_00, FW_OBC_PN2_B_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_10, FW_OBC_PN2_B_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_20, FW_OBC_PN2_B_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_30, FW_OBC_PN2_B_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_01, FW_OBC_PN2_B_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_11, FW_OBC_PN2_B_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_21, FW_OBC_PN2_B_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_31, FW_OBC_PN2_B_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_02, FW_OBC_PN2_B_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_12, FW_OBC_PN2_B_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_22, FW_OBC_PN2_B_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_32, FW_OBC_PN2_B_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_03, FW_OBC_PN2_B_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_13, FW_OBC_PN2_B_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_23, FW_OBC_PN2_B_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_33, FW_OBC_PN2_B_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_04, FW_OBC_PN2_B_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_14, FW_OBC_PN2_B_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_24, FW_OBC_PN2_B_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_B_34, FW_OBC_PN2_B_34, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER, FW_OBC_PN2_MAX_SHUTTER, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN, FW_OBC_PN2_MAX_GAIN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_R, FW_OBC_PN2_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_GR, FW_OBC_PN2_MAX_OFFSET_GR, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_GB, FW_OBC_PN2_MAX_OFFSET_GB, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_B, FW_OBC_PN2_MAX_OFFSET_B, 1) \

#endif

// interpolation log
#ifndef FW_OBC_PN2_USE_META_BUFFER
  #define FOR_FW_OBC_PN2_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_CALIB_BIT) \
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
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_MAX_SHUTTER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_MAX_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_MAX_OFFSET_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_MAX_OFFSET_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN2_MAX_OFFSET_B) \

#else
  #define FOR_FW_OBC_PN2_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_CALIB_BIT, FW_OBC_PN2_CALIB_BIT) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_00, FW_OBC_PN2_R_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_10, FW_OBC_PN2_R_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_20, FW_OBC_PN2_R_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_30, FW_OBC_PN2_R_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_01, FW_OBC_PN2_R_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_11, FW_OBC_PN2_R_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_21, FW_OBC_PN2_R_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_31, FW_OBC_PN2_R_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_02, FW_OBC_PN2_R_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_12, FW_OBC_PN2_R_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_22, FW_OBC_PN2_R_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_32, FW_OBC_PN2_R_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_03, FW_OBC_PN2_R_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_13, FW_OBC_PN2_R_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_23, FW_OBC_PN2_R_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_33, FW_OBC_PN2_R_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_04, FW_OBC_PN2_R_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_14, FW_OBC_PN2_R_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_24, FW_OBC_PN2_R_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_R_34, FW_OBC_PN2_R_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_00, FW_OBC_PN2_GR_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_10, FW_OBC_PN2_GR_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_20, FW_OBC_PN2_GR_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_30, FW_OBC_PN2_GR_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_01, FW_OBC_PN2_GR_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_11, FW_OBC_PN2_GR_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_21, FW_OBC_PN2_GR_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_31, FW_OBC_PN2_GR_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_02, FW_OBC_PN2_GR_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_12, FW_OBC_PN2_GR_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_22, FW_OBC_PN2_GR_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_32, FW_OBC_PN2_GR_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_03, FW_OBC_PN2_GR_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_13, FW_OBC_PN2_GR_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_23, FW_OBC_PN2_GR_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_33, FW_OBC_PN2_GR_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_04, FW_OBC_PN2_GR_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_14, FW_OBC_PN2_GR_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_24, FW_OBC_PN2_GR_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GR_34, FW_OBC_PN2_GR_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_00, FW_OBC_PN2_GB_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_10, FW_OBC_PN2_GB_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_20, FW_OBC_PN2_GB_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_30, FW_OBC_PN2_GB_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_01, FW_OBC_PN2_GB_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_11, FW_OBC_PN2_GB_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_21, FW_OBC_PN2_GB_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_31, FW_OBC_PN2_GB_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_02, FW_OBC_PN2_GB_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_12, FW_OBC_PN2_GB_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_22, FW_OBC_PN2_GB_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_32, FW_OBC_PN2_GB_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_03, FW_OBC_PN2_GB_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_13, FW_OBC_PN2_GB_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_23, FW_OBC_PN2_GB_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_33, FW_OBC_PN2_GB_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_04, FW_OBC_PN2_GB_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_14, FW_OBC_PN2_GB_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_24, FW_OBC_PN2_GB_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_GB_34, FW_OBC_PN2_GB_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_00, FW_OBC_PN2_B_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_10, FW_OBC_PN2_B_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_20, FW_OBC_PN2_B_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_30, FW_OBC_PN2_B_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_01, FW_OBC_PN2_B_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_11, FW_OBC_PN2_B_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_21, FW_OBC_PN2_B_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_31, FW_OBC_PN2_B_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_02, FW_OBC_PN2_B_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_12, FW_OBC_PN2_B_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_22, FW_OBC_PN2_B_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_32, FW_OBC_PN2_B_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_03, FW_OBC_PN2_B_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_13, FW_OBC_PN2_B_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_23, FW_OBC_PN2_B_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_33, FW_OBC_PN2_B_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_04, FW_OBC_PN2_B_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_14, FW_OBC_PN2_B_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_24, FW_OBC_PN2_B_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN2_B_34, FW_OBC_PN2_B_34) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_SHUTTER, FW_OBC_PN2_MAX_SHUTTER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_GAIN, FW_OBC_PN2_MAX_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_R, FW_OBC_PN2_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_GR, FW_OBC_PN2_MAX_OFFSET_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_GB, FW_OBC_PN2_MAX_OFFSET_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN2_MAX_OFFSET_B, FW_OBC_PN2_MAX_OFFSET_B) \

#endif

template <class T>
MVOID Smooth_FW_OBC_PN2(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2_Param const& rUpperLowerFW_OBC_PN2,
    isp_fwobcpn2_Param const& rLowerLowerFW_OBC_PN2,
    isp_fwobcpn2_Param const& rUpperUpperFW_OBC_PN2,
    isp_fwobcpn2_Param const& rLowerUpperFW_OBC_PN2,
    T& rSmoothFW_OBC_PN2) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN2 settings for upper ISO, lower Zoom
    // FW_OBC_PN2 settings for lower ISO, lower Zoom
    // FW_OBC_PN2 settings for upper ISO, upper Zoom
    // FW_OBC_PN2 settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN2 =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn2.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN2,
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

    FOR_FW_OBC_PN2_ELEMENTS_INTPL(rSmoothFW_OBC_PN2, \
      rLowerLowerFW_OBC_PN2, rUpperLowerFW_OBC_PN2, \
      rLowerUpperFW_OBC_PN2, rUpperUpperFW_OBC_PN2, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN2 != 0) {
      FOR_FW_OBC_PN2_ELEMENTS_LOG(rSmoothFW_OBC_PN2, \
        rLowerLowerFW_OBC_PN2, rUpperLowerFW_OBC_PN2, \
        rLowerUpperFW_OBC_PN2, rUpperUpperFW_OBC_PN2, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_OBC_PN2)
    }
}

// interpolation core
#ifndef FW_OBC_PN3_USE_META_BUFFER
  #define FOR_FW_OBC_PN3_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_CALIB_BIT, 1) \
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
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_MAX_SHUTTER, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_MAX_GAIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_MAX_OFFSET_GR, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_MAX_OFFSET_GB, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_OBC_PN3_MAX_OFFSET_B, 1) \

#else
  #define FOR_FW_OBC_PN3_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_CALIB_BIT, FW_OBC_PN3_CALIB_BIT, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_00, FW_OBC_PN3_R_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_10, FW_OBC_PN3_R_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_20, FW_OBC_PN3_R_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_30, FW_OBC_PN3_R_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_01, FW_OBC_PN3_R_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_11, FW_OBC_PN3_R_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_21, FW_OBC_PN3_R_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_31, FW_OBC_PN3_R_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_02, FW_OBC_PN3_R_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_12, FW_OBC_PN3_R_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_22, FW_OBC_PN3_R_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_32, FW_OBC_PN3_R_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_03, FW_OBC_PN3_R_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_13, FW_OBC_PN3_R_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_23, FW_OBC_PN3_R_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_33, FW_OBC_PN3_R_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_04, FW_OBC_PN3_R_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_14, FW_OBC_PN3_R_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_24, FW_OBC_PN3_R_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_R_34, FW_OBC_PN3_R_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_00, FW_OBC_PN3_GR_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_10, FW_OBC_PN3_GR_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_20, FW_OBC_PN3_GR_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_30, FW_OBC_PN3_GR_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_01, FW_OBC_PN3_GR_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_11, FW_OBC_PN3_GR_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_21, FW_OBC_PN3_GR_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_31, FW_OBC_PN3_GR_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_02, FW_OBC_PN3_GR_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_12, FW_OBC_PN3_GR_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_22, FW_OBC_PN3_GR_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_32, FW_OBC_PN3_GR_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_03, FW_OBC_PN3_GR_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_13, FW_OBC_PN3_GR_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_23, FW_OBC_PN3_GR_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_33, FW_OBC_PN3_GR_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_04, FW_OBC_PN3_GR_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_14, FW_OBC_PN3_GR_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_24, FW_OBC_PN3_GR_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GR_34, FW_OBC_PN3_GR_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_00, FW_OBC_PN3_GB_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_10, FW_OBC_PN3_GB_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_20, FW_OBC_PN3_GB_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_30, FW_OBC_PN3_GB_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_01, FW_OBC_PN3_GB_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_11, FW_OBC_PN3_GB_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_21, FW_OBC_PN3_GB_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_31, FW_OBC_PN3_GB_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_02, FW_OBC_PN3_GB_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_12, FW_OBC_PN3_GB_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_22, FW_OBC_PN3_GB_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_32, FW_OBC_PN3_GB_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_03, FW_OBC_PN3_GB_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_13, FW_OBC_PN3_GB_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_23, FW_OBC_PN3_GB_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_33, FW_OBC_PN3_GB_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_04, FW_OBC_PN3_GB_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_14, FW_OBC_PN3_GB_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_24, FW_OBC_PN3_GB_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_GB_34, FW_OBC_PN3_GB_34, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_00, FW_OBC_PN3_B_00, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_10, FW_OBC_PN3_B_10, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_20, FW_OBC_PN3_B_20, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_30, FW_OBC_PN3_B_30, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_01, FW_OBC_PN3_B_01, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_11, FW_OBC_PN3_B_11, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_21, FW_OBC_PN3_B_21, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_31, FW_OBC_PN3_B_31, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_02, FW_OBC_PN3_B_02, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_12, FW_OBC_PN3_B_12, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_22, FW_OBC_PN3_B_22, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_32, FW_OBC_PN3_B_32, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_03, FW_OBC_PN3_B_03, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_13, FW_OBC_PN3_B_13, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_23, FW_OBC_PN3_B_23, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_33, FW_OBC_PN3_B_33, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_04, FW_OBC_PN3_B_04, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_14, FW_OBC_PN3_B_14, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_24, FW_OBC_PN3_B_24, 1) \
  DEC_1D_FLOT_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_B_34, FW_OBC_PN3_B_34, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER, FW_OBC_PN3_MAX_SHUTTER, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN, FW_OBC_PN3_MAX_GAIN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_R, FW_OBC_PN3_MAX_OFFSET_R, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_GR, FW_OBC_PN3_MAX_OFFSET_GR, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_GB, FW_OBC_PN3_MAX_OFFSET_GB, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_B, FW_OBC_PN3_MAX_OFFSET_B, 1) \

#endif

// interpolation log
#ifndef FW_OBC_PN3_USE_META_BUFFER
  #define FOR_FW_OBC_PN3_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_CALIB_BIT) \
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
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_MAX_SHUTTER) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_MAX_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_MAX_OFFSET_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_MAX_OFFSET_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_OBC_PN3_MAX_OFFSET_B) \

#else
  #define FOR_FW_OBC_PN3_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_CALIB_BIT, FW_OBC_PN3_CALIB_BIT) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_00, FW_OBC_PN3_R_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_10, FW_OBC_PN3_R_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_20, FW_OBC_PN3_R_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_30, FW_OBC_PN3_R_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_01, FW_OBC_PN3_R_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_11, FW_OBC_PN3_R_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_21, FW_OBC_PN3_R_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_31, FW_OBC_PN3_R_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_02, FW_OBC_PN3_R_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_12, FW_OBC_PN3_R_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_22, FW_OBC_PN3_R_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_32, FW_OBC_PN3_R_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_03, FW_OBC_PN3_R_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_13, FW_OBC_PN3_R_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_23, FW_OBC_PN3_R_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_33, FW_OBC_PN3_R_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_04, FW_OBC_PN3_R_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_14, FW_OBC_PN3_R_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_24, FW_OBC_PN3_R_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_R_34, FW_OBC_PN3_R_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_00, FW_OBC_PN3_GR_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_10, FW_OBC_PN3_GR_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_20, FW_OBC_PN3_GR_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_30, FW_OBC_PN3_GR_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_01, FW_OBC_PN3_GR_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_11, FW_OBC_PN3_GR_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_21, FW_OBC_PN3_GR_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_31, FW_OBC_PN3_GR_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_02, FW_OBC_PN3_GR_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_12, FW_OBC_PN3_GR_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_22, FW_OBC_PN3_GR_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_32, FW_OBC_PN3_GR_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_03, FW_OBC_PN3_GR_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_13, FW_OBC_PN3_GR_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_23, FW_OBC_PN3_GR_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_33, FW_OBC_PN3_GR_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_04, FW_OBC_PN3_GR_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_14, FW_OBC_PN3_GR_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_24, FW_OBC_PN3_GR_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GR_34, FW_OBC_PN3_GR_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_00, FW_OBC_PN3_GB_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_10, FW_OBC_PN3_GB_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_20, FW_OBC_PN3_GB_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_30, FW_OBC_PN3_GB_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_01, FW_OBC_PN3_GB_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_11, FW_OBC_PN3_GB_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_21, FW_OBC_PN3_GB_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_31, FW_OBC_PN3_GB_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_02, FW_OBC_PN3_GB_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_12, FW_OBC_PN3_GB_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_22, FW_OBC_PN3_GB_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_32, FW_OBC_PN3_GB_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_03, FW_OBC_PN3_GB_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_13, FW_OBC_PN3_GB_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_23, FW_OBC_PN3_GB_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_33, FW_OBC_PN3_GB_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_04, FW_OBC_PN3_GB_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_14, FW_OBC_PN3_GB_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_24, FW_OBC_PN3_GB_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_GB_34, FW_OBC_PN3_GB_34) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_00, FW_OBC_PN3_B_00) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_10, FW_OBC_PN3_B_10) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_20, FW_OBC_PN3_B_20) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_30, FW_OBC_PN3_B_30) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_01, FW_OBC_PN3_B_01) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_11, FW_OBC_PN3_B_11) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_21, FW_OBC_PN3_B_21) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_31, FW_OBC_PN3_B_31) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_02, FW_OBC_PN3_B_02) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_12, FW_OBC_PN3_B_12) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_22, FW_OBC_PN3_B_22) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_32, FW_OBC_PN3_B_32) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_03, FW_OBC_PN3_B_03) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_13, FW_OBC_PN3_B_13) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_23, FW_OBC_PN3_B_23) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_33, FW_OBC_PN3_B_33) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_04, FW_OBC_PN3_B_04) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_14, FW_OBC_PN3_B_14) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_24, FW_OBC_PN3_B_24) \
  DEC_1D_FLOT_LOG_META(a, b, c, f, g, j, FW_OBC_PN3_B_34, FW_OBC_PN3_B_34) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_SHUTTER, FW_OBC_PN3_MAX_SHUTTER) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_GAIN, FW_OBC_PN3_MAX_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_R, FW_OBC_PN3_MAX_OFFSET_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_GR, FW_OBC_PN3_MAX_OFFSET_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_GB, FW_OBC_PN3_MAX_OFFSET_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_OBC_PN3_MAX_OFFSET_B, FW_OBC_PN3_MAX_OFFSET_B) \

#endif

template <class T>
MVOID Smooth_FW_OBC_PN3(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3_Param const& rUpperLowerFW_OBC_PN3,
    isp_fwobcpn3_Param const& rLowerLowerFW_OBC_PN3,
    isp_fwobcpn3_Param const& rUpperUpperFW_OBC_PN3,
    isp_fwobcpn3_Param const& rLowerUpperFW_OBC_PN3,
    T& rSmoothFW_OBC_PN3) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_OBC_PN3 settings for upper ISO, lower Zoom
    // FW_OBC_PN3 settings for lower ISO, lower Zoom
    // FW_OBC_PN3 settings for upper ISO, upper Zoom
    // FW_OBC_PN3 settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_OBC_PN3 =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwobcpn3.enable", 0);

    INTER_LOG_IF(DB_enable_FW_OBC_PN3,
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

    FOR_FW_OBC_PN3_ELEMENTS_INTPL(rSmoothFW_OBC_PN3, \
      rLowerLowerFW_OBC_PN3, rUpperLowerFW_OBC_PN3, \
      rLowerUpperFW_OBC_PN3, rUpperUpperFW_OBC_PN3, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_OBC_PN3 != 0) {
      FOR_FW_OBC_PN3_ELEMENTS_LOG(rSmoothFW_OBC_PN3, \
        rLowerLowerFW_OBC_PN3, rUpperLowerFW_OBC_PN3, \
        rLowerUpperFW_OBC_PN3, rUpperUpperFW_OBC_PN3, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_OBC_PN3)
    }
}

// interpolation core
#ifndef OBC_USE_META_BUFFER
  #define FOR_OBC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_TUNE_R, 0, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_TUNE_GR, 0, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_TUNE_GB, 0, 1073741824) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_TUNE_B, 0, 1073741824) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_TUNE_BIT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_DBS_RATIO, 0) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_R, 2, 4194304) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_GR, 2, 4194304) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_GB, 2, 4194304) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, OBC_OFST_B, 2, 4194304) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_SH_R, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_FRA_R, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_SH_B, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_FRA_B, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_SH_GR, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_FRA_GR, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_SH_GB, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_OFST_FRA_GB, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_SW_GRAY_SYNC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_POSTTUNE_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_LUMA_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_GRAY_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_BLD_MXRT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_BLD_LOW, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OBC_BLD_SLP, 0) \

#else
  #define FOR_OBC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    OBC_OFST_TUNE_R, OBC_OFST_TUNE_R, 0, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    OBC_OFST_TUNE_GR, OBC_OFST_TUNE_GR, 0, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    OBC_OFST_TUNE_GB, OBC_OFST_TUNE_GB, 0, 1073741824) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    OBC_OFST_TUNE_B, OBC_OFST_TUNE_B, 0, 1073741824) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_TUNE_BIT, OBC_TUNE_BIT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_DBS, OBC_DBS_RATIO, 0) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    OBC_OFFSET_R, OBC_OFST_R, 2, 4194304) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    OBC_OFFSET_GR, OBC_OFST_GR, 2, 4194304) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    OBC_OFFSET_GB, OBC_OFST_GB, 2, 4194304) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    OBC_OFFSET_B, OBC_OFST_B, 2, 4194304) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_FRAC_OFST_RB, OBC_OFST_SH_R, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    OBC_FRAC_OFST_RB, OBC_OFST_FRA_R, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_FRAC_OFST_RB, OBC_OFST_SH_B, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    OBC_FRAC_OFST_RB, OBC_OFST_FRA_B, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_FRAC_OFST_G, OBC_OFST_SH_GR, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    OBC_FRAC_OFST_G, OBC_OFST_FRA_GR, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_FRAC_OFST_G, OBC_OFST_SH_GB, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    OBC_FRAC_OFST_G, OBC_OFST_FRA_GB, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    OBC_SW_GRAY_SYNC, OBC_SW_GRAY_SYNC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_GRAY_BLD_0, OBC_POSTTUNE_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_GRAY_BLD_0, OBC_LUMA_MODE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_GRAY_BLD_0, OBC_GRAY_MODE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_GRAY_BLD_0, OBC_BLD_MXRT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_GRAY_BLD_1, OBC_BLD_LOW, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OBC_GRAY_BLD_1, OBC_BLD_SLP, 0) \

#endif

// interpolation log
#ifndef OBC_USE_META_BUFFER
  #define FOR_OBC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_TUNE_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_TUNE_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_TUNE_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_OFST_TUNE_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_TUNE_BIT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_DBS_RATIO) \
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
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_SW_GRAY_SYNC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_POSTTUNE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_LUMA_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_GRAY_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_BLD_MXRT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_BLD_LOW) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OBC_BLD_SLP) \

#else
  #define FOR_OBC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_OFST_TUNE_R, OBC_OFST_TUNE_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_OFST_TUNE_GR, OBC_OFST_TUNE_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_OFST_TUNE_GB, OBC_OFST_TUNE_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_OFST_TUNE_B, OBC_OFST_TUNE_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_TUNE_BIT, OBC_TUNE_BIT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_DBS, OBC_DBS_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_OFFSET_R, OBC_OFST_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_OFFSET_GR, OBC_OFST_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_OFFSET_GB, OBC_OFST_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_OFFSET_B, OBC_OFST_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_FRAC_OFST_RB, OBC_OFST_SH_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_FRAC_OFST_RB, OBC_OFST_FRA_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_FRAC_OFST_RB, OBC_OFST_SH_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_FRAC_OFST_RB, OBC_OFST_FRA_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_FRAC_OFST_G, OBC_OFST_SH_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_FRAC_OFST_G, OBC_OFST_FRA_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_FRAC_OFST_G, OBC_OFST_SH_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_FRAC_OFST_G, OBC_OFST_FRA_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_SW_GRAY_SYNC, OBC_SW_GRAY_SYNC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_GRAY_BLD_0, OBC_POSTTUNE_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_GRAY_BLD_0, OBC_LUMA_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_GRAY_BLD_0, OBC_GRAY_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_GRAY_BLD_0, OBC_BLD_MXRT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_GRAY_BLD_1, OBC_BLD_LOW) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OBC_GRAY_BLD_1, OBC_BLD_SLP) \

#endif

template <class T>
MVOID Smooth_OBC(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_obc_Param const& rUpperLowerOBC,
    isp_obc_Param const& rLowerLowerOBC,
    isp_obc_Param const& rUpperUpperOBC,
    isp_obc_Param const& rLowerUpperOBC,
    T& rSmoothOBC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // OBC settings for upper ISO, lower Zoom
    // OBC settings for lower ISO, lower Zoom
    // OBC settings for upper ISO, upper Zoom
    // OBC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_OBC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_obc.enable", 0);

    INTER_LOG_IF(DB_enable_OBC,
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

    FOR_OBC_ELEMENTS_INTPL(rSmoothOBC, \
      rLowerLowerOBC, rUpperLowerOBC, \
      rLowerUpperOBC, rUpperUpperOBC, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_OBC != 0) {
      FOR_OBC_ELEMENTS_LOG(rSmoothOBC, \
        rLowerLowerOBC, rUpperLowerOBC, \
        rLowerUpperOBC, rUpperUpperOBC, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_OBC)
    }
}

#ifndef FW_OBC_USE_META_BUFFER
template MVOID Smooth_FW_OBC<isp_fwobc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobc_Param const& rUpperLowerFW_OBC,
    isp_fwobc_Param const& rLowerLowerFW_OBC,
    isp_fwobc_Param const& rUpperUpperFW_OBC,
    isp_fwobc_Param const& rLowerUpperFW_OBC,
    isp_fwobc_Param& rSmoothFW_OBC);
#else
SMOOTH_FW_OBC_META_TEMPLATE
#endif

#ifndef FW_OBC_PN1_USE_META_BUFFER
template MVOID Smooth_FW_OBC_PN1<isp_fwobcpn1_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn1_Param const& rUpperLowerFW_OBC_PN1,
    isp_fwobcpn1_Param const& rLowerLowerFW_OBC_PN1,
    isp_fwobcpn1_Param const& rUpperUpperFW_OBC_PN1,
    isp_fwobcpn1_Param const& rLowerUpperFW_OBC_PN1,
    isp_fwobcpn1_Param& rSmoothFW_OBC_PN1);
#else
SMOOTH_FW_OBC_PN1_META_TEMPLATE
#endif

#ifndef FW_OBC_PN2_USE_META_BUFFER
template MVOID Smooth_FW_OBC_PN2<isp_fwobcpn2_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn2_Param const& rUpperLowerFW_OBC_PN2,
    isp_fwobcpn2_Param const& rLowerLowerFW_OBC_PN2,
    isp_fwobcpn2_Param const& rUpperUpperFW_OBC_PN2,
    isp_fwobcpn2_Param const& rLowerUpperFW_OBC_PN2,
    isp_fwobcpn2_Param& rSmoothFW_OBC_PN2);
#else
SMOOTH_FW_OBC_PN2_META_TEMPLATE
#endif

#ifndef FW_OBC_PN3_USE_META_BUFFER
template MVOID Smooth_FW_OBC_PN3<isp_fwobcpn3_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwobcpn3_Param const& rUpperLowerFW_OBC_PN3,
    isp_fwobcpn3_Param const& rLowerLowerFW_OBC_PN3,
    isp_fwobcpn3_Param const& rUpperUpperFW_OBC_PN3,
    isp_fwobcpn3_Param const& rLowerUpperFW_OBC_PN3,
    isp_fwobcpn3_Param& rSmoothFW_OBC_PN3);
#else
SMOOTH_FW_OBC_PN3_META_TEMPLATE
#endif

#ifndef OBC_USE_META_BUFFER
template MVOID Smooth_OBC<isp_obc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_obc_Param const& rUpperLowerOBC,
    isp_obc_Param const& rLowerLowerOBC,
    isp_obc_Param const& rUpperUpperOBC,
    isp_obc_Param const& rLowerUpperOBC,
    isp_obc_Param& rSmoothOBC);
#else
SMOOTH_OBC_META_TEMPLATE
#endif
