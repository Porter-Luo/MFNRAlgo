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
#define FOR_VAINR_APU_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_MODE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_AUXI_DN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_AUXI_DN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_AUXI_ALPHA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_AUXI_BETA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV01, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV02, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV03, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV04, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV05, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV06, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV07, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV08, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV09, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV17, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV18, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV19, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV20, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV21, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV22, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV23, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV24, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV25, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV26, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV27, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV28, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV29, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV30, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV31, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_RSV32, 0) \


// interpolation log
#define FOR_VAINR_APU_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_AUXI_DN1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_AUXI_DN2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_AUXI_ALPHA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_AUXI_BETA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV01) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV02) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV03) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV04) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV05) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV06) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV07) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV08) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV09) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV17) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV18) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV19) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV20) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV21) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV22) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV23) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV24) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV25) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV26) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV27) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV28) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV29) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV30) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV31) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_RSV32) \


MVOID Smooth_VAINR_APU(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_vainrapu_Param const& rUpperLowerVAINR_APU,
    isp_vainrapu_Param const& rLowerLowerVAINR_APU,
    isp_vainrapu_Param const& rUpperUpperVAINR_APU,
    isp_vainrapu_Param const& rLowerUpperVAINR_APU,
    isp_vainrapu_Param& rSmoothVAINR_APU) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // VAINR_APU settings for upper ISO, lower Zoom
    // VAINR_APU settings for lower ISO, lower Zoom
    // VAINR_APU settings for upper ISO, upper Zoom
    // VAINR_APU settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_VAINR_APU =
      mtk::isphal::GET_PROP("vendor.debug.smooth_vainrapu.enable", 0);

    INTER_LOG_IF(DB_enable_VAINR_APU,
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

    FOR_VAINR_APU_ELEMENTS_INTPL(rSmoothVAINR_APU, \
      rLowerLowerVAINR_APU, rUpperLowerVAINR_APU, \
      rLowerUpperVAINR_APU, rUpperUpperVAINR_APU, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_VAINR_APU != 0) {
    FOR_VAINR_APU_ELEMENTS_LOG(rSmoothVAINR_APU, \
      rLowerLowerVAINR_APU, rUpperLowerVAINR_APU, \
      rLowerUpperVAINR_APU, rUpperUpperVAINR_APU, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_VAINR_APU)
    }
}

// interpolation core
#define FOR_VAINR_SYS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    VAINR_SYS_ENABLE_HIGH, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_SYS_ENABLE_LO, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, \
    VAINR_SYS_TRANSITION_NUM, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_WARP_TYPE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_SYS_RSV01, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_SYS_RSV02, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_SYS_RSV03, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_SYS_RSV04, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, VAINR_SYS_RSV05, 2) \


// interpolation log
#define FOR_VAINR_SYS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    VAINR_SYS_ENABLE_HIGH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_SYS_ENABLE_LO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, \
    VAINR_SYS_TRANSITION_NUM) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_WARP_TYPE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_SYS_RSV01) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_SYS_RSV02) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_SYS_RSV03) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_SYS_RSV04) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, VAINR_SYS_RSV05) \


MVOID Smooth_VAINR_SYS(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_vainrsys_Param const& rUpperLowerVAINR_SYS,
    isp_vainrsys_Param const& rLowerLowerVAINR_SYS,
    isp_vainrsys_Param const& rUpperUpperVAINR_SYS,
    isp_vainrsys_Param const& rLowerUpperVAINR_SYS,
    isp_vainrsys_Param& rSmoothVAINR_SYS) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // VAINR_SYS settings for upper ISO, lower Zoom
    // VAINR_SYS settings for lower ISO, lower Zoom
    // VAINR_SYS settings for upper ISO, upper Zoom
    // VAINR_SYS settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_VAINR_SYS =
      mtk::isphal::GET_PROP("vendor.debug.smooth_vainrsys.enable", 0);

    INTER_LOG_IF(DB_enable_VAINR_SYS,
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

    FOR_VAINR_SYS_ELEMENTS_INTPL(rSmoothVAINR_SYS, \
      rLowerLowerVAINR_SYS, rUpperLowerVAINR_SYS, \
      rLowerUpperVAINR_SYS, rUpperUpperVAINR_SYS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_VAINR_SYS != 0) {
    FOR_VAINR_SYS_ELEMENTS_LOG(rSmoothVAINR_SYS, \
      rLowerLowerVAINR_SYS, rUpperLowerVAINR_SYS, \
      rLowerUpperVAINR_SYS, rUpperUpperVAINR_SYS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
      DB_enable_VAINR_SYS)
    }
}
