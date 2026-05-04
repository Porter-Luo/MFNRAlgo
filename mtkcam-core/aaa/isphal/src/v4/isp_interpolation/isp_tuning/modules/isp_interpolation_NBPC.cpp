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
MVOID Smooth_NBPC_0(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_nbpc_Param const& rUpperLowerNBPC,
    isp_nbpc_Param const& rLowerLowerNBPC,
    isp_nbpc_Param const& rUpperUpperNBPC,
    isp_nbpc_Param const& rLowerUpperNBPC,
    T& rSmoothNBPC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // NBPC settings for upper ISO, lower Zoom
    // NBPC settings for lower ISO, lower Zoom
    // NBPC settings for upper ISO, upper Zoom
    // NBPC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_NBPC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_nbpc.enable", 0);

    isp_nbpc_Param rLowerNBPC = \
      rLowerLowerNBPC;
    isp_nbpc_Param rUpperNBPC = \
      rUpperLowerNBPC;

    INTER_LOG_IF(DB_enable_NBPC,
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;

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

    // pre load value assignment
    #ifndef NBPC_USE_META_BUFFER
MINT32 NBPC_THMAP_NPD_CEN_TH_0 =\
rSmoothNBPC.NBPC_THMAP_NPD_CEN_TH_0;
MINT32 NBPC_THMAP_NPD_CEN_TH_1 =\
rSmoothNBPC.NBPC_THMAP_NPD_CEN_TH_1;
MINT32 NBPC_THMAP_NPD_CEN_VAL_0 =\
rSmoothNBPC.NBPC_THMAP_NPD_CEN_VAL_0;
MINT32 NBPC_THMAP_NPD_CEN_VAL_1 =\
rSmoothNBPC.NBPC_THMAP_NPD_CEN_VAL_1;
MINT32 NBPC_THMAP_NPD_CEN_TH_2 =\
rSmoothNBPC.NBPC_THMAP_NPD_CEN_TH_2;
MINT32 NBPC_THMAP_NPD_FLT_TH_0 =\
rSmoothNBPC.NBPC_THMAP_NPD_FLT_TH_0;
MINT32 NBPC_THMAP_NPD_FLT_TH_1 =\
rSmoothNBPC.NBPC_THMAP_NPD_FLT_TH_1;
MINT32 NBPC_THMAP_NPD_FLT_VAL_0 =\
rSmoothNBPC.NBPC_THMAP_NPD_FLT_VAL_0;
MINT32 NBPC_THMAP_NPD_FLT_VAL_1 =\
rSmoothNBPC.NBPC_THMAP_NPD_FLT_VAL_1;
MINT32 NBPC_THMAP_NPD_FLT_TH_2 =\
rSmoothNBPC.NBPC_THMAP_NPD_FLT_TH_2;
MINT32 NBPC_THMAP_PD_CEN_TH_0 =\
rSmoothNBPC.NBPC_THMAP_PD_CEN_TH_0;
MINT32 NBPC_THMAP_PD_CEN_TH_1 =\
rSmoothNBPC.NBPC_THMAP_PD_CEN_TH_1;
MINT32 NBPC_THMAP_PD_CEN_VAL_0 =\
rSmoothNBPC.NBPC_THMAP_PD_CEN_VAL_0;
MINT32 NBPC_THMAP_PD_CEN_VAL_1 =\
rSmoothNBPC.NBPC_THMAP_PD_CEN_VAL_1;
MINT32 NBPC_THMAP_PD_CEN_TH_2 =\
rSmoothNBPC.NBPC_THMAP_PD_CEN_TH_2;
MINT32 NBPC_THMAP_PD_FLT_TH_0 =\
rSmoothNBPC.NBPC_THMAP_PD_FLT_TH_0;
MINT32 NBPC_THMAP_PD_FLT_TH_1 =\
rSmoothNBPC.NBPC_THMAP_PD_FLT_TH_1;
MINT32 NBPC_THMAP_PD_FLT_VAL_0 =\
rSmoothNBPC.NBPC_THMAP_PD_FLT_VAL_0;
MINT32 NBPC_THMAP_PD_FLT_VAL_1 =\
rSmoothNBPC.NBPC_THMAP_PD_FLT_VAL_1;
MINT32 NBPC_THMAP_PD_FLT_TH_2 =\
rSmoothNBPC.NBPC_THMAP_PD_FLT_TH_2;
#else
MINT32 NBPC_THMAP_NPD_CEN_TH_0 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_0);
MINT32 NBPC_THMAP_NPD_CEN_TH_1 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_1);
MINT32 NBPC_THMAP_NPD_CEN_VAL_0 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_VAL_0);
MINT32 NBPC_THMAP_NPD_CEN_VAL_1 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_VAL_1);
MINT32 NBPC_THMAP_NPD_CEN_TH_2 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_2);
MINT32 NBPC_THMAP_NPD_FLT_TH_0 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_0);
MINT32 NBPC_THMAP_NPD_FLT_TH_1 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_1);
MINT32 NBPC_THMAP_NPD_FLT_VAL_0 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_VAL_0);
MINT32 NBPC_THMAP_NPD_FLT_VAL_1 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_VAL_1);
MINT32 NBPC_THMAP_NPD_FLT_TH_2 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_2);
MINT32 NBPC_THMAP_PD_CEN_TH_0 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_0);
MINT32 NBPC_THMAP_PD_CEN_TH_1 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_1);
MINT32 NBPC_THMAP_PD_CEN_VAL_0 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_VAL_0);
MINT32 NBPC_THMAP_PD_CEN_VAL_1 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_VAL_1);
MINT32 NBPC_THMAP_PD_CEN_TH_2 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_2);
MINT32 NBPC_THMAP_PD_FLT_TH_0 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_0);
MINT32 NBPC_THMAP_PD_FLT_TH_1 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_1);
MINT32 NBPC_THMAP_PD_FLT_VAL_0 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_VAL_0);
MINT32 NBPC_THMAP_PD_FLT_VAL_1 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_VAL_1);
MINT32 NBPC_THMAP_PD_FLT_TH_2 =\
GET_PARAM_FROM_META(rSmoothNBPC, NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_2);
#endif

    // Slope Calculation
MINT32 NBPC_THMAP_NPD_CEN_SLP_0 = 0;
{
MINT32 y0 = NBPC_THMAP_NPD_CEN_TH_0;
MINT32 y1 = NBPC_THMAP_NPD_CEN_TH_1;
MINT32 x0 = NBPC_THMAP_NPD_CEN_VAL_0;
MINT32 x1 = NBPC_THMAP_NPD_CEN_VAL_1;
MINT32 y_diff = y1 - y0;
MINT32 x_diff = x1 - x0;
MINT32 rnd = x_diff >> 1;
NBPC_THMAP_NPD_CEN_SLP_0 = (y_diff * 128 + rnd) / x_diff;
}
#ifndef NBPC_USE_META_BUFFER
    rSmoothNBPC.NBPC_THMAP_NPD_CEN_SLP_0 =\
NBPC_THMAP_NPD_CEN_SLP_0;
#else
    GET_PARAM_FROM_META(rSmoothNBPC, \
    NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_SLP_0) =\
NBPC_THMAP_NPD_CEN_SLP_0;
#endif

MINT32 NBPC_THMAP_NPD_FLT_SLP_0 = 0;
{
MINT32 y0 = NBPC_THMAP_NPD_FLT_TH_0;
MINT32 y1 = NBPC_THMAP_NPD_FLT_TH_1;
MINT32 x0 = NBPC_THMAP_NPD_FLT_VAL_0;
MINT32 x1 = NBPC_THMAP_NPD_FLT_VAL_1;
MINT32 y_diff = y1 - y0;
MINT32 x_diff = x1 - x0;
MINT32 rnd = x_diff >> 1;
NBPC_THMAP_NPD_FLT_SLP_0 = (y_diff * 128 + rnd) / x_diff;
}
#ifndef NBPC_USE_META_BUFFER
    rSmoothNBPC.NBPC_THMAP_NPD_FLT_SLP_0 =\
NBPC_THMAP_NPD_FLT_SLP_0;
#else
    GET_PARAM_FROM_META(rSmoothNBPC, \
    NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_SLP_0) =\
NBPC_THMAP_NPD_FLT_SLP_0;
#endif

MINT32 NBPC_THMAP_PD_CEN_SLP_0 = 0;
{
MINT32 y0 = NBPC_THMAP_PD_CEN_TH_0;
MINT32 y1 = NBPC_THMAP_PD_CEN_TH_1;
MINT32 x0 = NBPC_THMAP_PD_CEN_VAL_0;
MINT32 x1 = NBPC_THMAP_PD_CEN_VAL_1;
MINT32 y_diff = y1 - y0;
MINT32 x_diff = x1 - x0;
MINT32 rnd = x_diff >> 1;
NBPC_THMAP_PD_CEN_SLP_0 = (y_diff * 128 + rnd) / x_diff;
}
#ifndef NBPC_USE_META_BUFFER
    rSmoothNBPC.NBPC_THMAP_PD_CEN_SLP_0 =\
NBPC_THMAP_PD_CEN_SLP_0;
#else
    GET_PARAM_FROM_META(rSmoothNBPC, \
    NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_SLP_0) =\
NBPC_THMAP_PD_CEN_SLP_0;
#endif

MINT32 NBPC_THMAP_PD_FLT_SLP_0 = 0;
{
MINT32 y0 = NBPC_THMAP_PD_FLT_TH_0;
MINT32 y1 = NBPC_THMAP_PD_FLT_TH_1;
MINT32 x0 = NBPC_THMAP_PD_FLT_VAL_0;
MINT32 x1 = NBPC_THMAP_PD_FLT_VAL_1;
MINT32 y_diff = y1 - y0;
MINT32 x_diff = x1 - x0;
MINT32 rnd = x_diff >> 1;
NBPC_THMAP_PD_FLT_SLP_0 = (y_diff * 128 + rnd) / x_diff;
}
#ifndef NBPC_USE_META_BUFFER
    rSmoothNBPC.NBPC_THMAP_PD_FLT_SLP_0 =\
NBPC_THMAP_PD_FLT_SLP_0;
#else
    GET_PARAM_FROM_META(rSmoothNBPC, \
    NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_SLP_0) =\
NBPC_THMAP_PD_FLT_SLP_0;
#endif

    // logging
        INTER_LOG_IF(DB_enable_NBPC, \
"[L,S,U]NBPC_THMAP_NPD_CEN_SLP_0 = %d, %d, %d", \
rLowerLowerNBPC.NBPC_THMAP_NPD_CEN_SLP_0, \
NBPC_THMAP_NPD_CEN_SLP_0, \
rUpperLowerNBPC.NBPC_THMAP_NPD_CEN_SLP_0);
    INTER_LOG_IF(DB_enable_NBPC, \
"[L,S,U]NBPC_THMAP_NPD_FLT_SLP_0 = %d, %d, %d", \
rLowerLowerNBPC.NBPC_THMAP_NPD_FLT_SLP_0, \
NBPC_THMAP_NPD_FLT_SLP_0, \
rUpperLowerNBPC.NBPC_THMAP_NPD_FLT_SLP_0);
    INTER_LOG_IF(DB_enable_NBPC, \
"[L,S,U]NBPC_THMAP_PD_CEN_SLP_0 = %d, %d, %d", \
rLowerLowerNBPC.NBPC_THMAP_PD_CEN_SLP_0, \
NBPC_THMAP_PD_CEN_SLP_0, \
rUpperLowerNBPC.NBPC_THMAP_PD_CEN_SLP_0);
    INTER_LOG_IF(DB_enable_NBPC, \
"[L,S,U]NBPC_THMAP_PD_FLT_SLP_0 = %d, %d, %d", \
rLowerLowerNBPC.NBPC_THMAP_PD_FLT_SLP_0, \
NBPC_THMAP_PD_FLT_SLP_0, \
rUpperLowerNBPC.NBPC_THMAP_PD_FLT_SLP_0);
}


// interpolation core
#ifndef NBPC_USE_META_BUFFER
  #define FOR_NBPC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_MAP_PAD_ONES, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_IGNR_BP_ASPD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_IGNR_BP_ASDP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_DET_MSB_OFST, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_PDC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_DPC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_TH_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_TH_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_TH_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_VAL_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_VAL_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_SLP_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_TH_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_TH_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_TH_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_VAL_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_VAL_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_SLP_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_TH_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_TH_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_TH_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_VAL_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_VAL_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_SLP_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_TH_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_TH_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_TH_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_VAL_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_VAL_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_SLP_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_NPD_FA_CHK_CNT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_NPD_FA_SCR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_NPD_RMP_SCR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_PD_FA_CHK_CNT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_PD_FA_SCR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_PD_RMP_SCR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_BS, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_CORR_WGT_P2_NG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_CORR_WGT_P2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, NBPC_DIRMN_SUBMIN_RAT, 0) \

#else
  #define FOR_NBPC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_MAP_PAD_ONES, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_IGNR_BP_ASPD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_IGNR_BP_ASDP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_DET_MSB_OFST, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_BPC_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_PDC_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_DPC_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_VAL_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_VAL_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_SLP_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_VAL_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_VAL_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_SLP_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_VAL_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_VAL_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_SLP_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_VAL_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_VAL_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_SLP_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_NPD, NBPC_BPSCR_NPD_FA_CHK_CNT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_NPD, NBPC_BPSCR_NPD_FA_SCR_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_NPD, NBPC_BPSCR_NPD_RMP_SCR_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_PD, NBPC_BPSCR_PD_FA_CHK_CNT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_PD, NBPC_BPSCR_PD_FA_SCR_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_PD, NBPC_BPSCR_PD_RMP_SCR_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT_BS, NBPC_BPSCR_CHK_CNT_WGT_BS, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_DIRMN, NBPC_CORR_WGT_P2_NG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, NBPC_DIRMN, NBPC_CORR_WGT_P2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    NBPC_DIRMN, NBPC_DIRMN_SUBMIN_RAT, 0) \

#endif

// interpolation log
#ifndef NBPC_USE_META_BUFFER
  #define FOR_NBPC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_MAP_PAD_ONES) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_IGNR_BP_ASPD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_IGNR_BP_ASDP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_DET_MSB_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_PDC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_DPC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_TH_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_TH_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_TH_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_VAL_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_VAL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_CEN_SLP_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_TH_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_TH_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_TH_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_VAL_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_VAL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_NPD_FLT_SLP_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_TH_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_TH_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_TH_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_VAL_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_VAL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_CEN_SLP_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_TH_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_TH_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_TH_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_VAL_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_VAL_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_THMAP_PD_FLT_SLP_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_NPD_FA_CHK_CNT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_NPD_FA_SCR_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_NPD_RMP_SCR_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_PD_FA_CHK_CNT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_PD_FA_SCR_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_PD_RMP_SCR_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_BPSCR_CHK_CNT_WGT_BS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_CORR_WGT_P2_NG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_CORR_WGT_P2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, NBPC_DIRMN_SUBMIN_RAT) \

#else
  #define FOR_NBPC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_MAP_PAD_ONES) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_IGNR_BP_ASPD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_IGNR_BP_ASDP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_DET_MSB_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_BPC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_PDC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_CTRL, NBPC_DPC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_0, NBPC_THMAP_NPD_CEN_TH_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_VAL_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_VAL_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_1, NBPC_THMAP_NPD_CEN_SLP_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_2, NBPC_THMAP_NPD_FLT_TH_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_VAL_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_VAL_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_NPD_3, NBPC_THMAP_NPD_FLT_SLP_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_0, NBPC_THMAP_PD_CEN_TH_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_VAL_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_VAL_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_1, NBPC_THMAP_PD_CEN_SLP_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_2, NBPC_THMAP_PD_FLT_TH_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_VAL_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_VAL_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_THMAP_PD_3, NBPC_THMAP_PD_FLT_SLP_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_NPD, NBPC_BPSCR_NPD_FA_CHK_CNT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_NPD, NBPC_BPSCR_NPD_FA_SCR_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_NPD, NBPC_BPSCR_NPD_RMP_SCR_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_PD, NBPC_BPSCR_PD_FA_CHK_CNT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_PD, NBPC_BPSCR_PD_FA_SCR_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_PD, NBPC_BPSCR_PD_RMP_SCR_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT, NBPC_BPSCR_CHK_CNT_WGT_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    NBPC_BPSCR_WGT_BS, NBPC_BPSCR_CHK_CNT_WGT_BS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_DIRMN, NBPC_CORR_WGT_P2_NG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_DIRMN, NBPC_CORR_WGT_P2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, NBPC_DIRMN, NBPC_DIRMN_SUBMIN_RAT) \

#endif

template <class T>
MVOID Smooth_NBPC(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_nbpc_Param const& rUpperLowerNBPC,
    isp_nbpc_Param const& rLowerLowerNBPC,
    isp_nbpc_Param const& rUpperUpperNBPC,
    isp_nbpc_Param const& rLowerUpperNBPC,
    T& rSmoothNBPC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // NBPC settings for upper ISO, lower Zoom
    // NBPC settings for lower ISO, lower Zoom
    // NBPC settings for upper ISO, upper Zoom
    // NBPC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_NBPC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_nbpc.enable", 0);

    INTER_LOG_IF(DB_enable_NBPC,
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

    FOR_NBPC_ELEMENTS_INTPL(rSmoothNBPC, \
      rLowerLowerNBPC, rUpperLowerNBPC, \
      rLowerUpperNBPC, rUpperUpperNBPC, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_NBPC != 0) {
      FOR_NBPC_ELEMENTS_LOG(rSmoothNBPC, \
        rLowerLowerNBPC, rUpperLowerNBPC, \
        rLowerUpperNBPC, rUpperUpperNBPC, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_NBPC)
    }

    Smooth_NBPC_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerNBPC, \
      rLowerLowerNBPC, \
      rUpperUpperNBPC, \
      rLowerUpperNBPC, \
      rSmoothNBPC);
}

#ifndef NBPC_USE_META_BUFFER
template MVOID Smooth_NBPC_0<isp_nbpc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_nbpc_Param const& rUpperLowerNBPC,
    isp_nbpc_Param const& rLowerLowerNBPC,
    isp_nbpc_Param const& rUpperUpperNBPC,
    isp_nbpc_Param const& rLowerUpperNBPC,
    isp_nbpc_Param& rSmoothNBPC);
template MVOID Smooth_NBPC<isp_nbpc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_nbpc_Param const& rUpperLowerNBPC,
    isp_nbpc_Param const& rLowerLowerNBPC,
    isp_nbpc_Param const& rUpperUpperNBPC,
    isp_nbpc_Param const& rLowerUpperNBPC,
    isp_nbpc_Param& rSmoothNBPC);
#else
SMOOTH_NBPC_META_TEMPLATE
#endif
