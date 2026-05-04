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
MVOID Smooth_SNRS_0(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrs_Param const& rUpperLowerSNRS,
    isp_snrs_Param const& rLowerLowerSNRS,
    isp_snrs_Param const& rUpperUpperSNRS,
    isp_snrs_Param const& rLowerUpperSNRS,
    T& rSmoothSNRS) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNRS settings for upper ISO, lower Zoom
    // SNRS settings for lower ISO, lower Zoom
    // SNRS settings for upper ISO, upper Zoom
    // SNRS settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNRS =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snrs.enable", 0);

    INTER_LOG_IF(DB_enable_SNRS, \
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);
    INTER_LOG_IF(DB_enable_SNRS, \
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
    #ifndef SNRS_USE_META_BUFFER
MINT32 SNRS_Y_CPX8 =\
rSmoothSNRS.SNRS_Y_CPX8;
MINT32 SNRS_Y_CPX7 =\
rSmoothSNRS.SNRS_Y_CPX7;
MINT32 SNRS_Y_CPX6 =\
rSmoothSNRS.SNRS_Y_CPX6;
MINT32 SNRS_Y_CPX5 =\
rSmoothSNRS.SNRS_Y_CPX5;
MINT32 SNRS_Y_CPX4 =\
rSmoothSNRS.SNRS_Y_CPX4;
MINT32 SNRS_Y_CPX3 =\
rSmoothSNRS.SNRS_Y_CPX3;
MINT32 SNRS_Y_CPX2 =\
rSmoothSNRS.SNRS_Y_CPX2;
MINT32 SNRS_Y_CPX1 =\
rSmoothSNRS.SNRS_Y_CPX1;
MINT32 SNRS_Y_SCALE_CPY8 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY8;
MINT32 SNRS_Y_SCALE_CPY7 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY7;
MINT32 SNRS_Y_SCALE_CPY6 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY6;
MINT32 SNRS_Y_SCALE_CPY5 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY5;
MINT32 SNRS_Y_SCALE_CPY4 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY4;
MINT32 SNRS_Y_SCALE_CPY3 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY3;
MINT32 SNRS_Y_SCALE_CPY2 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY2;
MINT32 SNRS_Y_SCALE_CPY1 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY1;
MINT32 SNRS_Y_SCALE_CPY0 =\
rSmoothSNRS.SNRS_Y_SCALE_CPY0;
MINT32 SNRS_SLK_X3 =\
rSmoothSNRS.SNRS_SLK_X3;
MINT32 SNRS_SLK_X2 =\
rSmoothSNRS.SNRS_SLK_X2;
MINT32 SNRS_SLK_X1 =\
rSmoothSNRS.SNRS_SLK_X1;
MINT32 SNRS_SLK_GAIN3 =\
rSmoothSNRS.SNRS_SLK_GAIN3;
MINT32 SNRS_SLK_GAIN2 =\
rSmoothSNRS.SNRS_SLK_GAIN2;
MINT32 SNRS_SLK_GAIN1 =\
rSmoothSNRS.SNRS_SLK_GAIN1;
MINT32 SNRS_SLK_GAIN0 =\
rSmoothSNRS.SNRS_SLK_GAIN0;
MINT32 SNRS_Y_HF_ACT_Y4 =\
rSmoothSNRS.SNRS_Y_HF_ACT_Y4;
MINT32 SNRS_Y_HF_ACT_Y3 =\
rSmoothSNRS.SNRS_Y_HF_ACT_Y3;
MINT32 SNRS_Y_HF_ACT_Y2 =\
rSmoothSNRS.SNRS_Y_HF_ACT_Y2;
MINT32 SNRS_Y_HF_ACT_Y1 =\
rSmoothSNRS.SNRS_Y_HF_ACT_Y1;
MINT32 SNRS_Y_HF_ACT_Y0 =\
rSmoothSNRS.SNRS_Y_HF_ACT_Y0;
MINT32 SNRS_Y_HF_ACT_X4 =\
rSmoothSNRS.SNRS_Y_HF_ACT_X4;
MINT32 SNRS_Y_HF_ACT_X3 =\
rSmoothSNRS.SNRS_Y_HF_ACT_X3;
MINT32 SNRS_Y_HF_ACT_X2 =\
rSmoothSNRS.SNRS_Y_HF_ACT_X2;
MINT32 SNRS_Y_HF_ACT_X1 =\
rSmoothSNRS.SNRS_Y_HF_ACT_X1;
MINT32 SNRS_Y_HF_LUMA_Y4 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_Y4;
MINT32 SNRS_Y_HF_LUMA_Y3 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_Y3;
MINT32 SNRS_Y_HF_LUMA_Y2 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_Y2;
MINT32 SNRS_Y_HF_LUMA_Y1 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_Y1;
MINT32 SNRS_Y_HF_LUMA_Y0 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_Y0;
MINT32 SNRS_Y_HF_LUMA_X4 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_X4;
MINT32 SNRS_Y_HF_LUMA_X3 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_X3;
MINT32 SNRS_Y_HF_LUMA_X2 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_X2;
MINT32 SNRS_Y_HF_LUMA_X1 =\
rSmoothSNRS.SNRS_Y_HF_LUMA_X1;
#else
MINT32 SNRS_Y_CPX8 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT2, SNRS_Y_CPX8);
MINT32 SNRS_Y_CPX7 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT2, SNRS_Y_CPX7);
MINT32 SNRS_Y_CPX6 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT2, SNRS_Y_CPX6);
MINT32 SNRS_Y_CPX5 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT2, SNRS_Y_CPX5);
MINT32 SNRS_Y_CPX4 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT1, SNRS_Y_CPX4);
MINT32 SNRS_Y_CPX3 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT1, SNRS_Y_CPX3);
MINT32 SNRS_Y_CPX2 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT1, SNRS_Y_CPX2);
MINT32 SNRS_Y_CPX1 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT1, SNRS_Y_CPX1);
MINT32 SNRS_Y_SCALE_CPY8 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT5, SNRS_Y_SCALE_CPY8);
MINT32 SNRS_Y_SCALE_CPY7 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT4, SNRS_Y_SCALE_CPY7);
MINT32 SNRS_Y_SCALE_CPY6 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT4, SNRS_Y_SCALE_CPY6);
MINT32 SNRS_Y_SCALE_CPY5 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT4, SNRS_Y_SCALE_CPY5);
MINT32 SNRS_Y_SCALE_CPY4 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT4, SNRS_Y_SCALE_CPY4);
MINT32 SNRS_Y_SCALE_CPY3 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT3, SNRS_Y_SCALE_CPY3);
MINT32 SNRS_Y_SCALE_CPY2 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT3, SNRS_Y_SCALE_CPY2);
MINT32 SNRS_Y_SCALE_CPY1 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT3, SNRS_Y_SCALE_CPY1);
MINT32 SNRS_Y_SCALE_CPY0 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT3, SNRS_Y_SCALE_CPY0);
MINT32 SNRS_SLK_X3 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK1, SNRS_SLK_X3);
MINT32 SNRS_SLK_X2 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK1, SNRS_SLK_X2);
MINT32 SNRS_SLK_X1 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK1, SNRS_SLK_X1);
MINT32 SNRS_SLK_GAIN3 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK2, SNRS_SLK_GAIN3);
MINT32 SNRS_SLK_GAIN2 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK2, SNRS_SLK_GAIN2);
MINT32 SNRS_SLK_GAIN1 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK2, SNRS_SLK_GAIN1);
MINT32 SNRS_SLK_GAIN0 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK2, SNRS_SLK_GAIN0);
MINT32 SNRS_Y_HF_ACT_Y4 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT3, SNRS_Y_HF_ACT_Y4);
MINT32 SNRS_Y_HF_ACT_Y3 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y3);
MINT32 SNRS_Y_HF_ACT_Y2 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y2);
MINT32 SNRS_Y_HF_ACT_Y1 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y1);
MINT32 SNRS_Y_HF_ACT_Y0 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y0);
MINT32 SNRS_Y_HF_ACT_X4 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT1, SNRS_Y_HF_ACT_X4);
MINT32 SNRS_Y_HF_ACT_X3 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT1, SNRS_Y_HF_ACT_X3);
MINT32 SNRS_Y_HF_ACT_X2 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT1, SNRS_Y_HF_ACT_X2);
MINT32 SNRS_Y_HF_ACT_X1 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT1, SNRS_Y_HF_ACT_X1);
MINT32 SNRS_Y_HF_LUMA_Y4 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA3, SNRS_Y_HF_LUMA_Y4);
MINT32 SNRS_Y_HF_LUMA_Y3 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y3);
MINT32 SNRS_Y_HF_LUMA_Y2 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y2);
MINT32 SNRS_Y_HF_LUMA_Y1 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y1);
MINT32 SNRS_Y_HF_LUMA_Y0 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y0);
MINT32 SNRS_Y_HF_LUMA_X4 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X4);
MINT32 SNRS_Y_HF_LUMA_X3 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X3);
MINT32 SNRS_Y_HF_LUMA_X2 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X2);
MINT32 SNRS_Y_HF_LUMA_X1 =\
GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X1);
#endif

    // Slope Calculation
MINT32 SNRS_Y_SCALE_SP7 = 0;
MINT32 SNRS_Y_SCALE_SP6 = 0;
MINT32 SNRS_Y_SCALE_SP5 = 0;
MINT32 SNRS_Y_SCALE_SP4 = 0;
MINT32 SNRS_Y_SCALE_SP3 = 0;
MINT32 SNRS_Y_SCALE_SP2 = 0;
MINT32 SNRS_Y_SCALE_SP1 = 0;
MINT32 SNRS_Y_SCALE_SP0 = 0;
{
double S0 = (SNRS_Y_CPX1 == 0) ? 0 : \
    128 * (SNRS_Y_SCALE_CPY1 - SNRS_Y_SCALE_CPY0) / (SNRS_Y_CPX1 - 0);
double S1 = (SNRS_Y_CPX2 == SNRS_Y_CPX1) ? 0 : \
    128 * (SNRS_Y_SCALE_CPY2 - SNRS_Y_SCALE_CPY1) / (SNRS_Y_CPX2 - SNRS_Y_CPX1);
double S2 = (SNRS_Y_CPX3 == SNRS_Y_CPX2) ? 0 : \
    128 * (SNRS_Y_SCALE_CPY3 - SNRS_Y_SCALE_CPY2) / (SNRS_Y_CPX3 - SNRS_Y_CPX2);
double S3 = (SNRS_Y_CPX4 == SNRS_Y_CPX3) ? 0 : \
    128 * (SNRS_Y_SCALE_CPY4 - SNRS_Y_SCALE_CPY3) / (SNRS_Y_CPX4 - SNRS_Y_CPX3);
double S4 = (SNRS_Y_CPX5 == SNRS_Y_CPX4) ? 0 : \
    128 * (SNRS_Y_SCALE_CPY5 - SNRS_Y_SCALE_CPY4) / (SNRS_Y_CPX5 - SNRS_Y_CPX4);
double S5 = (SNRS_Y_CPX6 == SNRS_Y_CPX5) ? 0 : \
    128 * (SNRS_Y_SCALE_CPY6 - SNRS_Y_SCALE_CPY5) / (SNRS_Y_CPX6 - SNRS_Y_CPX5);
double S6 = (SNRS_Y_CPX7 == SNRS_Y_CPX6) ? 0 : \
    128 * (SNRS_Y_SCALE_CPY7 - SNRS_Y_SCALE_CPY6) / (SNRS_Y_CPX7 - SNRS_Y_CPX6);
double S7 = (SNRS_Y_CPX8 == SNRS_Y_CPX7) ? 0 : \
    128 * (SNRS_Y_SCALE_CPY8 - SNRS_Y_SCALE_CPY7) / (SNRS_Y_CPX8 - SNRS_Y_CPX7);

S0 = (S0 > 15) ? 15 : ((S0 < -15) ? -15 : S0);
S1 = (S1 > 15) ? 15 : ((S1 < -15) ? -15 : S1);
S2 = (S2 > 15) ? 15 : ((S2 < -15) ? -15 : S2);
S3 = (S3 > 15) ? 15 : ((S3 < -15) ? -15 : S3);
S4 = (S4 > 15) ? 15 : ((S4 < -15) ? -15 : S4);
S5 = (S5 > 15) ? 15 : ((S5 < -15) ? -15 : S5);
S6 = (S6 > 15) ? 15 : ((S6 < -15) ? -15 : S6);
S7 = (S7 > 15) ? 15 : ((S7 < -15) ? -15 : S7);

SNRS_Y_SCALE_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNRS_Y_SCALE_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNRS_Y_SCALE_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
SNRS_Y_SCALE_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
SNRS_Y_SCALE_SP4 = (S4 > 0) ? (MINT32)(S4 + 0.5) : (MINT32)(S4 - 0.5);
SNRS_Y_SCALE_SP5 = (S5 > 0) ? (MINT32)(S5 + 0.5) : (MINT32)(S5 - 0.5);
SNRS_Y_SCALE_SP6 = (S6 > 0) ? (MINT32)(S6 + 0.5) : (MINT32)(S6 - 0.5);
SNRS_Y_SCALE_SP7 = (S7 > 0) ? (MINT32)(S7 + 0.5) : (MINT32)(S7 - 0.5);
}
    SNRS_Y_SCALE_SP7 =\
InterConvert2Pos(SNRS_Y_SCALE_SP7, 32);
    SNRS_Y_SCALE_SP6 =\
InterConvert2Pos(SNRS_Y_SCALE_SP6, 32);
    SNRS_Y_SCALE_SP5 =\
InterConvert2Pos(SNRS_Y_SCALE_SP5, 32);
    SNRS_Y_SCALE_SP4 =\
InterConvert2Pos(SNRS_Y_SCALE_SP4, 32);
    SNRS_Y_SCALE_SP3 =\
InterConvert2Pos(SNRS_Y_SCALE_SP3, 32);
    SNRS_Y_SCALE_SP2 =\
InterConvert2Pos(SNRS_Y_SCALE_SP2, 32);
    SNRS_Y_SCALE_SP1 =\
InterConvert2Pos(SNRS_Y_SCALE_SP1, 32);
    SNRS_Y_SCALE_SP0 =\
InterConvert2Pos(SNRS_Y_SCALE_SP0, 32);
#ifndef SNRS_USE_META_BUFFER
    rSmoothSNRS.SNRS_Y_SCALE_SP7 =\
SNRS_Y_SCALE_SP7;
    rSmoothSNRS.SNRS_Y_SCALE_SP6 =\
SNRS_Y_SCALE_SP6;
    rSmoothSNRS.SNRS_Y_SCALE_SP5 =\
SNRS_Y_SCALE_SP5;
    rSmoothSNRS.SNRS_Y_SCALE_SP4 =\
SNRS_Y_SCALE_SP4;
    rSmoothSNRS.SNRS_Y_SCALE_SP3 =\
SNRS_Y_SCALE_SP3;
    rSmoothSNRS.SNRS_Y_SCALE_SP2 =\
SNRS_Y_SCALE_SP2;
    rSmoothSNRS.SNRS_Y_SCALE_SP1 =\
SNRS_Y_SCALE_SP1;
    rSmoothSNRS.SNRS_Y_SCALE_SP0 =\
SNRS_Y_SCALE_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT7, SNRS_Y_SCALE_SP7) =\
SNRS_Y_SCALE_SP7;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT6, SNRS_Y_SCALE_SP6) =\
SNRS_Y_SCALE_SP6;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT6, SNRS_Y_SCALE_SP5) =\
SNRS_Y_SCALE_SP5;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT6, SNRS_Y_SCALE_SP4) =\
SNRS_Y_SCALE_SP4;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT6, SNRS_Y_SCALE_SP3) =\
SNRS_Y_SCALE_SP3;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT5, SNRS_Y_SCALE_SP2) =\
SNRS_Y_SCALE_SP2;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT5, SNRS_Y_SCALE_SP1) =\
SNRS_Y_SCALE_SP1;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_Y4LUT5, SNRS_Y_SCALE_SP0) =\
SNRS_Y_SCALE_SP0;
#endif

MINT32 SNRS_SLK_SP2 = 0;
MINT32 SNRS_SLK_SP1 = 0;
MINT32 SNRS_SLK_SP0 = 0;
{
double S0 = (SNRS_SLK_X1 == 0) ? 0 : \
    128 * (SNRS_SLK_GAIN1 - SNRS_SLK_GAIN0) / (SNRS_SLK_X1 - 0);
double S1 = (SNRS_SLK_X2 == SNRS_SLK_X1) ? 0 : \
    128 * (SNRS_SLK_GAIN2 - SNRS_SLK_GAIN1) / (SNRS_SLK_X2 - SNRS_SLK_X1);
double S2 = (SNRS_SLK_X3 == SNRS_SLK_X2) ? 0 : \
    128 * (SNRS_SLK_GAIN3 - SNRS_SLK_GAIN2) / (SNRS_SLK_X3 - SNRS_SLK_X2);

S0 = (S0 > 31) ? 31 : ((S0 < -31) ? -31 : S0);
S1 = (S1 > 31) ? 31 : ((S1 < -31) ? -31 : S1);
S2 = (S2 > 31) ? 31 : ((S2 < -31) ? -31 : S2);

SNRS_SLK_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNRS_SLK_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNRS_SLK_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    SNRS_SLK_SP2 =\
InterConvert2Pos(SNRS_SLK_SP2, 64);
    SNRS_SLK_SP1 =\
InterConvert2Pos(SNRS_SLK_SP1, 64);
    SNRS_SLK_SP0 =\
InterConvert2Pos(SNRS_SLK_SP0, 64);
#ifndef SNRS_USE_META_BUFFER
    rSmoothSNRS.SNRS_SLK_SP2 =\
SNRS_SLK_SP2;
    rSmoothSNRS.SNRS_SLK_SP1 =\
SNRS_SLK_SP1;
    rSmoothSNRS.SNRS_SLK_SP0 =\
SNRS_SLK_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK3, SNRS_SLK_SP2) =\
SNRS_SLK_SP2;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK3, SNRS_SLK_SP1) =\
SNRS_SLK_SP1;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_SLK3, SNRS_SLK_SP0) =\
SNRS_SLK_SP0;
#endif

MINT32 SNRS_Y_HF_ACT_SP3 = 0;
MINT32 SNRS_Y_HF_ACT_SP2 = 0;
MINT32 SNRS_Y_HF_ACT_SP1 = 0;
MINT32 SNRS_Y_HF_ACT_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = SNRS_Y_HF_ACT_X1;
MINT32 x2 = SNRS_Y_HF_ACT_X2;
MINT32 x3 = SNRS_Y_HF_ACT_X3;
MINT32 x4 = SNRS_Y_HF_ACT_X4;
MINT32 y0 = SNRS_Y_HF_ACT_Y0;
MINT32 y1 = SNRS_Y_HF_ACT_Y1;
MINT32 y2 = SNRS_Y_HF_ACT_Y2;
MINT32 y3 = SNRS_Y_HF_ACT_Y3;
MINT32 y4 = SNRS_Y_HF_ACT_Y4;
double slope_prc = 8;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);
double S3 = (x4 == x3) ? 0 : slope_prc * (y4 - y3) / (x4 - x3);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);
S3 = (S3 > slope_max) ? slope_max : ((S3 < slope_min) ? slope_min : S3);

SNRS_Y_HF_ACT_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNRS_Y_HF_ACT_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNRS_Y_HF_ACT_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
SNRS_Y_HF_ACT_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
}
    SNRS_Y_HF_ACT_SP3 =\
InterConvert2Pos(SNRS_Y_HF_ACT_SP3, 64);
    SNRS_Y_HF_ACT_SP2 =\
InterConvert2Pos(SNRS_Y_HF_ACT_SP2, 64);
    SNRS_Y_HF_ACT_SP1 =\
InterConvert2Pos(SNRS_Y_HF_ACT_SP1, 64);
    SNRS_Y_HF_ACT_SP0 =\
InterConvert2Pos(SNRS_Y_HF_ACT_SP0, 64);
#ifndef SNRS_USE_META_BUFFER
    rSmoothSNRS.SNRS_Y_HF_ACT_SP3 =\
SNRS_Y_HF_ACT_SP3;
    rSmoothSNRS.SNRS_Y_HF_ACT_SP2 =\
SNRS_Y_HF_ACT_SP2;
    rSmoothSNRS.SNRS_Y_HF_ACT_SP1 =\
SNRS_Y_HF_ACT_SP1;
    rSmoothSNRS.SNRS_Y_HF_ACT_SP0 =\
SNRS_Y_HF_ACT_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT4, SNRS_Y_HF_ACT_SP3) =\
SNRS_Y_HF_ACT_SP3;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT3, SNRS_Y_HF_ACT_SP2) =\
SNRS_Y_HF_ACT_SP2;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT3, SNRS_Y_HF_ACT_SP1) =\
SNRS_Y_HF_ACT_SP1;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_ACT3, SNRS_Y_HF_ACT_SP0) =\
SNRS_Y_HF_ACT_SP0;
#endif

MINT32 SNRS_Y_HF_LUMA_SP3 = 0;
MINT32 SNRS_Y_HF_LUMA_SP2 = 0;
MINT32 SNRS_Y_HF_LUMA_SP1 = 0;
MINT32 SNRS_Y_HF_LUMA_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = SNRS_Y_HF_LUMA_X1;
MINT32 x2 = SNRS_Y_HF_LUMA_X2;
MINT32 x3 = SNRS_Y_HF_LUMA_X3;
MINT32 x4 = SNRS_Y_HF_LUMA_X4;

MINT32 y0 = SNRS_Y_HF_LUMA_Y0;
MINT32 y1 = SNRS_Y_HF_LUMA_Y1;
MINT32 y2 = SNRS_Y_HF_LUMA_Y2;
MINT32 y3 = SNRS_Y_HF_LUMA_Y3;
MINT32 y4 = SNRS_Y_HF_LUMA_Y4;

double slope_prc = 8;
MINT32 slope_min = -31;
MINT32 slope_max = 31;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);
double S3 = (x4 == x3) ? 0 : slope_prc * (y4 - y3) / (x4 - x3);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);
S3 = (S3 > slope_max) ? slope_max : ((S3 < slope_min) ? slope_min : S3);

SNRS_Y_HF_LUMA_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
SNRS_Y_HF_LUMA_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
SNRS_Y_HF_LUMA_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
SNRS_Y_HF_LUMA_SP3 = (S3 > 0) ? (MINT32)(S3 + 0.5) : (MINT32)(S3 - 0.5);
}
    SNRS_Y_HF_LUMA_SP3 =\
InterConvert2Pos(SNRS_Y_HF_LUMA_SP3, 64);
    SNRS_Y_HF_LUMA_SP2 =\
InterConvert2Pos(SNRS_Y_HF_LUMA_SP2, 64);
    SNRS_Y_HF_LUMA_SP1 =\
InterConvert2Pos(SNRS_Y_HF_LUMA_SP1, 64);
    SNRS_Y_HF_LUMA_SP0 =\
InterConvert2Pos(SNRS_Y_HF_LUMA_SP0, 64);
#ifndef SNRS_USE_META_BUFFER
    rSmoothSNRS.SNRS_Y_HF_LUMA_SP3 =\
SNRS_Y_HF_LUMA_SP3;
    rSmoothSNRS.SNRS_Y_HF_LUMA_SP2 =\
SNRS_Y_HF_LUMA_SP2;
    rSmoothSNRS.SNRS_Y_HF_LUMA_SP1 =\
SNRS_Y_HF_LUMA_SP1;
    rSmoothSNRS.SNRS_Y_HF_LUMA_SP0 =\
SNRS_Y_HF_LUMA_SP0;
#else
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA4, SNRS_Y_HF_LUMA_SP3) =\
SNRS_Y_HF_LUMA_SP3;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA3, SNRS_Y_HF_LUMA_SP2) =\
SNRS_Y_HF_LUMA_SP2;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA3, SNRS_Y_HF_LUMA_SP1) =\
SNRS_Y_HF_LUMA_SP1;
    GET_PARAM_FROM_META(rSmoothSNRS, SNRS_HF_LUMA3, SNRS_Y_HF_LUMA_SP0) =\
SNRS_Y_HF_LUMA_SP0;
#endif

    // logging
        INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_SCALE_SP7 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_SCALE_SP7, \
SNRS_Y_SCALE_SP7, \
rUpperLowerSNRS.SNRS_Y_SCALE_SP7);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_SCALE_SP6 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_SCALE_SP6, \
SNRS_Y_SCALE_SP6, \
rUpperLowerSNRS.SNRS_Y_SCALE_SP6);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_SCALE_SP5 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_SCALE_SP5, \
SNRS_Y_SCALE_SP5, \
rUpperLowerSNRS.SNRS_Y_SCALE_SP5);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_SCALE_SP4 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_SCALE_SP4, \
SNRS_Y_SCALE_SP4, \
rUpperLowerSNRS.SNRS_Y_SCALE_SP4);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_SCALE_SP3 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_SCALE_SP3, \
SNRS_Y_SCALE_SP3, \
rUpperLowerSNRS.SNRS_Y_SCALE_SP3);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_SCALE_SP2 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_SCALE_SP2, \
SNRS_Y_SCALE_SP2, \
rUpperLowerSNRS.SNRS_Y_SCALE_SP2);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_SCALE_SP1 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_SCALE_SP1, \
SNRS_Y_SCALE_SP1, \
rUpperLowerSNRS.SNRS_Y_SCALE_SP1);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_SCALE_SP0 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_SCALE_SP0, \
SNRS_Y_SCALE_SP0, \
rUpperLowerSNRS.SNRS_Y_SCALE_SP0);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_SLK_SP2 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_SLK_SP2, \
SNRS_SLK_SP2, \
rUpperLowerSNRS.SNRS_SLK_SP2);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_SLK_SP1 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_SLK_SP1, \
SNRS_SLK_SP1, \
rUpperLowerSNRS.SNRS_SLK_SP1);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_SLK_SP0 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_SLK_SP0, \
SNRS_SLK_SP0, \
rUpperLowerSNRS.SNRS_SLK_SP0);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_HF_ACT_SP3 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_HF_ACT_SP3, \
SNRS_Y_HF_ACT_SP3, \
rUpperLowerSNRS.SNRS_Y_HF_ACT_SP3);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_HF_ACT_SP2 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_HF_ACT_SP2, \
SNRS_Y_HF_ACT_SP2, \
rUpperLowerSNRS.SNRS_Y_HF_ACT_SP2);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_HF_ACT_SP1 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_HF_ACT_SP1, \
SNRS_Y_HF_ACT_SP1, \
rUpperLowerSNRS.SNRS_Y_HF_ACT_SP1);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_HF_ACT_SP0 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_HF_ACT_SP0, \
SNRS_Y_HF_ACT_SP0, \
rUpperLowerSNRS.SNRS_Y_HF_ACT_SP0);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_HF_LUMA_SP3 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_HF_LUMA_SP3, \
SNRS_Y_HF_LUMA_SP3, \
rUpperLowerSNRS.SNRS_Y_HF_LUMA_SP3);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_HF_LUMA_SP2 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_HF_LUMA_SP2, \
SNRS_Y_HF_LUMA_SP2, \
rUpperLowerSNRS.SNRS_Y_HF_LUMA_SP2);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_HF_LUMA_SP1 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_HF_LUMA_SP1, \
SNRS_Y_HF_LUMA_SP1, \
rUpperLowerSNRS.SNRS_Y_HF_LUMA_SP1);
    INTER_LOG_IF(DB_enable_SNRS, \
"[L,S,U]SNRS_Y_HF_LUMA_SP0 = %d, %d, %d", \
rLowerLowerSNRS.SNRS_Y_HF_LUMA_SP0, \
SNRS_Y_HF_LUMA_SP0, \
rUpperLowerSNRS.SNRS_Y_HF_LUMA_SP0);
}

// interpolation core
#ifndef SNRS_USE_META_BUFFER
  #define FOR_SNRS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_V1, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_U1, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_Y1, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_V0, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_U0, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_Y0, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_PRC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TABLE_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_BASE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_LINK, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_C_FLT_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_FLT_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_NLM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_NLM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_NLM_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_NLM_ACT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_IM_DECT_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_IM_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_IM_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SLOPE_H_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SLOPE_V_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_VERT_SIGMA, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_VERT_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_CEN_GAIN_HI_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_CEN_GAIN_LO_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_VAR_TH0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_VAR_TH1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_VAR_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_EDGE_TH0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_EDGE_TH1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY0, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_SP8, 4, 32) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_GAIN3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_GAIN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_GAIN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_GAIN0, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_SP3, 4, 64) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_STD_ADAPTIVE_L0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_STD_ADAPTIVE_L1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_STD_TO_ACT_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_ACT_TO_STD_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_ACT_DIF_LO_TH, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_ACT_DIF_GAIN, 4, 16) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_ACT_DIF_HI_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_ACT_CEN_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_ACT_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_ACT_CEN_OFT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L0_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L1_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_C_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG_ACC, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L1_RNG_RAT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_BAL_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_BAL_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_CORE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_CORE_TH, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_SP4, 4, 64) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_X1, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_SP4, 4, 64) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_RSV, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, SNRS_RSV1, 2) \

#else
  #define FOR_SNRS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_TBL_PRC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_TABLE_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_TBL_BASE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_SLK_LINK, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_C_FLT_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_Y_FLT_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, SNRS_CON1, SNRS_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, SNRS_CON1, SNRS_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_Y_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_Y_SM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_Y_SM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_Y_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YNLM, SNRS_Y_NLM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YNLM, SNRS_Y_NLM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YNLM, SNRS_Y_NLM_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YNLM, SNRS_Y_NLM_ACT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YIMP, SNRS_Y_IM_DECT_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YIMP, SNRS_Y_IM_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YIMP, SNRS_Y_IM_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD2, SNRS_Y_SLOPE_H_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD2, SNRS_Y_SLOPE_V_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD2, SNRS_Y_VERT_SIGMA, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD2, SNRS_Y_VERT_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD1, SNRS_CEN_GAIN_HI_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD1, SNRS_CEN_GAIN_LO_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_VAR, SNRS_IPC_VAR_TH0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_VAR, SNRS_IPC_VAR_TH1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_VAR, SNRS_IPC_VAR_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_EDGE, SNRS_IPC_EDGE_TH0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_EDGE, SNRS_IPC_EDGE_TH1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_EDGE, SNRS_IPC_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT2, SNRS_Y_CPX8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT2, SNRS_Y_CPX7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT2, SNRS_Y_CPX6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT2, SNRS_Y_CPX5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT1, SNRS_Y_CPX4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT1, SNRS_Y_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT1, SNRS_Y_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT1, SNRS_Y_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT5, SNRS_Y_SCALE_CPY8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT4, SNRS_Y_SCALE_CPY7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT4, SNRS_Y_SCALE_CPY6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT4, SNRS_Y_SCALE_CPY5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT4, SNRS_Y_SCALE_CPY4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT3, SNRS_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT3, SNRS_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT3, SNRS_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT3, SNRS_Y_SCALE_CPY0, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT7, SNRS_Y_SCALE_SP8, 4, 32) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK1, SNRS_SLK_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK1, SNRS_SLK_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK1, SNRS_SLK_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK2, SNRS_SLK_GAIN3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK2, SNRS_SLK_GAIN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK2, SNRS_SLK_GAIN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK2, SNRS_SLK_GAIN0, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK3, SNRS_SLK_SP3, 4, 64) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK4, SNRS_SLK_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STD1, SNRS_STD_ADAPTIVE_L0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STD1, SNRS_STD_ADAPTIVE_L1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STD1, SNRS_STD_TO_ACT_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STD1, SNRS_ACT_TO_STD_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT1, SNRS_ACT_DIF_LO_TH, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT1, SNRS_ACT_DIF_GAIN, 4, 16) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT1, SNRS_ACT_DIF_HI_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT2, SNRS_Y_ACT_CEN_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT2, SNRS_Y_ACT_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT2, SNRS_Y_ACT_CEN_OFT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON1, SNRS_Y_L0_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON1, SNRS_Y_L1_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON3, SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON3, SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON4, SNRS_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON4, SNRS_Y_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON4, SNRS_C_STD_V_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON4, SNRS_FLT_RNG_ACC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON5, SNRS_FLT_RNG1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON5, SNRS_FLT_RNG2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON6, SNRS_FLT_RNG3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON6, SNRS_FLT_RNG4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YLVL0, SNRS_Y_L1_RNG_RAT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YLVL0, SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YLVL1, SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YLVL1, SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_BAL_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_BAL_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_CORE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_CORE_TH, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT4, SNRS_Y_HF_ACT_SP4, 4, 64) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT3, SNRS_Y_HF_ACT_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT1, SNRS_Y_HF_ACT_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT1, SNRS_Y_HF_ACT_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT1, SNRS_Y_HF_ACT_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT1, SNRS_Y_HF_ACT_X1, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA4, SNRS_Y_HF_LUMA_SP4, 4, 64) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA3, SNRS_Y_HF_LUMA_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACTC, SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, SNRS_ACTC, SNRS_RSV, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_RSV1, SNRS_RSV1, 2) \

#endif

// interpolation log
#ifndef SNRS_USE_META_BUFFER
  #define FOR_SNRS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_V1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_U1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_V0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_U0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_PRC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TABLE_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_TBL_BASE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_LINK) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_C_FLT_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_FLT_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SM_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SM_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_C_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_NLM_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_NLM_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_NLM_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_NLM_ACT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_IM_DECT_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_IM_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_IM_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SLOPE_H_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SLOPE_V_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_VERT_SIGMA) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_VERT_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_CEN_GAIN_HI_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_CEN_GAIN_LO_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_VAR_TH0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_VAR_TH1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_VAR_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_EDGE_TH0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_EDGE_TH1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_IPC_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_SCALE_SP8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_GAIN3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_GAIN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_GAIN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_GAIN0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_SLK_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_STD_ADAPTIVE_L0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_STD_ADAPTIVE_L1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_STD_TO_ACT_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_ACT_TO_STD_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_ACT_DIF_LO_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_ACT_DIF_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_ACT_DIF_HI_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_ACT_CEN_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_ACT_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_ACT_CEN_OFT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L0_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L1_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_STD_V_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_C_STD_V_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG_ACC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_FLT_RNG4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L1_RNG_RAT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_BAL_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_BAL_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_CORE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_SP4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_ACT_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_SP4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_Y_HF_LUMA_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_RSV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, SNRS_RSV1) \

#else
  #define FOR_SNRS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_TBL_PRC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_TABLE_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_TBL_BASE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_SLK_LINK) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_C_FLT_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_CON1, SNRS_Y_FLT_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNRS_CON1, SNRS_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNRS_CON1, SNRS_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_Y_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_Y_SM_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_Y_SM_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_C_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SM_EDGE, SNRS_Y_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YNLM, SNRS_Y_NLM_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YNLM, SNRS_Y_NLM_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YNLM, SNRS_Y_NLM_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YNLM, SNRS_Y_NLM_ACT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YIMP, SNRS_Y_IM_DECT_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YIMP, SNRS_Y_IM_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YIMP, SNRS_Y_IM_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD2, SNRS_Y_SLOPE_H_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD2, SNRS_Y_SLOPE_V_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD2, SNRS_Y_VERT_SIGMA) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD2, SNRS_Y_VERT_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD1, SNRS_CEN_GAIN_HI_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YAD1, SNRS_CEN_GAIN_LO_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_VAR, SNRS_IPC_VAR_TH0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_VAR, SNRS_IPC_VAR_TH1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_VAR, SNRS_IPC_VAR_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_EDGE, SNRS_IPC_EDGE_TH0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_EDGE, SNRS_IPC_EDGE_TH1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_IPC_EDGE, SNRS_IPC_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT2, SNRS_Y_CPX8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT2, SNRS_Y_CPX7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT2, SNRS_Y_CPX6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT2, SNRS_Y_CPX5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT1, SNRS_Y_CPX4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT1, SNRS_Y_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT1, SNRS_Y_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT1, SNRS_Y_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT5, SNRS_Y_SCALE_CPY8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT4, SNRS_Y_SCALE_CPY7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT4, SNRS_Y_SCALE_CPY6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT4, SNRS_Y_SCALE_CPY5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT4, SNRS_Y_SCALE_CPY4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT3, SNRS_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT3, SNRS_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT3, SNRS_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT3, SNRS_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_Y4LUT7, SNRS_Y_SCALE_SP8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNRS_SLK1, SNRS_SLK_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNRS_SLK1, SNRS_SLK_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNRS_SLK1, SNRS_SLK_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK2, SNRS_SLK_GAIN3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK2, SNRS_SLK_GAIN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK2, SNRS_SLK_GAIN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK2, SNRS_SLK_GAIN0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK3, SNRS_SLK_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_SLK4, SNRS_SLK_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STD1, SNRS_STD_ADAPTIVE_L0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STD1, SNRS_STD_ADAPTIVE_L1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STD1, SNRS_STD_TO_ACT_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STD1, SNRS_ACT_TO_STD_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT1, SNRS_ACT_DIF_LO_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT1, SNRS_ACT_DIF_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT1, SNRS_ACT_DIF_HI_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT2, SNRS_Y_ACT_CEN_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT2, SNRS_Y_ACT_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_ACT2, SNRS_Y_ACT_CEN_OFT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON1, SNRS_Y_L0_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON1, SNRS_Y_L1_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON3, SNRS_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON3, SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON4, SNRS_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON4, SNRS_Y_STD_V_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON4, SNRS_C_STD_V_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON4, SNRS_FLT_RNG_ACC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON5, SNRS_FLT_RNG1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON5, SNRS_FLT_RNG2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON6, SNRS_FLT_RNG3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_STDCON6, SNRS_FLT_RNG4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YLVL0, SNRS_Y_L1_RNG_RAT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YLVL0, SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YLVL1, SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_YLVL1, SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_BAL_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_BAL_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_CORE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_COR, SNRS_Y_HF_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT4, SNRS_Y_HF_ACT_SP4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT3, SNRS_Y_HF_ACT_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT2, SNRS_Y_HF_ACT_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT1, SNRS_Y_HF_ACT_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT1, SNRS_Y_HF_ACT_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT1, SNRS_Y_HF_ACT_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_ACT1, SNRS_Y_HF_ACT_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA4, SNRS_Y_HF_LUMA_SP4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA3, SNRS_Y_HF_LUMA_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA2, SNRS_Y_HF_LUMA_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    SNRS_HF_LUMA1, SNRS_Y_HF_LUMA_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNRS_ACTC, SNRS_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNRS_ACTC, SNRS_RSV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, SNRS_RSV1, SNRS_RSV1) \

#endif

template <class T>
MVOID Smooth_SNRS(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrs_Param const& rUpperLowerSNRS,
    isp_snrs_Param const& rLowerLowerSNRS,
    isp_snrs_Param const& rUpperUpperSNRS,
    isp_snrs_Param const& rLowerUpperSNRS,
    T& rSmoothSNRS) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNRS settings for upper ISO, lower Zoom
    // SNRS settings for lower ISO, lower Zoom
    // SNRS settings for upper ISO, upper Zoom
    // SNRS settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNRS =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snrs.enable", 0);

    INTER_LOG_IF(DB_enable_SNRS,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_SNRS, \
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

    FOR_SNRS_ELEMENTS_INTPL(rSmoothSNRS, \
      rLowerLowerSNRS, rUpperLowerSNRS, \
      rLowerUpperSNRS, rUpperUpperSNRS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_SNRS != 0) {
      FOR_SNRS_ELEMENTS_LOG(rSmoothSNRS, \
        rLowerLowerSNRS, rUpperLowerSNRS, \
        rLowerUpperSNRS, rUpperUpperSNRS, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_SNRS)
    }

    Smooth_SNRS_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerSNRS, \
      rLowerLowerSNRS, \
      rUpperUpperSNRS, \
      rLowerUpperSNRS, \
      rSmoothSNRS);
}

template <class T>
MVOID Smooth_SNRS_TBL(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrstbl_Param const& rUpperLowerSNRS_TBL,
    isp_snrstbl_Param const& rLowerLowerSNRS_TBL,
    isp_snrstbl_Param const& rUpperUpperSNRS_TBL,
    isp_snrstbl_Param const& rLowerUpperSNRS_TBL,
    T& rSmoothSNRS_TBL) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SNRS_TBL settings for upper ISO, lower Zoom
    // SNRS_TBL settings for lower ISO, lower Zoom
    // SNRS_TBL settings for upper ISO, upper Zoom
    // SNRS_TBL settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SNRS_TBL =
      mtk::isphal::GET_PROP("vendor.debug.smooth_snrstbl.enable", 0);

    INTER_LOG_IF(DB_enable_SNRS_TBL,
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

    isp_snrstbl_Param rLower = \
      rLowerLowerSNRS_TBL;
    isp_snrstbl_Param rUpper = \
      rUpperLowerSNRS_TBL;

    for (int i = 0; i < SNR_TBL_NUM; ++i) {
      #ifndef SNRS_TBL_USE_META_BUFFER
        rSmoothSNRS_TBL.SNRS_LUT[i] = InterParam1D(
          RATIO_ISO_lo, RATIO_ISO_up,
          rLower.SNRS_LUT[i], rUpper.SNRS_LUT[i], 2);
      #else
        GET_PARAM_FROM_META(rSmoothSNRS_TBL, \
          SNRS_LUT, SNRS_LUT[i]) \
          = InterParam1D(
            RATIO_ISO_lo, RATIO_ISO_up,
            rLower.SNRS_LUT[i], rUpper.SNRS_LUT[i], 2);
      #endif
    }
    // logging
    #ifndef SNRS_TBL_USE_META_BUFFER
    if (DB_enable_SNRS_TBL) {
      INTER_LOG_IF(DB_enable_SNRS_TBL, \
        "[S,L,U]SNR_LUT[0] = %d, %d, %d", \
        rSmoothSNRS_TBL.SNRS_LUT[0], \
        rLower.SNRS_LUT[0], \
        rUpper.SNRS_LUT[0]);
      INTER_LOG_IF(DB_enable_SNRS_TBL, \
        "[S,L,U]SNR_LUT[127] = %d, %d, %d", \
        rSmoothSNRS_TBL.SNRS_LUT[127], \
        rLower.SNRS_LUT[127], \
        rUpper.SNRS_LUT[127]);
      INTER_LOG_IF(DB_enable_SNRS_TBL, \
        "[S,L,U]SNR_LUT[255] = %d, %d, %d", \
        rSmoothSNRS_TBL.SNRS_LUT[255], \
        rLower.SNRS_LUT[255], \
        rUpper.SNRS_LUT[255]);
    }
    #endif
}

#ifndef SNRS_USE_META_BUFFER
template MVOID Smooth_SNRS_0<isp_snrs_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrs_Param const& rUpperLowerSNRS,
    isp_snrs_Param const& rLowerLowerSNRS,
    isp_snrs_Param const& rUpperUpperSNRS,
    isp_snrs_Param const& rLowerUpperSNRS,
    isp_snrs_Param& rSmoothSNRS);

template MVOID Smooth_SNRS<isp_snrs_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrs_Param const& rUpperLowerSNRS,
    isp_snrs_Param const& rLowerLowerSNRS,
    isp_snrs_Param const& rUpperUpperSNRS,
    isp_snrs_Param const& rLowerUpperSNRS,
    isp_snrs_Param& rSmoothSNRS);
#else
SMOOTH_SNRS_META_TEMPLATE
#endif

#ifndef SNRS_TBL_USE_META_BUFFER
template MVOID Smooth_SNRS_TBL<isp_snrstbl_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_snrstbl_Param const& rUpperLowerSNRS_TBL,
    isp_snrstbl_Param const& rLowerLowerSNRS_TBL,
    isp_snrstbl_Param const& rUpperUpperSNRS_TBL,
    isp_snrstbl_Param const& rLowerUpperSNRS_TBL,
    isp_snrstbl_Param& rSmoothSNRS_TBL);
#else
SMOOTH_SNRS_TBL_META_TEMPLATE
#endif
