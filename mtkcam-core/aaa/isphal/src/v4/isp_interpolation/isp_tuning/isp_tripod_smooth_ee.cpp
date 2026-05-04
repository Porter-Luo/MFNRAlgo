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
MVOID Tripod_Smooth_EE_0(
    double RATIO_lo,
    isp_ee_Param const& rUpperEE,
    isp_ee_Param const& rLowerEE,
    T& rSmoothEE) {
    // Smooth Ratio
    // EE settings for current frame
    // EE settings for previous frame
    // Output
    uint32_t DB_enable_EE =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_ee.enable", 0);

    INTER_LOG_IF(DB_enable_EE,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    double RATIO_up = 0;

    RATIO_up = 1.0 - RATIO_lo;

    // pre load value assignment
    #ifndef EE_USE_META_BUFFER
MINT32 EE_GLUT_Y1 =\
rSmoothEE.EE_GLUT_Y1;
MINT32 EE_GLUT_X1 =\
rSmoothEE.EE_GLUT_X1;
MINT32 EE_GLUT_Y2 =\
rSmoothEE.EE_GLUT_Y2;
MINT32 EE_GLUT_X2 =\
rSmoothEE.EE_GLUT_X2;
MINT32 EE_GLUT_Y3 =\
rSmoothEE.EE_GLUT_Y3;
MINT32 EE_GLUT_X3 =\
rSmoothEE.EE_GLUT_X3;
MINT32 EE_GLUT_Y4 =\
rSmoothEE.EE_GLUT_Y4;
MINT32 EE_GLUT_X4 =\
rSmoothEE.EE_GLUT_X4;
#else
MINT32 EE_GLUT_Y1 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_1, EE_GLUT_Y1);
MINT32 EE_GLUT_X1 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_1, EE_GLUT_X1);
MINT32 EE_GLUT_Y2 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_2, EE_GLUT_Y2);
MINT32 EE_GLUT_X2 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_2, EE_GLUT_X2);
MINT32 EE_GLUT_Y3 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_3, EE_GLUT_Y3);
MINT32 EE_GLUT_X3 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_3, EE_GLUT_X3);
MINT32 EE_GLUT_Y4 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_4, EE_GLUT_Y4);
MINT32 EE_GLUT_X4 =\
GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_4, EE_GLUT_X4);
#endif

// find pseudo Y5 by Y4 & S5 by manual added
MINT32 pre_EE_GLUT_S5 =\
rLowerEE.EE_GLUT_S5;
MINT32 pos_EE_GLUT_S5 =\
rUpperEE.EE_GLUT_S5;

pre_EE_GLUT_S5 =\
InterConvert2Neg(pre_EE_GLUT_S5, 256);
pos_EE_GLUT_S5 =\
InterConvert2Neg(pos_EE_GLUT_S5, 256);

MINT32 pre_S5_sign =\
(pre_EE_GLUT_S5 >= 0) ? 1 : -1;
MINT32 pre_EE_GLUT_Y5 =\
rLowerEE.EE_GLUT_Y4 + (pre_EE_GLUT_S5 *
(255 - rLowerEE.EE_GLUT_X4) + 8 * pre_S5_sign) / 16;
MINT32 pos_S5_sign =\
(pos_EE_GLUT_S5 >= 0) ? 1 : -1;
MINT32 pos_EE_GLUT_Y5 =\
rUpperEE.EE_GLUT_Y4 + (pos_EE_GLUT_S5 *
(255 - rUpperEE.EE_GLUT_X4) + 8 * pos_S5_sign) / 16;
MINT32 EE_GLUT_Y5 = \
InterParam1D(RATIO_lo, \
RATIO_up, \
pre_EE_GLUT_Y5, \
pos_EE_GLUT_Y5, \
0);

    // Slope Calculation
MINT32 EE_GLUT_S1 = 0;
MINT32 EE_GLUT_S2 = 0;
MINT32 EE_GLUT_S3 = 0;
MINT32 EE_GLUT_S4 = 0;
MINT32 EE_GLUT_S5 = 0;
{
    MINT32 S1 = (EE_GLUT_X1 == 0) ? 0 : \
        (MINT32)(static_cast<double>(EE_GLUT_Y1 << 4) / \
        static_cast<double>(EE_GLUT_X1) + 0.5);

    EE_GLUT_S1 = (S1 > 127) ? 127 : S1;

    if ((EE_GLUT_Y2 - EE_GLUT_Y1) > 0) {
        MINT32 S2 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y2 - EE_GLUT_Y1) << 4) / \
            static_cast<double>(EE_GLUT_X2 - EE_GLUT_X1) + 0.5);
        EE_GLUT_S2 = (S2 > 127) ? 127 : S2;
    } else {
        MINT32 S2 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y2 - EE_GLUT_Y1) << 4) / \
            static_cast<double>(EE_GLUT_X2 - EE_GLUT_X1) - 0.5);
        EE_GLUT_S2 = (S2 < -128) ? -128 : S2;
    }

    if ((EE_GLUT_Y3 - EE_GLUT_Y2) > 0) {
        MINT32 S3 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y3 - EE_GLUT_Y2) << 4) / \
            static_cast<double>(EE_GLUT_X3 - EE_GLUT_X2) + 0.5);
        EE_GLUT_S3 = (S3 > 127) ? 127 : S3;
    } else {
        MINT32 S3 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y3 - EE_GLUT_Y2) << 4) / \
            static_cast<double>(EE_GLUT_X3 - EE_GLUT_X2) - 0.5);
        EE_GLUT_S3 = (S3 < -128) ? -128 : S3;
    }

    if ((EE_GLUT_Y4 - EE_GLUT_Y3) > 0) {
        MINT32 S4 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y4 - EE_GLUT_Y3) << 4) / \
            static_cast<double>(EE_GLUT_X4 - EE_GLUT_X3) + 0.5);
        EE_GLUT_S4 = (S4 > 127) ? 127 : S4;
    } else {
        MINT32 S4 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y4 - EE_GLUT_Y3) << 4) / \
            static_cast<double>(EE_GLUT_X4 - EE_GLUT_X3) - 0.5);
        EE_GLUT_S4 = (S4 < -128) ? -128 : S4;
    }

    if ((EE_GLUT_Y5 - EE_GLUT_Y4) > 0) {
        MINT32 S5 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y5 - EE_GLUT_Y4) << 4) / \
            static_cast<double>(255 - EE_GLUT_X4) + 0.5);
        EE_GLUT_S5 = (S5 > 127) ? 127 : S5;
    } else {
        MINT32 S5 = \
            (MINT32)(static_cast<double>((EE_GLUT_Y5 - EE_GLUT_Y4) << 4) / \
            static_cast<double>(255 - EE_GLUT_X4) - 0.5);
        EE_GLUT_S5 = (S5 < -128) ? -128 : S5;
    }
}
    EE_GLUT_S1 =\
InterConvert2Pos(EE_GLUT_S1, 256);
    EE_GLUT_S2 =\
InterConvert2Pos(EE_GLUT_S2, 256);
    EE_GLUT_S3 =\
InterConvert2Pos(EE_GLUT_S3, 256);
    EE_GLUT_S4 =\
InterConvert2Pos(EE_GLUT_S4, 256);
    EE_GLUT_S5 =\
InterConvert2Pos(EE_GLUT_S5, 256);
#ifndef EE_USE_META_BUFFER
    rSmoothEE.EE_GLUT_S1 =\
EE_GLUT_S1;
    rSmoothEE.EE_GLUT_S2 =\
EE_GLUT_S2;
    rSmoothEE.EE_GLUT_S3 =\
EE_GLUT_S3;
    rSmoothEE.EE_GLUT_S4 =\
EE_GLUT_S4;
    rSmoothEE.EE_GLUT_S5 =\
EE_GLUT_S5;
#else
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_1, EE_GLUT_S1) =\
EE_GLUT_S1;
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_2, EE_GLUT_S2) =\
EE_GLUT_S2;
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_3, EE_GLUT_S3) =\
EE_GLUT_S3;
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_4, EE_GLUT_S4) =\
EE_GLUT_S4;
    GET_PARAM_FROM_META(rSmoothEE, EE_GLUT_CTRL_5, EE_GLUT_S5) =\
EE_GLUT_S5;
#endif

    // logging
        INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S1 = %d, %d, %d", \
rLowerEE.EE_GLUT_S1, \
EE_GLUT_S1, \
rUpperEE.EE_GLUT_S1);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S2 = %d, %d, %d", \
rLowerEE.EE_GLUT_S2, \
EE_GLUT_S2, \
rUpperEE.EE_GLUT_S2);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S3 = %d, %d, %d", \
rLowerEE.EE_GLUT_S3, \
EE_GLUT_S3, \
rUpperEE.EE_GLUT_S3);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S4 = %d, %d, %d", \
rLowerEE.EE_GLUT_S4, \
EE_GLUT_S4, \
rUpperEE.EE_GLUT_S4);
    INTER_LOG_IF(DB_enable_EE, \
"[L,S,U]EE_GLUT_S5 = %d, %d, %d", \
rLowerEE.EE_GLUT_S5, \
EE_GLUT_S5, \
rUpperEE.EE_GLUT_S5);
}

// interpolation core
#ifndef EE_USE_META_BUFFER
  #define FOR_EE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H3_DI_BLND_OFST, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H2_DI_BLND_OFST, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H1_DI_BLND_OFST, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_HX_ISO_BLND_RAT, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H3_DI_BLND_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H2_DI_BLND_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H1_DI_BLND_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_FLT_CORE_TH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H3_FLT_CORE_TH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H2_FLT_CORE_TH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H1_FLT_CORE_TH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H3_GN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H2_GN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_H1_GN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MOD_Y6, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MOD_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MOD_Y2, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MOD_Y1, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MOD_Y0, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MOD_Y5, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MOD_Y4, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MOD_Y3, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_LINK_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_SLNK_GN_Y2, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_SLNK_GN_Y1, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_SLNK_GN_Y0, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_Y1, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_X1, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_Y2, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_X2, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_Y3, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_X3, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_Y4, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_X4, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_SL_DEC_Y, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_TH_MIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_TH_UND, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_GLUT_TH_OVR, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_DOT_TH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_DOT_REDUC_AMNT, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_OVRSH_CLIP_STR, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_RESP_SMO_STR, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_RESP_CLIP, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_MASTER_GN_POS, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_MASTER_GN_NEG, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_ST_LB, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_ST_UB, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_ST_OFST_RESP, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_ST_SL_RESP, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_ST_OFST_CE, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_ST_SL_CE, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CHR_MAXI, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CHR_MINI, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CHR_CNTST_LV, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MAXI, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_MINI, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_CNTST_LV, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_LUMA_LMT_DIFF, 4) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, EE_CE_SLMOD_Y2, 4, 16) \
  DEC_1D_SIGN_CAL(a, b, c, f, g, j, EE_CE_SLMOD_Y1, 4, 16) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CE_SLMOD_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CBOOST_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CBOOST_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CBOOST_LMT_L, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CBOOST_LMT_U, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CBOOST_YOFFSET_SEL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CBOOST_YOFFSET, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_CBOOST_YCONST, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC_EDS_TH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC_EDS_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_EDS_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_LUMA_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_LUMA_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_LUMA_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_HUE_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_HUE_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_HUE_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_SAT_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_SAT_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_SAT_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_AI_GAIN_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_AI_GAIN_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_AI_GAIN_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_CONF_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_EDGE_THR, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_EDGE_SLOPE, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_EDGE_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_LPF_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC1_LPF_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_EDS_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_LUMA_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_LUMA_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_LUMA_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_HUE_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_HUE_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_HUE_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_SAT_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_SAT_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_SAT_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_AI_GAIN_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_AI_GAIN_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_AI_GAIN_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_CONF_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_EDGE_THR, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_EDGE_SLOPE, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_EDGE_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_LPF_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC2_LPF_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_EDS_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_LUMA_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_LUMA_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_LUMA_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_HUE_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_HUE_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_HUE_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_SAT_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_SAT_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_SAT_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_AI_GAIN_THL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_AI_GAIN_THH, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_AI_GAIN_SL, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_CONF_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_EDGE_THR, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_EDGE_SLOPE, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_EDGE_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_LPF_EN, 5) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_PBC3_LPF_GAIN, 4) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, EE_AI_GAIN_PBC_LINK, 5) \

#else
  #define FOR_EE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_BLND_CTRL_1, EE_H3_DI_BLND_OFST, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_BLND_CTRL_1, EE_H2_DI_BLND_OFST, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_BLND_CTRL_1, EE_H1_DI_BLND_OFST, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_BLND_CTRL_2, EE_HX_ISO_BLND_RAT, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_BLND_CTRL_2, EE_H3_DI_BLND_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_BLND_CTRL_2, EE_H2_DI_BLND_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_BLND_CTRL_2, EE_H1_DI_BLND_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CORE_CTRL, EE_FLT_CORE_TH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CORE_CTRL, EE_H3_FLT_CORE_TH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CORE_CTRL, EE_H2_FLT_CORE_TH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CORE_CTRL, EE_H1_FLT_CORE_TH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GN_CTRL_1, EE_H3_GN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GN_CTRL_1, EE_H2_GN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GN_CTRL_1, EE_H1_GN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GN_CTRL_1, EE_LUMA_MOD_Y6, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_LUMA_CTRL_1, EE_LUMA_MOD_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y2, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y1, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y0, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y5, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y4, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y3, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_LUMA_SLNK_CTRL, EE_GLUT_LINK_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y2, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y1, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y0, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_1, EE_GLUT_Y1, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_1, EE_GLUT_X1, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_2, EE_GLUT_Y2, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_2, EE_GLUT_X2, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_3, EE_GLUT_Y3, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_3, EE_GLUT_X3, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_4, EE_GLUT_Y4, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_4, EE_GLUT_X4, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_GLUT_CTRL_5, EE_GLUT_SL_DEC_Y, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_6, EE_GLUT_TH_MIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_6, EE_GLUT_TH_UND, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GLUT_CTRL_6, EE_GLUT_TH_OVR, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_ARTIFACT_CTRL, EE_DOT_TH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_ARTIFACT_CTRL, EE_DOT_REDUC_AMNT, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_ARTIFACT_CTRL, EE_OVRSH_CLIP_STR, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_ARTIFACT_CTRL, EE_RESP_SMO_STR, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CLIP_CTRL, EE_RESP_CLIP, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GN_CTRL_2, EE_MASTER_GN_POS, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_GN_CTRL_2, EE_MASTER_GN_NEG, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_ST_CTRL_1, EE_ST_LB, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_ST_CTRL_1, EE_ST_UB, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_ST_CTRL_2, EE_ST_OFST_RESP, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_ST_CTRL_2, EE_ST_SL_RESP, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_ST_CTRL_2, EE_ST_OFST_CE, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_ST_CTRL_2, EE_ST_SL_CE, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CE_CTRL, EE_CHR_MAXI, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CE_CTRL, EE_CHR_MINI, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CE_CTRL, EE_CHR_CNTST_LV, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CE_CTRL, EE_LUMA_MAXI, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CE_CTRL, EE_LUMA_MINI, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CE_CTRL, EE_LUMA_CNTST_LV, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CE_CTRL, EE_LUMA_LMT_DIFF, 4) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y2, 4, 16) \
  DEC_1D_SIGN_CAL_META(a, b, c, f, g, j, \
    EE_CE_SL_CTRL, EE_CE_SLMOD_Y1, 4, 16) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CE_SL_CTRL, EE_CE_SLMOD_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_CBOOST_CTRL_1, EE_CBOOST_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_L, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CBOOST_CTRL_1, EE_CBOOST_LMT_U, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET_SEL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YCONST, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC_EDS_TH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC_EDS_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC1_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC1_EDS_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_0, EE_PBC1_LUMA_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_1, EE_PBC1_LUMA_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_1, EE_PBC1_LUMA_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_1, EE_PBC1_HUE_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_1, EE_PBC1_HUE_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_2, EE_PBC1_HUE_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_2, EE_PBC1_SAT_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_2, EE_PBC1_SAT_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_2, EE_PBC1_SAT_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_4, EE_PBC1_CONF_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_THR, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_4, EE_PBC1_EDGE_SLOPE, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_EDGE_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_LPF_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_4, EE_PBC1_LPF_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_0, EE_PBC2_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_0, EE_PBC2_EDS_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_0, EE_PBC2_LUMA_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_1, EE_PBC2_LUMA_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_1, EE_PBC2_LUMA_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_1, EE_PBC2_HUE_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_1, EE_PBC2_HUE_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_2, EE_PBC2_HUE_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_2, EE_PBC2_SAT_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_2, EE_PBC2_SAT_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_2, EE_PBC2_SAT_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_4, EE_PBC2_CONF_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_THR, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_4, EE_PBC2_EDGE_SLOPE, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_EDGE_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_LPF_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_4, EE_PBC2_LPF_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_0, EE_PBC3_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_0, EE_PBC3_EDS_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_0, EE_PBC3_LUMA_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_1, EE_PBC3_LUMA_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_1, EE_PBC3_LUMA_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_1, EE_PBC3_HUE_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_1, EE_PBC3_HUE_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_2, EE_PBC3_HUE_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_2, EE_PBC3_SAT_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_2, EE_PBC3_SAT_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_2, EE_PBC3_SAT_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THH, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_SL, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_4, EE_PBC3_CONF_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_THR, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_4, EE_PBC3_EDGE_SLOPE, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_EDGE_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_LPF_EN, 5) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_4, EE_PBC3_LPF_GAIN, 4) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, EE_AI_CTRL, EE_AI_GAIN_PBC_LINK, 5) \

#endif

// interpolation log
#ifndef EE_USE_META_BUFFER
  #define FOR_EE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H3_DI_BLND_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H2_DI_BLND_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H1_DI_BLND_OFST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_HX_ISO_BLND_RAT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H3_DI_BLND_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H2_DI_BLND_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H1_DI_BLND_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_FLT_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H3_FLT_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H2_FLT_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H1_FLT_CORE_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H3_GN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H2_GN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_H1_GN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MOD_Y6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MOD_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MOD_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MOD_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MOD_Y0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MOD_Y5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MOD_Y4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MOD_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_LINK_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_SLNK_GN_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_SLNK_GN_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_SLNK_GN_Y0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_X1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_Y4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_X4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_SL_DEC_Y) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_TH_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_TH_UND) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_GLUT_TH_OVR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_DOT_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_DOT_REDUC_AMNT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_OVRSH_CLIP_STR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_RESP_SMO_STR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_RESP_CLIP_LUMA_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_RESP_CLIP_LUMA_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_RESP_CLIP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_MASTER_GN_POS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_MASTER_GN_NEG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_ST_LB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_ST_UB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_ST_OFST_RESP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_ST_SL_RESP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_ST_OFST_CE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_ST_SL_CE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CHR_MAXI) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CHR_MINI) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CHR_CNTST_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MAXI) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_MINI) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_CNTST_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_LUMA_LMT_DIFF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CE_SLMOD_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CE_SLMOD_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CE_SLMOD_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CBOOST_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CBOOST_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CBOOST_LMT_L) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CBOOST_LMT_U) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CBOOST_YOFFSET_SEL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CBOOST_YOFFSET) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_CBOOST_YCONST) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC_EDS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC_EDS_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_EDS_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_LUMA_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_LUMA_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_LUMA_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_HUE_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_HUE_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_HUE_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_SAT_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_SAT_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_SAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_AI_GAIN_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_AI_GAIN_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_AI_GAIN_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_CONF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_EDGE_THR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_EDGE_SLOPE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_LPF_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC1_LPF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_EDS_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_LUMA_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_LUMA_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_LUMA_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_HUE_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_HUE_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_HUE_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_SAT_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_SAT_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_SAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_AI_GAIN_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_AI_GAIN_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_AI_GAIN_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_CONF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_EDGE_THR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_EDGE_SLOPE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_LPF_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC2_LPF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_EDS_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_LUMA_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_LUMA_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_LUMA_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_HUE_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_HUE_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_HUE_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_SAT_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_SAT_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_SAT_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_AI_GAIN_THL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_AI_GAIN_THH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_AI_GAIN_SL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_CONF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_EDGE_THR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_EDGE_SLOPE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_EDGE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_LPF_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_PBC3_LPF_GAIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, EE_AI_GAIN_PBC_LINK) \

#else
  #define FOR_EE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_BLND_CTRL_1, EE_H3_DI_BLND_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_BLND_CTRL_1, EE_H2_DI_BLND_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_BLND_CTRL_1, EE_H1_DI_BLND_OFST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_BLND_CTRL_2, EE_HX_ISO_BLND_RAT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_BLND_CTRL_2, EE_H3_DI_BLND_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_BLND_CTRL_2, EE_H2_DI_BLND_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_BLND_CTRL_2, EE_H1_DI_BLND_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CORE_CTRL, EE_FLT_CORE_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CORE_CTRL, EE_H3_FLT_CORE_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CORE_CTRL, EE_H2_FLT_CORE_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CORE_CTRL, EE_H1_FLT_CORE_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GN_CTRL_1, EE_H3_GN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GN_CTRL_1, EE_H2_GN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GN_CTRL_1, EE_H1_GN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GN_CTRL_1, EE_LUMA_MOD_Y6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_CTRL_1, EE_LUMA_MOD_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_CTRL_1, EE_LUMA_MOD_Y0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_CTRL_2, EE_LUMA_MOD_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_SLNK_CTRL, EE_GLUT_LINK_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_LUMA_SLNK_CTRL, EE_SLNK_GN_Y0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_1, EE_GLUT_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_1, EE_GLUT_X1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_2, EE_GLUT_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_2, EE_GLUT_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_3, EE_GLUT_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_3, EE_GLUT_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_4, EE_GLUT_Y4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_4, EE_GLUT_X4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_5, EE_GLUT_SL_DEC_Y) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_6, EE_GLUT_TH_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_6, EE_GLUT_TH_UND) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GLUT_CTRL_6, EE_GLUT_TH_OVR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_ARTIFACT_CTRL, EE_DOT_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_ARTIFACT_CTRL, EE_DOT_REDUC_AMNT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_ARTIFACT_CTRL, EE_OVRSH_CLIP_STR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_ARTIFACT_CTRL, EE_RESP_SMO_STR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_CLIP_CTRL, EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CLIP_CTRL, EE_RESP_CLIP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GN_CTRL_2, EE_MASTER_GN_POS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_GN_CTRL_2, EE_MASTER_GN_NEG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_ST_CTRL_1, EE_ST_LB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_ST_CTRL_1, EE_ST_UB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_ST_CTRL_2, EE_ST_OFST_RESP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_ST_CTRL_2, EE_ST_SL_RESP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_ST_CTRL_2, EE_ST_OFST_CE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_ST_CTRL_2, EE_ST_SL_CE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_CTRL, EE_CHR_MAXI) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_CTRL, EE_CHR_MINI) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_CTRL, EE_CHR_CNTST_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_CTRL, EE_LUMA_MAXI) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_CTRL, EE_LUMA_MINI) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_CTRL, EE_LUMA_CNTST_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_CTRL, EE_LUMA_LMT_DIFF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_SL_CTRL, EE_CE_SLMOD_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_SL_CTRL, EE_CE_SLMOD_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CE_SL_CTRL, EE_CE_SLMOD_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CBOOST_CTRL_1, EE_CBOOST_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CBOOST_CTRL_1, EE_CBOOST_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CBOOST_CTRL_1, EE_CBOOST_LMT_L) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CBOOST_CTRL_1, EE_CBOOST_LMT_U) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET_SEL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_CBOOST_CTRL_2, EE_CBOOST_YOFFSET) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_CBOOST_CTRL_2, EE_CBOOST_YCONST) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC_EDS_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC_EDS_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC1_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC1_EDS_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_0, EE_PBC1_LUMA_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_1, EE_PBC1_LUMA_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_1, EE_PBC1_LUMA_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_1, EE_PBC1_HUE_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_1, EE_PBC1_HUE_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_2, EE_PBC1_HUE_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_2, EE_PBC1_SAT_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_2, EE_PBC1_SAT_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_2, EE_PBC1_SAT_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_3, EE_PBC1_AI_GAIN_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_CONF_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_EDGE_THR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_EDGE_SLOPE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_EDGE_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_LPF_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC1_CTRL_4, EE_PBC1_LPF_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_0, EE_PBC2_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_0, EE_PBC2_EDS_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_0, EE_PBC2_LUMA_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_1, EE_PBC2_LUMA_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_1, EE_PBC2_LUMA_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_1, EE_PBC2_HUE_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_1, EE_PBC2_HUE_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_2, EE_PBC2_HUE_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_2, EE_PBC2_SAT_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_2, EE_PBC2_SAT_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_2, EE_PBC2_SAT_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_3, EE_PBC2_AI_GAIN_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_CONF_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_EDGE_THR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_EDGE_SLOPE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_EDGE_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_LPF_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC2_CTRL_4, EE_PBC2_LPF_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_0, EE_PBC3_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_0, EE_PBC3_EDS_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_0, EE_PBC3_LUMA_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_1, EE_PBC3_LUMA_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_1, EE_PBC3_LUMA_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_1, EE_PBC3_HUE_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_1, EE_PBC3_HUE_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_2, EE_PBC3_HUE_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_2, EE_PBC3_SAT_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_2, EE_PBC3_SAT_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_2, EE_PBC3_SAT_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_THH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_3, EE_PBC3_AI_GAIN_SL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_CONF_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_EDGE_THR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_EDGE_SLOPE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_EDGE_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_LPF_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_PBC3_CTRL_4, EE_PBC3_LPF_GAIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, EE_AI_CTRL, EE_AI_GAIN_PBC_LINK) \

#endif

template <class T>
MVOID Tripod_Smooth_EE(
    double RATIO_lo,
    isp_ee_Param const& rUpperEE,
    isp_ee_Param const& rLowerEE,
    T& rSmoothEE) {
    // Smooth Ratio
    // EE settings for current frame
    // EE settings for previous frame
    // Output
    uint32_t DB_enable_EE =
      mtk::isphal::GET_PROP
        ("vendor.debug.tripod_smooth_ee.enable", 0);

    INTER_LOG_IF(DB_enable_EE,
        "[%s()] RATIO_lo: %f\n", \
        __FUNCTION__, \
        RATIO_lo);

    double RATIO_up = 0;

    RATIO_up = 1.0 - RATIO_lo;

    FOR_EE_ELEMENTS_INTPL(rSmoothEE, \
      rLowerEE, rUpperEE, \
      0, 0, \
      RATIO_lo, RATIO_up, 0, 0, 1)

    // log
    if (DB_enable_EE != 0) {
      FOR_EE_ELEMENTS_LOG(rSmoothEE, \
        rLowerEE, rUpperEE, \
        0, 0, \
        RATIO_lo, RATIO_up, 0, 0, \
        DB_enable_EE)
    }

    Tripod_Smooth_EE_0(\
      RATIO_lo, \
      rUpperEE, \
      rLowerEE, \
      rSmoothEE);
}

#ifndef EE_USE_META_BUFFER
template MVOID Tripod_Smooth_EE_0<isp_ee_Param>(
    double RATIO_lo,
    isp_ee_Param const& rUpperEE,
    isp_ee_Param const& rLowerEE,
    isp_ee_Param& rSmoothEE);
template MVOID Tripod_Smooth_EE<isp_ee_Param>(
    double RATIO_lo,
    isp_ee_Param const& rUpperEE,
    isp_ee_Param const& rLowerEE,
    isp_ee_Param& rSmoothEE);
#else
TRIPOD_SMOOTH_EE_META_TEMPLATE
#endif
