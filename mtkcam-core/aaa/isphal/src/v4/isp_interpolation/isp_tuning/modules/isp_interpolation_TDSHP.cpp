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
#ifndef TDSHP_USE_META_BUFFER
  #define FOR_TDSHP_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_EN, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_GAIN_MID, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_GAIN_HIGH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_SOFTCORING_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CORING_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CORING_ZERO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_SOFTLIMIT_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LIMIT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_BOUND, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CLIP_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CLIP_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CLIP_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LPF_COEF, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_SAT_PROC, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P16, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P32, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P48, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P64, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P80, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P96, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P112, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P128, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P144, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P160, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P176, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P192, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P208, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P224, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P240, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_SHP_P256, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_BLENDING_ALPHA, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P16, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P32, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P48, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P64, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P80, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P96, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P112, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P128, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P144, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P160, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P176, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P192, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P208, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P224, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P240, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P256, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_BLENDING_ALPHA, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EN_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_EN_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_GAIN_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_1_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_THETA_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_RADIUS_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_THETA_C_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_RADIUS_C_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_BETA_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_GAIN_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_CONF_GAIN_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_EN_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_C_CDS_EDGE_THRESHOLD_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_SLOPE_1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EN_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_EN_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_GAIN_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_1_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_THETA_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_RADIUS_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_THETA_C_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_RADIUS_C_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_BETA_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_GAIN_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_CONF_GAIN_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_EN_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_C_CDS_EDGE_THRESHOLD_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_SLOPE_2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EN_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_EN_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_GAIN_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_1_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_THETA_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_RADIUS_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_THETA_C_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_RADIUS_C_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_BETA_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_GAIN_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_CONF_GAIN_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_EN_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_C_CDS_EDGE_THRESHOLD_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_SLOPE_3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CTRL_EN, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_NEW_BOOST_LMT_U, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_NEW_BOOST_LMT_L, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_NEW_BOOST_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_C_BOOST_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_COLOR_CBOOST_YCONST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_COLOR_CBOOST_YOFFSET_SEL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_COLOR_CBOOST_YOFFSET, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_GAIN_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_FLAT_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_DETAIL_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_CLIP_RATIO_INC, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_FLAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_DETAIL_RISE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_DETAIL_FALL_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_FLAT_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_EDF_DETAIL_RISE_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_EDF_DETAIL_FALL_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_MAG_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_MAG_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_MONO_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_EDF_EDGE_MONO_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_BLD_WGT_MAG, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_BLD_WGT_MONO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_MID_CORING_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_MID_CORING_ZERO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_MID_SOFTLIMIT_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_MID_LIMIT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_MID_BOUND, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_MID_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_MID_SOFTCORING_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_CORING_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_CORING_ZERO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_SOFTLIMIT_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_HIGH_LIMIT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_HIGH_BOUND, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_SOFTCORING_GAIN, 4) \

#else
  #define FOR_TDSHP_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_00, TDSHP_TDSHP_EN, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_00, TDSHP_TDSHP_GAIN_MID, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_00, TDSHP_TDSHP_GAIN_HIGH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_00, TDSHP_TDSHP_SOFTCORING_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_01, TDSHP_TDSHP_CORING_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_01, TDSHP_TDSHP_CORING_ZERO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_01, TDSHP_TDSHP_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_01, TDSHP_TDSHP_SOFTLIMIT_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_02, TDSHP_TDSHP_LIMIT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_02, TDSHP_TDSHP_BOUND, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_02, TDSHP_TDSHP_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_CLIP_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_CLIP_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_CLIP_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_LPF_COEF, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_SAT_PROC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_05, TDSHP_TDSHP_LEVEL_SHP_P0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_05, TDSHP_TDSHP_LEVEL_SHP_P16, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_05, TDSHP_TDSHP_LEVEL_SHP_P32, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_05, TDSHP_TDSHP_LEVEL_SHP_P48, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_06, TDSHP_TDSHP_LEVEL_SHP_P64, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_06, TDSHP_TDSHP_LEVEL_SHP_P80, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_06, TDSHP_TDSHP_LEVEL_SHP_P96, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_06, TDSHP_TDSHP_LEVEL_SHP_P112, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_07, TDSHP_TDSHP_LEVEL_SHP_P128, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_07, TDSHP_TDSHP_LEVEL_SHP_P144, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_07, TDSHP_TDSHP_LEVEL_SHP_P160, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_07, TDSHP_TDSHP_LEVEL_SHP_P176, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_08, TDSHP_TDSHP_LEVEL_SHP_P192, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_08, TDSHP_TDSHP_LEVEL_SHP_P208, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_08, TDSHP_TDSHP_LEVEL_SHP_P224, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_08, TDSHP_TDSHP_LEVEL_SHP_P240, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_09, TDSHP_TDSHP_LEVEL_SHP_P256, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_09, TDSHP_TDSHP_LEVEL_BLENDING_ALPHA, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_09, TDSHP_TDSHP_LEVEL_SHP_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_00, TDSHP_TDSHP_POST_LEVEL_SHP_P0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_00, TDSHP_TDSHP_POST_LEVEL_SHP_P16, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_00, TDSHP_TDSHP_POST_LEVEL_SHP_P32, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_00, TDSHP_TDSHP_POST_LEVEL_SHP_P48, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_01, TDSHP_TDSHP_POST_LEVEL_SHP_P64, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_01, TDSHP_TDSHP_POST_LEVEL_SHP_P80, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_01, TDSHP_TDSHP_POST_LEVEL_SHP_P96, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_01, TDSHP_TDSHP_POST_LEVEL_SHP_P112, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_02, TDSHP_TDSHP_POST_LEVEL_SHP_P128, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_02, TDSHP_TDSHP_POST_LEVEL_SHP_P144, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_02, TDSHP_TDSHP_POST_LEVEL_SHP_P160, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_02, TDSHP_TDSHP_POST_LEVEL_SHP_P176, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_03, TDSHP_TDSHP_POST_LEVEL_SHP_P192, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_03, TDSHP_TDSHP_POST_LEVEL_SHP_P208, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_03, TDSHP_TDSHP_POST_LEVEL_SHP_P224, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_03, TDSHP_TDSHP_POST_LEVEL_SHP_P240, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_04, TDSHP_TDSHP_POST_LEVEL_SHP_P256, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_04, \
    TDSHP_TDSHP_POST_LEVEL_BLENDING_ALPHA, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_04, TDSHP_TDSHP_POST_LEVEL_SHP_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_EN_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_LPF_EN_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_GAIN_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_ALPHA_1_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_D_THETA_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_D_RADIUS_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_01, TDSHP_C_CDS_THETA_C_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_01, TDSHP_C_CDS_RADIUS_C_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_01, TDSHP_C_CDS_BETA_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_01, TDSHP_C_CDS_LPF_GAIN_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_ALPHA_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_CONF_GAIN_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_EDGE_EN_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_EDGE_THRESHOLD_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_EDGE_SLOPE_1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_EN_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_LPF_EN_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_GAIN_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_ALPHA_1_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_D_THETA_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_D_RADIUS_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_04, TDSHP_C_CDS_THETA_C_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_04, TDSHP_C_CDS_RADIUS_C_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_04, TDSHP_C_CDS_BETA_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_04, TDSHP_C_CDS_LPF_GAIN_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_ALPHA_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_CONF_GAIN_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_EDGE_EN_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_EDGE_THRESHOLD_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_EDGE_SLOPE_2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_EN_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_LPF_EN_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_GAIN_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_ALPHA_1_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_D_THETA_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_D_RADIUS_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_07, TDSHP_C_CDS_THETA_C_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_07, TDSHP_C_CDS_RADIUS_C_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_07, TDSHP_C_CDS_BETA_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_07, TDSHP_C_CDS_LPF_GAIN_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_ALPHA_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_CONF_GAIN_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_EDGE_EN_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_EDGE_THRESHOLD_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_EDGE_SLOPE_3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_CTRL, TDSHP_TDSHP_CTRL_EN, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN, TDSHP_C_NEW_BOOST_LMT_U, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN, TDSHP_C_NEW_BOOST_LMT_L, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN, TDSHP_C_NEW_BOOST_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN, TDSHP_C_BOOST_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN_2, TDSHP_COLOR_CBOOST_YCONST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN_2, \
    TDSHP_COLOR_CBOOST_YOFFSET_SEL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN_2, TDSHP_COLOR_CBOOST_YOFFSET, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_GAIN_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_FLAT_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_DETAIL_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_EDGE_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_CLIP_RATIO_INC, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_01, TDSHP_EDF_FLAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_01, TDSHP_EDF_DETAIL_RISE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_01, TDSHP_EDF_DETAIL_FALL_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_01, TDSHP_EDF_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_02, TDSHP_EDF_FLAT_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_02, TDSHP_EDF_DETAIL_RISE_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_02, TDSHP_EDF_DETAIL_FALL_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_02, TDSHP_EDF_EDGE_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_03, TDSHP_EDF_EDGE_MAG_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_03, TDSHP_EDF_EDGE_MAG_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_03, TDSHP_EDF_EDGE_MONO_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_03, TDSHP_EDF_EDGE_MONO_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_05, TDSHP_EDF_BLD_WGT_MAG, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_05, TDSHP_EDF_BLD_WGT_MONO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_10, TDSHP_TDSHP_MID_CORING_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_10, TDSHP_TDSHP_MID_CORING_ZERO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_10, TDSHP_TDSHP_MID_SOFTLIMIT_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_11, TDSHP_TDSHP_MID_LIMIT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_11, TDSHP_TDSHP_MID_BOUND, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_11, TDSHP_TDSHP_MID_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_11, TDSHP_TDSHP_MID_SOFTCORING_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_12, TDSHP_TDSHP_HIGH_CORING_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_12, TDSHP_TDSHP_HIGH_CORING_ZERO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_12, TDSHP_TDSHP_HIGH_SOFTLIMIT_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_13, TDSHP_TDSHP_HIGH_LIMIT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_13, TDSHP_TDSHP_HIGH_BOUND, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_13, TDSHP_TDSHP_HIGH_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_13, TDSHP_TDSHP_HIGH_SOFTCORING_GAIN, 4) \

#endif

// interpolation log
#ifndef TDSHP_USE_META_BUFFER
  #define FOR_TDSHP_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_GAIN_MID) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_GAIN_HIGH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_SOFTCORING_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CORING_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CORING_ZERO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_SOFTLIMIT_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LIMIT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_BOUND) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CORING_VALUE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CLIP_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CLIP_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CLIP_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LPF_COEF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_SAT_PROC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P16) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P32) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P48) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P64) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P80) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P96) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P112) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P128) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P144) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P160) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P176) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P192) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P208) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P224) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P240) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_P256) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_LEVEL_BLENDING_ALPHA) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_LEVEL_SHP_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P16) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P32) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P48) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P64) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P80) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P96) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P112) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P128) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P144) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P160) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P176) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P192) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P208) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P224) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P240) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_P256) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_BLENDING_ALPHA) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_LEVEL_SHP_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EN_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_EN_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_GAIN_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_1_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_THETA_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_RADIUS_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_THETA_C_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_RADIUS_C_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_BETA_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_GAIN_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_CONF_GAIN_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_EN_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_C_CDS_EDGE_THRESHOLD_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_SLOPE_1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EN_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_EN_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_GAIN_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_1_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_THETA_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_RADIUS_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_THETA_C_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_RADIUS_C_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_BETA_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_GAIN_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_CONF_GAIN_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_EN_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_C_CDS_EDGE_THRESHOLD_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_SLOPE_2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EN_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_EN_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_GAIN_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_1_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_THETA_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_D_RADIUS_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_THETA_C_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_RADIUS_C_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_BETA_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_LPF_GAIN_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_ALPHA_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_CONF_GAIN_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_EN_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_C_CDS_EDGE_THRESHOLD_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_CDS_EDGE_SLOPE_3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_CTRL_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_NEW_BOOST_LMT_U) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_NEW_BOOST_LMT_L) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_NEW_BOOST_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_C_BOOST_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_COLOR_CBOOST_YCONST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_COLOR_CBOOST_YOFFSET_SEL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_COLOR_CBOOST_YOFFSET) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_GAIN_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_FLAT_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_DETAIL_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_CLIP_RATIO_INC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_FLAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_DETAIL_RISE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_DETAIL_FALL_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_FLAT_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_DETAIL_RISE_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_DETAIL_FALL_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_MAG_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_MAG_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_MONO_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_EDGE_MONO_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_BLD_WGT_MAG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_EDF_BLD_WGT_MONO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_MID_CORING_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_MID_CORING_ZERO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_MID_SOFTLIMIT_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_MID_LIMIT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_MID_BOUND) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_MID_CORING_VALUE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_MID_SOFTCORING_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_HIGH_CORING_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_CORING_ZERO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_SOFTLIMIT_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_HIGH_LIMIT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_TDSHP_HIGH_BOUND) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_CORING_VALUE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HIGH_SOFTCORING_GAIN) \

#else
  #define FOR_TDSHP_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_00, TDSHP_TDSHP_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_00, TDSHP_TDSHP_GAIN_MID) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_00, TDSHP_TDSHP_GAIN_HIGH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_00, TDSHP_TDSHP_SOFTCORING_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_01, TDSHP_TDSHP_CORING_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_01, TDSHP_TDSHP_CORING_ZERO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_01, TDSHP_TDSHP_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_01, TDSHP_TDSHP_SOFTLIMIT_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_02, TDSHP_TDSHP_LIMIT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_02, TDSHP_TDSHP_BOUND) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_02, TDSHP_TDSHP_CORING_VALUE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_CLIP_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_CLIP_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_CLIP_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_LPF_COEF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_03, TDSHP_TDSHP_SAT_PROC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_05, TDSHP_TDSHP_LEVEL_SHP_P0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_05, TDSHP_TDSHP_LEVEL_SHP_P16) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_05, TDSHP_TDSHP_LEVEL_SHP_P32) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_05, TDSHP_TDSHP_LEVEL_SHP_P48) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_06, TDSHP_TDSHP_LEVEL_SHP_P64) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_06, TDSHP_TDSHP_LEVEL_SHP_P80) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_06, TDSHP_TDSHP_LEVEL_SHP_P96) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_06, TDSHP_TDSHP_LEVEL_SHP_P112) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_07, TDSHP_TDSHP_LEVEL_SHP_P128) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_07, TDSHP_TDSHP_LEVEL_SHP_P144) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_07, TDSHP_TDSHP_LEVEL_SHP_P160) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_07, TDSHP_TDSHP_LEVEL_SHP_P176) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_08, TDSHP_TDSHP_LEVEL_SHP_P192) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_08, TDSHP_TDSHP_LEVEL_SHP_P208) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_08, TDSHP_TDSHP_LEVEL_SHP_P224) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_08, TDSHP_TDSHP_LEVEL_SHP_P240) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_09, TDSHP_TDSHP_LEVEL_SHP_P256) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_09, TDSHP_TDSHP_LEVEL_BLENDING_ALPHA) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_09, TDSHP_TDSHP_LEVEL_SHP_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_00, TDSHP_TDSHP_POST_LEVEL_SHP_P0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_00, TDSHP_TDSHP_POST_LEVEL_SHP_P16) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_00, TDSHP_TDSHP_POST_LEVEL_SHP_P32) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_00, TDSHP_TDSHP_POST_LEVEL_SHP_P48) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_01, TDSHP_TDSHP_POST_LEVEL_SHP_P64) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_01, TDSHP_TDSHP_POST_LEVEL_SHP_P80) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_01, TDSHP_TDSHP_POST_LEVEL_SHP_P96) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_01, TDSHP_TDSHP_POST_LEVEL_SHP_P112) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_02, TDSHP_TDSHP_POST_LEVEL_SHP_P128) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_02, TDSHP_TDSHP_POST_LEVEL_SHP_P144) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_02, TDSHP_TDSHP_POST_LEVEL_SHP_P160) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_02, TDSHP_TDSHP_POST_LEVEL_SHP_P176) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_03, TDSHP_TDSHP_POST_LEVEL_SHP_P192) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_03, TDSHP_TDSHP_POST_LEVEL_SHP_P208) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_03, TDSHP_TDSHP_POST_LEVEL_SHP_P224) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_03, TDSHP_TDSHP_POST_LEVEL_SHP_P240) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_04, TDSHP_TDSHP_POST_LEVEL_SHP_P256) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_04, \
    TDSHP_TDSHP_POST_LEVEL_BLENDING_ALPHA) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_POST_YLEV_04, TDSHP_TDSHP_POST_LEVEL_SHP_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_EN_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_LPF_EN_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_GAIN_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_ALPHA_1_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_D_THETA_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_00, TDSHP_C_CDS_D_RADIUS_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_01, TDSHP_C_CDS_THETA_C_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_01, TDSHP_C_CDS_RADIUS_C_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_01, TDSHP_C_CDS_BETA_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_01, TDSHP_C_CDS_LPF_GAIN_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_ALPHA_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_CONF_GAIN_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_EDGE_EN_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_EDGE_THRESHOLD_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_02, TDSHP_C_CDS_EDGE_SLOPE_1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_EN_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_LPF_EN_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_GAIN_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_ALPHA_1_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_D_THETA_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_03, TDSHP_C_CDS_D_RADIUS_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_04, TDSHP_C_CDS_THETA_C_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_04, TDSHP_C_CDS_RADIUS_C_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_04, TDSHP_C_CDS_BETA_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_04, TDSHP_C_CDS_LPF_GAIN_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_ALPHA_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_CONF_GAIN_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_EDGE_EN_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_EDGE_THRESHOLD_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_05, TDSHP_C_CDS_EDGE_SLOPE_2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_EN_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_LPF_EN_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_GAIN_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_ALPHA_1_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_D_THETA_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_06, TDSHP_C_CDS_D_RADIUS_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_07, TDSHP_C_CDS_THETA_C_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_07, TDSHP_C_CDS_RADIUS_C_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_07, TDSHP_C_CDS_BETA_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_07, TDSHP_C_CDS_LPF_GAIN_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_ALPHA_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_CONF_GAIN_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_EDGE_EN_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_EDGE_THRESHOLD_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_PBC_08, TDSHP_C_CDS_EDGE_SLOPE_3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_CTRL, TDSHP_TDSHP_CTRL_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN, TDSHP_C_NEW_BOOST_LMT_U) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN, TDSHP_C_NEW_BOOST_LMT_L) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN, TDSHP_C_NEW_BOOST_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN, TDSHP_C_BOOST_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN_2, TDSHP_COLOR_CBOOST_YCONST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN_2, TDSHP_COLOR_CBOOST_YOFFSET_SEL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_C_BOOST_MAIN_2, TDSHP_COLOR_CBOOST_YOFFSET) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_GAIN_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_FLAT_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_DETAIL_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_EDGE_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_00, TDSHP_EDF_CLIP_RATIO_INC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_01, TDSHP_EDF_FLAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_01, TDSHP_EDF_DETAIL_RISE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_01, TDSHP_EDF_DETAIL_FALL_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_01, TDSHP_EDF_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_02, TDSHP_EDF_FLAT_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_02, TDSHP_EDF_DETAIL_RISE_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_02, TDSHP_EDF_DETAIL_FALL_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_02, TDSHP_EDF_EDGE_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_03, TDSHP_EDF_EDGE_MAG_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_03, TDSHP_EDF_EDGE_MAG_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_03, TDSHP_EDF_EDGE_MONO_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_03, TDSHP_EDF_EDGE_MONO_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_05, TDSHP_EDF_BLD_WGT_MAG) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_EDF_GAIN_05, TDSHP_EDF_BLD_WGT_MONO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_10, TDSHP_TDSHP_MID_CORING_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_10, TDSHP_TDSHP_MID_CORING_ZERO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_10, TDSHP_TDSHP_MID_SOFTLIMIT_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_11, TDSHP_TDSHP_MID_LIMIT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_11, TDSHP_TDSHP_MID_BOUND) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_11, TDSHP_TDSHP_MID_CORING_VALUE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_11, TDSHP_TDSHP_MID_SOFTCORING_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_12, TDSHP_TDSHP_HIGH_CORING_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_12, TDSHP_TDSHP_HIGH_CORING_ZERO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_12, TDSHP_TDSHP_HIGH_SOFTLIMIT_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_13, TDSHP_TDSHP_HIGH_LIMIT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_13, TDSHP_TDSHP_HIGH_BOUND) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_13, TDSHP_TDSHP_HIGH_CORING_VALUE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_TDSHP_13, TDSHP_TDSHP_HIGH_SOFTCORING_GAIN) \

#endif

template <class T>
MVOID Smooth_TDSHP(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tdshp_Param const& rUpperLowerTDSHP,
    isp_tdshp_Param const& rLowerLowerTDSHP,
    isp_tdshp_Param const& rUpperUpperTDSHP,
    isp_tdshp_Param const& rLowerUpperTDSHP,
    T& rSmoothTDSHP) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // TDSHP settings for upper ISO, lower Zoom
    // TDSHP settings for lower ISO, lower Zoom
    // TDSHP settings for upper ISO, upper Zoom
    // TDSHP settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_TDSHP =
      mtk::isphal::GET_PROP("vendor.debug.smooth_tdshp.enable", 0);

    INTER_LOG_IF(DB_enable_TDSHP,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_TDSHP, \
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

    FOR_TDSHP_ELEMENTS_INTPL(rSmoothTDSHP, \
      rLowerLowerTDSHP, rUpperLowerTDSHP, \
      rLowerUpperTDSHP, rUpperUpperTDSHP, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_TDSHP != 0) {
      FOR_TDSHP_ELEMENTS_LOG(rSmoothTDSHP, \
        rLowerLowerTDSHP, rUpperLowerTDSHP, \
        rLowerUpperTDSHP, rUpperUpperTDSHP, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_TDSHP)
    }
}
template <class T>
MVOID Smooth_TDSHP_HFG_0(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tdshphfg_Param const& rUpperLowerTDSHP_HFG,
    isp_tdshphfg_Param const& rLowerLowerTDSHP_HFG,
    isp_tdshphfg_Param const& rUpperUpperTDSHP_HFG,
    isp_tdshphfg_Param const& rLowerUpperTDSHP_HFG,
    T& rSmoothTDSHP_HFG) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // TDSHP_HFG settings for upper ISO, lower Zoom
    // TDSHP_HFG settings for lower ISO, lower Zoom
    // TDSHP_HFG settings for upper ISO, upper Zoom
    // TDSHP_HFG settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_TDSHP_HFG =
      mtk::isphal::GET_PROP("vendor.debug.smooth_tdshphfg.enable", 0);

    INTER_LOG_IF(DB_enable_TDSHP_HFG, \
                "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
                __FUNCTION__, \
                u4RealISO, \
                u4UpperISO, \
                u4LowerISO);
    INTER_LOG_IF(DB_enable_TDSHP_HFG, \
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
    #ifndef TDSHP_HFG_USE_META_BUFFER
MINT32 TDSHP_HFC_LUMA_CPX3 =\
rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_CPX3;
MINT32 TDSHP_HFC_LUMA_CPX2 =\
rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_CPX2;
MINT32 TDSHP_HFC_LUMA_CPX1 =\
rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_CPX1;
MINT32 TDSHP_HFC_LUMA_CPY3 =\
rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_CPY3;
MINT32 TDSHP_HFC_LUMA_CPY2 =\
rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_CPY2;
MINT32 TDSHP_HFC_LUMA_CPY1 =\
rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_CPY1;
MINT32 TDSHP_HFC_LUMA_CPY0 =\
rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_CPY0;
MINT32 TDSHP_HFC_SLK_CPX3 =\
rSmoothTDSHP_HFG.TDSHP_HFC_SLK_CPX3;
MINT32 TDSHP_HFC_SLK_CPX2 =\
rSmoothTDSHP_HFG.TDSHP_HFC_SLK_CPX2;
MINT32 TDSHP_HFC_SLK_CPX1 =\
rSmoothTDSHP_HFG.TDSHP_HFC_SLK_CPX1;
MINT32 TDSHP_HFC_SLK_CPY3 =\
rSmoothTDSHP_HFG.TDSHP_HFC_SLK_CPY3;
MINT32 TDSHP_HFC_SLK_CPY2 =\
rSmoothTDSHP_HFG.TDSHP_HFC_SLK_CPY2;
MINT32 TDSHP_HFC_SLK_CPY1 =\
rSmoothTDSHP_HFG.TDSHP_HFC_SLK_CPY1;
MINT32 TDSHP_HFC_SLK_CPY0 =\
rSmoothTDSHP_HFG.TDSHP_HFC_SLK_CPY0;
#else
MINT32 TDSHP_HFC_LUMA_CPX3 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX3);
MINT32 TDSHP_HFC_LUMA_CPX2 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX2);
MINT32 TDSHP_HFC_LUMA_CPX1 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX1);
MINT32 TDSHP_HFC_LUMA_CPY3 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY3);
MINT32 TDSHP_HFC_LUMA_CPY2 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY2);
MINT32 TDSHP_HFC_LUMA_CPY1 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY1);
MINT32 TDSHP_HFC_LUMA_CPY0 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY0);
MINT32 TDSHP_HFC_SLK_CPX3 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX3);
MINT32 TDSHP_HFC_SLK_CPX2 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX2);
MINT32 TDSHP_HFC_SLK_CPX1 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX1);
MINT32 TDSHP_HFC_SLK_CPY3 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY3);
MINT32 TDSHP_HFC_SLK_CPY2 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY2);
MINT32 TDSHP_HFC_SLK_CPY1 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY1);
MINT32 TDSHP_HFC_SLK_CPY0 =\
GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY0);
#endif

    // Slope Calculation
MINT32 TDSHP_HFC_LUMA_SP2 = 0;
MINT32 TDSHP_HFC_LUMA_SP1 = 0;
MINT32 TDSHP_HFC_LUMA_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = TDSHP_HFC_LUMA_CPX1;
MINT32 x2 = TDSHP_HFC_LUMA_CPX2;
MINT32 x3 = TDSHP_HFC_LUMA_CPX3;
MINT32 y0 = TDSHP_HFC_LUMA_CPY0;
MINT32 y1 = TDSHP_HFC_LUMA_CPY1;
MINT32 y2 = TDSHP_HFC_LUMA_CPY2;
MINT32 y3 = TDSHP_HFC_LUMA_CPY3;
MINT32 slope_prc = 64;
MINT32 slope_min = -15;
MINT32 slope_max = 15;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);

TDSHP_HFC_LUMA_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
TDSHP_HFC_LUMA_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
TDSHP_HFC_LUMA_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    TDSHP_HFC_LUMA_SP2 =\
InterConvert2Pos(TDSHP_HFC_LUMA_SP2, 32);
    TDSHP_HFC_LUMA_SP1 =\
InterConvert2Pos(TDSHP_HFC_LUMA_SP1, 32);
    TDSHP_HFC_LUMA_SP0 =\
InterConvert2Pos(TDSHP_HFC_LUMA_SP0, 32);
#ifndef TDSHP_HFG_USE_META_BUFFER
    rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_SP2 =\
TDSHP_HFC_LUMA_SP2;
    rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_SP1 =\
TDSHP_HFC_LUMA_SP1;
    rSmoothTDSHP_HFG.TDSHP_HFC_LUMA_SP0 =\
TDSHP_HFC_LUMA_SP0;
#else
    GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_2, TDSHP_HFC_LUMA_SP2) =\
TDSHP_HFC_LUMA_SP2;
    GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_2, TDSHP_HFC_LUMA_SP1) =\
TDSHP_HFC_LUMA_SP1;
    GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_LUMA_2, TDSHP_HFC_LUMA_SP0) =\
TDSHP_HFC_LUMA_SP0;
#endif

MINT32 TDSHP_HFC_SLK_SP2 = 0;
MINT32 TDSHP_HFC_SLK_SP1 = 0;
MINT32 TDSHP_HFC_SLK_SP0 = 0;
{
MINT32 x0 = 0;
MINT32 x1 = TDSHP_HFC_SLK_CPX1;
MINT32 x2 = TDSHP_HFC_SLK_CPX2;
MINT32 x3 = TDSHP_HFC_SLK_CPX3;
MINT32 y0 = TDSHP_HFC_SLK_CPY0;
MINT32 y1 = TDSHP_HFC_SLK_CPY1;
MINT32 y2 = TDSHP_HFC_SLK_CPY2;
MINT32 y3 = TDSHP_HFC_SLK_CPY3;
MINT32 slope_prc = 64;
MINT32 slope_min = -15;
MINT32 slope_max = 15;

double S0 = (x1 == x0) ? 0 : slope_prc * (y1 - y0) / (x1 - x0);
double S1 = (x2 == x1) ? 0 : slope_prc * (y2 - y1) / (x2 - x1);
double S2 = (x3 == x2) ? 0 : slope_prc * (y3 - y2) / (x3 - x2);

S0 = (S0 > slope_max) ? slope_max : ((S0 < slope_min) ? slope_min : S0);
S1 = (S1 > slope_max) ? slope_max : ((S1 < slope_min) ? slope_min : S1);
S2 = (S2 > slope_max) ? slope_max : ((S2 < slope_min) ? slope_min : S2);

TDSHP_HFC_SLK_SP0 = (S0 > 0) ? (MINT32)(S0 + 0.5) : (MINT32)(S0 - 0.5);
TDSHP_HFC_SLK_SP1 = (S1 > 0) ? (MINT32)(S1 + 0.5) : (MINT32)(S1 - 0.5);
TDSHP_HFC_SLK_SP2 = (S2 > 0) ? (MINT32)(S2 + 0.5) : (MINT32)(S2 - 0.5);
}
    TDSHP_HFC_SLK_SP2 =\
InterConvert2Pos(TDSHP_HFC_SLK_SP2, 32);
    TDSHP_HFC_SLK_SP1 =\
InterConvert2Pos(TDSHP_HFC_SLK_SP1, 32);
    TDSHP_HFC_SLK_SP0 =\
InterConvert2Pos(TDSHP_HFC_SLK_SP0, 32);
#ifndef TDSHP_HFG_USE_META_BUFFER
    rSmoothTDSHP_HFG.TDSHP_HFC_SLK_SP2 =\
TDSHP_HFC_SLK_SP2;
    rSmoothTDSHP_HFG.TDSHP_HFC_SLK_SP1 =\
TDSHP_HFC_SLK_SP1;
    rSmoothTDSHP_HFG.TDSHP_HFC_SLK_SP0 =\
TDSHP_HFC_SLK_SP0;
#else
    GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_2, TDSHP_HFC_SLK_SP2) =\
TDSHP_HFC_SLK_SP2;
    GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_2, TDSHP_HFC_SLK_SP1) =\
TDSHP_HFC_SLK_SP1;
    GET_PARAM_FROM_META(rSmoothTDSHP_HFG, \
    TDSHP_TDSHP_HFC_SLK_2, TDSHP_HFC_SLK_SP0) =\
TDSHP_HFC_SLK_SP0;
#endif

    // logging
        INTER_LOG_IF(DB_enable_TDSHP_HFG, \
"[L,S,U]TDSHP_HFC_LUMA_SP2 = %d, %d, %d", \
rLowerLowerTDSHP_HFG.TDSHP_HFC_LUMA_SP2, \
TDSHP_HFC_LUMA_SP2, \
rUpperLowerTDSHP_HFG.TDSHP_HFC_LUMA_SP2);
    INTER_LOG_IF(DB_enable_TDSHP_HFG, \
"[L,S,U]TDSHP_HFC_LUMA_SP1 = %d, %d, %d", \
rLowerLowerTDSHP_HFG.TDSHP_HFC_LUMA_SP1, \
TDSHP_HFC_LUMA_SP1, \
rUpperLowerTDSHP_HFG.TDSHP_HFC_LUMA_SP1);
    INTER_LOG_IF(DB_enable_TDSHP_HFG, \
"[L,S,U]TDSHP_HFC_LUMA_SP0 = %d, %d, %d", \
rLowerLowerTDSHP_HFG.TDSHP_HFC_LUMA_SP0, \
TDSHP_HFC_LUMA_SP0, \
rUpperLowerTDSHP_HFG.TDSHP_HFC_LUMA_SP0);
    INTER_LOG_IF(DB_enable_TDSHP_HFG, \
"[L,S,U]TDSHP_HFC_SLK_SP2 = %d, %d, %d", \
rLowerLowerTDSHP_HFG.TDSHP_HFC_SLK_SP2, \
TDSHP_HFC_SLK_SP2, \
rUpperLowerTDSHP_HFG.TDSHP_HFC_SLK_SP2);
    INTER_LOG_IF(DB_enable_TDSHP_HFG, \
"[L,S,U]TDSHP_HFC_SLK_SP1 = %d, %d, %d", \
rLowerLowerTDSHP_HFG.TDSHP_HFC_SLK_SP1, \
TDSHP_HFC_SLK_SP1, \
rUpperLowerTDSHP_HFG.TDSHP_HFC_SLK_SP1);
    INTER_LOG_IF(DB_enable_TDSHP_HFG, \
"[L,S,U]TDSHP_HFC_SLK_SP0 = %d, %d, %d", \
rLowerLowerTDSHP_HFG.TDSHP_HFC_SLK_SP0, \
TDSHP_HFC_SLK_SP0, \
rUpperLowerTDSHP_HFG.TDSHP_HFC_SLK_SP0);
}

// interpolation core
#ifndef TDSHP_HFG_USE_META_BUFFER
  #define FOR_TDSHP_HFG_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_SLK_EN, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_EN, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_NOISE_SEED0, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_NOISE_GSEED, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_NOISE_SEED2, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_NOISE_SEED1, 2) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_NOISE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPY0, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_SP3, 4, 32) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_LINK_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPY0, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_SP3, 4, 32) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_HFG_ROUGHNESS_RATIO, 4) \

#else
  #define FOR_TDSHP_HFG_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_CTRL, TDSHP_HFG_SLK_EN, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_CTRL, TDSHP_HFG_EN, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_RAN_0, TDSHP_HFG_NOISE_SEED0, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_RAN_0, TDSHP_HFG_NOISE_GSEED, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_RAN_1, TDSHP_HFG_NOISE_SEED2, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_RAN_1, TDSHP_HFG_NOISE_SEED1, 2) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_CON_0, TDSHP_HFC_NOISE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY0, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_2, TDSHP_HFC_LUMA_SP3, 4, 32) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_LINK_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY0, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_2, TDSHP_HFC_SLK_SP3, 4, 32) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_ROUGHNESS, TDSHP_HFG_ROUGHNESS_RATIO, 4) \

#endif

// interpolation log
#ifndef TDSHP_HFG_USE_META_BUFFER
  #define FOR_TDSHP_HFG_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_SLK_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_NOISE_SEED0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_NOISE_GSEED) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_NOISE_SEED2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_NOISE_SEED1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_NOISE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_LUMA_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_LINK_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFC_SLK_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, TDSHP_HFG_ROUGHNESS_RATIO) \

#else
  #define FOR_TDSHP_HFG_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_CTRL, TDSHP_HFG_SLK_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_CTRL, TDSHP_HFG_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_RAN_0, TDSHP_HFG_NOISE_SEED0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_RAN_0, TDSHP_HFG_NOISE_GSEED) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_RAN_1, TDSHP_HFG_NOISE_SEED2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_RAN_1, TDSHP_HFG_NOISE_SEED1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_CON_0, TDSHP_HFC_NOISE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_0, TDSHP_HFC_LUMA_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_1, TDSHP_HFC_LUMA_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_LUMA_2, TDSHP_HFC_LUMA_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_LINK_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_0, TDSHP_HFC_SLK_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_1, TDSHP_HFC_SLK_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFC_SLK_2, TDSHP_HFC_SLK_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    TDSHP_TDSHP_HFG_ROUGHNESS, TDSHP_HFG_ROUGHNESS_RATIO) \

#endif

template <class T>
MVOID Smooth_TDSHP_HFG(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tdshphfg_Param const& rUpperLowerTDSHP_HFG,
    isp_tdshphfg_Param const& rLowerLowerTDSHP_HFG,
    isp_tdshphfg_Param const& rUpperUpperTDSHP_HFG,
    isp_tdshphfg_Param const& rLowerUpperTDSHP_HFG,
    T& rSmoothTDSHP_HFG) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // TDSHP_HFG settings for upper ISO, lower Zoom
    // TDSHP_HFG settings for lower ISO, lower Zoom
    // TDSHP_HFG settings for upper ISO, upper Zoom
    // TDSHP_HFG settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_TDSHP_HFG =
      mtk::isphal::GET_PROP("vendor.debug.smooth_tdshphfg.enable", 0);

    INTER_LOG_IF(DB_enable_TDSHP_HFG,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_TDSHP_HFG, \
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

    FOR_TDSHP_HFG_ELEMENTS_INTPL(rSmoothTDSHP_HFG, \
      rLowerLowerTDSHP_HFG, rUpperLowerTDSHP_HFG, \
      rLowerUpperTDSHP_HFG, rUpperUpperTDSHP_HFG, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_TDSHP_HFG != 0) {
      FOR_TDSHP_HFG_ELEMENTS_LOG(rSmoothTDSHP_HFG, \
        rLowerLowerTDSHP_HFG, rUpperLowerTDSHP_HFG, \
        rLowerUpperTDSHP_HFG, rUpperUpperTDSHP_HFG, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_TDSHP_HFG)
    }

    Smooth_TDSHP_HFG_0(\
      u4RealISO, \
      u4RealZoom, \
      u4UpperISO, \
      u4LowerISO, \
      u4UpperZoom, \
      u4LowerZoom, \
      rUpperLowerTDSHP_HFG, \
      rLowerLowerTDSHP_HFG, \
      rUpperUpperTDSHP_HFG, \
      rLowerUpperTDSHP_HFG, \
      rSmoothTDSHP_HFG);
}

#if EN_TDSHP_P1A || EN_TDSHP_P1B
#ifndef TDSHP_USE_META_BUFFER
template MVOID Smooth_TDSHP<isp_tdshp_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tdshp_Param const& rUpperLowerTDSHP,
    isp_tdshp_Param const& rLowerLowerTDSHP,
    isp_tdshp_Param const& rUpperUpperTDSHP,
    isp_tdshp_Param const& rLowerUpperTDSHP,
    isp_tdshp_Param& rSmoothTDSHP);
#else
SMOOTH_TDSHP_META_TEMPLATE
#endif

#ifndef TDSHP_HFG_USE_META_BUFFER
template MVOID Smooth_TDSHP_HFG_0<isp_tdshphfg_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tdshphfg_Param const& rUpperLowerTDSHP_HFG,
    isp_tdshphfg_Param const& rLowerLowerTDSHP_HFG,
    isp_tdshphfg_Param const& rUpperUpperTDSHP_HFG,
    isp_tdshphfg_Param const& rLowerUpperTDSHP_HFG,
    isp_tdshphfg_Param& rSmoothTDSHP_HFG);

template MVOID Smooth_TDSHP_HFG<isp_tdshphfg_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_tdshphfg_Param const& rUpperLowerTDSHP_HFG,
    isp_tdshphfg_Param const& rLowerLowerTDSHP_HFG,
    isp_tdshphfg_Param const& rUpperUpperTDSHP_HFG,
    isp_tdshphfg_Param const& rLowerUpperTDSHP_HFG,
    isp_tdshphfg_Param& rSmoothTDSHP_HFG);
#else
SMOOTH_TDSHP_HFG_META_TEMPLATE
#endif
#endif
