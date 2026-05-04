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
#ifndef AIISP_EV_USE_META_BUFFER
  #define FOR_AIISP_EV_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Size, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_SE_Policy, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_LE_Policy, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_SSE_Policy, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Seq0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Seq1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Seq2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Seq3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Seq4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Seq5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Seq6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_Seq7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_Sel_BSS, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV00, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV01, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV02, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV03, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV04, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV05, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV06, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV07, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV08, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_EV_RSV09, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_Part1_Start, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_Part1_End, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_Part2_Start, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_Part2_End, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_Part3_Start, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_Part3_End, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_MStream_Start, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_MStream_End, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_FEFM_RSZ_Ratio, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_ToneMappingStatus, 0) \

#else
  #define FOR_AIISP_EV_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Size, AIISP_EV_Sel_Size, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_SE_Policy, AIISP_EV_Sel_SE_Policy, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_LE_Policy, AIISP_EV_Sel_LE_Policy, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_SSE_Policy, AIISP_EV_Sel_SSE_Policy, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq0, AIISP_EV_Sel_Seq0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq1, AIISP_EV_Sel_Seq1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq2, AIISP_EV_Sel_Seq2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq3, AIISP_EV_Sel_Seq3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq4, AIISP_EV_Sel_Seq4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq5, AIISP_EV_Sel_Seq5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq6, AIISP_EV_Sel_Seq6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq7, AIISP_EV_Sel_Seq7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_BSS, AIISP_EV_Sel_BSS, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV00, AIISP_EV_RSV00, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV01, AIISP_EV_RSV01, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV02, AIISP_EV_RSV02, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV03, AIISP_EV_RSV03, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV04, AIISP_EV_RSV04, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV05, AIISP_EV_RSV05, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV06, AIISP_EV_RSV06, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV07, AIISP_EV_RSV07, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV08, AIISP_EV_RSV08, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, AIISP_EV_RSV09, AIISP_EV_RSV09, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Part1_Start, AIISP_Part1_Start, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Part1_End, AIISP_Part1_End, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Part2_Start, AIISP_Part2_Start, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Part2_End, AIISP_Part2_End, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Part3_Start, AIISP_Part3_Start, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_Part3_End, AIISP_Part3_End, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_MStream_Start, AIISP_MStream_Start, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_MStream_End, AIISP_MStream_End, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_FEFM_RSZ_Ratio, AIISP_FEFM_RSZ_Ratio, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_EV_ToneMappingStatus, AIISP_ToneMappingStatus, 0) \

#endif

// interpolation log
#ifndef AIISP_EV_USE_META_BUFFER
  #define FOR_AIISP_EV_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Size) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_SE_Policy) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_LE_Policy) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_SSE_Policy) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Seq0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Seq1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Seq2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Seq3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Seq4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Seq5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Seq6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_Seq7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_Sel_BSS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV00) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV01) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV02) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV03) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV04) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV05) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV06) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV07) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV08) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_EV_RSV09) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_Part1_Start) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_Part1_End) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_Part2_Start) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_Part2_End) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_Part3_Start) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_Part3_End) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_MStream_Start) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_MStream_End) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_FEFM_RSZ_Ratio) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_ToneMappingStatus) \

#else
  #define FOR_AIISP_EV_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Size, AIISP_EV_Sel_Size) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_SE_Policy, AIISP_EV_Sel_SE_Policy) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_LE_Policy, AIISP_EV_Sel_LE_Policy) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_SSE_Policy, AIISP_EV_Sel_SSE_Policy) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq0, AIISP_EV_Sel_Seq0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq1, AIISP_EV_Sel_Seq1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq2, AIISP_EV_Sel_Seq2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq3, AIISP_EV_Sel_Seq3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq4, AIISP_EV_Sel_Seq4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq5, AIISP_EV_Sel_Seq5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq6, AIISP_EV_Sel_Seq6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Sel_Seq7, AIISP_EV_Sel_Seq7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_Sel_BSS, AIISP_EV_Sel_BSS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV00, AIISP_EV_RSV00) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV01, AIISP_EV_RSV01) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV02, AIISP_EV_RSV02) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV03, AIISP_EV_RSV03) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV04, AIISP_EV_RSV04) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV05, AIISP_EV_RSV05) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV06, AIISP_EV_RSV06) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV07, AIISP_EV_RSV07) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV08, AIISP_EV_RSV08) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, AIISP_EV_RSV09, AIISP_EV_RSV09) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Part1_Start, AIISP_Part1_Start) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Part1_End, AIISP_Part1_End) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Part2_Start, AIISP_Part2_Start) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Part2_End, AIISP_Part2_End) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Part3_Start, AIISP_Part3_Start) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_Part3_End, AIISP_Part3_End) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_MStream_Start, AIISP_MStream_Start) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_MStream_End, AIISP_MStream_End) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_FEFM_RSZ_Ratio, AIISP_FEFM_RSZ_Ratio) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_EV_ToneMappingStatus, AIISP_ToneMappingStatus) \

#endif

template <class T>
MVOID Smooth_AIISP_EV(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispev_Param const& rUpperLowerAIISP_EV,
    isp_aiispev_Param const& rLowerLowerAIISP_EV,
    isp_aiispev_Param const& rUpperUpperAIISP_EV,
    isp_aiispev_Param const& rLowerUpperAIISP_EV,
    T& rSmoothAIISP_EV) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // AIISP_EV settings for upper ISO, lower Zoom
    // AIISP_EV settings for lower ISO, lower Zoom
    // AIISP_EV settings for upper ISO, upper Zoom
    // AIISP_EV settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_AIISP_EV =
      mtk::isphal::GET_PROP("vendor.debug.smooth_aiispev.enable", 0);

    INTER_LOG_IF(DB_enable_AIISP_EV,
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

    FOR_AIISP_EV_ELEMENTS_INTPL(rSmoothAIISP_EV, \
      rLowerLowerAIISP_EV, rUpperLowerAIISP_EV, \
      rLowerUpperAIISP_EV, rUpperUpperAIISP_EV, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_AIISP_EV != 0) {
      FOR_AIISP_EV_ELEMENTS_LOG(rSmoothAIISP_EV, \
        rLowerLowerAIISP_EV, rUpperLowerAIISP_EV, \
        rLowerUpperAIISP_EV, rUpperUpperAIISP_EV, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_AIISP_EV)
    }
}

// interpolation core
#ifndef AIISP_ISO_APU_Part1_USE_META_BUFFER
  #define FOR_AIISP_ISO_APU_Part1_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Model, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_chi_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_chi_GR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_chi_GB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_chi_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_std_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_std_GR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_std_GB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_std_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_blend_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_blend_GR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_blend_GB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_blend_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Lambda, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Noise_Scale, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Noise_Sigma, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Noise_Kappa, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Noise_Offset, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Noise_RAW_BPC_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_WPE_OutOfImage, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Sensor_ModelIdx, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Vertical_Flip_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_SW_Flow_Demux, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Tile_Number, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_PreSW_OB, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_InputFrameNo, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Detail_Beta, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Detail_d_min, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Detail_d_max, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_DGN_Max, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_DGN_Add_SE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Detail_Beta2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Detail_d_min2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Detail_d_max2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_DGN_Add_NE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_DGN_Add_LE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_Boundary_Meankz, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_IN_UPPER_BOUND, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_IN_LOWER_BOUND, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_IN_UPPER_BOUND_BASE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_OUTPUT_MODE, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_LPF_KERNEL, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_INPUT_GAMMA, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_RSV28, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_RSV29, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_RSV30, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_RSV31, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_RSV32, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_RSV33, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_RSV34, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part1_RSV35, 0) \

#else
  #define FOR_AIISP_ISO_APU_Part1_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Model, AIISP_APU_Part1_Model, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_chi_R, AIISP_APU_Part1_chi_R, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_chi_GR, AIISP_APU_Part1_chi_GR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_chi_GB, AIISP_APU_Part1_chi_GB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_chi_B, AIISP_APU_Part1_chi_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_std_R, AIISP_APU_Part1_std_R, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_std_GR, AIISP_APU_Part1_std_GR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_std_GB, AIISP_APU_Part1_std_GB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_std_B, AIISP_APU_Part1_std_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_blend_R, AIISP_APU_Part1_blend_R, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_blend_GR, AIISP_APU_Part1_blend_GR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_blend_GB, AIISP_APU_Part1_blend_GB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_blend_B, AIISP_APU_Part1_blend_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Lambda, AIISP_APU_Part1_Lambda, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_Scale, AIISP_APU_Part1_Noise_Scale, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_Sigma, AIISP_APU_Part1_Noise_Sigma, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_Kappa, AIISP_APU_Part1_Noise_Kappa, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_Offset, AIISP_APU_Part1_Noise_Offset, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_RAW_BPC_EN, \
    AIISP_APU_Part1_Noise_RAW_BPC_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_WPE_OutOfImage, AIISP_APU_Part1_WPE_OutOfImage, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Sensor_ModelIdx, AIISP_APU_Part1_Sensor_ModelIdx, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Vertical_Flip_EN, \
    AIISP_APU_Part1_Vertical_Flip_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_SW_Flow_Demux, AIISP_APU_Part1_SW_Flow_Demux, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Tile_Number, AIISP_APU_Part1_Tile_Number, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_PreSW_OB, AIISP_APU_Part1_PreSW_OB, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_InputFrameNo, AIISP_APU_Part1_InputFrameNo, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_Beta, AIISP_APU_Part1_Detail_Beta, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_d_min, AIISP_APU_Part1_Detail_d_min, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_d_max, AIISP_APU_Part1_Detail_d_max, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_DGN_Max, AIISP_APU_Part1_DGN_Max, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_DGN_Add_SE, AIISP_APU_Part1_DGN_Add_SE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_Beta2, AIISP_APU_Part1_Detail_Beta2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_d_min2, AIISP_APU_Part1_Detail_d_min2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_d_max2, AIISP_APU_Part1_Detail_d_max2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_DGN_Add_NE, AIISP_APU_Part1_DGN_Add_NE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_DGN_Add_LE, AIISP_APU_Part1_DGN_Add_LE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Boundary_Meankz, AIISP_APU_Part1_Boundary_Meankz, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_IN_UPPER_BOUND, AIISP_APU_Part1_IN_UPPER_BOUND, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_IN_LOWER_BOUND, AIISP_APU_Part1_IN_LOWER_BOUND, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_IN_UPPER_BOUND_BASE, \
    AIISP_APU_Part1_IN_UPPER_BOUND_BASE, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_OUTPUT_MODE, AIISP_APU_Part1_OUTPUT_MODE, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_LPF_KERNEL, AIISP_APU_Part1_LPF_KERNEL, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_INPUT_GAMMA, AIISP_APU_Part1_INPUT_GAMMA, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV28, AIISP_APU_Part1_RSV28, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV29, AIISP_APU_Part1_RSV29, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV30, AIISP_APU_Part1_RSV30, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV31, AIISP_APU_Part1_RSV31, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV32, AIISP_APU_Part1_RSV32, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV33, AIISP_APU_Part1_RSV33, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV34, AIISP_APU_Part1_RSV34, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV35, AIISP_APU_Part1_RSV35, 0) \

#endif

// interpolation log
#ifndef AIISP_ISO_APU_Part1_USE_META_BUFFER
  #define FOR_AIISP_ISO_APU_Part1_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Model) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_chi_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_chi_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_chi_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_chi_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_std_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_std_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_std_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_std_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_blend_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_blend_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_blend_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_blend_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Lambda) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Noise_Scale) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Noise_Sigma) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Noise_Kappa) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Noise_Offset) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Noise_RAW_BPC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_WPE_OutOfImage) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Sensor_ModelIdx) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Vertical_Flip_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_SW_Flow_Demux) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Tile_Number) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_PreSW_OB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_InputFrameNo) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Detail_Beta) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Detail_d_min) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Detail_d_max) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_DGN_Max) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_DGN_Add_SE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Detail_Beta2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Detail_d_min2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Detail_d_max2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_DGN_Add_NE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_DGN_Add_LE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_Boundary_Meankz) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_IN_UPPER_BOUND) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_IN_LOWER_BOUND) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_IN_UPPER_BOUND_BASE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_OUTPUT_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_LPF_KERNEL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_INPUT_GAMMA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_RSV28) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_RSV29) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_RSV30) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_RSV31) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_RSV32) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_RSV33) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_RSV34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part1_RSV35) \

#else
  #define FOR_AIISP_ISO_APU_Part1_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Model, AIISP_APU_Part1_Model) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_chi_R, AIISP_APU_Part1_chi_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_chi_GR, AIISP_APU_Part1_chi_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_chi_GB, AIISP_APU_Part1_chi_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_chi_B, AIISP_APU_Part1_chi_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_std_R, AIISP_APU_Part1_std_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_std_GR, AIISP_APU_Part1_std_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_std_GB, AIISP_APU_Part1_std_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_std_B, AIISP_APU_Part1_std_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_blend_R, AIISP_APU_Part1_blend_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_blend_GR, AIISP_APU_Part1_blend_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_blend_GB, AIISP_APU_Part1_blend_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_blend_B, AIISP_APU_Part1_blend_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Lambda, AIISP_APU_Part1_Lambda) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_Scale, AIISP_APU_Part1_Noise_Scale) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_Sigma, AIISP_APU_Part1_Noise_Sigma) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_Kappa, AIISP_APU_Part1_Noise_Kappa) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_Offset, AIISP_APU_Part1_Noise_Offset) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Noise_RAW_BPC_EN, AIISP_APU_Part1_Noise_RAW_BPC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_WPE_OutOfImage, AIISP_APU_Part1_WPE_OutOfImage) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Sensor_ModelIdx, AIISP_APU_Part1_Sensor_ModelIdx) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Vertical_Flip_EN, AIISP_APU_Part1_Vertical_Flip_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_SW_Flow_Demux, AIISP_APU_Part1_SW_Flow_Demux) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_Tile_Number, AIISP_APU_Part1_Tile_Number) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_PreSW_OB, AIISP_APU_Part1_PreSW_OB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_InputFrameNo, AIISP_APU_Part1_InputFrameNo) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_Beta, AIISP_APU_Part1_Detail_Beta) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_d_min, AIISP_APU_Part1_Detail_d_min) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_d_max, AIISP_APU_Part1_Detail_d_max) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_DGN_Max, AIISP_APU_Part1_DGN_Max) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_DGN_Add_SE, AIISP_APU_Part1_DGN_Add_SE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_Beta2, AIISP_APU_Part1_Detail_Beta2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_d_min2, AIISP_APU_Part1_Detail_d_min2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Detail_d_max2, AIISP_APU_Part1_Detail_d_max2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_DGN_Add_NE, AIISP_APU_Part1_DGN_Add_NE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_DGN_Add_LE, AIISP_APU_Part1_DGN_Add_LE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_Boundary_Meankz, AIISP_APU_Part1_Boundary_Meankz) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_IN_UPPER_BOUND, AIISP_APU_Part1_IN_UPPER_BOUND) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_IN_LOWER_BOUND, AIISP_APU_Part1_IN_LOWER_BOUND) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_IN_UPPER_BOUND_BASE, AIISP_APU_Part1_IN_UPPER_BOUND_BASE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_OUTPUT_MODE, AIISP_APU_Part1_OUTPUT_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_LPF_KERNEL, AIISP_APU_Part1_LPF_KERNEL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_APU_Part1_INPUT_GAMMA, AIISP_APU_Part1_INPUT_GAMMA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV28, AIISP_APU_Part1_RSV28) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV29, AIISP_APU_Part1_RSV29) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV30, AIISP_APU_Part1_RSV30) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV31, AIISP_APU_Part1_RSV31) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV32, AIISP_APU_Part1_RSV32) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV33, AIISP_APU_Part1_RSV33) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV34, AIISP_APU_Part1_RSV34) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part1_RSV35, AIISP_APU_Part1_RSV35) \

#endif

template <class T>
MVOID Smooth_AIISP_ISO_APU_Part1(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisoapupart1_Param const& rUpperLowerAIISP_ISO_APU_Part1,
    isp_aiispisoapupart1_Param const& rLowerLowerAIISP_ISO_APU_Part1,
    isp_aiispisoapupart1_Param const& rUpperUpperAIISP_ISO_APU_Part1,
    isp_aiispisoapupart1_Param const& rLowerUpperAIISP_ISO_APU_Part1,
    T& rSmoothAIISP_ISO_APU_Part1) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // AIISP_ISO_APU_Part1 settings for upper ISO, lower Zoom
    // AIISP_ISO_APU_Part1 settings for lower ISO, lower Zoom
    // AIISP_ISO_APU_Part1 settings for upper ISO, upper Zoom
    // AIISP_ISO_APU_Part1 settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_AIISP_ISO_APU_Part1 =
      mtk::isphal::GET_PROP("vendor.debug.smooth_aiispisoapupart1.enable", 0);

    INTER_LOG_IF(DB_enable_AIISP_ISO_APU_Part1,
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

    FOR_AIISP_ISO_APU_Part1_ELEMENTS_INTPL(rSmoothAIISP_ISO_APU_Part1, \
      rLowerLowerAIISP_ISO_APU_Part1, rUpperLowerAIISP_ISO_APU_Part1, \
      rLowerUpperAIISP_ISO_APU_Part1, rUpperUpperAIISP_ISO_APU_Part1, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_AIISP_ISO_APU_Part1 != 0) {
      FOR_AIISP_ISO_APU_Part1_ELEMENTS_LOG(rSmoothAIISP_ISO_APU_Part1, \
        rLowerLowerAIISP_ISO_APU_Part1, rUpperLowerAIISP_ISO_APU_Part1, \
        rLowerUpperAIISP_ISO_APU_Part1, rUpperUpperAIISP_ISO_APU_Part1, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_AIISP_ISO_APU_Part1)
    }
}

// interpolation core
#ifndef AIISP_ISO_APU_Part2_USE_META_BUFFER
  #define FOR_AIISP_ISO_APU_Part2_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part2_RSV00, 0) \

#else
  #define FOR_AIISP_ISO_APU_Part2_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part2_RSV00, AIISP_APU_Part2_RSV00, 0) \

#endif

// interpolation log
#ifndef AIISP_ISO_APU_Part2_USE_META_BUFFER
  #define FOR_AIISP_ISO_APU_Part2_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part2_RSV00) \

#else
  #define FOR_AIISP_ISO_APU_Part2_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part2_RSV00, AIISP_APU_Part2_RSV00) \

#endif

template <class T>
MVOID Smooth_AIISP_ISO_APU_Part2(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisoapupart2_Param const& rUpperLowerAIISP_ISO_APU_Part2,
    isp_aiispisoapupart2_Param const& rLowerLowerAIISP_ISO_APU_Part2,
    isp_aiispisoapupart2_Param const& rUpperUpperAIISP_ISO_APU_Part2,
    isp_aiispisoapupart2_Param const& rLowerUpperAIISP_ISO_APU_Part2,
    T& rSmoothAIISP_ISO_APU_Part2) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // AIISP_ISO_APU_Part2 settings for upper ISO, lower Zoom
    // AIISP_ISO_APU_Part2 settings for lower ISO, lower Zoom
    // AIISP_ISO_APU_Part2 settings for upper ISO, upper Zoom
    // AIISP_ISO_APU_Part2 settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_AIISP_ISO_APU_Part2 =
      mtk::isphal::GET_PROP("vendor.debug.smooth_aiispisoapupart2.enable", 0);

    INTER_LOG_IF(DB_enable_AIISP_ISO_APU_Part2,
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

    FOR_AIISP_ISO_APU_Part2_ELEMENTS_INTPL(rSmoothAIISP_ISO_APU_Part2, \
      rLowerLowerAIISP_ISO_APU_Part2, rUpperLowerAIISP_ISO_APU_Part2, \
      rLowerUpperAIISP_ISO_APU_Part2, rUpperUpperAIISP_ISO_APU_Part2, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_AIISP_ISO_APU_Part2 != 0) {
      FOR_AIISP_ISO_APU_Part2_ELEMENTS_LOG(rSmoothAIISP_ISO_APU_Part2, \
        rLowerLowerAIISP_ISO_APU_Part2, rUpperLowerAIISP_ISO_APU_Part2, \
        rLowerUpperAIISP_ISO_APU_Part2, rUpperUpperAIISP_ISO_APU_Part2, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_AIISP_ISO_APU_Part2)
    }
}

// interpolation core
#ifndef AIISP_ISO_APU_Part3_USE_META_BUFFER
  #define FOR_AIISP_ISO_APU_Part3_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_APU_Part3_RSV00, 0) \

#else
  #define FOR_AIISP_ISO_APU_Part3_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part3_RSV00, AIISP_APU_Part3_RSV00, 0) \

#endif

// interpolation log
#ifndef AIISP_ISO_APU_Part3_USE_META_BUFFER
  #define FOR_AIISP_ISO_APU_Part3_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_APU_Part3_RSV00) \

#else
  #define FOR_AIISP_ISO_APU_Part3_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_APU_Part3_RSV00, AIISP_APU_Part3_RSV00) \

#endif

template <class T>
MVOID Smooth_AIISP_ISO_APU_Part3(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisoapupart3_Param const& rUpperLowerAIISP_ISO_APU_Part3,
    isp_aiispisoapupart3_Param const& rLowerLowerAIISP_ISO_APU_Part3,
    isp_aiispisoapupart3_Param const& rUpperUpperAIISP_ISO_APU_Part3,
    isp_aiispisoapupart3_Param const& rLowerUpperAIISP_ISO_APU_Part3,
    T& rSmoothAIISP_ISO_APU_Part3) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // AIISP_ISO_APU_Part3 settings for upper ISO, lower Zoom
    // AIISP_ISO_APU_Part3 settings for lower ISO, lower Zoom
    // AIISP_ISO_APU_Part3 settings for upper ISO, upper Zoom
    // AIISP_ISO_APU_Part3 settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_AIISP_ISO_APU_Part3 =
      mtk::isphal::GET_PROP("vendor.debug.smooth_aiispisoapupart3.enable", 0);

    INTER_LOG_IF(DB_enable_AIISP_ISO_APU_Part3,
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

    FOR_AIISP_ISO_APU_Part3_ELEMENTS_INTPL(rSmoothAIISP_ISO_APU_Part3, \
      rLowerLowerAIISP_ISO_APU_Part3, rUpperLowerAIISP_ISO_APU_Part3, \
      rLowerUpperAIISP_ISO_APU_Part3, rUpperUpperAIISP_ISO_APU_Part3, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_AIISP_ISO_APU_Part3 != 0) {
      FOR_AIISP_ISO_APU_Part3_ELEMENTS_LOG(rSmoothAIISP_ISO_APU_Part3, \
        rLowerLowerAIISP_ISO_APU_Part3, rUpperLowerAIISP_ISO_APU_Part3, \
        rLowerUpperAIISP_ISO_APU_Part3, rUpperUpperAIISP_ISO_APU_Part3, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_AIISP_ISO_APU_Part3)
    }
}

#if 0
// interpolation core
#ifndef AIISP_ISO_FEFM_USE_META_BUFFER
  #define FOR_AIISP_ISO_FEFM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_FEFM_RSV00, 0) \

#else
  #define FOR_AIISP_ISO_FEFM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_FEFM_RSV00, AIISP_FEFM_RSV00, 0) \

#endif

// interpolation log
#ifndef AIISP_ISO_FEFM_USE_META_BUFFER
  #define FOR_AIISP_ISO_FEFM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_FEFM_RSV00) \

#else
  #define FOR_AIISP_ISO_FEFM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_FEFM_RSV00, AIISP_FEFM_RSV00) \

#endif

template <class T>
MVOID Smooth_AIISP_ISO_FEFM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisofefm_Param const& rUpperLowerAIISP_ISO_FEFM,
    isp_aiispisofefm_Param const& rLowerLowerAIISP_ISO_FEFM,
    isp_aiispisofefm_Param const& rUpperUpperAIISP_ISO_FEFM,
    isp_aiispisofefm_Param const& rLowerUpperAIISP_ISO_FEFM,
    T& rSmoothAIISP_ISO_FEFM) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // AIISP_ISO_FEFM settings for upper ISO, lower Zoom
    // AIISP_ISO_FEFM settings for lower ISO, lower Zoom
    // AIISP_ISO_FEFM settings for upper ISO, upper Zoom
    // AIISP_ISO_FEFM settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_AIISP_ISO_FEFM =
      mtk::isphal::GET_PROP("vendor.debug.smooth_aiispisofefm.enable", 0);

    INTER_LOG_IF(DB_enable_AIISP_ISO_FEFM,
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

    FOR_AIISP_ISO_FEFM_ELEMENTS_INTPL(rSmoothAIISP_ISO_FEFM, \
      rLowerLowerAIISP_ISO_FEFM, rUpperLowerAIISP_ISO_FEFM, \
      rLowerUpperAIISP_ISO_FEFM, rUpperUpperAIISP_ISO_FEFM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_AIISP_ISO_FEFM != 0) {
      FOR_AIISP_ISO_FEFM_ELEMENTS_LOG(rSmoothAIISP_ISO_FEFM, \
        rLowerLowerAIISP_ISO_FEFM, rUpperLowerAIISP_ISO_FEFM, \
        rLowerUpperAIISP_ISO_FEFM, rUpperUpperAIISP_ISO_FEFM, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_AIISP_ISO_FEFM)
    }
}
#endif

// interpolation core
#ifndef AIISP_ISO_PostSW_USE_META_BUFFER
  #define FOR_AIISP_ISO_PostSW_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_Enable, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_GR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_GB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_DGN_Enable, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_DGN_R, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_DGN_GR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_DGN_GB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_DGN_B, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_DBS_Enable, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_POSTTUNE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_LUMA_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_GRAY_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_BLD_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_BLD_MXRT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_BLD_LOW, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_OB_BLD_SLP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_Enable, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_HORG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_VORG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_HSIZE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_VSIZE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_HPIT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_VPIT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_HNUM, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_VNUM, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_PIXEL_CNT0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_PIXEL_CNT1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_PIXEL_CNT2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_REGEN_Y_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_PostSW_TSFS_GAIN, 0) \

#else
  #define FOR_AIISP_ISO_PostSW_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_Enable, AIISP_PostSW_OB_Enable, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_R, AIISP_PostSW_OB_R, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_GR, AIISP_PostSW_OB_GR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_GB, AIISP_PostSW_OB_GB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_B, AIISP_PostSW_OB_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_Enable, AIISP_PostSW_DGN_Enable, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_R, AIISP_PostSW_DGN_R, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_GR, AIISP_PostSW_DGN_GR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_GB, AIISP_PostSW_DGN_GB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_B, AIISP_PostSW_DGN_B, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_DBS_Enable, AIISP_PostSW_DBS_Enable, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_POSTTUNE_EN, AIISP_PostSW_OB_POSTTUNE_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_LUMA_MODE, AIISP_PostSW_OB_LUMA_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_GRAY_MODE, AIISP_PostSW_OB_GRAY_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_BLD_MODE, AIISP_PostSW_OB_BLD_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_BLD_MXRT, AIISP_PostSW_OB_BLD_MXRT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_BLD_LOW, AIISP_PostSW_OB_BLD_LOW, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_BLD_SLP, AIISP_PostSW_OB_BLD_SLP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_Enable, AIISP_PostSW_TSFS_Enable, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_HORG, AIISP_PostSW_TSFS_W_HORG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_VORG, AIISP_PostSW_TSFS_W_VORG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_HSIZE, AIISP_PostSW_TSFS_W_HSIZE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_VSIZE, AIISP_PostSW_TSFS_W_VSIZE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_HPIT, AIISP_PostSW_TSFS_W_HPIT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_VPIT, AIISP_PostSW_TSFS_W_VPIT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_HNUM, AIISP_PostSW_TSFS_W_HNUM, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_VNUM, AIISP_PostSW_TSFS_W_VNUM, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_PIXEL_CNT0, AIISP_PostSW_TSFS_PIXEL_CNT0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_PIXEL_CNT1, AIISP_PostSW_TSFS_PIXEL_CNT1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_PIXEL_CNT2, AIISP_PostSW_TSFS_PIXEL_CNT2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_REGEN_Y_EN, AIISP_PostSW_TSFS_REGEN_Y_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_GAIN, AIISP_PostSW_TSFS_GAIN, 0) \

#endif

// interpolation log
#ifndef AIISP_ISO_PostSW_USE_META_BUFFER
  #define FOR_AIISP_ISO_PostSW_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_Enable) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_DGN_Enable) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_DGN_R) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_DGN_GR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_DGN_GB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_DGN_B) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_DBS_Enable) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_POSTTUNE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_LUMA_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_GRAY_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_BLD_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_BLD_MXRT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_BLD_LOW) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_OB_BLD_SLP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_Enable) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_HORG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_VORG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_HSIZE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_VSIZE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_HPIT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_VPIT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_HNUM) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_W_VNUM) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_PIXEL_CNT0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_PIXEL_CNT1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_PIXEL_CNT2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_REGEN_Y_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_PostSW_TSFS_GAIN) \

#else
  #define FOR_AIISP_ISO_PostSW_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_Enable, AIISP_PostSW_OB_Enable) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_R, AIISP_PostSW_OB_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_GR, AIISP_PostSW_OB_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_GB, AIISP_PostSW_OB_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_OB_B, AIISP_PostSW_OB_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_Enable, AIISP_PostSW_DGN_Enable) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_R, AIISP_PostSW_DGN_R) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_GR, AIISP_PostSW_DGN_GR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_GB, AIISP_PostSW_DGN_GB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_PostSW_DGN_B, AIISP_PostSW_DGN_B) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_DBS_Enable, AIISP_PostSW_DBS_Enable) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_POSTTUNE_EN, AIISP_PostSW_OB_POSTTUNE_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_LUMA_MODE, AIISP_PostSW_OB_LUMA_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_GRAY_MODE, AIISP_PostSW_OB_GRAY_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_BLD_MODE, AIISP_PostSW_OB_BLD_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_BLD_MXRT, AIISP_PostSW_OB_BLD_MXRT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_BLD_LOW, AIISP_PostSW_OB_BLD_LOW) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_OB_BLD_SLP, AIISP_PostSW_OB_BLD_SLP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_Enable, AIISP_PostSW_TSFS_Enable) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_HORG, AIISP_PostSW_TSFS_W_HORG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_VORG, AIISP_PostSW_TSFS_W_VORG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_HSIZE, AIISP_PostSW_TSFS_W_HSIZE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_VSIZE, AIISP_PostSW_TSFS_W_VSIZE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_HPIT, AIISP_PostSW_TSFS_W_HPIT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_VPIT, AIISP_PostSW_TSFS_W_VPIT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_HNUM, AIISP_PostSW_TSFS_W_HNUM) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_W_VNUM, AIISP_PostSW_TSFS_W_VNUM) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_PIXEL_CNT0, AIISP_PostSW_TSFS_PIXEL_CNT0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_PIXEL_CNT1, AIISP_PostSW_TSFS_PIXEL_CNT1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_PIXEL_CNT2, AIISP_PostSW_TSFS_PIXEL_CNT2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_REGEN_Y_EN, AIISP_PostSW_TSFS_REGEN_Y_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_PostSW_TSFS_GAIN, AIISP_PostSW_TSFS_GAIN) \

#endif

template <class T>
MVOID Smooth_AIISP_ISO_PostSW(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisopostsw_Param const& rUpperLowerAIISP_ISO_PostSW,
    isp_aiispisopostsw_Param const& rLowerLowerAIISP_ISO_PostSW,
    isp_aiispisopostsw_Param const& rUpperUpperAIISP_ISO_PostSW,
    isp_aiispisopostsw_Param const& rLowerUpperAIISP_ISO_PostSW,
    T& rSmoothAIISP_ISO_PostSW) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // AIISP_ISO_PostSW settings for upper ISO, lower Zoom
    // AIISP_ISO_PostSW settings for lower ISO, lower Zoom
    // AIISP_ISO_PostSW settings for upper ISO, upper Zoom
    // AIISP_ISO_PostSW settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_AIISP_ISO_PostSW =
      mtk::isphal::GET_PROP("vendor.debug.smooth_aiispisopostsw.enable", 0);

    INTER_LOG_IF(DB_enable_AIISP_ISO_PostSW,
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

    FOR_AIISP_ISO_PostSW_ELEMENTS_INTPL(rSmoothAIISP_ISO_PostSW, \
      rLowerLowerAIISP_ISO_PostSW, rUpperLowerAIISP_ISO_PostSW, \
      rLowerUpperAIISP_ISO_PostSW, rUpperUpperAIISP_ISO_PostSW, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_AIISP_ISO_PostSW != 0) {
      FOR_AIISP_ISO_PostSW_ELEMENTS_LOG(rSmoothAIISP_ISO_PostSW, \
        rLowerLowerAIISP_ISO_PostSW, rUpperLowerAIISP_ISO_PostSW, \
        rLowerUpperAIISP_ISO_PostSW, rUpperUpperAIISP_ISO_PostSW, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_AIISP_ISO_PostSW)
    }
}

#if 0
// interpolation core
#ifndef AIISP_ISO_SWME_USE_META_BUFFER
  #define FOR_AIISP_ISO_SWME_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_SWME_RSV00, 0) \

#else
  #define FOR_AIISP_ISO_SWME_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_ISO_SWME_RSV00, AIISP_SWME_RSV00, 0) \

#endif

// interpolation log
#ifndef AIISP_ISO_SWME_USE_META_BUFFER
  #define FOR_AIISP_ISO_SWME_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_SWME_RSV00) \

#else
  #define FOR_AIISP_ISO_SWME_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_ISO_SWME_RSV00, AIISP_SWME_RSV00) \

#endif

template <class T>
MVOID Smooth_AIISP_ISO_SWME(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisoswme_Param const& rUpperLowerAIISP_ISO_SWME,
    isp_aiispisoswme_Param const& rLowerLowerAIISP_ISO_SWME,
    isp_aiispisoswme_Param const& rUpperUpperAIISP_ISO_SWME,
    isp_aiispisoswme_Param const& rLowerUpperAIISP_ISO_SWME,
    T& rSmoothAIISP_ISO_SWME) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // AIISP_ISO_SWME settings for upper ISO, lower Zoom
    // AIISP_ISO_SWME settings for lower ISO, lower Zoom
    // AIISP_ISO_SWME settings for upper ISO, upper Zoom
    // AIISP_ISO_SWME settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_AIISP_ISO_SWME =
      mtk::isphal::GET_PROP("vendor.debug.smooth_aiispisoswme.enable", 0);

    INTER_LOG_IF(DB_enable_AIISP_ISO_SWME,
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

    FOR_AIISP_ISO_SWME_ELEMENTS_INTPL(rSmoothAIISP_ISO_SWME, \
      rLowerLowerAIISP_ISO_SWME, rUpperLowerAIISP_ISO_SWME, \
      rLowerUpperAIISP_ISO_SWME, rUpperUpperAIISP_ISO_SWME, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_AIISP_ISO_SWME != 0) {
      FOR_AIISP_ISO_SWME_ELEMENTS_LOG(rSmoothAIISP_ISO_SWME, \
        rLowerLowerAIISP_ISO_SWME, rUpperLowerAIISP_ISO_SWME, \
        rLowerUpperAIISP_ISO_SWME, rUpperUpperAIISP_ISO_SWME, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_AIISP_ISO_SWME)
    }
}
#endif

// interpolation core
#ifndef AIISP_LV_Pre_USE_META_BUFFER
  #define FOR_AIISP_LV_Pre_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_ISO_ATMs_Pre_Idx, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_ISO_ATMs_APU_Idx, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_ISO_ATMs_Post_Idx, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_ISO_JPEG_Idx, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_SE_FaceFallBack_Ratio, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_NE_FaceFallBack_Ratio, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, AIISP_LE_FaceFallBack_Ratio, 0) \

#else
  #define FOR_AIISP_LV_Pre_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_ISO_ATMs_Pre_Idx, AIISP_ISO_ATMs_Pre_Idx, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_ISO_ATMs_APU_Idx, AIISP_ISO_ATMs_APU_Idx, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_ISO_ATMs_Post_Idx, AIISP_ISO_ATMs_Post_Idx, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_ISO_JPEG_Idx, AIISP_ISO_JPEG_Idx, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_SE_FaceFallBack_Ratio, AIISP_SE_FaceFallBack_Ratio, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_NE_FaceFallBack_Ratio, AIISP_NE_FaceFallBack_Ratio, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_LE_FaceFallBack_Ratio, AIISP_LE_FaceFallBack_Ratio, 0) \

#endif

// interpolation log
#ifndef AIISP_LV_Pre_USE_META_BUFFER
  #define FOR_AIISP_LV_Pre_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_ISO_ATMs_Pre_Idx) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_ISO_ATMs_APU_Idx) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_ISO_ATMs_Post_Idx) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_ISO_JPEG_Idx) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_SE_FaceFallBack_Ratio) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_NE_FaceFallBack_Ratio) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, AIISP_LE_FaceFallBack_Ratio) \

#else
  #define FOR_AIISP_LV_Pre_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_ISO_ATMs_Pre_Idx, AIISP_ISO_ATMs_Pre_Idx) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_ISO_ATMs_APU_Idx, AIISP_ISO_ATMs_APU_Idx) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_ISO_ATMs_Post_Idx, AIISP_ISO_ATMs_Post_Idx) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_ISO_JPEG_Idx, AIISP_ISO_JPEG_Idx) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_SE_FaceFallBack_Ratio, AIISP_SE_FaceFallBack_Ratio) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_NE_FaceFallBack_Ratio, AIISP_NE_FaceFallBack_Ratio) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    AIISP_LV_Pre_LE_FaceFallBack_Ratio, AIISP_LE_FaceFallBack_Ratio) \

#endif

template <class T>
MVOID Smooth_AIISP_LV_Pre(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiisplvpre_Param const& rUpperLowerAIISP_LV_Pre,
    isp_aiisplvpre_Param const& rLowerLowerAIISP_LV_Pre,
    isp_aiisplvpre_Param const& rUpperUpperAIISP_LV_Pre,
    isp_aiisplvpre_Param const& rLowerUpperAIISP_LV_Pre,
    T& rSmoothAIISP_LV_Pre) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // AIISP_LV_Pre settings for upper ISO, lower Zoom
    // AIISP_LV_Pre settings for lower ISO, lower Zoom
    // AIISP_LV_Pre settings for upper ISO, upper Zoom
    // AIISP_LV_Pre settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_AIISP_LV_Pre =
      mtk::isphal::GET_PROP("vendor.debug.smooth_aiisplvpre.enable", 0);

    INTER_LOG_IF(DB_enable_AIISP_LV_Pre,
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

    FOR_AIISP_LV_Pre_ELEMENTS_INTPL(rSmoothAIISP_LV_Pre, \
      rLowerLowerAIISP_LV_Pre, rUpperLowerAIISP_LV_Pre, \
      rLowerUpperAIISP_LV_Pre, rUpperUpperAIISP_LV_Pre, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_AIISP_LV_Pre != 0) {
      FOR_AIISP_LV_Pre_ELEMENTS_LOG(rSmoothAIISP_LV_Pre, \
        rLowerLowerAIISP_LV_Pre, rUpperLowerAIISP_LV_Pre, \
        rLowerUpperAIISP_LV_Pre, rUpperUpperAIISP_LV_Pre, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_AIISP_LV_Pre)
    }
}

#ifndef AIISP_EV_USE_META_BUFFER
template MVOID Smooth_AIISP_EV<isp_aiispev_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispev_Param const& rUpperLowerAIISP_EV,
    isp_aiispev_Param const& rLowerLowerAIISP_EV,
    isp_aiispev_Param const& rUpperUpperAIISP_EV,
    isp_aiispev_Param const& rLowerUpperAIISP_EV,
    isp_aiispev_Param& rSmoothAIISP_EV);
#else
SMOOTH_AIISP_EV_META_TEMPLATE
#endif

#ifndef AIISP_ISO_APU_Part1_USE_META_BUFFER
template MVOID Smooth_AIISP_ISO_APU_Part1<isp_aiispisoapupart1_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisoapupart1_Param const& rUpperLowerAIISP_ISO_APU_Part1,
    isp_aiispisoapupart1_Param const& rLowerLowerAIISP_ISO_APU_Part1,
    isp_aiispisoapupart1_Param const& rUpperUpperAIISP_ISO_APU_Part1,
    isp_aiispisoapupart1_Param const& rLowerUpperAIISP_ISO_APU_Part1,
    isp_aiispisoapupart1_Param& rSmoothAIISP_ISO_APU_Part1);
#else
SMOOTH_AIISP_ISO_APU_Part1_META_TEMPLATE
#endif

#ifndef AIISP_ISO_APU_Part2_USE_META_BUFFER
template MVOID Smooth_AIISP_ISO_APU_Part2<isp_aiispisoapupart2_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisoapupart2_Param const& rUpperLowerAIISP_ISO_APU_Part2,
    isp_aiispisoapupart2_Param const& rLowerLowerAIISP_ISO_APU_Part2,
    isp_aiispisoapupart2_Param const& rUpperUpperAIISP_ISO_APU_Part2,
    isp_aiispisoapupart2_Param const& rLowerUpperAIISP_ISO_APU_Part2,
    isp_aiispisoapupart2_Param& rSmoothAIISP_ISO_APU_Part2);
#else
SMOOTH_AIISP_ISO_APU_Part2_META_TEMPLATE
#endif

#ifndef AIISP_ISO_APU_Part3_USE_META_BUFFER
template MVOID Smooth_AIISP_ISO_APU_Part3<isp_aiispisoapupart3_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisoapupart3_Param const& rUpperLowerAIISP_ISO_APU_Part3,
    isp_aiispisoapupart3_Param const& rLowerLowerAIISP_ISO_APU_Part3,
    isp_aiispisoapupart3_Param const& rUpperUpperAIISP_ISO_APU_Part3,
    isp_aiispisoapupart3_Param const& rLowerUpperAIISP_ISO_APU_Part3,
    isp_aiispisoapupart3_Param& rSmoothAIISP_ISO_APU_Part3);
#else
SMOOTH_AIISP_ISO_APU_Part3_META_TEMPLATE
#endif

#if 0
#ifndef AIISP_ISO_FEFM_USE_META_BUFFER
template MVOID Smooth_AIISP_ISO_FEFM<isp_aiispisofefm_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisofefm_Param const& rUpperLowerAIISP_ISO_FEFM,
    isp_aiispisofefm_Param const& rLowerLowerAIISP_ISO_FEFM,
    isp_aiispisofefm_Param const& rUpperUpperAIISP_ISO_FEFM,
    isp_aiispisofefm_Param const& rLowerUpperAIISP_ISO_FEFM,
    isp_aiispisofefm_Param& rSmoothAIISP_ISO_FEFM);
#else
SMOOTH_AIISP_ISO_FEFM_META_TEMPLATE
#endif
#endif

#ifndef AIISP_ISO_PostSW_USE_META_BUFFER
template MVOID Smooth_AIISP_ISO_PostSW<isp_aiispisopostsw_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisopostsw_Param const& rUpperLowerAIISP_ISO_PostSW,
    isp_aiispisopostsw_Param const& rLowerLowerAIISP_ISO_PostSW,
    isp_aiispisopostsw_Param const& rUpperUpperAIISP_ISO_PostSW,
    isp_aiispisopostsw_Param const& rLowerUpperAIISP_ISO_PostSW,
    isp_aiispisopostsw_Param& rSmoothAIISP_ISO_PostSW);
#else
SMOOTH_AIISP_ISO_PostSW_META_TEMPLATE
#endif

#if 0
#ifndef AIISP_ISO_SWME_USE_META_BUFFER
template MVOID Smooth_AIISP_ISO_SWME<isp_aiispisoswme_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiispisoswme_Param const& rUpperLowerAIISP_ISO_SWME,
    isp_aiispisoswme_Param const& rLowerLowerAIISP_ISO_SWME,
    isp_aiispisoswme_Param const& rUpperUpperAIISP_ISO_SWME,
    isp_aiispisoswme_Param const& rLowerUpperAIISP_ISO_SWME,
    isp_aiispisoswme_Param& rSmoothAIISP_ISO_SWME);
#else
SMOOTH_AIISP_ISO_SWME_META_TEMPLATE
#endif
#endif

#ifndef AIISP_LV_Pre_USE_META_BUFFER
template MVOID Smooth_AIISP_LV_Pre<isp_aiisplvpre_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_aiisplvpre_Param const& rUpperLowerAIISP_LV_Pre,
    isp_aiisplvpre_Param const& rLowerLowerAIISP_LV_Pre,
    isp_aiisplvpre_Param const& rUpperUpperAIISP_LV_Pre,
    isp_aiisplvpre_Param const& rLowerUpperAIISP_LV_Pre,
    isp_aiisplvpre_Param& rSmoothAIISP_LV_Pre);
#else
SMOOTH_AIISP_LV_Pre_META_TEMPLATE
#endif
