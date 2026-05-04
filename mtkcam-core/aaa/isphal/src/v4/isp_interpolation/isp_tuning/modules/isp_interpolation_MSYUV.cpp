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
#ifndef MSYUV_MSABF_USE_META_BUFFER
  #define FOR_MSYUV_MSABF_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_NSR_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_BIL_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_NSR_R1_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_NSR_R2_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_BF_U_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_NSR_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_BIL_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_NSR_R1_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_NSR_R2_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_BF_U_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_NSR_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_BIL_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_NSR_R1_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_NSR_R2_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_BF_U_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_RSV2, 4) \

#else
  #define FOR_MSYUV_MSABF_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON1, MSYUV_F1_ABF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON1, MSYUV_F1_ABF_NSR_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON1, MSYUV_F1_ABF_BIL_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON2, MSYUV_F1_ABF_NSR_R1_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON2, MSYUV_F1_ABF_NSR_R2_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON2, MSYUV_F1_ABF_BF_U_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_RSV1, MSYUV_F1_ABF_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_RSV2, MSYUV_F1_ABF_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON1, MSYUV_F2_ABF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON1, MSYUV_F2_ABF_NSR_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON1, MSYUV_F2_ABF_BIL_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON2, MSYUV_F2_ABF_NSR_R1_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON2, MSYUV_F2_ABF_NSR_R2_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON2, MSYUV_F2_ABF_BF_U_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_RSV1, MSYUV_F2_ABF_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_RSV2, MSYUV_F2_ABF_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON1, MSYUV_F3_ABF_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON1, MSYUV_F3_ABF_NSR_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON1, MSYUV_F3_ABF_BIL_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON2, MSYUV_F3_ABF_NSR_R1_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON2, MSYUV_F3_ABF_NSR_R2_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON2, MSYUV_F3_ABF_BF_U_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_RSV1, MSYUV_F3_ABF_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_RSV2, MSYUV_F3_ABF_RSV2, 4) \

#endif

// interpolation log
#ifndef MSYUV_MSABF_USE_META_BUFFER
  #define FOR_MSYUV_MSABF_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_NSR_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_BIL_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_NSR_R1_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_NSR_R2_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_BF_U_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_ABF_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_NSR_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_BIL_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_NSR_R1_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_NSR_R2_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_BF_U_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_ABF_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_NSR_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_BIL_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_NSR_R1_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_NSR_R2_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_BF_U_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_ABF_RSV2) \

#else
  #define FOR_MSYUV_MSABF_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON1, MSYUV_F1_ABF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON1, MSYUV_F1_ABF_NSR_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON1, MSYUV_F1_ABF_BIL_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON2, MSYUV_F1_ABF_NSR_R1_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON2, MSYUV_F1_ABF_NSR_R2_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_CON2, MSYUV_F1_ABF_BF_U_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_RSV1, MSYUV_F1_ABF_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_ABF_RSV2, MSYUV_F1_ABF_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON1, MSYUV_F2_ABF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON1, MSYUV_F2_ABF_NSR_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON1, MSYUV_F2_ABF_BIL_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON2, MSYUV_F2_ABF_NSR_R1_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON2, MSYUV_F2_ABF_NSR_R2_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_CON2, MSYUV_F2_ABF_BF_U_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_RSV1, MSYUV_F2_ABF_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_ABF_RSV2, MSYUV_F2_ABF_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON1, MSYUV_F3_ABF_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON1, MSYUV_F3_ABF_NSR_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON1, MSYUV_F3_ABF_BIL_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON2, MSYUV_F3_ABF_NSR_R1_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON2, MSYUV_F3_ABF_NSR_R2_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_CON2, MSYUV_F3_ABF_BF_U_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_RSV1, MSYUV_F3_ABF_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_ABF_RSV2, MSYUV_F3_ABF_RSV2) \

#endif

template <class T>
MVOID Smooth_MSYUV_MSABF(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmsabf_Param const& rUpperLowerMSYUV_MSABF,
    isp_msyuvmsabf_Param const& rLowerLowerMSYUV_MSABF,
    isp_msyuvmsabf_Param const& rUpperUpperMSYUV_MSABF,
    isp_msyuvmsabf_Param const& rLowerUpperMSYUV_MSABF,
    T& rSmoothMSYUV_MSABF) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // MSYUV_MSABF settings for upper ISO, lower Zoom
    // MSYUV_MSABF settings for lower ISO, lower Zoom
    // MSYUV_MSABF settings for upper ISO, upper Zoom
    // MSYUV_MSABF settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_MSYUV_MSABF =
      mtk::isphal::GET_PROP("vendor.debug.smooth_msyuvmsabf.enable", 0);

    INTER_LOG_IF(DB_enable_MSYUV_MSABF,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_MSYUV_MSABF, \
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

    FOR_MSYUV_MSABF_ELEMENTS_INTPL(rSmoothMSYUV_MSABF, \
      rLowerLowerMSYUV_MSABF, rUpperLowerMSYUV_MSABF, \
      rLowerUpperMSYUV_MSABF, rUpperUpperMSYUV_MSABF, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_MSYUV_MSABF != 0) {
      FOR_MSYUV_MSABF_ELEMENTS_LOG(rSmoothMSYUV_MSABF, \
        rLowerLowerMSYUV_MSABF, rUpperLowerMSYUV_MSABF, \
        rLowerUpperMSYUV_MSABF, rUpperUpperMSYUV_MSABF, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_MSYUV_MSABF)
    }
}

// interpolation core
#ifndef MSYUV_MSCNR_USE_META_BUFFER
  #define FOR_MSYUV_MSCNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_SCALE_CPY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_SCALE_CPY3, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_SCALE_SP3, 4, 32) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_COV_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_COV_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_COV_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_COV_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_VAR_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_VAR_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_VAR_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_VAR_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_RSV2, 4) \

#else
  #define FOR_MSYUV_MSCNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_CTRL, MSYUV_F1_CNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN1, MSYUV_F1_CNR_Y_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN1, MSYUV_F1_CNR_Y_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN1, MSYUV_F1_CNR_Y_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_CPY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_CPY3, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_SP3, 4, 32) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_SLK, MSYUV_F1_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_STD1, MSYUV_F1_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_STD2, MSYUV_F1_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_STD2, MSYUV_F1_CNR_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN1, MSYUV_F1_CNR_C_LDT_GAIN_COV_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN1, MSYUV_F1_CNR_C_LDT_GAIN_COV_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN1, MSYUV_F1_CNR_C_LDT_GAIN_COV_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN1, MSYUV_F1_CNR_C_LDT_GAIN_COV_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN2, MSYUV_F1_CNR_C_LDT_GAIN_VAR_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN2, MSYUV_F1_CNR_C_LDT_GAIN_VAR_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN2, MSYUV_F1_CNR_C_LDT_GAIN_VAR_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN2, MSYUV_F1_CNR_C_LDT_GAIN_VAR_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_SM_EDGE, MSYUV_F1_CNR_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_SM_EDGE, MSYUV_F1_CNR_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_POST, MSYUV_F1_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_POST, MSYUV_F1_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_CTRL, MSYUV_F2_CNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_SLK, MSYUV_F2_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_STD1, MSYUV_F2_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_STD2, MSYUV_F2_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_POST, MSYUV_F2_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_POST, MSYUV_F2_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_CTRL, MSYUV_F3_CNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_SLK, MSYUV_F3_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_STD1, MSYUV_F3_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_STD2, MSYUV_F3_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_POST, MSYUV_F3_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_POST, MSYUV_F3_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_CTRL, MSYUV_F4_CNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_SLK, MSYUV_F4_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_STD1, MSYUV_F4_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_STD2, MSYUV_F4_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_POST, MSYUV_F4_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_POST, MSYUV_F4_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_CTRL, MSYUV_F5_CNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_SLK, MSYUV_F5_CNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_STD1, MSYUV_F5_CNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_STD2, MSYUV_F5_CNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_POST, MSYUV_F5_CNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_POST, MSYUV_F5_CNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_CNR_RSV1, MSYUV_F0_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_CNR_RSV2, MSYUV_F0_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_RSV1, MSYUV_F1_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_RSV2, MSYUV_F1_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_RSV1, MSYUV_F2_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_RSV2, MSYUV_F2_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_RSV1, MSYUV_F3_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_RSV2, MSYUV_F3_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_RSV1, MSYUV_F4_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_RSV2, MSYUV_F4_CNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_RSV1, MSYUV_F5_CNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_RSV2, MSYUV_F5_CNR_RSV2, 4) \

#endif

// interpolation log
#ifndef MSYUV_MSCNR_USE_META_BUFFER
  #define FOR_MSYUV_MSCNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_Y_SCALE_SP3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_COV_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_COV_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_COV_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_COV_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_VAR_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_VAR_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_VAR_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_C_LDT_GAIN_VAR_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_CNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_CNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_CNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_CNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_CNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_CNR_RSV2) \

#else
  #define FOR_MSYUV_MSCNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_CTRL, MSYUV_F1_CNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN1, MSYUV_F1_CNR_Y_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN1, MSYUV_F1_CNR_Y_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN1, MSYUV_F1_CNR_Y_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_Y_GAIN2, MSYUV_F1_CNR_Y_SCALE_SP3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_SLK, MSYUV_F1_CNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_STD1, MSYUV_F1_CNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_STD2, MSYUV_F1_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_STD2, MSYUV_F1_CNR_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN1, MSYUV_F1_CNR_C_LDT_GAIN_COV_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN1, MSYUV_F1_CNR_C_LDT_GAIN_COV_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN1, MSYUV_F1_CNR_C_LDT_GAIN_COV_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN1, MSYUV_F1_CNR_C_LDT_GAIN_COV_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN2, MSYUV_F1_CNR_C_LDT_GAIN_VAR_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN2, MSYUV_F1_CNR_C_LDT_GAIN_VAR_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN2, MSYUV_F1_CNR_C_LDT_GAIN_VAR_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_LDT_GAIN2, MSYUV_F1_CNR_C_LDT_GAIN_VAR_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_SM_EDGE, MSYUV_F1_CNR_C_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_SM_EDGE, MSYUV_F1_CNR_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_POST, MSYUV_F1_CNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_POST, MSYUV_F1_CNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_CTRL, MSYUV_F2_CNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_SLK, MSYUV_F2_CNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_STD1, MSYUV_F2_CNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_STD2, MSYUV_F2_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_POST, MSYUV_F2_CNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_POST, MSYUV_F2_CNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_CTRL, MSYUV_F3_CNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_SLK, MSYUV_F3_CNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_STD1, MSYUV_F3_CNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_STD2, MSYUV_F3_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_POST, MSYUV_F3_CNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_POST, MSYUV_F3_CNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_CTRL, MSYUV_F4_CNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_SLK, MSYUV_F4_CNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_STD1, MSYUV_F4_CNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_STD2, MSYUV_F4_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_POST, MSYUV_F4_CNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_POST, MSYUV_F4_CNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_CTRL, MSYUV_F5_CNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_SLK, MSYUV_F5_CNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_STD1, MSYUV_F5_CNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_STD2, MSYUV_F5_CNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_POST, MSYUV_F5_CNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_POST, MSYUV_F5_CNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_CNR_RSV1, MSYUV_F0_CNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_CNR_RSV2, MSYUV_F0_CNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_RSV1, MSYUV_F1_CNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNR_RSV2, MSYUV_F1_CNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_RSV1, MSYUV_F2_CNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_CNR_RSV2, MSYUV_F2_CNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_RSV1, MSYUV_F3_CNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_CNR_RSV2, MSYUV_F3_CNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_RSV1, MSYUV_F4_CNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_CNR_RSV2, MSYUV_F4_CNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_RSV1, MSYUV_F5_CNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_CNR_RSV2, MSYUV_F5_CNR_RSV2) \

#endif

template <class T>
MVOID Smooth_MSYUV_MSCNR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmscnr_Param const& rUpperLowerMSYUV_MSCNR,
    isp_msyuvmscnr_Param const& rLowerLowerMSYUV_MSCNR,
    isp_msyuvmscnr_Param const& rUpperUpperMSYUV_MSCNR,
    isp_msyuvmscnr_Param const& rLowerUpperMSYUV_MSCNR,
    T& rSmoothMSYUV_MSCNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // MSYUV_MSCNR settings for upper ISO, lower Zoom
    // MSYUV_MSCNR settings for lower ISO, lower Zoom
    // MSYUV_MSCNR settings for upper ISO, upper Zoom
    // MSYUV_MSCNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_MSYUV_MSCNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_msyuvmscnr.enable", 0);

    INTER_LOG_IF(DB_enable_MSYUV_MSCNR,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_MSYUV_MSCNR, \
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

    FOR_MSYUV_MSCNR_ELEMENTS_INTPL(rSmoothMSYUV_MSCNR, \
      rLowerLowerMSYUV_MSCNR, rUpperLowerMSYUV_MSCNR, \
      rLowerUpperMSYUV_MSCNR, rUpperUpperMSYUV_MSCNR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_MSYUV_MSCNR != 0) {
      FOR_MSYUV_MSCNR_ELEMENTS_LOG(rSmoothMSYUV_MSCNR, \
        rLowerLowerMSYUV_MSCNR, rUpperLowerMSYUV_MSCNR, \
        rLowerUpperMSYUV_MSCNR, rUpperUpperMSYUV_MSCNR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_MSYUV_MSCNR)
    }
}

// interpolation core
#ifndef MSYUV_MSCNT_USE_META_BUFFER
  #define FOR_MSYUV_MSCNT_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_EN, 5) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_CEN_U, 4, 64) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_CEN_V, 4, 64) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_SP2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_GAIN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_GAIN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_GAIN_SP2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_GAIN1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_GAIN2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_RSV2, 4) \

#else
  #define FOR_MSYUV_MSCNT_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_CTRL, MSYUV_F1_CNT_EN, 5) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_CEN, MSYUV_F1_CNT_CEN_U, 4, 64) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_CEN, MSYUV_F1_CNT_CEN_V, 4, 64) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN1, MSYUV_F1_CNT_Y_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN1, MSYUV_F1_CNT_Y_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN1, MSYUV_F1_CNT_Y_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN2, MSYUV_F1_CNT_Y_CPY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN2, MSYUV_F1_CNT_Y_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN2, MSYUV_F1_CNT_Y_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN2, MSYUV_F1_CNT_Y_SP2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN1, MSYUV_F1_CNT_UV_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN1, MSYUV_F1_CNT_UV_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN1, MSYUV_F1_CNT_UV_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN2, MSYUV_F1_CNT_UV_GAIN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN2, MSYUV_F1_CNT_UV_GAIN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN2, MSYUV_F1_CNT_UV_GAIN_SP2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN1, MSYUV_F1_CNT_HUE_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN1, MSYUV_F1_CNT_HUE_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN1, MSYUV_F1_CNT_HUE_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN2, MSYUV_F1_CNT_HUE_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN2, MSYUV_F1_CNT_HUE_GAIN1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN2, MSYUV_F1_CNT_HUE_GAIN2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_RSV1, MSYUV_F1_CNT_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_RSV2, MSYUV_F1_CNT_RSV2, 4) \

#endif

// interpolation log
#ifndef MSYUV_MSCNT_USE_META_BUFFER
  #define FOR_MSYUV_MSCNT_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_CEN_U) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_CEN_V) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_Y_SP2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_GAIN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_GAIN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_UV_GAIN_SP2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_GAIN1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_HUE_GAIN2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_CNT_RSV2) \

#else
  #define FOR_MSYUV_MSCNT_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_CTRL, MSYUV_F1_CNT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_CEN, MSYUV_F1_CNT_CEN_U) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_CEN, MSYUV_F1_CNT_CEN_V) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN1, MSYUV_F1_CNT_Y_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN1, MSYUV_F1_CNT_Y_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN1, MSYUV_F1_CNT_Y_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN2, MSYUV_F1_CNT_Y_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN2, MSYUV_F1_CNT_Y_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN2, MSYUV_F1_CNT_Y_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_Y_GAIN2, MSYUV_F1_CNT_Y_SP2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN1, MSYUV_F1_CNT_UV_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN1, MSYUV_F1_CNT_UV_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN1, MSYUV_F1_CNT_UV_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN2, MSYUV_F1_CNT_UV_GAIN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN2, MSYUV_F1_CNT_UV_GAIN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_UV_GAIN2, MSYUV_F1_CNT_UV_GAIN_SP2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN1, MSYUV_F1_CNT_HUE_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN1, MSYUV_F1_CNT_HUE_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN1, MSYUV_F1_CNT_HUE_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN2, MSYUV_F1_CNT_HUE_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN2, MSYUV_F1_CNT_HUE_GAIN1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_HUE_GAIN2, MSYUV_F1_CNT_HUE_GAIN2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_RSV1, MSYUV_F1_CNT_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_CNT_RSV2, MSYUV_F1_CNT_RSV2) \

#endif

template <class T>
MVOID Smooth_MSYUV_MSCNT(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmscnt_Param const& rUpperLowerMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rLowerLowerMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rUpperUpperMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rLowerUpperMSYUV_MSCNT,
    T& rSmoothMSYUV_MSCNT) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // MSYUV_MSCNT settings for upper ISO, lower Zoom
    // MSYUV_MSCNT settings for lower ISO, lower Zoom
    // MSYUV_MSCNT settings for upper ISO, upper Zoom
    // MSYUV_MSCNT settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_MSYUV_MSCNT =
      mtk::isphal::GET_PROP("vendor.debug.smooth_msyuvmscnt.enable", 0);

    INTER_LOG_IF(DB_enable_MSYUV_MSCNT,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_MSYUV_MSCNT, \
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

    FOR_MSYUV_MSCNT_ELEMENTS_INTPL(rSmoothMSYUV_MSCNT, \
      rLowerLowerMSYUV_MSCNT, rUpperLowerMSYUV_MSCNT, \
      rLowerUpperMSYUV_MSCNT, rUpperUpperMSYUV_MSCNT, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_MSYUV_MSCNT != 0) {
      FOR_MSYUV_MSCNT_ELEMENTS_LOG(rSmoothMSYUV_MSCNT, \
        rLowerLowerMSYUV_MSCNT, rUpperLowerMSYUV_MSCNT, \
        rLowerUpperMSYUV_MSCNT, rUpperUpperMSYUV_MSCNT, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_MSYUV_MSCNT)
    }
}

// interpolation core
#ifndef MSYUV_MSEE_USE_META_BUFFER
  #define FOR_MSYUV_MSEE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_EE_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_EE_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_RSV2, 4) \

#else
  #define FOR_MSYUV_MSEE_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_BLND, MSYUV_F1_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_BLND, MSYUV_F1_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_BLND, MSYUV_F1_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CORE, MSYUV_F1_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN1, MSYUV_F1_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN1, MSYUV_F1_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN1, MSYUV_F1_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA1, MSYUV_F1_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA1, MSYUV_F1_EE_LUMA_MOD_Y0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA1, MSYUV_F1_EE_LUMA_MOD_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA1, MSYUV_F1_EE_LUMA_MOD_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA2, MSYUV_F1_EE_LUMA_MOD_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA2, MSYUV_F1_EE_LUMA_MOD_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA2, MSYUV_F1_EE_LUMA_MOD_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA3, MSYUV_F1_EE_LUMA_MOD_Y6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT1, MSYUV_F1_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT1, MSYUV_F1_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT1, MSYUV_F1_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT1, MSYUV_F1_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT2, MSYUV_F1_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT2, MSYUV_F1_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT2, MSYUV_F1_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT3, MSYUV_F1_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT3, MSYUV_F1_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ARTIFACT, MSYUV_F1_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ARTIFACT, MSYUV_F1_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ARTIFACT, MSYUV_F1_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ARTIFACT, MSYUV_F1_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CLIP, MSYUV_F1_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CLIP, MSYUV_F1_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CLIP, MSYUV_F1_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CLIP, MSYUV_F1_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN2, MSYUV_F1_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN2, MSYUV_F1_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ST, MSYUV_F1_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ST, MSYUV_F1_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ST, MSYUV_F1_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ST, MSYUV_F1_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_BLND, MSYUV_F2_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_BLND, MSYUV_F2_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_BLND, MSYUV_F2_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CORE, MSYUV_F2_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN1, MSYUV_F2_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN1, MSYUV_F2_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN1, MSYUV_F2_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_LUMA1, MSYUV_F2_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT1, MSYUV_F2_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT1, MSYUV_F2_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT1, MSYUV_F2_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT1, MSYUV_F2_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT2, MSYUV_F2_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT2, MSYUV_F2_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT2, MSYUV_F2_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT3, MSYUV_F2_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT3, MSYUV_F2_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ARTIFACT, MSYUV_F2_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ARTIFACT, MSYUV_F2_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ARTIFACT, MSYUV_F2_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ARTIFACT, MSYUV_F2_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CLIP, MSYUV_F2_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CLIP, MSYUV_F2_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CLIP, MSYUV_F2_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CLIP, MSYUV_F2_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN2, MSYUV_F2_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN2, MSYUV_F2_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ST, MSYUV_F2_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ST, MSYUV_F2_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ST, MSYUV_F2_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ST, MSYUV_F2_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_BLND, MSYUV_F3_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_BLND, MSYUV_F3_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_BLND, MSYUV_F3_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CORE, MSYUV_F3_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN1, MSYUV_F3_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN1, MSYUV_F3_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN1, MSYUV_F3_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_LUMA1, MSYUV_F3_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT1, MSYUV_F3_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT1, MSYUV_F3_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT1, MSYUV_F3_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT1, MSYUV_F3_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT2, MSYUV_F3_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT2, MSYUV_F3_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT2, MSYUV_F3_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT3, MSYUV_F3_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT3, MSYUV_F3_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ARTIFACT, MSYUV_F3_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ARTIFACT, MSYUV_F3_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ARTIFACT, MSYUV_F3_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ARTIFACT, MSYUV_F3_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CLIP, MSYUV_F3_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CLIP, MSYUV_F3_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CLIP, MSYUV_F3_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CLIP, MSYUV_F3_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN2, MSYUV_F3_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN2, MSYUV_F3_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ST, MSYUV_F3_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ST, MSYUV_F3_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ST, MSYUV_F3_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ST, MSYUV_F3_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_BLND, MSYUV_F4_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_BLND, MSYUV_F4_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_BLND, MSYUV_F4_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CORE, MSYUV_F4_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN1, MSYUV_F4_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN1, MSYUV_F4_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN1, MSYUV_F4_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_LUMA1, MSYUV_F4_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT1, MSYUV_F4_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT1, MSYUV_F4_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT1, MSYUV_F4_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT1, MSYUV_F4_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT2, MSYUV_F4_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT2, MSYUV_F4_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT2, MSYUV_F4_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT3, MSYUV_F4_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT3, MSYUV_F4_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ARTIFACT, MSYUV_F4_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ARTIFACT, MSYUV_F4_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ARTIFACT, MSYUV_F4_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ARTIFACT, MSYUV_F4_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CLIP, MSYUV_F4_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CLIP, MSYUV_F4_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CLIP, MSYUV_F4_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CLIP, MSYUV_F4_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN2, MSYUV_F4_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN2, MSYUV_F4_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ST, MSYUV_F4_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ST, MSYUV_F4_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ST, MSYUV_F4_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ST, MSYUV_F4_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_BLND, MSYUV_F5_EE_DI_BLND_OFST, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_BLND, MSYUV_F5_EE_DI_BLND_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_BLND, MSYUV_F5_EE_ISO_BLND_RAT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CORE, MSYUV_F5_EE_FLT_CORE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN1, MSYUV_F5_EE_H1_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN1, MSYUV_F5_EE_H2_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN1, MSYUV_F5_EE_H3_GN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_LUMA1, MSYUV_F5_EE_LUMA_MOD_EN, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT1, MSYUV_F5_EE_GLUT_X1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT1, MSYUV_F5_EE_GLUT_X2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT1, MSYUV_F5_EE_GLUT_X3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT1, MSYUV_F5_EE_GLUT_X4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT2, MSYUV_F5_EE_GLUT_Y1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT2, MSYUV_F5_EE_GLUT_Y2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT2, MSYUV_F5_EE_GLUT_Y3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT3, MSYUV_F5_EE_GLUT_Y4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT3, MSYUV_F5_EE_GLUT_Y5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ARTIFACT, MSYUV_F5_EE_DOT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ARTIFACT, MSYUV_F5_EE_DOT_REDUC_AMNT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ARTIFACT, MSYUV_F5_EE_OVRSH_CLIP_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ARTIFACT, MSYUV_F5_EE_RESP_SMO_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CLIP, MSYUV_F5_EE_RESP_CLIP_LUMA_UPB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CLIP, MSYUV_F5_EE_RESP_CLIP_LUMA_LWB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CLIP, MSYUV_F5_EE_RESP_CLIP_LUMA_SPC_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CLIP, MSYUV_F5_EE_RESP_CLIP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN2, MSYUV_F5_EE_MASTER_GN_POS, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN2, MSYUV_F5_EE_MASTER_GN_NEG, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ST, MSYUV_F5_EE_ST_LB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ST, MSYUV_F5_EE_ST_UB, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ST, MSYUV_F5_EE_ST_OFST_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ST, MSYUV_F5_EE_ST_SL_RESP, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_EE_RSV1, MSYUV_F0_EE_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_EE_RSV2, MSYUV_F0_EE_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RSV1, MSYUV_F1_EE_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RSV2, MSYUV_F1_EE_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RSV1, MSYUV_F2_EE_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RSV2, MSYUV_F2_EE_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RSV1, MSYUV_F3_EE_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RSV2, MSYUV_F3_EE_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RSV1, MSYUV_F4_EE_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RSV2, MSYUV_F4_EE_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RSV1, MSYUV_F5_EE_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RSV2, MSYUV_F5_EE_RSV2, 4) \

#endif

// interpolation log
#ifndef MSYUV_MSEE_USE_META_BUFFER
  #define FOR_MSYUV_MSEE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_H1_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_H2_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_H3_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_LUMA_MOD_Y6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_DOT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ST_LB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ST_UB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_H1_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_H2_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_H3_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_DOT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ST_LB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ST_UB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_H1_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_H2_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_H3_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_DOT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ST_LB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ST_UB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_H1_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_H2_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_H3_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_DOT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ST_LB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ST_UB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_H1_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_H2_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_H3_GN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_X1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_X2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_X3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_X4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_DOT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ST_LB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ST_UB) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_EE_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_EE_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_EE_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_EE_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_EE_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_EE_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_EE_RSV2) \

#else
  #define FOR_MSYUV_MSEE_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_BLND, MSYUV_F1_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_BLND, MSYUV_F1_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_BLND, MSYUV_F1_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CORE, MSYUV_F1_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN1, MSYUV_F1_EE_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN1, MSYUV_F1_EE_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN1, MSYUV_F1_EE_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA1, MSYUV_F1_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA1, MSYUV_F1_EE_LUMA_MOD_Y0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA1, MSYUV_F1_EE_LUMA_MOD_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA1, MSYUV_F1_EE_LUMA_MOD_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA2, MSYUV_F1_EE_LUMA_MOD_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA2, MSYUV_F1_EE_LUMA_MOD_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA2, MSYUV_F1_EE_LUMA_MOD_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_LUMA3, MSYUV_F1_EE_LUMA_MOD_Y6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT1, MSYUV_F1_EE_GLUT_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT1, MSYUV_F1_EE_GLUT_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT1, MSYUV_F1_EE_GLUT_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT1, MSYUV_F1_EE_GLUT_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT2, MSYUV_F1_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT2, MSYUV_F1_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT2, MSYUV_F1_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT3, MSYUV_F1_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GLUT3, MSYUV_F1_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ARTIFACT, MSYUV_F1_EE_DOT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ARTIFACT, MSYUV_F1_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ARTIFACT, MSYUV_F1_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ARTIFACT, MSYUV_F1_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CLIP, MSYUV_F1_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CLIP, MSYUV_F1_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CLIP, MSYUV_F1_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_CLIP, MSYUV_F1_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN2, MSYUV_F1_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_GN2, MSYUV_F1_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ST, MSYUV_F1_EE_ST_LB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ST, MSYUV_F1_EE_ST_UB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ST, MSYUV_F1_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_ST, MSYUV_F1_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_BLND, MSYUV_F2_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_BLND, MSYUV_F2_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_BLND, MSYUV_F2_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CORE, MSYUV_F2_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN1, MSYUV_F2_EE_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN1, MSYUV_F2_EE_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN1, MSYUV_F2_EE_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_LUMA1, MSYUV_F2_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT1, MSYUV_F2_EE_GLUT_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT1, MSYUV_F2_EE_GLUT_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT1, MSYUV_F2_EE_GLUT_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT1, MSYUV_F2_EE_GLUT_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT2, MSYUV_F2_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT2, MSYUV_F2_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT2, MSYUV_F2_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT3, MSYUV_F2_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GLUT3, MSYUV_F2_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ARTIFACT, MSYUV_F2_EE_DOT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ARTIFACT, MSYUV_F2_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ARTIFACT, MSYUV_F2_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ARTIFACT, MSYUV_F2_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CLIP, MSYUV_F2_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CLIP, MSYUV_F2_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CLIP, MSYUV_F2_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_CLIP, MSYUV_F2_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN2, MSYUV_F2_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_GN2, MSYUV_F2_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ST, MSYUV_F2_EE_ST_LB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ST, MSYUV_F2_EE_ST_UB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ST, MSYUV_F2_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_ST, MSYUV_F2_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_BLND, MSYUV_F3_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_BLND, MSYUV_F3_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_BLND, MSYUV_F3_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CORE, MSYUV_F3_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN1, MSYUV_F3_EE_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN1, MSYUV_F3_EE_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN1, MSYUV_F3_EE_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_LUMA1, MSYUV_F3_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT1, MSYUV_F3_EE_GLUT_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT1, MSYUV_F3_EE_GLUT_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT1, MSYUV_F3_EE_GLUT_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT1, MSYUV_F3_EE_GLUT_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT2, MSYUV_F3_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT2, MSYUV_F3_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT2, MSYUV_F3_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT3, MSYUV_F3_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GLUT3, MSYUV_F3_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ARTIFACT, MSYUV_F3_EE_DOT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ARTIFACT, MSYUV_F3_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ARTIFACT, MSYUV_F3_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ARTIFACT, MSYUV_F3_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CLIP, MSYUV_F3_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CLIP, MSYUV_F3_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CLIP, MSYUV_F3_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_CLIP, MSYUV_F3_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN2, MSYUV_F3_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_GN2, MSYUV_F3_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ST, MSYUV_F3_EE_ST_LB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ST, MSYUV_F3_EE_ST_UB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ST, MSYUV_F3_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_ST, MSYUV_F3_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_BLND, MSYUV_F4_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_BLND, MSYUV_F4_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_BLND, MSYUV_F4_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CORE, MSYUV_F4_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN1, MSYUV_F4_EE_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN1, MSYUV_F4_EE_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN1, MSYUV_F4_EE_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_LUMA1, MSYUV_F4_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT1, MSYUV_F4_EE_GLUT_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT1, MSYUV_F4_EE_GLUT_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT1, MSYUV_F4_EE_GLUT_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT1, MSYUV_F4_EE_GLUT_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT2, MSYUV_F4_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT2, MSYUV_F4_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT2, MSYUV_F4_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT3, MSYUV_F4_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GLUT3, MSYUV_F4_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ARTIFACT, MSYUV_F4_EE_DOT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ARTIFACT, MSYUV_F4_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ARTIFACT, MSYUV_F4_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ARTIFACT, MSYUV_F4_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CLIP, MSYUV_F4_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CLIP, MSYUV_F4_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CLIP, MSYUV_F4_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_CLIP, MSYUV_F4_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN2, MSYUV_F4_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_GN2, MSYUV_F4_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ST, MSYUV_F4_EE_ST_LB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ST, MSYUV_F4_EE_ST_UB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ST, MSYUV_F4_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_ST, MSYUV_F4_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_BLND, MSYUV_F5_EE_DI_BLND_OFST) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_BLND, MSYUV_F5_EE_DI_BLND_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_BLND, MSYUV_F5_EE_ISO_BLND_RAT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CORE, MSYUV_F5_EE_FLT_CORE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN1, MSYUV_F5_EE_H1_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN1, MSYUV_F5_EE_H2_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN1, MSYUV_F5_EE_H3_GN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_LUMA1, MSYUV_F5_EE_LUMA_MOD_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT1, MSYUV_F5_EE_GLUT_X1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT1, MSYUV_F5_EE_GLUT_X2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT1, MSYUV_F5_EE_GLUT_X3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT1, MSYUV_F5_EE_GLUT_X4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT2, MSYUV_F5_EE_GLUT_Y1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT2, MSYUV_F5_EE_GLUT_Y2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT2, MSYUV_F5_EE_GLUT_Y3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT3, MSYUV_F5_EE_GLUT_Y4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GLUT3, MSYUV_F5_EE_GLUT_Y5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ARTIFACT, MSYUV_F5_EE_DOT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ARTIFACT, MSYUV_F5_EE_DOT_REDUC_AMNT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ARTIFACT, MSYUV_F5_EE_OVRSH_CLIP_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ARTIFACT, MSYUV_F5_EE_RESP_SMO_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CLIP, MSYUV_F5_EE_RESP_CLIP_LUMA_UPB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CLIP, MSYUV_F5_EE_RESP_CLIP_LUMA_LWB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CLIP, MSYUV_F5_EE_RESP_CLIP_LUMA_SPC_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_CLIP, MSYUV_F5_EE_RESP_CLIP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN2, MSYUV_F5_EE_MASTER_GN_POS) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_GN2, MSYUV_F5_EE_MASTER_GN_NEG) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ST, MSYUV_F5_EE_ST_LB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ST, MSYUV_F5_EE_ST_UB) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ST, MSYUV_F5_EE_ST_OFST_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_ST, MSYUV_F5_EE_ST_SL_RESP) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_EE_RSV1, MSYUV_F0_EE_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_EE_RSV2, MSYUV_F0_EE_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RSV1, MSYUV_F1_EE_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_EE_RSV2, MSYUV_F1_EE_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RSV1, MSYUV_F2_EE_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_EE_RSV2, MSYUV_F2_EE_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RSV1, MSYUV_F3_EE_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_EE_RSV2, MSYUV_F3_EE_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RSV1, MSYUV_F4_EE_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_EE_RSV2, MSYUV_F4_EE_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RSV1, MSYUV_F5_EE_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_EE_RSV2, MSYUV_F5_EE_RSV2) \

#endif

template <class T>
MVOID Smooth_MSYUV_MSEE(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmsee_Param const& rUpperLowerMSYUV_MSEE,
    isp_msyuvmsee_Param const& rLowerLowerMSYUV_MSEE,
    isp_msyuvmsee_Param const& rUpperUpperMSYUV_MSEE,
    isp_msyuvmsee_Param const& rLowerUpperMSYUV_MSEE,
    T& rSmoothMSYUV_MSEE) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // MSYUV_MSEE settings for upper ISO, lower Zoom
    // MSYUV_MSEE settings for lower ISO, lower Zoom
    // MSYUV_MSEE settings for upper ISO, upper Zoom
    // MSYUV_MSEE settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_MSYUV_MSEE =
      mtk::isphal::GET_PROP("vendor.debug.smooth_msyuvmsee.enable", 0);

    INTER_LOG_IF(DB_enable_MSYUV_MSEE,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_MSYUV_MSEE, \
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

    FOR_MSYUV_MSEE_ELEMENTS_INTPL(rSmoothMSYUV_MSEE, \
      rLowerLowerMSYUV_MSEE, rUpperLowerMSYUV_MSEE, \
      rLowerUpperMSYUV_MSEE, rUpperUpperMSYUV_MSEE, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_MSYUV_MSEE != 0) {
      FOR_MSYUV_MSEE_ELEMENTS_LOG(rSmoothMSYUV_MSEE, \
        rLowerLowerMSYUV_MSEE, rUpperLowerMSYUV_MSEE, \
        rLowerUpperMSYUV_MSEE, rUpperUpperMSYUV_MSEE, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_MSYUV_MSEE)
    }
}

// interpolation core
#ifndef MSYUV_MSSNR_USE_META_BUFFER
  #define FOR_MSYUV_MSSNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_IN_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_PFLT_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_FLT1_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_FLT2_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_FLT3_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_FLT_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_NLM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_NLM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_NLM_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_NLM_ACT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_IM_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_IM_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_IM_DECT_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_CPY8, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_SCALE_SP8, 4, 32) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_RSV2, 4) \

#else
  #define FOR_MSYUV_MSSNR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_STD, MSYUV_F0_SNR_TNR_IN_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_CONG, MSYUV_F0_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_CONG, MSYUV_F0_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_GAIN, MSYUV_F0_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_GAIN, MSYUV_F0_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR, MSYUV_F0_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR, MSYUV_F0_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR, MSYUV_F0_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR, MSYUV_F0_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE, MSYUV_F0_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE, MSYUV_F0_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE, MSYUV_F0_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE, MSYUV_F0_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_CTRL, MSYUV_F1_SNR_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_CTRL, MSYUV_F1_SNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_CTRL, MSYUV_F1_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_Y_PFLT_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_Y_FLT1_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_Y_FLT2_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_Y_FLT3_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_C_FLT_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_Y_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_Y_SM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_Y_SM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_Y_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_NLM, MSYUV_F1_SNR_Y_NLM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_NLM, MSYUV_F1_SNR_Y_NLM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_NLM, MSYUV_F1_SNR_Y_NLM_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_NLM, MSYUV_F1_SNR_Y_NLM_ACT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_IM, MSYUV_F1_SNR_Y_IM_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_IM, MSYUV_F1_SNR_Y_IM_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_IM, MSYUV_F1_SNR_Y_IM_DECT_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_CEN, MSYUV_F1_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_LR, MSYUV_F1_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_LR, MSYUV_F1_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN1, MSYUV_F1_SNR_Y_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN1, MSYUV_F1_SNR_Y_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN1, MSYUV_F1_SNR_Y_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN1, MSYUV_F1_SNR_Y_CPX4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN2, MSYUV_F1_SNR_Y_CPX5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN2, MSYUV_F1_SNR_Y_CPX6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN2, MSYUV_F1_SNR_Y_CPX7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN2, MSYUV_F1_SNR_Y_CPX8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN4, MSYUV_F1_SNR_Y_SCALE_CPY6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN4, MSYUV_F1_SNR_Y_SCALE_CPY7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN4, MSYUV_F1_SNR_Y_SCALE_CPY8, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN4, MSYUV_F1_SNR_Y_SCALE_SP8, 4, 32) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SLK, MSYUV_F1_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD1, MSYUV_F1_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD1, MSYUV_F1_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD2, MSYUV_F1_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD2, MSYUV_F1_SNR_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD2, MSYUV_F1_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_ML, MSYUV_F1_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_ML, MSYUV_F1_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_ML, MSYUV_F1_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_HF_W, MSYUV_F1_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_HF_W, MSYUV_F1_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_HF_W, MSYUV_F1_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_HF_W, MSYUV_F1_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_BLD, MSYUV_F1_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_BLD, MSYUV_F1_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_DITH, MSYUV_F1_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_DITH, MSYUV_F1_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_ACT_BLD, MSYUV_F1_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_CONG, MSYUV_F1_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_CONG, MSYUV_F1_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_GAIN, MSYUV_F1_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_GAIN, MSYUV_F1_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR, MSYUV_F1_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR, MSYUV_F1_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR, MSYUV_F1_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR, MSYUV_F1_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE, MSYUV_F1_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE, MSYUV_F1_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE, MSYUV_F1_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE, MSYUV_F1_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_CTRL, MSYUV_F2_SNR_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_CTRL, MSYUV_F2_SNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_CTRL, MSYUV_F2_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_CEN, MSYUV_F2_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_LR, MSYUV_F2_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_LR, MSYUV_F2_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_SLK, MSYUV_F2_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD1, MSYUV_F2_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD1, MSYUV_F2_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD2, MSYUV_F2_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD2, MSYUV_F2_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_ML, MSYUV_F2_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_ML, MSYUV_F2_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_ML, MSYUV_F2_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_HF_W, MSYUV_F2_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_HF_W, MSYUV_F2_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_HF_W, MSYUV_F2_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_HF_W, MSYUV_F2_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_BLD, MSYUV_F2_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_BLD, MSYUV_F2_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_DITH, MSYUV_F2_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_DITH, MSYUV_F2_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_ACT_BLD, MSYUV_F2_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_CONG, MSYUV_F2_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_CONG, MSYUV_F2_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_GAIN, MSYUV_F2_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_GAIN, MSYUV_F2_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR, MSYUV_F2_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR, MSYUV_F2_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR, MSYUV_F2_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR, MSYUV_F2_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE, MSYUV_F2_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE, MSYUV_F2_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE, MSYUV_F2_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE, MSYUV_F2_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_CTRL, MSYUV_F3_SNR_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_CTRL, MSYUV_F3_SNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_CTRL, MSYUV_F3_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_CEN, MSYUV_F3_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_LR, MSYUV_F3_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_LR, MSYUV_F3_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_SLK, MSYUV_F3_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD1, MSYUV_F3_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD1, MSYUV_F3_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD2, MSYUV_F3_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD2, MSYUV_F3_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_ML, MSYUV_F3_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_ML, MSYUV_F3_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_ML, MSYUV_F3_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_HF_W, MSYUV_F3_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_HF_W, MSYUV_F3_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_HF_W, MSYUV_F3_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_HF_W, MSYUV_F3_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_BLD, MSYUV_F3_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_BLD, MSYUV_F3_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_DITH, MSYUV_F3_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_DITH, MSYUV_F3_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_ACT_BLD, MSYUV_F3_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_CONG, MSYUV_F3_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_CONG, MSYUV_F3_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_GAIN, MSYUV_F3_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_GAIN, MSYUV_F3_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR, MSYUV_F3_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR, MSYUV_F3_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR, MSYUV_F3_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR, MSYUV_F3_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE, MSYUV_F3_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE, MSYUV_F3_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE, MSYUV_F3_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE, MSYUV_F3_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_CTRL, MSYUV_F4_SNR_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_CTRL, MSYUV_F4_SNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_CTRL, MSYUV_F4_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_CEN, MSYUV_F4_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_LR, MSYUV_F4_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_LR, MSYUV_F4_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_SLK, MSYUV_F4_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD1, MSYUV_F4_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD1, MSYUV_F4_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD2, MSYUV_F4_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD2, MSYUV_F4_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_ML, MSYUV_F4_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_ML, MSYUV_F4_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_ML, MSYUV_F4_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_HF_W, MSYUV_F4_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_HF_W, MSYUV_F4_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_HF_W, MSYUV_F4_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_HF_W, MSYUV_F4_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_BLD, MSYUV_F4_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_BLD, MSYUV_F4_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_DITH, MSYUV_F4_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_DITH, MSYUV_F4_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_ACT_BLD, MSYUV_F4_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_CONG, MSYUV_F4_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_CONG, MSYUV_F4_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_GAIN, MSYUV_F4_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_GAIN, MSYUV_F4_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR, MSYUV_F4_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR, MSYUV_F4_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR, MSYUV_F4_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR, MSYUV_F4_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE, MSYUV_F4_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE, MSYUV_F4_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE, MSYUV_F4_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE, MSYUV_F4_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_CTRL, MSYUV_F5_SNR_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_CTRL, MSYUV_F5_SNR_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_CTRL, MSYUV_F5_SNR_Y_L3_OFF, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_CEN, MSYUV_F5_SNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_LR, MSYUV_F5_SNR_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_LR, MSYUV_F5_SNR_C_ALPHA_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_SLK, MSYUV_F5_SNR_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD1, MSYUV_F5_SNR_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD1, MSYUV_F5_SNR_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD2, MSYUV_F5_SNR_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD2, MSYUV_F5_SNR_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_ML, MSYUV_F5_SNR_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_ML, MSYUV_F5_SNR_Y_L2_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_ML, MSYUV_F5_SNR_Y_L3_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_HF_W, MSYUV_F5_SNR_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_HF_W, MSYUV_F5_SNR_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_HF_W, MSYUV_F5_SNR_Y_L2_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_HF_W, MSYUV_F5_SNR_Y_L3_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_BLD, MSYUV_F5_SNR_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_BLD, MSYUV_F5_SNR_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_DITH, MSYUV_F5_SNR_Y_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_DITH, MSYUV_F5_SNR_C_DITH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_ACT_BLD, MSYUV_F5_SNR_Y_ACT_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_CONG, MSYUV_F5_SNR_TNR_GAIN_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_CONG, MSYUV_F5_SNR_TNR_BLD_WEI, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_GAIN, MSYUV_F5_SNR_TNR_GAIN_OCCL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_GAIN, MSYUV_F5_SNR_TNR_GAIN_MO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR, MSYUV_F5_SNR_TNR_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR, MSYUV_F5_SNR_TNR_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR, MSYUV_F5_SNR_TNR_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR, MSYUV_F5_SNR_TNR_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE, MSYUV_F5_SNR_TNR_PRE_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE, MSYUV_F5_SNR_TNR_PRE_BLD_C_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE, MSYUV_F5_SNR_TNR_PRE_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE, MSYUV_F5_SNR_TNR_PRE_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_RSV1, MSYUV_F0_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_RSV2, MSYUV_F0_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_RSV1, MSYUV_F1_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_RSV2, MSYUV_F1_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_RSV1, MSYUV_F2_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_RSV2, MSYUV_F2_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_RSV1, MSYUV_F3_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_RSV2, MSYUV_F3_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_RSV1, MSYUV_F4_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_RSV2, MSYUV_F4_SNR_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_RSV1, MSYUV_F5_SNR_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_RSV2, MSYUV_F5_SNR_RSV2, 4) \

#endif

// interpolation log
#ifndef MSYUV_MSSNR_USE_META_BUFFER
  #define FOR_MSYUV_MSSNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_IN_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_PFLT_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_FLT1_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_FLT2_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_FLT3_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_FLT_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SM_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SM_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_NLM_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_NLM_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_NLM_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_NLM_ACT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_IM_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_IM_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_IM_DECT_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_CPX8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_CPY8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_SCALE_SP8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_C_DITH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNR_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNR_RSV2) \

#else
  #define FOR_MSYUV_MSSNR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_STD, MSYUV_F0_SNR_TNR_IN_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_CONG, MSYUV_F0_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_CONG, MSYUV_F0_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_GAIN, MSYUV_F0_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_GAIN, MSYUV_F0_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR, MSYUV_F0_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR, MSYUV_F0_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR, MSYUV_F0_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR, MSYUV_F0_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE, MSYUV_F0_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE, MSYUV_F0_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE, MSYUV_F0_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_TNR_PRE, MSYUV_F0_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_CTRL, MSYUV_F1_SNR_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_CTRL, MSYUV_F1_SNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_CTRL, MSYUV_F1_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_Y_PFLT_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_Y_FLT1_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_Y_FLT2_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_Y_FLT3_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_FLT, MSYUV_F1_SNR_C_FLT_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_Y_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_Y_SM_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_Y_SM_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_Y_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_C_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SM_EDGE, MSYUV_F1_SNR_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_NLM, MSYUV_F1_SNR_Y_NLM_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_NLM, MSYUV_F1_SNR_Y_NLM_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_NLM, MSYUV_F1_SNR_Y_NLM_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_NLM, MSYUV_F1_SNR_Y_NLM_ACT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_IM, MSYUV_F1_SNR_Y_IM_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_IM, MSYUV_F1_SNR_Y_IM_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_IM, MSYUV_F1_SNR_Y_IM_DECT_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_CEN, MSYUV_F1_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_LR, MSYUV_F1_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_LR, MSYUV_F1_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN1, MSYUV_F1_SNR_Y_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN1, MSYUV_F1_SNR_Y_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN1, MSYUV_F1_SNR_Y_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN1, MSYUV_F1_SNR_Y_CPX4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN2, MSYUV_F1_SNR_Y_CPX5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN2, MSYUV_F1_SNR_Y_CPX6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN2, MSYUV_F1_SNR_Y_CPX7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN2, MSYUV_F1_SNR_Y_CPX8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN3, MSYUV_F1_SNR_Y_SCALE_CPY5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN4, MSYUV_F1_SNR_Y_SCALE_CPY6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN4, MSYUV_F1_SNR_Y_SCALE_CPY7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN4, MSYUV_F1_SNR_Y_SCALE_CPY8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_Y_GAIN4, MSYUV_F1_SNR_Y_SCALE_SP8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_SLK, MSYUV_F1_SNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD1, MSYUV_F1_SNR_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD1, MSYUV_F1_SNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD2, MSYUV_F1_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD2, MSYUV_F1_SNR_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_STD2, MSYUV_F1_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_ML, MSYUV_F1_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_ML, MSYUV_F1_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_ML, MSYUV_F1_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_HF_W, MSYUV_F1_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_HF_W, MSYUV_F1_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_HF_W, MSYUV_F1_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_HF_W, MSYUV_F1_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_BLD, MSYUV_F1_SNR_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_BLD, MSYUV_F1_SNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_DITH, MSYUV_F1_SNR_Y_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_DITH, MSYUV_F1_SNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_ACT_BLD, MSYUV_F1_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_CONG, MSYUV_F1_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_CONG, MSYUV_F1_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_GAIN, MSYUV_F1_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_GAIN, MSYUV_F1_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR, MSYUV_F1_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR, MSYUV_F1_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR, MSYUV_F1_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR, MSYUV_F1_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE, MSYUV_F1_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE, MSYUV_F1_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE, MSYUV_F1_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_TNR_PRE, MSYUV_F1_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_CTRL, MSYUV_F2_SNR_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_CTRL, MSYUV_F2_SNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_CTRL, MSYUV_F2_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_CEN, MSYUV_F2_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_LR, MSYUV_F2_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_LR, MSYUV_F2_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_SLK, MSYUV_F2_SNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD1, MSYUV_F2_SNR_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD1, MSYUV_F2_SNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD2, MSYUV_F2_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_STD2, MSYUV_F2_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_ML, MSYUV_F2_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_ML, MSYUV_F2_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_ML, MSYUV_F2_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_HF_W, MSYUV_F2_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_HF_W, MSYUV_F2_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_HF_W, MSYUV_F2_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_HF_W, MSYUV_F2_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_BLD, MSYUV_F2_SNR_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_BLD, MSYUV_F2_SNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_DITH, MSYUV_F2_SNR_Y_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_DITH, MSYUV_F2_SNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_ACT_BLD, MSYUV_F2_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_CONG, MSYUV_F2_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_CONG, MSYUV_F2_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_GAIN, MSYUV_F2_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_GAIN, MSYUV_F2_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR, MSYUV_F2_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR, MSYUV_F2_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR, MSYUV_F2_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR, MSYUV_F2_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE, MSYUV_F2_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE, MSYUV_F2_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE, MSYUV_F2_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_TNR_PRE, MSYUV_F2_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_CTRL, MSYUV_F3_SNR_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_CTRL, MSYUV_F3_SNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_CTRL, MSYUV_F3_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_CEN, MSYUV_F3_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_LR, MSYUV_F3_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_LR, MSYUV_F3_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_SLK, MSYUV_F3_SNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD1, MSYUV_F3_SNR_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD1, MSYUV_F3_SNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD2, MSYUV_F3_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_STD2, MSYUV_F3_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_ML, MSYUV_F3_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_ML, MSYUV_F3_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_ML, MSYUV_F3_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_HF_W, MSYUV_F3_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_HF_W, MSYUV_F3_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_HF_W, MSYUV_F3_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_HF_W, MSYUV_F3_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_BLD, MSYUV_F3_SNR_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_BLD, MSYUV_F3_SNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_DITH, MSYUV_F3_SNR_Y_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_DITH, MSYUV_F3_SNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_ACT_BLD, MSYUV_F3_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_CONG, MSYUV_F3_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_CONG, MSYUV_F3_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_GAIN, MSYUV_F3_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_GAIN, MSYUV_F3_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR, MSYUV_F3_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR, MSYUV_F3_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR, MSYUV_F3_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR, MSYUV_F3_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE, MSYUV_F3_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE, MSYUV_F3_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE, MSYUV_F3_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_TNR_PRE, MSYUV_F3_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_CTRL, MSYUV_F4_SNR_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_CTRL, MSYUV_F4_SNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_CTRL, MSYUV_F4_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_CEN, MSYUV_F4_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_LR, MSYUV_F4_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_LR, MSYUV_F4_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_SLK, MSYUV_F4_SNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD1, MSYUV_F4_SNR_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD1, MSYUV_F4_SNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD2, MSYUV_F4_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_STD2, MSYUV_F4_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_ML, MSYUV_F4_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_ML, MSYUV_F4_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_ML, MSYUV_F4_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_HF_W, MSYUV_F4_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_HF_W, MSYUV_F4_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_HF_W, MSYUV_F4_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_HF_W, MSYUV_F4_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_BLD, MSYUV_F4_SNR_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_BLD, MSYUV_F4_SNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_DITH, MSYUV_F4_SNR_Y_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_DITH, MSYUV_F4_SNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_ACT_BLD, MSYUV_F4_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_CONG, MSYUV_F4_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_CONG, MSYUV_F4_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_GAIN, MSYUV_F4_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_GAIN, MSYUV_F4_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR, MSYUV_F4_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR, MSYUV_F4_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR, MSYUV_F4_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR, MSYUV_F4_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE, MSYUV_F4_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE, MSYUV_F4_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE, MSYUV_F4_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_TNR_PRE, MSYUV_F4_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_CTRL, MSYUV_F5_SNR_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_CTRL, MSYUV_F5_SNR_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_CTRL, MSYUV_F5_SNR_Y_L3_OFF) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_CEN, MSYUV_F5_SNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_LR, MSYUV_F5_SNR_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_LR, MSYUV_F5_SNR_C_ALPHA_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_SLK, MSYUV_F5_SNR_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD1, MSYUV_F5_SNR_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD1, MSYUV_F5_SNR_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD2, MSYUV_F5_SNR_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_STD2, MSYUV_F5_SNR_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_ML, MSYUV_F5_SNR_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_ML, MSYUV_F5_SNR_Y_L2_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_ML, MSYUV_F5_SNR_Y_L3_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_HF_W, MSYUV_F5_SNR_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_HF_W, MSYUV_F5_SNR_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_HF_W, MSYUV_F5_SNR_Y_L2_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_HF_W, MSYUV_F5_SNR_Y_L3_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_BLD, MSYUV_F5_SNR_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_BLD, MSYUV_F5_SNR_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_DITH, MSYUV_F5_SNR_Y_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_DITH, MSYUV_F5_SNR_C_DITH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_ACT_BLD, MSYUV_F5_SNR_Y_ACT_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_CONG, MSYUV_F5_SNR_TNR_GAIN_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_CONG, MSYUV_F5_SNR_TNR_BLD_WEI) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_GAIN, MSYUV_F5_SNR_TNR_GAIN_OCCL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_GAIN, MSYUV_F5_SNR_TNR_GAIN_MO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR, MSYUV_F5_SNR_TNR_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR, MSYUV_F5_SNR_TNR_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR, MSYUV_F5_SNR_TNR_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR, MSYUV_F5_SNR_TNR_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE, MSYUV_F5_SNR_TNR_PRE_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE, MSYUV_F5_SNR_TNR_PRE_BLD_C_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE, MSYUV_F5_SNR_TNR_PRE_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_TNR_PRE, MSYUV_F5_SNR_TNR_PRE_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_RSV1, MSYUV_F0_SNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNR_RSV2, MSYUV_F0_SNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_RSV1, MSYUV_F1_SNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNR_RSV2, MSYUV_F1_SNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_RSV1, MSYUV_F2_SNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNR_RSV2, MSYUV_F2_SNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_RSV1, MSYUV_F3_SNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNR_RSV2, MSYUV_F3_SNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_RSV1, MSYUV_F4_SNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNR_RSV2, MSYUV_F4_SNR_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_RSV1, MSYUV_F5_SNR_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNR_RSV2, MSYUV_F5_SNR_RSV2) \

#endif

template <class T>
MVOID Smooth_MSYUV_MSSNR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmssnr_Param const& rUpperLowerMSYUV_MSSNR,
    isp_msyuvmssnr_Param const& rLowerLowerMSYUV_MSSNR,
    isp_msyuvmssnr_Param const& rUpperUpperMSYUV_MSSNR,
    isp_msyuvmssnr_Param const& rLowerUpperMSYUV_MSSNR,
    T& rSmoothMSYUV_MSSNR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // MSYUV_MSSNR settings for upper ISO, lower Zoom
    // MSYUV_MSSNR settings for lower ISO, lower Zoom
    // MSYUV_MSSNR settings for upper ISO, upper Zoom
    // MSYUV_MSSNR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_MSYUV_MSSNR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_msyuvmssnr.enable", 0);

    INTER_LOG_IF(DB_enable_MSYUV_MSSNR,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_MSYUV_MSSNR, \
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

    FOR_MSYUV_MSSNR_ELEMENTS_INTPL(rSmoothMSYUV_MSSNR, \
      rLowerLowerMSYUV_MSSNR, rUpperLowerMSYUV_MSSNR, \
      rLowerUpperMSYUV_MSSNR, rUpperUpperMSYUV_MSSNR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_MSYUV_MSSNR != 0) {
      FOR_MSYUV_MSSNR_ELEMENTS_LOG(rSmoothMSYUV_MSSNR, \
        rLowerLowerMSYUV_MSSNR, rUpperLowerMSYUV_MSSNR, \
        rLowerUpperMSYUV_MSSNR, rUpperUpperMSYUV_MSSNR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_MSYUV_MSSNR)
    }
}

// interpolation core
#ifndef MSYUV_MSSNRS_USE_META_BUFFER
  #define FOR_MSYUV_MSSNRS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_FLT_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_FLT_IDX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_NLM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_NLM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_NLM_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_NLM_ACT_SL, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_IM_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_IM_ACT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_IM_DECT_LV, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX8, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY0, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY4, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY5, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY6, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY7, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_CPY8, 4) \
  DEC_2D_SIGN_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_SCALE_SP8, 4, 32) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_RSV2, 4) \

#else
  #define FOR_MSYUV_MSSNRS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_CTRL, MSYUV_F1_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_CTRL, MSYUV_F1_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_FLT, MSYUV_F1_SNRS_Y_FLT_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_FLT, MSYUV_F1_SNRS_C_FLT_IDX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_Y_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_Y_SM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_Y_SM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_Y_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_C_SM_EDGE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_C_SM_EDGE_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_NLM, MSYUV_F1_SNRS_Y_NLM_EDGE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_NLM, MSYUV_F1_SNRS_Y_NLM_EDGE_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_NLM, MSYUV_F1_SNRS_Y_NLM_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_NLM, MSYUV_F1_SNRS_Y_NLM_ACT_SL, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_IM, MSYUV_F1_SNRS_Y_IM_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_IM, MSYUV_F1_SNRS_Y_IM_ACT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_IM, MSYUV_F1_SNRS_Y_IM_DECT_LV, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_CEN, MSYUV_F1_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_LR, MSYUV_F1_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN1, MSYUV_F1_SNRS_Y_CPX1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN1, MSYUV_F1_SNRS_Y_CPX2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN1, MSYUV_F1_SNRS_Y_CPX3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN1, MSYUV_F1_SNRS_Y_CPX4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN2, MSYUV_F1_SNRS_Y_CPX5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN2, MSYUV_F1_SNRS_Y_CPX6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN2, MSYUV_F1_SNRS_Y_CPX7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN2, MSYUV_F1_SNRS_Y_CPX8, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY0, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY3, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY4, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY5, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN4, MSYUV_F1_SNRS_Y_SCALE_CPY6, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN4, MSYUV_F1_SNRS_Y_SCALE_CPY7, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN4, MSYUV_F1_SNRS_Y_SCALE_CPY8, 4) \
  DEC_2D_SIGN_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN4, MSYUV_F1_SNRS_Y_SCALE_SP8, 4, 32) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SLK, MSYUV_F1_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD1, MSYUV_F1_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD1, MSYUV_F1_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD2, MSYUV_F1_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD2, MSYUV_F1_SNRS_C_REF_Y_EDGE_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD2, MSYUV_F1_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_ML, MSYUV_F1_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_HF_W, MSYUV_F1_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_HF_W, MSYUV_F1_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_BLD, MSYUV_F1_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_BLD, MSYUV_F1_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_CTRL, MSYUV_F2_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_CTRL, MSYUV_F2_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_CEN, MSYUV_F2_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_LR, MSYUV_F2_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_SLK, MSYUV_F2_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD1, MSYUV_F2_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD1, MSYUV_F2_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD2, MSYUV_F2_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD2, MSYUV_F2_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_ML, MSYUV_F2_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_HF_W, MSYUV_F2_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_HF_W, MSYUV_F2_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_BLD, MSYUV_F2_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_BLD, MSYUV_F2_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_CTRL, MSYUV_F3_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_CTRL, MSYUV_F3_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_CEN, MSYUV_F3_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_LR, MSYUV_F3_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_SLK, MSYUV_F3_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD1, MSYUV_F3_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD1, MSYUV_F3_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD2, MSYUV_F3_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD2, MSYUV_F3_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_ML, MSYUV_F3_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_HF_W, MSYUV_F3_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_HF_W, MSYUV_F3_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_BLD, MSYUV_F3_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_BLD, MSYUV_F3_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_CTRL, MSYUV_F4_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_CTRL, MSYUV_F4_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_CEN, MSYUV_F4_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_LR, MSYUV_F4_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_SLK, MSYUV_F4_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD1, MSYUV_F4_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD1, MSYUV_F4_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD2, MSYUV_F4_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD2, MSYUV_F4_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_ML, MSYUV_F4_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_HF_W, MSYUV_F4_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_HF_W, MSYUV_F4_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_BLD, MSYUV_F4_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_BLD, MSYUV_F4_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_CTRL, MSYUV_F5_SNRS_ENY, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_CTRL, MSYUV_F5_SNRS_ENC, 5) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_CEN, MSYUV_F5_SNRS_CEN_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_LR, MSYUV_F5_SNRS_Y_SLOPE_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_SLK, MSYUV_F5_SNRS_SLK_STR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD1, MSYUV_F5_SNRS_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD1, MSYUV_F5_SNRS_C_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD2, MSYUV_F5_SNRS_C_REF_Y_STD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD2, MSYUV_F5_SNRS_STD_ADAPTIVE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_ML, MSYUV_F5_SNRS_Y_L1_RNG_RAT_TH, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_HF_W, MSYUV_F5_SNRS_Y_L0_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_HF_W, MSYUV_F5_SNRS_Y_L1_HF_W, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_BLD, MSYUV_F5_SNRS_Y_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_BLD, MSYUV_F5_SNRS_C_BLD, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNRS_RSV1, MSYUV_F0_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNRS_RSV2, MSYUV_F0_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_RSV1, MSYUV_F1_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_RSV2, MSYUV_F1_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_RSV1, MSYUV_F2_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_RSV2, MSYUV_F2_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_RSV1, MSYUV_F3_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_RSV2, MSYUV_F3_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_RSV1, MSYUV_F4_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_RSV2, MSYUV_F4_SNRS_RSV2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_RSV1, MSYUV_F5_SNRS_RSV1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_RSV2, MSYUV_F5_SNRS_RSV2, 4) \

#endif

// interpolation log
#ifndef MSYUV_MSSNRS_USE_META_BUFFER
  #define FOR_MSYUV_MSSNRS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_FLT_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_FLT_IDX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SM_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SM_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_SM_EDGE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_NLM_EDGE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_NLM_EDGE_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_NLM_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_NLM_ACT_SL) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_IM_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_IM_ACT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_IM_DECT_LV) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_CPX8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY4) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY5) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY6) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY7) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_CPY8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_SCALE_SP8) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_ENY) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_ENC) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_C_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_C_BLD) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNRS_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F0_SNRS_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F1_SNRS_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F2_SNRS_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F3_SNRS_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F4_SNRS_RSV2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_RSV1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, MSYUV_F5_SNRS_RSV2) \

#else
  #define FOR_MSYUV_MSSNRS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_CTRL, MSYUV_F1_SNRS_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_CTRL, MSYUV_F1_SNRS_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_FLT, MSYUV_F1_SNRS_Y_FLT_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_FLT, MSYUV_F1_SNRS_C_FLT_IDX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_Y_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_Y_SM_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_Y_SM_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_Y_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_C_SM_EDGE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SM_EDGE, MSYUV_F1_SNRS_C_SM_EDGE_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_NLM, MSYUV_F1_SNRS_Y_NLM_EDGE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_NLM, MSYUV_F1_SNRS_Y_NLM_EDGE_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_NLM, MSYUV_F1_SNRS_Y_NLM_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_NLM, MSYUV_F1_SNRS_Y_NLM_ACT_SL) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_IM, MSYUV_F1_SNRS_Y_IM_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_IM, MSYUV_F1_SNRS_Y_IM_ACT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_IM, MSYUV_F1_SNRS_Y_IM_DECT_LV) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_CEN, MSYUV_F1_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_LR, MSYUV_F1_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN1, MSYUV_F1_SNRS_Y_CPX1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN1, MSYUV_F1_SNRS_Y_CPX2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN1, MSYUV_F1_SNRS_Y_CPX3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN1, MSYUV_F1_SNRS_Y_CPX4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN2, MSYUV_F1_SNRS_Y_CPX5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN2, MSYUV_F1_SNRS_Y_CPX6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN2, MSYUV_F1_SNRS_Y_CPX7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN2, MSYUV_F1_SNRS_Y_CPX8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY0) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY3) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY4) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN3, MSYUV_F1_SNRS_Y_SCALE_CPY5) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN4, MSYUV_F1_SNRS_Y_SCALE_CPY6) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN4, MSYUV_F1_SNRS_Y_SCALE_CPY7) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN4, MSYUV_F1_SNRS_Y_SCALE_CPY8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_Y_GAIN4, MSYUV_F1_SNRS_Y_SCALE_SP8) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_SLK, MSYUV_F1_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD1, MSYUV_F1_SNRS_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD1, MSYUV_F1_SNRS_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD2, MSYUV_F1_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD2, MSYUV_F1_SNRS_C_REF_Y_EDGE_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_STD2, MSYUV_F1_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_ML, MSYUV_F1_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_HF_W, MSYUV_F1_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_HF_W, MSYUV_F1_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_BLD, MSYUV_F1_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_BLD, MSYUV_F1_SNRS_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_CTRL, MSYUV_F2_SNRS_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_CTRL, MSYUV_F2_SNRS_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_CEN, MSYUV_F2_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_LR, MSYUV_F2_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_SLK, MSYUV_F2_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD1, MSYUV_F2_SNRS_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD1, MSYUV_F2_SNRS_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD2, MSYUV_F2_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_STD2, MSYUV_F2_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_ML, MSYUV_F2_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_HF_W, MSYUV_F2_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_HF_W, MSYUV_F2_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_BLD, MSYUV_F2_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_BLD, MSYUV_F2_SNRS_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_CTRL, MSYUV_F3_SNRS_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_CTRL, MSYUV_F3_SNRS_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_CEN, MSYUV_F3_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_LR, MSYUV_F3_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_SLK, MSYUV_F3_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD1, MSYUV_F3_SNRS_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD1, MSYUV_F3_SNRS_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD2, MSYUV_F3_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_STD2, MSYUV_F3_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_ML, MSYUV_F3_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_HF_W, MSYUV_F3_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_HF_W, MSYUV_F3_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_BLD, MSYUV_F3_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_BLD, MSYUV_F3_SNRS_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_CTRL, MSYUV_F4_SNRS_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_CTRL, MSYUV_F4_SNRS_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_CEN, MSYUV_F4_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_LR, MSYUV_F4_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_SLK, MSYUV_F4_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD1, MSYUV_F4_SNRS_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD1, MSYUV_F4_SNRS_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD2, MSYUV_F4_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_STD2, MSYUV_F4_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_ML, MSYUV_F4_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_HF_W, MSYUV_F4_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_HF_W, MSYUV_F4_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_BLD, MSYUV_F4_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_BLD, MSYUV_F4_SNRS_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_CTRL, MSYUV_F5_SNRS_ENY) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_CTRL, MSYUV_F5_SNRS_ENC) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_CEN, MSYUV_F5_SNRS_CEN_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_LR, MSYUV_F5_SNRS_Y_SLOPE_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_SLK, MSYUV_F5_SNRS_SLK_STR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD1, MSYUV_F5_SNRS_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD1, MSYUV_F5_SNRS_C_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD2, MSYUV_F5_SNRS_C_REF_Y_STD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_STD2, MSYUV_F5_SNRS_STD_ADAPTIVE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_ML, MSYUV_F5_SNRS_Y_L1_RNG_RAT_TH) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_HF_W, MSYUV_F5_SNRS_Y_L0_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_HF_W, MSYUV_F5_SNRS_Y_L1_HF_W) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_BLD, MSYUV_F5_SNRS_Y_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_BLD, MSYUV_F5_SNRS_C_BLD) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNRS_RSV1, MSYUV_F0_SNRS_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F0_SNRS_RSV2, MSYUV_F0_SNRS_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_RSV1, MSYUV_F1_SNRS_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F1_SNRS_RSV2, MSYUV_F1_SNRS_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_RSV1, MSYUV_F2_SNRS_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F2_SNRS_RSV2, MSYUV_F2_SNRS_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_RSV1, MSYUV_F3_SNRS_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F3_SNRS_RSV2, MSYUV_F3_SNRS_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_RSV1, MSYUV_F4_SNRS_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F4_SNRS_RSV2, MSYUV_F4_SNRS_RSV2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_RSV1, MSYUV_F5_SNRS_RSV1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    MSYUV_F5_SNRS_RSV2, MSYUV_F5_SNRS_RSV2) \

#endif

template <class T>
MVOID Smooth_MSYUV_MSSNRS(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmssnrs_Param const& rUpperLowerMSYUV_MSSNRS,
    isp_msyuvmssnrs_Param const& rLowerLowerMSYUV_MSSNRS,
    isp_msyuvmssnrs_Param const& rUpperUpperMSYUV_MSSNRS,
    isp_msyuvmssnrs_Param const& rLowerUpperMSYUV_MSSNRS,
    T& rSmoothMSYUV_MSSNRS) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // MSYUV_MSSNRS settings for upper ISO, lower Zoom
    // MSYUV_MSSNRS settings for lower ISO, lower Zoom
    // MSYUV_MSSNRS settings for upper ISO, upper Zoom
    // MSYUV_MSSNRS settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_MSYUV_MSSNRS =
      mtk::isphal::GET_PROP("vendor.debug.smooth_msyuvmssnrs.enable", 0);

    INTER_LOG_IF(DB_enable_MSYUV_MSSNRS,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_MSYUV_MSSNRS, \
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

    FOR_MSYUV_MSSNRS_ELEMENTS_INTPL(rSmoothMSYUV_MSSNRS, \
      rLowerLowerMSYUV_MSSNRS, rUpperLowerMSYUV_MSSNRS, \
      rLowerUpperMSYUV_MSSNRS, rUpperUpperMSYUV_MSSNRS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_MSYUV_MSSNRS != 0) {
      FOR_MSYUV_MSSNRS_ELEMENTS_LOG(rSmoothMSYUV_MSSNRS, \
        rLowerLowerMSYUV_MSSNRS, rUpperLowerMSYUV_MSSNRS, \
        rLowerUpperMSYUV_MSSNRS, rUpperUpperMSYUV_MSSNRS, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_MSYUV_MSSNRS)
    }
}

#ifndef MSYUV_MSABF_USE_META_BUFFER
template MVOID Smooth_MSYUV_MSABF<isp_msyuvmsabf_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmsabf_Param const& rUpperLowerMSYUV_MSABF,
    isp_msyuvmsabf_Param const& rLowerLowerMSYUV_MSABF,
    isp_msyuvmsabf_Param const& rUpperUpperMSYUV_MSABF,
    isp_msyuvmsabf_Param const& rLowerUpperMSYUV_MSABF,
    isp_msyuvmsabf_Param& rSmoothMSYUV_MSABF);
#else
SMOOTH_MSYUV_MSABF_META_TEMPLATE
#endif

#ifndef MSYUV_MSCNR_USE_META_BUFFER
template MVOID Smooth_MSYUV_MSCNR<isp_msyuvmscnr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmscnr_Param const& rUpperLowerMSYUV_MSCNR,
    isp_msyuvmscnr_Param const& rLowerLowerMSYUV_MSCNR,
    isp_msyuvmscnr_Param const& rUpperUpperMSYUV_MSCNR,
    isp_msyuvmscnr_Param const& rLowerUpperMSYUV_MSCNR,
    isp_msyuvmscnr_Param& rSmoothMSYUV_MSCNR);
#else
SMOOTH_MSYUV_MSCNR_META_TEMPLATE
#endif

#ifndef MSYUV_MSCNT_USE_META_BUFFER
template MVOID Smooth_MSYUV_MSCNT<isp_msyuvmscnt_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmscnt_Param const& rUpperLowerMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rLowerLowerMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rUpperUpperMSYUV_MSCNT,
    isp_msyuvmscnt_Param const& rLowerUpperMSYUV_MSCNT,
    isp_msyuvmscnt_Param& rSmoothMSYUV_MSCNT);
#else
SMOOTH_MSYUV_MSCNT_META_TEMPLATE
#endif

#ifndef MSYUV_MSEE_USE_META_BUFFER
template MVOID Smooth_MSYUV_MSEE<isp_msyuvmsee_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmsee_Param const& rUpperLowerMSYUV_MSEE,
    isp_msyuvmsee_Param const& rLowerLowerMSYUV_MSEE,
    isp_msyuvmsee_Param const& rUpperUpperMSYUV_MSEE,
    isp_msyuvmsee_Param const& rLowerUpperMSYUV_MSEE,
    isp_msyuvmsee_Param& rSmoothMSYUV_MSEE);
#else
SMOOTH_MSYUV_MSEE_META_TEMPLATE
#endif

#ifndef MSYUV_MSSNR_USE_META_BUFFER
template MVOID Smooth_MSYUV_MSSNR<isp_msyuvmssnr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmssnr_Param const& rUpperLowerMSYUV_MSSNR,
    isp_msyuvmssnr_Param const& rLowerLowerMSYUV_MSSNR,
    isp_msyuvmssnr_Param const& rUpperUpperMSYUV_MSSNR,
    isp_msyuvmssnr_Param const& rLowerUpperMSYUV_MSSNR,
    isp_msyuvmssnr_Param& rSmoothMSYUV_MSSNR);
#else
SMOOTH_MSYUV_MSSNR_META_TEMPLATE
#endif

#ifndef MSYUV_MSSNRS_USE_META_BUFFER
template MVOID Smooth_MSYUV_MSSNRS<isp_msyuvmssnrs_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_msyuvmssnrs_Param const& rUpperLowerMSYUV_MSSNRS,
    isp_msyuvmssnrs_Param const& rLowerLowerMSYUV_MSSNRS,
    isp_msyuvmssnrs_Param const& rUpperUpperMSYUV_MSSNRS,
    isp_msyuvmssnrs_Param const& rLowerUpperMSYUV_MSSNRS,
    isp_msyuvmssnrs_Param& rSmoothMSYUV_MSSNRS);
#else
SMOOTH_MSYUV_MSSNRS_META_TEMPLATE
#endif
