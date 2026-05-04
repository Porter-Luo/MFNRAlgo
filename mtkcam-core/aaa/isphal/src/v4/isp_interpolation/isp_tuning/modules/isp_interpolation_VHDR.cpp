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
#ifndef SW_VHDR_USE_META_BUFFER
  #define FOR_SW_VHDR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_VERSION, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_PROD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_EIS_BASE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_FLK, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_CONFIG_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV17, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV18, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV19, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV20, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV21, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV22, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV23, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV24, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV25, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV26, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV27, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV28, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV29, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV30, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, SW_VHDR_RSV31, 0) \

#else
  #define FOR_SW_VHDR_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_CONFIG, SW_VHDR_VERSION, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_CONFIG, SW_VHDR_PROD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SW_VHDR_CONFIG, SW_VHDR_EIS_BASE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_CONFIG, SW_VHDR_FLK, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    SW_VHDR_CONFIG, SW_VHDR_CONFIG_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV0, SW_VHDR_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV1, SW_VHDR_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV2, SW_VHDR_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV3, SW_VHDR_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV4, SW_VHDR_RSV4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV5, SW_VHDR_RSV5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV6, SW_VHDR_RSV6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV7, SW_VHDR_RSV7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV8, SW_VHDR_RSV8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV9, SW_VHDR_RSV9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV10, SW_VHDR_RSV10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV11, SW_VHDR_RSV11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV12, SW_VHDR_RSV12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV13, SW_VHDR_RSV13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV14, SW_VHDR_RSV14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV15, SW_VHDR_RSV15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV16, SW_VHDR_RSV16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV17, SW_VHDR_RSV17, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV18, SW_VHDR_RSV18, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV19, SW_VHDR_RSV19, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV20, SW_VHDR_RSV20, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV21, SW_VHDR_RSV21, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV22, SW_VHDR_RSV22, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV23, SW_VHDR_RSV23, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV24, SW_VHDR_RSV24, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV25, SW_VHDR_RSV25, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV26, SW_VHDR_RSV26, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV27, SW_VHDR_RSV27, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV28, SW_VHDR_RSV28, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV29, SW_VHDR_RSV29, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV30, SW_VHDR_RSV30, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, SW_VHDR_RSV31, SW_VHDR_RSV31, 0) \

#endif

// interpolation log
#ifndef SW_VHDR_USE_META_BUFFER
  #define FOR_SW_VHDR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_VERSION) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_PROD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_EIS_BASE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_FLK) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_CONFIG_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV17) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV18) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV19) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV20) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV21) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV22) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV23) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV24) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV25) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV26) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV27) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV28) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV29) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV30) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, SW_VHDR_RSV31) \

#else
  #define FOR_SW_VHDR_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_CONFIG, SW_VHDR_VERSION) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_CONFIG, SW_VHDR_PROD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_CONFIG, SW_VHDR_EIS_BASE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_CONFIG, SW_VHDR_FLK) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_CONFIG, SW_VHDR_CONFIG_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV0, SW_VHDR_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV1, SW_VHDR_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV2, SW_VHDR_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV3, SW_VHDR_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV4, SW_VHDR_RSV4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV5, SW_VHDR_RSV5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV6, SW_VHDR_RSV6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV7, SW_VHDR_RSV7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV8, SW_VHDR_RSV8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV9, SW_VHDR_RSV9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV10, SW_VHDR_RSV10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV11, SW_VHDR_RSV11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV12, SW_VHDR_RSV12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV13, SW_VHDR_RSV13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV14, SW_VHDR_RSV14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV15, SW_VHDR_RSV15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV16, SW_VHDR_RSV16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV17, SW_VHDR_RSV17) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV18, SW_VHDR_RSV18) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV19, SW_VHDR_RSV19) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV20, SW_VHDR_RSV20) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV21, SW_VHDR_RSV21) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV22, SW_VHDR_RSV22) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV23, SW_VHDR_RSV23) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV24, SW_VHDR_RSV24) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV25, SW_VHDR_RSV25) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV26, SW_VHDR_RSV26) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV27, SW_VHDR_RSV27) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV28, SW_VHDR_RSV28) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV29, SW_VHDR_RSV29) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV30, SW_VHDR_RSV30) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, SW_VHDR_RSV31, SW_VHDR_RSV31) \

#endif

template <class T>
MVOID Smooth_SW_VHDR(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_swvhdr_Param const& rUpperLowerSW_VHDR,
    isp_swvhdr_Param const& rLowerLowerSW_VHDR,
    isp_swvhdr_Param const& rUpperUpperSW_VHDR,
    isp_swvhdr_Param const& rLowerUpperSW_VHDR,
    T& rSmoothSW_VHDR) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // SW_VHDR settings for upper ISO, lower Zoom
    // SW_VHDR settings for lower ISO, lower Zoom
    // SW_VHDR settings for upper ISO, upper Zoom
    // SW_VHDR settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_SW_VHDR =
      mtk::isphal::GET_PROP("vendor.debug.smooth_swvhdr.enable", 0);

    INTER_LOG_IF(DB_enable_SW_VHDR,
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

    FOR_SW_VHDR_ELEMENTS_INTPL(rSmoothSW_VHDR, \
      rLowerLowerSW_VHDR, rUpperLowerSW_VHDR, \
      rLowerUpperSW_VHDR, rUpperUpperSW_VHDR, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_SW_VHDR != 0) {
      FOR_SW_VHDR_ELEMENTS_LOG(rSmoothSW_VHDR, \
        rLowerLowerSW_VHDR, rUpperLowerSW_VHDR, \
        rLowerUpperSW_VHDR, rUpperUpperSW_VHDR, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_SW_VHDR)
    }
}

#ifndef SW_VHDR_USE_META_BUFFER
template MVOID Smooth_SW_VHDR<isp_swvhdr_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_swvhdr_Param const& rUpperLowerSW_VHDR,
    isp_swvhdr_Param const& rLowerLowerSW_VHDR,
    isp_swvhdr_Param const& rUpperUpperSW_VHDR,
    isp_swvhdr_Param const& rLowerUpperSW_VHDR,
    isp_swvhdr_Param& rSmoothSW_VHDR);
#else
SMOOTH_SW_VHDR_META_TEMPLATE
#endif
