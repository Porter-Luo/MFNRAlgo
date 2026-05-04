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
#ifndef FW_RA_USE_META_BUFFER
  #define FOR_FW_RA_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_AElock, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_SupernightRAMode, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_FlashRAMode, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_RASkipNFrames, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_RAfix, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_RAKeepLastFrame, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_LV_RA_en, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_RA_incremental_step, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_RASmoothKernel, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_init_mode, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_rto, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved15, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved16, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved17, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved18, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved19, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved20, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved21, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved22, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved23, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved24, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved25, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved26, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved27, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved28, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved29, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved30, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved31, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved32, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved33, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved34, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved35, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved36, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved37, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved38, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved39, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved40, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved41, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved42, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved43, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved44, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved45, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved46, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved47, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved48, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved49, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved50, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved51, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved52, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved53, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved54, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved55, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved56, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved57, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_RA_reserved58, 1) \

#else
  #define FOR_FW_RA_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_RA_AElock, FW_RA_AElock, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_SupernightRAMode, FW_RA_SupernightRAMode, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_FlashRAMode, FW_RA_FlashRAMode, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_RASkipNFrames, FW_RA_RASkipNFrames, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_RA_RAfix, FW_RA_RAfix, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_RAKeepLastFrame, FW_RA_RAKeepLastFrame, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_RA_LV_RA_en, FW_RA_LV_RA_en, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_RA_incremental_step, FW_RA_RA_incremental_step, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_RASmoothKernel, FW_RA_RASmoothKernel, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_init_mode, FW_RA_init_mode, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_RA_rto, FW_RA_rto, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved0, FW_RA_reserved0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved1, FW_RA_reserved1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved2, FW_RA_reserved2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved3, FW_RA_reserved3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved4, FW_RA_reserved4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved5, FW_RA_reserved5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved6, FW_RA_reserved6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved7, FW_RA_reserved7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved8, FW_RA_reserved8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved9, FW_RA_reserved9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved10, FW_RA_reserved10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved11, FW_RA_reserved11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved12, FW_RA_reserved12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved13, FW_RA_reserved13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved14, FW_RA_reserved14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved15, FW_RA_reserved15, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved16, FW_RA_reserved16, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved17, FW_RA_reserved17, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved18, FW_RA_reserved18, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved19, FW_RA_reserved19, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved20, FW_RA_reserved20, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved21, FW_RA_reserved21, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved22, FW_RA_reserved22, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved23, FW_RA_reserved23, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved24, FW_RA_reserved24, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved25, FW_RA_reserved25, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved26, FW_RA_reserved26, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved27, FW_RA_reserved27, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved28, FW_RA_reserved28, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved29, FW_RA_reserved29, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved30, FW_RA_reserved30, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved31, FW_RA_reserved31, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved32, FW_RA_reserved32, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved33, FW_RA_reserved33, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved34, FW_RA_reserved34, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved35, FW_RA_reserved35, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved36, FW_RA_reserved36, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved37, FW_RA_reserved37, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved38, FW_RA_reserved38, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved39, FW_RA_reserved39, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved40, FW_RA_reserved40, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved41, FW_RA_reserved41, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved42, FW_RA_reserved42, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved43, FW_RA_reserved43, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved44, FW_RA_reserved44, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved45, FW_RA_reserved45, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved46, FW_RA_reserved46, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved47, FW_RA_reserved47, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved48, FW_RA_reserved48, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved49, FW_RA_reserved49, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved50, FW_RA_reserved50, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved51, FW_RA_reserved51, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved52, FW_RA_reserved52, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved53, FW_RA_reserved53, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved54, FW_RA_reserved54, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved55, FW_RA_reserved55, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved56, FW_RA_reserved56, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved57, FW_RA_reserved57, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_RA_reserved58, FW_RA_reserved58, 1) \

#endif

// interpolation log
#ifndef FW_RA_USE_META_BUFFER
  #define FOR_FW_RA_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_AElock) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_SupernightRAMode) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_FlashRAMode) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_RASkipNFrames) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_RAfix) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_RAKeepLastFrame) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_LV_RA_en) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_RA_incremental_step) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_RASmoothKernel) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_init_mode) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_rto) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved15) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved16) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved17) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved18) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved19) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved20) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved21) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved22) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved23) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved24) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved25) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved26) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved27) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved28) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved29) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved30) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved31) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved32) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved33) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved34) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved35) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved36) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved37) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved38) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved39) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved40) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved41) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved42) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved43) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved44) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved45) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved46) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved47) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved48) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved49) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved50) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved51) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved52) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved53) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved54) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved55) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved56) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved57) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_RA_reserved58) \

#else
  #define FOR_FW_RA_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_AElock, FW_RA_AElock) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_RA_SupernightRAMode, FW_RA_SupernightRAMode) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_RA_FlashRAMode, FW_RA_FlashRAMode) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_RA_RASkipNFrames, FW_RA_RASkipNFrames) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_RAfix, FW_RA_RAfix) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_RA_RAKeepLastFrame, FW_RA_RAKeepLastFrame) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_LV_RA_en, FW_RA_LV_RA_en) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_RA_RA_incremental_step, FW_RA_RA_incremental_step) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_RA_RASmoothKernel, FW_RA_RASmoothKernel) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_init_mode, FW_RA_init_mode) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_rto, FW_RA_rto) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved0, FW_RA_reserved0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved1, FW_RA_reserved1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved2, FW_RA_reserved2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved3, FW_RA_reserved3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved4, FW_RA_reserved4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved5, FW_RA_reserved5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved6, FW_RA_reserved6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved7, FW_RA_reserved7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved8, FW_RA_reserved8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved9, FW_RA_reserved9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved10, FW_RA_reserved10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved11, FW_RA_reserved11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved12, FW_RA_reserved12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved13, FW_RA_reserved13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved14, FW_RA_reserved14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved15, FW_RA_reserved15) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved16, FW_RA_reserved16) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved17, FW_RA_reserved17) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved18, FW_RA_reserved18) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved19, FW_RA_reserved19) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved20, FW_RA_reserved20) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved21, FW_RA_reserved21) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved22, FW_RA_reserved22) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved23, FW_RA_reserved23) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved24, FW_RA_reserved24) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved25, FW_RA_reserved25) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved26, FW_RA_reserved26) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved27, FW_RA_reserved27) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved28, FW_RA_reserved28) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved29, FW_RA_reserved29) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved30, FW_RA_reserved30) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved31, FW_RA_reserved31) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved32, FW_RA_reserved32) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved33, FW_RA_reserved33) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved34, FW_RA_reserved34) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved35, FW_RA_reserved35) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved36, FW_RA_reserved36) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved37, FW_RA_reserved37) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved38, FW_RA_reserved38) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved39, FW_RA_reserved39) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved40, FW_RA_reserved40) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved41, FW_RA_reserved41) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved42, FW_RA_reserved42) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved43, FW_RA_reserved43) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved44, FW_RA_reserved44) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved45, FW_RA_reserved45) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved46, FW_RA_reserved46) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved47, FW_RA_reserved47) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved48, FW_RA_reserved48) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved49, FW_RA_reserved49) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved50, FW_RA_reserved50) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved51, FW_RA_reserved51) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved52, FW_RA_reserved52) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved53, FW_RA_reserved53) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved54, FW_RA_reserved54) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved55, FW_RA_reserved55) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved56, FW_RA_reserved56) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved57, FW_RA_reserved57) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_RA_reserved58, FW_RA_reserved58) \

#endif

template <class T>
MVOID Smooth_FW_RA(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwra_Param const& rUpperLowerFW_RA,
    isp_fwra_Param const& rLowerLowerFW_RA,
    isp_fwra_Param const& rUpperUpperFW_RA,
    isp_fwra_Param const& rLowerUpperFW_RA,
    T& rSmoothFW_RA) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_RA settings for upper ISO, lower Zoom
    // FW_RA settings for lower ISO, lower Zoom
    // FW_RA settings for upper ISO, upper Zoom
    // FW_RA settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_RA =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwra.enable", 0);

    INTER_LOG_IF(DB_enable_FW_RA,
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

    FOR_FW_RA_ELEMENTS_INTPL(rSmoothFW_RA, \
      rLowerLowerFW_RA, rUpperLowerFW_RA, \
      rLowerUpperFW_RA, rUpperUpperFW_RA, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_RA != 0) {
      FOR_FW_RA_ELEMENTS_LOG(rSmoothFW_RA, \
        rLowerLowerFW_RA, rUpperLowerFW_RA, \
        rLowerUpperFW_RA, rUpperUpperFW_RA, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_RA)
    }
}

template <class T>
MVOID Smooth_FW_RA_LV(
    MINT32 i4RealLV,
    MUINT32 u4RealZoom,
    MINT32 i4UpperLV,
    MINT32 i4LowerLV,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwra_Param const& rUpperLowerFW_RA,
    isp_fwra_Param const& rLowerLowerFW_RA,
    isp_fwra_Param const& rUpperUpperFW_RA,
    isp_fwra_Param const& rLowerUpperFW_RA,
    T& rSmoothFW_RA) {
    // Real LV
    // Real Zoom
    // Upper LV
    // Lower LV
    // Upper Zoom
    // Lower Zoom
    // FW_RA settings for upper LV, lower Zoom
    // FW_RA settings for lower LV, lower Zoom
    // FW_RA settings for upper LV, upper Zoom
    // FW_RA settings for lower LV, upper Zoom
    // Output
    uint32_t DB_enable_FW_RA =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwra.enable", 0);

    INTER_LOG_IF(DB_enable_FW_RA,
        "[%s()] i4RealLV: %d, i4UpperLV = %d, i4LowerLV = %d\n", \
        __FUNCTION__, \
        i4RealLV, \
        i4UpperLV, \
        i4LowerLV);

    // interpolation initial
    double RATIO_ISO_lo = 0.0;
    double RATIO_ISO_up = 0.0;
    double RATIO_Zoom_lo = 1.0;
    double RATIO_Zoom_up = 0.0;

    // protection for out-of-bound
    if (i4RealLV <= i4LowerLV) {
        RATIO_ISO_lo = 1.0;
    } else if (i4RealLV >= i4UpperLV) {
        RATIO_ISO_lo = 0.0;
    } else {
        RATIO_ISO_lo = static_cast<double>(i4UpperLV - i4RealLV) /
          static_cast<double>(i4UpperLV - i4LowerLV);
    }

    RATIO_ISO_up = 1.0 - RATIO_ISO_lo;

    FOR_FW_RA_ELEMENTS_INTPL(rSmoothFW_RA, \
      rLowerLowerFW_RA, rUpperLowerFW_RA, \
      rLowerUpperFW_RA, rUpperUpperFW_RA, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_RA != 0) {
      FOR_FW_RA_ELEMENTS_LOG(rSmoothFW_RA, \
        rLowerLowerFW_RA, rUpperLowerFW_RA, \
        rLowerUpperFW_RA, rUpperUpperFW_RA, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_RA)
    }
}

// interpolation core
#ifndef LSC_USE_META_BUFFER
  #define FOR_LSC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_DITHER_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_DITHER_STR, 2) \

#else
  #define FOR_LSC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_DITHER, LSC_DITHER_EN, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_DITHER, LSC_DITHER_STR, 2) \

#endif

// interpolation log
#ifndef LSC_USE_META_BUFFER
  #define FOR_LSC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_DITHER_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_DITHER_STR) \

#else
  #define FOR_LSC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_DITHER, LSC_DITHER_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_DITHER, LSC_DITHER_STR) \

#endif

template <class T>
MVOID Smooth_LSC(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lsc_Param const& rUpperLowerLSC,
    isp_lsc_Param const& rLowerLowerLSC,
    isp_lsc_Param const& rUpperUpperLSC,
    isp_lsc_Param const& rLowerUpperLSC,
    T& rSmoothLSC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // LSC settings for upper ISO, lower Zoom
    // LSC settings for lower ISO, lower Zoom
    // LSC settings for upper ISO, upper Zoom
    // LSC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_LSC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_lsc.enable", 0);

    INTER_LOG_IF(DB_enable_LSC,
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

    FOR_LSC_ELEMENTS_INTPL(rSmoothLSC, \
      rLowerLowerLSC, rUpperLowerLSC, \
      rLowerUpperLSC, rUpperUpperLSC, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_LSC != 0) {
      FOR_LSC_ELEMENTS_LOG(rSmoothLSC, \
        rLowerLowerLSC, rUpperLowerLSC, \
        rLowerUpperLSC, rUpperUpperLSC, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_LSC)
    }
}

// interpolation core
#ifndef LSC_CONFIG_USE_META_BUFFER
  #define FOR_LSC_CONFIG_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_Version, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_SensorId, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_GridXNum, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_GridYNum, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_Width, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_Height, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_Dac_interval, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_DacSlop, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_DacStep, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_DacCenX, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_DacCenY, 1) \

#else
  #define FOR_LSC_CONFIG_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_Version, LSC_Version, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_SensorId, LSC_SensorId, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_GridXNum, LSC_GridXNum, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_GridYNum, LSC_GridYNum, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_Width, LSC_Width, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_Height, LSC_Height, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_Dac_interval, LSC_Dac_interval, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_DacSlop, LSC_DacSlop, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_DacStep, LSC_DacStep, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_DacCenX, LSC_DacCenX, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_DacCenY, LSC_DacCenY, 1) \

#endif

// interpolation log
#ifndef LSC_CONFIG_USE_META_BUFFER
  #define FOR_LSC_CONFIG_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_Version) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_SensorId) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_GridXNum) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_GridYNum) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_Width) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_Height) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_Dac_interval) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_DacSlop) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_DacStep) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_DacCenX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_DacCenY) \

#else
  #define FOR_LSC_CONFIG_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_Version, LSC_Version) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_SensorId, LSC_SensorId) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_GridXNum, LSC_GridXNum) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_GridYNum, LSC_GridYNum) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_Width, LSC_Width) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_Height, LSC_Height) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_Dac_interval, LSC_Dac_interval) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_DacSlop, LSC_DacSlop) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_DacStep, LSC_DacStep) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_DacCenX, LSC_DacCenX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_DacCenY, LSC_DacCenY) \

#endif

template <class T>
MVOID Smooth_LSC_CONFIG(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lscconfig_Param const& rUpperLowerLSC_CONFIG,
    isp_lscconfig_Param const& rLowerLowerLSC_CONFIG,
    isp_lscconfig_Param const& rUpperUpperLSC_CONFIG,
    isp_lscconfig_Param const& rLowerUpperLSC_CONFIG,
    T& rSmoothLSC_CONFIG) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // LSC_CONFIG settings for upper ISO, lower Zoom
    // LSC_CONFIG settings for lower ISO, lower Zoom
    // LSC_CONFIG settings for upper ISO, upper Zoom
    // LSC_CONFIG settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_LSC_CONFIG =
      mtk::isphal::GET_PROP("vendor.debug.smooth_lscconfig.enable", 0);

    INTER_LOG_IF(DB_enable_LSC_CONFIG,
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

    FOR_LSC_CONFIG_ELEMENTS_INTPL(rSmoothLSC_CONFIG, \
      rLowerLowerLSC_CONFIG, rUpperLowerLSC_CONFIG, \
      rLowerUpperLSC_CONFIG, rUpperUpperLSC_CONFIG, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_LSC_CONFIG != 0) {
      FOR_LSC_CONFIG_ELEMENTS_LOG(rSmoothLSC_CONFIG, \
        rLowerLowerLSC_CONFIG, rUpperLowerLSC_CONFIG, \
        rLowerUpperLSC_CONFIG, rUpperUpperLSC_CONFIG, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_LSC_CONFIG)
    }
}

// interpolation core
#ifndef LSC_OTP_CONFIG_USE_META_BUFFER
  #define FOR_LSC_OTP_CONFIG_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_PixId, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_SlimLscType, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_Width, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_Height, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_OffsetX, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_OffsetY, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_TblSize, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_IspLSCReg0, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_IspLSCReg1, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_IspLSCReg2, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_IspLSCReg3, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, OTP_IspLSCReg4, 1) \

#else
  #define FOR_LSC_OTP_CONFIG_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_PixId, OTP_PixId, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    OTP_SlimLscType, OTP_SlimLscType, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_Width, OTP_Width, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_Height, OTP_Height, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_OffsetX, OTP_OffsetX, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_OffsetY, OTP_OffsetY, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_TblSize, OTP_TblSize, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_IspLSCReg0, OTP_IspLSCReg0, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_IspLSCReg1, OTP_IspLSCReg1, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_IspLSCReg2, OTP_IspLSCReg2, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_IspLSCReg3, OTP_IspLSCReg3, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, OTP_IspLSCReg4, OTP_IspLSCReg4, 1) \

#endif

// interpolation log
#ifndef LSC_OTP_CONFIG_USE_META_BUFFER
  #define FOR_LSC_OTP_CONFIG_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_PixId) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_SlimLscType) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_Width) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_Height) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_OffsetX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_OffsetY) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_TblSize) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_IspLSCReg0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_IspLSCReg1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_IspLSCReg2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_IspLSCReg3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, OTP_IspLSCReg4) \

#else
  #define FOR_LSC_OTP_CONFIG_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_PixId, OTP_PixId) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_SlimLscType, OTP_SlimLscType) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_Width, OTP_Width) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_Height, OTP_Height) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_OffsetX, OTP_OffsetX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_OffsetY, OTP_OffsetY) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_TblSize, OTP_TblSize) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_IspLSCReg0, OTP_IspLSCReg0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_IspLSCReg1, OTP_IspLSCReg1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_IspLSCReg2, OTP_IspLSCReg2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_IspLSCReg3, OTP_IspLSCReg3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, OTP_IspLSCReg4, OTP_IspLSCReg4) \

#endif

template <class T>
MVOID Smooth_LSC_OTP_CONFIG(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lscotpconfig_Param const& rUpperLowerLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rLowerLowerLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rUpperUpperLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rLowerUpperLSC_OTP_CONFIG,
    T& rSmoothLSC_OTP_CONFIG) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // LSC_OTP_CONFIG settings for upper ISO, lower Zoom
    // LSC_OTP_CONFIG settings for lower ISO, lower Zoom
    // LSC_OTP_CONFIG settings for upper ISO, upper Zoom
    // LSC_OTP_CONFIG settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_LSC_OTP_CONFIG =
      mtk::isphal::GET_PROP("vendor.debug.smooth_lscotpconfig.enable", 0);

    INTER_LOG_IF(DB_enable_LSC_OTP_CONFIG,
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

    FOR_LSC_OTP_CONFIG_ELEMENTS_INTPL(rSmoothLSC_OTP_CONFIG, \
      rLowerLowerLSC_OTP_CONFIG, rUpperLowerLSC_OTP_CONFIG, \
      rLowerUpperLSC_OTP_CONFIG, rUpperUpperLSC_OTP_CONFIG, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_LSC_OTP_CONFIG != 0) {
      FOR_LSC_OTP_CONFIG_ELEMENTS_LOG(rSmoothLSC_OTP_CONFIG, \
        rLowerLowerLSC_OTP_CONFIG, rUpperLowerLSC_OTP_CONFIG, \
        rLowerUpperLSC_OTP_CONFIG, rUpperUpperLSC_OTP_CONFIG, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_LSC_OTP_CONFIG)
    }
}

// interpolation core
#ifndef LSC_ZOOM_USE_META_BUFFER
  #define FOR_LSC_ZOOM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_GMAP_WD, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_GMAP_HT, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_CTRL_GN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_FCTR_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_FDAC_MIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_FDAC_MAX, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_FDAC_POS, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_ZDAC_MIN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_ZDAC_MAX, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_ZDAC_POS, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_PRV_0, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_PRV_1, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_PRV_2, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_PRV_3, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, LSC_ZOOM_PRV_4, 1) \

#else
  #define FOR_LSC_ZOOM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_GMAP_WD, LSC_ZOOM_GMAP_WD, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_GMAP_HT, LSC_ZOOM_GMAP_HT, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_CTRL_GN, LSC_ZOOM_CTRL_GN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_FCTR_EN, LSC_ZOOM_FCTR_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_FDAC_MIN, LSC_ZOOM_FDAC_MIN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_FDAC_MAX, LSC_ZOOM_FDAC_MAX, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_FDAC_POS, LSC_ZOOM_FDAC_POS, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_ZDAC_MIN, LSC_ZOOM_ZDAC_MIN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_ZDAC_MAX, LSC_ZOOM_ZDAC_MAX, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    LSC_ZOOM_ZDAC_POS, LSC_ZOOM_ZDAC_POS, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_ZOOM_PRV_0, LSC_ZOOM_PRV_0, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_ZOOM_PRV_1, LSC_ZOOM_PRV_1, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_ZOOM_PRV_2, LSC_ZOOM_PRV_2, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_ZOOM_PRV_3, LSC_ZOOM_PRV_3, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, LSC_ZOOM_PRV_4, LSC_ZOOM_PRV_4, 1) \

#endif

// interpolation log
#ifndef LSC_ZOOM_USE_META_BUFFER
  #define FOR_LSC_ZOOM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_GMAP_WD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_GMAP_HT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_CTRL_GN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_FCTR_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_FDAC_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_FDAC_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_FDAC_POS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_ZDAC_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_ZDAC_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_ZDAC_POS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_PRV_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_PRV_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_PRV_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_PRV_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, LSC_ZOOM_PRV_4) \

#else
  #define FOR_LSC_ZOOM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_GMAP_WD, LSC_ZOOM_GMAP_WD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_GMAP_HT, LSC_ZOOM_GMAP_HT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_CTRL_GN, LSC_ZOOM_CTRL_GN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_FCTR_EN, LSC_ZOOM_FCTR_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    LSC_ZOOM_FDAC_MIN, LSC_ZOOM_FDAC_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    LSC_ZOOM_FDAC_MAX, LSC_ZOOM_FDAC_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    LSC_ZOOM_FDAC_POS, LSC_ZOOM_FDAC_POS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    LSC_ZOOM_ZDAC_MIN, LSC_ZOOM_ZDAC_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    LSC_ZOOM_ZDAC_MAX, LSC_ZOOM_ZDAC_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    LSC_ZOOM_ZDAC_POS, LSC_ZOOM_ZDAC_POS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_PRV_0, LSC_ZOOM_PRV_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_PRV_1, LSC_ZOOM_PRV_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_PRV_2, LSC_ZOOM_PRV_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_PRV_3, LSC_ZOOM_PRV_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, LSC_ZOOM_PRV_4, LSC_ZOOM_PRV_4) \

#endif

template <class T>
MVOID Smooth_LSC_ZOOM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lsczoom_Param const& rUpperLowerLSC_ZOOM,
    isp_lsczoom_Param const& rLowerLowerLSC_ZOOM,
    isp_lsczoom_Param const& rUpperUpperLSC_ZOOM,
    isp_lsczoom_Param const& rLowerUpperLSC_ZOOM,
    T& rSmoothLSC_ZOOM) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // LSC_ZOOM settings for upper ISO, lower Zoom
    // LSC_ZOOM settings for lower ISO, lower Zoom
    // LSC_ZOOM settings for upper ISO, upper Zoom
    // LSC_ZOOM settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_LSC_ZOOM =
      mtk::isphal::GET_PROP("vendor.debug.smooth_lsczoom.enable", 0);

    INTER_LOG_IF(DB_enable_LSC_ZOOM,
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

    FOR_LSC_ZOOM_ELEMENTS_INTPL(rSmoothLSC_ZOOM, \
      rLowerLowerLSC_ZOOM, rUpperLowerLSC_ZOOM, \
      rLowerUpperLSC_ZOOM, rUpperUpperLSC_ZOOM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_LSC_ZOOM != 0) {
      FOR_LSC_ZOOM_ELEMENTS_LOG(rSmoothLSC_ZOOM, \
        rLowerLowerLSC_ZOOM, rUpperLowerLSC_ZOOM, \
        rLowerUpperLSC_ZOOM, rUpperUpperLSC_ZOOM, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_LSC_ZOOM)
    }
}

#ifndef FW_RA_USE_META_BUFFER
template MVOID Smooth_FW_RA_LV<isp_fwra_Param>(
    MINT32 i4RealLV,
    MUINT32 u4RealZoom,
    MINT32 i4UpperLV,
    MINT32 i4LowerLV,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwra_Param const& rUpperLowerFW_RA,
    isp_fwra_Param const& rLowerLowerFW_RA,
    isp_fwra_Param const& rUpperUpperFW_RA,
    isp_fwra_Param const& rLowerUpperFW_RA,
    isp_fwra_Param& rSmoothFW_RA);

template MVOID Smooth_FW_RA<isp_fwra_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwra_Param const& rUpperLowerFW_RA,
    isp_fwra_Param const& rLowerLowerFW_RA,
    isp_fwra_Param const& rUpperUpperFW_RA,
    isp_fwra_Param const& rLowerUpperFW_RA,
    isp_fwra_Param& rSmoothFW_RA);
#else
SMOOTH_FW_RA_META_TEMPLATE
#endif

#ifndef LSC_USE_META_BUFFER
template MVOID Smooth_LSC<isp_lsc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lsc_Param const& rUpperLowerLSC,
    isp_lsc_Param const& rLowerLowerLSC,
    isp_lsc_Param const& rUpperUpperLSC,
    isp_lsc_Param const& rLowerUpperLSC,
    isp_lsc_Param& rSmoothLSC);
#else
SMOOTH_LSC_META_TEMPLATE
#endif

#ifndef LSC_CONFIG_USE_META_BUFFER
template MVOID Smooth_LSC_CONFIG<isp_lscconfig_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lscconfig_Param const& rUpperLowerLSC_CONFIG,
    isp_lscconfig_Param const& rLowerLowerLSC_CONFIG,
    isp_lscconfig_Param const& rUpperUpperLSC_CONFIG,
    isp_lscconfig_Param const& rLowerUpperLSC_CONFIG,
    isp_lscconfig_Param& rSmoothLSC_CONFIG);
#else
SMOOTH_LSC_CONFIG_META_TEMPLATE
#endif

#ifndef LSC_OTP_CONFIG_USE_META_BUFFER
template MVOID Smooth_LSC_OTP_CONFIG<isp_lscotpconfig_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lscotpconfig_Param const& rUpperLowerLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rLowerLowerLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rUpperUpperLSC_OTP_CONFIG,
    isp_lscotpconfig_Param const& rLowerUpperLSC_OTP_CONFIG,
    isp_lscotpconfig_Param& rSmoothLSC_OTP_CONFIG);
#else
SMOOTH_LSC_OTP_CONFIG_META_TEMPLATE
#endif

#ifndef LSC_ZOOM_USE_META_BUFFER
template MVOID Smooth_LSC_ZOOM<isp_lsczoom_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_lsczoom_Param const& rUpperLowerLSC_ZOOM,
    isp_lsczoom_Param const& rLowerLowerLSC_ZOOM,
    isp_lsczoom_Param const& rUpperUpperLSC_ZOOM,
    isp_lsczoom_Param const& rLowerUpperLSC_ZOOM,
    isp_lsczoom_Param& rSmoothLSC_ZOOM);
#else
SMOOTH_LSC_ZOOM_META_TEMPLATE
#endif
