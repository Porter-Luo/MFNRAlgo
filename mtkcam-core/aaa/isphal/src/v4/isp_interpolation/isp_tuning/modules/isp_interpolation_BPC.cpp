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
#ifndef BPC_BPC_USE_META_BUFFER
  #define FOR_BPC_BPC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_STATIC_BP_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_LUT_BIT_EXTEND_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_BIT_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_FINETUNE_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_OS_TH_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_OS_TH_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_Y4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_Y5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_Y6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_Y7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_XA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_XB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_XC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_XD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_XE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_XF, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_SLC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_SLD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_SLE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_SLF, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_XA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_XB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_XC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_XD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_XE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_XF, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_SLC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_SLD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_SLE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DK_TH_SLF, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_Y, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_Y4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_Y5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_Y6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_Y7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_XA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_XB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_XC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_XD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_XE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_XF, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_SLC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_SLD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_SLE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_C_TH_SLF, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_AVG_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_TH_MUL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_NO_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_CT_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_EXC, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_CS_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_RNG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_CS_RNG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DET_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_CRC_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DIR_TH2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DIR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_DIR_MAX, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_RANK_IDXG, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_RANK_IDXR, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_RANK_IDXB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_BLD_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_BLD_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_BLD_SP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_BLD1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_BLD0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_SEMI_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_LL_LSP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_LL_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_OC_IGNORE_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_MEAN_EXCL_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_BPC_LBL_EXCL_MODE, 1) \

#else
  #define FOR_BPC_BPC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_FUNC_CON, BPC_BPC_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_FUNC_CON, BPC_CT_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_FUNC_CON, BPC_PDC_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_FUNC_CON, BPC_BPC_STATIC_BP_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_FUNC_CON, BPC_BPC_LUT_BIT_EXTEND_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_FUNC_CON, BPC_BPC_BIT_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_FUNC_CON, BPC_BPC_TH_FINETUNE_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_OS_TH_0, BPC_BPC_OS_TH_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_OS_TH_1, BPC_BPC_OS_TH_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_1, BPC_BPC_TH_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_1, BPC_BPC_TH_Y, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_2, BPC_BPC_TH_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_2, BPC_BPC_TH_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_3, BPC_BPC_TH_Y3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_3, BPC_BPC_TH_Y4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_4, BPC_BPC_TH_Y5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_5, BPC_BPC_TH_Y6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_6, BPC_BPC_TH_Y7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_7, BPC_BPC_TH_XA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_7, BPC_BPC_TH_XB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_8, BPC_BPC_TH_XC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_8, BPC_BPC_TH_XD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_9, BPC_BPC_TH_XE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_IN_TH_10, BPC_BPC_TH_XF, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_11, BPC_BPC_TH_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_11, BPC_BPC_TH_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_11, BPC_BPC_TH_SLC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_11, BPC_BPC_TH_SLD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_11, BPC_BPC_TH_SLE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_11, BPC_BPC_TH_SLF, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_12, BPC_BPC_DK_TH_XA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_12, BPC_BPC_DK_TH_XB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_13, BPC_BPC_DK_TH_XC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_13, BPC_BPC_DK_TH_XD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_14, BPC_BPC_DK_TH_XE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_15, BPC_BPC_DK_TH_XF, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLF, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_1, BPC_BPC_C_TH_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_1, BPC_BPC_C_TH_Y, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_2, BPC_BPC_C_TH_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_2, BPC_BPC_C_TH_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_3, BPC_BPC_C_TH_Y3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_3, BPC_BPC_C_TH_Y4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_4, BPC_BPC_C_TH_Y5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_5, BPC_BPC_C_TH_Y6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_6, BPC_BPC_C_TH_Y7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_7, BPC_BPC_C_TH_XA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_7, BPC_BPC_C_TH_XB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_8, BPC_BPC_C_TH_XC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_8, BPC_BPC_C_TH_XD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_C_TH_9, BPC_BPC_C_TH_XE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_10, BPC_BPC_C_TH_XF, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLF, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_AVG_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_TH_MUL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_NO_LV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_CT_LV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_EXC, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_CS_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_RNG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_CS_RNG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_DET_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_COR, BPC_BPC_CRC_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_COR, BPC_BPC_DIR_TH2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_COR, BPC_BPC_DIR_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_COR, BPC_BPC_DIR_MAX, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_RANK, BPC_BPC_RANK_IDXG, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_RANK, BPC_BPC_RANK_IDXR, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_RANK, BPC_BPC_RANK_IDXB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_BLD_1, BPC_BPC_BLD_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_BLD_1, BPC_BPC_BLD_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_BLD_1, BPC_BPC_BLD_SP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_BLD_2, BPC_BPC_BLD1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_BLD_2, BPC_BPC_BLD0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_BLD_2, BPC_BPC_SEMI_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_LL, BPC_BPC_LL_LSP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_BPC_LL, BPC_BPC_LL_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_BPC_OC_IGNORE_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_BPC_MEAN_EXCL_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_BPC_LBL_EXCL_MODE, 1) \

#endif

// interpolation log
#ifndef BPC_BPC_USE_META_BUFFER
  #define FOR_BPC_BPC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_STATIC_BP_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_LUT_BIT_EXTEND_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_BIT_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_FINETUNE_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_OS_TH_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_OS_TH_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_Y) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_Y4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_Y5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_Y6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_Y7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_XA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_XB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_XC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_XD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_XE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_XF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_SLC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_SLD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_SLE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_SLF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_XA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_XB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_XC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_XD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_XE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_XF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_SLC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_SLD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_SLE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DK_TH_SLF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_Y) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_Y4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_Y5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_Y6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_Y7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_XA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_XB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_XC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_XD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_XE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_XF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_SLC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_SLD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_SLE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_C_TH_SLF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_AVG_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_TH_MUL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_NO_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_CT_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_EXC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_CS_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_RNG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_CS_RNG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DET_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_CRC_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DIR_TH2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DIR_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_DIR_MAX) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_RANK_IDXG) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_RANK_IDXR) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_RANK_IDXB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_BLD_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_BLD_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_BLD_SP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_BLD1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_BLD0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_SEMI_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_LL_LSP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_LL_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_OC_IGNORE_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_MEAN_EXCL_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_BPC_LBL_EXCL_MODE) \

#else
  #define FOR_BPC_BPC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_FUNC_CON, BPC_BPC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_FUNC_CON, BPC_CT_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_FUNC_CON, BPC_PDC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_FUNC_CON, BPC_BPC_STATIC_BP_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_FUNC_CON, BPC_BPC_LUT_BIT_EXTEND_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_FUNC_CON, BPC_BPC_BIT_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_FUNC_CON, BPC_BPC_TH_FINETUNE_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_OS_TH_0, BPC_BPC_OS_TH_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_OS_TH_1, BPC_BPC_OS_TH_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_1, BPC_BPC_TH_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_1, BPC_BPC_TH_Y) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_2, BPC_BPC_TH_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_2, BPC_BPC_TH_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_3, BPC_BPC_TH_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_3, BPC_BPC_TH_Y4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_4, BPC_BPC_TH_Y5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_5, BPC_BPC_TH_Y6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_6, BPC_BPC_TH_Y7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_7, BPC_BPC_TH_XA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_7, BPC_BPC_TH_XB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_8, BPC_BPC_TH_XC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_8, BPC_BPC_TH_XD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_9, BPC_BPC_TH_XE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_10, BPC_BPC_TH_XF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_11, BPC_BPC_TH_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_11, BPC_BPC_TH_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_11, BPC_BPC_TH_SLC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_11, BPC_BPC_TH_SLD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_11, BPC_BPC_TH_SLE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_11, BPC_BPC_TH_SLF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_12, BPC_BPC_DK_TH_XA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_12, BPC_BPC_DK_TH_XB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_13, BPC_BPC_DK_TH_XC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_13, BPC_BPC_DK_TH_XD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_14, BPC_BPC_DK_TH_XE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_IN_TH_15, BPC_BPC_DK_TH_XF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_IN_TH_16, BPC_BPC_DK_TH_SLF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_1, BPC_BPC_C_TH_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_1, BPC_BPC_C_TH_Y) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_2, BPC_BPC_C_TH_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_2, BPC_BPC_C_TH_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_3, BPC_BPC_C_TH_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_3, BPC_BPC_C_TH_Y4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_4, BPC_BPC_C_TH_Y5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_5, BPC_BPC_C_TH_Y6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_6, BPC_BPC_C_TH_Y7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_7, BPC_BPC_C_TH_XA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_7, BPC_BPC_C_TH_XB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_8, BPC_BPC_C_TH_XC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_8, BPC_BPC_C_TH_XD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_9, BPC_BPC_C_TH_XE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_10, BPC_BPC_C_TH_XF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_C_TH_11, BPC_BPC_C_TH_SLF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_AVG_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_TH_MUL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_NO_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_CT_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_EXC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_CS_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_RNG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_CS_RNG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_DET, BPC_BPC_DET_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_COR, BPC_BPC_CRC_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_COR, BPC_BPC_DIR_TH2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_COR, BPC_BPC_DIR_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_COR, BPC_BPC_DIR_MAX) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_RANK, BPC_BPC_RANK_IDXG) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_RANK, BPC_BPC_RANK_IDXR) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_RANK, BPC_BPC_RANK_IDXB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_BLD_1, BPC_BPC_BLD_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_BLD_1, BPC_BPC_BLD_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_BLD_1, BPC_BPC_BLD_SP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_BLD_2, BPC_BPC_BLD1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_BLD_2, BPC_BPC_BLD0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_BLD_2, BPC_BPC_SEMI_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_LL, BPC_BPC_LL_LSP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_BPC_LL, BPC_BPC_LL_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_BPC_OC_IGNORE_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_BPC_MEAN_EXCL_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_BPC_LBL_EXCL_MODE) \

#endif

template <class T>
MVOID Smooth_BPC_BPC(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_bpcbpc_Param const& rUpperLowerBPC_BPC,
    isp_bpcbpc_Param const& rLowerLowerBPC_BPC,
    isp_bpcbpc_Param const& rUpperUpperBPC_BPC,
    isp_bpcbpc_Param const& rLowerUpperBPC_BPC,
    T& rSmoothBPC_BPC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // BPC_BPC settings for upper ISO, lower Zoom
    // BPC_BPC settings for lower ISO, lower Zoom
    // BPC_BPC settings for upper ISO, upper Zoom
    // BPC_BPC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_BPC_BPC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_bpcbpc.enable", 0);

    INTER_LOG_IF(DB_enable_BPC_BPC,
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

    FOR_BPC_BPC_ELEMENTS_INTPL(rSmoothBPC_BPC, \
      rLowerLowerBPC_BPC, rUpperLowerBPC_BPC, \
      rLowerUpperBPC_BPC, rUpperUpperBPC_BPC, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_BPC_BPC != 0) {
      FOR_BPC_BPC_ELEMENTS_LOG(rSmoothBPC_BPC, \
        rLowerLowerBPC_BPC, rUpperLowerBPC_BPC, \
        rLowerUpperBPC_BPC, rUpperUpperBPC_BPC, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_BPC_BPC)
    }
}

// interpolation core
#ifndef BPC_CT_USE_META_BUFFER
  #define FOR_BPC_CT_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_MBND, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_THRD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_MD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_MD2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_DIV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_SLOPE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_LSP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_CT_USP, 0) \

#else
  #define FOR_BPC_CT_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_CON1, BPC_CT_MBND, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_CON1, BPC_CT_THRD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_CON2, BPC_CT_MD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_CON2, BPC_CT_MD2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_CON2, BPC_CT_DIV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_CON2, BPC_CT_SLOPE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_BLD_1, BPC_CT_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_BLD_2, BPC_CT_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_BLD_3, BPC_CT_LSP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_CT_BLD_3, BPC_CT_USP, 0) \

#endif

// interpolation log
#ifndef BPC_CT_USE_META_BUFFER
  #define FOR_BPC_CT_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_MBND) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_THRD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_MD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_MD2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_DIV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_SLOPE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_LSP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_CT_USP) \

#else
  #define FOR_BPC_CT_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_CON1, BPC_CT_MBND) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_CON1, BPC_CT_THRD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_CON2, BPC_CT_MD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_CON2, BPC_CT_MD2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_CON2, BPC_CT_DIV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_CON2, BPC_CT_SLOPE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_BLD_1, BPC_CT_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_BLD_2, BPC_CT_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_BLD_3, BPC_CT_LSP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_CT_BLD_3, BPC_CT_USP) \

#endif

template <class T>
MVOID Smooth_BPC_CT(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_bpcct_Param const& rUpperLowerBPC_CT,
    isp_bpcct_Param const& rLowerLowerBPC_CT,
    isp_bpcct_Param const& rUpperUpperBPC_CT,
    isp_bpcct_Param const& rLowerUpperBPC_CT,
    T& rSmoothBPC_CT) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // BPC_CT settings for upper ISO, lower Zoom
    // BPC_CT settings for lower ISO, lower Zoom
    // BPC_CT settings for upper ISO, upper Zoom
    // BPC_CT settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_BPC_CT =
      mtk::isphal::GET_PROP("vendor.debug.smooth_bpcct.enable", 0);

    INTER_LOG_IF(DB_enable_BPC_CT,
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

    FOR_BPC_CT_ELEMENTS_INTPL(rSmoothBPC_CT, \
      rLowerLowerBPC_CT, rUpperLowerBPC_CT, \
      rLowerUpperBPC_CT, rUpperUpperBPC_CT, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_BPC_CT != 0) {
      FOR_BPC_CT_ELEMENTS_LOG(rSmoothBPC_CT, \
        rLowerLowerBPC_CT, rUpperLowerBPC_CT, \
        rLowerUpperBPC_CT, rUpperUpperBPC_CT, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_BPC_CT)
    }
}

// interpolation core
#ifndef BPC_PDC_USE_META_BUFFER
  #define FOR_BPC_PDC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_ORI_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_CT, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_BTH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_BSL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_ITH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_ISL, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_NTH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_SLP1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_SLP2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_SLP3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_SLP1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_SLP2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_SLP3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_SLP1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_SLP2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_SLP3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_Y1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_Y2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_X2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_Y3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_X3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_SLP1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_SLP2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_SLP3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_BLD_WT_SLP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_OS_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_INTP_PD_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_INTP_CC_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, BPC_PDC_DIAGO_INTP_MODE, 2) \

#else
  #define FOR_BPC_PDC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_CON, BPC_PDC_ORI_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_CON, BPC_PDC_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_CON, BPC_PDC_CT, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_CUR_BI, BPC_PDC_BTH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_CUR_BI, BPC_PDC_BSL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_CUR_BI, BPC_PDC_ITH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_CUR_BI, BPC_PDC_ISL, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_TH_N, BPC_PDC_NTH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_1, BPC_PDC_DIFF_TH_GR_Y1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_2, BPC_PDC_DIFF_TH_GR_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_3, BPC_PDC_DIFF_TH_GR_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_4, BPC_PDC_DIFF_TH_GR_Y3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_5, BPC_PDC_DIFF_TH_GR_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_SLP, BPC_PDC_DIFF_TH_GR_SLP1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_SLP, BPC_PDC_DIFF_TH_GR_SLP2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_SLP, BPC_PDC_DIFF_TH_GR_SLP3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_1, BPC_PDC_DIFF_TH_GB_Y1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_2, BPC_PDC_DIFF_TH_GB_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_3, BPC_PDC_DIFF_TH_GB_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_4, BPC_PDC_DIFF_TH_GB_Y3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_5, BPC_PDC_DIFF_TH_GB_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_SLP, BPC_PDC_DIFF_TH_GB_SLP1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_SLP, BPC_PDC_DIFF_TH_GB_SLP2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_SLP, BPC_PDC_DIFF_TH_GB_SLP3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_1, BPC_PDC_DIFF_TH_R_Y1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_2, BPC_PDC_DIFF_TH_R_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_3, BPC_PDC_DIFF_TH_R_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_4, BPC_PDC_DIFF_TH_R_Y3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_5, BPC_PDC_DIFF_TH_R_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_SLP, BPC_PDC_DIFF_TH_R_SLP1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_SLP, BPC_PDC_DIFF_TH_R_SLP2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_SLP, BPC_PDC_DIFF_TH_R_SLP3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_1, BPC_PDC_DIFF_TH_B_Y1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_2, BPC_PDC_DIFF_TH_B_Y2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_3, BPC_PDC_DIFF_TH_B_X2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_4, BPC_PDC_DIFF_TH_B_Y3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_5, BPC_PDC_DIFF_TH_B_X3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_SLP, BPC_PDC_DIFF_TH_B_SLP1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_SLP, BPC_PDC_DIFF_TH_B_SLP2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_SLP, BPC_PDC_DIFF_TH_B_SLP3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_PDC_BLD_WT, BPC_PDC_BLD_WT_SLP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, BPC_PDC_OS_TH, BPC_PDC_OS_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_PDC_INTP_PD_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_PDC_INTP_CC_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_PDC_DIAGO_INTP_MODE, 2) \

#endif

// interpolation log
#ifndef BPC_PDC_USE_META_BUFFER
  #define FOR_BPC_PDC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_ORI_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_CT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_BTH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_BSL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_ITH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_ISL) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_NTH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_SLP1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_SLP2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GR_SLP3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_SLP1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_SLP2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_GB_SLP3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_SLP1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_SLP2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_R_SLP3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_Y1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_Y2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_X2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_Y3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_X3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_SLP1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_SLP2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIFF_TH_B_SLP3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_BLD_WT_SLP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_OS_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_INTP_PD_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_INTP_CC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, BPC_PDC_DIAGO_INTP_MODE) \

#else
  #define FOR_BPC_PDC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_CON, BPC_PDC_ORI_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_CON, BPC_PDC_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_CON, BPC_PDC_CT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_CUR_BI, BPC_PDC_BTH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_CUR_BI, BPC_PDC_BSL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_CUR_BI, BPC_PDC_ITH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_CUR_BI, BPC_PDC_ISL) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_TH_N, BPC_PDC_NTH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_1, BPC_PDC_DIFF_TH_GR_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_2, BPC_PDC_DIFF_TH_GR_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_3, BPC_PDC_DIFF_TH_GR_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_4, BPC_PDC_DIFF_TH_GR_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_5, BPC_PDC_DIFF_TH_GR_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_SLP, BPC_PDC_DIFF_TH_GR_SLP1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_SLP, BPC_PDC_DIFF_TH_GR_SLP2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GR_SLP, BPC_PDC_DIFF_TH_GR_SLP3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_1, BPC_PDC_DIFF_TH_GB_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_2, BPC_PDC_DIFF_TH_GB_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_3, BPC_PDC_DIFF_TH_GB_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_4, BPC_PDC_DIFF_TH_GB_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_5, BPC_PDC_DIFF_TH_GB_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_SLP, BPC_PDC_DIFF_TH_GB_SLP1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_SLP, BPC_PDC_DIFF_TH_GB_SLP2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_GB_SLP, BPC_PDC_DIFF_TH_GB_SLP3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_1, BPC_PDC_DIFF_TH_R_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_2, BPC_PDC_DIFF_TH_R_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_3, BPC_PDC_DIFF_TH_R_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_4, BPC_PDC_DIFF_TH_R_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_5, BPC_PDC_DIFF_TH_R_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_SLP, BPC_PDC_DIFF_TH_R_SLP1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_SLP, BPC_PDC_DIFF_TH_R_SLP2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_R_SLP, BPC_PDC_DIFF_TH_R_SLP3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_1, BPC_PDC_DIFF_TH_B_Y1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_2, BPC_PDC_DIFF_TH_B_Y2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_3, BPC_PDC_DIFF_TH_B_X2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_4, BPC_PDC_DIFF_TH_B_Y3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_5, BPC_PDC_DIFF_TH_B_X3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_SLP, BPC_PDC_DIFF_TH_B_SLP1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_SLP, BPC_PDC_DIFF_TH_B_SLP2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_PDC_DIFF_TH_B_SLP, BPC_PDC_DIFF_TH_B_SLP3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_BLD_WT, BPC_PDC_BLD_WT_SLP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, BPC_PDC_OS_TH, BPC_PDC_OS_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_PDC_INTP_PD_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_PDC_INTP_CC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    BPC_BPC_KBP_EXC_CON, BPC_PDC_DIAGO_INTP_MODE) \

#endif

template <class T>
MVOID Smooth_BPC_PDC(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_bpcpdc_Param const& rUpperLowerBPC_PDC,
    isp_bpcpdc_Param const& rLowerLowerBPC_PDC,
    isp_bpcpdc_Param const& rUpperUpperBPC_PDC,
    isp_bpcpdc_Param const& rLowerUpperBPC_PDC,
    T& rSmoothBPC_PDC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // BPC_PDC settings for upper ISO, lower Zoom
    // BPC_PDC settings for lower ISO, lower Zoom
    // BPC_PDC settings for upper ISO, upper Zoom
    // BPC_PDC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_BPC_PDC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_bpcpdc.enable", 0);

    INTER_LOG_IF(DB_enable_BPC_PDC,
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

    FOR_BPC_PDC_ELEMENTS_INTPL(rSmoothBPC_PDC, \
      rLowerLowerBPC_PDC, rUpperLowerBPC_PDC, \
      rLowerUpperBPC_PDC, rUpperUpperBPC_PDC, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_BPC_PDC != 0) {
      FOR_BPC_PDC_ELEMENTS_LOG(rSmoothBPC_PDC, \
        rLowerLowerBPC_PDC, rUpperLowerBPC_PDC, \
        rLowerUpperBPC_PDC, rUpperUpperBPC_PDC, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_BPC_PDC)
    }
}

#ifndef BPC_BPC_USE_META_BUFFER
template MVOID Smooth_BPC_BPC<isp_bpcbpc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_bpcbpc_Param const& rUpperLowerBPC_BPC,
    isp_bpcbpc_Param const& rLowerLowerBPC_BPC,
    isp_bpcbpc_Param const& rUpperUpperBPC_BPC,
    isp_bpcbpc_Param const& rLowerUpperBPC_BPC,
    isp_bpcbpc_Param& rSmoothBPC_BPC);
#else
SMOOTH_BPC_BPC_META_TEMPLATE
#endif

#ifndef BPC_CT_USE_META_BUFFER
template MVOID Smooth_BPC_CT<isp_bpcct_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_bpcct_Param const& rUpperLowerBPC_CT,
    isp_bpcct_Param const& rLowerLowerBPC_CT,
    isp_bpcct_Param const& rUpperUpperBPC_CT,
    isp_bpcct_Param const& rLowerUpperBPC_CT,
    isp_bpcct_Param& rSmoothBPC_CT);
#else
SMOOTH_BPC_CT_META_TEMPLATE
#endif

#ifndef BPC_PDC_USE_META_BUFFER
template MVOID Smooth_BPC_PDC<isp_bpcpdc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_bpcpdc_Param const& rUpperLowerBPC_PDC,
    isp_bpcpdc_Param const& rLowerLowerBPC_PDC,
    isp_bpcpdc_Param const& rUpperUpperBPC_PDC,
    isp_bpcpdc_Param const& rLowerUpperBPC_PDC,
    isp_bpcpdc_Param& rSmoothBPC_PDC);
#else
SMOOTH_BPC_PDC_META_TEMPLATE
#endif
