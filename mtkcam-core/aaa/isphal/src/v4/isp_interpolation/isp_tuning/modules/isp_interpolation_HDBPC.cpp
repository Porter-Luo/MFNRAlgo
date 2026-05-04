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
#ifndef HDBPC_USE_META_BUFFER
  #define FOR_HDBPC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BPC_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_PDC_EN, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_NO_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_RATIO_R0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_RATIO_R1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_RATIO_R2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_TH_R0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_TH_R1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_TH_R2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_SA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_SB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_XA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_XB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_GN_C0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_GN_C1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_GN_C2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_GN_R0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_GN_R1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_BC_TH_GN_R2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_DIR_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_DIR_DIFF_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_DIR_DIFF_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_NO_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TSCORE_TH_HV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TSCORE_TH_BS, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_SA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_SB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_XA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_XB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_GN_C0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_GN_C1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_GN_C2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_GN_D0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_GN_D1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SI_TH_GN_D2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SPEC_MODE, 1) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, HDBPC_SPEC1_TH, 0) \

#else
  #define FOR_HDBPC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_CTRL, HDBPC_BPC_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_CTRL, HDBPC_PDC_EN, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_BC_CTRL_1, HDBPC_BC_NO_LV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_1, HDBPC_BC_FLAT_DIFF_RATIO_R0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_1, HDBPC_BC_FLAT_DIFF_RATIO_R1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_1, HDBPC_BC_FLAT_DIFF_RATIO_R2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_2, HDBPC_BC_FLAT_DIFF_TH_R0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_2, HDBPC_BC_FLAT_DIFF_TH_R1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_2, HDBPC_BC_FLAT_DIFF_TH_R2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_BC_CTRL_3, HDBPC_BC_TH_SA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_BC_CTRL_3, HDBPC_BC_TH_SB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_BC_CTRL_3, HDBPC_BC_TH_XA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_BC_CTRL_4, HDBPC_BC_TH_XB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_4, HDBPC_BC_TH_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_4, HDBPC_BC_TH_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_5, HDBPC_BC_TH_GN_C0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_5, HDBPC_BC_TH_GN_C1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_6, HDBPC_BC_TH_GN_C2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_6, HDBPC_BC_TH_GN_R0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_6, HDBPC_BC_TH_GN_R1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_6, HDBPC_BC_TH_GN_R2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_DIR_CTRL_1, HDBPC_DIR_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_DIR_CTRL_1, HDBPC_DIR_DIFF_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_DIR_CTRL_1, HDBPC_DIR_DIFF_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_SI_CTRL_1, HDBPC_SI_NO_LV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_1, HDBPC_SI_TSCORE_TH_HV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_1, HDBPC_SI_TSCORE_TH_BS, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_SI_CTRL_1, HDBPC_SI_TH_SA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_SI_CTRL_2, HDBPC_SI_TH_SB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_SI_CTRL_2, HDBPC_SI_TH_XA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, HDBPC_SI_CTRL_2, HDBPC_SI_TH_XB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_3, HDBPC_SI_TH_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_3, HDBPC_SI_TH_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_4, HDBPC_SI_TH_GN_C0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_4, HDBPC_SI_TH_GN_C1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_4, HDBPC_SI_TH_GN_C2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_5, HDBPC_SI_TH_GN_D0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_5, HDBPC_SI_TH_GN_D1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_5, HDBPC_SI_TH_GN_D2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SPEC_CTRL_1, HDBPC_SPEC_MODE, 1) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    HDBPC_SPEC_CTRL_1, HDBPC_SPEC1_TH, 0) \

#endif

// interpolation log
#ifndef HDBPC_USE_META_BUFFER
  #define FOR_HDBPC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BPC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_PDC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_NO_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_RATIO_R0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_RATIO_R1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_RATIO_R2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_TH_R0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_TH_R1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_FLAT_DIFF_TH_R2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_SA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_SB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_XA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_XB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_GN_C0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_GN_C1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_GN_C2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_GN_R0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_GN_R1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_BC_TH_GN_R2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_DIR_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_DIR_DIFF_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_DIR_DIFF_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_NO_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TSCORE_TH_HV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TSCORE_TH_BS) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_SA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_SB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_XA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_XB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_GN_C0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_GN_C1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_GN_C2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_GN_D0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_GN_D1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SI_TH_GN_D2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SPEC_MODE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, HDBPC_SPEC1_TH) \

#else
  #define FOR_HDBPC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_CTRL, HDBPC_BPC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_CTRL, HDBPC_PDC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_1, HDBPC_BC_NO_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_1, HDBPC_BC_FLAT_DIFF_RATIO_R0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_1, HDBPC_BC_FLAT_DIFF_RATIO_R1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_1, HDBPC_BC_FLAT_DIFF_RATIO_R2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_2, HDBPC_BC_FLAT_DIFF_TH_R0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_2, HDBPC_BC_FLAT_DIFF_TH_R1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_BC_CTRL_2, HDBPC_BC_FLAT_DIFF_TH_R2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_3, HDBPC_BC_TH_SA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_3, HDBPC_BC_TH_SB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_3, HDBPC_BC_TH_XA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_4, HDBPC_BC_TH_XB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_4, HDBPC_BC_TH_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_4, HDBPC_BC_TH_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_5, HDBPC_BC_TH_GN_C0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_5, HDBPC_BC_TH_GN_C1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_6, HDBPC_BC_TH_GN_C2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_6, HDBPC_BC_TH_GN_R0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_6, HDBPC_BC_TH_GN_R1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_BC_CTRL_6, HDBPC_BC_TH_GN_R2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_DIR_CTRL_1, HDBPC_DIR_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_DIR_CTRL_1, HDBPC_DIR_DIFF_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_DIR_CTRL_1, HDBPC_DIR_DIFF_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_1, HDBPC_SI_NO_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_1, HDBPC_SI_TSCORE_TH_HV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    HDBPC_SI_CTRL_1, HDBPC_SI_TSCORE_TH_BS) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_1, HDBPC_SI_TH_SA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_2, HDBPC_SI_TH_SB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_2, HDBPC_SI_TH_XA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_2, HDBPC_SI_TH_XB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_3, HDBPC_SI_TH_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_3, HDBPC_SI_TH_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_4, HDBPC_SI_TH_GN_C0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_4, HDBPC_SI_TH_GN_C1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_4, HDBPC_SI_TH_GN_C2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_5, HDBPC_SI_TH_GN_D0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_5, HDBPC_SI_TH_GN_D1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SI_CTRL_5, HDBPC_SI_TH_GN_D2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SPEC_CTRL_1, HDBPC_SPEC_MODE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, HDBPC_SPEC_CTRL_1, HDBPC_SPEC1_TH) \

#endif

template <class T>
MVOID Smooth_HDBPC(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_hdbpc_Param const& rUpperLowerHDBPC,
    isp_hdbpc_Param const& rLowerLowerHDBPC,
    isp_hdbpc_Param const& rUpperUpperHDBPC,
    isp_hdbpc_Param const& rLowerUpperHDBPC,
    T& rSmoothHDBPC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // HDBPC settings for upper ISO, lower Zoom
    // HDBPC settings for lower ISO, lower Zoom
    // HDBPC settings for upper ISO, upper Zoom
    // HDBPC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_HDBPC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_hdbpc.enable", 0);

    INTER_LOG_IF(DB_enable_HDBPC,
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

    FOR_HDBPC_ELEMENTS_INTPL(rSmoothHDBPC, \
      rLowerLowerHDBPC, rUpperLowerHDBPC, \
      rLowerUpperHDBPC, rUpperUpperHDBPC, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_HDBPC != 0) {
      FOR_HDBPC_ELEMENTS_LOG(rSmoothHDBPC, \
        rLowerLowerHDBPC, rUpperLowerHDBPC, \
        rLowerUpperHDBPC, rUpperUpperHDBPC, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_HDBPC)
    }
}

#ifndef HDBPC_USE_META_BUFFER
template MVOID Smooth_HDBPC<isp_hdbpc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_hdbpc_Param const& rUpperLowerHDBPC,
    isp_hdbpc_Param const& rLowerLowerHDBPC,
    isp_hdbpc_Param const& rUpperUpperHDBPC,
    isp_hdbpc_Param const& rLowerUpperHDBPC,
    isp_hdbpc_Param& rSmoothHDBPC);
#else
SMOOTH_HDBPC_META_TEMPLATE
#endif
