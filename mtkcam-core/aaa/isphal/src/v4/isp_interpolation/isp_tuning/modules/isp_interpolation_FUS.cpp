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
#ifndef FW_FUS_USE_META_BUFFER
  #define FOR_FW_FUS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_AUTO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_STD_01, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_STD_12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_STD_23, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_MIN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_HDR_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_RLX_RATE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_RLX_SHT_H, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_RLX_SHT_L, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR0_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR_E0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR_E1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR_E2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR_E3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR1_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR1_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_PRE_RNR1_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_NM_REF, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NRSTR_NM_REF, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NRSTR_BY_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_NM_REF_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_NM_REF_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_NM_REF_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NM_SLP_GAIN_E1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NM_SLP_GAIN_E2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NM_SLP_GAIN_E3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NM_SLP_GAIN_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NM_OFST_GAIN_E1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NM_OFST_GAIN_E2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NM_OFST_GAIN_E3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_NM_OFST_GAIN_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_RATIO0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_RATIO1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_TH_RATE0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_TH_RATE1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_TH_RATE2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_RATIO2_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_RSV3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_SRC_USE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_FRNR_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_FUNC, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_BLDWD_RAT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MOSE_RATIO_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MOSE_RATIO_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MOSE_DYM_RATIO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_BLDWD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_TUNE_MO_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_TH_AUTO, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_TH_RSV0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_TH_RSV1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_TH_RSV2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_TH_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_TH_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_TH_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_TH_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_MASK_TYPE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_COUNT, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_BLDWD_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_BLDWD_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_OSC_BLDWD_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_TUNE_OS2_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_S, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E01_9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_S, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_MO_TH_E12_9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_S_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_0_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_1_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_2_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_3_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_4_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_5_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_6_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_7_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_8_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_REF_MO_TH_9_RSV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV10, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV11, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV12, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV13, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV14, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV15, 0) \
  /* DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_RSV16, 0) */ \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NR_NR_STR_9, 0) \

#else
  #define FOR_FW_FUS_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_AUTO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_STD_01, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_STD_12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_STD_23, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_MO_TH, FW_FUS_MO_TH_MIN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_TH, FW_FUS_MO_TH_HDR_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_TH, FW_FUS_MO_TH_RLX_RATE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_TH_RLX_SHT_H, FW_FUS_MO_TH_RLX_SHT_H, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_TH_RLX_SHT_L, FW_FUS_MO_TH_RLX_SHT_L, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV0, FW_FUS_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV1, FW_FUS_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV2, FW_FUS_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR0_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR_E0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR_E1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR_E2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR1, FW_FUS_PRE_RNR_E3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR1, FW_FUS_PRE_RNR1_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR1, FW_FUS_PRE_RNR1_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR1, FW_FUS_PRE_RNR1_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_MO_NM_REF, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_FRNR_NRSTR_NM_REF, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_FRNR_NRSTR_BY_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_MO_NM_REF_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_MO_NM_REF_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_MO_NM_REF_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_SLP_GAIN, FW_FUS_FRNR_NM_SLP_GAIN_E1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_SLP_GAIN, FW_FUS_FRNR_NM_SLP_GAIN_E2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_SLP_GAIN, FW_FUS_FRNR_NM_SLP_GAIN_E3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_SLP_GAIN, FW_FUS_FRNR_NM_SLP_GAIN_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_OFST_GAIN, FW_FUS_FRNR_NM_OFST_GAIN_E1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_OFST_GAIN, FW_FUS_FRNR_NM_OFST_GAIN_E2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_OFST_GAIN, FW_FUS_FRNR_NM_OFST_GAIN_E3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_OFST_GAIN, FW_FUS_FRNR_NM_OFST_GAIN_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO0, FW_FUS_DYN_MO_RATIO0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO1, FW_FUS_DYN_MO_RATIO1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO0, FW_FUS_DYN_MO_TH_RATE0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO1, FW_FUS_DYN_MO_TH_RATE1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO2, FW_FUS_DYN_MO_TH_RATE2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO2, FW_FUS_DYN_MO_RATIO2_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV3, FW_FUS_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV4, FW_FUS_RSV4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_RSV3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_CFG, FW_FUS_SRC_USE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_CFG, FW_FUS_FRNR_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_CFG, FW_FUS_MO_FUNC, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_CFG, FW_FUS_MO_BLDWD_RAT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_MO, FW_FUS_MOSE_RATIO_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_MO, FW_FUS_MOSE_RATIO_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_TUNE_MO, FW_FUS_MO_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_TUNE_MO, FW_FUS_MO_TH, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_MO, FW_FUS_MOSE_DYM_RATIO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_TUNE_MO, FW_FUS_MO_BLDWD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_MO, FW_FUS_TUNE_MO_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS_CFG, FW_FUS_OSC_TH_AUTO, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS_CFG, FW_FUS_OSC_TH_RSV0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS_CFG, FW_FUS_OSC_TH_RSV1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS_CFG, FW_FUS_OSC_TH_RSV2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS0, FW_FUS_OSC_TH_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS0, FW_FUS_OSC_TH_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS1, FW_FUS_OSC_TH_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS1, FW_FUS_OSC_TH_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_MASK_TYPE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_COUNT, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_BLDWD_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_BLDWD_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_BLDWD_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_TUNE_OS2_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_S, FW_FUS_MO_TH_E01_S, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_0, FW_FUS_MO_TH_E01_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_1, FW_FUS_MO_TH_E01_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_2, FW_FUS_MO_TH_E01_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_3, FW_FUS_MO_TH_E01_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_4, FW_FUS_MO_TH_E01_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_5, FW_FUS_MO_TH_E01_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_6, FW_FUS_MO_TH_E01_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_7, FW_FUS_MO_TH_E01_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_8, FW_FUS_MO_TH_E01_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_9, FW_FUS_MO_TH_E01_9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_S, FW_FUS_MO_TH_E12_S, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_0, FW_FUS_MO_TH_E12_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_1, FW_FUS_MO_TH_E12_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_2, FW_FUS_MO_TH_E12_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_3, FW_FUS_MO_TH_E12_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_4, FW_FUS_MO_TH_E12_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_5, FW_FUS_MO_TH_E12_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_6, FW_FUS_MO_TH_E12_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_7, FW_FUS_MO_TH_E12_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_8, FW_FUS_MO_TH_E12_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_9, FW_FUS_MO_TH_E12_9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_S, FW_FUS_REF_MO_TH_S_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_0, FW_FUS_REF_MO_TH_0_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_1, FW_FUS_REF_MO_TH_1_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_2, FW_FUS_REF_MO_TH_2_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_3, FW_FUS_REF_MO_TH_3_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_4, FW_FUS_REF_MO_TH_4_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_5, FW_FUS_REF_MO_TH_5_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_6, FW_FUS_REF_MO_TH_6_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_7, FW_FUS_REF_MO_TH_7_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_8, FW_FUS_REF_MO_TH_8_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_9, FW_FUS_REF_MO_TH_9_RSV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV5, FW_FUS_RSV5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV6, FW_FUS_RSV6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV7, FW_FUS_RSV7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV8, FW_FUS_RSV8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV9, FW_FUS_RSV9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV10, FW_FUS_RSV10, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV11, FW_FUS_RSV11, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV12, FW_FUS_RSV12, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV13, FW_FUS_RSV13, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV14, FW_FUS_RSV14, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV15, FW_FUS_RSV15, 0) \
  /* DEC_1D_USIG_CAL_META(a, b, c, f, g, j, FW_FUS_RSV16, FW_FUS_RSV16, 0) */ \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_0, FW_FUS_NR_STD_GAIN_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_0, FW_FUS_NR_PRE_RAT_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_0, FW_FUS_NR_NR_STR_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_1, FW_FUS_NR_STD_GAIN_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_1, FW_FUS_NR_PRE_RAT_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_1, FW_FUS_NR_NR_STR_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_2, FW_FUS_NR_STD_GAIN_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_2, FW_FUS_NR_PRE_RAT_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_2, FW_FUS_NR_NR_STR_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_3, FW_FUS_NR_STD_GAIN_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_3, FW_FUS_NR_PRE_RAT_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_3, FW_FUS_NR_NR_STR_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_4, FW_FUS_NR_STD_GAIN_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_4, FW_FUS_NR_PRE_RAT_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_4, FW_FUS_NR_NR_STR_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_5, FW_FUS_NR_STD_GAIN_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_5, FW_FUS_NR_PRE_RAT_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_5, FW_FUS_NR_NR_STR_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_6, FW_FUS_NR_STD_GAIN_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_6, FW_FUS_NR_PRE_RAT_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_6, FW_FUS_NR_NR_STR_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_7, FW_FUS_NR_STD_GAIN_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_7, FW_FUS_NR_PRE_RAT_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_7, FW_FUS_NR_NR_STR_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_8, FW_FUS_NR_STD_GAIN_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_8, FW_FUS_NR_PRE_RAT_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_8, FW_FUS_NR_NR_STR_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_9, FW_FUS_NR_STD_GAIN_9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_9, FW_FUS_NR_PRE_RAT_9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_9, FW_FUS_NR_NR_STR_9, 0) \

#endif

// interpolation log
#ifndef FW_FUS_USE_META_BUFFER
  #define FOR_FW_FUS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_AUTO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_STD_01) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_STD_12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_STD_23) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_MIN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_HDR_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_RLX_RATE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_RLX_SHT_H) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_RLX_SHT_L) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR0_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR_E0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR_E1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR_E2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR_E3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR1_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR1_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_PRE_RNR1_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_NM_REF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NRSTR_NM_REF) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NRSTR_BY_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_NM_REF_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_NM_REF_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_NM_REF_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NM_SLP_GAIN_E1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NM_SLP_GAIN_E2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NM_SLP_GAIN_E3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NM_SLP_GAIN_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NM_OFST_GAIN_E1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NM_OFST_GAIN_E2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NM_OFST_GAIN_E3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_NM_OFST_GAIN_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_RATIO0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_RATIO1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_TH_RATE0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_TH_RATE1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_TH_RATE2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_RATIO2_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_DYN_MO_FUNC_RSV3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_SRC_USE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_FRNR_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_FUNC) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_BLDWD_RAT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MOSE_RATIO_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MOSE_RATIO_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MOSE_DYM_RATIO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_BLDWD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_TUNE_MO_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_TH_AUTO) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_TH_RSV0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_TH_RSV1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_TH_RSV2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_TH_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_TH_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_TH_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_TH_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_MASK_TYPE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_COUNT) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_BLDWD_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_BLDWD_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_OSC_BLDWD_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_TUNE_OS2_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_S) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E01_9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_S) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_MO_TH_E12_9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_S_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_0_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_1_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_2_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_3_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_4_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_5_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_6_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_7_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_8_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_REF_MO_TH_9_RSV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV10) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV11) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV12) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV13) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV14) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV15) \
  /* DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_RSV16) */ \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_STD_GAIN_9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_PRE_RAT_9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NR_NR_STR_9) \

#else
  #define FOR_FW_FUS_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_AUTO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_STD_01) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_STD_12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_STD_23) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_MO, FW_FUS_MO_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_MO_TH, FW_FUS_MO_TH_MIN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_TH, FW_FUS_MO_TH_HDR_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_TH, FW_FUS_MO_TH_RLX_RATE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_TH_RLX_SHT_H, FW_FUS_MO_TH_RLX_SHT_H) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_TH_RLX_SHT_L, FW_FUS_MO_TH_RLX_SHT_L) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV0, FW_FUS_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV1, FW_FUS_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV2, FW_FUS_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR0_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR_E0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR_E1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_PRE_RNR0, FW_FUS_PRE_RNR_E2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_PRE_RNR1, FW_FUS_PRE_RNR_E3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR1, FW_FUS_PRE_RNR1_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR1, FW_FUS_PRE_RNR1_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_PRE_RNR1, FW_FUS_PRE_RNR1_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_MO_NM_REF, FW_FUS_MO_NM_REF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_FRNR_NRSTR_NM_REF) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_FRNR_NRSTR_BY_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_MO_NM_REF_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_MO_NM_REF_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_MO_NM_REF, FW_FUS_MO_NM_REF_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_SLP_GAIN, FW_FUS_FRNR_NM_SLP_GAIN_E1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_SLP_GAIN, FW_FUS_FRNR_NM_SLP_GAIN_E2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_SLP_GAIN, FW_FUS_FRNR_NM_SLP_GAIN_E3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_SLP_GAIN, FW_FUS_FRNR_NM_SLP_GAIN_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_OFST_GAIN, FW_FUS_FRNR_NM_OFST_GAIN_E1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_OFST_GAIN, FW_FUS_FRNR_NM_OFST_GAIN_E2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_OFST_GAIN, FW_FUS_FRNR_NM_OFST_GAIN_E3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_FRNR_NM_OFST_GAIN, FW_FUS_FRNR_NM_OFST_GAIN_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO0, FW_FUS_DYN_MO_RATIO0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO1, FW_FUS_DYN_MO_RATIO1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO0, FW_FUS_DYN_MO_TH_RATE0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO1, FW_FUS_DYN_MO_TH_RATE1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO2, FW_FUS_DYN_MO_TH_RATE2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_RATIO2, FW_FUS_DYN_MO_RATIO2_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV3, FW_FUS_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV4, FW_FUS_RSV4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_DYN_MO_FUNC, FW_FUS_DYN_MO_FUNC_RSV3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_CFG, FW_FUS_SRC_USE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_CFG, FW_FUS_FRNR_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_CFG, FW_FUS_MO_FUNC) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_CFG, FW_FUS_MO_BLDWD_RAT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_MO, FW_FUS_MOSE_RATIO_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_MO, FW_FUS_MOSE_RATIO_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_MO, FW_FUS_MO_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_MO, FW_FUS_MO_TH) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_MO, FW_FUS_MOSE_DYM_RATIO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_MO, FW_FUS_MO_BLDWD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_MO, FW_FUS_TUNE_MO_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS_CFG, FW_FUS_OSC_TH_AUTO) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS_CFG, FW_FUS_OSC_TH_RSV0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS_CFG, FW_FUS_OSC_TH_RSV1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS_CFG, FW_FUS_OSC_TH_RSV2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_OS0, FW_FUS_OSC_TH_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_OS0, FW_FUS_OSC_TH_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_OS1, FW_FUS_OSC_TH_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_OS1, FW_FUS_OSC_TH_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_MASK_TYPE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_TUNE_OS2, FW_FUS_OSC_COUNT) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_BLDWD_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_BLDWD_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_OSC_BLDWD_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_TUNE_OS2, FW_FUS_TUNE_OS2_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_S, FW_FUS_MO_TH_E01_S) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_0, FW_FUS_MO_TH_E01_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_1, FW_FUS_MO_TH_E01_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_2, FW_FUS_MO_TH_E01_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_3, FW_FUS_MO_TH_E01_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_4, FW_FUS_MO_TH_E01_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_5, FW_FUS_MO_TH_E01_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_6, FW_FUS_MO_TH_E01_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_7, FW_FUS_MO_TH_E01_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_8, FW_FUS_MO_TH_E01_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_9, FW_FUS_MO_TH_E01_9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_S, FW_FUS_MO_TH_E12_S) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_0, FW_FUS_MO_TH_E12_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_1, FW_FUS_MO_TH_E12_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_2, FW_FUS_MO_TH_E12_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_3, FW_FUS_MO_TH_E12_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_4, FW_FUS_MO_TH_E12_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_5, FW_FUS_MO_TH_E12_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_6, FW_FUS_MO_TH_E12_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_7, FW_FUS_MO_TH_E12_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_8, FW_FUS_MO_TH_E12_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_9, FW_FUS_MO_TH_E12_9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_S, FW_FUS_REF_MO_TH_S_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_0, FW_FUS_REF_MO_TH_0_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_1, FW_FUS_REF_MO_TH_1_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_2, FW_FUS_REF_MO_TH_2_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_3, FW_FUS_REF_MO_TH_3_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_4, FW_FUS_REF_MO_TH_4_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_5, FW_FUS_REF_MO_TH_5_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_6, FW_FUS_REF_MO_TH_6_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_7, FW_FUS_REF_MO_TH_7_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_8, FW_FUS_REF_MO_TH_8_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_REF_MO_TH_9, FW_FUS_REF_MO_TH_9_RSV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV5, FW_FUS_RSV5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV6, FW_FUS_RSV6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV7, FW_FUS_RSV7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV8, FW_FUS_RSV8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV9, FW_FUS_RSV9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV10, FW_FUS_RSV10) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV11, FW_FUS_RSV11) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV12, FW_FUS_RSV12) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV13, FW_FUS_RSV13) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV14, FW_FUS_RSV14) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV15, FW_FUS_RSV15) \
  /* DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_RSV16, FW_FUS_RSV16) */ \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_0, FW_FUS_NR_STD_GAIN_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_0, FW_FUS_NR_PRE_RAT_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_0, FW_FUS_NR_NR_STR_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_1, FW_FUS_NR_STD_GAIN_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_1, FW_FUS_NR_PRE_RAT_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_1, FW_FUS_NR_NR_STR_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_2, FW_FUS_NR_STD_GAIN_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_2, FW_FUS_NR_PRE_RAT_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_2, FW_FUS_NR_NR_STR_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_3, FW_FUS_NR_STD_GAIN_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_3, FW_FUS_NR_PRE_RAT_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_3, FW_FUS_NR_NR_STR_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_4, FW_FUS_NR_STD_GAIN_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_4, FW_FUS_NR_PRE_RAT_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_4, FW_FUS_NR_NR_STR_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_5, FW_FUS_NR_STD_GAIN_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_5, FW_FUS_NR_PRE_RAT_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_5, FW_FUS_NR_NR_STR_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_6, FW_FUS_NR_STD_GAIN_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_6, FW_FUS_NR_PRE_RAT_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_6, FW_FUS_NR_NR_STR_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_7, FW_FUS_NR_STD_GAIN_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_7, FW_FUS_NR_PRE_RAT_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_7, FW_FUS_NR_NR_STR_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_8, FW_FUS_NR_STD_GAIN_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_8, FW_FUS_NR_PRE_RAT_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_8, FW_FUS_NR_NR_STR_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_STD_GAIN_9, FW_FUS_NR_STD_GAIN_9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_PRE_RAT_9, FW_FUS_NR_PRE_RAT_9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NR_NR_STR_9, FW_FUS_NR_NR_STR_9) \

#endif

template <class T>
MVOID Smooth_FW_FUS(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwfus_Param const& rUpperLowerFW_FUS,
    isp_fwfus_Param const& rLowerLowerFW_FUS,
    isp_fwfus_Param const& rUpperUpperFW_FUS,
    isp_fwfus_Param const& rLowerUpperFW_FUS,
    T& rSmoothFW_FUS) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_FUS settings for upper ISO, lower Zoom
    // FW_FUS settings for lower ISO, lower Zoom
    // FW_FUS settings for upper ISO, upper Zoom
    // FW_FUS settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_FUS =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwfus.enable", 0);

    INTER_LOG_IF(DB_enable_FW_FUS,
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

    FOR_FW_FUS_ELEMENTS_INTPL(rSmoothFW_FUS, \
      rLowerLowerFW_FUS, rUpperLowerFW_FUS, \
      rLowerUpperFW_FUS, rUpperUpperFW_FUS, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_FUS != 0) {
      FOR_FW_FUS_ELEMENTS_LOG(rSmoothFW_FUS, \
        rLowerLowerFW_FUS, rUpperLowerFW_FUS, \
        rLowerUpperFW_FUS, rUpperUpperFW_FUS, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_FUS)
    }
}

// interpolation core
#ifndef FW_FUS_NM_USE_META_BUFFER
  #define FOR_FW_FUS_NM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_0, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_3, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_4, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_5, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_6, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_7, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_8, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_SLP_9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_9, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, FW_FUS_NM_MIN_9, 0) \

#else
  #define FOR_FW_FUS_NM_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_0, FW_FUS_NM_SLP_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_0, FW_FUS_NM_INTERCEPT_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_0, FW_FUS_NM_MIN_0, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_1, FW_FUS_NM_SLP_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_1, FW_FUS_NM_INTERCEPT_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_1, FW_FUS_NM_MIN_1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_2, FW_FUS_NM_SLP_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_2, FW_FUS_NM_INTERCEPT_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_2, FW_FUS_NM_MIN_2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_3, FW_FUS_NM_SLP_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_3, FW_FUS_NM_INTERCEPT_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_3, FW_FUS_NM_MIN_3, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_4, FW_FUS_NM_SLP_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_4, FW_FUS_NM_INTERCEPT_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_4, FW_FUS_NM_MIN_4, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_5, FW_FUS_NM_SLP_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_5, FW_FUS_NM_INTERCEPT_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_5, FW_FUS_NM_MIN_5, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_6, FW_FUS_NM_SLP_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_6, FW_FUS_NM_INTERCEPT_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_6, FW_FUS_NM_MIN_6, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_7, FW_FUS_NM_SLP_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_7, FW_FUS_NM_INTERCEPT_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_7, FW_FUS_NM_MIN_7, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_8, FW_FUS_NM_SLP_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_8, FW_FUS_NM_INTERCEPT_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_8, FW_FUS_NM_MIN_8, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_SLP_9, FW_FUS_NM_SLP_9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_9, FW_FUS_NM_INTERCEPT_9, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    FW_FUS_NM_MIN_9, FW_FUS_NM_MIN_9, 0) \

#endif

// interpolation log
#ifndef FW_FUS_NM_USE_META_BUFFER
  #define FOR_FW_FUS_NM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_0) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_3) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_4) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_5) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_6) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_7) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_8) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_SLP_9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_INTERCEPT_9) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, FW_FUS_NM_MIN_9) \

#else
  #define FOR_FW_FUS_NM_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_0, FW_FUS_NM_SLP_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_0, FW_FUS_NM_INTERCEPT_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_0, FW_FUS_NM_MIN_0) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_1, FW_FUS_NM_SLP_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_1, FW_FUS_NM_INTERCEPT_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_1, FW_FUS_NM_MIN_1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_2, FW_FUS_NM_SLP_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_2, FW_FUS_NM_INTERCEPT_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_2, FW_FUS_NM_MIN_2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_3, FW_FUS_NM_SLP_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_3, FW_FUS_NM_INTERCEPT_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_3, FW_FUS_NM_MIN_3) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_4, FW_FUS_NM_SLP_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_4, FW_FUS_NM_INTERCEPT_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_4, FW_FUS_NM_MIN_4) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_5, FW_FUS_NM_SLP_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_5, FW_FUS_NM_INTERCEPT_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_5, FW_FUS_NM_MIN_5) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_6, FW_FUS_NM_SLP_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_6, FW_FUS_NM_INTERCEPT_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_6, FW_FUS_NM_MIN_6) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_7, FW_FUS_NM_SLP_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_7, FW_FUS_NM_INTERCEPT_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_7, FW_FUS_NM_MIN_7) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_8, FW_FUS_NM_SLP_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_8, FW_FUS_NM_INTERCEPT_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_8, FW_FUS_NM_MIN_8) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_SLP_9, FW_FUS_NM_SLP_9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, \
    FW_FUS_NM_INTERCEPT_9, FW_FUS_NM_INTERCEPT_9) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, FW_FUS_NM_MIN_9, FW_FUS_NM_MIN_9) \

#endif

template <class T>
MVOID Smooth_FW_FUS_NM(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwfusnm_Param const& rUpperLowerFW_FUS_NM,
    isp_fwfusnm_Param const& rLowerLowerFW_FUS_NM,
    isp_fwfusnm_Param const& rUpperUpperFW_FUS_NM,
    isp_fwfusnm_Param const& rLowerUpperFW_FUS_NM,
    T& rSmoothFW_FUS_NM) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // FW_FUS_NM settings for upper ISO, lower Zoom
    // FW_FUS_NM settings for lower ISO, lower Zoom
    // FW_FUS_NM settings for upper ISO, upper Zoom
    // FW_FUS_NM settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_FW_FUS_NM =
      mtk::isphal::GET_PROP("vendor.debug.smooth_fwfusnm.enable", 0);

    INTER_LOG_IF(DB_enable_FW_FUS_NM,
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

    FOR_FW_FUS_NM_ELEMENTS_INTPL(rSmoothFW_FUS_NM, \
      rLowerLowerFW_FUS_NM, rUpperLowerFW_FUS_NM, \
      rLowerUpperFW_FUS_NM, rUpperUpperFW_FUS_NM, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_FW_FUS_NM != 0) {
      FOR_FW_FUS_NM_ELEMENTS_LOG(rSmoothFW_FUS_NM, \
        rLowerLowerFW_FUS_NM, rUpperLowerFW_FUS_NM, \
        rLowerUpperFW_FUS_NM, rUpperUpperFW_FUS_NM, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_FW_FUS_NM)
    }
}

#ifndef FW_FUS_USE_META_BUFFER
template MVOID Smooth_FW_FUS<isp_fwfus_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwfus_Param const& rUpperLowerFW_FUS,
    isp_fwfus_Param const& rLowerLowerFW_FUS,
    isp_fwfus_Param const& rUpperUpperFW_FUS,
    isp_fwfus_Param const& rLowerUpperFW_FUS,
    isp_fwfus_Param& rSmoothFW_FUS);
#else
SMOOTH_FW_FUS_META_TEMPLATE
#endif

#ifndef FW_FUS_NM_USE_META_BUFFER
template MVOID Smooth_FW_FUS_NM<isp_fwfusnm_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_fwfusnm_Param const& rUpperLowerFW_FUS_NM,
    isp_fwfusnm_Param const& rLowerLowerFW_FUS_NM,
    isp_fwfusnm_Param const& rUpperUpperFW_FUS_NM,
    isp_fwfusnm_Param const& rLowerUpperFW_FUS_NM,
    isp_fwfusnm_Param& rSmoothFW_FUS_NM);
#else
SMOOTH_FW_FUS_NM_META_TEMPLATE
#endif
