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
#ifndef QBPC_USE_META_BUFFER
  #define FOR_QBPC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_BPC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_PDC_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_PDC_TYPE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_CLD_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_CLD_SLV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_HOT_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_HOT_SLV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_XTM_EN, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_XTM_LLV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_XTM_ULV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_RC_FLV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_RC_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_RC_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_RC_THD, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_RC_SLP, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_NS_LV, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_NS_LV_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_NS_LV_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_DS_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_DS_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_DS_THA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_DS_THB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_DS_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_DS_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_ES_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_ES_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_ES_THA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_ES_THB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_ES_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_ES_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_ES_MSK, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_DS1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_DS2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R1_ES1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_DS_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_DS_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_DS_THA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_DS_THB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_DS_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_DS_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES_THA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES_THB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES_MSK1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES_MSK2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_DS1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R2_ES1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_DS_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_DS_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_DS_THA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_DS_THB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_DS_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_DS_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_ES_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_ES_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_ES_THA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_ES_THB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_ES_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_ES_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_ES_MSK, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_DS1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R3_ES1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_DS_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_DS_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_DS_THA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_DS_THB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_DS_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_DS_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES_LWB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES_UPB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES_THA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES_THB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES_SLA, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES_SLB, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES_MSK1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES_MSK2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_DS1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R4_ES1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R5_THD_GN1, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_R5_THD_GN2, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_SPARE, 0) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_JNX_EN, 2) \
  DEC_1D_USIG_CAL(a, b, c, f, g, j, QBPC_JNX_TH, 2) \

#else
  #define FOR_QBPC_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_TBL_CTL, QBPC_BPC_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_TBL_CTL, QBPC_PDC_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_TBL_CTL, QBPC_PDC_TYPE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_DPD_CTL_1, QBPC_CLD_LV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_DPD_CTL_1, QBPC_CLD_SLV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_DPD_CTL_1, QBPC_HOT_LV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_DPD_CTL_1, QBPC_HOT_SLV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_DPD_CTL_2, QBPC_XTM_EN, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_DPD_CTL_2, QBPC_XTM_LLV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_DPD_CTL_2, QBPC_XTM_ULV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_RC_CTL_1, QBPC_RC_FLV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_RC_CTL_1, QBPC_RC_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_RC_CTL_1, QBPC_RC_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_RC_CTL_1, QBPC_RC_THD, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_RC_CTL_2, QBPC_RC_SLP, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_CTL, QBPC_NS_LV, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_CTL, QBPC_NS_LV_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_CTL, QBPC_NS_LV_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_1, QBPC_R1_DS_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_1, QBPC_R1_DS_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_1, QBPC_R1_DS_THA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_1, QBPC_R1_DS_THB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_2, QBPC_R1_DS_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_2, QBPC_R1_DS_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_3, QBPC_R1_ES_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_3, QBPC_R1_ES_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_3, QBPC_R1_ES_THA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_3, QBPC_R1_ES_THB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_4, QBPC_R1_ES_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_4, QBPC_R1_ES_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R1_CTL_5, QBPC_R1_ES_MSK, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_5, QBPC_R1_DS1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_5, QBPC_R1_DS2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_5, QBPC_R1_ES1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_1, QBPC_R2_DS_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_1, QBPC_R2_DS_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_1, QBPC_R2_DS_THA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_1, QBPC_R2_DS_THB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_2, QBPC_R2_DS_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_2, QBPC_R2_DS_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_3, QBPC_R2_ES_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_3, QBPC_R2_ES_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_3, QBPC_R2_ES_THA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_3, QBPC_R2_ES_THB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_4, QBPC_R2_ES_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_4, QBPC_R2_ES_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_5, QBPC_R2_ES_MSK1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R2_CTL_5, QBPC_R2_ES_MSK2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_5, QBPC_R2_DS1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_5, QBPC_R2_ES1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_1, QBPC_R3_DS_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_1, QBPC_R3_DS_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_1, QBPC_R3_DS_THA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_1, QBPC_R3_DS_THB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_2, QBPC_R3_DS_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_2, QBPC_R3_DS_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_3, QBPC_R3_ES_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_3, QBPC_R3_ES_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_3, QBPC_R3_ES_THA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_3, QBPC_R3_ES_THB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_4, QBPC_R3_ES_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_4, QBPC_R3_ES_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R3_CTL_5, QBPC_R3_ES_MSK, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_5, QBPC_R3_DS1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_5, QBPC_R3_ES1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_1, QBPC_R4_DS_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_1, QBPC_R4_DS_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_1, QBPC_R4_DS_THA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_1, QBPC_R4_DS_THB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_2, QBPC_R4_DS_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_2, QBPC_R4_DS_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_3, QBPC_R4_ES_LWB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_3, QBPC_R4_ES_UPB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_3, QBPC_R4_ES_THA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_3, QBPC_R4_ES_THB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_4, QBPC_R4_ES_SLA, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_4, QBPC_R4_ES_SLB, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_5, QBPC_R4_ES_MSK1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R4_CTL_5, QBPC_R4_ES_MSK2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_5, QBPC_R4_DS1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_5, QBPC_R4_ES1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R5_CTL_1, QBPC_R5_THD_GN1, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, \
    QBPC_BPD_R5_CTL_1, QBPC_R5_THD_GN2, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_SPARE, QBPC_SPARE, 0) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_GNL_CTL, QBPC_JNX_EN, 2) \
  DEC_1D_USIG_CAL_META(a, b, c, f, g, j, QBPC_GNL_CTL, QBPC_JNX_TH, 2) \

#endif

// interpolation log
#ifndef QBPC_USE_META_BUFFER
  #define FOR_QBPC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_BPC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_PDC_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_PDC_TYPE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_CLD_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_CLD_SLV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_HOT_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_HOT_SLV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_XTM_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_XTM_LLV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_XTM_ULV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_RC_FLV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_RC_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_RC_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_RC_THD) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_RC_SLP) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_NS_LV) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_NS_LV_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_NS_LV_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_DS_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_DS_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_DS_THA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_DS_THB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_DS_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_DS_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_ES_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_ES_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_ES_THA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_ES_THB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_ES_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_ES_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_ES_MSK) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_DS1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_DS2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R1_ES1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_DS_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_DS_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_DS_THA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_DS_THB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_DS_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_DS_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES_THA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES_THB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES_MSK1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES_MSK2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_DS1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R2_ES1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_DS_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_DS_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_DS_THA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_DS_THB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_DS_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_DS_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_ES_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_ES_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_ES_THA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_ES_THB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_ES_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_ES_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_ES_MSK) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_DS1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R3_ES1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_DS_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_DS_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_DS_THA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_DS_THB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_DS_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_DS_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES_LWB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES_UPB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES_THA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES_THB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES_SLA) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES_SLB) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES_MSK1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES_MSK2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_DS1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R4_ES1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R5_THD_GN1) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_R5_THD_GN2) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_SPARE) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_JNX_EN) \
  DEC_1D_PARM_LOG(a, b, c, f, g, j, QBPC_JNX_TH) \

#else
  #define FOR_QBPC_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_TBL_CTL, QBPC_BPC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_TBL_CTL, QBPC_PDC_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_TBL_CTL, QBPC_PDC_TYPE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_DPD_CTL_1, QBPC_CLD_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_DPD_CTL_1, QBPC_CLD_SLV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_DPD_CTL_1, QBPC_HOT_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_DPD_CTL_1, QBPC_HOT_SLV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_DPD_CTL_2, QBPC_XTM_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_DPD_CTL_2, QBPC_XTM_LLV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_DPD_CTL_2, QBPC_XTM_ULV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_RC_CTL_1, QBPC_RC_FLV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_RC_CTL_1, QBPC_RC_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_RC_CTL_1, QBPC_RC_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_RC_CTL_1, QBPC_RC_THD) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_RC_CTL_2, QBPC_RC_SLP) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_CTL, QBPC_NS_LV) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_CTL, QBPC_NS_LV_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_CTL, QBPC_NS_LV_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_1, QBPC_R1_DS_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_1, QBPC_R1_DS_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_1, QBPC_R1_DS_THA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_1, QBPC_R1_DS_THB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_2, QBPC_R1_DS_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_2, QBPC_R1_DS_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_3, QBPC_R1_ES_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_3, QBPC_R1_ES_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_3, QBPC_R1_ES_THA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_3, QBPC_R1_ES_THB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_4, QBPC_R1_ES_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_4, QBPC_R1_ES_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_5, QBPC_R1_ES_MSK) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_5, QBPC_R1_DS1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_5, QBPC_R1_DS2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R1_CTL_5, QBPC_R1_ES1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_1, QBPC_R2_DS_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_1, QBPC_R2_DS_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_1, QBPC_R2_DS_THA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_1, QBPC_R2_DS_THB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_2, QBPC_R2_DS_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_2, QBPC_R2_DS_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_3, QBPC_R2_ES_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_3, QBPC_R2_ES_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_3, QBPC_R2_ES_THA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_3, QBPC_R2_ES_THB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_4, QBPC_R2_ES_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_4, QBPC_R2_ES_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_5, QBPC_R2_ES_MSK1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_5, QBPC_R2_ES_MSK2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_5, QBPC_R2_DS1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R2_CTL_5, QBPC_R2_ES1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_1, QBPC_R3_DS_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_1, QBPC_R3_DS_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_1, QBPC_R3_DS_THA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_1, QBPC_R3_DS_THB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_2, QBPC_R3_DS_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_2, QBPC_R3_DS_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_3, QBPC_R3_ES_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_3, QBPC_R3_ES_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_3, QBPC_R3_ES_THA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_3, QBPC_R3_ES_THB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_4, QBPC_R3_ES_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_4, QBPC_R3_ES_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_5, QBPC_R3_ES_MSK) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_5, QBPC_R3_DS1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R3_CTL_5, QBPC_R3_ES1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_1, QBPC_R4_DS_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_1, QBPC_R4_DS_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_1, QBPC_R4_DS_THA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_1, QBPC_R4_DS_THB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_2, QBPC_R4_DS_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_2, QBPC_R4_DS_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_3, QBPC_R4_ES_LWB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_3, QBPC_R4_ES_UPB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_3, QBPC_R4_ES_THA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_3, QBPC_R4_ES_THB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_4, QBPC_R4_ES_SLA) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_4, QBPC_R4_ES_SLB) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_5, QBPC_R4_ES_MSK1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_5, QBPC_R4_ES_MSK2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_5, QBPC_R4_DS1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R4_CTL_5, QBPC_R4_ES1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R5_CTL_1, QBPC_R5_THD_GN1) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_BPD_R5_CTL_1, QBPC_R5_THD_GN2) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_SPARE, QBPC_SPARE) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_GNL_CTL, QBPC_JNX_EN) \
  DEC_1D_PARM_LOG_META(a, b, c, f, g, j, QBPC_GNL_CTL, QBPC_JNX_TH) \

#endif

template <class T>
MVOID Smooth_QBPC(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_qbpc_Param const& rUpperLowerQBPC,
    isp_qbpc_Param const& rLowerLowerQBPC,
    isp_qbpc_Param const& rUpperUpperQBPC,
    isp_qbpc_Param const& rLowerUpperQBPC,
    T& rSmoothQBPC) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // QBPC settings for upper ISO, lower Zoom
    // QBPC settings for lower ISO, lower Zoom
    // QBPC settings for upper ISO, upper Zoom
    // QBPC settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_QBPC =
      mtk::isphal::GET_PROP("vendor.debug.smooth_qbpc.enable", 0);

    INTER_LOG_IF(DB_enable_QBPC,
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

    FOR_QBPC_ELEMENTS_INTPL(rSmoothQBPC, \
      rLowerLowerQBPC, rUpperLowerQBPC, \
      rLowerUpperQBPC, rUpperUpperQBPC, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_QBPC != 0) {
      FOR_QBPC_ELEMENTS_LOG(rSmoothQBPC, \
        rLowerLowerQBPC, rUpperLowerQBPC, \
        rLowerUpperQBPC, rUpperUpperQBPC, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_QBPC)
    }
}

#ifndef QBPC_USE_META_BUFFER
template MVOID Smooth_QBPC<isp_qbpc_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_qbpc_Param const& rUpperLowerQBPC,
    isp_qbpc_Param const& rLowerLowerQBPC,
    isp_qbpc_Param const& rUpperUpperQBPC,
    isp_qbpc_Param const& rLowerUpperQBPC,
    isp_qbpc_Param& rSmoothQBPC);
#else
SMOOTH_QBPC_META_TEMPLATE
#endif
