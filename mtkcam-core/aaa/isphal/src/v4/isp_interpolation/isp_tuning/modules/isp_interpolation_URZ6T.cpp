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
#ifndef URZ6T_USE_META_BUFFER
  #define FOR_URZ6T_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_TAP_ADAPT_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_EDGE_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_DC_CORING, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_VAR_CORING, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_FALLBACK_RATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_SLOPE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_ETC_CHROMA_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_EN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_BLEND_MODE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_LUMA_CURVE_SELECT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CHROMA_CURVE_SELECT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_CURRENT_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_SIM_VALUE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_BLEND_W1, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_BLEND_W2, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_ZERO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_BOUND, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_BOUND, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_SHIFT_MAX, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_SHIFT_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_ZERO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BASE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_VALUE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_LIMIT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BOUND, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTRATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_ZERO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BASE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_THR, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_VALUE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_GAIN, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_LIMIT, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BOUND, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTRATIO, 4) \
  DEC_2D_USIG_CAL(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_ETC_BLEND, 4) \

#else
  #define FOR_URZ6T_ELEMENTS_INTPL(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_CONTROL_2, URZ6T_RSZ_TAP_ADAPT_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_EDGE_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_DC_CORING, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_VAR_CORING, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_FALLBACK_RATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_SLOPE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_CHROMA_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_SWITCH_MAX_MIN_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_RING_CTRL_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_SIM_PROT_EN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_SIM_PROT_BLEND_MODE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_LUMA_CURVE_SELECT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_CHROMA_CURVE_SELECT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1, \
    URZ6T_RSZ_ETC_SWITCH_CURRENT_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1, \
    URZ6T_RSZ_ETC_SWITCH_SIM_VALUE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1, \
    URZ6T_RSZ_ETC_SWITCH_BLEND_W1, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1, \
    URZ6T_RSZ_ETC_SWITCH_BLEND_W2, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_2, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_ZERO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_2, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_2, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_BOUND, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL, URZ6T_RSZ_ETC_RING_CTRL_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL, URZ6T_RSZ_ETC_RING_CTRL_BOUND, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL, \
    URZ6T_RSZ_ETC_RING_CTRL_SHIFT_MAX, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL, \
    URZ6T_RSZ_ETC_RING_CTRL_SHIFT_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_ZERO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BASE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_VALUE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_LIMIT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BOUND, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTRATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_ZERO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BASE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_THR, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_VALUE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_GAIN, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_CORING_VALUE, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_LIMIT, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BOUND, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTRATIO, 4) \
  DEC_2D_USIG_CAL_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_BLEND, URZ6T_RSZ_ETC_BLEND, 4) \

#endif

// interpolation log
#ifndef URZ6T_USE_META_BUFFER
  #define FOR_URZ6T_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_TAP_ADAPT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_EDGE_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_DC_CORING) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_VAR_CORING) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT_FALLBACK_RATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_TAP_ADAPT_SLOPE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_ETC_CHROMA_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_ETC_RING_CTRL_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_ETC_SIM_PROT_EN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_BLEND_MODE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_LUMA_CURVE_SELECT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CHROMA_CURVE_SELECT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_CURRENT_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_SIM_VALUE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_BLEND_W1) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_BLEND_W2) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_ZERO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_BOUND) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_ETC_RING_CTRL_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_BOUND) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_SHIFT_MAX) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_SHIFT_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_ZERO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BASE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_VALUE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_CORING_VALUE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_LIMIT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BOUND) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTRATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_ZERO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BASE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_THR) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_VALUE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_GAIN) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_CORING_VALUE) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_LIMIT) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BOUND) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTRATIO) \
  DEC_2D_PARM_LOG(a, b, c, d, e, f, g, h, i, j, URZ6T_RSZ_ETC_BLEND) \

#else
  #define FOR_URZ6T_ELEMENTS_LOG(a, b, c, d, e, f, g, h, i, j) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_CONTROL_2, URZ6T_RSZ_TAP_ADAPT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_EDGE_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_DC_CORING) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_VAR_CORING) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_FALLBACK_RATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_TAP_ADAPT, URZ6T_RSZ_TAP_ADAPT_SLOPE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_CHROMA_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_SWITCH_MAX_MIN_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_RING_CTRL_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_SIM_PROT_EN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_SIM_PROT_BLEND_MODE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_LUMA_CURVE_SELECT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_CONTROL, URZ6T_RSZ_ETC_CHROMA_CURVE_SELECT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1, \
    URZ6T_RSZ_ETC_SWITCH_CURRENT_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1, \
    URZ6T_RSZ_ETC_SWITCH_SIM_VALUE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1, \
    URZ6T_RSZ_ETC_SWITCH_BLEND_W1) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1, \
    URZ6T_RSZ_ETC_SWITCH_BLEND_W2) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_2, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_ZERO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_2, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SWITCH_MAX_MIN_2, \
    URZ6T_RSZ_ETC_SWITCH_DIFF_BOUND) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL, URZ6T_RSZ_ETC_RING_CTRL_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL, URZ6T_RSZ_ETC_RING_CTRL_BOUND) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL, \
    URZ6T_RSZ_ETC_RING_CTRL_SHIFT_MAX) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL, \
    URZ6T_RSZ_ETC_RING_CTRL_SHIFT_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_ZERO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BASE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTCORING_VALUE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_CORING_VALUE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_LIMIT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BOUND) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_SOFTRATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_ZERO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BASE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_THR) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTCORING_VALUE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_GAIN) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_CORING_VALUE) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_LIMIT) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BOUND) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3, \
    URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_SOFTRATIO) \
  DEC_2D_PARM_LOG_META(a, b, c, d, e, f, g, h, i, j, \
    URZ6T_RSZ_ETC_BLEND, URZ6T_RSZ_ETC_BLEND) \

#endif

template <class T>
MVOID Smooth_URZ6T(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_urz6t_Param const& rUpperLowerURZ6T,
    isp_urz6t_Param const& rLowerLowerURZ6T,
    isp_urz6t_Param const& rUpperUpperURZ6T,
    isp_urz6t_Param const& rLowerUpperURZ6T,
    T& rSmoothURZ6T) {
    // Real ISO
    // Real Zoom
    // Upper ISO
    // Lower ISO
    // Upper Zoom
    // Lower Zoom
    // URZ6T settings for upper ISO, lower Zoom
    // URZ6T settings for lower ISO, lower Zoom
    // URZ6T settings for upper ISO, upper Zoom
    // URZ6T settings for lower ISO, upper Zoom
    // Output
    uint32_t DB_enable_URZ6T =
      mtk::isphal::GET_PROP("vendor.debug.smooth_urz6t.enable", 0);

    INTER_LOG_IF(DB_enable_URZ6T,
        "[%s()] u4RealISO: %d, u4UpperISO = %d, u4LowerISO = %d\n", \
        __FUNCTION__, \
        u4RealISO, \
        u4UpperISO, \
        u4LowerISO);
    INTER_LOG_IF(DB_enable_URZ6T, \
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

    FOR_URZ6T_ELEMENTS_INTPL(rSmoothURZ6T, \
      rLowerLowerURZ6T, rUpperLowerURZ6T, \
      rLowerUpperURZ6T, rUpperUpperURZ6T, \
      RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, 1)

    // log
    if (DB_enable_URZ6T != 0) {
      FOR_URZ6T_ELEMENTS_LOG(rSmoothURZ6T, \
        rLowerLowerURZ6T, rUpperLowerURZ6T, \
        rLowerUpperURZ6T, rUpperUpperURZ6T, \
        RATIO_ISO_lo, RATIO_ISO_up, RATIO_Zoom_lo, RATIO_Zoom_up, \
        DB_enable_URZ6T)
    }
}

#ifndef URZ6T_USE_META_BUFFER
template MVOID Smooth_URZ6T<isp_urz6t_Param>(
    MUINT32 u4RealISO,
    MUINT32 u4RealZoom,
    MUINT32 u4UpperISO,
    MUINT32 u4LowerISO,
    MUINT32 u4UpperZoom,
    MUINT32 u4LowerZoom,
    isp_urz6t_Param const& rUpperLowerURZ6T,
    isp_urz6t_Param const& rLowerLowerURZ6T,
    isp_urz6t_Param const& rUpperUpperURZ6T,
    isp_urz6t_Param const& rLowerUpperURZ6T,
    isp_urz6t_Param& rSmoothURZ6T);
#else
SMOOTH_URZ6T_META_TEMPLATE
#endif
