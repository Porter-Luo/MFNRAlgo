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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "StereoTuningProvider_HWBokeh"

#include "internal/hw_bokeh_tuning.h"

#include <vector>

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)

#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }
#define MY_LOGI_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGI(arg);                \
  }
#define MY_LOGW_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGW(arg);                \
  }
#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

const char *QUERY_KEY_BOKEH_STRENTH_NAMES[] = {"Weak", "Normal", "Strong"};

HW_BOKEHTuning::HW_BOKEHTuning(const _JSON_TYPE& tuningJson) {
  __bokehMap[StereoHAL::E_BOKEH_STRENGTH_NORMAL] = &__normalSetting;
  // __bokehMap[StereoHAL::E_BOKEH_STRENGTH_STRONG] = &__strongSetting;

  _init(tuningJson);
}

HW_BOKEHTuning::~HW_BOKEHTuning() {}

bool HW_BOKEHTuning::retrieveTuningParams(TuningQuery_T &query) {
  HW_BOKEH_TUN_T *bokehInfo =
      reinterpret_cast<HW_BOKEH_TUN_T *>(query.results[QUERY_KEY_HWBOKEH_INFO]);

  if (NULL == bokehInfo) {
    MY_LOGE("Cannot get %s", QUERY_KEY_HWBOKEH_INFO);
    return false;
  }

  bool result = true;
  int strength = query.intParams[QUERY_KEY_HWBOKEH_STRENTH];
  if (__bokehMap.find(strength) != __bokehMap.end()) {
    HW_BOKEH_TUN_T *queryResult = __bokehMap[strength];
#if ISP_EP_BYPASS_BEFORE_MMIT
    // CNR_BOK_BLUR_MUL
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MUL =
        queryResult->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MUL;
    // CNR_BOK_BLUR_SHIFT
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_SHIFT =
        queryResult->CNR_BOK_TUN.bits.CNR_BOK_BLUR_SHIFT;
    // CNR_BOK_BLUR_OFFSET
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_OFFSET =
        queryResult->CNR_BOK_TUN.bits.CNR_BOK_BLUR_OFFSET;
    // CNR_BOK_BLUR_MAX
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MAX =
        queryResult->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MAX;
    // CNR_BOK_PENALTY_EN
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_PENALTY_EN =
        queryResult->CNR_BOK_TUN.bits.CNR_BOK_PENALTY_EN;
    // CNR_BOK_BLEND_EN
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLEND_EN =
        queryResult->CNR_BOK_TUN.bits.CNR_BOK_BLEND_EN;
    // CNR_BOK_PLT_T_EN
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_PLT_T_EN =
        queryResult->CNR_BOK_TUN.bits.CNR_BOK_PLT_T_EN;

    // CNR_BOK_ALPHA
    bokehInfo->CNR_BOK_A_TBL00 = queryResult->CNR_BOK_A_TBL00;
    bokehInfo->CNR_BOK_A_TBL01 = queryResult->CNR_BOK_A_TBL01;
    bokehInfo->CNR_BOK_A_TBL02 = queryResult->CNR_BOK_A_TBL02;
    bokehInfo->CNR_BOK_A_TBL03 = queryResult->CNR_BOK_A_TBL03;
    bokehInfo->CNR_BOK_A_TBL04 = queryResult->CNR_BOK_A_TBL04;
    bokehInfo->CNR_BOK_A_TBL05 = queryResult->CNR_BOK_A_TBL05;
    bokehInfo->CNR_BOK_A_TBL06 = queryResult->CNR_BOK_A_TBL06;
    bokehInfo->CNR_BOK_A_TBL07 = queryResult->CNR_BOK_A_TBL07;
    bokehInfo->CNR_BOK_A_TBL08 = queryResult->CNR_BOK_A_TBL08;
    bokehInfo->CNR_BOK_A_TBL09 = queryResult->CNR_BOK_A_TBL09;
    bokehInfo->CNR_BOK_A_TBL10 = queryResult->CNR_BOK_A_TBL10;
    bokehInfo->CNR_BOK_A_TBL11 = queryResult->CNR_BOK_A_TBL11;
    bokehInfo->CNR_BOK_A_TBL12 = queryResult->CNR_BOK_A_TBL12;
    bokehInfo->CNR_BOK_A_TBL13 = queryResult->CNR_BOK_A_TBL13;
    bokehInfo->CNR_BOK_A_TBL14 = queryResult->CNR_BOK_A_TBL14;
    bokehInfo->CNR_BOK_A_TBL15 = queryResult->CNR_BOK_A_TBL15;

    // CNR_BOK_PLT_D
    bokehInfo->CNR_BOK_PD_TBL00 = queryResult->CNR_BOK_PD_TBL00;
    bokehInfo->CNR_BOK_PD_TBL01 = queryResult->CNR_BOK_PD_TBL01;
    bokehInfo->CNR_BOK_PD_TBL02 = queryResult->CNR_BOK_PD_TBL02;

    // CNR_BOK_PLT_S
    bokehInfo->CNR_BOK_PS_TBL00 = queryResult->CNR_BOK_PS_TBL00;
    bokehInfo->CNR_BOK_PS_TBL01 = queryResult->CNR_BOK_PS_TBL01;
    bokehInfo->CNR_BOK_PS_TBL02 = queryResult->CNR_BOK_PS_TBL02;
#endif
  } else {
    MY_LOGE("Unknown strength: %d", strength);
    result = false;
  }

  return result;
}

void HW_BOKEHTuning::_initDefaultValues() {
  {
    HW_BOKEH_TUN_T *bokehInfo = __bokehMap[StereoHAL::E_BOKEH_STRENGTH_NORMAL];
#if ISP_EP_BYPASS_BEFORE_MMIT
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MUL = 1;
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_SHIFT = 2;
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_OFFSET = 0;
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MAX = 13;
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLEND_EN = 1;
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_PENALTY_EN = 1;
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_PLT_T_EN = 1;
    bokehInfo->CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL00 = 0;
    bokehInfo->CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL01 = 8;
    bokehInfo->CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL02 = 16;
    bokehInfo->CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL03 = 24;
    bokehInfo->CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL04 = 32;
    bokehInfo->CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL05 = 36;
    bokehInfo->CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL06 = 40;
    bokehInfo->CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL07 = 44;
    bokehInfo->CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL08 = 48;
    bokehInfo->CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL09 = 52;
    bokehInfo->CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL10 = 56;
    bokehInfo->CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL11 = 64;
    bokehInfo->CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL12 = 64;
    bokehInfo->CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL13 = 64;
    bokehInfo->CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL14 = 64;
    bokehInfo->CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL15 = 64;
    bokehInfo->CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL16 = 64;
    bokehInfo->CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL17 = 64;
    bokehInfo->CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL18 = 64;
    bokehInfo->CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL19 = 64;
    bokehInfo->CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL20 = 64;
    bokehInfo->CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL21 = 64;
    bokehInfo->CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL22 = 64;
    bokehInfo->CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL23 = 64;
    bokehInfo->CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL24 = 64;
    bokehInfo->CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL25 = 64;
    bokehInfo->CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL26 = 64;
    bokehInfo->CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL27 = 64;
    bokehInfo->CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL28 = 64;
    bokehInfo->CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL29 = 64;
    bokehInfo->CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL30 = 64;
    bokehInfo->CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL31 = 64;
    bokehInfo->CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL32 = 64;
    bokehInfo->CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL33 = 64;
    bokehInfo->CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL34 = 64;
    bokehInfo->CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL35 = 64;
    bokehInfo->CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL36 = 64;
    bokehInfo->CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL37 = 64;
    bokehInfo->CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL38 = 64;
    bokehInfo->CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL39 = 64;
    bokehInfo->CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL40 = 64;
    bokehInfo->CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL41 = 64;
    bokehInfo->CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL42 = 64;
    bokehInfo->CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL43 = 64;
    bokehInfo->CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL44 = 64;
    bokehInfo->CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL45 = 64;
    bokehInfo->CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL46 = 64;
    bokehInfo->CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL47 = 64;
    bokehInfo->CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL48 = 64;
    bokehInfo->CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL49 = 64;
    bokehInfo->CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL50 = 64;
    bokehInfo->CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL51 = 64;
    bokehInfo->CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL52 = 64;
    bokehInfo->CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL53 = 64;
    bokehInfo->CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL54 = 64;
    bokehInfo->CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL55 = 64;
    bokehInfo->CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL56 = 64;
    bokehInfo->CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL57 = 64;
    bokehInfo->CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL58 = 64;
    bokehInfo->CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL59 = 64;
    bokehInfo->CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL60 = 64;
    bokehInfo->CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL61 = 64;
    bokehInfo->CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL62 = 64;
    bokehInfo->CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL63 = 64;
    bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL00 = 0;
    bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL01 = 3;
    bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL02 = 6;
    bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL03 = 9;
    bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL04 = 12;
    bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL05 = 15;
    bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL06 = 16;
    bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL07 = 16;
    bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL08 = 16;
    bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL09 = 16;
    bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL10 = 16;
    bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL11 = 16;
    bokehInfo->CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL12 = 16;
    bokehInfo->CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL13 = 16;
    bokehInfo->CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL14 = 16;
    bokehInfo->CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL15 = 16;
    bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL00 = 16;
    bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL01 = 16;
    bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL02 = 16;
    bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL03 = 16;
    bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL04 = 16;
    bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL05 = 12;
    bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL06 = 10;
    bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL07 = 9;
    bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL08 = 8;
    bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL09 = 7;
    bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL10 = 6;
    bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL11 = 4;
    bokehInfo->CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL12 = 0;
    bokehInfo->CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL13 = 0;
    bokehInfo->CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL14 = 0;
    bokehInfo->CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL15 = 0;
#endif
  }
}

void HW_BOKEHTuning::log(FastLogger &logger, bool inJSON) {
  if (inJSON) {
    return StereoTuningBase::log(logger, inJSON);
  }

  logger.FastLogD("%s", "============ HW Bokeh Parameters ============");
#if ISP_EP_BYPASS_BEFORE_MMIT
  for (HW_BOKEH_MAP_T::iterator it = __bokehMap.begin(); it != __bokehMap.end();
       ++it) {
    size_t strength = it->first;
    HW_BOKEH_TUN_T *bokehInfo = it->second;
    logger
        .FastLogD("===== Strength: %s =====",
                  QUERY_KEY_BOKEH_STRENTH_NAMES[(size_t)strength])
        .FastLogD("  CNR_BOK_BLUR_MUL    %d",
                  bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MUL)
        .FastLogD("  CNR_BOK_BLUR_SHIFT  %d",
                  bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_SHIFT)
        .FastLogD("  CNR_BOK_BLUR_OFFSET %d",
                  bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_OFFSET)
        .FastLogD("  CNR_BOK_BLUR_MAX    %d",
                  bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MAX)
        .FastLogD("  CNR_BOK_PENALTY_EN  %d",
                  bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_PENALTY_EN)
        .FastLogD("  CNR_BOK_BLEND_EN    %d",
                  bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLEND_EN)
        .FastLogD("  CNR_BOK_PLT_T_EN    %d",
                  bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_PLT_T_EN)
        .FastLogD(
            "  CNR_BOK_ALPHA_TBL:\n"
            "    [% 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d\n"
            "     % 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d\n"
            "     % 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d\n"
            "     % 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d\n"
            "     % 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d\n"
            "     % 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d ]",
            bokehInfo->CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL00,
            bokehInfo->CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL01,
            bokehInfo->CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL02,
            bokehInfo->CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL03,
            bokehInfo->CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL04,
            bokehInfo->CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL05,
            bokehInfo->CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL06,
            bokehInfo->CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL07,
            bokehInfo->CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL08,
            bokehInfo->CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL09,
            bokehInfo->CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL10,
            bokehInfo->CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL11,
            bokehInfo->CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL12,
            bokehInfo->CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL13,
            bokehInfo->CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL14,
            bokehInfo->CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL15,
            bokehInfo->CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL16,
            bokehInfo->CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL17,
            bokehInfo->CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL18,
            bokehInfo->CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL19,
            bokehInfo->CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL20,
            bokehInfo->CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL21,
            bokehInfo->CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL22,
            bokehInfo->CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL23,
            bokehInfo->CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL24,
            bokehInfo->CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL25,
            bokehInfo->CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL26,
            bokehInfo->CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL27,
            bokehInfo->CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL28,
            bokehInfo->CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL29,
            bokehInfo->CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL30,
            bokehInfo->CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL31,
            bokehInfo->CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL32,
            bokehInfo->CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL33,
            bokehInfo->CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL34,
            bokehInfo->CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL35,
            bokehInfo->CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL36,
            bokehInfo->CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL37,
            bokehInfo->CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL38,
            bokehInfo->CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL39,
            bokehInfo->CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL40,
            bokehInfo->CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL41,
            bokehInfo->CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL42,
            bokehInfo->CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL43,
            bokehInfo->CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL44,
            bokehInfo->CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL45,
            bokehInfo->CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL46,
            bokehInfo->CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL47,
            bokehInfo->CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL48,
            bokehInfo->CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL49,
            bokehInfo->CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL50,
            bokehInfo->CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL51,
            bokehInfo->CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL52,
            bokehInfo->CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL53,
            bokehInfo->CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL54,
            bokehInfo->CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL55,
            bokehInfo->CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL56,
            bokehInfo->CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL57,
            bokehInfo->CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL58,
            bokehInfo->CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL59,
            bokehInfo->CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL60,
            bokehInfo->CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL61,
            bokehInfo->CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL62,
            bokehInfo->CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL63)
        .FastLogD(
            "  CNR_BOK_PLT_D_TBL:\n"
            "    [% 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d\n"
            "     % 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d ]",
            bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL00,
            bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL01,
            bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL02,
            bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL03,
            bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL04,
            bokehInfo->CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL05,
            bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL06,
            bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL07,
            bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL08,
            bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL09,
            bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL10,
            bokehInfo->CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL11,
            bokehInfo->CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL12,
            bokehInfo->CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL13,
            bokehInfo->CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL14,
            bokehInfo->CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL15)
        .FastLogD(
            "  CNR_BOK_PLT_S_TBL:\n"
            "    [% 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d\n"
            "     % 3d % 3d % 3d % 3d % 3d % 3d % 3d % 3d ]",
            bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL00,
            bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL01,
            bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL02,
            bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL03,
            bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL04,
            bokehInfo->CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL05,
            bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL06,
            bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL07,
            bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL08,
            bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL09,
            bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL10,
            bokehInfo->CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL11,
            bokehInfo->CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL12,
            bokehInfo->CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL13,
            bokehInfo->CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL14,
            bokehInfo->CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL15)
        .FastLogD("%s", "---------------------------------------");
  }
#endif
  logger.print();
}

void HW_BOKEHTuning::_loadValuesFromDocument(const _JSON_TYPE &bokehValues) {
  for (auto &tuning : bokehValues) {
    int strength = 0;
    for (int s = 0; s < StereoHAL::TOTAL_BOKEH_STRENGTH; s++) {
      if (tuning[VALUE_KEY_PARAMETERS][QUERY_KEY_HWBOKEH_STRENTH] ==
          QUERY_KEY_BOKEH_STRENTH_NAMES[s]) {
        strength = s;
        break;
      }
    }

    if (__bokehMap.find(strength) == __bokehMap.end()) {
      MY_LOGE("Unkown strength %d", strength);
      continue;
    }

    HW_BOKEH_TUN_T *bokehInfo = __bokehMap[strength];
    const _JSON_TYPE &tuningValues = tuning[VALUE_KEY_VALUES];
#if ISP_EP_BYPASS_BEFORE_MMIT
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MUL =
        _getInt(tuningValues, "CNR_BOK_BLUR_MUL");
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_SHIFT =
        _getInt(tuningValues, "CNR_BOK_BLUR_SHIFT");
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_OFFSET =
        _getInt(tuningValues, "CNR_BOK_BLUR_OFFSET");
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLUR_MAX =
        _getInt(tuningValues, "CNR_BOK_BLUR_MAX");
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_BLEND_EN =
        _getInt(tuningValues, "CNR_BOK_BLEND_EN");
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_PENALTY_EN =
        _getInt(tuningValues, "CNR_BOK_PENALTY_EN");
    bokehInfo->CNR_BOK_TUN.bits.CNR_BOK_PLT_T_EN =
        _getInt(tuningValues, "CNR_BOK_PLT_T_EN");
#endif
    // CNR_BOK_A_TBL
    _loadAlphaTbl(tuningValues, *bokehInfo);
    // CNR_BOK_PLT_D_TBL
    _loadPltDTbl(tuningValues, *bokehInfo);
    // CNR_BOK_PLT_S_TBL
    _loadPltSTbl(tuningValues, *bokehInfo);
  }
}

  void HW_BOKEHTuning::_loadAlphaTbl(const _JSON_TYPE &jsonObj,
                                   HW_BOKEH_TUN_T &value) {
  const char *TBL_NAME = "CNR_BOK_A_TBL";
  bool isFromArray = false;
  if (jsonObj.hasMember(TBL_NAME)) {
    const _JSON_TYPE &tuningValues = jsonObj[TBL_NAME];
    if (tuningValues.isArray() && tuningValues.size() == 64) {
      std::vector<int> values = tuningValues.get<std::vector<int>>();
#if ISP_EP_BYPASS_BEFORE_MMIT
      value.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL00 = values[0];
      value.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL01 = values[1];
      value.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL02 = values[2];
      value.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL03 = values[3];
      value.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL04 = values[4];
      value.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL05 = values[5];
      value.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL06 = values[6];
      value.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL07 = values[7];
      value.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL08 = values[8];
      value.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL09 = values[9];
      value.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL10 = values[10];
      value.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL11 = values[11];
      value.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL12 = values[12];
      value.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL13 = values[13];
      value.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL14 = values[14];
      value.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL15 = values[15];
      value.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL16 = values[16];
      value.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL17 = values[17];
      value.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL18 = values[18];
      value.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL19 = values[19];
      value.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL20 = values[20];
      value.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL21 = values[21];
      value.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL22 = values[22];
      value.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL23 = values[23];
      value.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL24 = values[24];
      value.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL25 = values[25];
      value.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL26 = values[26];
      value.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL27 = values[27];
      value.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL28 = values[28];
      value.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL29 = values[29];
      value.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL30 = values[30];
      value.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL31 = values[31];
      value.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL32 = values[32];
      value.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL33 = values[33];
      value.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL34 = values[34];
      value.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL35 = values[35];
      value.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL36 = values[36];
      value.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL37 = values[37];
      value.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL38 = values[38];
      value.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL39 = values[39];
      value.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL40 = values[40];
      value.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL41 = values[41];
      value.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL42 = values[42];
      value.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL43 = values[43];
      value.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL44 = values[44];
      value.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL45 = values[45];
      value.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL46 = values[46];
      value.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL47 = values[47];
      value.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL48 = values[48];
      value.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL49 = values[49];
      value.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL50 = values[50];
      value.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL51 = values[51];
      value.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL52 = values[52];
      value.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL53 = values[53];
      value.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL54 = values[54];
      value.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL55 = values[55];
      value.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL56 = values[56];
      value.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL57 = values[57];
      value.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL58 = values[58];
      value.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL59 = values[59];
      value.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL60 = values[60];
      value.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL61 = values[61];
      value.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL62 = values[62];
      value.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL63 = values[63];
#endif
      isFromArray = true;
    }
  }
#if ISP_EP_BYPASS_BEFORE_MMIT
  if (!isFromArray) {
    value.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL00 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL00");
    value.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL01 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL01");
    value.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL02 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL02");
    value.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL03 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL03");
    value.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL04 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL04");
    value.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL05 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL05");
    value.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL06 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL06");
    value.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL07 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL07");
    value.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL08 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL08");
    value.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL09 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL09");
    value.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL10 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL10");
    value.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL11 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL11");
    value.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL12 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL12");
    value.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL13 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL13");
    value.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL14 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL14");
    value.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL15 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL15");
    value.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL16 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL16");
    value.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL17 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL17");
    value.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL18 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL18");
    value.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL19 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL19");
    value.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL20 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL20");
    value.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL21 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL21");
    value.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL22 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL22");
    value.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL23 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL23");
    value.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL24 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL24");
    value.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL25 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL25");
    value.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL26 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL26");
    value.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL27 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL27");
    value.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL28 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL28");
    value.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL29 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL29");
    value.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL30 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL30");
    value.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL31 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL31");
    value.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL32 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL32");
    value.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL33 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL33");
    value.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL34 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL34");
    value.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL35 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL35");
    value.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL36 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL36");
    value.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL37 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL37");
    value.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL38 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL38");
    value.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL39 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL39");
    value.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL40 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL40");
    value.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL41 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL41");
    value.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL42 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL42");
    value.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL43 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL43");
    value.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL44 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL44");
    value.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL45 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL45");
    value.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL46 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL46");
    value.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL47 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL47");
    value.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL48 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL48");
    value.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL49 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL49");
    value.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL50 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL50");
    value.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL51 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL51");
    value.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL52 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL52");
    value.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL53 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL53");
    value.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL54 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL54");
    value.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL55 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL55");
    value.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL56 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL56");
    value.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL57 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL57");
    value.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL58 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL58");
    value.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL59 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL59");
    value.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL60 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL60");
    value.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL61 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL61");
    value.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL62 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL62");
    value.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL63 =
        _getInt(jsonObj, "CNR_BOK_ALPHA_TBL63");
  }
#endif
}

void HW_BOKEHTuning::_loadPltDTbl(const _JSON_TYPE &/*jsonObj*/,
                                  HW_BOKEH_TUN_T &/*value*/) {
#if ISP_EP_BYPASS_BEFORE_MMIT
  const char *TBL_NAME = "CNR_BOK_PLT_D_TBL";
  bool isFromArray = false;
  if (jsonObj.hasMember(TBL_NAME)) {
    const _JSON_TYPE &tuningValues = jsonObj[TBL_NAME];
    if (tuningValues.isArray() && tuningValues.size() == 16) {
      std::vector<int> values = tuningValues.get<std::vector<int>>();
      value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL00 = values[0];
      value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL01 = values[1];
      value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL02 = values[2];
      value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL03 = values[3];
      value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL04 = values[4];
      value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL05 = values[5];
      value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL06 = values[6];
      value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL07 = values[7];
      value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL08 = values[8];
      value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL09 = values[9];
      value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL10 = values[10];
      value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL11 = values[11];
      value.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL12 = values[12];
      value.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL13 = values[13];
      value.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL14 = values[14];
      value.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL15 = values[15];
      isFromArray = true;
    }
  }

  if (!isFromArray) {
    value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL00 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL00");
    value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL01 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL01");
    value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL02 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL02");
    value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL03 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL03");
    value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL04 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL04");
    value.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL05 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL05");
    value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL06 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL06");
    value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL07 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL07");
    value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL08 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL08");
    value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL09 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL09");
    value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL10 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL10");
    value.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL11 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL11");
    value.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL12 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL12");
    value.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL13 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL13");
    value.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL14 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL14");
    value.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL15 =
        _getInt(jsonObj, "CNR_BOK_PLT_D_TBL15");
  }
#endif
}

void HW_BOKEHTuning::_loadPltSTbl(const _JSON_TYPE &/*jsonObj*/,
                                  HW_BOKEH_TUN_T &/*value*/) {
#if ISP_EP_BYPASS_BEFORE_MMIT
  const char *TBL_NAME = "CNR_BOK_PLT_S_TBL";
  bool isFromArray = false;
  if (jsonObj.hasMember(TBL_NAME)) {
    const _JSON_TYPE &tuningValues = jsonObj[TBL_NAME];
    if (tuningValues.isArray() && tuningValues.size() == 16) {
      std::vector<int> values = tuningValues.get<std::vector<int>>();
      value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL00 = values[0];
      value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL01 = values[1];
      value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL02 = values[2];
      value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL03 = values[3];
      value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL04 = values[4];
      value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL05 = values[5];
      value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL06 = values[6];
      value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL07 = values[7];
      value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL08 = values[8];
      value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL09 = values[9];
      value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL10 = values[10];
      value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL11 = values[11];
      value.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL12 = values[12];
      value.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL13 = values[13];
      value.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL14 = values[14];
      value.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL15 = values[15];
      isFromArray = true;
    }
  }

  if (!isFromArray) {
    value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL00 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL00");
    value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL01 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL01");
    value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL02 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL02");
    value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL03 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL03");
    value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL04 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL04");
    value.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL05 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL05");
    value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL06 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL06");
    value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL07 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL07");
    value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL08 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL08");
    value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL09 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL09");
    value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL10 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL10");
    value.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL11 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL11");
    value.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL12 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL12");
    value.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL13 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL13");
    value.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL14 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL14");
    value.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL15 =
        _getInt(jsonObj, "CNR_BOK_PLT_S_TBL15");
  }
#endif
}
