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
#define LOG_TAG "StereoTuningProvider_DVP_CTRL"

#include "internal/hw_dpe_dvp_ctrl_tuning.h"

#include <algorithm>
#include <string>

#include "mtkcam-interfaces/utils/std/ULog.h"
#include "internal/DPE_Config.h"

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

HW_DPE_DVP_CTRL_Tuning::~HW_DPE_DVP_CTRL_Tuning() {
  for (auto& t : __tuningMap) {
    if (t.second) {
      delete t.second;
    }
  }
}

bool HW_DPE_DVP_CTRL_Tuning::retrieveTuningParams(
    StereoHAL::TuningQuery_T& query) {
  DPE_Config* dst = reinterpret_cast<DPE_Config*>(
      query.results[StereoHAL::STEREO_TUNING_NAME[StereoHAL::E_TUNING_HW_DPE]]);

  if (NULL == dst) {
    MY_LOGE("Cannot get target");
    return false;
  }

  DVP_Settings* src = NULL;
  StereoHAL::ENUM_STEREO_SCENARIO scenario =
      static_cast<StereoHAL::ENUM_STEREO_SCENARIO>(
          query.intParams[QUERY_KEY_SCENARIO]);
  if (StereoHAL::eSTEREO_SCENARIO_PREVIEW == scenario &&
      __tuningMap.find(QUERY_KEY_PREVIEW) != __tuningMap.end()) {
    src = __tuningMap[QUERY_KEY_PREVIEW];
  } else if (StereoHAL::eSTEREO_SCENARIO_RECORD == scenario &&
             (__tuningMap.find(QUERY_KEY_RECORD) != __tuningMap.end() ||
              __tuningMap.find(QUERY_KEY_PREVIEW) != __tuningMap.end())) {
    if (__tuningMap.find(QUERY_KEY_RECORD) != __tuningMap.end()) {
      src = __tuningMap[QUERY_KEY_RECORD];
    } else {
      src = __tuningMap[QUERY_KEY_PREVIEW];
    }
  } else {
    src = __tuningMap.begin()->second;
  }

  if (NULL == src) {
    MY_LOGE("Cannot get source");
    return false;
  }

  ::memcpy(&(dst->Dpe_DVPSettings), src, sizeof(DVP_Settings));
  return true;
}

void HW_DPE_DVP_CTRL_Tuning::_initFrameSize(
    DVP_Settings* setting,
    StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  StereoHAL::StereoArea area;
  NSCam::MSize contentSize = area.contentSize();
  setting->frm_width   = contentSize.w;
  setting->frm_height  = contentSize.h;
  setting->eng_width   = contentSize.w;
  setting->eng_height  = contentSize.h;
  setting->eng_start_x = area.startPt.x;
  setting->eng_start_y = area.startPt.y;
}

void HW_DPE_DVP_CTRL_Tuning::_initDefaultValues() {
  static_assert(sizeof(REG_DVP_CORE_CFG) == sizeof(DVP_CORE_CFG),
                "REG_DVP_CORE_CFG Size is incorrect");
  DVP_Settings* tuningBuffer = new DVP_Settings();

  if (0 == StereoSettingProvider::getSensorRelativePosition()) {
    tuningBuffer->mainEyeSel = LEFT;
  } else {
    tuningBuffer->mainEyeSel = RIGHT;
  }

  tuningBuffer->Y_only = 0;

  _initFrameSize(tuningBuffer, StereoHAL::eSTEREO_SCENARIO_PREVIEW);

  tuningBuffer->SubModule_EN.asf_crm_en       = 1;
  tuningBuffer->SubModule_EN.asf_rm_en        = 1;
  tuningBuffer->SubModule_EN.asf_rd_en        = 1;
  tuningBuffer->SubModule_EN.asf_hf_en        = 1;
  tuningBuffer->SubModule_EN.wmf_hf_en        = 0;
  tuningBuffer->SubModule_EN.wmf_filt_en      = 0;
  tuningBuffer->SubModule_EN.asf_hf_rounds    = 2;
  tuningBuffer->SubModule_EN.asf_nb_rounds    = 2;
  tuningBuffer->SubModule_EN.wmf_filt_rounds  = 1;
  tuningBuffer->SubModule_EN.asf_recursive_en = 1;
  tuningBuffer->SubModule_EN.asf_conf_en      = 1;
  tuningBuffer->SubModule_EN.asf_depth_mode   = 0;

  REG_DVP_CORE_CFG config;
  config.DVP_CORE_00.Bits.c_asf_thd_y                  = 10;
  config.DVP_CORE_00.Bits.c_asf_thd_cbcr               = 4;
  config.DVP_CORE_00.Bits.c_asf_radius_y               = 15;
  config.DVP_CORE_00.Bits.c_asf_radius_x               = 31;
  config.DVP_CORE_01.Bits.c_stage1_lut_0               = 8;
  config.DVP_CORE_01.Bits.c_stage1_lut_1               = 8;
  config.DVP_CORE_01.Bits.c_stage1_lut_2               = 8;
  config.DVP_CORE_01.Bits.c_stage1_lut_3               = 8;
  config.DVP_CORE_02.Bits.c_stage1_lut_4               = 8;
  config.DVP_CORE_02.Bits.c_stage1_lut_5               = 4;
  config.DVP_CORE_02.Bits.c_stage1_lut_6               = 4;
  config.DVP_CORE_02.Bits.c_stage1_lut_7               = 4;
  config.DVP_CORE_03.Bits.c_stage2_lut_0               = 6;
  config.DVP_CORE_03.Bits.c_stage2_lut_1               = 6;
  config.DVP_CORE_03.Bits.c_stage2_lut_2               = 6;
  config.DVP_CORE_03.Bits.c_stage2_lut_3               = 6;
  config.DVP_CORE_04.Bits.c_stage2_lut_4               = 6;
  config.DVP_CORE_04.Bits.c_stage2_lut_5               = 9;
  config.DVP_CORE_04.Bits.c_stage2_lut_6               = 9;
  config.DVP_CORE_04.Bits.c_stage2_lut_7               = 9;
  config.DVP_CORE_05.Bits.c_stage3_r1                  = 5;
  config.DVP_CORE_05.Bits.c_stage3_r2                  = 1;
  config.DVP_CORE_05.Bits.c_stage3_r3                  = 0;
  config.DVP_CORE_05.Bits.c_stage3_r4                  = 0;
  config.DVP_CORE_06.Bits.c_stage3_r5                  = 0;
  config.DVP_CORE_06.Bits.c_stage3_r6                  = 0;
  config.DVP_CORE_06.Bits.c_stage3_r7                  = 0;
  config.DVP_CORE_06.Bits.c_stage3_r8                  = 0;
  config.DVP_CORE_07.Bits.c_stage3_r9                  = 0;
  config.DVP_CORE_07.Bits.c_stage3_r10                 = 0;
  config.DVP_CORE_07.Bits.c_stage3_thin_en             = 1;
  config.DVP_CORE_07.Bits.c_stage3_thd_thin            = 1;
  config.DVP_CORE_08.Bits.c_wmf_wgt_lut_0              = 255;
  config.DVP_CORE_08.Bits.c_wmf_wgt_lut_1              = 215;
  config.DVP_CORE_08.Bits.c_wmf_wgt_lut_2              = 182;
  config.DVP_CORE_08.Bits.c_wmf_wgt_lut_3              = 154;
  config.DVP_CORE_09.Bits.c_wmf_wgt_lut_4              = 130;
  config.DVP_CORE_09.Bits.c_wmf_wgt_lut_5              = 110;
  config.DVP_CORE_09.Bits.c_wmf_wgt_lut_6              = 93;
  config.DVP_CORE_09.Bits.c_wmf_wgt_lut_7              = 79;
  config.DVP_CORE_10.Bits.c_wmf_wgt_lut_8              = 67;
  config.DVP_CORE_10.Bits.c_wmf_wgt_lut_9              = 56;
  config.DVP_CORE_10.Bits.c_wmf_wgt_lut_10             = 48;
  config.DVP_CORE_10.Bits.c_wmf_wgt_lut_11             = 40;
  config.DVP_CORE_11.Bits.c_wmf_wgt_lut_12             = 34;
  config.DVP_CORE_11.Bits.c_wmf_wgt_lut_13             = 29;
  config.DVP_CORE_11.Bits.c_wmf_wgt_lut_14             = 24;
  config.DVP_CORE_11.Bits.c_wmf_wgt_lut_15             = 20;
  config.DVP_CORE_12.Bits.c_wmf_wgt_lut_16             = 17;
  config.DVP_CORE_12.Bits.c_wmf_wgt_lut_17             = 12;
  config.DVP_CORE_12.Bits.c_wmf_wgt_lut_18             = 9;
  config.DVP_CORE_12.Bits.c_wmf_wgt_lut_19             = 6;
  config.DVP_CORE_13.Bits.c_wmf_wgt_lut_20             = 4;
  config.DVP_CORE_13.Bits.c_wmf_wgt_lut_21             = 3;
  config.DVP_CORE_13.Bits.c_wmf_wgt_lut_22             = 2;
  config.DVP_CORE_13.Bits.c_wmf_wgt_lut_23             = 1;
  config.DVP_CORE_14.Bits.c_wmf_wgt_lut_24             = 1;
  config.DVP_CORE_15.Bits.c_stage3_mode_r1             = 0;
  config.DVP_CORE_15.Bits.c_stage3_mode_r2             = 0;
  config.DVP_CORE_15.Bits.c_stage3_mode_r3             = 1;
  config.DVP_CORE_15.Bits.c_stage3_mode_r4             = 1;
  config.DVP_CORE_15.Bits.c_stage3_mode_r5             = 7;
  config.DVP_CORE_15.Bits.c_stage3_mode_r6             = 7;
  config.DVP_CORE_15.Bits.c_stage3_mode_r7             = 0;
  config.DVP_CORE_15.Bits.c_stage3_mode_r8             = 0;
  config.DVP_CORE_15.Bits.c_stage3_mode_r9             = 0;
  config.DVP_CORE_15.Bits.c_stage3_mode_r10            = 0;
  config.DVP_CORE_16.Bits.c_crm_tpd_en                 = 1;
  config.DVP_CORE_16.Bits.c_crm_tpd_pass_cnt_line      = 4;
  config.DVP_CORE_16.Bits.c_crm_tpd_tolerance_plane    = 1;
  config.DVP_CORE_16.Bits.c_crm_tpd_dx_sft_for_dydx_th = 0;
  config.DVP_CORE_16.Bits.c_crm_tpd_dx_mul_for_dydx_th = 1;
  config.DVP_CORE_16.Bits.c_crm_tpd_dy_th_lowerbound   = 2;
  config.DVP_CORE_16.Bits.c_crm_tpd_luma_mul_for_dy_th = 1;

  ::memcpy(&(tuningBuffer->TuningBuf_CORE), &config, sizeof(REG_DVP_CORE_CFG));

  __tuningMap[QUERY_KEY_PREVIEW] = tuningBuffer;
}

void HW_DPE_DVP_CTRL_Tuning::log(FastLogger& logger, bool inJSON) {
  if (inJSON) {
    return StereoTuningBase::log(logger, inJSON);
  }

  logger.FastLogD("%s", "===== DVP CTRL Parameters =====");
  for (auto& tuning : __tuningMap) {
    DVP_Settings* tuningBuffer = tuning.second;
    REG_DVP_CORE_CFG config;
    ::memcpy(&config, &(tuningBuffer->TuningBuf_CORE),
             sizeof(REG_DVP_CORE_CFG));

    logger.FastLogD("Scenario              %s", tuning.first.c_str())
        .FastLogD("mainEyeSel            %d", tuningBuffer->mainEyeSel)
        .FastLogD("Y_only                %d", tuningBuffer->Y_only)
        .FastLogD("frm_width             %d", tuningBuffer->frm_width)
        .FastLogD("frm_height            %d", tuningBuffer->frm_height)
        .FastLogD("eng_start_x           %d", tuningBuffer->eng_start_x)
        .FastLogD("eng_start_y           %d", tuningBuffer->eng_start_y)
        .FastLogD("eng_width             %d", tuningBuffer->eng_width)
        .FastLogD("eng_height            %d", tuningBuffer->eng_height)
        .FastLogD("SubModule_EN.asf_crm_en       %d",
                  tuningBuffer->SubModule_EN.asf_crm_en)
        .FastLogD("SubModule_EN.asf_rm_en        %d",
                  tuningBuffer->SubModule_EN.asf_rm_en)
        .FastLogD("SubModule_EN.asf_rd_en        %d",
                  tuningBuffer->SubModule_EN.asf_rd_en)
        .FastLogD("SubModule_EN.asf_hf_en        %d",
                  tuningBuffer->SubModule_EN.asf_hf_en)
        .FastLogD("SubModule_EN.wmf_hf_en        %d",
                  tuningBuffer->SubModule_EN.wmf_hf_en)
        .FastLogD("SubModule_EN.wmf_filt_en      %d",
                  tuningBuffer->SubModule_EN.wmf_filt_en)
        .FastLogD("SubModule_EN.asf_hf_rounds    %d",
                  tuningBuffer->SubModule_EN.asf_hf_rounds)
        .FastLogD("SubModule_EN.asf_nb_rounds    %d",
                  tuningBuffer->SubModule_EN.asf_nb_rounds)
        .FastLogD("SubModule_EN.wmf_filt_rounds  %d",
                  tuningBuffer->SubModule_EN.wmf_filt_rounds)
        .FastLogD("SubModule_EN.asf_recursive_en %d",
                  tuningBuffer->SubModule_EN.asf_recursive_en)
        .FastLogD("SubModule_EN.asf_conf_en %d",
                  tuningBuffer->SubModule_EN.asf_conf_en)
        .FastLogD("SubModule_EN.asf_depth_mode %d",
                  tuningBuffer->SubModule_EN.asf_depth_mode)
        .FastLogD("c_asf_thd_y                   %d",
                  config.DVP_CORE_00.Bits.c_asf_thd_y)
        .FastLogD("c_asf_thd_cbcr                %d",
                  config.DVP_CORE_00.Bits.c_asf_thd_cbcr)
        .FastLogD("c_asf_radius_y                %d",
                  config.DVP_CORE_00.Bits.c_asf_radius_y)
        .FastLogD("c_asf_radius_x                %d",
                  config.DVP_CORE_00.Bits.c_asf_radius_x)
        .FastLogD(
            "c_stage1_lut(8)               [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % "
            "3d, % 3d]",
            config.DVP_CORE_01.Bits.c_stage1_lut_0,
            config.DVP_CORE_01.Bits.c_stage1_lut_1,
            config.DVP_CORE_01.Bits.c_stage1_lut_2,
            config.DVP_CORE_01.Bits.c_stage1_lut_3,
            config.DVP_CORE_02.Bits.c_stage1_lut_4,
            config.DVP_CORE_02.Bits.c_stage1_lut_5,
            config.DVP_CORE_02.Bits.c_stage1_lut_6,
            config.DVP_CORE_02.Bits.c_stage1_lut_7)
        .FastLogD(
            "c_stage2_lut(8)               [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d, % 3d]",
            config.DVP_CORE_03.Bits.c_stage2_lut_0,
            config.DVP_CORE_03.Bits.c_stage2_lut_1,
            config.DVP_CORE_03.Bits.c_stage2_lut_2,
            config.DVP_CORE_03.Bits.c_stage2_lut_3,
            config.DVP_CORE_04.Bits.c_stage2_lut_4,
            config.DVP_CORE_04.Bits.c_stage2_lut_5,
            config.DVP_CORE_04.Bits.c_stage2_lut_6,
            config.DVP_CORE_04.Bits.c_stage2_lut_7)
        .FastLogD(
            "c_stage3(10)                  [% 3d, % 3d, % 3d, % 3d, % 3d, % "
            "3d, % 3d, % 3d, % 3d, % 3d]",
            config.DVP_CORE_05.Bits.c_stage3_r1,
            config.DVP_CORE_05.Bits.c_stage3_r2,
            config.DVP_CORE_05.Bits.c_stage3_r3,
            config.DVP_CORE_05.Bits.c_stage3_r4,
            config.DVP_CORE_06.Bits.c_stage3_r5,
            config.DVP_CORE_06.Bits.c_stage3_r6,
            config.DVP_CORE_06.Bits.c_stage3_r7,
            config.DVP_CORE_06.Bits.c_stage3_r8,
            config.DVP_CORE_07.Bits.c_stage3_r9,
            config.DVP_CORE_07.Bits.c_stage3_r10)
        .FastLogD("c_stage3_thin_en              %d",
                  config.DVP_CORE_07.Bits.c_stage3_thin_en)
        .FastLogD("c_stage3_thd_thin             %d",
                  config.DVP_CORE_07.Bits.c_stage3_thd_thin)
        .FastLogD(
            "c_wmf_wgt_lut[0-7]            [% 3d, % 3d, % 3d, % 3d, "
                                           "% 3d, % 3d, % 3d, % 3d]",
            config.DVP_CORE_08.Bits.c_wmf_wgt_lut_0,
            config.DVP_CORE_08.Bits.c_wmf_wgt_lut_1,
            config.DVP_CORE_08.Bits.c_wmf_wgt_lut_2,
            config.DVP_CORE_08.Bits.c_wmf_wgt_lut_3,
            config.DVP_CORE_09.Bits.c_wmf_wgt_lut_4,
            config.DVP_CORE_09.Bits.c_wmf_wgt_lut_5,
            config.DVP_CORE_09.Bits.c_wmf_wgt_lut_6,
            config.DVP_CORE_09.Bits.c_wmf_wgt_lut_7)
        .FastLogD(
            "c_wmf_wgt_lut[8-15]           [% 3d, % 3d, % 3d, % 3d, "
                                           "% 3d, % 3d, % 3d, % 3d]",
            config.DVP_CORE_10.Bits.c_wmf_wgt_lut_8,
            config.DVP_CORE_10.Bits.c_wmf_wgt_lut_9,
            config.DVP_CORE_10.Bits.c_wmf_wgt_lut_10,
            config.DVP_CORE_10.Bits.c_wmf_wgt_lut_11,
            config.DVP_CORE_11.Bits.c_wmf_wgt_lut_12,
            config.DVP_CORE_11.Bits.c_wmf_wgt_lut_13,
            config.DVP_CORE_11.Bits.c_wmf_wgt_lut_14,
            config.DVP_CORE_11.Bits.c_wmf_wgt_lut_15)
        .FastLogD(
            "c_wmf_wgt_lut[16-24]          [% 3d, % 3d, % 3d, % 3d, "
                                           "% 3d, % 3d, % 3d, % 3d, % 3d]",
            config.DVP_CORE_12.Bits.c_wmf_wgt_lut_16,
            config.DVP_CORE_12.Bits.c_wmf_wgt_lut_17,
            config.DVP_CORE_12.Bits.c_wmf_wgt_lut_18,
            config.DVP_CORE_12.Bits.c_wmf_wgt_lut_19,
            config.DVP_CORE_13.Bits.c_wmf_wgt_lut_20,
            config.DVP_CORE_13.Bits.c_wmf_wgt_lut_21,
            config.DVP_CORE_13.Bits.c_wmf_wgt_lut_22,
            config.DVP_CORE_13.Bits.c_wmf_wgt_lut_23,
            config.DVP_CORE_14.Bits.c_wmf_wgt_lut_24)
        .FastLogD(
            "c_stage3_mode(10)             [% 3d, % 3d, % 3d, % 3d, % 3d, "
                                           "% 3d, % 3d, % 3d, % 3d, % 3d]",
            config.DVP_CORE_15.Bits.c_stage3_mode_r1,
            config.DVP_CORE_15.Bits.c_stage3_mode_r2,
            config.DVP_CORE_15.Bits.c_stage3_mode_r3,
            config.DVP_CORE_15.Bits.c_stage3_mode_r4,
            config.DVP_CORE_15.Bits.c_stage3_mode_r5,
            config.DVP_CORE_15.Bits.c_stage3_mode_r6,
            config.DVP_CORE_15.Bits.c_stage3_mode_r7,
            config.DVP_CORE_15.Bits.c_stage3_mode_r8,
            config.DVP_CORE_15.Bits.c_stage3_mode_r9,
            config.DVP_CORE_15.Bits.c_stage3_mode_r10)
        .FastLogD("c_crm_tpd_en                  %d",
                  config.DVP_CORE_16.Bits.c_crm_tpd_en)
        .FastLogD("c_crm_tpd_pass_cnt_line       %d",
                  config.DVP_CORE_16.Bits.c_crm_tpd_pass_cnt_line)
        .FastLogD("c_crm_tpd_tolerance_plane     %d",
                  config.DVP_CORE_16.Bits.c_crm_tpd_tolerance_plane)
        .FastLogD("c_crm_tpd_dx_sft_for_dydx_th  %d",
                  config.DVP_CORE_16.Bits.c_crm_tpd_dx_sft_for_dydx_th)
        .FastLogD("c_crm_tpd_dx_mul_for_dydx_th  %d",
                  config.DVP_CORE_16.Bits.c_crm_tpd_dx_mul_for_dydx_th)
        .FastLogD("c_crm_tpd_dy_th_lowerbound    %d",
                  config.DVP_CORE_16.Bits.c_crm_tpd_dy_th_lowerbound)
        .FastLogD("c_crm_tpd_luma_mul_for_dy_th  %d",
                  config.DVP_CORE_16.Bits.c_crm_tpd_luma_mul_for_dy_th)
        .FastLogD("%s", "-------------------------------");
  }
  logger.print();
}

void HW_DPE_DVP_CTRL_Tuning::_loadValuesFromDocument(
    const _JSON_TYPE& dpeValues) {
  for (auto& tuning : dpeValues) {
    DVP_Settings* tuningBuffer = NULL;
    std::string scenarioKey = tuning[VALUE_KEY_PARAMETERS][QUERY_KEY_SCENARIO];
    if (__tuningMap.find(scenarioKey) == __tuningMap.end()) {
      tuningBuffer = new DVP_Settings();
      __tuningMap[scenarioKey] = tuningBuffer;
    } else {
      tuningBuffer = __tuningMap[scenarioKey];
    }

    StereoHAL::ENUM_STEREO_SCENARIO scenario =
        StereoHAL::eSTEREO_SCENARIO_PREVIEW;
    std::transform(scenarioKey.begin(), scenarioKey.end(), scenarioKey.begin(),
                   ::tolower);
    if (std::string::npos != scenarioKey.find("cap")) {
      scenario = StereoHAL::eSTEREO_SCENARIO_CAPTURE;
    } else if (std::string::npos != scenarioKey.find("record") ||
               std::string::npos != scenarioKey.find("video")) {
      scenario = StereoHAL::eSTEREO_SCENARIO_RECORD;
    }

    const _JSON_TYPE& tuningValues = tuning[VALUE_KEY_VALUES];
    if (MtkcamJSONData::HasMember(tuningValues, "mainEyeSel")) {
      tuningBuffer->mainEyeSel =
          static_cast<DPE_MAINEYE_SEL>(_getInt(tuningValues, "mainEyeSel"));
    } else {
      if (0 == StereoSettingProvider::getSensorRelativePosition()) {
        tuningBuffer->mainEyeSel = LEFT;
      } else {
        tuningBuffer->mainEyeSel = RIGHT;
      }
    }

    tuningBuffer->Y_only = _getInt(tuningValues, "Y_only");

    tuningBuffer->SubModule_EN.asf_crm_en = _getInt(tuningValues, "asf_crm_en");
    tuningBuffer->SubModule_EN.asf_rm_en = _getInt(tuningValues, "asf_rm_en");
    tuningBuffer->SubModule_EN.asf_rd_en = _getInt(tuningValues, "asf_rd_en");
    tuningBuffer->SubModule_EN.asf_hf_en = _getInt(tuningValues, "asf_hf_en");
    tuningBuffer->SubModule_EN.wmf_hf_en = _getInt(tuningValues, "wmf_hf_en");
    tuningBuffer->SubModule_EN.wmf_filt_en =
        _getInt(tuningValues, "wmf_filt_en");
    tuningBuffer->SubModule_EN.asf_hf_rounds =
        _getInt(tuningValues, "asf_hf_rounds");
    tuningBuffer->SubModule_EN.asf_nb_rounds =
        _getInt(tuningValues, "asf_nb_rounds");
    tuningBuffer->SubModule_EN.wmf_filt_rounds =
        _getInt(tuningValues, "wmf_filt_rounds");
    tuningBuffer->SubModule_EN.asf_recursive_en =
        _getInt(tuningValues, "asf_recursive_en");
    tuningBuffer->SubModule_EN.asf_conf_en =
        _getInt(tuningValues, "asf_conf_en");
    tuningBuffer->SubModule_EN.asf_depth_mode =
        _getInt(tuningValues, "asf_depth_mode");

    _initFrameSize(tuningBuffer, scenario);
    _getValue(tuningValues, "frm_width", tuningBuffer->frm_width);
    _getValue(tuningValues, "frm_height", tuningBuffer->frm_height);
    _getValue(tuningValues, "eng_start_x", tuningBuffer->eng_start_x);
    _getValue(tuningValues, "eng_start_y", tuningBuffer->eng_start_y);
    _getValue(tuningValues, "eng_width", tuningBuffer->eng_width);
    _getValue(tuningValues, "eng_height", tuningBuffer->eng_height);

    REG_DVP_CORE_CFG config;
    config.DVP_CORE_00.Bits.c_asf_thd_y = _getInt(tuningValues, "c_asf_thd_y");
    config.DVP_CORE_00.Bits.c_asf_thd_cbcr =
        _getInt(tuningValues, "c_asf_thd_cbcr");
    config.DVP_CORE_00.Bits.c_asf_radius_y =
        _getInt(tuningValues, "c_asf_radius_y");
    config.DVP_CORE_00.Bits.c_asf_radius_x =
        _getInt(tuningValues, "c_asf_radius_x");
    if (_checkArrayAndSize(tuningValues, "c_stage1_lut", 8)) {
      const _JSON_TYPE& arrayValue = tuningValues["c_stage1_lut"];
      config.DVP_CORE_01.Bits.c_stage1_lut_0 = arrayValue[0];
      config.DVP_CORE_01.Bits.c_stage1_lut_1 = arrayValue[1];
      config.DVP_CORE_01.Bits.c_stage1_lut_2 = arrayValue[2];
      config.DVP_CORE_01.Bits.c_stage1_lut_3 = arrayValue[3];
      config.DVP_CORE_02.Bits.c_stage1_lut_4 = arrayValue[4];
      config.DVP_CORE_02.Bits.c_stage1_lut_5 = arrayValue[5];
      config.DVP_CORE_02.Bits.c_stage1_lut_6 = arrayValue[6];
      config.DVP_CORE_02.Bits.c_stage1_lut_7 = arrayValue[7];
    } else {
      config.DVP_CORE_01.Bits.c_stage1_lut_0 =
          _getInt(tuningValues, "c_stage1_lut_0");
      config.DVP_CORE_01.Bits.c_stage1_lut_1 =
          _getInt(tuningValues, "c_stage1_lut_1");
      config.DVP_CORE_01.Bits.c_stage1_lut_2 =
          _getInt(tuningValues, "c_stage1_lut_2");
      config.DVP_CORE_01.Bits.c_stage1_lut_3 =
          _getInt(tuningValues, "c_stage1_lut_3");
      config.DVP_CORE_02.Bits.c_stage1_lut_4 =
          _getInt(tuningValues, "c_stage1_lut_4");
      config.DVP_CORE_02.Bits.c_stage1_lut_5 =
          _getInt(tuningValues, "c_stage1_lut_5");
      config.DVP_CORE_02.Bits.c_stage1_lut_6 =
          _getInt(tuningValues, "c_stage1_lut_6");
      config.DVP_CORE_02.Bits.c_stage1_lut_7 =
          _getInt(tuningValues, "c_stage1_lut_7");
    }

    if (_checkArrayAndSize(tuningValues, "c_stage2_lut", 8)) {
      const _JSON_TYPE& arrayValue = tuningValues["c_stage2_lut"];
      config.DVP_CORE_03.Bits.c_stage2_lut_0 = arrayValue[0];
      config.DVP_CORE_03.Bits.c_stage2_lut_1 = arrayValue[1];
      config.DVP_CORE_03.Bits.c_stage2_lut_2 = arrayValue[2];
      config.DVP_CORE_03.Bits.c_stage2_lut_3 = arrayValue[3];
      config.DVP_CORE_04.Bits.c_stage2_lut_4 = arrayValue[4];
      config.DVP_CORE_04.Bits.c_stage2_lut_5 = arrayValue[5];
      config.DVP_CORE_04.Bits.c_stage2_lut_6 = arrayValue[6];
      config.DVP_CORE_04.Bits.c_stage2_lut_7 = arrayValue[7];
    } else {
      config.DVP_CORE_03.Bits.c_stage2_lut_0 =
          _getInt(tuningValues, "c_stage2_lut_0");
      config.DVP_CORE_03.Bits.c_stage2_lut_1 =
          _getInt(tuningValues, "c_stage2_lut_1");
      config.DVP_CORE_03.Bits.c_stage2_lut_2 =
          _getInt(tuningValues, "c_stage2_lut_2");
      config.DVP_CORE_03.Bits.c_stage2_lut_3 =
          _getInt(tuningValues, "c_stage2_lut_3");
      config.DVP_CORE_04.Bits.c_stage2_lut_4 =
          _getInt(tuningValues, "c_stage2_lut_4");
      config.DVP_CORE_04.Bits.c_stage2_lut_5 =
          _getInt(tuningValues, "c_stage2_lut_5");
      config.DVP_CORE_04.Bits.c_stage2_lut_6 =
          _getInt(tuningValues, "c_stage2_lut_6");
      config.DVP_CORE_04.Bits.c_stage2_lut_7 =
          _getInt(tuningValues, "c_stage2_lut_7");
    }

    if (_checkArrayAndSize(tuningValues, "c_stage3", 10)) {
      const _JSON_TYPE& arrayValue = tuningValues["c_stage3"];
      config.DVP_CORE_05.Bits.c_stage3_r1  = arrayValue[0];
      config.DVP_CORE_05.Bits.c_stage3_r2  = arrayValue[1];
      config.DVP_CORE_05.Bits.c_stage3_r3  = arrayValue[2];
      config.DVP_CORE_05.Bits.c_stage3_r4  = arrayValue[3];
      config.DVP_CORE_06.Bits.c_stage3_r5  = arrayValue[4];
      config.DVP_CORE_06.Bits.c_stage3_r6  = arrayValue[5];
      config.DVP_CORE_06.Bits.c_stage3_r7  = arrayValue[6];
      config.DVP_CORE_06.Bits.c_stage3_r8  = arrayValue[7];
      config.DVP_CORE_07.Bits.c_stage3_r9  = arrayValue[8];
      config.DVP_CORE_07.Bits.c_stage3_r10 = arrayValue[9];
    } else {
      config.DVP_CORE_05.Bits.c_stage3_r1 =
          _getInt(tuningValues, "c_stage3_r1");
      config.DVP_CORE_05.Bits.c_stage3_r2 =
          _getInt(tuningValues, "c_stage3_r2");
      config.DVP_CORE_05.Bits.c_stage3_r3 =
          _getInt(tuningValues, "c_stage3_r3");
      config.DVP_CORE_05.Bits.c_stage3_r4 =
          _getInt(tuningValues, "c_stage3_r4");
      config.DVP_CORE_06.Bits.c_stage3_r5 =
          _getInt(tuningValues, "c_stage3_r5");
      config.DVP_CORE_06.Bits.c_stage3_r6 =
          _getInt(tuningValues, "c_stage3_r6");
      config.DVP_CORE_06.Bits.c_stage3_r7 =
          _getInt(tuningValues, "c_stage3_r7");
      config.DVP_CORE_06.Bits.c_stage3_r8 =
          _getInt(tuningValues, "c_stage3_r8");
      config.DVP_CORE_07.Bits.c_stage3_r9 =
          _getInt(tuningValues, "c_stage3_r9");
      config.DVP_CORE_07.Bits.c_stage3_r10 =
          _getInt(tuningValues, "c_stage3_r10");
    }
    config.DVP_CORE_07.Bits.c_stage3_thin_en =
        _getInt(tuningValues, "c_stage3_thin_en");
    config.DVP_CORE_07.Bits.c_stage3_thd_thin =
        _getInt(tuningValues, "c_stage3_thd_thin");
    if (_checkArrayAndSize(tuningValues, "c_wmf_wgt_lut", 25)) {
      const _JSON_TYPE& arrayValue = tuningValues["c_wmf_wgt_lut"];
      config.DVP_CORE_08.Bits.c_wmf_wgt_lut_0  = arrayValue[0];
      config.DVP_CORE_08.Bits.c_wmf_wgt_lut_1  = arrayValue[1];
      config.DVP_CORE_08.Bits.c_wmf_wgt_lut_2  = arrayValue[2];
      config.DVP_CORE_08.Bits.c_wmf_wgt_lut_3  = arrayValue[3];
      config.DVP_CORE_09.Bits.c_wmf_wgt_lut_4  = arrayValue[4];
      config.DVP_CORE_09.Bits.c_wmf_wgt_lut_5  = arrayValue[5];
      config.DVP_CORE_09.Bits.c_wmf_wgt_lut_6  = arrayValue[6];
      config.DVP_CORE_09.Bits.c_wmf_wgt_lut_7  = arrayValue[7];
      config.DVP_CORE_10.Bits.c_wmf_wgt_lut_8  = arrayValue[8];
      config.DVP_CORE_10.Bits.c_wmf_wgt_lut_9  = arrayValue[9];
      config.DVP_CORE_10.Bits.c_wmf_wgt_lut_10 = arrayValue[10];
      config.DVP_CORE_10.Bits.c_wmf_wgt_lut_11 = arrayValue[11];
      config.DVP_CORE_11.Bits.c_wmf_wgt_lut_12 = arrayValue[12];
      config.DVP_CORE_11.Bits.c_wmf_wgt_lut_13 = arrayValue[13];
      config.DVP_CORE_11.Bits.c_wmf_wgt_lut_14 = arrayValue[14];
      config.DVP_CORE_11.Bits.c_wmf_wgt_lut_15 = arrayValue[15];
      config.DVP_CORE_12.Bits.c_wmf_wgt_lut_16 = arrayValue[16];
      config.DVP_CORE_12.Bits.c_wmf_wgt_lut_17 = arrayValue[17];
      config.DVP_CORE_12.Bits.c_wmf_wgt_lut_18 = arrayValue[18];
      config.DVP_CORE_12.Bits.c_wmf_wgt_lut_19 = arrayValue[19];
      config.DVP_CORE_13.Bits.c_wmf_wgt_lut_20 = arrayValue[20];
      config.DVP_CORE_13.Bits.c_wmf_wgt_lut_21 = arrayValue[21];
      config.DVP_CORE_13.Bits.c_wmf_wgt_lut_22 = arrayValue[22];
      config.DVP_CORE_13.Bits.c_wmf_wgt_lut_23 = arrayValue[23];
      config.DVP_CORE_14.Bits.c_wmf_wgt_lut_24 = arrayValue[24];
    } else {
      config.DVP_CORE_08.Bits.c_wmf_wgt_lut_0 =
          _getInt(tuningValues, "c_wmf_wgt_lut_0");
      config.DVP_CORE_08.Bits.c_wmf_wgt_lut_1 =
          _getInt(tuningValues, "c_wmf_wgt_lut_1");
      config.DVP_CORE_08.Bits.c_wmf_wgt_lut_2 =
          _getInt(tuningValues, "c_wmf_wgt_lut_2");
      config.DVP_CORE_08.Bits.c_wmf_wgt_lut_3 =
          _getInt(tuningValues, "c_wmf_wgt_lut_3");
      config.DVP_CORE_09.Bits.c_wmf_wgt_lut_4 =
          _getInt(tuningValues, "c_wmf_wgt_lut_4");
      config.DVP_CORE_09.Bits.c_wmf_wgt_lut_5 =
          _getInt(tuningValues, "c_wmf_wgt_lut_5");
      config.DVP_CORE_09.Bits.c_wmf_wgt_lut_6 =
          _getInt(tuningValues, "c_wmf_wgt_lut_6");
      config.DVP_CORE_09.Bits.c_wmf_wgt_lut_7 =
          _getInt(tuningValues, "c_wmf_wgt_lut_7");
      config.DVP_CORE_10.Bits.c_wmf_wgt_lut_8 =
          _getInt(tuningValues, "c_wmf_wgt_lut_8");
      config.DVP_CORE_10.Bits.c_wmf_wgt_lut_9 =
          _getInt(tuningValues, "c_wmf_wgt_lut_9");
      config.DVP_CORE_10.Bits.c_wmf_wgt_lut_10 =
          _getInt(tuningValues, "c_wmf_wgt_lut_10");
      config.DVP_CORE_10.Bits.c_wmf_wgt_lut_11 =
          _getInt(tuningValues, "c_wmf_wgt_lut_11");
      config.DVP_CORE_11.Bits.c_wmf_wgt_lut_12 =
          _getInt(tuningValues, "c_wmf_wgt_lut_12");
      config.DVP_CORE_11.Bits.c_wmf_wgt_lut_13 =
          _getInt(tuningValues, "c_wmf_wgt_lut_13");
      config.DVP_CORE_11.Bits.c_wmf_wgt_lut_14 =
          _getInt(tuningValues, "c_wmf_wgt_lut_14");
      config.DVP_CORE_11.Bits.c_wmf_wgt_lut_15 =
          _getInt(tuningValues, "c_wmf_wgt_lut_15");
      config.DVP_CORE_12.Bits.c_wmf_wgt_lut_16 =
          _getInt(tuningValues, "c_wmf_wgt_lut_16");
      config.DVP_CORE_12.Bits.c_wmf_wgt_lut_17 =
          _getInt(tuningValues, "c_wmf_wgt_lut_17");
      config.DVP_CORE_12.Bits.c_wmf_wgt_lut_18 =
          _getInt(tuningValues, "c_wmf_wgt_lut_18");
      config.DVP_CORE_12.Bits.c_wmf_wgt_lut_19 =
          _getInt(tuningValues, "c_wmf_wgt_lut_19");
      config.DVP_CORE_13.Bits.c_wmf_wgt_lut_20 =
          _getInt(tuningValues, "c_wmf_wgt_lut_20");
      config.DVP_CORE_13.Bits.c_wmf_wgt_lut_21 =
          _getInt(tuningValues, "c_wmf_wgt_lut_21");
      config.DVP_CORE_13.Bits.c_wmf_wgt_lut_22 =
          _getInt(tuningValues, "c_wmf_wgt_lut_22");
      config.DVP_CORE_13.Bits.c_wmf_wgt_lut_23 =
          _getInt(tuningValues, "c_wmf_wgt_lut_23");
      config.DVP_CORE_14.Bits.c_wmf_wgt_lut_24 =
          _getInt(tuningValues, "c_wmf_wgt_lut_24");
    }

    if (_checkArrayAndSize(tuningValues, "c_stage3_mode", 10)) {
      const _JSON_TYPE& arrayValue = tuningValues["c_stage3_mode"];
      config.DVP_CORE_15.Bits.c_stage3_mode_r1  = arrayValue[0];
      config.DVP_CORE_15.Bits.c_stage3_mode_r2  = arrayValue[1];
      config.DVP_CORE_15.Bits.c_stage3_mode_r3  = arrayValue[2];
      config.DVP_CORE_15.Bits.c_stage3_mode_r4  = arrayValue[3];
      config.DVP_CORE_15.Bits.c_stage3_mode_r5  = arrayValue[4];
      config.DVP_CORE_15.Bits.c_stage3_mode_r6  = arrayValue[5];
      config.DVP_CORE_15.Bits.c_stage3_mode_r7  = arrayValue[6];
      config.DVP_CORE_15.Bits.c_stage3_mode_r8  = arrayValue[7];
      config.DVP_CORE_15.Bits.c_stage3_mode_r9  = arrayValue[8];
      config.DVP_CORE_15.Bits.c_stage3_mode_r10 = arrayValue[9];
    } else {
      config.DVP_CORE_15.Bits.c_stage3_mode_r1 =
          _getInt(tuningValues, "c_stage3_mode_r1");
      config.DVP_CORE_15.Bits.c_stage3_mode_r2 =
          _getInt(tuningValues, "c_stage3_mode_r2");
      config.DVP_CORE_15.Bits.c_stage3_mode_r3 =
          _getInt(tuningValues, "c_stage3_mode_r3");
      config.DVP_CORE_15.Bits.c_stage3_mode_r4 =
          _getInt(tuningValues, "c_stage3_mode_r4");
      config.DVP_CORE_15.Bits.c_stage3_mode_r5 =
          _getInt(tuningValues, "c_stage3_mode_r5");
      config.DVP_CORE_15.Bits.c_stage3_mode_r6 =
          _getInt(tuningValues, "c_stage3_mode_r6");
      config.DVP_CORE_15.Bits.c_stage3_mode_r7 =
          _getInt(tuningValues, "c_stage3_mode_r7");
      config.DVP_CORE_15.Bits.c_stage3_mode_r8 =
          _getInt(tuningValues, "c_stage3_mode_r8");
      config.DVP_CORE_15.Bits.c_stage3_mode_r9 =
          _getInt(tuningValues, "c_stage3_mode_r9");
      config.DVP_CORE_15.Bits.c_stage3_mode_r10 =
          _getInt(tuningValues, "c_stage3_mode_r10");
    }
    config.DVP_CORE_16.Bits.c_crm_tpd_en =
        _getInt(tuningValues, "c_crm_tpd_en");
    config.DVP_CORE_16.Bits.c_crm_tpd_pass_cnt_line =
        _getInt(tuningValues, "c_crm_tpd_pass_cnt_line");
    config.DVP_CORE_16.Bits.c_crm_tpd_tolerance_plane =
        _getInt(tuningValues, "c_crm_tpd_tolerance_plane");
    config.DVP_CORE_16.Bits.c_crm_tpd_dx_sft_for_dydx_th =
        _getInt(tuningValues, "c_crm_tpd_dx_sft_for_dydx_th");
    config.DVP_CORE_16.Bits.c_crm_tpd_dx_mul_for_dydx_th =
        _getInt(tuningValues, "c_crm_tpd_dx_mul_for_dydx_th");
    config.DVP_CORE_16.Bits.c_crm_tpd_dy_th_lowerbound =
        _getInt(tuningValues, "c_crm_tpd_dy_th_lowerbound");
    config.DVP_CORE_16.Bits.c_crm_tpd_luma_mul_for_dy_th =
        _getInt(tuningValues, "c_crm_tpd_luma_mul_for_dy_th");

    ::memcpy(&(tuningBuffer->TuningBuf_CORE), &config,
             sizeof(REG_DVP_CORE_CFG));
  }
}
