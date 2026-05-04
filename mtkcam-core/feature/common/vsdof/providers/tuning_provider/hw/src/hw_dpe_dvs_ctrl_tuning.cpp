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
#define LOG_TAG "StereoTuningProvider_DVS_CTRL"

#include "internal/hw_dpe_dvs_ctrl_tuning.h"

#include <algorithm>
#include <string>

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

HW_DPE_DVS_CTRL_Tuning::~HW_DPE_DVS_CTRL_Tuning() {
  for (auto& t : __tuningMap) {
    if (t.second) {
      delete t.second;
    }
  }
}

bool HW_DPE_DVS_CTRL_Tuning::retrieveTuningParams(
    StereoHAL::TuningQuery_T& query) {
  DPE_Config* dst = reinterpret_cast<DPE_Config*>(
      query.results[StereoHAL::STEREO_TUNING_NAME[StereoHAL::E_TUNING_HW_DPE]]);
  if (NULL == dst) {
    MY_LOGE("Cannot get target");
    return false;
  }

  DPE_Config* src = NULL;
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

  dst->Dpe_engineSelect = src->Dpe_engineSelect;
  dst->Dpe_is16BitMode = src->Dpe_is16BitMode;
  dst->Dpe_DVSSettings.mainEyeSel = src->Dpe_DVSSettings.mainEyeSel;
  dst->Dpe_DVSSettings.is_pd_mode = src->Dpe_DVSSettings.is_pd_mode;
  dst->Dpe_DVSSettings.pd_frame_num = src->Dpe_DVSSettings.pd_frame_num;
  dst->Dpe_DVSSettings.pd_st_x = src->Dpe_DVSSettings.pd_st_x;
  dst->Dpe_DVSSettings.frm_width = src->Dpe_DVSSettings.frm_width;
  dst->Dpe_DVSSettings.frm_height = src->Dpe_DVSSettings.frm_height;
  dst->Dpe_DVSSettings.l_eng_start_x = src->Dpe_DVSSettings.l_eng_start_x;
  dst->Dpe_DVSSettings.r_eng_start_x = src->Dpe_DVSSettings.r_eng_start_x;
  dst->Dpe_DVSSettings.eng_width = src->Dpe_DVSSettings.eng_width;
  dst->Dpe_DVSSettings.eng_height = src->Dpe_DVSSettings.eng_height;
  dst->Dpe_DVSSettings.eng_start_y = src->Dpe_DVSSettings.eng_start_y;
  dst->Dpe_DVSSettings.occ_width = src->Dpe_DVSSettings.occ_width;
  dst->Dpe_DVSSettings.dram_out_pitch_en =
      src->Dpe_DVSSettings.dram_out_pitch_en;
  dst->Dpe_DVSSettings.dram_out_pitch = src->Dpe_DVSSettings.dram_out_pitch;
  dst->Dpe_DVSSettings.occ_start_x = src->Dpe_DVSSettings.occ_start_x;
  dst->Dpe_DVSSettings.dram_pxl_pitch = src->Dpe_DVSSettings.dram_pxl_pitch;
  dst->Dpe_DVSSettings.out_adj_en = src->Dpe_DVSSettings.out_adj_en;
  dst->Dpe_DVSSettings.out_adj_dv_en = src->Dpe_DVSSettings.out_adj_dv_en;
  dst->Dpe_DVSSettings.out_adj_dv_width = src->Dpe_DVSSettings.out_adj_dv_width;
  dst->Dpe_DVSSettings.out_adj_dv_high = src->Dpe_DVSSettings.out_adj_dv_high;

  dst->Dpe_DVSSettings.SubModule_EN.sbf_en =
      src->Dpe_DVSSettings.SubModule_EN.sbf_en;
  dst->Dpe_DVSSettings.SubModule_EN.conf_en =
      src->Dpe_DVSSettings.SubModule_EN.conf_en;
  dst->Dpe_DVSSettings.SubModule_EN.occ_en =
      src->Dpe_DVSSettings.SubModule_EN.occ_en;

  return true;
}

void HW_DPE_DVS_CTRL_Tuning::_initFrameSize(
    DVS_Settings* setting, StereoHAL::ENUM_STEREO_SCENARIO scenario) {
  StereoHAL::StereoArea area;
  NSCam::MSize contentSize = area.contentSize();

  StereoHAL::StereoArea nocArea;
  NSCam::MSize nocContentSize = nocArea.contentSize();

  const size_t TILE_SIZE = 768;
  if (area.size.w <= TILE_SIZE) {
    setting->frm_width     = area.size.w;
    setting->frm_height    = area.size.h;
    setting->eng_start_y   = area.startPt.y;
    setting->occ_width     = contentSize.w;
    setting->occ_start_x   = area.startPt.x;
    setting->l_eng_start_x = area.startPt.x;
    setting->r_eng_start_x = 0;
    setting->eng_width =
        setting->frm_width - setting->l_eng_start_x - setting->r_eng_start_x;
    setting->eng_height    = contentSize.h;

    // NOC can scale down, here we config the resized output size
    setting->out_adj_dv_width = nocContentSize.w;
    setting->out_adj_dv_high = nocContentSize.h;

    // If tile is enabled, this will represent the total in/out size
    setting->dram_out_pitch = nocArea.size.w;
    setting->dram_pxl_pitch = area.size.w;

    setting->dram_out_pitch_en = 0;
  } else {
    MY_LOGW("Nonono, don't use tile mode! Please.");
    setting->frm_width     = TILE_SIZE;
    setting->frm_height    = area.size.h;
    setting->eng_start_y   = area.startPt.y;  // May relared to tile number
    setting->occ_width     = contentSize.w;   // May relared to tile number
    setting->occ_start_x   = area.startPt.x;  // May relared to tile number
    setting->l_eng_start_x = area.startPt.x;  // May relared to tile number
    setting->r_eng_start_x = 0;
    setting->eng_width =
        setting->frm_width - setting->l_eng_start_x - setting->r_eng_start_x;
    setting->eng_height    = contentSize.h;

    // NOC can scale down, here we config the resized output size
    setting->out_adj_dv_width = nocContentSize.w;
    setting->out_adj_dv_high = nocContentSize.h;

    // If tile is enabled, this will represent the total in/out size
    setting->dram_out_pitch = nocArea.size.w;
    setting->dram_pxl_pitch = area.size.w;

    setting->dram_out_pitch_en = 1;
  }

  if (contentSize.w == nocContentSize.w && contentSize.h == nocContentSize.h) {
    setting->out_adj_en    = 0;
    setting->out_adj_dv_en = 0;
  } else {
    setting->out_adj_en    = 1;
    setting->out_adj_dv_en = 1;
  }
}

void HW_DPE_DVS_CTRL_Tuning::_initDefaultValues() {
  DPE_Config* tuningBuffer = new DPE_Config();

  tuningBuffer->Dpe_engineSelect = MODE_DVS_DVP_BOTH;
  tuningBuffer->Dpe_is16BitMode = 0;
  if (0 == StereoSettingProvider::getSensorRelativePosition()) {
    tuningBuffer->Dpe_DVSSettings.mainEyeSel = LEFT;
  } else {
    tuningBuffer->Dpe_DVSSettings.mainEyeSel = RIGHT;
  }

  tuningBuffer->Dpe_DVSSettings.is_pd_mode = 0;
  tuningBuffer->Dpe_DVSSettings.pd_frame_num = 0;
  tuningBuffer->Dpe_DVSSettings.pd_st_x = 0;
  tuningBuffer->Dpe_DVSSettings.dram_out_pitch_en = 0;

  _initFrameSize(&(tuningBuffer->Dpe_DVSSettings),
                 StereoHAL::eSTEREO_SCENARIO_PREVIEW);

  tuningBuffer->Dpe_DVSSettings.SubModule_EN.sbf_en = 0;
  tuningBuffer->Dpe_DVSSettings.SubModule_EN.conf_en = 1;
  tuningBuffer->Dpe_DVSSettings.SubModule_EN.occ_en = 1;

  __tuningMap[QUERY_KEY_PREVIEW] = tuningBuffer;
}

void HW_DPE_DVS_CTRL_Tuning::log(FastLogger& logger, bool inJSON) {
  if (inJSON) {
    return StereoTuningBase::log(logger, inJSON);
  }

  logger.FastLogD("%s", "===== DVS CTRL Parameters =====");
  for (auto& tuning : __tuningMap) {
    DPE_Config* tuningBuffer = tuning.second;
    logger
        .FastLogD("Scenario                                      %s",
                  tuning.first.c_str())
        .FastLogD("Dpe_engineSelect                              %d",
                  tuningBuffer->Dpe_engineSelect)
        .FastLogD("Dpe_is16BitMode                               %d",
                  tuningBuffer->Dpe_is16BitMode)
        .FastLogD("Dpe_DVSSettings.mainEyeSel                    %d",
                  tuningBuffer->Dpe_DVSSettings.mainEyeSel)
        .FastLogD("Dpe_DVSSettings.is_pd_mode                    %d",
                  tuningBuffer->Dpe_DVSSettings.is_pd_mode)
        .FastLogD("Dpe_DVSSettings.pd_frame_num                  %d",
                  tuningBuffer->Dpe_DVSSettings.pd_frame_num)
        .FastLogD("Dpe_DVSSettings.pd_st_x                       %d",
                  tuningBuffer->Dpe_DVSSettings.pd_st_x)
        .FastLogD("Dpe_DVSSettings.frm_width                     %d",
                  tuningBuffer->Dpe_DVSSettings.frm_width)
        .FastLogD("Dpe_DVSSettings.frm_height                    %d",
                  tuningBuffer->Dpe_DVSSettings.frm_height)
        .FastLogD("Dpe_DVSSettings.l_eng_start_x                 %d",
                  tuningBuffer->Dpe_DVSSettings.l_eng_start_x)
        .FastLogD("Dpe_DVSSettings.r_eng_start_x                 %d",
                  tuningBuffer->Dpe_DVSSettings.r_eng_start_x)
        .FastLogD("Dpe_DVSSettings.eng_width                     %d",
                  tuningBuffer->Dpe_DVSSettings.eng_width)
        .FastLogD("Dpe_DVSSettings.eng_height                    %d",
                  tuningBuffer->Dpe_DVSSettings.eng_height)
        .FastLogD("Dpe_DVSSettings.eng_start_y                   %d",
                  tuningBuffer->Dpe_DVSSettings.eng_start_y)
        .FastLogD("Dpe_DVSSettings.occ_width                     %d",
                  tuningBuffer->Dpe_DVSSettings.occ_width)
        .FastLogD("Dpe_DVSSettings.dram_out_pitch_en             %d",
                  tuningBuffer->Dpe_DVSSettings.dram_out_pitch_en)
        .FastLogD("Dpe_DVSSettings.dram_out_pitch                %d",
                  tuningBuffer->Dpe_DVSSettings.dram_out_pitch)
        .FastLogD("Dpe_DVSSettings.occ_start_x                   %d",
                  tuningBuffer->Dpe_DVSSettings.occ_start_x)
        .FastLogD("Dpe_DVSSettings.dram_pxl_pitch                %d",
                  tuningBuffer->Dpe_DVSSettings.dram_pxl_pitch)
        .FastLogD("Dpe_DVSSettings.out_adj_en                    %d",
                  tuningBuffer->Dpe_DVSSettings.out_adj_en)
        .FastLogD("Dpe_DVSSettings.out_adj_dv_en                 %d",
                  tuningBuffer->Dpe_DVSSettings.out_adj_dv_en)
        .FastLogD("Dpe_DVSSettings.out_adj_dv_width              %d",
                  tuningBuffer->Dpe_DVSSettings.out_adj_dv_width)
        .FastLogD("Dpe_DVSSettings.out_adj_dv_high               %d",
                  tuningBuffer->Dpe_DVSSettings.out_adj_dv_high)
        .FastLogD("Dpe_DVSSettings.SubModule_EN.sbf_en           %d",
                  tuningBuffer->Dpe_DVSSettings.SubModule_EN.sbf_en)
        .FastLogD("Dpe_DVSSettings.SubModule_EN.conf_en          %d",
                  tuningBuffer->Dpe_DVSSettings.SubModule_EN.conf_en)
        .FastLogD("Dpe_DVSSettings.SubModule_EN.occ_en           %d",
                  tuningBuffer->Dpe_DVSSettings.SubModule_EN.occ_en)
        .FastLogD("%s", "-------------------------------");
  }
  logger.print();
}

void HW_DPE_DVS_CTRL_Tuning::_loadValuesFromDocument(
    const _JSON_TYPE& dpeValues) {
  for (auto& tuning : dpeValues) {
    DPE_Config* tuningBuffer = NULL;
    std::string scenarioKey =
        tuning[VALUE_KEY_PARAMETERS][QUERY_KEY_SCENARIO].get<std::string>();
    if (__tuningMap.find(scenarioKey) == __tuningMap.end()) {
      tuningBuffer = new DPE_Config();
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
      tuningBuffer->Dpe_DVSSettings.mainEyeSel =
          static_cast<DPE_MAINEYE_SEL>(_getInt(tuningValues, "mainEyeSel"));
    } else {
      if (0 == StereoSettingProvider::getSensorRelativePosition()) {
        tuningBuffer->Dpe_DVSSettings.mainEyeSel = LEFT;
      } else {
        tuningBuffer->Dpe_DVSSettings.mainEyeSel = RIGHT;
      }
    }

    tuningBuffer->Dpe_engineSelect =
        static_cast<DPEMODE>(_getInt(tuningValues, "Dpe_engineSelect"));
    tuningBuffer->Dpe_is16BitMode = _getInt(tuningValues, "Dpe_is16BitMode");
    tuningBuffer->Dpe_DVSSettings.is_pd_mode =
        _getInt(tuningValues, "is_pd_mode");
    tuningBuffer->Dpe_DVSSettings.pd_frame_num =
        _getInt(tuningValues, "pd_frame_num");

    _initFrameSize(&(tuningBuffer->Dpe_DVSSettings), scenario);
    _getValue(tuningValues, "pd_st_x", tuningBuffer->Dpe_DVSSettings.pd_st_x);
    _getValue(tuningValues, "frm_width",
              tuningBuffer->Dpe_DVSSettings.frm_width);
    _getValue(tuningValues, "frm_height",
              tuningBuffer->Dpe_DVSSettings.frm_height);
    _getValue(tuningValues, "l_eng_start_x",
              tuningBuffer->Dpe_DVSSettings.l_eng_start_x);
    _getValue(tuningValues, "r_eng_start_x",
              tuningBuffer->Dpe_DVSSettings.r_eng_start_x);
    _getValue(tuningValues, "eng_start_y",
              tuningBuffer->Dpe_DVSSettings.eng_start_y);
    _getValue(tuningValues, "eng_width",
              tuningBuffer->Dpe_DVSSettings.eng_width);
    _getValue(tuningValues, "eng_height",
              tuningBuffer->Dpe_DVSSettings.eng_height);
    _getValue(tuningValues, "occ_width",
              tuningBuffer->Dpe_DVSSettings.occ_width);
    _getValue(tuningValues, "occ_start_x",
              tuningBuffer->Dpe_DVSSettings.occ_start_x);
    _getValue(tuningValues, "dram_pxl_pitch",
              tuningBuffer->Dpe_DVSSettings.dram_pxl_pitch);
    if (tuningBuffer->Dpe_DVSSettings.dram_pxl_pitch == 0) {
      tuningBuffer->Dpe_DVSSettings.dram_pxl_pitch =
          tuningBuffer->Dpe_DVSSettings.frm_width;
    }

    _getValue(tuningValues, "dram_out_pitch_en",
              tuningBuffer->Dpe_DVSSettings.dram_out_pitch_en);
    _getValue(tuningValues, "dram_out_pitch",
              tuningBuffer->Dpe_DVSSettings.dram_out_pitch);
    _getValue(tuningValues, "out_adj_en",
              tuningBuffer->Dpe_DVSSettings.out_adj_en);
    _getValue(tuningValues, "out_adj_dv_en",
              tuningBuffer->Dpe_DVSSettings.out_adj_dv_en);
    _getValue(tuningValues, "out_adj_dv_width",
              tuningBuffer->Dpe_DVSSettings.out_adj_dv_width);
    _getValue(tuningValues, "out_adj_dv_high",
              tuningBuffer->Dpe_DVSSettings.out_adj_dv_high);

    tuningBuffer->Dpe_DVSSettings.SubModule_EN.sbf_en =
        _getInt(tuningValues, "sbf_en");
    tuningBuffer->Dpe_DVSSettings.SubModule_EN.conf_en =
        _getInt(tuningValues, "conf_en");
    tuningBuffer->Dpe_DVSSettings.SubModule_EN.occ_en =
        _getInt(tuningValues, "occ_en");
  }
}
