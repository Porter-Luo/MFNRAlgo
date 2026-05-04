/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "ResultConvert"

#include <math.h> /* round  */

#include <common/include/3a_hal_log.h>
#include <string>
#include <algorithm>
#include <memory>

#include "aaa_hal_guard/Hal3AGuard.h"
#include "hal/inc/debug_exif/aaa/dbg_aaa_param.h"
#include "hal/inc/debug_exif/aaa/dbg_ae_param.h"
#include "libcamera_3a/libaf_v2_lib/lib3a.af.core/v2_0/include/dbg_af_param.h"
#include "hal/inc/debug_exif/aaa/dbg_flicker_param.h"
#include "debug_exif/dbg_isp_param.h"
#include "hal/inc/debug_exif/aaa/dbg_shading_param.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/Hal3AImp.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h"
#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "test/aaa_exif_tag_chksum.h"
#include "mtkcam-interfaces/include/mtkcam-interfaces/utils/exif/IBaseCamExif.h"

/******************************************************************************
 *
 ******************************************************************************/
using mtk::hal3a::Hal3AImp;
using NSIspExifDebug::IspDebugTagVersion;
using mtk::hal3a::v1_0::mtk_sensor_test_pattern_data;

/*
static_assert(sizeof(mtk_cam_uapi_ae_param) == sizeof(mtk_ae_stat_config),
              "AE isp data size mismatch!");
static_assert(sizeof(mtk_cam_uapi_af_param) == sizeof(mtk_af_stat_config),
              "AF isp data size mismatch!");
static_assert(sizeof(mtk_cam_uapi_flk_param) == sizeof(mtk_flk_stat_config),
              "FLK isp data size mismatch!");
static_assert(sizeof(mtk_cam_uapi_tsf_param) == sizeof(mtk_tsf_stat_config),
              "TSF isp data size mismatch!");
static_assert(sizeof(mtk_cam_uapi_wb_param) == sizeof(AWB_GAIN_T),
              "WB isp data size mismatch!");
static_assert(sizeof(strobe_drv_setting) == sizeof(flash_driver_setting),
              "Flash driver setting size mismatch!");
*/

const uint32_t kCapTypeId_Standard = 0;
const uint32_t kCapTypeId_Landscape = 1;
const uint32_t kCapTypeId_Portrait = 2;
const uint32_t kCapTypeId_Night = 3;

const uint32_t kExpProgramId_NotDefined = 0;
const uint32_t kExpProgramId_Manual = 1;
const uint32_t kExpProgramId_Normal = 2;
const uint32_t kExpProgramId_Portrait = 7;
const uint32_t kExpProgramId_Landscape = 8;

bool _append_string(uint8_t*& dst, const char src[], int& dst_remands) {
  int src_len = strlen((const char*)src);
  uint8_t* dst_ptr = dst;

  if (src_len > (dst_remands - 2)) {
    dst_remands = 0;
    return MFALSE;
  }

  *dst_ptr = 0;
  dst_ptr = reinterpret_cast<unsigned char*>(
      strncat(reinterpret_cast<char*>(dst_ptr),
              reinterpret_cast<const char*>(src), dst_remands));
  dst_ptr += src_len;
  *dst_ptr++ = 0;
  *dst_ptr = 0;

  dst_remands -= (src_len + 1);
  dst = dst_ptr;

  return MTRUE;
}
void _append_string_tag(uint8_t*& dst,
                        const char tag_name[],
                        const char tag_value[],
                        int& dst_remands,
                        int& str_count) {
  int tag_len =
      3 + strlen((const char*)tag_name) + strlen((const char*)tag_value);
  if (tag_len <= dst_remands && _append_string(dst, tag_name, dst_remands) &&
      _append_string(dst, tag_value, dst_remands)) {
    str_count++;
  } else {
    // string buffer is full
    HAL_LLE1("EXIF string buffer is full");
    dst_remands = 0;
  }
}

void Hal3AImp::ConvertToCalcResult(const Handler3AInfo& handler,
                                   const Mgr3AParam& /* param */,
                                   mtk_3a_key_result& result) const {
    const ae_output_ctrl::type* const ae_info = handler.ae_info;
    const af_output_ctrl::type* const af_info = handler.af_info;
    const af_assist_output_ctrl::type* const afasst_info = handler.afasst_info;
    const flash_output_ctrl::type* const flash_info = handler.flash_info;
    const ir_output_ctrl::type* const ir_info = handler.ir_info;

    result.request_id = handler.hal3a_info->request_id;
    result.stt_id = handler.hal3a_info->stt_id;
    result.skip_ae_calc = ae_info->ae_update_info.bIsAESkip;
    result.ae_stable = ae_info->ae_update_info.bAEStable;
    result.flash_bv_trigger = flash_info->aeSetting.flash_bv_trigger;
    result.ae_state = ae_info->ae_update_info.i4AEState;
    result.af_state = af_info->af_state;
    result.pd_reg_size = afasst_info->pd_reg_size;
    result.iris_target_step = ae_info->iris_target_step;
    result.ir_status = (uint32_t)ir_info->ir_status;
    result.duty = flash_info->driverSetting.duty;
    result.dutyLt = flash_info->driverSetting.dutyLt;
}

void Hal3AImp::ConvertToResult(const Handler3AInfo& handler,
                               const Mgr3AParam& param,
                               mtk_3a_result& result,
                               bool get_exif_result) const {
  ConvertToResultHal3A(handler, param, result);
  ConvertToResultAE(handler, param, result.ae_result);
  ConvertToResultAWB(handler, param, result.awb_result);
  ConvertToResultAF(handler, param, result.af_result);
  ConvertToResultAFAsst(handler, param, result.afasst_result);
  ConvertToResultFlicker(handler, param, result.flk_result);
  ConvertToResultFlash(handler, param, result.flash_result);
  ConvertToResultLSC(handler, param, result.shading_result);
  ConvertToResultIR(handler, param, result.ir_result);
  ConvertToResultAI3A(handler, param, result.ai3a_result);
  ConvertToResultTone(handler, param, result.tone_result);
  ConvertToResultSensor(handler, param, result.sensor_result);
  ConvertToResultStdExif(handler, param, result.standard_exif);
  if (get_exif_result) {
    if (!result.debug_3a_info || !result.debug_isp_info) {
      result.debug_3a_info  = std::make_unique<AAA_DEBUG_INFO1_T>();
      result.debug_isp_info = std::make_unique<AAA_DEBUG_INFO2_T>();
    }
    ConvertToResultDbgInfo(handler, param, *result.debug_3a_info,
                                           *result.debug_isp_info);
  }
}
void Hal3AImp::ConvertToResultHal3A(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_3a_result& result) const {
  result.request_id = handler.hal3a_info->request_id;
  result.stt_id = handler.hal3a_info->stt_id;
}

void Hal3AImp::ConvertToResultAE(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_ae_result& ae_result) const {
  const ae_output_ctrl::type* const ae_info = handler.ae_info;
  const flicker_output_ctrl::type* const flicker_info = handler.flicker_info;
  //
  ae_result.u4RequestNum = ae_info->ae_output_isp_info.u4RequestNum;
  ae_result.i4AESoftStable = ae_info->ae_output_isp_info.i4AESoftStable;
  ae_result.bIsDummyRequest = ae_info->ae_update_info.bIsDummyRequest;
  ae_result.skip_ae_calc = ae_info->ae_update_info.bIsAESkip;
  ae_result.ae_state = ae_info->ae_update_info.i4AEState;
  ae_result.test_pattern_mode = ae_info->test_pattern_mode;
  ae_result.ae_stable = ae_info->ae_update_info.bAEStable;
  ae_result.ae_face_diff_index =
      ae_info->ae_update_info.i2AEFaceDiffIndex;
  ae_result.ae_real_lv_x10 =
      ae_info->ae_output_isp_info.i4RealLightValue_x10;
  ae_result.auto_hdr_result = 0;
  ae_result.sensor_gain =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].afe_gain;
  ae_result.isp_gain =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
  ae_result.lux_index = ae_info->ae_update_info.u4LuxValue_x10000;
  ae_result.ev_comp = ae_info->ae_output_isp_info.i4AEComp;
  ae_result.ev_index = ae_info->ev_index;
  ae_result.sensor_exposure_time =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
  ae_result.sensor_frame_duration =
      ae_info->ae_update_info.u8FrameDuration_ns;
  ae_result.sensor_frame_rate = ae_info->ae_update_info.u2FrameRate_x10;
  ae_result.sensor_sensitivity =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].iso;
  ae_result.ae_exp_table = ae_info->ae_exp_table;
  // ae_result.ae_exp_table_w = ae_info->ae_exp_table_w;
  ae_result.bDisplayInvalid = ae_info->ae_update_info.bDisplayInvalid;
  ae_result.perframe_output.ae_output_valid =
      ae_info->ae_update_info.bAEOutputValid;
  ae_result.padding_sensor_line = ae_info->dummy_exposure_line;
  ae_result.padding_sensor_exp = ae_info->dummy_exposure_ns;
  ae_result.perframe_output.is_zsl_suggestion =
      ae_info->ae_update_info.bIsZslSuggestion;
  ae_result.perframe_output.is_auto_det_hdr =
      ae_info->ae_update_info.bIsAutoDetHDR;
  ae_result.perframe_output.ae_ev_comp_x1000 =
      ae_info->ae_update_info.i4AEComp_x1000;
  ae_result.perframe_output.pipe_info =
      ae_info->pipe_info;
  // HDR Reconfig info
  ae_result.perframe_output.full_ratio =
      ae_info->ae_calc_table.full_ratio;
  ae_result.perframe_output.dr_ratio =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4Dr_Ratio;
  ae_result.perframe_output.bv_value =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.i4BVvalue;
  ae_result.perframe_output.converge_state =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4ConvergeState;
  ae_result.perframe_output.bin_sum_ratio =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4BinSumRatio;
  ae_result.perframe_output.flicker_active =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.bIsFlickerActive;
  ae_result.perframe_output.flicker_50hz_score =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.i4Flicker50HzScore;
  ae_result.perframe_output.flicker_60hz_score =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.i4Flicker60HzScore;
  ae_result.perframe_output.flicker_result =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.i4FlickerResult;
  ae_result.perframe_output.de_flicker =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.i4DeFlicker;
  ae_result.perframe_output.ae_flicker_frequency =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.i4FlickerFrequency;
  ae_result.perframe_output.ae_seamless_smooth_result =
      ae_info
          ->ae_update_info.ae_vhdr_reconfig_info.i4AESeamlessSmoothResult;
  ae_result.perframe_output.next_le_expo =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4NextLEExpo;
  ae_result.perframe_output.next_le_real_iso =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4NextLE_Real_ISO;
  ae_result.perframe_output.next_me_expo =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4NextMEExpo;
  ae_result.perframe_output.next_me_real_iso =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4NextME_Real_ISO;
  ae_result.perframe_output.next_se_expo =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4NextSEExpo;
  ae_result.perframe_output.next_se_real_iso =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4NextSE_Real_ISO;
  ae_result.perframe_output.next_see_expo =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4NextVSEExpo;
  ae_result.perframe_output.next_vse_real_iso =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.u4NextVSE_Real_ISO;
  ae_result.perframe_output.seam_tun_para =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.seam_tun_para;
  ae_result.perframe_output.cur_exp_num =
      ae_info->ae_update_info.ae_vhdr_reconfig_info.i4CurExpNum;
  ae_result.perframe_output.tone_gain =
      ae_info->ae_output_isp_info.i4ToneGain;
  //
  ae_result.iris_target_step = ae_info->iris_target_step;
  ae_result.aai_enable = ae_info->ae_stat_config.aai_r1_enable;
  // memcpy(&(ae_result.aai_map), &(ae_info->ae_stat_config.aai_roi_map),
  //        sizeof(uint8_t) * MTK_CAM_UAPI_ROI_MAP_BLK_NUM);
#if 1
  ae_result.p_ae_alg_data = ae_info->p_ae_alg_data;
  ae_result.ae_alg_data_size = ae_info->ae_alg_data_size;
#endif
  //
  ae_result.perframe_output.is_ae_stable =
      ae_info->ae_update_info.bAEStable;
  ae_result.perframe_output.is_ae_back_lit = false;
  ae_result.perframe_output.ae_face_diff_index =
      ae_info->ae_update_info.i2AEFaceDiffIndex;
  ae_result.perframe_output.ae_lv_x10 =
      ae_info->ae_output_isp_info.i4LightValue_x10;
  ae_result.perframe_output.ae_touch_ev_diff =
      ae_info->ae_update_info.i4TouchEVdiff;
  ae_result.perframe_output.ae_ev_bar_ev_diff =
      ae_info->ae_update_info.i4EVbarEVdiff;
  ae_result.perframe_output.ae_dgn_gain =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
  ae_result.perframe_output.ae_exposure_time =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
  ae_result.perframe_output.ae_isp_gain =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
  ae_result.perframe_output.ae_sensor_gain =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].afe_gain;
  ae_result.perframe_output.ai_shutter_exist_motion =
      ae_info->ae_output_isp_info.bAiShutExistMotion;
  ae_result.perframe_output.real_light_value_x10 =
    ae_info->ae_output_isp_info.i4RealLightValue_x10;
  ae_result.perframe_output.ae_iso =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].iso;
  ae_result.perframe_output.ae_bv_x10 =
      ae_info->ae_update_info.i4BVvalue_x10;
  {  // Assign exp setting
    ae_result.perframe_output.ae_exp_table.cnt =
        ae_info->ae_exp_table.cnt;

    auto func = [&](uint8_t left, uint8_t right) constexpr->void {
      ae_result.perframe_output.ae_exp_table.table[left].mode =
          ae_info->ae_exp_table.table[right].mode;
      ae_result.perframe_output.ae_exp_table.table[left].ev =
          ae_info->ae_exp_table.table[right].ev;
      ae_result.perframe_output.ae_exp_table.table[left].exposure_ns =
          ae_info->ae_exp_table.table[right].exposure_ns;
      ae_result.perframe_output.ae_exp_table.table[left].exposure_line =
          ae_info->ae_exp_table.table[right].exposure_line;
      ae_result.perframe_output.ae_exp_table.table[left].afe_gain =
          ae_info->ae_exp_table.table[right].afe_gain;
      ae_result.perframe_output.ae_exp_table.table[left].isp_gain =
          ae_info->ae_exp_table.table[right].isp_gain;
      ae_result.perframe_output.ae_exp_table.table[left].iris =
          ae_info->ae_exp_table.table[right].iris;
      ae_result.perframe_output.ae_exp_table.table[left].iso =
          ae_info->ae_exp_table.table[right].iso;
      ae_result.perframe_output.ae_exp_table.table[left].iso_base =
          ae_info->ae_exp_table.table[right].iso_base;
      return;
    };

    func(kExpModeVVLE, AE_EXP_MODE_VVLE_T);
    func(kExpModeVLE, AE_EXP_MODE_VLE_T);
    func(kExpModeLLE, AE_EXP_MODE_LLE_T);
    func(kExpModeLE, AE_EXP_MODE_LE_T);
    func(kExpModeNE, AE_EXP_MODE_NE_T);
    func(kExpModeME, AE_EXP_MODE_ME_T);
    func(kExpModeSE, AE_EXP_MODE_SE_T);
    func(kExpModeSSE, AE_EXP_MODE_SSE_T);
    func(kExpModeVSE, AE_EXP_MODE_VSE_T);
    func(kExpModeVVSE, AE_EXP_MODE_VVSE_T);
  }

  // [3AHAL Customize plug-in]
  ae_result.p_ae_output_info_custom = ae_info->ae_output_info_custom;
}
void Hal3AImp::ConvertToResultAWB(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_awb_result& awb_result) const {
  const awb_output_ctrl::type* const awb_info = handler.awb_info;
  awb_result.awb_state = awb_info->awb_state;
  awb_result.awb_gain[0] = awb_info->awb_isp_info.current_awbgain.i4R;
  awb_result.awb_gain[1] = awb_info->awb_isp_info.current_awbgain.i4G;
  awb_result.awb_gain[2] = awb_info->awb_isp_info.current_awbgain.i4B;
  awb_result.awb_gain_scale_uint = awb_info->scale_unit;
  awb_result.color_correct_gain[0] =
      awb_info->color_correct_gain[0];  // R
  awb_result.color_correct_gain[1] =
      awb_info->color_correct_gain[1];  // Gr
  awb_result.color_correct_gain[2] =
      awb_info->color_correct_gain[2];  // Gb
  awb_result.color_correct_gain[3] =
      awb_info->color_correct_gain[3];  // B
  awb_result.awb_available_range[0] = awb_info->mwb_max;
  awb_result.awb_available_range[1] = awb_info->mwb_min;
  awb_result.awb_color_temperature = awb_info->awb_isp_info.cct;
  awb_result.awb_stt_num = awb_info->stt_num_awb;
  // awb perframe output
  awb_result.perframe_output.is_awb_stable = awb_info->awb_stable;
  awb_result.perframe_output.asd_gain.r_x128 =
                                      awb_info->awb_rgain_x128;
  awb_result.perframe_output.asd_gain.b_x128 =
                                      awb_info->awb_bgain_x128;
  awb_result.perframe_output.asd_gain.r_d65_x128 =
                                      awb_info->awb_rgain_d65_x128;
  awb_result.perframe_output.asd_gain.b_d65_x128 =
                                      awb_info->awb_bgain_d65_x128;
  awb_result.perframe_output.asd_gain.r_cwf_x128 =
                                      awb_info->awb_rgain_cwf_x128;
  awb_result.perframe_output.asd_gain.b_cwf_x128 =
                                      awb_info->awb_bgain_cwf_x128;
  auto ArrayCopy_ = [&](const char* str, auto& dest, auto& src)
                                                            constexpr->void {
    CAM_ULOGM_ASSERT(sizeof(src) == sizeof(dest),
        "[%s] Size mismatch, %s real(%lu)/expected(%lu)",
        __FUNCTION__, str, sizeof(src), sizeof(dest));
    std::copy(std::begin(src), std::end(src), std::begin(dest));
    return;
  };
  auto AwbGainCopy_ = [&](auto& dest, auto& src) constexpr->void {
    dest.r_x512 = src.i4R;
    dest.g_x512 = src.i4G;
    dest.b_x512 = src.i4B;
    return;
  };
  ArrayCopy_("awb_p0", awb_result.perframe_output.awb_p0,
                       awb_info->awb_prob.p0);
  ArrayCopy_("awb_p1", awb_result.perframe_output.awb_p1,
                       awb_info->awb_prob.p1);
  ArrayCopy_("awb_p2", awb_result.perframe_output.awb_p2,
                       awb_info->awb_prob.p2);
  ArrayCopy_("awb_p", awb_result.perframe_output.awb_p,
                      awb_info->awb_prob.p);
  ArrayCopy_("awb_p3", awb_result.perframe_output.awb_p3,
                       awb_info->awb_prob.p3);
  ArrayCopy_("final_gain_p", awb_result.perframe_output.final_gain_p,
                             awb_info->awb_prob.final_gain_prob);
  ArrayCopy_("face_ast_gain_p", awb_result.perframe_output.faceast_gain_p,
                                awb_info->awb_prob.faceast_gain_prob);
  // Copy offline awb data to metadata by frame
  // Check if offline_wb size is bigger than the memory buffer in metadata
  // increase memory buffer(OFFLINE_AWB_INFO_SIZE) in IHal3ACommon.h if needed
  CAM_ULOGM_ASSERT(sizeof(awb_info->offline_wb) <=
                   sizeof(awb_result.perframe_output.offline_wb),
        "[%s] Size mismatch, offline_wb real(%lu)/expected(%lu)",
        __FUNCTION__, sizeof(awb_info->offline_wb),
        sizeof(awb_result.perframe_output.offline_wb));
  if (!memcpy(awb_result.perframe_output.offline_wb, &awb_info->offline_wb,
         sizeof(awb_info->offline_wb)))
    HAL_LLSE1("memcpy error");
  AwbGainCopy_(awb_result.perframe_output.full_gain,
               awb_info->full_awbgain);
  AwbGainCopy_(awb_result.perframe_output.pref_gain,
               awb_info->pref_awbgain);
  AwbGainCopy_(awb_result.perframe_output.nopref_gain,
               awb_info->nopref_awbgain);
  awb_result.perframe_output.cct = awb_info->awb_isp_info.cct;

  // [3AHAL Customize plug-in]
  awb_result.p_awb_output_info_custom = awb_info->awb_output_info_custom;
}
void Hal3AImp::ConvertToResultAF(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_af_result& af_result) const {
  const af_output_ctrl::type* const af_info = handler.af_info;
  af_result.af_state = af_info->af_state;
  af_result.lens_state = af_info->res_lens_state;
  af_result.is_af_focused = af_info->res_is_focused;
  af_result.is_focus_finish = af_info->res_is_focus_finish;
  af_result.lens_focus_distance = af_info->res_lens_focus_distance;
  af_result.lens_focus_range[0] = af_info->res_lens_focus_range_near;
  af_result.lens_focus_range[1] = af_info->res_lens_focus_range_far;
  af_result.lens_position = af_info->focus_move_next_pos;
  af_result.ozoom_param.focus_target = af_info->focus_move_next_pos;
  af_result.ozoom_param.focus_exc = af_info->focus_excitation;
  af_result.ozoom_param.focus_speed = af_info->focus_move_speed;
  af_result.ozoom_param.zoom_target = af_info->zoom_move_next_pos;
  af_result.ozoom_param.zoom_exc = af_info->zoom_excitation;
  af_result.ozoom_param.zoom_speed = af_info->zoom_move_speed;
  af_result.perframe_output.is_af_support = af_info->s_is_af_support;
  af_result.perframe_output.macro_to_inf_ratio =
      af_info->fscinfo_macro_to_inf_ratio;
  af_result.perframe_output.dac_inf = af_info->fscinfo_dac_inf;
  af_result.perframe_output.dac_macro = af_info->fscinfo_dac_macro;
  af_result.perframe_output.damping_time = af_info->fscinfo_damping_time;
  af_result.perframe_output.readout_time_us =
      af_info->fscinfo_readout_time_us;
  af_result.perframe_output.init_dac = af_info->fscinfo_init_dac;
  af_result.perframe_output.af_table_start =
      af_info->fscinfo_af_table_start;
  af_result.perframe_output.af_table_end = af_info->fscinfo_af_table_end;
  af_result.perframe_output.stt_num = af_info->fscinfo_stt_num;
  af_result.perframe_output.set_count = af_info->fscinfo_set_count;
  af_result.perframe_output.dac_info_from[0] =
      af_info->fscinfo_dac_info_from[0];
  af_result.perframe_output.dac_info_from[1] =
      af_info->fscinfo_dac_info_from[1];
  af_result.perframe_output.dac_info_to[0] =
      af_info->fscinfo_dac_info_to[0];
  af_result.perframe_output.dac_info_to[1] =
      af_info->fscinfo_dac_info_to[1];
  af_result.perframe_output.dac_info_percent[0] =
      af_info->fscinfo_dac_info_percent[0];
  af_result.perframe_output.dac_info_percent[1] =
      af_info->fscinfo_dac_info_percent[1];
  af_result.perframe_output.ref_dac_min =
      af_info->ref_dac_min;  // possible minimum dac
  af_result.perframe_output.ref_dac_max =
      af_info->ref_dac_max;  // possible maximum dac
  af_result.perframe_output.ref_cur_dac =
      af_info->ref_cur_dac;  // res_lens_position
  af_result.perframe_output.ref_posture_dac =
      af_info->ref_posture_dac;  // af position after posture compensate
  af_result.perframe_output.ref_is_af_stable =
      af_info->ref_is_af_stable;  // is af search done
  af_result.perframe_output.ref_roi_left =
      af_info->ref_roi_left;  // af roi start_x
  af_result.perframe_output.ref_roi_top =
      af_info->ref_roi_top;  // af roi start_y
  af_result.perframe_output.ref_roi_right =
      af_info->ref_roi_right;  // af roi end_x
  af_result.perframe_output.ref_roi_bottom =
      af_info->ref_roi_bottom;  // af roi end_y
  af_result.perframe_output.ref_roi_type = af_info->ref_roi_type;
  af_result.perframe_output.focus_range_min =
      af_info->focus_range_inf;  // focus inf bound
  af_result.perframe_output.focus_range_max =
      af_info->focus_range_mac;  // focus mac bound
  af_result.perframe_output.zoom_range_min =
      af_info->zoom_range_wide;  // zoom wide
  af_result.perframe_output.zoom_range_max =
      af_info->zoom_range_tele;  // zoom tele
  af_result.perframe_output.zoom_position =
      af_info->zoom_move_next_pos;  // zoom position
  af_result.area.clear();
  for (int i=0; i < 7; i++) {
    af_result.area.push_back(af_info->res_af_regions[i]);
  }

  // [3AHAL Customize plug-in]
  af_result.p_af_output_info_custom = af_info->af_output_info_custom;
}
void Hal3AImp::ConvertToResultAFAsst(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_af_assist_result& afasst_result) const {
  const af_assist_output_ctrl::type* const afasst_info = handler.afasst_info;
  afasst_result.pd_reg_size = afasst_info->pd_reg_size;
  afasst_result.p_pd_register = afasst_info->p_pd_register;
  afasst_result.pd_info = afasst_info->pd_dbg_info;
  const pd_mdot_result& pd_result = afasst_info->mdot_result;
  if (!memcpy(afasst_result.pd_perframe_output.map, pd_result.map,
         sizeof(uint32_t) * 8))
    HAL_LLSE1("memcpy error");
  afasst_result.pd_perframe_output.map_width = pd_result.map_width;
  afasst_result.pd_perframe_output.map_height = pd_result.map_height;
  afasst_result.pd_perframe_output.active_x0 = pd_result.active.x0;
  afasst_result.pd_perframe_output.active_y0 = pd_result.active.y0;
  afasst_result.pd_perframe_output.active_x1 = pd_result.active.x1;
  afasst_result.pd_perframe_output.active_y1 = pd_result.active.y1;

  // [3AHAL Customize plug-in]
  afasst_result.p_af_assist_output_info_custom =
      afasst_info->af_assist_output_info_custom;
}
void Hal3AImp::ConvertToResultFlicker(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_flk_result& flk_result) const {
  const flicker_output_ctrl::type* const flicker_info = handler.flicker_info;
  // flicker result
  flk_result.flicker_state = (uint8_t)flicker_info->flickerState;
  flk_result.sensor_flicker_adjustment =
      flicker_info->flickerFrameRateActive;

  // [3AHAL Customize plug-in]
  flk_result.p_flicker_output_info_custom =
      flicker_info->flicker_output_info_custom;
}
void Hal3AImp::ConvertToResultFlash(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_flash_result& flash_result) const {
  const flash_output_ctrl::type* const flash_info = handler.flash_info;
  flash_result.sub_flash_state;
  flash_result.main_flash;
  flash_result.pre_flash;
  flash_result.flash_bv_trigger = flash_info->aeSetting.flash_bv_trigger;
  flash_result.panel_rgb = flash_info->capRep.panelRgb;
  flash_result.drv_setting.duty = flash_info->driverSetting.duty;
  flash_result.drv_setting.dutyLt = flash_info->driverSetting.dutyLt;
  flash_result.drv_setting.timeout = flash_info->driverSetting.timeout;
  flash_result.drv_setting.timeoutLt =
      flash_info->driverSetting.timeoutLt;

  flash_result.ai_flash_drv_setting.duty =
      flash_info->aiFlashDriverSetting.duty;
  flash_result.ai_flash_drv_setting.dutyLt =
      flash_info->aiFlashDriverSetting.dutyLt;
  flash_result.ai_flash_drv_setting.timeout =
      flash_info->aiFlashDriverSetting.timeout;
  flash_result.ai_flash_drv_setting.timeoutLt =
      flash_info->aiFlashDriverSetting.timeoutLt;

  if (!memcpy(flash_result.duty_setting, flash_info->dutySetting,
         sizeof(flash_info->dutySetting)))
    HAL_LLSE1("memcpy error");
  if (!memcpy(flash_result.perframe_output.fg_y, flash_info->mdla_info.fg_y,
         sizeof(int32_t) * NUMBER_OF_AI_FLASH_FRAME))
    HAL_LLSE1("memcpy error");
  if (!memcpy(flash_result.perframe_output.bg_y, flash_info->mdla_info.bg_y,
         sizeof(int32_t) * NUMBER_OF_AI_FLASH_FRAME))
    HAL_LLSE1("memcpy error");
  if (!memcpy(flash_result.perframe_output.nf_map,
         flash_info->mdla_info.nf_map,
         sizeof(int32_t) * MAX_SIZE_OF_FLASH_AAO))
    HAL_LLSE1("memcpy error");
  if (!memcpy(flash_result.perframe_output.pf_map,
         flash_info->mdla_info.pf_map,
         sizeof(int32_t) * MAX_SIZE_OF_FLASH_AAO))
    HAL_LLSE1("memcpy error");
  flash_result.perframe_output.pv_exp = flash_info->mdla_info.pv_exp;
  flash_result.perframe_output.pv_afe = flash_info->mdla_info.pv_afe;
  flash_result.perframe_output.pv_isp = flash_info->mdla_info.pv_isp;
  flash_result.cali_flash_en = flash_info->caliInfo.cali_flash_en;
  flash_result.flash_cali_state = flash_info->caliInfo.flash_cali_state;
  flash_result.flash_cali_result = flash_info->caliInfo.flash_cali_result;
  flash_result.hardwareChannelEn =
      flash_info->driverSetting.hardwareChannelEn;
  flash_result.algo_version = flash_info->capRep.flashAlgoVersion;
  flash_result.padding_sensor_line =
      flash_info->aeSetting.padding_sensor_line;
  flash_result.padding_sensor_exp =
      flash_info->aeSetting.padding_sensor_exp;

  // [3AHAL Customize plug-in]
  flash_result.p_flash_output_info_custom =
      flash_info->flash_output_info_custom;
}
void Hal3AImp::ConvertToResultLSC(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_shading_result& shading_result) const {
  const lsc_output_ctrl::type* const lsc_info = handler.lsc_info;
  shading_result.lsc_width = lsc_info->curCfgData.i4GridX;
  shading_result.lsc_height = lsc_info->curCfgData.i4GridY;
  shading_result.table_offset =
      sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData);
  shading_result.table_size = MTK_CAM_LSCI_TABLE_SIZE;
  uint32_t lsc_data_size =
      shading_result.table_offset + shading_result.table_size;
  shading_result.lsc_data.resize(lsc_data_size);
  if (!memcpy(shading_result.lsc_data.editArray(), &(lsc_info->curCfgData),
         sizeof(ILscTable::Config)))
    HAL_LLSE1("memcpy error");
  if (!memcpy(shading_result.lsc_data.editArray() + sizeof(ILscTable::Config),
         &(lsc_info->curRsvData), sizeof(ILscTable::RsvdData)))
    HAL_LLSE1("memcpy error");
  if (lsc_info->isHqc) {
    if (!memcpy(shading_result.lsc_data.editArray() + sizeof(ILscTable::Config)
           + sizeof(ILscTable::RsvdData),
           lsc_info->lsc_param_cap.table, MTK_CAM_LSCI_TABLE_SIZE))
      HAL_LLSE1("memcpy error");
  } else {
    if (!memcpy(shading_result.lsc_data.editArray() + sizeof(ILscTable::Config)
           + sizeof(ILscTable::RsvdData),
           lsc_info->lsc_param.table, MTK_CAM_LSCI_TABLE_SIZE))
      HAL_LLSE1("memcpy error");
  }
  if (param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
    // w path result
    shading_result.lsc_data_w.resize(lsc_data_size);
    if (!memcpy(shading_result.lsc_data_w.editArray(), &(lsc_info->curCfgData),
           sizeof(ILscTable::Config)))
      HAL_LLSE1("memcpy error");
    if (!memcpy(shading_result.lsc_data_w.editArray() +
                sizeof(ILscTable::Config),
                &(lsc_info->curRsvData), sizeof(ILscTable::RsvdData)))
      HAL_LLSE1("memcpy error");
    if (!memcpy(shading_result.lsc_data_w.editArray() +
                sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData),
                lsc_info->lsc_param_w.table, MTK_CAM_LSCI_TABLE_SIZE))
      HAL_LLSE1("memcpy error");
  }

  // [3AHAL Customize plug-in]
  shading_result.p_lsc_output_info_custom = lsc_info->lsc_output_info_custom;
}
void Hal3AImp::ConvertToResultIR(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_ir_result& ir_result) const {
  const ir_output_ctrl::type* const ir_info = handler.ir_info;
  ir_result.ir_status = (uint32_t)ir_info->ir_status;

  // [3AHAL Customize plug-in]
  ir_result.p_ir_output_info_custom = ir_info->ir_output_info_custom;
}
void Hal3AImp::ConvertToResultAI3A(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_ai3a_result& ai3a_result) const {
  const ai3a_output_ctrl::type* const ai3a_info = handler.ai3a_info;
  const stt_output_ctrl::type* const stt_info = handler.stt_info;
  const awb_output_ctrl::type* const awb_info = handler.awb_info;
  ai3a_result.v_finished_request_id.clear();
  for (const uint64_t& id : ai3a_info->ai3ao_info.ai3ao_release_id) {
    if (id != 0) {
      ai3a_result.v_finished_request_id.push_back(id);
    }
  }
  ai3a_result.sa_buf = ai3a_info->sa_output.sa_buf;
  ai3a_result.sa_dumpsize = ai3a_info->sa_output.sa_dumpsize;
  if (nullptr != awb_info->ga_buf) {
    ai3a_result.ga_buf = awb_info->ga_buf;
    ai3a_result.ga_bufsize = awb_info->ga_bufsize;
  } else {
    ai3a_result.ga_buf = ai3a_info->ga_output.ga_buf;
    ai3a_result.ga_bufsize = ai3a_info->ga_output.ga_bufsize;
  }
  ai3a_result.fa_buf = ai3a_info->fs_output.fs_buf;
  ai3a_result.fa_dumpsize = ai3a_info->fs_output.fs_dumpsize;
  uint32_t id2 = 0;
  stt_output_ctrl_v2::Value stt_out_v2 = {};
  if (param._3a_output->stt_v2.ReadLast(&id2, &stt_out_v2) != 0) {
    HAL_LLE1("ReadLast stt_out_v2 fail!");
  }
  // Dujac To do: remove ais2o data
  if (nullptr != stt_out_v2.info()) {
    ai3a_result.perframe_output.ais2o = stt_out_v2.info()->ais2o;
  } else {
    ai3a_result.perframe_output.ais2o = {};
    HAL_LLE1("stt_out_v2 buffer is nullptr");
  }

  // [3AHAL Customize plug-in]
  ai3a_result.p_ai3a_output_info_custom = ai3a_info->ai3a_output_info_custom;
}
void Hal3AImp::ConvertToResultTone(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_tone_result& tone_result) const {
  const tone_output_ctrl::type* const tone_info = handler.tone_info;
  tone_result.p_ltm_alg_data = tone_info->p_ltm_alg_data;
  tone_result.ltm_alg_data_size = tone_info->ltm_alg_data_size;
  tone_result.p_me_tcy_in_workbuf_data =
      tone_info->p_me_tcy_in_workbuf_data;
  tone_result.me_tcy_in_workbuf_data_size =
      tone_info->me_tcy_in_workbuf_data_size;
  tone_result.p_me_tcy_fst_o_data = tone_info->p_me_tcy_fst_o_data;
  tone_result.me_tcy_fst_o_data_size = tone_info->me_tcy_fst_o_data_size;
  tone_result.p_tcyso = tone_info->p_tcyso;
  tone_result.tcyso_size = tone_info->tcyso_size;
  tone_result.ltm_data.resize(sizeof(tone_info->ltm_meta_info));
  if (!memcpy(tone_result.ltm_data.editArray(), &(tone_info->ltm_meta_info),
      sizeof(tone_info->ltm_meta_info))) {
    HAL_LLSE1("memcpy error");
  }
  if (param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
    tone_result.ltm_data_w.resize(sizeof(tone_info->ltm_meta_info_w));
    if (!memcpy(tone_result.ltm_data_w.editArray(),
                &(tone_info->ltm_meta_info_w),
                sizeof(tone_info->ltm_meta_info_w))) {
      HAL_LLSE1("memcpy error");
    }
  }

  // [3AHAL Customize plug-in]
  tone_result.p_tone_output_info_custom = tone_info->tone_output_info_custom;
}

void Hal3AImp::ConvertToResultSensor(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            v1_0::mtk_sensor_result& sensor_result) const {
  const sensor_output_ctrl::type* const sensor_info = handler.sensor_info;
  sensor_flicker_result s_f_result = {};
  int index = sensor_info->flicker_primary_facing;
  if (index < 0) {
    index = 0;
    HAL_LLE1("flicker primary facing is less than 0");
  }
  if (sensor_info->flicker_primary_type == kSensorTypeFlicker) {
      s_f_result = sensor_info->flicker_info[index].result;
  } else {
      s_f_result = sensor_info->als_info[index].result;
  }
  sensor_result.flicker_status = s_f_result.flicker_status;
  sensor_result.flicker_confidence = s_f_result.flicker_confidence;
  sensor_result.flicker_frequency = s_f_result.flicker_frequency;
  sensor_result.flicker_ac_dc_ratio_x100 = s_f_result.flicker_ac_dc_ratio_x100;

  // [3AHAL Customize plug-in]
  sensor_result.p_sensor_output_info_custom =
      sensor_info->sensor_output_info_custom;
}
void Hal3AImp::ConvertToSetting3A(const Handler3AInfo& handler,
                            const mtk_3a_param& param,
                            const FlashCtrlPolicyOutput& flash_ctrl_policy,
                            mtk_hal3a_setting& hal3a_setting,
                            mtk_setting_result& setting_result) const {
  const hal3a_output_ctrl::type* const hal3a_info = handler.hal3a_info;
  const ae_output_ctrl::type* const ae_info = handler.ae_info;
  const awb_output_ctrl::type* const awb_info = handler.awb_info;
  const af_output_ctrl::type* const af_info = handler.af_info;
  const af_assist_output_ctrl::type* const afasst_info = handler.afasst_info;
  const lsc_output_ctrl::type* const lsc_info = handler.lsc_info;
  const tone_output_ctrl::type* const tone_info = handler.tone_info;
  const flash_output_ctrl::type* const flash_info = handler.flash_info;
  const flicker_output_ctrl::type* const flicker_info = handler.flicker_info;
  const ai3a_output_ctrl::type* const ai3a_info = handler.ai3a_info;

  CAM_ULOGM_ASSERT(hal3a_setting.raw_meta_va,
      "[%s] raw_meta_va is null!", __FUNCTION__);

  hal3a_setting.request_id = param.request_id;

  setting_result.request_id = hal3a_info->request_id;
  setting_result.flash_padding_sensor_line =
      flash_info->aeSetting.padding_sensor_line;
  setting_result.flash_padding_sensor_exp =
      flash_info->aeSetting.padding_sensor_exp;

  mtk_cam_uapi_meta_raw_stats_cfg& raw_meta =
      *(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
        hal3a_setting.raw_meta_va));
  raw_meta.ae_awb_enable =
      (awb_info->awb_enable || ae_info->ae_enable);
  raw_meta.af_enable = af_info->s_is_afhw_enable_p1;
  raw_meta.flk_enable = flicker_info->flickerEnable;
  raw_meta.tsf_enable = 1;
  raw_meta.wb_enable = awb_info->wb_enable;
  if (!memcpy(&(raw_meta.ae_param), &(ae_info->ae_stat_config),
         sizeof(raw_meta.ae_param)))
    HAL_LLSE1("memcpy error");
  if (!memcpy(&(raw_meta.flk_param), &(flicker_info->flk_stat_config),
         sizeof(raw_meta.flk_param)))
    HAL_LLSE1("memcpy error");
  if (!memcpy(&(raw_meta.tsf_param), &(lsc_info->tsf_stat_config),
         sizeof(raw_meta.tsf_param)))
    HAL_LLSE1("memcpy error");
  raw_meta.awb_param = awb_info->awb_stat_config;
  raw_meta.wb_param = awb_info->isp_awb_setting;
  raw_meta.af_param = af_info->af_stat_config;

  raw_meta.prot.awb_param.rot_cos = awb_info->rot_setting[0];
  raw_meta.prot.awb_param.rot_sin = awb_info->rot_setting[1];

  if (sizeof(raw_meta.prot.wb_param.debug_info) ==
      sizeof(awb_info->debug_info)) {
    if (!memcpy(&raw_meta.prot.wb_param.debug_info, &awb_info->debug_info,
           sizeof(raw_meta.prot.wb_param.debug_info)))
      HAL_LLSE1("memcpy error");
  } else {
    HAL_LLSW1("fail to get wb_param.debug_info");
  }

  raw_meta.prot.lsc_param = lsc_info->lsc_param;
  raw_meta.prot.lsc_enable = lsc_info->fgLscOnOff;
  raw_meta.prot.slk_param = lsc_info->slk_param;
  raw_meta.prot.tsfs_r1 = lsc_info->tsfs_r1;

  // LTMS & LTM Meta
  raw_meta.prot.ltms_param = tone_info->ltms_param;
  raw_meta.prot.ltms_r1 = tone_info->ltms_r1;
  raw_meta.prot.ltm_r1 = tone_info->ltm_r1;
#ifdef MTKCAM_ISP7_DEV
  raw_meta.prot.tcy_r2 = tone_info->tcy_r2;
#endif

  // PDE setting
  raw_meta.pde_enable = afasst_info->pde_param.pde_enable;
  if (!memcpy(&(raw_meta.pde_param), &(afasst_info->pde_param.pde_param),
         sizeof(raw_meta.pde_param)))
    HAL_LLSE1("memcpy error");
  raw_meta.pde_param.pd_table_offset = hal3a_setting.pde_info.pdi_table_offset;
  raw_meta.pde_param.pdi_max_size = hal3a_setting.pde_info.pdi_table_size;
  if (raw_meta.pde_param.pd_table_offset != 0) {
    uint8_t *pdi_meta =
        reinterpret_cast<uint8_t*>(hal3a_setting.raw_meta_va) +
        raw_meta.pde_param.pd_table_offset;
    if (raw_meta.pde_param.pdi_max_size > 0)
      if (!memcpy(pdi_meta, &(afasst_info->pde_param.pdi_tbl),
             raw_meta.pde_param.pdi_max_size))
        HAL_LLSE1("memcpy error");
    raw_meta.pde_param.pdo_max_size = hal3a_setting.pde_info.pdo_max_size;
  }

  // PDP setting
  {
    uint32_t pdp_req_num = 0;
    uint32_t pdp_used_num = afasst_info->pdp_param.used_num;
    const uint32_t* p_vc_feature = afasst_info->pdp_param.vc_feature;
    const mtk_cam_uapi_meta_mraw_stats_cfg* p_mraw_meta =
                                            afasst_info->pdp_param.mraw_meta;

    for (uint32_t i = 0; i < VC_MAX_NUM; i++) {
      if (hal3a_setting.mraw_meta[i]) {
        uint32_t found = 0;
        pdp_req_num++;
        // pdp setting
        for (uint32_t j = 0; j < pdp_used_num; j++) {
          if (i == p_vc_feature[j]) {
            *(hal3a_setting.mraw_meta[i]) = p_mraw_meta[j];
            found = 1;
            auto& r = *(hal3a_setting.mraw_meta[i]);
            if (r.mbn_param.mbn_dir <= 2) {
              if (r.mbn_param.mbn_pow == 0 &&
                  r.mbn_param.mbn_spar_pow == 0) {
                HAL_LLSE1(
                    "mraw_meta(VC:%d) error! pdp_num:%d "
                    "mraw_meta: VC:%d(%d/%d/%d/%d)",
                    i, pdp_used_num,
                    p_vc_feature[j],
                    r.mbn_param.mbn_dir,
                    r.mbn_param.mbn_pow,
                    r.mbn_param.mbn_spar_pow,
                    r.mbn_param.mbn_spar_hei);
              }
            } else if (r.mbn_param.mbn_dir == 3) {
              if (r.mbn_param.mbn_spar_hei == 0) {
                HAL_LLSE1(
                    "mraw_meta(VC:%d) error! pdp_num:%d "
                    "mraw_meta: VC:%d(%d/%d/%d/%d)",
                    i, pdp_used_num,
                    p_vc_feature[j],
                    r.mbn_param.mbn_dir,
                    r.mbn_param.mbn_pow,
                    r.mbn_param.mbn_spar_pow,
                    r.mbn_param.mbn_spar_hei);
              }
            }
            break;
          }
        }
        if (found == 0) {
          HAL_LLSE1(
              "mraw_meta(VC:%d) not found! pdp_num:%d "
              "mraw_meta: VC:%d(%d/%d/%d/%d) VC:%d(%d/%d/%d/%d)",
              i, pdp_used_num,
              p_vc_feature[0],
              p_mraw_meta[0].mbn_param.mbn_dir,
              p_mraw_meta[0].mbn_param.mbn_pow,
              p_mraw_meta[0].mbn_param.mbn_spar_pow,
              p_mraw_meta[0].mbn_param.mbn_spar_hei,
              p_vc_feature[1],
              p_mraw_meta[1].mbn_param.mbn_dir,
              p_mraw_meta[1].mbn_param.mbn_pow,
              p_mraw_meta[1].mbn_param.mbn_spar_pow,
              p_mraw_meta[1].mbn_param.mbn_spar_hei);
        }
      }
    }
  }
  // Sensor setting
  auto& sensor_setting = hal3a_setting.driver_setting->sensor_setting;
  sensor_setting.exposure.cnt = 0;
  sensor_setting.white_exposure.cnt = 0;
  sensor_setting.frame_rate = ae_info->ae_update_info.u2FrameRate_x10;
  sensor_setting.flicker_adjustment =
      flicker_info->flickerFrameRateActive;
  sensor_setting.exposure = ae_info->ae_exp_table;
  if (param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
    sensor_setting.white_exposure = ae_info->ae_exp_table_w;
  }
  bool test_pattern_mode_change = param.sensor_test_pattern
                      .test_pattern_mode.sensor_test_pattern_mode_change;
  if (ae_info->test_pattern_mode) {  // this command from ae mgr.
    sensor_setting.test_pattern = ae_info->test_pattern_mode;
  } else if (test_pattern_mode_change) {
    sensor_setting.test_pattern = param.sensor_test_pattern
                      .test_pattern_mode.sensor_test_pattern_mode;
    // R, G_b, G_r, B
    const mtk_sensor_test_pattern_data& test_pattern_data =
        param.sensor_test_pattern.test_pattern_data;
    sensor_setting.test_pattern_data.Channel_R =
        test_pattern_data.Channel_R;
    sensor_setting.test_pattern_data.Channel_Gb =
        test_pattern_data.Channel_Gb;
    sensor_setting.test_pattern_data.Channel_Gr =
        test_pattern_data.Channel_Gr;
    sensor_setting.test_pattern_data.Channel_B =
        test_pattern_data.Channel_B;
    sensor_setting.test_pattern_data.valid =
        test_pattern_data.valid;
  }
  if (param.ae_valid_exp > 0 && !param.skip_exposure) {
    // check if AE exposure count equals AE valid exposure number
    CAM_ULOGM_ASSERT(sensor_setting.exposure.cnt == param.ae_valid_exp,
        "[%s] req(#%#lx/#%d): exp_cnt(%u)/valid_exp(%d) no match!",
        __FUNCTION__, param.request_id, (int32_t)param.request_id,
        sensor_setting.exposure.cnt, param.ae_valid_exp);
  }

  // We are asked that return exp_cnt(0) if skip exoposure.
  // And whole sensor_setting.exposure will be ignored
  if (param.skip_exposure) {
    sensor_setting.exposure.cnt = 0;
  }

  // AWB setting
  if (param.capture_intent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE &&
      param.remosaic_enable &&
      param.imgo_type == NSIspTuning::ERawType_Pure) {
    sensor_setting.awb_gain_valid  = true;
    sensor_setting.awb_gain.abs_gain_gr = raw_meta.wb_param.gain_g;
    sensor_setting.awb_gain.abs_gain_r = raw_meta.wb_param.gain_r;
    sensor_setting.awb_gain.abs_gain_b = raw_meta.wb_param.gain_b;
    sensor_setting.awb_gain.abs_gain_gb = raw_meta.wb_param.gain_g;
  }
  HAL_LLSD1("cap_intent(%d), remosaic_enable(%d), imgo_type(%d)",
            param.capture_intent, param.remosaic_enable, param.imgo_type);

  // Flash setting
  {
    auto& flash_setting = hal3a_setting.driver_setting->flash_setting;
    // Slow sync main flash condition
    bool is_condition_on = flash_ctrl_policy.flash_on_by_drv &&
        (flash_ctrl_policy.flash_type == MtkFlashType::kSlowSyncMainFlash);

    if (is_condition_on) {
      flash_setting.device_id = flash_info->tgSetting.flashlightId;
      flash_setting.enable = flash_info->tgSetting.flashEnable;
      flash_setting.mode = flash_info->tgSetting.flashMode;
      flash_setting.pulse_number = flash_info->tgSetting.flashPulseNumber;
      flash_setting.offset = flash_info->tgSetting.flashOffset;
      flash_setting.high_width = flash_info->tgSetting.flashHighWidth;
      flash_setting.low_width = flash_info->tgSetting.flashLowWidth;
    } else {
      flash_setting.enable = false;
    }
  }
  // Ai3a setting
  {
    hal3a_setting.ai3ao_crop.p.x =
        ai3a_info->ai3ao_info.ai3ao_cfg.crop_rect_x;
    hal3a_setting.ai3ao_crop.p.y =
        ai3a_info->ai3ao_info.ai3ao_cfg.crop_rect_y;
    hal3a_setting.ai3ao_crop.s.w =
        ai3a_info->ai3ao_info.ai3ao_cfg.crop_rect_width;
    hal3a_setting.ai3ao_crop.s.h =
        ai3a_info->ai3ao_info.ai3ao_cfg.crop_rect_height;
  }
}
void Hal3AImp::ConvertToResultStdExif(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            mtk_3a_exif& standard_exif) const {
  const ae_output_ctrl::type* const ae_info = handler.ae_info;
  const awb_output_ctrl::type* const awb_info = handler.awb_info;
  const af_output_ctrl::type* const af_info = handler.af_info;
  auto& scene_mode = param.comm->scene_mode;

  // Standard Exif
  standard_exif.f_number = af_info->s_fnumber;
  standard_exif.focal_length = af_info->s_focal_length;
  standard_exif.awb_mode = awb_info->std_exif_awb_mode;
  standard_exif.light_source = awb_info->std_exif_light_source;
  standard_exif.ae_meter_mode = ae_info->ae_meter_mode;
  // change for ae_meter_mode
  auto ae_meter_mode  = ae_info->ae_meter_mode;
  switch (ae_meter_mode) {
  case LIB3A_AE_METERING_MODE_CENTER_WEIGHT :
    standard_exif.ae_meter_mode = eMeteringMode_Center;
    break;
  case LIB3A_AE_METERING_MODE_SOPT :
    standard_exif.ae_meter_mode = eMeteringMode_Spot;
    break;
  case LIB3A_AE_METERING_MODE_AVERAGE :
    standard_exif.ae_meter_mode = eMeteringMode_Average;
    break;
  default :
    standard_exif.ae_meter_mode =  eMeteringMode_Other;
    break;
  }
  standard_exif.ae_exp_bias = ae_info->ae_exp_bias;
  standard_exif.exposure_time =
    ae_info->sensor_param.u8ExposureTime;  // ns
  standard_exif.iso_speed = ae_info->sensor_param.u4Sensitivity;
  standard_exif.ae_brightness_value =
      ae_info->ae_update_info.i4BVvalue_x10;
  // Value will provide by Flash PolicyPhaseEnd
  standard_exif.flashlight_time_us = 0;

  switch (scene_mode) {
    case MTK_CONTROL_SCENE_MODE_PORTRAIT:
      standard_exif.exposure_program = kExpProgramId_Portrait;
      break;
    case MTK_CONTROL_SCENE_MODE_LANDSCAPE:
      standard_exif.exposure_program = kExpProgramId_Landscape;
      break;
    default:
      standard_exif.exposure_program = kExpProgramId_Normal;
      break;
  }

  switch (scene_mode) {
    case MTK_CONTROL_SCENE_MODE_DISABLED:
    case MTK_CONTROL_SCENE_MODE_NORMAL:
    case MTK_CONTROL_SCENE_MODE_NIGHT_PORTRAIT:
    case MTK_CONTROL_SCENE_MODE_THEATRE:
    case MTK_CONTROL_SCENE_MODE_BEACH:
    case MTK_CONTROL_SCENE_MODE_SNOW:
    case MTK_CONTROL_SCENE_MODE_SUNSET:
    case MTK_CONTROL_SCENE_MODE_STEADYPHOTO:
    case MTK_CONTROL_SCENE_MODE_FIREWORKS:
    case MTK_CONTROL_SCENE_MODE_SPORTS:
    case MTK_CONTROL_SCENE_MODE_PARTY:
    case MTK_CONTROL_SCENE_MODE_CANDLELIGHT:
      standard_exif.scene_cap_type = kCapTypeId_Standard;
      break;
    case MTK_CONTROL_SCENE_MODE_PORTRAIT:
      standard_exif.scene_cap_type = kCapTypeId_Portrait;
      break;
    case MTK_CONTROL_SCENE_MODE_LANDSCAPE:
      standard_exif.scene_cap_type = kCapTypeId_Landscape;
      break;
    case MTK_CONTROL_SCENE_MODE_NIGHT:
      standard_exif.scene_cap_type = kCapTypeId_Night;
      break;
    default:
      standard_exif.scene_cap_type = kCapTypeId_Standard;
      break;
  }
}
void Hal3AImp::ConvertToResultDbgInfo(const Handler3AInfo& handler,
                            const Mgr3AParam& /* param */,
                            AAA_DEBUG_INFO1_T& debug_3a_info,
                            AAA_DEBUG_INFO2_T& debug_isp_info) const {
  const ae_output_ctrl::type* const ae_info = handler.ae_info;
  const awb_output_ctrl::type* const awb_info = handler.awb_info;
  const af_output_ctrl::type* const af_info = handler.af_info;
  const af_assist_output_ctrl::type* const afasst_info = handler.afasst_info;
  const flash_output_ctrl::type* const flash_info = handler.flash_info;
  const lsc_output_ctrl::type* const lsc_info = handler.lsc_info;
  // debug exif
  debug_3a_info.hdr.u4KeyID = AAA_DEBUG_KEYID;
  debug_3a_info.hdr.u4ModuleCount = MODULE_NUM(7, 5);
  debug_3a_info.hdr.u4AEDebugInfoOffset = sizeof(debug_3a_info.hdr);
  debug_3a_info.hdr.u4AFDebugInfoOffset =
      debug_3a_info.hdr.u4AEDebugInfoOffset + sizeof(AE_DEBUG_INFO_T);
  debug_3a_info.hdr.u4FlashDebugInfoOffset =
      debug_3a_info.hdr.u4AFDebugInfoOffset + sizeof(AF_DEBUG_INFO_T);
  debug_3a_info.hdr.u4FlickerDebugInfoOffset =
      debug_3a_info.hdr.u4FlashDebugInfoOffset + sizeof(FLASH_DEBUG_INFO_T);
  debug_3a_info.hdr.u4ShadingDebugInfoOffset =
      debug_3a_info.hdr.u4FlickerDebugInfoOffset + sizeof(FLICKER_DEBUG_INFO_T);
  debug_3a_info.hdr.u4AEDebugDataOffset =
      debug_3a_info.hdr.u4ShadingDebugInfoOffset + sizeof(SHADING_DEBUG_INFO_T);
  debug_3a_info.hdr.u4StringDebugInfoOffset =
      debug_3a_info.hdr.u4AEDebugDataOffset + sizeof(AE_DEBUG_DATA_T);
  debug_isp_info.hdr.u4KeyID = ISP_DEBUG_KEYID;
  debug_isp_info.hdr.u4ModuleCount = MODULE_NUM(3, 2);
  debug_isp_info.hdr.u4AWBDebugInfoOffset = sizeof(debug_isp_info.hdr);
  debug_isp_info.hdr.u4ISPDebugInfoOffset =
      debug_isp_info.hdr.u4AWBDebugInfoOffset + sizeof(AWB_DEBUG_INFO_T) +
      sizeof(NSIspExifDebug::IspExifDebugInfo_T::Header);
  debug_isp_info.hdr.u4AWBDebugDataOffset =
      debug_isp_info.hdr.u4ISPDebugInfoOffset +
      sizeof(NSIspExifDebug::IspExifDebugInfo_T) -
      sizeof(NSIspExifDebug::IspExifDebugInfo_T::Header);
  // Common debug info
#define SET_COMM_INFO1(_module, _chksum, _ver)                    \
  {                                                               \
    debug_3a_info.hdr.rCommDebugInfo.r##_module.chkSum = _chksum; \
    debug_3a_info.hdr.rCommDebugInfo.r##_module.ver = _ver;       \
  }
#define SET_COMM_INFO2(_module, _chksum, _ver)                     \
  {                                                                \
    debug_isp_info.hdr.rCommDebugInfo.r##_module.chkSum = _chksum; \
    debug_isp_info.hdr.rCommDebugInfo.r##_module.ver = _ver;       \
  }
  debug_3a_info.hdr.rCommDebugInfo.u4Size =
      sizeof(debug_3a_info.hdr.rCommDebugInfo);
  SET_COMM_INFO1(AE, CHKSUM_DBG_AE_PARAM, AE_DEBUG_TAG_VERSION_DP)
  SET_COMM_INFO1(AF, CHKSUM_DBG_AF_PARAM, AF_DEBUG_TAG_VERSION_DP)
  SET_COMM_INFO1(FLASH, CHKSUM_DBG_FLASH_PARAM, FLASH_DEBUG_TAG_VERSION_DP)
  SET_COMM_INFO1(FLICKER, CHKSUM_DBG_FLICKER_PARAM,
                 FLICKER_DEBUG_TAG_VERSION_DP)
  SET_COMM_INFO1(SHADING, CHKSUM_DBG_SHADING_PARAM, SHAD_DEBUG_TAG_VERSION_DP)
  debug_isp_info.hdr.rCommDebugInfo.u4Size =
      sizeof(debug_isp_info.hdr.rCommDebugInfo);
  SET_COMM_INFO2(AWB, CHKSUM_DBG_AWB_PARAM, AWB_DEBUG_TAG_VERSION_DP)
  SET_COMM_INFO2(ISP, CHKSUM_DBG_ISP_PARAM, ISP_DEBUG_TAG_VERSION_DP)

  // Mgr debug info
  debug_3a_info.rAEDebugInfo = ae_info->exif_debug_info;
  debug_3a_info.rAEDebugData = ae_info->exif_debug_data;
  debug_3a_info.rAFDebugInfo = af_info->exif_debug_info;
  debug_3a_info.rFlashDebugInfo = flash_info->exif_debug_info;
  debug_3a_info.rShadigDebugInfo = lsc_info->exif_debug_info;
  debug_isp_info.rAWBDebugInfo = awb_info->exif_debug_info;
  debug_isp_info.rAWBDebugData = awb_info->exif_debug_data;
  // STRING INFO - AfAsst use it in ISP7s
  int str_cnt = 0;
  debug_3a_info.rStringDebugInfo.u4StrCount = str_cnt;
  debug_3a_info.rStringDebugInfo.u4Size = sizeof(STRING_DEBUG_INFO_T);
  if (!memcpy(debug_3a_info.rStringDebugInfo.u1StrData,
         afasst_info->exif_debug_data.dbg_data,
         sizeof(uint8_t) * STRING_DEBUG_INFO_SIZE))
    HAL_LLSE1("memcpy error");
}

int32_t Hal3AImp::ConvertToResultLens(const MgrAFParam& param,
                                    mtk_lens_result& result) const {
  auto& comm = param.comm;
  auto& idx = param.comm->sensor_idx;
  auto& dev = param.comm->sensor_static_info_array.at(idx).dev_id;
  // Update to data pool
  uint64_t id = 0;
  af_output_ctrl::Value af_out = {};
  const af_output_ctrl::type* af_info = nullptr;
  ReadLastInfo<af_output_ctrl>(m_3a_output->af, af_out, af_info);

  result.af_state = af_info->af_state;
  result.is_focus_finish = af_info->res_is_focus_finish;
  result.lens_position = af_info->focus_move_next_pos;
  // TO-DO (Muse Sie & AF Mgr)
  result.ozoom_param.focus_target = af_info->focus_move_next_pos;
  result.ozoom_param.focus_exc = af_info->focus_excitation;
  result.ozoom_param.focus_speed = af_info->focus_move_speed;
  result.ozoom_param.zoom_target = af_info->zoom_move_next_pos;
  result.ozoom_param.zoom_exc = af_info->zoom_excitation;
  result.ozoom_param.zoom_speed = af_info->zoom_move_speed;

  return 0;
}

int32_t Hal3AImp::ConvertToPartialResult(const Handler3AInfo& handler,
                  v1_0::mtk_hal3a_partial_result& partail_result,
                  bool is_2A) {
  if (!is_2A) {
    partail_result.af_state = handler.af_info->af_state;
#if HAL3A_CUSTOM_FLOW
    partail_result.custom_result.p_af_output_info_custom =
                   handler.af_info->af_output_info_custom;
#endif
    return 0;
  }

  partail_result.ae_seamless_smooth_result = handler.ae_info->
          ae_update_info.ae_vhdr_reconfig_info.i4AESeamlessSmoothResult;
#if HAL3A_CUSTOM_FLOW
  // custom result
  mtk_3a_result_custom& r_result_custom = partail_result.custom_result;
  r_result_custom.p_ae_output_info_custom =
                  handler.ae_info->ae_output_info_custom;
  r_result_custom.p_awb_output_info_custom =
                  handler.awb_info->awb_output_info_custom;
  r_result_custom.p_flash_output_info_custom =
                  handler.flash_info->flash_output_info_custom;
  r_result_custom.p_flicker_output_info_custom =
                  handler.flicker_info->flicker_output_info_custom;
  r_result_custom.p_af_assist_output_info_custom =
                  handler.afasst_info->af_assist_output_info_custom;
  r_result_custom.p_lsc_output_info_custom =
                  handler.lsc_info->lsc_output_info_custom;
  r_result_custom.p_ir_output_info_custom =
                  handler.ir_info->ir_output_info_custom;
  r_result_custom.p_ai3a_output_info_custom =
                  handler.ai3a_info->ai3a_output_info_custom;
  r_result_custom.p_tone_output_info_custom =
                  handler.tone_info->tone_output_info_custom;
  r_result_custom.p_sensor_output_info_custom =
                  handler.sensor_info->sensor_output_info_custom;
#endif
  return 0;
}
