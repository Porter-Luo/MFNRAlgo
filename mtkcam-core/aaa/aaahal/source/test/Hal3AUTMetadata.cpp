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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "Hal3AUTMetadata"
#define CAM_ULOG_MODULE_ID "MOD_ULOG"

#include <string>
#include <memory>
#include <vector>
#include "mtkcam-core/aaa/aaahal/source/test/Hal3AUTMetadata.h"

using mtk::hal3a::GET_ENTRY_ARRAY;
using mtk::hal3a::mtk_3a_static_info;
using mtk::hal3a::QUERY_ENTRY_SINGLE;
using mtk::hal3a::UPDATE_ENTRY_SINGLE;
using mtk::hal3a::UPDATE_ENTRY_ARRAY;

namespace NSCam {

Hal3AUTMetadata::Hal3AUTMetadata() {
  // default
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AE_MODE,
                      (uint8_t)MTK_CONTROL_AE_MODE_ON);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AWB_MODE,
                      (uint8_t)MTK_CONTROL_AWB_MODE_AUTO);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AF_MODE,
                      (uint8_t)MTK_CONTROL_AF_MODE_AUTO);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_FLASH_MODE,
                      (uint8_t)MTK_FLASH_MODE_OFF);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_CAPTURE_INTENT,
                      (uint8_t)MTK_CONTROL_CAPTURE_INTENT_PREVIEW);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                      (uint8_t)MTK_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AF_TRIGGER,
                      (uint8_t)MTK_CONTROL_AF_TRIGGER_IDLE);
}

void Hal3AUTMetadata::set_ae_precapture() {
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                      (uint8_t)MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START);
}

void Hal3AUTMetadata::set_af_trigger() {
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AF_TRIGGER,
                      (uint8_t)MTK_CONTROL_AF_TRIGGER_START);
}

void Hal3AUTMetadata::set_ae_af_preflash() {
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AE_MODE,
                      (uint8_t)MTK_CONTROL_AE_MODE_ON_ALWAYS_FLASH);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                      (uint8_t)MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AF_TRIGGER,
                      (uint8_t)MTK_CONTROL_AF_TRIGGER_START);
}

void Hal3AUTMetadata::set_ae_af_torch() {
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AE_MODE,
                      (uint8_t)MTK_CONTROL_AE_MODE_ON);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                      (uint8_t)MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AF_TRIGGER,
                      (uint8_t)MTK_CONTROL_AF_TRIGGER_START);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_FLASH_MODE,
                      (uint8_t)MTK_FLASH_MODE_TORCH);
}

void Hal3AUTMetadata::set_flash_capture() {
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_CAPTURE_INTENT,
                      (uint8_t)MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_CONTROL_AE_MODE,
                      (uint8_t)MTK_CONTROL_AE_MODE_ON);
  UPDATE_ENTRY_SINGLE(&m_set.appMeta, MTK_FLASH_MODE,
                      (uint8_t)MTK_FLASH_MODE_SINGLE);
}

void Hal3AUTMetadata::set_sync_ctrl(int32_t sync2a_mode, int32_t syncaf_mode,
  std::vector<MINT32> masterslaveIds, int32_t awb_master) {
  IMetadata::IEntry entry =
    m_set.halMeta.entryFor(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE);
  entry.clear();
  for (int i = 0; i < masterslaveIds.size(); i++) {
    entry.push_back(masterslaveIds[i], Type2Type<MINT32>());
  }
  m_set.halMeta.update(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE, entry);
  UPDATE_ENTRY_SINGLE(&m_set.halMeta, MTK_MULTI_CAM_SYNC2A_MODE,
                      sync2a_mode);
  UPDATE_ENTRY_SINGLE(&m_set.halMeta, MTK_MULTI_CAM_SYNCAF_MODE,
                      syncaf_mode);
  UPDATE_ENTRY_SINGLE(&m_set.halMeta, MTK_MULTI_CAM_3AAWB_PREVIOUS_MASTER,
                      awb_master);
  UPDATE_ENTRY_SINGLE(&m_set.halMeta, MTK_MULTI_CAM_3AAWB_MASTER,
                      awb_master);
}

void Hal3AKeyMeta::dump() {
  char debug_log[600];
  int32_t debug_length = snprintf(
      debug_log, sizeof(debug_log),
      "AE(%hhu)/AWB(%hhu)/AF(%hhu)/Flash(%hhu)/SubFlash(%hhu)/FLK(%hhu)/"
      "Lens(%hhu)/abrMode(%hhu)/reqEXIF(%hhu)/"
      "AEmtrMode(%hhu,%hhu,%hhu)/CCG(%f,%f,%f,%f)/"
      "FocD(%f)/Fnum(%f)/FocL(%f)/FocR(%f,%f)/"
      "ISO(%d)/ZRatio(%d)/Zstop(%d)/CT(%d)/sensorG(%d)/lensP(%d)/"
      "AWBrange(%d,%d)/AWBGain(%d,%d,%d)/autoHDR(%d)/ispG(%d)/luxindx(%d)/"
      "panelRGB(%d)/Fclb(%d)/"
      "expT(%ld)/frameD(%ld)/"
      "EXIF:Fnum(%d)/FocL(%d)/AWBmode(%d)/Lights(%d)/expP(%d)/scnType(%d)/"
      "flashT(%d)/aeMtrMode(%d)/EXPbias(%d)/expT(%d)/ISO(%d)",
      ae_state, awb_state, af_state, flash_state, sub_flash_state,
      flicker_state, lens_state, aberration_mode,
      is_get_exif, ae_metering_mode[0], ae_metering_mode[1],
      ae_metering_mode[2], color_correct_gain[0], color_correct_gain[1],
      color_correct_gain[2], color_correct_gain[3],

      lens_focus_distance, f_number, focus_length, lens_focus_range[0],
      lens_focus_range[1],

      sensor_sensitivity, lens_zoom_ratio, lens_zoom_stop,
      awb_color_temperature, sensor_gain, lens_position,
      awb_available_range[0], awb_available_range[1], awb_gain[0], awb_gain[1],
      awb_gain[2], auto_hdr_result, isp_gain, lux_index, panel_rgb,
      flash_cali_result,

      sensor_exposure_time, sensor_frame_duration,

      standard_exif.f_number, standard_exif.focal_length,
      standard_exif.awb_mode, standard_exif.light_source,
      standard_exif.exposure_program, standard_exif.scene_cap_type,
      standard_exif.flashlight_time_us, standard_exif.ae_meter_mode,
      standard_exif.ae_exp_bias, standard_exif.exposure_time,
      standard_exif.iso_speed);
  if (debug_length < 0)
    HAL_LLW1("snprintf error(%s)", strerror(errno));
  HAL_LLD1("[%s] %s\n", __FUNCTION__, debug_log);
  // printf("[%s] %s\n", __FUNCTION__, debug_log);
}

void Hal3AKeyMeta::simP1get(const NSCam::IMetadata& _appMeta,
                            const NSCam::IMetadata& _halMeta) {
  QUERY_ENTRY_SINGLE<MFLOAT>(_appMeta, MTK_LENS_APERTURE, &f_number);
  QUERY_ENTRY_SINGLE<MFLOAT>(_appMeta, MTK_LENS_FOCAL_LENGTH, &focus_length);

  QUERY_ENTRY_SINGLE<MUINT8>(_appMeta, MTK_CONTROL_AE_STATE, &ae_state);
  QUERY_ENTRY_SINGLE<MINT64>(_appMeta, MTK_SENSOR_EXPOSURE_TIME,
                             &sensor_exposure_time);
  QUERY_ENTRY_SINGLE<MINT64>(_appMeta, MTK_SENSOR_FRAME_DURATION,
                             &sensor_frame_duration);
  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_SENSOR_SENSITIVITY,
                             &sensor_sensitivity);
  // UPDATE_MEMORY(_halMeta, MTK_3A_AE_PERFRAME_RESULT,
  // result.ae_result.perframe_output); AF
  QUERY_ENTRY_SINGLE<MUINT8>(_appMeta, MTK_CONTROL_AF_STATE, &af_state);
  QUERY_ENTRY_SINGLE<MUINT8>(_appMeta, MTK_LENS_STATE, &lens_state);
  QUERY_ENTRY_SINGLE<MFLOAT>(_appMeta, MTK_LENS_FOCUS_DISTANCE,
                             &lens_focus_distance);
  GET_ENTRY_ARRAY(_appMeta, MTK_LENS_FOCUS_RANGE, lens_focus_range, 2);
  // (MFLOAT*)result.af_result.lens_focus_range.data(), kNumLensFocusRange);
  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_3A_FEATURE_AF_ZOOM_RATIO_VALUE,
                             &lens_zoom_ratio);
  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_3A_FEATURE_AF_ZOOM_STOP,
                             &lens_zoom_stop);
  // UPDATE_MEMORY(_halMeta, MTK_3A_AF_PERFRAME_RESULT,
  // result.af_result.perframe_output); AWB
  QUERY_ENTRY_SINGLE<MUINT8>(_appMeta, MTK_CONTROL_AWB_STATE, &awb_state);

  QUERY_ENTRY_SINGLE<MUINT8>(_appMeta, MTK_COLOR_CORRECTION_ABERRATION_MODE,
                             &aberration_mode);
  GET_ENTRY_ARRAY(_appMeta, MTK_COLOR_CORRECTION_GAINS, color_correct_gain, 4);
  // (MFLOAT*)result.awb_result.color_correct_gain.data(), kMaxColorGainsCount);
  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_3A_FEATURE_AWB_COLOR_TEMPERATURE,
                             &awb_color_temperature);
  QUERY_ENTRY_SINGLE<MUINT8>(_appMeta, MTK_FLASH_STATE, &flash_state);
  // UPDATE_MEMORY(_halMeta, MTK_3A_FLASH_PERFRAME_RESULT,
  // result.flash_result.perframe_output); Flicker
  QUERY_ENTRY_SINGLE<MUINT8>(_appMeta, MTK_STATISTICS_SCENE_FLICKER,
                             &flicker_state);
  QUERY_ENTRY_SINGLE<MINT32>(_halMeta, MTK_ANALOG_GAIN, &sensor_gain);

  QUERY_ENTRY_SINGLE<MINT32>(_halMeta, MTK_3A_AF_LENS_POSITION, &lens_position);
  // update MStream/Stagger AE exposure array for EIS
  QUERY_ENTRY_SINGLE<MINT32>(_halMeta, MTK_AWB_RGAIN, &awb_gain[0]);
  QUERY_ENTRY_SINGLE<MINT32>(_halMeta, MTK_AWB_GGAIN, &awb_gain[1]);
  QUERY_ENTRY_SINGLE<MINT32>(_halMeta, MTK_AWB_BGAIN, &awb_gain[2]);

  // QUERY_ENTRY_SINGLE(_halMeta, MTK_LSC_TBL_DATA, &r_lsc_data);

  QUERY_ENTRY_SINGLE(_halMeta, MTK_HAL_REQUEST_REQUIRE_EXIF, &is_get_exif);
  if (is_get_exif) {
    IMetadata metaExif;
    QUERY_ENTRY_SINGLE(_halMeta, MTK_3A_EXIF_METADATA, &metaExif);

    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_AWB_MODE,
                               &standard_exif.awb_mode);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_LIGHT_SOURCE,
                               &standard_exif.light_source);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_EXP_PROGRAM,
                               &standard_exif.exposure_program);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_SCENE_CAP_TYPE,
                               &standard_exif.scene_cap_type);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_FLASH_LIGHT_TIME_US,
                               &standard_exif.flashlight_time_us);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_AE_METER_MODE,
                               &standard_exif.ae_meter_mode);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_AE_EXP_BIAS,
                               &standard_exif.ae_exp_bias);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_CAP_EXPOSURE_TIME,
                               &standard_exif.exposure_time);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_AE_ISO_SPEED,
                               &standard_exif.iso_speed);
    // lens from static metadata
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_FNUMBER,
                               &standard_exif.f_number);
    QUERY_ENTRY_SINGLE<MINT32>(metaExif, MTK_3A_EXIF_FOCAL_LENGTH,
                               &standard_exif.focal_length);
  }
  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_HDR_FEATURE_HDR_DETECTION_RESULT,
                             &auto_hdr_result);
  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_3A_FEATURE_AE_SENSOR_GAIN_VALUE,
                             &sensor_gain);
  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_3A_FEATURE_AE_ISP_GAIN_VALUE,
                             &isp_gain);
  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_3A_FEATURE_AE_LUX_INDEX_VALUE,
                             &lux_index);
  GET_ENTRY_ARRAY(_appMeta, MTK_3A_FEATURE_AE_AVAILABLE_METERING,
                  ae_metering_mode, 3);

  GET_ENTRY_ARRAY(_appMeta, MTK_3A_FEATURE_AWB_AVAILABL_RANGE,
                  awb_available_range, 2);

  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_3A_FEATURE_AWB_CCT, &panel_rgb);

  QUERY_ENTRY_SINGLE<MINT32>(_appMeta, MTK_FLASH_FEATURE_CALIBRATION_RESULT,
                             &flash_cali_result);
  QUERY_ENTRY_SINGLE<MUINT8>(_appMeta, MTK_FLASH_FEATURE_CUSTOMIZED_RESULT,
                             &sub_flash_state);
}

void
Hal3AKeyMeta::simMgrsReturned(
              std::shared_ptr<mtk_3a_frame_info> _frame_info,
              mtk_3a_result& _3a_result,
              mtk_3a_static_info _static_info) {
  ae_state = _3a_result.ae_result.ae_state;
  awb_state = _3a_result.awb_result.awb_state;
  af_state = _3a_result.af_result.af_state;
  flash_state = _frame_info->flash_ctrl_policy.flash_state;
  sub_flash_state = _frame_info->flash_ctrl_policy.sub_flash_state;
  flicker_state = _3a_result.flk_result.flicker_state;
  lens_state = _3a_result.af_result.lens_state;
  aberration_mode = MTK_COLOR_CORRECTION_ABERRATION_MODE_OFF;  // _3a_result.
  is_get_exif = _frame_info->r_3a_param.get_exif;
  ae_metering_mode[0] = 0;                   // MetadataHelper generated
  ae_metering_mode[1] = 1;
  ae_metering_mode[2] = 2;
  color_correct_gain[0] = _3a_result.awb_result.color_correct_gain[0];
  color_correct_gain[1] = _3a_result.awb_result.color_correct_gain[1];
  color_correct_gain[2] = _3a_result.awb_result.color_correct_gain[2];
  color_correct_gain[3] = _3a_result.awb_result.color_correct_gain[3];
  lens_focus_distance = _3a_result.af_result.lens_focus_distance;
  f_number = _static_info.f_number;
  focus_length = _static_info.focus_length;
  lens_focus_range[0] = _3a_result.af_result.lens_focus_range[0];
  lens_focus_range[1] = _3a_result.af_result.lens_focus_range[1];
  sensor_sensitivity = _3a_result.ae_result.sensor_sensitivity;
  lens_zoom_ratio = _3a_result.af_result.lens_zoom_ratio;
  lens_zoom_stop = _3a_result.af_result.lens_zoom_stop;
  awb_color_temperature = _3a_result.awb_result.awb_color_temperature;
  sensor_gain = _3a_result.ae_result.sensor_gain;
  lens_position = _3a_result.af_result.lens_position;
  awb_available_range[0] = _3a_result.awb_result.awb_available_range[0];
  awb_available_range[1] = _3a_result.awb_result.awb_available_range[1];
  awb_gain[0] = _3a_result.awb_result.awb_gain[0];
  awb_gain[1] = _3a_result.awb_result.awb_gain[1];
  awb_gain[2] = _3a_result.awb_result.awb_gain[2];
  auto_hdr_result = 0;  // MetadataHelper generated
  isp_gain = _3a_result.ae_result.isp_gain;
  lux_index = _3a_result.ae_result.lux_index;
  panel_rgb = _3a_result.flash_result.panel_rgb;
  flash_cali_result = _3a_result.flash_result.flash_cali_result;
  sensor_exposure_time = _3a_result.ae_result.sensor_exposure_time;
  sensor_frame_duration = _3a_result.ae_result.sensor_frame_duration;
  standard_exif.f_number = _static_info.f_number * 1000;
  standard_exif.focal_length = _static_info.focus_length * 1000;
  standard_exif.awb_mode = _3a_result.standard_exif.awb_mode;
  standard_exif.light_source = _3a_result.standard_exif.light_source;
  standard_exif.exposure_program = _3a_result.standard_exif.exposure_program;
  standard_exif.scene_cap_type = _3a_result.standard_exif.scene_cap_type;
  standard_exif.flashlight_time_us =
      _frame_info->flash_ctrl_policy.flashlight_by_flash;
  standard_exif.ae_meter_mode = _3a_result.standard_exif.ae_meter_mode;
  standard_exif.ae_exp_bias = _3a_result.standard_exif.ae_exp_bias;
  standard_exif.exposure_time = _3a_result.standard_exif.exposure_time;
  standard_exif.iso_speed = _3a_result.standard_exif.iso_speed;
}

bool Hal3AKeyMeta::operator==(const Hal3AKeyMeta& other) {
#define CHECK_META_DIFF(member)                                     \
  do {                                                              \
    if (member != other.member) {                                   \
      all_diff += string(#member) + '(' + to_string(member) + '/' + \
                  to_string(other.member) + string("),");           \
    }                                                               \
  } while (0)

  string all_diff = "";

  CHECK_META_DIFF(ae_state);
  CHECK_META_DIFF(awb_state);
  CHECK_META_DIFF(af_state);
  CHECK_META_DIFF(flash_state);
  CHECK_META_DIFF(sub_flash_state);
  CHECK_META_DIFF(flicker_state);
  CHECK_META_DIFF(lens_state);
  CHECK_META_DIFF(aberration_mode);
  CHECK_META_DIFF(is_get_exif);
  CHECK_META_DIFF(ae_metering_mode[0]);
  CHECK_META_DIFF(ae_metering_mode[1]);
  CHECK_META_DIFF(ae_metering_mode[2]);
  CHECK_META_DIFF(color_correct_gain[0]);
  CHECK_META_DIFF(color_correct_gain[1]);
  CHECK_META_DIFF(color_correct_gain[2]);
  CHECK_META_DIFF(color_correct_gain[3]);
  CHECK_META_DIFF(lens_focus_distance);
  CHECK_META_DIFF(f_number);
  CHECK_META_DIFF(focus_length);
  CHECK_META_DIFF(lens_focus_range[0]);
  CHECK_META_DIFF(lens_focus_range[1]);
  CHECK_META_DIFF(sensor_sensitivity);
  CHECK_META_DIFF(lens_zoom_ratio);
  CHECK_META_DIFF(lens_zoom_stop);
  CHECK_META_DIFF(awb_color_temperature);
  CHECK_META_DIFF(sensor_gain);
  CHECK_META_DIFF(lens_position);
  CHECK_META_DIFF(awb_available_range[0]);
  CHECK_META_DIFF(awb_available_range[1]);
  CHECK_META_DIFF(awb_gain[0]);
  CHECK_META_DIFF(awb_gain[1]);
  CHECK_META_DIFF(awb_gain[2]);
  CHECK_META_DIFF(auto_hdr_result);
  CHECK_META_DIFF(isp_gain);
  CHECK_META_DIFF(lux_index);
  CHECK_META_DIFF(panel_rgb);
  CHECK_META_DIFF(flash_cali_result);
  CHECK_META_DIFF(sensor_exposure_time);
  CHECK_META_DIFF(sensor_frame_duration);
  if (is_get_exif) {
    CHECK_META_DIFF(standard_exif.f_number);
    CHECK_META_DIFF(standard_exif.focal_length);
    CHECK_META_DIFF(standard_exif.awb_mode);
    CHECK_META_DIFF(standard_exif.light_source);
    CHECK_META_DIFF(standard_exif.exposure_program);
    CHECK_META_DIFF(standard_exif.scene_cap_type);
    CHECK_META_DIFF(standard_exif.flashlight_time_us);
    CHECK_META_DIFF(standard_exif.ae_meter_mode);
    CHECK_META_DIFF(standard_exif.ae_exp_bias);
    CHECK_META_DIFF(standard_exif.exposure_time);
    CHECK_META_DIFF(standard_exif.iso_speed);
  }

  if (all_diff.size()) {
    HAL_LLD1("%s\n", all_diff.c_str());
  } else {
    HAL_LLD1("Two KeyMeta are identical!\n");
  }

  return !all_diff.size();
}

void Hal3ATransferMeta::simMWInputMeta(Hal3AUTMetadata& cur_frame) {
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_MODE, control_mode);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_SCENE_MODE,
                      scene_mode);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_CAPTURE_INTENT,
                      capture_intent);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_AE_LOCK, ae_lock);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_AE_MODE, ae_mode);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta,
                      MTK_CONTROL_AE_PRECAPTURE_TRIGGER, ae_precap_trigger);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_AE_ANTIBANDING_MODE,
                      ae_anti_banding_mode);
  UPDATE_ENTRY_ARRAY(&cur_frame.m_set.appMeta, MTK_CONTROL_AE_TARGET_FPS_RANGE,
                     std::vector<int32_t>{ae_min_fps, ae_max_fps}.data(), 2);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_SENSOR_FRAME_DURATION,
                      sensor_frame_duration);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_SENSOR_EXPOSURE_TIME,
                      sensor_exposure);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_SENSOR_SENSITIVITY,
                      sensor_sensitivity);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta,
                      MTK_CONTROL_AE_EXPOSURE_COMPENSATION, ae_exp_index);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_BLACK_LEVEL_LOCK,
                      black_level_lock);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_AWB_LOCK, awb_lock);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_AWB_MODE, awb_mode);
  UPDATE_ENTRY_ARRAY(&cur_frame.m_set.appMeta, MTK_COLOR_CORRECTION_GAINS,
                      color_correct_gain, 4);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_AF_MODE, af_mode);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_CONTROL_AF_TRIGGER,
                      af_trigger);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_LENS_FOCUS_DISTANCE,
                      af_focus_distance);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_FLASH_MODE, strobe_mode);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_SHADING_MODE, shading_mode);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta,
                      MTK_STATISTICS_LENS_SHADING_MAP_MODE, shadingmap_mode);
  UPDATE_ENTRY_SINGLE(&cur_frame.m_set.appMeta, MTK_TONEMAP_MODE, tonemap_mode);
}

void Hal3ATransferMeta::dump(mtk_3a_param& output_param) {
  char ae_debug_log[200];
  int32_t ae_debug_length = snprintf(
      ae_debug_log, sizeof(ae_debug_log),
      "AE(L:%d,M:%d,Trig:%d,ANTI:%d,D:%ld,E:%ld,S:%d,Idx:%d,Fps:%d/%d,B:%d)\n",
      output_param.ae_lock, output_param.ae_mode,
      output_param.ae_precap_trigger, output_param.ae_anti_banding_mode,
      output_param.sensor_frame_duration, output_param.sensor_exposure,
      output_param.sensor_sensitivity, output_param.ae_exp_index,
      output_param.ae_min_fps, output_param.ae_max_fps,
      output_param.black_level_lock);
  if (ae_debug_length < 0)
    HAL_LLW1("snprintf error(%s)", strerror(errno));

  char af_debug_log[200];
  int32_t af_debug_length = snprintf(
      af_debug_log, sizeof(af_debug_log),
      "AF(M:%d,Trig:%d,Dst:%f)\n", output_param.af_mode,
      output_param.af_trigger, output_param.af_focus_distance);
  if (af_debug_length < 0)
    HAL_LLW1("snprintf error(%s)", strerror(errno));

  char awb_debug_log[200];
  int32_t awb_debug_length = snprintf(
      awb_debug_log, sizeof(awb_debug_log),
      "AWB(L:%d,M:%d,CCM:%d,CCG:%f/%f/%f/%f",
      output_param.awb_lock, output_param.awb_mode,
      output_param.color_correct_mode, output_param.color_correct_gain[0],
      output_param.color_correct_gain[1],
      output_param.color_correct_gain[2],
      output_param.color_correct_gain[3]);
  if (awb_debug_length < 0)
    HAL_LLW1("snprintf error(%s)", strerror(errno));

  char common_debug_log[200];
  int32_t common_debug_length = snprintf(
      common_debug_log, sizeof(common_debug_log),
      "\nCMN(Req:%d,Repeat:%d,Exif:%d,Zoom:%d,Dummy:%d,Crop:%d/%d/%d/"
      "%d,CropN:%d/%d/%d/%d)\n",
      (int32_t)output_param.request_id, output_param.repeat_tag,
      output_param.get_exif, output_param.zoom_ratio,
      output_param.is_dummy_request, output_param.prv_crop_region.left,
      output_param.prv_crop_region.top, output_param.prv_crop_region.right,
      output_param.prv_crop_region.bottom,
      output_param.prv_crop_normalize_region.left,
      output_param.prv_crop_normalize_region.top,
      output_param.prv_crop_normalize_region.right,
      output_param.prv_crop_normalize_region.bottom);
  if (common_debug_length < 0)
    HAL_LLW1("snprintf error(%s)", strerror(errno));

  HAL_LLD1("[%s] %s %s %s %s", __FUNCTION__, common_debug_log, ae_debug_log,
           af_debug_log, awb_debug_log);
  if (printf("[%s] %s %s %s %s\n", __FUNCTION__, common_debug_log, ae_debug_log,
         af_debug_log, awb_debug_log) < 0)
    HAL_LLE1("printf error\n");
}

bool Hal3ATransferMeta::check(mtk_3a_param& param) {
#define CHECK_PARAM_DIFF(member)                                    \
  do {                                                              \
    if (member != param.member) {                                   \
      all_diff += string(#member) + '(' + to_string(member) + '/' + \
                  to_string(param.member) + string("),");           \
    }                                                               \
  } while (0)

  string all_diff = "";

  CHECK_PARAM_DIFF(control_mode);
  CHECK_PARAM_DIFF(scene_mode);
  CHECK_PARAM_DIFF(capture_intent);
  // ae tag
  CHECK_PARAM_DIFF(ae_lock);
  CHECK_PARAM_DIFF(ae_mode);
  CHECK_PARAM_DIFF(ae_precap_trigger);
  CHECK_PARAM_DIFF(ae_anti_banding_mode);
  CHECK_PARAM_DIFF(sensor_frame_duration);
  CHECK_PARAM_DIFF(sensor_exposure);
  CHECK_PARAM_DIFF(sensor_sensitivity);
  CHECK_PARAM_DIFF(ae_exp_index);
  param.ae_min_fps /= 1000;
  CHECK_PARAM_DIFF(ae_min_fps);
  param.ae_max_fps /= 1000;
  CHECK_PARAM_DIFF(ae_max_fps);
  CHECK_PARAM_DIFF(black_level_lock);
  // af tag
  CHECK_PARAM_DIFF(af_mode);
  CHECK_PARAM_DIFF(af_trigger);
  CHECK_PARAM_DIFF(af_focus_distance);
  // awb tag
  CHECK_PARAM_DIFF(awb_lock);
  CHECK_PARAM_DIFF(awb_mode);
  CHECK_PARAM_DIFF(color_correct_mode);
  CHECK_PARAM_DIFF(color_correct_gain[0]);
  CHECK_PARAM_DIFF(color_correct_gain[1]);
  CHECK_PARAM_DIFF(color_correct_gain[2]);
  CHECK_PARAM_DIFF(color_correct_gain[3]);
  // flash
  CHECK_PARAM_DIFF(strobe_mode);
  // shading
  CHECK_PARAM_DIFF(shading_mode);
  CHECK_PARAM_DIFF(shadingmap_mode);
  CHECK_PARAM_DIFF(tonemap_mode);

  if (all_diff.size()) {
    HAL_LLD1("%s\n", all_diff.c_str());
  } else {
    HAL_LLD1("Metadata to 3AHAL param are identical!\n");
  }

  return !all_diff.size();
}

}  // namespace NSCam
