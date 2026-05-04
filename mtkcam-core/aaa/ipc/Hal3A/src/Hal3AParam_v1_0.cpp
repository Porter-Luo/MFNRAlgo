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

#define LOG_TAG "Hal3AParam_v1_0"

#include <Hal3AParam_v1_0.h>
#include <IPCCommon.h>
#include <IPCLog.h>
#include <algorithm>
#include <vector>

namespace mtk {
namespace ipc {
namespace hal3a_v1_0 {

/**
 * Buffer
 */
void Buffer::set(const int32_t inHandle, const int inFd) {
  handle = inHandle;
  fd = inFd;
}

void Buffer::get(int32_t& outHandle) {
  outHandle = handle;
}

/**
 * mtk_hal3a_config
 */
mtk_hal3a_config& mtk_hal3a_config::operator=(
    const mtk::hal3a::v1_0::mtk_hal3a_config& config) {
  subsample_count = config.subsample_count;
  request_count = config.request_count;
  sensor_mode = config.sensor_mode;
  sensor_dev = config.sensor_dev;
  sensor_id = config.sensor_id;
  sensor_tg_width = config.sensor_tg_width;
  sensor_tg_height = config.sensor_tg_height;
  bit_mode = config.bit_mode;
  return *this;
}

void mtk_hal3a_config::copyTo(mtk::hal3a::v1_0::mtk_hal3a_config& config) {
  config.subsample_count = subsample_count;
  config.request_count = request_count;
  config.sensor_mode = sensor_mode;
  config.sensor_dev = sensor_dev;
  config.sensor_id = sensor_id;
  config.sensor_tg_width = sensor_tg_width;
  config.sensor_tg_height = sensor_tg_height;
  config.bit_mode = bit_mode;
}

/**
 * mtk_3a_init
 */
mtk_3a_init& mtk_3a_init::operator=(const mtk::hal3a::v1_0::mtk_3a_init& init) {
  sensor_static_info_array = init.sensor_static_info_array;
  sensor_init_dynamic_info = init.sensor_init_dynamic_info;

  gyro_mv_size = init.gyro_mv_size;
  gyro_num_size = init.gyro_num_size;
  is_vcm_support = init.is_vcm_support;
  is_ircut_support = init.is_ircut_support;
  is_ozoom_support = init.is_ozoom_support;
  flash_hw_support = init.flash_hw_support;

  memcpy(&flash_capability, &(init.flash_capability), sizeof(flash_capability));
  memcpy(&cal_data, &(init.cal_data), sizeof(cal_data));
  memcpy(&cal_aa, &(init.cal_aa), sizeof(cal_aa));
  memcpy(&cal_lsc, &(init.cal_lsc), sizeof(cal_lsc));
  memcpy(&cal_pdaf, &(init.cal_pdaf), sizeof(cal_pdaf));

  return *this;
}

void mtk_3a_init::copyTo(mtk::hal3a::v1_0::mtk_3a_init& init) {
  init.sensor_static_info_array = sensor_static_info_array;
  sensor_init_dynamic_info.copyTo(init.sensor_init_dynamic_info);

  init.gyro_mv_size = gyro_mv_size;
  init.gyro_num_size = gyro_num_size;
  init.is_vcm_support = is_vcm_support;
  init.is_ircut_support = is_ircut_support;
  init.is_ozoom_support = is_ozoom_support;
  init.flash_hw_support = flash_hw_support;

  memcpy(&(init.flash_capability), &flash_capability,
         sizeof(init.flash_capability));
  memcpy(&(init.cal_data), &cal_data, sizeof(init.cal_data));
  memcpy(&(init.cal_aa), &cal_aa, sizeof(init.cal_aa));
  memcpy(&(init.cal_lsc), &cal_lsc, sizeof(init.cal_lsc));
  memcpy(&(init.cal_pdaf), &cal_pdaf, sizeof(init.cal_pdaf));
}

/**
 * mtk_3a_config
 */
mtk_3a_config& mtk_3a_config::operator=(
    const mtk::hal3a::v1_0::mtk_3a_config& config) {
  control_config = config.control_config;
  sensor_idx = config.sensor_idx;
  sensor_mode = config.sensor_mode;

  sensor_config_dynamic_info = config.sensor_config_dynamic_info;
  sensor_perframe_dynamic_info = config.sensor_perframe_dynamic_info;
  orientation = config.orientation;
  sub_flash_enable = config.sub_flash_enable;
  tg_width = config.tg_width;
  tg_height = config.tg_height;
  fno = config.fno;
  focal_length = config.focal_length;
  feature_mode = config.feature_mode;
  ae_target_mode = config.ae_target_mode;
  ae_min_fps = config.ae_min_fps;
  ae_max_fps = config.ae_max_fps;
  ae_valid_exp = config.ae_valid_exp;
  multiexp_hdr_mode = config.multiexp_hdr_mode;
  isp_fus_num = config.isp_fus_num;
  return *this;
}

void mtk_3a_config::copyTo(mtk::hal3a::v1_0::mtk_3a_config& config) {
  control_config.copyTo(config.control_config);
  config.sensor_idx = sensor_idx;
  config.sensor_mode = sensor_mode;

  config.sensor_config_dynamic_info = sensor_config_dynamic_info;
  sensor_perframe_dynamic_info.copyTo(config.sensor_perframe_dynamic_info);
  config.orientation = orientation;
  config.sub_flash_enable = sub_flash_enable;
  config.tg_width = tg_width;
  config.tg_height = tg_height;
  config.fno = fno;
  config.focal_length = focal_length;
  config.feature_mode = feature_mode;
  config.ae_target_mode = ae_target_mode;
  config.ae_min_fps = ae_min_fps;
  config.ae_max_fps = ae_max_fps;
  config.ae_valid_exp = ae_valid_exp;
  config.multiexp_hdr_mode = multiexp_hdr_mode;
  config.isp_fus_num = isp_fus_num;
}

/**
 * Hal3A_Param_AEMeteringTable
 */
void Hal3A_Param_AEMeteringTable::setShmInfo(const ShmMemInfo& shmInfo) {
  pTableBuf = static_cast<uint8_t*>(shmInfo.mAddr);
  handle = shmInfo.mHandle;
}

Hal3A_Param_AEMeteringTable& Hal3A_Param_AEMeteringTable::operator=(
    const std::vector<uint8_t>& vecAeMeteringTable) {
  if (pTableBuf == NULL) {
    // IPC_LOGE("invalid ae metering table address: 0x%x", pTableBuf);
    tableSize = 0;
    return *this;
  }

  std::copy(vecAeMeteringTable.begin(), vecAeMeteringTable.end(), pTableBuf);

  tableSize = vecAeMeteringTable.size();
  return *this;
}

void Hal3A_Param_AEMeteringTable::copyTo(
    std::vector<uint8_t>& vecAeMeteringTable) {
  vecAeMeteringTable.clear();
  vecAeMeteringTable.resize(tableSize);
  std::copy(pTableBuf, pTableBuf + tableSize, vecAeMeteringTable.begin());
}

/**
 * Hal3A_Param_AEPlineAnchor
 */
void Hal3A_Param_AEPlineAnchor::setShmInfo(const ShmMemInfo& shmInfo) {
  pTableBuf = static_cast<int32_t*>(shmInfo.mAddr);
  handle = shmInfo.mHandle;
}

Hal3A_Param_AEPlineAnchor& Hal3A_Param_AEPlineAnchor::operator=(
    const std::vector<int32_t>& vecAePlineAnchor) {
  if (pTableBuf == NULL) {
    // IPC_LOGE("invalid ae pline anchor address: 0x%x", pTableBuf);
    tableSize = 0;
    return *this;
  }

  std::copy(vecAePlineAnchor.begin(), vecAePlineAnchor.end(), pTableBuf);
  tableSize = vecAePlineAnchor.size();
  return *this;
}

void Hal3A_Param_AEPlineAnchor::copyTo(std::vector<int32_t>& vecAePlineAnchor) {
  vecAePlineAnchor.clear();
  vecAePlineAnchor.resize(tableSize);
  std::copy(pTableBuf, pTableBuf + tableSize, vecAePlineAnchor.begin());
}

/**
 * Hal3A_Param_AEClusiveRoi
 */
void Hal3A_Param_AEClusiveRoi::setShmInfo(const ShmMemInfo& shmInfo) {
  pTableBuf = static_cast<int32_t*>(shmInfo.mAddr);
  handle = shmInfo.mHandle;
}

Hal3A_Param_AEClusiveRoi& Hal3A_Param_AEClusiveRoi::operator=(
    const std::vector<int32_t>& vecAeClusiveRoi) {
  if (pTableBuf == NULL) {
    // IPC_LOGE("invalid ae clusive roi address: 0x%x", pTableBuf);
    tableSize = 0;
    return *this;
  }

  std::copy(vecAeClusiveRoi.begin(), vecAeClusiveRoi.end(), pTableBuf);
  tableSize = vecAeClusiveRoi.size();
  return *this;
}

void Hal3A_Param_AEClusiveRoi::copyTo(std::vector<int32_t>& vecAeClusiveRoi) {
  vecAeClusiveRoi.clear();
  vecAeClusiveRoi.resize(tableSize);
  std::copy(pTableBuf, pTableBuf + tableSize, vecAeClusiveRoi.begin());
}

/**
 * Hal3A_Param_AEManualareaRoi
 */
void Hal3A_Param_AEManualareaRoi::setShmInfo(const ShmMemInfo& shmInfo) {
  pTableBuf = static_cast<int32_t*>(shmInfo.mAddr);
  handle = shmInfo.mHandle;
}

Hal3A_Param_AEManualareaRoi& Hal3A_Param_AEManualareaRoi::operator=(
    const std::vector<int32_t>& vecAeManualareaRoi) {
  if (pTableBuf == NULL) {
    // IPC_LOGE("invalid ae clusive roi address: 0x%x", pTableBuf);
    tableSize = 0;
    return *this;
  }

  std::copy(vecAeManualareaRoi.begin(), vecAeManualareaRoi.end(), pTableBuf);

  tableSize = vecAeManualareaRoi.size();
  return *this;
}

void Hal3A_Param_AEManualareaRoi::copyTo(
    std::vector<int32_t>& vecAeManualareaRoi) {
  vecAeManualareaRoi.clear();

  vecAeManualareaRoi.resize(tableSize);
  std::copy(pTableBuf, pTableBuf + tableSize, vecAeManualareaRoi.begin());
}

/**
 * Hal3A_Param_IrisInformation
 */
Hal3A_Param_IrisInformation::Hal3A_Param_IrisInformation()
    : iris_status(0),
      iris_position(0),
      previous_iris_position(0),
      moving_timestamp(0),
      previous_moving_timestamp(0),
      fn_cali(0.0f),
      bDeltaEvLutValid(false) {}

Hal3A_Param_IrisInformation& Hal3A_Param_IrisInformation::operator=(
    const IrisInformation& iris_info) {
  iris_status = iris_info.iris_status;
  iris_position = iris_info.iris_position;
  previous_iris_position = iris_info.previous_iris_position;
  moving_timestamp = iris_info.moving_timestamp;
  previous_moving_timestamp = iris_info.previous_moving_timestamp;

  if (iris_info.p_DeltaEV_LUT != nullptr) {
    for (uint32_t i = 0; i < MTK_IRIS_DELTA_EV_LUT_SIZE_X; i++) {
      memcpy(p_DeltaEV_LUT + i, (iris_info.p_DeltaEV_LUT) + i,
             MTK_IRIS_DELTA_EV_LUT_SIZE_Y * sizeof(int32_t));
    }
    bDeltaEvLutValid = true;
  }

  fn_cali = iris_info.fn_cali;
  return *this;
}

void Hal3A_Param_IrisInformation::copyTo(IrisInformation& iris_info) {
  iris_info.iris_status = iris_status;
  iris_info.iris_position = iris_position;
  iris_info.previous_iris_position = previous_iris_position;
  iris_info.moving_timestamp = moving_timestamp;
  iris_info.previous_moving_timestamp = previous_moving_timestamp;

  // Link
  if (bDeltaEvLutValid) {
    iris_info.p_DeltaEV_LUT = p_DeltaEV_LUT;
  } else {
    iris_info.p_DeltaEV_LUT = nullptr;
  }

  fn_cali = iris_info.fn_cali;
}

/**
 * mtk_3a_param
 */
mtk_3a_param& mtk_3a_param::operator=(
    const mtk::hal3a::v1_0::mtk_3a_param& param) {
  request_id = param.request_id;
  control_mode = param.request_id;
  scene_mode = param.scene_mode;
  capture_intent = param.capture_intent;
  inflight_capture = param.inflight_capture;
  ae_lock = param.ae_lock;
  ae_mode = param.ae_mode;
  ae_precap_trigger = param.ae_precap_trigger;
  ae_anti_banding_mode = param.ae_anti_banding_mode;
  sensor_frame_duration = param.sensor_frame_duration;
  sensor_exposure = param.sensor_exposure;
  sensor_sensitivity = param.sensor_sensitivity;
  ae_exp_index = param.ae_exp_index;
  ae_exp_step = param.ae_exp_step;
  ae_min_fps = param.ae_min_fps;
  ae_max_fps = param.ae_max_fps;
  ae_region = param.ae_region;
  black_level_lock = param.black_level_lock;
  awb_lock = param.awb_lock;
  awb_mode = param.awb_mode;
  color_correct_mode = param.color_correct_mode;

  if (param.color_correct_gain.size() != color_correct_gain.size()) {
    IPC_LOGE("size mismatch, color_correct_gain (%zu,%zu)",
             param.color_correct_gain.size(), color_correct_gain.size());
    assert(0);
  }
  std::copy(param.color_correct_gain.begin(), param.color_correct_gain.end(),
            color_correct_gain.begin());

  if (param.color_correct_mat.size() != color_correct_mat.size()) {
    IPC_LOGE("size mismatch, color_correct_mat (%zu,%zu)",
             param.color_correct_mat.size(), color_correct_mat.size());
    assert(0);
  }
  std::copy(param.color_correct_mat.begin(), param.color_correct_mat.end(),
            color_correct_mat.begin());

  af_mode = param.af_mode;
  af_trigger = param.af_trigger;
  af_focus_distance = param.af_focus_distance;
  af_zoom_ratio = param.af_zoom_ratio;
  af_zoom_stop = param.af_zoom_stop;
  af_region = param.af_region;
  strobe_mode = param.strobe_mode;
  flash_type = param.flash_type;
  shading_mode = param.shading_mode;
  shadingmap_mode = param.shadingmap_mode;
  tonemap_mode = param.tonemap_mode;
  lock_ratio = param.lock_ratio;
  face_detect_mode = param.face_detect_mode;
  face_detect_force = param.face_detect_force;
  ae_custom_pline_mode = param.ae_custom_pline_mode;
  ae_manual_pline_idx = param.ae_manual_pline_idx;
  ae_iso_speed_mode = param.ae_iso_speed_mode;
  ae_meter_mode = param.ae_meter_mode;
  ae_convergence_speed = param.ae_convergence_speed;
  ae_custom_metering_table_mode = param.ae_custom_metering_table_mode;
  flash_cali_en = param.flash_cali_en;
  awb_convergence_speed = param.awb_convergence_speed;
  awb_warmstart_enable = param.awb_warmstart_enable;
  repeat_tag = param.repeat_tag;
  get_exif = param.get_exif;
  is_center_region = param.is_center_region;
  imgo_type = param.imgo_type;
  app_mode = param.app_mode;
  zoom_ratio = param.zoom_ratio;
  target_size_w = param.target_size_w;
  target_size_h = param.target_size_h;
  prv_crop_region = param.prv_crop_region;
  prv_crop_normalize_region = param.prv_crop_normalize_region;
  low_fps = param.low_fps;
  ae_target_mode = param.ae_target_mode;

  if (param.ae_exp_level.size() > MTK_AE_EXP_LEVEL_NUM) {
    IPC_LOGE("size mismatch, mtk_3a_param ae ae_exp_level, %d<%zu",
             MTK_AE_EXP_LEVEL_NUM, param.ae_exp_level.size());
    assert(0);
  } else {
    std::copy(param.ae_exp_level.begin(),
              param.ae_exp_level.begin() + param.ae_exp_level.size(),
              ae_exp_level.begin());
    ae_exp_level_size = param.ae_exp_level.size();
  }

  custom_param = param.custom_param;
  ae_valid_exp = param.ae_valid_exp;
  fast_switch_param.sensor_mode = param.fast_switch_param.sensor_mode;
  fast_switch_param.tg_size.w = param.fast_switch_param.tg_size.w;
  fast_switch_param.tg_size.h = param.fast_switch_param.tg_size.h;
  fast_switch_param.full_tg_size.w = param.fast_switch_param.full_tg_size.w;
  fast_switch_param.full_tg_size.h = param.fast_switch_param.full_tg_size.h;
  fast_switch_param.is_seamless = param.fast_switch_param.is_seamless;
  fast_switch_param.seam_policy = param.fast_switch_param.seam_policy;
  fast_switch_param.ae_target_mode_next =
    param.fast_switch_param.ae_target_mode_next;
  fast_switch_param.ae_valid_exp_next =
    param.fast_switch_param.ae_valid_exp_next;
  fast_switch_param.ae_sensor_mode_next =
    param.fast_switch_param.ae_sensor_mode_next;
  denoise_mode = param.denoise_mode;
  mwb_cct = param.mwb_cct;
  pause_af = param.pause_af;
  gyro_valid = param.gyro_valid;
  gyro_data = param.gyro_data;
  acce_valid = param.acce_valid;
  acce_data = param.acce_data;
  light_valid = param.light_valid;
  light_data = param.light_data;
  is_stagger = param.is_stagger;
  is_mstream = param.is_mstream;
  memcpy(&flash_info, &(param.flash_info), sizeof(flash_info));
  is_flash_force_off = param.is_flash_force_off;
  isp_fus_num = param.isp_fus_num;
  multiexp_hdr_mode = param.multiexp_hdr_mode;
  hdr_mode = param.hdr_mode;
  face_num = param.face_num;
  is_fd_ready = param.is_fd_ready;
  is_fd_enable = param.is_fd_enable;
  memcpy(&faces, &(param.faces), sizeof(faces));
  sync2a_mode = param.sync2a_mode;
  master_idx = param.master_idx;
  iris_info = param.iris_info;

  return *this;
}

void mtk_3a_param::copyTo(mtk::hal3a::v1_0::mtk_3a_param& param) {
  param.request_id = request_id;
  param.control_mode = request_id;
  param.scene_mode = scene_mode;
  param.capture_intent = capture_intent;
  param.inflight_capture = inflight_capture;
  param.ae_lock = ae_lock;
  param.ae_mode = ae_mode;
  param.ae_precap_trigger = ae_precap_trigger;
  param.ae_anti_banding_mode = ae_anti_banding_mode;
  param.sensor_frame_duration = sensor_frame_duration;
  param.sensor_exposure = sensor_exposure;
  param.sensor_sensitivity = sensor_sensitivity;
  param.ae_exp_index = ae_exp_index;
  param.ae_exp_step = ae_exp_step;
  param.ae_min_fps = ae_min_fps;
  param.ae_max_fps = ae_max_fps;
  param.ae_region = ae_region;
  param.black_level_lock = black_level_lock;
  param.awb_lock = awb_lock;
  param.awb_mode = awb_mode;
  param.color_correct_mode = color_correct_mode;
  std::copy(color_correct_gain.begin(), color_correct_gain.end(),
            param.color_correct_gain.begin());
  std::copy(color_correct_mat.begin(), color_correct_mat.end(),
            param.color_correct_mat.begin());
  param.af_mode = af_mode;
  param.af_trigger = af_trigger;
  param.af_focus_distance = af_focus_distance;
  param.af_zoom_ratio = af_zoom_ratio;
  param.af_zoom_stop = af_zoom_stop;
  param.af_region = af_region;
  param.strobe_mode = strobe_mode;
  param.flash_type = flash_type;
  param.shading_mode = shading_mode;
  param.shadingmap_mode = shadingmap_mode;
  param.tonemap_mode = tonemap_mode;
  param.lock_ratio = lock_ratio;
  param.face_detect_mode = face_detect_mode;
  param.face_detect_force = face_detect_force;
  param.ae_custom_pline_mode = ae_custom_pline_mode;
  param.ae_manual_pline_idx = ae_manual_pline_idx;
  param.ae_iso_speed_mode = ae_iso_speed_mode;
  param.ae_meter_mode = ae_meter_mode;
  param.ae_convergence_speed = ae_convergence_speed;
  param.ae_custom_metering_table_mode = ae_custom_metering_table_mode;
  param.flash_cali_en = flash_cali_en;
  param.awb_convergence_speed = awb_convergence_speed;
  param.awb_warmstart_enable = awb_warmstart_enable;
  param.repeat_tag = repeat_tag;
  param.get_exif = get_exif;
  param.is_center_region = is_center_region;
  param.imgo_type = imgo_type;
  param.app_mode = app_mode;
  param.zoom_ratio = zoom_ratio;
  param.target_size_w = target_size_w;
  param.target_size_h = target_size_h;
  param.prv_crop_region = prv_crop_region;
  param.prv_crop_normalize_region = prv_crop_normalize_region;
  param.low_fps = low_fps;
  param.ae_target_mode = ae_target_mode;

  if (ae_exp_level_size > 0) {
    param.ae_exp_level.resize(ae_exp_level_size);
    std::copy(ae_exp_level.begin(), ae_exp_level.begin() + ae_exp_level_size,
              param.ae_exp_level.begin());
  }

  param.custom_param = custom_param;
  param.ae_valid_exp = ae_valid_exp;
  param.fast_switch_param.sensor_mode = fast_switch_param.sensor_mode;
  param.fast_switch_param.tg_size.w = fast_switch_param.tg_size.w;
  param.fast_switch_param.tg_size.h = fast_switch_param.tg_size.h;
  param.fast_switch_param.full_tg_size.w = fast_switch_param.full_tg_size.w;
  param.fast_switch_param.full_tg_size.h = fast_switch_param.full_tg_size.h;
  param.fast_switch_param.is_seamless = fast_switch_param.is_seamless;
  param.fast_switch_param.seam_policy = fast_switch_param.seam_policy;
  param.fast_switch_param.ae_target_mode_next =
    fast_switch_param.ae_target_mode_next;
  param.fast_switch_param.ae_valid_exp_next =
    fast_switch_param.ae_valid_exp_next;
  param.fast_switch_param.ae_sensor_mode_next =
    fast_switch_param.ae_sensor_mode_next;
  param.denoise_mode = denoise_mode;
  param.mwb_cct = mwb_cct;
  param.pause_af = pause_af;
  param.gyro_valid = gyro_valid;
  param.gyro_data = gyro_data;
  param.acce_valid = acce_valid;
  param.acce_data = acce_data;
  param.light_valid = light_valid;
  param.light_data = light_data;
  param.is_stagger = is_stagger;
  param.is_mstream = is_mstream;
  memcpy(&(param.flash_info), &flash_info, sizeof(flash_info));
  param.is_flash_force_off = is_flash_force_off;
  param.isp_fus_num = isp_fus_num;
  param.multiexp_hdr_mode = multiexp_hdr_mode;
  param.hdr_mode = hdr_mode;
  param.face_num = face_num;
  param.is_fd_ready = is_fd_ready;
  param.is_fd_enable = is_fd_enable;
  memcpy(&(param.faces), &faces, sizeof(param.faces));
  param.sync2a_mode = sync2a_mode;
  param.master_idx = master_idx;
  iris_info.copyTo(param.iris_info);
}

/**
 * mtk_3a_param_ae_metering_table
 */
mtk_3a_param_ae_metering_table& mtk_3a_param_ae_metering_table::operator=(
    const std::vector<uint8_t>& vecAeMeteringTable) {
  if (pTableBuf == NULL) {
    // IPC_LOGE("invalid ae metering table address: 0x%x", pTableBuf);
    tableSize = 0;
    return *this;
  }

  for (uint32_t i = 0; i < vecAeMeteringTable.size(); i++) {
    *(pTableBuf + i) = vecAeMeteringTable[i];
  }

  tableSize = vecAeMeteringTable.size();
  return *this;
}

void mtk_3a_param_ae_metering_table::copyTo(
    std::vector<uint8_t>& vecAeMeteringTable) {
  vecAeMeteringTable.clear();
  for (uint32_t i = 0; i < tableSize; i++) {
    vecAeMeteringTable.push_back(pTableBuf[i]);
  }
}

/**
 * mtk_stt_buf
 */
mtk_stt_buf::mtk_stt_buf() : fd(0), handle(-1) {
  memset(&buf, 0, sizeof(mtk_cam_uapi_meta_raw_stats_0));
}

mtk_stt_buf& mtk_stt_buf::operator=(
    const mtk::hal3a::v1_0::mtk_stt_buf& stt_buf) {
  return *this;
}

void mtk_stt_buf::copyTo(mtk::hal3a::v1_0::mtk_stt_buf& stt_buf,
                         bool bOverrideSetting) {
  if (stt_buf.buf == nullptr) {
    return;
  }

  // *(stt_buf.buf) = buf;
}

/**
 * mtk_afo_buf
 */
mtk_afo_buf::mtk_afo_buf() : fd(0), handle(-1) {
  memset(&buf, 0, sizeof(mtk_cam_uapi_meta_raw_stats_1));
}

mtk_afo_buf& mtk_afo_buf::operator=(
    const mtk::hal3a::v1_0::mtk_afo_buf& afo_buf) {
  return *this;
}

void mtk_afo_buf::copyTo(mtk::hal3a::v1_0::mtk_afo_buf& afo_buf,
                         bool bOverrideSetting) {
  if (afo_buf.buf == nullptr) {
    return;
  }
}

/**
 * mtk_camsv_buf
 */
mtk_camsv_buf::mtk_camsv_buf()
  : fd(0), node_id(0), channel_id(0), feature_type(0), handle(-1) {
  memset(&buf, 0, sizeof(mtk_cam_uapi_meta_camsv_stats_0));
}

mtk_camsv_buf& mtk_camsv_buf::operator=(
    const mtk::hal3a::v1_0::mtk_camsv_buf& camsv_buf) {
  return *this;
}

void mtk_camsv_buf::copyTo(mtk::hal3a::v1_0::mtk_camsv_buf& camsv_buf,
                           bool bOverrideSetting) {
  if (camsv_buf.buf == nullptr) {
    return;
  }
}

/**
 * SensorDynamicInfo
 */
SensorVCInfo2& SensorVCInfo2::operator=(const NSCam::SensorVCInfo2& info) {
  VC_Num = info.VC_Num;
  VC_PixelNum = info.VC_PixelNum;
  ModeSelect = info.ModeSelect;
  EXPO_Ratio = info.EXPO_Ratio;
  ODValue = info.ODValue;
  RG_STATSMODE = info.RG_STATSMODE;

  vcInfo2sSize = info.vcInfo2s.size();
  if (vcInfo2sSize > MTK_SENSOR_VC_INFO_MAX_NUM) {
    IPC_LOGE("size exceed, SENSOR_VC_INFO, (%u > %u)", vcInfo2sSize,
             MTK_SENSOR_VC_INFO_MAX_NUM);
    assert(0);
  }
  std::copy(info.vcInfo2s.begin(), info.vcInfo2s.end(), vcInfo2s);
  return *this;
}

void SensorVCInfo2::copyTo(NSCam::SensorVCInfo2& info) {
  info.VC_Num = VC_Num;
  info.VC_PixelNum = VC_PixelNum;
  info.ModeSelect = ModeSelect;
  info.EXPO_Ratio = EXPO_Ratio;
  info.ODValue = ODValue;
  info.RG_STATSMODE = RG_STATSMODE;
  info.vcInfo2s.resize(vcInfo2sSize);
  std::copy(vcInfo2s, vcInfo2s + vcInfo2sSize, info.vcInfo2s.begin());
}

/**
 * BySensorModeInfo
 */
BySensorModeInfo& BySensorModeInfo::operator=(
    const mtk::hal3a::BySensorModeInfo& info) {
  bin_sum_ratio = info.bin_sum_ratio;
  min_gain = info.min_gain;
  max_gain = info.max_gain;
  is_sensor_mode_support_pd = info.is_sensor_mode_support_pd;
  pd_blk_info = info.pd_blk_info;
  vc_info_2 = info.vc_info_2;
  crop_info = info.crop_info;
  min_time_ns = info.min_time_ns;
  line_time = info.line_time;
  shutter_step = info.shutter_step;
  max_me_time_us = info.max_me_time_us;
  max_se_time_us = info.max_se_time_us;
  exp_margin = info.exp_margin;
  pixel_clock = info.pixel_clock;
  line_length = info.line_length;
  // tline = info.rolling_shutter;
  // vsize = info.vsize;
  return *this;
}

void BySensorModeInfo::copyTo(mtk::hal3a::BySensorModeInfo& info) {
  info.bin_sum_ratio = bin_sum_ratio;
  info.min_gain = min_gain;
  info.max_gain = max_gain;
  info.is_sensor_mode_support_pd = is_sensor_mode_support_pd;
  info.pd_blk_info = pd_blk_info;
  vc_info_2.copyTo(info.vc_info_2);
  info.crop_info = crop_info;
  info.min_time_ns = min_time_ns;
  info.line_time = line_time;
  info.shutter_step = shutter_step;
  info.max_me_time_us = max_me_time_us;
  info.max_se_time_us = max_se_time_us;
  info.exp_margin = exp_margin;
  info.pixel_clock = pixel_clock;
  info.line_length = line_length;
  // info.rolling_shutter = tline;
  // info.vsize = vsize;
}

/**
 * SensorInitialDynamicInfo
 */
SensorInitialDynamicInfo& SensorInitialDynamicInfo::operator=(
    const mtk::hal3a::SensorInitialDynamicInfo& info) {
  gain_iSO = info.gain_iSO;
  gain_step_unit = info.gain_step_unit;
  gain_type = info.gain_type;
  real_gain_table_size = info.real_gain_table_size;
  gain_table = info.gain_table;
  for (uint32_t i = 0; i < by_sensor_mode_info.size(); i++) {
    by_sensor_mode_info[i] = info.by_sensor_mode_info[i];
  }
  return *this;
}

void SensorInitialDynamicInfo::copyTo(
    mtk::hal3a::SensorInitialDynamicInfo& info) {
  info.gain_iSO = gain_iSO;
  info.gain_step_unit = gain_step_unit;
  info.gain_type = gain_type;
  info.real_gain_table_size = real_gain_table_size;
  info.gain_table = gain_table;
  for (uint32_t i = 0; i < info.by_sensor_mode_info.size(); i++) {
    by_sensor_mode_info[i].copyTo(info.by_sensor_mode_info[i]);
  }
}

/**
 * SensorDynamicInfo
 */
SensorDynamicInfo& SensorDynamicInfo::operator=(
    const NSCam::SensorDynamicInfo& info) {
  TgInfo = info.TgInfo;
  pixelMode = info.pixelMode;
  TgVR1Info = info.TgVR1Info;
  TgVR2Info = info.TgVR2Info;
  TgCLKInfo = info.TgCLKInfo;
  HDRInfo = info.HDRInfo;
  PDAFInfo = info.PDAFInfo;
  HDRPixelMode = info.HDRPixelMode;
  PDAFPixelMode = info.PDAFPixelMode;
  memcpy(CamInfo, info.CamInfo, sizeof(CamInfo));
  memcpy(PixelMode, info.PixelMode, sizeof(PixelMode));

  config_infos_size = info.config_infos.size();
  if (config_infos_size > MTK_SENINF_CONFIG_INFO_MAX_NUM) {
    IPC_LOGE("size exceed, SENIF_CONFIG_INFO, (%u > %u)", config_infos_size,
             MTK_SENINF_CONFIG_INFO_MAX_NUM);
    assert(0);
  }

  std::copy(info.config_infos.begin(), info.config_infos.end(), config_infos);
  return *this;
}

void SensorDynamicInfo::copyTo(NSCam::SensorDynamicInfo& info) {
  info.TgInfo = TgInfo;
  info.pixelMode = pixelMode;
  info.TgVR1Info = TgVR1Info;
  info.TgVR2Info = TgVR2Info;
  info.TgCLKInfo = TgCLKInfo;
  info.HDRInfo = HDRInfo;
  info.PDAFInfo = PDAFInfo;
  info.HDRPixelMode = HDRPixelMode;
  info.PDAFPixelMode = PDAFPixelMode;
  memcpy(info.CamInfo, CamInfo, sizeof(info.CamInfo));
  memcpy(info.PixelMode, PixelMode, sizeof(info.PixelMode));

  info.config_infos.resize(config_infos_size);
  std::copy(config_infos, config_infos + config_infos_size,
            info.config_infos.begin());
}

/**
 * SensorPerframeDynamicInfo
 */
SensorPerframeDynamicInfo::SensorPerframeDynamicInfo()
    : pixel_clk_freq(0),
      period(0),
      pd_reg_size(0),
      pixels_in_line(0),
      pd_buf_valid(false) {}

SensorPerframeDynamicInfo& SensorPerframeDynamicInfo::operator=(
    const mtk::hal3a::SensorPerframeDynamicInfo& sensorInfo) {
  info = sensorInfo.info;
  period = sensorInfo.period;

  pd_reg_size = sensorInfo.pd_reg_size;
  if (pd_reg_size > MTK_AF_ASSIST_PD_REG_MAX_SIZE) {
    IPC_LOGE("size exceed, AF_ASSIST_PD_REG, (%u > %u)", pd_reg_size,
             MTK_AF_ASSIST_PD_REG_MAX_SIZE);
    assert(0);
  }
  if (sensorInfo.p_pd_register != nullptr &&
      pd_reg_size <= MTK_AF_ASSIST_PD_REG_MAX_SIZE) {
    memcpy(p_pd_register, sensorInfo.p_pd_register, pd_reg_size);
    pd_buf_valid = true;
  }

  pixels_in_line = sensorInfo.pixels_in_line;
  return *this;
}

void SensorPerframeDynamicInfo::copyTo(
    mtk::hal3a::SensorPerframeDynamicInfo& sensorInfo) {
  info.copyTo(sensorInfo.info);
  sensorInfo.period = period;

  sensorInfo.pd_reg_size = pd_reg_size;
  if (pd_reg_size > MTK_AF_ASSIST_PD_REG_MAX_SIZE) {
    IPC_LOGE("size exceed, AF_ASSIST_PD_REG, (%u > %u)", pd_reg_size,
             MTK_AF_ASSIST_PD_REG_MAX_SIZE);
    assert(0);
  }
  /*if (sensorInfo.p_pd_register == nullptr) {
    IPC_LOGD("No pd register buffer provided");
  }*/

  if (pd_buf_valid == true && sensorInfo.p_pd_register != nullptr &&
      pd_reg_size <= MTK_AF_ASSIST_PD_REG_MAX_SIZE) {
    memcpy(sensorInfo.p_pd_register, p_pd_register, pd_reg_size);
  }

  sensorInfo.pixels_in_line = pixels_in_line;
}

/**
 * mtk_3a_request
 */
mtk_ai3ao_buf::mtk_ai3ao_buf() : buf(nullptr), fd(0), handle(-1) {}
mtk_ai3ao_buf& mtk_ai3ao_buf::operator=(
    const mtk::hal3a::v1_0::mtk_ai3ao_buf& ai3ao_buf) {
  buf = ai3ao_buf.buf;
  fd = ai3ao_buf.fd;
  return *this;
}

void mtk_ai3ao_buf::copyTo(mtk::hal3a::v1_0::mtk_ai3ao_buf& ai3ao_buf) {
}

/**
 * mtk_3a_request
 */
mtk_3a_request& mtk_3a_request::operator=(
    const mtk::hal3a::v1_0::mtk_3a_request& request) {
  scenario = request.scenario;

  stt_buf = request.stt_buf;
  // afo_buf = request.afo_buf;
  ai3ao_buf = request.ai3ao_buf;
  for (int32_t i = 0; i < MAX_VC_INFO_CNT; i++)
    camsv_buf[i] = request.multi_camsv_buf[i];
  buf_info = request.buf_info;

  // memcpy(&__stt_buf, &(request.stt_buf), sizeof(__stt_buf));
  // memcpy(&__afo_buf, &(request.afo_buf), sizeof(__afo_buf));

  flash_status = request.flash_status;
  previous_flash_type = request.previous_flash_type;
  flash_type = request.flash_type;
  ndd_data = request.ndd_data;
  ndd_category = request.ndd_category;
  // cmd_trigger_af = request.cmd_trigger_af;
  memcpy(&focus_info, &(request.focus_info), sizeof(focus_info));
  memcpy(&ozoom_info, &(request.ozoom_info), sizeof(ozoom_info));
  memcpy(&tof_info, &(request.tof_info), sizeof(tof_info));

  return *this;
}

void mtk_3a_request::copyTo(mtk::hal3a::v1_0::mtk_3a_request& request,
                            bool bOverrideStt,
                            bool bLinkStt) {
  request.scenario = scenario;

  // Copy the data in stt. buffer of shm to the stt. buffer of hal3a request
  stt_buf.copyTo(request.stt_buf, false);
  // afo_buf.copyTo(request.afo_buf, false);
  for (int32_t i = 0; i < MAX_VC_INFO_CNT; i++)
    camsv_buf[i].copyTo(request.multi_camsv_buf[i], false);

  ai3ao_buf.copyTo(request.ai3ao_buf);
  request.buf_info = buf_info;

  request.flash_status = flash_status;
  request.previous_flash_type = previous_flash_type;
  request.flash_type = flash_type;
  request.ndd_data = ndd_data;
  request.ndd_category = ndd_category;
  // request.cmd_trigger_af = cmd_trigger_af;
  memcpy(&(request.focus_info), &focus_info, sizeof(request.focus_info));
  memcpy(&(request.ozoom_info), &ozoom_info, sizeof(request.ozoom_info));
  memcpy(&(request.tof_info), &tof_info, sizeof(request.tof_info));
}

/**
 * area_info
 */
void area_info::copyFrom(const std::vector<int32_t>& area) {
  if (area.size() > MTK_AREA_INFO_MAX_NUM) {
    IPC_LOGE("area size is greater than the pre-defined size, (%zu,%d)",
             area.size(), MTK_AREA_INFO_MAX_NUM);
    assert(0);
  }

  std::copy(area.begin(), area.end(), buf);
  size = area.size();
}

void area_info::copyTo(std::vector<int32_t>& area) {
  if (area.size() != size) {
    area.clear();
  }
  if (size > 0) {
    area.resize(size);
    std::copy(buf, buf + size, area.begin());
  }
}

/**
 * mtk_ae_result
 */
mtk_ae_result& mtk_ae_result::operator=(
    const mtk::hal3a::v1_0::mtk_ae_result& result) {
  ae_stable = result.ae_stable;
  ae_state = result.ae_state;
  ae_face_diff_index = result.ae_face_diff_index;
  auto_hdr_result = result.auto_hdr_result;
  sensor_sensitivity = result.sensor_sensitivity;
  sensor_gain = result.sensor_gain;
  isp_gain = result.isp_gain;
  lux_index = result.lux_index;
  sensor_frame_rate = result.sensor_frame_rate;
  ae_lv_x10 = result.ae_real_lv_x10;
  ev_comp = result.ev_comp;
  ev_index = result.ev_index;
  sensor_exposure_time = result.sensor_exposure_time;
  sensor_frame_duration = result.sensor_frame_duration;
  sensor_exposure_line_count = result.sensor_exposure_line_count;
  ae_exp_table = result.ae_exp_table;
  aai_enable = result.aai_enable;
  // std::copy(result.aai_map.begin(), result.aai_map.end(), aai_map.begin());
  area.copyFrom(result.area);
  iris_target_step = result.iris_target_step;
  return *this;
}

void mtk_ae_result::copyTo(mtk::hal3a::v1_0::mtk_ae_result& result) {
  result.ae_stable = ae_stable;
  result.ae_state = ae_state;
  result.ae_face_diff_index = ae_face_diff_index;
  result.auto_hdr_result = auto_hdr_result;
  result.sensor_sensitivity = sensor_sensitivity;
  result.sensor_gain = sensor_gain;
  result.isp_gain = isp_gain;
  result.lux_index = lux_index;
  result.sensor_frame_rate = sensor_frame_rate;
  result.ae_real_lv_x10 = ae_lv_x10;
  result.ev_comp = ev_comp;
  result.ev_index = ev_index;
  result.sensor_exposure_time = sensor_exposure_time;
  result.sensor_frame_duration = sensor_frame_duration;
  result.sensor_exposure_line_count = sensor_exposure_line_count;
  result.ae_exp_table = ae_exp_table;
  result.aai_enable = aai_enable;
  // std::copy(aai_map.begin(), aai_map.end(), result.aai_map.begin());
  area.copyTo(result.area);
  result.iris_target_step = iris_target_step;
}

/**
 * mtk_awb_result
 */
mtk_awb_result& mtk_awb_result::operator=(
    const mtk::hal3a::v1_0::mtk_awb_result& result) {
  awb_state = result.awb_state;
  perframe_output = result.perframe_output;

  if (result.awb_gain.size() != awb_gain.size()) {
    IPC_LOGE("size mismatch, awb_gain (%zu,%zu)", result.awb_gain.size(),
             awb_gain.size());
    assert(0);
  }
  std::copy(result.awb_gain.begin(), result.awb_gain.end(), awb_gain.begin());

  awb_gain_scale_uint = result.awb_gain_scale_uint;

  if (result.awb_available_range.size() != awb_available_range.size()) {
    IPC_LOGE("size mismatch, awb_available_range (%zu,%zu)",
             result.awb_available_range.size(), awb_available_range.size());
    assert(0);
  }
  std::copy(result.awb_available_range.begin(),
            result.awb_available_range.end(), awb_available_range.begin());

  if (result.color_correct_gain.size() != color_correct_gain.size()) {
    IPC_LOGE("size mismatch, color_correct_gain (%zu,%zu)",
             result.color_correct_gain.size(), color_correct_gain.size());
    assert(0);
  }
  std::copy(result.color_correct_gain.begin(), result.color_correct_gain.end(),
            color_correct_gain.begin());

  area.copyFrom(result.area);
  return *this;
}

void mtk_awb_result::copyTo(mtk::hal3a::v1_0::mtk_awb_result& result) {
  result.perframe_output = perframe_output;
  result.awb_state = awb_state;
  std::copy(awb_gain.begin(), awb_gain.end(), result.awb_gain.begin());
  result.awb_gain_scale_uint = awb_gain_scale_uint;

  std::copy(awb_available_range.begin(), awb_available_range.end(),
            result.awb_available_range.begin());
  std::copy(color_correct_gain.begin(), color_correct_gain.end(),
            result.color_correct_gain.begin());
  area.copyTo(result.area);
}

/**
 * mtk_af_result
 */
mtk_af_result& mtk_af_result::operator=(
    const mtk::hal3a::v1_0::mtk_af_result& result) {
  af_state = result.af_state;
  lens_state = result.lens_state;
  is_af_focused = result.is_af_focused;
  is_focus_finish = result.is_focus_finish;

  lens_focus_distance = result.lens_focus_distance;
  lens_zoom_ratio = result.lens_zoom_ratio;
  lens_zoom_stop = result.lens_zoom_stop;

  if (result.lens_focus_range.size() != lens_focus_range.size()) {
    IPC_LOGE("size mismatch, lens_focus_range (%zu,%zu)",
             result.lens_focus_range.size(), lens_focus_range.size());
    assert(0);
  }
  std::copy(result.lens_focus_range.begin(), result.lens_focus_range.end(),
            lens_focus_range.begin());

  lens_position = result.lens_position;
  ozoom_param = result.ozoom_param;
  area.copyFrom(result.area);

  perframe_output = result.perframe_output;

  return *this;
}

void mtk_af_result::copyTo(mtk::hal3a::v1_0::mtk_af_result& result) {
  result.af_state = af_state;
  result.lens_state = lens_state;
  result.is_af_focused = is_af_focused;
  result.is_focus_finish = is_focus_finish;

  result.lens_focus_distance = lens_focus_distance;
  result.lens_zoom_ratio = lens_zoom_ratio;
  result.lens_zoom_stop = lens_zoom_stop;
  std::copy(lens_focus_range.begin(), lens_focus_range.end(),
            result.lens_focus_range.begin());
  result.lens_position = lens_position;
  result.ozoom_param = ozoom_param;
  area.copyTo(result.area);

  result.perframe_output = perframe_output;
}

/**
 * lsc_data_info
 */
void lsc_data_info::copyFrom(const std::vector<uint8_t>& lsc_data) {
  if (lsc_data.size() > MTK_LSC_DATA_INFO_MAX_NUM) {
    IPC_LOGE("lsc data size is greater than the pre-defined size, (%zu,%d)",
             lsc_data.size(), MTK_LSC_DATA_INFO_MAX_NUM);
    assert(0);
  }

  std::copy(lsc_data.begin(), lsc_data.end(), buf);
  size = lsc_data.size();
}

void lsc_data_info::copyTo(std::vector<uint8_t>& lsc_data) {
  if (lsc_data.size() != size) {
    lsc_data.clear();
  }
  if (size > 0) {
    lsc_data.resize(size);
    std::copy(buf, buf + size, lsc_data.begin());
  }
}

/**
 * mtk_shading_result
 */
mtk_shading_result& mtk_shading_result::operator=(
    const mtk::hal3a::v1_0::mtk_shading_result& result) {
  table_offset = result.table_offset;
  table_size = result.table_size;
  return *this;
}

void mtk_shading_result::copyTo(mtk::hal3a::v1_0::mtk_shading_result& result) {
  result.table_offset = table_offset;
  result.table_size = table_size;
}

mtk_af_assist_result::mtk_af_assist_result()
    : pd_reg_size(0), pd_buf_valid(false) {}

mtk_af_assist_result& mtk_af_assist_result::operator=(
    const mtk::hal3a::v1_0::mtk_af_assist_result& af_assist) {
  if (af_assist.pd_reg_size > MTK_AF_ASSIST_PD_REG_MAX_SIZE) {
    IPC_LOGE("size exceed. AF_ASSIST_PD_REG, (%u > %u)", af_assist.pd_reg_size,
             MTK_AF_ASSIST_PD_REG_MAX_SIZE);
    assert(0);
  }
  pd_reg_size = af_assist.pd_reg_size;
  if (af_assist.p_pd_register != nullptr &&
      pd_reg_size <= MTK_AF_ASSIST_PD_REG_MAX_SIZE) {
    memcpy(p_pd_register, af_assist.p_pd_register, pd_reg_size);
    pd_buf_valid = true;
  }
  return *this;
}

void mtk_af_assist_result::copyTo(
    mtk::hal3a::v1_0::mtk_af_assist_result& af_assist) {
  af_assist.pd_reg_size = pd_reg_size;
  /*if (af_assist.p_pd_register == nullptr) {
    IPC_LOGD("No pd register buffer provided");
  }*/
  if (af_assist.p_pd_register != nullptr && pd_buf_valid == true) {
    memcpy(af_assist.p_pd_register, p_pd_register, pd_reg_size);
  } else {
    af_assist.p_pd_register = nullptr;
  }
}

/**
 * mtk_ai3a_result
 */
mtk_ai3a_result::mtk_ai3a_result() : v_finished_request_id_size(0) {}

mtk_ai3a_result& mtk_ai3a_result::operator=(
    const mtk::hal3a::v1_0::mtk_ai3a_result& result) {
  if (result.v_finished_request_id.size() >
      MTK_AI3A_RESULT_REQUEST_ID_MAX_NUM) {
    IPC_LOGE("size exceed, v_finished_request_id, (%zu > %u)",
             result.v_finished_request_id.size(),
             MTK_AI3A_RESULT_REQUEST_ID_MAX_NUM);
    assert(0);
  }

  v_finished_request_id_size = result.v_finished_request_id.size();
  std::copy(result.v_finished_request_id.begin(),
            result.v_finished_request_id.end(), v_finished_request_id);
  return *this;
}

void mtk_ai3a_result::copyTo(mtk::hal3a::v1_0::mtk_ai3a_result& result) {
  if (v_finished_request_id_size > 0) {
    std::copy(v_finished_request_id,
              v_finished_request_id + v_finished_request_id_size,
              result.v_finished_request_id.begin());
  }
}

/**
 * mtk_tone_result
 */
void mtk_tone_result::setLtmDataShmInfo(const ShmMemInfo& shmInfo) {
  p_ltm_alg_data = static_cast<uint8_t*>(shmInfo.mAddr);
  p_ltm_alg_data_handle = shmInfo.mHandle;
}

void mtk_tone_result::setTCYInShmInfo(const ShmMemInfo& shmInfo) {
  p_me_tcy_in_workbuf_data = static_cast<uint8_t*>(shmInfo.mAddr);
  p_me_tcy_in_workbuf_data_handle = shmInfo.mHandle;
}

void mtk_tone_result::setTCYFstShmInfo(const ShmMemInfo& shmInfo) {
  p_me_tcy_fst_o_data = static_cast<uint8_t*>(shmInfo.mAddr);
  p_me_tcy_fst_o_data_handle = shmInfo.mHandle;
}

/**
 * mtk_flk_result
 */
mtk_flk_result& mtk_flk_result::operator=(
    const mtk::hal3a::v1_0::mtk_flk_result& result) {
  flicker_state = result.flicker_state;
  return *this;
}

void mtk_flk_result::copyTo(mtk::hal3a::v1_0::mtk_flk_result& result) {
  result.flicker_state = flicker_state;
}

/**
 * mtk_3a_result
 */
mtk_3a_result& mtk_3a_result::operator=(
    const mtk::hal3a::v1_0::mtk_3a_result& result) {
  ae_result = result.ae_result;
  awb_result = result.awb_result;
  af_result = result.af_result;

  shading_result = result.shading_result;
  ir_result = result.ir_result;
  ai3a_result = result.ai3a_result;
  afasst_result = result.afasst_result;
  flash_result = result.flash_result;
  flk_result = result.flk_result;

  // tone_result, LTM algo data
  if (result.tone_result.p_ltm_alg_data != nullptr) {
    tone_result.ltm_alg_data_size = result.tone_result.ltm_alg_data_size;
  }

  // tone_result, ME TCY In Buffer
  if (result.tone_result.p_me_tcy_in_workbuf_data != nullptr) {
    tone_result.me_tcy_in_workbuf_data_size =
        result.tone_result.me_tcy_in_workbuf_data_size;
  }

  // tone_result, ME TCY Fst Buffer
  if (result.tone_result.p_me_tcy_fst_o_data != nullptr) {
    tone_result.me_tcy_fst_o_data_size =
        result.tone_result.me_tcy_fst_o_data_size;
  }

  // raw_meta = *(result.raw_meta);
  standard_exif = result.standard_exif;
  *debug_3a_info = *result.debug_3a_info;
  *debug_isp_info = *result.debug_isp_info;

  return *this;
}

void mtk_3a_result::copyTo(mtk::hal3a::v1_0::mtk_3a_result* result) {
  if (result == nullptr) {
    IPC_LOGE("mtk_3a_result, input parameter is null");
    return;
  }

  ae_result.copyTo(result->ae_result);
  awb_result.copyTo(result->awb_result);
  af_result.copyTo(result->af_result);

  result->ir_result = ir_result;
  result->ai3a_result = ai3a_result;
  afasst_result.copyTo(result->afasst_result);
  result->flash_result = flash_result;
  result->flk_result = flk_result;

  result->shading_result = shading_result;

  // tone_result, LTM algo data
  if (result->tone_result.p_ltm_alg_data != nullptr) {
    // Copy the LTM algo data to the pre-allocated shm.
    const uint8_t* srcPtr =
        static_cast<const uint8_t*>(result->tone_result.p_ltm_alg_data);
    std::copy(srcPtr, srcPtr + result->tone_result.ltm_alg_data_size,
              tone_result.p_ltm_alg_data);
  }

  // tone_result, ME TCY In Buffer
  if (result->tone_result.p_me_tcy_in_workbuf_data != nullptr) {
    // Copy the ME TCY In Buffer to the pre-allocated shm.
    const uint8_t* srcPtr = static_cast<const uint8_t*>(
        result->tone_result.p_me_tcy_in_workbuf_data);
    std::copy(srcPtr, srcPtr + result->tone_result.me_tcy_in_workbuf_data_size,
              tone_result.p_me_tcy_in_workbuf_data);
  }

  // tone_result, ME TCY Fst Buffer
  if (result->tone_result.p_me_tcy_fst_o_data != nullptr) {
    // Copy the ME TCY Fst Buffer to the pre-allocated shm.
    const uint8_t* srcPtr =
        static_cast<const uint8_t*>(result->tone_result.p_me_tcy_fst_o_data);
    std::copy(srcPtr, srcPtr + result->tone_result.me_tcy_fst_o_data_size,
              tone_result.p_me_tcy_fst_o_data);
  }

  // *(result->raw_meta) = raw_meta;
  result->standard_exif = standard_exif;
  *result->debug_3a_info = *debug_3a_info;
  *result->debug_isp_info = *debug_isp_info;
}

/*
 * Hal3A_GetSensorStaticInfo
 */
Hal3A_GetSensorStaticInfo& Hal3A_GetSensorStaticInfo::operator=(
    const NSCam::SensorStaticInfo* info) {
  this->sensor_info = *info;
  return *this;
}

void Hal3A_GetSensorStaticInfo::copyTo(NSCam::SensorStaticInfo* info) {
  *info = this->sensor_info;
}

}  // namespace hal3a_v1_0
}  // namespace ipc
}  // namespace mtk
