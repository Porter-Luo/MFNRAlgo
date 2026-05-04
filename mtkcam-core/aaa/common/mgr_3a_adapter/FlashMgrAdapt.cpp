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
#define LOG_TAG "FlashMgrAdapt"

#include "aaa/common/mgr_3a_adapter/FlashMgrAdapt.h"

#include <memory>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALFLASH_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

// using namespace mtk::hal3a;
// using namespace std;

static bool isMainFlash(mtk::hal3a::MtkFlashType type) {
  if (type == mtk::hal3a::MtkFlashType::kMainFlash ||
      type == mtk::hal3a::MtkFlashType::kSlowSyncMainFlash ||
      type == mtk::hal3a::MtkFlashType::kAiFlashMainFlash)
    return true;
  return false;
}

int32_t FlashMgrAdapt::m_mock_mode = 0;
int32_t FlashMgrAdapt::m_log_lv = 0;
int32_t FlashMgrAdapt::m_log_enable = 0;
int32_t FlashMgrAdapt::m_video_mode = 0;

int32_t FlashMgrAdapt::GetStaticInfo(const uint32_t idx,
                                     flash_static_info& static_info) {
  return 0;
}

void FlashMgrAdapt::LogPrint(int32_t level,
                                const char* tag,
                                const char* str) {
  if (m_log_lv)
    level = m_log_lv;

  switch (level) {
    case 1:
      CAM_ULOGMI("{%s} %s", tag, str);
      break;
    case 2:
      CAM_ULOGMW("{%s} %s", tag, str);
      break;
    case 3:
      CAM_ULOGME("{%s} %s", tag, str);
      break;
    default:
      if (m_log_enable)
        CAM_ULOGMD("{%s} %s", tag, str);
      break;
  }
}

int32_t FlashMgrAdapt::Init(const mtk_3a_init& init,
                            const Mgr3AParam& mgr_param,
                            FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& facing = mgr_param.comm->sensor_static_info_array.at(idx).orientation;
  auto& init_out = info_out->flash_init;

  m_log_lv = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.flash.log_lv", 0);
  m_log_enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.flash_is_debug", 0);
  if (m_log_enable == 1) {
    m_log_lv = 1;
  }

  memcpy(&init_out.driverCap, &init.flash_capability, sizeof(strobe_drv_cap));
  // init_out.driverCap.hasHw = 1;
  init_out.sensorDev = dev;
  init_out.sensorFacing = facing;
  init_out.db_path = mgr_param.comm->db_path;
  if (NULL == init_out.db_path) {
    MY_LOGE("[%s:%d] db path from mgr_param is NULL, dev %d",
            __FUNCTION__, __LINE__, init_out.sensorDev);
  }

  flash_util_ptr func_ptr = {};

  func_ptr.PropertyGet = NSCam::Utils::Properties::property_get_int32;
  func_ptr.PropertySet = NSCam::Utils::Properties::property_set;
  func_ptr.LogOut = LogPrint;
  func_ptr.level = m_log_lv;

  init_out.funcPtr = func_ptr;

  MY_LOGI("[%s:%d] hasHw:%d maxDuty:%d maxDutyLT:%d partId:%d", __FUNCTION__,
          __LINE__, init_out.driverCap.hasHw, init_out.driverCap.maxDuty,
          init_out.driverCap.maxDutyLT, init_out.driverCap.partId);

  m_mock_mode = init.mock_mode;
  flash_Unit units[] = {
    {0, &init_out, sizeof(init_out)},
  };
  flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_Init, &group, sizeof(group), NULL, 0);

  return 0;
}

int32_t FlashMgrAdapt::Config(const mtk_3a_config& config,
                              const Mgr3AParam& mgr_param,
                              FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->flash_config;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& s_info = mgr_param.comm->sensor_static_info_array.at(idx);
  auto& info = sensor_init_dynamic_info.by_sensor_mode_info[config.sensor_mode];

  config_out.tgWidth = config.tg_width;
  config_out.tgHeight = config.tg_height;
  config_out.sensorMode = config.sensor_mode;
  config_out.sensorLineLength = info.line_length & 0x0000FFFF;
  config_out.sensorLineTime = info.line_time;
  config_out.sensorFineIntegLine = info.fine_integ_line;
  config_out.sensorPixelClk = info.pixel_clock;
  config_out.sensorFno = config.fno;
  config_out.sensorMinGain = info.min_gain;
  config_out.sensorMaxGain = info.max_gain;
  config_out.sensorGainStepUnit = sensor_init_dynamic_info.gain_step_unit;
  config_out.sensorExpUnitNs = info.line_time * info.shutter_step;
  config_out.sensorMinTimeNs = info.min_time_ns;
  config_out.sensorMaxFpsX10 = s_info.info.mode_stats[config.sensor_mode].fps;
  config_out.sensorIsoBase = 100;  // todo
  config_out.sensorMiniIso = sensor_init_dynamic_info.gain_iSO;
  config_out.tuningMapInfo.sensorDrvId =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.tuningMapInfo.action = mgr_param.db_key.eAction;
  config_out.tuningMapInfo.project = mgr_param.db_key.eProject;
  config_out.tuningMapInfo.sensorMode = mgr_param.db_key.eSensorMode;
  config_out.tuningMapInfo.custom_00 = mgr_param.db_key.eCustom;
  config_out.tuningMapInfo.app = mgr_param.db_key.eApp;
  config_out.tuningMapInfo.camera_module = mgr_param.db_key.eCameraModule;
  config_out.subFlashCustomization = config.sub_flash_enable;

  flash_Unit units[] = {
    {0, &config_out, sizeof(config_out)},
  };
  flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_Config, &group, sizeof(group), NULL, 0);

  return 0;
}

int32_t FlashMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                              const Mgr3AParam& mgr_param,
                              FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->flash_config;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& s_info = mgr_param.comm->sensor_static_info_array.at(idx);
  auto& info = sensor_init_dynamic_info.by_sensor_mode_info[config.sensor_mode];

  config_out.tgWidth = config.tg_width;
  config_out.tgHeight = config.tg_height;
  config_out.sensorMode = config.sensor_mode;
  config_out.sensorLineLength = info.line_length & 0x0000FFFF;
  config_out.sensorLineTime = info.line_time;
  config_out.sensorFineIntegLine = info.fine_integ_line;
  config_out.sensorPixelClk = info.pixel_clock;
  config_out.sensorFno = config.fno;
  config_out.sensorMinGain = info.min_gain;
  config_out.sensorMaxGain = info.max_gain;
  config_out.sensorGainStepUnit = sensor_init_dynamic_info.gain_step_unit;
  config_out.sensorExpUnitNs = info.line_time * info.shutter_step;
  config_out.sensorMinTimeNs = info.min_time_ns;
  config_out.sensorMaxFpsX10 = s_info.info.mode_stats[config.sensor_mode].fps;
  config_out.sensorIsoBase = 100;  // todo
  config_out.sensorMiniIso = sensor_init_dynamic_info.gain_iSO;
  config_out.tuningMapInfo.sensorDrvId =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.tuningMapInfo.action = mgr_param.db_key.eAction;
  config_out.tuningMapInfo.project = mgr_param.db_key.eProject;
  config_out.tuningMapInfo.sensorMode = mgr_param.db_key.eSensorMode;
  config_out.tuningMapInfo.custom_00 = mgr_param.db_key.eCustom;
  config_out.tuningMapInfo.app = mgr_param.db_key.eApp;
  config_out.tuningMapInfo.camera_module = mgr_param.db_key.eCameraModule;

  flash_Unit units[] = {
    {0, &config_out, sizeof(config_out)},
  };
  flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_LightWeightReConfig, &group, sizeof(group), NULL, 0);

  return 0;
}

int32_t FlashMgrAdapt::Pause(const Mgr3AParam& /*mgr_param*/,
                             FlashInfo* const /*info_out*/) {
  return 0;
}

int32_t FlashMgrAdapt::Resume(const Mgr3AParam& /*mgr_param*/,
                              FlashInfo* const /*info_out*/) {
  return 0;
}

int32_t FlashMgrAdapt::Start(const mtk_3a_start& start,
                             const Mgr3AParam& mgr_param,
                             FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& start_out = info_out->flash_start;

  uint64_t id = 0;
  awb_output_ctrl::Value awb_out = {};
  auto ret = mgr_param._3a_output->awb.ReadLast(id, awb_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AWB last data!", __FUNCTION__, __LINE__);
    return 0;
  }

  auto awb_info =
      reinterpret_cast<const awb_output_info*>(awb_out.sp_vec->data());
  start_out.aaoYWidth = awb_info->awb_stat_config.windownum_x;
  start_out.aaoYHeight = awb_info->awb_stat_config.windownum_y;

  flash_Unit units[] = {
    {0, &start_out, sizeof(start_out)},
  };
  flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_Start, &group, sizeof(group), NULL, 0);

  return 0;
}

int32_t FlashMgrAdapt::SetParams(const mtk_3a_param& param,
                                 const Mgr3AParam& mgr_param,
                                 FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input_out = info_out->flash_input;
  auto& calc_out = info_out->flash_calc;

  if (param.capture_intent == MTK_CONTROL_CAPTURE_INTENT_VIDEO_RECORD) {
    m_video_mode = 1;
    return 0;
  } else {
    m_video_mode = 0;
  }

  mgr_param._3a_output->flash.ReLoadInfo();

  input_out.is_dummy_request = param.is_dummy_request;

  uint64_t id = 0;
  ae_output_ctrl::Value ae_out = {};
  auto ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ae_info = reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());

  input_out.capInfo.manualSensitivity = param.ae_iso_speed_mode;
  // input_out.capInfo;
  input_out.capInfo.digRatio = param.zoom_ratio;
  input_out.capInfo.evIndex = param.ae_exp_index;
  input_out.capInfo.evStep = param.ae_exp_step;
  // input_out.capInfo.bitMode;
  input_out.capInfo.aeMode = param.ae_mode;
  input_out.capInfo.flashMode = param.strobe_mode;
  // input_out.capInfo.highBrightness;
  // input_out.capInfo.MVHDRMode;
  MtkCameraFaceMetadata faces_t = param.faces;
  // input_out.capInfo.fdInfo = reinterpret_cast<void*>(&faces_t);
  input_out.capInfo.fdInfo.number_of_faces = faces_t.number_of_faces;
  if (faces_t.number_of_faces > 0 &&
      faces_t.number_of_faces <= FLASH_FACE_MAX_NUM) {
    for (int i = 0; i < faces_t.number_of_faces; i++) {
      input_out.capInfo.fdInfo.faces[i].rect[0] =
          faces_t.faces[i].rect[0];
      input_out.capInfo.fdInfo.faces[i].rect[1] =
          faces_t.faces[i].rect[1];
      input_out.capInfo.fdInfo.faces[i].rect[2] =
          faces_t.faces[i].rect[2];
      input_out.capInfo.fdInfo.faces[i].rect[3] =
          faces_t.faces[i].rect[3];
      input_out.capInfo.fdInfo.faces_origin[i].rect[0] =
          faces_t.faces_origin[i].rect[0];
      input_out.capInfo.fdInfo.faces_origin[i].rect[1] =
          faces_t.faces_origin[i].rect[1];
      input_out.capInfo.fdInfo.faces_origin[i].rect[2] =
          faces_t.faces_origin[i].rect[2];
      input_out.capInfo.fdInfo.faces_origin[i].rect[3] =
          faces_t.faces_origin[i].rect[3];
    }
  }
  // input_out.capInfo.mainFlashAAO;
  // input_out.capInfo.flashOnCapture;
  // input_out.capInfo.awbCCT;
  input_out.capInfo.inCharge = 1;

  input_out.tuningMapInfo.sensorDrvId =
    mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  input_out.tuningMapInfo.action = mgr_param.db_key.eAction;
  input_out.tuningMapInfo.project = mgr_param.db_key.eProject;
  input_out.tuningMapInfo.sensorMode = mgr_param.db_key.eSensorMode;
  input_out.tuningMapInfo.custom_00 = mgr_param.db_key.eCustom;
  input_out.tuningMapInfo.app = mgr_param.db_key.eApp;
  input_out.tuningMapInfo.camera_module = mgr_param.db_key.eCameraModule;

  input_out.aeUpdateInfo.i4AOECompLVvalue =
      ae_info->ae_update_info.i4AOECompLVvalue;
  input_out.aeUpdateInfo.u4Device_max_gain =
      ae_info->ae_update_info.u4Device_max_gain;
  input_out.aeUpdateInfo.u4Device_mini_iso =
      ae_info->ae_update_info.u4Device_mini_iso;
  input_out.aeUpdateInfo.rPrvAEPlineTable =
      ae_info->ae_update_info.rPrvAEPlineTable;
  input_out.aeUpdateInfo.i4DeltaBV =
      ae_info->ae_update_info.i4DeltaBV;
  input_out.aeUpdateInfo.bAEStable =
      ae_info->ae_update_info.bAEStable;
  memcpy(&input_out.driverInfo, &param.flash_info, sizeof(strobe_drv_info));

  calc_out.is_flash_force_off = param.is_flash_force_off;

  calc_out.flash_full_cali_en = param.flash_full_cali_en;
  calc_out.flash_fast_cali_en = param.flash_fast_cali_en;
  calc_out.pre_flash = param.pre_flash;

  flash_Unit units[] = {
    {0, &input_out, sizeof(input_out)},
  };
  flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_SetParam, &group, sizeof(group), NULL, 0);

  return 0;
}

int32_t FlashMgrAdapt::PreCalculate(const mtk_3a_request& request,
                                 const Mgr3AParam& mgr_param,
                                 FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& calc_out = info_out->flash_calc;

  if (m_mock_mode || m_video_mode)
    return 0;

  calc_out.isMainFlash = 0;
  calc_out.isAiMainFlash = 0;
  calc_out.isSlowSyncMainFlash = 0;

  if (request.flash_type == mtk::hal3a::MtkFlashType::kMainFlash) {
    calc_out.isMainFlash = 1;
  }

  if (request.flash_type == mtk::hal3a::MtkFlashType::kSlowSyncMainFlash) {
    calc_out.isSlowSyncMainFlash = 1;
  }

  if (request.flash_type == mtk::hal3a::MtkFlashType::kAiFlashMainFlash ||
      calc_out.is_flash_force_off) {
    calc_out.isAiMainFlash = 1;
  }

  uint64_t id = 0;
  ae_output_ctrl::Value ae_out = {};
  auto ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ae_info = reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
  auto exp_setting = ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T];

  calc_out.algoPara.exp = exp_setting.exposure_ns / 1000;
  calc_out.algoPara.afe = exp_setting.afe_gain;
  calc_out.algoPara.isp = exp_setting.isp_gain;
  calc_out.iso_base = exp_setting.iso_base;

  flash_Unit units[] = {
    {0, &calc_out, sizeof(calc_out)},
  };
  flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_DoPreCalc, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t FlashMgrAdapt::Calculate(const mtk_3a_request& request,
                                 const Mgr3AParam& mgr_param,
                                 FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;
  auto& calc_out = info_out->flash_calc;
  auto& input_out = info_out->flash_input;
  bool is_dummy_request = input_out.is_dummy_request;
  int32_t stt_id  = (request.buf_info.request_id & 0xFFFFFFFF);
  calc_out.db_path = mgr_param.comm->db_path;
  if (NULL == calc_out.db_path) {
    MY_LOGE("[%s:%d] db path from mgr_param is NULL",
            __FUNCTION__, __LINE__);
  }

  if (m_mock_mode)
    return 0;
  calc_out.scenario = request.scenario;
  //
  uint64_t id = 0;
  ae_output_ctrl::Value ae_out = {};
  auto ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ae_info = reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());

  calc_out.bAEStable = ae_info->ae_update_info.bAEStable;
  calc_out.bvValue_x10 = ae_info->ae_update_info.i4BVvalue_x10;
  calc_out.isVideoMode = m_video_mode;
  if (m_video_mode) {
    flash_Unit units[] = {
      {0, &calc_out, sizeof(calc_out)},
    };
    flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    FlashMgr::GetInstance(idx)->SendFlashCtrl(
        FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
    return 0;
  }
  //
  id = 0;
  awb_output_ctrl::Value awb_out = {};
  ret = mgr_param._3a_output->awb.ReadLast(id, awb_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AWB last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto awb_info =
      reinterpret_cast<const awb_output_info*>(awb_out.sp_vec->data());
  //
  id = 0;
  flicker_output_ctrl::Value flicker_out = {};
  ret = mgr_param._3a_output->flicker.ReadLast(id, flicker_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get flicker last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto flicker_info =
      reinterpret_cast<const flicker_output_info*>(flicker_out.sp_vec->data());
  //
  id = 0;
  af_output_ctrl::Value af_out = {};
  ret = mgr_param._3a_output->af.ReadLast(id, af_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get af last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto af_info = reinterpret_cast<const af_output_info*>(af_out.sp_vec->data());
  calc_out.s_is_af_support = af_info->s_is_af_support;
  calc_out.res_is_focus_finish = af_info->res_is_focus_finish;
  //
  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] stt buf is null !", __FUNCTION__, __LINE__);
    return 0;
  }
  if (!request.stt_buf.buf->ae_awb_stats_enabled) {
    MY_LOGE("[%s:%d] aao is not enabled !", __FUNCTION__, __LINE__);
    return 0;
  }

  auto exp_setting = ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T];

  calc_out.algoPara.exp = exp_setting.exposure_ns / 1000;
  calc_out.algoPara.afe = exp_setting.afe_gain;
  calc_out.algoPara.isp = exp_setting.isp_gain;
  calc_out.iso_base = exp_setting.iso_base;

  stt_output_ctrl::Value stt_out = {};
  ret = mgr_param._3a_output->stt.ReadLast(id, stt_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get stt last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto stt_info = reinterpret_cast<const stt_output_info*>
                  (stt_out.sp_vec->data());

  calc_out.exePara.staBuf = reinterpret_cast<const void*>
                            (stt_info->raw_stat);
  if (stt_info->raw_stat == nullptr) {
    MY_LOGE("[%s:%d] raw stat is null !", __FUNCTION__, __LINE__);
    return 0;
  }
  calc_out.exePara.staX = stt_info->raw_stat->aao.stat_width;
  calc_out.exePara.staY = stt_info->raw_stat->aao.stat_height;

  if (flicker_info->flickerState == HAL_FLICKER_AUTO_50HZ)
    calc_out.exePara.flickerMode = FLASH_FLICKER_AUTO_50HZ;
  else if (flicker_info->flickerState == HAL_FLICKER_AUTO_60HZ)
    calc_out.exePara.flickerMode = FLASH_FLICKER_AUTO_60HZ;
  calc_out.exePara.NonPreferencePrvAWBGain.i4R =
      awb_info->awb_isp_info.awbgain_nopref.i4R;
  calc_out.exePara.NonPreferencePrvAWBGain.i4G =
      awb_info->awb_isp_info.awbgain_nopref.i4G;
  calc_out.exePara.NonPreferencePrvAWBGain.i4B =
      awb_info->awb_isp_info.awbgain_nopref.i4B;
  calc_out.exePara.PreferencePrvAWBGain.i4R =
      awb_info->awb_isp_info.current_awbgain.i4R;
  calc_out.exePara.PreferencePrvAWBGain.i4G =
      awb_info->awb_isp_info.current_awbgain.i4G;
  calc_out.exePara.PreferencePrvAWBGain.i4B =
      awb_info->awb_isp_info.current_awbgain.i4B;
  memcpy(&calc_out.exePara.debug_info,
         &awb_info->awb_isp_info.debug_info, sizeof(int32_t) * 39);
  calc_out.exePara.i4AWBCCT = awb_info->awb_isp_info.cct;
  calc_out.exePara.lv =
      ae_info->ae_update_info.i4AOECompLVvalue;

  calc_out.isFlashOn = 0;
  calc_out.mainFlashType = kMainFlashDefault;

  calc_out.currentEV_x1000 = ae_info->ae_update_info.i4AECurrentEV_x1000;
  calc_out.realLV_x10 = ae_info->ae_output_isp_info.i4RealLightValue_x10;
  calc_out.diopters = af_info->res_lens_focus_distance;
  calc_out.request_id = (req_id & 0xFFFFFFFF);

  if (calc_out.flash_full_cali_en || calc_out.flash_fast_cali_en) {
    flash_Unit units[] = {
      {0, &calc_out, sizeof(calc_out)},
    };
    flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    FlashMgr::GetInstance(idx)->SendFlashCtrl(
        FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
  } else {
    if ((request.flash_type == mtk::hal3a::MtkFlashType::kPreFlash) &&
        (request.flash_status == mtk::hal3a::MtkFlashStatus::kStillOn) &&
        (request.buf_info.flash_state ==
         mtk::hal3a::MtkSttBufFlashState::kFlashFired) &&
        (request.flash_3a_action == mtk::hal3a::MtkFlash3AAction::kNone) &&
        (!is_dummy_request)) {
      calc_out.isFlashOn = kPreflashOn;
      flash_Unit units[] = {
        {0, &calc_out, sizeof(calc_out)},
      };
      flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      FlashMgr::GetInstance(idx)->SendFlashCtrl(
          FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
    }
    if ((request.previous_flash_type == mtk::hal3a::MtkFlashType::kPreFlash) &&
        (request.flash_status == mtk::hal3a::MtkFlashStatus::kChangeToOff)) {
      calc_out.isFlashOn = kPreflashChangeToOff;
      calc_out.preflash_off_req_id = calc_out.request_id;
      flash_Unit units[] = {
        {0, &calc_out, sizeof(calc_out)},
      };
      flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      FlashMgr::GetInstance(idx)->SendFlashCtrl(
          FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
    }
    if ((request.flash_status == mtk::hal3a::MtkFlashStatus::kStillOff) &&
        (request.buf_info.flash_state ==
         mtk::hal3a::MtkSttBufFlashState::kFlashOff) &&
        (calc_out.preflash_off_req_id <= stt_id)) {
      calc_out.isFlashOn = kPreflashOff;
      calc_out.preflash_off_req_id = 0;
      flash_Unit units[] = {
        {0, &calc_out, sizeof(calc_out)},
      };
      flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      FlashMgr::GetInstance(idx)->SendFlashCtrl(
          FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
    }
  }

  if ((isMainFlash(request.flash_type) ||
       isMainFlash(request.previous_flash_type)) &&
      (request.scenario == mtk::hal3a::kCaptureP2)) {
    calc_out.dumpMainFlashAaoEn = true;
  } else {
    calc_out.dumpMainFlashAaoEn = false;
  }

  if (request.flash_type == mtk::hal3a::MtkFlashType::kMainFlash ||
      request.flash_type == mtk::hal3a::MtkFlashType::kSlowSyncMainFlash) {
    calc_out.mainFlashType = kMainFlash;
    flash_Unit units[] = {
      {0, &calc_out, sizeof(calc_out)},
    };
    flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    FlashMgr::GetInstance(idx)->SendFlashCtrl(
        FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
  } else if ((request.previous_flash_type ==
              mtk::hal3a::MtkFlashType::kMainFlash ||
              request.previous_flash_type ==
              mtk::hal3a::MtkFlashType::kSlowSyncMainFlash) &&
      (request.flash_status == mtk::hal3a::MtkFlashStatus::kChangeToOff)) {
    calc_out.mainFlashType = kMainFlashEnd;
    flash_Unit units[] = {
      {0, &calc_out, sizeof(calc_out)},
    };
    flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    FlashMgr::GetInstance(idx)->SendFlashCtrl(
        FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
  } else if (request.flash_type ==
             mtk::hal3a::MtkFlashType::kAiFlashMainFlash ||
      calc_out.is_flash_force_off) {
    calc_out.mainFlashType = kAiMainFlash;
    flash_Unit units[] = {
      {0, &calc_out, sizeof(calc_out)},
    };
    flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    FlashMgr::GetInstance(idx)->SendFlashCtrl(
        FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
  } else if (request.previous_flash_type ==
      mtk::hal3a::MtkFlashType::kAiFlashMainFlash  &&
      (request.flash_status == mtk::hal3a::MtkFlashStatus::kChangeToOff)) {
    calc_out.mainFlashType = kAiMainFlashEnd;
    flash_Unit units[] = {
      {0, &calc_out, sizeof(calc_out)},
    };
    flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    FlashMgr::GetInstance(idx)->SendFlashCtrl(
        FlashCtrl_DoCalc, &group, sizeof(group), NULL, 0);
  }

  MY_LOGD("[%s:%d] "
          "requestId:%lx aaoRequestId:%lx, "
          "preflashOffReqId:%d, sttId:%d "
          "isDummyRequest:%d aaoW:%d aaoH:%d, "
          "flash type:%d flash status:%d flash state:%d, "
          "isFlashOn:%d "
          "mainFlashType:%d "
          "flash_full_cali_en:%d flash_fast_cali_en:%d",
          __FUNCTION__, __LINE__,
          mgr_param.request_id, request.buf_info.request_id,
          calc_out.preflash_off_req_id, stt_id,
          is_dummy_request,
          calc_out.exePara.staX, calc_out.exePara.staY,
          request.flash_type,
          request.flash_status,
          request.buf_info.flash_state,
          calc_out.isFlashOn,
          calc_out.mainFlashType,
          calc_out.flash_full_cali_en,
          calc_out.flash_fast_cali_en);

  return 0;
}

int32_t FlashMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                               const mtk_result_event& mgr_event,
                               flash_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;

  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    flash_output_ctrl::Key key_t = {};
    flash_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    flash_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  flash_Unit units[] = {
    {0, uniq_ptr.get(), sizeof(uniq_ptr)},
  };
  flash_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_GetResult, &group, sizeof(group), NULL, 0);
  bool is_final = mgr_param.update_partial_result ? false : true;
  flash_output_ctrl::Key key = { .enq_id = std::nullopt,
                              .uniq_id = req_id, .is_final = is_final };
  out->Write(key, std::move(uniq_ptr));

  return 0;
}

int32_t FlashMgrAdapt::Stop(const mtk_3a_stop& stop,
                            const Mgr3AParam& mgr_param,
                            FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_Stop, NULL, 0, NULL, 0);
  flash_output_ctrl& output_ctrl = mgr_param._3a_output->flash;
  output_ctrl.clearQueue();

  return 0;
}

int32_t FlashMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                              const Mgr3AParam& mgr_param,
                              FlashInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  auto& calc_out = info_out->flash_calc;
  MY_LOGD("[%s:%d] Reset preflash request id =%d",
    __FUNCTION__, __LINE__, calc_out.preflash_off_req_id);
  calc_out.preflash_off_req_id = 0;

  FlashMgr::GetInstance(idx)->SendFlashCtrl(
      FlashCtrl_Uninit, NULL, 0, NULL, 0);

  return 0;
}
