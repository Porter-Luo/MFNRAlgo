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
#define LOG_TAG "af_mgr"

#include <memory>
#include <utility>
#include <vector>

#include "aaa/common/mgr_3a_adapter/AfMgrAdapt.h"
#include "mtkcam-interfaces/include/mtkcam-interfaces/custom/aaa/aaa/af/custom_af_param_if.h"

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_AF_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("{ADA} " fmt, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("{ADA} " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("{ADA} " fmt, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("{ADA} " fmt, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("{ADA} " fmt, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("{ADA} " fmt, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("{ADA} " fmt, ##arg)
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

void AfMgrAdapt::LogPrint(int32_t level, const char* tag, const char* str) {
  auto log_lv = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.af_mgr.log_lv", level);

  switch (log_lv) {
    case 1:
      CAM_ULOGI_TAG(NSCam::Utils::ULog::MOD_AF_BASIC, tag, "%s", str);
      // CAM_ULOGMI("{%s} %s", tag, str);
      break;
    case 2:
      CAM_ULOGW_TAG(NSCam::Utils::ULog::MOD_AF_BASIC, tag, "%s", str);
      // CAM_ULOGMW("{%s} %s", tag, str);
      break;
    case 3:
      CAM_ULOGE_TAG(NSCam::Utils::ULog::MOD_AF_BASIC, tag, "%s", str);
      // CAM_ULOGME("{%s} %s", tag, str);
      break;
    default:
      CAM_ULOGD_TAG(NSCam::Utils::ULog::MOD_AF_BASIC, tag, "%s", str);
      // CAM_ULOGMD("{%s} %s", tag, str);
      break;
  }
}

#define ADP_SENSOR_IDX_MAX (20)
#define GETLATESTINFO_INIT (-1)

static mtk::hal3a::Mtk3AScenario preScenario[ADP_SENSOR_IDX_MAX] = {
    mtk::hal3a::Mtk3AScenario::kPreview};
static eAFControl lastDueAfTrigger[ADP_SENSOR_IDX_MAX] = {AfCommand_Idle};
static int debugProp = 0;

// single camera only
static int status = 0;
static uint32_t mock_mode = 0;
static bool flash_calib_en = false;
static uint32_t af_aiseg_en = 0;
static int32_t m_pre_sensor_mode[ADP_SENSOR_IDX_MAX];

// for getlatestinfo
static std::vector<struct af_stat_buf> m_af_stat_buf[ADP_SENSOR_IDX_MAX];
static uint64_t setparam_request_num[ADP_SENSOR_IDX_MAX] = {0};
static uint64_t getinfo_request_num[ADP_SENSOR_IDX_MAX] = {0};
static int32_t af_thread_seamless[ADP_SENSOR_IDX_MAX] = {0};
static std::mutex m_GetResultLock = {};
static std::mutex m_AFTimeout = {};
// special case
static uint32_t af_timeout[ADP_SENSOR_IDX_MAX] = {0};

int32_t AfMgrAdapt::GetStaticInfo(const uint32_t idx,
                                  af_static_info& static_info) {
  return 0;
}

int32_t AfMgrAdapt::Init(const mtk_3a_init& init,
                         const MgrAFParam& mgr_param,
                         AfInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& init_out = info_out->af_init;
  init_out.sensor_dev = dev;
  init_out.db_path = mgr_param.comm->db_path;
  if (NULL == init_out.db_path) {
    MY_LOGE("[%s:%d] db path from mgr_param is NULL, dev %d", __FUNCTION__,
            __LINE__, init_out.sensor_dev);
  }

  preScenario[idx] = mtk::hal3a::Mtk3AScenario::kPreview;

  AFUtilFuncPtr func_ptr;
  memset(&func_ptr, 0, sizeof(AFUtilFuncPtr));
  func_ptr.PropertyGet = NSCam::Utils::Properties::property_get_int32;
  func_ptr.PropertySet = NSCam::Utils::Properties::property_set;
  func_ptr.LogOut = LogPrint;
  // struct afasst_init_ext test_data;
  af_Unit units[] = {
      {0, &init_out, sizeof(init_out)},
      {1, &(func_ptr), sizeof(AFUtilFuncPtr)},
  };
  af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_Init, &group, sizeof(group),
                                      NULL, 0);

  auto& config_out = info_out->af_config;
  config_out.vcm_is_support_af = init.is_vcm_support;
  config_out.ozoom_is_support_af = init.is_ozoom_support;
  mock_mode = init.mock_mode;

  auto& start_out = info_out->af_start;
  auto& Single2A = init.cal_aa.Single2A;
  // pos
  start_out.otp_inf_pos = Single2A.S2aAf[0];
  start_out.otp_mac_pos = Single2A.S2aAf[1];
  start_out.otp_50cm_pos = Single2A.S2aAf[2];
  start_out.otp_mid_pos = Single2A.S2aAF_t.AF_Middle_calibration;
  // distance
  start_out.otp_inf_distance = Single2A.S2aAF_t.AF_infinite_pattern_distance;
  start_out.otp_mac_distance = Single2A.S2aAF_t.AF_Macro_pattern_distance;
  // temperature
  start_out.otp_inf_temperature =
      Single2A.S2aAF_t.AF_infinite_calibration_temperature;
  start_out.otp_mac_temperature =
      Single2A.S2aAF_t.AF_macro_calibration_temperature;
  start_out.otp_mid_temperature =
      Single2A.S2aAF_t.AF_Middle_calibration_temperature;
  // postured pos
  start_out.otp_posture_inf_pos =
      Single2A.S2aAF_t.Posture_AF_infinite_calibration;
  start_out.otp_posture_mac_pos = Single2A.S2aAF_t.Posture_AF_macro_calibration;
  // dac bit
  start_out.otp_dac_bitdepth = (Single2A.S2aAF_t.AF_dac_code_bit_depth > 0)
                                   ? (Single2A.S2aAF_t.AF_dac_code_bit_depth)
                                   : (init.vcm_capability.af_calib_code_bits);

  // ozoom
  start_out.otp_ozoom_cali_num = Single2A.S2aAF_t.Optical_zoom_cali_num;
  memcpy(start_out.otp_ozoom_cali_data, Single2A.S2aAF_t.Optical_zoom_AF_cali,
         sizeof(Single2A.S2aAF_t.Optical_zoom_AF_cali));
  if (0 == start_out.otp_inf_pos) {
    MY_LOGI("[%s:%d] idx(%d) No OTP data. inf %d mac %d",
        __FUNCTION__, __LINE__, idx,
        start_out.otp_inf_pos, start_out.otp_mac_pos);
  }
  MY_LOGI("[%s:%d] idx(%d) inf(%d) mac(%d) prescene[%d]=%d,"
    "dac_bitdepth %d(%d/%d)",
    __FUNCTION__, __LINE__, idx,
    start_out.otp_inf_pos, start_out.otp_mac_pos,
    idx, preScenario[idx], start_out.otp_dac_bitdepth,
    Single2A.S2aAF_t.AF_dac_code_bit_depth,
    init.vcm_capability.af_calib_code_bits);

  return 0;
}

int32_t AfMgrAdapt::Config(const mtk_3a_config& config,
                           const MgrAFParam& mgr_param,
                           AfInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& config_out = info_out->af_config;
  auto& start_out = info_out->af_start;
  auto& calc_out = info_out->af_calc;

  debugProp = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.af_mgr.enable", 0);
  af_aiseg_en = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.af.aiseg", 1);

  m_af_stat_buf[idx].clear();
  m_af_stat_buf[idx].shrink_to_fit();
  setparam_request_num[idx] = GETLATESTINFO_INIT;
  getinfo_request_num[idx] = GETLATESTINFO_INIT;
  af_thread_seamless[idx] = 0;
  af_timeout[idx] = 0;

  config_out.tg_size_w = config.tg_width;
  config_out.tg_size_h = config.tg_height;
  config_out.bin_size_w = config.tg_width;   // no used bin size at ISP7
  config_out.bin_size_h = config.tg_height;  // no used bin size at ISP7
  info_out->af_input.tg_height = config.tg_height;
  info_out->af_input.tg_width = config.tg_width;

  MY_LOGI("[%s:%d] idx(%d) is_support_af(%d/%d) tg_w_h(%d %d)",
          __FUNCTION__, __LINE__, idx,
          config_out.vcm_is_support_af, config_out.ozoom_is_support_af,
          config_out.tg_size_w, config_out.tg_size_h);

  config_out.pixel_clk =
      sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .pixel_clock;
  config_out.pixel_in_line =
      sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .line_length;
  config_out.sensor_rolling_shutter = sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .rolling_shutter;
  MY_LOGI("[%s:%d] ExtendROI sensor_pclk(%u) sensor_line(%d) sensor_mode(%d)",
    __FUNCTION__, __LINE__, config_out.pixel_clk, config_out.pixel_in_line,
    config.control_config.sensor_mode);


  config_out.is_aov_mode = config.aov_enable;

  m_pre_sensor_mode[idx] = config.control_config.sensor_mode;

  // DB key
  config_out.db_key_sensor_id =
      mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.db_key_action = mgr_param.db_key.eAction;
  config_out.db_key_project = mgr_param.db_key.eProject;
  config_out.db_key_sensor_mode = mgr_param.db_key.eSensorMode;
  config_out.db_key_custom_00 = mgr_param.db_key.eCustom;
  config_out.db_key_app = mgr_param.db_key.eApp;
  config_out.db_key_cam_module = mgr_param.db_key.eCameraModule;

  // subsample
  calc_out.sys_max_fps_x1000 =
     config.ae_max_fps / config.control_config.subsample_count;
  calc_out.sys_do_subsample = config.is_subsample_mode;

  MY_LOGI("[%s:%d] idx(%d), DBKey : sensor_id(0x%x) "
    "action(%d) project(%d) sensor_mode(%d) "
    "custom_00(%d) app(%d) module_id(%d) subs(%d) fps(%d)"
    , __FUNCTION__, __LINE__, idx,
    config_out.db_key_sensor_id,
    config_out.db_key_action,
    config_out.db_key_project,
    config_out.db_key_sensor_mode,
    config_out.db_key_custom_00,
    config_out.db_key_app,
    config_out.db_key_cam_module,
    calc_out.sys_do_subsample,
    calc_out.sys_max_fps_x1000);
  {
    af_Unit units[] = {
        {0, &config_out, sizeof(config_out)},
    };
    af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_Config, &group, sizeof(group),
                                        NULL, 0);
  }

  // move AfMgr::Start to Hal3A AfMgrAdapter::Config stage
  {
    af_Unit units[] = {
        {0, &start_out, sizeof(start_out)},
    };
    af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_Start, &group, sizeof(group),
                                        NULL, 0);
  }

  return 0;
}

int32_t AfMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                                        const MgrAFParam& mgr_param,
                                        AfInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& input_out = info_out->af_input;

  m_af_stat_buf[idx].clear();
  m_af_stat_buf[idx].shrink_to_fit();
  setparam_request_num[idx] = GETLATESTINFO_INIT;
  getinfo_request_num[idx] = GETLATESTINFO_INIT;
  af_thread_seamless[idx] = 1;
  af_timeout[idx] = 0;

  // re-config info
  input_out.is_seamless_flag = 1;  //  param.fast_switch_param.is_seamless;
  input_out.sensor_mode = config.sensor_mode;
  input_out.tg_width = config.tg_width;
  input_out.tg_height = config.tg_height;
  if (input_out.is_seamless_flag) {
    input_out.pixel_clk =
         sensor_init_dynamic_info
             .by_sensor_mode_info[config.control_config.sensor_mode]
             .pixel_clock;
    input_out.pixel_in_line =
         sensor_init_dynamic_info
             .by_sensor_mode_info[config.control_config.sensor_mode]
             .line_length;
    input_out.sensor_rolling_shutter =
         sensor_init_dynamic_info
             .by_sensor_mode_info[config.control_config.sensor_mode]
             .rolling_shutter;
    MY_LOGD("[%s:%d] ExtendROI sensor_pclk(%u) sensor_line(%d) sensor_mode(%d)",
    __FUNCTION__, __LINE__, input_out.pixel_clk, input_out.pixel_in_line,
    config.control_config.sensor_mode);
    MY_LOGD("[%s:%d] idx(%d) LightWeightReConfig info: %d %d %d\n",
        __FUNCTION__, __LINE__, idx, config.sensor_mode,
            config.tg_width, config.tg_height);
  }

  af_Unit units[] = {
      {0, &input_out, sizeof(input_out)},
  };
  af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_SetParam, &group, sizeof(group),
                                      NULL, 0);

  return 0;
}

int32_t AfMgrAdapt::FastSwitchTransform(const mtk_3a_param& param,
                                        const MgrAFParam& mgr_param,
                                        AfInfo* const info_out,
                                        af_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;
  // auto& trans_id = mgr_param.transform_result_id;

  af_output_ctrl::Value af_out = {};
  if (mgr_param._3a_output->af.Read(mgr_param.transform_result_id, af_out) !=
      0) {
    CAM_ULOGM_ASSERT(false, "[%s:%d] idx(%d) Fail to read id = #%lx af data",
    __FUNCTION__, __LINE__, idx, mgr_param.transform_result_id);
  }

  AAA_TRACE_D("AF_FastSwitchTransform");
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  uniq_ptr.get()->resize(sizeof(af_output_info));

  // AfMgr::GetInstance(idx)->GetResult(uniq_ptr.get());
  auto af_trans_out = reinterpret_cast<af_output_info*>(uniq_ptr->data());
  auto af_info = reinterpret_cast<const af_output_info*>(af_out.sp_vec->data());
  // uniq_ptr->resize(sizeof(af_output_info));
  memcpy(af_trans_out, af_info, sizeof(af_output_info));

  out->Write(req_id, std::move(uniq_ptr));
  AAA_TRACE_END_D;

  return 0;
}

int32_t AfMgrAdapt::Pause(const MgrAFParam& mgr_param) {
  return 0;
}

int32_t AfMgrAdapt::Resume(const MgrAFParam& mgr_param) {
  return 0;
}

int32_t AfMgrAdapt::Start(const mtk_3a_start& start,
                          const MgrAFParam& mgr_param,
                          AfInfo* const info_out) {
  // move af_mgr::Start to Adapter Config, for sync AF early initAF
  return 0;
}

int32_t AfMgrAdapt::SetParams(const mtk_3a_param& param,
                              const MgrAFParam& mgr_param,
                              AfInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& input_out = info_out->af_input;
  auto& calc_out = info_out->af_calc;

  int32_t dbg_log = 0;

  if (param.fast_switch_param.is_seamless > 0 ||
      param.af_notify_timeout > 0 ||
      param.inflight_capture > 0 ||
      param.pause_af > 0 ||
      param.af_trigger > 0 ||
      param.ae_precap_trigger > 0 ||
      param.is_notify_capture_done > 0) {
    dbg_log = 1;
  }

  mgr_param._3a_output->af.ReLoadInfo();

  flash_calib_en = (param.flash_full_cali_en | param.flash_fast_cali_en);

  // DB key
  input_out.db_key_sensor_id =
      mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  input_out.db_key_action = mgr_param.db_key.eAction;
  input_out.db_key_project = mgr_param.db_key.eProject;
  input_out.db_key_sensor_mode = mgr_param.db_key.eSensorMode;
  input_out.db_key_custom_00 = mgr_param.db_key.eCustom;
  input_out.db_key_app = mgr_param.db_key.eApp;
  input_out.db_key_cam_module = mgr_param.db_key.eCameraModule;

  // syncaf info
  input_out.syncaf_is_low_fps = (MTK_MULTICAM_LOW_FPS_ON == param.low_fps
    || MTK_MULTICAM_LOW_FPS_TRANSISTION_HIGH_TO_LOW  == param.low_fps)
    ? (1) : (0);

  // fast switch info
  input_out.is_seamless_flag = param.fast_switch_param.is_seamless;
  input_out.sensor_mode = param.fast_switch_param.sensor_mode;
  input_out.tg_width = param.fast_switch_param.tg_size.w;
  input_out.tg_height = param.fast_switch_param.tg_size.h;

  input_out.is_notify_timeout = param.af_notify_timeout;
  // speical case for AF timeout
  {
      std::lock_guard<std::mutex> autoLock(m_AFTimeout);
      if (af_timeout[idx] == 1) {
        MY_LOGD("[%s:%d] idx %d, af_timeout: %d \n", __FUNCTION__, __LINE__,
            idx, af_timeout[idx]);
        input_out.is_notify_timeout = af_timeout[idx];
        af_timeout[idx] = 0;
      }
  }

  // sys info
  calc_out.sys_is_mstream_hdr_mode = param.is_mstream;
  calc_out.sys_is_hdr_se_frame = 0;
  calc_out.sys_is_stagger_hdr_mode = param.is_stagger;
  calc_out.sys_ae_valid_exp = param.ae_valid_exp;
  calc_out.sys_is_capture_intent = (1 == param.inflight_capture) ? (1) : (0);

  // af command
  calc_out.cmd_af_mode = param.af_mode;
  calc_out.cmd_pause_af = param.pause_af;
  calc_out.cmd_request_num = param.request_id;
  calc_out.cmd_autofocus = (eAFControl)param.af_trigger;

  // backup for getlastestinfo
  if (!param.is_dummy_request) {
    setparam_request_num[idx] = param.request_id;
  }

  // cmd_precapture
  if (param.is_notify_capture_done &&
      param.ae_precap_trigger == MTK_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE) {
    calc_out.cmd_precapture = AfCommand_Cancel;
  } else {
    calc_out.cmd_precapture = (eAFControl)param.ae_precap_trigger;
  }

  // update from getlatestinfo
  MY_LOGD_IF(
      debugProp || dbg_log,
      "[%s] idx(%d), req_id(%lx), dummy(%d), af_mode(%d), af_trigger(%d), "
      "precap(%d) pauseaf(%d) cap_int(%d)",
      __FUNCTION__, idx, param.request_id, param.is_dummy_request,
      param.af_mode, param.af_trigger, param.ae_precap_trigger,
      param.pause_af, param.inflight_capture);
  {
    std::lock_guard<std::mutex> autoLock(m_GetResultLock);
      if (!m_af_stat_buf[idx].empty()) {
        MY_LOGD("[%s:in] idx(%d) req_id(0x%lx) param(%d %d %d %d %d %d %d %d)",
               __FUNCTION__,
               idx,
               param.request_id,
               param.fast_switch_param.is_seamless,
               param.af_notify_timeout,
               param.inflight_capture,
               param.pause_af,
               param.af_mode,
               param.af_trigger,
               param.ae_precap_trigger,
               param.is_notify_capture_done);

        input_out.is_seamless_flag =
            m_af_stat_buf[idx][0].is_seamless_flag;
        if (input_out.is_seamless_flag) {
            input_out.sensor_mode = m_af_stat_buf[idx][0].sensor_mode;
            input_out.tg_width = m_af_stat_buf[idx][0].tg_width;
            input_out.tg_height = m_af_stat_buf[idx][0].tg_height;
            MY_LOGD("[%s:out] idx(%d) fast-switch info: %d %d %d\n",
                __FUNCTION__, idx,
                input_out.sensor_mode,
                input_out.tg_width,
                input_out.tg_height);
        }
        input_out.is_notify_timeout =
            m_af_stat_buf[idx][0].is_notify_timeout;
        calc_out.sys_is_capture_intent =
            (1 == m_af_stat_buf[idx][0].sys_is_capture_intent) ? (1) : (0);

        calc_out.cmd_af_mode = m_af_stat_buf[idx][0].cmd_af_mode;
        calc_out.cmd_pause_af = m_af_stat_buf[idx][0].cmd_pause_af;
        calc_out.cmd_autofocus =
            (eAFControl)m_af_stat_buf[idx][0].cmd_autofocus;

        // special case: late pre-frame af-event but intime current af-event
        if (!param.is_dummy_request &&
            param.request_id > m_af_stat_buf[idx][0].cmd_request_num) {
            if (param.af_trigger > 0) {
                calc_out.cmd_autofocus = (eAFControl)param.af_trigger;
            }
            calc_out.cmd_af_mode = param.af_mode;
        }
        if (m_af_stat_buf[idx][0].is_notify_capture_done &&
            m_af_stat_buf[idx][0].cmd_precapture ==
            MTK_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE) {
          calc_out.cmd_precapture = AfCommand_Cancel;
        } else {
          calc_out.cmd_precapture =
            (eAFControl)m_af_stat_buf[idx][0].cmd_precapture;
        }

        MY_LOGD("[%s:out] idx(%d) req_id(0x%lx) param(%d %d %d %d %d %d %d %d)",
                   __FUNCTION__, idx,
                   m_af_stat_buf[idx][0].cmd_request_num,
                   input_out.is_seamless_flag,
                   input_out.is_notify_timeout,
                   calc_out.sys_is_capture_intent,
                   calc_out.cmd_pause_af,
                   calc_out.cmd_af_mode,
                   calc_out.cmd_autofocus,
                   calc_out.cmd_precapture,
                   m_af_stat_buf[idx][0].is_notify_capture_done);
        m_af_stat_buf[idx].erase(m_af_stat_buf[idx].begin());
      }
  }

  if (input_out.is_seamless_flag) {
    // update af_thread seamless flag
    af_thread_seamless[idx] = 1;
    input_out.pixel_clk =
         sensor_init_dynamic_info
             .by_sensor_mode_info[param.fast_switch_param.sensor_mode]
             .pixel_clock;
    input_out.pixel_in_line =
         sensor_init_dynamic_info
             .by_sensor_mode_info[param.fast_switch_param.sensor_mode]
             .line_length;
    input_out.sensor_rolling_shutter =
         sensor_init_dynamic_info
             .by_sensor_mode_info[param.fast_switch_param.sensor_mode]
             .rolling_shutter;
    MY_LOGD("[%s:%d] ExtendROI sensor_pclk(%u) sensor_line(%d) sensor_mode(%d)",
    __FUNCTION__, __LINE__, input_out.pixel_clk, input_out.pixel_in_line,
    param.fast_switch_param.sensor_mode);
    MY_LOGD("[%s:%d] fast-switch info: %d %d %d\n", __FUNCTION__, __LINE__,
        param.fast_switch_param.sensor_mode,
        param.fast_switch_param.tg_size.w,
        param.fast_switch_param.tg_size.h);
  }

  calc_out.cmd_focus_distance = param.af_focus_distance;
  // optical zoom control
  calc_out.cmd_zoom_target_factor = param.af_zoom_ratio;
  calc_out.cmd_zoom_stop_request = param.af_zoom_stop;
  // due command
  if (lastDueAfTrigger[idx] != AfCommand_Idle) {
    if (calc_out.cmd_autofocus == AfCommand_Idle) {
      MY_LOGD("[%s:%d] idx(%d) cmd_autofocus(%d->%d) by due",
        __FUNCTION__, __LINE__, idx,
              calc_out.cmd_autofocus, lastDueAfTrigger[idx]);

      calc_out.cmd_autofocus = lastDueAfTrigger[idx];
    } else {
      MY_LOGD("[%s:%d] idx(%d) cmd_autofocus keep(%d), skip due(%d)",
        __FUNCTION__, __LINE__, idx,
        calc_out.cmd_autofocus, lastDueAfTrigger[idx]);
    }
    lastDueAfTrigger[idx] = AfCommand_Idle;
  }

  // DEBUG ONLY
  if (debugProp) {
      auto propTestMode = NSCam::Utils::Properties::property_get_int32(
          "vendor.mgr3a.propTestAfMode", -1);
      if (propTestMode >= 0) {
        calc_out.cmd_af_mode = propTestMode;
      }
  }
  // DEBUG ONLY

  for (auto i = 0; i < 9; ++i) {
    calc_out.cmd_af_regions.areas[i].left = param.af_region.areas[i].left;
    calc_out.cmd_af_regions.areas[i].top = param.af_region.areas[i].top;
    calc_out.cmd_af_regions.areas[i].right = param.af_region.areas[i].right;
    calc_out.cmd_af_regions.areas[i].bottom = param.af_region.areas[i].bottom;
  }
  calc_out.cmd_af_regions.count = param.af_region.count;
  //
  calc_out.cmd_crop_region_x = param.prv_crop_region.left;
  calc_out.cmd_crop_region_y = param.prv_crop_region.top;
  calc_out.cmd_crop_region_w =
      (param.prv_crop_region.right - param.prv_crop_region.left);
  calc_out.cmd_crop_region_h =
      (param.prv_crop_region.bottom - param.prv_crop_region.top);
  //
  calc_out.gyro_valid = param.gyro_valid;
  calc_out.gyro_time_stamp = param.gyro_data.timestamp;
  calc_out.gyro_value[0] = param.gyro_data.gyro[0];
  calc_out.gyro_value[1] = param.gyro_data.gyro[1];
  calc_out.gyro_value[2] = param.gyro_data.gyro[2];
  calc_out.acce_valid = param.acce_valid;
  calc_out.acce_time_stamp = param.acce_data.timestamp;
  calc_out.acce_value[0] = param.acce_data.acceleration[0];
  calc_out.acce_value[1] = param.acce_data.acceleration[1];
  calc_out.acce_value[2] = param.acce_data.acceleration[2];

  // in-sensor zoom
  int32_t cur_sensor_mode = input_out.sensor_mode;
  int32_t is_insensorZoom_flag = 0;
  // check if switch mode
  if (m_pre_sensor_mode[idx] != cur_sensor_mode) {
    MY_LOGD("[%s] sensor mode: %d -> %d",
            __FUNCTION__, m_pre_sensor_mode[idx], cur_sensor_mode);
    // get win info data
    auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
    auto& SensorCropInfo =
      sensor_init_dynamic_info.by_sensor_mode_info[cur_sensor_mode].crop_info;
    auto& PreSensorCropInfo =
      sensor_init_dynamic_info
      .by_sensor_mode_info[m_pre_sensor_mode[idx]].crop_info;
    if (SensorCropInfo.w2_tg_size == PreSensorCropInfo.w2_tg_size &&
         SensorCropInfo.h2_tg_size == PreSensorCropInfo.h2_tg_size &&
         SensorCropInfo.x2_tg_offset == PreSensorCropInfo.x2_tg_offset &&
         SensorCropInfo.y2_tg_offset == PreSensorCropInfo.y2_tg_offset) {
      int32_t PreBinFactor =
        (PreSensorCropInfo.full_w / PreSensorCropInfo.w0_size);
      int32_t CurBinFactor =
        (SensorCropInfo.full_w / SensorCropInfo.w0_size);
      MY_LOGD("[%s] bin factor: %d -> %d",
              __FUNCTION__, PreBinFactor, CurBinFactor);
      if (PreBinFactor != CurBinFactor && CurBinFactor == 1) {
        is_insensorZoom_flag = 1;
      } else {
        is_insensorZoom_flag = 0;
      }
    }
    // record sensor mode
    m_pre_sensor_mode[idx] = cur_sensor_mode;
  }

  // ot info
  MY_LOGD_IF(debugProp && param.ot_info.is_valid,
             "[%s:%d] idx(%d) ot_info: valid=%d frmN=%d"
             "(LTRB)=%d %d %d %d trust=%.3f",
             __FUNCTION__, __LINE__, idx,
             param.ot_info.is_valid,
             param.ot_info.data.i4FrameNum,
             param.ot_info.data.i4TrackingSmoothBox[0],
             param.ot_info.data.i4TrackingSmoothBox[1],
             param.ot_info.data.i4TrackingSmoothBox[2],
             param.ot_info.data.i4TrackingSmoothBox[3],
             param.ot_info.data.fTrustValue);

  // eis info
  MY_LOGD_IF(debugProp,
             "[%s:%d] idx(%d) EIS offset(%d, %d), EIS leftTop(%d, %d)",
             __FUNCTION__, __LINE__, idx,
             param.eis_crop.offsetX,
             param.eis_crop.offsetY,
             param.eis_crop.leftTopX,
             param.eis_crop.leftTopY);

  // md info
  const struct pd_mdot_result* p_mdot = NULL;
  int mdot_is_valid = 1;

  uint64_t id = 0;
  af_assist_output_ctrl::Value afassist_out = {};
  auto ret = mgr_param._3a_output->afasst.ReadLast(id, afassist_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] idx(%d) Fail to get AfAssist last data!",
        __FUNCTION__, __LINE__, idx);
    return 0;
  } else {
    const af_assist_output_info* p_afassist_data =
        reinterpret_cast<const af_assist_output_info*>(
            afassist_out.sp_vec->data());

    p_mdot = &(p_afassist_data->mdot_result);
    if (p_mdot->subject.x0 == 0 || p_mdot->active.x0 == 0 ||
        p_mdot->subject.x0 == p_mdot->active.x0 ) {
      mdot_is_valid = 0;
      MY_LOGD_IF(debugProp, "[%s:%d] (sb.x0, act.x0) = (%d, %d)"
        " mdot data is abnormal, reset mdot to invalid",
        __FUNCTION__, __LINE__, p_mdot->subject.x0, p_mdot->active.x0);
    }
  }
  MY_LOGD_IF(debugProp && mdot_is_valid,
             "[%s:%d] idx(%d) md_info: valid=%d "
             "(LTRB)=%d %d %d %d trust=%.3f "
             "map: (LTRB)=%d %d %d %d (WH)=%d %d ptr=%p size=%d "
             "target: dac=%d conf=%d ",
             __FUNCTION__, __LINE__, idx,
             mdot_is_valid, p_mdot->subject.x0,
             p_mdot->subject.y0, p_mdot->subject.x1, p_mdot->subject.y1,
             0.001 * p_mdot->sbj_area_conf, p_mdot->active.x0,
             p_mdot->active.y0, p_mdot->active.x1, p_mdot->active.y1,
             p_mdot->map_width, p_mdot->map_height,
             reinterpret_cast<const void*>(p_mdot->map),
             static_cast<int>(sizeof(p_mdot->map)), p_mdot->sbj_lens_pos,
             p_mdot->sbj_lens_pos_conf);

  // select and fill subject data
  calc_out.sbj_is_valid = param.ot_info.is_valid || mdot_is_valid;
  if (param.ot_info.is_valid) {
    // OT case
    calc_out.sbj_info.left = param.ot_info.data.i4TrackingSmoothBox[0];
    calc_out.sbj_info.top = param.ot_info.data.i4TrackingSmoothBox[1];
    calc_out.sbj_info.right = param.ot_info.data.i4TrackingSmoothBox[2];
    calc_out.sbj_info.bottom = param.ot_info.data.i4TrackingSmoothBox[3];
    calc_out.sbj_info.confidence = param.ot_info.data.fTrustValue;
    calc_out.sbj_info.detected =
        (param.ot_info.data.fTrustValue > 0) ? (true) : (false);

    calc_out.sbj_info.src_module = AF_SUBJECT_SRC_OT_MTK;
    switch (param.ot_info.data.i4ObjType) {
      case (OT_INFO_IF::OBJ_PERSON):
        calc_out.sbj_info.ob_type = AF_OB_TYPE_PORTRAIT;
        break;
      case (OT_INFO_IF::OBJ_DOG):
      case (OT_INFO_IF::OBJ_CAT):
        calc_out.sbj_info.ob_type = AF_OB_TYPE_PET;
        break;
      default:
        calc_out.sbj_info.ob_type = AF_OB_TYPE_DEFAULT;
        break;
    }
    calc_out.sbj_info.ob_extend = AF_OB_EXT_DEFAULT;
    calc_out.sbj_info.ob_speed = AF_OB_SPEED_DEFAULT;
    calc_out.sbj_info.ob_distance = AF_OB_DIST_DEFAULT;
  } else if (mdot_is_valid) {
    // MD case
    calc_out.sbj_info.left = p_mdot->subject.x0;
    calc_out.sbj_info.top = p_mdot->subject.y0;
    calc_out.sbj_info.right = p_mdot->subject.x1;
    calc_out.sbj_info.bottom = p_mdot->subject.y1;
    calc_out.sbj_info.confidence = 0.001 * p_mdot->sbj_area_conf;  // org:0~1000
    calc_out.sbj_info.detected = p_mdot->sbj_en;

    calc_out.sbj_info.src_module = AF_SUBJECT_SRC_FG_MDPD;

    calc_out.sbj_info.dp_position = p_mdot->sbj_lens_pos;
    calc_out.sbj_info.dp_confidence = p_mdot->sbj_lens_pos_conf;

    if (sizeof(calc_out.sbj_info.dp_mapinfo) == sizeof(p_mdot->map)) {
      memcpy(calc_out.sbj_info.dp_mapinfo, p_mdot->map, sizeof(p_mdot->map));
    }
    calc_out.sbj_info.dp_mapsize = sizeof(p_mdot->map);
    calc_out.sbj_info.dp_map_w = p_mdot->map_width;
    calc_out.sbj_info.dp_map_h = p_mdot->map_height;
    calc_out.sbj_info.dp_map_left = p_mdot->active.x0;
    calc_out.sbj_info.dp_map_top = p_mdot->active.y0;
    calc_out.sbj_info.dp_map_right = p_mdot->active.x1;
    calc_out.sbj_info.dp_map_bottom = p_mdot->active.y1;
  }

  // fd info
  const MtkCameraFaceMetadata& face_t = param.faces;
  if (!param.is_fd_enable) {
    calc_out.fd_is_valid = 0;
    calc_out.fd_number_of_faces = 0;
  } else {
    calc_out.fd_is_valid = param.is_fd_ready;
    calc_out.fd_number_of_faces = face_t.number_of_faces;
    calc_out.fd_rect.x = face_t.faces_origin[0].rect[0];
    calc_out.fd_rect.y = face_t.faces_origin[0].rect[1];
    calc_out.fd_rect.width = face_t.faces_origin[0].rect[2] -
      face_t.faces_origin[0].rect[0];
    calc_out.fd_rect.height = face_t.faces_origin[0].rect[3] -
      face_t.faces_origin[0].rect[1];
    calc_out.fd_id = face_t.faces[0].id;
    calc_out.fd_type = face_t.faces_type[0];
    calc_out.fd_motion[0] = face_t.motion[0][0];
    calc_out.fd_motion[1] = face_t.motion[0][1];
    calc_out.fd_fld_leye[0] = face_t.leyex0[0];
    calc_out.fd_fld_leye[1] = face_t.leyey0[0];
    calc_out.fd_fld_leye[2] = face_t.leyex1[0];
    calc_out.fd_fld_leye[3] = face_t.leyey1[0];
    calc_out.fd_fld_reye[0] = face_t.reyex0[0];
    calc_out.fd_fld_reye[1] = face_t.reyey0[0];
    calc_out.fd_fld_reye[2] = face_t.reyex1[0];
    calc_out.fd_fld_reye[3] = face_t.reyey1[0];
    calc_out.fd_fld_mouth[0] = face_t.mouthx0[0];
    calc_out.fd_fld_mouth[1] = face_t.mouthy0[0];
    calc_out.fd_fld_mouth[2] = face_t.mouthx1[0];
    calc_out.fd_fld_mouth[3] = face_t.mouthy1[0];
    calc_out.fd_fld_nose[0] = face_t.nosex[0];
    calc_out.fd_fld_nose[1] = face_t.nosey[0];
    calc_out.fd_fld_cv = face_t.fa_cv[0];
    calc_out.fd_fld_rop = face_t.fld_rop[0];
    calc_out.fd_fld_rip = face_t.fld_rip[0];
    calc_out.fd_visible_percent = face_t.visible_percent[0];
    MY_LOGD_IF(debugProp,
         "[%s] idx(%d) FD [X]%d [Y]%d [W]%d [H]%d "
         "eyeLR [%d,%d,%d,%d] [%d,%d,%d,%d] "
         "mouth [%d %d %d %d] cv %d, rop %d, rip %d percent %d",
         __FUNCTION__, idx, calc_out.fd_rect.x, calc_out.fd_rect.y,
         calc_out.fd_rect.width, calc_out.fd_rect.height,
         calc_out.fd_fld_leye[0], calc_out.fd_fld_leye[1],
         calc_out.fd_fld_leye[2], calc_out.fd_fld_leye[3],
         calc_out.fd_fld_reye[0], calc_out.fd_fld_reye[1],
         calc_out.fd_fld_reye[2], calc_out.fd_fld_reye[3],
         calc_out.fd_fld_mouth[0], calc_out.fd_fld_mouth[1],
         calc_out.fd_fld_mouth[2], calc_out.fd_fld_mouth[3],
         calc_out.fd_fld_cv, calc_out.fd_fld_rop, calc_out.fd_fld_rip,
         calc_out.fd_visible_percent);
  }
  // TMPTMP: debug only
  if (debugProp) {
    auto propTestFD = NSCam::Utils::Properties::property_get_int32(
        "vendor.mgr3a.propTestFD", 0);
    if (2 == propTestFD) {
      calc_out.fd_is_valid = 0;
    }
    if (1 == propTestFD) {
      calc_out.fd_is_valid = 1;
      calc_out.fd_number_of_faces = 2;
      calc_out.fd_rect.x = 200;
      calc_out.fd_rect.y = 200;
      calc_out.fd_rect.width = 400;
      calc_out.fd_rect.height = 400;
      calc_out.fd_id = 0;
      calc_out.fd_type = 0;
      calc_out.fd_motion[0] = 0;
      calc_out.fd_motion[1] = 0;
      calc_out.fd_fld_leye[0] = 220;
      calc_out.fd_fld_leye[1] = 250;
      calc_out.fd_fld_leye[2] = 320;
      calc_out.fd_fld_leye[3] = 250;
      calc_out.fd_fld_reye[0] = 480;
      calc_out.fd_fld_reye[1] = 250;
      calc_out.fd_fld_reye[2] = 580;
      calc_out.fd_fld_reye[3] = 250;
      calc_out.fd_fld_mouth[0] = 300;
      calc_out.fd_fld_mouth[1] = 500;
      calc_out.fd_fld_mouth[0] = 500;
      calc_out.fd_fld_mouth[1] = 500;
      calc_out.fd_fld_nose[0] = 400;
      calc_out.fd_fld_nose[1] = 400;
      calc_out.fd_fld_cv = 87;
      calc_out.fd_fld_rop = 7;
      calc_out.fd_fld_rip = 9;
    }
  }
  // TMPTMP: debug only

  // print key data before SetParam
  MY_LOGD_IF(debugProp,
             "[%s:%d] idx(%d), "
             "gyro(%d, %.3f,%.3f,%.3f) acce(%d, %.3f,%.3f,%.3f), "
             "faceinfo enable(%d) valid(%d) num(%d), otinfo valid(%d), "
             "focus_distance %.3f, insensorzoom (%d)",
             __FUNCTION__, __LINE__, idx, calc_out.gyro_valid,
             calc_out.gyro_value[0], calc_out.gyro_value[1],
             calc_out.gyro_value[2], calc_out.acce_valid,
             calc_out.acce_value[0], calc_out.acce_value[1],
             calc_out.acce_value[2], param.is_fd_enable, param.is_fd_ready,
             face_t.number_of_faces, param.ot_info.is_valid,
             calc_out.cmd_focus_distance, is_insensorZoom_flag);


  AAA_TRACE_D("AfMgr_SetParam");
  af_Unit units[] = {
      {0, &input_out, sizeof(input_out)},
  };
  af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_SetParam, &group, sizeof(group),
                                      NULL, 0);
  AAA_TRACE_END_D;

#if 0  // for customer set param
  // custom param for custom flow
  Cust_AF_Flow_Input_Param_T paramForCustAF;
  memset(&paramForCustAF, 0, sizeof(Cust_AF_Flow_Input_Param_T));
  // prepare custom param
  {
    paramForCustAF.test_input = 666;
  }
  if (prop == 1) {
      AAA_TRACE_D("AfMgr_SetCustomParam");
      IAfMgr::GetInstance(idx).SetCustomParam(&paramForCustAF);
      AAA_TRACE_END_D;
  }
#endif

  return 0;
}

int32_t AfMgrAdapt::Calculate(const mtk_af_request& request,
                              const MgrAFParam& mgr_param,
                              AfInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& calc_out = info_out->af_calc;
  auto prop = 1;
  if (debugProp) {
    prop = NSCam::Utils::Properties::property_get_int32(
    "vendor.mgr3a.calc.af", 1);
  }
  auto skip_af = 0;

  if (mock_mode || flash_calib_en) {
    auto afmode = calc_out.cmd_af_mode;
    auto precapture = calc_out.cmd_precapture;
    auto autofocus = calc_out.cmd_autofocus;
    int NewState = 0;
    int CurState = status;
    switch (afmode) {
      case MTK_CONTROL_AF_MODE_OFF:
        // precapture
        if (precapture == AfCommand_Cancel || precapture == AfCommand_Start) {
          NewState = CurState;
        } else {
          NewState = MTK_CONTROL_AF_STATE_INACTIVE;
        }

        // auto focus
        if (autofocus == AfCommand_Cancel) {
          NewState = MTK_CONTROL_AF_STATE_INACTIVE;
        } else if (autofocus == AfCommand_Start) {
          NewState = CurState;
        }

        break;
      case MTK_CONTROL_AF_MODE_AUTO:
      case MTK_CONTROL_AF_MODE_MACRO:
        CurState = MTK_CONTROL_AF_STATE_FOCUSED_LOCKED;
        // precapture
        if (precapture == AfCommand_Cancel) {
          if (CurState == MTK_CONTROL_AF_STATE_ACTIVE_SCAN)
            NewState = MTK_CONTROL_AF_STATE_FOCUSED_LOCKED;
          else
            NewState = CurState;
        } else if (precapture == AfCommand_Start) {
          NewState = CurState;
        } else {
          NewState = CurState;
        }

        // auto focus
        if (autofocus == AfCommand_Cancel) {
          if (CurState == MTK_CONTROL_AF_STATE_ACTIVE_SCAN)
            NewState = MTK_CONTROL_AF_STATE_INACTIVE;
          else if (CurState == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED)
            NewState = MTK_CONTROL_AF_STATE_INACTIVE;
          else if (CurState == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED)
            NewState = MTK_CONTROL_AF_STATE_INACTIVE;
          else
            NewState = CurState; /*Should be at E_AF_INACTIVE*/
        } else if (autofocus == AfCommand_Start) {
          if (CurState == MTK_CONTROL_AF_STATE_INACTIVE)
            NewState = MTK_CONTROL_AF_STATE_ACTIVE_SCAN;
          else if (CurState == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED)
            NewState = MTK_CONTROL_AF_STATE_ACTIVE_SCAN;
          else if (CurState == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED)
            NewState = MTK_CONTROL_AF_STATE_ACTIVE_SCAN;
          else
            NewState = CurState; /*Should be at E_AF_ACTIVE_SCAN*/
        } else {
          NewState = CurState;
        }

        break;
      case MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO:
      case MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE:
        CurState = MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED;
        // precapture
        if (precapture == AfCommand_Cancel) {
          if (CurState == MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
            NewState = MTK_CONTROL_AF_STATE_INACTIVE;
          } else {
            NewState = CurState;
          }
        } else if (precapture == AfCommand_Start) {
          NewState = CurState;
        } else {
          NewState = CurState;
        }

        // autofocus
        if (autofocus == AfCommand_Cancel) {
          if (CurState == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED) {
            NewState = MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED;
          } else if (CurState == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED) {
            NewState = MTK_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
          } else if (CurState == MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
            NewState = MTK_CONTROL_AF_STATE_INACTIVE;
          } else {
            NewState = CurState;
          }

        } else if (autofocus == AfCommand_Start) {
          if (CurState == MTK_CONTROL_AF_STATE_INACTIVE) {
            NewState = MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
          } else if (CurState == MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
            if (afmode == MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE) {
              NewState = CurState;
            } else {
              NewState = MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
            }
          } else if (CurState == MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED) {
            NewState = MTK_CONTROL_AF_STATE_FOCUSED_LOCKED;
          } else if (CurState == MTK_CONTROL_AF_STATE_PASSIVE_UNFOCUSED) {
            NewState = MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
          } else if (CurState == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED) {
            NewState = MTK_CONTROL_AF_STATE_FOCUSED_LOCKED;
          } else if (CurState == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED) {
            NewState = MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
          } else {
            NewState = CurState; /*Should not be happened*/
          }
        } else {
          NewState = CurState;
        }

        break;

      case MTK_CONTROL_AF_MODE_EDOF:
      default:
        // precapture
        if (precapture == AfCommand_Cancel || precapture == AfCommand_Start)
          NewState = CurState;
        else
          NewState = MTK_CONTROL_AF_STATE_INACTIVE;

        // autofocus
        if (autofocus == AfCommand_Cancel)
          NewState = MTK_CONTROL_AF_STATE_INACTIVE;
        else if (autofocus == AfCommand_Start)
          NewState = CurState;
        else
          NewState = MTK_CONTROL_AF_STATE_INACTIVE;

        break;
    }

    status = NewState;
    preScenario[idx] = request.scenario;

    MY_LOGD("[%s:%d] idx(%d) stage1: scenario(%d), status(%d)",
        __FUNCTION__, __LINE__, idx, request.scenario, status);
    switch (NewState) {
      case MTK_CONTROL_AF_STATE_PASSIVE_SCAN:
      case MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED:
      case MTK_CONTROL_AF_STATE_PASSIVE_UNFOCUSED:
        NewState = MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED;
        break;
      case MTK_CONTROL_AF_STATE_ACTIVE_SCAN:
      case MTK_CONTROL_AF_STATE_FOCUSED_LOCKED:
      case MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED:
        NewState = MTK_CONTROL_AF_STATE_FOCUSED_LOCKED;
        break;
      case MTK_CONTROL_AF_STATE_INACTIVE:
      default:
        break;
    }
    status = NewState;
    MY_LOGD("[%s:%d] idx(%d) stage2: scenario(%d), status(%d)",
        __FUNCTION__, __LINE__, idx, request.scenario, status);

    MY_LOGD(
        "[%s] idx(%d) "
        "cmd_autofocus(%d) cmd_precap(%d) cmd_trigger(%d) scenario(%d), "
        "vcm info %d %ld, rNum(%d) sNum(%d) cNum(%d), "
        "afo_buf 0x%x, "
        "calc_out.afo %x %d %d",
        __FUNCTION__, idx, calc_out.cmd_autofocus, calc_out.cmd_precapture,
        calc_out.cmd_trigger_af, request.scenario,
        request.focus_info.focus_position,
        request.focus_info.previous_moving_timestamp, calc_out.cmd_request_num,
        calc_out.afo_statistic_num, calc_out.afo_config_num,
        request.afo_buf.buf, calc_out.afo_addr, calc_out.afo_blk_xnum,
        calc_out.afo_blk_ynum);
    return 0;
  }

  // set trigger_af when Mtk3AScenario change to kAFTrigger
  if ((mtk::hal3a::Mtk3AScenario::kAFTrigger == request.scenario) &&
      (mtk::hal3a::Mtk3AScenario::kAFTrigger != preScenario[idx]) &&
      (MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO == calc_out.cmd_af_mode ||
       MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE == calc_out.cmd_af_mode)) {
    calc_out.cmd_trigger_af = 1;
  } else {
    calc_out.cmd_trigger_af = 0;
  }
  preScenario[idx] = request.scenario;

  // afo and lens info
  calc_out.afo_config_latency = 3;  // temp, no used
  // == calc_out.cmd_request_num - P1LatencyN ; current P1LatenctN==5
  calc_out.afo_config_num = request.buf_info.request_id;
  calc_out.afo_statistic_num = request.buf_info.request_id;  // afo_config_num
  calc_out.afo_sof_timestamp = request.buf_info.sof_timestamp;

  calc_out.vcm_current_pos = request.focus_info.focus_position;
  calc_out.vcm_move_timestamp = request.focus_info.moving_timestamp;

  calc_out.ozm_focus_cur_pos = request.ozoom_info.focus_position;
  calc_out.ozm_focus_status = request.ozoom_info.focus_status;
  calc_out.ozm_focus_mac_pos = request.ozoom_info.focus_near_stop;
  calc_out.ozm_focus_inf_pos = request.ozoom_info.focus_far_stop;
  calc_out.ozm_zoom_cur_pos = request.ozoom_info.zoom_position;
  calc_out.ozm_zoom_status = request.ozoom_info.zoom_status;
  calc_out.ozm_move_timestamp = request.ozoom_info.moving_timestamp;

  MY_LOGD_IF(debugProp, "[%s:%d] idx(%d) af_timing sof=%ld, lens=%ld\n",
    __FUNCTION__, __LINE__, idx, request.buf_info.sof_timestamp,
             (info_out->af_config.vcm_is_support_af)
                 ? (request.focus_info.moving_timestamp)
                 : (request.ozoom_info.moving_timestamp));

#if 0
  calc_out.gmv_x = v4l2TestGetInstance(dev).gmv_x;
  calc_out.gmv_y = v4l2TestGetInstance(dev).gmv_y;
  calc_out.gmv_conf_x = v4l2TestGetInstance(dev).gmv_conf_x;
  calc_out.gmv_conf_y = v4l2TestGetInstance(dev).gmv_conf_y;
  calc_out.gmv_max = v4l2TestGetInstance(dev).gmv_max;
#endif

  // sensor info
  calc_out.sys_sensor_temperature =
      request.sensor_perframe_dynamic_info.temperature_value;

  // flash info
  calc_out.cmd_flash_af = 0;
  if (request.flash_type == mtk::hal3a::MtkFlashType::kPreFlash) {
    calc_out.cmd_flash_af = 1;
  }
  calc_out.sys_is_flash_frame = 0;
  if ((request.flash_status == mtk::hal3a::MtkFlashStatus::kChangeToOn) ||
      (request.flash_status == mtk::hal3a::MtkFlashStatus::kStillOn)) {
    calc_out.sys_is_flash_frame = 1;
  }

  // ae info from aeout
  uint64_t id = request.buf_info.request_id;
  ae_output_ctrl::Value ae_out = {};
  auto ret = mgr_param._3a_output->ae.Read(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get requestId:%lx AE data!", __FUNCTION__,
        __LINE__, id);
    return 0;
  }
  auto& ispaeinfo = calc_out.ispAeInfo;
  // calc_out.ae_out_vec = reinterpret_cast<const void*>(ae_out.sp_vec->data());
  const ae_output_info* aeInfo =
      reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());

  // stt num
  ispaeinfo.FrameNum = request.buf_info.request_id;
  // ae_exp_table
  ispaeinfo.afeGain = aeInfo->ae_exp_table.table[AE_EXP_MODE_NE_T].afe_gain;
  ispaeinfo.ispGain = aeInfo->ae_exp_table.table[AE_EXP_MODE_NE_T].isp_gain;
  ispaeinfo.exposuretime =
      aeInfo->ae_exp_table.table[AE_EXP_MODE_NE_T].exposure_ns / 1000;
  ispaeinfo.realISOValue = aeInfo->ae_exp_table.table[AE_EXP_MODE_NE_T].iso;
  // ae_update_info
  ispaeinfo.isAEStable = aeInfo->ae_update_info.bAEStable;
  ispaeinfo.isAiShutConstrained =
    aeInfo->ae_output_isp_info.bAiShutIsConstrained;
  ispaeinfo.isAEScenarioChange = aeInfo->ae_update_info.bAEScenarioChange;
  ispaeinfo.isLVChangeTooMuch = aeInfo->ae_update_info.bLVChangeTooMuch;
  ispaeinfo.isAENeedConverge = aeInfo->ae_update_info.i4IsAENeedConverge;
  // new data, for unit 1000-based EV
  ispaeinfo.aeEvTargetDiff = aeInfo->ae_update_info.i4AETargetEVDiff_x1000;
  ispaeinfo.aeEvCurrValue = aeInfo->ae_update_info.i4AECurrentEV_x1000;
  // ae_output_isp_info
  ispaeinfo.lightValue_x10 = aeInfo->ae_output_isp_info.i4LightValue_x10;
  ispaeinfo.i4AEState = aeInfo->ae_update_info.i4AEState;
  // TOBEUPDATE ; no used
  ispaeinfo.aeCWValue = aeInfo->ae_output_isp_info.u4CWValue;
#define TMP_AE_BLOCK_NO (5)
  for (uint32_t i = 0; i < TMP_AE_BLOCK_NO * TMP_AE_BLOCK_NO; i++)
    ispaeinfo.aeBlockV[i] =
        aeInfo->ae_update_info
            .pu4AEBlock[i / TMP_AE_BLOCK_NO][i % TMP_AE_BLOCK_NO];
  // afassist info from afassistout
  struct af_assist_output_result* result_data = nullptr;
  af_assist_Unit units[] = {
      {0, &(result_data), sizeof(result_data)},
  };
  af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAfAssistMgr::GetInstance(idx)
      .Process(AFASSIST_GET_RESULT_TO_AF, &group, sizeof(group));
  calc_out.afassist_out_vec =
      reinterpret_cast<void*>(result_data);

  // ai3a info from ai3aout
  id = 0;
  ai3a_output_ctrl::Value ai3a_out = {};
  ret = mgr_param._3a_output->ai3a.ReadLast(id, ai3a_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] idx(%d) Fail to get Ai3a last data!",
        __FUNCTION__, __LINE__, idx);
    return 0;
  } else {
    const ai3a_output_info* p_ai3a_data =
        reinterpret_cast<const ai3a_output_info*>(ai3a_out.sp_vec->data());

    calc_out.awb_buf_addr = NULL;
    if ((NULL != p_ai3a_data) && (p_ai3a_data->sa_output.sa_enable)) {
      if (NULL != p_ai3a_data->sa_output.sa_buf) {
        calc_out.awb_sensor_dev = dev;
        calc_out.awb_magicnum_sa = p_ai3a_data->sa_output.sa_req_id;
        calc_out.awb_orientation = p_ai3a_data->sa_output.orientation;
        calc_out.awb_buf_size = p_ai3a_data->sa_output.sa_bufsize;
        calc_out.awb_buf_addr = p_ai3a_data->sa_output.sa_buf;
      }
      MY_LOGD_IF(debugProp, "[%s:%d] idx(%d) ai3a_info = %p, %d %d %d\n",
        __FUNCTION__, __LINE__, idx, p_ai3a_data->sa_output.sa_buf,
        calc_out.awb_buf_size, calc_out.awb_magicnum_sa,
        calc_out.awb_orientation);
    }
  }

  // AI Seg
  if (af_aiseg_en == 1) {
      const aiseg_output_t& aiseg = mgr_param.aiseg.aiseg_output;
      auto map_ptr = reinterpret_cast<const aiseg_map_t*>(aiseg.map_ptr.get());
      if (aiseg.is_enabled == 0 || NULL == map_ptr) {
          MY_LOGD_IF(debugProp, "[%s:%d] idx(%d) not enable af_aiseg =%d\n",
        __FUNCTION__, __LINE__, idx, aiseg.is_enabled);
          calc_out.aiseg_enable_status = 0;
          calc_out.aiseg_request_id = 0;
          calc_out.aiseg_semantic_addr = nullptr;
          calc_out.aiseg_person_addr = nullptr;
      } else {
          calc_out.aiseg_enable_status = aiseg.is_enabled;
          calc_out.aiseg_request_id = static_cast<int32_t>(aiseg.request_id);
          calc_out.aiseg_buffer_width = aiseg.map_width;
          calc_out.aiseg_buffer_height = aiseg.map_height;
          calc_out.aiseg_buffer_size = aiseg.map_size;
          calc_out.aiseg_semantic_class = aiseg.semantic_class_ver;
          calc_out.aiseg_person_class = aiseg.person_class_ver;

          calc_out.aiseg_coordinate_x = aiseg.ai3ao_crop.x;
          calc_out.aiseg_coordinate_y = aiseg.ai3ao_crop.y;
          calc_out.aiseg_coordinate_width = aiseg.ai3ao_crop.width;
          calc_out.aiseg_coordinate_height = aiseg.ai3ao_crop.height;

          calc_out.aiseg_semantic_addr =
            reinterpret_cast<const void*>(map_ptr->semantic_map);
          calc_out.aiseg_person_addr =
            reinterpret_cast<const void*>(map_ptr->person_map);

          for (int i = 0; i < AFMGR_AISEG_MAX_DETECT_NUM; ++i) {
            calc_out.aiseg_person_det[i].left =
                aiseg.det_info.det_area[i].left;
            calc_out.aiseg_person_det[i].right =
                aiseg.det_info.det_area[i].right;
            calc_out.aiseg_person_det[i].top =
                aiseg.det_info.det_area[i].top;
            calc_out.aiseg_person_det[i].bottom =
                aiseg.det_info.det_area[i].bottom;
            calc_out.aiseg_person_det[i].score =
                aiseg.det_info.det_area[i].score;
            calc_out.aiseg_person_det[i].type =
                aiseg.det_info.det_area[i].type;
          }

          calc_out.aiseg_person_detect_count = aiseg.det_info.detect_count;
          calc_out.aiseg_class_ver = aiseg.det_info.class_ver;
          MY_LOGD_IF(debugProp, "[%s:%d] idx(%d) af_aiseg =%d %ld"
            " [%d %d %d %d],det %d %d, sem %p %p, per %p %p\n",
            __FUNCTION__, __LINE__, idx,
            aiseg.is_enabled,
            aiseg.request_id,
            aiseg.semantic_class_ver,
            aiseg.person_class_ver,
            aiseg.map_width,
            aiseg.map_height,
            aiseg.det_info.detect_count,
            aiseg.det_info.class_ver,
            reinterpret_cast<const void*>(calc_out.aiseg_semantic_addr),
            reinterpret_cast<const void*>(map_ptr->semantic_map),
            reinterpret_cast<const void*>(calc_out.aiseg_person_addr),
            reinterpret_cast<const void*>(map_ptr->person_map));
      }
  } else {
          calc_out.aiseg_enable_status = 0;
          calc_out.aiseg_request_id = 0;
          calc_out.aiseg_buffer_width = 0;
          calc_out.aiseg_buffer_height = 0;
          calc_out.aiseg_buffer_size = 0;
          calc_out.aiseg_semantic_class = 0;
          calc_out.aiseg_person_class = 0;

          calc_out.aiseg_coordinate_x = 0;
          calc_out.aiseg_coordinate_y = 0;
          calc_out.aiseg_coordinate_width = 0;
          calc_out.aiseg_coordinate_height = 0;

          calc_out.aiseg_semantic_addr = nullptr;
          calc_out.aiseg_person_addr = nullptr;

          memset(calc_out.aiseg_person_det, 0,
            sizeof(afmgr_aisegDetArea)*AFMGR_AISEG_MAX_DETECT_NUM);
          calc_out.aiseg_person_detect_count = 0;
          calc_out.aiseg_class_ver = 0;
  }
  // afo data
  if (request.afo_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] idx(%d) afo buf is null !",
        __FUNCTION__, __LINE__, idx);
    return 0;
  }
  if (!request.afo_buf.buf->af_stats_enabled) {
    MY_LOGD("[%s:%d] idx(%d) afo is not enabled !",
        __FUNCTION__, __LINE__, idx);
    return 0;
  }
  auto& afo_buf = request.afo_buf.buf->af_stats.afo_buf;
  auto& af_stats = request.afo_buf.buf->af_stats;
  // calc_out.afo_addr =
  //    reinterpret_cast<const void*>(request.afo_buf.buf + afo_buf.offset);
  calc_out.afo_addr = reinterpret_cast<const void*>(
      reinterpret_cast<const uint8_t*>(request.afo_buf.buf) +
      afo_buf.offset / sizeof(uint8_t));
  // calc_out.afo_blk_stride = af_stats.blk_num_x;
  calc_out.afo_blk_xnum = af_stats.blk_num_x;
  calc_out.afo_blk_ynum = af_stats.blk_num_y;
  calc_out.afo_qbin_enabled = request.afo_buf.buf->af_qbn_r6_enabled;

  if (calc_out.afo_blk_xnum <= 0 || calc_out.afo_blk_ynum <= 0 ||
      calc_out.afo_blk_xnum > MAX_AF_HW_WIN_X ||
      calc_out.afo_blk_ynum > MAX_AF_HW_WIN_Y) {
      skip_af = 1;
      MY_LOGE(
        "[%s] Fail!! afo_blknum idx(%d) "
        "cmd_autofocus(%d) cmd_precap(%d) cmd_trigger(%d) scenario(%d), "
        "vcm info %d %ld, rNum(%d) sNum(%d) cNum(%d), "
        "afo_buf 0x%x, "
        "calc_out.afo %x %d %d",
        __FUNCTION__, idx, calc_out.cmd_autofocus, calc_out.cmd_precapture,
        calc_out.cmd_trigger_af, request.scenario,
        request.focus_info.focus_position,
        request.focus_info.previous_moving_timestamp,
        calc_out.cmd_request_num, calc_out.afo_statistic_num,
        calc_out.afo_config_num, request.afo_buf.buf,
        calc_out.afo_addr, calc_out.afo_blk_xnum, calc_out.afo_blk_ynum);
  }
  //// TMP
  // log only
  if (debugProp) {
    auto propTest = NSCam::Utils::Properties::property_get_int32(
        "vendor.mgr3a.propTest", 0);
    if (propTest >= 1) {
      MY_LOGI("[%s:%d] afo_blknum %d %d, ", __FUNCTION__, __LINE__,
              af_stats.blk_num_x, af_stats.blk_num_y);
      const uint32_t* ptr =
          reinterpret_cast<const uint32_t*>(request.afo_buf.buf) +
          afo_buf.offset / sizeof(uint32_t);
      MY_LOGI("[%s:%d] start %p, ", __FUNCTION__, __LINE__,
              reinterpret_cast<const void*>(ptr));
      for (int i = 0; i < 8; i++) {
        MY_LOGI("[%d] 0x%x", i, *(ptr + i));
      }
      ptr += (af_stats.blk_num_x * af_stats.blk_num_y - 1) * 8;  // 8 int data
      MY_LOGI("[%s:%d] end %p, ", __FUNCTION__, __LINE__,
              reinterpret_cast<const void*>(ptr));
      for (int i = 0; i < 8; i++) {
        MY_LOGI("[%d] 0x%x", i, *(ptr + i));
      }
      ptr += 8;
      MY_LOGI("[%s:%d] next %p, ", __FUNCTION__, __LINE__,
              reinterpret_cast<const void*>(ptr));
      for (int i = 0; i < 8; i++) {
        MY_LOGI("[%d] 0x%x", i, *(ptr + i));
      }
    }
  }
  //// TMP

  // print key data before DoCalculate
  MY_LOGD_IF(
      debugProp,
      "[%s:%d] idx(%d), "
      "cmd_autofocus(%d) cmd_precap(%d) cmd_trigger(%d) scenario(%d), "
      "af_region_LTRB(%d %d %d %d), "
      "flash_trig(%d) flash_on(%d), "
      "vcm info %d %d, rNum(%d) sNum(%d) cNum(%d), "
      "afo_buf %p, offset 0x%x, size %d, qbinEn %d, "
      "calc_out.afo %p %d %d",
      __FUNCTION__, __LINE__, idx,
      calc_out.cmd_autofocus,
      calc_out.cmd_precapture, calc_out.cmd_trigger_af, request.scenario,
      calc_out.cmd_af_regions.areas[0].left,
      calc_out.cmd_af_regions.areas[0].top,
      calc_out.cmd_af_regions.areas[0].right,
      calc_out.cmd_af_regions.areas[0].bottom, calc_out.cmd_flash_af,
      calc_out.sys_is_flash_frame, request.focus_info.focus_position,
      request.focus_info.previous_moving_timestamp, calc_out.cmd_request_num,
      calc_out.afo_statistic_num, calc_out.afo_config_num,
      reinterpret_cast<const void*>(request.afo_buf.buf),
      request.afo_buf.buf->af_stats.afo_buf.offset,
      request.afo_buf.buf->af_stats.afo_buf.size, calc_out.afo_qbin_enabled,
      reinterpret_cast<const void*>(calc_out.afo_addr), calc_out.afo_blk_xnum,
      calc_out.afo_blk_ynum);

  if (NULL != request.oismv_result.ois_position_x &&
      NULL != request.oismv_result.ois_position_y) {
      MY_LOGD_IF(
          debugProp,
          "[%s:%d] idx(%d) ois_x(%f %f %f) ois_y(%f %f %f)",
          __FUNCTION__, __LINE__, idx,
          request.oismv_result.ois_position_x->at(0),
          request.oismv_result.ois_position_x->at(1),
          request.oismv_result.ois_position_x->at(2),
          request.oismv_result.ois_position_y->at(0),
          request.oismv_result.ois_position_y->at(1),
          request.oismv_result.ois_position_y->at(2));
  } else {
      MY_LOGD_IF(
          debugProp,
          "[%s:%d] idx(%d) no ois data",
          __FUNCTION__, __LINE__, idx);
  }

  if (prop == 1 && skip_af == 0) {
    AAA_TRACE_D("AfMgr_DoCalculation");
    af_Unit units[] = {
        {0, &calc_out, sizeof(calc_out)},
    };
    af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_DoCalculation, &group,
                                        sizeof(group), NULL, 0);
    AAA_TRACE_END_D;
  } else {
    if (request.scenario == mtk::hal3a::kAFNormal) {
      status = MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED;
    } else if (request.scenario == mtk::hal3a::kTouchAE) {
      status = MTK_CONTROL_AF_STATE_FOCUSED_LOCKED;
    } else if (request.scenario == mtk::hal3a::kAFTrigger) {
      status = MTK_CONTROL_AF_STATE_ACTIVE_SCAN;
    }
    MY_LOGD("[%s:%d] idx(%d) scenario(%d), status(%d)",
        __FUNCTION__, __LINE__, idx,
            request.scenario, status);
  }

  return 0;
}

int32_t AfMgrAdapt::GetInfo(const MgrAFParam& mgr_param,
                            const mtk_result_event& mgr_event,
                            af_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;
  uint32_t tg_height = mgr_param.af.af_input.tg_height;
  uint32_t tg_width = mgr_param.af.af_input.tg_width;

  auto prop = 1;
  if (debugProp) {
    prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.getinfo.af", 1);
  }

  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    af_output_ctrl::Key key_t = {};
    af_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    af_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

  if (mock_mode || flash_calib_en) {
    std::lock_guard<std::mutex> autoLock(m_GetResultLock);
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    af_Unit units[] = {
        {0, uniq_ptr.get(), sizeof(uniq_ptr)},
    };
    af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_GetResult, &group, sizeof(group),
                                        NULL, 0);

    auto af_info = reinterpret_cast<af_output_info*>(uniq_ptr->data());

    auto uniq_ptr2 = std::make_unique<std::vector<uint8_t>>();
    uniq_ptr2->resize(sizeof(af_output_info));
    auto af_final = reinterpret_cast<af_output_info*>(uniq_ptr2->data());

    memcpy(af_final, af_info, sizeof(af_output_info));

    af_final->af_state = status;

    out->Write(req_id, std::move(uniq_ptr));
    MY_LOGD(
        "[%s:%d] idx(%d)"
        "status(%d), lens_state(%d), is_focus(%d), is_focus_finish(%d), "
        "lens_focus_distance(%.6f), res_lens_focus_range_near(%.6f), "
        "lens_focus_range_far(%.6f), lens_position(%d)",
        __FUNCTION__, __LINE__, idx,
        af_final->af_state, af_final->res_lens_state,
        af_final->res_is_focused, af_final->res_is_focus_finish,
        af_final->res_lens_focus_distance, af_final->res_lens_focus_range_near,
        af_final->res_lens_focus_range_far, af_final->res_lens_position);

    return 0;
  }

  if (prop == 1) {
    AAA_TRACE_D("AfMgr_GetResult_Write");
    std::lock_guard<std::mutex> autoLock(m_GetResultLock);
    getinfo_request_num[idx] = req_id;
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    af_Unit units[] = {
        {0, uniq_ptr.get(), sizeof(uniq_ptr)},
    };
    af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_GetResult, &group, sizeof(group),
                                        NULL, 0);

    auto af_final = reinterpret_cast<af_output_info*>(uniq_ptr->data());
    MY_LOGD_IF(
        debugProp,
        "[%s] idx(%d) getsetting req_id(%lx) state %d"
        "roi(%d %d %d %d) blksz(%d %d) tg_wh(%d %d)",
        __FUNCTION__, idx, req_id, af_final->af_state,
        af_final->af_stat_config.roi.left,
        af_final->af_stat_config.roi.top,
        af_final->af_stat_config.roi.width,
        af_final->af_stat_config.roi.height,
        af_final->af_stat_config.blk_pixel_xnum,
        af_final->af_stat_config.blk_pixel_ynum,
        tg_width, tg_height);
    out->Write(req_id, std::move(uniq_ptr));
    // update af_thread seamless flag
    af_thread_seamless[idx] = 0;
    AAA_TRACE_END_D;
  } else {
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    uniq_ptr->resize(sizeof(af_output_info));
    auto af_out = reinterpret_cast<af_output_info*>(uniq_ptr->data());
    auto& af_stat_config = af_out->af_stat_config;

    af_stat_config.roi.left = 1000;   // need TG size for center setting
    af_stat_config.roi.top = 1000;    // need TG size for center setting
    af_stat_config.roi.width = 600;   // need TG size for center setting
    af_stat_config.roi.height = 600;  // need TG size for center setting
    af_stat_config.th_sat_g = 250;
    af_stat_config.th_h[0] = 1;
    af_stat_config.th_h[1] = 1;
    af_stat_config.th_h[2] = 1;
    af_stat_config.th_v = 0;

    af_out->af_state = status;
    out->Write(req_id, std::move(uniq_ptr));
    MY_LOGD("[%s:%d] idx(%d) status(%d)",
        __FUNCTION__, __LINE__, idx, af_out->af_state);
  }

  return 0;
}

int32_t AfMgrAdapt::Stop(const mtk_3a_stop& stop,
                         const MgrAFParam& mgr_param,
                         AfInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& stop_out = info_out->af_stop;

  {
    af_Unit units[] = {
        {0, &stop_out, sizeof(stop_out)},
    };
    af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_Stop, &group, sizeof(group),
                                        NULL, 0);
  }
  af_output_ctrl& output_ctrl = mgr_param._3a_output->af;
  output_ctrl.clearQueue();
  m_af_stat_buf[idx].clear();
  m_af_stat_buf[idx].shrink_to_fit();
  setparam_request_num[idx] = GETLATESTINFO_INIT;
  getinfo_request_num[idx] = GETLATESTINFO_INIT;
  af_thread_seamless[idx] = 0;
  af_timeout[idx] = 0;

  return 0;
}

int32_t AfMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                           const MgrAFParam& mgr_param,
                           AfInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& uninit_out = info_out->af_uninit;

  {
    af_Unit units[] = {
        {0, &uninit_out, sizeof(uninit_out)},
    };
    af_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfMgr::GetInstance(idx).SendAFCtrl(AFCtrl_Uninit, &group, sizeof(group),
                                        NULL, 0);
  }

  return 0;
}

int32_t AfMgrAdapt::NotifyDueAfTrigger(const uint8_t sensor_idx,
                                       const uint8_t af_mode,
                                       const uint8_t af_trigger,
                                       uint8_t& update_af_state) {
  // from input
  auto& idx = sensor_idx;  // where is sensor idx
  auto& afmode = af_mode;

  // from AF latest result
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  IAfMgr::GetInstance(idx).GetResult(uniq_ptr.get());
  auto af_out = reinterpret_cast<af_output_info*>(uniq_ptr->data());

  auto cur_afstate = af_out->af_state;
  auto new_afstate = cur_afstate;

  if (AfCommand_Cancel == af_trigger) {
    switch (afmode) {
      case MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO:
      case MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE:
        // continuous mode
        if (cur_afstate == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED) {
          new_afstate = MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED;
        } else if (cur_afstate == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED) {
          new_afstate = MTK_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
        } else if (cur_afstate == MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
          new_afstate = MTK_CONTROL_AF_STATE_INACTIVE;
        }
        break;
      case MTK_CONTROL_AF_MODE_AUTO:
      case MTK_CONTROL_AF_MODE_MACRO:
        // auto mode
        new_afstate = MTK_CONTROL_AF_STATE_INACTIVE;
        break;
      default:
        break;
    }
  }

  if (AfCommand_Start == af_trigger) {
    switch (afmode) {
      case MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO:
      case MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE:
        // continuous mode
        if (cur_afstate == MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED) {
          new_afstate = MTK_CONTROL_AF_STATE_FOCUSED_LOCKED;
        } else if (cur_afstate == MTK_CONTROL_AF_STATE_PASSIVE_UNFOCUSED) {
          new_afstate = MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
        } else if (cur_afstate == MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
          new_afstate = (afmode == MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO)
                            ? (MTK_CONTROL_AF_STATE_FOCUSED_LOCKED)
                            : (cur_afstate);
        }
        break;
      case MTK_CONTROL_AF_MODE_AUTO:
      case MTK_CONTROL_AF_MODE_MACRO:
        // auto mode
        new_afstate = MTK_CONTROL_AF_STATE_ACTIVE_SCAN;
        break;
      default:
        break;
    }
  }

  // backup aftrigger when due, to apply later
  lastDueAfTrigger[idx] = (eAFControl)af_trigger;

  // output af_state to 3AHal
  update_af_state = (uint8_t)new_afstate;

  MY_LOGD(
      "[%s:%d] idx(%d) "
      "afmode(%d) af_trigger(%d) cur_afstate(%d) update_afstate(%d)",
      __FUNCTION__, __LINE__, idx, af_mode, af_trigger, cur_afstate,
      update_af_state);

  return 0;
}

int32_t AfMgrAdapt::GetLatestInfo(const mtk_3a_param& param,
                                    const MgrAFParam& mgr_param,
                                    af_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = param.request_id;
  int32_t backup_enable = 0;
  uint32_t tg_height = mgr_param.af.af_input.tg_height;
  uint32_t tg_width = mgr_param.af.af_input.tg_width;
  if (param.fast_switch_param.is_seamless > 0) {
    tg_height = param.fast_switch_param.tg_size.h;
    tg_width = param.fast_switch_param.tg_size.w;
  }

  if (param.fast_switch_param.is_seamless > 0 ||
      param.af_notify_timeout > 0 ||
      param.inflight_capture > 0 ||
      param.pause_af > 0 ||
      param.af_trigger > 0 ||
      param.ae_precap_trigger > 0 ||
      param.is_notify_capture_done > 0) {
      backup_enable = 1;
  }

  MY_LOGD_IF(
      debugProp || backup_enable,
      "[%s] idx(%d), ena(%d), req_id(%lx, %lx), dummy(%d), af_mode(%d), "
      "af_trigger(%d), precap(%d), seamless(%d), timeout(%d), cap_int(%d), "
      "cap_done(%d)",
      __FUNCTION__, idx, backup_enable,
      param.request_id, setparam_request_num[idx],
      param.is_dummy_request, param.af_mode, param.af_trigger,
      param.ae_precap_trigger, param.fast_switch_param.is_seamless,
      param.af_notify_timeout, param.inflight_capture,
      param.is_notify_capture_done);

  std::lock_guard<std::mutex> autoLock(m_GetResultLock);

  if (req_id > setparam_request_num[idx]) {
    if (!param.is_dummy_request && backup_enable) {
      struct af_stat_buf stat_buf_info;
      stat_buf_info.cmd_request_num = param.request_id;
      stat_buf_info.is_seamless_flag = param.fast_switch_param.is_seamless;
      stat_buf_info.is_notify_timeout = param.af_notify_timeout;
      stat_buf_info.sys_is_capture_intent =
          (1 == param.inflight_capture) ? (1) : (0);
      stat_buf_info.cmd_af_mode = param.af_mode;
      stat_buf_info.cmd_pause_af = param.pause_af;
      stat_buf_info.cmd_autofocus = (eAFControl)param.af_trigger;
      stat_buf_info.cmd_precapture = (eAFControl)param.ae_precap_trigger;
      stat_buf_info.is_notify_capture_done = param.is_notify_capture_done;
      if (param.fast_switch_param.is_seamless > 0) {
          stat_buf_info.sensor_mode = param.fast_switch_param.sensor_mode;
          stat_buf_info.tg_width = param.fast_switch_param.tg_size.w;
          stat_buf_info.tg_height = param.fast_switch_param.tg_size.h;
      } else {
          stat_buf_info.sensor_mode = 0;
          stat_buf_info.tg_width = 0;
          stat_buf_info.tg_height = 0;
      }

      if (m_af_stat_buf[idx].empty()) {
          m_af_stat_buf[idx].push_back(stat_buf_info);
      } else {
        if (m_af_stat_buf[idx].back().cmd_request_num != req_id) {
            m_af_stat_buf[idx].push_back(stat_buf_info);
        } else {
            MY_LOGD("[%s] idx(%d) last reg 0x%lx == current 0x%lx "
                 " Did not save dup afevent settings",
                 __FUNCTION__, idx,
                 m_af_stat_buf[idx].back().cmd_request_num,
                 req_id);
        }
      }
    }
  }

  if (req_id > getinfo_request_num[idx]) {
    // GetInfo
    auto af_ptr = std::make_unique<std::vector<uint8_t>>();
    IAfMgr::GetInstance(idx).GetResult(af_ptr.get());
    auto af_info = reinterpret_cast<af_output_info*>(af_ptr->data());

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    uniq_ptr->resize(sizeof(af_output_info));
    auto af_final = reinterpret_cast<af_output_info*>(uniq_ptr->data());

    memcpy(af_final, af_info, sizeof(af_output_info));

    if (!param.is_dummy_request && (backup_enable ||
        (!m_af_stat_buf[idx].empty()))) {
      // state transfer
      auto cur_afstate = af_info->af_state;
      auto new_afstate = cur_afstate;
      auto aftrigger = (eAFControl)param.af_trigger;
      auto aeprep = (eAFControl)param.ae_precap_trigger;
      auto afmode = param.af_mode;
       // special-case: early getinfo before process af_event
      if ((req_id > getinfo_request_num[idx]) &&
          (!m_af_stat_buf[idx].empty())) {
        if (aftrigger == 0 && m_af_stat_buf[idx][0].cmd_autofocus != 0) {
            afmode = m_af_stat_buf[idx][0].cmd_af_mode;
            aftrigger = (eAFControl)m_af_stat_buf[idx][0].cmd_autofocus;
            aeprep = (eAFControl)m_af_stat_buf[idx][0].cmd_precapture;
            MY_LOGD("[%s:%d] idx(%d) req_id(0x%lx) special-case happen,"
                     "get key param from af_stat_buf,afmode(%d)"
                     "aftrigger(%d) aeprep(%d)",
             __FUNCTION__, __LINE__,
             idx,
             param.request_id,
             afmode,
             aftrigger,
             aeprep);
        }
      }


      if (AfCommand_Cancel == aftrigger) {
        switch (afmode) {
          case MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO:
          case MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE:
            // continuous mode
            if (cur_afstate == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED) {
              new_afstate = MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED;
            } else if (cur_afstate == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED) {
              new_afstate = MTK_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
            } else if (cur_afstate == MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
              new_afstate = MTK_CONTROL_AF_STATE_INACTIVE;
            }
            break;
          case MTK_CONTROL_AF_MODE_AUTO:
          case MTK_CONTROL_AF_MODE_MACRO:
            // auto mode
            new_afstate = MTK_CONTROL_AF_STATE_INACTIVE;
            break;
          default:
            break;
        }
      }

      if (AfCommand_Start == aftrigger) {
        switch (afmode) {
          case MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO:
          case MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE:
            // continuous mode
            if (cur_afstate == MTK_CONTROL_AF_STATE_PASSIVE_FOCUSED) {
              new_afstate = MTK_CONTROL_AF_STATE_FOCUSED_LOCKED;
            } else if (cur_afstate == MTK_CONTROL_AF_STATE_PASSIVE_UNFOCUSED) {
              new_afstate = MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
            } else if (cur_afstate == MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
              new_afstate = (afmode == MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO)
                                ? (MTK_CONTROL_AF_STATE_FOCUSED_LOCKED)
                                : (cur_afstate);
            }
            if (AfCommand_Start == aeprep &&
               afmode == MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE)
                new_afstate = MTK_CONTROL_AF_STATE_PASSIVE_SCAN;

            break;
          case MTK_CONTROL_AF_MODE_AUTO:
          case MTK_CONTROL_AF_MODE_MACRO:
            // auto mode
            new_afstate = MTK_CONTROL_AF_STATE_ACTIVE_SCAN;
            break;
          default:
            break;
        }
      }

      af_final->af_state = new_afstate;

      if (param.fast_switch_param.is_seamless > 0 ||
        af_thread_seamless[idx] == 1) {
        MY_LOGD("[%s] idx(%d) seamless tg(%d %d %d) req_id(0x%lx)"
            "roi(%d %d %d %d %d %d)->(100 100 16 16 1 1) seamless %d",
                 __FUNCTION__, idx,
                 param.fast_switch_param.sensor_mode,
                 param.fast_switch_param.tg_size.w,
                 param.fast_switch_param.tg_size.h,
                 param.request_id,
                 af_final->af_stat_config.roi.left,
                 af_final->af_stat_config.roi.top,
                 af_final->af_stat_config.roi.width,
                 af_final->af_stat_config.roi.height,
                 af_final->af_stat_config.blk_pixel_xnum,
                 af_final->af_stat_config.blk_pixel_ynum,
                 af_thread_seamless[idx]);

          af_final->af_stat_config.roi.left = 100;
          af_final->af_stat_config.roi.top = 100;
          af_final->af_stat_config.roi.width = 16;
          af_final->af_stat_config.roi.height = 16;
          af_final->af_stat_config.blk_pixel_xnum = 1;
          af_final->af_stat_config.blk_pixel_ynum = 1;

          // rgbw protection for seamless case
          af_final->af_stat_config_w.roi.left = 100;
          af_final->af_stat_config_w.roi.top = 100;
          af_final->af_stat_config_w.roi.width = 16;
          af_final->af_stat_config_w.roi.height = 16;
          af_final->af_stat_config_w.blk_pixel_xnum = 1;
          af_final->af_stat_config_w.blk_pixel_ynum = 1;
      }

      MY_LOGD("[%s] idx(%d) req_id(0x%lx) param(%d %d %d %d %d %d %d %d)"
              "status(%d->%d)",
             __FUNCTION__,
             idx,
             param.request_id,
             param.fast_switch_param.is_seamless,
             param.af_notify_timeout,
             param.inflight_capture,
             param.pause_af,
             param.af_mode,
             param.af_trigger,
             param.ae_precap_trigger,
             param.is_notify_capture_done,
             cur_afstate,
             af_final->af_state);
    }
    MY_LOGD_IF(
        debugProp,
        "[%s] idx(%d) getsetting req_id(%lx) state %d "
        "roi(%d %d %d %d) blksz(%d %d) tg_wh(%d %d)",
        __FUNCTION__, idx, req_id, af_final->af_state,
        af_final->af_stat_config.roi.left,
        af_final->af_stat_config.roi.top,
        af_final->af_stat_config.roi.width,
        af_final->af_stat_config.roi.height,
        af_final->af_stat_config.blk_pixel_xnum,
        af_final->af_stat_config.blk_pixel_ynum,
        tg_width, tg_height);

    out->Write(req_id, std::move(uniq_ptr));
  }

  return 0;
}
int32_t AfMgrAdapt::NotifyAFTimeout(const uint8_t sensor_idx) {
    std::lock_guard<std::mutex> autoLock(m_AFTimeout);
    af_timeout[sensor_idx] = 1;

    MY_LOGD("[%s:%d] idx %d, af_timeout: %d \n", __FUNCTION__, __LINE__,
        sensor_idx, af_timeout[sensor_idx]);
  return 0;
}
