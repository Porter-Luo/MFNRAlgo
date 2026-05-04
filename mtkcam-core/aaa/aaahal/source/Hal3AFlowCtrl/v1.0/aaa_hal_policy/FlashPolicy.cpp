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

#define LOG_TAG "FlashPolicy"

#include <aaa_hal_policy/FlashPolicy.h>
#include <common/include/3a_hal_log.h>
#include <mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h>
#include <Property.h>

using mtk::hal3a::kChangeToOff;
using mtk::hal3a::kChangeToOn;
using mtk::hal3a::kFlashFired;
using mtk::hal3a::kFlashOff;
using mtk::hal3a::kFlashPartial;
using mtk::hal3a::kStillOff;
using mtk::hal3a::kStillOn;
using mtk::hal3a::MtkFlashType::kMainFlash;
using mtk::hal3a::MtkFlashType::kMainFlashByUser;
using mtk::hal3a::MtkFlashType::kSlowSyncMainFlash;
using mtk::hal3a::MtkFlashType::kAiFlashMainFlash;
using mtk::hal3a::MtkFlashType::kNoFlash;
using mtk::hal3a::MtkFlashType::kPanelFlash;
using mtk::hal3a::MtkFlashType::kPreFlash;
using mtk::hal3a::MtkFlashType::kTorchFlash;
using mtk::hal3a::MtkFlashType::kCalibrationFlash;
using mtk::hal3a::kNone;
using mtk::hal3a::kRestore;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_ae_result;
using mtk::hal3a::v1_0::mtk_flash_result;
using MtkFlashStage::kMainFlashByFlowStage;
using MtkFlashStage::kMainFlashStage;
using MtkFlashStage::kNoFlashStage;
using MtkFlashStage::kPanelFlashStage;
using MtkFlashStage::kPreCaptureStage;
using MtkFlashStage::kPreFlashStage;
using MtkFlashStage::kPostPreFlashStage;
using MtkFlashStage::kTorchFlashStage;
using MtkFlashStage::kCalibrationFlashStage;

#define PROP_FLASH_FULL_CALIBRATION "vendor.flash_full_calibration"
#define PROP_FLASH_FAST_CALIBRATION "vendor.flash_fast_calibration"

uint32_t FlashPolicy::m_master_sensor_idx[2] = {0, 0};
std::atomic<MtkFlashStage> FlashPolicy::m_master_flash_stage[2] =
    {kNoFlashStage, kNoFlashStage};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Public Function
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
FlashPolicy::FlashPolicy(uint32_t sensor_idx)
    : m_sensor_index(sensor_idx) {
    }

FlashPolicyOutput FlashPolicy::GetPolicy(const mtk_3a_param& r_3a_param,
        const mtk_3a_result& r_3a_result,
        const PolicyExtInput& ext_in) const {
  FlashPolicyOutput out = {};
  auto chk_d = GenCheckData(r_3a_param, r_3a_result, ext_in);
  out.pre_flash = CheckPreFlash(chk_d);
  out.touch_flash = CheckTouchFlash(chk_d);
  out.main_flash_by_flow = CheckMainFlashByFlow(chk_d);
  out.main_flash_by_user = CheckMainFlashByUser(chk_d);
  out.slow_sync_main_flash_by_flow = CheckSlowSyncMainFlashByFlow(chk_d);
  out.ai_flash_main_flash_by_flow = CheckAiFlashMainFlashByFlow(chk_d);
  out.torch_flash = CheckTorchFlash(chk_d);
  out.panel_flash = CheckPanelFlash(chk_d);
  out.panel_pre_flash = CheckPanelPreFlash(chk_d);
  out.cap_start_request_id = chk_d.cap_start_request_id;
  out.calibration_flash = chk_d.cali;
  if (!memcpy(&(out.drv_setting), &(r_3a_result.flash_result.drv_setting),
         sizeof(StrobeHalInfo)))
    HAL_LLSE1("memcpy error");
  if (!memcpy(&(out.ai_flash_drv_setting),
         &(r_3a_result.flash_result.ai_flash_drv_setting),
         sizeof(StrobeHalInfo)))
    HAL_LLSE1("memcpy error");
  out.sensor_facing = ext_in.sensor_facing;

  return out;
}

MtkFlashStage FlashPolicy::GetCurrentStage() const {
  return m_curr_flash_stage.load();
}

void FlashPolicy::SetStage(MtkFlashStage stage) {
  m_curr_flash_stage = stage;
  if (m_master_sensor_idx[m_sensor_facing] == m_sensor_index) {
    m_master_flash_stage[m_sensor_facing] = m_curr_flash_stage.load();
  }
}

bool FlashPolicy::CheckSubFlashEnable(const bool& sub_flash_en,
                                      const uint8_t& sensor_facing) const {
  bool ret = (sub_flash_en && (sensor_facing == 1));
  return ret;
}

bool FlashPolicy::CustomizedCheckMainFlash(uint8_t ae_mode, bool is_charging,
                              bool hw_support, bool sub_flash_enable,
                              bool bv_trig) const {
  CheckData chk_d = {};
  chk_d.always_f = (ae_mode == MTK_CONTROL_AE_MODE_ON_ALWAYS_FLASH);
  chk_d.auto_f = (ae_mode == MTK_CONTROL_AE_MODE_ON_AUTO_FLASH);
  chk_d.has_pre_flash = m_has_pre_flash;
  chk_d.has_touch_flash = m_has_touch_flash;
  chk_d.is_cap = true;
  chk_d.bv_trig = bv_trig;
  chk_d.drv_avl = ((!is_charging && hw_support) || sub_flash_enable);

  bool ret = CheckMainFlashByFlow(chk_d);

  HAL_LLSD1("always_f(%d) auto_f(%d) has_pre_flash(%d) has_touch_flash(%d) "
            "is_cap(%d) drv_avl(%d) bv_trig(%d)",
            chk_d.always_f, chk_d.auto_f,
            chk_d.has_pre_flash, chk_d.has_touch_flash,
            chk_d.is_cap, chk_d.drv_avl, chk_d.bv_trig);

  return ret;
}

int32_t FlashPolicy::RunPolicyPhaseBegin(
    FlashCtrlPolicyOutput* const out,
    shared_ptr<mtk_3a_frame_info> p_ctrl_frm,
    shared_ptr<mtk_3a_frame_info> p_stt_frm,
    shared_ptr<mtk_3a_frame_info> previous_frame_base_on_req_id,
    FlashPolicyOutput& r_flash_policy) {
  std::lock_guard<std::mutex> autoLock(m_lock);

  m_sensor_facing = r_flash_policy.sensor_facing;

  // Modify clsss member for cross-frame behavior
  if (r_flash_policy.pre_flash)
    m_has_pre_flash = true;
  if (r_flash_policy.touch_flash)
    m_has_touch_flash = true;
  out->previous_flash_type = m_previous_flash_type;
  // Run flash stage
  MtkFlashStage flash_stage_old = m_curr_flash_stage.load();
  auto& stt_id = p_ctrl_frm->stats_number_3a;
  //
  switch (flash_stage_old) {
    case kNoFlashStage:
      m_curr_flash_stage = NoFlashStage(out, r_flash_policy);
      break;
    case kPreCaptureStage:
      m_curr_flash_stage = PreCaptureStage(out, r_flash_policy,
                           previous_frame_base_on_req_id);
      break;
    case kPreFlashStage:
      m_curr_flash_stage = PreFlashStage(out, r_flash_policy,
                                p_ctrl_frm, previous_frame_base_on_req_id);
      break;
    case kPostPreFlashStage:
      m_curr_flash_stage = PostPreFlashStage(out, p_stt_frm);
      break;
    case kMainFlashStage:
      m_curr_flash_stage = MainFlashStage(out, r_flash_policy);
      break;
    case kMainFlashByFlowStage:
      m_curr_flash_stage = MainFlashByFlowStage(out, r_flash_policy);
      break;
    case kSlowSyncMainFlashByFlowStage:
      m_curr_flash_stage =
        SlowSyncMainFlashByFlowStage(out, r_flash_policy);
      break;
    case kAiFlashMainFlashByFlowStage:
      m_curr_flash_stage =
        AiFlashMainFlashByFlowStage(out, r_flash_policy);
      break;
    case kTorchFlashStage:
      m_curr_flash_stage = TorchFlashStage(out, r_flash_policy);
      break;
    case kPanelFlashStage:
      m_curr_flash_stage = PanelFlashStage(out, r_flash_policy);
      break;
    case kCalibrationFlashStage:
      m_curr_flash_stage = CaliFlashStage(out, r_flash_policy);
      break;
  }

  if (m_curr_flash_stage == kNoFlashStage &&
      (flash_stage_old == kMainFlashByFlowStage ||
       flash_stage_old == kSlowSyncMainFlashByFlowStage ||
       flash_stage_old == kAiFlashMainFlashByFlowStage)) {
    m_has_pre_flash = false;
    m_has_touch_flash = false;
  }

  if (m_master_sensor_idx[m_sensor_facing] == m_sensor_index) {
    m_master_flash_stage[m_sensor_facing] = m_curr_flash_stage.load();
  }

  // Update check flag
  out->flash_stage = m_curr_flash_stage.load();
  out->flash_on_by_drv =
      (out->flash_type != kPanelFlash && out->flash_status == kChangeToOn);
  out->flash_off_by_drv =
      (out->previous_flash_type != kMainFlash &&
       out->previous_flash_type != kSlowSyncMainFlash&&
       out->previous_flash_type != kAiFlashMainFlash &&
       out->flash_type != kPanelFlash && out->flash_status == kChangeToOff);
  // Modify clsss member for cross-frame behavior
  m_previous_flash_type = out->flash_type;

  uint32_t enable_mode = STROBE_FLASH_OFF;
  uint32_t type = STROBE_HAL_SCENARIO_VIDEO_TORCH;
  switch (out->flash_type) {
    case MtkFlashType::kPreFlash:
      enable_mode = STROBE_SOFTWARE_FLASH_ON;
      type = STROBE_HAL_SCENARIO_PRE_FLASH;
      break;
    case MtkFlashType::kMainFlash:
      enable_mode = STROBE_SOFTWARE_FLASH_ON;
      type = STROBE_HAL_SCENARIO_MAIN_FLASH;
      break;
    case MtkFlashType::kMainFlashByUser:
      enable_mode = STROBE_SOFTWARE_FLASH_ON;
      type = STROBE_HAL_SCENARIO_MAIN_FLASH_MAX;
      break;
    case MtkFlashType::kTorchFlash:
      enable_mode = STROBE_SOFTWARE_FLASH_ON;
      type = STROBE_HAL_SCENARIO_VIDEO_TORCH;
      break;
    case MtkFlashType::kCalibrationFlash:
      enable_mode = STROBE_SOFTWARE_FLASH_ON;
      type = STROBE_HAL_SCENARIO_MAIN_FLASH;
      break;
    case MtkFlashType::kSlowSyncMainFlash:
      enable_mode = STROBE_HARDWARE_FLASH_ON;
      type = STROBE_HAL_SCENARIO_MAIN_FLASH_MAX;
      break;
    case MtkFlashType::kAiFlashMainFlash:
      enable_mode = STROBE_SOFTWARE_FLASH_ON;
      type = STROBE_HAL_SCENARIO_MAIN_FLASH;
      break;
    default:
      break;
  }

  if (out->flash_on_by_drv || out->flash_off_by_drv) {
    if (out->previous_flash_type == kPreFlash ||
        out->flash_type == kMainFlash ||
        out->flash_type == kSlowSyncMainFlash ||
        out->flash_type == kAiFlashMainFlash) {
      if (!previous_frame_base_on_req_id) {
        out->flash_operation.stt_frame = stt_id;
        HAL_LLSD1("previous_frame_base_on_req_id NULL!");
      } else {
        if ((int32_t)previous_frame_base_on_req_id->request_id == -1) {
          out->flash_operation.stt_frame = stt_id;
          HAL_LLSD1("previous_frame_base_on_req_id is -1!");
        } else {
          out->flash_operation.stt_frame =
            previous_frame_base_on_req_id->request_id;
          out->flash_operation.stt_driven = true;
        }
      }
    } else {
      out->flash_operation.stt_frame = stt_id;
    }
    out->flash_operation.mode = enable_mode;
    out->flash_operation.type = type;
    if (!memcpy(&(out->flash_operation.setting), &(r_flash_policy.drv_setting),
        sizeof(StrobeHalInfo)))
      HAL_LLSE1("memcpy error");
    if (out->flash_operation.type == STROBE_HAL_SCENARIO_MAIN_FLASH) {
      if (out->flash_type == kAiFlashMainFlash) {
        if (!memcpy(&(out->flash_operation.setting),
            &(r_flash_policy.ai_flash_drv_setting),
            sizeof(StrobeHalInfo)))
          HAL_LLSE1("memcpy error");
      }
    }
    HAL_LLSD1("FlashPolicy REQ/STT/OP_M/OP_T/OP_STT(%#lx,%#lx,%d,%d,%#lx)",
              p_ctrl_frm->request_id, stt_id,
              out->flash_operation.mode,
              out->flash_operation.type,
              out->flash_operation.stt_frame);
    out->is_flash_operation_valid = true;
  }

  return 0;
}

bool FlashPolicy::isNeedHackAEState(FlashCtrlPolicyOutput* const out,
                      shared_ptr<mtk_3a_frame_info> p_ctrl_frm) {
  if (!m_touch_flash &&
      (m_curr_flash_stage.load() == kPreCaptureStage ||
       m_curr_flash_stage.load() == kPreFlashStage ||
       m_curr_flash_stage.load() == kPostPreFlashStage)) {
    out->hack_ae_state = MTK_CONTROL_AE_STATE_PRECAPTURE;
    return true;
  }

  if (p_ctrl_frm->r_3a_key_result.ae_state ==  MTK_CONTROL_AE_STATE_CONVERGED &&
      p_ctrl_frm->r_3a_key_result.flash_bv_trigger) {
    out->hack_ae_state = MTK_CONTROL_AE_STATE_FLASH_REQUIRED;

    return true;
  }
  return false;
}

int32_t FlashPolicy::RunPolicyPhaseEnd(
    FlashCtrlPolicyOutput* const out,
    shared_ptr<mtk_3a_frame_info> p_ctrl_frm,
    FlashPolicyOutput& /* r_flash_policy */,
    PolicyExtInput& ext_in) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  auto& is_charging = p_ctrl_frm->r_3a_param.flash_info.isLowPower;
  auto& sub_flash_en = ext_in.sub_flash_enable;
  auto& has_flash_hw = ext_in.hw_support;
  int32_t duty = p_ctrl_frm->r_3a_key_result.duty;
  int32_t dutyLt = p_ctrl_frm->r_3a_key_result.dutyLt;
  const mtk_3a_param& param = p_ctrl_frm->r_3a_param;
  bool is_cap =
      (param.capture_intent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);

  #ifdef PLATFORM_ISP7S
    bool is_ai_flash_cap =
        (param.capture_intent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) &&
        (param.tuning_feature_cap == NSIspTuning::EFeature_Capture_aihdr_se) &&
        param.is_flash_force_off;
  #else
    bool is_ai_flash_cap =
        (param.capture_intent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) &&
        (param.tuning_feature_cap ==
            NSIspTuning::EFeature_Capture_aihdr_single_nr) &&
        param.is_flash_force_off;
  #endif

  if (duty != m_flash_duty_setting.duty ||
      dutyLt != m_flash_duty_setting.dutyLt) {
    HAL_LLSI1("(#%#lx) key duty(%d->%d) dutyLt(%d->%d) is_valid(%d)",
      p_ctrl_frm->request_id, m_flash_duty_setting.duty, duty,
      m_flash_duty_setting.dutyLt, dutyLt,
      out->is_flash_operation_valid);
    m_flash_duty_setting.duty = duty;
    m_flash_duty_setting.dutyLt = dutyLt;
  }

  int32_t flash_fired =
      (out->flash_status == kStillOn || out->flash_status == kChangeToOn ||
       is_ai_flash_cap);
  // Task status check
  MtkTaskAction capture_action = p_ctrl_frm->hal3a_policy.task_capture_action;

  // hack ae converged state before return to metadata
  out->is_hack_ae_state = isNeedHackAEState(out, p_ctrl_frm);

  // flashlight_by_flash
  out->flashlight_by_flash = flash_fired;
  // flash_state
  uint8_t flash_state = MTK_FLASH_STATE_UNAVAILABLE;
  if (has_flash_hw) {
    flash_state = flash_fired ? MTK_FLASH_STATE_FIRED
                  : is_charging ? MTK_FLASH_STATE_CHARGING
                  : MTK_FLASH_STATE_READY;

    if ((out->flash_type == kMainFlash ||
         out->flash_type == kSlowSyncMainFlash ||
         out->flash_type == kAiFlashMainFlash) && !is_cap) {
      flash_state = MTK_FLASH_STATE_READY;
    }
  }
  if (out->flash_status == kChangeToOn || out->flash_status == kChangeToOff) {
    HAL_LLSI1("(#%#lx) status(%d), type(%d) state(%d->%d), charging(%d)",
        p_ctrl_frm->request_id, out->flash_status, out->flash_type,
        out->flash_state, flash_state, is_charging);
  }
  out->flash_state = flash_state;

  // sub_flash_fire_state
  if (m_curr_flash_stage.load() == kPreCaptureStage ||
      m_curr_flash_stage.load() == kPreFlashStage ||
      m_curr_flash_stage.load() == kPostPreFlashStage)
    m_sub_flash_state = MTK_PANEL_FLASH_PREFLASH;  // enum:1;
  else if (m_curr_flash_stage.load() == kMainFlashByFlowStage ||
      m_curr_flash_stage.load() == kMainFlashStage ||
      m_curr_flash_stage.load() == kSlowSyncMainFlashByFlowStage ||
      m_curr_flash_stage.load() == kAiFlashMainFlashByFlowStage)
    m_sub_flash_state = MTK_PANEL_FLASH_MAINFLASH;  // enum:2;
  else
    m_sub_flash_state = MTK_PANEL_FLASH_OFF;
  //
  out->sub_flash_state = sub_flash_en ? m_sub_flash_state : 0;

  return 0;
}

int32_t FlashPolicy::Reset() {
  std::lock_guard<std::mutex> autoLock(m_lock);
  m_has_pre_flash = false;
  m_has_touch_flash = false;
  m_sub_flash_state = 0;
  m_cap_start_request_id = 0;
  m_pre_flash_by_ae = false;
  m_request_id_post_flash_waiting = 0;
  m_timer_start = 0;
  if (m_curr_flash_stage != kTorchFlashStage) {
    m_curr_flash_stage = kNoFlashStage;
  } else {
    HAL_LLSD1("Torch stage, skip reset");
  }
  m_previous_flash_type = kNoFlash;
  m_flash_full_cali_en = false;
  m_flash_fast_cali_en = false;
  m_touch_flash = false;

  return 0;
}

int32_t FlashPolicy::SetMaster() {
  if (m_master_sensor_idx[m_sensor_facing] != m_sensor_index) {
    HAL_LLSD1("SetMaster: sensor index(%u -> %u), "
              "sensor facing(%u), "
              "flash stage(%u -> %u).",
              m_master_sensor_idx[m_sensor_facing], m_sensor_index,
              m_sensor_facing,
              m_curr_flash_stage.load(),
              m_master_flash_stage[m_sensor_facing].load());
    m_master_sensor_idx[m_sensor_facing] = m_sensor_index;
    m_curr_flash_stage = m_master_flash_stage[m_sensor_facing].load();
  }
  return 0;
}

void FlashPolicy::handleParam(mtk_3a_param& r_3a_param,
                              const mtk_3a_result& r_3a_result,
                              FlashPolicyOutput& r_flash_policy) {
  if (r_3a_param.pre_flash != r_flash_policy.pre_flash) {
    r_3a_param.pre_flash = r_flash_policy.pre_flash;
  }

  if (r_3a_param.pre_flash) {
    int propFlashFullCalibration = 0;
    int propFlashFastCalibration = 0;
    getPropInt(PROP_FLASH_FULL_CALIBRATION, &propFlashFullCalibration, 0);
    getPropInt(PROP_FLASH_FAST_CALIBRATION, &propFlashFastCalibration, 0);
    HAL_LLSD1("propFlashFullCalibration(%d), "
              "propFlashFastCalibration(%d).",
              propFlashFullCalibration,
              propFlashFastCalibration);

    bool flash_full_cali_en = propFlashFullCalibration;
    bool flash_fast_cali_en =
      r_3a_param.flash_cali_en || propFlashFastCalibration;
    if (flash_full_cali_en || flash_fast_cali_en) {
      if (m_sensor_index != m_master_sensor_idx[m_sensor_facing])
        return;
    }

    m_flash_full_cali_en = flash_full_cali_en;
    m_flash_fast_cali_en = flash_fast_cali_en;

    r_3a_param.flash_full_cali_en = m_flash_full_cali_en;
    r_3a_param.flash_fast_cali_en = m_flash_fast_cali_en;

    if (r_3a_param.flash_full_cali_en || r_3a_param.flash_fast_cali_en) {
      r_3a_param.ae_lock = 1;
      r_3a_param.set_converge = false;
      r_3a_param.awb_lock = 1;
      r_3a_param.awb_default_pregain1 = true;
      r_3a_param.lock_shading = true;
    }
  } else if (m_flash_full_cali_en || m_flash_fast_cali_en) {
    if (r_3a_result.flash_result.flash_cali_state == 2) {
      m_flash_full_cali_en = false;
      m_flash_fast_cali_en = false;

      r_3a_param.flash_full_cali_en = m_flash_full_cali_en;
      r_3a_param.flash_fast_cali_en = m_flash_fast_cali_en;
      r_3a_param.ae_lock = 0;
      r_3a_param.set_converge = true;
      r_3a_param.awb_lock = 0;
      r_3a_param.awb_default_pregain1 = false;
      r_3a_param.lock_shading = false;
    } else {
      r_3a_param.flash_full_cali_en = m_flash_full_cali_en;
      r_3a_param.flash_fast_cali_en = m_flash_fast_cali_en;
      r_3a_param.ae_lock = 1;
      r_3a_param.set_converge = false;
      r_3a_param.awb_lock = 1;
      r_3a_param.awb_default_pregain1 = true;
      r_3a_param.lock_shading = true;
    }
  }

  if (r_3a_param.flash_full_cali_en || r_3a_param.flash_fast_cali_en) {
    int32_t request_id = (r_3a_param.request_id & 0xFFFFFFFF);
    HAL_LLSD1("request_id(%d), "
              "pre_flash(%d), "
              "flash_cali_en(%d), "
              "m_flash_full_cali_en(%d), "
              "m_flash_fast_cali_en(%d), "
              "flash_full_cali_en(%d), "
              "flash_fast_cali_en(%d), "
              "flash_cali_state(%d), "
              "ae_lock(%d), "
              "set_converge(%d), "
              "awb_lock(%d), "
              "awb_default_pregain(%d), "
              "lock_shading(%d).",
              request_id,
              r_flash_policy.pre_flash,
              r_3a_param.flash_cali_en,
              m_flash_full_cali_en,
              m_flash_fast_cali_en,
              r_3a_param.flash_full_cali_en,
              r_3a_param.flash_fast_cali_en,
              r_3a_result.flash_result.flash_cali_state,
              r_3a_param.ae_lock,
              r_3a_param.set_converge,
              r_3a_param.awb_lock,
              r_3a_param.awb_default_pregain1,
              r_3a_param.lock_shading);
  }
}

bool FlashPolicy::handleStreamOff() const {
  return (m_curr_flash_stage != kTorchFlashStage &&
          m_curr_flash_stage != kNoFlashStage);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Protected Function
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
CheckData FlashPolicy::GenCheckData(const mtk_3a_param& r_3a_param,
                                    const mtk_3a_result& r_3a_result,
                                    const PolicyExtInput& ext_in) const {
  CheckData chk_d = {};
  auto ae_result = r_3a_result.ae_result;
  auto flash_result = r_3a_result.flash_result;

  chk_d.ae_on_off = ((r_3a_param.ae_mode == MTK_CONTROL_AE_MODE_ON) ||
                     (r_3a_param.ae_mode == MTK_CONTROL_AE_MODE_OFF));
  chk_d.always_f = (r_3a_param.ae_mode == MTK_CONTROL_AE_MODE_ON_ALWAYS_FLASH);
  chk_d.auto_f = (r_3a_param.ae_mode == MTK_CONTROL_AE_MODE_ON_AUTO_FLASH);
  chk_d.ext_f = (r_3a_param.ae_mode == MTK_CONTROL_AE_MODE_ON_EXTERNAL_FLASH);
  chk_d.is_single_cap =
      ((r_3a_param.tuning_feature == NSIspTuning::EFeature_Capture_lpnr) ||
       (r_3a_param.tuning_feature == NSIspTuning::EFeature_Capture_simple) ||
       (r_3a_param.tuning_feature == NSIspTuning::EFeature_Capture_remosaic) ||
       (r_3a_param.tuning_feature ==
           NSIspTuning::EFeature_Capture_remosaic_single_nr));

  #ifdef PLATFORM_ISP7S
    chk_d.is_aihdr_single_cap =
        (r_3a_param.tuning_feature_cap ==
            NSIspTuning::EFeature_Capture_aihdr_se);
  #else
    chk_d.is_aihdr_single_cap =
        (r_3a_param.tuning_feature_cap ==
            NSIspTuning::EFeature_Capture_aihdr_single_nr);
  #endif

  chk_d.bv_trig = flash_result.flash_bv_trigger;
  chk_d.slow_sync_drv_avl = flash_result.hardwareChannelEn;
  chk_d.has_pre_flash = m_has_pre_flash;
  chk_d.has_touch_flash = m_has_touch_flash;
  chk_d.single_mode = (r_3a_param.strobe_mode == MTK_FLASH_MODE_SINGLE);
  chk_d.torch_mode = (r_3a_param.strobe_mode == MTK_FLASH_MODE_TORCH);
  bool charging = r_3a_param.flash_info.isLowPower;
  chk_d.drv_avl = ((!charging && ext_in.hw_support) || ext_in.sub_flash_enable);
  chk_d.pre_cap_ae =
    (r_3a_param.ae_precap_trigger == MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START &&
     r_3a_param.ae_mode != MTK_CONTROL_AE_MODE_OFF);
  bool is_touch_af =
      (r_3a_param.af_mode == MTK_CONTROL_AF_MODE_AUTO) ||
      (r_3a_param.af_mode == MTK_CONTROL_AF_MODE_MACRO);
  bool is_ae_touch = (r_3a_param.af_trigger == MTK_CONTROL_AF_TRIGGER_START
                      && is_touch_af);
  chk_d.touch_ae = is_ae_touch;
  chk_d.cap_start_request_id = ext_in.is_cap ? r_3a_param.request_id : 0;
  chk_d.is_cap = ext_in.is_cap;
  chk_d.front_sensor = (ext_in.sensor_facing == 1);
  chk_d.cali = flash_result.cali_flash_en;
  chk_d.is_flash_force_off = r_3a_param.is_flash_force_off;
  return chk_d;
}

bool FlashPolicy::CheckPreFlash(const CheckData& c) const {
  bool check_mode = (c.always_f || (c.auto_f && c.bv_trig));
  bool check_trigger = c.pre_cap_ae && c.drv_avl;
  bool ret = check_mode && check_trigger;
  return ret;
}

bool FlashPolicy::CheckTouchFlash(const CheckData& c) const {
  bool check_mode = (c.always_f || (c.auto_f && c.bv_trig));
  bool check_trigger = c.touch_ae && c.drv_avl;
  bool ret = check_mode && check_trigger;
  return ret;
}

bool FlashPolicy::CheckMainFlashByFlow(const CheckData& c) const {
  bool check_mode = (c.always_f ||
                     (c.auto_f &&
                      (c.has_pre_flash ||
                       (c.has_touch_flash && c.bv_trig))));
  bool check_trigger = c.is_cap && c.drv_avl && !c.slow_sync_drv_avl;
  bool ret = check_mode && check_trigger && !c.is_flash_force_off;
  return ret;
}

bool FlashPolicy::CheckMainFlashByUser(const CheckData& c) const {
  bool check_mode = (c.ae_on_off && c.single_mode);
  bool check_trigger = c.drv_avl && !c.slow_sync_drv_avl;
  bool ret = check_mode && check_trigger;
  return ret;
}

bool FlashPolicy::CheckSlowSyncMainFlashByFlow(const CheckData& c) const {
  bool check_mode = (c.always_f ||
                     (c.auto_f &&
                      (c.has_pre_flash ||
                       (c.has_touch_flash && c.bv_trig))));
  bool check_trigger =
    c.is_cap && c.is_single_cap && c.drv_avl && c.slow_sync_drv_avl;
  bool ret = check_mode && check_trigger;
  return ret;
}

bool FlashPolicy::CheckAiFlashMainFlashByFlow(const CheckData& c) const {
  bool check_mode = (c.always_f ||
                     (c.auto_f &&
                      (c.has_pre_flash ||
                       (c.has_touch_flash && c.bv_trig))));
  bool check_trigger =
    c.is_cap && c.drv_avl && !c.slow_sync_drv_avl && c.is_aihdr_single_cap;
  bool ret = check_mode && check_trigger && !c.is_flash_force_off;
  return ret;
}

bool FlashPolicy::CheckTorchFlash(const CheckData& c) const {
  bool check_mode = (c.ae_on_off && c.torch_mode);
  bool check_trigger = c.drv_avl;
  bool ret = check_mode && check_trigger;
  return ret;
}


bool FlashPolicy::CheckPanelFlash(const CheckData& c) const {
  bool check_mode = (c.ext_f || (c.ae_on_off && c.torch_mode));
  bool check_trigger = !c.drv_avl && c.front_sensor;
  bool ret = check_mode && check_trigger;
  return ret;
}

bool FlashPolicy::CheckPanelPreFlash(const CheckData& c) const {
  bool check_mode = (c.always_f || (c.auto_f && c.bv_trig));
  bool check_trigger = c.front_sensor;
  bool ret = check_mode;
  return ret;
}

MtkFlashStage FlashPolicy::NoFlashStage(FlashCtrlPolicyOutput* const out,
                                        const FlashPolicyOutput& p) {
  MtkFlashStage flash_stage;
  MtkFlashType flash_type;

  out->partial_flash = 0;
  if (m_flash_full_cali_en || m_flash_fast_cali_en) {
    if (p.calibration_flash) {
      flash_stage = kCalibrationFlashStage;
      out->flash_type = kCalibrationFlash;
    } else {
      flash_stage = kNoFlashStage;
      out->flash_type = kNoFlash;
    }
  } else if (p.pre_flash) {
    flash_stage = kPreCaptureStage;
    out->flash_type = kNoFlash;
  } else if (p.touch_flash) {
    m_touch_flash = true;
    flash_stage = kPreFlashStage;
    out->flash_type = kPreFlash;
  } else if (p.ai_flash_main_flash_by_flow) {
    flash_stage = kAiFlashMainFlashByFlowStage;
    out->flash_type = kAiFlashMainFlash;
    out->partial_flash = 1;
  } else if (p.main_flash_by_flow) {
    flash_stage = kMainFlashByFlowStage;
    out->flash_type = kMainFlash;
    out->partial_flash = 1;
  } else if (p.main_flash_by_user) {
    flash_stage = kMainFlashStage;
    out->flash_type = kMainFlashByUser;
  } else if (p.slow_sync_main_flash_by_flow) {
    flash_stage = kSlowSyncMainFlashByFlowStage;
    out->flash_type = kSlowSyncMainFlash;
  } else if (p.torch_flash) {
    flash_stage = kTorchFlashStage;
    out->flash_type = kTorchFlash;
  } else if (p.panel_flash) {
    flash_stage = kPanelFlashStage;
    out->flash_type = kPanelFlash;
  } else {
    flash_stage = kNoFlashStage;
    out->flash_type = kNoFlash;
  }

  if (flash_stage == kNoFlashStage
      || flash_stage == kPreCaptureStage) {
    out->flash_status = kStillOff;
  } else {
    out->flash_status = kChangeToOn;
  }

  if (flash_stage == kNoFlashStage
      || flash_stage == kPreCaptureStage) {
    out->stt_flash_state = kFlashOff;
  } else if (flash_stage == kPanelFlashStage) {
    out->stt_flash_state = kFlashPartial;
  } else {
    out->stt_flash_state = kFlashFired;
  }

  if (flash_stage == kPanelFlashStage) {
    /* Panel flash wait LCD turn on start count*/
    TimeMonitorOnOff(true);
  }

  if (flash_stage == kMainFlashByFlowStage
      || flash_stage == kSlowSyncMainFlashByFlowStage
      || flash_stage == kAiFlashMainFlashByFlowStage) {
    HAL_LLSD1("cap_start_request_id(#%#lx), "
              "m_cap_start_request_id(#%#lx)",
              p.cap_start_request_id,
              m_cap_start_request_id);
    m_cap_start_request_id = p.cap_start_request_id;
  }

  return flash_stage;
}

MtkFlashStage FlashPolicy::PreCaptureStage(FlashCtrlPolicyOutput* const out,
                            const FlashPolicyOutput& /* p */,
                            shared_ptr<mtk_3a_frame_info> previous_frame) {
  HAL_LLSD1("ae_stable(%d), "
            "ae_lock(%d)",
            previous_frame->r_3a_key_result.ae_stable,
            previous_frame->r_3a_param.ae_lock);
  if (previous_frame->r_3a_key_result.ae_stable ||
      previous_frame->r_3a_param.ae_lock) {
    out->flash_type = kPreFlash;
    out->flash_status = kChangeToOn;
    out->stt_flash_state = kFlashFired;
    m_pre_flash_by_ae = true;
    return kPreFlashStage;
  } else {
    out->flash_type = kNoFlash;
    out->flash_status = kStillOff;
    out->stt_flash_state = kFlashOff;
    return kPreCaptureStage;
  }
}

MtkFlashStage FlashPolicy::PreFlashStage(FlashCtrlPolicyOutput* const out,
                                         const FlashPolicyOutput& /* p */,
                                shared_ptr<mtk_3a_frame_info> p_ctrl_frm,
                                shared_ptr<mtk_3a_frame_info> previous_frame) {
  HAL_LLSD1("ae_stable(%d), skip_ae_calc(%d), ae_lock(%d), "
            "is_focus_finish(%d), af_state(%d)",
            previous_frame->r_3a_key_result.ae_stable,
            previous_frame->r_3a_key_result.skip_ae_calc,
            previous_frame->r_3a_param.ae_lock,
            previous_frame->r_af_result.is_focus_finish,
            previous_frame->r_af_result.af_state);

  if (((previous_frame->r_3a_key_result.ae_stable &&
        !previous_frame->r_3a_key_result.skip_ae_calc) ||
       previous_frame->r_3a_param.ae_lock) &&
      (previous_frame->r_af_result.is_focus_finish ||
       previous_frame->r_af_result.af_state ==
       MTK_CONTROL_AF_STATE_INACTIVE)) {
    out->partial_flash = 1;
    out->flash_type = kNoFlash;
    out->flash_status = kChangeToOff;
    out->stt_flash_state = kFlashOff;
    out->flash_3a_action = kRestore;
    if (m_pre_flash_by_ae) {
      m_pre_flash_by_ae = false;
      m_request_id_post_flash_waiting = p_ctrl_frm->request_id;
      return kPostPreFlashStage;
    } else {
      m_touch_flash = false;
      return kNoFlashStage;
    }
  } else {
    out->flash_type = kPreFlash;
    out->flash_status = kStillOn;
    out->stt_flash_state = kFlashFired;
    return kPreFlashStage;
  }
}

MtkFlashStage FlashPolicy::PostPreFlashStage(FlashCtrlPolicyOutput* const out,
                                   shared_ptr<mtk_3a_frame_info> p_stt_frm) {
  HAL_LLSD1("Wait for flash off stt... target_id(%lx/%d), cur_id(%lx/%d)",
      m_request_id_post_flash_waiting,
      (uint32_t)m_request_id_post_flash_waiting,
      p_stt_frm->request_id, (uint32_t)p_stt_frm->request_id);

  if (p_stt_frm->request_id == m_request_id_post_flash_waiting) {
    m_request_id_post_flash_waiting = 0;
    CAM_ULOGM_ASSERT(
        p_stt_frm->flash_ctrl_policy.stt_flash_state == kFlashOff,
        "[%s] Flash state of stt must be off! real(%d)",
        __FUNCTION__, p_stt_frm->flash_ctrl_policy.stt_flash_state);
    out->flash_type = kNoFlash;
    out->flash_status = kStillOff;
    out->stt_flash_state = kFlashOff;
    out->is_post_pre_flash_end = true;
    return kNoFlashStage;
  } else {
    out->flash_type = kNoFlash;
    out->flash_status = kStillOff;
    out->stt_flash_state = kFlashOff;
    return kPostPreFlashStage;
  }
}

MtkFlashStage FlashPolicy::MainFlashStage(FlashCtrlPolicyOutput* const out,
                                          const FlashPolicyOutput& p) {
  HAL_LLSD1("main_flash_by_user(%d)", p.main_flash_by_user);
  if (!p.main_flash_by_user) {
    out->flash_type = kNoFlash;
    out->flash_status = kChangeToOff;
    out->stt_flash_state = kFlashOff;
    return kNoFlashStage;
  } else {
    out->flash_type = kMainFlashByUser;
    out->flash_status = kStillOn;
    out->stt_flash_state = kFlashFired;
    return kMainFlashStage;
  }
}

MtkFlashStage FlashPolicy::MainFlashByFlowStage(
    FlashCtrlPolicyOutput* const out,
    const FlashPolicyOutput& p) {
  HAL_LLSD1("cap_start_request_id(#%#lx), "
            "m_cap_start_request_id(#%#lx)",
            p.cap_start_request_id,
            m_cap_start_request_id);
  if (p.cap_start_request_id != 0) {
    m_cap_start_request_id = p.cap_start_request_id;
  } else {
    out->partial_flash = 1;
    out->flash_3a_action = kRestore;
    out->flash_type = kNoFlash;
    out->flash_status = kChangeToOff;
    out->stt_flash_state = kFlashOff;
    return kNoFlashStage;
  }

  out->flash_type = kMainFlash;
  out->flash_status = kStillOn;
  out->stt_flash_state = kFlashFired;
  return kMainFlashByFlowStage;
}

MtkFlashStage FlashPolicy::SlowSyncMainFlashByFlowStage(
    FlashCtrlPolicyOutput* const out,
    const FlashPolicyOutput& p) {
  HAL_LLSD1("cap_start_request_id(#%#lx), "
            "m_cap_start_request_id(#%#lx)",
            p.cap_start_request_id,
            m_cap_start_request_id);
  if (p.cap_start_request_id != 0) {
    m_cap_start_request_id = p.cap_start_request_id;
  } else {
    out->partial_flash = 1;
    out->flash_3a_action = kRestore;
    out->flash_type = kNoFlash;
    out->flash_status = kChangeToOff;
    out->stt_flash_state = kFlashOff;
    return kNoFlashStage;
  }

  out->flash_type = kSlowSyncMainFlash;
  out->flash_status = kStillOn;
  out->stt_flash_state = kFlashFired;
  return kSlowSyncMainFlashByFlowStage;
}

MtkFlashStage FlashPolicy::AiFlashMainFlashByFlowStage(
    FlashCtrlPolicyOutput* const out,
    const FlashPolicyOutput& p) {
  HAL_LLSD1("cap_start_request_id(#%#lx), "
            "m_cap_start_request_id(#%#lx)",
            p.cap_start_request_id,
            m_cap_start_request_id);
  if (p.cap_start_request_id != 0) {
    m_cap_start_request_id = p.cap_start_request_id;
  } else {
    out->partial_flash = 1;
    out->flash_3a_action = kRestore;
    out->flash_type = kNoFlash;
    out->flash_status = kChangeToOff;
    out->stt_flash_state = kFlashOff;
    return kNoFlashStage;
  }

  out->flash_type = kAiFlashMainFlash;
  out->flash_status = kStillOn;
  out->stt_flash_state = kFlashFired;
  return kAiFlashMainFlashByFlowStage;
}

MtkFlashStage FlashPolicy::TorchFlashStage(FlashCtrlPolicyOutput* const out,
                                           const FlashPolicyOutput& p) {
  HAL_LLSD1("torch_flash(%d)", p.torch_flash);
  if (!p.torch_flash) {
    out->flash_type = kNoFlash;
    out->flash_status = kChangeToOff;
    out->stt_flash_state = kFlashOff;
    return kNoFlashStage;
  } else {
    out->flash_type = kTorchFlash;
    out->flash_status = kStillOn;
    out->stt_flash_state = kFlashFired;
    return kTorchFlashStage;
  }
}

MtkFlashStage FlashPolicy::PanelFlashStage(FlashCtrlPolicyOutput* const out,
                                           const FlashPolicyOutput& p) {
  HAL_LLSD1("panel_flash(%d)", p.panel_flash);
  if (!p.panel_flash) {
    out->flash_type = kNoFlash;
    out->flash_status = kChangeToOff;
    out->stt_flash_state = kFlashOff;
    return kNoFlashStage;
  } else {
    out->flash_type = kPanelFlash;
    out->flash_status = kStillOn;
    if (IsTimeLarger(150)) {
      out->stt_flash_state = kFlashFired;
    } else {
      out->stt_flash_state = kFlashPartial;
    }
    return kPanelFlashStage;
  }
}

MtkFlashStage FlashPolicy::CaliFlashStage(FlashCtrlPolicyOutput* const out,
                                          const FlashPolicyOutput& p) {
  HAL_LLSD1("calibration_flash(%d).", p.calibration_flash);
  if (p.calibration_flash) {
    out->flash_type = kCalibrationFlash;
    out->flash_status = kStillOn;
    out->stt_flash_state = kFlashFired;
    return kCalibrationFlashStage;
  } else {
    out->flash_type = kNoFlash;
    out->flash_status = kChangeToOff;
    out->stt_flash_state = kFlashOff;
    return kNoFlashStage;
  }
}

void FlashPolicy::TimeMonitorOnOff(bool on_off) {
  int s = 0;
  if (on_off == true) {
    struct timespec time;
    s = clock_gettime(CLOCK_MONOTONIC, &time);
    if (s)
      HAL_LLSE1("clock_gettime error(%s)", strerror(errno));
    m_timer_start = (uint64_t)time.tv_sec * 1000000000 + (uint64_t)time.tv_nsec;
  } else {
    m_timer_start = 0;
  }
}

bool FlashPolicy::IsTimeLarger(uint64_t du) {
  int s = 0;
  struct timespec time;
  s = clock_gettime(CLOCK_MONOTONIC, &time);
  if (s)
    HAL_LLSE1("clock_gettime error(%s)", strerror(errno));
  auto m_timer_curr =
      (uint64_t)time.tv_sec * 1000000000 + (uint64_t)time.tv_nsec;
  auto ret = (m_timer_start < (m_timer_curr + du * 1000000));
  HAL_LLSD1("timer_start(%ld). timer_curr(%ld).", m_timer_start, m_timer_curr);
  return ret;
}
