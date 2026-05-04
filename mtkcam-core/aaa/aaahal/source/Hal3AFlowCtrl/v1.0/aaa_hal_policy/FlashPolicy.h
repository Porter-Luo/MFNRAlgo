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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_FLASHPOLICY_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_FLASHPOLICY_H_

#include <aaa_hal/aaa_hal_def.h>
#include <memory>
#include <vector>
#include <atomic>
#include "Hal3AFrameInfo.h"
#include "aaa_hal_policy/PolicyStruct.h"

using std::shared_ptr;
using mtk::hal3a::mtk_3a_frame_info;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::Mgr3ABlackBoard;

struct CheckData {
  bool ae_on_off;
  bool always_f;
  bool auto_f;
  bool ext_f;
  bool bv_trig;
  bool has_pre_flash;
  bool has_touch_flash;
  bool single_mode;
  bool torch_mode;
  bool charging;
  bool drv_avl;
  bool pre_cap_ae;
  bool is_3a_converged;
  bool is_cap;
  bool touch_ae;
  bool front_sensor;
  bool is_single_cap;
  bool is_aihdr_single_cap;
  bool slow_sync_drv_avl;
  uint64_t cap_start_request_id;
  bool cali;
  bool is_flash_force_off;
};

class FlashPolicy {
 public:
  explicit FlashPolicy(uint32_t sensor_idx);
  ~FlashPolicy() {}

  // Function for const information
  FlashPolicyOutput GetPolicy(const mtk_3a_param& r_3a_param,
                              const mtk_3a_result& r_3a_result,
                              const PolicyExtInput& ext_in) const;
  MtkFlashStage GetCurrentStage() const;
  void SetStage(MtkFlashStage stage);
  bool CheckSubFlashEnable(const bool& sub_flash_en,
                           const uint8_t& sensor_facing) const;
  bool CustomizedCheckMainFlash(uint8_t ae_mode, bool is_charging,
                              bool hw_support, bool sub_flash_enable,
                              bool bv_trig) const;
  // Function for cross-frame control
  // RunPolicyPhaseBegin: before 3A calculation
  int32_t RunPolicyPhaseBegin(FlashCtrlPolicyOutput* const out,
                  shared_ptr<mtk_3a_frame_info> p_ctrl_frm,
                  shared_ptr<mtk_3a_frame_info> p_stt_frm,
                  shared_ptr<mtk_3a_frame_info> previous_frame_base_on_req_id,
                  FlashPolicyOutput& r_flash_policy);
  // RunPolicyPhaseEnd: after 3A calculation
  int32_t RunPolicyPhaseEnd(FlashCtrlPolicyOutput* const out,
                            shared_ptr<mtk_3a_frame_info> p_ctrl_frm,
                            FlashPolicyOutput& r_flash_policy,
                            PolicyExtInput& ext_in);
  int32_t Reset();
  int32_t SetMaster();

  void handleParam(mtk_3a_param& r_3a_param,
                   const mtk_3a_result& r_3a_result,
                   FlashPolicyOutput& r_flash_policy);
  bool handleStreamOff() const;

  uint64_t m_cap_start_request_id = 0;

 protected:
  // Function for const information
  CheckData GenCheckData(const mtk_3a_param& r_3a_param,
                         const mtk_3a_result& r_3a_result,
                         const PolicyExtInput& ext_in) const;
  bool CheckPreFlash(const CheckData& c) const;
  bool CheckTouchFlash(const CheckData& c) const;
  bool CheckMainFlashByFlow(const CheckData& c) const;
  bool CheckMainFlashByUser(const CheckData& c) const;
  bool CheckSlowSyncMainFlashByFlow(const CheckData& c) const;
  bool CheckAiFlashMainFlashByFlow(const CheckData& c) const;
  bool CheckTorchFlash(const CheckData& c) const;
  // for 1 (external) flash
  bool CheckPanelFlash(const CheckData& c) const;
  // for 2 (pre/main)flash
  bool CheckPanelPreFlash(const CheckData& c) const;

  bool isNeedHackAEState(FlashCtrlPolicyOutput* const out,
                      shared_ptr<mtk_3a_frame_info> p_ctrl_frm);
  // Function for cross-frame control
  MtkFlashStage NoFlashStage(FlashCtrlPolicyOutput* const out,
                             const FlashPolicyOutput& p);
  MtkFlashStage PreCaptureStage(FlashCtrlPolicyOutput* const out,
                              const FlashPolicyOutput& p,
                              shared_ptr<mtk_3a_frame_info> previous_frame);
  MtkFlashStage PreFlashStage(FlashCtrlPolicyOutput* const out,
                              const FlashPolicyOutput& p,
                              shared_ptr<mtk_3a_frame_info> p_ctrl_frm,
                              shared_ptr<mtk_3a_frame_info> previous_frame);
  MtkFlashStage PostPreFlashStage(FlashCtrlPolicyOutput* const out,
                              shared_ptr<mtk_3a_frame_info> p_ctrl_frm);
  MtkFlashStage MainFlashStage(FlashCtrlPolicyOutput* const out,
                               const FlashPolicyOutput& p);
  MtkFlashStage MainFlashByFlowStage(FlashCtrlPolicyOutput* const out,
                                     const FlashPolicyOutput& p);
  MtkFlashStage SlowSyncMainFlashByFlowStage(FlashCtrlPolicyOutput* const out,
                                     const FlashPolicyOutput& p);
  MtkFlashStage AiFlashMainFlashByFlowStage(FlashCtrlPolicyOutput* const out,
                                     const FlashPolicyOutput& p);
  MtkFlashStage TorchFlashStage(FlashCtrlPolicyOutput* const out,
                                const FlashPolicyOutput& p);
  MtkFlashStage PanelFlashStage(FlashCtrlPolicyOutput* const out,
                                const FlashPolicyOutput& p);
  MtkFlashStage CaliFlashStage(FlashCtrlPolicyOutput* const out,
                               const FlashPolicyOutput& p);
  void TimeMonitorOnOff(bool on_off);
  bool IsTimeLarger(uint64_t du);  // ms

 protected:
  std::mutex m_lock;
  // Member for cross-frame control
  bool m_has_pre_flash = false;
  bool m_has_touch_flash = false;
  uint8_t m_sub_flash_state = 0;
  bool m_pre_flash_by_ae = false;
  uint64_t m_request_id_post_flash_waiting = 0;
  uint64_t m_timer_start = 0;
  std::atomic<MtkFlashStage> m_curr_flash_stage = kNoFlashStage;
  MtkFlashType m_previous_flash_type = mtk::hal3a::kNoFlash;
  uint32_t m_sensor_index;
  uint32_t m_sensor_facing = 0;
  bool m_flash_full_cali_en = false;
  bool m_flash_fast_cali_en = false;
  StrobeHalInfo m_flash_duty_setting = {};
  bool m_touch_flash = false;

 private:
  static uint32_t m_master_sensor_idx[2];
  static std::atomic<MtkFlashStage> m_master_flash_stage[2];
};

#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_FLASHPOLICY_H_
