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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_POLICYSTRUCT_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_POLICYSTRUCT_H_

#include <mtkcam-core/aaahal/aaa_hal/aaa_hal_def.h>

using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::MtkFlashStatus;
using mtk::hal3a::MtkFlashType;
using mtk::hal3a::MtkSttBufFlashState;
using mtk::hal3a::MtkFlash3AAction;
using mtk::hal3a::MtkTaskAction;
using mtk::hal3a::MtkTaskAction::kActIdle;
using mtk::hal3a::MtkTaskAction::kActStartAE;
using mtk::hal3a::MtkTaskAction::kActCancelAE;
using mtk::hal3a::MtkTaskAction::kActStartAF;
using mtk::hal3a::MtkTaskAction::kActCancelAF;
using mtk::hal3a::MtkTaskAction::kActStartTouchAE;
using mtk::hal3a::MtkTaskAction::kActCancelTouchAE;
using mtk::hal3a::MtkTaskAction::kActStartCapture;

enum MtkTaskStatus {
  kStatIdle = 0,
  kStatWaitStartAE = 1,
  kStatRunningAE = 2,
  kStatWaitStartAF = 1,
  kStatRunningAF = 2,
};

enum Mtk3ACapture {
  kNoCapture = 0,
  kCapture,
  kHqcCapture,
};

struct PolicyExtInput {
  bool vcm_support;
  bool hw_support;
  bool sub_flash_enable;
  bool is_cap;
  uint32_t sensor_facing;
};

struct AeAfPolicyOutput {
  bool ae_start;
  bool ae_cancel;
  bool af_start;
  bool af_cancel;
  bool task_ae_start;
  bool task_ae_cancel;
  bool task_af_start;
  bool task_af_cancel;
  bool task_ae_touch_start;
  bool task_ae_touch_cancel;
  bool ae_touch_by_af;
  bool ae_touch_by_ae;
  bool task_ae_precap_running;
  MtkTaskStatus task_ae_status;
  MtkTaskStatus task_af_status;
};

struct FlashOperation {
  uint32_t mode;
  uint32_t type;
  uint64_t stt_frame;
  StrobeHalInfo setting;
  bool stt_driven;
};

enum MtkFlashStage : uint8_t {
  kNoFlashStage = 0,
  kPreCaptureStage,
  kPreFlashStage,
  kPostPreFlashStage,
  kMainFlashStage,
  kMainFlashByFlowStage,
  kSlowSyncMainFlashByFlowStage,
  kAiFlashMainFlashByFlowStage,
  kTorchFlashStage,
  kPanelFlashStage,
  kCalibrationFlashStage,
};

struct FlashPolicyOutput {
  bool pre_flash;
  bool main_flash_by_flow;
  bool main_flash_by_user;
  bool slow_sync_main_flash_by_flow;
  bool ai_flash_main_flash_by_flow;
  bool torch_flash;
  bool panel_flash;
  bool panel_pre_flash;
  bool touch_flash;
  uint64_t cap_start_request_id;
  bool calibration_flash;
  uint64_t request_id;
  StrobeHalInfo drv_setting;
  StrobeHalInfo ai_flash_drv_setting;
  uint32_t sensor_facing;
};

struct FlashCtrlPolicyOutput {
  MtkFlashType previous_flash_type;
  MtkFlashType flash_type;
  MtkFlashStatus flash_status;
  MtkSttBufFlashState stt_flash_state;
  MtkFlash3AAction flash_3a_action;
  bool flash_on_by_drv;
  bool flash_off_by_drv;
  uint8_t sub_flash_state;
  uint8_t flash_state;
  int32_t flashlight_by_flash;
  int partial_flash;
  bool is_flash_operation_valid = false;
  bool is_hack_ae_state = false;
  uint8_t hack_ae_state = 0;
  bool is_post_pre_flash_end = false;
  bool is_pre_flash_end = false;
  bool stage_flash_start_by_ae = false;
  bool af_trigger_by_pre_flash = false;
  bool ae_skip_by_pre_flash = false;
  FlashOperation flash_operation;
  MtkFlashStage flash_stage = kNoFlashStage;
};

struct Hal3APolicyOutput {
  MtkTaskAction task_capture_action;
  Mtk3ACapture capture_type;
};

struct CustomPolicyConfigInput {
  bool is_vcm_support = false;
};


#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_POLICYSTRUCT_H_
