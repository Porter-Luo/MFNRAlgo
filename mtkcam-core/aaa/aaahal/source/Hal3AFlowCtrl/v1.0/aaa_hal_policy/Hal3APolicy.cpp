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

#define LOG_TAG "Hal3APolicy"

#include <aaa_hal_policy/Hal3APolicy.h>
#include <common/include/3a_hal_log.h>

using mtk::hal3a::MtkFlashStatus;
using mtk::hal3a::v1_0::mtk_ae_result;
using mtk::hal3a::v1_0::mtk_flash_result;

Hal3APolicy::Hal3APolicy(uint32_t sensor_idx)
    : m_sensor_index(sensor_idx),
      m_latest_capture_request_id(0)
    {}

Hal3APolicyOutput Hal3APolicy::GetPolicy(
    const mtk_3a_param& r_3a_param,
    const FlashPolicyOutput& r_flash_policy) {
  Hal3APolicyOutput out = {};
  bool is_cap = CheckPolicyCapture(r_3a_param);
  bool is_hqc_cap =
      CheckPolicyHQCapture(r_3a_param, r_flash_policy.main_flash_by_flow);

  out.task_capture_action = MtkTaskAction::kActIdle;
  if (is_hqc_cap) {
    out.capture_type = Mtk3ACapture::kHqcCapture;
    out.task_capture_action = MtkTaskAction::kActStartCapture;
  } else if (is_cap) {
    out.capture_type = Mtk3ACapture::kCapture;
    out.task_capture_action = MtkTaskAction::kActStartCapture;
  } else {
    out.capture_type = Mtk3ACapture::kNoCapture;
  }

  return out;
}

bool Hal3APolicy::CheckPolicyHQCapture(const mtk_3a_param& r_3a_param,
                                       bool main_flash_cap) const {
  bool check_manual_ae = r_3a_param.ae_mode == MTK_CONTROL_AE_MODE_OFF;
  bool check_4cell = (r_3a_param.imgo_type == NSIspTuning::ERawType_Pure) &&
                      r_3a_param.remosaic_enable;
  bool check_is_cap = CheckPolicyCapture(r_3a_param);


  bool result = !r_3a_param.is_seamless_cap &&
               (main_flash_cap ||
                ((!check_manual_ae && check_is_cap) && (check_4cell)) ||
                (r_3a_param.is_hqc && check_is_cap));

  if (check_is_cap || result) {
    HAL_LLSD1("HQC(%d): ae_mode(%d), imgo(%d), remosaic(%d), seamless_cap(%d), "
        "flash(%d), hal_hqc(%d)", result, r_3a_param.ae_mode,
        r_3a_param.imgo_type, r_3a_param.remosaic_enable,
        r_3a_param.is_seamless_cap, main_flash_cap,
        r_3a_param.is_hqc);
  }
  return result;
}

void Hal3APolicy::HandleParam(const Hal3APolicyOutput& r_hal3a_policy,
                              const uint64_t request_id,
                              const uint64_t stt_id,
                              mtk_3a_param& r_3a_param) {
  if (r_hal3a_policy.task_capture_action == kActStartCapture) {
    m_latest_capture_request_id = request_id;
  } else if (m_latest_capture_request_id == stt_id) {
    r_3a_param.is_notify_capture_done = true;
  }
}
