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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_HAL3APOLICY_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_HAL3APOLICY_H_

#include  <optional>

#include <aaa_hal/aaa_hal_def.h>
#include "aaa_hal_policy/PolicyStruct.h"

using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;

class Hal3APolicy {
 public:
  explicit Hal3APolicy(uint32_t sensor_idx);
  ~Hal3APolicy() {}

  Hal3APolicyOutput GetPolicy(mtk_3a_param const& r_3a_param,
                              const FlashPolicyOutput& r_flash_policy);
  /**
   * @brief Determine the rule for capture
   * @param [in] r_3a_param is the control data from metadata.
   * @param [out] true : capture flow, false : preview.
   */
  inline bool CheckPolicyCapture(const mtk_3a_param& r_3a_param) const {
    return r_3a_param.capture_intent ==
           MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE;
  }

  /**
   * @brief Determine the rule for high quality capture
   * @param [in] r_3a_param is the control data from metadata.
   * @param [in] main_flash is the on/off state of main flash.
   * @param [out] true : high quality capture, false : normal capture.
   */
  bool CheckPolicyHQCapture(const mtk_3a_param& r_3a_param,
                            bool main_flash_cap) const;

  void HandleParam(const Hal3APolicyOutput& r_hal3a_policy,
                                const uint64_t request_id,
                                const uint64_t stt_id,
                                mtk_3a_param& r_3a_param);
  inline void Reset() {
    m_latest_capture_request_id = 0;
  }

 protected:
  uint32_t m_sensor_index;
  uint64_t m_latest_capture_request_id;
};

#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_AAA_HAL_POLICY_HAL3APOLICY_H_
