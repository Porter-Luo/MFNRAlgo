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

#define LOG_TAG "AePolicy"

#include <aaa_hal/aaa_hal_def.h>
#include <aaa_hal_policy/AePolicy.h>
#include <common/include/3a_hal_log.h>

using mtk::hal3a::v1_0::mtk_3a_param;

AePolicy::AePolicy(uint32_t sensor_idx)
    : m_sensor_index(sensor_idx) {
    }

void AePolicy::handleRequest(mtk_3a_param* output_param) {
    if (output_param) {
      // manual ev control
      int32_t& frame_count = output_param->manual_ev_ctrl.frame_count;
      int32_t& frame_index = output_param->manual_ev_ctrl.frame_index;
      float& ev_step = output_param->manual_ev_ctrl.ev_step;
      float& ev_begin = output_param->manual_ev_ctrl.ev_begin;
      uint8_t& ae_lock = output_param->manual_ev_ctrl.ae_lock;
      if (frame_count) {
        if (ev_step) {
          output_param->ae_exp_index = (ev_begin / ev_step) + frame_index;
          output_param->ae_exp_step = ev_step;
        }
        output_param->ae_lock = ae_lock;
      } else {
        // hal evc control
        int32_t& ae_app_exp_index = output_param->ae_exp_index;
        int32_t& ae_hal_exp_index = output_param->ae_hal_exp_index;
        ae_app_exp_index = ae_app_exp_index + ae_hal_exp_index;
      }
    }
}

bool AePolicy::handlePadSetting(uint8_t ae_mode,
                        int64_t sensor_exposure, int32_t sensor_sensitivity,
                        const mtk_3a_result& r_3a_result,
                        mtk_sensor_driver_control& sensor_setting) {
    if (ae_mode == MTK_CONTROL_AE_MODE_OFF) {
      if (sensor_exposure > 500000000 && sensor_sensitivity > 0) {
        sensor_setting.exposure.table[AE_EXP_MODE_NE_T].exposure_line =
          r_3a_result.ae_result.padding_sensor_line;
        sensor_setting.exposure.table[AE_EXP_MODE_NE_T].exposure_ns =
          r_3a_result.ae_result.padding_sensor_exp;
        HAL_LLSI1("Modify setting exp_line(%lu), exposure_ns(%lu)",
                  sensor_setting.exposure.table[AE_EXP_MODE_NE_T].exposure_line,
                  sensor_setting.exposure.table[AE_EXP_MODE_NE_T].exposure_ns);
        return true;
      }
    }
    return false;
}
