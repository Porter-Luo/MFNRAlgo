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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HAL3AFRAMEINFO_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HAL3AFRAMEINFO_H_

#include <mtkcam-core/aaahal/aaa_hal/aaa_hal_def.h>
#include <mtkcam-halif/include/mtkcam-halif/utils/aaa/aaa_data.h>

// std lib
#include <semaphore.h>
#include <memory>
#include <mutex>
#include <vector>
#include <atomic>

#include "aaa_hal_policy/PolicyStruct.h"

using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_request;
using mtk::hal3a::v1_0::mtk_af_request;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_lens_result;
using mtk::hal3a::v1_0::mtk_3a_key_result;
using mtk::hal3a::v1_0::mtk_setting_result;
using NSCam::camsys::pipemgr::isp7::mtk_flash_driver_control;
using NSCam::camsys::pipemgr::isp7::mtk_sensor_driver_control;
using mcam::Utils::Private3AInfo;
using std::mutex;

namespace mtk {
namespace hal3a {

struct mtk_hal3a_setting_obj {
  mtk_cam_uapi_meta_raw_stats_cfg raw_meta;
  mtk_sensor_driver_control sensor_setting;
  mtk_flash_driver_control flash_setting;
};

struct mtk_3a_frame_info {
  std::mutex mutex_Lock;
  std::mutex policy_lock;
  uint64_t request_id;

  /* If 3A calculation time is too long, we provide the output of previous frame
   * to MW. And we record request id of previous frame to result id.
   */
  uint64_t stats_number_3a;
  uint64_t stats_number_af;
  sem_t sem_3a_done;
  bool critical_frame;
  bool is_hqc;
  bool critical_frame_without_enque;

  bool is_comm_data_updated_in_stt_stage;
  std::atomic<uint32_t> due_checker;
  std::atomic<int32_t> avoid_enq;
  bool is_early_call_back = false;
  bool start_calculation = false;
  // Input of 3A param
  mtk_3a_param r_3a_param;

  // Input of 3A calculation
  // v1_0::mtk_hal3a_stt_info stt_info;
  // v1_0::mtk_hal3a_stt_info::afo_buf afo;
  Hal3APolicyOutput hal3a_policy;
  FlashCtrlPolicyOutput flash_ctrl_policy;
  mtk_3a_request r_3a_calc;
  mtk_af_request r_af_calc;

  // count of padding frame
  int32_t padding_frame_count;
  // Output of 3A calculation
  // mtk_hal3a_metaset r_hal3a_metaset;
  mtk_3a_key_result r_3a_key_result;
  mtk_setting_result r_setting_result;
  mtk_lens_result r_af_result;
  // Custom Result
  Private3AInfo custom_3a_result;

  explicit mtk_3a_frame_info(uint64_t _request_id)
    : request_id(_request_id),
      stats_number_3a(0xffffffffffffffff),
      stats_number_af(0xffffffffffffffff),
      critical_frame(false),
      is_hqc(false),
      critical_frame_without_enque(false),
      is_comm_data_updated_in_stt_stage(0),
      due_checker(0),
      avoid_enq(0),
      r_3a_param(),
      hal3a_policy(),
      flash_ctrl_policy(),
      r_3a_calc(),
      r_af_calc(),
      padding_frame_count(0),
      r_setting_result(),
      r_af_result(),
      custom_3a_result() {
        int ret = sem_init(&sem_3a_done, 0, 0);
      }

  mtk_3a_frame_info(const mtk_3a_frame_info& rhs) = delete;
};
};  // namespace hal3a
};  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HAL3AFRAMEINFO_H_
