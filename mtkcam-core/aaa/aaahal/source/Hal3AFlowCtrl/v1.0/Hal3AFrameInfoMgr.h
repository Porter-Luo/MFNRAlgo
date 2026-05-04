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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

/**
 * @file IHal3ACb.h
 * @brief Declarations of Abstraction of 3A Hal Callback Class and Top Data
 * Structures
 */

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HAL3AFRAMEINFOMGR_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HAL3AFRAMEINFOMGR_H_
#define MAXIMUM_BOARD_LEN 8

#include <memory>
#include <vector>
#include <mutex>
#include "Hal3AFrameInfo.h"

using std::shared_ptr;
using std::vector;
using std::array;
using std::unique_ptr;
using mtk::hal3a::mtk_3a_frame_info;
using mtk::hal3a::v1_0::mtk_3a_result;

namespace mtk {
namespace hal3a {
const uint32_t default_board_length = 8;
class Hal3AFrameInfoMgr {
 public:
  explicit Hal3AFrameInfoMgr(const uint32_t sensor_idx);
  ~Hal3AFrameInfoMgr() = default;
  /* no need to declare init(), cuz all the variable can be default
   * whereas uninit() is a must, cuz frame_info has something to do
   * with frame_info_map, we have to guarantee all the frame_info has
   * been released before we destruct FrameInfoMgr correctly.
   */
  void uninit();
  shared_ptr<mtk_3a_frame_info> operator[](const uint64_t request_id);
  shared_ptr<mtk_3a_frame_info> createControl(const uint64_t request_id);
  shared_ptr<mtk_3a_frame_info> getPreviousFrame();
  void setPreviousFrame(const shared_ptr<mtk_3a_frame_info>& frame_info);
  void resize(const uint32_t size);

  mtk_3a_result& get3AResultBuffer();
  void updateLatestFinished(mtk_3a_result& input);
  mtk_3a_result& getLatestFinished();
  bool existLatestFinished();

 private:
  uint32_t m_sensor_index;
  uint32_t board_lens;
  uint32_t mask;

  vector<shared_ptr<mtk_3a_frame_info>> frame_infos;
  array<std::mutex, MAXIMUM_BOARD_LEN> frame_infos_lock;

  array<unique_ptr<mtk_3a_result>, MAXIMUM_BOARD_LEN> m_3a_result_buffer;
  std::atomic<mtk_3a_result*> m_latest_finished;
  std::atomic<uint32_t> m_available_index;

  std::mutex previous_frm_lock;
  std::shared_ptr<mtk_3a_frame_info> previous_in_3a_thread;
};

};  // namespace hal3a
};  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HAL3AFRAMEINFOMGR_H_
