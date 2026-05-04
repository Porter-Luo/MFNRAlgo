/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "FrameInfoMgr"

#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/Hal3AFrameInfoMgr.h"
#include <common/include/3a_hal_log.h>
#include <common/include/Property.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <memory>
#include <vector>

using std::make_shared;
using std::make_unique;
using std::vector;
using mtk::hal3a::v1_0::mtk_3a_result;

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

Hal3AFrameInfoMgr::Hal3AFrameInfoMgr(const uint32_t sensor_idx)
  : m_sensor_index(sensor_idx),
    board_lens(default_board_length),
    mask(default_board_length - 1),
    m_available_index(0) {
  frame_infos.resize(board_lens);
}

void Hal3AFrameInfoMgr::uninit() {
  HAL_LLSI1("+");

  for (uint32_t index = 0; index < board_lens; ++index) {
    if (frame_infos[index].use_count() > 1) {
      HAL_LLSI0("release frame %lx while use count > 1",
                 frame_infos[index]->request_id);
    }
    frame_infos[index] = nullptr;
    m_3a_result_buffer[index] = nullptr;
  }

  m_latest_finished.store(nullptr, std::memory_order_relaxed);
  m_available_index.store(0, std::memory_order_relaxed);

  std::lock_guard<std::mutex> lk(previous_frm_lock);
  previous_in_3a_thread = nullptr;
  HAL_LLSD0("- FrameInfoMgr has been uninited!");
}

std::shared_ptr<mtk_3a_frame_info>
Hal3AFrameInfoMgr::operator[](const uint64_t request_id) {
  uint32_t index = (request_id >> 32) & mask;
  std::lock_guard<std::mutex> lock(frame_infos_lock[index]);
  if (__builtin_expect(!frame_infos[index], 0)) return nullptr;

  if (__builtin_expect((frame_infos[index]->request_id >> 32) !=
                       (request_id >> 32), 0)) {
    HAL_LLSW0("Unexpected frameInfo! Current requestID in slot: (%lx),"
              "input requestID: (%lx)", frame_infos[index]->request_id,
              request_id);
    return nullptr;
  }

  return frame_infos[index];
}

std::shared_ptr<mtk_3a_frame_info>
Hal3AFrameInfoMgr::createControl(const uint64_t request_id) {
  uint32_t index = (request_id >> 32) & mask;
  std::shared_ptr<mtk_3a_frame_info> result =
                  make_shared<mtk_3a_frame_info>(request_id);

  std::lock_guard<std::mutex> lock(frame_infos_lock[index]);
  frame_infos[index] = result;

  return result;
}

void Hal3AFrameInfoMgr::resize(const uint32_t size) {
  frame_infos.resize(size);
}

shared_ptr<mtk_3a_frame_info>
Hal3AFrameInfoMgr::getPreviousFrame() {
  std::lock_guard<std::mutex> lk(previous_frm_lock);
  return previous_in_3a_thread;
}

void Hal3AFrameInfoMgr::
setPreviousFrame(const std::shared_ptr<mtk_3a_frame_info>& frame_info) {
  std::lock_guard<std::mutex> lk(previous_frm_lock);
  previous_in_3a_thread = frame_info;
}

mtk_3a_result& Hal3AFrameInfoMgr::get3AResultBuffer() {
  uint32_t index =
           m_available_index.fetch_add(1, std::memory_order_relaxed) & mask;
  if (m_3a_result_buffer[index] == nullptr)
    m_3a_result_buffer[index] = make_unique<mtk_3a_result>();
  return *(m_3a_result_buffer[index].get());
}

void Hal3AFrameInfoMgr::updateLatestFinished(mtk_3a_result& input) {
  m_latest_finished.store(&input, std::memory_order_release);
}

mtk_3a_result& Hal3AFrameInfoMgr::getLatestFinished() {
  if (m_latest_finished.load(std::memory_order_relaxed) == nullptr)
    HAL_LLSE0("There is no latest finished");
  return *(m_latest_finished.load(std::memory_order_acquire));
}

bool Hal3AFrameInfoMgr::existLatestFinished() {
  return m_latest_finished.load(std::memory_order_relaxed) != nullptr;
}

}  // namespace hal3a
}  // namespace mtk
