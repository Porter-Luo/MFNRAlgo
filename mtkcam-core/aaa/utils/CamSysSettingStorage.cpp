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
#define LOG_TAG "CamSysSettingStorage"

#include "mtkcam-core/aaa/utils/CamSysSettingStorage.h"

#include <common/include/3a_hal_log.h>
#include <common/include/Property.h>
#include <map>
#include <memory>
//
using mtk::hal3a::ICamSysSettingStorage;
using mtk::hal3a::CamSysSettingStorage;
using std::lock_guard;
using std::mutex;

#define MY_INST_T std::map<uint32_t, std::shared_ptr<CamSysSettingStorage>>
static MY_INST_T gMultiton;
static mutex g_multiton_lock = {};
static uint32_t g_debug_log = 0;

std::shared_ptr<ICamSysSettingStorage>
ICamSysSettingStorage::GetInstance(const uint32_t sensor_idx) {
  lock_guard<mutex> lock(g_multiton_lock);
  auto iter = gMultiton.find(sensor_idx);
  if (iter != gMultiton.end()) {
    return iter->second;
  } else {
    gMultiton[sensor_idx] = std::make_shared<CamSysSettingStorage>(sensor_idx);
    return gMultiton[sensor_idx];
  }
}

CamSysSettingStorage::CamSysSettingStorage(uint32_t sensor_idx)
    : m_sensor_index(sensor_idx) {}

void CamSysSettingStorage::SetUp() {
  lock_guard<mutex> lock(m_life_lock);
  if (m_stage != kNone) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage);
    return;
  }

  GET_PROP("vendor.debug.hal3actrl.enable", g_debug_log, 0);
  v_ring_buffer.resize(kBufferSize);

  m_stage = kSetUp;
}

void CamSysSettingStorage::TearDown() {
  lock_guard<mutex> lock(m_life_lock);
  if (m_stage != kSetUp) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage);
    return;
  }

  CAM_ULOGM_ASSERT(!m_is_writing,
      "[%s][idx(%u)] Cannot write buffer when TearDown",
          __FUNCTION__, m_sensor_index);
  CAM_ULOGM_ASSERT(!m_is_writing,
      "[%s][idx(%u)] Cannot read buffer when TearDown",
          __FUNCTION__, m_sensor_index);

  write_idx.idx = 0;
  m_has_buffer_to_read = false;
  v_ring_buffer.clear();

  m_stage = kNone;
}

void CamSysSettingStorage::Write(
    std::function<void(CamSysSetting& setting)> func) {
  {
    lock_guard<mutex> lock(m_life_lock);
    if (m_stage != kSetUp) {
      HAL_LLSW0("stage(%d) is not allowed !", m_stage);
      return;
    }
    m_is_writing = true;
  }
  CAM_ULOGM_ASSERT(v_ring_buffer.size() > 1,
      "[%s][idx(%u)] Invalid ring buffer size(%zu), must be larger than 1",
      __FUNCTION__, m_sensor_index, v_ring_buffer.size());

  CamSysSetting_t& buf = v_ring_buffer[write_idx.idx];
  HAL_LLSD2_IF(g_debug_log, "buf(%p) write_idx(%d), buffer_size(%zu)",
      &(buf), write_idx.idx, v_ring_buffer.size());

  func(buf.setting);

  // Change index of write
  {
    lock_guard<mutex> lock(write_idx.lock);
    buf.request_id = buf.setting.request_id;
    buf.is_valid = true;
    write_idx.idx = (write_idx.idx + 1) % v_ring_buffer.size();
    m_has_buffer_to_read = true;
  }
  m_is_writing = false;
}

void CamSysSettingStorage::Read(const uint64_t request_id,
    bool need_sync, uint8_t prev_step,
    std::function<void(const CamSysSetting& setting)> func) const {
  {
    lock_guard<mutex> lock(m_life_lock);
    if (m_stage != kSetUp) {
      HAL_LLSW0("stage(%d) is not allowed !", m_stage);
      return;
    }
    m_is_reading = true;
  }

  // Read buffer base on write index
  {
    lock_guard<mutex> lock(write_idx.lock);
    if (!(m_has_buffer_to_read && v_ring_buffer.size() > 1 &&
          prev_step < v_ring_buffer.size())) {
      HAL_LLSW1("request_id(#%lx) need_sync(%d) prev_step(%d) write_idx(%d), "
          "buffer_size(%zu)", request_id, need_sync, prev_step, write_idx.idx,
          v_ring_buffer.size());
      for (int i=0; i < v_ring_buffer.size(); ++i) {
        HAL_LLSW1("v_ring_buffer: i(%d), request_id(#%lx)",
            i, v_ring_buffer[i].request_id);
      }
    }
    if (g_debug_log) {
      HAL_LLSD1("(%p) request_id(#%lx) "
          "need_sync(%d) prev_step(%d) write_idx(%d), buffer_size(%zu)",
          &(v_ring_buffer[write_idx.idx]), request_id,
          need_sync, prev_step, write_idx.idx, v_ring_buffer.size());
      for (int i = 0; i < v_ring_buffer.size(); i++) {
        HAL_LLSD1("i(%d) v_ring_buffer.size(%zu) id(#%lx) ",
        i, v_ring_buffer.size(), v_ring_buffer[i].request_id);
      }
    }

    CAM_ULOGM_ASSERT(m_has_buffer_to_read,
        "[%s][idx(%u)] Cannot read before write", __FUNCTION__, m_sensor_index);
    CAM_ULOGM_ASSERT(v_ring_buffer.size() > 1,
        "[%s][idx(%u)] Invalid ring buffer size(%zu), must be larger than 1"
        , __FUNCTION__, m_sensor_index, v_ring_buffer.size());
    CAM_ULOGM_ASSERT(prev_step < v_ring_buffer.size(),
        "[%s][idx(%u)] Previous step(%d) cannot >= buffer size(%zu)",
        __FUNCTION__, m_sensor_index, prev_step, v_ring_buffer.size());

    int8_t latest_read_idx =
        (write_idx.idx - 1 + v_ring_buffer.size()) % v_ring_buffer.size();
    CAM_ULOGM_ASSERT(v_ring_buffer[latest_read_idx].is_valid,
        "[%s][idx(%u)] No valid setting can be read, latest_read_idx(%d), "
        "buffer_size(%zu)", __FUNCTION__, m_sensor_index, latest_read_idx,
        v_ring_buffer.size());

    int8_t idx = 0;
    // Try to take setting by request id
    bool is_found = false;
    for (int i=0; i < v_ring_buffer.size(); ++i) {
      idx = (write_idx.idx + 1 + i) % v_ring_buffer.size();
      if (v_ring_buffer[idx].request_id == request_id) {
        is_found = true;
        break;
      }
    }

    if (need_sync) {
      CAM_ULOGM_ASSERT(is_found,
          "[%s][idx(%u)] request_id(%#lx) was not found", __FUNCTION__,
          m_sensor_index, request_id);
      idx = (idx - prev_step + v_ring_buffer.size()) % v_ring_buffer.size();
      CAM_ULOGM_ASSERT(v_ring_buffer[idx].is_valid,
          "[%s][idx(%u)] request_id(%#lx) with prev_step(%d) was not found",
          __FUNCTION__, m_sensor_index, request_id, prev_step);
    } else {
      if (!is_found) {
        // Use latest read idx to instead
        idx = latest_read_idx;
        HAL_LLSW1("request_id(#%lx) was not found, use latest to instead, "
            "idx(%d) request_id(#%lx)",
            request_id, idx, v_ring_buffer[idx].request_id);
      } else {
        // Read idx with prev_step
        idx = (idx - prev_step + v_ring_buffer.size()) % v_ring_buffer.size();
        if (!v_ring_buffer[idx].is_valid) {
          idx = latest_read_idx;
          HAL_LLSW1("request_id(#%lx) with prev_step(%d) was not found, use "
              "latest to instead, idx(%d) request_id(#%lx)", request_id,
              prev_step, idx, v_ring_buffer[idx].request_id);
        }
      }
    }

    CAM_ULOGM_ASSERT(idx != write_idx.idx,
        "[%s][idx(%u)] Read_idx(%d) cannot equal to write_idx ", __FUNCTION__,
        m_sensor_index, idx);
    CAM_ULOGM_ASSERT(v_ring_buffer[idx].is_valid,
        "[%s][idx(%u)] Setting buffer is invalid, Read_idx(%d) ", __FUNCTION__,
        m_sensor_index, idx);

    func(v_ring_buffer[idx].setting);
  }
  m_is_reading = false;
}

bool CamSysSettingStorage::HasBufferToRead() const {
  return m_has_buffer_to_read;
}
