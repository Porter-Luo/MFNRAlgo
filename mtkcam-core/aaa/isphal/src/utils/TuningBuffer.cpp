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

#include <isphalimp/utils/TuningBuffer.h>

#include <mtkcam-interfaces/isphal/Predefines.h>  // ISP_HAL_CC_UNLIKELY

#define LOG_TAG "halisp-TuningBuffer"
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE
#include <Log_util.h>

#include <error.h>      // EINVAL
#include <cstddef>      // size_t
#include <cstdint>      // uint8_t
#include <cstring>      // ::memcmp
#include <memory>       // std::unique_ptr
#include <type_traits>  // std::remove_pointer
#include <utility>      // std::move

namespace mtk {
namespace isphal {

// because std::make_unique are supported since C++14, it's not supported in
// C++11, we decalre the help to achieve it
template <class T>
static inline std::unique_ptr<T[]> make_unique_array(size_t size) {
  return std::unique_ptr<T[]>(new T[size]{}, std::default_delete<T[]>());
}

TuningBuffer::TuningBuffer() : BaseObject(), m_regs(nullptr), m_count(0) {}

TuningBuffer::TuningBuffer(size_t count) : TuningBuffer() {
  if (count <= 0)
    return;
  m_interal_storage = make_unique_array<uint32_t>(count);

  m_regs = m_interal_storage.get();
  m_count = count;
}

TuningBuffer::TuningBuffer(uint32_t* data_chunk,
                           size_t count,
                           OpsFlag ops /* = kUseCopy */)
    : BaseObject(), m_regs(data_chunk), m_count(count) {
  if (count <= 0) {
    m_regs = nullptr;
    return;
  }

  if (ops == kUseCopy) {
    m_interal_storage = make_unique_array<uint32_t>(count);
    m_regs = m_interal_storage.get();

    ::memcpy(m_regs, data_chunk, count * sizeof(uint32_t));
  }
}

TuningBuffer::TuningBuffer(const TuningBuffer& rhs) : TuningBuffer() {
  *this = rhs;
}

TuningBuffer::TuningBuffer(TuningBuffer&& rhs) : TuningBuffer() {
  *this = std::move(rhs);
}

TuningBuffer::~TuningBuffer() {}

TuningBuffer& TuningBuffer::operator=(const TuningBuffer& rhs) {
  if (this == &rhs)
    return *this;
  // if rhs is an empty TuningBuffer
  if (!rhs) {
    *this = TuningBuffer();
    return *this;
  }

  const bool b_same_count = (m_count == rhs.m_count);

  m_count = rhs.m_count;  // update counts

  // check the internal storage of rhs, if exists, need to copy
  if (rhs.m_interal_storage.get()) {
    HAL_LLD1("same count? --> %d", b_same_count);
    // check if it's necessary to reallocate internal storage
    //  1. if count is different, or
    //  2. internal storage is nullptr
    if (!b_same_count || m_interal_storage.get() == nullptr) {
      // reallocate interal storage
      m_interal_storage = make_unique_array<uint32_t>(m_count);
    }

    // copy data
    void* p_dest = static_cast<void*>(m_interal_storage.get());
    const void* p_src = static_cast<const void*>(rhs.m_interal_storage.get());
    ::memcpy(p_dest, p_src, sizeof(uint32_t) * m_count);

    m_regs = m_interal_storage.get();

  } else {
    m_interal_storage = nullptr;  // release internal storage since rhs
                                  // has no internal storage either
    m_regs = rhs.m_regs;
  }
  return *this;
}

TuningBuffer& TuningBuffer::operator=(TuningBuffer&& rhs) {
  if (this == &rhs)
    return *this;
  m_count = rhs.m_count;                   // update counts

  // if internal storage of rhs exists, move it
  if (rhs.m_interal_storage.get()) {
    m_interal_storage = std::move(rhs.m_interal_storage);
    m_regs = m_interal_storage.get();
  } else {
    m_interal_storage = nullptr;  // release internal storage
    m_regs = rhs.m_regs;
  }

  rhs.m_count = 0;
  rhs.m_regs = nullptr;

  return *this;
}

bool TuningBuffer::operator==(const TuningBuffer& rhs) const {
  if (this == &rhs)
    return true;
  // compare register count first
  if (m_count != rhs.m_count)
    return false;
  if (m_count <= 0)
    return true;

  // compare register address first, if the same, returns true.
  if (m_regs == rhs.m_regs)
    return true;

  // compare register memory chunk
  const size_t datasize = m_count * sizeof(uint32_t);
  int result = ::memcmp(m_regs, rhs.m_regs, datasize);

  if (result != 0)
    return false;
  return true;
}

bool TuningBuffer::operator!=(const TuningBuffer& rhs) const {
  return !(*this == rhs);
}

int TuningBuffer::clear(size_t idx /* = 0 */, size_t count /* = 0 */) {
  if (ISP_HAL_CC_UNLIKELY((idx + count) > m_count)) {
    HAL_LLE1("the given maximum count (%zu) is out-of-range (%zu)",
             idx + count, m_count);
    return -EINVAL;
  }

  count = (count == 0) ? m_count - idx : count;

  // clear register data
  void* src = m_regs + idx;
  ::memset(src, 0, count * sizeof(uint32_t));

  return 0;
}

int TuningBuffer::copyData(const TuningBuffer& rhs) {
  if (this == &rhs)
    return 0;
  if (m_count != rhs.m_count)
    return -EINVAL;
  ::memcpy(m_regs, rhs.m_regs, sizeof(uint32_t) * m_count);
  return 0;
}

void TuningBuffer::reset(size_t count /* = 0 */) {
  m_count = count;
  if (count <= 0) {
    m_regs = nullptr;
    m_interal_storage = nullptr;
    return;
  }

  m_interal_storage = make_unique_array<uint32_t>(count);
  m_regs = m_interal_storage.get();
}

void TuningBuffer::setChunk(size_t index, size_t count, const uint32_t* data) {
  if (ISP_HAL_CC_UNLIKELY((index + count) > m_count)) {
    HAL_LLE1("the given maximum count (%zu) is out-of-range (%zu)",
             index + count, m_count);

    return;
  }
  // copy register data
  const void* p_src = static_cast<const void*>(data);
  void* p_dest = static_cast<void*>(m_regs + index);
  const size_t datasize = sizeof(uint32_t) * count;
  ::memcpy(p_dest, p_src, datasize);
}

void TuningBuffer::set(size_t index, uint32_t value) {
  if (ISP_HAL_CC_UNLIKELY(index + 1 > m_count)) {
    HAL_LLE1("the given index(%zu) is out of range(%zu)", index,
             m_count <= 0 ? 0 : m_count - 1);
    return;
  }

  m_regs[index] = value;               // update value
}

uint32_t TuningBuffer::get(size_t index) const {
  if (ISP_HAL_CC_UNLIKELY(index + 1 > m_count)) {
    HAL_LLE1("the given index(%zu) is out of range(%zu)", index,
             m_count <= 0 ? 0 : m_count - 1);
    return 0;
  }

  return m_regs[index];
}

int TuningBuffer::getChunk(size_t index, size_t count, uint32_t* target) const {
  if (ISP_HAL_CC_UNLIKELY((index + count) > m_count)) {
    HAL_LLE1("the given maximum count (%zu) is out-of-range (%zu)",
             index + count, m_count);
    return -EINVAL;
  }

  const void* p_src = static_cast<const void*>(m_regs + index);
  void* p_dest = static_cast<void*>(target);
  const size_t datasize = count * sizeof(uint32_t);
  ::memcpy(p_dest, p_src, datasize);
  return 0;
}

bool TuningBuffer::isEmpty() const {
  return !(*this);
}

bool TuningBuffer::hasStorage() const {
  return m_interal_storage.get() != nullptr;
}

uint32_t* TuningBuffer::getData() {
  return m_regs;
}

const uint32_t* TuningBuffer::getData() const {
  return m_regs;
}

size_t TuningBuffer::getCount() const {
  return m_count;
}

};  // namespace isphal
};  // namespace mtk
