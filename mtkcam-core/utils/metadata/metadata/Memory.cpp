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

/******************************************************************************
 *
 ******************************************************************************/
// enable this macro can debug if any user double free metadata instance, but
// may decrease performance.
#define LOG_TAG "Metadata2/Memory"

#include <stdio.h>
#include <stdlib.h>

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>
#include <utility>
#include <algorithm>

#include "mtkcam-interfaces/utils/metadata/mtk_metadata_types.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/std/StlUtils.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#define MTKCAM_METADATA_RECYCLE 1

#if MTKCAM_METADATA_RECYCLE
namespace NSCam {

void IMetadata::Memory::MemorySlot::push(IMetadata::BasicDataSP&& buffer) {
  if (__builtin_expect(bufferQueue.size() < MAXIMUM_QUEUE_SIZE, 1)) {
    std::lock_guard<std::mutex> lk(mLock);
    bufferQueue.emplace_back(std::move(buffer));
  }
}

IMetadata::BasicDataSP IMetadata::Memory::MemorySlot::pop() {
  IMetadata::BasicDataSP result;
  {
    std::lock_guard<std::mutex> lk(mLock);
    if (__builtin_expect(!bufferQueue.empty(), 1)) {
      result = std::move(bufferQueue.back());
      bufferQueue.pop_back();
    }
  }

  return result;
}

inline std::array<int, 3>
IMetadata::Memory::BufferAllocator::findPositionAndSize(size_t size) {
  std::array<int, 3> result = {0};
  for (uint32_t i = 0; i < NUMBER_OF_ROW; ++i)
    if (size <= sizeTable[i][0]) {
      result[0] = i;
      result[1] = (sizeTable[i][0] - size) / sizeTable[i][1];
      result[2] = sizeTable[i][0] - result[1] * sizeTable[i][1];
      break;
    }
  return result;
}

int32_t IMetadata::Memory::BufferAllocator::memoryDosage() {
  int32_t result = 0;
  for (uint32_t i = 0; i < NUMBER_OF_ROW; ++i) {
    for (uint32_t j = 0; j < NUMBER_OF_COLUMN; ++j) {
      result += mSlots[i][j].size() * (sizeTable[i][0] - sizeTable[i][1] * j);
    }
  }
  return result;
}

inline IMetadata::BasicDataSP
IMetadata::Memory::BufferAllocator::allocateBasicData(size_t size,
                                                      size_t reserveSize) {
  auto mem = std::make_shared<BasicData>();
  mem->reserve(reserveSize);
  NSCam::vectorFastResize<uint8_t>(size, *mem);
  return mem;
}

IMetadata::BasicDataSP
IMetadata::Memory::BufferAllocator::allocate(size_t size) {
  if (size < minimum_slot_size || size > maximum_slot_size)
    return allocateBasicData(size, size);

  std::array<int, 3> posAndSize = findPositionAndSize(size);

  IMetadata::BasicDataSP result = mSlots[posAndSize[0]][posAndSize[1]].pop();
  if (__builtin_expect(result == nullptr, 0))
    return allocateBasicData(size, posAndSize[2]);

  NSCam::vectorFastResize<uint8_t>(size, *result);
  return result;
}

void
IMetadata::Memory::BufferAllocator::recycle(IMetadata::BasicDataSP&& data) {
  if (data == nullptr || data.use_count() > 1) return;

  const size_t size = data->capacity();
  if (size < minimum_slot_size || size > maximum_slot_size) return;

  std::array<int, 3> posAndSize = findPositionAndSize(size);
  mSlots[posAndSize[0]][posAndSize[1]].push(std::move(data));
}

inline IMetadata::BasicDataSP
IMetadata::Memory::BufferAllocator::cloneBasicDataSP(
                   const IMetadata::BasicDataSP& data) {
  auto result = allocate(data->size());
  memcpy(result->data(), data->data(), data->size());
  return result;
}
}  // namespace NSCam
#endif

#ifdef MTKCAM_METADATA_V2
namespace NSCam {
/******************************************************************************
 * IMetadata::Memory constructor/destructor
 ******************************************************************************/
IMetadata::Memory::Memory() {
  TRACE_FUNC("Memory()");
}

IMetadata::Memory::Memory(const BasicDataSP& src) {
  TRACE_FUNC("Memory(BasicDataSP)");
  mDataSP = src;  // reuse other's data
#ifdef MEMORY_DEBUG
  mDataSP = mDataSP ? std::make_shared<BasicData>(*mDataSP) : nullptr;
#endif
}

IMetadata::Memory::Memory(const void* data, size_t size) {
  TRACE_FUNC("Memory(%p, size %d)", data, (int)size);
#if MTKCAM_METADATA_RECYCLE
  if (data != nullptr && size > 0) {
      mDataSP = sAllocator.allocate(size);
      memcpy(mDataSP->data(), data, size);
  }
#else
  if (data != nullptr && size > 0) {
    mDataSP = std::make_shared<BasicData>();
    mDataSP->insert(mDataSP->end(), reinterpret_cast<const MUINT8*>(data),
                    reinterpret_cast<const MUINT8*>(data) + size);
  }
#endif
}

IMetadata::Memory::Memory(const Memory& other) : Memory(other.getDataSP()) {}
IMetadata::Memory::Memory(Memory&& other) : Memory((const Memory&)other) {}

IMetadata::Memory::~Memory() {
#if MTKCAM_METADATA_RECYCLE
  sAllocator.recycle(std::move(mDataSP));
#endif
}
/******************************************************************************
 * IMetadata::Memory::getDataSP
 *      provide data
 *      become readonly mode
 ******************************************************************************/
const IMetadata::BasicDataSP IMetadata::Memory::getDataSP() const {
#ifdef MEMORY_DEBUG
  return mDataSP ? std::make_shared<BasicData>(*mDataSP) : nullptr;
#endif
  return mDataSP;
}
/******************************************************************************
 * IMetadata::Memory::size()
 ******************************************************************************/
size_t IMetadata::Memory::size() const {
  if (!mDataSP)
    return 0;  // no data
  return mDataSP->size();
}

/******************************************************************************
 * IMetadata::Memory::resize()
 ******************************************************************************/
void IMetadata::Memory::resize(const size_t size) {
#if MTKCAM_METADATA_RECYCLE
  if (!mDataSP) {
    mDataSP = sAllocator.allocate(size);
    memset(mDataSP->data(), 0, size);
  } else if (mDataSP.use_count() > 1 || size > mDataSP->capacity()) {
    auto newData = sAllocator.allocate(size);

    if (size > mDataSP->size()) {
      memcpy(newData->data(), mDataSP->data(), mDataSP->size());
      memset(newData->data() + mDataSP->size(), 0, size - mDataSP->size());
    } else {
      memcpy(newData->data(), mDataSP->data(), size);
    }
    swap(mDataSP, newData);
    sAllocator.recycle(std::move(newData));

  } else {
    mDataSP->resize(size);
  }
#else
  if (!mDataSP)
    mDataSP = std::make_shared<BasicData>();  // create with size
  else if (mDataSP.use_count() > 1)           // clone
    mDataSP = std::make_shared<BasicData>(*mDataSP);

  mDataSP->resize(size);
#endif
}

/******************************************************************************
 * IMetadata::Memory::fastResize()
 ******************************************************************************/
void IMetadata::Memory::fastResize(const size_t size) {
#if MTKCAM_METADATA_RECYCLE
  if (!mDataSP) {
    mDataSP = sAllocator.allocate(size);
  } else if (mDataSP.use_count() > 1 || size > mDataSP->capacity()) {
    auto newData = sAllocator.allocate(size);
    memcpy(newData->data(), mDataSP->data(), std::min(size, mDataSP->size()));

    swap(mDataSP, newData);
    sAllocator.recycle(std::move(newData));

  } else {
    NSCam::vectorFastResize<uint8_t>(size, *mDataSP);
  }
#else
  if (!mDataSP)
    mDataSP = std::make_shared<BasicData>();  // create with size
  else if (mDataSP.use_count() > 1)           // clone
    mDataSP = std::make_shared<BasicData>(*mDataSP);

  // use helper to resize vector<uint8_t> without default-inserted allocator.
  NSCam::vectorFastResize<uint8_t>(size, *mDataSP);
#endif
}

/******************************************************************************
 * IMetadata::Memory::append()
 ******************************************************************************/
size_t IMetadata::Memory::append(const Memory& other) {
  auto srcSP = other.getDataSP();  // query other's data and make it readonly
  if (!mDataSP) {     // default is no data
    mDataSP = srcSP;  // use read only mode to share with others
#ifdef MEMORY_DEBUG
    mDataSP = mDataSP ? std::make_shared<BasicData>(*mDataSP) : nullptr;
#endif
    return mDataSP->size();
  } else {
#if MTKCAM_METADATA_RECYCLE
    const size_t currSize = mDataSP->size();
    const size_t otherSize = srcSP->size();
    const size_t totalSize = currSize + otherSize;

    if (mDataSP.use_count() > 1 || totalSize > mDataSP->capacity()) {
      auto newData = sAllocator.allocate(totalSize);
      memcpy(newData->data(), mDataSP->data(), currSize);
      memcpy(newData->data() + currSize, srcSP->data(), otherSize);

      swap(mDataSP, newData);
      sAllocator.recycle(std::move(newData));

    } else {
      NSCam::vectorFastResize<uint8_t>(totalSize, *mDataSP);
      memcpy(mDataSP->data() + currSize, srcSP->data(), otherSize);
    }
    return totalSize;
#else
    if (mDataSP.use_count() > 1)  // clone
      mDataSP = std::make_shared<BasicData>(*mDataSP);

    auto d = mDataSP.get();
    auto os = d->size();
    auto s = srcSP->size();
    NSCam::vectorFastResize<uint8_t>(os + s, *d);
    memcpy(d->data() + os, srcSP->data(), s);
    return os + s;
#endif
  }
}

size_t IMetadata::Memory::appendVector(const Memory& other) {
  return this->append(other);
}

/******************************************************************************
 * IMetadata::Memory::array()
 *      directly read array
 ******************************************************************************/
const uint8_t* IMetadata::Memory::array(size_t& retSize) const {
  if (mDataSP) {
    retSize = mDataSP->size();
    return mDataSP->data();
  }
  retSize = 0;
  return nullptr;
}
const uint8_t* IMetadata::Memory::array() const {
  if (mDataSP)
    return mDataSP->data();
  return nullptr;
}

/******************************************************************************
 * IMetadata::Memory::editArray()
 *      directly modify array
 ******************************************************************************/
uint8_t* IMetadata::Memory::editArray(size_t& retSize) {
  if (mDataSP) {
    if (mDataSP.use_count() > 1)  // clone for write
#if MTKCAM_METADATA_RECYCLE
      mDataSP = sAllocator.cloneBasicDataSP(mDataSP);
#else
      mDataSP = std::make_shared<BasicData>(*mDataSP);
#endif
    retSize = mDataSP->size();
    return mDataSP->data();
  }
  retSize = 0;
  return nullptr;
}
uint8_t* IMetadata::Memory::editArray() {
  if (mDataSP) {
    if (mDataSP.use_count() > 1)  // clone for write
#if MTKCAM_METADATA_RECYCLE
      mDataSP = sAllocator.cloneBasicDataSP(mDataSP);
#else
      mDataSP = std::make_shared<BasicData>(*mDataSP);
#endif
    return mDataSP->data();
  }
  return nullptr;
}

/******************************************************************************
 * IMetadata::Memory::itemAt()
 *      get byte data
 ******************************************************************************/
uint8_t IMetadata::Memory::itemAt(size_t index) const {
  size_t size;
  auto p = array(size);
  if (p && index < size)
    return p[index];
  return 0;
}

/******************************************************************************
 * IMetadata::Memory::clear()
 ******************************************************************************/
void IMetadata::Memory::clear() {
#if MTKCAM_METADATA_RECYCLE
  sAllocator.recycle(std::move(mDataSP));
#endif
  mDataSP = nullptr;
}

/******************************************************************************
 * IMetadata::Memory::operator = ()
 *      assignment operation
 ******************************************************************************/
IMetadata::Memory& IMetadata::Memory::operator=(const Memory& other) {
  if (this != &other) {
#if MTKCAM_METADATA_RECYCLE
    sAllocator.recycle(std::move(mDataSP));
#endif
    mDataSP = other.getDataSP();  // get other's data , make it become readonly
#ifdef MEMORY_DEBUG
    mDataSP = mDataSP ? std::make_shared<BasicData>(*mDataSP) : nullptr;
#endif
  }

  return *this;
}

IMetadata::Memory& IMetadata::Memory::operator=(
    Memory&& other) {  // same implement
  if (this != &other) {
#if MTKCAM_METADATA_RECYCLE
    sAllocator.recycle(std::move(mDataSP));
#endif
    mDataSP = other.getDataSP();  // get other's data , make it become readonly
#ifdef MEMORY_DEBUG
    mDataSP = mDataSP ? std::make_shared<BasicData>(*mDataSP) : nullptr;
#endif
  }
  return *this;
}
/******************************************************************************
 * IMetadata::Memory::operator  compare operation
 ******************************************************************************/
bool IMetadata::Memory::operator==(const Memory& other) const {
  if (this == &other)
    return true;

  auto otherSP =
      other.getDataSP();  // get other's data , make it become readonly

  size_t size1 = 0, size2 = 0;
  if (mDataSP)
    size1 = mDataSP->size();
  if (otherSP)
    size2 = otherSP->size();

  if (size1 != size2)
    return false;  // size different
  if (size1 == 0)
    return true;  // two are 0 length data, maybe nullptr

  return 0 == std::memcmp(reinterpret_cast<void*>(mDataSP->data()),
                          reinterpret_cast<const void*>(otherSP->data()),
                          size1);
}

bool IMetadata::Memory::operator!=(const Memory& other) const {
  return !(this->operator==(other));
}
}  // namespace NSCam
#endif  // MTKCAM_METADATA_V2
