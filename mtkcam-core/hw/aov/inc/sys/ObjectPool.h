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

#ifndef HW_AOV_INC_SYS_OBJECTPOOL_H_
#define HW_AOV_INC_SYS_OBJECTPOOL_H_

#include <deque>
#include <cassert>
#include <utility>
#include <atomic>

#include "SystemLog.h"

template<typename T>
class ObjectPool {
 public:
  ObjectPool()
    : lock_() {}

  ObjectPool(const ObjectPool &) = delete;

  ObjectPool(ObjectPool&&) = delete;

  ObjectPool& operator=(const ObjectPool&) = delete;

  ObjectPool& operator=(ObjectPool&&) = delete;

  ~ObjectPool() {
    while (!pool_.empty()) {
      ::operator delete(pool_.front());
      pool_.pop_front();
    }
  }

  void* allocate(size_t size) {
    assert(sizeof(T) <= size);

    void* place;

    while (lock_.test_and_set(std::memory_order_acquire)) {}

    if (!pool_.empty()) {
      place = static_cast<void*>(pool_.front());
      pool_.pop_front();
      lock_.clear(std::memory_order_release);
    } else {
      lock_.clear(std::memory_order_release);
      place = ::operator new(size);
      if (place == nullptr) {
        LOG_ERR("failed to allocate object");
        return nullptr;
      }
    }

    return place;
  }

  void deAllocate(void* place) {
    while (lock_.test_and_set(std::memory_order_acquire)) {}
    pool_.push_back(static_cast<T*>(place));
    lock_.clear(std::memory_order_release);
  }

 private:
  std::deque<T*> pool_;
  std::atomic_flag lock_;
};

template<typename T, template<typename = T> class PoolClass = ObjectPool>
class RecycledObject {
 public:
  static void * operator new(size_t size) {
    return pool_.allocate(size);
  }

  static void operator delete(void* object) {
    pool_.deAllocate(object);
  }

 protected:
  RecycledObject() {}

  RecycledObject(const RecycledObject&) {}

  RecycledObject(RecycledObject&&) {}

  RecycledObject& operator=(const RecycledObject&) {}

  RecycledObject& operator=(RecycledObject&&) {}

 private:
  static PoolClass<T> pool_;
};

template<typename T, template<typename> class PoolClass>
PoolClass<T> RecycledObject<T, PoolClass>::pool_;

#endif  // HW_AOV_INC_SYS_OBJECTPOOL_H_
