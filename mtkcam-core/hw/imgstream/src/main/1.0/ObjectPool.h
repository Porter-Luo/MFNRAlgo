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
/* MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef HW_IMGSTREAM_SRC_MAIN_1_0_OBJECTPOOL_H_
#define HW_IMGSTREAM_SRC_MAIN_1_0_OBJECTPOOL_H_

#include <atomic>
#include <cassert>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ImgS-CountingSemaphore.h"


namespace NSCam {
namespace NSImgStream {
namespace Lockfree {


/******************************************************************************
 *
 ******************************************************************************/
struct ObjectData {
  /**
   * @var poolIndex A constant pool index.
   * @var useCount The use count.
   *          = 0: This resource is free and available.
   *          > 0: This resource is in use.
   *      An acquirer needs to occupy this field before updating data.
   * @var data A pointer to a user-defined private data.
   */
  uint32_t              index = 0;
  std::atomic_int32_t   useCount{0};
  std::shared_ptr<void> data;
};

static inline std::string toString(const ObjectData& o) {
  std::ostringstream oss;
  oss << '{';
  oss << " .index=" << o.index;
  oss << " .useCount=" << o.useCount.load(std::memory_order_relaxed);
  oss << " }";
  return oss.str();
}


/******************************************************************************
 *
 ******************************************************************************/
class ObjectPool {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  explicit      ObjectPool(uint32_t initPoolSize);

 public:
  inline auto   getTotalCount() const -> uint32_t { return mInitPoolSize; }
  inline int    getInuseCount() const { return mInitPoolSize - getFreeCount(); }
  int           getFreeCount() const { return mFreeCount.count(); }
  inline auto   getNextTryIndex() const -> uint32_t {
                  return mNextTryIndex.load(std::memory_order_relaxed);
                }

  inline auto   mapToPoolIndex(uint32_t n) -> uint32_t {
                  return (n & (mInitPoolSize - 1));
                }

 public:
  using OnLastUseT = std::function<void()>;

  /**
   * Acquire one object from pool.
  */
  ObjectData*   acquireObject(int32_t newUseCount);

  /**
   * Force to release object to pool.
   */
  int32_t       releaseObject(ObjectData* obj, OnLastUseT onLastUse = nullptr);

  /**
   * Given an object which has been acquired before, increment or decrement
   * its use count. The last decrement will release the object to pool.
   */
//  int32_t       incrementUse(ObjectData* obj);
  int32_t       decrementUse(ObjectData* obj, OnLastUseT onLastUse = nullptr);

 public:
  ObjectData*   at(uint32_t poolIndex) { return &mArray[poolIndex]; }

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  const uint32_t                mInitPoolSize;  // An array size.
  std::unique_ptr<ObjectData[]> mArray;         // An array.
  mutable CountingSemaphore     mFreeCount;
  std::atomic_uint32_t          mNextTryIndex{0};
};


};  // namespace Lockfree
};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_MAIN_1_0_OBJECTPOOL_H_
