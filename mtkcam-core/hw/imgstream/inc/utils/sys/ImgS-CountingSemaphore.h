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

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_IMGS_COUNTINGSEMAPHORE_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_IMGS_COUNTINGSEMAPHORE_H_

#include <semaphore.h>

#include <atomic>
#include <cassert>
#include <condition_variable>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>

/**
 * class counting_semaphore is supported since C++20, so we can not use it
 * at the moment (in C++17) and have to implement our own counting semaphore.
 */

namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
#define COUNTINGSEMAPHORE 1
#if COUNTINGSEMAPHORE == 1
class CountingSemaphore {
 private:
  sem_t                   mCount;

 public:
  explicit      CountingSemaphore(std::ptrdiff_t desired) {
                  int res = ::sem_init(&mCount, 0, desired);
                  assert(res == 0);
                }
                ~CountingSemaphore() {
                  ::sem_destroy(&mCount);
                }
  inline void   acquire() {
                  int res = ::sem_wait(&mCount);    // count--
                  assert(res == 0);
                }
  inline void   release(ptrdiff_t update = 1) {
                  for (; update > 0; --update) {
                    int res = ::sem_post(&mCount);  // count++
                    assert(res == 0);
                  }
                }
  inline  int   count() {
                  int count = 0;
                  ::sem_getvalue(&mCount, &count);
                  return count;
                }
};
#endif  // COUNTINGSEMAPHORE == 1


#if COUNTINGSEMAPHORE == 2
class CountingSemaphore {
 private:
  mutable std::mutex      mLock;
  std::condition_variable mCond;
  std::atomic_int32_t     mCount{0};

 public:
  explicit      CountingSemaphore(std::ptrdiff_t desired) :
                    mCount(desired) {
                }
  inline void   acquire() {
                  std::unique_lock lock(mLock);
                  mCond.wait(lock, [&] {
                      return mCount.load(std::memory_order_relaxed) != 0;
                  });
                  mCount.fetch_sub(1, std::memory_order_relaxed);
                }
  inline void   release(ptrdiff_t update = 1) {
                  {
                    std::lock_guard lock(mLock);
                    if (mCount.fetch_add(update, std::memory_order_relaxed) > 0)
                      return;
                  }
                  mCond.notify_all();
                }
  inline  int   count() {
                  std::lock_guard lock(mLock);
                  return mCount.load(std::memory_order_relaxed);
                }
};
#endif  // COUNTINGSEMAPHORE == 2


};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_SYS_IMGS_COUNTINGSEMAPHORE_H_
