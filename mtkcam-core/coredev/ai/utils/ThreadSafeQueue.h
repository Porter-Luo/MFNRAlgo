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
/* MediaTek Inc. (C) 2023. All rights reserved.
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

#pragma once

#ifndef COREDEV_AI_UTILS_THREADSAFEQUEUE_H_
#define COREDEV_AI_UTILS_THREADSAFEQUEUE_H_

#include <coredev/ai/utils/macros.h>

// C system header
#include <optional>

// C++ system header
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <type_traits>
#include <utility>

namespace NSCam {
namespace v3 {
namespace CoreDev {
namespace model {

template <class T>
class ThreadSafeQueue {
 public:
  using QueueImpl = std::deque<T>;
  ThreadSafeQueue() = default;
  T Pop() {
    std::unique_lock<std::mutex> guard(mMutex);
    while (mQueue.empty()) {
        mCV.wait(guard);
    }
    auto t = std::move(mQueue.front());
    mQueue.pop_front();
    return t;
  }

  std::optional<T> TryPop(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> guard(mMutex);
    if (!mCV.wait_for(guard, timeout, [this] { return !mQueue.empty(); })) {
        return {};
    }
    auto t = std::move(mQueue.front());
    mQueue.pop_front();
    return t;
  }

  std::optional<T> Peek() {
    std::unique_lock<std::mutex> guard(mMutex);
    if (mQueue.empty()) {
        return {};
    }
    return mQueue.front();
  }

/*
//  #include <android-base/thread_annotations.h>
    QueueImpl PopAll() REQUIRES(mMutex) {
        std::unique_lock<std::mutex> guard(mMutex);
        while (mQueue.empty()) {
            mCV.wait(guard);
        }
        return std::move(mQueue);
    }
*/
  template <typename U>
  bool Push(U&& u) {
    static_assert(std::is_assignable_v<T&, decltype(u)>);
    std::lock_guard<std::mutex> guard(mMutex);
    mQueue.push_back(std::forward<U>(u));
    mCV.notify_one();
    return true;
  }

  bool IsEmpty() {
    std::lock_guard<std::mutex> guard(mMutex);
    return mQueue.empty();
  }

  uint32_t Size() {
    std::lock_guard<std::mutex> guard(mMutex);
    return mQueue.size();
  }

  void Clear() {
    std::lock_guard<std::mutex> guard(mMutex);
    mQueue.clear();
  }

 private:
  std::mutex mMutex;
  std::condition_variable mCV;
  QueueImpl mQueue;

 private:
  DISALLOW_COPY_AND_ASSIGN(ThreadSafeQueue);
};

};      // namespace model
};      // namespace CoreDev
};      // namespace v3
};      // namespace NSCam
#endif  // COREDEV_AI_UTILS_THREADSAFEQUEUE_H_
