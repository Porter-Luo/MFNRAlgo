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

#define LOG_TAG "ThreadPool"

#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-core/ipc/utils/ThreadPool.h>

#include <functional>
#include <string>
#include <utility>

namespace NSCam {
namespace ipc {
namespace utils {

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

using std::chrono_literals::operator""s;

using ::NSCam::ipc::utils::Thread;

ThreadPool::ThreadPool(std::size_t threadNumber) : mIsExiting(false) {
  // create worker threads
  for (size_t i = 0; i < threadNumber; ++i) {
    Thread t(new ThreadPool::Worker(i, *this), true);
    mWorkerThreads.push_back(std::move(t));
  }

  // launch worker threads
  dispatch();
}

ThreadPool::~ThreadPool() {
  if (!mIsExiting.load(std::memory_order_acquire))
    requestExit();

  for (auto&& thread : mWorkerThreads) {
    thread.wait();
  }

  if (auto spt = mListener.lock()) {
    spt->onThreadPoolExit();
  }
}

void ThreadPool::requestExit() {
  mIsExiting.store(true, std::memory_order_release);
  mTaskQueueCondition.notify_all();
}

void ThreadPool::dispatch() {
  if (mWorkerThreads.size() == 0) {
    CAM_ULOGMW("do nothing since thread number is 0");
    return;
  }

  std::lock_guard<std::mutex> _l(mWorkerThreadsLock);
  for (Thread& thread : mWorkerThreads)
    thread.start();
}

void ThreadPool::Worker::run() {
  // set thread name
  std::string threadName(std::string("ThreadPool-") + std::to_string(mId));
  Thread::setName(threadName);

  while (true) {
    Task myTask;
    {
      std::unique_lock<std::mutex> _l(mPool.mTaskQueueLock);

      // wait for available jobs or exit if requestExit() occur
      while (!mPool.mTaskQueueCondition.wait_for(_l, 10s, [this] {
        return (
            mPool.mIsExiting.load(std::memory_order_relaxed) ||  // timed out
            !mPool.mTaskQueue.empty());
      })) {
        CAM_ULOGMW(
            "timed out, queue size(%zu) isExiting(%s)", mPool.mTaskQueue.size(),
            mPool.mIsExiting.load(std::memory_order_relaxed) ? "yes" : "no");
      }

      CAM_ULOGMI(
          "wake up since queue size(%zu) or isExiting(%s)",
          mPool.mTaskQueue.size(),
          mPool.mIsExiting.load(std::memory_order_relaxed) ? "yes" : "no");


      // retrieve the next job and remove it from the task queue
      if (!mPool.mTaskQueue.empty()) {
        myTask = std::move(mPool.mTaskQueue.front());
        mPool.mTaskQueue.pop();
      } else {
        // reset task to an empty function
        myTask = Task();
      }
    }

    // invoke method
    if (myTask) {
      myTask();
    } else {
      CAM_ULOGMW("thread %zu has no callable method, do nothing", mId);
    }

    if (mPool.mIsExiting.load(std::memory_order_relaxed)) {
      SB_LOGD("thread %zu exit now", mId);
      break;
    }
  }
}

}  // namespace utils
}  // namespace ipc
}  // namespace NSCam
