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

#define LOG_TAG "Thread"

#include <pthread.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-core/ipc/MessageLoop.h>

#include <mtkcam-core/ipc/utils/Thread.h>

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <utility>

namespace NSCam {
namespace ipc {
namespace utils {

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

class ThreadData final {
 public:
  ThreadData();
  ~ThreadData();

  static std::pair<bool, ThreadData*> myData();

 private:
  friend class Thread;

  pid_t mTid;                    // thread ID, assigned per ThreadData ctor
  std::atomic<Thread*> mThread;  // must be defined per thread
  std::atomic<MessageLoop*>
      mMessageLoop;  // message loop associated with the current thread
};                   // class ThreadData

// thread-local data
namespace {
thread_local static std::unique_ptr<ThreadData> sThreadData;
}

// The main thread instance
static Thread mainThread;

ThreadData::ThreadData()
    : mTid(syscall(SYS_gettid)), mThread(nullptr), mMessageLoop(nullptr) {
}

ThreadData::~ThreadData() {
  delete mMessageLoop.load(std::memory_order_acquire);
}

std::pair<bool, ThreadData*> ThreadData::myData() {
  const bool isMainThread = getpid() == syscall(SYS_gettid);

  if (sThreadData)
    return std::make_pair(isMainThread, sThreadData.get());

  // allocation for the main thread at the first call.
  // non-main thread's ThreadData instance is instantiated by Thread::preTask().
  CAM_ULOGM_ASSERT(isMainThread, "only the main thread can reach here.");
  sThreadData = std::move(std::make_unique<ThreadData>());
  sThreadData->mThread = &mainThread;

  return std::make_pair(isMainThread, sThreadData.get());
}

Thread::Thread() : mThread(), mRunnable(nullptr), mRunnableOwner(false) {}

Thread::Thread(Runnable* r, bool runnableOwner)
    : mThread(), mRunnable(r), mRunnableOwner(runnableOwner) {}

Thread::~Thread() {
  wait();

  if (mRunnable && mRunnableOwner)
    delete mRunnable;
}

void Thread::start() {
  mThread = std::thread(&Thread::run, this);
}

void Thread::wait() {
  if (mThread.joinable()) {
    mThread.join();
  }
}

Thread::Thread(Thread&& rhs) {
  // FIXME: add lock while moving
  mRunnable = rhs.mRunnable;
  mRunnableOwner = rhs.mRunnableOwner;

  rhs.mRunnable = nullptr;
  rhs.mRunnableOwner = false;
}

Thread& Thread::operator=(Thread&& rhs) {
  // FIXME: add lock while moving
  mRunnable = rhs.mRunnable;
  mRunnableOwner = rhs.mRunnableOwner;

  rhs.mRunnable = nullptr;
  rhs.mRunnableOwner = false;

  return *this;
}

Thread* Thread::myThread() {
  return ThreadData::myData().second->mThread;
}

MessageLoop* Thread::myMessageLoop() {
  if (getpid() == syscall(SYS_gettid)) {
    CAM_ULOGMW("only non-main thread can reach here.");
    return nullptr;
  }

  ThreadData* threadData = ThreadData::myData().second;
  if (!threadData->mMessageLoop.load(std::memory_order_relaxed)) {
    threadData->mMessageLoop.store(new MessageLoop(),
                                   std::memory_order_release);
  }

  return threadData->mMessageLoop.load(std::memory_order_relaxed);
}

pid_t Thread::id() const {
  return ThreadData::myData().second->mTid;
}

void Thread::setName(const std::string& name) {
  pthread_setname_np(pthread_self(), name.c_str());
}

void Thread::run() {
  // creates thread-local data and maintains its lifetime here
  class ThreadDataGuard {
   public:
    explicit ThreadDataGuard(Thread* thread) : mThread(thread) {
      CAM_ULOGM_ASSERT(mThread, "invalid thread instance");
      mThread->preTask();
    }

    ~ThreadDataGuard() { mThread->postTask(); }

   private:
    Thread* mThread;
  };

  thread_local ThreadDataGuard myThreadData(this);

  SB_LOGD("thread %d", id());

  mRunnable->run();
}

void Thread::preTask() {
  CAM_ULOGM_ASSERT(getpid() != syscall(SYS_gettid),
                   "only non-main thread can reach here.");

  sThreadData = std::move(std::make_unique<ThreadData>());
  sThreadData->mThread = this;
}

void Thread::postTask() {
  CAM_ULOGM_ASSERT(getpid() != syscall(SYS_gettid),
                   "only non-main threa can reach here.");

  sThreadData.reset(nullptr);
}

}  // namespace utils
}  // namespace ipc
}  // namespace NSCam
