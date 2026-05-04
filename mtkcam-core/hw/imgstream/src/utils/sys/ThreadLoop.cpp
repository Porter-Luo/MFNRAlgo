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

#define LOG_TAG "imgstream-ThreadLoop"

#include "ThreadLoop.h"

#include <sys/prctl.h>

#include <memory>
#include <string>
#include <thread>
#include <utility>

#include "mtkcam-interfaces/utils/std/common.h"

#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
ThreadLoopHandler::
~ThreadLoopHandler() {
}

ThreadLoopHandler::
ThreadLoopHandler() {
}

std::shared_ptr<ThreadLoopHandler>
ThreadLoopHandler::
make() {
  auto inst = std::make_shared<ThreadLoopHandler>();
  MY_LOGF_IF(inst == nullptr, "make_shared");
  return inst;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ThreadLoopHandler::
setThreadName(std::string name) {
  std::lock_guard<std::mutex> _l(mLock);
  mThreadName = std::move(name);
}

/******************************************************************************
 *
 ******************************************************************************/
void
ThreadLoopHandler::
setThreadPriority(int policy, int priority) {
  std::lock_guard<std::mutex> _l(mLock);
  mThreadPolicy = policy;
  mThreadPriority = priority;
}

/******************************************************************************
 *
 ******************************************************************************/
int
ThreadLoopHandler::run(const std::shared_ptr<IThreadLoop>& loop) {
  IMGS_TRACE_CALL(I_INIT);
  {
    std::lock_guard<std::mutex> _l(mLock);

    if (mRunning) {
      return -ENOSYS;
    }

    mExitPending = false;
    mHoldSelf = shared_from_this();
    mSharedLoop = loop;
    mWeakLoop = loop;
    mRunning = true;

    mThread = std::thread(&_threadLoop, this);
    mThread.detach();
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ThreadLoopHandler::requestExit() {
  IMGS_TRACE_CALL(I_INIT);
  {
    std::lock_guard<std::mutex> _l(mLock);
    mExitPending = true;
    if (auto loop = mWeakLoop.lock()) {
      loop->requestExit();
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int
ThreadLoopHandler::requestExitAndWait() {
  IMGS_TRACE_CALL(I_INIT);
  requestExit();
  {
    std::unique_lock<std::mutex> _l(mLock);

    if (mThread.get_id() == std::this_thread::get_id()) {
      MY_LOGW(
        "deadlock: call this from the same thread!");
      return -EWOULDBLOCK;
    }

    mExitPending = true;
    if (mRunning == true) {
      MY_LOGK("wait exit");
      mThreadExitedCond.wait(_l, [this]{ return mRunning == false; });
    }
  }

  MY_LOGK("-");
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ThreadLoopHandler::exitPending() const {
  std::lock_guard<std::mutex> _l(mLock);
  return mExitPending;
}

/******************************************************************************
 *
 ******************************************************************************/
int
ThreadLoopHandler::_threadLoop(ThisT* user) {
  IMGS_TRACE_CALL(I_INIT);
  ThisT* const self = user;

  std::shared_ptr<ThisT>  shared(self->mHoldSelf);
  std::weak_ptr<ThisT>    weak(shared);
  self->mHoldSelf.reset();

  std::shared_ptr<LoopT>  sharedLoop(self->mSharedLoop);
  std::weak_ptr<LoopT>    weakLoop(sharedLoop);
  self->mSharedLoop.reset();
  MY_LOGF_IF(!sharedLoop, "Bad sharedLoop");

  self->mTid.store(gettid(), std::memory_order_relaxed);

  bool first = true;

  IThreadLoop::ReadyToRun readyToRunData;
  {
    std::lock_guard<std::mutex> _l(self->mLock);

    readyToRunData.threadName = self->mThreadName;
    if (!readyToRunData.threadName.empty()) {
      ::prctl(PR_SET_NAME, readyToRunData.threadName.c_str(), 0, 0, 0);
    }

    readyToRunData.threadPolicy   = self->mThreadPolicy;
    readyToRunData.threadPriority = self->mThreadPriority;
    if (INT32_MIN != readyToRunData.threadPolicy &&
        INT32_MIN != readyToRunData.threadPriority) {
      NSCam::Utils::setThreadPriority(readyToRunData.threadPolicy,
                                      readyToRunData.threadPriority);
    }
  }

  do {
    bool result;
    if (first) {
      first = false;
      int status = sharedLoop->readyToRun(readyToRunData);
      result = (status == 0);

      if (result && !self->exitPending()) {
        result = sharedLoop->threadLoop();
      }
    } else {
      result = sharedLoop->threadLoop();
    }

    // establish a scope for mLock
    {
      std::lock_guard<std::mutex> _l(self->mLock);
      if (result == false || self->mExitPending) {
        self->mExitPending = true;
        self->mRunning = false;
        self->mThread = std::thread();
        // note that interested observers blocked in requestExitAndWait are
        // awoken by broadcast, but blocked on mLock until break exits scope
        self->mThreadExitedCond.notify_all();
        break;
      }
    }

    // Release our shared reference, to let a chance to the thread to die
    // a peaceful death. And immediately, re-acquire a shared reference
    // for the next loop.
    shared.reset();
    shared = weak.lock();
    sharedLoop.reset();
    sharedLoop = weakLoop.lock();
  } while (shared != nullptr && sharedLoop != nullptr);

  MY_LOGK("- %p", self);
  return 0;
}

};  // namespace NSImgStream
};  // namespace NSCam
