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

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_THREADLOOP_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_THREADLOOP_H_

#include <stdint.h>

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
class IThreadLoop {
 public:
  virtual       ~IThreadLoop() = default;
                IThreadLoop() = default;

 public:
  // Ask this object's thread to exit. This function is asynchronous, when the
  // function returns the thread might still be running. Of course, this
  // function can be called from a different thread.
  virtual void  requestExit() = 0;

  // Good place to do one-time initializations
  struct ReadyToRun {
    std::string threadName;
    int         threadPolicy = INT32_MIN;
    int         threadPriority = INT32_MIN;
  };
  virtual int   readyToRun(const ReadyToRun& args __unused) {
                  return readyToRun(args.threadName);
                }
  // Good place to do one-time initializations
  virtual int   readyToRun(const std::string& threadName __unused) { return 0; }

  // The thread starts its life here.
  // There are two ways of using the Thread object:
  // 1) loop: if threadLoop() returns true, it will be called again if
  //          requestExit() wasn't called.
  // 2) once: if threadLoop() returns false, the thread will exit upon return.
  virtual bool  threadLoop() = 0;
};


/******************************************************************************
 *
 ******************************************************************************/
/**
 * For example:
 *
 *   struct MyThreadLoop : IThreadLoop {
 *     ...
 *   };
 *   auto h = ThreadLoopHandler::make();
 *   h->run(std::make_shared<MyThreadLoop>());
 *   h->requestExitAndWait();
 */
class ThreadLoopHandler
    : public std::enable_shared_from_this<ThreadLoopHandler> {
 private:
  using ThisT = ThreadLoopHandler;
  using LoopT = IThreadLoop;
  std::thread             mThread;
  std::atomic<int>        mTid{-1};

  std::condition_variable mThreadExitedCond;
  mutable std::mutex      mLock;
  std::string             mThreadName;
  int                     mThreadPolicy = INT32_MIN;
  int                     mThreadPriority = INT32_MIN;
  bool                    mExitPending = false;
  bool                    mRunning = false;

  /**
   * Make sure this instance is alive until starting to run the created thread,
   * no matter whether no one holds this instance or not.
   */
  std::shared_ptr<ThisT>  mHoldSelf;

  std::shared_ptr<LoopT>  mSharedLoop;
  std::weak_ptr<LoopT>    mWeakLoop;

 private:
  static  int   _threadLoop(ThisT* user);

  // exitPending() returns true if requestExit() has been called.
          bool  exitPending() const;

 public:
                ~ThreadLoopHandler();
                ThreadLoopHandler();
  static auto   make() -> std::shared_ptr<ThisT>;

  // Set the thread name.
  // The thread name is a C string, whose length is restricted to 16 characters,
  // including the terminating null byte ('\0').
          void  setThreadName(std::string name);

  // Set the thread policy and priority.
  // policy: The policy of the thread, e.g. SCHED_OTHER, SCHED_FIFO.
  // priority: The priority of the thread.
          void  setThreadPriority(int policy, int priority);

  // Start the thread in threadLoop().
          int   run(const std::shared_ptr<IThreadLoop>& loop);

  // Returns the thread id. Valid only if the thread is running.
  inline  int   getTid() const { return mTid.load(std::memory_order_relaxed); }

  // Ask this object's thread to exit. This function is asynchronous, when the
  // function returns the thread might still be running. Of course, this
  // function can be called from a different thread.
          void  requestExit();

  // Call requestExit() and wait until this object's thread exits.
  // BE VERY CAREFUL of deadlocks. In particular, it would be silly to call
  // this function from this object's thread.
          int   requestExitAndWait();
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_SYS_THREADLOOP_H_
