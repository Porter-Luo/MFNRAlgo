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

#ifndef INCLUDE_MTKCAM_CORE_IPC_UTILS_THREAD_H_
#define INCLUDE_MTKCAM_CORE_IPC_UTILS_THREAD_H_

#include <string>
#include <thread>

namespace NSCam {
namespace ipc {

class MessageLoop;

namespace utils {

// A runnable interface that can be invoked by a Thread instance.
class Runnable {
 public:
  virtual void run() = 0;
  virtual ~Runnable() = default;
};  // Runnable

// Thread integrates a std::thread with a customizable Runnable interface.
// NOTE: 1. Full namespace is NSCam::ipc::utils::Thread
//       2. Must specify namespace when using this util
//       3. It is Distinguishable from android::Thread
class Thread {  // Naming reviewed
 public:
  Thread();

  // If runnableOwner is set to true, the Thread instance deletes
  // the runnable instance in the thread's destructor.
  Thread(Runnable* r, bool runnableOwner);
  ~Thread();

  // disallow copy constructor and copy assignment
  Thread(const Thread&) = delete;
  Thread& operator=(const Thread&) = delete;

  // the runnable ownership is transferred into this Thread instance.
  Thread(Thread&&);
  Thread& operator=(Thread&&);

  // Starts a thread of execution.
  void start();

  // Waits for a thread to finish its execution.
  void wait();

  // Get the thread instance of the current thread.
  // @return Returns the thread instance of the current thread.
  static Thread* myThread();

  // Get the MessageLoop instance of the current thread.
  // NOTE: we'd like limit the message loop to be created by a non-main thread.
  // In this way, the main thread has the possibility to communicate with it
  // over non-main thread's message loop. Also, the lifetime of the message loop
  // belongs to thread storage duration.
  // TODO(MTK): remove such limitation to allow the main thread can has its own
  // message loop as well.
  static MessageLoop* myMessageLoop();

  // Get thread identification
  pid_t id() const;

  // Set the current thread's name that is visible in the kernel.
  static void setName(const std::string& name);

 private:
  std::thread mThread;
  Runnable* mRunnable;
  bool mRunnableOwner;

  void run();

  // Pre-processing tasks within a thread of execution.
  void preTask();

  // Post-processing tasks within a thread of execution.
  void postTask();
};  // Thread

}  // namespace utils
}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_UTILS_THREAD_H_
