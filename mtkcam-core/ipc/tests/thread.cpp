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

#define LOG_TAG "thread_test"

#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/MessageLoop.h>
#include <mtkcam-core/ipc/utils/Thread.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <internal/ipc/tests/TestBase.h>

#include <array>
#include <chrono>
#include <memory>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

namespace NSCam {
namespace testing {

using std::chrono_literals::operator""s;
using ::NSCam::ipc::Message;
using ::NSCam::ipc::MessageLoop;
using ::NSCam::ipc::utils::Runnable;
using ::NSCam::ipc::utils::Thread;

/**
 * This test fixture is for testing class Thread.
 */
class ThreadTest : public TestBase {
 public:
  static constexpr std::size_t THREADS = 5;
};  // class ThreadTest

class InputWorker : public Runnable {
 public:
  explicit InputWorker(int id) : mId(id), mThread(nullptr),
    mMessageLoop(nullptr) {}
  ~InputWorker() = default;

  void run() override;
  void setThread(Thread* thread) { mThread = thread; }
  MessageLoop* getMessageLoop() {
    return mMessageLoop.load(std::memory_order_acquire);
  }

 private:
  int mId;
  Thread* mThread;
  std::atomic<MessageLoop*> mMessageLoop;
};

void InputWorker::run() {
  // get thread's message loop and
  // keep the local reference for message loop communication with other thread
  mMessageLoop.store(Thread::myMessageLoop(), std::memory_order_release);

  CAM_ULOGMD(
      "set messageLoop(0x%" PRIxPTR ")",
      reinterpret_cast<intptr_t>(mMessageLoop.load(std::memory_order_relaxed)));

  EXPECT_EQ(mMessageLoop.load(std::memory_order_relaxed),
            Thread::myMessageLoop())
      << "message loop is not the same";

  // start dispatching message
  Thread::myMessageLoop()->dispatchMessages();

  CAM_ULOGMD("Hi, I'm InputWorker: customed id(%d) thread id(%d)", mId,
             mThread->id());
}

TEST_F(ThreadTest, MainThreadMessageLoop) {
  EXPECT_TRUE(!Thread::myMessageLoop())
      << "only non-main thread can own a message loop";
}

TEST_F(ThreadTest, CreateAndRunThread) {
  std::array<Thread, ThreadTest::THREADS> threads;
  std::array<InputWorker*, ThreadTest::THREADS> workers;

  for (int i = 0; i < ThreadTest::THREADS; ++i) {
    // create threads with correspoding runnable instance
    workers[i] = new InputWorker(i);
    Thread t(workers[i], true);
    workers[i]->setThread(&t);
    threads[i] = std::move(t);

    // start threads
    threads[i].start();
  }

  CAM_ULOGMD("(1)");

  for (int i = 0; i < ThreadTest::THREADS; ++i) {
    MessageLoop* messageLoop = nullptr;

    CAM_ULOGMD("(1-1)");

    // For simplicity, we spin here for the creation of message loop per thread.
    do {
      messageLoop = workers[i]->getMessageLoop();
      std::this_thread::yield();
    } while (messageLoop == nullptr);

    CAM_ULOGMD("messageLoop(0x%" PRIxPTR ") (1-2)",
               reinterpret_cast<intptr_t>(messageLoop));

    // enqueue message
    EXPECT_TRUE(messageLoop->messageQueue()->enqueueMessage(
        std::move(std::make_unique<Message>())));

    CAM_ULOGMD("(1-3)");
  }

  CAM_ULOGMD("(2)");

  // wait for 1 second for thread creation and message consumption
  std::this_thread::sleep_for(1s);

  // stop threads
  for (int i = 0; i < ThreadTest::THREADS; ++i) {
    CAM_ULOGMD("request Exit thread(%d) +", i);
    workers[i]->getMessageLoop()->requestExit();
    CAM_ULOGMD("request Exit thread(%d) -", i);
  }

  for (int i = 0; i < ThreadTest::THREADS; ++i) {
    CAM_ULOGMD("wait thread(%d) to exit +", i);
    threads[i].wait();
    CAM_ULOGMD("wait thread(%d) to exit -", i);
  }

  CAM_ULOGMD("(3)");

  // the main thread information
  CAM_ULOGMD("Hi, I'm ThreadInfoMainThread: thread id(%d)",
             Thread::myThread()->id());
}

}  // namespace testing
}  // namespace NSCam
