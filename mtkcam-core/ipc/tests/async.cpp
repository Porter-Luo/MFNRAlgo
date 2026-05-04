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
#define LOG_TAG "async_test"

#include <stdint.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <list>
#include <memory>
#include <utility>
#include <vector>

#include "internal/ipc/tests/TestBase.h"
#include "mtkcam-core/ca/CameraAlgorithmProxy.h"
#include "mtkcam-core/ca/CameraAlgorithmStub.h"
#include "mtkcam-core/ipc/CBRegistry.h"
#include "mtkcam-core/ipc/CountingSemaphore.h"
#include "mtkcam-core/ipc/Message.h"
#include "mtkcam-core/ipc/MessageTable.h"
#include "mtkcam-core/ipc/MessageLoop.h"
#include "mtkcam-core/ipc/utils/Thread.h"
#include "mtkcam-core/ipc/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

// hint for script to bypass nameing checking
using ::NSCam::ipc::utils::Thread;

namespace NSCam {
namespace testing {

using ::NSCam::ca::CameraAlgorithmRequest;
using ::NSCam::ipc::Message;
using ::NSCam::ipc::CountingSemaphore;
using ::NSCam::ipc::utils::Runnable;

namespace {

void map_buffers_cb(uint8_t status) {
  CAM_ULOGMD("map_buffers_cb success");
  EXPECT_TRUE(status) << "map buffers callback failed";
}

void process_event_cb(uint8_t status, const CameraAlgorithmRequest& request) {
  CAM_ULOGMD("process_event_cb success");
  EXPECT_TRUE(request.operation == 0) << "request operation value is not zero";
  EXPECT_TRUE(status) << "process event callback failed";
}

}  // end namespace

static const size_t THREADS = 4;
static std::atomic<bool> sIsExiting = false;

/**
 * This test fixture is for testing class AsyncTest.
 */
class AsyncTest : public TestBase {
 public:
};  // class AsyncTest

class ThreadHandler : public Runnable {
 public:
  ThreadHandler(int id, CountingSemaphore& sem)
      : mId(id), mThread(nullptr), mSem(sem) {
    CAM_ULOGMD("ThreadHandler +");
    CAM_ULOGMD("ThreadHandler -");
  }
  ~ThreadHandler() = default;

  void run() override;
  void setThread(Thread* thread) {
    CAM_ULOGMD("ThreadHandler +");
    mThread = thread;
    CAM_ULOGMD("ThreadHandler -");
  }

 private:
  int mId;
  Thread* mThread;
  CountingSemaphore& mSem;
};  // class ThreadHandler

void ThreadHandler::run() {
  CAM_ULOGMD("+");
  // keeps running until being waked up
  do {
    // block here
    mSem.acquire();
    // thread wins the compete
    CAM_ULOGMD("ThreadID:%d being signaled", this->mId);
    if (!sIsExiting.load(std::memory_order_acquire)) {
      CAM_ULOGMD("ThreadID:%d starts one job", this->mId);
    } else {
      CAM_ULOGMD("ThreadID:%d is leaving", this->mId);
      break;
    }
  } while (true);
  CAM_ULOGMD("-");
}

TEST_F(AsyncTest, MessageTableOperation) {
  auto mMsgTablePtr = std::make_unique<NSCam::ipc::MessageTable>();
  auto mMsg_1 = std::make_unique<Message>();
  auto mMsg_2 = std::make_unique<Message>();
  auto mMsg_3 = std::make_unique<Message>();

  mMsg_1->setHeader(1, 1, Message::Flag::ASYNC, 0, 0);
  mMsg_2->setHeader(2, 1, Message::Flag::ASYNC, 0, 0);
  mMsg_3->setHeader(2, 1, Message::Flag::ASYNC, 0, 0);

  mMsgTablePtr->update(std::move(mMsg_1));
  mMsgTablePtr->update(std::move(mMsg_2));
  mMsgTablePtr->update(std::move(mMsg_3));
  EXPECT_TRUE(!mMsgTablePtr->isEmpty()) << "update message table failed";

  std::list<std::unique_ptr<NSCam::ipc::Message> > mList;
  bool ret = mMsgTablePtr->extract(mList);
  EXPECT_TRUE(!mMsgTablePtr->isEmpty());
  if (ret && mList.size() > 1) {
    EXPECT_TRUE(mList.front()->id() == 2)
        << "first extract message table failed";
  } else {
    EXPECT_TRUE(mList.front()->id() == 1)
        << "first extract message table failed";
  }

  mList.clear();
  ret = mMsgTablePtr->extract(mList);
  EXPECT_TRUE(mMsgTablePtr->isEmpty()) << "second extract message table failed";
}

TEST_F(AsyncTest, CBRegistryOperation) {
  auto mCBRegistryPtr = std::make_unique<NSCam::ipc::CBRegistry>();

  auto mMsg_1 = std::make_unique<Message>();
  auto mMsg_2 = std::make_unique<Message>();
  mMsg_1->setHeader(1, 1, Message::Flag::ASYNC, 0, 0);
  mMsg_2->setHeader(2, 1, Message::Flag::ASYNC, 0, 0);

  CameraAlgorithmRequest req;
  CAM_ULOGMD("map buf cb:%p (1)", &map_buffers_cb);
  CAM_ULOGMD("process event cb:%p (1)", &process_event_cb);
  mCBRegistryPtr->registerCB(
      *mMsg_1.get(), [=](uint8_t status__) { map_buffers_cb(status__); });
  mCBRegistryPtr->registerCB(*mMsg_2.get(), [=](uint8_t status__) {
    process_event_cb(status__, req);
  });

  // create fake message payload to test "status" field
  Message::Payload payload;
  size_t payload_offset = 0;
  // copy data into payload
  struct DUMMY_DATA {
    int32_t fds;
    int8_t data;
  };
  DUMMY_DATA dummy_data{-1, 1};

  const Message::Payload::DataType* source_payload_data_begin =
      reinterpret_cast<const Message::Payload::DataType*>(&dummy_data);
  payload_offset += sizeof(dummy_data);
  payload.data.resize(payload_offset);
  std::copy(source_payload_data_begin,
            source_payload_data_begin + payload_offset, payload.data.begin());
  // set message payload
  mMsg_1->setPayload(payload);
  mMsg_2->setPayload(payload);

  // update callback list (mMsg_1 and mMsg_2 both have status value "true")
  mCBRegistryPtr->updateCBList(std::move(mMsg_1));
  mCBRegistryPtr->updateCBList(std::move(mMsg_2));
  EXPECT_TRUE(!mCBRegistryPtr->isEmptyCBList())
      << "update callback list failed";
  // mMsg_1 ownership transfer to mMsg_1__
  auto mMsg_1_result = std::make_unique<Message>();
  bool ret_1 = mCBRegistryPtr->extractCBList(mMsg_1_result);
  EXPECT_TRUE(ret_1 && mMsg_1_result->id() == 1)
      << "first extract callback list failed";

  mCBRegistryPtr->unRegisterCB(std::move(mMsg_1_result));
  EXPECT_TRUE(!mCBRegistryPtr->isEmptyCBList())
      << "first unregister callback registry failed";

  // mMsg_2 ownership transfer to mMsg_2__
  auto mMsg_2_result = std::make_unique<Message>();
  bool ret_2 = mCBRegistryPtr->extractCBList(mMsg_2_result);
  EXPECT_TRUE(ret_2 && mMsg_2_result->id() == 2)
      << "second extract callback list failed";
  mCBRegistryPtr->unRegisterCB(std::move(mMsg_2_result));

  EXPECT_TRUE(mCBRegistryPtr->isEmptyCBList())
      << "second unregister callback registry failed";
}

TEST_F(AsyncTest, SemaphoreOperation) {
  std::array<Thread, THREADS> threads;
  std::array<ThreadHandler*, THREADS> handlers;
  // create semaphore for resource access control
  // THREADS: maximum concurrent numbers of threads can access shared resource
  auto SemaphorePtr = std::make_shared<CountingSemaphore>(THREADS);
  CAM_ULOGMD("Create semaphore pointer success");

  for (int i = 0; i < THREADS; ++i) {
    // create threads with correspoding runnable instance
    handlers[i] = new ThreadHandler(i, *SemaphorePtr.get());
    CAM_ULOGMD("ThreadID:%d, handlerPtr:%p", i,
               static_cast<void*>(handlers[i]));
    Thread t(handlers[i], true);
    handlers[i]->setThread(&t);
    CAM_ULOGMD("ThreadID:%d, threadPtr:%p (1)", i, &t);
    threads[i] = std::move(t);
    CAM_ULOGMD("ThreadID:%d, threadPtr:%p (2)", i, &threads[i]);
    // start threads
    threads[i].start();
  }
  CAM_ULOGMD("Create threads with runnable instance success");
  // main thread given access to THREADS-1 workering threads
  SemaphorePtr->release(THREADS - 1);
  using std::chrono_literals::operator""s;
  std::this_thread::sleep_for(1s);

  // request all threads to exit
  sIsExiting.store(true, std::memory_order_release);
  SemaphorePtr->release(THREADS);

  // wait working threads to exit
  for (int i = 0; i < THREADS; ++i) {
    CAM_ULOGMD("wait thread(%d) to exit +", i);
    threads[i].wait();
    CAM_ULOGMD("wait thread(%d) to exit -", i);
  }
  CAM_ULOGMD("All threads are left, leave main thread now");
}

}  // namespace testing
}  // namespace NSCam
