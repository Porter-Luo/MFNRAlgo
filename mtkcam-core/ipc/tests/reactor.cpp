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

#define LOG_TAG "reactor_test"

#include <mtkcam-core/ipc/DefaultReactor.h>
#include <mtkcam-core/ipc/SocketEventHandler.h>
#include <mtkcam-core/ipc/UnixDomainSocket.h>
#include <mtkcam-core/ipc/utils/Thread.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <internal/ipc/tests/TestBase.h>

#include <chrono>
#include <memory>
#include <string>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

namespace NSCam {
namespace testing {

using std::chrono_literals::operator""s;

using ::NSCam::ipc::DefaultReactor;
using ::NSCam::ipc::EventType;
using ::NSCam::ipc::Reactor;
using ::NSCam::ipc::SocketEventHandler;
using ::NSCam::ipc::SocketPair;
using ::NSCam::ipc::UnixDomainSocket;
using ::NSCam::utils::sys::FileDescriptor;
using ::NSCam::ipc::utils::Runnable;
using ::NSCam::ipc::utils::Thread;

/**
 * This test fixture is for testing class Message.
 */
class ReactorTest : public TestBase {
 public:
};  // class ReactorTest

class ReactorWorker : public Runnable {
 public:
  explicit ReactorWorker(Reactor& reactor) : mReactor(reactor) {}

  // waits for some event event on a socket file descriptor.
  void run() override;

 private:
  Reactor& mReactor;
};  // class ReactorWorker

class WorkerBase : public Runnable {
 protected:
  explicit WorkerBase(SocketEventHandler& handler) : mParent(handler) {}

  SocketEventHandler& mParent;
};  // class WorkerBase

// To avoid blocking the event dispatcher, CallerWorker runs a worker thread
// which submits a request message over the socket and handles
// the reply message sent by the service if necessary.
class CallerWorker final : public WorkerBase {
 public:
  explicit CallerWorker(SocketEventHandler& handler) : WorkerBase(handler) {
    CAM_ULOGMD("(0x%" PRIxPTR ")", reinterpret_cast<intptr_t>(this));
  }

  // handles the incoming socket event here.
  void run() override;
};  // class CallerWorker

// To avoid blocking the event dispatcher, ServiceWorker runs a worker thread
// thread which handles the incoming message over the socket and replies to the
// caller if necessary.
class ServiceWorker final : public WorkerBase {
 public:
  explicit ServiceWorker(SocketEventHandler& handler) : WorkerBase(handler) {
    CAM_ULOGMD("(0x%" PRIxPTR ")", reinterpret_cast<intptr_t>(this));
  }

  // handles the incoming socket event here.
  void run() override;
};  // class ServiceWorker

void CallerWorker::run() {
  CAM_ULOGMD("+");

  // TODO(MTK): the current implementation handles only one message,
  // need to check if have more message to receive.
  std::string message = mParent.receiveString();

  EXPECT_FALSE(message.empty()) << "[Caller] cannot receive message";

  if (!message.empty()) {
    CAM_ULOGMD("[Caller] received message: %s", message.c_str());
  } else {
    CAM_ULOGME("[Caller] cannot receive message");
  }

  CAM_ULOGMD("-");
}

void ServiceWorker::run() {
  CAM_ULOGMD("+");

  // TODO(MTK): the current implementation handles only one message,
  // need to check if have more message to receive.
  std::string message = mParent.receiveString();

  EXPECT_FALSE(message.empty()) << "[Service] cannot receive message";

  if (!message.empty()) {
    CAM_ULOGMD("[Service] received message: %s", message.c_str());
  } else {
    CAM_ULOGME("[Service] cannot receive message");
  }

  message = "Hi caller!!!";
  mParent.sendString(message);

  CAM_ULOGMD("-");
}

void ReactorWorker::run() {
  CAM_ULOGMD("+");

  // loop with 3-second timeout
  mReactor.loop(3s);

  CAM_ULOGMD("-");
}

TEST_F(ReactorTest, Wake) {
  // use case: request reactor to exit before exit.
  std::unique_ptr<Reactor> reactor = std::make_unique<DefaultReactor>();

  // loop with 3-second timeout
  Thread worker(new ReactorWorker(*reactor), true);
  worker.start();

  // request reactor to exit after 1 second
  std::this_thread::sleep_for(1s);
  reactor->requestExit();

  CAM_ULOGMD("wait for server worker thread to exit...");
  worker.wait();
  CAM_ULOGMD("server worker thread exited done");
}

TEST_F(ReactorTest, EventHandlerWithMessage) {
  // create reactors for caller and service
  std::unique_ptr<Reactor> callerReactor(std::make_unique<DefaultReactor>());
  std::unique_ptr<Reactor> serviceReactor(std::make_unique<DefaultReactor>());

  // create socket pair for caller and service
  SocketPair socketPair = UnixDomainSocket::createPairedSocket();

  // create handlers for caller and service
  std::shared_ptr<SocketEventHandler> callerHandler(
      std::make_shared<SocketEventHandler>(std::move(socketPair.first),
                                           EventType::INPUT));
  std::shared_ptr<SocketEventHandler> serviceHandler(
      std::make_shared<SocketEventHandler>(std::move(socketPair.second),
                                           EventType::INPUT));

  // set runnable
  auto callerWorker = std::make_shared<CallerWorker>(*callerHandler.get());
  auto serviceWorker = std::make_shared<ServiceWorker>(*serviceHandler.get());
  callerHandler->setRunnable(callerWorker);
  serviceHandler->setRunnable(serviceWorker);

  // add event handlers to reactors
  EXPECT_TRUE(callerReactor->registerEventHandler(callerHandler));
  EXPECT_TRUE(serviceReactor->registerEventHandler(serviceHandler));

  // start reactors with threading support
  Thread callerThread(new ReactorWorker(*callerReactor), true);
  Thread serviceThread(new ReactorWorker(*serviceReactor), true);
  callerThread.start();
  serviceThread.start();

  // use case: send string over socket and get a response from the service.
  std::string message("hello service!!!");
  callerHandler->sendString(message);

  // request reactors to exit after 1 second
  std::this_thread::sleep_for(1s);

  // remove event handler from reactor and stop the service
  EXPECT_TRUE(callerReactor->removeEventHandler(callerHandler));
  EXPECT_TRUE(serviceReactor->removeEventHandler(serviceHandler));
  callerReactor->requestExit();
  serviceReactor->requestExit();

  CAM_ULOGMD("wait for reactor threads to exit...");
  callerThread.wait();
  serviceThread.wait();
  CAM_ULOGMD("reactor threads exited done");
}

}  // namespace testing
}  // namespace NSCam
