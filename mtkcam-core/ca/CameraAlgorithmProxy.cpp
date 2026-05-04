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

#define LOG_TAG "CameraAlgorithmProxy"

#include <mtkcam-interfaces/utils/std/TypeTraits.h>

#include <mtkcam-core/ipc/utils/Log.h>
#include <mtkcam-core/ca/CameraAlgorithmProxy.h>
#include <mtkcam-core/ipc/DefaultReactor.h>
#include <mtkcam-core/ipc/EventType.h>
#include <mtkcam-core/utils/Compiler.h>

#include <internal/ca/CameraAlgorithmSerializer.h>

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace NSCam {
namespace ca {

CAM_ULOG_DECLARE_MODULE_ID(MOD_CA_BASIC);

using std::chrono_literals::operator""s;

using ::NSCam::ipc::DefaultReactor;
using ::NSCam::ipc::EventType;
using ::NSCam::ipc::Message;
using ::NSCam::ipc::Reactor;
using ::NSCam::ipc::SocketEventHandler;
using ::NSCam::ipc::DequeHandler;
using ::NSCam::ipc::utils::Thread;
using ::NSCam::ipc::utils::ThreadPool;
using ::NSCam::utils::sys::FileDescriptor;

namespace {

static void reactorLoop(std::shared_ptr<Reactor> reactor) {
  // loop with 30-second timeout
  if (LIKELY(reactor)) {
    reactor->loop(30s);
  } else {
    CAM_ULOGME("invalid proxy reactor");
  }
}

static void handleEvent(std::shared_ptr<SocketEventHandler> handler) {
  handler->handleEvent();
}

static void handleDeque(std::shared_ptr<DequeHandler> handler) {
  if (!handler) {
    CAM_ULOGME("DequeHandler null");
    return;
  }
  handler->handleDeque();
}

}  // unnamed namespace

std::atomic<uint32_t> CameraAlgorithmProxy::sNextMessageId(1);

CameraAlgorithmProxy::CameraAlgorithmProxy()
    : mProxyReactor(),
      mSocketEventHandler(),
      mCBRegistryPtr(),
      mThreadPool(),
      mSocketFd(),
      mMessageLoop(nullptr) {}

CameraAlgorithmProxy::~CameraAlgorithmProxy() {}

void CameraAlgorithmProxy::bind(FileDescriptor&& socketFd) {
  // keep the other socket file descriptor for proxy usage
  mSocketFd = std::move(socketFd);
}

int CameraAlgorithmProxy::start() {
  if (!mSocketFd.valid()) {
    CAM_ULOGME("socket file descriptor is not bound, do nothing");
    return -1;
  }

  // create callback registry
  // (kThreadNumber - 2) is the number of deque worker threads for
  mCBRegistryPtr = std::make_unique<NSCam::ipc::CBRegistry>(kThreadNumber - 2);

  // cerate reactor
  mProxyReactor.reset(new DefaultReactor());

  // message handler
  {
    // create and register socket file descriptor to SocketEventHandler
    mSocketEventHandler[0].reset(new SocketEventHandler(
        std::move(FileDescriptor(mSocketFd.dup())), EventType::INPUT));

    // set handler worker's runnable
    mSocketEventHandler[0]->setRunnable(
        std::move(std::make_shared<HandlerWorker>(*this)));
  }

  // reactor
  {
    // create and register socket file descriptor to SocketEventHandler
    mSocketEventHandler[1].reset(
        new SocketEventHandler(std::move(mSocketFd), EventType::INPUT));

    // set reactor's runnable
    mSocketEventHandler[1]->setRunnable(
        std::move(std::make_shared<ReactorWorker>(*this)));
  }

  // register SocketEventHandler to reactor
  if (!mProxyReactor->registerEventHandler(mSocketEventHandler[1]))
    CAM_ULOGME("register socket event handler failed");

  // start thread pool
  mThreadPool.reset(new ThreadPool(CameraAlgorithmProxy::kThreadNumber));

  // start reactor with threading support
  // wrap reactor into a task and then post it to the thread pool
  CAM_ULOGMI("proxy reactor(0x%" PRIxPTR ")",
             reinterpret_cast<intptr_t>(mProxyReactor.get()));
  mThreadPool->postTask(handleEvent, mSocketEventHandler[0]);
  mThreadPool->postTask(reactorLoop, mProxyReactor);

  // start deque threads concurrently
  for (size_t i = 0; i < CameraAlgorithmProxy::kThreadNumber - 2; i++) {
    auto p = std::make_shared<DequeHandler>(i + 2);
    p->setRunnable(std::make_shared<DequeWorker>(*this));
    mDequeHandlerList.emplace_back(p);
    mThreadPool->postTask(handleDeque, p);
  }

  // TODO(MTK):
  // record the returned future from postTask()


  return 0;
}

void CameraAlgorithmProxy::stop(stop_cb cb) {
  // TODO(MTK): add implementation
  (void)cb;


  // remove event handler from reactor and stop the proxy
  if (!mProxyReactor->removeEventHandler(mSocketEventHandler[1]))
    CAM_ULOGME("remove socket event handler failed");

  // request reactor to exit
  mProxyReactor->requestExit();

  mMessageLoop.load(std::memory_order_acquire)->requestExit();

  // request callback registry to exit
  mCBRegistryPtr->requestExit();

  mThreadPool->requestExit();

  if (cb)
    cb(0);
}

void CameraAlgorithmProxy::mapBuffers(
    const std::vector<CameraAlgorithmBuffer>& buffers,
    map_buffers_cb cb) {

  // marshall parameters into message
  Message request__;
  // need to hold result__ lifecycle
  MessagePtr result__ = std::make_unique<::NSCam::ipc::Message>();

  int32_t status = CameraAlgorithmSerializer::write(buffers, request__);
  if (status < 0) {
    CAM_ULOGME("write CameraAlgorithmBuffer failed(%d)", status);
    return;
  }

  // set message ID
  request__.setHeader(sNextMessageId++, toLiteral(Command::MAP_BUFFERS),
                      Message::Flag::NONE, request__.dataCount(),
                      request__.fileDescriptorCount());

  // register the callback function pointer
  SB_LOGD("msgID:%u, resultPtr:%p (1):", request__.id(),
             static_cast<void*>(result__.get()));
  mCBRegistryPtr->registerCB(request__,
                             [=](uint8_t status__) { cb(status__); });

  // send message to the remote side
  status = transact(Command::MAP_BUFFERS, request__, std::move(result__));
  if (status < 0) {
    CAM_ULOGME("failed(%d)", status);
  }
}

void CameraAlgorithmProxy::unmapBuffers(const std::vector<unsigned int>& ids,
                                        unmap_buffers_cb cb) {
  // marshall parameters into message
  Message request__;
  // need to hold result__ lifecycle
  MessagePtr result__ = std::make_unique<::NSCam::ipc::Message>();

  int32_t status = CameraAlgorithmSerializer::write(
      ids.data(), ids.size() * sizeof(ids[0]), request__);
  if (status < 0) {
    CAM_ULOGME("write ids failed(%d)", status);
    return;
  }

  // set message ID
  request__.setHeader(sNextMessageId++, toLiteral(Command::UNMAP_BUFFERS),
                      Message::Flag::NONE, request__.dataCount(),
                      request__.fileDescriptorCount());

  // register the callback function pointer
  SB_LOGD("msgID:%u, resultPtr:%p (1):", request__.id(),
             static_cast<void*>(result__.get()));
  mCBRegistryPtr->registerCB(request__,
                             [=](uint8_t status__) { cb(status__); });

  // send message over socket
  status = transact(Command::UNMAP_BUFFERS, request__, std::move(result__));
  if (status < 0) {
    CAM_ULOGME("failed(%d)", status);
  }
}

void CameraAlgorithmProxy::processEvent(const CameraAlgorithmRequest& request,
                                        process_event_cb cb) {
  // marshall parameters into message
  Message request__;
  // need to hold result__ lifecycle
  MessagePtr result__ = std::make_unique<::NSCam::ipc::Message>();

  int32_t status = CameraAlgorithmSerializer::write(request, request__);
  if (status < 0) {
    CAM_ULOGME("write CameraAlgorithmRequest failed(%d)", status);
    return;
  }

  // set message ID
  request__.setHeader(sNextMessageId++, toLiteral(Command::PROCESS_EVENT),
                      Message::Flag::NONE, request__.dataCount(),
                      request__.fileDescriptorCount());

  // register the callback function pointer
  SB_LOGD("msgID:%u, resultPtr:%p (1):", request__.id(),
             static_cast<void*>(result__.get()));
  mCBRegistryPtr->registerCB(request__,
                             [=](uint8_t status__) { cb(status__, request); });

  // send message over socket
  status = transact(Command::PROCESS_EVENT, request__, std::move(result__));
  if (status < 0) {
    CAM_ULOGME("failed(%d)", status);
  }
}

CameraAlgorithmProxy::DequeWorker::DequeWorker(CameraAlgorithmProxy& parent)
    : mParent(parent) {}

void CameraAlgorithmProxy::DequeWorker::run() {
  do {
    // no works to do, wait for dispatch thread
    if (!mParent.mCBRegistryPtr->waitCB()) {
      CAM_ULOGMW("proxy deque thread finished job, ready to exit");
      break;
    }
    MessagePtr result;
    // if return value of extractCBList() is true:
    // callback list is not empty, extract one to process
    while (mParent.mCBRegistryPtr->extractCBList(result)) {
      // unregister callback from callback registry and process callback
      mParent.mCBRegistryPtr->unRegisterCB(std::move(result));
    }
  } while (true);
}

CameraAlgorithmProxy::ReactorWorker::ReactorWorker(CameraAlgorithmProxy& parent)
    : mParent(parent) {}

void CameraAlgorithmProxy::ReactorWorker::run() {
  // read message from the socket and then dispatch it
  std::unique_ptr<Message> message(new Message);
  mParent.mSocketEventHandler[1]->receiveMessage(message.get());
  mParent.enqueueMessage(std::move(message));
}

CameraAlgorithmProxy::HandlerWorker::HandlerWorker(CameraAlgorithmProxy& parent)
    : mParent(parent) {}

void CameraAlgorithmProxy::HandlerWorker::run() {
  CAM_ULOGM_ASSERT(Thread::myMessageLoop(), "invalid worker thread reach here");

  // share my message queue with my parent
  mParent.mMessageLoop.store(Thread::myMessageLoop(),
                             std::memory_order_release);

  // start dispatching message
  Thread::myMessageLoop()->dispatchMessages();
}

void CameraAlgorithmProxy::ProxyMessageHandler::handleMessage(
    std::unique_ptr<Message> message) {
  CAM_ULOGM_ASSERT(message->isReply(),
                   "proxy can only receive reply message (ID: %u)",
                   message->id());

  SB_LOGD("received message (ID: %u) (Ptr: %p) (Status: %d)", message->id(),
             static_cast<void*>(message.get()),
             *(message->payload().data.data()));

  // signal the corresponding in-progress message to wake up
  // the calling thread up and then remove the in-progress message
  {
    std::lock_guard<std::mutex> _m(mParent.mInProgressMessagesLock);
    auto search = mParent.mInProgressMessages.find(message->id());
    if (search != mParent.mInProgressMessages.cend()) {
      // move the result message into search->second message
      // WHICH WILL CAUSE the original result being destructed
      SB_LOGD("InProgressMessages found, msgPtr:%p",
                 static_cast<void*>(search->second.get()));
      mParent.mInProgressMessages.erase(search);
      mParent.mCBRegistryPtr->updateCBList(std::move(message));
    } else {
      CAM_ULOGME("cannot find in-progress message (ID: %u)", message->id());
    }
  }
}

void CameraAlgorithmProxy::enqueueMessage(
    std::unique_ptr<::NSCam::ipc::Message> message) {
  // For simplicity, we spin here for the creation of message loop per thread.
  // TODO(MTK): use condition instead
  while (mMessageLoop.load(std::memory_order_acquire)->messageQueue() ==
         nullptr) {
    CAM_ULOGMW("invalid worker thread's message queue, wait again...");
    std::this_thread::yield();
  }

  // replace the default message handler with a custom one
  message->setMessageHandler(
      std::move(std::make_shared<ProxyMessageHandler>(*this)));

  // enqueue the message into the worker thread's message queue
  if (!mMessageLoop.load(std::memory_order_acquire)
           ->messageQueue()
           ->enqueueMessage(std::move(message))) {
    CAM_ULOGME("message queue leaves us, exit now...");
  }
}

int32_t CameraAlgorithmProxy::transact(Command cmd,
                                       const Message& request,
                                       MessagePtr result) {
  uint32_t status = 0;

  switch (cmd) {
    case Command::MAP_BUFFERS:
    case Command::UNMAP_BUFFERS:
    case Command::PROCESS_EVENT: {
      // record in-progress message
      // key: request message ID, value: result message
      {
        std::lock_guard<std::mutex> _m(mInProgressMessagesLock);
        SB_LOGD("message:%p", static_cast<void*>(result.get()));
        CAM_ULOGM_ASSERT(
            mInProgressMessages.emplace(request.id(), std::move(result)).second,
            "record in-progress message (ID: %u) failed", request.id());
      }

      // send message
      {
        std::lock_guard<std::mutex> _l(mSocketEventHandlerLock);
        int retval = mSocketEventHandler[0]->sendMessage(request);
        // send message failed, revert in-progress message
        if (retval < 0) {
          CAM_ULOGME("invokes %s failed(%s)",
                     ICameraAlgorithm::toString(cmd).c_str(),
                     strerror(-retval));
          CAM_ULOGM_ASSERT(mInProgressMessages.erase(request.id()) == 1,
                           "remove in-progress message (ID: %u) failed",
                           request.id());
        }
      }
    } break;
    default:
      CAM_ULOGM_ASSERT(false, "unknown command, do nothing");
  }

  return status;
}

}  // namespace ca
}  // namespace NSCam
