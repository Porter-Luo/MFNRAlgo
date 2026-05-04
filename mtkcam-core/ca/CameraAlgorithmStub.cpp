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

#define LOG_TAG "CameraAlgorithmStub"

#include <mtkcam-core/ipc/utils/Log.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>

#include <mtkcam-core/ca/CameraAlgorithmStub.h>

#include <internal/ca/CameraAlgorithmSerializer.h>

#include <list>
#include <memory>
#include <utility>
#include <vector>

namespace NSCam {
namespace ca {

CAM_ULOG_DECLARE_MODULE_ID(MOD_CA_BASIC);

using ::NSCam::ipc::EventType;
using ::NSCam::ipc::Message;
using ::NSCam::ipc::SocketEventHandler;
using ::NSCam::ipc::DequeHandler;
using ::NSCam::ipc::utils::Thread;
using ::NSCam::ipc::utils::ThreadPool;
using ::NSCam::utils::sys::FileDescriptor;

namespace {

void handleEvent(std::shared_ptr<SocketEventHandler> handler) {
  handler->handleEvent();
}

void handleDeque(std::shared_ptr<DequeHandler> handler) {
  if (!handler) {
    CAM_ULOGME("DequeHandler null");
    return;
  }
  handler->handleDeque();
}

}  // unnamed namespace

std::atomic<uint32_t> CameraAlgorithmStub::sNextMessageId(1);

CameraAlgorithmStub::CameraAlgorithmStub()
    : mSocketEventHandler(),
      mMsgTablePtr(),
      mThreadPool(),
      mSocketFd(),
      mMessageLoop(nullptr),
      mOpsImpl() {}

CameraAlgorithmStub::~CameraAlgorithmStub() {}

int CameraAlgorithmStub::open(const CameraAlgorithmOps& ops) {
  mOpsImpl = ops;

  CAM_ULOGM_ASSERT(mOpsImpl.map_buffers, "invalid algo_map_buffers function");
  CAM_ULOGM_ASSERT(mOpsImpl.unmap_buffers,
                   "invalid algo_unmap_buffers function");
  CAM_ULOGM_ASSERT(mOpsImpl.process_event,
                   "invalid algo_process_event function");

  return 0;
}

int CameraAlgorithmStub::start() {
  if (!mSocketFd.valid()) {
    CAM_ULOGME("socket file descriptor is not bound, do nothing");
    return -1;
  }

  // create message table
  // (kThreadNumber - 1) is the number of deque worker threads for
  mMsgTablePtr = std::make_unique<NSCam::ipc::MessageTable>(kThreadNumber - 1);

  // create and register socket file descriptor to SocketEventHandler
  mSocketEventHandler.reset(
      new SocketEventHandler(std::move(mSocketFd), EventType::INPUT));

  // set runnable
  mSocketEventHandler->setRunnable(
      std::move(std::make_shared<HandlerWorker>(*this)));

  // start thread pool
  mThreadPool.reset(new ThreadPool(CameraAlgorithmStub::kThreadNumber));

  // start message handler with threading support
  // (invokes CameraAlgorithmStub::HandlerWorker::run() eventually)
  // wrap message handler into a task and then post it to the thread pool
  mThreadPool->postTask(handleEvent, mSocketEventHandler);

  // start deque threads concurrently
  for (size_t i = 0; i < CameraAlgorithmStub::kThreadNumber - 1; i++) {
    auto p = std::make_shared<DequeHandler>(i + 1);
    p->setRunnable(std::make_shared<DequeWorker>(*this));
    mDequeHandlerList.emplace_back(p);
    mThreadPool->postTask(handleDeque, p);
  }

  return 0;
}

void CameraAlgorithmStub::stop(stop_cb cb) {
  mMessageLoop.load(std::memory_order_acquire)->requestExit();
  mMsgTablePtr->requestExit();
  mThreadPool->requestExit();

  if (cb)
    cb(0);
}

void CameraAlgorithmStub::mapBuffers(
    const std::vector<CameraAlgorithmBuffer>& buffers,
    map_buffers_cb cb) {

  int32_t retval = mOpsImpl.map_buffers(buffers);

  if (cb)
    cb(retval);
}

void CameraAlgorithmStub::unmapBuffers(const std::vector<unsigned int>& ids,
                                       unmap_buffers_cb cb) {
  int32_t retval = mOpsImpl.unmap_buffers(ids);

  if (cb)
    cb(retval);
}

void CameraAlgorithmStub::processEvent(const CameraAlgorithmRequest& request,
                                       process_event_cb cb) {
  int32_t retval = mOpsImpl.process_event(request);

  if (cb)
    cb(retval, request);
}

void CameraAlgorithmStub::bind(FileDescriptor&& socketFd) {
  // keep the other socket file descriptor for proxy usage
  mSocketFd = std::move(socketFd);
}

void CameraAlgorithmStub::enqueueMessage(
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
      std::move(std::make_shared<StubMessageHandler>(*this)));

  // enqueue the message into the worker thread's message queue
  if (!mMessageLoop.load(std::memory_order_acquire)
           ->messageQueue()
           ->enqueueMessage(std::move(message))) {
    CAM_ULOGME("message queue leaves us, exit now...");
  }
}

CameraAlgorithmStub::HandlerWorker::HandlerWorker(CameraAlgorithmStub& parent)
    : mParent(parent) {}

void CameraAlgorithmStub::HandlerWorker::run() {
  CAM_ULOGM_ASSERT(Thread::myMessageLoop(), "invalid worker thread reach here");

  // share my message queue with my parent
  mParent.mMessageLoop.store(Thread::myMessageLoop(),
                             std::memory_order_release);

  // start dispatching message
  Thread::myMessageLoop()->dispatchMessages();
}

CameraAlgorithmStub::DequeWorker::DequeWorker(CameraAlgorithmStub& parent)
    : mParent(parent) {}

void CameraAlgorithmStub::DequeWorker::run() {
  do {
    // no works to do, wait for dispatch thread to update message table
    if (!mParent.mMsgTablePtr->wait()) {
      CAM_ULOGMW("stub deque thread finished job, ready to exit");
      break;
    }
    std::list<std::unique_ptr<NSCam::ipc::Message>> msgList;
    // if return value of extract() is true:
    // extract one entry from message table
    while (mParent.mMsgTablePtr->extract(msgList)) {
      // process message in FIFO order
      for (auto i = msgList.begin(); i != msgList.end(); i++) {
        process(*(*i));
      }
      msgList.clear();
    }
  } while (true);
}

void CameraAlgorithmStub::DequeWorker::process(NSCam::ipc::Message& message) {
  Message result;
  // invokes hook methods
  int32_t status = mParent.onTransact(ICameraAlgorithm::Command(message.type()),
                                      message, &result);
  if (status < 0) {
    CAM_ULOGME("failed(%d)", status);
  }

  // return result
  {
    std::lock_guard<std::mutex> _l(mParent.mSocketEventHandlerLock);
    SB_LOGD("msgID:%u, msgStatus:%d", result.id(),
               *(result.payload().data.data()));
    int retval = mParent.mSocketEventHandler->sendMessage(result);
    if (retval < 0) {
      CAM_ULOGME("sendMessage failed(%d)", retval);
    }
  }
}

void CameraAlgorithmStub::StubMessageHandler::handleMessage(
    std::unique_ptr<Message> message) {
  // update message table
  mParent.mMsgTablePtr->update(std::move(message));
}

int32_t CameraAlgorithmStub::onTransact(Command cmd,
                                        const Message& request,
                                        Message* result) {
  // TODO(MTK): manage the unmanaged file descriptors in
  // a request message properly
  int32_t status = INT32_MAX;

  SB_LOGD("received message type(%s)",
             ICameraAlgorithm::toString(cmd).c_str());

  switch (cmd) {
    case Command::MAP_BUFFERS: {
      // read parameters from message
      std::vector<CameraAlgorithmBuffer> buffers;
      status = CameraAlgorithmSerializer::read(request, buffers);
      if (status < 0) {
        CAM_ULOGME("read CameraAlgorithmBuffer failed(%d)", status);
        return status;
      }

      // invokes method
      mapBuffers(buffers, [&status](int32_t status__) {
        SB_LOGD("mapBuffers executed: status(%d)", status__);
        status = status__;
      });
    } break;
    case Command::UNMAP_BUFFERS: {
      // read parameters from message
      std::vector<unsigned int> ids(request.dataCount() / sizeof(unsigned int));
      void* destBuffer = reinterpret_cast<void*>(ids.data());
      status = CameraAlgorithmSerializer::read(request, destBuffer,
                                               request.dataCount());
      if (status < 0) {
        CAM_ULOGME("read integral array failed(%d)", status);
        return status;
      }

      // invokes method
      unmapBuffers(ids, [&status](int32_t status__) {
        SB_LOGD("unmapBuffers executed: status(%d)", status__);
        status = status__;
      });
    } break;
    case Command::PROCESS_EVENT: {
      // read parameters from message
      NSCam::ca::CameraAlgorithmRequest cameraRequest;
      status = CameraAlgorithmSerializer::read(request, cameraRequest);
      if (status < 0) {
        CAM_ULOGME("read CameraAlgorithmRequest failed(%d)", status);
        return status;
      }

      // invokes method
      processEvent(
          cameraRequest, [&status](int32_t status__, const auto& request__) {
            SB_LOGD("processEvent executed: status(%d) operation(%u)",
                       status__, request__.operation);
            status = status__;
          });
    } break;
    default: {
      CAM_ULOGM_ASSERT(false, "invalid command(%d)", NSCam::toLiteral(cmd));
    };
  }

  // create result message
  if (result) {
    const std::size_t statusSize = sizeof(status);
    result->setHeader(request.id(), request.type(), Message::Flag::REPLY, 0, 0);
    Message::Payload payload;
    payload.data.resize(statusSize);
    uint8_t* payloadBegin = static_cast<std::uint8_t*>(payload.data.data());
    std::memcpy(payloadBegin, &status, statusSize);
    result->setPayload(payload);
  }

  return status;
}

}  // namespace ca
}  // namespace NSCam
