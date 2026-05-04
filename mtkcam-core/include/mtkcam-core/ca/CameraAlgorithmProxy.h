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

#ifndef INCLUDE_MTKCAM_CORE_CA_CAMERAALGORITHMPROXY_H_
#define INCLUDE_MTKCAM_CORE_CA_CAMERAALGORITHMPROXY_H_

#include <mtkcam-core/ca/ICameraAlgorithm.h>
#include <mtkcam-core/ipc/CBRegistry.h>
#include <mtkcam-core/ipc/MessageHandler.h>
#include <mtkcam-core/ipc/MessageLoop.h>
#include <mtkcam-core/ipc/Reactor.h>
#include <mtkcam-core/ipc/SocketEventHandler.h>
#include <mtkcam-core/ipc/DequeHandler.h>
#include <mtkcam-core/ipc/utils/Process.h>
#include <mtkcam-core/ipc/utils/ThreadPool.h>

#include <functional>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

namespace NSCam {

namespace ca {

// CameraAlgorithmProxy is a proxy that
// 1. wraps a local ICameraAlgorithm API call into a remote method request,
// 2. sends the remote method request to the remote stub and
// 3. receives the method result from the remote stub if applicable.
class CameraAlgorithmProxy final : public ICameraAlgorithm {
 public:
  CameraAlgorithmProxy(const CameraAlgorithmProxy&) = delete;
  CameraAlgorithmProxy& operator=(const CameraAlgorithmProxy&) = delete;
  CameraAlgorithmProxy();
  ~CameraAlgorithmProxy();

  // bind the socket file descriptor to the proxy
  void bind(::NSCam::utils::sys::FileDescriptor&& socketFd);

  int start() override;
  void stop(stop_cb cb) override;
  void mapBuffers(const std::vector<CameraAlgorithmBuffer>& buffers,
                  map_buffers_cb cb) override;
  void unmapBuffers(const std::vector<unsigned int>& ids,
                    unmap_buffers_cb cb) override;
  void processEvent(const CameraAlgorithmRequest& request,
                    process_event_cb cb) override;

 private:
  static constexpr std::size_t kThreadNumber = 2 + 4;

  std::shared_ptr<::NSCam::ipc::Reactor> mProxyReactor;
  // used to assure the atomic transaction of socket write operations
  // from different calling threads of a IPCClient instance
  mutable std::mutex mSocketEventHandlerLock;

  // 0 for message handler and the 1 for reactor
  std::shared_ptr<::NSCam::ipc::SocketEventHandler> mSocketEventHandler[2];

  // used to match transaction result
  mutable std::mutex mInProgressMessagesLock;
  using MessagePtr = std::unique_ptr<::NSCam::ipc::Message>;
  // key: sequence number of the in-progress message, value: result message
  // hold the lifecycle of the result message by mInProgressMessages
  std::map<uint32_t, std::unique_ptr<::NSCam::ipc::Message>>
      mInProgressMessages;

  // a callback registry for IPC client thread's look-up purpose, so that
  // the result can be callbacked successfully without blocking each other
  std::unique_ptr<NSCam::ipc::CBRegistry> mCBRegistryPtr;
  std::list<std::shared_ptr<NSCam::ipc::DequeHandler>> mDequeHandlerList;

  std::unique_ptr<::NSCam::ipc::utils::ThreadPool> mThreadPool;
  ::NSCam::utils::sys::FileDescriptor mSocketFd;
  // a message queue shared from a worker thread
  std::atomic<::NSCam::ipc::MessageLoop*> mMessageLoop;

  // a monotonically increasing message ID
  static std::atomic<uint32_t> sNextMessageId;

  // deque callbacks from callback registry
  class DequeWorker final : public ::NSCam::ipc::utils::Runnable {
   public:
    explicit DequeWorker(CameraAlgorithmProxy& parent);
    ~DequeWorker() = default;

    void run() override;

   private:
    CameraAlgorithmProxy& mParent;
  };  // class DequeWorker

  // retrieve message from socket and enqueue the message to message queue
  class ReactorWorker final : public ::NSCam::ipc::utils::Runnable {
   public:
    explicit ReactorWorker(CameraAlgorithmProxy& parent);
    ~ReactorWorker() = default;

    void run() override;

   private:
    CameraAlgorithmProxy& mParent;
  };  // class ReactorWorker

  // dispatch messages from message queue
  class HandlerWorker final : public ::NSCam::ipc::utils::Runnable {
   public:
    explicit HandlerWorker(CameraAlgorithmProxy& parent);
    ~HandlerWorker() = default;

    void run() override;

   private:
    CameraAlgorithmProxy& mParent;
  };  // class HandlerWorker

  // TODO(MTK): should be changed to a real message handler that
  // 1. unmarshalls the received message and
  // 2. invokes the corresponding CameraAlgorithmCallback hook method registerd
  //    by the IPCClient object.
  // sends the received message to MTKIPCCLient which
  // waits for the result of a remote method request.
  class ProxyMessageHandler : public ::NSCam::ipc::MessageHandler {
   public:
    explicit ProxyMessageHandler(CameraAlgorithmProxy& parent)
        : mParent(parent) {}

    void handleMessage(std::unique_ptr<NSCam::ipc::Message> message) override;

   private:
    CameraAlgorithmProxy& mParent;
  };  // class ProxyMessageHandler

  // enqueue incoming messages into the message queue
  // the corresponding message handler then gets the message and handles it
  // asynchronously. the ownership of message is transferred into this function.
  void enqueueMessage(std::unique_ptr<::NSCam::ipc::Message> message);

  // perform remote request per cmd and receive result synchronously.
  int32_t transact(Command cmd,
                   const ::NSCam::ipc::Message& request,
                   MessagePtr result);
};  // class CameraAlgorithmProxy

}  // namespace ca
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_CA_CAMERAALGORITHMPROXY_H_
