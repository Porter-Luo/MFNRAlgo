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

#ifndef INCLUDE_MTKCAM_CORE_CA_CAMERAALGORITHMSTUB_H_
#define INCLUDE_MTKCAM_CORE_CA_CAMERAALGORITHMSTUB_H_

#include <mtkcam-core/ca/ICameraAlgorithm.h>
#include <mtkcam-core/ipc/IPCCommon.h>
#include <mtkcam-core/ipc/MessageHandler.h>
#include <mtkcam-core/ipc/MessageLoop.h>
#include <mtkcam-core/ipc/MessageTable.h>
#include <mtkcam-core/ipc/SocketEventHandler.h>
#include <mtkcam-core/ipc/DequeHandler.h>
#include <mtkcam-core/ipc/utils/ThreadPool.h>

#include <atomic>
#include <list>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace NSCam {
namespace ca {

// CameraAlgorithmStub is a proxy's remote object that
// 1. receives a remote method request,
// 2. unpacks the received request to execute the corresponding method and
// 3. returns the method result back to its proxy if applicable.
class CameraAlgorithmStub final : public ICameraAlgorithm {
 public:
  CameraAlgorithmStub();
  ~CameraAlgorithmStub();

  // register CameraAlgorithmOps implementations
  int open(const CameraAlgorithmOps& callback);

  int start() override;
  void stop(stop_cb cb) override;
  void mapBuffers(const std::vector<CameraAlgorithmBuffer>& buffers,
                  map_buffers_cb cb) override;
  void unmapBuffers(const std::vector<unsigned int>& ids,
                    unmap_buffers_cb cb) override;
  void processEvent(const CameraAlgorithmRequest& request,
                    process_event_cb cb) override;

  // bind the socket file descriptor to the stub
  // TODO(MTK): for simplicity, stub replies result directly via socket; need
  // to send the result message back to camera algorithm service through
  // its message queue for better IPC decoupling and module salability.
  void bind(::NSCam::utils::sys::FileDescriptor&& socketFd);

  // enqueue incoming messages into the message queue
  // the corresponding message handler then gets the message and handles it
  // asynchronously. the ownership of message is transferred into this function.
  void enqueueMessage(std::unique_ptr<::NSCam::ipc::Message> message);

 private:
  // one for dispatch thread, others for deque threads
  static constexpr std::size_t kThreadNumber = 1 + 4;

  // used to assure the atomic transaction of socket write operations
  // from different calling threads of a IPCClient instance
  mutable std::mutex mSocketEventHandlerLock;

  // TODO(MTK): for simplicity, stub replies result directly via socket; need
  // to send the result message back to camera algorithm service through
  // its message queue for better IPC decoupling and module salability.
  std::shared_ptr<::NSCam::ipc::SocketEventHandler> mSocketEventHandler;

  // a message table is used for deque threads look-up purpose
  // each deque thread will serve a range of GIDs, and deque threads
  // are being notified by dispatch thread's update operation
  std::unique_ptr<NSCam::ipc::MessageTable> mMsgTablePtr;
  std::list<std::shared_ptr<NSCam::ipc::DequeHandler> > mDequeHandlerList;

  std::unique_ptr<::NSCam::ipc::utils::ThreadPool> mThreadPool;
  ::NSCam::utils::sys::FileDescriptor mSocketFd;
  // a message queue shared from a worker thread
  std::atomic<::NSCam::ipc::MessageLoop*> mMessageLoop;

  // a monotonically increasing message ID
  static std::atomic<uint32_t> sNextMessageId;

  // the entry point of the service implementations
  CameraAlgorithmOps mOpsImpl;

  // dispatch messages from message queue
  class HandlerWorker final : public ::NSCam::ipc::utils::Runnable {
   public:
    explicit HandlerWorker(CameraAlgorithmStub& parent);
    ~HandlerWorker() = default;

    void run() override;

   private:
    CameraAlgorithmStub& mParent;
  };  // class HandlerWorker

  // deque messages from message table
  class DequeWorker final : public ::NSCam::ipc::utils::Runnable {
   public:
    explicit DequeWorker(CameraAlgorithmStub& parent);
    ~DequeWorker() = default;

    void run() override;
    void process(NSCam::ipc::Message& msg);

   private:
    CameraAlgorithmStub& mParent;
  };  // class DequeWorker

  // TODO(MTK): should be changed to a real message handler that
  // 1. unmarshalls the received message and
  // 2. invokes the corresponding ICameraAlgoritm hook method and
  // 3. returns the result back to its proxy object.
  class StubMessageHandler : public ::NSCam::ipc::MessageHandler {
   public:
    explicit StubMessageHandler(CameraAlgorithmStub& parent) : mParent(parent)
    {}

    void handleMessage(std::unique_ptr<NSCam::ipc::Message> message) override;

   private:
    CameraAlgorithmStub& mParent;
  };  // class StubMessageHandler

  // perform received remote request per cmd and return result synchronously.
  int32_t onTransact(Command cmd,
                     const ::NSCam::ipc::Message& request,
                     ::NSCam::ipc::Message* result);
};  // class CameraAlgorithmStub

}  // namespace ca
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_CA_CAMERAALGORITHMSTUB_H_
