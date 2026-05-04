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

#define LOG_TAG "SocketEventHandler"

#include <mtkcam-core/ipc/utils/Log.h>
#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/SocketEventHandler.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

namespace NSCam {
namespace ipc {

using std::chrono_literals::operator""s;

using ::NSCam::ipc::EventHandler;
using ::NSCam::ipc::EventType;
using ::NSCam::ipc::Message;
using ::NSCam::ipc::UnixDomainSocket;
using ::NSCam::ipc::utils::Runnable;
using ::NSCam::ipc::utils::Thread;
using ::NSCam::utils::sys::FileDescriptor;

SocketEventHandler::SocketEventHandler(FileDescriptor&& socketFd,
                                       EventType eventType)
    : EventHandler(socketFd.get(), eventType) {
  mUds.bind(std::move(socketFd));
}

SocketEventHandler::~SocketEventHandler() {}

void SocketEventHandler::handleEvent() {
  if (!mRunnable) {
    CAM_ULOGME("The runnable is invalid, do nothing");
    return;
  }

  // create worker thread for the first time
  mRunnable->run();
}

void SocketEventHandler::setRunnable(
    std::shared_ptr<::NSCam::ipc::utils::Runnable> runnable) {
  mRunnable = runnable;
}

int SocketEventHandler::sendMessage(const Message& message) {
  // send the Message instance over the Unix Domain socket.
  int retval = mUds.send(message);
  if (retval != 0) {
    CAM_ULOGME("send string failed (%s)", strerror(-retval));
  }
  return retval;
}

int SocketEventHandler::receiveMessage(Message* message) {
  int retval = mUds.recv(message);
  if (retval != 0) {
    CAM_ULOGME("receive string failed(%s)", strerror(-retval));
  }
  return retval;
}

bool SocketEventHandler::setString(const std::string& str, Message* result) {
  if (!result) {
    CAM_ULOGME("invalid result message");
    return false;
  }

  // copy a string message into a Message instance.
  const size_t msgSizeIncludingTerminatingNull = str.size() + 1;
  result->setHeader(SocketEventHandler::kMaximumPayloadSize, 0);
  Message::Payload payload;
  {
    payload.data.resize(SocketEventHandler::kMaximumPayloadSize);
    std::copy(str.c_str(), str.c_str() + msgSizeIncludingTerminatingNull,
              payload.data.begin());
  }
  result->setPayload(payload);

  return true;
}

void SocketEventHandler::sendString(const std::string& str) {
  Message message;
  setString(str, &message);
  sendMessage(message);
}

std::string SocketEventHandler::receiveString() {
  Message message;
  receiveMessage(&message);
  Message::Payload receivedPayload = message.payload();

  return receivedPayload.data.size() > 0 ?
    std::string(reinterpret_cast<const char*>(
      receivedPayload.data.data()), receivedPayload.data.size()) :
    std::string();
}

}  // namespace ipc
}  // namespace NSCam
