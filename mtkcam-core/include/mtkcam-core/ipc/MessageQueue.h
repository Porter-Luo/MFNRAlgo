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

#ifndef INCLUDE_MTKCAM_CORE_IPC_MESSAGEQUEUE_H_
#define INCLUDE_MTKCAM_CORE_IPC_MESSAGEQUEUE_H_

#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/CountingSemaphore.h>

#include <chrono>
#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <utility>

namespace NSCam {
namespace ipc {

using std::chrono_literals::operator""s;

class MessageQueue {
 public:
  MessageQueue();
  virtual ~MessageQueue() = default;

  // Append a message onto the end of the message queue.
  // @param message A new message to be sent into the message queue.
  // @param timeout Specify the number of milliseconds that
  // the enqueueMessage() call should be blocked.
  // The default timeout is indefinite which means the enqueueMessage() call
  // will be blocked until available space in the queue.
  // @return Returns true after the message is appended into the message queue,
  // otherwise return false when the message queue is quitting.
  bool enqueueMessage(std::unique_ptr<Message> message,
                      std::chrono::milliseconds timeout = 0s);

  // Returns the next message if the message queue is not empty and the
  // message queue is not quitting.
  // The caller takes ownership of the returned message.
  // @param timeout Specify the number of milliseconds that
  // the nextMessage() call should be blocked.
  // The default timeout is infinite, which means the nextMessage() call
  // will be blocked until there is at least an available message or the
  // message queue is exiting.
  // @return Returns an unique_ptr which owns the next message or
  // points to nullptr if either timeout occurs (the first element is true) or
  // the message queue is exiting (with the first element is false).
  std::pair<bool, std::unique_ptr<Message>> nextMessage(
      std::chrono::milliseconds timeout = 0s);

  void requestExit();

 private:
  static constexpr std::chrono::milliseconds kAvailableMessageTimeout =
      std::chrono::milliseconds(10000);  // 10 seconds

  mutable std::mutex mMessagesLock;
  std::list<std::unique_ptr<Message>> mMessages;

  std::condition_variable mAvailableMessageCondition;
  std::unique_ptr<CountingSemaphore> mCountingSemaphore;

  std::atomic_bool mIsExiting;
};  // class MessageQueue

}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_MESSAGEQUEUE_H_
