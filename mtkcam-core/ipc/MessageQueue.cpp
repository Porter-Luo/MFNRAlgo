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

#define LOG_TAG "MessageQueue"

#include <mtkcam-core/ipc/utils/Log.h>
#include <mtkcam-core/ipc/MessageQueue.h>

#include <memory>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

namespace NSCam {
namespace ipc {

MessageQueue::MessageQueue() : mMessages(), mIsExiting(false) {
  mCountingSemaphore = std::make_unique<CountingSemaphore>(1);
}

bool MessageQueue::enqueueMessage(std::unique_ptr<Message> message,
                                  std::chrono::milliseconds timeout) {
  // TODO(MTK): use timeout to realize a bounded message list
  (void)timeout;


  if (mIsExiting.load(std::memory_order_acquire)) {
    CAM_ULOGMW("message queue is exiting, skip enqueueMessage()");
    return false;
  }
  {
    std::lock_guard<std::mutex> _l(mMessagesLock);
    mMessages.push_back(std::move(message));
  }
  // signal MessageQueue thread
  mCountingSemaphore->release();
  SB_LOGD("Release Semaphore of MessageQueue");

  SB_LOGD("an available message arrived: %zu in total", mMessages.size());

  return true;
}

std::pair<bool, std::unique_ptr<Message>> MessageQueue::nextMessage(
    std::chrono::milliseconds timeout) {
  if (mIsExiting.load(std::memory_order_acquire)) {
    CAM_ULOGMW("message queue is exiting, skip nextMessage()");
    return std::make_pair(false, nullptr);
  }

  // if no next message, adpots either means depends on the value of timeout
  // 1. timeout > 0: blocking timed wait before the arrival of the next message,
  // otherwise return directly if timeout event occurs
  // 2. timeout == 0: blocking wait until the arrival of the next message
  while (true) {
    SB_LOGD("wait for the next buffer...");

    if (timeout > 0s) {
      SB_LOGD("Block to wait for signal");
      mCountingSemaphore->acquire();
      SB_LOGD("Being signaled");

      if (mIsExiting.load(std::memory_order_acquire)) {
        CAM_ULOGMW("message queue is exiting, skip nextMessage()");
        return std::make_pair(false, nullptr);
      }

      {
        std::lock_guard<std::mutex> _l(mMessagesLock);
        if (!mMessages.empty()) {
          SB_LOGD("wake up to get the next message");
          break;
        }
      }
    } else {
      SB_LOGD("Block to wait for signal");
      mCountingSemaphore->acquire();
      SB_LOGD("Being signaled");

      if (mIsExiting.load(std::memory_order_acquire)) {
        CAM_ULOGMW("message queue is exiting, cannot get the next message now");
        return std::make_pair(false, nullptr);
      }

      {
        std::lock_guard<std::mutex> _l(mMessagesLock);
        if (!mMessages.empty()) {
          SB_LOGD("wake up to get the next message");
          break;
        }
      }
    }
  }

  std::unique_ptr<Message> message;
  {
    std::lock_guard<std::mutex> _l(mMessagesLock);
    // retrieve the next message and remove it from the message queue
    message = std::move(mMessages.front());
    mMessages.pop_front();
    SB_LOGD("retrieve one message: %zu remained", mMessages.size());
  }

  return std::make_pair(false, std::unique_ptr<Message>(std::move(message)));
}

void MessageQueue::requestExit() {
  mIsExiting.store(true, std::memory_order_release);
  // signal MessageQueue thread to exit
  mCountingSemaphore->release();
  SB_LOGD("Release Semaphore of MessageQueue");
}

}  // namespace ipc
}  // namespace NSCam
