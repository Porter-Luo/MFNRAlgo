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

#define LOG_TAG "MessageLoop"

#include <mtkcam-core/ipc/MessageHandler.h>
#include <mtkcam-core/ipc/MessageLoop.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <utility>

namespace NSCam {
namespace ipc {

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

MessageLoop::MessageLoop() : mMessageQueue(), mMessageDispatched(0) {}

MessageLoop::~MessageLoop() {}

void MessageLoop::requestExit() {
  // request the message queue to exit
  mMessageQueue.requestExit();
}

void MessageLoop::dispatchMessages() {
  // Retrieve the next message from the message queue and dispatch the message
  // to the correspoding handler for processing.
  // Break the loop if the message queue is exiting.
  do {
    auto msg = mMessageQueue.nextMessage();

    if (msg.first == false && !msg.second) {  // message queue is exiting
      CAM_ULOGMW("message queue leaves us, exit now...");
      break;
    } else if (msg.first == true && !msg.second) {  // timeout
      CAM_ULOGMW("no available message, wait again...");
      continue;
    } else {  // the next message is available
      ++mMessageDispatched;
      // dispatch the message to the correspoding handler for processing if
      // applicable
      if (msg.second->mHandler)
        msg.second->mHandler->handleMessage(std::move(msg.second));

      SB_LOGD("(%d message dispatched) -", mMessageDispatched);
    }
  } while (true);
}

MessageQueue* MessageLoop::messageQueue() {
  return &mMessageQueue;
}

}  // namespace ipc
}  // namespace NSCam
