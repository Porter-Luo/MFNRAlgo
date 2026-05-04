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

#define LOG_TAG "MessageHandler"

#include "mtkcam-core/ipc/MessageHandler.h"

#include <unistd.h>
#include <memory>

#include "mtkcam-core/ipc/utils/Log.h"

namespace NSCam {
namespace ipc {

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

using ::NSCam::ipc::Message;
using ::NSCam::ipc::MessageHandler;

MessageHandler::MessageHandler() {}

MessageHandler::~MessageHandler() {}

void MessageHandler::handleMessage(Message& message) {
  // close all open file descriptors in a message payload
  Message::Payload payload = message.payload();
  std::for_each(payload.fds.begin(), payload.fds.end(),
                [](Message::Payload::FdType& fd) {
                  SB_LOGD("close fd(%d)", fd);
                  ::close(fd);
                });

  // reset the file descriptor count to 0 of the message header
  message.setHeader(message.dataCount(), 0);
  CAM_ULOGM_ASSERT(
      message.fileDescriptorCount() == 0,
      "cannot reset the file descriptor count to 0 of a message header");
}

void MessageHandler::handleMessage(std::unique_ptr<Message> msg) {
  // close all open file descriptors in a message payload
  Message::Payload payload = msg->payload();
  std::for_each(payload.fds.begin(), payload.fds.end(),
                [](Message::Payload::FdType& fd) {
                  SB_LOGD("close fd(%d)", fd);
                  ::close(fd);
                });

  // reset the file descriptor count to 0 of the message header
  msg->setHeader(msg->dataCount(), 0);
  CAM_ULOGM_ASSERT(
      msg->fileDescriptorCount() == 0,
      "cannot reset the file descriptor count to 0 of a message header");
}

}  // namespace ipc
}  // namespace NSCam
