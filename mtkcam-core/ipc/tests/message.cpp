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

#define LOG_TAG "message_test"

#include <stdint.h>

#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/MessageHandler.h>
#include <mtkcam-core/ipc/utils/Log.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtkcam-interfaces/utils/sys/SharedMemory.h>

#include <internal/ipc/tests/TestBase.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

namespace NSCam {
namespace testing {

using ::NSCam::ipc::Message;
using ::NSCam::ipc::MessageHandler;
using ::NSCam::utils::sys::FileDescriptor;
using ::NSCam::utils::sys::SharedMemory;

/**
 * This test fixture is for testing class Message.
 */
class MessageTest : public TestBase {
 public:
  enum IPCCommand {
    INIT = 1,
  };

  struct COMMON_PARAM {
    int32_t index;
    int32_t handle;
  };

  struct INIT_PARAM {
    COMMON_PARAM common;
    int32_t reserved;
  };
};  // class MessageTest

TEST_F(MessageTest, CreateMessage) {
  Message msg;
  INIT_PARAM param;

  // use case: set message header
  msg.setHeader(UINT32_MAX, IPCCommand::INIT, Message::Flag::ASYNC,
                sizeof(INIT_PARAM), 0);
  EXPECT_TRUE(msg.id() == UINT32_MAX);
  EXPECT_TRUE(msg.type() == IPCCommand::INIT);
  EXPECT_TRUE(msg.flags() == Message::Flag::ASYNC);
  EXPECT_TRUE(msg.dataCount() == sizeof(INIT_PARAM));
  EXPECT_EQ(msg.fileDescriptorCount(), 0);
  EXPECT_TRUE(msg.isAsync());
  EXPECT_TRUE(!msg.isReply());
  EXPECT_TRUE(msg.header().first != nullptr);
  EXPECT_NE(msg.header().second, 0);

  // use case: reset message's flag
  const uint32_t originalFlags = msg.clearFlags();
  EXPECT_TRUE(originalFlags == Message::Flag::ASYNC);
  EXPECT_TRUE(msg.flags() == Message::Flag::NONE);

  // use case: create a message with an existing header data
  std::vector<std::uint8_t> data;
  auto header = msg.header();
  data.resize(header.second);

  const uint8_t* header_begin = reinterpret_cast<const uint8_t*>(header.first);
  std::copy(header_begin, header_begin + header.second, data.begin());

  Message msg2;
  msg2.setHeader(data);
  auto header2 = msg2.header();

  EXPECT_TRUE(header.second == header2.second);
  EXPECT_EQ(std::memcmp(header.first, header2.first, header.second), 0);

  // use case: set message payload

  Message::Payload payload;
  size_t payload_offset = 0;

  // copy data into payload
  struct DUMMY_DATA {
    int32_t foo;
    int8_t bar;
    int64_t foobar;
  };

  DUMMY_DATA dummy_data{std::numeric_limits<int32_t>::max(),
                        std::numeric_limits<int8_t>::max(),
                        std::numeric_limits<int64_t>::max()};

  const Message::Payload::DataType* source_payload_data_begin =
      reinterpret_cast<const Message::Payload::DataType*>(&dummy_data);
  payload_offset += sizeof(dummy_data);

  payload.data.resize(payload_offset);
  std::copy(source_payload_data_begin,
            source_payload_data_begin + payload_offset, payload.data.begin());

  // check the integrity of copied dummy data in a message payload
  const DUMMY_DATA& copied_dummy_data =
      *reinterpret_cast<const DUMMY_DATA*>(payload.data.data());
  EXPECT_TRUE(dummy_data.foo == copied_dummy_data.foo);
  EXPECT_TRUE(dummy_data.bar == copied_dummy_data.bar);
  EXPECT_TRUE(dummy_data.foobar == copied_dummy_data.foobar);

  CAM_ULOGMD("copy dummy data (size:%zu) into payload (size:%zu)",
             payload_offset, payload.data.size());

  // copy fds into payload
  // 1. create shared memory file descriptors
  FileDescriptor shmFd1 = SharedMemory::allocate("MessageTest", 4);
  FileDescriptor shmFd2(shmFd1.dup()), shmFd3(shmFd1.dup()),
      shmFd4(shmFd1.dup()), shmFd5(shmFd1.dup());
  payload.fds.push_back(shmFd1.get());
  payload.fds.push_back(shmFd2.get());
  payload.fds.push_back(shmFd3.get());
  payload.fds.push_back(shmFd4.get());
  payload.fds.push_back(shmFd5.get());

  CAM_ULOGMD("copy fds (%d %d %d %d %d) into payload (size:%zu)", shmFd1.get(),
             shmFd2.get(), shmFd3.get(), shmFd4.get(), shmFd5.get(),
             payload.fds.size() * sizeof(Message::Payload::FdType));

  // set payload into a message
  Message msg3;
  msg3.setPayload(payload);

  // check the integrity of header and payload in a message
  Message::Payload payloadFromMessage = msg3.payload();

  // true if they have the same number of elements and
  // their element at the same position is the same with each other
  if (payload.data != payloadFromMessage.data) {
    if (payload.data.size() != payloadFromMessage.data.size()) {
      CAM_ULOGME("payload size(%zu) payloadFromMessage size(%zu)",
                 payload.data.size(), payloadFromMessage.data.size());
    }

    for (size_t i = 0; payload.data.size(); ++i) {
      if (payload.data.at(i) == payloadFromMessage.data.at(i))
        continue;

      CAM_ULOGME(
          "There is a data mismatch at position %zu: data(0x%x) "
          "payloadFromMessage(0x%x)",
          i, payload.data.at(i), payloadFromMessage.data.at(i));
    }

    EXPECT_TRUE(false) << "payload data are not the same";
  }

  if (payload.fds != payloadFromMessage.fds) {
    CAM_ULOGME(
        "payload open file descriptors size(%zu) payloadFromMessage size(%zu)",
        payload.fds.size(), payloadFromMessage.fds.size());

    for (size_t i = 0; payload.fds.size(); ++i) {
      if (payload.fds.at(i) == payloadFromMessage.fds.at(i))
        continue;

      CAM_ULOGME(
          "There is a fd mismatch at position %zu: data(%d) "
          "payloadFromMessage(%d)",
          i, payload.fds.at(i), payloadFromMessage.fds.at(i));
    }

    EXPECT_TRUE(false) << "payload open file descriptors are not the same";
  }
}

TEST_F(MessageTest, handleMessage) {
  std::unique_ptr<Message> message(new Message);
  Message::Payload payload;

  // use case: release open file descriptors in a message payload
  // 1. create shared memory file descriptors
  FileDescriptor shmFd = SharedMemory::allocate("MessageTest", 4);
  int shmFd1 = shmFd.dup(), shmFd2 = shmFd.dup(), shmFd3 = shmFd.dup(),
      shmFd4 = shmFd.dup(), shmFd5 = shmFd.dup();
  payload.fds.push_back(shmFd1);
  payload.fds.push_back(shmFd2);
  payload.fds.push_back(shmFd3);
  payload.fds.push_back(shmFd4);
  payload.fds.push_back(shmFd5);

  CAM_ULOGMD("copy fds (%d %d %d %d %d) into payload (size:%zu)", shmFd1,
             shmFd2, shmFd3, shmFd4, shmFd5,
             payload.fds.size() * sizeof(Message::Payload::FdType));

  // 2. set payload into a message
  message->setPayload(payload);

  // 3. invoke the default message handler to handle message
  MessageHandler handler;
  handler.handleMessage(*message);
}

}  // namespace testing
}  // namespace NSCam
