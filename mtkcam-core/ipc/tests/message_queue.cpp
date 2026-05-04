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

#define LOG_TAG "message_queue_test"

#include <mtkcam-core/ipc/Message.h>
#include <mtkcam-core/ipc/MessageLoop.h>

#include <mtkcam-core/ipc/MessageQueue.h>
#include <mtkcam-core/ipc/utils/Thread.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <internal/ipc/tests/TestBase.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

namespace NSCam {
namespace testing {

using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;
using ::NSCam::ipc::Message;
using ::NSCam::ipc::MessageQueue;
using ::NSCam::ipc::utils::Runnable;
using ::NSCam::ipc::utils::Thread;

/**
 * This test fixture is for testing class MessageQueue.
 */
class MessageQueueTest : public TestBase {
 public:
  enum TestCommand {
    ECHO = 1,
  };

  struct ECHO_PARAM {
    uint32_t messageNumber;
  };
};  // class MessageQueueTest

class MessageProducer : public Runnable {
 public:
  // the message producer will reseat its message queue into the shared object
  explicit MessageProducer(std::atomic<MessageQueue*>& messageQueue);
  ~MessageProducer();
  void run() override;

 private:
  friend class MessageConsumer;

  constexpr static int MAXIMUM_MESSAGE_PER_THREAD = 10;
  static std::atomic_uint32_t sMessageNumber;
  std::atomic_bool mIsRunning;
  pid_t mTid;
  std::atomic<MessageQueue*>& mMessageQueue;
};

std::atomic_uint32_t MessageProducer::sMessageNumber = 0;

class MessageConsumer : public Runnable {
 public:
  explicit MessageConsumer(std::atomic<MessageQueue*>& messageQueue);
  ~MessageConsumer();
  void run() override;

 private:
  std::atomic_bool mIsRunning;
  pid_t mTid;
  std::atomic<MessageQueue*>& mMessageQueue;
};

MessageProducer::MessageProducer(std::atomic<MessageQueue*>& messageQueue)
    : mIsRunning(false), mTid(-1), mMessageQueue(messageQueue) {}

MessageProducer::~MessageProducer() {}

void MessageProducer::run() {
  if (mIsRunning.load(std::memory_order_acquire)) {
    CAM_ULOGMW("[MessageProducer] Thread %d is running, do nothing", mTid);
  }

  // initialize thread information
  mIsRunning.store(true, std::memory_order_release);
  mTid = Thread::myThread()->id();

  CAM_ULOGMD("[MessageProducer] Start Thread %d", mTid);

  // produce message
  int messageProduced = 0;
  while (messageProduced < MessageProducer::MAXIMUM_MESSAGE_PER_THREAD) {
    std::unique_ptr<Message> msg(new Message);

    const size_t payload_offset = sizeof(MessageQueueTest::ECHO_PARAM);
    msg->setHeader(UINT32_MAX,  // dummy message ID
                   MessageQueueTest::TestCommand::ECHO, Message::Flag::ASYNC,
                   payload_offset, 0);
    MessageQueueTest::ECHO_PARAM echo_param{++MessageProducer::sMessageNumber};
    Message::Payload payload;
    payload.data.resize(payload_offset);
    const Message::Payload::DataType* source_payload_data_begin =
        reinterpret_cast<const Message::Payload::DataType*>(&echo_param);
    std::copy(source_payload_data_begin,
              source_payload_data_begin + payload_offset, payload.data.begin());
    msg->setPayload(payload);

    if (mMessageQueue.load()->enqueueMessage(std::move(msg))) {
      CAM_ULOGMD("[MessageProducer] append message %u",
                 echo_param.messageNumber);
      ++messageProduced;
    } else {
      CAM_ULOGME("[MessageProducer] message queue leaves us, exit now...");
      break;
    }

    // message production rate: 1 message per 33 milliseconds
    std::this_thread::sleep_for(33ms);
  }

  CAM_ULOGMD("[MessageProducer] Stop Thread %d", mTid);
}

MessageConsumer::MessageConsumer(std::atomic<MessageQueue*>& messageQueue)
    : mIsRunning(false), mTid(-1), mMessageQueue(messageQueue) {}

MessageConsumer::~MessageConsumer() {}

void MessageConsumer::run() {
  if (mIsRunning.load(std::memory_order_acquire)) {
    CAM_ULOGMW("[MessageConsumer] Thread %d is running, do nothing", mTid);
  }

  // initialize thread information
  mIsRunning.store(true, std::memory_order_release);
  mTid = Thread::myThread()->id();

  CAM_ULOGMD("[MessageConsumer] Start Thread %d", mTid);

  // reseat my message queue into the shared object
  mMessageQueue.store(Thread::myMessageLoop()->messageQueue(),
                      std::memory_order_relaxed);

  // consume message
  int messageConsumed = 0;
  do {
    auto msg = mMessageQueue.load()->nextMessage();

    if (msg.first == false && !msg.second) {  // message queue is exiting
      CAM_ULOGMW("[MessageConsumer] message queue leaves us, exit now...");
      break;
    } else if (msg.first == true && !msg.second) {  // timeout
      CAM_ULOGMW("[MessageConsumer] no available message, wait again...");
      continue;
    } else {  // the next message is available
      ++messageConsumed;
    }

    // retrieve parameters from message payload
    Message::Payload payloadFromMessage = msg.second->payload();
    const Message::Payload::DataType* payload_data_begin =
        reinterpret_cast<const Message::Payload::DataType*>(
            payloadFromMessage.data.data());
    const std::size_t data_offset = payloadFromMessage.data.size();

    std::vector<Message::Payload::DataType> data;
    data.resize(data_offset);
    std::copy(payload_data_begin, payload_data_begin + data_offset,
              data.begin());

    const MessageQueueTest::ECHO_PARAM& echo_param =
        *reinterpret_cast<const MessageQueueTest::ECHO_PARAM*>(data.data());

    CAM_ULOGMD("[MessageConsumer] retrieve message %u",
               echo_param.messageNumber);
  } while (true);

  // check equality of the received messages
  EXPECT_EQ(messageConsumed, MessageProducer::MAXIMUM_MESSAGE_PER_THREAD);

  CAM_ULOGMD("[MessageConsumer] Stop Thread %d", mTid);
}

// use case: queue and get the next message with different threads
TEST_F(MessageQueueTest, Concurrency) {
  // a message queue owned by the consumer thread and
  // shared with the producer thread.
  // the lifetime of the message queue belongs to thread storage duration
  std::atomic<MessageQueue*> messageQueue(nullptr);

  // create and start consumer thread
  Thread consumerThread(Thread(new MessageConsumer(messageQueue), true));
  consumerThread.start();

  // wait consumer thread's message queue
  while (!messageQueue.load(std::memory_order_relaxed)) {}

  // pass consumer thread's message queue to the producer thread
  Thread producerThread(Thread(new MessageProducer(messageQueue), true));
  producerThread.start();

  // wait for 1 second for thread creation and message consumption
  std::this_thread::sleep_for(1s);

  // stop message queue
  messageQueue.load(std::memory_order_relaxed)->requestExit();

  // wait for consumer thread
  consumerThread.wait();

  // wait for producer thread
  producerThread.wait();
}

}  // namespace testing
}  // namespace NSCam
