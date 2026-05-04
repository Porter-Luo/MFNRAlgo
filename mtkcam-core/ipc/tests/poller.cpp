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

#define LOG_TAG "poller_test"

#include <sys/eventfd.h>

#include <mtkcam-core/ipc/Poller.h>
#include <mtkcam-core/ipc/UnixDomainSocket.h>
#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <internal/ipc/tests/TestBase.h>

#include <chrono>
#include <thread>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

namespace NSCam {
namespace testing {

using std::chrono_literals::operator""s;
using std::chrono_literals::operator""ms;
using ::NSCam::ipc::Poller;
using ::NSCam::ipc::SocketPair;
using ::NSCam::ipc::UnixDomainSocket;
using ::NSCam::utils::sys::FileDescriptor;

/**
 * This test fixture is for testing class Thread.
 */
class PollerTest : public TestBase {
 protected:
  void compareAndShowResult(const std::vector<Poller::PollEvent>& lhs,
                            const std::vector<Poller::PollEvent>& rhs) const;
};  // class ThreadTest

void PollerTest::compareAndShowResult(
    const std::vector<Poller::PollEvent>& events,
    const std::vector<Poller::PollEvent>& registeredEvents) const {
  // true if they have the same number of elements and
  // their element at the same position is the same with each other
  if (events != registeredEvents) {
    CAM_ULOGME("events size(%zu) registeredEvents size(%zu)", events.size(),
               registeredEvents.size());

    for (size_t i = 0; i < events.size(); ++i) {
      const auto &event(events.at(i)), &registeredEvent(registeredEvents.at(i));

      if (event == registeredEvent)
        continue;

      CAM_ULOGME(
          "There is a data mismatch at position %zu: "
          "event(%d, %hu) registeredEvent(%d, %hu)",
          i, event.first, event.second, registeredEvent.first,
          registeredEvent.second);
    }

    EXPECT_TRUE(false) << "events are not the same";
  }
}

TEST_F(PollerTest, registerAndUnregisterPollEvents) {
  // create a pair of connected sockets
  SocketPair socketPair = UnixDomainSocket::createPairedSocket();

  Poller poller;

  // register events
  std::vector<Poller::PollEvent> events = {{socketPair.first.get(), POLLIN},
                                           {socketPair.second.get(), POLLIN},
                                           {socketPair.first.dup(), POLLIN},
                                           {socketPair.second.dup(), POLLIN}};

  for (const auto& event : events)
    poller.registerPollEvent(event.first, event.second);

  auto registeredEvents = poller.registeredPollEvents();
  compareAndShowResult(events, registeredEvents);

  // unregister events
  const auto& last_event = events.back();
  EXPECT_TRUE(poller.unregisterPollEvent(last_event.first));
  events.pop_back();
  registeredEvents = poller.registeredPollEvents();
  compareAndShowResult(events, registeredEvents);

  poller.clear();
  registeredEvents = poller.registeredPollEvents();
  EXPECT_TRUE(registeredEvents.empty())
      << "there should be no registered events";
}

TEST_F(PollerTest, poll) {
  // create event fd
  FileDescriptor efd(eventfd(0, 0));
  EXPECT_TRUE(efd.get() != -1) << "invalid event fd";

  // register poll event
  Poller poller;
  poller.registerPollEvent(efd.get(), POLLIN);

  // event fd helpers
  auto writeEventFd = [this](int eventFd, uint64_t increment) {
    std::this_thread::sleep_for(100ms);

    ssize_t bytes_sent = 0;
    do {
      bytes_sent = ::write(eventFd, &increment, sizeof(increment));
    } while (bytes_sent == -1 && errno == EINTR);

    CAM_ULOGMD("event fd write increment by(%" PRIu64 ")", increment);
  };

  auto readEventFd = [this](int eventFd) {
    uint64_t value = 0;
    ssize_t bytes_received = 0;
    do {
      bytes_received = ::read(eventFd, &value, sizeof(value));
    } while (bytes_received == -1 && errno == EINTR);

    if (bytes_received != sizeof(value)) {
      CAM_ULOGM_ASSERT(false, "handle exit event failed (%s)", strerror(errno));
    }

    CAM_ULOGMD("event fd read value(%" PRIu64 ")", value);

    return value;
  };

  uint64_t writtenValue = 1, readValue = 0;

  // create thread to write event fd
  std::thread workerThread(writeEventFd, efd.get(), writtenValue);

  std::vector<Poller::PollEvent> resultPollfds;
  while (true) {
    CAM_ULOGMD("start poll");

    resultPollfds = poller.poll(1s);
    if (!resultPollfds.empty()) {
      CAM_ULOGMD("exit poll");
      break;
    }

    CAM_ULOGMD("poll again...");
  }

  const Poller::PollEvent& revent(resultPollfds.front());
  if (revent.first == efd.get() && ((revent.second & POLLIN) == POLLIN)) {
    readValue = readEventFd(revent.first);
  } else {
    CAM_ULOGME(
        "poll event fd failed: "
        "resultPollfds size(%zu) eventFD(%d) revents(%hu)",
        resultPollfds.size(), revent.first, revent.second);
  }

  if (workerThread.joinable())
    workerThread.join();

  EXPECT_EQ(writtenValue, readValue);
}

}  // namespace testing
}  // namespace NSCam
