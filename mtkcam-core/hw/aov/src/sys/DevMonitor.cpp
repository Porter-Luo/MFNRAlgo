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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#include <algorithm>
#include <utility>
#include <vector>

#include "DevMonitor.h"

DevMonitor::DevMonitor(const char *name, int trace, int timeout)
  : epoll_name_(((name == nullptr)? "": name)),
    trace_log_(trace),
    fd_lock_(ATOMIC_FLAG_INIT),
    fd_count_(0),
    stopped_(false),
    timeout_(timeout) {
  event_fd_ = SystemCall::eventFD(0, EFD_CLOEXEC | EFD_NONBLOCK);
  if (event_fd_ < 0) {
      LOG_ERR("failed to create event fd: %d", event_fd_);
      assert(0);
  }

  if (timeout <= 0) {
    timeout = 3000;  // Default 3ms
  }

  epoll_fd_ = SystemCall::epollCreate(1024);
  if (epoll_fd_ < 0) {
      LOG_ERR("failed to create epoll fd: %d", epoll_fd_);
      assert(0);
  }

  struct epoll_event event;
  event.events = EPOLLIN;
  event.data.fd = event_fd_;
  int ret = SystemCall::epollCtl(epoll_fd_, EPOLL_CTL_ADD, event_fd_, &event);
  if (ret < 0) {
      LOG_ERR("failed to add event to epoll fd: %d", ret);
      assert(0);
  }

  fd_count_.store(1, std::memory_order_release);
}

DevMonitor::~DevMonitor() {
  if (epoll_fd_ != -1) {
    SystemCall::close(epoll_fd_);
    epoll_fd_ = -1;
  }

  if (event_fd_ != -1) {
    SystemCall::close(event_fd_);
    event_fd_ = -1;
  }
}

bool DevMonitor::isInterrupt(const uint32_t events) {
  if (!(events & EPOLLIN)) {
    return 0;
  }

  uint64_t value;
  ssize_t ret = SystemCall::read(event_fd_, &value, sizeof(value));
  if (ret != sizeof(value)) {
    LOG_ERR("failed to read event fd: %ld", ret);
    return -1;
  }

  EventType event = static_cast<EventType>(value);
  if (event == EventMonitor::TERMINATE) {
    return true;
  }

  return false;
}

bool DevMonitor::notifyComplete(struct epoll_event events[], int count) {
  for (int index = 0; index < count; index++) {
    int fd = events[index].data.fd;

    if (fd == event_fd_) {
      bool status = isInterrupt(events[index].events);
      if (status == true) {
        return false;
      }
    } else {
      EventObserver* observer = nullptr;

      while (fd_lock_.test_and_set(std::memory_order_acquire)) {}
      auto itor = observers_.find(fd);
      if (itor != observers_.end()) {
        observer = itor->second;
      }
      fd_lock_.clear(std::memory_order_release);

      if (observer != nullptr) {
        int revents = events[index].events;
        int oevents = observer->getEventType();

        if (events[index].events & EPOLLERR) {
          LOG_ERR("invalid epoll event fd: %d", fd);
          (void)epoll_ctl(epoll_fd_, EPOLL_CTL_DEL, fd, NULL);
        } else if (revents & oevents) {
          if (trace_log_) {
            LOG_INF("got epoll event fd done: %d", fd);
          }

          UserCookie* cookie = observer->getCookie();
          if (cookie) {
            cookie->dumpInfo();
          } else if (oevents & (EPOLLIN | EPOLLOUT)) {
            LOG_INF("invalid null event cookie: %d", fd);
          }

          observer->notifyEvent(EventObserver::NOTIFY_COMPLETED, trace_log_);
        } else {
          if (trace_log_) {
            LOG_INF("incomplete(%d/%d) event fd(%d)",
              oevents, revents, fd);
          }
        }
      } else {
        LOG_ERR("failed to find observer for request: %d", fd);
      }
    }
  }

  return false;
}

void DevMonitor::notifyTimeout() {
  std::vector<EventObserver*> objects;

  while (fd_lock_.test_and_set(std::memory_order_acquire)) {}
  std::transform(observers_.begin(),
                 observers_.end(),
                 std::back_inserter(objects),
    [](const std::pair<int, EventObserver*> &item) {
      return item.second;
    });
  fd_lock_.clear(std::memory_order_release);

  LOG_ERR("notify timeout condition");

  for (const auto& itor : objects) {
    itor->notifyEvent(EventObserver::NOTIFY_TIMEOUT);
  }
}

int DevMonitor::waitEvent() {
  struct epoll_event events[64];

  while (false == stopped_.load(std::memory_order_acquire)) {
    LOG_DBG("Active wait+");

    int count = 0;
    while (fd_count_.load(std::memory_order_acquire) <= 1) {
      std::unique_lock<std::mutex> lock(mutex_);

      if (trace_log_) {
        if (condition_.wait_for(
          lock, std::chrono::milliseconds(1000), [&] { return (
            (true == stopped_.load(std::memory_order_acquire)) ||
            (fd_count_.load(std::memory_order_acquire) > 1)); })) {
          LOG_INF("finished waitting request");
          break;
        } else {
          count += 1000;
          LOG_INF("%s don't get request for %d ms", epoll_name_.c_str(), count);
        }
      } else {
        condition_.wait(
          lock, [&] { return (
            (true == stopped_.load(std::memory_order_acquire)) ||
            (fd_count_.load(std::memory_order_acquire) > 1)); });
      }
    }

    if (true == stopped_.load(std::memory_order_acquire)) {
      return 0;
    }

    LOG_VRB("epoll wait(%d)+", fd_count_.load(std::memory_order_acquire));
    int ret = SystemCall::epollWait(epoll_fd_, &events[0], 64, timeout_);
    LOG_VRB("epoll wait(%d)-", fd_count_.load(std::memory_order_acquire));

    LOG_VRB("event %d ready", ret);

    if (true == stopped_.load(std::memory_order_acquire)) {
      return 0;
    } else if (ret < 0) {
      if (ret != -EINTR) {
        return ret;
      } else {
        continue;
      }
    } else if (ret == 0) {
      notifyTimeout();
      ret = -ETIME;
      return ret;
    } else {
      bool timeout = notifyComplete(events, ret);
      if (timeout) {
        return -ETIME;
      }
    }
  }

  return 0;
}

int DevMonitor::notifyEvent(EventType event, int) {
  if (EventMonitor::TERMINATE == event) {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      stopped_.store(true, std::memory_order_release);
    }

    uint64_t value = static_cast<uint64_t>(event);
    ssize_t ret = SystemCall::write(event_fd_, &value, sizeof(value));
    if (ret != sizeof(value)) {
      LOG_ERR("failed to write event fd: %ld", ret);
      return -1;
    }

    condition_.notify_one();
  }

  return 0;
}
