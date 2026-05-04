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

#ifndef HW_AOV_INC_SYS_DEVMONITOR_H_
#define HW_AOV_INC_SYS_DEVMONITOR_H_

#include <cstdint>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <atomic>
#include <mutex>
#include <thread>

#include "SystemLog.h"
#include "EventMonitor.h"
#include "SystemCall.h"

class DevMonitor: public EventMonitor {
 public:
  explicit DevMonitor(const char* name, int trace, int timeout = 3000);

  DevMonitor(const DevMonitor&) = delete;

  DevMonitor(DevMonitor&&) = delete;

  DevMonitor& operator=(const DevMonitor&) = delete;

  DevMonitor& operator=(DevMonitor&&) = delete;

  ~DevMonitor();

  void attach(EventObserver& observer, int) {
    bool added = false;
    int fd = -1;
    int count = 0;

    while (fd_lock_.test_and_set(std::memory_order_acquire)) {}

    fd = observer.getEventFD();
    if (observers_.find(fd) == observers_.end()) {
      observers_[fd] = &observer;

      poll_count_[fd] = 1;
    } else {
      poll_count_[fd]++;
    }

    if (poll_count_[fd] == 1) {
      struct epoll_event event;
      event.events = observer.getEventType();
      event.data.fd = fd;
      int ret = SystemCall::epollCtl(epoll_fd_, EPOLL_CTL_ADD, fd, &event);
      if (ret < 0) {
        fd_lock_.clear(std::memory_order_release);
        LOG_ERR("failed to add epoll fd(%d): %d", fd, ret);
        return;
      }

      added = true;
    }

    fd_lock_.clear(std::memory_order_release);

    if (added) {
      std::unique_lock<std::mutex> lock(mutex_);
      count = fd_count_.fetch_add(1, std::memory_order_release);
    }

    condition_.notify_one();

    if (trace_log_ && added) {
      LOG_INF("%s: aov event fd added: %d", epoll_name_.c_str(), fd);
    }
  }

  void detach(EventObserver& observer, int) {
    bool deled = false;
    int fd = -1;

    while (fd_lock_.test_and_set(std::memory_order_acquire)) {}

    fd = observer.getEventFD();
    if (observers_.find(fd) == observers_.end()) {
      fd_lock_.clear(std::memory_order_release);
      LOG_ERR("failed to find observer: %d", fd);
      return;
    } else {
      poll_count_[fd]--;
    }

    if (poll_count_[fd] <= 0) {
      observers_.erase(fd);
      poll_count_.erase(fd);

      int ret = SystemCall::epollCtl(epoll_fd_, EPOLL_CTL_DEL, fd, NULL);
      if (ret < 0) {
        fd_lock_.clear(std::memory_order_release);
        LOG_ERR("failed to remove epoll fd(%d): %d", fd, ret);
        return;
      }

      deled = true;

      (void)fd_count_.fetch_sub(1, std::memory_order_release);
    }

    fd_lock_.clear(std::memory_order_release);

    if (trace_log_ && deled) {
      LOG_INF("%s: aov evant fd deled: %d", epoll_name_.c_str(), fd);
    }

    // condition_.notify_one();
  }

  int waitEvent();

  int notifyEvent(EventType event, int);

 private:
  bool isInterrupt(const uint32_t events);

  bool notifyComplete(struct epoll_event events[], int count);

  void notifyTimeout();

  const std::string epoll_name_;
  int trace_log_;
  int epoll_fd_;
  int event_fd_;
  std::unordered_map<int, EventObserver*> observers_;
  std::unordered_map<int, int> poll_count_;
  std::atomic_flag fd_lock_;
  std::mutex mutex_;
  std::condition_variable condition_;
  std::atomic<int> fd_count_;
  std::atomic<bool> stopped_;
  int timeout_;
};

#endif  // HW_AOV_INC_SYS_DEVMONITOR_H_
