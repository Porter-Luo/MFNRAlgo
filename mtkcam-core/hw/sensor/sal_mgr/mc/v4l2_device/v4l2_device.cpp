/*
 * Copyright (C) 2013-2017 Intel Corporation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

// Copyright 2018 The Chromium OS Authors. All rights reserved.
// Use of this source code is governed by a BSD-style license that can be
// found in the LICENSE file.

#define LOG_TAG "MtkCam/V4L2Device"

#include "v4l2_device/v4l2_device.h"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <utility>
#include <cinttypes>

#include "v4l2_device/common.h"

#ifdef LOG_TAG
#endif

V4L2Device::V4L2Device(const std::string name)
    : name_(name),
      fd_(-1),
      nodetype_(videonode_type) {}

V4L2Device::V4L2Device(const std::string name, Nodetype type)
    : name_(name),
      fd_(-1),
      nodetype_(type) {
    VLOGD("name %s, fd %d, type %d", name_.c_str(), fd_, nodetype_);
}

V4L2Device::~V4L2Device() {
  if (IsOpened()) {
    V4L2Device::Close();
  }
}

int V4L2Device::Open(int flags) {
  if (IsOpened()) {
    VLOGW("Device is already opened");
    return 0;
  }

  struct stat st = {};
  if (stat(name_.c_str(), &st) == -1) {
    VLOGE("Error stat video device");
    return -ENODEV;
  }
  if (!S_ISCHR(st.st_mode)) {
    VLOGE("%s is not a device", name_.c_str());
    return -ENODEV;
  }

  fd_ = ::open(name_.c_str(), flags);
  if (fd_ < 0) {
    VLOGE("Error opening video device %s", name_.c_str());
    return -errno;
  }
  return 0;
}

int V4L2Device::Close() {
  if (!IsOpened()) {
    VLOGE("Device is not opened!");
    return -EINVAL;
  }

  int ret = ::close(fd_);
  if (ret < 0) {
    VLOGE("Error closing video device %s", name_.c_str());
    return ret;
  }

  fd_ = -1;
  return 0;
}

int V4L2Device::SubscribeEvent(int event) {
  if (!IsOpened()) {
    VLOGE("Device %s already closed. Do nothing.", name_.c_str());
    return -1;
  }

  struct v4l2_event_subscription sub = {};
  sub.type = event;
  int ret = ::ioctl(fd_, VIDIOC_SUBSCRIBE_EVENT, &sub);
  if (ret < 0) {
    VLOGE("Error subscribing event 0x%08x", event);
    return ret;
  }

  return ret;
}

int V4L2Device::UnsubscribeEvent(int event) {
  if (!IsOpened()) {
    VLOGE("Device %s already closed. Do nothing.", name_.c_str());
    return -1;
  }

  struct v4l2_event_subscription sub = {};
  sub.type = event;

  int ret = ::ioctl(fd_, VIDIOC_UNSUBSCRIBE_EVENT, &sub);
  if (ret < 0) {
    VLOGE("Error unsubscribing event 0x%08x", event);
    return ret;
  }

  return ret;
}

int V4L2Device::DequeueEvent(struct v4l2_event* event) {
  if (!event) {
    return -EINVAL;
  }

  if (!IsOpened()) {
    VLOGE("Device %s already closed. Do nothing.", name_.c_str());
    return -1;
  }

  int ret = ::ioctl(fd_, VIDIOC_DQEVENT, event);
  if (ret < 0) {
    VLOGE("error dequeuing event");
    return ret;
  }

  return ret;
}

int V4L2Device::SetControl(struct v4l2_ext_control* ext_control,
                           int request_fd) {
  if (!IsOpened()) {
    VLOGE("Invalid device state (CLOSED)");
    return -EINVAL;
  }
  struct v4l2_ext_controls controls = {};
  if (request_fd < 0) {
    controls.ctrl_class = V4L2_CTRL_ID2CLASS(ext_control->id);
  } else {
    controls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
  }
  controls.count = 1;
  controls.request_fd = request_fd;
  controls.controls = ext_control;
  return ::ioctl(fd_, VIDIOC_S_EXT_CTRLS, &controls);
}

int V4L2Device::TryControl(struct v4l2_ext_control* ext_control) {
  struct v4l2_ext_controls controls = {};
  controls.ctrl_class = V4L2_CTRL_ID2CLASS(ext_control->id);
  controls.count = 1;
  controls.controls = ext_control;
  int ret = ::ioctl(fd_, VIDIOC_TRY_EXT_CTRLS, &controls);
  if (ret < 0) {
    ret = -errno;
    VLOGE("Failed for device %s control %d: %s(%d)",
          name_.c_str(), ext_control->id,
          strerror(-ret), -ret);
  }
  return ret;
}

int V4L2Device::GetControl(struct v4l2_ext_control* ext_control) {
  struct v4l2_ext_controls controls = {};
  controls.ctrl_class = V4L2_CTRL_ID2CLASS(ext_control->id);
  controls.count = 1;
  controls.controls = ext_control;

  int ret = ::ioctl(fd_, VIDIOC_G_EXT_CTRLS, &controls);
  if (ret != 0) {
    ret = -errno;
    VLOGE("Failed for device %s control %d: %s(%d)",
          name_.c_str(), ext_control->id,
          strerror(-ret), -ret);
  }
  return ret;
}

int V4L2Device::QueryMenu(v4l2_querymenu* menu) {
  if (!menu) {
    return -EINVAL;
  }

  if (fd_ == -1) {
    VLOGE("Invalid device state (CLOSED)");
    return -EINVAL;
  }

  int ret = ::ioctl(fd_, VIDIOC_QUERYMENU, &menu) == 0;
  if (ret != 0) {
    VLOGE("Failed to get values for query menu (%d) on device %s",
          menu->id, name_.c_str());
  }
  return ret;
}

int V4L2Device::QueryControl(v4l2_queryctrl* control) {
  if (!control) {
    return -EINVAL;
  }

  if (fd_ == -1) {
    VLOGE("Invalid device state (CLOSED)");
    return -EINVAL;
  }

  int ret = ::ioctl(fd_, VIDIOC_QUERYCTRL, control);
  if (ret != 0) {
    VLOGE("Failed to get values for query control (0x%x) on device %s",
          control->id, name_.c_str());
  }
  return ret;
}

int V4L2Device::Poll(int timeout, struct pollfd* pfd) {
  int ret(0);

  if (fd_ == -1) {
    VLOGE("Device %s already closed. Do nothing.", name_.c_str());
    return -1;
  }

  pfd->fd = fd_;
  pfd->events = POLLPRI | POLLIN | POLLOUT | POLLERR;

  ret = ::poll(pfd, 1, timeout);

  if (ret < 0) {
    VLOGE("[ERROR]poll error ret=%d, mFd=%d, error:%s", ret, fd_,
          strerror(errno));
    return ret;
  }

  if (pfd->revents & POLLERR) {
    VLOGE("received POLLERR");
    return -1;
  }

  return ret;
}

V4L2DevicePoller::V4L2DevicePoller(std::vector<V4L2Device*> devices,
                                   int flush_fd)
    : devices_(std::move(devices)),
      flush_fd_(flush_fd),
      poll_fds_(devices_.size() + ((flush_fd == -1) ? 0 : 1)) {
  for (size_t i = 0; i < devices_.size(); i++) {
    if (!devices_[i]) {
      VLOGE("Invalid device at index %zu", i);
      poll_fds_.resize(0);
      return;
    }
    poll_fds_[i].fd = devices_[i]->fd_;
    poll_fds_[i].revents = 0;
  }
  if (flush_fd_ != -1) {
    poll_fds_.back().fd = flush_fd_;
    poll_fds_.back().events = POLLIN | POLLPRI;
  }
}

int V4L2DevicePoller::Poll(int timeout_ms,
                           int events,
                           std::vector<V4L2Device*>* ready_devices) {
  if (poll_fds_.empty()) {
    return -EINVAL;
  }
  for (size_t i = 0; i < devices_.size(); i++) {
    poll_fds_[i].events = events;
  }
  int ret = ::poll(poll_fds_.data(), poll_fds_.size(), timeout_ms);
  if (ret <= 0) {
    for (size_t i = 0; i < devices_.size(); i++) {
      VLOGE("Device %s  poll failed (%s)", devices_[i]->name_.c_str(),
            ((ret == 0) ? "timeout" : "error"));
    }
    return ret;
  }

  // check first the flush
  if (flush_fd_ != -1 && (poll_fds_.back().revents & (POLLIN | POLLPRI))) {
    VLOGE("Poll returning from flush");
    return ret;
  }

  bool is_pollerr = false;
  for (size_t i = 0; i < devices_.size(); i++) {
    if (poll_fds_[i].revents & POLLERR) {
      VLOGE("Device %s received POLLERR", devices_[i]->name_.c_str());
      is_pollerr = true;
    }
  }
  if (is_pollerr) {
    return -1;
  }

  if (ready_devices != nullptr) {
    // check other active devices.
    for (size_t i = 0; i < devices_.size(); i++) {
      // return nodes that have data available
      if (poll_fds_[i].revents & events) {
        ready_devices->push_back(devices_[i]);
      }
    }
  }
  return ret;
}
