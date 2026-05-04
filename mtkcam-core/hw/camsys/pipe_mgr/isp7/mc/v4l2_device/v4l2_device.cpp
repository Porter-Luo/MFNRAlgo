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

#include <v4l2_device/common.h>
#include <v4l2_device/v4l2_device.h>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <utility>
#include <cinttypes>

using ::NSCam::utils::sys::FileDescriptor;

V4L2Device::V4L2Device(const std::string name)
    : name_(name),
      fd_(std::make_shared<FileDescriptor>(-1)),
      nodetype_(videonode_type) {}

V4L2Device::V4L2Device(const std::string name, Nodetype type)
    : name_(name),
      fd_(std::make_shared<FileDescriptor>(-1)),
      nodetype_(type) {
    VLOGD("%s: fd(%d) type(%d)", name_.c_str(), fd_->get(), nodetype_);
}

V4L2Device::~V4L2Device() {
  if (IsOpened()) {
    Close();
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

  int fd = ::open(name_.c_str(), flags);

  if (fd < 0) {
    VLOGE("Error opening video device %s", name_.c_str());
    return -errno;
  }

  fd_->reset(fd);

  return 0;
}

int V4L2Device::Close() {
  if (!IsOpened()) {
    VLOGE("Device is not opened!");
    return -EINVAL;
  }

  int ret = FileDescriptor::close(fd_->get(), fd_->myTag());
  if (ret < 0) {
    VLOGE("Error closing video device %s", name_.c_str());
    return ret;
  }

  fd_->release();

  return 0;
}

int V4L2Device::SubscribeEvent(int event) {
  if (!IsOpened()) {
    VLOGE("Device %s already closed. Do nothing.", name_.c_str());
    return -1;
  }

  struct v4l2_event_subscription sub = {};
  sub.type = event;
  int ret = ::ioctl(fd_->get(), VIDIOC_SUBSCRIBE_EVENT, &sub);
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

  int ret = ::ioctl(fd_->get(), VIDIOC_UNSUBSCRIBE_EVENT, &sub);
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

  int ret = ::ioctl(fd_->get(), VIDIOC_DQEVENT, event);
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
  return ::ioctl(fd_->get(), VIDIOC_S_EXT_CTRLS, &controls);
}

int V4L2Device::TryControl(struct v4l2_ext_control* ext_control) {
  struct v4l2_ext_controls controls = {};
  controls.ctrl_class = V4L2_CTRL_ID2CLASS(ext_control->id);
  controls.count = 1;
  controls.controls = ext_control;
  int ret = ::ioctl(fd_->get(), VIDIOC_TRY_EXT_CTRLS, &controls);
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

  int ret = ::ioctl(fd_->get(), VIDIOC_G_EXT_CTRLS, &controls);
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

  if (!fd_->valid()) {
    VLOGE("Invalid device state (CLOSED)");
    return -EINVAL;
  }

  int ret = ::ioctl(fd_->get(), VIDIOC_QUERYMENU, &menu) == 0;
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

  if (!fd_->valid()) {
    VLOGE("Invalid device state (CLOSED)");
    return -EINVAL;
  }

  int ret = ::ioctl(fd_->get(), VIDIOC_QUERYCTRL, control);
  if (ret != 0) {
    VLOGE("Failed to get values for query control (0x%x) on device %s",
          control->id, name_.c_str());
  }
  return ret;
}

V4L2DevicePoller::V4L2DevicePoller(
  std::vector<SharedV4L2Device>&& devices) {
  devices_ = std::move(devices);
  poll_fds_.resize(devices_.size());

  for (size_t i = 0; i < devices_.size(); ++i) {
    CAM_ULOGM_ASSERT(devices_[i],
      "invalid device at index %zu, please check it", i);

    poll_fds_[i].fd = devices_[i]->GetFd();
    poll_fds_[i].revents = 0;
  }
}

std::pair<int, std::vector<struct pollfd>> V4L2DevicePoller::Poll(
                           int timeout_ms,
  std::vector<SharedV4L2Device>* ready_devices,
                           int events) {
  if (poll_fds_.empty())
    return { -EINVAL, poll_fds_ };

  for (size_t i = 0; i < devices_.size(); i++)
    poll_fds_[i].events = events;

  int ret = ::poll(poll_fds_.data(), poll_fds_.size(), timeout_ms);
  if (ret <= 0) {
    // ETIME is undefined when the return value of ppoll() is zero,
    // so we set it to indicate the timed out status.
    // reference: https://linux.die.net/man/2/poll
    for (const auto& device : devices_)
      VLOGE("Device %s poll failed (%s)",
            device->Name().c_str(),
            ret == 0 ? strerror(ETIME) : strerror(errno));

    return { ret, poll_fds_ };
  }

  // check other active devices
  if (ready_devices)
    *ready_devices = devices_;

  return { ret, poll_fds_ };
}
