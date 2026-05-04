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

#include <mc/v4l2_device/common.h>
#include <mc/v4l2_device/v4l2_device.h>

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

  int fd = ::open(name_.c_str(), flags);

  if (fd < 0) {
    VLOGE("Error opening video device %s", name_.c_str());
    return -errno;
  }

  fd_->reset(fd);
  fd_proxy_.store(fd, std::memory_order_release);

  return 0;
}

int V4L2Device::Close() {
  if (!IsOpened()) {
    VLOGE("Device is not opened!");
    return -EINVAL;
  }

  fd_proxy_.store(-1, std::memory_order_release);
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

  int ret = ::ioctl(GetFd(), VIDIOC_DQEVENT, event);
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

  NSCam::Utils::ULog::ULogTimeBombHandle generalTb = nullptr;
  if (enableTimeBomb)
    generalTb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        NSCam::Utils::ULog::MOD_PIPEMGR_MC_BASIC,
        "PIPEMGR", 50, 3000, 80000,
        "ioctl VIDIOC_S_EXT_CTRLS timeout with CID(%x, %s) "
        "pid:%d tid:%d name(%s) fd(%d) requestFd(%d)",
         ext_control->id,
         CIDtoStr(ext_control->id).c_str(),
         static_cast<int32_t>(getpid()), static_cast<int32_t>(gettid()),
         Name().c_str(), GetFd(), request_fd);

  struct v4l2_ext_controls controls = {};
  if (request_fd < 0) {
    controls.ctrl_class = V4L2_CTRL_ID2CLASS(ext_control->id);
  } else {
    controls.which = V4L2_CTRL_WHICH_REQUEST_VAL;
  }
  controls.count = 1;
  controls.request_fd = request_fd;
  controls.controls = ext_control;
  return ::ioctl(GetFd(), VIDIOC_S_EXT_CTRLS, &controls);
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

V4L2DevicePoller::V4L2DevicePoller(SharedV4L2Device device) {
  auto devices = std::vector<SharedV4L2Device>(1, device);
  V4L2DevicePoller(std::move(devices));
}

std::pair<int, std::vector<struct pollfd>> V4L2DevicePoller::Poll(
                           int timeout_ms,
  std::vector<SharedV4L2Device>* ready_devices,
                           int events) {
  if (poll_fds_.empty())
    return { -EINVAL, poll_fds_ };

  for (size_t i = 0; i < devices_.size(); i++)
    poll_fds_[i].events = events;

  CAM_TRACE_CALL();

  int ret = ::poll(poll_fds_.data(), poll_fds_.size(), timeout_ms);
  if (ret <= 0) {
    // ETIME is undefined when the return value of ppoll() is zero,
    // so we set it to indicate the timed out status.
    // reference: https://linux.die.net/man/2/poll
    for (const auto& device : devices_)
      VLOGW("Device %s poll failed (%s)",
            device->Name().c_str(),
            ret == 0 ? strerror(ETIME) : strerror(errno));

    return { ret, poll_fds_ };
  }

  // check other active devices
  if (ready_devices)
    *ready_devices = devices_;

  return { ret, poll_fds_ };
}

V4L2DeviceEPoller::V4L2DeviceEPoller(
  std::vector<SharedV4L2Device>&& devices, int events) {
  int fd = ::epoll_create1(EPOLL_CLOEXEC);
  CAM_ULOGM_ASSERT(fd >= 0, "Create epoll instance failed!");
  epfd_ = NSCam::utils::sys::FileDescriptor(fd);
  epfd_proxy_ = fd;

  adjustMonitoredFDs(std::move(devices), events);
}

V4L2DeviceEPoller::V4L2DeviceEPoller(SharedV4L2Device device, int events) {
  auto devices = std::vector<SharedV4L2Device>(1, device);
  V4L2DeviceEPoller(std::move(devices), events);
}

std::pair<int, std::vector<epoll_event>*> V4L2DeviceEPoller::Poll(
    int timeout_ms,
    std::vector<SharedV4L2Device>* ready_devices) {

  if (devices_.empty())
    return { -EINVAL, &epoll_fds_ };

  // Note: epoll_wait won't reset the unused epoll event so we have to reset
  //       epoll_fds_ before send it to the system call.
  std::fill(epoll_fds_.begin(), epoll_fds_.end(), epoll_event());

  CAM_TRACE_CALL();

  int ret = ::epoll_wait(epfd_proxy_, epoll_fds_.data(), epoll_fds_.size(),
                         timeout_ms);
  if (ret <= 0) {
    // ETIME is undefined when the return value of ppoll() is zero,
    // so we set it to indicate the timed out status.
    // reference: https://linux.die.net/man/2/poll
    for (const auto& device : devices_)
      VLOGW("Device %s poll failed (%s)",
            device->Name().c_str(),
            ret == 0 ? strerror(ETIME) : strerror(errno));

    return { ret, &epoll_fds_ };
  }

  // check other active devices
  if (ready_devices)
    *ready_devices = devices_;

  return { ret, &epoll_fds_ };
}

int V4L2DeviceEPoller::adjustMonitoredFDs(
  const std::vector<SharedV4L2Device>& devices,
  int events) {
  int status = 0;

  // do nothing if the input list is same as the current interesting list
  auto comp = [] (const SharedV4L2Device a, const SharedV4L2Device b) {
    return (!a || !b) ? a == b : a->GetFd() == b->GetFd();
  };
  if (std::equal(devices.begin(), devices.end(),
                 devices_.begin(), devices_.end(), comp) &&
      events == ctlSetting_.events)
    return status;

  // remove all monitoring device from the interesting list
  for (const auto& device : devices_) {
    status = ::epoll_ctl(epfd_proxy_, EPOLL_CTL_DEL, device->GetFd(), nullptr);
    if (status < 0) {
      VLOGE("Remove %s from epoll interesting list failed!",
             device->Name().c_str());
    }
  }

  // add devices from the input list into the interesting list
  devices_ = devices;
  ctlSetting_ = {};
  ctlSetting_.events = events;
  for (const auto& device : devices_) {
    status = ::epoll_ctl(epfd_proxy_, EPOLL_CTL_ADD, device->GetFd(),
                         &ctlSetting_);
    if (status < 0) {
      VLOGE("Add %s to epoll interesting list failed!", device->Name().c_str());
      return status;
    }

    // update index
    ++ctlSetting_.data.u32;
  }
  epoll_fds_.resize(devices_.size());

  return status;
}
