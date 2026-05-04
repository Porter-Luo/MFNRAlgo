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

#define LOG_TAG "MtkCam/V4L2VideoNode"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <mtkcam-core/utils/Compiler.h>

#include <fcntl.h>
#include <limits.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <linux/media.h>
#include <mc/v4l2_device/common.h>
#include <mc/v4l2_device/v4l2_device.h>

#include <atomic>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))

V4L2Buffer::V4L2Buffer() : v4l2_buf_{} {
  v4l2_buf_.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  // planes_.resize(VIDEO_MAX_PLANES);
  v4l2_buf_.m.planes = planes_.data();
  v4l2_buf_.length = planes_.size();
  state_.store(BufferState::FREE, std::memory_order_relaxed);
}

V4L2Buffer::V4L2Buffer(const V4L2Buffer& buf) : v4l2_buf_(buf.v4l2_buf_) {
  if (v4l2_type_is_multiplanar(v4l2_buf_.type)) {
    planes_ = buf.planes_;
    v4l2_buf_.m.planes = planes_.data();
  }
  state_.store(
    buf.state_.load(std::memory_order_relaxed), std::memory_order_relaxed);
}

void V4L2Buffer::SetType(uint32_t type) {
  DCHECK(v4l2_type_is_valid(type));

  v4l2_buf_.type = type;
}

uint32_t V4L2Buffer::Offset(uint32_t plane) const {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  return mp ? v4l2_buf_.m.planes[plane].m.mem_offset : v4l2_buf_.m.offset;
}

void V4L2Buffer::SetOffset(uint32_t offset, uint32_t plane) {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  if (mp)
    v4l2_buf_.m.planes[plane].m.mem_offset = offset;
  else
    v4l2_buf_.m.offset = offset;
}

uintptr_t V4L2Buffer::Userptr(uint32_t plane) const {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  return mp ? v4l2_buf_.m.planes[plane].m.userptr : v4l2_buf_.m.userptr;
}

void V4L2Buffer::SetUserptr(uintptr_t userptr, uint32_t plane) {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  if (mp)
    v4l2_buf_.m.planes[plane].m.userptr = userptr;
  else
    v4l2_buf_.m.userptr = userptr;
}

int V4L2Buffer::RequestFd() const {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));

  return v4l2_buf_.request_fd;
}

void V4L2Buffer::SetRequestFd(int fd) {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));

  if (fd > 0) {
    v4l2_buf_.flags |= V4L2_BUF_FLAG_REQUEST_FD;
  } else {
    v4l2_buf_.flags &= ~V4L2_BUF_FLAG_REQUEST_FD;
  }
  v4l2_buf_.request_fd = fd;
}

int V4L2Buffer::Fd(uint32_t plane) const {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  return mp ? v4l2_buf_.m.planes[plane].m.fd : v4l2_buf_.m.fd;
}

void V4L2Buffer::SetFd(int fd, uint32_t plane) {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  if (mp)
    v4l2_buf_.m.planes[plane].m.fd = fd;
  else
    v4l2_buf_.m.fd = fd;
}

uint32_t V4L2Buffer::BytesUsed(uint32_t plane) const {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  return mp ? v4l2_buf_.m.planes[plane].bytesused : v4l2_buf_.bytesused;
}

void V4L2Buffer::SetBytesUsed(uint32_t bytesused, uint32_t plane) {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  if (mp)
    v4l2_buf_.m.planes[plane].bytesused = bytesused;
  else
    v4l2_buf_.bytesused = bytesused;
}
uint32_t V4L2Buffer::DataOffset(uint32_t plane) const {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);

  return mp ? v4l2_buf_.m.planes[plane].data_offset : v4l2_buf_.m.offset;
}

uint32_t V4L2Buffer::NumPlane() const {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);

  return mp ? v4l2_buf_.length : 1;
}

uint32_t V4L2Buffer::Length(uint32_t plane) const {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  return mp ? v4l2_buf_.m.planes[plane].length : v4l2_buf_.length;
}

void V4L2Buffer::SetLength(uint32_t length, uint32_t plane) {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  bool mp = v4l2_type_is_multiplanar(v4l2_buf_.type);
  DCHECK((!mp && plane == 0) || (mp && plane < planes_.size()));

  if (mp)
    v4l2_buf_.m.planes[plane].length = length;
  else
    v4l2_buf_.length = length;
}

void V4L2Buffer::DisableSyncCache(void) {
  DCHECK(v4l2_type_is_valid(v4l2_buf_.type));
  v4l2_buf_.flags |= (V4L2_BUF_FLAG_NO_CACHE_CLEAN |
                      V4L2_BUF_FLAG_NO_CACHE_INVALIDATE);
  return;
}

/**
 * @brief transit V4L2Buffer state
 *
 * @param slot the buffer slot of V4L2BUffer
 * @param to the new buffer state
 *
 */
void V4L2Buffer::TransitState(BufferState to) {
  auto state = state_.load(std::memory_order_relaxed);
  DLOGD("index(%u): from(%d) to to(%d)", Index(), state, to);
  CAM_ULOGM_ASSERT(
    (state == BufferState::FREE && to == BufferState::ACQUIRED) ||
    (state == BufferState::ACQUIRED && to == BufferState::QUEUED) ||
    (state == BufferState::QUEUED && to == BufferState::FREE),
    "invalid buffer state transition(%d->%d): %s", state, to, Msg().c_str());

  state_.store(to, std::memory_order_release);
}

V4L2Buffer::BufferState V4L2Buffer::State() const {
  return state_.load(std::memory_order_acquire);
}

const V4L2Buffer& V4L2Buffer::operator=(const V4L2Buffer& buf) {
  v4l2_buf_ = buf.v4l2_buf_;
  if (v4l2_type_is_multiplanar(v4l2_buf_.type)) {
    planes_ = buf.planes_;
    v4l2_buf_.m.planes = planes_.data();
  }
  return *this;
}

std::string V4L2Buffer::Msg() const {
  std::ostringstream ss;

  ss << "requestFd(" << RequestFd() << ") ";

  switch (Memory()) {
    case V4L2_MEMORY_USERPTR:
      ss << "index(" << Index() << ") addr(" << Userptr(0)
         << ") bytesUsed(" << BytesUsed(0) << ") ";
      break;
    case V4L2_MEMORY_MMAP:
      ss << "index(" << Index() << ") offset(" << Offset(0)
         << ") bytesUsed(" << BytesUsed(0) << ") ";
      break;
    case V4L2_MEMORY_DMABUF:
      ss << "index(" << Index() << ") bufferFd(" << Fd(0)
         << ") bytesUsed(" << BytesUsed(0) << ") ";
      break;
    default:
      ss << "unknown memory type(" << Memory() << ") ";
      break;
  }

  ss << "length(" << Length(0) << ") "
     << "type(" << Type() << ") flags(0x" << std::hex << Flags() << ") "
     << "field(" << Field() << ") "
     << "reserved2(" << v4l2_buf_.reserved2 << ")";

  ss << std::dec << " length:";
  for (int i = 0; i < NumPlane(); ++i)
    ss << Length(i) << "/";
  ss << " bufFd:";
  for (int i = 0; i < NumPlane(); ++i)
    ss << Fd(i) << "/";

  return ss.str();
}

void V4L2Format::SetType(uint32_t type) {
  DCHECK(v4l2_type_is_valid(type));

  v4l2_fmt_.type = type;
}
uint32_t V4L2Format::NumPlane() const {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));

  return v4l2_type_is_multiplanar(v4l2_fmt_.type)
             ? v4l2_fmt_.fmt.pix_mp.num_planes
             : 1;
}

uint32_t V4L2Format::Width() const {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));

  return v4l2_type_is_multiplanar(v4l2_fmt_.type) ? v4l2_fmt_.fmt.pix_mp.width
                                                  : v4l2_fmt_.fmt.pix.width;
}

void V4L2Format::SetWidth(uint32_t width) {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));
  DCHECK(!v4l2_type_is_meta(v4l2_fmt_.type));
  if (v4l2_type_is_multiplanar(v4l2_fmt_.type))
    v4l2_fmt_.fmt.pix_mp.width = width;
  else
    v4l2_fmt_.fmt.pix.width = width;
}

uint32_t V4L2Format::Height() const {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));
  DCHECK(!v4l2_type_is_meta(v4l2_fmt_.type));

  return v4l2_type_is_multiplanar(v4l2_fmt_.type) ? v4l2_fmt_.fmt.pix_mp.height
                                                  : v4l2_fmt_.fmt.pix.height;
}

void V4L2Format::SetHeight(uint32_t height) {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));
  DCHECK(!v4l2_type_is_meta(v4l2_fmt_.type));

  if (v4l2_type_is_multiplanar(v4l2_fmt_.type))
    v4l2_fmt_.fmt.pix_mp.height = height;
  else
    v4l2_fmt_.fmt.pix.height = height;
}

uint32_t V4L2Format::PixelFormat() const {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));

  if (v4l2_type_is_meta(v4l2_fmt_.type))
    return v4l2_fmt_.fmt.meta.dataformat;
  else
    return v4l2_type_is_multiplanar(v4l2_fmt_.type)
               ? v4l2_fmt_.fmt.pix_mp.pixelformat
               : v4l2_fmt_.fmt.pix.pixelformat;
}

void V4L2Format::SetPixelFormat(uint32_t format) {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));

  if (v4l2_type_is_meta(v4l2_fmt_.type))
    v4l2_fmt_.fmt.meta.dataformat = format;
  else if (v4l2_type_is_multiplanar(v4l2_fmt_.type))
    v4l2_fmt_.fmt.pix_mp.pixelformat = format;
  else
    v4l2_fmt_.fmt.pix.pixelformat = format;
}

uint32_t V4L2Format::Field() const {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));

  if (v4l2_type_is_meta(v4l2_fmt_.type))
    return V4L2_FIELD_NONE;
  else
    return v4l2_type_is_multiplanar(v4l2_fmt_.type) ? v4l2_fmt_.fmt.pix_mp.field
                                                    : v4l2_fmt_.fmt.pix.field;
}

void V4L2Format::SetField(uint32_t field) {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));
  DCHECK(!v4l2_type_is_meta(v4l2_fmt_.type));

  if (v4l2_type_is_multiplanar(v4l2_fmt_.type))
    v4l2_fmt_.fmt.pix_mp.field = field;
  else
    v4l2_fmt_.fmt.pix.field = field;
}

uint32_t V4L2Format::BytesPerLine(uint32_t plane) const {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));
  DCHECK(!v4l2_type_is_meta(v4l2_fmt_.type));

  bool mp = v4l2_type_is_multiplanar(v4l2_fmt_.type);
  if ((!mp && plane) || (mp && plane >= v4l2_fmt_.fmt.pix_mp.num_planes)) {
    DLOGD("Invalid plane %d %d", plane, v4l2_fmt_.fmt.pix_mp.num_planes);
    plane = 0;
  }

  return mp ? v4l2_fmt_.fmt.pix_mp.plane_fmt[plane].bytesperline
            : v4l2_fmt_.fmt.pix.bytesperline;
}

void V4L2Format::SetBytesPerLine(uint32_t bytesperline, uint32_t plane) {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));
  DCHECK(!v4l2_type_is_meta(v4l2_fmt_.type));

  bool mp = v4l2_type_is_multiplanar(v4l2_fmt_.type);
  if ((!mp && plane) || (mp && plane >= v4l2_fmt_.fmt.pix_mp.num_planes)) {
    DLOGD("Invalid plane %d", plane);
    plane = 0;
  }

  if (v4l2_type_is_multiplanar(v4l2_fmt_.type))
    v4l2_fmt_.fmt.pix_mp.plane_fmt[plane].bytesperline = bytesperline;
  else
    v4l2_fmt_.fmt.pix.bytesperline = bytesperline;
}

uint32_t V4L2Format::SizeImage(uint32_t plane) const {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));

  if (v4l2_type_is_meta(v4l2_fmt_.type))
    return v4l2_fmt_.fmt.meta.buffersize;

  bool mp = v4l2_type_is_multiplanar(v4l2_fmt_.type);
  if ((!mp && plane) ||
      (mp && plane && plane >= v4l2_fmt_.fmt.pix_mp.num_planes)) {
    VLOGW("Invalid plane %d", plane);
    plane = 0;
  }

  return mp ? v4l2_fmt_.fmt.pix_mp.plane_fmt[plane].sizeimage
            : v4l2_fmt_.fmt.pix.sizeimage;
}

void V4L2Format::SetSizeImage(uint32_t size, uint32_t plane) {
  DCHECK(v4l2_type_is_valid(v4l2_fmt_.type));

  bool mp = v4l2_type_is_multiplanar(v4l2_fmt_.type);
  if ((!mp && plane) ||
      (mp && plane && plane >= v4l2_fmt_.fmt.pix_mp.num_planes)) {
    VLOGW("Invalid plane %d", plane);
    plane = 0;
  }

  if (v4l2_type_is_meta(v4l2_fmt_.type))
    v4l2_fmt_.fmt.meta.buffersize = size;
  else if (v4l2_type_is_multiplanar(v4l2_fmt_.type))
    v4l2_fmt_.fmt.pix_mp.plane_fmt[plane].sizeimage = size;
  else
    v4l2_fmt_.fmt.pix.sizeimage = size;
}

const V4L2Format& V4L2Format::operator=(const V4L2Format& fmt) {
  v4l2_fmt_ = fmt.v4l2_fmt_;
  return *this;
}

std::string V4L2Format::Msg() const {
  std::ostringstream ss;
  auto s = (PixelFormat() == 0) ? "" : FormatToString(PixelFormat());

  if (v4l2_type_is_meta(Type())) {
    ss << "type:" << Type() << " fourcc:" << s
       << " size:" << SizeImage(0) << " field:" << Field();

  } else {
    ss << "type:" << Type() << " fourcc:" << s
       << " wxh:" << Width() << "x" << Height() << " size:"
       << SizeImage(0) << " bpl:" << BytesPerLine(0) << " field:" << Field();
  }
  return ss.str();
}

std::string V4L2Format::toString(uint32_t fourccFormat) {
  return FormatToString(fourccFormat);
}

V4L2VideoNode::V4L2VideoNode(const std::string name, Nodetype type)
    : V4L2Device(name, type),
      state_(VideoNodeState::CLOSED),
      is_buffer_cached_(false),
      buffer_type_(V4L2_BUF_TYPE_VIDEO_CAPTURE),
      memory_type_(V4L2_MEMORY_MMAP) {}

V4L2VideoNode::V4L2VideoNode(const std::string name)
    : V4L2Device(name),
      state_(VideoNodeState::CLOSED),
      is_buffer_cached_(false),
      buffer_type_(V4L2_BUF_TYPE_VIDEO_CAPTURE),
      memory_type_(V4L2_MEMORY_MMAP) {}

V4L2VideoNode::~V4L2VideoNode() {
  {
    // base::AutoLock l(state_lock_);
    if (state_ == VideoNodeState::CLOSED) {
      return;
    }
  }
  Close();
}

int V4L2VideoNode::Open(int flags) {
  // base::AutoLock l(state_lock_);
  int ret = V4L2Device::Open(flags);
  if (ret != 0) {
    VLOGE("Failed to open video device node %s", name_.c_str());
    return ret;
  }

  struct v4l2_capability cap = {};
  ret = QueryCap(&cap);
  if (ret != 0) {
    VLOGE("Failed to query device %s capabilities", name_.c_str());
    V4L2Device::Close();
    return ret;
  }
  std::pair<uint32_t, enum v4l2_buf_type> buffer_type_mapper[] = {
      {V4L2_CAP_VIDEO_CAPTURE, V4L2_BUF_TYPE_VIDEO_CAPTURE},
      {V4L2_CAP_VIDEO_CAPTURE_MPLANE, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE},
      {V4L2_CAP_VIDEO_OUTPUT, V4L2_BUF_TYPE_VIDEO_OUTPUT},
      {V4L2_CAP_VIDEO_OUTPUT_MPLANE, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE},
      {V4L2_CAP_META_CAPTURE, V4L2_BUF_TYPE_META_CAPTURE},
      {V4L2_CAP_META_OUTPUT, V4L2_BUF_TYPE_META_OUTPUT}};
  size_t i = 0;
  for (; i < ARRAY_SIZE(buffer_type_mapper); i++) {
    if (cap.capabilities & buffer_type_mapper[i].first) {
      buffer_type_ = buffer_type_mapper[i].second;
      break;
    }
  }
  if (i == ARRAY_SIZE(buffer_type_mapper)) {
    VLOGE("Unsupported device %s capabilities 0x%08x", name_.c_str(),
          cap.capabilities);
    V4L2Device::Close();
    return -EINVAL;
  }

  state_ = VideoNodeState::OPEN;
  return ret;
}

int V4L2VideoNode::Close() {
  VLOGV("Closing device  %s", name_.c_str());
  // base::AutoLock l(state_lock_);
  if (state_ == VideoNodeState::STARTED || state_ == VideoNodeState::PREPARED) {
    StopLocked();
  }

  if (state_ == VideoNodeState::PREPARED) {
    RequestBuffers(0, memory_type_);
    state_ = VideoNodeState::CONFIGURED;
  }

  int ret = V4L2Device::Close();
  state_ = (ret == 0) ? VideoNodeState::CLOSED : VideoNodeState::ERROR;

  return ret;
}

enum v4l2_memory V4L2VideoNode::GetMemoryType() {
  return memory_type_;
}

enum v4l2_buf_type V4L2VideoNode::GetBufferType() {
  return buffer_type_;
}

int V4L2VideoNode::Stop() {
  VLOGV("Stoping device  %s", name_.c_str());
  // base::AutoLock l(state_lock_);
  if (state_ != VideoNodeState::STARTED && state_ != VideoNodeState::PREPARED) {
    VLOGW("Trying to stop a device not started");
    return -EINVAL;
  }
  return StopLocked();
}

int V4L2VideoNode::StopLocked() {
  if (state_ == VideoNodeState::STARTED) {
    NSCam::Utils::ULog::ULogTimeBombHandle generalTb = nullptr;
    if (enableTimeBomb)
      generalTb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
          NSCam::Utils::ULog::MOD_PIPEMGR_MC_BASIC,
          "PIPEMGR", 100, 3000, 80000,
          "ioctl VIDIOC_STREAMOFF timeout pid:%d tid:%d name(%s) fd(%d)",
           static_cast<int32_t>(getpid()), static_cast<int32_t>(gettid()),
           Name().c_str(), GetFd());

    // stream off
    int ret = ::ioctl(fd_->get(), VIDIOC_STREAMOFF, &buffer_type_);
    if (ret < 0) {
      VLOGE("VIDIOC_STREAMOFF returned: %d (%s)", ret, strerror(errno));
      return ret;
    }
    state_ = VideoNodeState::PREPARED;
  }

  return 0;
}

int V4L2VideoNode::Start() {
  NSCam::Utils::ULog::ULogTimeBombHandle generalTb = nullptr;
  if (enableTimeBomb)
    generalTb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        NSCam::Utils::ULog::MOD_PIPEMGR_MC_BASIC,
        "PIPEMGR", 300, 3000, 80000,
        "ioctl VIDIOC_STREAMON timeout pid:%d tid:%d name(%s) fd(%d)",
         static_cast<int32_t>(getpid()), static_cast<int32_t>(gettid()),
         Name().c_str(), GetFd());

  VLOGV("Starting device  %s", name_.c_str());
  // base::AutoLock l(state_lock_);
  if (state_ != VideoNodeState::PREPARED &&
      state_ != VideoNodeState::CONFIGURED) {
    VLOGE("Invalid device state %d ", static_cast<int>(state_));
    return -1;
  }

  // stream on
  int ret = ::ioctl(fd_->get(), VIDIOC_STREAMON, &buffer_type_);
  if (ret < 0) {
    VLOGE("VIDIOC_STREAMON returned: %d (%s)", ret, strerror(errno));
    return ret;
  }

  state_ = VideoNodeState::STARTED;
  return 0;
}

int V4L2VideoNode::SetFormat(const V4L2Format& format) {
  // base::AutoLock l(state_lock_);
  if ((state_ != VideoNodeState::OPEN) &&
      (state_ != VideoNodeState::CONFIGURED) &&
      (state_ != VideoNodeState::PREPARED) &&
      (state_ != VideoNodeState::STARTED)) {
    VLOGE("Invalid device state %d ", static_cast<int>(state_));
    return -EINVAL;
  }

  V4L2Format fmt = format;
  fmt.SetType(buffer_type_);

  // if (v4l2_type_is_meta(buffer_type_)) {
  //   fmt.SetSizeImage(0, 0);
  // }

  DLOGD("Device %s: (before) %s, type(%d)",
         name_.c_str(), fmt.Msg().c_str(), fmt.Type());

  int ret = ::ioctl(fd_->get(), VIDIOC_S_FMT, fmt.Get());
  if (ret < 0) {
    VLOGE("VIDIOC_S_FMT returned: %d (%s)", ret, strerror(errno));
    return ret;
  }

  DLOGD("Device %s: (after) %s, type(%d)",
         name_.c_str(), fmt.Msg().c_str(), fmt.Type());

  // Update current configuration with the new one
  format_ = fmt;

  if (state_ != VideoNodeState::STARTED)
    state_ = VideoNodeState::CONFIGURED;
  return 0;
}

static std::string toStr(const struct v4l2_selection& selection) {
  std::ostringstream ss;
  ss << "type: 0x" << std::hex << selection.type << " target: 0x"
     << selection.target << std::dec << " flag: " << selection.flags;
  ss << " @" << selection.r.left << ", " << selection.r.top << " "
     << selection.r.width << "x" << selection.r.height;
  ss << ", request fd " << selection.reserved[0];

  return ss.str();
}

int V4L2VideoNode::SetSelection(struct v4l2_selection& selection) {
  // base::AutoLock l(state_lock_);
  if ((state_ != VideoNodeState::OPEN) &&
      (state_ != VideoNodeState::CONFIGURED) &&
      (state_ != VideoNodeState::PREPARED) &&
      (state_ != VideoNodeState::STARTED)) {
    VLOGE("Invalid device state %d ", static_cast<int>(state_));
    return -EINVAL;
  }

  selection.type = buffer_type_;

  VLOGV("Devcie %s: %s", name_.c_str(), toStr(selection).c_str());

  int ret = ::ioctl(GetFd(), VIDIOC_S_SELECTION, &selection);
  if (ret < 0)
    VLOGE("VIDIOC_S_SELECTION returned: %d (%s)", ret, strerror(errno));

  return ret;
}

int V4L2VideoNode::MapMemory(unsigned int index,
                             int prot,
                             int flags,
                             std::vector<void*>* mapped) {
  // base::AutoLock l(state_lock_);
  if ((state_ != VideoNodeState::OPEN) &&
      (state_ != VideoNodeState::CONFIGURED) &&
      (state_ != VideoNodeState::PREPARED)) {
    VLOGE("Invalid device state %d ", static_cast<int>(state_));
    return -EINVAL;
  }
  if (memory_type_ != V4L2_MEMORY_MMAP) {
    VLOGE("Invalid memory type %d ", memory_type_);
    return -EINVAL;
  }
  if (!mapped) {
    return -EINVAL;
  }

  V4L2Buffer buffer;
  int ret = QueryBuffer(index, memory_type_, &buffer);
  if (ret < 0) {
    VLOGE("%s error querying buffers status ", name_.c_str());
    state_ = VideoNodeState::ERROR;
    return ret;
  }
  uint32_t num_planes =
      v4l2_type_is_multiplanar(buffer.Type()) ? buffer.Get()->length : 1;
  for (uint32_t i = 0; i < num_planes; i++) {
    void* res =
        ::mmap(nullptr, buffer.Length(i), prot, flags,
               fd_->get(), buffer.Offset(i));
    if (res == MAP_FAILED) {
      VLOGE("mmap failed: %d %s", ret, strerror(errno));
      return -EINVAL;
    }
    DLOGD("MapMemory addr:%p, Length:%d ", res, buffer.Length(i));
    mapped->push_back(res);
  }
  return 0;
}

int V4L2VideoNode::UnmapMemory(unsigned int index, std::vector<void*> addr) {
  // base::AutoLock l(state_lock_);

  if (memory_type_ != V4L2_MEMORY_MMAP) {
    VLOGE("Invalid memory type %d ", memory_type_);
    return -EINVAL;
  }

  V4L2Buffer buffer;
  int ret = QueryBuffer(index, memory_type_, &buffer);
  if (ret < 0) {
    VLOGE("%s error querying buffers status ", name_.c_str());
    state_ = VideoNodeState::ERROR;
    return ret;
  }
  uint32_t num_planes =
      v4l2_type_is_multiplanar(buffer.Type()) ? buffer.Get()->length : 1;
  for (uint32_t i = 0; i < num_planes; i++) {
    DLOGD("munmap:%p, Length:%d ", addr[index], buffer.Length(i));
    int res = ::munmap(addr[index], buffer.Length(i));
    if (res == -1) {
      VLOGE("munmap failed: %d %s", ret, strerror(errno));
      return -EINVAL;
    }
  }
  return 0;
}

int V4L2VideoNode::GrabFrame(V4L2Buffer* buf) {
  // base::AutoLock l(state_lock_);
  if (UNLIKELY(!buf)) {
    VLOGE("invalid buffer argument");
    errno = EINVAL;
    return -errno;
  }

  if (UNLIKELY(state_ != VideoNodeState::STARTED)) {
    VLOGE("invalid device state %d ", static_cast<int>(state_));
    errno = EINVAL;
    return -errno;
  }

  int ret = Dqbuf(buf);
  if (ret < 0)
    return ret;

  VLOGV("%s: %s", name_.c_str(), buf->Msg().c_str());
  return buf->Index();
}

int V4L2VideoNode::PutFrame(V4L2Buffer* buf) {
  if (!buf) {
    VLOGE("V4L2Buffer is nullptr");
    return -EINVAL;
  }

  VLOGV("%s: %s", name_.c_str(), buf->Msg().c_str());
  int ret = Qbuf(buf);

  return ret;
}

int V4L2VideoNode::ExportFrame(unsigned int index, std::vector<int>* fds) {
  if (memory_type_ != V4L2_MEMORY_MMAP) {
    VLOGE("%s cannot export non-mmap buffers", name_.c_str());
    return -EINVAL;
  }
  if (!fds) {
    return -EINVAL;
  }

  V4L2Buffer buffer;
  int ret = QueryBuffer(index, memory_type_, &buffer);
  if (ret < 0) {
    VLOGE("%s error querying buffers status ", name_.c_str());
    state_ = VideoNodeState::ERROR;
    return ret;
  }
  uint32_t num_planes =
      v4l2_type_is_multiplanar(buffer.Type()) ? buffer.Get()->length : 1;
  struct v4l2_exportbuffer ebuf = {};
  ebuf.type = buffer_type_;
  ebuf.index = index;
  for (uint32_t i = 0; i < num_planes; i++) {
    ret = ::ioctl(fd_->get(), VIDIOC_EXPBUF, &ebuf);
    if (ret < 0) {
      VLOGE("%s VIDIOC_EXPBUF failed ret %d : %s", name_.c_str(), ret,
            strerror(errno));
      return ret;
    } else {
      fds->push_back(ebuf.fd);
    }
    DLOGD("%s, idx %d, plane %d, fd %d", name_.c_str(), index, i, ebuf.fd);
  }
  return 0;
}

int V4L2VideoNode::ExportFrame(v4l2_exportbuffer* export_buf) {
  if (memory_type_ != V4L2_MEMORY_MMAP) {
    VLOGE("%s cannot export non-mmap buffers", name_.c_str());
    return -EINVAL;
  }

  export_buf->type = buffer_type_;
  int ret = ::ioctl(fd_->get(), VIDIOC_EXPBUF, export_buf);
  if (ret < 0) {
    VLOGE("%s VIDIOC_EXPBUF failed ret %d : %s", name_.c_str(), ret,
          strerror(errno));
    return ret;
  }
  DLOGD("%s, idx %d, fd %d", name_.c_str(), export_buf->index, export_buf->fd);
  return 0;
}

int V4L2VideoNode::SetupBuffers(size_t num_buffers,
                                bool is_cached,
                                enum v4l2_memory memory_type,
                                std::vector<V4L2Buffer>* buffers) {
  if (num_buffers == 0 || !buffers || !buffers->empty()) {
    return -EINVAL;
  }

  // base::AutoLock l(state_lock_);
  if ((state_ != VideoNodeState::CONFIGURED)) {
    VLOGE("%s invalid operation, device not configured (state =%d)",
          name_.c_str(), static_cast<int>(state_));
    return -EINVAL;
  }

  int ret = RequestBuffers(num_buffers, memory_type);
  if (ret <= 0) {
    VLOGE("%s could not complete buffer request", name_.c_str());
    return -EINVAL;
  }

  for (size_t i = 0; i < num_buffers; i++) {
    V4L2Buffer buffer;
    int ret = QueryBuffer(i, memory_type, &buffer);
    if (ret < 0) {
      VLOGE("%s error querying buffers status ", name_.c_str());
      state_ = VideoNodeState::ERROR;
      return ret;
    }
    buffers->push_back(std::move(buffer));
  }

  is_buffer_cached_ = is_cached;
  memory_type_ = memory_type;
  state_ = VideoNodeState::PREPARED;
  return 0;
}

int V4L2VideoNode::QueryCap(struct v4l2_capability* cap) {
  int ret = ::ioctl(fd_->get(), VIDIOC_QUERYCAP, cap);

  if (ret < 0) {
    VLOGE("VIDIOC_QUERYCAP returned: %d (%s)", ret, strerror(errno));
    return ret;
  }

  VLOGV("driver: %s", cap->driver);
  VLOGV("card: %s", cap->card);
  VLOGV("bus_info: %s", cap->bus_info);
  VLOGV("version: 0x%08x", cap->version);
  VLOGV("capabilities: 0x%08x", cap->capabilities);
  VLOGV("device caps: 0x%08x", cap->device_caps);
  VLOGV("buffer_type: 0x%08x", buffer_type_);

  return 0;
}

int V4L2VideoNode::RequestBuffers(size_t num_buffers,
                                  enum v4l2_memory memory_type) {
  if (state_ == VideoNodeState::CLOSED)
    return 0;

  struct v4l2_requestbuffers req_buf = {};
  req_buf.memory = memory_type;
  req_buf.count = num_buffers;
  req_buf.type = buffer_type_;

  VLOGV("Device %s VIDIOC_REQBUFS", name_.c_str());
  VLOGV("   count=%d ", req_buf.count);
  VLOGV("   memory=%d ", req_buf.memory);
  VLOGV("   type=%d ", req_buf.type);

  NSCam::Utils::ULog::ULogTimeBombHandle generalTb = nullptr;
  if (enableTimeBomb)
    generalTb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        NSCam::Utils::ULog::MOD_PIPEMGR_MC_BASIC,
        "PIPEMGR", 50, 3000, 80000,
        "ioctl VIDIOC_REQBUFS timeout pid:%d tid:%d name(%s) fd(%d)",
         static_cast<int32_t>(getpid()), static_cast<int32_t>(gettid()),
         Name().c_str(), GetFd());

  int ret = ::ioctl(fd_->get(), VIDIOC_REQBUFS, &req_buf);

  if (ret < 0) {
    VLOGE("VIDIOC_REQBUFS returned: %d (%s)", ret, strerror(errno));
    return ret;
  }

  if (req_buf.count < num_buffers)
    VLOGW("%s  got less buffers than requested! %d < %zu", name_.c_str(),
          req_buf.count, num_buffers);

  memory_type_ = memory_type;
  if (state_ != VideoNodeState::STARTED)
    state_ = VideoNodeState::PREPARED;
  return req_buf.count;
}

int V4L2VideoNode::Qbuf(V4L2Buffer* buf) {
  if (UNLIKELY(!buf)) {
    VLOGE("invalid buffer argument");
    errno = EINVAL;
    return -errno;
  }

  int ret = ::ioctl(GetFd(), VIDIOC_QBUF, buf->Get());
  if (ret < 0) {
    VLOGE("VIDIOC_QBUF return error code(%d)", ret);
    ret = -errno;
  }

  return ret;
}

int V4L2VideoNode::Dqbuf(V4L2Buffer* buf) {
  if (UNLIKELY(!buf)) {
    VLOGE("invalid buffer argument");
    errno = EINVAL;
    return -errno;
  }

  buf->SetMemory(memory_type_);
  buf->SetType(buffer_type_);

  int ret = ::ioctl(GetFd(), VIDIOC_DQBUF, buf->Get());
  if (ret < 0) {
    VLOGE("deque buffer failed(%s)", strerror(errno));
    ret = -errno;
  }

  return ret;
}

int V4L2VideoNode::QuerySupportedFdNums() {
  if (state_ == VideoNodeState::CLOSED) {
    VLOGE("state is in closed state, when querying max supported planes");
    return -1;
  }

  if (buffer_type_ != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
      buffer_type_ != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
    VLOGE("buffer_type is not CAPTURE_MPLANE or OUTPUT_MPLANE");
    return -1;
  }

  // request one buffer for query-purpose
  struct v4l2_requestbuffers req_buf = {};
  req_buf.memory = V4L2_MEMORY_DMABUF;
  req_buf.count = 1;
  req_buf.type = buffer_type_;

  int ret = ::ioctl(fd_->get(), VIDIOC_REQBUFS, &req_buf);
  if (ret < 0 || req_buf.count < 1) {
    VLOGE("%s VIDIOC_REQBUFS return %d (%s) with v4l2_requestbuffers "
          "{memory(%d), count(%d), type(%d)}", name_.c_str(), ret,
          strerror(errno), req_buf.memory, req_buf.count, req_buf.type);
    return -1;
  }

  // query Max plane supported
  struct v4l2_buffer b {};
  struct v4l2_plane p[VIDEO_MAX_PLANES] = {};

  b.type = buffer_type_;
  b.memory = V4L2_MEMORY_DMABUF;
  b.index = 0;
  b.m.planes = p;
  b.length = VIDEO_MAX_PLANES;

  ret = ::ioctl(fd_->get(), VIDIOC_QUERYBUF, &b);
  if (ret < 0) {
    VLOGE("%s VIDIOC_QUERYBUF return %d (%s) with v4l2_buffer "
          "{type(%d), memory(%d), index(%d), m.planes(%p), length(%d)}",
          name_.c_str(), ret, strerror(errno), b.type, b.memory,
          b.index, b.m.planes, b.length);
    return ret;
  }
  int planeSupportedNum = b.length;  // max plane supported

  // return query-purpose buffer
  req_buf.memory = V4L2_MEMORY_DMABUF;
  req_buf.count = 0;
  req_buf.type = buffer_type_;

  ret = ::ioctl(fd_->get(), VIDIOC_REQBUFS, &req_buf);

  if (ret < 0) {
    VLOGE("%s VIDIOC_REQBUFS(for returning buffer) return %d (%s) with "
          "v4l2_requestbuffers {memory(%d), count(%d), type(%d)}",
          name_.c_str(), ret, strerror(errno),
          req_buf.memory, req_buf.count, req_buf.type);
    return ret;
  }

  return planeSupportedNum;
}

int V4L2VideoNode::QueryBuffer(int index,
                               enum v4l2_memory memory_type,
                               V4L2Buffer* buf) {
  buf->SetFlags(0x0);
  buf->SetMemory(memory_type);
  buf->SetType(buffer_type_);
  buf->SetIndex(index);
  if ((memory_type == V4L2_MEMORY_MMAP) ||
      (memory_type == V4L2_MEMORY_USERPTR)) {
    int ret = ::ioctl(fd_->get(), VIDIOC_QUERYBUF, buf->Get());

    if (ret < 0) {
      VLOGE("%s VIDIOC_QUERYBUF failed ret %d : %s", name_.c_str(), ret,
            strerror(errno));
      return ret;
    }
  }

  if (memory_type == V4L2_MEMORY_DMABUF) {
    buf->SetLength(0, 0);  // todo: length should set zero, otherwiase
                           // __prepare_dmabuf will fail
  }

  LOGV("Device %s ", name_.c_str());
  LOGV("   index   %d ", buf->Index());
  LOGV("   type    %d ", buf->Type());
  LOGV("   bytesused   %d ", buf->BytesUsed(0));
  LOGV("   flags       0x%08x ", buf->Flags());
  if (memory_type == V4L2_MEMORY_MMAP) {
    LOGV("   memory MMAP:   0x%08x ", buf->Offset(0));
  } else if (memory_type == V4L2_MEMORY_USERPTR) {
    LOGV("   memory USRPTR: %" PRIxPTR, buf->Userptr(0));
  }
  LOGV("   length: %d ", buf->Length(0));
  return 0;
}

int V4L2VideoNode::GetFormat(V4L2Format* format) {
  if (!format) {
    return -EINVAL;
  }

  // base::AutoLock l(state_lock_);
  if ((state_ != VideoNodeState::OPEN) &&
      (state_ != VideoNodeState::CONFIGURED) &&
      (state_ != VideoNodeState::PREPARED) &&
      (state_ != VideoNodeState::STARTED)) {
    VLOGE("Invalid device state %d ", static_cast<int>(state_));
    return -EINVAL;
  }

  format->SetType(buffer_type_);
  int ret = ::ioctl(GetFd(), VIDIOC_G_FMT, format->Get());

  if (ret < 0) {
    VLOGE("%s VIDIOC_G_FMT failed ret %d : %s", name_.c_str(), ret,
          strerror(errno));
    return -EINVAL;
  }

  VLOGV("Device %s: %s", name_.c_str(), format->Msg().c_str());

  return 0;
}

int V4L2VideoNode::EnumFrameSizes(struct v4l2_frmsizeenum* framSize) {
  int ret = ::ioctl(fd_->get(), VIDIOC_ENUM_FRAMESIZES, framSize);
  if (ret < 0)
    ret = -errno;

  return ret;
}

int V4L2VideoNode::TryFormat(V4L2Format* format) {
  if (!format) {
    return -EINVAL;
  }

  if ((state_ != VideoNodeState::OPEN) &&
      (state_ != VideoNodeState::CONFIGURED) &&
      (state_ != VideoNodeState::PREPARED) &&
      (state_ != VideoNodeState::STARTED)) {
    VLOGE("Invalid device state %d ", static_cast<int>(state_));
    return -EINVAL;
  }

  format->SetType(buffer_type_);
  VLOGV("Device %s: (before) %s", name_.c_str(), format->Msg().c_str());

  int ret = ::ioctl(fd_->get(), VIDIOC_TRY_FMT, format->Get());
  if (ret < 0) {
    ret = -errno;
    VLOGE("%s VIDIOC_TRY_FMT failed ret %d : %s", name_.c_str(), ret,
          strerror(errno));
    return -errno;
  }

  VLOGV("Device %s: (after) %s", name_.c_str(), format->Msg().c_str());
  return 0;
}

int V4L2VideoNode::QueryFormat(struct v4l2_fmtdesc* format) {
  int ret = ::ioctl(fd_->get(), VIDIOC_ENUM_FMT, format);
  if (ret < 0)
    ret = -errno;

  return ret;
}

int V4L2VideoNode::GetCropCap(struct v4l2_cropcap* cropcap) {
  if (!cropcap)
    return -EINVAL;

  cropcap->type = buffer_type_;
  int ret = ::ioctl(fd_->get(), VIDIOC_CROPCAP, cropcap);
  if (ret < 0)
    ret = -errno;

  return ret;
}

int V4L2VideoNode::SetCropRectangle(struct v4l2_crop* crop) {
  if (!crop)
    return -EINVAL;

  crop->type = buffer_type_;
  int ret = ::ioctl(fd_->get(), VIDIOC_S_CROP, crop);
  if (ret < 0)
    ret = -errno;

  return ret;
}

/**
 * Get the current device node cropping settings.
 *
 * This call is allowed in all other states except in DEVICE_CLOSED.
 *
 * \param[out] crop pointer to the cropping settings read from driver.
 *
 *  \return NO_ERROR if everything went well
 *          INVALID_OPERATION if device is not in correct state (open)
 *          UNKNOWN_ERROR if we get an error from the v4l2 ioctl's
 */
int V4L2VideoNode::GetCropRectangle(struct v4l2_crop* crop) {
  if (!crop)
    return 1;

  crop->type = buffer_type_;
  int ret = ::ioctl(fd_->get(), VIDIOC_G_CROP, crop);
  if (ret < 0)
    ret = -errno;

  return ret;
}
