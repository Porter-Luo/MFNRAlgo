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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_MC_V4L2_DEVICE_V4L2_DEVICE_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_MC_V4L2_DEVICE_V4L2_DEVICE_H_

#include <poll.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtkcam-core/utils/Compiler.h>

#include <linux/v4l2-subdev.h>
#include <linux/videodev2.h>
#include <sys/epoll.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#define CROS_CAMERA_EXPORT __attribute__((visibility("default")))

// #include <base/synchronization/lock.h>

enum Nodetype { videonode_type = 0, subdevnode_type };

struct Size {
  Size() : Size(0, 0) {}

  Size(unsigned int w, unsigned int h) : width(w), height(h) {}

  unsigned int width;
  unsigned int height;

  const std::string toString() const;
};

class SizeRange {
 public:
  SizeRange(): hStep(0), vStep(0) {}

  SizeRange(unsigned int width, unsigned int height)
      : min(width, height), max(width, height), hStep(1), vStep(1) {}

  SizeRange(unsigned int minW,
            unsigned int minH,
            unsigned int maxW,
            unsigned int maxH)
      : min(minW, minH), max(maxW, maxH), hStep(1), vStep(1) {}

  SizeRange(unsigned int minW,
            unsigned int minH,
            unsigned int maxW,
            unsigned int maxH,
            unsigned int hstep,
            unsigned int vstep)
      : min(minW, minH), max(maxW, maxH), hStep(hstep), vStep(vstep) {}

  Size min;
  Size max;
  unsigned int hStep;
  unsigned int vStep;
};

static inline bool v4l2_type_is_valid(uint32_t type) {
  return type == V4L2_BUF_TYPE_VIDEO_CAPTURE ||
         type == V4L2_BUF_TYPE_VIDEO_OUTPUT ||
         type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE ||
         type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE ||
         type == V4L2_BUF_TYPE_META_OUTPUT ||
         type == V4L2_BUF_TYPE_META_CAPTURE;
}

static inline bool v4l2_type_is_multiplanar(uint32_t type) {
  return V4L2_TYPE_IS_MULTIPLANAR(type);
}

static inline bool v4l2_type_is_output(uint32_t type) {
  return V4L2_TYPE_IS_OUTPUT(type);
}

static inline bool v4l2_type_is_capture(uint32_t type) {
  return !V4L2_TYPE_IS_OUTPUT(type);
}

static inline bool v4l2_type_is_meta(uint32_t type) {
  return type == V4L2_BUF_TYPE_META_OUTPUT ||
         type == V4L2_BUF_TYPE_META_CAPTURE;
}

/*
 * Wrapper for v4l2_buffer to provide compatible
 * interfaces for multi-plane buffers.
 */
class CROS_CAMERA_EXPORT V4L2Buffer {
 public:
  V4L2Buffer();
  explicit V4L2Buffer(const V4L2Buffer& buf);

  const V4L2Buffer&     operator=(const V4L2Buffer& buf);

  uint32_t      Index() const { return v4l2_buf_.index; }
  void          SetIndex(uint32_t index) { v4l2_buf_.index = index; }
  uint32_t      Type() const { return v4l2_buf_.type; }
  void          SetType(uint32_t type);
  uint32_t      Flags() const { return v4l2_buf_.flags; }
  void          SetFlags(uint32_t flags) { v4l2_buf_.flags = flags; }
  uint32_t      Field() const { return v4l2_buf_.field; }
  void          SetField(uint32_t field) { v4l2_buf_.field = field; }

  struct timeval        Timestamp() const { return v4l2_buf_.timestamp; }
  void                  SetTimestamp(struct timeval timestamp) {
                          v4l2_buf_.timestamp = timestamp;
                        }
  struct v4l2_timecode  Timecode() const { return v4l2_buf_.timecode; }
  void                  SetTimecode(struct v4l2_timecode timecode) {
                          v4l2_buf_.timecode = timecode;
                        }

  uint32_t      Sequence() const { return v4l2_buf_.sequence; }
  void          SetSequence(uint32_t sequence) {
                  v4l2_buf_.sequence = sequence;
                }
  uint32_t      Memory() const { return v4l2_buf_.memory; }
  void          SetMemory(uint32_t memory) { v4l2_buf_.memory = memory; }
  uint32_t      Offset(uint32_t plane) const;
  void          SetOffset(uint32_t offset, uint32_t plane);
  uintptr_t     Userptr(uint32_t plane) const;
  void          SetUserptr(uintptr_t userptr, uint32_t plane);
  int           RequestFd() const;
  void          SetRequestFd(int fd);
  int           Fd(uint32_t plane) const;
  void          SetFd(int fd, uint32_t plane);
  uint32_t      BytesUsed(uint32_t plane) const;
  void          SetBytesUsed(uint32_t bytesused, uint32_t plane);
  uint32_t      Length(uint32_t plane) const;
  void          SetLength(uint32_t length, uint32_t plane);
  uint32_t      DataOffset(uint32_t plane) const;
  uint32_t      NumPlane() const;
  void          DisableSyncCache(void);
  /**
   * @brief V4L2Buffer state
   * Allowed state transitions:
   * digraph V4L2Buffer_FSM {
   *  ENTRY[shape=doublecircle,label="start"];
   *  EXIT[shape=doublecircle,label="end"];
   *
   *  ENTRY               -> FREE              [label="PipeMgr::setupBuffer()"]
   *  FREE                -> ACQUIRED [label="V4L2BufferPool::getV4L2Buffer()"]
   *  ACQUIRED            -> QUEUED               [label="PipeStream::enque()"]
   *  QUEUED              -> FREE                 [label="PipeStream::deque()"]
   *}
   */
  enum class BufferState {
    FREE,
    ACQUIRED,
    QUEUED,
  };
  void          TransitState(BufferState to);
  bool          isState(BufferState state) const {
    return state_.load(std::memory_order_acquire) == state;
  }
  BufferState   State() const;

  const struct v4l2_buffer*     Get() const { return &v4l2_buf_; }

  std::string   Msg() const;

 private:
  struct v4l2_buffer v4l2_buf_;
  // std::vector<struct v4l2_plane> planes_;  // For multi-planar buffers.
  std::array<struct v4l2_plane, VIDEO_MAX_PLANES> planes_ {};
  std::atomic<V4L2Buffer::BufferState> state_ { BufferState::FREE };
};

/*
 * Wrapper for v4l2_format to provide compatible
 * interfaces for multi-plane buffers.
 */
class CROS_CAMERA_EXPORT V4L2Format {
 public:
  V4L2Format() { v4l2_fmt_ = {}; }
  explicit V4L2Format(const struct v4l2_format& fmt) { v4l2_fmt_ = fmt; }

  const V4L2Format&     operator=(const V4L2Format& fmt);
  uint32_t  Type() const { return v4l2_fmt_.type; }
  void      SetType(uint32_t type);
  uint32_t  NumPlane() const;
  uint32_t  Width() const;
  void      SetWidth(uint32_t width);
  uint32_t  Height() const;
  void      SetHeight(uint32_t height);
  uint32_t  PixelFormat() const;
  void      SetPixelFormat(uint32_t format);
  uint32_t  Field() const;
  void      SetField(uint32_t field);
  uint32_t  BytesPerLine(uint32_t plane) const;
  void      SetBytesPerLine(uint32_t bytesperline, uint32_t plane);
  uint32_t  SizeImage(uint32_t plane) const;
  void      SetSizeImage(uint32_t size, uint32_t plane);

  struct v4l2_format*   Get() { return &v4l2_fmt_; }

  std::string   Msg() const;

  static std::string toString(uint32_t fourccFormat);

 private:
  struct v4l2_format v4l2_fmt_;
};

/**
 * A class encapsulating simple V4L2 device operations.
 *
 * Base class that contains common V4L2 operations used by video nodes and
 * subdevices. It provides a slightly higher interface than IOCTLS to access
 * the devices. It also stores:
 * - Name
 * - File descriptor
 */
class CROS_CAMERA_EXPORT V4L2Device {
 public:
  explicit V4L2Device(const std::string name);
  explicit V4L2Device(const std::string name, Nodetype type);

  virtual ~V4L2Device();

  // This method opens the V4L2 device.
  //
  // Args:
  //    |flags|: open flags, e.g. O_RDWR, O_NONBLOCK.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  virtual int Open(int flags);

  // This method closes the V4L2 device.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  virtual int Close();

  // These methods sets the control of V4L2 device.
  //
  // Args:
  //    |id|: control identifier.
  //    |value|: new value.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  template <typename VALTYPE>
  int SetControl(uint32_t id, VALTYPE value, int request_fd) {
    auto ext_control = to_ext_control(id, value);
    return SetControl(&ext_control, request_fd);
  }

  template <typename VALTYPE>
  int TryControl(uint32_t id, VALTYPE* value) {
    auto ext_control = to_ext_control(id, *value);
    int ret = TryControl(&ext_control);
    if (ret < 0) return ret;

    *value = from_ext_control<VALTYPE>(&ext_control);
    return ret;
  }

  // These methods gets the control of V4L2 device.
  //
  // Args:
  //    |id|: control identifier.
  //    |value|: current value.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  template <typename VALTYPE>
  int GetControl(uint32_t id, VALTYPE* value) {
    auto ext_control = to_ext_control(id, VALTYPE{});
    int ret = GetControl(&ext_control);
    if (ret < 0) return ret;

    *value = from_ext_control<VALTYPE>(&ext_control);
    return ret;
  }

  // This method enumerates the menu control items of V4L2 device.
  //
  // Args:
  //    |menu|: menu control.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int QueryMenu(v4l2_querymenu* menu);

  // This method enumerates the control of V4L2 device.
  //
  // Args:
  //    |control|: control.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int QueryControl(v4l2_queryctrl* control);

  // This method subscribes event of V4L2 device.
  //
  // Args:
  //    |event|: event type.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int SubscribeEvent(int event);

  // This method unsubscribes event of V4L2 device.
  //
  // Args:
  //    |event|: event type.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int UnsubscribeEvent(int event);

  // This method dequeues event of V4L2 device.
  //
  // Args:
  //    |event|: V4L2 event.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int DequeueEvent(struct v4l2_event* event);

  // This method checks whether V4L2 device is opened.
  //
  // Returns:
  //    True if it is opened.
  bool IsOpened() { return fd_->valid(); }

  // This method gets the name of V4L2 device.
  //
  // Returns:
  //    Device name.
  const std::string Name() { return name_; }

  int GetFd() {
    auto fd = fd_proxy_.load(std::memory_order_acquire);
    return LIKELY(fd > 0) ? fd : fd_->get();
  }
  ::NSCam::utils::sys::SharedFileDescriptor GetFileDescriptor() {
     return fd_; }
  Nodetype GetNotetype() { return nodetype_; }

  // private:
  int SetControl(struct v4l2_ext_control* ext_control, int request_fd);
  int TryControl(struct v4l2_ext_control* ext_control);
  int GetControl(struct v4l2_ext_control* ext_control);

 private:
  // Template for to_ext_control
  template <typename VALTYPE>
  struct v4l2_ext_control to_ext_control(uint32_t id, VALTYPE value);

  template <>
  struct v4l2_ext_control to_ext_control(uint32_t id, int32_t value) {
    struct v4l2_ext_control ext_ctrl{
      .id = id, .size = 0, .value = value,
    };
    return ext_ctrl;
  }

  template <>
  struct v4l2_ext_control to_ext_control(uint32_t id, int64_t value) {
    struct v4l2_ext_control ext_ctrl{
      .id = id, .size = 0, .value64 = value,
    };
    return ext_ctrl;
  }

  // Template for from_ext_control
  template <typename VALTYPE>
  VALTYPE from_ext_control(struct v4l2_ext_control* ext_control);

  template <>
  int32_t from_ext_control(struct v4l2_ext_control* ext_control) {
    return ext_control->value;
  }

  template <>
  int64_t from_ext_control(struct v4l2_ext_control* ext_control) {
    return ext_control->value64;
  }

  template <>
  std::string from_ext_control(struct v4l2_ext_control* ext_control) {
    return ext_control->string;
  }

 protected:
  std::string name_; /*!< path to device in file system, ex: /dev/video0 */

  /*!< file descriptor obtained when device is open */
  ::NSCam::utils::sys::SharedFileDescriptor fd_;
  std::atomic_int fd_proxy_ {-1};

  Nodetype nodetype_;
};

using SharedV4L2Device = std::shared_ptr<V4L2Device>;

class CROS_CAMERA_EXPORT V4L2DevicePoller {
 public:
  // NOTE: after construction, devices is guaranteed to be empty.
  explicit V4L2DevicePoller(std::vector<SharedV4L2Device>&& devices);
  explicit V4L2DevicePoller(SharedV4L2Device device);

  virtual ~V4L2DevicePoller() = default;

  // This method polls the V4L2 device.
  //
  // Args:
  //    |timeout_ms|: the number of milliseconds that Poll() should block
  //      waiting for devices to become ready.
  //    |ready_devices|: get the devices that become ready (optional)
  //    |events|: a bit mask specifying the events the client is
  //      interested in.
  //
  // Returns:
  //    On success, a positive number is returned; this is the number of
  //    devices which have the specified events occurred. A value of 0
  //    indicates that the call timed out and no file descriptors were ready.
  //    On error, -1 is returned.
  std::pair<int, std::vector<struct pollfd>> Poll(
    int timeout_ms,
    std::vector<SharedV4L2Device>* ready_devices = nullptr,
    int events = POLLPRI | POLLIN | POLLOUT | POLLERR);

 private:
  std::vector<SharedV4L2Device> devices_;

  std::vector<struct pollfd> poll_fds_;
};

class CROS_CAMERA_EXPORT V4L2DeviceEPoller {
 public:
  // NOTE: devices is not guaranteed to be empty.
  explicit V4L2DeviceEPoller(std::vector<SharedV4L2Device>&& devices,
                             int events = POLLPRI | POLLIN | POLLOUT | POLLERR);
  explicit V4L2DeviceEPoller(SharedV4L2Device device,
                             int events = POLLPRI | POLLIN | POLLOUT | POLLERR);

  virtual ~V4L2DeviceEPoller() = default;

  // This method polls the V4L2 device.
  //
  // Args:
  //    |timeout_ms|: the number of milliseconds that Poll() should block
  //      waiting for devices to become ready.
  //    |ready_devices|: get the devices that become ready (optional)
  //    |events|: a bit mask specifying the events the client is
  //      interested in.
  //
  // Returns:
  //    On success, a positive number is returned; this is the number of
  //    devices which have the specified events occurred. A value of 0
  //    indicates that the call timed out and no file descriptors were ready.
  //    On error, -1 is returned.
  std::pair<int, std::vector<epoll_event>*> Poll(
    int timeout_ms,
    std::vector<SharedV4L2Device>* ready_devices = nullptr);
  int adjustMonitoredFDs(const std::vector<SharedV4L2Device>& devices,
                         int events = POLLPRI | POLLIN | POLLOUT | POLLERR);

 private:
  std::vector<SharedV4L2Device> devices_ = {};
  std::vector<epoll_event> epoll_fds_ = {};
  epoll_event ctlSetting_ = {};
  NSCam::utils::sys::FileDescriptor epfd_;
  int epfd_proxy_ {-1};
};

/**
 * A class encapsulating simple V4L2 video device node operations.
 *
 * This class extends V4L2Device and adds extra internal state
 * and more convenience methods to manage an associated buffer pool
 * with the device.
 * This class introduces new methods specific to control video device nodes.
 */
class CROS_CAMERA_EXPORT V4L2VideoNode final : public V4L2Device {
 public:
  explicit V4L2VideoNode(const std::string name);
  explicit V4L2VideoNode(const std::string name, Nodetype type);

  ~V4L2VideoNode();

  // This method opens the video device.
  //
  // Args:
  //    |flags|: open flags, e.g. O_RDWR, O_NONBLOCK.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int Open(int flags) final;

  // This method closes the video device.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int Close() final;

  // This method gets the data format of video device.
  //
  // Args:
  //    |format|: V4L2 format returned.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int GetFormat(V4L2Format* format);

  // This method configures the data format of video device.
  //
  // Args:
  //    |format|: V4L2 format.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int SetFormat(const V4L2Format& format);

  // This method configures the selection rectangles of video device.
  //
  // Args:
  //    |selection|: V4L2 selection rectangle.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int SetSelection(struct v4l2_selection& selection);

  // This method get the memory type of video device.
  //
  // Returns:
  //    V4L2 memory type.
  enum v4l2_memory GetMemoryType();

  // This method get the buffer type of video device.
  //
  // Returns:
  //    V4L2 buffer type.
  enum v4l2_buf_type GetBufferType();

  // This method maps video device buffers into memory.
  //
  // Args:
  //    |index|: number of the buffer.
  //    |prot|: desired memory protection of the mapping.
  //    |flags|: mapping flags.
  //    |mapped|: mapped addresses.
  //
  // Returns:
  //    A pointer to the mapped area; MAP_FAILED on failure.
  int MapMemory(unsigned int index,
                int prot,
                int flags,
                std::vector<void*>* mapped);

  int UnmapMemory(unsigned int index, std::vector<void*> addr);

  // This method sets up buffers of the video device. If USERPTR memory type is
  // specified, the caller may need to fill in the userptr field of returned
  // buffers.
  //
  // Args:
  //    |num_buffers|: number of buffers to set up
  //    |is_cached|: whether the buffers are cached or not
  //    |memory_type_|: memory type of buffers
  //    |buffers|: buffers returned
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int SetupBuffers(size_t num_buffers,
                   bool is_cached,
                   enum v4l2_memory memory_type,
                   std::vector<V4L2Buffer>* buffers);

  // This method stops streaming of the video device.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int Stop();

  // This method starts streaming of the video device.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int Start();

  // This method grabs a buffer from the video device's outgoing queue.
  //
  // Args:
  //    |buf|: V4L2 buffer.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int GrabFrame(V4L2Buffer* buf);

  // This method enqueues a buffer in the video device's outgoing queue.
  //
  // Args:
  //    |buf|: V4L2 buffer.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int PutFrame(V4L2Buffer* buf);

  // This method exports a buffer as DMABUF file descriptors.
  //
  // Args:
  //    |index|: number of the buffer.
  //    |fds|: exported file descriptors.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int ExportFrame(unsigned int index, std::vector<int>* fds);

  int ExportFrame(v4l2_exportbuffer* export_buf);

  int TryFormat(V4L2Format* format);
  int QueryFormat(struct v4l2_fmtdesc* format);
  int GetCropCap(struct v4l2_cropcap* cropcap);
  int SetCropRectangle(struct v4l2_crop* crop);
  int GetCropRectangle(struct v4l2_crop* crop);
  int EnumFrameSizes(struct v4l2_frmsizeenum* framSize);

  // private:
  // This method queries the capabilities of the video device.
  //
  // Args:
  //    |cap|: V4L2 capabilities
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int QueryCap(struct v4l2_capability* cap);

  int QueryBuffer(int index, enum v4l2_memory memory_type, V4L2Buffer* buf);

  int RequestBuffers(size_t num_buffers, enum v4l2_memory memory_type);

  int QuerySupportedFdNums();

 private:
  int Qbuf(V4L2Buffer* buf);

  int Dqbuf(V4L2Buffer* buf);

  int StopLocked();

  void DestroyBufferPool();

  /**
   * @brief Video Node internal state
   *
   * Allowed state transitions:
   * digraph VideoNode_FSM {
   *  ENTRY[shape=doublecircle,label="start"];
   *  EXIT[shape=doublecircle,label="end"];
   *
   *  ENTRY->CLOSED [label="Video node construction"]
   *  CLOSED        -> OPEN             [label="Open()"]
   *  STARTED       -> PREPARED         [label="Stop(), StopLocked()"]
   *  PREPARED      -> PREPARED         [label="Stop(), StopLocked()"]
   *  PREPARED      -> CONFIGURED       [label="RequestBuffers(0): free all buffers"]
   *  CONFIGURED    -> PREPARED         [label="RequestBuffers(num_buffers): allocate num_buffers of buffers"]
   *  OPEN          -> CONFIGURED       [label="SetForamt()"]
   *  CONFIGURED    -> CONFIGURED       [label="SetForamt()"]
   *  PREPARED      -> CONFIGURED       [label="SetForamt()"]
   *  STARTED       -> CONFIGURED       [label="SetForamt()"]
   *  OPEN          -> OPEN             [label="GetForamt()"]
   *  CONFIGURED    -> CONFIGURED       [label="GetForamt()"]
   *  PREPARED      -> PREPARED         [label="GetForamt()"]
   *  STARTED       -> STARTED          [label="GetForamt()"]
   *  OPEN          -> OPEN             [label="TryForamt()"]
   *  CONFIGURED    -> CONFIGURED       [label="TryForamt()"]
   *  PREPARED      -> PREPARED         [label="TryForamt()"]
   *  STARTED       -> STARTED          [label="TryForamt()"]
   *  CONFIGURED    -> CLOSED           [label="Close() success"]
   *  CONFIGURED    -> ERROR            [label="Close() failed"]
   *  PREPARED      -> STARTED          [label="Start()"]
   *  CONFIGURED    -> STARTED          [label="Start()"]
   *  OPEN          -> OPEN             [label="SetSelection()"]
   *  CONFIGURED    -> CONFIGURED       [label="SetSelection()"]
   *  PREPARED      -> PREPARED         [label="SetSelection()"]
   *  STARTED       -> STARTED          [label="SetSelection()"]
   *  STARTED       -> STARTED          [label="GrabFrame()"]
   *  OPEN          -> OPEN             [label="MapMemory() success"]
   *  CONFIGURED    -> CONFIGURED       [label="MapMemory() success"]
   *  PREPARED      -> PREPARED         [label="MapMemory() success"]
   *  OPEN          -> ERROR            [label="MapMemory() failed"]
   *  CONFIGURED    -> ERROR            [label="MapMemory() failed"]
   *  PREPARED      -> ERROR            [label="MapMemory() failed"]
   *  CONFIGURED    -> PREPARED         [label="SetupBuffers() success"]
   *  CONFIGURED    -> PREPARED         [label="SetupBuffers() failed"]
   *}
   */
  enum class VideoNodeState {
    CLOSED = 0, /*!< kernel device closed */
    OPEN,       /*!< device node opened */
    CONFIGURED, /*!< device format set, IOC_S_FMT */
    PREPARED,   /*!< device has requested buffers (set_buffer_pool)*/
    STARTED,    /*!< stream started, IOC_STREAMON */
    ERROR       /*!< undefined state */
  };

  // Lock to protect |state_|
  // base::Lock state_lock_;

  VideoNodeState state_;

  // Device capture configuration
  V4L2Format format_;

  bool is_buffer_cached_;

  enum v4l2_buf_type buffer_type_;

  enum v4l2_memory memory_type_;
};

/**
 * A class encapsulating simple V4L2 sub device node operations.
 *
 * Sub-devices are control points to the new V4L2 media controller
 * architecture.
 */
class CROS_CAMERA_EXPORT V4L2Subdevice final : public V4L2Device {
 public:
  explicit V4L2Subdevice(const std::string name);
  explicit V4L2Subdevice(const std::string name, Nodetype type);

  ~V4L2Subdevice();

  // This method opens the sub-device.
  //
  // Args:
  //    |flags|: open flags, e.g. O_RDWR, O_NONBLOCK.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int Open(int flags) final;

  // This method closes the sub-device.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int Close() final;

  // This method configures format of the sub-device.
  //
  // Args:
  //    |format|: V4L2 sub-device format.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int SetFormat(struct v4l2_subdev_format& format);
  int SetFrameInterval(struct v4l2_subdev_frame_interval& frame_interval);
  int GetFrameInterval(struct v4l2_subdev_frame_interval& frame_interval);
  std::vector<v4l2_fract> enumFrameIntervals(int code, int w, int h);
  std::vector<unsigned int> enumPadCodes(unsigned int pad);

  int GetPDAFInformation(struct SET_PD_BLOCK_INFO_T &pd_blk_info,
                         unsigned int sensor_mode);

  int GetSeamlessSensorScenarios(
    uint32_t scenario, std::vector<uint32_t>& seamlessScenarios) const;

  int GetVcfeature(uint32_t scenario,
    std::vector<uint32_t>& vcFeature) const;

  uint32_t GetExtMetaSize(uint32_t sensorScenario) const;
  std::tuple<uint32_t, uint32_t> GetFrameLengthInfo() const;
  std::vector<SizeRange> enumPadSizes(unsigned int pad, unsigned int code);

  // This method configures the selection rectangles of sub-device pad.
  //
  // Args:
  //    |selection|: V4L2 sub-device selection rectangle.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int SetSelection(struct v4l2_subdev_selection& selection);

  // This method gets the format of sub-device pad.
  //
  // Args:
  //    |pad_index|: pad number.
  //    |width|: image width.
  //    |height|: image height.
  //    |code|: format code.
  //
  // Returns:
  //    0 on success; corresponding error code on failure.
  int GetPadFormat(int pad_index,
                   int* width,
                   int* height,
                   int* code,
                   int which = V4L2_SUBDEV_FORMAT_ACTIVE);

 private:
  std::string Msg(const struct v4l2_subdev_format& format) const;
  std::string Msg(const struct v4l2_subdev_selection& selection) const;
  std::string Msg(const struct v4l2_subdev_frame_interval& f_interval) const;
  std::string Msg(const struct mtk_pdaf_info_by_scenario &pd_blk_info) const;

  int GetFormat(struct v4l2_subdev_format* format);

 private:
  enum class SubdevState {
    CLOSED = 0, /*!< kernel device closed */
    OPEN,       /*!< device node opened */
    CONFIGURED, /*!< device format set, IOC_S_FMT */
    STARTED,
    ERROR /*!< undefined state */
  };

  // Lock to protect |state_|
  // base::Lock state_lock_;

  SubdevState state_;
};

static constexpr bool enableTimeBomb = ENABLE_TIMEBOMB;

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_MC_V4L2_DEVICE_V4L2_DEVICE_H_
