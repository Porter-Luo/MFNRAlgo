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

#define LOG_TAG "imgstream-V4L2VideoDevice"

#include "hw/imgstream/src/utils/v4l2/V4L2VideoDevice.h"

#include <ios>
#include <limits>
#include <memory>
#include <utility>
#include <sstream>
#include <string>
#include <vector>

#include "ImgS-Aee.h"
#include "ImgS-bitops.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "SystemCall.h"
#include "V4L2Format.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
auto
IV4L2VideoDevice::
make(
    IMediaDevice& media_device,
    const std::string& port_name,
    const std::string& entity_name,
    const int port_index) -> std::shared_ptr<IV4L2VideoDevice> {
  IMGS_TRACE_NAME(I_INIT, "IV4L2VideoDevice::make");
  return std::make_shared<V4L2VideoDevice>(
              port_index, port_name,
              media_device.getEntityDevnodePath(entity_name));
}

/******************************************************************************
 *
 ******************************************************************************/
V4L2VideoDevice::
~V4L2VideoDevice() {
  // We just dump those devices which were QBUF-ed.
  MY_LOGK_IF(mIsEverQBUF, "%s", toString().c_str());

  // Don't call virtual function from a virtual constructor/destructor.
  MY_LOGF_IF(isOpen(), "Still opened... %s", toString().c_str());
}

V4L2VideoDevice::
V4L2VideoDevice(
    int port_index,
    const std::string& port_name,
    const std::string& node)
    : mPortIndex(port_index),
      mPortName(port_name),
      mDevName(node) {
}

/******************************************************************************
 *
 ******************************************************************************/
auto
V4L2VideoDevice::
toString() const -> std::string {
  std::ostringstream oss;
  oss << "V4L2VideoDevice: "
      << mDevFd << " -> " << mDevName
      << std::hex << " 0x" << mPortIndex << '(' << mPortName << ")"
      << std::hex << " Cap=0x" << mCapabilities
      << " " << toString_v4l2_buf_type(mBufferType)
      << " { " << toString_v4l2_memory(mMemoryType)
      << std::dec << " #REQBUFS="
                  << mREQBUFSCount.load(std::memory_order_relaxed)
      << std::hex << " Free=0x"
                  << mFreeBufsBitset.load(std::memory_order_relaxed)
      << ' ' << mQBufs.get()
      << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2VideoDevice::
dumpState(NSCam::IPrinter* printer) const {
  // We just dump those devices which were QBUF-ed.
  if (!mIsEverQBUF)
    return;

  printer->printFormatLine("%s", toString().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
int
V4L2VideoDevice::
openDevice() {
  IMGS_TRACE_NAME(I_INIT, "V4L2VideoDevice::openDevice");
  {
    if (isOpen()) {
      MY_LOGW("%s %d was opened", mDevName.c_str(), mDevFd);
      return -EEXIST;
    }

    int ret = System::Open(mDevName.c_str(), O_RDWR | O_NONBLOCK,
                  reinterpret_cast<uint64_t>(&mDevFd));
    if (cc_unlikely(ret < 0)) {
      MY_LOGW("Failed to open %s ret=%d", mDevName.c_str(), ret);
      return ret;
    }
    mDevFd = ret;
  }

  int ret;
  struct v4l2_capability caps = {};
  ret = System::Ioctl(mDevFd, VIDIOC_QUERYCAP, &caps);
  if (cc_unlikely(ret < 0)) {
    MY_LOGE("Failed to query device capability: %d", ret);
    TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_QUERYCAP fail err=%d(%s)",
        ret, strerror(-ret));
    closeDevice();
    return ret;
  }

  mCapabilities = (caps.capabilities & V4L2_CAP_DEVICE_CAPS)
                      ? caps.device_caps
                      : caps.capabilities;

  if (cc_unlikely(!(mCapabilities & V4L2_CAP_STREAMING))) {
    MY_LOGE("%s (%d) not support streaming", mPortName.c_str(), mDevFd);
    return -EINVAL;
  }

  if (mCapabilities & VIDEO_CAPTURE) {
    mBufferType = (mCapabilities & MULTI_PLANE)
                        ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
                        : V4L2_BUF_TYPE_VIDEO_CAPTURE;
  } else if (mCapabilities & VIDEO_OUTPUT) {
    mBufferType = (mCapabilities & MULTI_PLANE)
                        ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
                        : V4L2_BUF_TYPE_VIDEO_OUTPUT;
  } else if (mCapabilities & META_CAPTURE) {
    mBufferType = V4L2_BUF_TYPE_META_CAPTURE;
  } else if (mCapabilities & META_OUTPUT) {
    mBufferType = V4L2_BUF_TYPE_META_OUTPUT;
  } else {
    MY_LOGE("Invalid video device capability");
    return -EINVAL;
  }

  MY_LOGV("%s(%d) type %d", mPortName.c_str(), mDevFd, mBufferType);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
V4L2VideoDevice::
closeDevice() {
  IMGS_TRACE_NAME(I_INIT, "V4L2VideoDevice::closeDevice");
  if (!isOpen()) {
    MY_LOGV("%s %d was closed", mDevName.c_str(), mDevFd);
    return -EINVAL;
  }

  int ret = System::Close(mDevFd, reinterpret_cast<uint64_t>(&mDevFd));
  if (cc_unlikely(ret < 0)) {
    MY_LOGE("Failed to close %s %d", mDevName.c_str(), mDevFd);
    return ret;
  }

  mDevFd = -1;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int V4L2VideoDevice::getFormat(PixelFormat& format) {
  IMGS_TRACE_NAME(V_INIT, "V4L2VideoDevice::getFormat");
  V4L2Format v4l2_format = {};

  v4l2_format.type = mBufferType;
  MY_LOGV("%s(%d) format: %d",
    mPortName.c_str(), mDevFd, mBufferType);

  int ret = System::Ioctl(mDevFd, VIDIOC_G_FMT, &v4l2_format);
  if (cc_unlikely(ret < 0)) {
    MY_LOGE("Failed to get device format: %d", ret);
    TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_G_FMT fail err=%d(%s)",
        ret, strerror(-ret));
    return ret;
  }

  if (mCapabilities & (META_CAPTURE | META_OUTPUT)) {
    V4L2MetaFormat& data = v4l2_format;

    format.fourCC = data.dataformat;
    format.width = 0;
    format.height = 0;
    format.planes = 1;
    format.plane[0].bytes_per_line = data.buffersize;
    format.plane[0].buffer_size = data.buffersize;
  } else if (mCapabilities & MULTI_PLANE) {
    V4L2PixelFormatMP& data = v4l2_format;

    format.fourCC = data.pixelformat;
    format.width = data.width;
    format.height = data.height;
    format.planes = data.num_planes;
    for (int index = 0; index < format.planes; index++) {
      format.plane[index].bytes_per_line = data.plane_fmt[index].bytesperline;
      format.plane[index].buffer_size = data.plane_fmt[index].sizeimage;
    }
  } else {
    V4L2PixelFormat& data = v4l2_format;

    format.fourCC = data.pixelformat;
    format.width = data.width;
    format.height = data.height;
    format.planes = 1;
    format.plane[0].bytes_per_line = data.bytesperline;
    format.plane[0].buffer_size = data.sizeimage;
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int V4L2VideoDevice::setFormat(PixelFormat& format) {
  IMGS_TRACE_NAME(V_INIT, "V4L2VideoDevice::setFormat");
  V4L2Format v4l2_format = {};

  v4l2_format.type = mBufferType;
  if (mCapabilities & (META_CAPTURE | META_OUTPUT)) {
    MY_LOGV("%s(%d) meta", mPortName.c_str(), mDevFd);

    V4L2MetaFormat& data = v4l2_format;

    data.dataformat = format.fourCC;
    data.buffersize = format.plane[0].buffer_size;
  } else if (mCapabilities & MULTI_PLANE) {
    MY_LOGV("%s(%d) multi plane", mPortName.c_str(), mDevFd);

    V4L2PixelFormatMP& data = v4l2_format;

    data.width = format.width;
    data.height = format.height;
    data.pixelformat = format.fourCC;
    data.num_planes = format.planes;
    data.field = V4L2_FIELD_NONE;
    for (int index = 0; index < format.planes; index++) {
      data.plane_fmt[index].bytesperline = format.plane[index].bytes_per_line;
      data.plane_fmt[index].sizeimage = format.plane[index].buffer_size;
    }
  } else {
    MY_LOGV("%s(%d) single", mPortName.c_str(), mDevFd);

    V4L2PixelFormat& data = v4l2_format;

    data.width = format.width;
    data.height = format.height;
    data.pixelformat = format.fourCC;
    data.bytesperline = format.plane[0].bytes_per_line;
    data.field = V4L2_FIELD_NONE;
  }

  int ret = System::Ioctl(mDevFd, VIDIOC_S_FMT, &v4l2_format);
  if (cc_unlikely(ret < 0)) {
    MY_LOGE("Failed to set device format: %d", ret);
    TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_S_FMT fail err=%d(%s)",
        ret, strerror(-ret));
    return ret;
  }

  if (mCapabilities & (META_CAPTURE | META_OUTPUT)) {
    V4L2MetaFormat& data = v4l2_format;

    format.fourCC = data.dataformat;
    format.width = 0;
    format.height = 0;
    format.planes = 1;
    format.plane[0].bytes_per_line = data.buffersize;
    format.plane[0].buffer_size = data.buffersize;
  } else if (mCapabilities & MULTI_PLANE) {
    V4L2PixelFormatMP& data = v4l2_format;

    format.fourCC = data.pixelformat;
    format.width = data.width;
    format.height = data.height;
    format.planes = data.num_planes;
    for (int index = 0; index < format.planes; index++) {
      format.plane[index].bytes_per_line = data.plane_fmt[index].bytesperline;
      format.plane[index].buffer_size = data.plane_fmt[index].sizeimage;
    }
  } else {
    V4L2PixelFormat& data = v4l2_format;

    format.fourCC = data.pixelformat;
    format.width = data.width;
    format.height = data.height;
    format.planes = 1;
    format.plane[0].bytes_per_line = data.bytesperline;
    format.plane[0].buffer_size = data.sizeimage;
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
/*
int V4L2VideoDevice::createBuffer(int count,
  std::vector<std::unique_ptr<FrameBuffer>>* buffers) {
  CAM_TRACE_NAME(("V4L2VideoDevice::createBuffer count:"
                + std::to_string(count)).c_str());
  struct v4l2_requestbuffers reqbuf = {};

  reqbuf.count = count;
  reqbuf.type = mBufferType;
  reqbuf.memory = mMemoryType;
  CAM_TRACE_BEGIN("VIDIOC_REQBUFS");
  int ret = System::Ioctl(mDevFd, VIDIOC_REQBUFS, &reqbuf);
  CAM_TRACE_END();
  if (ret < 0) {
    MY_LOGE("Failed to create buffers(%d): %d", count, ret);
    return ret;
  }

  for (int index = 0; index < count; index++) {
    std::unique_ptr<FrameBuffer> buffer = createBuffer(index);
    if (!buffer) {
      MY_LOGE("Failed to create buffer(%d)", index);

      reqbuf.count = 0;
      reqbuf.type = mBufferType;
      reqbuf.memory = mMemoryType;

      int ret = System::Ioctl(mDevFd, VIDIOC_REQBUFS, &reqbuf);
      if (ret < 0) {
        MY_LOGE("Clear buffers(%d) to zero: %d", count, ret);
        return ret;
      }
      buffers->clear();
      return -EINVAL;
    }

    buffers->push_back(std::move(buffer));
  }

  mMemoryType = V4L2_MEMORY_MMAP;

  return count;
}
*/

/******************************************************************************
 *
 ******************************************************************************/
/*
auto
V4L2VideoDevice::
createBuffer(int index) -> std::unique_ptr<FrameBuffer> {
  CAM_TRACE_NAME(("V4L2VideoDevice::createBuffer index:"
                + std::to_string(index)).c_str());
  struct v4l2_plane v4l2Planes[VIDEO_MAX_PLANES] = {};
  struct v4l2_buffer buf = {};

  buf.index = index;
  buf.type = mBufferType;
  buf.memory = mMemoryType;
  buf.length = VIDEO_MAX_PLANES;
  buf.m.planes = v4l2Planes;

  CAM_TRACE_BEGIN("VIDIOC_QUERYBUF");
  int ret = System::Ioctl(mDevFd, VIDIOC_QUERYBUF, &buf);
  CAM_TRACE_END();
  if (ret < 0) {
    MY_LOGE("Failed to query buffer(%d): %d", index, ret);
    return nullptr;
  }

  const bool multiPlanar = V4L2_TYPE_IS_MULTIPLANAR(buf.type);
  const int numPlanes = multiPlanar ? buf.length : 1;

  if (numPlanes == 0 || numPlanes > VIDEO_MAX_PLANES) {
    MY_LOGE("Invalid number of planes: %d", numPlanes);
    return nullptr;
  }

  std::vector<FrameBuffer::Plane> planes;
  for (int nplane = 0; nplane < numPlanes; nplane++) {
    CAM_TRACE_NAME("VIDIOC_EXPBUF");
    struct v4l2_exportbuffer expbuf = {};

    expbuf.type = mBufferType;
    expbuf.index = buf.index;
    expbuf.plane = nplane;
    expbuf.flags = O_RDWR;
    ret = System::Ioctl(mDevFd, VIDIOC_EXPBUF, &expbuf);
    if (ret < 0) {
      MY_LOGE("Failed to export buffer: %d", ret);
      return nullptr;
    }

    FrameBuffer::Plane plane;
    plane.fd = expbuf.fd;

    if (mMemoryType == V4L2_MEMORY_MMAP) {
      if (multiPlanar) {
        plane.buffer = System::memory_map(
          mDevFd, V4L2_TYPE_IS_OUTPUT(mBufferType),
            buf.m.planes[nplane].length, buf.m.planes[nplane].m.mem_offset);
      } else {
        plane.buffer =
          System::memory_map(mDevFd, V4L2_TYPE_IS_OUTPUT(mBufferType),
            buf.length, buf.m.offset);
      }

      if (plane.buffer == MAP_FAILED) {
        return nullptr;
      }
    }

    plane.length = multiPlanar ? buf.m.planes[nplane].length : buf.length;

    planes.push_back(std::move(plane));
  }

  return std::make_unique<FrameBuffer>(std::move(planes));
}
*/

/******************************************************************************
 *
 ******************************************************************************/
/*
int V4L2VideoDevice::destroyBuffer(
    std::vector<std::unique_ptr<FrameBuffer>>* buffers) {
  CAM_TRACE_NAME("V4L2VideoDevice::destroyBuffer");
  for (int index = 0; index < buffers->size(); index) {
    const std::vector<FrameBuffer::Plane>& planes =
      buffers->at(index)->GetplaneCount();

    for (int nplane = 0; nplane < planes.size(); nplane++) {
      if (mMemoryType == V4L2_MEMORY_MMAP) {
        System::memory_unmap(planes.at(nplane).buffer,
                             planes.at(nplane).length);
      }
    }
  }

  buffers->clear();

  return 0;
}
*/

/******************************************************************************
 *
 ******************************************************************************/
int V4L2VideoDevice::importBuffer(int count) {
  IMGS_TRACE_NAME(D_INIT, "V4L2VideoDevice::importBuffer");

  // We don't expect to allocate so many buffers for good memory footprint.
  // To avoid over design in reality, we haven't supported buffer count > 64.
  const auto maxDigits = std::numeric_limits<FreeBufsBitsetT>::digits;
  const auto maxValue = std::numeric_limits<FreeBufsBitsetT>::max();
  const auto bitmask = (maxValue >> (maxDigits - count));
  MY_LOGF_IF(count > maxDigits, "Not support count=%d > %d", count, maxDigits);
  MY_LOGF_IF(bitmask == 0, "bitmask==0, %d %d %" PRIx64,
            count, maxDigits, static_cast<uint64_t>(maxValue));
  {
    std::lock_guard<std::mutex> _l(mFreeBufsBitsetLock);
    mFreeBufsBitset.store(bitmask, std::memory_order_relaxed);
  }
  do {
    std::lock_guard<std::mutex> _l(mQBufsInitLock);
#if 0  // better performance
    if (count == mREQBUFSCount.load()) {
      memset(mQBufs, 0, sizeof(QBufsElementT) * count);
      break;
    }
#endif
    {
      mQBufs.reset(new QBufsElementT[count]);  // free old; alloc new
      memset(mQBufs.get(), 0, sizeof(QBufsElementT) * count);
    }
    mREQBUFSCount.store(count, std::memory_order_relaxed);
  } while (0);

  {
    IMGS_TRACE_NAME(D_INIT, "VIDIOC_REQBUFS");

    struct v4l2_requestbuffers buffer = {};
    buffer.count = count;
    buffer.type = mBufferType;
    buffer.memory = V4L2_MEMORY_DMABUF;

    int ret = System::Ioctl(mDevFd, VIDIOC_REQBUFS, &buffer);
    if (cc_unlikely(ret < 0)) {
      MY_LOGE("VIDIOC_REQBUFS count=%d ret=%d): ", count, ret);
      TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_REQBUFS fail err=%d(%s)",
          ret, strerror(-ret));
      return ret;
    }

    if (cc_unlikely(buffer.count < count)) {
      MY_LOGE("Not enough buffer count: %d", count);
      return -ENOMEM;
    }
  }

  mMemoryType = V4L2_MEMORY_DMABUF;

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int V4L2VideoDevice::releaseBuffer() {
  IMGS_TRACE_NAME(I_INIT, "V4L2VideoDevice VIDIOC_REQBUFS count=0");

  struct v4l2_requestbuffers buffer = {};
  buffer.count = 0;
  buffer.type = mBufferType;
  buffer.memory = mMemoryType;

  int ret = System::Ioctl(mDevFd, VIDIOC_REQBUFS, &buffer);
  if (cc_unlikely(ret < 0)) {
    MY_LOGE("Failed to release buffer: %d", ret);
    TRIGGER_AEE_IMGSYS_KERNEL("VIDIOC_REQBUFS fail err=%d(%s)",
        ret, strerror(-ret));
    return ret;
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
V4L2VideoDevice::
streamOn() {
  IMGS_TRACE_NAME(I_INIT, "V4L2VideoDevice: VIDIOC_STREAMON");
  int ret;
  {
    TimeProfiler tpf;
    {
      ret = System::Ioctl(mDevFd, VIDIOC_STREAMON, &mBufferType);
    }
    auto elapsedTimeNS = tpf.elapsedTime();
    if (cc_unlikely(buildtype() != 'e' && elapsedTimeNS >= 2000000000)) {
      MY_LOGW("%s: VIDIOC_STREAMON takes %s ns",
              mPortName.c_str(), std::to_string(elapsedTimeNS).c_str());
    }
  }
  {
    if (cc_unlikely(ret < 0)) {
      MY_LOGE("VIDIOC_STREAMON fail err=%d <%s>", ret, mPortName.c_str());
      return ret;
    }
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
V4L2VideoDevice::
streamOff() {
  IMGS_TRACE_NAME(I_INIT, "V4L2VideoDevice: VIDIOC_STREAMOFF");
  int ret;
  {
    TimeProfiler tpf;
    {
      ret = System::Ioctl(mDevFd, VIDIOC_STREAMOFF, &mBufferType);
    }
    auto elapsedTimeNS = tpf.elapsedTime();
    if (cc_unlikely(buildtype() != 'e' && elapsedTimeNS > 3000000000)) {
      MY_LOGW("%s: VIDIOC_STREAMOFF takes %s ns",
              mPortName.c_str(), std::to_string(elapsedTimeNS).c_str());
    }
  }
  {
    if (cc_unlikely(ret < 0)) {
      MY_LOGE("VIDIOC_STREAMOFF fail err=%d <%s>", ret, mPortName.c_str());
      return ret;
    }
  }

  auto monitor = mMonitor.lock();
  if (cc_likely(monitor)) {
    MY_LOGK("detachObserver port:%d(%s)", mPortIndex, mPortName.c_str());
    monitor->detachObserver(shared_from_this(), mPortIndex);
    monitor.reset();
    mMonitor.reset();
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int
V4L2VideoDevice::
acquireBufferIndex() {
  IMGS_TRACE_NAME(V_ENQ, "V4L2VideoDevice::acquireBufferIndex");

  // clear the first 1 bit, starting from LSB.
  auto clrbit = [](auto bitmask) { return (bitmask & (bitmask - 1)); };

  auto bitvalue = [this, clrbit]() {
    do {
      auto bitvalue = mFreeBufsBitset.load(std::memory_order_relaxed);
      // Take one available bit.
      while (!mFreeBufsBitset.compare_exchange_weak(
                bitvalue, clrbit(bitvalue),
                std::memory_order_relaxed, std::memory_order_relaxed)) {}
      if (cc_likely(bitvalue != 0))
        return bitvalue;

      {
        // No buffer => should very few to happen
        std::unique_lock<std::mutex> _l(mFreeBufsBitsetLock);
        bitvalue = mFreeBufsBitset.load(std::memory_order_relaxed);
        if (cc_unlikely(bitvalue == 0)) {
          MY_LOGW("wait for buffer index");
          mFreeBufsBitsetCond.wait(_l);
        }
      }
    } while (1);
  }();

  uint32_t index = countr_zero_64(bitvalue);
  MY_LOGF_IF(index >= mREQBUFSCount.load(std::memory_order_relaxed),
            "index:%d out of range", index);

  // [Order] Ensure the index is available before we take mQBufs[index],
  // although there's a relation already between them.
  std::atomic_thread_fence(std::memory_order_acquire);

  // auto oldBuf = mQBufs[index].exchange(buf, std::memory_order_relaxed);
  // MY_LOGF_IF(oldBuf, "Old buffer:%p != nullptr at index:%d", oldBuf, index);

  return index;
}

void
V4L2VideoDevice::
releaseBufferIndex(uint32_t index) {
  IMGS_TRACE_NAME(V_CB, "V4L2VideoDevice::releaseBufferIndex");

  MY_LOGF_IF(index >= mREQBUFSCount.load(std::memory_order_relaxed),
            "Bad index:%d %d", index, mREQBUFSCount.load());
  // auto buf = mQBufs[index].exchange(nullptr, std::memory_order_relaxed);
  // MY_LOGF_IF(!buf, "Bad buffer at index:%d", index);

  // [Order] Ensure mQBufs[index] = nullptr before we release the "index" below.
  std::atomic_thread_fence(std::memory_order_release);
  {
    auto setbit = [](auto value, auto i) { return (value | (1UL << i)); };

    auto expected = mFreeBufsBitset.load(std::memory_order_relaxed);
    while (!mFreeBufsBitset.compare_exchange_weak(
              expected, setbit(expected, index),  // Set the bit to 1.
              std::memory_order_relaxed, std::memory_order_relaxed)) {}

    if (cc_unlikely(expected == 0)) {
      MY_LOGW("free buf bitset: 0 -> 0x%" PRIx64,
              static_cast<uint64_t>(setbit(expected, index)));

      // [Order] Ensure to do notify just after waiting or before locking.
      std::lock_guard<std::mutex> _l(mFreeBufsBitsetLock);

      // More than one waiters are trying QBUF, perhaps.
      mFreeBufsBitsetCond.notify_all();
    }
  }
//  return buf;
}

/******************************************************************************
 *
 ******************************************************************************/
int V4L2VideoDevice::queueBuffer(
  const FrameBuffer& buffer,
  IMediaRequest* request,
  int timeout __unused) {
  IMGS_TRACE_NAME(V_ENQ, "V4L2VideoDevice::queueBuffer");

  mIsEverQBUF = true;
  int index = acquireBufferIndex();

  V4L2Plane v4l2_planes[VIDEO_MAX_PLANES] = {};
  V4L2Buffer v4l2_buffer = {
    .index = static_cast<uint32_t>(index),
    .type = static_cast<uint32_t>(mBufferType),
    .bytesused = 0,
    .flags = 0,
    // .field = 0,
    // .timestamp = 0,
    // .timecode = 0,
    // .sequence = 0,
    .memory = static_cast<uint32_t>(mMemoryType),
    // .length = 0,
    // .reserved2 = 0,
    // .request_fd = 0,
  };

  if (cc_likely(request)) {
    v4l2_buffer.flags |= V4L2_BUF_FLAG_REQUEST_FD;
    v4l2_buffer.request_fd = request->getRequestFD();
  }

  if (v4l2_buffer.memory == V4L2_MEMORY_DMABUF) {
    if (V4L2_TYPE_IS_MULTIPLANAR(v4l2_buffer.type)) {
      for (int i = 0; i < buffer.planeNum; i++) {
        v4l2_planes[i].m.fd = buffer.planes[i].fd;
        v4l2_planes[i].reserved[2] = buffer.planes[i].offset;
      }
    } else {
      v4l2_buffer.m.fd = buffer.planes[0].fd;
      v4l2_buffer.reserved2 = buffer.planes[0].offset;
    }
  }

  if (V4L2_TYPE_IS_MULTIPLANAR(v4l2_buffer.type)) {
    v4l2_buffer.length = buffer.planeNum;
    v4l2_buffer.m.planes = v4l2_planes;
    if (V4L2_TYPE_IS_OUTPUT(v4l2_buffer.type)) {
      for (int i = 0; i < buffer.planeNum; i++) {
        v4l2_planes[i].bytesused = 0;
        v4l2_planes[i].length = buffer.planes[i].bufsize;
      }
    }
  } else {
    v4l2_buffer.length = buffer.planes[0].bufsize;
  }


  int ret = System::QueueVideoNodeBuf(mDevFd, &v4l2_buffer);
  if (cc_unlikely(ret < 0)) {
    MY_LOGE("Failed to queue buffer %s: %d", mPortName.c_str(), ret);

    MY_LOGE("buffer index(%d), type(%d), memory(%d), flags(0x%x), request(%d)",
      v4l2_buffer.index, v4l2_buffer.type, v4l2_buffer.memory,
      v4l2_buffer.flags, v4l2_buffer.request_fd);

    if (v4l2_buffer.memory == V4L2_MEMORY_DMABUF) {
      if (V4L2_TYPE_IS_MULTIPLANAR(v4l2_buffer.type)) {
        for (int i = 0; i < buffer.planeNum; i++) {
          MY_LOGE("multi buffer plane(%d), fd(%d), offset(%d)",
            i, v4l2_planes[i].m.fd, v4l2_planes[i].reserved[2]);
        }
      } else {
        MY_LOGE("single buffer plane(0), fd(%d), offset(%d)",
          v4l2_buffer.m.fd, v4l2_buffer.reserved2);
      }
    }

    if (V4L2_TYPE_IS_MULTIPLANAR(v4l2_buffer.type)) {
      MY_LOGE("buffer length(%d), multi planes(%p)",
        v4l2_buffer.length, v4l2_buffer.m.planes);
    } else {
      MY_LOGE("buffer length(%d), single plane",
        v4l2_buffer.length);
    }

    if (V4L2_TYPE_IS_OUTPUT(v4l2_buffer.type)) {
      if (V4L2_TYPE_IS_MULTIPLANAR(v4l2_buffer.type)) {
        for (int i = 0; i < buffer.planeNum; i++) {
          MY_LOGE("multi buffer plane(%d), used(%d), length(%d)",
            i, v4l2_planes[i].bytesused, v4l2_planes[i].length);
        }
      } else {
        MY_LOGE("single buffer plane(0), used(%d)",
          v4l2_buffer.bytesused);
      }
    }

    return ret;
  }

  auto monitor = mMonitor.lock();
  if (cc_likely(monitor)) {
    if (cc_likely(v4l2_buffer.flags & V4L2_BUF_FLAG_REQUEST_FD)) {
      monitor->attachRequestBuffer(
                    v4l2_buffer.request_fd,
                    v4l2_buffer.index);
    } else {
      MY_LOGF("Not supported: no V4L2_BUF_FLAG_REQUEST_FD");
    }
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
int V4L2VideoDevice::dequeBuffer() {
  IMGS_TRACE_NAME(D_CB, "V4L2VideoDevice::dequeBuffer");
  int status = -1;
  V4L2Buffer v4l2_buffer;
  V4L2Plane v4l2_planes[VIDEO_MAX_PLANES];

  v4l2_buffer.type = mBufferType;
  v4l2_buffer.memory = mMemoryType;

  if (V4L2_TYPE_IS_MULTIPLANAR(v4l2_buffer.type)) {
    v4l2_buffer.length = VIDEO_MAX_PLANES;
    v4l2_buffer.m.planes = v4l2_planes;
  }

  int count = 0;
  int ret;
  do {
    ret = System::DQueueVideoNodeBuf(mDevFd, &v4l2_buffer);
    if (cc_unlikely((ret < 0) && (ret != EAGAIN))) {
      MY_LOGE("Failed to dequeue buffer: %d", ret);
      return status;
    }

    if (cc_likely(ret != EAGAIN)) {
      break;
    }

    count++;
  } while (count < 10);

  if (cc_unlikely(ret < 0)) {
    MY_LOGE("Failed to dequeue buffer: %d", ret);
    return status;
  }

  auto monitor = mMonitor.lock();
  if (cc_likely(monitor)) {
    if (cc_likely(v4l2_buffer.flags & V4L2_BUF_FLAG_REQUEST_FD)) {
      monitor->detachRequestBuffer(
                    v4l2_buffer.request_fd,
                    v4l2_buffer.index);
    } else {
      MY_LOGF("Not supported: no V4L2_BUF_FLAG_REQUEST_FD");
    }
  }

  releaseBufferIndex(v4l2_buffer.index);
  status = (v4l2_buffer.flags & V4L2_BUF_FLAG_ERROR) ? -1 : 0;

  return status;
}

/******************************************************************************
 *
 ******************************************************************************/
int
V4L2VideoDevice::
setMonitor(const std::shared_ptr<IV4L2BufferMonitor>& monitor) {
  IMGS_TRACE_NAME(D_INIT, "V4L2VideoDevice::setMonitor");
  mMonitor = monitor;
  if (cc_likely(monitor)) {
    MY_LOGK("attachObserver port:%d(%s)", mPortIndex, mPortName.c_str());
    monitor->attachObserver(shared_from_this(), mPortIndex);
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2VideoDevice::
onNotify(int code __unused) {
  IMGS_TRACE_NAME(D_CB, "V4L2VideoDevice::onNotify");
  {
    startToDequeueBuffer();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2VideoDevice::
startToDequeueBuffer() {
  dequeBuffer();
}

};  // namespace NSImgStream
};  // namespace NSCam
