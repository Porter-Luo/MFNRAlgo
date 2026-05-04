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

#ifndef HW_IMGSTREAM_SRC_UTILS_V4L2_V4L2VIDEODEVICE_H_
#define HW_IMGSTREAM_SRC_UTILS_V4L2_V4L2VIDEODEVICE_H_

#include <linux/videodev2.h>

#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "IV4L2VideoDevice.h"

#include "mtkcam-interfaces/utils/std/Trace.h"


static inline std::string toString_v4l2_memory(int o) {
  switch (o) {
  #define CASE(_v_) case _v_: return #_v_;
  CASE(V4L2_MEMORY_MMAP)
  CASE(V4L2_MEMORY_USERPTR)
  CASE(V4L2_MEMORY_OVERLAY)
  CASE(V4L2_MEMORY_DMABUF)
  #undef CASE
  default: break;
  }
  return std::to_string(o);
}


static inline std::string toString_v4l2_buf_type(int o) {
  switch (o) {
  #define CASE(_v_) case _v_: return #_v_;
  CASE(V4L2_BUF_TYPE_VIDEO_CAPTURE)
  CASE(V4L2_BUF_TYPE_VIDEO_OUTPUT)
  CASE(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
  CASE(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
  CASE(V4L2_BUF_TYPE_META_CAPTURE)
  CASE(V4L2_BUF_TYPE_META_OUTPUT)
  CASE(V4L2_BUF_TYPE_PRIVATE)
  #undef CASE
  default: break;
  }
  return std::to_string(o);
}


namespace NSCam {
namespace NSImgStream {

class V4L2VideoDevice
    : public IV4L2VideoDevice
    , public std::enable_shared_from_this<V4L2VideoDevice> {
 private:
  static constexpr int VIDEO_CAPTURE =
      (V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_VIDEO_CAPTURE_MPLANE);
  static constexpr int VIDEO_OUTPUT =
      (V4L2_CAP_VIDEO_OUTPUT | V4L2_CAP_VIDEO_OUTPUT_MPLANE);
  static constexpr int META_CAPTURE = (V4L2_CAP_META_CAPTURE);
  static constexpr int META_OUTPUT = (V4L2_CAP_META_OUTPUT);
  static constexpr int MULTI_PLANE =
      (V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_VIDEO_OUTPUT_MPLANE);

//------------------------------------------------------------------------------
// Setup at constructor
 private:
  const int         mPortIndex = 0;
  const std::string mPortName;
  const std::string mDevName;

//------------------------------------------------------------------------------
// Setup at open
 private:
  int               mDevFd = -1;
  int               mCapabilities = 0;
  int               mMemoryType = 0;  // e.g. V4L2_MEMORY_DMABUF
  int               mBufferType = 0;  // e.g. V4L2_BUF_TYPE_META_OUTPUT

//------------------------------------------------------------------------------
// Setup once
 private:
  std::weak_ptr<IV4L2BufferMonitor> mMonitor;

//------------------------------------------------------------------------------
// Runtime
 private:
  // false: never QBUF before. (Just for debug)
  bool                              mIsEverQBUF = false;

  std::atomic<uint32_t>             mREQBUFSCount;
  using QBufsElementT = std::atomic<FrameBuffer*>;
  std::unique_ptr<QBufsElementT[]>  mQBufs;  // An array.
  mutable std::mutex                mQBufsInitLock;

  // bit field: 0=QBUF, 1=available
  using FreeBufsBitsetT = uint64_t;
  std::atomic<FreeBufsBitsetT>      mFreeBufsBitset;
  mutable std::mutex                mFreeBufsBitsetLock;
  std::condition_variable           mFreeBufsBitsetCond;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  auto  toString() const -> std::string;
  bool  isOpen() const { return (mDevFd != -1); }
//  auto  createBuffer(int index) -> std::unique_ptr<FrameBuffer>;
  void  startToDequeueBuffer();
  int   acquireBufferIndex();
  void  releaseBufferIndex(uint32_t index);

 public:
        ~V4L2VideoDevice();
        V4L2VideoDevice(
            int port_index,
            const std::string& port_name,
            const std::string& node);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IV4L2BufferObserver Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void  onNotify(int code);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IV4L2VideoDevice Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void  dumpState(NSCam::IPrinter* printer) const;

  int   setMonitor(const std::shared_ptr<IV4L2BufferMonitor>& monitor);

  int   openDevice();
  int   closeDevice();

  int   getFormat(PixelFormat& format);
  int   setFormat(PixelFormat& format);

/*
  int   createBuffer(
            int count,
            std::vector<std::unique_ptr<FrameBuffer>>* buffers);
  int   destroyBuffer(
            std::vector<std::unique_ptr<FrameBuffer>>* buffers);
*/

  int   importBuffer(int count);
  int   releaseBuffer();

  int   streamOn();
  int   streamOff();

  int   queueBuffer(
            const FrameBuffer& buffer,
            IMediaRequest* request,
            int timeout);
  int   dequeBuffer();
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_UTILS_V4L2_V4L2VIDEODEVICE_H_
