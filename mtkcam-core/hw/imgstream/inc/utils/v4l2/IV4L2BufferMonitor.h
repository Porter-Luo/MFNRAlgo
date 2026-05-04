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

#ifndef HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2BUFFERMONITOR_H_
#define HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2BUFFERMONITOR_H_

#include <memory>
#include <string>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "ThreadLoop.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
class IV4L2BufferObserver {
 public:
  static constexpr int NOTIFY_REQUEST_DONE = 0;

 public:
  virtual ~IV4L2BufferObserver() = default;

  virtual void onNotify(int code) = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class IV4L2BufferMonitor : public NSCam::NSImgStream::IThreadLoop {
 public:
  using ObserverT = IV4L2BufferObserver;

 public:
  static std::shared_ptr<IV4L2BufferMonitor> make(const char* name);

  virtual ~IV4L2BufferMonitor() = default;
          IV4L2BufferMonitor() = default;

 public:
  virtual void dumpState(NSCam::IPrinter* printer) const = 0;
  virtual auto getThreadName() const -> const char* = 0;

//------------------------------------------------------------------------------
// Observers
 public:
  virtual void attachObserver(
                    std::shared_ptr<ObserverT> const& observer,
                    int subject) = 0;
  virtual void detachObserver(
                    std::shared_ptr<ObserverT> const& observer,
                    int subject) = 0;

//------------------------------------------------------------------------------
// Subjects to observe.
// Subject: the buffer (indeces) and ports that each request associates with.
 public:
  virtual void attachRequestBuffer(int requestFd, uint32_t bufferIndex) = 0;
  virtual void detachRequestBuffer(int requestFd, uint32_t bufferIndex) = 0;

  virtual void notifyRequestDone(
          int requestFd,
          int portIndex[],
          size_t portIndexNum) = 0;
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2BUFFERMONITOR_H_
