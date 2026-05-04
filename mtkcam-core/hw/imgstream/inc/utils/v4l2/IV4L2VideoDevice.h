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

#ifndef HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2VIDEODEVICE_H_
#define HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2VIDEODEVICE_H_

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "FrameBuffer.h"
#include "IV4L2BufferMonitor.h"
#include "IMediaDevice.h"
#include "PixelFormat.h"

namespace NSCam {
namespace NSImgStream {

class IV4L2VideoDevice : public IV4L2BufferObserver {
 public:
                IV4L2VideoDevice() = default;
  virtual       ~IV4L2VideoDevice() = default;
  static auto   make(
                    IMediaDevice& media_device,
                    const std::string& port_name,
                    const std::string& entity_name,
                    const int port_index) -> std::shared_ptr<IV4L2VideoDevice>;

  virtual void  dumpState(NSCam::IPrinter* printer) const = 0;
  virtual int   setMonitor(const std::shared_ptr<IV4L2BufferMonitor>& m) = 0;

  virtual int   openDevice() = 0;
  virtual int   closeDevice() = 0;
  virtual int   getFormat(PixelFormat& format) = 0;
  virtual int   setFormat(PixelFormat& format) = 0;

  virtual int   importBuffer(int count) = 0;

  virtual int   streamOn() = 0;
  virtual int   streamOff() = 0;

  virtual int   queueBuffer(
                    const FrameBuffer& buffer,
                    IMediaRequest* request = nullptr,
                    int timeout = -1) = 0;
  virtual int   dequeBuffer() = 0;
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2VIDEODEVICE_H_
