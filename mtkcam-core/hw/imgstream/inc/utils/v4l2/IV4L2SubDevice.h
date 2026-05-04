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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2SUBDEVICE_H_
#define HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2SUBDEVICE_H_

#include <mtk_imgsys.h>  // kernel-headers: struct init_info

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"
#include "mtkcam-core/hw/imgstream/eightcc.h"

#include "SceneEvent.h"

namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
class IV4L2SubDevice {
 public:
  virtual       ~IV4L2SubDevice() = default;

 public:
  virtual auto  toString() const -> std::string = 0;
  virtual void  dumpState(NSCam::IPrinter* printer) const = 0;

 public:
  virtual int   getDeviceFd() const = 0;

 public:
  virtual int   queryEvent(SceneEvent& event) = 0;

 public:
  virtual int   setInitInfo(init_info* info) = 0;
  virtual int   setControl(int code, int32_t value) = 0;
  virtual int   getControl(int code, int32_t* value) = 0;

 public:
  struct RequestMemory {
    bool      request;  // 1:alloc, 0:free
    uint8_t   is_smvr;
    uint8_t   is_capture;
  };
  virtual int   requestMemory(const RequestMemory& args) = 0;

 public:
  virtual int   mapKVA(const std::unordered_set<int>& fds) = 0;
  virtual int   unmapKVA(const std::unordered_set<int>& fds) = 0;

 public:
  virtual int   mapIOVA(const std::unordered_set<int>& fds) = 0;
  virtual int   unmapIOVA(const std::unordered_set<int>& fds) = 0;

 public:
  virtual int   acquireFenceFd(std::vector<int>& fences) = 0;
  virtual int   releaseFenceFd(const std::vector<int>& fences) = 0;
};


/******************************************************************************
 *
 ******************************************************************************/
class IDefaultSubDeviceProvider {
 public:
  static        IDefaultSubDeviceProvider& instance();
  virtual       ~IDefaultSubDeviceProvider() = default;

 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const = 0;

 public:
  virtual auto  acquire(const EIGHTCC& userId)
                    -> std::shared_ptr<IV4L2SubDevice> = 0;
  virtual void  release(const EIGHTCC& userId,
                        std::shared_ptr<IV4L2SubDevice>& subdev) = 0;
};


};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_INC_UTILS_V4L2_IV4L2SUBDEVICE_H_
