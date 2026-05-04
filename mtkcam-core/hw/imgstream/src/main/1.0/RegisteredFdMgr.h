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

#ifndef HW_IMGSTREAM_SRC_MAIN_1_0_REGISTEREDFDMGR_H_
#define HW_IMGSTREAM_SRC_MAIN_1_0_REGISTEREDFDMGR_H_

#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <ostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "IV4L2SubDevice.h"

namespace NSCam {
namespace NSImgStream {


class RegisteredFdMgr {
 public:
  struct Record {
    int             tid{-1};
    struct timespec tsUser{0, 0};     // a timestamp when attached from a user.
    struct timespec tsKernel{0, 0};   // atimestamp when attached to kernel.
    uint64_t        fdsan{0};         // a fdsan owner tag was exchanged if !0.
  };
  using RegisteredFdMapT =
      std::unordered_map<int, std::shared_ptr<Record>>;

 private:
  const EIGHTCC           mEccID{"RGFdMgr"};

 protected:
  std::shared_ptr<IV4L2SubDevice> mSubDev;
  RegisteredFdMapT        mRegisteredFdMap;
  mutable std::mutex      mRegisteredFdMapLock;

 public:
          RegisteredFdMgr() = default;
          ~RegisteredFdMgr() = default;

 public:
  auto    toString() const -> std::string;
  void    print(NSCam::IPrinter* printer) const;
  void    accessSafely(std::function<void(RegisteredFdMapT const&)> cb) const;
  void    accessSafely(std::function<void(RegisteredFdMapT&)> cb);

 public:
  bool    attachFd(int fd, bool syncToKernel);
  bool    detachFd(int fd, bool syncToKernel);
};


std::ostream& operator<<(std::ostream&, const RegisteredFdMgr::Record& o);


};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_MAIN_1_0_REGISTEREDFDMGR_H_
