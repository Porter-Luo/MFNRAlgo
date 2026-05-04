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

#ifndef HW_AOV_INC_SYS_DEVCONTROL_H_
#define HW_AOV_INC_SYS_DEVCONTROL_H_

#include <string>

#include "SystemLog.h"
#include "SystemCall.h"

class DevControl {
 protected:
  explicit DevControl(const std::string& dev_node)
      : dev_node_(dev_node), dev_fd_(-1) {
    LOG_INF("%s device", dev_node_.c_str());
  }

  virtual ~DevControl() {
    if (isOpen()) {
      close();
    }
  }

  int open(int flags) {
    if (isOpen()) {
      LOG_VRB("fd(%d) opened", dev_fd_);
      return 0;
    }

    LOG_INF("%s open+", dev_node_.c_str());
    int ret = SystemCall::open(dev_node_.c_str(), flags);
    LOG_INF("%s open(%d)-", dev_node_.c_str(), ret);
    if (ret < 0) {
      LOG_ERR("failed to open device: %d", ret);
      return ret;
    }
    dev_fd_ = ret;

    return 0;
  }

  const std::string& getDevNode() {
    return dev_node_;
  }

  int ioctl(int request, void* arg = nullptr,
    bool profile = false, const char* info = nullptr) {
    if (!isOpen()) {
      LOG_INF("device fd(%d) closed", dev_fd_);
      return -EINVAL;
    }

    return SystemCall::ioctl(dev_fd_, request, arg, profile, info);
  }

  int close() {
    if (!isOpen()) {
      LOG_INF("device fd(%d) closed", dev_fd_);
      return -EINVAL;
    }

    LOG_INF("%s close+", dev_node_.c_str());
    int ret = SystemCall::close(dev_fd_);
    LOG_INF("%s close(%d)-", dev_node_.c_str(), ret);
    if (ret < 0) {
      LOG_ERR("failed to close device: %s", dev_node_.c_str());
      return ret;
    }

    dev_fd_ = -1;
    return 0;
  }

  bool isOpen() { return (dev_fd_ != -1); }

 protected:
  int getDevFD() {
    return dev_fd_;
  }

  std::string dev_node_;
  int dev_fd_;
};

#endif  // HW_AOV_INC_SYS_DEVCONTROL_H_
