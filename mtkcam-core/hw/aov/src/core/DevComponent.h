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

#ifndef HW_AOV_SRC_CORE_DEVCOMPONENT_H_
#define HW_AOV_SRC_CORE_DEVCOMPONENT_H_

#include <atomic>
#include <vector>

#include "Component.h"
#include "IAOVDevice.h"
#include "DevMonitor.h"
#include "EventHandler.h"
#include "SystemLog.h"

class DevComponent: public Component<DevComponent> {
 public:
  DevComponent()
    : session_(0),
      device_(IAOVDevice::getInstance()),
      monitor_(nullptr) {
  }

  ~DevComponent() {
    if (monitor_) {
      delete monitor_;
      monitor_ = nullptr;
    }
  }

  bool isSupport() {
    return device_.isSupport();
  }

  int startImpl(UserParam& userParam) {
    LOG_INF("dev component start(%p)+", &userParam);

    monitor_ = new DevMonitor("aov-monitor", debug_log_, -1);
    if (monitor_ == nullptr) {
      LOG_ERR("failed to create dev monitor");
      return -1;
    }

    int ret = device_.setMonitor(monitor_);
    if (ret < 0) {
      delete monitor_;
      monitor_ = nullptr;

      LOG_ERR("failed to set event monitor");
      return ret;
    }

    userParam.session =
      session_.fetch_add(1, std::memory_order_acq_rel) + 1;

    if (debug_log_)
      LOG_INF("dev start aov session(%d)", userParam.session);

    ret = device_.startDevice(userParam);
    if (ret < 0) {
      delete monitor_;
      monitor_ = nullptr;

      LOG_ERR("failed to start aov deivce");
      return ret;
    }

    handler_.initHandler(0, *monitor_);

    LOG_INF("dev component start(%p)-", &userParam);

    return 0;
  }

  int notifySensor(const std::vector<int32_t> &sensor, bool enable) {
    return device_.notifySensor(sensor, enable);
  }

  int stopImpl() {
    LOG_INF("dev component stop+");

    handler_.deInitHandler(0);

    int ret = device_.stopDevice();
    if (ret < 0) {
      LOG_ERR("failed to stop aov device");
      return ret;
    }

    ret = device_.setMonitor(nullptr);
    if (ret < 0) {
      LOG_ERR("failed to clear event monitor");
      return ret;
    }

    if (monitor_) {
      delete monitor_;
      monitor_ = nullptr;
    }

    LOG_INF("dev component stop-");

    return 0;
  }

  template <typename T, typename R>
  int bindEventReady(T* object, R (T::*Function)(AOVEvent*)) {
    if (debug_log_)
      LOG_INF("dev bindEventReady+");

    int ret = device_.bindEventReady(object, Function);
    if (ret < 0) {
      LOG_ERR("failed to bind event callback");
      return -1;
    }

    if (debug_log_)
      LOG_INF("dev bindEventReady-");

    return 0;
  }

 private:
  std::atomic<uint32_t> session_;
  IAOVDevice &device_;
  EventMonitor *monitor_;
  EventHandler handler_;
};

#endif  // HW_AOV_SRC_CORE_DEVCOMPONENT_H_
