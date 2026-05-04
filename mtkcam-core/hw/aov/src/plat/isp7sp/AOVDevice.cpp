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

#include "hw/aov/src/plat/isp7sp/AOVDevice.h"

#include <vector>

#include "AOVDevice.h"
#include "SystemCall.h"

IAOVDevice& IAOVDevice::getInstance() {
  static AOVDevice device("/dev/mtk_aov");

  return device;
}

bool AOVDevice::isSupport() {
  return true;
}

int AOVDevice::startDevice(UserParam& info) {
  debug_mode_ = info.debug_mode;

  int ret = DevControl::ioctl(AOV_DEV_START, &info);
  if (ret < 0) {
    LOG_ERR("failed to set sensor info: %d", ret);
    return ret;
  }

  allocate_event_thread = std::async(std::launch::async, [&]() -> void {
    event_ = new AOVEvent();
  });

  std::atomic_store_explicit(&started_, true, std::memory_order_release);

  return 0;
}

int AOVDevice::notifySensor(const std::vector<int32_t> &sensor, bool enable) {
  struct sensor_notify notify;
  int ret;

  for (int index = 0, remain = sensor.size(); remain > 0;
    index += AOV_MAX_SENSOR_COUNT, remain -= AOV_MAX_SENSOR_COUNT) {
    if (remain > AOV_MAX_SENSOR_COUNT) {
      notify.count = AOV_MAX_SENSOR_COUNT;
      std::copy_n(sensor.begin() + index, AOV_MAX_SENSOR_COUNT, notify.sensor);
    } else {
      notify.count = remain;
      std::copy_n(sensor.begin() + index, remain, notify.sensor);
    }

    if (enable) {
      ret = DevControl::ioctl(AOV_DEV_SENSOR_ON, &notify);
    } else {
      ret = DevControl::ioctl(AOV_DEV_SENSOR_OFF, &notify);
    }

    if (ret < 0) {
      LOG_ERR("failed to notify sensor: %d", ret);
      return ret;
    }
  }

  return 0;
}

int AOVDevice::stopDevice() {
  std::atomic_store_explicit(&started_, false, std::memory_order_release);

  if (allocate_event_thread.valid()) {
    allocate_event_thread.wait();
  }

  if (event_) {
    delete event_;
    event_ = nullptr;
  }

  int ret = DevControl::ioctl(AOV_DEV_STOP);
  if (ret < 0) {
    LOG_ERR("failed to stop device: %d", ret);
    return ret;
  }

  return 0;
}
