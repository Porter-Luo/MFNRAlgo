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

#ifndef HW_AOV_SRC_PLAT_ISP7S_AOVDEVICE_H_
#define HW_AOV_SRC_PLAT_ISP7S_AOVDEVICE_H_

#include <string>
#include <vector>

#include "IAOVDevice.h"
#include "DevControl.h"
#include "SystemCall.h"
#include "SystemLog.h"

using AOVDequeue = struct aov_dqevent;

class AOVDevice : public IAOVDevice, public DevControl, public EventObserver {
 public:
  explicit AOVDevice(const std::string& dev_node)
    : DevControl(dev_node),
      debug_device_(0),
      image_callback_(1),
      debug_mode_(0),
      monitor_(nullptr),
      event_(nullptr),
      started_(false) {
    debug_device_ = NSCam::Utils::Properties::property_get_int32(
      "vendor.aovstream.debug_device", 0);

    image_callback_ = NSCam::Utils::Properties::property_get_int32(
      "vendor.aovstream.image_callback", 1);

    int ret = open();
    if (ret < 0) {
      LOG_ERR("failed to open AOV device");
    }

    event_ = new AOVEvent();
  }

  AOVDevice(const AOVDevice& other) = delete;

  AOVDevice(AOVDevice&&) = delete;

  AOVDevice& operator=(const AOVDevice&) = delete;

  AOVDevice& operator=(AOVDevice&&) = delete;

  ~AOVDevice() {
    if (event_) {
      delete event_;
      event_ = nullptr;
    }

    int ret = close();
    if (ret < 0) {
      LOG_ERR("failed to close AOV device");
    }
  }

  bool isSupport();

  int startDevice(UserParam& info);

  int setMonitor(EventMonitor* monitor) {
    if (monitor_) {
      monitor_->detach(*this);
    }

    monitor_ = monitor;
    if (monitor_) {
      monitor_->attach(*this);
    }

    return 0;
  }

  const std::string& getEventName() {
    return DevControl::getDevNode();
  }

  int getEventFD() {
    return getDevFD();
  }

  int getEventType() {
    return POLLPRI;
  }

  void notifyEvent(int status, int trace = 0) {
    bool started = std::atomic_load_explicit(&started_,
      std::memory_order_acquire);
    if (started == false) {
      if (debug_device_ || trace) {
        LOG_INF("AOV device is not started");
      }
      return;
    }

    int ret = queryEvent();
    if (ret < 0) {
      LOG_ERR("failed to query event: %d", ret);
      return;
    }

    if (event_ready_) {
      if (debug_device_ || trace) {
        LOG_INF("notify event callback+");
      }

      event_ready_(event_);

      if (debug_device_ || trace) {
        LOG_INF("notify event callback-");
      }
    } else {
      LOG_INF("null notify event callback");
    }
  }

  int notifySensor(const std::vector<int32_t> &sensor, bool enable);

  int stopDevice();

 private:
  int open() { return DevControl::open(O_RDWR); }

  int close() {
    return DevControl::close();
  }

  int queryEvent() {
    AOVDequeue dequeue;

    // For general debug
    dequeue.yuvo1_output = &event_->yuvo1_output[0];
    dequeue.yuvo2_output = &event_->yuvo2_output[0];
    dequeue.aie_output = &event_->aie_output[0];
    dequeue.fld_output = &event_->fld_output[0];
    dequeue.apu_output = &event_->apu_output[0];

    // For ndd dump
    dequeue.imgo_output = &event_->imgo_output[0];
    dequeue.aao_output = &event_->aao_output[0];
    dequeue.aaho_output = &event_->aaho_output[0];
    dequeue.meta_output = &event_->meta_output[0];
    dequeue.awb_output = &event_->awb_output[0];

    if (debug_device_) {
      LOG_INF("Dequeue event+");
    }

    int ret = DevControl::ioctl(AOV_DEV_DQEVENT, &dequeue);

    if (debug_device_) {
      LOG_INF("Dequeue event-");
    }

    if (ret < 0) {
        LOG_ERR("failed to query evice event: %d", ret);
        return ret;
    }

    event_->session = dequeue.session;
    event_->frame_id = dequeue.frame_id;
    event_->frame_width = dequeue.frame_width;
    event_->frame_height = dequeue.frame_height;
    event_->frame_mode = dequeue.frame_mode;
    event_->detect_mode = dequeue.detect_mode;

    if (event_->detect_mode || debug_mode_) {
      event_->yuvo1_width = dequeue.yuvo1_width;
      event_->yuvo1_height = dequeue.yuvo1_height;
      event_->yuvo1_format = dequeue.yuvo1_format;

      event_->yuvo2_width = dequeue.yuvo2_width;
      event_->yuvo2_height = dequeue.yuvo2_height;
      event_->yuvo2_format = dequeue.yuvo2_format;
      if ((debug_mode_ == AOV_DEBUG_MODE_NDD) || (image_callback_)) {
          event_->yuvo1_stride = dequeue.yuvo1_stride;
          event_->yuvo2_stride = dequeue.yuvo2_stride;
      } else {
          event_->yuvo1_stride = 0;
          event_->yuvo2_stride = 0;
      }
      event_->aie_size = dequeue.aie_size;
      event_->fld_size = dequeue.fld_size;
      event_->apu_size = dequeue.apu_size;

      if (debug_mode_ == AOV_DEBUG_MODE_NDD) {
        event_->imgo_width = dequeue.imgo_width;
        event_->imgo_height = dequeue.imgo_height;
        event_->imgo_format = dequeue.imgo_format;
        event_->imgo_order = dequeue.imgo_order;
        event_->imgo_stride = dequeue.imgo_stride;
        event_->aao_size = dequeue.aao_size;
        event_->aaho_size = dequeue.aaho_size;
        event_->meta_size = dequeue.meta_size;
        event_->awb_size = dequeue.awb_size;
      }
    }

    return ret;
  }

  int debug_device_;
  int image_callback_;
  uint32_t debug_mode_;
  EventMonitor* monitor_;
  AOVEvent *event_;
  std::atomic<bool> started_;
};

#endif  // HW_AOV_SRC_PLAT_ISP7S_AOVDEVICE_H_
