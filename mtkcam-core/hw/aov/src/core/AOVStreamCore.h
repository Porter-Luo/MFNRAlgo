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

#ifndef HW_AOV_SRC_CORE_AOVSTREAMCORE_H_
#define HW_AOV_SRC_CORE_AOVSTREAMCORE_H_

#include <mtkcam-interfaces/hw/aov/IAOVStream.h>

#include <vector>
#include <memory>

#include "SystemTrace.h"
#include "ThreadPool.h"
#include "PropComponent.h"
#include "AAAComponent.h"
#include "TuneComponent.h"
#include "SensorComponent.h"
#include "DevComponent.h"
#include "SystemLog.h"

class AOVStreamCore {
 public:
  AOVStreamCore()
    : thread_pool_(ThreadPool::getInstance()),
      debug_log_(0),
      callback_(nullptr) {
    LOG_INF("AOVStreamCore+");

    thread_pool_.initPool();

    LOG_INF("AOVStreamCore-");
  }

  AOVStreamCore(const AOVStreamCore& other) = delete;

  AOVStreamCore(AOVStreamCore&&) = delete;

  AOVStreamCore& operator=(const AOVStreamCore&) = delete;

  AOVStreamCore& operator=(AOVStreamCore&&) = delete;

  ~AOVStreamCore() {
    LOG_INF("~AOVStreamCore+");

    thread_pool_.deInitPool();

    LOG_INF("~AOVStreamCore-");
  }

  MBOOL isSupport() {
    if (dev_component_.isSupport()) {
      return MTRUE;
    }

    return MFALSE;
  }

  MBOOL startStream(UserParam& userParam);

  MBOOL notifySensor(const std::vector<int32_t> &sensor, bool enable);

  MBOOL stopStream();

 private:
  void notifyEvent(AOVEvent* event) {
    if (debug_log_)
      LOG_INF("notifyEvent+");
    if (callback_) {
      AOV_TRACE_BEGIN("AOV event");
      callback_->onCallback(event);
      AOV_TRACE_END();
    }

    if (debug_log_)
      LOG_INF("notifyEvent-");
  }

  std::mutex stream_lock_;
  ThreadPool& thread_pool_;

  PropComponent prop_component_;
  AAAComponent aaa_component_;
  TuneComponent tune_component_;
  SensorComponent sensor_component_;
  DevComponent dev_component_;

  int debug_log_;
  std::shared_ptr<IAOVStreamCallback> callback_;
};

#endif  // HW_AOV_SRC_CORE_AOVSTREAMCORE_H_
