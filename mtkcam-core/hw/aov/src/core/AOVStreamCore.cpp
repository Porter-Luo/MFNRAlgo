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

#include "hw/aov/src/core/AOVStreamCore.h"

#include <dlfcn.h>
#include <sstream>
#include <iomanip>
#include <memory>

#include "SystemTrace.h"
#include "SystemLog.h"

#define AOV_LICENSE_PATH "libmtkcam_aov_license.so"

DECLARE_DBG_LOG_VARIABLE(AOV);

MBOOL AOVStreamCore::startStream(UserParam& userParam) {
  LOG_INF("AOVStreamCore start+");

  debug_log_ = NSCam::Utils::Properties::property_get_int32(
    "vendor.aovstream.debug_log", 0);

  AOV_TRACE_BEGIN("AOV start");
  stream_lock_.lock();

  callback_ = userParam.callback;

  int ret = dev_component_.bindEventReady(
    this, &AOVStreamCore::notifyEvent);
  if (ret < 0) {
    stream_lock_.unlock();
    AOV_TRACE_END();

    LOG_ERR("failed to bind event callback");
    return MFALSE;
  }

  std::future<int> sensor_result = thread_pool_.addTask(
    &sensor_component_, &SensorComponent::startComp,
      std::ref(userParam), debug_log_);

  std::future<int> tune_result = thread_pool_.addTask(&tune_component_,
    &TuneComponent::startComp, std::ref(userParam), debug_log_);

  std::future<int> prop_result = thread_pool_.addTask(&prop_component_,
    &PropComponent::startComp, std::ref(userParam), debug_log_);

  ret = aaa_component_.startComp(userParam, debug_log_);
  if ((ret < 0) ||
      (sensor_result.get() < 0) ||
      (prop_result.get() < 0) ||
      (tune_result.get() < 0)) {
    stream_lock_.unlock();
    AOV_TRACE_END();

    LOG_ERR("failed to init AOV stream");
    return MFALSE;
  }

  if (userParam.callback == nullptr) {
    userParam.power_mode = 1;
  }

  LOG_INF("sensor id %d", userParam.sensor_id);
  LOG_INF("sensor scene %d", userParam.sensor_scene);
  LOG_INF("sensor width %d", userParam.sensor_width);
  LOG_INF("sensor height %d", userParam.sensor_height);
  LOG_INF("main width %d", userParam.main_width);
  LOG_INF("main height %d", userParam.main_height);
  LOG_INF("sub width %d", userParam.sub_width);
  LOG_INF("sub height %d", userParam.sub_height);
  LOG_INF("frame mode %d", userParam.frame_mode);
  LOG_INF("power mode %d", userParam.power_mode);
  LOG_INF("debug mode %d", userParam.debug_mode);
  LOG_INF("aaa size %d", userParam.aaa_size);
  LOG_INF("tune size %d", userParam.tuning_size);

  ret = dev_component_.startComp(userParam, debug_log_);
  if (ret < 0) {
    stream_lock_.unlock();
    AOV_TRACE_END();

    LOG_ERR("failed to start aov dev component");
    return MFALSE;
  }

  stream_lock_.unlock();
  AOV_TRACE_END();

  LOG_INF("AOVStreamCore start-");

  return MTRUE;
}

MBOOL AOVStreamCore::notifySensor(const std::vector<int32_t> &sensor,
                                  bool enable) {
  AOV_TRACE_BEGIN("AOV notify");
  stream_lock_.lock();

  int ret = dev_component_.notifySensor(sensor, enable);
  if (ret < 0) {
    stream_lock_.unlock();
    AOV_TRACE_END();

    LOG_ERR("failed to notify sensor(%ld) status(%d)", sensor.size(), enable);
    return MFALSE;
  }

  stream_lock_.unlock();
  AOV_TRACE_END();

  return MTRUE;
}

MBOOL AOVStreamCore::stopStream() {
  LOG_INF("AOVStreamCore stop+");

  AOV_TRACE_BEGIN("AOV stop");
  stream_lock_.lock();

  int ret = dev_component_.stopComp();
  if (ret < 0) {
    LOG_ERR("failed to stop aov component");
  }

  std::future<int> tune_result = thread_pool_.addTask(
    &tune_component_, &TuneComponent::stopComp);

  std::future<int> aaa_result = thread_pool_.addTask(
    &aaa_component_, &AAAComponent::stopComp);

  std::future<int> prop_result = thread_pool_.addTask(
    &prop_component_, &PropComponent::stopComp);

  std::future<int> sensor_result = thread_pool_.addTask(
    &sensor_component_, &SensorComponent::stopComp);

  if ((tune_result.get() < 0) ||
      (aaa_result.get() < 0) ||
      (prop_result.get() < 0) ||
      (sensor_result.get() < 0)) {
    stream_lock_.unlock();
    AOV_TRACE_END();

    LOG_ERR("failed to stop aov stream");
    return MFALSE;
  }

  stream_lock_.unlock();
  AOV_TRACE_END();

  LOG_INF("AOVStreamCore stop-");

  return MTRUE;
}
