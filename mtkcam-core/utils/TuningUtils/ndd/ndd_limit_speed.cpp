/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "NDDLimitSpeed"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <ndd/inc/ndd_limit_speed.h>

#include <memory>

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

#define NDD_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define NDD_DEBUG(fmt, arg...) \
  if (debuging)                \
  NDD_LOGD(fmt, ##arg)

#define PROPERTY_VALUE_MAX 256
#define NDD_LIMIT_TOTAL_SIZE (800 * 1024 * 1024)

using std::lock_guard;
using std::chrono::microseconds;
using std::chrono::system_clock;

namespace NSCam {
namespace TuningUtils {

NddLimitSpeed::NddLimitSpeed() {}

NddLimitSpeed* NddLimitSpeed::getInstance() {
  static NddLimitSpeed instance;

  return &instance;
}

INddLimitSpeed* INddLimitSpeed::getInstance() {
  return NddLimitSpeed::getInstance();
}

void NddLimitSpeed::update_write_size(size_t size) {
  microseconds current;
  int64_t diff_time;

  {
    lock_guard<mutex> lock(m_lock);
    current =
        duration_cast<microseconds>(system_clock::now().time_since_epoch());
    diff_time = current.count() - m_record_time.count();
    if (diff_time > 1000000) {
      m_record_time = current;
      m_total_size = 0;
      NDD_LOGD("reset");
    }

    m_total_size += size;
  }

  if (m_total_size > NDD_LIMIT_TOTAL_SIZE) {
    NDD_LOGD("total(%zu), diff(%" PRId64 ")", m_total_size, diff_time);
    CAM_TRACE_FMT_BEGIN("sleep_%" PRId64, diff_time);
    usleep(1000000 - diff_time);
    CAM_TRACE_FMT_END();
  }

  return;
}

int64_t NddLimitSpeed::query_sleep_time() {
  lock_guard<mutex> lock(m_lock);
  microseconds current =
      duration_cast<microseconds>(system_clock::now().time_since_epoch());
  int64_t diff_time = current.count() - m_record_time.count();

  if (diff_time > 1000000) {
    return 0;
  } else if (m_total_size > NDD_LIMIT_TOTAL_SIZE) {
    NDD_LOGD("total(%zu), diff(%" PRId64 ")", m_total_size, diff_time);
    return 1000000 - diff_time;
  }

  return 0;
}

void NddLimitSpeed::init() {
  lock_guard<mutex> lock(m_lock);
  m_record_time =
      duration_cast<microseconds>(system_clock::now().time_since_epoch());
  return;
}

void NddLimitSpeed::uninit() {
  return;
}

class NddLimitSpeedInitializerImp {
 public:
  NddLimitSpeedInitializerImp();
  ~NddLimitSpeedInitializerImp();
};

NddLimitSpeedInitializerImp::NddLimitSpeedInitializerImp() {
  reinterpret_cast<NddLimitSpeed*>(
      NSCam::TuningUtils::INddLimitSpeed::getInstance())
      ->init();
}

NddLimitSpeedInitializerImp::~NddLimitSpeedInitializerImp() {
  reinterpret_cast<NddLimitSpeed*>(
      NSCam::TuningUtils::INddLimitSpeed::getInstance())
      ->uninit();
}

NddLimitSpeedInitializer::NddLimitSpeedInitializer() {
  ndd_limitspeed_initializer = std::make_unique<NddLimitSpeedInitializerImp>();
}

NddLimitSpeedInitializer::~NddLimitSpeedInitializer() = default;

}  // namespace TuningUtils
}  // namespace NSCam
