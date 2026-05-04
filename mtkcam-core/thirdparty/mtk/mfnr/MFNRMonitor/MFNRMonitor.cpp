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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#define LOG_TAG "MFNRMonitor"
static const char* __CALLERNAME__ = LOG_TAG;

//
#include <MFNRMonitor/MFNRMonitor.h>
//
#include <mtkcam-interfaces/utils/std/ULog.h>
//
#include <stdlib.h>
#include <string>
#include <utility>

//
// using namespace NSCam;
// using namespace plugin;
using NSCam::plugin::MFNRMonitor;

// using namespace mfll;
using mfll::IMfllImageBuffer;
using mfll::MfllErr::MfllErr_Ok;

/******************************************************************************
 *
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_MFNR);
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
//
#define ASSERT(cond, msg)          \
  do {                             \
    if (!(cond)) {                 \
      printf("Failed: %s\n", msg); \
      return;                      \
    }                              \
  } while (0)

#define MY_DBG_COND(level) __builtin_expect(m_dbgLevel >= level, false)
#define MY_LOGD3(...)       \
  do {                      \
    if (MY_DBG_COND(3))     \
      MY_LOGD(__VA_ARGS__); \
  } while (0)

#define __DEBUG  // enable debug

#ifdef __DEBUG
#include <mtkcam-interfaces/utils/std/Trace.h>
#define FUNCTION_TRACE() CAM_ULOGM_FUNCLIFE()
#define FUNCTION_TRACE_NAME(name) CAM_ULOGM_TAGLIFE(name)
#define FUNCTION_TRACE_BEGIN(name) CAM_ULOGM_TAG_BEGIN(name)
#define FUNCTION_TRACE_END() CAM_ULOGM_TAG_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie) \
  CAM_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie) CAM_TRACE_ASYNC_END(name, cookie)
#else
#define FUNCTION_TRACE()
#define FUNCTION_TRACE_NAME(name)
#define FUNCTION_TRACE_BEGIN(name)
#define FUNCTION_TRACE_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie)
#endif

#ifdef __DEBUG
#define FUNCTION_SCOPE                                                       \
  auto __scope_logger__ = [](char const* f) -> std::shared_ptr<const char> { \
    CAM_ULOGMD("(%d)[%s] + ", ::gettid(), f);                                \
    return std::shared_ptr<const char>(                                      \
        f, [](char const* p) { CAM_ULOGMD("(%d)[%s] -", ::gettid(), p); });  \
  }(__FUNCTION__)
#else
#define FUNCTION_SCOPE
#endif

/******************************************************************************
 *
 ******************************************************************************/
MFNRMonitor::MFNRMonitor()
    : mMonitorTimeStep(0),
      mMonitorEnable(false),
      mMibMonitorReport(false) {
  FUNCTION_SCOPE;

  m_dbgLevel = mfll::MfllProperty::getDebugLevel();
}

MFNRMonitor::~MFNRMonitor() {
  FUNCTION_SCOPE;

  this->stop(true);
}

bool MFNRMonitor::start() {
  FUNCTION_SCOPE;
  FUNCTION_TRACE();

  std::lock_guard<std::mutex> __l(m_futureExeMx);

  bool bStart = false;  // flag represents if it's need to start a job

  // std::shared_future::valid
  if (m_futureExe.valid()) {
    switch (m_futureExe.wait_for(std::chrono::seconds(0))) {
      case std::future_status::deferred:  // Job hasn't been executed yet.
      case std::future_status::ready:     // Job has finished.
        bStart = true;                    // It's ok to start a new job.
        break;
      case std::future_status::timeout:  // Job is still in executing, return
                                         // false.
        return false;
      default: {};
    }
  } else {
    bStart = true;
  }

  if (bStart) {
    mMonitorEnable = true;

    // start a new job
    auto fu = std::async(std::launch::async, [this]() mutable { this->run(); });

    m_futureExe = std::shared_future<void>(std::move(fu));

    return true;
  }
  return false;
}

void MFNRMonitor::stop(bool wait) {
  FUNCTION_SCOPE;
  FUNCTION_TRACE();

  {
    std::lock_guard<std::mutex> __l(m_futureExeMx);
    mMonitorEnable = false;
  }

  if (wait)
    waitExecution();  // has m_futureExeMx
}

MFNRMonitor::ExecutionStatus MFNRMonitor::getExecutionStatus() const {
  FUNCTION_SCOPE;
  FUNCTION_TRACE();

  std::lock_guard<std::mutex> __l(m_futureExeMx);
  if (MFLL_LIKELY(m_futureExe.valid())) {
    switch (m_futureExe.wait_for(std::chrono::seconds(0))) {
      case std::future_status::deferred:
        return ES_NOT_STARTED_YET;
      case std::future_status::timeout:
        return ES_RUNNING;
      case std::future_status::ready:
        return ES_READY;
    }
  }
  return ES_NOT_STARTED_YET;
}

bool MFNRMonitor::waitExecution() {
  FUNCTION_SCOPE;
  FUNCTION_TRACE();

  std::shared_future<void> t1;
  {
    std::lock_guard<std::mutex> __l(m_futureExeMx);
    t1 = m_futureExe;
  }

  if (t1.valid()) {
    t1.wait();
    return true;
  }

  return false;
}

void MFNRMonitor::run() {
  FUNCTION_SCOPE;
  FUNCTION_TRACE();

  // prepare member variable for sub task
  std::shared_ptr<IMfllImageBuffer> mib =
      IMfllImageBuffer::createInstance("MFNRP-Monitor");

  const int loopStepMs = 100;
  int step = mMonitorTimeStep;
  int counterMs = step;
  int sleepMs = step;

  if (step > 0) {
    while (mMonitorEnable) {
      // do tasks
      {
        if (mMibMonitorReport)
          doMIBMonitor(mib);
        // TODO(MTK): do next tasks if exist...
      }

      // don't blocking too long when stop() is called with waiting
      counterMs = step;
      while (counterMs > 0) {
        // sleep well...
        {
          if (counterMs > loopStepMs)
            sleepMs = loopStepMs;
          else
            sleepMs = counterMs;

          std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));

          counterMs -= sleepMs;
        }
      }
    }
  } else {
    MY_LOGD("monitor is disabled due to time(%d) <= 0", step);
  }

  // release member variable for sub task
  mib = nullptr;
}

bool MFNRMonitor::doMIBMonitor(const std::shared_ptr<IMfllImageBuffer>& mib) {
  if (MFLL_UNLIKELY(mib == nullptr))
    return false;

  // inner means the memory is created by MIB
  // outer means the memory is allocated by others
  MY_LOGD("MIB usage: inner %.2f M, outer %.2f M",
          mib->getInnerUsage(mfll::Unit_K) / 1024.0,
          mib->getOuterUsage(mfll::Unit_K) / 1024.0);

  return true;
}
