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

#define LOG_TAG "imgstream-BufferMonitor"

#include "hw/imgstream/src/utils/v4l2/V4L2BufferMonitor.h"

#include <sys/prctl.h>

#include <algorithm>
#include <ios>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/common.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h"

#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Trace.h"

#include "imgstream-internal/custom/imgstream-custom.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
const char V4L2BufferMonitor::kThreadName[] =
                "P2Drv-BufferMon";  // up to 16 characters in linux
const char V4L2BufferMonitor::kTRACETAG_BufferCountInQue[] =
                "V4L2BufferMonitor-#BufInQ";

/******************************************************************************
 *
 ******************************************************************************/
std::string
V4L2BufferMonitor::
toString_runtime() const {
  std::ostringstream oss;
  oss << '{'
      << " #DQBUF="
      << mBufferCount_DQBUF.load(std::memory_order_relaxed)
      << " #ReqDone="
      << mBufferCount_RequestDone.load(std::memory_order_relaxed)
      << " #QBUF="
      << mBufferCount_QBUF.load(std::memory_order_relaxed)
      << " #mRequestDoneObservers=" << mRequestDoneObservers.size()
      << " .mActive=" << mActive.load(std::memory_order_relaxed)
      << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
std::string
V4L2BufferMonitor::
toString_config() const {
  auto map = [this]() {  // clone
    std::lock_guard<std::mutex> _l(mPortObserverMapLock);
    return mPortObserverMap;
  }();

  std::ostringstream oss;
  oss << "mPortObserverMap[" << map.size() << "]={"
      << std::hex << std::showbase;
  for (auto const& v : map) {
    oss << " (" << v.first
//        << ", " << v.second
        << ')';
  }
  oss << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
std::string
V4L2BufferMonitor::
toString_debugtrace() const {
  if (mTraceBuf == 0)
    return std::string();

  auto map = [this]() {  // clone
    std::lock_guard<std::mutex> _l(mTraceBufferMapLock);
    return mTraceBufferMap;
  }();

  std::ostringstream oss;
  oss << "mTraceBufferMap={";
  for (auto const& x : map) {
    auto requestFd = x.first;
    for (auto bufferIndex : x.second) {
      oss << ' ' << requestFd << '-' << bufferIndex;
    }
  }
  oss << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2BufferMonitor::
dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine(
      "V4L2BufferMonitor:%s mode:%d tracebuf:%d logv:%d %s",
      mName.c_str(), kConfigMode, mTraceBuf, mLogV, toString_runtime().c_str());
  printer->printFormatLine("    %s", toString_config().c_str());
  printer->printFormatLine("    %s", toString_debugtrace().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
static bool isTraceBuf() {
  bool isManualEnabled =
    NSCam::Utils::Properties::property_get_bool(
        "persist.vendor.camera.imgstream.V4L2BufferMonitor.tracebuf", 0);
  return (!isMipsInstrumentationEnabled() && 'd' == buildtype())
      || isManualEnabled;  // manual
}

static bool isLogV() {
  bool isManualEnabled =
    NSCam::Utils::Properties::property_get_bool(
        "persist.vendor.camera.imgstream.V4L2BufferMonitor.logv", 0);
  return isManualEnabled;  // manual
}

std::shared_ptr<IV4L2BufferMonitor>
IV4L2BufferMonitor::make(const char* name) {
  return std::make_shared<V4L2BufferMonitor>(name);
}

V4L2BufferMonitor::
V4L2BufferMonitor(const char* name) :
    mName((std::stringstream() << name << '-' << this).str()),
    kConfigMode(imgs_property_get_int32(
        "persist.vendor.camera.imgstream.V4L2BufferMonitor.configmode", 0)),
    mTraceBuf(isTraceBuf()),
    mLogV(isLogV()) {
  MY_LOGI("%s ctor - tracebuf:%d logv:%d", mName.c_str(), mTraceBuf, mLogV);
  {
    // MIPS optimization
    mRequestDoneObservers.reserve(kRequestDoneObserversReservedSize);
  }
}

V4L2BufferMonitor::
~V4L2BufferMonitor() {
  MY_LOGI("%s dtor - %s %s",
          mName.c_str(),
          toString_runtime().c_str(),
          toString_debugtrace().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2BufferMonitor::
attachObserver(
    std::shared_ptr<ObserverT> const& observer,
    int subject) {
  IMGS_TRACE_NAME(V_INIT, "V4L2BufferMonitor::attachObserver");
  MY_LOGI_IF(mLogV, "(%#x, %p)", subject, observer.get());

  bool fatal = [&, this]() {
    std::lock_guard<std::mutex> _l(mPortObserverMapLock);
    auto ret = mPortObserverMap.try_emplace(subject, observer);
    if (cc_unlikely(!ret.second)) {   // inserted?
      return true;                    // fatal
    }
    return false;
  }();
  if (cc_unlikely(fatal)) {
    MY_LOGE("(%#x, %p) has existed", subject, observer.get());
    MY_LOGE("%s", toString_config().c_str());
    MY_LOGF("FATAL");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2BufferMonitor::
detachObserver(
    std::shared_ptr<ObserverT> const& observer,
    int subject) {
  IMGS_TRACE_NAME(V_INIT, "V4L2BufferMonitor::detachObserver");
  MY_LOGI_IF(mLogV, "(%#x, %p)", subject, observer.get());

  bool fatal = [&, this]() {
    std::lock_guard<std::mutex> _l(mPortObserverMapLock);
    auto eraseNum = mPortObserverMap.erase(subject);
    if (cc_unlikely(eraseNum == 0)) {
      return true;  // fatal
    }
    return false;
  }();
  if (cc_unlikely(fatal)) {
    MY_LOGE("(%#x, %p) hasn't existed", subject, observer.get());
    MY_LOGE("%s", toString_config().c_str());
    MY_LOGF("FATAL");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2BufferMonitor::
notifyRequestDone(
    int requestFd,
    int portIndex[],
    size_t portIndexNum) {
  IMGS_TRACE_FMT_NAME(D_CB,
      "V4L2BufferMonitor::notifyRequestDone|requestFd:%d",
      requestFd);
  MY_LOGI_IF(mLogV, "requestFd:%d portIndexNum:%zu - %s",
            requestFd, portIndexNum, toString_runtime().c_str());
  MY_LOGF_IF(portIndexNum == 0, "requestFd:%d without buffer passed - %s %s",
            requestFd,
            toString_runtime().c_str(),
            toString_debugtrace().c_str());

  if (cc_likely(isDirectMode(portIndexNum))) {
    auto it = mPortObserverMap.find(portIndex[0]);
    MY_LOGF_IF(it == mPortObserverMap.end(),
              "port index:%#x doesn't existed", portIndex[0]);
    auto observer = it->second.lock();
    MY_LOGF_IF(observer == nullptr, "Bad observer");
    observer->onNotify(IV4L2BufferObserver::NOTIFY_REQUEST_DONE);
    return;
  }

  // multiple devices or single device
  bool fatal = [&, this]() {
    std::lock_guard<std::mutex> _l(mPortObserverMapLock);
    for (size_t i = 0; i < portIndexNum; i++) {
      auto port = portIndex[i];
      auto it = mPortObserverMap.find(port);
      if (cc_unlikely(it == mPortObserverMap.end())) {
        MY_LOGE("port index:%#x doesn't existed", port);
        return true;  // fatal
      }
      auto& observer = it->second;
      mRequestDoneObservers.push_back(observer);
    }
    return false;
  }();
  if (cc_unlikely(fatal)) {
    MY_LOGE("%s", toString_config().c_str());
    MY_LOGF("FATAL");
  }

  {
    std::lock_guard<std::mutex> _l(mBufferCountLock);
    mBufferCount_RequestDone.fetch_add(portIndexNum, std::memory_order_relaxed);
  }
  mBufferCountCond.notify_one();
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2BufferMonitor::
attachRequestBuffer(
    int requestFd,
    uint32_t bufferIndex) {
  IMGS_TRACE_CALL(V_ENQ);
  if (cc_unlikely(mTraceBuf)) {
    MY_LOGI_IF(mLogV, "requestFd:%d bufferIndex:%u %s",
              requestFd, bufferIndex, toString_runtime().c_str());
    bool fatal = [&, this]() {
      std::lock_guard<std::mutex> _l(mTraceBufferMapLock);
      auto ret = mTraceBufferMap[requestFd].emplace(bufferIndex);
      if (cc_unlikely(!ret.second)) {   // inserted?
        return true;                    // fatal
      }
      return false;
    }();
    if (cc_unlikely(fatal)) {
      MY_LOGE("requestFd:%d bufferIndex:%u existed", requestFd, bufferIndex);
      auto logPrinter = LogPrinterE("[attachRequestBuffer] ");
      dumpState(&logPrinter);
      MY_LOGF("FATAL");
    }
  }
  IMGS_TRACE_FMT_ASYNC_BEGIN(V4L2BufferMonitor_BufIndex, bufferIndex,
      "%s-%d", mName.c_str(), bufferIndex);
  {
    mBufferCount_QBUF.fetch_add(1, std::memory_order_relaxed);
    IMGS_TRACE_INT(V4L2BufferMonitor_BufInQ,
        kTRACETAG_BufferCountInQue, determineInqueBufferCount());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2BufferMonitor::
detachRequestBuffer(
    int requestFd,
    uint32_t bufferIndex) {
  IMGS_TRACE_CALL(V_CB);
  if (cc_unlikely(mTraceBuf)) {
    MY_LOGI_IF(mLogV, "requestFd:%d bufferIndex:%u %s",
              requestFd, bufferIndex, toString_runtime().c_str());
    bool fatal = [&, this]() {
      std::lock_guard<std::mutex> _l(mTraceBufferMapLock);
      auto& map = mTraceBufferMap[requestFd];
      auto it = map.find(bufferIndex);
      if (cc_unlikely(it == map.end())) {
        return true;  // fatal
      }
      map.erase(it);
      return false;
    }();
    if (cc_unlikely(fatal)) {
      MY_LOGE("requestFd:%d bufferIndex:%u not found", requestFd, bufferIndex);
      auto logPrinter = LogPrinterE("[detachRequestBuffer] ");
      dumpState(&logPrinter);
      MY_LOGF("FATAL");
    }
  }
  IMGS_TRACE_FMT_ASYNC_END(V4L2BufferMonitor_BufIndex, bufferIndex,
      "%s-%d", mName.c_str(), bufferIndex);
  {
//    std::lock_guard<std::mutex> _l(mBufferCountLock);  // drop performance?
    mBufferCount_DQBUF.fetch_add(1, std::memory_order_relaxed);
    IMGS_TRACE_INT(V4L2BufferMonitor_BufInQ,
        kTRACETAG_BufferCountInQue, determineInqueBufferCount());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
V4L2BufferMonitor::
determineInqueBufferCount() const {
  return (mBufferCount_QBUF.load(std::memory_order_relaxed)
        - mBufferCount_DQBUF.load(std::memory_order_relaxed));
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
V4L2BufferMonitor::
determineNeedToDQBUFCount() const {
  return (mBufferCount_RequestDone.load(std::memory_order_relaxed)
        - mBufferCount_DQBUF.load(std::memory_order_relaxed));
}

/******************************************************************************
 *
 ******************************************************************************/
bool
V4L2BufferMonitor::
needToDQBUF() const {
  // return (mBufferCount_RequestDone > mBufferCount_DQBUF);
  return 0 < determineNeedToDQBUFCount();
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2BufferMonitor::
notifyComplete() {
  IMGS_TRACE_NAME(D_CB, "V4L2BufferMonitor::notifyComplete");
  while (needToDQBUF() && mActive.load(std::memory_order_relaxed)) {
    std::vector<PortObserverT>  vecObservers;
    PortObserverT               aryObservers[kRequestDoneObserversReservedSize];
    PortObserverT*              pObserversArray;
    size_t                      observersNum;
    {
      std::lock_guard<std::mutex> _l(mPortObserverMapLock);
      observersNum = mRequestDoneObservers.size();
      if (kRequestDoneObserversReservedSize >= observersNum) {
        pObserversArray = aryObservers;
        std::copy_n(mRequestDoneObservers.begin(),
                    observersNum, pObserversArray);
      } else {
        vecObservers.resize(observersNum);
        pObserversArray = vecObservers.data();
        std::copy_n(mRequestDoneObservers.begin(),
                    observersNum, pObserversArray);
      }
      mRequestDoneObservers.resize(0);
    }
    if (cc_unlikely(observersNum == 0)) {
      MY_LOGW("No Observer but needToDQBUF() - %s",
              toString_runtime().c_str());
      break;
    }

    size_t beforeDQBUF = mBufferCount_DQBUF.load(std::memory_order_relaxed);
    for (size_t i = 0; i < observersNum; i++) {
      auto& o = pObserversArray[i];
      auto observer = o.lock();
      if (cc_unlikely(observer == nullptr)) {
        MY_LOGW("nullptr from weak_ptr::lock() for observer");
        continue;
      }

      MY_LOGI_IF(mLogV, "+ #%zu %s", observersNum, toString_runtime().c_str());
      observer->onNotify(IV4L2BufferObserver::NOTIFY_REQUEST_DONE);
      MY_LOGI_IF(mLogV, "- #%zu %s", observersNum, toString_runtime().c_str());
    }
    size_t afterDQBUF = mBufferCount_DQBUF.load(std::memory_order_relaxed);
    MY_LOGE_IF(afterDQBUF < beforeDQBUF + observersNum,
              "After DQBUF, we expect %zu >= %zu + %zu, %s",
              afterDQBUF, beforeDQBUF, observersNum,
              toString_runtime().c_str());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
int
V4L2BufferMonitor::
readyToRun(const std::string& threadName) {
  {
    auto threadpolicy = NSCam::Utils::Properties::property_get_int32(
        "persist.vendor.camera.imgstream.V4L2BufferMonitor.threadpolicy",
        SCHED_OTHER);
    auto threadpriority = NSCam::Utils::Properties::property_get_int32(
        "persist.vendor.camera.imgstream.V4L2BufferMonitor.threadpriority",
        -20);
    NSCam::Utils::setThreadPriority(threadpolicy, threadpriority);
  }

  auto [threadNameCstr, threadNameSize] = [&]() {
    return !threadName.empty()
              ? std::pair{threadName.c_str(), threadName.size()}
              : std::pair{kThreadName, strlen(kThreadName)};
  }();

  // do one-time customization initializations.
  customizeThreadReadyToRun(threadNameCstr, threadNameSize);
  mtkcam_perfctrl_set_affinity();

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
V4L2BufferMonitor::
threadLoop() {
  static const int kTimeoutMs = 500;
  IMGS_TRACE_CALL(I_INIT);
  MY_LOGI("%s: + %s", mName.c_str(), toString_runtime().c_str());
  while (cc_likely(mActive.load(std::memory_order_relaxed))) {
    int retryCount __unused = 0;
    while (1) {
      IMGS_TRACE_NAME(V_CB, "wait_for needToDQBUF");
#if 0
      {
        std::unique_lock<std::mutex> _l(mBufferCountLock);
        bool ret = mBufferCountCond.wait_for(
            _l, std::chrono::milliseconds(kTimeoutMs),
            [&]() { return needToDQBUF()
                        || mActive.load(std::memory_order_relaxed) == false;
            });
        if (cc_likely(ret))
          break;
      }
      retryCount++;
      MY_LOGI("%s: No event for %d ms %s %s",
              mName.c_str(), (retryCount*kTimeoutMs),
              toString_runtime().c_str(), toString_debugtrace().c_str());
#else
      {
        std::unique_lock<std::mutex> _l(mBufferCountLock);
        mBufferCountCond.wait(
            _l,
            [&]() { return needToDQBUF()
                        || mActive.load(std::memory_order_relaxed) == false;
            });
        break;
      }
#endif
    }

    notifyComplete();
  }
  MY_LOGI("%s: - %s", mName.c_str(), toString_runtime().c_str());
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
void
V4L2BufferMonitor::
requestExit() {
  IMGS_TRACE_NAME(I_INIT, "V4L2BufferMonitor::requestExit");
  MY_LOGI("%s: + %s", mName.c_str(), toString_runtime().c_str());
  {
    std::lock_guard<std::mutex> _l(mBufferCountLock);
    mActive.store(false, std::memory_order_relaxed);
  }
  mBufferCountCond.notify_one();
  MY_LOGI("%s: - %s", mName.c_str(), toString_runtime().c_str());
}

};  // namespace NSImgStream
};  // namespace NSCam
