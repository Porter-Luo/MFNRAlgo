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

#define LOG_TAG "imgstream-EpollMonitor"

#include "hw/imgstream/src/utils/sys/EpollMonitor.h"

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

#include "imgstream-internal/custom/imgstream-custom.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"
#include "SystemCall.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
std::string
ClassName::
toString_config() const {
  std::ostringstream oss;
  oss << '{'
      << " " << mName
      << " .mEpollFd=" << mEpollFd
      << " .mEventFd=" << mEventFd
      << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
std::string
ClassName::
toString_runtime() const {
  std::ostringstream oss;
  oss << '{'
      << " #attach=" << mFdObserverCount_attach.load(std::memory_order_relaxed)
      << " #detach=" << mFdObserverCount_detach.load(std::memory_order_relaxed)
      << " .mActive=" << mActive.load(std::memory_order_relaxed);

  {
    auto map = [this]() {  // clone
      std::lock_guard<std::mutex> _l(mFdObserverMapLock);
      return mFdObserverMap;
    }();
    oss << " .mFdObserverMap=" << toString_FdObserverMap(map);
  }
  oss << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
ClassName::
dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine("%s: logv:%d %s",
      mName.c_str(), mLogV, toString_config().c_str());
  printer->printFormatLine("    %s", toString_runtime().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
static bool isLogV() {
  bool isManualEnabled =
    NSCam::Utils::Properties::property_get_bool(
        "persist.vendor.camera.imgstream.EpollMonitor.logv", 0);
  return isManualEnabled;  // manual
}

std::shared_ptr<IEpollMonitor>
IEpollMonitor::make(const char* name) {
  return std::make_shared<ClassName>(name);
}

ClassName::
ClassName(const char* name) :
    mName(std::string("P2DrvEP-") + (name ? name : "?")),
    mTraceTag_FdObserver(mName + "-FdObserver"),
    mTraceTag_FdObserverCount(mName + "-#FdObserverCount"),
    mTraceTag_attachObserver(mName + "::attachObserver"),
    mTraceTag_modifyObserver(mName + "::modifyObserver"),
    mTraceTag_detachObserver(mName + "::detachObserver"),
    mLogV(isLogV()) {
  IMGS_TRACE_CALL(I_INIT);

  // epoll fd
  mEpollFd = System::EPollCreate(1024, reinterpret_cast<uint64_t>(&mEpollFd));
  MY_LOGF_IF(mEpollFd < 0, "Failed on create epoll fd:%d", mEpollFd);

  // event fd
  {
    mEventFd = System::EventFD(0, EFD_CLOEXEC | EFD_NONBLOCK,
                    reinterpret_cast<uint64_t>(&mEventFd));
    MY_LOGF_IF(mEventFd < 0, "Failed on create event fd:%d", mEventFd);

    struct epoll_event event;
    event.events = EPOLLIN;
    event.data.ptr = static_cast<IEventObserverT*>(this);
    int ret = System::EPollCtlAdd(mEpollFd, mEventFd, &event);
    MY_LOGF_IF(ret < 0, "EPOLL_CTL_ADD event fd:%d - red:%d", mEventFd, ret);
  }

  ::memset(mEpollEvents.data(), 0, mEpollEvents.size());

  MY_LOGI("this(%p %p) %s %s",
      this, static_cast<IEventObserver*>(this),
      toString_config().c_str(), toString_runtime().c_str());
}

ClassName::
~ClassName() {
  IMGS_TRACE_CALL(I_INIT);
  MY_LOGI("%s %s", toString_config().c_str(), toString_runtime().c_str());

  if (mEventFd != -1) {
    if (mEpollFd != -1) {
      System::EPollCtlDel(mEpollFd, mEventFd, nullptr);
    }
    System::Close(mEventFd, reinterpret_cast<uint64_t>(&mEventFd));
    mEventFd = -1;
  }

  if (mEpollFd != -1) {
    System::Close(mEpollFd, reinterpret_cast<uint64_t>(&mEpollFd));
    mEpollFd = -1;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ClassName::
attach(IEventObserverT* observer, int eventType) {
  IMGS_TRACE_NAME(V_ENQ, mTraceTag_attachObserver.c_str());
  {
    {
      IMGS_TRACE_NAME(V_ENQ, "fetch_add");
      mFdObserverCount_attach.fetch_add(1, std::memory_order_relaxed);
    }
    IMGS_TRACE_INT(P2DrvEP_FdObserverCount,
        mTraceTag_FdObserverCount.c_str(),
        determineFdObserverCount());
  }
  int fd = observer->getEventFD();
  MY_LOGI_IF(mLogV, "(%d, %p)", fd, observer);

  bool fatal = [&, this]() {
    IMGS_TRACE_NAME(V_ENQ, "fetch observer");
    std::lock_guard<std::mutex> _l(mFdObserverMapLock);
    auto& rObserver = mFdObserverMap[fd];
    if (cc_unlikely(rObserver != nullptr)) {
      return true;          // fatal (already-existing)
    }
    rObserver = observer;   // insert to map.
    {
      struct epoll_event event;
      event.events = eventType;
      event.data.ptr = observer;
      int err = System::EPollCtlAdd(mEpollFd, fd, &event);
      return (err < 0);
    }
    return false;
  }();
  if (cc_unlikely(fatal)) {
    auto logPrinter = LogPrinterE(__FUNCTION__);
    logPrinter.printFormatLine("(%d, %p) has existed", fd, observer);
    dumpState(&logPrinter);
    MY_LOGF("FATAL");
  }

  IMGS_TRACE_ASYNC_BEGIN(P2DrvEP_FdObserver, fd, mTraceTag_FdObserver.c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
ClassName::
modify(IEventObserverT* observer, int eventType) {
  IMGS_TRACE_NAME(V_ENQ, mTraceTag_modifyObserver.c_str());

  int fd = observer->getEventFD();
  MY_LOGI_IF(mLogV, "(%d, %p)", fd, observer);

  struct epoll_event event;
  event.events = eventType;
  event.data.ptr = observer;
  int err = System::EPollCtlMod(mEpollFd, fd, &event);
  if (cc_unlikely(err < 0)) {
    auto logPrinter = LogPrinterE(__FUNCTION__);
    dumpState(&logPrinter);
    MY_LOGF("FATAL");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
ClassName::
detach(IEventObserverT* observer) {
  IMGS_TRACE_NAME(V_CB, mTraceTag_detachObserver.c_str());
  int fd = observer->getEventFD();
  MY_LOGI_IF(mLogV, "(%d, %p)", fd, observer);

  bool fatal = [&, this]() {
    IMGS_TRACE_NAME(V_CB, "fetch observer");
    std::lock_guard<std::mutex> _l(mFdObserverMapLock);
    auto& rObserver = mFdObserverMap[fd];
    if (cc_unlikely(rObserver == nullptr)) {
      return true;          // fatal (not found)
    }
    // just reset it instead of freeing memory for better performance.
    rObserver = nullptr;
    {
      int err = System::EPollCtlDel(mEpollFd, fd, nullptr);
      MY_LOGE_IF(err < 0, "EPOLL_CTL_DEL fd=%d err=%d(%s)",
                fd, err, strerror(-err));
    }
    return false;
  }();
  if (cc_unlikely(fatal)) {
    auto logPrinter = LogPrinterE(__FUNCTION__);
    logPrinter.printFormatLine("(%d, %p) not found", fd, observer);
    dumpState(&logPrinter);
    MY_LOGF("FATAL");
  }
  {
    mFdObserverCount_detach.fetch_add(1, std::memory_order_relaxed);
    IMGS_TRACE_INT(P2DrvEP_FdObserverCount,
        mTraceTag_FdObserverCount.c_str(),
        determineFdObserverCount());
  }
  IMGS_TRACE_ASYNC_END(P2DrvEP_FdObserver, fd, mTraceTag_FdObserver.c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
ClassName::
requestExit() {
  IMGS_TRACE_FMT_NAME(I_INIT, "%s::requestExit", mName.c_str());
  MY_LOGI("+ %s %s", toString_config().c_str(), toString_runtime().c_str());
  {
    mActive.store(false);
  }
  sendInterruptEvent();
  MY_LOGI("- %s %s", toString_config().c_str(), toString_runtime().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
int
ClassName::
readyToRun(const ReadyToRun& args) {
  if (INT32_MIN == args.threadPolicy && INT32_MIN == args.threadPriority) {
    // Users do not specify policy and priority, so we decide them by ourselves.
    auto threadpolicy = NSCam::Utils::Properties::property_get_int32(
        "persist.vendor.camera.imgstream.EpollMonitor.threadpolicy",
        SCHED_RR);
    auto threadpriority = NSCam::Utils::Properties::property_get_int32(
        "persist.vendor.camera.imgstream.EpollMonitor.threadpriority",
        1);
    NSCam::Utils::setThreadPriority(threadpolicy, threadpriority);
  }

  auto pThreadName = !args.threadName.empty() ? &args.threadName : &mName;

  // do one-time customization initializations.
  customizeThreadReadyToRun((*pThreadName).c_str(), (*pThreadName).size());
  mtkcam_perfctrl_set_affinity();

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
ClassName::
threadLoop() {
  IMGS_TRACE_CALL(I_INIT);
  MY_LOGI("+ %s %s", toString_config().c_str(), toString_runtime().c_str());

  while (mActive.load(std::memory_order_relaxed)) {
    int res = tryEpoll(mEpollTimeout);
    if (cc_unlikely(res == kTimeout)) {
      // Epoll timed out for some fd(s).
      {
        MY_LOGD("%s: epoll timed out (>= %d ms) %s %s",
                mName.c_str(), mEpollTimeout,
                toString_config().c_str(), toString_runtime().c_str());
      }
    }
  }

  MY_LOGI("- %s %s", toString_config().c_str(), toString_runtime().c_str());
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
uint32_t
ClassName::
determineFdObserverCount() const {
  return (mFdObserverCount_attach.load(std::memory_order_relaxed)
        - mFdObserverCount_detach.load(std::memory_order_relaxed));
}

/******************************************************************************
 *
 ******************************************************************************/
int
ClassName::
tryEpoll(int timeoutInMs) {
  IMGS_TRACE_CALL(D_CB);
  {
    int ret = System::EPollWait(
                          mEpollFd,
                          mEpollEvents.data(),
                          mEpollEvents.size(),
                          timeoutInMs);

    // On success, it returns the number of file descriptors ready.
    if (cc_likely(ret > 0)) {
      handleEvents(mEpollEvents.data(), ret);
      return kSuccess;
    }

    // zero if no file descriptor became ready
    // during the requested timeout milliseconds
    if (cc_unlikely(ret == 0)) {
      return kTimeout;
    }

    // The call was interrupted by a signal handler
    if (cc_unlikely(ret == -EINTR)) {
      return kInterrupt;
    }

    MY_LOGF("err=%d(%s)", ret, strerror(-ret));
  }
  return kUnknown;
}

/******************************************************************************
 *
 ******************************************************************************/
void
ClassName::
sendInterruptEvent() {
  IMGS_TRACE_CALL(I_INIT);

  uint64_t temp = '@';  // Just add a nonzero integer to counter.
  ssize_t ret = System::Write(mEventFd, &temp, sizeof(temp));
  MY_LOGE_IF(ret != sizeof(temp),
            "write(%d) returns %zd != %zu", mEventFd, ret, sizeof(temp));
}

bool
ClassName::
isInterruptEvent(uint32_t events) const {
  IMGS_TRACE_CALL(I_INIT);

  if (cc_unlikely(!(events & EPOLLIN))) {
    return false;
  }

  uint64_t temp = 0;
  ssize_t ret = System::Read(mEventFd, &temp, sizeof(temp));
  if (cc_unlikely(ret != sizeof(temp))) {
    // temp from counter should be @ but we don't care
    MY_LOGW("%s: read(%d) returns %zd != %zu",
            mName.c_str(), mEventFd, ret, sizeof(temp));
    return false;
  }

  MY_LOGI("%s: %#" PRIx64, mName.c_str(), temp);
  return true;
}

void
ClassName::
onEvent(const OnEvent& e) {
  // fd must be mEventFd
  isInterruptEvent(e.events);
}

/******************************************************************************
 *
 ******************************************************************************/
void
ClassName::
handleEvents(struct epoll_event events[], size_t eventNum) {
  IMGS_TRACE_CALL(I_CB);

  for (size_t i = 0; i < eventNum; i++) {
    auto const& event = events[i];
    auto observer = reinterpret_cast<IEventObserverT*>(event.data.ptr);
    MY_LOGF_IF(!observer, "Bad observer");
    uint32_t events_got = event.events;

    MY_LOGI_IF(mLogV, "+ fd=%d events=%#x observer=%p %s %s",
              observer->getEventFD(), events_got, observer,
              toString_config().c_str(), toString_runtime().c_str());
    {
      IMGS_TRACE_FMT_NAME(D_CB, "NOTIFY_READY fd:%d", observer->getEventFD());
      observer->onEvent(
          IEventObserver::OnEvent{
            .monitor = this,
            .events  = events_got,
          });
    }
    MY_LOGI_IF(mLogV, "- fd=%d events=%#x", observer->getEventFD(), events_got);
  }
}

};  // namespace NSImgStream
};  // namespace NSCam
