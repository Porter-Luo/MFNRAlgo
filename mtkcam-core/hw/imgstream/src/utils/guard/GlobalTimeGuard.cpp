/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "imgstream-TimeGuard"

#include "hw/imgstream/src/utils/guard/GlobalTimeGuard.h"

#include <chrono>
#include <functional>
#include <future>
#include <iterator>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Dumpstate.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Timespec.h"

#include "TimeGuardGlobals.h"


/******************************************************************************
 *
 ******************************************************************************/
__attribute__((noinline)) extern "C" void
TIMEBOMB_TIMEOUT_ABORT(
    int64_t abortProcedureMask,
    const char* message,
    const char* dispatchKey) {
  namespace ns = NSCam::NSImgStream;

  if (abortProcedureMask & TIMEGUARD_ON_TIMEOUT_TRIGGER_AEE) {
  /**
   *    (1)                 (2)                      (3)              (4)
   * |                               max 511 char                              |
   * | 7 char |        max 424 char         |     16 char      |  max 64 char  |
   * "imgsys:""TIMEBOMB TIMEOUT\n""<message>""\nCRDISPATCH_KEY:""<dispatch key>"
   */
    constexpr size_t kMaxMessageLength = 424;
    std::ostringstream oss;
    oss << "TIMEBOMB TIMEOUT\n";
    if (message)
      oss << message;
    std::string msg = oss.str();
    if (msg.length() > kMaxMessageLength)
      msg.resize(kMaxMessageLength);
    ns::imgstream_aee_trigger_exception(TIMEGUARD_AEE_NAME,
        "%s\nCRDISPATCH_KEY:%s", msg.c_str(), dispatchKey);
  }

  if (abortProcedureMask & TIMEGUARD_ON_TIMEOUT_KILL_PROCESS) {
    ns::timeguard::killThisProcess();
  }
}


namespace NSCam {
namespace NSImgStream {


/******************************************************************************
 *
 ******************************************************************************/
IGlobalTimeGuard&
IGlobalTimeGuard::
get() { return NSCam::NSImgStream::timeguard::GlobalTimeGuard::get(); }


namespace timeguard {


/******************************************************************************
 *
 ******************************************************************************/
void TimeBomb::deleteThis(TimeBomb* tb) {
  if (tb) {
    GlobalTimeGuard::get().deregisterTimeBomb(tb);
    delete tb;
  }
}

void TimeBomb::registerTimeBomb(const std::shared_ptr<TimeBomb>& tb) {
  GlobalTimeGuard::get().registerTimeBomb(tb);
}

TimeBomb::TimeBomb(const char* dispatchKey, uint64_t abortNs, uint64_t warnNs) :
    mAbortNs(abortNs), mWarnNs(warnNs) {
  {
    int res = clock_gettime(CLOCK_MONOTONIC, &mSetupTs);
    MY_LOGF_IF(res < 0, "clock_gettime");
    mAbortTs = timespec_add_ns(mSetupTs, abortNs);
  }
  {
    strncpy(mDispatchKey, dispatchKey, sizeof(mDispatchKey));
    mDispatchKey[kMaxDispatchKeyNum] = '\0';
  }
}

/******************************************************************************
 *
 ******************************************************************************/
static std::once_flag                   gSingletonOnceFlag{};
static std::shared_ptr<GlobalTimeGuard> gSingleton;

GlobalTimeGuard&
GlobalTimeGuard::
get() {
  std::call_once(gSingletonOnceFlag, [](){
    auto p = gSingleton = std::make_shared<GlobalTimeGuard>();
    MY_LOGF_IF(!p, "make_shared");
  });
  return *gSingleton;
}

/******************************************************************************
 *
 ******************************************************************************/
GlobalTimeGuard::
~GlobalTimeGuard() {
  {
    if (auto& timer = mTimeBombWarnTimer) {
      mTimeguardEventMonitor->detach(timer.get());
      timer->stopTimer();
      timer = nullptr;
    }
    if (auto& timer = mTimeBombAbortTimer) {
      mTimeguardEventMonitor->detach(timer.get());
      timer->stopTimer();
      timer = nullptr;
    }
  }
  {
    if (mTimeguardThreadHandler) {
      mTimeguardThreadHandler->requestExit();
      mTimeguardThreadHandler = nullptr;
    }
    mTimeguardEventMonitor = nullptr;
  }
}

GlobalTimeGuard::
GlobalTimeGuard() {
  initializeGlobalSettingsOnce();
  {
    mTimeguardEventMonitor = IEpollMonitor::make("Timeguard");
    MY_LOGF_IF(!mTimeguardEventMonitor, "IEpollMonitor::make");

    mTimeguardThreadHandler = ThreadLoopHandler::make();
    MY_LOGF_IF(!mTimeguardThreadHandler, "ThreadLoopHandler::make");
    const char name[16] = "P2Drv-Timeguard";
    mTimeguardThreadHandler->setThreadName(name);
    const int threadpriority = imgs_property_get_int32(
        "persist.vendor.camera.imgstream.GlobalTimeGuard.threadpriority", 10);
    mTimeguardThreadHandler->setThreadPriority(SCHED_OTHER, threadpriority);
    mTimeguardThreadHandler->run(mTimeguardEventMonitor);
  }
  {
    {
      auto timer = mTimeBombWarnTimer = std::make_shared<Timer>(
                      mName.c_str(), CLOCK_MONOTONIC,
                      std::bind(&GlobalTimeGuard::onTimeBomb, this));
      MY_LOGF_IF(!timer, "Bad timer");
      mTimeguardEventMonitor->attach(timer.get(), timer->getEventType());
    }
    {
      auto timer = mTimeBombAbortTimer = std::make_shared<Timer>(
                      mName.c_str(), CLOCK_MONOTONIC,
                      std::bind(&GlobalTimeGuard::onTimeBomb, this));
      MY_LOGF_IF(!timer, "Bad timer");
      mTimeguardEventMonitor->attach(timer.get(), timer->getEventType());
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
GlobalTimeGuard::
dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine(
      "<<%s>> timebombs=#%zu{fd=%d,%d happened(%s MONO=%s)}",
      mName.c_str(), mTimeBombList.size(),
      mTimeBombWarnTimer->getEventFD(),
      mTimeBombAbortTimer->getEventFD(),
      convertToFormattedLogTime(mLastLogTimestampOnTimeBomb).c_str(),
      ::toString(mLastMonoTimestampOnTimeBomb).c_str());
  if (auto m = mTimeguardEventMonitor) {
    m->dumpState(printer);
  }

  auto timebombs = std::invoke([this](){
    std::unique_lock<std::mutex> _l(mTimeBombListLock);
    return mTimeBombList;
  });
  if (!timebombs.empty()) {
    printer->printFormatLine("TimeBombs[%zu]=", timebombs.size());
    for (const auto& w : timebombs) {
      auto tb = w.weak.lock();
      if (cc_unlikely(!tb))
        continue;
      printer->printFormatLine(
          "\tabortTs=%s abrotNs=%s warnNs=%s use_count=%ld "
          "\"%s\"\"%s\"",
          ::toString(tb->getAbortTimestamp()).c_str(),
          std::to_string(tb->getAbortNs()).c_str(),
          std::to_string(tb->getWarnNs()).c_str(),
          tb.use_count(),
          tb->getDispatchKey(),
          tb->getMessage());
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
GlobalTimeGuard::
registerAbortListener(const std::shared_ptr<AbortListenerT>& l) {
  std::lock_guard<std::mutex> _l(mAbortListenersLock);
  for (auto it = mAbortListeners.begin(); it != mAbortListeners.end();) {
    if (it->weak.expired()) {
      it = mAbortListeners.erase(it);
    } else {
      it++;
    }
  }
  mAbortListeners.emplace_back(l);
}

/******************************************************************************
 *
 ******************************************************************************/
void
GlobalTimeGuard::
registerTimeBomb(const std::shared_ptr<TimeBomb>& tb) {
  MY_LOGF_IF(!tb, "Bad timebomb");
  bool isFirst = false;

  // ======== Modify List ========
  {
    std::lock_guard<std::mutex> _l(mTimeBombListLock);
    auto it = mTimeBombList.end();
    if (!mTimeBombList.empty()) {
      it--;
      for (; it != mTimeBombList.end(); it--) {
        if (auto last = (*it).weak.lock()) {
          if (last->getAbortTimestamp() <= tb->getAbortTimestamp())
            break;
        } else {
          it = mTimeBombList.erase(it);
        }
      }
    }

    auto insertedIt = mTimeBombList.emplace(
          (it == mTimeBombList.end() ? mTimeBombList.end() : std::next(it, 1)),
          tb);
    isFirst = (mTimeBombList.begin() == insertedIt);
  }

  // ======== Modify Timer ========
  if (isFirst) {
    {
      struct timespec intervalTs = {0, 0};
      mTimeBombAbortTimer->startTimerAbsoluteTime(
          &tb->getAbortTimestamp(), &intervalTs);
    }
    {
      struct timespec intervalTs{.tv_sec = 1, .tv_nsec = 0};
      struct timespec nextTs(tb->getSetupTimestamp());
      nextTs.tv_sec = nextTs.tv_sec + 1;
      mTimeBombWarnTimer->startTimerAbsoluteTime(&nextTs, &intervalTs);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
GlobalTimeGuard::
deregisterTimeBomb(TimeBomb* tb) {
  bool isEmptyList = false;
  struct timespec newAbortTs{0, 0};

  // ======== Modify List ========
  {
    std::lock_guard<std::mutex> _l(mTimeBombListLock);
    for (auto it = mTimeBombList.begin(); it != mTimeBombList.end(); it++) {
      if ((*it).raw == tb) {
        mTimeBombList.erase(it);
        for (auto i = mTimeBombList.begin(); i != mTimeBombList.end();) {
          if (auto first = (*i).weak.lock()) {
            newAbortTs = first->getAbortTimestamp();
            break;
          } else {
            i = mTimeBombList.erase(i);
          }
        }
        break;
      }
    }
    isEmptyList = mTimeBombList.empty();
  }

  // ======== Modify Timer ========
  if (isEmptyList) {
    // stop timer
    mTimeBombAbortTimer->stopTimer();
    mTimeBombWarnTimer->stopTimer();
  } else if (0 != newAbortTs.tv_sec || 0 != newAbortTs.tv_nsec) {
    // reset timer
    {
      struct timespec intervalTs{0, 0};
      mTimeBombAbortTimer->startTimerAbsoluteTime(&newAbortTs, &intervalTs);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
GlobalTimeGuard::
onTimeBomb() {
  getCurrentLogTime(mLastLogTimestampOnTimeBomb);
  timespec& nowTs = mLastMonoTimestampOnTimeBomb;
  int res = clock_gettime(CLOCK_MONOTONIC, &nowTs);
  MY_LOGW_IF(res < 0, "clock_gettime");

  std::vector<std::shared_ptr<TimeBomb>> timebombChecked;
  {
    std::unique_lock<std::mutex> _l(mTimeBombListLock);
    if (mTimeBombList.empty())
      return;

    for (auto it = mTimeBombList.begin(); it != mTimeBombList.end();) {
      auto timebomb = (*it).weak.lock();
      if (cc_unlikely(!timebomb)) {
        it = mTimeBombList.erase(it);
        continue;
      }

      it++;
      int elapsedMs = difftimeInMs(nowTs, timebomb->getSetupTimestamp());
      int abortMs   = (timebomb->getAbortNs() / 1000000);
      int warnMs    = (timebomb->getWarnNs() / 1000000);
      if (elapsedMs >= abortMs) {
        std::string dispatchKey(timebomb->getDispatchKey());
        std::ostringstream oss;
        {
          if (checkAbortingSomewhereElse())
            oss << "<ABORTING SOMEWHERE ELSE> ";
          oss << "executed " << elapsedMs << " ms(>=" << abortMs << ");"
              << " FORCE ABORT;";
          oss << " [" << timebomb->getMessage() << ']';
        }
        std::string msg(oss.str());

        auto abortProcedureMask = gGlobalSettings.abortProcedureMask;
        if ((abortProcedureMask & TIMEGUARD_ON_TIMEOUT_OUTPUT_LOG)) {
          MY_LOGE("[TIMEBOMB] %s; CRDISPATCH_KEY:%s",
                  msg.c_str(), dispatchKey.c_str());
        }

        if (!checkAbortingSomewhereElse()) {
          _l.unlock();
          onAborting(abortProcedureMask);
          _l.lock();
        }

        if (!checkAbortingSomewhereElse()) {
          TIMEBOMB_TIMEOUT_ABORT(abortProcedureMask,
              msg.c_str(), dispatchKey.c_str());
        }

        if (checkAbortingSomewhereElse()) {
          goto lbStall;
        }
      } else if (elapsedMs >= warnMs) {
        std::ostringstream oss;
        {
          if (checkAbortingSomewhereElse())
            oss << "<ABORTING SOMEWHERE ELSE> ";
          oss << "executed " << elapsedMs << " ms(>=" << warnMs << "),"
              << " less than " << abortMs << "ms(abort)";
        }
        MY_LOGW("[TIMEBOMB] %s; CRDISPATCH_KEY:%s [%s]",
                oss.str().c_str(),
                timebomb->getDispatchKey(),
                timebomb->getMessage());
      }
      timebombChecked.emplace_back(std::move(timebomb));
    }
  }

  // Release shared_ptr outside the lock to avoid deadlock.
  timebombChecked.clear();
  return;

lbStall:
  stallSinceAbortingSomewhereElse();
}

/******************************************************************************
 *
 ******************************************************************************/
void
GlobalTimeGuard::
onAborting(uint64_t abortProcedureMask) {
  CAM_TRACE_PAUSE();

  if (abortProcedureMask & TIMEGUARD_ON_TIMEOUT_DUMPSTATE) {
    imgs_dumpstate(imgs_dumpstate_params{
      .logtag = LOG_TAG,
      .title = "TimeGuard",
      .timeoutMS = 2000,
      .where = -1,
      .backtrace = ((abortProcedureMask &
                      TIMEGUARD_ON_TIMEOUT_DUMP_BACKTRACE_OF_PROCESS)
                        ? 1/*dump to file*/ : 0),
    });
  }

  if (abortProcedureMask & TIMEGUARD_ON_TIMEOUT_NOTIFY_CALLBACK) {
    std::packaged_task<void()> task([this]() {
      auto listeners = std::invoke([this](){
        std::lock_guard<std::mutex> _l(mAbortListenersLock);
        return mAbortListeners;
      });
      for (const auto& l : listeners) {
        if (auto listener = l.weak.lock()) {
          (*listener)();
        }
      }
    });
    std::future<void> f = task.get_future();
    {
      std::thread t(std::move(task));
      t.detach();
    }
    auto fstatus = f.wait_for(std::chrono::milliseconds(1000));
    MY_LOGW_IF(std::future_status::timeout == fstatus,
              "Abort notification didn't finish in %d ms", 1000);
  }
}


};  // namespace timeguard
};  // namespace NSImgStream
};  // namespace NSCam
