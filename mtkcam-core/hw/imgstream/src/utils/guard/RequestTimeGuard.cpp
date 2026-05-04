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

#include "hw/imgstream/src/utils/guard/RequestTimeGuard.h"

#include <signal.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <ctime>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Dumpstate.h"
#include "ImgS-LinuxTypes.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-Timespec.h"
#include "RequestTrackTable.h"
#include "TimeGuardGlobals.h"


/******************************************************************************
 *
 ******************************************************************************/
__attribute__((noinline)) extern "C" void
REQUEST_TIMEOUT_ABORT(
    int64_t abortProcedureMask,
    const char* message,
    const char* dispatchKey) {
  namespace ns = NSCam::NSImgStream;

  if (abortProcedureMask & TIMEGUARD_ON_TIMEOUT_TRIGGER_AEE) {
/**
 *  (1)                 (2)                  (3)                    (4)                                  (5)
 * |                                 max 511 char                                                                             |
 * | 7 char |        max 402 char          |  1 |                    51 char                        | max 50 char |
 * "imgsys:""REQUEST TIMEOUT\n""<message>\n""\n""CRDISPATCH_KEY:Camera request TIMEOUT. key module: ""<key module>"
 */
    constexpr size_t kMaxMessageLength = 402;
    std::ostringstream oss;
    oss << "REQUEST TIMEOUT\n";
    if (message)
      oss << message;
    std::string msg = oss.str();
    if (msg.length() > kMaxMessageLength)
      msg.resize(kMaxMessageLength);
    ns::imgstream_aee_trigger_exception(
        TIMEGUARD_AEE_NAME,
        "%s\nCRDISPATCH_KEY:Camera request TIMEOUT, key module: %s",
        msg.c_str(), dispatchKey);
  }

  if (abortProcedureMask & TIMEGUARD_ON_TIMEOUT_KILL_PROCESS) {
    ns::timeguard::killThisProcess();
  }
}


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
auto
IRequestTimeGuard::
make(
    const char* name,
    std::weak_ptr<void> guarded,
    NotifyTimeoutT notifyTimeout,
    std::mutex& rReqInfoListLock,
    std::list<RequestInfo*>& rReqInfoList)
    -> std::shared_ptr<IRequestTimeGuard> {
  namespace ns = NSCam::NSImgStream::timeguard;
  using T = ns::RequestTimeGuard;
  ns::initializeGlobalSettingsOnce();
  auto p = std::make_shared<T>(
              name, guarded, notifyTimeout,
              rReqInfoListLock, rReqInfoList);
  MY_LOGF_IF(!p, "make_shared");
  p->mTimer = std::make_shared<Timer>(name, CLOCK_MONOTONIC,
                  std::bind(&T::_onTimeout,
                  std::weak_ptr<T>(p)));
  MY_LOGF_IF(!p->mTimer, "Bad mTimer");
  MY_LOGF_IF(p.use_count() != 1, "use_count=%s != 1",
            std::to_string(p.use_count()).c_str());
  return p;
}
};  // namespace NSImgStream
};  // namespace NSCam


namespace NSCam {
namespace NSImgStream {
namespace timeguard {


/******************************************************************************
 *
 ******************************************************************************/
static uint64_t getRequestInfoTrack(const RequestInfo& reqInfo) {
  if (reqInfo.pTrack == nullptr) {
    return reqtrack::createInvalidTrackValue();
  }
  return *reqInfo.pTrack;
}

/******************************************************************************
 *
 ******************************************************************************/
RequestTimeGuard::
~RequestTimeGuard() {
}

/******************************************************************************
 *
 ******************************************************************************/
RequestTimeGuard::
RequestTimeGuard(const char* name,
          std::weak_ptr<void> guarded,
          NotifyTimeoutT notifyTimeout,
          std::mutex& rReqInfoListLock,
          std::list<RequestInfo*>& rReqInfoList) :
    kName(std::string("TimeGuard-") + (name ? name : "?")),
    mGuarded(guarded),
    mNotifyTimeout(notifyTimeout),
    mReqInfoListLock(rReqInfoListLock),
    mReqInfoList(rReqInfoList) {
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestTimeGuard::
dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine(
      "%-7s #guard=%d %s",
      kName.c_str(), mGuardCount.load(std::memory_order_relaxed),
      mTimer->toString().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestTimeGuard::
registerRequestGuard(const timespec* startTs) {
  if (!gGlobalSettings.requestGuardEnabled)
    return;
  incGuardCount(startTs);
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestTimeGuard::
deregisterRequestGuard(const timespec* newTs) {
  if (!gGlobalSettings.requestGuardEnabled)
    return;
  decGuardCount(newTs);
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestTimeGuard::
incGuardCount(const timespec* startTs) {
  if (0 == mGuardCount.fetch_add(1, std::memory_order_relaxed)) {
    if (cc_unlikely(!startTs))
      return;

    // new_value.it_value specifies the initial expiration of the timer,
    // in seconds and nanoseconds.  Setting either field of
    // new_value.it_value to a nonzero value arms the timer.
    //
    // Setting one or both fields of new_value.it_interval to nonzero
    // values specifies the period, in seconds and nanoseconds, for
    // repeated timer expirations after the initial expiration.  If both
    // fields of new_value.it_interval are zero, the timer expires just
    // once, at the time specified by new_value.it_value.
    struct timespec intervalTs = {
      .tv_sec  = gGlobalSettings.intervalSec,
      .tv_nsec = 0,
    };
    struct timespec nextTs = {
      .tv_sec  = startTs->tv_sec + gGlobalSettings.intervalSec,
      .tv_nsec = startTs->tv_nsec,
    };
    mTimer->startTimerAbsoluteTime(&nextTs, &intervalTs);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestTimeGuard::
decGuardCount(const timespec* newTs) {
  int32_t prevRefCount = mGuardCount.fetch_sub(1, std::memory_order_relaxed);
  if (1 == prevRefCount) {
    // stop timer
    mTimer->stopTimer();
  } else if (newTs) {
    // reset timer
    struct timespec intervalTs = {
      .tv_sec  = gGlobalSettings.intervalSec,
      .tv_nsec = 0,
    };
    struct timespec nextTs = {
      .tv_sec  = newTs->tv_sec + gGlobalSettings.intervalSec,
      .tv_nsec = newTs->tv_nsec,
    };
    mTimer->startTimerAbsoluteTime(&nextTs, &intervalTs);
  } else {
    // Why? Should be FIFO order.
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestTimeGuard::
_onTimeout(std::weak_ptr<RequestTimeGuard> w) {
  auto spThis = w.lock();
  if (!spThis) {
    MY_LOGW("RequestTimeGuard instance has gone");
    return;
  }

  auto spGuarded = spThis->mGuarded.lock();
  if (!spGuarded) {
    MY_LOGW("Guarded instance has gone");
    return;
  }

  spThis->onTimeout();
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestTimeGuard::
onTimeout() {
  timespec nowTs{0, 0};
  int res = clock_gettime(CLOCK_MONOTONIC, &nowTs);
  MY_LOGW_IF(res < 0, "clock_gettime");

  // ======== Request guard ========
  do {
    if (!gGlobalSettings.requestGuardEnabled)
      break;

    int warnMs = gGlobalSettings.requestWarnMs;
    int abortMs = std::max(gGlobalSettings.requestAbortMs, warnMs);
    int elapsedMs = 0;

    std::unique_lock<std::mutex> _l(mReqInfoListLock);
    if (mReqInfoList.empty())
      break;

    const RequestInfo* reqInfo = mReqInfoList.front();
    elapsedMs = difftimeInMs(nowTs, reqInfo->enqueTs_Mono);

    if (elapsedMs >= abortMs) {
      uint64_t reqTrack = getRequestInfoTrack(*reqInfo);
      std::string reqInfoString = ::toString(*reqInfo);
      auto reqDebugInfo = reqInfo->request->getDebugInfo();
      int tidPoll = reqInfo->tidPoll;

      std::string mainModule, subModule, additionalMessage;
      std::string crDispatchKey{reqtrack::getSuspectName(
          mainModule, subModule, additionalMessage /*out*/,
          abortMs, reqTrack, reqInfo->userId.c_str(), reqDebugInfo.get())};
      std::string suspectName{subModule.empty()
          ? mainModule : mainModule + '<' + subModule + '>'};

      auto abortProcedureMask = gGlobalSettings.abortProcedureMask;
      if ((abortProcedureMask & TIMEGUARD_ON_TIMEOUT_OUTPUT_LOG)) {
        std::ostringstream oss;
        {
          if (checkAbortingSomewhereElse())
            oss << "<ABORTING SOMEWHERE ELSE> ";
          oss << "executed " << elapsedMs << " ms(>=" << abortMs << ") TIMEOUT;"
              << " FORCE ABORT;";
          if (!additionalMessage.empty())
            oss << ' ' << additionalMessage;
          oss << " track=0x" << std::hex << reqTrack;
          oss << " suspect=" << suspectName;
          oss << " R=" << reqInfoString;
        }
        if (checkAbortingSomewhereElse()) {
          IMGS_LOGW("[RequestGuard] %s", oss.str().c_str());
        } else  {
          IMGS_LOGE("[RequestGuard] %s", oss.str().c_str());
        }
      }

      reqInfo = nullptr;  // disallowed to access it outside locking
      if (!checkAbortingSomewhereElse()) {
        _l.unlock();
        onAborting(abortProcedureMask,
                  ((mainModule == "User" && tidPoll != 0) ? tidPoll : 0));
        _l.lock();
      }

      if (!checkAbortingSomewhereElse()) {
        std::ostringstream oss;
        if (!additionalMessage.empty())
          oss << additionalMessage << '\n';
        oss << "track=" << suspectName << '(' << std::hex << reqTrack << ") "
            << "R=" << reqInfoString;
        REQUEST_TIMEOUT_ABORT(abortProcedureMask,
            oss.str().c_str(), crDispatchKey.c_str());
      }

      if (checkAbortingSomewhereElse()) {
        goto lbStall;
      }
    } else if (elapsedMs >= warnMs) {
      uint64_t reqTrack = getRequestInfoTrack(*reqInfo);
      std::string reqInfoString = ::toString(*reqInfo);
      std::ostringstream oss;
      {
        if (checkAbortingSomewhereElse())
          oss << "<ABORTING SOMEWHERE ELSE> ";
        oss << "executed " << elapsedMs << " ms(>=" << warnMs << "),"
            << " less than " << abortMs << "ms(abort)";
        oss << " track=0x" << std::hex << reqTrack;
        oss << " R=" << reqInfoString;
      }
      IMGS_LOGW("[RequestGuard] %s", oss.str().c_str());
    }
  } while (0);

  return;

lbStall:
  stallSinceAbortingSomewhereElse();
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestTimeGuard::
onAborting(uint64_t abortProcedureMask, int tid) {
  CAM_TRACE_PAUSE();

  if (tid != 0) {
    std::string bt;
    unwindThreadBacktrace(tid, &bt);
    MY_LOGE("%s", bt.c_str());
  }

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
    // Notify of timeout to finalize their tasks (and dump).
    if (mNotifyTimeout)
      mNotifyTimeout();
  }
}


};  // namespace timeguard
};  // namespace NSImgStream
};  // namespace NSCam
