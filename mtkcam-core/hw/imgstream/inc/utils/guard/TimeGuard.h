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

#ifndef HW_IMGSTREAM_INC_UTILS_GUARD_TIMEGUARD_H_
#define HW_IMGSTREAM_INC_UTILS_GUARD_TIMEGUARD_H_

#include <inttypes.h>
#include <time.h>

#include <atomic>
#include <ctime>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#include "IEventObserver.h"
#include "RequestInfo.h"
#include "Timer.h"


enum {
  TIMEGUARD_ON_TIMEOUT_OUTPUT_LOG                 = (1UL << 0),
  TIMEGUARD_ON_TIMEOUT_DUMPSTATE                  = (1UL << 1),
  TIMEGUARD_ON_TIMEOUT_NOTIFY_CALLBACK            = (1UL << 2),
  TIMEGUARD_ON_TIMEOUT_DUMP_BACKTRACE_OF_PROCESS  = (1UL << 3),
  TIMEGUARD_ON_TIMEOUT_TRIGGER_AEE                = (1UL << 4),
  TIMEGUARD_ON_TIMEOUT_KILL_PROCESS               = (1UL << 5),
};


namespace NSCam {
namespace NSImgStream {


void timeguard_report_imgsys_aborting(int64_t mask);


class IGlobalTimeGuard {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  using AbortListenerT = std::function<void()>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static auto   get() -> IGlobalTimeGuard&;
  virtual       ~IGlobalTimeGuard() = default;

 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const = 0;
  virtual auto  getTimeguardEventMonitor() const
                    -> std::shared_ptr<IEventMonitor> = 0;
  virtual void  registerAbortListener(const std::shared_ptr<AbortListenerT>& l)
                    = 0;
};


class IRequestTimeGuard {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  using NotifyTimeoutT = std::function<void()>;

 public:
  static auto   make(
                    const char* name,
                    std::weak_ptr<void> guarded,
                    NotifyTimeoutT notifyTimeout,
                    std::mutex& rReqInfoListLock,
                    std::list<RequestInfo*>& rReqInfoList)
                    -> std::shared_ptr<IRequestTimeGuard>;
  virtual       ~IRequestTimeGuard() = default;

 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const = 0;
  virtual auto  getTimer() const -> std::shared_ptr<Timer> = 0;

 public:
  virtual void  registerRequestGuard(const timespec* startTs) = 0;
  virtual void  deregisterRequestGuard(const timespec* newTs) = 0;
};


namespace timeguard {

class TimeBomb {
 public:
  auto  getSetupTimestamp() const -> const struct timespec& { return mSetupTs; }
  auto  getAbortTimestamp() const -> const struct timespec& { return mAbortTs; }
  auto  getAbortNs() const { return mAbortNs.load(std::memory_order_relaxed); }
  auto  getWarnNs() const { return mWarnNs.load(std::memory_order_relaxed); }
  auto  getDispatchKey() const -> const char* { return mDispatchKey; }
  auto  getMessage() const -> const char* { return mMessage; }

  template <class ...Args>
  static auto make(const char* dispatchKey, uint64_t abortNs, uint64_t warnNs,
                   const char* format, Args&&... args)
            -> std::shared_ptr<TimeBomb> {
          auto tb = std::shared_ptr<TimeBomb>(
                        new TimeBomb(dispatchKey, abortNs, warnNs),
                        deleteThis);
          if (tb) {
            int len = _snprintf(tb->mMessage, sizeof(tb->mMessage),
                                format, args...);
            if (len < 0)
              tb->mMessage[0] = '\0';

            registerTimeBomb(tb);
          }
          return tb;
        }

 protected:
  template <class ...Args>
  static int  _snprintf(char* buf, size_t bufsize, const char* format,
                        Args&&... args) {
          const int argsNum = sizeof...(args);
          return argsNum == 0
            ? std::invoke(std::snprintf, buf, bufsize, "%s", format)
            : std::invoke(std::snprintf, buf, bufsize,
                          format, std::forward<Args>(args)...);
        }

 protected:
  static void           deleteThis(TimeBomb* tb);
  static void           registerTimeBomb(const std::shared_ptr<TimeBomb>& tb);
                        TimeBomb(const char* dispatchKey, uint64_t abortNs,
                                uint64_t warnNs);

 private:
  struct timespec       mSetupTs;
  struct timespec       mAbortTs;
  std::atomic_uint64_t  mAbortNs;
  std::atomic_uint64_t  mWarnNs;

 private:
  static constexpr uint8_t kMaxDispatchKeyNum = 63;
  char        mDispatchKey[kMaxDispatchKeyNum + 1];
  static constexpr uint8_t kMaxMessageNum = 255;
  char        mMessage[kMaxMessageNum + 1];
};


};  // namespace timeguard
};  // namespace NSImgStream
};  // namespace NSCam


#define MAKE_TIMEBOMB_MS(_abortMs, _crdispatch, _fmt, _args...)               \
  NSCam::NSImgStream::timeguard::TimeBomb::make(                              \
      _crdispatch, (1000000UL * _abortMs), 1000000000UL, _fmt, ##_args);


#endif  // HW_IMGSTREAM_INC_UTILS_GUARD_TIMEGUARD_H_
