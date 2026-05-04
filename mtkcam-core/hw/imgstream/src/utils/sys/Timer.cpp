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

#define LOG_TAG "imgstream-Timer"

#include "hw/imgstream/inc/utils/sys/Timer.h"

#include <sys/epoll.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <ctime>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "ImgS-LinuxTypes.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "SystemCall.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
// We use (1) to repeat the timer.
// (1) repeated timer + epoll edge trigger (EPOLLET)
//     [Top Half   ] epoll trigger -> epoll wait
//     [Bottom Half] reset/re-trigger timer (timerfd_settime)
// (2) repeated timer + epoll level trigger + EPOLLONESHOT
//     [Top Half   ] epoll trigger -> epoll wait
//     [Bottom Half] epoll EPOLL_CTL_MOD
// (3) repeated timer + epoll level trigger + read-clear
//     [Top Half   ] epoll trigger -> read-clear trigger -> epoll wait
//     [Bottom Half] nop

/******************************************************************************
 *
 ******************************************************************************/
static const struct itimerspec kZeroItimerspec = {
  .it_interval = { .tv_sec = 0, .tv_nsec = 0, },
  .it_value    = { .tv_sec = 0, .tv_nsec = 0, },
};

/******************************************************************************
 *
 ******************************************************************************/
static bool isLogV() {
  bool isManualEnabled = imgs_property_get_int32(
        "persist.vendor.camera.imgstream.timer.logv", 0);
  return isManualEnabled;  // manual
}

Timer::Timer(const char* name,
      int clockid,
      NotifyTimeoutT notifyTimeout) :
    kLogV(isLogV()),
    kName(std::string("Timer-") + (name ? name : "?")),
    kTimerFd(System::TimerFDCreate(
        clockid, TFD_CLOEXEC|TFD_NONBLOCK,
        reinterpret_cast<uint64_t>(&kTimerFd))),
    kEventType(EPOLLIN | EPOLLET),
    mNotifyTimeout(notifyTimeout) {
  MY_LOGF_IF(kTimerFd < 0, "Bad fd:%d", kTimerFd);
  MY_LOGF_IF(!mNotifyTimeout, "Bad mNotifyTimeout");
}

Timer::~Timer() {
  System::Close(kTimerFd, reinterpret_cast<uint64_t>(&kTimerFd));
}

/******************************************************************************
 *
 ******************************************************************************/
std::string
Timer::toString() const {
  std::ostringstream oss;
  oss << "{ "
      << kName
      << " .fd=" << kTimerFd
      << " .event=" << std::hex << kEventType
      << " }";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
Timer::dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine("%s", toString().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
Timer::onEvent(const OnEvent&) {
  std::shared_ptr<Timer> shared(shared_from_this());
  if (!shared) {
    MY_LOGW("Timer instance has gone");
    return;
  }
  mNotifyTimeout();
  enableEdgeTrigger();
}

/******************************************************************************
 *
 ******************************************************************************/
void Timer::enableEdgeTrigger() {
  struct itimerspec its;
  {
    // this lock shall not hurt more since there is a lock in kernel.
    std::lock_guard<std::mutex> _l(mTimerOpsLock);
    System::TimerFDGetTime(kTimerFd, &its);  // always return relative values
    System::TimerFDSetTime(kTimerFd, 0, &its, nullptr);
  }
  MY_LOGD_IF(kLogV, "%-7s: %s", kName.c_str(), ::toString(its).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void Timer::startTimerAbsoluteTime(
    const timespec* nextTs,
    const timespec* intervalTs) {
  struct itimerspec new_value = {
    .it_interval = *intervalTs,
    .it_value    = *nextTs,
  };
  {
    // this lock shall not hurt more since there is a lock in kernel.
    std::lock_guard<std::mutex> _l(mTimerOpsLock);
    System::TimerFDSetTime(kTimerFd, TFD_TIMER_ABSTIME, &new_value, nullptr);
  }
  MY_LOGD_IF(kLogV, "%-7s: %s", kName.c_str(), ::toString(new_value).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void Timer::stopTimer() {
  // Setting both fields of new_value.it_value to zero disarms the timer.
  {
    // this lock shall not hurt more since there is a lock in kernel.
    std::lock_guard<std::mutex> _l(mTimerOpsLock);
    System::TimerFDSetTime(kTimerFd, 0, &kZeroItimerspec, nullptr);
  }
  MY_LOGD_IF(kLogV, "%-7s: %s", kName.c_str(),
      ::toString(kZeroItimerspec).c_str());
}

};  // namespace NSImgStream
};  // namespace NSCam
