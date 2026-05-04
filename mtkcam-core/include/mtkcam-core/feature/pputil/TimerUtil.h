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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_TIMERUTIL_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_TIMERUTIL_H_

#include <chrono>

namespace NSCam {
namespace PPUtil {

class Timer {
 public:
  using steady_clock = std::chrono::steady_clock;
  using time_point = std::chrono::steady_clock::time_point;

 public:
  static constexpr bool START = true;
  static constexpr bool NO_START = false;

 public:
  explicit Timer(bool startRun = false);
  void start();
  void stop();
  unsigned getRunningMS() const;
  unsigned getRecordMS() const;

 private:
  unsigned diffMS(const time_point& start, const time_point& stop) const;

 private:
  time_point mStart;
  time_point mStop;
};

inline Timer::Timer(bool startRun) {
  if (startRun) {
    start();
  }
}

inline void Timer::start() {
  mStart = steady_clock::now();
}

inline void Timer::stop() {
  mStop = steady_clock::now();
}

inline unsigned Timer::getRunningMS() const {
  time_point now = steady_clock::now();
  return diffMS(mStart, now);
}

inline unsigned Timer::getRecordMS() const {
  return diffMS(mStart, mStop);
}

inline unsigned Timer::diffMS(const time_point& start,
                       const time_point& stop) const {
  unsigned ms = 0;
  ms = std::chrono::duration_cast<std::chrono::milliseconds>
       (stop - start).count();
  return ms;
}

}  // namespace PPUtil
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_TIMERUTIL_H_
