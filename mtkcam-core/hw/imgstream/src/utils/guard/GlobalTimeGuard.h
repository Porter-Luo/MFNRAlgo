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

#ifndef HW_IMGSTREAM_SRC_UTILS_GUARD_GLOBALTIMEGUARD_H_
#define HW_IMGSTREAM_SRC_UTILS_GUARD_GLOBALTIMEGUARD_H_

#include <inttypes.h>
#include <time.h>

#include <atomic>
#include <cstdio>
#include <ctime>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <string>

#include "IEpollMonitor.h"
#include "ThreadLoop.h"
#include "TimeGuard.h"
#include "Timer.h"

namespace NSCam {
namespace NSImgStream {
namespace timeguard {


class GlobalTimeGuard : public IGlobalTimeGuard {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  template <typename T>
  struct WeakPtr {
    T*                raw;
    std::weak_ptr<T>  weak;
    explicit WeakPtr(const std::shared_ptr<T>& s) : raw(s.get()), weak(s) {}
    WeakPtr(const WeakPtr&) = default;
    WeakPtr& operator=(const WeakPtr&) = default;
  };

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static auto   get() -> GlobalTimeGuard&;

 public:
                ~GlobalTimeGuard();
                GlobalTimeGuard();

 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const;
  virtual auto  getTimeguardEventMonitor() const
                    -> std::shared_ptr<IEventMonitor> {
                  return mTimeguardEventMonitor;
                }
  virtual void  registerAbortListener(const std::shared_ptr<AbortListenerT>& l);

 public:
  void          registerTimeBomb(const std::shared_ptr<TimeBomb>& tb);
  void          deregisterTimeBomb(TimeBomb* tb);

 private:
  void          onTimeBomb();
  void          onAborting(uint64_t abortProcedureMask);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  const std::string             mName{"GlobalTimeGuard"};

 private:
  std::shared_ptr<ThreadLoopHandler>  mTimeguardThreadHandler;
  std::shared_ptr<IEpollMonitor>      mTimeguardEventMonitor;

 private:
  std::list<WeakPtr<AbortListenerT>>
                                mAbortListeners;
  mutable std::mutex            mAbortListenersLock;

 private:
  std::shared_ptr<Timer>        mTimeBombWarnTimer;
  std::shared_ptr<Timer>        mTimeBombAbortTimer;
  std::list<WeakPtr<TimeBomb>>  mTimeBombList;  // in aborting order
  mutable std::mutex            mTimeBombListLock;
  struct timespec               mLastLogTimestampOnTimeBomb{0, 0};
  struct timespec               mLastMonoTimestampOnTimeBomb{0, 0};
};


};  // namespace timeguard
};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_UTILS_GUARD_GLOBALTIMEGUARD_H_
