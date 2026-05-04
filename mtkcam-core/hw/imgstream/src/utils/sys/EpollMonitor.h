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

#ifndef HW_IMGSTREAM_SRC_UTILS_SYS_EPOLLMONITOR_H_
#define HW_IMGSTREAM_SRC_UTILS_SYS_EPOLLMONITOR_H_

#include <stdint.h>

#include <array>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "IEpollMonitor.h"
#include "mtkcam-interfaces/utils/debug/IPrinter.h"

namespace NSCam {
namespace NSImgStream {

#define ClassName EpollMonitor
class EpollMonitor :
    public IEpollMonitor,
    public IEventObserver {
 private:
  /**
   * <given name>-<user name>, for example "P2DrvEP-S-PMDPA"
   */
  std::string const                       mName;
  std::string const                       mTraceTag_FdObserver;
  std::string const                       mTraceTag_FdObserverCount;
  std::string const                       mTraceTag_attachObserver;
  std::string const                       mTraceTag_modifyObserver;
  std::string const                       mTraceTag_detachObserver;

 private:
  /**
   * Whether to output (per-frame) verbose logs or not.
   *  0 - Default value in user / userdebug builds
   *    - Trun off during MIPS instrumentation in userdebug build.
   *
   * property:
   *   "persist.vendor.camera.imgstream.EpollMonitor.logv"
   */
  int                                     mLogV = 0;

//------------------------------------------------------------------------------
 private:
  int mEpollTimeout = -1;         // epoll_wait timeout in milliseconds.
  int mEpollFd = -1;              // epoll_create
  int mEventFd = -1;              // eventfd

//------------------------------------------------------------------------------
// attach -> epoll done -> detach
// mFdObserverCount as "unsigned int" will wrap around when it exceeds its max.
 private:
  std::atomic<uint32_t>                   mFdObserverCount_attach{0};
  std::atomic<uint32_t>                   mFdObserverCount_detach{0};
  std::atomic<bool>                       mActive{true};

 private:
  std::array<struct epoll_event, 64>      mEpollEvents;

 private:
  // The type of Observer Map, which is usually set up at request stage.
  //  - key:   fd
  //  - value: IEventObserver2*
  using FdObserverMapT = std::unordered_map<int, IEventObserverT*>;
  mutable std::mutex                      mFdObserverMapLock;
  FdObserverMapT                          mFdObserverMap;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual ~EpollMonitor();
  explicit EpollMonitor(const char* name);

 private:
  static inline std::string toString_FdObserverMap(FdObserverMapT const& o);
  std::string toString_config() const;
  std::string toString_runtime() const;

 private:
  auto determineFdObserverCount() const -> uint32_t;  // #attach - #detach
  enum { kUnknown = -1, kInterrupt = -2, kTimeout = 0, kSuccess = 1, };
  int  tryEpoll(int timeoutInMs);
  void handleEvents(struct epoll_event events[], size_t eventNum);
  void sendInterruptEvent();
  bool isInterruptEvent(uint32_t events) const;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IEventObserver Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual int   getEventFD() const { return mEventFd; }
  virtual void  onEvent(const OnEvent&);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IThreadLoop Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
          void  requestExit();
          int   readyToRun(const ReadyToRun& args);
          bool  threadLoop();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IEventMonitor Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const;
  virtual auto  getName() const -> const std::string& { return mName; }
  virtual void  attach(IEventObserverT* observer, int eventType);
  virtual void  modify(IEventObserverT* observer, int eventType);
  virtual void  detach(IEventObserverT* observer);
};

/******************************************************************************
 *
 ******************************************************************************/
inline std::string
EpollMonitor::
toString_FdObserverMap(FdObserverMapT const& o) {
  std::ostringstream oss;
  oss << '{';
  {
    std::ostringstream oss_attach;
    std::ostringstream oss_detach;
    for (auto const& v : o) {
      if (v.second != nullptr) {
        oss_attach << " (" << v.first << ", " << v.second << ')';
      } else {
        oss_detach << ' ' << v.first;
      }
    }
    if (oss_attach.tellp() > 0) {
      oss << " attach=[" << oss_attach.str() << " ]";
    }
    if (oss_detach.tellp() > 0) {
      oss << " detach=[" << oss_detach.str() << " ]";
    }
  }
  oss << " }";
  return oss.str();
}

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_UTILS_SYS_EPOLLMONITOR_H_
