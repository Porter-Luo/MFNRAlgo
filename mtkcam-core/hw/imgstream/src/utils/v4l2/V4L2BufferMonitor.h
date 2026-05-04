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

#ifndef HW_IMGSTREAM_SRC_UTILS_V4L2_V4L2BUFFERMONITOR_H_
#define HW_IMGSTREAM_SRC_UTILS_V4L2_V4L2BUFFERMONITOR_H_

#include <stdint.h>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "IV4L2BufferMonitor.h"
#include "mtkcam-interfaces/utils/debug/IPrinter.h"

namespace NSCam {
namespace NSImgStream {

class V4L2BufferMonitor : public IV4L2BufferMonitor {
 private:
  static const char kThreadName[16];
  static const char kTRACETAG_BufferCountInQue[];

 private:
  /**
   * <given name>-<this>, for example "V4L2BufferMonitor-0xb400007d90413168"
   */
  std::string const                       mName;

  const int                               kConfigMode;

  /**
   * Whether to trace every buffer or not.
   *  0 - Default value in user build.
   *    - Trun off during MIPS instrumentation in userdebug build.
   *  1 - Default value in userdebug build.
   *
   * property:
   *   "persist.vendor.camera.imgstream.V4L2BufferMonitor.tracebuf"
   */
  int                                     mTraceBuf = 0;

  /**
   * Whether to output (per-frame) verbose logs or not.
   *  0 - Default value in user / userdebug builds
   *    - Trun off during MIPS instrumentation in userdebug build.
   *
   * property:
   *   "persist.vendor.camera.imgstream.V4L2BufferMonitor.logv"
   */
  int                                     mLogV = 0;

//------------------------------------------------------------------------------
// QBUF -> Request Done -> DQBUF
// mBufferCount as "unsigned int" will wrap around when it execeeds its max.
 private:
  std::condition_variable                 mBufferCountCond;
  mutable std::mutex                      mBufferCountLock;
  std::atomic<uint32_t>                   mBufferCount_QBUF{0};
  std::atomic<uint32_t>                   mBufferCount_RequestDone{0};
  std::atomic<uint32_t>                   mBufferCount_DQBUF{0};
  std::atomic<bool>                       mActive{true};

 private:
  // The type of Observer Map, which is usually set up once during camera open.
  //  - key:   port index
  //  - value: ObserverT
  using PortObserverT = std::weak_ptr<ObserverT>;
  using PortObserverMapT = std::unordered_map<int, PortObserverT>;
  mutable std::mutex                      mPortObserverMapLock;
  PortObserverMapT                        mPortObserverMap;
  std::vector<PortObserverT>              mRequestDoneObservers;
  static constexpr size_t                 kRequestDoneObserversReservedSize = 8;

//------------------------------------------------------------------------------
// For debug (when mTraceBuf != 0)
 private:
  // The type of map for (requestFd, bufferIndex) to trace.
  //  - key:   requestFd
  //  - value: set<v4l2_buffer.index>
  using TraceBufferMapT = std::unordered_map<
                              int32_t,
                              std::unordered_set<uint32_t>>;
  mutable std::mutex                      mTraceBufferMapLock;
  TraceBufferMapT                         mTraceBufferMap;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual ~V4L2BufferMonitor();
  explicit V4L2BufferMonitor(const char* name);

 private:
  std::string toString_runtime() const;
  std::string toString_config() const;
  std::string toString_debugtrace() const;

  uint32_t determineInqueBufferCount() const;  // #QBUF - #DQBUF
  uint32_t determineNeedToDQBUFCount() const;  // #RequestDone - #DQBUF
  bool needToDQBUF() const;
  void notifyComplete();

 private:
  bool  isDirectMode(size_t portNum) const {
          return (kConfigMode == 0 && portNum == 1);
        }

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IThreadLoop Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void  requestExit();
  int   readyToRun(const std::string& threadName);
  bool  threadLoop();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IV4L2BufferMonitor Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void dumpState(NSCam::IPrinter* printer) const override;
  auto getThreadName() const -> const char* { return kThreadName; }

 public:
  void attachObserver(
            std::shared_ptr<ObserverT> const& observer,
            int subject) override;
  void detachObserver(
            std::shared_ptr<ObserverT> const& observer,
            int subject) override;

 public:
  void attachRequestBuffer(int requestFd, uint32_t bufferIndex) override;
  void detachRequestBuffer(int requestFd, uint32_t bufferIndex) override;

  void notifyRequestDone(
          int requestFd,
          int portIndex[],
          size_t portIndexNum) override;
};

};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_UTILS_V4L2_V4L2BUFFERMONITOR_H_

