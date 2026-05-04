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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_TYPE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_TYPE_H_

#include <mtkcam-interfaces/def/common.h>

#include <atomic>
#include <thread>
#include <condition_variable>

namespace NSCam {
namespace aicapture {
struct AeSetting {
  MINT32 exposure_time;
  MINT32 sensor_gain;
  MINT32 dgn_gain;
  MINT32 ev_level;
  MINT32 lv;
  MINT32 iso;
  MUINT32 hdr_ratio;
};

enum ExpType : MUINT32 {
  kSSE = 0,
  kSE,
  kNE,
  kLE,
  kBypass,
  kFlashOff = 0x1000,
};

enum AinrMode {
  // bit
  kBitOn = 0,
  kBitZsl = 1,
  kBitAis = 2,
  kBitForce = 3,

  // value
  kModeOff         = 0x00,
  kModeNormal      = 0x01,  // (kBitOn)
  kModeZsl         = 0x03,  // (kBitZsl | kBitOn)
  kModeAis         = 0x05,  // (kBitAis | kBitOn)
  kModeForceNormal = 0x09,  // (kBitForce | kBitOn)
  kModeForceZsl    = 0x0b,  // (kBitForce | kBitZsl | kBitOn)
  kModeForceAis    = 0x0e,  // (kBitForce | kBitAis | kBitOn)
};

enum Algo : MUINT32 {
  kNone,
  kAinr,
  kAihdr,
  kAishutter,
};

enum OutputMode {
  kOutputDRCHighBit = 0,
  kOutputNNLowBit,
  kOutputNNHighBit,
  kOutputUnknown,
};

inline MBOOL isZsdMode(enum AinrMode mode) {
    return ((mode & (1 << kBitZsl)) ? MTRUE : MFALSE);
}

inline MBOOL isForceMode(enum AinrMode mode) {
    return ((mode & (1 << kBitForce)) ? MTRUE : MFALSE);
}

class Pass2Async final {
 public:
  Pass2Async() : mb_eventdone(false) {}
  ~Pass2Async() = default;

 public:
  inline std::unique_lock<std::mutex> uniqueLock() {
    return std::unique_lock<std::mutex>(mx);
  }
  inline std::mutex& getLocker() { return mx; }
  inline void lock() { mx.lock(); }
  inline void unlock() { mx.unlock(); }
  inline void notifyOne() {
    mb_eventdone = true;
    cv.notify_one();
  }
  inline void notifyAll() {
    mb_eventdone = true;
    cv.notify_all();
  }
  inline void wait(std::unique_lock<std::mutex>&& l) {
    if (!mb_eventdone.load(std::memory_order_relaxed)) {
      cv.wait(l);
    }
  }

 private:
  // for thread sync
  std::mutex mx;
  std::condition_variable cv;
  std::atomic<bool> mb_eventdone;
};

};  // namespace aicapture
};  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_AICAPTURE_75_TYPE_H_
