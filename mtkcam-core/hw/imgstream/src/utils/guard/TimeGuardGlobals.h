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

#ifndef HW_IMGSTREAM_SRC_UTILS_GUARD_TIMEGUARDGLOBALS_H_
#define HW_IMGSTREAM_SRC_UTILS_GUARD_TIMEGUARDGLOBALS_H_

#include <inttypes.h>
#include <time.h>

#include <atomic>
#include <ctime>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "TimeGuard.h"

//
// REQUEST TIMEOUT
//
// ---------------------------------------------------------------> Time
//      ^    $           w                w                a
//     1st  timer
//     req   |-- <1sec --|------1sec------|------1sec------|
//      |------1sec------|------1sec------|------1sec------|
//
// ^: It's time when 1st request is sent by a user.
// $: It's time to start the timer.
// w: It's time to warn.
// a: It's time to abort.

static const char* const TIMEGUARD_AEE_NAME = "imgsys";

static const char* const TIMEGUARD_FORCE_ON_PROP_NAME =
    "persist.vendor.debug.camera.imgstream.timeguard.forceonflag";
static const char* const TIMEGUARD_FORCE_OFF_PROP_NAME =
    "persist.vendor.debug.camera.imgstream.timeguard.forceoffflag";
static const char* const TIMEGUARD_INTERVAL_SEC_PROP_NAME =
    "persist.vendor.debug.camera.imgstream.timeguard.intervalsec";
static const char* const TIMEGUARD_REQUEST_ABORTMS_PROP_NAME =
    "persist.vendor.debug.camera.imgstream.timeguard.reqabortms";
static const char* const TIMEGUARD_REQUEST_WARNMS_PROP_NAME =
    "persist.vendor.debug.camera.imgstream.timeguard.reqwarnms";
static const char* const TIMEGUARD_ABORT_PROCEDURE_MASK_PROP_NAME =
    "persist.vendor.debug.camera.imgstream.timeguard.abortproceduremask";


namespace NSCam {
namespace NSImgStream {
namespace timeguard {


struct GlobalSettings {
  // Force to turn on/off.
  // 0x1:         request (force to turn on/turn off request guard)
  // 0xfffffffe:  reserved
  int32_t forceOnFlag                     = 0x0;
  int32_t forceOffFlag                    = 0x0;

  int32_t intervalSec                     = 1;          // default: 1 sec
  int32_t requestAbortMs                  = 4000;       // default: 4 sec
  int32_t requestWarnMs                   = 1000;       // default: 1 sec

  bool    requestGuardEnabled             = true;
  bool    requestGuardEnabled_UserBuild   = false;

  int64_t abortProcedureMask = 0xffffffffffffffff;

  std::atomic_bool    isImgsysAborting{false};
  std::atomic_bool    isAbortingSomewhereElse{false};
};

extern GlobalSettings gGlobalSettings;

static inline std::string toString(const GlobalSettings& o) {
  std::ostringstream oss;
  oss << '{';
  oss << std::hex;
  oss << " .forceOn=" << o.forceOnFlag << " .forceOff=" << o.forceOffFlag;
  oss << std::dec;
  oss << " .Interval=" << o.intervalSec << "s";
  oss << " .Abort=" << o.requestAbortMs << "ms";
  oss << " .Warn=" << o.requestWarnMs << "ms";
  oss << " .requestGuardEnabled=" << o.requestGuardEnabled;
  oss << " .(userbuild=" << o.requestGuardEnabled_UserBuild << ')';
  oss << std::hex;
  oss << " .abortProcedureMask=" << o.abortProcedureMask;
  oss << " }";
  return oss.str();
}


/******************************************************************************
 *
 ******************************************************************************/
void initializeGlobalSettingsOnce();

bool checkAbortingSomewhereElse();
void stallSinceAbortingSomewhereElse();

void killThisProcess();
void unwindThreadBacktrace(int tid, std::string* bt);


};  // namespace timeguard
};  // namespace NSImgStream
};  // namespace NSCam

#endif  // HW_IMGSTREAM_SRC_UTILS_GUARD_TIMEGUARDGLOBALS_H_
