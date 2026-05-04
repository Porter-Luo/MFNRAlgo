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

#include "hw/imgstream/src/utils/guard/TimeGuardGlobals.h"

#include <signal.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <ctime>
#include <string>
#include <thread>

#include "mtkcam-interfaces/utils/debug/Backtrace.h"

#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Dumpstate.h"
#include "ImgS-LinuxTypes.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"

namespace NSCam {
namespace NSImgStream {
namespace timeguard {


/******************************************************************************
 *
 ******************************************************************************/
static bool requestGuardEnabled(
    int forceOnFlag,
    int forceOffFlag,
    bool defaultValueOnUserBuild) {
  enum { MASK = 0x1 };
  if ((MASK & forceOnFlag) != 0)    // manual on
    return true;
  if ((MASK & forceOffFlag) != 0)   // manual off
    return false;

  if ('u' == buildtype())   // user build
    return isGlobalDebugLogEnabled()
            ? true          // user build + root + LOGD enabled (SQC)
            : defaultValueOnUserBuild;

  if ('d' == buildtype())   // userdebug build
    return isMipsInstrumentationEnabled()
            ? defaultValueOnUserBuild  // act like on user load
            : true;

  return false;             // eng build
}

/******************************************************************************
 *
 ******************************************************************************/
GlobalSettings gGlobalSettings;
static std::once_flag gInitGlobalSettingsOnceFlag;
static void initGlobalSettingsOnce() {
  auto& settings = gGlobalSettings;

  settings.forceOnFlag =
      imgs_property_get_int32(TIMEGUARD_FORCE_ON_PROP_NAME,
          settings.forceOnFlag);
  settings.forceOffFlag =
      imgs_property_get_int32(TIMEGUARD_FORCE_OFF_PROP_NAME,
          settings.forceOffFlag);

  settings.requestGuardEnabled =
      requestGuardEnabled(settings.forceOnFlag,
                          settings.forceOffFlag,
                          settings.requestGuardEnabled_UserBuild);

  settings.intervalSec = std::max(
      imgs_property_get_int32(TIMEGUARD_INTERVAL_SEC_PROP_NAME,
          settings.intervalSec),
      1);  // 1 sec at least
  settings.requestAbortMs =
      imgs_property_get_int32(TIMEGUARD_REQUEST_ABORTMS_PROP_NAME,
          settings.requestAbortMs);
  settings.requestWarnMs =
      imgs_property_get_int32(TIMEGUARD_REQUEST_WARNMS_PROP_NAME,
          settings.requestWarnMs);
  settings.abortProcedureMask =
      imgs_property_get_int64(TIMEGUARD_ABORT_PROCEDURE_MASK_PROP_NAME,
          settings.abortProcedureMask);

  MY_LOGI("%s", toString(settings).c_str());
}

void initializeGlobalSettingsOnce() {
  std::call_once(gInitGlobalSettingsOnceFlag, initGlobalSettingsOnce);
}

static void reportImgsysAborting(int64_t mask) {
  MY_LOGI("Imgsys is aborting... "
          "Modify timeout procedure mask: %#" PRIx64 " -> %#" PRIx64 "",
          gGlobalSettings.abortProcedureMask, mask);
  gGlobalSettings.abortProcedureMask = mask;
  gGlobalSettings.isImgsysAborting = true;
}


/******************************************************************************
 *
 ******************************************************************************/
bool checkAbortingSomewhereElse() {
  bool expected = false;  // we don't have to update if true.
  gGlobalSettings.isAbortingSomewhereElse.compare_exchange_strong(expected,
      (isULogGuardTimeoutTriggered()
    || gGlobalSettings.isImgsysAborting));

  return gGlobalSettings.isAbortingSomewhereElse;
}

void stallSinceAbortingSomewhereElse() {
  {
    const size_t stallIntervalMs = 100;
    for (size_t i = 0; i < 100000; i++) {
      MY_LOGW(
          "(%zu ms elapsed) "
          "<ABORTING SOMEWHERE ELSE> "
          "Another aborting processing is slowing down everything. "
          "Thus we won't report an exception to avoid false alarm. "
          "ULogGuard=%d ImgsysAbort=%d",
          (i * stallIntervalMs),
          isULogGuardTimeoutTriggered(),
          gGlobalSettings.isImgsysAborting.load());
      std::this_thread::sleep_for(std::chrono::milliseconds(stallIntervalMs));
    }
  }
}


/******************************************************************************
 *
 ******************************************************************************/
void killThisProcess() {
  {
    // Try SIGTERM firstly to gracefully shutdown process.
    MY_LOGE("raise(SIGTERM)");
    int ret = raise(SIGTERM);
    MY_LOGW_IF(ret, "raise(SIGTERM) returns %d ", ret);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  {
    // SIGKILL can not be caught.
    MY_LOGE("raise(SIGKILL)");
    int ret = raise(SIGKILL);
    MY_LOGW_IF(ret, "raise(SIGKILL) returns %d ", ret);
  }
}


/******************************************************************************
 *
 ******************************************************************************/
void unwindThreadBacktrace(int tid, std::string* bt) {
  NSCam::Utils::Backtrace::unwindThreadBT(tid, bt);
}


};  // namespace timeguard
};  // namespace NSImgStream
};  // namespace NSCam


namespace NSCam {
namespace NSImgStream {
void timeguard_report_imgsys_aborting(int64_t mask) {
  NSCam::NSImgStream::timeguard::reportImgsysAborting(mask);
}
};  // namespace NSImgStream
};  // namespace NSCam
