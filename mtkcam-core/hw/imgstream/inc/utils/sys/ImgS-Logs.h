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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_IMGS_LOGS_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_IMGS_LOGS_H_

#include <time.h>

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"

#include "ImgS-Compiler.h"


namespace NSCam {
namespace NSImgStream {
struct PrintfPrinter final : public NSCam::IPrinter {
  static constexpr size_t LOG_BUFFER_MAX = 1024;
  PrintfPrinter() {}
  inline void printFormatLine(const char* format, ...) override
      __attribute__((format(printf, 2, 3))) {
    char buffer[LOG_BUFFER_MAX];
    va_list args;
    va_start(args, format);
    int n = ::vsnprintf(buffer, sizeof(buffer), format, args);
    if (n < 0) {
      buffer[0] = '\0';
    }
    va_end(args);
    buffer[LOG_BUFFER_MAX - 1] = '\0';
    printf("%s\n", buffer);
  }
  inline void printLine(const char* string = "") override {
    printf("%s\n", string);
  }
};
};  // namespace NSImgStream
};  // namespace NSCam


////////////////////////////////////////////////////////////////////////////////
//  Base Log Functions                                                        //
////////////////////////////////////////////////////////////////////////////////
#ifdef MTKCAM_NO_ULOG

#include <errno.h>
#include <string.h>
#include <unistd.h>

#define _LogPrinter_(...)  NSCam::NSImgStream::PrintfPrinter()

#define LDVT_LOG(loglevel, fmt, arg...)                                       \
  do {                                                                        \
    struct timespec ts;                                                       \
    clock_gettime(CLOCK_MONOTONIC, &ts);                                      \
    printf("%s.%ld %5d %c " LOG_TAG ": " fmt " (%s){#%d:%s}\n",               \
            std::to_string(ts.tv_sec).c_str(), ts.tv_nsec,                    \
            gettid(), loglevel, ##arg, __func__, __LINE__, __FILE__);         \
  } while (0)

#define IMGS_LOGV(...) LDVT_LOG('V', __VA_ARGS__)
#define IMGS_LOGD(...) LDVT_LOG('D', __VA_ARGS__)
#define IMGS_LOGK(...) LDVT_LOG('K', __VA_ARGS__)
#define IMGS_LOGI(...) LDVT_LOG('I', __VA_ARGS__)
#define IMGS_LOGW(...) LDVT_LOG('W', __VA_ARGS__)
#define IMGS_LOGE(...) LDVT_LOG('E', __VA_ARGS__)
#define IMGS_LOGF(...) LDVT_LOG('F', __VA_ARGS__)


#else   // MTKCAM_NO_ULOG //////////////////////////////////////////////////////

#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_DRV_DIP);
#define MY_ULOG_MODULE_ID NSCam::Utils::ULog::MOD_DRV_DIP

template <class T1>
static inline
auto __LogPrinter_(T1 level, const char* prefix, const char* logtag = LOG_TAG) {
  return NSCam::Utils::ULog::ULogPrinter(
      __ULOG_MODULE_ID, logtag, level, prefix);
}
#define _LogPrinter_(level, args...)                                          \
  __LogPrinter_(NSCam::Utils::ULog::DetailsType::DETAILS_##level, ##args)

#define IMGS_LOGV CAM_ULOGMV
#define IMGS_LOGD CAM_ULOGMD
#define IMGS_LOGK CAM_ULOGM_DECKEY
#define IMGS_LOGI CAM_ULOGMI
#define IMGS_LOGW CAM_ULOGMW
#define IMGS_LOGE CAM_ULOGME
#define IMGS_LOGF CAM_ULOGM_FATAL

#endif  // MTKCAM_NO_ULOG //////////////////////////////////////////////////////


#define LogPrinterV(...) _LogPrinter_(VERBOSE, __VA_ARGS__)
#define LogPrinterD(...) _LogPrinter_(DEBUG, __VA_ARGS__)
#define LogPrinterK(...) _LogPrinter_(DECISION_KEY, __VA_ARGS__)
#define LogPrinterI(...) _LogPrinter_(INFO, __VA_ARGS__)
#define LogPrinterW(...) _LogPrinter_(WARNING, __VA_ARGS__)
#define LogPrinterE(...) _LogPrinter_(ERROR, __VA_ARGS__)


/**
 * Build Type
 *  'e': "eng"
 *  'd': "userdebug"
 *  'u': "user"
 */
static inline char buildtype() {
  static char type = []() {
    char value[92] = {0};  // PROP_VALUE_MAX = 92
    NSCam::Utils::Properties::property_get(
        "ro.vendor.build.type", value, "userdebug");
    if (0 == strcmp(value, "eng"))        return 'e';
    if (0 == strcmp(value, "userdebug"))  return 'd';
    return 'u';
  }();
  return type;
}


#if MTKCAM_NO_ULOG
static const bool kIsDebugULogEnabled = true;
#else
static const bool kIsDebugULogEnabled =
  NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(
      MY_ULOG_MODULE_ID,
      NSCam::Utils::ULog::DETAILS_DEBUG);
#endif

static const int32_t kCameraLoglevel =
  NSCam::Utils::Properties::property_get_int32(
      "persist.vendor.mtk.camera.log_level", -1);

static inline bool isMipsInstrumentationEnabled() {
  // return true if the 'debug' log level is disabled.
  return (!kIsDebugULogEnabled)
      || (kCameraLoglevel != -1 && kCameraLoglevel <= 2);
}

static inline bool isGlobalDebugLogEnabled() {
  // return true if the 'debug' log level is enabled.
  return (kIsDebugULogEnabled)
      || (kCameraLoglevel != -1 && kCameraLoglevel >= 3);
}


/**
 *             [default] [manual]
 * [user]          1       0,1 (root)
 * [userdebug]     1       0,1
 * [eng]           0       0,1
 */
static inline bool isWatchdogEnabled() {
  static bool isWatchDogEnabled =
    NSCam::Utils::Properties::property_get_bool(
        "persist.vendor.camera.imgstream.watchdog", 0);
  return (!isMipsInstrumentationEnabled() && 'd' == buildtype())
      || (!isMipsInstrumentationEnabled() && 'u' == buildtype())
      || isWatchDogEnabled;  // manual
}


#define DISPATCH_KEY_P2 "Camera_Driver_P2"
#ifdef MTKCAM_NO_ULOG
#define MAKE_WATCHDOG(...) nullptr
#else
#define MAKE_WATCHDOG(_abortMs, _crdispatch, _fmt, _args...) \
  (!isWatchdogEnabled() ? nullptr \
    : CAM_ULOG_TIMEBOMB_VERBOSE_CREATE( \
          MY_ULOG_MODULE_ID, _crdispatch, \
          1000, _abortMs, 80000, _fmt, ##_args))
#endif


static inline bool isULogGuardTimeoutTriggered() {
#if MTKCAM_NO_ULOG
  return false;
#else
  return NSCam::Utils::ULog::isULogGuardTimeoutTriggered();
#endif
}


namespace NSCam {
namespace NSImgStream {


/**
 * TimeProfiler is used for profiling time duration.
 *
 * elapsedTime() returns the elapsed time duration
 * since this object is constructed.
 *
 * The profiling function is disabled when doing mips instrumentation
 * or at user load, except the argument 'forceEnable' is true.
 */
struct TimeProfiler {
 private:
  const bool mEnabled;
  std::chrono::steady_clock::time_point mStartTime;

 public:
  explicit TimeProfiler(bool forceEnable = false)
      : mEnabled(forceEnable || !isMipsInstrumentationEnabled()) {
    if (cc_unlikely(mEnabled)) {
      mStartTime = std::chrono::steady_clock::now();
    }
  }

  auto elapsedTime() const -> std::chrono::nanoseconds::rep {
    if (cc_unlikely(mEnabled)) {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - mStartTime).count();
    }
    return 0;
  }
};


struct CpuTimeProfiler {
 private:
  const bool mEnabled;
  struct timespec mStartTime{};

 public:
  explicit CpuTimeProfiler(bool forceEnable = false)
      : mEnabled(forceEnable || !isMipsInstrumentationEnabled()) {
    if (cc_unlikely(mEnabled)) {
      clock_gettime(CLOCK_THREAD_CPUTIME_ID, &mStartTime);
    }
  }

  auto elapsedTime() const -> int64_t {
    if (cc_unlikely(mEnabled)) {
      struct timespec ts;
      clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
      int64_t delta = (ts.tv_sec - mStartTime.tv_sec) * 1000000000LL +
              (ts.tv_nsec - mStartTime.tv_nsec);
      return delta;
    }
    return 0;
  }
};


/**
 * SCOPED_CALLBACK lives from its location until the end of its enclosing scope,
 * performing callbacks at constructor and destructor.
 *
 *   SCOPED_CALLBACK([](char where) {
 *     // do something you want.
 *   });
 */
#define _SCOPED_CALLBACK2(x, y) x ## y
#define _SCOPED_CALLBACK1(x, y) _SCOPED_CALLBACK2(x, y)
#define SCOPED_CALLBACK \
    NSCam::NSImgStream::ScopedCallback _SCOPED_CALLBACK1(__scopedCb, __LINE__)

struct ScopedCallback {
  using T = std::function<void(char where)>;
  const T mCb;
  static inline void doNothing(char) {}
  explicit  inline ScopedCallback(T cb) : mCb(cb ? cb : doNothing) { mCb('+'); }
            inline ~ScopedCallback() { mCb('-'); }
};
};  // namespace NSImgStream
};  // namespace NSCam


#endif  // HW_IMGSTREAM_INC_UTILS_SYS_IMGS_LOGS_H_
