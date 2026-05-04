/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_MFNR_MFLLLOG_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_MFNR_MFLLLOG_H_

#include "MfllDefs.h"
#include "MfllProperty.h"

#include <string>

#if MFLL_USING_ALOG
#error "MFLL is not support ALOG now"
#else
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_LIB_MFNR);
#define __LOGV CAM_ULOGMV
#define __LOGD CAM_ULOGMD
#define __LOGI CAM_ULOGMI
#define __LOGW CAM_ULOGMW
#define __LOGE CAM_ULOGME
#define __LOGF CAM_ULOGM_FATAL
#endif

#ifndef MFLL_LOG_KEYWORD
#define MFLL_LOG_KEYWORD "{Mfll}"  // Original name!
#endif

/* log level condition, where MfllProperty::getDebugLevel is a static inline,
 * cheap. */
#define mfllLogCond(level) \
  __builtin_expect(mfll::MfllProperty::getDebugLevel() >= level, false)

#if MFLL_LOG
#include <mtkcam-interfaces/utils/debug/Backtrace.h>
#define mfllTraceCall() CAM_ULOGM_FUNCLIFE()
#define mfllTraceName(name) CAM_ULOGM_TAGLIFE(name)
#define mfllTraceBegin(name) CAM_ULOGM_TAG_BEGIN(name)
#define mfllTraceEnd() CAM_ULOGM_TAG_END()
#define mfllTraceAsyncBegin(name, cookie) CAM_TRACE_ASYNC_BEGIN(name, cookie)
#define mfllTraceAsyncEnd(name, cookie) CAM_TRACE_ASYNC_END(name, cookie)

#define mfllLogV(fmt, arg...)                                      \
  do {                                                             \
    __LOGV(MFLL_LOG_KEYWORD"[%s] " fmt "\n", __FUNCTION__, ##arg); \
  } while (0)
#define mfllLogD(fmt, arg...)                                      \
  do {                                                             \
    __LOGD(MFLL_LOG_KEYWORD"[%s] " fmt "\n", __FUNCTION__, ##arg); \
  } while (0)
#define mfllLogI(fmt, arg...)                                      \
  do {                                                             \
    __LOGI(MFLL_LOG_KEYWORD"[%s] " fmt "\n", __FUNCTION__, ##arg); \
  } while (0)
#define mfllLogW(fmt, arg...)                                                 \
  do {                                                                        \
    __LOGW(MFLL_LOG_KEYWORD"[%s] " "warning:" fmt "\n", __FUNCTION__, ##arg); \
  } while (0)
#define mfllLogE(fmt, arg...)                                  \
  do {                                                         \
    __LOGE(MFLL_LOG_KEYWORD"[%s] " "@@@ error @@@:" fmt "\n",  \
      __FUNCTION__, ##arg); \
  } while (0)
#define mfllLogF(fmt, arg...)                                  \
  do {                                                         \
    __LOGF(MFLL_LOG_KEYWORD"[%s] " "@@@ fatal @@@:" fmt "\n",  \
      __FUNCTION__, ##arg); \
  } while (0)
#define mfllFunctionIn()               \
  do {                                 \
    mfllLogD3("[+]");                  \
  } while (0)
#define mfllFunctionInInt(x)           \
  do {                                 \
    mfllLogD3("[+] :%d", x);           \
  } while (0)
#define mfllFunctionOut()              \
  do {                                 \
    mfllLogD3("[-]");                  \
  } while (0)
#define mfllDumpStack(x)                                                 \
  do {                                                                   \
    std::string callstack;                                               \
    NSCam::Utils::Backtrace::unwindCurThreadBT(&callstack);              \
    mfllLogD("%s/%s: %s", LOG_TAG, MFLL_LOG_KEYWORD, callstack.c_str()); \
  } while (0)

/* log level */
#define mfllLogD2(...)       \
  do {                       \
    if (mfllLogCond(2))      \
      mfllLogD(__VA_ARGS__); \
  } while (0)
#define mfllLogD3(...)       \
  do {                       \
    if (mfllLogCond(3))      \
      mfllLogD(__VA_ARGS__); \
  } while (0)
#define mfllLogD4(...)       \
  do {                       \
    if (mfllLogCond(4))      \
      mfllLogD(__VA_ARGS__); \
  } while (0)

#else
#define mfllTraceCall()
#define mfllTraceName(name)
#define mfllTraceBegin(name)
#define mfllTraceEnd()
#define mfllTraceAsyncBegin(name, cookie)
#define mfllTraceAsyncEnd(name, cookie)

#define mfllLogV(fmt, arg...)
#define mfllLogD(fmt, arg...)
#define mfllLogI(fmt, arg...)
#define mfllLogW(fmt, arg...)
#define mfllLogE(fmt, arg...)
#define mfllLogF(fmt, arg...)
#define mfllFunctionIn()
#define mfllFunctionInInt(x)
#define mfllFunctionOut()
#define mfllDumpStack(x)

/* log level */
#define mfllLogD2(...) \
  do {                 \
  } while (0)
#define mfllLogD3(...) \
  do {                 \
  } while (0)
#define mfllLogD4(...) \
  do {                 \
  } while (0)
#endif

#define mfllAutoLog(x) MfllAutoLog _____l(x)
#define mfllAutoLogFunc() MfllAutoLog _____l(__FUNCTION__)
#define mfllAutoTrace(x)
#define mfllAutoTraceFunc() mfllTraceCall()

namespace mfll {

struct MfllAutoLog final {
  const char* txt;
  explicit MfllAutoLog(const char* t) noexcept : txt(nullptr) {
    mfllLogD3("%s +", t);
    txt = t;
  }
  ~MfllAutoLog() { mfllLogD3("%s -", this->txt); }
};
}  // namespace mfll

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_MFNR_MFLLLOG_H_
