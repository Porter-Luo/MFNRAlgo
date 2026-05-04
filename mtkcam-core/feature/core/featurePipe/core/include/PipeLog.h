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
#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_PIPELOG_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_PIPELOG_H_

#ifndef PIPE_MODULE_TAG
#error "Must define PIPE_MODULE_TAG before include PipeLog.h"
#endif
#ifndef PIPE_CLASS_TAG
#error "Must define PIPE_CLASS_TAG before include PipeLog.h"
#endif
// #ifndef PIPE_ULOG_TAG
//    #warning "Not define PIPE_ULOG_TAG before include PipeLog.h"
// #endif

#undef LOG_TAG
#define LOG_TAG PIPE_MODULE_TAG "/" PIPE_CLASS_TAG

#undef FF_LOG
#undef FP_LOG

// ==================== BEGIN HOST_BUILD CONTROL ===================
#ifdef HOST_BUILD
// ==================== BEGIN HOST BUILD ===================
#define CAM_ULOG_DECLARE_MODULE_ID(...)
#include <cstdio>
#define FF_LOG(lv, fmt, arg...) printf(#lv " " fmt "\n", arg)
#define FP_LOG(lv, fmt, arg...) FF_LOG(fmt, arg)
// ==================== END HOST_BUILD ===================
#else
// ==================== BEGIN CLIENT BUILD ===================
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#ifdef PIPE_ULOG_TAG
#define FF_LOG(lv, arg...) CAM_ULOG##lv(PIPE_ULOG_TAG, arg)
#else  // PIPE_ULOG_TAG
#define FF_LOG(lv, arg...) CAM_ULOGM##lv(arg)
#endif  // PIPE_ULOG_TAG

#define FP_LOG(lv, fmt, ...) FF_LOG(lv, "[%s]" fmt, __FUNCTION__, ##__VA_ARGS__)
// ==================== END CLIENT BUILD ===================
#endif  // HOST_BUILD
// ==================== END HOST_BUILD CONTROL ===================

#define MAKE_PRINTER_LV(lv)                                               \
[](const char* name = __builtin_FUNCTION()) {                             \
  return [name](const char* str) { FF_LOG(lv, "[%s]%s", name, str); };    \
}

#define MAKE_PRINTER_V MAKE_PRINTER_LV(V)
#define MAKE_PRINTER_D MAKE_PRINTER_LV(D)
#define MAKE_PRINTER_DC MAKE_PRINTER_LV(_DECKEY)
#define MAKE_PRINTER_I MAKE_PRINTER_LV(I)
#define MAKE_PRINTER_W MAKE_PRINTER_LV(W)
#define MAKE_PRINTER_E MAKE_PRINTER_LV(E)

#undef FS_LOG
#define FS_LOG(lv, s, fmt, arg...)                                            \
  CAM_ULOGM##lv("[%s] %s:" fmt, __FUNCTION__, ::NSCam::Feature::getLogStr(s), \
                ##arg)

#undef FP_DO
#define FP_DO(cmd) \
  do {             \
    cmd;           \
  } while (0)

#undef FP_DO_IF
#define FP_DO_IF(cmd) \
  do {                \
    cmd               \
  } while (0)

#undef MY_LOGV
#undef MY_LOGD
#undef MY_LOGDC
#undef MY_LOGI
#undef MY_LOGW
#undef MY_LOGE
#undef MY_LOGA
#undef MY_LOGF
#undef MY_TRACE
#undef MY_LOGV_IF
#undef MY_LOGD_IF
#undef MY_LOGDC_IF
#undef MY_LOGI_IF
#undef MY_LOGW_IF
#undef MY_LOGE_IF
#undef MY_LOGA_IF
#undef MY_LOGF_IF
#undef MY_LOGIDC_IF
#undef MY_TRACE_IF
#undef MY_N_LOGV
#undef MY_N_LOGD
#undef MY_N_LOGI
#undef MY_N_LOGW
#undef MY_N_LOGE
#undef MY_N_LOGA

#define MAKE_MY_LOGD() [](const char* str) { };

#define MY_LOGV(fmt, arg...) FP_DO(FP_LOG(V, fmt, ##arg))
#define MY_LOGD(fmt, arg...) FP_DO(FP_LOG(D, fmt, ##arg))
#define MY_LOGDC(fmt, arg...) FP_DO(FP_LOG(_DECKEY, fmt, ##arg))
#define MY_LOGI(fmt, arg...) FP_DO(FP_LOG(I, fmt, ##arg))
#define MY_LOGW(fmt, arg...) FP_DO(FP_LOG(W, fmt, ##arg))
#define MY_LOGE(fmt, arg...) FP_DO(FP_LOG(E, fmt, ##arg))
#define MY_LOGA(tag, cond, fmt, arg...) \
        FP_DO(CAM_ULOG_ASSERT(tag, cond, fmt, ##arg))
#define MY_LOGF(fmt, arg...) FP_DO(FP_LOG(_FATAL, fmt, ##arg))
#define MY_TRACE(fmt, arg...) FP_DO(FP_LOG(D, fmt, ##arg))
#define MY_LOGV_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(V, fmt, ##arg))
#define MY_LOGD_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(D, fmt, ##arg))
#define MY_LOGDC_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(_DECKEY, fmt, ##arg))
#define MY_LOGI_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(I, fmt, ##arg))
#define MY_LOGW_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(W, fmt, ##arg))
#define MY_LOGE_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(E, fmt, ##arg))
#define MY_LOGA_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(_ASSERT, fmt, ##arg))
#define MY_LOGF_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(_FATAL, fmt, ##arg))
#define MY_LOGIDC_IF(c, fmt, arg...) \
        do {                         \
          if (c) {                   \
            MY_LOGI(fmt, ##arg);     \
          } else {                   \
            MY_LOGDC(fmt, ##arg);    \
          }                          \
        } while (0)
#define MY_TRACE_IF(c, fmt, arg...) FP_DO(if (c) FP_LOG(D, fmt, ##arg))

#define MY_S_LOGV(s, fmt, arg...) FP_DO(FS_LOG(V, s, fmt, ##arg))
#define MY_S_LOGD(s, fmt, arg...) FP_DO(FS_LOG(D, s, fmt, ##arg))
#define MY_S_LOGDC(s, fmt, arg...) FP_DO(FS_LOG(_DECKEY, s, fmt, ##arg))
#define MY_S_LOGI(s, fmt, arg...) FP_DO(FS_LOG(I, s, fmt, ##arg))
#define MY_S_LOGW(s, fmt, arg...) FP_DO(FS_LOG(W, s, fmt, ##arg))
#define MY_S_LOGE(s, fmt, arg...) FP_DO(FS_LOG(E, s, fmt, ##arg))
#define MY_S_LOGA(s, fmt, arg...) FP_DO(FS_LOG(A, s, fmt, ##arg))
#define MY_S_LOGF(s, fmt, arg...) FP_DO(FS_LOG(_FATAL, s, fmt, ##arg))
#define MY_S_LOGV_IF(c, s, fmt, arg...) FP_DO(if (c) FS_LOG(V, s, fmt, ##arg))
#define MY_S_LOGD_IF(c, s, fmt, arg...) FP_DO(if (c) FS_LOG(D, s, fmt, ##arg))
#define MY_S_LOGDC_IF(c, s, fmt, arg...) \
          FP_DO(if (c) FS_LOG(_DECKEY, s, fmt, ##arg))
#define MY_S_LOGI_IF(c, s, fmt, arg...) FP_DO(if (c) FS_LOG(I, s, fmt, ##arg))
#define MY_S_LOGW_IF(c, s, fmt, arg...) FP_DO(if (c) FS_LOG(W, s, fmt, ##arg))
#define MY_S_LOGE_IF(c, s, fmt, arg...) FP_DO(if (c) FS_LOG(E, s, fmt, ##arg))
#define MY_S_LOGF_IF(c, s, fmt, arg...) \
          FP_DO(if (c) FS_LOG(_FATAL, s, fmt, ##arg))

#define MY_S_TRACE(s, fmt, arg...) FP_DO(FS_LOG(D, s, fmt, ##arg))

#define MY_N_LOGV(n, fmt, arg...) FP_DO(FP_LOG(V, "[%s]" fmt, n, ##arg))
#define MY_N_LOGD(n, fmt, arg...) FP_DO(FP_LOG(D, "[%s]" fmt, n, ##arg))
#define MY_N_LOGI(n, fmt, arg...) FP_DO(FP_LOG(I, "[%s]" fmt, n, ##arg))
#define MY_N_LOGW(n, fmt, arg...) FP_DO(FP_LOG(W, "[%s]" fmt, n, ##arg))
#define MY_N_LOGE(n, fmt, arg...) FP_DO(FP_LOG(E, "[%s]" fmt, n, ##arg))
#define MY_N_LOGA(n, fmt, arg...) FP_DO(FP_LOG(A, "[%s]" fmt, n, ##arg))

#define MY_SN_LOGV(s, n, fmt, arg...) MY_S_LOGV(s, "[%s]" fmt, n, ##arg)
#define MY_SN_LOGD(s, n, fmt, arg...) MY_S_LOGD(s, "[%s]" fmt, n, ##arg)
#define MY_SN_LOGDC(s, n, fmt, arg...) MY_S_LOGDC(s, "[%s]" fmt, n, ##arg)
#define MY_SN_LOGI(s, n, fmt, arg...) MY_S_LOGI(s, "[%s]" fmt, n, ##arg)
#define MY_SN_LOGW(s, n, fmt, arg...) MY_S_LOGW(s, "[%s]" fmt, n, ##arg)
#define MY_SN_LOGE(s, n, fmt, arg...) MY_S_LOGE(s, "[%s]" fmt, n, ##arg)
#define MY_SN_LOGA(s, n, fmt, arg...) MY_S_LOGA(s, "[%s]" fmt, n, ##arg)

#define SAFE_LOG_SIZE 900
#define SAFE_LOG(lv, str, len)                          \
  do {                                                  \
    if (len >= SAFE_LOG_SIZE) {                         \
      const char* strLog = str;                         \
      char* strSafe = new char[len + 1];                \
      memcpy(strSafe, strLog, len + 1);                 \
      for (MUINT i = 0; i <= len; i += SAFE_LOG_SIZE) { \
        if ((i + SAFE_LOG_SIZE) > len) {                \
          MY_LOG##lv("%s", strSafe + i);                \
        } else {                                        \
          char tmpChar = strSafe[i + SAFE_LOG_SIZE];    \
          strSafe[i + SAFE_LOG_SIZE] = '\0';            \
          MY_LOG##lv("%s", strSafe + i);                \
          strSafe[i + SAFE_LOG_SIZE] = tmpChar;         \
        }                                               \
      }                                                 \
      delete[] strSafe;                                 \
    } else {                                            \
      MY_LOG##lv("%s", str);                            \
    }                                                   \
  } while (0)
#define MY_SAFE_LOGD(str, len) FP_DO(SAFE_LOG(D, str, len))

// redefine TRACE_FUNC according to PIPE_TRACE value
#undef TRACE_FUNC_ENTER
#undef TRACE_FUNC_EXIT
#undef TRACE_FUNC
#undef TRACE_N_FUNC_ENTER
#undef TRACE_N_FUNC_EXIT
#undef TRACE_N_FUNC
#if defined(PIPE_TRACE) && (PIPE_TRACE != 0)
#define TRACE_FUNC_ENTER() MY_TRACE("+")
#define TRACE_FUNC_EXIT() MY_TRACE("-")
#define TRACE_FUNC(fmt, arg...) MY_TRACE(fmt, ##arg)
#define TRACE_N_FUNC_ENTER(n) MY_TRACE("(%s)+", n)
#define TRACE_N_FUNC_EXIT(n) MY_TRACE("(%s)-", n)
#define TRACE_N_FUNC(n, f, arg...) MY_TRACE("(%s)" f, n, ##arg)
#else
#define TRACE_FUNC_ENTER()
#define TRACE_FUNC_EXIT()
#define TRACE_FUNC(fmt, arg...)
#define TRACE_N_FUNC_ENTER(n)
#define TRACE_N_FUNC_EXIT(n)
#define TRACE_N_FUNC(n, f, arg...)
#endif

#undef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_PIPELOG_H_
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_PIPELOG_H_
