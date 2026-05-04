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

#ifndef HW_IMGSTREAM_INC_UTILS_SYS_IMGS_TRACE_H_
#define HW_IMGSTREAM_INC_UTILS_SYS_IMGS_TRACE_H_

#include <iomanip>
#include <sstream>
#include <string>

#include "mtkcam-interfaces/utils/std/Trace.h"

#include "ImgS-Compiler.h"


/******************************************************************************
 *
 ******************************************************************************/
/**
 * V: verbose trace
 * D: debug trace
 * I: information trace. Intend to be on by default.
 *
 * bits  3 ~ 0 (0x00000000-0000000f): misc.
 * bits  7 ~ 4 (0x00000000-000000f0): init / uninit
 * bits 11 ~ 8 (0x00000000-00000f00): enque request
 * bits 15 ~12 (0x00000000-0000f000): callbacks (for request/frame done)
 * bits 27 ~16 (0x00000000-0fff0000):
 * bits 29 ~28 (0x00000000-30000000): fd early map
 * bits 32 ~62 (0x7fffffff-00000000):
 * bits 63 ~63 (0x80000000-00000000): reserved
 *
 * For example, the following command is used to enable only the I-level traces.
 * adb shell setprop persist.vendor.camera.imgstream.tracebits 0x50001111
 */
#define IMGSTRACE_TAG_I                                             (1ULL << 0)
#define IMGSTRACE_TAG_D                                             (1ULL << 1)
#define IMGSTRACE_TAG_V                                             (1ULL << 2)

#define IMGSTRACE_TAG_I_INIT                                        (1ULL << 4)
#define IMGSTRACE_TAG_D_INIT                                        (1ULL << 5)
#define IMGSTRACE_TAG_V_INIT                                        (1ULL << 6)

#define IMGSTRACE_TAG_I_ENQ                                         (1ULL << 8)
#define IMGSTRACE_TAG_D_ENQ                                         (1ULL << 9)
#define IMGSTRACE_TAG_V_ENQ                                         (1ULL << 10)

#define IMGSTRACE_TAG_I_CB                                          (1ULL << 12)
#define IMGSTRACE_TAG_D_CB                                          (1ULL << 13)
#define IMGSTRACE_TAG_V_CB                                          (1ULL << 14)

#define IMGSTRACE_TAG_I_FDMAP                                       (1ULL << 28)
#define IMGSTRACE_TAG_D_FDMAP                                       (1ULL << 29)

#define IMGSTRACE_TAG_DQEVENT                                       (1ULL << 32)
#define IMGSTRACE_TAG_ImgStreamMgr_InFlightRequests                 (1ULL << 33)
#define IMGSTRACE_TAG_V4L2BufferMonitor_BufInQ                      (1ULL << 34)
#define IMGSTRACE_TAG_V4L2BufferMonitor_BufIndex                    (1ULL << 35)
#define IMGSTRACE_TAG_P2DrvEP_FdObserverCount                       (1ULL << 36)
#define IMGSTRACE_TAG_P2DrvEP_FdObserver                            (1ULL << 37)

/******************************************************************************
 *
 ******************************************************************************/
extern uint64_t imgstream_enabled_tracebits;
uint64_t get_imgstream_enabled_tracebits();

static inline bool imgs_trace_is_enabled(uint64_t tracetag) {
  return cc_unlikely(
            (get_imgstream_enabled_tracebits() & tracetag)
          && CAM_TRACE_ENABLED());
}

#define _IMGS_TRACE_BEGIN(tracetag, name)                                     \
        if (imgs_trace_is_enabled(tracetag)) {                                \
          CAM_TRACE_BEGIN(name);                                              \
        }

#define _IMGS_TRACE_END(tracetag)                                             \
        if (imgs_trace_is_enabled(tracetag)) {                                \
          CAM_TRACE_END();                                                    \
        }

#define _IMGS_TRACE_ASYNC_BEGIN(tracetag, name, cookie)                       \
        if (imgs_trace_is_enabled(tracetag)) {                                \
          CAM_TRACE_ASYNC_BEGIN(name, cookie);                                \
        }

#define _IMGS_TRACE_ASYNC_END(tracetag, name, cookie)                         \
        if (imgs_trace_is_enabled(tracetag)) {                                \
          CAM_TRACE_ASYNC_END(name, cookie);                                  \
        }

#define _IMGS_TRACE_INT(tracetag, ...)                                        \
        if (imgs_trace_is_enabled(tracetag)) {                                \
          CAM_TRACE_INT(__VA_ARGS__);                                         \
        }

#define __IMGS_PASTE(x, y) x ## y
#define _IMGS_PASTE(x, y) __IMGS_PASTE(x, y)
#define _IMGS_TRACE_NAME(tracebits, name) \
        ImgSScopedTrace<tracebits> _IMGS_PASTE(___tracer, __LINE__)(name)
#define _IMGS_TRACE_WHEN_SCOPE_END(tracebits) \
        ImgSScopedTrace<tracebits> _IMGS_PASTE(___tracer, __LINE__)

#define _IMGS_TRACE_CALL(tracebits) _IMGS_TRACE_NAME(tracebits, __FUNCTION__)

template <uint64_t tracebits>
struct ImgSScopedTrace {
  explicit inline ImgSScopedTrace(const char* name) {
    _IMGS_TRACE_BEGIN(tracebits, name);
  }
  inline ImgSScopedTrace() {}  // No BEGIN trace
  inline ~ImgSScopedTrace() {
    _IMGS_TRACE_END(tracebits);
  }
};


/******************************************************************************
 *
 ******************************************************************************/
#define _IMGS_TRACE_STRING_(...)              \
    static_cast<const std::ostringstream&>(   \
        std::ostringstream() << __VA_ARGS__).str()

#define _IMGS_TRACE_STL_OSS_STRING(tracetag, _MY_CALL_TRACE_, ...)          \
        if (imgs_trace_is_enabled(tracetag)) {                              \
          std::string str(_IMGS_TRACE_STRING_(__VA_ARGS__));                \
          const char* _name_ = str.c_str();                                 \
          _MY_CALL_TRACE_;                                                  \
        }

#define IMGS_TRACE_NAME_LENGTH 128
#define _IMGS_TRACE_FORMAT_CSTRING(tracetag, _MY_CALL_TRACE_, ...)          \
        if (imgs_trace_is_enabled(tracetag)) {                              \
          char _name_[IMGS_TRACE_NAME_LENGTH];                              \
          int n = snprintf(_name_, sizeof(_name_), __VA_ARGS__);            \
          if (cc_unlikely(n < 0 || n >= sizeof(_name_))) {                  \
            n = 0;                                                          \
          }                                                                 \
          _name_[n] = '\0';                                                 \
          _MY_CALL_TRACE_;                                                  \
        }


/******************************************************************************
 * Scoped Traces
 ******************************************************************************/
#define IMGS_TRACE_CALL(tag)                                                \
        _IMGS_TRACE_CALL(IMGSTRACE_TAG_##tag)

#define IMGS_TRACE_NAME(tag, name)                                          \
        _IMGS_TRACE_BEGIN(IMGSTRACE_TAG_##tag, name);                       \
        _IMGS_TRACE_WHEN_SCOPE_END(IMGSTRACE_TAG_##tag)

#define IMGS_TRACE_SS(tag, stringstream)                                    \
        _IMGS_TRACE_STL_OSS_STRING(IMGSTRACE_TAG_##tag,                     \
                                  CAM_TRACE_BEGIN(_name_),                  \
                                  stringstream);                            \
        _IMGS_TRACE_WHEN_SCOPE_END(IMGSTRACE_TAG_##tag)

#define IMGS_TRACE_FMT_NAME(tag, fmt...)                                    \
        _IMGS_TRACE_FORMAT_CSTRING(IMGSTRACE_TAG_##tag,                     \
                                  CAM_TRACE_BEGIN(_name_),                  \
                                  ##fmt);                                   \
        _IMGS_TRACE_WHEN_SCOPE_END(IMGSTRACE_TAG_##tag)

/******************************************************************************
 * Non Scoped Traces
 ******************************************************************************/
#define IMGS_TRACE_FMT_ASYNC_BEGIN(tag, cookie, fmt...)                     \
        _IMGS_TRACE_FORMAT_CSTRING(IMGSTRACE_TAG_##tag,                     \
                                  CAM_TRACE_ASYNC_BEGIN(_name_, cookie),    \
                                  ##fmt);                                   \

#define IMGS_TRACE_FMT_ASYNC_END(tag, cookie, fmt...)                       \
        _IMGS_TRACE_FORMAT_CSTRING(IMGSTRACE_TAG_##tag,                     \
                                  CAM_TRACE_ASYNC_END(_name_, cookie),      \
                                  ##fmt);                                   \

#define IMGS_TRACE_ASYNC_BEGIN(tag, cookie, name)                           \
        _IMGS_TRACE_ASYNC_BEGIN(IMGSTRACE_TAG_##tag,                        \
        name, cookie)

#define IMGS_TRACE_ASYNC_END(tag, cookie, name)                             \
        _IMGS_TRACE_ASYNC_END(IMGSTRACE_TAG_##tag,                          \
        name, cookie)

#define IMGS_TRACE_INT(tag, name, value)                                    \
        _IMGS_TRACE_INT(IMGSTRACE_TAG_##tag,                                \
        name, value)

#endif  // HW_IMGSTREAM_INC_UTILS_SYS_IMGS_TRACE_H_
