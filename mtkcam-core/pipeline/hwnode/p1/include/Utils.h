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

#ifndef PIPELINE_HWNODE_P1_INCLUDE_UTILS_H_
#define PIPELINE_HWNODE_P1_INCLUDE_UTILS_H_

#define LOG_TAG "MtkCam/P1NodeImp"

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <string>
#include <atomic>
#include <array>

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

#ifndef _CAM_ULOG_DECLARE_MODULE_ID__MOD_P1NODE_H_
#define _CAM_ULOG_DECLARE_MODULE_ID__MOD_P1NODE_H_
CAM_ULOG_DECLARE_MODULE_ID(MOD_P1NODE_BASIC);
#endif

#define likely(exp) (__builtin_expect(!!(exp), true))
#define unlikely(exp) (__builtin_expect(!!(exp), false))

#ifdef  P1_LOG_LEVEL_DEFAULT
#undef  P1_LOG_LEVEL_DEFAULT
#endif
#if (MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 3)
#define P1_LOG_LEVEL_DEFAULT (2)  // for ENG build
#elif(MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2)
#define P1_LOG_LEVEL_DEFAULT (1)  // for USERDEBUG build
#else
#define P1_LOG_LEVEL_DEFAULT (0)  // for USER build
#endif

#undef MY_LOGV
#undef MY_LOGD
#undef MY_LOG_DECKEY
#undef MY_LOGI
#undef MY_LOGW
#undef MY_LOGE
#undef MY_LOGA
#undef MY_LOGF
#undef MY_LOGD_WITH_OPENID
#undef MY_LOGI_WITH_OPENID

//
#undef MY_LOGV_IF
#undef MY_LOGD_IF
#undef MY_LOG_DECKEY_IF
#undef MY_LOGI_IF
#undef MY_LOGW_IF
#undef MY_LOGE_IF
#undef MY_LOGA_IF
#undef MY_LOGF_IF
#undef MY_LOGD_IF_P1
#undef MY_LOGI_IF_P1

//
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOG_CAT(fmt, arg...) \
  CAM_ULOGD(Utils::ULog::MOD_P1NODE_CAT, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOG_DECKEY(fmt, arg...) \
  CAM_ULOGM_DECKEY("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) \
  CAM_ULOGM_ASSERT((1), "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD_WITH_OPENID(fmt, arg...) \
  CAM_ULOGMD("[%s] [Cam::%d] " fmt, __FUNCTION__, mOpenId, ##arg)
#define MY_LOG_DECKEY_WITH_OPENID(fmt, arg...) \
  CAM_ULOGM_DECKEY("[%s] [Cam::%d] " fmt, __FUNCTION__, mOpenId, ##arg)
#define MY_LOGI_WITH_OPENID(fmt, arg...) \
  CAM_ULOGMI("[%s] [Cam::%d] " fmt, __FUNCTION__, mOpenId, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOG_DECKEY_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOG_DECKEY(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if (unlikely(cond)) {     \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if (unlikely(cond)) {     \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF_P1(cond, ...)        \
  do {                                  \
    if ((cond)) {                       \
      MY_LOGD_WITH_OPENID(__VA_ARGS__); \
    }                                   \
  } while (0)
#define MY_LOG_DECKEY_IF_P1(cond, ...)        \
  do {                                  \
    if ((cond)) {                       \
      MY_LOG_DECKEY_WITH_OPENID(__VA_ARGS__); \
    }                                   \
  } while (0)
#define MY_LOGI_IF_P1(cond, ...)        \
  do {                                  \
    if ((cond)) {                       \
      MY_LOGI_WITH_OPENID(__VA_ARGS__); \
    }                                   \
  } while (0)

// scoped log
class P1_S_LOGD {
 public:
  P1_S_LOGD(const char* classname, const char* str)
      : mClassName(classname), mTag(str) {
    if (unlikely(str == nullptr)) {
      mTag = " ";
    }
    if (unlikely(classname == nullptr)) {
      mClassName = " ";
    }
    CAM_ULOGMD("[%s][%s] +", mClassName, mTag);
  }
  P1_S_LOGD(const char* classname, const char* str, const MINT32 OpenId)
      : mClassName(classname), mTag(str), mOpenId(OpenId) {
    if (unlikely(str == nullptr)) {
      mTag = " ";
    }
    if (unlikely(classname == nullptr)) {
      mClassName = " ";
    }
    CAM_ULOGMD("[%s][%s][Cam::%d] +", mClassName, mTag, mOpenId);
  }
  ~P1_S_LOGD() {
    if (mOpenId != -1) {
      CAM_ULOGMD("[%s][%s][Cam::%d] -", mClassName, mTag, mOpenId);
    } else {
      CAM_ULOGMD("[%s][%s] -", mClassName, mTag);
    }
  }

 private:
  const char* mClassName;
  const char* mTag;
  const MINT32 mOpenId = -1;
};

#define P1_S_D() P1_S_LOGD __P1_S_LOGD__(getClassName(), __FUNCTION__)
#define P1_S_CAM_D() \
  P1_S_LOGD __P1_S_LOGD__(getClassName(), __FUNCTION__, mOpenId)

#define BASIC_LOG_LEVEL 0
#define PERFRAME_LOG_LEVEL 1
#define DETAIL_LOG_LEVEL 2

//
#define P1_BASIC_LOGI(...) MY_LOGI(__VA_ARGS__)
#define P1_BASIC_LOGD(level, fmt, arg...) \
  do {                                    \
    if (level >= BASIC_LOG_LEVEL)         \
      MY_LOGD(fmt, ##arg);                \
  } while (0)
#define P1_PERFRAME_LOGD(level, fmt, arg...) \
  do {                                       \
    if (level >= PERFRAME_LOG_LEVEL)         \
      MY_LOGD(fmt, ##arg);                   \
  } while (0)
#define P1_DETAIL_LOGD(level, fmt, arg...) \
  do {                                     \
    if (level >= DETAIL_LOG_LEVEL)         \
      MY_LOGD(fmt, ##arg);                 \
  } while (0)

// systrace tag utility
#define FUNCTION_TRACE() CAM_ULOGM_FUNCLIFE()
#define FUNCTION_TRACE_NAME(name) CAM_ULOGM_TAGLIFE(name)
#define FUNCTION_TRACE_BEGIN(name) CAM_ULOGM_TAG_BEGIN(name)
#define FUNCTION_TRACE_END() CAM_ULOGM_TAG_END()
#define FUNCTION_TRACE_ASYNC_BEGIN(name, cookie) \
  CAM_TRACE_ASYNC_BEGIN(name, cookie)
#define FUNCTION_TRACE_ASYNC_END(name, cookie) CAM_TRACE_ASYNC_END(name, cookie)

#define FUNCTION_TRACE_S_BEGIN(str) \
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(), str)
#define FUNCTION_TRACE_S_END() CAM_ULOGM_DTAG_END()

#define FUNCTION_TRACE_F_BEGIN(fmt, arg...) \
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(), fmt, ##arg)
#define FUNCTION_TRACE_F_END() CAM_ULOGM_DTAG_END()

#define FUNCTION_TRACE_S_LV_BEGIN(lv, str) \
  CAM_ULOGM_DTAG_BEGIN((lv > BASIC_LOG_LEVEL) && CAM_TRACE_ENABLED(), str)
#define FUNCTION_TRACE_S_LV_END() CAM_ULOGM_DTAG_END()

#define FUNCTION_TRACE_F_LV_BEGIN(lv, fmt, arg...)  \
  CAM_ULOGM_DTAG_BEGIN((lv > BASIC_LOG_LEVEL)       \
                      && CAM_TRACE_ENABLED(), fmt, ##arg)
#define FUNCTION_TRACE_F_LV_END() CAM_ULOGM_DTAG_END()

/******************************************************************************
 *
 ******************************************************************************/

#define FUNCTION_TRACE_F_ASYNC_BEGIN(lv, fmt, arg...)               \
  if ((lv > BASIC_LOG_LEVEL) && CAM_TRACE_ENABLED()) {              \
    char buf[256] = {0};                                            \
    if (std::snprintf(buf, sizeof(buf), fmt, ##arg) >= 0) {         \
      CAM_TRACE_ASYNC_BEGIN(buf, 0);                                \
    }                                                               \
  }

#define FUNCTION_TRACE_F_ASYNC_END(lv, fmt, arg...)                 \
  if ((lv > BASIC_LOG_LEVEL) && CAM_TRACE_ENABLED()) {              \
    char buf[256] = {0};                                            \
    if (std::snprintf(buf, sizeof(buf), fmt, ##arg) >= 0) {         \
     CAM_TRACE_ASYNC_END(buf, 0);                                   \
    }                                                               \
  }

/******************************************************************************
 *
 ******************************************************************************/

#define FUNCTION_TRACE_ASYNC_LV_BEGIN(lv, name, cookie) \
  do {                                                  \
    if (lv > BASIC_LOG_LEVEL)                          \
        CAM_TRACE_ASYNC_BEGIN(name, cookie);           \
  } while (0)
#define FUNCTION_TRACE_ASYNC_LV_END(name, cookie)       \
        CAM_TRACE_ASYNC_END(name, cookie)


// Log Serial Number utility
enum LOG_TYPE {
  PRE = 0,
  TRY,
  REQ,
  ENQ,
  EARLY,
  DEQ,
  OUT,
  LOG_TYPE_END
};

class LogSerialNumMgr {
 public:
  uint32_t getLogSerial(const LOG_TYPE tag) {
    return mSerialNumTable[tag].fetch_add(1, std::memory_order_relaxed);
  }
 private:
  /**
   * LogSerialNum is to check whether there is drop log or not
   * exists in P1::PREENQ / P1::TRYENQ / P1::REQ / P1::ENQ / P1::DEQ / P1::OUT
   */
  std::array<std::atomic<uint32_t>, LOG_TYPE_END> mSerialNumTable = {};
};

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam

#endif  // PIPELINE_HWNODE_P1_INCLUDE_UTILS_H_
