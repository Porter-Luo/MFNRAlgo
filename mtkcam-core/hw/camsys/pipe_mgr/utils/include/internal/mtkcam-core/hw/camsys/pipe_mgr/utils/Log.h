/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef HW_CAMSYS_PIPE_MGR_UTILS_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_UTILS_LOG_H_
#define HW_CAMSYS_PIPE_MGR_UTILS_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_UTILS_LOG_H_

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-core/utils/Compiler.h>

class DynamicLog {
 public:
  static int32_t determineLevel();
  static int32_t level() {
    return sLevel;
  }

 private:
  static int32_t sLevel;
};  // class DynamicLog

#ifdef LOGE
#undef LOGE
#endif

#ifdef LOGW
#undef LOGW
#endif

#ifdef LOGD
#undef LOGD
#endif

#ifdef LOGV
#undef LOGV
#endif

#define LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)

#define LOGE_P(prefix, fmt, arg...) CAM_ULOGME("[%s] " fmt, prefix, ##arg)
#define LOGW_P(prefix, fmt, arg...) CAM_ULOGMW("[%s] " fmt, prefix, ##arg)
#define LOGD_P(prefix, fmt, arg...) CAM_ULOGMD("[%s] " fmt, prefix, ##arg)
#define LOGV_P(prefix, fmt, arg...) CAM_ULOGMV("[%s] " fmt, prefix, ##arg)

#define LOGW_PTAG(tag, prefix, fmt, arg...)        \
  CAM_ULOGW_TAG(__ULOG_MODULE_ID, tag, "[%s] " fmt, prefix, ##arg)

#define LOGE_IF(cond, fmt, arg...)                 \
  do {                                             \
    if (UNLIKELY(cond)) {                          \
      LOGE(fmt, ##arg);                            \
    }                                              \
  } while (0)

#define LOGW_IF(cond, fmt, arg...)                 \
  do {                                             \
    if (UNLIKELY(cond)) {                          \
      LOGW(fmt, ##arg);                            \
    }                                              \
  } while (0)

#define LOGD_IF(cond, fmt, arg...)                 \
  do {                                             \
    if (UNLIKELY(cond)) {                          \
      LOGD(fmt, ##arg);                            \
    }                                              \
  } while (0)

#define DLOGD(fmt, arg...)                         \
  do {                                             \
    if (UNLIKELY(DynamicLog::level() > 0)) {       \
      LOGD(fmt, ##arg);                            \
    }                                              \
  } while (0)

#define LOGC(...)        \
  do {                   \
    printf(__VA_ARGS__); \
  } while (0)

#define CAM_TRACE_NAME_FMT(cond, fmt, arg...)        \
  char _buf[128] = {0};                              \
  if (UNLIKELY(cond)) {                              \
    [[maybe_unused]] auto ret =                      \
        snprintf(_buf, sizeof(_buf), fmt, ##arg);    \
  }                                                  \
  CAM_TRACE_NAME(_buf);

#endif  // HW_CAMSYS_PIPE_MGR_UTILS_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_UTILS_LOG_H_
