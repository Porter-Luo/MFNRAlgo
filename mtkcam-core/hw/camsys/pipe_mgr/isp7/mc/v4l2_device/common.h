/* Copyright 2016 The Chromium OS Authors. All rights reserved.
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_MC_V4L2_DEVICE_COMMON_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_MC_V4L2_DEVICE_COMMON_H_

#ifndef LOG_TAG
#error "should define LOG_TAG first"
#endif

#define CAM_ULOG_MODULE_ID "MOD_ULOG"

#include <iostream>
#include <string>

#include "mtkcam-interfaces/utils/std/ULog.h"

#ifndef _CAM_ULOG_DECLARE_MODULE_ID__MOD_HW_NODE__H_
#define _CAM_ULOG_DECLARE_MODULE_ID__MOD_HW_NODE__H_
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_MC_BASIC);
#endif  // _CAM_ULOG_DECLARE_MODULE_ID__MOD_HW_NODE__H_

#define VLOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define VLOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define VLOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define VLOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)

#define LITERAL_TO_STRING_INTERNAL(x) #x
#define LITERAL_TO_STRING(x) LITERAL_TO_STRING_INTERNAL(x)

#define DCHECK(condition)                                                  \
  LOG_ALWAYS_FATAL_IF(!(condition), "%s",                                  \
                      __FILE__                                             \
                      ":" LITERAL_TO_STRING(__LINE__) " CHECK(" #condition \
                                                      ") failed.")

inline std::string FormatToString(uint32_t format) {
  return std::string(reinterpret_cast<char*>(&format), 4);
}

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_MC_V4L2_DEVICE_COMMON_H_
