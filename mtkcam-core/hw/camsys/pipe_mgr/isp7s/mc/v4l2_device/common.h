/* Copyright 2016 The Chromium OS Authors. All rights reserved.
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */

#ifndef HW_CAMSYS_PIPE_MGR_ISP7S_MC_V4L2_DEVICE_COMMON_H_
#define HW_CAMSYS_PIPE_MGR_ISP7S_MC_V4L2_DEVICE_COMMON_H_

#ifndef LOG_TAG
#error "should define LOG_TAG first"
#endif

#define CAM_ULOG_MODULE_ID "MOD_ULOG"

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <video/mtk_camera-v4l2-controls.h>

#include <iostream>
#include <string>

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

static std::string CIDtoStr(uint32_t cid) {
  switch (cid) {
    case V4L2_CID_HBLANK:
      return  "HBLANK";
    case V4L2_CID_VBLANK:
      return  "VBLANK";
    case V4L2_CID_EXPOSURE:
      return  "EXPOSURE";
    case V4L2_CID_MTK_SENSOR_PIXEL_RATE:
      return  "MTK_SENSOR_PIXEL_RATE";
    case V4L2_CID_MTK_ANTI_FLICKER:
      return  "MTK_ANTI_FLICKER";
    case V4L2_CID_MTK_MAX_FPS:
      return  "MTK_MAX_FPS";
    case V4L2_CID_MTK_CAM_PIXEL_RATE:
      return  "MTK_CAM_PIXEL_RATE";
    case V4L2_CID_MTK_STAGGER_INFO:
      return  "MTK_STAGGER_INFO";
    case V4L2_CID_MTK_CAM_FEATURE:
      return  "MTK_CAM_FEATURE";
    case V4L2_CID_MTK_CAM_SYNC_ID:
      return  "MTK_CAM_SYNC_ID";
    case V4L2_CID_MTK_CAM_RAW_PATH_SELECT:
      return  "MTK_CAM_RAW_PATH_SELECT";
    case V4L2_CID_TEST_PATTERN:
      return  "TEST_PATTERN";
    case V4L2_CID_MTK_SENINF_S_STREAM:
      return  "MTK_SENINF_S_STREAM";
    case V4L2_CID_MTK_CAM_PDE_INFO:
      return  "MTK_CAM_PDE_INFO";
    case V4L2_CID_SEAMLESS_SCENARIOS:
      return  "SEAMLESS_SCENARIOS";
    case V4L2_CID_MTK_CAM_MSTREAM_EXPOSURE:
      return "MTK_CAM_MSTREAM_EXPOSURE";
    case V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC:
      return "MTK_CAM_RAW_RESOURCE_CALC";
    case V4L2_CID_MTK_CAM_RAW_RESOURCE_UPDATE:
      return "MTK_CAM_RAW_RESOURCE_UPDATE";
    case V4L2_CID_START_SEAMLESS_SWITCH:
      return  "START_SEAMLESS_SWITCH";
    case V4L2_CID_MTK_CAM_HSF_EN:
      return  "MTK_CAM_HSF_EN";
    case V4L2_CID_MTK_CAM_TG_FLASH_CFG:
      return  "MTK_CAM_TG_FLASH_CFG";
    case V4L2_CID_MTK_SENSOR_STATIC_PARAM:
      return "MTK_SENSOR_STATIC_PARAM";
    case V4L2_CID_MTK_SENSOR_TEST_PATTERN_DATA:
      return  "MTK_SENSOR_TEST_PATTERN_DATA";
    case V4L2_CID_MTK_STAGGER_AE_CTRL:
      return  "MTK_STAGGER_AE_CTRL";
    case V4L2_CID_MTK_AWB_GAIN:
      return  "MTK_AWB_GAIN";
    case V4L2_CID_MTK_CAM_FRAME_SYNC:
      return  "MTK_CAM_FRAME_SYNC";
    case V4L2_CID_MTK_CAM_CAMSYS_HDR_TIMESTAMP:
      return  "MTK_CAM_CAMSYS_HDR_TIMESTAMP";
    case V4L2_CID_FRAME_SYNC:
      return  "FRAME_SYNC";
    case V4L2_CID_FSYNC_ASYNC_MASTER:
      return  "FSYNC_ASYNC_MASTER";
    case V4L2_CID_MTK_CAM_INTERNAL_MEM_CTRL:
      return  "V4L2_CID_MTK_CAM_INTERNAL_MEM_CTRL";
    case V4L2_CID_MTK_SENSOR_RESET:
      return  "V4L2_CID_MTK_SENSOR_RESET";
    case V4L2_CID_MTK_SENSOR_RESET_S_STREAM:
      return  "V4L2_CID_MTK_SENSOR_RESET_S_STREAM";
    default:
      return "UNKNOWN_CID";
  }
}

#endif  // HW_CAMSYS_PIPE_MGR_ISP7S_MC_V4L2_DEVICE_COMMON_H_
