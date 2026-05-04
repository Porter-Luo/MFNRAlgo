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
#define LOG_TAG "mmsdk/BasicParameters"
// #include <cutils/xlog.h>
#include "mtkcam-interfaces/feature/effectHalBase/BasicParameters.h"

#include <utility>
#include <string>
#include <vector>

// #include "HdrEffectHal.h"
// #include <utils/Vector.h>
// #include <utils/RefBase.h>
// #include <utils/String16.h>

#include "1.0/common.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_UTILITY);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) \
  CAM_ULOGM_ASSERT(0, "[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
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
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

// #define FUNCTION_LOG_START          MY_LOGD_IF(1<=mLogLevel, "+");
// #define FUNCTION_LOG_END            MY_LOGD_IF(1<=mLogLevel, "-");
#define FUNCTION_LOG_START MY_LOGD_IF(1 <= 0, "+");
#define FUNCTION_LOG_END MY_LOGD_IF(1 <= 0, "-");
/******************************************************************************
 *
 ******************************************************************************/

using NSCam::BasicParameters;
// using namespace std;

const char BasicParameters::KEY_PICTURE_SIZE[] = "picture-size";
const char BasicParameters::KEY_PICTURE_FORMAT[] = "picture-format";
const char BasicParameters::KEY_JPEG_THUMBNAIL_SIZES[] = "jpeg-thumbnail-size";
const char BasicParameters::KEY_JPEG_THUMBNAIL_QUALITY[] =
    "jpeg-thumbnail-quality";
const char BasicParameters::KEY_JPEG_QUALITY[] = "jpeg-quality";
const char BasicParameters::KEY_ROTATION[] = "rotation";
const char BasicParameters::KEY_ZOOM_RATIOS[] = "zoom-ratios";
const char BasicParameters::PIXEL_FORMAT_YUV422SP[] = "yuv422sp";
const char BasicParameters::PIXEL_FORMAT_YUV420SP[] = "yuv420sp";
const char BasicParameters::PIXEL_FORMAT_YUV422I[] = "yuv422i-yuyv";
const char BasicParameters::PIXEL_FORMAT_YUV420P[] = "yuv420p";
const char BasicParameters::PIXEL_FORMAT_RGB565[] = "rgb565";
const char BasicParameters::PIXEL_FORMAT_RGBA8888[] = "rgba8888";
const char BasicParameters::PIXEL_FORMAT_JPEG[] = "jpeg";

const char BasicParameters::KEY_IMAGE_WIDTH[] = "image-width";
const char BasicParameters::KEY_IMAGE_HEIGHT[] = "image-height";

// Face effect use
// result
const char BasicParameters::KEY_DETECTED_FACE_NUM[] = "effect-face-num";
const char BasicParameters::KEY_DETECTED_FACE_RESULT[] = "effect-face-result";
const char BasicParameters::KEY_DETECTED_SMILE_RESULT[] = "effect-smile-result";
const char BasicParameters::KEY_DETECTED_GESTURE_RESULT[] =
    "effect-gesture-num";
const char BasicParameters::KEY_DETECTED_SCENE[] = "effect-detected-scene";
// control
const char BasicParameters::KEY_DETECTED_SD_ENABLE[] = "effect-smile-en";
const char BasicParameters::KEY_DETECTED_FD_ENABLE[] = "effect-face-en";
const char BasicParameters::KEY_DETECTED_GS_ENABLE[] = "effect-gesture-en";
const char BasicParameters::KEY_DETECTED_ASD_ENABLE[] = "effect-auto-scene-en";
const char BasicParameters::KEY_DETECTED_ASD_3A_INFO[] = "effect-asd-3a-info";
const char BasicParameters::KEY_DETECTED_USE_FD[] = "effect-use-face-detect";
const char BasicParameters::KEY_DETECTED_USE_GS[] = "effect-use-gesture-detect";
const char BasicParameters::KEY_DETECTED_USE_ASD[] =
    "effect-use-auto-scene-detect";

//-----------------------------------------------------------------------------
// public:     //BasicParameters
//-----------------------------------------------------------------------------
BasicParameters::BasicParameters() : mMap() {
  // char cLogLevel[PROPERTY_VALUE_MAX];
  // ::property_get("vendor.debug.camera.log", cLogLevel, "0");
  // mLogLevel = ::atoi(cLogLevel);
  // if ( 0 == mLogLevel ) {
  //     ::property_get("vendor.debug.camera.log.basicParameter", cLogLevel,
  //     "0");
  //     mLogLevel = ::atoi(cLogLevel);
  // }

  FUNCTION_LOG_START;
  FUNCTION_LOG_END;
}

BasicParameters::BasicParameters(const BasicParameters& other)
    : mMap(other.mMap) {}

void BasicParameters::set(const char* key, void* value) {
  FUNCTION_LOG_START;
  if (mMap.count(std::string(key)) > 0) {
    mMap.erase(std::string(key));
  }
  mMap.insert(std::make_pair(std::string(key), value));
  MY_LOGD("setPtr key:%s, value:%p", key, mMap[std::string(key)]);
  // mMap.replaceValueFor(std::string(key), std::string(value));
  FUNCTION_LOG_END;
}

void BasicParameters::setPtr(const char* key, void* value) {
  FUNCTION_LOG_START;
  set(key, value);
  FUNCTION_LOG_END;
}

void* BasicParameters::get(const char* key) const {
  FUNCTION_LOG_START;
  void* v = mMap.at(std::string(key));
  MY_LOGD("get key:%s, value:%p", key, v);
  FUNCTION_LOG_END;
  return v;
}

void* BasicParameters::getPtr(const char* key) const {
  FUNCTION_LOG_START;
  void* v = get(key);
  FUNCTION_LOG_END;
  return v;
}

void BasicParameters::remove(const char* key) {
  FUNCTION_LOG_START;
  mMap.erase(std::string(key));
  FUNCTION_LOG_END;
}

std::vector<std::string> BasicParameters::getKeys() {
  FUNCTION_LOG_START;
  size_t size = mMap.size();
  std::vector<std::string> re;
  re.clear();
  re.reserve(size);

  for (auto& item : mMap) {
    re.push_back(item.first);
  }

  FUNCTION_LOG_END;
  return re;
}

void BasicParameters::dump() {
  MY_LOGD("dump: mMap.size = %zu", mMap.size());
  for (auto& item : mMap) {
    std::string k = item.first;
    void* v = item.second;
    MY_LOGD("%s: %p\n", k.c_str(), v);
  }
}

// Parse string like "640x480" or "10000,20000"
int BasicParameters::parse_pair(const char* str,
                                int* first,
                                int* second,
                                char delim,
                                char** endptr) {
  // Find the first integer.
  char* end;
  int w = static_cast<int>(strtol(str, &end, 10));
  // If a delimeter does not immediately follow, give up.
  if (*end != delim) {
    MY_LOGE("Cannot find delimeter (%c) in str=%s", delim, str);
    return -1;
  }

  // Find the second integer, immediately after the delimeter.
  int h = static_cast<int>(strtol(end + 1, &end, 10));

  *first = w;
  *second = h;

  if (endptr) {
    *endptr = end;
  }

  return 0;
}
