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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "LogicalCamInfoProvider"

#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#define CAM_ULOG_MODULE_ID MOD_UTILITY
CAM_ULOG_DECLARE_MODULE_ID(CAM_ULOG_MODULE_ID);
#include <math.h>

#include <algorithm>
#include <ctime>
#include <sstream>  // For ostringstream
#include <string>
#include <vector>

#include "./LogicalCamInfoProvider.h"

#if defined(__func__)
#undef __func__
#endif
#define __func__ __FUNCTION__

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s]" fmt, __func__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s]" fmt, __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s] WRN(%5d):" fmt, __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s] %s ERROR(%5d):" fmt, __func__, __FILE__, __LINE__, ##arg)

#define MY_LOGV_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGV(arg);                \
  }
#define MY_LOGD_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGD(arg);                \
  }
#define MY_LOGI_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGI(arg);                \
  }
#define MY_LOGW_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGW(arg);                \
  }
#define MY_LOGE_IF(cond, arg...) \
  if (cond) {                    \
    MY_LOGE(arg);                \
  }

#define FUNC_START MY_LOGD_IF(LOG_ENABLED, "+")
#define FUNC_END MY_LOGD_IF(LOG_ENABLED, "-")

namespace NSCam {
std::mutex LogicalCamInfoProvider::__contentLock;

inline bool __isInteger(const std::string& s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), ::isdigit);
}

inline bool __isInteger(const char* s) {
  if (s) {
    std::string ss(s);
    return __isInteger(ss);
  }
  return false;
}

InternalLogicalCamInfo_T::InternalLogicalCamInfo_T(
    const LogicalCamInfo_T& src) {
  deviceName = src.deviceName;
  driverName = src.driverName;
  subIDNames = src.subIDNames;
}

LogicalCamInfoProvider __instance;
ILogicalCamInfoProvider* ILogicalCamInfoProvider::getInstance() {
  return &__instance;
}

void LogicalCamInfoProvider::reset() {
  std::lock_guard<std::mutex> lock(__contentLock);
  __deviceMap.clear();
  __deviceInfoList.clear();
}

bool LogicalCamInfoProvider::addDeviceInfo(std::string deviceName,
                                           const LogicalCamInfo_T& info) {
  std::lock_guard<std::mutex> lock(__contentLock);
  if (deviceName.empty() || __deviceMap.find(deviceName) != __deviceMap.end()) {
    return false;
  }

  // Parse and assign to InternalLogicalCamInfo_T
  InternalLogicalCamInfo_T newInfo(info);

  if (newInfo.deviceName.empty()) {
    newInfo.deviceName = deviceName;
  }

  if (__isInteger(info.deviceName)) {
    newInfo.deviceID = std::stoi(info.deviceName);
  }

  for (auto& subIDName : newInfo.subIDNames) {
    if (__isInteger(subIDName)) {
      newInfo.subIDs.push_back(std::stoi(subIDName));
    }
  }

  if (newInfo.subIDs.size() != newInfo.subIDNames.size()) {
    newInfo.subIDs.clear();
  }

  std::ostringstream oss;
  oss << "Device info added:" << std::endl
      << "               Device Name: " << newInfo.deviceName.c_str()
      << std::endl
      << "               Driver Name: " << newInfo.driverName.c_str()
      << std::endl
      << "               Sub IDs: [";
  std::copy(newInfo.subIDNames.begin(), newInfo.subIDNames.end() - 1,
            std::ostream_iterator<std::string>(oss, ", "));
  oss << newInfo.subIDNames.back() << "]";
  MY_LOGD("%s", oss.str().c_str());

  __deviceInfoList.push_back(newInfo);
  __deviceMap[deviceName] = &(*__deviceInfoList.rbegin());
  return true;
}

bool LogicalCamInfoProvider::addDeviceInfo(LOGICAL_ID_T openId,
                                           const LogicalCamInfo_T& info) {
  return addDeviceInfo(std::to_string(openId), info);
}

size_t LogicalCamInfoProvider::queryNumberOfDevices() {
  return __deviceMap.size();
}

const char* LogicalCamInfoProvider::queryDriverName(
    LOGICAL_ID_T logicalDeviceID) {
  if (logicalDeviceID < __deviceInfoList.size()) {
    return __deviceInfoList.at(logicalDeviceID).driverName.c_str();
  }

  return NULL;
}

const char* LogicalCamInfoProvider::queryDriverName(std::string deviceName) {
  auto it = __deviceMap.find(deviceName);
  if (it != __deviceMap.end()) {
    return it->second->driverName.c_str();
  }

  return NULL;
}

std::vector<SENSOR_ID_T> LogicalCamInfoProvider::getSensorIds(
    LOGICAL_ID_T logicalDeviceID) {
  std::vector<SENSOR_ID_T> ids;
  if (logicalDeviceID < __deviceInfoList.size()) {
    ids = __deviceInfoList[logicalDeviceID].subIDs;
  }

  return ids;
}

std::vector<std::string> LogicalCamInfoProvider::getSensorIds(
    std::string deviceName) {
  std::vector<std::string> result;
  auto it = __deviceMap.find(deviceName);
  if (it != __deviceMap.end()) {
    result = it->second->subIDNames;
  }

  return result;
}
};  // namespace NSCam
