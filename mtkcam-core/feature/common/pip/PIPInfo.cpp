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
/* MediaTek Inc. (C) 2018. All rights reserved.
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

#include "mtkcam-interfaces/feature/pip/PIPInfo.h"

#include <unordered_map>
#include <map>
#include <memory>
#include <vector>

#include "mtkcam-android/utils/LogicalCam/IHalLogicalDeviceList.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"

#define LOG_TAG "PIPINFO"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPINFO);

using NSCam::camsys::pipemgr::isp7::IPipeMgr;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_LOGA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_LOGF("[%s] " fmt, __FUNCTION__, ##arg)

#define CC_UNLIKELY(exp) (__builtin_expect(!!(exp), false))

#define CHECK_ERROR(_err_)                          \
  do {                                              \
    MERROR const err = (_err_);                     \
    if (CC_UNLIKELY(err != OK)) {                   \
      MY_LOGE("err:%d(%s)", err, ::strerror(-err)); \
      return err;                                   \
    }                                               \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {

/******************************************************************************
 *
 ******************************************************************************/

inline bool hasConflictingPhysicalSensor(int32_t device1, int32_t device2) {
  auto pHalDeviceList = MAKE_HalLogicalDeviceList();
  if (pHalDeviceList == nullptr)
    return false;
  auto sensorList1 = pHalDeviceList->getSensorId(device1);
  auto sensorList2 = pHalDeviceList->getSensorId(device2);

  for (auto& sensorId1 : sensorList1) {
    for (auto& sensorId2 : sensorList2) {
      if (sensorId1 == sensorId2)
        return true;
    }
  }
  return false;
}

inline bool isDifferentFacing(int32_t device1, int32_t device2) {
  auto pHalDeviceList = MAKE_HalLogicalDeviceList();
  if (pHalDeviceList == nullptr)
    return false;
  auto facing1 = pHalDeviceList->queryFacingDirection(device1);
  auto facing2 = pHalDeviceList->queryFacingDirection(device2);

  return (facing1 != facing2);
}

inline bool isSecureCamera(int32_t device) {
  auto pHalDeviceList = MAKE_HalLogicalDeviceList();
  if (pHalDeviceList == nullptr)
    return false;
  bool isSecure =
    (pHalDeviceList->getSupportedFeature(device)
     & DEVICE_FEATURE_SECURE_CAMERA) > 0;

  return isSecure;
}

inline bool isMulticam(int32_t device) {
  auto pHalDeviceList = MAKE_HalLogicalDeviceList();
  if (pHalDeviceList == nullptr)
    return false;
  return pHalDeviceList->isLogicalMulticam(device);
}

inline bool isPrimary(int32_t device) {
  auto vid = MAKE_HalLogicalDeviceList()->getVirtualInstanceId(device);
  return (vid == 0 || vid == 1);
}

PIPInfo& PIPInfo::getInstance() {
  static PIPInfo instance;
  return instance;
}

PIPInfo::PIPInfo() {
  auto pPipeCapability = IPipeMgr::getInstance()->getCapabilityConsultant();
  mRawCount = pPipeCapability->queryMaxRawNum();
  initConcurrentStreamingIds();
}

void PIPInfo::addDevice(int32_t deviceId) {
  std::lock_guard<std::recursive_mutex> l(mMutex);
  mOpenedDevice[deviceId] = OPEN;
  if (getOpenedDeviceCount() >= 2) {
    std::vector<int32_t> deviceList = getOpenedDevices();
    addPipDevices(deviceList);
  }
}

void PIPInfo::addPipDevices(std::vector<int32_t>& deviceList) {
  std::lock_guard<std::recursive_mutex> l(mMutex);

  // reset if device changes
  for (auto& deviceId : deviceList) {
    if (!mDeviceSensorMap.count(deviceId)) {
      reset();
      break;
    }
  }

  if (mIsDeployed)
    return;

  for (auto& deviceId : deviceList) {
    mDeviceSensorMap[deviceId] =
      MAKE_HalLogicalDeviceList()->getSensorId(deviceId);
  }
  if (mDeviceSensorMap.size() == 2) {
    calculateResourceLocked();
    printStatusLocked();
  } else if (mDeviceSensorMap.size() > 2) {
    MY_LOGE("number of PIP devices exceeds 2");
    printStatusLocked();
  }
}

void PIPInfo::removeDevice(int32_t deviceId) {
  std::lock_guard<std::recursive_mutex> l(mMutex);

  if (mOpenedDevice.count(deviceId))
    mOpenedDevice.erase(deviceId);

  reset();
}

int32_t PIPInfo::getOpenedDeviceCount() {
  std::lock_guard<std::recursive_mutex> l(mMutex);
  return mOpenedDevice.size();
}

std::vector<int32_t> PIPInfo::getOpenedDevices() {
  std::lock_guard<std::recursive_mutex> l(mMutex);
  std::vector<int32_t> openedDevices;
  for (auto& [deviceId, state] : mOpenedDevice) {
    openedDevices.push_back(deviceId);
  }
  return openedDevices;
}

bool PIPInfo::isConcurrentStreaming() {
  return (getOpenedDeviceCount() > 1);
}

bool PIPInfo::isPipConfigured() {
  std::lock_guard<std::recursive_mutex> l(mMutex);
  return mIsDeployed;
}

bool PIPInfo::isConfigStart() {
  std::lock_guard<std::recursive_mutex> l(mMutex);
  for (auto& [deviceId, state] : mOpenedDevice) {
    if (state == CONFIG) {
      return true;
    }
  }
  return false;
}

void PIPInfo::setDeviceState(int32_t deviceId, DeviceState state) {
  std::lock_guard<std::recursive_mutex> l(mMutex);
  if (state == OPEN || mOpenedDevice.count(deviceId)) {
    mOpenedDevice[deviceId] = state;
  } else {
    MY_LOGE("set invalid state(%d) on unopened device(%d)", state, deviceId);
  }
}

void PIPInfo::reset() {
  std::lock_guard<std::recursive_mutex> l(mMutex);
  mDeviceSensorMap.clear();
  mDeviceRawCnts.clear();
  mIsDeployed = false;
}

std::vector<std::vector<int32_t>> PIPInfo::getConcurrentStreamingCameraIds() {
  printConcurrentStreamingIds();
  return mvConcurrentStreamingCameraIds;
}

void PIPInfo::calculateResourceLocked() {
  // each device gets at least 1 raw
  // then allocate the remaining raw to devices with multiple sensors
  int totalRawCount = mRawCount;
  int servedCount = 0;
  bool served = false;
  while (totalRawCount) {
    for (auto& dev : mDeviceSensorMap) {
      if (mDeviceRawCnts.count(dev.first) == 0) {
        mDeviceRawCnts[dev.first] = 1;
        totalRawCount--;
      } else {
        if (mDeviceRawCnts[dev.first] < dev.second.size() || served) {
          mDeviceRawCnts[dev.first]++;
          totalRawCount--;
        }
      }
      if (mDeviceRawCnts[dev.first] >= dev.second.size() && !served)
        servedCount++;

      if (totalRawCount == 0)
        break;
    }

    if (servedCount >= mDeviceSensorMap.size()) {
      served = true;
    } else {
      servedCount = 0;
    }
  }

  for (auto& [deviceId, sensorIdList] : mDeviceSensorMap) {
    for (auto& sensorId : sensorIdList) {
      mSensorRawNumMap[sensorId] = 1;
    }
  }

  mIsDeployed = true;
}

int32_t PIPInfo::getRawResById(int32_t deviceId) {
  std::lock_guard<std::recursive_mutex> _l(mMutex);
  if (!mIsDeployed || mDeviceRawCnts.find(deviceId) == mDeviceRawCnts.end()) {
    MY_LOGE("cannot find deviceId(%d)", deviceId);
    return mRawCount;
  }
  MY_LOGE("device %d, raw: %d", deviceId, mDeviceRawCnts[deviceId]);
  return mDeviceRawCnts[deviceId];
}

std::map<int32_t, int32_t>& PIPInfo::getSensorRawNumMap() {
  if (mSensorRawNumMap.size() == 0) {
    for (auto& [deviceId, state] : mOpenedDevice) {
      auto sensors =
        MAKE_HalLogicalDeviceList()->getSensorId(deviceId);
      for (auto& sid : sensors) {
        mSensorRawNumMap[sid] = 1;
      }
    }
  }
  return mSensorRawNumMap;
}

void PIPInfo::initConcurrentStreamingIds() {
  std::lock_guard<std::recursive_mutex> _l(mMutex);

  static bool isInited = false;

  // cannot support concurrent streaming if raw count < 2
  if (isInited || mRawCount < 2) return;

  auto pHalDeviceList = MAKE_HalLogicalDeviceList();
  if  ( CC_UNLIKELY(pHalDeviceList == nullptr) ) {
      MY_LOGE("Bad pHalDeviceList");
      return;
  }

  auto devices = pHalDeviceList->queryNumberOfDevices();
  for (int i = 0; i < devices; i++) {
    for (int j = i+1; j < devices; j++) {
      bool check = true;

      check &= (isPrimary(i) && isPrimary(j));
      check &= !hasConflictingPhysicalSensor(i, j);
      check &= isDifferentFacing(i, j);
      check &= (!isSecureCamera(i) && !isSecureCamera(j));

      if (check) {
        mvConcurrentStreamingCameraIds.push_back({i, j});
        isInited = true;
        return;
      }
    }
  }

  isInited = true;
}

void PIPInfo::printStatus() {
  std::lock_guard<std::recursive_mutex> l(mMutex);
  printStatusLocked();
}

void PIPInfo::printStatusLocked() {
  MY_LOGD("==== Current PIP Info + ====");
  MY_LOGD("total raw num: %d", mRawCount);
  for (auto& [devId, sensorIds] : mDeviceSensorMap) {
    std::stringstream ss;
    ss << "[devId: ";
    ss << std::to_string(devId);
    ss << "] sensorId: ";
    for (auto& sid : sensorIds) {
      ss << std::to_string(sid);
      ss << " ";
    }
    ss << ", raw num: ";
    ss << std::to_string(mDeviceRawCnts[devId]);
    MY_LOGD("%s", ss.str().c_str());
  }
  MY_LOGD("==== Current PIP Info - ====");
}

void PIPInfo::printConcurrentStreamingIds() {
  std::stringstream ss;
  ss << "ConcurrentStreamingIds: ";
  for (auto& combination : mvConcurrentStreamingCameraIds) {
    ss << "{ ";
    for (auto& deviceId : combination) {
      ss << std::to_string(deviceId) << " ";
    }
    ss << "} ";
  }
  MY_LOGD("%s", ss.str().c_str());
}

}  // namespace NSCam
