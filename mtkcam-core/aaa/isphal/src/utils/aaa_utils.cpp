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

#define LOG_TAG "mtkcam-aaa"
//
#include <Log_util.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#include <mtkcam-interfaces/hw/mem/cam_cal_drv.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
//
#include <camera_custom_imgsensor_cfg.h>
//
#include <private/aaa_utils.h>
#include <map>
#include <string>

#define INVALID_MODULEID (99999)
/******************************************************************************
 *
 ******************************************************************************/
namespace NS3Av3 {

struct SENSOR_IDX_INFO_T {
  MUINT32 devId;
  MUINT32 sensorId;
  MUINT32 facing;
  MUINT32 facingNum;
  std::string sensorName;
  uint32_t moduleId;
};

#define FACING_MAX (10)
#define SENSOR_DRVNAME_PREFIX std::string("SENSOR_DRVNAME_")
static std::once_flag flag;
static std::map<int, SENSOR_IDX_INFO_T> gSensorMap;
static void makeSensorMap() {
  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  if (pHalSensorList) {
    call_once(flag, [&] {
      auto cnt = pHalSensorList->queryNumberOfSensors();
      MUINT32 facingCnt[FACING_MAX] = {0};
      for (auto i = 0; i < cnt; ++i) {
        auto phyDevId = pHalSensorList->sensorIdx2PhyDeviceId(i);
        auto devId = pHalSensorList->querySensorDevIdx(phyDevId);
        NSCam::SensorStaticInfo rSensorStaticInfo;
        pHalSensorList->querySensorStaticInfo(devId, &rSensorStaticInfo);
        auto sensorId = rSensorStaticInfo.sensorDevID;
        auto facing = rSensorStaticInfo.facingDirection;
        auto facingNum = facingCnt[facing];
        auto pName = pHalSensorList->queryDriverName(phyDevId);
        std::string sensorName = (pName) ? pName : "";
        size_t prefixPos = sensorName.find(SENSOR_DRVNAME_PREFIX);
        if (prefixPos != std::string::npos) {
          sensorName.erase(prefixPos, SENSOR_DRVNAME_PREFIX.length());
        }
        gSensorMap[phyDevId] =
          {devId, sensorId, facing, facingNum, sensorName, INVALID_MODULEID};
        facingCnt[facing]++;
        HAL_LLD1(
            "idx(%d): dev(%d), sensorId(%d), facing(%d), facingNum(%d), "
            "sensorName(%s)",
            i, devId, sensorId, facing, facingNum, sensorName.c_str());
      }
    });
  } else {
    HAL_LLE1("MAKE_HalSensorList fail !");
  }
}

MINT32 mapSensorIdxToDev(MINT32 idx) {
#ifndef ISPHAL_FAKE_SENSOR
  makeSensorMap();

  auto iter = gSensorMap.find(idx);
  if (iter != gSensorMap.end())
    return (iter->second).devId;

  HAL_LLE1("Unsupport sensor index: %d", idx);
  return 1;
#else
  return 1;
#endif
}

MINT32 mapSensorDevToIdx(MINT32 devId) {
#ifndef ISPHAL_FAKE_SENSOR
  makeSensorMap();

  for (auto iter = gSensorMap.begin(); iter != gSensorMap.end(); ++iter)
    if ((iter->second).devId == devId)
      return iter->first;

  HAL_LLE1("Unsupport sensor device ID: %d", devId);
  return 0;
#else
  return 0;
#endif
}

MINT32 mapSensorIdxToSensorId(MINT32 idx) {
#ifndef ISPHAL_FAKE_SENSOR
  makeSensorMap();

  auto iter = gSensorMap.find(idx);
  if (iter != gSensorMap.end())
    return (iter->second).sensorId;

  HAL_LLE1("Unsupport sensor index: %d", idx);
  return 0x576;
#else
  return 0x576;
#endif
}

const char* mapSensorIdxToSensorName(MINT32 idx) {
#ifndef ISPHAL_FAKE_SENSOR
  makeSensorMap();

  auto iter = gSensorMap.find(idx);
  if (iter != gSensorMap.end())
    return (iter->second).sensorName.c_str();

  HAL_LLE1("Unsupport sensor index: %d", idx);
  return nullptr;
#else
  return nullptr;
#endif
}

bool setModuleIdBySensorIdx(MINT32 idx, uint32_t moduleId) {
#ifndef ISPHAL_FAKE_SENSOR
  auto iter = gSensorMap.find(idx);
  if (iter != gSensorMap.end()) {
    (iter->second).moduleId = moduleId;
    return true;
  }
  HAL_LLE1("Unsupport sensor index: %d", idx);
  return false;
#else
  return false;
#endif
}

uint32_t mapSensorIdxToModuleId(MINT32 idx) {
#ifndef ISPHAL_FAKE_SENSOR
  makeSensorMap();

  auto iter = gSensorMap.find(idx);
  if (iter != gSensorMap.end())
    return (iter->second).moduleId;

  HAL_LLE1("Unsupport sensor index: %d", idx);
  return INVALID_MODULEID;
#else
  return INVALID_MODULEID;
#endif
}

MINT32 mapSensorDevToSensorId(MINT32 devId) {
#ifndef ISPHAL_FAKE_SENSOR
  makeSensorMap();

  for (auto iter = gSensorMap.begin(); iter != gSensorMap.end(); ++iter)
    if ((iter->second).devId == devId)
      return (iter->second).sensorId;

  HAL_LLE1("Unsupport sensor device ID: %d", devId);
  return 0x576;
#else
  return 0x576;
#endif
}

MINT32 mapSensorIdxToFace(MINT32 idx, MINT32& facing, MINT32& num) {
  makeSensorMap();

  auto iter = gSensorMap.find(idx);
  if (iter != gSensorMap.end()) {
    facing = (iter->second).facing;
    num = (iter->second).facingNum;
    return 0;
  }

  HAL_LLE1("Unsupport sensor index: %d", idx);
  return -1;
}

MINT32 mapSensorDevToFace(MINT32 devId, MINT32& facing, MINT32& num) {
  makeSensorMap();

  for (auto iter = gSensorMap.begin(); iter != gSensorMap.end(); ++iter) {
    if ((iter->second).devId == devId) {
      facing = (iter->second).facing;
      num = (iter->second).facingNum;
      return 0;
    }
  }

  HAL_LLE1("Unsupport sensor device ID: %d", devId);
  return -1;
}
};  // namespace NS3Av3
