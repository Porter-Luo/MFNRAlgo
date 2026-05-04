// Copyright (c) 2020 MediaTek Inc.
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

#define LOG_TAG "MtkCam/HalSensorList"
#define atomic_inc(x) __sync_fetch_and_add(x, 1)
#define atomic_dec(x) __sync_fetch_and_sub(x, 1)

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/def/common.h>
#include <isp_tuning/ver1/isp_tuning_custom.h>

#include <dlfcn.h>
#include <string>
#include <algorithm>
#include <vector>
#include <utility>
#include <unordered_map>

#include "include/HalSensorList.h"
#include "include/MyUtils.h"

#include "include/sensor-ctrl.h"

/******************************************************************************
 *
 ******************************************************************************/
#ifndef USING_MTK_LDVT
CAM_ULOG_DECLARE_MODULE_ID(MOD_IMGSENSOR_BASIC);
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_ASSERT("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#else
#define MY_LOGV(fmt, arg...) VV_MSG("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) VV_MSG("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) VV_MSG("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) VV_MSG("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) VV_MSG("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) VV_MSG("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) VV_MSG("[%s] " fmt, __FUNCTION__, ##arg)
#endif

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

/******************************************************************************
 *
 ******************************************************************************/
NSCam::IHalSensorList* NSCam::IHalSensorList::get() {
  return NSCam::NSHalSensor::HalSensorList::singleton();
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensorList* NSCam::NSHalSensor::HalSensorList::
                                                                  singleton() {
  static HalSensorList inst;
  return &inst;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensorList::HalSensorList() : NSCam::IHalSensorList() {
#ifdef CONFIG_MTK_CAM_SECURE
  mEnableSecure = 0;
#endif
}

/******************************************************************************
 *
 ******************************************************************************/
static NSCam::NSSensorType::Type mapToSensorType(
  const IMAGE_SENSOR_TYPE sensor_type) {
  NSCam::NSSensorType::Type eSensorType;

  switch (sensor_type) {
    case IMAGE_SENSOR_TYPE_RAW:
    case IMAGE_SENSOR_TYPE_RAW8:
    case IMAGE_SENSOR_TYPE_RAW12:
    case IMAGE_SENSOR_TYPE_RAW14:
      eSensorType = NSCam::NSSensorType::eRAW;
      break;

    case IMAGE_SENSOR_TYPE_YUV:
    case IMAGE_SENSOR_TYPE_YCBCR:
    case IMAGE_SENSOR_TYPE_RGB565:
    case IMAGE_SENSOR_TYPE_RGB888:
    case IMAGE_SENSOR_TYPE_JPEG:
      eSensorType = NSCam::NSSensorType::eYUV;
      break;

    default:
      eSensorType = NSCam::NSSensorType::eRAW;
      break;
  }

  return eSensorType;
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT
NSCam::NSHalSensor::HalSensorList::searchSensors() {
  std::lock_guard _l(mEnumSensorMutex);
  MUINT sensorNum = mEnumSensorList.size();

  if (sensorNum != 0) {
    // MY_LOGD("No need to search sensor again. sensor num = %d", sensorNum);
    return sensorNum;
  }

  MY_LOGD("searchSensors");

  const std::vector<struct sensor_entity_info>* p_sensorList =
      sensor_entity_get_list();

  std::vector<std::pair<MUINT, MUINT>> Sorted_DevIdx_List;  // <DevIdx, idx>
  for (MUINT i = 0; i < p_sensorList->size(); i++) {
    MUINT idx = (IMGSENSOR_SENSOR_IDX)p_sensorList->at(i).idx;
    MUINT DevIdx = IMGSENSOR_SENSOR_IDX2DUAL(idx);
    Sorted_DevIdx_List.push_back(std::make_pair(DevIdx, idx));
  }
  std::sort(Sorted_DevIdx_List.begin(), Sorted_DevIdx_List.end());

  for (MUINT i = 0; i < Sorted_DevIdx_List.size(); i++) {
    IMGSENSOR_SENSOR_IDX idx =
                        (IMGSENSOR_SENSOR_IDX)Sorted_DevIdx_List[i].second;
    ImgSensorDrv* const pSensorDrv = ImgSensorDrv::getInstance(idx);

    if ((pSensorDrv == NULL) || (pSensorDrv->init(idx) != SENSOR_NO_ERROR))
      continue;

    // query sensorinfo
    querySensorInfo(idx);
    // fill in metadata
    buildSensorMetadata(idx);
    addAndInitSensorEnumInfo_Locked(idx,
      mapToSensorType(pSensorDrv->getType()),
      reinterpret_cast<char*>(pSensorDrv->getName()));

    pSensorDrv->uninit();
  }

  return mEnumSensorList.size();
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT
NSCam::NSHalSensor::HalSensorList::queryNumberOfSensors() const {
  std::lock_guard _l(mEnumSensorMutex);

  return mEnumSensorList.size();
}

/******************************************************************************
 *
 ******************************************************************************/
#ifdef CONFIG_MTK_CAM_SECURE
MUINT
NSCam::NSHalSensor::HalSensorList::enableSecure(char const* szCallerName) {
  std::lock_guard _l(mSecureSensorMutex);
  mEnableSecure = 1;
  MY_LOGD("enableSecure, caller = %s", szCallerName);
  return mEnableSecure;
}

MUINT
NSCam::NSHalSensor::HalSensorList::disableSecure(char const* szCallerName) {
  std::lock_guard _l(mSecureSensorMutex);
  mEnableSecure = 0;
  MY_LOGD("disableSecure, caller = %s", szCallerName);
  return mEnableSecure;
}

MUINT
NSCam::NSHalSensor::HalSensorList::querySecureState() {
  std::lock_guard _l(mSecureSensorMutex);
  MY_LOGD("Secure State is %d", mEnableSecure);
  return mEnableSecure;
}
#endif
/******************************************************************************
 *
 ******************************************************************************/
NSCam::IMetadata const& NSCam::NSHalSensor::HalSensorList::queryStaticInfo(
  MUINT const index) const {
  EnumInfo const* pInfo = queryEnumInfoByIndex(index);
  MY_LOGF_IF(pInfo == NULL, "NULL EnumInfo for sensor %d", index);

  return pInfo->mMetadata;
}

/******************************************************************************
 *
 ******************************************************************************/
char const* NSCam::NSHalSensor::HalSensorList::queryDriverName(
                                                      MUINT const index) const {
  EnumInfo const* pInfo = queryEnumInfoByIndex(index);
  MY_LOGF_IF(pInfo == NULL, "NULL EnumInfo for sensor %d", index);

  return pInfo->getSensorDrvName().c_str();
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT
NSCam::NSHalSensor::HalSensorList::queryType(MUINT const index) const {
  EnumInfo const* pInfo = queryEnumInfoByIndex(index);
  MY_LOGF_IF(pInfo == NULL, "NULL EnumInfo for sensor %d", index);

  return pInfo->getSensorType();
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT
NSCam::NSHalSensor::HalSensorList::queryFacingDirection(
  MUINT const index) const {
  if (NSCam::SensorStaticInfo const* p = querySensorStaticInfo(index)) {
    return p->facingDirection;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MUINT
NSCam::NSHalSensor::HalSensorList::querySensorDevIdx(MUINT const index) const {
  const EnumInfo* pEnumInfo = queryEnumInfoByIndex(index);
  return (pEnumInfo) ? IMGSENSOR_SENSOR_IDX2DUAL(pEnumInfo->getDeviceId()) : 0;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::SensorStaticInfo const*
  NSCam::NSHalSensor::HalSensorList::gQuerySensorStaticInfo(
    IMGSENSOR_SENSOR_IDX sensorIDX) const {
  if (sensorIDX >= IMGSENSOR_SENSOR_IDX_MIN_NUM &&
      sensorIDX < IMGSENSOR_SENSOR_IDX_MAX_NUM) {
    return &sensorStaticInfo[sensorIDX];
  } else {
    MY_LOGE("bad sensorDev:%#x", sensorIDX);
    return NULL;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
NSCam::NSHalSensor::HalSensorList::querySensorStaticInfo(
    MUINT indexDual,
    SensorStaticInfo* pSensorStaticInfo) const {
  std::lock_guard _l(mEnumSensorMutex);
  if (gQuerySensorStaticInfo(IMGSENSOR_SENSOR_IDX_MAP(indexDual)) != NULL)
    ::memcpy(pSensorStaticInfo,
             gQuerySensorStaticInfo(IMGSENSOR_SENSOR_IDX_MAP(indexDual)),
             sizeof(SensorStaticInfo));
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::SensorStaticInfo const*
  NSCam::NSHalSensor::HalSensorList::querySensorStaticInfo(
    MUINT const index) const {
  EnumInfo const* pEnumInfo = queryEnumInfoByIndex(index);
  if (!pEnumInfo) {
    MY_LOGE("No EnumInfo for index:%u", index);
    return NULL;
  }

  std::lock_guard _l(mEnumSensorMutex);

  return gQuerySensorStaticInfo((IMGSENSOR_SENSOR_IDX)pEnumInfo->getDeviceId());
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensorList::OpenInfo::OpenInfo(
  MINT iRefCount, HalSensor* pHalSensor)
    : miRefCount(iRefCount), mpHalSensor(pHalSensor) {}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
NSCam::NSHalSensor::HalSensorList::closeSensor(
                              HalSensor* pHalSensor, char const* szCallerName) {
  // int debug_log_predefined = sensor_ctrl_g_debug_log_more();
  std::lock_guard _l(mOpenSensorMutex);

  // if (debug_log_predefined)
  //   MY_LOGD("caller =%s", szCallerName);

  OpenList_t::iterator it = mOpenSensorList.begin();
  for (; it != mOpenSensorList.end(); ++it) {
    if (pHalSensor == it->mpHalSensor) {
      // if (debug_log_predefined)
      //   MY_LOGD("closeSensor mpHalSensor : %p, pHalSensor = %p, refcnt= %d",
      //     it->mpHalSensor, pHalSensor, it->miRefCount);

      //  Last one reference ?
      if (1 == atomic_dec(&it->miRefCount)) {
        MY_LOGD("<%s> last user", (szCallerName ? szCallerName : "Unknown"));

        //  remove from open list.
        mOpenSensorList.erase(it);
        //  destroy and free this instance.
        pHalSensor->onDestroy();
        delete pHalSensor;
      }
      return;
    }
  }

  MY_LOGE("<%s> HalSensor:%p not exist",
          (szCallerName ? szCallerName : "Unknown"), pHalSensor);
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensor* NSCam::NSHalSensor::HalSensorList::openSensor(
            std::vector<MUINT> const& vSensorIndex, char const* szCallerName) {
  // int debug_log_predefined = sensor_ctrl_g_debug_log_more();
  std::lock_guard _l(mOpenSensorMutex);

  // if (debug_log_predefined)
  //   MY_LOGD("caller =%s", szCallerName);

  OpenList_t::iterator it = mOpenSensorList.begin();
  for (; it != mOpenSensorList.end(); ++it) {
    if (it->mpHalSensor->isMatch(vSensorIndex)) {
      //  The open list holds a created instance.
      //  just increment reference count and return the instance.
      atomic_inc(&it->miRefCount);
      // if (debug_log_predefined)
      //   MY_LOGD("openSensor mpHalSensor : %p,idx %d, %d, %d, refcnt %d",
      //     it->mpHalSensor, vSensorIndex[0], vSensorIndex[1],
      //     vSensorIndex[2], it->miRefCount);

      return it->mpHalSensor;
    }
  }

  // if (debug_log_predefined)
  //   MY_LOGD(
  // "new created vSensorIdx[0]=%d,vSensorIdx[1]=%d,vSensorIdx[2]=%d",
  //     vSensorIndex[0], vSensorIndex[1], vSensorIndex[2]);

  //  It does not exist in the open list.
  //  We must create a new one and add it to open list.
  HalSensor* pHalSensor = NULL;

  pHalSensor = new HalSensor();

  if (NULL != pHalSensor) {
    //  onCreate callback
    if (!pHalSensor->onCreate(vSensorIndex)) {
      MY_LOGE("HalSensor::onCreate");
      delete pHalSensor;
      return NULL;
    }

    //  push into open list (with ref. count = 1).
    mOpenSensorList.push_back(OpenInfo(1, pHalSensor));

    MY_LOGD("<%s> 1st user", (szCallerName ? szCallerName : "Unknown"));
    return pHalSensor;
  }

  MY_LOGF("<%s> Never Be Here...No memory ?",
          (szCallerName ? szCallerName : "Unknown"));
  return NULL;
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::IHalSensor* NSCam::NSHalSensor::HalSensorList::createSensor(
                                  char const* szCallerName, MUINT const index) {
  std::lock_guard _l(mEnumSensorMutex);
  std::vector<MUINT> vSensorIndex;
  vSensorIndex.push_back(index);
  std::sort(vSensorIndex.begin(), vSensorIndex.end());
  return openSensor(vSensorIndex, szCallerName);
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::IHalSensor* NSCam::NSHalSensor::HalSensorList::createSensor(
                                        char const* szCallerName,
                                        MUINT const uCountOfIndex,
                                        MUINT const* pArrayOfIndex) {
  std::lock_guard _l(mEnumSensorMutex);
  MY_LOGF_IF(0 == uCountOfIndex || 0 == pArrayOfIndex,
             "<%s> Bad uCountOfIndex:%d pArrayOfIndex:%p", szCallerName,
             uCountOfIndex, pArrayOfIndex);

  std::vector<MUINT> vSensorIndex;
  for (MUINT i = 0; i < uCountOfIndex; i++) {
    vSensorIndex.push_back(pArrayOfIndex[i]);
  }
  std::sort(vSensorIndex.begin(), vSensorIndex.end());
  return openSensor(vSensorIndex, szCallerName);
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensorList::EnumInfo const* NSCam::NSHalSensor::
                    HalSensorList::queryEnumInfoByIndex(MUINT phyDevIdx) const {
  MUINT sensorIdx = phyDevIdx;
  {
    std::lock_guard _l(mIdMappingMutex);
    if (mSensorIdxMapping.size() > 0) {
      if (mSensorIdxMapping.find(phyDevIdx) != mSensorIdxMapping.end()) {
        sensorIdx = mSensorIdxMapping.at(phyDevIdx);
        MY_LOGD_IF(mLogLevel,
          "Map PhyDeviceIdx(%u) to SensorIdx(%u)", phyDevIdx, sensorIdx);
      } else {
        MY_LOGE("SensorIdx (%u) not found in mapping, check flow!", sensorIdx);
        return NULL;
      }
    } else {
      MY_LOGW_IF(mLogLevel, "No Id Mapping Exists");
    }
  }
  std::lock_guard _l(mEnumSensorMutex);
  if (sensorIdx >= mEnumSensorList.size()) {
    MY_LOGE("bad sensorIdx:%d >= size:%zu", sensorIdx, mEnumSensorList.size());
    return NULL;
  }

  return &mEnumSensorList[sensorIdx];
}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensorList::EnumInfo const* NSCam::NSHalSensor::
                                HalSensorList::addAndInitSensorEnumInfo_Locked(
                                    IMGSENSOR_SENSOR_IDX eSensorDev,
                                    MUINT eSensorType,
                                    char* szSensorDrvName) {
  mEnumSensorList.push_back(EnumInfo());

  EnumInfo& rEnumInfo = mEnumSensorList[mEnumSensorList.size() - 1];

  SensorStaticInfo* pSensorStaticInfo = &sensorStaticInfo[eSensorDev];
  bool bBackSide = (pSensorStaticInfo->facingDirection == 0) ? true : false;
  if (szSensorDrvName == NULL) {
    MY_LOGE("Fail to set SensorDrvName");
    return NULL;
  }
  std::string drvName(szSensorDrvName);
  std::transform(drvName.begin(), drvName.end(), drvName.begin(), ::toupper);
  rEnumInfo.setDeviceId(eSensorDev);
  rEnumInfo.setSensorType(eSensorType);
  rEnumInfo.setBackSide(bBackSide);
  std::stringstream sstream;
  sstream << "SENSOR_DRVNAME_" << drvName.c_str();
  rEnumInfo.setSensorDrvName(sstream.str());

  buildStaticInfo(rEnumInfo, rEnumInfo.mMetadata);

  return &rEnumInfo;
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID NSCam::NSHalSensor::HalSensorList::querySensorInfo(
                                                    IMGSENSOR_SENSOR_IDX idx) {
  MUINTPTR data1, data2;
  MUINT32 data3 = 0;
  ImgSensorDrv* const pSensorDrv = ImgSensorDrv::getInstance(idx);
  std::vector<uint32_t> target;
  NSCam::IHalSensor::ConfigParam ConfigParam;
  MUINT sensor_output_format;
  MUINT formatOrder, fmtType;
  int ret = 0;

  if (!pSensorDrv) {
    MY_LOGE("getInstance fail");
    return;
  }

  SensorStaticInfo* pSensorStaticInfo = &sensorStaticInfo[idx];
  SENSORDRV_INFO_STRUCT* pSensorDrvInfo = pSensorDrv->getDrvInfo();
  ACDK_SENSOR_INFO_STRUCT* pInfo = &pSensorDrvInfo->info;
  ACDK_SENSOR_RESOLUTION_INFO_STRUCT* pResolutionInfo =
      &pSensorDrvInfo->resolutionInfo;

  pSensorStaticInfo->sensorDevID = pSensorDrv->getID();
  pSensorStaticInfo->sensorDtsIdx = pSensorDrv->getDtsIdx();
  pSensorDrv->sendCommand(CMD_SENSOR_PRELOAD_EEPROM_DATA, (MUINTPTR)&data3);
  pSensorDrv->sendCommand(CMD_SENSOR_GET_SENSOR_ORIENTATION_ANGLE,
                          (MUINTPTR)&data1);
  pSensorStaticInfo->orientationAngle = data1;
  pSensorDrv->sendCommand(CMD_SENSOR_GET_SENSOR_FACING_DIRECTION,
                          (MUINTPTR)&data1);
  pSensorStaticInfo->facingDirection = data1;
  pSensorDrv->sendCommand(CMD_SENSOR_GET_SENSOR_VIEWANGLE, (MUINTPTR)&data1,
                          (MUINTPTR)&data2);
  pSensorStaticInfo->horizontalViewAngle = data1;
  pSensorStaticInfo->verticalViewAngle = data2;

  unsigned int scenario_id = SENSOR_SCENARIO_ID_MIN;
  for (scenario_id = SENSOR_SCENARIO_ID_MIN;
    scenario_id < SENSOR_SCENARIO_ID_MAX; scenario_id++) {
        pSensorDrv->sendCommand(CMD_SENSOR_GET_DEFAULT_FRAME_RATE_BY_SCENARIO,
            (MUINTPTR)&scenario_id,
            (MUINTPTR)&pSensorStaticInfo->mode_stats[scenario_id].fps);
    pSensorDrv->sendCommand(CMD_SENSOR_GET_SENSOR_CROP_WIN_INFO,
        (MUINTPTR)&scenario_id,
        (MUINTPTR)&pSensorStaticInfo->mode_stats[scenario_id].cropInfo);
  /*get seamless scenario*/
  target.clear();
  pSensorDrv->sendCommand(CMD_SENSOR_GET_SEAMLESS_SCENARIOS,
  (MUINTPTR)&scenario_id,
  (MUINTPTR)&target,
  (MUINTPTR)&pSensorStaticInfo->mode_stats[scenario_id].seamless_targets_count);
    for (int i = 0;
         i < pSensorStaticInfo->mode_stats[scenario_id].seamless_targets_count;
         i++) {
     pSensorStaticInfo->mode_stats[scenario_id].seamless_targets_scenarios[i] =
         target[i];
    }
    ConfigParam.scenarioId = scenario_id;
    pSensorDrv->sendCommand(CMD_SENSOR_GET_BINNING_TYPE,
        (MUINTPTR)&pSensorStaticInfo->mode_stats[scenario_id].binning_type,
        (MUINTPTR)&ConfigParam);
    pSensorStaticInfo->mode_stats[scenario_id].delayFrame =
        pInfo->DelayFrame[scenario_id];
    pSensorStaticInfo->mode_stats[scenario_id].Mode_AE_Ctrl_Support =
        pInfo->Mode_AE_Ctrl_Support[scenario_id];
    pSensorStaticInfo->mode_stats[scenario_id].sensorFormatCellType =
        pInfo->sensorFormatCellType[scenario_id];
    pSensorStaticInfo->mode_stats[scenario_id].isDpcEnabled =
        !!pInfo->ModeInfo[scenario_id].SensorDpcEnabled;
    pSensorStaticInfo->mode_stats[scenario_id].isPdcEnabled =
        !!pInfo->ModeInfo[scenario_id].SensorPdcEnabled;
    pSensorStaticInfo->mode_stats[scenario_id].gain_ratio =
        pInfo->gain_ratio[scenario_id];
    pSensorStaticInfo->mode_stats[scenario_id].OB_pedestal =
        pInfo->OB_pedestals[scenario_id];
    pSensorStaticInfo->mode_stats[scenario_id].saturation_level =
        pInfo->saturation_level[scenario_id];
    pSensorStaticInfo->mode_stats[scenario_id].hdr_cap =
        pInfo->hdr_cap[scenario_id];
    pSensorStaticInfo->mode_stats[scenario_id].raw_cnt =
        pInfo->raw_cnt[scenario_id] ? pInfo->raw_cnt[scenario_id] : 1;
    pSensorStaticInfo->mode_stats[scenario_id].exp_cnt =
        pInfo->exp_cnt[scenario_id] ? pInfo->raw_cnt[scenario_id] : 1;
    pSensorStaticInfo->mode_stats[scenario_id].max_framelength =
        pInfo->max_framelength[scenario_id];
    pSensorStaticInfo->mode_stats[scenario_id].fine_integ_line =
        pInfo->fine_integ_line[scenario_id];

    /*get output format*/
    ret = pSensorDrv->sendCommand(CMD_SENSOR_GET_OUTPUT_FORMAT_BY_SCENARIO,
        (MUINTPTR)&scenario_id,
        (MUINTPTR)&sensor_output_format);
    if (ret)
      sensor_output_format = pInfo->SensorOutputDataFormat;

    // determine format order and type by output format
    getFormatTypeOrder(sensor_output_format, formatOrder, fmtType);

    pSensorStaticInfo->mode_stats[scenario_id].sensorFormatOrder = formatOrder;
    pSensorStaticInfo->mode_stats[scenario_id].rawFmtType = fmtType;

    switch (pSensorDrv->getType_by_Scenario(
      (ACDK_SENSOR_OUTPUT_DATA_FORMAT_ENUM)sensor_output_format)) {
    case IMAGE_SENSOR_TYPE_RAW:
      pSensorStaticInfo->mode_stats[scenario_id].sensorType =
        SENSOR_TYPE_RAW;
      pSensorStaticInfo->mode_stats[scenario_id].rawSensorBit =
        RAW_SENSOR_10BIT;
      break;
    case IMAGE_SENSOR_TYPE_RAW8:
      pSensorStaticInfo->mode_stats[scenario_id].sensorType =
        SENSOR_TYPE_RAW;
      pSensorStaticInfo->mode_stats[scenario_id].rawSensorBit =
        RAW_SENSOR_8BIT;
      break;
    case IMAGE_SENSOR_TYPE_RAW12:
      pSensorStaticInfo->mode_stats[scenario_id].sensorType =
        SENSOR_TYPE_RAW;
      pSensorStaticInfo->mode_stats[scenario_id].rawSensorBit =
        RAW_SENSOR_12BIT;
      break;
    case IMAGE_SENSOR_TYPE_RAW14:
      pSensorStaticInfo->mode_stats[scenario_id].sensorType =
        SENSOR_TYPE_RAW;
      pSensorStaticInfo->mode_stats[scenario_id].rawSensorBit =
        RAW_SENSOR_14BIT;
      break;
    case IMAGE_SENSOR_TYPE_YUV:
    case IMAGE_SENSOR_TYPE_YCBCR:
      pSensorStaticInfo->mode_stats[scenario_id].sensorType =
        SENSOR_TYPE_YUV;
      pSensorStaticInfo->mode_stats[scenario_id].rawSensorBit =
        RAW_SENSOR_ERROR;
      break;
    case IMAGE_SENSOR_TYPE_RGB565:
      pSensorStaticInfo->mode_stats[scenario_id].sensorType =
        SENSOR_TYPE_RGB;
      pSensorStaticInfo->mode_stats[scenario_id].rawSensorBit =
        RAW_SENSOR_ERROR;
      break;
    case IMAGE_SENSOR_TYPE_JPEG:
      pSensorStaticInfo->mode_stats[scenario_id].sensorType =
        SENSOR_TYPE_JPEG;
      pSensorStaticInfo->mode_stats[scenario_id].rawSensorBit =
        RAW_SENSOR_ERROR;
      break;
    default:
      pSensorStaticInfo->mode_stats[scenario_id].sensorType =
        SENSOR_TYPE_UNKNOWN;
      pSensorStaticInfo->mode_stats[scenario_id].rawSensorBit =
        RAW_SENSOR_ERROR;
      break;
    }
  }

  #ifndef SENSOR_MODE_EXTEND
  pSensorStaticInfo->previewFrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].fps;
  pSensorStaticInfo->captureFrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].fps;
  pSensorStaticInfo->videoFrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].fps;
  pSensorStaticInfo->video1FrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO].fps;
  pSensorStaticInfo->video2FrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO].fps;
  pSensorStaticInfo->custom1FrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_CUSTOM1].fps;
  pSensorStaticInfo->custom2FrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_CUSTOM2].fps;
  pSensorStaticInfo->custom3FrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_CUSTOM3].fps;
  pSensorStaticInfo->custom4FrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_CUSTOM4].fps;
  pSensorStaticInfo->custom5FrameRate =
    pSensorStaticInfo->mode_stats[SENSOR_SCENARIO_ID_CUSTOM5].fps;
  #endif

  switch (pSensorDrv->getType()) {
    case IMAGE_SENSOR_TYPE_RAW:
      pSensorStaticInfo->sensorType = SENSOR_TYPE_RAW;
      pSensorStaticInfo->rawSensorBit = RAW_SENSOR_10BIT;
      break;
    case IMAGE_SENSOR_TYPE_RAW8:
      pSensorStaticInfo->sensorType = SENSOR_TYPE_RAW;
      pSensorStaticInfo->rawSensorBit = RAW_SENSOR_8BIT;
      break;
    case IMAGE_SENSOR_TYPE_RAW12:
      pSensorStaticInfo->sensorType = SENSOR_TYPE_RAW;
      pSensorStaticInfo->rawSensorBit = RAW_SENSOR_12BIT;
      break;
    case IMAGE_SENSOR_TYPE_RAW14:
      pSensorStaticInfo->sensorType = SENSOR_TYPE_RAW;
      pSensorStaticInfo->rawSensorBit = RAW_SENSOR_14BIT;
      break;
    case IMAGE_SENSOR_TYPE_YUV:
    case IMAGE_SENSOR_TYPE_YCBCR:
      pSensorStaticInfo->sensorType = SENSOR_TYPE_YUV;
      pSensorStaticInfo->rawSensorBit = RAW_SENSOR_ERROR;
      break;
    case IMAGE_SENSOR_TYPE_RGB565:
      pSensorStaticInfo->sensorType = SENSOR_TYPE_RGB;
      pSensorStaticInfo->rawSensorBit = RAW_SENSOR_ERROR;
      break;
    case IMAGE_SENSOR_TYPE_JPEG:
      pSensorStaticInfo->sensorType = SENSOR_TYPE_JPEG;
      pSensorStaticInfo->rawSensorBit = RAW_SENSOR_ERROR;
      break;
    default:
      pSensorStaticInfo->sensorType = SENSOR_TYPE_UNKNOWN;
      pSensorStaticInfo->rawSensorBit = RAW_SENSOR_ERROR;
      break;
  }

  /*
  switch (pInfo->SensorOutputDataFormat) {
    case SENSOR_OUTPUT_FORMAT_RAW_B:
    case SENSOR_OUTPUT_FORMAT_RAW8_B:
    case SENSOR_OUTPUT_FORMAT_RAW12_B:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_Gb:
    case SENSOR_OUTPUT_FORMAT_RAW8_Gb:
    case SENSOR_OUTPUT_FORMAT_RAW12_Gb:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_Gr:
    case SENSOR_OUTPUT_FORMAT_RAW8_Gr:
    case SENSOR_OUTPUT_FORMAT_RAW12_Gr:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_R:
    case SENSOR_OUTPUT_FORMAT_RAW8_R:
    case SENSOR_OUTPUT_FORMAT_RAW12_R:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_UYVY:
    case SENSOR_OUTPUT_FORMAT_CbYCrY:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_UYVY;
      break;
    case SENSOR_OUTPUT_FORMAT_VYUY:
    case SENSOR_OUTPUT_FORMAT_CrYCbY:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_VYUY;
      break;
    case SENSOR_OUTPUT_FORMAT_YUYV:
    case SENSOR_OUTPUT_FORMAT_YCbYCr:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_YUYV;
      break;
    case SENSOR_OUTPUT_FORMAT_YVYU:
    case SENSOR_OUTPUT_FORMAT_YCrYCb:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_YVYU;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_RWB_B:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_RWB;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_RWB_Wb:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_RWB;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_RWB_Wr:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_RWB;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_RWB_R:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_RWB;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_MONO:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_MONO;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_B:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_Gb:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_Gr:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_R:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_B:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL_HW_BAYER;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_Gb:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL_HW_BAYER;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_Gr:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL_HW_BAYER;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_R:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL_HW_BAYER;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_B:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL_BAYER;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_Gb:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL_BAYER;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_Gr:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL_BAYER;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_R:
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_4CELL_BAYER;
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    default:
      pSensorStaticInfo->sensorFormatOrder = SENSOR_FORMAT_ORDER_NONE;
      pSensorStaticInfo->rawFmtType = SENSOR_RAW_FMT_NONE;
      break;
  }
  */
  /*Use capture for default*/
  pSensorStaticInfo->sensorFormatOrder =
    pSensorStaticInfo->mode_stats[1].sensorFormatOrder;
  pSensorStaticInfo->rawFmtType =
    pSensorStaticInfo->mode_stats[1].rawFmtType;
  /// Add SENSOR_RAW_PD for 3A use to distinguish whether enable pdc table or
  /// not Note: Only pdaf sensor rather than dual pd need to enable pdc table
  /*0: NO PDAF, 1: PDAF Raw Data mode, 2:PDAF VC mode(Full), 3:PDAF VC
   * mode(Binning), 4: PDAF DualPD Raw Data mode, 5: PDAF DualPD VC mode*/
  if (pInfo->PDAF_Support == 1)
    pSensorStaticInfo->rawFmtType = SENSOR_RAW_PD;

  pSensorStaticInfo->iHDRSupport = pInfo->IHDR_Support;
  pSensorStaticInfo->PDAF_Support = pInfo->PDAF_Support;
  pSensorStaticInfo->HDR_Support = pInfo->HDR_Support;
  pSensorStaticInfo->RGBW_Support = pInfo->RGBW_Support;
  pSensorStaticInfo->aeShutDelayFrame = pInfo->AEShutDelayFrame;
  pSensorStaticInfo->aeSensorGainDelayFrame = pInfo->AESensorGainDelayFrame;
  pSensorStaticInfo->aeISPGainDelayFrame = pInfo->AEISPGainDelayFrame;
  pSensorStaticInfo->FrameTimeDelayFrame = pInfo->FrameTimeDelayFrame;
#ifndef SENSOR_MODE_EXTEND
  SensorStaticInfo* pS = pSensorStaticInfo;

  pS->previewDelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].delayFrame;
  pS->captureDelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].delayFrame;
  pS->videoDelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].delayFrame;
  pS->video1DelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO].delayFrame;

  pS->video2DelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO].delayFrame;
  pS->Custom1DelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM1].delayFrame;
  pS->Custom2DelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM2].delayFrame;
  pS->Custom3DelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM3].delayFrame;
  pS->Custom4DelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM4].delayFrame;
  pS->Custom5DelayFrame =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM5].delayFrame;
  pS->SensorGrabStartX_PRV =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_PRV =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_CAP =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_CAP =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_VD =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_VD =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_VD1 =
    pS->mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_VD1 =
    pS->mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_VD2 =
    pS->mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_VD2 =
    pS->mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_CST1 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM1].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_CST1 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM1].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_CST2 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM2].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_CST2 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM2].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_CST3 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM3].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_CST3 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM3].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_CST4 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM4].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_CST4 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM4].cropInfo.y2_tg_offset;
  pS->SensorGrabStartX_CST5 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM5].cropInfo.x2_tg_offset;
  pS->SensorGrabStartY_CST5 =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM5].cropInfo.y2_tg_offset;
  pS->previewWidth =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].cropInfo.w2_tg_size;
  pS->previewHeight =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_PREVIEW].cropInfo.h2_tg_size;
  pS->captureWidth =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo.w2_tg_size;
  pS->captureHeight =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo.h2_tg_size;
  pS->videoWidth =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].cropInfo.w2_tg_size;
  pS->videoHeight =
    pS->mode_stats[SENSOR_SCENARIO_ID_NORMAL_VIDEO].cropInfo.h2_tg_size;
  pS->video1Width =
    pS->mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO].cropInfo.w2_tg_size;
  pS->video1Height =
    pS->mode_stats[SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO].cropInfo.h2_tg_size;
  pS->video2Width =
    pS->mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO].cropInfo.w2_tg_size;
  pS->video2Height =
    pS->mode_stats[SENSOR_SCENARIO_ID_SLIM_VIDEO].cropInfo.h2_tg_size;
  pS->SensorCustom1Width =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM1].cropInfo.w2_tg_size;
  pS->SensorCustom1Height =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM1].cropInfo.h2_tg_size;
  pS->SensorCustom2Width =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM2].cropInfo.w2_tg_size;
  pS->SensorCustom2Height =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM2].cropInfo.h2_tg_size;
  pS->SensorCustom3Width =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM3].cropInfo.w2_tg_size;
  pS->SensorCustom3Height =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM3].cropInfo.h2_tg_size;
  pS->SensorCustom4Width =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM4].cropInfo.w2_tg_size;
  pS->SensorCustom4Height =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM4].cropInfo.h2_tg_size;
  pS->SensorCustom5Width =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM5].cropInfo.w2_tg_size;
  pS->SensorCustom5Height =
    pS->mode_stats[SENSOR_SCENARIO_ID_CUSTOM5].cropInfo.h2_tg_size;
#endif
  pSensorStaticInfo->iHDR_First_IS_LE = pInfo->IHDR_LE_FirstLine;
  pSensorStaticInfo->SensorModeNum = pInfo->SensorModeNum;
  pSensorStaticInfo->PerFrameCTL_Support = pInfo->PerFrameCTL_Support;
  pSensorStaticInfo->ZHDR_MODE = pInfo->ZHDR_Mode;

  if (pInfo->SensorHorFOV != 0) /*from sensor driver*/
    pSensorStaticInfo->horizontalViewAngle = pInfo->SensorHorFOV;
  if (pInfo->SensorVerFOV != 0)
    pSensorStaticInfo->verticalViewAngle = pInfo->SensorVerFOV;
  if (pInfo->SensorOrientation != 0)
    pSensorStaticInfo->SensorOrientation = pInfo->SensorOrientation;

  pSensorStaticInfo->sensorModuleID = pInfo->SensorModuleID;
  pSensorStaticInfo->OB_pedestal = pInfo->OB_pedestal;
  pSensorStaticInfo->Def_MirrorFlip = pInfo->Def_MirrorFlip;
  /*MY_LOGD("fov idx %d, hor %d, ver = %d orientation %d",
            idx,
            *pSensorStaticInfo->horizontalViewAngle,
            *pSensorStaticInfo->verticalViewAngle,
            pSensorStaticInfo->SensorOrientation);
  */
  pSensorStaticInfo->virtualChannelSupport = MFALSE;
  pSensorStaticInfo->sensorMBusCode = pSensorDrv->mbus_code();
}

MVOID
NSCam::NSHalSensor::HalSensorList::getFormatTypeOrder(
        MUINT sensor_output_format, MUINT &formatOrder, MUINT &fmtType) {
  fmtType = SENSOR_RAW_Bayer;

  switch (sensor_output_format) {
    case SENSOR_OUTPUT_FORMAT_RAW_B:
    case SENSOR_OUTPUT_FORMAT_RAW8_B:
    case SENSOR_OUTPUT_FORMAT_RAW12_B:
    case SENSOR_OUTPUT_FORMAT_RAW14_B:
    case SENSOR_OUTPUT_FORMAT_NV12:  // customized nv12 (raw8 in actual)
    case SENSOR_OUTPUT_FORMAT_NV21:  // customized nv21 (raw8 in actual)
    case SENSOR_OUTPUT_FORMAT_YUV_P010:  // customized p010 (raw10 in actual)
    case SENSOR_OUTPUT_FORMAT_YVU_P010:  // customized p010 (raw10 in actual)
      formatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_Gb:
    case SENSOR_OUTPUT_FORMAT_RAW8_Gb:
    case SENSOR_OUTPUT_FORMAT_RAW12_Gb:
    case SENSOR_OUTPUT_FORMAT_RAW14_Gb:
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_Gr:
    case SENSOR_OUTPUT_FORMAT_RAW8_Gr:
    case SENSOR_OUTPUT_FORMAT_RAW12_Gr:
    case SENSOR_OUTPUT_FORMAT_RAW14_Gr:
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_R:
    case SENSOR_OUTPUT_FORMAT_RAW8_R:
    case SENSOR_OUTPUT_FORMAT_RAW12_R:
    case SENSOR_OUTPUT_FORMAT_RAW14_R:
      formatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_UYVY:
    case SENSOR_OUTPUT_FORMAT_CbYCrY:
      formatOrder = SENSOR_FORMAT_ORDER_UYVY;
      break;
    case SENSOR_OUTPUT_FORMAT_VYUY:
    case SENSOR_OUTPUT_FORMAT_CrYCbY:
      formatOrder = SENSOR_FORMAT_ORDER_VYUY;
      break;
    case SENSOR_OUTPUT_FORMAT_YUYV:
    case SENSOR_OUTPUT_FORMAT_YCbYCr:
      formatOrder = SENSOR_FORMAT_ORDER_YUYV;
      break;
    case SENSOR_OUTPUT_FORMAT_YVYU:
    case SENSOR_OUTPUT_FORMAT_YCrYCb:
      formatOrder = SENSOR_FORMAT_ORDER_YVYU;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_RWB_B:
      fmtType = SENSOR_RAW_RWB;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_RWB_Wb:
      fmtType = SENSOR_RAW_RWB;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_RWB_Wr:
      fmtType = SENSOR_RAW_RWB;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_RWB_R:
      fmtType = SENSOR_RAW_RWB;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_MONO:
      formatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      fmtType = SENSOR_RAW_MONO;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_B:
      fmtType = SENSOR_RAW_4CELL;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_Gb:
      fmtType = SENSOR_RAW_4CELL;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_Gr:
      fmtType = SENSOR_RAW_4CELL;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_R:
      fmtType = SENSOR_RAW_4CELL;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_B:
      fmtType = SENSOR_RAW_4CELL_HW_BAYER;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_Gb:
      fmtType = SENSOR_RAW_4CELL_HW_BAYER;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_Gr:
      fmtType = SENSOR_RAW_4CELL_HW_BAYER;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_HW_BAYER_R:
      fmtType = SENSOR_RAW_4CELL_HW_BAYER;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_B:
      fmtType = SENSOR_RAW_4CELL_BAYER;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_B;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_Gb:
      fmtType = SENSOR_RAW_4CELL_BAYER;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gb;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_Gr:
      fmtType = SENSOR_RAW_4CELL_BAYER;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_Gr;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_R:
      fmtType = SENSOR_RAW_4CELL_BAYER;
      formatOrder = SENSOR_FORMAT_ORDER_RAW_R;
      break;
    case SENSOR_OUTPUT_FORMAT_SENSING_MODE_RAW_MONO:
    case SENSOR_OUTPUT_FORMAT_VIEWING_MODE_RAW_MONO:
      formatOrder = SENSOR_FORMAT_ORDER_MONO;
      fmtType = SENSOR_RAW_MONO;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW_IR:
      formatOrder = SENSOR_FORMAT_ORDER_NIR;
      fmtType = SENSOR_RAW_IR;
      break;
    case SENSOR_OUTPUT_FORMAT_RAW12_TOF:
      formatOrder = SENSOR_FORMAT_ORDER_NIR;
      fmtType = SENSOR_RAW_TOF;
      break;
    default:
      formatOrder = SENSOR_FORMAT_ORDER_NONE;
      fmtType = SENSOR_RAW_FMT_NONE;
      break;
  }
}


/******************************************************************************
 *
 ******************************************************************************/
MVOID NSCam::NSHalSensor::HalSensorList::buildSensorMetadata(
                                                    IMGSENSOR_SENSOR_IDX idx) {
  MINT64 exposureTime1 = 0x4000;
  MINT64 exposureTime2 = 0x4000;
  MUINT8 u8Para = 0;
  MINT32 s32Para = 0;
  MUINT32 scenario_id = SENSOR_SCENARIO_ID_MIN;

  // MY_LOGD("impBuildSensorInfo start!");

  IMetadata metadataA;
  SensorStaticInfo* pInfo = &sensorStaticInfo[idx];

  {
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_EXPOSURE_TIME);
    entryA.push_back(exposureTime1, NSCam::Type2Type<MINT64>());
    entryA.push_back(exposureTime2, NSCam::Type2Type<MINT64>());
    NSCam::MERROR err = metadataA.update(MTK_SENSOR_EXPOSURE_TIME, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_EXPOSURE_TIME err:%d", err);
    }
  }

  {  // using full size?
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION);
    scenario_id = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;

    MRect region1(
        MPoint(pInfo->mode_stats[scenario_id].cropInfo.x2_tg_offset,
             pInfo->mode_stats[scenario_id].cropInfo.y2_tg_offset),
        MSize(pInfo->mode_stats[scenario_id].cropInfo.w2_tg_size,
            pInfo->mode_stats[scenario_id].cropInfo.h2_tg_size));
    entryA.push_back(region1, NSCam::Type2Type<MRect>());
    NSCam::MERROR err =
        metadataA.update(MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION err:%d",
              err);
    }
  }

  {
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT);
    switch (pInfo->sensorFormatOrder) {
      case SENSOR_FORMAT_ORDER_RAW_B:
        u8Para = 0x3;  // BGGR
        break;
      case SENSOR_FORMAT_ORDER_RAW_Gb:
        u8Para = 0x2;  // GBRG
        break;
      case SENSOR_FORMAT_ORDER_RAW_Gr:
        u8Para = 0x1;  // GRBG
        break;
      case SENSOR_FORMAT_ORDER_RAW_R:
        u8Para = 0x0;  // RGGB
        break;
      case SENSOR_FORMAT_ORDER_NIR:
        u8Para = 0x6;  // NIR
        break;
      default:
        u8Para = 0x4;  // BGR not bayer
        break;
    }
    entryA.push_back(u8Para, NSCam::Type2Type<MUINT8>());
    NSCam::MERROR err =
        metadataA.update(MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT, entryA);
    if (err != 0) {
      MY_LOGE(
          "IMetadata::update() MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT err:%d",
          err);
    }
  }

  {  // need to add query from kernel
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_EXPOSURE_TIME_RANGE);
    entryA.push_back(3000, NSCam::Type2Type<MINT64>());
    entryA.push_back(3000000000, NSCam::Type2Type<MINT64>());
    NSCam::MERROR err =
        metadataA.update(MTK_SENSOR_INFO_EXPOSURE_TIME_RANGE, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_EXPOSURE_TIME_RANGE err:%d",
              err);
    }
  }

  {  // need to add query from kernel
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_MAX_FRAME_DURATION);
    entryA.push_back(50000000000, NSCam::Type2Type<MINT64>());
    NSCam::MERROR err =
        metadataA.update(MTK_SENSOR_INFO_MAX_FRAME_DURATION, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_MAX_FRAME_DURATION err:%d",
              err);
    }
  }

  {  // need to add query from kernel
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_PHYSICAL_SIZE);
    entryA.push_back(5.82, NSCam::Type2Type<MFLOAT>());
    entryA.push_back(4.76, NSCam::Type2Type<MFLOAT>());
    NSCam::MERROR err = metadataA.update(MTK_SENSOR_INFO_PHYSICAL_SIZE, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_PHYSICAL_SIZE err:%d", err);
    }
  }

  {  // need to add query from kernel
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_PIXEL_ARRAY_SIZE);
    MSize Size1(4000, 3000);
    entryA.push_back(Size1, NSCam::Type2Type<MSize>());
    NSCam::MERROR err =
        metadataA.update(MTK_SENSOR_INFO_PIXEL_ARRAY_SIZE, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_PIXEL_ARRAY_SIZE err:%d",
              err);
    }
  }

  {  // need to add query from kernel
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_WHITE_LEVEL);
    switch (pInfo->rawSensorBit) {
      case RAW_SENSOR_8BIT:
        s32Para = 256;
        break;
      case RAW_SENSOR_10BIT:
        s32Para = 1024;
        break;
      case RAW_SENSOR_12BIT:
        s32Para = 4096;
        break;
      case RAW_SENSOR_14BIT:
        s32Para = 16384;
        break;
      default:
        s32Para = 256;
        break;
    }
    entryA.push_back(s32Para, NSCam::Type2Type<MINT32>());
    NSCam::MERROR err = metadataA.update(MTK_SENSOR_INFO_WHITE_LEVEL, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_WHITE_LEVEL err:%d", err);
    }
  }

  {
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_ORIENTATION);
    entryA.push_back(static_cast<MINT32>(pInfo->orientationAngle),
                     NSCam::Type2Type<MINT32>());
    NSCam::MERROR err = metadataA.update(MTK_SENSOR_INFO_ORIENTATION, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_ORIENTATION err:%d", err);
    }
  }

  {
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_PACKAGE);


    for (scenario_id = SENSOR_SCENARIO_ID_MIN;
        scenario_id < SENSOR_SCENARIO_ID_MAX; scenario_id++) {
        IMetadata metadataB;
        {
            NSCam::IMetadata::IEntry entryB(MTK_SENSOR_INFO_SCENARIO_ID);
            entryB.push_back(static_cast<MINT32>(scenario_id),
                             NSCam::Type2Type<MINT32>());
            NSCam::MERROR err =
                metadataB.update(MTK_SENSOR_INFO_SCENARIO_ID, entryB);
            if (err != 0) {
              MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_SCENARIO_ID err:%d",
                      err);
            }
        }

        {
            NSCam::IMetadata::IEntry entryB(MTK_SENSOR_INFO_FRAME_RATE);
            entryB.push_back(static_cast<MINT32>(
                             pInfo->mode_stats[scenario_id].fps),
                             NSCam::Type2Type<MINT32>());
            NSCam::MERROR err =
                metadataB.update(MTK_SENSOR_INFO_FRAME_RATE, entryB);
            if (err != 0) {
              MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_FRAME_RATE err:%d",
                      err);
            }
        }

        {
            NSCam::IMetadata::IEntry entryB(MTK_SENSOR_INFO_REAL_OUTPUT_SIZE);
            MSize size1(
                pInfo->mode_stats[scenario_id].cropInfo.w2_tg_size,
                pInfo->mode_stats[scenario_id].cropInfo.h2_tg_size);
            entryB.push_back(size1, NSCam::Type2Type<MSize>());
            NSCam::MERROR err =
                metadataB.update(MTK_SENSOR_INFO_REAL_OUTPUT_SIZE, entryB);
            if (err != 0) {
              MY_LOGE(
                  "IMetadata::update() MTK_SENSOR_INFO_REAL_OUTPUT_SIZE err:%d",
                  err);
            }
        }

        {
            NSCam::IMetadata::IEntry entryB(
              MTK_SENSOR_INFO_OUTPUT_REGION_ON_ACTIVE_ARRAY);
            MRect region1(MPoint(0, 0),
            MSize(
                pInfo->mode_stats[scenario_id].cropInfo.w2_tg_size,
                pInfo->mode_stats[scenario_id].cropInfo.h2_tg_size));
            entryB.push_back(region1, NSCam::Type2Type<MRect>());
            NSCam::MERROR err =
                metadataB.update(MTK_SENSOR_INFO_OUTPUT_REGION_ON_ACTIVE_ARRAY,
                        entryB);
            if (err != 0) {
              MY_LOGE(
                  "IMetadata::update() OUTPUT_REGION_ON_ACTIVE_ARRAY err:%d",
                  err);
            }
        }

        entryA.push_back(metadataB, NSCam::Type2Type<NSCam::IMetadata>());
    }
    NSCam::MERROR err = metadataA.update(MTK_SENSOR_INFO_PACKAGE, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_PACKAGE err:%d", err);
    }
  }
  metadataA.sort();

  // MY_LOGD("impBuildSensorInfo end!");
}

/******************************************************************************
 *
 ******************************************************************************/
static MBOOL impConstructStaticMetadata_by_SymbolName(
    std::string const& s8Symbol,
    NSCam::NSHalSensor::Info const& rInfo,
    NSCam::IMetadata& rMetadata) {
  typedef MBOOL (*PFN_T)(
    NSCam::IMetadata & metadata,
    NSCam::NSHalSensor::Info const& info);

  PFN_T pfn;
  MBOOL ret = MTRUE;

  std::stringstream sstream;
  sstream << "libcam.halsensor.so";
  std::string s8LibPath = sstream.str();
  void* handle = ::dlopen(s8LibPath.c_str(), RTLD_GLOBAL);

  if (!handle) {
    char const* err_str = ::dlerror();
    MY_LOGW("dlopen library=%s %s", s8LibPath.c_str(),
            err_str ? err_str : "unknown");
    ret = MFALSE;
    goto lbExit;
  }
  pfn = (PFN_T)::dlsym(handle, s8Symbol.c_str());
  if (!pfn) {
    // MY_LOGW("%s not found", s8Symbol.c_str());
    ret = MFALSE;
    goto lbExit;
  }

  ret = pfn(rMetadata, rInfo);
  MY_LOGW_IF(!ret, "%s fail", s8Symbol.c_str());

lbExit:
  if (handle) {
    if (::dlclose(handle))
      MY_LOGW("dlclose failed");
    handle = NULL;
  }
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
static char const* const kStaticMetadataTypeNames[] = {
    "LENS",    "SENSOR", "TUNING_3A", "FLASHLIGHT", "SCALER",
    "FEATURE", "CAMERA", "REQUEST",   NULL};

/******************************************************************************
 *
 ******************************************************************************/
static MBOOL impBuildStaticInfo(
  NSCam::NSHalSensor::Info const& rInfo, NSCam::IMetadata& rMetadata) {
  std::stringstream sstream;
  for (unsigned int i = 0; NULL != kStaticMetadataTypeNames[i]; i++) {
    char const* const pTypeName = kStaticMetadataTypeNames[i];

    MBOOL status = MTRUE;
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_DEVICE_" << pTypeName << "_"
            << rInfo.getSensorDrvName().c_str();
    std::string const s8Symbol_Sensor = sstream.str();
    status = impConstructStaticMetadata_by_SymbolName(s8Symbol_Sensor, rInfo,
                                                      rMetadata);
    if (MTRUE == status) {
      continue;
    }

    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_DEVICE_" << pTypeName << "_"
            << "COMMON";
    std::string const s8Symbol_Common = sstream.str();
    status = impConstructStaticMetadata_by_SymbolName(s8Symbol_Common, rInfo,
                                                      rMetadata);
    if (MTRUE == status) {
      continue;
    }

    MY_LOGE_IF(0, "Fail for both %s & %s", s8Symbol_Sensor.c_str(),
               s8Symbol_Common.c_str());
  }

  for (unsigned int i = 0; NULL != kStaticMetadataTypeNames[i]; i++) {
    char const* const pTypeName = kStaticMetadataTypeNames[i];

    MBOOL status = MTRUE;

    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PROJECT_" << pTypeName
            << "_" << rInfo.getSensorDrvName().c_str();
    std::string const s8Symbol_Sensor = sstream.str();
    status = impConstructStaticMetadata_by_SymbolName(s8Symbol_Sensor, rInfo,
                                                      rMetadata);
    if (MTRUE == status) {
      continue;
    }

    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PROJECT_" << pTypeName
            << "_"
            << "COMMON";
    std::string const s8Symbol_Common = sstream.str();
    status = impConstructStaticMetadata_by_SymbolName(s8Symbol_Common, rInfo,
                                                      rMetadata);
    if (MTRUE == status) {
      continue;
    }

    MY_LOGE_IF(0, "Fail for both %s & %s", s8Symbol_Sensor.c_str(),
               s8Symbol_Common.c_str());
  }

  return MTRUE;
}

/******************************************************************************
 *
 ******************************************************************************/
static char const* const kCommonStaticMetadataNames[] = {
    // MODULE
    "CAMERA", "CONTROL_AE", "CONTROL_AF", "CONTROL_AWB", "TUNING", "FLASHLIGHT",
    "SENSOR", "LENS",
    // // PROJECT
    // "AVAILABLE_KEYS",
    // "FEATURE",
    // "MULTICAM",
    // "REQUEST",
    // "SCALER",
    // "VENDOR",
    NULL};

/******************************************************************************
 *
 ******************************************************************************/
static char const* const kPlatformStaticMetadataNames[] = {"MODULE", "LENS",
                                                           // "MOD_OVERWRITE"
                                                           // "PROJECT",
                                                           // // "PRO_OVERWRITE"
                                                           NULL};

/******************************************************************************
 *
 ******************************************************************************/
static char const* const kPlatformOverwriteStaticMetadataNames[] = {
    // "MODULE"
    // "LENS",
    "MOD_OVERWRITE",
    // // "PROJECT",
    // "PRO_OVERWRITE",
    NULL};

enum {
  COMMON_COMMON = 0x1,
  COMMON_SENSOR = 0x1 << 1,
  PLATFORM_COMMON = 0x1 << 2,
  PLATFORM_SENSOR = 0x1 << 3,
  PROJECT_COMMON = 0x1 << 4,
  PROJECT_SENSOR = 0x1 << 5,
};

static MBOOL impBuildStaticInfo_v1(
  NSCam::NSHalSensor::Info const& rInfo, NSCam::IMetadata& rMetadata) {
  // step1. config common setting
  std::stringstream sstream;
  sstream << "<load custom folder>\n\tSTATIC_COMMON: ";
  std::string strResult = sstream.str();
  for (unsigned int i = 0; NULL != kCommonStaticMetadataNames[i]; i++) {
    char const* const pTypeName = kCommonStaticMetadataNames[i];
    int32_t loadResult = 0;
    MBOOL status = MTRUE;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_COMMON_" << pTypeName << "_"
            << "COMMON";
    std::string const s8Symbol_Common = sstream.str();
    status = impConstructStaticMetadata_by_SymbolName(s8Symbol_Common, rInfo,
                                                      rMetadata);
    if (status == MTRUE)
      loadResult |= COMMON_COMMON;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_COMMON_" << pTypeName << "_"
            << rInfo.getSensorDrvName().c_str();
    std::string const s8Symbol_Sensor = sstream.str();
    status = impConstructStaticMetadata_by_SymbolName(s8Symbol_Sensor, rInfo,
                                                      rMetadata);
    if (status == MTRUE)
      loadResult |= COMMON_SENSOR;
    //
    sstream.str("");
    sstream << "[" << pTypeName << "]:" << loadResult << "; ";
    strResult += sstream.str();
  }

  //
  sstream.str("");
  sstream << "\n\tSTATIC_PLATFORM: ";
  strResult += sstream.str();
  for (unsigned int i = 0; NULL != kPlatformStaticMetadataNames[i]; i++) {
    char const* const pTypeName = kPlatformStaticMetadataNames[i];
    int32_t loadResult = 0;
    MBOOL status_d = MTRUE, status_s = MTRUE;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PLATFORM_" << pTypeName
            << "_"
            << "DEFAULT";
    std::string const s8Symbol_Common = sstream.str();
    status_d = impConstructStaticMetadata_by_SymbolName(s8Symbol_Common, rInfo,
                                                        rMetadata);
    if (status_d == MTRUE)
      loadResult |= PLATFORM_COMMON;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PLATFORM_" << pTypeName
            << "_" << rInfo.getSensorDrvName().c_str();
    std::string const s8Symbol_Sensor = sstream.str();
    status_s = impConstructStaticMetadata_by_SymbolName(s8Symbol_Sensor, rInfo,
                                                        rMetadata);
    if (status_s == MTRUE)
      loadResult |= PLATFORM_SENSOR;
    //
    sstream.str("");
    sstream << "[" << pTypeName << "]:" << loadResult << "; ";
    strResult += sstream.str();
    if (status_s != MTRUE && status_d != MTRUE) {
      MY_LOGE("%s", strResult.c_str());
      return MFALSE;
    }
  }
  //
  sstream.str("");
  sstream << "\n\tSTATIC_PROJECT: ";
  strResult += sstream.str();
  for (unsigned int i = 0; NULL != kPlatformStaticMetadataNames[i]; i++) {
    char const* const pTypeName = kPlatformStaticMetadataNames[i];
    int32_t loadResult = 0;
    MBOOL status_d = MTRUE, status_s = MTRUE;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PROJECT_V1_" << pTypeName
            << "_"
            << "DEFAULT";
    std::string const s8Symbol_Common = sstream.str();
    status_d = impConstructStaticMetadata_by_SymbolName(s8Symbol_Common, rInfo,
                                                        rMetadata);
    if (status_d == MTRUE)
      loadResult |= PROJECT_COMMON;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PROJECT_V1_" << pTypeName
            << "_" << rInfo.getSensorDrvName().c_str();
    std::string const s8Symbol_Sensor = sstream.str();
    status_s = impConstructStaticMetadata_by_SymbolName(s8Symbol_Sensor, rInfo,
                                                        rMetadata);
    if (status_s == MTRUE)
      loadResult |= PROJECT_SENSOR;
    //
    sstream.str("");
    sstream << "[" << pTypeName << "]:" << loadResult << "; ";
    strResult += sstream.str();
  }
  //
  MY_LOGI("%s", strResult.c_str());
#if 1  // design for backward compatible
  for (unsigned int i = 0; NULL != kStaticMetadataTypeNames[i]; i++) {
    char const* const pTypeName = kStaticMetadataTypeNames[i];
    MBOOL status = MTRUE;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PROJECT_" << pTypeName
            << "_" << rInfo.getSensorDrvName().c_str();
    std::string const s8Symbol_Sensor = sstream.str();
    status = impConstructStaticMetadata_by_SymbolName(s8Symbol_Sensor, rInfo,
                                                      rMetadata);
    if (MTRUE == status) {
      MY_LOGW("project configuration exists!");
      return MFALSE;
    }
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PROJECT_" << pTypeName
            << "_"
            << "COMMON";
    std::string const s8Symbol_Common = sstream.str();
    status = impConstructStaticMetadata_by_SymbolName(s8Symbol_Common, rInfo,
                                                      rMetadata);
    if (MTRUE == status) {
      MY_LOGW("project configuration exists!");
      return MFALSE;
    }
  }
#endif
  return MTRUE;
}

static MBOOL impBuildStaticInfo_v1_overwrite(
  NSCam::NSHalSensor::Info const& rInfo,
  NSCam::IMetadata& rMetadata) {
  // step1. config common setting
  std::stringstream sstream;
  sstream << "<load custom folder - overwrite>\n\tSTATIC_PLATFORM: ";
  std::string strResult = sstream.str();
  for (unsigned int i = 0; NULL != kPlatformOverwriteStaticMetadataNames[i];
       i++) {
    char const* const pTypeName = kPlatformOverwriteStaticMetadataNames[i];
    int32_t loadResult = 0;
    MBOOL status_d = MTRUE, status_s = MTRUE;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PLATFORM_" << pTypeName
            << "_"
            << "DEFAULT";
    std::string const s8Symbol_Common = sstream.str();
    status_d = impConstructStaticMetadata_by_SymbolName(s8Symbol_Common, rInfo,
                                                        rMetadata);
    if (status_d == MTRUE)
      loadResult |= PLATFORM_COMMON;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PLATFORM_" << pTypeName
            << "_" << rInfo.getSensorDrvName().c_str();
    std::string const s8Symbol_Sensor = sstream.str();
    status_s = impConstructStaticMetadata_by_SymbolName(s8Symbol_Sensor, rInfo,
                                                        rMetadata);
    if (status_s == MTRUE)
      loadResult |= PLATFORM_SENSOR;
    //
    sstream.str("");
    sstream << "[" << pTypeName << "]:" << loadResult << "; ";
    strResult += sstream.str();
  }
  //
  sstream.str("");
  sstream << "\n\tSTATIC_PROJECT: ";
  strResult += sstream.str();
  for (unsigned int i = 0; NULL != kPlatformOverwriteStaticMetadataNames[i];
       i++) {
    char const* const pTypeName = kPlatformOverwriteStaticMetadataNames[i];
    int32_t loadResult = 0;
    MBOOL status_d = MTRUE, status_s = MTRUE;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PROJECT_V1_" << pTypeName
            << "_"
            << "DEFAULT";
    std::string const s8Symbol_Common = sstream.str();
    status_d = impConstructStaticMetadata_by_SymbolName(s8Symbol_Common, rInfo,
                                                        rMetadata);
    if (status_d == MTRUE)
      loadResult |= PROJECT_COMMON;
    //
    sstream.str("");
    sstream << PREFIX_FUNCTION_STATIC_METADATA << "_PROJECT_V1_" << pTypeName
            << "_" << rInfo.getSensorDrvName().c_str();
    std::string const s8Symbol_Sensor = sstream.str();
    status_s = impConstructStaticMetadata_by_SymbolName(s8Symbol_Sensor, rInfo,
                                                        rMetadata);
    if (status_s == MTRUE)
      loadResult |= PROJECT_SENSOR;
    //
    sstream.str("");
    sstream << "[" << pTypeName << "]:" << loadResult << "; ";
    strResult += sstream.str();
  }
  //
  MY_LOGI("%s", strResult.c_str());
  return MTRUE;
}

/******************************************************************************
 *
 ******************************************************************************/
static void updateAFData(NSCam::IMetadata& rMetadata) {
  auto eMinFocusDistance =
      rMetadata.entryFor(MTK_LENS_INFO_MINIMUM_FOCUS_DISTANCE);
  if (eMinFocusDistance.isEmpty()) {
    MY_LOGF("MTK_LENS_INFO_MINIMUM_FOCUS_DISTANCE must not empty");
  } else {
    MFLOAT value = eMinFocusDistance.itemAt(0, NSCam::Type2Type<MFLOAT>());
    if (value != .0f) {  // not fixed focus, update
      // MY_LOGD("MTK_LENS_INFO_MINIMUM_FOCUS_DISTANCE: %f, add AF modes &
      // regions", value);
      // MTK_CONTROL_AF_AVAILABLE_MODES
      NSCam::IMetadata::IEntry afAvailableModes(MTK_CONTROL_AF_AVAILABLE_MODES);
      afAvailableModes.push_back(static_cast<MUINT8>(MTK_CONTROL_AF_MODE_OFF),
                                 NSCam::Type2Type<MUINT8>());
      afAvailableModes.push_back(static_cast<MUINT8>(MTK_CONTROL_AF_MODE_AUTO),
                                 NSCam::Type2Type<MUINT8>());
      afAvailableModes.push_back(static_cast<MUINT8>(MTK_CONTROL_AF_MODE_MACRO),
                                 NSCam::Type2Type<MUINT8>());
      afAvailableModes.push_back(
        static_cast<MUINT8>(MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO),
                                 NSCam::Type2Type<MUINT8>());
      afAvailableModes.push_back(
        static_cast<MUINT8>(MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE),
                                 NSCam::Type2Type<MUINT8>());
      // afAvailableModes.push_back(MTK_CONTROL_AF_MODE_EDOF,
      // NSCam::Type2Type<MUINT8>() );
      NSCam::MERROR err =
          rMetadata.update(afAvailableModes.tag(), afAvailableModes);
      if (err != 0) {
        MY_LOGE("IMetadata::update() tag err:%d", err);
      }

      // MTK_CONTROL_MAX_REGIONS
      NSCam::IMetadata::IEntry maxRegions(MTK_CONTROL_MAX_REGIONS);
      maxRegions.push_back(1, NSCam::Type2Type<MINT32>());
      maxRegions.push_back(0, NSCam::Type2Type<MINT32>());
      maxRegions.push_back(1, NSCam::Type2Type<MINT32>());
      err = rMetadata.update(maxRegions.tag(), maxRegions);
      if (err != 0) {
        MY_LOGE("IMetadata::update() maxRegions.tag err:%d", err);
      }
    }
  }
}

static void checkSensorData(NSCam::IMetadata& rMetadata) {
  auto eSensor_sensitvity =
      rMetadata.entryFor(MTK_SENSOR_INFO_SENSITIVITY_RANGE);
  if (eSensor_sensitvity.isEmpty()) {
    MY_LOGF(
        "MTK_SENSOR_INFO_SENSITIVITY_RANGE should not be empty, check sensor "
        "metadata's exitence");
  }
  auto eSensor_physical_size =
      rMetadata.entryFor(MTK_SENSOR_INFO_PHYSICAL_SIZE);
  if (eSensor_physical_size.isEmpty()) {
    MY_LOGF(
        "MTK_SENSOR_INFO_PHYSICAL_SIZE should not be empty, check sensor "
        "metadata's exitence");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
NSCam::NSHalSensor::HalSensorList::buildStaticInfo(
  NSCam::NSHalSensor::Info const& rInfo, NSCam::IMetadata& rMetadata) const {
  const SensorStaticInfo* pInfo =
      &sensorStaticInfo[rInfo.getDeviceId()];
  MUINT32 scenario_id = SENSOR_SCENARIO_ID_MIN;

  MUINT8 u8Para = 0;

#if MTKCAM_CUSTOM_METADATA_COMMON
  bool v1 = true;
  if (NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.camera.static_meta.version", 1) != 0) {
    if (!impBuildStaticInfo_v1(rInfo, rMetadata)) {
      v1 = false;
      MY_LOGW("V1: Fail to build static info for %s index:%d type:%d",
              rInfo.getSensorDrvName().c_str(), rInfo.getDeviceId(),
              rInfo.getSensorType());
    } else {
      checkSensorData(rMetadata);
      updateAFData(rMetadata);
      goto lbLoadDone;
    }
  }
#endif

  if (!impBuildStaticInfo(rInfo, rMetadata)) {
    MY_LOGE("Fail to build static info for %s index:%d",
            rInfo.getSensorDrvName().c_str(), rInfo.getDeviceId());
    // return  MFALSE;
  }

lbLoadDone:
  // METEDATA Ref: system/media/camera/docs/docs.html
  // using full size
  {
    scenario_id = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION);
    MRect region1(MPoint(pInfo->mode_stats[scenario_id].cropInfo.x2_tg_offset,
                         pInfo->mode_stats[scenario_id].cropInfo.y2_tg_offset),
                  MSize(pInfo->mode_stats[scenario_id].cropInfo.w2_tg_size,
                        pInfo->mode_stats[scenario_id].cropInfo.h2_tg_size));
    entryA.push_back(region1, NSCam::Type2Type<MRect>());
    NSCam::MERROR err =
        rMetadata.update(MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION err:%d",
              err);
    }

    MY_LOGD("MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION(%d, %d, %d, %d)",
            pInfo->mode_stats[scenario_id].cropInfo.x2_tg_offset,
            pInfo->mode_stats[scenario_id].cropInfo.y2_tg_offset,
            pInfo->mode_stats[scenario_id].cropInfo.w2_tg_size,
            pInfo->mode_stats[scenario_id].cropInfo.h2_tg_size);
  }
  // using full size(No correction)
  {
    scenario_id = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    NSCam::IMetadata::IEntry entryA(
      MTK_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE);
    entryA.push_back(pInfo->mode_stats[scenario_id].cropInfo.x2_tg_offset,
                     NSCam::Type2Type<MINT32>());
    entryA.push_back(pInfo->mode_stats[scenario_id].cropInfo.y2_tg_offset,
                     NSCam::Type2Type<MINT32>());
    entryA.push_back(pInfo->mode_stats[scenario_id].cropInfo.w2_tg_size,
                     NSCam::Type2Type<MINT32>());
    entryA.push_back(pInfo->mode_stats[scenario_id].cropInfo.h2_tg_size,
                     NSCam::Type2Type<MINT32>());
    NSCam::MERROR err =
        rMetadata.update(MTK_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE,
                entryA);
    if (err != 0) {
      MY_LOGE(
           "IMetadata::update() PRE_CORRECTION_ACTIVE_ARRAY_SIZE err:%d",
           err);
    }

    MY_LOGD("MTK_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE(%d, %d, %d, %d)",
            pInfo->mode_stats[scenario_id].cropInfo.x2_tg_offset,
            pInfo->mode_stats[scenario_id].cropInfo.y2_tg_offset,
            pInfo->mode_stats[scenario_id].cropInfo.w2_tg_size,
            pInfo->mode_stats[scenario_id].cropInfo.h2_tg_size);
  }
  // Pixel arry
  {
    ImgSensorDrv* const pSensorDrv =
        ImgSensorDrv::getInstance((IMGSENSOR_SENSOR_IDX)rInfo.getDeviceId());

    if (!pSensorDrv) {
      MY_LOGE("getInstance fail");
      return MFALSE;
    }
    scenario_id = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_PIXEL_ARRAY_SIZE);
    MSize Size1(pInfo->mode_stats[scenario_id].cropInfo.w2_tg_size +
                    2 * pInfo->mode_stats[scenario_id].cropInfo.x2_tg_offset,
                pInfo->mode_stats[scenario_id].cropInfo.h2_tg_size +
                    2 * pInfo->mode_stats[scenario_id].cropInfo.y2_tg_offset);

    entryA.push_back(Size1, NSCam::Type2Type<MSize>());
    NSCam::MERROR err =
        rMetadata.update(MTK_SENSOR_INFO_PIXEL_ARRAY_SIZE, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_PIXEL_ARRAY_SIZE err:%d",
              err);
    }
  }
  // Color filter
  {
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT);
    switch (pInfo->sensorFormatOrder) {
      case SENSOR_FORMAT_ORDER_RAW_B:
        u8Para = 0x3;  // BGGR
        break;
      case SENSOR_FORMAT_ORDER_RAW_Gb:
        u8Para = 0x2;  // GBRG
        break;
      case SENSOR_FORMAT_ORDER_RAW_Gr:
        u8Para = 0x1;  // GRBG
        break;
      case SENSOR_FORMAT_ORDER_RAW_R:
        u8Para = 0x0;  // RGGB
        break;
      case SENSOR_FORMAT_ORDER_NIR:
        u8Para = 0x6;  // NIR
        break;
      default:
        u8Para = 0x4;  // BGR not bayer
        break;
    }
    entryA.push_back(u8Para, NSCam::Type2Type<MUINT8>());
    NSCam::MERROR err =
        rMetadata.update(MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT, entryA);
    if (err != 0) {
      MY_LOGE(
          "IMetadata::update() MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT err:%d",
          err);
    }
  }
  // Orientation
  {
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_INFO_ORIENTATION);
    entryA.push_back(static_cast<MINT32>(pInfo->orientationAngle),
                     NSCam::Type2Type<MINT32>());
    NSCam::MERROR err = rMetadata.update(MTK_SENSOR_INFO_ORIENTATION, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_INFO_ORIENTATION err:%d", err);
    }

    // NSCam::IMetadata::IEntry entryB(MTK_SENSOR_INFO_WANTED_ORIENTATION);
    // entryB.push_back(static_cast<MINT32>(pInfo->orientationAngle),
    // NSCam::Type2Type<MINT32>());
    // rMetadata.update(MTK_SENSOR_INFO_WANTED_ORIENTATION, entryB);
  }

  // AOSP Orientation & Facing
  {
    NSCam::IMetadata::IEntry entryA(MTK_SENSOR_ORIENTATION);
    entryA.push_back(static_cast<MINT32>(pInfo->orientationAngle),
                     NSCam::Type2Type<MINT32>());
    NSCam::MERROR err = rMetadata.update(MTK_SENSOR_ORIENTATION, entryA);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_SENSOR_ORIENTATION err:%d", err);
    }

    NSCam::IMetadata::IEntry entryB(MTK_LENS_FACING);
    if (pInfo->facingDirection == 0)
      entryB.push_back(static_cast<MUINT8>(MTK_LENS_FACING_BACK),
                       NSCam::Type2Type<MUINT8>());
    else
      entryB.push_back(static_cast<MUINT8>(MTK_LENS_FACING_FRONT),
                       NSCam::Type2Type<MUINT8>());

    err = rMetadata.update(MTK_LENS_FACING, entryB);
    if (err != 0) {
      MY_LOGE("IMetadata::update() MTK_LENS_FACING err:%d", err);
    }
  }
#if 0  // DEVICE_INFO_AUTO_GEN
  {
    unsigned int max_gain = 0;
    unsigned int min_gain = 0;
    unsigned int max_gain_by_scenario = 0;
    unsigned int min_gain_by_scenario = 0;
    unsigned int min_shutter = 0;
    unsigned int min_shutter_by_scenario = 0;
    unsigned int gain_step = 0;
    unsigned int min_gain_iso = 0;
    unsigned int gain_type = 0;

    ImgSensorDrv* const pSensorDrv =
        ImgSensorDrv::getInstance((IMGSENSOR_SENSOR_IDX)rInfo.getDeviceId());
    MUINT32 scenario = SENSOR_SCENARIO_ID_MIN;
    for (; scenario < SENSOR_SCENARIO_ID_MAX scenario++) {
      max_gain_by_scenario = 0;
      min_gain_by_scenario = 0;
      pSensorDrv->sendCommand(
          CMD_SENSOR_GET_GAIN_RANGE_BY_SCENARIO, (MUINTPTR)&scenario,
          (MUINTPTR)&min_gain_by_scenario, (MUINTPTR)&max_gain_by_scenario);
      if (min_gain_by_scenario != 0 && max_gain_by_scenario != 0) {
        if (min_gain == 0 || min_gain_by_scenario > min_gain)
          min_gain = min_gain_by_scenario;
        if (max_gain == 0 || max_gain_by_scenario < max_gain)
          max_gain = max_gain_by_scenario;
      }
      pSensorDrv->sendCommand(CMD_SENSOR_GET_MIN_SHUTTER_BY_SCENARIO,
                              (MUINTPTR)&scenario,
                              (MUINTPTR)&min_shutter_by_scenario, 0);
      if (min_shutter_by_scenario != 0)
        if (min_shutter == 0 || min_shutter_by_scenario > min_shutter)
          min_shutter = min_shutter_by_scenario;
    }
    pSensorDrv->sendCommand(CMD_SENSOR_GET_BASE_GAIN_ISO_AND_STEP,
                            (MUINTPTR)&min_gain_iso, (MUINTPTR)&gain_step,
                            (MUINTPTR)&gain_type);
  }
#endif
  // Sensor manual add tag list
  {
    NSCam::IMetadata::IEntry entryA(
      MTK_MULTI_CAM_FEATURE_SENSOR_MANUAL_UPDATED);
    entryA.push_back(static_cast<MINT64>(MTK_SENSOR_INFO_ACTIVE_ARRAY_REGION),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(
      MTK_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(MTK_SENSOR_INFO_PIXEL_ARRAY_SIZE),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(
      MTK_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(MTK_SENSOR_INFO_ORIENTATION),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(MTK_SENSOR_INFO_WANTED_ORIENTATION),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(MTK_SENSOR_ORIENTATION),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(MTK_LENS_FACING),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(MTK_CONTROL_AF_AVAILABLE_MODES),
                     NSCam::Type2Type<MINT64>());
    entryA.push_back(static_cast<MINT64>(MTK_CONTROL_MAX_REGIONS),
                     NSCam::Type2Type<MINT64>());
    NSCam::MERROR err =
        rMetadata.update(MTK_MULTI_CAM_FEATURE_SENSOR_MANUAL_UPDATED, entryA);
    if (err != 0) {
      MY_LOGE(
       "IMetadata::update() MTK_MULTI_CAM_FEATURE_SENSOR_MANUAL_UPDATED err:%d",
       err);
    }
  }

#if MTKCAM_CUSTOM_METADATA_COMMON
  if (v1)
    impBuildStaticInfo_v1_overwrite(rInfo, rMetadata);
#endif

  rMetadata.sort();

  return MTRUE;
}

MVOID
NSCam::NSHalSensor::HalSensorList::setSensorIdxMapping(
    std::unordered_map<MUINT, MUINT> const& sensorIdxMapping) {
  std::lock_guard _l(mIdMappingMutex);
  mSensorIdxMapping = sensorIdxMapping;
}

MUINT
NSCam::NSHalSensor::HalSensorList::sensorIdx2PhyDeviceId(
    MUINT const sensorIdx) const {
  std::lock_guard _l(mIdMappingMutex);
  for (const auto &iter : mSensorIdxMapping) {
    auto phyDeviceId = iter.first;
    if (sensorIdx == mSensorIdxMapping.at(phyDeviceId))
      return phyDeviceId;
  }
  MY_LOGE("sensorIdx: %u NOT found in SensorIdxMap", sensorIdx);
  return sensorIdx;
}

MBOOL
NSCam::NSHalSensor::HalSensorList::isPhysicalDevice(
    MUINT const deviceId) const {
  std::lock_guard _l(mIdMappingMutex);
  if (mSensorIdxMapping.size() == 0) {
    std::lock_guard _lock(mEnumSensorMutex);
    return deviceId < mEnumSensorList.size();
  }
  if (mSensorIdxMapping.find(deviceId) ==
      mSensorIdxMapping.end()) {
    return false;
  }
  return true;
}
