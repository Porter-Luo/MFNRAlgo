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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#define LOG_TAG "MtkCam/SensorInfoHelper"
//
#include <mtkcam-core/hw/camsys/cam_coordinator/SensorInfoHelper.h>

#include <memory>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"

#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV(fmt, arg...)  \
      CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)  \
      CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...)  \
      CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)  \
      CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)  \
      CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGE(__VA_ARGS__); } }while(0)
namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
SensorInfoHelper::SensorInfoHelper() {}
/******************************************************************************
 *
 ******************************************************************************/
SensorInfoHelper::~SensorInfoHelper() {}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorInfoHelper::querySensorStaticInfo(
    int32_t const sensorId,
    SensorStaticInfo& sensorStaticInfo) const
-> bool {
  IHalSensorList* pSensorList = IHalSensorList::get();
  if (!pSensorList) {
    MY_LOGE("cannot get sensorlist");
    return false;
  }

  // initialize sensor list
  pSensorList->searchSensors();

  uint32_t sensorDev = pSensorList->querySensorDevIdx(sensorId);
  pSensorList->querySensorStaticInfo(sensorDev, &sensorStaticInfo);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SensorInfoHelper::getSensorSize(
    int32_t const sensorId,
    uint32_t const sensorMode,
    MSize& size) const
-> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  //
  switch (sensorMode) {
#define scenario_case(scenario, size_var)  \
  case scenario:                           \
    size_var.w = sensorStaticInfo.         \
                   mode_stats[scenario].   \
                   cropInfo.               \
                   w2_tg_size;             \
    size_var.h = sensorStaticInfo.         \
                   mode_stats[scenario].   \
                   cropInfo.               \
                   h2_tg_size;             \
    break;
    scenario_case(SENSOR_SCENARIO_ID_NORMAL_PREVIEW, size);
    scenario_case(SENSOR_SCENARIO_ID_NORMAL_CAPTURE, size);
    scenario_case(SENSOR_SCENARIO_ID_NORMAL_VIDEO, size);
    scenario_case(SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO, size);
    scenario_case(SENSOR_SCENARIO_ID_SLIM_VIDEO, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM1, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM2, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM3, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM4, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM5, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM6, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM7, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM8, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM9, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM10, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM11, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM12, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM13, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM14, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM15, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM16, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM17, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM18, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM19, size);
    scenario_case(SENSOR_SCENARIO_ID_CUSTOM20, size);

#undef scenario_case
    default:
      MY_LOGE("not support sensor scenario(0x%x)", sensorMode);
      return false;
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SensorInfoHelper::getSensorPDType(
    int32_t const sensorId) const
-> uint32_t {
  auto pHalSensorList = IHalSensorList::get();
  if (pHalSensorList == nullptr)
    return false;

  NSCam::SensorStaticInfo sensorStaticInfo;
  auto sensorDevIdx = pHalSensorList->querySensorDevIdx(sensorId);
  pHalSensorList->querySensorStaticInfo(sensorDevIdx, &sensorStaticInfo);
  auto pdType = sensorStaticInfo.PDAF_Support;
  if (pdType == PDAF_SUPPORT_CAMSV) {
    pdType = NSCam::Utils::Properties::property_get_int32(
                 "vendor.debug.pdaf.pdtype", pdType);
  }
  return pdType;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorInfoHelper::getSensorPDVCInfo2(
    int32_t const sensorId,
    uint32_t const sensorMode,
    SensorVCInfo2 &sensorVCInfo2) const
-> bool {
  auto pHalSensorList = IHalSensorList::get();
  if (pHalSensorList == nullptr) {
    MY_LOGE("pHalSensorList == NULL");
    return false;
  }

  auto pHalSensor = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if (pHalSensor == nullptr) {
    MY_LOGE("pHalSensor == NULL");
    return false;
  }

  SensorVCInfo2 info;
  pHalSensor->sendCommand(pHalSensorList->querySensorDevIdx(sensorId),
                          SENSOR_CMD_GET_SENSOR_VC_INFO2,
                          reinterpret_cast<MUINTPTR>(&sensorVCInfo2),
                          reinterpret_cast<MUINTPTR>(&sensorMode), 0);
  pHalSensor->destroyInstance(LOG_TAG);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorInfoHelper::getSensorMetaSizes(
    int32_t const sensorId,
    uint32_t const sensorMode,
    MSize metaSize[]) const
-> bool {
  auto pHalSensorList = IHalSensorList::get();
  if (pHalSensorList == nullptr) {
    MY_LOGE("pHalSensorList == NULL");
    return false;
  }

  SensorVCInfo2 sensorVCInfo2;
  auto pHalSensor = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if (pHalSensor == nullptr) {
    MY_LOGE("pHalSensor == NULL");
    return false;
  }

  pHalSensor->sendCommand(pHalSensorList->querySensorDevIdx(sensorId),
                          SENSOR_CMD_GET_SENSOR_VC_INFO2,
                          reinterpret_cast<MUINTPTR>(&sensorVCInfo2),
                          reinterpret_cast<MUINTPTR>(&sensorMode), 0);

  for (const auto& info : sensorVCInfo2.vcInfo2s) {
    ChannelId_T channelId = (ChannelId_T)info.pad;
    MSize size = {
      info.VC_SIZEH_PIXEL,
      info.VC_SIZEV,
    };
    if (channelId >= pipemgr::isp7::CHANNEL_ID_MAX)
      continue;
    metaSize[channelId] = size;
  }

  pHalSensor->destroyInstance(LOG_TAG);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorInfoHelper::getSensorModeRawFmtType(
    int32_t const sensorId,
    uint32_t const sensorMode,
    uint32_t& u4RawFmtType) const
-> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  //
  u4RawFmtType = sensorStaticInfo.mode_stats[sensorMode].rawFmtType;
  MY_LOGD("sensorId(%d), scene(%d), rawFmtType(%d)",
           sensorId, sensorMode, u4RawFmtType);
  return true;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
