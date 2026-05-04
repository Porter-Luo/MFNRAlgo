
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
#define LOG_TAG "MtkCam/CamsysSensorInfoHelper"
//
#include <memory>
#include <vector>
//
#include "hw/utility/CamsysSensorInfoHelper.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/ICamCoordinator.h"
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
//
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/ndd/ndd_def.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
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
//
using NSCam::camsys::camcoordinator::DmaSizeInfoMap;
using NSCam::camsys::camcoordinator::DmaSizeInfoInputParams;
using NSCam::camsys::camcoordinator::DmaSizeInfoOutputParams;
using NSCam::camsys::camcoordinator::ICamCoordinator;
using NSCam::camsys::camcoordinator::NodeId_T;
using NSCam::camsys::camcoordinator::PixelMode;
using NSCam::camsys::camcoordinator::SensorInfo;
using NSCam::camsys::camcoordinator::SensorType;
using NSCam::camsys::camcoordinator::TryBuildState;
using NSCam::camsys::p1dma::mapStreamPort;
//
namespace NSCam {
namespace utility {
/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ICamsysSensorInfoHelper>
    ICamsysSensorInfoHelper::getInstance(void) {
  static std::mutex gLock;
  //
  std::lock_guard<std::mutex> _lk(gLock);
  static std::shared_ptr<CamsysSensorInfoHelper> gpCamsysSensorInfoHelper;
  //
  if (gpCamsysSensorInfoHelper == nullptr) {
    gpCamsysSensorInfoHelper = std::make_shared<CamsysSensorInfoHelper>();
    CAM_ULOGM_ASSERT(!(gpCamsysSensorInfoHelper == nullptr),
                     "create cam coordinator fail");
  }
  return gpCamsysSensorInfoHelper;
}
/******************************************************************************
 *
 ******************************************************************************/
CamsysSensorInfoHelper::CamsysSensorInfoHelper() {
  std::lock_guard<std::mutex> _lk(mLock);
  // create mpCamCoordinator
  mpCamCoordinator = ICamCoordinator::getInstance();
  MY_LOGD("mpCamCoordinator(%p)", mpCamCoordinator.get());
  if (mpCamCoordinator == nullptr) {
    MY_LOGE("null CamCoordinator!");
  }
}
/******************************************************************************
 *
 ******************************************************************************/
CamsysSensorInfoHelper::~CamsysSensorInfoHelper() {}
/******************************************************************************
 *
 ******************************************************************************/
static
std::shared_ptr<camsys::pipemgr::isp7::IPipeCapability>
getPipeCapability() {
  auto pPipeMgr = camsys::pipemgr::isp7::IPipeMgr::getInstance();
  if (pPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "pPipeMgr is nullptr");
  }
  auto pPipeCapability = pPipeMgr->getCapabilityConsultant();
  if (pPipeCapability == nullptr) {
    CAM_ULOGM_ASSERT(false, "pPipeCapability is nullptr");
  }
  return pPipeCapability;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::querySensorStaticInfo(
    int32_t const sensorId,
    SensorStaticInfo& sensorStaticInfo) const -> bool {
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
auto CamsysSensorInfoHelper::getSensorSize(int32_t const sensorId,
                                     uint32_t const sensorMode,
                                     MSize& size) const -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  //
  if (sensorMode >= sensorStaticInfo.SensorModeNum) {
    MY_LOGE("not support sensor scenario(0x%x)", sensorMode);
    return false;
  }
  size.w = sensorStaticInfo.mode_stats[sensorMode].
                   cropInfo.
                   w2_tg_size;
  size.h = sensorStaticInfo.mode_stats[sensorMode].
                   cropInfo.
                   h2_tg_size;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorPureRawSize(int32_t const sensorId,
                                            uint32_t const sensorMode,
                                            MSize& size) const -> bool {
  IHalSensor* pSensorHalObj = NULL;
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  //
  if (!pHalSensorList) {
    MY_LOGE("pHalSensorList == NULL");
    return false;
  }
  pSensorHalObj = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if (pSensorHalObj == NULL) {
    MY_LOGE("pSensorHalObj is NULL");
    return false;
  }
  NSCam::SensorVCInfo2 vc_info;
  size.w = 0;
  size.h = 0;
  pSensorHalObj->sendCommand(pHalSensorList->querySensorDevIdx(sensorId),
                             SENSOR_CMD_GET_SENSOR_VC_INFO2,
                             (MUINTPTR)(&vc_info),
                             (MUINTPTR)(&sensorMode),
                             (MUINTPTR)0);
  for (int j = 0; j < vc_info.vcInfo2s.size(); j++) {
    if ((vc_info.vcInfo2s[j].VC_FEATURE == VC_RAW_DATA) ||
        (vc_info.vcInfo2s[j].VC_FEATURE == VC_STAGGER_NE) ||
        (vc_info.vcInfo2s[j].VC_FEATURE == VC_STAGGER_ME) ||
        (vc_info.vcInfo2s[j].VC_FEATURE == VC_STAGGER_SE)) {
      size.w = vc_info.vcInfo2s[j].VC_SIZEH_PIXEL;
      size.h = vc_info.vcInfo2s[j].VC_SIZEV;
    }
  }
  if (size.w == 0 || size.h == 0) {
    MY_LOGW("can't get pure raw size");
    return getSensorSize(sensorId, sensorMode, size);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorOutputSize(int32_t const sensorId,
                                           uint32_t const sensorMode,
                                           MSize& size) const -> bool {
  SensorCropWinInfo rSensorCropInfo;
  IHalSensor* pSensorHalObj = NULL;
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  //
  if (!pHalSensorList) {
    MY_LOGE("pHalSensorList == NULL");
    return false;
  }
  pSensorHalObj = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if (pSensorHalObj == NULL) {
    MY_LOGE("pSensorHalObj is NULL");
    return false;
  }
  pSensorHalObj->sendCommand(pHalSensorList->querySensorDevIdx(sensorId),
                             SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
                             (MUINTPTR)(&sensorMode),
                             (MUINTPTR)(&rSensorCropInfo), (MUINTPTR)0);
  MY_LOGD("w1 x h1 = %u x %u\n", rSensorCropInfo.w1_size,
          rSensorCropInfo.h1_size);
  pSensorHalObj->destroyInstance(LOG_TAG);
  size.w = rSensorCropInfo.w1_size;
  size.h = rSensorCropInfo.h1_size;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorFps(int32_t const sensorId,
                                    uint32_t const sensorMode,
                                    int32_t& fps) const -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  if (sensorMode >= sensorStaticInfo.SensorModeNum) {
    MY_LOGE("not support sensor scenario(0x%x)", sensorMode);
    return false;
  }
  fps = sensorStaticInfo.mode_stats[sensorMode].fps / 10;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorRgbwOutputMode(int32_t const sensorId,
                             uint32_t const sensorMode,
                             SensorRgbwMode& rgbwMode)
                             const -> bool {
  IHalSensor* pSensorHalObj = NULL;
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  //
  if (!pHalSensorList) {
    MY_LOGE("pHalSensorList == NULL");
    return false;
  }
  pSensorHalObj = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if (pSensorHalObj == NULL) {
    MY_LOGE("pSensorHalObj is NULL");
    return false;
  }
  int32_t mode = IMGSENSOR_NORMAL_BAYER;
  pSensorHalObj->sendCommand(pHalSensorList->querySensorDevIdx(sensorId),
                             SENSOR_CMD_GET_SENSOR_RGBW_OUTPUT_MODE,
                             (MUINTPTR)(&sensorMode),
                             (MUINTPTR)(&mode),
                             (MUINTPTR)0);
  switch (mode) {
    case IMGSENSOR_NORMAL_BAYER:
      rgbwMode = NORMAL_BAYER;
      break;
    case IMGSENSOR_RGBW_HW_BAYER:
      rgbwMode = RGBW_HW_BAYER;
      break;
    case IMGSENSOR_RGBW_TWO_PLANE:
      rgbwMode = RGBW_TWO_PLANE;
      break;
    case IMGSENSOR_RGBW_RAW:
      rgbwMode = RGBW_RAW;
      break;
    default:
      rgbwMode = NORMAL_BAYER;
      break;
  }
  pSensorHalObj->destroyInstance(LOG_TAG);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorVBTime(int32_t const sensorId,
                                       uint32_t sensorMode,
                                       uint32_t& VBTime) const -> bool {
  IHalSensor* pSensorHalObj = NULL;
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  MY_LOGD("WillDBG2 before vbtime : %d", VBTime);
  //
  if (!pHalSensorList) {
    MY_LOGE("pHalSensorList == NULL");
    return false;
  }
  pSensorHalObj = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if (pSensorHalObj == NULL) {
    MY_LOGE("pSensorHalObj is NULL");
    return false;
  }
  pSensorHalObj->sendCommand(pHalSensorList->querySensorDevIdx(sensorId),
                             SENSOR_CMD_GET_VERTICAL_BLANKING,
                             (MUINTPTR)(&VBTime), (MUINTPTR)(&sensorMode),
                             (MUINTPTR)0);
  pSensorHalObj->destroyInstance(LOG_TAG);
  MY_LOGD("vbtime : %d", VBTime);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorType(int32_t const sensorId,
                                     uint32_t& type) const -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  type = sensorStaticInfo.rawFmtType;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorFormatOrder(int32_t const sensorId,
                                            uint32_t& order) const -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  order = sensorStaticInfo.sensorFormatOrder;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorPDSize(int32_t const sensorId,
                                       uint32_t sensorMode,
                                       uint32_t& PDSize) const -> bool {
  PDSize = 0;
  MY_LOGW("No Implement, always set PDSize = 0");
  return false;
}
/******************************************************************************
 *
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorFeatureList(int32_t const sensorId) const
    -> uint32_t {
  uint32_t featureSet = NORMAL;
  if (get4CellSensorSupported(sensorId))
    featureSet |= FCELL;
  if (getRGBWSensorSupported(sensorId))
    featureSet |= RGBW;
  if (getHDRSensorSupported(sensorId))
    featureSet |= HDR;
  return featureSet;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::get4CellSensorPattern(int32_t const sensorId) const
    -> ICamsysSensorInfoHelper::e4CellSensorPattern {
  uint32_t u4RawFmtType;
  getSensorRawFmtType(sensorId, u4RawFmtType);
  //
  ICamsysSensorInfoHelper::e4CellSensorPattern pattern =
      ICamsysSensorInfoHelper::e4CellSensorPattern_Unknown;
  const char* pStr = "Not 4cell sensor";
  switch (u4RawFmtType) {
    case SENSOR_RAW_4CELL:
    case SENSOR_RAW_4CELL_BAYER:
      pStr = "Unpacked";
      pattern = ICamsysSensorInfoHelper::e4CellSensorPattern_Unpacked;
      break;
    case SENSOR_RAW_4CELL_HW_BAYER:
      pStr = "Packed";
      pattern = ICamsysSensorInfoHelper::e4CellSensorPattern_Packed;
      break;
    default:
      pattern = ICamsysSensorInfoHelper::e4CellSensorPattern_Unknown;
      break;
  }
  MY_LOGD("SensorStaticInfo 4CellSensor_Pattern(type:%d) (pattern:%s)",
          u4RawFmtType, pStr);
  return pattern;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSeamlessSwitchSupported(
                       int32_t const sensorId) const
    -> bool {
    std::vector<uint32_t> sceneList;
    if (getSeamlessSwitchScenarios(sensorId, sceneList)) {
        return !sceneList.empty();
    }
    return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSeamlessSwitchScenarios(int32_t const sensorId,
                       std::vector<uint32_t>& seamlessSceneList,
                       SeamlessSceneParams& params,
                       bool const videoMode) const -> bool {
  IHalSensor* pSensorHalObj = NULL;
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  //
  if (!pHalSensorList) {
      MY_LOGE("pHalSensorList == NULL");
      return false;
  }
  pSensorHalObj = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if (pSensorHalObj == NULL) {
      MY_LOGE("pSensorHalObj is NULL");
      return false;
  }
  bool vidISPRMEnable = false;
  bool capISPRMEnable = false;
  int32_t isprmMode = 0;
  isprmMode = Utils::Properties::property_get_int32(
        "vendor.debug.camera.ispremo.enable", 3);
#ifdef MTKCAM_ISP_REMOSAIC_SUPPORT_MODE
  // isprmMode = Utils::Properties::property_get_int32(
  //    "vendor.debug.camera.ispremo.enable", MTKCAM_ISP_REMOSAIC_SUPPORT_MODE);
#endif
  if ((isprmMode == 1) || (isprmMode == 3))
    vidISPRMEnable = true;
  if ((isprmMode == 2) || (isprmMode == 3))
    capISPRMEnable = true;
  MY_LOGD("enable ISPRM video %d capture %d", vidISPRMEnable, capISPRMEnable);

  // TODO(Edward): how to decide which sensor mode to use as src scene?
  std::vector<uint32_t> vSourceScene;
  if (videoMode) {
    // REMOVE ME!!
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM5);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM6);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM7);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM8);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM9);
    //
    vSourceScene.push_back(SENSOR_SCENARIO_ID_NORMAL_VIDEO);
  } else {
    vSourceScene.push_back(SENSOR_SCENARIO_ID_NORMAL_PREVIEW);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_NORMAL_CAPTURE);
    //
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM5);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM6);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM7);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM8);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM9);
  }
  bool isSeamlessSupported = false;
  for (auto scenario_source : vSourceScene) {
      //
      std::vector<uint32_t> scenarios;
      pSensorHalObj->sendCommand(pHalSensorList->querySensorDevIdx(sensorId),
                                SENSOR_CMD_GET_SEAMLESS_SCENARIOS,
                                (MUINTPTR)&scenario_source,
                                (MUINTPTR)&scenarios, 0);
      if ((scenarios.size() != 0 && scenarios[0] != 0xff)) {
          isSeamlessSupported = true;
          seamlessSceneList.emplace_back(scenario_source);
          for (auto sceneId : scenarios) {
              seamlessSceneList.emplace_back(sceneId);
          }
          break;
      }
  }
  //
  pSensorHalObj->destroyInstance(LOG_TAG);
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  params.defaultScene = -1;
  params.cropScene = -1;
  params.fullScene = -1;
  params.cropScene_4cell = -1;
  params.fullScene_4cell = -1;
  params.staggerScene_2dol = -1;
  int count = 5;  // 3 scenarios, default/crop/full
  auto isDefault = [&](auto& cropInfo) {
    // 2 bin or 766
    // or 4 bin as default mode
    // or 9 cell,2 bin as default mode
    return ((cropInfo.w0_size >> 1) == cropInfo.scale_w
        ||  (cropInfo.h0_size >> 1) == cropInfo.scale_h)
        ||
            ((cropInfo.w0_size >> 2) == cropInfo.scale_w
        ||  (cropInfo.h0_size >> 2) == cropInfo.scale_h)
        ||
            (cropInfo.w0_size == (cropInfo.scale_w*3)
        ||  cropInfo.h0_size == (cropInfo.scale_h*3));
  };
  auto isFull = [&](auto& cropInfo, auto& cropInfoCap) {
    // sensor full size == tg out
    // or full mode > capture mode size
    // or 766, 2 bin as full mode
    return (cropInfo.w2_tg_size == cropInfo.full_w
        &&  cropInfo.h2_tg_size == cropInfo.full_h)
        ||
            (cropInfo.w2_tg_size > cropInfoCap.w2_tg_size
        &&  cropInfo.h2_tg_size > cropInfoCap.h2_tg_size);
  };
  auto isCrop = [&](auto& cropInfo) {
    bool isVideoCrop = false;
    if (videoMode && (vidISPRMEnable)) {
      if (params.defaultScene < 0) {
        MY_LOGW("default scene is not avaliable!");
        return false;
      }
      auto& defaultCropInfo = sensorStaticInfo.mode_stats[
                                params.defaultScene].cropInfo;
      isVideoCrop = ((defaultCropInfo.w0_size >> 1) == cropInfo.w0_size
                  || (defaultCropInfo.h0_size >> 1) == cropInfo.h0_size);
      MY_LOGD("default scene(%d) default w0xh0(%dx%d), current w0xh0(%dx%d)",
                params.defaultScene, defaultCropInfo.w0_size,
                defaultCropInfo.h0_size, cropInfo.w0_size, cropInfo.h0_size);
    }
    // crop at first stage
    // or 766, crop after 2 bin
    // or 9 cell
    return ((cropInfo.full_w >> 1) == cropInfo.w0_size
        ||  (cropInfo.full_h >> 1) == cropInfo.h0_size)
        ||
            ((cropInfo.scale_w >> 1) == cropInfo.w2_tg_size
        &&  (cropInfo.scale_h >> 1) == cropInfo.h2_tg_size)
        ||
            (cropInfo.full_w == (cropInfo.w0_size*3)
        ||  cropInfo.full_h == (cropInfo.h0_size*3))
        ||  // special size
          (cropInfo.w0_size == 4608 &&
           cropInfo.w2_tg_size == 3296 &&
           cropInfo.h0_size == 2496 &&
           cropInfo.h2_tg_size == 2460)
        || isVideoCrop;
  };
  auto checkAcceptedMode = [&](const uint32_t& scene) -> bool {
    uint32_t u4RawFmtType = sensorStaticInfo.rawFmtType;
    if (u4RawFmtType == SENSOR_RAW_4CELL_HW_BAYER) {
      if (((!videoMode && !capISPRMEnable) || (videoMode && !vidISPRMEnable)) &&
          (sensorStaticInfo.mode_stats[scene].rawFmtType == SENSOR_RAW_4CELL)) {
        return false;
      }
    }
    return true;
  };
  auto& cropInfoCap = sensorStaticInfo.mode_stats[
                      SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo;
  for (auto scene : seamlessSceneList) {
    if (count == 0) break;
    if (params.defaultScene < 0 &&
        isDefault(sensorStaticInfo.mode_stats[scene].cropInfo)) {
      params.defaultScene = scene;
      count--;
      continue;
    }
    if (params.cropScene < 0 &&
        isCrop(sensorStaticInfo.mode_stats[scene].cropInfo) &&
        sensorStaticInfo.mode_stats[scene].rawFmtType != SENSOR_RAW_4CELL) {
      if (!checkAcceptedMode(scene))
        continue;
      params.cropScene = scene;
      count--;
      continue;
    }
    if (params.cropScene_4cell < 0 &&
        isCrop(sensorStaticInfo.mode_stats[scene].cropInfo) &&
        ((!videoMode && capISPRMEnable) || (videoMode && vidISPRMEnable)) &&
        sensorStaticInfo.mode_stats[scene].rawFmtType == SENSOR_RAW_4CELL) {
      params.vIspRemosaicSensorMode.emplace(scene);
      params.cropScene_4cell = scene;
      count--;
      continue;
    }
    if (params.fullScene < 0 &&
        isFull(sensorStaticInfo.mode_stats[scene].cropInfo, cropInfoCap) &&
        sensorStaticInfo.mode_stats[scene].rawFmtType != SENSOR_RAW_4CELL) {
      if (!checkAcceptedMode(scene))
        continue;
      params.fullScene = scene;
      count--;
      continue;
    }
    if (params.fullScene_4cell < 0 &&
        isFull(sensorStaticInfo.mode_stats[scene].cropInfo, cropInfoCap) &&
        ((!videoMode && capISPRMEnable) || (videoMode && vidISPRMEnable)) &&
        sensorStaticInfo.mode_stats[scene].rawFmtType == SENSOR_RAW_4CELL) {
        // params.vIspRemosaicSensorMode.emplace(scene);
        params.fullScene_4cell = scene;
      count--;
      continue;
    }
  }
  if (params.fullScene >= 0 && params.cropScene >= 0) {
    params.cropZoomRatio =
    static_cast<float>(sensorStaticInfo.
      mode_stats[params.fullScene].cropInfo.w2_tg_size)/
    static_cast<float>(sensorStaticInfo.
      mode_stats[params.cropScene].cropInfo.w2_tg_size);
  }
  /*MY_LOGD("defaultScene(%d), cropScene(%d), fullScene(%d),"
          " 4cell_cropScene(%d), 4cell_fullScene(%d),"
          " cropZoomRatio(%f), modeNum(%d)",
            params.defaultScene, params.cropScene, params.fullScene,
            params.cropScene_4cell, params.fullScene_4cell,
            params.cropZoomRatio, sensorStaticInfo.SensorModeNum);*/
  return isSeamlessSupported;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getRemosaicScenarios(int32_t const sensorId,
                       RemosaicSceneParams& params)
                       const -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);

  bool capISPRMEnable = false;
#ifdef MTKCAM_ISP_REMOSAIC_SUPPORT_MODE
  int32_t isprmMode = Utils::Properties::property_get_int32(
        "vendor.debug.camera.ispremo.enable", MTKCAM_ISP_REMOSAIC_SUPPORT_MODE);

  if ((isprmMode == 2) || (isprmMode == 3))
    capISPRMEnable = true;
#endif
  int32_t force4CellMode = Utils::Properties::property_get_int32(
      "vendor.debug.camera.seamless.prefer4cell", 0);
  MY_LOGD("enable ISPRM capture %d", capISPRMEnable);

  params.cropScene = -1;
  params.fullScene = -1;
  int count = 2;  // 2 scenarios, crop/full
  auto isCrop = [&](auto& cropInfo) {
      return ((cropInfo.full_w >> 1) == cropInfo.w0_size
           || (cropInfo.full_h >> 1) == cropInfo.h0_size)
           ||
              (cropInfo.full_w == (cropInfo.w0_size*3)      // 9 cell
           ||  cropInfo.full_h == (cropInfo.h0_size*3));
    };
  auto isFull = [&](auto& cropInfo, auto& cropInfoCap) {
      return (cropInfo.w2_tg_size == cropInfo.full_w
           || cropInfo.h2_tg_size == cropInfo.full_h)
           &&
             (cropInfo.w2_tg_size >= cropInfoCap.w2_tg_size
           || cropInfo.h2_tg_size >= cropInfoCap.h2_tg_size);
    };
  auto checkAcceptedMode = [&](const uint32_t& scene) -> bool {
    uint32_t u4RawFmtType = sensorStaticInfo.rawFmtType;
    if (u4RawFmtType == SENSOR_RAW_4CELL_HW_BAYER) {
      if ((!capISPRMEnable) &&
          (sensorStaticInfo.mode_stats[scene].rawFmtType == SENSOR_RAW_4CELL)) {
        return false;
      }
      if (force4CellMode &&
          (sensorStaticInfo.mode_stats[scene].rawFmtType != SENSOR_RAW_4CELL)) {
        return false;
      }
    }
    return true;
  };
  auto& cropInfoCap = sensorStaticInfo.mode_stats[
                      SENSOR_SCENARIO_ID_NORMAL_CAPTURE].cropInfo;
  for (int32_t scene = SENSOR_SCENARIO_ID_NORMAL_CAPTURE ;
      scene < sensorStaticInfo.SensorModeNum && count > 0 ; scene++) {
    auto &cropInfo = sensorStaticInfo.mode_stats[scene].cropInfo;
    if (params.cropScene < 0 && isCrop(cropInfo)) {
      if (!checkAcceptedMode(scene))
        continue;
      params.cropScene = scene;
      count--;
      continue;
    }
    if (params.fullScene < 0 && isFull(cropInfo, cropInfoCap)) {
      if (!checkAcceptedMode(scene))
        continue;
      params.fullScene = scene;
      count--;
      continue;
    }
  }
  if (params.fullScene >= 0 && params.cropScene >= 0) {
    params.cropZoomRatio =
      static_cast<float>(sensorStaticInfo.
         mode_stats[params.fullScene].cropInfo.w2_tg_size)/
      static_cast<float>(sensorStaticInfo.
         mode_stats[params.cropScene].cropInfo.w2_tg_size);
  }
  MY_LOGD("cropScene(%d), fullScene(%d), cropZoomRatio(%f), modeNum(%d)",
          params.cropScene, params.fullScene, params.cropZoomRatio,
          sensorStaticInfo.SensorModeNum);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorOutputNCell(
  int32_t const sensorId,
  uint32_t const sensorMode) const -> bool {
  uint32_t u4RawFmtType;
  getSensorModeRawFmtType(sensorId, sensorMode, u4RawFmtType);
  return (u4RawFmtType == SENSOR_RAW_4CELL);
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorOutputCellType(
  int32_t const sensorId,
  uint32_t const sensorMode) const -> IMGSENSOR_OUTPUT_FORMAT_CELL_TYPE {
  IMGSENSOR_OUTPUT_FORMAT_CELL_TYPE cellType;
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  //
  cellType = sensorStaticInfo.mode_stats[sensorMode].sensorFormatCellType;
  MY_LOGD("sensorId(%d), scene(%d), cellType(%d)",
           sensorId, sensorMode, cellType);
  return cellType;
}
/******************************************************************************
 *
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorCropWindowSize(
  int32_t const sensorId,
  uint32_t const sensorMode,
  MSize& size) const -> bool {
  SensorCropWinInfo rSensorCropInfo;
  IHalSensor* pSensorHalObj = NULL;
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  //
  if ( !pHalSensorList ) { MY_LOGE("pHalSensorList == NULL"); return false; }
  pSensorHalObj = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if ( pSensorHalObj == NULL ) {
    MY_LOGE("pSensorHalObj is NULL");
    return false;
  }
  pSensorHalObj->sendCommand(
          pHalSensorList->querySensorDevIdx(sensorId),
          SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
          (MUINTPTR)(&sensorMode),
          (MUINTPTR)(&rSensorCropInfo),
          (MUINTPTR)0);
  pSensorHalObj->destroyInstance(LOG_TAG);
  size.w = rSensorCropInfo.full_w;
  size.h = rSensorCropInfo.full_h;

  // work around for rayas
  if (rSensorCropInfo.w0_size == 4608 && rSensorCropInfo.w2_tg_size == 3296 &&
      rSensorCropInfo.h0_size == 2496 && rSensorCropInfo.h2_tg_size == 2460) {
    size.w = 6592;
    size.h = 4920;
    MY_LOGW("Special size");
  } else if (rSensorCropInfo.w0_size == 8192 &&
             rSensorCropInfo.w2_tg_size == 6592 &&
             rSensorCropInfo.h0_size == 4928 &&
             rSensorCropInfo.h2_tg_size == 4920) {
    size.w = rSensorCropInfo.w2_tg_size;
    size.h = rSensorCropInfo.h2_tg_size;
    MY_LOGW("Special size");
  }

  MY_LOGD("Sensor full window size: w x h = %u x %u\n", size.w, size.h);
  return true;
}
/******************************************************************************
 *
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorCropOffset1(
  int32_t const sensorId,
  uint32_t const sensorMode,
  MPoint& offset) const -> bool {
  SensorCropWinInfo rSensorCropInfo;
  IHalSensor* pSensorHalObj = NULL;
  IHalSensorList* const pHalSensorList = IHalSensorList::get();
  //
  if ( !pHalSensorList ) { MY_LOGE("pHalSensorList == NULL"); return false; }
  pSensorHalObj = pHalSensorList->createSensor(LOG_TAG, sensorId);
  if ( pSensorHalObj == NULL ) {
    MY_LOGE("pSensorHalObj is NULL");
    return false;
  }
  pSensorHalObj->sendCommand(
          pHalSensorList->querySensorDevIdx(sensorId),
          SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
          (MUINTPTR)(&sensorMode),
          (MUINTPTR)(&rSensorCropInfo),
          (MUINTPTR)0);
  MY_LOGD("Sensor offset (x,y) = %u, %u\n",
                       rSensorCropInfo.x1_offset, rSensorCropInfo.y1_offset);
  pSensorHalObj->destroyInstance(LOG_TAG);
  offset.x = rSensorCropInfo.x1_offset;
  offset.y = rSensorCropInfo.y1_offset;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorRawFmtType(int32_t const sensorId,
                                           uint32_t& u4RawFmtType) const
    -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  //
  u4RawFmtType = sensorStaticInfo.rawFmtType;
  MY_LOGD("SensorStaticInfo SensorRawFmtType(%d)", u4RawFmtType);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorModeRawFmtType(int32_t const sensorId,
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
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSensorRawBit(int32_t const sensorId,
                                            uint32_t const sensorMode,
                                       uint32_t& u4RawBit) const
    -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  //
  if (sensorMode < SENSOR_SCENARIO_ID_MAX) {
    u4RawBit = sensorStaticInfo.mode_stats[sensorMode].rawSensorBit;
    MY_LOGD("SensorStaticInfo rawSensorBit(%d)", u4RawBit);
    return true;
  }
  return false;
}
/******************************************************************************
 *
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::convertSensorRawFormatToMwFormat(
                                    MUINT16 const imageFormat,
                                    int32_t& convertedFormat) const -> bool {
  // PDAF format enum mapping
  static const std::unordered_map<MUINT16, uint32_t> formatEnumMap{
      {SENSOR_OUTPUT_FORMAT_RAW8_B,   eImgFmt_BAYER8  },
      {SENSOR_OUTPUT_FORMAT_RAW8_Gb,  eImgFmt_BAYER8  },
      {SENSOR_OUTPUT_FORMAT_RAW8_Gr,  eImgFmt_BAYER8  },
      {SENSOR_OUTPUT_FORMAT_RAW8_R,   eImgFmt_BAYER8  },
      {SENSOR_OUTPUT_FORMAT_RAW_B,    eImgFmt_BAYER10 },
      {SENSOR_OUTPUT_FORMAT_RAW_Gb,   eImgFmt_BAYER10 },
      {SENSOR_OUTPUT_FORMAT_RAW_Gr,   eImgFmt_BAYER10 },
      {SENSOR_OUTPUT_FORMAT_RAW_R,    eImgFmt_BAYER10 },
      {SENSOR_OUTPUT_FORMAT_RAW12_B,  eImgFmt_BAYER12 },
      {SENSOR_OUTPUT_FORMAT_RAW12_Gb, eImgFmt_BAYER12 },
      {SENSOR_OUTPUT_FORMAT_RAW12_Gr, eImgFmt_BAYER12 },
      {SENSOR_OUTPUT_FORMAT_RAW12_R,  eImgFmt_BAYER12 },
      {SENSOR_OUTPUT_FORMAT_RAW14_B,  eImgFmt_BAYER14 },
      {SENSOR_OUTPUT_FORMAT_RAW14_Gb, eImgFmt_BAYER14 },
      {SENSOR_OUTPUT_FORMAT_RAW14_Gr, eImgFmt_BAYER14 },
      {SENSOR_OUTPUT_FORMAT_RAW14_R,  eImgFmt_BAYER14 },
      {SENSOR_OUTPUT_FORMAT_NV12,     eImgFmt_NV12},
      {SENSOR_OUTPUT_FORMAT_NV21,     eImgFmt_NV21},
      {SENSOR_OUTPUT_FORMAT_YUV_P010, eImgFmt_MTK_YUV_P010 },
      {SENSOR_OUTPUT_FORMAT_YVU_P010, eImgFmt_MTK_YVU_P010 }};
  auto iter = formatEnumMap.find(imageFormat);
  if (iter == formatEnumMap.end()) {
    MY_LOGE(
        "Cant find corresponding format for input imageFormat(%d)",
        imageFormat);
    return false;
  } else {
    convertedFormat = iter->second;
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::convertImageFormatToFWKFormat(
                       uint32_t const& format)
    -> uint32_t {
  return format >> 2;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::isRawBayerImageFormat(uint32_t const& format)
    -> bool {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    // ignore check.
    return true;
  }
  return pPipeCapability->isBayerFormat(format);
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryFormat(NodeId_T nodeId) const
    -> std::vector<uint32_t> {
  auto drvNodeId = mapStreamPort(nodeId);
  if (drvNodeId == camsys::pipemgr::isp7::NODE_ID_UNKNOWN) {
    MY_LOGE("nodeId(%lu) not found", nodeId);
    return std::vector<uint32_t>();
  }

  return queryFormat(drvNodeId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryFormat(
    camsys::pipemgr::isp7::NodeId drvNodeId) const
    -> std::vector<uint32_t> {
  std::vector<uint32_t> res;
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return res;
  }
  res = pPipeCapability->queryFormat(drvNodeId);
  for (auto &&val : res) {
    if (isRawBayerImageFormat(val)) {
      val = convertImageFormatToFWKFormat(val);
    }
  }
  return res;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryImageMaxWidth(NodeId_T nodeId,
                                          uint32_t imageFormat,
                                          uint32_t& maxWidth) const -> bool {
  auto drvNodeId = mapStreamPort(nodeId);
  if (drvNodeId == camsys::pipemgr::isp7::NODE_ID_UNKNOWN) {
    MY_LOGE("nodeId(%lu) not found", nodeId);
    return 0;
  }

  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return false;
  }
  // If query fail, queryMaxWidth will return 0.
  maxWidth = pPipeCapability->queryMaxWidth(drvNodeId, imageFormat);
  MY_LOGD("drvNodeId(%" PRId32 ") maxWidth:(%" PRIu32 ")", drvNodeId, maxWidth);
  return (maxWidth != 0) ? true : false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryMetaFormat(NodeId_T nodeId,
                                       uint32_t& dataformat,
                                       uint32_t& buffersize) const -> bool {
  auto drvNodeId = mapStreamPort(nodeId);
  if (drvNodeId == camsys::pipemgr::isp7::NODE_ID_UNKNOWN) {
    MY_LOGE("nodeId(%lu) not found", nodeId);
    return 0;
  }

  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return false;
  }
  auto metaFormat = pPipeCapability->queryMetaFormat(drvNodeId);
  if (metaFormat == nullptr) {
    MY_LOGD("query fail, node id(%d)", (int)drvNodeId);
    return false;
  }
  // for query API, data format will alwasy return blob.
  dataformat = NSCam::eImgFmt_BLOB;
  buffersize = metaFormat->buffersize;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryRrzRatioLimitation(uint32_t& max,
                                               uint32_t& min) const -> bool {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return false;
  }
  pPipeCapability->queryRrzRatioLimit(max, min);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryFrzRatioLimitation(uint32_t& max,
                                               uint32_t& min) const -> bool {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return false;
  }
  pPipeCapability->queryFrzRatioLimit(max, min);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryTotalRawNum() const -> uint32_t {
  auto pPipeCapability = getPipeCapability();
  if (pPipeCapability == nullptr) {
    return 0;
  }

  auto num = pPipeCapability->queryMaxRawNum();
  MY_LOGD("get total raw num : %u", num);
  return num;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryCamsysCapability(
                    const SensorMap<SensorInfo> sensorInfoMap,
                    const CamsysCapabilityInputParams &input,
                    CamsysCapabilityOutputParams &output) const
                    -> uint32_t {
  return mpCamCoordinator->queryCamsysCapability(sensorInfoMap, input, output);
}
/******************************************************************************
 *
 ********************************************************************************/
auto CamsysSensorInfoHelper::getSttDataInfo(int32_t& sttDataFormat,
                                      size_t& sttDataSize) const -> bool {
  uint32_t ret = true;
  uint32_t dataFormat = 0;
  uint32_t dataSize = 0;
  ret = queryMetaFormat(camsys::pipemgr::isp7::NodeId::NODE_ID_META_STATS_2,
                        dataFormat, dataSize);
  sttDataFormat = dataFormat;
  sttDataSize = dataSize;
  MY_LOGD(
      "queryMetaFormat(NODE_ID_META_STATS_2, sttDataFormat(%d), "
      "sttDataSize(%zu), ret(%d)",
      sttDataFormat, sttDataSize, ret);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getDefaultBufPlanes(BufPlanes& bufPlanes, /* out */
                                           int32_t format,
                                           MSize const& imgSize,
                                           size_t imgStride) const -> bool {
#define addBufPlane(idx, planes, height, stride) \
  do {                                           \
    planes[idx] = {                              \
        .sizeInBytes = (height * stride),        \
        .rowStrideInBytes = stride,              \
    };                                           \
  } while (0)
  switch (format) {
    case eImgFmt_YUY2:  // direct yuv
    case eImgFmt_BAYER10:
    case eImgFmt_BAYER10_MIPI:
    case eImgFmt_BAYER12:
    case eImgFmt_BAYER8_UNPAK:
    case eImgFmt_BAYER10_UNPAK:
    case eImgFmt_BAYER12_UNPAK:
    case eImgFmt_BAYER14_UNPAK:
    case eImgFmt_BAYER14:
    case eImgFmt_BAYER22_PAK:
    case eImgFmt_FG_BAYER10:
    case eImgFmt_FG_BAYER12:
    case eImgFmt_BAYER8:  // LCSO
    case eImgFmt_STA_BYTE:
    case eImgFmt_STA_2BYTE:          // LCSO with LCE3.0
    case eImgFmt_BAYER16_APPLY_LSC:  // for AF input raw in ISP6.0
    case eImgFmt_Y8:
    case eImgFmt_UYVY_Y210:
      bufPlanes.count = 1;
      addBufPlane(0, bufPlanes.planes, imgSize.h, imgStride);
      break;
    case eImgFmt_NV16:  // direct yuv 2 plane
    case eImgFmt_NV61:
      bufPlanes.count = 2;
      addBufPlane(0, bufPlanes.planes, imgSize.h, imgStride);
      addBufPlane(1, bufPlanes.planes, imgSize.h, imgStride);
      break;
    case eImgFmt_MTK_YUV_P010:  // direct yuv 10bit, 2 plane
    case eImgFmt_MTK_YUV_P012:  // direct yuv 12bit, 2 plane
    case eImgFmt_YUV_P010:
    case eImgFmt_YVU_P010:
    case eImgFmt_NV21:
    case eImgFmt_NV12:
      bufPlanes.count = 2;
      addBufPlane(0, bufPlanes.planes, imgSize.h, imgStride);
      addBufPlane(1, bufPlanes.planes, (imgSize.h >> 1), imgStride);
      break;
    case eImgFmt_UFBC_BAYER10:
    case eImgFmt_UFBC_BAYER12:
    case eImgFmt_UFBC_BAYER14:
    case eImgFmt_UFBC_NV12:
    case eImgFmt_UFBC_YUV_P010:
      bufPlanes.count = 1;
      addBufPlane(0, bufPlanes.planes, imgSize.h, imgStride);
      // the default value of sizeInBytes and rowStrideInBytes are 0
      // the creator of ImageBufferHeap will decide the value
      break;
    case eImgFmt_FG_BAYER12_PAK_3PLANE:  // Full-G 12bit, 3 plane
      bufPlanes.count = 3;
      addBufPlane(0, bufPlanes.planes, imgSize.h, imgStride);
      addBufPlane(1, bufPlanes.planes, (imgSize.h >> 1), (imgStride >> 1));
      addBufPlane(2, bufPlanes.planes, (imgSize.h >> 1), (imgStride >> 1));
      break;
    case eImgFmt_RGB12_PAK_4PLANE:  // RGB 4 plane
      bufPlanes.count = 4;
      addBufPlane(0, bufPlanes.planes, (imgSize.h >> 1), (imgStride >> 1));
      addBufPlane(1, bufPlanes.planes, (imgSize.h >> 1), (imgStride >> 1));
      addBufPlane(2, bufPlanes.planes, (imgSize.h >> 1), (imgStride >> 1));
      addBufPlane(3, bufPlanes.planes, (imgSize.h >> 1), (imgStride >> 1));
      break;
    default:
      MY_LOGE("unsupported format:%d - imgSize:%dx%d stride:%zu", format,
              imgSize.w, imgSize.h, imgStride);
      return false;
      break;
  }
#undef addBufPlane
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getDefaultBufPlanes_withQueryStride(
    BufPlanes& bufPlanes,
    SensorInfo const& sensorInfo,
    NodeId_T const nodeId,
    DmaSizeInfoInputParams const& inParams) -> bool {
  DmaSizeInfoMap<DmaSizeInfoInputParams> in;
  DmaSizeInfoMap<DmaSizeInfoOutputParams> out;
  DmaSizeInfoInputParams tmpInParams = inParams;
  in.emplace(nodeId, tmpInParams);
  if (checkAndQueryDMAInfo(sensorInfo, in, out) ==
            TryBuildState::TRYBUILD_ERROR) {
    MY_LOGE("queryOneDmaInfo fail!");
    return false;
  }
  DmaSizeInfoOutputParams outParams = out.at(nodeId);
  bool ret =
      getDefaultBufPlanes(bufPlanes, inParams.format,
                            inParams.size, outParams.stride);
  if (!ret) {
    MY_LOGE("getDefaultBufPlanes fail!");
    return false;
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getDmaPortFormat(NodeId_T const nodeId,
                                        uint32_t const bitDepth,
                                        int32_t const formatType,
                                        int32_t& resultFormat) const -> bool {
  auto getDmaPortFormat = [&, this](
      camsys::pipemgr::isp7::NodeId drvNodeId,
      uint32_t const bitDepth,
      int32_t const formatType,
      int32_t& resultFormat) -> bool {
    // combine bitDepth/formatType to map temp format
    resultFormat = eImgFmt_UNKNOWN;
    int32_t tempFormat = eImgFmt_UNKNOWN;
    switch (formatType) {
      case DmaFormatType::BAYER:
        tempFormat = bitDepth == 8 ? eImgFmt_BAYER8
                                  : bitDepth == 10
                                        ? eImgFmt_BAYER10
                                        : bitDepth == 12
                                              ? eImgFmt_BAYER12
                                              : bitDepth == 14 ? eImgFmt_BAYER14
                                                              : eImgFmt_UNKNOWN;
        break;
      case DmaFormatType::BAYER_UNPAK:
        tempFormat = bitDepth == 8 ? eImgFmt_BAYER8_UNPAK
                                  : bitDepth == 10
                                        ? eImgFmt_BAYER10_UNPAK
                                        : bitDepth == 12
                                              ? eImgFmt_BAYER12_UNPAK
                                              : bitDepth == 14
                                                    ? eImgFmt_BAYER14_UNPAK
                                                    : bitDepth == 15
                                                        ? eImgFmt_BAYER15_UNPAK
                                                        : eImgFmt_UNKNOWN;
        break;
      case DmaFormatType::FG_BAYER:
        tempFormat = bitDepth == 8
                        ? eImgFmt_FG_BAYER8
                        : bitDepth == 10
                              ? eImgFmt_FG_BAYER10
                              : bitDepth == 12
                                    ? eImgFmt_FG_BAYER12
                                    : bitDepth == 14 ? eImgFmt_FG_BAYER14
                                                      : eImgFmt_UNKNOWN;
        break;
      case DmaFormatType::FG_BAYER_RGB_3PLANE:
        tempFormat = bitDepth == 8
                        ? eImgFmt_FG_BAYER8_PAK_3PLANE
                        : bitDepth == 10
                              ? eImgFmt_FG_BAYER10_PAK_3PLANE
                              : bitDepth == 12
                                    ? eImgFmt_FG_BAYER12_PAK_3PLANE
                                    : eImgFmt_UNKNOWN;
        break;
      case DmaFormatType::YUV:
        tempFormat = bitDepth == 8
                        ? eImgFmt_NV21
                        : bitDepth == 10
                              ? eImgFmt_MTK_YUV_P010
                              : bitDepth == 12
                                    ? eImgFmt_MTK_YUV_P012
                                    : eImgFmt_UNKNOWN;
        break;
      case DmaFormatType::BAYER_UFBC:
        tempFormat = bitDepth == 10 ? eImgFmt_UFBC_BAYER10
                  : bitDepth == 12 ? eImgFmt_UFBC_BAYER12
                  : bitDepth == 14 ? eImgFmt_UFBC_BAYER14 : eImgFmt_UNKNOWN;
        break;
      case DmaFormatType::YUV_UFBC:
        tempFormat = bitDepth == 8 ? eImgFmt_UFBC_NV12
                   : bitDepth == 10 ? eImgFmt_UFBC_YUV_P010
                   : bitDepth == 12 ? eImgFmt_UFBC_YUV_P012 : eImgFmt_UNKNOWN;
        break;
      case DmaFormatType::RGB_PAK_4PLANE:
        tempFormat = bitDepth == 12 ? eImgFmt_RGB12_PAK_4PLANE
                                    : eImgFmt_UNKNOWN;
        break;
      default:
        tempFormat = eImgFmt_UNKNOWN;
        break;
    }
    if (tempFormat == eImgFmt_UNKNOWN) {
      MY_LOGE("bitDepth(%d) formatType(%d) can't map to a valid image format!",
              bitDepth, formatType);
      return false;
    }

    int32_t fg_bayer_3p = tempFormat;

    // check if temp format can be supported by portId
    bool bFound = false;
    std::vector<uint32_t> resFmt = queryFormat(drvNodeId);
    if (resFmt.size() > 0) {
      std::vector<uint32_t>::iterator it;
      for (it = resFmt.begin(); it != resFmt.end(); ++it) {
        if (tempFormat == *it || fg_bayer_3p == *it) {
          bFound = true;
        }
      }
    } else {
      MY_LOGE("drvNodeId(%d) queryFormat() fail!", drvNodeId);
      return false;
    }
    if (!bFound) {
      MY_LOGE("drvNodeId(%d) tempFormat(0x%X) not in support list!",
              drvNodeId, tempFormat);
      return false;
    }
    //
    resultFormat = tempFormat;
    return true;
  };


  auto drvNodeId = mapStreamPort(nodeId);
  if (drvNodeId == camsys::pipemgr::isp7::NODE_ID_UNKNOWN) {
    MY_LOGE("nodeId(%lu) not found", nodeId);
    return 0;
  }

  // NDD dump
  if (nodeId == camsys::p1dma::FULL_RAW) {
    TuningUtils::NddFormat Nddresult;
    TuningUtils::INdd* ins = TuningUtils::INdd::getInstance();
    if (ins && ins->force_buffer_format(Nddresult)) {
      resultFormat = Nddresult.format;
      MY_LOGD("force set FULL_RAW => format(%d) for ndd after lsc",
        resultFormat);
      return true;
    }
  }

  if (getDmaPortFormat(drvNodeId, bitDepth, formatType,
                                          resultFormat)) {
    MY_LOGD("nodeId(0x%lX) drvNodeId(%d) bitDepth(%d) formatType(%d)"
            " resultFormat(0x%X)",
            nodeId, drvNodeId, bitDepth, formatType, resultFormat);
    return true;
  }

  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::queryPreISPFormat()
    const -> SensorType {
  return SensorType::UNKNOWN;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::checkAndQueryDMAInfo(
    SensorInfo const& inSensorInfo,
    DmaSizeInfoMap<DmaSizeInfoInputParams>const& in,
    DmaSizeInfoMap<DmaSizeInfoOutputParams>& out)
    -> TryBuildState {
  SensorInfo sensorInfo = inSensorInfo;

  if (sensorInfo.size.w == 0 && sensorInfo.size.h == 0) {
    getSensorSize(sensorInfo.sensorId, sensorInfo.scenario, sensorInfo.size);
    MY_LOGW("sensorId(%d) size not exist, force to (%dx%d)",
            sensorInfo.sensorId, sensorInfo.size.w, sensorInfo.size.h);
  }
  if (sensorInfo.fps == 0) {
    int32_t fps = 0;
    getSensorFps(sensorInfo.sensorId, sensorInfo.scenario, fps);
    sensorInfo.fps = static_cast<uint32_t>(fps);
    MY_LOGW("sensorId(%d) fps not exist, force to (%d)",
            sensorInfo.sensorId, sensorInfo.fps);
  }

  return mpCamCoordinator->checkAndQueryDMAInfo(sensorInfo, in, out);
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::
    get4CellSensorSupported(int32_t const sensorId) const
    -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  uint32_t u4RawFmtType = sensorStaticInfo.rawFmtType;
  bool support = ((u4RawFmtType == SENSOR_RAW_4CELL ||
                   u4RawFmtType == SENSOR_RAW_4CELL_BAYER ||
                   u4RawFmtType == SENSOR_RAW_4CELL_HW_BAYER)
                      ? true
                      : false);
  MY_LOGD("SensorStaticInfo 4CellSensor_Support(type:%d) (support:%d)",
          u4RawFmtType, support);
  return support;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::
    getRGBWSensorSupported(int32_t const sensorId) const
    -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  MY_LOGD("sensorId : %d, RGBW support : %d",
    sensorId, sensorStaticInfo.RGBW_Support);
  return sensorStaticInfo.RGBW_Support;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getHDRSensorSupported(int32_t const sensorId) const
    -> bool {
  NSCam::SensorStaticInfo sensorStaticInfo;
  querySensorStaticInfo(sensorId, sensorStaticInfo);
  return sensorStaticInfo.HDR_Support;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamsysSensorInfoHelper::getSeamlessSwitchScenarios(int32_t const sensorId,
                       std::vector<uint32_t>& seamlessSceneList) const
    -> bool {
    int32_t forceSeamless =
             Utils::Properties::property_get_int32(
                                 "vendor.debug.camera.forceSeamlessSwitch", -1);
    if (forceSeamless == 0) {
        MY_LOGD("force disable seamless by property");
        return false;
    }
    IHalSensor* pSensorHalObj = NULL;
    IHalSensorList* const pHalSensorList = IHalSensorList::get();
    //
    if (!pHalSensorList) {
        MY_LOGE("pHalSensorList == NULL");
        return false;
    }
    pSensorHalObj = pHalSensorList->createSensor(LOG_TAG, sensorId);
    if (pSensorHalObj == NULL) {
        MY_LOGE("pSensorHalObj is NULL");
        return false;
    }
    // TODO(Edward): how to decide which sensor mode to use as src scene?
    std::vector<uint32_t> vSourceScene;
    vSourceScene.push_back(SENSOR_SCENARIO_ID_NORMAL_PREVIEW);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_NORMAL_CAPTURE);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM5);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM6);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM7);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM8);
    vSourceScene.push_back(SENSOR_SCENARIO_ID_CUSTOM9);
    bool isSeamlessSupported = false;
    for (auto scenario_source : vSourceScene) {
        //
        std::vector<uint32_t> scenarios;
        pSensorHalObj->sendCommand(pHalSensorList->querySensorDevIdx(sensorId),
                                  SENSOR_CMD_GET_SEAMLESS_SCENARIOS,
                                  (MUINTPTR)&scenario_source,
                                  (MUINTPTR)&scenarios, 0);
        if ((scenarios.size() != 0 && scenarios[0] != 0xff)) {
            isSeamlessSupported = true;
            seamlessSceneList.emplace_back(scenario_source);
            for (auto sceneId : scenarios) {
                seamlessSceneList.emplace_back(sceneId);
            }
            break;
        }
    }
    //
    pSensorHalObj->destroyInstance(LOG_TAG);
    // for only debugging, this should be removed.
    if (forceSeamless == 1) {
        MY_LOGD("for debugging: force seamless scene query 1,7");
        seamlessSceneList.emplace_back(1);
        seamlessSceneList.emplace_back(7);
        isSeamlessSupported = true;
    }
    return isSeamlessSupported;
}

}  // namespace utility
}  // namespace NSCam
