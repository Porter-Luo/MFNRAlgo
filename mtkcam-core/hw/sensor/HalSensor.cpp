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

#define LOG_TAG "MtkCam/HalSensor"

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <fcntl.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <string.h>
#include <sys/ioctl.h>

#include <memory>
#include <utility>
#include <vector>

#include "include/HalSensor.h"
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

// judge boot mode
/*
static MUINT32 get_boot_mode(void)
{
    MINT32 fd;
    size_t s;
    char boot_mode[4] = {'0'};
    //MT_NORMAL_BOOT 0 , MT_META_BOOT 1, MT_RECOVERY_BOOT 2, MT_SW_REBOOT 3
    //MT_FACTORY_BOOT 4, MT_ADVMETA_BOOT 5
    fd = open("/sys/class/BOOT/BOOT/boot/boot_mode", O_RDONLY);
    if (fd < 0)
    {
        MY_LOGW("fail to open: %s\n", "/sys/class/BOOT/BOOT/boot/boot_mode");
        return 0;
    }

    s = read(fd, (void *)&boot_mode, sizeof(boot_mode) - 1);
    close(fd);

    if(s <= 0)
    {
        MY_LOGW("could not read boot mode sys file\n");
        return 0;
    }

    boot_mode[s] = '\0';
    MY_LOGD("Boot Mode %d\n",atoi(boot_mode));
    return atoi(boot_mode);
}
*/

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensor::PerData::PerData() {}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensor::~HalSensor() {}

/******************************************************************************
 *
 ******************************************************************************/
NSCam::NSHalSensor::HalSensor::HalSensor()
    : IHalSensor(),
      mMutex(),
      mSensorDataMap(),
      mSensorIdx(IMGSENSOR_SENSOR_IDX_NONE),
      mPowerOnCount(0),
      mHdrMode(0),
      mPdafMode(0),
      mFramerate(0),
      mAE_Framerate(0) {
  memset(&mSensorDynamicInfo, 0, sizeof(SensorDynamicInfo));
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
NSCam::NSHalSensor::HalSensor::destroyInstance(char const* szCallerName) {
  NSCam::NSHalSensor::HalSensorList::singleton()->closeSensor(
    this, szCallerName);
}

/******************************************************************************
 *
 ******************************************************************************/
MVOID
NSCam::NSHalSensor::HalSensor::onDestroy() {
  MY_LOGD("#Sensor:%zu", mSensorDataMap.size());

  std::lock_guard _l(mMutex);

  if (mSensorIdx == IMGSENSOR_SENSOR_IDX_NONE) {
    mSensorDataMap.clear();
  } else {
    MY_LOGI("Forget to powerOff before destroying. mSensorIdx:%d", mSensorIdx);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
NSCam::NSHalSensor::HalSensor::onCreate(
                                      std::vector<MUINT> const& vSensorIndex) {
  MY_LOGD("+ #Sensor:%zu", vSensorIndex.size());

  std::lock_guard _l(mMutex);

  mSensorDataMap.clear();
  for (MUINT i = 0; i < vSensorIndex.size(); i++) {
    MUINT const uSensorIndex = vSensorIndex[i];

//    std::shared_ptr<PerData> pData(new PerData);
//    pData->getSharedPtr();
    std::shared_ptr<PerData> pData = std::make_shared<PerData>();
    std::pair<MUINT, PerDataPtr> mSensorDataMap_pair(uSensorIndex, pData);

    mSensorDataMap.push_back(mSensorDataMap_pair);
  }

  return MTRUE;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
NSCam::NSHalSensor::HalSensor::isMatch(
                                std::vector<MUINT> const& vSensorIndex) const {
  if (vSensorIndex.size() != mSensorDataMap.size()) {
    // MY_LOGD("isMatch vSensorIndex:%d, mSensorDataMap:%d",
    // vSensorIndex.size(),mSensorDataMap.size());//ToDo: remove
    return MFALSE;
  }

  for (MUINT i = 0; i < vSensorIndex.size(); i++) {
    std::pair<MUINT, PerDataPtr> mSensorDataMap_pair = mSensorDataMap[i];
    if (vSensorIndex[i] != mSensorDataMap_pair.first) {
      // MY_LOGD("isMatch vSensorIndex[i]:%d, mSensorDataMap_pair.first:%d",
      // vSensorIndex[i], mSensorDataMap_pair.first);//ToDo:remove
      return MFALSE;
    }
  }

  return MTRUE;
}

std::mutex NSCam::NSHalSensor::HalSensor::sOffsetStartExposureMutex;
int NSCam::NSHalSensor::HalSensor::sOffsetStartExposure;

std::mutex NSCam::NSHalSensor::HalSensor::sSensorPowerOnMutex[
                                                  IMGSENSOR_SENSOR_IDX_MAX_NUM];
volatile int NSCam::NSHalSensor::HalSensor::sSensorPowerOnCount[
                                            IMGSENSOR_SENSOR_IDX_MAX_NUM] = {0};

int NSCam::NSHalSensor::HalSensor::sensorPowerOnCountInc(
                                    char const* szCallerName,
                                    IMGSENSOR_SENSOR_IDX sensorIdx) {
  sSensorPowerOnCount[sensorIdx]++;
  MY_LOGD("caller(%s) sensorIdx(0x%x) powerOn count: %d", szCallerName,
          sensorIdx, sSensorPowerOnCount[sensorIdx]);
  return sSensorPowerOnCount[sensorIdx];
}

int NSCam::NSHalSensor::HalSensor::sensorPowerOnCountDec(
                                    char const* szCallerName,
                                    IMGSENSOR_SENSOR_IDX sensorIdx) {
  if (sSensorPowerOnCount[sensorIdx] > 0) {
    sSensorPowerOnCount[sensorIdx]--;
  }
  MY_LOGD("caller(%s) sensorIdx(0x%x) powerOn count: %d", szCallerName,
          sensorIdx, sSensorPowerOnCount[sensorIdx]);
  return sSensorPowerOnCount[sensorIdx];
}

int NSCam::NSHalSensor::HalSensor::getSensorPowerOnCount(
                                              IMGSENSOR_SENSOR_IDX sensorIdx) {
  return sSensorPowerOnCount[sensorIdx];
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
NSCam::NSHalSensor::HalSensor::switchAovMclkUlposc(char const* szCallerName,
                   MUINT const* pArrayOfIndex) {
  if (!(NSCam::NSHalSensor::HalSensorList::singleton()
            ->queryEnumInfoByIndex(*pArrayOfIndex))) {
    MY_LOGE("queryEnumInfoByIndex fail");
    return MFALSE;
  }
  IMGSENSOR_SENSOR_IDX sensorIdx =
      (IMGSENSOR_SENSOR_IDX)NSCam::NSHalSensor::HalSensorList::singleton()
          ->queryEnumInfoByIndex(*pArrayOfIndex)
          ->getDeviceId();
  ImgSensorDrv* pSensorDrv = ImgSensorDrv::getInstance(sensorIdx);
  if (pSensorDrv == NULL) {
    MY_LOGE("pSensorDrv getInstance fail");
    return MFALSE;
  }

  std::lock_guard _l(mMutex);
  std::lock_guard _s(sSensorPowerOnMutex[sensorIdx]);

  MY_LOGD("caller(%s),sensorIdx(0x%x)", szCallerName, sensorIdx);

  if (pSensorDrv->switchAovMclk_Ulposc(sensorIdx) < 0) {
    MY_LOGE("pSensorDrv->switchAovMclk_Ulposc() fail");
    return MFALSE;
  }

  return MTRUE;
}

MBOOL
NSCam::NSHalSensor::HalSensor::switchAovMclkNormal(char const* szCallerName,
                   MUINT const* pArrayOfIndex) {
  if (!(NSCam::NSHalSensor::HalSensorList::singleton()
            ->queryEnumInfoByIndex(*pArrayOfIndex))) {
    MY_LOGE("queryEnumInfoByIndex fail");
    return MFALSE;
  }
  IMGSENSOR_SENSOR_IDX sensorIdx =
      (IMGSENSOR_SENSOR_IDX)NSCam::NSHalSensor::HalSensorList::singleton()
          ->queryEnumInfoByIndex(*pArrayOfIndex)
          ->getDeviceId();
  ImgSensorDrv* pSensorDrv = ImgSensorDrv::getInstance(sensorIdx);
  if (pSensorDrv == NULL) {
    MY_LOGE("pSensorDrv getInstance fail");
    return MFALSE;
  }

  std::lock_guard _l(mMutex);
  std::lock_guard _s(sSensorPowerOnMutex[sensorIdx]);

  MY_LOGD("caller(%s),sensorIdx(0x%x)", szCallerName, sensorIdx);

  if (pSensorDrv->switchAovMclk_Normal(sensorIdx) < 0) {
    MY_LOGE("pSensorDrv->switchAovMclk_Normal() fail");
    return MFALSE;
  }

  return MTRUE;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
NSCam::NSHalSensor::HalSensor::powerOn(char const* szCallerName,
                   MUINT const uCountOfIndex,
                   MUINT const* pArrayOfIndex) {
  MINT32 ret = 0;
  if (!(NSCam::NSHalSensor::HalSensorList::singleton()
            ->queryEnumInfoByIndex(*pArrayOfIndex))) {
    MY_LOGE("queryEnumInfoByIndex fail");
    return MFALSE;
  }
  IMGSENSOR_SENSOR_IDX sensorIdx =
      (IMGSENSOR_SENSOR_IDX)NSCam::NSHalSensor::HalSensorList::singleton()
          ->queryEnumInfoByIndex(*pArrayOfIndex)
          ->getDeviceId();
  ImgSensorDrv* pSensorDrv = ImgSensorDrv::getInstance(sensorIdx);
  if (pSensorDrv == NULL) {
    MY_LOGE("pSensorDrv getInstance fail");
    return MFALSE;
  }

  (void)uCountOfIndex;

  std::lock_guard _l(mMutex);
  std::lock_guard _s(sSensorPowerOnMutex[sensorIdx]);

  MY_LOGD("sensorIdx : %d", sensorIdx);

  if (mSensorIdx != IMGSENSOR_SENSOR_IDX_NONE && mSensorIdx != sensorIdx) {
    MY_LOGE("cannot powerOn more than one, sensorIdx(0x%x) powered\n ",
            mSensorIdx);
    return MFALSE;
  }

  if (getSensorPowerOnCount(sensorIdx) > 0) {
    mSensorIdx = sensorIdx;
    mPowerOnCount++;
    MY_LOGD("sensorIdx(0x%x) is already powerOn %x(%d)\n ", sensorIdx,
            mSensorIdx, mPowerOnCount);
    sensorPowerOnCountInc(szCallerName, sensorIdx);
    return MTRUE;
  }

  if (pSensorDrv->init(sensorIdx) < 0) {
    MY_LOGE("pSensorDrv->init() fail");
    return MFALSE;
  }

  for (int j = 0; j < 3; j++) {
    ret = pSensorDrv->open();
    if (ret) {
      MY_LOGE("pSensorDrv->open fail, retry = %d", j);
    } else {
      break;
    }
  }

  if (ret) {
    MY_LOGE("pSensorDrv->open fail");
    pSensorDrv->uninit();
    return MFALSE;
  }

  mSensorIdx = sensorIdx;
  mPowerOnCount++;

  MY_LOGD("- <%s> mSensorIdx = 0x%x", szCallerName, mSensorIdx);
  pSensorDrv->setIntegration();
  sensorPowerOnCountInc(szCallerName, sensorIdx);

  std::lock_guard _o(sOffsetStartExposureMutex);
  sOffsetStartExposure = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.seninf.offset_start_exposure", 0);

  return MTRUE;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL
NSCam::NSHalSensor::HalSensor::powerOff(char const* szCallerName,
                    MUINT const uCountOfIndex,
                    MUINT const* pArrayOfIndex) {
  if (!(NSCam::NSHalSensor::HalSensorList::singleton()
            ->queryEnumInfoByIndex(*pArrayOfIndex))) {
    MY_LOGE("queryEnumInfoByIndex fail");
    return MFALSE;
  }
  IMGSENSOR_SENSOR_IDX sensorIdx =
      (IMGSENSOR_SENSOR_IDX)NSCam::NSHalSensor::HalSensorList::singleton()
          ->queryEnumInfoByIndex(*pArrayOfIndex)
          ->getDeviceId();
  ImgSensorDrv* pSensorDrv;
  SensorDynamicInfo* pSensorDynamicInfo = &mSensorDynamicInfo;

  (void)uCountOfIndex;

  std::lock_guard _l(mMutex);
  std::lock_guard _s(sSensorPowerOnMutex[sensorIdx]);

  if (mSensorIdx == IMGSENSOR_SENSOR_IDX_NONE || mSensorIdx != sensorIdx) {
    MY_LOGE("<%s> power off fail. mSensorIdx = %d, sensorIdx = %d\n",
            szCallerName, mSensorIdx, sensorIdx);
    return MFALSE;
  }

  if (sensorPowerOnCountDec(szCallerName, sensorIdx) > 0) {
    mPowerOnCount--;
    MY_LOGD("mSensorIdx : %x (%d)\n ", mSensorIdx, mPowerOnCount);
    if (mPowerOnCount == 0) {
      mSensorIdx = IMGSENSOR_SENSOR_IDX_NONE;
    }
    return MTRUE;
  }

  MY_LOGD("last user of sensorIdx : %d\n ", sensorIdx);

  pSensorDrv = ImgSensorDrv::getInstance(mSensorIdx);

  if (pSensorDrv) {
    pSensorDrv->resetIntegration();
    if ((pSensorDrv->close()) != 0) {
      MY_LOGE("pSensorDrv->close fail");
      return MFALSE;
    }
    if (pSensorDrv->uninit() < 0) {
      MY_LOGE("pSensorDrv->uninit fail");
      return MFALSE;
    }
  } else {
    MY_LOGE("pSensorDrv is NULL");
    return MFALSE;
  }

  /*seninf mux disable*/
  pSensorDynamicInfo->config_infos.clear();
  pSensorDynamicInfo->TgInfo = pSensorDynamicInfo->HDRInfo =
      pSensorDynamicInfo->PDAFInfo = CAM_TG_NONE;

  MY_LOGD("- <%s> mSensorIdx = 0x%x\n", szCallerName, mSensorIdx);
  mPowerOnCount = 0;
  mSensorIdx = IMGSENSOR_SENSOR_IDX_NONE;

  return MTRUE;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL NSCam::NSHalSensor::HalSensor::querySensorDynamicInfo(MUINT32 indexDual,
                                        SensorDynamicInfo* pSensorDynamicInfo) {
  (void)indexDual;
  SensorDynamicInfo* pmSensorDynamicInfo = &mSensorDynamicInfo;
  // memcpy(pSensorDynamicInfo, &mSensorDynamicInfo, sizeof(SensorDynamicInfo));
  // vector must be assined one by one
  // MY_LOGE("sizeof(SensorDynamicInfo) %d",sizeof(SensorDynamicInfo));
  pSensorDynamicInfo->TgInfo = pmSensorDynamicInfo->TgInfo;
  pSensorDynamicInfo->pixelMode = pmSensorDynamicInfo->pixelMode;
  pSensorDynamicInfo->TgVR1Info = pmSensorDynamicInfo->TgVR1Info;
  pSensorDynamicInfo->TgVR2Info = pmSensorDynamicInfo->TgVR2Info;
  pSensorDynamicInfo->TgCLKInfo = pmSensorDynamicInfo->TgCLKInfo;
  pSensorDynamicInfo->HDRInfo = pmSensorDynamicInfo->HDRInfo;
  pSensorDynamicInfo->PDAFInfo = pmSensorDynamicInfo->PDAFInfo;
  pSensorDynamicInfo->HDRPixelMode = pmSensorDynamicInfo->HDRPixelMode;
  pSensorDynamicInfo->PDAFPixelMode = pmSensorDynamicInfo->PDAFPixelMode;
  for (int i = 0; i < HDR_DATA_MAX_NUM; i++) {
    pSensorDynamicInfo->CamInfo[i] = pmSensorDynamicInfo->CamInfo[i];
    pSensorDynamicInfo->PixelMode[i] = pmSensorDynamicInfo->PixelMode[i];
  }
  pSensorDynamicInfo->config_infos.clear();
  for (unsigned int i = 0; i < pmSensorDynamicInfo->config_infos.size(); i++)
    pSensorDynamicInfo->config_infos.push_back(
        pmSensorDynamicInfo->config_infos[i]);
  return MTRUE;
}

/******************************************************************************
 *
 ******************************************************************************/
MBOOL NSCam::NSHalSensor::HalSensor::configure(MUINT const uCountOfParam,
                           ConfigParam const* pConfigParam) {
  MINT32 ret = MFALSE;
  if (!(NSCam::NSHalSensor::HalSensorList::singleton()
          ->queryEnumInfoByIndex(pConfigParam->index))) {
    MY_LOGE("queryEnumInfoByIndex fail");
    return MFALSE;
  }
  IMGSENSOR_SENSOR_IDX sensorIdx =
      (IMGSENSOR_SENSOR_IDX)NSCam::NSHalSensor::HalSensorList::singleton()
          ->queryEnumInfoByIndex(pConfigParam->index)
          ->getDeviceId();

  (void)uCountOfParam;

  std::lock_guard _l(mMutex);

  if (mSensorIdx == IMGSENSOR_SENSOR_IDX_NONE || mSensorIdx != sensorIdx) {
    MY_LOGE("configure fail. mSensorIdx = %d, sensorIdx = %d\n", mSensorIdx,
            sensorIdx);
    return MFALSE;
  }

  ImgSensorDrv* const pSensorDrv = ImgSensorDrv::getInstance(mSensorIdx);

  if (!pSensorDrv) {
    MY_LOGE("getInstance fail");
    return MFALSE;
  }

  /*reset mAE_Framerate whenever configure a latest scenario*/
  mAE_Framerate = 0;

  // TODO(MTK)
#if 0
    if (pConfigParam->HDRMode) {  // vHDR mode
        MUINT hdr_lv = 0xffffffff;
        if (pConfigParam->exposureTime > 0 && pConfigParam->exposureTime_se > 0
           && pConfigParam->gain > 0) {
            if (pConfigParam->HDRMode == SENSOR_VHDR_MODE_ZVHDR
              && pConfigParam->gain_se > 0) {  // ZVHDR mode: needs dual gain
                ret = pSensorDrv->sendCommand(CMD_SENSOR_SET_HDR_SHUTTER,
                  (MUINTPTR)&(pConfigParam->exposureTime),
                  (MUINTPTR)&(pConfigParam->exposureTime_se),
                  (MUINTPTR)&(hdr_lv));
                ret = pSensorDrv->sendCommand(CMD_SENSOR_SET_SENSOR_DUAL_GAIN,
                  (MUINTPTR)&(pConfigParam->gain),
                  (MUINTPTR)&(pConfigParam->gain_se));
            }  else if (csi.pInfo->HDR_Support == MVHDR_SUPPORT_MultiCAMSV) {
                // 3HDR mode: needs triple shutter/gain
                ret = pSensorDrv->sendCommand(CMD_SENSOR_SET_HDR_TRI_SHUTTER,
                  (MUINTPTR)&(pConfigParam->exposureTime),
                  (MUINTPTR)&(pConfigParam->exposureTime_me),
                  (MUINTPTR)&(pConfigParam->exposureTime_se));
                ret = pSensorDrv->sendCommand(CMD_SENSOR_SET_HDR_TRI_GAIN,
                  (MUINTPTR)&(pConfigParam->gain),
                  (MUINTPTR)&(pConfigParam->gain_me),
                  (MUINTPTR)&(pConfigParam->gain_se));
            } else {
                ret = pSensorDrv->sendCommand(CMD_SENSOR_SET_HDR_SHUTTER,
                  (MUINTPTR)&(pConfigParam->exposureTime),
                  (MUINTPTR)&(pConfigParam->exposureTime_se),
                  (MUINTPTR)&(hdr_lv));
                ret = pSensorDrv->sendCommand(CMD_SENSOR_SET_SENSOR_GAIN,
                  (MUINTPTR)&(pConfigParam->gain));
            }
        }
    } else {  //  normal mode
        if (pConfigParam->exposureTime > 0 && pConfigParam->gain > 0) {
            ret = pSensorDrv->sendCommand(CMD_SENSOR_SET_SENSOR_EXP_TIME,
              (MUINTPTR)&(pConfigParam->exposureTime));
            ret = pSensorDrv->sendCommand(CMD_SENSOR_SET_SENSOR_GAIN,
              (MUINTPTR)&(pConfigParam->gain));
        }
    }
#endif

  return (ret == 0);
}

/******************************************************************************
 *
 ******************************************************************************/
MINT NSCam::NSHalSensor::HalSensor::sendCommand(MUINT indexDual,
                            MUINTPTR cmd,
                            MUINTPTR arg1,
                            MUINTPTR arg2,
                            MUINTPTR arg3,
                            int req_fd) {
  MINT32 ret = 0;
  IMGSENSOR_SENSOR_IDX sensorDevId = IMGSENSOR_SENSOR_IDX_MAP(indexDual);

  ImgSensorDrv* const pSensorDrv = ImgSensorDrv::getInstance(sensorDevId);
  // int debug_log_predefined = sensor_ctrl_g_debug_log_more();

#ifdef CONFIG_MTK_CAM_SECURE
  MUINT32 isSecure = 0;
#endif

  if (pSensorDrv == NULL) {
    MY_LOGE("pSensorDrv getInstance fail");
    return MFALSE;
  }

  if (sensorDevId == IMGSENSOR_SENSOR_IDX_NONE) {
    MY_LOGE("Wrong sensor index: %d\n", indexDual);
    return SENSOR_UNKNOWN_ERROR;
  }

  switch (cmd) {
    case SENSOR_CMD_SET_MAX_FRAME_RATE_BY_SCENARIO: {
      ret = pSensorDrv->sendCommand(cmd, arg1, arg2, arg3);
      /* memorize framerate in global variable*/
      if (arg2 != 0) {
        mAE_Framerate = *(reinterpret_cast<MUINT32*>(arg2));
        MY_LOGD("set max AE framerate = %d", mAE_Framerate);
      }
      break;
    }

#if 0  // TODO(MTK)
    case SENSOR_CMD_GET_HORIZONTAL_BLANKING:
    {
        MINT32 scenarioId = 0;
        SensorDynamicInfo *psensorDynamicInfo = &mSensorDynamicInfo;
        MUINT32            pixelNum = 0;
        MUINT32            pixelClock = 0;
        MUINT32            hSize = 0;
        int mux = 0;

        scenarioId = pSensorDrv->getScenarioId();
        ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO,
          (MUINTPTR)&scenarioId, (MUINTPTR)&pixelNum);
        std::vector<SeninfConfigInfo>::iterator it
          = psensorDynamicInfo->config_infos.begin();
        for (; it != psensorDynamicInfo->config_infos.end(); ++it) {
            if (it->tg_info != *(reinterpret_cast<MUINT32 *>(arg1)))
                continue;
            if (it->feature_type == VC_RAW_DATA) {
                mux = it->seninf_mux_info;
                hSize = IS_MUX_HW_BUFFERED(mux)
                  ? (pixelNum & 0xFFFF) : it->grab_size_x;
                break;
            } else {
                mux = it->seninf_mux_info;
                if (IS_MUX_HW_BUFFERED(mux)) {
                    hSize = pixelNum & 0xFFFF;
                        break;
                } else {
                    if (it->grab_size_x > hSize)
                        hSize = it->grab_size_x;  //  the largest one as peak
                    else
                        continue;
                }
            }
        }

        ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO,
          (MUINTPTR)&scenarioId,
          (MUINTPTR)&pixelClock);

        /* Unit: 10ns */
        *(reinterpret_cast<MUINT32*>(arg2))
          = (MUINT32)(static_cast<double>(100000000) *
            ((pixelNum & 0xFFFF) - hSize) / pixelClock);
        *(reinterpret_cast<MUINT32*>(arg3))
          = (MUINT32)(static_cast<double>(100000000) *
            (pixelNum & 0xFFFF) / pixelClock);

        break;
    }
#endif
    case SENSOR_CMD_GET_START_OF_EXPOSURE: {
      // arg1 scenario id, arg2 tSof, arg3 = EXP/tSoE;
      if (!arg2 || !arg3) {
        MY_LOGE(
          "SENSOR_CMD_GET_START_OF_EXPOSURE fail arg2 %lu arg3 %lu\n",
           arg2,
           arg3);
        break;
      }

      MINT32 offset = 0;
      MINT64 tSoF = (*(reinterpret_cast<MINT64*>(arg2)));
      MINT64 tExp = (*(reinterpret_cast<MINT64*>(arg3)));
      MINT64 tSoE = 0;

      // int offset_predefined = NSCam::Utils::Properties::property_get_int32(
      //     "vendor.debug.seninf.offset_start_exposure", 0);
      int offset_predefined = sOffsetStartExposure;
      if (offset_predefined != 0) {
        tSoE = tSoF - tExp + offset_predefined;
      } else {
        MUINT32 scenarioId = (arg1) ?
            (*(reinterpret_cast<MUINT32*>(arg1))) : pSensorDrv->getScenarioId();

        ret = pSensorDrv->sendCommand(
            CMD_SENSOR_GET_OFFSET_TO_START_OF_EXPOSURE,
            (MUINTPTR)&scenarioId, (MUINTPTR)&offset);
#define OFFSET_START_EXPOSURE 3000000
#ifdef OFFSET_START_EXPOSURE
        if (offset == 0)
          offset = OFFSET_START_EXPOSURE;
#endif
        tSoE = tSoF - tExp + offset;
      }
      // if (debug_log_predefined)
      //   MY_LOGD("SENSOR_CMD_GET_START_OF_EXPOSURE offset %d tSoF %lld,"
      //     "tExp %lld tSoE %lld offset_predefined %d\n",
      //     offset, tSoF, tExp, tSoE, offset_predefined);
      *((reinterpret_cast<MINT64*>(arg3))) = tSoE;
    } break;
    case SENSOR_CMD_GET_SENSOR_PIXELMODE:
      *(reinterpret_cast<MUINT32*>(arg3)) = mSensorDynamicInfo.pixelMode;
      break;

    //  LSC funciton need open after sensor Power On
    case SENSOR_CMD_GET_SENSOR_POWER_ON_STETE:
      *(reinterpret_cast<MUINT32*>(arg1)) =
          (mSensorIdx != IMGSENSOR_SENSOR_IDX_NONE) ? 1 << mSensorIdx : 0;
      break;

    case SENSOR_CMD_GET_VERTICAL_BLANKING: {
      SensorCropWinInfo cropInfo;
      MUINT32 lineNum = 0;
      MUINT64 pixelClock = 0;
      MUINT32 frameRate = 0;
      MUINT32 scenarioId = (arg2) ?
        (*(reinterpret_cast<MUINT32*>(arg2))) : pSensorDrv->getScenarioId();

      ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO,
          (MUINTPTR)&scenarioId, (MUINTPTR)&lineNum);
      ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_SENSOR_CROP_WIN_INFO,
          (MUINTPTR)&scenarioId, (MUINTPTR)&cropInfo);
#define GET_PCLK_BY_SCENARIO
#ifdef GET_PCLK_BY_SCENARIO
      ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO,
          (MUINTPTR)&scenarioId, (MUINTPTR)&pixelClock);
#else
      ret = pSensorDrv->sendCommand(CMD_SENSOR_GET_PIXEL_CLOCK_FREQ,
                                    (MUINTPTR)&pixelClock);
#endif
      ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_DEFAULT_FRAME_RATE_BY_SCENARIO,
          (MUINTPTR)&scenarioId, (MUINTPTR)&frameRate);

      if (pixelClock != 0 && frameRate != 0) {
        *(reinterpret_cast<MUINT32*>(arg1)) =
            (MUINT32)(static_cast<double>(10000000) / frameRate -
                static_cast<double>(cropInfo.h2_tg_size) * (lineNum & 0xFFFF) *
                1000000 / pixelClock);
      } else {
        *(reinterpret_cast<MUINT32*>(arg1)) = 0;
        MY_LOGW("Wrong pixel clock or framerate %llu %d\n", pixelClock,
                frameRate);
      }
      // if (debug_log_predefined)
      // MY_LOGD("SENSOR_CMD_GET_VERTICAL_BLANKING: vb_time = %d, lineNum = %d,"
      // "pixelClock = %llu, frameRate = %d, scenario = %u\n",
      // *(reinterpret_cast<MUINT32*>(arg1)), lineNum, pixelClock, frameRate,
      //  scenarioId);
      break;
    }

    case SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER: {
      SensorCropWinInfo cropInfo;
      MUINT64 pixelClock = 0;
      MUINT32 lineLength = 0;
      MUINT32 scenarioId = (arg3) ?
        (*(reinterpret_cast<MUINT32*>(arg3))) : pSensorDrv->getScenarioId();
      MUINT32 customReadout = 0;

      pSensorDrv->sendCommand(
          CMD_SENSOR_GET_CUSTOM_READOUT_BY_SCENARIO,
          (MUINTPTR)&scenarioId,
          (MUINTPTR)&customReadout);

      if (customReadout != 0) {
          *(reinterpret_cast<MUINT32*>(arg1)) = customReadout;
      } else {
          ret = pSensorDrv->sendCommand(
              CMD_SENSOR_GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO,
              (MUINTPTR)&scenarioId,
              (MUINTPTR)&lineLength);
          ret =
              pSensorDrv->sendCommand(CMD_SENSOR_GET_SENSOR_CROP_WIN_INFO,
                                      (MUINTPTR)&scenarioId,
                                      (MUINTPTR)&cropInfo);
          ret = pSensorDrv->sendCommand(
            CMD_SENSOR_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO,
            (MUINTPTR)&scenarioId,
            (MUINTPTR)&pixelClock);

          if (pixelClock != 0) {
            *(reinterpret_cast<MUINT32*>(arg1)) =
                (MUINT32)(static_cast<double>((lineLength & 0xFFFF)) *
                  cropInfo.h2_tg_size *
                  1000000000 / pixelClock); /* unit: ns */
          } else {
            *(reinterpret_cast<MUINT32*>(arg1)) = 0;
            MY_LOGW("Wrong pixel clock\n");
          }
      }
    }
      break;
    case SENSOR_CMD_GET_STAGGER_MAX_EXP_TIME:
    {
      ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_STAGGER_MAX_EXP_TIME, arg1, arg2, arg3);
    }
      break;
    case SENSOR_CMD_GET_SEAMLESS_SCENARIOS:
    {
      ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_SEAMLESS_SCENARIOS, arg1, arg2);
    }
      break;
//    case SENSOR_CMD_SEAMLESS_SWITCH:
//      break;
    case SENSOR_CMD_GET_DO_NOT_POWER_ON:
    {
      ret = pSensorDrv->sendCommand(
          CMD_SENSOR_GET_DO_NOT_POWER_ON, arg1);
    }
      break;
    default:
      ret = pSensorDrv->sendCommand(cmd, arg1, arg2, arg3, req_fd);
      if (ret < 0) {
        MY_LOGE("[sendCommand] sendCommand fail! %lu\n", cmd);
      }
      break;
  }

  return ret;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 NSCam::NSHalSensor::HalSensor::setDebugInfo(
                                                IBaseCamExif* pIBaseCamExif) {
  (void)pIBaseCamExif;
  return 0;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 NSCam::NSHalSensor::HalSensor::reset() {
  MINT32 ret = 0;
  ImgSensorDrv* const pSensorDrv = ImgSensorDrv::getInstance(mSensorIdx);
  MINT32 CurScenarioId = 0;

  if (pSensorDrv == NULL) {
    MY_LOGE("pSensorDrv getInstance fail");
    return MFALSE;
  }

  CurScenarioId = pSensorDrv->getScenarioId();

  std::lock_guard _l(mMutex);
#ifdef CONFIG_MTK_CAM_SECURE
  pSensorDrv->sendCommand(CMD_SENSOR_SET_STREAMING_SUSPEND);
#endif
  if ((pSensorDrv->close()) < 0) {
    MY_LOGE("pSensorDrv->close fail");
    return MFALSE;
  }

  for (int j = 0; j < 3; j++) {
    ret = pSensorDrv->open();
    if (ret) {
      MY_LOGE("pSensorDrv->open fail, retry = %d ", j);
    } else {
      break;
    }
  }

  pSensorDrv->setScenario((SENSOR_SCENARIO_ID_ENUM)CurScenarioId, mFramerate,
                          mHdrMode, mPdafMode);

  if (mAE_Framerate != 0) {
    MY_LOGD("reset and set max frame rate scenario = %d, set frame rate = %d",
            CurScenarioId, mAE_Framerate);
    pSensorDrv->sendCommand(SENSOR_CMD_SET_MAX_FRAME_RATE_BY_SCENARIO,
                            (MUINTPTR)&CurScenarioId, (MUINTPTR)&mAE_Framerate,
                            0);
  }

  pSensorDrv->sendCommand(CMD_SENSOR_SET_STREAMING_RESUME);

  return ret;
}

MBOOL NSCam::NSHalSensor::HalSensor::initSetting(
        char const* szCallerName,
        MUINT const sensorIndex) {
  MINT32 ret = 0;
  if (!(NSCam::NSHalSensor::HalSensorList::singleton()
          ->queryEnumInfoByIndex(sensorIndex))) {
    MY_LOGE("queryEnumInfoByIndex fail");
    return MFALSE;
  }
  IMGSENSOR_SENSOR_IDX sensorIdx =
      (IMGSENSOR_SENSOR_IDX)NSCam::NSHalSensor::HalSensorList::singleton()
          ->queryEnumInfoByIndex(sensorIndex)
          ->getDeviceId();
  ImgSensorDrv* pSensorDrv = ImgSensorDrv::getInstance(sensorIdx);
  if (pSensorDrv == NULL) {
    MY_LOGE("pSensorDrv getInstance fail");
    return MFALSE;
  }

  std::lock_guard _l(mMutex);

  return pSensorDrv->initSetting();
}

