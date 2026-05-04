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

#define LOG_TAG "StrobeHal"

/* camera headers */
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
/* aaa headers */
#include <strobe_drv.h>

/* aaa common headers */
#include <aaa_hal_private.h>
#include <mtkcam-core/aaa/include/private/aaa_utils.h>
#include <aaahal/source/Hal3A/utils/property_utils.h>

/* custom headers */
#include <camera_custom_nvram.h>
#include <flash_tuning_custom.h>
#include <strobe_param.h>

/* flash headers */
#include <strobe_hal.h>
// #include "flash_mgr.h"
#include <strobe_utils.h>

/* kernel headers */
#include <kd_camera_feature.h>

#include <array>
#include <algorithm>
#include <memory>

/***********************************************************
 * Strobe handler
 **********************************************************/
STROBE_DEVICE_ENUM getStrobeDevice(int sensorFacing) {
  /*
   * typedef enum {
   *    STROBE_DEVICE_NONE = 0,
   *    STROBE_DEVICE_FLASHLIGHT,
   *    STROBE_DEVICE_LED,
   *    STROBE_DEVICE_XENON,
   *    STROBE_DEVICE_DISPLAY,
   *    STROBE_DEVICE_IR,
   * } STROBE_DEVICE_ENUM;
   */
  return cust_getStrobeDevice(sensorFacing);
}

STROBE_TYPE_ENUM getStrobeType(int sensorIdx) {
  int facing = 0, num = 0;
  NS3Av3::mapSensorIdxToFace(sensorIdx, facing, num);

  if (facing == 1)
    return STROBE_TYPE_FRONT;

  return STROBE_TYPE_REAR;
}

int getStrobeCtNum(int sensorFacing) {
  /*
   * WARNING, be careful of mapping relationship between
   *
   * typedef enum {
   *    STROBE_TYPE_NONE = 0,
   *    STROBE_TYPE_REAR = 1,
   *    STROBE_TYPE_FRONT = 2,
   * } STROBE_TYPE_ENUM;
   *
   * typedef enum {
   *    DUAL_CAMERA_NONE_SENSOR = 0,
   *    DUAL_CAMERA_MAIN_SENSOR = 1,
   *    DUAL_CAMERA_SUB_SENSOR = 2,
   *    DUAL_CAMERA_MAIN_2_SENSOR = 4,
   *    DUAL_CAMERA_MAIN_SECOND_SENSOR = 4,
   *    DUAL_CAMERA_SUB_2_SENSOR   = 8,
   *    DUAL_CAMERA_SENSOR_MAX
   * } CAMERA_DUAL_CAMERA_SENSOR_ENUM;
   */
  if (cust_isDualFlashSupport(sensorFacing))
    return 2;
  return 1;
}

/***********************************************************
 * Flash Hal
 **********************************************************/
IHalFlash* IHalFlash::getInstance(MINT32 const i4SensorOpenIdx) {
  return StrobeHal::getInstance(i4SensorOpenIdx);
}

StrobeHal::StrobeHal(int sensorIdx)
    : mSensorIdx(sensorIdx),
      mSensorFacing(0),
      mTorchStatus(0),
      mDriverFault(0),
      mMaxDuty(0),
      mMaxDutyLT(0),
      mMaxTorchDuty(0),
      mHasHw(0),
      mInCharge(1),
      mSetCharger(0),
      mpStrobe(NULL),
      mpStrobe2(NULL),
      mStrobeDevice(STROBE_DEVICE_NONE),
      mStrobeTypeId(STROBE_TYPE_NONE),
      mStrobeCtNum(0),
      mStrobePartId(1),
      mTorchLevel(-1) {
  /* set debug */
  setDebug();

  logI("StrobeHal(): sensorIdx(%d).", mSensorIdx);

  /* clear data structure */
  memset(&mStrobeHalTimeInfo, 0, sizeof(mStrobeHalTimeInfo));
  memset(&mStrobeHalInfo, 0, sizeof(mStrobeHalInfo));
  FLASH_PROJECT_PARA prjPara = {0};
  int num = 0;

  NS3Av3::mapSensorIdxToFace(mSensorIdx, mSensorFacing, num);
  /* setup strobe hardware */
  mStrobeDevice = getStrobeDevice(mSensorFacing);
  mStrobeTypeId = getStrobeType(mSensorIdx);
  mStrobeCtNum = getStrobeCtNum(mSensorFacing);
  mpStrobe = StrobeDrv::getInstance(mStrobeDevice, mStrobeTypeId, 1);
  if (!mpStrobe) {
    logE("StrobeHal(): mpStrobe NULL, use default");
    mpStrobe = StrobeDrv::getInstance(STROBE_DEVICE_FLASHLIGHT,
                                      mStrobeTypeId, 1);
  }

  if (mStrobeCtNum > 1) {
    mpStrobe2 = StrobeDrv::getInstance(mStrobeDevice, mStrobeTypeId, 2);
    if (!mpStrobe2) {
      logE("StrobeHal(): mpStrobe2 NULL, use default");
      mpStrobe2 = StrobeDrv::getInstance(STROBE_DEVICE_FLASHLIGHT,
                                         mStrobeTypeId, 2);
    }
  }

  if (!mpStrobe) {
    logE("StrobeHal(): mpStrobe NULL");
    return;
  }

  mpStrobe->getPartId(&mStrobePartId);
  if (mStrobePartId < 1 || mStrobePartId > 2) {
    logE("StrobeHal(): invalid part id.");
    mStrobePartId = 1;
  }
  cust_setFlashPartId(mSensorFacing,
                      mStrobePartId); /* WARNING, sernsorDev in custom */
  mpStrobe->hasFlashHw(&mHasHw);

  mMaxTorchDuty = cust_getMaxTorchDuty(mStrobeTypeId, 1, mStrobePartId);

  /*
   * Get project parameters.
   * It's fine if failed to get NVRAM. (pNvram is NULL).
   */
  prjPara = cust_getFlashProjectPara_V3(mSensorFacing);

  /* set strobe info */
  mpStrobe->setStrobeInfo(prjPara.dutyNum,
          prjPara.coolTimeOutPara.tabNum, prjPara.coolTimeOutPara.tabId,
          prjPara.coolTimeOutPara.timOutMs,
          prjPara.coolTimeOutPara.coolingTM);
  if (mStrobeCtNum > 1)
      mpStrobe2->setStrobeInfo(prjPara.dutyNumLT,
              prjPara.coolTimeOutParaLT.tabNum,
              prjPara.coolTimeOutParaLT.tabId,
              prjPara.coolTimeOutParaLT.timOutMs,
              prjPara.coolTimeOutParaLT.coolingTM);

  /* setup flash hal info */
  int duty = 0;
  int dutyLt = 0;
  cust_getFlashHalTorchDuty(mSensorFacing, &duty,
                            &dutyLt); /* WARNING, sernsorDev in custom */
  mStrobeHalInfo[STROBE_HAL_SCENARIO_TORCH].duty = duty;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_TORCH].dutyLt = dutyLt;
  /*For its pass. The parameter should be obtained from NVRAM*/
  mStrobeHalInfo[STROBE_HAL_SCENARIO_MAIN_FLASH].duty = duty;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_MAIN_FLASH].dutyLt = dutyLt;

  /* temp solution */
  mStrobeHalInfo[STROBE_HAL_SCENARIO_VIDEO_TORCH].duty = 6;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_VIDEO_TORCH].dutyLt = 0;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_AF_LAMP].duty = 6;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_AF_LAMP].dutyLt = 0;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_PRE_FLASH].duty = 6;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_PRE_FLASH].dutyLt = 0;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_LOW_POWER].duty = 6;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_LOW_POWER].dutyLt = 6;

  /* show attribute */
  show();
}

#define MY_INST NS3Av3::INST_T<StrobeHal>
static std::array<MY_INST, SENSOR_IDX_MAX> gMultiton;

StrobeHal* StrobeHal::getInstance(int sensorIdx) {
  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<StrobeHal>(sensorIdx);
  });

  return rSingleton.instance.get();
}

void StrobeHal::destroyInstance() {}

/***********************************************************
 * Misc
 **********************************************************/
static int verifyScenario(STROBE_HAL_SCENARIO_ENUM scenario) {
  if (scenario < STROBE_HAL_SCENARIO_TORCH ||
      scenario >= STROBE_HAL_SCENARIO_NUM)
    return -1;
  return 0;
}

void StrobeHal::show() {
  logI(
      "Device: (%d), Type: (%d), CT number: (%d), Part ID: (%d), HW(%d), in "
      "charge(%d).",
      mStrobeDevice, mStrobeTypeId, mStrobeCtNum, mStrobePartId, mHasHw,
      mInCharge);
}

/***********************************************************
 * Life cycle
 **********************************************************/
int StrobeHal::init() {
  logI("init().");

  if (mHasHw) {
    mpStrobe->init();
    mpStrobe->getMaxDuty(&mMaxDuty);
    mpStrobe->lowPowerDetectStart(
        mStrobeHalInfo[STROBE_HAL_SCENARIO_LOW_POWER].duty);
    if (mStrobeCtNum > 1) {
      mpStrobe2->init();
      mpStrobe2->getMaxDuty(&mMaxDutyLT);
      mpStrobe2->lowPowerDetectStart(
          mStrobeHalInfo[STROBE_HAL_SCENARIO_LOW_POWER].dutyLt);
    }
  } else {
    logI("HasHW (%d), the current module does't support strobe", mHasHw);
  }
  return 0;
}

int StrobeHal::uninit() {
  std::lock_guard<std::mutex> lock(mLock);

  logI("uninit().");

  /* increase charger voltage */
  if (mSetCharger && mHasHw) {
    setCharger(0);
    mSetCharger = 0;
  }

  if (mHasHw) {
    mpStrobe->lowPowerDetectEnd();
    mpStrobe->uninit();
    if (mStrobeCtNum > 1) {
      mpStrobe2->lowPowerDetectEnd();
      mpStrobe2->uninit();
    }
  } else {
    logI("HasHW (%d), the current module does't support strobe", mHasHw);
  }
  return 0;
}

int StrobeHal::start() {
  std::lock_guard<std::mutex> lock(mLock);

  /* decrease charger voltage
   *
   * Note, this is NOT a symmetric mechanism.
   * Flash set charger at the FIRST TIME of start() but clear at uninit().
   *
   * Flash CANNOT set charger at init(),
   * becuase camera operation is not the only behavior to open camera device.
   * (ex. boot procedure of Android HAL1 and VT.)
   */

  if (!mSetCharger && mHasHw) {
    setCharger(1);
    mSetCharger = 1;
  }
  return 0;
}

int StrobeHal::stop() {
  return 0;
}

/***********************************************************
 * Attribute
 **********************************************************/
int StrobeHal::getStrobeCap(strobe_drv_cap* drv_cap) {
  drv_cap->hasHw = mHasHw;
  getCurrentTab(drv_cap->ITabHt, drv_cap->ITabLt);
  drv_cap->maxDuty = mMaxDuty;
  drv_cap->maxDutyLt = mMaxDutyLT;
  drv_cap->partId = mStrobePartId;
  return 0;
}

int StrobeHal::getStrobeInfo(strobe_drv_info* drv_info) {
  drv_info->isAvailable = isAvailable();
  if (mHasHw) {
    drv_info->isOn = isAFLampOn();
    drv_info->inCharge = mInCharge;
    // getBattVol(&drv_info->battVol);
    isLowPower(&drv_info->isLowPower);
    isChargerReady(&drv_info->chargerStatus);
    drv_info->driverFault = mDriverFault;
    drv_info->timeInfo = getTimeInfo();
  }
  return 0;
}

int StrobeHal::setInfo(STROBE_HAL_SCENARIO_ENUM scenario, StrobeHalInfo info) {
  /* verify arguments */
  if (verifyScenario(scenario)) {
    logE("setInfo(): invalid arguments.");
    return -1;
  }

  logI("setInfo(): scenario(%d).", scenario);
  mStrobeHalInfo[scenario] = info;

  return 0;
}

int StrobeHal::setInfoDuty(STROBE_HAL_SCENARIO_ENUM scenario,
                           StrobeHalInfo* info) {
  /* verify arguments */
  if (verifyScenario(scenario)) {
    logE("setInfoDuty(): invalid arguments.");
    return -1;
  }

  if (scenario != STROBE_HAL_SCENARIO_MAIN_FLASH) {
    return 0;
  }

  logI("setInfoDuty(): scenario(%d).", scenario);

  int timeout;
  mpStrobe->getTimeOutTime(info->duty, &timeout);
  if (timeout == ENUM_FLASH_TIME_NO_TIME_OUT)
    timeout = 0;
  info->timeout = timeout;

  if (mStrobeCtNum > 1) {
    mpStrobe2->getTimeOutTime(info->dutyLt, &timeout);
    if (timeout == ENUM_FLASH_TIME_NO_TIME_OUT)
      timeout = 0;
    info->timeoutLt = timeout;
  }
  mStrobeHalInfo[scenario] = *info;

  return 0;
}

int StrobeHal::setInitialDuty(strobe_duty_setting* setting) {
  StrobeHalInfo info = {0};
  logD("pfduty:%d,%d",
       setting[STROBE_HAL_SCENARIO_PRE_FLASH].duty,
       setting[STROBE_HAL_SCENARIO_PRE_FLASH].dutyLt);

  mStrobeHalInfo[STROBE_HAL_SCENARIO_VIDEO_TORCH].duty =
      setting[STROBE_HAL_SCENARIO_VIDEO_TORCH].duty;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_VIDEO_TORCH].dutyLt =
      setting[STROBE_HAL_SCENARIO_VIDEO_TORCH].dutyLt;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_AF_LAMP].duty =
      setting[STROBE_HAL_SCENARIO_AF_LAMP].duty;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_AF_LAMP].dutyLt =
      setting[STROBE_HAL_SCENARIO_AF_LAMP].dutyLt;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_PRE_FLASH].duty =
      setting[STROBE_HAL_SCENARIO_PRE_FLASH].duty;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_PRE_FLASH].dutyLt =
      setting[STROBE_HAL_SCENARIO_PRE_FLASH].dutyLt;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_LOW_POWER].duty =
      setting[STROBE_HAL_SCENARIO_LOW_POWER].duty;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_LOW_POWER].dutyLt =
      setting[STROBE_HAL_SCENARIO_LOW_POWER].dutyLt;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_MAIN_FLASH_MAX].duty =
      setting[STROBE_HAL_SCENARIO_MAIN_FLASH_MAX].duty;
  mStrobeHalInfo[STROBE_HAL_SCENARIO_MAIN_FLASH_MAX].dutyLt = 0;
  info.duty = setting[STROBE_HAL_SCENARIO_MAIN_FLASH_MAX].duty;
  info.dutyLt = 0;
  setInfoDuty(STROBE_HAL_SCENARIO_MAIN_FLASH_MAX , &info);

  return 0;
}

StrobeHalTimeInfo StrobeHal::getTimeInfo() {
  logD(
      "getTimeInfo(): main flash period(%d,%d), timeout(%d,%d), is "
      "timeout(%d).",
      mStrobeHalTimeInfo.mfStartTime, mStrobeHalTimeInfo.mfEndTime,
      mStrobeHalTimeInfo.mfTimeout, mStrobeHalTimeInfo.mfTimeoutLt,
      mStrobeHalTimeInfo.mfIsTimeout);
  return mStrobeHalTimeInfo;
}

int StrobeHal::getDriverFault() {
  return mDriverFault;
}

int StrobeHal::hasHw(int* hasHw) {
  *hasHw = mHasHw;
  if (!*hasHw)
    logD("hasHw(): hasHw(%d).", *hasHw);

  return 0;
}

int StrobeHal::getPartId() {
  return mStrobePartId;
}

int StrobeHal::getInCharge() {
  return mInCharge;
}

int StrobeHal::setInCharge(int inCharge) {
  if (inCharge != mInCharge)
    logI("setInCharge(): sensorIdx(%d), inCharge(%d).", mSensorIdx, inCharge);
  mInCharge = inCharge;
  return 0;
}

int StrobeHal::isAvailable() {
  int isAvailable = mHasHw && mInCharge;

  if (!isAvailable)
    logD("isAvailable(): hasHw(%d), inCharge(%d).", mHasHw, mInCharge);

  return isAvailable;
}

int StrobeHal::getBattVol(int* battVol) {
  return mpStrobe->getBattVol(battVol);
}

int StrobeHal::isLowPower(int* battStatus) {
  return mpStrobe->isLowPower(battStatus);
}

int StrobeHal::isNeedWaitCooling(int curMs, int* waitTimeMs) {
  int isNeedWait = 1;
  float coolTM;
  float coolTMLt;
  int waitTime;
  int waitTimeLt;

  /* get wait time */
  mpStrobe->getCoolTM(mStrobeHalInfo[STROBE_HAL_SCENARIO_MAIN_FLASH].duty,
                      &coolTM);
  waitTime =
      mStrobeHalTimeInfo.mfEndTime +
      (mStrobeHalTimeInfo.mfEndTime - mStrobeHalTimeInfo.mfStartTime) * coolTM -
      (curMs + 300);
  if (mStrobeCtNum > 1) {
    mpStrobe2->getCoolTM(mStrobeHalInfo[STROBE_HAL_SCENARIO_MAIN_FLASH].dutyLt,
                         &coolTMLt);
    waitTimeLt =
        mStrobeHalTimeInfo.mfEndTime +
        (mStrobeHalTimeInfo.mfEndTime - mStrobeHalTimeInfo.mfStartTime) *
            coolTMLt -
        (curMs + 300);
    waitTime = std::max(waitTime, waitTimeLt);
  }

  /* need to wait or not */
  if (waitTime > 5000) {
    waitTime = 5000;
  } else if (waitTime < 0) {
    isNeedWait = 0;
    waitTime = 0;
  }
  *waitTimeMs = waitTime;

  return isNeedWait;
}

int StrobeHal::getMaxDuty(int* duty, int* dutyLT) {
  *duty = mMaxDuty;
  *dutyLT = mMaxDutyLT;
  return 0;
}

int StrobeHal::getCurrentByDuty(int duty) {
  int current;

  mpStrobe->getCurrentByDuty(duty, &current);

  return current;
}

int StrobeHal::getCurrentTab(int16_t* ITabHt, int16_t* ITabLt) {
  mpStrobe->getCurrentTable(ITabHt);
  if (mStrobeCtNum > 1)
    mpStrobe2->getCurrentTable(ITabLt);
  return 0;
}

/***********************************************************
 * On/Off function
 **********************************************************/
int StrobeHal::isChargerReady(int* chargerStatus) {
  return mpStrobe->isChargerReady(chargerStatus);
}

int StrobeHal::setCharger(int ready) {
  mpStrobe->setCharger(ready);
  if (mStrobeCtNum > 1)
    mpStrobe2->setCharger(ready);

  return 0;
}

int StrobeHal::isFlashOn() {
  int on = 0;
  int onLt = 0;
  mpStrobe->isOn(&on);
  if (mStrobeCtNum > 1) {
    mpStrobe2->isOn(&onLt);
  }

  return (on || onLt);
}

int StrobeHal::isAFLampOn() {
  if (!isAvailable()) {
    logD("isAFLampOn(): sensorIdx(%d) not available.", mSensorIdx);
    return 0;
  }

  int on = isFlashOn();
  logD("isAFLampOn(): (%d).", on);
  return on;
}

int StrobeHal::setPreOn() {
  int ret = 0;

  ret |= mpStrobe->setPreOn();
  if (mStrobeCtNum > 1)
    ret |= mpStrobe2->setPreOn();

  return ret;
}

int StrobeHal::setFlashOn(StrobeHalInfo info) {
  std::lock_guard<std::mutex> lock(mLock);

  logI("setFlashOn(): duty(%d), timeout(%d), lt duty(%d), lt timeout(%d).",
       info.duty, info.timeout, info.dutyLt, info.timeoutLt);

  int isLow = 0;
  isLowPower(&isLow);
  if (isLow) {
    logI("setFlashOn(): is low power.");
    return 0;
  }

  /* set duty */
  int dutyCur;
  int dutyCurLt;
  {
    mpStrobe->getDuty(&dutyCur);
    if (dutyCur != info.duty)
      mpStrobe->setDuty(info.duty);
  }
  if (mStrobeCtNum > 1) {
    mpStrobe2->getDuty(&dutyCurLt);
    if (dutyCurLt != info.dutyLt)
      mpStrobe2->setDuty(info.dutyLt);
  }

  /* set on/off */
  int bOn;
  {
    mpStrobe->isOn(&bOn);
    if (info.duty < 0) {
      mpStrobe->setOnOff(0);
    } else {
      mpStrobe->setTimeOutTime(info.timeout);
      mpStrobe->setOnOff(1);
    }
  }
  if (mStrobeCtNum > 1) {
    mpStrobe2->isOn(&bOn);
    if (info.dutyLt < 0) {
      mpStrobe2->setOnOff(0);
    } else {
      mpStrobe2->setTimeOutTime(info.timeoutLt);
      mpStrobe2->setOnOff(1);
    }
  }

  return 0;
}

int StrobeHal::setFlashOff() {
  std::lock_guard<std::mutex> lock(mLock);

  logI("setFlashOff().");

  mpStrobe->setOnOff(0);
  if (mStrobeCtNum > 1)
    mpStrobe2->setOnOff(0);

  mpStrobe->setStrobe(0);
  if (mStrobeCtNum > 1)
    mpStrobe2->setStrobe(0);

  mpStrobe->getHwFault(&mDriverFault);
  mTorchLevel = -1;

  return 0;
}

int StrobeHal::setOnOff(int enable, STROBE_HAL_SCENARIO_ENUM scenario) {
  /* verify arguments */
  if (verifyScenario(scenario)) {
    logE("setOnOff(): invalid arguments.");
    return -1;
  }
  if (scenario < 0)
    return -1;

  if (!isAvailable()) {
    logI("setOnOff(): sensorIdx(%d) not available.", mSensorIdx);
    return -1;
  }

  logI("[CAT][FLASH] setOnOff(): type:%d enable:%d scenario:%d "
       "duty:%d dutylt:%d",
       mStrobeTypeId, enable, scenario, mStrobeHalInfo[scenario].duty,
       mStrobeHalInfo[scenario].dutyLt);

  if (scenario == STROBE_HAL_SCENARIO_MAIN_FLASH ||
      scenario == STROBE_HAL_SCENARIO_MAIN_FLASH_MAX) {
    /* get timeout */
    int currentTime = getMs();
    if (enable) {
      mStrobeHalTimeInfo.mfStartTime = currentTime;
      mStrobeHalTimeInfo.mfIsTimeout = 0;
      mStrobeHalTimeInfo.mfTimeout =
          mStrobeHalInfo[scenario].timeout;
      if (mStrobeCtNum > 1)
        mStrobeHalTimeInfo.mfTimeoutLt =
            mStrobeHalInfo[scenario].timeoutLt;

      if (mStrobeHalInfo[scenario].duty >=
          cust_getMaxTorchDuty(mStrobeTypeId, 1, mStrobePartId)) {
            mpStrobe->setStrobe(1);
      } else if (mStrobeCtNum > 1 &&
          mStrobeHalInfo[scenario].dutyLt >=
          cust_getMaxTorchDuty(mStrobeTypeId, 2, mStrobePartId) ) {
            mpStrobe->setStrobe(1);
            mpStrobe2->setStrobe(1);
      }

      if (enable == 2) {
        mpStrobe->setDuty(mStrobeHalInfo[scenario].duty);
        if (mStrobeCtNum > 1) {
          mpStrobe2->setDuty(
            mStrobeHalInfo[scenario].dutyLt);
        }

        mpStrobe->setOnOff(2);
        if (mStrobeCtNum > 1) {
          mpStrobe2->setOnOff(2);
        }
        return 0;
      }
    } else {
      mStrobeHalTimeInfo.mfEndTime = currentTime;

      int flashOnPeriod =
          mStrobeHalTimeInfo.mfEndTime - mStrobeHalTimeInfo.mfStartTime;
      if (flashOnPeriod > mStrobeHalTimeInfo.mfTimeout &&
          mStrobeHalTimeInfo.mfTimeout)
        mStrobeHalTimeInfo.mfIsTimeout = 1;
      if (mStrobeCtNum > 1)
        if (flashOnPeriod > mStrobeHalTimeInfo.mfTimeoutLt &&
            mStrobeHalTimeInfo.mfTimeoutLt)
          mStrobeHalTimeInfo.mfIsTimeout = 1;
    }
  }

  if (enable)
    return setFlashOn(mStrobeHalInfo[scenario]);
  else
    return setFlashOff();
}

int StrobeHal::getTorchStatus() {
  logI("getTorchStatus(): torch status(%d).", mTorchStatus);
  return mTorchStatus;
}

int StrobeHal::setTorchOnOff(MBOOL enable) {
  logI("[CAT][FLASH] setTorchOnOff(): type:%d enable:%d",
       mStrobeTypeId, enable);

  /*
   * WARNING, only torch API is different from others.
   * The only control zoon for life cycle is in the APP site.
   * It should call init/uninit before using setTorchMode() API.
   *
   * So this is a workaround that life cycle is followed by torch on/off.
   */
  if (enable == 1) {
    init();
    setInCharge(1);
    setOnOff(enable, STROBE_HAL_SCENARIO_TORCH);
    mTorchStatus = 1;
  } else {
    setOnOff(enable, STROBE_HAL_SCENARIO_TORCH);
    setInCharge(0);
    uninit();
    mTorchStatus = 0;
  }

  return 0;
}

int StrobeHal::setTorchLevel(int level) {
  if (level >= mMaxTorchDuty || level < 1) {
    logE("setTorchLevel() failed, level(%d) is not available, max(%d)",
         level, mMaxTorchDuty);
    return -EINVAL;
  }

  logI("setTorchLevel(): level(%d).", level);

  mpStrobe->setDuty(level);
  if (mStrobeCtNum > 1) {
    mpStrobe2->setDuty(level);
  }
  mTorchLevel = level;
  return 0;
}

int StrobeHal::getTorchLevel() {
  logI("getTorchLevel(): level(%d).", mTorchLevel);
  return mTorchLevel;
}

/***********************************************************
 * Engineer mode related function
 **********************************************************/
int StrobeHal::egGetDutyRange(int* start, int* end) {
  *start = 0;
  *end = 1;
  return 0;
}

int StrobeHal::egGetStepRange(int* start, int* end) {
  *start = 0;
  *end = 0;
  return 0;
}

int StrobeHal::egSetMfDutyStep(int duty, int step) {
  (void)duty;
  (void)step;
  return 0;
}
