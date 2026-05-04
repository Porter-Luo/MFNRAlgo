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

#define LOG_TAG "StrobeDrvV4l2"

/***********************************************************
 * Headers
 **********************************************************/
/* custom headers */
#include <flash_tuning_custom.h>

/* camera headers */
#include <mtkcam-interfaces/def/BuiltinTypes.h>

/* strobe headers */
#include <strobe_drv_flashlight_fops.h>
#include <strobe_drv_v4l2.h>
#include <strobe_drv_v4l2_fops.h>
#include <strobe_utils.h>

/* kernel headers */
#include <flashlight.h>

#include <algorithm>

/***********************************************************
 * Macros
 **********************************************************/
#define BATTERY_STATUS_SYSFS_PATH "/sys/class/power_supply/battery/voltage_now"

#define MAX_NEED_PRE_ON_TIME 100

/***********************************************************
 * Member Functions
 **********************************************************/
StrobeDrvV4l2::StrobeDrvV4l2()
    : mUsers(0),
      mSetCharger(0),
      mTypeId(0),
      mCtId(0),
      mPartId(0),
      mIsOn(0),
      mIsStrobe(0),
      mDuty(-1),
      mOnTime(-1),
      mOffTime(-1),
      mPreOnTime(-1),
      mTimeOutTime(0),
      mDutyNum(0),
      mTabNum(0),
      mLastQueryTime(-1),
      mBattStatus(-1),
      mIsus(0) {
  logD("StrobeDrvV4l2().");

  memset(mTabId, 0, sizeof(mTabId));
  memset(mTimeOutTab, 0, sizeof(mTimeOutTab));
  memset(mCoolTMTab, 0, sizeof(mCoolTMTab));
  memset(mCurrentTab, 0, sizeof(mCurrentTab));
}

StrobeDrvV4l2::~StrobeDrvV4l2() {
  logD("~StrobeDrvV4l2().");
}

StrobeDrvV4l2* StrobeDrvV4l2::getInstance(int typeId, int ctId) {
  static StrobeDrvV4l2 singleton[FLASH_V4L2_TYPE_MAX][FLASH_V4L2_CT_MAX];

  /* verify type and ct */
  if (verifyTypeCt(typeId, ctId)) {
    logE("getInstance(): invalid type(%d), ct(%d).", typeId, ctId);
    return NULL;
  }

  /* get instance */
  logD("getInstance(): type(%d), ct(%d).", typeId, ctId);
  singleton[typeId - 1][ctId - 1].mTypeId = typeId;
  singleton[typeId - 1][ctId - 1].mCtId = ctId;

  StrobeDrvV4l2Fops* pStrobeDrvV4l2Fops =
      StrobeDrvV4l2Fops::getInstance(typeId, ctId);
  if (pStrobeDrvV4l2Fops->openkd()) {
    logI("getInstance(): failed to get.");
    return NULL;
  }
  pStrobeDrvV4l2Fops->closekd();
  return &singleton[typeId - 1][ctId - 1];
}

int StrobeDrvV4l2::getPartId(int* partId) {
  StrobeDrvV4l2Fops* pStrobeDrvV4l2Fops =
      StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId);
  if (pStrobeDrvV4l2Fops->openkd()) {
    logI("getPartId(): failed to open.");
    return -1;
  }

  *partId = StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId)->getPartId();
  mPartId = *partId;

  pStrobeDrvV4l2Fops->closekd();
  logI("getPartId(): partId(%d).", *partId);

  return 0;
}

int StrobeDrvV4l2::hasFlashHw(int* hasHw) {
  StrobeDrvFlashlightFops* pStrobeDrvFlashlightFops =
      StrobeDrvFlashlightFops::getInstance();
  if (pStrobeDrvFlashlightFops->openkd()) {
    logI("hasFlashHw(): failed to open.");
    return -1;
  }
  if (pStrobeDrvFlashlightFops->sendCommandRet(FLASH_IOC_IS_HARDWARE_READY,
                                               mTypeId, mCtId, hasHw)) {
    logI("hasFlashHw(): failed to ioctl.");
    pStrobeDrvFlashlightFops->closekd();
    return -1;
  }
  pStrobeDrvFlashlightFops->closekd();

  logI("hasFlashHw(): hasHw(%d).", *hasHw);

  return 0;
}

int StrobeDrvV4l2::setStrobeInfo(int dutyNum,
                                 int tabNum,
                                 int* tabId,
                                 int* timeOutMs,
                                 float* coolingTM) {
  int i;

  logI("setStrobeInfo(): table number(%d), duty number(%d).", tabNum, dutyNum);

  mDutyNum = dutyNum;
  mTabNum = tabNum;

  for (i = 0; i < tabNum; i++) {
    logI(
        "setStrobeInfo(): table id(%d), timeout (%d ms), cooling time "
        "multiple(%.2f).",
        tabId[i], timeOutMs[i], coolingTM[i]);
    mTabId[i] = tabId[i];
    mTimeOutTab[i] = timeOutMs[i];
    mCoolTMTab[i] = coolingTM[i];
  }

  return 0;
}

int StrobeDrvV4l2::init() {
  std::lock_guard<std::mutex> lock(mLock);

  if (!std::atomic_load(&mUsers)) {
    int ret;
    int maxDuty = 0;
    struct v4l2_queryctrl queryctrl = {};

    /* init procedure */
    setDebug();
    StrobeDrvFlashlightFops* pStrobeDrvFlashlightFops =
        StrobeDrvFlashlightFops::getInstance();
    StrobeDrvV4l2Fops* pStrobeDrvV4l2Fops =
        StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId);
    if (pStrobeDrvFlashlightFops->openkd()) {
      logI("init(): failed to open.");
      return -1;
    }
    if (pStrobeDrvV4l2Fops->openkd()) {
      logI("init(): failed to open.");
      return -1;
    }
#if 0
        if (pStrobeDrvV4l2Fops->sendCommand(FLASHLIGHTIOC_X_SET_DRIVER, mTypeId,
            mCtId, 1)) {
            logI("init(): failed to set driver.");
            pStrobeDrvV4l2Fops->closekd();
            return -1;
        }
#endif

    mPartId = StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId)->getPartId();

    getMaxDuty(&maxDuty);
    logI("maxDuty:%d", maxDuty);

    for (int i = 0; i < maxDuty; i++) {
      getCurrentByDuty(i, &mCurrentTab[i]);
      logD("i:%d current:%d", i, mCurrentTab[i]);
    }

    queryctrl.id = V4L2_CID_FLASH_TIMEOUT;

    ret = pStrobeDrvV4l2Fops->sendCommandRet(VIDIOC_QUERYCTRL, &queryctrl);
    if (ret != 0)
      logI("ioctl query flash timeout ret=%d\n", ret);

    logI("default:%d, min:%d, max:%d step:%d\n",
      queryctrl.default_value, queryctrl.minimum,
      queryctrl.maximum, queryctrl.step);

    /* If the minimum time is greater than 2000,
       the time unit used will be microseconds. */
    if (queryctrl.minimum > 2000) {
      mIsus = 1;
    }

    /* clear member variables */
    mSetCharger = 0;

    mIsOn = 0;
    mDuty = -1;

    mOnTime = -1;
    mOffTime = -1;
    mPreOnTime = -1;
    mTimeOutTime = 0;
    logI("init(): Done");
  }
  std::atomic_fetch_add((&mUsers), 1);

  logI("init(): mUsers(%d).", std::atomic_load(&mUsers));

  return 0;
}

int StrobeDrvV4l2::uninit() {
  std::lock_guard<std::mutex> lock(mLock);

  if (std::atomic_load(&mUsers) <= 0) {
    logI("uninit(): error mUsers(%d).", std::atomic_load(&mUsers));
    return -1;
  }

  if (std::atomic_load(&mUsers) == 1) {
    /* uninit procedure */
    StrobeDrvFlashlightFops* pStrobeDrvFlashlightFops =
        StrobeDrvFlashlightFops::getInstance();
    StrobeDrvV4l2Fops* pStrobeDrvV4l2Fops =
        StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId);
    // pStrobeDrvV4l2Fops->sendCommand(FLASHLIGHTIOC_X_SET_DRIVER, mTypeId,
    // mCtId, 0);
    setOnOff(0);
    pStrobeDrvV4l2Fops->closekd();
    pStrobeDrvFlashlightFops->closekd();
  }
  std::atomic_fetch_sub((&mUsers), 1);

  logI("uninit(): mUsers(%d).", std::atomic_load(&mUsers));

  return 0;
}

int StrobeDrvV4l2::setDuty(int duty) {
  StrobeDrvV4l2Fops* pStrobeDrvV4l2Fops =
      StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId);
  struct v4l2_control control;
  int maxTorchDuty = cust_getMaxTorchDuty(mTypeId, mCtId, mPartId);

  logI("setDuty(): duty(%d).", duty);
  mDuty = duty;

  if (duty < maxTorchDuty) {
    control.id = V4L2_CID_FLASH_TORCH_INTENSITY;
    control.value = cust_duty2Current(mTypeId, mCtId, mPartId, duty) * 1000;
    pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);
  }

  control.id = V4L2_CID_FLASH_INTENSITY;
  control.value = cust_duty2Current(mTypeId, mCtId, mPartId, duty) * 1000;
  pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);
  pStrobeDrvV4l2Fops->sendCommand(VIDIOC_G_CTRL, &control);
  logI("setDuty(): (%d:%d:%d)current(%d).", mTypeId, mCtId, mPartId,
       control.value);
  return 0;
}

int StrobeDrvV4l2::getDuty(int* duty) {
  logD("getDuty(): duty(%d).", mDuty);
  *duty = mDuty;
  return 0;
}

int StrobeDrvV4l2::getMaxDuty(int* duty) {
  int maxDuty = -1;

  logD("getMaxDuty(): +");
  maxDuty = cust_getMaxDuty(mTypeId, mCtId, mPartId);
  if (maxDuty == 0) {
    logE("getMaxDuty(): failed.");
  }
  *duty = maxDuty;
  logD("getMaxDuty(): duty(%d).", *duty);

  return 0;
}

int StrobeDrvV4l2::getCurrentByDuty(int duty, int* current) {
  int ret = 0;

  logD("getCurrentByDuty(): +");
  *current = cust_duty2Current(mTypeId, mCtId, mPartId, duty);
  logD("getCurrentByDuty(): current(%d).", *current);

  return ret;
}

int StrobeDrvV4l2::getCurrentTable(int16_t* ITab) {
  int maxDuty = 0;

  logD("getCurrentTable(): +");
  getMaxDuty(&maxDuty);
  for (int i = 0; i < maxDuty; i++)
    ITab[i] = mCurrentTab[i];
  return 0;
}

/* for boosting voltage and current */
int StrobeDrvV4l2::setPreOn() {
  logD("setPreOn().");
  mPreOnTime = getMs();
  return 0;
}

int StrobeDrvV4l2::getPreOnTimeMs(int* ms) {
  int ret = 0;

  logD("getPreOnTimeMs(): +");
  logD("getPreOnTimeMs(): ms(%d).", *ms);

  return ret;
}

int StrobeDrvV4l2::getPreOnTimeMsDuty(int duty, int* ms) {
  int ret = 0;

  logD("getPreOnTimeMsDuty(): +.");
  logD("getPreOnTimeMsDuty(): duty(%d), ms(%d).", duty, *ms);

  return ret;
}

int StrobeDrvV4l2::getBattVol(int* battVol) {
  int ret;
  int value;
  FILE* fp;

  /* defined in [KERNEL]/drivers/power/power_supply_sysfs.c */
  fp = fopen(BATTERY_STATUS_SYSFS_PATH, "rb");
  if (!fp) {
    logE("getBattVol(): failed to open(%s).", BATTERY_STATUS_SYSFS_PATH);
    return -1;
  }

  ret = fscanf(fp, "%d", &value);
  if (ret != 1) {
    logE("getBattVol(): failed to read battery voltage.");
    ret = fclose(fp);
    if (ret != 0) {
      logE("getBattVol(): fclose failed.");
    }
    return -1;
  }

  *battVol = value / 1000;
  ret = fclose(fp);
  if (ret != 0) {
    logE("getBattVol(): fclose failed.");
  }

  logI("getBattVol(): battVol(%d).", *battVol);

  return 0;
}

int StrobeDrvV4l2::isLowPower(int* battStatus) {
  int ret = 0;
  int currMs = getMs();

  logD("isLowPower(): +.");
  /* 10s update */
  if (mLastQueryTime == -1 || (currMs - mLastQueryTime > 10000)) {
    StrobeDrvFlashlightFops* pStrobeDrvFlashlightFops =
        StrobeDrvFlashlightFops::getInstance();
    ret = pStrobeDrvFlashlightFops->sendCommandRet(FLASH_IOC_IS_LOW_POWER,
                                                   mTypeId, mCtId, battStatus);
    logD("isLowPower(): battStatus(%d).", *battStatus);
    if (ret == 0) {
      mLastQueryTime = currMs;
      mBattStatus = *battStatus;
    }
  } else {
    *battStatus = mBattStatus;
  }

  return ret;
}

int StrobeDrvV4l2::lowPowerDetectStart(int lowPowerDuty) {
  logI("lowPowerDetectStart(): duty(%d).", lowPowerDuty);
  // StrobeDrvV4l2Fops *pStrobeDrvV4l2Fops = StrobeDrvV4l2Fops::getInstance();
  // return pStrobeDrvV4l2Fops->sendCommand(
  //        FLASH_IOC_LOW_POWER_DETECT_START, mTypeId, mCtId, lowPowerDuty);
  return 0;
}

int StrobeDrvV4l2::lowPowerDetectEnd() {
  logI("lowPowerDetectEnd().");
  // StrobeDrvV4l2Fops *pStrobeDrvV4l2Fops = StrobeDrvV4l2Fops::getInstance();
  // return pStrobeDrvV4l2Fops->sendCommand(
  //        FLASH_IOC_LOW_POWER_DETECT_END, mTypeId, mCtId, 0);
  return 0;
}

int StrobeDrvV4l2::isChargerReady(int* chargerStatus) {
  *chargerStatus = 1;
  logD("isChargerReady(): charger status(%d).", *chargerStatus);

  return 0;
}

int StrobeDrvV4l2::setCharger(int ready) {
  std::lock_guard<std::mutex> lock(mLock);

  logI("setCharger(): ready(%d).", ready);

  int scenario;
  if (ready) {
    scenario = FLASHLIGHT_SCENARIO_CAMERA;
    std::atomic_fetch_add((&mSetCharger), 1);
  } else {
    scenario = FLASHLIGHT_SCENARIO_FLASHLIGHT;
    std::atomic_fetch_sub((&mSetCharger), 1);
  }

  int ret = 0;
  if ((ready && mSetCharger == 1) || (!ready && mSetCharger == 0)) {
    StrobeDrvFlashlightFops* pStrobeDrvFlashlightFops =
        StrobeDrvFlashlightFops::getInstance();
    ret = pStrobeDrvFlashlightFops->sendCommand(FLASH_IOC_SET_SCENARIO, mTypeId,
                                                mCtId, scenario);
    logI("setCharger(): time(%lld).", getMs());
  }

  return ret;
}

int StrobeDrvV4l2::isOn(int* isOn) {
  *isOn = mIsOn;
  return 0;
}

int StrobeDrvV4l2::setOnOff(int enable) {
  int ret = 0;

  /* verify arguments */
  if (verifyTypeCt(mTypeId, mCtId)) {
    logE("setOnOff(): error type/ct(%d,%d).", mTypeId, mCtId);
    return -1;
  }
  if (enable != MTRUE && enable != MFALSE && enable != 2) {
    logE("setOnOff(): error enable(%d).", enable);
    return -1;
  }
  logI("setOnOff(): enable(%d) duty(%d).", enable, mDuty);

  /* get strobe fops handler */
  StrobeDrvV4l2Fops* pStrobeDrvV4l2Fops =
      StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId);

  if (enable == MTRUE) {
    /* record time at turning on */
    if (mIsOn == MFALSE)
      mOnTime = getMs();

    /* get pre-on time from driver */
    int needPreOnTime = 0;
    getPreOnTimeMsDuty(mDuty, &needPreOnTime);
    needPreOnTime = std::min(needPreOnTime, MAX_NEED_PRE_ON_TIME);

    /* sleep for pre-on */
    if (needPreOnTime > 0) {
      if (mPreOnTime == -1) {
        setPreOn();
        logI("setOnOff(): needs pre-on time(%d ms).", needPreOnTime);
        sleepMs(needPreOnTime);
      } else {
        int64_t curTime = getMs();
        int sleepTimeMs = needPreOnTime - (curTime - mPreOnTime);
        sleepTimeMs = std::min(sleepTimeMs, needPreOnTime);
        if (sleepTimeMs > 0) {
          logI("setOnOff(): still needs pre-on time(%d ms).", sleepTimeMs);
          sleepMs(sleepTimeMs);
        }
      }
    }

    /* enable strobe */
    struct v4l2_control control;

    // if ( mDuty <= cust_getMaxTorchDuty(mTypeId, mCtId, mPartId)) {
    if (mIsStrobe) {
      control.id = V4L2_CID_FLASH_LED_MODE;
      control.value = V4L2_FLASH_LED_MODE_FLASH;
      ret = pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);

      control.id = V4L2_CID_FLASH_STROBE;
      ret = pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);
    } else {
      control.id = V4L2_CID_FLASH_LED_MODE;
      control.value = V4L2_FLASH_LED_MODE_TORCH;
      ret = pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);
    }
    logI("setOnOff(): on time(%lld).", mOnTime);

  } else if (enable == MFALSE) {
    if (mIsOn == MTRUE) {
      mOffTime = getMs();
      if (mTimeOutTime && (mOffTime - mOnTime > mTimeOutTime))
        logI("setOnOff(): timeout.");
    }

    /* clear set pre-on time */
    mPreOnTime = -1;

    /* disable strobe */
    struct v4l2_control control;

    // if ( mDuty <= cust_getMaxTorchDuty(mTypeId, mCtId, mPartId)) {
    if (mIsStrobe) {
      control.id = V4L2_CID_FLASH_STROBE_STOP;
      ret = pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);

      control.id = V4L2_CID_FLASH_LED_MODE;
      control.value = V4L2_FLASH_LED_MODE_NONE;
      ret = pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);

      control.id = V4L2_CID_FLASH_STROBE_SOURCE;
      control.value = V4L2_FLASH_STROBE_SOURCE_SOFTWARE;
      ret = pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);
    } else {
      control.id = V4L2_CID_FLASH_LED_MODE;
      control.value = V4L2_FLASH_LED_MODE_NONE;
      ret = pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);
    }
    logI("setOnOff(): off time(%lld).", mOffTime);
  } else if (enable == 2) {
    struct v4l2_control control;
    control.id = V4L2_CID_FLASH_STROBE_SOURCE;
    control.value = V4L2_FLASH_STROBE_SOURCE_EXTERNAL;
    ret = pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);

    logI("setOnOff(): hw trigger on.");
  }

  if (!ret)
    mIsOn = enable;
  else
    logE("setOnOff(): failed to ioctl.");

  return ret;
}

int StrobeDrvV4l2::setStrobe(int state) {
  mIsStrobe = state;
  return 0;
}

int StrobeDrvV4l2::setTimeOutTime(int ms) {
  struct v4l2_control control;

  /* get strobe fops handler */
  StrobeDrvV4l2Fops* pStrobeDrvV4l2Fops =
      StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId);

  logI("setTimeOutTime(): (%d ms).", ms);

  if (ms == 0)
    return 0;

  control.id = V4L2_CID_FLASH_TIMEOUT;
  if (mIsus)
    control.value = ms * 1000;
  else
    control.value = ms;
  pStrobeDrvV4l2Fops->sendCommand(VIDIOC_S_CTRL, &control);
  logI("setTimeOut:Time(): ret:%d", control.value);
  mTimeOutTime = ms;
  return 0;
}

int StrobeDrvV4l2::getTimeOutTime(int duty, int* timeOut) {
  if (duty < 0)
    *timeOut = 0;
  else
    *timeOut = interpTable(mTabNum, mTabId, mTimeOutTab, duty);

  logI("getTimeOutTime(): timeout(%d).", *timeOut);

  return 0;
}

int StrobeDrvV4l2::getCoolTM(int duty, float* coolTM) {
  if (duty < 0)
    *coolTM = 0;
  else
    *coolTM = interpTable(mTabNum, mTabId, mCoolTMTab, duty);

  logI("getCoolTM(): cooling time multiple(%f).", *coolTM);

  return 0;
}

int StrobeDrvV4l2::getHwFault(int* fault) {
  StrobeDrvV4l2Fops* pStrobeDrvV4l2Fops =
      StrobeDrvV4l2Fops::getInstance(mTypeId, mCtId);
  struct v4l2_control control;

  control.id = V4L2_CID_FLASH_FAULT;
  control.value = *fault;
  pStrobeDrvV4l2Fops->sendCommand(VIDIOC_G_CTRL, &control);

  logI("getHwFault(): (%d:%d:%d) fault(%d).", mTypeId, mCtId, mPartId,
       control.value);
  return 0;
}
