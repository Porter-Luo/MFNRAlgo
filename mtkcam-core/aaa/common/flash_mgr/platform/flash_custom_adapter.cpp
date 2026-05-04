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

#define LOG_TAG "FlashCustomAdapter"

/* flash headers */
#include <flash_tuning_custom.h>
#include <flash_cct.h>
#include <platform/flash_custom_adapter.h>
#include <flash_duty.h>
#include <flash_utils.h>

#include <stddef.h>
#include <array>
#include <memory>

FlashCustomAdapter::FlashCustomAdapter(int sensorIdx)
    : mSensorIdx(sensorIdx),
      mSensorDev(0),
      mFacingSensor(0),
      mDutyNum(0),
      mDutyNumLT(0),
      mCurrentMaskFunc(NULL),
      mIsDBFlow(1) {
  // setDebug();

  memset(&mEngLevel, 0, sizeof(FlashAEEngLevel));
  memset(&mEngLevelLt, 0, sizeof(FlashAEEngLevel));
}

FlashCustomAdapter::~FlashCustomAdapter() {}

int FlashCustomAdapter::init(flash_driver_capability* cap,
                             int32_t sensorDev,
                             int32_t sensorFacing) {
  mSensorDev = sensorDev;
  mFacingSensor = sensorFacing;

  /* get project parameters */
  FLASH_PROJECT_PARA prjPara;
  prjPara = getFlashProjectPara(LIB3A_AE_SCENE_AUTO, 0);

  mCurrentMaskFunc = prjPara.currentAvailableMaskFunc;
  mDutyNum = prjPara.dutyNum;
  mDutyNumLT = prjPara.dutyNumLT;

  memcpy(mITab1, cap->ITabHt, FLASH_CUSTOM_MAX_DUTY_NUM_HT);
  memcpy(mITab2, cap->ITabLt, FLASH_CUSTOM_MAX_DUTY_NUM_LT);
  return 0;
}

int FlashCustomAdapter::uninit() {
  return 0;
}

#define MY_INST INST_T<FlashCustomAdapter>
static std::array<MY_INST, FLASH_SENSOR_IDX_MAX> gMultiton;

FlashCustomAdapter* FlashCustomAdapter::getInstance(int sensorIdx) {
  if (sensorIdx >= FLASH_SENSOR_IDX_MAX || sensorIdx < 0) {
    // logE("[%s] Unsupport sensor Index: %d -> %d\n", __FUNCTION__,
    //            sensorIdx, FLASH_SENSOR_IDX_MAX - 1);
    sensorIdx = FLASH_SENSOR_IDX_MAX - 1;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<FlashCustomAdapter>(sensorIdx);
  });

  return rSingleton.instance.get();
}

int FlashCustomAdapter::getDutyNum() {
  return mDutyNum;
}

int FlashCustomAdapter::getDutyNumLt() {
  return mDutyNumLT;
}

int FlashCustomAdapter::getMfDutyMax() {
  return mEngLevel.mfDutyMax;
}

int FlashCustomAdapter::getMfDutyMaxLt() {
  return mEngLevelLt.mfDutyMax;
}

int FlashCustomAdapter::getMfDutyMin(FlashCapInfo* pCapInfo) {
  if (pCapInfo->isBatLow == 1)
    return mEngLevel.mfDutyMinL;
  else if (!pCapInfo->isChargerReady)
    return mEngLevel.mfDutyMinL;
  else
    return mEngLevel.mfDutyMin;
}

int FlashCustomAdapter::getMfDutyMax(FlashCapInfo* pCapInfo) {
  if (pCapInfo->isBatLow == 1)
    return mEngLevel.mfDutyMaxL;
  else if (!pCapInfo->isChargerReady)
    return mEngLevel.mfDutyMaxL;
  else
    return mEngLevel.mfDutyMax;
}

int FlashCustomAdapter::getMfDutyMinLt(FlashCapInfo* pCapInfo) {
  if (pCapInfo->isBatLow == 1)
    return mEngLevelLt.mfDutyMinL;
  else if (!pCapInfo->isChargerReady)
    return mEngLevelLt.mfDutyMinL;
  else
    return mEngLevelLt.mfDutyMin;
}

int FlashCustomAdapter::getMfDutyMaxLt(FlashCapInfo* pCapInfo) {
  if (pCapInfo->isBatLow == 1)
    return mEngLevelLt.mfDutyMaxL;
  else if (!pCapInfo->isChargerReady)
    return mEngLevelLt.mfDutyMaxL;
  else
    return mEngLevelLt.mfDutyMax;
}

int FlashCustomAdapter::getFlashMaxIDuty(int* duty, int* dutyLt) {
  int max_duty = 0;
  int max_dutyLt = 0;
  int max_I = 0;

  max_I = mITab1[max_duty] + mITab2[max_dutyLt];

  for (int i = 0; i < mDutyNum; i++) {
    for (int j = 0; j < mDutyNumLT; j++) {
      if (mCurrentMaskFunc(mITab1[i], mITab2[j]) == 1) {
        if (mITab1[i] + mITab2[j] >= max_I) {
          max_I = mITab1[i] + mITab2[j];
          max_duty = i;
          max_dutyLt = j;
        }
      }
    }
  }
  *duty = max_duty;
  *dutyLt = max_dutyLt;

  return 0;
}

int FlashCustomAdapter::isValidDuty(int duty, int dutyLt) {
  int isValidDutyIndex = 0;
  if (!cust_isDualFlashSupport(mFacingSensor)) {
    if (duty == -1)
      isValidDutyIndex = 1;
    else if (mCurrentMaskFunc(mITab1[duty], 0))
      isValidDutyIndex = 1;
  } else if (duty == -1 && dutyLt == -1) {
    isValidDutyIndex = 1;
  } else if (duty == -1 && mCurrentMaskFunc(0, mITab2[dutyLt])) {
    isValidDutyIndex = 1;
  } else if (dutyLt == -1 && mCurrentMaskFunc(mITab1[duty], 0)) {
    isValidDutyIndex = 1;
  } else if (mCurrentMaskFunc(mITab1[duty], mITab2[dutyLt])) {
    isValidDutyIndex = 1;
  }
  return isValidDutyIndex;
}

int FlashCustomAdapter::isVBatLow(FlashCapInfo* pCapInfo) {
#if 0
  if (mIsDBFlow) {
    if (mEngLevel.IChangeByVBatEn == 1 &&
          pCapInfo->vBat < mEngLevel.vBatL)
      return 1;
  }
#endif
  return 0;
}

/***********************************************************
 * Flash attributes from custom
 **********************************************************/
FLASH_PROJECT_PARA& FlashCustomAdapter::getFlashProjectPara(int aeScene,
                                                            int isForceFlash) {
  FLASH_PROJECT_PARA& prjPara = cust_getFlashProjectPara_V3(
      mFacingSensor);
  // logD("getFlashProjectPara(): sensorDev(%d), aeMode(%d).", mSensorDev,
  //      aeScene);
  return prjPara;
}

int FlashCustomAdapter::getFaceFlashSupport() {
  return cust_isFaceFlashSupport(mFacingSensor);
}

int FlashCustomAdapter::getTorchDuty(int level, int* duty, int* dutyLt) {
  (void)level;
  (void)*duty;
  (void)*dutyLt;
  return 0;
}

int FlashCustomAdapter::setEngLevel(FlashAEEngLevel *pEngLevel,
                                   FlashAEEngLevel *pEngLevelLt) {
    memcpy(&mEngLevel, pEngLevel, sizeof(FlashAEEngLevel));
    memcpy(&mEngLevelLt, pEngLevelLt, sizeof(FlashAEEngLevel));
    return 0;
}
