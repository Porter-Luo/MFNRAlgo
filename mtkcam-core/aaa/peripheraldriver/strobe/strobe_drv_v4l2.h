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

#ifndef AAA_PERIPHERALDRIVER_STROBE_STROBE_DRV_V4L2_H_
#define AAA_PERIPHERALDRIVER_STROBE_STROBE_DRV_V4L2_H_

/* custom headers */
#include <flash_tuning_custom.h>

#include <strobe_drv.h>

#include <atomic>
#include <mutex>

class StrobeDrvV4l2 : public StrobeDrv {
 private:
  mutable std::mutex mLock;
  volatile std::atomic<int> mUsers;      /** init count */
  volatile std::atomic<int> mSetCharger; /** set charger count */

  int mTypeId;
  int mCtId;
  int mPartId;

  int mIsOn; /** current status: on, off */
  int mIsStrobe;
  int mDuty; /** current duty */

  int64_t mOnTime;      /** time at turning on */
  int64_t mOffTime;     /** time at turning off */
  int64_t mPreOnTime;   /** time at pre-on */
  int64_t mTimeOutTime; /** current timeout */

  /** flash project parameters from custom */
  int mDutyNum; /** duty number not inclued off status */
  int mTabNum;
  int mTabId[10];
  int mTimeOutTab[10];
  float mCoolTMTab[10];
  int mCurrentTab[40];

  int mLastQueryTime;
  int mBattStatus;
  int mIsus;

 protected:
  StrobeDrvV4l2();
  virtual ~StrobeDrvV4l2();

 public:
  /***************************************
   * Available before init()
   **************************************/
  static StrobeDrvV4l2* getInstance(int typeId, int ctId);

  /** part */
  virtual int getPartId(int* partId);

  /** has hw or not */
  virtual int hasFlashHw(int* hasHw);

  /** flash project parameter */
  virtual int setStrobeInfo(int dutyNum,
                            int tabNum,
                            int* tabId,
                            int* timeOutMs,
                            float* coolingTM);

  /** init/uninit */
  virtual int init();
  virtual int uninit();

  /***************************************
   * Available since init()
   **************************************/
  /** duty */
  virtual int setDuty(int duty);
  virtual int getDuty(int* duty);
  virtual int getMaxDuty(int* duty);
  virtual int getCurrentByDuty(int duty, int* current);
  virtual int getCurrentTable(int16_t* ITab);

  /** pre-enable */
  virtual int setPreOn();
  virtual int getPreOnTimeMs(int* ms);
  virtual int getPreOnTimeMsDuty(int duty, int* ms);

  /** battery */
  virtual int getBattVol(int* battVol);
  virtual int isLowPower(int* battStatus);
  virtual int lowPowerDetectStart(int lowPowerDuty);
  virtual int lowPowerDetectEnd();

  /** charger */
  virtual int isChargerReady(int* chargerStatus);
  virtual int setCharger(int ready);

  /** enable/disable */
  virtual int isOn(int* isOn);
  virtual int setOnOff(int isOn);
  virtual int setStrobe(int state);

  /** time */
  virtual int setTimeOutTime(int ms);
  virtual int getTimeOutTime(int duty, int* timeOut);
  virtual int getCoolTM(int duty, float* coolTM);

  /** fault */
  virtual int getHwFault(int* fault);

  /** check type and ct */
  static int verifyTypeCt(int typeId, int ctId) {
    if (typeId < 1 || typeId > FLASH_V4L2_TYPE_MAX)
      return -1;
    if (ctId < 1 || ctId > FLASH_V4L2_CT_MAX)
      return -1;
    return 0;
  }
};

#endif  // AAA_PERIPHERALDRIVER_STROBE_STROBE_DRV_V4L2_H_
