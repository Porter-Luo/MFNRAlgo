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

#ifndef AAA_COMMON_FLASH_MGR_PLATFORM_FLASH_CUSTOM_ADAPTER_H_
#define AAA_COMMON_FLASH_MGR_PLATFORM_FLASH_CUSTOM_ADAPTER_H_

#include <flash_mgr_m.h>
#include <flash_db_general_type.h>

/* flash custom adapter */
class FlashCustomAdapter {
 public:
  explicit FlashCustomAdapter(int sensor);
  ~FlashCustomAdapter();

  /** init/uninit */
  int init(flash_driver_capability* cap,
           int32_t sensorDev, int32_t sensorFacing);
  int uninit();

  static FlashCustomAdapter* getInstance(int sensor);

  /* init para */
  int getDutyNum();
  int getDutyNumLt();

  /* for panel flash*/
  int getDecideMfDutyIdx();

  /* get available duty range*/
  int getMfDutyMax(void);
  int getMfDutyMaxLt();

  int getMfDutyMin(FlashCapInfo* pCapInfo);
  int getMfDutyMax(FlashCapInfo* pCapInfo);
  int getMfDutyMinLt(FlashCapInfo* pCapInfo);
  int getMfDutyMaxLt(FlashCapInfo* pCapInfo);

  int getFlashMaxIDuty(int* duty, int* dutyLt);
  int isValidDuty(int duty, int dutyLt);

  /* misc */
  int isVBatLow(FlashCapInfo* pCapInfo);

  /**
   * @brief Get flash project parameters.
   *
   * Flash project parameters is classified by AE scene and force flash
   *
   * @param[in] aeScene: AE scene (defined in AEPlinetable.h)
   * @param[in] isForceFlash: is force flash or not
   * @return flash project parameter
   */
  FLASH_PROJECT_PARA& getFlashProjectPara(int aeScene, int isForceFlash);

  int getFaceFlashSupport();

  void dumpProjectPara(FLASH_PROJECT_PARA* pp);

  int getTorchDuty(int level, int* duty, int* dutyLt);

  int setEngLevel(FlashAEEngLevel *pEngLevel, FlashAEEngLevel *pEngLevelLt);

 private:
  int mSensorIdx;
  int mSensorDev;
  int mFacingSensor;

  /** duty */
  int mDutyNum;
  int mDutyNumLT;

  int16_t mITab1[FLASH_CUSTOM_MAX_DUTY_NUM_HT];
  int16_t mITab2[FLASH_CUSTOM_MAX_DUTY_NUM_LT];
  CURRENT_MASK_FUNC mCurrentMaskFunc;

  FlashAEEngLevel mEngLevel;
  FlashAEEngLevel mEngLevelLt;

  int mIsDBFlow;
};

#endif  // AAA_COMMON_FLASH_MGR_PLATFORM_FLASH_CUSTOM_ADAPTER_H_
