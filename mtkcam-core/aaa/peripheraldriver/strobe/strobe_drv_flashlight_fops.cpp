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

#define LOG_TAG "StrobeDrvFlashlightFops"

/***********************************************************
 * Headers
 **********************************************************/
/* strobe headers */
#include <strobe_drv_flashlight_fops.h>
#include <strobe_utils.h>

/* kernel headers */
#include <flashlight.h>

#include <fcntl.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>

/***********************************************************
 * Macros
 **********************************************************/
/* strobe device file */
#define STROBE_DEV_NAME "/dev/flashlight"

/***********************************************************
 * Member Functions
 **********************************************************/
StrobeDrvFlashlightFops::StrobeDrvFlashlightFops()
    : mStrobeHandle(-1), mUsers(0) {}

StrobeDrvFlashlightFops* StrobeDrvFlashlightFops::getInstance() {
  static StrobeDrvFlashlightFops singleton;
  return &singleton;
}

int StrobeDrvFlashlightFops::openkd() {
  std::lock_guard<std::mutex> lock(mLock);

  if (!std::atomic_load(&mUsers)) {
    /* open procedure */
    setDebug();

    mStrobeHandle = open(STROBE_DEV_NAME, O_RDWR);

    if (mStrobeHandle < 0) {
      logE("openkd(): failed to open device file(%s) error(%s).",
           STROBE_DEV_NAME, strerror(errno));
      return -1;
    }
  }
  std::atomic_fetch_add((&mUsers), 1);

  logI("openkd(): mUsers(%d).", std::atomic_load(&mUsers));

  return 0;
}

int StrobeDrvFlashlightFops::closekd() {
  std::lock_guard<std::mutex> lock(mLock);

  if (std::atomic_load(&mUsers) <= 0) {
    logI("closekd(): error mUsers(%d).", std::atomic_load(&mUsers));
    return -1;
  }

  if (std::atomic_load(&mUsers) == 1) {
    /* close procedure */
    if (mStrobeHandle > 0)
      close(mStrobeHandle);
    mStrobeHandle = -1;
  }
  std::atomic_fetch_sub((&mUsers), 1);

  logI("closekd(): mUsers(%d).", std::atomic_load(&mUsers));

  return 0;
}

int StrobeDrvFlashlightFops::sendCommand(int cmd,
                                         int typeId,
                                         int ctId,
                                         int arg) {
  std::lock_guard<std::mutex> lock(mLock);

  if (mStrobeHandle < 0) {
    logD("sendCommandRet(): failed with no strobe handler.");
    return -1;
  }

  /* setup arguments */
  struct flashlight_user_arg strobeArg;
  strobeArg.type_id = typeId;
  strobeArg.ct_id = ctId;
  strobeArg.arg = arg;

  /* send ioctl */
  int ret = ioctl(mStrobeHandle, cmd, &strobeArg);
  if (ret == -1)
    logI("ioctl failed: type/ct (%d,%d) %s", typeId, ctId, strerror(errno));

  logD("Send command: type/ct(%d,%d), cmd(%d).", typeId, ctId, cmd);

  return ret;
}

int StrobeDrvFlashlightFops::sendCommandRet(int cmd,
                                            int typeId,
                                            int ctId,
                                            int* arg) {
  std::lock_guard<std::mutex> lock(mLock);

  if (mStrobeHandle < 0) {
    logD("sendCommandRet(): failed with no strobe handler.");
    return -1;
  }

  /* setup arguments */
  struct flashlight_user_arg strobeArg;
  strobeArg.type_id = typeId;
  strobeArg.ct_id = ctId;
  strobeArg.arg = *arg;

  /* send ioctl */
  int ret = ioctl(mStrobeHandle, cmd, &strobeArg);
  if (!ret)
    *arg = strobeArg.arg;
  else
    logI("ioctl failed: type/ct (%d,%d) %s", typeId, ctId, strerror(errno));

  logD("sendCommandRet(): type/ct(%d,%d), cmd/arg(%d,%d).", typeId, ctId, cmd,
       *arg);

  return ret;
}
