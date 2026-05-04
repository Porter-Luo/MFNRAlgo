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

#define LOG_TAG "StrobeDrvV4l2Fops"

/***********************************************************
 * Headers
 **********************************************************/
/* strobe headers */
#include <strobe_drv_v4l2_fops.h>
#include <strobe_utils.h>

/* custom headers */
#include <flash_tuning_custom.h>

#include <unistd.h>
#include <sys/ioctl.h>
#include <fcntl.h>
/***********************************************************
 * Macros
 **********************************************************/
/* strobe device file */
#define MEDIA_DEVPATH_MAXSIZE 32
#define MEDIA_DEVPATH_MAXCNT 32
#define SUB_DEVPATH_MAXCNT 32
#define MEDIA_DRVNAME "mtk-camera-flash"
#define SUBDEV_FILE_LENGTH 32

/***********************************************************
 * Member Functions
 **********************************************************/
StrobeDrvV4l2Fops::StrobeDrvV4l2Fops()
    : mStrobeHandle(-1), mUsers(0), mTypeId(0), mCtId(0), mPartId(0) {}

StrobeDrvV4l2Fops* StrobeDrvV4l2Fops::getInstance(int typeId, int ctId) {
  static StrobeDrvV4l2Fops singleton[FLASH_V4L2_TYPE_MAX][FLASH_V4L2_CT_MAX];
  /* get instance */
  logD("getInstance(): type(%d), ct(%d).", typeId, ctId);
  singleton[typeId - 1][ctId - 1].mTypeId = typeId;
  singleton[typeId - 1][ctId - 1].mCtId = ctId;

  return &singleton[typeId - 1][ctId - 1];
}

int StrobeDrvV4l2Fops::openkd() {
  std::lock_guard<std::mutex> lock(mLock);

  if (!std::atomic_load(&mUsers)) {
    char driverName[FLASHLIGHT_NAME_SIZE];
    int ret;

    /* open procedure */
    setDebug();

    for (int i = 1; i < FLASH_V4L2_PART_MAX + 1; i++) {
      memset(driverName, 0, FLASHLIGHT_NAME_SIZE);

      logD("driverName:%s", driverName);
      ret = cust_getDriverName(mTypeId, mCtId, i, driverName);
      if (ret != 0) {
        logE("getDriverName (%d,%d,%d) failed!", mTypeId, mCtId, mPartId);
      } else {
        logD("driverName:%s", driverName);
        if (mStrobeHandle >= 0) {
          close(mStrobeHandle);
          mStrobeHandle = -1;
        }

        mStrobeHandle = getSubDevice(driverName);
        if (mStrobeHandle >= 0) {
          mPartId = i;
          break;
        }
      }
    }
    if (mStrobeHandle < 0) {
      logE("getStrobeHandle (%d,%d) failed!", mTypeId, mCtId);
      return -1;
    }
    logI("mTypeId:%d mCtId:%d, mPartId:%d, mStrobeHandle:%d", mTypeId, mCtId,
         mPartId, mStrobeHandle);
  }
  std::atomic_fetch_add((&mUsers), 1);

  logI("openkd(): mUsers(%d).", std::atomic_load(&mUsers));

  return 0;
}

int StrobeDrvV4l2Fops::closekd() {
  std::lock_guard<std::mutex> lock(mLock);

  if (std::atomic_load(&mUsers) <= 0) {
    logI("closekd(): error mUsers(%d).", std::atomic_load(&mUsers));
    return -1;
  }

  if (std::atomic_load(&mUsers) == 1) {
    /* close procedure */
    if (mStrobeHandle >= 0)
      close(mStrobeHandle);
    mStrobeHandle = -1;
  }
  std::atomic_fetch_sub((&mUsers), 1);

  logI("closekd(): mUsers(%d).", std::atomic_load(&mUsers));

  return 0;
}

int StrobeDrvV4l2Fops::sendCommand(int cmd, struct v4l2_control* arg) {
  std::lock_guard<std::mutex> lock(mLock);
  int ret;

  if (mStrobeHandle < 0) {
    logD("sendCommandRet(): failed with no strobe handler.");
    return -1;
  }

  ret = ioctl(mStrobeHandle, cmd, arg);
  if (ret != 0)
    logI("cmd:%x ioctl ret=%d %s\n", cmd, ret, strerror(errno));

  return 0;
}

int StrobeDrvV4l2Fops::sendCommandRet(int cmd, struct v4l2_queryctrl* arg) {
  std::lock_guard<std::mutex> lock(mLock);
  int ret;

  if (mStrobeHandle < 0) {
    logD("sendCommandRet(): failed with no strobe handler.");
    return -1;
  }

  ret = ioctl(mStrobeHandle, cmd, arg);
  if (ret != 0)
    logI("cmd:%x ioctl ret=%d %s\n", cmd, ret, strerror(errno));
#if 0
    /* setup arguments */
    struct flashlight_user_arg strobeArg;
    strobeArg.type_id = typeId;
    strobeArg.ct_id = ctId;
    strobeArg.arg = *arg;

    /* send ioctl */
    int ret = ioctl(mStrobeHandle, cmd, &strobeArg);
    if (!ret)
        *arg = strobeArg.arg;

    logD("sendCommandRet(): type/ct(%d,%d), cmd/arg(%d,%d).",
            typeId, ctId, cmd, *arg);

    return ret;
#endif
  return 0;
}

int StrobeDrvV4l2Fops::getV4l2MediaDevice(char* mdev_model_name) {
  int i = 0, mdev_fd = -1;

  if (!mdev_model_name)
    return -1;

  for (i = 0; i < MEDIA_DEVPATH_MAXCNT; i++) {
    struct media_device_info mdev_info;
    char mdev_name[MEDIA_DEVPATH_MAXSIZE];
    int ret = 0;

    memset(&mdev_info, 0, sizeof(struct media_device_info));

    ret = snprintf(mdev_name, sizeof(mdev_name), "/dev/media%d", i);

    if (ret < 0) {
      logD("snprintf failed error(%s).", strerror(errno));
      continue;
    }

    mdev_fd = open(mdev_name, O_RDWR | O_NONBLOCK);

    if (mdev_fd < 0) {
      logD("Cannot open '%s': %d, %s", mdev_name, errno,
                  strerror(errno));
      continue;
    }

    ret = ioctl(mdev_fd, MEDIA_IOC_DEVICE_INFO, &mdev_info);

    if (ret < 0) {
      logD("Failed to get device info for %s", mdev_name);
      close(mdev_fd);
      mdev_fd = -1;
      continue;
    }

    logD("get mdev_info.model    : %s\n", mdev_info.model);
    if (strncmp(mdev_model_name, mdev_info.model, strlen(mdev_model_name)) ==
        0) {
      logD("Found media device (%s)", mdev_model_name);
      break;
    }

    close(mdev_fd);
    mdev_fd = -1;
  }

  return mdev_fd;
}

int StrobeDrvV4l2Fops::getSubDevice(char* driver_name) {
  int i = 0, mdev_fd = -1, sdev_fd = -1, ret = 0;
  char mdev_name[MEDIA_DEVPATH_MAXSIZE];

  ret = snprintf(mdev_name, sizeof(mdev_name), MEDIA_DRVNAME);

  if (ret < 0)
    return -1;

  mdev_fd = getV4l2MediaDevice(mdev_name);

  if (mdev_fd < 0)
    return -1;

  for (i = 0; i < SUB_DEVPATH_MAXCNT; i++) {
    struct media_entity_desc entity;
    char sdev_name[MEDIA_DEVPATH_MAXSIZE] = {0};
    memset(&entity, 0, sizeof(struct media_entity_desc));

    entity.id = i | MEDIA_ENT_ID_FLAG_NEXT;
    ret = ioctl(mdev_fd, MEDIA_IOC_ENUM_ENTITIES, &entity);

    if (ret < 0) {
      logD("Done enumerating media entities, %s\n", strerror(errno));
      break;
    }

    logD("entity name %s, type 0x%x, group id %d, major %d minor %d\n",
                entity.name, entity.type, entity.group_id, entity.dev.major,
                entity.dev.minor);

    if (entity.type == MEDIA_ENT_T_V4L2_SUBDEV_FLASH) {
      logD("driver name:%s entity name:%s", driver_name, entity.name);
      if (strncmp(driver_name, entity.name, strlen(driver_name)) == 0) {
        if (getSubDevName(entity.dev.major, entity.dev.minor, sdev_name) == 0) {
          sdev_fd = open(sdev_name, O_RDWR);
          logD("Open subdev : %d (%s)\n", sdev_fd, sdev_name);
          break;
        }
      }
    }
  }

  if (mdev_fd >= 0) {
    close(mdev_fd);
    mdev_fd = -1;
  }

  return sdev_fd;
}

int StrobeDrvV4l2Fops::getSubDevName(int major, int minor, char* subDevName) {
  char sysname[SUBDEV_FILE_LENGTH];
  char target[256];
  char *p;
  int ret;

  ret = snprintf(sysname, SUBDEV_FILE_LENGTH,
                 "/sys/dev/char/%u:%u", major, minor);
  if (ret < 0) {
    logE("snprintf failed error(%s).",
            strerror(errno));
  }

  ret = readlink(sysname, target, sizeof(target) - 1);
  if (ret < 0) {
    logE("readlink failed error(%s).",
            strerror(errno));
    return -1;
  }

  target[ret] = '\0';
  p = strrchr(target, '/');
  ret = snprintf(subDevName, SUBDEV_FILE_LENGTH, "/dev/%s", p + 1);
  if (ret < 0) {
    logE("snprintf failed error(%s).",
            strerror(errno));
  }

  logI("[%s] readlink:%s\n", __FUNCTION__, subDevName);

  return 0;
}

int StrobeDrvV4l2Fops::getPartId() {
  return mPartId;
}
