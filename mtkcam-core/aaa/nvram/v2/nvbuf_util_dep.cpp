/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "nvbuf_util_dep"

#include <nvram/v2/nvbuf_util_dep.h>
#include <aaa_types.h>
#include <flash_param.h>
#include <flash_tuning_custom.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "./../../include/nvbuf_util.h"
#include "./../../include/nvram_drv.h"
#include "./nvram_drv_imp.h"

#ifdef NVRAM_SUPPORT
#include <camera_custom_msdk.h>
#endif

#include <aaa_hal_private.h>
#include <private/aaa_utils.h>

#include <array>
#include <memory>
#include <mutex>
#include <map>

#define logW(fmt, arg...)                                \
  CAM_ULOGW(NSCam::Utils::ULog::MOD_TUNING_UTIL_REQUEST, \
            "[%s:%d] " fmt, __FUNCTION__, __LINE__, ##arg)
#define logI(fmt, arg...)                                \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_TUNING_UTIL_REQUEST, \
            "[%s:%d] " fmt, __FUNCTION__, __LINE__, ##arg)
#define logE(fmt, arg...)                                \
  CAM_ULOGE(NSCam::Utils::ULog::MOD_TUNING_UTIL_REQUEST, \
            "[%s:%d] MError: " fmt, __FUNCTION__, __LINE__, ##arg)

extern std::map<int, NVRAM_SENSOR_IDX_INFO> gSensorMap;

int g_nvramArrInd[e_NvramTypeNum] = {
    static_cast<int>(CAMERA_NVRAM_DATA_ISP),
    static_cast<int>(CAMERA_NVRAM_DATA_GEOMETRY),
    static_cast<int>(CAMERA_NVRAM_DATA_FOV),
    static_cast<int>(CAMERA_NVRAM_DATA_FEATURE),
};

int g_nvramSize[e_NvramTypeNum] = {
    static_cast<int>(sizeof(NVRAM_CAMERA_ISP_PARAM_STRUCT)),
    static_cast<int>(sizeof(NVRAM_CAMERA_GEOMETRY_STRUCT)),
    static_cast<int>(sizeof(NVRAM_CAMERA_FOV_STRUCT)),
    static_cast<int>(sizeof(NVRAM_CAMERA_FEATURE_STRUCT)),
};

// [ Debug ] for dump buf using
#define MAX_FILE_PATH_LEN 100
#define MAX_FILE_PRE_PATH_LEN 64
char gCreateDirD[MAX_FILE_PATH_LEN] = "mnt/vendor/nvcfg/camera/debug";
char gFilePathD[CAMERA_DATA_TYPE_NUM][MAX_FILE_PRE_PATH_LEN] = {
    "mnt/vendor/nvcfg/camera/debug/nv_isp",
    "mnt/vendor/nvcfg/camera/debug/nv_geometry",
    "mnt/vendor/nvcfg/camera/debug/nv_fov",
    "mnt/vendor/nvcfg/camera/debug/nv_feature",
    "mnt/vendor/nvcfg/camera/debug/nv_version",
};
//

static char gFacingName[2][MAX_FILE_PRE_PATH_LEN] = {
    "_Back",
    "_Front",
};

extern MUINT32 g_sensorModuleID[SENSOR_IDX_MAX];

static MINT32 getSensorIDWithDev(MINT32 sensorDev) {
#ifndef ISPHAL_FAKE_SENSOR
  for (auto iter = gSensorMap.begin(); iter != gSensorMap.end(); ++iter)
    if ((iter->second).sensorDev == sensorDev)
      return (iter->second).sensorId;

  logE("[%s] Unsupport sensor device ID: %d", __FUNCTION__, sensorDev);
  return 0x214;
#else
  return 0x214;
#endif
}

static MINT32 getSensorIdxWithDev(MINT32 sensorDev) {
#ifndef ISPHAL_FAKE_SENSOR
  for (auto iter = gSensorMap.begin(); iter != gSensorMap.end(); ++iter)
    if ((iter->second).sensorDev == sensorDev)
      return iter->first;

  logE("[%s] Unsupport sensor device ID: %d", __FUNCTION__, sensorDev);
  return 0;
#else
  return 0;
#endif
}

MINT32 getFacingWithDev(MINT32 sensorDev, MINT32& facing, MINT32& num) {
  for (auto iter = gSensorMap.begin(); iter != gSensorMap.end(); ++iter) {
    if ((iter->second).sensorDev == sensorDev) {
      facing = (iter->second).facing;
      num = (iter->second).facingNum;
      return 0;
    }
  }

  logE("[%s] Unsupport sensor device ID: %d", __FUNCTION__, sensorDev);
  return -1;
}

void getNvFileNameU(int dev, int nvramId, char* outName) {
  auto facing = 0;
  auto num = 0;

  getFacingWithDev(dev, facing, num);

  if (nvramId >= CAMERA_DATA_TYPE_NUM || nvramId < 0) {
    logE("Invalid nvramId (%d)", nvramId);
    return;
  }

  strncpy(outName, gFilePathD[nvramId], MAX_FILE_PRE_PATH_LEN - 1);
  outName[MAX_FILE_PRE_PATH_LEN - 1] = '\0';

  if (facing >= 2 || facing < 0) {
    logE("Invalid sensor facing (%d)", facing);
    return;
  }
  strncat(outName, gFacingName[facing],
          MAX_FILE_PRE_PATH_LEN - strlen(outName) - 1);

  char devSuffix[20] = {'\0'};
  int ret = snprintf(devSuffix, sizeof(devSuffix) - 1, "%d", num + 1);
  if (ret < 0) {
    logE("Creating sensor facing num fail. devSuffix(%s)", devSuffix);
    return;
  }
  strncat(outName, devSuffix, MAX_FILE_PRE_PATH_LEN - strlen(outName) - 1);

  logI("outName(%s)", outName);
}

int getSensorID(CAMERA_DUAL_CAMERA_SENSOR_ENUM i4SensorDev, int& sensorId) {
  sensorId = getSensorIDWithDev(static_cast<MINT32>(i4SensorDev));

#ifdef WIN32
  sensorId = 100;
#endif

#ifdef ISPHAL_FAKE_SENSOR
  logW("fake sensor id for tuning parameters");
  sensorId = 0x214;
#else
  if (sensorId == 0) {
    logE("sensorId(%d)", 0);
    return NvBufUtil::e_NV_SensorIdNull;
  }
#endif
  return 0;
}

extern int getVerMem(void*& buf);

// for camera version use
int readVerNvramNoLock(void*& p) {
  int err = 0;
  err = getVerMem(p);
  if (err != 0)
    return err;
  if (g_isVerNvBufRead == 1) {
    return 0;
  }
  int nvSize;
  nvSize = static_cast<int>(sizeof(NVRAM_CAMERA_VERSION_STRUCT));
  //----------------------------
  NvramDrvBase* nvDrv;
  nvDrv = NvramDrvBase::createInstance();
  if (nvDrv->isNvramExist(DUAL_CAMERA_MAIN_SENSOR, CAMERA_NVRAM_VERSION)) {
    err = nvDrv->readNoDefault(
        (CAMERA_DUAL_CAMERA_SENSOR_ENUM)DUAL_CAMERA_MAIN_SENSOR,
        CAMERA_NVRAM_VERSION, p, nvSize);
  } else {
    logW("Try to read nv_version_main but not exist");
  }
  nvDrv->destroyInstance();
  g_isVerNvBufRead = 1;
  return err;
}
int writeVerNvramNoLock() {
  int err;
  void* buf;
  err = getVerMem(buf);
  if (err != 0)
    return err;
  int nvSize;
  nvSize = static_cast<int>(sizeof(NVRAM_CAMERA_VERSION_STRUCT));
  //----------------------------
  NvramDrvBase* nvDrv;
  nvDrv = NvramDrvBase::createInstance();
  err =
      nvDrv->writeNvram((CAMERA_DUAL_CAMERA_SENSOR_ENUM)DUAL_CAMERA_MAIN_SENSOR,
                        0, CAMERA_NVRAM_VERSION, buf, nvSize);
  nvDrv->destroyInstance();
  return err;
}
//////

// In order to prevent from twice allocation in singleton
static std::mutex g_singletonLock;

////////////////////////////////////////////////////
template <class T>
static T* modifyMemT(CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                     NVRAM_BUFFER_OPERATION operation) {
  static std::array<NVRAM_INST_T<T>, SENSOR_IDX_MAX> gMultiton = {};

#ifdef ISPHAL_FAKE_SENSOR
  auto i4SensorIdx = 0;
#else
  auto i4SensorIdx = getSensorIdxWithDev(static_cast<MINT32>(sensorDev));
#endif

  if (i4SensorIdx >= SENSOR_IDX_MAX || i4SensorIdx < 0) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_TUNING_UTIL_REQUEST,
              "[%s] Unsupport sensor Index: %d\n", __FUNCTION__, i4SensorIdx);
    return nullptr;
  }

  NVRAM_INST_T<T>& rSingleton = gMultiton[i4SensorIdx];

  std::lock_guard<std::mutex> _l(rSingleton.lock);

  switch (operation) {
    case NVRAM_BUFFER_GET:
      if (!rSingleton.instance) {
        rSingleton.instance = new T();
      }
      return rSingleton.instance;

    case NVRAM_BUFFER_RELEASE:
      if (rSingleton.instance) {
        delete rSingleton.instance;
        rSingleton.instance = nullptr;
        logI("releaseBuf: RELEASED sensorDev(%d), i4SensorIdx(%d)", sensorDev,
             i4SensorIdx);
      } else {
        logI("releaseBuf: NOT RELEASED sensorDev(%d), i4SensorIdx(%d)",
             sensorDev, i4SensorIdx);
      }
      return nullptr;
  }
}

template <class T>
static int getMemDataType(CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev, void*& m) {
  m = modifyMemT<T>(sensorDev, NVRAM_BUFFER_GET);
  if (!m) {
    return NvBufUtil::e_NV_SensorDevWrong;
  }
  return 0;
}

template <class T>
static int releaseMemDataType(CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev) {
  modifyMemT<T>(sensorDev, NVRAM_BUFFER_RELEASE);
  return 0;
}

int getMem(CAMERA_DATA_TYPE_ENUM nvRamId,
           CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
           void*& buf) {
  if (nvRamId == CAMERA_NVRAM_DATA_ISP)
    return getMemDataType<NVRAM_CAMERA_ISP_PARAM_STRUCT>(sensorDev, buf);
  else if (nvRamId == CAMERA_NVRAM_DATA_FOV)
    return getMemDataType<NVRAM_CAMERA_FOV_STRUCT>(sensorDev, buf);
  else if (nvRamId == CAMERA_NVRAM_DATA_FEATURE)
    return getMemDataType<NVRAM_CAMERA_FEATURE_STRUCT>(sensorDev, buf);
  else if (nvRamId == CAMERA_NVRAM_DATA_GEOMETRY)
    return getMemDataType<NVRAM_CAMERA_GEOMETRY_STRUCT>(sensorDev, buf);

  return NvBufUtil::e_NvramIdWrong;
}

int releaseMem(CAMERA_DATA_TYPE_ENUM nvRamId,
               CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev) {
  logI("releaseMem: sensorDev(%d), nvRamId(%d)", sensorDev, nvRamId);
  if (nvRamId == CAMERA_NVRAM_DATA_ISP)
    return releaseMemDataType<NVRAM_CAMERA_ISP_PARAM_STRUCT>(sensorDev);
  else if (nvRamId == CAMERA_NVRAM_DATA_FOV)
    return releaseMemDataType<NVRAM_CAMERA_FOV_STRUCT>(sensorDev);
  else if (nvRamId == CAMERA_NVRAM_DATA_FEATURE)
    return releaseMemDataType<NVRAM_CAMERA_FEATURE_STRUCT>(sensorDev);
  else if (nvRamId == CAMERA_NVRAM_DATA_GEOMETRY)
    return releaseMemDataType<NVRAM_CAMERA_GEOMETRY_STRUCT>(sensorDev);

  return NvBufUtil::e_NvramIdWrong;
}

extern int readVerNvramNoLock(void*& p);

int readRamVersion(CAMERA_DATA_TYPE_ENUM nvRamId,
                   CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                   int& version) {
  int err;
  void* buf;

  err = readVerNvramNoLock(buf);
  if (err != 0) {
    logI("readVerNvramNoLock error!, err(%d)", err);
    return err;
  }
  NVRAM_CAMERA_VERSION_STRUCT* verStruct =
      reinterpret_cast<NVRAM_CAMERA_VERSION_STRUCT*>(buf);

#ifdef ISPHAL_FAKE_SENSOR
  auto devArrInd = 0;
#else
  auto devArrInd = getSensorIdxWithDev(static_cast<MINT32>(sensorDev));
#endif

  if (devArrInd < 0)
    return NvBufUtil::e_SensorDevWrong;

  logI(
      "nvRamId(%d), ver: isp(%d),geo(%d),fov(%d),feature(%d)",
      nvRamId, verStruct->ispVer[devArrInd], verStruct->geometryVer[devArrInd],
      verStruct->fovVer[devArrInd], verStruct->featureVer[devArrInd]);

  if (nvRamId == CAMERA_NVRAM_DATA_ISP) {
    version = verStruct->ispVer[devArrInd];
    return 0;
  } else if (nvRamId == CAMERA_NVRAM_DATA_GEOMETRY) {
    version = verStruct->geometryVer[devArrInd];
    return 0;
  } else if (nvRamId == CAMERA_NVRAM_DATA_FOV) {
    version = verStruct->fovVer[devArrInd];
    return 0;
  } else if (nvRamId == CAMERA_NVRAM_DATA_FEATURE) {
    version = verStruct->featureVer[devArrInd];
    return 0;
  }

  return NvBufUtil::e_NvramIdWrong;
}

extern int writeVerNvramNoLock();

int writeRamVersion(CAMERA_DATA_TYPE_ENUM nvRamId,
                    CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                    int version) {
  logI("nvId(%d), ver(%d)", static_cast<int>(nvRamId), version);
  int err;
  void* buf;

  err = getVerMem(buf);
  if (err != 0)
    return err;

#ifdef ISPHAL_FAKE_SENSOR
  auto devArrInd = 0;
#else
  auto devArrInd = getSensorIdxWithDev(static_cast<MINT32>(sensorDev));
#endif

  if (devArrInd < 0)
    return NvBufUtil::e_SensorDevWrong;

  NVRAM_CAMERA_VERSION_STRUCT* verStruct =
      reinterpret_cast<NVRAM_CAMERA_VERSION_STRUCT*>(buf);
  if (nvRamId == CAMERA_NVRAM_DATA_ISP) {
    verStruct->ispVer[devArrInd] = version;
  } else if (nvRamId == CAMERA_NVRAM_DATA_GEOMETRY) {
    verStruct->geometryVer[devArrInd] = version;
  } else if (nvRamId == CAMERA_NVRAM_DATA_FOV) {
    verStruct->fovVer[devArrInd] = version;
  } else if (nvRamId == CAMERA_NVRAM_DATA_FEATURE) {
    verStruct->featureVer[devArrInd] = version;
  } else {
    return NvBufUtil::e_NvramIdWrong;
  }
  err = writeVerNvramNoLock();
  return err;
}

int writeRamUpdatedVersion(CAMERA_DATA_TYPE_ENUM nvRamId,
                           CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev) {
  int err;
  void* buf;
  err = getVerMem(buf);
  if (err != 0)
    return err;

#ifdef ISPHAL_FAKE_SENSOR
  auto devArrInd = 0;
#else
  auto devArrInd = getSensorIdxWithDev(static_cast<MINT32>(sensorDev));
#endif

  if (devArrInd < 0)
    return NvBufUtil::e_SensorDevWrong;

  NVRAM_CAMERA_VERSION_STRUCT* verStruct =
      reinterpret_cast<NVRAM_CAMERA_VERSION_STRUCT*>(buf);
  unsigned char* buf2;
  buf2 = (unsigned char*)buf;
  logI("qq %d %d %d %d %d %d %d %d %d %d buf(%p)", buf2[0], buf2[1], buf2[2],
       buf2[3], buf2[4], buf2[5], buf2[6], buf2[7], buf2[8], buf2[9], buf);

  if (nvRamId == CAMERA_NVRAM_DATA_ISP) {
    verStruct->ispVer[devArrInd] = NVRAM_CAMERA_PARA_FILE_VERSION;
  } else if (nvRamId == CAMERA_NVRAM_DATA_GEOMETRY) {
    verStruct->geometryVer[devArrInd] = NVRAM_CAMERA_GEOMETRY_FILE_VERSION;
  } else if (nvRamId == CAMERA_NVRAM_DATA_FEATURE) {
    verStruct->featureVer[devArrInd] = NVRAM_CAMERA_FEATURE_FILE_VERSION;
  } else if (nvRamId == CAMERA_NVRAM_DATA_FOV) {
    verStruct->fovVer[devArrInd] = NVRAM_CAMERA_FOV_FILE_VERSION;
  } else {
    return NvBufUtil::e_NvramIdWrong;
  }

  logI("qq %d %d %d %d %d %d %d %d %d %d buf2(%p)", buf2[0], buf2[1], buf2[2],
       buf2[3], buf2[4], buf2[5], buf2[6], buf2[7], buf2[8], buf2[9], buf);

  err = writeVerNvramNoLock();

  logI("- nvRamId(%d)", nvRamId);
  return err;
}
