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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

//#######################################################
// how to add code, modify code?
// for almost all cases, it is only change the number (sensor, nvram type) and
// related code. please modify the code before the multi line "//####" (about
// L124).
//#######################################################

#define LOG_TAG "nvbuf_util"

#ifdef WIN32
#include <win32_test.h>
#else
#include <aaa_types.h>
#include <camera_custom_msdk.h>
#include <dirent.h>
#include <fcntl.h>
#include <flash_param.h>
#include <flash_tuning_custom.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOGE
#include <Log_util.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <sys/stat.h>
#endif

#include <aaa_hal_private.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <private/aaa_utils.h>
#include <assert.h>
#include <map>
#include <unordered_map>

#include "./../../include/nvbuf_util.h"
#include "./../../include/nvram_drv.h"
#include "./nvram_drv_imp.h"
#include "./nvbuf_util_dep.h"

DEF_CriticalSection_Win(m_cs);

#ifdef WIN32
#define logI(fmt, ...)
#define logE(fmt, ...)
#else
#define logI(fmt, arg...) \
  HAL_LLD1("[%d] " fmt, __LINE__, ##arg)
#define logE(fmt, arg...) \
  HAL_LLE1("[%d] MError: " fmt, __LINE__, ##arg)
#endif

//#######################################################
//#######################################################
//#######################################################
//#######################################################
//#######################################################
INvBufUtil* INvBufUtil::getInstance() {
  return &NvBufUtil::getInstance();
}
// [ Debug ] for dump buf using
static void dump_nv_buf(CAMERA_DATA_TYPE_ENUM nvRamId,
                        CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                        void* buf,
                        int nvSize,
                        int mode);
static std::mutex gdumpNvLock;
//

extern void getNvFileNameU(int dev, int id, char* outName);
//

static int g_isNvBufRead[e_NvramTypeNum][SENSOR_IDX_MAX];
int g_isVerNvBufRead;

MUINT32 g_sensorModuleID[SENSOR_IDX_MAX] = {};
std::unordered_map<int, MUINT32> g_map_devId2ModuleId;

////////////////////////////////////////////////////
int getVerMem(void*& buf) {
  static NVRAM_CAMERA_VERSION_STRUCT obj;
  buf = reinterpret_cast<void*>(&obj);
  return 0;
}

extern int getMem(CAMERA_DATA_TYPE_ENUM nvRamId,
                  CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                  void*& buf);

extern int releaseMem(CAMERA_DATA_TYPE_ENUM nvRamId,
                      CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev);

int readVerNvramNoLock(void*& p);

static int getBufAndReadNoLock(CAMERA_DATA_TYPE_ENUM nvRamId,
                               int sensorDev,
                               void*& p,
                               int bForceRead);

extern int readRamVersion(CAMERA_DATA_TYPE_ENUM nvRamId,
                          CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                          int& version);

int writeVerNvramNoLock();
extern int writeRamVersion(CAMERA_DATA_TYPE_ENUM nvRamId,
                           CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                           int version);

extern int writeRamUpdatedVersion(CAMERA_DATA_TYPE_ENUM nvRamId,
                                  CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev);

//#######################################################
//#######################################################
//#######################################################
//#######################################################
//#######################################################
//#######################################################
//#######################################################
//#######################################################
//#######################################################
//#######################################################
int getNvramArrInd(CAMERA_DATA_TYPE_ENUM nvEnum) {
  int nvArrSz;
  nvArrSz = sizeof(g_nvramArrInd) / sizeof(int);
  int arrInd = -1;
  int i;
  for (i = 0; i < nvArrSz; i++) {
    if (nvEnum == g_nvramArrInd[i]) {
      arrInd = i;
      break;
    }
  }
  return arrInd;
}
NvBufUtil::NvBufUtil() {
  logI("not support");
}

#define FACING_MAX (10)
std::map<int, NVRAM_SENSOR_IDX_INFO> gSensorMap;
static MUINT32 gFacingCnt[FACING_MAX] = {};

void NvBufUtil::initSensorInfo(uint32_t sensorIdx,
                               NVRAM_SENSOR_IDX_INFO& input) {
  input.facingNum = gFacingCnt[input.facing];
  gSensorMap[sensorIdx] = input;
  gFacingCnt[input.facing]++;
  logI("initSensorInfo: sensorIdx(%d): sensorDev(%d), sensorId(%x), "
       "facing(%d), facingNum(%d), moduleId(%d), sensorName(%s)",
       sensorIdx, input.sensorDev, input.sensorId, input.facing,
       input.facingNum, input.moduleId, input.sensorName.c_str());
  return;
}

const char* NvBufUtil::getSensorNameWithSensorIdx(uint32_t sensorIdx) {
  assert(!gSensorMap.empty());

  auto&& _itr = gSensorMap.find(sensorIdx);
  if (_itr != gSensorMap.end()) {
    auto&& _val = _itr->second;
    logI("found: sensorIdx(%d) string(%s)", sensorIdx, _val.sensorName.c_str());
    return _val.sensorName.c_str();
  } else {
    logI("NOT found: sensorIdx(%d)", sensorIdx);
    return nullptr;
  }
}

MUINT32 NvBufUtil::getModuleIdWithSensorIdx(uint32_t sensorIdx) {
  assert(!gSensorMap.empty());

  auto&& _itr = gSensorMap.find(sensorIdx);
  if (_itr != gSensorMap.end()) {
    auto&& _val = _itr->second;
    logI("found: sensorIdx(%d) moduleId(%d)", sensorIdx, _val.moduleId);
    return _val.moduleId;
  } else {
    logI("NOT found: sensorIdx(%d)", sensorIdx);
    return INVALID_MODULEID;
  }
}

MINT32 NvBufUtil::getSensorIdxWithDev(MINT32 sensorDev) {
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


MINT32 NvBufUtil::getSensorDevWithIdx(MINT32 sensorIdx) {
#ifndef ISPHAL_FAKE_SENSOR
  for (auto iter = gSensorMap.begin(); iter != gSensorMap.end(); ++iter)
    if (iter->first == sensorIdx)
      return (iter->second).sensorDev;

  logE("[%s] Unsupport sensor Idx: %d", __FUNCTION__, sensorIdx);
  return 0;
#else
  return 0;
#endif
}

MINT32 NvBufUtil::getSensorIDWithDev(MINT32 sensorDev) {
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

NvBufUtil& NvBufUtil::getInstance() {
  static int bInit = 0;
  static NvBufUtil obj;
  if (bInit == 0) {
    DEF_InitCs(m_cs);
    bInit = 1;
    int nvRamArrSz;
    nvRamArrSz = sizeof(g_nvramArrInd) / sizeof(int);

    MBOOL shouldDump = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.nvram.dump.en", 0);
    MINT32 sensorDump = NSCam::Utils::Properties::property_get_int32(
        "vendor.nvram.dump.sensor", -1);
    MINT32 typeDump = NSCam::Utils::Properties::property_get_int32(
        "vendor.nvram.dump.type", -1);

    g_isVerNvBufRead = 0;

    for (int nvramId = 0; nvramId < nvRamArrSz; nvramId++) {
      for (int sensorInd = 0; sensorInd < SENSOR_IDX_MAX; sensorInd++) {
        g_isNvBufRead[nvramId][sensorInd] = 0;

        if (shouldDump) {
          if (sensorDump == sensorInd &&
              (typeDump == -1 || typeDump == nvramId)) {
            void* p = nullptr;
            int ret = 0;
            ret |= obj.getBufAndRead(
                    static_cast<CAMERA_DATA_TYPE_ENUM>(g_nvramArrInd[nvramId]),
                    sensorInd, p);
            ret |= obj.write(
                    static_cast<CAMERA_DATA_TYPE_ENUM>(g_nvramArrInd[nvramId]),
                    sensorInd);
            if (ret != 0) {
              logE("Fail to init NvramDrvMgr or write to NVRAM!");
            } else {
              logI("read and dump nvram: NVRAM struct id(%d), sensorInd(%d)",
                   g_nvramArrInd[nvramId], sensorInd);
              g_isNvBufRead[nvramId][sensorInd] = 1;
            }
          }
        }
      }
    }
  }
  return obj;
}

extern "C" INvBufUtil* getInstance_NvBufUtil() {
  return &NvBufUtil::getInstance();
}

extern int getSensorID(CAMERA_DUAL_CAMERA_SENSOR_ENUM i4SensorDev,
                       int& sensorId);

int nvbufUtil_getSensorId(int sensorDev, int& sensorId) {
  return getSensorID((CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, sensorId);
}

static int getNvSize(CAMERA_DATA_TYPE_ENUM camDataType, int& sz) {
  int arrInd;
  arrInd = getNvramArrInd(camDataType);
  if (arrInd < 0)
    return NvBufUtil::e_NvramIdWrong;
  sz = g_nvramSize[arrInd];
  return 0;
}

static int isBufRead(CAMERA_DATA_TYPE_ENUM nvRamId,
                     CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                     int& isRead) {
  int nvArrInd = -1;
  nvArrInd = getNvramArrInd(nvRamId);
  if (nvArrInd < 0)
    return NvBufUtil::e_NvramIdWrong;

#ifdef ISPHAL_FAKE_SENSOR
  auto sensorArrInd = 0;
#else
  auto sensorArrInd = NvBufUtil::getInstance()
                     .getSensorIdxWithDev(static_cast<MINT32>(sensorDev));
#endif

  if (sensorArrInd < 0)
    return NvBufUtil::e_SensorDevWrong;

  isRead = g_isNvBufRead[nvArrInd][sensorArrInd];
  g_isNvBufRead[nvArrInd][sensorArrInd] = 1;

  return 0;
}

static int getSensorIdandMem(CAMERA_DATA_TYPE_ENUM nvRamId,
                             CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                             int& seonsorId,
                             void*& buf,
                             int& nvSize) {
  int err = 0;
  err = getSensorID((CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, seonsorId);
  if (err != 0)
    return err;
  err = getMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, buf);
  if (err != 0)
    return err;
  err = getNvSize(nvRamId, nvSize);
  if (err != 0)
    return err;
  return 0;
}

static int getMemWithSize(CAMERA_DATA_TYPE_ENUM nvRamId,
                          CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                          void*& buf,
                          int& nvSize) {
  int err = 0;
  err = getMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, buf);
  if (err != 0)
    return err;
  err = getNvSize(nvRamId, nvSize);
  if (err != 0)
    return err;
  return 0;
}

int readDefaultNoLock(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev) {
  int err = 0;
  int u4SensorID = 0;
  void* buf = nullptr;
  int nvSize = 0;
  err = getSensorIdandMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                          u4SensorID, buf, nvSize);

  NvramDrvBase* nvDrv;
  nvDrv = NvramDrvBase::createInstance();
  err = nvDrv->readDefaultData((CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                               u4SensorID, nvRamId, buf);
  nvDrv->destroyInstance();
  return err;
}

//==============================================================
// for camera version use
extern int readVerNvramNoLock(void*& p);
extern int writeVerNvramNoLock();

//==============================================================

int writeNvramNoLock(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev) {
  int err = 0;
  void* buf = nullptr;
  int u4SensorID;
  int nvSize = 0;
  err = getSensorIdandMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                          u4SensorID, buf, nvSize);
  if (err != 0)
    return err;

  NvramDrvBase* nvDrv;
  nvDrv = NvramDrvBase::createInstance();
  err = nvDrv->writeNvram((CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, u4SensorID,
                          nvRamId, buf, nvSize);
  nvDrv->destroyInstance();
  return err;
}
//===========================================================================
//===========================================================================
//===========================================================================

int NvBufUtil::getSensorIdAndModuleId(MINT32 sensorType,
                                      MINT32 sensoridx,
                                      MINT32& sensorId,
                                      MUINT32& moduleId) {
  logE("This function was deprecated");

  return 0;
}

int NvBufUtil::getBuf(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev, void*& p) {
  logI("+");
  DEF_AutoLock(m_cs);
  int err = 0;
  err = getMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, p);
  return err;
}

int NvBufUtil::getBufAndReadNoDefault(CAMERA_DATA_TYPE_ENUM nvRamId,
                                      int sensorDev,
                                      void*& p,
                                      int bForceRead) {
  logI("+ ramId(%d) dev(%d)", static_cast<int>(nvRamId), sensorDev);
  DEF_AutoLock(m_cs);
  int err = 0;
  int bRead;
  err = getMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, p);
  if (err != 0) {
    logE("getMem error!");
    return err;
  }

  err = isBufRead(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, bRead);
  if (err != 0) {
    logE("isBufRead error!");
    return err;
  }
  if (bForceRead == 1)
    bRead = 0;

  if (bRead == 1) {
    logE("error!, bRead(%d)", bRead);
    return 0;
  }

  int nvSize = 0;
  err = getNvSize(nvRamId, nvSize);
  if (err != 0) {
    logE("getNvSize error!");
    return err;
  }

  //----------------------------
  NvramDrvBase* nvDrv;
  nvDrv = NvramDrvBase::createInstance();
  err = nvDrv->readNoDefault((CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, nvRamId,
                             p, nvSize);
  nvDrv->destroyInstance();

  logI("-");
  return err;
}
int NvBufUtil::getBufAndRead(CAMERA_DATA_TYPE_ENUM nvRamId,
                             int sensorDev,
                             void*& p,
                             int bForceRead) {
  DEF_AutoLock(m_cs);
  return getBufAndReadNoLock(nvRamId, sensorDev, p, bForceRead);
}

int NvBufUtil::releaseBuf(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev) {
  DEF_AutoLock(m_cs);

  int nvArrInd = getNvramArrInd(nvRamId);
  if (nvArrInd < 0)
    return NvBufUtil::e_NvramIdWrong;

#ifdef ISPHAL_FAKE_SENSOR
  auto sensorArrInd = 0;
#else
  auto sensorArrInd = getSensorIdxWithDev(static_cast<MINT32>(sensorDev));
#endif

  if (sensorArrInd < 0)
    return NvBufUtil::e_SensorDevWrong;

  int err = releaseMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev);
  g_isNvBufRead[nvArrInd][sensorArrInd] = 0;
  return err;
}

int NvBufUtil::storeSensorModuleID(int sensorDev, MUINT32 moduleId) {
#ifdef ISPHAL_FAKE_SENSOR
  auto sensoridx = 0;
#else
  auto sensoridx = getSensorIdxWithDev(static_cast<MINT32>(sensorDev));
#endif

  g_sensorModuleID[sensoridx] = moduleId;
  g_map_devId2ModuleId[sensorDev] = moduleId;

  logI("jacttt storeSensorModuleID, sensoridx(%d), g_sensorModuleID(%d)",
       sensoridx, g_sensorModuleID[sensoridx]);
  return 0;
}

static int getBufAndReadNoLock(CAMERA_DATA_TYPE_ENUM nvRamId,
                               int sensorDev,
                               void*& p,
                               int bForceRead) {
  logI("+ ramId(%d), sensorDev(%d)", static_cast<int>(nvRamId), sensorDev);
  int err = 0;
  int bRead;
  err = isBufRead(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, bRead);
  if (err != 0)
    return err;
  if (bForceRead == 1)
    bRead = 0;

  if (bRead == 1) {
    err = getMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, p);
    logI("getMem , p(%p), err(%d)", p, err);
    if (err != 0)
      return err;
    return 0;
  }

  int ramVer = -1;
  err = readRamVersion(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                       ramVer);
  logI("readRamVersion, ver(%d), err(%d)", ramVer, err);

  if (err != 0)
    return err;

  int u4SensorID;
  int nvSize = 0;
  err = getSensorIdandMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                          u4SensorID, p, nvSize);
  logI("getSensorIdandMem, p(%p), nvSize(%d), err(%d)", p, nvSize, err);
  if (err != 0)
    return err;

  //----------------------------
  NvramDrvBase* nvDrv;
  nvDrv = NvramDrvBase::createInstance();
  err = nvDrv->readNvrameEx((CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                            u4SensorID, nvRamId, p, nvSize, ramVer);
  nvDrv->destroyInstance();
  dump_nv_buf(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, p, nvSize, 1);

  //-----------------------------
  logI("-");
  return err;
}
int NvBufUtil::write(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev) {
  logI("nvRamId(%d), sensorDev(%d)", static_cast<int>(nvRamId), sensorDev);
  DEF_AutoLock(m_cs);
  int err = 0;
  void* buf = nullptr;
  int nvSize = 0;

  err = getMemWithSize(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, buf,
                       nvSize);
  dump_nv_buf(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, buf, nvSize,
              2);

  logI("buf(%p), nvSize(%d), err(%d)", buf, nvSize, err);
  if (err != 0)
    return err;

  int ver;
  NvramDrvBase* nvDrv;
  nvDrv = NvramDrvBase::createInstance();
  err = nvDrv->writeNvram((CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev, 0,
                          nvRamId,  // sensor id is not used
                          buf, nvSize);
  nvDrv->destroyInstance();
  logI("writeNvram, err(%d)", err);
  if (err != 0)
    return err;

  err = writeRamUpdatedVersion(nvRamId,
                               (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev);
  logI("writeRamUpdatedVersion, err(%d)", err);
  if (err != 0)
    return err;
  int ramVer = -1;
  err = readRamVersion(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                       ramVer);
  logI("readRamVersion, ver(%d), err(%d)", ramVer, err);
  if (err != 0)
    return err;

  void* p;
  err = getBufAndReadNoLock(nvRamId, sensorDev, p, 1);
  if (err != 0)
    return err;

  return err;
}

int NvBufUtil::readDefault(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev) {
  logI("+");
  DEF_AutoLock(m_cs);
  return readDefaultNoLock(nvRamId, sensorDev);
}

int NvBufUtil::readDefault(CAMERA_DATA_TYPE_ENUM nvRamId,
                           int sensorDev,
                           void* p) {
  logI("+ with buf para p(%p)", p);
  DEF_AutoLock(m_cs);
  int err = 0;
  int u4SensorID;
  void* buf = nullptr;
  int nvSize = 0;
  err = getSensorIdandMem(nvRamId, (CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                          u4SensorID, buf, nvSize);

  NvramDrvBase* nvDrv;
  nvDrv = NvramDrvBase::createInstance();
  err = nvDrv->readDefaultData((CAMERA_DUAL_CAMERA_SENSOR_ENUM)sensorDev,
                               u4SensorID, nvRamId, p);
  nvDrv->destroyInstance();
  return err;
}

static void dump_nv_buf(CAMERA_DATA_TYPE_ENUM nvRamId,
                        CAMERA_DUAL_CAMERA_SENSOR_ENUM sensorDev,
                        void* buf,
                        int nvSize,
                        int mode) {
  DIR* dir = opendir(gCreateDirD);
  if (!dir) {
    return;
  }
  logI("sensorDev(%d), nvRamId(%d), buf(%p), nvSize(%d)", sensorDev, nvRamId,
       buf, nvSize);
  std::lock_guard<std::mutex> lock(gdumpNvLock);
  int mask = umask(0);
  logI("umask(%d)", mask);
  char fname[MAX_FILE_PATH_LEN];
  getNvFileNameU(sensorDev, nvRamId, fname);

  if (mode == 1) {
    strncat(fname, "_read", 5);
  } else if (mode == 2) {
    strncat(fname, "_write", 6);
  } else {
    logE("mode exception");
    umask(mask);
    closedir(dir);
    return;
  }

  FILE* fp;
  fp = fopen(fname, "wb");
  logI("fname(%s)", fname);
  if (fp == NULL) {
    logE("fopen fail");
    umask(mask);
    closedir(dir);
    return;
  }

  int n = fwrite(buf, 1, nvSize, fp);
  if (n != nvSize) {
    logE("fwrite fail");
  }
  if (fclose(fp)) {
    logE("fclose fail");
  }
  closedir(dir);
  umask(mask);
  return;
}
