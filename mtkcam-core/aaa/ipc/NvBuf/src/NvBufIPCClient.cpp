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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#define LOG_TAG "NvBufIPCClient"

#include <IPCClientFactory.h>
#include <IPCCommon.h>
#include <NvBufIPCClient.h>
#include <NvBufParam.h>
#include <ae_plinetable.h>
#include <common/include/Property.h>
#include <map>
#include <memory>
#include <string>

namespace mtk {
namespace ipc {

#define __ULOG_MODULE_ID NSCam::ipc::wrapper::__ULOG_MODULE_ID

/*
 * Shared Memory Definition
 */
static ShmMemAlloc gIPCClientShmMap[] = {
    {"/mtkNvBufCreate", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_CREATE,
     sizeof(NvBuf_Create)},
    {"/mtkNvBufInitSensorInfo",
     IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_INIT_SENSOR_INFO,
     sizeof(NvBuf_InitSensorInfo)},
    {"/mtkNvBufIsp", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_ISP,
     sizeof(NvBuf_IspParam)},
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    {"/mtkNvBuf3a", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_3A, sizeof(NvBuf_3A)},
    {"/mtkNvBufShading", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_SHADING,
     sizeof(NvBuf_Shading)},
    {"/mtkNvBufAePlineTable", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_AE_PLINE_TABLE,
     sizeof(NvBuf_AePlineTable)},
    {"/mtkNvBufStrobe", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_STROBE,
     sizeof(NvBuf_Strobe)},
    {"/mtkNvBufTsf", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_TSF, sizeof(NvBuf_Tsf)},
    {"/mtkNvBufBpci", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_BPCI,
     sizeof(NvBuf_BPCI)},
#endif
    {"/mtkNvBufFov", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_FOV, sizeof(NvBuf_Fov)},
    {"/mtkNvBufFeature", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_FEATURE,
     sizeof(NvBuf_Feature)},
    {"/mtkNvBufGeometry", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_GEOMETRY,
     sizeof(NvBuf_Geometry)},
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    {"/mtkNvBufAf", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_AF, sizeof(NvBuf_Af)},
    {"/mtkNvBufFlash", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_FLASH,
     sizeof(NvBuf_Flash)},
    {"/mtkNvBufIdx", IPC_SHM_NVBUF_TYPE::IPC_SHM_NVBUF_IDX, sizeof(NvBuf_Idx)},
#endif
};

INvBufUtil& NvBufIPCClient::getInstance() {
  static NvBufIPCClient nvBufIPCClient;

  nvBufIPCClient.init();
  return nvBufIPCClient;
}

void NvBufIPCClient::initSensorInfo(uint32_t sensorIdx,
                                    NVRAM_SENSOR_IDX_INFO& input) {
  NvBufIPCClient& nvBufUtil =
      reinterpret_cast<NvBufIPCClient&>(NvBufIPCClient::getInstance());
  nvBufUtil._initSensorInfo(sensorIdx, input);
}

NvBufIPCClient::NvBufIPCClient()
    : m_bInited(false),
      m_IPCUser(IPC_USER::IPC_USER_NVBUF),
      m_pShmMgr(nullptr),
      m_pIPCClient(nullptr),
      m_DbgLog(0),
      m_DbgLogExeTime(0),
      m_DbgDirectCall(0) {}

NvBufIPCClient::~NvBufIPCClient() {}

int NvBufIPCClient::init() {
  int ret;

  GET_PROP(IPC_NVBUF_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  GET_PROP(IPC_NVBUF_DEBUG_EXETIME_PROPERTY, m_DbgLogExeTime, 0);
  GET_PROP(IPC_NVBUF_DIRECT_CALL_PROPERTY, m_DbgDirectCall, 0);
  IPC_LOGD("m_DbgLog:%d, m_DbgLogExeTime:%d, m_DbgDirectCall:%d", m_DbgLog,
           m_DbgLogExeTime, m_DbgDirectCall);

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_bInited) {
    return 0;
  }

  m_pIPCClient =
      IPCClientFactory::getInstance(IPC_PLATFORM_TYPE::IPC_PLATFORM_TYPE_MTK);
  CheckError((m_pIPCClient == nullptr), -1, "Unable to get the IPC client");

  m_pShmMgr = IPCClientShmMgr::getInstance();
  if (m_pShmMgr == nullptr) {
    IPC_LOGE("Unable to get the shared memory manager on client side.");
    return -1;
  }

  // Register all pre-defined shared memories.
  ret = m_pShmMgr->allocateAllShmMems(
      m_IPCUser, 0, gIPCClientShmMap,
      sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc));
  CheckError((ret != 0), -1, "Unable to allocate all shared memories, ret:%d",
             ret);

  ret = create();
  CheckError((ret != 0), -1, "Unable to create the NvBufIPCServer.");

  m_bInited = true;

  return 0;
}

int NvBufIPCClient::create() {
  int ret = 0;
  ShmMemInfo shmInfo;
  NvBuf_Create* shmCreate = nullptr;

  /**
   * Step 1 : Get shared memory
   */

  ret = getShmInfo(0, IPC_SHM_NVBUF_CREATE, shmInfo);
  CheckError((ret != 0), ret,
             "Can't get shared memory from shm manager, ret:%d", ret);
  shmCreate = reinterpret_cast<NvBuf_Create*>(shmInfo.mAddr);

  /**
   * Step 2 : Fill the input data into the shared memory.
   */

  shmCreate->sensorIdx = 0;

  /**
   * Step 3 : IPC (Client -> Server)
   */

  ret = m_pIPCClient->createServerInstance(0, m_IPCUser, shmInfo.mHandle,
                                           IPC_GROUP_NVBUF_GROUP_0);
  CheckError((ret != 0), ret,
             "Failed sending command to the server side., sensorIdx:%d, ret:%d",
             0, ret);

  return ret;
}

int NvBufIPCClient::_initSensorInfo(uint32_t sensorIdx,
                                    NVRAM_SENSOR_IDX_INFO& input) {
  int ret = 0;
  uint32_t cmd;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  NvBuf_InitSensorInfo* pShmBuf = nullptr;
  IPCClientShmMgr::Identifier id(IPC_USER::IPC_USER_NVBUF, 0, 0);

  IPC_LOGD(
      "++, sensorIdx:%u, sensorDev:%u, sensorId:%x, facing:%u, moduleId:%u, "
      "name:%s",
      sensorIdx, input.sensorDev, input.sensorId, input.facing, input.moduleId,
      input.sensorName.c_str());

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog, "sensorIdx:%d", sensorIdx);

  cmd = (uint32_t)NVBUF_IPC_CMD_NVBUF_INIT_SENSOR_INFO;
  shmType = IPC_SHM_NVBUF_INIT_SENSOR_INFO;

  ret = m_pShmMgr->getShmInfo(shmInfo, id, shmType);
  CheckError((ret != 0), ret,
             "Can't get shared memory from shm manager, ret:%d", ret);

  pShmBuf = reinterpret_cast<NvBuf_InitSensorInfo*>(shmInfo.mAddr);
  if (pShmBuf == nullptr) {
    IPC_LOGE("unable to get shared memory, sensorIdx:%d", sensorIdx);
    return 0;
  }

  pShmBuf->sensorIdx = sensorIdx;
  pShmBuf->sensorInfo = input;

  ret = m_pIPCClient->requestSync(sensorIdx, m_IPCUser, cmd, shmInfo.mHandle,
                                  IPC_GROUP_NVBUF_GROUP_0);
  CheckError((ret != 0), ret,
             "Failed sending command to the server side, sensorIdx:%d, ret:%d",
             sensorIdx, ret);

  IPC_LOGD("--");

  return ret;
}

int NvBufIPCClient::getShmInfo(int32_t sensorIdx,
                               IPC_SHM_TYPE shmType,
                               ShmMemInfo& shmInfo) {
  int32_t ret = 0;
  int32_t shmNum = 0;
  ShmMemAlloc shmAlloc;

  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, sensorIdx, shmType);
  if (ret == 0) {
    // The shared memory has been registered. Just re-use it.
    ret = 0;
    goto Exit;
  }

  /* If no existing shared memory in ShmMgr, we have to register a new one. */

  shmNum = sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc);

  for (int i = 0; i < shmNum; i++) {
    if (gIPCClientShmMap[i].shmMemType == shmType) {
      NvBufShmBase* shmBase;

      shmAlloc = gIPCClientShmMap[i];

      ret = m_pShmMgr->allocateShmMem(m_IPCUser, sensorIdx, shmAlloc);
      if (ret != 0) {
        IPC_LOGE(
            "unable to allocate shared memory, sensorIdx:%d, name:%s, type:%d, "
            "size:%d",
            0, shmAlloc.name.c_str(), shmAlloc.shmMemType, shmAlloc.size);
        ret = -1;
        goto Exit;
      }

      ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, sensorIdx, shmType);
      if (ret != 0) {
        IPC_LOGE(
            "The shared memory has been registered but is not available, "
            "sensorIdx:%d, name:%s, type:%d, size:%d",
            0, shmAlloc.name.c_str(), shmAlloc.shmMemType, shmAlloc.size);
        ret = -1;
        goto Exit;
      }

      shmBase = reinterpret_cast<NvBufShmBase*>(shmInfo.mAddr);
      shmBase->bValid = false;

      break;
    }
  }

Exit:

  return ret;
}

int NvBufIPCClient::getBuf(CAMERA_DATA_TYPE_ENUM nvRamId,
                           int sensorDev,
                           void*& p) {
  int ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  uint32_t sensorIdx = 0;

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog, "nvRamId:%d, sensorDev:%d, p:%p", nvRamId, sensorDev,
              p);

  cmd = (uint32_t)NVBUF_IPC_CMD_NVBUF_GET_BUF;

  switch (nvRamId) {
    case CAMERA_NVRAM_DATA_ISP: {
      NvBuf_IspParam* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_ISP;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_3A: {
      NvBuf_3A* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_3A;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_NVRAM_DATA_SHADING: {
      NvBuf_Shading* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_SHADING;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_NVRAM_DATA_LENS: {
      NvBuf_Lens* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_LENS;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_DATA_AE_PLINETABLE: {
      NvBuf_AePlineTable* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AE_PLINE_TABLE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_NVRAM_DATA_STROBE: {
      NvBuf_Strobe* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_STROBE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_DATA_TSF_TABLE: {
      NvBuf_Tsf* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_TSF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_DATA_PDC_TABLE: {
      NvBuf_BPCI* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_BPCI;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_FOV: {
      NvBuf_Fov* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FOV;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_NVRAM_DATA_FEATURE: {
      NvBuf_Feature* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FEATURE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_NVRAM_DATA_GEOMETRY: {
      NvBuf_Geometry* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_GEOMETRY;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_AF: {
      NvBuf_Af* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_NVRAM_DATA_FLASH_CALIBRATION: {
      NvBuf_Flash* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FLASH;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
    case CAMERA_NVRAM_IDX_TBL: {
      NvBuf_Idx* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_IDX;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);
      break;
    }
#endif
    default:
      IPC_LOGE("Unknown nvRamId:%d", nvRamId);
      ret = -1;
      goto Exit;
  }

  p = shmInfo.mAddr;

Exit:

  return ret;
}

int NvBufIPCClient::getBufAndRead(CAMERA_DATA_TYPE_ENUM nvRamId,
                                  int sensorDev,
                                  void*& p,
                                  int bForceRead) {
  int ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  uint32_t sensorIdx = 0;

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog, "nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
              nvRamId, sensorDev, p, bForceRead);

  cmd = (uint32_t)NVBUF_IPC_CMD_NVBUF_GET_BUF_AND_READ;

  switch (nvRamId) {
    case CAMERA_NVRAM_DATA_ISP: {
      NvBuf_IspParam* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_ISP;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_IspParam*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->ispParam);
      printBuf(&(pShmBuf->ispParam), sizeof(pShmBuf->ispParam), nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_3A: {
      NvBuf_3A* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_3A;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_3A*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->aaa);
      printBuf(&(pShmBuf->aaa), sizeof(pShmBuf->aaa), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_SHADING: {
      NvBuf_Shading* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_SHADING;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Shading*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->shading);
      printBuf(&(pShmBuf->shading), sizeof(pShmBuf->shading), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_LENS: {
      NvBuf_Lens* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_LENS;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Lens*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->lens);
      printBuf(&(pShmBuf->lens), sizeof(pShmBuf->lens), nvRamId);
      break;
    }
    case CAMERA_DATA_AE_PLINETABLE: {
      NvBuf_AePlineTable* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AE_PLINE_TABLE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_AePlineTable*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->plineTable);
      printBuf(&(pShmBuf->plineTable), sizeof(pShmBuf->plineTable), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_STROBE: {
      NvBuf_Strobe* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_STROBE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Strobe*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->strobe);
      printBuf(&(pShmBuf->strobe), sizeof(pShmBuf->strobe), nvRamId);
      break;
    }
    case CAMERA_DATA_TSF_TABLE: {
      NvBuf_Tsf* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_TSF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Tsf*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);
        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->tsf);
      printBuf(&(pShmBuf->tsf), sizeof(pShmBuf->tsf), nvRamId);
      break;
    }
    case CAMERA_DATA_PDC_TABLE: {
      NvBuf_BPCI* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_BPCI;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_BPCI*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->bpci);
      printBuf(&(pShmBuf->bpci), sizeof(pShmBuf->bpci), nvRamId);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_FOV: {
      NvBuf_Fov* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FOV;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Fov*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->fov);
      printBuf(&(pShmBuf->fov), sizeof(pShmBuf->fov), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_FEATURE: {
      NvBuf_Feature* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FEATURE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Feature*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      } else {
        IPC_LOGD_IF(
            m_DbgLog,
            "use cached data, nvRamId:%d, sensorDev:%d, p:%p, bForceRead:%d",
            nvRamId, sensorDev, p, bForceRead);
      }

      p = &(pShmBuf->feature);
      printBuf(&(pShmBuf->feature), sizeof(pShmBuf->feature), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_GEOMETRY: {
      NvBuf_Geometry* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_GEOMETRY;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Geometry*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      }

      p = &(pShmBuf->geometry);
      printBuf(&(pShmBuf->geometry), sizeof(pShmBuf->geometry), nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_AF: {
      NvBuf_Af* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Af*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      }

      p = &(pShmBuf->af);
      printBuf(&(pShmBuf->af), sizeof(pShmBuf->af), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_FLASH_CALIBRATION: {
      NvBuf_Flash* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FLASH;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Flash*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      }

      p = &(pShmBuf->flash);
      printBuf(&(pShmBuf->flash), sizeof(pShmBuf->flash), nvRamId);
      break;
    }
    case CAMERA_NVRAM_IDX_TBL: {
      NvBuf_Idx* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_IDX;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Idx*>(shmInfo.mAddr);

      // If cached data is not valid, do IPC to get the latest data.
      if (!pShmBuf->bValid) {
        pShmBuf->instanceIdx = 0;
        pShmBuf->sensorIdx = sensorIdx;
        pShmBuf->sensorDev = sensorDev;
        pShmBuf->bForceRead = bForceRead;
        pShmBuf->nvRamId = nvRamId;

        ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                        IPC_GROUP_NVBUF_GROUP_0);
        CheckError(
            (ret != 0), ret,
            "Failed sending command to the server side., sensorIdx:%d, ret:%d",
            0, ret);

        pShmBuf->bValid = true;
      }

      p = &(pShmBuf->idx);
      printBuf(&(pShmBuf->idx), sizeof(pShmBuf->idx), nvRamId);
      break;
    }
#endif
    default:
      IPC_LOGE("Unknown nvRamId:%d, sensorDev:%d", nvRamId, sensorDev);
      ret = -1;
      goto Exit;
  }

Exit:
  return ret;
}

int NvBufIPCClient::getBufAndReadNoDefault(CAMERA_DATA_TYPE_ENUM nvRamId,
                                           int sensorDev,
                                           void*& p,
                                           int bForceRead) {
  // TODO(MTK): Implementation
  return 0;
}

int NvBufIPCClient::getSensorIdAndModuleId(int32_t sensorType,
                                           int32_t sensoridx,
                                           int32_t& sensorId,
                                           uint32_t& moduleId) {
  IPC_LOGD("[%s] this function not support yet", __func__);
  return 0;
}

int NvBufIPCClient::write(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev) {
  int ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  uint32_t sensorIdx = 0;

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog, "nvRamId:%d, sensorDev:%d", nvRamId, sensorDev);

  cmd = (uint32_t)NVBUF_IPC_CMD_NVBUF_WRITE;

  switch (nvRamId) {
    case CAMERA_NVRAM_DATA_ISP: {
      NvBuf_IspParam* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_ISP;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_IspParam*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_3A: {
      NvBuf_3A* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_3A;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_3A*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_NVRAM_DATA_SHADING: {
      NvBuf_Shading* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_SHADING;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Shading*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_NVRAM_DATA_LENS: {
      NvBuf_Lens* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_LENS;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Lens*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_DATA_AE_PLINETABLE: {
      NvBuf_AePlineTable* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AE_PLINE_TABLE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_AePlineTable*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_NVRAM_DATA_STROBE: {
      NvBuf_Strobe* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_STROBE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Strobe*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_DATA_TSF_TABLE: {
      NvBuf_Tsf* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_TSF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Tsf*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_DATA_PDC_TABLE: {
      NvBuf_BPCI* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_BPCI;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_BPCI*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_FOV: {
      NvBuf_Fov* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FOV;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Fov*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_NVRAM_DATA_FEATURE: {
      NvBuf_Feature* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FEATURE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Feature*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_NVRAM_DATA_GEOMETRY: {
      NvBuf_Geometry* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_GEOMETRY;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Geometry*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_AF: {
      NvBuf_Af* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Af*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_NVRAM_DATA_FLASH_CALIBRATION: {
      NvBuf_Flash* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FLASH;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Flash*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
    case CAMERA_NVRAM_IDX_TBL: {
      NvBuf_Idx* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_IDX;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Idx*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      pShmBuf->bValid = true;
      break;
    }
#endif
    default:
      IPC_LOGE("Unknow nvRamId:%d, sensorDev:%d", nvRamId, sensorDev);
      ret = -1;
      goto Exit;
  }

Exit:
  return ret;
}

int NvBufIPCClient::readDefault(CAMERA_DATA_TYPE_ENUM nvRamId,
                                int sensorDev,
                                void* p) {
  int ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  uint32_t sensorIdx = 0;

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog, "nvRamId:%d, sensorDev:%d, p:%p", nvRamId, sensorDev,
              p);

  cmd = (uint32_t)NVBUF_IPC_CMD_NVBUF_READ_DEFAULT;

  switch (nvRamId) {
    case CAMERA_NVRAM_DATA_ISP: {
      NvBuf_IspParam* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_ISP;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_IspParam*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->ispParam);
      printBuf(&(pShmBuf->ispParam), sizeof(pShmBuf->ispParam), nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_3A: {
      NvBuf_3A* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_3A;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_3A*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->aaa);
      printBuf(&(pShmBuf->aaa), sizeof(pShmBuf->aaa), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_SHADING: {
      NvBuf_Shading* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_SHADING;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Shading*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->shading);
      printBuf(&(pShmBuf->shading), sizeof(pShmBuf->shading), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_LENS: {
      NvBuf_Lens* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_LENS;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Lens*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->lens);
      printBuf(&(pShmBuf->lens), sizeof(pShmBuf->lens), nvRamId);
      break;
    }
    case CAMERA_DATA_AE_PLINETABLE: {
      NvBuf_AePlineTable* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AE_PLINE_TABLE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_AePlineTable*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->plineTable);
      printBuf(&(pShmBuf->plineTable), sizeof(pShmBuf->plineTable), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_STROBE: {
      NvBuf_Strobe* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_STROBE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Strobe*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->strobe);
      printBuf(&(pShmBuf->strobe), sizeof(pShmBuf->strobe), nvRamId);
      break;
    }
    case CAMERA_DATA_TSF_TABLE: {
      NvBuf_Tsf* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_TSF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Tsf*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->tsf);
      printBuf(&(pShmBuf->tsf), sizeof(pShmBuf->tsf), nvRamId);
      break;
    }
    case CAMERA_DATA_PDC_TABLE: {
      NvBuf_BPCI* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_BPCI;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_BPCI*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->bpci);
      printBuf(&(pShmBuf->bpci), sizeof(pShmBuf->bpci), nvRamId);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_FOV: {
      NvBuf_Fov* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FOV;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Fov*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->fov);
      printBuf(&(pShmBuf->fov), sizeof(pShmBuf->fov), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_FEATURE: {
      NvBuf_Feature* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FEATURE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Feature*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->feature);
      printBuf(&(pShmBuf->feature), sizeof(pShmBuf->feature), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_GEOMETRY: {
      NvBuf_Geometry* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_GEOMETRY;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Geometry*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->geometry);
      printBuf(&(pShmBuf->geometry), sizeof(pShmBuf->geometry), nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_AF: {
      NvBuf_Af* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Af*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->af);
      printBuf(&(pShmBuf->af), sizeof(pShmBuf->af), nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_FLASH_CALIBRATION: {
      NvBuf_Flash* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FLASH;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Flash*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->flash);
      printBuf(&(pShmBuf->flash), sizeof(pShmBuf->flash), nvRamId);
      break;
    }
    case CAMERA_NVRAM_IDX_TBL: {
      NvBuf_Idx* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_IDX;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Idx*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);

      p = &(pShmBuf->idx);
      printBuf(&(pShmBuf->idx), sizeof(pShmBuf->idx), nvRamId);
      break;
    }
#endif
    default:
      IPC_LOGE("Unknown nvRamId:%d, sensorDev:%d", nvRamId, sensorDev);
      ret = -1;
      goto Exit;
  }

Exit:
  return ret;
}

int NvBufIPCClient::readDefault(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev) {
  int ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  uint32_t sensorIdx = 0;

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog, "nvRamId:%d, sensorDev:%d", nvRamId, sensorDev);

  cmd = (uint32_t)NVBUF_IPC_CMD_NVBUF_READ_DEFAULT;

  switch (nvRamId) {
    case CAMERA_NVRAM_DATA_ISP: {
      NvBuf_IspParam* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_ISP;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_IspParam*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_3A: {
      NvBuf_3A* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_3A;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_3A*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_NVRAM_DATA_SHADING: {
      NvBuf_Shading* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_SHADING;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Shading*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_NVRAM_DATA_LENS: {
      NvBuf_Lens* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_LENS;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Lens*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_DATA_AE_PLINETABLE: {
      NvBuf_AePlineTable* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AE_PLINE_TABLE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_AePlineTable*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_NVRAM_DATA_STROBE: {
      NvBuf_Strobe* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_STROBE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Strobe*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_DATA_TSF_TABLE: {
      NvBuf_Tsf* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_TSF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Tsf*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_DATA_PDC_TABLE: {
      NvBuf_BPCI* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_BPCI;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_BPCI*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_FOV: {
      NvBuf_Fov* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FOV;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Fov*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_NVRAM_DATA_FEATURE: {
      NvBuf_Feature* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FEATURE;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Feature*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_NVRAM_DATA_GEOMETRY: {
      NvBuf_Geometry* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_GEOMETRY;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Geometry*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_AF: {
      NvBuf_Af* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_AF;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Af*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_NVRAM_DATA_FLASH_CALIBRATION: {
      NvBuf_Flash* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_FLASH;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Flash*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
    case CAMERA_NVRAM_IDX_TBL: {
      NvBuf_Idx* pShmBuf = nullptr;

      shmType = IPC_SHM_NVBUF_IDX;

      ret = getShmInfo(sensorIdx, shmType, shmInfo);
      CheckError((ret != 0), ret,
                 "Can't get shared memory from shm manager, type:%d, ret:%d",
                 shmType, ret);

      pShmBuf = reinterpret_cast<NvBuf_Idx*>(shmInfo.mAddr);
      pShmBuf->instanceIdx = 0;
      pShmBuf->sensorIdx = sensorIdx;
      pShmBuf->sensorDev = sensorDev;
      pShmBuf->nvRamId = nvRamId;

      ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                      IPC_GROUP_NVBUF_GROUP_0);
      CheckError(
          (ret != 0), ret,
          "Failed sending command to the server side., sensorIdx:%d, ret:%d", 0,
          ret);
      break;
    }
#endif
    default:
      IPC_LOGE("Unknow nvRamId:%d, sensorDev:%d", nvRamId, sensorDev);
      ret = -1;
      goto Exit;
  }

Exit:
  return ret;
}

void NvBufIPCClient::printBuf(void* addr, uint32_t size, int ramId) {
#define ELEMENTS_PER_ROW 10
#define MAX_PRINT_SIZE 30

  if (m_DbgLog < 2) {
    return;
  }

  const int sz = (size < MAX_PRINT_SIZE) ? size : MAX_PRINT_SIZE;
  int rows = sz / ELEMENTS_PER_ROW;
  int remain = sz % ELEMENTS_PER_ROW;
  uint8_t* buf = static_cast<uint8_t*>(addr);

  IPC_LOGD("ramId:%d, rows:%d, remain:%d", ramId, rows, remain);
  for (uint32_t i = 0; i < rows; i++) {
    IPC_LOGD("0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x",
             buf[i * ELEMENTS_PER_ROW + 0], buf[i * ELEMENTS_PER_ROW + 1],
             buf[i * ELEMENTS_PER_ROW + 2], buf[i * ELEMENTS_PER_ROW + 3],
             buf[i * ELEMENTS_PER_ROW + 4], buf[i * ELEMENTS_PER_ROW + 5],
             buf[i * ELEMENTS_PER_ROW + 6], buf[i * ELEMENTS_PER_ROW + 7],
             buf[i * ELEMENTS_PER_ROW + 8], buf[i * ELEMENTS_PER_ROW + 9]);
  }
}

}  // namespace ipc
}  // namespace mtk
