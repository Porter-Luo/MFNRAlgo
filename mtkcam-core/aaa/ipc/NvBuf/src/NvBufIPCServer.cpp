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

#define LOG_TAG "NvBufIPCServer"

#include <INvBufUtil.h>
#include <IPCCommon.h>
#include <NvBufIPCServer.h>
#include <common/include/Property.h>
#include <string.h>

namespace mtk {
namespace ipc {

#define NVBUF_FEATURE_NAME "NVBUF_IPC_SERVER"

#define __ULOG_MODULE_ID NSCam::ipc::wrapper::__ULOG_MODULE_ID

INvBufServerAdapter* NvBufIPCServer::getInstance(const int32_t sensorIdx) {
  static NvBufIPCServer instance;
  return &instance;
}

int32_t NvBufIPCServer::destroyInstance(const int32_t sensorIdx) {
  // TODO(MTK) : implement

  return 0;
}

NvBufIPCServer::NvBufIPCServer()
    : m_bInited(false),
      m_pShmMgr(nullptr),
      m_pNvBufUtil(nullptr),
      m_DbgLog(0),
      m_DbgLogExeTime(0) {}

NvBufIPCServer::~NvBufIPCServer() {}

int32_t NvBufIPCServer::init(IIPCCmdDispatcher* pDispatcher) {
  int32_t ret;

  GET_PROP(IPC_NVBUF_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  GET_PROP(IPC_NVBUF_DEBUG_EXETIME_PROPERTY, m_DbgLogExeTime, 0);
  IPC_LOGD("m_DbgLog:%d, m_DbgLogExeTime:%d", m_DbgLog, m_DbgLogExeTime);

  if (m_bInited) {
    return 0;
  }

  IPC_LOGD_IF(m_DbgLog, "++");

  m_pShmMgr = IPCServerShmMgr::getInstance();
  if (m_pShmMgr == nullptr) {
    IPC_LOGE("Unable to get the shared memory manager on server side.");
    return -1;
  }

  ret = pDispatcher->registerHandler(
      IPC_USER::IPC_USER_NVBUF, 0,
      std::bind(&NvBufIPCServer::cmdHandler, this, std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3));
  if (ret != 0) {
    IPC_LOGE("Unable to register cmd handler to IPC server");
    return -1;
  }

  m_pNvBufUtil = INvBufUtil::getInstance();
  CheckError((m_pNvBufUtil == nullptr), -1,
             "Unable to get the INvBufUtil instance");

  m_bInited = true;
  IPC_LOGD_IF(m_DbgLog, "--");

  return 0;
}

int32_t NvBufIPCServer::initSensorInfo(void* addr, uint32_t size) {
  int32_t ret = 0;
  NVRAM_SENSOR_IDX_INFO input;
  NvBuf_InitSensorInfo* shmBuf = reinterpret_cast<NvBuf_InitSensorInfo*>(addr);

  IPC_LOGD(
      "++, sensorDev:%d, sensorIdx:%d, sensorId:%x, facing:%u, moduleId:%u, "
      "name:%s",
      shmBuf->sensorDev, shmBuf->sensorIdx, shmBuf->sensorInfo.sensorId,
      shmBuf->sensorInfo.facing, shmBuf->sensorInfo.moduleId,
      shmBuf->sensorInfo.sensorName);

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  shmBuf->sensorInfo.copyTo(input);

  NvBufUtil::initSensorInfo(shmBuf->sensorIdx, input);

  IPC_LOGD("--");

  return ret;
}

int32_t NvBufIPCServer::getBuf(void* addr, uint32_t size) {
  int32_t ret;
  NvBufShmBase* shmBase = reinterpret_cast<NvBufShmBase*>(addr);

  // TODO(MTK): Implementation
  return 0;
}

int32_t NvBufIPCServer::getBufAndRead(void* addr, uint32_t size) {
  int32_t ret = 0;
  void* nvBuf = NULL;
  NvBufShmBase* shmBase = reinterpret_cast<NvBufShmBase*>(addr);

  IPC_LOGD_IF(m_DbgLog, "++, nvRamId:%d, sensorDev:%d, bForceRead:%d",
              shmBase->nvRamId, shmBase->sensorDev, shmBase->bForceRead);

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  switch (shmBase->nvRamId) {
    case CAMERA_NVRAM_DATA_ISP: {
      NvBuf_IspParam* shmBuf = reinterpret_cast<NvBuf_IspParam*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->ispParam), nvBuf, sizeof(shmBuf->ispParam));
      printBuf(&(shmBuf->ispParam), sizeof(shmBuf->ispParam), shmBase->nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_3A: {
      NvBuf_3A* shmBuf = reinterpret_cast<NvBuf_3A*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->aaa), nvBuf, sizeof(shmBuf->aaa));
      printBuf(&(shmBuf->aaa), sizeof(shmBuf->aaa), shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_SHADING: {
      NvBuf_Shading* shmBuf = reinterpret_cast<NvBuf_Shading*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->shading), nvBuf, sizeof(shmBuf->shading));
      printBuf(&(shmBuf->shading), sizeof(shmBuf->shading), shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_LENS: {
      NvBuf_Lens* shmBuf = reinterpret_cast<NvBuf_Lens*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->lens), nvBuf, sizeof(shmBuf->lens));
      printBuf(&(shmBuf->lens), sizeof(shmBuf->lens), shmBase->nvRamId);
      break;
    }
    case CAMERA_DATA_AE_PLINETABLE: {
      NvBuf_AePlineTable* shmBuf = reinterpret_cast<NvBuf_AePlineTable*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->plineTable), nvBuf, sizeof(shmBuf->plineTable));
      printBuf(&(shmBuf->plineTable), sizeof(shmBuf->plineTable),
               shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_STROBE: {
      NvBuf_Strobe* shmBuf = reinterpret_cast<NvBuf_Strobe*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->strobe), nvBuf, sizeof(shmBuf->strobe));
      printBuf(&(shmBuf->strobe), sizeof(shmBuf->strobe), shmBase->nvRamId);
      break;
    }
    case CAMERA_DATA_TSF_TABLE: {
      NvBuf_Tsf* shmBuf = reinterpret_cast<NvBuf_Tsf*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->tsf), nvBuf, sizeof(shmBuf->tsf));
      printBuf(&(shmBuf->tsf), sizeof(shmBuf->tsf), shmBase->nvRamId);
      break;
    }
    case CAMERA_DATA_PDC_TABLE: {
      NvBuf_BPCI* shmBuf = reinterpret_cast<NvBuf_BPCI*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->bpci), nvBuf, sizeof(shmBuf->bpci));
      printBuf(&(shmBuf->bpci), sizeof(shmBuf->bpci), shmBase->nvRamId);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_GEOMETRY: {
      NvBuf_Geometry* shmBuf = reinterpret_cast<NvBuf_Geometry*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->geometry), nvBuf, sizeof(shmBuf->geometry));
      printBuf(&(shmBuf->geometry), sizeof(shmBuf->geometry), shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_FOV: {
      NvBuf_Fov* shmBuf = reinterpret_cast<NvBuf_Fov*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->fov), nvBuf, sizeof(shmBuf->fov));
      printBuf(&(shmBuf->fov), sizeof(shmBuf->fov), shmBase->nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_IDX_TBL: {
      NvBuf_Idx* shmBuf = reinterpret_cast<NvBuf_Idx*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->idx), nvBuf, sizeof(shmBuf->idx));
      printBuf(&(shmBuf->idx), sizeof(shmBuf->idx), shmBase->nvRamId);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_FEATURE: {
      NvBuf_Feature* shmBuf = reinterpret_cast<NvBuf_Feature*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->feature), nvBuf, sizeof(shmBuf->feature));
      printBuf(&(shmBuf->feature), sizeof(shmBuf->feature), shmBase->nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_AF: {
      NvBuf_Af* shmBuf = reinterpret_cast<NvBuf_Af*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->af), nvBuf, sizeof(shmBuf->af));
      printBuf(&(shmBuf->af), sizeof(shmBuf->af), shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_FLASH_CALIBRATION: {
      NvBuf_Flash* shmBuf = reinterpret_cast<NvBuf_Flash*>(addr);
      ret = m_pNvBufUtil->getBufAndRead(shmBuf->nvRamId, shmBuf->sensorDev,
                                        nvBuf, shmBuf->bForceRead);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->flash), nvBuf, sizeof(shmBuf->flash));
      printBuf(&(shmBuf->flash), sizeof(shmBuf->flash), shmBase->nvRamId);
      break;
    }
#endif
    default: {
      IPC_LOGE("Unknown nvRamId:%d", shmBase->nvRamId);
      ret = -1;
      goto Exit;
    }
  }

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");
  return ret;
}

int32_t NvBufIPCServer::getBufAndReadNoDefault(void* addr, uint32_t size) {
  // TODO(MTK): Implementation
  return 0;
}

int32_t NvBufIPCServer::getSensorIdAndModuleId(void* addr, uint32_t size) {
  // TODO(MTK): Implementation
  return 0;
}

int32_t NvBufIPCServer::write(void* addr, uint32_t size) {
  int32_t ret = 0;
  void* nvBuf = nullptr;
  void* shmNvBuf = nullptr;
  uint32_t shmNvBufSize = 0;
  NvBufShmBase* shmBase = reinterpret_cast<NvBufShmBase*>(addr);

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  ret = m_pNvBufUtil->getBuf(shmBase->nvRamId, shmBase->sensorDev, nvBuf);
  CheckError((ret != 0), -1, "Failed to get NVRAM Buf, ret:%d", ret);

  switch (shmBase->nvRamId) {
    case CAMERA_NVRAM_DATA_ISP: {
      NvBuf_IspParam* shmBuf = reinterpret_cast<NvBuf_IspParam*>(addr);
      shmNvBuf = &(shmBuf->ispParam);
      shmNvBufSize = sizeof(shmBuf->ispParam);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_3A: {
      NvBuf_3A* shmBuf = reinterpret_cast<NvBuf_3A*>(addr);
      shmNvBuf = &(shmBuf->aaa);
      shmNvBufSize = sizeof(shmBuf->aaa);
      break;
    }
    case CAMERA_NVRAM_DATA_SHADING: {
      NvBuf_Shading* shmBuf = reinterpret_cast<NvBuf_Shading*>(addr);
      shmNvBuf = &(shmBuf->shading);
      shmNvBufSize = sizeof(shmBuf->shading);
      break;
    }
    case CAMERA_NVRAM_DATA_LENS: {
      NvBuf_Lens* shmBuf = reinterpret_cast<NvBuf_Lens*>(addr);
      shmNvBuf = &(shmBuf->lens);
      shmNvBufSize = sizeof(shmBuf->lens);
      break;
    }
    case CAMERA_DATA_AE_PLINETABLE: {
      NvBuf_AePlineTable* shmBuf = reinterpret_cast<NvBuf_AePlineTable*>(addr);
      shmNvBuf = &(shmBuf->plineTable);
      shmNvBufSize = sizeof(shmBuf->plineTable);
      break;
    }
    case CAMERA_NVRAM_DATA_STROBE: {
      NvBuf_Strobe* shmBuf = reinterpret_cast<NvBuf_Strobe*>(addr);
      shmNvBuf = &(shmBuf->strobe);
      shmNvBufSize = sizeof(shmBuf->strobe);
      break;
    }
    case CAMERA_DATA_TSF_TABLE: {
      NvBuf_Tsf* shmBuf = reinterpret_cast<NvBuf_Tsf*>(addr);
      shmNvBuf = &(shmBuf->tsf);
      shmNvBufSize = sizeof(shmBuf->tsf);
      break;
    }
    case CAMERA_DATA_PDC_TABLE: {
      NvBuf_BPCI* shmBuf = reinterpret_cast<NvBuf_BPCI*>(addr);
      shmNvBuf = &(shmBuf->bpci);
      shmNvBufSize = sizeof(shmBuf->bpci);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_GEOMETRY: {
      NvBuf_Geometry* shmBuf = reinterpret_cast<NvBuf_Geometry*>(addr);
      shmNvBuf = &(shmBuf->geometry);
      shmNvBufSize = sizeof(shmBuf->geometry);
      break;
    }
    case CAMERA_NVRAM_DATA_FOV: {
      NvBuf_Fov* shmBuf = reinterpret_cast<NvBuf_Fov*>(addr);
      shmNvBuf = &(shmBuf->fov);
      shmNvBufSize = sizeof(shmBuf->fov);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_IDX_TBL: {
      NvBuf_Idx* shmBuf = reinterpret_cast<NvBuf_Idx*>(addr);
      shmNvBuf = &(shmBuf->idx);
      shmNvBufSize = sizeof(shmBuf->idx);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_FEATURE: {
      NvBuf_Feature* shmBuf = reinterpret_cast<NvBuf_Feature*>(addr);
      shmNvBuf = &(shmBuf->feature);
      shmNvBufSize = sizeof(shmBuf->feature);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_AF: {
      NvBuf_Af* shmBuf = reinterpret_cast<NvBuf_Af*>(addr);
      shmNvBuf = &(shmBuf->af);
      shmNvBufSize = sizeof(shmBuf->af);
      break;
    }
    case CAMERA_NVRAM_DATA_FLASH_CALIBRATION: {
      NvBuf_Flash* shmBuf = reinterpret_cast<NvBuf_Flash*>(addr);
      shmNvBuf = &(shmBuf->flash);
      shmNvBufSize = sizeof(shmBuf->flash);
      break;
    }
#endif
    default: {
      IPC_LOGE("Unknown nvRamId:%d, sensorDev:%d", shmBase->nvRamId,
               shmBase->sensorDev);
      ret = -1;
      goto Exit;
    }
  }

  memcpy(nvBuf, shmNvBuf, shmNvBufSize);

  ret = m_pNvBufUtil->write(shmBase->nvRamId, shmBase->sensorIdx);
  CheckError((ret != 0), -1, "Failed to write, ret:%d", ret);

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");
  return ret;
}

int32_t NvBufIPCServer::readDefault(void* addr, uint32_t size) {
  int32_t ret;
  void* nvBuf = nullptr;
  NvBufShmBase* shmBase = reinterpret_cast<NvBufShmBase*>(addr);

  IPC_LOGD_IF(m_DbgLog, "++, nvRamId:%d, sensorDev:%d, bForceRead:%d",
              shmBase->nvRamId, shmBase->sensorDev, shmBase->bForceRead);

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  switch (shmBase->nvRamId) {
    case CAMERA_NVRAM_DATA_ISP: {
      NvBuf_IspParam* shmBuf = reinterpret_cast<NvBuf_IspParam*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->ispParam)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->ispParam), nvBuf, sizeof(shmBuf->ispParam));
      printBuf(&(shmBuf->ispParam), sizeof(shmBuf->ispParam), shmBase->nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_3A: {
      NvBuf_3A* shmBuf = reinterpret_cast<NvBuf_3A*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->aaa)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->aaa), nvBuf, sizeof(shmBuf->aaa));
      printBuf(&(shmBuf->aaa), sizeof(shmBuf->aaa), shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_SHADING: {
      NvBuf_Shading* shmBuf = reinterpret_cast<NvBuf_Shading*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->shading)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->shading), nvBuf, sizeof(shmBuf->shading));
      printBuf(&(shmBuf->shading), sizeof(shmBuf->shading), shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_LENS: {
      NvBuf_Lens* shmBuf = reinterpret_cast<NvBuf_Lens*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->lens)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->lens), nvBuf, sizeof(shmBuf->lens));
      printBuf(&(shmBuf->lens), sizeof(shmBuf->lens), shmBase->nvRamId);
      break;
    }
    case CAMERA_DATA_AE_PLINETABLE: {
      NvBuf_AePlineTable* shmBuf = reinterpret_cast<NvBuf_AePlineTable*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->plineTable)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->plineTable), nvBuf, sizeof(shmBuf->plineTable));
      printBuf(&(shmBuf->plineTable), sizeof(shmBuf->plineTable),
               shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_STROBE: {
      NvBuf_Strobe* shmBuf = reinterpret_cast<NvBuf_Strobe*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->strobe)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->strobe), nvBuf, sizeof(shmBuf->strobe));
      printBuf(&(shmBuf->strobe), sizeof(shmBuf->strobe), shmBase->nvRamId);
      break;
    }
    case CAMERA_DATA_TSF_TABLE: {
      NvBuf_Tsf* shmBuf = reinterpret_cast<NvBuf_Tsf*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->tsf)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->tsf), nvBuf, sizeof(shmBuf->tsf));
      printBuf(&(shmBuf->tsf), sizeof(shmBuf->tsf), shmBase->nvRamId);
      break;
    }
    case CAMERA_DATA_PDC_TABLE: {
      NvBuf_BPCI* shmBuf = reinterpret_cast<NvBuf_BPCI*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->bpci)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->bpci), nvBuf, sizeof(shmBuf->bpci));
      printBuf(&(shmBuf->bpci), sizeof(shmBuf->bpci), shmBase->nvRamId);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_GEOMETRY: {
      NvBuf_Geometry* shmBuf = reinterpret_cast<NvBuf_Geometry*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->geometry)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->geometry), nvBuf, sizeof(shmBuf->geometry));
      printBuf(&(shmBuf->geometry), sizeof(shmBuf->geometry), shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_FOV: {
      NvBuf_Fov* shmBuf = reinterpret_cast<NvBuf_Fov*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->fov)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->fov), nvBuf, sizeof(shmBuf->fov));
      printBuf(&(shmBuf->fov), sizeof(shmBuf->fov), shmBase->nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_IDX_TBL: {
      NvBuf_Idx* shmBuf = reinterpret_cast<NvBuf_Idx*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->idx)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->idx), nvBuf, sizeof(shmBuf->idx));
      printBuf(&(shmBuf->idx), sizeof(shmBuf->idx), shmBase->nvRamId);
      break;
    }
#endif
    case CAMERA_NVRAM_DATA_FEATURE: {
      NvBuf_Feature* shmBuf = reinterpret_cast<NvBuf_Feature*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->feature)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->feature), nvBuf, sizeof(shmBuf->feature));
      printBuf(&(shmBuf->feature), sizeof(shmBuf->feature), shmBase->nvRamId);
      break;
    }
#if !defined(ISP_HAL_MT6983) && !defined(ISP_HAL_MT6879) && \
    !defined(ISP_HAL_MT6895) && !defined(ISP_HAL_MT6985) && \
    !defined(ISP_HAL_MT6886) && !defined(ISP_HAL_MT6897) && \
    !defined(ISP_HAL_MT6989) && !defined(ISP_HAL_MT6878)
    case CAMERA_NVRAM_DATA_AF: {
      NvBuf_Af* shmBuf = reinterpret_cast<NvBuf_Af*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->af)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->af), nvBuf, sizeof(shmBuf->af));
      printBuf(&(shmBuf->af), sizeof(shmBuf->af), shmBase->nvRamId);
      break;
    }
    case CAMERA_NVRAM_DATA_FLASH_CALIBRATION: {
      NvBuf_Flash* shmBuf = reinterpret_cast<NvBuf_Flash*>(addr);
      nvBuf = reinterpret_cast<void*>(malloc(sizeof(shmBuf->flash)));
      CheckError((nvBuf == nullptr), -1,
                 "Failed to allocate buffer, nvRamId:%d", shmBase->nvRamId);
      ret =
          m_pNvBufUtil->readDefault(shmBuf->nvRamId, shmBuf->sensorDev, nvBuf);
      CheckError((ret != 0), -1, "Failed to call getBufAndRead, ret:%d", ret);
      memcpy(&(shmBuf->flash), nvBuf, sizeof(shmBuf->flash));
      printBuf(&(shmBuf->flash), sizeof(shmBuf->flash), shmBase->nvRamId);
      break;
    }
#endif
    default: {
      IPC_LOGE("Unknown nvRamId:%d, sensorDev:%d", shmBase->nvRamId,
               shmBase->sensorDev);
      ret = -1;
      goto Exit;
    }
  }

Exit:

  if (nvBuf != nullptr) {
    free(nvBuf);
  }

  IPC_LOGD_IF(m_DbgLog, "--");
  return 0;
}

int32_t NvBufIPCServer::cmdHandler(uint32_t cmd, void* addr, uint32_t size) {
  int32_t ret = 0;
  NVBUF_IPC_CMD _cmd = (NVBUF_IPC_CMD)cmd;

  switch (_cmd) {
    case NVBUF_IPC_CMD_NVBUF_GET_BUF: {
      // No implementation
      break;
    }

    case NVBUF_IPC_CMD_NVBUF_INIT_SENSOR_INFO: {
      ret = initSensorInfo(addr, size);
      break;
    }

    case NVBUF_IPC_CMD_NVBUF_GET_BUF_AND_READ: {
      ret = getBufAndRead(addr, size);
      break;
    }

    case NVBUF_IPC_CMD_NVBUF_READ_DEFAULT: {
      ret = readDefault(addr, size);
      break;
    }

    default: {
      IPC_LOGE("No IPC cmd:%d supported", cmd);
      break;
    }
  }

Exit:
  return ret;
}

void NvBufIPCServer::printBuf(void* addr, uint32_t size, int ramId) {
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

extern "C" IIPCServerAdapterBase* getInstance(const int32_t sensorOpenIndex,
                                              const int32_t sensorOpenDev,
                                              const uint64_t userId) {
  return NvBufIPCServer::getInstance(sensorOpenIndex);
}

extern "C" int32_t destroyInstance(const int32_t sensorOpenIndex,
                                   const int32_t sensorOpenDev,
                                   const uint64_t userId) {
  return NvBufIPCServer::destroyInstance(sensorOpenIndex);
}

extern "C" char* getFeatureName() {
  return NVBUF_FEATURE_NAME;
}

}  // namespace ipc
}  // namespace mtk
