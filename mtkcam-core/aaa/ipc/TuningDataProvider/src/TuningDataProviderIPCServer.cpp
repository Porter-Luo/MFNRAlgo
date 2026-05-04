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

#define LOG_TAG "TDPIPCServer"

#include <IPCCommon.h>
#include <TuningDataProviderIPCServer.h>
#include <common/include/Property.h>
#include <string.h>
#include <tuning/TuningDataProvider.h>
#include <map>
#include <memory>

namespace mtk {
namespace ipc {

#define TDP_FEATURE_NAME "TDP_IPC_SERVER"

#define __ULOG_MODULE_ID NSCam::ipc::wrapper::__ULOG_MODULE_ID

static std::map<TDPMapKey, std::unique_ptr<ITuningDataProviderServerAdapter>>
    g_multiton;

ITuningDataProviderServerAdapter* TuningDataProviderIPCServer::getInstance(
    size_t sensor_dev_id,
    size_t sensor_index,
    uint64_t user_id) {
  IPC_LOGD("Get instance, sensorIdx:%d, sensorDev:%d, userId:%u", sensor_index,
           sensor_dev_id, user_id);
  TDPMapKey key(sensor_index, user_id);

  auto iter = g_multiton.find(key);
  if (iter != g_multiton.end()) {
    return iter->second.get();
  } else {
    g_multiton[key] = std::make_unique<TuningDataProviderIPCServer>(
        sensor_index, sensor_dev_id, user_id);
    return g_multiton[key].get();
  }
}

int32_t TuningDataProviderIPCServer::destroyInstance(
    const int32_t sensorOpenIndex,
    const int32_t sensorOpenDev,
    const uint64_t userId) {
  // TODO(MTK) : implement

  return 0;
}

TuningDataProviderIPCServer::TuningDataProviderIPCServer(
    const int32_t sensorIdx,
    const int32_t sensorDev,
    const uint64_t userId)
    : m_bInited(false),
      m_i4SensorIdx(sensorIdx),
      m_i4SensorDev(sensorDev),
      m_UserId(userId),
      m_pShmMgr(nullptr),
      m_pTDP(nullptr),
      m_DbgLog(0),
      m_DbgLogExeTime(0) {}

TuningDataProviderIPCServer::~TuningDataProviderIPCServer() {}

int32_t TuningDataProviderIPCServer::init(IIPCCmdDispatcher* pDispatcher) {
  int32_t ret;

  GET_PROP(IPC_TDP_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  GET_PROP(IPC_TDP_DEBUG_EXETIME_PROPERTY, m_DbgLogExeTime, 0);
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
      IPC_USER::IPC_USER_TDP, 0,
      std::bind(&TuningDataProviderIPCServer::cmdHandler, this,
                std::placeholders::_1, std::placeholders::_2,
                std::placeholders::_3));
  if (ret != 0) {
    IPC_LOGE("Unable to register cmd handler to IPC server");
    return -1;
  }

  m_bInited = true;
  IPC_LOGD_IF(m_DbgLog, "--");

  return 0;
}

int32_t TuningDataProviderIPCServer::createTuningDataProivder() {
  m_pTDP = mtk::isphal::v1::ITuningDataProvider::createInstance(
      m_i4SensorIdx, m_i4SensorDev, m_UserId);
  CheckError((m_pTDP == nullptr), -1,
             "Unable to get the ITuningDataProvider instance");

  return 0;
}

int32_t TuningDataProviderIPCServer::getVersion(void* addr, uint32_t size) {
  int32_t ret = 0;
  mtk::isphal::v1::ITuningDataProvider::Version version;
  TDP_GetVersion* shmBuf = reinterpret_cast<TDP_GetVersion*>(addr);

  CheckError((shmBuf == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] ++", shmBuf->sensorDev,
              shmBuf->sensorIdx, shmBuf->userId);

  if (!m_pTDP) {
    createTuningDataProivder();
  }

  version = m_pTDP->getVersion();
  shmBuf->version = version;

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] version:%d --",
              shmBuf->sensorDev, shmBuf->sensorIdx, shmBuf->userId, version);

  return ret;
}

int32_t TuningDataProviderIPCServer::readDataForFeature1(void* addr,
                                                         uint32_t size) {
  int32_t ret = 0;
  bool res = false;
  void* buf = nullptr;
  int data_size;
  NSIspTuning::EModuleDB_T atms_module;
  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry_with_sys_info;
  int32_t bufHandle = 0;
  TDP_ReadDataForFeature1* shmBuf =
      reinterpret_cast<TDP_ReadDataForFeature1*>(addr);
  ShmMemInfo shmInfoBuf;

  CheckError((shmBuf == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  shmBuf->copyFromClient(bufHandle, data_size, atms_module, qry_with_sys_info);

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] buf handle:%d, size:%d, ++",
              shmBuf->sensorDev, shmBuf->sensorIdx, shmBuf->userId, bufHandle,
              data_size);

  if (!m_pTDP) {
    createTuningDataProivder();
  }

  // buf
  if (shmBuf->data_size > 0 && bufHandle > 0) {
    ret = m_pShmMgr->getShmInfo(shmBuf->buf.getHandle(), shmInfoBuf);
    if (ret != 0) {
      IPC_LOGE("unable to get buf shared memory, handle:%d",
               shmBuf->buf.getHandle());
      ret = -1;
      goto Exit;
    }

    buf = static_cast<void*>(shmInfoBuf.mAddr);
  } else {
    IPC_LOGE("[%d, %d, %" PRIu64 "], invalid buffer, handle:%d, size:%d",
             shmBuf->sensorDev, shmBuf->sensorIdx, shmBuf->userId, bufHandle,
             data_size);
  }

  if (buf != nullptr) {
    IPC_LOGD_IF(m_DbgLog,
                "[%d, %d, %" PRIu64
                "] buf:%p, data_size:%d, atms_module:%d, qry(%d,%d,%d)",
                shmBuf->sensorDev, shmBuf->sensorIdx, shmBuf->userId, buf,
                data_size, atms_module,
                qry_with_sys_info.mapping_info.eSensorMode,
                qry_with_sys_info.mapping_info.eFeature,
                qry_with_sys_info.mapping_info.eStage);
    res = m_pTDP->readDataForFeature(buf, data_size, atms_module,
                                     qry_with_sys_info);
    CheckError((res == false), -1,
               "TDP (Server) readDataForFeature1() failed, res:%d", res);

    printReadDataForFeature1Output(buf, data_size);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] --", shmBuf->sensorDev,
              shmBuf->sensorIdx, shmBuf->userId);

  return ret;
}

int32_t TuningDataProviderIPCServer::readDataForFeature2(void* addr,
                                                         uint32_t size) {
  int32_t ret = 0;
  bool res = false;
  void* buf = nullptr;
  int data_size;
  NSIspTuning::EModuleDB_T atms_module;
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 qry;
  int32_t bufHandle = 0;
  TDP_ReadDataForFeature2* shmBuf =
      reinterpret_cast<TDP_ReadDataForFeature2*>(addr);
  ShmMemInfo shmInfoBuf;

  CheckError((shmBuf == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  shmBuf->copyFromClient(bufHandle, data_size, atms_module, qry);

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] buf handle:%d, size:%d, ++",
              shmBuf->sensorDev, shmBuf->sensorIdx, shmBuf->userId, bufHandle,
              data_size);

  if (!m_pTDP) {
    createTuningDataProivder();
  }

  // buf
  if (shmBuf->data_size > 0 && bufHandle > 0) {
    ret = m_pShmMgr->getShmInfo(shmBuf->buf.getHandle(), shmInfoBuf);
    if (ret != 0) {
      IPC_LOGE("unable to get buf shared memory, handle:%d",
               shmBuf->buf.getHandle());
      ret = -1;
      goto Exit;
    }

    buf = static_cast<void*>(shmInfoBuf.mAddr);
  } else {
    IPC_LOGE("[%d, %d, %" PRIu64 "], invalid buffer, handle:%d, size:%d",
             shmBuf->sensorDev, shmBuf->sensorIdx, shmBuf->userId, bufHandle,
             data_size);
  }

  if (buf != nullptr) {
    IPC_LOGD_IF(m_DbgLog,
                "[%d, %d, %" PRIu64
                "] buf:%p, data_size:%d, atms_module:%d, qry(%d,%d,%d)",
                shmBuf->sensorDev, shmBuf->sensorIdx, shmBuf->userId, buf,
                data_size, atms_module, qry.eSensorMode, qry.eFeature,
                qry.eStage);
    res = m_pTDP->readDataForFeature(buf, data_size, atms_module, qry);
    CheckError((res == false), -1,
               "TDP (Server) readDataForFeature2() failed, res:%d", res);

    printReadDataForFeature2Output(buf, data_size);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] --", shmBuf->sensorDev,
              shmBuf->sensorIdx, shmBuf->userId);

  return ret;
}

int32_t TuningDataProviderIPCServer::getLatestMappingInfo1(void* addr,
                                                           uint32_t size) {
  TDP_GetLatestMappingInfo1* shmBuf =
      reinterpret_cast<TDP_GetLatestMappingInfo1*>(addr);

  CheckError((shmBuf == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] ++", shmBuf->sensorDev,
              shmBuf->sensorIdx, shmBuf->userId);

  m_pTDP->getLatestMappingInfo(shmBuf->output);
  printGetLatestMappingInfo1Output(shmBuf->output);

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] --", shmBuf->sensorDev,
              shmBuf->sensorIdx, shmBuf->userId);

  return 0;
}

int32_t TuningDataProviderIPCServer::getLatestMappingInfo2(void* addr,
                                                           uint32_t size) {
  TDP_GetLatestMappingInfo2* shmBuf =
      reinterpret_cast<TDP_GetLatestMappingInfo2*>(addr);

  CheckError((shmBuf == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] ++", shmBuf->sensorDev,
              shmBuf->sensorIdx, shmBuf->userId);

  m_pTDP->getLatestMappingInfo(shmBuf->output);
  printGetLatestMappingInfo2Output(shmBuf->output);

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] --", shmBuf->sensorDev,
              shmBuf->sensorIdx, shmBuf->userId);

  return 0;
}

void TuningDataProviderIPCServer::printReadDataForFeature1Output(
    void* p_out,
    int data_size) {
#define PRINT_SIZE 10

  uint8_t* buf = static_cast<uint8_t*>(p_out);

  if (m_DbgLog < 2) {
    return;
  }

  if (p_out == nullptr || PRINT_SIZE > data_size) {
    IPC_LOGE(
        "Unable to print buffer content for readDataForFeature1, "
        "p_out:%p, data_size:%d",
        p_out, data_size);
    return;
  }

  IPC_LOGD("buf data for feature1:");
  IPC_LOGD("0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x", buf[0], buf[1],
           buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8], buf[9]);
}

void TuningDataProviderIPCServer::printReadDataForFeature2Output(
    void* p_out,
    int data_size) {
#define PRINT_SIZE 10

  uint8_t* buf = static_cast<uint8_t*>(p_out);

  if (m_DbgLog < 2) {
    return;
  }

  if (p_out == nullptr || PRINT_SIZE > data_size) {
    IPC_LOGE(
        "Unable to print buffer content for readDataForFeature1, "
        "p_out:%p, data_size:%d",
        p_out, data_size);
    return;
  }

  IPC_LOGD("buf data for feature2:");
  IPC_LOGD("0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x", buf[0], buf[1],
           buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8], buf[9]);
}

void TuningDataProviderIPCServer::printGetLatestMappingInfo1Output(
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& output) {
  if (m_DbgLog < 2) {
    return;
  }

  IPC_LOGD("output");
  IPC_LOGD(
      "eProject:%d, eAction:%d, eSensorMode:%d, eFlash:%d, "
      "eYUVSize:%d, eFeature:%d, eCustom:%d, eStage:%d",
      output.eProject, output.eAction, output.eSensorMode, output.eFlash,
      output.eYUVSize, output.eFeature, output.eCustom, output.eStage);
}

void TuningDataProviderIPCServer::printGetLatestMappingInfo2Output(
    NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output) {
  if (m_DbgLog < 2) {
    return;
  }
  IPC_LOGD("output, mapping_info:");
  IPC_LOGD(
      "eProject:%d, eAction:%d, eSensorMode:%d, eFlash:%d, "
      "eYUVSize:%d, eFeature:%d, eCustom:%d, eStage:%d",
      output.mapping_info.eProject, output.mapping_info.eAction,
      output.mapping_info.eSensorMode, output.mapping_info.eFlash,
      output.mapping_info.eYUVSize, output.mapping_info.eFeature,
      output.mapping_info.eCustom, output.mapping_info.eStage);

  IPC_LOGD(
      "output, i4Iso:%d, i4RealLightValue_x10:%d, "
      "cct:%d, i4ZoomRatio_x100:%d",
      output.i4Iso, output.i4RealLightValue_x10, output.cct,
      output.i4ZoomRatio_x100);
}

int32_t TuningDataProviderIPCServer::cmdHandler(uint32_t cmd,
                                                void* addr,
                                                uint32_t size) {
  int32_t ret = 0;
  TDP_IPC_CMD _cmd = (TDP_IPC_CMD)cmd;

  switch (_cmd) {
    case TDP_IPC_CMD_GET_VERSION: {
      ret = getVersion(addr, size);
      break;
    }

    case TDP_IPC_CMD_READ_DATA_FOR_FEATURE_1: {
      ret = readDataForFeature1(addr, size);
      break;
    }

    case TDP_IPC_CMD_READ_DATA_FOR_FEATURE_2: {
      ret = readDataForFeature2(addr, size);
      break;
    }

    case TDP_IPC_CMD_GET_LATEST_MAPPING_INFO_1: {
      ret = getLatestMappingInfo1(addr, size);
      break;
    }

    case TDP_IPC_CMD_GET_LATEST_MAPPING_INFO_2: {
      ret = getLatestMappingInfo2(addr, size);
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

extern "C" IIPCServerAdapterBase* getInstance(const int32_t sensorOpenIndex,
                                              const int32_t sensorOpenDev,
                                              const uint64_t userId) {
  return TuningDataProviderIPCServer::getInstance(sensorOpenDev,
                                                  sensorOpenIndex, userId);
}

extern "C" int32_t destroyInstance(const int32_t sensorOpenIndex,
                                   const int32_t sensorOpenDev,
                                   const uint64_t userId) {
  return TuningDataProviderIPCServer::destroyInstance(sensorOpenIndex,
                                                      sensorOpenDev, userId);
}

extern "C" char* getFeatureName() {
  return TDP_FEATURE_NAME;
}

}  // namespace ipc
}  // namespace mtk
