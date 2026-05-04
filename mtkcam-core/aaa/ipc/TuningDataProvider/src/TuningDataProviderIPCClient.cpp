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
#define LOG_TAG "TDPIPCClient"

#include <IPCClientFactory.h>
#include <IPCCommon.h>
#include <TuningDataProviderIPCClient.h>
#include <TuningDataProviderParam.h>
#include <common/include/Property.h>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace mtk {
namespace ipc {

#define __ULOG_MODULE_ID NSCam::ipc::wrapper::__ULOG_MODULE_ID

template <typename T>
struct INST_FOR_DP_T {
  std::once_flag onceFlag;
  std::weak_ptr<T> instance;
};

#define MY_INST_DP_IMP INST_FOR_DP_T<TuningDataProviderIPCClient>
#define SENSOR_IDX_MAX 20
static std::array<MY_INST_DP_IMP, SENSOR_IDX_MAX> gMultitonDataProvider;
static std::mutex g_multiton_lock_dp;

/*
 * Shared Memory Definition
 */
static ShmMemAlloc gIPCClientShmMap[] = {
    {"/mtkTDPCreate", IPC_SHM_TDP_TYPE::IPC_SHM_TDP_CREATE, sizeof(TDP_Create)},
    {"/mtkTDPReadDataForFeature1",
     IPC_SHM_TDP_TYPE::IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_1,
     sizeof(TDP_ReadDataForFeature1)},
    {"/mtkTDPReadDataForFeature2",
     IPC_SHM_TDP_TYPE::IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_2,
     sizeof(TDP_ReadDataForFeature2)},
    {"/mtkTDPGetLatestMappingInfo1",
     IPC_SHM_TDP_TYPE::IPC_SHM_TDP_GET_LATEST_MAPPING_INFO_1,
     sizeof(TDP_GetLatestMappingInfo1)},
    {"/mtkTDPGetLatestMappingInfo2",
     IPC_SHM_TDP_TYPE::IPC_SHM_TDP_GET_LATEST_MAPPING_INFO_2,
     sizeof(TDP_GetLatestMappingInfo2)},
};

std::shared_ptr<mtk::isphal::v1::ITuningDataProvider>
TuningDataProviderIPCClient::createInstance(size_t sensor_index,
                                            size_t sensor_dev_id,
                                            uint64_t user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock_dp);

  std::shared_ptr<TuningDataProviderIPCClient> singleton =
      gMultitonDataProvider[sensor_index].instance.lock();

  if (singleton.get() == nullptr) {
    singleton = std::make_shared<TuningDataProviderIPCClient>(
        (int32_t const)sensor_index, sensor_dev_id, user_id);
    gMultitonDataProvider[sensor_index].instance = singleton;

    singleton->init();

    IPC_LOGD(
        "[%s] allocate instance for idx %d, "
        "user id %d, addr (%p)",
        __FUNCTION__, sensor_index, user_id, singleton.get());
  } else {
    IPC_LOGD("[%s] get idx %d, user id %d, addr (%p)", __FUNCTION__,
             sensor_index, user_id, singleton.get());
  }

  return singleton;
}

TuningDataProviderIPCClient::TuningDataProviderIPCClient(size_t sensor_index,
                                                         size_t sensor_dev_id,
                                                         uint64_t user_id)
    : m_bInited(false),
      m_IPCUser(IPC_USER::IPC_USER_TDP),
      m_pShmMgr(nullptr),
      m_pIPCClient(nullptr),
      m_SensorIdx(sensor_index),
      m_SensorDev(sensor_dev_id),
      m_UserId(user_id),
      m_Id(m_IPCUser, sensor_index, m_UserId),
      m_DbgLog(0),
      m_DbgLogExeTime(0) {}

TuningDataProviderIPCClient::~TuningDataProviderIPCClient() {
  if (m_pShmMgr) {
    std::vector<IPC_SHM_TYPE> typeVec;
    IPC_LOGD("Release dynamic TDP IPC shared memories.");
    typeVec.push_back(IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_BUF_1);
    typeVec.push_back(IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_BUF_2);
    m_pShmMgr->releaseShmMem(m_Id, typeVec, true);
    m_pShmMgr->releaseShmMem(m_IPCUser, m_SensorIdx, gIPCClientShmMap,
                             sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc));
  }
}

int TuningDataProviderIPCClient::init() {
  int ret;

  GET_PROP(IPC_TDP_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  GET_PROP(IPC_TDP_DEBUG_EXETIME_PROPERTY, m_DbgLogExeTime, 0);

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_bInited) {
    return 0;
  }

  m_FeatureDataSize1 = 0;
  m_FeatureDataSize2 = 0;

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
  CheckError((ret != 0), -1, "Unable to create the TDPIPCServer.");

  m_bInited = true;

  return 0;
}

int TuningDataProviderIPCClient::create() {
  int ret = 0;
  ShmMemInfo shmInfo;
  TDP_Create* shmCreate = nullptr;

  /**
   * Step 1 : Get shared memory
   */

  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_SensorIdx,
                              TDP_IPC_CMD_TDP_CREATE);
  CheckError((ret != 0), ret,
             "Can't get shared memory from shm manager, ret:%d", ret);
  shmCreate = reinterpret_cast<TDP_Create*>(shmInfo.mAddr);

  /**
   * Step 2 : Fill the input data into the shared memory.
   */

  shmCreate->sensorIdx = m_SensorIdx;
  shmCreate->sensorDev = m_SensorDev;
  shmCreate->userId = m_UserId;

  /**
   * Step 3 : IPC (Client -> Server)
   */

  ret = m_pIPCClient->createServerInstance(
      m_SensorIdx, m_IPCUser, shmInfo.mHandle, IPC_GROUP_TDP_GROUP_COMMON);
  CheckError((ret != 0), ret,
             "Failed sending command to the server side., sensorIdx:%d, ret:%d",
             m_SensorIdx, ret);

  return ret;
}

mtk::isphal::v1::ITuningDataProvider::Version
TuningDataProviderIPCClient::getVersion() const {
  int32_t ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  TDP_GetVersion* pShmBuf = nullptr;

  CheckError((m_bInited == false),
             mtk::isphal::v1::ITuningDataProvider::Version::V0,
             "Invalid call before calling init()");

  cmd = (uint32_t)TDP_IPC_CMD_GET_VERSION;
  shmType = IPC_SHM_TDP_GET_VERSION;

  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_SensorIdx, shmType);
  CheckError((ret != 0), mtk::isphal::v1::ITuningDataProvider::Version::V0,
             "Can't get shared memory from shm manager, ret:%d", ret);

  pShmBuf = reinterpret_cast<TDP_GetVersion*>(shmInfo.mAddr);
  CheckError((pShmBuf == nullptr),
             mtk::isphal::v1::ITuningDataProvider::Version::V0,
             "unable to get shared memory, sensorIdx:%d", m_SensorIdx);

  pShmBuf->sensorIdx = m_SensorIdx;
  pShmBuf->sensorDev = m_SensorDev;
  pShmBuf->userId = m_UserId;
  ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                  IPC_GROUP_TDP_GROUP_COMMON);
  CheckError((ret != 0), mtk::isphal::v1::ITuningDataProvider::Version::V0,
             "Failed sending command to the server side., sensorIdx:%d, ret:%d",
             m_SensorIdx, ret);

Exit:
  return pShmBuf->version;
}

bool TuningDataProviderIPCClient::readDataForFeature(
    void* p_out,
    int data_size,
    NSIspTuning::EModuleDB_T atms_module,
    const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info) {
  int32_t ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  TDP_ReadDataForFeature1* pShmBuf = nullptr;
  ShmMemInfo ShmInfoBuf;

  std::lock_guard<std::mutex> lock(m_Lock);

  CheckError((m_bInited == false), false, "Invalid call before calling init()");

  IPC_LOGD_IF(m_DbgLog,
              "[%d, %d, %" PRIu64
              "] data_size:%d, atms_module:%d, qry(%d,%d,%d)",
              m_SensorDev, m_SensorIdx, m_UserId, data_size, atms_module,
              qry_with_sys_info.mapping_info.eSensorMode,
              qry_with_sys_info.mapping_info.eFeature,
              qry_with_sys_info.mapping_info.eStage);

  cmd = (uint32_t)TDP_IPC_CMD_READ_DATA_FOR_FEATURE_1;
  shmType = IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_1;

  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_SensorIdx, shmType);
  CheckError((ret != 0), false,
             "Can't get shared memory from shm manager, ret:%d", ret);

  pShmBuf = reinterpret_cast<TDP_ReadDataForFeature1*>(shmInfo.mAddr);
  CheckError((pShmBuf == nullptr), false,
             "unable to get shared memory, sensorIdx:%d", m_SensorIdx);

  // buf
  if (data_size > 0 && m_FeatureDataSize1 < data_size) {
    IPC_LOGD("Feautre data, size (%d->%d)", m_FeatureDataSize1, data_size);
    m_FeatureDataSize1 = data_size;

    ret =
        allocateDynamicShm("mtkTDP_FeatureDataBuf1",
                           IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_BUF_1, data_size);
    CheckError((ret != 0), false,
               "Unable to allocate shared memory for feature data, ret:%d",
               ret);
  }
  ret = m_pShmMgr->getShmInfo(ShmInfoBuf, m_IPCUser, m_SensorIdx,
                              IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_BUF_1);
  IPC_LOGD_IF(m_DbgLog, "buf, handle:%d, addr:%p, size:%d", ShmInfoBuf.mHandle,
              ShmInfoBuf.mAddr, m_FeatureDataSize1);

  pShmBuf->sensorIdx = m_SensorIdx;
  pShmBuf->sensorDev = m_SensorDev;
  pShmBuf->userId = m_UserId;
  pShmBuf->copyToServer(ShmInfoBuf.mAddr, ShmInfoBuf.mHandle, data_size,
                        atms_module, qry_with_sys_info);

  ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                  IPC_GROUP_TDP_GROUP_COMMON);
  CheckError((ret != 0), false,
             "Failed sending command to the server side., sensorIdx:%d, ret:%d",
             m_SensorIdx, ret);

  pShmBuf->copyFromServer(p_out);
  printReadDataForFeature1Output(p_out, data_size);

Exit:
  return (ret > 0) ? true : false;
}

bool TuningDataProviderIPCClient::readDataForFeature(
    void* p_out,
    int data_size,
    NSIspTuning::EModuleDB_T atms_module,
    const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry) {
  int32_t ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  TDP_ReadDataForFeature2* pShmBuf = nullptr;
  ShmMemInfo ShmInfoBuf;

  std::lock_guard<std::mutex> lock(m_Lock);

  CheckError((m_bInited == false), false, "Invalid call before calling init()");

  IPC_LOGD_IF(m_DbgLog,
              "[%d, %d, %" PRIu64
              "] data_size:%d, atms_module:%d, qry(%d,%d,%d)",
              m_SensorDev, m_SensorIdx, m_UserId, data_size, atms_module,
              qry.eSensorMode, qry.eFeature, qry.eStage);

  cmd = (uint32_t)TDP_IPC_CMD_READ_DATA_FOR_FEATURE_2;
  shmType = IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_2;

  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_SensorIdx, shmType);
  CheckError((ret != 0), false,
             "Can't get shared memory from shm manager, ret:%d", ret);

  pShmBuf = reinterpret_cast<TDP_ReadDataForFeature2*>(shmInfo.mAddr);
  CheckError((pShmBuf == nullptr), -1,
             "unable to get shared memory, sensorIdx:%d", m_SensorIdx);

  // buf
  if (data_size > 0 && m_FeatureDataSize2 < data_size) {
    IPC_LOGD("Feature data, size (%d->%d)", m_FeatureDataSize1, data_size);
    m_FeatureDataSize1 = data_size;

    ret =
        allocateDynamicShm("mtkTDP_FeatureDataBuf1",
                           IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_BUF_2, data_size);
    CheckError((ret != 0), false,
               "Unable to allocate shared memory for feature data, ret:%d",
               ret);
  }
  ret = m_pShmMgr->getShmInfo(ShmInfoBuf, m_IPCUser, m_SensorIdx,
                              IPC_SHM_TDP_REDA_DATA_FOR_FEATURE_BUF_2);
  IPC_LOGD_IF(m_DbgLog, "buf, handle:%d, addr:%p, size:%d", ShmInfoBuf.mHandle,
              ShmInfoBuf.mAddr, m_FeatureDataSize2);

  pShmBuf->sensorIdx = m_SensorIdx;
  pShmBuf->userId = m_UserId;
  pShmBuf->copyToServer(ShmInfoBuf.mAddr, ShmInfoBuf.mHandle, data_size,
                        atms_module, qry);

  ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                  IPC_GROUP_TDP_GROUP_COMMON);
  CheckError((ret != 0), false,
             "Failed sending command to the server side., sensorIdx:%d, ret:%d",
             m_SensorIdx, ret);

  pShmBuf->copyFromServer(p_out);
  printReadDataForFeature2Output(p_out, data_size);

Exit:
  return (ret > 0) ? true : false;
}

void TuningDataProviderIPCClient::getLatestMappingInfo(
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& output) {
  int32_t ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  TDP_GetLatestMappingInfo1* pShmBuf = nullptr;

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_bInited == false) {
    IPC_LOGE("Invalid call before calling init()");
    return;
  }

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] ++", m_SensorDev, m_SensorIdx,
              m_UserId);

  cmd = (uint32_t)TDP_IPC_CMD_GET_LATEST_MAPPING_INFO_1;
  shmType = IPC_SHM_TDP_GET_LATEST_MAPPING_INFO_1;

  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_SensorIdx, shmType);
  if (ret != 0) {
    IPC_LOGE("Can't get shared memory from shm manager, ret:%d", ret);
    return;
  }

  pShmBuf = reinterpret_cast<TDP_GetLatestMappingInfo1*>(shmInfo.mAddr);
  if (pShmBuf == nullptr) {
    IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
    return;
  }

  pShmBuf->sensorIdx = m_SensorIdx;
  pShmBuf->userId = m_UserId;

  ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                  IPC_GROUP_TDP_GROUP_COMMON);
  if (ret != 0) {
    IPC_LOGE("Failed sending command to the server side., sensorIdx:%d, ret:%d",
             m_SensorIdx, ret);
    return;
  }

  output = pShmBuf->output;
  printGetLatestMappingInfo1Output(output);

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] --", m_SensorDev, m_SensorIdx,
              m_UserId);
}

void TuningDataProviderIPCClient::getLatestMappingInfo(
    NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output) {
  int32_t ret = 0;
  IPC_SHM_TYPE shmType;
  ShmMemInfo shmInfo;
  uint32_t cmd;
  TDP_GetLatestMappingInfo2* pShmBuf = nullptr;

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_bInited == false) {
    IPC_LOGE("Invalid call before calling init()");
    return;
  }

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] ++", m_SensorDev, m_SensorIdx,
              m_UserId);

  cmd = (uint32_t)TDP_IPC_CMD_GET_LATEST_MAPPING_INFO_2;
  shmType = IPC_SHM_TDP_GET_LATEST_MAPPING_INFO_2;

  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_SensorIdx, shmType);
  if (ret != 0) {
    IPC_LOGE("Can't get shared memory from shm manager, ret:%d", ret);
    return;
  }

  pShmBuf = reinterpret_cast<TDP_GetLatestMappingInfo2*>(shmInfo.mAddr);
  if (pShmBuf == nullptr) {
    IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
    return;
  }

  pShmBuf->sensorIdx = m_SensorIdx;
  pShmBuf->userId = m_UserId;

  ret = m_pIPCClient->requestSync(0, m_IPCUser, cmd, shmInfo.mHandle,
                                  IPC_GROUP_TDP_GROUP_COMMON);
  if (ret != 0) {
    IPC_LOGE("Failed sending command to the server side., sensorIdx:%d, ret:%d",
             m_SensorIdx, ret);
    return;
  }

  output = pShmBuf->output;
  printGetLatestMappingInfo2Output(output);

  IPC_LOGD_IF(m_DbgLog, "[%d, %d, %" PRIu64 "] --", m_SensorDev, m_SensorIdx,
              m_UserId);
}

int32_t TuningDataProviderIPCClient::allocateDynamicShm(const char* name,
                                                        IPC_SHM_TYPE shmType,
                                                        uint32_t size) {
  int32_t ret = 0;
  char shmName[MAX_STRING_LENGTH];
  ShmMemAlloc shmMemAlloc;
  ShmMemInfo shmInfo;

  IPC_LOGD(
      "Allocating dynamic shm, m_i4SensorIdx:%d, name:%s, type:%d, size:%d",
      m_SensorIdx, name, shmType, size);

  // Release the existing shared memory
  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_SensorIdx, shmType);
  if (ret == 0) {
    ret = m_pShmMgr->releaseShmMem(m_IPCUser, m_SensorIdx, shmType);
    if (ret != 0) {
      IPC_LOGE(
          "[sensorIdx:%d], unable to release the existing shared memory, "
          "type:%d",
          m_SensorIdx, shmType);
      return -1;
    }
  }

  snprintf(shmName, MAX_STRING_LENGTH, "%s_%d", name, m_SensorIdx);

  shmMemAlloc.name = shmName;
  shmMemAlloc.shmMemType = shmType;
  shmMemAlloc.size = size;

  return m_pShmMgr->allocateShmMem(m_IPCUser, m_SensorIdx, shmMemAlloc);
}

void TuningDataProviderIPCClient::printReadDataForFeature1Output(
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
  for (uint8_t i = 0; i < PRINT_SIZE; i++) {
    IPC_LOGD("0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x", buf[0],
             buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8],
             buf[9]);
  }
}

void TuningDataProviderIPCClient::printReadDataForFeature2Output(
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
  for (uint8_t i = 0; i < PRINT_SIZE; i++) {
    IPC_LOGD("0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x", buf[0],
             buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7], buf[8],
             buf[9]);
  }
}

void TuningDataProviderIPCClient::printGetLatestMappingInfo1Output(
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

void TuningDataProviderIPCClient::printGetLatestMappingInfo2Output(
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

}  // namespace ipc
}  // namespace mtk
