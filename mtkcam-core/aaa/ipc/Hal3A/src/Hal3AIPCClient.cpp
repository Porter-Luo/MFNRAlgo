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
#define LOG_TAG "Hal3AIPCClient"

#include <Hal3AIPCClient.h>
#include <Hal3AParam.h>
#include <IPCClientFactory.h>
#include <IPCClientShmMgr.h>
#include <IPCCommon.h>
#include <common/include/Property.h>
#include <map>
#include <memory>
#include <string>
#include <vector>

#ifdef USE_FAKE_MTK_IPC
#include <IPCServerFactory.h>
#endif

namespace mtk {
namespace ipc {

/*
 * Shared Memory Definition
 */
static ShmMemAlloc gIPCClientShmMap[] = {
    {"/mtkHal3aCreate", IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_CREATE,
     sizeof(ShmMemCreateInstance)},
    {"/mtkHal3aInit", IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_INIT,
     sizeof(hal3a_v1_0::Hal3A_Init)},
    {"/mtkHal3aConfigV1", IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_CONFIG_V1,
     sizeof(hal3a_v1_0::Hal3A_Config)},
    {"/mtkHal3aStartV1", IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_START_V1,
     sizeof(hal3a_v1_0::Hal3A_Start)},
    {"/mtkHal3aStopV1", IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_STOP_V1,
     sizeof(hal3a_v1_0::Hal3A_Stop)},
    {"/mtkHal3aSetParam", IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_SET_PARAM_V1,
     sizeof(hal3a_v1_0::Hal3A_Param)},
    {"/mtkHal3aDoCalculationV1",
     IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_DO_CALCULATION_V1,
     sizeof(hal3a_v1_0::Hal3A_DoCalculation)},
    {"/mtkHal3aGetResultV1", IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_GET_RESULT_V1,
     sizeof(hal3a_v1_0::Hal3A_GetResult)},
    {"/mtkHal3aSend3ACtrl", IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_SEND_3A_CTRL_V1,
     sizeof(hal3a_v1_0::Hal3A_Send3ACtrl)},
    {"/mtkHal3aEnable3ASetParam",
     IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_ENABLE_3A_SET_PARAM,
     sizeof(hal3a_v1_0::Hal3A_Enable3ASetParam)},
    {"/mtkHal3aGetStaticInfo",
     IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_GET_STATIC_INFO,
     sizeof(hal3a_v2_0::Hal3A_GetStaticInfo)},
    {"/mtkHal3aGetSensorStaticInfo",
     IPC_SHM_HAL3A_TYPE::IPC_SHM_HAL3A_GET_SENSOR_STATIC_INFO,
     sizeof(hal3a_v1_0::Hal3A_GetSensorStaticInfo)},
};

static std::map<uint32_t, std::unique_ptr<Hal3AIPCClient>> g_multiton;

mtk::hal3a::IHal3A* Hal3AIPCClient::getInstance(
    int32_t const i4SensorOpenIndex) {
  auto iter = g_multiton.find(i4SensorOpenIndex);
  if (iter != g_multiton.end()) {
    return iter->second.get();
  } else {
    g_multiton[i4SensorOpenIndex] =
        std::make_unique<Hal3AIPCClient>(i4SensorOpenIndex);
    g_multiton[i4SensorOpenIndex]->_init();
    return g_multiton[i4SensorOpenIndex].get();
  }
}

Hal3AIPCClient::Hal3AIPCClient(const int32_t idx)
    : m_bInited(false),
      m_IPCUser(IPC_USER::IPC_USER_HAL3A),
      m_i4SensorIdx(idx),
      m_Id(m_IPCUser, idx, 0),
      m_pShmMgr(NULL),
      m_pIPCClient(NULL),
      m_RawSttBufAAOSize(0),
      m_RawSttBufAAHOSize(0),
      m_RawSttBufLTMSOSize(0),
      m_RawSttBufFLKOSize(0),
      m_RawSttBufTSFOSize(0),
      m_AEMeteringTableSize(0),
      m_AEPlineAnchorSize(0),
      m_AEClusiveRoiSize(0),
      m_AEManualareaRoiSize(0),
      m_LTMAlgoDataSize(0),
      m_METCYInBufferSize(0),
      m_METCYFstBufferSize(0),
      m_DbgLog(0),
      m_DbgLogExeTime(0),
      m_DbgDirectCall(0),
#ifdef USE_FAKE_MTK_IPC
      m_IPCServerThread(&Hal3AIPCClient::IPCServerThreadLoop, this),
#endif
      m_Hal3A(NULL) {
}


Hal3AIPCClient::~Hal3AIPCClient() {
  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);
  if (m_pShmMgr) {
    IPC_LOGD("Release all Hal3A IPC shared memories.");
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx, gIPCClientShmMap,
                             sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc));
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx,
                             IPC_SHM_HAL3A_SET_PARAM_V1_AE_METERING_TABLE,
                             true);
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx,
                             IPC_SHM_HAL3A_SET_PARAM_V1_AE_PLINE_ANCHOR, true);
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx,
                             IPC_SHM_HAL3A_SET_PARAM_V1_AE_CLUSIVE_ROI, true);
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx,
                             IPC_SHM_HAL3A_SET_PARAM_V1_AE_MANUALAREA_ROI,
                             true);
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx,
                             IPC_SHM_HAL3A_DO_CALCULATION_STT_BUF, false);
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx,
                             IPC_SHM_HAL3A_DO_CALCULATION_AFO_BUF, false);
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx,
                             IPC_SHM_HAL3A_DO_CALCULATION_CAMSV_BUF, false);
    m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx,
                             IPC_SHM_HAL3A_DO_CALCULATION_AI3AO_BUF, false);
  }

#ifdef USE_FAKE_MTK_IPC
  StopIPCServer();
#endif
  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);
}

int32_t Hal3AIPCClient::GetStaticInfo(
    const uint32_t idx,
    mtk::hal3a::mtk_hal3a_static_info& info) {
  mtk::hal3a::IHal3A* pHal3A = getInstance(idx);
  if (pHal3A == nullptr) {
    IPC_LOGE("Unable to get Hal3A instance");
    return -1;
  }

  return reinterpret_cast<Hal3AIPCClient*>(pHal3A)->_GetStaticInfo(idx, info);
}

int32_t Hal3AIPCClient::FastSwitchTransform(
    const mtk::hal3a::v1_0::mtk_3a_param& param,
    const mtk::hal3a::v1_0::mtk_3a_param& last_param) {
  return 0;
}

int32_t Hal3AIPCClient::LightWeightReConfig(
    const mtk::hal3a::v1_0::mtk_3a_config& config) {
  return 0;
}

int32_t Hal3AIPCClient::GetHwInitialSetting(
    const mtk::hal3a::v1_0::mtk_3a_config& config,
    mtk::hal3a::v1_0::mtk_hw_initial_setting& result) {
  return 0;
}

int32_t Hal3AIPCClient::_init() {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  ShmMemCreateInstance* shmCreate;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  GET_PROP(IPC_HAL3A_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  GET_PROP(IPC_HAL3A_DEBUG_EXETIME_PROPERTY, m_DbgLogExeTime, 0);
  GET_PROP(IPC_HAL3A_DIRECT_CALL_PROPERTY, m_DbgDirectCall, 0);
  IPC_LOGD("m_DbgLog:%d, m_DbgLogExeTime:%d, m_DbgDirectCall:%d", m_DbgLog,
           m_DbgLogExeTime, m_DbgDirectCall);

  IPC_LOGD("IPC HAL3A Param Version: v%s", MTK_IPC_3A_PARAM_VERSION);

  if (m_bInited) {
    return 0;
  }

  IPC_LOGD("m_i4SensorIdx:%d", m_i4SensorIdx);

#ifdef USE_FAKE_MTK_IPC
  // Waiting for IPC server started.
  usleep(40 * 1000);
#endif

  m_pIPCClient =
      IPCClientFactory::getInstance(IPC_PLATFORM_TYPE::IPC_PLATFORM_TYPE_MTK);
  CheckError((m_pIPCClient == NULL), -1, "Unable to get the IPC client");

  ret = m_pIPCClient->init(m_i4SensorIdx);
  CheckError((ret != 0), -1, "Unable to initialize the IPC client");

  m_pShmMgr = IPCClientShmMgr::getInstance();
  CheckError((m_pShmMgr == NULL), -1,
             "Unable to get the shared memory manager on client side.");

  // Register all pre-defined shared memories.
  ret = m_pShmMgr->allocateAllShmMems(
      m_IPCUser, m_i4SensorIdx, gIPCClientShmMap,
      sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc));
  CheckError((ret != 0), -1, "Unable to allocate all shared memories, ret:%d",
             ret);

  /* Send a IPC command to create Hal3A instance in sandbox. */
  if (!(m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_CREATE)) {
    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_CREATE);
    CheckError((ret != 0), -1, "Unable to get shared memory [%d], ret:%d",
               IPC_SHM_HAL3A_CREATE, ret);

    shmCreate = static_cast<ShmMemCreateInstance*>(shmInfo.mAddr);
    shmCreate->sensorIdx = m_i4SensorIdx;
    ret = m_pIPCClient->createServerInstance(m_i4SensorIdx, m_IPCUser,
                                             shmInfo.mHandle,
                                             IPC_GROUP_HAL3A_GROUP_COMMON);
    CheckError((ret != 0), -1,
               "Unable to create 3A instance on server side, ret:%d", ret);
  }

#ifdef HAL3A_DEBUG_NO_IPC
  /* For debugging. Create Hal3A instance on the same process. */
  if (m_DbgDirectCall != 0) {
    m_Hal3A = mtk::hal3a::IHal3A::GetInstance(m_i4SensorIdx);
    CheckError((m_Hal3A == NULL), -1,
               "unable to get Hal3A instance outside of sandbox.");
  }
#endif

  m_bInited = true;

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

int32_t Hal3AIPCClient::Init(const mtk::hal3a::v1_0::mtk_3a_init& init) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v1_0::Hal3A_Init* pShmBuf = NULL;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);
  PrintInitInput(init);

  std::unique_lock<std::mutex> lock(m_Mutex);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_INIT) && (m_Hal3A != NULL)) {
    ret = m_Hal3A->Init(init);

  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_INIT);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_Init*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;
    pShmBuf->init = init;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(m_i4SensorIdx, m_IPCUser,
                                    HAL3A_IPC_CMD_3A_INIT_V1, shmInfo.mHandle,
                                    IPC_GROUP_HAL3A_GROUP_COMMON);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

int32_t Hal3AIPCClient::Config(const mtk::hal3a::v1_0::mtk_3a_config& config) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v1_0::Hal3A_Config* pShmBuf = NULL;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);
  PrintConfigInput(config);

  std::unique_lock<std::mutex> lock(m_Mutex);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_CONFIG) && (m_Hal3A != NULL)) {
    ret = m_Hal3A->Config(config);

  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_CONFIG_V1);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_Config*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;
    pShmBuf->config = config;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(m_i4SensorIdx, m_IPCUser,
                                    HAL3A_IPC_CMD_3A_CONFIG_V1, shmInfo.mHandle,
                                    IPC_GROUP_HAL3A_GROUP_COMMON);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

int32_t Hal3AIPCClient::Start(const mtk::hal3a::v1_0::mtk_3a_start& start) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v1_0::Hal3A_Start* pShmBuf = NULL;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  std::unique_lock<std::mutex> lock(m_Mutex);

  m_LTMAlgoDataSize = 0;
  m_METCYInBufferSize = 0;
  m_METCYFstBufferSize = 0;
  m_AEManualareaRoiSize = 0;
  m_AEClusiveRoiSize = 0;
  m_AEPlineAnchorSize = 0;
  m_AEMeteringTableSize = 0;

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_START) && (m_Hal3A != NULL)) {
    ret = m_Hal3A->Start(start);

  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_START_V1);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_Start*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;

    memcpy(&(pShmBuf->start), &start, sizeof(pShmBuf->start));

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(m_i4SensorIdx, m_IPCUser,
                                    HAL3A_IPC_CMD_3A_START_V1, shmInfo.mHandle,
                                    IPC_GROUP_HAL3A_GROUP_START);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

int32_t Hal3AIPCClient::Stop(const mtk::hal3a::v1_0::mtk_3a_stop& stop) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v1_0::Hal3A_Stop* pShmBuf = NULL;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  std::unique_lock<std::mutex> lock(m_Mutex);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_STOP) && (m_Hal3A != NULL)) {
    ret = m_Hal3A->Stop(stop);

  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_STOP_V1);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_Stop*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;

    memcpy(&(pShmBuf->stop), &stop, sizeof(pShmBuf->stop));

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(m_i4SensorIdx, m_IPCUser,
                                    HAL3A_IPC_CMD_3A_STOP_V1, shmInfo.mHandle,
                                    IPC_GROUP_HAL3A_GROUP_STOP);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);
  }

Exit:

  if (m_pShmMgr) {
    std::vector<IPC_SHM_TYPE> typeVec;
    IPC_LOGD("Release dynamic Hal3A IPC shared memories.");
    typeVec.push_back(IPC_SHM_HAL3A_SET_PARAM_V1_AE_METERING_TABLE);
    typeVec.push_back(IPC_SHM_HAL3A_SET_PARAM_V1_AE_PLINE_ANCHOR);
    typeVec.push_back(IPC_SHM_HAL3A_SET_PARAM_V1_AE_CLUSIVE_ROI);
    typeVec.push_back(IPC_SHM_HAL3A_SET_PARAM_V1_AE_MANUALAREA_ROI);
    typeVec.push_back(IPC_SHM_HAL3A_GET_RESULT_V1_LTM_ALGO_DATA);
    typeVec.push_back(IPC_SHM_HAL3A_GET_RESULT_V1_ME_TCY_IN_BUFFER);
    typeVec.push_back(IPC_SHM_HAL3A_GET_RESULT_V1_ME_TCY_FST_BUFFER);
    m_pShmMgr->releaseShmMem(m_Id, typeVec, true);

    typeVec.clear();
    typeVec.push_back(IPC_SHM_HAL3A_DO_CALCULATION_STT_BUF);
    typeVec.push_back(IPC_SHM_HAL3A_DO_CALCULATION_AFO_BUF);
    typeVec.push_back(IPC_SHM_HAL3A_DO_CALCULATION_CAMSV_BUF);
    typeVec.push_back(IPC_SHM_HAL3A_DO_CALCULATION_AI3AO_BUF);
    m_pShmMgr->releaseShmMem(m_Id, typeVec, false);
  }

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

int32_t Hal3AIPCClient::Pause() {
  return 0;
}

int32_t Hal3AIPCClient::Resume() {
  return 0;
}

int32_t Hal3AIPCClient::Uninit(const mtk::hal3a::v1_0::mtk_3a_uninit& uninit) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v1_0::Hal3A_Uninit* pShmBuf = NULL;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  std::unique_lock<std::mutex> lock(m_Mutex);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_UNINIT) && (m_Hal3A != NULL)) {
    ret = m_Hal3A->Uninit(uninit);

  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_UNINIT);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_Uninit*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;
    pShmBuf->uninit = uninit;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(m_i4SensorIdx, m_IPCUser,
                                    HAL3A_IPC_CMD_3A_UNINIT_V1, shmInfo.mHandle,
                                    IPC_GROUP_HAL3A_GROUP_COMMON);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

int32_t Hal3AIPCClient::SetParam(const mtk::hal3a::v1_0::mtk_3a_param& param) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  ShmMemInfo shmInfoAeMetringTable;
  ShmMemInfo shmInfoAePlineAnchor;
  hal3a_v1_0::Hal3A_Param* pShmBuf = NULL;
  hal3a_v1_0::Hal3A_Param_AEMeteringTable* pShmBufAeMeteringTable = NULL;
  hal3a_v1_0::Hal3A_Param_AEPlineAnchor* pShmBufAePlineAnchor = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  std::unique_lock<std::mutex> lock(m_Mutex);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_SET_PARAM) && (m_Hal3A != NULL)) {
    ret = m_Hal3A->SetParam(param);

  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_SET_PARAM_V1);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_Param*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    IPC_LOGD_IF(m_DbgLog, "ae_metering_table, size:%zu",
                param.ae_custom_metering_table.size());
    IPC_LOGD_IF(m_DbgLog, "ae_pline_anchor, size:%zu",
                param.ae_pline_anchor.size());
    IPC_LOGD_IF(m_DbgLog, "ae_clusive_roi, size:%zu",
                param.ae_clusive_roi.size());
    IPC_LOGD_IF(m_DbgLog, "ae_manualarea_roi, size:%zu",
                param.ae_manualarea_roi.size());

    // Check if the shared memory for ae_metering_table should be re-allocated.
    if (m_AEMeteringTableSize != param.ae_custom_metering_table.size()) {
      IPC_LOGD("AE Metering Table, size (%d->%zu)", m_AEMeteringTableSize,
               param.ae_custom_metering_table.size());
      m_AEMeteringTableSize = param.ae_custom_metering_table.size();

      ret = allocateDynamicShm("mtkHal3aSetParam_AeMeteringTable",
                               IPC_SHM_HAL3A_SET_PARAM_V1_AE_METERING_TABLE,
                               m_AEMeteringTableSize * sizeof(uint8_t));
      CheckError(
          (ret != 0), -1,
          "Unable to allocate shared memory for ae_metering_table, ret:%d",
          ret);
    }

    // Check if the shared memory for ae_pline_anchor should be re-allocated.
    if (m_AEPlineAnchorSize != param.ae_pline_anchor.size()) {
      IPC_LOGD("AE Pline Anchor, size (%d->%zu)", m_AEPlineAnchorSize,
               param.ae_pline_anchor.size());
      m_AEPlineAnchorSize = param.ae_pline_anchor.size();

      ret = allocateDynamicShm("mtkHal3aSetParam_AePlineAnchor",
                               IPC_SHM_HAL3A_SET_PARAM_V1_AE_PLINE_ANCHOR,
                               m_AEPlineAnchorSize * sizeof(int32_t));
      CheckError((ret != 0), -1,
                 "Unable to allocate shared memory for ae_pline_anchor, ret:%d",
                 ret);
    }

    // Check if the shared memory for ae_clusive_roi should be re-allocated.
    if (m_AEClusiveRoiSize != param.ae_clusive_roi.size()) {
      IPC_LOGD("AE Clusive Roi, size (%d->%zu)", m_AEClusiveRoiSize,
               param.ae_clusive_roi.size());
      m_AEClusiveRoiSize = param.ae_clusive_roi.size();

      ret = allocateDynamicShm("mtkHal3aSetParam_AeClusiveRoi",
                               IPC_SHM_HAL3A_SET_PARAM_V1_AE_CLUSIVE_ROI,
                               m_AEClusiveRoiSize * sizeof(int32_t));
      CheckError((ret != 0), -1,
                 "Unable to allocate shared memory for ae_clusive_roi, ret:%d",
                 ret);
    }

    // Check if the shared memory for ae_manualarea_roi should be re-allocated.
    if (m_AEManualareaRoiSize != param.ae_manualarea_roi.size()) {
      IPC_LOGD("AE Clusive Roi, size (%d->%zu)", m_AEManualareaRoiSize,
               param.ae_manualarea_roi.size());
      m_AEManualareaRoiSize = param.ae_manualarea_roi.size();

      ret = allocateDynamicShm("mtkHal3aSetParam_AeManualareaRoi",
                               IPC_SHM_HAL3A_SET_PARAM_V1_AE_MANUALAREA_ROI,
                               m_AEManualareaRoiSize * sizeof(int32_t));
      CheckError(
          (ret != 0), -1,
          "Unable to allocate shared memory for ae_manualarea_roi, ret:%d",
          ret);
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;
    pShmBuf->param = param;

    pShmBuf->param.ae_custom_metering_table.setShmInfo(shmInfoAeMetringTable);
    pShmBuf->param.ae_custom_metering_table = param.ae_custom_metering_table;
    pShmBuf->param.ae_pline_anchor.setShmInfo(shmInfoAePlineAnchor);
    pShmBuf->param.ae_pline_anchor = param.ae_pline_anchor;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_i4SensorIdx, m_IPCUser, HAL3A_IPC_CMD_3A_SET_PARAM_V1,
        shmInfo.mHandle, IPC_GROUP_HAL3A_GROUP_SET_PARAM);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int32_t Hal3AIPCClient::DoCalculation(
    const mtk::hal3a::v1_0::mtk_3a_request& request) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v1_0::Hal3A_DoCalculation* pShmBuf = NULL;
  IPC_SHM_TYPE shmType;
  bool bShmChanged = false;
  std::string shmName;
  int32_t targetFd;
  void* targetAddr;
  uint32_t targetSize;
  std::vector<ShmMemDeAlloc> vecShmDeAlloc;
  std::vector<ShmMemInfo> vecShmAlloc;
  ShmMemInfo shmInfoSttBuf;
  ShmMemInfo shmInfoAfoBuf;
  ShmMemInfo shmInfoCamsvBuf;
  ShmMemInfo shmInfoAi3aoBuf;
  bool shmInfoSttBufExists = true;
  bool shmInfoAfoBufExists = true;
  bool shmInfoCamsvBufExists = true;
  bool shmInfoAi3aoBufExists = true;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  std::unique_lock<std::mutex> lock(m_Mutex);

  PrintDoCalculationInput(request);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_DO_CALCULATION) &&
      (m_Hal3A != NULL)) {
    ret = m_Hal3A->DoCalculation(request);
  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_DO_CALCULATION_V1);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_DoCalculation*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    // stt_buf
    shmType = IPC_SHM_HAL3A_DO_CALCULATION_STT_BUF;
    shmName = "/mtkHal3ADoCalculationSttBuf";
    targetFd = request.stt_buf.fd;
    targetAddr = reinterpret_cast<void*>(
        const_cast<mtk_cam_uapi_meta_raw_stats_0*>(request.stt_buf.buf));
    targetSize = 0;
    ret = getDynamicShm(m_i4SensorIdx, shmName.c_str(), shmType, targetFd,
                        targetAddr, targetSize, bShmChanged, shmInfoSttBuf);
    if (ret != 0) {
      shmInfoSttBufExists = false;
      if (bShmChanged) {
        vecShmDeAlloc.emplace_back(shmType, shmInfoSttBuf.mFd);
      }
      IPC_LOGD(
          "need to register dynamic buffer, type:%d, fd:%d, bShmChanged:%d",
          shmType, targetFd, bShmChanged);
      vecShmAlloc.emplace_back(shmName, shmType, targetSize, targetFd,
                               targetAddr);
    }

    // afo_buf
    shmType = IPC_SHM_HAL3A_DO_CALCULATION_AFO_BUF;
    shmName = "/mtkHal3ADoCalculationAfoBuf";
    // targetFd = request.afo_buf.fd;
    // targetAddr = reinterpret_cast<void*>(
    //     const_cast<mtk_cam_uapi_meta_raw_stats_1*>(request.afo_buf.buf));
    targetSize = 0;
    ret = getDynamicShm(m_i4SensorIdx, shmName.c_str(), shmType, targetFd,
                        targetAddr, targetSize, bShmChanged, shmInfoAfoBuf);
    if (ret != 0) {
      shmInfoAfoBufExists = false;
      if (bShmChanged) {
        vecShmDeAlloc.emplace_back(shmType, shmInfoAfoBuf.mFd);
      }
      IPC_LOGD(
          "need to register dynamic buffer, type:%d, fd:%d, bShmChanged:%d",
          shmType, targetFd, bShmChanged);
      vecShmAlloc.emplace_back(shmName, shmType, targetSize, targetFd,
                               targetAddr);
    }

    // camsv_buf
    shmType = IPC_SHM_HAL3A_DO_CALCULATION_CAMSV_BUF;
    shmName = "/mtkHal3ADoCalculationCamsvBuf";

    for (int32_t i = 0; i < MAX_VC_INFO_CNT; i++) {
      targetFd = request.multi_camsv_buf[i].fd;
      targetAddr = reinterpret_cast<void*>(
          const_cast<mtk_cam_uapi_meta_camsv_stats_0*>(
          request.multi_camsv_buf[i].buf));
      targetSize = 0;
      ret = getDynamicShm(m_i4SensorIdx, shmName.c_str(), shmType, targetFd,
                          targetAddr, targetSize, bShmChanged, shmInfoCamsvBuf);
      if (ret != 0) {
        shmInfoCamsvBufExists = false;
        if (bShmChanged) {
          vecShmDeAlloc.emplace_back(shmType, shmInfoCamsvBuf.mFd);
        }
        IPC_LOGD(
            "need to register dynamic buffer, type:%d, fd:%d, bShmChanged:%d",
            shmType, targetFd, bShmChanged);
        vecShmAlloc.emplace_back(shmName, shmType, targetSize, targetFd,
                                 targetAddr);
      }
    }

    // ai3ao_buf
    shmType = IPC_SHM_HAL3A_DO_CALCULATION_AI3AO_BUF;
    shmName = "/mtkHal3ADoCalculationAI3AOBuf";
    targetFd = request.ai3ao_buf.fd;
    targetAddr = const_cast<void*>(request.ai3ao_buf.buf);
    targetSize = 0;
    ret = getDynamicShm(m_i4SensorIdx, shmName.c_str(), shmType, targetFd,
                        targetAddr, targetSize, bShmChanged, shmInfoAi3aoBuf);
    if (ret != 0) {
      shmInfoAi3aoBufExists = false;
      if (bShmChanged) {
        vecShmDeAlloc.emplace_back(shmType, shmInfoAi3aoBuf.mFd);
      }
      IPC_LOGD(
          "need to register dynamic buffer, type:%d, fd:%d, bShmChanged:%d",
          shmType, targetFd, bShmChanged);
      vecShmAlloc.emplace_back(shmName, shmType, targetSize, targetFd,
                               targetAddr);
    }

    // Register shm.
    if (vecShmAlloc.size() > 0) {
      ret = m_pShmMgr->registerShmMem(m_IPCUser, m_i4SensorIdx, vecShmAlloc);
      CheckError((ret != 0), -1, "unable to register dynamic shm, sensor:%d",
                 m_i4SensorIdx);
    }

    // stt_buf, Get shm again.
    if (shmInfoSttBufExists == false) {
      shmType = IPC_SHM_HAL3A_DO_CALCULATION_STT_BUF;
      targetFd = request.stt_buf.fd;
      ret = m_pShmMgr->getShmInfo(shmInfoSttBuf, m_IPCUser, m_i4SensorIdx,
                                  shmType, targetFd);
      CheckError((ret != 0), -1,
                 "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                 m_i4SensorIdx, shmType, targetFd);
    }

    // afo_buf, Get shm again.
    if (shmInfoAfoBufExists == false) {
      shmType = IPC_SHM_HAL3A_DO_CALCULATION_AFO_BUF;
      // targetFd = request.afo_buf.fd;
      ret = m_pShmMgr->getShmInfo(shmInfoAfoBuf, m_IPCUser, m_i4SensorIdx,
                                  shmType, targetFd);
      CheckError((ret != 0), -1,
                 "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                 m_i4SensorIdx, shmType, targetFd);
    }

    // camsv_buf, Get shm again.
    if (shmInfoCamsvBufExists == false) {
      shmType = IPC_SHM_HAL3A_DO_CALCULATION_CAMSV_BUF;
      for (int32_t i = 0; i < MAX_VC_INFO_CNT; i++) {
        targetFd = request.multi_camsv_buf[i].fd;
        ret = m_pShmMgr->getShmInfo(shmInfoCamsvBuf, m_IPCUser, m_i4SensorIdx,
                                    shmType, targetFd);
        CheckError((ret != 0), -1,
                   "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                   m_i4SensorIdx, shmType, targetFd);
      }
    }

    // ai3ao_buf, Get shm again.
    if (shmInfoAi3aoBufExists == false) {
      shmType = IPC_SHM_HAL3A_DO_CALCULATION_AI3AO_BUF;
      targetFd = request.ai3ao_buf.fd;
      ret = m_pShmMgr->getShmInfo(shmInfoAi3aoBuf, m_IPCUser, m_i4SensorIdx,
                                  shmType, targetFd);
      CheckError((ret != 0), -1,
                 "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                 m_i4SensorIdx, shmType, targetFd);
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;
    // memcpy(&(pShmBuf->request.afo_buf.buf), request.stt_buf.buf,
    // sizeof(pShmBuf->request.afo_buf.buf));

    pShmBuf->request = request;

    // Update handles of dynamic shms.
    pShmBuf->request.stt_buf.handle = shmInfoSttBuf.mHandle;
    // pShmBuf->request.afo_buf.handle = shmInfoAfoBuf.mHandle;
    for (int32_t i = 0; i < MAX_VC_INFO_CNT; i++)
      pShmBuf->request.camsv_buf[i].handle = shmInfoCamsvBuf.mHandle;
    pShmBuf->request.ai3ao_buf.handle = shmInfoAi3aoBuf.mHandle;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_i4SensorIdx, m_IPCUser, HAL3A_IPC_CMD_3A_Do_CALCULATION_V1,
        shmInfo.mHandle, IPC_GROUP_HAL3A_GROUP_DO_CALCULATION);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);

    /**
     * Step 4 : Handle data returned from server
     */
    // pShmBuf->request.copyTo(const_cast<mtk::hal3a::v1_0::mtk_3a_request&>(request),
    // false, false);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return 0;
}

int32_t Hal3AIPCClient::GetResult(mtk::hal3a::v1_0::mtk_3a_result& result) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  ShmMemInfo ShmInfoLtmAlgoData;
  ShmMemInfo ShmInfoMeTcyInBuffer;
  ShmMemInfo ShmInfoMeTcyFstBuffer;
  hal3a_v1_0::Hal3A_GetResult* pShmBuf = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  std::unique_lock<std::mutex> lock(m_Mutex);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_GET_RESULT) && (m_Hal3A != NULL)) {
    ret = m_Hal3A->GetResult(result);

  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_GET_RESULT_V1);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_GetResult*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    // LTM algo data.
    if (result.tone_result.ltm_alg_data_size > 0 &&
        m_LTMAlgoDataSize != result.tone_result.ltm_alg_data_size) {
      IPC_LOGD("LTM algo data, size (%d->%d)", m_LTMAlgoDataSize,
               m_LTMAlgoDataSize != result.tone_result.ltm_alg_data_size);
      m_LTMAlgoDataSize = result.tone_result.ltm_alg_data_size;

      ret = allocateDynamicShm("mtkHal3aGetResult_LTMAlgoData",
                               IPC_SHM_HAL3A_GET_RESULT_V1_LTM_ALGO_DATA,
                               m_LTMAlgoDataSize * sizeof(uint8_t));
      CheckError((ret != 0), -1,
                 "Unable to allocate shared memory for ltm algo data, ret:%d",
                 ret);
    }
    ret = m_pShmMgr->getShmInfo(ShmInfoLtmAlgoData, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_GET_RESULT_V1_LTM_ALGO_DATA);
    IPC_LOGD_IF(m_DbgLog, "LTM algo data, handle:%d, addr:%p, size:%d",
                ShmInfoLtmAlgoData.mHandle, ShmInfoLtmAlgoData.mAddr,
                m_LTMAlgoDataSize);

    // ME TCY In Buffer.
    if (result.tone_result.me_tcy_in_workbuf_data_size > 0 &&
        m_METCYInBufferSize !=
            result.tone_result.me_tcy_in_workbuf_data_size) {
      IPC_LOGD("ME TCY In Buffer, size (%d->%d)", m_METCYInBufferSize,
               result.tone_result.me_tcy_in_workbuf_data_size);
      m_METCYInBufferSize = result.tone_result.me_tcy_in_workbuf_data_size;

      ret = allocateDynamicShm("mtkHal3aGetResult_METCYInBuffer",
                               IPC_SHM_HAL3A_GET_RESULT_V1_ME_TCY_IN_BUFFER,
                               m_METCYInBufferSize * sizeof(uint8_t));
      CheckError(
          (ret != 0), -1,
          "Unable to allocate shared memory for me tcy in buffer, ret:%d", ret);
    }
    ret = m_pShmMgr->getShmInfo(ShmInfoMeTcyInBuffer, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_GET_RESULT_V1_ME_TCY_IN_BUFFER);
    IPC_LOGD_IF(m_DbgLog, "ME TCY In Buffer, handle:%d, addr:%p, size:%d",
                ShmInfoMeTcyInBuffer.mHandle, ShmInfoMeTcyInBuffer.mAddr,
                m_METCYInBufferSize);

    // ME TCY Fst Buffer.
    if (result.tone_result.me_tcy_fst_o_data_size > 0 &&
        m_METCYFstBufferSize != result.tone_result.me_tcy_fst_o_data_size) {
      IPC_LOGD("ME TCY Fst Buffer, size (%d->%d)", m_METCYFstBufferSize,
               result.tone_result.me_tcy_fst_o_data_size);
      m_METCYFstBufferSize = result.tone_result.me_tcy_fst_o_data_size;

      ret = allocateDynamicShm("mtkHal3aGetResult_METCYFstBuffer",
                               IPC_SHM_HAL3A_GET_RESULT_V1_ME_TCY_FST_BUFFER,
                               m_METCYFstBufferSize * sizeof(uint8_t));
      CheckError(
          (ret != 0), -1,
          "Unable to allocate shared memory for me tcy fst buffer, ret:%d",
          ret);
    }
    ret = m_pShmMgr->getShmInfo(ShmInfoMeTcyFstBuffer, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_GET_RESULT_V1_ME_TCY_FST_BUFFER);
    IPC_LOGD_IF(m_DbgLog, "ME TCY Fst Buffer, handle:%d, addr:%p, size:%d",
                ShmInfoMeTcyFstBuffer.mHandle, ShmInfoMeTcyFstBuffer.mAddr,
                m_METCYFstBufferSize);

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;
    pShmBuf->result.tone_result.setLtmDataShmInfo(ShmInfoLtmAlgoData);
    pShmBuf->result.tone_result.setTCYInShmInfo(ShmInfoMeTcyInBuffer);
    pShmBuf->result.tone_result.setTCYFstShmInfo(ShmInfoMeTcyFstBuffer);

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_i4SensorIdx, m_IPCUser, HAL3A_IPC_CMD_3A_GET_RESULT_V1,
        shmInfo.mHandle, IPC_GROUP_HAL3A_GROUP_GET_RESULT);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);

    /**
     * Step 4 : Handle data returned from server
     */

    // pShmBuf->result.copyTo(result);
  }

Exit:

  // PrintGetResultOutput(result);

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int32_t Hal3AIPCClient::Enable3ASetParam(const bool enable) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v1_0::Hal3A_Enable3ASetParam* pShmBuf = NULL;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_ENABLE_3A_SET_PARAM) &&
      (m_Hal3A != NULL)) {
    ret = m_Hal3A->Enable3ASetParam(enable);
  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_ENABLE_3A_SET_PARAM);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_Enable3ASetParam*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;
    pShmBuf->enable = enable;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_i4SensorIdx, m_IPCUser, HAL3A_IPC_CMD_3A_ENABLE_3A_SET_PARAM,
        shmInfo.mHandle, IPC_GROUP_HAL3A_GROUP_ENABLE_SET_PARAM);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);

    /**
     * Step 4 : Handle data returned from server
     */
  }
Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

int32_t Hal3AIPCClient::GetSensorStaticInfo(NSCam::SensorStaticInfo* info) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v1_0::Hal3A_GetSensorStaticInfo* pShmBuf = NULL;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  if ((m_DbgDirectCall & HAL3A_IPC_FUNC_MASK_GET_SENSOR_STATIC_INFO) &&
      (m_Hal3A != NULL)) {
    ret = m_Hal3A->GetSensorStaticInfo(info);
  } else {
    CheckError((m_bInited == false), -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                                IPC_SHM_HAL3A_GET_SENSOR_STATIC_INFO);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = (hal3a_v1_0::Hal3A_GetSensorStaticInfo*)shmInfo.mAddr;
    CheckError((pShmBuf == NULL), -1,
               "unable to get shared memory, sensorIdx:%d", m_i4SensorIdx);

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_i4SensorIdx;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_i4SensorIdx, m_IPCUser, HAL3A_IPC_CMD_3A_GET_SENSOR_STATIC_INFO,
        shmInfo.mHandle, IPC_GROUP_HAL3A_GROUP_GET_SENSOR_INFO);
    CheckError(
        (ret != 0), -1,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_i4SensorIdx, ret);

    /**
     * Step 4 : Handle data returned from server
     */
    pShmBuf->copyTo(info);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

int32_t Hal3AIPCClient::InitAOVDbUtil() {
  return 0;
}

uint32_t Hal3AIPCClient::GetAOVInitBufSize(
  const hal3a::v1_0::mtk_aov_init& init) {
  return 0;
}

void Hal3AIPCClient::GetAOVInitInfo(intptr_t p_buf, const uint32_t buf_size,
                                    const hal3a::v1_0::mtk_aov_init& init) {
  return;
}

int32_t Hal3AIPCClient::UnInitAOVDbUtil() {
  return 0;
}

int32_t Hal3AIPCClient::_GetStaticInfo(
    const uint32_t idx,
    mtk::hal3a::mtk_hal3a_static_info& info) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  hal3a_v2_0::Hal3A_GetStaticInfo* pShmBuf = NULL;

  IPC_LOGD_IF(m_DbgLog, "++, sensorIdx:%d", m_i4SensorIdx);

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get shared memory
   */

  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx,
                              IPC_SHM_HAL3A_GET_STATIC_INFO);
  CheckError((ret != 0), -1, "Can't get shared memory from shm manager, ret:%d",
             ret);

  pShmBuf = (hal3a_v2_0::Hal3A_GetStaticInfo*)shmInfo.mAddr;
  CheckError((pShmBuf == NULL), -1, "unable to get shared memory, sensorIdx:%d",
             m_i4SensorIdx);

  /**
   * Step 2 : Fill the input data into the shared memory.
   */

  pShmBuf->sensorIdx = m_i4SensorIdx;

  /**
   * Step 3 : IPC (Client -> Server)
   */

  ret = m_pIPCClient->requestSync(
      m_i4SensorIdx, m_IPCUser, HAL3A_IPC_CMD_3A_GET_STATIC_INFO,
      shmInfo.mHandle, IPC_GROUP_HAL3A_GROUP_COMMON);
  CheckError((ret != 0), -1,
             "Failed sending command to the server side., sensorIdx:%d, ret:%d",
             m_i4SensorIdx, ret);

  /**
   * Step 4 : Handle data returned from server
   */
  memcpy(&info, &(pShmBuf->info), sizeof(mtk::hal3a::mtk_hal3a_static_info));

Exit:

  IPC_LOGD_IF(m_DbgLog, "--, sensorIdx:%d", m_i4SensorIdx);

  return ret;
}

void Hal3AIPCClient::PrintInitInput(const mtk::hal3a::v1_0::mtk_3a_init& init) {
  if (m_DbgLog < 2) {
    return;
  }

  // sensor_static_info_array
  IPC_LOGD("sensor_static_info_array, size:%zu",
           init.sensor_static_info_array.size());

  for (uint32_t idx = 0; idx < init.sensor_static_info_array.size(); idx++) {
    IPC_LOGD(
        "index:%u, dev_id:%u, sensor_id:%u, module_id:%u, "
        "orientation:%u, info.sensorDevID:%u, info.sensorType:%u, "
        "info.sensorFormatOrder:%u",
        init.sensor_static_info_array[idx].index,
        init.sensor_static_info_array[idx].dev_id,
        init.sensor_static_info_array[idx].sensor_id,
        init.sensor_static_info_array[idx].module_id,
        init.sensor_static_info_array[idx].orientation,
        init.sensor_static_info_array[idx].info.sensorDevID,
        init.sensor_static_info_array[idx].info.sensorType,
        init.sensor_static_info_array[idx].info.sensorFormatOrder);
  }

  IPC_LOGD("sensor_init_dynamic_info, gain_iSO:%u, gain_step_unit:%u",
           init.sensor_init_dynamic_info.gain_iSO,
           init.sensor_init_dynamic_info.gain_step_unit);

  IPC_LOGD(
      "gyro_mv_size:%u, gyro_num_size:%u, is_vcm_support:%d, "
      "is_ircut_support:%d",
      init.gyro_mv_size, init.gyro_num_size, init.is_vcm_support,
      init.is_ircut_support);
}

void Hal3AIPCClient::PrintConfigInput(
    const mtk::hal3a::v1_0::mtk_3a_config& config) {
  if (m_DbgLog < 2) {
    return;
  }

  // control_config
  IPC_LOGD(
      "control_config, subsample_count:%u, request_count:%u, sensor_mode:%u, "
      "sensor_dev:%u, sensor_id:%u, sensor_tg_width:%u, sensor_tg_height:%u",
      config.control_config.subsample_count,
      config.control_config.request_count, config.control_config.sensor_mode,
      config.control_config.sensor_dev, config.control_config.sensor_id,
      config.control_config.sensor_tg_width,
      config.control_config.sensor_tg_height);

  IPC_LOGD("sensor_idx:%u, sensor_mode:%u", config.sensor_idx,
           config.sensor_mode);

  IPC_LOGD("tg_width:%u, tg_height:%u, feature_mode:%d, ae_target_mode:%d",
           config.tg_width, config.tg_height, config.feature_mode,
           config.ae_target_mode);
}

void Hal3AIPCClient::PrintDoCalculationInput(
    const mtk::hal3a::v1_0::mtk_3a_request& request) {
  if (m_DbgLog < 2) {
    return;
  }

  IPC_LOGD(
      "scenario:%d, flash_status:%d, "
      "previous_flash_type:%d, flash_type:%d",
      request.scenario, request.flash_status,
      request.previous_flash_type, request.flash_type);

  // stt_buf
  IPC_LOGD("stt_buf buf:0x%p, fd:%d", request.stt_buf.buf, request.stt_buf.fd);
  if (request.stt_buf.buf != nullptr) {
    IPC_LOGD(
        "stt_buf.buf => ae_awb_stats_enabled:%d, ltm_stats_enabled:%d, "
        "flk_stats_enabled:%d"
        ", tsf_stats_enabled:%d",  //, tncy_stats_enabled:%d",
        request.stt_buf.buf->ae_awb_stats_enabled,
        request.stt_buf.buf->ltm_stats_enabled,
        request.stt_buf.buf->flk_stats_enabled,
        request.stt_buf.buf->tsf_stats_enabled);
        // request.stt_buf.buf->tncy_stats_enabled);
    IPC_LOGD(
        "stt_buf.buf => aao_buf(%d, %d, 0x%p), aaho_buf(%d, %d, 0x%p), "
        "ltmso_buf(%d, %d, 0x%p)"
        ", flko_buf(%d, %d, 0x%p), tsfo_r1_buf(%d, %d, 0x%p), "
        "tsfo_r2_buf(%d, %d, 0x%p)",
        request.stt_buf.buf->ae_awb_stats.aao_buf.offset,
        request.stt_buf.buf->ae_awb_stats.aao_buf.size,
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
            request.stt_buf.buf->ae_awb_stats.aao_buf.offset,
        request.stt_buf.buf->ae_awb_stats.aaho_buf.offset,
        request.stt_buf.buf->ae_awb_stats.aaho_buf.size,
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
            request.stt_buf.buf->ae_awb_stats.aaho_buf.offset,
        request.stt_buf.buf->ltm_stats.ltmso_buf.offset,
        request.stt_buf.buf->ltm_stats.ltmso_buf.size,
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
            request.stt_buf.buf->ltm_stats.ltmso_buf.offset,
        request.stt_buf.buf->flk_stats.flko_buf.offset,
        request.stt_buf.buf->flk_stats.flko_buf.size,
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
            request.stt_buf.buf->flk_stats.flko_buf.offset,
        request.stt_buf.buf->tsf_stats.tsfo_r1_buf.offset,
        request.stt_buf.buf->tsf_stats.tsfo_r1_buf.size,
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
            request.stt_buf.buf->tsf_stats.tsfo_r1_buf.offset,
        request.stt_buf.buf->tsf_stats.tsfo_r1_buf.offset,
        request.stt_buf.buf->tsf_stats.tsfo_r1_buf.size,
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
            request.stt_buf.buf->tsf_stats.tsfo_r1_buf.offset);
  }

  IPC_LOGD("buf_info => request_id:%" PRIu64
           ", sof_timestamp:%" PRIu64
           ""
           ", flash_state:%d",
           request.buf_info.request_id,
           request.buf_info.sof_timestamp,
           request.buf_info.flash_state);

  // // afo_buf
  // IPC_LOGD("afo_buf buf:0x%p, fd:%d",
  // request.afo_buf.buf, request.afo_buf.fd);
  // if (request.afo_buf.buf != nullptr) {
  //   IPC_LOGD("afo_buf.buf => af_stats_enabled:%d",
  //            request.afo_buf.buf->af_stats_enabled);
  //   IPC_LOGD("afo_buf.buf => afo_buf(%d, %d, %p)",
  //            request.afo_buf.buf->af_stats.afo_buf.offset,
  //            request.afo_buf.buf->af_stats.afo_buf.size,
  //            reinterpret_cast<const uint8_t*>(request.afo_buf.buf) +
  //                request.afo_buf.buf->af_stats.afo_buf.offset);
  // }

  // IPC_LOGD("cmd_trigger_af:%d", request.cmd_trigger_af);
  IPC_LOGD(
      "focus_info => focus_position:%d, previous_focus_position:%d"
      ", moving_timestamp:%" PRId64 ", previous_moving_timestamp:%" PRId64 "",
      request.focus_info.focus_position,
      request.focus_info.previous_focus_position,
      request.focus_info.moving_timestamp,
      request.focus_info.previous_moving_timestamp);

  IPC_LOGD("ai3ao_buf => buf:%p, fd:%d", request.ai3ao_buf.buf,
           request.ai3ao_buf.fd);
  IPC_LOGD("ai3ao_buf.info => request_id:%" PRIu64,
           request.buf_info.request_id);

    IPC_LOGD("multi_camsv_buf => buf:%p, fd:%d", request.multi_camsv_buf[0].buf,
           request.multi_camsv_buf[0].fd);

  if (request.stt_buf.buf != nullptr) {
    const uint32_t* aao_buf = reinterpret_cast<const uint32_t*>(
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
        request.stt_buf.buf->ae_awb_stats.aao_buf.offset);
    IPC_LOGD("aao_buf content, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x", aao_buf[0],
             aao_buf[1], aao_buf[2], aao_buf[3], aao_buf[4]);
  }

#if 0
    // Dump partial data from aao buf
    if (hal3ADoCalculation.stt_buf.buf != nullptr) {
      uint8_t* addr = static_cast<uint8_t*>(hal3ADoCalculation.stt_buf.buf) +
                  hal3ADoCalculation.stt_buf.buf->ae_awb_stats.aao_buf.offset;
      IPC_LOGD("stt_buf.buf:0x%p, offset:0x%x, aaoBuf:0x%p, data",
        hal3ADoCalculation.stt_buf.buf,
        hal3ADoCalculation.stt_buf.buf->ae_awb_stats.aao_buf.offset, addr);
      for (int32_t i = 0; i < 20; i += 5) {
        IPC_LOGD("0x%02x 0x%02x 0x%02x 0x%02x 0x%02x",
          addr[i+0], addr[i+1], addr[i+2], addr[i+3], addr[i+4]);
      }
    }
    IPC_LOGD("info.request_id:%d", hal3ADoCalculation.buf_info.request_id);
#endif
}

void Hal3AIPCClient::PrintGetResultOutput(
    mtk::hal3a::v1_0::mtk_3a_result* const result) {
  if (m_DbgLog < 2) {
    return;
  }

  if (result == nullptr) {
    IPC_LOGD("result buffer is null");
    return;
  }

  IPC_LOGD(
      "ae_result, ae_stable:%d, "
      "sensor_flicker_adjustment:%d, "
      "ae_state:%u, flicker_state:%u, ae_face_diff_index:%d, "
      "auto_hdr_result:%d, "
      "sensor_sensitivity:%d, sensor_gain:%d, isp_gain:%d, lux_index:%d, "
      "sensor_frame_rate:%d, ae_lv_x10:%d, ae_lv_x10:%d, ev_comp:%d, "
      "sensor_exposure_time:%lld, sensor_frame_duration:%lld, "
      "sensor_exposure_line_count:%lld, area.size:%zu, iris_target_step:%u",
      result->ae_result.ae_stable,
      result->flk_result.sensor_flicker_adjustment, result->ae_result.ae_state,
      result->flk_result.flicker_state, result->ae_result.ae_face_diff_index,
      result->ae_result.auto_hdr_result, result->ae_result.sensor_sensitivity,
      result->ae_result.sensor_gain, result->ae_result.isp_gain,
      result->ae_result.lux_index, result->ae_result.sensor_frame_rate,
      result->ae_result.ae_real_lv_x10, result->ae_result.ae_real_lv_x10,
      result->ae_result.ev_comp, result->ae_result.sensor_exposure_time,
      result->ae_result.sensor_frame_duration,
      result->ae_result.sensor_exposure_line_count,
      result->ae_result.area.size(), result->ae_result.iris_target_step);

  IPC_LOGD("ai3a_result, v_finished_request_id.size:%zu",
           result->ai3a_result.v_finished_request_id.size());
}

int32_t Hal3AIPCClient::allocateDynamicShm(const char* name,
                                           IPC_SHM_TYPE shmType,
                                           uint32_t size) {
  int32_t ret = 0;
  char shmName[MAX_STRING_LENGTH];
  ShmMemAlloc shmMemAlloc;
  ShmMemInfo shmInfo;

  IPC_LOGD(
      "Allocating dynamic shm, m_i4SensorIdx:%d, name:%s, type:%d, size:%d",
      m_i4SensorIdx, name, shmType, size);

  // Release the existing shared memory
  ret = m_pShmMgr->getShmInfo(shmInfo, m_IPCUser, m_i4SensorIdx, shmType);
  if (ret == 0) {
    ret = m_pShmMgr->releaseShmMem(m_IPCUser, m_i4SensorIdx, shmType);
    if (ret != 0) {
      IPC_LOGE(
          "[sensorIdx:%d], unable to release the existing shared memory, "
          "type:%d",
          m_i4SensorIdx, shmType);
      return -1;
    }
  }

  int err = snprintf(shmName, MAX_STRING_LENGTH, "%s_%d", name, m_i4SensorIdx);
  if (err < 0) {
    IPC_LOGE(
        "[sensorIdx:%d], sprintf failed, type:%d",
        m_i4SensorIdx, shmType);
    return -1;
  }

  shmMemAlloc.name = shmName;
  shmMemAlloc.shmMemType = shmType;
  shmMemAlloc.size = size;

  return m_pShmMgr->allocateShmMem(m_IPCUser, m_i4SensorIdx, shmMemAlloc);
}

int32_t Hal3AIPCClient::getDynamicShm(int32_t sensorIdx,
                                      const char* name,
                                      IPC_SHM_TYPE shmType,
                                      int32_t fd,
                                      void* targetAddr,
                                      uint32_t targetSize,
                                      bool& outShmChanged,
                                      ShmMemInfo& outShmInfo) {
  int32_t ret = 0;

  outShmChanged = false;

  if (fd <= 0) {
    return 0;
  }

  ret = m_pShmMgr->getShmInfo(outShmInfo, m_IPCUser, sensorIdx, shmType, fd);
  if (ret != 0) {
    return -1;
  }

  // Check if shm changed.
  if (outShmInfo.mSize != targetSize ||
      outShmInfo.mFd != fd /* || outShmInfo.mAddr != targetAddr*/) {
    outShmChanged = true;
    IPC_LOGD("Shm changed, type:%d, fd(%d->%d), size(%u->%u), addr(%p->%p)",
             shmType, outShmInfo.mFd, fd, outShmInfo.mSize, targetSize,
             outShmInfo.mAddr, targetAddr);
    return -1;
  }

  return 0;
}

#ifdef USE_FAKE_MTK_IPC

void Hal3AIPCClient::StopIPCServer() {
  m_ServerRunning = false;
  m_IPCServerCV.notify_all();
}

void Hal3AIPCClient::IPCServerThreadLoop() {
  int32_t ret = 0;
  IIPCServer* pIPCServer;

  IPC_LOGD("++");

  std::unique_lock<std::mutex> lock(m_IPCServerMutex);

  m_ServerRunning = true;

  ICameraAlgorithm& cameraAlgo = CameraAlgorithmFactory::createInstance(
      CameraAlgorithmFactory::Backend::WRAPPER);

  pIPCServer =
      IPCServerFactory::getInstance(NSCam::ipc::wrapper::IPC_PLATFORM_TYPE_MTK);
  if (pIPCServer == NULL) {
    IPC_LOGE("Server, no IPC instance found");
    goto Exit;
  }

  cameraAlgo.open(pIPCServer->getCameraAlgorithmOps());
  ret = cameraAlgo.start();
  if (ret != 0) {
    IPC_LOGE("Server, can't start camera algo");
    goto Exit;
  }

  IPC_LOGD("IPC server thread ready.");
  do {
    m_IPCServerCV.wait(lock);
  } while (m_ServerRunning);

Exit:
  IPC_LOGD("--");
}

#endif

}  // namespace ipc
}  // namespace mtk
