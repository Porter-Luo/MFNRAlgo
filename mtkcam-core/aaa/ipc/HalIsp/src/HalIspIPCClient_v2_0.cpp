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
#define LOG_TAG "HalIspIPCClient"

#include <HalIspIPCClient.h>
#include <HalIspParam.h>
#include <IPCClientFactory.h>
#include <IPCCommon.h>
#include <common/include/Property.h>

#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace mtk {
namespace ipc {

/*
 * Shared Memory Definition
 */
static ShmMemAlloc gIPCClientShmMap[] = {
    {"/mtkHalIspCreate", IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_CREATE,
     sizeof(ShmMemCreateInstance)},
    {"/mtkHalIspDestroy", IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_DESTROY,
     sizeof(ShmMemDestroyInstance)},
    {"/mtkHalIspQueryVersion",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_QUERY_VERSION,
     sizeof(HalISP_QueryVersion)},
    {"/mtkHalIspQueryMajorVersion",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_QUERY_MAJOR_VERSION,
     sizeof(HalISP_QueryMajorVersion)},
    {"/mtkHalIspQueryMinorVersion",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_QUERY_MINOR_VERSION,
     sizeof(HalISP_QueryMinorVersion)},
    {"/mtkHalIspQueryPatchVersion",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_QUERY_PATCH_VERSION,
     sizeof(HalISP_QueryPatchVersion)},
    {"/mtkHalIspQueryVersionString",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_QUERY_VERSION_STRING,
     sizeof(HalISP_QueryVersionString)},
    {"/mtkHalIspGetCamSysMetaTuning",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_GET_CAMSYS_META_TUNING,
     sizeof(HalISP_GetCamSysMetaTuning)},
    {"/mtkHalIspGetImgSysMetaTuning",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_GET_IMGSYS_META_TUNING,
     sizeof(HalISP_GetImgSysMetaTuning)},
    {"/mtkHalIspGetImgSysMetaTuningShadingTable",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_SHADING_TABLE,
     MAX_SHADING_TABLE_SIZE},
    {"/mtkHalIspSendIspCtrl", IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_SEND_ISP_CTRL,
     sizeof(HalISP_SendIspCtrl)},
    {"/mtkHalIspQueryIspBufferInfo",
     IPC_SHM_HALISP_TYPE::IPC_SHM_HALISP_QUERY_ISP_BUFFER_INFO,
     sizeof(HalISP_QueryISPBufferInfo)},
};

std::shared_ptr<IHalIsp> HalIspIPCClientBase::createInstance(size_t sensor_dev,
                                                             size_t sensor_idx,
                                                             uint64_t user_id) {
  std::shared_ptr<HalIspIPCClient_v2_0> _halisp_inst =
      std::make_shared<HalIspIPCClient_v2_0>(sensor_idx, sensor_dev, user_id);
  _halisp_inst->init();
  return _halisp_inst;
}

HalIspIPCClientBase::HalIspIPCClientBase(const int32_t sensorIdx,
                                         const int32_t sensorDev,
                                         const uint64_t userId)
    : m_bInited(false),
      m_IPCUser(IPC_USER::IPC_USER_HALISP),
      m_SensorIdx(sensorIdx),
      m_SensorDev(sensorDev),
      m_UserId(userId),
      m_pShmMgr(NULL),
      m_pIPCClient(NULL),
      m_Id(m_IPCUser, sensorIdx, userId),
      m_DbgLog(0),
      m_DbgLogExeTime(0),
      m_DbgDirectCall(0),
      m_HalIsp(nullptr) {
  IPC_LOGD(
      "New IPC HalIsp client instance, sensorIdx:%d, sensorDev:%d, "
      "userId:%" PRIu64,
      m_SensorIdx, m_SensorDev, m_UserId);
}

HalIspIPCClientBase::~HalIspIPCClientBase() {
  int ret = 0;
  ShmMemInfo shmInfo;
  ShmMemDestroyInstance* shmDestroy;
  std::vector<IPC_SHM_TYPE> typeVec;

  if (m_pShmMgr == nullptr) {
    return;
  }

  IPC_LOGD(
      "Destroy IPC HalIsp client instance, sensorIdx:%d, sensorDev:%d, "
      "userId:%" PRIu64 ", this:%p",
      m_SensorIdx, m_SensorDev, m_UserId, this);

  /* Send a IPC command to destroy HalIsp instance in sandbox. */
  ret = m_pShmMgr->getShmInfo(shmInfo, m_Id, IPC_SHM_HALISP_DESTROY);
  if (ret != 0) {
    IPC_LOGE("Unable to get shared memory [%d], ret:%d", IPC_SHM_HALISP_DESTROY,
             ret);
    return;
  }

  shmDestroy = reinterpret_cast<ShmMemDestroyInstance*>(shmInfo.mAddr);
  shmDestroy->sensorIdx = m_SensorIdx;
  shmDestroy->sensorDev = m_SensorDev;
  shmDestroy->userId = m_UserId;
  ret = m_pIPCClient->destroyServerInstance(
      m_SensorIdx, m_IPCUser, shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_COMMON);
  if (ret != 0) {
    IPC_LOGE("Unable to destroy 3A instance on server side, ret:%d", ret);
    return;
  }

  // Un-Register all pre-defined shared memories.
  IPC_LOGD(
      "Release pre-allocated shm, sensorIdx:%d, sensorDev:%d, "
      "userId:%" PRIu64,
      m_SensorIdx, m_SensorDev, m_UserId);
  ret = m_pShmMgr->releaseShmMem(
      m_Id, gIPCClientShmMap, sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc));
  if (ret != 0) {
    IPC_LOGE("Unable to allocate all shared memories, ret:%d", ret);
  }

  IPC_LOGD(
      "Release dynamic shm, sensorIdx:%d, sensorDev:%d, "
      "userId:%" PRIu64,
      m_SensorIdx, m_SensorDev, m_UserId);
  typeVec.push_back(IPC_SHM_HALISP_GET_CAMSYS_META_TUNING_P1_META_BUFFER);
  typeVec.push_back(IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_CAMSYS_STT_BUFFER);
  typeVec.push_back(IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_IMGSYS_STT_BUFFER);
  typeVec.push_back(IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_IMGSYS_HIST_BUFFER);
  typeVec.push_back(IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_P2_META_BUFFER);
  for (int type = IPC_SHM_HALISP_EXT_BUFFER_BEGIN;
       type <= IPC_SHM_HALISP_EXT_BUFFER_END; type++) {
    typeVec.push_back((IPC_SHM_TYPE)type);
  }
  m_pShmMgr->releaseShmMem(m_Id, typeVec, false);
}

int HalIspIPCClientBase::init() {
  int ret = 0;
  uint32_t bufNum = 0;
  ShmMemInfo shmInfo;
  ShmMemCreateInstance* shmCreate;

  GET_PROP(IPC_HALISP_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  GET_PROP(IPC_HALISP_DEBUG_EXETIME_PROPERTY, m_DbgLogExeTime, 0);
  GET_PROP(IPC_HALISP_DIRECT_CALL_PROPERTY, m_DbgDirectCall, 0);
  IPC_LOGD("sensorIdx:%d, sensorDev:%d, userId:%" PRIu64
           ", "
           "m_DbgLog:%d, m_DbgLogExeTime:%d, m_DbgDirectCall:%d, this:%p",
           m_SensorIdx, m_SensorDev, m_UserId, m_DbgLog, m_DbgLogExeTime,
           m_DbgDirectCall, this);

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_bInited) {
    return 0;
  }

  m_pIPCClient =
      IPCClientFactory::getInstance(IPC_PLATFORM_TYPE::IPC_PLATFORM_TYPE_MTK);
  CheckError((m_pIPCClient == NULL), -1, "Unable to get the IPC client");

  ret = m_pIPCClient->init(m_SensorIdx);
  CheckError((ret != 0), -1, "Unable to initialize the IPC client");

  m_pShmMgr = IPCClientShmMgr::getInstance();
  if (m_pShmMgr == NULL) {
    IPC_LOGE("Unable to get the shared memory manager on client side.");
    return -1;
  }

  // Register all pre-defined shared memories.
  ret = m_pShmMgr->allocateAllShmMems(
      m_Id, gIPCClientShmMap, sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc));
  CheckError((ret != 0), -1, "Unable to allocate all shared memories, ret:%d",
             ret);

  /* Send a IPC command to create HalIsp instance in sandbox. */
  if (!(m_DbgDirectCall & HALISP_IPC_FUNC_MASK_CREATE)) {
    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id, IPC_SHM_HALISP_CREATE);
    CheckError((ret != 0), -1, "Unable to get shared memory [%d], ret:%d",
               IPC_SHM_HALISP_CREATE, ret);

    shmCreate = reinterpret_cast<ShmMemCreateInstance*>(shmInfo.mAddr);
    shmCreate->sensorIdx = m_SensorIdx;
    shmCreate->sensorDev = m_SensorDev;
    shmCreate->userId = m_UserId;
    ret = m_pIPCClient->createServerInstance(
        m_SensorIdx, m_IPCUser, shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_COMMON);
    CheckError((ret != 0), -1,
               "Unable to create 3A instance on server side, ret:%d", ret);
  }

  /* For debugging. Create HalIsp instance on the same process. */
  if (m_DbgDirectCall > 0) {
#if 0
    mtk::isphal::v1_0::IspInitControl initCtrl;

    initCtrl.sensor_dev = m_SensorDev;
    initCtrl.sensor_idx = m_SensorIdx;
    initCtrl.user_id = m_UserId;

    // IHalIsp has different format in v2 and v3
    // no more use IPC, so mark it
    m_HalIsp = IHalIsp::createInstance(m_SensorDev, m_SensorIdx, m_UserId);
#endif
    CheckError((m_HalIsp == NULL), -1,
               "unable to get HalIsp instance on server side.");
  }

  m_bInited = true;

  IPC_LOGD("sensorIdx:%d, sensorDev:%d, userId:%" PRIu64 ", init done",
           m_SensorIdx, m_SensorDev, m_UserId);

  return 0;
}

int HalIspIPCClientBase::config() {
  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);
  return 0;
}

mtk::isphal::Version HalIspIPCClientBase::queryVersion() const {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  HalISP_QueryVersion* pShmBuf = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_QVERSION) && (m_HalIsp != NULL)) {
    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);
    return m_HalIsp->queryVersion();
  } else {
    CheckError(m_bInited, mtk::isphal::ISPHAL_VERSION_UNDEF,
               "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id, IPC_SHM_HALISP_QUERY_VERSION);
    CheckError((ret != 0), mtk::isphal::ISPHAL_VERSION_UNDEF,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = reinterpret_cast<HalISP_QueryVersion*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      return mtk::isphal::Version::ISPHAL_VERSION_UNDEF;
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_QUERY_VERSION,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_COMMON);
    CheckError(
        (ret != 0), mtk::isphal::ISPHAL_VERSION_UNDEF,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_SensorIdx, ret);

    IPC_LOGD("version: %d", pShmBuf->version);

    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

    return pShmBuf->version;
  }
}

int HalIspIPCClientBase::queryMajorVersion() const {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  HalISP_QueryMajorVersion* pShmBuf = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_QMAJORVERSION) &&
      (m_HalIsp != NULL)) {
    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);
    return m_HalIsp->queryMajorVersion();
  } else {
    CheckError(m_bInited, -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id,
                                IPC_SHM_HALISP_QUERY_MAJOR_VERSION);
    CheckError((ret != 0), ret,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = reinterpret_cast<HalISP_QueryMajorVersion*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      return 0;
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_QUERY_MAJOR_VERSION,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_COMMON);
    CheckError(
        (ret != 0), ret,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_SensorIdx, ret);

    IPC_LOGD("major version: %d", pShmBuf->majorVersion);

    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

    return pShmBuf->majorVersion;
  }
}

int HalIspIPCClientBase::queryMinorVersion() const {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  HalISP_QueryMinorVersion* pShmBuf = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_QMINORVERSION) &&
      (m_HalIsp != NULL)) {
    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);
    return m_HalIsp->queryMinorVersion();
  } else {
    CheckError(m_bInited, -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id,
                                IPC_SHM_HALISP_QUERY_MINOR_VERSION);
    CheckError((ret != 0), ret,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = reinterpret_cast<HalISP_QueryMinorVersion*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      return 0;
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_QUERY_MINOR_VERSION,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_COMMON);
    CheckError(
        (ret != 0), ret,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_SensorIdx, ret);

    IPC_LOGD("minor version: %d", pShmBuf->minorVersion);

    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

    return pShmBuf->minorVersion;
  }
}

int HalIspIPCClientBase::queryPatchVersion() const {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  HalISP_QueryPatchVersion* pShmBuf = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_QPATCHVERSION) &&
      (m_HalIsp != NULL)) {
    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);
    return m_HalIsp->queryPatchVersion();
  } else {
    CheckError(m_bInited, -1, "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id,
                                IPC_SHM_HALISP_QUERY_PATCH_VERSION);
    CheckError((ret != 0), ret,
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = reinterpret_cast<HalISP_QueryPatchVersion*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      return 0;
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_QUERY_PATCH_VERSION,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_COMMON);
    CheckError(
        (ret != 0), ret,
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_SensorIdx, ret);

    IPC_LOGD("patch version: %d", pShmBuf->patchVersion);

    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

    return pShmBuf->patchVersion;
  }
}

std::string HalIspIPCClientBase::queryVersionString() const {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  HalISP_QueryVersionString* pShmBuf = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_QVERSIONSTRING) &&
      (m_HalIsp != NULL)) {
    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);
    return m_HalIsp->queryVersionString();
  } else {
    CheckError(m_bInited, "", "Invalid call before calling init()");

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id,
                                IPC_SHM_HALISP_QUERY_VERSION_STRING);
    CheckError((ret != 0), "",
               "Can't get shared memory from shm manager, ret:%d", ret);

    pShmBuf = reinterpret_cast<HalISP_QueryVersionString*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      return "";
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    /**
     * Step 3 : IPC (Client -> Server)
     */

    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_QUERY_VERSION_STRING,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_COMMON);
    CheckError(
        (ret != 0), "",
        "Failed sending command to the server side., sensorIdx:%d, ret:%d",
        m_SensorIdx, ret);

    IPC_LOGD("version string: %s", pShmBuf->versionString);

    IPC_LOGD_IF(m_DbgLog, "--");
    EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

    return pShmBuf->versionString;
  }
}

/*
 * V2.0
 */

HalIspIPCClient_v2_0::HalIspIPCClient_v2_0(const int32_t sensorIdx,
                                           const int32_t sensorDev,
                                           const uint64_t userId)
    : mtk::ipc::HalIspIPCClientBase(sensorIdx, sensorDev, userId) {}

HalIspIPCClient_v2_0::~HalIspIPCClient_v2_0() {}

bool HalIspIPCClient_v2_0::get3AResult(size_t sensor_idx,
                            uint64_t magic_num,
                            int32_t subsample_count,
                            mtk::isphal::v1_0::IspReadOnlyControl* cam_info_3a,
                            mtk::isphal::v1_0::IspBlockControl* cam_info,
                            int32_t i4DbCheckLogEn) {
  return 0;
}

int HalIspIPCClient_v2_0::getCamSysMetaTuning(HalIspTuningParamP1* tuning_param,
                                              HalIspReturnParamP1* p_return) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  ShmMemInfo shmInfoP1MetaBuf;
  HalISP_GetCamSysMetaTuning* pShmBuf = NULL;
  IPC_SHM_TYPE shmType;
  bool bShmChanged = false;
  std::string shmName;
  int32_t targetFd;
  void* targetAddr;
  uint32_t targetSize;
  ShmStatus shmStatus;
  std::vector<ShmMemDeAlloc> vecShmDeAlloc;
  std::vector<ShmMemInfo> vecShmAlloc;
  std::vector<ShmStatus> vecShmStatus;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "[%u, %llu] ++", m_SensorIdx, m_UserId);

  printCamSysMetaTuningInput(tuning_param);

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_GET_CAMSYS_META_TUNING) &&
      (m_HalIsp != NULL)) {
    ret = m_HalIsp->getCamSysMetaTuning(tuning_param, p_return);
  } else {
    std::lock_guard<std::mutex> lock(m_CamsysLock);

    if (m_bInited == false) {
      IPC_LOGE("Invalid call before calling init()");
      ret = -1;
      goto Exit;
    }

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id,
                                IPC_SHM_HALISP_GET_CAMSYS_META_TUNING);
    if (ret != 0) {
      IPC_LOGE("Can't get shared memory from shm manager, ret:%d", ret);
      ret = -1;
      goto Exit;
    }

    pShmBuf = reinterpret_cast<HalISP_GetCamSysMetaTuning*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      ret = -1;
      goto Exit;
    }

    // Camsys Stt.
    shmType = IPC_SHM_HALISP_GET_CAMSYS_META_TUNING_P1_META_BUFFER;
    shmName = "/mtkHalIspGetCamSysMetaTuningMetaBuffer";
    targetFd = p_return->tuning_data->p1_meta_buffer.getFd();
    targetAddr =
        reinterpret_cast<void*>(p_return->tuning_data->p1_meta_buffer.getVa());
    targetSize = p_return->tuning_data->p1_meta_buffer.getBufferSize();
    ret = getDynamicShm(m_SensorIdx, shmName, shmType, targetFd, targetAddr,
                        targetSize, vecShmAlloc, shmStatus.shmInfoExists,
                        bShmChanged, shmStatus.shmInfo);

    // Register shm.
    if (vecShmAlloc.size() > 0) {
      ret = m_pShmMgr->registerShmMem(m_Id, vecShmAlloc);
      CheckError((ret != 0), -1,
                 "unable to register dynamic shm, sensor:%d, size:%zu",
                 m_SensorIdx, vecShmAlloc.size());
    }

    // Get shm again.
    if (shmStatus.shmInfoExists == false) {
      shmType = IPC_SHM_HALISP_GET_CAMSYS_META_TUNING_P1_META_BUFFER;
      targetFd = p_return->tuning_data->p1_meta_buffer.getFd();
      ret = m_pShmMgr->getShmInfo(shmStatus.shmInfo, m_Id, shmType, targetFd);
      CheckError((ret != 0), -1,
                 "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                 m_SensorIdx, shmType, targetFd);
    }
    pShmBuf->returnParam.tuning_data.p1_meta_buffer.handle =
        shmStatus.shmInfo.mHandle;

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    pShmBuf->tuningParam = tuning_param;
    pShmBuf->returnParam.tuning_data = p_return->tuning_data;

    /**
     * Step 3 : IPC (Client -> Server)
     */
    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_GET_CAMSYS_META_TUNING,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_GET_CAMSYS);
    if (ret != 0) {
      IPC_LOGE(
          "Failed sending command to the server side., sensorIdx:%d, ret:%d",
          m_SensorIdx, ret);
      ret = -1;
      goto Exit;
    }

    /**
     * Step 4 : Handle data returned from server
     */

    // The values in pShmBuf->tuningParam.cam_info have been overwritten by
    // HalISP.
    memcpy(tuning_param->cam_info, &(pShmBuf->tuningParam.cam_info),
           sizeof(mtk::isphal::v1_0::IspPerframeControl));

    pShmBuf->returnParam.copyToClient(p_return);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "[%u, %llu] --", m_SensorIdx, m_UserId);
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int HalIspIPCClient_v2_0::dump4CamSysModule(
    HalIspTuningParamP1* tuning_param,
    HalIspReturnParamP1* p_return) {
    return 0;
}

int HalIspIPCClient_v2_0::reportStatus4CamSys(
    HalIspTuningParamP1* tuning_param,
    HalIspReturnParamP1* p_return) {
    return 0;
}


int HalIspIPCClient_v2_0::getImgSysMetaTuning(
    HalIspTuningParamDip* tuning_param,
    HalIspReturnParamDip* p_return) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  ShmMemInfo shmInfoShadingTable;
  HalISP_GetImgSysMetaTuning* pShmBuf = NULL;
  mtk::isphal::Buffer* pP2MetaBuf = NULL;
  IPC_SHM_TYPE shmType;
  bool bShmChanged = false;
  std::string shmName;
  int32_t targetFd;
  void* targetAddr;
  uint32_t targetSize;
  std::vector<ShmMemDeAlloc> vecShmDeAlloc;
  std::vector<ShmMemInfo> vecShmAlloc;
  std::vector<ShmStatus> vecShmStatusCamsysStt;
  std::vector<ShmStatus> vecShmStatusImgsysStt;
  std::vector<ShmStatus> vecShmStatusImgsysHist;
  std::vector<std::vector<ShmStatus>> vecShmStatusReserved;
  std::vector<ShmStatus> vecShmStatusP2Meta;
  uint32_t idx_1, idx_2 = 0;

  std::lock_guard<std::mutex> lock(m_ImgsysLock);
  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);

  IPC_LOGD_IF(m_DbgLog, "[%u, %llu] this:%p ++", m_SensorIdx, m_UserId, this);
  printImgSysMetaTuningInput(tuning_param, p_return);

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_GET_IMGSYS_META_TUNING) &&
      (m_HalIsp != NULL)) {
    ret = m_HalIsp->getImgSysMetaTuning(tuning_param, p_return);
  } else {
    if (m_bInited == false) {
      IPC_LOGE("Invalid call before calling init()");
      ret = -1;
      goto Exit;
    }

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id,
                                IPC_SHM_HALISP_GET_IMGSYS_META_TUNING);
    if (ret != 0) {
      IPC_LOGE("Can't get shared memory from shm manager, ret:%d", ret);
      ret = -1;
      goto Exit;
    }

    pShmBuf = reinterpret_cast<HalISP_GetImgSysMetaTuning*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      ret = -1;
      goto Exit;
    }

    // Check tuning_stat size enough
    if (tuning_param->tuning_stat.size() >
        MAX_TUNING_PARAM_DIP_TUNING_STAT_NUM) {
      IPC_LOGE("Size mismatch, tuning_stat, %d<%zu",
               MAX_TUNING_PARAM_DIP_TUNING_STAT_NUM,
               tuning_param->tuning_stat.size());
      ret = -1;
      goto Exit;
    }

    for (const mtk::isphal::IspTuningStatisticsP2* item :
         tuning_param->tuning_stat) {
      ShmStatus shmStatus;

      // Camsys Stt.
      shmType = IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_CAMSYS_STT_BUFFER;
      shmName = "/mtkHalIspGetImgSysMetaTuningCamsysStt";
      targetFd = item->camsys_statistics.getFd();
      targetAddr = reinterpret_cast<void*>(item->camsys_statistics.getVa());
      targetSize = item->camsys_statistics.getBufferSize();
      ret = getDynamicShm(m_SensorIdx, shmName, shmType, targetFd, targetAddr,
                          targetSize, vecShmAlloc, shmStatus.shmInfoExists,
                          bShmChanged, shmStatus.shmInfo);
      vecShmStatusCamsysStt.push_back(shmStatus);

      // Imgsys Stt.
      shmType = IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_IMGSYS_STT_BUFFER;
      shmName = "/mtkHalIspGetImgSysMetaTuningImgsysStt";
      targetFd = item->imgsys_statistics.getFd();
      targetAddr = reinterpret_cast<void*>(item->imgsys_statistics.getVa());
      targetSize = item->imgsys_statistics.getBufferSize();
      ret = getDynamicShm(m_SensorIdx, shmName, shmType, targetFd, targetAddr,
                          targetSize, vecShmAlloc, shmStatus.shmInfoExists,
                          bShmChanged, shmStatus.shmInfo);
      vecShmStatusImgsysStt.push_back(shmStatus);

      // Imgsys Hist.
      shmType = IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_IMGSYS_HIST_BUFFER;
      shmName = "/mtkHalIspGetImgSysMetaTuningImgsysHist";
      targetFd = item->imgsys_hist_buffer.getFd();
      targetAddr = reinterpret_cast<void*>(item->imgsys_hist_buffer.getVa());
      targetSize = item->imgsys_hist_buffer.getBufferSize();
      ret = getDynamicShm(m_SensorIdx, shmName, shmType, targetFd, targetAddr,
                          targetSize, vecShmAlloc, shmStatus.shmInfoExists,
                          bShmChanged, shmStatus.shmInfo);
      vecShmStatusImgsysHist.push_back(shmStatus);

      // Reserved
      std::vector<ShmStatus> shmStatusVec;
      for (auto& it : item->reserved) {
        const mtk::isphal::Buffer& buffer = it.second;
        ret = mapExtBufShmType(it.first, shmType);
        CheckError((ret != 0), -1, "Unknown isp ext buf, sensor:%d, type:%d",
                   m_SensorIdx, it.first);
        shmName = "/mtkHalIspGetImgSysMetaTuningExtBuf";
        targetFd = buffer.getFd();
        targetAddr = reinterpret_cast<void*>(buffer.getVa());
        targetSize = buffer.getBufferSize();
        ret = getDynamicShm(m_SensorIdx, shmName, shmType, targetFd, targetAddr,
                            targetSize, vecShmAlloc, shmStatus.shmInfoExists,
                            bShmChanged, shmStatus.shmInfo);
        shmStatusVec.push_back(shmStatus);
      }
      vecShmStatusReserved.push_back(shmStatusVec);
    }

    // P2 Meta Buf
    for (const mtk::isphal::IspTuningBufferP2* item : p_return->tuning_data) {
      ShmStatus shmStatus;

      shmType = IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_P2_META_BUFFER;
      shmName = "/mtkHalIspGetImgSysMetaTuningP2MetaBuf";
      targetFd = item->p2_meta_buffer.getFd();
      targetAddr = reinterpret_cast<void*>(item->p2_meta_buffer.getVa());
      targetSize = item->p2_meta_buffer.getBufferSize();
      ret = getDynamicShm(m_SensorIdx, shmName, shmType, targetFd, targetAddr,
                          targetSize, vecShmAlloc, shmStatus.shmInfoExists,
                          bShmChanged, shmStatus.shmInfo);
      vecShmStatusP2Meta.push_back(shmStatus);
    }

    // Register shm.
    if (vecShmAlloc.size() > 0) {
      ret = m_pShmMgr->registerShmMem(m_Id, vecShmAlloc);
      CheckError((ret != 0), -1,
                 "unable to register dynamic shm, sensor:%d, size:%zu",
                 m_SensorIdx, vecShmAlloc.size());
    }

    // Get shm again.
    idx_1 = 0;
    for (const mtk::isphal::IspTuningStatisticsP2* item :
         tuning_param->tuning_stat) {
      ShmStatus shmStatus = vecShmStatusCamsysStt[idx_1];
      std::vector<ShmStatus> shmStatusVec;

      // Camsys Stt.
      shmStatus = vecShmStatusCamsysStt[idx_1];
      if (shmStatus.shmInfoExists == false) {
        shmType = IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_CAMSYS_STT_BUFFER;
        targetFd = item->camsys_statistics.getFd();
        targetSize = item->camsys_statistics.getBufferSize();
        ret = m_pShmMgr->getShmInfo(shmStatus.shmInfo, m_Id, shmType, targetFd);
        CheckError((ret != 0), -1,
                   "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                   m_SensorIdx, shmType, targetFd);
      }
      pShmBuf->tuningParam.tuning_stat[idx_1].camsys_statistics.handle =
          shmStatus.shmInfo.mHandle;

      IPC_LOGD_IF(m_DbgLog,
                  "Camsys Stt, idx:%u, fd:%d, va:%p, handle:%d, size:%d",
                  idx_1, shmStatus.shmInfo.mFd, shmStatus.shmInfo.mAddr,
                  shmStatus.shmInfo.mHandle, shmStatus.shmInfo.mSize);

      // Imgsys Stt.
      shmStatus = vecShmStatusImgsysStt[idx_1];
      if (shmStatus.shmInfoExists == false) {
        shmType = IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_IMGSYS_STT_BUFFER;
        targetFd = item->imgsys_statistics.getFd();
        ret = m_pShmMgr->getShmInfo(shmStatus.shmInfo, m_Id, shmType, targetFd);
        CheckError((ret != 0), -1,
                   "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                   m_SensorIdx, shmType, targetFd);
      }
      pShmBuf->tuningParam.tuning_stat[idx_1].imgsys_statistics.handle =
          shmStatus.shmInfo.mHandle;

      IPC_LOGD_IF(m_DbgLog,
                  "Imgsys Stt, idx:%u, fd:%d, va:%p, handle:%d, size:%d",
                  idx_1, shmStatus.shmInfo.mFd, shmStatus.shmInfo.mAddr,
                  shmStatus.shmInfo.mHandle, shmStatus.shmInfo.mSize);

      // Imgsys Hist.
      shmStatus = vecShmStatusImgsysHist[idx_1];
      if (shmStatus.shmInfoExists == false) {
        shmType = IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_IMGSYS_HIST_BUFFER;
        targetFd = item->imgsys_hist_buffer.getFd();
        ret = m_pShmMgr->getShmInfo(shmStatus.shmInfo, m_Id, shmType, targetFd);
        CheckError((ret != 0), -1,
                   "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                   m_SensorIdx, shmType, targetFd);
      }
      pShmBuf->tuningParam.tuning_stat[idx_1].imgsys_hist_buffer.handle =
          shmStatus.shmInfo.mHandle;

      IPC_LOGD_IF(m_DbgLog,
                  "Imgsys Hist, idx:%u, fd:%d, va:%p, handle:%d, size:%d",
                  idx_1, shmStatus.shmInfo.mFd, shmStatus.shmInfo.mAddr,
                  shmStatus.shmInfo.mHandle, shmStatus.shmInfo.mSize);

      // Reserved
      idx_2 = 0;
      shmStatusVec = vecShmStatusReserved[idx_1];
      pShmBuf->tuningParam.tuning_stat[idx_1].reserved_size = 0;
      for (auto& it : item->reserved) {
        shmStatus = shmStatusVec[idx_2];
        const mtk::isphal::Buffer& buffer = it.second;
        ret = mapExtBufShmType(it.first, shmType);
        CheckError((ret != 0), -1, "Unknown isp ext buf, sensor:%d, type:%d",
                   m_SensorIdx, it.first);
        if (shmStatus.shmInfoExists == false) {
          targetFd = buffer.getFd();
          ret =
              m_pShmMgr->getShmInfo(shmStatus.shmInfo, m_Id, shmType, targetFd);
          CheckError((ret != 0), -1,
                     "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                     m_SensorIdx, shmType, targetFd);
        }

        IPC_LOGD_IF(
            m_DbgLog,
            "IspExt Buf, type:(%d, %d), fd:%d, va:%p, handle:%d, size:%d",
            it.first, shmType, shmStatus.shmInfo.mFd, shmStatus.shmInfo.mAddr,
            shmStatus.shmInfo.mHandle, shmStatus.shmInfo.mSize);

        pShmBuf->tuningParam.tuning_stat[idx_1].reserved[idx_2].bufType =
            it.first;
        pShmBuf->tuningParam.tuning_stat[idx_1].reserved[idx_2].buffer.handle =
            shmStatus.shmInfo.mHandle;
        pShmBuf->tuningParam.tuning_stat[idx_1].reserved_size = ++idx_2;
      }

      idx_1++;
    }
    pShmBuf->tuningParam.imgsys_info_size = tuning_param->imgsys_info.size();
    pShmBuf->tuningParam.tuning_stat_size = tuning_param->tuning_stat.size();

    // P2 Meta
    idx_1 = 0;
    for (const mtk::isphal::IspTuningBufferP2* item : p_return->tuning_data) {
      ShmStatus shmStatus = vecShmStatusP2Meta[idx_1];
      if (shmStatus.shmInfoExists == false) {
        shmType = IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_P2_META_BUFFER;
        targetFd = item->p2_meta_buffer.getFd();
        ret = m_pShmMgr->getShmInfo(shmStatus.shmInfo, m_Id, shmType, targetFd);
        CheckError((ret != 0), -1,
                   "unable to get dynamic shm, sensor:%d, type:%d, fd:%d",
                   m_SensorIdx, shmType, targetFd);
      }

      pShmBuf->returnParam.tuning_data[idx_1].p2_meta_buffer.handle =
          shmStatus.shmInfo.mHandle;
      pShmBuf->returnParam.tuning_data[idx_1] = p_return->tuning_data[idx_1];

      IPC_LOGD_IF(m_DbgLog, "P2 Meta Buf, fd:%d, va:%p, handle:%d, size:%d",
                  shmStatus.shmInfo.mFd, shmStatus.shmInfo.mAddr,
                  pShmBuf->returnParam.tuning_data[idx_1].p2_meta_buffer.handle,
                  shmStatus.shmInfo.mSize);
      idx_1++;
    }

    // Shading Table
    ret = m_pShmMgr->getShmInfo(
        shmInfoShadingTable, m_Id,
        IPC_SHM_HALISP_GET_IMGSYS_META_TUNING_SHADING_TABLE);
    if (ret != 0) {
      IPC_LOGE(
          "Can't get shared memory for shading table from shm manager, ret:%d",
          ret);
      ret = -1;
      goto Exit;
    }
    pShmBuf->tuningParam.shading_table =
        static_cast<uint8_t*>(shmInfoShadingTable.mAddr);
    pShmBuf->tuningParam.shading_table_handle = shmInfoShadingTable.mHandle;

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    pShmBuf->tuningParam = tuning_param;
    pShmBuf->returnParam = *p_return;

    /**
     * Step 3 : IPC (Client -> Server)
     */
    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_GET_IMGSYS_META_TUNING,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_GET_IMGSYS);
    if (ret != 0) {
      IPC_LOGE(
          "Failed sending command to the server side., sensorIdx:%d, ret:%d",
          m_SensorIdx, ret);
      ret = -1;
      goto Exit;
    }

    /**
     * Step 4 : Handle data returned from server
     */

    // The values in pShmBuf->tuningParam.cam_info have been overwritten by
    // HalISP.
    memcpy(&(tuning_param->cam_info), &(pShmBuf->tuningParam.cam_info),
           sizeof(mtk::isphal::v1_0::IspPerframeControl));

    pShmBuf->returnParam.copyToClient(p_return);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "[%u, %llu] --", m_SensorIdx, m_UserId);
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int HalIspIPCClient_v2_0::sendIspCtrl(
    mtk::isphal::v1_0::kISPCtrl_HalIsp_T eISPCtrl,
    intptr_t iArg1,
    uint32_t sizeArg1,
    intptr_t iArg2,
    uint32_t sizeArg2) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  HalISP_SendIspCtrl* pShmBuf = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_SEND_ISP_CTRL) &&
      (m_HalIsp != NULL)) {
    ret = m_HalIsp->sendIspCtrl(eISPCtrl, iArg1, sizeArg1, iArg2, sizeArg2);
  } else {
    std::lock_guard<std::mutex> lock(m_Lock);

    if (m_bInited == false) {
      IPC_LOGE("Invalid call before calling init()");
      ret = -1;
      goto Exit;
    }

    IPC_LOGD("HalISPClient, sendIspCtrl(), eISPCtrl:%d, arg1:%" PRIxPTR ", "
             "arg2:%" PRIxPTR "",
             eISPCtrl, iArg1, iArg2);

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id, IPC_SHM_HALISP_SEND_ISP_CTRL);
    if (ret != 0) {
      IPC_LOGE("Can't get shared memory from shm manager, ret:%d", ret);
      ret = -1;
      goto Exit;
    }

    pShmBuf = reinterpret_cast<HalISP_SendIspCtrl*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      ret = -1;
      goto Exit;
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    pShmBuf->ctrl.setForServer(eISPCtrl, iArg1, sizeArg1, iArg2, sizeArg2);

    /**
     * Step 3 : IPC (Client -> Server)
     */
    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_SEND_ISP_CTRL,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_SEND_ISP_CTRL);
    if (ret != 0) {
      IPC_LOGE(
          "Failed sending command to the server side., sensorIdx:%d, ret:%d",
          m_SensorIdx, ret);
      ret = -1;
      goto Exit;
    }

    /**
     * Step 4 : Handle data returned from server
     */
    pShmBuf->ctrl.getFromServer(eISPCtrl, iArg1, sizeArg1, iArg2, sizeArg2);
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

bool HalIspIPCClient_v2_0::queryISPBufferInfo(mtk_isp_buf_info* bufferInfo) {
  int32_t ret = 0;
  ShmMemInfo shmInfo;
  HalISP_QueryISPBufferInfo* pShmBuf = NULL;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if ((m_DbgDirectCall & HALISP_IPC_FUNC_MASK_QUERY_ISP_BUF_INFO) &&
      (m_HalIsp != NULL)) {
    ret = m_HalIsp->queryISPBufferInfo(bufferInfo) ? 0 : -1;
  } else {
    if (m_bInited == false) {
      IPC_LOGE("Invalid call before calling init()");
      ret = 0;
      goto Exit;
    }

    /**
     * Step 1 : Get shared memory
     */

    ret = m_pShmMgr->getShmInfo(shmInfo, m_Id,
                                IPC_SHM_HALISP_QUERY_ISP_BUFFER_INFO);
    if (ret != 0) {
      IPC_LOGE("Can't get shared memory from shm manager, ret:%d", ret);
      ret = 0;
      goto Exit;
    }

    pShmBuf = reinterpret_cast<HalISP_QueryISPBufferInfo*>(shmInfo.mAddr);
    if (pShmBuf == NULL) {
      IPC_LOGE("unable to get shared memory, sensorIdx:%d", m_SensorIdx);
      ret = 0;
      goto Exit;
    }

    /**
     * Step 2 : Fill the input data into the shared memory.
     */

    pShmBuf->sensorIdx = m_SensorIdx;
    pShmBuf->sensorDev = m_SensorDev;

    /**
     * Step 3 : IPC (Client -> Server)
     */
    ret = m_pIPCClient->requestSync(
        m_SensorIdx, m_IPCUser, (uint32_t)HALISP_IPC_CMD_QUERY_ISP_BUFFER_INFO,
        shmInfo.mHandle, IPC_GROUP_HALISP_GROUP_QUERY_BUFFER_INFO);
    if (ret != 0) {
      IPC_LOGE(
          "Failed sending command to the server side., sensorIdx:%d, ret:%d",
          m_SensorIdx, ret);
      ret = false;
      goto Exit;
    }

    /**
     * Step 4 : Handle data returned from server
     */
    memcpy(bufferInfo, &(pShmBuf->bufferInfo), sizeof(pShmBuf->bufferInfo));
  }

Exit:

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return (ret == 0) ? true : false;
}

bool HalIspIPCClient_v2_0::setFDInfo2Ctrl(
  mtk::isphal::v1_0::IspPerframeControl& rP1CamInfo, void* prFaces) {
  // Leave the implementation to the derived class.
  return true;
}



int32_t HalIspIPCClientBase::getDynamicShm(int32_t sensorIdx,
                                           const char* name,
                                           IPC_SHM_TYPE shmType,
                                           int32_t fd,
                                           void* targetAddr,
                                           uint32_t targetSize,
                                           ShmMemInfo& outShmInfo) {
  int32_t ret = 0;
  bool bNoShm = false;

  if (fd == -1 || targetSize == 0) {
    return 0;
  }

  ret = m_pShmMgr->getShmInfo(outShmInfo, m_Id, shmType, fd);
  if (ret != 0) {
    bNoShm = true;
    IPC_LOGD_IF(m_DbgLog,
                "sensorIdx:%d, shmType:%d, fd:%d, targetAddr:%p, "
                "targetSize:%d, name:%s needs to register shm",
                sensorIdx, shmType, fd, targetAddr, targetSize, name);
  }

  if ((bNoShm == true || outShmInfo.mSize != targetSize ||
       outShmInfo.mFd != fd /* || outShmInfo.mAddr != targetAddr*/) &&
      targetSize > 0 && fd != -1) {
    IPC_LOGD_IF(m_DbgLog,
                "Re-registering shared memory, sensorIdx:%d, bNoShm:%d, "
                "type:%d, fd:%d->%d, size:%d->%d, addr:%p->%p, name:%s",
                sensorIdx, bNoShm, shmType, outShmInfo.mFd, fd,
                outShmInfo.mSize, targetSize, outShmInfo.mAddr, targetAddr,
                name);

    ret = m_pShmMgr->releaseShmMem(m_Id, shmType,
                                   false /* no need to free memory */, fd);
    CheckError((ret != 0), -1,
               "unable to release previous dynamic shm, sensor:%d, type:%d",
               sensorIdx, shmType);

    ret = m_pShmMgr->registerShmMem(m_Id, shmType, name, fd, targetSize,
                                    targetAddr, outShmInfo);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);
  }

  return 0;
}

int32_t HalIspIPCClientBase::getDynamicShm(
    int32_t sensorIdx,
    std::string name,
    IPC_SHM_TYPE shmType,
    int32_t fd,
    void* targetAddr,
    uint32_t targetSize,
    std::vector<ShmMemInfo>& outVecShmAlloc,
    bool& outShmInfoExist,
    bool& outShmChanged,
    ShmMemInfo& outShmInfo) {
  int32_t ret = 0;

  bool needToRegister = false;
  outShmChanged = false;

  if (fd == -1 || targetSize == 0) {
    memset(&outShmInfo, 0, sizeof(outShmInfo));
    outShmInfoExist = true;
    return 0;
  }

  ret = m_pShmMgr->getShmInfo(outShmInfo, m_Id, shmType, fd);
  if (ret != 0) {
    needToRegister = true;
  }

  // Check if shm changed.
  if (outShmInfo.mSize != targetSize ||
      outShmInfo.mFd != fd /* || outShmInfo.mAddr != targetAddr*/) {
    outShmChanged = true;
    needToRegister = true;
    IPC_LOGD_IF(
        m_DbgLog,
        "Shm changed, type:%d, fd(%d->%d), size(%u->%u), addr(%p->%p)",
        shmType, outShmInfo.mFd, fd, outShmInfo.mSize, targetSize,
        outShmInfo.mAddr, targetAddr);
  }

  if (needToRegister == true) {
    outShmInfoExist = false;

    IPC_LOGD_IF(
        m_DbgLog,
        "need to register dynamic buffer, type:%d, fd:%d, bShmChanged:%d",
        shmType, fd, outShmChanged);
    outVecShmAlloc.emplace_back(name, shmType, targetSize, fd, targetAddr);
  }

  return 0;
}

int32_t HalIspIPCClientBase::mapExtBufShmType(mtk::isphal::kISPExtBuf bufType,
                                              IPC_SHM_TYPE& shmType) {
  int32_t ret = 0;

  switch (bufType) {
    case mtk::isphal::kISPExtBif_DualSyncInfo:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_DUAL_SYNC_INFO;
      break;
    case mtk::isphal::kISPExtBif_LtmSetting:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_LTM_SETTING;
      break;
    case mtk::isphal::kISPExtBif_CcmSetting:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_CCM_SETTING;
      break;
    case mtk::isphal::kISPExtBif_IN_HWME_STAT_0:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_HWME_STAT0;
      break;
    case mtk::isphal::kISPExtBif_IN_HWME_STAT_1:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_HWME_STAT1;
      break;
    case mtk::isphal::kISPExtBif_IN_HWME_MODE_0_TUN_BUF:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_HWME_MODE0_TUNE_BUF;
      break;
    case mtk::isphal::kISPExtBif_IN_FWME_FST:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_FWME_FST;
      break;
    case mtk::isphal::kISPExtBif_IN_FWMM_MMG_FBFST:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_FWMM_MMG_FBFST;
      break;
    case mtk::isphal::kISPExtBif_IN_FWMM_MMG_RST:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_FWMM_MMG_RST;
      break;
    case mtk::isphal::kISPExtBif_IN_MEMM_MMG_FST:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_MEMM_MMG_FST;
      break;
    case mtk::isphal::kISPExtBif_IN_WPE_BW_INFO:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_WPE_BW_INFO;
      break;
    case mtk::isphal::kISPExtBif_IN_GYRO_MV:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_GYRO_MV;
      break;
    case mtk::isphal::kISPExtBif_IN_EIS_MV:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_EIS_MV;
      break;
    case mtk::isphal::kISPExtBif_IN_CSMCSO:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_CSMCSO;
      break;
    case mtk::isphal::kISPExtBif_IN_STREAMING_CSMCSO:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_STREAMING_CSMCSO;
      break;
    case mtk::isphal::kISPExtBif_IN_AI_CAPTURE_INFO:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_AI_COLOR_CAPTURE_INFO;
      break;
    case mtk::isphal::kISPExtBif_IN_AI_STREAMING_INFO:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_IN_AI_COLOR_STREAMING_INFO;
      break;
    case mtk::isphal::kISPExtBif_OUT_FWME_FST:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_OUT_FWME_FST;
      break;
    case mtk::isphal::kISPExtBif_OUT_FWMM_MMG_FBFST:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_OUT_FWMM_MMG_FBST;
      break;
    case mtk::isphal::kISPExtBif_OUT_FWMM_MMG_RST:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_OUT_FWMM_MMG_RST;
      break;
    case mtk::isphal::kISPExtBif_OUT_MEMM_MMG_FST:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_OUT_MEMM_MMG_FST;
      break;
    case mtk::isphal::kISPExtBif_OUT_FWMM_MIL:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_OUT_FWMM_MMG_MIL;
      break;
    case mtk::isphal::kISPExtBif_OUT_CSMCI:
      shmType = IPC_SHM_HALISP_EXT_BUFFER_OUT_CSMCI;
      break;
    default:
      ret = -1;
      shmType = IPC_SHM_UNKNOWN;
  }

  return ret;
}

void HalIspIPCClientBase::printCamSysMetaTuningInput(
    HalIspTuningParamP1* tuning_param) {
  if (m_DbgLog < 2) {
    return;
  }

  if (tuning_param == nullptr) {
    IPC_LOGD("input tuning_param is null");
    return;
  }

  IPC_LOGD(
      "magic_num:0x%" PRIx64 ", subsample_count:%d, capture_mode:%d, "
      "cam_info:%p, frontal_bin_info:%d, tuning_stat:%p",
      tuning_param->magic_num, tuning_param->subsample_count,
      tuning_param->capture_mode, tuning_param->cam_info,
      tuning_param->frontal_bin_info, tuning_param->tuning_stat);

  if (tuning_param->cam_info != nullptr) {
    IPC_LOGD(
        "u8Id:%llu, keep_tuning:%d, i4_sensor_id:%d, i4ZoomRatio_x100:%d, "
        "fgFDEnable:%d, rMapping_Info(%u, %u, %u, %u, %u), "
        "ImageDescriptor(%zu, %zu, %d)",
        tuning_param->cam_info->u8Id, tuning_param->cam_info->keep_tuning,
        tuning_param->cam_info->i4_sensor_id,
        tuning_param->cam_info->i4ZoomRatio_x100,
        tuning_param->cam_info->fgFDEnable,
        tuning_param->cam_info->rMapping_Info.eFeature,
        tuning_param->cam_info->rMapping_Info.eStage,
        tuning_param->cam_info->rMapping_Info.eCustomFeature,
        tuning_param->cam_info->rMapping_Info.eSensorFeature,
        tuning_param->cam_info->rMapping_Info.eSensorMode,
        tuning_param->cam_info->srcimg_descriptor.width,
        tuning_param->cam_info->srcimg_descriptor.height,
        tuning_param->cam_info->srcimg_descriptor.format);
  }

  if (tuning_param->tuning_stat != nullptr) {
    IPC_LOGD("camsys_statistics, fd:%d, va:0x%" PRIxPTR ""
             ", offset:%zu, size:%zu",
             tuning_param->tuning_stat->camsys_statistics.getFd(),
             tuning_param->tuning_stat->camsys_statistics.getVa(),
             tuning_param->tuning_stat->camsys_statistics.getOffset(),
             tuning_param->tuning_stat->camsys_statistics.getBufferSize());

    IPC_LOGD("reserved size:%zu", tuning_param->tuning_stat->reserved.size());
    for (auto& it : tuning_param->tuning_stat->reserved) {
      const mtk::isphal::Buffer& buffer = it.second;
      IPC_LOGD("ExtBuf, type:%d, fd:%d, va:0x%" PRIxPTR ""
               ", offset:%zu, size:%zu",
               it.first, buffer.getFd(), buffer.getVa(), buffer.getOffset(),
               buffer.getBufferSize());
    }
  }
}

void HalIspIPCClientBase::printImgSysMetaTuningInput(
    HalIspTuningParamDip* tuning_param,
    HalIspReturnParamDip* p_return) {
  if (m_DbgLog < 2) {
    return;
  }

  if (tuning_param == nullptr) {
    IPC_LOGD("input tuning_param is null");
    return;
  }

  IPC_LOGD("tuning_param:");
  IPC_LOGD(
      "is_batch:%d, is_need_exif:%d, "
      "capture_mode:%d",
      tuning_param->is_batch, tuning_param->is_need_exif,
      tuning_param->capture_mode);

  IPC_LOGD("cam_info_3a:%p, shading_table:%p", tuning_param->cam_info_3a,
           tuning_param->shading_table);

  if (tuning_param->cam_info_3a != nullptr) {
    IPC_LOGD("cam_info_3a.lsc_info, lscOnOff:%d, tsfs_gain:0x%u",
             tuning_param->cam_info_3a->lsc_info.lscOnOff,
             tuning_param->cam_info_3a->lsc_info.tsfs_gain);
  }

  if (tuning_param->shading_table != nullptr) {
    IPC_LOGD("shading_table, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x",
             tuning_param->shading_table[0], tuning_param->shading_table[1],
             tuning_param->shading_table[2], tuning_param->shading_table[3],
             tuning_param->shading_table[4]);
  }

  for (uint32_t i = 0; i < tuning_param->tuning_stat.size(); i++) {
    const mtk::isphal::IspTuningStatisticsP2* item =
        tuning_param->tuning_stat[i];
    IPC_LOGD("idx:%d, camsys_statistics, fd:%d, va:0x%" PRIxPTR ""
             ", offset:%zu, size:%zu",
             i, item->camsys_statistics.getFd(),
             item->camsys_statistics.getVa(),
             item->camsys_statistics.getOffset(),
             item->camsys_statistics.getBufferSize());
    IPC_LOGD("idx:%d, imgsys_statistics, fd:%d, va:0x%" PRIxPTR ""
             ", offset:%zu, size:%zu",
             i, item->imgsys_statistics.getFd(),
             item->imgsys_statistics.getVa(),
             item->imgsys_statistics.getOffset(),
             item->imgsys_statistics.getBufferSize());
    IPC_LOGD("idx:%d, imgsys_hist_buffer, fd:%d, va:0x%" PRIxPTR ""
             ", offset:%zu, size:%zu",
             i, item->imgsys_hist_buffer.getFd(),
             item->imgsys_hist_buffer.getVa(),
             item->imgsys_hist_buffer.getOffset(),
             item->imgsys_hist_buffer.getBufferSize());

    IPC_LOGD("reserved size:%zu", item->reserved.size());
    for (auto& it : item->reserved) {
      const mtk::isphal::Buffer& buffer = it.second;
      IPC_LOGD("idx:%d, ExtBuf, type:%d, fd:%d, va:0x%" PRIxPTR ""
               ", offset:%zu, size:%zu",
               i, it.first, buffer.getFd(), buffer.getVa(), buffer.getOffset(),
               buffer.getBufferSize());
    }
  }

  if (p_return == nullptr) {
    IPC_LOGD("input p_return is null");
    return;
  }

  IPC_LOGD("p_return, tuning data size:%zu", p_return->tuning_data.size());
  for (uint32_t i = 0; i < p_return->tuning_data.size(); i++) {
    uint32_t* ptr = reinterpret_cast<uint32_t*>(
        p_return->tuning_data[i]->p2_meta_buffer.getVa());
    IPC_LOGD("idx:%d, p2_meta_buffer, fd:%d, va:0x%" PRIxPTR ""
             ", offset:%zu, size:%zu",
             i, p_return->tuning_data[i]->p2_meta_buffer.getFd(),
             p_return->tuning_data[i]->p2_meta_buffer.getVa(),
             p_return->tuning_data[i]->p2_meta_buffer.getOffset(),
             p_return->tuning_data[i]->p2_meta_buffer.getBufferSize());
  }
}

}  // namespace ipc
}  // namespace mtk
