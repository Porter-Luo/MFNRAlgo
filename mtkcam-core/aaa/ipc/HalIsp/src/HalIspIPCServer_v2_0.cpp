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
#define LOG_TAG "HalIspIPCServer"

#include <HalIspIPCServer.h>
#include <HalIspParam.h>
#include <IPCCommon.h>
#include <common/include/Property.h>
#include <map>
#include <memory>
#include <string>

namespace mtk {
namespace ipc {

#define HALISP_FEATURE_NAME "HALISP_IPC_SERVER"

static std::map<HalIspMapKey, std::unique_ptr<IHalIspServerAdapter>> g_multiton;

IHalIspServerAdapter* HalIspIPCServerBase::getInstance(
    const int32_t sensorOpenIndex,
    const int32_t sensorOpenDev,
    const uint64_t userId) {
  IPC_LOGD("Get instance, sensorIdx:%d, sensorDev:%d, userId:%" PRIu64,
           sensorOpenIndex, sensorOpenDev, userId);

  HalIspMapKey key(sensorOpenIndex, userId);

  auto iter = g_multiton.find(key);
  if (iter != g_multiton.end()) {
    return iter->second.get();
  } else {
    g_multiton[key] = std::make_unique<HalIspIPCServer>(sensorOpenIndex,
                                                        sensorOpenDev, userId);
    return g_multiton[key].get();
  }
}

int32_t HalIspIPCServerBase::destroyInstance(const int32_t sensorOpenIndex,
                                             const int32_t sensorOpenDev,
                                             const uint64_t userId) {
  int32_t ret;

  IPC_LOGD("Destroy instance, sensorIdx:%d, sensorDev:%d, userId:%" PRIu64,
           sensorOpenIndex, sensorOpenDev, userId);

  HalIspMapKey key(sensorOpenIndex, userId);

  auto iter = g_multiton.find(key);
  if (iter != g_multiton.end()) {
    g_multiton.erase(key);
  }

  IPC_LOGD("HalIsp ipc server instance, remain:%zu", g_multiton.size());

  return 0;
}

HalIspIPCServerBase::HalIspIPCServerBase(const int32_t sensorIdx,
                                         const int32_t sensorDev,
                                         const uint64_t userId)
    : m_bInited(false),
      m_i4SensorIdx(sensorIdx),
      m_i4SensorDev(sensorDev),
      m_UserId(userId),
      m_pShmMgr(NULL),
      m_pHalIsp(NULL),
      m_DbgLog(0),
      m_DbgLogExeTime(0) {
  IPC_LOGD("++, sensorIdx:%d, sensorDev:%d, userId:%" PRIu64, m_i4SensorIdx,
           sensorDev, userId);
}

HalIspIPCServerBase::~HalIspIPCServerBase() {
  IPC_LOGD("Destroy IPC HalIsp server instance, sensorIdx:%d, sensorDev:%d",
           m_i4SensorIdx, m_i4SensorDev);
}

int32_t HalIspIPCServerBase::init(IIPCCmdDispatcher* pDispatcher) {
  int32_t ret;

  GET_PROP(IPC_HALISP_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  GET_PROP(IPC_HALISP_DEBUG_EXETIME_PROPERTY, m_DbgLogExeTime, 0);
  IPC_LOGD("SensorIdx:%d, SensorDev:%d, UserId:%" PRIu64
           ", "
           "m_DbgLog:%d, m_DbgLogExeTime:%d, m_bInited:%d",
           m_i4SensorIdx, m_i4SensorDev, m_UserId, m_DbgLog, m_DbgLogExeTime,
           m_bInited);

  if (m_bInited) {
    return 0;
  }

  m_pShmMgr = IPCServerShmMgr::getInstance();
  if (m_pShmMgr == NULL) {
    IPC_LOGE("Unable to get the shared memory manager on server side.");
    return -1;
  }

  m_pHalIsp = mtk::isphal::v1::IHalIsp::createInstance(m_i4SensorDev,
                                                       m_i4SensorIdx, m_UserId);
  CheckError((m_pHalIsp == NULL), -1, "Unable to get the HalISP instance");

  m_bInited = true;

  return 0;
}

int32_t HalIspIPCServerBase::queryVersion(void* addr, uint32_t size) {
  HalISP_QueryVersion* shmVersion =
      reinterpret_cast<HalISP_QueryVersion*>(addr);

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  shmVersion->version = m_pHalIsp->queryVersion();
  IPC_LOGD("version: %d", shmVersion->version);

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return 0;
}

int32_t HalIspIPCServerBase::queryMajorVersion(void* addr, uint32_t size) {
  HalISP_QueryMajorVersion* shmVersion =
      reinterpret_cast<HalISP_QueryMajorVersion*>(addr);

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  shmVersion->majorVersion = m_pHalIsp->queryMajorVersion();
  IPC_LOGD("major version: %d", shmVersion->majorVersion);

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return 0;
}

int32_t HalIspIPCServerBase::queryMinorVersion(void* addr, uint32_t size) {
  HalISP_QueryMinorVersion* shmVersion =
      reinterpret_cast<HalISP_QueryMinorVersion*>(addr);

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  shmVersion->minorVersion = m_pHalIsp->queryMinorVersion();
  IPC_LOGD("minor version: %d", shmVersion->minorVersion);

  return 0;
}

int32_t HalIspIPCServerBase::queryPatchVersion(void* addr, uint32_t size) {
  HalISP_QueryPatchVersion* shmVersion =
      reinterpret_cast<HalISP_QueryPatchVersion*>(addr);

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  shmVersion->patchVersion = m_pHalIsp->queryPatchVersion();
  IPC_LOGD("patch version: %d", shmVersion->patchVersion);

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return 0;
}

int32_t HalIspIPCServerBase::queryVersionString(void* addr, uint32_t size) {
  HalISP_QueryVersionString* shmVersion =
      reinterpret_cast<HalISP_QueryVersionString*>(addr);

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  std::string verStr = m_pHalIsp->queryVersionString().c_str();
  if (verStr.size() + 1 > sizeof(shmVersion->versionString)) {
    IPC_LOGE("version string exceed the the max. length: %d",
             sizeof(shmVersion->versionString));
    return -1;
  }

  verStr.copy(shmVersion->versionString, verStr.size() + 1);
  shmVersion->versionString[verStr.size()] = '\0';

  IPC_LOGD("version string: %s", shmVersion->versionString);

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return 0;
}

/*
 * V1.0
 */

HalIspIPCServer_v2_0::HalIspIPCServer_v2_0(const int32_t const sensorIdx,
                                           const int32_t sensorDev,
                                           const uint64_t userId)
    : HalIspIPCServerBase(sensorIdx, sensorDev, userId) {}

HalIspIPCServer_v2_0::~HalIspIPCServer_v2_0() {}

int32_t HalIspIPCServer_v2_0::init(IIPCCmdDispatcher* pDispatcher) {
  int32_t ret = 0;

  ret = HalIspIPCServerBase::init(pDispatcher);
  if (ret != 0)
    return ret;

  ret = pDispatcher->registerHandler(
      IPC_USER::IPC_USER_HALISP, m_i4SensorIdx, m_UserId,
      std::bind(&HalIspIPCServer_v2_0::cmdHandler, this, std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3));
  if (ret != 0) {
    IPC_LOGE("Unable to register cmd handler to IPC server");
    return -1;
  }

  return ret;
}

int32_t HalIspIPCServer_v2_0::getCamSysMetaTuning(void* addr, uint32_t size) {
  int ret = 0;
  ShmMemInfo shmInfoP1MetaBuf;
  HalISP_GetCamSysMetaTuning* pShmBuf =
      reinterpret_cast<HalISP_GetCamSysMetaTuning*>(addr);
  mtk::isphal::v1_0::TuningParamP1 tuningParam;
  mtk::isphal::v1_0::ReturnParamP1 returnParam;
  const mtk::isphal::Buffer* pP1MetaBuf = NULL;
  mtk::isphal::v1_0::IspPerframeControl cam_info;
  mtk::isphal::v1_0::IspReadOnlyControl cam_info_3a;
  mtk::isphal::IspTuningStatisticsP1 statistic_p1;
  mtk::isphal::IspTuningBufferP1 tuning_data;
  MBOOL bHasP1MetaBuf = MFALSE;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if (m_bInited == MFALSE) {
    IPC_LOGE("Invalid call before calling init()");
    ret = -1;
    goto Exit;
  }

  if (pShmBuf->returnParam.tuning_data.p1_meta_buffer.buffersize != 0 &&
      pShmBuf->returnParam.tuning_data.p1_meta_buffer.handle != 0) {
    bHasP1MetaBuf = MTRUE;
  }

  if (bHasP1MetaBuf == MTRUE) {
    ret = m_pShmMgr->getShmInfo(
        pShmBuf->returnParam.tuning_data.p1_meta_buffer.handle,
        shmInfoP1MetaBuf);
    if (ret != 0) {
      IPC_LOGE("unable to get shad buf shared memory for P1 meta buffer.");
      ret = -1;
      goto Exit;
    }
  } else {
    memset(&shmInfoP1MetaBuf, 0, sizeof(shmInfoP1MetaBuf));
  }
  IPC_LOGD_IF(m_DbgLog,
              "bHasP1MetaBuf:%d, P1 Meta, fd:%d, addr:%p, handle:%d, size:%d",
              bHasP1MetaBuf, shmInfoP1MetaBuf.mFd, shmInfoP1MetaBuf.mAddr,
              shmInfoP1MetaBuf.mFd, shmInfoP1MetaBuf.mSize);

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  // P1 meta buffer
  pShmBuf->returnParam.tuning_data.p1_meta_buffer.va =
      reinterpret_cast<intptr_t>(shmInfoP1MetaBuf.mAddr);
  pShmBuf->tuningParam.tuning_stat.camsys_statistics.fd = shmInfoP1MetaBuf.mFd;

  tuningParam.cam_info = &cam_info;
  tuningParam.cam_info_3a = &cam_info_3a;
  tuningParam.tuning_stat = &statistic_p1;
  pShmBuf->tuningParam.copyTo(tuningParam);

  returnParam.tuning_data = &tuning_data;
  pShmBuf->returnParam.copyToServer(&returnParam);

  printCamSysMetaTuningInput(&tuningParam);

  /**
   * Step 2 : Pass the data to HalIsp
   */

  ret = m_pHalIsp->getCamSysMetaTuning(&tuningParam, &returnParam);
  if (ret != 0) {
    IPC_LOGE("HalISP, getCamSysMetaTuning() failed: %d", ret);
    ret = -1;
    goto Exit;
  }

  /**
   * Step 3 : Pass the returned data from HalIsp to client (via shared memory).
   */

  // The values in tuningParam.cam_info have been overwritten by HalISP.
  // We have to update these values back to client side.
  if (tuningParam.cam_info != NULL) {
    memcpy(&(pShmBuf->tuningParam.cam_info), tuningParam.cam_info,
           sizeof(pShmBuf->tuningParam.cam_info));
  }

  pShmBuf->returnParam = returnParam;

Exit:

  if (pP1MetaBuf != NULL) {
    delete pP1MetaBuf;
  }

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int32_t HalIspIPCServer_v2_0::getImgSysMetaTuning(void* addr, uint32_t size) {
  int ret = 0;
  ShmMemInfo shmInfo;
  std::array<mtk::isphal::IspTuningStatisticsP2,
             MAX_TUNING_PARAM_DIP_TUNING_STAT_NUM>
      tuning_stat;
  std::array<mtk::isphal::IspTuningBufferP2,
             MAX_RETTURN_PARAM_DIP_TUNING_DATA_NUM>
      tuning_data;
  HalISP_GetImgSysMetaTuning* pShmBuf =
      reinterpret_cast<HalISP_GetImgSysMetaTuning*>(addr);
  mtk::isphal::v1_0::TuningParamDip tuningParam;
  mtk::isphal::v1_0::ReturnParamDip returnParam;
  void* p1SttAddr;
  void* p2SttAddr;
  bool bHasCamsysStt = false;
  bool bHasImgsysStt = false;
  bool bHasImgsysHist = false;
  bool bHasP2Meta = false;
  bool bHasShadingTable = false;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if (m_bInited == false) {
    IPC_LOGE("Invalid call before calling init()");
    ret = -1;
    goto Exit;
  }

  tuningParam.tuning_stat.resize(pShmBuf->tuningParam.tuning_stat_size);
  for (uint32_t i = 0; i < pShmBuf->tuningParam.tuning_stat_size; i++) {
    tuningParam.tuning_stat[i] = &tuning_stat[i];

    // Camsys stt.
    getShm(pShmBuf->tuningParam.tuning_stat[i].camsys_statistics.handle,
           shmInfo, "GetImgSys_CamsysStt");
    pShmBuf->tuningParam.tuning_stat[i].camsys_statistics.va =
        reinterpret_cast<intptr_t>(shmInfo.mAddr);
    pShmBuf->tuningParam.tuning_stat[i].camsys_statistics.fd = shmInfo.mFd;
    IPC_LOGD_IF(m_DbgLog, "Camsys stt., idx:%d, handle:%d, va:0x%x, fd:%d", i,
                pShmBuf->tuningParam.tuning_stat[i].camsys_statistics.handle,
                pShmBuf->tuningParam.tuning_stat[i].camsys_statistics.va,
                pShmBuf->tuningParam.tuning_stat[i].camsys_statistics.fd);

    // Imgsys stt.
    getShm(pShmBuf->tuningParam.tuning_stat[i].imgsys_statistics.handle,
           shmInfo, "GetImgSys_ImgsysStt");
    pShmBuf->tuningParam.tuning_stat[i].imgsys_statistics.va =
        reinterpret_cast<intptr_t>(shmInfo.mAddr);
    pShmBuf->tuningParam.tuning_stat[i].imgsys_statistics.fd = shmInfo.mFd;
    IPC_LOGD_IF(m_DbgLog, "Imgsys stt., idx:%d, handle:%d, va:0x%x, fd:%d", i,
                pShmBuf->tuningParam.tuning_stat[i].imgsys_statistics.handle,
                pShmBuf->tuningParam.tuning_stat[i].imgsys_statistics.va,
                pShmBuf->tuningParam.tuning_stat[i].imgsys_statistics.fd);

    // Imgsys Hist.
    getShm(pShmBuf->tuningParam.tuning_stat[i].imgsys_hist_buffer.handle,
           shmInfo, "GetImgSys_ImgsysHist");
    pShmBuf->tuningParam.tuning_stat[i].imgsys_hist_buffer.va =
        reinterpret_cast<intptr_t>(shmInfo.mAddr);
    pShmBuf->tuningParam.tuning_stat[i].imgsys_hist_buffer.fd = shmInfo.mFd;
    IPC_LOGD_IF(m_DbgLog, "Imgsys Hist., idx:%d, handle:%d, va:0x%x, fd:%d", i,
                pShmBuf->tuningParam.tuning_stat[i].imgsys_hist_buffer.handle,
                pShmBuf->tuningParam.tuning_stat[i].imgsys_hist_buffer.va,
                pShmBuf->tuningParam.tuning_stat[i].imgsys_hist_buffer.fd);

    // Reserved.
    for (uint32_t j = 0; j < pShmBuf->tuningParam.tuning_stat[i].reserved_size;
         j++) {
      getShm(pShmBuf->tuningParam.tuning_stat[i].reserved[j].buffer.handle,
             shmInfo, "GetImgSys_Reserved");
      pShmBuf->tuningParam.tuning_stat[i].reserved[j].buffer.va =
          reinterpret_cast<intptr_t>(shmInfo.mAddr);
      pShmBuf->tuningParam.tuning_stat[i].reserved[j].buffer.fd = shmInfo.mFd;
      IPC_LOGD_IF(m_DbgLog, "Reserved, idx:(%d,%d), handle:%d, va:0x%x, fd:%d",
                  i, j,
                  pShmBuf->tuningParam.tuning_stat[i].reserved[j].buffer.handle,
                  pShmBuf->tuningParam.tuning_stat[i].reserved[j].buffer.va,
                  pShmBuf->tuningParam.tuning_stat[i].reserved[j].buffer.fd);
    }
  }

  // Shading Table
  getShm(pShmBuf->tuningParam.shading_table_handle, shmInfo,
         "GetImgSys_ShadingTable");
  pShmBuf->tuningParam.shading_table = static_cast<uint8_t*>(shmInfo.mAddr);

  // P2 Meta
  returnParam.tuning_data.resize(pShmBuf->returnParam.tuning_data_size);
  for (uint32_t i = 0; i < pShmBuf->returnParam.tuning_data_size; i++) {
    returnParam.tuning_data[i] = &tuning_data[i];

    getShm(pShmBuf->returnParam.tuning_data[i].p2_meta_buffer.handle, shmInfo,
           "GetImgSys_P2Meta");
    pShmBuf->returnParam.tuning_data[i].p2_meta_buffer.va =
        reinterpret_cast<intptr_t>(shmInfo.mAddr);
    pShmBuf->returnParam.tuning_data[i].p2_meta_buffer.fd = shmInfo.mFd;
    IPC_LOGD_IF(m_DbgLog, "P2 Meta, idx:%d, handle:%d, va:0x%x, fd:%d", i,
                pShmBuf->returnParam.tuning_data[i].p2_meta_buffer.handle,
                pShmBuf->returnParam.tuning_data[i].p2_meta_buffer.va,
                pShmBuf->returnParam.tuning_data[i].p2_meta_buffer.fd);
  }

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  tuningParam.cam_info_3a = nullptr;
  tuningParam.shading_table = nullptr;

  pShmBuf->tuningParam.copyTo(tuningParam);
  pShmBuf->returnParam.copyToServer(&returnParam);

  printImgSysMetaTuningInput(&tuningParam, &returnParam);

  /**
   * Step 2 : Pass the data to HalIsp
   */

  ret = m_pHalIsp->getImgSysMetaTuning(&tuningParam, &returnParam);
  if (ret != 0) {
    IPC_LOGE("HalISP, getImgSysMetaTuning() failed: %d", ret);
    return -1;
  }

  /**
   * Step 3 : Pass the returned data from HalIsp to client (via shared memory).
   */

  // The values in tuningParam.cam_info have been overwritten by HalISP.
  // We have to update these values back to client side.
  memcpy(&(pShmBuf->tuningParam.cam_info), &(tuningParam.cam_info),
         sizeof(pShmBuf->tuningParam.cam_info));

  pShmBuf->returnParam = returnParam;

Exit:

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int32_t HalIspIPCServer_v2_0::sendIspCtrl(void* addr, uint32_t size) {
  int ret;
  HalISP_SendIspCtrl* pShmBuf = reinterpret_cast<HalISP_SendIspCtrl*>(addr);
  mtk::isphal::v1_0::kISPCtrl_HalIsp_T eISPCtrl;
  intptr_t iArg1;
  intptr_t iArg2;
  uint32_t sizeArg1;
  uint32_t sizeArg2;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if (m_bInited == false) {
    IPC_LOGE("Invalid call before calling init()");
    ret = -1;
    goto Exit;
  }

  /**
   * Step 1 : Get input data from client (via shared memory).
   */
  pShmBuf->ctrl.getFromClient(eISPCtrl, iArg1, sizeArg1, iArg2, sizeArg2);

  /**
   * Step 2 : Pass the data to HalIsp
   */
  IPC_LOGD_IF(
      m_DbgLog,
      "HalISPServer, sendIspCtrl(), eISPCtrl:%d, arg1:%" PRIxPTR ", "
      "sizeArg1:%u, arg2:%" PRIxPTR ", sizeArg2:%u",
      eISPCtrl, iArg1, sizeArg1, iArg2, sizeArg2);
  ret = m_pHalIsp->sendIspCtrl(eISPCtrl, iArg1, sizeArg1, iArg2, sizeArg2);
  if (ret != 0) {
    IPC_LOGE("HalISP, sendIspCtrl() failed: %d", ret);
    return -1;
  }

  /**
   * Step 3 : Pass the returned data from HalIsp to client (via shared memory).
   */

Exit:

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int32_t HalIspIPCServer_v2_0::queryISPBufferInfo(void* addr, uint32_t size) {
  int32_t ret = 0;
  bool res = false;
  HalISP_QueryISPBufferInfo* pShmBuf =
      reinterpret_cast<HalISP_QueryISPBufferInfo*>(addr);

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  if (m_bInited == false) {
    IPC_LOGE("Invalid call before calling init()");
    ret = -1;
    goto Exit;
  }

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  /**
   * Step 2 : Pass the data to HalIsp
   */

  res = m_pHalIsp->queryISPBufferInfo(&(pShmBuf->bufferInfo));
  if (res != true) {
    IPC_LOGE("HalISP, queryISPBufferInfo() failed: %d", res);
    ret = -1;
    goto Exit;
  }

  /**
   * Step 3 : Pass the returned data from HalIsp to client (via shared memory).
   */

Exit:

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

void HalIspIPCServer_v2_0::printCamSysMetaTuningInput(
    mtk::isphal::v1_0::TuningParamP1* tuning_param) {
  if (m_DbgLog < 2) {
    return;
  }

  if (tuning_param == nullptr) {
    IPC_LOGD("input tuning_param is null");
    return;
  }

  IPC_LOGD(
      "magic_num:0x%x, subsample_count:%d, capture_mode:%d, "
      "cam_info:0x%x, frontal_bin_info:%d, tuning_stat:0x%x",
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

void HalIspIPCServer_v2_0::printImgSysMetaTuningInput(
    mtk::isphal::v1_0::TuningParamDip* tuning_param,
    mtk::isphal::v1_0::ReturnParamDip* p_return) {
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

  IPC_LOGD("cam_info_3a:0x%x, shading_table:0x%x", tuning_param->cam_info_3a,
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

    IPC_LOGD("reserved size:%d", item->reserved.size());
    for (auto& it : item->reserved) {
      const mtk::isphal::Buffer& buffer = it.second;
      IPC_LOGD("idx:%d, ExtBuf, type:%d, fd:%d, va:0x%" PRIxPTR ""
               ", offset:%zu, size:%zu",
               i, it.first, buffer.getFd(), buffer.getVa(), buffer.getOffset(),
               buffer.getBufferSize());
#if 0
      uint32_t *ptr = reinterpret_cast<uint32_t *>(buffer.getVa());
      IPC_LOGD("0x%x, 0x%x, 0x%x, 0x%x, 0x%x",
              *ptr, *(ptr+1), *(ptr+2), *(ptr+3), *(ptr+4));
#endif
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

#if 0
    if (p_return->tuning_data->p2_meta_buffer.getBufferSize() >= 10) {
    IPC_LOGD(
      "Content, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x, 0x%x",
      *ptr, *(ptr+1), *(ptr+2), *(ptr+3), *(ptr+4),
      *(ptr+5), *(ptr+6), *(ptr+7), *(ptr+8), *(ptr+9));
    }
#endif
  }
}

int32_t HalIspIPCServer_v2_0::getShm(int32_t handle,
                                     ShmMemInfo& shmInfo,
                                     const char* name) {
  int32_t ret = 0;

  if (handle > 0) {
    ret = m_pShmMgr->getShmInfo(handle, shmInfo);
    if (ret != 0) {
      IPC_LOGE("unable to get %s shared memory, handle:%d, ret:%d", name,
               handle, ret);
      memset(&shmInfo, 0, sizeof(ShmMemInfo));
      return -1;
    }
  } else {
    memset(&shmInfo, 0, sizeof(ShmMemInfo));
  }

  return 0;
}

int32_t HalIspIPCServer_v2_0::cmdHandler(uint32_t cmd,
                                         void* addr,
                                         uint32_t size) {
  int32_t ret = 0;
  HALISP_IPC_CMD _cmd = (HALISP_IPC_CMD)cmd;

  switch (_cmd) {
    case HALISP_IPC_CMD_QUERY_VERSION: {
      ret = queryVersion(addr, size);
      break;
    }

    case HALISP_IPC_CMD_QUERY_MAJOR_VERSION: {
      ret = queryVersion(addr, size);
      break;
    }

    case HALISP_IPC_CMD_QUERY_MINOR_VERSION: {
      queryMinorVersion(addr, size);
      break;
    }

    case HALISP_IPC_CMD_QUERY_VERSION_STRING: {
      ret = queryVersionString(addr, size);
      break;
    }

    case HALISP_IPC_CMD_GET_CAMSYS_META_TUNING: {
      ret = getCamSysMetaTuning(addr, size);
      break;
    }

    case HALISP_IPC_CMD_GET_IMGSYS_META_TUNING: {
      ret = getImgSysMetaTuning(addr, size);
      break;
    }

    case HALISP_IPC_CMD_SEND_ISP_CTRL: {
      ret = sendIspCtrl(addr, size);
      break;
    }

    case HALISP_IPC_CMD_QUERY_ISP_BUFFER_INFO: {
      ret = queryISPBufferInfo(addr, size);
      break;
    }

    default: {
      IPC_LOGE("No IPC cmd:%d supported", cmd);
      break;
    }
  }  // switch (cmd)

  return ret;
}

extern "C" IIPCServerAdapterBase* getInstance(const int32_t sensorOpenIndex,
                                              const int32_t sensorOpenDev,
                                              const uint64_t userId) {
  return HalIspIPCServerBase::getInstance(sensorOpenIndex, sensorOpenDev,
                                          userId);
}

extern "C" int32_t destroyInstance(const int32_t sensorOpenIndex,
                                   const int32_t sensorOpenDev,
                                   const uint64_t userId) {
  return HalIspIPCServerBase::destroyInstance(sensorOpenIndex, sensorOpenDev,
                                              userId);
}

extern "C" char* getFeatureName() {
  return HALISP_FEATURE_NAME;
}

}  // namespace ipc
}  // namespace mtk
