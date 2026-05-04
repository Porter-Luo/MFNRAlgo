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
#define LOG_TAG "Hal3AIPCServer"

#include <Hal3AIPCServer.h>
#include <Hal3AParam.h>
#include <IHal3AServerAdapter.h>
#include <IPCCommon.h>
#include <common/include/Property.h>
#include <map>
#include <memory>

#define HAL3A_FEATURE_NAME "HAL3A_IPC_SERVER"

namespace mtk {
namespace ipc {

#undef CheckError
#define CheckError(condition, err_code, err_msg, args...) \
  do {                                                    \
    if (condition) {                                      \
      IPC_LOGE(err_msg, ##args);                          \
      ret = err_code;                                     \
      goto Exit;                                          \
    }                                                     \
  } while (0)

static std::map<uint32_t, std::unique_ptr<IHal3AServerAdapter>> g_multiton;

IHal3AServerAdapter* Hal3AIPCServer::getInstance(const int32_t sensorIdx,
                                                 const int32_t sensorDev,
                                                 uint64_t userId) {
  (void)sensorDev;
  (void)userId;

  IPC_LOGD("Get instance, sensorIdx:%d, sensorDev:%d, userId:%" PRIu64,
           sensorIdx, sensorDev, userId);

  auto iter = g_multiton.find(sensorIdx);

  if (iter != g_multiton.end()) {
    return iter->second.get();
  } else {
    g_multiton[sensorIdx] = std::make_unique<Hal3AIPCServer>(sensorIdx);
    return g_multiton[sensorIdx].get();
  }
}

int32_t Hal3AIPCServer::destroyInstance(const int32_t sensorIdx,
                                        const int32_t sensorDev,
                                        uint64_t userId) {
  (void)sensorDev;
  (void)userId;

  IPC_LOGD("Destroy instance, sensorIdx:%d, sensorDev:%d, userId:%" PRIu64,
           sensorIdx, sensorDev, userId);

  auto iter = g_multiton.find(sensorIdx);

  if (iter != g_multiton.end()) {
    g_multiton.erase(sensorIdx);
  }

  return 0;
}

Hal3AIPCServer::Hal3AIPCServer(const uint32_t sensorIdx)
    : m_i4SensorIdx(sensorIdx),
      m_bInited(false),
      m_pShmMgr(NULL),
      m_Hal3A(NULL),
      m_DbgLog(0),
      m_DbgLogExeTime(0) {
  IPC_LOGD("++, sensorIdx:%d", m_i4SensorIdx);
}

Hal3AIPCServer::~Hal3AIPCServer() {
  IPC_LOGD("Destroy IPC Hal3A server instance, sensorIdx:%d", m_i4SensorIdx);
}

int32_t Hal3AIPCServer::init(IIPCCmdDispatcher* pDispatcher) {
  int32_t ret = 0;

  GET_PROP(IPC_HAL3A_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  GET_PROP(IPC_HAL3A_DEBUG_EXETIME_PROPERTY, m_DbgLogExeTime, 0);
  IPC_LOGD("m_DbgLog:%d", m_DbgLog);

  ret = pDispatcher->registerHandler(
      IPC_USER::IPC_USER_HAL3A, m_i4SensorIdx,
      std::bind(&Hal3AIPCServer::cmdHandler, this, std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3));
  if (ret != 0) {
    IPC_LOGE("Unable to register cmd handler to IPC server");
    return -1;
  }

  m_pShmMgr = IPCServerShmMgr::getInstance();
  if (m_pShmMgr == NULL) {
    IPC_LOGE("Unable to get the shared memory manager on server side.");
    return -1;
  }

  m_Hal3A = mtk::hal3a::IHal3A::GetInstance(m_i4SensorIdx);
  CheckError((m_Hal3A == NULL), -1,
             "unable to get Hal3A instance on server side.");

  m_bInited = true;

Exit:
  return ret;
}

int32_t Hal3AIPCServer::GetStaticInfo(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_StaticInfo = mtk::hal3a::mtk_hal3a_static_info;
  using IPC_Hal3A_StaticInfo = mtk::ipc::hal3a_v2_0::Hal3A_GetStaticInfo;

  IPC_Hal3A_StaticInfo* shmConfig = static_cast<IPC_Hal3A_StaticInfo*>(addr);
  Hal3A_StaticInfo hal3AStaticInfo;

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmConfig == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->GetStaticInfo(shmConfig->sensorIdx, hal3AStaticInfo);
  CheckError((ret != 0), -1, "Hal3A (Server) GetStaticInfo() failed, ret:%d",
             ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */
  memcpy(&(shmConfig->info), &hal3AStaticInfo, sizeof(shmConfig->info));

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

int32_t Hal3AIPCServer::Init(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_Init = mtk::hal3a::v1_0::mtk_3a_init;
  using IPC_Hal3A_Init = mtk::ipc::hal3a_v1_0::Hal3A_Init;

  IPC_Hal3A_Init* shmInit = static_cast<IPC_Hal3A_Init*>(addr);
  Hal3A_Init hal3AInit;

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmInit == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  shmInit->init.copyTo(hal3AInit);
  PrintInitInput(hal3AInit);

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->Init(hal3AInit);
  CheckError((ret != 0), -1, "Hal3A (Server) Init() failed, ret:%d", ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

int32_t Hal3AIPCServer::ConfigV1(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_Config = mtk::hal3a::v1_0::mtk_3a_config;
  using IPC_Hal3A_Config = mtk::ipc::hal3a_v1_0::Hal3A_Config;

  IPC_Hal3A_Config* shmConfig = static_cast<IPC_Hal3A_Config*>(addr);
  Hal3A_Config hal3AConfig;

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmConfig == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  shmConfig->config.copyTo(hal3AConfig);
  PrintConfigInput(hal3AConfig);

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->Config(hal3AConfig);
  CheckError((ret != 0), -1, "Hal3A (Server) Config() failed, ret:%d", ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

int32_t Hal3AIPCServer::StartV1(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_Start = mtk::hal3a::v1_0::mtk_3a_start;
  using IPC_Hal3A_Start = mtk::ipc::hal3a_v1_0::Hal3A_Start;

  IPC_Hal3A_Start* shmStart = static_cast<IPC_Hal3A_Start*>(addr);
  Hal3A_Start hal3AStart;

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmStart == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  memcpy(&hal3AStart, &(shmStart->start), sizeof(hal3AStart));

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->Start(hal3AStart);
  CheckError((ret != 0), -1, "Hal3A (Server) Start() failed, ret:%d", ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

int32_t Hal3AIPCServer::StopV1(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_Stop = mtk::hal3a::v1_0::mtk_3a_stop;
  using IPC_Hal3A_Stop = mtk::ipc::hal3a_v1_0::Hal3A_Stop;

  IPC_Hal3A_Stop* shmStop = static_cast<IPC_Hal3A_Stop*>(addr);
  Hal3A_Stop hal3AStop;

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmStop == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  memcpy(&hal3AStop, &(shmStop->stop), sizeof(hal3AStop));

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->Stop(shmStop->stop);
  CheckError((ret != 0), -1, "Hal3A (Server) Stop() failed, ret:%d", ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

int32_t Hal3AIPCServer::Uninit(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_Uninit = mtk::hal3a::v1_0::mtk_3a_uninit;
  using IPC_Hal3A_Uninit = mtk::ipc::hal3a_v1_0::Hal3A_Uninit;

  IPC_Hal3A_Uninit* shmConfig = static_cast<IPC_Hal3A_Uninit*>(addr);
  Hal3A_Uninit hal3AUninit;

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmConfig == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  hal3AUninit = shmConfig->uninit;

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->Uninit(hal3AUninit);
  CheckError((ret != 0), -1, "Hal3A (Server) Uninit() failed, ret:%d", ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

int32_t Hal3AIPCServer::SetParamV1(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_Param = mtk::hal3a::v1_0::mtk_3a_param;
  using IPC_Hal3A_Param = mtk::ipc::hal3a_v1_0::Hal3A_Param;
  using IPC_Hal3A_Param_AeMeteringTable =
      mtk::ipc::hal3a_v1_0::Hal3A_Param_AEMeteringTable;
  using IPC_Hal3A_Param_AePlineAnchor =
      mtk::ipc::hal3a_v1_0::Hal3A_Param_AEPlineAnchor;
  ShmMemInfo shmInfoAeMeteringTable;
  ShmMemInfo shmInfoAePlineAnchor;

  IPC_Hal3A_Param* shmParam = static_cast<IPC_Hal3A_Param*>(addr);
  IPC_Hal3A_Param_AeMeteringTable* shmParam_AeMeteringTable = NULL;
  IPC_Hal3A_Param_AePlineAnchor* shmParam_AePlineAnchor = NULL;
  Hal3A_Param hal3AParam;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmParam == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  // ae_custom_metering_table
  memset(&shmInfoAeMeteringTable, 0, sizeof(shmInfoAeMeteringTable));
  if (shmParam->param.ae_custom_metering_table.tableSize > 0) {
    ret = m_pShmMgr->getShmInfo(shmParam->param.ae_custom_metering_table.handle,
                                shmInfoAeMeteringTable);
    CheckError((ret != 0), -1, "no shared memory found for handle: %d",
               shmParam->param.ae_custom_metering_table.handle);

    shmParam_AeMeteringTable = static_cast<IPC_Hal3A_Param_AeMeteringTable*>(
        shmInfoAeMeteringTable.mAddr);
    CheckError((shmParam_AeMeteringTable == NULL), -1,
               "shared memory address for ae_custom_metering_table is null");
  }

  // ae_pline_anchor
  memset(&shmInfoAePlineAnchor, 0, sizeof(shmInfoAePlineAnchor));
  if (shmParam->param.ae_pline_anchor.tableSize > 0) {
    ret = m_pShmMgr->getShmInfo(shmParam->param.ae_pline_anchor.handle,
                                shmInfoAePlineAnchor);
    CheckError((ret != 0), -1, "no shared memory found for handle: %d",
               shmParam->param.ae_pline_anchor.handle);

    shmParam_AePlineAnchor =
        static_cast<IPC_Hal3A_Param_AePlineAnchor*>(shmInfoAePlineAnchor.mAddr);
    CheckError((shmParam_AePlineAnchor == NULL), -1,
               "shared memory address for ae_pline_anchor is null");
  }

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  shmParam->param.copyTo(hal3AParam);

  shmParam->param.ae_custom_metering_table.setShmInfo(shmInfoAeMeteringTable);
  shmParam->param.ae_custom_metering_table.copyTo(
      hal3AParam.ae_custom_metering_table);
  shmParam->param.ae_pline_anchor.setShmInfo(shmInfoAePlineAnchor);
  shmParam->param.ae_pline_anchor.copyTo(hal3AParam.ae_pline_anchor);

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->SetParam(hal3AParam);
  CheckError((ret != 0), -1, "Hal3A (Server) Stop() failed, ret:%d", ret);

Exit:

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int32_t Hal3AIPCServer::DoCalculationV1(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_DoCalculation = mtk::hal3a::v1_0::mtk_3a_request;
  using IPC_Hal3A_DoCalculation = mtk::ipc::hal3a_v1_0::Hal3A_DoCalculation;

  IPC_Hal3A_DoCalculation* shmDoCalculation =
      static_cast<IPC_Hal3A_DoCalculation*>(addr);
  Hal3A_DoCalculation hal3ADoCalculation;
  ShmMemInfo shmInfoSttBuf;
  ShmMemInfo shmInfoAfoBuf;
  ShmMemInfo shmInfoCamsvBuf;
  ShmMemInfo shmInfoAi3aoBuf;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmDoCalculation == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  // stt_buf
  if (shmDoCalculation->request.stt_buf.handle > 0) {
    ret = m_pShmMgr->getShmInfo(shmDoCalculation->request.stt_buf.handle,
                                shmInfoSttBuf);
    if (ret != 0) {
      IPC_LOGE("unable to get stt buf shared memory, handle:%d",
               shmDoCalculation->request.ai3ao_buf.handle);
      ret = -1;
      goto Exit;
    }

    hal3ADoCalculation.stt_buf.buf =
        reinterpret_cast<mtk_cam_uapi_meta_raw_stats_0*>(shmInfoSttBuf.mAddr);
    hal3ADoCalculation.stt_buf.fd = shmInfoSttBuf.mFd;
  } else {
    hal3ADoCalculation.stt_buf.buf = nullptr;
    hal3ADoCalculation.stt_buf.fd = 0;
  }

  // afo_buf
  // if (shmDoCalculation->request.afo_buf.handle > 0) {
  //   ret = m_pShmMgr->getShmInfo(shmDoCalculation->request.afo_buf.handle,
  //                               shmInfoAfoBuf);
  //   if (ret != 0) {
  //     IPC_LOGE("unable to get afo buf shared memory, handle:%d",
  //              shmDoCalculation->request.afo_buf.handle);
  //     ret = -1;
  //     goto Exit;
  //   }

  //   hal3ADoCalculation.afo_buf.buf =
  //       reinterpret_cast<mtk_cam_uapi_meta_raw_stats_1*>(shmInfoAfoBuf.mAddr);
  //   hal3ADoCalculation.afo_buf.fd = shmInfoAfoBuf.mFd;
  // } else {
  //   hal3ADoCalculation.afo_buf.buf = nullptr;
  //   hal3ADoCalculation.afo_buf.fd = 0;
  // }

  // camsv_buf
  if (shmDoCalculation->request.camsv_buf[0].handle > 0) {
    ret = m_pShmMgr->getShmInfo(shmDoCalculation->request.camsv_buf[0].handle,
                                shmInfoCamsvBuf);
    if (ret != 0) {
      IPC_LOGE("unable to get camsv buf shared memory, handle:%d",
               shmDoCalculation->request.camsv_buf[0].handle);
      ret = -1;
      goto Exit;
    }

    hal3ADoCalculation.multi_camsv_buf[0].buf =
        reinterpret_cast<mtk_cam_uapi_meta_camsv_stats_0*>(
            shmInfoCamsvBuf.mAddr);
    hal3ADoCalculation.multi_camsv_buf[0].fd = shmInfoCamsvBuf.mFd;
  } else {
    hal3ADoCalculation.multi_camsv_buf[0].buf = nullptr;
    hal3ADoCalculation.multi_camsv_buf[0].fd = 0;
  }

  // ai3ao_buf
  if (shmDoCalculation->request.ai3ao_buf.handle > 0) {
    ret = m_pShmMgr->getShmInfo(shmDoCalculation->request.ai3ao_buf.handle,
                                shmInfoAi3aoBuf);
    if (ret != 0) {
      IPC_LOGE("unable to get ai3ao buf shared memory, handle:%d",
               shmDoCalculation->request.ai3ao_buf.handle);
      ret = -1;
      goto Exit;
    }

    hal3ADoCalculation.ai3ao_buf.buf = shmInfoAi3aoBuf.mAddr;
    hal3ADoCalculation.ai3ao_buf.fd = shmInfoAi3aoBuf.mFd;
  } else {
    hal3ADoCalculation.ai3ao_buf.buf = nullptr;
    hal3ADoCalculation.ai3ao_buf.fd = 0;
  }

  shmDoCalculation->request.copyTo(hal3ADoCalculation, false, true);

  // IPC_LOGD_IF(
  //  m_DbgLog,
  //  "h/f/b, stt_buf:(%d,%d,0x%x), afo_buf:(%d,%d,0x%x), "
  //  "camsv_buf:(%d,%d,0x%x), ai3ao_buf:(%d,%d,0x%x)",
  //  shmDoCalculation->request.stt_buf.handle, hal3ADoCalculation.stt_buf.fd,
  //  hal3ADoCalculation.stt_buf.buf, shmDoCalculation->request.afo_buf.handle,
  //  hal3ADoCalculation.afo_buf.fd, hal3ADoCalculation.afo_buf.buf,
  //  shmDoCalculation->request.camsv_buf.handle,
  //  hal3ADoCalculation.camsv_buf.fd, hal3ADoCalculation.camsv_buf.buf,
  //  shmDoCalculation->request.ai3ao_buf.handle,
  //  hal3ADoCalculation.ai3ao_buf.fd, hal3ADoCalculation.ai3ao_buf.buf);

  PrintDoCalculationInput(hal3ADoCalculation);

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->DoCalculation(hal3ADoCalculation);
  CheckError((ret != 0), -1, "Hal3A (Server) DoCalculation() failed, ret:%d",
             ret);

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int32_t Hal3AIPCServer::GetResultV1(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_GetResult = mtk::hal3a::v1_0::mtk_3a_result;
  using IPC_Hal3A_GetResult = mtk::ipc::hal3a_v1_0::Hal3A_GetResult;
  IPC_Hal3A_GetResult* shmGetResult = static_cast<IPC_Hal3A_GetResult*>(addr);
  Hal3A_GetResult hal3AGetResult;
  ShmMemInfo shmInfoLtmAlgoData;
  ShmMemInfo shmInfoMETcyInBuffer;
  ShmMemInfo shmInfoMETcyFstBuffer;

  EXECUTION_TIME_TRACE_BEGIN(m_DbgLogExeTime);
  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmGetResult == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  // LTM algo data
  if (shmGetResult->result.tone_result.p_ltm_alg_data_handle > 0) {
    ret = m_pShmMgr->getShmInfo(
        shmGetResult->result.tone_result.p_ltm_alg_data_handle,
        shmInfoLtmAlgoData);
    if (ret != 0) {
      IPC_LOGE("unable to get LTM algo data shared memory, handle:%d",
               shmGetResult->result.tone_result.p_ltm_alg_data_handle);
      ret = -1;
      goto Exit;
    }

    shmGetResult->result.tone_result.p_ltm_alg_data =
        static_cast<uint8_t*>(shmInfoLtmAlgoData.mAddr);
  } else {
    shmGetResult->result.tone_result.p_ltm_alg_data = nullptr;
  }

  // ME TCY In Buffer
  if (shmGetResult->result.tone_result.p_me_tcy_in_workbuf_data_handle > 0) {
    ret = m_pShmMgr->getShmInfo(
        shmGetResult->result.tone_result.p_me_tcy_in_workbuf_data_handle,
        shmInfoMETcyInBuffer);
    if (ret != 0) {
      IPC_LOGE(
          "unable to get ME TCY In Buffer shared memory, handle:%d",
          shmGetResult->result.tone_result.p_me_tcy_in_workbuf_data_handle);
      ret = -1;
      goto Exit;
    }

    shmGetResult->result.tone_result.p_me_tcy_in_workbuf_data =
        static_cast<uint8_t*>(shmInfoMETcyInBuffer.mAddr);
  } else {
    shmGetResult->result.tone_result.p_me_tcy_in_workbuf_data = nullptr;
  }

  // ME TCY Fst Buffer
  if (shmGetResult->result.tone_result.p_me_tcy_fst_o_data_handle > 0) {
    ret = m_pShmMgr->getShmInfo(
        shmGetResult->result.tone_result.p_me_tcy_fst_o_data_handle,
        shmInfoMETcyFstBuffer);
    if (ret != 0) {
      IPC_LOGE("unable to get ME TCY Fst Buffer shared memory, handle:%d",
               shmGetResult->result.tone_result.p_me_tcy_fst_o_data_handle);
      ret = -1;
      goto Exit;
    }

    shmGetResult->result.tone_result.p_me_tcy_fst_o_data =
        static_cast<uint8_t*>(shmInfoMETcyFstBuffer.mAddr);
  } else {
    shmGetResult->result.tone_result.p_me_tcy_fst_o_data = nullptr;
  }

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->GetResult(hal3AGetResult);
  CheckError((ret != 0), -1, "Hal3A (Server) GetResult() failed, ret:%d", ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */

  shmGetResult->result = hal3AGetResult;

Exit:

  PrintGetResultOutput(&hal3AGetResult);

  IPC_LOGD_IF(m_DbgLog, "--");
  EXECUTION_TIME_TRACE_END(m_DbgLogExeTime);

  return ret;
}

int32_t Hal3AIPCServer::Send3ACtrlV1(void* addr, uint32_t size) {
  int32_t ret = 0;
  using Hal3A_Mtk3AExtCtrl = mtk::hal3a::Mtk3AExtCtrl;
  using Hal3A_MtkExtRequest = mtk::hal3a::v1_0::mtk_3a_ext_request;
  using Hal3A_MtkExtResult = mtk::hal3a::v1_0::mtk_3a_ext_result;
  using IPC_Hal3A_Send3ACtrl = mtk::ipc::hal3a_v1_0::Hal3A_Send3ACtrl;

  IPC_Hal3A_Send3ACtrl* shmSend3ACtrl =
      static_cast<IPC_Hal3A_Send3ACtrl*>(addr);
  Hal3A_Mtk3AExtCtrl hal3AExtCtrl;
  Hal3A_MtkExtRequest hal3AExtRequest;
  Hal3A_MtkExtResult hal3AExtResult;

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmSend3ACtrl == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  hal3AExtCtrl = shmSend3ACtrl->ctrl;
  hal3AExtRequest = shmSend3ACtrl->request;

  /**
   * Step 2 : Pass the data to Hal3A
   */

  // ret = m_Hal3A->Send3ACtrl(hal3AExtCtrl, hal3AExtRequest, &hal3AExtResult);
  CheckError((ret != 0), -1, "Hal3A (Server) Send3ACtrl() failed, ret:%d", ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */

  shmSend3ACtrl->result = hal3AExtResult;

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

int32_t Hal3AIPCServer::Enable3ASetParam(void* addr, uint32_t size) {
  int32_t ret = 0;
  using IPC_Hal3A_Enable3ASetParam =
      mtk::ipc::hal3a_v1_0::Hal3A_Enable3ASetParam;

  IPC_Hal3A_Enable3ASetParam* shmConfig =
      static_cast<IPC_Hal3A_Enable3ASetParam*>(addr);

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmConfig == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->Enable3ASetParam(shmConfig->enable);
  CheckError((ret != 0), -1, "Hal3A (Server) Enable3ASetParam() failed, ret:%d",
             ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

int32_t Hal3AIPCServer::GetSensorStaticInfo(void* addr, uint32_t size) {
  int32_t ret = 0;
  NSCam::SensorStaticInfo sensorStaticInfo;
  using IPC_Hal3A_GetSensorStaticInfo =
      mtk::ipc::hal3a_v1_0::Hal3A_GetSensorStaticInfo;

  IPC_Hal3A_GetSensorStaticInfo* shmConfig =
      static_cast<IPC_Hal3A_GetSensorStaticInfo*>(addr);

  IPC_LOGD_IF(m_DbgLog, "++");

  CheckError((shmConfig == NULL), -1, "shared memory address is null");
  CheckError((m_bInited == false), -1, "Invalid call before calling init()");

  /**
   * Step 1 : Get input data from client (via shared memory).
   */

  /**
   * Step 2 : Pass the data to Hal3A
   */

  ret = m_Hal3A->GetSensorStaticInfo(&sensorStaticInfo);
  CheckError((ret != 0), -1, "Hal3A (Server) Enable3ASetParam() failed, ret:%d",
             ret);

  /**
   * Step 3 : Pass the returned data from Hal3A to client (via shared memory).
   */
  *shmConfig = &sensorStaticInfo;

Exit:
  IPC_LOGD_IF(m_DbgLog, "--");

  return ret;
}

void Hal3AIPCServer::PrintInitInput(const mtk::hal3a::v1_0::mtk_3a_init& init) {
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

void Hal3AIPCServer::PrintConfigInput(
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

void Hal3AIPCServer::PrintDoCalculationInput(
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
        ", tsf_stats_enabled:%d, tncy_stats_enabled:%d",
        request.stt_buf.buf->ae_awb_stats_enabled,
        request.stt_buf.buf->ltm_stats_enabled,
        request.stt_buf.buf->flk_stats_enabled,
        request.stt_buf.buf->tsf_stats_enabled,
        request.stt_buf.buf->tncy_stats_enabled);
    IPC_LOGD(
        "stt_buf.buf => aao_buf(%d, %d, 0x%p), aaho_buf(%d, %d, 0x%p), "
        "ltmso_buf(%d, %d, 0x%p)"
        ", flko_buf(%d, %d, 0x%p), tsfo_r1_buf(%d, %d, 0x%p), "
        "tsfo_r2_buf(%d, %d, 0x%p), tncsyo_buf(%d, %d, 0x%p)",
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
        request.stt_buf.buf->tsf_stats.tsfo_r2_buf.offset,
        request.stt_buf.buf->tsf_stats.tsfo_r2_buf.size,
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
            request.stt_buf.buf->tsf_stats.tsfo_r2_buf.offset,
        request.stt_buf.buf->tncy_stats.tncsyo_buf.offset,
        request.stt_buf.buf->tncy_stats.tncsyo_buf.size,
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
            request.stt_buf.buf->tncy_stats.tncsyo_buf.offset);
  }

  IPC_LOGD("buf_info => request_id:%" PRIu64 ", "
           ", sof_timestamp:%" PRIu64
           ""
           ", flash_state:%d",
           request.buf_info.request_id,
           request.buf_info.sof_timestamp,
           request.buf_info.flash_state);

  // afo_buf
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

  IPC_LOGD("afo_buf.info => request_id:%" PRIu64
           ", sof_timestamp:%" PRIu64
           ""
           ", flash_state:%d",
           request.buf_info.request_id,
           request.buf_info.sof_timestamp,
           request.buf_info.flash_state);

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
      IPC_LOGD(
          "info.request_id:%d", hal3ADoCalculation.buf_info.request_id);
#endif
}

void Hal3AIPCServer::PrintGetResultOutput(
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
      result->ae_result.sensor_flicker_adjustment, result->ae_result.ae_state,
      result->ae_result.flicker_state, result->ae_result.ae_face_diff_index,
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

/*************************************************************
 ******************    HAL3A v2    ***************************
 *************************************************************/

int32_t Hal3AIPCServer::ConfigV2(void* addr, uint32_t size) {
  int32_t ret = 0;

Exit:
  return ret;
}

int32_t Hal3AIPCServer::SetParamV2(void* addr, uint32_t size) {
  int32_t ret = 0;

Exit:
  return ret;
}

int32_t Hal3AIPCServer::DoCalculationV2(void* addr, uint32_t size) {
  int32_t ret = 0;

Exit:
  return ret;
}

int32_t Hal3AIPCServer::GetResultV2(void* addr, uint32_t size) {
  int32_t ret = 0;

Exit:
  return ret;
}

int32_t Hal3AIPCServer::cmdHandler(uint32_t cmd, void* addr, uint32_t size) {
  int32_t ret = 0;
  HAL3A_IPC_CMD _cmd = (HAL3A_IPC_CMD)cmd;

  switch (_cmd) {
    case HAL3A_IPC_CMD_3A_INIT_V1: {
      ret = Init(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_CONFIG_V1: {
      ret = ConfigV1(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_START_V1: {
      ret = StartV1(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_STOP_V1: {
      ret = StopV1(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_UNINIT_V1: {
      ret = Uninit(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_SET_PARAM_V1: {
      ret = SetParamV1(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_Do_CALCULATION_V1: {
      ret = DoCalculationV1(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_GET_RESULT_V1: {
      ret = GetResultV1(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_SEND_3A_CTRL_V1: {
      ret = Send3ACtrlV1(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_GET_STATIC_INFO: {
      ret = GetStaticInfo(addr, size);
      break;
    }

    case HAL3A_IPC_CMD_3A_GET_SENSOR_STATIC_INFO: {
      ret = GetSensorStaticInfo(addr, size);
      break;
    }

    default: {
      IPC_LOGE("No IPC cmd:%d supported", cmd);
      break;
    }
  }

  return ret;
}

extern "C" IIPCServerAdapterBase* getInstance(const int32_t sensorOpenIndex,
                                              const int32_t sensorOpenDev,
                                              const uint64_t userId) {
  return Hal3AIPCServer::getInstance(sensorOpenIndex);
}

extern "C" int32_t destroyInstance(const int32_t sensorOpenIndex,
                                   const int32_t sensorOpenDev,
                                   const uint64_t userId) {
  return Hal3AIPCServer::destroyInstance(sensorOpenIndex);
}

extern "C" char* getFeatureName() {
  return HAL3A_FEATURE_NAME;
}

}  // namespace ipc
}  // namespace mtk
