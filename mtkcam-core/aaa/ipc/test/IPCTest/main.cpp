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
#define LOG_TAG "IPC_Test"

#include <Hal3A/Hal3AParam.h>
#include <IPCClientFactory.h>
#include <IPCClientShmMgr.h>
#include <IPCServerFactory.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <thread>

#ifdef SHM_TEST
#udef SHM_TEST
#endif

static bool gServerRunning = false;
static int gSensorIdx = 0;
static int gSensorDev = 1;

typedef struct {
  int32_t val1;
  float val2;
  uint8_t reserved[200];
} TestMem1;

static mtk::ipc::ShmMemAlloc gHal3AClientShmMap[] = {
    {"/mtkHalIspCreate", mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE,
     sizeof(mtk::ipc::HalISP_Create)},
    {"/mtkHalIspQueryVersion",
     mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_QUERY_VERSION,
     sizeof(mtk::ipc::HalISP_QueryVersion)},
    {"/mtkHal3aCreate", mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_CREATE,
     sizeof(mtk::ipc::Hal3A_Create)},
};

void ServerFunc() {
  int32_t ret = 0;
  mtk::ipc::IIPCServer* pIPCServer;
  mtk::ipc::IPCServerShmMgr* pServerShmMgr = NULL;
  mtk::ipc::ShmMemInfo serverShmInfoHal3ATest1;
  mtk::ipc::ShmMemInfo serverShmInfoHal3ATest2;
  int32_t serverHandleHal3ATest1 = 0;
  int32_t serverHandleHal3ATest2 = 0;

  IPC_LOGD("Server, starting ipc test.");

  gServerRunning = true;

  pIPCServer = mtk::ipc::IPCServerFactory::getInstance(IPC_PLATFORM_TYPE_MTK);
  if (pIPCServer == NULL) {
    IPC_LOGE("Server, no IPC instance found");
    goto Exit;
  }

  ret = pIPCServer->init();
  if (ret != 0) {
    IPC_LOGE("Server, can't initialize IPC instance");
    goto Exit;
  }

  IPC_LOGD("Server, ipc server init done.");

  while (gServerRunning) {
    usleep(100 * 1000);
  }

Exit:

  IPC_LOGD("Server, --.");

  return;
}

int main() {
  int32_t ret = 0;
  mtk::ipc::IIPCClient* pIPCClient;
  std::thread serverThread(ServerFunc);
  mtk::ipc::IPCClientShmMgr* pClientShmMgr = NULL;
  mtk::ipc::ShmMemInfo clientShmInfoHalIspCreate;
  mtk::ipc::ShmMemInfo clientShmInfoIspVersion;
  mtk::ipc::ShmMemInfo clientShmInfoHal3ACreate;
  mtk::ipc::HalISP_Create* pShmBufHalIspCreate = NULL;
  mtk::ipc::HalISP_QueryVersion* pShmBufHalIspVersion = NULL;
  mtk::ipc::Hal3A_Create* pShmBufHal3ACreate = NULL;
  mtk::ipc::IPC_CMD ipcCmd;

  IPC_LOGD("Client, starting ipc test.");

#ifdef SHM_TEST
  IPC_LOGD("SHM_TEST is defined");
#endif

  pIPCClient = mtk::ipc::IPCClientFactory::getInstance(IPC_PLATFORM_TYPE_MTK);
  if (pIPCClient == NULL) {
    IPC_LOGE("Client, can't get IPC instance.");
    goto Exit;
  }

  ret = pIPCClient->init(gSensorIdx);
  if (ret != 0) {
    IPC_LOGE("Client, can't initialize IPC instance.");
    goto Exit;
  }

  pClientShmMgr = mtk::ipc::IPCClientShmMgr::getInstance();
  if (NULL == pClientShmMgr) {
    IPC_LOGE("Client, no SHM mgr found");
    goto Exit;
  }

  // Waiting for server running.
  usleep(100 * 1000);

  IPC_LOGD("Client, allocating all shared memories.");

  /**
   * Register shared memories to Shm Client
   **/
  ret = pClientShmMgr->allocateAllShmMems(
      gSensorIdx, gHal3AClientShmMap,
      sizeof(gHal3AClientShmMap) / sizeof(ShmMemAlloc));
  if (0 != ret) {
    IPC_LOGE("Client, can't register all shm.");
    goto Exit;
  }

  IPC_LOGD("Client, handling requests");

  /**
   * HalIsp_Create
   **/
  ret =
      pClientShmMgr->getShmInfo(clientShmInfoHalIspCreate, gSensorIdx,
                                mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE);
  if (0 != ret) {
    IPC_LOGE("Client, can't get registered shm info. type:%d",
             mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE);
    goto Exit;
  }

  pShmBufHalIspCreate = reinterpret_cast<mtk::ipc::HalISP_Create*>(
      clientShmInfoHalIspCreate.mAddr);
  if (pShmBufHalIspCreate == NULL) {
    IPC_LOGE("Client, unable to get shared memory, sensorIdx:%d", gSensorIdx);
    goto Exit;
  }

  pShmBufHalIspCreate->sensorIdx = gSensorIdx;
  pShmBufHalIspCreate->sensorDev = gSensorDev;

  ipcCmd = IPC_CMD_ISP_CREATE;
  IPC_LOGD("Client, sending requests, cmd:%d", ipcCmd);

  ret = pIPCClient->requestSync(gSensorIdx, ipcCmd,
                                clientShmInfoHalIspCreate.mHandle,
                                IPC_HALISP_GROUP_0);
  if (ret != 0) {
    IPC_LOGE("Client, unable to send request to server, sensorIdx:%d, cmd:%d",
             gSensorIdx, ipcCmd);
    goto Exit;
  }

  /**
   * HalISP_QueryVersion
   **/
  ret = pClientShmMgr->getShmInfo(
      clientShmInfoIspVersion, gSensorIdx,
      mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_QUERY_VERSION);
  if (0 != ret) {
    IPC_LOGE("Client, can't get registered shm info. type:%d",
             IPC_SHM_TYPE::IPC_SHM_HALISP_QUERY_VERSION);
    goto Exit;
  }

  pShmBufHalIspVersion = reinterpret_cast<mtk::ipc::HalISP_QueryVersion*>(
      clientShmInfoIspVersion.mAddr);
  if (pShmBufHalIspVersion == NULL) {
    IPC_LOGE("Client, unable to get shared memory, sensorIdx:%d", gSensorIdx);
    goto Exit;
  }

  ipcCmd = IPC_CMD_ISP_QUERY_VERSION;
  IPC_LOGD("Client, sending requests, cmd:%d", ipcCmd);

  ret = pIPCClient->requestSync(gSensorIdx, ipcCmd,
                                clientShmInfoIspVersion.mHandle,
                                mtk::ipc::IPC_HALISP_GROUP_1);
  if (ret != 0) {
    IPC_LOGE("Client, unable to send request to server, sensorIdx:%d, cmd:%d",
             gSensorIdx, ipcCmd);
    goto Exit;
  }

  IPC_LOGD("Client, get ISP version:0x%x", pShmBufHalIspVersion->version);

  /**
   * Hal3A_Create
   **/
  ret = pClientShmMgr->getShmInfo(clientShmInfoHal3ACreate, gSensorIdx,
                                  mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_CREATE);
  if (0 != ret) {
    IPC_LOGE("Client, can't get registered shm info. type:%d",
             IPC_SHM_TYPE::IPC_SHM_HAL3A_CREATE);
    goto Exit;
  }

  pShmBufHal3ACreate =
      reinterpret_cast<Hal3A_Create*>(clientShmInfoHal3ACreate.mAddr);
  if (pShmBufHal3ACreate == NULL) {
    IPC_LOGE("Client, unable to get shared memory, sensorIdx:%d", gSensorIdx);
    goto Exit;
  }

  pShmBufHal3ACreate->sensorIdx = gSensorIdx;
  pShmBufHal3ACreate->sensorDev = gSensorDev;

  ipcCmd = IPC_CMD_3A_CREATE;
  IPC_LOGD("Client, sending requests, cmd:%d", ipcCmd);

  ret = pIPCClient->requestSync(gSensorIdx, ipcCmd,
                                clientShmInfoHal3ACreate.mHandle,
                                mtk::ipc::IPC_HAL3A_GROUP_0);
  if (ret != 0) {
    IPC_LOGE("Client, unable to send request to server, sensorIdx:%d, cmd:%d",
             gSensorIdx, ipcCmd);
    goto Exit;
  }

Exit:

  gServerRunning = false;

  serverThread.join();

  IPC_LOGD("Client, --.");

  return 0;
}
