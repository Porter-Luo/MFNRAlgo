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
#define LOG_TAG "ShmTest"

#include <Hal3A/Hal3AParam.h>
#include <IPCClientShmMgr.h>
#include <IPCCommon.h>
#include <IPCLog.h>
#include <IPCServerShmMgr.h>
#include <stdint.h>

#if 0
#ifdef IPC_LOGD
#undef IPC_LOGD
#endif
#define IPC_LOGD(FMT, ARG...)                        \
  do {                                               \
    ::printf("[%s] " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)

#ifdef IPC_LOGE
#undef IPC_LOGE
#endif
#define IPC_LOGE(FMT, ARG...)                        \
  do {                                               \
    ::printf("[%s] " FMT "\n", __FUNCTION__, ##ARG); \
  } while (0)
#endif

struct Hal3A_Test_Struct1 {
#define Hal3A_Test_Struct1_ARR_LEN 100
  int32_t intVal1;
  float fltVal1;
  uint8_t byteArr1[Hal3A_Test_Struct1_ARR_LEN];

  Hal3A_Test_Struct1() {
    intVal1 = 10;
    fltVal1 = 3.2;
    for (int i = 0; i < Hal3A_Test_Struct1_ARR_LEN; i++) {
      byteArr1[i] = i;
    }
  }
  bool isEqueal(Hal3A_Test_Struct1* pObj) {
    if (this->intVal1 != pObj->intVal1) {
      return false;
    }
    if (this->fltVal1 != pObj->fltVal1) {
      return false;
    }
    for (int i = 0; i < Hal3A_Test_Struct1_ARR_LEN; i++) {
      if (this->byteArr1[i] != pObj->byteArr1[i]) {
        return false;
      }
    }
    return true;
  }
};
struct Hal3A_Test_Struct2 {
#define Hal3A_Test_Struct2_ARR_LEN 256
  float byteArr1[Hal3A_Test_Struct2_ARR_LEN];
  float fltVal1;

  Hal3A_Test_Struct2() {
    fltVal1 = 1.9;
    for (int i = 0; i < Hal3A_Test_Struct2_ARR_LEN; i++) {
      byteArr1[i] = i * fltVal1;
    }
  }
  bool isEqueal(Hal3A_Test_Struct2* pObj) {
    if (this->fltVal1 != pObj->fltVal1) {
      return false;
    }
    for (int i = 0; i < Hal3A_Test_Struct2_ARR_LEN; i++) {
      if (this->byteArr1[i] != pObj->byteArr1[i]) {
        return false;
      }
    }
    return true;
  }
};

static mtk::ipc::ShmMemAlloc gHal3AClientShmMap[] = {
    {"/mtkHal3aCreate", mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE,
     sizeof(Hal3A_Test_Struct1)},
    {"/mtkHal3aConfigV1", mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_START_V1,
     sizeof(Hal3A_Test_Struct2)},
    {"/mtkHal3aDoCalculationV1",
     mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_DO_CALCULATION_V1,
     sizeof(mtk::ipc::hal3a_v1_0::Hal3A_DoCalculation)},
};

int main() {
  int32_t ret = 0;
  uint32_t sensorIdx = 0;
  mtk::ipc::IPCServerShmMgr* pServerShmMgr = NULL;
  mtk::ipc::IPCClientShmMgr* pClientShmMgr = NULL;
  mtk::ipc::ShmMemInfo clientShmInfoHal3ATest1;
  mtk::ipc::ShmMemInfo clientShmInfoHal3ATest2;
  mtk::ipc::ShmMemInfo clientShmInfoHal3ATest3;
  mtk::ipc::ShmMemInfo serverShmInfoHal3ATest1;
  mtk::ipc::ShmMemInfo serverShmInfoHal3ATest2;
  mtk::ipc::ShmMemInfo serverShmInfoHal3ATest3;
  int32_t serverHandleHal3ATest1 = 0;
  int32_t serverHandleHal3ATest2 = 0;
  int32_t serverHandleHal3ATest3 = 0;
  mtk::ipc::hal3a_v1_0::Hal3A_DoCalculation* clientShmInfoHal3ATest3Addr = NULL;
  mtk::ipc::hal3a_v1_0::Hal3A_DoCalculation* serverShmInfoHal3ATest3Addr = NULL;
  bool bEqual = false;
  bool bPass = false;

  IPC_LOGD("Shm test starting...");

#ifdef SHM_TEST
  IPC_LOGD("SHM_TEST is defined");
#endif

  pServerShmMgr = mtk::ipc::IPCServerShmMgr::getInstance();
  if (NULL == pServerShmMgr) {
    IPC_LOGE("No server SHM mgr found");
    goto Exit;
  }

  pClientShmMgr = mtk::ipc::IPCClientShmMgr::getInstance();
  if (NULL == pClientShmMgr) {
    IPC_LOGE("No client SHM mgr found");
    goto Exit;
  }

  IPC_LOGD("Starting allocating shared memories.");

  /**
   * Register shared memories to Shm Client
   **/
  ret = pClientShmMgr->allocateAllShmMems(
      sensorIdx, gHal3AClientShmMap,
      sizeof(gHal3AClientShmMap) / sizeof(mtk::ipc::ShmMemAlloc));
  if (0 != ret) {
    IPC_LOGE("Client, can't register all shm.");
    goto Exit;
  }

  ret =
      pClientShmMgr->getShmInfo(clientShmInfoHal3ATest1, sensorIdx,
                                mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE);
  if (0 != ret) {
    IPC_LOGE("Client, can't get registered shm info. type:%d",
             IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE);
    goto Exit;
  }

  ret =
      pClientShmMgr->getShmInfo(clientShmInfoHal3ATest2, sensorIdx,
                                mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_START_V1);
  if (0 != ret) {
    IPC_LOGE("Client, can't get registered shm info. type:%d",
             IPC_SHM_TYPE::IPC_SHM_HAL3A_START_V1);
    goto Exit;
  }

  ret = pClientShmMgr->getShmInfo(
      clientShmInfoHal3ATest3, sensorIdx,
      mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_DO_CALCULATION_V1);
  if (0 != ret) {
    IPC_LOGE("Client, can't get registered shm info. type:%d",
             mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_DO_CALCULATION_V1);
    goto Exit;
  }

  IPC_LOGD("Checking virtual addresses.");

  /**
   * Check the virtual address of shared memories on client side
   **/
  if (NULL == clientShmInfoHal3ATest1.mAddr ||
      clientShmInfoHal3ATest1.mSize != sizeof(Hal3A_Test_Struct1)) {
    IPC_LOGE(
        "Server, the contents of shm are invalid. type:%d, addr:0x%x, size:%d",
        mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE,
        clientShmInfoHal3ATest1.mAddr, clientShmInfoHal3ATest1.mSize);
    goto Exit;
  }
  if (NULL == clientShmInfoHal3ATest2.mAddr ||
      clientShmInfoHal3ATest2.mSize != sizeof(Hal3A_Test_Struct2)) {
    IPC_LOGE(
        "Server, virtual address of shm is invalid. type:%d, addr:0x%x, "
        "size:%d",
        mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_START_V1,
        clientShmInfoHal3ATest2.mAddr, clientShmInfoHal3ATest2.mSize);
    goto Exit;
  }
  if (NULL == clientShmInfoHal3ATest3.mAddr ||
      clientShmInfoHal3ATest3.mSize !=
          sizeof(mtk::ipc::hal3a_v1_0::Hal3A_DoCalculation)) {
    IPC_LOGE(
        "Server, virtual address of shm is invalid. type:%d, addr:0x%x, "
        "size:%d",
        mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_DO_CALCULATION_V1,
        clientShmInfoHal3ATest3.mAddr, clientShmInfoHal3ATest3.mSize);
    goto Exit;
  }

  IPC_LOGD("Registering buffers to Shm server");

  /**
   * Register shared memories to Shm Server
   **/
  ret = pServerShmMgr->registerBuffer(clientShmInfoHal3ATest1.mFd,
                                      clientShmInfoHal3ATest1.mSize,
                                      &serverHandleHal3ATest1);
  if (0 != ret) {
    IPC_LOGE("Server, can't register shm info. type:%d",
             mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE);
    goto Exit;
  }
  ret = pServerShmMgr->registerBuffer(clientShmInfoHal3ATest2.mFd,
                                      clientShmInfoHal3ATest2.mSize,
                                      &serverHandleHal3ATest2);
  if (0 != ret) {
    IPC_LOGE("Server, can't register shm info. type:%d",
             mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_START_V1);
    goto Exit;
  }
  ret = pServerShmMgr->registerBuffer(clientShmInfoHal3ATest3.mFd,
                                      clientShmInfoHal3ATest3.mSize,
                                      &serverHandleHal3ATest3);
  if (0 != ret) {
    IPC_LOGE("Server, can't register shm info. type:%d",
             mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_DO_CALCULATION_V1);
    goto Exit;
  }

  ret = pServerShmMgr->getShmInfo(serverHandleHal3ATest1,
                                  serverShmInfoHal3ATest1);
  if (0 != ret) {
    IPC_LOGE("Server, can't get registered shm info. type:%d",
             mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE);
    goto Exit;
  }
  ret = pServerShmMgr->getShmInfo(serverHandleHal3ATest2,
                                  serverShmInfoHal3ATest2);
  if (0 != ret) {
    IPC_LOGE("Server, can't get registered shm info. type:%d",
             mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_START_V1);
    goto Exit;
  }
  ret = pServerShmMgr->getShmInfo(serverHandleHal3ATest3,
                                  serverShmInfoHal3ATest3);
  if (0 != ret) {
    IPC_LOGE("Server, can't get registered shm info. type:%d",
             mtk::ipc::IPC_SHM_TYPE::IPC_SHM_HAL3A_DO_CALCULATION_V1);
    goto Exit;
  }

  IPC_LOGD("Checking the virautl address of shm");

  /**
   * Check the virtual address of shared memories on server side
   **/
  if (NULL == serverShmInfoHal3ATest1.mAddr) {
    IPC_LOGE("Server, virtual address of shm is invalid. type:%d",
             IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE);
    goto Exit;
  }
  if (NULL == serverShmInfoHal3ATest2.mAddr) {
    IPC_LOGE("Server, virtual address of shm is invalid. type:%d",
             IPC_SHM_TYPE::IPC_SHM_HAL3A_START_V1);
    goto Exit;
  }
  if (NULL == serverShmInfoHal3ATest3.mAddr) {
    IPC_LOGE("Server, virtual address of shm is invalid. type:%d",
             IPC_SHM_TYPE::IPC_SHM_HAL3A_DO_CALCULATION_V1);
    goto Exit;
  }

  IPC_LOGD("Checking the data consistency");

  /**
   * Check data in shared memories is consistent for both client and server.
   **/
  bEqual =
      (reinterpret_cast<Hal3A_Test_Struct1*>(clientShmInfoHal3ATest1.mAddr))
          ->isEqueal(reinterpret_cast<Hal3A_Test_Struct1*>(
              serverShmInfoHal3ATest1.mAddr));
  if (!bEqual) {
    IPC_LOGE("The contents of shared memory are not consistent, type:%d",
             IPC_SHM_TYPE::IPC_SHM_HALISP_CREATE);
    goto Exit;
  }
  bEqual =
      (reinterpret_cast<Hal3A_Test_Struct1*>(clientShmInfoHal3ATest2.mAddr))
          ->isEqueal(reinterpret_cast<Hal3A_Test_Struct2*>(
              serverShmInfoHal3ATest2.mAddr));
  if (!bEqual) {
    IPC_LOGE("The contents of shared memory are not consistent, type:%d",
             IPC_SHM_TYPE::IPC_SHM_HAL3A_START_V1);
    goto Exit;
  }

  clientShmInfoHal3ATest3Addr =
      (hal3a_v1_0::Hal3A_DoCalculation*)clientShmInfoHal3ATest3.mAddr;
  serverShmInfoHal3ATest3Addr =
      (hal3a_v1_0::Hal3A_DoCalculation*)serverShmInfoHal3ATest3.mAddr;

  memset(clientShmInfoHal3ATest3Addr, 0xFE,
         sizeof(hal3a_v1_0::Hal3A_DoCalculation));

  for (int i = 9; i < 100; i++) {
    uint8_t* ptr = reinterpret_cast<uint8_t*>(serverShmInfoHal3ATest3Addr);
    if (*(ptr + i) != 0xFE) {
      IPC_LOGE("Data inconsistant, idx:%d, %d is not 0xFE", i, *(ptr + i));
      goto Exit;
    }
  }

  // All tests pass!!
  bPass = true;

Exit:

  if (NULL != pClientShmMgr) {
    ret = pClientShmMgr->releaseAllShmMems();
    if (0 != ret) {
      IPC_LOGE("Client, can't release all shm info");
    }
  }

  if (bPass) {
    IPC_LOGD("PASS");
  } else {
    IPC_LOGE("NG");
  }

  return 0;
}
