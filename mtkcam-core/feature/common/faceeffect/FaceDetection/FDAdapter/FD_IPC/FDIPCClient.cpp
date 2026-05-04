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
 * MediaTek Inc. (C) 2021. All rights reserved.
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
#define LOG_TAG "MtkCam/fdIPCClient"
//
#include "feature/common/faceeffect/FaceDetection/FDAdapter/FD_IPC/FDIPCClient.h"
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <cstring>
#include <memory>
#include "./FDIPCCommon.h"
#include "./FDIPCData.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_ADAPTER);


using NSCam::ipc::wrapper::ShmMemAlloc;
using NSCam::ipc::wrapper::ShmMemInfo;
using NSCam::ipc::wrapper::ShmMemCreateInstance;
using NSCam::ipc::wrapper::ShmMemDestroyInstance;
using NSCam::ipc::wrapper::IPC_PLATFORM_TYPE;
using NSCam::FD::IPC::IPC_SHM_FD_TYPE;
using NSCam::FD::IPC::IPC_GROUP_FD_GROUP_0;
using NSCam::FD::IPC::IPC_GROUP_FD_GROUP_1;
using NSCam::FD::IPC::IPC_GROUP_FD_GROUP_2;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGCAT(fmt, arg...) CAM_ULOGMD("[CAT][FD] " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define DRAW_TYPE_UI 5

/*
 * Shared Memory Definition
 */
static ShmMemAlloc gIPCClientShmMap[] = {
    {"/mtkFDCreate",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_CREATE,
     sizeof(ShmMemCreateInstance)},
    {"/mtkFDInit",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_INIT,
     sizeof(NSCam::FD::IPC::InitData)},
    {"/mtkFDPreHw",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_PRE_HW,
     sizeof(NSCam::FD::IPC::PreHwData)},
    {"/mtkFDPreAttr",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_PRE_ATTR,
     sizeof(NSCam::FD::IPC::PreAttrData)},
    {"/mtkFDJoin",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_JOIN,
     sizeof(NSCam::FD::IPC::JoinPhaseData)},
    {"/mtkFDGetResult",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_GET_RESULT,
     sizeof(NSCam::FD::IPC::ResultData)},
    {"/mtkFDReset",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_RESET,
     sizeof(NSCam::ipc::wrapper::ShmMemBase)},
    {"/mtkFDPost",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_POST,
     sizeof(NSCam::ipc::wrapper::ShmMemBase)},
    {"/mtkFDDestroy",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_DESTROY,
     sizeof(ShmMemDestroyInstance)},
    {"/mtkFLDMainRoi",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_MAIN_ROI_HWFLD,
     sizeof(NSCam::FD::IPC::FldMainRoiData)},
    {"/mtkFLDMainJoin",
     IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_MAIN_JOIN_HWFLD,
     sizeof(NSCam::FD::IPC::FldJoinPhaseData)},
};


FDIPCClient::FDIPCClient()
  :mIPCUser(IPC_USER::IPC_USER_FD),
   mpIPCClient(nullptr),
   mpShmMgr(nullptr),
   mpResultUI(new MtkCameraFaceMetadata),
   mpResult3A(new MtkCameraFaceMetadata),
   mSensorIdx(0),
   mSensorDev(0),
   mUserId(0),
   mFDW(640),
   mFDH(480) {
  mpFdCal = std::make_shared<fd_cal_struct>();
  init();
}

FDIPCClient::~FDIPCClient() {
  MY_LOGD("++");
  if (mpShmMgr) {
    if (mbServerExist) {
      MY_LOGD("Destroy server instance ++");
      /* Send a IPC command to destroy server instance */
      int ret = 0;
      ShmMemInfo shmInfo;
      ShmMemDestroyInstance* shmDestroy;
      ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                  IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_DESTROY);
      if (ret != 0) {
        MY_LOGE("Unable to get shared memory [%d], ret:%d",
                IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_DESTROY, ret);
      } else {
        shmDestroy = reinterpret_cast<ShmMemDestroyInstance*>(shmInfo.mAddr);
        shmDestroy->sensorIdx = mSensorIdx;
        ret = mpIPCClient->destroyServerInstance(
              mSensorIdx, mIPCUser, shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);
        if (ret != 0) {
          MY_LOGE("Unable to create FD instance on server side, ret:%d", ret);
        } else {
          mbServerExist = false;
        }
      }
      MY_LOGD("Destroy server instance --");
    }
    mpShmMgr->releaseShmMem(mIPCUser, mSensorIdx, gIPCClientShmMap,
                             sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc));
    MY_LOGD("Release all shared memories");
  }
  MY_LOGD("--");
}

void FDIPCClient::init() {
  MY_LOGD("++");
  int ret = 0;

  mpIPCClient =
    IPCClientFactory::getInstance(IPC_PLATFORM_TYPE::IPC_PLATFORM_TYPE_MTK);
  if (mpIPCClient == nullptr) {
    MY_LOGE("Unable to get IPC client");
    return;
  }
  ret = mpIPCClient->init(mSensorIdx);
  if (ret != 0) {
    MY_LOGE("Unalbe to initialize IPC client");
    return;
  }
  mpShmMgr = IPCClientShmMgr::getInstance();
  if (mpShmMgr == nullptr) {
    MY_LOGE("Unable to get shared memory manager");
    return;
  }
  // Register all pre-defined shared memories.
  ret = mpShmMgr->allocateAllShmMems(
      mIPCUser, mSensorIdx, gIPCClientShmMap,
      sizeof(gIPCClientShmMap) / sizeof(ShmMemAlloc));
  if (ret != 0) {
    MY_LOGE("Unable to allocate all shared memories, ret:%d", ret);
    return;
  }

  /* Send a IPC command to create server instance */
  ShmMemInfo shmInfo;
  ShmMemCreateInstance* shmCreate;
  ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                  IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_CREATE);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
            IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_CREATE, ret);
    return;
  }
  shmCreate = reinterpret_cast<ShmMemCreateInstance*>(shmInfo.mAddr);
  shmCreate->sensorIdx = mSensorIdx;
  ret = mpIPCClient->createServerInstance(
        mSensorIdx, mIPCUser, shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);
  if (ret != 0) {
    MY_LOGE("Unable to create FD instance on server side, ret:%d", ret);
  } else {
    mbServerExist = true;
  }
  MY_LOGD("--");
}

/*******************************************************************************
 * FDAdapterBase interface
 ********************************************************************************/

void FDIPCClient::FDVTInit(MTKFDFTInitInfo* FDFTInitInfo) {
  MY_LOGD("++");
  ShmMemInfo shmInfo;
  NSCam::FD::IPC::InitData* pShmBuf;

  mFDW = FDFTInitInfo->FDSrcWidth;
  mFDH = FDFTInitInfo->FDSrcHeight;
  MY_LOGD("FDW:%d, FDH:%d", mFDW, mFDH);

  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_INIT);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
               IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_INIT, ret);
    return;
  }
  pShmBuf = reinterpret_cast<NSCam::FD::IPC::InitData*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;
  std::memcpy(&(pShmBuf->initInfo), FDFTInitInfo, sizeof(MTKFDFTInitInfo));

  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser,  NSCam::FD::IPC::FD_IPC_CMD_INIT,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);

  if (ret != 0) {
    MY_LOGE("Unable to create FD instance on server side, ret:%d", ret);
  }
  MY_LOGD("--");
}


fd_cal_struct* FDIPCClient::preHW(FdOptions* FDOps) {
  ShmMemInfo shmInfo;
  NSCam::FD::IPC::PreHwData* pShmBuf;
  // another round of face detection, reset result status
  mResultStatus = false;
  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_PRE_HW);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
               IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_PRE_HW, ret);
    return nullptr;
  }

  // copy input data into shared memory
  pShmBuf = reinterpret_cast<NSCam::FD::IPC::PreHwData*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;
  pShmBuf->fdOps.copyFrom(FDOps, mFDW, mFDH);

  // execute request
  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser,  NSCam::FD::IPC::FD_IPC_CMD_PRE_HW,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);

  if (ret != 0) {
    MY_LOGE("PreHW fail on server side, ret:%d", ret);
  }

  // copy result from shared memory
  pShmBuf->fdOps.copyTo(FDOps);
  pShmBuf->fdCal.copyTo(mpFdCal);

  return mpFdCal.get();
}


void FDIPCClient::preAttr(PreAttr_param* param,
               unsigned char todoList[][MAX_CROP_NUM],
               unsigned char bufStatus[][MAX_CROP_NUM]) {
  ShmMemInfo shmInfo;
  NSCam::FD::IPC::PreAttrData* pShmBuf;
  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_PRE_ATTR);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
               IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_PRE_ATTR, ret);
    return;
  }

  // copy data into shared memory
  pShmBuf = reinterpret_cast<NSCam::FD::IPC::PreAttrData*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;
  pShmBuf->fdOps.copyFrom(param->FDOps, mFDW, mFDH);
  pShmBuf->fdCal.copyFrom(param->fd_cal_data);
  pShmBuf->isSecureFD = param->isSecureFD;
  for (int i = 0; i < 193; i++) {
    pShmBuf->gammaCtrl[i] = param->gammaCtrl[i];
  }
  for (int i = 0; i < MAX_CROP_NUM; i++) {
    for (int j = 0; j < 8; j++) {
      pShmBuf->workbufList[i][j] = param->workbufList[i][j];
    }
    pShmBuf->patchSize[i] = param->patchSize[i];
  }
  for (int i = 0; i < MAX_AIE_ATTR_TYPE; i++) {
    pShmBuf->AIEAttrTask[i] = param->AIEAttrTask[i];
    for (int j = 0; j < MAX_CROP_NUM; j++) {
      pShmBuf->todoList[i][j] = todoList[i][j];
      pShmBuf->bufStatus[i][j] = bufStatus[i][j];
    }
  }

  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser,  NSCam::FD::IPC::FD_IPC_CMD_PRE_ATTR,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);

  if (ret != 0) {
    MY_LOGE("preAttr fail on server side, ret:%d", ret);
  }
  // copy result from shared memory
  // TODO(Peter): todoList & bufStatus are copy
  // If we need them in later function, we should
  // use call by reference
  pShmBuf->fdOps.copyTo(param->FDOps);
  param->isSecureFD = pShmBuf->isSecureFD;
  for (int i = 0; i < 193; i++) {
    param->gammaCtrl[i] = pShmBuf->gammaCtrl[i];
  }
  for (int i = 0; i < MAX_CROP_NUM; i++) {
    for (int j = 0; j < 8; j++) {
      param->workbufList[i][j] = pShmBuf->workbufList[i][j];
    }
    param->patchSize[i] = pShmBuf->patchSize[i];
  }
  for (int i = 0; i < MAX_AIE_ATTR_TYPE; i++) {
    param->AIEAttrTask[i] = pShmBuf->AIEAttrTask[i];
    for (int j = 0; j < MAX_CROP_NUM; j++) {
      todoList[i][j] = pShmBuf->todoList[i][j];
      bufStatus[i][j] = pShmBuf->bufStatus[i][j];
    }
  }
}


void FDIPCClient::FDVTMainPostPhase() {
  ShmMemInfo shmInfo;
  NSCam::ipc::wrapper::ShmMemBase* pShmBuf;

  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_POST);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
               IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_POST, ret);
    return;
  }

  pShmBuf = reinterpret_cast<NSCam::ipc::wrapper::ShmMemBase*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;

  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser,  NSCam::FD::IPC::FD_IPC_CMD_POST,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_1);

  if (ret != 0) {
    MY_LOGE("FDVTMainPostPhase fail on server side, ret:%d", ret);
  }
}


void FDIPCClient::FDVTMainJoinPhase(unsigned char* bufStatus,
    int16_t gender_FM[][MAX_AIE2_ATT_LEN],
    int idx_attr) {
  ShmMemInfo shmInfo;
  NSCam::FD::IPC::JoinPhaseData* pShmBuf;

  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_JOIN);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
               IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_JOIN, ret);
    return;
  }
  pShmBuf =
    reinterpret_cast<NSCam::FD::IPC::JoinPhaseData*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;

  // copy data to shared memory
  pShmBuf->idx_attr = idx_attr;
  for (int i = 0; i < MAX_CROP_NUM; i++) {
    pShmBuf->bufStatus[i] = *(bufStatus + i);
    for (int j = 0; j < MAX_AIE2_ATT_LEN; j++) {
      pShmBuf->mgender_FM[i][j] = gender_FM[i][j];
    }
  }

  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser, NSCam::FD::IPC::FD_IPC_CMD_JOIN,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);

  if (ret != 0) {
    MY_LOGE("FDVTMainJoinPhase fail on server side, ret:%d", ret);
  }
}


void FDIPCClient::FDVTGetICSResult(MUINT8* fd_result,
                        MUINT8* pbuf,
                        MUINT32 FDhw_W,
                        MUINT32 FDhw_H,
                        int lcm,
                        int sensor,
                        int camera_type,
                        int draw_type) {
  ShmMemInfo shmInfo;
  NSCam::FD::IPC::ResultData* pShmBuf;

  if (mResultStatus) {
    if (draw_type == DRAW_TYPE_UI) {
      std::memcpy(fd_result, mpResultUI.get(),
                  sizeof(MtkCameraFaceMetadata));
    } else {
      std::memcpy(fd_result, mpResult3A.get(),
                  sizeof(MtkCameraFaceMetadata));
    }
    mResultStatus = !mResultStatus;
    return;
  }
  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_GET_RESULT);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
               IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_GET_RESULT, ret);
    return;
  }
  pShmBuf = reinterpret_cast<NSCam::FD::IPC::ResultData*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;
  pShmBuf->FDhw_W = FDhw_W;
  pShmBuf->FDhw_H = FDhw_H;

  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser,  NSCam::FD::IPC::FD_IPC_CMD_GET_RESULT,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);

  if (ret != 0) {
    MY_LOGE("FDVTGetICSResult fail on server side, ret:%d", ret);
  }

  if (draw_type == DRAW_TYPE_UI) {
    std::memcpy(fd_result, &(pShmBuf->faceMetaUI),
                sizeof(MtkCameraFaceMetadata));
  } else {
    std::memcpy(fd_result, &(pShmBuf->faceMeta3A),
                sizeof(MtkCameraFaceMetadata));
  }
  mResultStatus = !mResultStatus;
  *mpResultUI = pShmBuf->faceMetaUI;
  *mpResult3A = pShmBuf->faceMeta3A;
}


void FDIPCClient::FDVTReset() {
  ShmMemInfo shmInfo;
  NSCam::ipc::wrapper::ShmMemBase* pShmBuf;

  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
                              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_RESET);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
               IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_RESET, ret);
    return;
  }

  pShmBuf = reinterpret_cast<NSCam::ipc::wrapper::ShmMemBase*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;

  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser,  NSCam::FD::IPC::FD_IPC_CMD_RESET,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_2);

  if (ret != 0) {
    MY_LOGE("FDVTReset fail on server side, ret:%d", ret);
  }
}

void FDIPCClient::FDVTMainROIforHWFLD(
  uint16_t ROIRIP[][6],
  int* nFLD) {
  ShmMemInfo shmInfo;
  NSCam::FD::IPC::FldMainRoiData* pShmBuf;

  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_MAIN_ROI_HWFLD);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
        IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_MAIN_ROI_HWFLD, ret);
    return;
  }

  pShmBuf = reinterpret_cast<NSCam::FD::IPC::FldMainRoiData*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;

  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser,  NSCam::FD::IPC::FD_IPC_CMD_MAIN_ROI_HWFLD,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);

  if (ret != 0) {
    MY_LOGE("FDVTMainROIforHWFLD fail on server side, ret:%d", ret);
  } else {
    // copy data from shared memory
    *nFLD = pShmBuf->nFld;
    for (int i = 0; i < MAX_CROP_NUM; i++) {
      for (int j = 0; j < 6; j++) {
        ROIRIP[i][j] = pShmBuf->mFLDWorkbuf[i][j];
      }
    }
  }
}

void FDIPCClient::FDVTMainJoinHWFLD(int16_t fldResult[][26],
                         int16_t nFLD) {
  ShmMemInfo shmInfo;
  NSCam::FD::IPC::FldJoinPhaseData* pShmBuf;

  int ret = mpShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx,
              IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_MAIN_JOIN_HWFLD);
  if (ret != 0) {
    MY_LOGE("Unable to get shared memory [%d], ret:%d",
        IPC_SHM_FD_TYPE::IPC_SHM_FD_TYPE_MAIN_JOIN_HWFLD, ret);
    return;
  }

  pShmBuf = reinterpret_cast<NSCam::FD::IPC::FldJoinPhaseData*>(shmInfo.mAddr);
  pShmBuf->sensorIdx = mSensorIdx;

  // copy data to shared memory
  pShmBuf->nFld = nFLD;
  for (int i = 0; i < MAX_CROP_NUM; i++) {
    for (int j = 0; j < MAX_FLD_LEN; j++) {
      pShmBuf->mFLDResultbuf[i][j] = fldResult[i][j];
    }
  }

  ret = mpIPCClient->requestSync(
        mSensorIdx, mIPCUser,  NSCam::FD::IPC::FD_IPC_CMD_MAIN_JOIN_HWFLD,
        shmInfo.mHandle, IPC_GROUP_FD_GROUP_0);

  if (ret != 0) {
    MY_LOGE("FDVTMainJoinHWFLD fail on server side, ret:%d", ret);
  }
}
