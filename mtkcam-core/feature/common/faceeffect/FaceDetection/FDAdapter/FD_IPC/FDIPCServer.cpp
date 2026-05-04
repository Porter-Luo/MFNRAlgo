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
#define LOG_TAG "MtkCam/fdIPCServer"

#include "feature/common/faceeffect/FaceDetection/FDAdapter/FD_IPC/FDIPCServer.h"
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <cstring>
#include <memory>
#include <map>
#include <mutex>
#include <unordered_map>
#include "./FDIPCData.h"
#include "./FDIPCCommon.h"


CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_ADAPTER);


#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) \
  CAM_ULOGM_FATAL("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) \
  CAM_ULOGM_FATAL("(%d)[%s] " fmt, ::gettid(), __FUNCTION__, ##arg)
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


static std::map<uint32_t, std::unique_ptr<FDIPCServer>> g_multiton;
std::mutex g_mutex;
/*******************************************************************************
 * Public API
 ********************************************************************************/
FDIPCServer*
FDIPCServer::getInstance(const int32_t sensorIdx,
                         const int32_t sensorDev,
                         const uint64_t userId) {
  std::lock_guard<std::mutex> lock(g_mutex);
  auto iter = g_multiton.find(sensorIdx);

  if (iter != g_multiton.end()) {
    return iter->second.get();
  } else {
    g_multiton[sensorIdx] = std::make_unique<FDIPCServer>(sensorIdx);
    return g_multiton[sensorIdx].get();
  }
}

FDIPCServer::FDIPCServer(uint32_t sensorIdx) {
  mSensorIdx = sensorIdx;
}

int32_t
FDIPCServer::init(IIPCCmdDispatcher* pDispatcher) {
  MY_LOGD("++");
  if (!mbInited) {
    mpShmMgr = IPCServerShmMgr::getInstance();
    if (mpShmMgr == nullptr) {
      MY_LOGE("Unable to get the shared memory manager on server side.");
      return -1;
    }

    int ret = pDispatcher->registerHandler(
      NSCam::ipc::wrapper::IPC_USER_FD, mSensorIdx,
      std::bind(&FDIPCServer::cmdHandler, this, std::placeholders::_1,
                std::placeholders::_2, std::placeholders::_3));
    if (ret != 0) {
      MY_LOGE("Unable to register cmd handler to IPC server");
      return -1;
    }
    mpMTKFDVTObj = MTKDetection::createInstance(DRV_FD_OBJ_HW);
    mFDWorkingBufferSize = 4194304;  // 4M: 1024*1024*4
    mFDWorkingBuffer.reset(new unsigned char[mFDWorkingBufferSize]);
    mbInited = true;
  } else {
    MY_LOGW("FD IPC Server has already been initialized");
  }

  MY_LOGD("--");
  return 0;
}


int32_t
FDIPCServer::FDVTInit(void* addr, uint32_t size) {
  MY_LOGD("++");
  MTKFDFTInitInfo initInfo =
    reinterpret_cast<NSCam::FD::IPC::InitData*>(addr)->initInfo;
  initInfo.WorkingBufSize = mFDWorkingBufferSize;
  initInfo.WorkingBufAddr = mFDWorkingBuffer.get();
  initInfo.FDImageWidthArray = nullptr;
  initInfo.FDImageHeightArray = nullptr;
  initInfo.LockOtBufferFunc = nullptr;
  initInfo.UnlockOtBufferFunc = nullptr;
  initInfo.lockAgent = nullptr;
  mFDW = initInfo.FDSrcWidth;
  mFDH = initInfo.FDSrcHeight;
  MY_LOGD("FDW:%d, FDH:%d", mFDW, mFDH);

  mpMTKFDVTObj->FDVTInit(&initInfo);
  MY_LOGD("--");
  return 0;
}


int32_t
FDIPCServer::preHW(void* addr, uint32_t size) {
  NSCam::FD::IPC::PreHwData* preHwData =
      reinterpret_cast<NSCam::FD::IPC::PreHwData*>(addr);

  FDVT_OPERATION_MODE_ENUM mode;
  mpMTKFDVTObj->FDVTGetMode(&mode);

  FdOptions FDOps;
  preHwData->fdOps.copyTo(&FDOps);

  FDOps.ImageBufferPhyPlane1 = nullptr;
  FDOps.ImageBufferPhyPlane2 = nullptr;
  FDOps.ImageBufferPhyPlane3 = nullptr;
  FDOps.ImageBufferY =
    reinterpret_cast<MUINT8*>(preHwData->fdOps.imageBuffer);
  FDOps.ImageBufferUV20 =
    reinterpret_cast<MUINT8*>(preHwData->fdOps.imageBuffer) + (mFDW * mFDH);
  FDOps.ImageBufferRGB565 =
    reinterpret_cast<MUINT8*>(preHwData->fdOps.imageBuffer);
  FDOps.ImageBufferSrcVirtual =
    reinterpret_cast<MUINT8*>(preHwData->fdOps.imageBuffer);

  mpMTKFDVTObj->FDVTMain(&FDOps);
  if (FDOps.doPhase2) {
    mpFd_cal_data = mpMTKFDVTObj->FDGetCalData();
    // copy data to shared memory
    preHwData->fdCal.copyFrom(mpFd_cal_data);
    preHwData->fdOps.copyFrom(&FDOps, mFDW, mFDH);
  } else {
    MY_LOGW("skip phase2");
  }
  return 0;
}


int32_t
FDIPCServer::preAttr(void* addr, uint32_t size) {
  NSCam::FD::IPC::PreAttrData* preAttrData =
    reinterpret_cast<NSCam::FD::IPC::PreAttrData*>(addr);

  preAttrData->fdCal.copyTo(mpFd_cal_data);

  mpMTKFDVTObj->FDVTMainFastPhase(preAttrData->gammaCtrl);
  if ((preAttrData->fdOps.doGender ||
       preAttrData->fdOps.doPose)
       && !preAttrData->isSecureFD) {
    uint16_t* workbuf_temp[MAX_CROP_NUM] = {
      preAttrData->workbufList[0], preAttrData->workbufList[1],
      preAttrData->workbufList[2], preAttrData->workbufList[3],
      preAttrData->workbufList[4], preAttrData->workbufList[5],
      preAttrData->workbufList[6], preAttrData->workbufList[7],
      preAttrData->workbufList[8], preAttrData->workbufList[9],
      preAttrData->workbufList[10], preAttrData->workbufList[11],
      preAttrData->workbufList[12], preAttrData->workbufList[13],
      preAttrData->workbufList[14], preAttrData->workbufList[15]
    };
    uint16_t** pworkbufList = workbuf_temp;
    mpMTKFDVTObj->FDVTMainCropPhaseV2(preAttrData->todoList,
                                      preAttrData->bufStatus,
                                      pworkbufList,
                                      preAttrData->patchSize,
                                      preAttrData->AIEAttrTask);
  }
  return 0;
}


int32_t
FDIPCServer::FDVTMainPostPhase(void* addr, uint32_t size) {
  mpMTKFDVTObj->FDVTMainPostPhase();
  return 0;
}


int32_t
FDIPCServer::FDVTMainJoinPhase(void* addr, uint32_t size) {
  NSCam::FD::IPC::JoinPhaseData* joinData =
    reinterpret_cast<NSCam::FD::IPC::JoinPhaseData*>(addr);

  mpMTKFDVTObj->FDVTMainJoinPhaseV2(
    joinData->bufStatus,
    joinData->mgender_FM,
    joinData->idx_attr);

  return 0;
}


int32_t
FDIPCServer::FDVTGetICSResult(void* addr, uint32_t size) {
  NSCam::FD::IPC::ResultData* resultData =
    reinterpret_cast<NSCam::FD::IPC::ResultData*>(addr);

  // for UI
  mpMTKFDVTObj->FDVTGetICSResult(
    reinterpret_cast<MUINT8*>(&(resultData->faceMetaUI)),
    reinterpret_cast<MUINT8*>(resultData->buf),
    resultData->FDhw_W,
    resultData->FDhw_H,
    0, 0, 0, 5);
  // for 3A
  mpMTKFDVTObj->FDVTGetICSResult(
    reinterpret_cast<MUINT8*>(&(resultData->faceMeta3A)),
    reinterpret_cast<MUINT8*>(resultData->buf),
    resultData->FDhw_W,
    resultData->FDhw_H,
    0, 0, 0, 1);

  return 0;
}


int32_t
FDIPCServer::FDVTReset(void* addr, uint32_t size) {
  mpMTKFDVTObj->FDVTReset();
  return 0;
}


int32_t
FDIPCServer::FDVTMainROIforHWFLD(void* addr, uint32_t size) {
  NSCam::FD::IPC::FldMainRoiData* fldMainRoiData =
    reinterpret_cast<NSCam::FD::IPC::FldMainRoiData*>(addr);

  mpMTKFDVTObj->FDVTMainROIforHWFLD(fldMainRoiData->mFLDWorkbuf,
                                    &(fldMainRoiData->nFld));
  return 0;
}


int32_t
FDIPCServer::FDVTMainJoinHWFLD(void* addr, uint32_t size) {
  NSCam::FD::IPC::FldJoinPhaseData* fldJoinPhaseData =
    reinterpret_cast<NSCam::FD::IPC::FldJoinPhaseData*>(addr);

  mpMTKFDVTObj->FDVTMainJoinHWFLD(fldJoinPhaseData->nFld,
                                fldJoinPhaseData->mFLDResultbuf);
  return 0;
}


int32_t FDIPCServer::cmdHandler(
  uint32_t cmd,
  void* addr,
  uint32_t size
) {
  if (!mbInited) {
    MY_LOGE("FD IPC Server has not inited yet");
    return -1;
  }
  if (addr == nullptr) {
    MY_LOGE("FD IPC server received null address");
    return -1;
  }

  switch (cmd) {
    case NSCam::FD::IPC::FD_IPC_CMD_INIT:
      return FDVTInit(addr, size);

    case NSCam::FD::IPC::FD_IPC_CMD_PRE_HW:
      return preHW(addr, size);

    case NSCam::FD::IPC::FD_IPC_CMD_PRE_ATTR:
      return preAttr(addr, size);

    case NSCam::FD::IPC::FD_IPC_CMD_POST:
      return FDVTMainPostPhase(addr, size);

    case NSCam::FD::IPC::FD_IPC_CMD_JOIN:
      return FDVTMainJoinPhase(addr, size);

    case NSCam::FD::IPC::FD_IPC_CMD_GET_RESULT:
      return FDVTGetICSResult(addr, size);

    case NSCam::FD::IPC::FD_IPC_CMD_RESET:
      return FDVTReset(addr, size);

    case NSCam::FD::IPC::FD_IPC_CMD_MAIN_ROI_HWFLD:
      return FDVTMainROIforHWFLD(addr, size);

    case NSCam::FD::IPC::FD_IPC_CMD_MAIN_JOIN_HWFLD:
      return FDVTMainJoinHWFLD(addr, size);

    default: {
      MY_LOGW("Unsupport command %u", cmd);
      return 0;
    }
  }
}


/*******************************************************************************
 *
 ********************************************************************************/
extern "C" IIPCServerAdapterBase* getInstance(const int32_t sensorOpenIndex,
                                              const int32_t sensorOpenDev,
                                              const uint64_t userId) {
  return FDIPCServer::getInstance(sensorOpenIndex);
}

extern "C" int32_t destroyInstance(const int32_t sensorOpenIndex,
                                              const int32_t sensorOpenDev,
                                              const uint64_t userId) {
  MY_LOGD("Destroy server instance");
  g_multiton.clear();
  return 0;
}
