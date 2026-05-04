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

#include "ipc/FWMVPIPCClient.h"

#include <string>

#define ILOG_MODULE_TAG FWMVPIPCClient
#define ILOG_TRACE 0
#include "mtkcam-core/feature/utils/log/ILogHeader.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_FWMVP);
#include "mtkcam-core/feature/utils/p2/P2Trace.h"
#include "ipc/FWMVPIPCType.h"

using NSCam::ipc::wrapper::ShmMemAlloc;
using NSCam::ipc::wrapper::ShmMemCreateInstance;
using NSCam::ipc::wrapper::ShmMemInfo;

namespace NSCam {
namespace FWMVP {
namespace IPC {

static ShmMemAlloc fwmvpShmMap[] = {
    {"/mtkFWMVPCreate", IPC_SHM_FWMVP_CREATE, sizeof(ShmMemCreateInstance)},
    {"/mtkFWMVPProcess", IPC_SHM_FWMVP_PROCESS, sizeof(FWMVP_Process)},
};

std::shared_ptr<FWMVPIPCClient> FWMVPIPCClient::createInstance() {
  return std::make_shared<FWMVPIPCClient>();
}

FWMVPIPCClient::~FWMVPIPCClient() {
  uninit();
}

void FWMVPIPCClient::init(const IFWMVPAdapter::InitParam& param) {
  if (bInited) {
    MY_LOGW("already inited");
    return;
  }

  mBatchNum = (param.batchNum)? param.batchNum : DEFAULT_BATCHNUM;
  mIPCClient =
      IPCClientFactory::getInstance(IPC_PLATFORM_TYPE::IPC_PLATFORM_TYPE_MTK);
  MY_LOGF_IF(mIPCClient == NULL, "failed to get IIPCClient instance");

  mShmMgr = IPCClientShmMgr::getInstance();
  MY_LOGF_IF(mShmMgr == NULL, "failed to get ShmMgr instance");

  // allocate shared memory of defined structure for further IPC operation
  mShmMgr->allocateAllShmMems(mIPCUser, mSensorIdx, fwmvpShmMap,
                              sizeof(fwmvpShmMap) / sizeof(ShmMemAlloc));

  int err = allocateDynamicShm("/mtkFWMVPProcessData",
                                IPC_SHM_FWMVP_PROCESS_DATA,
                                sizeof(FWMVPData)*mBatchNum);

  if (err != 0) {
    MY_LOGE("allocate FWMVPData array shared memory failed");
  }

  ShmMemInfo shmInfo;
  ShmMemCreateInstance* shmCreate = NULL;
  if (0 != mShmMgr->getShmInfo(
            shmInfo, mIPCUser, mSensorIdx, IPC_SHM_FWMVP_CREATE)) {
    MY_LOGE("getShmInfo failed");
  }

  shmCreate = reinterpret_cast<ShmMemCreateInstance*>(shmInfo.mAddr);

  if (!shmCreate) {
    MY_LOGE("allocate shared memory for server instance failed");
    return;
  }

  shmCreate->sensorIdx = mSensorIdx;
  shmCreate->sensorDev = mSensorDev;
  shmCreate->userId = mUserId;
  if (0 > mIPCClient->createServerInstance(
            mSensorIdx, mIPCUser, shmInfo.mHandle, IPC_GROUP_FWMVP_GROUP_0)) {
    MY_LOGE("create server instance failed");
  }
  bInited = true;
  MY_LOGI("init done");
}

void FWMVPIPCClient::uninit() {
  if (bInited) {
    if (mShmMgr) {
      mShmMgr->releaseShmMem(mIPCUser, mSensorIdx, fwmvpShmMap,
                             sizeof(fwmvpShmMap) / sizeof(ShmMemAlloc));
      mShmMgr->releaseShmMem(mIPCUser, mSensorIdx,
                             IPC_SHM_FWMVP_PROCESS_IO_BUFFER, false);
      mShmMgr->releaseShmMem(mIPCUser, mSensorIdx,
                             IPC_SHM_FWMVP_PROCESS_DATA, true);
    }
    bInited = false;
  } else {
    MY_LOGE("never inited");
  }
}

bool FWMVPIPCClient::process(const IFWMVPAdapter::ProcessParam& param) {
  MY_LOGD("+");
  ShmMemInfo shmInfo_Process;
  if (0 != mShmMgr->getShmInfo(
              shmInfo_Process, mIPCUser, mSensorIdx, IPC_SHM_FWMVP_PROCESS)) {
      MY_LOGE("getShmInfo failed");
  }
  FWMVP_Process* shmProcess =
    reinterpret_cast<FWMVP_Process*>(shmInfo_Process.mAddr);

  ShmMemInfo shmInfo_ProcessData;
  if (0 != mShmMgr->getShmInfo(
              shmInfo_Process, mIPCUser, mSensorIdx,
              IPC_SHM_FWMVP_PROCESS_DATA)) {
    MY_LOGE("getShmInfo failed");
  }
  FWMVPData* shmProcessData =
    reinterpret_cast<FWMVPData*>(shmInfo_ProcessData.mAddr);

  if (!shmProcess || !shmProcessData) {
    MY_LOGE("cannot get shared memory for FWMVP process!!!");
    return false;
  }

  setProcessIO(param, shmProcessData[0]);

  shmProcess->count = 1;
  shmProcess->mHandle = shmInfo_ProcessData.mHandle;

  int32_t ret = 0;
  ret = mIPCClient->requestSync(mSensorIdx, mIPCUser,
                                FWMVP_IPC_CMD_PROCESS,
                                shmInfo_Process.mHandle,
                                IPC_GROUP_FWMVP_GROUP_0);
  MY_LOGD("-");
  return (ret == 0);
}

bool FWMVPIPCClient::process(const IFWMVPAdapter::ProcessParams& params) {
  if (params.size() > mBatchNum) {
    MY_LOGE("batch size exceeds max capacity");
    return false;
  }
  MY_LOGD("+");
  ShmMemInfo shmInfo_Process;
  if (0 != mShmMgr->getShmInfo(
              shmInfo_Process, mIPCUser, mSensorIdx, IPC_SHM_FWMVP_PROCESS)) {
    MY_LOGE("getShmInfo failed");
  }
  FWMVP_Process* shmProcess =
    reinterpret_cast<FWMVP_Process*>(shmInfo_Process.mAddr);

  ShmMemInfo shmInfo_ProcessData;
  if (0 != mShmMgr->getShmInfo(
              shmInfo_ProcessData, mIPCUser, mSensorIdx,
              IPC_SHM_FWMVP_PROCESS_DATA)) {
    MY_LOGE("getShmInfo failed");
  }

  FWMVPData* shmProcessData =
    reinterpret_cast<FWMVPData*>(shmInfo_ProcessData.mAddr);

  if (!shmProcess || !shmProcessData) {
    MY_LOGE("cannot get shared memory for FWMVP process!!!");
    return false;
  }

  for (int i = 0; i < params.size(); ++i) {
    setProcessIO(params[i], shmProcessData[i]);
  }

  shmProcess->count = params.size();
  shmProcess->mHandle = shmInfo_ProcessData.mHandle;

  int32_t ret = 0;
  ret = mIPCClient->requestSync(mSensorIdx, mIPCUser,
                                FWMVP_IPC_CMD_PROCESS,
                                shmInfo_Process.mHandle,
                                IPC_GROUP_FWMVP_GROUP_0);
  MY_LOGD("-");
  return (ret == 0);
}

bool FWMVPIPCClient::registerBuffer(const mcam::IImageBuffer* buffer,
                                    const size_t totalSize) {
  int32_t ret = 0;

  ShmMemInfo shmInfo;
  ret = registerIO(buffer, shmInfo);
  return (ret == 0);
}

bool FWMVPIPCClient::unregisterBuffer(const mcam::IImageBuffer* buffer) {
  int32_t ret = 0;
  ret = mShmMgr->releaseShmMem(mIPCUser, mSensorIdx,
                               IPC_SHM_FWMVP_PROCESS_IO_BUFFER,
                               buffer->getPlaneFD(0));
  return (ret == 0);
}


int32_t FWMVPIPCClient::allocateDynamicShm(const char* name,
                                           IPC_SHM_TYPE shmType,
                                           uint32_t size) {
  int32_t ret = 0;
  ShmMemAlloc shmMemAlloc;
  ShmMemInfo shmInfo;

  MY_LOGD(
      "Allocating dynamic shm, m_i4SensorIdx:%d, name:%s, type:%d, size:%d",
      mSensorIdx, name, shmType, size);

  // Release the existing shared memory
  ret = mShmMgr->getShmInfo(shmInfo, mIPCUser, mSensorIdx, shmType);
  if (ret == 0) {
    ret = mShmMgr->releaseShmMem(mIPCUser, mSensorIdx, shmType);
    if (ret != 0) {
      MY_LOGE(
          "[sensorIdx:%d], unable to release the existing shared memory, "
          "type:%d",
          mSensorIdx, shmType);
      return -1;
    }
  }

  shmMemAlloc.name = std::string(name ? name : "");
  shmMemAlloc.shmMemType = shmType;
  shmMemAlloc.size = size;

  return mShmMgr->allocateShmMem(mIPCUser, mSensorIdx, shmMemAlloc);
}

void FWMVPIPCClient::setMmapSize(
  const IFWMVPAdapter::ProcessParam& param, FWMVPData& fwmvpData
) {
  mcam::IImageBuffer *in = param.mIn;
  mcam::IImageBuffer* ds0 = NSCam::FWMVP::getBuffer(param.mOut, 0);
  mcam::IImageBuffer* ds1 = NSCam::FWMVP::getBuffer(param.mOut, 1);
  mcam::IImageBuffer* ds2 = NSCam::FWMVP::getBuffer(param.mOut, 2);
  fwmvpData.mmapSize.L0_width = param.mDomainSize.w;
  fwmvpData.mmapSize.L0_height = param.mDomainSize.h;
  fwmvpData.mmapSize.in_stride = NSCam::FWMVP::getBufStrideInPixel(in, 0);
  fwmvpData.mmapSize.out_stride0 = NSCam::FWMVP::getBufStrideInPixel(ds0, 0);
  fwmvpData.mmapSize.out_stride0 = NSCam::FWMVP::getBufStrideInPixel(ds1, 0);
  fwmvpData.mmapSize.out_stride0 = NSCam::FWMVP::getBufStrideInPixel(ds2, 0);
}

void FWMVPIPCClient::setProcessIO(
  const IFWMVPAdapter::ProcessParam& param, FWMVPData& fwmvpData
) {
  ShmMemInfo shmInfo_ProcessIOBuffer;
  // set size
  setMmapSize(param, fwmvpData);
  // set input buffer
  registerIO(param.mIn, shmInfo_ProcessIOBuffer);
  fwmvpData.mIn.mHandle = shmInfo_ProcessIOBuffer.mHandle;
  fwmvpData.mIn.mOffset[0] = param.mIn->getPlaneOffsetInBytes(0);
  fwmvpData.mIn.mOffset[1] = param.mIn->getPlaneOffsetInBytes(1);
  // set output buffer
  for (int i = 0; i < param.mOut.size() && i < MAX_FWMVP_OUT; ++i) {
    registerIO(param.mOut[i], shmInfo_ProcessIOBuffer);
    fwmvpData.mOut[i].mHandle = shmInfo_ProcessIOBuffer.mHandle;
    fwmvpData.mOut[i].mOffset[0] = param.mOut[i]->getPlaneOffsetInBytes(0);
    fwmvpData.mOut[i].mOffset[1] = param.mOut[i]->getPlaneOffsetInBytes(1);
  }
}

int32_t FWMVPIPCClient::registerIO(
  const mcam::IImageBuffer* buf, ShmMemInfo& outShmInfo, size_t totalSize
) {
  int32_t ret = 0;
  int size = totalSize;
  if (size == 0) {
    for (int i = 0; i < buf->getPlaneCount(); i++) {
      size += buf->getBufSizeInBytes(i);
    }
  }

  ret = registerDynamicBuffer("/mtkFWMVPProcessIOBuffer",
                              IPC_SHM_FWMVP_PROCESS_IO_BUFFER,
                              buf->getPlaneFD(0),
                              reinterpret_cast<void*>(buf->getBufVA(0)),
                              size,
                              outShmInfo);

  MY_LOGD_IF(LOG_LEVEL,
             "register buffer, w: %d, h: %d, p: %zu, f: 0x%x, fd: %d/%d, "
             "va: 0x%" PRIxPTR "/0x%" PRIxPTR ", size: %zu/%zu,"
             " offset: %zu/%zu, handle: %d, ret: %d",
             buf->getImgSize().w, buf->getImgSize().h,
             buf->getPlaneCount(), buf->getImgFormat(),
             buf->getPlaneFD(0), buf->getPlaneFD(1),
             buf->getBufVA(0), buf->getBufVA(1),
             buf->getBufSizeInBytes(0), buf->getBufSizeInBytes(1),
             buf->getPlaneOffsetInBytes(0), buf->getPlaneOffsetInBytes(1),
             outShmInfo.mHandle, ret);

  return ret;
}

int32_t FWMVPIPCClient::registerDynamicBuffer(
  const char* name,
  IPC_SHM_TYPE shmType,
  int32_t fd,
  void* targetAddr,
  uint32_t targetSize,
  ShmMemInfo& outShmInfo
) {
  int32_t ret = 0;
  bool bNoShm = false;

  if (fd == -1 || targetSize == 0) {
    return 0;
  }

  ret = mShmMgr->getShmInfo(outShmInfo, mIPCUser, mSensorIdx, shmType, fd);
  if (ret != 0) {
    bNoShm = true;
    MY_LOGD("sensorIdx:%d, shmType:%d, fd:%d, targetAddr:0x%p, "
            "targetSize:%d, name:%s needs to register shm",
            mSensorIdx, shmType, fd, targetAddr, targetSize, name);
  } else {
    MY_LOGD("fd %d already registered ", fd);
  }

  if ((bNoShm == true) && targetSize > 0 && fd != -1) {
    MY_LOGD("Re-registering shared memory, sensorIdx:%d, bNoShm:%d, "
            "type:%d, fd:%d->%d, size:%d->%d, addr:0x%p->0x%p, name:%s",
            mSensorIdx, bNoShm, shmType, outShmInfo.mFd, fd,
            outShmInfo.mSize, targetSize, outShmInfo.mAddr, targetAddr,
            name);

    ret = mShmMgr->releaseShmMem(mIPCUser, mSensorIdx, shmType,
                                   false /* no need to free memory */, fd);
    CheckError((ret != 0), -1,
               "unable to release previous dynamic shm, sensor:%d, type:%d",
               mSensorIdx, shmType);

    ret = mShmMgr->registerShmMem(mIPCUser, mSensorIdx, shmType, name, fd,
                                    targetSize, targetAddr, outShmInfo);
    CheckError((ret != 0), -1,
               "Can't get shared memory from shm manager, ret:%d", ret);
  }

  return 0;
}

}  // namespace IPC
}  // namespace FWMVP
}  // namespace NSCam
