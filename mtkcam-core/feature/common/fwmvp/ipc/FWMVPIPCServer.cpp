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

#include "ipc/FWMVPIPCServer.h"

#include <tuple>
#include <vector>

#define ILOG_MODULE_TAG FWMVPIPCServer
#define ILOG_TRACE 0
#include "mtkcam-core/feature/utils/log/ILogHeader.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_FWMVP);
#include "mtkcam-core/feature/utils/p2/P2Trace.h"

#include "FWMVP_Common.h"

using NSCam::ipc::wrapper::IPC_USER;
using NSCam::ipc::wrapper::ShmMemInfo;

namespace NSCam {
namespace FWMVP {
namespace IPC {

FWMVPIPCServer* FWMVPIPCServer::getInstance() {
  static std::shared_ptr<FWMVPIPCServer> sInstance =
    std::make_shared<FWMVPIPCServer>();

  return sInstance.get();
}

FWMVPIPCServer::~FWMVPIPCServer() {
  uninit();
}

int32_t FWMVPIPCServer::init(IIPCCmdDispatcher* pDispatcher) {
  std::lock_guard<std::mutex> lock(mMutex);

  int32_t err = 0;
  if (!bInited) {
    if (mFWMVPLib == NULL) {
      mFWMVPLib = MTKHwme::createInstance(HWME_TYPE_MEMVP);
    }

    mShmMgr = IPCServerShmMgr::getInstance();

    err = pDispatcher->registerHandler(
            IPC_USER::IPC_USER_FWMVP, 0,
            std::bind(&FWMVPIPCServer::cmdHandler, this, std::placeholders::_1,
                      std::placeholders::_2, std::placeholders::_3));
    if (err != 0) {
      MY_LOGE("fwmvp: register cmdHandler failed");
    }
    bInited = true;
  }
  return err;
}

int32_t FWMVPIPCServer::uninit() {
  std::lock_guard<std::mutex> lock(mMutex);
  if (mFWMVPLib) {
    mFWMVPLib->destroyInstance();
    mFWMVPLib = NULL;
  }
  MY_LOGE("uninit -");
  return 0;
}

int32_t FWMVPIPCServer::process(void* addr, uint32_t size) {
  int32_t err = 0;

  FWMVP_Process* shmData = reinterpret_cast<FWMVP_Process*>(addr);

  ShmMemInfo shmInfo_data;
  mShmMgr->getShmInfo(shmData->mHandle, shmInfo_data);
  FWMVPData* vData = reinterpret_cast<FWMVPData*>(shmInfo_data.mAddr);

  for (int i = 0; i < shmData->count; ++i) {
    process(vData[i]);
  }
  return err;
}

bool FWMVPIPCServer::process(FWMVPData& data) {
  MY_LOGD("+");
  bool ret = true;

  ret = checkParam(data) &&
        setSize(data) &&
        setInput(data) &&
        run(data);
  MY_LOGD("-");
  return ret;
}

bool FWMVPIPCServer::checkParam(FWMVPData& data) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  bool ret = true;
  if (!mFWMVPLib) {
    MY_LOGE("fwmvp: missing library instance");
    ret = false;
  }
  if (data.mIn.mHandle == -1) {
    MY_LOGE("fwmvp: missing in map");
    ret = false;
  }

  ret = false;
  for (int i = 0; i < MAX_FWMVP_OUT; ++i) {
    if (data.mOut[i].mHandle != -1) {
      ret = true;
      break;
    }
  }

  if (ret == false) {
    MY_LOGE("fwmvp: missing out map");
  }

  TRACE_FUNC_EXIT();
  return ret;
}

bool FWMVPIPCServer::setSize(FWMVPData& data) {
  return FWMVP::setSize(mFWMVPLib, data.mmapSize);;
}

bool FWMVPIPCServer::setInput(FWMVPData& data) {
  bool ret = true;

  ShmMemInfo shmInBuf;
  mShmMgr->getShmInfo(data.mIn.mHandle, shmInBuf);

  if (shmInBuf.mAddr == nullptr) {
    MY_LOGE("fwmvp: get input shm fail, handle %d: ", data.mIn.mHandle);
  }
  auto mv_x = getVA(shmInBuf.mAddr, data.mIn.mOffset[0]);
  auto mv_y = getVA(shmInBuf.mAddr, data.mIn.mOffset[1]);

  MmapAddr inAddr = {
    .addr_x = mv_x,
    .addr_y = mv_y
  };

  MY_LOGD_IF(LOG_LEVEL, "addr: 0x%x/0x%x, base: 0x%x, offset: %d/%d",
                        mv_x, mv_y, shmInBuf.mAddr,
                        data.mIn.mOffset[0], data.mIn.mOffset[1]);
  ret = FWMVP::setInput(mFWMVPLib, inAddr);
  return ret;
}

bool FWMVPIPCServer::run(FWMVPData& data) {
  bool ret = true;

  ShmMemInfo shmOutBuf[3];
  for (int i = 0; i < MAX_FWMVP_OUT; ++i) {
    if (data.mOut[i].mHandle == -1)
      continue;

    mShmMgr->getShmInfo(data.mOut[i].mHandle, shmOutBuf[i]);
  }

  MEMVP_PROC_OUT_STRUCT outInfo;
  auto dsmap_x0 = getVA(shmOutBuf[0].mAddr, data.mOut[0].mOffset[0]);
  auto dsmap_y0 = getVA(shmOutBuf[0].mAddr, data.mOut[0].mOffset[1]);

  auto dsmap_x1 = getVA(shmOutBuf[1].mAddr, data.mOut[1].mOffset[0]);
  auto dsmap_y1 = getVA(shmOutBuf[1].mAddr, data.mOut[1].mOffset[1]);

  auto dsmap_x2 = getVA(shmOutBuf[2].mAddr, data.mOut[2].mOffset[0]);
  auto dsmap_y2 = getVA(shmOutBuf[2].mAddr, data.mOut[2].mOffset[1]);

  std::vector<MmapAddr> outAddr = {
    { .addr_x = dsmap_x0, .addr_y = dsmap_y0},
    { .addr_x = dsmap_x1, .addr_y = dsmap_y1},
    { .addr_x = dsmap_x2, .addr_y = dsmap_y2},
  };

  MY_LOGD_IF(LOG_LEVEL, "addr0: 0x%x/0x%x, base: 0x%x, offset: %d/%d",
                        dsmap_x0, dsmap_y0, shmOutBuf[0].mAddr,
                        data.mOut[0].mOffset[0], data.mOut[0].mOffset[1]);
  MY_LOGD_IF(LOG_LEVEL, "addr1: 0x%x/0x%x, base: 0x%x, offset: %d/%d",
                        dsmap_x1, dsmap_y1, shmOutBuf[1].mAddr,
                        data.mOut[1].mOffset[0], data.mOut[1].mOffset[1]);
  MY_LOGD_IF(LOG_LEVEL, "addr2: 0x%x/0x%x, base: 0x%x, offset: %d/%d",
                        dsmap_x2, dsmap_y2, shmOutBuf[2].mAddr,
                        data.mOut[2].mOffset[0], data.mOut[2].mOffset[1]);

  ret = FWMVP::run(mFWMVPLib, outAddr);

  return ret;
}

inline MINT32* FWMVPIPCServer::getVA(void* base, int offset) {
  auto target = (base)? reinterpret_cast<uint8_t*>(base) + offset : NULL;
  return reinterpret_cast<MINT32*>(target);
}

int32_t FWMVPIPCServer::cmdHandler(uint32_t cmd, void* addr, uint32_t size) {
  int32_t err = 0;
  FWMVP_IPC_CMD fwmvp_cmd = static_cast<FWMVP_IPC_CMD>(cmd);
  switch (fwmvp_cmd) {
    case FWMVP_IPC_CMD_PROCESS:
      err = process(addr, size);
      break;

    default:
      break;
  }
  return 0;
}

extern "C" IIPCServerAdapterBase* getInstance(const int32_t sensorOpenIndex,
                                              const int32_t sensorOpenDev,
                                              const uint64_t userId) {
  return FWMVPIPCServer::getInstance();
}

extern "C" int32_t destroyInstance(const int32_t sensorOpenIndex,
                                   const int32_t sensorOpenDev,
                                   const uint64_t userId) {
  return 0;
}

}  // namespace IPC
}  // namespace FWMVP
}  // namespace NSCam
