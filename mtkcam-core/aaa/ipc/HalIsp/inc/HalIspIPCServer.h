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
#ifndef AAA_IPC_HALISP_INC_HALISPIPCSERVER_H_
#define AAA_IPC_HALISP_INC_HALISPIPCSERVER_H_

#include <HalIspIPCCommon.h>
#include <HalIspParam.h>
#include <IHalIsp.h>
#include <IHalIspServerAdapter.h>
#include <IIPCCmdDispatcher.h>
#include <IPCCommon.h>
#include <IPCServerShmMgr.h>
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <memory>
#include <vector>

namespace mtk {
namespace ipc {

using IPCServerShmMgr = NSCam::ipc::wrapper::IPCServerShmMgr;

// Note: isphal v2 is defined in mtk::isphal::v1 namespace
using IHalIsp = mtk::isphal::v1::IHalIsp;
class HalIspIPCServer_v2_0;
using HalIspIPCServer = HalIspIPCServer_v2_0;

struct HalIspMapKey {
  uint32_t sensorIdx;
  uint64_t userId;

  HalIspMapKey(uint32_t s, uint64_t uid) : sensorIdx(s), userId(uid) {}

  bool operator==(const HalIspMapKey& k) const {
    return (sensorIdx == k.sensorIdx) && (userId == k.userId);
  }

  bool operator<(const HalIspMapKey& k) const {
    return (sensorIdx < k.sensorIdx) ||
           (sensorIdx == k.sensorIdx && userId < k.userId);
  }
};

class HalIspIPCServerBase : public IHalIspServerAdapter {
 public:
  static IHalIspServerAdapter* getInstance(const int32_t sensorOpenIndex,
                                           const int32_t sensorOpenDev,
                                           const uint64_t userId = 0);
  static int32_t destroyInstance(const int32_t sensorOpenIndex,
                                 const int32_t sensorOpenDev,
                                 const uint64_t userId = 0);

  HalIspIPCServerBase(const int32_t const sensorIdx,
                      const int32_t sensorDev,
                      const uint64_t userId);
  virtual ~HalIspIPCServerBase();
  virtual int32_t init(IIPCCmdDispatcher* pDispatcher);

  virtual int32_t queryVersion(void* addr, uint32_t size);
  virtual int32_t queryMajorVersion(void* addr, uint32_t size);
  virtual int32_t queryMinorVersion(void* addr, uint32_t size);
  virtual int32_t queryPatchVersion(void* addr, uint32_t size);
  virtual int32_t queryVersionString(void* addr, uint32_t size);

  virtual int32_t getCamSysMetaTuning(void* addr, uint32_t size) {
    // Leave the implementation to the derived class.
    return 0;
  }

  virtual int32_t getImgSysMetaTuning(void* addr, uint32_t size) {
    // Leave the implementation to the derived class.
    return 0;
  }

  virtual int32_t sendIspCtrl(void* addr, uint32_t size) {
    // Leave the implementation to the derived class.
    return 0;
  }

  virtual int32_t queryISPBufferInfo(void* addr, uint32_t size) {
    // Leave the implementation to the derived class.
    return true;
  }

 protected:
  bool m_bInited;
  int32_t m_i4SensorIdx;
  int32_t m_i4SensorDev;
  uint64_t m_UserId;
  IPCServerShmMgr* m_pShmMgr;

  std::shared_ptr<IHalIsp> m_pHalIsp;

  int32_t m_DbgLog;
  int32_t m_DbgLogExeTime;
};

// V1.0
class HalIspIPCServer_v1_0 : public mtk::ipc::HalIspIPCServerBase {
 public:
  HalIspIPCServer_v1_0(const int32_t const sensorIdx,
                       const int32_t sensorDev,
                       const uint64_t userId);

  virtual ~HalIspIPCServer_v1_0();

  virtual int32_t init(IIPCCmdDispatcher* pDispatcher);

  virtual int32_t cmdHandler(uint32_t cmd, void* addr, uint32_t size);

 protected:
  virtual int32_t getCamSysMetaTuning(void* addr, uint32_t size);

  virtual int32_t getImgSysMetaTuning(void* addr, uint32_t size);

  virtual int32_t sendIspCtrl(void* addr, uint32_t size);

  virtual int32_t queryISPBufferInfo(void* addr, uint32_t size);
};

// V2.0
class HalIspIPCServer_v2_0 : public mtk::ipc::HalIspIPCServerBase {
 public:
  HalIspIPCServer_v2_0(const int32_t const sensorIdx,
                       const int32_t sensorDev,
                       const uint64_t userId);

  virtual ~HalIspIPCServer_v2_0();

  virtual int32_t init(IIPCCmdDispatcher* pDispatcher);

  virtual int32_t cmdHandler(uint32_t cmd, void* addr, uint32_t size);

 protected:
  virtual int32_t getCamSysMetaTuning(void* addr, uint32_t size);

  virtual int32_t getImgSysMetaTuning(void* addr, uint32_t size);

  virtual int32_t sendIspCtrl(void* addr, uint32_t size);

  virtual int32_t queryISPBufferInfo(void* addr, uint32_t size);

  virtual void printCamSysMetaTuningInput(
      mtk::isphal::v1_0::TuningParamP1* tuning_param);

  virtual void printImgSysMetaTuningInput(
      mtk::isphal::v1_0::TuningParamDip* tuning_param,
      mtk::isphal::v1_0::ReturnParamDip* p_return);

  virtual int32_t getShm(int32_t handle, ShmMemInfo& shmInfo, const char* name);
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_HALISP_INC_HALISPIPCSERVER_H_
