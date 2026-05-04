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
#ifndef AAA_IPC_HALISP_INC_HALISPIPCCLIENT_H_
#define AAA_IPC_HALISP_INC_HALISPIPCCLIENT_H_

#include <HalIspIPCCommon.h>
#include <HalIspParam.h>
#include <IHalIsp.h>
#include <IIPCClient.h>
#include <IPCClientFactory.h>
#include <IPCClientShmMgr.h>
#include <IPCCommon.h>
#include <Runner.h>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace mtk {
namespace ipc {

// Note: isphal v2 is defined in mtk::isphal::v1 namespace
using IHalIsp = mtk::isphal::v1::IHalIsp;

using IPCClientShmMgr = NSCam::ipc::wrapper::IPCClientShmMgr;
using IPCClientFactory = NSCam::ipc::wrapper::IPCClientFactory;
using IIPCClient = NSCam::ipc::wrapper::IIPCClient;

// For debugging purpose
#define IPC_HALISP_DIRECT_CALL_PROPERTY "vendor.debug.ipc.halisp.direct"
enum HALISP_IPC_FUNC_MASK {
  /* if bit is 1, don't create HalIsp instance on server side. */
  HALISP_IPC_FUNC_MASK_CREATE = (1 << 0),  // 1 << 0  => 1
  /* if bit is 1, call queryVersion on client side. */
  HALISP_IPC_FUNC_MASK_QVERSION = (1 << 1),  // 1 << 1  => 2
  /* if bit is 1, call queryMajorVersion on client side. */
  HALISP_IPC_FUNC_MASK_QMAJORVERSION = (1 << 2),  // 1 << 2  => 4
  /* if bit is 1, call queryMinorVersion on client side. */
  HALISP_IPC_FUNC_MASK_QMINORVERSION = (1 << 3),  // 1 << 3  => 8
  /* if bit is 1, call queryPatchVersion on client side. */
  HALISP_IPC_FUNC_MASK_QPATCHVERSION = (1 << 4),  // 1 << 4  => 16
  /* if bit is 1, call queryVersionString on client side. */
  HALISP_IPC_FUNC_MASK_QVERSIONSTRING = (1 << 5),  // 1 << 5  => 32
  /* if bit is 1, call getCamSysMetaTuning on client side. */
  HALISP_IPC_FUNC_MASK_GET_CAMSYS_META_TUNING = (1 << 6),  // 1 << 6  => 64
  /* if bit is 1, call getImgSysMetaTuning on client side. */
  HALISP_IPC_FUNC_MASK_GET_IMGSYS_META_TUNING = (1 << 7),  // 1 << 7  => 128
  /* if bit is 1, call sendIspCtrl on client side. */
  HALISP_IPC_FUNC_MASK_SEND_ISP_CTRL = (1 << 8),  // 1 << 8  => 256
  /* if bit is 1, call queryISPBufferInfo on client side. */
  HALISP_IPC_FUNC_MASK_QUERY_ISP_BUF_INFO = (1 << 9),  // 1 << 9  => 512
};

struct ShmStatus {
  bool shmInfoExists;
  ShmMemInfo shmInfo;

  ShmStatus() : shmInfoExists(true) {}
};

class HalIspIPCClientBase : public IHalIsp {
 public:
  static std::shared_ptr<IHalIsp> createInstance(size_t sensor_dev,
                                                 size_t sensor_idx,
                                                 uint64_t user_id = 0);

  HalIspIPCClientBase(const int32_t sensorIdx,
                      const int32_t sensorDev,
                      const uint64_t userId);
  virtual ~HalIspIPCClientBase();

  virtual mtk::isphal::Version queryVersion() const;

  virtual int queryMajorVersion() const;

  virtual int queryMinorVersion() const;

  virtual int queryPatchVersion() const;

  virtual std::string queryVersionString() const;

  virtual bool get3AResult(size_t sensor_idx,
                           uint64_t magic_num,
                           int32_t subsample_count,
                           mtk::isphal::v1_0::IspReadOnlyControl* cam_info_3a,
                           mtk::isphal::v1_0::IspBlockControl* cam_info,
                           int32_t i4DbCheckLogEn) {
    return 0;
  }

  virtual int getCamSysMetaTuning(HalIspTuningParamP1* tuning_param,
                                  HalIspReturnParamP1* p_return) {
    // Leave the implementation to the derived class.
    return 0;
  }

  virtual int dump4CamSysModule(HalIspTuningParamP1* tuning_param,
                                HalIspReturnParamP1* p_return) {
    return 0;
  }

  virtual int reportStatus4CamSys(
      HalIspTuningParamP1* tuning_param,
      HalIspReturnParamP1* p_return) {
    return 0;
  }

  virtual int getImgSysMetaTuning(HalIspTuningParamDip* tuning_param,
                                  HalIspReturnParamDip* p_retrun) {
    // Leave the implementation to the derived class.
    return 0;
  }

  virtual int sendIspCtrl(mtk::isphal::v1_0::kISPCtrl_HalIsp_T eISPCtrl,
                          intptr_t iArg1,
                          uint32_t sizeArg1,
                          intptr_t iArg2,
                          uint32_t sizeArg2) {
    // Leave the implementation to the derived class.
    return 0;
  }

  virtual bool queryISPBufferInfo(mtk_isp_buf_info* bufferInfo) {
    // Leave the implementation to the derived class.
    return true;
  }

  virtual bool setFDInfo2Ctrl(mtk::isphal::v1_0::IspPerframeControl& rP1CamInfo,
       void* prFaces) {
    // Leave the implementation to the derived class.
    return true;
  }

 protected:
  virtual int init();
  virtual int config();
  int32_t getDynamicShm(int32_t sensorIdx,
                        const char* name,
                        IPC_SHM_TYPE shmType,
                        int32_t fd,
                        void* targetAddr,
                        uint32_t targetSize,
                        ShmMemInfo& outShmInfo);
  int32_t getDynamicShm(int32_t sensorIdx,
                        std::string name,
                        IPC_SHM_TYPE shmType,
                        int32_t fd,
                        void* targetAddr,
                        uint32_t targetSize,
                        std::vector<ShmMemInfo>& outVecShmAlloc,
                        bool& outShmInfoExist,
                        bool& outShmChanged,
                        ShmMemInfo& outShmInfo);
  int32_t mapExtBufShmType(mtk::isphal::kISPExtBuf bufType,
                           IPC_SHM_TYPE& shmType);
  void printCamSysMetaTuningInput(HalIspTuningParamP1* tuning_param);
  void printImgSysMetaTuningInput(HalIspTuningParamDip* tuning_param,
                                  HalIspReturnParamDip* p_return);

  bool m_bInited;
  IPC_USER m_IPCUser;
  std::mutex m_Lock;
  std::mutex m_CamsysLock;
  std::mutex m_ImgsysLock;
  int32_t m_SensorIdx;
  int32_t m_SensorDev;
  uint64_t m_UserId;
  IPCClientShmMgr* m_pShmMgr;
  IIPCClient* m_pIPCClient;
  IPCClientShmMgr::Identifier m_Id;

  int32_t m_DbgLog;
  int32_t m_DbgLogExeTime;
  int32_t m_DbgDirectCall;

  std::shared_ptr<IHalIsp> m_HalIsp;
};

class HalIspIPCClient_v2_0 : public mtk::ipc::HalIspIPCClientBase {
 public:
  HalIspIPCClient_v2_0(const int32_t sensorIdx,
                       const int32_t sensorDev,
                       uint64_t user_id);

  virtual ~HalIspIPCClient_v2_0();

  virtual bool get3AResult(size_t sensor_idx,
                           uint64_t magic_num,
                           int32_t subsample_count,
                           mtk::isphal::v1_0::IspReadOnlyControl* cam_info_3a,
                           mtk::isphal::v1_0::IspBlockControl* cam_info,
                           int32_t i4DbCheckLogEn);

  virtual int getCamSysMetaTuning(HalIspTuningParamP1* tuning_param,
                                  HalIspReturnParamP1* p_return);

  virtual int dump4CamSysModule(HalIspTuningParamP1* tuning_param,
                                HalIspReturnParamP1* p_return);

  virtual int reportStatus4CamSys(HalIspTuningParamP1* tuning_param,
                                HalIspReturnParamP1* p_return);

  virtual int getImgSysMetaTuning(HalIspTuningParamDip* tuning_param,
                                  HalIspReturnParamDip* p_retrun);

  virtual int sendIspCtrl(mtk::isphal::v1_0::kISPCtrl_HalIsp_T eISPCtrl,
                          intptr_t iArg1,
                          uint32_t sizeArg1,
                          intptr_t iArg2,
                          uint32_t sizeArg2);

  virtual bool queryISPBufferInfo(mtk_isp_buf_info* bufferInfo);

  virtual bool setFDInfo2Ctrl(mtk::isphal::v1_0::IspPerframeControl& rP1CamInfo,
      void* prFaces);
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_HALISP_INC_HALISPIPCCLIENT_H_
