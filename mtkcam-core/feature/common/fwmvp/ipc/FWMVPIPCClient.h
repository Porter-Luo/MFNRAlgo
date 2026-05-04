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

#ifndef FEATURE_COMMON_FWMVP_IPC_FWMVPIPCCLIENT_H_
#define FEATURE_COMMON_FWMVP_IPC_FWMVPIPCCLIENT_H_


#include <mtkcam-core/feature/fwmvp/IFWMVPAdapter.h>
#include <memory>

#include "FWMVPIPCType.h"
#include "FWMVP_Common.h"
#include "IIPCClient.h"
#include "IPCClientFactory.h"
#include "IPCClientShmMgr.h"
#include "IPCCommon.h"

using NSCam::ipc::wrapper::IIPCClient;
using NSCam::ipc::wrapper::IPC_USER;
using NSCam::ipc::wrapper::IPCClientFactory;
using NSCam::ipc::wrapper::IPCClientShmMgr;
using NSCam::ipc::wrapper::IPC_SHM_TYPE;
using NSCam::ipc::wrapper::ShmMemInfo;

namespace NSCam {
namespace FWMVP {
namespace IPC {

class FWMVPIPCClient {
 public:
  static std::shared_ptr<FWMVPIPCClient> createInstance();

  FWMVPIPCClient()
      : mIPCUser(IPC_USER::IPC_USER_FWMVP),
        mSensorIdx(0),
        mSensorDev(0),
        mUserId(0) {}

  ~FWMVPIPCClient();

  void init(const IFWMVPAdapter::InitParam& param);

  bool process(const IFWMVPAdapter::ProcessParam& param);

  bool process(const IFWMVPAdapter::ProcessParams& params);

  void uninit();

  bool registerBuffer(const mcam::IImageBuffer* buffer, const size_t totalSize = 0);

  bool unregisterBuffer(const mcam::IImageBuffer* buffer);

 private:
  int32_t allocateDynamicShm(
    const char* name, IPC_SHM_TYPE shmType, uint32_t size);

  void setMmapSize(
    const IFWMVPAdapter::ProcessParam& param, FWMVPData& fwmvpData);

  void setProcessIO(
    const IFWMVPAdapter::ProcessParam& param,
    FWMVPData& fwmvpData);

  int32_t registerIO(
    const mcam::IImageBuffer* buf, ShmMemInfo& outShmInfo, size_t totalSize = 0
);

  int32_t registerDynamicBuffer(
    const char* name,
    IPC_SHM_TYPE shmType,
    int32_t fd,
    void* targetAddr,
    uint32_t targetSize,
    ShmMemInfo& outShmInfo);

 private:
  IIPCClient* mIPCClient = NULL;
  IPCClientShmMgr* mShmMgr = NULL;
  IPC_USER mIPCUser = IPC_USER::IPC_USER_FWMVP;
  int32_t mSensorIdx = 0;
  int32_t mSensorDev = 0;
  uint64_t mUserId = 0;
  int mBatchNum = 0;
  bool bInited = false;
};

}  // namespace IPC
}  // namespace FWMVP
}  // namespace NSCam

#endif  // FEATURE_COMMON_FWMVP_IPC_FWMVPIPCCLIENT_H_
