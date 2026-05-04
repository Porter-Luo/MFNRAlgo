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

#ifndef FEATURE_COMMON_FWMVP_IPC_FWMVPIPCSERVER_H_
#define FEATURE_COMMON_FWMVP_IPC_FWMVPIPCSERVER_H_

#include <memory>

#include "mtkcam-core/feature/fwmvp/IFWMVPAdapter.h"

#include "ipc/FWMVPIPCType.h"
#include "IIPCServerAdapterBase.h"
#include "IPCServerShmMgr.h"
#include "IPCCommon.h"
#include "MTKHwme.h"

using NSCam::ipc::wrapper::IIPCCmdDispatcher;
using NSCam::ipc::wrapper::IIPCServerAdapterBase;
using NSCam::ipc::wrapper::IPCServerShmMgr;

namespace NSCam {
namespace FWMVP {
namespace IPC {

class FWMVPIPCServer : public IIPCServerAdapterBase {
 public:
  static FWMVPIPCServer* getInstance();

  virtual ~FWMVPIPCServer();

  virtual int32_t init(IIPCCmdDispatcher* pDispatcher);

  virtual int32_t cmdHandler(uint32_t cmd, void* addr, uint32_t size);

  int32_t uninit();

 private:
  int32_t process(void* addr, uint32_t size);

  bool process(FWMVPData& data);

  bool checkParam(FWMVPData& data);

  bool setSize(FWMVPData& data);

  bool setInput(FWMVPData& data);

  bool run(FWMVPData& data);

  inline MINT32* getVA(void* base, int offset);

 private:
  MTKHwme* mFWMVPLib = NULL;
  IPCServerShmMgr* mShmMgr = NULL;
  bool bInited = false;
  std::mutex mMutex;
};

}  // namespace IPC
}  // namespace FWMVP
}  // namespace NSCam

#endif  // FEATURE_COMMON_FWMVP_IPC_FWMVPIPCSERVER_H_
