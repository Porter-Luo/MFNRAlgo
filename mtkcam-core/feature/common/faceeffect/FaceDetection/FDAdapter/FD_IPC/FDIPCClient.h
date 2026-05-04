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

#ifndef FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FD_IPC_FDIPCCLIENT_H_
#define FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FD_IPC_FDIPCCLIENT_H_

#include <IIPCClient.h>
#include <IPCClientFactory.h>
#include <IPCClientShmMgr.h>
#include <IPCCommon.h>
#include <faces.h>
#include <memory>
#include "../FDAdapterBase.h"

// using NSCam::FWMVP::IPC::FWMVPIPCClient;
using NSCam::ipc::wrapper::IIPCClient;
using NSCam::ipc::wrapper::IPC_USER;
using NSCam::ipc::wrapper::IPCClientFactory;
using NSCam::ipc::wrapper::IPCClientShmMgr;

class FDIPCClient: public FDAdapterBase {
 public:
  FDIPCClient();
  virtual ~FDIPCClient();

  void init();

  // FDAdapterBase interface

  void FDVTInit(MTKFDFTInitInfo* FDFTInitInfo) override;

  fd_cal_struct* preHW(FdOptions* FDOps) override;

  void preAttr(PreAttr_param* param,
               unsigned char todoList[][MAX_CROP_NUM],
               unsigned char bufStatus[][MAX_CROP_NUM]) override;

  void FDVTMainPostPhase() override;

  void FDVTMainJoinPhase(unsigned char* bufStatus,
    int16_t gender_FM[][MAX_AIE2_ATT_LEN],
    int idx_attr) override;

  void FDVTGetICSResult(MUINT8* fd_result,
                        MUINT8* pbuf,
                        MUINT32 FDhw_W,
                        MUINT32 FDhw_H,
                        int lcm,
                        int sensor,
                        int camera_type,
                        int draw_type) override;

  void FDVTReset() override;

  // new function for ISP 7.1 HWFLD
  void FDVTMainROIforHWFLD(uint16_t ROIRIP[][6],
                           int* nFLD) override;
  void FDVTMainJoinHWFLD(int16_t fldResult[][26],
                         int16_t nFLD) override;

 private:
  IIPCClient* mpIPCClient;      // singleton
  IPCClientShmMgr* mpShmMgr;    // singleton
  IPC_USER mIPCUser;
  std::shared_ptr<fd_cal_struct> mpFdCal;
  std::shared_ptr<MtkCameraFaceMetadata> mpResultUI;
  std::shared_ptr<MtkCameraFaceMetadata> mpResult3A;
  int32_t mSensorIdx;
  int32_t mSensorDev;
  uint32_t mFDW;
  uint32_t mFDH;
  uint64_t mUserId;
  int mIPCMode = 0;
  bool mResultStatus = false;
  bool mbServerExist = false;
};

#endif  // FEATURE_COMMON_FACEEFFECT_FACEDETECTION_FDADAPTER_FD_IPC_FDIPCCLIENT_H_
