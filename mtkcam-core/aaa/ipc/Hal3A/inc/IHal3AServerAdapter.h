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

#ifndef AAA_IPC_HAL3A_INC_IHAL3ASERVERADAPTER_H_
#define AAA_IPC_HAL3A_INC_IHAL3ASERVERADAPTER_H_

#include <Hal3AIPCCommon.h>
#include <IIPCServerAdapterBase.h>
#include <IPCCommon.h>
#include <map>
#include <vector>

namespace mtk {
namespace ipc {

class IHal3AServerAdapter : public IIPCServerAdapterBase {
 public:
  IHal3AServerAdapter() {}
  virtual ~IHal3AServerAdapter() {}

  virtual int32_t init(IIPCCmdDispatcher* pDispatcher) = 0;

  virtual int32_t ConfigV1(void* addr, uint32_t size) = 0;
  virtual int32_t StartV1(void* addr, uint32_t size) = 0;
  virtual int32_t StopV1(void* addr, uint32_t size) = 0;
  virtual int32_t SetParamV1(void* addr, uint32_t size) = 0;
  virtual int32_t DoCalculationV1(void* addr, uint32_t size) = 0;
  virtual int32_t GetResultV1(void* addr, uint32_t size) = 0;
  virtual int32_t Send3ACtrlV1(void* addr, uint32_t size) = 0;
  virtual int32_t Enable3ASetParam(void* addr, uint32_t size) = 0;

  virtual int32_t ConfigV2(void* addr, uint32_t size) = 0;
  virtual int32_t SetParamV2(void* addr, uint32_t size) = 0;
  virtual int32_t DoCalculationV2(void* addr, uint32_t size) = 0;
  virtual int32_t GetResultV2(void* addr, uint32_t size) = 0;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_HAL3A_INC_IHAL3ASERVERADAPTER_H_
