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
#ifndef AAA_IPC_HAL3A_INC_HAL3AIPCSERVER_H_
#define AAA_IPC_HAL3A_INC_HAL3AIPCSERVER_H_

#include <Hal3AIPCCommon.h>
#include <IHal3AServerAdapter.h>
#include <IIPCCmdDispatcher.h>
#include <IPCCommon.h>
#include <IPCServerShmMgr.h>
#include <aaa_hal/IHal3A.h>
#include <vector>

namespace mtk {
namespace ipc {

using IPCServerShmMgr = NSCam::ipc::wrapper::IPCServerShmMgr;

class Hal3AIPCServer : public IHal3AServerAdapter {
 public:
  static IHal3AServerAdapter* getInstance(const int32_t sensorIdx,
                                          const int32_t sensorDev = 0,
                                          const uint64_t userId = 0);
  static int32_t destroyInstance(const int32_t sensorIdx,
                                 const int32_t sensorDev = 0,
                                 uint64_t userId = 0);

  explicit Hal3AIPCServer(const uint32_t sensorIdx);
  virtual ~Hal3AIPCServer();

  virtual int32_t init(IIPCCmdDispatcher* pDispatcher);
  virtual int32_t cmdHandler(uint32_t cmd, void* addr, uint32_t size);

  virtual int32_t GetStaticInfo(void* addr, uint32_t size);
  virtual int32_t Init(void* addr, uint32_t size);
  virtual int32_t ConfigV1(void* addr, uint32_t size);
  virtual int32_t StartV1(void* addr, uint32_t size);
  virtual int32_t StopV1(void* addr, uint32_t size);
  virtual int32_t Uninit(void* addr, uint32_t size);
  virtual int32_t SetParamV1(void* addr, uint32_t size);
  virtual int32_t DoCalculationV1(void* addr, uint32_t size);
  virtual int32_t GetResultV1(void* addr, uint32_t size);
  virtual int32_t Send3ACtrlV1(void* addr, uint32_t size);
  virtual int32_t Enable3ASetParam(void* addr, uint32_t size);
  virtual int32_t GetSensorStaticInfo(void* addr, uint32_t size);

  virtual int32_t ConfigV2(void* addr, uint32_t size);
  virtual int32_t SetParamV2(void* addr, uint32_t size);
  virtual int32_t DoCalculationV2(void* addr, uint32_t size);
  virtual int32_t GetResultV2(void* addr, uint32_t size);

 protected:
  virtual void PrintInitInput(const mtk::hal3a::v1_0::mtk_3a_init& init);
  virtual void PrintConfigInput(const mtk::hal3a::v1_0::mtk_3a_config& config);
  virtual void PrintDoCalculationInput(
      const mtk::hal3a::v1_0::mtk_3a_request& request);
  virtual void PrintGetResultOutput(
      mtk::hal3a::v1_0::mtk_3a_result* const result);

  uint32_t m_i4SensorIdx;
  bool m_bInited;

  IPCServerShmMgr* m_pShmMgr;
  mtk::hal3a::IHal3A* m_Hal3A;

  int32_t m_DbgLog;
  int32_t m_DbgLogExeTime;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_HAL3A_INC_HAL3AIPCSERVER_H_
