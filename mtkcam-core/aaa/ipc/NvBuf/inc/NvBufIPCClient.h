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
#ifndef AAA_IPC_NVBUF_INC_NVBUFIPCCLIENT_H_
#define AAA_IPC_NVBUF_INC_NVBUFIPCCLIENT_H_

#include <IIPCClient.h>
#include <IPCClientFactory.h>
#include <IPCClientShmMgr.h>
#include <IPCCommon.h>
#include <NvBufIPCCommon.h>
#include <Runner.h>
#include <mutex>
#include <vector>
#include "mtkcam-core/nvram/INvBufUtil.h"

namespace mtk {
namespace ipc {

using IPCClientShmMgr = NSCam::ipc::wrapper::IPCClientShmMgr;
using IPCClientFactory = NSCam::ipc::wrapper::IPCClientFactory;
using IIPCClient = NSCam::ipc::wrapper::IIPCClient;

// For debugging purpose
#define IPC_NVBUF_DIRECT_CALL_PROPERTY "vendor.debug.ipc.nvbuf.direct"
enum NVBUF_IPC_FUNC_MASK {
  /* if bit is 1, don't create NvBuf instance on server side. */
  NVBUF_IPC_FUNC_MASK_CREATE = (1 << 0),  // 1 << 0  => 1
  /* if bit is 1, call queryVersion on client side. */
  NVBUF_IPC_FUNC_MASK_GET_BUF = (1 << 1),  // 1 << 1  => 2
};

class NvBufIPCClient : public INvBufUtil {
 public:
  static INvBufUtil& getInstance();
  static void initSensorInfo(uint32_t sensorIdx, NVRAM_SENSOR_IDX_INFO& input);

  NvBufIPCClient();
  virtual ~NvBufIPCClient();

  virtual int getBuf(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev, void*& p);

  virtual int getBufAndRead(CAMERA_DATA_TYPE_ENUM nvRamId,
                            int sensorDev,
                            void*& p,
                            int bForceRead = 0);

  virtual int getBufAndReadNoDefault(CAMERA_DATA_TYPE_ENUM nvRamId,
                                     int sensorDev,
                                     void*& p,
                                     int bForceRead = 0);

  int getSensorIdAndModuleId(int32_t sensorType,
                             int32_t sensoridx,
                             int32_t& sensorId,
                             uint32_t& moduleId);

  virtual int write(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev);

  virtual int readDefault(CAMERA_DATA_TYPE_ENUM nvRamId,
                          int sensorDev,
                          void* p);

  virtual int readDefault(CAMERA_DATA_TYPE_ENUM nvRamId, int sensorDev);

  virtual int _initSensorInfo(uint32_t sensorIdx, NVRAM_SENSOR_IDX_INFO& input);

 protected:
  virtual int init();
  virtual int create();
  virtual int getShmInfo(int32_t sensorIdx,
                         IPC_SHM_TYPE shmType,
                         ShmMemInfo& shmInfo);

 private:
  void printBuf(void* addr, uint32_t size, int ramId);

  bool m_bInited;
  IPC_USER m_IPCUser;
  std::mutex m_Lock;
  IPCClientShmMgr* m_pShmMgr;
  IIPCClient* m_pIPCClient;

  int32_t m_DbgLog;
  int32_t m_DbgLogExeTime;
  int32_t m_DbgDirectCall;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_NVBUF_INC_NVBUFIPCCLIENT_H_
