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
#ifndef AAA_IPC_NVBUF_INC_NVBUFIPCSERVER_H_
#define AAA_IPC_NVBUF_INC_NVBUFIPCSERVER_H_

#include <IIPCClient.h>
#include <IIPCCmdDispatcher.h>
#include <INvBufServerAdapter.h>
#include <INvBufUtil.h>
#include <IPCCommon.h>
#include <IPCServerShmMgr.h>
#include <NvBufIPCCommon.h>
#include <NvBufParam.h>
#include <vector>

namespace mtk {
namespace ipc {

using IPCServerShmMgr = NSCam::ipc::wrapper::IPCServerShmMgr;

class NvBufIPCServer : public INvBufServerAdapter {
 public:
  static INvBufServerAdapter* getInstance(const int32_t sensorIdx);
  static int32_t destroyInstance(const int32_t sensorIdx);

  NvBufIPCServer();
  virtual ~NvBufIPCServer();

  virtual int32_t init(IIPCCmdDispatcher* pDispatcher);
  virtual int32_t initSensorInfo(void* addr, uint32_t size);
  virtual int32_t cmdHandler(uint32_t cmd, void* addr, uint32_t size);

  virtual int32_t getBuf(void* addr, uint32_t size);
  virtual int32_t getBufAndRead(void* addr, uint32_t size);
  virtual int32_t getBufAndReadNoDefault(void* addr, uint32_t size);
  virtual int32_t getSensorIdAndModuleId(void* addr, uint32_t size);
  virtual int32_t write(void* addr, uint32_t size);
  virtual int32_t readDefault(void* addr, uint32_t size);

 protected:
  void printBuf(void* addr, uint32_t size, int ramId);

  bool m_bInited;
  IPCServerShmMgr* m_pShmMgr;

  // std::unique_ptr<INvBufUtil> m_pNvBufUtil;
  INvBufUtil* m_pNvBufUtil;

  int32_t m_DbgLog;
  int32_t m_DbgLogExeTime;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_NVBUF_INC_NVBUFIPCSERVER_H_
