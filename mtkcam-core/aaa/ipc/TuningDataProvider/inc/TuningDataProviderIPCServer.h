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
#ifndef AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCSERVER_H_
#define AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCSERVER_H_

#include <IIPCClient.h>
#include <IIPCCmdDispatcher.h>
#include <IPCCommon.h>
#include <IPCServerShmMgr.h>
#include <ITuningDataProvider.h>
#include <ITuningDataProviderServerAdapter.h>
#include <TuningDataProviderIPCCommon.h>
#include <TuningDataProviderParam.h>
#include <memory>
#include <vector>

namespace mtk {
namespace ipc {

using IPCServerShmMgr = NSCam::ipc::wrapper::IPCServerShmMgr;
using ITuningDataProvider = mtk::isphal::v1::ITuningDataProvider;

struct TDPMapKey {
  uint32_t sensorIdx;
  uint64_t userId;

  TDPMapKey(uint32_t s, uint64_t uid) : sensorIdx(s), userId(uid) {}

  bool operator==(const TDPMapKey& k) const {
    return (sensorIdx == k.sensorIdx) && (userId == k.userId);
  }

  bool operator<(const TDPMapKey& k) const {
    return (sensorIdx < k.sensorIdx) ||
           (sensorIdx == k.sensorIdx && userId < k.userId);
  }
};

class TuningDataProviderIPCServer : public ITuningDataProviderServerAdapter {
 public:
  static ITuningDataProviderServerAdapter* getInstance(size_t sensor_dev_id,
                                                       size_t sensor_index,
                                                       uint64_t user_id);
  static int32_t destroyInstance(const int32_t sensorOpenIndex,
                                 const int32_t sensorOpenDev,
                                 const uint64_t userId);

  TuningDataProviderIPCServer(const int32_t sensorIdx,
                              const int32_t sensorDev,
                              const uint64_t userId);
  virtual ~TuningDataProviderIPCServer();

  virtual int32_t init(IIPCCmdDispatcher* pDispatcher);
  virtual int32_t createTuningDataProivder();
  virtual int32_t getVersion(void* addr, uint32_t size);
  virtual int32_t readDataForFeature1(void* addr, uint32_t size);
  virtual int32_t readDataForFeature2(void* addr, uint32_t size);
  virtual int32_t getLatestMappingInfo1(void* addr, uint32_t size);
  virtual int32_t getLatestMappingInfo2(void* addr, uint32_t size);
  virtual void printReadDataForFeature1Output(void* p_out, int data_size);
  virtual void printReadDataForFeature2Output(void* p_out, int data_size);
  virtual void printGetLatestMappingInfo1Output(
      NSIspTuning::CAM_IDX_QRY_COMB_ISP7& output);
  virtual void printGetLatestMappingInfo2Output(
      NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output);

 public:
  virtual int32_t cmdHandler(uint32_t cmd, void* addr, uint32_t size);

 protected:
  void printBuf(void* addr, uint32_t size, int ramId);

  bool m_bInited;
  size_t m_i4SensorIdx;
  size_t m_i4SensorDev;
  uint64_t m_UserId;
  IPCServerShmMgr* m_pShmMgr;

  std::shared_ptr<ITuningDataProvider> m_pTDP;

  int32_t m_DbgLog;
  int32_t m_DbgLogExeTime;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCSERVER_H_
