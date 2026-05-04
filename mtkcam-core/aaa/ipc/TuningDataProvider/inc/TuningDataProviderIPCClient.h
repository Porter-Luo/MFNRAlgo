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
#ifndef AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCCLIENT_H_
#define AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCCLIENT_H_

#include <IIPCClient.h>
#include <IPCClientFactory.h>
#include <IPCClientShmMgr.h>
#include <IPCCommon.h>
#include <ITuningDataProvider.h>
#include <Runner.h>
#include <TuningDataProviderIPCCommon.h>
#include <memory>
#include <mutex>
#include <vector>

namespace mtk {
namespace ipc {

using IPCClientShmMgr = NSCam::ipc::wrapper::IPCClientShmMgr;
using IPCClientFactory = NSCam::ipc::wrapper::IPCClientFactory;
using IIPCClient = NSCam::ipc::wrapper::IIPCClient;
using ITuningDataProvider = mtk::isphal::v1::ITuningDataProvider;

class TuningDataProviderIPCClient : public ITuningDataProvider {
 public:
  static std::shared_ptr<mtk::isphal::v1::ITuningDataProvider> createInstance(
      size_t sensor_index,
      size_t sensor_dev_id,
      uint64_t user_id = 0);

  virtual mtk::isphal::v1::ITuningDataProvider::Version getVersion() const;

  virtual bool readDataForFeature(
      void* p_out,
      int data_size,
      EModuleDB_T atms_module,
      const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info);
  virtual bool readDataForFeature(
      void* p_out,
      int data_size,
      EModuleDB_T atms_module,
      const NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry);
  virtual void getLatestMappingInfo(NSIspTuning::CAM_IDX_QRY_COMB_ISP7& output);
  virtual void getLatestMappingInfo(
      NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output);

  TuningDataProviderIPCClient(size_t sensor_index,
                              size_t sensor_dev_id,
                              uint64_t user_id);
  virtual ~TuningDataProviderIPCClient();

 protected:
  virtual int init();
  virtual int create();
  virtual int32_t allocateDynamicShm(const char* name,
                                     IPC_SHM_TYPE shmType,
                                     uint32_t size);
  virtual void printReadDataForFeature1Output(void* p_out, int data_size);
  virtual void printReadDataForFeature2Output(void* p_out, int data_size);
  virtual void printGetLatestMappingInfo1Output(
      NSIspTuning::CAM_IDX_QRY_COMB_ISP7& output);
  virtual void printGetLatestMappingInfo2Output(
      NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& output);

 private:
  bool m_bInited;
  IPC_USER m_IPCUser;
  std::mutex m_Lock;
  IPCClientShmMgr* m_pShmMgr;
  IIPCClient* m_pIPCClient;

  int32_t m_SensorIdx;
  int32_t m_SensorDev;
  uint64_t m_UserId;
  IPCClientShmMgr::Identifier m_Id;

  uint32_t m_FeatureDataSize1;
  uint32_t m_FeatureDataSize2;

  int32_t m_DbgLog;
  int32_t m_DbgLogExeTime;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERIPCCLIENT_H_
