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
#ifndef AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERPARAM_H_
#define AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERPARAM_H_

#include <ITuningDataProvider.h>
#include <TuningDataProviderIPCCommon.h>
#include <aaa/include/nvbuf_util.h>
#include <ae_plinetable.h>
#include <isp_tuning_cam_info.h>
#include <ispblocks/IspBlockControls.h>
#include <tuning_mapping/cam_idx_struct_ext.h>

namespace mtk {
namespace ipc {

#define MAX_SENSOR_NAME_LEN 128

struct Buffer {
  Buffer() = default;
  ~Buffer() = delete;

  void set(void* base, int32_t handle, uint32_t offset, uint32_t size);
  void* getBase() { return base; }
  int32_t getHandle() { return handle; }
  uint32_t getOffset() { return offset; }
  uint32_t getSize() { return size; }

  void* base;
  uint32_t offset;
  uint32_t size;
  int32_t handle;
};

/*
 * HalISP Shared Memory
 */

struct nvram_sensor_idx_info {
  uint32_t sensorDev;
  uint32_t sensorId;
  uint32_t facing;
  uint32_t facingNum;
  uint32_t moduleId;
  char sensorName[MAX_SENSOR_NAME_LEN];

  nvram_sensor_idx_info& operator=(NVRAM_SENSOR_IDX_INFO& info);
  void copyTo(NVRAM_SENSOR_IDX_INFO& info);
};

struct TDP_Create : public ShmMemBase {};

struct TDP_GetVersion : public ShmMemBase {
  mtk::isphal::v1::ITuningDataProvider::Version version;
};

struct TDP_ReadDataForFeature1 : public ShmMemBase {
  Buffer buf;
  int data_size;
  NSIspTuning::EModuleDB_T atms_module;
  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry_with_sys_info;

  void copyToServer(
      void* buf,
      int32_t handle,
      int data_size,
      NSIspTuning::EModuleDB_T atms_module,
      const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry_with_sys_info);
  void copyFromServer(void* buf);
  void copyFromClient(
      int32_t& handle,
      int& data_size,
      NSIspTuning::EModuleDB_T& atms_module,
      NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info);
  void setBufShmInfo(const ShmMemInfo& shmInfo);
};

struct TDP_ReadDataForFeature2 : public ShmMemBase {
  Buffer buf;
  int data_size;
  NSIspTuning::EModuleDB_T atms_module;
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 qry;

  void copyToServer(void* buf,
                    int32_t handle,
                    int data_size,
                    NSIspTuning::EModuleDB_T atms_module,
                    NSIspTuning::CAM_IDX_QRY_COMB_ISP7 qry);
  void copyFromServer(void* buf);
  void copyFromClient(int32_t& handle,
                      int& data_size,
                      NSIspTuning::EModuleDB_T& atms_module,
                      NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry);
  void setBufShmInfo(const ShmMemInfo& shmInfo);
};

struct TDP_GetLatestMappingInfo1 : public ShmMemBase {
  NSIspTuning::CAM_IDX_QRY_COMB_ISP7 output;
};

struct TDP_GetLatestMappingInfo2 : public ShmMemBase {
  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO output;
};

}  // namespace ipc
}  // namespace mtk

#endif  // AAA_IPC_TUNINGDATAPROVIDER_INC_TUNINGDATAPROVIDERPARAM_H_
