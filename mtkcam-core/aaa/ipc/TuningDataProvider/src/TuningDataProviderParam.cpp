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

#define LOG_TAG "TDPParam"

#include <IPCCommon.h>
#include <IPCLog.h>
#include <TuningDataProviderIPCCommon.h>
#include <TuningDataProviderParam.h>
#include <algorithm>

namespace mtk {
namespace ipc {

#define __ULOG_MODULE_ID NSCam::ipc::wrapper::__ULOG_MODULE_ID

/**
 * Buffer
 */
void Buffer::set(void* base, int32_t handle, uint32_t offset, uint32_t size) {
  this->base = base;
  this->handle = handle;
  this->offset = offset;
  this->size = size;
}

/**
 * TDP_ReadDataForFeature1
 */
void TDP_ReadDataForFeature1::copyToServer(
    void* buf,
    int32_t handle,
    int data_size,
    NSIspTuning::EModuleDB_T atms_module,
    const NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO qry_with_sys_info) {
  this->buf.set(buf, handle, 0, data_size);
  this->data_size = data_size;
  this->atms_module = atms_module;
  this->qry_with_sys_info = qry_with_sys_info;
}

void TDP_ReadDataForFeature1::copyFromServer(void* buf) {
  if (buf != nullptr) {
    uint8_t* base = static_cast<uint8_t*>(this->buf.getBase());
    std::copy(base, base + this->data_size, static_cast<uint8_t*>(buf));
  }
}

void TDP_ReadDataForFeature1::copyFromClient(
    int32_t& handle,
    int& data_size,
    NSIspTuning::EModuleDB_T& atms_module,
    NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO& qry_with_sys_info) {
  handle = this->buf.getHandle();
  data_size = this->data_size;
  atms_module = this->atms_module;
  qry_with_sys_info = this->qry_with_sys_info;
}

/**
 * TDP_ReadDataForFeature2
 */
void TDP_ReadDataForFeature2::copyToServer(
    void* buf,
    int32_t handle,
    int data_size,
    NSIspTuning::EModuleDB_T atms_module,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7 qry) {
  this->buf.set(buf, handle, 0, data_size);
  this->data_size = data_size;
  this->atms_module = atms_module;
  this->qry = qry;
}

void TDP_ReadDataForFeature2::copyFromServer(void* buf) {
  if (buf != nullptr) {
    uint8_t* base = static_cast<uint8_t*>(this->buf.getBase());
    std::copy(base, base + this->data_size, static_cast<uint8_t*>(buf));
  }
}

void TDP_ReadDataForFeature2::copyFromClient(
    int32_t& handle,
    int& data_size,
    NSIspTuning::EModuleDB_T& atms_module,
    NSIspTuning::CAM_IDX_QRY_COMB_ISP7& qry) {
  handle = this->buf.getHandle();
  data_size = this->data_size;
  atms_module = this->atms_module;
  qry = this->qry;
}

}  // namespace ipc
}  // namespace mtk
