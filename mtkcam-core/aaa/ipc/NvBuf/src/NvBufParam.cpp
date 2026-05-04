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

#define LOG_TAG "NvBufParam"

#include <IPCLog.h>
#include <NvBufParam.h>

namespace mtk {
namespace ipc {

#define __ULOG_MODULE_ID NSCam::ipc::wrapper::__ULOG_MODULE_ID

/**
 * NvBuf_InitSensorInfo
 */
nvram_sensor_idx_info& nvram_sensor_idx_info::operator=(
    NVRAM_SENSOR_IDX_INFO& info) {
  sensorDev = info.sensorDev;
  sensorId = info.sensorId;
  facing = info.facing;
  facingNum = info.facingNum;
  moduleId = info.moduleId;

  if (info.sensorName.length() > (MAX_SENSOR_NAME_LEN - 1)) {
    IPC_LOGE("size mismatch, sensorName, %d<%zu", (MAX_SENSOR_NAME_LEN - 1),
             info.sensorName.length());
    assert(0);
  }

  strncpy(sensorName, info.sensorName.c_str(), sizeof(sensorName) - 1);
  sensorName[MAX_SENSOR_NAME_LEN - 1] = '\0';

  return *this;
}

void nvram_sensor_idx_info::copyTo(NVRAM_SENSOR_IDX_INFO& info) {
  info.sensorDev = sensorDev;
  info.sensorId = sensorId;
  info.facing = facing;
  info.facingNum = facingNum;
  info.moduleId = moduleId;
  info.sensorName = sensorName;
}

}  // namespace ipc
}  // namespace mtk
