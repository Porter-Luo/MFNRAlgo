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

#define LOG_TAG "IPCDummyClient"

#include <mtkcam-core/ipc/utils/Log.h>

#include <internal/ipc/IPCDummyClient.h>
#include <mtkcam-core/ca/ICameraAlgorithm.h>

#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

namespace NSCam {
namespace ipc {

using ::NSCam::ipc::IPC_CMD;
using ::NSCam::ipc::IPC_GROUP;
using ::NSCam::ipc::ShmMemInfo;

IPCDummyClient::IPCDummyClient() {
  // TODO(MTK): add implementation
}

IPCDummyClient::~IPCDummyClient() {
  // TODO(MTK): add implementation
}

int32_t IPCDummyClient::init(uint32_t sensorIdx) {
  // TODO(MTK): add implementation
  (void)sensorIdx;

  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

int32_t IPCDummyClient::registerBuffer(uint32_t bufferFd,
                                       const uint32_t& bufferHandle,
                                       uint32_t bufferSize) {
  // TODO(MTK): add implementation
  (void)bufferFd;
  (void)bufferHandle;
  (void)bufferSize;

  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

int32_t IPCDummyClient::registerBuffer(const ShmMemInfo& shmMem) {
  // TODO(MTK): add implementation
  (void)shmMem;

  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

int32_t IPCDummyClient::registerBuffer(const std::vector<ShmMemInfo>& shmMems) {
  // TODO(MTK): add implementation
  (void)shmMems;

  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

int32_t IPCDummyClient::deregisterBuffers(
    const std::vector<ShmMemInfo>& shmMems) {
  // TODO(MTK): add implementation
  (void)shmMems;

  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

int32_t IPCDummyClient::requestSync(uint32_t sensorIdx, IPC_CMD cmd) {
  // TODO(MTK): add implementation
  (void)sensorIdx;
  (void)cmd;

  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

int32_t IPCDummyClient::requestSync(uint32_t sensorIdx,
                                    IPC_CMD cmd,
                                    int32_t handle) {
  // TODO(MTK): add implementation
  (void)sensorIdx;
  (void)cmd;
  (void)handle;

  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

int32_t IPCDummyClient::requestSync(uint32_t sensorIdx,
                                    IPC_CMD cmd,
                                    int32_t handle,
                                    IPC_GROUP group) {
  // TODO(MTK): add implementation
  (void)sensorIdx;
  (void)cmd;
  (void)handle;
  (void)group;

  int32_t retval = -1;

  // TODO(MTK): add implementation

  return retval;
}

}  // namespace ipc
}  // namespace NSCam
