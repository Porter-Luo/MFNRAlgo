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
#ifndef IPC_WRAPPER_MTK_INC_MTKIPCCOMMON_H_
#define IPC_WRAPPER_MTK_INC_MTKIPCCOMMON_H_

#include <IIPCClient.h>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <vector>

namespace NSCam {
namespace ipc {
namespace wrapper {

struct IPCHeader {
#define IPC_HEADER_SIZE 512
#define MAX_HANDLE_NUM 10

  int32_t handle[MAX_HANDLE_NUM];
  int32_t numHandle;
  int32_t sensorIdx;
  uint32_t user;
  uint32_t group;

  IPCHeader() {
    memset(handle, 0, sizeof(handle));
    numHandle = 0;
    sensorIdx = 0;
    user = 0;
    group = 0;
  }

  void set(int32_t sensorIdx,
           uint32_t user,
           std::vector<int32_t> vecHandles,
           int32_t group) {
    if (vecHandles.size() > MAX_HANDLE_NUM) {
      // IPC_LOGE("# of handles (%zu) exceeds the maximum (%d)",
      //            vecHandles.size(), MAX_HANDLE_NUM);
      assert(0);
      return;
    }

    this->sensorIdx = sensorIdx;
    this->user = user;
    this->group = group;

    for (int32_t i = 0; i < vecHandles.size(); i++) {
      handle[i] = vecHandles[i];
    }

    this->numHandle = vecHandles.size();
  }

  void set(int32_t sensorIdx, uint32_t user, uint32_t handle, int32_t group) {
    this->sensorIdx = sensorIdx;
    this->user = user;
    this->group = group;
    this->handle[0] = handle;
    this->numHandle = 1;
  }

  void get(int32_t& sensorIdx, uint32_t& user, uint32_t& group) {
    sensorIdx = this->sensorIdx;
    user = this->user;
    group = this->group;
  }

  void get(int32_t& sensorIdx,
           uint32_t& user,
           std::vector<int32_t>& vecHandles,
           uint32_t& group) {
    sensorIdx = this->sensorIdx;
    user = this->user;
    group = this->group;

    vecHandles.clear();
    for (int32_t i = 0; i < numHandle; i++) {
      vecHandles.push_back(this->handle[i]);
    }
  }

  template <std::size_t SIZE>
  void copyTo(std::array<uint8_t, SIZE>& arrHeader) {
    uint32_t idx = 0;

    if (arrHeader.size() < IPC_HEADER_SIZE) {
      // IPC_LOGE("The IPC header size %zu is less than %d",
      //          arrHeader.size(), IPC_HEADER_SIZE);
      assert(0);
    }

    for (uint32_t i = 0; i < MAX_HANDLE_NUM; i++) {
      arrHeader[idx++] = handle[i] & 0xFF;
      arrHeader[idx++] = (handle[i] & 0xFF00) >> 8;
      arrHeader[idx++] = (handle[i] & 0xFF0000) >> 16;
      arrHeader[idx++] = (handle[i] & 0xFF000000) >> 24;
    }

    arrHeader[idx++] = numHandle & 0xFF;
    arrHeader[idx++] = (numHandle & 0xFF00) >> 8;
    arrHeader[idx++] = (numHandle & 0xFF0000) >> 16;
    arrHeader[idx++] = (numHandle & 0xFF000000) >> 24;

    arrHeader[idx++] = sensorIdx & 0xFF;
    arrHeader[idx++] = (sensorIdx & 0xFF00) >> 8;
    arrHeader[idx++] = (sensorIdx & 0xFF0000) >> 16;
    arrHeader[idx++] = (sensorIdx & 0xFF000000) >> 24;

    arrHeader[idx++] = user & 0xFF;
    arrHeader[idx++] = (user & 0xFF00) >> 8;
    arrHeader[idx++] = (user & 0xFF0000) >> 16;
    arrHeader[idx++] = (user & 0xFF000000) >> 24;

    arrHeader[idx++] = group & 0xFF;
    arrHeader[idx++] = (group & 0xFF00) >> 8;
    arrHeader[idx++] = (group & 0xFF0000) >> 16;
    arrHeader[idx++] = (group & 0xFF000000) >> 24;
  }

  template <std::size_t SIZE>
  void copyFrom(const std::array<uint8_t, SIZE>& arrHeader) {
    uint32_t idx = 0;

    if (arrHeader.size() < IPC_HEADER_SIZE) {
      // IPC_LOGE("The IPC header size %zu is less than %d",
      //          arrHeader.size(), IPC_HEADER_SIZE);
      assert(0);
    }

    for (uint32_t i = 0; i < MAX_HANDLE_NUM; i++) {
      handle[i] = arrHeader[idx++];
      handle[i] += (arrHeader[idx++] << 8);
      handle[i] += (arrHeader[idx++] << 16);
      handle[i] += (arrHeader[idx++] << 24);
    }

    numHandle = arrHeader[idx++];
    numHandle += (arrHeader[idx++] << 8);
    numHandle += (arrHeader[idx++] << 16);
    numHandle += (arrHeader[idx++] << 24);

    sensorIdx = arrHeader[idx++];
    sensorIdx += (arrHeader[idx++] << 8);
    sensorIdx += (arrHeader[idx++] << 16);
    sensorIdx += (arrHeader[idx++] << 24);

    user = arrHeader[idx++];
    user += (arrHeader[idx++] << 8);
    user += (arrHeader[idx++] << 16);
    user += (arrHeader[idx++] << 24);

    group = arrHeader[idx++];
    group += (arrHeader[idx++] << 8);
    group += (arrHeader[idx++] << 16);
    group += (arrHeader[idx++] << 24);
  }
};

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam

#endif  // IPC_WRAPPER_MTK_INC_MTKIPCCOMMON_H_
