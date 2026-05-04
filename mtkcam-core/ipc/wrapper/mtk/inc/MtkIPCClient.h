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
#ifndef IPC_WRAPPER_MTK_INC_MTKIPCCLIENT_H_
#define IPC_WRAPPER_MTK_INC_MTKIPCCLIENT_H_

#include <IIPCClient.h>
#include <MtkIPCCommon.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

// #define USE_FAKE_MTK_IPC

#ifdef USE_FAKE_MTK_IPC
#include <CameraAlgorithmBufferDummy.h>
#else
#include <mtkcam-core/ca/CameraAlgorithmProxy.h>
#include <mtkcam-core/ca/ICameraAlgorithm.h>
#include <mtkcam-core/ipc/UnixDomainSocket.h>
using ICameraAlgorithm = NSCam::ca::ICameraAlgorithm;
using CameraAlgorithmBuffer = NSCam::ca::CameraAlgorithmBuffer;
using CameraAlgorithmRequest = NSCam::ca::CameraAlgorithmRequest;
using CameraAlgorithmFactory = NSCam::ca::CameraAlgorithmFactory;
#endif

#define MAP_BUFFER_TIMEOUT_MS (1000)
#define PROCESS_EVENT_TIMEOUT_MS (2000)

namespace NSCam {
namespace ipc {
namespace wrapper {

struct IPC_RUNNER_MAP_KEY {
  uint32_t sensorIdx;
  IPC_USER user;
  uint32_t group;

  bool operator==(const IPC_RUNNER_MAP_KEY& other) const {
    return (sensorIdx == other.sensorIdx && user == other.user &&
            group == other.group);
  }

  bool operator<(const IPC_RUNNER_MAP_KEY& other) const {
    return (sensorIdx < other.sensorIdx ||
            (sensorIdx == other.sensorIdx && user < other.user) ||
            (sensorIdx == other.sensorIdx && user == other.user &&
             group < other.group));
  }

  void set(uint32_t sensorIdx, IPC_USER user, uint32_t group) {
    this->sensorIdx = sensorIdx;
    this->user = user;
    this->group = group;
  }
};

class MtkIPCClient : public IIPCClient {
 public:
  MtkIPCClient();
  virtual ~MtkIPCClient();

  virtual int32_t init(int i4SensorOpenIndex);
  virtual int32_t createServerInstance(uint32_t sensorIdx,
                                       IPC_USER user,
                                       int32_t handle,
                                       uint32_t group);
  virtual int32_t destroyServerInstance(uint32_t sensorIdx,
                                        IPC_USER user,
                                        int32_t handle,
                                        uint32_t group);
  virtual int32_t registerBuffer(uint32_t bufferFd,
                                 uint32_t& bufferHandle,
                                 uint32_t bufferSize);
  virtual int32_t registerBuffer(ShmMemInfo& shmMem);
  virtual int32_t registerBuffer(std::vector<ShmMemInfo>& shmMems);
  virtual int32_t requestSync(uint32_t sensorIdx,
                              IPC_USER user,
                              uint32_t cmd,
                              std::vector<int32_t> handles,
                              uint32_t group);
  virtual int32_t requestSync(uint32_t sensorIdx,
                              IPC_USER user,
                              uint32_t cmd,
                              int32_t handle,
                              uint32_t group);

  virtual int32_t deregisterBuffers(std::vector<ShmMemInfo> shmMems);

 private:
  virtual void mapBufferCb(int status);
  virtual int32_t waitMapBufferCb(int32_t& bufferHandle);
  virtual void unmapBufferCb(int status);
  virtual int32_t waitUnmapBufferCb();
  virtual void processEventCb(int32_t status,
                              const CameraAlgorithmRequest& request);
  virtual int32_t waitRequestSyncCb(uint32_t sensorIdx,
                                    IPC_USER user,
                                    uint32_t cmd,
                                    uint32_t group);
  uint32_t encryptGroup(uint32_t sensorIdx, uint32_t group);
  void decryptGroup(uint32_t encryptedVal,
                    uint32_t& sensorIdx,
                    uint32_t& group);

  int32_t _registerBuffers(CameraAlgorithmBuffer buffer);
  int32_t _registerBuffers(std::vector<CameraAlgorithmBuffer> buffers);

  bool m_Inited;
  ICameraAlgorithm& m_pIPC;
  std::mutex m_Lock;
  std::mutex m_WaitBufLock;
  std::mutex m_WaitRequestLock;
  std::condition_variable m_CV;
  std::atomic<int32_t> m_BufferRegisterStatus;
  std::atomic<int32_t> m_BufferDeRegisterStatus;
  // std::map<RunnerMapKey, bool> m_RequestSyncDoneMap;
  std::atomic<bool> m_BufferRegisterDone;
  std::atomic<bool> m_BufferDeRegisterDone;

  std::map<IPC_RUNNER_MAP_KEY, std::unique_ptr<Runner>> m_RunnerMap;

  int32_t m_DbgLog;
};

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam

#endif  // IPC_WRAPPER_MTK_INC_MTKIPCCLIENT_H_
