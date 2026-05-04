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
#ifndef IPC_WRAPPER_MTK_INC_MTKIPCSERVER_H_
#define IPC_WRAPPER_MTK_INC_MTKIPCSERVER_H_

#include <IPCCommon.h>
#include <MtkIPCCommon.h>
#include <map>

#ifdef USE_FAKE_MTK_IPC
#include <IIPCServer.h>
#else
#include <mtkcam-core/ca/ICameraAlgorithm.h>
#include <mtkcam-core/ipc/IIPCServer.h>
#endif
#include <IIPCCmdDispatcher.h>
#include <IIPCServerAdapterBase.h>
#include <IPCServerShmMgr.h>
// #include <Worker.h>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#ifdef USE_FAKE_MTK_IPC
using ICameraAlgorithm = NSCam::ipc::wrapper::ICameraAlgorithm;
using CameraAlgorithmOps = NSCam::ipc::wrapper::CameraAlgorithmOps;
using CameraAlgorithmBuffer = NSCam::ipc::wrapper::CameraAlgorithmBuffer;
using CameraAlgorithmRequest = NSCam::ipc::wrapper::CameraAlgorithmRequest;
using CameraAlgorithmFactory = NSCam::ipc::wrapper::CameraAlgorithmFactory;
using IIPCServer = NSCam::ipc::wrapper::IIPCServer;
using IPC_CMD_HANDLER =
    std::function<int32_t(uint32_t cmd, void* addr, uint32_t size)>;
using IPC_CMD_HANDLER_MAP_KEY =
    std::pair<uint32_t, uint32_t>; /* User, SensorIdx */
#else
using ICameraAlgorithm = NSCam::ca::ICameraAlgorithm;
using CameraAlgorithmOps = NSCam::ca::CameraAlgorithmOps;
using CameraAlgorithmBuffer = NSCam::ca::CameraAlgorithmBuffer;
using CameraAlgorithmRequest = NSCam::ca::CameraAlgorithmRequest;
using CameraAlgorithmFactory = NSCam::ca::CameraAlgorithmFactory;
using IIPCServer = NSCam::ipc::IIPCServer;
using IPC_CMD_HANDLER =
    std::function<int32_t(uint32_t cmd, void* addr, uint32_t size)>;
using IPC_CMD_HANDLER_MAP_KEY =
    std::pair<uint32_t, uint32_t>; /* User, SensorIdx */
#endif

namespace NSCam {
namespace ipc {
namespace wrapper {

struct LibInfo {
#define MAX_LIB_NAME_LENGTH 128
  IPC_USER user;
  char libName[MAX_LIB_NAME_LENGTH];
};

class SharedLib {
 public:
  SharedLib(IPC_USER user, const char* name);
  ~SharedLib();
  bool load();
  bool getInstance(const int32_t sensorOpenIndex,
                   const int32_t sensorOpenDev,
                   uint64_t userId,
                   IIPCServerAdapterBase*& outInstance);
  bool destroyInstance(const int32_t sensorOpenIndex,
                       const int32_t sensorOpenDev,
                       const uint64_t userId);

 private:
  typedef IIPCServerAdapterBase* (*FuncGetInstance)(
      const int32_t sensorOpenIndex,
      const int32_t sensorOpenDev,
      const uint64_t userId);
  typedef int32_t (*FuncDestroyInstance)(const int32_t sensorIndex,
                                         const int32_t sensorDev,
                                         const uint64_t userId);

  void* m_Handle;
  IPC_USER m_User;
  std::string m_LibName;
  std::string m_FeatureName;
  FuncGetInstance m_GetInstance;
  FuncDestroyInstance m_DestroyInstance;
};

class Worker {
#define DEFAULT_TASK_TIMEOUT_MS (2000)

 public:
  Worker(uint32_t sensorIdx, IPC_USER user, uint64_t userId, uint32_t group);

  template <typename F>
  int32_t runTask(F func,
                  uint32_t cmd,
                  void* addr,
                  uint32_t size,
                  int32_t timeoutMs = DEFAULT_TASK_TIMEOUT_MS);

 private:
  uint32_t m_SensorIdx;
  IPC_USER m_User;
  uint64_t m_UserId;
  uint32_t m_Group;
};

struct IPC_WOKER_MAP_KEY {
  uint32_t sensorIdx;
  IPC_USER user;
  uint64_t userId;
  uint32_t group;

  bool operator==(const IPC_WOKER_MAP_KEY& other) const {
    return (sensorIdx == other.sensorIdx && user == other.user &&
            userId == other.userId && group == other.group);
  }

  bool operator<(const IPC_WOKER_MAP_KEY& other) const {
    return (sensorIdx < other.sensorIdx ||
            (sensorIdx == other.sensorIdx && user < other.user) ||
            (sensorIdx == other.sensorIdx && user == other.user &&
             userId < other.userId) ||
            (sensorIdx == other.sensorIdx && user == other.user &&
             userId == other.userId && group < other.group));
  }

  void set(uint32_t sensorIdx, IPC_USER user, uint64_t userId, uint32_t group) {
    this->sensorIdx = sensorIdx;
    this->user = user;
    this->userId = userId;
    this->group = group;
  }
};

class MtkIPCServer : public IIPCServer, public IIPCCmdDispatcher {
 public:
  static IIPCServer* getInstance();

  MtkIPCServer();
  ~MtkIPCServer();

  int32_t init();
  int32_t registerBuffer(
      const std::vector<CameraAlgorithmBuffer>& buffers);
  int32_t deregisterBuffer(const std::vector<unsigned int>& ids);
  int32_t handleRequest(const CameraAlgorithmRequest& request);

  int32_t registerHandler(IPC_USER user,
                                  uint32_t sensorIdx,
                                  IPC_CMD_HANDLER handler);
  int32_t registerHandler(IPC_USER user,
                                  uint32_t sensorIdx,
                                  uint64_t userId,
                                  IPC_CMD_HANDLER handler);
  int32_t deregisterHandler(IPC_USER user, uint32_t sensorIdx);
  int32_t deregisterHandler(IPC_USER user,
                                    uint32_t sensorIdx,
                                    uint64_t userId);
  CameraAlgorithmOps getCameraAlgorithmOps();

 protected:
  int32_t loadAllLibrary();
  int32_t unLoadAllLibrary();

  bool m_bInited;
  std::mutex m_Lock;
  std::map<IPC_WOKER_MAP_KEY, std::unique_ptr<Worker>> m_Workers;
  IPCServerShmMgr* m_pShmMgr;

  std::map<CmdHandlerMapKey, IPC_CMD_HANDLER> m_IPCCmdHandlerMap;
  std::map<IPC_USER, std::unique_ptr<SharedLib>> m_SharedLibVec;

  int32_t m_UserCnt;

  int32_t m_DbgLog;
};

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam

#endif  // IPC_WRAPPER_MTK_INC_MTKIPCSERVER_H_
