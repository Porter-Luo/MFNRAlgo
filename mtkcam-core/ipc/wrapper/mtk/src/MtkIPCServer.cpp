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
#define LOG_TAG "MtkIPCServer"

#include <IPCLog.h>
#include <IPCServerFactory.h>
#include <MtkIPCServer.h>
#include <common/include/Property.h>
#include <dlfcn.h>
#include <errno.h>
#include <stdint.h>
#include <functional>
#include <future>
#include <memory>
#include <thread>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {
namespace wrapper {

#define MAX_FEATURE_NAME_LENGTH 128

extern LibInfo RegisterredSOLibrary[];
extern uint32_t LibCnt;

IIPCServer* MtkIPCServer::getInstance() {
  static MtkIPCServer instance;
  return &instance;
}

MtkIPCServer::MtkIPCServer()
    : m_bInited(false), m_pShmMgr(NULL), m_UserCnt(0), m_DbgLog(0) {
  init();
}

MtkIPCServer::~MtkIPCServer() {
  unLoadAllLibrary();
}

int32_t MtkIPCServer::init() {
  IPC_LOGD("++");

  GET_PROP(IPC_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  IPC_LOGD("m_bInited:%d, m_DbgLog:%d", m_bInited, m_DbgLog);

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_bInited) {
    return -1;
  }

  loadAllLibrary();

  m_pShmMgr = IPCServerShmMgr::getInstance();
  if (m_pShmMgr == NULL) {
    IPC_LOGE("failed got get IPC shared memory manager on server side.");
    return -1;
  }

  m_IPCCmdHandlerMap.clear();

  m_bInited = true;

  IPC_LOGD("--");

  return 0;
}

int32_t MtkIPCServer::registerBuffer(
    const std::vector<CameraAlgorithmBuffer>& buffers) {
  int32_t ret = 0;
  int32_t handle = -1;  // invalid handle

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog, "# of buffers: %zu", buffers.size());

  for (CameraAlgorithmBuffer buf : buffers) {
    if (buf.planes.size() == 0) {
      IPC_LOGE("# of planes: %zu", buf.planes.size());
      goto Exit;
    }

    // Only register the first buffer.
    CameraAlgorithmBuffer::Plane& plane = buf.planes[0];
    handle = static_cast<int32_t>(buf.id);
    ret = m_pShmMgr->registerBuffer(plane.fd, plane.size, &handle);
    if (ret != 0) {
      IPC_LOGE("Unable to register shared memory, fd:%d, size:%zu", plane.fd,
               plane.size);
      goto Exit;
    }
  }

Exit:

  return ret;
}

int32_t MtkIPCServer::deregisterBuffer(const std::vector<unsigned int>& ids) {
  int32_t ret = 0;

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog, "# of handles: %zu", ids.size());

  /*
  for (int handle : ids) {
    ret = m_pShmMgr->deregisterBuffer(handle);
    if (ret != 0) {
      IPC_LOGE("Unable to deregister shared memory, handle:%d", handle);
    }
  }
  */
  if (!ids.empty()) {
    // Only deregister the first buffer.
    auto& handle = ids.front();
    ret = m_pShmMgr->deregisterBuffer(handle);
    if (ret != 0) {
      IPC_LOGE("Unable to deregister shared memory, handle:%d", handle);
    }
  }

  return 0;
}

int32_t MtkIPCServer::registerHandler(IPC_USER user,
                                      uint32_t sensorIdx,
                                      IPC_CMD_HANDLER handler) {
  return registerHandler(user, sensorIdx, 0, handler);
}

int32_t MtkIPCServer::registerHandler(IPC_USER user,
                                      uint32_t sensorIdx,
                                      uint64_t userId,
                                      IPC_CMD_HANDLER handler) {
  IPC_LOGD_IF(m_DbgLog, "Register handler. user:%d, sensorIdx:%d, userId:%llu",
              static_cast<uint32_t>(user), sensorIdx, userId);
  CmdHandlerMapKey key(static_cast<uint32_t>(user), sensorIdx, userId);

  if (m_IPCCmdHandlerMap.find(key) != m_IPCCmdHandlerMap.end()) {
    IPC_LOGE("user:%u handler has been registerred.",
             static_cast<uint32_t>(user));
    return -1;
  }
  m_IPCCmdHandlerMap[key] = handler;

  return 0;
}

int32_t MtkIPCServer::deregisterHandler(IPC_USER user, uint32_t sensorIdx) {
  return deregisterHandler(user, sensorIdx, 0);
}

int32_t MtkIPCServer::deregisterHandler(IPC_USER user,
                                        uint32_t sensorIdx,
                                        uint64_t userId) {
  IPC_LOGD_IF(m_DbgLog,
              "Un-register handler. user:%d, sensorIdx:%d, userId:%llu",
              static_cast<uint32_t>(user), sensorIdx, userId);
  CmdHandlerMapKey key(static_cast<uint32_t>(user), sensorIdx, userId);

  if (m_IPCCmdHandlerMap.find(key) != m_IPCCmdHandlerMap.end()) {
    m_IPCCmdHandlerMap.erase(key);
  }

  return 0;
}

int32_t MtkIPCServer::handleRequest(const CameraAlgorithmRequest& request) {
  int32_t ret = 0;
  uint32_t _user;
  IPC_USER user;
  uint32_t usrCmd;
  IPC_CMD sysCmd;
  IPCHeader header;
  std::vector<int32_t> vecHandles;
  uint32_t group;
  uint32_t instanceIdx;
  int32_t sensorIdx;
  int32_t sensorDev;
  uint64_t userId;
  ShmMemInfo shmInfo;
  ShmMemBase* shmBase;
  IPC_CMD_HANDLER_MAP_KEY key;
  IPC_WOKER_MAP_KEY workerKey;

  std::lock_guard<std::mutex> lock(m_Lock);

  header.copyFrom(request.header);
  header.get(sensorIdx, _user, vecHandles, group);
  user = (IPC_USER)_user;

  GET_USER_CMD(request.operation, usrCmd);
  GET_SYS_CMD(request.operation, sysCmd);

  IPC_LOGD_IF(
      m_DbgLog,
      "sensorIdx:%d, user:%d, sysCmd:%d, usrCmd:%d, handle num:%zu, group:%d",
      sensorIdx, user, sysCmd, usrCmd, vecHandles.size(), group);

  ret = m_pShmMgr->getShmInfo(vecHandles[0], shmInfo);
  CheckError((ret != 0), -1, "no shared memory found for handle: %d",
             vecHandles[0]);

  shmBase = static_cast<ShmMemBase*>(shmInfo.mAddr);
  sensorIdx = shmBase->sensorIdx;
  sensorDev = shmBase->sensorDev;
  userId = shmBase->userId;

  if ((IPC_CMD)sysCmd == IPC_CMD_CREATE_INSTANCE) {
    IIPCServerAdapterBase* pAdapter;

    // Create user instance

    CheckError((m_SharedLibVec.find(user) == m_SharedLibVec.end()), -1,
               "no shared library found for IPC user:%d to create instance",
               static_cast<uint32_t>(user));

    bool success = m_SharedLibVec[user]->getInstance(sensorIdx, sensorDev,
                                                     userId, pAdapter);
    CheckError((success == false), -1,
               "unable to create instance, user:%d, "
               "sensorIdx:%d, sensorDev:%d, userId:%llu",
               static_cast<uint32_t>(user), sensorIdx, sensorDev, userId);

    ret = pAdapter->init(static_cast<IIPCCmdDispatcher*>(this));
    CheckError((ret != 0), -1,
               "unable to initialize instance, user:%d, "
               "sensorIdx:%d, sensorDev:%d, userId:%llu",
               static_cast<uint32_t>(user), sensorIdx, sensorDev, userId);
  } else if ((IPC_CMD)sysCmd == IPC_CMD_DESTROY_INSTANCE) {
    // Destroy user instance

    CheckError((m_SharedLibVec.find(user) == m_SharedLibVec.end()), -1,
               "no shared library found for IPC user:%d to destroy instance",
               static_cast<uint32_t>(user));

    bool success =
        m_SharedLibVec[user]->destroyInstance(sensorIdx, sensorDev, userId);
    CheckError((success == false), -1,
               "unable to destroy instance, user:%d, "
               "sensorIdx:%d, sensorDev:%d, userId:%llu",
               static_cast<uint32_t>(user), sensorIdx, sensorDev, userId);

    deregisterHandler(user, sensorIdx, userId);
  } else {
    // Handle user's request

    CmdHandlerMapKey key(user, sensorIdx, userId);
    CheckError((m_IPCCmdHandlerMap.find(key) == m_IPCCmdHandlerMap.end()), -1,
               "no shared library found for IPC user:%d, "
               "sensorIdx:%d, sensorDev:%d, userId:%llu",
               static_cast<uint32_t>(user), sensorIdx, sensorDev, userId);

    workerKey.set(sensorIdx, user, userId, group);
    if (m_Workers.find(workerKey) == m_Workers.end()) {
      m_Workers[workerKey] =
          std::make_unique<Worker>(sensorIdx, user, userId, group);
    }

    ret = m_Workers[workerKey]->runTask(m_IPCCmdHandlerMap[key], usrCmd,
                                        static_cast<void*>(shmInfo.mAddr),
                                        shmInfo.mSize);
    CheckError((ret != 0), ret, "[%d, %d, %d] ConfigV1() failed: %d", sensorIdx,
               usrCmd, vecHandles[0], ret);
  }

Exit:
  return ret;
}

int32_t MtkIPCServer::loadAllLibrary() {
  int32_t ret = 0;
  int32_t libNum = LibCnt;

  for (uint32_t i = 0; i < libNum; i++) {
    std::unique_ptr<SharedLib> lib = std::make_unique<SharedLib>(
        RegisterredSOLibrary[i].user, RegisterredSOLibrary[i].libName);
    if (lib->load()) {
      m_SharedLibVec[RegisterredSOLibrary[i].user] = std::move(lib);
      IPC_LOGD("Load ipc server successfully: %s",
               RegisterredSOLibrary[i].libName);
    } else {
      IPC_LOGE("unable to load shared lib. user:%d, name:%s",
               (uint32_t)(RegisterredSOLibrary[i].user),
               RegisterredSOLibrary[i].libName);
    }
  }

  return 0;
}

int32_t MtkIPCServer::unLoadAllLibrary() {
  m_SharedLibVec.clear();
  return 0;
}

CameraAlgorithmOps MtkIPCServer::getCameraAlgorithmOps() {
  return {.map_buffers = std::bind(&MtkIPCServer::registerBuffer, this,
                                   std::placeholders::_1),
          .unmap_buffers = std::bind(&MtkIPCServer::deregisterBuffer, this,
                                     std::placeholders::_1),
          .process_event = std::bind(&MtkIPCServer::handleRequest, this,
                                     std::placeholders::_1)};
}

SharedLib::SharedLib(IPC_USER user, const char* name)
    : m_Handle(NULL),
      m_User(user),
      m_LibName((name == NULL) ? "UNKNOW" : name),
      m_GetInstance(NULL),
      m_DestroyInstance(NULL) {}

SharedLib::~SharedLib() {
  if (m_Handle != NULL) {
    dlclose(m_Handle);
    m_Handle = NULL;
  }
}

bool SharedLib::load() {
  bool ret = true;
  char* dlsymErr;

  m_Handle = dlopen(m_LibName.c_str(), RTLD_LAZY);
  if (!m_Handle) {
    IPC_LOGE("unable to load library: %s, err:%d", m_LibName.c_str(), errno);
    ret = false;
    goto Exit;
  }

  dlerror(); /* Clear any existing error */

  m_GetInstance = (FuncGetInstance)dlsym(m_Handle, "getInstance");
  dlsymErr = dlerror();
  if (dlsymErr || m_GetInstance == NULL) {
    IPC_LOGE("lib:%s, unable to load symbol, err:%s", m_LibName.c_str(),
             dlsymErr);
    ret = false;
    goto Exit;
  }

  m_DestroyInstance = (FuncDestroyInstance)dlsym(m_Handle, "destroyInstance");
  if (dlsymErr || m_DestroyInstance == NULL) {
    IPC_LOGE("lib:%s, unable to load symbol, err:%s", m_LibName.c_str(),
             dlsymErr);
    ret = false;
    goto Exit;
  }

Exit:
  if (ret == false && m_Handle != NULL) {
    dlclose(m_Handle);
    m_Handle = NULL;
  }

  return ret;
}

bool SharedLib::getInstance(const int32_t sensorOpenIndex,
                            const int32_t sensorOpenDev,
                            const uint64_t userId,
                            IIPCServerAdapterBase*& outInstance) {
  if (m_GetInstance == NULL)
    return false;

  outInstance = m_GetInstance(sensorOpenIndex, sensorOpenDev, userId);
  CheckError((outInstance == nullptr), false,
             "unable to get instance, user:%d, "
             "sensorIdx:%d, sensorDev:%d, userId:%llu",
             static_cast<uint32_t>(m_User), sensorOpenIndex, sensorOpenDev,
             userId);
  return true;
}

bool SharedLib::destroyInstance(const int32_t sensorIndex,
                                const int32_t sensorDev,
                                const uint64_t userId) {
  int32_t res = true;
  if (m_DestroyInstance == NULL)
    return false;

  res = m_DestroyInstance(sensorIndex, sensorDev, userId);
  CheckError((res < 0), false,
             "unable to destroy instance, user:%d, "
             "sensorIdx:%d, sensorDev:%d, userId:%llu",
             static_cast<uint32_t>(m_User), sensorIndex, sensorDev, userId);
  return true;
}

Worker::Worker(uint32_t sensorIdx,
               IPC_USER user,
               uint64_t userId,
               uint32_t group)
    : m_SensorIdx(sensorIdx), m_User(user), m_UserId(userId), m_Group(group) {}

template <typename F>
int32_t Worker::runTask(F func,
                        uint32_t cmd,
                        void* addr,
                        uint32_t size,
                        int32_t timeoutMs) {
  std::future_status status;
  std::future<int32_t> fut =
      std::async(std::launch::async, func, cmd, addr, size);

  status = fut.wait_for(std::chrono::milliseconds(timeoutMs));
  if (status == std::future_status::timeout) {
    IPC_LOGE(
        "SensorIdx[%d], user[%d], userId[%llu], group[%d], addr:0x%p, size:%d, "
        "timeout(%d)",
        m_SensorIdx, m_User, m_UserId, m_Group, addr, size, timeoutMs);
    return -1;
  }

  return 0;
}

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam
