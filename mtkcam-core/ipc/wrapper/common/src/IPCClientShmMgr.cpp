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
#define LOG_TAG "IPCClientShmMgr"

#include <IIPCClient.h>
#include <IPCClientFactory.h>
#include <IPCClientShmMgr.h>
#include <IPCLog.h>
#include <common/include/Property.h>
// #include <cutils/ashmem.h>
#include <fcntl.h>
#include <mtkcam-interfaces/utils/sys/SharedMemory.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <memory>
#include <string>
#include <vector>

namespace NSCam {
namespace ipc {
namespace wrapper {

IPCClientShmMgr* IPCClientShmMgr::getInstance() {
  static IPCClientShmMgr shmMgr;
  shmMgr.init();

  return &shmMgr;
}

IPCClientShmMgr::IPCClientShmMgr()
    : m_bInited(false), m_iHandle(1), m_pIPCClient(NULL), m_DbgLog(0) {}

int32_t IPCClientShmMgr::init() {
  std::lock_guard<std::mutex> lock(m_Lock);

  GET_PROP(IPC_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  IPC_LOGD("m_DbgLog:%d", m_DbgLog);

  if (m_bInited) {
    return 0;
  }

  m_pIPCClient = IPCClientFactory::getInstance(IPC_PLATFORM_TYPE_MTK);
  if (m_pIPCClient == NULL) {
    IPC_LOGE("Unable to get Mtk IPCClient");
    return -1;
  }

  m_bInited = true;

  return 0;
}

int32_t IPCClientShmMgr::allocateAllShmMems(IPC_USER user,
                                            uint32_t sensorIdx,
                                            ShmMemAlloc shmMems[],
                                            uint32_t size) {
  Identifier id(user, sensorIdx, 0);
  return allocateAllShmMems(id, shmMems, size);
}

int32_t IPCClientShmMgr::allocateAllShmMems(Identifier id,
                                            ShmMemAlloc shmMems[],
                                            uint32_t size) {
  int32_t res = 0;
  IIPCClient* pIPCClient;

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_pIPCClient == NULL) {
    IPC_LOGE("no Mtk IPCClient");
    return -1;
  }

  IPC_LOGD_IF(m_DbgLog,
              "[User:%d, sensorIdx:%u, UserId:%llu] vec size:%u, "
              "1st handle:%d",
              id.user, id.sensorIdx, id.userId, size, m_iHandle);

  for (uint32_t i = 0; i < size; i++) {
    int32_t fd;
    void* addr;
    ShmMemInfo shmInfo;
    ShmMemAlloc* pShmMem = NULL;
    ShmMemGroupMap shmGroup;

    pShmMem = &shmMems[i];

    res =
        allocateShmMem(id.sensorIdx, pShmMem->name, pShmMem->size, &fd, &addr);
    if (res != 0) {
      IPC_LOGE(
          "[User:%d, Sensor:%u, UserId:%llu] "
          "Unable to allocate shared memory for %s, size:%u",
          id.user, id.sensorIdx, id.userId, pShmMem->name.c_str(),
          pShmMem->size);
      return res;
    }

    shmInfo.mAddr = addr;
    shmInfo.mFd = fd;
    shmInfo.mHandle = m_iHandle++;
    shmInfo.mName = pShmMem->name;
    shmInfo.mSize = pShmMem->size;

    IPC_LOGD_IF(m_DbgLog,
                "[User:%d, Sensor:%u, UserId:%llu] type:%d, addr:0x%p, fd:%d, "
                "handle:%d, name:%s, size:%d",
                id.user, id.sensorIdx, id.userId, pShmMem->shmMemType,
                shmInfo.mAddr, shmInfo.mFd, shmInfo.mHandle,
                shmInfo.mName.c_str(), shmInfo.mSize);

#ifndef SHM_TEST
    IPC_LOGD_IF(m_DbgLog, "[User:%d, Sensor:%u] calling to IPC client", id.user,
                id.sensorIdx);
    res = m_pIPCClient->registerBuffer(shmInfo);
    if (res != 0) {
      IPC_LOGE(
          "[User:%d, Sensor:%u] Unable to register shared memories, name:%s",
          id.user, id.sensorIdx, pShmMem->name.c_str());
      return res;
    }
#endif

    shmGroup[fd] = shmInfo;
    ShmMemMapKey key(id.user, id.sensorIdx, id.userId, pShmMem->shmMemType);
    m_ShmInfoMap[key] = shmGroup;
  }

  return res;
}

int32_t IPCClientShmMgr::allocateShmMem(IPC_USER user,
                                        uint32_t sensorIdx,
                                        ShmMemAlloc& shmMem) {
  Identifier id(user, sensorIdx, 0);
  return allocateShmMem(id, shmMem);
}

int32_t IPCClientShmMgr::allocateShmMem(Identifier id, ShmMemAlloc& shmMem) {
  int32_t res = 0;
  IIPCClient* pIPCClient;
  int32_t fd;
  void* addr;
  ShmMemInfo shmInfo;
  ShmMemAlloc* pShmMem = NULL;
  ShmMemGroupMap shmGroup;

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_pIPCClient == NULL) {
    IPC_LOGE("no Mtk IPCClient");
    return -1;
  }

  IPC_LOGD_IF(m_DbgLog,
              "[User:%d, Sensor:%u, UserId:%llu] shmMemType:%d, "
              "name:%s, size:%d, handle:%d",
              id.user, id.sensorIdx, id.userId, shmMem.shmMemType,
              shmMem.name.c_str(), shmMem.size, m_iHandle);

  pShmMem = &shmMem;

  res = allocateShmMem(id.sensorIdx, pShmMem->name, pShmMem->size, &fd, &addr);
  if (res != 0) {
    IPC_LOGE(
        "[User:%d, Sensor:%u, UserId:%llu] "
        "Unable to allocate shared memory for %s, size:%u",
        id.user, id.sensorIdx, id.userId, pShmMem->name.c_str(), pShmMem->size);
    return res;
  }

  shmInfo.mAddr = addr;
  shmInfo.mFd = fd;
  shmInfo.mHandle = m_iHandle++;
  shmInfo.mName = pShmMem->name;
  shmInfo.mSize = pShmMem->size;

#ifndef SHM_TEST
  res = m_pIPCClient->registerBuffer(shmInfo);
  if (res != 0) {
    IPC_LOGE(
        "[User:%d, Sensor:%u] Unable to register shared memories, type: %d",
        id.user, id.sensorIdx, pShmMem->shmMemType);
    return res;
  }
#endif

  shmGroup[fd] = shmInfo;
  ShmMemMapKey key(id.user, id.sensorIdx, id.userId, pShmMem->shmMemType);
  m_ShmInfoMap[key] = shmGroup;

  return res;
}

int32_t IPCClientShmMgr::registerShmMem(IPC_USER user,
                                        uint32_t sensorIdx,
                                        IPC_SHM_TYPE shmMemType,
                                        std::string name,
                                        int32_t fd,
                                        uint32_t size,
                                        void* addr,
                                        ShmMemInfo& outShmMemInfo) {
  Identifier id(user, sensorIdx, 0);
  return registerShmMem(id, shmMemType, name, fd, size, addr, outShmMemInfo);
}

int32_t IPCClientShmMgr::registerShmMem(Identifier id,
                                        IPC_SHM_TYPE shmMemType,
                                        std::string name,
                                        int32_t fd,
                                        uint32_t size,
                                        void* addr,
                                        ShmMemInfo& outShmMemInfo) {
  int32_t res = 0;

  std::lock_guard<std::mutex> lock(m_Lock);

  outShmMemInfo.mAddr = addr;
  outShmMemInfo.mFd = fd;
  outShmMemInfo.mHandle = m_iHandle++;
  outShmMemInfo.mName = name;
  outShmMemInfo.mSize = size;

#ifndef SHM_TEST
  res = m_pIPCClient->registerBuffer(outShmMemInfo);
  if (res != 0) {
    IPC_LOGE(
        "[User:%d, Sensor:%d, UserId:%llu] Unable to register shared memories, "
        "type: %d",
        id.user, id.sensorIdx, id.userId, shmMemType);
    return res;
  }
#endif

  ShmMemMapKey key(id.user, id.sensorIdx, id.userId, shmMemType);

  if (m_ShmInfoMap.find(key) != m_ShmInfoMap.end()) {
    ShmMemGroupMap& shmGroup = (ShmMemGroupMap&)m_ShmInfoMap[key];
    shmGroup[fd] = outShmMemInfo;
  } else {
    ShmMemGroupMap shmGroup;
    shmGroup[fd] = outShmMemInfo;
    m_ShmInfoMap[key] = shmGroup;
  }

  IPC_LOGD_IF(m_DbgLog,
              "[User:%d, Sensor:%d, UserId:%llu] shmMemType:%d, name:%s, "
              "fd:%d, size:%d, addr:0x%p, handle:%d",
              id.user, id.sensorIdx, id.userId, shmMemType, name.c_str(), fd,
              size, addr, outShmMemInfo.mHandle);

  return 0;
}

int32_t IPCClientShmMgr::registerShmMem(IPC_USER user,
                                        uint32_t sensorIdx,
                                        std::vector<ShmMemInfo> vecShmReg) {
  Identifier id(user, sensorIdx, 0);
  return registerShmMem(id, vecShmReg);
}

int32_t IPCClientShmMgr::registerShmMem(Identifier id,
                                        std::vector<ShmMemInfo> vecShmReg) {
  int32_t res = 0;
  ShmMemInfo shmMemInfo;
  std::vector<ShmMemInfo> vecShm;

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD_IF(m_DbgLog,
              "[User:%d, Sensor:%d, UserId:%llu] register shm, size:%zu",
              id.user, id.sensorIdx, id.userId, vecShmReg.size());

  for (auto& e : vecShmReg) {
    vecShm.emplace_back(e.mName, e.mType, e.mSize, e.mFd, e.mAddr, m_iHandle++);
  }

#ifndef SHM_TEST
  res = m_pIPCClient->registerBuffer(vecShm);
  if (res != 0) {
    IPC_LOGE(
        "[User:%d, Sensor:%d, UserId:%llu] Unable to register shared memories",
        id.user, id.sensorIdx, id.userId);
    return res;
  }
#endif

  for (auto& e : vecShm) {
    ShmMemMapKey key(id.user, id.sensorIdx, id.userId, e.mType);

    if (m_ShmInfoMap.find(key) != m_ShmInfoMap.end()) {
      ShmMemGroupMap& shmGroup = (ShmMemGroupMap&)m_ShmInfoMap[key];
      shmGroup[e.mFd] = e;
    } else {
      ShmMemGroupMap shmGroup;
      shmGroup[e.mFd] = e;
      m_ShmInfoMap[key] = shmGroup;
    }

    IPC_LOGD_IF(m_DbgLog,
                "[User:%d, Sensor:%d, UserId:%llu] shmMemType:%d, name:%s, "
                "fd:%d, size:%d, addr:0x%p, handle:%d",
                id.user, id.sensorIdx, id.userId, e.mType, e.mName.c_str(),
                e.mFd, e.mSize, e.mAddr, e.mHandle);
  }

  return 0;
}

int32_t IPCClientShmMgr::releaseAllShmMems() {
  int res = 0;
  std::vector<ShmMemInfo> shmMemVec;

  std::lock_guard<std::mutex> lock(m_Lock);

  IPC_LOGD("Release all registered shared memories.");

  if (m_pIPCClient == NULL) {
    IPC_LOGE("no Mtk IPCClient");
    return -1;
  }

  // De-register all shared memories on server.
  for (const auto e : m_ShmInfoMap) {
    ShmMemGroupMap& shmGroup = (ShmMemGroupMap&)e.second;
    for (const auto s : shmGroup) {
      ShmMemInfo& shmInfo = (ShmMemInfo&)s.second;
      shmMemVec.push_back(shmInfo);
    }
  }
#ifndef SHM_TEST
  res = m_pIPCClient->deregisterBuffers(shmMemVec);
  if (res != 0) {
    IPC_LOGE("unable to deregister buffers from mtk IPC Client");
  }
#endif

  // Release all shared memories on this side (client).
  for (const auto e : m_ShmInfoMap) {
    uint32_t sensorIdx = ((ShmMemMapKey)e.first).sensorIdx;
    ShmMemGroupMap& shmGroup = (ShmMemGroupMap&)e.second;
    for (const auto s : shmGroup) {
      ShmMemInfo& shmInfo = (ShmMemInfo&)s.second;
      releaseShmMem(shmInfo.mSize, shmInfo.mFd, shmInfo.mAddr);
    }
    shmGroup.clear();
  }
  m_ShmInfoMap.clear();

  return res;
}

int32_t IPCClientShmMgr::releaseShmMem(IPC_USER user,
                                       uint32_t sensorIdx,
                                       ShmMemAlloc shmMems[],
                                       uint32_t size) {
  Identifier id(user, sensorIdx, 0);
  return releaseShmMem(id, shmMems, size);
}

int32_t IPCClientShmMgr::releaseShmMem(Identifier id,
                                       ShmMemAlloc shmMems[],
                                       uint32_t size) {
  int res = 0;
  std::vector<ShmMemInfo> shmMemVec;

  if (m_pIPCClient == NULL) {
    IPC_LOGE("no Mtk IPCClient");
    return -1;
  }

  IPC_LOGD_IF(m_DbgLog, "[User:%d, Sensor:%u, UserId:%llu], vec size:%u",
              id.user, id.sensorIdx, id.userId, size);

  for (uint32_t i = 0; i < size; i++) {
    IPC_SHM_TYPE shmMemType = shmMems[i].shmMemType;
    res = releaseShmMem(id, shmMemType, true);
    if (res != 0) {
      IPC_LOGE("Error, unable to release shared memory on client side, type:%d",
               shmMemType);
    }

    // Delete from shm table.
    ShmMemMapKey key(id.user, id.sensorIdx, id.userId, shmMemType);
    m_ShmInfoMap.erase(key);
  }

  return res;
}

int32_t IPCClientShmMgr::releaseShmMem(IPC_USER user,
                                       uint32_t sensorIdx,
                                       IPC_SHM_TYPE type,
                                       bool bReleaseBuf,
                                       int32_t fd) {
  Identifier id(user, sensorIdx, 0);
  return releaseShmMem(id, type, bReleaseBuf, fd);
}

int32_t IPCClientShmMgr::releaseShmMem(Identifier id,
                                       IPC_SHM_TYPE type,
                                       bool bReleaseBuf,
                                       int32_t fd) {
  int res = 0;
  bool bShmExist = false;
  std::vector<ShmMemInfo> shmMemVec;
  ShmMemInfo shmInfo;

  if (m_pIPCClient == NULL) {
    IPC_LOGE("no Mtk IPCClient");
    return -1;
  }

  IPC_LOGD_IF(
      m_DbgLog,
      "[User:%d, Sensor:%u, UserId:%llu] type:%d, bReleaseBuf:%d, fd:%d",
      id.user, id.sensorIdx, id.userId, type, bReleaseBuf, fd);

  if (fd == -1) {
    res = getShmInfo(shmMemVec, id, type);
    if (res != 0) {
      // IPC_LOGE("Shm not exist. sensorIdx:%d, type:%d", sensorIdx, type);
      return 0;
    }
  } else {
    res = getShmInfo(shmInfo, id.user, id.sensorIdx, type, fd);
    if (res != 0) {
      // IPC_LOGE("Shm not exist. sensorIdx:%d, type:%d", sensorIdx, type);
      return 0;
    }
    shmMemVec.push_back(shmInfo);
  }

  std::lock_guard<std::mutex> lock(m_Lock);

#ifndef SHM_TEST
  res = m_pIPCClient->deregisterBuffers(shmMemVec);
  if (res != 0) {
    IPC_LOGE("unable to deregister buffers from mtk IPC Client");
  }
#endif

  if (bReleaseBuf) {
    for (auto const& e : shmMemVec) {
      releaseShmMem(e.mSize, e.mFd, e.mAddr);
    }
  }

  // Delete from shm table.
  ShmMemMapKey key(id.user, id.sensorIdx, id.userId, type);
  if (fd == -1) {
    m_ShmInfoMap.erase(key);
  } else {
    ShmMemGroupMap shmGroup = m_ShmInfoMap[key];
    shmGroup.erase(fd);
    m_ShmInfoMap[key] = shmGroup;
  }

  return res;
}

int32_t IPCClientShmMgr::releaseShmMem(Identifier id,
                                       std::vector<IPC_SHM_TYPE> typeVec,
                                       bool bReleaseBuf) {
  int res = 0;
  bool bShmExist = false;
  std::vector<ShmMemInfo> shmMemVec;
  std::vector<ShmMemInfo> tmpVec;
  ShmMemInfo shmInfo;

  if (m_pIPCClient == NULL) {
    IPC_LOGE("no Mtk IPCClient");
    return -1;
  }

  IPC_LOGD_IF(m_DbgLog,
              "[User:%d, Sensor:%u, UserId:%llu] typeSize:%zu, bReleaseBuf:%d",
              id.user, id.sensorIdx, id.userId, typeVec.size(), bReleaseBuf);

  for (const IPC_SHM_TYPE& type : typeVec) {
    res = getShmInfo(tmpVec, id, type);
    if (res != 0) {
      continue;
    }
    shmMemVec.insert(shmMemVec.end(), tmpVec.begin(), tmpVec.end());
  }

  if (shmMemVec.size() == 0) {
    // No buffer to release.
    return 0;
  }

  std::lock_guard<std::mutex> lock(m_Lock);

#ifndef SHM_TEST
  res = m_pIPCClient->deregisterBuffers(shmMemVec);
  if (res != 0) {
    IPC_LOGE("unable to deregister buffers from mtk IPC Client");
  }
#endif

  if (bReleaseBuf) {
    for (auto const& e : shmMemVec) {
      releaseShmMem(e.mSize, e.mFd, e.mAddr);
    }
  }

  // Delete from shm table.
  for (const IPC_SHM_TYPE& type : typeVec) {
    ShmMemMapKey key(id.user, id.sensorIdx, id.userId, type);
    m_ShmInfoMap.erase(key);
  }

  return res;
}

int32_t IPCClientShmMgr::getShmInfo(ShmMemInfo& outShmInfo,
                                    IPC_USER user,
                                    uint32_t sensorIdx,
                                    IPC_SHM_TYPE shmType,
                                    int32_t fd) {
  Identifier id(user, sensorIdx, 0);
  return getShmInfo(outShmInfo, id, shmType, fd);
}

int32_t IPCClientShmMgr::getShmInfo(ShmMemInfo& outShmInfo,
                                    Identifier id,
                                    IPC_SHM_TYPE shmType,
                                    int32_t fd) {
  ShmMemMapKey key(id.user, id.sensorIdx, id.userId, shmType);

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_ShmInfoMap.find(key) != m_ShmInfoMap.end()) {
    ShmMemGroupMap& shmGroup = m_ShmInfoMap[key];

    if (shmGroup.size() == 0) {
      // IPC_LOGE("[Sensor:%d] a. no shared memory found, type:%d, fd:%d",
      //        sensorIdx, (int32_t) shmType, fd);
      return -1;
    }

    IPC_LOGD_IF(m_DbgLog > 1,
                "[User:%d, Sensor:%d, UserId:%llu] shmType:%d, fd:%d, size:%zu",
                id.user, id.sensorIdx, id.userId, shmType, fd, shmGroup.size());

    if (fd == -1) {
      // No fd specified. Get the first ShmMemInfo
      outShmInfo = shmGroup.begin()->second;
      IPC_LOGD_IF(m_DbgLog > 1,
                  "found, fd:%d, addr:0x%p, handle:%d, size:%d, name:%s",
                  outShmInfo.mFd, outShmInfo.mAddr, outShmInfo.mHandle,
                  outShmInfo.mSize, outShmInfo.mName.c_str());
    } else {
      if (shmGroup.find(fd) != shmGroup.end()) {
        outShmInfo = shmGroup[fd];
      } else {
        // IPC_LOGE("[Sensor:%d] b. no shared memory found, type:%d, fd:%d",
        //        id.sensorIdx, (int32_t) shmType, fd);
        return -1;
      }
    }
  } else {
    // IPC_LOGE("[Sensor:%d] c. no shared memory found, type:%d, fd:%d",
    //        id.sensorIdx, (int32_t) shmType, fd);
    return -1;
  }

  return 0;
}

int32_t IPCClientShmMgr::getShmInfo(std::vector<ShmMemInfo>& vecOutShmInfo,
                                    Identifier id,
                                    IPC_SHM_TYPE shmType) {
  ShmMemMapKey key(id.user, id.sensorIdx, id.userId, shmType);

  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_ShmInfoMap.find(key) != m_ShmInfoMap.end()) {
    ShmMemGroupMap& shmGroup = m_ShmInfoMap[key];

    if (shmGroup.size() == 0) {
      // IPC_LOGE("[Sensor:%d] a. no shared memory found, type:%d, fd:%d",
      //        sensorIdx, (int32_t) shmType, fd);
      return -1;
    }

    IPC_LOGD_IF(m_DbgLog > 1,
                "[User:%d, Sensor:%d, UserId:%llu] shmType:%d, size:%zu",
                id.user, id.sensorIdx, id.userId, shmType, shmGroup.size());

    vecOutShmInfo.clear();
    for (auto const& e : shmGroup) {
      vecOutShmInfo.push_back(e.second);
    }
  } else {
    // IPC_LOGE("[Sensor:%d] c. no shared memory found, type:%d, fd:%d",
    //        id.sensorIdx, (int32_t) shmType, fd);
    return -1;
  }

  return 0;
}

// private
int32_t IPCClientShmMgr::allocateShmMem(uint32_t sensorIdx,
                                        std::string const& name,
                                        int size,
                                        int32_t* fd,
                                        void** addr) {
  int ret = 0;

  IPC_LOGD_IF(m_DbgLog, "sensorIdx:%u, name:%s, size:%d", sensorIdx,
              name.c_str(), size);

  *fd = -1;
  *addr = nullptr;
  int shmFd = -1;
  void* shmAddr = nullptr;
  const char* shmName;

  shmName = name.c_str();
  if (shmName == nullptr) {
    shmName = "Unknown";
  }
  NSCam::utils::sys::FileDescriptor fileDesc =
      NSCam::utils::sys::SharedMemory::allocate(shmName, size);
  if (!fileDesc.valid()) {
    IPC_LOGE(
        "[Sensor:%d] unable to allocate shared memory via IPC SharedMemory",
        sensorIdx);
    return -1;
  }

  shmFd = fileDesc.dup();
  if (shmFd < 0) {
    IPC_LOGE("[Sensor:%d] call dup fail", sensorIdx);
    return -1;
  }

  shmAddr = mmap(0, size, PROT_WRITE, MAP_SHARED, shmFd, 0);
  if (shmAddr == MAP_FAILED) {
    IPC_LOGE("[Sensor:%d] call mmap fail, fd:%d", sensorIdx, shmFd);
    close(shmFd);
    return -1;
  }

  *fd = shmFd;
  *addr = shmAddr;

  return 0;
}

// private
int32_t IPCClientShmMgr::releaseShmMem(int size, int32_t fd, void* addr) {
  munmap(addr, size);
  close(fd);

  return 0;
}

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam
