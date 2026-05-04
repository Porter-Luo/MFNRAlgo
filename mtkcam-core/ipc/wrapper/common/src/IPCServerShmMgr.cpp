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
#define LOG_TAG "IPCServerShmMgr"

#include <IPCCommon.h>
#include <IPCServerShmMgr.h>
#include <common/include/Property.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <map>
#include <memory>

namespace NSCam {
namespace ipc {
namespace wrapper {

IPCServerShmMgr* IPCServerShmMgr::getInstance() {
  static IPCServerShmMgr shmMgr;
  shmMgr.init();

  return &shmMgr;
}

IPCServerShmMgr::IPCServerShmMgr()
    : m_bInited(false), m_iHandle(1), m_iSensorIdx(0), m_DbgLog(0) {}

void IPCServerShmMgr::init() {
  std::lock_guard<std::mutex> lock(m_Lock);

  GET_PROP(IPC_DEBUG_LOG_PROPERTY, m_DbgLog, 0);
  IPC_LOGD("m_DbgLog:%d", m_DbgLog);

  if (m_bInited) {
    return;
  }

  m_bInited = true;
}

int32_t IPCServerShmMgr::registerBuffer(int32_t fd,
                                        uint32_t size,
                                        int32_t* pInOutHandle) {
  int32_t ret = 0;

  std::lock_guard<std::mutex> lock(m_Lock);

  if (*pInOutHandle == 0) {
    // Chromium case, buffer handle is decide on the server side.

    const ShmMemInfo* pShmMemInfo = NULL;
    bool bFound = false;
    for (auto const& el : m_ShmInfoMap) {
      pShmMemInfo = &(el.second);
      if (fd == pShmMemInfo->mFd) {
        bFound = true;
        break;
      }
    }

    if (bFound == true) {
      IPC_LOGE("(fd, size) : (%d, %d) has been registered", fd, size);
      return -1;
    } else {
      void* addr = NULL;
      ShmMemInfo shmInfo;

      ret = mapShmMem(fd, size, &addr);
      if (ret == 0) {
        shmInfo.mAddr = addr;
        shmInfo.mFd = fd;
        shmInfo.mSize = size;
        shmInfo.mType = 0;
        shmInfo.mHandle = m_iHandle++;
        *pInOutHandle = shmInfo.mHandle;

        m_ShmInfoMap[shmInfo.mHandle] = shmInfo;

        IPC_LOGD_IF(m_DbgLog, "fd:%d, size:%u, addr:0x%p, shmInfo.mHandle:%d",
                    fd, size, addr, shmInfo.mHandle);

      } else {
        IPC_LOGE("mapShmMem() failed, ret:%d.", ret);
      }
    }

  } else {
    // Otherwise, the buffer handle is passed from the client side.

    if (m_ShmInfoMap.find(*pInOutHandle) != m_ShmInfoMap.end()) {
      IPC_LOGE("(fd, size) : (%d, %d) has been registered.", fd, size);
      return -1;
    } else {
      void* addr = NULL;
      ShmMemInfo shmInfo;

      ret = mapShmMem(fd, size, &addr);
      if (ret == 0) {
        shmInfo.mAddr = addr;
        shmInfo.mFd = fd;
        shmInfo.mSize = size;
        shmInfo.mHandle = *pInOutHandle;

        m_ShmInfoMap[shmInfo.mHandle] = shmInfo;

        IPC_LOGD_IF(m_DbgLog, "fd:%d, size:%u, addr:0x%p, shmInfo.mHandle:%d",
                    fd, size, addr, shmInfo.mHandle);

      } else {
        IPC_LOGE("mapShmMem() failed, ret:%d.", ret);
      }
    }
  }

  return ret;
}

int32_t IPCServerShmMgr::deregisterBuffer(int32_t handle) {
  int32_t ret = 0;

  std::lock_guard<std::mutex> lock(m_Lock);
  m_ShmInfoMap.erase(handle);
  IPC_LOGD_IF(m_DbgLog, "handle:%d, remain:%zu", handle, m_ShmInfoMap.size());

  return ret;
}

int32_t IPCServerShmMgr::mapShmMem(int32_t fd, int size, void** pAddr) {
  int32_t ret = 0;
  struct stat sb;
  off_t end_pos;
  size_t mmap_size;
  void* addr;

  *pAddr = nullptr;
  ret = fstat(fd, &sb);
  CheckError((ret == -1), -1, "[Sensor:%d] Failed to get buffer status",
             m_iSensorIdx);

  /* query size for dma buf fd */
  end_pos = lseek(fd, 0, SEEK_END);
  CheckError((end_pos < 0), -1,
             "[Sensor:%d] Failed to lseek fd:%d", m_iSensorIdx, fd);

  mmap_size = (size_t)(sb.st_size != 0 ? sb.st_size : end_pos);

  addr = mmap(0, mmap_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);

  CheckError((addr == reinterpret_cast<void*>(-1)), -1,
             "[Sensor:%d] Failed to map buffer", m_iSensorIdx);

  *pAddr = addr;

  return 0;
}

int32_t IPCServerShmMgr::getShmInfo(int32_t handle, ShmMemInfo& shmInfo) {
  std::lock_guard<std::mutex> lock(m_Lock);

  if (m_ShmInfoMap.find(handle) != m_ShmInfoMap.end()) {
    // no specified Shm Type found.
    shmInfo = m_ShmInfoMap[handle];
    return 0;
  } else {
    IPC_LOGE("[Sensor:%d] No specified shared memory found, handle:%d",
             m_iSensorIdx, handle);
    return -1;
  }
}

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam
