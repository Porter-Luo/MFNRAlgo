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
#ifndef IPC_WRAPPER_COMMON_INC_IPCCLIENTSHMMGR_H_
#define IPC_WRAPPER_COMMON_INC_IPCCLIENTSHMMGR_H_

#include <IIPCClient.h>
#include <IPCCommon.h>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {
namespace wrapper {

class IPCClientShmMgr {
 public:
  struct Identifier {
    IPC_USER user;
    uint32_t sensorIdx;
    uint64_t userId;

    Identifier() : user(IPC_USER_UNKNOWN), sensorIdx(0), userId(0) {}

    Identifier(IPC_USER u, uint32_t s, uint64_t uid = 0)
        : user(u), sensorIdx(s), userId(uid) {}
  };

  static IPCClientShmMgr* getInstance();
  IPCClientShmMgr();

  int32_t allocateAllShmMems(IPC_USER user,
                             uint32_t sensorIdx,
                             ShmMemAlloc shmMems[],
                             uint32_t size);
  int32_t allocateAllShmMems(Identifier id,
                             ShmMemAlloc shmMems[],
                             uint32_t size);
  int32_t allocateShmMem(IPC_USER user,
                         uint32_t sensorIdx,
                         ShmMemAlloc& shmMem);
  int32_t allocateShmMem(Identifier id, ShmMemAlloc& shmMem);
  int32_t registerShmMem(IPC_USER user,
                         uint32_t sensorIdx,
                         IPC_SHM_TYPE shmMemType,
                         std::string name,
                         int32_t fd,
                         uint32_t size,
                         void* addr,
                         ShmMemInfo& outShmMemInfo);
  int32_t registerShmMem(Identifier id,
                         IPC_SHM_TYPE shmMemType,
                         std::string name,
                         int32_t fd,
                         uint32_t size,
                         void* addr,
                         ShmMemInfo& outShmMemInfo);
  int32_t registerShmMem(IPC_USER user,
                         uint32_t sensorIdx,
                         std::vector<ShmMemInfo> vecShmReg);
  int32_t registerShmMem(Identifier id, std::vector<ShmMemInfo> vecShmReg);
  int32_t releaseShmMem(IPC_USER user,
                        uint32_t sensorIdx,
                        ShmMemAlloc shmMems[],
                        uint32_t size);
  int32_t releaseShmMem(Identifier id, ShmMemAlloc shmMems[], uint32_t size);
  int32_t releaseShmMem(IPC_USER user,
                        uint32_t sensorIdx,
                        IPC_SHM_TYPE type,
                        bool bReleaseBuf = true,
                        int32_t fd = -1);
  int32_t releaseShmMem(Identifier id,
                        IPC_SHM_TYPE type,
                        bool bReleaseBuf = true,
                        int32_t fd = -1);
  int32_t releaseShmMem(Identifier id,
                        std::vector<IPC_SHM_TYPE> typeVec,
                        bool bReleaseBuf);
  int32_t releaseAllShmMems();
  int32_t getShmInfo(ShmMemInfo& outShmInfo,
                     IPC_USER user,
                     uint32_t sensorIdx,
                     IPC_SHM_TYPE shmType,
                     int32_t fd = -1);
  int32_t getShmInfo(ShmMemInfo& outShmInfo,
                     Identifier id,
                     IPC_SHM_TYPE shmType,
                     int32_t fd = -1);
  int32_t getShmInfo(std::vector<ShmMemInfo>& vecOutShmInfo,
                     Identifier id,
                     IPC_SHM_TYPE shmType);

 protected:
  struct ShmMemMapKey {
    IPC_USER user;
    uint32_t sensorIdx;
    uint64_t userId;
    IPC_SHM_TYPE shmType;

    ShmMemMapKey(IPC_USER u, uint32_t s, IPC_SHM_TYPE t)
        : user(u), sensorIdx(s), userId(0), shmType(t) {}

    ShmMemMapKey(IPC_USER u, uint32_t s, uint64_t uid, IPC_SHM_TYPE t)
        : user(u), sensorIdx(s), userId(uid), shmType(t) {}

    bool operator==(const ShmMemMapKey& k) const {
      return (user == k.user) && (sensorIdx == k.sensorIdx) &&
             (userId == k.userId) && (shmType == k.shmType);
    }

    bool operator<(const ShmMemMapKey& k) const {
      return (user < k.user) || (user == k.user && sensorIdx < k.sensorIdx) ||
             (user == k.user && sensorIdx == k.sensorIdx &&
              userId < k.userId) ||
             (user == k.user && sensorIdx == k.sensorIdx &&
              userId == k.userId && shmType < k.shmType);
    }
  };

  int32_t init();
  int32_t allocateShmMem(uint32_t sensorIdx,
                         std::string const& name,
                         int32_t size,
                         int32_t* handle,
                         void** addr);
  int32_t releaseShmMem(int32_t size, int32_t fd, void* addr);

  using ShmMemGroupMap = std::map<int32_t, ShmMemInfo>; /* <FD, ShmMemInfo> */
  using ShmMemMapType = std::map<ShmMemMapKey, ShmMemGroupMap>;

  bool m_bInited;
  std::mutex m_Lock;
  int32_t m_iHandle; /* All sensor devices share the same handle count */
  ShmMemMapType m_ShmInfoMap;
  IIPCClient* m_pIPCClient;

  int32_t m_DbgLog;
};

}  // namespace wrapper
}  // namespace ipc
}  // namespace NSCam

#endif  // IPC_WRAPPER_COMMON_INC_IPCCLIENTSHMMGR_H_
