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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_SYNCQUEUE_H_
#define HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_SYNCQUEUE_H_

#include <chrono>
#include <memory>
#include <string>
#include <map>
#include <unordered_map>
#include <vector>
#include <set>
#include <deque>
#include <utility>

#include "hw/camsys/cam_coordinator/SyncHelper/type.h"
#include "hw/camsys/cam_coordinator/SyncHelper/FrameInfoContainer.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
class ISyncQueueCB {
 public:
  enum class Type {
    SyncDone,
    Drop,
    ChangeMaster,
  };

 public:
  ISyncQueueCB() = default;
  virtual ~ISyncQueueCB() {}

 public:
  virtual bool onEvent(ISyncQueueCB::Type type,
                       SyncDataUpdaterType const& updater_type,
                       SyncData const* data) = 0;
};
/******************************************************************************
 *
 ******************************************************************************/
class SyncQueue {
 public:
  explicit SyncQueue(int type);
  ~SyncQueue() {}

 public:
  bool setCallback(std::weak_ptr<ISyncQueueCB> pCb);
  // prepare syncElement for need sync frame
  auto createSyncElement(
    uint32_t const& frameNo,
    std::vector<uint32_t> const& syncList,
    IMetadata const& halMeta)
  -> bool;
  // update DropQueue
  auto updateDropQueueLocked(
    uint32_t const& frameNo,
    int32_t const& camId = -1)
  -> bool;
  // notifyDrop => notify wait if needed
  auto dropItemLocked(
    uint32_t const& frameNo,
    int32_t const& camId,
    bool bDropAll = false,
    bool bSkipDrop = false)
  -> bool;
  // when all cams are checked(or drop), notify frame done
  auto notifyFrameDone(uint32_t const& frameNo)
  -> bool;
  // for sync cam => check timestamp inversion & frame sync
  auto enque(
    std::string callerName,
    uint32_t const& frameNo,
    SyncResultInputParams const& input,
    SyncResultOutputParams* output)
  -> bool;
  // flush => notify wait & drop frames that contains camId in syncTarget
  auto flush(int32_t const& camId)
  -> void;
  // generate syncData for non-sync cam
  auto genSyncData(
    SyncData* syncData,
    SyncResultInputParams const& input,
    SyncResultOutputParams* output)
  -> bool;
  SyncDataUpdaterType getSyncDataUpdateType() const;
  // For suspend kick flow, if drop suspend master => trigger changeMaster flow
  auto hintChangeMasterProcess(
    uint32_t const& frameNo,
    uint32_t const& camId)
  -> bool;

 private:
  std::vector<int> getMWMasterSlaveList(IMetadata const& halMeta);
  std::shared_ptr<SyncElement> getSyncElement(int const& frameno);
  bool updateSyncElement(std::shared_ptr<SyncElement> const& syncElement,
                         SyncResultInputParams const& input,
                         SyncResultOutputParams* output);
  // update ArrivedSyncMap and return the size of target frameno
  auto updateArrivedSyncMap(
    int32_t const frameNo,
    int32_t const camId) -> int32_t;
  // Update DropQueue, if camId = -1 => drop whole frame
  auto updateDropQueue(
    uint32_t const& frameNo,
    int32_t const& camId = -1)
  -> bool;
  // Master Cam notifyDrop => drop frame and notify wait
  auto dropItem(uint32_t const& frameNo)
  -> bool;
  // Slave Cam notifyDrop => notify wait if all arrived
  auto dropItem(
    uint32_t const& frameNo,
    uint32_t const& camId,
    bool const& bChangeMaster = false)
  -> bool;
  // when all needSync cam arrived, remove frameNo
  auto removeItem(uint32_t const& frameNo)
  -> void;
  // check if camId in frameNo need drop
  auto isNeedDrop(
    uint32_t const& frameNo,
    uint32_t const& camId)
  -> bool;

 private:
  int32_t mType = SyncDataUpdaterType::E_None;
  int32_t mLogLevel = 0;
  std::mutex mLock;
  std::mutex mDropLock;
  // <frame number, SyncElement>
  std::unordered_map<int32_t, std::shared_ptr<SyncElement> > mvQueue;
  // <frame number, sensorList> => sensorList: cam that need drop
  std::unordered_map<int32_t, std::set<uint32_t>> mDropQueue;
  // <frame num : arrived camId >
  std::deque< std::pair<int32_t, std::set<int32_t>>> mArrivedSyncMap;
  //
  std::weak_ptr<ISyncQueueCB> mpCb;
  // frames that need to change master (due to SUSPEND master cam drop)
  std::vector<int32_t> mNeedChangeMasterList;
};
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_SYNCQUEUE_H_
