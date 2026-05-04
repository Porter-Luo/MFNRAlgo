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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#define LOG_TAG "MtkCam/SyncQueue"
//
#include "hw/camsys/cam_coordinator/SyncHelper/SyncQueue.h"
#include <assert.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <algorithm>
#include <memory>
#include <string>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
SyncQueue::SyncQueue(int type) : mType(type) {
  MY_LOGD("2020/01/14 - create type (%d)", mType);
}
/******************************************************************************
 *
 ******************************************************************************/
bool SyncQueue::setCallback(std::weak_ptr<ISyncQueueCB> pCb) {
  if (auto p = pCb.lock()) {
    mpCb = pCb;
  } else {
    MY_LOGE("set callback fail");
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::hintChangeMasterProcess(
    uint32_t const& frameNo,
    uint32_t const& camId) -> bool {
  std::lock_guard<std::mutex> lk(mLock);
  auto isLastItem = dropItem(frameNo, camId, true);
  if (isLastItem) {
    MY_LOGD("frame(%u): Change master cam process done", frameNo);
  } else {
    MY_LOGD("Slave cam not arrived yet, add frame(%u) to List", frameNo);
    mNeedChangeMasterList.push_back(frameNo);
  }
  return isLastItem;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::updateArrivedSyncMap(
    int32_t  const frameNo,
    int32_t const camId) -> int32_t {
  const int mArrivedSyncMapThreshold = 20;
  auto addFrameAndGetSize = [&]() {
    int32_t arrivedNum = 1;
    for (auto it = mArrivedSyncMap.rbegin(); it != mArrivedSyncMap.rend();
         ++it) {
      if (it->first == frameNo) {
        it->second.insert(camId);
        arrivedNum = it->second.size();
        return arrivedNum;
      }
    }
    mArrivedSyncMap.push_back({frameNo, {camId}});
    return arrivedNum;
  };
  auto removeFirstArrivedItem = [&]() {
    auto iter = mArrivedSyncMap.begin();
    MY_LOGD("Remove frame: %d in mArrivedSyncMap", iter->first);
    auto pSyncElement = getSyncElement(iter->first);
    CAM_ULOGM_ASSERT(pSyncElement == nullptr, "SyncElement should be NULL");
    mArrivedSyncMap.erase(iter);
  };
  // remove the first item when achieves threshold
  if (mArrivedSyncMap.size() >= mArrivedSyncMapThreshold) {
    removeFirstArrivedItem();
  }
  // update map and get the size
  auto setSize = addFrameAndGetSize();
  return setSize;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::notifyFrameDone(uint32_t const& frameNo) -> bool {
  // process done, remove items from mvQueue & mDropQueue
  removeItem(frameNo);
  MY_LOGD_IF(mLogLevel, "Frame(%u) is completed, remove from Queue", frameNo);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::enque(
    std::string callerName,
    uint32_t const& frameNo,
    SyncResultInputParams const& input,
    SyncResultOutputParams* output) -> bool {
  std::unique_lock<std::mutex> _lk(mLock);
  auto getSyncQueueType = [this](uint32_t const& frameNo) {
    // check if need change master
    auto iter = std::find(mNeedChangeMasterList.begin(),
                          mNeedChangeMasterList.end(), frameNo);
    if (iter != mNeedChangeMasterList.end()) {
      mNeedChangeMasterList.erase(iter);
      return ISyncQueueCB::Type::ChangeMaster;
    }
    return ISyncQueueCB::Type::SyncDone;
  };
  // update arrived frame record
  auto arrivedNum = updateArrivedSyncMap(frameNo, input.CamId);
  std::shared_ptr<SyncElement> pSyncElement = getSyncElement(frameNo);
  if (pSyncElement == nullptr) {
    CAM_ULOGM_ASSERT(false, "getSyncElement fail");
  }
  // check if need drop
  if (isNeedDrop(frameNo, input.CamId)) {
    if (pSyncElement->mSyncData.mSyncTarget.size() == arrivedNum) {
      if (auto p = mpCb.lock(); pSyncElement->needWait) {
        std::unique_lock<std::mutex> condition_lk(pSyncElement->mConditionLock);
        auto syncQueueType = getSyncQueueType(frameNo);
        auto errorCode = p->onEvent(syncQueueType,
                    (SyncDataUpdaterType)mType,
                    &pSyncElement->mSyncData);
        // When errorCode = false => need drop frame (all cams)
        if (!errorCode) {
          updateDropQueue(frameNo);
        }
        MY_LOGD("[%s][f%d] CamId = %d notify",
                callerName.c_str(), frameNo, input.CamId);
        pSyncElement->needWait = false;
        pSyncElement->mCV.notify_all();
        MY_LOGD("[%s][f%d] CamId = %d unlock & drop",
                callerName.c_str(), frameNo, input.CamId);
      }
    }
    return false;
  }
  // update SyncElement after drop check to avoid metadata release issue
  updateSyncElement(pSyncElement, input, output);
  // wait & check sync
  bool errorCode = true;
  if (pSyncElement != nullptr) {
    auto iter_data =
        std::find(pSyncElement->mSyncData.mSyncTarget.begin(),
                  pSyncElement->mSyncData.mSyncTarget.end(), input.CamId);
    // camid is exist in sync target.
    if (iter_data != pSyncElement->mSyncData.mSyncTarget.end()) {
      if (pSyncElement->mSyncData.mSyncTarget.size() == arrivedNum) {
        // wait all done.
        if (auto p = mpCb.lock(); pSyncElement->needWait) {
          std::unique_lock<std::mutex> cond_lk(pSyncElement->mConditionLock);
          auto syncQueueType = getSyncQueueType(frameNo);
          errorCode = p->onEvent(syncQueueType,
                     (SyncDataUpdaterType)mType,
                     &pSyncElement->mSyncData);
          // When errorCode = false => need drop frame (all cams)
          // 1. Master Cam Need Drop (inversion)
          // 2. Slave Cam camsys driver has unexpected behaviors (no TS)
          // 3. Flush
          // ** Check the behavior of updater in case of performance issue.
          if (!errorCode) {
            updateDropQueue(frameNo);
          }
          MY_LOGD("[%s][f%d] CamId = %d notify", callerName.c_str(), frameNo,
                  input.CamId);
          pSyncElement->needWait = false;
          pSyncElement->mCV.notify_all();
          MY_LOGD("[%s][f%d] CamId = %d unlock", callerName.c_str(), frameNo,
                  input.CamId);
        }
      } else {
        if (mvQueue.count(frameNo) > 0 && pSyncElement->needWait) {
          std::unique_lock<std::mutex> cond_lk(pSyncElement->mConditionLock);
          // Cases do NOT need wait: (1) frame done(dropped) (2) camId dropped
          auto stopWaiting = [&, this] {
            return !pSyncElement->needWait || isNeedDrop(frameNo, input.CamId);
          };
          // unlock before wait
          MY_LOGD("[%s][f%d] CamId = %d wait(%d)+", callerName.c_str(), frameNo,
                  input.CamId, pSyncElement->needWait);
          _lk.unlock();
          // wait for all cams arrived (or dropped)
          do {
            pSyncElement->mCV.wait(cond_lk);
          } while (!stopWaiting());
          // lock after wait
          MY_LOGD("[%s][f%d] CamId = %d wait-", callerName.c_str(), frameNo,
                  input.CamId);
        } else {
          MY_LOGD("[%s][f%d] no need wait CamId = %d", callerName.c_str(),
                  frameNo, input.CamId);
        }
      }
    } else {
      // false trigger assert.
      CAM_ULOGM_ASSERT(false, "camid is NOT exist in sync target");
    }
  }
  // update status if CV wait is notified by Drop of MasterCam
  if (isNeedDrop(frameNo, input.CamId)) {
    errorCode = false;
  }
  return errorCode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::flush(int32_t const& camId) -> void {
  std::lock_guard<std::mutex> lk(mLock);
  auto hasTargetCamId = [](SyncData const& syncData, int32_t const& targetId) {
    for (auto const& id : syncData.mSyncTarget) {
      if (id == targetId) return true;
    }
    return false;
  };
  // if all cams arrived, drop by flush is redundant and causes timing issue
  auto isAllCamArrived = [](SyncData const& syncData) {
    return syncData.mSyncTarget.size() == syncData.mvInputParams.size();
  };
  for (auto& [frameNo, pSyncElement] : mvQueue) {
    if (pSyncElement != nullptr && !isAllCamArrived(pSyncElement->mSyncData) &&
        hasTargetCamId(pSyncElement->mSyncData, camId)) {
      MY_LOGD("CamId(%d): drop frame: %u", camId, frameNo);
      updateDropQueue(frameNo);
      // notify if other camIds are waiting & update status
      if (pSyncElement->needWait) {
        std::unique_lock<std::mutex> condition_lk(pSyncElement->mConditionLock);
        MY_LOGD("[f%d] notify", frameNo);
        pSyncElement->needWait = false;
        pSyncElement->mCV.notify_all();
        MY_LOGD("[f%d] unlock", frameNo);
      }
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::dropItemLocked(
    uint32_t const& frameNo,
    int32_t const& camId,
    bool bDropAll,
    bool bSkipDrop) -> bool {
  std::lock_guard<std::mutex> lk(mLock);
  // hint only, update dropQueue w/o dropItem
  if (bSkipDrop) {
    MY_LOGD("Update DropQueue only, skip dropItem");
    if (bDropAll) {
      updateDropQueue(frameNo);
    } else {
      updateDropQueue(frameNo, camId);
    }
    return false;
  }
  // normal case: update queue & dropItem
  if (bDropAll) {
    updateDropQueue(frameNo);
    return dropItem(frameNo);
  }
  updateDropQueue(frameNo, camId);
  return dropItem(frameNo, camId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::dropItem(uint32_t const& frameNo)  -> bool {
  auto pSyncElement = getSyncElement(frameNo);
  if (!!pSyncElement) {
    if (auto p = mpCb.lock(); pSyncElement->needWait) {
      std::unique_lock<std::mutex> condition_lk(pSyncElement->mConditionLock);
      p->onEvent(ISyncQueueCB::Type::Drop, (SyncDataUpdaterType)mType,
                 &pSyncElement->mSyncData);
      MY_LOGD("[f%d] notify", frameNo);
      pSyncElement->needWait = false;
      pSyncElement->mCV.notify_all();
      MY_LOGD("[f%d] unlock", frameNo);
    }
    return true;
  }
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::dropItem(
    uint32_t const& frameNo,
    uint32_t const& camId,
    bool const& bChangeMaster) -> bool {
  // update arrived frame record
  int32_t arrivedNum = updateArrivedSyncMap(frameNo, camId);
  auto pSyncElement = getSyncElement(frameNo);
  if (!!pSyncElement) {
    int32_t const syncTargetSize = pSyncElement->mSyncData.mSyncTarget.size();
    MY_LOGD("mSyncTarget.size(%d), mArrivedSyncMap.size(%d)",
            syncTargetSize, arrivedNum);
    // Check if the arrived item is last item
    if (pSyncElement->mSyncData.mSyncTarget.size() == arrivedNum) {
      if (auto p = mpCb.lock(); pSyncElement->needWait) {
        std::unique_lock<std::mutex> condition_lk(pSyncElement->mConditionLock);
        // change master if SUSPEND master is dropped
        auto syncQueueType = bChangeMaster ?
          ISyncQueueCB::Type::ChangeMaster : ISyncQueueCB::Type::SyncDone;
        auto errorCode = p->onEvent(syncQueueType,
                                    (SyncDataUpdaterType)mType,
                                    &pSyncElement->mSyncData);
        // When errorCode = false => need drop frame (all cams)
        if (!errorCode) {
          updateDropQueue(frameNo);
        }
        // notify waiting cam
        MY_LOGD("[f%d] notify", frameNo);
        pSyncElement->needWait = false;
        pSyncElement->mCV.notify_all();
        MY_LOGD("[f%d] unlock", frameNo);
      }
      return true;
    }
  }
  // if need change master, but slave cam (!bChangeMaster) is dropped => erase
  auto iter = std::find(mNeedChangeMasterList.begin(),
                        mNeedChangeMasterList.end(), frameNo);
  if (!bChangeMaster && iter != mNeedChangeMasterList.end()) {
    mNeedChangeMasterList.erase(iter);
  }
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::removeItem(
    uint32_t const& frameNo) -> void {
  // mvQueue
  {
    std::lock_guard<std::mutex> _lk(mLock);
    auto iter = mvQueue.find(frameNo);
    if (iter != mvQueue.end()) {
      MY_LOGD_IF(mLogLevel >= 3, "Remove frame(%u) from mvQueue", frameNo);
      mvQueue.erase(iter);
    }
  }
  // mDropQueue
  {
    std::lock_guard<std::mutex> _lk(mDropLock);
    auto iter = mDropQueue.find(frameNo);
    if (iter != mDropQueue.end()) {
      MY_LOGD_IF(mLogLevel >= 3, "Remove frame(%u) from mDropQueue", frameNo);
      mDropQueue.erase(iter);
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
SyncDataUpdaterType SyncQueue::getSyncDataUpdateType() const {
  return (SyncDataUpdaterType)mType;
}
/******************************************************************************
 *
 ******************************************************************************/
std::vector<int> SyncQueue::getMWMasterSlaveList(IMetadata const& halMeta) {
  std::vector<int> ret;
  // set MW master slave id
  auto entry = halMeta.entryFor(MTK_MULTI_CAM_SYNC2A_MASTER_SLAVE);
  if (!entry.isEmpty()) {
    for (MUINT i = 0; i < entry.count(); i++) {
      ret.push_back(entry.itemAt(i, Type2Type<MINT32>()));
    }
  }
  return ret;
}
/******************************************************************************
 *
 ******************************************************************************/
bool SyncQueue::updateSyncElement(
    std::shared_ptr<SyncElement> const& syncElement,
    SyncResultInputParams const& input,
    SyncResultOutputParams* output) {
  if (syncElement == nullptr) {
    MY_LOGE("[%d] syncElement is nullptr", input.frameNum);
    return false;
  }
  auto input_iter = syncElement->mSyncData.mvInputParams.find(input.CamId);
  if (input_iter != syncElement->mSyncData.mvInputParams.end()) {
    // false trigger assert
    CAM_ULOGM_ASSERT(false,
                     "(input) Duplicate insert! frameno(%d) input cam(%d)",
                     input.frameNum, input.CamId);
  } else {
    SyncResultInputParams* p = const_cast<SyncResultInputParams*>(&input);
    syncElement->mSyncData.mvInputParams.insert({input.CamId, p});
  }
  auto output_iter = syncElement->mSyncData.mvOutputParams.find(input.CamId);
  if (output_iter != syncElement->mSyncData.mvOutputParams.end()) {
    // false trigger assert
    CAM_ULOGM_ASSERT(false,
                     "(output) Duplicate insert! frameno(%d) input cam(%d)",
                     input.frameNum, input.CamId);
  } else {
    SyncResultOutputParams* p = output;
    syncElement->mSyncData.mvOutputParams.insert({input.CamId, p});
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::createSyncElement(
    uint32_t const& frameNo,
    std::vector<uint32_t> const& syncList,
    IMetadata const& halMeta) -> bool {
  if (syncList.size() <= 1) {
    MY_LOGW_IF(syncList.size() == 1,
               "Frame(%u), NeedSync w/ single target, check!", frameNo);
    return false;
  }
  // create SyncElement
  std::shared_ptr<SyncElement> pSyncElement = std::make_shared<SyncElement>();
  assert(!syncElement);
  // initiate syncData
  pSyncElement->mSyncData.mFrameNo = frameNo;
  pSyncElement->mSyncData.mSyncTarget = syncList;
  pSyncElement->mSyncData.mMWMasterSlaveList = getMWMasterSlaveList(halMeta);
  //
  std::lock_guard<std::mutex> lk(mLock);
  mvQueue.insert({frameNo, pSyncElement});
  // memory leak check
  if (mvQueue.size() > 10) {
    CAM_ULOGM_ASSERT(false, "mvQueue.size() > 10, please check flow");
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::genSyncData(
    SyncData* syncData,
    SyncResultInputParams const& input,
    SyncResultOutputParams* output) -> bool {
  // lambdas
  auto getSyncList = [&]() {
    std::vector<uint32_t> syncList;
    // add self
    syncList.push_back(input.CamId);
    // add sync targets
    auto entry = input.HalControl->entryFor(MTK_FRAMESYNC_ID);
    if (!entry.isEmpty()) {
      for (MUINT i = 0; i < entry.count(); i++) {
        syncList.push_back(entry.itemAt(i, Type2Type<MINT32>()));
      }
    }
    return syncList;
  };
  // generate SyncData
  syncData->mFrameNo = input.frameNum;
  syncData->mSyncTarget = getSyncList();
  SyncResultInputParams* p_in = const_cast<SyncResultInputParams*>(&input);
  syncData->mvInputParams.insert({input.CamId, p_in});
  SyncResultOutputParams* p_out = output;
  syncData->mvOutputParams.insert({input.CamId, p_out});
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<SyncElement> SyncQueue::getSyncElement(int const& frameno) {
  std::shared_ptr<SyncElement> pSyncElement;
  {
    auto iter = mvQueue.find(frameno);
    if (iter != mvQueue.end()) {
      pSyncElement = iter->second;
    } else {
      return nullptr;
    }
  }
  return pSyncElement;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::updateDropQueueLocked(
    uint32_t const& frameNo,
    int32_t const& camId) -> bool {
  std::lock_guard<std::mutex> lk(mLock);
  auto pSyncElement = getSyncElement(frameNo);
  if (!!pSyncElement) {
    auto const& target = pSyncElement->mSyncData.mSyncTarget;
    // needWait = false implies: (1) frame dropped (2) frame done => skip update
    if (pSyncElement->needWait &&
        std::find(target.begin(), target.end(), camId) != target.end()) {
      // update drop queue
      updateDropQueue(frameNo, camId);
      MY_LOGD("[F%u] Drop camId(%d)", frameNo, camId);
      // notify
      std::unique_lock<std::mutex> condition_lk(pSyncElement->mConditionLock);
      MY_LOGD("[f%d] notify", frameNo);
      // camId = -1, drop whole frame => do NOT need wait
      pSyncElement->needWait = (camId != -1);
      pSyncElement->mCV.notify_all();
      MY_LOGD("[f%d] unlock", frameNo);
      return true;
    }
  } else {
    MY_LOGW("Failed to get SyncElement of frame(%u)", frameNo);
  }
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::updateDropQueue(
    uint32_t const& frameNo,
    int32_t const& camId) -> bool {
  // transform set to string
  auto toString = [](std::set<uint32_t> const& inputSet) {
    std::string msg;
    for (auto const& id : inputSet) {
      msg += std::to_string(id) + ", ";
    }
    return msg;
  };
  std::lock_guard<std::mutex> _lk(mDropLock);
  // update drop queue
  if (camId == -1) {
    // drop all
    std::set<uint32_t> dropList;
    auto pSyncElement = getSyncElement(frameNo);
    if (pSyncElement != nullptr) {
      for (auto const& id : pSyncElement->mSyncData.mSyncTarget) {
        dropList.emplace(id);
      }
      mDropQueue[frameNo] = dropList;
      MY_LOGD("Drop whole frame(%u), camId: %s",
              frameNo, toString(dropList).c_str());
    } else {
      MY_LOGE("Failed to get SyncElement, check!");
    }
  } else {
    // drop particular camId
    if (mDropQueue.find(frameNo) != mDropQueue.end()) {
      mDropQueue[frameNo].emplace(camId);
    } else {
      mDropQueue[frameNo] = {static_cast<uint32_t>(camId)};
    }
    MY_LOGD("Drop (F%u, S%u)", frameNo, camId);
  }
  // remove I/O params of dropped cams
  auto pSyncElement = getSyncElement(frameNo);
  if (pSyncElement != nullptr) {
    auto const& dropLists = mDropQueue.at(frameNo);
    for (auto iter = dropLists.begin(); iter != dropLists.end(); iter++) {
      auto const& dropId = *iter;
      pSyncElement->mSyncData.mvInputParams.erase(dropId);
      pSyncElement->mSyncData.mvOutputParams.erase(dropId);
    }
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto SyncQueue::isNeedDrop(
    uint32_t const& frameNo,
    uint32_t const& camId) -> bool {
  std::lock_guard<std::mutex> _lk(mDropLock);
  auto isFound = [](auto const& container, auto const& target) {
    return container.find(target) != container.end();
  };
  return isFound(mDropQueue, frameNo) && isFound(mDropQueue[frameNo], camId);
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
