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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "MtkCam/ResourceDecisionImp"
//
#include "hw/camsys/resource_decision/ResourceDecisionImp.h"
//
#include <string>
#include <mutex>
#include <memory>
#include <vector>
#include <deque>
#include <unordered_map>
//
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/feature/pip/PIPInfo.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "hw/camsys/resource_decision/client/ResourceDecisionClient.h"
#include "hw/camsys/resource_decision/client/ResourceDecisionClientTrybuild.h"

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
#define MY_LOGV_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGE(__VA_ARGS__); } }while(0)

namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IResourceDecision> IResourceDecision::getInstance(void) {
  static std::mutex gLock;
  //
  std::lock_guard<std::mutex> _lk(gLock);
  static std::shared_ptr<IResourceDecision> gpResourceDecision;
  //
  if (gpResourceDecision == nullptr) {
    auto p = std::make_shared<ResourceDecisionImp>();
    gpResourceDecision = std::dynamic_pointer_cast<IResourceDecision>(p);
    CAM_ULOGM_ASSERT(!(gpResourceDecision == nullptr),
                     "create resource decision fail");
  }
  return gpResourceDecision;
}
/******************************************************************************
 *
 ******************************************************************************/
ResourceDecisionImp::ResourceDecisionImp() {
  std::lock_guard<std::mutex> _lk(mLock);
  // PipeMgr (for query raw num)
  mpPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
  CAM_ULOGM_ASSERT(mpPipeMgr != nullptr, "get pPipeMgr fail");
  // query max raw num and decide total raws
  auto totalRawNum = queryMaxRawNum(false /* needUpdate */);
  switch (totalRawNum) {
    case 2:
      mTotalRaws = (RAW_A|RAW_B);
      break;
    case 3:
      mTotalRaws = (RAW_A|RAW_B|RAW_C);
      break;
    default:
      CAM_ULOGM_ASSERT(false, "Undefined Case: raw num = %u", totalRawNum);
  }
  // initial case: available raws = total raws
  mAvailableRaws = mTotalRaws;
  // LogLevel
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.log.resourcedecision", 1);
  // scenario table
  mpScenarioParser = std::make_shared<ScenarioTableParser>(mLogLevel);
  // resourceInfo table pool
  mpTablePool = ResourceInfoTablePool::getInstance();
  mbEnableCacheMechanism = NSCam::Utils::Properties::property_get_bool(
    "vendor.debug.camera.resourcedecision.enableCache", true);
  mbEnableTimeBomb = IS_DEBUG_LOAD;
}
/******************************************************************************
 *
 ******************************************************************************/
ResourceDecisionImp::~ResourceDecisionImp() {
  std::lock_guard<std::mutex> _lk(mLock);
  MY_LOGD("~dtor");
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::updateRawInfo(uint32_t const& totalRawNum)
    -> void {
  uint8_t originTotalRaws = mTotalRaws;
  switch (totalRawNum) {
    case 2:
      mTotalRaws = (RAW_A|RAW_B);
      break;
    case 3:
      mTotalRaws = (RAW_A|RAW_B|RAW_C);
      break;
    default:
      CAM_ULOGM_ASSERT(false, "Undefined Case: raw num = %u",
                       static_cast<uint32_t>(totalRawNum));
  }
  if (originTotalRaws != mTotalRaws) {
    MY_LOGW("mTotalRaws changed! from %u to %u", originTotalRaws, mTotalRaws);
    if ((mAvailableRaws & (~mTotalRaws)) > 0) {
      MY_LOGW("mAvailableRaws(%u), mTotalRaws(%u), contains additional raw!",
              static_cast<uint32_t>(mAvailableRaws),
              static_cast<uint32_t>(mTotalRaws));
      mAvailableRaws &= mTotalRaws;
    }
    // raw info changed => reset table pool
    mpTablePool->reset();
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::queryConcurrentStreamingNum(
    bool const& enableM2m,
    int32_t const& pipId) -> uint32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  auto totalRawNum = queryMaxRawNum();
  // for pip case, query raw num by PIPInfo
  if (pipId != -1) {
    totalRawNum = NSCam::PIPInfo::getInstance().getRawResById(pipId);
  }
  // for VSE case, reserve RAW_C for postproc, minus 1 and return
  if (enableM2m) {
    CAM_ULOGM_ASSERT(totalRawNum >= 2,
      "enableM2M, but only %u raws left, out of resource!", totalRawNum);
    totalRawNum -= 1;
  }
  return totalRawNum;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::queryCamsysCapability(
    CamsysCapabilityInputParams const& inParams,
    CamsysCapabilityOutputParams& outParams) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  auto totalRawNum = queryMaxRawNum();
  // for pip case, query raw num by PIPInfo
  if (inParams.pipId != -1) {
    totalRawNum = NSCam::PIPInfo::getInstance().getRawResById(inParams.pipId);
  }
  // for VSE case, reserve RAW_C for postproc, minus 1 and return
  if (inParams.enableM2m) {
    CAM_ULOGM_ASSERT(totalRawNum >= 2,
      "enableM2M, but only %u raws left, out of resource!", totalRawNum);
    totalRawNum -= 1;
  }
  // parse exclusive table for special scenario
  auto const& [scenarioRawNum, exclusiveTable] =
    mpScenarioParser->getExclusiveTable(mTotalRaws, inParams.sensorDataMap);
  CAM_ULOGM_ASSERT(exclusiveTable.size() > 0,
                   "exclusiveTable size cannot be 0, check!");
  CAM_ULOGM_ASSERT(scenarioRawNum <= totalRawNum,
                   "ScenarioTable assigned %u raws, but only %u raws left",
                   scenarioRawNum, totalRawNum);
  // concurrentStreamingNum decision
  bool hasSpecialScenario = (scenarioRawNum > 0);
  outParams.concurrentStreamingNum = (hasSpecialScenario ?
                                      exclusiveTable.size() : totalRawNum);
  outParams.exclusiveTable = std::move(exclusiveTable);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::lock(uint32_t const& clientId)
    -> int32_t {
  std::unique_lock<std::mutex> _lk(mLock);
  if (mClientIdLocked != -1) {
    // wait until unlocked
    MY_LOGD("wait ResourceDecisionImp unlocked +++");
    mCV.wait(_lk, [this]{
      return mClientIdLocked == -1;
    });
    MY_LOGD("wait ResourceDecisionImp unlocked ---");
  }
  mClientIdLocked = clientId;
  MY_LOGD("ResourceDecisionImp locked by Client: %u", clientId);
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::unlock(uint32_t const& clientId)
    -> bool {
  std::unique_lock<std::mutex> _lk(mLock);
  if (mClientIdLocked == -1) {
    MY_LOGW("ResourceDecision is currently unlocked, return directly");
    return true;
  }
  if (clientId != mClientIdLocked) {
    MY_LOGW("Locked by clientId(%d), but unlocked by clientId(%u), check flow!",
            mClientIdLocked, clientId);
    return false;
  }
  // reset locked clientId & notify_all
  mClientIdLocked = -1;
  mCV.notify_all();
  MY_LOGD("Client(%u) unlock ResourceDecision, notify!", clientId);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::checkSensorOverlap(
    std::vector<SensorId_T> const& targetSensorIds,
    std::vector<SensorId_T> const& memberSensorIds) -> bool {
  bool hasOverlap = false;
  bool allIncluded = true;
  for (auto const& sensorId : targetSensorIds) {
    if (std::find(memberSensorIds.begin(), memberSensorIds.end(), sensorId) ==
        memberSensorIds.end()) {
      allIncluded = false;
    } else {
      hasOverlap = true;
    }
  }
  // Groups with overlapping sensor combination is invalid
  if (hasOverlap && !allIncluded) {
    std::string targetId = "";
    std::string memberId = "";
    for (auto const& sensorId : targetSensorIds)
      targetId += std::to_string(sensorId) + ", ";
    for (auto const& sensorId : memberSensorIds)
      memberId += std::to_string(sensorId) + ", ";
    CAM_ULOGM_ASSERT(false,
      "Invalid Sensor Combination: %s, with known client's member: %s",
      targetId.c_str(), memberId.c_str());
  }
  return hasOverlap;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::createClient(
    uint32_t const& clientId,
    std::vector<SensorId_T> const& sensorIds,
    bool const& isTryBuild) -> std::shared_ptr<IResourceDecisionClient> {
  std::shared_ptr<IResourceDecisionClient> pClient(nullptr);
  // consider different usage, create specific type of client
  if (isTryBuild) {
    pClient =
      std::make_shared<ResourceDecisionClientTrybuild>(clientId,
                                                       sensorIds,
                                                       shared_from_this());
    MY_LOGD_IF(mLogLevel, "Create TryBuild client, Id: %u", clientId);
  } else {
    pClient =
      std::make_shared<ResourceDecisionClient>(clientId,
                                               sensorIds,
                                               shared_from_this());
    MY_LOGD_IF(mLogLevel, "Create client, Id: %u", clientId);
  }
  return pClient;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::getExistedClient(
    std::vector<SensorId_T> const& sensorIds)
-> std::shared_ptr<IResourceDecisionClient> {
  for (auto const& item : mClientInfos) {
    if (auto pClient = item.second.lock()) {
      auto const& memberIds = pClient->queryMemberSensorIds();
      if (checkSensorOverlap(sensorIds, memberIds)) {
        MY_LOGD_IF(mLogLevel, "Existed client: Id(%u) is found", item.first);
        return pClient;
      }
    }
  }
  return nullptr;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::getClient(
    std::vector<SensorId_T> const& sensorIds,
    bool const isTryBuild,
    bool const requireNewClient) -> std::shared_ptr<IResourceDecisionClient> {
  std::unique_lock<std::mutex> _lk(mLock);
  auto bIsPIP = NSCam::PIPInfo::getInstance().isConcurrentStreaming();
  if (requireNewClient) {
    // WORKAROUND: Wait for specific condition to avoid resource conflict
    // Normal case: wait until all previous clients freed
    // PIP case: check if non overlapping clients exist
    mClientCV.wait(_lk, [&, this]{
      bool stopWait = (bIsPIP) ?
        (getExistedClient(sensorIds) == nullptr) : mClientInfos.empty();
      MY_LOGD_IF(!stopWait, "Overlapping clients exist, wait until freed...");
      return stopWait;
    });
  } else if (!isTryBuild) {
    // if sensors overlap => same group, share same client
    auto pClient = getExistedClient(sensorIds);
    if (pClient != nullptr) {
      MY_LOGD_IF(mLogLevel, "Found overlapping sensors, return existed client");
      return pClient;
    }
  }
  // unique sensor combination => create new client
  auto sp = createClient(mUniqIdCount, sensorIds, isTryBuild);
  mClientInfos[mUniqIdCount++] = sp;
  return sp;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::freeClient(uint32_t const& clientId)
    -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  if (mClientInfos.find(clientId) == mClientInfos.end()) {
    MY_LOGW("ClientId(%u) is not found, maybe already freed, check!", clientId);
    return -1;
  }
  // remove client
  mClientInfos.erase(clientId);
  MY_LOGD_IF(mLogLevel, "erase ClientId(%u), notify_all!", clientId);
  mClientCV.notify_all();
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::acquireRaws(
    uint32_t const& clientId,
    uint8_t const& raws) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT((mClientIdLocked == -1 || mClientIdLocked == clientId),
                   "Try to acquireRaws by Id(%u), but locked by Id(%u)",
                   clientId, mClientIdLocked);
  // check if the acquiring raws are available
  CAM_ULOGM_ASSERT((raws & (~mAvailableRaws)) == 0,
                   "Acquiring raws: %u are unavailable, check!",
                   static_cast<uint32_t>(raws));
  // remove acquired raws from available raws
  mAvailableRaws &= (~raws);
  MY_LOGD_IF(mLogLevel, "ClientId(%u) acquireRaws(%u)",
             clientId, static_cast<uint32_t>(raws));
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::releaseRaws(uint8_t const& raws)
    -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  // add returned raws to available raws
  mAvailableRaws |= raws;
  MY_LOGD_IF(mLogLevel, "releaseRaws(%u), notify_all!", raws);
  mResourceCV.notify_all();
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::queryAvailableRaws()
    -> uint8_t {
  std::unique_lock<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(queryMaxRawNum() > 0, "Raw num = 0, check!");
  // wait for available raws
  NSCam::Utils::ULog::ULogTimeBombHandle generalTb = nullptr;
  if (mbEnableTimeBomb) {
    auto getClientIds = [this]() {
      std::string msg;
      for (auto const& [id, info] : mClientInfos) {
        msg += std::to_string(id) + " ";
      }
      return msg;
    };
    generalTb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        NSCam::Utils::ULog::MOD_P1_SYNCHELPER,
        "RESOURCEDECISION", 50, 4500, 80000,
        "ClientId(%d) waiting for available raws, On-going clients(%s). "
        "pid:%d tid:%d",
         mClientIdLocked, getClientIds().c_str(),
         static_cast<int32_t>(getpid()), static_cast<int32_t>(gettid()));
  }
  mResourceCV.wait(_lk, [this]{
    MY_LOGW_IF(mAvailableRaws <= 0,
               "No available raws, maybe due to parallel close. Wait...");
    return mAvailableRaws > 0;
  });
  return mAvailableRaws;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::queryTotalRaws()
    -> uint8_t {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(queryMaxRawNum() > 0, "Raw num = 0, check!");
  return mTotalRaws;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::queryMaxRawNumLocked()
    -> uint32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  return queryMaxRawNum();
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionImp::queryMaxRawNum(bool const needUpdate)
    -> uint32_t {
  auto pPipeCapability = mpPipeMgr->getCapabilityConsultant();
  CAM_ULOGM_ASSERT(pPipeCapability != nullptr, "get pPipeCapability fail");
  auto maxRawNum = pPipeCapability->queryMaxRawNum();
  if (needUpdate) {
    updateRawInfo(maxRawNum);
  }
  MY_LOGD_IF(mLogLevel, "Max Raw Num: %u", maxRawNum);
  return maxRawNum;
}
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
