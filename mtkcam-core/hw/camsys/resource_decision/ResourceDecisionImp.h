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

#ifndef HW_CAMSYS_RESOURCE_DECISION_RESOURCEDECISIONIMP_H_
#define HW_CAMSYS_RESOURCE_DECISION_RESOURCEDECISIONIMP_H_
//
#include <string>
#include <vector>
#include <utility>
#include <unordered_map>
#include <memory>
#include <mutex>
#include <condition_variable>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecision.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"
#include "hw/camsys/resource_decision/client/ResourceInfoTable.h"
#include "hw/camsys/resource_decision/ScenarioTableParser.h"

using NSCam::camsys::pipemgr::isp7::IPipeMgr;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class ResourceDecisionImp :
    public std::enable_shared_from_this<ResourceDecisionImp>,
    public IResourceDecision {
 public:
  ResourceDecisionImp();
  ~ResourceDecisionImp();

 public:
  /**
   * IResourceDecision
   */
  // TODO(MTK): Should be replaced by queryCamsysCapability
  // query max num of sensors for concurrent streaming
  auto queryConcurrentStreamingNum(
    bool const& enableM2m,
    int32_t const& pipId = -1)
  -> uint32_t override;

  // query camsys capability (parse scenario table & create scenario table)
  auto queryCamsysCapability(
    CamsysCapabilityInputParams const& inParams,
    CamsysCapabilityOutputParams& outParams)
  -> bool override;

  // assign a client to particular device (based on specific sensor combination)
  auto getClient(
    std::vector<SensorId_T> const& sensorIds,
    bool const isTryBuild = false,
    bool const requireNewClient = false)
  -> std::shared_ptr<IResourceDecisionClient> override;

  // free client to release resources
  auto freeClient(uint32_t const& clientId)
  -> int32_t override;

  /**
   * Interaction with ResourceDecisionClient
   */
  // get specified resourceTable for special scenario if input featHint matches
  auto getSpecifiedResourceTable(
    uint8_t const& availableRaws,
    SensorMap<SensorData> const& dataMap,
    SensorMap<ModeMap<ResourceInfoParam>>& resourceTable)
  -> void {
    mpScenarioParser->getResourceTable(availableRaws, dataMap, resourceTable);
  }

  auto getCachedResourceInfoTable(
    SensorMap<SensorData> const& dataMap,
    ResourceInfoTablePool::UserSpecifiedSetting const& specSetting,
    std::shared_ptr<ResourceInfoTable>& pResourceInfoTable)
  -> bool {
    if (!mbEnableCacheMechanism) return false;
    return mpTablePool->getCachedResourceInfoTable(
            dataMap, specSetting, pResourceInfoTable);
  }

  auto cacheResourceInfoTable(
    SensorMap<SensorData> const& dataMap,
    ResourceInfoTablePool::UserSpecifiedSetting const& specSetting,
    std::shared_ptr<ResourceInfoTable> const& pResourceInfoTable)
  -> bool {
    if (!mbEnableCacheMechanism) return false;
    return mpTablePool->cacheResourceInfoTable(
            dataMap, specSetting, pResourceInfoTable);
  }

  // lock raw resource when client evaluating resource
  auto lock(uint32_t const& clientId)
  -> int32_t;

  // unlock raw resource when client finished evaluation
  auto unlock(uint32_t const& clientId)
  -> bool;

  // occupy raw for particular clientId
  auto acquireRaws(
    uint32_t const& clientId,
    uint8_t const& raws)
  -> bool;

  // return raw (expected to be called by client's dtor)
  auto releaseRaws(uint8_t const& raws)
  -> bool;

  // query maximum num of raws
  auto queryMaxRawNumLocked()
  -> uint32_t;

  // query available raws
  auto queryAvailableRaws()
  -> uint8_t;

  // query total raws
  auto queryTotalRaws()
  -> uint8_t;

 public:
  auto getLogLevel()
  -> int32_t {
    return mLogLevel;
  };

 private:
  // check if sensorId overlap, i.e., same group => share same client
  auto checkSensorOverlap(
    std::vector<SensorId_T> const& targetSensorIds,
    std::vector<SensorId_T> const& memberSensorIds)
  -> bool;

  // query maximum num of raws
  auto queryMaxRawNum(bool const needUpdate = true)
  -> uint32_t;

  // runtime update mTotalRaws & mAvailableRaws
  // Note: due to unexpected behavior of runtime changing raw capability
  auto updateRawInfo(uint32_t const& totalRawNum)
  -> void;

  // create particular client based on different scenario
  auto createClient(
    uint32_t const& clientId,
    std::vector<SensorId_T> const& sensorIds,
    bool const& isTryBuild)
  -> std::shared_ptr<IResourceDecisionClient>;

  // chech if existed client contains overlapping sensors
  auto getExistedClient(
      std::vector<SensorId_T> const& sensorIds)
  -> std::shared_ptr<IResourceDecisionClient>;

 private:
  int32_t mLogLevel = 0;
  bool mbEnableTimeBomb = false;
  bool mbEnableCacheMechanism = false;
  std::mutex mLock;
  std::shared_ptr<IPipeMgr> mpPipeMgr;
  std::shared_ptr<ScenarioTableParser> mpScenarioParser;
  std::shared_ptr<ResourceInfoTablePool> mpTablePool;
  // block thread when locked when client evaluating resources
  std::condition_variable mCV;
  std::condition_variable mResourceCV;
  std::condition_variable mClientCV;
  uint8_t mTotalRaws = 0;
  uint8_t mAvailableRaws = 0;
  uint32_t mUniqIdCount = 0;
  // < ClientId, ResDecClient >
  std::unordered_map<
    uint32_t, std::weak_ptr<IResourceDecisionClient>> mClientInfos;
  int32_t mClientIdLocked = -1;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_RESOURCEDECISIONIMP_H_
