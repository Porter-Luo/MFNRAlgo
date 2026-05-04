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

#ifndef HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEINFOTABLE_H_
#define HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEINFOTABLE_H_
//
#include <memory>
#include <mutex>
#include <vector>
#include <deque>
#include <string>
#include <unordered_map>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class ResourceInfoTable;
class ResourceInfoTablePool {
 public:
  struct UserSpecifiedSetting {
    uint8_t totalRaws = 0;
    uint32_t rawsBudget = 0;
    uint32_t specRawNum = 0;
    HardwareMode specHwMode = HARDWARE_MODE_DEFAULT;
    std::string rawAssignment = "default";
  };

 public:
  static std::shared_ptr<ResourceInfoTablePool> getInstance();
  ~ResourceInfoTablePool();

 public:
  auto getCachedResourceInfoTable(
    SensorMap<SensorData> const& dataMap,
    UserSpecifiedSetting const& specSetting,
    std::shared_ptr<ResourceInfoTable>& pResourceInfoTable)
  -> bool;

  auto cacheResourceInfoTable(
    SensorMap<SensorData> const& dataMap,
    UserSpecifiedSetting const& specSetting,
    std::shared_ptr<ResourceInfoTable> const& pResourceInfoTable)
  -> bool;

  auto reset() -> void {
    std::lock_guard<std::mutex> _lk(mLock);
    clearCachedRecord();
  }

 private:
  auto clearCachedRecord() -> void {
    mCachedDataMapQueue.clear();
    mCachedSpecifiedSettingQueue.clear();
    mTablePool.clear();
  }

 private:
  const uint32_t mCachedMaxCount = 10;
  int32_t mLogLevel = 0;
  std::mutex mLock;
  // the order should be matched directly
  std::deque<SensorMap<SensorData>> mCachedDataMapQueue;
  std::deque<UserSpecifiedSetting> mCachedSpecifiedSettingQueue;
  std::deque<std::shared_ptr<ResourceInfoTable>> mTablePool;
};

class ResourceInfoTable {
 public:
  struct CreationInfo {
    int32_t logLevel  = 0;
    uint8_t totalRaws = 0;
    bool bIsRawSwitch = false;
    SensorMap<SensorData> const* pDataMap;
    SensorMap<uint8_t> const* pRawTable;
    SensorMap<ModeMap<HardwareMode>> const* pHwModeTable;
    SensorMap<ModeMap<uint32_t>> const* pSlbSizeTable;
    SensorMap<ModeMap<ResourceInfoParam>> const* pSpecifiedTable;
  };

 public:
  explicit ResourceInfoTable(CreationInfo const& creationInfo);

 public:
  // update resource info (based on trybuild result)
  auto updateResourceInfo(
    SensorId_T const& sensorId, Mode_T const& sensorMode,
    ResourceInfoParam const& infoParam)
  -> void;

  // replace raw info for all sensorModes of sensorId
  auto updateResourceInfo(
      SensorId_T const& sensorId, uint8_t const& raws) -> void {
    std::lock_guard<std::mutex> _lk(mLock);
    updateRaws(sensorId, raws);
  }

  // Append additional sensor mode setting (not included during init)
  auto appendSetting(
    SensorId_T const& sensorId, Mode_T const& sensorMode,
    uint8_t const& raws, Bin const& bin,
    HardwareMode const& hwMode, uint32_t const& slbSize)
  -> void {
    std::lock_guard<std::mutex> _lk(mLock);
    addResourceInfo(sensorId, sensorMode, raws, bin, hwMode, slbSize);
  }

  // manipulate mCurrentRawsDistribution
  auto getCurrentRaws(SensorId_T const& sensorId) -> uint8_t;
  auto freeCurrentRaws(SensorId_T const& sensorId) -> void;
  auto assignCurrentRaws(SensorId_T const& sensorId, uint8_t const& raws)
  -> void;

  // assigned raws from resource evaluator
  auto getAssignedRaws(SensorId_T const& sensorId) -> uint8_t;

  // get resource for particular (id, mode)
  auto getResourceInfo(SensorId_T const& sensorId, Mode_T const& sensorMode)
  -> ResourceInfoParam;
  auto getSpecialScenarioRaws(SensorId_T const& sensorId) -> uint8_t;

  // functions for query info
  auto isSpecialScenario() -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    return !mSpecifiedResourceTable.empty();
  }
  auto isRawSwitch() -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    return mbIsRawSwitch;
  }
  auto queryTotalRaws() -> uint8_t {
    std::lock_guard<std::mutex> _lk(mLock);
    return mTotalRaws;
  }
  auto queryIdExist(SensorId_T const& id)
  -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    return mResourceTable.find(id) != mResourceTable.end();
  }
  auto queryModeExist(SensorId_T const& id, Mode_T const& mode)
  -> bool {
    std::lock_guard<std::mutex> _lk(mLock);
    return isSensorModeExist(id, mode);
  }

  // dump resource info
  auto dumpResourceInfo() -> void;

 private:
  // init initial resource table info
  auto init(CreationInfo const& creationInfo)
  -> bool;

  // insert resourceInfo of <id, mode> to table
  auto addResourceInfo(
    SensorId_T const& sensorId, Mode_T const& sensorMode,
    uint8_t const& raws, Bin const& bin,
    HardwareMode const& hwMode, uint32_t const& slbSize)
  -> void;

  // update raws info for all sensorModes of input sensorId
  auto updateRaws(SensorId_T const& sensorId, uint8_t const& raws)
  -> void;

  auto isSensorModeExist(SensorId_T const& id, Mode_T const& mode)
  -> bool {
    return mResourceTable.find(id) != mResourceTable.end() &&
           mResourceTable[id].find(mode) != mResourceTable[id].end();
  }

 private:
  std::mutex mLock;
  int32_t mLogLevel = 0;
  uint8_t mTotalRaws = 0;
  bool mbIsRawSwitch = false;
  SensorMap<ModeMap<ResourceInfoParam>> mResourceTable;
  // for special scenario
  SensorMap<ModeMap<ResourceInfoParam>> mSpecifiedResourceTable;
  // record raw distribution for raw switch case (update by on/off sensor)
  SensorMap<uint8_t> mCurrentRawDistribution;
  // raws assigned to particular sensor based on evaluator result
  // final decision might be different considering trybuild result
  SensorMap<uint8_t> mAssignedRawMap;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEINFOTABLE_H_
