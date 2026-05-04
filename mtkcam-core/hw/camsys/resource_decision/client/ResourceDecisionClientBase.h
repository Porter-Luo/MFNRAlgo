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

#ifndef HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEDECISIONCLIENTBASE_H_
#define HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEDECISIONCLIENTBASE_H_
//
#include <mutex>
#include <memory>
#include <vector>
#include <unordered_map>
#include <utility>
#include <string>
#include <set>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
#include "mtkcam-core/hw/camsys/resource_decision/ITryBuildParamGenerator.h"
#include "hw/camsys/resource_decision/ResourceDecisionImp.h"
#include "hw/camsys/resource_decision/evaluator/ResourceEvaluator.h"
#include "hw/camsys/resource_decision/client/ResourceInfoTable.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class ResourceDecisionClientBase : public IResourceDecisionClient {
 public:
  ResourceDecisionClientBase(
    uint32_t const& clientId,
    std::vector<SensorId_T> const& sensorIds,
    std::shared_ptr<ResourceDecisionImp> pDecision);
  virtual ~ResourceDecisionClientBase();

 public:
  auto alreadyConfigured()
  -> bool override;

  // based on the combination of Sensor & Data to decide Strategy
  auto startConfiguration(
    SensorMap<SensorData> const& dataMap,
    int32_t const& pipId = -1)
  -> int32_t override;

  auto endConfiguration()
  -> int32_t override;

  // add additional sensorMode after configuration
  auto appendSetting(
    SensorMap<SensorData> const& sensorDataMap)
  -> int32_t override;

  // return tryBuild setting: <sensorId, sensorMode, RAW, Bin>
  auto getTryBuildResource()
  -> std::shared_ptr<TryBuildParam> override;

  // update tryBuild result (by CamCoordinator)
  auto updateResource(
    int32_t const& status,
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    TryBuildSuggestion const& tryBuildSuggest)
  -> bool override;

  // get setting: ResourceInfoParam
  auto getResource(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    ResourceInfoParam& infoParam)
  -> bool override;

  // get setting: Bin
  auto getResourceBin(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> Bin override;

  // get setting: HardwareMode
  auto getResourceHwMode(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> HardwareMode override;

  // get setting: slbSize
  auto getResourceSlbSize(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> uint32_t override;

  // for SAT cases
  auto arrangeResource(
    std::vector<SensorId_T> const& offSensors,
    std::vector<SensorId_T> const& onSensors)
  -> int32_t override;

  // query for the member sensors of this group
  auto queryMemberSensorIds() -> std::vector<SensorId_T> override{
    return mSensorIds;
  };

  // query for raws reserved by this client
  auto queryOccupiedResource() -> uint8_t override {
    return mTotalRaws;
  };

 public:
  // dump the decision of mResourceTable
  auto dumpResourceTable()
  -> void;

  // check if raws_suggest violate the limitation of feature
  // => return validated suggestion
  // Note: required if tryBuild does NOT consider feature limitation,
  //       but only the voltage (gear)
  auto validateSuggestion(
    uint32_t const& sensorId,
    uint8_t const& originRaw,
    uint8_t const& suggestRaw)
  -> uint8_t;

  auto validateTryBuildStatus(
    int32_t const& status,
    TryBuildSuggestion const& tryBuildSuggest)
  -> int32_t;

 protected:
  //
  auto setupPlatformSpecification(int32_t const& platform)
  -> void;

  // process configuration: evaluate resource and initiate resource table
  // Note: make sure lock protection before calling this method
  auto config(
    SensorMap<SensorData> const& dataMap,
    uint8_t const& availableRaws,
    int32_t const& pipId = -1)
  -> int32_t;

  // parse mRawAssignment (assign raws by adb command)
  // return (assigned raws, rawTable (sensor -> raw))
  auto parseAssignedRawMapping(
    uint8_t const& availableRaws,
    SensorMap<SensorData> const& dataMap,
    uint32_t const& rawBudget)
  -> std::pair<uint8_t, SensorMap<uint8_t>>;

  // create specific type of tryBuildParamGenerator based on input policy type
  auto createTryBuildParamGenerator(int32_t const& type)
  -> bool;

 protected:
  uint32_t mId;
  std::vector<SensorId_T> mSensorIds;
  std::mutex mLock;
  std::shared_ptr<ResourceDecisionImp> mpDecision;
  std::shared_ptr<ResourceEvaluator> mpEvaluator;
  uint8_t mTotalRaws = 0;
  uint8_t mAvailableRaws = 0;
  int32_t mLogLevel = 0;
  // user specified setting
  uint32_t mSpecifiedRawNum = 0;
  HardwareMode mSpecifiedHwMode = HARDWARE_MODE_DEFAULT;
  // assign raw for each sensor, FORMAT = "ID:RAW,ID:RAW,ID:RAW"
  std::string mRawAssignment = "default";
  // isp freq
  uint32_t mOptimalIspFreq = 0;
  std::set<uint32_t> mInvalidFreqList;
  // flags
  bool mbIs2chPlatform = false;
  bool mbIsRawSwitch = false;
  bool mbIsSpecialScenario = false;
  bool mbConfigurationOngoing = false;
  // flags for isp freq check: obey iMax limit
  bool mbHasMultipleUsers = false;
  bool mbSkipIspFreqCheck = false;
  // Sensor -> Data {sensorModeList, SensorFeature, bMaster, hwMode}
  SensorMap<SensorData> mDataMap;
  // <Id, Mode>: tryBuild on-going settings
  SensorMap<std::set<Mode_T>> mTryBuildMap;
  // Current resource distribution: sensor -> raw
  SensorMap<uint8_t> mCurrentRawDistribution;
  // look-up table: (sensorId, sensorMode) -> <raw, bin, hwMode>
  std::shared_ptr<ResourceInfoTable> mpResourceInfoTable;
  // Generate the TryBuildParam by particular rule for final resource decision
  std::shared_ptr<ITryBuildParamGenerator> mpTryBuildParamGenerator;
  // Current ongoing tryBuild Setting
  std::shared_ptr<TryBuildParam> mpCurrentTryBuildParam;
  // adb control slb enable
  int32_t mbEnableSlb = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEDECISIONCLIENTBASE_H_
