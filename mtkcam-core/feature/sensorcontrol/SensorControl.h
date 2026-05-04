/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef FEATURE_SENSORCONTROL_SENSORCONTROL_H_
#define FEATURE_SENSORCONTROL_SENSORCONTROL_H_
//
#include <mtkcam-interfaces/def/SensorMap.h>
#include <mtkcam-interfaces/feature/sensorcontrol/types.h>
#include <mtkcam-interfaces/feature/sensorcontrol/ISensorControl.h>
#include <mtkcam-interfaces/thirdparty/core/sensorcontroldecision/ISensorControlDecision.h>
//
#include <memory>
#include <string>
#include <vector>
#include <queue>
#include <utility>
#include <unordered_set>
#include <unordered_map>
//
#include "SensorStateManager.h"
#include "SensorControlBehaviorManager.h"
#include "SensorStatusUpdater.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
class SensorControl : public ISensorControl {
using SensorControlDecisionT = decision::ISensorControlDecision;
using SensorStatusT = decision::SensorStatus;
using SensorControlDecisionOut =
        NSCam::sensorcontrol::decision::SensorControlDecisionOut;

/******************************************************************************
 *
 ******************************************************************************/
 public:
  SensorControl() = delete;
  SensorControl(
            const SensorControlCreationInfo &creationInfo);
  virtual ~SensorControl();
/******************************************************************************
 *
 ******************************************************************************/
 public:
  auto evaluateConfiguration(
          SensorControlConfigureParams& params) -> int32_t override;
  auto setPipelineConfigureParams(
          PipelineConfigureParams const& configureParams) -> void override;
  auto evaluateRepeating(
          RepeatingSensorControlInput const& in,
          RepeatingSensorControlOutput& out,
          bool &bIsRepeat) -> int32_t override;
  auto evaluateRequest(
          RequestSensorControlInput const& in,
          RequestSensorControlOutput& out) -> int32_t override;
  auto flush() -> void override;

/******************************************************************************
 *
 ******************************************************************************/
 public:
  auto onConfigureDone() -> void override;
  auto onSwitchSensorDone() -> void override;
  auto onFrameMasterId(
          uint32_t const& id) -> void override;
  auto onUpdateCompleteRequest(
          uint32_t const& reqNo) -> void override;
  auto onNextCapture(
          uint32_t const& reqNo) -> void override;
  auto onAfStateChanged(
          uint32_t const& reqNo,
          uint32_t const& state) -> void override;
  auto onSensorCallbackStatus(
          uint32_t reqNo,
          uint32_t sensorId,
          SensorResult::SensorResultType cbType) -> void override;
  auto onGetCurrentActiveSensorMap(
          SensorMap<int32_t>& activeSensorMap) -> bool override;
  // For CustomZone, master/slaves may predefine while SAT decision is
  // under SensorControl which is too late to decide. With this flow,
  // this pre-evaluation is per-frame call which keeps SensorControlDecision's
  // results and use for request time from cached results.
  auto onPreEvaluateDecision(
        SensorControlInstantParam const& input,
        std::vector<uint32_t>& decisionSensorList) -> bool override;
  auto onUpdateZoomOverrideCropRegion(
      IMetadata const *pAppMeta,
      const std::unordered_map<uint32_t, uint64_t> &streamIdMapping)
      -> bool override;

  /******************************************************************************
   *
   ******************************************************************************/
 private:
  enum ShareBufferStateType {
    E_IDLE,
    E_ALLOC,
    E_RELEASE,
  };
  auto createUtility() -> void;
  auto parseFeatureMode() -> int32_t;
  auto isPIPModeEnable() -> bool;
  auto getLaggingConfigureList(
              SensorMap<bool> &vLaggingConfigureList,
              int32_t &masterId) -> bool;
  auto getPrePowerOnOffSensorList(
              const SensorMap<bool>& vLaggingConfigureList,
              std::vector<uint32_t>& vPowerOnSensorIds,
              std::vector<uint32_t>& vPowerOffSensorIds) -> bool;
  auto checkValidDecision(
              decision::SensorControlDecisionIn const& decisionIn,
              decision::SensorControlDecisionOut const& decisionOut) -> bool;
  // guarantee non-lagging sensor be streaming for initial requests
  auto handleInitialRequestSetting(
              decision::SensorControlDecisionOut& decisionOut) -> bool;
  auto generateUnavailableSensorList(
              ParsedSensorStateResult const& parsedSensorStateResult)
        -> std::vector<uint32_t>;
  auto isContainSensor(
              uint32_t sensorId,
              std::vector<uint32_t> const& vec) -> bool;

/******************************************************************************
 *
 ******************************************************************************/
 private:
  std::shared_ptr<SensorControlCreationInfo const> mCreationInfo;
  // sensor id list: master cam always put in first element, slave cam is not
  // promise order.
  std::vector<int32_t> mvSensorIds;
  // sensor state manager
  std::shared_ptr<SensorStateManager> mpSensorStateManager;
  // sensor control behavior
  std::shared_ptr<SensorControlBehaviorManager> mpSensorControlBehaviorManager;
  // decision
  std::shared_ptr<SensorControlDecisionT> mpDecision;
  //
  int32_t mLogLevel = -1;
  // set at configure time, normally 4 or 0
  int32_t initRequestNum = 0;
  // counter initRequestNum at request time
  int32_t initRequestCounter = 0;
  //
  SensorMap<bool> mvLaggingConfigResult;
  int32_t mFeatureMode = -1;
  bool mb3rdPhysicalMulticam = false;
  std::vector<int32_t> mPhyStreamSensorIds;
  bool mDecisionHardRuleAssertion = true;
  std::unordered_set<uint32_t> mvWaitConfigureP1Set;
  std::vector<uint32_t> mvNeedConfigP1List;
  // share buffer pool state
  uint32_t mPrvHintMinSharedStreamPoolSize = 0;
  ShareBufferStateType eShareBufferAllocState = ShareBufferStateType::E_ALLOC;
  bool mIsShareBufferPoolReleaseDone = false;
  SensorMap<std::unordered_set<SensorId_T>> mExclusiveTable;

  // for instant master/slave flow
  bool mUseCacheDecision = false;
  uint32_t mDecisionQueryId = 0;
  // <queryId, decision result>
  std::queue<std::pair<uint32_t, SensorControlDecisionOut>> cachedDecisionQueue;
  std::mutex lkDecisionCache;
  // previous low fps sensor list
  std::vector<uint32_t> mPrvLowFpsSensorList;
  bool mb3rdLogicalMulticam = false;

  // for repeating
  NSCam::sensorcontrol::decision::SensorControlDecisionOut mLastDecisionOutput;
  ParsedSensorStateResult mLastParsedSensorStateResult;
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace sensorcontrol
};      // namespace NSCam
#endif  // FEATURE_SENSORCONTROL_SENSORCONTROL_H_
