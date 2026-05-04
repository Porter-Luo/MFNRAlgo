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

#ifndef FEATURE_SENSORCONTROL_SENSORSTATEMANAGER_H_
#define FEATURE_SENSORCONTROL_SENSORSTATEMANAGER_H_

#include <mtkcam-interfaces/def/SensorMap.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineCallback.h>
#include <mtkcam-interfaces/thirdparty/core/sensorcontroldecision/types.h>

#include <string>
#include <memory>
#include <vector>
#include <unordered_set>
#include <set>

#include "feature/sensorcontrol/types.h"
#include "SensorStatusUpdater.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace sensorcontrol {
/******************************************************************************
 *
 ******************************************************************************/
class SensorStateManager {
/******************************************************************************
 *
 ******************************************************************************/
using SensorStatusT = NSCam::sensorcontrol::decision::SensorStatus;
using ParsedSensorStateResultT =
                      NSCam::sensorcontrol::ParsedSensorStateResult;
using SensorResult = NSCam::v3::pipeline::IPipelineCallback::SensorResult;
using InstantSensorStatus = sensorcontrol::decision::InstantSensorStatus;
/******************************************************************************
 *
 ******************************************************************************/
 public:
  struct CreationInfo {
    // sensor id list that need handle by SensorStateManager.
    std::vector<int32_t> vSensorId;
    // Store max online sensor count in the same time.
    int32_t maxOnlineCount;
    // debug log level.
    int32_t loglevel;
    // sensor group map
    SensorMap<int> vGroupMap;
    // To prevent sensor stream on/off frequently, it has to count idle count,
    // until equal to maxIdleFrameCount. And then, let sensor switch to stream
    // off.
    int32_t maxIdleFrameCount = 0;
    int32_t zoomRatioMaxIdleFrameCount = 40;
    SensorMap<float> vSensorFovMap;
    bool isZslMode = false;
    bool isCustomZoneCtrl = false;
    SensorMap<std::unordered_set<SensorId_T>> exclusiveTable;
  };
/******************************************************************************
 *
 ******************************************************************************/
 private:
  enum SensorStateType {
    E_ONLINE,
    E_OFFLINE,
    E_INVALID,
  };
  enum AfSearchState {
      kTouchAfNotSearching,  // Can switch sensor
      kTouchAfSearching,     // Touch Af still searching -> can't switch
      kCanceled,             // switch sensor if trigger is cancel
  };
  struct SensorState {
    SensorStateType eSensorState = SensorStateType::E_ONLINE;
    SensorStatusT eSensorOnlineStatus = SensorStatusT::E_STREAMING;
    uint32_t iIdleCount = 0;
  };

  struct TransitionState {
    uint32_t requestNo;
    uint32_t sensorId;
    InstantSensorStatus inProgressStatus = InstantSensorStatus::kUninit;
    std::chrono::time_point<std::chrono::system_clock> initTime;
  };

  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Members.
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  std::shared_ptr<CreationInfo const> mStaticInfo;
/******************************************************************************
 *
 ******************************************************************************/
 public:  ////    Instantiation.
  SensorStateManager() = delete;
  explicit SensorStateManager(
          SensorStateManager::CreationInfo const& creationInfo);
  ~SensorStateManager();
/******************************************************************************
 *
 ******************************************************************************/
 public:
  auto setMasterId(int32_t sensorId) -> void;
  auto setIs3rdPhysicalMulticam(bool b3rdPhysicalMulticam) -> void;
  auto setIs3rdLogicalMulticam(bool b3rdLogicalMulticam) -> void;
  auto setSensorConfigureDone(bool flag) -> void;
  auto setInitSensorOnlineState(
          uint32_t const& id,
          SensorStatusT status) -> void;

  bool updateDecisionRegion(
          decision::SensorControlDecisionOut const& out,
          ParsedSensorStateResultT& result);

  bool update(
          const IMetadata* metadata,
          uint32_t requestNo,
          uint32_t captureIntent,
          bool isCapture,
          bool needRawOutput,
          decision::SensorControlDecisionOut const& out,
          ParsedSensorStateResultT &result);

  auto isPrevFlush() -> bool;

  auto flush() -> void;

/******************************************************************************
 * notify
 ******************************************************************************/
  auto onSensorSwitchDone() -> void;
  auto onAfStateChanged(
                    uint32_t requestNo,
                    uint32_t afstate) -> void;
  auto onSensorDequeDone(
                    uint32_t const& reqNo) -> void;
  auto onUpdateCompleteRequest(
                    uint32_t requestNo) -> void;
  auto onNextCapture(
                    uint32_t requestNo) -> void;
  auto onFrameMasterId(
                    int32_t sensorId) -> void;
  auto onSensorCallbackStatus(
                    uint32_t reqNo,
                    uint32_t sensorId,
                    SensorResult::SensorResultType cbType) -> void;

/******************************************************************************
 * Interfaces to SensorStatusUpdater
 ******************************************************************************/
  auto queryLatestCacheSensorStatus(
          SensorMap<InstantSensorStatus>& activeMap) -> bool;

  auto queryCachedSensorStatus(
          uint32_t reqNo,
          SensorMap<InstantSensorStatus>& activeMap) -> bool;

  auto queryCurrentSensorStatus(
          SensorMap<InstantSensorStatus>& activeMap) -> bool;

  auto updateInstantSensorStatus(
          uint32_t sensorId,
          InstantSensorStatus status) -> void;

  auto cleanCachedSensorStatus(
          uint32_t reqNo) -> bool;

/******************************************************************************
 *
 ******************************************************************************/
 private:
  auto requestMetaUpdate(
                      const IMetadata* metadata,
                      uint32_t requestNo,
                      uint32_t captureIntent,
                      bool isHighQualityControl) -> void;
  /*
   * check if touch af effects sensor switch
   */
  auto checkAfDoneBeforeSwitch(
                    const IMetadata* metadata,
                    uint32_t requestNo) -> void;
  /*
   * notify af searching state and update mTouchAfReqList
   */
  auto updateAfState(
                    uint32_t requestNo,
                    uint32_t afstate) -> void;
  auto setAfEnableFlag(bool flag) -> void;
  /*
   * check if precapture trigger, disable sensor switch since then
   */
  auto checkPrecaptureTrigger(
                    const IMetadata* metadata,
                    uint32_t requestNo) -> void;
  /*
   * reset precapture to false if capture is done
   */
  auto resetPrecaptureTrigger() -> void;
  /*
   * If current request is used to high quality control, it has not switch
   * sensor.
   */
  auto checkHighQualityStatus(
                    const IMetadata* metadata,
                    uint32_t requestNo,
                    uint32_t captureIntent,
                    bool isHighQualityRequest) -> void;
  /*
   * get CustomZone sync3a meta master
   * return:
   *    (1) id: MTK_HALCORE_SYNC3A_MASTER_ID
   *    (2) -1: not found
   */
  auto getCustomSync3AMasterId(
                    const IMetadata* metadata) -> uint32_t;

  /*
   * set next capture done flag.
   */
  auto setNextCaptureDone(bool flag) -> void;

  /*
   * set pre-capture trigger flag.
   */
  auto setPrecapTrigger(bool flag) -> void;

  /*
   * check master is power-on
   */
  auto checkMasterPowerOnDone(
                    decision::SensorControlDecisionOut const& out) -> void;

  /*
   * check capture request is on-going and captureDone isn't callback yet.
   */
  auto isCaptureOngoing() -> bool;

  /*
   * query sensor switch is OK or not.
   */
  bool isAvailableSensorSwitch();

  /*
   * update transition state for request
   */
  auto updateSensorTransitionState(
                    uint32_t reqNo,
                    uint32_t sensorId,
                    InstantSensorStatus status) -> void;

  /*
   * update transition state for callback
   */
  auto updateSensorTransitionState(
                    uint32_t reqNo,
                    uint32_t sensorId,
                    SensorResult::SensorResultType cbType) -> void;

/******************************************************************************
 * sensor state related
 ******************************************************************************/
 private:
  /*
   * reset idle count to all physical sensors.
   */
  auto resetIdleCountToAllSensors() -> void;
  /*
   * this value only effect only sensor state is ONLINE.
   * If query this function in OFFLINE state, it will crash.
   */
  auto getSensorOnlineState(uint32_t sensorId) const -> SensorStatusT;
  /*
   * Return sensor state for specific id.
   * E_ONLINE: sensor already config p1node.
   * E_OFFLINE: sensor does not connect with p1node.
   * E_INVALID: not exist id.
   */
  auto getSensorState(uint32_t sensorId) const -> SensorStateType;
  /*
   * check sensor needs stream on/off state.
   */
  auto decideSensorOnOffState(
            uint32_t requestNo,
            decision::SensorControlDecisionOut const& out,
            ParsedSensorStateResult &parsedSensorStateResult,
            SensorMap<SensorStatusT> &vResidueOnlineStateList) -> bool;
  auto updateSensorOnOffState(
            ParsedSensorStateResult const& parsedSensorStateResult) -> bool;
  auto updateOnlineSensorResult(
            ParsedSensorStateResult &parsedSensorStateResult,
            SensorMap<SensorStatusT> &vResidueOnlineStateList,
            bool bIs3rdLogicalMulticamFirstReqUWStandby) -> bool;
  auto updateStandbySensorResult(
            ParsedSensorStateResult& parsedSensorStateResult,
            std::vector<uint32_t> const& mustStreamingIds) -> bool;
  auto setSwitchGoingFlag(bool flag) -> void;
  auto setSensorState(
              uint32_t const& id,
              SensorStateType type) -> void;

 private:
  auto dump(ParsedSensorStateResultT &data) -> void;
  auto getLoglevel() -> int32_t { return mStaticInfo->loglevel; }
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Members.
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  //////
  // record current sensor status (considering transition and P1 callback)
  std::unique_ptr<SensorStatusUpdater> mpSensorStatusUpdater;

  // store state changing camera id
  SensorMap<TransitionState> mvTransitionState;
  std::mutex mTransitionLock;

  // for resume done first request force sync3a
  SensorMap<bool> mvResumeDoneList;

  // truly streaming sensor Id list
  std::set<uint32_t> mActiveSensorIdList;

  // lowfps transistion to high
  std::set<uint32_t> mPreLowFpsSensorSet;

  /////
  std::mutex mLock;
  std::mutex mConfigDoneLock;
  // Store pipeline is configure done or not.
  // If this flag is false, it means it cannot switch sensor.
  bool mbConfigDone = false;
  bool mbSensorSwitchGoing = false;
  bool mbAfDone = true;
  bool mbNextCapture = true;
  bool mbMasterNeedPowerOnDone = true;
  // for first request after flush, use same streaming settings
  // because the next request after flush,
  // P1 would config + stream-on all sensors
  bool mIsPreviousFlush = false;

  // mb3rdPhysicalMulticam: is using one frame switching
  // if physical stream is existing, we use one frame switching flow
  bool mb3rdPhysicalMulticam = false;
  // cache data(last updated)
  ParsedSensorStateResultT mLastUpdateData;
  // store each sensor state.
  SensorMap<SensorState> mvSensorStateList;
  // for request with af trigger
  std::vector<uint32_t> mTouchAfReqList;
  // for af trigger with cancel
  bool mbAfCancelTrigger = false;
  // pre-capture is triggered or not
  bool mbPrecapTrigger = false;
  // store capture
  std::vector<int32_t> mCaptureRequestList;
  // hint high quality processing is going or not.
  bool mbHighQualityProcessing = false;
  // User can hint high quality request count to control need switch sensor
  // or not.
  bool mbUseCaptureCountControl = false;
  int32_t mCaptureControlCount = 1;
  // software-limited sensor count that can streaming at the same time.
  // note: streaminglist can be larger than this value due to transition state.
  int32_t mManageStreamingSensorCount = -1;

  float  mPrvZoomRatio = 1;
  uint32_t mZoomRatioIdleCount = 0;

  // store sensor state.
  SensorMap<SensorState> mvSensorStates;
  // for check switch time
  std::chrono::time_point<std::chrono::system_clock> pre_time;
  // store switching camera id
  std::vector<uint32_t> mvSwitchingIdList;
  // for waiting config done for 3rd party apps
  std::condition_variable mConfigDoneCV;
  bool mb3rdLogicalMulticam = false;
  std::condition_variable mDequeDoneCV;
  bool mRequestReady = false;
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace sensorcontrol
};      // namespace NSCam
#endif  // FEATURE_SENSORCONTROL_SENSORSTATEMANAGER_H_
