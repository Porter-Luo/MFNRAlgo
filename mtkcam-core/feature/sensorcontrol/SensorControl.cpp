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

#define LOG_TAG "mtkcam-SensorControl"

//
#include "feature/sensorcontrol/SensorControl.h"

//
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/metadata/IMetadata.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/feature/sensorcontrol/types.h>
#include <mtkcam-interfaces/feature/sensorcontrol/ISensorControl.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h>
#include <mtkcam-interfaces/thirdparty/core/sensorcontroldecision/ISensorControlDecision.h>
#include <mtkcam-interfaces/hw/utility/ICamsysSensorInfoHelper.h>
#include <mtkcam-interfaces/hw/camsys/P1_dma.h>
#include <mtkcam-interfaces/feature/zoomoverride/IZoomOverrideMgr.h>
//
#include <memory>
#include <string>
#include <utility>
//
#include "SensorStateManager.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SENSOR_CONTROL);

using InstantSensorStatus = NSCam::sensorcontrol::decision::InstantSensorStatus;
using SensorControlResult = NSCam::sensorcontrol::decision::SensorControlResult;
using NSCam::sensorcontrol::decision::SensorControlDecisionIn;
using NSCam::sensorcontrol::decision::SensorControlDecisionOut;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGDC(fmt, arg...) CAM_ULOGM_DECKEY("[%s] " fmt, __FUNCTION__, ##arg)

//
#define MY_LOGV_IF(c, ...) do { if (c) { MY_LOGV(__VA_ARGS__); } } while (0)
#define MY_LOGD_IF(c, ...) do { if (c) { MY_LOGD(__VA_ARGS__); } } while (0)
#define MY_LOGI_IF(c, ...) do { if (c) { MY_LOGI(__VA_ARGS__); } } while (0)
#define MY_LOGW_IF(c, ...) do { if (c) { MY_LOGW(__VA_ARGS__); } } while (0)
#define MY_LOGE_IF(c, ...) do { if (c) { MY_LOGE(__VA_ARGS__); } } while (0)
/******************************************************************************
 *
 ******************************************************************************/
#define CHECK_NOT_NULLPTR(_x_, _errmsg_)    \
  do {                                      \
    if (_x_ == nullptr) {                   \
      MY_LOGE("%s", _errmsg_);              \
      return -1;                            \
    }                                       \
  } while (0);

#define CHECK_OK(_x_, _errmsg_)             \
  do {                                      \
    auto result = _x_;                      \
    if (result != 0) {                      \
      MY_LOGE("%s", _errmsg_);              \
      return result;                        \
    }                                       \
  } while (0);

template<typename T>
static std::string dumpList(std::vector<T> const& v) {
  std::string log;
  for (auto const& i : v) {
    log += std::to_string(i);
    log += " ";
  }
  return log;
}

namespace NSCam {
namespace sensorcontrol {
/******************************************************************************
 *
 ******************************************************************************/
auto ISensorControl::create(const SensorControlCreationInfo &creationInfo)
  -> std::shared_ptr<ISensorControl> {
  return std::make_shared<SensorControl>(creationInfo);
}
/******************************************************************************
 *
 ******************************************************************************/
SensorControl::SensorControl(const SensorControlCreationInfo &creationInfo)
  : ISensorControl(creationInfo),
    mCreationInfo(std::make_shared<SensorControlCreationInfo>(creationInfo)) {
  mLogLevel = NSCam::Utils::Properties::property_get_int32(
                                  "vendor.debug.camera.sensorcontrol", 0);
  mDecisionHardRuleAssertion = NSCam::Utils::Properties::property_get_int32(
                                  "vendor.debug.camera.checkDecisionAssert", 1);
  std::ostringstream oss;
  oss << "sensorIds=";

  // build sensor id list
  mvSensorIds.push_back(mCreationInfo->masterId);
  for (auto const& id : mCreationInfo->slaveIds) {
    mvSensorIds.push_back(id);
  }
  for (auto const id : mvSensorIds) {
    oss << id << " ";
  }

  auto featureModeEntry =
    mCreationInfo->configureSetting->entryFor(MTK_MULTI_CAM_FEATURE_MODE);

  const auto& isHasPhysicalStream = mCreationInfo->isHasPhysicalStream;

  // mb3rdPhysicalMulticam: is using one frame switching
  // if physical stream is existing, we use one frame switching flow
  mb3rdPhysicalMulticam = (isHasPhysicalStream && featureModeEntry.isEmpty()) ||
                          (mCreationInfo->maxStreamingSensorCount == 1);
  if (mLogLevel > 0 && !mb3rdPhysicalMulticam) {
    mb3rdPhysicalMulticam = NSCam::Utils::Properties::property_get_int32(
                                "vendor.debug.camera.sensorcontrol.3rd", 0);
  }
  // skip active-map assertion
  if (mb3rdPhysicalMulticam) {
    mDecisionHardRuleAssertion = false;
    mPhyStreamSensorIds = mCreationInfo->phyStreamSensorIds;
  }

  mb3rdLogicalMulticam = featureModeEntry.isEmpty() &&
      (mCreationInfo->slaveIds.size() >= 1);

  oss << " isHasPhysicalStream=" << isHasPhysicalStream
      << " MTK_MULTI_CAM_FEATURE_MODE=" << !featureModeEntry.isEmpty()
      << " 3rdPhysicalMulticam=" << mb3rdPhysicalMulticam
      << " 3rdLogicalMulticam=" << mb3rdLogicalMulticam
      << " checkDecisionAssertion=" << mDecisionHardRuleAssertion
      << " physicalStreamSensorIds=";
  for (auto const phySensorId : mPhyStreamSensorIds) {
    oss << phySensorId << " ";
  }

  // counter initRequestNum at request time
  int32_t initRequestDefaultNum = 0;
  if (!IMetadata::getEntry<int32_t>(mCreationInfo->configureSetting,
                                    MTK_CONFIGURE_SETTING_INIT_REQUEST,
                                    initRequestDefaultNum)) {
    MY_LOGD("MTK_CONFIGURE_SETTING_INIT_REQUEST not found");
  }

  if (initRequestDefaultNum != 0) {
    MY_LOGD("APP sets init request: %d, force set as 4", initRequestDefaultNum);
    initRequestDefaultNum = 4;  // align HalPolicy
  }

  initRequestNum = NSCam::Utils::Properties::property_get_int32(
                      "vendor.debug.camera.pass1initrequestnum",
                      initRequestDefaultNum);
  oss << " initRequestNum=" << initRequestNum
      << " initRequestDefaultNum=" << initRequestDefaultNum;

  MY_LOGD("%s", oss.str().c_str());

  // initial request time counter
  initRequestCounter = initRequestNum;
}

/******************************************************************************
 *
 ******************************************************************************/
SensorControl::~SensorControl() {}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::evaluateConfiguration(
    SensorControlConfigureParams& params) -> int32_t {
  //
  int32_t masterId = -1;  // need to decide default master sensor id.
  SensorMap<bool>& vLaggingConfigResult = *(params.pNeedLaggingConfigure);
  std::vector<uint32_t>& vPowerOnSensorIds = *(params.pPowerOnSensorIds);
  std::vector<uint32_t>& vPowerOffSensorIds = *(params.pPowerOffSensorIds);
  SensorMap<std::vector<float>>& vAlgoSatCalibratedZoomRatio =
                                 *(params.pAlgoSatCalibratedZoomRatio);


  SensorMap<int> groupMap;
  // std::unordered_map<int32_t, int32_t> exclusiveGroup;
  // for (auto const& item : exclusiveGroup) {
  //   groupMap.emplace(static_cast<int>(item.first), item.second);
  // }
  SensorMap<float> sensorFovMap;
  for (auto const& item : mCreationInfo->cameraInfos) {
    sensorFovMap.emplace(static_cast<int>(item.first), item.second.focalLength);
  }

  // exclusive table construct for use
  auto &exclusiveTable = params.exclusiveTable;
  // group-based exclusive table is tranform to sensor-conflict-based
  // exclusiveTable:
  // for example {{0},{2,3}},
  // result:
  // 0: null (Sensor 0 is not exclusive with any other sensors)
  // 2: 3 (Sensor 2 is exclusive with {3}) "{}" is a set
  // 3: 2
  for (auto &exclusiveSet : exclusiveTable) {
    for (auto &sensorId : exclusiveSet) {
      auto exSet = exclusiveSet;
      exSet.erase(sensorId);
      mExclusiveTable[sensorId].insert(exSet.begin(), exSet.end());
    }
  }

  // log for exclusive table
  if (mLogLevel) {
    MY_LOGD("mLogLevel:%d", mLogLevel);
    for (const auto &[sensorId, exSet] : mExclusiveTable) {
      std::string logExclusiveTable = "{ ";
      for (const auto &ex : exSet) {
        logExclusiveTable += std::to_string(ex) + " ";
      }
      logExclusiveTable += "}";
      MY_LOGD("ExclusiveTable: sensorId(%d), exclusiveSet:%s", sensorId,
              logExclusiveTable.c_str());
    }
  }

  // createUtility need to do after exclusiveTable constructed
  // (before SensorControlDecision init)
  createUtility();
  // decision configuration
  mpDecision->getCalibratedZoomRatioResult(vAlgoSatCalibratedZoomRatio);
  getLaggingConfigureList(vLaggingConfigResult, masterId);
  getPrePowerOnOffSensorList(vLaggingConfigResult, vPowerOnSensorIds,
                             vPowerOffSensorIds);

  // create sensor state manager
  {
    // isCustomZoneCtrl check
    bool isCustomZoneCtrl = false;
    {
      auto masterEntry = mCreationInfo->configureSetting->entryFor(
                          MTK_HALCORE_PHYSICAL_MASTER_ID);
      auto statusEntry = mCreationInfo->configureSetting->entryFor(
                          MTK_HALCORE_PHYSICAL_SENSOR_STATUS);
      isCustomZoneCtrl = !masterEntry.isEmpty() && !statusEntry.isEmpty();
    }

    int32_t maxIdleFrameCount = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.maxIdleFrameCount", 5);

    SensorStateManager::CreationInfo _creationInfo {
      .vSensorId = mvSensorIds,
      .maxOnlineCount = mCreationInfo->maxStreamingSensorCount,
      .loglevel = mLogLevel,
      .vGroupMap = groupMap,
      .maxIdleFrameCount = maxIdleFrameCount,
      .vSensorFovMap = sensorFovMap,
      .isZslMode = mCreationInfo->isZslMode,
      .isCustomZoneCtrl = isCustomZoneCtrl,
      .exclusiveTable = mExclusiveTable
    };
    mpSensorStateManager = std::make_shared<SensorStateManager>(_creationInfo);
    if (!mpSensorStateManager.get()) {
      MY_LOGE("create sensor state manager fail.");
      return -1;
    }
    mpSensorStateManager->setSensorConfigureDone(false);
    // according lagging configure result to set online state to
    // SensorStateManager.
    SensorStatusT status;
    for (auto const& [sensorId, lagging] : vLaggingConfigResult) {
      MY_LOGI("SensorId(%d), lagging(%d)", sensorId, lagging);
      if (lagging) {
        mvWaitConfigureP1Set.emplace(sensorId);
      }
      status = lagging ? SensorStatusT::E_NONE : SensorStatusT::E_STREAMING;
      mpSensorStateManager->setInitSensorOnlineState(sensorId, status);
    }
    mpSensorStateManager->setMasterId(masterId);
    mpSensorStateManager->setIs3rdPhysicalMulticam(mb3rdPhysicalMulticam);
    mpSensorStateManager->setIs3rdLogicalMulticam(mb3rdLogicalMulticam);
  }

  mvLaggingConfigResult = vLaggingConfigResult;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::setPipelineConfigureParams(
    PipelineConfigureParams const& configureParams) -> void {
  auto& vPhysicalMainYuvSize = *(configureParams.pvPhysicalMainYuvSize);
  for (auto const& sensorId : mvSensorIds) {
    auto it = vPhysicalMainYuvSize.find(sensorId);
    if (it != vPhysicalMainYuvSize.end()) {
      auto& vMainYuvSize = it->second;
      MSize yuvSize;
      auto r1Idx = NSCam::camsys::p1dma::toIndex(NSCam::camsys::p1dma::YUV_R1);
      auto r3Idx = NSCam::camsys::p1dma::toIndex(NSCam::camsys::p1dma::YUV_R3);
      if (auto it = vMainYuvSize.find(r1Idx); it != vMainYuvSize.end()) {
        yuvSize = it->second;
        MY_LOGD("Cam:%d, P1MainYUVSize(YUV_R1)", sensorId);
      } else if (auto it = vMainYuvSize.find(r3Idx); it != vMainYuvSize.end()) {
        yuvSize = it->second;
        MY_LOGD("Cam:%d, P1MainYUVSize(YUV_R3)", sensorId);
      } else {
        MY_LOGD("Cam:%d, no mainYUV size, skip", sensorId);
      }
      // set mainYUV size to decision (R1 or R3)
      mpDecision->setP1MainYUVSize(sensorId, yuvSize);
    } else {
      MY_LOGW("Cam:%d, empty vPhysicalMainYuvSize, skip", sensorId);
    }
  }

  // create sensor control behavior manager
  {
    SensorControlBehaviorManager::CreationInfo _creationInfo {
      .logLevel = mLogLevel,
      .vSensorId = mvSensorIds,
      .vSensorMode = mCreationInfo->pvSensorMode,
      .vPhysicalMainYuvSize = *(configureParams.pvPhysicalMainYuvSize),
      .vCameraInfos = mCreationInfo->cameraInfos,
      .isPIPEnable = isPIPModeEnable()
    };
    mpSensorControlBehaviorManager =
        std::make_shared<SensorControlBehaviorManager>(_creationInfo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::evaluateRepeating(
                  RepeatingSensorControlInput const& in,
                  RepeatingSensorControlOutput& out,
                  bool &bIsRepeat) -> int32_t {
  CHECK_NOT_NULLPTR(mpSensorStateManager, "mpSensorStateManager is null");
  CHECK_NOT_NULLPTR(mpDecision, "mpDecision is null");
  CHECK_NOT_NULLPTR(mpSensorControlBehaviorManager,
                    "mpSensorControlBehaviorManager is null");

  // P1ConfigDone update (before queryCachedSensorStatus)
  if (!mvWaitConfigureP1Set.empty()) {
    for (auto iter_wait = mvWaitConfigureP1Set.cbegin();
              iter_wait != mvWaitConfigureP1Set.end(); ) {
      uint32_t sensorId = *iter_wait;
      auto iter_done = std::find(in.vConfigP1DoneSensorIds.begin(),
                                 in.vConfigP1DoneSensorIds.end(), sensorId);
      if (iter_done != in.vConfigP1DoneSensorIds.end()) {
        iter_wait = mvWaitConfigureP1Set.erase(
                      mvWaitConfigureP1Set.find(sensorId));
        MY_LOGDC("R%d: cam%d p1 configure done, configP1DoneSensorIds(%s)",
                  in.requestNo, sensorId,
                  dumpList(in.vConfigP1DoneSensorIds).c_str());
        mpSensorStateManager->updateInstantSensorStatus(
                                sensorId, InstantSensorStatus::kStandby);
      } else {
        iter_wait++;
      }
    }
  }

  NSCam::sensorcontrol::decision::SensorControlDecisionOut decisionOutput;

  // CustomZone with pre-query decision result
  int32_t queryId = -1;
  if (mUseCacheDecision) {
    CAM_ULOGM_ASSERT(!cachedDecisionQueue.empty(),
      "cachedDecisionQueue is empty, check InstantRequest for pre-evaluation!");
    {
      std::lock_guard<std::mutex> _l(lkDecisionCache);
      queryId = cachedDecisionQueue.front().first;
      decisionOutput = cachedDecisionQueue.front().second;
      cachedDecisionQueue.pop();
      MY_LOGD("[req=%d][queryId=%d] use cached decision result",
              in.requestNo, queryId);
    }
  } else {
    NSCam::sensorcontrol::decision::SensorControlDecisionIn decisionInput {
      .requestNo = in.requestNo,
      .globalSetting = in.pAppControl,
      .vPhysicalSetting = in.vPhysicalSetting,
      .vPoweredOnSensorIds = in.vPoweredOnSensorIds,
      .allocShareStreamPoolSize = in.shareStreamPoolAllocSize,
      .captureIntent = in.captureIntent,
      .recordState = in.recordState
    };
    if (!mpSensorStateManager->queryCachedSensorStatus(
          in.requestNo,
          decisionInput.vSensorStatusMap)) {
      MY_LOGE("invalid active map");
    }
    if (!mpDecision->doDecision(decisionInput, decisionOutput)) {
      MY_LOGE("get sensor control decision data fail");
      return -1;
    }
    if (!checkValidDecision(decisionInput, decisionOutput)) {
      CAM_ULOGM_ASSERT(false, "checkValidDecision failed");
      return -1;
    }
  }

  MY_LOGD_IF(mLogLevel > 3 || mUseCacheDecision,
            "[DecisionOut] req=%d %s",
            in.requestNo, toString(decisionOutput).c_str());

  // for initial request,
  // non-lagging sensor should collect 4 requests
  // as streaming sensor until standby is set
  // initRequestNum: 4, first 3 request are initial request
  if (--initRequestCounter > 0) {
    MY_LOGD("[req%d] initRequestCounter(%d)", in.requestNo, initRequestCounter);
    handleInitialRequestSetting(decisionOutput);
  }

  ParsedSensorStateResult parsedSensorStateResult;

  if (!mpSensorStateManager->update(
         in.pAppControl, in.requestNo, in.captureIntent, in.isCapture,
         in.needRawOutput, decisionOutput, parsedSensorStateResult)) {
    CAM_ULOGM_ASSERT(false, "mpSensorStateManager->update failed !");
  }

  auto pSensorControlInfo = std::make_shared<SensorControlInfo>();
  pSensorControlInfo->masterId = parsedSensorStateResult.masterId;
  pSensorControlInfo->awbMasterId = parsedSensorStateResult.awbMasterId;
  pSensorControlInfo->aeMasterId = parsedSensorStateResult.aeMasterId;

  // set 3a-sync previous master id
  pSensorControlInfo->lastestResultMasterSensorId =
                           parsedSensorStateResult.previousMasterId;

  // fill SensorStatusInfo.
  auto pSensorStatusInfo = std::make_shared<SensorStatusInfo>();
  if (pSensorStatusInfo.get()) {
    pSensorStatusInfo->streamOffSensorList =
              parsedSensorStateResult.vNeedOfflineSensorList;
    pSensorStatusInfo->streamOnSensorList =
              parsedSensorStateResult.vNeedOnlineSensorList;
    pSensorStatusInfo->pauseSensorList =
              parsedSensorStateResult.vGotoStandbySensorIdList;
    pSensorStatusInfo->resumeSensorList =
              parsedSensorStateResult.vResumeSensorIdList;
    pSensorStatusInfo->streamingSensorList =
              parsedSensorStateResult.vStreamingSensorIdList;
    pSensorStatusInfo->activeSensorList =
              parsedSensorStateResult.vActiveSensorIdList;
    pSensorStatusInfo->needConfigP1List = mvNeedConfigP1List;
    pSensorStatusInfo->useSeamlessModeSensorList =
              parsedSensorStateResult.vUseSeamlessModeSensorList;
    pSensorStatusInfo->sensorScenarios =
              parsedSensorStateResult.vSensorScenario;
  }

  // update success, fill data to RequestSensorControlOutput.
  out.pSensorControlInfo = pSensorControlInfo;
  // out.pPhysicalCropControlInfo = pPhysicalCropControlInfo;
  out.pSensorStatusInfo = pSensorStatusInfo;

  // vse + sensorcontrol pre-evaluation
  if (mUseCacheDecision) {
    CAM_ULOGM_ASSERT(queryId != -1, "invalid to clear, queryId=%d", queryId);
    MY_LOGD("queryId=%d try clean cache", queryId);
    if (!mpSensorStateManager->cleanCachedSensorStatus(queryId)) {
      MY_LOGE("cleanCachedSensorStatus failed.");
    }
  } else {
    if (!mpSensorStateManager->cleanCachedSensorStatus(in.requestNo)) {
      MY_LOGE("cleanCachedSensorStatus failed.");
    }
  }

  // check (decisionOutput && parsedSensorStateResult) change or not
  bool bDecisionEqual = (decisionOutput == mLastDecisionOutput);
  bool bSensorStateEqual = (parsedSensorStateResult ==
                            mLastParsedSensorStateResult);

  if (bDecisionEqual &&
      bSensorStateEqual &&
      /* share buffer state should be stable */
      (eShareBufferAllocState == ShareBufferStateType::E_IDLE &&
      !mIsShareBufferPoolReleaseDone)) {
    bIsRepeat = true;
  } else {
    bIsRepeat = false;
  }

  mLastDecisionOutput = decisionOutput;
  mLastParsedSensorStateResult = parsedSensorStateResult;
  MY_LOGD("bDecisionEqual(%d) bSensorStateEqual(%d)",
          bDecisionEqual, bSensorStateEqual);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::evaluateRequest(
                  RequestSensorControlInput const& in,
                  RequestSensorControlOutput& out) -> int32_t {
  CHECK_NOT_NULLPTR(mpSensorStateManager, "mpSensorStateManager is null");
  CHECK_NOT_NULLPTR(mpDecision, "mpDecision is null");
  CHECK_NOT_NULLPTR(mpSensorControlBehaviorManager,
                    "mpSensorControlBehaviorManager is null");
  {
    auto curPoolSize = in.shareStreamPoolAllocSize;
    float fTargetPoolSize = static_cast<float>(mPrvHintMinSharedStreamPoolSize);
    mIsShareBufferPoolReleaseDone = false;
    auto curState = eShareBufferAllocState;
    if (curPoolSize == fTargetPoolSize &&
        curState != ShareBufferStateType::E_IDLE) {
      if (curState == ShareBufferStateType::E_RELEASE) {
        mIsShareBufferPoolReleaseDone = true;
      }
      eShareBufferAllocState = ShareBufferStateType::E_IDLE;
      MY_LOGD("ShareBufferPool curr %.2f, target %.2f, state %d->%d, done %d!!",
             curPoolSize, fTargetPoolSize, curState, eShareBufferAllocState,
             mIsShareBufferPoolReleaseDone);
    }
  }

  std::vector<uint32_t> hintBufferReleaseSensorIdList;
  {
    IMetadata::IEntry entry =
        in.pAppControl->entryFor(MTK_HALCORE_FLUSH_BUFFER_CACHE);
    for (int i = 0; i < entry.count(); i++) {
      uint32_t sensorId = entry.itemAt(i, NSCam::Type2Type<MINT32>());
      hintBufferReleaseSensorIdList.push_back(sensorId);
    }
  }

  decision::SensorControlDecisionOut &decisionOutput
    = mLastDecisionOutput;
  ParsedSensorStateResult &parsedSensorStateResult
    = mLastParsedSensorStateResult;

  auto targetPoolSize = parsedSensorStateResult.hintMinSharedStreamPoolSize;
  if (mPrvHintMinSharedStreamPoolSize > 0) {
    auto curState = eShareBufferAllocState;
    if (mPrvHintMinSharedStreamPoolSize > targetPoolSize) {
      eShareBufferAllocState = ShareBufferStateType::E_RELEASE;
    } else if (mPrvHintMinSharedStreamPoolSize < targetPoolSize) {
      eShareBufferAllocState = ShareBufferStateType::E_ALLOC;
    }

    if (mPrvHintMinSharedStreamPoolSize != targetPoolSize) {
      MY_LOGD("ShareBufferPool target %d->%d, state %d->%d!!",
               mPrvHintMinSharedStreamPoolSize, targetPoolSize,
               curState, eShareBufferAllocState);
    }
  }
  mPrvHintMinSharedStreamPoolSize = targetPoolSize;

  SensorControlBehaviorManager::Request data {
    .parsedResult = &parsedSensorStateResult,
    .requestNo = in.requestNo,
    .appControl = in.pAppControl,
    .masterId = parsedSensorStateResult.masterId,
    .zoomRatio = decisionOutput.fZoomRatio,
    .focusDistance = decisionOutput.fFocusDistance,
    .enableSyncAf =
        (mFeatureMode == MTK_MULTI_CAM_FEATURE_MODE_VSDOF) ? true : false,
    .isMtkDecision = decisionOutput.bIsMtkDecision
  };
  auto pSensorControlInfo = std::make_shared<SensorControlInfo>();
  auto pPhysicalCropControlInfo = std::make_shared<PhysicalCropControlInfo>();
  if (mpSensorControlBehaviorManager->update(
                                        pSensorControlInfo,
                                        pPhysicalCropControlInfo,
                                        data)) {
    // set master id
    pSensorControlInfo->requestNo = in.requestNo;
    pSensorControlInfo->zoomRatio = decisionOutput.fZoomRatio;
    pSensorControlInfo->masterId = parsedSensorStateResult.masterId;
    pSensorControlInfo->awbMasterId = parsedSensorStateResult.awbMasterId;
    pSensorControlInfo->aeMasterId = parsedSensorStateResult.aeMasterId;

    // set 3a-sync previous master id
    pSensorControlInfo->lastestResultMasterSensorId =
                          parsedSensorStateResult.previousMasterId;
    pSensorControlInfo->previousAwbMasterId =
                          parsedSensorStateResult.previousAwbMasterId;
    pSensorControlInfo->previousAeMasterId =
                          parsedSensorStateResult.previousAeMasterId;
    pSensorControlInfo->previousSync3AMasterId =
                          parsedSensorStateResult.previousSync3AMasterId;

    // CustomZone sync3a master
    pSensorControlInfo->decisionDecidedMinSharedStreamPoolSize =
                          decisionOutput.hintMinShareStreamPoolSize;
    pSensorControlInfo->customSync3AMasterId =
                          parsedSensorStateResult.customSync3AMasterId;
    pSensorControlInfo->hintMinSharedStreamPoolSize =
                   parsedSensorStateResult.hintMinSharedStreamPoolSize;
    pSensorControlInfo->bIsShareBufferPoolReleaseDone =
                                         mIsShareBufferPoolReleaseDone;
    pSensorControlInfo->hintBufferReleaseSensorList =
                                         hintBufferReleaseSensorIdList;
    pSensorControlInfo->isZoomRatioStable =
                parsedSensorStateResult.isZoomRatioStable;
    pSensorControlInfo->zoomRatioIdleCount =
                parsedSensorStateResult.zoomRatioIdleCount;
    pSensorControlInfo->bIs3rdPhysicalMulticam = mb3rdPhysicalMulticam;
    pSensorControlInfo->bIsMtkDecision = decisionOutput.bIsMtkDecision;

    // fill SensorStatusInfo.
    auto pSensorStatusInfo = std::make_shared<SensorStatusInfo>();
    if (pSensorStatusInfo.get()) {
      pSensorStatusInfo->streamOffSensorList =
                parsedSensorStateResult.vNeedOfflineSensorList;
      pSensorStatusInfo->streamOnSensorList =
                parsedSensorStateResult.vNeedOnlineSensorList;
      pSensorStatusInfo->pauseSensorList =
                parsedSensorStateResult.vGotoStandbySensorIdList;
      pSensorStatusInfo->resumeSensorList =
                parsedSensorStateResult.vResumeSensorIdList;
      pSensorStatusInfo->streamingSensorList =
                parsedSensorStateResult.vStreamingSensorIdList;
      pSensorStatusInfo->activeSensorList =
                parsedSensorStateResult.vActiveSensorIdList;
      pSensorStatusInfo->lowFpsSensorList =
                parsedSensorStateResult.vLowFpsSensorIdList;
      pSensorStatusInfo->lowFpsRangeList =
                parsedSensorStateResult.vSensorLowFpsRange;
      pSensorStatusInfo->prvLowFpsSensorList = mPrvLowFpsSensorList;
      pSensorStatusInfo->lastestResultStreamingSensorIdList =
                parsedSensorStateResult.vStreamingSensorIdList;
      pSensorStatusInfo->standbySensorList =
                parsedSensorStateResult.vStandbySensorIdList;
      pSensorControlInfo->isSuspendAbort =
                parsedSensorStateResult.isSuspendAbort;
      // unused: pSensorStatusInfo->needPowerOffSensorList;
      pSensorStatusInfo->needPowerOnSensorList =
                parsedSensorStateResult.vNeedPowerOnSensorList;
      pSensorStatusInfo->needConfigP1List = mvNeedConfigP1List;
      pSensorStatusInfo->useSeamlessModeSensorList =
                parsedSensorStateResult.vUseSeamlessModeSensorList;
      pSensorStatusInfo->sensorScenarios =
                parsedSensorStateResult.vSensorScenario;
      pSensorStatusInfo->unavailableSensorList =
                generateUnavailableSensorList(parsedSensorStateResult);
      pSensorStatusInfo->resumeDoneList =
                parsedSensorStateResult.vResumeDoneList;

      mPrvLowFpsSensorList =
                parsedSensorStateResult.vLowFpsSensorIdList;
    }

    // update success, fill data to RequestSensorControlOutput.
    out.pSensorControlInfo = pSensorControlInfo;
    out.pPhysicalCropControlInfo = pPhysicalCropControlInfo;
    out.pSensorStatusInfo = pSensorStatusInfo;
    out.pParamsFromMtkSatToPreTpi =
      std::make_shared<SAT_PARAMS_FROM_SENSOR_CONTROL_TO_PRE_TPI>(
        decisionOutput.paramsFromMtkSatToPreTpi);
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::flush() -> void {
  //
  if (mpSensorStateManager.get()) {
    mpSensorStateManager->flush();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::createUtility() -> void {
  // create decision
  {
    if (mCreationInfo.get()) {
      mFeatureMode = parseFeatureMode();
      // for multicam case:
      // zoom:  configure 1 sensor
      // vsdof: configure 2 sensors
      // 3rd-party: configure 1 sensor (power-on all & 1-frame-switch)
      int32_t configureStreamingSensorCount = 1;
      if (mFeatureMode == MTK_MULTI_CAM_FEATURE_MODE_VSDOF) {
        configureStreamingSensorCount = 2;
      }

      using SensorSettingT =
              SensorControlDecisionT::CreationInfo::SensorSetting;
      SensorMap<SensorSettingT> sensorSetting;
      auto pCamsysSensorInfoHelper =
            utility::ICamsysSensorInfoHelper::getInstance();
      for (auto const& id : mvSensorIds) {
        uint32_t sensorMode = -1;
        auto iter = mCreationInfo->pvSensorMode.find(id);
        if (iter != mCreationInfo->pvSensorMode.end()) {
          sensorMode = iter->second;
        } else {
          MY_LOGE("cam%d: cannot get sensor mode", id);
        }
        MSize sensorSize;
        int32_t fps = 0;
        if (pCamsysSensorInfoHelper->
            getSensorSize(id, sensorMode, sensorSize) &&
            pCamsysSensorInfoHelper->getSensorFps(id, sensorMode, fps)) {
          SensorSettingT setting {
            .size = sensorSize,
            .fps = static_cast<uint32_t>(fps),
          };
          sensorSetting.emplace(id, std::move(setting));
        } else {
          MY_LOGE("cam%d: create sensorSetting failed", id);
        }
      }
      SensorControlDecisionT::CreationInfo _creationInfo {
        .configureSetting = mCreationInfo->configureSetting,
        .cameraInfoMap = mCreationInfo->cameraInfos,
        .featureMode = mFeatureMode,
        .configureStreamingSensorCount = configureStreamingSensorCount,
        .maxStreamingSensorCount = mCreationInfo->maxStreamingSensorCount,
        .masterSensorId = mCreationInfo->masterId,
        .slaveSensorIds = mCreationInfo->slaveIds,
        .timestamp = mCreationInfo->configureTimestamp,
        .hasVideoConsumer = mCreationInfo->hasVideoConsumer,
        .hasVideo4K = mCreationInfo->hasVideo4K,
        .reqFps = mCreationInfo->reqFps,
        .videoImageSize = mCreationInfo->videoImageSize,
        .sensorSettings = sensorSetting,
        .vSeamlessSupportedSensorIds =
            mCreationInfo->vSeamlessSupportedSensorIds,
        .supportedScenarioFeatures = mCreationInfo->supportedScenarioFeatures,
        .b3rdPhysicalMulticam = mb3rdPhysicalMulticam,
        .b3rdLogicalMulticam = mb3rdLogicalMulticam,
        .phyStreamSensorIds = mCreationInfo->phyStreamSensorIds,
        .satDbParam = mCreationInfo->satDbParam,
        .bIsEisOn = mCreationInfo->isEisOn,
        .sensorAllPossibleScenarios = mCreationInfo->sensorAllPossibleScenarios,
      };
      MY_LOGI("configureStreamingSensorCount(%d) maxStreamingSensorCount(%d)",
              configureStreamingSensorCount,
              mCreationInfo->maxStreamingSensorCount);
      MY_LOGI("hasVideoConsumer(%d) hasVideo4K(%d) videoImageSize(%dx%d)"
              " reqFps(%d)",
              mCreationInfo->hasVideoConsumer,
              mCreationInfo->hasVideo4K,
              mCreationInfo->videoImageSize.w,
              mCreationInfo->videoImageSize.h,
              mCreationInfo->reqFps);
      // todo: need set parameters.
      mpDecision = SensorControlDecisionT::create(_creationInfo);
      // set exclusive table to sensor control decision
      mpDecision->getExclusiveTable(mExclusiveTable);
      if (!mpDecision.get()) {
        MY_LOGD("create decision fail.");
      } else {
        mpDecision->init();
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::parseFeatureMode() -> int32_t {
  CHECK_NOT_NULLPTR(mCreationInfo, "null configure parameters");
  CHECK_NOT_NULLPTR(mCreationInfo->configureSetting, "null configureSetting");
  // default use ZOOM as feature mode
  int32_t featureMode = MTK_MULTI_CAM_FEATURE_MODE_ZOOM;
  IMetadata::getEntry<MINT32>(mCreationInfo->configureSetting,
                              MTK_MULTI_CAM_FEATURE_MODE,
                              featureMode);
  featureMode = Utils::Properties::property_get_int32(
                            "vendor.camera.forceFeatureMode", featureMode);
  MY_LOGD_IF(mLogLevel >= 1, "featureMode(%d)", featureMode);
  return featureMode;
}


/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::isPIPModeEnable() -> bool {
  CHECK_NOT_NULLPTR(mCreationInfo, "null configure parameters");
  CHECK_NOT_NULLPTR(mCreationInfo->configureSetting, "null configureSetting");

  auto const& entryPipDevices = mCreationInfo->configureSetting->entryFor(
                                  MTK_STREAMING_FEATURE_PIP_DEVICES);

  bool pip_prop = Utils::Properties::property_get_bool(
                        "vendor.camera.pip.enable", 0);

  MY_LOGD_IF(mLogLevel,
    "PipDevices count(%d), pip_prop(%d)", entryPipDevices.count(), pip_prop);

  if (!entryPipDevices.isEmpty() || pip_prop) {
    return true;
  } else {
    return false;
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::getLaggingConfigureList(
    SensorMap<bool> &vLaggingConfigureList,
    int32_t &masterId) -> bool {
  CHECK_NOT_NULLPTR(mpDecision, "mpDecision is null");
  return mpDecision->getLaggingConfigureResult(masterId, vLaggingConfigureList);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::getPrePowerOnOffSensorList(
    const SensorMap<bool>& vLaggingConfigureList,
    std::vector<uint32_t>& vPowerOnSensorList,
    std::vector<uint32_t>& vPowerOffSensorList __unused) -> bool {
  // 3rd party power-on all sensors
  if (mb3rdPhysicalMulticam || mb3rdLogicalMulticam) {
    vPowerOnSensorList.push_back(mCreationInfo->masterId);
    for (const auto& id : mCreationInfo->slaveIds) {
      vPowerOnSensorList.push_back(id);
    }
    return true;
  }

  CHECK_NOT_NULLPTR(mpDecision, "mpDecision is null");
  mpDecision->getPrePowerOnSensorList(vPowerOnSensorList);
  mpDecision->getPrePowerOffSensorList(vPowerOffSensorList);

  auto outputLog = [](auto vec, const char *name) {
    if (!vec.empty()) {
      std::string dumpstr;
      for (auto const &id : vec) {
        dumpstr = dumpstr + std::to_string(id) + ' ';
      }
      MY_LOGI("%s: %s", name, dumpstr.c_str());
    }
  };

  outputLog(vPowerOnSensorList, "config decision(powerOn)");
  outputLog(vPowerOffSensorList, "config decision(powerOff)");

  // default power-on check, non-lagging sensor should power-on
  for (const auto& [sensorId, lagging] : vLaggingConfigureList) {
    if (!lagging &&
        !isContainSensor(sensorId, vPowerOnSensorList) &&
        !isContainSensor(sensorId, vPowerOffSensorList)) {
      vPowerOnSensorList.push_back(sensorId);
    }
    CAM_ULOGM_ASSERT(
        !(!lagging && isContainSensor(sensorId, vPowerOffSensorList)),
        "[CHECK_POWERON] cam%d cannot set non-lagging config and power off,"
        "lagging:%d ", sensorId, lagging);
  }

  // check valid control
  for (const auto &sensorId : vPowerOnSensorList) {
    CAM_ULOGM_ASSERT(!(isContainSensor(sensorId, vPowerOffSensorList)),
                     "[CHECK_POWERON] cam%d cannot set power on and off",
                     sensorId);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::checkValidDecision(
    decision::SensorControlDecisionIn const& decisionIn,
    decision::SensorControlDecisionOut const& decisionOut) -> bool {
  bool isCheckPass = true;
  uint32_t requestNo = decisionIn.requestNo;
  SensorMap<InstantSensorStatus> const& activeMap = decisionIn.vSensorStatusMap;

  // 1. streaming sensor should be powered-on or try to power-on
  auto const vPoweredOnSensorIds = decisionIn.vPoweredOnSensorIds;
  auto const vNeedPowerOnSensorIds = decisionOut.vNeedPowerOnSensorIds;
  for (auto const& [id, pScResult] : decisionOut.vResult) {
    if (pScResult->iSensorControl == SensorStatusT::E_STREAMING &&
        !isContainSensor(id, vPoweredOnSensorIds) &&
        !isContainSensor(id, vNeedPowerOnSensorIds)) {
      CAM_ULOGM_ASSERT(false,
        "[CHECK_POWERON] r%u::cam%d should set power-on.", requestNo, id);
      isCheckPass &= false;
    }
  }

  // 2. uninit status with streaming control will trigger P1 config.
  //    currently not support 3rd decision to decide P1 configure timing.
  mvNeedConfigP1List.clear();
  for (auto const& [sensorId, pScResult] : decisionOut.vResult) {
    auto instant_status = activeMap.at(sensorId);
    if (pScResult->iSensorControl == SensorStatusT::E_STREAMING &&
        instant_status == InstantSensorStatus::kUninit) {
      mvNeedConfigP1List.push_back(sensorId);
      if (!mb3rdPhysicalMulticam) {
        const_cast<SensorControlResult*>(pScResult.get())->iSensorControl
            = SensorStatusT::E_STANDBY;
        MY_LOGW(
          "[CHECK_INIT_P1] r%u::cam%d uninit can't be streaming, force standby."
          " (configure P1 ..)",
          requestNo, sensorId);
      } else {
        MY_LOGW(
          "[CHECK_INIT_P1] r%u::cam%d need config p1",
          requestNo, sensorId);
      }
    }
  }

  // 3. master must exist and should be set streaming
  bool valid_master = false;
  uint32_t masterId = INVALID_SENSOR_ID;
  SensorStatusT masterStatus = SensorStatusT::E_NONE;
  for (auto const& [sensorId, pScResult] : decisionOut.vResult) {
    if (pScResult->isMaster) {
      masterId = sensorId;
      masterStatus = pScResult->iSensorControl;
      if (masterStatus == SensorStatusT::E_STREAMING) {
        valid_master = true;
        break;
      }
    }
  }
  CAM_ULOGM_ASSERT(valid_master,
    "[CHECK_MASTER] "
    "r=%u master=%d decision=%s => master should exist and streaming.",
    requestNo, masterId, getSensorStatusName(masterStatus).c_str());

  // for 3rd-party, using instant-switch which doesn't check active map
  if (!mDecisionHardRuleAssertion) {
    return isCheckPass;
  }

  // 4. check active-map assertion cases
  //   (1) master preview should be streaming-ready.
  //   (2) sensor status control is valid till instant status is stable.
  //       forbidden behaviors:
  //       - sensor is kTransitionToStandby, but user tries to streaming
  //       - sensor is kTransitionToStreaming, but user tries to standby
  //
  for (auto const& [sensorId, pScResult] : decisionOut.vResult) {
    auto instant_status = activeMap.at(sensorId);
    if (pScResult->isMaster &&
        instant_status != InstantSensorStatus::kStreaming) {
      CAM_ULOGM_ASSERT(false,
        "[CHECK_ACTIVEMAP_MASTER] "
        "r%u::cam%d should be streaming in active map. (failed:%s)",
        requestNo, sensorId, getSensorStatusName(instant_status).c_str());
      isCheckPass &= false;
    }
    if (pScResult->iSensorControl == SensorStatusT::E_STREAMING &&
        instant_status == InstantSensorStatus::kTransitionToStandby) {
      CAM_ULOGM_ASSERT(false,
        "[CHECK_ACTIVEMAP] "
        "r%u::cam%d transition can't be streaming. (failed:%s)",
        requestNo, sensorId, getSensorStatusName(instant_status).c_str());
      isCheckPass &= false;
    }
    if (pScResult->iSensorControl == SensorStatusT::E_STANDBY &&
        instant_status == InstantSensorStatus::kTransitionToStreaming) {
      CAM_ULOGM_ASSERT(false,
        "[CHECK_ACTIVEMAP] "
        "r%u::cam%d transition can't be standby. (failed:%s)",
        requestNo, sensorId, getSensorStatusName(instant_status).c_str());
      isCheckPass &= false;
    }
  }


  // 5. Exclusive-sensors cannot streaming at the same time
  std::vector<SensorId_T> streamingSensors;
  for (auto const& [sensorId, pScResult] : decisionOut.vResult) {
    if (pScResult->iSensorControl == SensorStatusT::E_STREAMING) {
      streamingSensors.push_back(sensorId);
    }
  }
  for (auto itr = streamingSensors.begin();
       itr != streamingSensors.end(); itr++) {
    if (!mExclusiveTable.count(*itr)) {
      continue;
    }
    const auto &exclusiveSet = mExclusiveTable.at(*itr);
    auto check = std::find_if(itr + 1, streamingSensors.end(), [&](auto &val) {
      return exclusiveSet.count(val);
    });
    if (check != streamingSensors.end()) {
      CAM_ULOGM_ASSERT(false,
                       "[CHECK_SENSOR_CONTROL] 2 Streaming Sensor Control are "
                       "included in ExclusiveTable{%d,%d}",
                       *itr, *check);
      isCheckPass &= false;
    }
  }

  return isCheckPass;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::handleInitialRequestSetting(
      decision::SensorControlDecisionOut& decisionOut) -> bool {
  // initial request, non-lagging must set as streaming
  auto const& laggingMap = mvLaggingConfigResult;
  for (auto const& [sensorId, lagging] : laggingMap) {
    if (!lagging) {
      auto& rSensorStatus = decisionOut.vResult.at(sensorId)->iSensorControl;
      if (rSensorStatus != SensorStatusT::E_STREAMING) {
        MY_LOGD("[cam%d] initial request force streaming", sensorId);
        rSensorStatus = SensorStatusT::E_STREAMING;
      }
    }
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::generateUnavailableSensorList(
      ParsedSensorStateResult const& parsedSensorStateResult)
      -> std::vector<uint32_t> {
  std::vector<uint32_t> unavailableSensorList;
  // mark sensors which aren't able to show preview for this request
  auto& vStreamingList = parsedSensorStateResult.vStreamingSensorIdList;
  for (auto const& sensorId : mvSensorIds) {
    if (!isContainSensor(sensorId, vStreamingList)) {
      unavailableSensorList.push_back(sensorId);
    }
  }
  return std::move(unavailableSensorList);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::isContainSensor(uint32_t sensorId,
                                    std::vector<uint32_t> const& vec) -> bool {
  auto iter = std::find(vec.begin(), vec.end(), sensorId);
  return (iter != vec.end()) ? true : false;
};

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onConfigureDone() -> void {
  if (mpSensorStateManager.get()) {
    mpSensorStateManager->setSensorConfigureDone(true);
    MY_LOGD("configure done");
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onFrameMasterId(uint32_t const& id) -> void {
  if (mpSensorStateManager.get()) {
    mpSensorStateManager->onFrameMasterId(id);
    MY_LOGD_IF(mLogLevel, "update latest master id(%" PRIu32 ")", id);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onSwitchSensorDone() -> void {
  MY_LOGD("switch sensor done");
  // need wait pipeline implement hal metadata setting ready
  if (mpSensorStateManager.get()) {
    mpSensorStateManager->onSensorSwitchDone();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onUpdateCompleteRequest(uint32_t const& reqNo) -> void {
  if (mpSensorStateManager.get()) {
    mpSensorStateManager->onUpdateCompleteRequest(reqNo);
    MY_LOGD_IF(mLogLevel >= 2, "Req(%" PRIu32 ") complete", reqNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onNextCapture(uint32_t const& reqNo) -> void {
  if (mpSensorStateManager.get()) {
    mpSensorStateManager->onNextCapture(reqNo);
    MY_LOGD("on next capture(%" PRIu32 ")", reqNo);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onAfStateChanged(uint32_t const& reqNo,
  uint32_t const& state) -> void {
  if (mpSensorStateManager.get()) {
    mpSensorStateManager->onAfStateChanged(reqNo, state);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onSensorCallbackStatus(
        uint32_t reqNo,
        uint32_t sensorId,
        SensorResult::SensorResultType cbType) -> void {
  if (mpSensorStateManager.get()) {
    mpSensorStateManager->onSensorCallbackStatus(reqNo, sensorId, cbType);
    MY_LOGD_IF(mLogLevel, "[req%d::cam%d] cbType(%d)",
               reqNo, sensorId, static_cast<int32_t>(cbType));
  }
};

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onGetCurrentActiveSensorMap(
        SensorMap<int32_t>& activeSensorMap) -> bool {
  SensorMap<InstantSensorStatus> vSensorStatusMap;
  if (!mpSensorStateManager->queryCurrentSensorStatus(vSensorStatusMap)) {
    MY_LOGE("invalid active map");
    return false;
  } else {
    for (auto const& [sensorId, eStatus] : vSensorStatusMap) {
      // map transistion low to high to transistion to streaming
      auto status = eStatus;
      if (status == InstantSensorStatus::kTransistionLowFpsToStreaming) {
        status = InstantSensorStatus::kTransitionToStreaming;
      }
      activeSensorMap.insert({sensorId, static_cast<uint32_t>(status)});
    }
    return true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onPreEvaluateDecision(
        SensorControlInstantParam const& input,
        std::vector<uint32_t>& decisionSensorList) -> bool {
  if (!mUseCacheDecision) {
    mUseCacheDecision = true;
    MY_LOGD("enable mUseCacheDecision");
  }

  auto parseStreamingList = [&](decision::SensorControlDecisionOut const& out,
                                std::vector<uint32_t>& result) -> bool {
    //
    decisionSensorList.clear();
    std::vector<uint32_t> slaves;
    for (auto const& [sensorId, pResult] : out.vResult) {
      if (pResult && pResult->iSensorControl == SensorStatusT::E_STREAMING) {
        if (pResult->isMaster) {
          result.push_back(sensorId);  // first element is master
        } else {
          slaves.push_back(sensorId);
        }
      }
    }
    result.insert(result.end(), slaves.begin(), slaves.end());
    return true;
  };


  if (!mpDecision) {
    MY_LOGE("sensorcontrol decision instance not found.");
    return false;
  } else {
    decision::SensorControlDecisionOut decisionOutput;
    decision::SensorControlDecisionIn decisionInput {
      .requestNo = mDecisionQueryId,
      .globalSetting = input.settings,
      .vPoweredOnSensorIds = input.poweredOnSensorIds,
      .allocShareStreamPoolSize = input.shareStreamPoolAllocSize,
      .captureIntent = input.capIntent,
      // .recordState = in.recordState
      // .vPhysicalSetting = in.vPhysicalSetting,
    };

    // query active map and cached in SensorStatusManager by mDecisionQueryId
    if (!mpSensorStateManager->queryCachedSensorStatus(
          mDecisionQueryId,
          decisionInput.vSensorStatusMap)) {
      MY_LOGE("invalid active map");
      return false;
    }

    if (mpDecision->doDecision(decisionInput, decisionOutput)) {
      // check valid decision at pre-evaluation stage
      if (!checkValidDecision(decisionInput, decisionOutput)) {
        CAM_ULOGM_ASSERT(false, "checkValidDecision failed");
        return false;
      } else {
        std::lock_guard<std::mutex> _l(lkDecisionCache);
        parseStreamingList(decisionOutput, decisionSensorList);
        MY_LOGD("[queryId=%d] streamingSensorList=(%s)",
                mDecisionQueryId, dumpList(decisionSensorList).c_str());
        cachedDecisionQueue.push({mDecisionQueryId, decisionOutput});
        mDecisionQueryId++;
        return true;
      }
    } else {
      MY_LOGE("sensorcontrol decision prequery failed.");
      return false;
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorControl::onUpdateZoomOverrideCropRegion(
    IMetadata const *pAppMeta,
    const std::unordered_map<uint32_t, uint64_t> &streamIdMapping) -> bool {
  auto zoomOverrideMgr = Feature::IZoomOverrideMgr::getInstance();
  if (zoomOverrideMgr.get()) {
    auto cropEntry = pAppMeta->entryFor(MTK_HALCORE_ZOOM_OVERRIDE_CROP_REGION);
    MY_LOGD("cropEntry count:%d", cropEntry.count());
    zoomOverrideMgr->storeOverrideSetting(pAppMeta, streamIdMapping);
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace sensorcontrol
};  // namespace NSCam
