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

#define LOG_TAG "mtkcam-SensorStateManager"

#include "feature/sensorcontrol/SensorStateManager.h"
//
#include <algorithm>
#include <memory>
#include <string>
#include <vector>
#include <utility>
//
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_DEVICE);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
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

namespace NSCam {
namespace sensorcontrol {
/******************************************************************************
 *
 ******************************************************************************/
SensorStateManager::SensorStateManager(
  const SensorStateManager::CreationInfo& creationInfo) :
  mStaticInfo(
    std::make_shared<SensorStateManager::CreationInfo>(creationInfo)) {
  for (size_t i = 0; i < mStaticInfo->vSensorId.size(); i++) {
    auto sensorState = SensorStateType::E_ONLINE;
    auto sensorOnlineStatus = SensorStatusT::E_STANDBY;

    if (i > (mStaticInfo->maxOnlineCount - 1)) {
        sensorState = SensorStateType::E_OFFLINE;
        sensorOnlineStatus = SensorStatusT::E_NONE;
    }
    SensorState s = {
        .eSensorState = sensorState,
        .eSensorOnlineStatus = sensorOnlineStatus,
        .iIdleCount = 0
    };
    mvSensorStateList.insert({mStaticInfo->vSensorId[i], std::move(s)});
    mvResumeDoneList.insert({mStaticInfo->vSensorId[i], false});
  }

  mManageStreamingSensorCount = 2;
  if (mStaticInfo->isCustomZoneCtrl) {
    mManageStreamingSensorCount = mStaticInfo->maxOnlineCount;
  }
  std::string dbgString = "vendor.debug.camera.manageStreamingSensorCount";
  mManageStreamingSensorCount = NSCam::Utils::Properties::property_get_int32(
      dbgString.c_str(), mManageStreamingSensorCount);

  MY_LOGD("mManageStreamingSensorCount(%d) maxIdleFrameCount(%d)",
          mManageStreamingSensorCount, mStaticInfo->maxIdleFrameCount);


  // create sensor status updater
  mpSensorStatusUpdater =
      std::make_unique<SensorStatusUpdater>(mStaticInfo->vSensorId,
                                            mStaticInfo->loglevel);
}

/******************************************************************************
 *
 ******************************************************************************/
SensorStateManager::~SensorStateManager() {}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setSensorConfigureDone(
  bool flag) -> void {
  std::unique_lock <std::mutex> _lk(mConfigDoneLock);
  mbConfigDone = flag;
  if (flag == true) {
    mConfigDoneCV.notify_all();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setInitSensorOnlineState(
  uint32_t const& id,
  SensorStatusT status) -> void {
  auto iter = mvSensorStateList.find(id);
  if (iter != mvSensorStateList.end()) {
    if (status == iter->second.eSensorOnlineStatus)
      return;

    if (status == SensorStatusT::E_STREAMING) {
      iter->second.eSensorState = SensorStateType::E_ONLINE;
      iter->second.eSensorOnlineStatus = SensorStatusT::E_STREAMING;
      // for streaming case, it has to add to streaming list for init case.
      auto it = std::find(mLastUpdateData.vStreamingSensorIdList.begin(),
                          mLastUpdateData.vStreamingSensorIdList.end(),
                          id);
      if (it == mLastUpdateData.vStreamingSensorIdList.end()) {
          mLastUpdateData.vStreamingSensorIdList.push_back(id);
          MY_LOGD("init streaming sensor(%d)", id);
      }
      mpSensorStatusUpdater->updateStatus(id,
                                          InstantSensorStatus::kStreaming);

    } else if (status == SensorStatusT::E_STANDBY) {
      iter->second.eSensorState = SensorStateType::E_ONLINE;
      iter->second.eSensorOnlineStatus = SensorStatusT::E_STANDBY;
      mpSensorStatusUpdater->updateStatus(id,
                                          InstantSensorStatus::kStandby);

    } else if (status == SensorStatusT::E_NONE) {
      iter->second.eSensorState = SensorStateType::E_OFFLINE;
      iter->second.eSensorOnlineStatus = SensorStatusT::E_NONE;
      mpSensorStatusUpdater->updateStatus(id,
                                          InstantSensorStatus::kUninit);
    }

    iter->second.iIdleCount = 0;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::onFrameMasterId(
  int32_t sensorId) -> void {
  setMasterId(sensorId);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setMasterId(
  int32_t sensorId) -> void {
  auto oldMaster = mLastUpdateData.masterId;
  if (sensorId == -1) {
    MY_LOGW("invalid id(%d)", sensorId);
    return;
  }
  if (mLastUpdateData.masterId == -1) {
    MY_LOGD("set initial masterId(%d)", sensorId);
    mLastUpdateData.masterId = sensorId;
  }
  // the callback sensor means current active master from pipeline result.
  // if switching is frequently fast, it can be un-matched with previous master
  // else {
  //   mLastUpdateData.masterId = sensorId;
  // }
  bool isMasterChanged = (oldMaster != sensorId) ? true : false;
  MY_LOGD_IF(isMasterChanged,
            "update active master %d -> %d", oldMaster, sensorId);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setIs3rdPhysicalMulticam(
  bool b3rdPhysicalMulticam) -> void {
  mb3rdPhysicalMulticam = b3rdPhysicalMulticam;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setIs3rdLogicalMulticam(
  bool b3rdLogicalMulticam) -> void {
  mb3rdLogicalMulticam = b3rdLogicalMulticam;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::updateDecisionRegion(
      decision::SensorControlDecisionOut const& out,
      ParsedSensorStateResultT& result) -> bool {
  // reset
  result.clear3ARegion();
  result.clearCropRegion();
  // set physical crop/3ARegion to parsed result
  for (auto& [sensorId, scResult] : out.vResult) {
    if (scResult != nullptr) {
      // Crop
      result.vAlternactiveCropRegion.insert(
                  {sensorId, scResult->mrAlternactiveCropRegion});
      result.vAlternactiveCropRegion_Cap.insert(
                  {sensorId, scResult->mrAlternactiveCropRegion_Cap});
      result.vAlternactiveCropRegion_3A.insert(
                  {sensorId, scResult->mrAlternactiveCropRegion_3A});
      // 3A Region
      result.vAlternactiveAfRegion.insert(
                  {sensorId, scResult->mrAlternactiveAfRegion});
      result.vAlternactiveAeRegion.insert(
                  {sensorId, scResult->mrAlternactiveAeRegion});
      result.vAlternactiveAwbRegion.insert(
                  {sensorId, scResult->mrAlternactiveAwbRegion});
    }
  }
  return true;
}


/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::isPrevFlush() -> bool {
  bool isPreviousFlush = mIsPreviousFlush;
  //  Erase "mIsPreviousFlush" record
  mIsPreviousFlush = false;

  return isPreviousFlush;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::flush() -> void {
  //
  mIsPreviousFlush = true;
  // reset idleCount
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::update(
  const IMetadata* metadata,
  uint32_t requestNo,
  uint32_t captureIntent,
  bool isCapture,
  bool needRawOutput,
  decision::SensorControlDecisionOut const& out,
  ParsedSensorStateResultT &result) -> bool {
  bool ret = true;
  bool bIs3rdMulticamFirstReq = false;
  bool bIs3rdLogicalMulticamFirstReqUWStandby = false;

  // for first request
  if (mLastUpdateData.isInitSetting()) {
    if (mb3rdPhysicalMulticam || mb3rdLogicalMulticam) {
      bIs3rdMulticamFirstReq = true;
      std::unique_lock <std::mutex> _lk(mConfigDoneLock);
      if (!mbConfigDone) {
        mConfigDoneCV.wait(_lk);
      }
    }
    if (mb3rdLogicalMulticam && !mb3rdPhysicalMulticam &&
        out.fZoomRatio >= 1.0f) {
      bIs3rdLogicalMulticamFirstReqUWStandby = true;
    }

    updateDecisionRegion(out, mLastUpdateData);
    mLastUpdateData.previousAwbMasterId = out.awbMasterId;
    mLastUpdateData.previousAeMasterId = out.aeMasterId;
    mLastUpdateData.awbMasterId = out.awbMasterId;
    mLastUpdateData.aeMasterId = out.aeMasterId;
  }

  // check cases for switching availability
  requestMetaUpdate(metadata, requestNo, captureIntent, isCapture);
  // get previous master id
  auto previousMasterId = mLastUpdateData.masterId;
  auto previousAwbMasterId = mLastUpdateData.awbMasterId;
  auto previousAeMasterId = mLastUpdateData.aeMasterId;
  //

  // sensor control can change master while power-on background sensor
  // in this case, don't block sensor switch
  checkMasterPowerOnDone(out);

  // raw capture doesn't use nextCapture callback flow
  bool needRawCapture = isCapture && needRawOutput;
  auto bAvailableSensorSwitch = isAvailableSensorSwitch();
  auto bUsingPreviousResult = !bIs3rdMulticamFirstReq &&
         (mbHighQualityProcessing || needRawCapture || !bAvailableSensorSwitch
          || isPrevFlush());

  #define UPDATE_SENSORSTATUS(_list, _status, _needTransition)    \
    if (!_list.empty()) {                                         \
      for (auto const& _id : _list) {                             \
        mpSensorStatusUpdater->updateStatus(_id, _status);        \
        if (_needTransition) {                                    \
          updateSensorTransitionState(requestNo, _id, _status);   \
        }                                                         \
      }                                                           \
    }

  if (bUsingPreviousResult) {
    MY_LOGD("requestNo(%d) using previous data. capture(%d) "
            "isAvailableSensorSwitch(%d) needRawCapture(%d)",
            requestNo, mbHighQualityProcessing, bAvailableSensorSwitch,
            needRawCapture);
    // result sensor count first.
    resetIdleCountToAllSensors();

    // use sensor list & crop with last data, disable switching related list
    result = mLastUpdateData;
    for (auto iter = result.vNeedOfflineSensorList.begin();
      iter != result.vNeedOfflineSensorList.end();) {
      auto iter_offline = std::find(
                            result.vStreamingSensorIdList.begin(),
                            result.vStreamingSensorIdList.end(),
                            *iter);
      if (iter_offline != result.vStreamingSensorIdList.end()) {
        MY_LOGD("sensor(%" PRIu32 ") is offline, remove it", *iter);
        result.vStreamingSensorIdList.erase(iter_offline);
      }
      iter++;
    }
    result.resetOnOffSensor();

    // 1. capture use last crop data crop
    // 2. others use current decision crop data, ex., touch AF
    if (!isCaptureOngoing()) {
      updateDecisionRegion(out, result);
    }

    // no matter what always remove already standby sensor list.
    // (even zsl flow is enable, it may send to pending queue. but,
    // sensor already suspend...)
    for (auto iter = result.vStreamingSensorIdList.begin();
      iter != result.vStreamingSensorIdList.end();) {
      if (getSensorOnlineState(*iter) == SensorStatusT::E_STANDBY) {
        MY_LOGD("sensor(%" PRIu32 ") is standby, remove it", *iter);
        iter = result.vStreamingSensorIdList.erase(iter);
        result.vStandbySensorIdList.assign(
                                  result.vGotoStandbySensorIdList.begin(),
                                  result.vGotoStandbySensorIdList.end());
        result.vGotoStandbySensorIdList.clear();
      } else {
        iter++;
      }
    }

    if (!mb3rdPhysicalMulticam) {
      // remove resuming sensor from streaming list
      SensorMap<InstantSensorStatus> activeMap;
      // normally get current requestNo's cached active map.
      // if using onPreEvaluateDecision flow, get active map by latest queryId.
      queryLatestCacheSensorStatus(activeMap);
      for (auto iter = result.vStreamingSensorIdList.begin();
        iter != result.vStreamingSensorIdList.end();) {
        if (activeMap.find(*iter) != activeMap.end() &&
          (activeMap.at(*iter) == InstantSensorStatus::kTransitionToStreaming ||
          activeMap.at(*iter) ==
           InstantSensorStatus::kTransistionLowFpsToStreaming)) {
          MY_LOGD("sensor(%" PRIu32 ") is resuming, remove it", *iter);
          result.vStreamingSensorIdList.erase(iter);
        } else {
          iter++;
        }
      }
    }
  } else {
    // use current decision crop as default
    updateDecisionRegion(out, result);
    //
    SensorMap<SensorStatusT> vResidueOnlineStateList;
    decideSensorOnOffState(requestNo, out, result, vResidueOnlineStateList);
    result.isSuspendAbort = out.isStandbyAbort;
    bool isNeedSensorSwitch =
                        ((result.vNeedOfflineSensorList.size() > 0) ||
                        (result.vNeedOnlineSensorList.size() > 0)) &&
                        bAvailableSensorSwitch;
    if (!isNeedSensorSwitch) {
      // update sensor state (streaming, standby, resume) to online list.
      if (!updateOnlineSensorResult(result, vResidueOnlineStateList,
            bIs3rdLogicalMulticamFirstReqUWStandby)) {
          MY_LOGE("updateOnlineSensorResult fail");
          goto lbExit;
      }
      mLastUpdateData = result;
    } else {
      updateSensorOnOffState(result);
      // update sensor state (streaming, standby, resume) to online list.
      if (!updateOnlineSensorResult(result, vResidueOnlineStateList,
            bIs3rdLogicalMulticamFirstReqUWStandby)) {
          MY_LOGE("updateOnlineSensorResult fail");
          goto lbExit;
      }
      // update base quality flag
      if (result.vStreamingSensorIdList.size() == 0) {
          MY_LOGD("switch behavior not defined, ignore");
          mLastUpdateData = result;
          goto lbExit;
      }
    }

    // Both raw-switch and standby-resume flow listens to P1 callback
    UPDATE_SENSORSTATUS(result.vResumeSensorIdList,
                        InstantSensorStatus::kTransitionToStreaming, true);
    UPDATE_SENSORSTATUS(result.vGotoStandbySensorIdList,
                        InstantSensorStatus::kTransitionToStandby, true);
    UPDATE_SENSORSTATUS(result.vNeedOnlineSensorList,
                        InstantSensorStatus::kTransitionToStreaming, true);
    UPDATE_SENSORSTATUS(result.vNeedOfflineSensorList,
                        InstantSensorStatus::kTransitionToStandby, true);
  }
  mLastUpdateData = result;
  mpSensorStatusUpdater->printStatus();

lbExit:
  /* modify low fps sensor depends on streaming sensor list */
  for (auto&& item : out.vResult) {
    if (item.first != result.masterId &&
         (std::find(result.vStreamingSensorIdList.begin(),
                 result.vStreamingSensorIdList.end(),
                 item.first) != result.vStreamingSensorIdList.end())) {
      if (item.second != nullptr) {
        // Low FPS list
        if (item.second->isSlaveStreamingLowFps &&
          item.second->iSensorControl == SensorStatusT::E_STREAMING &&
          !item.second->isMaster) {
            std::vector<MINT32> lowFpsRange;
            lowFpsRange.push_back(item.second->slaveStreamingFps);
            lowFpsRange.push_back(item.second->slaveStreamingFps);
            result.vLowFpsSensorIdList.push_back(item.first);
            result.vSensorLowFpsRange.insert(
                  {item.first, std::move(lowFpsRange)});
          }
      }
    }
  }
  std::set<uint32_t> curLowFpsSensorSet;
  std::set<uint32_t> highToLowFpsTransSensorSet;
  std::set<uint32_t> lowFpsToHighTransSensorSet;
  for (auto const& sensorId : result.vLowFpsSensorIdList) {
    curLowFpsSensorSet.emplace(sensorId);
  }
  // high to lowfps: exist current but not in previous
  for (auto const& sensorId : curLowFpsSensorSet) {
    if (mPreLowFpsSensorSet.count(sensorId) == 0) {
      highToLowFpsTransSensorSet.emplace(sensorId);
      MY_LOGD("reqNo(%d) has high to lowfps sensor(%d)",
              requestNo, sensorId);
    }
  }
  UPDATE_SENSORSTATUS(highToLowFpsTransSensorSet,
                      InstantSensorStatus::kStreamingLowFps, false);

  // lowfps to high: exist previous but not in current
  for (auto const& sensorId : mPreLowFpsSensorSet) {
    if (curLowFpsSensorSet.count(sensorId) == 0) {
      lowFpsToHighTransSensorSet.emplace(sensorId);
      MY_LOGD("reqNo(%d) has lowfps to high sensor(%d)",
              requestNo, sensorId);
    }
  }
  UPDATE_SENSORSTATUS(lowFpsToHighTransSensorSet,
                      InstantSensorStatus::kTransistionLowFpsToStreaming,
                      true);
  // update previous lowfps set
  mPreLowFpsSensorSet = curLowFpsSensorSet;

  #undef UPDATE_SENSORSTATUS
  // set first streaming sensor after resume done hint
  auto setResumeDoneSensorList = [&](std::vector<uint32_t>& _v) {
    for (auto& [sensorId, resumeDone] : mvResumeDoneList) {
      auto iter = std::find(result.vStreamingSensorIdList.begin(),
                            result.vStreamingSensorIdList.end(), sensorId);
      if (resumeDone && iter != result.vStreamingSensorIdList.end()) {
          _v.push_back(sensorId);
          mvResumeDoneList.at(sensorId) = false;
      }
    }
  };
  // update active sensor list
  auto updateActiveSensorIdList = [&](std::vector<uint32_t> & _v) {
    // add all streaming sensors
    for (auto const& sensorId : result.vStreamingSensorIdList)
      mActiveSensorIdList.insert(sensorId);
    // remove suspend
    for (auto const& sensorId : result.vGotoStandbySensorIdList)
      mActiveSensorIdList.erase(sensorId);
    // remove stream off sensor
    for (auto const& sensorId : result.vNeedOfflineSensorList)
      mActiveSensorIdList.erase(sensorId);
    // create active sensor id list
    for (auto const& sensorId : mActiveSensorIdList)
      _v.push_back(sensorId);
    // To align FSP logic: take union set w/ streaming sensor list
    for (auto const& sensorId : result.vStreamingSensorIdList) {
      if (std::find(_v.begin(), _v.end(), sensorId) == _v.end()) {
        _v.push_back(sensorId);
      }
    }
  };
  setResumeDoneSensorList(result.vResumeDoneList);
  updateActiveSensorIdList(result.vActiveSensorIdList);
  result.vNeedPowerOnSensorList = out.vNeedPowerOnSensorIds;
  result.vUseSeamlessModeSensorList = out.vUseSeamlessModeSensorList;
  result.vSensorScenario = out.vSensorScenario;

  auto isZoomRatioUpdate = false;
  if (requestNo > 0 && out.fZoomRatio != mPrvZoomRatio) {
    isZoomRatioUpdate = true;
  }
  mPrvZoomRatio = out.fZoomRatio;

  auto isZoomRatioStable = false;
  if (isZoomRatioUpdate) {
    isZoomRatioStable = false;
    mZoomRatioIdleCount = 1;
  } else if (mZoomRatioIdleCount > 0 &&
      ++mZoomRatioIdleCount < mStaticInfo->zoomRatioMaxIdleFrameCount) {
    isZoomRatioStable = false;
  } else {
    // zoom ratio stable
    isZoomRatioStable = true;
    mZoomRatioIdleCount = 0;
  }
  result.zoomRatioIdleCount = mZoomRatioIdleCount;
  result.isZoomRatioStable = isZoomRatioStable;
  auto sSensorSize = std::min<uint32_t>(result.vActiveSensorIdList.size(),
                                        mManageStreamingSensorCount);
  if ( sSensorSize > 1 ||
       !result.vNeedPowerOnSensorList.empty()  ||
       !isZoomRatioStable
  ) {
    // non-stable state set pool size is num of StreamingSensor
    // 1. second sensor is streaming
    // 2. power on second sensor (7 frames before switch sensor)
    // 3. zoom ratio is not stable (1 sensor streaming)
    result.hintMinSharedStreamPoolSize = std::max<uint32_t>(sSensorSize, 2);
  } else {
    // stable state set pool size is 1
    result.hintMinSharedStreamPoolSize = 1;
  }
  if (result.hintMinSharedStreamPoolSize < out.hintMinShareStreamPoolSize) {
    result.hintMinSharedStreamPoolSize = out.hintMinShareStreamPoolSize;
  }
  MY_LOGD(
  "req:%d,zr:%.1f,cnt:%d,pool:%d"
  "(hint:%d,zrstable:%d,ss:%lu,as:%lu,ms:%d,PowerOn:%d)",
      requestNo, mPrvZoomRatio, mZoomRatioIdleCount,
      result.hintMinSharedStreamPoolSize, out.hintMinShareStreamPoolSize,
      isZoomRatioStable, result.vStreamingSensorIdList.size(),
      result.vActiveSensorIdList.size(), mManageStreamingSensorCount,
      !result.vNeedPowerOnSensorList.empty());

  if (bIs3rdMulticamFirstReq) {
    result.previousMasterId = result.masterId;
    if (captureIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) {
      MY_LOGD("first request is capture, set previous master %d",
               previousMasterId);
      result.previousSync3AMasterId = previousMasterId;
    } else {
      result.previousSync3AMasterId = result.masterId;
    }
  } else {
    result.previousMasterId = previousMasterId;
    result.previousSync3AMasterId = result.previousMasterId;
  }
  result.previousAwbMasterId = previousAwbMasterId;
  result.previousAeMasterId = previousAeMasterId;
  result.customSync3AMasterId = getCustomSync3AMasterId(metadata);
  if (getLoglevel() >= 1) {
    dump(result);
  }
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::onSensorSwitchDone() -> void {
  // auto cur_Time = std::chrono::system_clock::now();
  // std::chrono::duration<double> diff = cur_Time - pre_time;
  // MY_LOGI("switch done. using time: %lf\n", diff.count());
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::requestMetaUpdate(
  const IMetadata* metadata,
  uint32_t requestNo,
  uint32_t captureIntent,
  bool isCapture) -> void {
  // some metadat will effect SensorStateManager. For example, AF and
  // pre-capture. This information are store in app control.
  checkAfDoneBeforeSwitch(metadata, requestNo);
  checkPrecaptureTrigger(metadata, requestNo);
  checkHighQualityStatus(metadata, requestNo, captureIntent, isCapture);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::checkAfDoneBeforeSwitch(
  const IMetadata* metadata,
  uint32_t requestNo) -> void {
  std::lock_guard<std::mutex> lock(mLock);
  MUINT8 curAfMode = -1;
  MUINT8 isAfTrigger = -1;
  bool isAfRegion = true;
  if (!IMetadata::getEntry<MUINT8>(metadata,
                                   MTK_CONTROL_AF_MODE,
                                   curAfMode)) {
    MY_LOGD("No MTK_CONTROL_AF_MODE");
  }
  if (!IMetadata::getEntry<MUINT8>(metadata,
                                   MTK_CONTROL_AF_TRIGGER,
                                   isAfTrigger)) {
    MY_LOGD("No MTK_CONTROL_AF_TRIGGER");
  }
  if (metadata->entryFor(MTK_CONTROL_AF_REGIONS).isEmpty()) {
    isAfRegion = false;
    MY_LOGD("No MTK_CONTROL_AF_REGIONS");
  }
  MY_LOGD_IF(
            getLoglevel() >= 2,
            "R%d, AF_MODE(%d), AF_TRIGGER(%d)",
            requestNo,
            curAfMode,
            isAfTrigger);


  // case1: touchAF is cancelled by APP
  // enable switching after cancel is done by AF
  if (MTK_CONTROL_AF_TRIGGER_CANCEL == isAfTrigger) {
    MY_LOGD("R%d: AF_MODE(%d) AF_TRIGGER(CANCEL), touchAF enable switching",
            requestNo, curAfMode);
    mbAfCancelTrigger = true;
    mTouchAfReqList.clear();
    setAfEnableFlag(true);
    return;
  }

  // case2: If previous touchAF is still waiting while this request has already
  // set AF continuous mode, then cancel previous touchAF waiting.
  if ((curAfMode == MTK_CONTROL_AF_MODE_CONTINUOUS_VIDEO ||
       curAfMode == MTK_CONTROL_AF_MODE_CONTINUOUS_PICTURE)
      && !mTouchAfReqList.empty() /* previous touch AF waiting */) {
    MY_LOGD("R%d: changed AF_MODE(%d), skip previous touchAF waiting",
            requestNo, curAfMode);
    mTouchAfReqList.clear();
    setAfEnableFlag(true);
    return;
  }


  // Touch AF trigger
  if (MTK_CONTROL_AF_MODE_AUTO == curAfMode &&
    MTK_CONTROL_AF_TRIGGER_START == isAfTrigger && isAfRegion) {
    MY_LOGD("R%d: Touch AF is triggered.", requestNo);
    mTouchAfReqList.push_back(requestNo);
  }


  auto dumpTouchAfReqList = [&](int loglevel){
    if (loglevel >= 2) {
      std::string dump_str = "dumpTouchAfReqList:";
      for (auto const& reqno : mTouchAfReqList) {
          dump_str = dump_str + " " + std::to_string(reqno);
      }
      MY_LOGD("%s", dump_str.c_str());
    }
  };

  if (mTouchAfReqList.empty()) {
    setAfEnableFlag(true);
  } else {
    setAfEnableFlag(false);
    dumpTouchAfReqList(getLoglevel() >= 2);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::onAfStateChanged(
  uint32_t requestNo,
  uint32_t afstate) -> void {
  MY_LOGD_IF(getLoglevel(), "req(%u), state(%u)", requestNo, afstate);
  updateAfState(requestNo, afstate);
}
/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::updateAfState(
  uint32_t requestNo,
  uint32_t afstate) -> void {
  std::lock_guard<std::mutex> lock(mLock);
  int32_t AfSearchState = -1;

  // touch AF is already canceled,
  // unblock sensor switch until 3a cancel is done
  // for fast-switch, instead of waiting AF cancelled callback result,
  // unblock sensor switching when checkAfDoneBeforeSwitch
  if (mbAfCancelTrigger) {
    if (afstate != MTK_CONTROL_AF_STATE_ACTIVE_SCAN &&
        afstate != MTK_CONTROL_AF_STATE_PASSIVE_SCAN) {
      AfSearchState = AfSearchState::kCanceled;
    }
    if (AfSearchState == AfSearchState::kCanceled) {
      MY_LOGD("Req(%d) AF_STATE(%d): Cancel AF done, unblock switching.",
              requestNo, afstate);
      mTouchAfReqList.clear();
      mbAfCancelTrigger = false;
    }
  }

  // Touch AF blocks sensor switch
  if (!mTouchAfReqList.empty()) {
    if (afstate == MTK_CONTROL_AF_STATE_INACTIVE ||
        afstate == MTK_CONTROL_AF_STATE_FOCUSED_LOCKED ||
        afstate == MTK_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED) {
      AfSearchState = AfSearchState::kTouchAfNotSearching;
    } else {
      AfSearchState = AfSearchState::kTouchAfSearching;
    }

    if (AfSearchState == AfSearchState::kTouchAfNotSearching) {
      MY_LOGD(
          "Req(%d) AF_STATE(%d): TouchAF locked/inactive, unblock switching.",
          requestNo, afstate);
      mTouchAfReqList.erase(std::remove_if(
              mTouchAfReqList.begin(), mTouchAfReqList.end(),
              [&](uint32_t reqno){return reqno <= requestNo;}),
          mTouchAfReqList.end());
    } else {
      MY_LOGD_IF(
          getLoglevel(),
          "Req(%d) AF_STATE(%d): TouchAF isn't locked yet, block switching.",
          requestNo, afstate);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setAfEnableFlag(
  bool flag) -> void {
  mbAfDone = flag;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::checkPrecaptureTrigger(
  const IMetadata* metadata,
  uint32_t requestNo) -> void {
  std::lock_guard<std::mutex> lock(mLock);
  MUINT8 precapStatus = -1;
  if (!IMetadata::getEntry<MUINT8>(metadata,
                                   MTK_CONTROL_AE_PRECAPTURE_TRIGGER,
                                   precapStatus)) {
    MY_LOGD("No MTK_CONTROL_AE_PRECAPTURE_TRIGGER");
    return;
  }
  if (precapStatus == MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START) {
    MY_LOGD("Req(%d), Precapture start (%d)", requestNo, precapStatus);
    mbPrecapTrigger = true;
  }
  if (precapStatus == MTK_CONTROL_AE_PRECAPTURE_TRIGGER_CANCEL) {
    MY_LOGD("Req(%d), Precapture cancel (%d)", requestNo, precapStatus);
    mbPrecapTrigger = false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::resetPrecaptureTrigger() -> void {
  std::lock_guard<std::mutex> lock(mLock);
  MY_LOGD("Capture is done, reset precapture trigger");
  mbPrecapTrigger = false;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::checkHighQualityStatus(
  const IMetadata* metadata,
  uint32_t requestNo,
  uint32_t captureIntent,
  bool isCapture) -> void {
  std::unique_lock<std::mutex> lock(mLock);

  if (isCapture) {
    bool needWaitCaptureDone = (mStaticInfo->isZslMode &&
           captureIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE);
    // record the captureNumber
    if (needWaitCaptureDone) {
      mCaptureRequestList.push_back(requestNo);
      setNextCaptureDone(false);
    }
    // if (mb3rdLogicalMulticam && !mb3rdPhysicalMulticam) {
    //   if (!mStaticInfo->isZslMode &&
    //     ((captureIntent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) ||
    //     (captureIntent == MTK_CONTROL_CAPTURE_INTENT_MANUAL))) {
    //     if (!mCaptureRequestList.empty()) {
    //       MY_LOGD("requestNo(%u) wait for capture done +", requestNo);
    //       mDequeDoneCV.wait(lock, [&]() {
    //         return mRequestReady;
    //       });
    //       MY_LOGD("requestNo(%u) wait for capture done -", requestNo);
    //       mRequestReady = false;
    //     }
    //     mCaptureRequestList.push_back(requestNo);
    //   }
    // }
    MINT32 captureCountTarget = 1;
    if (IMetadata::getEntry<MINT32>(
                                    metadata,
                                    MTK_MULTI_CAM_CAPTURE_COUNT,
                                    captureCountTarget)) {
      if (captureCountTarget > 1) {
        // capture > 1, using capture count control.
        mbUseCaptureCountControl = true;
        if (!mbHighQualityProcessing) {
          mCaptureControlCount = captureCountTarget;
          mbHighQualityProcessing = true;
        } else {
          mCaptureControlCount--;
          if (mCaptureControlCount == 1) {
            // turn flag off
            mbUseCaptureCountControl = false;
          }
        }
      } else if (captureCountTarget == 1) {
        mbUseCaptureCountControl = false;
        mbHighQualityProcessing = true;
      }
    } else {
      // If cannot get capture count, keep the same.
      if (needWaitCaptureDone) {
        mbHighQualityProcessing = true;
      } else {
        mbHighQualityProcessing = false;
      }
      mbUseCaptureCountControl = false;
    }
    MY_LOGD("capTotal(%d) less(%d) isHQGoing(%d) useCapCountControl(%d)",
                                    captureCountTarget,
                                    mCaptureControlCount,
                                    mbHighQualityProcessing,
                                    mbUseCaptureCountControl);
  } else {
    if (mbUseCaptureCountControl) {
        mbHighQualityProcessing = true;
    } else {
        mbHighQualityProcessing = false;
    }
  }
}


/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::getCustomSync3AMasterId(
        const IMetadata* metadata) -> uint32_t {
  int32_t customSync3AMasterId = -1;
  if (IMetadata::getEntry<MINT32>(metadata,
                                  MTK_HALCORE_SYNC3A_MASTER_ID,
                                  customSync3AMasterId)) {
    MY_LOGD("customSync3AMasterId(%d)", customSync3AMasterId);
  }
  return customSync3AMasterId;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::queryLatestCacheSensorStatus(
        SensorMap<InstantSensorStatus>& activeMap) -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  return mpSensorStatusUpdater->queryLatestCacheSensorStatus(activeMap);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::queryCachedSensorStatus(
        uint32_t reqNo,
        SensorMap<InstantSensorStatus>& activeMap) -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  return mpSensorStatusUpdater->queryCachedSensorStatus(reqNo, activeMap);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::queryCurrentSensorStatus(
        SensorMap<InstantSensorStatus>& activeMap) -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  return mpSensorStatusUpdater->queryCurrentSensorStatus(activeMap);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::updateInstantSensorStatus(
        uint32_t sensorId,
        InstantSensorStatus status) -> void {
  std::lock_guard<std::mutex> lock(mLock);
  mpSensorStatusUpdater->updateStatus(sensorId, status);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::cleanCachedSensorStatus(uint32_t reqNo) -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  return mpSensorStatusUpdater->cleanCache(reqNo);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::onSensorCallbackStatus(
        uint32_t reqNo,
        uint32_t sensorId,
        SensorResult::SensorResultType cbType) -> void {
  std::lock_guard<std::mutex> lock(mLock);
  mpSensorStatusUpdater->onSensorCallback(reqNo, sensorId, cbType);
  updateSensorTransitionState(reqNo, sensorId, cbType);
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::updateSensorTransitionState(
        uint32_t reqNo,
        uint32_t sensorId,
        SensorResult::SensorResultType cbType) -> void {
  std::lock_guard<std::mutex> lock(mTransitionLock);
  auto iter = mvTransitionState.find(sensorId);
  if (iter != mvTransitionState.end()) {
    auto item = iter->second;
    if (reqNo == item.requestNo) {
      if (cbType == SensorResult::SensorResultType::kResumeDone) {
        mvResumeDoneList.at(sensorId) = true;
      }
      auto currTime = std::chrono::system_clock::now();
      std::chrono::duration<double> diff = currTime - item.initTime;
      MY_LOGD("cam%d:%s, using time: %lf sec",
              sensorId, SensorResult::toString(cbType).c_str(), diff.count());
      iter = mvTransitionState.erase(iter);
      return;
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::updateSensorTransitionState(
        uint32_t reqNo,
        uint32_t sensorId,
        InstantSensorStatus status) -> void {
  std::lock_guard<std::mutex> lock(mTransitionLock);
  auto iter = mvTransitionState.find(sensorId);
  if (iter != mvTransitionState.end()) {
    auto item = iter->second;
    MY_LOGE("cam%d: already in transition(%s)",
      item.sensorId,
      getSensorStatusName(item.inProgressStatus).c_str());
  } else {
    mvTransitionState.emplace(
      sensorId,
      TransitionState {
        .requestNo = reqNo,
        .sensorId = sensorId,
        .inProgressStatus = status,
        .initTime = std::chrono::system_clock::now(),
      });
  }
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
// auto SensorStateManager::onSensorDequeDone(uint32_t const& reqNo) -> void {
//   std::lock_guard<std::mutex> lock(mLock);
//   if (mb3rdLogicalMulticam && !mb3rdPhysicalMulticam) {
//     MY_LOGD("request %u onSensorDequeDone done", reqNo);
//     {
//       mRequestReady = true;
//       mDequeDoneCV.notify_all();
//     }
//   }
// }

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::onUpdateCompleteRequest(uint32_t reqNo) -> void {
  std::lock_guard<std::mutex> lock(mLock);
  auto iter = std::find(mCaptureRequestList.begin(),
                        mCaptureRequestList.end(), reqNo);
  if (iter != mCaptureRequestList.end()) {
    iter = mCaptureRequestList.erase(iter);
    MY_LOGD("remove processing capture request(%u)", reqNo);
    if (mCaptureRequestList.empty()) {
      setNextCaptureDone(true);
      setPrecapTrigger(false);
      MY_LOGD("req(%d): NextCapture(done), PrecapTrigger(done)", reqNo);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::onNextCapture(uint32_t reqNo) -> void {
  std::lock_guard<std::mutex> lock(mLock);
  auto iter = std::find(mCaptureRequestList.begin(),
                        mCaptureRequestList.end(), reqNo);
  if (iter != mCaptureRequestList.end()) {
    iter = mCaptureRequestList.erase(iter);
    MY_LOGD("remove processing capture request(%u)", reqNo);
    if (mCaptureRequestList.empty()) {
      setNextCaptureDone(true);
      setPrecapTrigger(false);
      MY_LOGD("req(%d): NextCapture(done), PrecapTrigger(done)", reqNo);
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setNextCaptureDone(bool flag) -> void {
  mbNextCapture = flag;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setPrecapTrigger(bool flag) -> void {
  mbPrecapTrigger = flag;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::checkMasterPowerOnDone(
      decision::SensorControlDecisionOut const& out) -> void {
  auto masterId = [&out]() -> int32_t {
    for (auto const& [sensorId, pScResult] : out.vResult) {
      if (pScResult->isMaster) return sensorId;
    }
    return -1;  // error
  }();

  auto iter = std::find(out.vNeedPowerOnSensorIds.begin(),
                        out.vNeedPowerOnSensorIds.end(), masterId);

  std::lock_guard<std::mutex> lock(mLock);
  mbMasterNeedPowerOnDone =
      (iter == out.vNeedPowerOnSensorIds.end()) ? true : false;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::isCaptureOngoing() -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  return !mbNextCapture;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::isAvailableSensorSwitch() -> bool {
  std::lock_guard<std::mutex> lock(mLock);
  bool bAvailableforSwitch = false;
  if (mbConfigDone &&
      mbNextCapture &&
      mbAfDone &&
      mbMasterNeedPowerOnDone) {
    bAvailableforSwitch = true;
  } else {
    bAvailableforSwitch = false;
    MY_LOGD("Not available for switch. "
      "SensorConfigDone(%d), AfDone(%d), isZsl(%d), "
      "mbPrecapTrigger(%d), NextCapture(%d), mbMasterNeedPowerOnDone(%d)",
      mbConfigDone, mbAfDone, mStaticInfo->isZslMode, mbPrecapTrigger,
      mbNextCapture, mbMasterNeedPowerOnDone);
  }
  return bAvailableforSwitch;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::resetIdleCountToAllSensors() -> void {
    for (auto&& item : mvSensorStates) {
      item.second.iIdleCount = 0;
    }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::getSensorOnlineState(
  uint32_t sensorId) const -> SensorStatusT {
  SensorStatusT type = SensorStatusT::E_NONE;
  auto iter = mvSensorStateList.find(sensorId);
  if (iter != mvSensorStateList.end()) {
      type = iter->second.eSensorOnlineStatus;
  } else {
      MY_LOGE("[%d] cannot get sensor online state in mvSensorStateList.",
              sensorId);
  }
  return type;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::getSensorState(
  uint32_t sensorId) const -> SensorStateType {
    SensorStateType type = E_INVALID;
    auto iter = mvSensorStateList.find(sensorId);
    if (iter != mvSensorStateList.end()) {
        type = iter->second.eSensorState;
    } else {
        MY_LOGE("[%d] cannot get sensor state in mvSensorStateList.", sensorId);
    }
    return type;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::decideSensorOnOffState(
  uint32_t requestNo,
  decision::SensorControlDecisionOut const& out,
  ParsedSensorStateResult &parsedSensorStateResult,
  SensorMap<SensorStatusT> &vResidueOnlineStateList) -> bool {
  uint32_t streamingCount = 0;
  std::vector<uint32_t> vDecision_StreamingState;
  std::vector<uint32_t> vOnlineList;

  // set decision's awb ae master
  parsedSensorStateResult.awbMasterId = out.awbMasterId;
  parsedSensorStateResult.aeMasterId = out.aeMasterId;
  SensorMap<InstantSensorStatus> activeMap;
  // normally get current requestNo's cached active map.
  // if using onPreEvaluateDecision flow, get active map by latest queryId.
  queryLatestCacheSensorStatus(activeMap);

  for (auto&& item : out.vResult) {
    if (item.second != nullptr) {
      if (item.second->isMaster) {
        parsedSensorStateResult.masterId = item.first;
      }
      // check streaming count whether greate than max online count.
      if (item.second->iSensorControl == SensorStatusT::E_STREAMING) {
          vDecision_StreamingState.push_back(item.first);
          if (++streamingCount > mStaticInfo->maxOnlineCount) {
              MY_LOGE("streaming count (%u) > max online sensor count (%u)",
                          streamingCount,
                          mStaticInfo->maxOnlineCount);
              CAM_ULOGM_ASSERT(
                      false,
                      "streaming count check fail.\n"
                      "CRDISPATCH_KEY:streaming count check fail.");
              return false;
          }
          // check need online
          {
            auto sensorState = getSensorState(item.first);
            if (sensorState == E_INVALID) {
              return false;
            } else if (sensorState == E_OFFLINE) {
              // current decision need streaming, but sensor state is offline.
              // push sensor id to need online sensor list.
              parsedSensorStateResult.vNeedOnlineSensorList.push_back(
                                                                item.first);
              vOnlineList.push_back(item.first);
              // Store decision to vResidueOnlineStateList.
              vResidueOnlineStateList.insert({
                                          item.first,
                                          item.second->iSensorControl});
            } else {  // E_ONLINE
              vOnlineList.push_back(item.first);
              // Store decision to vResidueOnlineStateList.
              // ignore sensor state if 3rd party
              auto currentInstantStatus = activeMap.at(item.first);
              if ((currentInstantStatus !=
                    InstantSensorStatus::kTransitionToStreaming &&
                  currentInstantStatus !=
                    InstantSensorStatus::kTransitionToStandby &&
                  currentInstantStatus !=
                    InstantSensorStatus::kTransistionLowFpsToStreaming) ||
                    mb3rdPhysicalMulticam) {
                vResidueOnlineStateList.insert({
                                            item.first,
                                            item.second->iSensorControl});
              } else {
                MY_LOGW(
                  "[R%d::%d] current(%s), ignore decision's streaming control.",
                  requestNo, item.first,
                  getSensorStatusName(currentInstantStatus).c_str());
              }
            }
          }
      } else if (item.second->iSensorControl == SensorStatusT::E_STANDBY) {
        // get sensor state, and store online in online list.
        auto sensorState = getSensorState(item.first);
        if (sensorState == E_ONLINE) {
          vOnlineList.push_back(item.first);
          // Store decision to vResidueOnlineStateList.
          // ignore sensor state if 3rd party
          auto currentInstantStatus = activeMap.at(item.first);
          if ((currentInstantStatus !=
                InstantSensorStatus::kTransitionToStreaming &&
              currentInstantStatus !=
                InstantSensorStatus::kTransitionToStandby) ||
                mb3rdPhysicalMulticam) {
            vResidueOnlineStateList.insert({
                                        item.first,
                                        item.second->iSensorControl});
            MY_LOGD("[R%d::%d] add to vResidueOnlineStateList",
                    requestNo, item.first);
          } else {
            MY_LOGW("[R%d::%d] transition state can't streaming (background)",
                    requestNo, item.first);
          }
        }
      }
    } else {
      MY_LOGE("[%d] decision result is nullptr", item.first);
      return false;
    }
  }
  // after check decision result. It has to check whether some sensor
  // need offline.
  auto remove_item_from_online_list =
      [&vOnlineList](std::vector<uint32_t> &list) {
        for (auto &&id : list) {
          auto iter = std::find(vOnlineList.begin(), vOnlineList.end(), id);
          if (iter != vOnlineList.end()) {
            vOnlineList.erase(iter);
          }
        }
        return;
      };
    auto remove_item_from_residue_online_list =
                                [&vResidueOnlineStateList](uint32_t id) {
      auto iter = vResidueOnlineStateList.find(id);
      if (iter != vResidueOnlineStateList.end()) {
          vResidueOnlineStateList.erase(iter);
      }
      return;
    };

  auto outputVectorString = [&](auto &vec) -> std::string {
    std::string str = "{";
    for (auto &v : vec)
      str += std::to_string(v) + " ";
    str += "}";
    return str;
  };

  // Decide sensor offline by Exclusive Rule
  // Notice: this sections can not do after maxOnlineCount Rule
  // (sequence sensitive)
  auto &exclusiveTable = mStaticInfo->exclusiveTable;
  if (!exclusiveTable.empty()) {
    // Sensor Must Online if in vDecision_StreamingState
    // but OnlineList will be check for offline
    remove_item_from_online_list(vDecision_StreamingState);

    std::vector<uint32_t> removeOnlineList;
    for (auto &sensorId : parsedSensorStateResult.vNeedOnlineSensorList) {
      if (!exclusiveTable.count(sensorId)) {
        continue;
      }
      removeOnlineList.clear();
      // Check exclusive
      const auto &exclusiveSet = exclusiveTable.at(sensorId);
      for (auto &checkSensor : vOnlineList) {
        if (checkSensor != sensorId && exclusiveSet.count(checkSensor)) {
          removeOnlineList.push_back(checkSensor);
        }
      }

      // If not exclusive occur, continue
      if (removeOnlineList.empty()) {
        MY_LOGD("Not exclusive occur: sensorId(%d)", sensorId);
        continue;
      }

      // If exist sensor need to offline
      remove_item_from_online_list(removeOnlineList);
      std::string logRemoveList = outputVectorString(removeOnlineList);
      MY_LOGD("Remove from Exclusive table: sensorId(%d) remove: %s", sensorId,
              logRemoveList.c_str());
      for (auto &neededOfflineId : removeOnlineList) {
        remove_item_from_residue_online_list(neededOfflineId);
        parsedSensorStateResult.vNeedOfflineSensorList.push_back(
            neededOfflineId);
        parsedSensorStateResult.vStreamingSensorIdList.push_back(
            neededOfflineId);
      }
    }

    // restore for next Rule
    vOnlineList.insert(vOnlineList.end(), vDecision_StreamingState.begin(),
                       vDecision_StreamingState.end());
  }

  // Decide sensor offline by maxOnlineCount Rule
  if (vOnlineList.size() > mStaticInfo->maxOnlineCount) {
    unsigned int remove_size = vOnlineList.size() - mStaticInfo->maxOnlineCount;
    // 1. remove decision wants streaming sensor id.
    remove_item_from_online_list(vDecision_StreamingState);
    // 2. if remove_size > 0, select offline from online list.
    //    offline the sensor which has max FOV diff with need-online sensor
    if (remove_size > 0) {  //  must remove somebody
      auto const& vSensorFovMap = mStaticInfo->vSensorFovMap;
      std::vector<uint32_t> vOfflineSensorIds;
      for (auto& neededOnlineId :
                        parsedSensorStateResult.vNeedOnlineSensorList) {
        uint32_t offlineSensorId = 1024;
        float maxFovDiff = 0.0;
        float tempFovDiff = 0.0;
        for (auto& id : vOnlineList) {
          auto cStatus = activeMap.at(id);
          // sensor id is already in offline list
          if (std::find(vOfflineSensorIds.begin(),
                        vOfflineSensorIds.end(),
                        id) != vOfflineSensorIds.end()) {
            continue;
          } else if (cStatus == InstantSensorStatus::kTransitionToStreaming ||
                     cStatus == InstantSensorStatus::kTransitionToStandby) {
            MY_LOGD("offline check skip sensor %d, due to transition %d!!",
                     id, cStatus);
            continue;
          }
          tempFovDiff =
            vSensorFovMap.at(neededOnlineId) > vSensorFovMap.at(id) ?
            vSensorFovMap.at(neededOnlineId) - vSensorFovMap.at(id) :
            vSensorFovMap.at(id) - vSensorFovMap.at(neededOnlineId);
          if (tempFovDiff > maxFovDiff) {
            maxFovDiff = tempFovDiff;
            offlineSensorId = id;
          }
        }
        if (offlineSensorId != 1024) {
          vOfflineSensorIds.push_back(offlineSensorId);
          MY_LOGD("need online [%" PRIu32 "] has max FOV diff with "
                  "[%" PRIu32 "](offline)", neededOnlineId, offlineSensorId);
        }
      }
      for (auto& neededOfflineId : vOfflineSensorIds) {
        remove_item_from_residue_online_list(neededOfflineId);
        parsedSensorStateResult.
          vNeedOfflineSensorList.push_back(neededOfflineId);
        parsedSensorStateResult.
          vStreamingSensorIdList.push_back(neededOfflineId);
        remove_size--;
        if (remove_size == 0) {
          break;
        }
      }
    }

    // 4. [Error]
    if (remove_size > 0) {
      auto &needOnlineSensorList =
          parsedSensorStateResult.vNeedOnlineSensorList;
      CAM_ULOGM_ASSERT(
          needOnlineSensorList.size() >= remove_size,
          "no enough online sensor(num:%lu) can be removed(num:%d)",
          needOnlineSensorList.size(), remove_size);
      for (auto itr = needOnlineSensorList.end() - remove_size;
           itr != needOnlineSensorList.end(); itr++) {
        MY_LOGW("Resource unavailable: sensor %d cannot streaming(ignore "
                "decision's streaming control)",
                *itr);
        remove_item_from_residue_online_list(*itr);
      }
      needOnlineSensorList.resize(needOnlineSensorList.size() - remove_size);
      remove_size = 0;
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::updateStandbySensorResult(
      ParsedSensorStateResult& parsedSensorStateResult,
      std::vector<uint32_t> const& mustStreamingIds) -> bool {
  std::vector<uint32_t> forceGotoStandbySensorIds;
  // choose standby sensor by largest fov diff compared to current master
  if (mustStreamingIds.size() < mManageStreamingSensorCount) {
    // need to standby a sensor due to exceed mManageStreamingSensorCount
    if ((parsedSensorStateResult.vStreamingSensorIdList.size()
          - parsedSensorStateResult.vNeedOfflineSensorList.size()) >
        mManageStreamingSensorCount) {
      auto const& vSensorFovMap = mStaticInfo->vSensorFovMap;
      auto const& masterId = parsedSensorStateResult.masterId;
      float maxFovDiff = 0.0;
      float tempFovDiff = 0.0;
      // find streaming and max Fov Diff sensor compare to master sensor
      for (auto& [sensorId, sensorState] : mvSensorStateList) {
        auto iter_standby =
          std::find(parsedSensorStateResult.vNeedOfflineSensorList.begin(),
                    parsedSensorStateResult.vNeedOfflineSensorList.end(),
                    sensorId);
        if (iter_standby !=
            parsedSensorStateResult.vNeedOfflineSensorList.end()) {
          MY_LOGD("sensor(%d) need offline dont go standby", sensorId);
          continue;
        }
        if (sensorState.eSensorOnlineStatus != SensorStatusT::E_STREAMING) {
          continue;
        }
        if (vSensorFovMap.at(masterId) > vSensorFovMap.at(sensorId)) {
          tempFovDiff =
            vSensorFovMap.at(masterId) - vSensorFovMap.at(sensorId);
        } else {
          tempFovDiff =
            vSensorFovMap.at(sensorId) - vSensorFovMap.at(masterId);
        }
        if (tempFovDiff > maxFovDiff) {
          maxFovDiff = tempFovDiff;
          forceGotoStandbySensorIds.push_back(sensorId);
          MY_LOGW("forceGotoStandbySensorId(%d)", sensorId);
          break;
        }
      }
    }
  } else {
    // choose standby sensor by largest fov diff compared to current master
    for (auto sensorId : parsedSensorStateResult.vStreamingSensorIdList) {
      auto iter_standby =
        std::find(parsedSensorStateResult.vNeedOfflineSensorList.begin(),
                  parsedSensorStateResult.vNeedOfflineSensorList.end(),
                  sensorId);
      if (iter_standby !=
          parsedSensorStateResult.vNeedOfflineSensorList.end()) {
        MY_LOGD("sensor(%d) need offline dont go standby", sensorId);
        continue;
      }
      auto iter = std::find(mustStreamingIds.begin(),
                            mustStreamingIds.end(), sensorId);
      if (iter == mustStreamingIds.end()) {
        forceGotoStandbySensorIds.push_back(sensorId);
        MY_LOGW("meet max streaming count(%d),"
                " forceGotoStandbySensorId(%d)",
                mManageStreamingSensorCount, sensorId);
      }
    }
  }

  for (auto const& sensorId : forceGotoStandbySensorIds) {
    auto& gotoStandbyList =
      parsedSensorStateResult.vGotoStandbySensorIdList;
    auto iter = std::find(gotoStandbyList.begin(),
                          gotoStandbyList.end(), sensorId);
    if (iter == gotoStandbyList.end()) {
      gotoStandbyList.push_back(sensorId);
      mvSensorStateList[sensorId].iIdleCount = 0;  // reset
      MY_LOGD("sensorId(%d) should go to standby", sensorId);
      mvSensorStateList[sensorId].eSensorOnlineStatus =
                                    SensorStatusT::E_STANDBY;
    }
  }

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::updateOnlineSensorResult(
  ParsedSensorStateResult &parsedSensorStateResult,
  SensorMap<SensorStatusT> &vResidueOnlineStateList,
  bool bIs3rdLogicalMulticamFirstReqUWStandby) -> bool {
  // using mvSensorIdList as search rule, to keep camera open order.
  std::vector<uint32_t> decisionStreamingIds;
  for (auto&& item : vResidueOnlineStateList) {
    const auto &id = item.first;
    // get sensor status info
    auto iter_sensor_state_info = mvSensorStateList.find(id);
    if (iter_sensor_state_info != mvSensorStateList.end()) {
      // SensorStateInfo data
      auto &pSensorStateInfo = iter_sensor_state_info->second;
      // current online state
      const auto &eSensorOnlineResult = pSensorStateInfo.eSensorOnlineStatus;
      // decision online state
      const auto &eDecisionSensorOnlineResult = item.second;
      // check previous sensor status
      bool isGoToStandby =
              (eSensorOnlineResult == SensorStatusT::E_STREAMING) &&
              (eDecisionSensorOnlineResult == SensorStatusT::E_STANDBY);
      bool isStreaming =
              (eDecisionSensorOnlineResult == SensorStatusT::E_STREAMING);
      bool isGoToStreaming =
              ((eSensorOnlineResult == SensorStatusT::E_STANDBY) ||
               (!mb3rdPhysicalMulticam &&
                 eSensorOnlineResult == SensorStatusT::E_NONE)) &&
              isStreaming;
      bool isStandby =
              ((eSensorOnlineResult == SensorStatusT::E_STANDBY) &&
              (eDecisionSensorOnlineResult == SensorStatusT::E_STANDBY)) ||
              ((eSensorOnlineResult == SensorStatusT::E_NONE) &&
              (eDecisionSensorOnlineResult == SensorStatusT::E_STANDBY));

      //
      if (!isStandby) {
        if (isStreaming) {
          // reset idle count
          pSensorStateInfo.iIdleCount = 0;  // reset
          decisionStreamingIds.push_back(id);
        }
        if (isGoToStreaming) {
          parsedSensorStateResult.vResumeSensorIdList.push_back(id);
          MY_LOGD("sensorId(%d) want to go to streaming", id);
          pSensorStateInfo.eSensorOnlineStatus = SensorStatusT::E_STREAMING;
        }
        bool isIdle =
          ((++pSensorStateInfo.iIdleCount) > mStaticInfo->maxIdleFrameCount);
        if (isGoToStandby &&
            (isIdle || bIs3rdLogicalMulticamFirstReqUWStandby)) {
          parsedSensorStateResult.vGotoStandbySensorIdList.push_back(id);
          // need add to streaming list, otherwise vStreamingSensorIdList
          // doesn't contain this id.
          parsedSensorStateResult.vStreamingSensorIdList.push_back(id);
          pSensorStateInfo.iIdleCount = 0;  // reset
          MY_LOGD("sensorId(%d) goes to standby", id);
          pSensorStateInfo.eSensorOnlineStatus = SensorStatusT::E_STANDBY;
        } else {
          parsedSensorStateResult.vStreamingSensorIdList.push_back(id);
          MY_LOGD("sensorId(%d) keeps streaming, idleCount(%d)",
                  id, pSensorStateInfo.iIdleCount);
        }
      } else {
        parsedSensorStateResult.vStandbySensorIdList.push_back(id);
      }
      MY_LOGD_IF(getLoglevel() >= 1,
                "sensorId (%d) isStreaming(%d), isStandby(%d), "
                "isGoToStreaming(%d), isGoToStandby(%d), "
                "is3rdPhysicalMulticam(%d), is3rdLogicalMulticam(%d)",
                id, isStreaming, isStandby,
                isGoToStreaming, isGoToStandby, mb3rdPhysicalMulticam,
                mb3rdLogicalMulticam);
    } else {
      MY_LOGE("cannot find id(%d) in mvSensorStateList", id);
      return false;
    }
  }

  // for non-raw switch case, set unused streaming sensor to standby
  auto& mustStreamingIds = decisionStreamingIds;
  updateStandbySensorResult(parsedSensorStateResult, mustStreamingIds);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::updateSensorOnOffState(
  ParsedSensorStateResult const& parsedSensorStateResult) -> bool {
  for (auto&& item : parsedSensorStateResult.vNeedOnlineSensorList) {
    mvSwitchingIdList.push_back(item);
  }
  for (auto&& item : parsedSensorStateResult.vNeedOfflineSensorList) {
    mvSwitchingIdList.push_back(item);
  }
  // check need switch sensor
  if (parsedSensorStateResult.vNeedOnlineSensorList.size() > 0 ||
      parsedSensorStateResult.vNeedOfflineSensorList.size() > 0) {
    if (isAvailableSensorSwitch()) {
      setSwitchGoingFlag(true);
      for (auto&& item : parsedSensorStateResult.vNeedOnlineSensorList) {
          setSensorState(item, SensorStateType::E_ONLINE);
      } for (auto&& item : parsedSensorStateResult.vNeedOfflineSensorList) {
          setSensorState(item, SensorStateType::E_OFFLINE);
      }
      // start timer
      pre_time = std::chrono::system_clock::now();
    } else {
      MY_LOGW("want to switch, but already has task going.");
    }
  } else {
    setSwitchGoingFlag(false);  // clear switching list
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setSwitchGoingFlag(bool flag) -> void {
  std::lock_guard<std::mutex> lock(mLock);
  MY_LOGD("as-is(%d) to-be(%d)", mbSensorSwitchGoing, flag);
  mbSensorSwitchGoing = flag;
  // if switch done, clear list.
  if (!flag)
    mvSwitchingIdList.clear();
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::setSensorState(
  uint32_t const& id,
  SensorStateType type) -> void {
  auto iter = mvSensorStateList.find(id);
  if (iter != mvSensorStateList.end()) {
    if (type == SensorStateType::E_ONLINE) {
        iter->second.eSensorState = SensorStateType::E_ONLINE;
        iter->second.eSensorOnlineStatus = SensorStatusT::E_STREAMING;
        iter->second.iIdleCount = 0;
    } else if (type == SensorStateType::E_OFFLINE) {
        iter->second.eSensorState = SensorStateType::E_OFFLINE;
        iter->second.eSensorOnlineStatus = SensorStatusT::E_NONE;
        iter->second.iIdleCount = 0;
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto SensorStateManager::dump(
  ParsedSensorStateResultT &data) -> void {
  // dump all list for debug
  std::ostringstream oss;
  oss << "online sensor state:";
  oss << "\nStandbySensorIdList:";
  for (auto&& item : data.vStandbySensorIdList) {
      oss << " " << item;
  }
  oss << "\nResumeSensorIdList:";
  for (auto&& item : data.vResumeSensorIdList) {
      oss << " " << item;
  }
  oss << "\nStreamingSensorIdList:";
  for (auto&& item : data.vStreamingSensorIdList) {
      oss << " " << item;
  }
  oss << "\nGotoStandbySensorIdList:";
  for (auto&& item : data.vGotoStandbySensorIdList) {
      oss << " " << item;
  }
  oss << "\nneed online:";
  for (auto&& item : data.vNeedOnlineSensorList) {
      oss << " " << item;
  }
  oss << "\nneed offline:";
  for (auto&& item : data.vNeedOfflineSensorList) {
      oss << " " << item;
  }
  oss << "\nswitching:";
  for (auto&& item : mvSwitchingIdList) {
      oss << " " << item;
  }
  oss << "\nmasterId: " << data.masterId;
  oss << "\nprevious masterId: " << data.previousMasterId;
  oss << "\n(awb)masterId: " << data.awbMasterId;
  oss << "\n(ae)masterId: " << data.aeMasterId;
  oss << "\n(awb)previous masterId: " << data.previousAwbMasterId;
  oss << "\n(ae)previous masterId: " << data.previousAeMasterId;
  oss << "\ncustom Sync3A masterId: " << data.customSync3AMasterId;
  MY_LOGI("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
};  // namespace sensorcontrol
};  // namespace NSCam
