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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef HW_CAMSYS_CAM_DELIVER_FRAMECONTEXT_H_
#define HW_CAMSYS_CAM_DELIVER_FRAMECONTEXT_H_
//
#include <map>
#include <mutex>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
//

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class FrameContext {
 public:
  struct SensorState {
    std::string toStr() const {
      std::ostringstream oss;
      oss << "(M:";
      if (sensorMode == SCENARIO_NONE)
        oss << "NONE";
      else if (sensorMode == SCENARIO_DEFAULT)
        oss << "DEFAULT";
      else
        oss << sensorMode;

      oss << " mwM:";
      if (mwSensorMode == SCENARIO_NONE)
        oss << "NONE";
      else if (mwSensorMode == SCENARIO_DEFAULT)
        oss << "DEFAULT";
      else
        oss << mwSensorMode;

      oss << " A:" << activeStateToStr(activeState)
          << " S:" << streamingStateToStr(streamingState)
          << " NC:" << bNeedCfg
          << " NE:" << bNeedEnq
          << " isFlushed:" << bIsFlushed
          << " LowFps:" << bIsLowFps;
      oss << ") ";
      return oss.str();
    }

    std::string activeStateToStr(const ActiveState s) const {
      switch (s) {
        case ACTIVE_STATE_NONE:
          return "NONE";
        case ACTIVE_STATE_ON:
          return "ON";
        case ACTIVE_STATE_OFF:
          return "OFF";
        case ACTIVE_STATE_SUSPEND:
          return "SUSPEND";
        case ACTIVE_STATE_RESUME:
          return "RESUME";
        default:
          return "UNKNOWN";
      }
    }

    std::string streamingStateToStr(const StreamingOnState s) const {
      switch (s) {
        case STREAMING_ON_STATE_NONE:
          return "NONE";
        case STREAMING_ON_STATE_STREAMING:
          return "ON_STREAMING";
        case STREAMING_ON_STATE_STANDBY:
          return "ON_STANDBY";
        default:
          return "UNKNOWN";
      }
    }

    uint32_t sensorMode = SCENARIO_NONE;
    uint32_t mwSensorMode = SCENARIO_NONE;
    ActiveState activeState = ACTIVE_STATE_NONE;
    StreamingOnState streamingState = STREAMING_ON_STATE_NONE;

    bool bNeedCfg = false;
    mutable bool bIsCfg = false;
    bool bNeedEnq = false;
    mutable bool bIsEnq = false;
    mutable bool bIsEnquing = false;
    uint8_t raws = 0;
    Bin bin = BIN_OFF;
    bool bIsFlushed = false;
    bool bIsLowFps = false;
  };

  FrameContext() = delete;

  FrameContext(
      const int32_t logLevel,
      const SensorId_T creator,
      const SensorId_T masterId,
      const std::set<uint32_t> syncList,
      const std::set<uint32_t> enqP1NodeList,
      const SensorMap<SensorState> ss,
      const std::set<uint32_t> bindingRawList);

  /****************************************************************************
   *
   ****************************************************************************/
  auto getActiveState(
      const SensorId_T sensorId) const
  -> ActiveState {
    std::unique_lock<std::mutex> lk(mLock);

    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).activeState;
    }
    return ACTIVE_STATE_NONE;
  }

  auto getStreamingState(
      const SensorId_T sensorId) const
  -> StreamingOnState {
    std::unique_lock<std::mutex> lk(mLock);

    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).streamingState;
    }
    return STREAMING_ON_STATE_NONE;
  }

  auto getAllLowFpsSensor() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    std::set<uint32_t> lowFpsSensorList;

    for (const auto& [sensorId, state] : mSensorStateMap) {
      if (state.bIsLowFps) {
        lowFpsSensorList.insert(sensorId);
      }
    }
    return lowFpsSensorList;
  }

  auto getSensorMode(
      const SensorId_T sensorId) const
  -> uint32_t {
    std::unique_lock<std::mutex> lk(mLock);

    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).sensorMode;
    }
    return SCENARIO_NONE;
  }

  auto getCreator() const
  -> uint32_t {
    std::unique_lock<std::mutex> lk(mLock);
    return mCreator;
  }

  auto getMaster() const
  -> uint32_t {
    std::unique_lock<std::mutex> lk(mLock);
    return mMasterId;
  }

  auto getIsNeedConfig(
      const SensorId_T sensorId) const
  -> bool {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).bNeedCfg;
    }
    return false;
  }

  auto getIsAlreadyConfig(
      const SensorId_T sensorId) const
  -> bool {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).bIsCfg;
    }
    return false;
  }

  auto getIsEnquing(
      const SensorId_T sensorId) const
  -> bool {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      return (mSensorStateMap[sensorId].bIsEnquing &&
              !mSensorStateMap[sensorId].bIsEnq);
    }
    return false;
  }

  auto getIsEnqued(
      const SensorId_T sensorId) const
  -> bool {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).bIsEnq;
    }
    return false;
  }

  auto getIsFlushed(
      const SensorId_T sensorId) const
  -> bool {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).bIsFlushed;
    }
    return false;
  }

  auto getIsRawSwitch() const
  -> bool;

  auto getAllList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    std::set<uint32_t> res;
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      res.insert(sensorId);
    }
    return res;
  }

  auto getMwSyncList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    return mMwSyncList;
  }

  auto getActualSyncList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    return mActualSyncList;
  }

  auto setActualSyncList(
    const std::set<uint32_t> syncList) const
  -> void {
    std::unique_lock<std::mutex> lk(mLock);
    mActualSyncList = syncList;
  }

  auto getEnqP1NodeList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    return mEnqP1NodeList;
  }

  auto getNeedCfgList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    std::set<uint32_t> res;
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      if (ss.bNeedCfg)
        res.insert(sensorId);
    }
    return res;
  }

  auto getNeedEnqList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    std::set<uint32_t> res;
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      if (ss.bNeedEnq)
        res.insert(sensorId);
    }
    return res;
  }

  auto getNotCfgCount() const
  -> uint32_t {
    std::unique_lock<std::mutex> lk(mLock);
    int count = 0;
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      if (ss.bNeedCfg && !ss.bIsCfg)
        count++;
    }
    return count;
  }

  // for debug
  auto getNotCfgSensorList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    std::set<uint32_t> notCfgSensorList;
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      if (ss.bNeedCfg && !ss.bIsCfg)
        notCfgSensorList.insert(sensorId);
    }
    return notCfgSensorList;
  }

  auto getNotEnqCount() const
  -> uint32_t {
    std::unique_lock<std::mutex> lk(mLock);
    int count = 0;
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      if (ss.bNeedEnq && !ss.bIsEnq)
        count++;
    }
    return count;
  }

  auto getNonLowFpsNotEnqCount() const
  -> uint32_t {
    std::unique_lock<std::mutex> lk(mLock);
    int count = 0;
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      if (ss.bNeedEnq && !ss.bIsEnq && !ss.bIsLowFps)
        count++;
    }
    return count;
  }

  auto configured(
      const SensorId_T sensorId) const
  -> void {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      mSensorStateMap.at(sensorId).bIsCfg = true;
    }
  }

  auto enquing(
      const SensorId_T sensorId) const
  -> void {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      mSensorStateMap[sensorId].bIsEnquing = true;
    }
  }

  auto enqued(
      const SensorId_T sensorId) const
  -> void {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      mSensorStateMap.at(sensorId).bIsEnquing = false;
      mSensorStateMap.at(sensorId).bIsEnq = true;
    }
  }

  auto setIsBreakFrameSync() const
  -> void {
    std::unique_lock<std::mutex> lk(mLock);
    mIsBreakFrameSync = true;
  }

  auto getIsBreakFrameSync() const
  -> bool {
    std::unique_lock<std::mutex> lk(mLock);
    return mIsBreakFrameSync;
  }

  auto setFrameSyncModeMap(
      const SensorMap<pipemgr::isp7::FrameSyncSwitch> modeMap) const
  -> void {
    std::unique_lock<std::mutex> lk(mLock);
    mSensorFrameSyncModeMap = modeMap;
  }

  auto getFrameSyncModeMap() const
  -> SensorMap<pipemgr::isp7::FrameSyncSwitch> {
    std::unique_lock<std::mutex> lk(mLock);
    return mSensorFrameSyncModeMap;
  }

  auto setLicensePrepared(
      const SensorId_T sensorId) const
  -> void {
    std::unique_lock<std::mutex> lk(mLock);
    mLicensePreparedList.insert(sensorId);
  }

  auto getLicensePreparedList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    return mLicensePreparedList;
  }

  auto getResourceRaws(
      const SensorId_T sensorId) const
  -> uint8_t {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).raws;
    }
    return 0;
  }

  auto getResourceBin(
      const SensorId_T sensorId) const
  -> Bin {
    std::unique_lock<std::mutex> lk(mLock);
    if (mSensorStateMap.count(sensorId)) {
      return mSensorStateMap.at(sensorId).bin;
    }
    return BIN_OFF;
  }

  auto getIsBindingRaw(
      const SensorId_T sensorId) const
  -> bool {
    std::unique_lock<std::mutex> lk(mLock);
    if (mBindingRawList.count(sensorId)) {
      return true;
    }
    return false;
  }

  auto getBindingRawList() const
  -> std::set<uint32_t> {
    std::unique_lock<std::mutex> lk(mLock);
    return mBindingRawList;
  }

  auto getNonLowFpsPrepareLicenseCount() const
  -> uint32_t {
    std::unique_lock<std::mutex> lk(mLock);
    int count = 0;
    for (const auto& [sensorId, ss] : mSensorStateMap) {
      if (!ss.bIsLowFps &&
          ss.bNeedEnq &&
          mLicensePreparedList.count(sensorId))
        count++;
    }
    return count;
  }
  /****************************************************************************
   *
   ****************************************************************************/
  std::string toStr() const {
    std::ostringstream oss;
    oss << "Creator:(" << mCreator << ")"
        << " Master:(" << mMasterId << ")";

    oss << " SensorStateMap:[";
    for (const auto& [k, v] : mSensorStateMap) {
      oss << k << ":" << v.toStr();
    }
    oss << "]";

    oss << " MwSyncList:[";
    for (const auto& sensorId : mMwSyncList) {
      oss << sensorId << " ";
    }
    oss << "]";

    oss << " EnqP1NodeList:[";
    for (const auto& sensorId : mEnqP1NodeList) {
      oss << sensorId << " ";
    }
    oss << "]";

    oss << " ActualSyncList:[";
    for (const auto& sensorId : mActualSyncList) {
      oss << sensorId << " ";
    }
    oss << "]";

    oss << " FrameSyncMode:[";
    for (const auto& [sensorId, mode] : mSensorFrameSyncModeMap) {
      oss << sensorId << ":" << mode <<" ";
    }
    oss << "]";

    oss << " BindingRawList:[";
    for (const auto& sensorId : mBindingRawList) {
      oss << sensorId << " ";
    }
    oss << "]";

    auto cfgCount = getNotCfgCount();
    auto enqCount = getNotEnqCount();
    oss << " notCfgCount(" << (cfgCount ? cfgCount : 0) << ")"
        << " notEnqCount(" << (enqCount ? enqCount : 0) << ")";

    oss << " licensePreparedList:[";
    for (const auto& sensorId : mLicensePreparedList) {
      oss << sensorId << " ";
    }
    oss << "]";

    return oss.str();
  }

 private:
  mutable std::mutex mLock;
  SensorId_T mCreator;
  SensorId_T mMasterId;

  // only support 1 synced group currently
  std::set<uint32_t> mMwSyncList;
  mutable std::set<uint32_t> mActualSyncList;
  std::set<uint32_t> mEnqP1NodeList;
  std::set<uint32_t> mBindingRawList;
  mutable SensorMap<SensorState> mSensorStateMap;
  mutable bool mIsBreakFrameSync = false;
  mutable SensorMap<pipemgr::isp7::FrameSyncSwitch> mSensorFrameSyncModeMap;
  mutable std::set<uint32_t> mLicensePreparedList;

 private:
  int32_t mLogLevel = 0;
};

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_DELIVER_FRAMECONTEXT_H_
