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

#define LOG_TAG "MtkCam/TryBuildParamGeneratorPerformance"
//
#include "hw/camsys/resource_decision/client/generator/TryBuildParamGeneratorPerf.h"
//
#include <mutex>
#include <memory>
#include <vector>
#include <unordered_map>
#include <utility>
#include <set>
#include <string>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"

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

using NSCam::camsys::pipemgr::isp7::NO_SENSOR;

namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
TryBuildParamGeneratorPerformance::~TryBuildParamGeneratorPerformance() {
  std::lock_guard<std::mutex> _lk(mLock);
  if (!mTryBuildQueue.empty()) {
    MY_LOGW("~dtor, while TryBuild Process is NOT done yet!");
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerformance::getUnifiedHwMode(
    SensorId_T const& sensorId,
    std::set<Mode_T> const& seamlessGroup,
    ModeMap<HardwareMode> const& hwModeMap,
    ModeMap<ModeData> const& modeDataMap) -> HardwareMode {
  /**
   * To reduce tryBuild num, for seamless group that contains specified hwMode,
   * for feature limitation or preference, we try ONLY the specified hwMode
   * (Since we align hwMode for final decision to avoid sw standby mode)
   * NOTE: FULL MODE is special case that we ignore it during hwMode alignment
   */
  std::string modeMsg;
  std::set<HardwareMode> specifyHwModeList;
  // search if specified hwMode exists for input seamless group
  for (auto const& mode : seamlessGroup) {
    if (mode == SCENARIO_NONE) continue;
    CAM_ULOGM_ASSERT(hwModeMap.find(mode) != hwModeMap.end(),
      "Id(%u) Mode(%d) not found in hwModeMap!", sensorId, mode);
    auto const& hwMode = hwModeMap.at(mode);
    auto const& featHint = modeDataMap.at(mode).featureHint;
    // feature specified hwMode exist (except for FULL_MODE)
    if (featHint.getResolution() == RESOLUTION_8K) {
      mIgnoreDecisionMap[sensorId].insert(mode);
    } else if (hwMode != HARDWARE_MODE_DEFAULT) {
      specifyHwModeList.insert(hwMode);
    }
    modeMsg += std::to_string(mode) + " ";
  }
  // unify hwMode if only single specified hwMode exists
  auto unifiedHwMode = (specifyHwModeList.size() == 1) ?
    *(specifyHwModeList.begin()) : HARDWARE_MODE_DEFAULT;
  MY_LOGD("SensorId(%u), SeamlessGroup(%s): hwMode(%d)",
          sensorId, modeMsg.c_str(), unifiedHwMode);
  return unifiedHwMode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerformance::init(InitInfo const& initInfo) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  mSessionType = initInfo.sessionType;
  mSlbSizeMap = *(initInfo.pSlbSizeTable);
  auto const& dataMap = *(initInfo.pDataMap);
  auto const& rawTable = *(initInfo.pRawTable);
  auto const& hwModeTable = *(initInfo.pHwModeTable);
  // initialize tryBuild queue (hw setting combination for tryBuild)
  for (auto const& [sensorId, sensorData] : dataMap) {
    CAM_ULOGM_ASSERT(rawTable.find(sensorId) != rawTable.end(),
                     "Failed to find Id(%u) in rawTable, check!", sensorId);
    CAM_ULOGM_ASSERT(hwModeTable.find(sensorId) != hwModeTable.end(),
                     "Failed to find Id(%u) in hwModeTable, check!", sensorId);
    CAM_ULOGM_ASSERT(mSlbSizeMap.find(sensorId) != mSlbSizeMap.end(),
                     "Failed to find Id(%u) in slbSizeTable, check!", sensorId);
    // parse raw
    auto raws = rawTable.at(sensorId);
    if (raws == 0) {
      raws = getStrongestRaw(initInfo.availableRaws);
      MY_LOGD_IF(mLogLevel, "Raw-Switch case, try w/ strongest raw(%u)",
                 static_cast<uint32_t>(raws));
    }
    mAppliedRawsMap[sensorId] = raws;
    if (sensorId == NO_SENSOR) {
      MY_LOGD("SensorId(%u), skip tryBuild", sensorId);
      continue;
    }
    auto const& hwModeMap = hwModeTable.at(sensorId);
    auto const& seamlessGroups = dataMap.at(sensorId).seamlessGroups;
    auto const& modeDataMap = dataMap.at(sensorId).modeDataMap;
    //
    std::set<Mode_T> remainModeSet;
    for (auto const& [mode, modeData] : modeDataMap) {
      if (mode == SCENARIO_NONE) continue;
      remainModeSet.insert(mode);
    }
    // generate tryBuild queue
    int32_t groupNum = 0;
    for (auto const& group : seamlessGroups) {
      // try single hwMode for same seamless group to reduce tryBuild times
      auto unifiedHwMode =
        getUnifiedHwMode(sensorId, group, hwModeMap, modeDataMap);
      // add to tryBuild queue
      int32_t groupId = (group.size() > 1) ? groupNum : NON_SEAMLESS_GID;
      for (auto const& mode : group) {
        // parse setting
        CAM_ULOGM_ASSERT(modeDataMap.find(mode) != modeDataMap.end(),
          "Id(%u), Mode(%d) NOT found in modeDataMap", sensorId, mode);
        auto const& modeData = modeDataMap.at(mode);
        // For m2m sensor & pipeline reconfig modes: skip tryBuild
        if (mode == SCENARIO_NONE) {
          MY_LOGD("SensorId(%u), Mode(%d) skip tryBuild", sensorId, mode);
          continue;
        }
        auto const& parsedBin = parseBinMode(sensorId, mode, modeData.bin);
        auto const& hwMode = hwModeTable.at(sensorId).at(mode);
        auto const& parsedHwModeList = parseHwMode(sensorId, mode, hwMode);
        // unspecified hwMode & unified hwMode exist
        bool bApplyUnifiedHwMode = (hwMode == HARDWARE_MODE_DEFAULT &&
                                    unifiedHwMode != HARDWARE_MODE_DEFAULT);
        for (auto const& [parsedHwMode, slbSize] : parsedHwModeList) {
          if (bApplyUnifiedHwMode && parsedHwMode != unifiedHwMode) continue;
          mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
            sensorId, mode, raws, parsedBin, parsedHwMode, slbSize));
        }
        mSeamlessInfoMap[sensorId][groupId].insert(mode);
        remainModeSet.erase(mode);
      }
      groupNum++;
    }
    // add remain sensorModes to queue (NOT defined in seamless groups)
    for (auto const& mode : remainModeSet) {
      MY_LOGW_IF(mLogLevel, "Id(%u): add mode(%d), that's NOT in seamlessGrps!",
                 sensorId, mode);
      // parse setting
      auto const& modeData = modeDataMap.at(mode);
      auto const& parsedBin = parseBinMode(sensorId, mode, modeData.bin);
      auto const& hwMode = hwModeTable.at(sensorId).at(mode);
      auto const& parsedHwModeList = parseHwMode(sensorId, mode, hwMode);
      for (auto const& [parsedHwMode, slbSize] : parsedHwModeList) {
        mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
          sensorId, mode, raws, parsedBin, parsedHwMode, slbSize));
      }
      mSeamlessInfoMap[sensorId][NON_SEAMLESS_GID].insert(mode);
    }
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerformance::appendSetting(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    uint8_t const& raws,
    Bin const& bin,
    HardwareMode const& hwMode,
    uint32_t const& slbSize) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(sensorMode != SCENARIO_NONE,
                  "Append SCENARIO_NONE to sensorId(%u), check!", sensorId);
  // take pipeline reconfig appending mode as non-seamless mode
  mSeamlessInfoMap[sensorId][NON_SEAMLESS_GID].insert(sensorMode);
  // parse hw settings
  mSlbSizeMap[sensorId][sensorMode] = slbSize;
  auto parsedRaws = (raws <= 0) ? mAppliedRawsMap.at(sensorId) : raws;
  auto parsedBin = parseBinMode(sensorId, sensorMode, bin);
  auto parsedHwModeList = parseHwMode(sensorId, sensorMode, hwMode);
  CAM_ULOGM_ASSERT(!parsedHwModeList.empty(), "Empty parsedHwModeList, check!");
  // add to queue
  for (auto const& [parsedHwMode, slb] : parsedHwModeList) {
    mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
      sensorId, sensorMode, parsedRaws, parsedBin, parsedHwMode, slb));
    MY_LOGD("Add: Id(%u), Mode(%d), Raws(%u), Bin(%d), HwMode(%d), slbSize(%u)",
            sensorId, sensorMode, parsedRaws, parsedBin, parsedHwMode, slb);
  }
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerformance::getTryBuildResource()
    -> std::shared_ptr<TryBuildParam> {
  std::lock_guard<std::mutex> _lk(mLock);
  // Return nullptr to hint that tryBuild process is done
  if (mTryBuildQueue.empty()) {
    if (!mbTryBuildProcessOngoing) {
      MY_LOGD("Currently NOT running tryBuild process, return!");
      mPreviousTryBuildSetting = nullptr;
      return nullptr;
    }
    // current tryBuild process done => trigger final decision
    if (triggerHwSettingDecision()) {
      MY_LOGD("tryBuild process & hwSetting decision done, return!");
      mResultMap.clear();
      mSeamlessInfoMap.clear();
      mbTryBuildProcessOngoing = false;
      mPreviousTryBuildSetting = nullptr;
      return nullptr;
    } else {
      CAM_ULOGM_ASSERT(!mTryBuildQueue.empty(),
        "Expect non-empty tryBuild queue for further tryBuild");
      MY_LOGD("hwSetting decision failed, require further tryBuild");
    }
  }
  // initial state
  if (mPreviousTryBuildSetting == nullptr) {
    MY_LOGD("Initial Setting for TryBuild");
    CAM_ULOGM_ASSERT(!mTryBuildQueue.empty(), "Unexpected empty TryBuildQueue");
  }
  // update and pop queue
  mPreviousTryBuildSetting = mTryBuildQueue.front();
  mTryBuildQueue.pop_front();
  mbTryBuildProcessOngoing = true;
  return mPreviousTryBuildSetting;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerformance::updateTryBuildResult(
    int32_t const& status,
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    TryBuildSuggestion const& tryBuildSuggest) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  // update TryBuild status
  auto tryBuildStatus = static_cast<TryBuildStatus>(status);
  auto const& [raws_suggest, freq, slb_suggest, camsvPixel] = tryBuildSuggest;
  auto const& [tryId, tryMode,
               raws, bin, hwMode, slbSize] = *(mPreviousTryBuildSetting);
  // check update setting is consistent with tryBuild setting
  CAM_ULOGM_ASSERT((sensorId == tryId && sensorMode == tryMode),
                   "Input: (%u, %d) != tryBuild setting: (%u, %d), check flow!",
                   sensorId, sensorMode, tryId, tryMode);
  // check if <id, mode> if found in table
  auto isExist = [](auto const& table, SensorId_T const id, Mode_T const mode) {
    return table.find(id) != table.end() &&
           table.at(id).find(mode) != table.at(id).end();
  };
  // remove item if <sensorId, sensorMode> is found in target table
  auto removeItem = [&](auto& container) {
    if (isExist(container, sensorId, sensorMode)) {
      container.at(sensorId).erase(sensorMode);
      if (container.at(sensorId).empty()) container.erase(sensorId);
    }
  };
  // To reduce tryBuild times & avoid sw standby, we try ONLY single hwMode
  // in same seamless group if feature specified,
  // However, tryBuild failed, we have to try w/ the other hwMode
  auto addTryBuildSettingIfRequired = [&, this]() {
    auto [nextId, nextMode, _r, _b, _h, _s] = *(mTryBuildQueue.front());
    if (nextId == sensorId && nextMode == sensorMode) return false;
    uint32_t trySlbSize = 0;
    HardwareMode tryHwMode = HARDWARE_MODE_DEFAULT;
    if (hwMode == HARDWARE_MODE_DCIF) {
      tryHwMode = HARDWARE_MODE_ON_THE_FLY;
    } else {
      tryHwMode = HARDWARE_MODE_DCIF;
      if (isExist(mSlbSizeMap, sensorId, sensorMode)) {
        trySlbSize = mSlbSizeMap.at(sensorId).at(sensorMode);
      }
    }
    mTryBuildQueue.push_front(std::make_shared<TryBuildParam>(
      sensorId, sensorMode, raws, bin, tryHwMode, trySlbSize));
    return true;
  };
  // handle cases for different tryBuildStatus
  if (tryBuildStatus == TryBuildStatus::FAILED) {
    MY_LOGD("Id(%u), Mode(%d): raws(%u), hwMode(%d), bin(%d), slb(%u), failed!",
            sensorId, sensorMode, raws, hwMode, bin, slbSize);
    // record tryBuild failed hw setting
    if (mResultMap[sensorId].find(sensorMode) != mResultMap[sensorId].end() &&
        mResultMap.at(sensorId).at(sensorMode).size() > 0) {
      MY_LOGD("Id(%u), Mode(%d): already exist success hw setting, don't care",
              sensorId, sensorMode);
    } else {
      mFailedParamMap[sensorId][sensorMode].push_back(
        ResourceInfoParam(raws, bin, hwMode, slbSize, 0));
      // BIN_ON (or specified bin): tryBuild failed
      if (bin == BIN_ON || isExist(mSpecifiedBinTable, sensorId, sensorMode)) {
        // Both (or specified) hwMode failed => no more possible combination
        if (isAllPossibleHwModeFailed(sensorId, sensorMode)) {
          CAM_ULOGM_ASSERT(mSpecifiedRawNum == 0,
            "Throughput not enough with specified raw(%u): id(%u), raws(%u). "
            "PLEASE CHECK USER'S SETTING! (Do adb cmds meet expectation?)",
            mSpecifiedRawNum, sensorId, raws);
          CAM_ULOGM_ASSERT(
            !isExist(mSpecifiedHwModeTable, sensorId, sensorMode),
            "Throughput not enough with specified hwMode(%d), with raws(%u). "
            "PLEASE CHECK USER'S SETTING! (Do adb cmds meet expectation?)",
            hwMode, raws);
          CAM_ULOGM_ASSERT(!isExist(mSpecifiedBinTable, sensorId, sensorMode),
                           "Specified Bin(%d) failed, check!", bin);
          CAM_ULOGM_ASSERT(false, "BIN_ON failed, no possible combination!");
        } else {
          MY_LOGD_IF(mLogLevel && addTryBuildSettingIfRequired(),
                     "tryBuild with substitute hwMode due to tryBuild fail");
        }
      } else {
        // tryBuild failed for both hwMode => try BIN_ON
        if (isAllPossibleHwModeFailed(sensorId, sensorMode)) {
          MY_LOGD("SensorId(%u), mode(%d) tryBuild failed, try BIN_ON",
                  sensorId, sensorMode);
          for (auto const& param : mFailedParamMap[sensorId].at(sensorMode)) {
            auto const& [_raws, _bin, _hwMode, _slbSize, _camsv] = param;
            mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
              sensorId, sensorMode, _raws, BIN_ON, _hwMode, _slbSize));
          }
          mFailedParamMap.at(sensorId).erase(sensorMode);
        } else {
          MY_LOGD_IF(mLogLevel && addTryBuildSettingIfRequired(),
                     "tryBuild with substitute hwMode due to tryBuild fail");
        }
      }
    }
  } else if (tryBuildStatus == TryBuildStatus::OK) {
    MY_LOGD("Id(%u), Mode(%d) tryBuild success! "
            "{raws(%u), hwMode(%d), bin(%d), slb(%u), freq(%u), camsv(%u)}",
            sensorId, sensorMode, raws_suggest, hwMode, bin, slb_suggest,
            freq, camsvPixel);
    // Non-seamless sensor mode skip further tryBuild for speed up:
    // 1. achieve lowest freq
    // 2. 2ch platform should prevent DC, apply OTF even with higher isp freq
    if ((freq == mOptimalIspFreq || mbIs2chPlatform) &&
        !inSeamlessGroup(sensorId, sensorMode) && !mTryBuildQueue.empty())  {
      auto [nextId, nextMode, _r, _b, _h, _s] = *(mTryBuildQueue.front());
      if (nextId == sensorId && nextMode == sensorMode) {
        MY_LOGD("Id(%u), Mode(%d): isOptimalFreq(%d), is2chPlatform(%d), skip",
          sensorId, sensorMode, (freq == mOptimalIspFreq), mbIs2chPlatform);
        mTryBuildQueue.pop_front();
      }
    }
    // record success result
    mResultMap[sensorId][sensorMode].push_back({
      .raws = raws_suggest,
      .hwMode = hwMode,
      .bin = bin,
      .freq = freq,
      .slbSize = slb_suggest,
      .camsvPixelMode = camsvPixel,
    });
    // tryBuild success for <id, mode> => remove items from failed param table
    removeItem(mFailedParamMap);
  } else {
    CAM_ULOGM_ASSERT(false, "Unexpected status(%d), check!", status);
    return -1;
  }
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerformance::hwModeDecision(
    SensorId_T const& sensorId,
    ModeMap<std::vector<TryBuildResult>> const& resultMap,
    std::set<Mode_T> const& seamlessGroup) -> HardwareMode {
  /**
   * 1. Unify hwMode as possible to avoid sw standby mode
   * 2. Try best to have lower isp clock result for power saving
   * 2. Give priority to OTF for lower memory consumption
   */
  // modes in ignore list do NOT influence the final hwMode decision (FULL MODE)
  std::set<Mode_T> ignoreList;
  if (mIgnoreDecisionMap.find(sensorId) != mIgnoreDecisionMap.end()) {
    ignoreList = mIgnoreDecisionMap.at(sensorId);
  }
  // key: 0 for equal freq, 1 for OTF, 2 for DC
  std::string modeMsg;
  std::unordered_map<int32_t, std::vector<Mode_T>> preferHwModeMap;
  for (auto const& mode : seamlessGroup) {
    CAM_ULOGM_ASSERT(resultMap.find(mode) != resultMap.end(),
      "Id(%u): Mode(%d) is not found in resultMap, check!", sensorId, mode);
    auto const& resultList = resultMap.at(mode);
    if (resultList.size() == 1) {
      // only single hw mode pass tryBuild, maybe feature specified hwMode
      bool ignored = true;
      if (ignoreList.find(mode) == ignoreList.end()) {
        int32_t key = static_cast<int32_t>(resultList[0].hwMode);
        preferHwModeMap[key].push_back(mode);
        ignored = false;
      }
      MY_LOGD_IF(mLogLevel, "Id(%u), Mode(%d): single hwMode(%d), ignored(%d)",
                 sensorId, mode, resultList[0].hwMode, ignored);
    } else if (resultList.size() == 2) {
      int32_t key = 0;
      if (mbIs2chPlatform) {
        // for 2ch platform, always prefer OTF
        key = static_cast<int32_t>(HARDWARE_MODE_ON_THE_FLY);
      } else {
        // compare freq for decision
        if (resultList[0].freq < resultList[1].freq) {
          key = static_cast<int32_t>(resultList[0].hwMode);
        } else if (resultList[0].freq > resultList[1].freq) {
          key = static_cast<int32_t>(resultList[1].hwMode);
        }
      }
      preferHwModeMap[key].push_back(mode);
      MY_LOGD_IF(mLogLevel, "Id(%u), Mode(%d): bIs2ch(%d), prefer hwMode(%d)",
                 sensorId, mode, mbIs2chPlatform, key);
    } else {
      CAM_ULOGM_ASSERT(false, "Id(%u), mode(%d): unexpected result size(%u)",
        sensorId, mode, static_cast<uint32_t>(resultList.size()));
    }
    modeMsg += std::to_string(mode) + " ";
  }
  // parse preferHwModeMap for hwMode decision for input seamless group
  if (preferHwModeMap.find(1) != preferHwModeMap.end() &&
      !preferHwModeMap.at(1).empty()) {
    MY_LOGD("Id(%u), Modes(%s): prefer OTF", sensorId, modeMsg.c_str());
    return HARDWARE_MODE_ON_THE_FLY;
  } else if (preferHwModeMap.find(2) != preferHwModeMap.end() &&
            !preferHwModeMap.at(2).empty()) {
    MY_LOGD("Id(%u), Modes(%s): prefer DC", sensorId, modeMsg.c_str());
    return HARDWARE_MODE_DCIF;
  } else {
    MY_LOGD("Id(%u), Modes(%s): select OTF", sensorId, modeMsg.c_str());
    return HARDWARE_MODE_ON_THE_FLY;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerformance::triggerHwSettingDecision() -> bool {
  CAM_ULOGM_ASSERT(mTryBuildQueue.empty(),
    "Expect hwSettingDecision after tryBuild process done, check flow!");
  // get result for target hwMode
  auto getTargetResult = [](std::vector<TryBuildResult> const& resultList,
                            HardwareMode const& targetHwMode) {
    if (resultList.size() == 1) return resultList[0];
    for (auto const& result : resultList) {
      if (result.hwMode == targetHwMode) return result;
    }
    CAM_ULOGM_ASSERT(false,
      "Failed to find target hwMode(%d) result", targetHwMode);
    return resultList[0];
  };
  // do decision based on tryBuild results
  for (auto const& [sensorId, modeMap] : mResultMap) {
    CAM_ULOGM_ASSERT(
      mSeamlessInfoMap.find(sensorId) != mSeamlessInfoMap.end(),
      "sensorId(%d) not found in mSeamlessInfoMap, check!", sensorId);
    std::set<uint8_t> rawsList;
    // unify hwMode decision for each seamless group => avoid sw standby
    for (auto const& [gId, group] : mSeamlessInfoMap.at(sensorId)) {
      // non-seamless sensor modes
      if (gId == NON_SEAMLESS_GID) {
        for (auto const& mode : group) {
          std::set<Mode_T> hackedGroup {mode};
          auto preferHwMode = hwModeDecision(sensorId, modeMap, hackedGroup);
          auto const& result = getTargetResult(modeMap.at(mode), preferHwMode);
          rawsList.insert(result.raws);
          mFinalDecisionTable[sensorId].insert(
            {mode, {result.raws, result.bin, result.hwMode,
                    result.slbSize, result.camsvPixelMode}});
        }
      } else {
        auto preferHwMode = hwModeDecision(sensorId, modeMap, group);
        for (auto const& mode : group) {
          auto const& result = getTargetResult(modeMap.at(mode), preferHwMode);
          rawsList.insert(result.raws);
          mFinalDecisionTable[sensorId].insert(
            {mode, {result.raws, result.bin, result.hwMode,
                    result.slbSize, result.camsvPixelMode}});
        }
      }
    }
    // unify raws decision for each sensor (do NOT support dynamic twin)
    MY_LOGW_IF(!unifyRawDecision(sensorId, rawsList), "Failed to unify raw!");
  }
  return mTryBuildQueue.empty();
}
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
