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

#define LOG_TAG "MtkCam/TryBuildParamGeneratorBasic"
//
#include "hw/camsys/resource_decision/client/generator/TryBuildParamGeneratorBasic.h"
//
#include <vector>
#include <unordered_map>
#include <map>
#include <utility>
#include <mutex>
#include <memory>
#include <deque>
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

namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
TryBuildParamGeneratorBasic::~TryBuildParamGeneratorBasic() {
  std::lock_guard<std::mutex> _lk(mLock);
  if (!mTryBuildQueue.empty()) {
    MY_LOGW("~dtor, while TryBuild Process is NOT done yet!");
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::init(InitInfo const& initInfo) -> bool {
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
    if (sensorId == pipemgr::isp7::NO_SENSOR) {
      MY_LOGD("SensorId(%u), skip tryBuild", sensorId);
      continue;
    }
    // generate tryBuild queue
    for (auto const& [mode, modeData] : sensorData.modeDataMap) {
      CAM_ULOGM_ASSERT(
        hwModeTable.at(sensorId).find(mode) != hwModeTable.at(sensorId).end(),
        "Id(%u) Mode(%d) not found in hwModeTable!", sensorId, mode);
      CAM_ULOGM_ASSERT(
        mSlbSizeMap.at(sensorId).find(mode) != mSlbSizeMap.at(sensorId).end(),
        "Id(%u) Mode(%d) not found in mSlbSizeMap!", sensorId, mode);
      // hint m2m flow with sensor(NO_SENSOR) & mode(SCENARIO_NONE)
      if (mode == SCENARIO_NONE) {
        MY_LOGD("SensorId(%u), Mode(%d) skip tryBuild", sensorId, mode);
        continue;
      }
      // parse setting
      auto const& parsedBin = parseBinMode(sensorId, mode, modeData.bin);
      auto const& hwMode = hwModeTable.at(sensorId).at(mode);
      auto const& parsedHwModeList = parseHwMode(sensorId, mode, hwMode);
      // add to queue
      for (auto const& [parsedHwMode, slbSize] : parsedHwModeList) {
        mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
          sensorId, mode, raws, parsedBin, parsedHwMode, slbSize));
      }
    }
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::parseBinMode(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    Bin const& bin) -> Bin {
  // by default, apply specified bin mode
  Bin parsedBin = bin;
  if (bin == BIN_AUTO) {
    MY_LOGD_IF(mLogLevel, "Id(%u), Mode(%d): BIN_AUTO, set as BIN_OFF and try",
               sensorId, sensorMode);
    parsedBin = BIN_OFF;
  } else {
    MY_LOGD_IF(mLogLevel, "Id(%u), Mode(%d): specified Bin(%d)",
               sensorId, sensorMode, bin);
    // add to specified_bin table
    mSpecifiedBinTable[sensorId].insert(sensorMode);
  }
  return parsedBin;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::parseHwMode(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    HardwareMode const& hwMode)
    -> std::vector<std::pair<HardwareMode, uint32_t>> {
  std::vector<std::pair<HardwareMode, uint32_t>> parsedHwModeList;
  uint32_t slbSize = 0;
  if (mSlbSizeMap.find(sensorId) != mSlbSizeMap.end() &&
      mSlbSizeMap[sensorId].find(sensorMode) != mSlbSizeMap[sensorId].end()) {
    slbSize = mSlbSizeMap.at(sensorId).at(sensorMode);
  }
  if (hwMode == HARDWARE_MODE_DEFAULT) {
    MY_LOGD_IF(mLogLevel, "Id(%u), Mode(%d): unspecified hwMode, try OTF & DC",
               sensorId, sensorMode);
    parsedHwModeList.push_back(std::make_pair(HARDWARE_MODE_ON_THE_FLY, 0));
    parsedHwModeList.push_back(std::make_pair(HARDWARE_MODE_DCIF, slbSize));
  } else {
    MY_LOGD_IF(mLogLevel, "Id(%u), Mode(%d): specified hwMode(%d)",
               sensorId, sensorMode, hwMode);
    if (hwMode != HARDWARE_MODE_DCIF) slbSize = 0;
    parsedHwModeList.push_back(std::make_pair(hwMode, slbSize));
    // add to specified hwMode table
    mSpecifiedHwModeTable[sensorId].insert(sensorMode);
  }
  return parsedHwModeList;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::getStrongestRaw(
    uint8_t const& raws,
    bool const& bInverse) -> uint8_t {
  // for bInverse = true, take weakest raw
  CAM_ULOGM_ASSERT(raws > 0, "Invalid raws(%u)", static_cast<uint32_t>(raws));
  uint8_t targetRaw = 0;
  uint8_t remainRaws = raws;
  for (int32_t bit = 0; remainRaws > 0; bit++, remainRaws >>= 1) {
    if ((remainRaws & 0x1) > 0) {
      targetRaw = (1 << bit);
      // for strongest raw => get the raw with smallest bit => break
      if (!bInverse) break;
    }
  }
  return targetRaw;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::calculateRawNum(uint8_t raws) -> uint32_t {
  // Each bit stands for an individual raw: calculate the num of "bit 1"
  uint32_t rawNum = 0;
  while (raws) {
    raws &= raws - 1;
    rawNum += 1;
  }
  return rawNum;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::unifyRawDecision(
    SensorId_T const& sensorId,
    std::set<uint8_t> const& rawsList) -> bool {
  // raws decision
  CAM_ULOGM_ASSERT(!rawsList.empty(), "Empty rawsList, check!");
  if (rawsList.size() > 1) {
    // for multiple raws result, unify by raws with max raw num
    uint8_t unifiedRaws = 0;
    uint32_t maxRawNum = 0;
    for (auto const& raws : rawsList) {
      auto rawNum = calculateRawNum(raws);
      if (rawNum > maxRawNum) {
        unifiedRaws = raws;
        maxRawNum = rawNum;
      }
    }
    MY_LOGD("SensorId(%u): unify raws setting with: %u", sensorId, unifiedRaws);
    CAM_ULOGM_ASSERT(
      mFinalDecisionTable.find(sensorId) != mFinalDecisionTable.end(),
      "SensorId(%d) is not found in mFinalDecisionTable, check!", sensorId);
    for (auto& [mode, infoParam] : mFinalDecisionTable.at(sensorId)) {
      infoParam.raws = unifiedRaws;
    }
  } else {
    uint8_t raws = *(rawsList.begin());
    MY_LOGD("SensorId(%u): Single raw decision(%u), skip unify process",
            sensorId, raws);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::triggerHwSettingDecision() -> bool {
  CAM_ULOGM_ASSERT(mTryBuildQueue.empty(),
    "Expect hwSettingDecision after tryBuild process done, check flow!");
  // categorize tryBuild result for different hwMode
  auto categorizeResult = [](std::vector<TryBuildResult> const& resultList) {
    if (resultList[0].hwMode == HARDWARE_MODE_ON_THE_FLY) {
      return std::make_pair(resultList[0], resultList[1]);
    } else {
      return std::make_pair(resultList[1], resultList[0]);
    }
  };
  // record decision result for each <id, mode>
  auto addSettingToTable = [this](TryBuildResult const& result,
                                  SensorId_T const& id, Mode_T const& mode) {
    mFinalDecisionTable[id].insert(
      {mode, {result.raws, result.bin, result.hwMode,
              result.slbSize, result.camsvPixelMode}});
  };
  for (auto const& [id, modeMap] : mResultMap) {
    std::set<uint8_t> rawsList;
    // hwMode & bin decision (per mode)
    for (auto const& [mode, resultList] : modeMap) {
      if (resultList.size() == 1) {
        MY_LOGD_IF(mLogLevel,
          "Id(%u), Mode(%d): Single hwMode(%d) result, apply directly",
          id, mode, resultList[0].hwMode);
        addSettingToTable(resultList[0], id, mode);
        rawsList.insert(resultList[0].raws);
      } else if (resultList.size() == 2) {
        // compare isp freq for final decision
        auto const& [otfResult, dcResult] = categorizeResult(resultList);
        if (mbIs2chPlatform || (otfResult.freq <= dcResult.freq)) {
          MY_LOGD_IF(mLogLevel && mbIs2chPlatform,
            "Id(%u), Mode(%d): Is2ch(%d), OTF freq(%u), DC freq(%u), apply OTF",
            id, mode, mbIs2chPlatform, otfResult.freq, dcResult.freq);
          addSettingToTable(otfResult, id, mode);
          rawsList.insert(otfResult.raws);
        } else {
          MY_LOGD_IF(mLogLevel,
            "Id(%u), Mode(%d): Is2ch(%d), OTF freq(%u), DC freq(%u), apply DC",
            id, mode, mbIs2chPlatform, otfResult.freq, dcResult.freq);
          addSettingToTable(dcResult, id, mode);
          rawsList.insert(dcResult.raws);
        }
      } else {
        CAM_ULOGM_ASSERT(false, "id(%u), mode(%d): Unexpected result size(%u)",
                         id, mode, static_cast<uint32_t>(resultList.size()));
      }
    }
    // raws decision
    MY_LOGW_IF(!unifyRawDecision(id, rawsList), "Failed to unify raw!");
  }
  return mTryBuildQueue.empty();
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::getHwSettingDecisionResult(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode) -> ResourceInfoParam {
  std::lock_guard<std::mutex> _lk(mLock);
  auto isFound = [](auto const& container, auto const& target) {
    return container.find(target) != container.end();
  };
  CAM_ULOGM_ASSERT(mTryBuildQueue.empty(),
    "Expect query hwSetting decision after tryBuild process done, check flow!");
  CAM_ULOGM_ASSERT(isFound(mFinalDecisionTable, sensorId) &&
                   isFound(mFinalDecisionTable.at(sensorId), sensorMode),
                   "Id(%d), Mode(%d) is not found in mFinalDecisionTable!",
                   sensorId, sensorMode);
  return mFinalDecisionTable.at(sensorId).at(sensorMode);
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::getTryBuildResource()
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
auto TryBuildParamGeneratorBasic::appendSetting(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    uint8_t const& raws,
    Bin const& bin,
    HardwareMode const& hwMode,
    uint32_t const& slbSize) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(sensorMode != SCENARIO_NONE,
                  "Append SCENARIO_NONE to sensorId(%u), check!", sensorId);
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
auto TryBuildParamGeneratorBasic::isAllPossibleHwModeFailed(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode) -> bool {
  // query if all qualified hwMode is tried for input <id, mode>
  auto isExist = [](auto const& table, SensorId_T const id, Mode_T const mode) {
    return table.find(id) != table.end() &&
           table.at(id).find(mode) != table.at(id).end();
  };
  // check if <id, mode> failed before => w/ previous hwMode setting
  if (isExist(mFailedParamMap, sensorId, sensorMode)) {
    // single choice for specified case || two choice (OTF & DC) for default
    if (isExist(mSpecifiedHwModeTable, sensorId, sensorMode) ||
        mFailedParamMap.at(sensorId).at(sensorMode).size() == 2) {
      return true;
    }
  }
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorBasic::updateTryBuildResult(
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
        }
      } else {
        // tryBuild failed for both hwMode => try BIN_ON
        if (isAllPossibleHwModeFailed(sensorId, sensorMode)) {
          MY_LOGD("SensorId(%u), mode(%d) tryBuild failed, try BIN_ON",
                  sensorId, sensorMode);
          for (auto const& param : mFailedParamMap[sensorId].at(sensorMode)) {
            auto const& [_raws, _bin, _hwMode, _slbSize, _camsv] = param;
            mTryBuildQueue.push_front(std::make_shared<TryBuildParam>(
              sensorId, sensorMode, _raws, BIN_ON, _hwMode, _slbSize));
          }
          mFailedParamMap.at(sensorId).erase(sensorMode);
        }
      }
    }
  } else if (tryBuildStatus == TryBuildStatus::OK) {
    MY_LOGD("Id(%u), Mode(%d) tryBuild success! "
            "{raws(%u), hwMode(%d), bin(%d), slb(%u), freq(%u), camsv(%u)}",
            sensorId, sensorMode, raws_suggest, hwMode, bin, slb_suggest,
            freq, camsvPixel);
    // skip further tryBuild (DC) when achieve lowest freq or 2ch platform
    if ((freq == mOptimalIspFreq || mbIs2chPlatform) &&
        !mTryBuildQueue.empty()) {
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
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
