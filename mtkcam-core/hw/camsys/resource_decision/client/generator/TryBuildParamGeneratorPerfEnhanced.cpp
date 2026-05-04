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

#define LOG_TAG "MtkCam/TryBuildParamGeneratorPerformanceEnhanced"
//
#include "hw/camsys/resource_decision/client/generator/TryBuildParamGeneratorPerfEnhanced.h"
//
#include <mutex>
#include <memory>
#include <vector>
#include <unordered_map>
#include <utility>
#include <algorithm>
#include <functional>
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
TryBuildParamGeneratorPerfEnhanced::~TryBuildParamGeneratorPerfEnhanced() {
  std::lock_guard<std::mutex> _lk(mLock);
  if (!mTryBuildQueue.empty()) {
    MY_LOGW("~dtor, while TryBuild Process is NOT done yet!");
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerfEnhanced::init(
    InitInfo const& initInfo) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  mSessionType = initInfo.sessionType;
  mSlbSizeMap = *(initInfo.pSlbSizeTable);
  auto const& dataMap = *(initInfo.pDataMap);
  auto const& rawTable = *(initInfo.pRawTable);
  auto const& hwModeTable = *(initInfo.pHwModeTable);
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
    // sort mode by throughput (high -> low) as tryBuild order
    std::vector<Mode_T> tryBuildOrder;
    MY_LOGW_IF(!getTryBuildOrderList(sensorData.modeDataMap, tryBuildOrder),
               "Failed to get tryBuild order, check!");
    // generate tryBuild queue
    bool isCritical = true;
    for (auto const& mode : tryBuildOrder) {
      CAM_ULOGM_ASSERT(
        hwModeTable.at(sensorId).find(mode) != hwModeTable.at(sensorId).end(),
        "Id(%u) Mode(%d) not found in hwModeTable!", sensorId, mode);
      CAM_ULOGM_ASSERT(
        mSlbSizeMap.at(sensorId).find(mode) != mSlbSizeMap.at(sensorId).end(),
        "Id(%u) Mode(%d) not found in mSlbSizeMap!", sensorId, mode);
      auto const& modeData = sensorData.modeDataMap.at(mode);
      // parse setting
      auto const& parsedBin = parseBinMode(sensorId, mode, modeData.bin);
      auto const& hwMode = hwModeTable.at(sensorId).at(mode);
      auto const& parsedHwModeList = parseHwMode(sensorId, mode, hwMode);
      if (parsedHwModeList.size() == 1) {
        // specified hwMode
        auto const& [parsedHwMode, slbSize] = parsedHwModeList[0];
        mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
          sensorId, mode, raws, parsedBin, parsedHwMode, slbSize));
      } else {
        if (parsedBin != BIN_OFF) {
          // specified bin mode, which might influence throughput
          for (auto const& [parsedHwMode, slbSize] : parsedHwModeList) {
            mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
              sensorId, mode, raws, parsedBin, parsedHwMode, slbSize));
          }
        } else {
          // try both hwModes for the mode w/ largest throughput for decision
          // for the reset sensorModes, follow the hwMode decision
          if (isCritical) {
            for (auto const& [parsedHwMode, slbSize] : parsedHwModeList) {
              mCriticalTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
                sensorId, mode, raws, parsedBin, parsedHwMode, slbSize));
            }
            isCritical = false;
          } else {
            mNeedTryModeMap[sensorId].push(mode);
          }
        }
      }
    }
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerfEnhanced::getTryBuildOrderList(
    ModeMap<ModeData> const& modeDataMap,
    std::vector<Mode_T>& orderList) -> bool {
  // decide tryBuild order by sorting throughput: high -> low
  auto calculateThroughput = [](FeatureHint const& featHint) {
    auto const& sf = featHint.sensorFeature;
    // exposure num
    uint32_t expNum = 1;
    if ((sf & SensorFeature::HDR_STAGGER_3EXP) != SensorFeature::NONE ||
        (sf & SensorFeature::HDR_DCG_3EXP) != SensorFeature::NONE ||
        (sf & SensorFeature::HDR_LBMF_3EXP) != SensorFeature::NONE) {
      expNum = 2;
    } else if ((sf & SensorFeature::HDR_MSTREAM_2EXP) != SensorFeature::NONE ||
        (sf & SensorFeature::HDR_STAGGER_2EXP) != SensorFeature::NONE ||
        (sf & SensorFeature::HDR_DCG_2EXP) != SensorFeature::NONE ||
        (sf & SensorFeature::HDR_LBMF_2EXP) != SensorFeature::NONE) {
      expNum = 3;
    }
    // resolution
    uint32_t resolution = featHint.sensorSize.w * featHint.sensorSize.h;
    // throughput: resolution x fsp x exp_num
    return resolution * featHint.fps * expNum;
  };
  if (modeDataMap.empty()) {
    MY_LOGW("Empty modeDataMap, check!");
    return false;
  }
  std::vector<std::pair<uint32_t, Mode_T>> throughputList;
  // calculate throughput
  for (auto const& [mode, modeData] : modeDataMap) {
    // for SCENARIO_NONE, skip tryBuild
    if (mode == SCENARIO_NONE) continue;
    uint32_t throughput = calculateThroughput(modeData.featureHint);
    throughputList.push_back(std::make_pair(throughput, mode));
  }
  // sort: large -> small
  std::sort(throughputList.begin(), throughputList.end(), std::greater<>());
  // parse
  orderList.clear();
  for (auto const& [throughput, mode] : throughputList) {
    orderList.push_back(mode);
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerfEnhanced::getTryBuildResource()
    -> std::shared_ptr<TryBuildParam> {
  std::lock_guard<std::mutex> _lk(mLock);
  if (!mCriticalTryBuildQueue.empty()) {
    mbIsTryingCriticalSetting = true;
    mbTryBuildProcessOngoing = true;
    MY_LOGD_IF(mLogLevel, "Get TryBuildParam from Critical TryBuildQueue");
    mPreviousTryBuildSetting = mCriticalTryBuildQueue.front();
    mCriticalTryBuildQueue.pop_front();
  } else if (!mTryBuildQueue.empty()) {
    mbIsTryingCriticalSetting = false;
    mbTryBuildProcessOngoing = true;
    MY_LOGD_IF(mLogLevel, "Get TryBuildParam from Normal TryBuildQueue");
    mPreviousTryBuildSetting = mTryBuildQueue.front();
    mTryBuildQueue.pop_front();
  } else {
    mbIsTryingCriticalSetting = false;
    // all tryBuild process done => decision
    if (mbTryBuildProcessOngoing) {
      mbTryBuildProcessOngoing = false;
      triggerHwSettingDecision();
    }
    MY_LOGD("tryBuild process & hwSetting decision done, return!");
    mPreviousTryBuildSetting = nullptr;
  }
  return mPreviousTryBuildSetting;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerfEnhanced::appendSetting(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    uint8_t const& raws,
    Bin const& bin,
    HardwareMode const& hwMode,
    uint32_t const& slbSize) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(sensorMode != SCENARIO_NONE,
                  "Append SCENARIO_NONE to sensorId(%u), check!", sensorId);
  // add to queue
  mSlbSizeMap[sensorId][sensorMode] = slbSize;
  auto parsedRaws = (raws <= 0) ? mAppliedRawsMap.at(sensorId) : raws;
  auto parsedBin = parseBinMode(sensorId, sensorMode, bin);
  auto parsedHwModeList = parseHwMode(sensorId, sensorMode, hwMode);
  for (auto const& [parsedHwMode, slb] : parsedHwModeList) {
    // for default: align other sensorMode's hwMode to avoid sw standby mode
    if (hwMode == HARDWARE_MODE_DEFAULT &&
        mAppliedHwModeMap.find(sensorId) != mAppliedHwModeMap.end() &&
        mAppliedHwModeMap.at(sensorId) != parsedHwMode) {
      continue;
    }
    mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
      sensorId, sensorMode, raws, parsedBin, parsedHwMode, slb));
    MY_LOGD("Add: Id(%u), Mode(%d), Raws(%u), Bin(%d), HwMode(%d), slbSize(%u)",
            sensorId, sensorMode, raws, parsedBin, parsedHwMode, slb);
  }
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto TryBuildParamGeneratorPerfEnhanced::updateTryBuildResult(
    int32_t const& status,
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    TryBuildSuggestion const& tryBuildSuggest) -> int32_t {
  // hwMode decision based on isp freq
  auto hwModeDecision = [this](std::vector<TryBuildResult> const& results) {
    if (results.size() == 1) {
      // single result => apply directly
      MY_LOGD_IF(mLogLevel, "Single result: hwMode(%d), freq(%u)",
                 results[0].hwMode, results[0].freq);
      return results[0].hwMode;
    } else if (results.size() == 2) {
      // two hwMode results => compare isp freq
      MY_LOGD_IF(mLogLevel, "hwMode(%d): freq(%u) v.s. hwMode(%d): freq(%u)",
        results[0].hwMode, results[0].freq, results[1].hwMode, results[1].freq);
      if (results[0].freq == results[1].freq) {
        return HARDWARE_MODE_ON_THE_FLY;
      } else if (results[0].freq > results[1].freq) {
        return results[1].hwMode;
      } else {
        return results[0].hwMode;
      }
    } else {
      CAM_ULOGM_ASSERT(false, "Unexpected size(%lu)", results.size());
      return HARDWARE_MODE_DEFAULT;
    }
  };
  // run basic update flow
  auto ret = TryBuildParamGeneratorBasic::updateTryBuildResult(
              status, sensorId, sensorMode, tryBuildSuggest);
  std::unique_lock<std::mutex> _lk(mLock);
  if (mbIsTryingCriticalSetting && mCriticalTryBuildQueue.empty()) {
    for (auto& [sensorId, modeList] : mNeedTryModeMap) {
      // check tryBuild result for each sensor
      if (mResultMap.find(sensorId) == mResultMap.end()) {
        // no SUCCESS result found for sensorId
        // add the upcoming largest throughput sensor mode to critical queue
        auto mode = modeList.front();
        modeList.pop();
        auto raws = mAppliedRawsMap.at(sensorId);
        auto slbSize = mSlbSizeMap.at(sensorId).at(mode);
        mCriticalTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
          sensorId, mode, raws, BIN_OFF, HARDWARE_MODE_ON_THE_FLY, 0));
        mCriticalTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
          sensorId, mode, raws, BIN_OFF, HARDWARE_MODE_DCIF, slbSize));
      } else {
        CAM_ULOGM_ASSERT(mResultMap.at(sensorId).size() == 1,
          "SensorId(%u) with multiple sensor modes results (%u)",
          sensorId, static_cast<uint32_t>(mResultMap.at(sensorId).size()));
        auto resultList = mResultMap.at(sensorId).begin()->second;
        // Decision for hwMode to apply for other sensor modes
        auto appliedHwMode = hwModeDecision(resultList);
        mAppliedHwModeMap[sensorId] = appliedHwMode;
        MY_LOGD("SensorId(%u): applied hwMode(%d)", sensorId, appliedHwMode);
        // add rest sensorModes to tryBuild queue
        auto raws = mAppliedRawsMap.at(sensorId);
        while (!modeList.empty()) {
          auto mode = modeList.front();
          auto slbSize = (appliedHwMode == HARDWARE_MODE_DCIF) ?
                         mSlbSizeMap.at(sensorId).at(mode) : 0;
          mTryBuildQueue.push_back(std::make_shared<TryBuildParam>(
            sensorId, mode, raws, BIN_OFF, appliedHwMode, slbSize));
          modeList.pop();
          // add sensor mode to specified hwMode table
          mSpecifiedHwModeTable[sensorId].insert(mode);
          MY_LOGD_IF(mLogLevel,
            "Id(%u), Mode(%d): try single hwMode(%d) for perf enhancement",
            sensorId, mode, appliedHwMode);
        }
      }
    }
  }
  return ret;
}
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
