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

#define LOG_TAG "MtkCam/ResourceInfoTable"
//
#include "hw/camsys/resource_decision/client/ResourceInfoTable.h"
//
#include <mutex>
#include <string>
//
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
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

#define isLOGDEnable                                                         \
      NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(                   \
      NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID),                 \
      NSCam::Utils::ULog::DETAILS_DEBUG)

namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ResourceInfoTablePool> ResourceInfoTablePool::getInstance() {
  static std::mutex gLock;
  //
  std::lock_guard<std::mutex> _lk(gLock);
  static std::shared_ptr<ResourceInfoTablePool> gpTablePool;
  //
  if (gpTablePool == nullptr) {
    auto p = std::make_shared<ResourceInfoTablePool>();
    gpTablePool = std::dynamic_pointer_cast<ResourceInfoTablePool>(p);
    CAM_ULOGM_ASSERT(!(gpTablePool == nullptr),
                     "create resource info table pool fail");
  }
  return gpTablePool;
}
/******************************************************************************
 *
 ******************************************************************************/
ResourceInfoTablePool::~ResourceInfoTablePool() {
  std::lock_guard<std::mutex> _lk(mLock);
  clearCachedRecord();
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTablePool::getCachedResourceInfoTable(
    SensorMap<SensorData> const& dataMap,
    UserSpecifiedSetting const& specSetting,
    std::shared_ptr<ResourceInfoTable>& pResourceInfoTable) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  auto isModeDataMatched = [this](SensorId_T const& sensorId,
                                  auto const& iModeMap, auto const& cModeMap) {
    // sensor mode num mismatch
    if (iModeMap.size() != cModeMap.size()) return false;
    // check each sensor mode
    for (auto const& [iMode, iModeData] : iModeMap) {
      if (cModeMap.find(iMode) != cModeMap.end() &&
          iModeData.bin == cModeMap.at(iMode).bin &&
          iModeData.featureHint == cModeMap.at(iMode).featureHint) {
        MY_LOGD_IF(mLogLevel, "Id(%u), Mode(%d) matched!", sensorId, iMode);
      } else {
        // mode not found or modeData mismatch
        return false;
      }
    }
    return true;
  };
  // search if input dataMap is in mCachedDataMapQueue (from latest input)
  for (uint32_t key=0; key < mCachedDataMapQueue.size(); key++) {
    auto const& cachedDataMap = mCachedDataMapQueue[key];
    auto const& cachedSpecSetting = mCachedSpecifiedSettingQueue[key];
    // input raws does NOT contain all raws recorded in cached setting
    if ((cachedSpecSetting.totalRaws & specSetting.totalRaws) !=
         cachedSpecSetting.totalRaws ||
         cachedSpecSetting.rawsBudget != specSetting.rawsBudget) {
      continue;
    }
    // adb cmd specified setting mismatch
    if (cachedSpecSetting.specRawNum != specSetting.specRawNum ||
        cachedSpecSetting.specHwMode != specSetting.specHwMode ||
        cachedSpecSetting.rawAssignment != specSetting.rawAssignment) {
      continue;
    }
    // sensor num mismatch
    if (cachedDataMap.size() != dataMap.size()) continue;
    // check if each sensor's feature hint matches
    bool isMatched = true;
    for (auto const& [cSensorId, cSensorData] : cachedDataMap) {
      if (dataMap.find(cSensorId) == dataMap.end()) {
        isMatched = false;
        break;
      } else {
        auto const& iModeDataMap = dataMap.at(cSensorId).modeDataMap;
        auto const& cModeDataMap = cSensorData.modeDataMap;
        if (!isModeDataMatched(cSensorId, iModeDataMap, cModeDataMap)) {
          isMatched = false;
          break;
        }
      }
    }
    // return the matched resourceInfoTable from pool
    if (isMatched) {
      MY_LOGD("Matches cached dataMap, return ResourceInfoTable from pool!");
      pResourceInfoTable = mTablePool.at(key);
      return true;
    }
  }
  pResourceInfoTable = nullptr;
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTablePool::cacheResourceInfoTable(
    SensorMap<SensorData> const& dataMap,
    UserSpecifiedSetting const& specSetting,
    std::shared_ptr<ResourceInfoTable> const& pResourceInfoTable) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  // size exceeds upperBound -> remove earliest arrived dataMap
  if (mCachedDataMapQueue.size() >= mCachedMaxCount) {
    mCachedDataMapQueue.pop_back();
    mCachedSpecifiedSettingQueue.pop_back();
    mTablePool.pop_back();
  }
  mCachedDataMapQueue.push_front(dataMap);
  mCachedSpecifiedSettingQueue.push_front(specSetting);
  mTablePool.push_front(pResourceInfoTable);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
ResourceInfoTable::ResourceInfoTable(CreationInfo const& creationInfo) {
  std::lock_guard<std::mutex> _lk(mLock);
  mLogLevel = creationInfo.logLevel;
  mTotalRaws = creationInfo.totalRaws;
  // init resource table
  CAM_ULOGM_ASSERT(init(creationInfo), "Failed to init ResourceInfoTable!");
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::init(CreationInfo const& creationInfo) -> bool {
  auto const& dataMap  = *(creationInfo.pDataMap);
  auto const& rawTable = *(creationInfo.pRawTable);
  auto const& hwModeTable = *(creationInfo.pHwModeTable);
  auto const& slbTable = *(creationInfo.pSlbSizeTable);
  auto const& specifiedTable = *(creationInfo.pSpecifiedTable);
  // init resource table
  for (auto const& [sensorId, sensorData] : dataMap) {
    CAM_ULOGM_ASSERT(rawTable.find(sensorId) != rawTable.end(),
                     "SensorId(%u) not found in rawTable, check!", sensorId);
    CAM_ULOGM_ASSERT(hwModeTable.find(sensorId) != hwModeTable.end(),
                    "SensorId(%u) not found in hwModeTable, check!", sensorId);
    // for raw switch case, init raws as 0 until stream on
    uint8_t const raws = !creationInfo.bIsRawSwitch ? rawTable.at(sensorId) : 0;
    // resource table: sensorId -> sensorMode -> resource
    for (auto const& [sensorMode, modeData] : sensorData.modeDataMap) {
      CAM_ULOGM_ASSERT(hwModeTable.at(sensorId).find(sensorMode) !=
                       hwModeTable.at(sensorId).end(),
                       "Id(%u) Mode(%d) not found in hwModeTable!",
                       sensorId, sensorMode);
      auto const& hwMode = hwModeTable.at(sensorId).at(sensorMode);
      // if bin unspecified (BIN_AUTO), apply BIN_OFF as initial state
      auto parsedBin = (modeData.bin == BIN_AUTO) ? BIN_OFF : modeData.bin;
      auto slbSize = (hwMode == HARDWARE_MODE_DCIF) ?
                     slbTable.at(sensorId).at(sensorMode) : 0;
      addResourceInfo(sensorId, sensorMode, raws, parsedBin, hwMode, slbSize);
    }
    // init current raws distribution table
    mCurrentRawDistribution[sensorId] = 0;
    mAssignedRawMap[sensorId] = raws;
  }
  mbIsRawSwitch = creationInfo.bIsRawSwitch;
  // record special scenario table
  if (!specifiedTable.empty()) {
    mSpecifiedResourceTable = specifiedTable;
  }
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::addResourceInfo(
    SensorId_T const& sensorId, Mode_T const& sensorMode,
    uint8_t const& raws, Bin const& bin,
    HardwareMode const& hwMode, uint32_t const& slbSize) -> void {
  CAM_ULOGM_ASSERT(!isSensorModeExist(sensorId, sensorMode),
    "id(%u), mode(%d) already exist, unexpected call!", sensorId, sensorMode);
  mResourceTable[sensorId].insert(
    {sensorMode, {raws, bin, hwMode, slbSize, 0}});
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::updateResourceInfo(
    SensorId_T const& sensorId, Mode_T const& sensorMode,
    ResourceInfoParam const& infoParam) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(isSensorModeExist(sensorId, sensorMode),
                   "id(%u), mode(%d) not found, check!", sensorId, sensorMode);
  mResourceTable[sensorId].at(sensorMode) = infoParam;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::updateRaws(
    SensorId_T const& sensorId,
    uint8_t const& raws) -> void {
  CAM_ULOGM_ASSERT(mResourceTable.find(sensorId) != mResourceTable.end(),
                   "sensorId(%u) not found, check!", sensorId);
  for (auto& [mode, resourceInfo] : mResourceTable.at(sensorId)) {
    resourceInfo.raws = raws;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::getAssignedRaws(SensorId_T const& sensorId) -> uint8_t {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(
    mAssignedRawMap.find(sensorId) != mAssignedRawMap.end(),
    "sensorId(%u) not found, check!", sensorId);
  return mAssignedRawMap.at(sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::getCurrentRaws(SensorId_T const& sensorId) -> uint8_t {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(
    mCurrentRawDistribution.find(sensorId) != mCurrentRawDistribution.end(),
    "sensorId(%u) not found, check!", sensorId);
  return mCurrentRawDistribution.at(sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::assignCurrentRaws(
    SensorId_T const& sensorId,
    uint8_t const& raws) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(
    mCurrentRawDistribution.find(sensorId) != mCurrentRawDistribution.end(),
    "sensorId(%u) not found, check!", sensorId);
  CAM_ULOGM_ASSERT(raws > 0, "Invalid raw 0 for Id(%u), check!", sensorId);
  mCurrentRawDistribution[sensorId] = raws;
  updateRaws(sensorId, raws);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::freeCurrentRaws(SensorId_T const& sensorId) -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(
    mCurrentRawDistribution.find(sensorId) != mCurrentRawDistribution.end(),
    "sensorId(%u) not found, check!", sensorId);
  mCurrentRawDistribution[sensorId] = 0;
  updateRaws(sensorId, 0);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::getResourceInfo(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode) -> ResourceInfoParam {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(isSensorModeExist(sensorId, sensorMode),
    "Setting for Id(%u), Mode(%d) is not found, check!", sensorId, sensorMode);
  return mResourceTable.at(sensorId).at(sensorMode);
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::getSpecialScenarioRaws(
    SensorId_T const& sensorId) -> uint8_t {
  std::lock_guard<std::mutex> _lk(mLock);
  CAM_ULOGM_ASSERT(
    mSpecifiedResourceTable.find(sensorId) != mSpecifiedResourceTable.end(),
    "SensorId(%u) NOT found on mSpecifiedResourceTable, check!", sensorId);
  // sensorId -> <mode, resourceInfo>: {raws, bin, hwMode}
  return mSpecifiedResourceTable.at(sensorId).begin()->second.raws;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceInfoTable::dumpResourceInfo() -> void {
  std::lock_guard<std::mutex> _lk(mLock);
  auto bin2Str = [](Bin const& bin) {
    std::string binMsg;
    switch (bin) {
      case BIN_AUTO:
        binMsg = "Bin_AUTO";
        break;
      case BIN_OFF:
        binMsg = "Bin_OFF";
        break;
      case BIN_ON:
        binMsg = "Bin_ON";
        break;
      default:
        binMsg = "Unknown Bin Value(" + std::to_string(bin) + ")";
    }
    return binMsg;
  };
  auto raw2Str = [](RAW const& raws) {
    std::string rawMsg = "Raw_";
    if ((raws & RAW_A))
      rawMsg += "A";
    if ((raws & RAW_B))
      rawMsg += "B";
    if ((raws & RAW_C))
      rawMsg += "C";
    return rawMsg;
  };
  auto hwMode2Str = [](HardwareMode const& hwMode) {
    std::string hwModeMsg;
    switch (hwMode) {
      case (HARDWARE_MODE_DEFAULT):
        hwModeMsg = "HwMode_DEFAULT";
        break;
      case (HARDWARE_MODE_ON_THE_FLY):
        hwModeMsg = "HwMode_OTF";
        break;
      case (HARDWARE_MODE_DCIF):
        hwModeMsg = "HwMode_DC";
        break;
      default:
        hwModeMsg = "Unknown HwMode Value(" + std::to_string(hwMode) + ")";
    }
    return hwModeMsg;
  };
  if (isLOGDEnable) {
    std::string scenarioName = mSpecifiedResourceTable.empty() ?
                               "General_Scenario" : "Special_Scenario";
    std::string msg;
    for (auto const& [sensorId, modeMap] : mResourceTable) {
      msg = "SensorId(" + std::to_string(sensorId) + "): ";
      // resource table: sensorId -> sensorMode -> resource
      for (auto const& [sensorMode, setting] : modeMap) {
        auto const& [raw, bin, hwMode, slbSize, camsvPixelMode] = setting;
        msg += "(MODE_" + std::to_string(sensorMode) + ", " + raw2Str(raw) +
               ", " + bin2Str(bin) + ", " + hwMode2Str(hwMode) +
               ", slbSize(" + std::to_string(slbSize) +
               "), camsvPixelMode(" + std::to_string(camsvPixelMode) + ")";
      }
      MY_LOGD("mResourceTable(%s): %s", scenarioName.c_str(), msg.c_str());
    }
  }
}
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
