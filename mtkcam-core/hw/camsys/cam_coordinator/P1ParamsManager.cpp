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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "MtkCam/P1ParamsManager"
//
#include "hw/camsys/cam_coordinator/P1ParamsManager.h"
//
#include <algorithm>
#include <cmath>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
//
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/SensorInfoHelper.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecision.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"
// TODO(MTK): remove it after checked mechanism is moved to Agent
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "CamsysManager.h"
#include "P1DrvInfoHelper.h"

#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...)  \
      CAM_ULOGMV("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...)  \
      CAM_ULOGMD("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...)  \
      CAM_ULOGMI("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...)  \
      CAM_ULOGMW("(%4d) [%s] " fmt, __LINE__, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...)  \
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

using NSCam::camsys::camcoordinator::DynamicMetaInfo;
using NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0;
using NSCam::camsys::pipemgr::isp7::NO_SENSOR;
using NSCam::camsys::pipemgr::isp7::PixelMode;

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
P1ParamsManager::
P1ParamsManager(const int32_t logLevel
) : mPrivateNodeHelper(logLevel) {
  mLogLevel = logLevel;
  mpCamsysMgr = CamsysManager::getInstance();
  if (!mpCamsysMgr.get()) {
    CAM_ULOGM_ASSERT(false, "get pCamsysMgr fail");
  }
}
/******************************************************************************
 *
 ******************************************************************************/
P1ParamsManager::
~P1ParamsManager(
) {
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getDefaultMode(
    SensorId_T const sensorId)
-> uint32_t {
  if (mDefaultModeMap.count(sensorId) == 0) {
    MY_LOGE("sensorId(%d) not found !!", sensorId);
    return SCENARIO_NONE;
  }

  return mDefaultModeMap.at(sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getP1Params(
    SensorId_T const sensorId,
    Mode_T const& mode)
-> std::shared_ptr<const P1ConfigureParams> {
  if (mP1ParamsContainer.count(sensorId) == 0 ||
      mP1ParamsContainer.at(sensorId).count(mode) == 0) {
    MY_LOGE("sensorId(%d) mode(%d) not exist !!", sensorId, mode);
    return nullptr;
  }

  return mP1ParamsContainer[sensorId][mode];
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getDefaultV2Wrap(
  SensorId_T const sensorId
) -> std::shared_ptr<V2Wrap> {
  if (mV2wMap.count(sensorId))
    return mV2wMap.at(sensorId);
  return nullptr;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getP1Params_Default(
    SensorId_T const sensorId)
-> std::shared_ptr<const P1ConfigureParams> {
  uint32_t mode = 1;
  if (mDefaultModeMap.count(sensorId) == 0) {
    MY_LOGE("sensorId(%d) not found, use mode : %d "
            "Please check flow !!!!!!!!!!!", sensorId, mode);
  } else {
    mode = mDefaultModeMap[sensorId];
  }

  if (mP1ParamsContainer[sensorId].count(mode) == 0) {
    MY_LOGE("sensorId(%d) mode(%d) not found, return null "
            "Please check flow !!!!!!!!!!!", sensorId, mode);
    return nullptr;
  } else {
    return mP1ParamsContainer[sensorId][mode];
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getAllDefaultP1Params()
-> SensorMap<std::shared_ptr<const P1ConfigureParams>> {
  SensorMap<std::shared_ptr<const P1ConfigureParams>> res;
  for (const auto& [sensorId, defaultMode] : mDefaultModeMap) {
    res.emplace(sensorId, mP1ParamsContainer.at(sensorId).at(defaultMode));
  }
  return res;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
setupConfigSetting(
    SensorMap<ModeMap<
        std::shared_ptr<const P1ConfigureParams>>> const& container,
    const SensorMap<uint32_t> &defaultModeMap,
    const SensorMap<std::shared_ptr<CamsysConfigParams>> &featureParamMap,
    const SensorMap<SensorData> &sensorDataMap,
    const bool bNeedReserveRaw,
    const int32_t pipId,
    const bool bIsNeedSetWorkingBuffer,
    const int32_t masterId,
    const std::set<uint32_t>& laggingSensorIds,
    const bool bNeedSuperSet,
    const uint32_t rawNum,
    const DynamicMetaInfo &dynamicMetaInfo,
    const std::pair<ExposureBufferType, uint32_t>&
        exposureBufferNumPair,
    const std::shared_ptr<IResourceDecisionClient> pRdClient)
-> void {
  auto genDataMap = [&]() {
    auto dataMap = sensorDataMap;
    if (bNeedReserveRaw) {
      SensorData sd;
      ModeMap<ModeData> &modeMap = sd.modeDataMap;
      ModeData md;
      md.featureHint = FeatureHint{
          SensorFeature::NORMAL, 0 /*fps*/, MSize(0, 0) /*sensor size*/};
      md.bin = BIN_AUTO;
      modeMap.emplace(SCENARIO_NONE, md);
      dataMap.emplace(NO_SENSOR, sd);
    }

    return dataMap;
  };

  mDefaultModeMap = defaultModeMap;

  for (const auto& [sensorId, modeMap] : container) {
    CAM_ULOGM_ASSERT(modeMap.size() != 0,
                     "modes size 0, please check MW flow !");

    if (laggingSensorIds.count(sensorId)) {
      // it's lagging
      std::lock_guard<std::mutex> _lk(mLaggingSensorLock);
      mLaggingSensorIds.insert(sensorId);
    } else {
      // it's non-lagging
      std::lock_guard<std::mutex> _lk(mNonLaggingSensorLock);
      MY_LOGD("nonLagging sensorId: %d", sensorId);
      mNonLaggingSensorIds.insert(sensorId);
    }

    for (const auto& [mode, pP1ConfigParams] : modeMap) {
      mP1ParamsContainer[sensorId][mode] = pP1ConfigParams;
    }

    std::shared_ptr<CamsysConfigParams> pFeature;
    if (featureParamMap.count(sensorId) &&
        featureParamMap.at(sensorId) != nullptr) {
      pFeature = featureParamMap.at(sensorId);
      MY_LOGD_IF(sensorId == NO_SENSOR, "M2M_NORMAL feature param");
    }

    if (pFeature) {
      mFeatureParamMap.emplace(sensorId, pFeature);
      mV2wMap.emplace(sensorId,
                      std::make_shared<V2Wrap>(
                          V2Wrap { .pFeatureParams = pFeature }));
    }
  }

  if (!pRdClient) {
    return;
  }

  {
    if (!pRdClient->alreadyConfigured()) {
      auto dataMap = genDataMap();
      if (isLOGDEnable) {
        std::ostringstream oss;
        for (const auto& [sensorId, sensorData] : dataMap) {
          oss << "{S:" << sensorId << " " << sensorData.toStr() << "} ";
        }
        MY_LOGD("CamsysCapabilityInputParams: %s", oss.str().c_str());
      }
      pRdClient->startConfiguration(dataMap, pipId);
    } else {
      pRdClient->appendSetting(sensorDataMap);
    }

    while (auto pTryBuildParam = pRdClient->getTryBuildResource()) {
      auto _sensorId = pTryBuildParam->sensorId;
      auto _mode = pTryBuildParam->sensorMode;
      TryBuildSuggestion tryBuildSuggest;
      auto tbState = tryRawsSuggestion(_sensorId,
          container.at(_sensorId).at(_mode), mFeatureParamMap[_sensorId],
          pTryBuildParam->raws, pTryBuildParam->bin, pTryBuildParam->hwMode,
          pTryBuildParam->slbSize, tryBuildSuggest);

      pRdClient->updateResource(
          (tbState == TRYBUILD_SUGGESTION_RESOURCE) ?
              IResourceDecisionClient::TryBuildStatus::FAILED :
              IResourceDecisionClient::TryBuildStatus::OK,
          _sensorId, _mode, tryBuildSuggest);

      MY_LOGD("[S:%d M:%d] updateResource state(%d) raw_suggest(%d)",
              _sensorId, _mode, tbState, tryBuildSuggest.raws_suggest);
    }

    if (!pRdClient->alreadyConfigured()) {
      pRdClient->endConfiguration();
    }
  }


  mPrivateNodeHelper.preSetup(container, bNeedSuperSet, rawNum);

  mComputeThreads.push_back(std::async(std::launch::async, [this](
      const SensorMap<ModeMap<
          std::shared_ptr<const P1ConfigureParams>>>& container,
      const DynamicMetaInfo& dynamicMetaInfo,
      const std::shared_ptr<IResourceDecisionClient> pRdClient,
      const bool bIsNeedSetWorkingBuffer,
      const bool bNeedSuperSet,
      const uint32_t rawNum,
      const SensorMap<std::shared_ptr<CamsysConfigParams>>& featureParamMap,
      const std::pair<ExposureBufferType, uint32_t>& exposureBufferNumPair) {
        // tryBuild
        const auto&& tryBuildResult = setupTryBuildCollection(container,
            dynamicMetaInfo, pRdClient);
        // update kernel working buffer
        if (bIsNeedSetWorkingBuffer) {
          setupMaxWorkingBuffer(container, pRdClient, tryBuildResult);
        }
        mPrivateNodeHelper.setup(container, featureParamMap,
            exposureBufferNumPair, tryBuildResult);
      }, container, dynamicMetaInfo, pRdClient, bIsNeedSetWorkingBuffer,
        bNeedSuperSet, rawNum, featureParamMap, exposureBufferNumPair));

  // dump
  for (const auto& [sensorId, pV2w] : mV2wMap) {
    MY_LOGD("[S:%d] v2w : %s", sensorId, pV2w->toStr().c_str());
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
setupMaxWorkingBuffer(
    SensorMap<ModeMap<
      std::shared_ptr<const P1ConfigureParams>>> const& container,
    const std::shared_ptr<IResourceDecisionClient> pRdClient,
    const SensorMap<ModeMap<ChannelMap<
        std::shared_ptr<OutResult_P1Configure>>>>& tryBuildResultMap)
-> void {
  auto rawDrvNodeId = mapStreamPort(camsys::p1dma::FULL_RAW);
  CAM_ULOGM_ASSERT(rawDrvNodeId != pipemgr::isp7::NODE_ID_UNKNOWN,
      "Unknown drvID for FULL_RAW !!!");

  for (const auto& [sensorId, modeMap] : tryBuildResultMap) {
    uint32_t maxWorkingBufferOfSensor = 0;
    if (sensorId != NO_SENSOR) {  // NO_SENSOR no need kernel working buffer
      for (const auto& [mode, channelMap] : modeMap) {
        CAM_ULOGM_ASSERT(channelMap.count(CHANNEL_ID_IMG0),
            "[S:%d M:%d]no CHANNEL_ID_IMG0 in channelMap", sensorId, mode);

        uint32_t sizeImage = 0;
        auto &&streamInfos =
            channelMap.at(CHANNEL_ID_IMG0)->vStreamInfoList;
        if (streamInfos.count(rawDrvNodeId)) {
          auto&& info = streamInfos[rawDrvNodeId];
          sizeImage = info->sizeImage;
          MY_LOGD_IF(mLogLevel >= 1,
                      "[S:%d M:%d] get sizeImage(%d) for FULL_RAW",
                      sensorId, mode, info->sizeImage);
        }

        auto img_wbuf_size =
            channelMap.at(CHANNEL_ID_IMG0)->img_wbuf_size;
        auto poolSize =
            channelMap.at(CHANNEL_ID_IMG0)->poolSize;

        auto wb = std::max(sizeImage, img_wbuf_size) * poolSize;

        MY_LOGD("[S:%d M:%d]"
            "sizeImage(%d) img_wbuf_size(%d) poolSize(%d) wb(%d)",
            sensorId, mode, sizeImage, img_wbuf_size, poolSize, wb);
        maxWorkingBufferOfSensor = std::max(wb, maxWorkingBufferOfSensor);
      }
    }
    setKernelWorkingBuffer(sensorId, maxWorkingBufferOfSensor);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
tryRawsSuggestion(
    const SensorId_T sensorId,
    const std::shared_ptr<const P1ConfigureParams> pP1Param,
    const std::shared_ptr<const CamsysConfigParams> pFeatureParam,
    const uint8_t raws_try,
    const Bin bin_try,
    const HardwareMode hwMode_try,
    const uint32_t slbSize,
    TryBuildSuggestion& tryBuildSuggest)
-> TryBuildState {
  auto mode = pP1Param->sensorSetting->scenario;

  CAM_ULOGM_ASSERT((raws_try != (RAW_A|RAW_C)) && (raws_try != 0),
      "[S:%d C:%d M:%d] raws_try is %d, should not happen",
      sensorId, CHANNEL_ID_IMG0, mode, raws_try);
  MY_LOGD("[S:%d C:%d M:%d] raws_try(%d) before try",
          sensorId, CHANNEL_ID_IMG0, mode, raws_try);

  SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
  p1ConfigParamsMap.emplace(sensorId, pP1Param);

  auto pCopyFeatureParam = std::make_shared<CamsysConfigParams>(*pFeatureParam);
  auto pInternalCamsysConfigParams =
      std::make_shared<InternalCamsysConfigParams>(
          InternalCamsysConfigParams {
              .raws = raws_try,
              .bin = bin_try,
              .hw_mode = hwMode_try,
              .slb_size = slbSize});

  SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
  v2wMap.emplace(sensorId,
                 std::make_shared<V2Wrap>(V2Wrap {
                     .pInternalParams = pInternalCamsysConfigParams,
                     .pFeatureParams = pCopyFeatureParam }));

  TryBuildResult out;
  auto camsysState = mpCamsysMgr->tryBuild(p1ConfigParamsMap, v2wMap, out);
  auto tbState = camsysState[sensorId][CHANNEL_ID_IMG0];

  if (tbState == TRYBUILD_OK) {
    // parse tryBuild success result
    auto& [raws_suggest, freq, slb_suggest, camsv_pm] = tryBuildSuggest;
    raws_suggest = out.resultMap[sensorId][CHANNEL_ID_IMG0]->suggest_raws;
    freq = out.resultMap[sensorId][CHANNEL_ID_IMG0]->freq;
    slb_suggest = out.resultMap[sensorId][CHANNEL_ID_IMG0]->slb_size;
    camsv_pm = out.resultMap[sensorId][CHANNEL_ID_IMG0]->camsv_pixel_mode;
    MY_LOGD("[S:%d C:%d M:%d] raws_try(%d) raws_suggest(%d)",
            sensorId, CHANNEL_ID_IMG0, mode, raws_try, raws_suggest);
  } else if (tbState == TRYBUILD_SUGGESTION_RESOURCE) {
    MY_LOGW("[S:%d C:%d M:%d] try resource calculation fail",
            sensorId, CHANNEL_ID_IMG0, mode);
  } else {
    const auto &errMsg = out.resultMap[sensorId][CHANNEL_ID_IMG0]->errMsg;

    CAM_ULOGM_ASSERT(false,
        "[S:%d C:%d M:%d] try raw suggest state:(%s), should not happen !"
        " PLEASE check error msg: %s",
        sensorId, CHANNEL_ID_IMG0, mode,
        StringProvider::toString(tbState).c_str(), errMsg.str().c_str());
  }
  return tbState;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
waitComputeThreadDone()
-> bool {
  MY_LOGD("waitComputeThreadDone +");
  for (auto& item : mComputeThreads) {
    item.get();
  }
  mComputeThreads.clear();
  MY_LOGD("waitComputeThreadDone -");
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getModeByFrameAndSensorId(
    uint32_t const inputFrameNo,
    SensorId_T const sensorId)
-> uint32_t {
  std::lock_guard<std::mutex> _lk(mBundleListLock);
  auto frameNo = inputFrameNo;
  if (frameNo == -1) {
    // dummy frame
    if (mLastFrameForDummy.count(sensorId) == 0) {
      MY_LOGD("frameNo(dummy) sensorId(%d) last mode not found", sensorId);
      return MODE_ERROR;
    } else {
      frameNo = mLastFrameForDummy[sensorId];
    }
  }

  auto lastCheckFrameNo = frameNo - CACHED_FRAME_COUNT;
  for (int i = frameNo; i > lastCheckFrameNo; i--) {
    if (mFrameBinMap.count(i) != 0 && mFrameBinMap[i].count(sensorId) != 0) {
      uint32_t mode = mFrameBinMap[i][sensorId];
      mLastFrameForDummy[sensorId] = frameNo;
      MY_LOGD("inputFrameNo(%d) sensorId(%d) use frameNo(%d)'s mode:%d",
              inputFrameNo, sensorId, i, mode);
      return mode;
    }
  }

  return MODE_ERROR;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
setKernelWorkingBuffer(
    const uint32_t sensorId,
    const uint32_t bufferSize)
-> void {
  std::lock_guard<std::mutex> _lk(mBufferLock);
  if (mWorkingBufferMap.count(sensorId) == 0) {
    mWorkingBufferMap.emplace(sensorId, bufferSize);
  } else {
    mWorkingBufferMap.at(sensorId) = bufferSize;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getKernelWorkingBufferMap()
-> SensorMap<uint32_t> {
  waitComputeThreadDone();
  std::lock_guard<std::mutex> _lk(mBufferLock);

  std::ostringstream oss;
  for (const auto& [sensorId, bufferSize] : mWorkingBufferMap) {
    APPEND_LOGD(oss, " [S:", sensorId, ", workingBufferSize:", bufferSize, "]");
  }
  MY_LOGD("%s", oss.str().c_str());

  return mWorkingBufferMap;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
setLaggingSensorIds(
    const std::set<uint32_t>& laggingSensorIds)
-> void {
  std::lock_guard<std::mutex> _lk(mLaggingSensorLock);
  mLaggingSensorIds = laggingSensorIds;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getLaggingSensorIds()
-> std::set<uint32_t> {
  std::lock_guard<std::mutex> _lk(mLaggingSensorLock);
  return mLaggingSensorIds;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
getNonLaggingSensorIds()
-> std::set<uint32_t> {
  std::lock_guard<std::mutex> _lk(mNonLaggingSensorLock);
  return mNonLaggingSensorIds;
}
/******************************************************************************
 * for apply
 ******************************************************************************/
auto
P1ParamsManager::
getAllChannelIdNodeInfoMap(
    const uint32_t caller,
    const uint32_t frameNo,
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap)
-> SensorMap<ChannelNodeInfosMap_T> {
  waitComputeThreadDone();
  return mPrivateNodeHelper.getAllChannelIdNodeInfoMap(caller, frameNo,
      p1ConfigParamsMap);
}
/******************************************************************************
 * for CamCtrl
 ******************************************************************************/
auto
P1ParamsManager::
getAllPrivateNodeInfo(
    const uint32_t sensorId,
    const PrivateDma mwNodeId)
-> ModeMap<ChannelMap<std::shared_ptr<NodeInfo>>> {
  waitComputeThreadDone();
  return mPrivateNodeHelper.getAllPrivateNodeInfo(sensorId, mwNodeId);
}
/******************************************************************************
 * for configuration after flushing
 ******************************************************************************/
auto
P1ParamsManager::
reconfigureAfAsst(
    const uint32_t rawNum)
-> bool {
  return mPrivateNodeHelper.reconfigureAfAsst(rawNum);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
P1ParamsManager::
setupTryBuildCollection(
    SensorMap<ModeMap<
      std::shared_ptr<const P1ConfigureParams>>> const& container,
    const DynamicMetaInfo& dynamicMetaInfo,
    const std::shared_ptr<IResourceDecisionClient> pRdClient)
-> SensorMap<ModeMap<ChannelMap<std::shared_ptr<OutResult_P1Configure>>>> {
  bool bOverrideMaxExpNum = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camcoordinator.override_maxexpnum", 1);

  CAM_ULOGM_ASSERT(pRdClient != nullptr, "pRdClient is null !");

  auto pCamsysMgr = CamsysManager::getInstance();
  CAM_ULOGM_ASSERT(pCamsysMgr.get() != nullptr, "pCamsysManager nullptr !");

  SensorMap<ModeMap<std::shared_ptr<
      const P1ConfigureParams>>::const_iterator> sensorModeIterMap;
  // The number of tryBuild is the most mode of sensors
  // maxNumOfMode is total times of tryBuild
  uint32_t maxNumOfMode = 0;
  for (const auto& [sensorId, modeMap] : container) {
    sensorModeIterMap.emplace(sensorId, modeMap.begin());
    if (modeMap.size() > maxNumOfMode) {
      maxNumOfMode = modeMap.size();
    }
  }

  std::ostringstream oss;
  SensorInfoHelper sensorInfoHelper;
  SensorMap<ModeMap<ChannelMap<
    std::shared_ptr<OutResult_P1Configure>>>> tryBuildResultMap;
  // each tryBuild one mode per sensor
  for (uint32_t run = 0; run < maxNumOfMode; run++) {
    // input of tryBuild
    SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
    SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
    SensorMap<ChannelNodeInfosMap_T> privateNodeInfosMap;
    SensorMap<DynamicMetaWrap> dynamicMetaWrapMap;

    APPEND_LOGD(oss, "[tryBuildRun ", (run + 1), ":");
    for (auto& [sensorId, iter] : sensorModeIterMap) {
      if (iter == container.at(sensorId).end() /*the end of mode*/) {
        continue;
      }
      const auto& mode = iter->first;
      //
      iter++;
      APPEND_LOGD(oss, "(S:", sensorId, ", ", "M:", mode, ")");
      const auto pP1Param = container.at(sensorId).at(mode);
      // setup p1ConfigParamsMap
      p1ConfigParamsMap.emplace(sensorId, pP1Param);
      // V2
      auto pV2w = std::make_shared<V2Wrap>();
      const auto pCopyFeatureParam =
          std::make_shared<CamsysConfigParams>(*mFeatureParamMap.at(sensorId));
      // There is no mode in seamlessGroups if just 1 sensor mode.
      // In this case, sensorId is not in expNumMap,
      // TODO(MTK): remove hack
      if (bOverrideMaxExpNum) {
        if (pCopyFeatureParam->featureId == CamsysConfigParams::NORMAL ||
            pCopyFeatureParam->featureId == CamsysConfigParams::NORMAL_ODT) {
          SensorStaticInfo sensorStaticInfo = {};
          sensorInfoHelper.querySensorStaticInfo(sensorId, sensorStaticInfo);
          auto expNum = sensorStaticInfo.mode_stats[mode].raw_cnt;
          auto &normal = std::get<CamsysConfigParams::Normal>(
              pCopyFeatureParam->feature);
          CAM_ULOGM_ASSERT(expNum != 0, "S:%d M:%d get max_exp_num 0 !",
                           sensorId, mode);
          MY_LOGD("[S:%d M:%d] override max_exp_num (%d) -> (%d)",
                  sensorId, mode, normal.max_exp_num, expNum);
          normal.max_exp_num = expNum;
        }
      }
      pV2w->pFeatureParams = pCopyFeatureParam;

      const auto bin = pRdClient->getResourceBin(sensorId, mode);
      if (sensorId != NO_SENSOR) {
        pV2w->pInternalParams = std::make_shared<InternalCamsysConfigParams>(
            InternalCamsysConfigParams {
                .bin = bin,
                .hw_mode = pRdClient->getResourceHwMode(sensorId, mode),
                .slb_size = pRdClient->getResourceSlbSize(sensorId, mode)});
      } else {  // NO_SENSOR just need bin
        pV2w->pInternalParams = std::make_shared<InternalCamsysConfigParams>(
            InternalCamsysConfigParams {
                .bin = bin});
      }
      v2wMap.emplace(sensorId, pV2w);
      // privateNode
      const auto&& pPrivateNodeTBIn =
          mPrivateNodeHelper.getPrivateNodeHelperTryBuildInput(sensorId, mode,
          CHANNEL_ID_IMG0, pP1Param, pCopyFeatureParam, bin, dynamicMetaInfo);

      privateNodeInfosMap.emplace(sensorId, pPrivateNodeTBIn->privateNodeInfos);
      dynamicMetaWrapMap.emplace(sensorId, pPrivateNodeTBIn->dynamicMetaWrap);
    }
    TryBuildResult tryBuildResult;
    auto camsysState = pCamsysMgr->tryBuild(p1ConfigParamsMap,
        privateNodeInfosMap, v2wMap, dynamicMetaWrapMap, tryBuildResult);

    for (const auto& [sensorId, pP1Param] : p1ConfigParamsMap) {
      // check tryBuild state
      for (const auto& [channelId, pVec] : privateNodeInfosMap.at(sensorId)) {
        const auto& tbState = camsysState[sensorId][channelId];
        CAM_ULOGM_ASSERT(tbState == TRYBUILD_OK ||
                        tbState == TRYBUILD_SUGGESTION_STREAM,
                        "[S:%d C:%d] trybuild fail !", sensorId, channelId);
      }
      // To empalce mode to result map, sensor mode is gotten form pP1Param
      // if the sensorId is NO_SENSOR, the sensor mode is SCENARIO_NONE
      const auto mode = (sensorId != NO_SENSOR) ?
          pP1Param->sensorSetting->scenario : SCENARIO_NONE;
      tryBuildResultMap[sensorId][mode] = tryBuildResult.resultMap[sensorId];
    }
    APPEND_LOGD(oss, "]");
  }
  MY_LOGD("tryBuild collection: %s", oss.str().c_str());

  for (auto& [sensorId, iter] : sensorModeIterMap) {
    CAM_ULOGM_ASSERT(iter == container.at(sensorId).end(),
        "S:%d didn't tryBuild all mode, check it", sensorId);
  }

  return tryBuildResultMap;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
