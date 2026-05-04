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

#define LOG_TAG "MtkCam/CamCoordinatorImp"
//
#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"
//
#include <memory>
#include <utility>
#include <vector>

#include "CamCoordinatorAgent.h"
#include "CamCoordinatorAgent_NoCamsys.h"
#include "P1DrvInfoHelper.h"
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecision.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"
#include "mtkcam-interfaces/utils/ndd/INdd.h"
#include "mtkcam-interfaces/utils/ndd/ndd_def.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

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
//
#define MY_LONGSTR_LOGD(str)                                                   \
  do {                                                                         \
    if (isLOGDEnable) {                                                        \
      uint32_t start = 0;                                                      \
      uint32_t len = str.length();                                             \
      uint32_t maxCharNum = 1023;                                              \
                                                                               \
      while (start < len) {                                                    \
        MY_LOGD("%s", str.substr(start, maxCharNum).c_str());                  \
        start += maxCharNum;                                                   \
      }                                                                        \
    }                                                                          \
  } while (0)

using NSCam::camsys::p1dma::mapStreamPort;
using NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0;
using NSCam::camsys::pipemgr::isp7::NO_SENSOR;

namespace NSCam {
namespace camsys {
namespace camcoordinator {
static AgentKey_T gGroup = 0;

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ICamCoordinator> ICamCoordinator::getInstance(void) {
  static std::mutex gLock;
  //
  int32_t logLevel = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camcoordinator.force.log", 0);
  std::lock_guard<std::mutex> _lk(gLock);
  static std::shared_ptr<ICamCoordinator> gpCamCoordinator;
  //
  if (gpCamCoordinator == nullptr) {
    auto p = std::make_shared<CamCoordinatorImp>(logLevel);
    gpCamCoordinator = std::dynamic_pointer_cast<ICamCoordinator>(p);
    CAM_ULOGM_ASSERT(!(gpCamCoordinator == nullptr),
                     "create cam coordinator fail");
  }
  return gpCamCoordinator;
}
/******************************************************************************
 *
 ******************************************************************************/
CamCoordinatorImp::CamCoordinatorImp(const int32_t logLevel) {
  std::lock_guard<std::mutex> _lk(mLock);
  mLogLevel = logLevel;

  // If create CamsysManager, it will also create PipeMgr instance.
  // Default off for memory saving.
  auto bDefaultInitManager = NSCam::Utils::Properties::property_get_int32(
            "vendor.debug.camcoordinator.defaultinitmanager", 0);
  MY_LOGD("default init camsys manager : (%d)", bDefaultInitManager);
  if (bDefaultInitManager) {
    mpCamsysManager = CamsysManager::getInstance();
  }
}
/******************************************************************************
 *
 ******************************************************************************/
CamCoordinatorImp::~CamCoordinatorImp() {}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::registerForAgentKey(const AgentParams& params)
                      -> AgentKey_T {
  AgentKey_T localKey = 0;
  {
    std::lock_guard<std::mutex> _lk(mAgentKeyLock);
    localKey = ++gGroup;
  }

  MY_LOGD("register the key(%lu)", localKey);
  auto pAgent = createAgent(params, localKey);

  std::lock_guard<std::mutex> _lk(mLock);
  mAgentMap[localKey] = pAgent;

  return localKey;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::unregisterAgentKey(const AgentKey_T key)
    -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  if (mAgentMap.count(key) == 0) {
    MY_LOGW("key not found!");
    return -1;
  }

  MY_LOGD("unregister the key(%lu)", key);
  mAgentMap.erase(key);
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::getAgent(const AgentKey_T key)
    -> std::shared_ptr<ICamCoordinatorAgent> {
  std::lock_guard<std::mutex> _lk(mLock);
  if (mAgentMap.count(key) == 0) {
    MY_LOGE("The key(%lu) not register!", key);
    return nullptr;
  }

  auto res = mAgentMap[key];
  if (!res) {
    MY_LOGE("the agent for key(%lu) is nullptr!", key);
  }

  return res;
}


/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::abort() -> int32_t {
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::createAgent(AgentParams const& params,
                                    AgentKey_T groupId)
    -> std::shared_ptr<ICamCoordinatorAgent> {
  std::shared_ptr<ICamCoordinatorAgent> pAgent;

  if (params.bNoCamsys) {
    MY_LOGD("NoCamsys Agent");
    pAgent = std::shared_ptr<ICamCoordinatorAgent>(
        new CamCoordinatorAgent_NoCamsys(params, groupId, mLogLevel));
  } else {
    MY_LOGD("Normal Agent");
    pAgent = std::shared_ptr<ICamCoordinatorAgent>(
        new CamCoordinatorAgent(params, groupId, mLogLevel));
  }
  if (pAgent == nullptr) {
    MY_LOGE("build agent fail");
    return 0;
  }

  return pAgent;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::castFrom(std::shared_ptr<ICamCoordinator> ptr)
    -> std::shared_ptr<CamCoordinatorImp> {
  std::shared_ptr<CamCoordinatorImp> ret;
  if (ptr != nullptr) {
    ret = std::static_pointer_cast<CamCoordinatorImp>(ptr);
    if (ret == nullptr) {
      MY_LOGE("cast to CamCoordinatorImp fail.");
    }
  }
  return ret;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::queryCamsysCapability(
                      const SensorMap<SensorInfo> &sensorInfoMap,
                      const CamsysCapabilityInputParams &input,
                      CamsysCapabilityOutputParams &output) const
                    -> uint32_t {
  auto tryRawsSuggestion = [&](
      const std::shared_ptr<camcoordinator::P1ConfigureParams> pP1Param,
      const uint8_t raws_try,
      const Bin bin_try,
      const HardwareMode hwMode_try,
      const uint32_t slbSize,
      TryBuildSuggestion& tryBuildSuggest) {
    auto sensorId = pP1Param->sensorSetting->sensorId;
    auto mode = pP1Param->sensorSetting->scenario;

    CAM_ULOGM_ASSERT((raws_try != (RAW_A|RAW_C)) && (raws_try != 0),
        "[S:%d C:%d M:%d] invalid raws_try(%d) !",
        sensorId, CHANNEL_ID_IMG0, mode, raws_try);
    MY_LOGD("[S:%d C:%d M:%d] raws_try(%d) before try",
            sensorId, CHANNEL_ID_IMG0, mode, raws_try);

    SensorMap<std::shared_ptr<const P1ConfigureParams>> in;
    in.emplace(sensorId, pP1Param);

    CamsysConfigParams::Normal featureParam;
    auto pCamsysConfigParams =
        std::make_shared<CamsysConfigParams>(CamsysConfigParams {
            .featureId = CamsysConfigParams::NORMAL,
            .feature = featureParam });

    auto pInternalCamsysConfigParams =
        std::make_shared<InternalCamsysConfigParams>(
            InternalCamsysConfigParams {
                .raws = raws_try,
                .bin = bin_try,
                .hw_mode = hwMode_try,
                .slb_size = slbSize });

    SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
    v2wMap.emplace(sensorId,
                   std::make_shared<V2Wrap>(V2Wrap {
                     .pInternalParams = pInternalCamsysConfigParams,
                     .pFeatureParams = pCamsysConfigParams }));

    if (!mpCamsysManager) {
      mpCamsysManager = CamsysManager::getInstance();
    }
    TryBuildResult out;
    auto camsysState = mpCamsysManager->tryBuild(in, v2wMap, out);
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
  };

  auto genDataMap = [&]() {
    auto dataMap = input.sensorDataMap;

    // append if m2m
    if (input.enableM2m) {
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

  auto pResourceDecision = IResourceDecision::getInstance();
  CAM_ULOGM_ASSERT(pResourceDecision != nullptr, "get pResourceDecision fail");

  MY_LONGSTR_LOGD(input.toStr());
  auto queryRes = pResourceDecision->queryCamsysCapability(input, output);
  CAM_ULOGM_ASSERT(queryRes, "queryCamsysCapability fail!");

  std::vector<SensorId_T> sensorIds;
  for (const auto& [_sensorId, sensorInfo] : sensorInfoMap) {
    sensorIds.push_back(_sensorId);
  }

  if (input.enableM2m) {
    sensorIds.push_back(NO_SENSOR);
  }

  auto pClient = pResourceDecision->getClient(sensorIds, true);
  auto dataMap = genDataMap();

  pClient->startConfiguration(dataMap, input.pipId);
  while (auto pTryBuildParam = pClient->getTryBuildResource()) {
    auto _sensorId = pTryBuildParam->sensorId;
    auto _mode = pTryBuildParam->sensorMode;

    CAM_ULOGM_ASSERT(sensorInfoMap.count(_sensorId),
        "sensorId(%d)'s sensorInfo not found", _sensorId);
    // const auto& _sensorInfo = sensorInfoMap.at(_sensorId);

    TryBuildSuggestion tryBuildSuggest;
    auto tbState = tryRawsSuggestion(
        std::make_shared<P1ConfigureParams>(
            P1ConfigureParams {
                .sensorSetting = std::make_shared<SensorInfo>(SensorInfo{
                  .sensorId = static_cast<int32_t>(_sensorId),
                  .scenario = static_cast<uint32_t>(_mode),
                  .fps = input.sensorDataMap.at(_sensorId)
                              .modeDataMap.at(_mode).featureHint.fps,
                  .size = input.sensorDataMap.at(_sensorId)
                               .modeDataMap.at(_mode).featureHint.sensorSize,
                }) }),
        pTryBuildParam->raws,
        pTryBuildParam->bin,
        pTryBuildParam->hwMode,
        pTryBuildParam->slbSize,
        tryBuildSuggest);

    pClient->updateResource(
        (tbState == TRYBUILD_SUGGESTION_RESOURCE) ?
            IResourceDecisionClient::TryBuildStatus::FAILED :
            IResourceDecisionClient::TryBuildStatus::OK,
        _sensorId, _mode, tryBuildSuggest);
    MY_LOGD("[S:%d M:%d] updateResource state(%d) raw_suggest(%d)",
            _sensorId, _mode, tbState, tryBuildSuggest.raws_suggest);
  }
  pClient->endConfiguration();

  // query pixelMode by default mode so far
  for (const auto& [sensorId, sensorInfo] : sensorInfoMap) {
    std::shared_ptr<SensorInfo> pSensorInfo =
        std::make_shared<SensorInfo>(sensorInfo);

    CAM_ULOGM_ASSERT(pSensorInfo->size.w != 0 && pSensorInfo->size.h != 0,
                     "sensorId(%d) invalid w(%d) h(%d) please check !",
                     pSensorInfo->sensorId, pSensorInfo->size.w,
                     pSensorInfo->size.h);
    CAM_ULOGM_ASSERT(pSensorInfo->fps != 0,
                     "sensorId(%d) fps == 0, please check !",
                     pSensorInfo->sensorId);

    SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
    p1ConfigParamsMap.emplace(
        pSensorInfo->sensorId,
        std::make_shared<P1ConfigureParams>(P1ConfigureParams {
            .sensorSetting = pSensorInfo
        }));

    CamsysConfigParams::Normal featureParam;
    ResourceInfoParam resInfoParam;
    auto res = pClient->getResource(
        pSensorInfo->sensorId, pSensorInfo->scenario, resInfoParam);
    CAM_ULOGM_ASSERT(res, "[S:%d M:%d] getResource failed !",
        pSensorInfo->sensorId, pSensorInfo->scenario);

    auto pCamsysConfigParams =
        std::make_shared<CamsysConfigParams>(CamsysConfigParams {
            .featureId = CamsysConfigParams::NORMAL,
            .feature = featureParam });

    auto pInternalCamsysConfigParams =
        std::make_shared<InternalCamsysConfigParams>(
            InternalCamsysConfigParams {
                .raws = resInfoParam.raws,
                .bin = resInfoParam.bin,
                .hw_mode = resInfoParam.hwMode,
                .slb_size = resInfoParam.slbSize });

    SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
    v2wMap.emplace(sensorId,
                   std::make_shared<V2Wrap>(V2Wrap {
                     .pInternalParams = pInternalCamsysConfigParams,
                     .pFeatureParams = pCamsysConfigParams }));

    if (!mpCamsysManager) {
      mpCamsysManager = CamsysManager::getInstance();
    }
    TryBuildResult tryBuildResult;
    TryBuildCamsysState_T camsysState =
        mpCamsysManager->tryBuild(p1ConfigParamsMap, v2wMap, tryBuildResult);

    if (camsysState[pSensorInfo->sensorId][CHANNEL_ID_IMG0] == TRYBUILD_OK) {
      auto result = tryBuildResult.resultMap[pSensorInfo->sensorId]
                                            [CHANNEL_ID_IMG0]->pixelMode;
      MY_LOGD("[S:%d] get pixelmode(%d)", pSensorInfo->sensorId, result);
      output.pixelModeMap.emplace(pSensorInfo->sensorId, result);
    } else {
      CAM_ULOGM_ASSERT(false, "[S:%d M:%d] trybuild pixelMode failed !",
          pSensorInfo->sensorId, pSensorInfo->scenario);
      output.pixelModeMap.emplace(pSensorInfo->sensorId,
          camcoordinator::PixelMode::ONE);
    }
  }

  auto &hwSettingMap = output.hwSettingMap;
  for (const auto& [__sensorId, sensorData] : input.sensorDataMap) {
    for (const auto& [__mode, modeData] : sensorData.modeDataMap) {
      ResourceInfoParam resInfoParam;
      auto res = pClient->getResource(__sensorId, __mode, resInfoParam);
      CAM_ULOGM_ASSERT(res, "[S:%d M:%d] getResource failed !",
        __sensorId, __mode);
      HwSetting hwSetting = {
        .hwMode = resInfoParam.hwMode,
        .bin = resInfoParam.bin,
        .enableSlb = (resInfoParam.slbSize > 0),
        .camsvPixelMode = resInfoParam.camsvPixelMode,
      };
      hwSettingMap[__sensorId][__mode] = hwSetting;
    }
  }

  MY_LOGD("CamsysCapabilityOutputParams: %s", output.toStr().c_str());

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::checkAndQueryDMAInfo(
    SensorInfo const& inSensorInfo,
    DmaSizeInfoMap<DmaSizeInfoInputParams>const& in,
    DmaSizeInfoMap<DmaSizeInfoOutputParams>& out)
    -> TryBuildState {
  std::shared_ptr<SensorInfo> sensorInfo =
      std::make_shared<SensorInfo>(inSensorInfo);
  std::shared_ptr<P1ConfigureParams> p1ConfigParams =
      std::make_shared<P1ConfigureParams>(
          P1ConfigureParams {
              .sensorSetting = sensorInfo, });

  MY_LOGD("input: sensorId(%d) sensorMode(%" PRIu32 ") sensorFps(%" PRIu32 ")"
          " sensorSize(%dx%d) hsfMode(%d)",
           sensorInfo->sensorId, sensorInfo->scenario,
           sensorInfo->fps, sensorInfo->size.w,
           sensorInfo->size.h, sensorInfo->hsf_en);
  //
  for (const auto& [mwNodeId, __streamInfo] : in) {
    if (mwNodeId == p1dma::DRZB2N_R1) {
      out.emplace(p1dma::DRZB2N_R1,
                  DmaSizeInfoOutputParams {
                      .changedType = DmaSizeChangedType::NONE_CHANGED,
                      .size = __streamInfo.size,
                      .stride = __streamInfo.stride });
    }

    // copy stream info
    std::shared_ptr<StreamInfo> streamInfo =
        std::make_shared<StreamInfo>(__streamInfo);

    ///////////////////////////////////////////////////////////
    // Wrokaround Start
    // for AINR: IMGO stride must be 64 alignment(for MT6873)
    // or 128 alignment(for MT8195) in eImgFmt_BAYERXX case
    // Must be removed when feature setting policy is ready
    if (streamInfo->stride != 0) {
#define ALIGN_PIXEL(w, a) (((w + (a - 1)) / a) * a)
      auto oriStride = streamInfo->stride;
      float ppb = 0.0f;  // pixel per bytes
      if (streamInfo->format == eImgFmt_BAYER10 ||
          streamInfo->format == eImgFmt_BAYER10_MIPI) {
        ppb = 1.25f;
      }
      if (streamInfo->format == eImgFmt_BAYER12) {
        ppb = 1.5f;
      }
      if (streamInfo->format == eImgFmt_BAYER14) {
        ppb = 1.75f;
      }
      if (ppb != 0.0f) {
        streamInfo->stride = ALIGN_PIXEL(streamInfo->size.w, 64) * ppb;
        MY_LOGD(
            "workaround1: ALIGN_PIXEL need to be decided by feature setting "
            "policy change stride(%d) to (%d)",
            oriStride, streamInfo->stride);
      }
#undef ALIGN_PIXEL
    }
    // Wrokaround END
    ///////////////////////////////////////////////////////////

    pipemgr::isp7::NodeId drvNodeId = mapStreamPort(mwNodeId);
    p1ConfigParams->vStreamInfoList.emplace(mwNodeId, streamInfo);
    //
    MY_LOGD(
        "input: mwNodeId(0x%lX) drvNodeId(%d) format(0x%X) rawType(%d) "
        "size(%dx%d) stride(%d)",
        mwNodeId, drvNodeId, streamInfo->format, streamInfo->rawType,
        streamInfo->size.w, streamInfo->size.h, streamInfo->stride);
  }

  //  tryBuild to CamsysManeger
  //  and trigger CamsysDepolymentBuilder to ask PipeMgr to trybuild
  SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
  TryBuildResult tryBuildResult;

  p1ConfigParamsMap.emplace(sensorInfo->sensorId, p1ConfigParams);

  if (!mpCamsysManager) {
    mpCamsysManager = CamsysManager::getInstance();
  }

  // just try stride, force bin to avoid ResCal failed
  CamsysConfigParams::Normal featureParam;
  auto pCamsysConfigParams =
      std::make_shared<CamsysConfigParams>(CamsysConfigParams {
          .featureId = CamsysConfigParams::NORMAL,
          .feature = featureParam });

  auto pInternalCamsysConfigParams =
      std::make_shared<InternalCamsysConfigParams>(
          InternalCamsysConfigParams {
              .raws = 0,
              .bin = BIN_ON,
              .hw_mode = HARDWARE_MODE_DEFAULT,
              .slb_size = 0 });

  SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
  v2wMap.emplace(sensorInfo->sensorId,
                 std::make_shared<V2Wrap>(V2Wrap {
                   .pInternalParams = pInternalCamsysConfigParams,
                   .pFeatureParams = pCamsysConfigParams }));

  TryBuildCamsysState_T camsysState =
      mpCamsysManager->tryBuild(p1ConfigParamsMap, v2wMap, tryBuildResult);
  auto tbState =
      camsysState[inSensorInfo.sensorId][pipemgr::isp7::CHANNEL_ID_IMG0];

  if (tbState == TRYBUILD_ERROR) {
    MY_LOGE("tryBuild fail! state = %d", tbState);
    return TryBuildState::TRYBUILD_ERROR;
  } else if (tbState == TRYBUILD_OK) {
    MY_LOGD("tryBuild OK! no need change setting");
    // the dma info doesn't change, only copy the input info
    // to the output info
    for (const auto& [mwNodeId, streamInfo] : in) {
      if (mwNodeId == p1dma::DRZB2N_R1)  // added before
        continue;

      out.emplace(mwNodeId,
                  DmaSizeInfoOutputParams {
                      .changedType = DmaSizeChangedType::NONE_CHANGED,
                      .size = streamInfo.size,
                      .stride = streamInfo.stride });
    }
    return TryBuildState::TRYBUILD_OK;
  } else if (tbState == TRYBUILD_SUGGESTION_STREAM) {
    // TODO(MTK): How about resource/sensorinfo error?
    MY_LOGD("tryBuild state(%d), need change setting", tbState);
    // check and return the result
    if (tryBuildResult.resultMap.count(sensorInfo->sensorId) > 0 &&
        tryBuildResult.resultMap[sensorInfo->sensorId]
                      .count(pipemgr::isp7::CHANNEL_ID_IMG0) > 0) {
      auto pipeDeployResult =
       tryBuildResult.resultMap
        [sensorInfo->sensorId][pipemgr::isp7::CHANNEL_ID_IMG0];
      if (pipeDeployResult != nullptr) {
        /////////////////////////////////////////////////////
        // (1) The "resultMap" only save the changed info
        // (2) If the info doesn't change, it won't be in "resultMap"
        // (3) need to copy the input info to output info if it doesn't exist
        //     in "resultMap"

        // check every input stream exist in result or not
        for (const auto& [mwNodeId, streamInfo] : in) {
          if (mwNodeId == p1dma::DRZB2N_R1)  // added before
            continue;

          pipemgr::isp7::NodeId drvNodeId = mapStreamPort(mwNodeId);
          DmaSizeInfoOutputParams outParams;
          auto resultInfo = pipeDeployResult->vStreamInfoList.find(drvNodeId);

          if (resultInfo != pipeDeployResult->vStreamInfoList.end()) {
            // CASE: the dma info changed
            auto resultDrvNodeId = resultInfo->first;
            auto resultStream = resultInfo->second;
            auto resultStreamSize = resultStream->size;
            auto resultStreamStride = resultStream->stride;

            auto inputStreamSize = streamInfo.size;
            auto inputStreamStride = streamInfo.stride;
            // check size
            if (resultStreamSize != inputStreamSize) {
              outParams.changedType |= DmaSizeChangedType::SIZE_CHANGED;
              outParams.size = resultStreamSize;
            } else {
              outParams.size = inputStreamSize;
            }
            // check stride
            if (resultStreamStride != inputStreamStride) {
              outParams.changedType |= DmaSizeChangedType::STRIDE_CHANGED;
              outParams.stride = resultStreamStride;
              ///////////////////////////////////////////////////////////
              // Wrokaround Start
              // for AINR: IMGO stride must be 64 alignment(for MT6873)
              // or 128 alignment(for MT8195) in eImgFmt_BAYERXX case
              // Must be removed when feature setting policy is ready
              {
#define ALIGN_PIXEL(w, a) (((w + (a - 1)) / a) * a)
                auto oriStride = outParams.stride;
                float ppb = 0.0f;  // pixel per bytes
                if (streamInfo.format == eImgFmt_BAYER10 ||
                    streamInfo.format == eImgFmt_BAYER10_MIPI) {
                  ppb = 1.25f;
                } else if (streamInfo.format == eImgFmt_BAYER12) {
                  ppb = 1.5f;
                } else if (streamInfo.format == eImgFmt_BAYER14) {
                  ppb = 1.75f;
                }
                if (ppb != 0.0f) {
                  outParams.stride = ALIGN_PIXEL(resultStreamSize.w, 64) * ppb;
                  MY_LOGD(
                      "workaround2: "
                      "ALIGN_PIXEL need to be decided by feature setting "
                      "policy, change stride(%d) to (%d)",
                      oriStride, outParams.stride);
                }
#undef ALIGN_PIXEL
              }
              // Wrokaround END
              ///////////////////////////////////////////////////////////
            } else {
              outParams.stride = inputStreamStride;
            }

            MY_LOGD("PortId(0x%lX) NodeId(%" PRIu32 ") size:(%dx%d)->(%dx%d) "
                    "stride:(%d)->(%d)",
                    mwNodeId, resultDrvNodeId, inputStreamSize.w,
                    inputStreamSize.h, outParams.size.w, outParams.size.h,
                    inputStreamStride, outParams.stride);
          } else {
            // CASE:  the dma info doesn't change, only copy the input info
            // to the output info
            outParams.changedType = DmaSizeChangedType::NONE_CHANGED;
            outParams.size = streamInfo.size;
            outParams.stride = streamInfo.stride;
          }
          out.emplace(mwNodeId, outParams);
        }
      }
    }
    return TryBuildState::TRYBUILD_SUGGESTION_STREAM;
  } else {
    MY_LOGE("tryBuild return unknown result! state = %d", tbState);
    return TryBuildState::TRYBUILD_ERROR;
  }
  return TryBuildState::TRYBUILD_OK;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorImp::isRawBufferAllocated() const
    -> bool {
  if (!mpCamsysManager) {
    mpCamsysManager = CamsysManager::getInstance();
  }

  auto count = mpCamsysManager->getKernelWorkingBufferReadyCount();
  MY_LOGD("count:%d", count);
  return count > 1;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
