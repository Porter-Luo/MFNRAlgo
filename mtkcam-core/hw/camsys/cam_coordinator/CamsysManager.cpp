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

#define LOG_TAG "MtkCam/CamsysManager"
//
#include "hw/camsys/cam_coordinator/CamsysManager.h"

#include <unordered_map>
#include <utility>
#include <vector>
#include <map>
#include <memory>
#include <set>
#include <string>
//
#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/ImageFormatExt.h"
//
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
//
#include "hw/camsys/cam_coordinator/CamsysDeploymentBuilder.h"
#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"
#include "P1DrvInfoHelper.h"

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

using NSCam::camsys::p1dma::mapPrivateDma;
using NSCam::camsys::p1dma::mapStreamPort;
using NSCam::camsys::pipemgr::isp7::CHANNEL_ID_IMG0;
using NSCam::camsys::pipemgr::isp7::EPipeMgr;
using NSCam::camsys::pipemgr::isp7::ICamsysDeployment;
using NSCam::camsys::pipemgr::isp7::IPipelineDeployment;
using NSCam::camsys::pipemgr::isp7::NO_SENSOR;

namespace NSCam {
namespace camsys {
namespace camcoordinator {

std::mutex CamsysManager::mConfigLock;
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
getInstance()
-> std::shared_ptr<CamsysManager> {
  static std::mutex gLock;
  std::lock_guard<std::mutex> _lk(gLock);
  int32_t logLevel = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camcoordinator.force.log", 0);
  static std::shared_ptr<CamsysManager> gpCamsysManager;
  //
  if (gpCamsysManager == nullptr) {
    std::shared_ptr<CamsysManager> temp(new CamsysManager(logLevel));
    gpCamsysManager = temp;
    CAM_ULOGM_ASSERT(!(gpCamsysManager == nullptr),
                    "create cam coordinator fail");
  }
  return gpCamsysManager;
}
/******************************************************************************
 *
 ******************************************************************************/
CamsysManager::
CamsysManager(const int32_t logLevel) {
  mLogLevel = logLevel;
  mpPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pPipeMgr fail");
  }
  mpCamsysErrParser = std::make_unique<CamsysErrorParser>();
  // todo: dump current CamsysDeployment data for debug in constructor.
}
/******************************************************************************
 *
 ******************************************************************************/
CamsysManager::
~CamsysManager() {
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
registerUser(uint64_t userId)
-> void {
  std::unique_lock<std::shared_mutex> _wLock(mP1CfgParamLock);
  MY_LOGD("userId(%" PRIu64 ")", userId);
  mUserP1ConfigParamsMap[userId] = nullptr;  // default
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
unregisterUser(
    const uint64_t userId)
-> void {
  std::unique_lock<std::shared_mutex> _wLock(mP1CfgParamLock);
  MY_LOGD("userId(%" PRIu64 ")", userId);
  CAM_ULOGM_ASSERT(mUserP1ConfigParamsMap.count(userId),
                   "userId(%" PRIu64 ") not found !", userId);
  if (!mUserP1ConfigParamsMap.at(userId)) {
    MY_LOGW("check why userId(%" PRIu64 ") is null !", userId);
  } else {
    // if exist, be sure all sensors was flushed.
    CAM_ULOGM_ASSERT(mUserP1ConfigParamsMap.at(userId)->size() == 0,
                     "userId(%" PRIu64 ") has unflushed sensor !", userId);
  }

  mUserP1ConfigParamsMap.erase(userId);

  if (mUserP1ConfigParamsMap.size() == 0) {
    auto pPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
    if (pPipeMgr == nullptr) {
      CAM_ULOGM_ASSERT(false, "get pPipeMgr fail");
    }
    MY_LOGD("no more user, cleanInstance pipe mgr!");
    mCurrentCamsysDeployment = nullptr;
    pPipeMgr->cleanInstance();
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
abort(
    const uint64_t userId,
    const SensorId_T sensorId)
-> int32_t {
  std::unique_lock<std::shared_mutex> _wLock(mP1CfgParamLock);
  MY_LOGD("userId(%" PRIu64 ")", userId);
  CAM_ULOGM_ASSERT(mUserP1ConfigParamsMap.count(userId),
      "userId(%" PRIu64 ") not found !", userId);
  CAM_ULOGM_ASSERT(mUserP1ConfigParamsMap.at(userId),
      "userId(%" PRIu64 ") should not be null !", userId);

  if (mUserP1ConfigParamsMap.at(userId)->count(sensorId)) {
    mUserP1ConfigParamsMap.at(userId)->erase(sensorId);
  }
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
setupKeep(
    const uint64_t currentUserId,
    const SensorMap<std::shared_ptr<const V2Wrap>>& v2WrapMap,
    const SensorMap<std::shared_ptr<const P1ConfigureParams>> inMap,
    SensorMap<bool>& needKeepMap)
-> int32_t {
  for (auto&& [sensorId, pP1Param] : inMap) {
    needKeepMap.at(sensorId) = queryIsKeep(
        currentUserId,
        sensorId,
        v2WrapMap.count(sensorId) ? v2WrapMap.at(sensorId) : nullptr,
        pP1Param);
  }
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
queryIsKeep(
    const uint64_t currentUserId,
    const SensorId_T currentSensorId,
    const std::shared_ptr<const V2Wrap> pV2w,
    const std::shared_ptr<const P1ConfigureParams> in)
-> bool {
  std::shared_lock<std::shared_mutex> _rLock(mP1CfgParamLock);
  auto isSameAddress = [](std::shared_ptr<const P1ConfigureParams> _old,
                   std::shared_ptr<const P1ConfigureParams> _new) {
    if (!_old || !_new)
      return false;

    return (_old->sensorSetting.get() == _new->sensorSetting.get());
  };

  if (mUserP1ConfigParamsMap.count(currentUserId) &&
      mUserP1ConfigParamsMap.at(currentUserId) != nullptr &&
      mUserP1ConfigParamsMap.at(currentUserId)->count(currentSensorId)) {
    auto &old = mUserP1ConfigParamsMap.at(currentUserId)->at(currentSensorId);

    if (!pV2w && isSameAddress(old, in)) {
      MY_LOGD("sensorId(%d) keep", currentSensorId);
      return true;
    } else {
      MY_LOGD("sensorId(%d) no keep, old(%p), new(%p), v2w exist(%d)",
              currentSensorId, old.get(), in.get(), !!pV2w);
      return false;
    }
  } else {
    MY_LOGD("sensorId(%d) no keep", currentSensorId);
    return false;
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
tryBuild(
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap,
    TryBuildResult& tryBuildResult
) -> TryBuildCamsysState_T {
  // In 4Cell remosaic capture, the preview pipeline was flushed but pipemgr
  // still keep v2 data. It cause the capture pipeline trybuild with this v2
  // data beacuse CamsysDeploymentBuilder will set previous deployment to build.
  // So force use default 0 v2 data to trybuild.
  SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
  for (const auto& [sensorId, pP1Param] : p1ConfigParamsMap) {
    auto pV2w = std::make_shared<V2Wrap>();
    v2wMap.emplace(sensorId, pV2w);
  }

  return tryBuild(p1ConfigParamsMap, SensorMap<ChannelNodeInfosMap_T>(),
                  v2wMap, SensorMap<DynamicMetaWrap>(), tryBuildResult/*out*/);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
tryBuild(
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap,
    SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
    TryBuildResult& tryBuildResult
) -> TryBuildCamsysState_T {
  // In 4Cell remosaic capture, the preview pipeline was flushed but pipemgr
  // still keep v2 data. It cause the capture pipeline trybuild with this v2
  // data beacuse CamsysDeploymentBuilder will set previous deployment to build.
  // So force use default 0 v2 data to trybuild.
  SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
  for (const auto& [sensorId, pP1Param] : p1ConfigParamsMap) {
    auto pV2w = std::make_shared<V2Wrap>();
    v2wMap.emplace(sensorId, pV2w);
  }

  return tryBuild(p1ConfigParamsMap, privateNodeInfos,
                  v2wMap, SensorMap<DynamicMetaWrap>(), tryBuildResult/*out*/);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
tryBuild(
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap,
    SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
    SensorMap<DynamicMetaWrap> const& dynamicMetaWrapMap,
    TryBuildResult& tryBuildResult
) -> TryBuildCamsysState_T {
  return tryBuild(p1ConfigParamsMap, privateNodeInfos,
                  SensorMap<std::shared_ptr<const V2Wrap>>(),
                  dynamicMetaWrapMap, tryBuildResult/*out*/);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
tryBuild(
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap,
    SensorMap<std::shared_ptr<const V2Wrap>> const& v2WrapMap,
    TryBuildResult& tryBuildResult
) -> TryBuildCamsysState_T {
  return tryBuild(p1ConfigParamsMap, SensorMap<ChannelNodeInfosMap_T>(),
                  v2WrapMap, SensorMap<DynamicMetaWrap>(),
                  tryBuildResult/*out*/);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
tryBuild(
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap,
    SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
    SensorMap<std::shared_ptr<const V2Wrap>> const& v2WrapMap,
    SensorMap<DynamicMetaWrap> const& dynamicMetaWrapMap,
    TryBuildResult& tryBuildResult
) -> TryBuildCamsysState_T {
  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pPipeMgr fail");
  }
  const auto& pDeployBuilder = mpPipeMgr->getDeploymentBuilder();
  if (pDeployBuilder == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pDeployBuilder fail.");
  }

  auto&& pCamsysDeployment_Try = pDeployBuilder->createCamsysDeployment();
  auto&& pCamsysDeployment_Suggest = pDeployBuilder->createCamsysDeployment();

  SensorMap<bool> configSensorMap;
  SensorMap<bool> needKeepMap;
  for (auto const& [id, p1ConfigParam] : p1ConfigParamsMap) {
    configSensorMap.emplace(id, false);
    needKeepMap.emplace(id, false);
  }

  if (setupCamsysDeployment(p1ConfigParamsMap, needKeepMap, privateNodeInfos,
        configSensorMap, v2WrapMap, SensorMap<uint32_t>() /*working buffer*/,
        dynamicMetaWrapMap, nullptr, CamsysDeploymentType::TRYBUILD,
        pCamsysDeployment_Try) != 0) {
    MY_LOGE("setupCamsysDeployment error !");
    return TryBuildCamsysState_T();  // TODO(MTK)
  }

  auto errMap = mpPipeMgr->tryBuild(pCamsysDeployment_Try,
                                    pCamsysDeployment_Suggest);

  initTryBuildResult(p1ConfigParamsMap, privateNodeInfos, tryBuildResult);
  auto camsysState = parseTryBuildResult(errMap, pCamsysDeployment_Try,
      pCamsysDeployment_Suggest, tryBuildResult);

  return camsysState;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
initTryBuildResult(
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap,
    SensorMap<ChannelNodeInfosMap_T> const& privateNodeSuperSet,
    TryBuildResult& tryBuildResult)
-> int32_t {
  auto &resultMap = tryBuildResult.resultMap;
  std::stringstream str;
  APPEND_LOGD(str, "add to resultMap (sensorId, channelId): ");

  // MW use img0 only
  for (const auto& [sensorId, p1param] : p1ConfigParamsMap) {
    APPEND_LOGD(str, "(", sensorId, ", ", CHANNEL_ID_IMG0, ") ");
    resultMap[sensorId][CHANNEL_ID_IMG0] =
        std::make_shared<OutResult_P1Configure>();
  }

  for (const auto& [sensorId, channelMap] : privateNodeSuperSet) {
    for (const auto& [channelId, nodeInfos] : channelMap) {
      if (channelId == CHANNEL_ID_IMG0)
        continue;  // already added, skip
      APPEND_LOGD(str, "(", sensorId, ", ", channelId, ") ");
      resultMap[sensorId][channelId] =
        std::make_shared<OutResult_P1Configure>();
    }
  }

  MY_LOGD("%s", str.str().c_str());
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
parseTryBuildResult(
    PipelineDeployStatus tryBuildStatus,
    std::shared_ptr<ICamsysDeployment> pCamsysDeployment_Try,
    std::shared_ptr<ICamsysDeployment> pCamsysDeployment_Suggest,
    TryBuildResult& tryBuildResult)
-> TryBuildCamsysState_T {
  TryBuildState tbState = TryBuildState::TRYBUILD_NONE;
  TryBuildCamsysState_T camsysState;
  auto &resultMap = tryBuildResult.resultMap;

  // dump tryBuildStatus from PipeMgr
  std::stringstream str;
  APPEND_LOGD(str, "(uid, sensorDrvId, m2mId, status):");
  for (auto & [ uid, t ] : tryBuildStatus) {
    APPEND_LOGD(str, "(", uid,  ", ", std::get<0>(t),  ", ");
    APPEND_LOGD(str, std::get<1>(t), ", ", std::get<2>(t), ") ");
  }
  MY_LOGD("%s", str.str().c_str());

  for (auto&& [sensorId, channelMap] : resultMap) {
    // M2M Part ++
    if (sensorId == NO_SENSOR) {
      // verify NO_SENSOR ++
      int32_t pipelineErrorCode = 0;
      if (resultMap[NO_SENSOR].count(CHANNEL_ID_IMG0) == 0) {
        MY_LOGE("Try to get NO_SENSOR data but not exist !");
        continue;
      }

      std::shared_ptr<IPipelineDeployment> tryM2mDeploy =
        pCamsysDeployment_Try->tryGetM2mPipeline(0);
      if (!tryM2mDeploy) {
        MY_LOGE("tryM2mDeploy null !");
        continue;
      }

      std::shared_ptr<IPipelineDeployment> suggestM2mDeploy =
        pCamsysDeployment_Suggest->tryGetM2mPipeline(0);
      if (!suggestM2mDeploy) {
        MY_LOGE("suggestM2mDeploy null !");
        continue;
      }
      // verify NO_SENSOR --

      auto &outResult = resultMap[NO_SENSOR][CHANNEL_ID_IMG0];
      bool foundM2m = false;

      for (auto & [ uid, t ] : tryBuildStatus) {
        // std::tuple <sid, mid, status>
        if (std::get<1>(t) == 0 /*m2mid*/) {
          pipelineErrorCode = std::get<2>(t);
          foundM2m = true;
          break;
        }
      }

      CAM_ULOGM_ASSERT(foundM2m,
          "Try to get m2m status from tryBuildStatus but not found !");

      if (foundM2m) {
        if (pipelineErrorCode < 0) {
#if defined(NOT_SUPPORT_TRY_RESOURCE_CALC_FAILED)
          MY_LOGE("NOT_SUPPORT_TRY_RESOURCE_CALC_FAILED ! force return "
            " TRYBUILD_SUGGESTION_RESOURCE");
          camsysState[sensorId][CHANNEL_ID_IMG0] = TRYBUILD_SUGGESTION_RESOURCE;
#else
          CAM_ULOGM_ASSERT(false, "tryBuild CamsysDeployment fatal error. "
                           "sensor(%" PRIu32 ")", sensorId);
          camsysState[sensorId][CHANNEL_ID_IMG0] = TRYBUILD_ERROR;
#endif
        } else if (pipelineErrorCode > 0) {
          const auto& original =
            pCamsysDeployment_Try->tryGetM2mPipeline(0);
          const auto& suggest =
            pCamsysDeployment_Suggest->tryGetM2mPipeline(0);

          CAM_ULOGM_ASSERT((!!original && !!suggest),
            "sensorId(%d) CHANNEL_ID_IMG0 trybuild failed, and original(%p) or "
            "suggest(%p) not exist !",
            sensorId, original.get(), suggest.get());

          tbState = mpCamsysErrParser->parse(
            pipelineErrorCode, original, suggest, outResult);

          // MW maybe use stride 0. It causes tryBuild fail but still can work.
          // So get suggest raws even tryBuild failed.
          // FIXME: Ask MW use right stride, and get suggest raws only when
          // tryBuild passed.
          auto rrv2 = suggest->getRawResourceV2();
          outResult->suggest_raws = rrv2.raws;
          MY_LOGD("original sensorId(%d) CHANNEL_ID_IMG0 fail", sensorId);
          original->dump();
          MY_LOGD("suggest");
          suggest->dump();
          //
          camsysState[sensorId][CHANNEL_ID_IMG0] = tbState;
        } else {  // passed
          const auto& original =
            pCamsysDeployment_Try->tryGetM2mPipeline(0);
          const auto& suggest =
            pCamsysDeployment_Suggest->tryGetM2mPipeline(0);
          CAM_ULOGM_ASSERT((!!original && !!suggest),
              "sensorId(%d) CHANNEL_ID_IMG0 trybuild pass, but original(%p) or "
              "suggest(%p) not exist !",
              sensorId, original.get(), suggest.get());
          parsePassedInfo(suggest, outResult);
          MY_LOGD("original sensorId(%d) CHANNEL_ID_IMG0 pass: ", sensorId);
          original->dump();
          camsysState[sensorId][CHANNEL_ID_IMG0] = TRYBUILD_OK;
        }
      }
      continue;
    }
    // M2M Part --

    // Sensor Part ++
    auto halSensorList = IHalSensorList::get();
    auto sensorDevIdx = halSensorList->querySensorDevIdx(sensorId);
    auto sensorDrvId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);

    for (auto&& [channelId, outResult] : channelMap) {
      const auto &tryPipeline =
        pCamsysDeployment_Try->tryGetPipeline(sensorDrvId, channelId);
      if (!tryPipeline) {
        MY_LOGW("sensorId(%d) not in pCamsysDeployment_Try", sensorId);
        continue;
      }

      uint32_t tryUid = tryPipeline->getUid();

      if (tryBuildStatus.count(tryUid) == 0) {
        MY_LOGE("uid(%d) not in tryBuildStatus", tryUid);
        continue;
      }

      auto &tuple = tryBuildStatus[tryUid];

      // verify sensorDrvId
      if (std::get<0>(tuple) != sensorDrvId) {
        MY_LOGE("uid(%d)'s pipeline deployment sensor not match (%d) != (%d)",
                 tryUid, std::get<0>(tuple), sensorDrvId);
        continue;
      }

      int32_t pipelineErrorCode = std::get<2>(tuple);

      if (pipelineErrorCode < 0) {
#if defined(NOT_SUPPORT_TRY_RESOURCE_CALC_FAILED)
        MY_LOGE("NOT_SUPPORT_TRY_RESOURCE_CALC_FAILED ! force return "
          "TRYBUILD_SUGGESTION_RESOURCE");
        camsysState[sensorId][channelId] = TRYBUILD_SUGGESTION_RESOURCE;
#else
        CAM_ULOGM_ASSERT(false, "tryBuild CamsysDeployment fatal error. "
                         "sensor(%" PRIu32 ")", sensorId);
        camsysState[sensorId][channelId] = TRYBUILD_ERROR;
#endif
      } else if (pipelineErrorCode > 0) {
        auto original =
          pCamsysDeployment_Try->tryGetPipeline(sensorDrvId, channelId);
        auto suggest =
          pCamsysDeployment_Suggest->tryGetPipeline(sensorDrvId, channelId);

        CAM_ULOGM_ASSERT((!!original && !!suggest),
          "[S:%d C:%d] trybuild failed, and original(%p) or "
          "suggest(%p) not exist !",
          sensorId, channelId, original.get(), suggest.get());

        tbState = mpCamsysErrParser->parse(
          pipelineErrorCode, original, suggest, outResult);

        CAM_ULOGM_ASSERT(tbState != TRYBUILD_SUGGESTION_SENSORINFO,
          "[S:%d C:%d] get TRYBUILD_SUGGESTION_SENSORINFO !"
          ", please check sensor info from MW", sensorId, channelId);

        // MW maybe use stride 0. It causes tryBuild fail but still can work.
        // So get suggest raws even tryBuild failed.
        // FIXME: Ask MW use right stride, and get suggest raws only when
        // tryBuild passed.
        auto rrv2 = suggest->getRawResourceV2();
        outResult->suggest_raws = rrv2.raws;
        // we need working buffer size even if tryBuild is fail
        outResult->img_wbuf_size = rrv2.img_wbuf_size;
        outResult->poolSize = rrv2.img_wbuf_num;
        MY_LOGD("original sensorId(%d) channelId(%d) fail, suggest raws(%d)",
                 sensorId, channelId, rrv2.raws);
        original->dump();
        MY_LOGD("suggest");
        suggest->dump();
        //
        camsysState[sensorId][channelId] = tbState;
      } else {  // passed
        auto original =
          pCamsysDeployment_Try->tryGetPipeline(sensorDrvId, channelId);
        auto suggest =
          pCamsysDeployment_Suggest->tryGetPipeline(sensorDrvId, channelId);
        CAM_ULOGM_ASSERT((!!original && !!suggest),
            "sensorId(%d) channelId(%d) trybuild pass, but original(%p) or "
            "suggest(%p) not exist !",
            sensorId, channelId, original.get(), suggest.get());
        parsePassedInfo(suggest, outResult);
        MY_LOGD("original sensorId(%d) channelId(%d) pass: ",
                 sensorId, channelId);
        original->dump();
        camsysState[sensorId][channelId] = TRYBUILD_OK;
      }
    }
    // Sensor Part --
  }

  return camsysState;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
parsePassedInfo(
    std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& suggest,
    std::shared_ptr<OutResult_P1Configure> &out)
-> int32_t {
  auto revertPixelMode = [](pipemgr::isp7::PixelMode const& pixelMode)
      -> camcoordinator::PixelMode {
    static std::unordered_map<
      pipemgr::isp7::PixelMode, camcoordinator::PixelMode
                              > const gPixelMap = {
      {pipemgr::isp7::PixelMode::ONE  , camcoordinator::PixelMode::ONE    },
      {pipemgr::isp7::PixelMode::TWO  , camcoordinator::PixelMode::TWO    },
      {pipemgr::isp7::PixelMode::FOUR , camcoordinator::PixelMode::FOUR   },
      {pipemgr::isp7::PixelMode::EIGHT, camcoordinator::PixelMode::EIGHT  },
    };
    camcoordinator::PixelMode result = camcoordinator::PixelMode::ONE;
    auto iter = gPixelMap.find(pixelMode);
    if (iter != gPixelMap.end()) {
      result = iter->second;
    } else {
      MY_LOGE("pixelMode(%d) not exist is map.", pixelMode);
    }
    return result;
  };

  {
    auto streamInfo = suggest->getStreamInfo();
    std::unordered_map<pipemgr::isp7::NodeId, std::shared_ptr<OutResult_Stream>>
                            vStreamInfoList;
    for (auto const& stream : streamInfo) {
      // build suggest params
      auto pStreamInfo = std::make_shared<camcoordinator::OutResult_Stream>();
      pStreamInfo->size = stream.size;
      pStreamInfo->stride = stream.stride;
      pStreamInfo->sizeImage = stream.sizeImage;
      vStreamInfoList.emplace(stream.nodeId, std::move(pStreamInfo));
    }
    out->vStreamInfoList = vStreamInfoList;
  }

  out->pixelMode = revertPixelMode(suggest->getPixelMode());

  {
    auto rrv2 = suggest->getRawResourceV2();
    out->img_wbuf_size = rrv2.img_wbuf_size;
    out->poolSize = rrv2.img_wbuf_num;
    out->suggest_raws = rrv2.raws;
    out->freq = rrv2.freq;
    out->slb_size = rrv2.slb_size;
    out->camsv_pixel_mode = rrv2.camsv_pixel_mode;
    MY_LOGD("suggest img_wbuf_size(%d) poolSize(%d) raws(%d) raws_must(%d), "
            "freq(%u), slb_size(%u), camsv_pixel_mode(%u)",
            rrv2.img_wbuf_size, rrv2.img_wbuf_num, rrv2.raws, rrv2.raws_must,
            rrv2.freq, rrv2.slb_size, rrv2.camsv_pixel_mode);
  }

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
getKernelWorkingBufferReadyCount()
-> int32_t {
  MY_LOGD("+");
  const auto& vpPipestream = mpPipeMgr->getRAWPipeStreams();
  int count = 0;

  for (const auto vPipestream : vpPipestream) {
    if (vPipestream->getKernelWorkingBufferSize() > 0)
      count++;
  }
  MY_LOGD("-");
  return count;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
triggerKernelWorkingBuffer(
    const SensorId_T sensorId,
    const uint32_t bufferSize
) -> int32_t {
  MY_LOGD("+");
  auto halSensorList = IHalSensorList::get();
  auto sensorDevIdx = halSensorList->querySensorDevIdx(sensorId);
  auto drvSensorId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);

  auto err = mpPipeMgr->allocateKernelWorkingBufferBySensor(
      drvSensorId, static_cast<uint64_t>(bufferSize));
  if (err != EPipeMgr::NO_ERROR && err != EPipeMgr::NO_OPERATION) {
    CAM_ULOGM_ASSERT(false, "trigger working buffer failed !");
  }

  mpPipeMgr->dumpKernelWorkingBuffers();

  MY_LOGD("-");
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
freeKernelWorkingBuffer(
    const uint32_t sensorId
) -> int32_t {
  MY_LOGD("+");
  auto halSensorList = IHalSensorList::get();
  auto sensorDevIdx = halSensorList->querySensorDevIdx(sensorId);
  auto drvSensorId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);

  auto err = mpPipeMgr->freeKernelWorkingBufferBySensor(drvSensorId);
  if (err != EPipeMgr::NO_ERROR && err != EPipeMgr::NO_OPERATION) {
    CAM_ULOGM_ASSERT(false, "free working buffer failed !");
  }

  MY_LOGD("-");
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
getCurrentP1Params(
    const uint64_t userId,
    SensorMap<std::shared_ptr<const P1ConfigureParams>>& p1ConfigParamsMap
) -> int32_t {
  std::shared_lock<std::shared_mutex> _rLock(mP1CfgParamLock);

  if (mUserP1ConfigParamsMap.count(userId) == 0) {
    MY_LOGE("userId(%" PRIu64 ") not exist !!", userId);
    return -1;
  }

  if (!mUserP1ConfigParamsMap.at(userId)) {
    MY_LOGE("userId(%" PRIu64 ") setting is null !!", userId);
    return -1;
  }

  const auto pSensorMap = mUserP1ConfigParamsMap.at(userId);
  for (const auto& [sensorId, pP1Param] : *pSensorMap) {
    if (pP1Param) {
      p1ConfigParamsMap.emplace(sensorId, pP1Param);
    } else {
      MY_LOGW("sensorId(%d) exist but setting null !!", sensorId);
    }
  }

  std::stringstream str;
  APPEND_LOGD(str, "userId(", userId, ") online sensor list: ");
  for (const auto& [sensorId, p1param] : p1ConfigParamsMap) {
    APPEND_LOGD(str, sensorId, " ");
  }
  MY_LOGD("%s", str.str().c_str());

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
getCurrentP1Params(
    const uint64_t userId,
    const SensorId_T sensorId)
-> std::shared_ptr<const P1ConfigureParams> {
  std::shared_lock<std::shared_mutex> _rLock(mP1CfgParamLock);

  CAM_ULOGM_ASSERT(mUserP1ConfigParamsMap.count(userId),
      "userId(%" PRIu64 ") not found !", userId);
  CAM_ULOGM_ASSERT(mUserP1ConfigParamsMap.at(userId),
      "userId(%" PRIu64 ") should not be null !", userId);

  // May empty if raw switch case.
  // EX: (0, 2) -> (0, 3), sensor 2 will be empty.
  if (mUserP1ConfigParamsMap.at(userId)->count(sensorId) == 0) {
    MY_LOGD("userId(%" PRIu64 ") sensorId(%d) not found !", userId, sensorId);
    return nullptr;
  }

  return mUserP1ConfigParamsMap.at(userId)->at(sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
getCurrentV2w(
    const uint64_t userId,
    const SensorId_T sensorId,
    std::shared_ptr<V2Wrap>& pV2w)
-> uint32_t {
  auto getRawInfoFromV2 = [](pipemgr::isp7::RawResourceV2 rrv2) {
    auto pInternalCamsysConfigParams =
        std::make_shared<InternalCamsysConfigParams>(
            InternalCamsysConfigParams {
                .raws = rrv2.raws,
                .raws_must = rrv2.raws_must,
                .bin = P1DrvInfoHelper::revertBinToCoordinatorBin(
                           static_cast<pipemgr::isp7::BinSwitch>(rrv2.bin)),
                .hw_mode = static_cast<HardwareMode>(rrv2.hw_mode),
                .slb_size = rrv2.slb_size });

    auto pV2w = std::make_shared<V2Wrap>();
    pV2w->pInternalParams = pInternalCamsysConfigParams;

    return pV2w;
  };  // end of getRawInfoFromV2

  auto getFeatureParamFromV2 = [](pipemgr::isp7::RawResourceV2 rrv2) {
    std::shared_ptr<CamsysConfigParams> p =
        std::make_shared<CamsysConfigParams>();

    switch (rrv2.scen.id) {
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_NORMAL:
        p->featureId = CamsysConfigParams::NORMAL;
        break;
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_MSTREAM:
        p->featureId = CamsysConfigParams::MSTREAM;
        break;
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_SMVR:
        p->featureId = CamsysConfigParams::SMVR;
        break;
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_ODT_NORMAL:
        p->featureId = CamsysConfigParams::NORMAL_ODT;
        break;
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_ODT_MSTREAM:
        p->featureId = CamsysConfigParams::MSTREAM_ODT;
        break;
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_M2M_NORMAL:
        p->featureId = CamsysConfigParams::M2M_NORMAL;
        break;
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_TIMESHARE:
        p->featureId = CamsysConfigParams::TIMESHARE;
        break;
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_CAMSV_RGBW:
        p->featureId = CamsysConfigParams::CAMSV_RGBW;
        break;
      case pipemgr::isp7::MWFormat::MTK_CAM_SCEN_EXT_ISP:
        p->featureId = CamsysConfigParams::EXT_ISP;
        break;
      default:
        p->featureId = CamsysConfigParams::NORMAL;
        break;
    }

    if (p->featureId == CamsysConfigParams::NORMAL ||
        p->featureId == CamsysConfigParams::NORMAL_ODT) {
      auto &rrv2_normal = rrv2.scen.scen.normal;
      CamsysConfigParams::Normal normal = {
        .max_exp_num = static_cast<int32_t>(rrv2_normal.max_exp_num),
        .exp_num = static_cast<int32_t>(rrv2_normal.exp_num),
        .w_ch_support = static_cast<bool>(rrv2_normal.w_chn_supported),
        .w_ch_enable = static_cast<bool>(rrv2_normal.w_chn_enabled),
        .mem_saving = static_cast<bool>(rrv2_normal.mem_saving),
      };
      //
      auto exp_order = rrv2_normal.exp_order;
      if (exp_order == pipemgr::isp7::MWFormat::MTK_CAM_EXP_SE_LE) {
        normal.exp_order = CamsysConfigParams::Normal::SE_LE;
      } else if (exp_order == pipemgr::isp7::MWFormat::MTK_CAM_EXP_LE_SE) {
        normal.exp_order = CamsysConfigParams::Normal::LE_SE;
      } else if (exp_order == pipemgr::isp7::MWFormat::MTK_CAM_EXP_SE_ME_LE) {
        normal.exp_order = CamsysConfigParams::Normal::SE_ME_LE;
      } else if (exp_order == pipemgr::isp7::MWFormat::MTK_CAM_EXP_LE_ME_SE) {
        normal.exp_order = CamsysConfigParams::Normal::LE_ME_SE;
      } else {
        normal.exp_order = CamsysConfigParams::Normal::None;
      }
      //
      auto frame_order = rrv2_normal.frame_order;
      if (frame_order == pipemgr::isp7::MWFormat::MTK_CAM_FRAME_BAYER_W) {
        normal.frame_order = CamsysConfigParams::Normal::BAYER_W;
      } else if (frame_order ==
                 pipemgr::isp7::MWFormat::MTK_CAM_FRAME_W_BAYER) {
        normal.frame_order = CamsysConfigParams::Normal::W_BAYER;
      }
      //
      auto stagger_type = rrv2_normal.stagger_type;
      if (stagger_type == pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_NONE) {
        normal.stagger_type = CamsysConfigParams::Normal::Stagger_None;
      } else if (stagger_type ==
                 pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_NORMAL) {
        normal.stagger_type = CamsysConfigParams::Normal::Stagger_Normal;
      } else if (stagger_type ==
                 pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_DCG_SENSOR_MERGE) {
        normal.stagger_type =
            CamsysConfigParams::Normal::Stagger_DcgSensorMerge;
      } else if (stagger_type ==
                 pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_DCG_AP_MERGE) {
        normal.stagger_type = CamsysConfigParams::Normal::Stagger_DcgApMerge;
      } else if (stagger_type ==
                 pipemgr::isp7::MWFormat::MTK_CAM_STAGGER_LBMF) {
        normal.stagger_type = CamsysConfigParams::Normal::Stagger_Lbmf;
      }
      p->feature = normal;
    } else if (p->featureId == CamsysConfigParams::MSTREAM ||
               p->featureId == CamsysConfigParams::MSTREAM_ODT) {
      CamsysConfigParams::Mstream mstream = {
        .mem_saving = static_cast<bool>(rrv2.scen.scen.mstream.mem_saving),
      };
      auto &rrv2_mstream = rrv2.scen.scen.mstream;
      auto exp_order = rrv2_mstream.type;
      if (exp_order == pipemgr::isp7::MWFormat::MTK_CAM_MSTREAM_NE_SE) {
        mstream.exp_order = CamsysConfigParams::Mstream::NE_SE;
      } else if (exp_order == pipemgr::isp7::MWFormat::MTK_CAM_MSTREAM_SE_NE) {
        mstream.exp_order = CamsysConfigParams::Mstream::SE_NE;
      } else {
        mstream.exp_order = CamsysConfigParams::Mstream::None;
      }
      p->feature = mstream;
    } else if (p->featureId == CamsysConfigParams::SMVR) {
      CamsysConfigParams::Smvr smvr = {
        .subsample = rrv2.scen.scen.smvr.subsample_num,
      };
      smvr.scenario = (rrv2.scen.scen.smvr.output_first_frame_only == true) ?
                         CamsysConfigParams::Smvr::PREVIEW :
                         CamsysConfigParams::Smvr::RECORD;
      p->feature = smvr;
    } else if (p->featureId == CamsysConfigParams::EXT_ISP) {
      auto &rrv2_extisp = rrv2.scen.scen.extisp;
      CamsysConfigParams::ExtIsp expIsp;
      if (rrv2_extisp.type == pipemgr::isp7::MWFormat::MTK_CAM_EXTISP_CUS_1) {
        expIsp.scenario = CamsysConfigParams::ExtIsp::EXTISP_CUS_1;
      } else if (rrv2_extisp.type ==
                 pipemgr::isp7::MWFormat::MTK_CAM_EXTISP_CUS_2) {
        expIsp.scenario = CamsysConfigParams::ExtIsp::EXTISP_CUS_2;
      } else if (rrv2_extisp.type ==
                 pipemgr::isp7::MWFormat::MTK_CAM_EXTISP_CUS_3) {
        expIsp.scenario = CamsysConfigParams::ExtIsp::EXTISP_CUS_3;
      }
      p->feature = expIsp;
    }

    // p->bin__MW = P1DrvInfoHelper::revertBinToCoordinatorBin(
    //                  static_cast<pipemgr::isp7::BinSwitch>(rrv2.bin));
    // p->hw_mode = static_cast<HardwareMode>(rrv2.hw_mode);

    return p;
  };  // end of getFeatureParamFromV2

  auto pCamsysdeploy = mpPipeMgr->getCurrentDeployment();
  auto halSensorList = IHalSensorList::get();
  auto sensorDevIdx = halSensorList->querySensorDevIdx(sensorId);
  auto drvSensorId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);

  std::lock_guard<std::mutex> _lk(mCurrentCamsysDeployLock);
  const std::shared_ptr<const IPipelineDeployment> pPipedeploy =
      mCurrentCamsysDeployment->tryGetPipeline(drvSensorId, CHANNEL_ID_IMG0);

  if (pPipedeploy) {
    auto rrv2 = pPipedeploy->getRawResourceV2();
    //
    pV2w = getRawInfoFromV2(rrv2);
    //
    auto pFeatureParams = getFeatureParamFromV2(rrv2);
    pV2w->pFeatureParams = pFeatureParams;
    pV2w->pInternalParams->bin =
        P1DrvInfoHelper::revertBinToCoordinatorBin(
            static_cast<pipemgr::isp7::BinSwitch>(rrv2.bin));
  } else {
    MY_LOGW("[U:%lu S:%d] get null pipelineDeployment", userId, sensorId);
  }

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
getCurrentSensorMode(
    const uint64_t userId,
    const SensorId_T sensorId
) -> uint32_t {
  std::shared_lock<std::shared_mutex> _rLock(mP1CfgParamLock);
  if (mUserP1ConfigParamsMap.count(userId) == 0 ||
      !mUserP1ConfigParamsMap.at(userId) ||
      mUserP1ConfigParamsMap.at(userId)->count(sensorId) == 0 ||
      !mUserP1ConfigParamsMap.at(userId)->at(sensorId) ||
      !mUserP1ConfigParamsMap.at(userId)->at(sensorId)->sensorSetting) {
    MY_LOGE("userId(%" PRIu64 ") sensorId(%d) query fail!!!", userId, sensorId);
    return SCENARIO_NONE;
  }

  return mUserP1ConfigParamsMap.at(userId)->at(sensorId)->
           sensorSetting->scenario;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
setupCamsysDeployment(
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap,
    SensorMap<bool> const& needKeepMap,
    SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
    SensorMap<bool> const& needConfigSensorMap,
    const SensorMap<std::shared_ptr<const V2Wrap>> &v2wMap,
    const SensorMap<uint32_t>& workingBufferMap,
    const std::shared_ptr<const ICamsysDeployment> &pPreviousCamsysDeployment,
    const CamsysDeploymentType deploymentType,
    std::shared_ptr<ICamsysDeployment> &pCamsysDeployment
) -> int32_t {
  return setupCamsysDeployment(p1ConfigParamsMap, needKeepMap, privateNodeInfos,
      needConfigSensorMap, v2wMap, workingBufferMap,
      SensorMap<DynamicMetaWrap>(), pPreviousCamsysDeployment,
      deploymentType, pCamsysDeployment);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
setupCamsysDeployment(
    SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
        p1ConfigParamsMap,
    SensorMap<bool> const& needKeepMap,
    SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
    SensorMap<bool> const& needConfigSensorMap,
    const SensorMap<std::shared_ptr<const V2Wrap>> &v2wMap,
    const SensorMap<uint32_t>& workingBufferMap,
    SensorMap<DynamicMetaWrap> const& dynamicMetaWrapMap,
    const std::shared_ptr<const ICamsysDeployment> &pPreviousCamsysDeployment,
    const CamsysDeploymentType deploymentType,
    std::shared_ptr<ICamsysDeployment> &pCamsysDeployment
) -> int32_t {
  SensorMap<ChannelMap<PipelineDeploymentBuilder::BuildParam>> buildParams;

  std::ostringstream setupMsg;
  // parsing p1ConfigParamsMap for public(user) setting
  for (const auto& [sensorId, p1param] : p1ConfigParamsMap) {
    std::shared_ptr<NodeInfoVec_T> nodes = std::make_shared<NodeInfoVec_T>();

    auto& buildparam = buildParams[sensorId][CHANNEL_ID_IMG0];
    const auto &vStreamInfoList = p1param->vStreamInfoList;
    for (const auto& [nodeId, stream] : vStreamInfoList) {
      auto driverNodeId = mapStreamPort(nodeId);
      if (driverNodeId == pipemgr::isp7::NODE_ID_UNKNOWN)
        continue;
      APPEND_LOGD(setupMsg, "(", sensorId, ", ", CHANNEL_ID_IMG0);
      APPEND_LOGD(setupMsg, ", ", std::hex, "0x", nodeId);
      APPEND_LOGD(setupMsg, ", ", std::dec, driverNodeId, ") ");

      nodes->emplace_back(std::make_shared<NodeInfo>());
      auto &node = nodes->back();
      //
      node->size      = stream->size;
      node->format    = stream->format;
      node->stride    = stream->stride;
      node->rawFormat = stream->rawType;
      node->drvNodeId = driverNodeId;
      node->bufNum = stream->bufNum;
    }

    buildparam.sensorInfo     = p1param->sensorSetting;
    if (!buildparam.sensorInfo && p1param->sourceSensorId != -1) {
      // assign source sensor ID's sensor setting
      std::shared_ptr<SensorInfo> pSource = std::make_shared<SensorInfo>();
      pSource->sensorId = p1param->sourceSensorId;
      pSource->scenario = p1param->sourceSensorMode;
      MY_LOGD("set source id(%d) scenario(%d) to sourceSensorInfo",
               pSource->sensorId, pSource->scenario);
      buildparam.sourceSensorInfo = pSource;
    }

    if (v2wMap.count(sensorId)) {
      buildparam.pV2w = v2wMap.at(sensorId);
    }

    buildparam.nodes          = nodes;
    buildparam.bIsKeep        = needKeepMap.at(sensorId);
    if (needConfigSensorMap.count(sensorId)) {
      buildparam.bNeedConfigureSensor = needConfigSensorMap.at(sensorId);
    } else {
      buildparam.bNeedConfigureSensor = false;
      MY_LOGE("sensorId(%d) not in needConfigSensorMap, set false !", sensorId);
    }
    buildparam.rawInputType  = p1param->rawInputType;
    if (workingBufferMap.count(sensorId)) {
      buildparam.bufferSize = workingBufferMap.at(sensorId);
    } else {
      buildparam.bufferSize = 0;
      MY_LOGW("sensorId(%d) not in workingBufferMap, set 0 !", sensorId);
    }
  }
  MY_LOGD("add to buildparam (S, C, publicNode, drvNodeId): %s",
      setupMsg.str().c_str());

  // parsing privateNodeInfos for private setting
  for (const auto& [sensorId, channelMap] : privateNodeInfos) {
    if (p1ConfigParamsMap.count(sensorId) == 0) {
      MY_LOGW("sensorId(%d) not in p1param, skip building private nodes",
              sensorId);
      continue;
    }

    const auto& p1param = p1ConfigParamsMap.at(sensorId);

    for (const auto& [channelId, nodeInfos] : channelMap) {
      auto& buildparam = buildParams[sensorId][channelId];
      buildparam.sensorInfo = p1param->sensorSetting;

      if (nodeInfos != nullptr) {
        // append private nodes
        if (!buildparam.nodes) {
          buildparam.nodes = std::make_shared<NodeInfoVec_T>();
        }
        (*buildparam.nodes).insert(
          (*buildparam.nodes).end(), (*nodeInfos).begin(), (*nodeInfos).end());
      }

      if (v2wMap.count(sensorId)) {
        buildparam.pV2w = v2wMap.at(sensorId);
      }

      buildparam.bIsKeep        = needKeepMap.at(sensorId);
      if (needConfigSensorMap.count(sensorId)) {
        buildparam.bNeedConfigureSensor = needConfigSensorMap.at(sensorId);
      } else {
        buildparam.bNeedConfigureSensor = false;
      }
      buildparam.rawInputType  = p1param->rawInputType;
      // TODO(MTK): use pointer
      buildparam.dynamicMetaParams =
          dynamicMetaWrapMap.count(sensorId) ? dynamicMetaWrapMap.at(sensorId) :
              dynamicMetaWrapMap.count(p1param->sourceSensorId) ?
                  dynamicMetaWrapMap.at(p1param->sourceSensorId) :
                      DynamicMetaWrap();
    }
  }

  // check if raw is duplicate
  if (isLOGDEnable && (deploymentType ==
                       CamsysDeploymentType::CONFIGURE_CAMSYS)) {
    // <raw, sensor>
    std::unordered_map<uint8_t, uint32_t> rawSensorMap;
    for (const auto& [sensorId, channelMap] : buildParams) {
      const auto channelId = channelMap.begin()->first;
      const auto& buildParam = channelMap.begin()->second;

      if (buildParam.pV2w) {
        CAM_ULOGM_ASSERT(
          !(!!(buildParam.pV2w->pFeatureParams) ^
            !!(buildParam.pV2w->pInternalParams)),
          "pFeatureParams(%d) pInternalParams(%d)"
          " should be existed or empty at the same time !",
          !!(buildParam.pV2w->pFeatureParams),
          !!(buildParam.pV2w->pInternalParams));
      }

      if (buildParam.pV2w && buildParam.pV2w->pInternalParams) {
        CAM_ULOGM_ASSERT(buildParam.pV2w->pInternalParams->raws_must != 0,
            "[S:%d C:%d] raws_must is 0 !", sensorId, channelId);
      }
      if (buildParam.pV2w && buildParam.pV2w->pFeatureParams) {
        const auto& pV2w = buildParam.pV2w;
        if (pV2w->pFeatureParams->featureId == CamsysConfigParams::NORMAL ||
            pV2w->pFeatureParams->featureId == CamsysConfigParams::NORMAL_ODT) {
          const auto &normal = std::get<CamsysConfigParams::Normal>(
              pV2w->pFeatureParams->feature);
          CAM_ULOGM_ASSERT(normal.max_exp_num != 0,
              "[S:%d C:%d] max_exp_num is 0", sensorId, channelId);
          CAM_ULOGM_ASSERT(normal.exp_num != 0,
              "[S:%d C:%d] exp_num is 0", sensorId, channelId);
        }
      }
    }

    uint8_t rawOr = 0;
    for (const auto& [sensorId, channelMap] : buildParams) {
      const auto& buildParam = channelMap.begin()->second;
      if (buildParam.pV2w && buildParam.pV2w->pInternalParams) {
        const auto& raw = buildParam.pV2w->pInternalParams->raws_must;
        CAM_ULOGM_ASSERT((raw) != 0, "[S:%d] raw_must is 0", sensorId);
        CAM_ULOGM_ASSERT((rawOr & raw) == 0,
            "before builder: raw(%d) re-used on S(%d)", raw, sensorId);
        rawOr |= raw;
      }
    }
  }

  CamsysDeploymentBuilder builder(mLogLevel, deploymentType);
  auto err = builder.build(buildParams, pPreviousCamsysDeployment,
                           pCamsysDeployment);

  // check if raw is duplicate after build CamsysDeploymentBuilder
  // if (isLOGDEnable && (deploymentType ==
  //                      CamsysDeploymentType::CONFIGURE_CAMSYS)) {
  //   uint8_t rawOr = 0;
  //   for (const auto& [sensorId, channelMap] : buildParams) {
  //     const auto& channelId = channelMap.begin()->first;
  //     const auto& buildParam = channelMap.begin()->second;

  //     auto halSensorList = IHalSensorList::get();
  //     const auto sensorDevIdx = halSensorList->querySensorDevIdx(sensorId);
  //     const auto drvSensorId = IMGSENSOR_SENSOR_IDX_MAP(sensorDevIdx);
  //     const auto&& pPipeline = pCamsysDeployment->getPipeline(drvSensorId,
  //                                                             channelId);
  //     const auto&& rrv2 = pPipeline->getRawResourceV2();

  //     const auto& raw = rrv2.raws_must;
  //     CAM_ULOGM_ASSERT((raw) != 0, "[S:%d S_DRV:%d C:%d] raw_must is 0",
  //                      sensorId, drvSensorId, channelId);
  //     CAM_ULOGM_ASSERT((rawOr & raw) == 0,
  //         "after builder: raw(%d) re-used on S(%d)", raw, sensorId);
  //     rawOr |= raw;
  //   }
  // }

  return err;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
configSensor(
    const int64_t userId,
    const SensorId_T sensorId,
    std::shared_ptr<camcoordinator::SensorInfo> pSensorInfo,
    SensorMap<std::vector<ChannelId_T>> channelListMap
) -> int32_t {
  int32_t ret = 0;

  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pPipeMgr fail");
  }
  const auto& pDeployBuilder = mpPipeMgr->getDeploymentBuilder();
  if (pDeployBuilder == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pDeployBuilder fail.");
  }

  // New p1param will trigger non-keep, and no need to worry about config camsys
  // stage.
  auto p1param = std::make_shared<P1ConfigureParams>();
  p1param->sensorSetting = (pSensorInfo == nullptr) ?
      pSensorInfo : std::make_shared<SensorInfo>(*pSensorInfo);
  if (queryIsKeep(userId, sensorId, nullptr, p1param)) {
    MY_LOGD("[U:%lu S:%d] skip configSensor", userId, sensorId);
    return 0;
  }

  std::lock_guard<std::mutex> _lk(mFlowAtomicLock);
  SensorMap<bool> needKeepMap;
  SensorMap<std::shared_ptr<const P1ConfigureParams>> combinedCurrent;
  {
    std::unique_lock<std::shared_mutex> _wLock(mP1CfgParamLock);
    combinedCurrent = combineOtherCurrentParams(userId, sensorId, p1param,
                                                nullptr, needKeepMap);
    // set to current user
    auto pMap = std::make_shared<
      SensorMap<std::shared_ptr<const P1ConfigureParams>>>();
    for (auto&& [sensorId, _p1ConfigParams] : combinedCurrent) {
      pMap->emplace(sensorId, _p1ConfigParams);
    }
    mUserP1ConfigParamsMap[userId] = pMap;
  }
  const auto& combinedOtherUser = combineOtherUserParams(userId,
                                                         combinedCurrent,
                                                         needKeepMap);

  SensorMap<ChannelNodeInfosMap_T> privateNodes;
  SensorMap<bool> configSensorMap;
  configSensorMap[sensorId] = true;

  for (const auto& [sensorId, channelIds] : channelListMap) {
    ChannelNodeInfosMap_T channelList;
    for (const auto& channelId : channelIds) {
      channelList.emplace(channelId, nullptr);
    }
    privateNodes.emplace(sensorId, channelList);
  }

  auto&& pCamsysDeployment_Config = pDeployBuilder->createCamsysDeployment();
  {
    std::lock_guard<std::mutex> _lk(mCurrentCamsysDeployLock);
    if (setupCamsysDeployment(combinedOtherUser, needKeepMap,
                              privateNodes, configSensorMap,
                              SensorMap<std::shared_ptr<const V2Wrap>>(),
                              SensorMap<uint32_t>() /*working buffer*/,
                              mCurrentCamsysDeployment,
                              CamsysDeploymentType::CONFIGURE_SENSOR,
                              pCamsysDeployment_Config) != 0) {
      MY_LOGE("setupCamsysDeployment error !");
      return -1;
    }
    mCurrentCamsysDeployment = pCamsysDeployment_Config;
  }

  ret = applyCamsysDeployment(sensorId, pCamsysDeployment_Config);
  return ret;
}
/******************************************************************************
 * call by raw switch
 ******************************************************************************/
auto
CamsysManager::
createCamsysDeployment(
    const int64_t userId,
    const SensorMap<std::shared_ptr<const P1ConfigureParams>>&
        p1ConfigParamsMap,
    SensorMap<ChannelNodeInfosMap_T> &privateNodeSuperSet,
    SensorMap<std::shared_ptr<const V2Wrap>> const& v2wMap,
    const SensorMap<uint32_t>& workingBufferMap)
-> std::shared_ptr<ICamsysDeployment>{
  if (p1ConfigParamsMap.size() == 0) {
    MY_LOGE("No p1 configParam !");
    return nullptr;
  }

  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pPipeMgr fail");
  }
  const auto& pDeployBuilder = mpPipeMgr->getDeploymentBuilder();
  if (pDeployBuilder == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pDeployBuilder fail.");
  }

  //
  SensorMap<bool> needKeepMap;
  for (const auto& [sensorId, p1Param] : p1ConfigParamsMap) {
    needKeepMap.emplace(sensorId, false);
  }
  setupKeep(userId, v2wMap, p1ConfigParamsMap, needKeepMap);

  // set to current user
  {
    std::unique_lock<std::shared_mutex> _wLock(mP1CfgParamLock);
    auto pMap = std::make_shared<
      SensorMap<std::shared_ptr<const P1ConfigureParams>>>();
    for (auto&& [_userId, _p1ConfigParams] : p1ConfigParamsMap) {
      pMap->emplace(_userId, _p1ConfigParams);
    }
    mUserP1ConfigParamsMap[userId] = pMap;
  }
  const auto& combinedOtherUser = combineOtherUserParams(userId,
                                                         p1ConfigParamsMap,
                                                         needKeepMap);

  // set all deployment "no need config sensor"
  SensorMap<bool> configSensorMap;
  for (auto const& [sensorId, p1ConfigParam] : combinedOtherUser) {
    configSensorMap[sensorId] = false;
  }

  auto&& pCamsysDeployment_Config = pDeployBuilder->createCamsysDeployment();
  {
    std::lock_guard<std::mutex> _lk(mCurrentCamsysDeployLock);
    if (setupCamsysDeployment(
          combinedOtherUser, needKeepMap, privateNodeSuperSet,
          configSensorMap, v2wMap, workingBufferMap, mCurrentCamsysDeployment,
          CamsysDeploymentType::CONFIGURE_CAMSYS,
          pCamsysDeployment_Config) != 0) {
      MY_LOGE("setupCamsysDeployment error !");
      return nullptr;
    }
    mCurrentCamsysDeployment = pCamsysDeployment_Config;
  }

  // verify camsys deployment only in debug mode
  if (isLOGDEnable) {
    TryBuildResult tryBuildResult;
    auto&& pCamsysDeployment_Suggest = pDeployBuilder->createCamsysDeployment();
    auto errMap = mpPipeMgr->tryBuild(pCamsysDeployment_Config,
                                      pCamsysDeployment_Suggest);

    initTryBuildResult(combinedOtherUser, privateNodeSuperSet, tryBuildResult);
    TryBuildCamsysState_T res = parseTryBuildResult(
        errMap, pCamsysDeployment_Config, pCamsysDeployment_Suggest,
        tryBuildResult);
  }

  ////////// TODO
  // if (res != 0) {
  //   // CAM_ULOGM_ASSERT(false, "trybuild failed before config !!!!!!");
  //   MY_LOGE("trybuild failed before config !!!!!! "
  //           "please check the suggestion !!!!!!");
  // }

  return pCamsysDeployment_Config;
}
/******************************************************************************
 * call by non-lagging
 ******************************************************************************/
auto
CamsysManager::
configureCamsysDeployment(
    const int64_t userId,
    const SensorMap<std::shared_ptr<const P1ConfigureParams>>&
        p1ConfigParamsMap,
    SensorMap<ChannelNodeInfosMap_T> &privateNodeSuperSet,
    SensorMap<std::shared_ptr<const V2Wrap>> const& v2wMap,
    const SensorMap<uint32_t>& workingBufferMap)
-> int32_t {
  auto pCamsysDeployment = createCamsysDeployment(
    userId, p1ConfigParamsMap, privateNodeSuperSet, v2wMap, workingBufferMap);

  return applyCamsysDeployment(userId, pCamsysDeployment);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
applyCamsysDeployment(
    const int64_t userId,
    std::shared_ptr<ICamsysDeployment> const pCamsysDeployment)
-> int32_t {
  std::unique_ptr<pipemgr::isp7::IRequestLicense> pLicense;

  if (mpPipeMgr == nullptr) {
    MY_LOGE("mpPipeMgr is nullptr");
    return -1;
  }

  pLicense = mpPipeMgr->acquire();
  if (pLicense == nullptr) {
    MY_LOGE("license is nullptr");
    return -1;
  }

  mpPipeMgr->configure(pCamsysDeployment, pLicense);
  mpPipeMgr->release(std::move(pLicense));

  return 0;
}
/******************************************************************************
 * call by re-config for single sensor's deployment and keep others.
 ******************************************************************************/
auto
CamsysManager::
combineAndKeepOthers(
    const int64_t userId,
    const SensorId_T sensorId,
    const std::shared_ptr<const P1ConfigureParams>& p1param,
    SensorMap<ChannelNodeInfosMap_T> &privateNodeSuperSet,
    const std::shared_ptr<const V2Wrap> pV2w,
    const SensorMap<uint32_t>& workingBufferMap)
-> std::shared_ptr<ICamsysDeployment>{
  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pPipeMgr fail");
  }
  const auto& pDeployBuilder = mpPipeMgr->getDeploymentBuilder();
  if (pDeployBuilder == nullptr) {
    CAM_ULOGM_ASSERT(false, "get pDeployBuilder fail.");
  }
  SensorMap<bool> needKeepMap;
  SensorMap<std::shared_ptr<const P1ConfigureParams>> combinedCurrent;
  {
    std::unique_lock<std::shared_mutex> _wLock(mP1CfgParamLock);
    combinedCurrent = combineOtherCurrentParams(userId, sensorId, p1param,
                                                pV2w, needKeepMap);
    // set to current user
    auto pMap = std::make_shared<
      SensorMap<std::shared_ptr<const P1ConfigureParams>>>();
    for (auto&& [sensorId, _p1ConfigParams] : combinedCurrent) {
      pMap->emplace(sensorId, _p1ConfigParams);
    }
    mUserP1ConfigParamsMap[userId] = pMap;
  }
  const auto& combinedOtherUser = combineOtherUserParams(userId,
                                                         combinedCurrent,
                                                         needKeepMap);

  // set all deployment "no need config sensor"
  SensorMap<bool> configSensorMap;
  for (auto const& [sensorId, p1ConfigParam] : combinedOtherUser) {
    configSensorMap[sensorId] = false;
  }

  auto&& pCamsysDeployment_Config = pDeployBuilder->createCamsysDeployment();
  SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
  v2wMap.emplace(sensorId, pV2w);


  {
    std::lock_guard<std::mutex> _lk(mCurrentCamsysDeployLock);
    if (setupCamsysDeployment(
            combinedOtherUser, needKeepMap, privateNodeSuperSet,
            configSensorMap, v2wMap, workingBufferMap, mCurrentCamsysDeployment,
            CamsysDeploymentType::CONFIGURE_CAMSYS,
            pCamsysDeployment_Config) != 0) {
      MY_LOGE("setupCamsysDeployment error !");
      return nullptr;
    }
    mCurrentCamsysDeployment = pCamsysDeployment_Config;
  }

  // verify camsys deployment only in debug mode
  if (isLOGDEnable) {
    TryBuildResult tryBuildResult;
    auto&& pCamsysDeployment_Suggest = pDeployBuilder->createCamsysDeployment();
    auto errMap = mpPipeMgr->tryBuild(pCamsysDeployment_Config,
                                      pCamsysDeployment_Suggest);

    initTryBuildResult(combinedOtherUser, privateNodeSuperSet, tryBuildResult);
    TryBuildCamsysState_T res = parseTryBuildResult(
        errMap, pCamsysDeployment_Config, pCamsysDeployment_Suggest,
        tryBuildResult);
  }

  // // TODO
  // if (res != 0) {
  //   // CAM_ULOGM_ASSERT(false, "trybuild failed before config !!!!!!");
  //   MY_LOGE("trybuild failed before config !!!!!! "
  //           "please check the suggestion !!!!!!");
  // }

  return pCamsysDeployment_Config;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
combineOtherCurrentParams(
    const uint64_t currentUserId,
    const SensorId_T currentSensorId,
    const std::shared_ptr<const P1ConfigureParams>& p1param,
    const std::shared_ptr<const V2Wrap> pV2w,
    SensorMap<bool>& needKeepMap)
-> SensorMap<std::shared_ptr<const P1ConfigureParams>> {
  SensorMap<std::shared_ptr<const P1ConfigureParams>> result;
  // whether to need to config have been queried by its user
  // so flow to here must to do config
  needKeepMap[currentSensorId] = false;

  result[currentSensorId] = p1param;

  // combine current others if exist
  // mUserP1ConfigParamsMap is protect by its user
  if (mUserP1ConfigParamsMap.count(currentUserId) &&
      mUserP1ConfigParamsMap.at(currentUserId) != nullptr) {
    const auto &currentMap = mUserP1ConfigParamsMap.at(currentUserId);
    for (const auto& [__sensorId, p1Param] : *currentMap) {
      if (__sensorId == currentSensorId ||
          p1Param == nullptr) {
        continue;
      } else {
        result[__sensorId] = p1Param;
        needKeepMap[__sensorId] = true;
      }
    }
  }

  return result;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamsysManager::
combineOtherUserParams(
    const uint64_t currentUserId,
    const SensorMap<std::shared_ptr<const P1ConfigureParams>>& map,
    SensorMap<bool>& needKeepMap
) -> SensorMap<std::shared_ptr<const P1ConfigureParams>> {
  auto outMap = map;
  std::shared_lock<std::shared_mutex> _rLock(mP1CfgParamLock);
  for (auto&& [_userId, _p1ParamsMap] : mUserP1ConfigParamsMap) {
    if (currentUserId == _userId) {
      // we only combine other users, skip it.
      continue;
    }

    if (_p1ParamsMap == nullptr) {
      continue;
    }

    for (auto&& [sensorId, p1Param] : *_p1ParamsMap) {
      // pipemgr need to keep previous user setting
      needKeepMap[sensorId] = true;
      MY_LOGD("[U:%lu] add other (U:%lu S:%d) param", currentUserId, _userId,
          sensorId);
      outMap[sensorId] = p1Param;
    }
  }

  return outMap;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
