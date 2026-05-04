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

#define LOG_TAG "MtkCam/CamCoordinatorAgent_NoCamsys"
//
#include "hw/camsys/cam_coordinator/CamCoordinatorAgent_NoCamsys.h"
//
#include <deque>
#include <memory>
#include <queue>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>
#include <string>
#include <algorithm>
//
#include "mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
//
#include "P1DrvInfoHelper.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/SensorInfoHelper.h"
#include "mtkcam-core/hw/camsys/dma_map/private_dma.h"
#include "hw/camsys/cam_deliver/ReqCfgJob.h"
#include "hw/camsys/cam_deliver/CamDeliver.h"
#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);
using NSCam::camsys::pipemgr::isp7::IRequestLicense;
using NSCam::camsys::pipemgr::isp7::NO_SENSOR;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...)  \
      CAM_ULOGMV("[%s][U:%lu] " fmt, __FUNCTION__, mGroupId, ##arg)
#define MY_LOGD(fmt, arg...)  \
      CAM_ULOGMD("[%s][U:%lu] " fmt, __FUNCTION__, mGroupId, ##arg)
#define MY_LOGI(fmt, arg...)  \
      CAM_ULOGMI("[%s][U:%lu] " fmt, __FUNCTION__, mGroupId, ##arg)
#define MY_LOGW(fmt, arg...)  \
      CAM_ULOGMW("[%s][U:%lu] " fmt, __FUNCTION__, mGroupId, ##arg)
#define MY_LOGE(fmt, arg...)  \
      CAM_ULOGME("[%s][U:%lu] " fmt, __FUNCTION__, mGroupId, ##arg)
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
CamCoordinatorAgent_NoCamsys::CamCoordinatorAgent_NoCamsys(
    AgentParams const& params,
    uint64_t const groupId,
    const int32_t logLevel)
    : mGroupId(groupId),
      mPrivateNodeHelper(logLevel),
      mP1ParamManager(logLevel) {
  mLogLevel = logLevel;

  // To test StreamOffKick flow
  mStreamOffKick = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p1.suspendKick", 0);
  MY_LOGD("StreamOffKick(%d)", mStreamOffKick);

  auto &pSyncHelperParams = params.pSyncHelperParams;
  // if enable sync, create SyncHelper
  if (pSyncHelperParams && pSyncHelperParams->enableSync) {
    mpSyncHelper = ISyncHelper::createInstance(
        pSyncHelperParams->timestamp,
        pSyncHelperParams->enableCropOverride,
        pSyncHelperParams->phyCameraInfos);
  }

  mpPipeMgr = pipemgr::isp7::IPipeMgr::getInstance();
  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get mpPipeMgr fail");
  }

  mpCamsysMgr = CamsysManager::getInstance();
  if (mpCamsysMgr.get()) {
    mpCamsysMgr->registerUser(groupId);
  }

  std::set<uint32_t> sensorList;
  std::set<uint32_t> nonLaggingSensorList;
  for (auto const& [sensorId, modeMap] : params.p1ParamsContainer) {
    sensorList.insert(sensorId);
    if (params.laggingSensorIds.count(sensorId)) {
      // it's lagging
      mBindingRawStateMap.emplace(sensorId, NO_SETTING);
      mInflightStatusMap.emplace(sensorId, false);
    } else {
      // it's non-lagging
      MY_LOGD("nonLagging sensorId: %d", sensorId);
      mBindingRawStateMap.emplace(sensorId, BINDING);
      nonLaggingSensorList.insert(sensorId);
    }
  }

  mpRawSwitchController = std::make_shared<RawSwitchController>(mLogLevel);

  setConfigureParams(params.p1ParamsContainer,
                     params.defaultModeMap,
                     params.featureParamMap,
                     params.sensorDataMap,
                     params.bNeedReserveRaw,
                     params.pipId,
                     params.dynamicMetaInfo,
                     params.masterId,
                     params.laggingSensorIds,
                     params.exposureBufferNumPair,
                     nullptr);

  MY_LOGI("create agent: group id(%" PRIu64 ")", mGroupId);

  mpFCPool = std::make_shared<FrameContextPool>(mLogLevel);

  bool bExternalIsp = false;
  for (const auto& [sensorId, modeMap] : params.p1ParamsContainer) {
    for (const auto& [mode, pP1Param] : modeMap) {
      if (pP1Param && pP1Param->rawInputType == RawInputType::EXTERNAL_ISP) {
        bExternalIsp = true;
        break;
      }
    }
  }

  mpCamDeliver =
      std::make_shared<CamDeliver>(mpFCPool, bExternalIsp, nonLaggingSensorList,
                                   mLogLevel);
  //
  mpLocalFCPool = std::make_shared<FrameContextPool>(mLogLevel);
}
/******************************************************************************
 *
 ******************************************************************************/
CamCoordinatorAgent_NoCamsys::~CamCoordinatorAgent_NoCamsys() {
  std::lock_guard<std::mutex> _lk(mLock);
  {
    MY_LOGD("+");
    if (mpCamsysMgr.get()) {
      MY_LOGD("unregisterUser");
      mpCamsysMgr->unregisterUser(mGroupId);
    }
    MY_LOGD("-");
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
setConfigureParams(
    const SensorMap<ModeMap<std::shared_ptr<const P1ConfigureParams>>>&
        container,
    const SensorMap<uint32_t> &defaultModeMap,
    const SensorMap<std::shared_ptr<CamsysConfigParams>> &featureParamMap,
    const SensorMap<SensorData> &sensorDataMap,
    const bool bNeedReserveRaw,
    const int32_t pipId,
    const DynamicMetaInfo &dynamicMetaInfo,
    const int32_t masterId,
    const std::set<uint32_t>& laggingSensorIds,
    const std::pair<ExposureBufferType, uint32_t>&
        exposureBufferNumPair,
    const std::shared_ptr<IResourceDecisionClient> pResourceDecisionClient
) -> void {
  std::lock_guard<std::mutex> _lk(mLock);

  // dump
  for (const auto& [sensorId, modeMap] : container) {
    for (const auto& [mode, pP1Param] : modeMap) {
      if (pP1Param) {
        MY_LOGI("sensorId(%d) mode(%d) : %s", sensorId, mode,
          pP1Param->toStr().c_str());
      } else {
        MY_LOGW("sensorId(%d) mode(%d) : nullptr", sensorId, mode);
      }
    }
  }

  // dump dma mapping
  if (isLOGDEnable) {
    std::ostringstream oss;
    std::set<NodeId_T> nodeSet;

    for (const auto& [sensorId, modeMap] : container) {
      for (const auto& [mode, pP1Param] : modeMap) {
        for (const auto& [nodeId, stream] : pP1Param->vStreamInfoList) {
          nodeSet.insert(nodeId);
        }
      }
    }
    for (const auto& nodeId : nodeSet) {
      oss << std::hex << "0x" << nodeId << ":"
          << StringProvider::toString(nodeId) << " ";
    }

    MY_LOGD("mw node mapping : %s", oss.str().c_str());
  }

  for (auto const& [sensorId, modeMap] : container) {
    mSensorConfiguredStatusMap.emplace(sensorId, false);
  }

  bool needSetupSuperset = false;
  bool bHasNoSensor = false;
  for (auto const& [sensorId, modeMap] : container) {
    if (sensorId == NO_SENSOR) {
      bHasNoSensor = true;
    }
  }

  uint32_t rawNum = P1DrvInfoHelper::queryTotalRawNum();

  // default true. Future need can be expanded.
  bool isNeedSetWorkingBuffer = true;
  mP1ParamManager.setupConfigSetting(container, defaultModeMap, featureParamMap,
      sensorDataMap, bNeedReserveRaw, pipId, isNeedSetWorkingBuffer, masterId,
      laggingSensorIds, needSetupSuperset, rawNum, dynamicMetaInfo,
      exposureBufferNumPair, pResourceDecisionClient);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
getSensorPipeProvider()
-> std::shared_ptr<pipemgr::isp7::ISensorPipeProvider> {
  // return sensor pipe provider directly by call IPipeMgr.
  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get mpPipeMgr fail");
  }
  return mpPipeMgr->getSensorPipeProvider();
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
getRawPipeProvider()
-> std::shared_ptr<pipemgr::isp7::IRawPipeProvider> {
  // return sensor pipe provider directly by call IPipeMgr.
  if (mpPipeMgr == nullptr) {
    CAM_ULOGM_ASSERT(false, "get mpPipeMgr fail");
  }
  return mpPipeMgr->getRawPipeProvider();
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
getNonLaggingConfigureParams(
    SensorMap<std::shared_ptr<const P1ConfigureParams>>& out)
-> int32_t {
  auto map = mP1ParamManager.getAllDefaultP1Params();

  const auto&& laggingSensorIds = mP1ParamManager.getLaggingSensorIds();
  for (auto const& [sensorId, p1params] : map) {
    if (laggingSensorIds.find(sensorId) != laggingSensorIds.end()) {
      continue;
    }
    MY_LOGD("collect non-lagging(%d) p1 params", sensorId);
    out.emplace(sensorId, p1params);
    {
      std::unique_lock <std::mutex> _lk(mLock);
      mInflightStatusMap.emplace(sensorId, true);
    }
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
getNonLaggingV2wMap(
  SensorMap<std::shared_ptr<const V2Wrap>>& out)
-> int32_t {
  auto rawsToNum = [&](uint8_t raws) {
    uint32_t num = 0;
    while (raws) {
      raws &= raws - 1;
      num += 1;
    }
    return num;
  };

  auto map = mP1ParamManager.getAllDefaultP1Params();
  const auto&& laggingSensorIds = mP1ParamManager.getLaggingSensorIds();

  for (auto const& [sensorId, p1params] : map) {
    if (laggingSensorIds.find(sensorId) != laggingSensorIds.end()) {
      continue;
    }
    auto pSensorInfo = p1params->sensorSetting;

    MY_LOGD("[S:%d M:%d] collect non-lagging setting",
            sensorId, (pSensorInfo ? pSensorInfo->scenario : SCENARIO_NONE));
    out.emplace(sensorId, nullptr);
  }

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::configNonLaggingP1Drv()
    -> int32_t {
  MY_LOGD("trigger NonLagging +");
  std::unique_lock<std::mutex> _lk(CamsysManager::mConfigLock);
  if (mbNonLaggingConfigured) {
    return 0;
  }

  if (!isAllSensorConfigured()) {
    MY_LOGD("wait all sensors configured +");
    mCV.wait(_lk);
    MY_LOGD("wait all sensors configured -");
    if (mbNonLaggingConfigured) {
      MY_LOGD("Config Done. Bypass.");
      return 0;
    }
  }

  int32_t errorCode = 0;
  if (!mpCamsysMgr.get()) {
    return -1;
  }

  SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
  errorCode = getNonLaggingConfigureParams(p1ConfigParamsMap);
  if (errorCode != 0) {
    return errorCode;
  }

  auto channelIdNodeInfoMap =
      mPrivateNodeHelper.getAllChannelIdNodeInfoMap(-1, -1, p1ConfigParamsMap);
  SensorMap<std::shared_ptr<const V2Wrap>> v2wmap;
  getNonLaggingV2wMap(v2wmap);

  auto workingBufferMap = mP1ParamManager.getKernelWorkingBufferMap();

  errorCode = mpCamsysMgr->configureCamsysDeployment(mGroupId,
    p1ConfigParamsMap, channelIdNodeInfoMap, v2wmap, workingBufferMap);

  mbNonLaggingConfigured = true;

  MY_LOGI("trigger NonLagging - errorCode(%d)", errorCode);
  return errorCode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
configP1Drv(
    int32_t const& sensorId,
    uint32_t const frameNo,
    IMetadata const& halMetadata)
-> int32_t {
  MY_LOGD("[S:%d F:%d] +", sensorId, frameNo);

  auto pFc = mpFCPool->tryGet(frameNo);
  CAM_ULOGM_ASSERT(pFc, "[S:%d F:%d] pFc not found.", sensorId, frameNo);

  triggerConfigJob(sensorId, frameNo, IMetadata() /* app meta*/, halMetadata);
  MY_LOGD("[S:%d F:%d] -", sensorId, frameNo);
  return 0;
}
/******************************************************************************
 * This function is for CamCtrl configure if enque request after flushing
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
configP1DrvAfterFlush(
    int32_t const& sensorId,
    uint32_t const frameNo,
    const IMetadata &halMetadata)
-> int32_t {
  MY_LOGD("[S:%d F:%d] +", sensorId, frameNo);

  auto pFc = mpFCPool->tryGet(frameNo);
  CAM_ULOGM_ASSERT(pFc, "[S:%d F:%d] pFc not found.", sensorId, frameNo);

  SensorMap<std::shared_ptr<const P1ConfigureParams>> p1ConfigParamsMap;
  bool bHasReconfigHint = false;
  bool hasFeatureParam = false;
  auto callerMode = pFc->getSensorMode(sensorId);

  // In 4cell capture case, need restore AfAsst when back to PreviewAgent.
  mPrivateNodeHelper.reconfigureAfAsst(P1DrvInfoHelper::queryTotalRawNum());

  std::shared_ptr<CamsysConfigParams> pFeatureParams;
  {
    hasFeatureParam =
        getFeatureParamFromMetadata(sensorId, halMetadata, pFeatureParams);
    bHasReconfigHint = (hasFeatureParam || (callerMode != SCENARIO_NONE));
  }

  if (bHasReconfigHint) {
    triggerConfigJob(sensorId, frameNo, IMetadata(), halMetadata);
  } else if (mP1ConfigParamsBeforeFlush.count(sensorId) != 0) {
    std::lock_guard<std::mutex> __lk(mLock);
    std::shared_ptr<pipemgr::isp7::ICamsysDeployment> pCamsysDeploy;

    CAM_ULOGM_ASSERT(mV2wBeforeFlush.count(sensorId),
      "[S:%d F:%d] mV2wBeforeFlush not found"
        ", please check flow !!!!!!!!!!", sensorId, frameNo);

    // MW has no reconfig info in this frame. Use last info and get v2 which
    // from pipemgr to configure camsys.
    // 1. 4Cell capture -> preview
    // 2. enq -> flush -> enq
    MY_LOGD("[S:%d F:%d] use p1param before flush", sensorId, frameNo);

    auto channelIdNodeInfoMap = mPrivateNodeHelper.getAllChannelIdNodeInfoMap(
             sensorId, frameNo, mP1ConfigParamsBeforeFlush);
    auto workingBufferMap = mP1ParamManager.getKernelWorkingBufferMap();

    // There is no need to wait previous frame and no need to use queryIsKeep if
    // here. Because this frame not raw switch and the sensor just off -> on.
    // Must be no keep.
    pCamsysDeploy = mpCamsysMgr->combineAndKeepOthers(
        mGroupId, sensorId, mP1ConfigParamsBeforeFlush.at(sensorId),
        channelIdNodeInfoMap /* FIXME: change to only 1 sensor*/,
        mV2wBeforeFlush.at(sensorId), workingBufferMap);

    mpCamDeliver->sendJobForConfigure(sensorId, frameNo,
        std::make_shared<ReqCfgJob>(mpPipeMgr, pCamsysDeploy));
  } else {
    CAM_ULOGM_ASSERT(false, "[S:%d F:%d] neiter MW info nor before flush"
        ", please check flow !!!!!!!!!!", sensorId, frameNo);
  }

  MY_LOGD("[S:%d F:%d] -", sensorId, frameNo);
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
preReconfigure(
    int32_t const& sensorId,
    uint32_t const frameNo)
-> int32_t {
  MY_LOGD("[S:%d F:%d] not impl", sensorId, frameNo);

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
configSensor(
    int32_t const& sensorId)
-> int32_t {
  std::unique_lock<std::mutex> _lk(CamsysManager::mConfigLock);
  MY_LOGD("[S:%d] configSensor +", sensorId);

  auto pP1Param = mP1ParamManager.getP1Params_Default(sensorId);
  if (pP1Param == nullptr) {
    MY_LOGE("No such sensorinfo(%d) !", sensorId);
    return -1;
  }

  if (configSensor(sensorId, pP1Param->sensorSetting)) {
    MY_LOGE("[S:%d] config failed!", sensorId);
    return -1;
  }

  // Config sucessfully, check all sensors config status.
  // If all sensors config done, notify non-lagging P1Drv flow
  mSensorConfiguredStatusMap.at(sensorId) = true;

  if (isAllSensorConfigured()) {
    MY_LOGD("All sensors configured");
    mCV.notify_all();
  }

  return 0;
}
/******************************************************************************
 * this function call after stream-on
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
configSensor(
    int32_t const& sensorId,
    uint32_t const frameNo,
    IMetadata const& halMetadata)
-> int32_t {
  std::unique_lock<std::mutex> _lk(CamsysManager::mConfigLock);
  MY_LOGD("[S:%d F:%d] configSensor(runtime) +",
           sensorId, frameNo);

  auto pFc = mpFCPool->tryGet(frameNo);
  CAM_ULOGM_ASSERT(pFc, "[S:%d F:%d] pFc not found.", sensorId, frameNo);

  auto mode = pFc->getSensorMode(sensorId);

  if (mode == SCENARIO_NONE) {
    MY_LOGW("[S:%d F:%d] config sensor but unknown sensor mode. skip",
            sensorId, frameNo);
    return 0;
  }

  auto&& p1param = mP1ParamManager.getP1Params(sensorId, mode);

  if (!p1param->sensorSetting) {
    CAM_ULOGM_ASSERT(false, "need reconfig this sensorId(%d)"
            ", but get null sensorSetting, please check flow !!!!!!!!!!",
            sensorId);
    return -1;
  }

  if (configSensor(sensorId, p1param->sensorSetting) != 0) {
    MY_LOGE("[S:%d F:%d] config failed!", sensorId, frameNo);
    return -1;
  }

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
configSensor(
    int32_t const& sensorId,
    std::shared_ptr<camcoordinator::SensorInfo> pSensorInfo
) -> int32_t {
  if (!mpCamsysMgr.get()) {
    MY_LOGE("No CamsysMgr !");
    return -1;
  }

  auto channelIdNodeInfoMap = mPrivateNodeHelper.getAllChannelIdNodeInfoMap(
        sensorId, -1, SensorMap<std::shared_ptr<const P1ConfigureParams>>());
  SensorMap<std::vector<ChannelId_T>> channelListMap;

  // config sensor need all channel ids
  for (const auto& [sensorId, channelMap] : channelIdNodeInfoMap) {
    std::vector<ChannelId_T> channelIds;
    for (const auto& [channelId, maps] : channelMap) {
      channelIds.push_back(channelId);
    }
    channelListMap.emplace(sensorId, channelIds);
  }

  return mpCamsysMgr->configSensor(
      mGroupId, sensorId, pSensorInfo, channelListMap);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
isAllSensorConfigured()
-> bool {
  const auto&& laggingSensorIds = mP1ParamManager.getLaggingSensorIds();
  for (const auto& [sensorId, status] : mSensorConfiguredStatusMap) {
    if (laggingSensorIds.find(sensorId) == laggingSensorIds.end()) {
      if (!status) {
        return false;
      }
    }
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
createFrameContext(
    uint32_t const sensorId,
    uint32_t const frameNo,
    IMetadata const &halMeta)
-> const std::shared_ptr<const FrameContext> {
  std::unique_lock <std::mutex> _lk(mFrameContextLock);

  {
    auto pFc = mpLocalFCPool->tryGet(frameNo);
    if (pFc) {
      return pFc;
    }
  }

  FrameContextBuilder builder(mLogLevel);
  std::vector<SensorId_T> submitP1List;
  std::vector<SensorId_T> offSensors;
  std::vector<SensorId_T> onSensors;
  SensorMap<Mode_T> modeMap;

  builder.setCreator(sensorId);

  // MTK_DUALZOOM_REAL_MASTER
  auto entry = halMeta.entryFor(MTK_DUALZOOM_REAL_MASTER);
  if (!entry.isEmpty()) {
    auto masterId = entry.itemAt(0, Type2Type<MINT32>());
    builder.setMaster(masterId);
  }

  // MTK_P1NODE_SUBMIT_SENSOR_LIST
  entry = halMeta.entryFor(MTK_P1NODE_SUBMIT_SENSOR_LIST);
  if (!entry.isEmpty()) {
    for (MUINT32 i = 0; i < entry.count(); i++) {
      MINT32 camID = entry.itemAt(i, Type2Type<MINT32>());
      submitP1List.push_back(camID);
      builder.setEnqP1Sensor(camID);
      builder.setIsFlushed(camID,
          mpCamsysMgr->getCurrentP1Params(mGroupId, camID) == nullptr);
    }
  }

  // MTK_MULTICAM_SENSOR_STREAMING_MODE
  entry = halMeta.entryFor(MTK_MULTICAM_SENSOR_STREAMING_MODE);
  if (!entry.isEmpty() && !(entry.count() % 2)) {
    for (int i = 0; i < entry.count(); i+=2) {
      auto parsedSensorId = entry.itemAt(i, Type2Type<MINT32>());
      auto parsedMode = entry.itemAt(i+1, Type2Type<MINT32>());

      if (parsedMode == MTK_MULTICAM_SENSOR_STREAMING_ON) {
        builder.setActiveState(parsedSensorId, ACTIVE_STATE_ON);
        builder.setStreamingState(parsedSensorId, STREAMING_ON_STATE_STREAMING);
        mBindingRawStateMap.at(parsedSensorId) = BINDING;
        onSensors.push_back(parsedSensorId);
      } else if (parsedMode == MTK_MULTICAM_SENSOR_STREAMING_OFF_ABORT ||
          (parsedMode == MTK_MULTICAM_SENSOR_STREAMING_OFF &&
          mStreamOffKick /*To test StreamOffKick flow*/)) {
        MY_LOGD("StreamOffKick flow");
        builder.setActiveState(parsedSensorId, ACTIVE_STATE_OFF);
        mBindingRawStateMap.at(parsedSensorId) = UNBINDING;
        offSensors.push_back(parsedSensorId);
        {
          std::unique_lock <std::mutex> __lk(mSetSuspendSensorLock);
          mSuspendSensorIds.insert(parsedSensorId);
        }
      } else if (parsedMode == MTK_MULTICAM_SENSOR_STREAMING_OFF) {
        builder.setActiveState(parsedSensorId, ACTIVE_STATE_OFF);
        mBindingRawStateMap.at(parsedSensorId) = UNBINDING;
        offSensors.push_back(parsedSensorId);
      }
    }
  }

  std::set<uint32_t> bindingRawList;
  for (const auto& [sensorId, bindingState] : mBindingRawStateMap) {
    if (bindingState == BINDING) {
      bindingRawList.insert(sensorId);
    }
  }
  builder.setBindingRawList(bindingRawList);

  // MTK_P1NODE_SENSOR_STATUS
  entry = halMeta.entryFor(MTK_P1NODE_ALL_SENSOR_STATUS);
  if (!entry.isEmpty() && !(entry.count() % 2)) {
    for (int i = 0; i < entry.count(); i+=2) {
      auto parsedSensorId = entry.itemAt(i, Type2Type<MINT32>());
      auto parsedMode = entry.itemAt(i+1, Type2Type<MINT32>());

      if (parsedMode == MTK_P1_SENSOR_STATUS_STREAMING) {
        builder.setActiveState(parsedSensorId, ACTIVE_STATE_RESUME);
        builder.setStreamingState(parsedSensorId, STREAMING_ON_STATE_STREAMING);
      } else if (parsedMode == MTK_P1_SENSOR_STATUS_HW_STANDBY ||
                 parsedMode == MTK_P1_SENSOR_STATUS_HW_STANDBY_KICK) {
        builder.setActiveState(parsedSensorId, ACTIVE_STATE_SUSPEND);
        builder.setStreamingState(parsedSensorId, STREAMING_ON_STATE_STANDBY);
        {
          std::unique_lock <std::mutex> __lk(mSetSuspendSensorLock);
          mSuspendSensorIds.insert(parsedSensorId);
        }
      }
    }
  }

  // MTK_MULTICAM_P1NODE_CAM_SCEN
  entry = halMeta.entryFor(MTK_MULTICAM_P1NODE_CAM_SCEN);
  auto size = entry.count();

  CAM_ULOGM_ASSERT((size % 2) == 0,
                   "wired MTK_MULTICAM_P1NODE_CAM_SCEN size : %u", size);

  for (int i = 0 ; i < size ; i+=2) {
    IMetadata::Memory&& item1 = entry.itemAt(i, Type2Type<IMetadata::Memory>());
    auto parsedSensorId = reinterpret_cast<const int32_t*>(item1.array());
    if (parsedSensorId) /* check for coverity */
      builder.setNeedConfig(*parsedSensorId);
  }

  std::set<uint32_t> syncList;
  // enq p1 list (MTK_FRAMESYNC_ID)
  entry = halMeta.entryFor(MTK_FRAMESYNC_ID_LIST);
  if (!entry.isEmpty()) {
    for (MUINT32 i = 0; i < entry.count(); i++) {
      MINT32 camID = entry.itemAt(i, Type2Type<MINT32>());
      syncList.insert(camID);
    }
  }
  builder.setMwSyncList(syncList);

  // MTK_MULTICAM_SENSOR_RECONFIG_LIST
  entry = halMeta.entryFor(MTK_MULTICAM_SENSOR_RECONFIG_LIST);
  if (!entry.isEmpty() && !(entry.count() % 2)) {
    for (int i = 0; i < entry.count(); i+=2) {
      auto parsedSensorId = entry.itemAt(i, Type2Type<MINT32>());
      auto parsedSensorMode = entry.itemAt(i+1, Type2Type<MINT32>());
      if (parsedSensorMode == -1) {
        parsedSensorMode = SCENARIO_DEFAULT;
      }
      // We should record what MW sensor mode is, so no need to query default
      // sensor mode here.
      builder.setMwSensorMode(parsedSensorId, parsedSensorMode);

      if (parsedSensorMode == SCENARIO_DEFAULT) {
        parsedSensorMode = mP1ParamManager.getDefaultMode(sensorId);
      }
      modeMap[parsedSensorId] = parsedSensorMode;
      builder.setSensorMode(parsedSensorId, parsedSensorMode);
    }
  }

  //
  {
    std::vector<SensorId_T> keepSensors;
    for (const auto& _sensorId : submitP1List) {
      // TODO(MTK): remove temp
      auto tempId = _sensorId;
      auto itOn = find_if(onSensors.begin(), onSensors.end(),
                      [&tempId](const SensorId_T &onId) {
                        return onId == tempId;
                      });
      auto itOff = find_if(offSensors.begin(), offSensors.end(),
                      [&tempId](const SensorId_T &offId) {
                        return offId == tempId;
                      });
      if (itOn == onSensors.end() && itOff == offSensors.end()) {
        keepSensors.push_back(_sensorId);
      }
    }

    for (const auto onSensorId : onSensors) {
      CAM_ULOGM_ASSERT(modeMap.count(onSensorId),
          "sensorId %d is ON but sensor mode not found !", onSensorId);
    }
    for (const auto keepSensorId : keepSensors) {
      if (!modeMap.count(keepSensorId)) {
        auto mode = mpCamsysMgr->getCurrentSensorMode(mGroupId, keepSensorId);
        if (mode == SCENARIO_NONE) {  // 4cell config after flushing case
          mode = mP1ConfigParamsBeforeFlush.at(keepSensorId)
                                           ->sensorSetting->scenario;
        }
        if (mode == SCENARIO_DEFAULT) {
          mode = mP1ParamManager.getDefaultMode(keepSensorId);
        }
        modeMap[keepSensorId] = mode;
      }
    }
  }
  auto pFc = builder.build();

  mpCamDeliver->prepareConfigLicense(sensorId, frameNo, pFc);

  mpRawSwitchController->notifyFrameComing(frameNo, pFc);

  MY_LOGD("[F:%d] %s v2_meta_size(%u)", frameNo, pFc->toStr().c_str(), size);
  mpFCPool->emplace(frameNo, pFc);

  // FC(n) :  0(suspend) 3(Streaming)
  // FC(n+1): 0(suspend) 2(Streaming) 3(Off)
  // In this raw switch case, if cam3 come too late but cam2 too early,
  // FC(n+1) will be erased by cam2, and cam3 create FC(n+1) again.
  // It will let FC(n+2) wait FC(n+1) forever, so use local pool to check it.

  // FIXME: CamDeliverGuard erases FC by Cfged/Prepared/Enqed count.
  mpLocalFCPool->emplace(frameNo, pFc);  // It will auto erased inside
  return pFc;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
flush(
    int32_t const& sensorId)
-> void {
  std::lock_guard<std::mutex> _lk(mLock);
  MY_LOGD("[S:%d] flushed", sensorId);

  if (!mpCamsysMgr.get()) {
    return;
  }

  mbNonLaggingConfigured = false;

  auto pP1ParamBeforeFlush =
      mpCamsysMgr->getCurrentP1Params(mGroupId, sensorId);
  if (pP1ParamBeforeFlush) {
    mP1ConfigParamsBeforeFlush[sensorId] = pP1ParamBeforeFlush;
  }

  mpCamsysMgr->getCurrentV2w(mGroupId, sensorId, mV2wBeforeFlush[sensorId]);

  CAM_ULOGM_ASSERT(mV2wBeforeFlush.at(sensorId) != nullptr,
      "sensorId(%d) in mV2wBeforeFlush but nullptr !", sensorId);

  mSensorConfiguredStatusMap[sensorId] = false;
  MY_LOGD("%s", mV2wBeforeFlush.at(sensorId)->toStr().c_str());

  mpCamsysMgr->abort(mGroupId, sensorId);
  mpCamDeliver->notifyEvent(CamDeliver::EventType::Flush, sensorId,
                            0 /* no used */, 0 /* no used */);
  return;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
informInflight(
    int32_t const& sensorId,
    bool isInflight)
-> int32_t {
  std::unique_lock <std::mutex> _lk(mLock);
  mpCamDeliver->notifyEvent(CamDeliver::EventType::InformInflight, sensorId,
                            0 /* no used */, isInflight == true ? 1 : 0);
  mInflightStatusMap.at(sensorId) = isInflight;
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
frameUpdated(
    SyncResultOutputParams& output,
    SyncResultInputParams const& input)
-> int32_t {
  int32_t errorCode = 0;
  if (mpSyncHelper != nullptr) {
    if (!mpSyncHelper->syncResultCheck(input, &output)) {
      errorCode = -1;
    }
    mpRawSwitchController->updateRawSwitchOnDeq(input.CamId, input.frameNum);
  }
  return errorCode;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
sendMwFrameNo(
    int32_t const sensorId,
    uint32_t const frameNo,
    IMetadata& appMetadata,
    IMetadata& halMetadata)
-> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);

  MY_LOGD("[S:%d F:%d] +", sensorId, frameNo);
  auto pFc = createFrameContext(sensorId, frameNo, halMetadata);

  auto activeState = pFc->getActiveState(sensorId);
  MY_LOGD_IF(mLogLevel >= 1, "sensorId(%d) frameNo(%d) resume(%d) streamOn(%d)",
    sensorId, frameNo,
    activeState == ACTIVE_STATE_RESUME,
    activeState == ACTIVE_STATE_ON);

  {
    std::lock_guard<std::mutex> _lk(mMwFrameNoLock);
    if (!mMwSendFrameNoQueue.empty() &&
        (mMwSendFrameNoQueue.back() == frameNo)) {
      return 0;
    }

    // remove unnecessary element
    std::deque<uint32_t>::iterator it = mMwSendFrameNoQueue.begin();
    while (it != mMwSendFrameNoQueue.end()) {
      auto iterFrameNo = *it;
      auto pFc = mpLocalFCPool->tryGet(iterFrameNo);
      if (pFc && pFc->getNotEnqCount() == 0) {
        MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] pop frameNo(%d)",
                  sensorId, frameNo, iterFrameNo);
        it = mMwSendFrameNoQueue.erase(it);
        mpLocalFCPool->erase(iterFrameNo);
      } else {
        it++;
      }
    }
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] add frameNo", sensorId, frameNo);

    // verify size
    if (mMwSendFrameNoQueue.size() >= CACHED_FRAME_COUNT) {
      std::stringstream ss;
      for (const auto __frameNo : mMwSendFrameNoQueue) {
        ss << __frameNo << " ";
      }
      MY_LOGW("mMwSendFrameNoQueue size larger than (%d) : %s",
              CACHED_FRAME_COUNT, ss.str().c_str());

      CAM_ULOGM_ASSERT(mMwSendFrameNoQueue.size() <= 50 /* should not happen*/,
                      "mMwSendFrameNoQueue size too large");
    }
    mMwSendFrameNoQueue.push_back(frameNo);
  }

  // SyncHelper
  if (mpSyncHelper != nullptr) {
    mpSyncHelper->enrollUpcomingFrame(sensorId, frameNo,
                                      appMetadata, halMetadata);
  }
  return 0;
}
/******************************************************************************
 * call after getSuggestion, send config job if needed
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
triggerConfigJob(
    int32_t const& sensorId,
    uint32_t const frameNo,
    const IMetadata &appMetadata,
    const IMetadata &halMetadata)
-> int32_t {
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
preFlush(
    int32_t const& sensorId)
-> void {
  if (mpSyncHelper != nullptr) {
    mpSyncHelper->flush(sensorId);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
notifyDrop(
    SyncResultInputParams const& input)
-> int32_t {
  if (mpSyncHelper != nullptr) {
    mpSyncHelper->notifyDrop(input);
  }
  // bypass mode: hint SyncHelper for future drop only (normal enq & deq)
  if (input.isBypass) return 0;
  // notify CamDeliver
  mpCamDeliver->notifyEvent(CamDeliver::EventType::Drop, input.CamId,
                            input.frameNum, 0 /*no used*/);
  mWaitPreviousConfigFrameCV.notify_all();

  return 0;
}
/******************************************************************************
 * set on/offline sensor list, return false if no such metadata or list existed
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
setSensorOnOfflineList(
    uint32_t const frameNo,
    IMetadata* const halMetadata)
-> int32_t {
  auto entry = halMetadata->entryFor(MTK_MULTICAM_SENSOR_STREAMING_MODE);
  if (entry.isEmpty() || entry.count() % 2) {
    // MY_LOGE("MTK_MULTICAM_SENSOR_STREAMING_MODE count(%d)", entry.count());
    return false;
  } else {
    std::unique_lock <std::mutex> _lk(mSwitchLock);
    if (!mSwitchList.count(frameNo)) {
      int count = 0;
      for (int i = 0; i < entry.count(); i+=2) {
        auto parsedMode = entry.itemAt(i+1, Type2Type<MINT32>());
        if (parsedMode == MTK_MULTICAM_SENSOR_STREAMING_ON) {
          count++;
        }
      }
      mSwitchList.insert(std::make_pair(frameNo, count));
      return true;
    } else {
      return false;
    }
  }
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
getAllPrivateNodeInfos(
    uint32_t const sensorId,
    PrivateDma const nodeId
) -> ModeMap<ChannelMap<std::shared_ptr<NodeInfo>>> {
  const auto &res =
      mPrivateNodeHelper.getAllPrivateNodeInfo(sensorId, nodeId);
  return res;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
notifyResumeDone(
    uint32_t const sensorId)
-> void {
  std::unique_lock <std::mutex> __lk(mSetSuspendSensorLock);

  mSuspendSensorIds.erase(sensorId);
  if (!mWaittingSensorId.empty()) {
    mWaittingSensorId.erase(sensorId);
    if (mWaittingSensorId.empty()) {
      mbHadNotifyResumeDone = true;
      mCfgCV.notify_all();
    }
  }
  // SyncHelper
  if (mpSyncHelper != nullptr) {
    mpSyncHelper->notifySensorStatus(sensorId, false /* bIsSuspend */);
  }
  MY_LOGD("sensorId(%" PRIu32 "), resume", sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
notifySuspend(
    uint32_t const sensorId)
-> void {
  std::unique_lock <std::mutex> _lk(mLock);
  mpCamDeliver->notifyEvent(CamDeliver::EventType::Suspend, sensorId,
                           0 /* no used */, 0 /* no used */);
  // SyncHelper
  if (mpSyncHelper != nullptr) {
    mpSyncHelper->notifySensorStatus(sensorId, true /* bIsSuspend */);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
waitOffSensorUntilResumed(
    const std::set<uint32_t> &offSensorList)
-> void {
  std::unique_lock <std::mutex> __lk(mSetSuspendSensorLock);

  uint32_t offSensor = 999;
  for (const auto& sensorId : offSensorList) {
    if (mSuspendSensorIds.count(sensorId)) {
      offSensor = sensorId;
      mWaittingSensorId.insert(sensorId);
      mbHadNotifyResumeDone = false;
    }
  }
  CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(), "%s S:%d", __FUNCTION__, offSensor);
  MY_LOGD("waitOffSensorUntilResumed +++");
  mCfgCV.wait(__lk, [this]{ return mbHadNotifyResumeDone; });
  MY_LOGD("waitOffSensorUntilResumed ---");
  CAM_ULOGM_DTAG_END();
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
notifyRelease(
    uint32_t const sensorId,
    uint32_t const frameNo)
-> void {
  mpCamDeliver->notifyEvent(CamDeliver::EventType::LicenseRelease, sensorId,
                            frameNo, 0);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
sendCfgJobIfNeeded(
    const SensorId_T caller,
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc,
    const std::shared_ptr<const V2Wrap> pV2w)
-> int32_t {
  if (!pFc->getIsNeedConfig(caller) || pFc->getIsAlreadyConfig(caller)) {
    return 0;
  }

  auto isFirstOnSensorConfigure = [](
      const SensorId_T caller,
      const std::shared_ptr<const FrameContext> pFc) {
    if (pFc->getActiveState(caller) != ACTIVE_STATE_ON)
      return false;

    for (const auto& sensorId : pFc->getEnqP1NodeList()) {
      if (pFc->getActiveState(sensorId) == ACTIVE_STATE_ON &&
          pFc->getIsAlreadyConfig(sensorId)) {
        return false;
      }
    }
    return true;
  };

  auto setupV2w = [](
      const std::shared_ptr<const V2Wrap> pPreviousV2w,
      const std::shared_ptr<const V2Wrap> pCallerV2w) {
    auto pOutV2w = std::make_shared<V2Wrap>();
    pOutV2w->pFeatureParams = pCallerV2w->pFeatureParams ?
        pCallerV2w->pFeatureParams : pPreviousV2w->pFeatureParams;
    pOutV2w->pInternalParams = pCallerV2w->pInternalParams ?
        pCallerV2w->pInternalParams : pPreviousV2w->pInternalParams;
    return pOutV2w;
  };

  std::shared_ptr<pipemgr::isp7::ICamsysDeployment> pCamsysDeploy;

  std::shared_ptr<V2Wrap> pPreviousV2w;
  mpCamsysMgr->getCurrentV2w(mGroupId, caller, pPreviousV2w);
  CAM_ULOGM_ASSERT(pPreviousV2w, "[S:%d] getCurrentV2w failed !", caller);
  auto pOutV2w = setupV2w(pPreviousV2w, pV2w);

  MY_LOGD("[S:%d F:%d] sendCfgJobIfNeeded +", caller, frameNo);

  const bool isRawSwitchFlow =
      (pFc->getIsRawSwitch() && isFirstOnSensorConfigure(caller, pFc));

  // if the sensor is keep (no need config), it can return directly
  if (!isRawSwitchFlow) {
    auto callerMode = pFc->getSensorMode(caller);
    // get real mode
    if (callerMode == SCENARIO_NONE) {
      // mabye v2 case, try get from CamsysManager
      callerMode = mpCamsysMgr->getCurrentSensorMode(mGroupId, caller);
    }
    const auto pP1Param = mP1ParamManager.getP1Params(caller, callerMode);

    if (mpCamsysMgr->queryIsKeep(mGroupId, caller, pV2w, pP1Param)) {
      mpCamDeliver->setConfigured(caller, frameNo);
      mWaitPreviousConfigFrameCV.notify_all();

      MY_LOGD("[S:%d F:%d] queryIsKeep, skip sendJobForConfigure",
              caller, frameNo);

      return 0;
    }
  }

  std::unique_lock <std::mutex> _lk(mSendCfgJobLock);

  // In the case below:
  // Frame(N)   : Cam0(ON)        Cam2 (Streaming) Cam3 (OFF)
  // Frame(N+1) : Cam0(Streaming) Cam2 (Streaming)
  // Frame(N+2) : Cam0(Streaming) Cam2 (OFF)       Cam3 (ON)

  // Frame(N+2) will generate camsys deployment which stream off Cam2 and
  // Frame(N+2)'s Cam3 may come earlier than Frame(N) here. If do Frame(N+2)
  // first, it will stream off Cam2 and some error happened in Frame(N) or
  // Frame(N+1).

  // CamDeliver wouldn't reorder frame. Agent must guarantee send config-job
  // sequentailly. So waiting all previous frames' config job done.

  // The following scenario no need to wait:
  // 1. single cam
  if (mpSyncHelper != nullptr) {
    mWaitPreviousConfigFrameCV.wait(_lk, [&]{
      std::lock_guard<std::mutex> _lk(mMwFrameNoLock);
      CAM_ULOGM_ASSERT(!mMwSendFrameNoQueue.empty(),
                       "mMwSendFrameNoQueue should not be empty !");

      bool res = true;
      for (auto iter = mMwSendFrameNoQueue.begin();
           iter != mMwSendFrameNoQueue.end(); iter++) {
        auto itFrameNo = *iter;
        if (itFrameNo == frameNo) {
          res = true;  // it means all previous config jobs done
          break;
        }

        auto pPreviousFc = mpLocalFCPool->tryGet(itFrameNo);
        if (!pPreviousFc || pPreviousFc->getNotCfgCount() != 0) {
          MY_LOGD("[S:%d F:%d] wait previous frame(%d) config first ...",
                  caller, frameNo, itFrameNo);
          res = false;
          break;
        }
      }
      return res;
    });
  }

  if (isRawSwitchFlow) {
    SensorMap<std::shared_ptr<const P1ConfigureParams>> all;

    // If first On-Sensor coming, need to collect all p1 params to trigger raw
    // switch flow.
    auto allList = pFc->getAllList();
    const auto& bindingRawList = pFc->getBindingRawList();
    allList.insert(bindingRawList.begin(), bindingRawList.end());
    for (const auto& sensorId : allList) {
      auto mode = SCENARIO_NONE;
      if (pFc->getActiveState(sensorId) == ACTIVE_STATE_OFF) {
        continue;
      } else if (pFc->getActiveState(sensorId) == ACTIVE_STATE_ON) {
        mode = pFc->getSensorMode(sensorId);
      } else if (pFc->getIsBindingRaw(sensorId)) {
        // If keep sensor, use current sensor mode without v2 to make
        // CamsysManager set it to isKeep. If Keep sensor has v2 or change mode,
        // it should use non-raw switch flow to configure.
        mode = mpCamsysMgr->getCurrentSensorMode(mGroupId, sensorId);
      }

      CAM_ULOGM_ASSERT(mode != SCENARIO_NONE,
          "sensorId(%d) mode is SCENARIO_NONE, "
          "please check 'raw switch' flow !", sensorId);

      auto pP1Param = mP1ParamManager.getP1Params(sensorId, mode);
      all.emplace(sensorId, pP1Param);
    }

    SensorMap<std::shared_ptr<const V2Wrap>> v2wMap;
    v2wMap.emplace(caller, pOutV2w);

    MY_LOGD("[S:%d F:%d] trigger raw switch !!!", caller, frameNo);
    auto channelIdNodeInfoMap =
        mPrivateNodeHelper.getAllChannelIdNodeInfoMap(caller, frameNo, all);
    auto workingBufferMap = mP1ParamManager.getKernelWorkingBufferMap();
    pCamsysDeploy = mpCamsysMgr->createCamsysDeployment(
        mGroupId, all, channelIdNodeInfoMap, v2wMap, workingBufferMap);
  } else {  // non raw-switch configure
    auto callerMode = pFc->getSensorMode(caller);

    // get real mode
    if (callerMode == SCENARIO_NONE) {
      // mabye v2 case, try get from CamsysManager
      callerMode = mpCamsysMgr->getCurrentSensorMode(mGroupId, caller);
    }

    CAM_ULOGM_ASSERT(callerMode != SCENARIO_NONE,
        "sensorId(%d) callerMode is SCENARIO_NONE, please check the flow !",
        caller);

    std::shared_ptr<const P1ConfigureParams> pP1Param;
    if (pFc->getActiveState(caller) != ACTIVE_STATE_OFF) {
      pP1Param = mP1ParamManager.getP1Params(caller, callerMode);
    }

    CAM_ULOGM_ASSERT(pP1Param != nullptr,
        "[S:%d M:%d] pP1Param is nullptr, please check the flow !",
        caller, callerMode);

    SensorMap<std::shared_ptr<const P1ConfigureParams>> p1Params;
    p1Params.emplace(caller, pP1Param);
    auto channelIdNodeInfoMap = mPrivateNodeHelper.getAllChannelIdNodeInfoMap(
                                    caller, frameNo, p1Params);

    if (mpCamsysMgr->queryIsKeep(mGroupId, caller, pOutV2w, pP1Param)) {
      mpCamDeliver->setConfigured(caller, frameNo);
      mWaitPreviousConfigFrameCV.notify_all();
      MY_LOGD("[S:%d F:%d] queryIsKeep, skip sendJobForConfigure",
              caller, frameNo);
      return 0;
    }
    //
    auto workingBufferMap = mP1ParamManager.getKernelWorkingBufferMap();

    pCamsysDeploy = mpCamsysMgr->combineAndKeepOthers(
        mGroupId, caller, pP1Param,
        channelIdNodeInfoMap /* FIXME: change to only 1 sensor*/,
        pOutV2w, workingBufferMap);
  }

  if (pFc->getIsRawSwitch()) {
    std::set<uint32_t> offList;
    for (const auto& sensorId : pFc->getEnqP1NodeList()) {
      if (pFc->getActiveState(sensorId) == ACTIVE_STATE_OFF) {
        offList.emplace(sensorId);
      }
    }
    waitOffSensorUntilResumed(offList);
  }

  mpCamDeliver->sendJobForConfigure(caller, frameNo,
      std::make_shared<ReqCfgJob>(mpPipeMgr, pCamsysDeploy));
  mWaitPreviousConfigFrameCV.notify_all();

  MY_LOGD("[S:%d F:%d] sendCfgJobIfNeeded -", caller, frameNo);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::drain()
-> void {
  MY_LOGD("not implemented yet");
  return;
  // mCV.notify_all();
  // MY_LOGD("waitDrain-");
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::waitDrain()
-> void {
  MY_LOGD("not implemented yet");
  return;
  // std::unique_lock <std::mutex> _lk(mWaitDrainLock);
  // MY_LOGD("waitDrain+");
  // mCV.wait(_lk);
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::notifyByRawSwitchFrom(
    int32_t const sensorId,
    uint32_t const frameNo)
-> void {
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::waitByRawSwitchTo(
    int32_t const sensorId,
    uint32_t const frameNo)
-> void {
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::
getFeatureParamFromMetadata(
    const SensorId_T caller,
    const IMetadata& metadata,
    std::shared_ptr<CamsysConfigParams> &res)
-> bool {
  auto e = metadata.entryFor(MTK_MULTICAM_P1NODE_CAM_SCEN);
  int32_t size = e.count();

  for (int i = 0 ; i < size ; i+=2) {
    IMetadata::Memory&& item1 = e.itemAt(i, Type2Type<IMetadata::Memory>());
    auto parsedSensorId = reinterpret_cast<const int32_t*>(item1.array());
    if (!parsedSensorId /* check for coverity */ || (*parsedSensorId != caller))
      continue;

    IMetadata::Memory&& item2 = e.itemAt(i + 1, Type2Type<IMetadata::Memory>());
    CAM_ULOGM_ASSERT(sizeof(CamsysConfigParams) == (int)item2.size(),
      "wired CamsysConfigParams size(%zu), please check flow !", item2.size());

    // TODO(MTK): can we change to array() ?
    auto pCamsysConfigParams = reinterpret_cast<CamsysConfigParams*>(
                               item2.editArray());
    res = std::make_shared<CamsysConfigParams>(*pCamsysConfigParams);
    return true;
  }
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::notifySOF(
    const uint32_t sensorId,
    const uint64_t timestamp
) -> void {
  // no need implement
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::isNeedReturnOK(
    const uint32_t sensorId,
    const uint32_t frameNo
) -> bool {
  return false;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::isResumeOK(
    const uint32_t sensorId,
    const uint32_t frameNo
) -> void {
  // no need implement
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::prepareEnqJob(
    uint32_t const sensorId,
    uint32_t const frameNo,
    IMetadata& halMetadata,
    bool& isNotSetExp
) -> pipemgr::isp7::FrameSyncSwitch {
  return pipemgr::isp7::NO_CTRL;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::prepareEnqJob(
    uint32_t const sensorId
) -> pipemgr::isp7::FrameSyncSwitch {
  return pipemgr::isp7::NO_CTRL;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::evaluateFrameSync(
    int32_t const caller,
    uint32_t const frameNo,
    const std::shared_ptr<const FrameContext> pFc
) -> int32_t {
  const auto&& licensePreparedList = pFc->getLicensePreparedList();

  if (licensePreparedList.count(caller)) {
    MY_LOGD_IF(mLogLevel >= 1, "[S:%d F:%d] Evaluated FrameSync already",
        caller, frameNo);
    return 0;
  }

  const auto& mwSyncList = pFc->getMwSyncList();
  std::set<uint32_t> actualSyncList;
  for (const auto& sensorId : mwSyncList) {
    if (!mInflightStatusMap.at(sensorId)) {
      MY_LOGD("[S:%d F:%d] S(%d) informInflight false, not frameSync",
          caller, frameNo, sensorId);
      actualSyncList.clear();
      break;
    }
    actualSyncList.insert(sensorId);
  }
  pFc->setActualSyncList(actualSyncList);

  mpCamDeliver->prepareEnqLicense(caller, frameNo, pFc);

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
notifyBreakFrameSync(
  const uint32_t sensorId)
-> int32_t {
  std::unique_lock <std::mutex> _lk(mLock);
  mInflightStatusMap.at(sensorId) = false;
  mpCamDeliver->notifyEvent(CamDeliver::EventType::BreakFrameSync, sensorId,
                            0 /* no used */, 0 /*no used*/);

  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto CamCoordinatorAgent_NoCamsys::waitUntilRawSwitchOnDeqDone(
    const uint32_t offSensorId,
    const uint32_t frameNo
) -> void {
  mpRawSwitchController->waitUntilRawSwitchOnDeqDone(offSensorId, frameNo);
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
getLastSyncSwitchStatus(
    const uint32_t sensorId
) -> pipemgr::isp7::FrameSyncSwitch {
  return pipemgr::isp7::FrameSyncSwitch::NO_CTRL;
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
updateCamctrlFrameSyncMode(
    const uint32_t sensorId,
    const pipemgr::isp7::FrameSyncSwitch mode)
-> void {
  // no implement
}
/******************************************************************************
 *
 ******************************************************************************/
auto
CamCoordinatorAgent_NoCamsys::
isNotifySof(
    const uint32_t sensorId)
-> bool {
  return true;
}

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
