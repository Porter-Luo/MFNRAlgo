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

#define LOG_TAG "MtkCam/PerformanceHelper"
//
#include "hw/camsys/cam_coordinator/PerformanceHelper.h"
//
#include <memory>
#include <vector>
#include <unordered_map>
#include <set>
#include <algorithm>

#include "mtkcam-core/hw/camsys/dma_map/dma_map.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "hw/camsys/cam_coordinator/CamCoordinatorImp.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"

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
namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
PerformanceHelper::PerformanceHelper(
    const int32_t logLevel,
    const std::set<uint32_t>& allSensorList,
    const SensorMap<camcoordinator::SyncMode>& unalignSyncModeMap,
    const SensorMap<camcoordinator::SyncMode>& alignSyncModeMap,
    const SensorMap<camcoordinator::SyncMode>& lowFpsSyncModeMap) {
  mLogLevel = logLevel;

  mEnableSupervisePerformance = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.Enable.Supervise.Performance", 0);
  MY_LOGD("enableSupervisePerformance(%d)", mEnableSupervisePerformance);

  uint32_t timeStampAlignDiff = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.timestamp.align.diff", 1500000);

  std::ostringstream oss;
  SensorMap<bool> needCheckSofMap;
  for (auto const& sensorId : allSensorList) {
    bool isNeedCheckSof = true;
    if (unalignSyncModeMap.count(sensorId) &&
        alignSyncModeMap.count(sensorId) &&
        lowFpsSyncModeMap.count(sensorId)) {
      CAM_ULOGM_ASSERT(lowFpsSyncModeMap.at(sensorId) != SYNCMODE_NORMAL,
          "sensorId(%d) is lowFps sensor. Cannot be normal mode!", sensorId);
      isNeedCheckSof =
          unalignSyncModeMap.at(sensorId) == SYNCMODE_NORMAL ||
          alignSyncModeMap.at(sensorId) == SYNCMODE_NORMAL;
    }
    needCheckSofMap.emplace(sensorId, isNeedCheckSof);
    APPEND_LOGD(oss, "(", sensorId, ",", isNeedCheckSof, ") ");
  }
  MY_LOGD("(sensorId, isNeedCheckSof): %s", oss.str().c_str());

  mpBeckonHelper = std::make_shared<BeckonHelper>(mLogLevel, allSensorList);

  mpSyncFlagHelper = std::make_shared<SyncFlagHelper>(
      mLogLevel, allSensorList, unalignSyncModeMap, alignSyncModeMap,
      lowFpsSyncModeMap, needCheckSofMap, timeStampAlignDiff);

  mpFrameSyncManager = std::make_shared<FrameSyncManager>(
      mLogLevel, allSensorList, needCheckSofMap, timeStampAlignDiff);
}

/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::notifyRequestCome(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc,
    const std::set<uint32_t>& suspendSensorList
) -> void {
  const auto& sensorList = pFc->getEnqP1NodeList();

  SensorMap<ActiveState> activeStateMap;
  for (const auto& sensorId : sensorList) {
    // get activeStateMap
    auto activeState = pFc->getActiveState(sensorId);
    activeStateMap.emplace(sensorId, activeState);
  }

  const auto& mwSyncList = pFc->getMwSyncList();
  const auto& lowFpsSensorList = pFc->getAllLowFpsSensor();
  mpFrameSyncManager->notifyRequestCome(
      caller, frameNo, activeStateMap, mwSyncList, lowFpsSensorList);

  const auto masterId = pFc->getMaster();
  mpBeckonHelper->notifyRequestCome(
      caller, frameNo, masterId, activeStateMap, suspendSensorList);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::notifyInformInflight(
    const uint32_t caller,
    const bool isInflight
) -> void {
  mpFrameSyncManager->notifyInformInflight(caller, isInflight);
  mpBeckonHelper->notifyInformInflight(caller, isInflight);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::notifySOF(
    const uint32_t sensorId,
    const uint64_t& timestamp,
    const bool isSuspendOrOff
) -> void {
  mpSyncFlagHelper->notifySOF(sensorId, timestamp);
  mpFrameSyncManager->notifySOF(sensorId, timestamp);
  const auto isVsyncSync = mpFrameSyncManager->queryIsVsyncSync();
  const auto isFrameExt = mpFrameSyncManager->queryIsFrameExt(sensorId);
  if (!isSuspendOrOff) {
    const bool isNormalSe = mpSyncFlagHelper->queryIsOneOfSensorNormalSe();
    mpBeckonHelper->notifySOF(sensorId, timestamp, isVsyncSync, isFrameExt,
                              isNormalSe);
  }
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::isNeedReturnOK(
    const uint32_t sensorId,
    const uint32_t frameNo,
    const uint32_t enqP1Count
) -> bool {
  const bool isVsyncSync = mpFrameSyncManager->queryIsVsyncSync();
  return mpBeckonHelper->isNeedReturnOK(sensorId, frameNo,
                                        enqP1Count, isVsyncSync);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::isResumeOK(
    const uint32_t sensorId,
    const uint32_t frameNo
) -> void {
  mpBeckonHelper->isResumeOK(sensorId, frameNo);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::flush(
    const uint32_t sensorId
) -> void {
  mpBeckonHelper->flush(sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::notifyDrop(
    const uint32_t sensorId
) -> void {
  mpSyncFlagHelper->notifyDrop(sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::frameUpdated(
    const uint32_t frameNo
) -> void {
  mpFrameSyncManager->frameUpdated(frameNo);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::getSyncSwitch(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc,
    const IMetadata& halMetadata,
    bool& isNotSetExp
) -> pipemgr::isp7::FrameSyncSwitch {
  auto isExposureBaseOn = [&, this]() -> bool {
    bool isExposureBaseOn = false;
    auto e = halMetadata.entryFor(MTK_MULTICAM_P1NODE_CAM_SCEN);
    for (int i = 0 ; i < e.count() ; i+=2) {
      IMetadata::Memory&& item1 = e.itemAt(i, Type2Type<IMetadata::Memory>());
      auto parsedSensorId = reinterpret_cast<const int32_t*>(item1.array());
      if (!parsedSensorId /* check for coverity */ || *parsedSensorId != caller)
        continue;

      IMetadata::Memory&& item2 =
          e.itemAt(i + 1, Type2Type<IMetadata::Memory>());
      CAM_ULOGM_ASSERT(sizeof(CamsysConfigParams) == (int)item2.size(),
          "wired CamsysConfigParams size(%zu), please check flow !",
          item2.size());

      // TODO(MTK): can we change to array() ?
      auto pCamsysConfigParams = reinterpret_cast<CamsysConfigParams*>(
                                item2.editArray());

      if (pCamsysConfigParams->featureId == CamsysConfigParams::NORMAL ||
          pCamsysConfigParams->featureId == CamsysConfigParams::NORMAL_ODT) {
        const auto &normal =
          std::get<CamsysConfigParams::Normal>(pCamsysConfigParams->feature);
        if (normal.max_exp_num > 1) {
          isExposureBaseOn = true;
        }
      }
      if (pCamsysConfigParams->featureId == CamsysConfigParams::MSTREAM ||
          pCamsysConfigParams->featureId == CamsysConfigParams::MSTREAM_ODT) {
          isExposureBaseOn = true;
      }
    }
    return isExposureBaseOn;
  };

  auto isForcedFrameSyncOff = [&, this]() -> bool {
    auto entry = halMetadata.entryFor(MTK_MULTICAM_FRAMESYNC_OFF);
    return (!entry.isEmpty() && entry.itemAt(0, Type2Type<MINT32>()));
  };

  const auto& sensorList = pFc->getEnqP1NodeList();

  SensorMap<ActiveState> activeStateMap;
  for (const auto& sensorId : sensorList) {
    // get activeStateMap
    const auto&& activeState = pFc->getActiveState(sensorId);
    activeStateMap.emplace(sensorId, activeState);
  }

  auto frameSyncModeMap = pFc->getFrameSyncModeMap();
  const auto& needEnqList = pFc->getNeedEnqList();
  const auto& lowFpsSensorList = pFc->getAllLowFpsSensor();
  const auto& actualSyncList = pFc->getActualSyncList();
  const bool isEnqFrameSync = mpFrameSyncManager->queryIsEnqFrameSync();

  auto outSyncSwitch = mpSyncFlagHelper->getSyncSwitch(caller, frameNo,
      isExposureBaseOn(), isForcedFrameSyncOff(), needEnqList, activeStateMap,
      lowFpsSensorList, actualSyncList, isEnqFrameSync,
      frameSyncModeMap /*to update framesync mode to FC*/,
      isNotSetExp /*to let camCtrl not setting NE/SE*/);

  pFc->setFrameSyncModeMap(frameSyncModeMap);

  // SAT performance assert
  if (mEnableSupervisePerformance) {
    mpSyncFlagHelper->supervisePerformance(caller, frameNo,
        actualSyncList, activeStateMap, frameSyncModeMap, lowFpsSensorList);
  }

  return outSyncSwitch;
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::getSyncSwitch(
    const uint32_t caller
) -> pipemgr::isp7::FrameSyncSwitch {
  return mpSyncFlagHelper->getSyncSwitch(caller);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::setIsEnqFrameSync(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc
) -> bool {
  const auto& syncList = pFc->getMwSyncList();
  const auto& lowFpsSensorList = pFc->getAllLowFpsSensor();

  return mpFrameSyncManager->setIsEnqFrameSync(caller, frameNo,
      syncList, lowFpsSensorList);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::isBindFd(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc
) -> bool {
  const auto& needEnqList = pFc->getNeedEnqList();
  const auto& syncList = pFc->getMwSyncList();
  const auto& lowFpsSensorList = pFc->getAllLowFpsSensor();
  const auto& enqP1NodeList = pFc->getEnqP1NodeList();
  SensorMap<ActiveState> activeStateMap;
  for (const auto& sensorId : enqP1NodeList) {
    // get activeStateMap
    auto activeState = pFc->getActiveState(sensorId);
    activeStateMap.emplace(sensorId, activeState);
  }

  return mpFrameSyncManager->isBindFd(caller, frameNo, needEnqList, syncList,
      lowFpsSensorList, activeStateMap);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::updateReconfigInfo(
    const uint32_t caller,
    const uint32_t frameNo,
    const std::shared_ptr<const FrameContext> pFc
) -> void {
  const auto& sensorList = pFc->getEnqP1NodeList();
  uint32_t streamingNum = sensorList.size();

  SensorMap<ActiveState> activeStateMap;
  bool isReconfig = false;
  for (const auto& sensorId : sensorList) {
    // get activeStateMap
    auto activeState = pFc->getActiveState(sensorId);
    activeStateMap.emplace(sensorId, activeState);

    // get isReconfig
    if (pFc->getSensorMode(sensorId) != SCENARIO_NONE) {
      isReconfig = true;
    }
  }

  mpFrameSyncManager->updateReconfigInfo(caller, frameNo,
      isReconfig, streamingNum, activeStateMap);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::getLastSensorSyncMode(
    const uint32_t sensorId
) -> pipemgr::isp7::FrameSyncSwitch {
  return mpSyncFlagHelper->getLastSensorSyncMode(sensorId);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::updateCamctrlFrameSyncMode(
    const uint32_t sensorId,
    const pipemgr::isp7::FrameSyncSwitch mode
) -> void {
  mpSyncFlagHelper->updateCamctrlFrameSyncMode(sensorId, mode);
}
/******************************************************************************
 *
 ******************************************************************************/
auto PerformanceHelper::isNotifySof(
    const uint32_t sensorId
) -> bool {
  return mpSyncFlagHelper->isNotifySof(sensorId);
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
