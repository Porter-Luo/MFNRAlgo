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

#ifndef HW_CAMSYS_CAM_COORDINATOR_CAMSYSMANAGER_H_
#define HW_CAMSYS_CAM_COORDINATOR_CAMSYSMANAGER_H_
//
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <shared_mutex>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "CamsysErrorParser.h"

using NSCam::camsys::pipemgr::isp7::IPipeMgr;
typedef IPipeMgr::PipelineDeployStatus PipelineDeployStatus;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class CamsysManager {
 public:
  static auto getInstance() -> std::shared_ptr<CamsysManager>;
  ~CamsysManager();

 public:
  auto registerUser(
      const uint64_t userId)
      -> void;
  auto unregisterUser(
      const uint64_t userId)
      -> void;
  auto abort(
      const uint64_t userId,
      const SensorId_T sensorId)
      -> int32_t;
  auto tryBuild(
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap,
      TryBuildResult& tryBuildResult)
      -> TryBuildCamsysState_T;
  auto tryBuild(
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap,
      SensorMap<std::shared_ptr<const V2Wrap>> const& v2WrapMap,
      TryBuildResult& tryBuildResult)
      -> TryBuildCamsysState_T;
  auto tryBuild(
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap,
      SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
      TryBuildResult& tryBuildResult)
      -> TryBuildCamsysState_T;
  auto tryBuild(
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap,
      SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
      SensorMap<DynamicMetaWrap> const& dynamicMetaWrapMap,
      TryBuildResult& tryBuildResult)
      -> TryBuildCamsysState_T;
  auto tryBuild(
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap,
      SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
      SensorMap<std::shared_ptr<const V2Wrap>> const& v2WrapMap,
      SensorMap<DynamicMetaWrap> const& dynamicMetaWrapMap,
      TryBuildResult& tryBuildResult)
      -> TryBuildCamsysState_T;
  auto configureCamsysDeployment(
      const int64_t userId,
      const SensorMap<std::shared_ptr<const P1ConfigureParams>>&
          p1ConfigParamsMap,
      SensorMap<ChannelNodeInfosMap_T> &privateNodeSuperSet,
      SensorMap<std::shared_ptr<const V2Wrap>> const& v2wMap,
      const SensorMap<uint32_t>& workingBufferMap)
      -> int32_t;
  auto configSensor(
      const int64_t userId,
      const SensorId_T sensorId,
      std::shared_ptr<camcoordinator::SensorInfo> pSensorInfo,
      SensorMap<std::vector<ChannelId_T>> channelListMap)
      -> int32_t;
  auto getCurrentP1Params(
      const uint64_t userId,
      const SensorId_T sensorId)
      -> std::shared_ptr<const P1ConfigureParams>;
  auto getCurrentP1Params(
      const uint64_t userId,
      SensorMap<std::shared_ptr<const P1ConfigureParams>>&
          p1ConfigParamsMap)
      -> int32_t;
  auto getCurrentSensorMode(
      const uint64_t userId,
      const SensorId_T sensorId)
      -> uint32_t;
  auto getCurrentV2w(
      const uint64_t userId,
      const SensorId_T sensorId,
      std::shared_ptr<V2Wrap> &pV2w)
      -> uint32_t;
  auto combineAndKeepOthers(
      const int64_t userId,
      const SensorId_T sensorId,
      const std::shared_ptr<const P1ConfigureParams>& p1param,
      SensorMap<ChannelNodeInfosMap_T> &privateNodeSuperSet,
      const std::shared_ptr<const V2Wrap> pV2w,
      const SensorMap<uint32_t>& workingBufferMap)
      -> std::shared_ptr<pipemgr::isp7::ICamsysDeployment>;
  auto getKernelWorkingBufferReadyCount()
      -> int32_t;
  auto triggerKernelWorkingBuffer(
      const SensorId_T sensorId,
      const uint32_t bufferSize)
      -> int32_t;
  auto createCamsysDeployment(
      const int64_t userId,
      const SensorMap<std::shared_ptr<const P1ConfigureParams>>
          &p1ConfigParamsMap,
      SensorMap<ChannelNodeInfosMap_T> &privateNodeSuperSet,
      SensorMap<std::shared_ptr<const V2Wrap>> const& v2wMap,
      const SensorMap<uint32_t>& workingBufferMap)
      -> std::shared_ptr<pipemgr::isp7::ICamsysDeployment>;
  auto queryIsKeep(
      const uint64_t currentUserId,
      const SensorId_T currentSensorId,
      const std::shared_ptr<const V2Wrap> pV2w,
      const std::shared_ptr<const P1ConfigureParams> in)
      -> bool;
  auto freeKernelWorkingBuffer(
      const uint32_t sensorId)
      -> int32_t;

 private:
  explicit CamsysManager(const int32_t logLevel);
  auto setupKeep(
      const uint64_t currentUserId,
      const SensorMap<std::shared_ptr<const V2Wrap>>& v2WrapMap,
      const SensorMap<std::shared_ptr<const P1ConfigureParams>> inMap,
      SensorMap<bool>& needKeepMap)
      -> int32_t;
  auto applyCamsysDeployment(
      const int64_t userId,
      std::shared_ptr<pipemgr::isp7::ICamsysDeployment> const pCamsysDeployment)
      -> int32_t;
  auto setupCamsysDeployment(
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap,
      SensorMap<bool> const& isKeepMap,
      SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
      SensorMap<bool> const& needConfigSensorMap,
      const SensorMap<std::shared_ptr<const V2Wrap>> &v2wMap,
      const SensorMap<uint32_t>& workingBufferMap,
      const std::shared_ptr<const pipemgr::isp7::ICamsysDeployment>
          &pPreviousCamsysDeployment,
      const CamsysDeploymentType deploymentType,
      std::shared_ptr<pipemgr::isp7::ICamsysDeployment> &pCamsysDeployment)
      -> int32_t;
  auto setupCamsysDeployment(
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap,
      SensorMap<bool> const& isKeepMap,
      SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
      SensorMap<bool> const& needConfigSensorMap,
      const SensorMap<std::shared_ptr<const V2Wrap>> &v2wMap,
      const SensorMap<uint32_t>& workingBufferMap,
      SensorMap<DynamicMetaWrap> const& dynamicMetaWrapMap,
      const std::shared_ptr<const pipemgr::isp7::ICamsysDeployment>
          &pPreviousCamsysDeployment,
      const CamsysDeploymentType deploymentType,
      std::shared_ptr<pipemgr::isp7::ICamsysDeployment> &pCamsysDeployment)
      -> int32_t;
  auto initTryBuildResult(
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap,
      SensorMap<ChannelNodeInfosMap_T> const& privateNodeInfos,
      TryBuildResult& tryBuildResult)
      -> int32_t;
  auto parseTryBuildResult(
      PipelineDeployStatus tryBuildStatus,
      std::shared_ptr<pipemgr::isp7::ICamsysDeployment> pCamsysDeployment_Try,
      std::shared_ptr<pipemgr::isp7::ICamsysDeployment>
          pCamsysDeployment_Suggest,
      TryBuildResult& tryBuildResult)
      -> TryBuildCamsysState_T;
  auto parsePassedInfo(
      std::shared_ptr<pipemgr::isp7::IPipelineDeployment> const& suggest,
      std::shared_ptr<OutResult_P1Configure> &out)
      -> int32_t;
  auto combineOtherCurrentParams(
      const uint64_t currentUserId,
      const SensorId_T currentSensorId,
      const std::shared_ptr<const P1ConfigureParams>& p1param,
      const std::shared_ptr<const V2Wrap> pV2w,
      SensorMap<bool>& needKeepMap)
      -> SensorMap<std::shared_ptr<const P1ConfigureParams>>;
  auto combineOtherUserParams(
      const uint64_t currentUserId,
      const SensorMap<std::shared_ptr<const P1ConfigureParams>> &map,
      SensorMap<bool>& needKeepMap)
      -> SensorMap<std::shared_ptr<const P1ConfigureParams>>;

 public:
  // to protect multi agent
  static std::mutex mConfigLock;

 private:
  std::mutex mFlowAtomicLock;
  std::mutex mCurrentCamsysDeployLock;
  std::shared_mutex mP1CfgParamLock;
  std::shared_ptr<pipemgr::isp7::IPipeMgr> mpPipeMgr;
  //
  std::unordered_map<
      uint64_t,
      std::shared_ptr<SensorMap<std::shared_ptr<const P1ConfigureParams>>>
  > mUserP1ConfigParamsMap;
  //
  std::unique_ptr<CamsysErrorParser> mpCamsysErrParser;

  // TODO(MTK): remove it after sending configSensor job to CamDeliver
  std::shared_ptr<pipemgr::isp7::ICamsysDeployment> mCurrentCamsysDeployment;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_CAMSYSMANAGER_H_
