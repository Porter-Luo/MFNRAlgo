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

#ifndef HW_CAMSYS_CAM_COORDINATOR_P1PARAMSMANAGER_H_
#define HW_CAMSYS_CAM_COORDINATOR_P1PARAMSMANAGER_H_
//
#include <future>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecision.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
//
#include "PrivateNodeHelper.h"
#include "CamsysManager.h"
//
#define CACHED_FRAME_COUNT (20)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class P1ParamsManager {
 public:
  explicit P1ParamsManager(const int32_t logLevel);
  ~P1ParamsManager();

  auto getDefaultMode(
              SensorId_T const sensorId)
              -> uint32_t;
  auto getP1Params(
              SensorId_T const sensorId,
              Mode_T const& mode)
              -> std::shared_ptr<const P1ConfigureParams>;
  auto getP1Params(
              SensorId_T const sensorId)
              -> std::shared_ptr<CamsysConfigParams>;
  auto getP1Params_Default(
              SensorId_T const sensorId)
              -> std::shared_ptr<const P1ConfigureParams>;
  auto getAllDefaultP1Params()
              -> SensorMap<std::shared_ptr<const P1ConfigureParams>>;
  auto setupConfigSetting(
              const SensorMap<ModeMap<
                std::shared_ptr<const P1ConfigureParams>>>& container,
              const SensorMap<uint32_t> &defaultModeMap,
              const SensorMap<std::shared_ptr<CamsysConfigParams>>
                  &featureParamMap,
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
              -> void;
  auto getModeByFrameAndSensorId(
              uint32_t const inputFrameNo,
              SensorId_T const sensorId)
              -> uint32_t;
  auto getDefaultV2Wrap(
              SensorId_T const sensorId)
              -> std::shared_ptr<V2Wrap>;
  auto getKernelWorkingBufferMap()
              -> SensorMap<uint32_t>;
  auto setLaggingSensorIds(
              const std::set<uint32_t>& laggingSensorIds)
              -> void;
  auto getLaggingSensorIds()
              -> std::set<uint32_t>;
  auto getNonLaggingSensorIds()
              -> std::set<uint32_t>;

  // PrivateNodeHelper
  auto getAllChannelIdNodeInfoMap(
      const uint32_t caller,
      const uint32_t frameNo,
      SensorMap<std::shared_ptr<const P1ConfigureParams>> const&
          p1ConfigParamsMap)
      -> SensorMap<ChannelNodeInfosMap_T>;
  auto getAllPrivateNodeInfo(
      const uint32_t sensorId,
      const PrivateDma mwNodeId)
      -> ModeMap<ChannelMap<std::shared_ptr<NodeInfo>>>;
  auto reconfigureAfAsst(
      const uint32_t rawNum)
      -> bool;

 private:
  auto checkPixelRate(
              const SensorMap<ModeMap<
                std::shared_ptr<const P1ConfigureParams>>>& container)
              -> void;
  auto waitComputeThreadDone()
              -> bool;
  auto setupMaxWorkingBuffer(
              const SensorMap<ModeMap<
                std::shared_ptr<const P1ConfigureParams>>> & container,
              const std::shared_ptr<IResourceDecisionClient> pRdClient,
              const SensorMap<ModeMap<ChannelMap<
                  std::shared_ptr<OutResult_P1Configure>>>>& tryBuildResultMap)
              -> void;
  auto setKernelWorkingBuffer(
              const uint32_t sensorId,
              const uint32_t bufferSize)
              -> void;
  auto tryRawsSuggestion(
              const SensorId_T sensorId,
              const std::shared_ptr<const P1ConfigureParams> pP1Param,
              const std::shared_ptr<const CamsysConfigParams> pFeatureParam,
              const uint8_t raws_try,
              const Bin bin_try,
              const HardwareMode hwMode_try,
              const uint32_t slbSize,
              TryBuildSuggestion& tryBuildSuggest)
              -> TryBuildState;
  auto setupTryBuildCollection(
              const SensorMap<ModeMap<
                std::shared_ptr<const P1ConfigureParams>>>& container,
              const DynamicMetaInfo& dynamicMetaInfo,
              const std::shared_ptr<IResourceDecisionClient> pRdClient)
              -> SensorMap<ModeMap<ChannelMap<
                  std::shared_ptr<OutResult_P1Configure>>>>;

 private:
  std::mutex mBundleListLock;
  std::mutex mBufferLock;
  std::mutex mLaggingSensorLock;
  std::mutex mNonLaggingSensorLock;
  //
  std::shared_ptr<CamsysManager> mpCamsysMgr;
  PrivateNodeHelper mPrivateNodeHelper;
  //
  SensorMap<ModeMap<std::shared_ptr<const P1ConfigureParams>>>
      mP1ParamsContainer;
  std::vector<std::future<void>> mComputeThreads;
  SensorMap<uint32_t> mDefaultModeMap;
  //
  SensorMap<std::shared_ptr<CamsysConfigParams>> mFeatureParamMap;
  SensorMap<std::shared_ptr<V2Wrap>> mV2wMap;

  // <frame, SensorMap<Mode_T>>
  std::map<uint32_t, SensorMap<Mode_T>> mFrameBinMap;
  SensorMap<uint32_t> mLastFrameForDummy;

  SensorMap<uint32_t> mWorkingBufferMap;
  std::shared_ptr<IResourceDecisionClient> mpResourceDecisionClient;
  //
  std::set<uint32_t> mLaggingSensorIds;
  std::set<uint32_t> mNonLaggingSensorIds;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_P1PARAMSMANAGER_H_
