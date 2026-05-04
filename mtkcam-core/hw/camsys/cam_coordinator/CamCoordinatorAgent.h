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

#ifndef HW_CAMSYS_CAM_COORDINATOR_CAMCOORDINATORAGENT_H_
#define HW_CAMSYS_CAM_COORDINATOR_CAMCOORDINATORAGENT_H_
//
#include <deque>
#include <memory>
#include <queue>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>
#include <future>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/ICamCoordinatorAgent.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/dma_map/private_dma.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"
#include "CamCoordinatorImp.h"
#include "CamsysManager.h"
#include "PerformanceHelper.h"
#include "RawSwitchController.h"
#include "FrameContextBuilder.h"
#include "P1ParamsManager.h"
#include "hw/camsys/cam_deliver/FrameContext.h"
#include "hw/camsys/cam_deliver/FrameContextPool.h"
#include "hw/camsys/cam_deliver/CamDeliver.h"

using NSCam::camsys::pipemgr::isp7::RawResourceV2;

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class CamCoordinatorAgent : public ICamCoordinatorAgent {
 public:
  CamCoordinatorAgent(
                    AgentParams const& params,
                    uint64_t const groupId,
                    const int32_t logLevel);
  virtual ~CamCoordinatorAgent();

 public:
  /****************************************************************************
   * Set the sensor ids which only can be configured at request time.
   * These sensors can only be configured by configP1Drv().
   ****************************************************************************/
  auto getSensorPipeProvider(void) ->
              std::shared_ptr<pipemgr::isp7::ISensorPipeProvider> override;
  auto getRawPipeProvider(void) ->
              std::shared_ptr<pipemgr::isp7::IRawPipeProvider> override;
  auto getCamDeliver() -> std::shared_ptr<CamDeliver> {
    return mpCamDeliver;
  }
  /****************************************************************************
   * Config all p1 drivers which not in mLaggingSensorIds.
   * It can only be call once until flush().
   ****************************************************************************/
  auto configNonLaggingP1Drv()
              -> int32_t override;
  /****************************************************************************
   * Config specific sensor p1 driver.
   * It cannot be earlier than configNonLaggingP1Drv().
   ****************************************************************************/
  auto configP1Drv(
              int32_t const& sensorId,
              uint32_t const frameNo,
              IMetadata const& halMetadata)
              -> int32_t override;
  auto configP1DrvAfterFlush(
              int32_t const& sensorId,
              uint32_t const frameNo,
              IMetadata const& halMetadata)
              -> int32_t override;
  auto preReconfigure(
              int32_t const& sensorId,
              uint32_t const frameNo)
              -> int32_t override;
  auto flush(
              int32_t const& sensorId)
              -> void override;
  auto configSensor(
              int32_t const& sensorId,
              uint32_t const frameNo,
              IMetadata const& halMetadata)
              -> int32_t override;
  auto configSensor(
              int32_t const& sensorId)
              -> int32_t override;

  auto getStatisticSize(
              int32_t const& sensorId,
              StatisticSize& statisticSize)
              -> void override {}
  auto informInflight(
              int32_t const& sensorId,
              bool isInflight)
              -> int32_t override;
  auto frameUpdated(
              SyncResultOutputParams& output,
              SyncResultInputParams const& input)
              -> int32_t override;
  auto sendMwFrameNo(
              int32_t const sensorId,
              uint32_t const frameNo,
              IMetadata& appMetadata,
              IMetadata& halMetadata)
              -> int32_t override;
  auto triggerConfigJob(
              int32_t const& sensorId,
              uint32_t const frameNo,
              const IMetadata &appMetadata,
              const IMetadata &halMetadata)
              -> int32_t override;
  auto preFlush(
              int32_t const& sensorId)
              -> void override;
  auto notifyDrop(
              SyncResultInputParams const& input)
              -> int32_t override;
  auto setSensorOnOfflineList(
              uint32_t const frameNo,
              IMetadata* const halMetadata)
              -> int32_t;
  auto prepareEnqJob(
              uint32_t const sensorId,
              uint32_t const frameNo,
              IMetadata & halMetadata,
              bool& isNotSetExp)
              -> pipemgr::isp7::FrameSyncSwitch override;
  auto prepareEnqJob(
              uint32_t const sensorId)
              -> pipemgr::isp7::FrameSyncSwitch override;
  auto evaluateFrameSync(
              int32_t const sensorId,
              uint32_t const frameNo,
              const std::shared_ptr<const FrameContext> pFc)
              -> int32_t;
  auto notifyBreakFrameSync(
              const uint32_t sensorId)
              -> int32_t override;
  /*
   * get node information
   * public  : MW node
   * private : P1 internal node
   */
  auto getAllPrivateNodeInfos(
              uint32_t const sensorId,
              PrivateDma const nodeId)
              -> ModeMap<ChannelMap<std::shared_ptr<NodeInfo>>>;
  auto notifyResumeDone(uint32_t sensorId) -> void;
  auto notifySuspend(uint32_t const sensorId) -> void;
  auto notifyRelease(
              uint32_t const sensorId,
              uint32_t const frameNo) -> void;
  auto drain()-> void;
  auto waitDrain()-> void;
  auto notifyByRawSwitchFrom(int32_t const sensorId,
                             uint32_t const frameNo)-> void;
  auto waitByRawSwitchTo(int32_t const sensorId, uint32_t const frameNo)-> void;
  auto notifySOF(uint32_t const sensorId,
                 uint64_t const timestamp) -> void override;
  auto isNeedReturnOK(uint32_t const sensorId,
                      uint32_t const frameNo) -> bool override;
  auto isResumeOK(uint32_t const sensorId,
                  uint32_t const frameNo) -> void override;
  auto waitUntilRawSwitchOnDeqDone(uint32_t const offSensorId,
                                   uint32_t const frameNo) -> void override;
  auto getLastSyncSwitchStatus(uint32_t const sensorId)
              -> pipemgr::isp7::FrameSyncSwitch override;
  auto updateCamctrlFrameSyncMode(
              const uint32_t sensorId,
              const pipemgr::isp7::FrameSyncSwitch mode)
              -> void override;
  auto isNotifySof(const uint32_t sensorId)
              -> bool override;

 private:
  static auto getFeatureParamFromMetadata(
              const SensorId_T caller,
              const IMetadata& metadata)
              -> std::shared_ptr<CamsysConfigParams>;
  static auto getV2wFromMetadata(
              const SensorId_T caller,
              const IMetadata& metadata)
              -> std::shared_ptr<V2Wrap>;
  auto configSensor(
              int32_t const& sensorId,
              std::shared_ptr<camcoordinator::SensorInfo> pSensorInfo)
              -> int32_t;
  auto setConfigureParams(
              const SensorMap<ModeMap<
                std::shared_ptr<const camcoordinator::P1ConfigureParams>>>
                    &container,
              const SensorMap<uint32_t> &defaultModeMap,
              const SensorMap<std::shared_ptr<CamsysConfigParams>>
                  &featureParamMap,
              const SensorMap<SensorData> &sensorDataMap,
              const bool bNeedReserveRaw,
              const int32_t pipId,
              const DynamicMetaInfo &dynamicMetaInfo,
              const int32_t masterId,
              const std::set<uint32_t>& laggingSensorIds,
              const std::pair<ExposureBufferType, uint32_t>
                  &exposureBufferNumPair,
              const std::shared_ptr<IResourceDecisionClient>
                  pResourceDecisionClient)
              -> void;
  auto isAllSensorConfigured()
              -> bool;
  auto getNonLaggingConfigureParams(
              SensorMap<std::shared_ptr<const P1ConfigureParams>>&
                            p1ConfigParamsList)
              -> int32_t;
  auto getNonLaggingV2wMap(
              SensorMap<std::shared_ptr<const V2Wrap>>& out)
              -> int32_t;
  auto waitOffSensorUntilResumed(
              const std::set<uint32_t> &offSensorList) -> void;
  auto createFrameContext(
              uint32_t const sensorId,
              uint32_t const frameNo,
              IMetadata const &pMetadata)
              -> const std::shared_ptr<const FrameContext>;
  auto doConfigJob(
              const SensorId_T caller,
              const uint32_t frameNo,
              const std::shared_ptr<const FrameContext> pFc,
              const std::shared_ptr<const P1ConfigureParams> callerP1Param,
              const std::shared_ptr<const V2Wrap> callerV2w)
              -> int32_t;
  auto triggerKernelWorkingBuffer(
              const uint32_t sensorId,
              const uint32_t bufferSize)
              -> void;
  auto triggerPreAcquireSLB(
              const SensorMap<ModeMap<
                std::shared_ptr<const camcoordinator::P1ConfigureParams>>>
                    &container,
              const std::shared_ptr<IResourceDecisionClient>
                  pResourceDecisionClient)
              -> void;

  enum RawState {
    NO_SETTING,
    BINDING,
    UNBINDING
  };

  std::mutex mLock;
  std::mutex mFrameContextLock;
  std::mutex mWaitDrainLock;
  std::mutex mSwitchLock;
  std::mutex mMwFrameNoLock;
  std::mutex mSetSuspendSensorLock;
  std::mutex mAllocateBufferLock;

  std::condition_variable mCV;
  std::condition_variable mCfgCV;
  std::condition_variable mSwitchCV;
  std::condition_variable mWaitPreviousConfigFrameCV;

  std::shared_ptr<ISyncHelper> mpSyncHelper;
  std::shared_ptr<CamsysManager> mpCamsysMgr;
  std::shared_ptr<PerformanceHelper> mpPerformanceHelper;
  std::shared_ptr<RawSwitchController> mpRawSwitchController;
  std::shared_ptr<pipemgr::isp7::IPipeMgr> mpPipeMgr;

  // <frame, number of sensor streaming on>
  std::unordered_map<uint32_t, int> mSwitchList;
  uint64_t mGroupId = 0;
  std::set<uint32_t> mSuspendSensorIds;
  std::set<uint32_t> mWaittingSensorId;
  SensorMap<bool> mSensorConfiguredStatusMap;
  bool mbNonLaggingConfigured = false;
  bool mbHadNotifyResumeDone = true;
  uint32_t mPreviousSyncListCount = 0;
  P1ParamsManager mP1ParamManager;
  // MW may enque request after flush(). In thi Case, CamCtrl will call
  // configP1DrvAfterFlush() to trigger configuration again, and Agent need to
  // use latest setting in CamsysManager to resume it.
  SensorMap<std::shared_ptr<const P1ConfigureParams>>
      mP1ConfigParamsBeforeFlush;
  SensorMap<std::shared_ptr<V2Wrap>> mV2wBeforeFlush;

  std::shared_ptr<CamDeliver> mpCamDeliver;
  std::shared_ptr<FrameContextPool> mpFCPool;
  std::shared_ptr<FrameContextPool> mpLocalFCPool;
  std::deque<uint32_t> mMwSendFrameNoQueue;

  // Resource Decision Client
  std::shared_ptr<IResourceDecisionClient> mpResourceDecisionClient;

  //
  bool mIsDelayAllocateBuffer = false;
  std::set<uint32_t> mHasAllocatedBufferList;
  // per frame updated in createFrameContext only
  SensorMap<RawState> mBindingRawStateMap;
  SensorMap<bool> mInflightStatusMap;
  // To test StreamOffKick flow
  bool mStreamOffKick = false;
  bool mbAcqSlb = false;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_CAMCOORDINATORAGENT_H_
