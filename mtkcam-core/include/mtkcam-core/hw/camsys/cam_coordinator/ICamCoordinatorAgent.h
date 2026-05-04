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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_ICAMCOORDINATORAGENT_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_ICAMCOORDINATORAGENT_H_
//
#include <stdint.h>
#include <memory>
#include <set>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/SyncHelper/ISyncHelper.h"
#include "mtkcam-core/hw/camsys/dma_map/private_dma.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "hw/camsys/cam_deliver/CamDeliver.h"

namespace NSCam {
namespace camsys {
namespace camcoordinator {
/******************************************************************************
 *
 ******************************************************************************/
class CamCoordinatorAgent;
class ICamCoordinatorAgent {
 public:
  static auto castFrom(
                    std::shared_ptr<void> ptr)
                    -> std::shared_ptr<ICamCoordinatorAgent>;

 public:
  class CamSyncMessage {
   public:
    enum class Type : uint32_t {
      NoComment = 0,
      NoEnque,
      DropThisFrame,
    };

   public:
    CamSyncMessage() = default;
    virtual ~CamSyncMessage() = default;

   public:
    Type mType = CamSyncMessage::Type::NoComment;
    std::unique_ptr<pipemgr::isp7::IRequestLicense> license;
    bool mIsWaitDrain = false;
  };

 public:
  ICamCoordinatorAgent() = default;
  virtual ~ICamCoordinatorAgent() = default;

 public:
  virtual auto getCamDeliver()
                      -> std::shared_ptr<CamDeliver>;
  virtual auto sendMwFrameNo(
                      int32_t const sensorId,
                      uint32_t const frameNo,
                      IMetadata& appMetadata,
                      IMetadata& halMetadata)
                      -> int32_t;
  // return SensorPipeProvider.
  virtual auto getSensorPipeProvider(void)
                      -> std::shared_ptr<pipemgr::isp7::ISensorPipeProvider>;
  // return RawPipeProvider.
  virtual auto getRawPipeProvider(void)
                      -> std::shared_ptr<pipemgr::isp7::IRawPipeProvider>;
  // trigger cam coordinator to set newest camsysDeployment to PipeMgr.
  virtual auto configNonLaggingP1Drv()
                      -> int32_t;
  virtual auto configP1Drv(
                      int32_t const& sensorId,
                      uint32_t const frameNo,
                      IMetadata const& halMetadata)
                      -> int32_t;
  virtual auto configP1DrvAfterFlush(
                      int32_t const& sensorId,
                      uint32_t const frameNo,
                      IMetadata const& halMetadata)
                      -> int32_t;
  virtual auto preReconfigure(
                      int32_t const& sensorId,
                      uint32_t const frameNo)
                      -> int32_t;
  virtual auto flush(
                      int32_t const& sensorId)
                      -> void;
  virtual auto configSensor(
                      int32_t const& sensorId,
                      uint32_t const frameNo,
                      IMetadata const& halMetadata)
                      -> int32_t;
  virtual auto configSensor(
                      int32_t const& sensorId)
                      -> int32_t;
  // get statistic size by specific sensor.
  virtual auto getStatisticSize(
                      int32_t const& sensorId,
                      StatisticSize& statisticSize)
                      -> void;
  // SyncHelper interface
  virtual auto informInflight(
                      int32_t const& sensorId,
                      bool isInflight)
                      -> int32_t;
  // [Legacy] ISyncHelper functionality
  virtual auto frameUpdated(
                      SyncResultOutputParams& output,
                      SyncResultInputParams const& input)
                      -> int32_t;
  virtual auto triggerConfigJob(
                      int32_t const& sensorId,
                      uint32_t const frameNo,
                      const IMetadata &appMetadata,
                      const IMetadata &halMetadata)
                      -> int32_t;
  virtual auto prepareEnqJob(
                      uint32_t const sensorId,
                      uint32_t const frameNo,
                      IMetadata & halMetadata,
                      bool& isNotSetExp)
                      -> pipemgr::isp7::FrameSyncSwitch;
  virtual auto prepareEnqJob(
                      uint32_t const sensorId)
                      -> pipemgr::isp7::FrameSyncSwitch;
  // [Legacy] ISyncHelper functionality
  virtual auto preFlush(
                      int32_t const& sensorId)
                      -> void;
  virtual auto notifyDrop(
                      SyncResultInputParams const& input)
                      -> int32_t;
  /*
   * get node information
   * public  : MW node
   * private : P1 internal node
   */
  virtual auto getAllPrivateNodeInfos(
                      uint32_t const sensorId,
                      PrivateDma const nodeId)
                      -> ModeMap<ChannelMap<std::shared_ptr<NodeInfo>>>;
  virtual auto notifyByRawSwitchFrom(int32_t const sensorId,
                                     uint32_t const frameNo) -> void;
  virtual auto waitByRawSwitchTo(int32_t const sensorId,
                                 uint32_t const frameNo) -> void;
  virtual auto notifyResumeDone(uint32_t const sensorId) -> void;
  virtual auto notifySuspend(uint32_t const sensorId) -> void;
  virtual auto notifyRelease(uint32_t const sensorId,
                             uint32_t const frameNo) -> void;
  virtual auto notifySOF(uint32_t const sensorId,
                         uint64_t const timestamp) -> void;
  virtual auto isNeedReturnOK(uint32_t const sensorId,
                              uint32_t const frameNo) -> bool;
  virtual auto isResumeOK(uint32_t const sensorId,
                          uint32_t const frameNo) -> void;
  virtual auto notifyBreakFrameSync(
                      const uint32_t sensorId)
                      -> int32_t;
  virtual auto waitUntilRawSwitchOnDeqDone(uint32_t const offSensorId,
                                           uint32_t const frameNo) -> void;
  virtual auto getLastSyncSwitchStatus(uint32_t const sensorId)
      -> pipemgr::isp7::FrameSyncSwitch;
  virtual auto updateCamctrlFrameSyncMode(
      uint32_t const sensorId,
      const pipemgr::isp7::FrameSyncSwitch mode)
      -> void;
  virtual auto isNotifySof(uint32_t const sensorId) -> bool;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_ICAMCOORDINATORAGENT_H_
