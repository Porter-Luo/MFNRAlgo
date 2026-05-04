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

#ifndef HW_CAMSYS_CAM_COORDINATOR_PERFORMANCEHELPER_H_
#define HW_CAMSYS_CAM_COORDINATOR_PERFORMANCEHELPER_H_
//
#include <unordered_map>
#include <mutex>
#include <memory>
#include <vector>
#include <set>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "hw/camsys/cam_deliver/FrameContext.h"
#include "BeckonHelper.h"
#include "SyncFlagHelper.h"
#include "FrameSyncManager.h"
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class PerformanceHelper {
 public:
  PerformanceHelper(
              const int32_t logLevel,
              const std::set<uint32_t>& allSensorList,
              const SensorMap<camcoordinator::SyncMode>& unalignSyncModeMap,
              const SensorMap<camcoordinator::SyncMode>& alignSyncModeMap,
              const SensorMap<camcoordinator::SyncMode>& lowFpsSyncModeMap);

  auto notifySOF(
              const uint32_t sensorId,
              const uint64_t& timestamp,
              const bool isSuspendOrOff) -> void;
  auto isNeedReturnOK(
              const uint32_t sensorId,
              const uint32_t frameNo,
              const uint32_t enqP1Count) -> bool;
  auto isResumeOK(
              const uint32_t sensorId,
              const uint32_t frameNo) -> void;
  auto notifyRequestCome(
              const uint32_t caller,
              const uint32_t frameNo,
              const std::shared_ptr<const FrameContext> pFc,
              const std::set<uint32_t>& suspendSensorList)
              -> void;
  auto notifyInformInflight(
              const uint32_t caller,
              const bool isInflight)
              -> void;
  auto flush(
              const uint32_t sensorId)
              -> void;
  auto notifyDrop(
              const uint32_t sensorId)
              -> void;
  auto frameUpdated(
              const uint32_t frameNo)
              -> void;
  auto getSyncSwitch(
              const uint32_t sensorId,
              const uint32_t frameNo,
              const std::shared_ptr<const FrameContext> pFc,
              const IMetadata& halMetadata,
              bool& isNotSetExp)
              -> pipemgr::isp7::FrameSyncSwitch;
  auto getSyncSwitch(
              const uint32_t sensorId)
              -> pipemgr::isp7::FrameSyncSwitch;
  auto setIsEnqFrameSync(
              const uint32_t caller,
              const uint32_t frameNo,
              const std::shared_ptr<const FrameContext> pFc)
              -> bool;
  auto isBindFd(
              const uint32_t caller,
              const uint32_t frameNo,
              const std::shared_ptr<const FrameContext> pFc)
              -> bool;
  auto updateReconfigInfo(
              const uint32_t caller,
              const uint32_t frameNo,
              const std::shared_ptr<const FrameContext> pFc)
              -> void;
  auto getLastSensorSyncMode(
              const uint32_t sensorId)
              -> pipemgr::isp7::FrameSyncSwitch;
  auto updateCamctrlFrameSyncMode(
              const uint32_t sensorId,
              const pipemgr::isp7::FrameSyncSwitch mode)
              -> void;
  auto isNotifySof(
              const uint32_t sensorId)
              -> bool;

 private:
  std::shared_ptr<BeckonHelper> mpBeckonHelper;
  std::shared_ptr<SyncFlagHelper> mpSyncFlagHelper;
  std::shared_ptr<FrameSyncManager> mpFrameSyncManager;

 private:
  int32_t mLogLevel = 0;
  bool mEnableSupervisePerformance = false;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_PERFORMANCEHELPER_H_
