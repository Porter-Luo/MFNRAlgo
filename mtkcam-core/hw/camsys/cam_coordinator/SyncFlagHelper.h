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

#ifndef HW_CAMSYS_CAM_COORDINATOR_SYNCFLAGHELPER_H_
#define HW_CAMSYS_CAM_COORDINATOR_SYNCFLAGHELPER_H_
//
#include <deque>
#include <mutex>
#include <memory>
#include <set>
#include <unordered_map>
#include <tuple>
#include <vector>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "hw/camsys/cam_deliver/FrameContext.h"
//
using NSCam::camsys::pipemgr::isp7::NO_SENSOR;
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class SyncFlagHelper {
 public:
  SyncFlagHelper(
              const int32_t logLevel,
              const std::set<uint32_t>& sensorList,
              const SensorMap<camcoordinator::SyncMode>& unalignSyncModeMap,
              const SensorMap<camcoordinator::SyncMode>& alignSyncModeMa,
              const SensorMap<camcoordinator::SyncMode>& lowFpsSyncModeMap,
              const SensorMap<bool>& needCheckSofMap,
              const uint32_t timeStampAlignDiff);
  auto notifySOF(
              const uint32_t sensorId,
              const uint64_t& timestamp)
              -> void;
  auto getSyncSwitch(
              const uint32_t caller,
              const uint32_t frameNo,
              const bool isExposureBaseOn,
              const bool isForcedFrameSyncOff,
              const std::set<uint32_t>& needEnqList,
              const SensorMap<ActiveState>& activeStateMap,
              const std::set<uint32_t>& lowFpsSensorList,
              const std::set<uint32_t>& actualSyncList,
              const bool isFrameSync,
              SensorMap<pipemgr::isp7::FrameSyncSwitch>& frameSyncModeMap,
              bool& isNotSetExp)
              -> pipemgr::isp7::FrameSyncSwitch;
  auto getSyncSwitch(
              const uint32_t caller)
              -> pipemgr::isp7::FrameSyncSwitch;
  auto supervisePerformance(
              const uint32_t caller,
              const uint32_t frameNo,
              const std::set<uint32_t>& actualSyncList,
              const SensorMap<ActiveState>& activeStateMap,
              const SensorMap<pipemgr::isp7::FrameSyncSwitch>& frameSyncModeMap,
              const std::set<uint32_t>& lowFpsSensorList)
              -> void;
  auto getLastSensorSyncMode(
              const uint32_t sensorId)
              -> pipemgr::isp7::FrameSyncSwitch;
  auto updateCamctrlFrameSyncMode(
              const uint32_t sensorId,
              const pipemgr::isp7::FrameSyncSwitch mode)
              -> void;
  auto isNotifySof(
              const uint32_t inSensorId)
              -> bool;
  auto queryIsOneOfSensorNormalSe()
              -> bool;
  auto notifyDrop(
              const uint32_t sensorId)
              -> void;

 private:
  auto checkTimeStampBehavior(
              const uint32_t sensorId,
              const uint32_t frameNo,
              const std::set<uint32_t>& needEnqList,
              const SensorMap<ActiveState>& activeStateMap,
              const std::set<uint32_t>& lowFpsSensorList,
              const bool isFrameSync)
              -> void;
  auto syncFlagDecider(
              const uint32_t sensorId,
              const uint32_t frameNo,
              const bool isForcedFrameSyncOff,
              const std::set<uint32_t>& lowFpsSensorList)
              -> pipemgr::isp7::FrameSyncSwitch;
  auto isTimeStampDiffLargerThan(
              const std::vector<uint64_t> &vTimeStamp,
              const uint64_t& tolerance)
              -> bool;
  auto getTimeStamp(
              const std::set<uint32_t>& list,
              const std::set<uint32_t>& lowFpsSensorList)
              -> std::vector<uint64_t>;

 private:
  std::mutex mLock;
  std::mutex mSofLock;

  uint32_t mTimeStampAlignDiff = 0;
  bool mIsNeedCheckEnqTimestamp = true;
  bool mIsEnqTimestampAlign = false;
  // update in getSyncSwitch
  uint32_t lastResumeSensorId = NO_SENSOR;

  // sync mode before vsync timestamp align
  SensorMap<camcoordinator::SyncMode> mTimeStampUnalignSyncModeMap;
  // sync mode after vsync timestamp align
  SensorMap<camcoordinator::SyncMode> mTimeStampAlignSyncModeMap;
  // sync mode for low fps sensor
  SensorMap<camcoordinator::SyncMode> mLowFpsSyncModeMap;

  SensorMap<uint64_t> mSOFMap;
  SensorMap<bool> mNeedCheckSofMap;
  SensorMap<pipemgr::isp7::FrameSyncSwitch> mCurrentSyncModeMap;
  SensorMap<pipemgr::isp7::FrameSyncSwitch> mCamCtrlSyncModeMap;
  // <sensorId>
  std::set<uint32_t> mCurrentNeedEnqList;
  // <sensorId>
  std::set<uint32_t> mCurrentLowFpsList;
  // <onSensorId, streamSensor, isNotify, resumeFrameNo>
  std::tuple<uint32_t, uint32_t, bool, uint32_t> mWaitSofComingInfo =
      std::make_tuple(NO_SENSOR, NO_SENSOR, true, 0);

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_SYNCFLAGHELPER_H_
