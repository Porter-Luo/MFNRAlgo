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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#ifndef HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_SYNCHELPER_H_
#define HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_SYNCHELPER_H_

#include <chrono>
#include <memory>
#include <set>
#include <unordered_map>
#include <vector>
#include <map>

#include "mtkcam-core/hw/camsys/cam_coordinator/SyncHelper/ISyncHelper.h"
#include "hw/camsys/cam_coordinator/SyncHelper/ISyncDataUpdater.h"
#include "hw/camsys/cam_coordinator/SyncHelper/SyncQueue.h"
#include "hw/camsys/cam_coordinator/SyncHelper/FrameInfoContainer.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class SyncQueue_ResultCheck_Cb;
/******************************************************************************
 *
 ******************************************************************************/
class Timer {
 public:
  Timer();
  ~Timer();

 public:
  std::chrono::duration<double> getTimeDiff();

 private:
  std::chrono::time_point<std::chrono::system_clock> pre_time;
};
/******************************************************************************
 *
 ******************************************************************************/
class SyncHelper : public virtual ISyncHelper {
 public:
  SyncHelper(uint64_t timestamp,
             bool enableCropOverride,
             CameraInfoMapT const& phyCameraInfos);
  virtual ~SyncHelper();

 public:
  // enroll when frame first sent to CamAgent to avoid timing issue
  auto enrollUpcomingFrame(
    int32_t const sensorId,
    uint32_t const frameNo,
    IMetadata& appMetadata,
    IMetadata& halMetadata)
  -> int32_t override;

  auto notifyDrop(SyncResultInputParams const& input)
  -> int32_t override;

  // hint flush => notify waiting cv & mark drop frames
  auto flush(int32_t const& camId)
  -> void override;

  // notify sensor status: true for suspend
  auto notifySensorStatus(
    uint32_t const& sensorId,
    bool const& bIsSuspend)
  -> int32_t override;

  bool syncResultCheck(SyncResultInputParams const& input,
                       SyncResultOutputParams* output) override;

  bool updateData(SyncDataUpdaterType const& updater_type,
                  SyncData const* data);

 public:
  std::unordered_map<SyncDataUpdaterType, std::unique_ptr<ISyncDataUpdater>>
      mvDataUpdater;

 private:
  // set (frameNo, camId) as updated, and check if all updated => done
  auto updateAndCheckFrameDone(
    uint32_t const& frameNo,
    uint32_t const& camId,
    bool const& hintOnly = false)
  -> void;

 private:
  std::mutex mLock;
  int32_t mLogLevel = 0;
  std::unique_ptr<SyncQueue> mSyncQueue_ResultCheck;
  std::shared_ptr<SyncQueue_ResultCheck_Cb> mSyncQueueCb_ResultCheck = nullptr;
  std::unique_ptr<FrameInfoContainer> mpFrameInfoMap;
  Timer mResultTimer;
  uint64_t mTimestamp = 0;
  bool mEnableCropOverride = false;
  bool mbMasterChangeAssertion = false;
  // <sensorId, bIsSuspend>
  SensorMap<bool> mSuspendSensorMap;
};
/******************************************************************************
 *
 ******************************************************************************/
class SyncQueue_ResultCheck_Cb : public virtual ISyncQueueCB {
 public:
  explicit SyncQueue_ResultCheck_Cb(SyncHelper* p) : mpSyncHelper(p) {}
  virtual ~SyncQueue_ResultCheck_Cb() {}

 public:
  bool onEvent(ISyncQueueCB::Type type,
               SyncDataUpdaterType const& updater_type,
               SyncData const* data) override;

 private:
  bool changeMasterCam(SyncData const* data);

 private:
  SyncHelper* mpSyncHelper = nullptr;
};
/******************************************************************************
 *
 ******************************************************************************/
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_SYNCHELPER_SYNCHELPER_H_
