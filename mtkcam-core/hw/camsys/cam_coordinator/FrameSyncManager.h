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

#ifndef HW_CAMSYS_CAM_COORDINATOR_FRAMESYNCMANAGER_H_
#define HW_CAMSYS_CAM_COORDINATOR_FRAMESYNCMANAGER_H_
//
#include <deque>
#include <mutex>
#include <memory>
#include <set>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "hw/camsys/cam_deliver/FrameContext.h"

#define SOF_INITIAL_VALUE (0)
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class FrameSyncManager {
 public:
  FrameSyncManager(
              const int32_t logLevel,
              const std::set<uint32_t>& sensorList,
              const SensorMap<bool>& needCheckSofMap,
              const uint32_t timeStampAlignDiff);
  auto setIsEnqFrameSync(
              const uint32_t caller,
              const uint32_t frameNo,
              const std::set<uint32_t>& mwSyncList,
              const std::set<uint32_t>& lowFpsSensorList)
              -> bool;
  // For BeckonHelper to decide isNeedReturnOK
  // singleCam or timestamp align, !returnOk
  auto queryIsEnqFrameSync()
              -> bool;
  auto isBindFd(
              const uint32_t caller,
              const uint32_t frameNo,
              const std::set<uint32_t>& needEnqList,
              const std::set<uint32_t>& mwSyncList,
              const std::set<uint32_t>& lowFpsSensorList,
              const SensorMap<ActiveState>& activeStateMap)
              -> bool;
  auto updateReconfigInfo(
              const uint32_t caller,
              const uint32_t frameNo,
              const bool isReconfig,
              const uint32_t streamingNum,
              const SensorMap<ActiveState>& activeStateMap)
              -> void;
  auto frameUpdated(
              const uint32_t frameNo)
              -> void;
  auto notifySOF(
              const uint32_t sensorId,
              const uint64_t& timestamp)
              -> void;
  auto notifyRequestCome(
              const uint32_t caller,
              const uint32_t frameNo,
              const SensorMap<ActiveState>& activeStateMap,
              const std::set<uint32_t>& mwSyncList,
              const std::set<uint32_t>& lowFpsSensorList)
              -> void;
  auto setIsVsyncSync(
              const uint32_t caller)
              -> bool;
  auto queryIsVsyncSync()
              -> bool;
  auto queryIsFrameExt(
              const uint32_t caller)
              -> bool;
  auto notifyInformInflight(
              const uint32_t caller,
              const bool isInflight)
              -> void;

 private:
  auto checkDuringSeamless(
              const uint32_t caller,
              const uint32_t frameNo)
              -> bool;
  auto getIsFrameExtDone(
              const std::set<uint32_t>& list)
              -> bool;
  auto queryFrameExt(
              const uint32_t resumeSensorId)
              -> uint32_t;
  auto getTimeStamp(
              const std::set<uint32_t>& list,
              const std::set<uint32_t>& lowFpsSensorList)
              -> std::vector<uint64_t>;
  auto isTimeStampDiffLargerThan(
              const std::vector<uint64_t> &vTimeStamp,
              const uint64_t& tolerance)
              -> bool;

 private:
  std::mutex mLock;
  std::mutex mSofLock;

  std::shared_ptr<pipemgr::isp7::IPipeMgr> mpPipeMgr;

  uint32_t mTimeStampAlignDiff = 0;
  // for checking frameSync
  bool mIsEnqFrameSync = false;
  // for binding FD
  bool mIsBindFd = false;
  bool mIsNeedCheckEnqTsForFd = true;
  // to notify the other sensors frameSync
  bool mIsVsyncSync = false;


  SensorMap<uint64_t> mSOFMap;
  SensorMap<bool> mNeedCheckSofMap;
  // record if timestamp align without frame extension,
  // update in notifySOF
  // <sensorId, frameExt>
  SensorMap<uint32_t> mFrameExtMap;
  SensorMap<uint32_t> mResumeSOFCount;
  // <frame>
  std::set<uint32_t> mSeamlessReqUnDeqList;
  // <sensorId>
  // for VsyncSync (sendMw time)
  std::set<uint32_t> mMwFrameSyncList;
  // for VsyncSync (sendMw time)
  std::set<uint32_t> mSendMwLowFpsSensorList;
  // <sensorId>
  std::set<uint32_t> mEnqNeedEnqList;
  // <sensorId>
  std::set<uint32_t> mEnqLowFpsSensorList;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_FRAMESYNCMANAGER_H_
