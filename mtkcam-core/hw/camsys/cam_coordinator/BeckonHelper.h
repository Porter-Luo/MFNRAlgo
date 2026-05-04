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

#ifndef HW_CAMSYS_CAM_COORDINATOR_BECKONHELPER_H_
#define HW_CAMSYS_CAM_COORDINATOR_BECKONHELPER_H_
//
#include <mutex>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "hw/camsys/cam_deliver/FrameContext.h"
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class BeckonHelper {
 public:
  BeckonHelper(
              const int32_t logLevel,
              const std::set<uint32_t>& allSensorList);
  auto notifySOF(
              const uint32_t sensorId,
              const uint64_t& timestamp,
              const bool isVsyncSync,
              const bool isFrameExt,
              const bool isOneOfSensorNormalSe)
              -> void;
  auto isNeedReturnOK(
              const uint32_t sensorId,
              const uint32_t frameNo,
              const uint32_t enqP1Count,
              const bool isTimestampAlign)
              -> bool;
  auto isResumeOK(
              const uint32_t sensorId,
              const uint32_t frameNo)
              -> void;
  auto notifyRequestCome(
              const uint32_t caller,
              const uint32_t frameNo,
              const uint32_t masterId,
              const SensorMap<ActiveState>& activeStateMap,
              const std::set<uint32_t>& suspendSensorList)
              -> void;
  auto notifyInformInflight(
              const uint32_t caller,
              const bool isInflight)
              -> void;
  auto flush(
              const uint32_t sensorId)
              -> void;

 private:
  auto setSOF(
              const uint32_t sensorId,
              const uint64_t& timestamp)
              -> void;
  auto returnOkFalseCase(
              const uint32_t sensorId)
              -> void;
  auto secondSofBehavior(
              const uint32_t sensorId)
              -> void;
  auto firstSofBehavior(
              const uint32_t sensorId,
              const bool isOneOfSensorNormalSe)
              -> void;
  auto isTimeStampDiffLargerThan(
              const uint32_t caller,
              const uint32_t masterId,
              const uint64_t& tolerance)
              -> bool;
  auto getAwaitTargetSensorMap(
              const uint32_t targetCaller)
              // map<sensorId, targetSensorId>
              -> SensorMap<uint32_t>;
  auto getIsRequestCome(
              const uint32_t sensorId)
              -> bool;
  auto getCurrentResumeOrder(
              const SensorMap<ActiveState>& activeStateMap)
              -> uint32_t;
  auto updateVsyncSync(
              const bool isVsyncSync)
              -> void;
  auto tryNotifyResumeOk(
              const uint32_t notifySensorId)
              -> bool;

 private:
  enum ResumeSofState {
    NO_CONTROL,
    CHECK_FIRST_SOF,
    WAIT_SECOND_SOF,
    WAIT_OPPOSITE_REQUEST,
    WAIT_OPPOSITE_SOF,
    WAIT_FRAMESYNC
  };

  #define otherSensors (0xFFFF)

  struct ResumeStatus {
    // maybe will be used for 3 streaming
    auto setResumeOrder(
        const uint32_t num)
        -> void {
      resumeOrder = num;
    }
    auto getResumeOrder() const
        -> uint32_t {
      return resumeOrder;
    }
    auto setTargetSensorResumeSofState(
        const uint32_t targetSensorId,
        const ResumeSofState status)
        -> void {
      setTargetSensorId(targetSensorId);
      setResumeSofState(status);
    }
    auto setTargetSensorResumeSofState(
        const uint32_t resumeOrder,
        const uint32_t targetSensorId,
        const ResumeSofState status)
        -> void {
      setResumeOrder(resumeOrder);
      setTargetSensorId(targetSensorId);
      setResumeSofState(status);
    }
    auto setResumeSofState(
        const ResumeSofState status)
        -> void {
      resumeSofState = status;
    }
    auto getResumeSofState()
        -> ResumeSofState {
      return resumeSofState;
    }
    auto setTargetSensorId(
        const uint32_t sensorId)
        -> void {
      targetSensorId = sensorId;
    }
    auto getTargetSensorId()
        -> uint32_t {
      return targetSensorId;
    }
    auto setNoControl()
        -> void {
      setTargetSensorResumeSofState(0xFF, ResumeSofState::NO_CONTROL);
    }

    ResumeSofState resumeSofState = ResumeSofState::NO_CONTROL;
    uint32_t targetSensorId = 0xFF;
    uint32_t resumeOrder = 0;
  };

  enum RequestState {
    NO_SETTING = 0,
    REQUEST_COME,
    SOF_COME
  };

  std::string toString(ResumeStatus status) {
    const auto& resumeSofState = status.getResumeSofState();
    std::ostringstream oss;
    switch (resumeSofState) {
      case NO_CONTROL:
        oss << "NO_CONTROL";
        break;
      case CHECK_FIRST_SOF:
        oss << "CHECK_FIRST_SOF(" << status.getTargetSensorId() << ")";
        break;
      case WAIT_SECOND_SOF:
        oss << "WAIT_SECOND_SOF(" << status.getTargetSensorId() << ")";
       break;
      case WAIT_OPPOSITE_REQUEST:
        oss << "WAIT_OPPOSITE(" << status.getTargetSensorId() << ")_REQUEST";
        break;
      case WAIT_OPPOSITE_SOF:
        oss << "WAIT_OPPOSITE(" << status.getTargetSensorId() << ")_SOF";
        break;
      case WAIT_FRAMESYNC:
        oss << "WAIT_FRAMESYNC(" << status.getTargetSensorId() << ")";
        break;
      default:
        oss << "UNKNOWN(" << resumeSofState << ")";
        break;
    }
    return oss.str();
  }

 private:
  std::mutex mLock;
  std::mutex mSofLock;

  std::condition_variable mbBlockingResumeOkCV;

  std::shared_ptr<pipemgr::isp7::IPipeMgr> mpPipeMgr;

  SensorMap<uint64_t> mSOFMap;

  SensorMap<ResumeStatus> mResumeStatus;
  SensorMap<RequestState> mRequestStateMap;
  bool mbNeedReturnOk = false;
  bool mbNeedReturnOkStart = false;
  uint32_t mSofWaitingTolerance = 0;
  // update during notifyRequestCome
  uint32_t mMasterId = 0xFF;
  bool mIsVsyncSync = false;
  SensorMap<bool> mIsFrameExtMap;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_COORDINATOR_BECKONHELPER_H_
