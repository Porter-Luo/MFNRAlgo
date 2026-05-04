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

#ifndef HW_CAMSYS_CAM_DELIVER_CAMDELIVERGUARD_H_
#define HW_CAMSYS_CAM_DELIVER_CAMDELIVERGUARD_H_
//
#include <map>
#include <mutex>
#include <memory>
#include <set>
#include <unordered_map>
#include <vector>
//
#include "hw/camsys/cam_coordinator/CamsysManager.h"
#include "hw/camsys/cam_deliver/FrameContext.h"
#include "hw/camsys/cam_deliver/FrameContextPool.h"
//
#include "mtkcam-core/hw/camsys/cam_deliver/IReqJob.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
//

using NSCam::camsys::pipemgr::isp7::IRequestLicense;
using NSCam::camsys::pipemgr::isp7::IPipeMgr;
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class CamDeliverGuard {
 public:
  explicit CamDeliverGuard(const int32_t logLevel);

 public:
  auto setFrameContextPool(
      std::shared_ptr<FrameContextPool> pFCPool)
  -> void {
    mpFCPool = pFCPool;
  }

  auto configure()
  -> void;

  auto wait(
      const SensorId_T sensorId,
      const uint32_t frameNo,
      bool isConfigJob)
  -> void;

  auto enquing(
      const SensorId_T id,
      const uint32_t frameNo)
  -> void;

  auto finished(
      const SensorId_T id,
      const uint32_t frameNo,
      bool isConfigJob)
  -> void;

  auto breakFrameSync(
      const uint32_t caller,
      const std::set<uint32_t> vFrameNo)
  -> uint32_t;

  auto drop(
      const SensorId_T id,
      const uint32_t frameNo)
  -> void;

  auto isPreviousSyncFrameFinished(
      const SensorId_T sensorId,
      const uint32_t frameNo)
  -> bool;

  auto waitOffSensorPreviousFrameEnqued(
      const SensorId_T sensorId,
      const uint32_t frameNo)
  -> bool;

  auto waitUntilEnquingDone(
      const SensorId_T sensorId)
  -> int32_t;

  auto getEnquedSyncFrames(
      const SensorId_T sensorId)
  -> std::set<uint32_t>;

  auto getSyncFrames(
      const SensorId_T sensorId)
  -> std::set<uint32_t>;

  auto setConfigured(
      const SensorId_T sensorId,
      const uint32_t frameNo)
  -> void;

  std::mutex mLock;
  std::condition_variable mCV;

  std::mutex mWaitEmptyLock;
  std::condition_variable mWaitEnquingEmptyCV;

  std::shared_ptr<FrameContextPool> mpFCPool;

 private:
  int32_t mLogLevel = 0;
};

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_CAM_DELIVER_CAMDELIVERGUARD_H_
