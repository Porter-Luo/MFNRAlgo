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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "MtkCam/ResourceDecisionClient"
//
#include "hw/camsys/resource_decision/client/ResourceDecisionClient.h"
//
#include <vector>
#include <utility>
#include <mutex>
#include <memory>
#include <deque>
#include <string>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Log.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "hw/camsys/resource_decision/ResourceDecisionImp.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P1_SYNCHELPER);

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) \
  CAM_ULOGMV("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
#define MY_LOGD(fmt, arg...) \
  CAM_ULOGMD("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
#define MY_LOGI(fmt, arg...) \
  CAM_ULOGMI("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
#define MY_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
#define MY_LOGE(fmt, arg...) \
  CAM_ULOGME("[%s][U:%u] " fmt, __FUNCTION__, mId, ##arg)
//
#define MY_LOGV_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGV(__VA_ARGS__); } }while(0)
#define MY_LOGD_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGD(__VA_ARGS__); } }while(0)
#define MY_LOGI_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGI(__VA_ARGS__); } }while(0)
#define MY_LOGW_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGW(__VA_ARGS__); } }while(0)
#define MY_LOGE_IF(cond, ...)  \
     do { if ( (cond) ) { MY_LOGE(__VA_ARGS__); } }while(0)

using NSCam::camsys::pipemgr::isp7::NO_SENSOR;
namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
ResourceDecisionClient::ResourceDecisionClient(
    uint32_t const& clientId,
    std::vector<SensorId_T> const& sensorIds,
    std::shared_ptr<ResourceDecisionImp> pDecision)
    : ResourceDecisionClientBase(clientId, sensorIds, pDecision) {}
/******************************************************************************
 *
 ******************************************************************************/
ResourceDecisionClient::~ResourceDecisionClient() {
  std::lock_guard<std::mutex> _lk(mLock);
  if (mbIsRawSwitch) {
    // reset resourceInfo table status due to cached mechanism
    for (auto const& sensorId : mSensorIds) {
      mpResourceInfoTable->freeCurrentRaws(sensorId);
    }
  }
  // release resources
  mpDecision->releaseRaws(mTotalRaws);
  MY_LOGD_IF(mLogLevel, "~dtor");
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClient::startConfiguration(
    SensorMap<SensorData> const& dataMap,
    int32_t const& pipId) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  MY_LOGD_IF(mLogLevel, "+");
  // start config, lock resource decision to prevent repeated raw decision
  mpDecision->lock(mId);
  // query for available raws
  auto availableRaws = mpDecision->queryAvailableRaws();
  CAM_ULOGM_ASSERT(availableRaws != 0,
                  "No available raws for clientId(%d)", mId);
  // process: evaluate resource, init resource table and trybuild queue
  config(dataMap, availableRaws, pipId);
  MY_LOGD_IF(mLogLevel, "-");
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClient::arrangeResource(
    std::vector<SensorId_T> const& offSensors,
    std::vector<SensorId_T> const& onSensors) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  if (!mbIsRawSwitch) {
    CAM_ULOGM_ASSERT(offSensors.size() == 0,
                     "Non Raw Switch Case with offSensors is unexpected");
    return 0;
  }
  /**
   * Assumption & Limitations for "NORMAL" Raw Switch Case:
   * 1. All raws could be treated equally
   * 2. SensorMode requires multiple raws is not allowed
   * => for special cases: run ScenarioTable flow
   */
  auto getAvailableRaws = [this](uint32_t const& rawsNum) {
    uint8_t targetRawBits = 0;
    // target encoded raw bits
    switch (rawsNum) {
      case 1:
        targetRawBits = 0b001;
        break;
      case 2:
        targetRawBits = 0b011;
        break;
      case 3:
        targetRawBits = 0b111;
        break;
      default:
        CAM_ULOGM_ASSERT(false, "Invalid target rawNum(%u)", rawsNum);
    }
    uint8_t availableRaws = mAvailableRaws;
    for (uint32_t bit=0; availableRaws > 0; bit++, availableRaws >>=1) {
      if ((availableRaws & targetRawBits) > 0) {
        return (targetRawBits << bit);
      }
    }
    CAM_ULOGM_ASSERT(false, "no possible raws(%u) for target rawNum(%u)",
      static_cast<uint32_t>(mAvailableRaws), rawsNum);
    return 0;
  };
  // OffSensors: free resources
  std::deque<uint8_t> freedRaws;
  for (auto const& sensorId : offSensors) {
    // free occupied raw
    auto const& raws = mpResourceInfoTable->getCurrentRaws(sensorId);
    mAvailableRaws |= raws;
    mpResourceInfoTable->freeCurrentRaws(sensorId);
    MY_LOGD("SensorId(%u) off, free raws(%u)", sensorId, raws);
  }
  // OnSensors: acquire resources
  for (auto const& sensorId : onSensors) {
    auto const& currentRaws = mpResourceInfoTable->getCurrentRaws(sensorId);
    if (currentRaws > 0) {
      MY_LOGW("Id(%u) is already on with raws(%u), maybe appendSetting, skip!",
              sensorId, currentRaws);
      mpResourceInfoTable->assignCurrentRaws(sensorId, currentRaws);
      continue;
    }
    if (mpResourceInfoTable->isSpecialScenario()) {
      // For special scenario cases: follow scenarioTable
      auto const& raws = mpResourceInfoTable->getSpecialScenarioRaws(sensorId);
      CAM_ULOGM_ASSERT((raws & mAvailableRaws) == raws,
        "Table specifiedRaws(%u) is not in mAvailableRaws(%u), check!",
        raws, mAvailableRaws);
      // assign raws & update resourceTable
      mAvailableRaws &= (~raws);
      mpResourceInfoTable->assignCurrentRaws(sensorId, raws);
      MY_LOGD("SensorId(%u) on, follow ScenarioTable raws(%u)", sensorId, raws);
    } else {
      // Normal raw-switch flow
      auto const& raws = getAvailableRaws(1 /* rawsNum */);
      mAvailableRaws &= (~raws);
      mpResourceInfoTable->assignCurrentRaws(sensorId, raws);
      MY_LOGD("SensorId(%u) on, assign free raws(%u)", sensorId, raws);
    }
  }
  return 0;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClient::endConfiguration()
    -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  // get raw decision from trybuild result & acquireRaws from RecDecImp
  CAM_ULOGM_ASSERT(mpDecision->acquireRaws(mId, mTotalRaws),
    "acquireRaws failed, check decision!");
  // configuration done, unlock resource decision
  CAM_ULOGM_ASSERT(mpDecision->unlock(mId),
    "unlocked failed, which is locked by other user, check flow!");
  mbConfigurationOngoing = false;
  return 0;
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
