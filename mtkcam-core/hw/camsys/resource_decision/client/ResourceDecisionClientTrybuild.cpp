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

#define LOG_TAG "MtkCam/ResourceDecisionClientTrybuild"
//
#include "hw/camsys/resource_decision/client/ResourceDecisionClientTrybuild.h"
//
#include <vector>
#include <utility>
#include <mutex>
#include <memory>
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

namespace NSCam {
namespace camsys {
namespace camcoordinator {

/******************************************************************************
 *
 ******************************************************************************/
ResourceDecisionClientTrybuild::ResourceDecisionClientTrybuild(
    uint32_t const& clientId,
    std::vector<SensorId_T> const& sensorIds,
    std::shared_ptr<ResourceDecisionImp> pDecision)
    : ResourceDecisionClientBase(clientId, sensorIds, pDecision) {}
/******************************************************************************
 *
 ******************************************************************************/
ResourceDecisionClientTrybuild::~ResourceDecisionClientTrybuild() {
  std::lock_guard<std::mutex> _lk(mLock);
  MY_LOGD_IF(mLogLevel, "~dtor");
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientTrybuild::startConfiguration(
    SensorMap<SensorData> const& dataMap,
    int32_t const& pipId) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  MY_LOGD_IF(mLogLevel, "+");
  // for tryBuild case: all raws are applied for tryBuild
  auto availableRaws = mpDecision->queryTotalRaws();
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
auto ResourceDecisionClientTrybuild::getResource(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    ResourceInfoParam& infoParam) -> bool {
  std::lock_guard<std::mutex> _lk(mLock);
  auto const& [raws, bin, hwMode, slbSize, camsvPixelMode] = infoParam =
    mpResourceInfoTable->getResourceInfo(sensorId, sensorMode);
  if (mpResourceInfoTable->isSpecialScenario()) {
    infoParam.raws = mpResourceInfoTable->getSpecialScenarioRaws(sensorId);
    MY_LOGD_IF(mLogLevel, "Special scenario case, assign specified raws: %u",
               infoParam.raws);
  } else if (mbIsRawSwitch) {
    // For Raw Switch in TryBuild time, return default raw: RAW_A
    infoParam.raws = RAW_A;
    MY_LOGD_IF(mLogLevel, "Raw switch case, assign default raw: RAW_A");
  } else {
    CAM_ULOGM_ASSERT(raws > 0, "Invalid raw for Id(%u), Mode(%d), check!",
                    sensorId, sensorMode);
    // validate raw distribution: two sensors applying same raws
    for (auto const& id : mSensorIds) {
      if (id != sensorId) {
        auto const& compareRaws = mpResourceInfoTable->getCurrentRaws(id);
        CAM_ULOGM_ASSERT((raws & compareRaws) == 0,
          "Assigned raws(%u) for id(%u), but raws(%u) is applied by id(%u)",
          raws, sensorId, compareRaws, id);
      }
    }
  }
  MY_LOGD_IF(mLogLevel, "Decision: SensorId(%u), Mode(%d), "
    "Raws(%u), Bin(%d), HwMode(%u), slb(%u), camsvPixelMode(%u)",
    sensorId, sensorMode, infoParam.raws, bin, hwMode, slbSize, camsvPixelMode);
  return true;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientTrybuild::arrangeResource(
    std::vector<SensorId_T> const& offSensors __unused,
    std::vector<SensorId_T> const& onSensors __unused) -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  MY_LOGE("Unexpected operation for Trybuild Client, return");
  return -1;
}
/******************************************************************************
 *
 ******************************************************************************/
auto ResourceDecisionClientTrybuild::endConfiguration()
    -> int32_t {
  std::lock_guard<std::mutex> _lk(mLock);
  mbConfigurationOngoing = false;
  MY_LOGD("TryBuild Client, return directly");
  return 0;
}
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
