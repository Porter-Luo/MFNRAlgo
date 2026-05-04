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

#ifndef HW_CAMSYS_RESOURCE_DECISION_CLIENT_GENERATOR_TRYBUILDPARAMGENERATORBASIC_H_
#define HW_CAMSYS_RESOURCE_DECISION_CLIENT_GENERATOR_TRYBUILDPARAMGENERATORBASIC_H_
//
#include <mutex>
#include <memory>
#include <vector>
#include <deque>
#include <unordered_map>
#include <utility>
#include <set>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
#include "mtkcam-core/hw/camsys/resource_decision/ITryBuildParamGenerator.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

using TryBuildStatus = IResourceDecisionClient::TryBuildStatus;

class TryBuildParamGeneratorBasic : public ITryBuildParamGenerator {
 public:
  TryBuildParamGeneratorBasic(
    int32_t const& logLevel,
    uint32_t const& specifiedRawNum,
    uint32_t const& optimalFreq,
    bool const& is2chPlatform)
    : mLogLevel(logLevel), mSpecifiedRawNum(specifiedRawNum),
      mOptimalIspFreq(optimalFreq), mbIs2chPlatform(is2chPlatform) {}
  virtual ~TryBuildParamGeneratorBasic();

  auto init(InitInfo const& initInfo)
  -> bool override;

  auto getTryBuildResource()
  -> std::shared_ptr<TryBuildParam> override;

  auto updateTryBuildResult(
    int32_t const& status,
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    TryBuildSuggestion const& tryBuildSuggest)
  -> int32_t override;

  auto appendSetting(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    uint8_t const& raws,
    Bin const& bin = BIN_AUTO,
    HardwareMode const& hwMode = HARDWARE_MODE_DEFAULT,
    uint32_t const& slbSize = 0)
  -> int32_t override;

  // query final hwSetting decision based on tryBuild result
  auto getHwSettingDecisionResult(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> ResourceInfoParam override;

 protected:
  // Parse bin mode, if w/o specified, init bin as BIN_OFF for try
  auto parseBinMode(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    Bin const& bin)
  -> Bin;

  // Parse hwMode & slb size, if w/o specified, try both OTF & DC
  // Note: slb buffer size is required only for DC mode, else return 0
  auto parseHwMode(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    HardwareMode const& hwMode)
  -> std::vector<std::pair<HardwareMode, uint32_t>>;

  // Query strongest raw from input raws, if bInverse=true, take weakest
  auto getStrongestRaw(
    uint8_t const& raws,
    bool const& bInverse = false)
  -> uint8_t;

  // query if all qualified hwMode is tried for input <id, mode>
  auto isAllPossibleHwModeFailed(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> bool;

  auto calculateRawNum(uint8_t raws)
  -> uint32_t;

  // hwSetting decision based on tryBuild result (freq) => raws & hwMode
  auto triggerHwSettingDecision()
  -> bool;

  // unify raws decision for each sensor
  auto unifyRawDecision(
    SensorId_T const& sensorId,
    std::set<uint8_t> const& rawsList) -> bool;

 protected:
  std::mutex mLock;
  int32_t mLogLevel = 0;
  int32_t mPlatformNum = PLATFORM_NUM;
  SessionType mSessionType = SESSION_TYPE_NONE;
  uint32_t mSpecifiedRawNum = 0;
  uint32_t mOptimalIspFreq = 0;
  bool mbTryBuildProcessOngoing = false;
  bool mbIs2chPlatform = false;
  // Queue: the settings that need TryBuild => try by the order of queue
  std::deque<std::shared_ptr<TryBuildParam>> mTryBuildQueue;
  SensorMap<ModeMap<std::vector<TryBuildResult>>> mResultMap;
  SensorMap<ModeMap<std::vector<ResourceInfoParam>>> mFailedParamMap;
  // TryBuildParam to apply
  std::shared_ptr<TryBuildParam> mPreviousTryBuildSetting;
  // Look-up table of specified hw setting for each <sensorId, modeList>
  SensorMap<std::set<Mode_T>> mSpecifiedBinTable;
  SensorMap<std::set<Mode_T>> mSpecifiedHwModeTable;
  SensorMap<uint8_t> mAppliedRawsMap;
  SensorMap<ModeMap<uint32_t>> mSlbSizeMap;
  // final resource decision table
  SensorMap<ModeMap<ResourceInfoParam>> mFinalDecisionTable;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_CLIENT_GENERATOR_TRYBUILDPARAMGENERATORBASIC_H_
