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

#ifndef HW_CAMSYS_RESOURCE_DECISION_CLIENT_GENERATOR_TRYBUILDPARAMGENERATORPERF_H_
#define HW_CAMSYS_RESOURCE_DECISION_CLIENT_GENERATOR_TRYBUILDPARAMGENERATORPERF_H_
//
#include <mutex>
#include <memory>
#include <set>
#include <vector>
#include <deque>
#include <queue>
#include <unordered_map>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/IResourceDecisionClient.h"
#include "mtkcam-core/hw/camsys/resource_decision/ITryBuildParamGenerator.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"
#include "hw/camsys/resource_decision/client/generator/TryBuildParamGeneratorBasic.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

using TryBuildStatus = IResourceDecisionClient::TryBuildStatus;
#define NON_SEAMLESS_GID 0xFFFF  // means non seamless group Id

class TryBuildParamGeneratorPerformance : public TryBuildParamGeneratorBasic {
 public:
  TryBuildParamGeneratorPerformance(
    int32_t const& logLevel,
    uint32_t const& specifiedRawNum,
    uint32_t const& optimalFreq,
    bool const& is2chPlatform)
    : TryBuildParamGeneratorBasic(logLevel, specifiedRawNum,
                                  optimalFreq, is2chPlatform) {}
  ~TryBuildParamGeneratorPerformance();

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

 private:
  // Unify hwMode for modes in same seamless group to reduce tryBuild times
  auto getUnifiedHwMode(
    SensorId_T const& sensorId,
    std::set<Mode_T> const& seamlessGroup,
    ModeMap<HardwareMode> const& hwModeMap,
    ModeMap<ModeData> const& modeDataMap)
  -> HardwareMode;

  // hwSetting decision based on tryBuild result (freq) => raws & hwMode
  auto triggerHwSettingDecision()
  -> bool;

  // hwMode decision consider power saving & performance enhancement
  // 1. unify hwMode for each seamless group to avoid sw standby mode
  // 2. select lower isp freq as possible (unless feature specification)
  auto hwModeDecision(
    SensorId_T const& sensorId,
    ModeMap<std::vector<TryBuildResult>> const& resultMap,
    std::set<Mode_T> const& seamlessGroup)
  -> HardwareMode;

  // check if sensor_mode is in seamless group
  auto inSeamlessGroup(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> bool {
    auto isFound = [](auto const& container, auto const& target) {
      return container.find(target) != container.end();
    };
    // groupId = -1 stands for non-seamless group
    if (isFound(mSeamlessInfoMap, sensorId) &&
        isFound(mSeamlessInfoMap.at(sensorId), NON_SEAMLESS_GID) &&
        isFound(mSeamlessInfoMap[sensorId][NON_SEAMLESS_GID], sensorMode)) {
      return false;
    }
    return true;
  }

 private:
  // seamless group info
  SensorMap<std::unordered_map<uint32_t, std::set<Mode_T>>> mSeamlessInfoMap;
  // sensorModes that ignores hwMode alignment (currently: FULL MODE)
  SensorMap<std::set<Mode_T>> mIgnoreDecisionMap;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_CLIENT_GENERATOR_TRYBUILDPARAMGENERATORPERF_H_
