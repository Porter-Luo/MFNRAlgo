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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_ITRYBUILDPARAMGENERATOR_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_ITRYBUILDPARAMGENERATOR_H_
//
#include <memory>
#include <utility>
#include <vector>
#include <unordered_map>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class ITryBuildParamGenerator {
 public:
  ITryBuildParamGenerator() = default;
  virtual ~ITryBuildParamGenerator() = default;

 public:
 /**
  * Feature & resource distribution info for creating tryBuild params
  */
  struct InitInfo {
    SensorMap<SensorData> const* pDataMap;
    SensorMap<uint8_t> const* pRawTable;
    SensorMap<ModeMap<HardwareMode>> const* pHwModeTable;
    SensorMap<ModeMap<uint32_t>> const* pSlbSizeTable;
    uint8_t availableRaws = 0;
    SessionType sessionType = SESSION_TYPE_NONE;
  };

  /**
   * Result: input resourceInfo & result isp freq
   */
  struct TryBuildResult {
    uint8_t raws = 0;
    HardwareMode hwMode = HARDWARE_MODE_DEFAULT;
    Bin bin = BIN_AUTO;
    uint32_t slbSize = 0;
    uint32_t freq = 0;
    uint8_t camsvPixelMode = 0;
  };

 public:
  /**
   * Init generator & create basic tryBuild params
   * NOTE: based on resource evaluation result (raws, hwMode, slb, bin)
   */
  virtual auto init(InitInfo const& initInfo)
  -> bool = 0;

  /**
   * Get target tryBuild params for next tryBuild step
   */
  virtual auto getTryBuildResource()
  -> std::shared_ptr<TryBuildParam> = 0;

  /**
   * Update tryBuild result
   * NOTE: generate additional tryBuild params based on result (if required)
   */
  virtual auto updateTryBuildResult(
    int32_t const& status,
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    TryBuildSuggestion const& tryBuildSuggest)
  -> int32_t = 0;

  /**
   * Add additional sensorMode after configuration is done
   * => create tryBuild params based on input setting
   */
  virtual auto appendSetting(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    uint8_t const& raws,
    Bin const& bin = BIN_AUTO,
    HardwareMode const& hwMode = HARDWARE_MODE_DEFAULT,
    uint32_t const& slbSize = 0)
  -> int32_t = 0;

  /**
   * provide API to query the final hwSetting decision result
   * NOTE: When tryBuild process done, decision is made based on policy
   */
  virtual auto getHwSettingDecisionResult(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> ResourceInfoParam = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_ITRYBUILDPARAMGENERATOR_H_
