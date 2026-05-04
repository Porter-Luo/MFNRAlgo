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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_TYPES_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_TYPES_H_
//
#include <string>
#include <vector>
#include <utility>
#include <unordered_map>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

typedef uint8_t RAW;

/******************************************************************************
 *
 ******************************************************************************/
enum SessionType : int32_t {
  SESSION_TYPE_NONE = -1,
  SESSION_TYPE_RAW_SWITCH = 0,
  SESSION_TYPE_SINGLE_CAM = 1,
  SESSION_TYPE_MULTI_CAM  = 2,
  SESSION_TYPE_TURNKEY    = 3,
};

/******************************************************************************
 *
 ******************************************************************************/
enum PolicyType : int32_t {
  POLICY_TYPE_DEFAULT        = 0,
  // apply hw mode with lower freq. (when identical, apply OTF)
  POLICY_TYPE_POWER_ORIENTED = 1,
  // avoid sw standby mode (apply identical hw mode for each sensor mode)
  POLICY_TYPE_PERFORMANCE_ORIENTED = 2,
  // reduce tryBuild times (sort by throughput) + avoid sw standby mode
  POLICY_TYPE_PERFORMANCE_ORIENTED_ENHANCED = 3,
};

/******************************************************************************
 *
 ******************************************************************************/
struct ResourceInfoParam {
  RAW raws = 0;
  Bin bin  = BIN_AUTO;
  HardwareMode hwMode = HARDWARE_MODE_DEFAULT;
  uint32_t slbSize = 0;
  uint8_t camsvPixelMode = 0;
  ResourceInfoParam() {}
  ResourceInfoParam(
    RAW const& _raws,
    Bin const& _bin,
    HardwareMode const& _hwMode,
    uint32_t const& _slbSize,
    uint8_t const& _camsvPixelMode) :
    raws{_raws}, bin{_bin}, hwMode{_hwMode}, slbSize{_slbSize},
    camsvPixelMode{_camsvPixelMode} {}
};

/******************************************************************************
 *
 ******************************************************************************/
struct TryBuildParam {
  SensorId_T sensorId;
  Mode_T sensorMode;
  RAW raws = 0;
  Bin bin = BIN_AUTO;
  HardwareMode hwMode = HARDWARE_MODE_DEFAULT;
  uint32_t slbSize = 0;
  TryBuildParam(
    SensorId_T const& _id,
    Mode_T const& _mode,
    RAW const& _raws,
    Bin const& _bin,
    HardwareMode const& _hwMode,
    uint32_t const& _slbSize) :
    sensorId{_id}, sensorMode{_mode},
    raws{_raws}, bin{_bin}, hwMode{_hwMode}, slbSize{_slbSize} {}
};

/******************************************************************************
 *
 ******************************************************************************/
struct TryBuildSuggestion {
  uint8_t raws_suggest = 0;
  uint32_t freq = 0;
  uint32_t slbSize = 0;
  uint8_t camsvPixelMode = 0;
  TryBuildSuggestion() {}
  TryBuildSuggestion(
    uint8_t const& _raws_suggest,
    uint32_t const& _freq,
    uint32_t const& _slbSize,
    uint8_t const& _camsvPixelMode) :
    raws_suggest{_raws_suggest}, freq{_freq},
    slbSize{_slbSize}, camsvPixelMode{_camsvPixelMode} {}
};

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_TYPES_H_
