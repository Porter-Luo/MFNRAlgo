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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_IRESOURCEDECISIONCLIENT_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_IRESOURCEDECISIONCLIENT_H_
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

class IResourceDecisionClient {
 public:
  IResourceDecisionClient() = default;
  virtual ~IResourceDecisionClient() = default;

 public:
  enum TryBuildStatus: int32_t {
    NONE   = -1,
    OK     = 0,
    FAILED = 1,
  };

 public:
  /**
   * Query if client is already configured
   */
  virtual auto alreadyConfigured()
  -> bool = 0;

  /**
   * Start Configuration, allocate available resources based on input data
   * Note: consider different scenario, e.g., PIP, RGBW, VHDR, ...
   */
  virtual auto startConfiguration(
    SensorMap<SensorData> const& dataMap,
    int32_t const& pipId = -1)
  -> int32_t = 0;

  /**
   * Configuration done, unlock ResourceDecisionImp
   */
  virtual auto endConfiguration()
  -> int32_t = 0;

  /**
   * After configuration is done, required to add additional sensorMode
   * E.g: 4 cell capture, shared client w/ unknown sensorMode
   * Note: Expected to be called ONLY after configuration done
   */
  virtual auto appendSetting(
    SensorMap<SensorData> const& sensorDataMap)
  -> int32_t = 0;

  /**
   * Ask for the "required tryBuild setting" (CamCoordinator will run tryBuild)
   * Expected: updateResource should be called after getting tryBuild resource
   * Note: return NULL when all possible tryBuild settings had been tried
   */
  virtual auto getTryBuildResource()
  -> std::shared_ptr<TryBuildParam> = 0;

  /**
   * Update the tryBuild result (referred to the paired getTryBuildResource)
   * Expected: always updateResource after getTryBuildResource
   */
  virtual auto updateResource(
    int32_t const& status,
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    TryBuildSuggestion const& tryBuildSuggest)
  -> bool = 0;

  /**
   * Return the valid setting (RAW, Bin, HwMode) for input sensorMode
   * Look up ResourceTable, i.e., the decision made according to tryBuild result
   */
  virtual auto getResource(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    ResourceInfoParam& infoParam)
  -> bool = 0;

  /**
   * Return the valid setting (BIN) for input sensorMode
   * Look up ResourceTable, i.e., the decision made according to tryBuild result
   */
  virtual auto getResourceBin(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> Bin = 0;

  /**
   * Return the valid setting (HwMode) for input sensorMode
   * Look up ResourceTable, i.e., the decision made according to tryBuild result
   */
  virtual auto getResourceHwMode(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> HardwareMode = 0;

  /**
   * Return the valid setting (SlbSize) for input sensorMode
   * Look up ResourceTable, i.e., the decision made according to tryBuild result
   */
  virtual auto getResourceSlbSize(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode)
  -> uint32_t = 0;

  /**
   * For raw-switch case: off/on sensors to release & acquire raws
   */
  virtual auto arrangeResource(
    std::vector<SensorId_T> const& offSensors,
    std::vector<SensorId_T> const& onSensors)
  -> int32_t = 0;

  /**
   * Query: member sensors of this client
   */
  virtual auto queryMemberSensorIds()
  -> std::vector<SensorId_T> = 0;

  /**
   * Query: Raws reserved by this client
   */
  virtual auto queryOccupiedResource()
  -> uint8_t = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_RESOURCE_DECISION_IRESOURCEDECISIONCLIENT_H_
