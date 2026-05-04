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

#ifndef HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEDECISIONCLIENTTRYBUILD_H_
#define HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEDECISIONCLIENTTRYBUILD_H_
//
#include <mutex>
#include <memory>
#include <vector>
#include <utility>
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "hw/camsys/resource_decision/ResourceDecisionImp.h"
#include "hw/camsys/resource_decision/client/ResourceDecisionClientBase.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class ResourceDecisionClientTrybuild : public ResourceDecisionClientBase {
 public:
  ResourceDecisionClientTrybuild(
    uint32_t const& clientId,
    std::vector<SensorId_T> const& sensorIds,
    std::shared_ptr<ResourceDecisionImp> pDecision);
  virtual ~ResourceDecisionClientTrybuild();

 public:
  // based on the combination of Sensor & Data to decide Strategy
  auto startConfiguration(
    SensorMap<SensorData> const& dataMap,
    int32_t const& pipId = -1)
  -> int32_t override;

  auto endConfiguration()
  -> int32_t override;

  // for SAT cases
  auto arrangeResource(
    std::vector<SensorId_T> const& offSensors,
    std::vector<SensorId_T> const& onSensors)
  -> int32_t override;

  // get setting: ResourceInfoParam
  auto getResource(
    SensorId_T const& sensorId,
    Mode_T const& sensorMode,
    ResourceInfoParam& infoParam)
  -> bool override;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_CLIENT_RESOURCEDECISIONCLIENTTRYBUILD_H_
