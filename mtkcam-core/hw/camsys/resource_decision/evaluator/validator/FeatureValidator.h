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

#ifndef HW_CAMSYS_RESOURCE_DECISION_EVALUATOR_VALIDATOR_FEATUREVALIDATOR_H_
#define HW_CAMSYS_RESOURCE_DECISION_EVALUATOR_VALIDATOR_FEATUREVALIDATOR_H_
//
#include "mtkcam-interfaces/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
#include "mtkcam-core/hw/camsys/resource_decision/types.h"

/******************************************************************************
 * Resource limitation for features is related to ISP capability.
 * Therefore, the validation logic should be defined by platform.
 * Without specified logic, we run default strategy, which is based on MT6897.
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class FeatureValidator {
 public:
  FeatureValidator() = default;

  // check feature limitation
  auto validateResource(
    uint8_t const& raws,
    SensorFeature const& feature)
  -> bool;

  // query hardware mode for particular feature
  auto queryHwModeLimitation(
    FeatureHint const& featureHint,
    int32_t const& deviceId = -1)
  -> HardwareMode;

  // query slb buffer size in MB unit
  auto querySlbBufferSize(
    uint32_t const& sensorId,
    FeatureHint const& featureHint)
  -> uint32_t;

  // query required raw num for particular feature
  auto queryResourceRequirement(
    SensorFeature const& feature)
  -> uint32_t;

  // query qualified raws consider feature limitation
  auto queryQualifiedRaws(
    uint8_t const& raws,
    SensorFeature const& feature)
  -> uint8_t;

  // query the order of occupying raws => bInverseOrder
  // return true (inverse order) stands for occupying from weakest raw
  auto queryResourceOccupyOrder(
    SensorFeature const& feature)
  -> bool;

  auto hasTargetFeature(
    SensorFeature const& inputFeature,
    SensorFeature const& targetFeature)
  -> bool {
    return (inputFeature & targetFeature) != SensorFeature::NONE;
  }
};

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // HW_CAMSYS_RESOURCE_DECISION_EVALUATOR_VALIDATOR_FEATUREVALIDATOR_H_
