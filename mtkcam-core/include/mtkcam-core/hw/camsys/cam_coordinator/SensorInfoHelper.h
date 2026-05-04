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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_SENSORINFOHELPER_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_SENSORINFOHELPER_H_
//
#include <unordered_map>
#include <mutex>
#include <memory>
#include <vector>
//
#include "hw/camsys/cam_coordinator/P1ParamsManager.h"
#include "hw/camsys/cam_coordinator/PipelineDeploymentBuilder.h"
#include "hw/camsys/cam_coordinator/PrivateNodeHelper.h"
//
#include "mtkcam-core/hw/camsys/cam_coordinator/types.h"
//
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
//
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {
class SensorInfoHelper {
  friend class NSCam::camsys::camcoordinator::PrivateNodeHelper;
  friend class NSCam::camsys::camcoordinator::PipelineDeploymentBuilder;
  friend class NSCam::camsys::camcoordinator::P1ParamsManager;

 private:
  SensorInfoHelper();
  ~SensorInfoHelper();

  auto querySensorStaticInfo(
                      int32_t const sensorId,
                      SensorStaticInfo& sensorStaticInfo) const
                      -> bool;
  auto getSensorSize(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      MSize& size) const
                      -> bool;
  // get PD info
  auto getSensorPDType(
                      int32_t const sensorId) const
                      -> uint32_t;

  auto getSensorMetaSizes(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      MSize metaSize[]) const
                      -> bool;
  auto getSensorPDVCInfo2(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      SensorVCInfo2 &info) const
                      -> bool;
  auto getSensorModeRawFmtType(
                      int32_t const sensorId,
                      uint32_t const sensorMode,
                      uint32_t& u4RawFmtType) const
                      -> bool;

 private:
  int32_t mLogLevel = 0;
};
}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_CAM_COORDINATOR_SENSORINFOHELPER_H_
