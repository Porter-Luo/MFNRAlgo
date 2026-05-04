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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef HW_CAMSYS_CAM_COORDINATOR_FRAMECONTEXTBUILDER_H_
#define HW_CAMSYS_CAM_COORDINATOR_FRAMECONTEXTBUILDER_H_
//
#include <memory>
#include <set>
#include <unordered_map>

#include "hw/camsys/cam_deliver/FrameContext.h"
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace camsys {
namespace camcoordinator {

class FrameContextBuilder {
 public:
  explicit FrameContextBuilder(const int32_t logLevel);

  auto setCreator(
      const SensorId_T creator)
  -> void;

  auto setMaster(
      const SensorId_T masterId)
  -> void;

  auto setMwSyncList(
      const std::set<uint32_t> syncList)
  -> void;

  auto setEnqP1Sensor(
      const SensorId_T sensorId)
  -> void;

  auto setSensorMode(
      const SensorId_T sensorId,
      const uint32_t sensorMode)
  -> void;

  auto setMwSensorMode(
      const SensorId_T sensorId,
      const uint32_t sensorMode)
  -> void;

  auto setNeedConfig(
      const SensorId_T sensorId)
  -> void;

  auto setActiveState(
      const SensorId_T sensorId,
      const ActiveState s)
  -> void;

  auto setStreamingState(
      const SensorId_T sensorId,
      const StreamingOnState s)
  -> void;

  auto setLowFpsSensorState(
      const SensorId_T sensorId,
      const bool isLowFps)
  -> void;

  auto setIsFlushed(
    const SensorId_T sensorId,
    const bool isFlushed)
  -> void;

  auto setSensorResource(
      const SensorId_T sensorId,
      const uint8_t raws,
      const Bin bin)
  -> void;

  auto setBindingRawList(
      const std::set<uint32_t> bindingRawList)
  -> void;

  auto build()
  -> std::shared_ptr<FrameContext>;

 private:
  int32_t mLogLevel = 0;
  SensorId_T mCreator = 0xFF;
  SensorId_T mMasterId = 0xFF;
  std::set<uint32_t> mSyncList;
  std::set<uint32_t> mEnqP1NodeList;
  std::set<uint32_t> mBindingRawList;
  SensorMap<FrameContext::SensorState> mSensorStateMap;
};

}  // namespace camcoordinator
}  // namespace camsys
}  // namespace NSCam
/******************************************************************************
 *
 ******************************************************************************/
#endif  // HW_CAMSYS_CAM_COORDINATOR_FRAMECONTEXTBUILDER_H_
