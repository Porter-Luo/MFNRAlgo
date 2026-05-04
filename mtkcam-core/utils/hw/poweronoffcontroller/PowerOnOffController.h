/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef UTILS_HW_POWERONOFFCONTROLLER_POWERONOFFCONTROLLER_H_
#define UTILS_HW_POWERONOFFCONTROLLER_POWERONOFFCONTROLLER_H_
//
#include <mtkcam-interfaces/utils/hw/IPowerOnOffController.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/def/SensorMap.h>
//
#include "Hal3AListener.h"
#include "PowerOnOffController.h"
//
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <mutex>
//
/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
class PowerOnOffController : public IPowerOnOffController {
 private:
  struct Data {
    std::shared_ptr<NSCam::IHalSensor> pHalSensor;
    std::vector<std::shared_ptr<IPowerOnOffListener>> mvListeners;
  };

  enum class SensorPowerState : int32_t {
    kPowerOff,
    kPowerOn,
    kPowerOngoing,
  };

 public:
  PowerOnOffController();
  explicit PowerOnOffController(const CreationInfo& info);
  virtual ~PowerOnOffController();

 public:
  auto powerOn(std::vector<int32_t> ids) -> bool override;
  auto powerOff(std::vector<int32_t> ids) -> void override;

 public:
  auto getStatus() -> SensorMap<bool> override;

 private:
  auto powerOnOps(std::vector<int32_t> const& ids) -> bool;

  //
  auto close() -> bool;
  auto createData(int32_t sensorId) -> std::shared_ptr<Data>;

 private:
  std::string const mName;
  const CreationInfo mStaticInfo;
  bool mIsOpen = false;
  // operations
  mutable std::mutex mPowerOnOffLock;
  SensorMap<std::shared_ptr<Data>> mvDataList;
  // member
  mutable std::mutex mSensorStateLock;
  SensorMap<SensorPowerState> mvPowerState;
};
};      // namespace NSCam
#endif  // UTILS_HW_POWERONOFFCONTROLLER_POWERONOFFCONTROLLER_H_
