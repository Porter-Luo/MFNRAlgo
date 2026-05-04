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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

/**
 * @file IPeripheralController.h
 * @brief Declarations of Abstraction of control lens and flash driver
 */
#ifndef AAA_PERIPHERALCONTROLLER_INCLUDE_IPERIPHERALCONTROLLER_H_
#define AAA_PERIPHERALCONTROLLER_INCLUDE_IPERIPHERALCONTROLLER_H_

// std lib
#include <stdio.h>
#include <array>
#include <memory>
#include <vector>
#include "PeripheralInfoDef.h"

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class IPeripheralController {
  static const std::array<SensorStaticInfo, kMaxSensorCnt>&
  GetSensorStaticInfoArray();
  friend class PeripheralController;

 public:
  enum MtkNotifyEventId {
    kBegin = 0,
    kSetInitFocusPos,
    kFocusMove,
    kGetFocusInfo,
    kSetFocusPositionToOis,
    kIsAfSupported,
    kGetOisInfo,
    kOisOnOff,
    kGetOisMv,
    kSetOisCfgData,
    kSetOisParams,
    kNotifyOisStreamOn,
    kNotifyOisStreamOff,
    kNotifyVcmStreamOn,
    kNotifyVcmStreamOff,
    kGetTofInfo,
    kSetFlashActivity,
    kFlashSupport,
    kFlashOnOff,
    kFlashInitialDuty,
    kFlashSetting,
    kGetFlashInfo,
    kGetFlashCapability,
    kGetCalData,
    kGetGyroMEBuf,
    kGetGyroData,
    kGetAcceData,
    kGetLightData,
    kGetALSDataAll,
    kGetFlickerData,
    kGetColorData,
    kGetALSSensorName,
    kGetFlickerSensorName,
    kGetColorSensorName,
    kIsIrisSupported,
    kSetIrisStep,
    kGetIrisData,
    kSetIrcutOnOff,
    kGetIrcutData,
    kIsIrcutSupported,
    kIsOpticalZoomSupported,
    kGetSensorStaticInfo,
    kGetPartialSensorInitialDynamicInfo,
    kGetAllSensorModeSensorInitialDynamicInfo,
    kGetSensorConfigDynamicInfo,
    kGetSensorPerframeDynamicInfo,
    kSetSensorPerframeDynamicInfo,
    kDisableSensorProvider,
    kNum
  };

 public:
  /**
   * Create the latest IPeripheralController instance.
   *  @param[in] sensor_id Sensor device unique ID.
   *  @param[in] sensor index of the given |sensor_id|.
   *  @return The instance of IPeripheralController.
   */
  static std::shared_ptr<IPeripheralController> GetInstance(
      uint32_t sensor_idx);

  virtual ~IPeripheralController() = default;

 public:
  virtual int32_t notifyPowerOn() = 0;
  virtual int32_t notifyPowerOff() = 0;

  /**
   * @brief notify callback
   * @param [in] eId Notification message type
   * @param [in] i4Arg0 is one parameter
   * @param [in] i4Arg1 is one parameter
   * @param [in] i4Arg2 is second parameter
   * @param [in] i4Arg3 is third parameter
   */
  virtual void NotifyEvent(MtkNotifyEventId notify_event_id,
                           intptr_t arg0,
                           intptr_t arg1,
                           intptr_t arg2,
                           intptr_t arg3) = 0;
};

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_PERIPHERALCONTROLLER_INCLUDE_IPERIPHERALCONTROLLER_H_
