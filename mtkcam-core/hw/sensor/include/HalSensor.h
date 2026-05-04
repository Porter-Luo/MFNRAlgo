// Copyright (c) 2020 MediaTek Inc.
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

#ifndef HW_SENSOR_INCLUDE_HALSENSOR_H_
#define HW_SENSOR_INCLUDE_HALSENSOR_H_

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/exif/IBaseCamExif.h>

#include <memory>
#include <utility>
#include <vector>

#include "include/imgsensor_drv.h"
#include "kernel-headers/kd_imgsensor_define_v4l2_vnd.h"

namespace NSCam {
namespace NSHalSensor {

class HalSensorList;

/******************************************************************************
 *  Hal Sensor.
 ******************************************************************************/
class HalSensor : public IHalSensor {
 private:
  /*
   * For recording global power on count by sensor
   */
  static std::mutex sSensorPowerOnMutex[IMGSENSOR_SENSOR_IDX_MAX_NUM];
  static volatile int sSensorPowerOnCount[IMGSENSOR_SENSOR_IDX_MAX_NUM];
  static std::mutex sOffsetStartExposureMutex;
  static int sOffsetStartExposure;

  static int sensorPowerOnCountInc(char const* szCallerName,
                                   IMGSENSOR_SENSOR_IDX sensorIdx);

  static int sensorPowerOnCountDec(char const* szCallerName,
                                   IMGSENSOR_SENSOR_IDX sensorIdx);

  static int getSensorPowerOnCount(IMGSENSOR_SENSOR_IDX sensorIdx);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IHalSensor Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                    Instantiation.
  /**
   * Destroy this instance created from IHalSensorList::createSensor.
   */
  virtual MVOID destroyInstance(char const* szCallerName);

 public:  ////                    Operations.
  /**
   * Switch aov sensor mclk to ulposc/normal.
   */
  virtual MBOOL switchAovMclkUlposc(char const* szCallerName,
                                    MUINT const* pArrayOfIndex);
  virtual MBOOL switchAovMclkNormal(char const* szCallerName,
                                    MUINT const* pArrayOfIndex);

 public:  ////                    Operations.
  /**
   * Turn on/off the power of sensor(s).
   */
  virtual MBOOL powerOn(char const* szCallerName,
                        MUINT const uCountOfIndex,
                        MUINT const* pArrayOfIndex);
  virtual MBOOL powerOff(char const* szCallerName,
                         MUINT const uCountOfIndex,
                         MUINT const* pArrayOfIndex);

  /**
   * Configure the sensor(s).
   */
  virtual MBOOL configure(MUINT const uCountOfParam,
                          ConfigParam const* pConfigParam);
  /**
   * Configure the sensor(s).
   */
  virtual MINT sendCommand(MUINT indexDual,
                           MUINTPTR cmd,
                           MUINTPTR arg1,
                           MUINTPTR arg2,
                           MUINTPTR arg3) {
    return sendCommand(indexDual, cmd, arg1, arg2, arg3, -1);
  }

  virtual MINT sendCommand(MUINT indexDual,
                           MUINTPTR cmd,
                           MUINTPTR arg1,
                           MUINTPTR arg2,
                           MUINTPTR arg3,
                           int req_fd);

  /**
   * Query sensorDynamic information after calling configure
   */
  virtual MBOOL querySensorDynamicInfo(MUINT32 indexDual,
                                       SensorDynamicInfo* pSensorDynamicInfo);
  /**
   * Sensor set exif debug information.
   */

  virtual MINT32 setDebugInfo(IBaseCamExif* pIBaseCamExif);
  virtual MINT32 reset();

  /**
   * Trigger sensor initial setting
   */
  virtual MBOOL initSetting(char const* szCallerName,
                            MUINT const sensorIndex);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  HalSensor Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                    Instantiation.
  virtual ~HalSensor();
  HalSensor();

 public:  ////                    Operations.
  virtual MBOOL isMatch(std::vector<MUINT> const& vSensorIndex) const;

  virtual MVOID onDestroy();
  virtual MBOOL onCreate(std::vector<MUINT> const& vSensorIndex);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Definitions.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:  ////
  class PerData : public std::enable_shared_from_this<PerData> {
   private:  ////        Disallowed.
    PerData(PerData const&);
    PerData& operator=(PerData const&);

   public:  ////        Operations.
    PerData();
    std::shared_ptr<PerData> getSharedPtr() { return shared_from_this(); }

   public:  ////        Fields.
  };

  typedef std::shared_ptr<PerData> PerDataPtr;
  typedef std::vector<std::pair<MUINT, PerDataPtr>> DataMap_t;
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Implementation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 protected:
  mutable std::mutex mMutex;
  DataMap_t mSensorDataMap;
  SensorDynamicInfo mSensorDynamicInfo;
  IMGSENSOR_SENSOR_IDX mSensorIdx;
  int mPowerOnCount; /* Recording object power on successfuly count. */

  MUINT32 mHdrMode;
  MUINT32 mPdafMode;
  MUINT32 mFramerate;
  /*in order to save framerate after streaming resume(for reset control flow) */
  MUINT32 mAE_Framerate;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Control Implementation.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 protected:
};
};      // namespace NSHalSensor
};      // namespace NSCam
#endif  // HW_SENSOR_INCLUDE_HALSENSOR_H_
