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

#ifndef HW_SENSOR_INCLUDE_HALSENSORLIST_H_
#define HW_SENSOR_INCLUDE_HALSENSORLIST_H_


#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>

#include <list>
#include <vector>
#include <unordered_map>

#include "include/HalSensor.h"
#include "custom/Info.h"
#include "include/sensor-entity.h"

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSHalSensor {
/******************************************************************************
 *  Hal Sensor List.
 ******************************************************************************/
class HalSensorList : public IHalSensorList {
 public:  ////                    Attributes.
#ifdef CONFIG_MTK_CAM_SECURE
  virtual MUINT enableSecure(char const* szCallerName);
  virtual MUINT disableSecure(char const* szCallerName);
  virtual MUINT querySecureState();
#endif
  /**
   * Query the number of image sensors.
   * This call is legal only after searchSensors().
   */
  virtual MUINT queryNumberOfSensors() const;

  /**
   * Query static information for a specific sensor index.
   * This call is legal only after searchSensors().
   */
  virtual IMetadata const& queryStaticInfo(MUINT const index) const;

  /**
   * Query the driver name for a specific sensor index.
   * This call is legal only after searchSensors().
   */
  virtual char const* queryDriverName(MUINT const index) const;

  /**
   * Query the sensor type of NSSensorType::Type for a specific sensor index.
   * This call is legal only after searchSensors().
   */
  virtual MUINT queryType(MUINT const index) const;

  /**
   * Query the sensor facing direction for a specific sensor index.
   * This call is legal only after searchSensors().
   */
  virtual MUINT queryFacingDirection(MUINT const index) const;

  /**
   * Query SensorDev Index by sensor list index.
   * This call is legal only after searchSensors().
   * Return SENSOR_DEV_MAIN, SENSOR_DEV_SUB,...
   */
  virtual MUINT querySensorDevIdx(MUINT const index) const;

  /**
   * Query static SensorStaticInfo for a specific sensor index.
   * This call is legal only after searchSensors().
   */
  virtual SensorStaticInfo const* querySensorStaticInfo(
      MUINT const indexDual) const;

  /**
   * Search sensors and return the number of image sensors.
   */
  virtual MUINT searchSensors();

  /**
   * Create an instance of IHalSensor for a single specific sensor index.
   * This call is legal only after searchSensors().
   */
  virtual IHalSensor* createSensor(char const* szCallerName, MUINT const index);

  /**
   * Create an instance of IHalSensor for multiple specific sensor indexes.
   * This call is legal only after searchSensors().
   */
  virtual IHalSensor* createSensor(char const* szCallerName,
                                   MUINT const uCountOfIndex,
                                   MUINT const* pArrayOfIndex);

  /**
   * Query sneosr related information for a specific sensor indexes.
   * This call is legal only after searchSensors().
   */

  virtual MVOID querySensorStaticInfo(
      MUINT indexDual,
      SensorStaticInfo* pSensorStaticInfo) const;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Enum Sensor List.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////                    Definitions.
  class EnumInfo : public Info {
   public:
    IMetadata mMetadata;
  };

  EnumInfo const* queryEnumInfoByIndex(MUINT phyDevIdx) const;
  static HalSensorList* singleton();
  virtual MVOID closeSensor(HalSensor* pHalSensor, char const* szCallerName);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Open Sensor List.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  struct OpenInfo {
    volatile MINT miRefCount;
    HalSensor* mpHalSensor;

    OpenInfo();
    OpenInfo(MINT iRefCount, HalSensor* pHalSensor);
  };
  typedef std::list<OpenInfo> OpenList_t;

 protected:  ////                    Instantiation.
  virtual ~HalSensorList() {}
  HalSensorList();

  virtual HalSensor* openSensor(std::vector<MUINT> const& vSensorIndex,
                                char const* szCallerName);

  /**
   * Build static information for a specific sensor.
   */
  EnumInfo const* addAndInitSensorEnumInfo_Locked(
      IMGSENSOR_SENSOR_IDX eSensorDev,
      MUINT eSensorType,
      char* szSensorDrvName);
  virtual MBOOL buildStaticInfo(Info const& rInfo, IMetadata& rMetadata) const;
  virtual MVOID querySensorInfo(IMGSENSOR_SENSOR_IDX sensorDev);
  virtual MVOID getFormatTypeOrder(MUINT sensor_output_format,
    MUINT &formatOrder, MUINT &fmtType);
  virtual MVOID buildSensorMetadata(IMGSENSOR_SENSOR_IDX sensorDev);
  const SensorStaticInfo* gQuerySensorStaticInfo(
      IMGSENSOR_SENSOR_IDX sensorIDX) const;

 protected:  ////                    Data Members.
  mutable std::mutex mOpenSensorMutex;
  OpenList_t mOpenSensorList;
  mutable std::mutex mEnumSensorMutex;
  std::vector<EnumInfo> mEnumSensorList;
  SensorStaticInfo sensorStaticInfo[IMGSENSOR_SENSOR_IDX_MAX_NUM];

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  An Id mapping from Device ID (For Users) to Sensor Id (For Sensor)
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  /**
   * Set the Sensor Idx Mapping created by HalLogicalDeviceList.
   * The Mapping is defined to map Physical Device Id to Sensor Index,
   * i.e., key: phyDeviceId, value: sensorIdx.
   */
  virtual MVOID setSensorIdxMapping(
      std::unordered_map<MUINT, MUINT> const& sensorIdxMapping);

  /**
   * Map Sensor Index (Numbering of Sensor) to Physical Device Id (For User).
   */
  virtual MUINT sensorIdx2PhyDeviceId(MUINT const sensorId) const;

  /**
   * Query if device is a physical device (map to physical sensor).
   */
  virtual MBOOL isPhysicalDevice(MUINT const deviceId) const;

 protected:
  std::unordered_map<MUINT, MUINT> mSensorIdxMapping;
  mutable std::mutex mIdMappingMutex;
  int32_t mLogLevel = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.log.halsensorlist", 0);

#ifdef CONFIG_MTK_CAM_SECURE
  MBOOL mEnableSecure;
  mutable std::mutex mSecureSensorMutex;
#endif
};
};      // namespace NSHalSensor
};      // namespace NSCam
#endif  // HW_SENSOR_INCLUDE_HALSENSORLIST_H_
