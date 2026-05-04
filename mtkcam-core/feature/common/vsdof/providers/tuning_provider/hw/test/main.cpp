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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#include <gtest/gtest.h>
#include <limits.h>

#define LOG_TAG "UT"
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#define CAM_ULOG_MODULE_ID MOD_MULTICAM_PROVIDER
CAM_ULOG_DECLARE_MODULE_ID(CAM_ULOG_MODULE_ID);

#include <mtkcam-core/aaahal/aaa_hal/IHal3A.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h>
#include <mtkcam-interfaces/utils/LogicalCam/LogicalCamJSONUtil.h>

#include <algorithm>
#include <iostream>
#include <sstream>  // For ostringstream
#include <string>
#include <vector>

#define MY_LOGD(fmt, arg...) printf("[D][%s]" fmt "\n", __func__, ##arg)
#define MY_LOGI(fmt, arg...) printf("[I][%s]" fmt "\n", __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  printf("[W][%s] WRN(%5d):" fmt "\n", __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  printf("[E][%s] %s ERROR(%5d):" fmt "\n", __func__, __FILE__, __LINE__, ##arg)

#define USER_NAME "HAL_UT"

class UT {
 public:
  UT() {
    if (!constructLogicalCamInfo()) {
      return;
    }

    std::vector<int32_t> availableLogicalDevices;
    for (int i = SENSOR_COUNT; i < DEVICE_COUNT; ++i) {
      auto sensorList =
          NSCam::ILogicalCamInfoProvider::getInstance()->getSensorIds(i);
      if (sensorList.size() > 1) {
        availableLogicalDevices.push_back(i);
      }
    }

    auto getSensorNameList = [&](int32_t id) -> std::string {
      auto sensorList =
          NSCam::ILogicalCamInfoProvider::getInstance()->getSensorIds(id);
      std::vector<std::string> nameList;
      for (auto& id : sensorList) {
        nameList.push_back(
            NSCam::ILogicalCamInfoProvider::getInstance()->queryDriverName(id));
      }
      std::ostringstream oss;
      std::copy(nameList.begin(), nameList.end() - 1,
                std::ostream_iterator<std::string>(oss, "+"));
      oss << nameList.back();

      return oss.str();
    };

    if (availableLogicalDevices.size() == 1) {
      logicalDeviceID = availableLogicalDevices[0];
      printf("Set logical device: %d(%s)\n", logicalDeviceID,
             getSensorNameList(logicalDeviceID).c_str());
    } else {
      printf("Select logical device:\n");
      int index = 0;
      int input;
      for (auto& id : availableLogicalDevices) {
        printf("[%d] %d(%s)\n", index++, id, getSensorNameList(id).c_str());
      }

      std::cin >> input;
      if (input >= availableLogicalDevices.size()) {
        input = 0;
      }
      logicalDeviceID = availableLogicalDevices[input];
    }

    if (logicalDeviceID > 0) {
      auto sensorList =
          NSCam::ILogicalCamInfoProvider::getInstance()->getSensorIds(
              logicalDeviceID);
      sensorIDs.resize(sensorList.size());
      std::copy(sensorList.begin(), sensorList.end(), sensorIDs.begin());
      StereoSettingProvider::setLogicalDeviceID(logicalDeviceID);

      m_isReadyToUT = powerOnSensor();
    }
  }

  ~UT() {
    if (!pHalSensor->powerOff(USER_NAME, sensorIDs.size(), &sensorIDs[0])) {
      MY_LOGE("sensor power off failed");
    }

    if (pHalSensor) {
      pHalSensor->destroyInstance(USER_NAME);
      pHalSensor = NULL;
    }
  }

  bool constructLogicalCamInfo() {
    NSCam::IHalSensorList* const pHalSensorList = IHalSensorList::get();
    if (!pHalSensorList) {
      MY_LOGE("create pHalSensorList fail");
      return false;
    }
    SENSOR_COUNT = pHalSensorList->searchSensors();

    std::vector<NSCam::LogicalSensorStruct> logicalDevList =
        NSCam::LogicalCamJSONUtil::getLogicalDevices();

    // Add device info to ILogicalCamInfoProvider in mtkcam-core
    int instanceId = 0;
    for (; instanceId < SENSOR_COUNT; ++instanceId) {
      NSCam::LogicalCamInfo_T info;
      info.deviceName = std::to_string(instanceId);

      auto driverName = pHalSensorList->queryDriverName(instanceId);
      if (driverName) {
        info.driverName = driverName;
      }

      NSCam::ILogicalCamInfoProvider::getInstance()->addDeviceInfo(instanceId,
                                                                   info);
    }

    for (auto& device : logicalDevList) {
      NSCam::LogicalCamInfo_T info;
      info.deviceName = std::to_string(instanceId);

      info.driverName = device.Name;

      for (auto phyID : device.SensorIDs) {
        info.subIDNames.push_back(std::to_string(phyID));
      }

      NSCam::ILogicalCamInfoProvider::getInstance()->addDeviceInfo(instanceId,
                                                                   info);
      ++instanceId;
    }

    DEVICE_COUNT =
        NSCam::ILogicalCamInfoProvider::getInstance()->queryNumberOfDevices();

    return true;
  }

  bool isReadyToUT() { return m_isReadyToUT; }

 protected:
  bool powerOnSensor() {
    //======== Power on sensor ==========
    if (sensorIDs.size() < 2) {
      return false;
    }

    NSCam::IHalSensorList* pHalSensorList = IHalSensorList::get();
    if (!pHalSensorList) {
      MY_LOGE("pHalSensorList == NULL");
      return false;
    }
    //
    pHalSensor = pHalSensorList->createSensor(USER_NAME, sensorIDs.size(),
                                              &sensorIDs[0]);
    if (pHalSensor == NULL) {
      MY_LOGE("pHalSensor is NULL");
      return false;
    }

    if (!pHalSensor->powerOn(USER_NAME, sensorIDs.size(), &sensorIDs[0])) {
      MY_LOGE("sensor power on failed");
      return false;
    }

    return true;
  }

 private:
  NSCam::IHalSensor* pHalSensor = nullptr;
  int SENSOR_COUNT = 0;
  int DEVICE_COUNT = 0;
  std::vector<MUINT> sensorIDs;
  int logicalDeviceID = -1;
  bool m_isReadyToUT;
};

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);

  UT ut;
  if (ut.isReadyToUT()) {
    return RUN_ALL_TESTS();
  }

  return 0;
}
