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
#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "UT"

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/utils/hw/IPowerOnOffController.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-android/utils/LogicalCam/IHalLogicalDeviceList.h"

#include "6.0/utils/Log.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

class UT {
 public:
  UT() {
    if (!__constructLogicalCamInfo()) {
      return;
    }

    const auto pCamProvider = NSCam::ILogicalCamInfoProvider::getInstance();
    const auto pHalSensorList = NSCam::IHalSensorList::get();
    EXPECT_TRUE(pHalSensorList != nullptr) << "Cannot get hal sensor list";

    std::vector<int32_t> availableLogicalDevices;
    for (int i = 0; i < __deviceCount; ++i) {
      if (pHalSensorList->isPhysicalDevice(i))
        continue;
      auto sensorList = pCamProvider->getSensorIds(i);
      if (sensorList.size() > 1) {
        availableLogicalDevices.push_back(i);
      }
    }

    auto getSensorNameList = [&](int32_t id) -> std::string {
      auto sensorList = pCamProvider->getSensorIds(id);
      std::vector<std::string> nameList;
      for (auto& id : sensorList) {
        nameList.push_back(pCamProvider->queryDriverName(id));
      }
      std::ostringstream oss;
      std::copy(nameList.begin(), nameList.end() - 1,
                std::ostream_iterator<std::string>(oss, "+"));
      oss << nameList.back();

      return oss.str();
    };

    if (availableLogicalDevices.size() == 1) {
      __logicalDeviceID = availableLogicalDevices[0];
      printf("Set logical device: %d(%s)\n", __logicalDeviceID,
             getSensorNameList(__logicalDeviceID).c_str());
    } else {
      printf("Cannot set logical device\n");
      return;
    }

    if (__logicalDeviceID != -1) {
      auto sensorList = pCamProvider->getSensorIds(__logicalDeviceID);
      __sensorIDs.resize(sensorList.size());
      std::copy(sensorList.begin(), sensorList.end(), __sensorIDs.begin());
      StereoSettingProvider::setLogicalDeviceParam({
        __logicalDeviceID, NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF});

      __isReadyToUT = __powerOnSensor();
    }
  }

  virtual ~UT() {
    __powerOffSensor();
  }

 public:
  bool isReadyToUT() { return __isReadyToUT; }

 private:
  bool __constructLogicalCamInfo() {
    // make device list
    NSCam::IHalLogicalDeviceList* pHalDeviceList = MAKE_HalLogicalDeviceList();
    EXPECT_TRUE(pHalDeviceList != nullptr) << "Cannot get logical device list";

    __deviceCount = pHalDeviceList->searchDevices();
    __sensorCount = pHalDeviceList->queryNumberOfSensors();

    printf("#Sensors:%zu, #Devices:%zu (1)\n", __sensorCount, __deviceCount);

    auto pCamProvider = NSCam::ILogicalCamInfoProvider::getInstance();
    pCamProvider->reset();
    // Add device info to NSCam::ILogicalCamInfoProvider in mtkcam-core
    for (size_t instanceId = 0; instanceId < __deviceCount; instanceId++) {
      // Add device info to ILogicalCamInfoProvider in mtkcam-interfaces
      {
        NSCam::LogicalCamInfo_T info;
        info.deviceName = std::to_string(instanceId);

        auto driverName = pHalDeviceList->queryDriverName(instanceId);
        if (driverName) {
          info.driverName = driverName;
        }

        auto physicSensorIDs = pHalDeviceList->getSensorId(instanceId);
        for (auto phyID : physicSensorIDs) {
          info.subIDNames.push_back(std::to_string(phyID));
        }

        pCamProvider->addDeviceInfo(instanceId, info);

        printf("index %zu driverNane %s\n", instanceId, driverName);
      }
    }

    return true;
  }

  bool __powerOnSensor() {
    bool ret = false;
    //======== Power on sensor ==========
    if (__sensorIDs.size() < 2) {
      return false;
    }
    NSCam::IPowerOnOffController::CreationInfo info {
      .sensorIds = __sensorIDs,
    };
    __powerController = NSCam::IPowerOnOffController::create(info);
    if (__powerController) {
      if (!__powerController->powerOn(__sensorIDs)) {
        ret = false;
        VSDOF_LOGE("sensor power on failed");
      }
    } else {
      ret = false;
      VSDOF_LOGE("Create PowerOnOffController failed");
    }
    return true;
  }

  bool __powerOffSensor() {
    if (__powerController) {
      __powerController->powerOff(__sensorIDs);
    }
    __powerController = nullptr;
    return true;
  }

 private:
  std::shared_ptr<NSCam::IPowerOnOffController> __powerController = nullptr;
  size_t __sensorCount = 0;
  size_t __deviceCount = 0;
  std::vector<int32_t> __sensorIDs;
  int __logicalDeviceID = -1;
  bool __isReadyToUT = false;
};

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);

  UT ut;
  if (ut.isReadyToUT()) {
    return RUN_ALL_TESTS();
  }

  return 0;
}
