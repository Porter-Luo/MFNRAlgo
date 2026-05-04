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

#include <algorithm>
#include <iostream>
#include <sstream>  // For ostringstream
#include <string>
#include <vector>
#include <memory>
#include <map>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/hw/IPowerOnOffController.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#include "mtkcam-android/utils/metastore/IMetadataProvider.h"
#include "mtkcam-android/utils/LogicalCam/IHalLogicalDeviceList.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_MULTICAM_PROVIDER);

#define MY_LOGD(fmt, arg...) printf("[D][%s]" fmt "\n", __func__, ##arg)
#define MY_LOGI(fmt, arg...) printf("[I][%s]" fmt "\n", __func__, ##arg)
#define MY_LOGW(fmt, arg...) \
  printf("[W][%s] WRN(%5d):" fmt "\n", __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  printf("[E][%s] %s ERROR(%5d):" fmt "\n", __func__, __FILE__, __LINE__, ##arg)

class UT {
 public:
  UT() {
    if (!constructLogicalCamInfo()) {
      return;
    }

    const auto pCamProvider = NSCam::ILogicalCamInfoProvider::getInstance();
    const auto pHalSensorList = NSCam::IHalSensorList::get();
    if (!pHalSensorList) {
      MY_LOGE("Cannot get hal sensor list");
      return;
    }

    std::vector<int32_t> availableLogicalDevices;
    for (int i = 0; i < __DEVICE_COUNT; ++i) {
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
      __logicalDeviceID = availableLogicalDevices[input];
    }

    if (__logicalDeviceID != -1) {
      auto sensorList = pCamProvider->getSensorIds(__logicalDeviceID);
      __sensorIDs.resize(sensorList.size());
      std::copy(sensorList.begin(), sensorList.end(), __sensorIDs.begin());
      StereoSettingProvider::setLogicalDeviceParam({
        __logicalDeviceID, NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF});

      __isReadyToUT = powerOnSensor();
    }
  }

  ~UT() {
    if (__powerController) {
      __powerController->powerOff(__sensorIDs);
    }

    __powerController = nullptr;
  }

  bool constructLogicalCamInfo() {
    NSCam::IHalLogicalDeviceList* pHalDeviceList = MAKE_HalLogicalDeviceList();
    if (pHalDeviceList == nullptr) {
      MY_LOGE("Cannot get logical device list");
      return false;
    }

    __DEVICE_COUNT = pHalDeviceList->searchDevices();
    __SENSOR_COUNT = pHalDeviceList->queryNumberOfSensors();
    MY_LOGI("pHalDeviceList:%p DEVICE_COUNT:%d SENSOR_COUNT:%d",
            pHalDeviceList, __DEVICE_COUNT, __SENSOR_COUNT);

    // uint32_t virtualInstanceId = 0;
    const auto pCamProvider = NSCam::ILogicalCamInfoProvider::getInstance();
    pCamProvider->reset();
    // Need to construct logicam cam info first, otherwise setting provider
    // won't work
    for (size_t instanceId = 0; instanceId < __DEVICE_COUNT; instanceId++) {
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
      }
    }

    for (size_t instanceId = 0; instanceId < __DEVICE_COUNT; instanceId++) {
      auto virtualInstanceId = pHalDeviceList->getVirtualInstanceId(instanceId);
      bool isHidden = false;
      isHidden = pHalDeviceList->isCameraHidden(instanceId);
      //
      auto pMetadataProvider = NSCam::IMetadataProvider::create(instanceId);
      if (pMetadataProvider) {
        std::map<uint32_t, NSCam::IMetadataProvider*> physicalMetaProviders;
        NSCam::NSMetadataProviderManager::add(instanceId, pMetadataProvider);
        MY_LOGD("[0x%02zx] vid: 0x%02" PRIu32
                " isHidden:%d IMetadataProvider:%p sensor:%s",
                instanceId, virtualInstanceId, isHidden, pMetadataProvider,
                pHalDeviceList->queryDriverName(instanceId));
      } else {
        MY_LOGE("Create metadata provider failed, id %zu", instanceId);
      }
    }

    return true;
  }

  bool isReadyToUT() { return __isReadyToUT; }

 protected:
  bool powerOnSensor() {
    if (__sensorIDs.size() < 2) {
      return false;
    }

    NSCam::IPowerOnOffController::CreationInfo info {
      .sensorIds = __sensorIDs,
    };
    __powerController = NSCam::IPowerOnOffController::create(info);
    if (__powerController) {
      if (__powerController->powerOn(__sensorIDs)) {
        return true;
      } else {
        MY_LOGE("sensor power on failed");
      }
    } else {
      MY_LOGE("Create PowerOnOffController failed");
    }

    return false;
  }

 private:
  std::shared_ptr<NSCam::IPowerOnOffController> __powerController = nullptr;
  int __SENSOR_COUNT = 0;
  int __DEVICE_COUNT = 0;
  std::vector<int32_t> __sensorIDs;
  int __logicalDeviceID = -1;
  bool __isReadyToUT = false;
};

int main(int argc, char** argv) {
  setbuf(stdout, NULL);
  testing::InitGoogleTest(&argc, argv);

  UT ut;
  if (ut.isReadyToUT()) {
    return RUN_ALL_TESTS();
  }

  return 0;
}
