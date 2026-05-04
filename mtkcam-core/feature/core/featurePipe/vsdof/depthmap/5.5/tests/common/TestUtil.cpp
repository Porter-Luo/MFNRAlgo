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

#define LOG_TAG "DepthMapPipe/test/TestUtil"

#include "5.5/tests/common/TestUtil.h"

#include <inttypes.h>
#include <time.h>
#include <algorithm>
#include <memory>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

#include "gtest/gtest.h"
#include "mtkcam-interfaces/feature/stereo/StereoCamEnum.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-android/utils/LogicalCam/LogicalCamJSONUtil.h"
#include "mtkcam-android/utils/LogicalCam/IHalLogicalDeviceList.h"

#include "CamGraph.h"
#include "SyncUtil.h"

#include "5.5/utils/Log.h"
#include "5.5/DepthMapRequest.h"
#include "5.5/DepthMapPipeType.h"
#include "5.5/tests/common/ImgParamSetting.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

using IImageBufferPtr = std::shared_ptr<IImageBuffer>;
using DepthParamPtr = std::shared_ptr<NSDepthMap::FeaturePipeParam>;

IImageBufferPtr createBuffer(
    const mcam::IImageBufferAllocator::ImgParam imgParam,
    const char* name,
    const uint32_t usage) {
  TRACE_FUNC_ENTER();
  IImageBufferPtr pImgBuf =
    mcam::IImageBufferAllocator::alloc(LOG_TAG, name, imgParam);
  pImgBuf->lockBuf(LOG_TAG, usage);
  TRACE_FUNC_EXIT();
  return pImgBuf;
}

std::mutex WaitingListener::sMutex;
int WaitingListener::sCBCount = 0;
int WaitingListener::sDoneCount = 0;
int WaitingListener::sBufRelCount = 0;

void WaitingListener::CB(const NSDepthMap::FeaturePipeParam::eResultMsg msg,
                         const NSDepthMap::FeaturePipeParam& param) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(sMutex);

  ++WaitingListener::sCBCount;
  VSDOF_LOGD("++CB=%d", WaitingListener::sCBCount);
  if (msg == NSDepthMap::FeaturePipeParam::RESULT_DEPTH_READY) {
    ++WaitingListener::sDoneCount;
    VSDOF_LOGD("++DEPTHDONE=%d", WaitingListener::sDoneCount);
  } else if (msg == NSDepthMap::FeaturePipeParam::RESULT_BUF_RELEASED) {
    ++WaitingListener::sBufRelCount;
    VSDOF_LOGD("++BUFREL=%d", WaitingListener::sBufRelCount);
  }
  TRACE_FUNC_EXIT();
}

bool WaitingListener::waitRequestAtLeast(unsigned int targetTimes,
                                         unsigned int timeout_sec,
                                         float least_wait_sec) {
  timespec t;
  // divide to ten loop
  int interval = 10;

  float time_slice = timeout_sec * 1.0 / interval;
  int waitSec = std::floor(time_slice);
  int64_t waitNSec = (time_slice - waitSec) * std::pow(10, 9);

  VSDOF_LOGD(
      "waitRequest timeout_sec=%d"
      " waitSec=%d"
      " waitNSec= %" PRId64 " least_wait_sec=%f",
      timeout_sec, waitSec, waitNSec, least_wait_sec);
  do {
    {
      VSDOF_LOGD("==> interval=%d (10-interval)*time_slice =%f ", interval,
              (10 - interval) * time_slice);
      std::lock_guard<std::mutex> lock(sMutex);
      VSDOF_LOGD("WaitingListener::sDoneCount=%d targetTimes=%d",
              WaitingListener::sDoneCount, targetTimes);
      if (WaitingListener::sDoneCount >= targetTimes &&
          (10 - interval) * time_slice >= least_wait_sec) {
        VSDOF_LOGD("waitRequest: return true!!");
        return true;
      }
    }

    t.tv_sec = waitSec;
    t.tv_nsec = waitNSec;
    if (nanosleep(&t, NULL) != 0) {
      break;
    }
  } while (interval--);

  VSDOF_LOGD("waitRequest: return false!!");
  return false;
}

UT::UT() {
  VSDOF_LOGI("+");
  // construct logical camera info
  if (!__constructLogicalCamInfo()) {
    return;
  }

  {
    auto pLogicalProvider = NSCam::ILogicalCamInfoProvider::getInstance();
    auto sensorList = pLogicalProvider->getSensorIds(m_logical_device_id);
    m_sensor_ids.resize(sensorList.size());
    std::copy(sensorList.begin(), sensorList.end(), m_sensor_ids.begin());
  }

  // set logical device id
  StereoSettingProvider::setLogicalDeviceID(m_logical_device_id);

  // power on sensor
  m_is_ready_to_ut = __powerOnSensor();
  VSDOF_LOGI("-, isReadyToUT: %d", m_is_ready_to_ut);
}

UT::~UT() {
  VSDOF_LOGI("+");
  __powerOffSensor();
  VSDOF_LOGI("-");
}

bool UT::__constructLogicalCamInfo() {
  VSDOF_LOGI("+");
  // make device list
  NSCam::IHalLogicalDeviceList* pHalDeviceList = MAKE_HalLogicalDeviceList();
  if (pHalDeviceList == nullptr) {
    VSDOF_LOGE("Cannot get logical device list");
    return false;
  }
  m_device_count = pHalDeviceList->searchDevices();
  m_sensor_count = pHalDeviceList->queryNumberOfSensors();

  VSDOF_LOGI("SensorCount:%zu, DeviceCount:%zu (1)",
              m_sensor_count, m_device_count);

  // Add device info to NSCam::ILogicalCamInfoProvider in mtkcam-core
  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  size_t instanceId = 0;
  for (; instanceId < m_sensor_count; ++instanceId) {
    NSCam::LogicalCamInfo_T info;
    info.deviceName = std::to_string(instanceId);

    auto driverName = pHalSensorList->queryDriverName(instanceId);
    if (driverName) {
      info.driverName = driverName;
    }

    VSDOF_LOGI("info.deviceName:%s, info.driverName:%s",
                info.deviceName.c_str(), info.driverName.c_str());

    NSCam::ILogicalCamInfoProvider::getInstance()->addDeviceInfo(
        instanceId, info);
  }

  for (; instanceId < m_device_count; ++instanceId) {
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

    VSDOF_LOGI("info.deviceName:%s, info.driverName:%s",
                info.deviceName.c_str(), info.driverName.c_str());

    NSCam::ILogicalCamInfoProvider::getInstance()->addDeviceInfo(
        instanceId, info);
  }

  m_device_count =
    NSCam::ILogicalCamInfoProvider::getInstance()->queryNumberOfDevices();

  VSDOF_LOGI("SensorCount:%zu, DeviceCount:%zu (2)",
              m_sensor_count, m_device_count);

  VSDOF_LOGI("-");
  return true;
}

bool UT::__powerOnSensor() {
  VSDOF_LOGI("+");
  bool ret = false;
  //======== Power on sensor ==========
  if (m_sensor_ids.size() < 2) {
    return false;
  }
  __powerController = NSCam::IPowerOnOffController::create();
  if (__powerController) {
    if (!__powerController->powerOn(m_sensor_ids)) {
      ret = false;
      VSDOF_LOGE("sensor power on failed");
    }
  } else {
    ret = false;
    VSDOF_LOGE("Create PowerOnOffController failed");
  }
  VSDOF_LOGI("-");
  return true;
}

bool UT::__powerOffSensor() {
  VSDOF_LOGI("+");
  if (__powerController) {
    __powerController->powerOff(m_sensor_ids);
  }
  __powerController = nullptr;
  VSDOF_LOGI("-");
  return true;
}

bool prepareMetadata(const DepthParamPtr& param,
                     DepthEnquePack& pack) {
  TRACE_FUNC_ENTER();
  auto pAppIn = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_IN_APP, pAppIn.get());
  }
  auto pHalIn1 = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_IN_HAL_MAIN1, pHalIn1.get());
  }
  auto pHalIn2 = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_IN_HAL_MAIN2, pHalIn2.get());
  }
  auto pP1RetIn = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_IN_P1_RETURN, pP1RetIn.get());
  }
  auto pAppOut = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_OUT_APP, pAppOut.get());
  }
  auto pHalOut = std::make_shared<IMetadata>();
  {
    param->pushMetadata(BID_META_OUT_HAL, pHalOut.get());
  }

  {
    pack.mInput.mAppIn = pAppIn;
    pack.mInput.mHalIn1 = pHalIn1;
    pack.mInput.mHalIn2 = pHalIn2;
    pack.mInput.mP1RetIn = pP1RetIn;
    pack.mOutput.mAppOut = pAppOut;
    pack.mOutput.mHalOut = pHalOut;
  }
  TRACE_FUNC_EXIT();
  return true;
}

void createImageBuffers(IImageBufferPtr& pMain1FE,
                        IImageBufferPtr& pMain2FE,
                        IImageBufferPtr& pMain1Depth,
                        IImageBufferPtr& pMain2Depth,
                        IImageBufferPtr& pMain1AIStream) {
  TRACE_FUNC_ENTER();
  using ImgParam = mcam::IImageBufferAllocator::ImgParam;
  StereoHAL::ENUM_STEREO_SCENARIO scenario =
      StereoHAL::eSTEREO_SCENARIO_PREVIEW;
  const MUINT usage = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
  // create ImgParam
  ImgParam imgParam_FE1 = getImgParam_FEMain1(scenario);
  ImgParam imgParam_FE2 = getImgParam_FEMain2(scenario);
  ImgParam imgParam_Depth1 = getImgParam_DepthMain1(scenario);
  ImgParam imgParam_Depth2 = getImgParam_DepthMain2(scenario);
  ImgParam imgParam_AIStream1 = getImgParam_AIStreamMain1(scenario);
  // create empty image buffer
  pMain1FE = createBuffer(imgParam_FE1, "FE1", usage);
  pMain2FE = createBuffer(imgParam_FE2, "FE2", usage);
  pMain1Depth = createBuffer(imgParam_Depth1, "Depth1", usage);
  pMain2Depth = createBuffer(imgParam_Depth2, "Depth2", usage);
  pMain1AIStream = createBuffer(imgParam_AIStream1, "AIStream1", usage);
  TRACE_FUNC_EXIT();
}

bool prepareInputBuffer(const DepthParamPtr& param,
                        DepthEnquePack& pack) {
  TRACE_FUNC_ENTER();
  // create empty buffer
  IImageBufferPtr main1FE, main2FE, main1Depth, main2Depth, main1AIStream;
  createImageBuffers(main1FE, main2FE, main1Depth, main2Depth, main1AIStream);

  // prepare input buffers
  param->pushImageBuffer(BID_ROOT_IN_DEPTH1, {main1Depth.get(), MRect()});
  param->pushImageBuffer(BID_ROOT_IN_DEPTH2, {main2Depth.get(), MRect()});
  param->pushImageBuffer(BID_ROOT_IN_FE1, {main1FE.get(), MRect()});
  param->pushImageBuffer(BID_ROOT_IN_FE2, {main2FE.get(), MRect()});

  // set input buffer to enque pack to control lifecycle
  pack.mInput.mFE1 = main1FE;
  pack.mInput.mFE2 = main2FE;
  pack.mInput.mDepth1 = main1Depth;
  pack.mInput.mDepth2 = main2Depth;
  pack.mInput.mAIStream1 = main1AIStream;

  TRACE_FUNC_EXIT();
  return true;
}

bool prepareOutputBuffer(const DepthParamPtr& param,
                         DepthEnquePack& pack) {
  TRACE_FUNC_ENTER();
  // create empty buffer
  IImageBufferPtr buffer;
  mcam::IImageBufferAllocator::ImgParam imgParam_DMBG = getImgParam_DMBG();
  buffer = createBuffer(imgParam_DMBG, "imgParam_DMBG",
                        mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                        mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);
  // prepare output buffers
  param->pushImageBuffer(BID_GF_OUT_DMBG, {buffer.get(), MRect()});

  // set input buffer to enque pack to control lifecycle
  pack.mOutput.mDMBG = buffer;
  TRACE_FUNC_EXIT();
  return true;
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
