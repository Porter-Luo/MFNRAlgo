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

#include "hw/aov/src/plat/isp7s/AOVSensor.h"

#include <vector>
#include <utility>
#include <memory>

IAOVSensor& IAOVSensor::getInstance() {
  static AOVSensor sensor;

  return sensor;
}

std::vector<int32_t> AOVSensor::querySensors() {
  std::vector<int32_t> result;

  LOG_INF("AOV sensor query+");

  setupSensors();

  result.assign(sensor_id_.begin(), sensor_id_.end());

  LOG_INF("AOV sensor query-");

  return result;
}

int AOVSensor::getSensorDev(int32_t sensorID) {
  LOG_INF("AOV sensor dev+");

  setupSensors();

  int device = sensor_list_->querySensorDevIdx(sensorID);

  LOG_INF("AOV sensor dev-");

  return device;
}

std::vector<SensorInfo> AOVSensor::getSensorInfo(int32_t sensorID) {
  LOG_INF("AOV sensor info+");

  setupSensors();

  std::vector<SensorInfo> info;

  std::transform(
    sensor_info_.lower_bound(sensorID),
    sensor_info_.upper_bound(sensorID + 1),
    std::back_inserter(info),
    [](std::pair<int32_t, SensorInfo> value) {
      return value.second;
    });

  for (auto &itor : info) {
    LOG_INF("width(%d), height(%d), size(%lu)",
      itor.sensor_width, itor.sensor_height, itor.frame_rate.size());
  }

  LOG_INF("AOV sensor info-");

  return info;
}

int AOVSensor::getSensorMode(int32_t sensorID, uint32_t &mode) {
  LOG_INF("AOV sensor Mode+");

  setupSensors();

  std::vector<SensorInfo> info;

  std::transform(
    sensor_info_.lower_bound(sensorID),
    sensor_info_.upper_bound(sensorID + 1),
    std::back_inserter(info),
    [](std::pair<int32_t, SensorInfo> value) {
      return value.second;
    });

  int ret = custom_.queryDetectMode(info[0].sensor_width,
    info[0].sensor_height, mode);
  if (ret < 0) {
    LOG_ERR("failed to query detect mode (%d/%d)",
      info[0].sensor_width, info[0].sensor_height);
    return ret;
  }

  LOG_INF("AOV sensor Mode-");

  return 0;
}

int AOVSensor::startDevice(UserParam& userParam) {
  uint32_t sensor_id = userParam.sensor_id;

  sensor_dev_ = sensor_list_->createSensor("AOV", sensor_id);
  if (sensor_dev_ == nullptr) {
    LOG_ERR("invalid null sensor device for id(%d)", sensor_id);
    return -1;
  }

  MBOOL status = sensor_dev_->switchAovMclkUlposc("AOV",
    reinterpret_cast<MUINT*>(&sensor_id));
  if (status == MFALSE) {
    sensor_dev_->destroyInstance("AOV");
    sensor_dev_ = nullptr;

    LOG_ERR("failed to switch aov sensor(%d) mclk to ulposc", sensor_id);
    return -1;
  }

  status = sensor_dev_->powerOn("AOV", 1,
    reinterpret_cast<MUINT*>(&sensor_id));
  if (status == MFALSE) {
    sensor_dev_->destroyInstance("AOV");
    sensor_dev_ = nullptr;

    LOG_ERR("failed to power on sensor device(%d)", sensor_id);
    return -1;
  }

  sensor_cur_ = sensor_id;

  return 0;
}

int AOVSensor::stopDevice() {
  if (sensor_dev_ != nullptr) {
    sensor_dev_->powerOff("AOV", 1,
      reinterpret_cast<const unsigned int *>(&sensor_cur_));
    sensor_dev_->switchAovMclkNormal("AOV",
      reinterpret_cast<const unsigned int *>(&sensor_cur_));
    sensor_dev_->destroyInstance("AOV");
    sensor_dev_ = nullptr;
    sensor_cur_ = -1;
  }

  return 0;
}

int AOVSensor::startPipeline(UserParam& userParam) {
  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeploymentBuilder>
    deployBuilder =
      NSCam::camsys::pipemgr::isp7::IPipeMgr::getInstance()
        ->getDeploymentBuilder();

  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeployment>
    configDeploy = deployBuilder->createCamsysDeployment();

  std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipelineDeployment>
    pipeDeploy = configDeploy->getPipeline();

  std::unique_ptr<NSCam::camsys::pipemgr::isp7::IRequestLicense>
    license = pipe_mgr_->acquire();
  if (license == nullptr) {
    LOG_ERR("failed to acquire request license");
    return -1;
  }

  NSCam::camsys::pipemgr::isp7::SensorInfo sensorInfo;
  sensorInfo.id = userParam.sensor_id;
  sensorInfo.size.w = userParam.sensor_width;
  sensorInfo.size.h = userParam.sensor_height;
  sensorInfo.sensorMode = NSCam::camsys::pipemgr::isp7::NORMAL;
  sensorInfo.sensorScenario = userParam.sensor_scene;
  sensorInfo.fps = userParam.frame_rate;

  LOG_DBG("sensor scenario id %d", sensorInfo.sensorScenario);

  pipeDeploy->setSensor(sensorInfo);

  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ICamsysDeployment>
    resultDeploy = deployBuilder->createCamsysDeployment();

  NSCam::camsys::pipemgr::isp7::IPipeMgr::PipelineDeployStatus build =
    pipe_mgr_->tryBuild(configDeploy, resultDeploy);
  int32_t status = std::get<2>(build.begin()->second);
  if (status != (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
    pipe_mgr_->release(std::move(license));

    LOG_ERR("failed to build sensor pipe(%d)", status);
    return -1;
  }

  NSCam::camsys::pipemgr::isp7::IPipeMgr::PipelineDeployStatus config =
    pipe_mgr_->configure(configDeploy, license);
  status = std::get<2>(config.begin()->second);
  if (status != (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
    pipe_mgr_->release(std::move(license));

    LOG_ERR("failed to configure sensor pipe(%d)", status);
    return -1;
  }

  sensor_pipe_ = provider_->createSensorPipe(userParam.sensor_id);
  if (sensor_pipe_ == nullptr) {
    pipe_mgr_->release(std::move(license));

    LOG_ERR("failed to create sensor pipe");
    return -1;
  }

  if (test_model_) {
    status = sensor_pipe_->startSensor(
      NSCam::camsys::pipemgr::isp7::SENSOR_STREAM_MODE_AOV_TEST);

    userParam.sensor_width = AOV_MAX_SENSOR_WIDTH;
    userParam.sensor_height = AOV_MAX_SENSOR_HEIGHT;
    userParam.main_width = AOV_MAX_SENSOR_WIDTH;
    userParam.main_height = AOV_MAX_SENSOR_HEIGHT;
    userParam.sub_width = AOV_MAX_SENSOR_WIDTH;
    userParam.sub_height = AOV_MAX_SENSOR_HEIGHT;
    userParam.frame_rate = AOV_MAX_FRAME_RATE;
  } else {
    status = sensor_pipe_->startSensor(
      NSCam::camsys::pipemgr::isp7::SENSOR_STREAM_MODE_AOV_REAL);
  }
  if (status != (int32_t)NSCam::camsys::pipemgr::isp7::EPipeMgr::NO_ERROR) {
    pipe_mgr_->release(std::move(license));
    provider_->destroySensorPipe(sensor_pipe_->getId());
    sensor_pipe_.reset();

    LOG_ERR("failed to start sensor pipe(%d)", status);
    return -1;
  }

  pipe_mgr_->release(std::move(license));

  return 0;
}

int AOVSensor::stopPipeline() {
  if (sensor_pipe_ != nullptr) {
    if (test_model_) {
      sensor_pipe_->stopSensor(
        NSCam::camsys::pipemgr::isp7::SENSOR_STREAM_MODE_AOV_TEST);
    } else {
      sensor_pipe_->stopSensor(
        NSCam::camsys::pipemgr::isp7::SENSOR_STREAM_MODE_AOV_REAL);
    }
    provider_->destroySensorPipe(sensor_pipe_->getId());
    sensor_pipe_.reset();
  }

  return 0;
}

int AOVSensor::startSensor(UserParam& userParam) {
  LOG_INF("AOV sensor start(%p)+", &userParam);

  setupSensors();

  int main_width;
  int main_height;
  int sub_width;
  int sub_height;

  int ret = custom_.queryFrameInfo(userParam.sensor_width,
    userParam.sensor_height, userParam.frame_mode, main_width,
    main_height, sub_width, sub_height);
  if (ret < 0) {
    LOG_ERR("failed to query frame info for sensor(%d, %d)",
      userParam.sensor_width, userParam.sensor_height);
    return ret;
  }

  userParam.main_width = main_width;
  userParam.main_height = main_height;
  userParam.sub_width = sub_width;
  userParam.sub_height = sub_height;

  uint32_t sensor_id = userParam.sensor_id;

  auto info = sensor_info_.equal_range(sensor_id);
  for (auto &entry = info.first; entry != info.second; ++entry) {
    if ((entry->second.sensor_width == userParam.sensor_width) &&
        (entry->second.sensor_height == userParam.sensor_height)) {
      const std::vector<uint32_t> &frame_rate = entry->second.frame_rate;
      const std::vector<SensorMode> &sensor_mode = entry->second.sensor_mode;

      int sensor_scene = -1;
      int sensor_type;
      int sensor_bit;
      int sensor_ae;
      int format_order;
      for (int index = frame_rate.size() - 1; index >= 0; index--) {
        if (frame_rate[index] == userParam.frame_rate) {
          sensor_scene = sensor_mode[index].sensor_scene;
          sensor_type = sensor_mode[index].sensor_type;
          sensor_bit = sensor_mode[index].sensor_bit;
          sensor_ae = sensor_mode[index].sensor_ae;
          format_order = sensor_mode[index].format_order;
          break;
        }
      }

      if (sensor_scene < 0) {
        LOG_ERR("failed to find scenario for the frame rate(%d)",
          userParam.frame_rate);
        return -1;
      }

      userParam.sensor_orient = entry->second.sensor_orient;
      userParam.sensor_face = entry->second.sensor_face;
      userParam.sensor_scene = sensor_scene;
      userParam.sensor_type = sensor_type;
      userParam.sensor_bit = sensor_bit;
      userParam.sensor_ae = sensor_ae;
      userParam.format_order = format_order;
      break;
    }
  }

  if ((userParam.sensor_width <= 0) ||
      (userParam.sensor_height <= 0) ||
      (userParam.frame_rate <= 0)) {
    LOG_ERR("invalid sensor(%d) width(%d), height(%d) or frame rate(%d)",
      sensor_id, userParam.sensor_width, userParam.sensor_height,
      userParam.frame_rate);
    return -1;
  }

  ret = startDevice(userParam);
  if (ret < 0) {
    LOG_ERR("failed to start sensor(%d) device: %d", sensor_id, ret);
    return -1;
  }

  ret = startPipeline(userParam);
  if (ret < 0) {
    stopDevice();

    LOG_ERR("failed to start sensor(%d) pipeline: %d", sensor_id, ret);
    return -1;
  }

  sensor_start_ = true;

  LOG_INF("AOV sensor start(%p)-", &userParam);

  return 0;
}

void AOVSensor::resetSensor() {
  if (sensor_start_) {
    stopPipeline();
    stopDevice();
    sensor_start_ = false;
  }
}

int AOVSensor::stopSensor() {
  LOG_INF("AOV sensor stop+");

  resetSensor();

  LOG_INF("AOV sensor stop-");

  return 0;
}
