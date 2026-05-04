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

#ifndef HW_AOV_SRC_PLAT_ISP7S_AOVSENSOR_H_
#define HW_AOV_SRC_PLAT_ISP7S_AOVSENSOR_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h>
#include <mtkcam-interfaces/hw/aov/AOVSensor.h>

#include <memory>
#include <set>
#include <vector>
#include <map>
#include <unordered_map>
#include <tuple>
#include <utility>

#include "AOVConfig.h"
#include "IAOVSensor.h"
#include "IAOVCustom.h"
#include "SystemLog.h"

class AOVSensor : public IAOVSensor {
 public:
  AOVSensor()
    : custom_(IAOVCustom::getInstance()),
      test_model_(0),
      sensor_setup_(false),
      sensor_start_(false),
      sensor_dev_(nullptr),
      sensor_cur_(-1),
      sensor_pipe_(nullptr) {
    scenario_ = { SENSOR_SCENARIO_ID_CUSTOM1,
      SENSOR_SCENARIO_ID_CUSTOM2, SENSOR_SCENARIO_ID_CUSTOM3,
      SENSOR_SCENARIO_ID_CUSTOM4, SENSOR_SCENARIO_ID_CUSTOM5,
      SENSOR_SCENARIO_ID_CUSTOM6, SENSOR_SCENARIO_ID_CUSTOM7,
      SENSOR_SCENARIO_ID_CUSTOM8, SENSOR_SCENARIO_ID_CUSTOM9,
      SENSOR_SCENARIO_ID_CUSTOM10 };

    sensor_list_ = NSCam::IHalSensorList::get();
    sensor_list_->searchSensors();

    pipe_mgr_ = NSCam::camsys::pipemgr::isp7::IPipeMgr::getInstance();
    provider_ = pipe_mgr_->getSensorPipeProvider();
  }

  AOVSensor(const AOVSensor& other) = delete;

  AOVSensor(AOVSensor&&) = delete;

  AOVSensor& operator=(const AOVSensor&) = delete;

  AOVSensor& operator=(AOVSensor&&) = delete;

  ~AOVSensor() {
    resetSensor();

    if (provider_) {
      provider_.reset();
    }

    if (pipe_mgr_) {
      pipe_mgr_->cleanInstance();
      pipe_mgr_.reset();
    }

    if (sensor_list_) {
      sensor_list_ = nullptr;
    }
  }

  std::vector<int32_t> querySensors();

  int getSensorDev(int32_t sensorID);

  std::vector<SensorInfo> getSensorInfo(int32_t sensorID);

  int getSensorMode(int32_t sensorID, uint32_t &mode);

  int startSensor(UserParam& userParam);

  int stopSensor();

 private:
  void setupSensors() {
    test_model_ = NSCam::Utils::Properties::property_get_int32(
        "vendor.aovstream.test_model", 0);

    int view_mode = NSCam::Utils::Properties::property_get_int32(
      "vendor.aovstream.view_mode", 0);

    setup_lock_.lock();

    if (false == sensor_setup_) {
      sensor_id_.clear();
      sensor_info_.clear();

      int count = sensor_list_->queryNumberOfSensors();
      for (int i = 0; i < count; i++) {
        auto index = sensor_list_->sensorIdx2PhyDeviceId(i);
        int dual = sensor_list_->querySensorDevIdx(index);

        NSCam::SensorStaticInfo data;
        sensor_list_->querySensorStaticInfo(dual, &data);

        uint32_t face = sensor_list_->queryFacingDirection(index);

        LOG_INF("Sensor index(%d), orientation(%d), face(%d)",
          index, data.SensorOrientation, face);

        SensorMap sensor_map;

        sensor_map.clear();
        for (int inner = 0; inner < scenario_.size(); inner++) {
          int scenario = scenario_[inner];
          if ((scenario < SENSOR_SCENARIO_ID_MIN) ||
              (scenario >= SENSOR_SCENARIO_ID_MAX)) {
            LOG_INF("invalid aov sensor scenario(%d)", scenario);
            continue;
          }

          LOG_INF("setup aov sensor scenario(%d)", scenario);

          int sensor_width = data.mode_stats[scenario].cropInfo.w2_tg_size;
          int sensor_height = data.mode_stats[scenario].cropInfo.h2_tg_size;
          int frame_rate = data.mode_stats[scenario].fps / 10;
          int sensor_ae = data.mode_stats[scenario].Mode_AE_Ctrl_Support;
          if (view_mode && (sensor_ae == 0)) {
            LOG_INF("bypass sensing mode(%d)", scenario);
            continue;
          } else if (!view_mode && (sensor_ae == 1)) {
            LOG_INF("bypass viewing mode(%d)", scenario);
            continue;
          }

          if ((test_model_ == 1) ||
              ((sensor_width > 0) &&
               (sensor_width <= AOV_MAX_SENSOR_WIDTH) &&
               (sensor_height > 0) &&
               (sensor_height <= AOV_MAX_SENSOR_HEIGHT) &&
               (frame_rate > 0) &&
               (frame_rate <= AOV_MAX_FRAME_RATE))) {
            const SensorKey &key = std::make_tuple(index,
              sensor_width, sensor_height);
            if (sensor_map.find(key) != sensor_map.end()) {
              auto &info = sensor_map[key];

              info.frame_rate.push_back(frame_rate);

              SensorMode mode;

              mode.sensor_type = data.mode_stats[scenario].sensorType;
              mode.sensor_bit = data.mode_stats[scenario].rawSensorBit;
              mode.sensor_ae = data.mode_stats[scenario].Mode_AE_Ctrl_Support;
              mode.format_order = data.mode_stats[scenario].sensorFormatOrder;
              mode.frame_rate = frame_rate;
              mode.sensor_scene = scenario;

              info.sensor_mode.push_back(mode);

              LOG_INF("Add sensor(%d) width(%d), height(%d), fps(%d/%lu)",
                index, sensor_width, sensor_height, frame_rate,
                  info.frame_rate.size());
            } else {
              SensorInfo info;

              info.sensor_orient = data.SensorOrientation;
              info.sensor_face = ((face == 0)?
                AOV_SENSOR_FACE_BACK: AOV_SENSOR_FACE_FRONT);
              info.sensor_width = sensor_width;
              info.sensor_height = sensor_height;
              info.frame_rate.push_back(frame_rate);

              SensorMode mode;

              mode.sensor_type = data.mode_stats[scenario].sensorType;
              mode.sensor_bit = data.mode_stats[scenario].rawSensorBit;
              mode.sensor_ae = data.mode_stats[scenario].Mode_AE_Ctrl_Support;
              mode.format_order = data.mode_stats[scenario].sensorFormatOrder;
              mode.frame_rate = frame_rate;
              mode.sensor_scene = scenario;

              info.sensor_mode.push_back(mode);

              LOG_INF("Add sensor(%d) width(%d), height(%d), fps(%d), "
                "orient(%d), face(%d), type(%d), bit(%d)",
                index, sensor_width, sensor_height,
                frame_rate, info.sensor_orient, info.sensor_face,
                mode.sensor_type, mode.sensor_bit);

              sensor_map[key] = info;
            }
          }
        }

        if (sensor_map.size()) {
          for (auto &itor : sensor_map) {
            sensor_info_.insert(std::make_pair(index, itor.second));
          }

          sensor_id_.insert(index);
        }
      }

      sensor_setup_ = true;
    }

    setup_lock_.unlock();
  }

  int startDevice(UserParam& userParam);

  int startPipeline(UserParam& userParam);

  int stopDevice();

  int stopPipeline();

  void resetSensor();

  using SensorKey = std::tuple<int, int, int>;

  struct SensorHash {
    template <typename T1, typename T2, typename T3>
    std::size_t operator()(const std::tuple<T1, T2, T3> key) const {
      return std::get<0>(key) ^
             std::get<1>(key) ^
             std::get<2>(key);
    }
  };

  using SensorMap = std::unordered_map<SensorKey, SensorInfo, SensorHash>;

  IAOVCustom& custom_;

  int32_t test_model_;

  bool sensor_setup_;
  bool sensor_start_;
  std::mutex setup_lock_;

  std::vector<uint32_t> scenario_;

  std::set<int32_t> sensor_id_;

  std::multimap<int32_t, SensorInfo> sensor_info_;

  // For available sensors
  NSCam::IHalSensorList* sensor_list_;
  NSCam::IHalSensor* sensor_dev_;
  int sensor_cur_;

  // For sensor pipe control
  std::shared_ptr<NSCam::camsys::pipemgr::isp7::IPipeMgr> pipe_mgr_;
  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ISensorPipeProvider> provider_;
  std::shared_ptr<NSCam::camsys::pipemgr::isp7::ISensorPipe> sensor_pipe_;
};

#endif  // HW_AOV_SRC_PLAT_ISP7S_AOVSENSOR_H_
