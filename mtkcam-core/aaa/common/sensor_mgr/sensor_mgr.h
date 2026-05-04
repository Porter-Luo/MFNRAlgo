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
/* MediaTek Inc. (C) 2010. All rights reserved.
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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#ifndef AAA_COMMON_SENSOR_MGR_SENSOR_MGR_H_
#define AAA_COMMON_SENSOR_MGR_SENSOR_MGR_H_

#include <stdint.h>
#include <sensors_tuning_custom.h>
#include <sensor_mgr_if.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

//--- Sensor output result ---//
#define SENSOR_NAME_MAX 32
#define SENSORMGR_SENSOR_IDX_MAX 10

typedef enum {
  kSensorTypeALS = 0,
  kSensorTypeFlicker = 1,
  kSensorTypeColor = 2,
  kSensorTypeNumber = 3,
} SensorType;

typedef enum {
  kSensorFacingFront = 0,
  kSensorFacingBack = 1,
  kSensorFacingNumber = 2,
} SensorFacing;

struct sensor_setting {
  bool enable;
  bool pause;
  bool resume;
  int8_t data_interval_ms;
};

struct sensor_color_result {};

struct sensor_als_raw_data {
  float brightness;
};

struct sensor_flicker_result {
  uint8_t flicker_status;
  uint8_t flicker_confidence;
  uint16_t flicker_frequency;
  uint8_t flicker_ac_dc_ratio_x100;
  uint8_t flicker_secondary_result_enable;
  uint8_t flicker_status_secondary;
  uint8_t flicker_confidence_secondary;
  uint16_t flicker_frequency_secondary;
};

struct sensor_als_info {
  bool enable;
  char name[SENSOR_NAME_MAX];
  int32_t sensor_ID;
  sensor_als_raw_data raw;
  sensor_flicker_result result;
};

struct sensor_flicker_raw_data {
  float flicker_freq_domain_freq1;
  float flicker_freq_domain_freq2;
  float flicker_freq_domain_mag1;
  float flicker_freq_domain_mag2;
  float flicker_time_domain_avg;
  float flicker_time_domain_max;
  float flicker_time_domain_min;
  float sampling_rate;
};

struct sensor_flicker_info {
  bool enable;
  char name[SENSOR_NAME_MAX];
  int32_t sensor_ID;
  sensor_flicker_raw_data raw;
  sensor_flicker_result result;
};

struct sensor_color_raw_data {
  float cct;
  float r;
  float g;
  float b;
  float clear;
  float wideband;
  float ir_ratio;
  float x;
  float y;
  float lux;
};

struct sensor_color_info {
  bool enable;
  char name[SENSOR_NAME_MAX];
  int32_t sensor_ID;
  sensor_color_raw_data raw;
  sensor_color_result result;
};

struct sensor_output_result {
  int8_t color_primary_facing;
  int8_t color_secondary_facing;
  int8_t flicker_primary_facing;
  int8_t flicker_primary_type;
  int8_t flicker_secondary_facing;
  int8_t flicker_secondary_type;
  sensor_als_info als_info[kSensorFacingNumber];
  sensor_flicker_info flicker_info[kSensorFacingNumber];
  sensor_color_info color_info[kSensorFacingNumber];
  sensor_setting setting[kSensorTypeNumber][kSensorFacingNumber];
};

class ISensor;

class SensorMgr : public ISensorMgr {
 public:
  static SensorMgr& GetInstance(int sensor_index);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //    Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  // SensorMgr(SensorMgr const&) = delete;
  // SensorMgr& operator=(SensorMgr const&) = delete;
  explicit SensorMgr(int sensor_index);

 public:
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //    Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

  // =====Init===== //
  int32_t Init(const SensorFuncPtr& func_ptr);
  int32_t Config(const sensor_config_info& config_data);
  int32_t Start(const sensor_start_info& start_data);
  // =====Per-frame===== //
  int32_t SetParam();
  int32_t DoCalculation(const sensor_calc_info& info);
  int32_t GetResult(std::vector<uint8_t>* const output, int32_t orientation);
  // =====Uninit===== //
  int32_t Stop(const sensor_stop_info& stop_data);
  int32_t Uninit();
  int32_t SendSensorCtrl(eSensorCtrl ctrl_enum,
                         void* ctrl_in, int size_in,
                         void* ctrl_out, int size_out);

 private:
  std::string GetNameByType(eSensorType type);
  std::unique_ptr<ISensor> CreateSensor(eSensorType type);
  int32_t RegisterSensorsByCameraSensorDev(int sensor_orientation);
  int32_t UnregisterSensorsByCameraSensorDev(int sensor_orientation);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //                                 member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  mutable std::mutex user_lock_;
  std::vector<std::unique_ptr<ISensor>> working_sensors_;
  std::string sensor_name_[kSensorTypeNumber][kSensorFacingNumber];
  int sensor_index_;
};

class ISensor{
 public:
  virtual int32_t Calculate(const sensor_calc_info& info) = 0;
  virtual int32_t GetResult(sensor_output_result* info) = 0;
  virtual int32_t GetTuningParameter(int sensor_index) = 0;
  int32_t GetUserCount() {
    return user_count_;
  }
  eSensorType GetSensorType() {
    return type_;
  }
  std::string GetSensorName() {
    return name_;
  }
  int32_t GetSensorID() {
    return id_;
  }
  int32_t AddUserCount() {
    return ++user_count_;
  }
  int32_t SubUserCount() {
    return --user_count_;
  }

  virtual ~ISensor() = 0;

  int sensor_index_;

 protected:
  ISensor(eSensorType type, std::string name, int32_t id)
    : type_(type), name_(name), id_(id), user_count_(0) {
    AddUserCount();
  }


 public:
  eSensorType type_;
  std::string name_;
  int32_t id_;
  int32_t user_count_;
};

class ALSSensor : public ISensor {
 public:
  ALSSensor(eSensorType type, std::string name, int32_t id);
  int32_t Calculate(const sensor_calc_info& info);
  int32_t GetResult(sensor_output_result* info);
  int32_t GetTuningParameter(int sensor_index);

 private:
  static const uint8_t kALSSensorDataCount = 100;
  static const uint8_t kGyroSensorDataCount = 200;
  static const uint8_t kAccSensorDataCount = 200;
  struct ALSCalcInput {
    sensor_calc_input input;
    float* als_data;
    int16_t als_data_count;
    float gyro_data[3][kGyroSensorDataCount];
    int16_t gyro_data_count;
    float acc_data[3][kAccSensorDataCount];
    int16_t acc_data_count;
  };
  struct ALSCalcOutput {
    sensor_flicker_result result;
  };

 private:
  int32_t ResetALSSensorData();
  int32_t Dump(ALSCalcInput& in);
  int32_t CalculateALS(ALSCalcInput& in, ALSCalcOutput& out);

  bool als_enable_;
  int8_t als_sensor_data_index_;
  float als_sensor_data_[kALSSensorDataCount];
  int64_t als_sensor_timestamp_[kALSSensorDataCount];
  int8_t motion_data_index;
  float gyro_data_[3][kGyroSensorDataCount];
  int64_t gyro_data_timestamp_[kGyroSensorDataCount];
  float acc_data_[3][kAccSensorDataCount];
  int64_t acc_data_timestamp_[kAccSensorDataCount];
  void* als_tuning_para_;
  sensor_flicker_result als_result_;
};

class FlickerSensor : public ISensor {
 public:
  FlickerSensor(eSensorType type, std::string name, int32_t id);
  int32_t Calculate(const sensor_calc_info& info);
  int32_t GetResult(sensor_output_result* info);
  int32_t GetTuningParameter(int sensor_index);

 private:
  struct FlickerCalcInput {
    sensor_calc_input input;
    sensor_flicker_raw_data flicker_data;
    float gyro_data[3];
    float acce_data[3];
  };
  struct FlickerCalcOutput {
    sensor_flicker_result result;
  };

 private:
  int32_t CalculateFlicker(FlickerCalcInput& in, FlickerCalcOutput& out);

  bool flicker_enable_;
  void* flicker_tuning_para_;
  sensor_flicker_result flicker_result_;
  sensor_flicker_raw_data flicker_data_;
};

class ColorSensor : public ISensor {
 public:
  ColorSensor(eSensorType type, std::string name, int32_t id);
  int32_t Calculate(const sensor_calc_info& info);
  int32_t GetResult(sensor_output_result* info);
  int32_t GetTuningParameter(int sensor_index);

 private:
  struct ColorCalcInput {
    sensor_calc_input input;
    sensor_color_raw_data color_data;
  };
  struct ColorCalcOutput {
    sensor_color_result result;
  };

 private:
  int32_t CalculateColor(ColorCalcInput& in, ColorCalcOutput& out);

  bool color_enable_;
  void* color_tuning_para_;
  sensor_color_result color_result_;
  sensor_color_raw_data color_data_;
};

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};
#endif  // AAA_COMMON_SENSOR_MGR_SENSOR_MGR_H_
