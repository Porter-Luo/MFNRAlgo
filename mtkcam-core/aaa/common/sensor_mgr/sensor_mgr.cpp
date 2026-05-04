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
#define LOG_TAG "[sensor_mgr]"

#include <sensor_mgr.h>

#include <alsflicker_general_type.h>
#include <alsflicker_if.h>
#include <sensors_color_if.h>
#include <sensors_flicker_if.h>
#include <sys/stat.h>
#include <sys/types.h>

#include <array>
#include <string>
#include <memory>

#define ALS_DATA_PATH "/data/vendor/flicker/als"

#define PROP_SENSOR_MGR_LOG_LEVEL "vendor.debug.sensor_mgr.log.level"
#define PROP_SENSOR_MGR_NAME "vendor.debug.sensor_mgr.name"
#define PROP_SENSOR_MGR_ENABLE "vendor.debug.sensor_mgr.enable"
#define PROP_SENSOR_MGR_ALS_DUMP "vendor.debug.sensor_mgr.light.dump"

static SensorFuncPtr externalFunc;
static int8_t isDebug = 0;
static int32_t myPrint(const char* format, ...);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGD(fmt, arg...) \
  {char str[4096]; \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (externalFunc.LogOut != nullptr && log_len >= 0) { \
      externalFunc.LogOut(0, LOG_TAG, str); \
  }}
#define MY_LOGI(fmt, arg...) \
  {char str[4096]; \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (externalFunc.LogOut != nullptr && log_len >= 0) { \
      externalFunc.LogOut(1, LOG_TAG, str); \
  }}
#define MY_LOGE(fmt, arg...) \
  {char str[4096]; \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (externalFunc.LogOut != nullptr && log_len >= 0) { \
      externalFunc.LogOut(3, LOG_TAG, str); \
  }}
#define ALG_LOG(fmt, arg...) \
  {char str[4096]; \
  int log_len = snprintf(str, sizeof(str), fmt, ##arg); \
  if (externalFunc.LogOut != nullptr && log_len >= 0) { \
      externalFunc.LogOut(0, "", str); \
  }}

#define LOGD(level, ...) \
  do {                        \
    if (level <= isDebug) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define LOGI(level, ...) \
  do {                        \
    if (level <= isDebug) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define LOGE(level, ...) \
  do {                        \
    if (level <= isDebug) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)

#define PROPERTY_GET_32(STR, VAL) \
  ((externalFunc.PropertyGet32 != nullptr) ? \
    externalFunc.PropertyGet32(STR, VAL) : 0)
#define PROPERTY_GET(STR, VAL, DVAL) \
  ((externalFunc.PropertyGet != nullptr) ? \
    externalFunc.PropertyGet(STR, VAL, DVAL) : 0)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
using std::lock_guard;
using std::mutex;
using std::vector;
using std::string;

const int8_t kALSFrontOffset = 0;
const int8_t kALSBackOffset = 1;
const int8_t kFlickerFrontOffset = 2;
const int8_t kFlickerBackOffset = 3;
const int8_t kColorFrontOffset = 4;
const int8_t kColorBackOffset = 5;

SensorMgr::SensorMgr(int sensor_index) {
  memset(&externalFunc, 0, sizeof(struct SensorFuncPtr));
  sensor_index_ = sensor_index;
}

#define MY_INST INST_T<SensorMgr>
static std::array<MY_INST, SENSORMGR_SENSOR_IDX_MAX> gMultiton;

SensorMgr& SensorMgr::GetInstance(int sensor_index) {
  if (sensor_index >= SENSORMGR_SENSOR_IDX_MAX || sensor_index < 0) {
     sensor_index = SENSORMGR_SENSOR_IDX_MAX - 1;
  }

  MY_INST& rSingleton = gMultiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<SensorMgr>(sensor_index);
  });

  return *(rSingleton.instance.get());
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t SensorMgr::Init(const SensorFuncPtr& func_ptr) {
  externalFunc = func_ptr;
  isDebug = PROPERTY_GET_32(PROP_SENSOR_MGR_LOG_LEVEL, 0);
  LOGD(0, "[%d]", __LINE__);
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t SensorMgr::Config(const sensor_config_info& config_data) {
  sensor_name_[kSensorTypeALS][kSensorFacingFront] =
    config_data.als_sensor_name[kSensorFacingFront];
  sensor_name_[kSensorTypeALS][kSensorFacingBack] =
    config_data.als_sensor_name[kSensorFacingBack];
  sensor_name_[kSensorTypeFlicker][kSensorFacingFront] =
    config_data.flicker_sensor_name[kSensorFacingFront];
  sensor_name_[kSensorTypeFlicker][kSensorFacingBack] =
    config_data.flicker_sensor_name[kSensorFacingBack];
  sensor_name_[kSensorTypeColor][kSensorFacingFront] =
    config_data.color_sensor_name[kSensorFacingFront];
  sensor_name_[kSensorTypeColor][kSensorFacingBack] =
    config_data.color_sensor_name[kSensorFacingBack];
  LOGD(0, "[%d]", __LINE__);
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t SensorMgr::Start(const sensor_start_info& start_data) {
  lock_guard<mutex> lock(user_lock_);
  LOGD(0, "[%d] sensor orientation(%d)",
       __LINE__, start_data.sensor_orientation);
  RegisterSensorsByCameraSensorDev(start_data.sensor_orientation);
  for (auto&& sensor : working_sensors_) {
    sensor->GetTuningParameter(sensor_index_);
  }
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t SensorMgr::SetParam() {
  LOGD(2, "[%d]", __LINE__);
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t SensorMgr::DoCalculation(const sensor_calc_info& info) {
  lock_guard<mutex> lock(user_lock_);
  LOGD(2, "[%d] sensor index(%d)", __LINE__, sensor_index_);
  for (auto&& sensor : working_sensors_) {
    sensor->Calculate(info);
  }
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t SensorMgr::GetResult(vector<uint8_t>* const output,
  int32_t orientation) {
  lock_guard<mutex> lock(user_lock_);
  output->resize(sizeof(sensor_output_result));
  auto p = reinterpret_cast<sensor_output_result*>(output->data());

  for (auto&& sensor : working_sensors_) {
    sensor->GetResult(p);
  }

  if (orientation == 0) {
    p->color_primary_facing = kSensorFacingBack;
    p->color_secondary_facing = kSensorFacingFront;
    if (p->flicker_info[kSensorFacingBack].enable) {
      p->flicker_primary_facing = kSensorFacingBack;
      p->flicker_primary_type = kSensorTypeFlicker;
    } else if (p->als_info[kSensorFacingBack].enable) {
      p->flicker_primary_facing = kSensorFacingBack;
      p->flicker_primary_type = kSensorTypeALS;
    } else if (p->flicker_info[kSensorFacingFront].enable) {
      p->flicker_primary_facing = kSensorFacingFront;
      p->flicker_primary_type = kSensorTypeFlicker;
    } else if (p->als_info[kSensorFacingFront].enable) {
      p->flicker_primary_facing = kSensorFacingFront;
      p->flicker_primary_type = kSensorTypeALS;
    }
  } else {
    p->color_primary_facing = kSensorFacingFront;
    p->color_secondary_facing = kSensorFacingBack;
    if (p->flicker_info[kSensorFacingFront].enable) {
      p->flicker_primary_facing = kSensorFacingFront;
      p->flicker_primary_type = kSensorTypeFlicker;
    } else if (p->als_info[kSensorFacingFront].enable) {
      p->flicker_primary_facing = kSensorFacingFront;
      p->flicker_primary_type = kSensorTypeALS;
    } else if (p->flicker_info[kSensorFacingBack].enable) {
      p->flicker_primary_facing = kSensorFacingBack;
      p->flicker_primary_type = kSensorTypeFlicker;
    } else if (p->als_info[kSensorFacingBack].enable) {
      p->flicker_primary_facing = kSensorFacingBack;
      p->flicker_primary_type = kSensorTypeALS;
    }
  }
  p->flicker_secondary_facing = 0;
  p->flicker_secondary_type = 0;

  LOGD(2, "[%d]", __LINE__);
  LOGD(2, "(CP,CS,FP,FPT):%d/%d/%d/%d, "
          "EN:%d/%d/%d/%d/%d/%d",
          p->color_primary_facing, p->color_secondary_facing,
          p->flicker_primary_facing, p->flicker_primary_type,
          p->color_info[kSensorFacingFront].enable,
          p->color_info[kSensorFacingBack].enable,
          p->flicker_info[kSensorFacingFront].enable,
          p->flicker_info[kSensorFacingBack].enable,
          p->als_info[kSensorFacingFront].enable,
          p->als_info[kSensorFacingBack].enable);
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t SensorMgr::Stop(const sensor_stop_info& stop_data) {
  lock_guard<mutex> lock(user_lock_);
  LOGD(0, "[%d] sensor orientation(%d)",
       __LINE__, stop_data.sensor_orientation);
  UnregisterSensorsByCameraSensorDev(stop_data.sensor_orientation);
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t SensorMgr::Uninit() {
  return 0;
}


// ==== Private Function ====
string SensorMgr::GetNameByType(eSensorType type) {
  char tmp_name[128] = "";
  PROPERTY_GET(PROP_SENSOR_MGR_NAME, tmp_name, "\0");
  if (strcmp(tmp_name, "\0"))
    return string(tmp_name);

  switch (type) {
    case SENSOR_TYPE_ALS:
      return sensor_name_[kSensorTypeALS][kSensorFacingBack];
    case SENSOR_TYPE_ALS_FRONT:
      return sensor_name_[kSensorTypeALS][kSensorFacingFront];
    case SENSOR_TYPE_FLICKER_DET:
      return sensor_name_[kSensorTypeFlicker][kSensorFacingBack];
    case SENSOR_TYPE_FLICKER_FRONT:
      return sensor_name_[kSensorTypeFlicker][kSensorFacingFront];
    case SENSOR_TYPE_RGBW_DATA:
      return sensor_name_[kSensorTypeColor][kSensorFacingBack];
    case SENSOR_TYPE_RGBW_FRONT:
      return sensor_name_[kSensorTypeColor][kSensorFacingFront];
    default:
      return string();
  }
}

int32_t GetIdByName(string name) {
  char tmp_name[SENSOR_NAME_MAX] = "";
  if (snprintf(tmp_name, sizeof(tmp_name), "%s", name.c_str()) < 0) {
    MY_LOGE("snprintf error");
  }
  return custom_mapSensorNameToSensorID(tmp_name);
}

ISensor::~ISensor() {}

std::unique_ptr<ISensor> SensorMgr::CreateSensor(eSensorType type) {
  string name = GetNameByType(type);
  int32_t id = GetIdByName(name);
  switch (type) {
    case SENSOR_TYPE_ALS:
    case SENSOR_TYPE_ALS_FRONT:
      return std::make_unique<ALSSensor>(type, name, id);
    case SENSOR_TYPE_FLICKER_DET:
    case SENSOR_TYPE_FLICKER_FRONT:
      return std::make_unique<FlickerSensor>(type, name, id);
    case SENSOR_TYPE_RGBW_DATA:
    case SENSOR_TYPE_RGBW_FRONT:
      return std::make_unique<ColorSensor>(type, name, id);
    default:
      return std::make_unique<ALSSensor>(type, name, id);
  }
}

int32_t SensorMgr::RegisterSensorsByCameraSensorDev(int sensor_orientation) {
  int32_t en_sensors = PROPERTY_GET_32(PROP_SENSOR_MGR_ENABLE, 0);
  vector<eSensorType> sensor_type_list;
  if (en_sensors == 0) {
    sensor_type_list =
      custom_getSensorsListByCameraSensorDev(sensor_orientation);
  } else {
    if (en_sensors & (1 << kALSFrontOffset))
      sensor_type_list.push_back(SENSOR_TYPE_ALS_FRONT);
    if (en_sensors & (1 << kALSBackOffset))
      sensor_type_list.push_back(SENSOR_TYPE_ALS);
    if (en_sensors & (1 << kFlickerFrontOffset))
      sensor_type_list.push_back(SENSOR_TYPE_FLICKER_FRONT);
    if (en_sensors & (1 << kFlickerBackOffset))
      sensor_type_list.push_back(SENSOR_TYPE_FLICKER_DET);
    if (en_sensors & (1 << kColorFrontOffset))
      sensor_type_list.push_back(SENSOR_TYPE_RGBW_FRONT);
    if (en_sensors & (1 << kColorBackOffset))
      sensor_type_list.push_back(SENSOR_TYPE_RGBW_DATA);
  }

  for (auto sensor_type : sensor_type_list) {
    bool is_in_working_sensors = false;
    for (auto&& sensor : working_sensors_) {
      if (sensor_type == sensor->GetSensorType()) {
        sensor->AddUserCount();
        is_in_working_sensors = true;
        LOGD(0, "[%d] type:%d, cnt:%d",
                __LINE__, static_cast<int>(sensor_type),
                sensor->GetUserCount());
        break;
      }
    }
    if (!is_in_working_sensors) {
      working_sensors_.push_back(CreateSensor(sensor_type));
      LOGD(0, "[%d] type:%d, new cnt:%d",
              __LINE__, static_cast<int>(sensor_type),
              working_sensors_.back()->GetUserCount());
    }
  }
  LOGD(0, "[%d]", __LINE__);
  return 0;
}

int32_t SensorMgr::UnregisterSensorsByCameraSensorDev(int sensor_orientation) {
  int32_t en_sensors = PROPERTY_GET_32(PROP_SENSOR_MGR_ENABLE, 0);
  vector<eSensorType> sensor_type_list;
  if (en_sensors == 0) {
    sensor_type_list =
      custom_getSensorsListByCameraSensorDev(sensor_orientation);
  } else {
    if (en_sensors & (1 << kALSFrontOffset))
      sensor_type_list.push_back(SENSOR_TYPE_ALS_FRONT);
    if (en_sensors & (1 << kALSBackOffset))
      sensor_type_list.push_back(SENSOR_TYPE_ALS);
    if (en_sensors & (1 << kFlickerFrontOffset))
      sensor_type_list.push_back(SENSOR_TYPE_FLICKER_FRONT);
    if (en_sensors & (1 << kFlickerBackOffset))
      sensor_type_list.push_back(SENSOR_TYPE_FLICKER_DET);
    if (en_sensors & (1 << kColorFrontOffset))
      sensor_type_list.push_back(SENSOR_TYPE_RGBW_FRONT);
    if (en_sensors & (1 << kColorBackOffset))
      sensor_type_list.push_back(SENSOR_TYPE_RGBW_DATA);
  }

  for (auto sensor_type : sensor_type_list) {
    bool is_in_working_sensors = false;
    for (auto&& sensor : working_sensors_) {
      if (sensor_type == sensor->GetSensorType()) {
        sensor->SubUserCount();
        break;
      }
    }
  }

  working_sensors_.erase(std::remove_if(
    working_sensors_.begin(), working_sensors_.end(),
    [] (auto const& sensor) {
      return sensor->GetUserCount() == 0;
    }), working_sensors_.end());

  LOGD(0, "[%d] size(%d)", __LINE__,
          static_cast<int>(working_sensors_.size()));
  return 0;
}

ALSSensor::ALSSensor(eSensorType type, string name, int32_t id)
  : ISensor(type, name, id),
    als_enable_(false),
    als_sensor_data_index_(0),
    motion_data_index(0),
    als_tuning_para_(NULL) {
  int i = 0;
  memset(als_sensor_data_, 0, kALSSensorDataCount * sizeof(float));
  memset(als_sensor_timestamp_, 0, kALSSensorDataCount * sizeof(int64_t));
  for (i = 0; i < 3; i++) {
      memset(gyro_data_[i], 0, kGyroSensorDataCount * sizeof(float));
      memset(acc_data_[i], 0, kAccSensorDataCount * sizeof(float));
  }
  memset(gyro_data_timestamp_, 0, kGyroSensorDataCount * sizeof(int64_t));
  memset(acc_data_timestamp_, 0, kAccSensorDataCount * sizeof(int64_t));
  memset(&als_result_, 0, sizeof(sensor_flicker_result));
}

int32_t ALSSensor::ResetALSSensorData() {
  int i = 0;
  memset(&als_sensor_data_, 0, kALSSensorDataCount * sizeof(float));
  memset(&als_sensor_timestamp_, -1, kALSSensorDataCount * sizeof(int64_t));
  als_sensor_data_index_ = 0;
  for (i = 0; i < 3; i++) {
      memset(gyro_data_[i], 0, kGyroSensorDataCount * sizeof(float));
      memset(acc_data_[i], 0, kAccSensorDataCount * sizeof(float));
  }
  memset(gyro_data_timestamp_, -1, kGyroSensorDataCount * sizeof(int64_t));
  memset(acc_data_timestamp_, -1, kAccSensorDataCount * sizeof(int64_t));
  motion_data_index = 0;
  return 0;
}

static int createDir(const char *dir) {
  /* verify arguments */
  if (!dir)
    return -1;
  return mkdir(dir, S_IRWXU | S_IRWXG);
}

int32_t ALSSensor::Dump(ALSCalcInput& in) {
  int32_t dump = PROPERTY_GET_32(PROP_SENSOR_MGR_ALS_DUMP, 0);
  int ret = 0;
  int i = 0;
  if (dump) {
    /* dump data to file */
    int ret = createDir(ALS_DATA_PATH);
    if (!ret) {
      LOGD(2, "create dir (%s) failed: %s",
              ALS_DATA_PATH, strerror(errno));
    }

    char fileName[128];
    if (snprintf(fileName, sizeof(fileName), "%s/als_%06d.txt",
             ALS_DATA_PATH, in.input.request_id) < 0) {
      MY_LOGE("snprintf error");
    }
    FILE* fp;
    fp = fopen(fileName, "wb");
    if (fp != NULL) {
      for (i = 0; i < kALSSensorDataCount; i++) {
        ret = fprintf(fp, "ALS,%lld,%f\n",
                als_sensor_timestamp_[i], als_sensor_data_[i]);
        if (ret < 0) {
          MY_LOGE("fprintf error");
        }
      }
      for (i = 0; i < motion_data_index; i++) {
        ret = fprintf(fp, "GYRO,%lld,%f,%f,%f\n",
                   gyro_data_timestamp_[i], gyro_data_[0][i],
                   gyro_data_[1][i], gyro_data_[2][i]);
        if (ret < 0) {
          MY_LOGE("fprintf error");
        }
      }
      for (i = 0; i < motion_data_index; i++) {
        ret = fprintf(fp, "ACC,%lld,%f,%f,%f\n",
                   acc_data_timestamp_[i], acc_data_[0][i],
                   acc_data_[1][i], acc_data_[2][i]);
        if (ret < 0) {
          MY_LOGE("fprintf error");
        }
      }
      ret = fclose(fp);
      if (ret == EOF) {
        MY_LOGE("fclose error");
      }
    }
  }
  return 0;
}

int32_t ALSSensor::CalculateALS(ALSCalcInput& in, ALSCalcOutput& out) {
  alsflk_ALSData inputAlsData;
  inputAlsData.alsdata = in.als_data;
  inputAlsData.n_length = in.als_data_count;
  inputAlsData.pline = (in.input.flicker_frequency == 50)?
                       PLINE_50HZ: PLINE_60HZ;

  alsflk_GYROData inputGyroData;
  inputGyroData.gyrodata_x = in.gyro_data[0];
  inputGyroData.gyrodata_y = in.gyro_data[1];
  inputGyroData.gyrodata_z = in.gyro_data[2];
  inputGyroData.n_length = in.gyro_data_count;

  alsflk_ACCData inputAccData;
  inputAccData.accdata_x = in.acc_data[0];
  inputAccData.accdata_y = in.acc_data[1];
  inputAccData.accdata_z = in.acc_data[2];
  inputAccData.n_length = in.acc_data_count;

  alsflk_Config inputConfig;
  inputConfig.fs = 200;
  inputConfig.n_fft = 64;
  inputConfig.n_overlap = 48;
  inputConfig.n_persegment = 64;
  inputConfig.n_gyro_average = 3;
  inputConfig.n_acc_diff = 1;

  alsflk_DetectPara testdata;
  testdata.als_data = &inputAlsData;
  testdata.config = &inputConfig;
  testdata.gyro_data = &inputGyroData;
  testdata.acc_data = &inputAccData;

  alsflk_Result result;
  alsflk_SendCmd(CMD_DETECT, reinterpret_cast<void*>(&testdata),
                 reinterpret_cast<void*>(&result),
                 sensor_index_);

  /* update result */
  out.result.flicker_status = result.status;
  out.result.flicker_confidence = result.confidence;
  out.result.flicker_frequency = 50;
  out.result.flicker_ac_dc_ratio_x100 = 30;
  out.result.flicker_secondary_result_enable = 0;
  out.result.flicker_status_secondary = result.status;
  out.result.flicker_confidence_secondary = result.confidence;
  out.result.flicker_frequency_secondary = 50;
  LOGD(1, "calculate result/confidence(%d/%d)",
          result.status, static_cast<int>(result.confidence));
  return 0;
}


int32_t ALSSensor::Calculate(const sensor_calc_info& info) {
  int32_t index = (type_ == SENSOR_TYPE_ALS_FRONT)?
    kSensorFacingFront: kSensorFacingBack;
  als_enable_ = info.data.als_enable[index];
  if (!als_enable_) {
    return -1;
  }

  int i = 0, j = 0;
  SensorMgrData gyroData = info.data.gyroData;
  SensorMgrData acceData = info.data.acceData;
  vector<SensorMgrData> data = info.data.als_all[index];
  vector<SensorMgrData>::reverse_iterator it = data.rbegin();
  LOGD(2, "size(%d)", static_cast<int>(data.size()));

  for (it = data.rbegin(); it != data.rend(); ++it) {
    if (als_sensor_data_index_ < kALSSensorDataCount) {
      LOGD(2, "id %d DATA %f, ts %lld",
              als_sensor_data_index_,
              it->light, it->timestamp);
      als_sensor_data_[als_sensor_data_index_] = it->light;
      als_sensor_timestamp_[als_sensor_data_index_] = it->timestamp;
      als_sensor_data_index_++;
    }
  }

  for (i = 0; i < 3; i++) {
    gyro_data_[i][motion_data_index] = gyroData.gyro[i];
    acc_data_[i][motion_data_index] = acceData.acceleration[i];
  }
  gyro_data_timestamp_[motion_data_index] = gyroData.timestamp;
  acc_data_timestamp_[motion_data_index] = acceData.timestamp;
  motion_data_index++;
  LOGD(2, "motion index(%d)", motion_data_index);

  if (als_sensor_data_index_ >= 96) {
    LOGD(2, "ALS calculate start");
    ALSCalcInput in = {};
    ALSCalcOutput out = {};
    memcpy(&(in.input), &info.input, sizeof(sensor_calc_input));
    in.als_data = als_sensor_data_;
    in.als_data_count = 96;

    for (i = 0; i < 3; i++) {
        for (j = 0; j < motion_data_index; j++) {
          in.gyro_data[i][j] = gyro_data_[i][j];
          in.acc_data[i][j] = acc_data_[i][j];
          LOGD(2, "gyro(%f/%f) acc(%f/%f)",
            in.gyro_data[i][j], gyro_data_[i][j],
            in.acc_data[i][j], acc_data_[i][j]);
        }
    }

    in.gyro_data_count = motion_data_index;
    in.acc_data_count = motion_data_index;
    CalculateALS(in, out);
    memcpy(&als_result_, &(out.result), sizeof(sensor_flicker_result));
    Dump(in);
    LOGD(2, "ALS calculate end");
    /* reset data and index */
    ResetALSSensorData();
  }
  LOGD(2, "[%d] %d", __LINE__,
          static_cast<int>(type_));
  return 0;
}

int32_t ALSSensor::GetResult(sensor_output_result* info) {
  int32_t index = (type_ == SENSOR_TYPE_ALS_FRONT)?
    kSensorFacingFront: kSensorFacingBack;
  info->als_info[index].enable = als_enable_;
  info->als_info[index].sensor_ID = id_;
  if (snprintf(info->als_info[index].name, SENSOR_NAME_MAX, "%s",
               name_.c_str()) < 0) {
    MY_LOGE("snprintf error");
  }
  memcpy(&(info->als_info[index].result), &als_result_,
         sizeof(sensor_flicker_result));
  LOGD(2, "[%d] %d, en(%d)", __LINE__,
          static_cast<int>(type_), als_enable_);
  return 0;
}

int32_t ALSSensor::GetTuningParameter(int sensor_index) {
  sensor_index_ = sensor_index;
  alsflk_ExternalFunctionSet externalFunctions = {0};
  externalFunctions.print = &myPrint;
  alsflk_SendCmd(CMD_SET_EXTERNAL_FUNCTION,
                 reinterpret_cast<void*>(&externalFunctions), NULL,
                 sensor_index_);

  als_tuning_para_ = reinterpret_cast<alsflk_Tuning*>(
    custom_getSensorsTuningParameters(type_, id_));
  alsflk_SendCmd(CMD_INIT, reinterpret_cast<void*>(als_tuning_para_), NULL,
                 sensor_index_);
  LOGD(0, "[%d] %d", __LINE__,
          static_cast<int>(type_));
  return 0;
}

FlickerSensor::FlickerSensor(eSensorType type, string name, int32_t id)
  : ISensor(type, name, id),
    flicker_enable_(false),
    flicker_tuning_para_(NULL) {
  memset(&flicker_result_, 0, sizeof(sensor_flicker_result));
  memset(&flicker_data_, 0, sizeof(sensor_flicker_raw_data));
}

int32_t FlickerSensor::Calculate(const sensor_calc_info& info) {
  int32_t index = (type_ == SENSOR_TYPE_FLICKER_FRONT)?
    kSensorFacingFront: kSensorFacingBack;
  int i = 0;
  flicker_enable_ = info.data.flicker_enable[index];
  if (!flicker_enable_) {
    return -1;
  }
  SensorMgrData data = info.data.flicker[index];
  SensorMgrData gyroData = info.data.gyroData;
  SensorMgrData acceData = info.data.acceData;
  FlickerCalcInput in = {};
  FlickerCalcOutput out = {};
  memcpy(&(in.input), &info.input, sizeof(sensor_calc_input));
  in.flicker_data.flicker_freq_domain_freq1 = data.flicker[0];
  in.flicker_data.flicker_freq_domain_freq2 = data.flicker[1];
  in.flicker_data.flicker_freq_domain_mag1 = data.flicker[2];
  in.flicker_data.flicker_freq_domain_mag2 = data.flicker[3];
  in.flicker_data.flicker_time_domain_avg = data.flicker[4];
  in.flicker_data.flicker_time_domain_max = data.flicker[5];
  in.flicker_data.flicker_time_domain_min = data.flicker[6];
  in.flicker_data.sampling_rate = data.flicker[7];
  for (i = 0; i < 3; i++) {
    in.gyro_data[i] = gyroData.gyro[i];
    in.acce_data[i] = acceData.acceleration[i];
  }
  CalculateFlicker(in, out);
  memcpy(&flicker_result_, &(out.result), sizeof(sensor_flicker_result));
  memcpy(&flicker_data_, &(in.flicker_data), sizeof(sensor_flicker_raw_data));
  LOGD(2, "[%d] %d", __LINE__, static_cast<int>(type_));
  return 0;
}

int32_t FlickerSensor::GetResult(sensor_output_result* info) {
  int32_t index = (type_ == SENSOR_TYPE_FLICKER_FRONT)?
    kSensorFacingFront: kSensorFacingBack;
  info->flicker_info[index].enable = flicker_enable_;
  info->flicker_info[index].sensor_ID = id_;
  if (snprintf(info->flicker_info[index].name, SENSOR_NAME_MAX, "%s",
               name_.c_str()) < 0) {
    MY_LOGE("snprintf error");
  }
  memcpy(&(info->flicker_info[index].raw), &flicker_data_,
         sizeof(sensor_flicker_raw_data));
  memcpy(&(info->flicker_info[index].result), &flicker_result_,
         sizeof(sensor_flicker_result));
  LOGD(2, "[%d] %d, en(%d)", __LINE__,
          static_cast<int>(type_), flicker_enable_);
  return 0;
}

int32_t FlickerSensor::GetTuningParameter(int sensor_index) {
  sensor_index_ = sensor_index;
  sensorsFlicker_ExternalFunctionSet externalFunctions = {0};
  externalFunctions.print = &myPrint;
  sensorsFlicker_SendCommand(SENSORS_CMD_SET_LOG_FUNC,
    reinterpret_cast<void*>(&externalFunctions), NULL, sensor_index_);

  flicker_tuning_para_ = reinterpret_cast<sensorsFlicker_TuningParameter*>(
    custom_getSensorsTuningParameters(type_, id_));
  sensorsFlicker_SendCommand(SENSORS_CMD_INIT,
                             reinterpret_cast<void*>(flicker_tuning_para_),
                             NULL, sensor_index_);
  LOGD(0, "[%d] %d", __LINE__, static_cast<int>(type_));
  return 0;
}

int32_t FlickerSensor::CalculateFlicker(FlickerCalcInput& in,
                                        FlickerCalcOutput& out) {
  sensorsFlicker_CalculateParameter cal_data;
  sensorsFlicker_Data sf_data;
  float* data = new float[8];
  float* data1 = new float[3];
  float* data2 = new float[3];
  int i = 0;
  data[0] = in.flicker_data.flicker_freq_domain_freq1;
  data[1] = in.flicker_data.flicker_freq_domain_freq2;
  data[2] = in.flicker_data.flicker_freq_domain_mag1;
  data[3] = in.flicker_data.flicker_freq_domain_mag2;
  data[4] = in.flicker_data.flicker_time_domain_avg;
  data[5] = in.flicker_data.flicker_time_domain_max;
  data[6] = in.flicker_data.flicker_time_domain_min;
  data[7] = in.flicker_data.sampling_rate;
  for (i = 0; i < 3; i++) {
    data1[i] = in.gyro_data[i];
    data2[i] = in.acce_data[i];
  }
  sf_data.sensorsFlickerData = data;
  cal_data.data = &sf_data;
  cal_data.gyroData = data1;
  cal_data.acceData = data2;

  sensorsFlicker_Result result;
  sensorsFlicker_SendCommand(SENSORS_CMD_CALCULATE,
                             reinterpret_cast<void*>(&cal_data),
                             reinterpret_cast<void*>(&result),
                             sensor_index_);

  /* update result */
  out.result.flicker_status = result.status;
  out.result.flicker_confidence = result.confidence;
  out.result.flicker_frequency = result.frequency;
  out.result.flicker_ac_dc_ratio_x100 =
    static_cast<uint8_t>(result.ac_dc_ratio);
  out.result.flicker_secondary_result_enable = result.secondary_result_enable;
  if (result.secondary_result_enable) {
    out.result.flicker_status_secondary = result.status_secondary;
    out.result.flicker_confidence_secondary = result.confidence_secondary;
    out.result.flicker_frequency_secondary = result.frequency_secondary;
  } else {
    out.result.flicker_status_secondary = result.status;
    out.result.flicker_confidence_secondary = result.confidence;
    out.result.flicker_frequency_secondary = result.frequency;
  }
  LOGD(1, "calculate result/confidence/freq(%d/%d/%d),"
          "2nd_en(%d), result/confidence/freq(%d/%d/%d)",
          result.status, static_cast<int>(result.confidence),
          result.frequency, result.secondary_result_enable,
          result.status_secondary,
          static_cast<int>(result.confidence_secondary),
          result.frequency_secondary);

  delete[] data;
  delete[] data1;
  delete[] data2;
  return 0;
}

ColorSensor::ColorSensor(eSensorType type, string name, int32_t id)
  : ISensor(type, name, id),
    color_enable_(false),
    color_tuning_para_(NULL) {
  memset(&color_result_, 0, sizeof(sensor_color_result));
  memset(&color_data_, 0, sizeof(sensor_color_raw_data));
}

int32_t ColorSensor::Calculate(const sensor_calc_info& info) {
  int32_t index = (type_ == SENSOR_TYPE_RGBW_FRONT)?
    kSensorFacingFront: kSensorFacingBack;
  color_enable_ = info.data.color_enable[index];
  if (!color_enable_) {
    return -1;
  }
  SensorMgrData data = info.data.color[index];
  ColorCalcInput in = {};
  ColorCalcOutput out = {};
  memcpy(&(in.input), &info.input, sizeof(sensor_calc_input));
  in.color_data.cct = data.rgbw[0];
  in.color_data.r = data.rgbw[1];
  in.color_data.g = data.rgbw[2];
  in.color_data.b = data.rgbw[3];
  in.color_data.clear = data.rgbw[4];
  in.color_data.wideband = data.rgbw[5];
  in.color_data.ir_ratio = data.rgbw[6];
  in.color_data.x = data.rgbw[7];
  in.color_data.y = data.rgbw[8];
  in.color_data.lux = data.rgbw[9];
  CalculateColor(in, out);
  memcpy(&color_result_, &(out.result), sizeof(sensor_color_result));
  memcpy(&color_data_, &(in.color_data), sizeof(sensor_color_raw_data));
  LOGD(1, "[%d] %d", __LINE__, static_cast<int>(type_));
  return 0;
}

int32_t ColorSensor::GetResult(sensor_output_result* info) {
  int32_t index = (type_ == SENSOR_TYPE_RGBW_FRONT)?
    kSensorFacingFront: kSensorFacingBack;
  info->color_info[index].enable = color_enable_;
  info->color_info[index].sensor_ID = id_;
  if (snprintf(info->color_info[index].name, SENSOR_NAME_MAX, "%s",
               name_.c_str()) < 0) {
    MY_LOGE("snprintf error");
  }
  memcpy(&(info->color_info[index].raw), &color_data_,
         sizeof(sensor_color_raw_data));
  memcpy(&(info->color_info[index].result), &color_result_,
         sizeof(sensor_color_result));
  LOGD(2, "[%d] %d, en(%d)", __LINE__,
          static_cast<int>(type_), color_enable_);
  return 0;
}

int32_t ColorSensor::GetTuningParameter(int sensor_index) {
  sensor_index_ = sensor_index;
  sensorsColor_ExternalFunctionSet externalFunctions = {0};
  externalFunctions.print = &myPrint;
  sensorsColor_SendCommands(SENSORS_COLOR_CMD_SET_LOG_FUNC,
                 reinterpret_cast<void*>(&externalFunctions), NULL, type_);

  color_tuning_para_ = reinterpret_cast<sensorsColor_TuningParameter*>(
    custom_getSensorsTuningParameters(type_, id_));
  sensorsColor_SendCommands(SENSORS_COLOR_CMD_INIT,
                            reinterpret_cast<void*>(color_tuning_para_),
                            NULL, type_);
  LOGD(0, "[%d] %d", __LINE__, static_cast<int>(type_));
  return 0;
}

int32_t ColorSensor::CalculateColor(ColorCalcInput& in, ColorCalcOutput& out) {
  sensorsColor_CalculateParameter cal_data;
  sensorsColor_Data sc_data;
  float* data = new float[10];
  data[0] = in.color_data.cct;
  data[1] = in.color_data.r;
  data[2] = in.color_data.g;
  data[3] = in.color_data.b;
  data[4] = in.color_data.clear;
  data[5] = in.color_data.wideband;
  data[6] = in.color_data.ir_ratio;
  data[7] = in.color_data.x;
  data[8] = in.color_data.y;
  data[9] = in.color_data.lux;
  sc_data.sensorsColorData = data;
  cal_data.data = &sc_data;
  sensorsColor_SendCommands(SENSORS_COLOR_CMD_CALCULATE,
                            reinterpret_cast<void*>(&cal_data),
                            NULL, type_);
  in.color_data.cct = data[0];
  in.color_data.r = data[1];
  in.color_data.g = data[2];
  in.color_data.b = data[3];
  in.color_data.clear = data[4];
  in.color_data.wideband = data[5];
  in.color_data.ir_ratio = data[6];
  in.color_data.x = data[7];
  in.color_data.y = data[8];
  in.color_data.lux = data[9];
  delete[] data;
  return 0;
}

static int32_t myPrint(const char* format, ...) {
  char buffer[1024];
  int32_t ret = 0;

  va_list args;
  va_start(args, format);
  ret = vsnprintf(buffer, sizeof(buffer), format, args);
  if (ret < 0) {
    MY_LOGE("vsnprintf fail.");
  }
  ALG_LOG("%s", buffer);
  va_end(args);
  return 0;
}

int32_t SensorMgr::SendSensorCtrl(eSensorCtrl ctrl_enum,
                                  void* ctrl_in, int size_in,
                                  void* ctrl_out, int size_out) {
  int32_t ret = 0;
  sensor_Group* group_in = reinterpret_cast<sensor_Group*>(ctrl_in);
  sensor_Group* group_out = reinterpret_cast<sensor_Group*>(ctrl_out);
  switch (ctrl_enum) {
    case SensorCtrl_Init:
      Init(*reinterpret_cast<SensorFuncPtr*>(group_in->units->data));
      break;
    case SensorCtrl_Config:
      Config(*reinterpret_cast<sensor_config_info*>(group_in->units->data));
      break;
    case SensorCtrl_Start:
      Start(*reinterpret_cast<sensor_start_info*>(group_in->units->data));
      break;
    case SensorCtrl_SetParam:
      SetParam();
      break;
    case SensorCtrl_DoCalculation:
      DoCalculation(
          *reinterpret_cast<sensor_calc_info*>(group_in->units->data));
      break;
    case SensorCtrl_GetResult:
      GetResult(
          reinterpret_cast<std::vector<uint8_t>*>(group_in->units[0].data),
          *reinterpret_cast<int32_t*>(group_in->units[1].data));
      break;
    case SensorCtrl_Stop:
      Stop(*reinterpret_cast<sensor_stop_info*>(group_in->units->data));
      break;
    case SensorCtrl_Uninit:
      Uninit();
      break;
    default:
      break;
  }
  return ret;
}
