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
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#define LOG_TAG "SensorMgrAdapt"

#include "aaa/common/mgr_3a_adapter/SensorMgrAdapt.h"

#include <sensor_mgr_if.h>
#include <memory>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALSENSOR_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)

void SensorMgrAdapt::LogPrint(int32_t level,
                                const char* tag,
                                const char* str) {
  auto log_lv = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.sensor_mgr.log_lv", level);

  switch (log_lv) {
    case 1:
      CAM_ULOGMI("%s %s", tag, str);
      break;
    case 2:
      CAM_ULOGMW("%s %s", tag, str);
      break;
    case 3:
      CAM_ULOGME("%s %s", tag, str);
      break;
    default:
      CAM_ULOGMD("%s %s", tag, str);
      break;
  }
}

int32_t SensorMgrAdapt::Init(const mtk_3a_init& init,
                             const Mgr3AParam& mgr_param,
                             mtk::hal3a::mgr3a::SensorInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  SensorFuncPtr func_ptr;
  memset(&func_ptr, 0, sizeof(SensorFuncPtr));
  func_ptr.PropertyGet32 = NSCam::Utils::Properties::property_get_int32;
  func_ptr.PropertyGet   = NSCam::Utils::Properties::property_get;
  func_ptr.LogOut = LogPrint;

  sensor_Unit units[] = {
    {0, &func_ptr, sizeof(func_ptr)},
  };
  sensor_Group group = {sizeof(units) / sizeof(*units), &units[0]};

  ISensorMgr::GetInstance(idx).SendSensorCtrl(
      SensorCtrl_Init, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SensorMgrAdapt::Config(const mtk_3a_config& config,
                               const Mgr3AParam& mgr_param,
                               mtk::hal3a::mgr3a::SensorInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->sensor_config;
  config_out.als_sensor_name[kSensorFacingFront] =
    config.als_sensor_name[0];
  config_out.als_sensor_name[kSensorFacingBack] =
    config.als_sensor_name[1];
  config_out.flicker_sensor_name[kSensorFacingFront] =
    config.flicker_sensor_name[0];
  config_out.flicker_sensor_name[kSensorFacingBack] =
    config.flicker_sensor_name[1];
  config_out.color_sensor_name[kSensorFacingFront] =
    config.color_sensor_name[0];
  config_out.color_sensor_name[kSensorFacingBack] =
    config.color_sensor_name[1];

  sensor_Unit units[] = {
    {0, &config_out, sizeof(config_out)},
  };
  sensor_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISensorMgr::GetInstance(idx).SendSensorCtrl(
      SensorCtrl_Config, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SensorMgrAdapt::Start(const mtk_3a_start& start,
                              const Mgr3AParam& mgr_param,
                              mtk::hal3a::mgr3a::SensorInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& orientation =
    mgr_param.comm->sensor_static_info_array.at(idx).orientation;
  auto& start_out = info_out->sensor_start;
  start_out.sensor_idx = idx;
  start_out.sensor_dev = dev;
  start_out.sensor_orientation = orientation;
  sensor_Unit units[] = {
    {0, &start_out, sizeof(start_out)},
  };
  sensor_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISensorMgr::GetInstance(idx).SendSensorCtrl(
      SensorCtrl_Start, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SensorMgrAdapt::SetParams(
    const mtk_3a_param& param,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::SensorInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& calc_out = info_out->sensor_calc;
  auto& data = calc_out.data;
  int i = 0;

  mgr_param._3a_output->sensor.ReLoadInfo();

  data.als_enable[0] = param.als_all_valid[0];
  data.als_enable[1] = param.als_all_valid[1];
  data.flicker_enable[0] = param.flicker_valid[0];
  data.flicker_enable[1] = param.flicker_valid[1];
  data.color_enable[0] = param.color_valid[0];
  data.color_enable[1] = param.color_valid[1];

  /** Fill out ALS data **/
  vector<NSCam::Utils::SensorData> alsData = param.als_data_all[0];
  data.als_all[0].resize(alsData.size());
  vector<NSCam::Utils::SensorData>::iterator it = alsData.begin();
  vector<SensorMgrData>::iterator it2 = data.als_all[0].begin();
  for (it = alsData.begin(); it != alsData.end(); ++it) {
    it2->light = it->light;
    it2->timestamp = it->timestamp;
    ++it2;
  }

  alsData = param.als_data_all[1];
  data.als_all[1].resize(alsData.size());
  it = alsData.begin();
  it2 = data.als_all[1].begin();
  for (it = alsData.begin(); it != alsData.end(); ++it) {
    it2->light = it->light;
    it2->timestamp = it->timestamp;
    ++it2;
  }

  /** Fill out flicker sensor data **/
  for (i = 0; i < 8; i++) {
    data.flicker[0].flicker[i] = param.flicker_data[0].flicker[i];
    data.flicker[1].flicker[i] = param.flicker_data[1].flicker[i];
  }

  /** Fill out color sensor data **/
  for (i = 0; i < 10; i++) {
    data.color[0].rgbw[i] = param.color_data[0].rgbw[i];
    data.color[1].rgbw[i] = param.color_data[1].rgbw[i];
  }

  /** Fill out gyro sensor data **/
  for (i = 0; i < 3; i++) {
    data.gyroData.gyro[i] = param.gyro_data.gyro[i] * 100;
  }
  data.gyroData.timestamp = param.gyro_data.timestamp;

  /** Fill out acce sensor data **/
  for (i = 0; i < 3; i++) {
    data.acceData.acceleration[i] = param.acce_data.acceleration[i] * 100;
  }
  data.acceData.timestamp = param.acce_data.timestamp;

  ISensorMgr::GetInstance(idx).SendSensorCtrl(
      SensorCtrl_SetParam, NULL, 0, NULL, 0);
  return 0;
}

int32_t SensorMgrAdapt::Calculate(
    const mtk_3a_request& request,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::SensorInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;
  auto& calc_out = info_out->sensor_calc;

  uint64_t id = 0;
  flicker_output_ctrl::Value flicker_out = {};
  auto ret = mgr_param._3a_output->flicker.ReadLast(id, flicker_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get flicker last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto flicker_info =
      reinterpret_cast<const flicker_output_info*>(flicker_out.sp_vec->data());
  //
  id = 0;
  ae_output_ctrl::Value ae_out = {};
  ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ae_info = reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
  auto exp_setting = ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T];

  calc_out.input.sensor_index = flicker_info->flickerState;
  calc_out.input.request_id = (req_id & 0xFFFFFFFF);
  calc_out.input.real_lv_x10 = ae_info->ae_output_isp_info.i4RealLightValue_x10;
  calc_out.input.exposure_time_us = exp_setting.exposure_ns / 1000;
  calc_out.input.flicker_frequency = flicker_info->flickerState;
  sensor_Unit units[] = {
    {0, &calc_out, sizeof(calc_out)},
  };
  sensor_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISensorMgr::GetInstance(idx).SendSensorCtrl(
      SensorCtrl_DoCalculation, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SensorMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                                const mtk_result_event& mgr_event,
                                sensor_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;

  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    sensor_output_ctrl::Key key_t = {};
    sensor_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    sensor_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

  auto& orientation =
    mgr_param.comm->sensor_static_info_array.at(idx).orientation;
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  sensor_Unit units[] = {
    {0, uniq_ptr.get(), sizeof(uniq_ptr)},
    {1, &orientation, sizeof(orientation)},
  };
  sensor_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISensorMgr::GetInstance(idx).SendSensorCtrl(
      SensorCtrl_GetResult, &group, sizeof(group), NULL, 0);
  bool is_final = mgr_param.update_partial_result ? false : true;
  sensor_output_ctrl::Key key = { .enq_id = std::nullopt,
                              .uniq_id = req_id, .is_final = is_final };
  out->Write(key, std::move(uniq_ptr));

  return 0;
}

int32_t SensorMgrAdapt::Stop(const mtk_3a_stop& stop,
                             const Mgr3AParam& mgr_param,
                             mtk::hal3a::mgr3a::SensorInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& orientation =
    mgr_param.comm->sensor_static_info_array.at(idx).orientation;
  auto& stop_out = info_out->sensor_stop;
  stop_out.sensor_idx = idx;
  stop_out.sensor_dev = dev;
  stop_out.sensor_orientation = orientation;
  sensor_Unit units[] = {
    {0, &stop_out, sizeof(stop_out)},
  };
  sensor_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISensorMgr::GetInstance(idx).SendSensorCtrl(
      SensorCtrl_Stop, &group, sizeof(group), NULL, 0);
  sensor_output_ctrl& output_ctrl = mgr_param._3a_output->sensor;
  output_ctrl.clearQueue();
  return 0;
}

int32_t SensorMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                               const Mgr3AParam& mgr_param,
                               mtk::hal3a::mgr3a::SensorInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  ISensorMgr::GetInstance(idx).SendSensorCtrl(
      SensorCtrl_Uninit, NULL, 0, NULL, 0);
  return 0;
}
