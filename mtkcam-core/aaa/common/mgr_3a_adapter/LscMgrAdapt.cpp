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
#define LOG_TAG "LscMgrAdapt"

#include <aaa/common/mgr_3a_adapter/LscMgrAdapt.h>

#include <aaa_trace.h>
#include <mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h>
#include <mtkcam-core/aaa/lsc_mgr/lsc_test/LscMgrApiTest.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <memory>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_REQUEST);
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
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

int32_t LscMgrAdapt::GetStaticInfo(const uint32_t idx,
                                   lsc_static_info& static_info) {
  return 0;
}

int32_t LscMgrAdapt::Init(const mtk_3a_init& init,
                          const Mgr3AParam& mgr_param,
                          LscInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;
  auto& init_out = info_out->lsc_init;

  init_out.i4SensorIdx = idx;
  init_out.eSensorDev = dev;

  //
  init_out.sensorStaticInfo =
      mgr_param.comm->sensor_static_info_array.at(idx).info;
  //
  auto u4NumSensorModes = ((init_out.sensorStaticInfo.SensorModeNum <
                            (int32_t)SENSOR_SCENARIO_ID_MAX)
                               ? init_out.sensorStaticInfo.SensorModeNum
                               : (int32_t)SENSOR_SCENARIO_ID_MAX);
  for (auto i = 0; i < u4NumSensorModes; i++) {
    init_out.sensorCropInfo[i] =
        sensor_init_dynamic_info.by_sensor_mode_info[i].crop_info;
  }
  //
  init_out.calData = init.cal_lsc;
  init_out.mockMode = init.mock_mode;

  int32_t shadingUnitTestEn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lscmgrapi.UT", 0);
  if (shadingUnitTestEn) {
    LscMgrApiTest::GetInstance(idx)->testAll();
  }
  ILscMgrApi::GetInstance(idx)->Init(init_out);

  return 0;
}

int32_t LscMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                                         const Mgr3AParam& mgr_param,
                                         LscInfo* const info_out) {
  Config(config, mgr_param, info_out);
  return 0;
}

int32_t LscMgrAdapt::Config(const mtk_3a_config& config,
                            const Mgr3AParam& mgr_param,
                            LscInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& config_out = info_out->lsc_config;

  config_out.eSensorMode =
      (SENSOR_SCENARIO_ID_ENUM)config.control_config.sensor_mode,
  config_out.u4Width = config.tg_width;
  config_out.u4Height = config.tg_height;
  config_out.mapping_info = mgr_param.db_key;
  config_out.ishighFrameRate = (60000 <= config.ae_max_fps) ? true : false;
  config_out.isAovEnable = config.aov_enable;
  config_out.eisMargin = config.eisMargin;
  config_out.isRgbwEn = (config.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL);
  ILscMgrApi::GetInstance(idx)->Config(config_out);
  MY_LOGD("eis margin(%d)", config.eisMargin);

  return 0;
}

int32_t LscMgrAdapt::Start(const mtk_3a_start& start,
                           const Mgr3AParam& mgr_param,
                           LscInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& start_out = info_out->lsc_start;
  // LSC start function is not implemented

  return 0;
}

int32_t LscMgrAdapt::SetParams(const mtk_3a_param& param,
                               const Mgr3AParam& mgr_param,
                               LscInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& input_out = info_out->lsc_input;

  mgr_param._3a_output->lsc.ReLoadInfo();

  input_out.fgLscOnOff = param.shading_mode;
  input_out.request_id = param.request_id;
  input_out.gyroValue[0] = param.gyro_data.gyro[0];
  input_out.gyroValue[1] = param.gyro_data.gyro[1];
  input_out.gyroValue[2] = param.gyro_data.gyro[2];
  input_out.seamlessSensorMode =
      (SENSOR_SCENARIO_ID_ENUM)param.fast_switch_param.sensor_mode;
  input_out.fgfdEnable = param.is_fd_enable;
  input_out.pFaces =
      const_cast<void*>(reinterpret_cast<const void*>(&param.faces));
  input_out.fgSeamlessCap =
      param.is_seamless_cap || param.fast_switch_param.is_seamless;
  input_out.fglockLsc = param.lock_shading || input_out.fgSeamlessCap;
  input_out.orientation = param.img_orientation;

  ILscMgrApi::GetInstance(idx)->SetParam(input_out);

  return 0;
}

int32_t LscMgrAdapt::Calculate(const mtk_3a_request& request,
                               const Mgr3AParam& mgr_param,
                               LscInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& calc_out = info_out->lsc_calc;
  auto& stt_buf = request.stt_buf;

  // updateTsf
  calc_out.rInputInfo.eCmd = E_TSF_CMD_NORMAL;

  uint64_t id = 0;
  ae_output_ctrl::Value ae_out = {};
  auto ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ae_info = reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
  calc_out.rInputInfo.rTsf3AInfo.m_Ae_Y = ae_info->ae_update_info.u4AvgY;
  calc_out.rInputInfo.rTsf3AInfo.m_i4LV =
      ae_info->ae_output_isp_info.i4RealLightValue_x10;
  calc_out.rInputInfo.rTsf3AInfo.m_ISO =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].iso;
  calc_out.rInputInfo.rTsf3AInfo.m_Shutter =
      ae_info->ae_exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
  calc_out.rInputInfo.rTsf3AInfo.m_u4LuxValue_x10000 =
      ae_info->ae_update_info.u4LuxValue_x10000;
  calc_out.rInputInfo.rTsf3AInfo.m_isAeStable =
      ae_info->ae_update_info.bAEStable;
  calc_out.rInputInfo.rTsf3AInfo.m_isAeLock = ae_info->ae_update_info.bAELock;

  awb_output_ctrl::Value awb_out = {};
  ret = mgr_param._3a_output->awb.ReadLast(id, awb_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get awb last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto awb_info =
      reinterpret_cast<const awb_output_info*>(awb_out.sp_vec->data());
  calc_out.rInputInfo.rTsf3AInfo.m_u4CCT = awb_info->awb_isp_info.cct;
  calc_out.rInputInfo.rTsf3AInfo.m_RGAIN =
      awb_info->awb_isp_info.current_awbgain.i4R;
  calc_out.rInputInfo.rTsf3AInfo.m_GGAIN =
      awb_info->awb_isp_info.current_awbgain.i4G;
  calc_out.rInputInfo.rTsf3AInfo.m_BGAIN =
      awb_info->awb_isp_info.current_awbgain.i4B;
  calc_out.rInputInfo.rTsf3AInfo.m_isAwbLock = awb_info->awb_isp_info.awb_lock;

  af_output_ctrl::Value af_out = {};
  ret = mgr_param._3a_output->af.ReadLast(id, af_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get af last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto af_info = reinterpret_cast<const af_output_info*>(af_out.sp_vec->data());
  calc_out.rInputInfo.rTsf3AInfo.m_FocusMacro = af_info->focus_range_mac;
  calc_out.rInputInfo.rTsf3AInfo.m_FocusInf = af_info->focus_range_inf;
  calc_out.rInputInfo.rTsf3AInfo.m_ZoomMacro = af_info->zoom_range_tele;
  calc_out.rInputInfo.rTsf3AInfo.m_ZoomInf = af_info->zoom_range_wide;
  calc_out.rInputInfo.rTsf3AInfo.m_CurFocusPos =
      request.focus_info.focus_position;
  calc_out.rInputInfo.rTsf3AInfo.m_CurZoomPos =
      request.ozoom_info.zoom_position;

  // Flash info
  calc_out.rInputInfo.rTsf3AInfo.m_FLASH_ON =
      (request.buf_info.flash_state ==
       mtk::hal3a::MtkSttBufFlashState::kFlashFired)
          ? true
          : false;
  calc_out.rInputInfo.rTsf3AInfo.m_FlashType = request.flash_type;
  calc_out.rInputInfo.rTsf3AInfo.m_FlashState = request.flash_status;
  calc_out.rInputInfo.rTsf3AInfo.m_BufFlashState = request.buf_info.flash_state;

  // get LSC RA info
  mtk::hal3a::IISP3ADataPool* pool =
      mtk::hal3a::IISP3ADataPool::GetInstance(idx);
  mtk::hal3a::data_isp data_isp_t = {};
  if (pool) {
    pool->getLastData(&data_isp_t);
  } else {
    MY_LOGE("[%s:%d] GetISP3ADataPool is null(%p)", __FUNCTION__, __LINE__,
            pool);
    data_isp_t.lsc_ra = 32;
  }
  calc_out.rto = data_isp_t.lsc_ra;
  calc_out.rInputInfo.rTsf3AInfo.m_Rto = data_isp_t.lsc_ra;

  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] stt buf is null !", __FUNCTION__, __LINE__);
    return 0;
  }
  if (!request.stt_buf.buf->tsf_stats_enabled) {
    MY_LOGE("[%s:%d] tsfo is not enabled !", __FUNCTION__, __LINE__);
    return 0;
  }

  calc_out.rInputInfo.stt_buf = request.stt_buf.buf;

  // ndd info retrieve
  calc_out.rInputInfo.ndd_data = request.ndd_data;
  calc_out.rInputInfo.ndd_category = request.ndd_category;
  calc_out.rInputInfo.mapping_info = mgr_param.db_key;

  calc_out.rInputInfo.driver_frame_id = request.buf_info.driver_frame_id;

  calc_out.rInputInfo.oisPositionX = request.oismv_result.ois_position_x;
  calc_out.rInputInfo.oisPositionY = request.oismv_result.ois_position_y;
  {
    CAM_TRACE_NAME("LscMgrApi DoCalculation");
    ILscMgrApi::GetInstance(idx)->DoCalculation(calc_out);
  }
  return 0;
}

int32_t LscMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                             const mtk_result_event& mgr_event,
                             lsc_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& req_id = mgr_param.request_id;

  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    lsc_output_ctrl::Key key_t = {};
    lsc_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    lsc_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

  CAM_TRACE_NAME("LscMgrApi GetResult");
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  ILscMgrApi::GetInstance(idx)->GetResult(uniq_ptr.get());
  bool is_final = mgr_param.update_partial_result ? false : true;
  lsc_output_ctrl::Key key = { .enq_id = std::nullopt,
                               .uniq_id = req_id, .is_final = is_final };
  out->Write(key, std::move(uniq_ptr));

  return 0;
}

int32_t LscMgrAdapt::FastSwitchTransform(const mtk_3a_param& param,
                                         const Mgr3AParam& mgr_param,
                                         LscInfo* const info_out,
                                         lsc_output_ctrl* const out) {
  auto& req_id = mgr_param.request_id;
  lsc_output_ctrl::Value lsc_out = {};
  if (mgr_param._3a_output->lsc.Read(mgr_param.transform_result_id, lsc_out) !=
      0) {
    CAM_ULOGM_ASSERT(false, "[%s] lsc_out Read(#%lx) fail!", __FUNCTION__,
                     mgr_param.request_id);
  }

  auto lsc_info =
      reinterpret_cast<const lsc_output_info*>(lsc_out.sp_vec->data());
  auto& idx = mgr_param.comm->sensor_idx;
  auto& fast_switch_transform_out = info_out->lsc_fast_switch_transform;
  fast_switch_transform_out.eCurSensorMode =
      (SENSOR_SCENARIO_ID_ENUM)param.fast_switch_param.sensor_mode;

  {
    CAM_TRACE_NAME("LscMgrApi FastSwitchTransform");
    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    ILscMgrApi::GetInstance(idx)->FastSwitchTransform(fast_switch_transform_out,
                                                      lsc_info, uniq_ptr.get());
    out->Write(req_id, std::move(uniq_ptr));
  }

  return 0;
}

int32_t LscMgrAdapt::Stop(const mtk_3a_stop& stop,
                          const Mgr3AParam& mgr_param,
                          LscInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& stop_out = info_out->lsc_stop;
  // LSC Stop function is not implemented
  lsc_output_ctrl& output_ctrl = mgr_param._3a_output->lsc;
  output_ctrl.clearQueue();

  return 0;
}

int32_t LscMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                            const Mgr3AParam& mgr_param,
                            LscInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& uninit_out = info_out->lsc_uninit;

  ILscMgrApi::GetInstance(idx)->Uninit(uninit_out);

  return 0;
}

int32_t LscMgrAdapt::Pause(const Mgr3AParam& /*mgr_param*/,
                           LscInfo* const /*info_out*/) {
  // LSC Pause function is not implemented

  return 0;
}

int32_t LscMgrAdapt::Resume(const Mgr3AParam& /*mgr_param*/,
                            LscInfo* const /*info_out*/) {
  // LSC Resume function is not implemented

  return 0;
}

int32_t LscMgrAdapt::SyncSetting(const mtk_sync3a_control_info& info,
                                 const Mgr3AParam& mgr_param,
                                 LscInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& sync_out = info_out->lsc_sync;

  sync_out.previous_master_idx = info.previous_master_idx;
  ILscMgrApi::GetInstance(idx)->SyncSetting(sync_out);
  return 0;
}
