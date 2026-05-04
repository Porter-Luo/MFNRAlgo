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
#define LOG_TAG "awbsync_mgr_v4l2"
#define AWB_SYNC_HANDLE_DEFAULT_NUM (4)

#include "AwbSync/AwbSync_mgr.h"

#include <stdarg.h>
// AWB Sync Part
#include <camera_custom_dualzoom.h>
// AWB Part
#include <awb_mgr_if.h>
#include <map>     // for map<>
#include <vector>  // for vector<>
#include <memory>  // for shared_ptr<>

#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

// Fix multi-cam build error
CAM_ULOG_DECLARE_MODULE_ID(MOD_AWB_BASIC);

#define AWBSYNC_LOGD(fmt, arg...) CAM_ULOGMD(fmt, ##arg)
#define AWBSYNC_LOGE(fmt, arg...) CAM_ULOGME(fmt, ##arg)

#define AWBSYNC_LOG(fmt, arg...)                                   \
  do {                                                             \
      AWBSYNC_LOGD(fmt, ##arg);                                    \
  } while (0)

#define AWBSYNC_LOG_IF(cond, ...)                                  \
  do {                                                             \
    if (cond) {                                                    \
      AWBSYNC_LOGD(__VA_ARGS__);                                   \
    }                                                              \
  } while (0)

static int awbsync_algo(int cond, const char* format, ...);
static int awbsync_algo_err(const char* format, ...);
static MINT32 Complement(MUINT32 value, MUINT32 digit);

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AWBSyncMgr& AWBSyncMgr::getInstance() {
  static AWBSyncMgr singleton;
  return singleton;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AWBSyncMgr::AWBSyncMgr()
    : unit_flag_LOCK(), m_i4DgbLog(0), unit_flag(-1), m_subsample_hint(0),
      m_db_path(NULL), m_i4DbgCatEnable(0) {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AWBSyncMgr::~AWBSyncMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int AWBSyncMgr::create() {
  std::lock_guard<std::mutex> lock((unit_flag_LOCK));
  getPropInt("vendor.debug.sync2a.enable", &m_i4DgbLog, 0);
  getPropInt("vendor.autotesttool.enable", &m_i4DbgCatEnable, 0);

  MRESULT awb_ret;
  uint32_t sensor_idx;

  // Create AWB Sync instance
  for (int32_t i = 0; i < AWB_SYNC_HANDLE_DEFAULT_NUM; i++) {
    sensor_idx = i;
    awb_ret = awb_sync_wrapper_create(sensor_idx);
    if (awb_ret == S_SYNCAWB_OK) {
      m_sensor_idx.push_back(sensor_idx);
      m_stt_state[sensor_idx] = SYNC_AWB_STT_NULL;
      AWBSYNC_LOG("Sensor(%d) created, awbsync create done\n", sensor_idx);
    } else {
      AWBSYNC_LOG("Error! Sensor(%d) awbsync create fail\n", sensor_idx);
    }
  }

  // unit_flag = 0;

  return awb_ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int AWBSyncMgr::init(uint32_t sensor_idx, syncawb_mgr_init_data* p_init_data) {
  // AWBSYNC_LOG("E. m_Users:%d\n", std::atomic_load((&m_Users)));

  std::lock_guard<std::mutex> lock((unit_flag_LOCK));

  // if (m_Users > 0) {
  //  AWBSYNC_LOG("%d has created, awbsync init already done\n",
  //              std::atomic_load((&m_Users)));
  //  MINT32 i4BeforeUserCount = std::atomic_fetch_add((&m_Users), 1);
  //  AWBSYNC_LOG("BeforeUserCount %d, %d has created\n", i4BeforeUserCount,
  //              std::atomic_load((&m_Users)));
  //} else {
  //  std::atomic_fetch_add((&m_Users), 1);

  MRESULT awb_ret;

  if (std::find(m_sensor_idx.begin(), m_sensor_idx.end(),
    sensor_idx) == m_sensor_idx.end()) {
    awb_ret = awb_sync_wrapper_create(sensor_idx);
    if (awb_ret == S_SYNCAWB_OK) {
      m_sensor_idx.push_back(sensor_idx);
      m_stt_state[sensor_idx] = SYNC_AWB_STT_NULL;
      AWBSYNC_LOG("Sensor(%d) created, awbsync create done\n", sensor_idx);
    } else {
      AWBSYNC_LOG("Error! Sensor(%d) awbsync create fail\n", sensor_idx);
    }
  }

  // Initialize AWB Sync param
  syncawb_mgr_init_data* syncawb_init_data = p_init_data;

  sync_awb_init_info_struct_if init_in_data = {};
  ::memset(&init_in_data, 0x0, sizeof(sync_awb_init_info_struct_if));

  // Cam number
  init_in_data.cam_num = syncawb_init_data->cam_num;

  // Subsample mode
  m_subsample_hint = syncawb_init_data->is_subsample;

  // Third party algo
  init_in_data.awbsync_custom_param.is_thirdparty_awb = MFALSE;

  // NVRAM
  init_in_data.awb_sync_param[sensor_idx] =
      syncawb_init_data->awb_sync_param[sensor_idx];

  // Platform
  awbsync_config_if awb_sync_platform = {};
  awb_sync_platform.awbsync_platform_idx = AWB_ISP_70;

  awb_sync_wrapper_feature_ctrl(sensor_idx,
    SYNC_AWB_FEATURE_SET_PLATFORM, reinterpret_cast<void*>(&awb_sync_platform),
    sizeof(awb_sync_platform), NULL, 0);

  // DB Path
  // const char* pathInstall = m_db_path;
  // init_in_data.map_db_path = sqlitemod::getDBPathFromInstall(pathInstall);
  // init_in_data.param_db_path =
  //   sqlitemod::getDBPathFromInstall<db_kIdx_awbsync>(pathInstall);

  // Log function
  awbsync_ExternalFunctionSet func_ptr;
  func_ptr.print = awbsync_algo;
  func_ptr.print_err = awbsync_algo_err;

  awb_sync_wrapper_feature_ctrl(sensor_idx,
    SYNC_AWB_FEATURE_SET_EXTERNAL_FUNCTION,
    &func_ptr, sizeof(awbsync_ExternalFunctionSet), NULL, 0);

  // AWB Sync init
  awb_ret = awb_sync_wrapper_init(
      sensor_idx, reinterpret_cast<void*>(&init_in_data));

  if (awb_ret == S_SYNCAWB_OK) {
    AWBSYNC_LOG("Sensor(%d) initialized, awbsync init done,"
    " subsample_mode(%d)\n", sensor_idx, m_subsample_hint);
  } else {
    AWBSYNC_LOG("Error! Sensor(%d) awbsync init fail\n", sensor_idx);
  }

  unit_flag = 0;

  return awb_ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int AWBSyncMgr::uninit() {
  // AWBSYNC_LOG("E. m_Users:%d\n", std::atomic_load((&m_Users)));

  std::lock_guard<std::mutex> lock(unit_flag_LOCK);

  // if (m_Users > 1) {
  //  AWBSYNC_LOG("%d still existed, aesync uninit not done\n",
  //              std::atomic_load((&m_Users)));
  //  MINT32 i4BeforeUserCount = std::atomic_fetch_sub((&m_Users), 1);
  //  AWBSYNC_LOG("BeforeUserCount %d, Still %d users\n", i4BeforeUserCount,
  //              std::atomic_load((&m_Users)));
  // } else if (m_Users == 1) {
  //  std::atomic_fetch_sub((&m_Users), 1);

  // unit_flag_LOCK.lock()
  // unit_flag = 1
  // unit_flag_LOCK.unlock()

  MRESULT awb_ret;

  for (int32_t i = 0; i < m_sensor_idx.size(); i++) {
    uint32_t sensor_idx = m_sensor_idx[i];
    awb_ret = awb_sync_wrapper_destroy(sensor_idx);
    m_stt_sp[sensor_idx] = NULL;
    m_stt_state[sensor_idx] = SYNC_AWB_STT_NULL;
    AWBSYNC_LOG("Sensor(%d) uninit, awbsync uninit done\n", sensor_idx);
  }
  m_sensor_idx.clear();

  unit_flag = 1;

  return awb_ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int AWBSyncMgr::main(const syncawb_mgr_awb_data* p_syncawb_data) {
  // std::lock_guard<std::mutex> lock(unit_flag_LOCK);

  MRESULT ret_m, ret_s, ret;

  sync_awb_input_info_struct_if rAwbSyncInput = {};
  sync_awb_output_info_struct_if rAwbSyncOutput = {};
  int32_t sync_method = SYNC_AWB_FREE_RUN;

  uint32_t Camera_num =
      p_syncawb_data->v_slave_idx.size()+1;  // total slaves + master cam num
  rAwbSyncInput.cam_num = Camera_num;
  rAwbSyncInput.en_standby_mode = (DUALZOOM_WIDE_STANDY_EN) ? true : false;
  rAwbSyncInput.display_cam = p_syncawb_data->master_idx;
  rAwbSyncInput.feature_type = p_syncawb_data->feature_type;
  if (p_syncawb_data->awb_master_idx == -1) {
    rAwbSyncInput.awb_master_idx = p_syncawb_data->master_idx;
  } else {
    rAwbSyncInput.awb_master_idx = p_syncawb_data->awb_master_idx;
    AWBSYNC_LOG("[ISP7] awb_master_idx set to be %d",
      p_syncawb_data->awb_master_idx);
  }

  std::map<uint32_t, std::shared_ptr<const std::vector<uint8_t>>> stt_sp;

  // Sync scenario
  if ((p_syncawb_data->sync_mode == mtk::hal3a::kSYNC2A_MODE_ALIGN) &&
      (p_syncawb_data->low_fps_hint == 1)) {
    sync_method = SYNC_AWB_CCT_METHOD;
    rAwbSyncInput.awbsync_scenario = SYNC_AWB_LOWFPS;
  } else if ((p_syncawb_data->sync_mode == mtk::hal3a::kSYNC2A_MODE_ALIGN) &&
    ((p_syncawb_data->off_sync_hint &
    mtk::hal3a::kSYNC3A_SCENARIO_OFFLINE_SYNC)
    == mtk::hal3a::kSYNC3A_SCENARIO_OFFLINE_SYNC)) {
    sync_method = SYNC_AWB_CCT_METHOD;
    rAwbSyncInput.awbsync_scenario = SYNC_AWB_OFFLINE_SYNC;
    if ((p_syncawb_data->off_sync_hint &
      mtk::hal3a::kSYNC3A_SCENARIO_RESUME)
      == mtk::hal3a::kSYNC3A_SCENARIO_RESUME) {
      rAwbSyncInput.awbsync_scenario = SYNC_AWB_RESUME;
    }
  } else if ((((p_syncawb_data->off_sync_hint &
    mtk::hal3a::kSYNC3A_SCENARIO_ONLINE_SYNC) ==
    mtk::hal3a::kSYNC3A_SCENARIO_ONLINE_SYNC) && (m_subsample_hint == false))||
    (((p_syncawb_data->off_sync_hint &
    mtk::hal3a::kSYNC3A_SCENARIO_ONLINE_SYNC) ==
    mtk::hal3a::kSYNC3A_SCENARIO_ONLINE_SYNC) && (m_subsample_hint == true) &&
    ((p_syncawb_data->off_sync_hint &
    mtk::hal3a::kSYNC3A_SCENARIO_SUBSAMPLE_SYNC_INFO) ==
    mtk::hal3a::kSYNC3A_SCENARIO_SUBSAMPLE_SYNC_INFO))) {
    sync_method = SYNC_AWB_ADV_PP_METHOD;
    rAwbSyncInput.awbsync_scenario = SYNC_AWB_ONLINE_SYNC;
  } else if (((p_syncawb_data->off_sync_hint &
    mtk::hal3a::kSYNC3A_SCENARIO_ONLINE_SYNC) ==
    mtk::hal3a::kSYNC3A_SCENARIO_ONLINE_SYNC) && (m_subsample_hint == true) &&
    ((p_syncawb_data->off_sync_hint &
    mtk::hal3a::kSYNC3A_SCENARIO_SUBSAMPLE_SYNC_INFO) !=
    mtk::hal3a::kSYNC3A_SCENARIO_SUBSAMPLE_SYNC_INFO)) {
    return E_SYNCAWB_ERR;
  } else {
    AWBSYNC_LOGE("[%s]Error! AWBSync scenario mismatch: (%d)",
      __FUNCTION__, MUINT32(p_syncawb_data->off_sync_hint));
    return E_SYNCAWB_ERR;
  }

  AWBSYNC_LOG("[%s] MasterID(%d),AWBMasterID(%d),SlaveIDSize(%zu),"
    "SyncMode(%d), SyncMT(%d), LowFPS(%d),Offline(%d),Subsample(%d)",
    __FUNCTION__, p_syncawb_data->master_idx, p_syncawb_data->awb_master_idx,
    p_syncawb_data->v_slave_idx.size(), p_syncawb_data->sync_mode,
    sync_method, p_syncawb_data->low_fps_hint, p_syncawb_data->off_sync_hint,
    m_subsample_hint);
  AWBSYNC_LOG_IF(m_i4DbgCatEnable,
        "[CAT][AWB] master_index:%d AWB_master_index:%d\n",
        p_syncawb_data->master_idx, p_syncawb_data->awb_master_idx);

  // Master
  if (sync_method == SYNC_AWB_ADV_PP_METHOD) {
    if ((m_stt_sp[p_syncawb_data->master_idx] != NULL) &&
        (m_stt_state[p_syncawb_data->master_idx] == SYNC_AWB_STT_OK)) {
      stt_sp[p_syncawb_data->master_idx] = m_stt_sp[p_syncawb_data->master_idx];
      auto stt_info_m = reinterpret_cast<const void*>
        (stt_sp[p_syncawb_data->master_idx]->data());
      ret_m = CollectSyncAwbData(p_syncawb_data->master_idx, p_syncawb_data,
         reinterpret_cast<void*>(&rAwbSyncInput), sync_method,
         const_cast<void*>(stt_info_m));
    } else {
      AWBSYNC_LOGE("[%s]+ senIdx(%d) Error! AWBSync HLS is null",
      __FUNCTION__, p_syncawb_data->master_idx);
      ret_m = E_SYNCAWB_ERR;
    }
  } else if (sync_method == SYNC_AWB_CCT_METHOD) {
      ret_m = CollectSyncAwbData(p_syncawb_data->master_idx, p_syncawb_data,
         reinterpret_cast<void*>(&rAwbSyncInput), sync_method, NULL);
  } else {ret_m = E_SYNCAWB_ERR;}

  if (std::find(m_sensor_idx.begin(), m_sensor_idx.end(),
    p_syncawb_data->master_idx) != m_sensor_idx.end()) {
    rAwbSyncInput.cam_id_list[0] = p_syncawb_data->master_idx;
  } else {
    ret_m = E_SYNCAWB_ERR;
    AWBSYNC_LOGE("[%s] Error! Master ID(%d) uncreated", __FUNCTION__,
    p_syncawb_data->awb_master_idx);
    }

  // Slaves
  if (p_syncawb_data->v_slave_idx.size() == 0) {
    AWBSYNC_LOGE("[%s] Error! Slave ID size = 0", __FUNCTION__);
    ret_s = E_SYNCAWB_ERR;
  } else {
    for (uint32_t i = 0; i < p_syncawb_data->v_slave_idx.size(); i++) {
      uint32_t local_sensor_idx = p_syncawb_data->v_slave_idx[i];
      if (std::find(m_sensor_idx.begin(), m_sensor_idx.end(),
        local_sensor_idx) != m_sensor_idx.end()) {
          rAwbSyncInput.cam_id_list[i+1] = local_sensor_idx;

          if (sync_method == SYNC_AWB_ADV_PP_METHOD) {
            if ((m_stt_sp[local_sensor_idx] != NULL) &&
               (m_stt_state[local_sensor_idx] == SYNC_AWB_STT_OK)) {
              stt_sp[local_sensor_idx] =
                m_stt_sp[local_sensor_idx];
              auto stt_info_s = reinterpret_cast<const void*>
                (stt_sp[local_sensor_idx]->data());
              ret_s = CollectSyncAwbData(local_sensor_idx, p_syncawb_data,
                reinterpret_cast<void*>(&rAwbSyncInput),
                sync_method, const_cast<void*>(stt_info_s));
            } else {
              AWBSYNC_LOGE("[%s]+ senIdx(%d) Error! AWBSync HLS is null",
                          __FUNCTION__, local_sensor_idx);
                          ret_s = E_SYNCAWB_ERR;
            }
          } else if (sync_method == SYNC_AWB_CCT_METHOD) {
            ret_s = CollectSyncAwbData(local_sensor_idx, p_syncawb_data,
                reinterpret_cast<void*>(&rAwbSyncInput),
                sync_method, NULL);
          } else {ret_s = E_SYNCAWB_ERR;}
      } else {
        ret_s = E_SYNCAWB_ERR;
        AWBSYNC_LOGE("[%s] Error! Slave ID(%d) uncreated", __FUNCTION__,
        local_sensor_idx);
      }
      if (ret_s != S_SYNCAWB_OK) {
        break;
      }
    }
  }

  if ((ret_m == S_SYNCAWB_OK) && (ret_s == S_SYNCAWB_OK)) {
    unit_flag_LOCK.lock();
    // sync awb algo
    ret = awb_sync_wrapper_main(&rAwbSyncInput, &rAwbSyncOutput);
    unit_flag_LOCK.unlock();

    // update
    update(p_syncawb_data, reinterpret_cast<void*>(&rAwbSyncInput),
         reinterpret_cast<void*>(&rAwbSyncOutput));
  } else {
    ret = E_SYNCAWB_ERR;
    AWBSYNC_LOGE("[%s] Error! Collect data fail, Skip AWB Sync", __FUNCTION__);
  }
  return ret;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AWBSyncMgr::ctrl(uint32_t idx, uint32_t id, void* in, uint in_size,
                       void* out, uint out_size) {
  std::lock_guard<std::mutex> lock(unit_flag_LOCK);

  switch (id) {
    case SYNC_AWB_FEATURE_SET_DB_PATH:
      m_db_path = (reinterpret_cast<syncawb_mgr_db_path*>(in))->db_path;
      break;
    default:
      break;
  }

  if (unit_flag == 0) {
    switch (id) {
      case SYNC_AWB_FEATURE_SET_PARAM_MAP_KEY_ORG:
        awb_sync_wrapper_feature_ctrl(idx, id, in, in_size, out, out_size);
        break;
      case SYNC_AWB_FEATURE_SET_EXTERNAL_FUNCTION:
        awb_sync_wrapper_feature_ctrl(idx, id, in, in_size, out, out_size);
        break;
      case SYNC_AWB_FEATURE_SET_HLS_DATA:
        {m_stt_sp[idx] = (reinterpret_cast<syncawb_mgr_hls_data*>(in))->sp;
         m_stt_state[idx] = SYNC_AWB_STT_OK;
        // auto stt_info = reinterpret_cast<const stt_output_info*>
        //   (m_stt_sp->data());
        // awb_sync_wrapper_feature_ctrl(idx, id, reinterpret_cast<void*>
        //   (const_cast<aaa_stat_raw_data*>(&stt_info->raw_stat)), in_size,
        //   out, out_size);
        }
        break;
      case SYNC_AWB_FEATURE_SET_OTP_GAIN:
        awb_sync_wrapper_feature_ctrl(idx, id, in, in_size, out, out_size);
        break;
      default:
        break;
    }
  }
  return S_SYNCAWB_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AWBSyncMgr::config(uint32_t id,
                          const awbsync_config_info_t& awbsync_config_info) {
  awbsync_ParamMapKey paramMapKey = {0};
  paramMapKey.db_CustomIDAWBSync = awbsync_config_info.db_custom_00;
  paramMapKey.db_ProjectIDAWBSync = awbsync_config_info.db_project;
  paramMapKey.db_SensorIDAWBSync = awbsync_config_info.db_sensor_id;
  paramMapKey.db_ActionIDAWBSync = awbsync_config_info.db_action;
  paramMapKey.db_SensorModeIDAWBSync = awbsync_config_info.db_sensor_mode;
  paramMapKey.db_AppIDAWBSync = awbsync_config_info.db_app;
  paramMapKey.db_CameraModuleIDAWBSync = awbsync_config_info.db_camera_module;

  // calc OTP gain
  sync_awb_otp_gain awb_otp_gain;
  calc_otp_data(&awbsync_config_info, &awb_otp_gain);

  std::lock_guard<std::mutex> lock(unit_flag_LOCK);
  if (unit_flag == 0) {
    // update parameter
    awb_sync_wrapper_feature_ctrl(id, SYNC_AWB_FEATURE_SET_PARAM_MAP_KEY_ORG,
                            &paramMapKey, sizeof(paramMapKey), NULL, 0);
    // update OTP gain
    awb_sync_wrapper_feature_ctrl(id, SYNC_AWB_FEATURE_SET_OTP_GAIN,
                            reinterpret_cast<void*>(&awb_otp_gain),
                            0, NULL, 0);
  }
  return S_SYNCAWB_OK;
}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

void AWBSyncMgr::calc_otp_data(const awbsync_config_info_t* awbsync_config_info,
                                sync_awb_otp_gain* otp_gain) {
  AWB_GAIN_T mGoldenGain1;
  AWB_GAIN_T mGoldenGain2;
  AWB_GAIN_T mGoldenGain3;
  AWB_GAIN_T mUnitGain1;
  AWB_GAIN_T mUnitGain2;
  AWB_GAIN_T mUnitGain3;

  if ((awbsync_config_info->gold_gain_high_i4R == 0) ||
      (awbsync_config_info->gold_gain_high_i4G == 0) ||
      (awbsync_config_info->gold_gain_high_i4B == 0) ||
      (awbsync_config_info->unit_gain_high_i4R == 0) ||
      (awbsync_config_info->unit_gain_high_i4G == 0) ||
      (awbsync_config_info->unit_gain_high_i4B == 0)) {
    mGoldenGain1.i4R = mGoldenGain2.i4R = mGoldenGain3.i4R = mGoldenGain1.i4G =
        mGoldenGain2.i4G = mGoldenGain3.i4G = mGoldenGain1.i4B =
            mGoldenGain2.i4B = mGoldenGain3.i4B = mUnitGain1.i4R =
                mUnitGain2.i4R = mUnitGain3.i4R = mUnitGain1.i4G =
                    mUnitGain2.i4G = mUnitGain3.i4G = mUnitGain1.i4B =
                        mUnitGain2.i4B = mUnitGain3.i4B = 512;
  } else {
    mGoldenGain1.i4R = mGoldenGain2.i4R = mGoldenGain3.i4R =
        static_cast<MINT32>(awbsync_config_info->gold_gain_high_i4R);
    mGoldenGain1.i4G = mGoldenGain2.i4G = mGoldenGain3.i4G =
        static_cast<MINT32>(awbsync_config_info->gold_gain_high_i4G);
    mGoldenGain1.i4B = mGoldenGain2.i4B = mGoldenGain3.i4B =
        static_cast<MINT32>(awbsync_config_info->gold_gain_high_i4B);
    mUnitGain1.i4R = mUnitGain2.i4R = mUnitGain3.i4R =
        static_cast<MINT32>(awbsync_config_info->unit_gain_high_i4R);
    mUnitGain1.i4G = mUnitGain2.i4G = mUnitGain3.i4G =
        static_cast<MINT32>(awbsync_config_info->unit_gain_high_i4G);
    mUnitGain1.i4B = mUnitGain2.i4B = mUnitGain3.i4B =
        static_cast<MINT32>(awbsync_config_info->unit_gain_high_i4B);
  }

  otp_gain->mPostGain_hi.i4R = otp_gain->mPostGain_med.i4R =
  otp_gain->mPostGain_low.i4R = mUnitGain1.i4R * 512 / mGoldenGain1.i4R;
  otp_gain->mPostGain_hi.i4G = otp_gain->mPostGain_med.i4G =
  otp_gain->mPostGain_low.i4G = mUnitGain1.i4G * 512 / mGoldenGain1.i4G;
  otp_gain->mPostGain_hi.i4B = otp_gain->mPostGain_med.i4B =
  otp_gain->mPostGain_low.i4B = mUnitGain1.i4B * 512 / mGoldenGain1.i4B;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int AWBSyncMgr::CollectSyncAwbData(const uint32_t& sensor_idx,
                                    const syncawb_mgr_awb_data* p_syncawb_data,
                                    void* pAwbSyncInput,
                                    int32_t syncmethod, void* stt_data) {
  AWBSYNC_LOG("[%s]+ senIdx(%d) pAwbSyncInput(%p)", __FUNCTION__, sensor_idx,
              pAwbSyncInput);

  if (pAwbSyncInput != nullptr) {
    sync_awb_input_info_struct_if* prAwbSyncInput =
        reinterpret_cast<sync_awb_input_info_struct_if*>(pAwbSyncInput);

    awb_output_sync_t rAwbOutput = {};
    AWB_AAO_CONFIG_Param_T rAWBConfig = {};

    IAwbMgr::GetInstance()
        .AWBCtrl(sensor_idx, E_AWBCTRL_GET_AWBOUTPUT, NULL, &rAwbOutput);
    IAwbMgr::GetInstance()
        .AWBCtrl(sensor_idx, E_AWBCTRL_GET_AWBPARENTSTAT, NULL, &rAwbOutput);
    IAwbMgr::GetInstance()
        .AWBCtrl(sensor_idx, E_AWBCTRL_GET_AAOCONFIG, NULL, &rAWBConfig);

    prAwbSyncInput->aao_winconfig[sensor_idx].width = rAWBConfig.width;
    prAwbSyncInput->aao_winconfig[sensor_idx].height = rAWBConfig.height;
    prAwbSyncInput->aao_winconfig[sensor_idx].offset_x = rAWBConfig.offset_x;
    prAwbSyncInput->aao_winconfig[sensor_idx].offset_y = rAWBConfig.offset_y;
    prAwbSyncInput->aao_winconfig[sensor_idx].size_x = rAWBConfig.size_x;
    prAwbSyncInput->aao_winconfig[sensor_idx].size_y = rAWBConfig.size_y;
    prAwbSyncInput->aao_winconfig[sensor_idx].num_x = rAWBConfig.num_x;
    prAwbSyncInput->aao_winconfig[sensor_idx].num_y = rAWBConfig.num_y;

    memcpy(&prAwbSyncInput->camera_ch[sensor_idx].awb_output_struct,
           &rAwbOutput, sizeof(awb_output_sync_t));

    // Sync method
    prAwbSyncInput->camera_ch[sensor_idx].sync_method = syncmethod;

    // STT state refersh
    if (prAwbSyncInput->awbsync_scenario == SYNC_AWB_RESUME) {
      m_stt_state[sensor_idx] = SYNC_AWB_STT_RESUME;
    }

    if (syncmethod == SYNC_AWB_ADV_PP_METHOD) {
      // AAO line size
      prAwbSyncInput->camera_ch[sensor_idx].aao_buf_info.stat_line_size =
        p_syncawb_data->camera_data[sensor_idx].stat_line_size;

      auto stt_info = reinterpret_cast<const stt_output_info*>(stt_data);

      if (NULL == stt_info->raw_stat) {
        AWBSYNC_LOG("[%s]+ senIdx(%d) Nullptr skip stat input",
             __FUNCTION__, sensor_idx);
        return E_SYNCAWB_ERR;
      } else {
        awb_sync_wrapper_feature_ctrl(sensor_idx,
          SYNC_AWB_FEATURE_SET_HLS_DATA, reinterpret_cast<void*>
          (const_cast<aaa_stat_raw_data*>(stt_info->raw_stat)), 0,
          NULL, 0);
      }

      // CCM info
      for (int32_t i = 0; i < 9; i++) {
        prAwbSyncInput->camera_ch[sensor_idx].ccm.CCmatrix[i] =
          (static_cast<float>
          (Complement(p_syncawb_data->camera_data[sensor_idx].ccm[i], 13))/512);
      }

      // FOV align
      if (p_syncawb_data->fov_align_result.size() > 0) {
        for (int32_t i = 0; i < p_syncawb_data->fov_align_result.size(); i++) {
          if (sensor_idx == p_syncawb_data->fov_align_result[i].slave_idx) {
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_idx
              = p_syncawb_data->fov_align_result[i].master_idx;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_idx
              = p_syncawb_data->fov_align_result[i].slave_idx;

          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_PV_left
              = p_syncawb_data->fov_align_result[i].master_PV_left;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_PV_top
              = p_syncawb_data->fov_align_result[i].master_PV_top;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_PV_right
              = p_syncawb_data->fov_align_result[i].master_PV_right;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_PV_bottom
              = p_syncawb_data->fov_align_result[i].master_PV_bottom;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_sensor_width
              = p_syncawb_data->fov_align_result[i].master_sensor_width;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_sensor_height
              = p_syncawb_data->fov_align_result[i].master_sensor_height;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_mag_num
              = p_syncawb_data->fov_align_result[i].master_mag_num;

          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_PV_left
              = p_syncawb_data->fov_align_result[i].slave_PV_left;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_PV_top
              = p_syncawb_data->fov_align_result[i].slave_PV_top;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_PV_right
              = p_syncawb_data->fov_align_result[i].slave_PV_right;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_PV_bottom
              = p_syncawb_data->fov_align_result[i].slave_PV_bottom;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_sensor_width
              = p_syncawb_data->fov_align_result[i].slave_sensor_width;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_sensor_height
              = p_syncawb_data->fov_align_result[i].slave_sensor_height;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_mag_num
              = p_syncawb_data->fov_align_result[i].slave_mag_num;

          prAwbSyncInput->camera_ch[sensor_idx].fov_align.en_third_party
              = p_syncawb_data->fov_align_result[i].en_third_party;
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.zoom_ratio
              = p_syncawb_data->fov_align_result[i].zoom_ratio;

          AWBSYNC_LOG_IF(m_i4DgbLog, "[%s]+ senIdx(%d),"
          "master_idx(%d),slave_idx(%d),"
          "master_PV_left(%d),master_PV_top(%d),master_PV_right(%d),"
          "master_PV_bottom(%d), master_sensor_width(%d),"
          "master_sensor_height(%d),master_mag_num(%d),slave_PV_left(%d),"
          "slave_PV_top(%d),slave_PV_right(%d),slave_PV_bottom(%d),"
          "slave_sensor_width(%d),slave_sensor_height(%d),slave_mag_num(%d),"
          "en_third_party(%d),zoom_ratio(%d)", __FUNCTION__, sensor_idx,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_idx,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_idx,

          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_PV_left,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_PV_top,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_PV_right,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_PV_bottom,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_sensor_width,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_sensor_height,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.master_mag_num,

          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_PV_left,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_PV_top,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_PV_right,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_PV_bottom,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_sensor_width,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_sensor_height,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.slave_mag_num,

          prAwbSyncInput->camera_ch[sensor_idx].fov_align.en_third_party,
          prAwbSyncInput->camera_ch[sensor_idx].fov_align.zoom_ratio);
          }
        }
      } else {
        AWBSYNC_LOGE("[%s]+ senIdx(%d) FOV align result size = 0",
          __FUNCTION__, sensor_idx);
      }
      AWBSYNC_LOG_IF(m_i4DbgCatEnable,
        "[CAT][AWB] sensor_index:%d FOV_align_result_size:%d\n",
        sensor_idx, p_syncawb_data->fov_align_result.size());

      //  AAO
      //  auto& aao_buf = reinterpret_cast<mtk_cam_uapi_meta_raw_stats_0*>(
      //  awb_data.camera_data[sensor_idx].stt_buf[0])->ae_awb_stats.aao_buf;
      //  prAwbSyncInput->camera_ch[sensor_idx].aao_buf_info.pAWBStatBuf =
      //  reinterpret_cast<void*>(
      //  reinterpret_cast<uint32_t*>(
      //  awb_data.camera_data[sensor_idx].stt_buf[0])
      //  + aao_buf.offset / sizeof(uint32_t));
    }
  }
  AWBSYNC_LOG("[%s]- senIdx(%d)", __FUNCTION__, sensor_idx);
  return S_SYNCAWB_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

bool AWBSyncMgr::update(const syncawb_mgr_awb_data* p_syncawb_data,
                        void* pAwbSyncInput,
                        void* pAwbSyncOutput) {
  AWBSYNC_LOG("[%s]+ pAwbSyncInput(%p) pAwbSyncOutput(%p)", __FUNCTION__,
              pAwbSyncInput, pAwbSyncOutput);

  if (pAwbSyncInput != nullptr && pAwbSyncOutput != nullptr) {
    sync_awb_input_info_struct_if* prAwbSyncInput =
        reinterpret_cast<sync_awb_input_info_struct_if*>(pAwbSyncInput);
    sync_awb_output_info_struct_if* prAwbSyncOutput =
        reinterpret_cast<sync_awb_output_info_struct_if*>(pAwbSyncOutput);

    AWB_SYNC_OUTPUT_N3D_IF_T rAwbSyncMaster = {}, rAwbSyncSlaves = {};
    rAwbSyncMaster.rAWBGain = prAwbSyncOutput->
      camera_ch_output[p_syncawb_data->master_idx].rAwbGain;
    rAwbSyncMaster.i4CCT =
        prAwbSyncOutput->camera_ch_output[p_syncawb_data->master_idx].i4CCT;
    rAwbSyncMaster.rSyncAWBGain =
        prAwbSyncOutput->camera_ch_output[p_syncawb_data->master_idx].rAwbGain;
    rAwbSyncMaster.i4XR = prAwbSyncInput->
      camera_ch[p_syncawb_data->master_idx].awb_output_struct.xr;
    rAwbSyncMaster.i4YR = prAwbSyncInput->
      camera_ch[p_syncawb_data->master_idx].awb_output_struct.yr;
    rAwbSyncMaster.i4PreviewCam = p_syncawb_data->master_idx;
    rAwbSyncMaster.scenario = prAwbSyncInput->awbsync_scenario;
    memcpy(&rAwbSyncMaster.private_info, &prAwbSyncOutput->
      private_info[p_syncawb_data->master_idx], sizeof(int32_t) * 40);

    IAwbMgr::GetInstance()
        .AWBCtrl(p_syncawb_data->master_idx,
          E_AWBCTRL_SET_APPLYAWB, &rAwbSyncMaster, NULL);

    for (uint32_t i = 0; i < p_syncawb_data->v_slave_idx.size(); i++) {
      uint32_t local_sensor_idx = p_syncawb_data->v_slave_idx[i];
      rAwbSyncSlaves.rAWBGain =
          prAwbSyncOutput->camera_ch_output[local_sensor_idx].rAwbGain;
      rAwbSyncSlaves.i4CCT =
          prAwbSyncOutput->camera_ch_output[local_sensor_idx].i4CCT;
      rAwbSyncSlaves.rSyncAWBGain =
          prAwbSyncOutput->camera_ch_output[local_sensor_idx].rAwbGain;
      rAwbSyncSlaves.i4XR =
          prAwbSyncInput->camera_ch[local_sensor_idx].awb_output_struct.xr;
      rAwbSyncSlaves.i4YR =
          prAwbSyncInput->camera_ch[local_sensor_idx].awb_output_struct.yr;
      rAwbSyncSlaves.i4PreviewCam = p_syncawb_data->master_idx;
      rAwbSyncSlaves.scenario = prAwbSyncInput->awbsync_scenario;
          memcpy(&rAwbSyncSlaves.private_info,
      &prAwbSyncOutput->private_info[local_sensor_idx], sizeof(int32_t) * 40);

      IAwbMgr::GetInstance()
          .AWBCtrl(local_sensor_idx,
            E_AWBCTRL_SET_APPLYAWB, &rAwbSyncSlaves, NULL);
    }
  }

  AWBSYNC_LOG("[%s]-", __FUNCTION__);
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

static MINT32 Complement(MUINT32 value, MUINT32 digit) {
    MINT32 Result;
    if (((value >> (digit - 1)) & 0x1) == 1) {  // negative
        Result = 0 - (MINT32)((~value + 1) & ((1 << digit) - 1));
    } else {
        Result = (MINT32)(value & ((1 << digit) - 1));
    }
    return Result;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// AWB Sync log function
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

static int awbsync_algo(int cond, const char* format, ...) {
  int err = 0;
  int ret = 0;
  char buffer[2048];

  if (cond) {
    va_list args;
    va_start(args, format);
    ret = vsnprintf(buffer, sizeof(buffer), format, args);
    if (ret >= 0) {
      AWBSYNC_LOGD("%.*s", (MUINT32)ret, buffer);
    }
    va_end(args);
  }

  return err;
}

static int awbsync_algo_err(const char* format, ...) {
  int err = 0;
  int ret = 0;
  char buffer[2048];

  va_list args;
  va_start(args, format);
  ret = vsnprintf(buffer, sizeof(buffer), format, args);
  if (ret > 0) {
    AWBSYNC_LOGE("%.*s", (MUINT32)ret, buffer);
  }
  va_end(args);

  return err;
}
