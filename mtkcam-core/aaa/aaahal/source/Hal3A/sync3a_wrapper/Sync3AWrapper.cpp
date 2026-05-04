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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "Sync3AWrapper"

#include <sync3a_wrapper/Sync3AWrapper.h>

#include <common/include/3a_hal_log.h>
// trace
#include <aaa_trace.h>
// Sandbox IPC
#include <NvBufIPCClient.h>
// AE Part
#include <ae_mgr_if.h>
// ISP3ADataPool
#include "mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h"
#include "mtkcam-core/aaa/common/mgr_3a_adapter/AwbMgrAdapt.h"

#define DISABLE_SYNC3A_WRAPPER 0

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of ISync3AWrapper
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ISync3AWrapper* ISync3AWrapper::GetInstance() {
  return Sync3AWrapper::GetInstance();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of Sync3AWrapper
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

Sync3AWrapper::Sync3AWrapper()
    : m_user(0),
      m_ae_sync_mgr(nullptr),
      m_tone_sync_mgr(nullptr),
      m_af_sync_mgr(nullptr) {}

Sync3AWrapper* Sync3AWrapper::GetInstance() {
  if (DISABLE_SYNC3A_WRAPPER) {
    HAL_LLW0("disable sync3a wrapper");
    return nullptr;
  }
  static Sync3AWrapper sync3a_wrapper;
  return &sync3a_wrapper;
}

int32_t Sync3AWrapper::Init(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  HAL_LLD0("+ senIdx(%d) users(%d)", sensor_idx, m_user);
  if (m_user > 0) {
  } else {
    if (m_ae_sync_mgr == nullptr)
      m_ae_sync_mgr = &(NS3Av3::AESyncMgr::getInstance());

    if (m_tone_sync_mgr == nullptr)
      m_tone_sync_mgr = &(ToneSyncMgr::getInstance());

    if (m_af_sync_mgr == nullptr)
      m_af_sync_mgr = &(AfSyncMgr::getInstance());

    if (m_ae_sync_mgr)
      m_ae_sync_mgr->init(sensor_idx);

    if (m_tone_sync_mgr)
      m_tone_sync_mgr->init();
  }

  m_user++;
  HAL_LLD0("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3AWrapper::Uninit(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  HAL_LLD0("+ senIdx(%d)", sensor_idx);
  int32_t i4Ret = true;
  int32_t i4AWB_Sync_Ret;

  if (m_user > 0) {
    m_user--;

    if (m_user == 0) {  // There is no more User after decrease one User
      m_ae_sync_mgr->uninit();
    } else {  // There are still some users.
      HAL_LLD0("Still %d users", m_user);
    }
  }
  return i4Ret;
}

void Sync3AWrapper::Config(const uint32_t& sensor_idx,
                           const mtk_sync3a_config& r_sync3a_config) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  HAL_LLD0("+ senIdx(%d) senType(%d) afSup(%d) fMode(%d) CamNum(%d)",
           sensor_idx, r_sync3a_config.sensor_type, r_sync3a_config.af_support,
           r_sync3a_config.feature_mode, r_sync3a_config.cam_physical_numbers);

  AAA_TRACE_D("SyncAeConfig");
  SyncAeConfig(sensor_idx, r_sync3a_config);
  AAA_TRACE_END_D;
  HAL_LLD0("- senIdx(%d)", sensor_idx);
}

int32_t Sync3AWrapper::StreamOn(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  HAL_LLD0("+ senIdx(%d)", sensor_idx);
  HAL_LLD0("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3AWrapper::StreamOff(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  HAL_LLD0("+ senIdx(%d)", sensor_idx);
  HAL_LLD0("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3AWrapper::Pause(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  HAL_LLD1("+ senIdx(%d)", sensor_idx);
  HAL_LLD1("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3AWrapper::Resume(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  HAL_LLD1("+ senIdx(%d)", sensor_idx);
  HAL_LLD1("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3AWrapper::SyncCalc(const uint32_t& sensor_idx,
                                const uint32_t& request_number,
                                mtk_sync_mgr_ae_data& r_sync3a_ae_data,
                                mtk_sync_mgr_tone_data& r_sync3a_tone_data) {
  HAL_LLD1("+ senIdx(%d)", sensor_idx);
  SyncAeMain(sensor_idx, request_number, r_sync3a_ae_data);
  SyncToneMain(sensor_idx, request_number, r_sync3a_tone_data);
  HAL_LLD1("- senIdx(%d)", sensor_idx);
  return true;
}

bool Sync3AWrapper::OfflineSyncAwb(const uint32_t& sensor_idx,
                                   const uint32_t& request_number,
                                   mtk_sync_mgr_awb_data& r_sync3a_awb_data) {
  HAL_LLD1("+ senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx, request_number,
           request_number);
  // sync awb mgr
  bool awbRet = false;
  awbRet = AwbMgrAdapt::OfflineSyncAwbMain(sensor_idx, request_number,
                                           r_sync3a_awb_data);
  HAL_LLD1("- senIdx(%d) ReqNum(#%#x/#%d) scenario(%d) ret(%d)", sensor_idx,
           request_number, request_number,
           r_sync3a_awb_data.sync3a_scenario, awbRet);
  return awbRet;
}

int32_t Sync3AWrapper::NotifyAENoSync(const uint32_t& sensor_idx,
                                    const uint32_t& request_number,
                                    mtk_sync_mgr_ae_data& r_sync3a_ae_data) {
  HAL_LLD1("+ senIdx(%d)", sensor_idx);
  SyncAeMain(sensor_idx, request_number, r_sync3a_ae_data, false);
  HAL_LLD1("- senIdx(%d)", sensor_idx);
  return true;
}

bool Sync3AWrapper::SyncAeConfig(const uint32_t& sensor_idx,
                                 const mtk_sync3a_config& r_sync3a_config) {
  HAL_LLD1("+ senIdx(%d)", sensor_idx);
  // Notice: this timing doesn't master/slaves index
  // Need
  // 1. sensor type
  AESYNC_CAM_CONFIG_PARAM_T ae_sync_cfg_param = {};
  ae_sync_cfg_param.i4SensorIdx = sensor_idx;
  ae_sync_cfg_param.i4SensorType = r_sync3a_config.sensor_type;
  ae_sync_cfg_param.is_subsample_mode = r_sync3a_config.is_subsample_mode;
  m_ae_sync_mgr->ctrl(SET_DEVICE_CONFIG_INFO,
                      reinterpret_cast<void*>(&ae_sync_cfg_param),
                      sizeof(ae_sync_cfg_param), nullptr, 0);

  HAL_LLD1("- senIdx(%d) is_subsample_mode(%d)", sensor_idx,
           r_sync3a_config.is_subsample_mode);
  return true;
}

bool Sync3AWrapper::SyncAeMain(const uint32_t& sensor_idx,
                               const uint32_t& request_number,
                               mtk_sync_mgr_ae_data& r_sync3a_ae_data,
                               bool is_do_sync) {
  HAL_LLD1("+ senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx, request_number,
           request_number);
  // Need
  // 1. Master/Slaves index
  // 2. feature mode
  // 3. zoom ratio
  mtk_sync_mgr_ae_data ae_data = r_sync3a_ae_data;
  AESYNC_CTRL_PARAM_T ae_sync_ctrl_param = {};
  ae_sync_ctrl_param.i4MasterSensorIdx = ae_data.master_idx;
  ae_sync_ctrl_param.i4MasterSensorIdxForAE = ae_data.ae_master_idx;
  ae_sync_ctrl_param.i4ZoomRatio = ae_data.zoom_ratio;
  ae_sync_ctrl_param.bNoSync = !is_do_sync;
  switch (ae_data.feature_mode) {
    case kMULTI_CAM_FEATURE_MODE_VSDOF:
      ae_sync_ctrl_param.AppType = AESYNC_APP_TYPE_STEREO;
      break;
    case kMULTI_CAM_FEATURE_MODE_DENOISE:
      ae_sync_ctrl_param.AppType = AESYNC_APP_TYPE_STEREO;
      break;
    case kMULTI_CAM_FEATURE_MODE_ZOOM:
      ae_sync_ctrl_param.AppType = AESYNC_APP_TYPE_ZOMMING;
      break;
  }
  m_ae_sync_mgr->ctrl(SET_CTRL_INFO,
                      reinterpret_cast<void*>(&ae_sync_ctrl_param),
                      sizeof(ae_sync_ctrl_param), nullptr, 0);

  AESYNC_CAM_PERFRAME_PARAM_T ae_sync_cam_param;
  // Master
  ae_sync_cam_param.i4SensorIdx = ae_data.master_idx;
  ae_sync_cam_param.i4Sync2AMode = ae_data.sync2a_mode;
  ae_sync_cam_param.bIsFrameSync = ae_data.synchw_mode;
  ae_sync_cam_param.fov_align_info = ae_data.fov_result;
  ae_sync_cam_param.i4SyncTiming = ae_data.sync3a_scenario;
  ae_sync_cam_param.i4LowFpsMode = ae_data.low_fps;
  // notify ae sync can do sync
  // because ae need on/off sensor index
  ae_sync_cam_param.bIsWorking = true;
  m_ae_sync_mgr->ctrl(SET_DEVICE_PERFRAME_INFO,
                      reinterpret_cast<void*>(&ae_sync_cam_param),
                      sizeof(ae_sync_cam_param), nullptr, 0);
  // Slave
  for (uint32_t i = 0; i < ae_data.v_slave_idx.size(); i++) {
    uint32_t local_sensor_idx = ae_data.v_slave_idx[i];
    ae_sync_cam_param.i4SensorIdx = local_sensor_idx;

    m_ae_sync_mgr->ctrl(SET_DEVICE_PERFRAME_INFO,
                        reinterpret_cast<void*>(&ae_sync_cam_param),
                        sizeof(ae_sync_cam_param), nullptr, 0);
  }

  m_ae_sync_mgr->main(sensor_idx);
  HAL_LLD1("- senIdx(%d) scenario(%d)", sensor_idx, ae_data.sync3a_scenario);
  return true;
}

bool Sync3AWrapper::SyncToneMain(
    const uint32_t& sensor_idx,
    const uint32_t& request_number,
    mtk_sync_mgr_tone_data& r_sync3a_tone_data) {
  HAL_LLD1("+ senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx, request_number,
           request_number);
  // Need
  // 1. Master/Slaves index
  tone_sync_param sync_tone_data(r_sync3a_tone_data.master_idx,
                                 r_sync3a_tone_data.v_slave_idx);
  sync_tone_data.sync2a_mode = r_sync3a_tone_data.sync2a_mode;
  sync_tone_data.sync_scenario = r_sync3a_tone_data.sync3a_scenario;
  sync_tone_data.fov_align_info = r_sync3a_tone_data.fov_result;
  sync_tone_data.ae_master_idx = r_sync3a_tone_data.ae_master_idx;
  sync_tone_data.self_sensor_idx = r_sync3a_tone_data.self_sensor_idx;

  // sync ltm mgr
  MRESULT ret __attribute__((unused)) =
      m_tone_sync_mgr->SyncLTM(sync_tone_data);

  HAL_LLD1("- senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx, request_number,
           request_number);

  return true;
}

bool Sync3AWrapper::SyncAfMain(const uint32_t& sensor_idx,
                               mtk_sync_mgr_af_data& r_sync_af_data) {
  HAL_LLD1("+ senIdx(%d),slave_size(%lu)", sensor_idx,
           r_sync_af_data.v_slave_idx.size());
  // Need
  // 1. Master/Slaves index
  // 2. feature mode
  mtk_sync_mgr_af_data af_data = r_sync_af_data;
  af_sync_ctrl_param sync_af_data = {};
  sync_af_data.master_idx = af_data.master_idx;
  sync_af_data.feature_mode = af_data.feature_mode;
  sync_af_data.sync3a_scenario = af_data.sync3a_scenario;

  // Slaves
  for (uint32_t i = 0; i < af_data.v_slave_idx.size(); i++) {
    uint32_t local_sensor_idx = af_data.v_slave_idx[i];
    sync_af_data.v_slave_idx.push_back(local_sensor_idx);
  }

  m_af_sync_mgr->main(sensor_idx, sync_af_data);

  HAL_LLD1("- senIdx(%d),M:%d,scenario(%d)", sensor_idx,
           af_data.master_idx, af_data.sync3a_scenario);
  return true;
}

void Sync3AWrapper::CollectSyncAwbData(
    const uint32_t& sensor_idx,
    mtk_sync_mgr_awb_data& r_sync3a_awb_data,
    void* pAwbSyncInput) {
  HAL_LLD1("+ senIdx(%d) pAwbSyncInput(%p)", sensor_idx, pAwbSyncInput);

  if (pAwbSyncInput != nullptr) {
    mtk_sync_mgr_awb_data awb_data = r_sync3a_awb_data;

    syncawb_mgr_awb_data* prAwbSyncInput =
        reinterpret_cast<syncawb_mgr_awb_data*>(pAwbSyncInput);
    IAeMgr::getInstance().sendAECtrl(
        sensor_idx, EAECtrl_GetAAOLineByteSize,
        reinterpret_cast<intptr_t>(
            &(prAwbSyncInput->camera_data[sensor_idx].stat_line_size)),
        NULL, NULL, NULL);

    // get CCM info
    IISP3ADataPool* pool = IISP3ADataPool::GetInstance(sensor_idx);
    data_isp data_isp_t = {};
    if (pool) {
      pool->getLastData(&data_isp_t);
    } else {
      HAL_LLE1(" GetISP3ADataPool is null");
    }
    pool = nullptr;

    for (int32_t i = 0; i < 9; i++) {
      prAwbSyncInput->camera_data[sensor_idx].ccm[i] = data_isp_t.ccm[i];
    }
  }
  HAL_LLD1("- senIdx(%d)", sensor_idx);
}

};  // namespace hal3a
};  // namespace mtk
