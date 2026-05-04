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
#define LOG_TAG "Sync3AFlowCtrl"

#include <common/include/3a_hal_log.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <v1.0/sync3a_control/Sync3AFlowCtrl.h>
// trace
#include <aaa_trace.h>

// std lib
#include <time.h>
#include <map>
#include <string>
#include <utility>
#include <memory>
#include <chrono>

#define WAIT_TIME_LIMIT_MS (100)
#define LOG_LENGTH 1024

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of ISync3AControlFlow
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ISync3AFlowCtrl* ISync3AFlowCtrl::GetInstance() {
  return Sync3AFlowCtrl::GetInstance();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of Sync3AControlFlow
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Sync3AFlowCtrl::Sync3AFlowCtrl()
    : m_user(0),
      m_sync3a_data_ctrl(nullptr),
      m_sync3a_wrapper_ctrl(nullptr),
      m_sync_life_cycle_lock(),
      m_sync_status_lock(),
      m_ready_info_lock() {}

Sync3AFlowCtrl* Sync3AFlowCtrl::GetInstance() {
  static Sync3AFlowCtrl sync3a_flow_ctrl;
  return &sync3a_flow_ctrl;
}

int32_t Sync3AFlowCtrl::Init(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  /// only call once
  if (m_user > 0) {
  } else {
    if (m_sync3a_data_ctrl == nullptr)
      m_sync3a_data_ctrl = Sync3ADataCtrl::GetInstance();
    if (m_sync3a_wrapper_ctrl == nullptr)
      m_sync3a_wrapper_ctrl = ISync3AWrapper::GetInstance();

    if (m_sync3a_data_ctrl)
      m_sync3a_data_ctrl->Init(sensor_idx);
    if (m_sync3a_wrapper_ctrl)
      m_sync3a_wrapper_ctrl->Init(sensor_idx);
  }

  m_user++;
  HAL_LLD0("done senIdx(%d) users(%d)", sensor_idx, m_user);
  return true;
}

int32_t Sync3AFlowCtrl::Uninit(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  /// only call once
  if (m_user > 0) {
    m_user--;
    if (m_user == 0) {
      if (m_sync3a_data_ctrl) {
        m_sync3a_data_ctrl->Uninit(sensor_idx);
        m_sync3a_data_ctrl = nullptr;
      }
      if (m_sync3a_wrapper_ctrl) {
        m_sync3a_wrapper_ctrl->Uninit(sensor_idx);
        m_sync3a_wrapper_ctrl = nullptr;
      }
    } else {
      HAL_LLD0("Still %d users", m_user);
    }
  }

  HAL_LLD0("done senIdx(%d) users(%d)", sensor_idx, m_user);
  return true;
}

void Sync3AFlowCtrl::Config(const uint32_t& sensor_idx,
                            const mtk_sync3a_config& r_sync3a_config) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);

  AAA_TRACE_D("sync data config");
  if (m_sync3a_data_ctrl)
    m_sync3a_data_ctrl->Config(sensor_idx, r_sync3a_config);
  AAA_TRACE_END_D;

  AAA_TRACE_D("sync wrapper config");
  if (m_sync3a_wrapper_ctrl)
    m_sync3a_wrapper_ctrl->Config(sensor_idx, r_sync3a_config);
  AAA_TRACE_END_D;

  HAL_LLD0("done senIdx(%d) isSubsampleMode(%d)", sensor_idx,
           r_sync3a_config.is_subsample_mode);
}

int32_t Sync3AFlowCtrl::StreamOn(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);

  m_alive_sensor_list.push_back(sensor_idx);

  if (m_sync3a_wrapper_ctrl)
    m_sync3a_wrapper_ctrl->StreamOn(sensor_idx);

  HAL_LLD0("done senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3AFlowCtrl::StreamOff(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  /*******************************************************************************
   * Stream off has happen two sensors or three sensors.
   * two sensors: can post "waiting sensor" only.
   * three sensors: need to consider this case
   * "cam0/2 sync -> cam2 pause -> cam0/3 sync -> cam2 streamOff"
   * So need to consider sensor index, avoid to post wrong cam.
   * If alive sensor exist one sensor, need to abort wait sensor with force.
   * Notice: Difference with pause and HandleAbortWaitingReq flow,
   * because pause doesn't have current request number.
   ******************************************************************************/
  if (m_sync3a_wrapper_ctrl)
    m_sync3a_wrapper_ctrl->StreamOff(sensor_idx);
  /// Notice: If user control sync status parameter queue, need to use lock.
  /// Find wait request number and
  /// Judge sensor_idx in master or slave of waiting sensor.
  m_sync_status_lock.lock();
  if (m_sync3a_data_ctrl)
    m_sync3a_data_ctrl->PrintSyncStatusParam();
  uint32_t wait_req_num = 0;
  bool is_exist = false;
  bool is_success_ret = false;
  bool ret = false;
  m_alive_sensor_list.remove(sensor_idx);
  if (m_sync3a_data_ctrl)
    is_exist =
        m_sync3a_data_ctrl->FindWaitReqFromSyncStatusParams(sensor_idx,
                                                            wait_req_num);
  if (is_exist) {
    is_success_ret = AbortWaitSensorInMasterSlaveReq(sensor_idx, wait_req_num);
    if (m_alive_sensor_list.size() == 1 && !is_success_ret) {
      ret = AbortWaitSensor(sensor_idx, wait_req_num);
    }
  }

  if (m_sync3a_data_ctrl) {
    m_sync3a_data_ctrl->RemoveAllSyncStatusParam(sensor_idx);
    m_sync3a_data_ctrl->RemoveDropQueueBySensorIndex(sensor_idx);
    m_sync3a_data_ctrl->StreamOff(sensor_idx);
  }

  if (m_sync3a_data_ctrl)
    m_sync3a_data_ctrl->PrintSyncStatusParam();
  HAL_LLD0("done senIdx(%d) ret(%d/%d/%d) aliveSensorSize(%lu) "
           "RemoveAllSyncStatusParam and RemoveDropQueueBySensorIndex",
           sensor_idx, is_exist, is_success_ret, ret,
           m_alive_sensor_list.size());

  m_sync_status_lock.unlock();

  /// Alignment
  RemoveSingleCalcReadyInfoBySensor(sensor_idx);
  return true;
}

int32_t Sync3AFlowCtrl::Pause(const uint32_t& sensor_idx,
                              const uint32_t& request_number) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);
  /*******************************************************************************
   * Stream off has happen two sensors or three sensors.
   * two sensors: can post "waiting sensor" only.
   * three sensors: need to consider this case
   * "cam0/2 sync -> cam2 pause -> cam0/3 sync -> cam2 streamOff"
   * So need to consider sensor index, avoid to post wrong cam.
   ******************************************************************************/
  if (m_sync3a_wrapper_ctrl)
    m_sync3a_wrapper_ctrl->Pause(sensor_idx);

  HandleAbortWaitingReq(sensor_idx, request_number);

  /// Need to lock when control sync status parameter queue.
  m_sync_status_lock.lock();
  if (m_sync3a_data_ctrl) {
    m_sync3a_data_ctrl->RemoveCtrlXInfoOfSyncStatusParam(sensor_idx,
                                                        request_number);
  }
  m_sync_status_lock.unlock();

  HAL_LLD1("done senIdx(%d) RemoveCtrlXInfoOfSyncStatusParam", sensor_idx);
  return true;
}

int32_t Sync3AFlowCtrl::Resume(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_sync_life_cycle_lock);

  if (m_sync3a_wrapper_ctrl)
    m_sync3a_wrapper_ctrl->Resume(sensor_idx);
  HAL_LLD1("done senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3AFlowCtrl::Sync2A(const uint32_t& sensor_idx,
                               const mtk_sync3a_control_info& r_ctrl_info,
                               const uint32_t& request_number) {
  char tmp_string[LOG_LENGTH] = {"\0"};
  char log_string[LOG_LENGTH] = {"\0"};
  if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
    HAL_LLE1("memset error");
  const uint32_t& sync2a_mode = r_ctrl_info.sync2a_mode;
  const uint32_t& req_num = request_number;
  HAL_LLD1("+ senIdx(%d) ReqNum(#%#x/#%d) sync2aMode(%d)", sensor_idx, req_num,
           req_num, sync2a_mode);
  /*******************************************************************************
   * 1. Judge sync2a mode (ex: sync mode/alignment mode)
   * 2. Set control info to save sync status parameters queue when sync mode.
   * 3. Remove sync status parameters queue according to time stamp when sync mode.
   ******************************************************************************/
  if (sync2a_mode == kSYNC2A_MODE_ALIGN) {
    /// check sensor already do single calculation
    uint32_t ready_info = true;
    AddSingleCalcReadyInfo(sensor_idx, ready_info);
    if (snprintf(tmp_string, sizeof(tmp_string),
        "AddSingleCalcReadyInfo ") < 0) {
      HAL_LLE1("snprintf failed error(%s)", strerror(errno));
    }
    AlignmentMode(sensor_idx, r_ctrl_info, request_number);
  } else if (sync2a_mode == kSYNC2A_MODE_SYNC) {
    SyncMode(sensor_idx, r_ctrl_info, request_number);
    if (m_sync3a_data_ctrl) {
      m_sync3a_data_ctrl->RemoveSyncStatusParamTimeStamp(sensor_idx,
          request_number);
      if (snprintf(tmp_string, sizeof(tmp_string),
          "RemoveSyncStatusParam ") < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
    }
  }
  if (!strncat(log_string, tmp_string,
               sizeof(log_string) - strlen(log_string) - 1))
    HAL_LLE1("strncat error");
  HAL_LLD1("- senIdx(%d) ReqNum(#%#x/#%d) sync2aMode(%d) %s",
           sensor_idx, request_number, request_number, sync2a_mode, log_string);
  return true;
}

int32_t Sync3AFlowCtrl::SyncAF(const uint32_t& sensor_idx,
                               const mtk_sync3a_control_info& r_ctrl_info,
                               const uint32_t& request_number) {
  HAL_LLD1("+ senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx, request_number,
           request_number);
  mtk_sync3a_config r_sync3a_config = {};
  mtk_sync_mgr_af_data sync_af_data = {};
  // judge is support af, then push support af master/slaves
  if (m_sync3a_data_ctrl) {
    m_sync3a_data_ctrl->GetConfig(r_ctrl_info.master_idx, r_sync3a_config);
    sync_af_data.feature_mode = r_sync3a_config.feature_mode;
    if (r_sync3a_config.af_support)
      sync_af_data.master_idx = r_ctrl_info.master_idx;
  }

  for (uint32_t i = 0; i < r_ctrl_info.v_slave_idx.size(); i++) {
    uint32_t local_sensor_idx = r_ctrl_info.v_slave_idx[i];
    if (m_sync3a_data_ctrl) {
      m_sync3a_data_ctrl->GetConfig(local_sensor_idx, r_sync3a_config);
      if (r_sync3a_config.af_support)
        sync_af_data.v_slave_idx.push_back(local_sensor_idx);
    }
  }

  sync_af_data.sync3a_scenario = r_ctrl_info.sync3a_scenario;
  if (m_sync3a_wrapper_ctrl)
    m_sync3a_wrapper_ctrl->SyncAfMain(sensor_idx, sync_af_data);

  HAL_LLD1("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t
Sync3AFlowCtrl::Sync2ASetting(const uint32_t& sensor_idx,
                              const mtk_sync3a_control_info& r_ctrl_info,
                              const uint32_t& request_number) {
  /// note: sensor_idx is slave, because slave need to reference master data.
  HAL_LLD1("+ senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx, request_number,
           request_number);
  const uint32_t& sync2a_mode = r_ctrl_info.sync2a_mode;
  const uint32_t& syncaf_mode = r_ctrl_info.syncaf_mode;

  /// reset ready info of sensor index
  uint32_t ready_info = false;
  SetSingleCalcReadyInfoBySensor(sensor_idx, ready_info);

  // Judge sync2a mode
  if (sync2a_mode == kSYNC2A_MODE_ALIGN) {
    AlignmentMode(sensor_idx, r_ctrl_info, request_number);
  }
  /// Judge syncAF mode
  if (syncaf_mode == kSYNCAF_MODE_ON) {
    SyncAF(sensor_idx, r_ctrl_info, request_number);
  }

  HAL_LLD1("- senIdx(%d) ReqNum(#%#x/#%d)",
           sensor_idx, request_number, request_number);
  return 0;
}

void Sync3AFlowCtrl::HandleAbortWaitingReq(const uint32_t& sensor_idx,
                                           const uint32_t& request_number) {
  /*******************************************************************************
   * 0. Need to lock when control sync status parameter queue.
   * 1. find waiting request numbers to handle sync status params.
   * 2. Need to abort wait sensor if wait request number less than
   *    request number and the same master or slave of caller sensor index.
   * 3. check request number is in status params queue or not.
   ******************************************************************************/
  m_sync_status_lock.lock();
  char tmp_string[LOG_LENGTH] = {"\0"};
  char log_string[LOG_LENGTH] = {"\0"};
  uint32_t wait_req_num = 0;
  bool is_exist = false;
  bool is_success_ret = false;
  if (m_sync3a_data_ctrl)
    is_exist = m_sync3a_data_ctrl->FindWaitReqFromSyncStatusParams(sensor_idx,
                  wait_req_num);

  if (is_exist) {
    if (wait_req_num <= request_number)
      is_success_ret = AbortWaitSensorInMasterSlaveReq(sensor_idx,
                                                       wait_req_num);
  }

  if (m_sync3a_data_ctrl) {
    std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status =
        m_sync3a_data_ctrl->GetSyncStatusParam(sensor_idx, request_number);
    if (sp_sync_status == nullptr) {
      if (snprintf(tmp_string, sizeof(tmp_string), "AddDropQue") < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
      if (!strncat(log_string, tmp_string,
              sizeof(log_string) - strlen(log_string) - 1))
        HAL_LLE1("strncat error");
      if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
        HAL_LLE1("memset error");
      m_sync3a_data_ctrl->AddDropQueue(sensor_idx, request_number);
    }
  }
  HAL_LLD1("senIdx:%d ReqNum:#%#x(#%d) WaitReqNum:#%#x(#%d) IsExist:%d "
           "IsSuccess:%d %s", sensor_idx, request_number, request_number,
           wait_req_num, wait_req_num, is_exist, is_success_ret, log_string);
  m_sync_status_lock.unlock();
}

///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
///  Synchronize mode interface
///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void Sync3AFlowCtrl::SetSyncCtrlParams(
    const uint32_t& sensor_idx,
    const mtk_sync3a_control_info& r_ctrl_info) {
  /*******************************************************************************
   * Control params be set to queue of data control class.
   * Collect control mgr information.
   * SetSyncStatusParam sets according to synchronize mode.
   ******************************************************************************/
  char tmp_string[LOG_LENGTH] = {"\0"};
  char log_string[LOG_LENGTH] = {"\0"};
  if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
    HAL_LLE1("memset error");
  const uint32_t& sync2a_mode = r_ctrl_info.sync2a_mode;
  const uint32_t& req_num = r_ctrl_info.request_number;
  const uint32_t& SyncModeCnt = r_ctrl_info.sync_mode_count;

  if (m_sync3a_data_ctrl && sync2a_mode == kSYNC2A_MODE_SYNC) {
    mtk_sync3a_ctrl_mgr_info ctrl_mgr_info = {};
    PrepareCtrlMgrInfo(sensor_idx, r_ctrl_info, ctrl_mgr_info);
    std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status =
      m_sync3a_data_ctrl->GetSyncStatusParam(sensor_idx, req_num);
    if (sp_sync_status == nullptr) {
      sp_sync_status = m_sync3a_data_ctrl->SetSyncStatusParam(sensor_idx,
          r_ctrl_info, ctrl_mgr_info);
      if (snprintf(tmp_string, sizeof(tmp_string),
          "SetSyncStatusParam SpSyncStatus:nullptr") < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
    } else {
      sp_sync_status->ctrl_info[sensor_idx] = r_ctrl_info;
      sp_sync_status->ctrl_mgr_info[sensor_idx] = ctrl_mgr_info;
      if (snprintf(tmp_string, sizeof(tmp_string),
          "SpSyncStatus: is exist and save CtrlXInfo to queue") < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
    }
  }
  if (!strncat(log_string, tmp_string,
               sizeof(log_string) - strlen(log_string) - 1))
    HAL_LLE1("strncat error");
  HAL_LLD1("done senIdx(%d) ReqNum(#%#x/#%d) sync2aMode(%d) %s",
           sensor_idx, req_num, req_num, sync2a_mode, log_string);
}

bool Sync3AFlowCtrl::SyncMode(const uint32_t& sensor_idx,
                              const mtk_sync3a_control_info& r_ctrl_info,
                              const uint32_t& request_number) {
  /*******************************************************************************
   * 1. check drop request number queue.
   * 2. check request number is exist in sync mode status params queue or not.
   * 3. find waiting request numbers to judge request number case.
   * case1: first request number.
   *        Need to sync and notify waiting.
   * case2: (1) current request number < wait request number. Don't sync and
   * notify finish
   *        (2) suspend: current request number >= wait request number.
   *                     current request number be notified finish.
   * case3: current request number > wait request number and wait request number
   *        is waiting
   *        Need to sync and notify finish of wait request number,
   *        notify waiting of current request number
   * case4: normal flow.
   *        Need to sync. wait or post
   * 4. Prepare sync data before unlock. Because has racing condition.
   ******************************************************************************/
  const uint32_t& cur_req_num = request_number;
  HAL_LLD1("+ senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx, cur_req_num,
           cur_req_num);
  bool ret = false;
  char tmp_string[LOG_LENGTH] = {"\0"};
  char log_string[LOG_LENGTH] = {"\0"};
  mtk_sync_mgr_ae_data sync_ae_data = {};
  mtk_sync_mgr_awb_data sync_awb_data = {};
  mtk_sync_mgr_tone_data sync_tone_data = {};
  std::unique_lock<std::mutex> condition_lk(m_sync_status_lock);
  SetSyncCtrlParams(sensor_idx, r_ctrl_info);
  std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status_cur =
            m_sync3a_data_ctrl->GetSyncStatusParam(sensor_idx, cur_req_num);

  if (sp_sync_status_cur == nullptr) {
    HAL_LLE1("done senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx,
             cur_req_num, cur_req_num);
    return ret;
  }

  /// handle drop request number item
  HandleDropReq(sensor_idx, cur_req_num, sp_sync_status_cur);

  /// find waiting request numbers to judge request number case
  uint32_t wait_req_num = 0;
  bool is_exist =
      m_sync3a_data_ctrl->FindWaitReqFromSyncStatusParams(sensor_idx,
          wait_req_num);

  /// avoid residual request to wait when one sensor alive and others streamOff
  if (m_alive_sensor_list.size() < 2) {
    HAL_LLE1("done senIdx(%d) ReqNum(#%#x/#%d) aliveSensorSize(%lu)",
             sensor_idx, cur_req_num, cur_req_num, m_alive_sensor_list.size());
    return ret;
  }

  if (snprintf(tmp_string, sizeof(tmp_string),
               "senIdx:%d CurReqNum:#%#x(#%d) IsExist:%d WaitReqNum:#%#x(#%d) "
               "CurCond:%d",
               sensor_idx, cur_req_num, cur_req_num, is_exist, wait_req_num,
               wait_req_num, sp_sync_status_cur->sync3a_Condition) < 0) {
    HAL_LLE1("snprintf failed error(%s)", strerror(errno));
  }
  if (!strncat(log_string, tmp_string,
               sizeof(log_string) - strlen(log_string) - 1))
    HAL_LLE1("strncat error");
  if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
    HAL_LLE1("memset error");

  if (!is_exist) {
    /// case1: first request number. Need to sync and notify waiting.
    uint32_t waiting_count = sp_sync_status_cur->waiting_sensors_list.size();

    if (waiting_count == 0) {
      if (sp_sync_status_cur->sync3a_Condition != kSYNC3A_CONDITION_FINISH) {
        HAL_LLD1("Waiting... Case1:FirstReq(+): %s->%d PushCurWaitSenIdx(%d)",
                 log_string, kSYNC3A_CONDITION_WAIT, sensor_idx);

        sp_sync_status_cur->waiting_sensors_list.emplace_back(sensor_idx);
        sp_sync_status_cur->sync3a_Condition = kSYNC3A_CONDITION_WAIT;
        PrepareSyncData(sensor_idx, sp_sync_status_cur, sync_ae_data,
                  sync_awb_data, sync_tone_data);
        std::cv_status wait_result = std::cv_status::no_timeout;
        wait_result = sp_sync_status_cur->sync_cv.wait_for(
          condition_lk, std::chrono::milliseconds(WAIT_TIME_LIMIT_MS));

        if (wait_result == std::cv_status::timeout)
          HandleWaitTimeout(sensor_idx, sp_sync_status_cur);
        /// handle no sync item when sync condition is finish case.
        if (sp_sync_status_cur->sync3a_Condition ==
            kSYNC3A_CONDITION_FINISH) {
          if (m_sync3a_wrapper_ctrl)
            m_sync3a_wrapper_ctrl->NotifyAENoSync(sensor_idx, cur_req_num,
                                                  sync_ae_data);
          HAL_LLD1("Waiting... Case1:FirstReq(-) Wait-HandleNoSync");
        }
        condition_lk.unlock();
      } else if (sp_sync_status_cur->sync3a_Condition ==
                 kSYNC3A_CONDITION_FINISH) {
        /// handle no sync item when sync condition is finish case.
        /// for initial request timing
        PrepareSyncData(sensor_idx, sp_sync_status_cur, sync_ae_data,
                  sync_awb_data, sync_tone_data);
        if (m_sync3a_wrapper_ctrl)
            m_sync3a_wrapper_ctrl->NotifyAENoSync(sensor_idx, cur_req_num,
                                                  sync_ae_data);
        condition_lk.unlock();
        HAL_LLD1("Waiting... Case1:FirstReq(-) NonWait-HandleNoSync");
      }

      if (sp_sync_status_cur->sync3a_Condition == kSYNC3A_CONDITION_POST)
        HAL_LLD1("Waiting... Case1:FirstReq(-)");
    }
  } else {
    std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status_wait =
    m_sync3a_data_ctrl->GetSyncStatusParam(sensor_idx, wait_req_num);
    if (cur_req_num < wait_req_num) {
      /// case2: current request number < wait request number.
      HAL_LLD1("Finishing... Case2:FinishReq(CMP Cond): %s->%d "
               "ClearCurWaitSenIdx",
               log_string, kSYNC3A_CONDITION_FINISH);
      sp_sync_status_cur->waiting_sensors_list.clear();
      sp_sync_status_cur->sync3a_Condition = kSYNC3A_CONDITION_FINISH;
      if (sp_sync_status_cur->sync3a_Condition == kSYNC3A_CONDITION_FINISH) {
        PrepareSyncData(sensor_idx, sp_sync_status_cur, sync_ae_data,
                  sync_awb_data, sync_tone_data);
        if (m_sync3a_wrapper_ctrl)
            m_sync3a_wrapper_ctrl->NotifyAENoSync(sensor_idx, cur_req_num,
                                                  sync_ae_data);
      }
      condition_lk.unlock();
      HAL_LLD1("Finishing... Case2:FinishReq(-) NonWait-HandleNoSync");
    } else if (cur_req_num > wait_req_num) {
      /// case3: current request number > wait request number
      {
        if (sp_sync_status_wait) {
          std::string wait_sensor_list = "";
          CollectVectorLog(sp_sync_status_wait->waiting_sensors_list,
                           wait_sensor_list);
          HAL_LLD1("Notify... Case3:WaitingReq(CMP Cond): %s "
                   "ClearWaitWaitSenIdx WaitCond(%d->%d) WaitSensorList(%s)",
                   log_string, sp_sync_status_wait->sync3a_Condition,
                   kSYNC3A_CONDITION_FINISH, wait_sensor_list.c_str());
          sp_sync_status_wait->waiting_sensors_list.clear();
          sp_sync_status_wait->sync3a_Condition = kSYNC3A_CONDITION_FINISH;
          sp_sync_status_wait->sync_cv.notify_all();
        }
      }
      {
        HAL_LLD1("Waiting... Case3:WaitingReq(+): %s->%d PushCurWaitSenIdx(%d)",
                 log_string, kSYNC3A_CONDITION_WAIT, sensor_idx);

        sp_sync_status_cur->waiting_sensors_list.emplace_back(sensor_idx);
        sp_sync_status_cur->sync3a_Condition = kSYNC3A_CONDITION_WAIT;
        PrepareSyncData(sensor_idx, sp_sync_status_cur, sync_ae_data,
                        sync_awb_data, sync_tone_data);

        std::cv_status wait_result = std::cv_status::no_timeout;
        wait_result = sp_sync_status_cur->sync_cv.wait_for(
          condition_lk, std::chrono::milliseconds(WAIT_TIME_LIMIT_MS));

        if (wait_result == std::cv_status::timeout)
          HandleWaitTimeout(sensor_idx, sp_sync_status_cur);
        /// handle no sync item when sync condition is finish case.
        if (sp_sync_status_cur->sync3a_Condition ==
            kSYNC3A_CONDITION_FINISH) {
          if (m_sync3a_wrapper_ctrl)
            m_sync3a_wrapper_ctrl->NotifyAENoSync(sensor_idx, cur_req_num,
                                                  sync_ae_data);
          HAL_LLD1("Waiting... Case3:WaitingReq(-) Wait-HandleNoSync");
        }
        if (sp_sync_status_cur->sync3a_Condition == kSYNC3A_CONDITION_POST)
          HAL_LLD1("Waiting... Case3:WaitingReq(-)");
        condition_lk.unlock();
      }
    } else {
      /// case4: normal flow.
      sp_sync_status_cur->waiting_sensors_list.emplace_back(sensor_idx);
      uint32_t sync_mode_count = 0;
      bool ret = GetSyncModeCount(sensor_idx, sp_sync_status_cur,
                                  sync_mode_count);

      std::string wait_sensor_list = "";
      CollectVectorLog(sp_sync_status_wait->waiting_sensors_list,
                       wait_sensor_list);
      if (sp_sync_status_cur->waiting_sensors_list.size() ==
          sync_mode_count) {
        /// post case
        HAL_LLD1("Notify... Case4:NormalReq(CMP Cond): %s->%d "
                 "WaitSensorList(%s) ClearWaitWaitSenIdx",
                 log_string, kSYNC3A_CONDITION_POST, wait_sensor_list.c_str());
        sp_sync_status_cur->sync3a_Condition = kSYNC3A_CONDITION_POST;
        sp_sync_status_cur->waiting_sensors_list.clear();
        PrepareSyncData(sensor_idx, sp_sync_status_cur, sync_ae_data,
                        sync_awb_data, sync_tone_data);
        if (m_sync3a_wrapper_ctrl)
          m_sync3a_wrapper_ctrl->SyncCalc(sensor_idx, cur_req_num,
                                          sync_ae_data, sync_tone_data);
        condition_lk.unlock();
        sp_sync_status_cur->sync_cv.notify_all();
      } else {
        /// wait case
        HAL_LLD1("Waiting... Case4:NormalReq(+): %s->%d PushCurWaitSenIdx(%d)"
                 "WaitSensorList(%s) syncModeCnt(%d)",
                 log_string, kSYNC3A_CONDITION_WAIT, sensor_idx,
                 wait_sensor_list.c_str(), sync_mode_count);
        sp_sync_status_cur->sync3a_Condition = kSYNC3A_CONDITION_WAIT;
        PrepareSyncData(sensor_idx, sp_sync_status_cur, sync_ae_data,
                  sync_awb_data, sync_tone_data);

        std::cv_status wait_result = std::cv_status::no_timeout;
        wait_result = sp_sync_status_cur->sync_cv.wait_for(
          condition_lk, std::chrono::milliseconds(WAIT_TIME_LIMIT_MS));

        if (wait_result == std::cv_status::timeout)
          HandleWaitTimeout(sensor_idx, sp_sync_status_cur);
        /// handle no sync item when sync condition is finish case.
        if (sp_sync_status_cur->sync3a_Condition ==
            kSYNC3A_CONDITION_FINISH) {
          if (m_sync3a_wrapper_ctrl)
            m_sync3a_wrapper_ctrl->NotifyAENoSync(sensor_idx, cur_req_num,
                                                  sync_ae_data);
          HAL_LLD1("Waiting... Case4:NormalReq(-) Wait-HandleNoSync");
        }
        if (sp_sync_status_cur->sync3a_Condition == kSYNC3A_CONDITION_POST)
          HAL_LLD1("Waiting..., Case4:NormalReq(-)");
        condition_lk.unlock();
      }
    }
  }
  HAL_LLD1("- senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx, request_number,
           request_number);
  return ret;
}

bool Sync3AFlowCtrl::FindWaitSensorMaterSlave(const uint32_t& sensor_idx,
    std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status,
    uint32_t& master_idx, std::vector<uint32_t>& v_slave_idx) {
  bool ret = false;
  if (sp_sync_status == nullptr) {
    return ret;
  }
  if (sp_sync_status->sync3a_Condition == kSYNC3A_CONDITION_WAIT) {
    if (sp_sync_status->waiting_sensors_list.size() > 0) {
      /// get first wait sensor, because sensors have the same control info
      uint32_t& wait_sensor_idx = sp_sync_status->waiting_sensors_list.at(0);
      map_ctrl_info_t& ctrl_info = sp_sync_status->ctrl_info;
      map_ctrl_info_it iter = ctrl_info.find(wait_sensor_idx);
      if (iter != ctrl_info.end()) {
        ret = true;
        master_idx = iter->second.master_idx;
        v_slave_idx = iter->second.v_slave_idx;
      }
    }
  }
  std::string slave_list = "";
  CollectVectorLog(v_slave_idx, slave_list);
  HAL_LLD1("senIdx(%d) ReqNum(#%#x/#%d) IsExist(%d) M(%d) S(%s)", sensor_idx,
           sp_sync_status->request_number, sp_sync_status->request_number, ret,
           master_idx, slave_list.c_str());
  return ret;
}

bool Sync3AFlowCtrl::FindSensorMaterSlave(const uint32_t& sensor_idx,
    std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status,
    uint32_t& master_idx, std::vector<uint32_t>& v_slave_idx) {
  bool ret = false;
  if (sp_sync_status == nullptr) {
    return ret;
  }
  map_ctrl_info_t& ctrl_info = sp_sync_status->ctrl_info;
  map_ctrl_info_it iter = ctrl_info.find(sensor_idx);
  if (iter != ctrl_info.end()) {
    ret = true;
    master_idx = iter->second.master_idx;
    v_slave_idx = iter->second.v_slave_idx;
  }

  std::string slave_list = "";
  CollectVectorLog(v_slave_idx, slave_list);
  HAL_LLD1("senIdx(%d) ReqNum(#%#x/#%d) IsExist(%d) M(%d) S(%s)",
           sensor_idx, sp_sync_status->request_number,
           sp_sync_status->request_number, ret, master_idx,
           slave_list.c_str());
  return ret;
}

bool Sync3AFlowCtrl::AbortWaitSensorInMasterSlaveReq(const uint32_t& sensor_idx,
    const uint32_t& request_number) {
  char tmp_string[LOG_LENGTH] = {"\0"};
  char log_string[LOG_LENGTH] = {"\0"};
  bool ret = false;
  std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status =
      m_sync3a_data_ctrl->GetSyncStatusParam(sensor_idx, request_number);
  if (sp_sync_status == nullptr) {
    return ret;
  }

  uint32_t master_idx = 0;
  std::vector<uint32_t> v_slave_idx;
  bool is_exist = FindWaitSensorMaterSlave(sensor_idx, sp_sync_status,
                                           master_idx,
                                           v_slave_idx);
  std::string slave_list = "";
  CollectVectorLog(v_slave_idx, slave_list);

  if (snprintf(tmp_string, sizeof(tmp_string), "IsExist(%d) M(%d) S(%s) ",
               is_exist, master_idx, slave_list.c_str()) < 0) {
    HAL_LLE1("snprintf failed error(%s)", strerror(errno));
  }
  if (!strncat(log_string, tmp_string,
          sizeof(log_string) - strlen(log_string) - 1))
    HAL_LLE1("strncat error");
  if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
    HAL_LLE1("memset error");

  if (is_exist) {
    std::vector<uint32_t>::iterator it = std::find(v_slave_idx.begin(),
                                                    v_slave_idx.end(),
                                                    sensor_idx);
    if (sensor_idx == master_idx || it != v_slave_idx.end()) {
      std::string wait_sensor_list = "";
      CollectVectorLog(sp_sync_status->waiting_sensors_list, wait_sensor_list);
      if (snprintf(tmp_string, sizeof(tmp_string), "Notify... "
                   "Cond(%d->%d) WaitSensorList(%s) ClearWaitSenIdx",
                   sp_sync_status->sync3a_Condition, kSYNC3A_CONDITION_FINISH,
                   wait_sensor_list.c_str()) < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
      if (!strncat(log_string, tmp_string,
              sizeof(log_string) - strlen(log_string) - 1))
        HAL_LLE1("strncat error");
      if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
        HAL_LLE1("memset error");
      ret = true;
      sp_sync_status->waiting_sensors_list.clear();
      sp_sync_status->sync3a_Condition = kSYNC3A_CONDITION_FINISH;
      sp_sync_status->sync_cv.notify_all();
    }
  }
  HAL_LLD1("senIdx(%d) ReqNum(#%#x/#%d) ret(%d) %s", sensor_idx, request_number,
           request_number, ret, log_string);
  return ret;
}

bool Sync3AFlowCtrl::AbortWaitSensor(const uint32_t& sensor_idx,
    const uint32_t& request_number) {
  char tmp_string[LOG_LENGTH] = {"\0"};
  char log_string[LOG_LENGTH] = {"\0"};
  bool ret = false;
  std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status =
      m_sync3a_data_ctrl->GetSyncStatusParam(sensor_idx, request_number);
  if (sp_sync_status == nullptr) {
    return ret;
  }

  if (memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
    HAL_LLE1("memset error");
  std::string wait_sensor_list = "";
  CollectVectorLog(sp_sync_status->waiting_sensors_list, wait_sensor_list);
  if (snprintf(tmp_string, sizeof(tmp_string), "Notify... "
                "Cond(%d->%d) WaitSensorList(%s) ClearWaitSenIdx",
                sp_sync_status->sync3a_Condition, kSYNC3A_CONDITION_FINISH,
                wait_sensor_list.c_str()) < 0) {
    HAL_LLE1("snprintf failed error(%s)", strerror(errno));
  }
  if (!strncat(log_string, tmp_string,
          sizeof(log_string) - strlen(log_string) - 1))
    HAL_LLE1("strncat error");
  ret = true;
  sp_sync_status->waiting_sensors_list.clear();
  sp_sync_status->sync3a_Condition = kSYNC3A_CONDITION_FINISH;
  sp_sync_status->sync_cv.notify_all();

  HAL_LLD1("senIdx(%d) ReqNum(#%#x/#%d) ret(%d) %s", sensor_idx, request_number,
           request_number, ret, log_string);
  return ret;
}

void Sync3AFlowCtrl::HandleDropReq(const uint32_t& sensor_idx,
    const uint32_t& request_number,
    std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status) {
  /// check drop queue and handle sync mode status params
  char tmp_string[LOG_LENGTH] = {"\0"};
  char log_string[LOG_LENGTH] = {"\0"};
  uint32_t master_idx = 0;
  std::vector<uint32_t> v_slave_idx;
  bool is_find_MS = FindSensorMaterSlave(sensor_idx, sp_sync_status,
                                          master_idx, v_slave_idx);

  std::string slave_list = "";
  CollectVectorLog(v_slave_idx, slave_list);
  std::string wait_sensor_list = "";
  if (sp_sync_status)
    CollectVectorLog(sp_sync_status->waiting_sensors_list, wait_sensor_list);

  std::vector<std::pair<uint32_t, uint32_t>> drop_req;
  bool is_exist_drop = 0;
  if (m_sync3a_data_ctrl)
    is_exist_drop = m_sync3a_data_ctrl->GetDropQueue(drop_req);

  if (snprintf(tmp_string, sizeof(tmp_string),
               "senIdx(%d) ReqNum(#%#x/#%d) IsExistDrop(%d) IsFindMS(%d) "
              "M(%d) S(%s) ", sensor_idx, request_number, request_number,
              is_exist_drop, is_find_MS, master_idx, slave_list.c_str()) < 0) {
    HAL_LLE1("snprintf failed error(%s)", strerror(errno));
  }
  if (!strncat(log_string, tmp_string,
               sizeof(log_string) - strlen(log_string) - 1))
    HAL_LLE1("strncat error");

  if (is_exist_drop) {
    for (uint32_t i = 0; i < drop_req.size(); i++) {
      std::pair <uint32_t, uint32_t>& drop_item = drop_req.at(i);
      uint32_t drop_req_num = drop_item.second;
      uint32_t drop_sendor_idx = drop_item.first;
      std::vector<uint32_t>::iterator it = std::find(v_slave_idx.begin(),
                                                v_slave_idx.end(),
                                                drop_sendor_idx);
      if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
        HAL_LLE1("memset error");
      if (snprintf(tmp_string, sizeof(tmp_string),
          "dropSenIdx(%d) DropReqNum:#%#x(#%d) ", drop_sendor_idx, drop_req_num,
          drop_req_num) < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
      if (!strncat(log_string, tmp_string,
              sizeof(log_string) - strlen(log_string) - 1))
        HAL_LLE1("strncat error");

      if ( drop_req_num >= request_number ) {
        if (is_find_MS &&
           (drop_sendor_idx == master_idx || it != v_slave_idx.end())) {
          if (sp_sync_status) {
            if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
              HAL_LLE1("memset error");
            if (snprintf(tmp_string, sizeof(tmp_string),
                "Cond(%d->kSYNC3A_CONDITION_FINISH(%d)) WaitSensorList(%s) "
                "ClearWaitWaitSenIdx ",
                sp_sync_status->sync3a_Condition, kSYNC3A_CONDITION_FINISH,
                wait_sensor_list.c_str()) < 0) {
              HAL_LLE1("snprintf failed error(%s)", strerror(errno));
            }
            if (!strncat(log_string, tmp_string,
                    sizeof(log_string) - strlen(log_string) - 1))
              HAL_LLE1("strncat error");
            sp_sync_status->waiting_sensors_list.clear();
            sp_sync_status->sync3a_Condition = kSYNC3A_CONDITION_FINISH;
          } else {
            HAL_LLE1("senIdx(%d) ReqNum(#%#x/#%d) not in status params queue",
                    sensor_idx, request_number, request_number);
          }
        }
      }
      if (drop_req_num <= request_number) {
        if (!memset(tmp_string, 0, sizeof(char) * LOG_LENGTH))
          HAL_LLE1("memset error");
        if (snprintf(tmp_string, sizeof(tmp_string),
            "RemoveDropQue ") < 0) {
          HAL_LLE1("snprintf failed error(%s)", strerror(errno));
        }
        if (!strncat(log_string, tmp_string,
                sizeof(log_string) - strlen(log_string) - 1))
          HAL_LLE1("strncat error");
        m_sync3a_data_ctrl->RemoveDropQueue(drop_sendor_idx, drop_req_num);
      }
    }
  }
  HAL_LLD1("%s", log_string);
}

bool Sync3AFlowCtrl::GetSyncModeCount(const uint32_t& sensor_idx,
    std::shared_ptr<mtk_sync_ctrl_status> const& sp_sync_status,
    uint32_t& sync_mode_count) {
  bool ret = false;
  if (sp_sync_status) {
    ret = true;
    sync_mode_count =
        sp_sync_status->ctrl_info[sensor_idx].sync_mode_count;
  }
  return ret;
}

void Sync3AFlowCtrl::PrepareSyncData(const uint32_t& sensor_idx,
    std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status,
    mtk_sync_mgr_ae_data& sync_ae_data,
    mtk_sync_mgr_awb_data& sync_awb_data,
    mtk_sync_mgr_tone_data& sync_tone_data) {
  mtk_sync3a_control_info& ctrl_info_self =
      sp_sync_status->ctrl_info[sensor_idx];
  uint32_t& master_idx = ctrl_info_self.master_idx;
  std::vector<uint32_t>& v_slave_idx = ctrl_info_self.v_slave_idx;
  mtk_sync3a_ctrl_mgr_info ctrl_mgr_info_self = {};
  mtk_sync3a_ctrl_mgr_info ctrl_mgr_info_master = {};
  mtk_sync3a_ctrl_mgr_info ctrl_mgr_info_slave = {};
  mtk_sync3a_config config_self = {};
  mtk_sync3a_config config_master = {};
  mtk_sync3a_config config_slave = {};
  m_sync3a_data_ctrl->GetConfig(sensor_idx, config_self);
  m_sync3a_data_ctrl->GetConfig(master_idx, config_master);
  ctrl_mgr_info_self = sp_sync_status->ctrl_mgr_info[sensor_idx];
  ctrl_mgr_info_master = sp_sync_status->ctrl_mgr_info[master_idx];

  // AE mgr data
  sync_ae_data.master_idx      = ctrl_info_self.master_idx;
  sync_ae_data.ae_master_idx   = ctrl_info_self.ae_master_idx;
  sync_ae_data.sync2a_mode     = ctrl_info_self.sync2a_mode;
  sync_ae_data.synchw_mode     = ctrl_info_self.synchw_mode;
  sync_ae_data.zoom_ratio      = ctrl_info_self.zoom_ratio;
  sync_ae_data.fov_result      = ctrl_info_self.fov_result;
  sync_ae_data.low_fps         = ctrl_info_self.low_fps;
  sync_ae_data.opt             = ctrl_mgr_info_self.opt;
  sync_ae_data.sync3a_scenario = ctrl_mgr_info_self.sync3a_scenario;
  sync_ae_data.feature_mode    = config_self.feature_mode;
  sync_ae_data.v_sensor_type.push_back(config_master.sensor_type);

  // AWB mgr data
  sync_awb_data.master_idx      = ctrl_info_self.master_idx;
  sync_awb_data.awb_master_idx  = ctrl_info_self.awb_master_idx;
  sync_awb_data.sync2a_mode     = ctrl_info_self.sync2a_mode;
  sync_awb_data.fov_result      = ctrl_info_self.fov_result;
  sync_awb_data.low_fps         = ctrl_info_self.low_fps;
  sync_awb_data.feature_mode    = config_self.feature_mode;
  sync_awb_data.opt             = ctrl_mgr_info_self.opt;
  sync_awb_data.sync3a_scenario = ctrl_mgr_info_self.sync3a_scenario;


  // TONE mgr data
  sync_tone_data.self_sensor_idx = sensor_idx;
  sync_tone_data.ae_master_idx   = ctrl_info_self.ae_master_idx;
  sync_tone_data.master_idx   = ctrl_info_self.master_idx;
  sync_tone_data.fov_result   = ctrl_info_self.fov_result;
  sync_tone_data.sync2a_mode  = ctrl_info_self.sync2a_mode;
  sync_tone_data.feature_mode = config_self.feature_mode;

  for (uint32_t i = 0; i < v_slave_idx.size(); i++) {
    uint32_t local_sensor_idx = v_slave_idx[i];
    if (m_sync3a_data_ctrl) {
      ctrl_mgr_info_slave = sp_sync_status->ctrl_mgr_info[local_sensor_idx];
      m_sync3a_data_ctrl->GetConfig(local_sensor_idx, config_slave);
    }
    // AE mgr data
    sync_ae_data.v_slave_idx.push_back(local_sensor_idx);
    sync_ae_data.v_sensor_type.push_back(config_slave.sensor_type);
    // AWB mgr data
    if ((ctrl_mgr_info_master.opt & kSYNC3A_SUPPORT_AWB) &&
        (ctrl_mgr_info_slave.opt & kSYNC3A_SUPPORT_AWB)) {
      sync_awb_data.v_slave_idx.push_back(local_sensor_idx);
    }
    // TONE mgr data
    sync_tone_data.v_slave_idx.push_back(local_sensor_idx);
  }
}

void Sync3AFlowCtrl::HandleWaitTimeout(const uint32_t& sensor_idx,
  std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status) {
  if (sp_sync_status->sync3a_Condition == kSYNC3A_CONDITION_WAIT) {
    sp_sync_status->waiting_sensors_list.clear();
    sp_sync_status->sync3a_Condition = kSYNC3A_CONDITION_FINISH;
    HAL_LLE1("senIdx(%d) Sync3a Timeout %dms!", sensor_idx, WAIT_TIME_LIMIT_MS);
  }
}

///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
///  Alignment mode interface
///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void Sync3AFlowCtrl::AlignmentMode(
    const uint32_t& sensor_idx,
    const mtk_sync3a_control_info& r_ctrl_info,
    const uint32_t& request_number) {
  HAL_LLD1("+ senIdx(%d) ReqNum(#%#x/#%d)", sensor_idx,
           request_number, request_number);

  /// use slaves thread to reference master data
  const uint32_t& master_idx = r_ctrl_info.master_idx;
  const int32_t& ae_master_idx = r_ctrl_info.ae_master_idx;
  const std::vector<uint32_t>& v_slave_idx = r_ctrl_info.v_slave_idx;
  const int32_t& sync3a_scenario = r_ctrl_info.sync3a_scenario;

  // Find master ready of master index
  uint32_t master_ready = false;
  uint32_t ae_master_ready = false;
  FindSingleCalcReadyInfoBySensor(master_idx, master_ready);
  if (ae_master_idx != -1) {
    FindSingleCalcReadyInfoBySensor(ae_master_idx, ae_master_ready);
    HAL_LLD1("AE master(%d) IsReady(%d)",
             ae_master_idx, ae_master_ready);
  } else {
    // no need to check ae master when ae master = -1(default)
    ae_master_ready = true;
  }

  mtk_sync_mgr_ae_data sync_ae_data = {};
  mtk_sync_mgr_awb_data sync_awb_data = {};
  mtk_sync_mgr_tone_data sync_tone_data = {};
  PrepareAlignData(sensor_idx, r_ctrl_info, sync_ae_data, sync_awb_data,
                  sync_tone_data);
  if ((master_ready && ae_master_ready) ||
      (sync3a_scenario & kSYNC3A_SCENARIO_OFFLINE_SYNC) ==
        kSYNC3A_SCENARIO_OFFLINE_SYNC) {
    // Offline Sync AWB
    if ((sync3a_scenario & kSYNC3A_SCENARIO_OFFLINE_SYNC) ==
        kSYNC3A_SCENARIO_OFFLINE_SYNC) {
      m_sync3a_wrapper_ctrl->OfflineSyncAwb(sensor_idx, request_number,
                                            sync_awb_data);
    }
    if (m_sync3a_wrapper_ctrl)
      m_sync3a_wrapper_ctrl->SyncCalc(sensor_idx, request_number,
                                      sync_ae_data, sync_tone_data);
  } else {
    if (m_sync3a_wrapper_ctrl)
      m_sync3a_wrapper_ctrl->NotifyAENoSync(sensor_idx, request_number,
                                            sync_ae_data);
  }
  HAL_LLD1("- senIdx(%d) ReqNum(#%#x/#%d) M(%d) IsMReady(%d) Scenario(%d)",
           sensor_idx, request_number, request_number, master_idx, master_ready,
           sync3a_scenario);
}

void Sync3AFlowCtrl::PrepareAlignData(const uint32_t& sensor_idx,
    const mtk_sync3a_control_info& r_ctrl_info,
    mtk_sync_mgr_ae_data& sync_ae_data,
    mtk_sync_mgr_awb_data& sync_awb_data,
    mtk_sync_mgr_tone_data& sync_tone_data) {
  const uint32_t& master_idx = r_ctrl_info.master_idx;
  const std::vector<uint32_t>& v_slave_idx = r_ctrl_info.v_slave_idx;
  mtk_sync3a_ctrl_mgr_info ctrl_mgr_info_self = {};
  mtk_sync3a_ctrl_mgr_info ctrl_mgr_info_master = {};
  mtk_sync3a_ctrl_mgr_info ctrl_mgr_info_slave = {};
  mtk_sync3a_config config_self = {};
  mtk_sync3a_config config_master = {};
  mtk_sync3a_config config_slave = {};
  PrepareCtrlMgrInfo(sensor_idx, r_ctrl_info, ctrl_mgr_info_self);
  PrepareCtrlMgrInfo(master_idx, r_ctrl_info, ctrl_mgr_info_master);
  m_sync3a_data_ctrl->GetConfig(sensor_idx, config_self);
  m_sync3a_data_ctrl->GetConfig(master_idx, config_master);

  // AE mgr data
  sync_ae_data.master_idx      = r_ctrl_info.master_idx;
  sync_ae_data.ae_master_idx   = r_ctrl_info.ae_master_idx;
  sync_ae_data.sync2a_mode     = r_ctrl_info.sync2a_mode;
  sync_ae_data.synchw_mode     = r_ctrl_info.synchw_mode;
  sync_ae_data.zoom_ratio      = r_ctrl_info.zoom_ratio;
  sync_ae_data.fov_result      = r_ctrl_info.fov_result;
  sync_ae_data.low_fps         = r_ctrl_info.low_fps;
  sync_ae_data.opt             = ctrl_mgr_info_self.opt;
  sync_ae_data.sync3a_scenario = ctrl_mgr_info_self.sync3a_scenario;
  sync_ae_data.feature_mode    = config_self.feature_mode;
  sync_ae_data.v_sensor_type.push_back(config_master.sensor_type);

  // AWB mgr data
  sync_awb_data.master_idx      = r_ctrl_info.master_idx;
  sync_awb_data.awb_master_idx  = r_ctrl_info.awb_master_idx;
  sync_awb_data.sync2a_mode     = r_ctrl_info.sync2a_mode;
  sync_awb_data.fov_result      = r_ctrl_info.fov_result;
  sync_awb_data.low_fps         = r_ctrl_info.low_fps;
  sync_awb_data.feature_mode    = config_self.feature_mode;
  sync_awb_data.opt             = ctrl_mgr_info_self.opt;
  sync_awb_data.sync3a_scenario = ctrl_mgr_info_self.sync3a_scenario;

  // TONE mgr data
  sync_tone_data.self_sensor_idx = sensor_idx;
  sync_tone_data.ae_master_idx   = r_ctrl_info.ae_master_idx;
  sync_tone_data.master_idx      = r_ctrl_info.master_idx;
  sync_tone_data.fov_result      = r_ctrl_info.fov_result;
  sync_tone_data.sync2a_mode     = r_ctrl_info.sync2a_mode;
  sync_tone_data.feature_mode    = config_self.feature_mode;

  for (uint32_t i = 0; i < v_slave_idx.size(); i++) {
    uint32_t local_sensor_idx = v_slave_idx[i];
    if (m_sync3a_data_ctrl) {
      PrepareCtrlMgrInfo(local_sensor_idx, r_ctrl_info,
                          ctrl_mgr_info_slave);
      m_sync3a_data_ctrl->GetConfig(local_sensor_idx, config_slave);
    }
    // AE mgr data
    sync_ae_data.v_slave_idx.push_back(local_sensor_idx);
    sync_ae_data.v_sensor_type.push_back(config_slave.sensor_type);
    // AWB mgr data
    if ((ctrl_mgr_info_master.opt & kSYNC3A_SUPPORT_AWB) &&
        (ctrl_mgr_info_slave.opt & kSYNC3A_SUPPORT_AWB)) {
      sync_awb_data.v_slave_idx.push_back(local_sensor_idx);
    }
    // TONE mgr data
    sync_tone_data.v_slave_idx.push_back(local_sensor_idx);
  }
}

void Sync3AFlowCtrl::AddSingleCalcReadyInfo(const uint32_t& sensor_idx,
      const uint32_t& ready_info) {
  std::lock_guard<std::mutex> ready_lock(m_ready_info_lock);
  m_ready_info_map[sensor_idx] = ready_info;
}

void Sync3AFlowCtrl::SetSingleCalcReadyInfoBySensor(const uint32_t& sensor_idx,
    const uint32_t& /* ready_info */) {
  std::lock_guard<std::mutex> ready_lock(m_ready_info_lock);

  auto iter = m_ready_info_map.find(sensor_idx);
  if (iter != m_ready_info_map.end()) {
    HAL_LLD1("senIdx(%d) ready_info(%d->%d)", sensor_idx, iter->second, false);
    iter->second = false;
  }
}

void Sync3AFlowCtrl::FindSingleCalcReadyInfoBySensor(
    const uint32_t& sensor_idx, uint32_t& ready_info) {
  std::lock_guard<std::mutex> ready_lock(m_ready_info_lock);

  auto iter = m_ready_info_map.find(sensor_idx);
  if (iter != m_ready_info_map.end()) {
    ready_info = iter->second;
    HAL_LLD1("senIdx(%d) ready_info(%d)", sensor_idx, ready_info);
  }
}

void Sync3AFlowCtrl::RemoveSingleCalcReadyInfoBySensor(
    const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> ready_lock(m_ready_info_lock);
  auto iter = m_ready_info_map.find(sensor_idx);
  if (iter != m_ready_info_map.end()) {
    HAL_LLD1("senIdx(%d)", sensor_idx);
    m_ready_info_map.erase(sensor_idx);
  }
}

///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
///  common interface
///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void Sync3AFlowCtrl::PrepareCtrlMgrInfo(const uint32_t& sensor_idx,
    const mtk_sync3a_control_info& r_ctrl_info,
    mtk_sync3a_ctrl_mgr_info& ctrl_mgr_info) {
  mtk_sync3a_config r_sync3a_config = {};
  if (m_sync3a_data_ctrl) {
    m_sync3a_data_ctrl->GetConfig(sensor_idx, r_sync3a_config);
    ctrl_mgr_info.sync3a_scenario = r_ctrl_info.sync3a_scenario;
    ctrl_mgr_info.opt = kSYNC3A_SUPPORT_AE | kSYNC3A_SUPPORT_AWB;
    if (r_sync3a_config.sensor_type == NSCam::SENSOR_RAW_MONO)
      ctrl_mgr_info.opt &= ~(kSYNC3A_SUPPORT_AWB);
  }
}

void Sync3AFlowCtrl::CollectVectorLog(std::vector<uint32_t>& v_input,
    std::string& out_string) {
  char buf[LOG_LENGTH] = "";
  uint32_t v_input_size = v_input.size();
  if (v_input_size > 0) {
    for (std::vector<uint32_t>::iterator it = v_input.begin();
         it != v_input.end(); it++) {
      int ret = snprintf(buf, sizeof(buf), "%d ", *it);
      if (ret < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
      out_string += std::string(buf);
    }
  }
}

};  // namespace hal3a
};  // namespace mtk
