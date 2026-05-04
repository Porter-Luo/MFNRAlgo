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
#define LOG_TAG "Sync3ADataCtrl"

#include <common/include/3a_hal_log.h>
#include <common/include/Property.h>
#include <v1.0/sync3a_control/Sync3ADataCtrl.h>

// std lib
#include <string>
#include <utility>

#define MAP_SIZE 16

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of Sync3AControlData
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

Sync3ADataCtrl::Sync3ADataCtrl()
    : m_life_cycle_lock(),
      m_config_info_lock(),
      m_sync_status_lock(),
      m_user(0),
      m_debug_log(0) {}

Sync3ADataCtrl* Sync3ADataCtrl::GetInstance() {
  static Sync3ADataCtrl sync3a_data_ctrl;
  return &sync3a_data_ctrl;
}

int32_t Sync3ADataCtrl::Init(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_life_cycle_lock);

  HAL_LLD0("+ senIdx(%d) users(%d)", sensor_idx, m_user);

  if (m_user > 0) {
  } else {
  }
  m_user++;

  HAL_LLD0("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3ADataCtrl::Uninit(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_life_cycle_lock);

  HAL_LLD0("+ senIdx(%d) users(%d)", sensor_idx, m_user);

  if (m_user > 0) {
    m_user--;

    if (m_user == 0) {  // There is no more User after decrease one User
    } else {  // There are still some users.
      HAL_LLD0("Still %d users", m_user);
    }
  }

  HAL_LLD0("- senIdx(%d)", sensor_idx);
  return 0;
}

int32_t Sync3ADataCtrl::Config(const uint32_t& sensor_idx,
                               const mtk_sync3a_config& r_sync3a_config) {
  std::lock_guard<std::mutex> autoLock(m_life_cycle_lock);
  GET_PROP("vendor.debug.Sync3ADataCtrl.enable", m_debug_log, 0);
  bool is_update = false;
  HAL_LLD0("+ senIdx(%d) senType(%d) afSup(%d) fMode(%d) camNum(%d)",
           sensor_idx, r_sync3a_config.sensor_type, r_sync3a_config.af_support,
           r_sync3a_config.feature_mode, r_sync3a_config.cam_physical_numbers);

  /// save config data to map by sensor idx
  std::lock_guard<std::mutex> configLock(m_config_info_lock);
  if (m_map_sync3a_config.find(sensor_idx) == m_map_sync3a_config.end()) {
    is_update = true;
    m_map_sync3a_config[sensor_idx] = r_sync3a_config;
  }

  HAL_LLD0("- senIdx(%d) update config data(%d)", sensor_idx, is_update);
  return is_update;
}

int32_t Sync3ADataCtrl::StreamOn(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_life_cycle_lock);
  HAL_LLD0("+ senIdx(%d)", sensor_idx);
  HAL_LLD0("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3ADataCtrl::StreamOff(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> autoLock(m_life_cycle_lock);
  HAL_LLD0("+ senIdx(%d)", sensor_idx);
  auto iter = m_map_sync3a_config.find(sensor_idx);
  if (iter != m_map_sync3a_config.end()) {
    m_map_sync3a_config.erase(sensor_idx);
  }
  HAL_LLD0("- senIdx(%d)", sensor_idx);
  return true;
}

int32_t Sync3ADataCtrl::GetConfig(const uint32_t& sensor_idx,
                                  mtk_sync3a_config& r_sync3a_config) {
  std::lock_guard<std::mutex> autoLock(m_life_cycle_lock);
  std::lock_guard<std::mutex> configLock(m_config_info_lock);
  bool ret = false;
  map_config_it config_iter = m_map_sync3a_config.find(sensor_idx);

  if (config_iter != m_map_sync3a_config.end()) {
    r_sync3a_config = config_iter->second;
    ret = true;
  } else {
    ret = false;
    HAL_LLE1("Do not find control info at map by senIdx(%d)", sensor_idx);
  }
  HAL_LLD1("done ret(%d) senIdx(%d)", ret, sensor_idx);
  return ret;
}

std::shared_ptr<mtk_sync_ctrl_status>
Sync3ADataCtrl::SetSyncStatusParam(const uint32_t& sensor_idx,
    const mtk_sync3a_control_info& r_ctrl_info,
    const mtk_sync3a_ctrl_mgr_info& r_ctrl_mgr_info) {
  std::lock_guard<std::mutex> SyncStatusLock(m_sync_status_lock);
  const uint32_t& req_num = r_ctrl_info.request_number;
  uint64_t timeStamp = 0;
  std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status =
      std::make_shared<mtk_sync_ctrl_status>();

  GETTIMESTAMP(timeStamp);
  sp_sync_status->request_number = req_num;
  sp_sync_status->time_stamp = timeStamp;
  sp_sync_status->ctrl_info[sensor_idx] = r_ctrl_info;
  sp_sync_status->ctrl_mgr_info[sensor_idx] = r_ctrl_mgr_info;
  m_map_sync_ctrl_status[req_num] = sp_sync_status;

  return sp_sync_status;
}

std::shared_ptr<mtk_sync_ctrl_status>
Sync3ADataCtrl::GetSyncStatusParam(const uint32_t& /* sensor_idx */,
    const uint32_t& request_number) {
  std::lock_guard<std::mutex> SyncStatusLock(m_sync_status_lock);
  std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status = nullptr;

  auto iter = m_map_sync_ctrl_status.find(request_number);
  if (iter != m_map_sync_ctrl_status.end()) {
    sp_sync_status = iter->second;
  } else {
    sp_sync_status = nullptr;
  }
  return sp_sync_status;
}

bool
Sync3ADataCtrl::FindWaitReqFromSyncStatusParams(
    const uint32_t& /* sensor_idx */,
    uint32_t& request_number) {
  std::lock_guard<std::mutex> SyncStatusLock(m_sync_status_lock);
  bool ret = false;
  std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status = nullptr;
  for (auto& it : m_map_sync_ctrl_status) {
    sp_sync_status = it.second;
    if (sp_sync_status->sync3a_Condition == kSYNC3A_CONDITION_WAIT) {
      ret = true;
      request_number = sp_sync_status->request_number;
    }
  }
  return ret;
}

bool
Sync3ADataCtrl::FindMSFromSyncStatusParams(const uint32_t& sensor_idx,
    const uint32_t& request_number, uint32_t& master_idx,
    std::vector<uint32_t>& v_slave_idx) {
  std::lock_guard<std::mutex> SyncStatusLock(m_sync_status_lock);
  bool ret = false;
  auto iter = m_map_sync_ctrl_status.find(request_number);
  if (iter != m_map_sync_ctrl_status.end()) {
    std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status = iter->second;
    std::unordered_map<uint32_t, mtk_sync3a_control_info>& ctrl_info =
        sp_sync_status->ctrl_info;
    auto iter_ctrl_info = ctrl_info.find(sensor_idx);
    if (iter_ctrl_info != ctrl_info.end()) {
      master_idx = iter_ctrl_info->second.master_idx;
      v_slave_idx = iter_ctrl_info->second.v_slave_idx;
      ret = true;
    }
  }
  return ret;
}

void Sync3ADataCtrl::RemoveSyncStatusParamTimeStamp(
    const uint32_t& sensor_idx,
    const uint32_t& /* equest_number */) {
  std::lock_guard<std::mutex> SyncStatusLock(m_sync_status_lock);
  uint64_t tmp_timeStamp = 0;
  uint32_t old_request_number = 0;

  /// remove older of request_number queue
  uint32_t sync_status_size = m_map_sync_ctrl_status.size();

  uint32_t remove_count = 0;
  if (sync_status_size > MAP_SIZE)
    remove_count = sync_status_size - MAP_SIZE;

  if (remove_count > 0) {
    for (uint32_t i = 0; i < remove_count; i++) {
      map_sync_ctrl_status_it sync_status_it_begin =
          m_map_sync_ctrl_status.begin();

      tmp_timeStamp = (sync_status_it_begin->second)->time_stamp;
      for (map_sync_ctrl_status_it sync_status_it =
           m_map_sync_ctrl_status.begin();
           sync_status_it != m_map_sync_ctrl_status.end();
           sync_status_it++) {
        uint64_t timeStamp = (sync_status_it->second)->time_stamp;
        if (tmp_timeStamp > timeStamp) {
          tmp_timeStamp = timeStamp;
          old_request_number = sync_status_it->first;
        }
      }
      m_map_sync_ctrl_status.erase(old_request_number);
      HAL_LLD1(
          " senIdx(%d) remove ReqNum(#%#x/#%d) timeStamp(%ld)",
          sensor_idx, old_request_number, old_request_number, tmp_timeStamp);
    }
  }
}

void Sync3ADataCtrl::RemoveCtrlXInfoOfSyncStatusParam(
    const uint32_t& sensor_idx,
    const uint32_t& /* request_number */) {
  std::lock_guard<std::mutex> SyncStatusLock(m_sync_status_lock);

  std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status = nullptr;
  for (auto& it : m_map_sync_ctrl_status) {
    sp_sync_status = it.second;
    sp_sync_status->ctrl_info.erase(sensor_idx);
    sp_sync_status->ctrl_mgr_info.erase(sensor_idx);
    HAL_LLD1("remove CtrlXInfo of senIdx(%d) "
             "in SyncStatusParam of ReqNum(#%#x/#%d)",
             sensor_idx, it.first, it.first);
  }
}

void Sync3ADataCtrl::RemoveAllSyncStatusParam(
    const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> SyncStatusLock(m_sync_status_lock);

  for (auto& it : m_map_sync_ctrl_status) {
    uint32_t req = it.first;
    HAL_LLD1("Req(%d) UseCnt(%ld)", req, it.second.use_count());
  }

  std::shared_ptr<mtk_sync_ctrl_status> sp_sync_status = nullptr;
  std::vector<uint32_t> req_nums;
  for (auto& it : m_map_sync_ctrl_status) {
    sp_sync_status = it.second;
    sp_sync_status->ctrl_info.erase(sensor_idx);
    sp_sync_status->ctrl_mgr_info.erase(sensor_idx);
    if (sp_sync_status->ctrl_info.size() == 0)
      req_nums.emplace_back(it.first);
  }

  std::string req_nums_remove_list = "";
  CollectVectorLog(req_nums, req_nums_remove_list);

  for (uint32_t i = 0; i < req_nums.size(); i++) {
    uint32_t& req_num = req_nums.at(i);
    m_map_sync_ctrl_status.erase(req_num);
  }

  HAL_LLD1("Remove CtrlInfos of senIdx(%d) and remove StatusQue of ReqNums(%s)",
           sensor_idx, req_nums_remove_list.c_str());
}

void Sync3ADataCtrl::AddDropQueue(const uint32_t& sensor_idx,
                                  const uint32_t& request_number) {
  std::lock_guard<std::mutex> DropReqLock(m_drop_req_lock);
  m_drop_req_queue.emplace_back(std::make_pair(sensor_idx, request_number));
}

bool Sync3ADataCtrl::GetDropQueue(std::vector<std::pair<uint32_t, uint32_t>>&
                                     drop_req_queue) {
  std::lock_guard<std::mutex> DropReqLock(m_drop_req_lock);
  bool ret = false;
  if (m_drop_req_queue.size() > 0) {
    drop_req_queue = m_drop_req_queue;
    ret = true;
  }
  return ret;
}

void Sync3ADataCtrl::RemoveDropQueue(const uint32_t& sensor_idx,
                                        const uint32_t& request_number) {
  std::lock_guard<std::mutex> DropReqLock(m_drop_req_lock);
  std::pair <uint32_t, uint32_t> drop_item =
      std::make_pair(sensor_idx, request_number);
  auto ReqEqual = [&](std::pair <uint32_t, uint32_t> drop_pair) -> bool {
    return (drop_pair == drop_item);
  };
  m_drop_req_queue.erase(
      std::remove_if(m_drop_req_queue.begin(), m_drop_req_queue.end(),
                     ReqEqual), m_drop_req_queue.end());
}

void Sync3ADataCtrl::RemoveDropQueueBySensorIndex(const uint32_t& sensor_idx) {
  std::lock_guard<std::mutex> DropReqLock(m_drop_req_lock);
  auto ReqEqual = [&](std::pair <uint32_t, uint32_t> pair) -> bool {
    return (pair.first == sensor_idx);
  };
  m_drop_req_queue.erase(
      std::remove_if(m_drop_req_queue.begin(), m_drop_req_queue.end(),
                     ReqEqual), m_drop_req_queue.end());
}

void Sync3ADataCtrl::PrintSyncStatusParam() {
  if (!m_debug_log)
    return;

  std::lock_guard<std::mutex> SyncStatusLock(m_sync_status_lock);
  char tmp_string[1024] = {"\0"};
  std::string log_string = "";

  memset(tmp_string, 0, sizeof(char) * 1024);

  for (auto& it : m_map_sync_ctrl_status) {
    uint32_t req = it.first;
    std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status = it.second;

    if (snprintf(tmp_string, sizeof(tmp_string),
        "ReqNum(%d) CtrlInfo: ", req) < 0) {
      HAL_LLE1("snprintf failed error(%s)", strerror(errno));
    }

    log_string += std::string(tmp_string);
    memset(tmp_string, 0, sizeof(char) * 1024);

    for (auto& ctrl_info_it : sp_sync_status->ctrl_info) {
      uint32_t ctrl_info_sensor_index = ctrl_info_it.first;
      if (snprintf(tmp_string, sizeof(tmp_string),
          "senIdx(%d) ", ctrl_info_sensor_index) < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
      log_string += std::string(tmp_string);
    }

    if (snprintf(tmp_string, sizeof(tmp_string),
        "CtrlAlgoInfo: ") < 0) {
      HAL_LLE1("snprintf failed error(%s)", strerror(errno));
    }
    log_string += std::string(tmp_string);
    memset(tmp_string, 0, sizeof(char) * 1024);

    for (auto& ctrl_mgr_info_it : sp_sync_status->ctrl_mgr_info) {
      uint32_t ctrl_mgr_info_sensor_index = ctrl_mgr_info_it.first;
      if (snprintf(tmp_string, sizeof(tmp_string),
          "senIdx(%d) ", ctrl_mgr_info_sensor_index) < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
      if (snprintf(tmp_string, sizeof(tmp_string),
          "senIdx(%d) ", ctrl_mgr_info_sensor_index) < 0) {
        HAL_LLE1("snprintf failed error(%s)", strerror(errno));
      }
      log_string += std::string(tmp_string);
    }

    HAL_LLD1("Req(%d) UseCnt(%ld)", req, sp_sync_status.use_count());
  }

  HAL_LLD1("%s", log_string.c_str());
}

void Sync3ADataCtrl::CollectVectorLog(std::vector<uint32_t>& v_input,
    std::string& out_string) {
  char buf[64] = "";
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
