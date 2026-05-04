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

/**
 * @file Sync3ADataCtrl.h
 * @brief Declarations of sync3A data control
 */
#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_SYNC3ADATACTRL_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_SYNC3ADATACTRL_H_

#include <aaahal/source/Hal3A/sync3a_wrapper/Sync3ADataDef.h>

// std lib
#include <mutex>
#include <unordered_map>
#include <vector>
#include <memory>
#include <string>
#include <utility>
namespace mtk {
namespace hal3a {

/// query by sensor index. <sensor_index, mtk_sync3a_config>
typedef std::unordered_map<uint32_t, mtk_sync3a_config> map_config_t;

/// query by sensor index. <sensor_index, mtk_sync3a_control_info>
typedef std::unordered_map<uint32_t, mtk_sync3a_control_info> map_ctrl_info_t;

/// query by request number. <request_number,
///     std::shared_ptr<mtk_sync_ctrl_status>>
typedef std::unordered_map<uint32_t, std::shared_ptr<mtk_sync_ctrl_status>>
    map_sync_ctrl_status_t;

typedef std::unordered_map<uint32_t, mtk_sync3a_config>::iterator map_config_it;

typedef std::unordered_map<uint32_t,
    std::shared_ptr<mtk_sync_ctrl_status>>::iterator map_sync_ctrl_status_it;

typedef std::unordered_map<uint32_t, mtk_sync3a_control_info>::iterator
    map_ctrl_info_it;

class Sync3ADataCtrl {
 public:
  /**
   * @brief Get instance of Sync3ADataCtrl
   */
  static Sync3ADataCtrl* GetInstance();

  /**
   * @brief Be controlled life cycle by hal3a.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  int32_t Init(const uint32_t& sensor_idx);

  /**
   * @brief Be controlled life cycle by hal3a.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  int32_t Uninit(const uint32_t& sensor_idx);

  /**
   * @brief Be controlled life cycle by hal3a.
   *        It save config information of sync according to sensor index
   *        in un-order map.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_sync3a_config: config parameters
   * @return true: success, false: error
   */
  int32_t Config(const uint32_t& sensor_idx,
                 const mtk_sync3a_config& r_sync3a_config);

  /**
   * @brief Be controlled life cycle by hal3a.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  int32_t StreamOn(const uint32_t& sensor_idx);

  /**
   * @brief Be controlled life cycle by hal3a.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  int32_t StreamOff(const uint32_t& sensor_idx);

  /**
   * @brief Sync3A config data by hal3a
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_sync3a_config: static info
   * @return true: success, false: error
   */
  int32_t GetConfig(const uint32_t& sensor_idx,
                    mtk_sync3a_config& r_sync3a_config);

  /**
   * @brief set sync status params
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   * @param [in] r_ctrl_mgr_info: control mgr sync behavior
   * @return sync control status share pointer of queue.
   */
  std::shared_ptr<mtk_sync_ctrl_status> SetSyncStatusParam(
      const uint32_t& sensor_idx,
      const mtk_sync3a_control_info& r_ctrl_info,
      const mtk_sync3a_ctrl_mgr_info& r_ctrl_mgr_info);

  /**
   * @brief get sync status params
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number is key value
   * @return success: sync control status share pointer of queue.
   *         fail: nullptr
   */
  std::shared_ptr<mtk_sync_ctrl_status> GetSyncStatusParam(
      const uint32_t& sensor_idx,
      const uint32_t& request_number);

  /**
   * @brief Find wait request number from sync control status queue.
   * @param [in] sensor_idx: sensor index of caller
   * @param [out] request_number: request number of wait sensor
   * @return true: success, false: error
   */
  bool FindWaitReqFromSyncStatusParams(const uint32_t& sensor_idx,
      uint32_t& request_number);

  /**
   * @brief Find master slaves of request number of sensor index
   *        from sync control status queue.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   * @param [out] master_idx: master index of request number of sensor index
   *                          from sync control status queue.
   * @param [out] v_slave_idx: slave indexes of request number of sensor index
   *                          from sync control status queue.
   * @return true: success, false: error
   */
  bool FindMSFromSyncStatusParams(const uint32_t& sensor_idx,
    const uint32_t& request_number, uint32_t& master_idx,
    std::vector<uint32_t>& v_slave_idx);

  /**
   * @brief Find older time stamp of sync control status share pointer
   *        from sync control status queue. And remove it.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   */
  void RemoveSyncStatusParamTimeStamp(const uint32_t& sensor_idx,
      const uint32_t& request_number);

  /**
   * @brief Remove sync control information and sync control algo information
   *        by sensor index from sync control status queue.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   */
  void RemoveCtrlXInfoOfSyncStatusParam(const uint32_t& sensor_idx,
      const uint32_t& request_number);

  /**
   * @brief Remove sync control information and sync control algo information
   *        by sensor index from sync control status queue.
   *        And remove sync control status share pointer by request number
   *        from sync control status queue if size of sync control information
   *        and sync control algo information is zero.
   * @param [in] sensor_idx: sensor index of caller
   */
  void RemoveAllSyncStatusParam(const uint32_t& sensor_idx);

  /**
   * @brief Add abort sensor index and request number in drop request queue.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   */
  void AddDropQueue(const uint32_t& sensor_idx, const uint32_t& request_number);

  /**
   * @brief Get abort sensor index and request number from drop request queue.
   * @param [out] drop_req_queue: save pair of abort sensor index and
   *                              request number.
   * @return true: success, false: error
   */
  bool GetDropQueue(std::vector<std::pair<uint32_t, uint32_t>>& drop_req_queue);

  /**
   * @brief Remove abort sensor index and request number from drop request queue.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   */
  void RemoveDropQueue(const uint32_t& sensor_idx,
                       const uint32_t& request_number);

  /**
   * @brief Remove abort sensor index and request number by sensor index
   *        from drop request queue.
   * @param [in] sensor_idx: sensor index of caller
   */
  void RemoveDropQueueBySensorIndex(const uint32_t& sensor_idx);

  /**
   * @brief Print content of sync control status queue.
   */
  void PrintSyncStatusParam();

 private:
  /**
   * @brief Collect log of vector.
   * @param [in] v_input: information of vector
   * @param [out] out_string: log string of vector information
   */
  void CollectVectorLog(std::vector<uint32_t>& v_input,
                        std::string& out_string);

 public:
  Sync3ADataCtrl();
  ~Sync3ADataCtrl() = default;

 private:
  /// Save sync config info to map by sensor idx
  map_config_t m_map_sync3a_config;
  /// Save sync status info to map by request number
  map_sync_ctrl_status_t m_map_sync_ctrl_status;
  /// Save drop <sensor index, request number> in drop queue
  std::vector<std::pair<uint32_t, uint32_t>> m_drop_req_queue;

  std::mutex m_life_cycle_lock;
  std::mutex m_config_info_lock;
  std::mutex m_sync_status_lock;
  std::mutex m_drop_req_lock;
  uint32_t m_user;
  uint32_t m_debug_log;
};  // Sync3ADataCtrl

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_SYNC3ADATACTRL_H_
