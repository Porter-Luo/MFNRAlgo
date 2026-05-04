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

/**
 * @file Sync3AFlowCtrl.h
 * @brief Declarations of Sync3A flow control
 */

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_SYNC3AFLOWCTRL_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_SYNC3AFLOWCTRL_H_

#include <aaahal/source/Hal3A/sync3a_wrapper/ISync3AWrapper.h>
#include <sync3a_control/ISync3AFlowCtrl.h>
#include <sync3a_control/Sync3ADataCtrl.h>

// std lib
#include <semaphore.h>
#include <chrono>
#include <map>
#include <mutex>
#include <vector>
#include <list>
#include <memory>
#include <string>
#include <utility>
#include <unordered_map>
namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Structure
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interface
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/**
 * @brief Interface of Sync3A Flow Control Class
 */

class Sync3AFlowCtrl : public ISync3AFlowCtrl {
 public:
  /**
   * @brief Get instance of Sync3AFlowCtrl
   */
  static Sync3AFlowCtrl* GetInstance();

  /**
   * @brief Be controlled life cycle by hal3a which control data and
   *        wrapper life cycle.
   *        It use user count to call once.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t Init(const uint32_t& sensor_idx);

  /**
   * @brief Be controlled life cycle by hal3a which control data and
   *        wrapper life cycle.
   *        It use user count to call once.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t Uninit(const uint32_t& sensor_idx);

  /**
   * @brief Be controlled life cycle by hal3a which control data and
   *        wrapper life cycle.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_sync3a_config: config parameters
   */
  virtual void Config(const uint32_t& sensor_idx,
                      const mtk_sync3a_config& r_sync3a_config);

  /**
   * @brief Be controlled life cycle by hal3a which control wrapper life cycle.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t StreamOn(const uint32_t& sensor_idx);

  /**
   * @brief Be controlled life cycle by hal3a which control wrapper life cycle.
   *        It handle request logic and status parameter queue
   *        of synchronize mode.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t StreamOff(const uint32_t& sensor_idx);

  /**
   * @brief User(CamCtrl) provide suspend timing which is other thread.
   *        User doesn't care residual request in 3AHAL queue or calculation
   *        done.
   *        3AHAL need to abort wait sensor according to the same master or
   *        slave of wait sensor. And save suspend request number in drop queue
   *        when suspend request number isn't in sync status parameter queue.
   *        Remove control info and control mgr info according to sensor index.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: user set new request number of resume.
   * @return true: success, false: error
   */
  virtual int32_t Pause(const uint32_t& sensor_idx,
                        const uint32_t& request_number);

  /**
   * @brief User(CamCtrl) provide suspend timing which is other thread.
   *        User doesn't care residual request in 3AHAL queue or calculation
   *        done.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t Resume(const uint32_t& sensor_idx);

  /**
   * @brief Sync 2A, include ae/awb/ltm sync.
   *        sync has synchronize or alignment mode.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   * @param [in] request_number: request number of difference sensor
   * @return true: success, false: error
   */
  virtual int32_t Sync2A(const uint32_t& sensor_idx,
                         const mtk_sync3a_control_info& r_ctrl_info,
                         const uint32_t& request_number = 0);

  /**
   * @brief Sync AF, include af sync.
   *        Collect data of sync af and contorl sync af
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   * @param [in] request_number: request number of difference sensor
   * @return true: success, false: error
   */
  virtual int32_t SyncAF(const uint32_t& sensor_idx,
                         const mtk_sync3a_control_info& r_ctrl_info,
                         const uint32_t& request_number = 0);

   /**
   * @brief Sync 2A setting, offline sync, include ae/awb/ltm/af sync
   *        sensor index equal slave index.
   *        offline sync doesn't have statistic, so use alignment mode.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   * @param [in] request_number: request number of difference sensor
   * @return true: success, false: error
   */
  virtual int32_t Sync2ASetting(const uint32_t& sensor_idx,
                         const mtk_sync3a_control_info& r_ctrl_info,
                         const uint32_t& request_number = 0);

  /**
   * @brief SetControl and GetSetting call this function which are other thread.
   *        User doesn't care residual request in 3AHAL queue or calculation
   *        done.
   *        3AHAL need to abort wait sensor according to the same master or
   *        slave of wait sensor. And save suspend request number in drop queue
   *        when suspend request number isn't in sync status parameter queue.
   *        Remove control info and control mgr info according to sensor index.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   */
  virtual void HandleAbortWaitingReq(const uint32_t& sensor_idx,
                     const uint32_t& request_number);

 public:
  Sync3AFlowCtrl();
  ~Sync3AFlowCtrl() = default;

 private:
  ///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  ///  Synchronize mode interface
  ///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  /**
   * @brief save multiCam control parameters to queue.
   *        Only use synchronize mode.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   */
  void SetSyncCtrlParams(const uint32_t& sensor_idx,
                          const mtk_sync3a_control_info& r_ctrl_info);

  /**
   * @brief Control request number and sync status logic in synchronize mode.
   *        Synchronize mode implement with condition variable .
   *        And need to notify ae no sync to updata ae result in multiCam flow.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   * @param [in] request_number: request number of difference sensor
   * @return true: success, false: error
   */
  bool SyncMode(const uint32_t& sensor_idx,
                const mtk_sync3a_control_info& r_ctrl_info,
                const uint32_t& request_number);

  /**
   * @brief Find master and slave of wait sensor in synchronize mode.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] sp_sync_status: sync control status share pointer of queue.
   * @param [out] master_idx: master index of sensor index from
   *                          sync control status queue
   * @param [out] v_slave_idx: slave indexs of sensor index from
   *                          sync control status queue
   * @return true: success, false: error
   */
  bool FindWaitSensorMaterSlave(const uint32_t& sensor_idx,
      std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status,
      uint32_t& master_idx, std::vector<uint32_t>& v_slave_idx);

  /**
   * @brief Find master and slave of sensor in synchronize mode.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] sp_sync_status: sync control status share pointer of queue.
   * @param [out] master_idx: master index of sensor index from
   *                          sync control status queue
   * @param [out] v_slave_idx: slave indexs of sensor index from
   *                          sync control status queue
   * @return true: success, false: error
   */
  bool FindSensorMaterSlave(const uint32_t& sensor_idx,
      std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status,
      uint32_t& master_idx, std::vector<uint32_t>& v_slave_idx);

  /**
   * @brief Find master and slave of wait sensor in synchronize mode.
   *        And abort wait sensor according to the same master or
   *        slave of wait sensor.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   * @return true: success, false: error
   */
  bool AbortWaitSensorInMasterSlaveReq(const uint32_t& sensor_idx,
    const uint32_t& request_number);

  /**
   * @brief Find wait sensor in synchronize mode.
   *        And abort wait sensor with no condition.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   * @return true: success, false: error
   */
  bool AbortWaitSensor(const uint32_t& sensor_idx,
    const uint32_t& request_number);

  /**
   * @brief Handle drop queue in synchronize mode.
   *        If drop queue has request number, need to handle drop request number.
   *        If drop request number bigger than request number and
   *        drop sensor index in master of wait sensor or slave of wait sensor,
   *        need to notify wait sensor.
   *        Then remove drop queue when request number > drop request number.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   * @param [in] sp_sync_status: sync control status share pointer of queue.
   * @return true: success, false: error
   */
  void HandleDropReq(const uint32_t& sensor_idx,
    const uint32_t& request_number,
    std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status);

  /**
   * @brief Get which number of count to sync in synchronize mode.
   *        Ae need to do something.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] sp_sync_status: sync control status share pointer of queue.
   * @param [out] sync_mode_count: number of count to sync
   * @return true: success, false: error
   */
  bool GetSyncModeCount(const uint32_t& sensor_idx,
    std::shared_ptr<mtk_sync_ctrl_status> const& sp_sync_status,
    uint32_t& sync_mode_count);

  /**
   * @brief Prepare mgr information in synchronize mode.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] sp_sync_status: sync control status share pointer of queue.
   * @param [out] sync_ae_data: ae mgr data
   * @param [out] sync_awb_data: awb mgr data
   * @param [out] sync_tone_data: tone mgr data
   */
  void PrepareSyncData(const uint32_t& sensor_idx,
    std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status,
    mtk_sync_mgr_ae_data& sync_ae_data,
    mtk_sync_mgr_awb_data& sync_awb_data,
    mtk_sync_mgr_tone_data& sync_tone_data);

  /**
   * @brief Handle wait timeout in synchronize mode.
   *        Need to use m_sync_status_lock before call this function.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] sp_sync_status: sync control status share pointer of queue.
   */
  void HandleWaitTimeout(const uint32_t& sensor_idx,
    std::shared_ptr<mtk_sync_ctrl_status>& sp_sync_status);

  ///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  ///  Alignment mode interface
  ///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  /**
   * @brief Use slave thread to reference master data.
   *        Prepare mgr data and call sync calculation.
   *        Slave calculate after master need to calculate single mgr.
   *        If master doesn't calculate single mgr, need to call notify ae.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   * @param [in] request_number: request number of difference sensor
   */
  void AlignmentMode(const uint32_t& sensor_idx,
                     const mtk_sync3a_control_info& r_ctrl_info,
                     const uint32_t& request_number);

  /**
   * @brief Prepare mgr information in alignment mode.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   * @param [out] sync_ae_data: ae mgr data
   * @param [out] sync_awb_data: awb mgr data
   * @param [out] sync_tone_data: tone mgr data
   */
  void PrepareAlignData(const uint32_t& sensor_idx,
    const mtk_sync3a_control_info& r_ctrl_info,
    mtk_sync_mgr_ae_data& sync_ae_data,
    mtk_sync_mgr_awb_data& sync_awb_data,
    mtk_sync_mgr_tone_data& sync_tone_data);

  /**
   * @brief Add sensor ready to list which represent single calculation.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] ready_info: sensor ready info
   */
  void AddSingleCalcReadyInfo(const uint32_t& sensor_idx,
      const uint32_t& ready_info);

  /**
   * @brief Set ready info by sensor index.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] sensor_idx: sensor index of caller
   */
  void SetSingleCalcReadyInfoBySensor(const uint32_t& sensor_idx,
      const uint32_t& ready_info);

  /**
   * @brief Find ready info by sensor index from m_ready_info_list.
   * @param [in] sensor_idx: sensor index of caller
   * @param [out] ready_info: resdy info of sensor index
   */
  void FindSingleCalcReadyInfoBySensor(const uint32_t& sensor_idx,
                                       uint32_t& ready_info);

  /**
   * @brief Remove ready info by sensor index.
   * @param [in] sensor_idx: sensor index of caller
   */
  void RemoveSingleCalcReadyInfoBySensor(const uint32_t& sensor_idx);

  ///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  ///  common interface
  ///+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  /**
   * @brief Prepare control mgr information.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_ctrl_info: control sync behavior from metadata
   * @param [out] ctrl_mgr_info: control mgr sync behavior
   */
  void PrepareCtrlMgrInfo(const uint32_t& sensor_idx,
    const mtk_sync3a_control_info& r_ctrl_info,
    mtk_sync3a_ctrl_mgr_info& ctrl_mgr_info);

  /**
   * @brief Collect log of vector.
   * @param [in] v_input: information of vector
   * @param [out] out_string: log string of vector information
   */
  void CollectVectorLog(std::vector<uint32_t>& v_input,
    std::string& out_string);

 private:
  uint32_t m_user;
  Sync3ADataCtrl* m_sync3a_data_ctrl;
  ISync3AWrapper* m_sync3a_wrapper_ctrl;
  std::mutex m_sync_life_cycle_lock;
  std::mutex m_sync_status_lock;
  std::mutex m_ready_info_lock;
  std::list<uint32_t> m_alive_sensor_list;
  /// <sensor index, ready flag>
  std::unordered_map<uint32_t, uint32_t> m_ready_info_map;
};  // Sync3AFlowCtrl

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_SYNC3AFLOWCTRL_H_
