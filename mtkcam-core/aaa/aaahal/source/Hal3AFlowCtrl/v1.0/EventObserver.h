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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_EVENTOBSERVER_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_EVENTOBSERVER_H_

#include <vector>
#include <array>
#include <map>

#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHalBlackBoard.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-core/aaahal/aaa_hal/aaa_hal_def.h"
#include "mtkcam-core/aaahal/aaa_hal_ctrl/hal3a_stt_info.h"
#include "mtkcam-interfaces/include/mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/include/mtkcam-interfaces/aaahal/aov_assist/IAOVAssist.h"
#include "IHal3AFlowCtrlImp.h"

using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_hal3a_stt_info;
using mtk::hal3a::v1_0::mtk_blackboard_slot;


namespace mtk {
namespace hal3a {

const uint64_t EFFECTIVE_CYCLE = 0x3;
const uint64_t ALGO_CYCLE3 = 0x3;
const uint64_t ALGO_CYCLE4 = 0x4;
const uint64_t PRIMARY_PREFIX = 0x5;
const uint64_t FIRST_REAL_REQ_PREFIX = 0x8;

class EventObserver {
 public:
  /**
   * @brief Get unique EventObserver
   * @return EventObserver created EventObserver
   */
  static EventObserver* getInstance() {
    static EventObserver unique_instance;
    return &unique_instance;
  }
  /**
   * @brief Ban the action of Copy
   */
  EventObserver(const EventObserver&)               = delete;
  EventObserver& operator=(const EventObserver&)    = delete;
  EventObserver(EventObserver&&)                    = delete;
  EventObserver& operator=(EventObserver&&)         = delete;

  inline void setAlgoCycle(uint32_t sensor_idx, bool enable_cycle4) {
    m_cycle_record.setCycle(sensor_idx, ALGO_CYCLE3 + !!enable_cycle4);
  }

 private:
  /**
   * @brief check if the dependencies are in place
   * @param [in] slot: a slot of blackboard
   * @return
   */
  void getReadyEvents(const uint32_t sensor_idx,
                      const mtk_blackboard_slot& slot,
                      const v1_0::mtk_dependency_type type,
                      std::vector<v1_0::mtk_event>& ready_event_list);
  bool isEventReady(const uint32_t sensor_idx,
                    const mtk_blackboard_slot& slot,
                    const v1_0::mtk_event event);
  void triggerEvent(uint32_t sensor_idx,
                    mtk_blackboard_slot& slot,
                    const std::vector<v1_0::mtk_event>& event);
  void runSpecialCase(const uint32_t sensor_index,
                      const mtk_dependency_type type);

 public:
/* =========================================================================================
 *                               Hal3AFlowCtrl API
 * =========================================================================================
 */
  int32_t getInitialInfo(const uint32_t sensor_idx,
                         const v1_0::mtk_hal3a_config& r_hal3a_config,
                                 v1_0::mtk_hal3a_initial_info& info);
  int32_t lightWeightReConfig(const uint32_t sensor_idx,
                    const v1_0::mtk_hal3a_config& r_hal3a_config);
  int32_t config(const uint32_t sensor_idx,
                 const v1_0::mtk_hal3a_config& r_hal3a_config);
  int32_t streamOn(const uint32_t sensor_idx);
  int32_t streamOff(const uint32_t sensor_idx);
  int32_t prePause(const uint32_t sensor_idx, uint64_t request_id);
  int32_t pause(const uint32_t sensor_idx, uint64_t request_id);
  int32_t resume(const uint32_t sensor_idx);
  int32_t setControl(const uint32_t sensor_idx, const uint64_t request_id,
                     const mtk_hal3a_metaset& r_hal3a_metaset);
  int32_t getResult(const uint32_t sensor_idx, uint64_t request_id,
                            mtk_hal3a_metaset* p_hal3a_metaset);
  int32_t setSttBuffer(const uint32_t sensor_idx,
                       const mtk_hal3a_stt_info& stt_info);
  int32_t getSetting(const uint32_t sensor_idx, uint64_t request_id,
                     uint64_t alternative_request_id,
                     bool on_ready,
                     mtk_hal3a_setting& p_hal3a_setting);
  bool availableForNextRequest(const uint32_t sensor_idx);
  int32_t notifyStartOfFrame(const uint32_t sensor_idx,
                             const v1_0::mtk_hal3a_sof_info& r_3a_sof_info);
  bool isNeed3APaddingAndCount(const uint32_t sensor_idx, uint64_t request_id);
  void notifyEnQRequestId(const uint32_t sensor_idx, uint64_t request_id);
  void queryScenario(const uint32_t sensor_idx, int32_t& scenario,
                     std::vector<uint8_t>* const v_scen_param_buf);
  int32_t getDebugInfo(const uint32_t sensor_idx, v1_0::mtk_hal3a_debug& debug);

  void notifyPeripheralResume(uint32_t sensor_idx);
  void waitPeripheralResumeDone(uint32_t sensor_idx);
  int32_t getStatBufferSize(uint32_t sensor_idx);
  int32_t doOfflineAWB(uint32_t sensor_idx,
                       const mtk_hal3a_offlineAWB_input& in,
                       mtk_hal3a_offlineAWB_output& out);
  void GetMultiWBRemapping(uint32_t sensor_idx,
                           mtk_wb_remap_info& r_wb_remap_info,
                           NSCam::IMetadata* p_Bss_imeta);

  // keep sequential requestId prefix
  int32_t getSerialPrefix(const uint32_t sensor_idx);
  int32_t notifyAbnormalFrmID(const uint32_t sensor_idx, int64_t abnormalID);
  int64_t getLatestSettingID(uint32_t sensor_idx);

  int32_t notifyPowerOn(const uint32_t sensor_idx);
  int32_t notifyPowerOff(const uint32_t sensor_idx);
  int32_t get3APolicy(const uint32_t sensor_idx,
                      const mtk_hal3a_policy_input& in,
                            mtk_hal3a_policy_output* const policy);
  int32_t get3AInfo(const uint32_t sensor_idx, mtk_hal3a_info* const info);
  void get3ASttInfo(const uint32_t sensor_idx, int32_t sensor_mode,
                    mtk_3a_stt_info* const stt_info);
  int32_t setFDInfo(const uint32_t sensor_idx, void* prFaces,
                    Mtk3AFaceForceCtrl fd_control);
  // Plugin function
  int32_t setOTInfo(const uint32_t sensor_idx, const ObjectTrackingInfo& info);
  int32_t setBokehAFInfo(const uint32_t sensor_idx,
                         const StereoHAL::GF_INFO_TO_AF& info);
  int32_t notifyCamsysInfoChange(const uint32_t sensor_idx,
                                 const mtk_camsys_info& info);
  int32_t sync2ASetting(const uint32_t sensor_idx, uint64_t request_id,
                        const v1_0::mtk_hal3a_metaset& r_hal3a_metaset);
  int32_t notifyInflightCapture(const uint32_t sensor_idx);

  void initAOVDbUtil(const uint32_t sensor_idx);
  uint32_t getAOVInitBufSize(const uint32_t sensor_idx,
                             const mtk_aov_init_input& input);
  void getAOVInitInfo(const uint32_t sensor_idx,
                      intptr_t p_buf, const uint32_t buf_size);
  void unInitAOVAssist(const uint32_t sensor_idx);

 private:
  /**
   * @brief Constructor of EventObserver
   */
  EventObserver()   = default;
  /**
   * @brief Destructor of EventObserver
   */
  ~EventObserver()  = default;

  class cycleRecord {
    std::array<uint64_t, 12> cycle_array_record;
    std::map<uint32_t, uint64_t> cycle_map_record;
    std::mutex lock;

   public:
    inline uint64_t operator[](uint32_t sensor_idx) {
      if (sensor_idx < 12) return cycle_array_record[sensor_idx];
      std::lock_guard<std::mutex> lk(lock);
      return cycle_map_record[sensor_idx];
    }

    void setCycle(uint32_t sensor_idx, uint64_t cycle) {
      if (sensor_idx < 12) {
        cycle_array_record[sensor_idx] = cycle;
        return;
      }
      std::lock_guard<std::mutex> lk(lock);
      cycle_map_record[sensor_idx] = cycle;
    }
  };

  cycleRecord m_cycle_record;
};

};  // namespace hal3a
};  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_EVENTOBSERVER_H_
