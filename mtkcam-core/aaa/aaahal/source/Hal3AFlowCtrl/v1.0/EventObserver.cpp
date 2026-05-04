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

#define LOG_TAG "EventObserver"

#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/EventObserver.h"

#include "vector"

#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHalBlackBoard.h"
#include "common/include/3a_hal_log.h"
#include "common/include/Property.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_stt_info;
using mtk::hal3a::v1_0::mtk_blackboard_slot;
using mtk::hal3a::v1_0::mtk_dependency_type;
using mtk::hal3a::v1_0::mtk_event;
using mtk::hal3a::v1_0::EVENT_CHECK_LISTS;

namespace mtk {
namespace hal3a {

void EventObserver::getReadyEvents(const uint32_t sensor_idx,
                                   const mtk_blackboard_slot& slot,
                                   const mtk_dependency_type type,
                                   std::vector<mtk_event>& ready_event_list) {
  // A set of event that may be triggered when dependency "type" comes
  const std::vector<mtk_event>& check_list = EVENT_CHECK_LISTS[type];

  for (uint32_t index = 0; index < check_list.size(); ++index) {
    if (isEventReady(sensor_idx, slot, check_list[index]))
      ready_event_list.emplace_back(check_list[index]);
  }
}

bool EventObserver::isEventReady(const uint32_t sensor_idx,
                                 const mtk_blackboard_slot& slot,
                                 const mtk_event event) {
  const v1_0::mtk_dependency_prefix& dep_prefix = slot.dependency_prefix;
  uint32_t ALGO_CYCLE = m_cycle_record[sensor_idx];
  switch (event) {
    case mtk_event::EVENT_2A_CALCULATION: {
      return dep_prefix.AAO_prefix + ALGO_CYCLE == dep_prefix.meta_prefix;
    } break;
    case mtk_event::EVENT_AF_CALCULATION: {
      return dep_prefix.AFO_prefix + ALGO_CYCLE == dep_prefix.meta_prefix;
    } break;
    case mtk_event::EVENT_CUSTOMAA_CALCULATION: {
      return dep_prefix.CustomAAO_prefix + ALGO_CYCLE == dep_prefix.meta_prefix;
    } break;
    case mtk_event::EVENT_CAPTURE_END: {
      return dep_prefix.AAO_prefix == dep_prefix.HQC_prefix;
    } break;
    default: {
      return false;
    }
  }
}

void EventObserver::
triggerEvent(uint32_t sensor_idx,
             mtk_blackboard_slot& slot,
             const std::vector<v1_0::mtk_event>& ready_event_list) {
  Hal3ANode* hal3a = Hal3ANode::getInstance(sensor_idx);
  for (uint32_t index = 0; index < ready_event_list.size(); ++index) {
    switch (ready_event_list[index]) {
      case mtk_event::EVENT_2A_CALCULATION: {
        const mtk_hal3a_stt_info& AAO_info =
            *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.AAOgroup.data());
        hal3a->trigger2ACalculation(AAO_info, m_cycle_record[sensor_idx]);
      } break;
      case mtk_event::EVENT_AF_CALCULATION: {
        const mtk_hal3a_stt_info& AFO_info =
            *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.AFOgroup.data());
        hal3a->triggerAFCalculation(AFO_info, m_cycle_record[sensor_idx]);
      } break;
      case mtk_event::EVENT_CUSTOMAA_CALCULATION: {
        const mtk_hal3a_stt_info& CustomAAO_info =
            *reinterpret_cast<const mtk_hal3a_stt_info*>(
            slot.CustomAAOgroup.data());
        hal3a->triggerAFCalculation(CustomAAO_info, m_cycle_record[sensor_idx]);
      } break;
      case mtk_event::EVENT_CAPTURE_END: {
        const mtk_hal3a_stt_info& AAO_info =
            *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.AAOgroup.data());
        hal3a->triggerCaptureEnd(AAO_info);
      } break;
    }
  }
}

void EventObserver::runSpecialCase(const uint32_t sensor_index,
                                   const mtk_dependency_type type) {
  const auto blackBoard = IHalBlackboard::getInstance(sensor_index);
  Hal3ANode* hal3a = Hal3ANode::getInstance(sensor_index);
  // find first stt info
  HAL_LLD1("special case get sttInfo: %lu", ALGO_CYCLE4 + PRIMARY_PREFIX);
  const auto& slot = (*blackBoard)[(ALGO_CYCLE4 + PRIMARY_PREFIX) << 32];
  const mtk_hal3a_stt_info& AAO_info =
            *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.AAOgroup.data());
  const mtk_hal3a_stt_info& AFO_info =
            *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.AFOgroup.data());
  const mtk_hal3a_stt_info& CustomAAO_info =
      *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.CustomAAOgroup.data());
  auto& first_frame_state = blackBoard->getFirstFrameState();
  switch (type) {
    case v1_0::kMetaDep: {
      if (first_frame_state.first_AFO_come)
        hal3a->triggerAFCalculation(AFO_info, ALGO_CYCLE3);
      if (first_frame_state.first_AAO_come)
        hal3a->trigger2ACalculation(AAO_info, ALGO_CYCLE3);
      if (first_frame_state.first_Custom_AAO_come)
        hal3a->triggerAFCalculation(CustomAAO_info, ALGO_CYCLE3);
    } break;
    case v1_0::kAFODep: {
      if (first_frame_state.first_request_come)
        hal3a->triggerAFCalculation(AFO_info, ALGO_CYCLE3);
    } break;
    case v1_0::kAAODep: {
      if (first_frame_state.first_request_come)
        hal3a->trigger2ACalculation(AAO_info, ALGO_CYCLE3);
    } break;
    case v1_0::kCustomAAODep: {
      if (first_frame_state.first_request_come)
        hal3a->triggerAFCalculation(CustomAAO_info, ALGO_CYCLE3);
    } break;
    default: break;
  }
}

int32_t EventObserver::setControl(const uint32_t sensor_index,
                                  const uint64_t request_id,
                                  const mtk_hal3a_metaset& r_hal3a_metaset) {
  auto blackBoard = IHalBlackboard::getInstance(sensor_index);
  auto& slot = (*blackBoard)[request_id];
  slot.request_id   = request_id;
  slot.metaset      = r_hal3a_metaset;
  blackBoard->updateIndex(request_id, mtk_dependency_type::kMetaDep);
  blackBoard->updateBoardCache(request_id);

  Hal3ANode::getInstance(sensor_index)->
               setControl(request_id, r_hal3a_metaset);

  std::vector<v1_0::mtk_event> ready_event_list;
  // Obtain a set of Event whose dependency is fulfilled
  if (__builtin_expect((request_id >> 32) == FIRST_REAL_REQ_PREFIX &&
      m_cycle_record[sensor_index] == ALGO_CYCLE4, 0)) {
    auto& first_frame_state = blackBoard->getFirstFrameState();
    std::lock_guard<std::mutex> lock(first_frame_state.special_case_lk);
    first_frame_state.first_request_come =
      !r_hal3a_metaset.dummy && !r_hal3a_metaset.skip_exposure_setting;
    runSpecialCase(sensor_index, v1_0::kMetaDep);
  }
  {
    std::lock_guard<std::mutex> autoLock(slot.dependency_lock);
    slot.dependency_prefix.meta_prefix = request_id >> 32;
    getReadyEvents(sensor_index, slot, v1_0::kMetaDep, ready_event_list);
  }

  // Trigger ready event
  triggerEvent(sensor_index, slot, ready_event_list);
  return 0;
}

int32_t EventObserver::setSttBuffer(const uint32_t sensor_index,
                                    const mtk_hal3a_stt_info& stt_info) {
  auto blackBoard = IHalBlackboard::getInstance(sensor_index);
  uint32_t act_items = stt_info.flag.stt_active_items;
  uint64_t reqPrefix = stt_info.flag.request_id +
                       (m_cycle_record[sensor_index] << 32);
  bool     is_AAO    = act_items & Mtk3ASttTypeId::kAAO;
  bool     is_AFO    = act_items & Mtk3ASttTypeId::kAFO;
  bool     is_CustomAAO = act_items & Mtk3ASttTypeId::kCustomAAO;
  auto&    slot = (*blackBoard)[reqPrefix];

  if (is_AAO) {
    Hal3ANode::getInstance(sensor_index)->
               NotifyFlashPolicy(stt_info.flag.request_id);
  }

  if (is_AAO &&
      !memcpy(slot.AAOgroup.data(), &stt_info, sizeof(mtk_hal3a_stt_info))) {
    HAL_LLE1("memcpy error");
  }

  if (is_AFO &&
      !memcpy(slot.AFOgroup.data(), &stt_info, sizeof(mtk_hal3a_stt_info))) {
    HAL_LLE1("memcpy error");
  }

  if (is_CustomAAO && !memcpy(slot.CustomAAOgroup.data(),
      &stt_info, sizeof(mtk_hal3a_stt_info))) {
    HAL_LLE1("memcpy error");
  }

  HAL_LLD1("sensor:%u, stt info(#%#lx/#%d): act_item(%d), AAO(%d), AFO(%d)",
            sensor_index, stt_info.flag.request_id,
            (int32_t)stt_info.flag.request_id, act_items, is_AAO, is_AFO);

  std::vector<v1_0::mtk_event> ready_event_list;
  if (__builtin_expect((stt_info.flag.request_id >> 32) == PRIMARY_PREFIX &&
      m_cycle_record[sensor_index] == ALGO_CYCLE4, 0)) {
    auto& first_frame_state = blackBoard->getFirstFrameState();
    std::lock_guard<std::mutex> lock(first_frame_state.special_case_lk);
    if (is_AFO) {
      first_frame_state.first_AFO_come = true;
      runSpecialCase(sensor_index, v1_0::kAFODep);
    }
    if (is_AAO) {
      first_frame_state.first_AAO_come = true;
      runSpecialCase(sensor_index, v1_0::kAAODep);
    }
    if (is_CustomAAO) {
      first_frame_state.first_Custom_AAO_come = true;
      runSpecialCase(sensor_index, v1_0::kCustomAAODep);
    }
  }
  {
    std::lock_guard<std::mutex> autoLock(slot.dependency_lock);
    if (is_AFO) {
      slot.dependency_prefix.AFO_prefix = stt_info.flag.request_id >> 32;
      getReadyEvents(sensor_index, slot,
                     mtk_dependency_type::kAFODep, ready_event_list);
      blackBoard->updateIndex(reqPrefix, mtk_dependency_type::kAFODep);
    }
    if (is_AAO) {
      slot.dependency_prefix.AAO_prefix = stt_info.flag.request_id >> 32;
      getReadyEvents(sensor_index, slot,
                     mtk_dependency_type::kAAODep, ready_event_list);
      blackBoard->updateIndex(reqPrefix, mtk_dependency_type::kAAODep);
    }
    if (is_CustomAAO) {
      slot.dependency_prefix.CustomAAO_prefix = stt_info.flag.request_id >> 32;
      getReadyEvents(sensor_index, slot,
                     mtk_dependency_type::kCustomAAODep, ready_event_list);
      blackBoard->updateIndex(reqPrefix, mtk_dependency_type::kCustomAAODep);
    }
  }
  triggerEvent(sensor_index, slot, ready_event_list);
  return 0;
}

int32_t EventObserver::getSetting(const uint32_t sensor_idx,
                                  uint64_t request_id,
                                  uint64_t alternative_request_id,
                                  bool on_ready,
                                  mtk_hal3a_setting& p_hal3a_setting) {
  return Hal3ANode::getInstance(sensor_idx)->getSetting(request_id,
                                                        alternative_request_id,
                                                        on_ready,
                                                        p_hal3a_setting);
}

int32_t EventObserver::getResult(uint32_t m_sensor_index,
                                 uint64_t request_id,
                                 mtk_hal3a_metaset* p_hal3a_metaset) {
  return Hal3ANode::getInstance(m_sensor_index)->
                    getResult(request_id, p_hal3a_metaset);
}

int32_t EventObserver::getInitialInfo(const uint32_t sensor_idx,
                         const v1_0::mtk_hal3a_config& r_hal3a_config,
                               v1_0::mtk_hal3a_initial_info& info) {
  return Hal3ANode::getInstance(sensor_idx)->
                    getInitialInfo(r_hal3a_config, info);
}

int32_t EventObserver::lightWeightReConfig(const uint32_t sensor_idx,
                        const v1_0::mtk_hal3a_config& r_hal3a_config) {
  return Hal3ANode::getInstance(sensor_idx)->
                    lightWeightReConfig(r_hal3a_config);
}

int32_t EventObserver::config(const uint32_t sensor_idx,
                const v1_0::mtk_hal3a_config& r_hal3a_config) {
  return Hal3ANode::getInstance(sensor_idx)->config(r_hal3a_config);
}

int32_t EventObserver::streamOn(const uint32_t sensor_idx) {
  IHalBlackboard::getInstance(sensor_idx)->reset();
  return Hal3ANode::getInstance(sensor_idx)->streamOn();
}

int32_t EventObserver::streamOff(const uint32_t sensor_idx) {
  return Hal3ANode::getInstance(sensor_idx)->streamOff();
}

int32_t EventObserver::prePause(const uint32_t sensor_idx,
                                uint64_t request_id) {
  return Hal3ANode::getInstance(sensor_idx)->prePause(request_id);
}

int32_t EventObserver::pause(const uint32_t sensor_idx, uint64_t request_id) {
  return Hal3ANode::getInstance(sensor_idx)->pause(request_id);
}

int32_t EventObserver::resume(const uint32_t sensor_idx) {
  IHalBlackboard::getInstance(sensor_idx)->reset();
  return Hal3ANode::getInstance(sensor_idx)->resume();
}

bool EventObserver::availableForNextRequest(const uint32_t sensor_idx) {
  return Hal3ANode::getInstance(sensor_idx)->availableForNextRequest();
}

int32_t EventObserver::notifyStartOfFrame(const uint32_t sensor_idx,
                            const v1_0::mtk_hal3a_sof_info& r_3a_sof_info) {
  return Hal3ANode::getInstance(sensor_idx)->notifyStartOfFrame(r_3a_sof_info);
}

bool EventObserver::isNeed3APaddingAndCount(const uint32_t sensor_idx,
                                                  uint64_t request_id) {
  return Hal3ANode::getInstance(sensor_idx)->
                    isNeed3APaddingAndCount(request_id);
}

void EventObserver::notifyEnQRequestId(const uint32_t sensor_idx,
                                             uint64_t request_id) {
  Hal3ANode::getInstance(sensor_idx)->notifyEnQRequestId(request_id);
}

void EventObserver::queryScenario(const uint32_t sensor_idx, int32_t& scenario,
  std::vector<uint8_t>* const v_scen_param_buf) {
  Hal3ANode::getInstance(sensor_idx)->queryScenario(scenario, v_scen_param_buf);
}

int32_t EventObserver::getDebugInfo(const uint32_t sensor_idx,
                                    v1_0::mtk_hal3a_debug& debug) {
  return Hal3ANode::getInstance(sensor_idx)->getDebugInfo(debug);
}

void EventObserver::notifyPeripheralResume(uint32_t sensor_idx) {
  Hal3ANode::getInstance(sensor_idx)->notifyPeripheralResume();
}

void EventObserver::waitPeripheralResumeDone(uint32_t sensor_idx) {
  Hal3ANode::getInstance(sensor_idx)->waitPeripheralResumeDone();
}

int32_t EventObserver::getStatBufferSize(uint32_t sensor_idx) {
  return Hal3ANode::getInstance(sensor_idx)->getStatBufferSize();
}

int32_t EventObserver::doOfflineAWB(uint32_t sensor_idx,
                                    const mtk_hal3a_offlineAWB_input& in,
                                    mtk_hal3a_offlineAWB_output& out) {
  return Hal3ANode::getInstance(sensor_idx)->doOfflineAWB(in, out);
}

void EventObserver::GetMultiWBRemapping(uint32_t sensor_idx,
                                           mtk_wb_remap_info& r_wb_remap_info,
                                           NSCam::IMetadata* p_Bss_imeta) {
  Hal3ANode::getInstance(sensor_idx)->
             GetMultiWBRemapping(r_wb_remap_info, p_Bss_imeta);
}

int32_t EventObserver::getSerialPrefix(const uint32_t sensor_idx) {
  return Hal3ANode::getInstance(sensor_idx)->getSerialPrefix();
}

int32_t EventObserver::notifyAbnormalFrmID(const uint32_t sensor_idx,
                                          int64_t abnormalID) {
  return Hal3ANode::getInstance(sensor_idx)->notifyAbnormalFrmID(abnormalID);
}

int64_t EventObserver::getLatestSettingID(uint32_t sensor_idx) {
  return Hal3ANode::getInstance(sensor_idx)->getLatestSettingID();
}

int32_t EventObserver::notifyPowerOn(const uint32_t sensor_idx) {
  return Hal3ANode::getInstance(sensor_idx)->notifyPowerOn();
}

int32_t EventObserver::notifyPowerOff(const uint32_t sensor_idx) {
  IHalBlackboard::getInstance(sensor_idx)->resetBoardStatic();
  return Hal3ANode::getInstance(sensor_idx)->notifyPowerOff();
}

int32_t EventObserver::get3APolicy(const uint32_t sensor_idx,
                    const mtk_hal3a_policy_input& in,
                          mtk_hal3a_policy_output* const policy) {
  return Hal3ANode::getInstance(sensor_idx)->get3APolicy(in, policy);
}

int32_t EventObserver::get3AInfo(const uint32_t sensor_idx,
                                 mtk_hal3a_info* const info) {
  return Hal3ANode::getInstance(sensor_idx)->get3AInfo(info);
}

void EventObserver::get3ASttInfo(const uint32_t sensor_idx, int32_t sensor_mode,
                                 mtk_3a_stt_info* const stt_info) {
  Hal3ANode::getInstance(sensor_idx)->get3ASttInfo(sensor_mode, stt_info);
}

int32_t EventObserver::setFDInfo(const uint32_t sensor_idx, void* prFaces,
                                 Mtk3AFaceForceCtrl fd_control) {
  return Hal3ANode::getInstance(sensor_idx)->setFDInfo(prFaces, fd_control);
}
// Plugin function
int32_t EventObserver::setOTInfo(const uint32_t sensor_idx,
                                 const ObjectTrackingInfo& info) {
  return Hal3ANode::getInstance(sensor_idx)->setOTInfo(info);
}

int32_t EventObserver::setBokehAFInfo(const uint32_t sensor_idx,
                                      const StereoHAL::GF_INFO_TO_AF& info) {
  return Hal3ANode::getInstance(sensor_idx)->setBokehAFInfo(info);
}

int32_t EventObserver::notifyCamsysInfoChange(const uint32_t sensor_idx,
                                              const mtk_camsys_info& info) {
  return Hal3ANode::getInstance(sensor_idx)->
                    notifyCamsysInfoChange(info);
}

int32_t EventObserver::sync2ASetting(const uint32_t sensor_idx,
                                           uint64_t request_id,
                            const v1_0::mtk_hal3a_metaset& r_hal3a_metaset) {
  return Hal3ANode::getInstance(sensor_idx)->
                    sync2ASetting(request_id, r_hal3a_metaset);
}

int32_t EventObserver::notifyInflightCapture(const uint32_t sensor_idx) {
  return Hal3ANode::getInstance(sensor_idx)->notifyInflightCapture();
}

void EventObserver::initAOVDbUtil(const uint32_t sensor_idx) {
  Hal3ANode::getInstance(sensor_idx)->initAOVDbUtil();
}

uint32_t EventObserver::getAOVInitBufSize(const uint32_t sensor_idx,
                                          const mtk_aov_init_input& input) {
  return Hal3ANode::getInstance(sensor_idx)->getAOVInitBufSize(input);
}

void EventObserver::getAOVInitInfo(const uint32_t sensor_idx,
                                   intptr_t p_buf, const uint32_t buf_size) {
  Hal3ANode::getInstance(sensor_idx)->getAOVInitInfo(p_buf, buf_size);
}

void EventObserver::unInitAOVAssist(const uint32_t sensor_idx) {
  Hal3ANode::getInstance(sensor_idx)->unInitAOVAssist();
}

}  // namespace hal3a
}  // namespace mtk
