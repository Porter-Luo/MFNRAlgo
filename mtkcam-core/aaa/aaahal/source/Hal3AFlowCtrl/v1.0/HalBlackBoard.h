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

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HALBLACKBOARD_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HALBLACKBOARD_H_

#include <stdio.h>
#include <atomic>
#include <shared_mutex>
#include <deque>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>
#include <string>
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHalBlackBoard.h"
#include "mtkcam-core/aaahal/aaa_hal/aaa_hal_def.h"
#include "mtkcam-core/aaahal/aaa_hal_ctrl/hal3a_stt_info.h"

using index_t = size_t;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_hal3a_stt_info;
using mtk::hal3a::v1_0::mtk_blackboard_slot;
using mtk::hal3a::v1_0::mtk_dependency_type;
using mtk::hal3a::v1_0::mtk_blackboard_static;
using mtk::hal3a::v1_0::mtk_blackboard_cache;
using mtk::hal3a::v1_0::firstFrameState;
using mcam::Utils::PdBlockInfoT;
using std::atomic;
using std::condition_variable;
using std::deque;
using std::function;
using std::list;
using std::move;
using std::mutex;
using std::recursive_mutex;
using std::shared_ptr;
using std::unordered_map;
using std::vector;

namespace mtk {
namespace hal3a {

class HalBlackboard: public IHalBlackboard {
 public:
  /**
   * @brief Constructor of HalBlackboard
   */
  explicit HalBlackboard(const uint32_t _sensor_idx);

  /**
   * @brief Destructor of HalBlackboard
   */
  ~HalBlackboard() = default;

  /**
   * @brief Ban the action of Copy
   */
  HalBlackboard(const HalBlackboard&)               = delete;
  HalBlackboard& operator=(const HalBlackboard&)    = delete;
  HalBlackboard(HalBlackboard&&)                    = delete;
  HalBlackboard& operator=(HalBlackboard&&)         = delete;

  /**
   * @brief get the specific slot of blackboard
   * @param [in] mtk_dependency_type: kMetaDep, kAAODep, or kAFODep
   * @param [in] steps: the step starting from given base
   * @return a const slot of blackboard
   */
  const mtk_blackboard_slot& at(enum mtk_dependency_type, size_t steps);

  /**
   * @brief get the specific slot of blackboard
   * @param [in] request_id: the request_id of blackboard
   * @return a const slot of blackboard
   */
  const mtk_blackboard_slot& readBoard(uint64_t request_id);

  /**
   * @brief get the specific slot of metadata in blackboard without lock
   * @param [in] request_id: the request_id of blackboard
   * @return a slot of metadata in blackboard
   */
  mtk_hal3a_metaset& getBoardMeta(uint64_t request_id);

  /**
   * @brief get the unique lock of blackboard
   * @return shared_mutex
   */
  std::shared_mutex& getBlackboardLock();

  /**
   * @brief get the static data from blackboard
   * @return a const mtk_blackboard_static
   */
  const mtk_blackboard_static& readBoardStatic();

  /**
   * @brief write static sensor data to blackboard
   * @param [in] sensor_info will cast to SensorInitialDynamicInfo
   * @return true - Success update
   */
  bool initBoardStaticSensor(void* sensor_info);

  /**
   * @brief get size of blackboard
   * @return board_size
   */
  inline uint32_t size();
  /************ 3A Engine Provider ************/
  /**
   * @brief read pd info only
   * @param [in] pOutputInfo: pd block struct
   * @return 0 - success, -1 - failed
   */
  int32_t readPdBlockInfo(struct std::vector<PdBlockInfoT>& pOutputInfo);

  /**
   * @brief write data to board cache
   * @param [in] pMeta: new IMetadata
   * @return 0 - success, -1 - failed
   */
  int32_t setBoardCache(NSCam::IMetadata& pMeta);

  /**
   * @brief operating board cache
   * @return 0 - success, -1 - failed
   */
  int32_t updateBoardCache(uint64_t request_id);

  firstFrameState& getFirstFrameState() {
    return m_first_frame_state;
  }

 private:
  /**
   * @brief get the specific slot of blackboard
   * @param [in] request_id: the request_id of blackboard
   * @return a slot of blackboard
   */
  mtk_blackboard_slot& operator[](uint64_t request_id);

  /**
   * @brief get the specific slot of blackboard
   * @param [in] index: the "index"-th slot of blackboard
   * @return a slot of blackboard
   */
  const mtk_blackboard_slot& getSlotByIndex(const uint32_t index);

  /**
   * @brief resize the size of blackboard
   * @param [in] size: size should be power of 2
   * @return board_size
   */
  size_t resize(const size_t size);

  /**
   * @brief clear the blackboard slot
   * @return
   */
  void reset();

  /**
   * @brief clear the blackboard static info
   * @return
   */
  bool resetBoardStatic();

  /**
   * @brief update latest index of the blackboard
   * @param request_id: id of AP request
   * @param mtk_dependency_type: kMetaDep, kAAODep, or kAFODep
   */
  void updateIndex(uint64_t request_id, enum mtk_dependency_type);

  /**
   * @brief easy for filter pre/suf-32bit request id
   * @param [in] request_id: id of AP request from MW
   * @return P1prefix or FrameID
   */
  inline uint32_t getPrefix(uint64_t request_id);
  inline uint32_t getFrameID(uint64_t request_id);

  index_t board_mask;  // = board_len-1;
  vector<mtk_blackboard_slot> board;
  mtk_blackboard_static board_static;
  mtk_blackboard_cache board_cache;
  firstFrameState m_first_frame_state;
  //!< xxx_a indicates current available slot for xxx
  std::atomic<index_t> meta_as, aao_as, afo_as, customAao_as;
  uint32_t m_sensor_idx;
  mutable std::shared_mutex m_slot_lock;
};


};  // namespace hal3a
};  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_HALBLACKBOARD_H_
