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
#define LOG_TAG "HalBlackBoard"

#include <functional>
#include <iterator>
#include <iomanip>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <list>
#include <map>
#include <algorithm>
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHalBlackBoard.h"
#include "mtkcam-halif/utils/aaa/1.x/I3AProvider.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/HalBlackBoard.h"
#include "common/include/3a_hal_log.h"
#include "common/include/Property.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_hal3a_stt_info;
using mtk::hal3a::v1_0::mtk_blackboard_slot;
using mtk::hal3a::v1_0::mtk_blackboard_static;
using mtk::hal3a::SensorInitialDynamicInfo;
using std::function;
using std::lock_guard;
using std::shared_ptr;
using std::make_shared;
using std::map;
using std::mutex;
using std::vector;

namespace mtk {
namespace hal3a {

class hal3aMultiton {
  static const uint32_t array_size = 12;
  std::array<std::shared_ptr<HalBlackboard>, array_size> array_multiton;
  std::array<std::once_flag, array_size> once_flags;
  std::map<uint32_t, std::shared_ptr<HalBlackboard>> map_multiton;
  std::shared_mutex map_lock;

  std::shared_ptr<HalBlackboard> getMapMultiton(uint32_t sensor_idx) {
    {
      std::shared_lock<std::shared_mutex> lock(map_lock);
      auto iter = map_multiton.find(sensor_idx);
      if (__builtin_expect(iter != map_multiton.end(), 1))
        return iter->second;
    }

    std::unique_lock<std::shared_mutex> lock(map_lock);
    if (map_multiton.find(sensor_idx) != map_multiton.end()) {
      return map_multiton[sensor_idx];
    } else {
      map_multiton[sensor_idx] = std::make_unique<HalBlackboard>(sensor_idx);
      return map_multiton[sensor_idx];
    }
  }

  inline std::shared_ptr<HalBlackboard> getArrayMultiton(uint32_t sensor_idx) {
    std::call_once(once_flags[sensor_idx], [&]() {
      array_multiton[sensor_idx] = std::make_unique<HalBlackboard>(sensor_idx);
      HAL_LLD0("HalBlackboard instance sensor:%u is created", sensor_idx);
    });
    return array_multiton[sensor_idx];
  }

 public:
  inline std::shared_ptr<HalBlackboard> operator[](uint32_t sensor_index) {
    if (sensor_index < array_size)
      return getArrayMultiton(sensor_index);
    return getMapMultiton(sensor_index);
  }
};

static hal3aMultiton g_miltiton_HalBlackboard;
std::shared_ptr<IHalBlackboard>
                IHalBlackboard::getInstance(const uint32_t sensor_idx) {
  return g_miltiton_HalBlackboard[sensor_idx];
}

HalBlackboard::HalBlackboard(const uint32_t sensor_idx)
  : meta_as(0)
  , aao_as(0)
  , afo_as(0)
  , customAao_as(0)
  , m_sensor_idx(sensor_idx) {
    HalBlackboard::resize(DEFAULT_BOARD_LEN);
    for (int i = 0; i < board.size(); i++) {
      board[i].AAOgroup.resize(sizeof(mtk_hal3a_stt_info));
      board[i].AFOgroup.resize(sizeof(mtk_hal3a_stt_info));
      board[i].CustomAAOgroup.resize(sizeof(mtk_hal3a_stt_info));
    }
  }

/*****************************************************/
/****************   Read BlackBoard   ****************/
/*****************************************************/
const mtk_blackboard_slot& HalBlackboard::at(enum mtk_dependency_type type,
                                       size_t steps) {
  index_t index;

  if (steps > board.size())
    HAL_LLW1("steps has exceeded the size of the board(%lu)", board.size());

  // get current index with dependency type
  if (type == mtk_dependency_type::kAAODep)
    index = aao_as.load();
  else if (type == mtk_dependency_type::kAFODep)
    index = afo_as.load();
  else if (type == mtk_dependency_type::kCustomAAODep)
    index = customAao_as.load();
  else
    index = meta_as.load();

  index += steps;
  // while (steps < 0) steps += board.size();

  // std::shared_lock<std::shared_mutex> lock(m_slot_lock);
  mtk_blackboard_slot& slot = board[index & board_mask];
  HAL_LLD1("[idx(%u)] - At HalBlackboard index(%d), req_id(#%#lx)",
                      m_sensor_idx, (int32_t)index, slot.request_id);
  CAM_ULOGM_ASSERT(!(&slot == NULL), "[%s] index(#%#lx/#%d) is null!",
                                __FUNCTION__, index, (int32_t)index);
  return slot;
}

mtk_blackboard_slot& HalBlackboard::operator[](uint64_t request_id) {
  // handle if request_id only has frameID (32 bits)
  uint32_t prefix = getPrefix(request_id);
  CAM_ULOGM_ASSERT(prefix, "Invalid request_id (%lx)!", request_id);

  mtk_blackboard_slot& slot = board[prefix & board_mask];

  if (__builtin_expect(getFrameID(slot.request_id) !=
                       getFrameID(request_id), 0)) {
    // HAL_LLW1("HalBlackboard does not have req(#%#lx/#%d), "
    // "current index is req(#%#lx/#%d)!", request_id, (int32_t)request_id,
    // slot.request_id, (int32_t)slot.request_id);
  }

  return slot;
}

const mtk_blackboard_slot& HalBlackboard::getSlotByIndex(const uint32_t index) {
  CAM_ULOGM_ASSERT(index < board.size(),
      "Input %u is exceed board size %lu", index, board.size());
  return board[index];
}

const mtk_blackboard_slot& HalBlackboard::readBoard(uint64_t request_id) {
  // handle if request_id only has frameID (32 bits)
  uint32_t prefix = getPrefix(request_id);
  CAM_ULOGM_ASSERT(prefix, "Invalid request_id (%lx)!", request_id);

  mtk_blackboard_slot& slot = board[prefix & board_mask];

  if (__builtin_expect(getFrameID(slot.request_id) !=
                       getFrameID(request_id), 0)) {
    HAL_LLW1("[idx(%u)] ASSERTION: req(#%#lx/#%d) has been flushed out, "
    "current index is req(#%#lx/#%d)!", m_sensor_idx, request_id,
    (int32_t)request_id, slot.request_id, (int32_t)slot.request_id);
  }

  return slot;
}

mtk_hal3a_metaset& HalBlackboard::getBoardMeta(uint64_t request_id) {
  // handle if request_id only has frameID (32 bits)
  uint32_t prefix = getPrefix(request_id);
  CAM_ULOGM_ASSERT(prefix, "Invalid request_id (%lx)!", request_id);

  mtk_blackboard_slot& slot = board[prefix & board_mask];

  if (__builtin_expect(getFrameID(slot.request_id) !=
                       getFrameID(request_id), 0)) {
    HAL_LLW1("[idx(%u)] ASSERTION: req(#%#lx/#%d) has been flushed out, "
    "current index is req(#%#lx/#%d)!", m_sensor_idx, request_id,
    (int32_t)request_id, slot.request_id, (int32_t)slot.request_id);
  }

  return slot.metaset;
}

std::shared_mutex& HalBlackboard::getBlackboardLock() {
  return m_slot_lock;
}

const mtk_blackboard_static& HalBlackboard::readBoardStatic() {
  HAL_LLD1("[idx(%u)] Read Halblackboard static data", m_sensor_idx);

  if (!board_static.isUpdateDone) {
    HAL_LLE1("[idx(%u)] board_static is null!", m_sensor_idx);
  }
  return board_static;
}

bool HalBlackboard::initBoardStaticSensor(void* sensor_info) {
  auto& sensor_init_dynamic_info =
        *(reinterpret_cast<SensorInitialDynamicInfo*>(sensor_info));

  std::unique_lock<std::shared_mutex> wLock(board_static.rwlock);
  for (uint32_t i = 0; i < SENSOR_SCENARIO_ID_MAX; i++) {
    board_static.pd_blk_info[i] =
            sensor_init_dynamic_info.by_sensor_mode_info[i].pd_blk_info;
  }
  board_static.isUpdateDone = true;
  HAL_LLD1("[idx(%u)] Write static sensor info to blackboard", m_sensor_idx);
  return true;
}

bool HalBlackboard::resetBoardStatic() {
  std::unique_lock<std::shared_mutex> wLock(board_static.rwlock);
  board_static.isUpdateDone = false;
  std::fill(board_static.pd_blk_info.begin(),
            board_static.pd_blk_info.end(), SET_PD_BLOCK_INFO_T());
  HAL_LLD1("[idx(%u)] Reset blackboard Static Info", m_sensor_idx);
  return true;
}

size_t HalBlackboard::resize(const size_t size) {
    const bool powerOfTwo = (size > 0) && !(size & (size - 1));
    CAM_ULOGM_ASSERT(powerOfTwo, "Blackboard size should be power of 2!");

    vector<mtk_blackboard_slot>(size).swap(board);
    board_mask = size - 1;

    return board.size();
}

inline uint32_t HalBlackboard::size() {
  return board.size();
}

void HalBlackboard::reset() {
  HAL_LLD1("[idx(%u)] +", m_sensor_idx);
  for (index_t index = 0; index < board.size(); ++index) {
    board[index].request_id = 0;
    // board[index].metaset = {};
    std::fill(board[index].AAOgroup.begin(), board[index].AAOgroup.end(), 0);
    std::fill(board[index].AFOgroup.begin(), board[index].AFOgroup.end(), 0);
    std::fill(board[index].CustomAAOgroup.begin(),
        board[index].CustomAAOgroup.end(), 0);
    board[index].dependency_prefix = {};
  }
  m_first_frame_state.reset();
  HAL_LLD1("[idx(%u)] - Blackboard slots have been reset!", m_sensor_idx);
  return;
}

void HalBlackboard::updateIndex(uint64_t request_id, mtk_dependency_type type) {
  uint32_t prefix = getPrefix(request_id);
  CAM_ULOGM_ASSERT(prefix, "Invalid request_id (%lx)!", request_id);

  index_t index = prefix & board_mask;
  if (type == mtk_dependency_type::kMetaDep) {
    meta_as = index;
    // HAL_LLD1("- Blackboard update index meta_as(%d)", (int)meta_as);
  } else if (type == mtk_dependency_type::kAAODep) {
    aao_as = index;
    // HAL_LLD1("- Blackboard update index aao_as(%d)", (int)aao_as);
  } else if (type == mtk_dependency_type::kAFODep) {
    afo_as = index;
    // HAL_LLD1("- Blackboard update index afo_as(%d)", (int)afo_as);
  } else if (type == mtk_dependency_type::kCustomAAODep) {
    customAao_as = index;
    // HAL_LLD1("- Blackboard update index customAao_aso_as(%d)",
    //     (int)customAao_as);
  } else {
    HAL_LLW1("[idx(%u)] - Blackboard update index fail!", m_sensor_idx);
  }
}
/*****************************************************/
/**************** Auxiliary Functions ****************/
/*****************************************************/
inline uint32_t HalBlackboard::getPrefix(uint64_t request_id) {
  return ((request_id >> 32) & 0xFFFFFFFF);
}

inline uint32_t HalBlackboard::getFrameID(uint64_t request_id) {
  return (request_id & 0xFFFFFFFF);
}

/*****************************************************/
/**************** 3A Engine Provider *****************/
/*****************************************************/
int32_t HalBlackboard::
readPdBlockInfo(struct vector<PdBlockInfoT>& pOutputInfo) {
  if (board_static.isUpdateDone) {
    pOutputInfo.resize(SENSOR_SCENARIO_ID_MAX);
    for (int i=0; i < SENSOR_SCENARIO_ID_MAX; i++) {
      std::vector<uint8_t> vec_info;
      vec_info.resize(sizeof(SET_PD_BLOCK_INFO_T));
      {
        std::shared_lock<std::shared_mutex> rLock(board_static.rwlock);
        if (!memcpy(vec_info.data(), &board_static.pd_blk_info[i],
                        sizeof(SET_PD_BLOCK_INFO_T))) {
          HAL_LLD1("memcpy error");
          return -1;
        }
      }
      pOutputInfo[i] =
          *(reinterpret_cast<mcam::Utils::PdBlockInfoT*>(vec_info.data()));
    }
    HAL_LLD1("[idx(%u)] Read PD Block Info Success", m_sensor_idx);
    return 0;
  } else {
    HAL_LLD1("[idx(%u)] PD Info has not been updated yet!", m_sensor_idx);
    return -1;
  }
}

int32_t HalBlackboard::setBoardCache(NSCam::IMetadata& pMeta) {
  if (pMeta.count() > 0) {
    {
    std::unique_lock<std::shared_mutex> wLock(board_cache.meta_rwlock);
    board_cache.meta_info.push_back(pMeta);
    }
    board_cache.hasMetaValue.store(true, std::memory_order_release);
    HAL_LLD1("[idx(%u)] Metadata write to Board Cache, hasMetaValue(%d)",
                m_sensor_idx, board_cache.hasMetaValue.load());
    return 0;
  }
  HAL_LLD1("[idx(%u)] Fail to write to Board Cache", m_sensor_idx);
  return -1;
}

int32_t HalBlackboard::updateBoardCache(uint64_t request_id) {
  uint32_t prefix = getPrefix(request_id);
  CAM_ULOGM_ASSERT(prefix, "Invalid request_id (%lx)!", request_id);

  mtk_blackboard_slot& slot = board[prefix & board_mask];

  if (board_cache.hasMetaValue.load(std::memory_order_acquire)) {
    std::vector<NSCam::IMetadata> local_meta;
    {
    std::unique_lock<std::shared_mutex> wLock(board_cache.meta_rwlock);
    local_meta = board_cache.meta_info;
    board_cache.meta_info.clear();
    }
    for (uint32_t i=0; i < local_meta.size(); i++) {
      slot.metaset.appMeta += local_meta[i];
    }
    board_cache.hasMetaValue.store(false, std::memory_order_release);
    HAL_LLD1("[idx(%u)] Metadata Cache has updated at req(#%#lx/#%d)",
              m_sensor_idx, request_id, (uint32_t)request_id);
    return 0;
  }
  return -1;
}
}  // namespace hal3a
}  // namespace mtk

/******************************************************************************
 *
 ******************************************************************************/
shared_ptr<mcam::Utils::I3AProvider>
  mcam::Utils::I3AProvider::getInstance(uint32_t sensor_idx) {
    return shared_ptr<mcam::Utils::I3AProvider>\
          (mtk::hal3a::IHalBlackboard::getInstance(sensor_idx));
}
