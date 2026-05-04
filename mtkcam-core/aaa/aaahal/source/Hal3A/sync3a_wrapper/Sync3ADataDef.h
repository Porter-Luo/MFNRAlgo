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
 * @file Sync3ADataDef.h
 * @brief Declarations of sync3A data define
 */
#ifndef AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_SYNC3ADATADEF_H_
#define AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_SYNC3ADATADEF_H_

// feature define
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>

// std lib
#include <time.h>
#include <array>
#include <mutex>
#include <unordered_map>
#include <vector>

/* (unit:us) */
#define GETTIMESTAMP(time)                                                \
  {                                                                       \
    struct timespec t;                                                    \
    uint64_t timestamp;                                                   \
                                                                          \
    t.tv_sec = t.tv_nsec = 0;                                             \
    timestamp = 0;                                                        \
    clock_gettime(CLOCK_MONOTONIC, &t);                                   \
    timestamp = (uint64_t)((t.tv_sec) * 1000000000LL + t.tv_nsec) / 1000; \
    time = timestamp;                                                     \
  }

namespace mtk {
namespace hal3a {

/**
 * @brief Sync3A support type
 */
enum Mtk3ASync3ASupport : uint8_t {
  kSYNC3A_SUPPORT_AE  = (1 << 0),  ///< support AE
  kSYNC3A_SUPPORT_AWB = (1 << 1),  ///< support AWB
  kSYNC3A_SUPPORT_AF  = (1 << 2)   ///< support AF
};

/**
 * @brief Synchronize mode of sync3A
 */
enum Mtk3ASync3ACondition : uint8_t {
  kSYNC3A_CONDITION_NONE   = 0,  ///< condition initail
  kSYNC3A_CONDITION_WAIT   = 1,  ///< condition wait
  kSYNC3A_CONDITION_POST   = 2,  ///< condition post
  kSYNC3A_CONDITION_FINISH = 3   ///< condition finish
};

/**
 * @brief config sync3A information
 * @details save unordered_map queue by sensor index
 *          provide from camControl
 *
 * @sensor_type: Be define by sensor. ex: SENSOR_RAW_MONO or SENSOR_RAW_Bayer
 * @af_support: is support af feature
 * @feature_mode: feature mode of multi cam
 * @cam_physical_numbers: physical camera number
 * @is_subsample_mode: subsample for more than the 30FPS
 */
struct mtk_sync3a_config {
  uint32_t sensor_type;
  bool af_support;
  uint32_t feature_mode;
  uint32_t cam_physical_numbers;
  bool is_subsample_mode;

  mtk_sync3a_config()
      : sensor_type(0),
        af_support(true),
        feature_mode(kMULTI_CAM_FEATURE_MODE_ZOOM),
        cam_physical_numbers(0),
        is_subsample_mode(false) {}
};

/**
 * @brief Control sync3A information from metadata
 * @details Need to save owns information by difference scenarios.
 *          Because timing of scenario is difference.
 *          Scenarios are synchronize and alignment mode.
 *
 * @master_idx: which sensor index is master which show preview.
 * @previous_master_idx: which sensor index is master
 *                       which show preview.
 *                       Previous master only use offline.
 * @previous_awb_master_idx: which sensor index is master
 *                           which show preview.
 *                           Previous master only use offline.
 * @awb_master_idx: which sensor index is master which show preview.
 * @v_slave_idx: which sensor indexes are slave which background.
 * @request_number: request number which is frame-to-frame hint.
 * @sync2a_mode: scenarios which is synchronize or alignment mode.
 * @syncaf_mode: sync af on/off.
 * @synchw_mode: sync hw on/off.
 * @sync_mode_count: How many sensors need frame-to-frame in synchronize mode.
 * @zoom_ratio: zoom ratio from app metadata.
 * @low_fps: low fps hint
 * @fov_result: fov result for module from 3rd algo.
 * @sync3a_scenario: many scenario which has online?�offline?�lagging...
 */
struct mtk_sync3a_control_info {
  uint32_t viewing_idx;
  uint32_t master_idx;
  uint32_t previous_master_idx;
  int32_t previous_awb_master_idx;
  int32_t previous_ae_master_idx;
  int32_t awb_master_idx;
  int32_t ae_master_idx;
  std::vector<uint32_t> v_slave_idx;
  std::vector<uint32_t> v_slave_idx_in_all_sensor;
  uint32_t request_number;
  uint32_t sync2a_mode;
  uint32_t syncaf_mode;
  uint32_t synchw_mode;
  uint32_t sync_mode_count;
  // other info
  int32_t zoom_ratio;
  int32_t low_fps;
  std::vector<fov_align_result> fov_result;
  int32_t sync3a_scenario;

  mtk_sync3a_control_info()
      : viewing_idx(0),
        master_idx(0),
        previous_master_idx(0),
        previous_awb_master_idx(-1),
        previous_ae_master_idx(-1),
        awb_master_idx(-1),
        ae_master_idx(-1),
        request_number(0),
        sync2a_mode(0),
        syncaf_mode(0),
        synchw_mode(0),
        sync_mode_count(0),
        zoom_ratio(0),
        low_fps(0),
        sync3a_scenario(kSYNC3A_SCENARIO_ONLINE_SYNC) {
    v_slave_idx.clear();
    v_slave_idx.shrink_to_fit();
    v_slave_idx_in_all_sensor.clear();
    v_slave_idx_in_all_sensor.shrink_to_fit();
    fov_result.clear();
    fov_result.shrink_to_fit();
  }

  void clear_slave_idx_vector() {
    v_slave_idx.clear();
    v_slave_idx.shrink_to_fit();
  }

  void clear_slave_idx_in_all_sensor_vector() {
    v_slave_idx_in_all_sensor.clear();
    v_slave_idx_in_all_sensor.shrink_to_fit();
  }

  void clear_fov_result_vector() {
    fov_result.clear();
    fov_result.shrink_to_fit();
  }

  void clear_vector() {
    clear_slave_idx_vector();
    clear_slave_idx_in_all_sensor_vector();
    clear_fov_result_vector();
  }
};

/**
 * @brief Control mgr data of sync
 * @details save control mgr data by sensor index.
 *
 * @opt: Module optional
 * @is_offline_sync: Hint for offline scenario
 * @sync3a_scenario: Hint difference scenario
 */
struct mtk_sync3a_ctrl_mgr_info {
  uint32_t opt;
  bool is_offline_sync;
  int32_t sync3a_scenario;

  mtk_sync3a_ctrl_mgr_info()
      : opt(0),
        is_offline_sync(0),
        sync3a_scenario(kSYNC3A_SCENARIO_ONLINE_SYNC) {}
};

/**
 * @brief Control status information which is used in Synchronize mode.
 * @details save unordered_map queue by frame number.
 *
 * @request_number: save request number which frame-to-frame
 *                  with difference sensor index.
 * @waiting_sensors_list: save waiting sensor indexes
 * @sync3a_Condition: judge sync type.
 * @time_stamp: save time stamp for finding oldest params.
 * @sync_mutex: sync condition variable use.
 * @sync_cv: sensors need to wait with frame-to-frame.
 * @ctrl_info: save unordered_map queue by sensor index.
 * @ctrl_mgr_info: save unordered_map queue by sensor index.
 */
struct mtk_sync_ctrl_status {
  uint32_t request_number;
  std::vector<uint32_t> waiting_sensors_list;
  Mtk3ASync3ACondition sync3a_Condition;
  uint64_t time_stamp;
  std::mutex sync_mutex;
  std::condition_variable sync_cv;
  std::unordered_map<uint32_t, mtk_sync3a_control_info> ctrl_info;
  std::unordered_map<uint32_t, mtk_sync3a_ctrl_mgr_info> ctrl_mgr_info;

  mtk_sync_ctrl_status()
      : request_number(0),
        sync3a_Condition(kSYNC3A_CONDITION_NONE),
        time_stamp(0),
        sync_mutex() {
    waiting_sensors_list.clear();
    waiting_sensors_list.shrink_to_fit();
  }
};

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_SYNC3ADATADEF_H_
