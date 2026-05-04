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
 * @file ISync3Wrapper.h
 * @brief Declarations of sync3A wrapper interfaces
 */
#ifndef AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_ISYNC3AWRAPPER_H_
#define AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_ISYNC3AWRAPPER_H_

#include <aaahal/source/Hal3A/sync3a_wrapper/Sync3ADataDef.h>

// std lib
#include <mutex>
#include <vector>

namespace mtk {
namespace hal3a {

/************ sync3a mgr info ************/
struct mtk_sync_mgr_data {
  uint32_t master_idx;
  std::vector<uint32_t> v_slave_idx;
  uint32_t sync2a_mode;
  int32_t low_fps;
  // multi cam feature mode
  uint32_t feature_mode;
  uint32_t opt;
  std::vector<fov_align_result> fov_result;
  uint32_t sync3a_scenario;

  mtk_sync_mgr_data()
      : master_idx(0)
      , sync2a_mode(0)
      , low_fps(0)
      , feature_mode(kMULTI_CAM_FEATURE_MODE_ZOOM)
      , opt(0)
      , sync3a_scenario(0) {
    v_slave_idx.clear();
    v_slave_idx.shrink_to_fit();
    fov_result.clear();
    fov_result.shrink_to_fit();
  }

  void clear_vector() {
    v_slave_idx.clear();
    v_slave_idx.shrink_to_fit();
    fov_result.clear();
    fov_result.shrink_to_fit();
  }
};

struct mtk_sync_mgr_ae_data : mtk_sync_mgr_data {
  uint32_t synchw_mode;
  std::vector<uint32_t> v_sensor_type;
  int32_t zoom_ratio;
  int32_t ae_master_idx;

  mtk_sync_mgr_ae_data()
      : mtk_sync_mgr_data()
      , synchw_mode(0)
      , zoom_ratio(0)
      , ae_master_idx(-1) {
    v_sensor_type.clear();
    v_sensor_type.shrink_to_fit();
  }

  void clear_vector() {
    v_sensor_type.clear();
    v_sensor_type.shrink_to_fit();
  }
};

struct mtk_sync_mgr_awb_data : mtk_sync_mgr_data {
  int32_t awb_master_idx;

  mtk_sync_mgr_awb_data()
      : mtk_sync_mgr_data()
      , awb_master_idx(-1) {}
};

struct mtk_sync_mgr_af_data : mtk_sync_mgr_data {
  mtk_sync_mgr_af_data() : mtk_sync_mgr_data() {}
};

struct mtk_sync_mgr_tone_data : mtk_sync_mgr_data {
  uint32_t self_sensor_idx;
  int32_t ae_master_idx;
  mtk_sync_mgr_tone_data() : mtk_sync_mgr_data(),
  self_sensor_idx(0),
  ae_master_idx(-1) {}
};

class ISync3AWrapper {
 public:
  ISync3AWrapper() = default;
  virtual ~ISync3AWrapper() = default;

 public:
  /**
   * @brief Get instance of ISync3AWrapper
   */
  static ISync3AWrapper* GetInstance();

  /**
   * @brief Sync3A wrapper control life cycle by hal3a life cycle
   * @param [in] sensor_idx: sensor device index by different thread
   * @return true: success, false: error
   */
  virtual int32_t Init(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Sync3A wrapper control life cycle by hal3a life cycle
   * @param [in] sensor_idx: sensor device index by different thread
   * @return true: success, false: error
   */
  virtual int32_t Uninit(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Sync3A config data by hal3a
   * @param [in] sensor_idx: sensor idx by different thread
   * @param [in] r_sync3a_config: config static param info
   */
  virtual void Config(const uint32_t& sensor_idx,
                      const mtk_sync3a_config& r_sync3a_config) = 0;

  /**
   * @brief Sync3A life cycle by hal3a
   * @param [in] sensor_idx: sensor idx
   * @return true: success, false: error
   */
  virtual int32_t StreamOn(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Sync3A life cycle by hal3a
   * @param [in] sensor_idx: sensor idx
   * @return true: success, false: error
   */
  virtual int32_t StreamOff(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Sync3A life cycle by hal3a
   * @param [in] sensor_idx: sensor idx
   * @return true: success, false: error
   */
  virtual int32_t Pause(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Sync3A life cycle by hal3a
   * @param [in] sensor_idx: sensor idx
   * @return true: success, false: error
   */
  virtual int32_t Resume(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Sync3A wrapper to control mgr API
   * @param [in] sensor_idx: sensor device index by different thread
   * @param [in] request_number: request number of difference sensor
   * @param [in] r_sync3a_ae_data: sync ae mgr data
   * @param [in] r_sync3a_tone_data: sync tone mgr data
   * @return true: success, false: error
   */
  virtual int32_t SyncCalc(const uint32_t& sensor_idx,
                           const uint32_t& request_number,
                           mtk_sync_mgr_ae_data& r_sync3a_ae_data,
                           mtk_sync_mgr_tone_data& r_sync3a_tone_data) = 0;

  /**
   * @brief Offline Sync Calc for AWB.
   * @param [in] sensor_idx: sensor device index by different thread
   * @param [in] request_number: request number of difference sensor
   * @param [in] r_sync_awb_data: awb mgr data
   */
  virtual bool OfflineSyncAwb(const uint32_t& sensor_idx,
                              const uint32_t& request_number,
                              mtk_sync_mgr_awb_data& r_sync3a_awb_data) = 0;

  /**
   * @brief Notify AE not to do sync
   * @param [in] sensor_idx: sensor device index by different thread
   * @param [in] request_number: request number of difference sensor
   * @param [in] r_sync3a_ae_data: sync ae mgr data
   * @param [in] r_sync3a_awb_data: sync awb mgr data
   * @param [in] r_sync3a_tone_data: sync tone mgr data
   * @return true: success, false: error
   */
  virtual int32_t NotifyAENoSync(const uint32_t& sensor_idx,
                                 const uint32_t& request_number,
                                 mtk_sync_mgr_ae_data& r_sync3a_ae_data) = 0;

  /**
   * @brief call sync af mgr
   * @param [in] sensor_idx: sensor device index by different thread
   * @param [in] r_sync_af_data: sync af mgr data
   * @return true: success, false: error
   */
  virtual bool SyncAfMain(const uint32_t& sensor_idx,
                          mtk_sync_mgr_af_data& r_sync_af_data) = 0;
};  // ISync3AWrapper

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_ISYNC3AWRAPPER_H_
