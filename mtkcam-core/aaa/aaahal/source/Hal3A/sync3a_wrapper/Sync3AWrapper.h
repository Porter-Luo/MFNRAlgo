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
 * @file Sync3Wrapper.h
 * @brief Declarations of sync3A wrapper
 */
#ifndef AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_SYNC3AWRAPPER_H_
#define AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_SYNC3AWRAPPER_H_

#include <aaahal/source/Hal3A/sync3a_wrapper/ISync3AWrapper.h>
#include <tone_sync_mgr.h>
#include "AeSync_mgr.h"
#include <af_sync_mgr.h>

namespace mtk {
namespace hal3a {

class Sync3AWrapper : public ISync3AWrapper {
 public:
  /**
   * @brief Get instance of Sync3AWrapper
   */
  static Sync3AWrapper* GetInstance();

  /**
   * @brief Sync3A wrapper control life cycle by hal3a life cycle
   * @param [in] sensor_idx: sensor device index by different thread
   * @return true: success, false: error
   */
  int32_t Init(const uint32_t& sensor_idx);

  /**
   * @brief Sync3A wrapper control life cycle by hal3a life cycle
   * @param [in] sensor_idx: sensor device index by different thread
   * @return true: success, false: error
   */
  int32_t Uninit(const uint32_t& sensor_idx);

  /**
   * @brief Sync3A config data by hal3a
   * @param [in] sensor_idx: sensor idx by different thread
   * @param [in] r_sync3a_config: config static param info
   */
  void Config(const uint32_t& sensor_idx,
              const mtk_sync3a_config& r_sync3a_config);

  /**
   * @brief Sync3A life cycle by hal3a
   * @param [in] sensor_idx: sensor idx
   * @return true: success, false: error
   */
  int32_t StreamOn(const uint32_t& sensor_idx);

  /**
   * @brief Sync3A life cycle by hal3a
   * @param [in] sensor_idx: sensor idx
   * @return true: success, false: error
   */
  int32_t StreamOff(const uint32_t& sensor_idx);

  /**
   * @brief Sync3A life cycle by hal3a
   * @param [in] sensor_idx: sensor idx
   * @return true: success, false: error
   */
  int32_t Pause(const uint32_t& sensor_idx);

  /**
   * @brief Sync3A life cycle by hal3a
   * @param [in] sensor_idx: sensor idx
   * @return true: success, false: error
   */
  int32_t Resume(const uint32_t& sensor_idx);

  /**
   * @brief Sync3A wrapper to control mgr API
   * @param [in] sensor_idx: sensor device index by different thread
   * @param [in] request_number: request number of difference sensor
   * @param [in] r_sync3a_ae_data: sync ae mgr data
   * @param [in] r_sync3a_tone_data: sync tone mgr data
   * @return true: success, false: error
   */
  int32_t SyncCalc(const uint32_t& sensor_idx,
                   const uint32_t& request_number,
                   mtk_sync_mgr_ae_data& r_sync3a_ae_data,
                   mtk_sync_mgr_tone_data& r_sync3a_tone_data);

  /**
   * @brief Offline Sync Calc for AWB.
   * @param [in] sensor_idx: sensor device index by different thread
   * @param [in] request_number: request number of difference sensor
   * @param [in] r_sync3a_awb_data: awb mgr data
   */
  bool OfflineSyncAwb(const uint32_t& sensor_idx,
                      const uint32_t& request_number,
                      mtk_sync_mgr_awb_data& r_sync3a_awb_data);
  /**
   * @brief Notify AE not to do sync
   * @param [in] sensor_idx: sensor device index by different thread
   * @param [in] request_number: request number of difference sensor
   * @param [in] r_sync3a_ae_data: sync ae mgr data
   * @param [in] r_sync3a_awb_data: sync awb mgr data
   * @param [in] r_sync3a_tone_data: sync tone mgr data
   * @return true: success, false: error
   */
  int32_t NotifyAENoSync(const uint32_t& sensor_idx,
                         const uint32_t& request_number,
                         mtk_sync_mgr_ae_data& r_sync3a_ae_data);

  /**
   * @brief call sync af mgr
   * @param [in] sensor_idx: sensor device index by different thread
   * @param [in] r_sync_af_data: sync af mgr data
   * @return true: success, false: error
   */
  bool SyncAfMain(const uint32_t& sensor_idx,
                  mtk_sync_mgr_af_data& r_sync_af_data);

 private:
  /**
   * @brief control sync ae mgr
   * @param [in] sensor_idx: sensor idx by different thread
   * @param [in] r_sync3a_config: config static param info
   * @return true: success, false: error
   */
  bool SyncAeConfig(const uint32_t& sensor_idx,
                    const mtk_sync3a_config& r_sync3a_config);

  /**
   * @brief call sync ae mgr
   * @param [in] sensor_idx: sensor idx
   * @param [in] request_number: request number of difference sensor
   * @param [in] r_sync3a_ae_data: sync ae mgr data
   * @param [in] is_do_sync: notify AE do sync or not
   * @return true: success, false: error
   */
  bool SyncAeMain(const uint32_t& sensor_idx,
                  const uint32_t& request_number,
                  mtk_sync_mgr_ae_data& r_sync3a_ae_data,
                  bool is_do_sync = true);

  /**
   * @brief call sync tone mgr
   * @param [in] sensor_idx: sensor idx
   * @param [in] request_number: request number of difference sensor
   * @param [in] r_sync3a_tone_data: sync tone mgr data
   * @return true: success, false: error
   */
  bool SyncToneMain(const uint32_t& sensor_idx,
                    const uint32_t& request_number,
                    mtk_sync_mgr_tone_data& r_sync3a_tone_data);

  /**
   * @brief collect sync awb mgr input data
   * @param [in] sensor_idx: sensor idx
   * @param [in] r_sync3a_awb_data: sync awb mgr data
   * @param [in] pAwbSyncInput: sync awb mgr input struct
   */
  void CollectSyncAwbData(const uint32_t& sensor_idx,
                          mtk_sync_mgr_awb_data& r_sync3a_awb_data,
                          void* pAwbSyncInput);

 private:
  Sync3AWrapper();
  ~Sync3AWrapper() = default;

 private:
  std::mutex m_sync_life_cycle_lock;
  uint32_t m_user;
  NS3Av3::AESyncMgr* m_ae_sync_mgr;
  ToneSyncMgr* m_tone_sync_mgr;
  AfSyncMgr* m_af_sync_mgr;
};  // Sync3AWrapper

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3A_SYNC3A_WRAPPER_SYNC3AWRAPPER_H_
