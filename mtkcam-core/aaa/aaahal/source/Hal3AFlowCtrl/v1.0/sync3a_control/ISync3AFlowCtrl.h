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
 * @file ISync3AFlowCtrl.h
 * @brief Declarations of Sync3A flow control interfaces
 */

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_ISYNC3AFLOWCTRL_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_ISYNC3AFLOWCTRL_H_

#include <aaahal/source/Hal3A/sync3a_wrapper/Sync3ADataDef.h>

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interface
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/**
 * @brief Interface of Sync3A Flow Control Class
 */

class ISync3AFlowCtrl {
 public:
  ISync3AFlowCtrl() = default;
  virtual ~ISync3AFlowCtrl() = default;

 public:
  /**
   * @brief Get instance of Sync3AFlowCtrl
   *
   * @return  The static pointer to ISync3AFlowCtrl
   */
  static ISync3AFlowCtrl* GetInstance();

  /**
   * @brief Be controlled life cycle by hal3a which control data and
   *        wrapper life cycle.
   *        It use user count to call once.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t Init(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Be controlled life cycle by hal3a which control data and
   *        wrapper life cycle.
   *        It use user count to call once.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t Uninit(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Be controlled life cycle by hal3a which control data and
   *        wrapper life cycle.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] r_sync3a_config: config parameters
   */
  virtual void Config(const uint32_t& sensor_idx,
                      const mtk_sync3a_config& r_sync3a_config) = 0;

  /**
   * @brief Be controlled life cycle by hal3a which control wrapper life cycle.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t StreamOn(const uint32_t& sensor_idx) = 0;

  /**
   * @brief Be controlled life cycle by hal3a which control wrapper life cycle.
   *        It handle request logic and status parameter queue
   *        of synchronize mode.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t StreamOff(const uint32_t& sensor_idx) = 0;

  /**
   * @brief User(CamCtrl) provide suspend timing which is other thread.
   *        User doesn't care residual request in 3AHAL queue or calculation
   *        done.
   *        3AHAL need to abort wait sensor according to the same master or
   *        slave of wait sensor. And save suspend request number in drop queue
   *        when suspend request number isn't in sync status parameter queue.
   *        Remove control info and control algo info according to sensor index.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: user set new request number of resume.
   * @return true: success, false: error
   */
  virtual int32_t Pause(const uint32_t& sensor_idx,
                        const uint32_t& request_number) = 0;

  /**
   * @brief User(CamCtrl) provide suspend timing which is other thread.
   *        User doesn't care residual request in 3AHAL queue or calculation
   *        done.
   * @param [in] sensor_idx: sensor index of caller
   * @return true: success, false: error
   */
  virtual int32_t Resume(const uint32_t& sensor_idx) = 0;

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
                         const uint32_t& request_number = 0) = 0;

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
                         const uint32_t& request_number = 0) = 0;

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
                         const uint32_t& request_number = 0) = 0;

  /**
   * @brief SetControl and GetSetting call this function which are other thread.
   *        User doesn't care residual request in 3AHAL queue or calculation
   *        done.
   *        3AHAL need to abort wait sensor according to the same master or
   *        slave of wait sensor. And save suspend request number in drop queue
   *        when suspend request number isn't in sync status parameter queue.
   *        Remove control info and control algo info according to sensor index.
   * @param [in] sensor_idx: sensor index of caller
   * @param [in] request_number: request number of difference sensor
   */
  virtual void HandleAbortWaitingReq(const uint32_t& sensor_idx,
                     const uint32_t& request_number) = 0;
};  // ISync3AFlowCtrl

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_SYNC3A_CONTROL_ISYNC3AFLOWCTRL_H_
