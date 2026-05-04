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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_IHAL3AFLOWCTRL_H_
#define INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_IHAL3AFLOWCTRL_H_

// std lib
#include <stdio.h>
#include <memory>
#include <map>
#include <vector>

#include "mtkcam-core/aaahal/aaa_hal/aaa_hal_def.h"
#include "mtkcam-core/aaahal/aaa_hal_ctrl/aaa_hal_ctrl_def.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/aaahal/aov_assist/IAOVAssist.h"

namespace mtk {
namespace hal3a {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/**
 * @brief Interface of 3A Hal Class
 */
class IHal3AFlowCtrl : public IHal3AAssist, public IAOVAssist {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Interfaces.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

 public:
  /**
   * Create the latest IHal3AFlowCtrl instance.
   *  @param[in] sensor_id Sensor device unique ID.
   *  @param[in] sensor index of the given |sensor_id|.
   *  @return The instance of IHal3AFlowCtrl.
   */
  static std::shared_ptr<IHal3AFlowCtrl> createInstance(uint32_t sensor_idx);
  /**
   * @brief Get info for camctrl to do somthing initialize
   * @param [in] r_3a_config 3A setting of mtk_hal3a_config
   * @return Initial info by 3A
   * - 0 : sucess, 1 : error
   */
  virtual int32_t getInitialInfo(const v1_0::mtk_hal3a_config& r_hal3a_config,
                                  v1_0::mtk_hal3a_initial_info& info) = 0;

  /**
   * @brief light-weight re-config 3A setting
   * @param [in] r_3a_config 3A setting of mtk_hal3a_config
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t lightWeightReConfig(
                    const v1_0::mtk_hal3a_config& r_3a_config) = 0;

  /**
   * @brief config 3A setting
   * @param [in] r_3a_config 3A setting of mtk_hal3a_config
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t config(const v1_0::mtk_hal3a_config& r_3a_config) = 0;

  /**
   * @brief Receive the parameter to control 3A behavior
   * @param [in] the high 32 bit of request_id is SOF ID, the low 32 bit of
   * request_id is frame ID.
   * @param [in] r_3a_metaset is in terms of 3A control parameter
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t setControl(
      uint64_t request_id,
      const v1_0::mtk_hal3a_metaset& r_hal3a_metaset) = 0;

  /**
   * @brief available to receive a new request
   * @return
   * - int value of TRUE/FALSE.
   */
  virtual bool availableForNextRequest() = 0;
  virtual bool isNeed3APaddingAndCount(uint64_t request_id) = 0;
  virtual void notifyEnQRequestId(uint64_t request_id) = 0;
  virtual void queryScenario(int32_t& scenario,
                             std::vector<uint8_t>* const v_scen_param_buf) = 0;
  virtual int32_t getDebugInfo(v1_0::mtk_hal3a_debug& debug) = 0;

  /**
   * @brief receive WB remapping information.
   * Expect fill bss_debug_info to Bss_imeta
   * @param [in] r_WB_remap_info is a structure, which store
   * Multi-WB remapping information
   * @param [in] p_Bss_imeta is a pointer of meta data, which
   * store bss_awbgain and bss_debug_info
   */
  virtual void GetMultiWBRemapping(mtk_wb_remap_info& r_wb_remap_info,
                                   NSCam::IMetadata* p_Bss_imeta) = 0;

  /**
   * @brief Receive the frame information from user
   * parameter
   * @param [in] r_3a_sof_info the information of current frame
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t notifyStartOfFrame(
      const v1_0::mtk_hal3a_sof_info& r_3a_sof_info) = 0;

  /**
   * @brief Provide the dynamic result with specified frame ID via
   * IHal3AFlowCtrl after 3A calculation.
   * @param [in] the high 32 bit of request_id is SOF ID, the low 32 bit of
   * request_id is frame ID.
   * @param [out] p_hal3a_metaset in terms of 3A result
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t getResult(uint64_t request_id,
                            v1_0::mtk_hal3a_metaset* p_hal3a_metaset) = 0;

  /**
   * @brief Receive the statistic data to do 3A calculation.
   * @param [in] the high 32 bit of request_id is SOF ID, the low 32 bit of
   * request_id is frame ID.
   * @param [in] p_stt_buffer statistic data from driver
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t setSttBuffer(const v1_0::mtk_hal3a_stt_info& stt_info) = 0;

  /**
   * @brief Get 3A setting with specified frame ID via IHal3AFlowCtrl after 3A
   * calculation.
   * @param [in] the high 32 bit of request_id is SOF ID, the low 32 bit of
   * request_id is frame ID.
   * @param [in] indicates it comes from DUE or not. DUE: on_ready = False
   * @param [out] p_hal3a_setting in terms of 3A setting
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t getSetting(uint64_t request_id,
                             uint64_t alternative_request_id,
                             bool on_ready,
                             v1_0::mtk_hal3a_setting& p_hal3a_setting) = 0;
  /**
   * @brief start 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t streamOn() = 0;

  /**
   * @brief stop 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t streamOff() = 0;

  /**
   * @brief pre pause 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t prePause(uint64_t request_id) = 0;

  /**
   * @brief pause 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t pause(uint64_t request_id) = 0;

  /**
   * @brief resume 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t resume() = 0;

  /**
   * @brief set Camsys info to 3A
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t notifyCamsysInfoChange(const mtk_camsys_info& info) = 0;

  /**
   * @brief Receive the parameter to control offline sync behavior
   * @param [in] r_3a_metaset is in terms of 3A control parameter
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t sync2ASetting(uint64_t request_id,
      const v1_0::mtk_hal3a_metaset& r_hal3a_metaset) = 0;

  /**
   * @brief Notify peripheral resume
   */
  virtual void notifyPeripheralResume() = 0;

  /**
   * @brief Wait peripheral resume
   */
  virtual void waitPeripheralResumeDone() = 0;
  /**
   * @brief Provide serial number prefix for part of FrameID
   * @return int32_t as 64-bit FrameID prefix
   */
  virtual int32_t getSerialPrefix() = 0;

  /**
   * @brief Notify HAL3A and E.O. of abnormal FrameID
   * @param [in] Abnormal ID in 64-bit
   * @return int32_t as 64-bit FrameID prefix
   */
  virtual int32_t notifyAbnormalFrmID(int64_t abnormalID) = 0;

  /**
   * @brief Get latest request id called by getSetting
   * @return uint64_t as 64-bit FrameID
   */
  virtual int64_t getLatestSettingID();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  IHal3AFlowCtrl() = default;

  /**
   * Copy and move an instance were forbidden since the IHal3AFlowCtrl was
   * always
   * managed by std::unique_ptr<T>
   */
  IHal3AFlowCtrl(const IHal3AFlowCtrl&) = delete;
  IHal3AFlowCtrl(IHal3AFlowCtrl&&) = delete;

 public:
  virtual ~IHal3AFlowCtrl() = default;
};
};      // namespace hal3a
};      // namespace mtk
#endif  // INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_CTRL_IHAL3AFLOWCTRL_H_
