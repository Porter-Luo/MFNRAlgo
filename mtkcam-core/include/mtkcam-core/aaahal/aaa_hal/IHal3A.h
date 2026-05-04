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
#ifndef INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_IHAL3A_H_
#define INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_IHAL3A_H_

#include <cstdint>
#include <memory>
#include "aaa_hal/aaa_hal_def.h"
#include "aaa_hal_policy/PolicyStruct.h"

namespace mtk {
namespace hal3a {

enum GetKeyResultAct {
  k3AResult = (1<<0),
  kSttDoneList = (1<<1)
};

struct enq_policy {
  bool is_initial_request = false;
  bool is_force_sync = false;
};

namespace v1_0 {

class IHal3A {
 public:
  virtual ~IHal3A() {}

 public:
  // Life cycle
  virtual int32_t Init(const mtk_3a_init& init) = 0;
  virtual int32_t Config(const mtk_3a_config& config) = 0;
  virtual int32_t Start(const mtk_3a_start& start) = 0;
  virtual int32_t Stop(const mtk_3a_stop& stop) = 0;
  /**
   * @brief Notify AfAssist pause and force return all stt before pause 3A thread
   * @param
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t PrePause() = 0;
  virtual int32_t Pause() = 0;
  virtual int32_t Resume() = 0;
  virtual int32_t Uninit(const mtk_3a_uninit& uninit) = 0;
  // 2A per frame - single thread
  virtual int32_t SetParam(const mtk_3a_param& param) = 0;
  virtual int32_t DoCalculation(const mtk_3a_request& request) = 0;

  virtual int32_t GetKeyResult(mtk_3a_key_result& key_result,
                               int32_t act = k3AResult) = 0;
  virtual int32_t On3AFinish(uint64_t request_id) = 0;
  // AF per frame - single thread
  virtual int32_t ExecuteAF(const mtk_3a_param& param,
                            const mtk_af_request& request,
                            mtk_lens_result& result) = 0;
  virtual int32_t SetParamAF(const mtk_3a_param& param) = 0;
  virtual int32_t DoCalculationAF(const mtk_af_request& request) = 0;
  virtual int32_t GetResultAF(mtk_lens_result& result) = 0;

  // 3A per frame - on-demand triggered by multi thread
  virtual int32_t GetResult(mtk_3a_result& result) = 0;
  virtual int32_t GetPartialResult(
                v1_0::mtk_hal3a_partial_result& partail_result, bool is_2A) = 0;
  virtual int32_t GetSettingToEnQ(uint64_t request_id,
                         const enq_policy& policy,
                         const mtk_3a_param& param,
                         const FlashCtrlPolicyOutput& flash_ctrl_policy,
                         const std::shared_ptr<mtk_camsys_info>& camsys_data,
                         mtk_hal3a_setting& hal3a_setting,
                         mtk_setting_result& setting_result,
                         mtk_3a_cat_log& cat_log) = 0;
  virtual int32_t GetResultByEnQId(uint64_t request_id,
                  mtk_3a_result& result, bool get_exif_result, bool isHqc) = 0;
  // On-Demand API
  /**
   * @brief Do 3A transform without statistics
   * @param [in] param: current 3A control params
   * @param [in] last_param: last 3A control params
   * @return
   */
  virtual int32_t FastSwitchTransform(const mtk_3a_param& param,
                                      const mtk_3a_param& last_param) = 0;
  virtual int32_t LightWeightReConfig(const mtk_3a_config& config) = 0;
  virtual int32_t GetHwInitialSetting(const mtk_3a_config& config,
                                      mtk_hw_initial_setting& result) = 0;
  virtual int32_t NotifyEventDue(const uint64_t request_id) = 0;
  /**
   * @brief Check HQC is need by 3a param.
   * @param [in] param: Param to judge HQC policy.
   * @return
   *     Need HQC or not.
   */
  virtual bool IsNeedHighQualityCapture() = 0;
  /**
   * @brief multi-cam sync module to update data
   * @param [out] result: module fill result after sync
   * @param [in] isNeedUpdateParam: hack request_id of m_3a_param at offline sync
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t GetResultForceUpdate(const uint64_t request_id,
                                       mtk_3a_result& result,
                                       bool isNeedUpdateParam = 0,
                                       bool isUpdatePartial = false) = 0;
  /**
   * @brief
   * @param [in]
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t FirstNFrameEnQ(uint64_t request_id,
                                 const mtk_3a_param& param) = 0;

  virtual const Mgr3ABlackBoard& GetMgr3ABlackBoard() const = 0;
  // For CCT
  virtual int32_t Enable3ASetParam(const bool enable) = 0;
  virtual int32_t GetSensorStaticInfo(NSCam::SensorStaticInfo* info) = 0;

  // for AOV
  /**
   * @brief init AOV AE/AWB DB Util
   * @param
   * @return
   * - error code of AW/AWB DB Util init
   */
  virtual int32_t InitAOVDbUtil() = 0;
  /**
   * @brief get AOV init info buffer size
   * @param [in] sensor_info: static sensor info
   * @return
   * - AOV init info buffer size
   */
  virtual uint32_t GetAOVInitBufSize(const v1_0::mtk_aov_init& init) = 0;
  /**
   * @brief get AOV init info
   * @param [in] init_input: input params needed for getting AOV init info
   * @param [in] buf_size: AOV init info buffer size
   * @param [out] p_buf: AOV init info buffer pointer
   * @return
   */
  virtual void GetAOVInitInfo(intptr_t p_buf, const uint32_t buf_size,
                              const v1_0::mtk_aov_init& init) = 0;
  /**
   * @brief destroy AE/AWB DB Util
   * @param
   * @return
   */
  virtual int32_t UnInitAOVDbUtil() = 0;
  /**
   * @brief Prepare calculation data before run sttBufferCore.
   * @param [in] customer structure
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t PrepareCalcData(
      const mtk_custom_calculation_data& custom_calc_data) = 0;
  virtual mtk_wb_remap_out GetMultiWBRemapping(
          mtk_wb_remap_info& r_wb_remap_info, AWB_DEBUG_INFO_T* info) = 0;
  virtual int32_t getStatBufferSize() = 0;
  virtual int32_t OfflineAWB(const mtk_hal3a_offlineAWB_input& in,
                             mtk_hal3a_offlineAWB_output& out,
                             const mtk_awb_gain& offlineAWB_gain,
                             uint8_t* perframeAWB_info,
                             AWB_DEBUG_INFO_T* exif_info,
                             AWB_DEBUG_DATA_T* exif_data,
                             const mtk_3a_param &offlineAWB_3a_param,
                             NSCam::TuningUtils::NddData ndd_data) = 0;
  /**
   * @brief Offline Sync.
   * @param [in] sync control info
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t Sync2ASetting(const mtk_sync3a_control_info& info) = 0;
};
}  // namespace v1_0

namespace v2_0 {
class IHal3A {
 public:
  virtual ~IHal3A() {}

 public:
  // Non per frame
  virtual int32_t Config(const mtk_3a_config& config) = 0;
};
}  // namespace v2_0

class IHal3A : public v1_0::IHal3A, v2_0::IHal3A {
 public:
  virtual ~IHal3A() {}

 public:
  static IHal3A* GetInstance(const uint32_t idx);
  static int32_t GetStaticInfo(const uint32_t idx,
                              mtk_hal3a_static_info& info);
  using v1_0::IHal3A::Init;
  using v1_0::IHal3A::Config;
  using v1_0::IHal3A::Start;
  using v1_0::IHal3A::Stop;
  using v1_0::IHal3A::Uninit;
  using v1_0::IHal3A::SetParam;
  using v1_0::IHal3A::DoCalculation;
  using v1_0::IHal3A::GetResult;
  using v1_0::IHal3A::GetKeyResult;
  using v1_0::IHal3A::GetSettingToEnQ;
  using v1_0::IHal3A::GetResultByEnQId;
  using v1_0::IHal3A::SetParamAF;
  using v1_0::IHal3A::DoCalculationAF;
  using v1_0::IHal3A::GetResultAF;
  using v1_0::IHal3A::GetHwInitialSetting;
  using v1_0::IHal3A::NotifyEventDue;
  using v1_0::IHal3A::IsNeedHighQualityCapture;
  using v1_0::IHal3A::GetResultForceUpdate;
  using v1_0::IHal3A::Enable3ASetParam;
  using v1_0::IHal3A::GetSensorStaticInfo;

  using v2_0::IHal3A::Config;
};

};      // namespace hal3a
};      // namespace mtk
#endif  // INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_IHAL3A_H_
