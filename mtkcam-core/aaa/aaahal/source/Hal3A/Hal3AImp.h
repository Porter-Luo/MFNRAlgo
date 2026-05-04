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
#ifndef AAA_AAAHAL_SOURCE_HAL3A_HAL3AIMP_H_
#define AAA_AAAHAL_SOURCE_HAL3A_HAL3AIMP_H_

// [3AHAL Customize plug-in]
#include <mtkcam-interfaces/custom/aaa/aaa/aaahal/IHal3ACustom.h>

#include <mutex>
#include <memory>
#include <list>

#include "aaa_hal/IHal3A.h"
#include "aaa_hal_policy/PolicyStruct.h"
#include "mtkcam-core/aaa/aaahal/include/Mgr3AParam.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/ThreadHelper.h"
#include "mtkcam-core/aaa/aaahal/include/IISP3ADataPool.h"
#include "aaa_hal_guard/Hal3AGuard.h"
// #include "mtkcam-core/aaahal/aaa_hal_ctrl/aaa_hal_ctrl_def.h"

using mtk::hal3a::v1_0::mtk_3a_init;
using mtk::hal3a::v1_0::mtk_3a_uninit;
using mtk::hal3a::v1_0::mtk_3a_config;
using mtk::hal3a::v1_0::mtk_3a_ext_request;
using mtk::hal3a::v1_0::mtk_3a_ext_result;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_request;
using mtk::hal3a::v1_0::mtk_af_request;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_af_result;
using mtk::hal3a::v1_0::mtk_3a_key_result;
using mtk::hal3a::v1_0::mtk_3a_start;
using mtk::hal3a::v1_0::mtk_3a_stop;
using mtk::hal3a::v1_0::mtk_result_event;
using mtk::hal3a::v1_0::mtk_buf_info;
using mtk::hal3a::v1_0::mtk_hw_initial_setting;
using mtk::hal3a::v1_0::mtk_result_of_camsys_change;
using mtk::hal3a::v1_0::mtk_lens_result;
using mtk::hal3a::v1_0::mtk_3a_cat_log;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_setting_result;
using mtk_3a_config_v2 = mtk::hal3a::v2_0::mtk_3a_config;
using mtk_3a_param_v2 = mtk::hal3a::v2_0::mtk_3a_param;
using mtk_3a_request_v2 = mtk::hal3a::v2_0::mtk_3a_request;
using mtk_3a_result_v2 = mtk::hal3a::v2_0::mtk_3a_result;
using mtk::hal3a::Mtk3AExtCtrl;
using mtk::hal3a::mgr3a::MgrCommParam;
using mtk::hal3a::mgr3a::Mgr3AParam;
using mtk::hal3a::mgr3a::MgrAFParam;
using mtk::hal3a::mgr3a::Mgr3AOutput;
using std::mutex;
using std::once_flag;

namespace mtk {
namespace hal3a {

/******************************************************************************
 *
 ******************************************************************************/
class Hal3AImp : public IHal3A {
  struct DBKeyInput {
    uint32_t idx;
    uint32_t dev;
    uint32_t sensor_mode;
    uint32_t face_num;
    int32_t multiexp_hdr_mode;
    int32_t zoom_ratio;
    uint32_t target_size_w;
    uint32_t target_size_h;
    MtkFlashType flash_type;
    uint8_t capture_intent;
    int32_t custom_00;
    int64_t tuning_feature;
    int64_t sensor_feature;
    int64_t custom_feature;
    int64_t custom_feature_cap;
    int64_t tuning_feature_cap;
  };
  static int32_t GetMgrStaticInfo(const uint32_t idx,
                                  mgr3a::mgr_static_info& info);
  friend class IHal3A;
  /******************************************************************************
   *  Interfaces::v1.0
   ******************************************************************************/
 public:
  explicit Hal3AImp(const uint32_t open_id);
  virtual ~Hal3AImp();

  // Life cycle
  virtual int32_t Init(const mtk_3a_init& init);
  virtual int32_t Config(const mtk_3a_config& config);
  virtual int32_t Start(const mtk_3a_start& start);
  virtual int32_t Stop(const mtk_3a_stop& stop);
  /**
   * @brief Notify AfAssist pause and force return all stt before pause 3A thread
   * @param
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t PrePause();
  virtual int32_t Pause();
  virtual int32_t Resume();
  virtual int32_t Uninit(const mtk_3a_uninit& uninit);
  // 2A per frame - single thread
  virtual int32_t SetParam(const mtk_3a_param& param);
  virtual int32_t DoCalculation(const mtk_3a_request& request);
  virtual int32_t GetKeyResult(mtk_3a_key_result& key_result,
                               int32_t act = k3AResult);
  virtual int32_t On3AFinish(uint64_t request_id);

  virtual int32_t ExecuteAF(const mtk_3a_param& param,
                            const mtk_af_request& request,
                            mtk_lens_result& result);
  // AF per frame - single thread
  virtual int32_t SetParamAF(const mtk_3a_param& param);
  virtual int32_t DoCalculationAF(const mtk_af_request& request);
  virtual int32_t GetResultAF(mtk_lens_result& result);

  // 3A per frame - on-demand triggered by multi thread
  virtual int32_t GetResult(mtk_3a_result& result);

  // Get partial 3A reusult for getting early result flow
  virtual int32_t GetPartialResult(
                  v1_0::mtk_hal3a_partial_result& partail_result, bool is_2A);
  virtual int32_t GetSettingToEnQ(uint64_t request_id,
                         const enq_policy& policy,
                         const mtk_3a_param& param,
                         const FlashCtrlPolicyOutput& flash_ctrl_policy,
                         const std::shared_ptr<mtk_camsys_info>& camsys_data,
                         mtk_hal3a_setting& hal3a_setting,
                         mtk_setting_result& setting_result,
                         mtk_3a_cat_log& cat_log);
  virtual int32_t GetResultByEnQId(uint64_t request_id, mtk_3a_result& result,
                                   bool get_exif_result, bool isHqc);

  // On-Demand API
  /**
   * @brief Do 3A transform without statistics
   * @param [in] param: current 3A control params
   * @param [in] last_param: last 3A control params
   * @return
   */
  virtual int32_t FastSwitchTransform(const mtk_3a_param& param,
                                      const mtk_3a_param& last_param);
  virtual int32_t LightWeightReConfig(const mtk_3a_config& config);
  virtual int32_t GetHwInitialSetting(
    const mtk_3a_config& config, mtk_hw_initial_setting& result);
  virtual int32_t NotifyEventDue(const uint64_t request_id);
  /**
   * @brief Check HQC is need by 3a param.
   * @param [in] param: Param to judge HQC policy.
   * @return
   *     Need HQC or not.
   */
  virtual bool IsNeedHighQualityCapture();
  /**
   * @brief multi-cam sync module to update data
   * @param [out] result: module fill result after sync
   * @param [in] isNeedUpdateParam: hack request_id of m_3a_param at offline sync
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t GetResultForceUpdate(uint64_t request_id,
                                       mtk_3a_result& result,
                                       bool isNeedUpdateParam = 0,
                                       bool isUpdatePartial = false);
  /**
   * @brief First N-Frame EnQ. Prepare 3A Setting without statistic buffer.
   * @param [in]
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t FirstNFrameEnQ(uint64_t request_id,
                                 const mtk_3a_param& param);

  virtual const Mgr3ABlackBoard& GetMgr3ABlackBoard() const {
    return m_mgr_black_board;
  }

  // For CCT
  virtual int32_t Enable3ASetParam(const bool enable);
  virtual int32_t GetSensorStaticInfo(NSCam::SensorStaticInfo* info);

  // for AOV
  /**
   * @brief init AOV AE/AWB DB Util
   * @param
   * @return
   * - error code of AW/AWB DB Util init
   */
  virtual int32_t InitAOVDbUtil();
  /**
   * @brief get AOV init info buffer size
   * @param [in] sensor_info: static sensor info
   * @return
   * - AOV init info buffer size
   */
  virtual uint32_t GetAOVInitBufSize(const v1_0::mtk_aov_init& init);
  /**
   * @brief get AOV init info
   * @param [in] buf_size: AOV init info buffer size
   * @param [in] init: AOV init params
   * @param [out] p_buf: AOV init info buffer pointer
   * @return
   */
  virtual void GetAOVInitInfo(intptr_t p_buf, const uint32_t buf_size,
                              const v1_0::mtk_aov_init& init);
  /**
   * @brief destroy AE/AWB DB Util
   * @param
   * @return
   */
  virtual int32_t UnInitAOVDbUtil();
  /**
   * @brief Prepare calculation data before run sttBufferCore.
   * @param [in] customer structure
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t PrepareCalcData(
      const v1_0::mtk_custom_calculation_data& custom_calc_data);
  virtual v1_0::mtk_wb_remap_out GetMultiWBRemapping(
          mtk_wb_remap_info& r_wb_remap_info, AWB_DEBUG_INFO_T* info);
  /**
   * @brief Offline Sync.
   * @param [in] sync control info
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t Sync2ASetting(const mtk_sync3a_control_info& info);

 protected:
  struct Handler3AInfo {
    // Value
    hal3a_output_ctrl::Value hal3a_out = {};
    ae_output_ctrl::Value ae_out = {};
    awb_output_ctrl::Value awb_out = {};
    af_output_ctrl::Value af_out = {};
    af_assist_output_ctrl::Value afasst_out = {};
    lsc_output_ctrl::Value lsc_out = {};
    flash_output_ctrl::Value flash_out = {};
    flicker_output_ctrl::Value flicker_out = {};
    tone_output_ctrl::Value tone_out = {};
    ir_output_ctrl::Value ir_out = {};
    ai3a_output_ctrl::Value ai3a_out = {};
    sensor_output_ctrl::Value sensor_out = {};
    stt_output_ctrl::Value stt_out = {};
    // Address of content in value
    const hal3a_output_ctrl::type* hal3a_info = nullptr;
    const ae_output_ctrl::type* ae_info = nullptr;
    const awb_output_ctrl::type* awb_info = nullptr;
    const af_output_ctrl::type* af_info = nullptr;
    const af_assist_output_ctrl::type* afasst_info = nullptr;
    const lsc_output_ctrl::type* lsc_info = nullptr;
    const flash_output_ctrl::type* flash_info = nullptr;
    const flicker_output_ctrl::type* flicker_info = nullptr;
    const tone_output_ctrl::type* tone_info = nullptr;
    const ir_output_ctrl::type* ir_info = nullptr;
    const ai3a_output_ctrl::type* ai3a_info = nullptr;
    const sensor_output_ctrl::type* sensor_info = nullptr;
    const stt_output_ctrl::type* stt_info = nullptr;
  };
  // Life cycle
  int32_t UpdateDBKeyByConfig(const mtk_3a_config& config,
                              CAM_IDX_QRY_COMB_ISP7& db_key) const;
  // Per frame
  /**
   * @brief Hal3A Buffer Queue to update perframe info
   * @param [in] mgr_param: Perframe info
   * @param [out] out: Hal3A buffer queue to update info
   */
  void Hal3AGetInfo(const Mgr3AParam& mgr_param,
                    const mtk_result_event& mgr_event,
                    hal3a_output_ctrl& out);
  int32_t UpdateDBKey(const mtk_3a_param& param,
                      CAM_IDX_QRY_COMB_ISP7& db_key) const;
  int32_t _UpdateDBKey(const DBKeyInput& param,
                       CAM_IDX_QRY_COMB_ISP7& db_key) const;
  int32_t _DoCalculation(const mtk_3a_request& request);

  // On-demand triggered by multi thread
  /**
   * @brief conver 3a result to meta buffer
   * @param [in] param: 3A result
   * @param [out] result: fill meta buffer from 3A result
   * - 0 : sucess, 1 : error
   */
  void ConvertToSetting3A(const Handler3AInfo& handler,
                          const mtk_3a_param& param,
                          const FlashCtrlPolicyOutput& flash_ctrl_policy,
                          mtk_hal3a_setting& hal3a_setting,
                          mtk_setting_result& setting_result) const;
  // On-demand triggered by multi thread
  /**
   * @brief conver 3a result of w channel to meta buffer of w channel
   * @param [in] param: param to rgbw mode
   * @param [out] result: fill meta buffer of 3a result
   * - 0 : sucess, 1 : error
   */
  int32_t ConvertToResult_W_Part(const Handler3AInfo& handler,
                                 const mtk_3a_param& param,
                                 mtk_hal3a_setting& hal3a_setting) const;

  int32_t UpdateBufInfo(const std::shared_ptr<Mgr3AOutput>& _3a_output,
                        const mtk_buf_info& info) const;
  // Read3ALastInfo
  static void Read3ALastInfo(const std::shared_ptr<Mgr3AOutput>& _3a_output,
                             Handler3AInfo& handler);
  template <class T>
  static void ReadLastInfo(const T& ctrl,
                            typename T::Value& value_out,
                            const typename T::type*& info_out);
  // Read3ALastEnQ
  static void Read3ALastEnQ(const std::shared_ptr<Mgr3AOutput>& _3a_output,
                            Handler3AInfo& handler);
  template <class T>
  static void ReadLastEnQ(const T& ctrl,
                          typename T::Value& value_out,
                          const typename T::type*& info_out);
  template <class T>
  static void ReadLastInfoNoLock(const T& ctrl,
                            typename T::Value& value_out,
                            const typename T::type*& info_out);
  // Read3AEnQInfo
  static void Read3AEnQInfo(uint64_t enq_request_id,
                            const std::shared_ptr<Mgr3AOutput>& _3a_output,
                            Handler3AInfo& handler);

  static void Read3AInfo(uint64_t enq_request_id,
                         const std::shared_ptr<Mgr3AOutput>& _3a_output,
                         Handler3AInfo& handler);

  template <class T>
  static void ReadEnQInfo(uint64_t enq_request_id,
                            const T& ctrl,
                            typename T::Value& value_out,
                            const typename T::type*& info_out);

  template<class T>
  static void ReadQInfo(uint64_t request_id,
                        const T& ctrl,
                        typename T::Value& value_out,
                        const typename T::type*& info_out);

  void ConvertToCalcResult(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            mtk_3a_key_result& result) const;
  void ConvertToResult(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            mtk_3a_result& result,
                            bool get_exif_result) const;
  void ConvertToResultHal3A(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_3a_result& result) const;
  void ConvertToResultAE(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_ae_result& ae_result) const;
  void ConvertToResultAWB(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_awb_result& awb_result) const;
  void ConvertToResultAF(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_af_result& af_result) const;
  void ConvertToResultAFAsst(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_af_assist_result& afasst_result) const;
  void ConvertToResultFlicker(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_flk_result& flk_result) const;
  void ConvertToResultFlash(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_flash_result& flash_result) const;
  void ConvertToResultLSC(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_shading_result& shading_result) const;
  void ConvertToResultIR(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_ir_result& ir_result) const;
  void ConvertToResultAI3A(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_ai3a_result& ai3a_result) const;
  void ConvertToResultTone(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_tone_result& tone_result) const;
  void ConvertToResultSensor(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            v1_0::mtk_sensor_result& sensor_result) const;
  void ConvertToResultStdExif(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            mtk_3a_exif& standard_exif) const;
  void ConvertToResultDbgInfo(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            AAA_DEBUG_INFO1_T& debug_3a_info,
                            AAA_DEBUG_INFO2_T& debug_isp_info) const;
  void ConvertToData2A(const Handler3AInfo& handler,
                            const Mgr3AParam& param,
                            data_2a& data_2a_t) const;
  // Calculate working stat buffer size for MW
  int32_t getStatBufferSize();
  /**
   * @brief receive Image buffer, stat buffer, and metadata information.
   * Expect to recalculate AWB
   * @param [in] mtk_hal3a_offlineAWB_input is a structure, which store
   * Image buffer, stat buffer, and metadata information
   * @param [in] mtk_hal3a_offlineAWB_output is a structure, which
   * store bss_awbgain and bss_debug_info
   * @param [in] mtk_hal3a_offlineAWB_meta is a structure, which
   * store awb gain and offline awb info which are fetched from metadata
   * @param [in] AWB_DEBUG_INFO_T is bss_debug_info, which
   * is fetched from metadata
   */
  int32_t OfflineAWB(const mtk_hal3a_offlineAWB_input& in,
                     mtk_hal3a_offlineAWB_output& out,
                     const mtk_awb_gain& offlineAWB_gain,
                     uint8_t* perframeAWB_info,
                     AWB_DEBUG_INFO_T* exif_info,
                     AWB_DEBUG_DATA_T* exif_data,
                     const mtk_3a_param &offlineAWB_3a_param,
                     NSCam::TuningUtils::NddData ndd_data);
  /**
   * @brief Do AfAssist GetInfo and update done statistics list
   *        from AfAssist to SttBufMgr.
   * @param
   * @return
   */
  void AfAssistMgrAdaptGetInfo(const mtk_result_event& mgr_event);
  // AF Per frame
  int32_t ConvertToResultLens(const MgrAFParam& param,
                            mtk_lens_result& result) const;
  /**
   * @brief conbine ae table log
   * @param [in] ae_exposure_table: ae exposure table params
   * @param [in] exp_table_size: size of ae_exposure_table
   * @param [in] tablelogsize: size of tablelogbuffer
   * @param [out] tablelogbuffer: conbine log write this buffer
   */
  void getAETableLog(void* ae_exposure_table,
                     uint32_t exp_table_size,
                     char* tablelogbuffer,
                     int tablelogsize) const;
  /**
   * @brief If you want transfer xxx_output_ctrl result of customized to metadata,
   *        please write convert flow in ConvertToResult_Customized function.
   *        You can reference ConvertToResult_Part1 function.
   * @param [in] param: current 3A control params
   * @param [out] result: fill xxx_output_ctrl result of customized to mtk_custom_result
   * - 0 : sucess, 1 : error
   */
  int32_t ConvertToResult_Customized(const Handler3AInfo& handler,
                                     const Mgr3AParam& param,
                                     mtk_3a_result& result) const;
  /**
   * @brief Collect partial 3A result for getting early result
   * @param [in] request_id: reqeust id
   * @param [in] partail_result: desired 3A result
   * @param [in] is_2A: specify the desired result is from 2A or af
   */
  int32_t ConvertToPartialResult(const Handler3AInfo& handler,
                                 v1_0::mtk_hal3a_partial_result& partail_result,
                                 bool is_2A);
  /**
   * @brief If you want transfer result of customized to setting,
   *        please write convert flow in ConvertToSetting3A_Customized function.
   * @param [in] request_id: reqeust id
   * @param [in] handler: 3a module result
   * @param [out] hal3a_setting: fill result of customized to hal3a_setting
   */
  void ConvertToSetting3A_Customized(const uint64_t& request_id,
                                     const Handler3AInfo& handler,
                                     mtk_hal3a_setting& hal3a_setting) const;

  class ScenarioHQC {
   public:
    explicit ScenarioHQC(const uint32_t idx) : m_sensor_index(idx) {}

    void ModifyP1SttInfoByPrecise2AInfo(
        const uint64_t hqc_p1_id, const uint64_t hqc_p2_id,
        const std::shared_ptr<Mgr3AOutput>& mgr_output, data_2a& p1_data_2a);

   private:
    uint32_t m_sensor_index = 0;
  };

  class SttBufMgr {
    /**
    * @brief Max frame number that a statistics buffer can be used. Buffers used
    *        more than this number will be moved into m_stt_done_list.
    */
    #define STT_BUF_LIFETIME (3)

   public:
    struct sttEqual {
      uint64_t stt_num;

      explicit sttEqual(uint64_t _stt_num) : stt_num(_stt_num) {}
      bool operator()(const v1_0::mtk_3a_stt& lhs) const {
        return lhs.stt_num == stt_num;
      }
    };

    explicit SttBufMgr(const uint32_t sensor_idx);
    ~SttBufMgr() = default;

    /**
    * @brief Register statistics number into m_stt_list
    * @param [in] stt_num: statistics number
    * @return
    */
    void RegisterStt(uint64_t stt_num);
    /**
    * @brief Update done statistics list from AfAssist into m_stt_done_list.
    * @param [in] mgr_output: shared pointer to Mgr3AOutput
    * @return
    */
    void AddDoneSttToDoneList(const std::shared_ptr<Mgr3AOutput>& mgr_output);
    /**
    * @brief Add done statistics from m_stt_done_list into 3a key result
    * @param [out] result: 3a key result that contains stt done list
    * @return
    */
    void GetSttDoneList(mtk_3a_key_result& result);
    /**
    * @brief Force add all statistics from m_stt_list into m_stt_done_list
    * @param
    * @return
    */
    void ForceReturnAllStt();
    /**
    * @brief Reset m_stt_list and m_stt_done_list
    * @param
    * @return
    */
    void Reset();

   private:
    /**
    * @brief Add statistics buffer with frame count more than STT_BUF_LIFETIME
    *        frames into m_stt_done_list.
    * @param
    * @return
    */
    void AddLongStaySttToDoneList();
    /**
    * @brief Update frame count of all statistics buffer in m_stt_list.
    * @param
    * @return
    */
    void UpdateSttFrmCnt();
    /**
    * @brief Reset all element of m_stt_done_list to default value.
    * @param
    * @return
    */
    void ResetSttDoneList();
    /**
    * @brief Print all element of m_stt_list and m_stt_done_list.
    * @param
    * @return
    */
    void PrintAllList();
    uint32_t m_sensor_index;
    uint32_t m_debug;
    std::list<v1_0::mtk_3a_stt> m_stt_list;
    uint64_t m_stt_done_list[STT_BUF_DEPTH];
    std::mutex m_stt_list_lock;
  };

  class AeEventHandler {
   public:
    void Init(uint32_t sensor_index, bool debug_log,
              Mgr3ABlackBoard* input_p_mgr_black_board);
    void SetUpEvent(const mtk_3a_param& param);
    bool DoEvent(const mtk_3a_request& request);
    void TearDownEvent(mtk_3a_key_result& result);
    inline void reset() {
      m_cur_event = AeEvent();
    }

   private:
    struct AeEvent {
      uint32_t run_count = 0;
      std::optional<uint32_t> timeout_count = std::nullopt;
      inline bool HasTimeLimit() { return timeout_count.has_value(); }
      inline bool IsTimeout() { return (run_count >= timeout_count); }
      Mtk3AScenario scenario = Mtk3AScenario::kPreview;
      // If capture_scenario != Mtk3AScenario::kNoneScenario,
      // then we perform capture_scenario first and pause the corresponding task
      // which scenario specified.
      Mtk3AScenario capture_scenario = Mtk3AScenario::kNoneScenario;
    };

    AeEvent m_cur_event;
    uint32_t m_sensor_index = 0;
    bool m_debug_log = false;
    Mgr3ABlackBoard* p_mgr_black_board = nullptr;
  };

  class AfEventHandler {
   public:
    void Init(uint32_t sensor_index, bool debug_log,
              Mgr3ABlackBoard* input_p_mgr_black_board);
    void SetUpEvent(const mtk_3a_param& param);
    void TimeoutHandle(const mtk_3a_param& param);
    void DoEvent(const mtk_af_request& request);
    void TearDownEvent(const mtk_lens_result& result);
    void checkAFTrigger();
    inline void reset() {
      m_cur_event = AfEvent();
      m_af_delayed_trigger = 0;
    }

   private:
    struct AfEvent {
      uint32_t run_count = 0;
      std::optional<uint32_t> timeout_count = std::nullopt;
      inline bool HasTimeLimit() { return timeout_count.has_value(); }
      inline bool IsTimeout() { return (run_count >= timeout_count); }
      Mtk3AScenario scenario = Mtk3AScenario::kAFNormal;
    };

    std::mutex mLock;
    AfEvent m_cur_event;
    uint32_t m_sensor_index = 0;
    bool m_debug_log = false;
    uint32_t m_af_delayed_trigger = 0;
    Mgr3ABlackBoard* p_mgr_black_board = nullptr;
  };

  mgr3a::mgr_aov_param m_aov_param = {};
  uint32_t m_debug_log;
  int32_t m_enableCCT;
  bool m_enable3ASetParam;
  bool m_auto_test_enable;
  uint32_t m_sensor_index;
  std::shared_ptr<NSCam::CTM::TaskQueue> m_serial_queue = nullptr;
  Mgr3AParam m_3a_param;
  MgrAFParam m_af_param;
  std::shared_ptr<MgrCommParam> m_3a_comm;
  std::shared_ptr<Mgr3AOutput> m_3a_output;
  ScenarioHQC m_scenario_hqc;
  SttBufMgr m_stt_buf_mgr;
  std::mutex m_enq_lock;
  IISP3ADataPool* m_data_pool = nullptr;
  AfEventHandler m_af_event_handler;
  AeEventHandler m_ae_event_handler;
  Mgr3ABlackBoard m_mgr_black_board;
  // [3AHAL Customize plug-in]
  mtk::hal3aCustom::IHal3ACustom* m_hal3a_custom;
  Hal3AGuard* m_hal3a_guard;

  /******************************************************************************
   *  Interfaces::v2.0
   ******************************************************************************/
 public:
  // Non per frame
  virtual int32_t Config(const mtk_3a_config_v2& config);

  // Per frame
  virtual int32_t SetParam(const mtk_3a_param_v2& param);
  virtual int32_t DoCalculation(const mtk_3a_request_v2& request);
  virtual int32_t GetResult(mtk_3a_result_v2* const result,
                            const bool& force_update = false);

 protected:
  int32_t ConvertMgrInfoToResult(const Mgr3AParam& param,
                                 mtk_3a_result_v2* const result) const;
};

};  // namespace hal3a
};  // namespace mtk

#endif  // AAA_AAAHAL_SOURCE_HAL3A_HAL3AIMP_H_
