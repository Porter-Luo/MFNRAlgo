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

/**
 * @file IHal3AFlowCtrl.h
 * @brief Declarations of Abstraction of 3A Hal Class and Top Data Structures
 */

#ifndef AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_IHAL3AFLOWCTRLIMP_H_
#define AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_IHAL3AFLOWCTRLIMP_H_

#include <aaa_hal_private.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>
// [3AHAL Customize plug-in]
#include <mtkcam-interfaces/custom/aaa/aaa/aaahal/IHal3ACustom.h>
#include <semaphore.h>
#include <sync3a_control/ISync3AFlowCtrl.h>
#include <include/ICamSysSettingStorage.h>
#include <mtkcam-interfaces/taskmgr/CentralTaskMgr.h>

// std lib
#include <condition_variable>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include <chrono>
#include <future>

#include "Hal3AFrameInfo.h"
#include "Hal3AFrameInfoMgr.h"
#include "IHal3ACb.h"
#include "aaa_hal/IHal3A.h"
#include "aaa_hal_policy/AePolicy.h"
#include "aaa_hal_policy/FlashPolicy.h"
#include "aaa_hal_policy/Hal3APolicy.h"
#include "aaa_hal_thread/Thread3A.h"
#include "metadata_helper/MetadataHelper.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3A/ThreadHelper.h"
#include "mtkcam-core/aaa/aaahal/source/Hal3AFlowCtrl/v1.0/EventObserver.h"
#include "mtkcam-core/aaahal/aaa_hal_ctrl/IHal3AFlowCtrl.h"
#include "mtkcam-core/feature/sys/MECli.h"
#include "mtkcam-interfaces/utils/hw/OrientationProvider.h"
#include "aaa_hal_guard/Hal3AGuard.h"

// Speculation: if full build can attain test/Android.mk, this
// forward declaration can be interpreted as real code
// class mtk::hal3a::Hal3AGTest;

using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_af_result;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_hal3a_debug;
using mtk::hal3a::v1_0::mtk_hal3a_sof_info;
using mtk::hal3a::v1_0::mtk_hal3a_stt_info;
using mtk::hal3a::v1_0::mtk_me_buf_info;
using mtk::hal3a::v1_0::mtk_me_result;
using mtk::hal3a::v1_0::mtk_task3a_request;
using NSCam::camsys::pipemgr::isp7::mtk_flash_driver_control;
using NSCam::camsys::pipemgr::isp7::mtk_sensor_driver_control;
using NSCam::camsys::pipemgr::isp7::mtk_cam_front_end_setting;
using NSCam::NSCamFeature::NSFeaturePipe::P2G::MENotifyEvent;
using NSCam::NSCamFeature::NSFeaturePipe::P2G::MECli;
using NSCam::NSCamFeature::NSFeaturePipe::P2G::MEResult;
using NSCam::Utils::GyroMVResult;
using NSCam::CTM::TaskHandle;

namespace mtk {
namespace hal3a {

#define MTK_3A_FRAME_INFO_COUNT 30
#define MTK_STT_QUEUE_COUNT 30 * 6

class Hal3AGTest;
// forward declaration
class EventObserver;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interface
//+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
enum Mtk3AFlowStage {
  kStageNone = 0,
  kStageNotifyPwrOn,
  kStageInit,
  kStageConfig,
  kStageStreamOn,
  kStageNotifyPwrOff,
};
// Plugin Struct
enum Mtk3APluginType {
  kInvalid = 0,
  kKeep,
  kOnce,
};
struct PluginBase {
 protected:
  explicit PluginBase(Mtk3APluginType type) : plugin_type_(type) {}

 public:
  void Validate() { type_ = plugin_type_; }
  bool IsValid() const {
    if (type_ == kInvalid) {
      return false;
    } else if (type_ == kKeep) {
      return true;
    } else if (type_ == kOnce) {
      type_ = kInvalid;
      return true;
    } else {
      return false;
    }
  }

 private:
  mutable Mtk3APluginType type_ = kInvalid;
  const Mtk3APluginType plugin_type_ = kInvalid;
};
struct PluginDataSet {
  mutable std::mutex cac_lock;
  struct mtk_camsys_info_t : PluginBase {
    mtk_camsys_info_t() : PluginBase(kOnce) {}
    mtk_camsys_info data;
  } camsys_info;

  mutable std::mutex lock;
  struct mtk_inflight_cap_t : PluginBase {
    mtk_inflight_cap_t() : PluginBase(kOnce) {}
  } inflight_cap;
  struct mtk_ot_info_t : PluginBase {
    mtk_ot_info_t() : PluginBase(kOnce) {}
    ObjectTrackingInfo data;
  } ot_info;
  struct mtk_gf_info_t : PluginBase {
    mtk_gf_info_t() : PluginBase(kOnce) {}
    StereoHAL::GF_INFO_TO_AF data;
  } gf_info;
};

/**
 * @brief Interface of 3A Hal Class
 */
class Hal3AFlowCtrlImp : public IHal3AFlowCtrl, IHal3ACb {
 public:
  virtual int32_t getInitialInfo(const v1_0::mtk_hal3a_config& r_hal3a_config,
                                 v1_0::mtk_hal3a_initial_info& info);
  virtual int32_t lightWeightReConfig(
                    const v1_0::mtk_hal3a_config& r_hal3a_config);
  virtual int32_t config(const v1_0::mtk_hal3a_config& r_hal3a_config);
  virtual int32_t streamOn();
  virtual int32_t streamOff();
  virtual int32_t prePause(uint64_t request_id);
  virtual int32_t pause(uint64_t request_id);
  virtual int32_t resume();
  virtual int32_t setControl(uint64_t request_id,
                             const mtk_hal3a_metaset& r_hal3a_metaset);
  virtual int32_t getResult(uint64_t request_id,
                            mtk_hal3a_metaset* p_hal3a_metaset);
  /**
   * @brief receive Image buffer, stat buffer, and metadata information.
   * Expect to recalculate AWB for MW
   * @param [in] mtk_hal3a_offlineAWB_input is a structure, which store
   * Image buffer, stat buffer, and metadata information
   * @param [in] mtk_hal3a_offlineAWB_output is a structure, which
   * store bss_awbgain and bss_debug_info
   */
  virtual int32_t getStatBufferSize();
  virtual int32_t doOfflineAWB(const mtk_hal3a_offlineAWB_input& in,
                               mtk_hal3a_offlineAWB_output& out);
  /**
   * @brief receive WB remapping information.
   * Expect fill bss_debug_info to Bss_imeta
   * @param [in] r_wb_remap_info is a structure, which store
   * Multi-WB remapping information
   * @param [in] p_Bss_imeta is a pointer of meta data, which
   * store bss_awbgain and bss_debug_info
   */
  virtual void GetMultiWBRemapping(mtk_wb_remap_info& r_wb_remap_info,
                                   NSCam::IMetadata* p_Bss_imeta);

  /**
   * @brief Control run custome or platform static buffer flow
   * @param [in] mtk_hal3a_stt_info: static buffer information
   * @return
   * - 0 : sucess, 1 : error
   */
  virtual int32_t setSttBuffer(const mtk_hal3a_stt_info& stt_info);
  virtual int32_t getSetting(uint64_t request_id,
                             uint64_t alternative_request_id,
                             bool on_ready,
                             mtk_hal3a_setting& p_hal3a_setting);
  virtual bool availableForNextRequest();
  virtual int32_t notifyStartOfFrame(
      const v1_0::mtk_hal3a_sof_info& r_3a_sof_info);
  virtual bool isNeed3APaddingAndCount(uint64_t request_id);
  virtual void notifyEnQRequestId(uint64_t request_id);
  virtual void queryScenario(int32_t& scenario,
                             std::vector<uint8_t>* const v_scen_param_buf);
  virtual int32_t getDebugInfo(v1_0::mtk_hal3a_debug& debug);
  virtual int32_t getSerialPrefix();
  virtual int32_t notifyAbnormalFrmID(int64_t abnormalID);
  virtual int64_t getLatestSettingID();

  //  Interface of IHal3AAssist
 public:
  virtual int32_t notifyPowerOn();
  virtual int32_t notifyPowerOff();
  virtual int32_t get3APolicy(const mtk_hal3a_policy_input& in,
                              mtk_hal3a_policy_output* const policy);
  virtual int32_t get3AInfo(mtk_hal3a_info* const info);
  virtual void get3ASttInfo(int32_t sensor_mode,
                            mtk_3a_stt_info* const stt_info);
  virtual int32_t setFDInfo(void* prFaces, Mtk3AFaceForceCtrl fd_control);
  // Plugin function
  virtual int32_t setOTInfo(const ObjectTrackingInfo& info);
  virtual int32_t setBokehAFInfo(const StereoHAL::GF_INFO_TO_AF& info);
  virtual int32_t notifyCamsysInfoChange(
      const mtk_camsys_info& info);         //  IHal3AFlowCtrl
  virtual int32_t sync2ASetting(uint64_t request_id,
      const v1_0::mtk_hal3a_metaset& r_hal3a_metaset);
  /**
   * @brief Notify peripheral resume
   */
  virtual void notifyPeripheralResume();

  /**
   * @brief Wait peripheral resume
   */
  virtual void waitPeripheralResumeDone();
  virtual int32_t notifyInflightCapture();  // IHal3AAssist
                                            //
  //  Interface of IAOVAssist
 public:
  /**
  * @brief create AOV AE/AWB DB Util
  * @param
  * @return
  */
  virtual void initAOVDbUtil();
  /**
   * @brief get AOV init info buffer size
   * @param
   * @return
   * - AOV init info buffer size
   */
  virtual uint32_t getAOVInitBufSize(const mtk_aov_init_input& input);
  /**
   * @brief get AOV init info
   * @param [in] init_input: input params needed for getting AOV init info
   * @param [in] buf_size: AOV init info buffer size
   * @param [out] p_buf: AOV init info buffer pointer
   * @return
   */
  virtual void getAOVInitInfo(intptr_t p_buf, const uint32_t buf_size);
  /**
   * @brief destroy AE/AWB DB Util
   * @param
   * @return
   */
  virtual void unInitAOVAssist();

 public:
  explicit Hal3AFlowCtrlImp(uint32_t sensor_idx);
  virtual ~Hal3AFlowCtrlImp();

 private:
  void doNotifyCb(IHal3ACb::ECb_T eId,
                          intptr_t i4Arg1,
                          intptr_t i4Arg2,
                          intptr_t i4Arg3);
  uint32_t m_sensor_index;
  EventObserver* m_evt_observer;
};

class Hal3ANode : public IHal3AFlowCtrl, IHal3ACb {
 public:
  friend class Hal3AGTest;
  static Hal3ANode* getInstance(const uint32_t sensor_idx);
  virtual int32_t getInitialInfo(const v1_0::mtk_hal3a_config& r_hal3a_config,
                                 v1_0::mtk_hal3a_initial_info& info);
  virtual int32_t lightWeightReConfig(
                    const v1_0::mtk_hal3a_config& r_hal3a_config);
  virtual int32_t config(const v1_0::mtk_hal3a_config& r_hal3a_config);
  virtual int32_t streamOn();
  virtual int32_t streamOff();
  virtual int32_t prePause(uint64_t request_id);
  virtual int32_t pause(uint64_t request_id);
  virtual int32_t resume();
  virtual int32_t setControl(uint64_t request_id,
                             const mtk_hal3a_metaset& r_hal3a_metaset);
  virtual int32_t getResult(uint64_t request_id,
                            mtk_hal3a_metaset* p_hal3a_metaset);
  virtual int32_t getStatBufferSize();
  virtual int32_t doOfflineAWB(const mtk_hal3a_offlineAWB_input& in,
                               mtk_hal3a_offlineAWB_output& out);
  virtual void GetMultiWBRemapping(mtk_wb_remap_info& r_wb_remap_info,
                                   NSCam::IMetadata* p_Bss_imeta);

  int32_t triggerCaptureEnd(const mtk_hal3a_stt_info& stt_info);
  int32_t triggerAFCalculation(const mtk_hal3a_stt_info& stt_info,
                               const uint64_t ALGO_CYCLE);
  int32_t trigger2ACalculation(const mtk_hal3a_stt_info& stt_info,
                               const uint64_t ALGO_CYCLE);
  void NotifyFlashPolicy(uint64_t stt_id);

  virtual int32_t setSttBuffer(const mtk_hal3a_stt_info& stt_info);
  virtual int32_t getSetting(uint64_t request_id,
                             uint64_t alternative_request_id,
                             bool on_ready,
                             mtk_hal3a_setting& p_hal3a_setting);
  virtual bool availableForNextRequest();
  virtual int32_t notifyStartOfFrame(
      const v1_0::mtk_hal3a_sof_info& r_3a_sof_info);
  virtual bool isNeed3APaddingAndCount(uint64_t request_id);
  virtual void notifyEnQRequestId(uint64_t request_id);
  virtual void queryScenario(int32_t& scenario,
                             std::vector<uint8_t>* const v_scen_param_buf);
  virtual int32_t getDebugInfo(v1_0::mtk_hal3a_debug& debug);
  virtual int32_t getSerialPrefix();
  virtual int32_t notifyAbnormalFrmID(int64_t abnormalID);
  virtual int64_t getLatestSettingID();

  //  Interface of IHal3AAssist
 public:
  virtual int32_t notifyPowerOn();
  virtual int32_t notifyPowerOff();
  virtual int32_t get3APolicy(const mtk_hal3a_policy_input& in,
                              mtk_hal3a_policy_output* const policy);
  virtual int32_t get3AInfo(mtk_hal3a_info* const info);
  virtual void get3ASttInfo(int32_t sensor_mode,
                            mtk_3a_stt_info* const stt_info);
  virtual int32_t setFDInfo(void* prFaces, Mtk3AFaceForceCtrl fd_control);
  // Plugin function
  virtual int32_t setOTInfo(const ObjectTrackingInfo& info);
  virtual int32_t setBokehAFInfo(const StereoHAL::GF_INFO_TO_AF& info);
  virtual int32_t notifyCamsysInfoChange(
      const mtk_camsys_info& info);         //  IHal3AFlowCtrl
  virtual int32_t sync2ASetting(uint64_t request_id,
      const v1_0::mtk_hal3a_metaset& r_hal3a_metaset);
  virtual void notifyPeripheralResume();
  virtual void waitPeripheralResumeDone();
  virtual int32_t notifyInflightCapture();  // IHal3AAssist
                                            //
  //  Interface of IAOVAssist
 public:
  /**
  * @brief create AOV AE/AWB DB Util
  * @param
  * @return
  */
  virtual void initAOVDbUtil();
  /**
   * @brief get AOV init info buffer size
   * @param
   * @return
   * - AOV init info buffer size
   */
  virtual uint32_t getAOVInitBufSize(const mtk_aov_init_input& input);
  /**
   * @brief get AOV init info
   * @param [in] init_input: input params needed for getting AOV init info
   * @param [in] buf_size: AOV init info buffer size
   * @param [out] p_buf: AOV init info buffer pointer
   * @return
   */
  virtual void getAOVInitInfo(intptr_t p_buf, const uint32_t buf_size);
  /**
   * @brief destroy AE/AWB DB Util
   * @param
   * @return
   */
  virtual void unInitAOVAssist();

 public:
  explicit Hal3ANode(uint32_t sensor_id);
  virtual ~Hal3ANode();

 private:
  struct FDInfo {
    MtkCameraFaceMetadata faces = {};  /*!< Type of face defined by FD algo */
    uint32_t num = 0;  /*!< Number of faces */
    /** Set false after faces be taken in AAO stage.
     *  Set true after provider send new faces.
     */
    mutable bool is_aa_can_take = false;
    /** Set false after faces be taken in AFO stage.
     *  Set true after provider send new faces.
     */
    mutable bool is_af_can_take = false;
  };

  void init();
  void uninit();
  void controlFlashOnOff(uint32_t enable_mode,
                                 uint32_t type = 0,
                                 StrobeHalInfo = {});
  void doNotifyCb(IHal3ACb::ECb_T eId,
                          intptr_t i4Arg1,
                          intptr_t i4Arg2,
                          intptr_t i4Arg3);
  void on3AStart(mtk_thread_request& task_request);
  void onAFStart(const mtk_thread_request& task_request);
  void on3AFinish(mtk_thread_request& task_request);
  void onAFFinish(mtk_thread_request& task_request);
  void pushSttQueue(uint64_t stt_number,
                    const mtk_cam_uapi_meta_raw_stats_0* p_stt_buffer,
                    bool is_rgbw_dual);
  void dumpSttQueue(uint64_t stt_number, uint64_t result_number,
                    NSCam::IMetadata& hal_meta, bool is_rgbw_dual);
  void SyncAF(const mtk_task3a_request& task3a_request);
  void Sync2A(const mtk_task3a_request& task3a_request);
  void dumpResult(uint64_t request_id,
                          NSCam::IMetadata& hal_meta,
                          const mtk_3a_result& result, bool is_rgbw_dual);
  bool isCriticalFrame(const mtk_3a_param& old_param,
                       const mtk_3a_param& new_param);
  void returnSttBuffer(const uint64_t stt_number, const uint32_t act_items);
  void preparePolicyInfo(
    const shared_ptr<mtk_3a_frame_info>& sp_ctrl_frm);
  void prepareDataOnParamStage(
    bool is_stt_aa,
    const shared_ptr<mtk_3a_frame_info>& frm_info) const;
  void prepareDataOnCalcStage(
    bool is_stt_aa,
    const shared_ptr<mtk_3a_frame_info>& sp_ctrl_frm,
    const shared_ptr<mtk_3a_frame_info>& sp_stt_frm);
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
  void setMetaBufferLayout(mtk_hal3a_setting& hal3a_setting,
                           const mtk_3a_param& param);

  /**
   * @brief collect custom xxx_output_info address.
   * @param [in] frame_info: module result
   * @param [out] r_3a_result_custom: custom module result address
   * @return
   */
  void collectCustomResult(const mtk_3a_result& r_3a_result,
                           mtk_3a_result_custom& r_3a_result_custom);
  /**
   * @brief Fill partial result to metadata and callback to CamCtrl after module
   *        calculation finish.
   * @param [in] request_id: request id
   * @param [out] is_2A: true is 2a, false is af
   * @return
   */
  void notifyEarlyResult(uint64_t request_id, bool is_2A,
                         v1_0::mtk_hal3a_partial_result partial_result);

  class MeUtil {
   public:
    MeUtil() : m_is_notify_to_stop(false)
             , m_is_start_up(false)
             , m_sensor_index(0)
             {}
    ~MeUtil() {}

    void Start(const uint32_t sensor_index);
    void Stop();
    void AcquireMeData(mtk_me_result& result);
    void ReleaseMeData();
   private:
    void _Start();
    void _Stop();
   private:
    std::atomic<bool> m_is_notify_to_stop;
    std::atomic<bool> m_is_start_up;
    std::shared_ptr<MECli> m_sp_me_cli;
    MEResult m_me_result;
    string m_user = "Hal3A";
    uint32_t m_sensor_index;
  };

  struct LastEnQInfo {
    uint64_t stats_aao_number;
    FlashCtrlPolicyOutput flash_ctrl_policy;
  };

 private:
  uint32_t m_sensor_index;
  uint32_t m_sensor_mode;
  NSCam::MSize m_tg_size = {};
  uint32_t m_mock_mode;
  bool m_auto_test_enable;
  int32_t m_ois_mode = MTK_EIS_FEATURE_OIS_OFF;
  bool m_ois_update_af_dac = false;
  Hal3AFrameInfoMgr m_frameinfomgr;
  v1_0::mtk_3a_sensor_info m_sensor_info = {};
  std::shared_ptr<IPeripheralController> m_peripheral_ctrl = nullptr;
  IHal3A* m_hal3a = nullptr;
  mtk_3a_param m_3a_param;
  mtk_sync3a_control_info m_sync3a_control_info;
  uint32_t m_debug_log;
  std::mutex m_life_lock;
  std::mutex m_3a_info_lock;
  std::atomic<Mtk3AFlowStage> m_stage = kStageNone;
  std::atomic<int32_t> m_prefix;
  std::atomic<int64_t> m_latest_setting_id;
  bool m_enable_cycle4;

  IHal3AListener* m_3a_listener;
  MetadataHelper m_meta_helper;
  EventObserver* m_evt_observer;
  Hal3AGuard* m_hal3a_guard;

  struct FDInfoHandle {
    mutable std::mutex lock = {};
    FDInfo info = {};
    uint32_t sensor_mode = 0;  /*!< Sensor mode as FDInfo was updated */
  } m_fd_handle;

  // flash
  bool m_flash_hw_support;
  bool m_sub_flash_enable;
  bool m_masterIdIsChange = 0;
  int32_t m_last_master_id = 0;

  // af
  bool m_is_vcm_support;
  // aov
  bool m_aov_enable = false;

  // thread
  Thread3A m_thread_3a;
  ThreadHelper m_thread;
  ThreadHelper m_thread_peripheral_vcm;
  bool m_enable_thread_peripheral;

  // Policy
  Hal3APolicy m_hal3a_policy;
  FlashPolicy m_flash_policy;

  // PolicyOutput Struct
  FlashPolicyOutput m_flash_policy_output;
  PolicyExtInput m_policy_ext_in;

  FlashOperation m_flash_operation = {};

  // Stereo Feature
  ISync3AFlowCtrl* m_Sync3AFlowCtrl;
  //
  PluginDataSet m_plugin = {};
  // For AI3A workaround
  std::array<uint64_t, 8> ai3a_id_list = {};
  uint32_t ai3a_id_ring_idx = 0;
  // statisit buffer queue for NDD dump
  std::mutex m_queue_lock;
  std::vector<std::pair<std::string, std::vector<unsigned char>>> m_stt_queue;
  //
  std::atomic<bool> m_is_stagger = false;
  std::atomic<bool> m_is_mstream = false;
  bool m_is_on_device_tuning = false;
  //
  MeUtil m_me_util;
  bool m_is_ai_shutter_v1_en;
  NSCam::Utils::GyroMVResult mGyroMVResult = {};
  //
  mtk::hal3a::SensorInitialDynamicInfo m_sensor_init_dynamic_info;
  uint32_t m_sync2aSetting_request_id;
  std::shared_ptr<NSCam::CTM::TaskQueue> mSerialQ;
  bool m_is_remosaic = false;
  std::atomic<bool> m_is_subsample_mode = false;
  // [3AHAL Customize plug-in]
  mtk::hal3aCustom::IHal3ACustom* m_hal3a_custom;
  std::shared_ptr<NSCam::OrientationProvider> m_ori_provider = nullptr;
  std::atomic<uint64_t> m_sensor_exp_ns = 33000000;
  std::atomic<bool> m_is_high_fps = false;
};

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_AAAHAL_SOURCE_HAL3AFLOWCTRL_V1_0_IHAL3AFLOWCTRLIMP_H_
