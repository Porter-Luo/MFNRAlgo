/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2010. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "Hal3AFlowCtrl_v1.0"

// custom folder
#include <debug_exif/aaa/dbg_aaa_param.h>

// aaa folder
#include <aaa_hal_private.h>
#include <aaa_hal_thread/Thread3A.h>
#include <aaa_hal_guard/Hal3AGuard.h>
#include <common/include/3a_hal_log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <common/include/Property.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/include/mtkcam-interfaces/isphal/IspTuningMeta.h>
#include <mtkcam-interfaces/taskmgr/CentralTaskMgr.h>
#include <mtkcam-interfaces/include/mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h>

#include <faces.h>

#include <mtkcam-android/utils/metastore/IMetadataProvider.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h>
#include <mtkcam-interfaces/utils/hw/HwTransform.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/feature/aiseg/Iaiseg_hal_if.h>
#include <peripheraldriver/strobe/strobe_hal.h>
#include <peripheraldriver/ois/ois_drv.h>
// FD Transformation
#include <mtkcam-core/feature/FaceDetection/fd_warp_convert.h>

// trace
#include <aaa_trace.h>

#include <IHal3AFlowCtrlImp.h>

// std lib
#include <semaphore.h>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <shared_mutex>

// Sandbox IPC
#include <Hal3AIPCClient.h>
// blackboard
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHalBlackBoard.h"

/******************************************************************************
 *
 ******************************************************************************/
using mtk::hal3a::IPeripheralController;
using mtk::hal3a::v1_0::mtk_3a_param;
using mtk::hal3a::v1_0::mtk_3a_result;
using mtk::hal3a::v1_0::mtk_ae_result;
using mtk::hal3a::v1_0::mtk_hal3a_metaset;
using mtk::hal3a::v1_0::mtk_hal3a_setting;
using mtk::hal3a::v1_0::mtk_hal3a_sof_info;
using mtk::hal3a::v1_0::mtk_hal3a_stt_info;
using mtk::hal3a::v1_0::mtk_result_of_camsys_change;
using mtk::hal3a::v1_0::mtk_task3a_request;
using mtk::hal3a::v1_0::mtk_sensor_test_pattern_data;
using mtk::hal3a::v1_0::mtk_sensor_test_pattern_mode;
using mtk::hal3a::v1_0::mtk_3a_cat_log;
using mtk::hal3a::v1_0::mtk_task3a_result;
using mtk::hal3a::v1_0::mtk_hal3a_partial_result;

using mtk::hal3a::Hal3AFlowCtrlImp;
using mtk::hal3a::Hal3ANode;
using mtk::hal3a::Mtk3AActiveItem::kAE;
using mtk::hal3a::Mtk3AActiveItem::kAF;
using mtk::hal3a::Mtk3AActiveItem::kAWB;
using mtk::hal3a::Mtk3AActiveItem::kFlash;
using mtk::hal3a::Mtk3AActiveItem::kFlicker;
using mtk::hal3a::Mtk3AActiveItem::kShading;

using NSCam::IMetadata;
using NSCam::IMetadataProvider;

using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::eSensorId;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::NddData;

using NSCam::NSCamFeature::NSFeaturePipe::P2G::ME_NOTIFY_WAIT_FINISH;
using std::make_shared;
using std::map;
using std::shared_ptr;
using std::string;

static NSCamHW::HwMatrix g_hw_mat;
#define ACTIVE_ITEM_3A (kAE | kAWB | kFlash | kFlicker | kShading)
#define ACTIVE_ITEM_AF (kAF)

#define MY_INST_T map<uint32_t, shared_ptr<mtk::hal3a::Hal3AFlowCtrlImp>>
static MY_INST_T g_multiton;

#define HAL3ACTRL_LOG_HANDSHAKE (1 << 0)
#define HAL3ACTRL_LOG_FRAMEINFO (1 << 1)
#define HAL3ACTRL_LOG_FACEDECTION (1 << 2)

#define MAX(a, b) ((a) >= (b) ? (a) : (b))
#define MIN(a, b) ((a) < (b) ? (a) : (b))

#define QUERY_SENSOR_INFO_INTERVAL (30)
#define CALCULATE_TIMEOUT (1500)

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of createInstance
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
static std::mutex g_multiton_lock = {};
static std::shared_ptr<Hal3AFlowCtrlImp> _createInstance(uint32_t sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);
  auto iter = g_multiton.find(sensor_idx);
  if (iter != g_multiton.end()) {
    return iter->second;
  } else {
    g_multiton[sensor_idx] = make_shared<Hal3AFlowCtrlImp>(sensor_idx);
    return g_multiton[sensor_idx];
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of IAOVAssist
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

std::shared_ptr<IAOVAssist> IAOVAssist::createInstance(uint32_t sensor_idx) {
  std::shared_ptr<Hal3AFlowCtrlImp> sp = _createInstance(sensor_idx);
  if (sp)
    sp->initAOVDbUtil();
  return sp;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of IHal3AAssist
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

std::shared_ptr<IHal3AAssist> IHal3AAssist::createInstance(
    uint32_t sensor_idx) {
  return _createInstance(sensor_idx);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of IHal3AFlowCtrl
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

std::shared_ptr<IHal3AFlowCtrl> IHal3AFlowCtrl::createInstance(
    uint32_t sensor_idx) {
  return _createInstance(sensor_idx);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of Hal3AFlowCtrlImp
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
Hal3AFlowCtrlImp::Hal3AFlowCtrlImp(uint32_t sensor_idx)
  : m_sensor_index(sensor_idx),
    m_evt_observer(EventObserver::getInstance()) {
}

Hal3AFlowCtrlImp::~Hal3AFlowCtrlImp() {
  HAL_LLSD0("+");
  HAL_LLSD0("- done");
}

int32_t Hal3AFlowCtrlImp::getInitialInfo(
    const v1_0::mtk_hal3a_config& r_hal3a_config,
    v1_0::mtk_hal3a_initial_info& info) {
  return m_evt_observer->getInitialInfo(m_sensor_index, r_hal3a_config, info);
}

int32_t Hal3AFlowCtrlImp::lightWeightReConfig(
  const v1_0::mtk_hal3a_config& r_hal3a_config) {
  return m_evt_observer->lightWeightReConfig(m_sensor_index, r_hal3a_config);
}

int32_t Hal3AFlowCtrlImp::config(const v1_0::mtk_hal3a_config& r_hal3a_config) {
  return m_evt_observer->config(m_sensor_index, r_hal3a_config);
}

int32_t Hal3AFlowCtrlImp::streamOn() {
  return m_evt_observer->streamOn(m_sensor_index);
}

int32_t Hal3AFlowCtrlImp::streamOff() {
  return m_evt_observer->streamOff(m_sensor_index);
}

int32_t Hal3AFlowCtrlImp::prePause(uint64_t request_id) {
  return m_evt_observer->prePause(m_sensor_index, request_id);
  return 0;
}

int32_t Hal3AFlowCtrlImp::pause(uint64_t request_id) {
  return m_evt_observer->pause(m_sensor_index, request_id);
}

int32_t Hal3AFlowCtrlImp::resume() {
  return m_evt_observer->resume(m_sensor_index);
}

int32_t Hal3AFlowCtrlImp::setControl(uint64_t request_id,
                                     const mtk_hal3a_metaset& r_hal3a_metaset) {
  return m_evt_observer->setControl(m_sensor_index,
                                    request_id, r_hal3a_metaset);
}

bool Hal3AFlowCtrlImp::availableForNextRequest() {
  return true;
}

int32_t Hal3AFlowCtrlImp::notifyStartOfFrame(
    const mtk_hal3a_sof_info& r_3a_sof_info) {
  return m_evt_observer->notifyStartOfFrame(m_sensor_index, r_3a_sof_info);
}

int32_t Hal3AFlowCtrlImp::getSetting(uint64_t request_id,
                                     uint64_t alternative_request_id,
                                     bool on_ready,
                                     mtk_hal3a_setting& hal3a_setting) {
  return m_evt_observer->getSetting(m_sensor_index,
                                    request_id,
                                    alternative_request_id,
                                    on_ready,
                                    hal3a_setting);
}

int32_t Hal3AFlowCtrlImp::getResult(uint64_t request_id,
                                    mtk_hal3a_metaset* p_hal3a_metaset) {
  return m_evt_observer->getResult(m_sensor_index, request_id, p_hal3a_metaset);
}

int32_t Hal3AFlowCtrlImp::setSttBuffer(const mtk_hal3a_stt_info& stt_info) {
  return m_evt_observer->setSttBuffer(m_sensor_index, stt_info);
}

int32_t Hal3AFlowCtrlImp::setFDInfo(void* prFaces,
                                    Mtk3AFaceForceCtrl fd_control) {
  return m_evt_observer->setFDInfo(m_sensor_index, prFaces, fd_control);
}

void Hal3AFlowCtrlImp::doNotifyCb(IHal3ACb::ECb_T /*eId*/,
                                  intptr_t /*arg1*/,
                                  intptr_t /* arg2 */,
                                  intptr_t /* arg3 */) {
}

int32_t Hal3AFlowCtrlImp::notifyPowerOn() {
  return m_evt_observer->notifyPowerOn(m_sensor_index);
}
int32_t Hal3AFlowCtrlImp::notifyPowerOff() {
  return m_evt_observer->notifyPowerOff(m_sensor_index);
}

int32_t Hal3AFlowCtrlImp::get3APolicy(const mtk_hal3a_policy_input& in,
                                      mtk_hal3a_policy_output* const policy) {
  return m_evt_observer->get3APolicy(m_sensor_index, in, policy);
}

int32_t Hal3AFlowCtrlImp::get3AInfo(mtk_hal3a_info* const info) {
  return m_evt_observer->get3AInfo(m_sensor_index, info);
}

void Hal3AFlowCtrlImp::get3ASttInfo(int32_t sensor_mode,
                             mtk_3a_stt_info* const stt_info) {
  m_evt_observer->get3ASttInfo(m_sensor_index, sensor_mode, stt_info);
}

bool Hal3AFlowCtrlImp::isNeed3APaddingAndCount(uint64_t request_id) {
  return m_evt_observer->isNeed3APaddingAndCount(m_sensor_index, request_id);
}

void Hal3AFlowCtrlImp::notifyEnQRequestId(uint64_t /*request_id*/) {
}

void Hal3AFlowCtrlImp::queryScenario(int32_t& scenario,
  std::vector<uint8_t>* const v_scen_param_buf) {
  return m_evt_observer->queryScenario(m_sensor_index, scenario,
                                       v_scen_param_buf);
}

int32_t Hal3AFlowCtrlImp::getDebugInfo(mtk_hal3a_debug& debug) {
  return m_evt_observer->getDebugInfo(m_sensor_index, debug);
}

void Hal3AFlowCtrlImp::notifyPeripheralResume() {
  m_evt_observer->notifyPeripheralResume(m_sensor_index);
}

void Hal3AFlowCtrlImp::waitPeripheralResumeDone() {
  m_evt_observer->waitPeripheralResumeDone(m_sensor_index);
}

int32_t Hal3AFlowCtrlImp::getStatBufferSize() {
  return m_evt_observer->getStatBufferSize(m_sensor_index);
}

int32_t Hal3AFlowCtrlImp::doOfflineAWB(const mtk_hal3a_offlineAWB_input& in,
                                       mtk_hal3a_offlineAWB_output& out) {
  return m_evt_observer->doOfflineAWB(m_sensor_index, in, out);
}

void Hal3AFlowCtrlImp::GetMultiWBRemapping(mtk_wb_remap_info& r_wb_remap_info,
                                           NSCam::IMetadata* p_Bss_imeta) {
  m_evt_observer->GetMultiWBRemapping(m_sensor_index,
                                      r_wb_remap_info, p_Bss_imeta);
}

int32_t Hal3AFlowCtrlImp::getSerialPrefix() {
  return m_evt_observer->getSerialPrefix(m_sensor_index);
}

int32_t Hal3AFlowCtrlImp::notifyAbnormalFrmID(int64_t abnormalID) {
  return m_evt_observer->notifyAbnormalFrmID(m_sensor_index, abnormalID);
}

int64_t Hal3AFlowCtrlImp::getLatestSettingID() {
  return m_evt_observer->getLatestSettingID(m_sensor_index);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of 3A Plug-In
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t Hal3AFlowCtrlImp::setOTInfo(const ObjectTrackingInfo& info) {
  return m_evt_observer->setOTInfo(m_sensor_index, info);
}
int32_t Hal3AFlowCtrlImp::setBokehAFInfo(const StereoHAL::GF_INFO_TO_AF& info) {
  return m_evt_observer->setBokehAFInfo(m_sensor_index, info);
}
int32_t Hal3AFlowCtrlImp::notifyCamsysInfoChange(const mtk_camsys_info& info) {
  return m_evt_observer->notifyCamsysInfoChange(m_sensor_index, info);
}

int32_t Hal3AFlowCtrlImp::notifyInflightCapture() {
  return m_evt_observer->notifyInflightCapture(m_sensor_index);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of AOV interface
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void Hal3AFlowCtrlImp::initAOVDbUtil() {
  m_evt_observer->initAOVDbUtil(m_sensor_index);
}

uint32_t Hal3AFlowCtrlImp::getAOVInitBufSize(const mtk_aov_init_input& input) {
  return m_evt_observer->getAOVInitBufSize(m_sensor_index, input);
}

void Hal3AFlowCtrlImp::getAOVInitInfo(intptr_t p_buf, const uint32_t buf_size) {
  m_evt_observer->getAOVInitInfo(m_sensor_index, p_buf, buf_size);
}

void Hal3AFlowCtrlImp::unInitAOVAssist() {
  m_evt_observer->unInitAOVAssist(m_sensor_index);
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Private Function of Hal3AFlowCtrlImp (Life Cycle Stage)
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

int32_t Hal3AFlowCtrlImp::sync2ASetting(
    uint64_t request_id,
    const v1_0::mtk_hal3a_metaset& r_hal3a_metaset) {
  return m_evt_observer->sync2ASetting(m_sensor_index,
                                       request_id,
                                       r_hal3a_metaset);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of Hal3ANode
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class hal3aMultiton {
  static const uint32_t array_size = 12;
  std::array<std::unique_ptr<Hal3ANode>, array_size> array_multiton;
  std::array<std::once_flag, array_size> once_flags;
  std::map<uint32_t, std::unique_ptr<Hal3ANode>> map_multiton;
  std::shared_mutex map_lock;

  Hal3ANode* getMapMultiton(uint32_t sensor_idx) {
    {
      std::shared_lock<std::shared_mutex> lock(map_lock);
      auto iter = map_multiton.find(sensor_idx);
      if (__builtin_expect(iter != map_multiton.end(), 1))
        return iter->second.get();
    }

    std::unique_lock<std::shared_mutex> lock(map_lock);
    if (map_multiton.find(sensor_idx) != map_multiton.end()) {
      return map_multiton[sensor_idx].get();
    } else {
      map_multiton[sensor_idx] = std::make_unique<Hal3ANode>(sensor_idx);
      return map_multiton[sensor_idx].get();
    }
  }

  inline Hal3ANode* getArrayMultiton(uint32_t sensor_idx) {
    std::call_once(once_flags[sensor_idx], [&]() {
      array_multiton[sensor_idx] = std::make_unique<Hal3ANode>(sensor_idx);
      HAL_LLD0("hal3ANode instance sensor:%u is created", sensor_idx);
    });
    return array_multiton[sensor_idx].get();
  }

 public:
  inline Hal3ANode* operator[](uint32_t sensor_index) {
    if (sensor_index < array_size)
      return getArrayMultiton(sensor_index);
    return getMapMultiton(sensor_index);
  }
};

static hal3aMultiton g_miltiton_Hal3ANode;
Hal3ANode* Hal3ANode::getInstance(const uint32_t sensor_idx) {
  return g_miltiton_Hal3ANode[sensor_idx];
}

Hal3ANode::Hal3ANode(uint32_t sensor_idx)
    : m_sensor_index(sensor_idx),
      m_sensor_mode(0),
      m_auto_test_enable(0),
      m_frameinfomgr(Hal3AFrameInfoMgr(sensor_idx)),
      m_peripheral_ctrl(
          mtk::hal3a::IPeripheralController::GetInstance(sensor_idx)),
      m_hal3a(NULL),
      m_3a_param(),
      m_debug_log(0),
      m_prefix(PRIMARY_PREFIX),
      m_latest_setting_id(0xffffffffffffffff),
      m_enable_cycle4(false),
      m_3a_listener(0),
      m_meta_helper(),
      m_evt_observer(EventObserver::getInstance()),
      m_hal3a_guard(Hal3AGuard::GetInstance(sensor_idx)),
      m_flash_hw_support(false),
      m_sub_flash_enable(false),
      m_is_vcm_support(true),
      m_thread_3a(sensor_idx, this),
      m_enable_thread_peripheral(false),
      m_hal3a_policy(sensor_idx),
      m_flash_policy(sensor_idx),
      m_flash_policy_output(),
      m_policy_ext_in(),
      m_is_ai_shutter_v1_en(false),
      m_sync2aSetting_request_id(0) {
  // m_thread.Start("Hal3AFlowCtrl_Life", NICE_CAMERA_3A_MAIN);
  HAL_LLSD0("Hal3ANode ctor +");

  m_Sync3AFlowCtrl = ISync3AFlowCtrl::GetInstance();

  GET_PROP("vendor.hal3a.mock.enable", m_mock_mode, 0);
  if (m_hal3a == NULL)
    m_hal3a = IHal3A::GetInstance(m_sensor_index);
  GET_PROP("vendor.autotesttool.enable", m_auto_test_enable, 0);

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  m_hal3a_custom =
      mtk::hal3aCustom::IHal3ACustom::createInstance(m_sensor_index);
#endif

  HAL_LLSD0("Hal3ANode ctor -");
}

Hal3ANode::~Hal3ANode() {
  HAL_LLSD0("+");
  HAL_LLSD0("- done");
}

int32_t Hal3ANode::getInitialInfo(
    const v1_0::mtk_hal3a_config& r_hal3a_config,
    v1_0::mtk_hal3a_initial_info& info) {
  setTraceLevel();
  AAA_TRACE_D("getInitialInfo");
  // Wait power on finish
  {
    std::unique_lock<std::mutex> autoLock(m_life_lock);
    if (m_stage == kStageNotifyPwrOn) {
      HAL_LLSI0("wait notifyPowerOn...");
      AAA_TRACE_D("wait notifyPowerOn");
      m_thread.WaitJobDone();
      AAA_TRACE_END_D;
    }
  }

  HAL_LLSD0("+");
  AAA_TRACE_D("Query static meta");
  v1_0::mtk_3a_config config = {};
  IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_sensor_index);
  if (pMetadataProvider) {
    NSCam::IMetadata r_static_meta =
        pMetadataProvider->getMtkStaticCharacteristics();
    mtk_3a_setup_info r_3a_setup_info(
        r_hal3a_config.sensor_mode, m_sensor_index,
        r_hal3a_config.sensor_tg_width, r_hal3a_config.sensor_tg_height);
    m_meta_helper.setupStaticMeta(r_3a_setup_info, r_static_meta);
    config.static_meta = r_static_meta;
  } else {
    HAL_LLSE0("get static metadata fail \n");
  }
  mtk_3a_static_info r_3a_static_info = m_meta_helper.getStaticInfo();
  AAA_TRACE_END_D;
  //
  AAA_TRACE_D("get iris data");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetIrisData,
                                 (intptr_t)(&config.iris_info), 0, 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("get sensor static info");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetSensorStaticInfo,
                                 (intptr_t)(&config.sensor_static_info_array),
                                 0, 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("get sensor initial dynamic info");
  m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kGetPartialSensorInitialDynamicInfo,
      (intptr_t)(&config.sensor_init_dynamic_info), 0, 0, 0);
  config.sensor_init_dynamic_info.by_sensor_mode_info =
      m_sensor_init_dynamic_info.by_sensor_mode_info;
  AAA_TRACE_END_D;
  AAA_TRACE_D("get light sensor info");
  NSCam::Utils::SensorData light_data;
  m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kGetLightData,
      (intptr_t)(&config.light_sensor_flow_enable),
      (intptr_t)(&light_data), 0, 0);
  config.light_sensor_output = light_data.light;
  AAA_TRACE_END_D;

  // config 3A binary
  mtk_sync3a_config sync3a_config = {};
  m_meta_helper.convertToConfigRequest(r_hal3a_config, &config, &sync3a_config);
  config.control_config = r_hal3a_config;
  config.sensor_idx = m_sensor_index;
  config.orientation.sensor_orientation =
      r_3a_static_info.sensor_orientation;  // sensor info from static metadata
  config.orientation.facing =
      r_3a_static_info.facing;  // sensor info from static metadata
  config.tg_width = r_hal3a_config.sensor_tg_width;
  config.tg_height = r_hal3a_config.sensor_tg_height;
  config.fno = r_3a_static_info.f_number;
  config.focal_length = r_3a_static_info.focus_length;
  config.sensor_mode = r_hal3a_config.sensor_mode;

  v1_0::mtk_hw_initial_setting result = {};

  if (m_frameinfomgr.existLatestFinished()) {
    const mtk_3a_result& latest_3a_result = m_frameinfomgr.getLatestFinished();
    config.request_id = latest_3a_result.request_id;
    HAL_LLSI0("LastFrmInfo(ReqNum:#%#lx(#%d))", config.request_id,
              (int32_t)config.request_id);
  } else {
    HAL_LLSI0("config(ReqNum:#%#lx(#%d))", config.request_id,
              (int32_t)config.request_id);
  }

  {
    std::lock_guard<std::mutex> autoLock(m_3a_info_lock);
    m_hal3a->GetHwInitialSetting(config, result);
  }

  // get result from 3A and update to isp pool
  if (m_frameinfomgr.existLatestFinished()) {
    mtk_3a_result& latest_3a_result = m_frameinfomgr.getLatestFinished();
    m_hal3a->GetResultForceUpdate(latest_3a_result.request_id,
                                  latest_3a_result, true);
    HAL_LLSI0("LastFrmInfo(ReqNum:#%#lx(#%d))", latest_3a_result.request_id,
              (int32_t)latest_3a_result.request_id);
    m_frameinfomgr.updateLatestFinished(latest_3a_result);
  }

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom)
    m_hal3a_custom->getInitialInfo(config.static_meta);
#endif

  info.sensor.ctrl.frame_rate = result.sensor_frame_rate;
  info.sensor.ctrl.exposure = result.ae_exp_table;
  auto& rate = info.sensor.ctrl.frame_rate;
  auto& exp = info.sensor.ctrl.exposure;
  HAL_LLSI0(
      "- frame rate(%d)/exp cnt(%d) exp(%ld, %ld, %ld, %ld, %ld, %ld, "
      "%ld, %ld, %ld, %ld), AE(M:%d, APP/HAL fps(%d~%d/%d~%d) "
      "is_ai_shutter_v1_en(%d) is_subsample_mode(%d) is_fd_enable(%d) "
      "is_remosaic(%d) is_keep_streaming_info(%d) fd_num(%d) valid_exp(%d) "
      "m_ori_provider(%p)",
      rate, exp.cnt, exp.table[0].exposure_ns, exp.table[1].exposure_ns,
      exp.table[2].exposure_ns, exp.table[3].exposure_ns,
      exp.table[4].exposure_ns, exp.table[5].exposure_ns,
      exp.table[6].exposure_ns, exp.table[7].exposure_ns,
      exp.table[8].exposure_ns, exp.table[9].exposure_ns,
      config.ae_target_mode, config.ae_min_fps, config.ae_max_fps,
      config.ae_sensor_min_fps, config.ae_sensor_max_fps,
      m_is_ai_shutter_v1_en, config.is_subsample_mode, config.is_fd_enable,
      config.remosaic_enable, config.is_keep_streaming_info,
      m_fd_handle.info.num, m_3a_param.ae_valid_exp, m_ori_provider.get());
  AAA_TRACE_END_D;
  return 0;
}

int32_t Hal3ANode::lightWeightReConfig(
  const v1_0::mtk_hal3a_config& r_hal3a_config) {
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "3AHAL lightWeightReConfig", 10000, 10000, "Hal3Av3");
  // Start config
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  GET_PROP("vendor.debug.hal3actrl.enable", m_debug_log, 0);
  HAL_LLSD0("+");
  // Reset Data
  AAA_TRACE_D("reset data");
  m_flash_policy.Reset();
  ai3a_id_list = {};
  ai3a_id_ring_idx = 0;
  m_meta_helper.resetRequest(m_3a_param);
  //
  m_3a_listener = r_hal3a_config.p_3a_listener;
  m_sensor_mode = r_hal3a_config.sensor_mode;

  m_tg_size.w = r_hal3a_config.sensor_tg_width;
  m_tg_size.h = r_hal3a_config.sensor_tg_height;
  AAA_TRACE_END_D;

  v1_0::mtk_3a_config config = {};
  config.request_id = RequestId::kUseReConfigId;
  AAA_TRACE_D("Query static meta");
  IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_sensor_index);
  if (pMetadataProvider) {
    IMetadata r_static_meta = pMetadataProvider->getMtkStaticCharacteristics();
    mtk_3a_setup_info r_3a_setup_info(r_hal3a_config.sensor_mode,
                                      m_sensor_index, m_tg_size.w, m_tg_size.h);
    m_meta_helper.setupStaticMeta(r_3a_setup_info, r_static_meta);
    config.static_meta = r_static_meta;
  } else {
    HAL_LLSE0("get static metadata fail \n");
  }
  mtk_3a_static_info r_3a_static_info = m_meta_helper.getStaticInfo();
  AAA_TRACE_END_D;

  //
  AAA_TRACE_D("peripheral NotifyEvent");
  // Config() uses perframe_dynamic_info no problem
  AAA_TRACE_D("get sensor perframe dynamicInfo");
  // Get sensor perframe dynamic info
  m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kGetSensorConfigDynamicInfo,
      (intptr_t)(&config.sensor_perframe_dynamic_info), 0, 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("get iris data");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetIrisData,
                                 (intptr_t)(&config.iris_info), 0, 0, 0);
  AAA_TRACE_END_D;
  // Get sensors name
  AAA_TRACE_D("get ALS sensor name");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetALSSensorName,
                                 (intptr_t)(&config.als_sensor_name[0]),
                                 (intptr_t)(&config.als_sensor_name[1]), 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("get flicker sensor name");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetFlickerSensorName,
                                 (intptr_t)(&config.flicker_sensor_name[0]),
                                 (intptr_t)(&config.flicker_sensor_name[1]),
                                 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("get color sensor name");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetColorSensorName,
                                 (intptr_t)(&config.color_sensor_name[0]),
                                 (intptr_t)(&config.color_sensor_name[1]),
                                 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("set ois config data");
  struct OisCfgData ois_cfg_data;
  ois_cfg_data.sensor_mode = m_sensor_mode;
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kSetOisCfgData,
                                 (intptr_t)(&ois_cfg_data), 0, 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_END_D;
  // set static info;
  m_sub_flash_enable = m_flash_policy.CheckSubFlashEnable(
      r_3a_static_info.sub_flash_enable,
      m_sensor_info.sensor_static_info.orientation);
  // config 3A binary
  // Stereo Feature: Config
  mtk_sync3a_config sync3a_config = {};
  sync3a_config.cam_physical_numbers = r_3a_static_info.cam_physical_numbers;
  m_meta_helper.convertToConfigRequest(r_hal3a_config, &config, &sync3a_config);

  // Reset FD handle
  {
    if (config.is_keep_streaming_info && m_fd_handle.info.num != 0) {
      m_fd_handle.info.is_aa_can_take = true;
      m_fd_handle.info.is_af_can_take = true;
      NSCam::FDUtil::convertResultToTargetMode(&m_fd_handle.info.faces,
          m_sensor_index, r_hal3a_config.sensor_mode);
      auto& meta = m_fd_handle.info.faces;
      HAL_LLSI1("Keep FD, sensor_mode(%d->%d) faces(%d,%d,%d,%d)",
      meta.sensorMode, r_hal3a_config.sensor_mode,
      meta.faces[0].rect[0], meta.faces[0].rect[1],
      meta.faces[0].rect[2], meta.faces[0].rect[3]);
    } else {
      m_fd_handle.info = {};
    }
  }

  m_aov_enable = config.aov_enable;
  // Disable Sensor Provider in AOV mode
  if (config.aov_enable) {
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kDisableSensorProvider, 0, 0, 0, 0);
  }
  // Check on-device-tuning condition
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(m_sensor_index);
  if (odt && odt->is_enable()) {
    m_is_on_device_tuning = true;
  } else {
    m_is_on_device_tuning = false;
  }
  // Check stagger & mstream
  m_is_stagger =
    (config.multiexp_hdr_mode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER);
  m_is_mstream =
    (config.ae_target_mode == MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR);
  // check subsample mode
  m_is_subsample_mode = config.is_subsample_mode;
  //
  m_is_high_fps = (config.ae_max_fps / r_hal3a_config.subsample_count >= 40000);
  config.sub_flash_enable = m_sub_flash_enable;
  config.control_config = r_hal3a_config;
  config.sensor_idx = m_sensor_index;
  config.orientation.sensor_orientation =
      r_3a_static_info.sensor_orientation;  // sensor info from static metadata
  config.orientation.facing =
      r_3a_static_info.facing;  // sensor info from static metadata
  config.tg_width = m_tg_size.w;
  config.tg_height = m_tg_size.h;
  config.fno = r_3a_static_info.f_number;
  config.focal_length = r_3a_static_info.focus_length;
  config.feature_mode = sync3a_config.feature_mode;
  config.sensor_mode = m_sensor_mode;

  AAA_TRACE_D("Hal3A LightWeightReConfig");
  m_hal3a->LightWeightReConfig(config);
  AAA_TRACE_END_D;

  // Create default 3A result
  {
    mtk_3a_result& r_3a_result = m_frameinfomgr.get3AResultBuffer();
    m_hal3a->GetResult(r_3a_result);
    m_frameinfomgr.updateLatestFinished(r_3a_result);
  }
  //
  m_3a_param.fast_switch_param = {};
  m_3a_param.fast_switch_param.sensor_mode = config.sensor_mode;
  m_3a_param.fast_switch_param.tg_size.w = config.tg_width;
  m_3a_param.fast_switch_param.tg_size.h = config.tg_height;
  m_3a_param.fast_switch_param.full_tg_size.w = config.tg_width;
  m_3a_param.fast_switch_param.full_tg_size.h = config.tg_height;
  m_3a_param.sensor_test_pattern.test_pattern_mode
      .sensor_test_pattern_mode_change = false;
  m_3a_param.sensor_test_pattern.test_pattern_mode
      .sensor_test_pattern_mode = -1;
  m_3a_param.fast_switch_param.is_seamless = false;
  m_3a_param.is_seamless_cap = false;
  m_3a_param.ae_min_fps = config.ae_min_fps;
  m_3a_param.ae_max_fps = config.ae_max_fps;
  m_3a_param.ae_valid_exp = config.ae_valid_exp;
  m_sensor_info.sensor_perframe_dynamic_info =
    config.sensor_perframe_dynamic_info;
  m_sensor_info.frm_cnt = QUERY_SENSOR_INFO_INTERVAL;

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom)
    m_hal3a_custom->lightWeightReConfig();
#endif

  HAL_LLSD0(
      "- listener(%p), sensor_id(%d), AE(M:%d, APP/HAL fps(%d~%d/%d~%d)), "
      "is_ai_shutter_v1_en(%d) is_subsample_mode(%d/count:%d) is_fd_enable(%d)"
      "is_remosaic(%d) is_keep_streaming_info(%d) fd_num(%d) valid_exp(%d)"
      "m_ori_provider(%p), tg_width/height(%d / %d)",
      m_3a_listener, m_sensor_info.sensor_static_info.sensor_id,
      config.ae_target_mode, config.ae_min_fps, config.ae_max_fps,
      config.ae_sensor_min_fps, config.ae_sensor_max_fps,
      m_is_ai_shutter_v1_en, config.is_subsample_mode,
      r_hal3a_config.subsample_count, config.is_fd_enable,
      config.remosaic_enable, config.is_keep_streaming_info,
      m_fd_handle.info.num, m_3a_param.ae_valid_exp, m_ori_provider.get(),
      config.tg_width, config.tg_height);
  return 0;
}

int32_t Hal3ANode::config(const v1_0::mtk_hal3a_config& r_hal3a_config) {
  setTraceLevel();
  // Wait power on finish
  {
    std::unique_lock<std::mutex> autoLock(m_life_lock);
    if (m_stage == kStageNotifyPwrOn) {
      HAL_LLSI0("wait notifyPowerOn...");
      AAA_TRACE_D("wait notifyPowerOn");
      m_thread.WaitJobDone();
      AAA_TRACE_END_D;
    }
  }

  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "3AHAL config", 10000, 10000, "Hal3Av3");
  // Start config
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  GET_PROP("vendor.debug.hal3actrl.enable", m_debug_log, 0);
  if (!(m_stage == kStageInit || m_stage == kStageConfig)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }
  setTraceLevel();
  HAL_LLSD0("+");
  // Reset Data
  AAA_TRACE_D("reset data");
  m_flash_policy.Reset();
  m_hal3a_policy.Reset();
  ai3a_id_list = {};
  ai3a_id_ring_idx = 0;
  //
  m_3a_listener = r_hal3a_config.p_3a_listener;
  m_sensor_mode = r_hal3a_config.sensor_mode;

  m_tg_size.w = r_hal3a_config.sensor_tg_width;
  m_tg_size.h = r_hal3a_config.sensor_tg_height;
  AAA_TRACE_END_D;

  m_hal3a_guard->initTimerRecord(kStartCf, RequestId::kUse3AInfoId, true);

  v1_0::mtk_3a_config config = {};
  AAA_TRACE_D("Query static meta");
  IMetadataProvider* pMetadataProvider =
      NSCam::NSMetadataProviderManager::valueFor(m_sensor_index);
  if (pMetadataProvider) {
    IMetadata r_static_meta = pMetadataProvider->getMtkStaticCharacteristics();
    mtk_3a_setup_info r_3a_setup_info(r_hal3a_config.sensor_mode,
                                      m_sensor_index, m_tg_size.w, m_tg_size.h);
    m_meta_helper.setupStaticMeta(r_3a_setup_info, r_static_meta);
    config.static_meta = r_static_meta;
  } else {
    HAL_LLSE0("get static metadata fail \n");
  }
  mtk_3a_static_info r_3a_static_info = m_meta_helper.getStaticInfo();
  AAA_TRACE_END_D;

  //
  AAA_TRACE_D("peripheral NotifyEvent");
  AAA_TRACE_D("get iris data");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetIrisData,
                                 (intptr_t)(&config.iris_info), 0, 0, 0);
  AAA_TRACE_END_D;
  // Get sensors name
  AAA_TRACE_D("get ALS sensor name");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetALSSensorName,
                                 (intptr_t)(&config.als_sensor_name[0]),
                                 (intptr_t)(&config.als_sensor_name[1]), 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("get flicker sensor name");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetFlickerSensorName,
                                 (intptr_t)(&config.flicker_sensor_name[0]),
                                 (intptr_t)(&config.flicker_sensor_name[1]),
                                 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("get color sensor name");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetColorSensorName,
                                 (intptr_t)(&config.color_sensor_name[0]),
                                 (intptr_t)(&config.color_sensor_name[1]),
                                 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("set ois config data");
  struct OisCfgData ois_cfg_data;
  ois_cfg_data.sensor_mode = m_sensor_mode;
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kSetOisCfgData,
                                 (intptr_t)(&ois_cfg_data), 0, 0, 0);
  AAA_TRACE_END_D;
  m_ori_provider = NSCam::OrientationProvider::createInstance("Hal3A",
      r_3a_static_info.sensor_orientation, r_3a_static_info.facing);
  AAA_TRACE_END_D;
  // set static info;
  m_sub_flash_enable = m_flash_policy.CheckSubFlashEnable(
      r_3a_static_info.sub_flash_enable,
      m_sensor_info.sensor_static_info.orientation);
  // config 3A binary
  // Stereo Feature: Config
  mtk_sync3a_config sync3a_config = {};
  sync3a_config.cam_physical_numbers = r_3a_static_info.cam_physical_numbers;
  m_meta_helper.convertToConfigRequest(r_hal3a_config, &config, &sync3a_config);

  // Reset FD handle
  {
    if (config.is_keep_streaming_info && m_fd_handle.info.num != 0) {
      m_fd_handle.info.is_aa_can_take = true;
      m_fd_handle.info.is_af_can_take = true;
      NSCam::FDUtil::convertResultToTargetMode(&m_fd_handle.info.faces,
          m_sensor_index, r_hal3a_config.sensor_mode);
      auto& meta = m_fd_handle.info.faces;
      HAL_LLSI1("Keep FD, sensor_mode(%d->%d) faces(%d,%d,%d,%d)",
      meta.sensorMode, r_hal3a_config.sensor_mode,
      meta.faces[0].rect[0], meta.faces[0].rect[1],
      meta.faces[0].rect[2], meta.faces[0].rect[3]);
    } else {
      m_fd_handle.info = {};
    }
  }

  m_aov_enable = config.aov_enable;
  // Disable Sensor Provider in AOV mode
  if (config.aov_enable) {
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kDisableSensorProvider, 0, 0, 0, 0);
  }
  // Check on-device-tuning condition
  auto odt = NSCam::TuningUtils::IOdtUtils::getInstance(m_sensor_index);
  if (odt && odt->is_enable()) {
    m_is_on_device_tuning = true;
  } else {
    m_is_on_device_tuning = false;
  }
  // Check stagger & mstream
  m_is_stagger =
    (config.multiexp_hdr_mode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER);
  m_is_mstream =
    (config.ae_target_mode == MTK_3A_FEATURE_AE_TARGET_MODE_MSTREAM_VHDR);
  // check subsample mode
  m_is_subsample_mode = config.is_subsample_mode;
  //
  m_is_high_fps = (config.ae_max_fps / r_hal3a_config.subsample_count >= 40000);
  m_is_ai_shutter_v1_en =
    ((config.capture_feature & NSCam::NSPipelinePlugin::MTK_FEATURE_AISHUTTER1)
    | IAisegHal::getSetting(m_sensor_index)) || config.is_ais_enable;
  // check remosaic
  m_is_remosaic = config.remosaic_enable;
  config.sub_flash_enable = m_sub_flash_enable;
  config.control_config = r_hal3a_config;
  config.sensor_idx = m_sensor_index;
  config.orientation.sensor_orientation =
      r_3a_static_info.sensor_orientation;  // sensor info from static metadata
  config.orientation.facing =
      r_3a_static_info.facing;  // sensor info from static metadata
  config.tg_width = m_tg_size.w;
  config.tg_height = m_tg_size.h;
  config.fno = r_3a_static_info.f_number;
  config.focal_length = r_3a_static_info.focus_length;
  config.feature_mode = sync3a_config.feature_mode;
  config.sensor_mode = m_sensor_mode;

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom)
    m_hal3a_custom->config(&r_hal3a_config.appMeta,
        &r_hal3a_config.halMeta, r_hal3a_config.p_hal3a_config_custom,
        &config.p_3a_config_custom);
#endif

  AAA_TRACE_D("Hal3A config");
  AAA_TRACE_D("sync3A config");
  m_hal3a_guard->RecordStartTime(kSyncFlowCf);
  m_Sync3AFlowCtrl->Config(m_sensor_index, sync3a_config);
  AAA_TRACE_END_D;
  m_hal3a->Config(config);
  AAA_TRACE_END_D;

  // Create default 3A result
  {
    mtk_3a_result& r_3a_result = m_frameinfomgr.get3AResultBuffer();
    m_hal3a->GetResult(r_3a_result);
    m_frameinfomgr.updateLatestFinished(r_3a_result);
  }

  //
  m_stage = kStageConfig;
  m_meta_helper.resetRequest(m_3a_param);
  m_3a_param.fast_switch_param = {};
  m_3a_param.fast_switch_param.sensor_mode = config.sensor_mode;
  m_3a_param.fast_switch_param.tg_size.w = config.tg_width;
  m_3a_param.fast_switch_param.tg_size.h = config.tg_height;
  m_3a_param.fast_switch_param.full_tg_size.w = config.tg_width;
  m_3a_param.fast_switch_param.full_tg_size.h = config.tg_height;
  m_3a_param.sensor_test_pattern.test_pattern_mode
      .sensor_test_pattern_mode_change = false;
  m_3a_param.sensor_test_pattern.test_pattern_mode
      .sensor_test_pattern_mode = -1;
  m_3a_param.fast_switch_param.is_seamless = false;
  m_3a_param.is_seamless_cap = false;
  m_3a_param.strobe_mode = MTK_FLASH_MODE_OFF;
  m_3a_param.sensor_rgbw_mode = config.sensor_rgbw_mode;
  m_3a_param.ae_min_fps = config.ae_min_fps;
  m_3a_param.ae_max_fps = config.ae_max_fps;
  m_3a_param.ae_valid_exp = config.ae_valid_exp;
  m_sensor_info.sensor_perframe_dynamic_info =
    config.sensor_perframe_dynamic_info;
  m_sensor_info.frm_cnt = QUERY_SENSOR_INFO_INTERVAL;
  m_ois_update_af_dac = config.ois_update_af_dac;

  m_enable_cycle4 = config.ae_max_fps / r_hal3a_config.subsample_count == 60000
           || (config.multiexp_hdr_mode & MTK_HDR_FEATURE_HDR_HAL_MODE_STAGGER);
  m_evt_observer->setAlgoCycle(m_sensor_index, m_enable_cycle4);

  HAL_LLSD0(
      "- listener(%p), sensor_id(%d), AE(M:%d, APP/HAL fps(%d~%d/%d~%d)), "
      "is_ai_shutter_v1_en(%d) is_subsample_mode(%d/count:%d), is_remosaic(%d) "
      "is_keep_streaming_info(%d) fd_num(%d) rgbw_mode(%d) ois_af_dac(%d) "
      "flash_mode(%d) valid_exp(%d) m_ori_provider(%p) CYCLE4:(%d)",
      m_3a_listener, m_sensor_info.sensor_static_info.sensor_id,
      config.ae_target_mode, config.ae_min_fps, config.ae_max_fps,
      config.ae_sensor_min_fps, config.ae_sensor_max_fps,
      m_is_ai_shutter_v1_en, config.is_subsample_mode,
      r_hal3a_config.subsample_count, config.remosaic_enable,
      config.is_keep_streaming_info, m_fd_handle.info.num,
      config.sensor_rgbw_mode, m_ois_update_af_dac, m_3a_param.strobe_mode,
      m_3a_param.ae_valid_exp, m_ori_provider.get(), m_enable_cycle4);
  return 0;
}

int32_t Hal3ANode::streamOn() {
  setTraceLevel();
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "3AHAL streamOn", 10000, 10000, "Hal3Av3");
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageConfig)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return -1;
  }
  // Set default value to sensor
  if (m_frameinfomgr.existLatestFinished()) {
    const mtk_3a_result& latest_3a_result = m_frameinfomgr.getLatestFinished();
    AAA_TRACE_D("FocusMove");
    m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kSetInitFocusPos,
      latest_3a_result.af_result.lens_position, 0, 0, 0);
    AAA_TRACE_END_D;
    if (m_ois_update_af_dac) {
      AAA_TRACE_D("SetFocusPositionToOis");
      m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kSetFocusPositionToOis,
        latest_3a_result.af_result.lens_position, 0, 0, 0);
      AAA_TRACE_END_D;
    }
    AAA_TRACE_D("FlashInitialDuty");
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kFlashInitialDuty,
        (intptr_t)latest_3a_result.flash_result.duty_setting, 0, 0, 0);
    AAA_TRACE_END_D;
    AAA_TRACE_D("NotifyOisStreamOn");
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kNotifyOisStreamOn, 0, 0, 0, 0);
    AAA_TRACE_END_D;
  }
  // Start util
  if (m_is_ai_shutter_v1_en) {
    m_me_util.Start(m_sensor_index);
  }
  // start threads
  AAA_TRACE_D("3A_Thread start");
  m_thread_3a.start("3A_Thread", NICE_CAMERA_3A_MAIN);
  AAA_TRACE_END_D;

  if (m_is_vcm_support) {
    AAA_TRACE_D("NotifyVcmStreamOn");
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kNotifyVcmStreamOn, 0, 0, 0, 0);
    AAA_TRACE_END_D;
  }

  // start 3A binary
  AAA_TRACE_D("Hal3A Start");
  v1_0::mtk_3a_start r_3a_start;
  m_hal3a->Start(r_3a_start);
  AAA_TRACE_END_D;

  AAA_TRACE_D("Sync3A StreamOn");
  m_Sync3AFlowCtrl->StreamOn(m_sensor_index);
  AAA_TRACE_END_D;

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom)
    m_hal3a_custom->streamOn();
#endif

  //
  m_stage = kStageStreamOn;
  HAL_LLSD0("done");
  return 0;
}

int32_t Hal3ANode::streamOff() {
  setTraceLevel();
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "3AHAL streamOff", 10000, 10000, "Hal3Av3");
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return -1;
  }

  AAA_TRACE_D("Sync3A StreamOff");
  m_Sync3AFlowCtrl->StreamOff(m_sensor_index);
  AAA_TRACE_END_D;

  // stop threads
  AAA_TRACE_D("3A_Thread stop");
  m_thread_3a.stop();
  AAA_TRACE_END_D;

  // wait for CTM (AF) all task done
  auto handle = NSCam::CTM::CentralTaskMgr::asyncPost(
      mSerialQ, NSCam::CTM::kTypePriorityDefault | NSCam::CTM::kTypeNeedFuture,
      [=](){
        HAL_LLD1("Wait for CTM release AF task...");
      });
  handle->get_future().wait();

  m_3a_listener = 0;

  AAA_TRACE_D("peripheral StreamOff");
  m_peripheral_ctrl->NotifyEvent(
    IPeripheralController::kNotifyOisStreamOff, 0, 0, 0, 0);

  if (m_is_vcm_support) {
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kNotifyVcmStreamOff, 0, 0, 0, 0);
  }
  AAA_TRACE_END_D;

  // stop 3A binary
  AAA_TRACE_D("Hal3A Stop");
  v1_0::mtk_3a_stop r_3a_stop;
  m_hal3a->Stop(r_3a_stop);
  AAA_TRACE_END_D;

  m_meta_helper.reset();

  m_frameinfomgr.uninit();
  m_prefix.store(PRIMARY_PREFIX, std::memory_order_relaxed);
  m_latest_setting_id = 0xffffffffffffffff;

  if (m_is_ai_shutter_v1_en) {  // stop util
    m_me_util.Stop();
  }

  // stop flash
  bool is_need_flash_off = m_flash_policy.handleStreamOff();
  if (is_need_flash_off) {
    m_flash_policy.SetStage(kNoFlashStage);
    controlFlashOnOff(STROBE_FLASH_OFF);
  }

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom)
    m_hal3a_custom->streamOff();
#endif

  m_stage = kStageConfig;
  HAL_LLSD0("done, No more InfoSize");
  return 0;
}

int32_t Hal3ANode::prePause(uint64_t request_id) {
  AAA_TRACE_D("Sync3A Pause");
  m_Sync3AFlowCtrl->Pause(m_sensor_index, (request_id & 0xFFFFFFFF));
  AAA_TRACE_END_D;
  return 0;
}

int32_t Hal3ANode::pause(uint64_t request_id) {
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }
  HAL_LLSD1("+");

  m_hal3a->PrePause();

  m_thread_3a.pause();

  if (m_is_vcm_support) {
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kNotifyVcmStreamOff, 0, 0, 0, 0);
  }

  // wait for CTM (AF) all task done
  auto handle = NSCam::CTM::CentralTaskMgr::asyncPost(
      mSerialQ, NSCam::CTM::kTypePriorityDefault | NSCam::CTM::kTypeNeedFuture,
      [=](){
        HAL_LLD1("Wait for CTM release AF task...");
      });
  handle->get_future().wait();

  // Return all stt buffer when pause (may returned repeatedly)
  if (m_3a_listener) {
    auto black_board = IHalBlackboard::getInstance(m_sensor_index);
    std::map<uint64_t, uint32_t> id_map;
    for (uint32_t index = 0; index < black_board->size(); ++index) {
      auto& slot = black_board->getSlotByIndex(index);
      uint64_t AAO_stats_number = reinterpret_cast<const mtk_hal3a_stt_info*>
                                 (slot.AAOgroup.data())->flag.request_id;
      if (AAO_stats_number > 0)
        id_map[AAO_stats_number] |= (Mtk3ASttTypeId::kAAO |
                                     Mtk3ASttTypeId::kCamsv |
                                     Mtk3ASttTypeId::kCustomAAO |
                                     Mtk3ASttTypeId::kMraw |
                                     Mtk3ASttTypeId::kAi3aO);
      uint64_t AFO_stats_number = reinterpret_cast<const mtk_hal3a_stt_info*>
                                  (slot.AFOgroup.data())->flag.request_id;
      if (AFO_stats_number > 0)
        id_map[AFO_stats_number] |= Mtk3ASttTypeId::kAFO;
    }
    m_3a_listener->notifySttBufDone(id_map);
    HAL_LLSD0("All AAO, AFO in blackBoard are returned");
  }

  m_hal3a->Pause();

  m_meta_helper.reset();

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom)
    m_hal3a_custom->pause();
#endif

  // Pause() indicates all the frame_info are no longer valid,
  // which means eliminating 'em is necessary
  m_frameinfomgr.uninit();
  m_prefix.store(PRIMARY_PREFIX, std::memory_order_relaxed);
  m_latest_setting_id = 0xffffffffffffffff;

  HAL_LLSD1("-");
  return 0;
}

int32_t Hal3ANode::resume() {
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }
  HAL_LLSD1("+");

  m_hal3a->Resume();

  m_thread_3a.resume();

  AAA_TRACE_D("Sync3A Resume");
  m_Sync3AFlowCtrl->Resume(m_sensor_index);
  AAA_TRACE_END_D;

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom)
    m_hal3a_custom->resume();
#endif

  HAL_LLSD1("-");
  return 0;
}

int32_t Hal3ANode::setControl(uint64_t request_id,
                              const mtk_hal3a_metaset& r_hal3a_metaset) {
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }

  shared_ptr<mtk_3a_frame_info> p_ctrl_frm =
    m_frameinfomgr.createControl(request_id);
  {
    std::shared_ptr<mtk_3a_frame_info> latest_frm =
                    m_frameinfomgr[request_id - 0x100000000];
    p_ctrl_frm->r_3a_param = m_3a_param;
    if (latest_frm) {
      // due to jump request problem: need explicitly assign req-1 valid_exp
      p_ctrl_frm->r_3a_param.ae_valid_exp = latest_frm->r_3a_param.ae_valid_exp;
    } else {
      HAL_LLSD1("Lost previous Req, use latest (#0x%lx) ae_valid_exp(%d)",
                m_3a_param.request_id, m_3a_param.ae_valid_exp);
    }

    p_ctrl_frm->r_3a_param.is_dummy_request = r_hal3a_metaset.dummy;
    p_ctrl_frm->r_3a_param.request_id = request_id;
    p_ctrl_frm->r_3a_param.r_sync3a_control_info.request_number =
        (request_id & 0xFFFFFFFF);
    p_ctrl_frm->r_3a_param.skip_exposure =
                r_hal3a_metaset.skip_exposure_setting;
    p_ctrl_frm->r_3a_param.is_initial_request =
      r_hal3a_metaset.dummy || r_hal3a_metaset.skip_exposure_setting;
    // Update mtk_hal3a_metaset
    mtk_hal3a_metaset& board_metaset =
              (*IHalBlackboard::getInstance(m_sensor_index))
                                .getBoardMeta(p_ctrl_frm->request_id);
    // Reset one-time flag in r_3a_param
    m_meta_helper.resetRequest(p_ctrl_frm->r_3a_param);
    if (!board_metaset.dummy) {
      // convert r_hal3a_metaset to r_3a_param
      m_meta_helper.convertToRequest(
          r_hal3a_metaset, &(board_metaset),
          &(p_ctrl_frm->r_3a_param),
          &(p_ctrl_frm->r_3a_param.r_sync3a_control_info));
      // check if seamless capture
      if (p_ctrl_frm->r_3a_param.fast_switch_param.is_seamless) {
        if (p_ctrl_frm->r_3a_param.capture_intent ==
            MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) {
          p_ctrl_frm->r_3a_param.is_seamless_cap = true;
        } else {
          p_ctrl_frm->r_3a_param.is_seamless_cap = false;
        }
      }
      m_is_stagger = p_ctrl_frm->r_3a_param.is_stagger;
      m_is_mstream = p_ctrl_frm->r_3a_param.is_mstream;
    }
    // Stereo Feature: set params
    p_ctrl_frm->r_3a_param.master_idx =
        p_ctrl_frm->r_3a_param.r_sync3a_control_info.master_idx;
    p_ctrl_frm->r_3a_param.sync2a_mode =
        p_ctrl_frm->r_3a_param.r_sync3a_control_info.sync2a_mode;

    if (!r_hal3a_metaset.dummy && r_hal3a_metaset.skip_exposure_setting &&
        p_ctrl_frm->r_3a_param.r_sync3a_control_info.sync2a_mode ==
            kSYNC2A_MODE_SYNC)
      m_Sync3AFlowCtrl->HandleAbortWaitingReq(m_sensor_index,
          p_ctrl_frm->r_3a_param.r_sync3a_control_info.request_number);

    m_tg_size = p_ctrl_frm->r_3a_param.fast_switch_param.tg_size;
    m_sensor_mode = p_ctrl_frm->r_3a_param.fast_switch_param.sensor_mode;

    p_ctrl_frm->critical_frame =
                isCriticalFrame(m_3a_param, p_ctrl_frm->r_3a_param);
    p_ctrl_frm->r_3a_param.is_critical_frame = p_ctrl_frm->critical_frame;

    // If critical frame in subsample mode, force 3A calculation
    if (m_is_subsample_mode && p_ctrl_frm->critical_frame) {
      p_ctrl_frm->r_3a_param.subsample_sync_info = 1;
      HAL_LLSI1("Force 3A calc for critical frame in subsample mode!");
    }

    // First N-Frame EnQ. Prepare 3A Setting without statistic buffer.
    if (p_ctrl_frm->r_3a_param.is_initial_request) {
      m_hal3a->FirstNFrameEnQ(request_id, p_ctrl_frm->r_3a_param);
      m_frameinfomgr.setPreviousFrame(p_ctrl_frm);
    }

    // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
    if (m_hal3a_custom)
      m_hal3a_custom->setControl(request_id, r_hal3a_metaset,
          &(p_ctrl_frm->r_3a_param.p_3a_param_custom));
#endif

    m_3a_param = p_ctrl_frm->r_3a_param;

    // Print log
    HAL_LLSD1(
        "(#%#lx/#%d) m_stage(%d) "
        "critical_frame(%d), number_of_faces(%d), APP/HAL fps(%d~%d/%d~%d) "
        "skip_exp(%d), dummy(%d), MetaCount(%d/%d), stagger(%d), odt(%d)",
        request_id, (int32_t)request_id, m_stage.load(),
        p_ctrl_frm->critical_frame,
        p_ctrl_frm->r_3a_param.faces.number_of_faces,
        m_3a_param.ae_min_fps, m_3a_param.ae_max_fps,
        m_3a_param.ae_sensor_min_fps, m_3a_param.ae_sensor_max_fps,
        r_hal3a_metaset.skip_exposure_setting, r_hal3a_metaset.dummy,
        r_hal3a_metaset.appMeta.count(), r_hal3a_metaset.halMeta.count(),
        m_is_stagger.load(), m_is_on_device_tuning);
  }
  return 0;
}

bool Hal3ANode::availableForNextRequest() {
  return true;
}

int32_t
Hal3ANode::notifyStartOfFrame(const mtk_hal3a_sof_info& /*r_3a_sof_info*/) {
  {
    std::lock_guard<std::mutex> autoLock(m_sensor_info.sensor_info_lock);
    if (m_sensor_info.frm_cnt >= QUERY_SENSOR_INFO_INTERVAL) {
      m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kGetSensorPerframeDynamicInfo,
        (intptr_t)(&m_sensor_info.sensor_perframe_dynamic_info), 0, 0, 0);
      m_sensor_info.frm_cnt = 1;
    } else {
      m_sensor_info.frm_cnt++;
    }
  }

  return 0;
}

int32_t Hal3ANode::getSetting(uint64_t request_id,
                              uint64_t /*alternative_request_id*/,
                              bool on_ready,
                              mtk_hal3a_setting& hal3a_setting) {
  if (!(m_stage == kStageConfig || m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }

  m_latest_setting_id = request_id;

  AAA_TRACE_D("getSetting");
  /**************************************
   *          Get frame info
   **************************************/
  shared_ptr<mtk_3a_frame_info> p_frame_info = m_frameinfomgr[request_id];
  CAM_ULOGM_ASSERT(p_frame_info, "[%s] req(#%#lx/#%d) No Frameinfo !",
      __FUNCTION__, request_id, (int32_t)request_id);

  if (p_frame_info->avoid_enq.fetch_sub(1, std::memory_order_relaxed) > 0) {
    HAL_LLSD1("req(#%#lx/#%d). avoid partial flash",
              request_id, (int32_t)request_id);
    return -1;
  }

  /**************************************
   *    Get Setting from 3A buffer queue
   **************************************/
  bool is_force_sync = p_frame_info->critical_frame;

  // Currently, skip_exposure_setting(true) means initial request
  bool is_initial_request = p_frame_info->r_3a_param.is_initial_request;
  mtk_hal3a_metaset& board_metaset =
              (*IHalBlackboard::getInstance(m_sensor_index))
                                .getBoardMeta(p_frame_info->request_id);

  mtk_3a_cat_log cat_log = {};
  cat_log.is_initial_request = is_initial_request;
  cat_log.dummy = board_metaset.dummy;
  cat_log.skip_exposure_setting = board_metaset.skip_exposure_setting;
  cat_log.enq_no_sync = (!on_ready && !is_force_sync);
  cat_log.sync2aSetting_request_id = m_sync2aSetting_request_id;

  mtk::hal3a::enq_policy policy = {
      .is_initial_request = is_initial_request,
      .is_force_sync = is_force_sync};
  shared_ptr<mtk_camsys_info> sp_camsys_data = nullptr;
  {
    AAA_TRACE_D("m_plugin");
    std::lock_guard<std::mutex> autoLock(m_plugin.cac_lock);
    if (m_plugin.camsys_info.IsValid()) {
      sp_camsys_data = make_shared<mtk_camsys_info>(m_plugin.camsys_info.data);
    }
    AAA_TRACE_END_D;
  }

  setMetaBufferLayout(hal3a_setting, p_frame_info->r_3a_param);

  AAA_TRACE_DEC("GetSettingToEnQ");
  int32_t ret_3a_to_enq = m_hal3a->GetSettingToEnQ(request_id, policy,
    p_frame_info->r_3a_param, p_frame_info->flash_ctrl_policy, sp_camsys_data,
    hal3a_setting, p_frame_info->r_setting_result, cat_log);
  AAA_TRACE_END_DEC;

  /**************************************
   *    Determine scenario
   **************************************/
  bool is_non_sync_enq = false;
  if (ret_3a_to_enq != 0) {
    p_frame_info->critical_frame_without_enque = true;
    // Get total log when > 1500 ms
    m_hal3a_guard->intervalCheck(p_frame_info->request_id, kStart3A,
                                 CALCULATE_TIMEOUT);
    HAL_LLSD1("[%s] req(#%#lx/#%d) Key Event! Cannot enqueue, "
        "because 3A are not finished yet!",
        __FUNCTION__, request_id, (int32_t)request_id);
    return -1;
  }

  if (request_id != p_frame_info->r_setting_result.request_id) {
    is_non_sync_enq = true;
  }
  if (is_initial_request) {
    CAM_ULOGM_ASSERT(!is_non_sync_enq,
        "[%s] req(#%#lx/#%d) Initial request should not be due!",
        __FUNCTION__, request_id, (int32_t)request_id);
  }

  uint64_t setting_id = p_frame_info->r_setting_result.request_id;
  // Do non-sync handling, due to ctrl frame won't be sent to thread 3A
  AAA_TRACE_D("is_non_sync_enq");
  if (is_non_sync_enq) {
    shared_ptr<mtk_3a_frame_info> p_non_sync_frame =
        m_frameinfomgr[setting_id];
    if (p_non_sync_frame) {
      std::lock_guard<std::mutex> autoLock(p_frame_info->policy_lock);
      p_frame_info->flash_ctrl_policy = p_non_sync_frame->flash_ctrl_policy;
    } else {
      HAL_LLSW1("[%s] req(#%#lx/#%d) Lost non-sync frame info(%#lx)!",
      __FUNCTION__, request_id, (int32_t)request_id, setting_id);
    }
  }
  AAA_TRACE_END_D;

  /**************************************
   *    Modify frame info by scenario
   **************************************/
  AAA_TRACE_DEC("HandleAbortWaitingReq");
  // Due case: need to post waiting camera
  if (is_non_sync_enq) {
    uint32_t due_state =
             p_frame_info->due_checker.fetch_add(1, std::memory_order_relaxed);
    HAL_LLSD1("Due event to abort MultiCam, requestID: %lx, "
              "start_calculation: %d",
              request_id, p_frame_info->start_calculation);
    if (p_frame_info->r_3a_param.r_sync3a_control_info.sync2a_mode ==
        kSYNC2A_MODE_SYNC && due_state == 0) {
      m_Sync3AFlowCtrl->HandleAbortWaitingReq(m_sensor_index,
          p_frame_info->r_3a_param.r_sync3a_control_info.request_number);
    }
  }
  AAA_TRACE_END_DEC;

  /**************************************
   *              Print Log
   **************************************/
  auto& s = hal3a_setting.driver_setting->sensor_setting;
  auto& r = *(reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>
              (hal3a_setting.raw_meta_va));
  auto& r_hist_x_hi = r.ae_param.pixel_hist_win_cfg_le[0].hist_x_hi;
  auto& r_hist_x_low = r.ae_param.pixel_hist_win_cfg_le[0].hist_x_low;
  auto& r_hist_y_hi = r.ae_param.pixel_hist_win_cfg_le[0].hist_y_hi;
  auto& r_hist_y_low = r.ae_param.pixel_hist_win_cfg_le[0].hist_y_low;
  auto& r_hdr_ratio = r.ae_param.hdr_ratio;
  auto& r_x_blk_num = r.prot.lsc_param.x_blk_num;
  auto& r_y_blk_num = r.prot.lsc_param.y_blk_num;
  uint64_t exp = s.exposure.table[AE_EXP_MODE_NE_T].exposure_ns;
  uint32_t exp_line = s.exposure.table[AE_EXP_MODE_NE_T].exposure_line;
  m_sensor_exp_ns.store(exp, std::memory_order_relaxed);

  // mraw meta
  uint32_t mraw_data0[6] = {0};
  uint32_t mraw_data1[6] = {0};
  uint32_t mraw_cnt = 0;
  for (uint32_t index = 0; index < VC_MAX_NUM; ++index) {
    if (hal3a_setting.mraw_meta[index] != nullptr) {
      mtk_cam_uapi_meta_mraw_stats_cfg* mraw_meta =
                                  hal3a_setting.mraw_meta[index];
      uint32_t *mraw_data = nullptr;
      if (mraw_cnt == 0) {
        mraw_data = mraw_data0;
      } else if (mraw_cnt == 1) {
        mraw_data = mraw_data1;
      } else {
        break;
      }
      mraw_cnt++;
      if (mraw_data) {
        mraw_data[0] = index;
        mraw_data[1] = mraw_meta->mbn_param.mbn_dir;
        mraw_data[2] = mraw_meta->mbn_param.mbn_pow;
        mraw_data[3] = mraw_meta->mbn_param.mbn_spar_pow;
        mraw_data[4] = mraw_meta->mbn_param.mbn_spar_con0;
        mraw_data[5] = mraw_meta->mqe_param.mqe_mode;
      }
    }
  }
  HAL_LLSD1(
      "(#%#lx/#%d), non_sync(%d) "
      "frm(%p), on_ready(%d), "
      "setting(#%#lx), frm_aao_stt(#%#lx), "
      "is_manual_pad(%d), "
      " is_force_sync(%d), is_hqc(%d), exp_cnt(%u), "
      "raw_meta: ae(%lu/%u/%u/%u/%u/%u/%d), lsc(%d/%d/%d/%d/%d), "
      "awb_crop(%d/%d/%d/%d), af(%d/%d/%u/%u), mraw_meta: "
      "VC:%d(%d/%d/%d/%d/%d), VC:%d(%d/%d/%d/%d/%d), "
      "test_pattern: Mode(%d) data(%d/%d/%d/%d/%d)",
      request_id, (int32_t)request_id, is_non_sync_enq, p_frame_info.get(),
      on_ready, setting_id,
      p_frame_info->stats_number_3a,
      p_frame_info->r_3a_param.is_initial_request, is_force_sync,
      p_frame_info->is_hqc, s.exposure.cnt, exp, exp_line,
      r_hist_x_hi, r_hist_x_low, r_hist_y_hi, r_hist_y_low, r_hdr_ratio,
      r_x_blk_num, r_y_blk_num, r.prot.lsc_param.x_size,
      r.prot.lsc_param.y_size, r.prot.lsc_param.stride,
      hal3a_setting.ai3ao_crop.p.x,
      hal3a_setting.ai3ao_crop.p.y,
      hal3a_setting.ai3ao_crop.s.w,
      hal3a_setting.ai3ao_crop.s.h,
      r.af_param.roi.left, r.af_param.roi.top,
      r.af_param.roi.width, r.af_param.roi.height,
      mraw_data0[0], mraw_data0[1], mraw_data0[2], mraw_data0[3],
      mraw_data0[4], mraw_data0[5], mraw_data1[0], mraw_data1[1],
      mraw_data1[2], mraw_data1[3], mraw_data1[4], mraw_data1[5],
      s.test_pattern, s.test_pattern_data.valid,
      s.test_pattern_data.Channel_R, s.test_pattern_data.Channel_Gb,
      s.test_pattern_data.Channel_Gr, s.test_pattern_data.Channel_B);
  AAA_TRACE_DEC("ae_exp(%lu)", exp);
  AAA_TRACE_END_DEC;
  AAA_TRACE_END_D;
  return 0;
}

int32_t Hal3ANode::triggerCaptureEnd(const mtk_hal3a_stt_info& stt_info) {
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }

  uint64_t stats_number = stt_info.flag.request_id;
  shared_ptr<mtk_3a_frame_info> p_frame_info = m_frameinfomgr[stats_number];
  CAM_ULOGM_ASSERT(p_frame_info, "Lost HQC control frame");

  uint64_t capture_end_frame = p_frame_info->request_id;

  // p_frame_info->stt_info = stt_info;
  p_frame_info->stats_number_3a = stats_number;

  p_frame_info->r_3a_param.capture_scenario = Mtk3AScenario::kCaptureP2;

  mtk_thread_request r_thread_request = {};
  r_thread_request.sp_ctrl_frm = p_frame_info;
  r_thread_request.sp_stt_frm  = p_frame_info;
  r_thread_request.task3a_request.request_id = stats_number;
  r_thread_request.task3a_request.p_3a_param = &(p_frame_info->r_3a_param);
  r_thread_request.task3a_request.stats_number = stats_number;
  r_thread_request.task3a_request.p_3a_request = &(p_frame_info->r_3a_calc);
  r_thread_request.task3a_result.p_3a_key_result =
                                            &(p_frame_info->r_3a_key_result);
  p_frame_info->r_3a_key_result.is_capture_end = true;
  m_thread_3a.postRequest(r_thread_request);

  HAL_LLSD1("Post capture end request to 3A thread. request ID: %lx",
             stats_number);
  return 0;
}

int32_t Hal3ANode::triggerAFCalculation(const mtk_hal3a_stt_info& stt_info,
                                        const uint64_t ALGO_CYCLE) {
  std::lock_guard<std::mutex> autoLock_L1(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }
  {
    uint64_t stats_number = stt_info.flag.request_id;

    if (!m_is_vcm_support) {
      HAL_LLSW1("[%s] (#%#lx/#%d) Receive AFO but af was not support!",
      __FUNCTION__, stats_number, (int32_t)stats_number);
      returnSttBuffer(stats_number, Mtk3ASttTypeId::kAFO);
      return 0;
    }

    /**************************************
     *   Acquire control frame info
     **************************************/
    // find the latest frame info with status_2a available
    auto p_ctrl_frm = m_frameinfomgr[stats_number + (ALGO_CYCLE << 32)];

    CAM_ULOGM_ASSERT(p_ctrl_frm,
      "[%s][idx(%u)] No frame info with prefix:(%lx)",
      __FUNCTION__, m_sensor_index, (stats_number >> 32) + ALGO_CYCLE);

    if (__builtin_expect(p_ctrl_frm->r_3a_param.is_initial_request, 0)) {
      if (m_3a_listener && (!m_enable_cycle4 ||
         ((p_ctrl_frm->request_id >> 32) != FIRST_REAL_REQ_PREFIX)))
        returnSttBuffer(stats_number, Mtk3ASttTypeId::kAFO);
      HAL_LLSW0("Initial request %lx should not be calculated",
                 p_ctrl_frm->request_id);
      return 0;
    }

    uint32_t due_state =
             p_ctrl_frm->due_checker.fetch_add(1, std::memory_order_relaxed);
    if (due_state != 0 && !p_ctrl_frm->start_calculation) {
      if (m_3a_listener && (!m_enable_cycle4 ||
         ((p_ctrl_frm->request_id >> 32) != FIRST_REAL_REQ_PREFIX)))
        returnSttBuffer(stats_number, Mtk3ASttTypeId::kAFO);
      HAL_LLSD1("This frame had been Due. reqeustID: %lx",
                p_ctrl_frm->request_id);
      return 0;
    }
    p_ctrl_frm->start_calculation = true;

    shared_ptr<mtk_3a_frame_info> p_stt_frm = m_frameinfomgr[stats_number];
    CAM_ULOGM_ASSERT(p_stt_frm,
      "[%s][idx(%u)] No frame info with prefix:(%lx)",
      __FUNCTION__, m_sensor_index, stats_number >> 32);

    AAA_TRACE_D("SttBuffer_AFO(#%d)", (uint32_t)stats_number);
    /**************************************
     *   Prepare frame info
     **************************************/

    p_ctrl_frm->stats_number_af = stats_number;
    /**************************************
     *   Post Calculation request to Hal3A
     **************************************/
    // post request to 3A/AF thread
    mtk_thread_request r_thread_request = {};
    r_thread_request.sp_ctrl_frm = p_ctrl_frm;
    r_thread_request.sp_stt_frm = p_stt_frm;
    r_thread_request.task3a_request.request_id = p_ctrl_frm->request_id;
    r_thread_request.task3a_request.p_3a_param = &(p_ctrl_frm->r_3a_param);

    r_thread_request.task3a_request.stats_number =
      p_ctrl_frm->stats_number_af;
    r_thread_request.task3a_request.p_af_request = &(p_ctrl_frm->r_af_calc);
    r_thread_request.task3a_result.p_af_result = &(p_ctrl_frm->r_af_result);

    NSCam::CTM::CentralTaskMgr::asyncPost(
      mSerialQ, [=](){
            HAL_LLSD2_IF(m_debug_log, "Post AF Start :: Req(%#lx) Stt(%#lx)",
                  p_ctrl_frm->request_id, stats_number);

            onAFStart(r_thread_request);
            HAL_LLSD2_IF(m_debug_log, "Post AF Run :: AF Start Done");

            m_hal3a->DoCalculationAF(p_ctrl_frm->r_af_calc);
            HAL_LLSD2_IF(m_debug_log, "Post AF Run :: AF Calc Done");

            m_hal3a->GetResultAF(p_ctrl_frm->r_af_result);
            HAL_LLSD2_IF(m_debug_log, "Post AF Run :: AF Finish Done");

            doNotifyCb(IHal3ACb::eID_NOTIFY_AF_FINISH,
                (intptr_t)(&r_thread_request), 0, 0);
    });

    /**************************************
     *       Data Control in the End
     **************************************/
    HAL_LLSD1("AFO done, id(#%#lx/%d), stt_id(#%#lx/%d)",
        p_ctrl_frm->request_id, (int32_t)p_ctrl_frm->request_id,
        stats_number, (int32_t)stats_number);
    AAA_TRACE_END_D;
  }
  return 0;
}

int32_t Hal3ANode::trigger2ACalculation(const mtk_hal3a_stt_info& stt_info,
                                        const uint64_t ALGO_CYCLE) {
  std::lock_guard<std::mutex> autoLock_L1(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }
  {
    uint64_t stats_number = stt_info.flag.request_id;

    /**************************************
     *   Acquire control frame info
     **************************************/
    // find the latest frame info with status_2a available
    auto p_ctrl_frm = m_frameinfomgr[stats_number + (ALGO_CYCLE << 32)];

    CAM_ULOGM_ASSERT(p_ctrl_frm,
      "[%s][idx(%u)] No frame info with prefix:(%lx)",
      __FUNCTION__, m_sensor_index, (stats_number >> 32) + ALGO_CYCLE);

    if (__builtin_expect(p_ctrl_frm->r_3a_param.is_initial_request, 0)) {
      if (m_3a_listener && (!m_enable_cycle4 ||
         ((p_ctrl_frm->request_id >> 32) != FIRST_REAL_REQ_PREFIX)))
        returnSttBuffer(stats_number, Mtk3ASttTypeId::kAAO |
                                      Mtk3ASttTypeId::kCamsv |
                                      Mtk3ASttTypeId::kCustomAAO |
                                      Mtk3ASttTypeId::kMraw |
                                      Mtk3ASttTypeId::kAi3aO);
      HAL_LLSD0("Initial request %lx should not be calculated",
                 p_ctrl_frm->request_id);
      return 0;
    }

    uint32_t due_state =
             p_ctrl_frm->due_checker.fetch_add(1, std::memory_order_relaxed);
    if (due_state != 0 && !p_ctrl_frm->start_calculation) {
      if (m_3a_listener && (!m_enable_cycle4 ||
         ((p_ctrl_frm->request_id >> 32) != FIRST_REAL_REQ_PREFIX)))
        returnSttBuffer(stats_number, Mtk3ASttTypeId::kAAO |
                                      Mtk3ASttTypeId::kCamsv |
                                      Mtk3ASttTypeId::kCustomAAO |
                                      Mtk3ASttTypeId::kMraw |
                                      Mtk3ASttTypeId::kAi3aO);

      HAL_LLSD1("This frame had been Due. reqeustID: %lx",
                p_ctrl_frm->request_id);
      return 0;
    }
    p_ctrl_frm->start_calculation = true;

    shared_ptr<mtk_3a_frame_info> p_stt_frm = m_frameinfomgr[stats_number];
    CAM_ULOGM_ASSERT(p_stt_frm,
      "[%s][idx(%u)] No frame info with prefix:(%lx)",
      __FUNCTION__, m_sensor_index, stats_number >> 32);

    AAA_TRACE_D("SttBuffer_AAO(#%d)", (uint32_t)stats_number);
    /**************************************
     *   Prepare frame info
     **************************************/

    /* Currently, we pass stt info exclude afo by stage aao, stt info such
        as aao,camsv,etc...*/
    // p_ctrl_frm->stt_info = stt_info;
    p_ctrl_frm->stats_number_3a = stats_number;

    /**************************************
     *   Post Calculation request to Hal3A
     **************************************/
    // post request to 3A/AF thread
    mtk_thread_request r_thread_request = {};
    r_thread_request.sp_ctrl_frm = p_ctrl_frm;
    r_thread_request.sp_stt_frm = p_stt_frm;
    r_thread_request.task3a_request.request_id = p_ctrl_frm->request_id;
    r_thread_request.task3a_request.p_3a_param = &(p_ctrl_frm->r_3a_param);

    r_thread_request.task3a_request.stats_number =
      p_ctrl_frm->stats_number_3a;
    r_thread_request.task3a_request.p_3a_request = &(p_ctrl_frm->r_3a_calc);
    r_thread_request.task3a_result.p_3a_key_result =
                                            &(p_ctrl_frm->r_3a_key_result);
    m_thread_3a.postRequest(r_thread_request);

    /**************************************
     *       Data Control in the End
     **************************************/

    // Print Log
    if (m_debug_log & HAL3ACTRL_LOG_FRAMEINFO) {
      string camsv_debug_log = "";
      char camsv_temp_log[200] = {};
      for (int32_t i = 0; i < MAX_VC_INFO_CNT; i++) {
        int32_t camsv_debug_length =
            snprintf(camsv_temp_log, sizeof(camsv_temp_log), "%p ",
                      stt_info.multi_camsv[i].buf);
        if (camsv_debug_length < 0)
          HAL_LLSW1("snprintf error(%s)", strerror(errno));
        camsv_debug_log += string(camsv_temp_log);
      }
      string mraw_debug_log = "";
      char mraw_temp_log[200] = {};
      for (int32_t i = 0; i < MAX_VC_INFO_CNT; i++) {
        int32_t mraw_debug_length =
            snprintf(mraw_temp_log, sizeof(mraw_temp_log), "%p ",
                      stt_info.multi_mraw[i].buf);
        if (mraw_debug_length < 0)
          HAL_LLSW1("snprintf error(%s)", strerror(errno));
        mraw_debug_log += string(mraw_temp_log);
      }
      HAL_LLSD1("camsv:%s mraw:%s", camsv_debug_log.c_str(),
                mraw_debug_log.c_str());
    }

    HAL_LLSD1("AAO done, id(#%#lx/%d), stt_id(#%#lx/%d)",
        p_ctrl_frm->request_id, (int32_t)p_ctrl_frm->request_id,
        stats_number, (int32_t)stats_number);

    bool is_rgbw_dual = false;
    if (p_ctrl_frm->r_3a_param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL)
      is_rgbw_dual = true;
    pushSttQueue(stats_number, stt_info.aao.buf, is_rgbw_dual);

    AAA_TRACE_END_D;
  }
  return 0;
}

void Hal3ANode::NotifyFlashPolicy(uint64_t stt_id) {
  if (m_flash_operation.stt_frame == stt_id) {
    if (m_flash_operation.mode == STROBE_FLASH_OFF) {
      HAL_LLSI1("STROBE_FLASH_OFF, stt id(%#lx)", stt_id);
    } else {
      HAL_LLSI1("STROBE_FLASH_ON, stt id(%#lx)", stt_id);
    }
    controlFlashOnOff(m_flash_operation.mode,
                      m_flash_operation.type,
                      m_flash_operation.setting);
    if (!memset(&m_flash_operation, 0, sizeof(FlashOperation)))
      HAL_LLSE1("memset error");
  }
  if (m_flash_policy.m_cap_start_request_id == stt_id) {
    HAL_LLSI1("STROBE_FLASH_OFF, stt id(%#lx)", stt_id);
    controlFlashOnOff(STROBE_FLASH_OFF);
  }
}

int32_t Hal3ANode::getResult(uint64_t request_id,
                             mtk_hal3a_metaset* p_hal3a_metaset) {
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
      "3AHAL getResult", 10000, 10000, "Hal3Av3");

  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }

  shared_ptr<mtk_3a_frame_info> p_frame_info = m_frameinfomgr[request_id];
  CAM_ULOGM_ASSERT(p_frame_info, "Lost frameInfo with reqID: %lx", request_id);

  mtk_hal3a_metaset& board_metaset =
        IHalBlackboard::getInstance(m_sensor_index)->getBoardMeta(request_id);

  if (p_frame_info->is_hqc) {
    /* The high-quality capture flow is for pure raw, and the
    * pure raw transfer to process raw with pass2 module.
    *
    * The frame of capture start prepare pass1 and sensor setting.
    * The frame of capture end prepare pass2 setting.
    * We integrate the result of capture start and capture end.
    */
    HAL_LLSD1("is HQ Capture, (#%#lx/#%d)", request_id, (int32_t)request_id);
    if (sem_wait(&p_frame_info->sem_3a_done))
      HAL_LLSE1("sem_wait failed!");
  }
  // Lock frame info
  std::lock_guard<std::mutex> autoLock(p_frame_info->mutex_Lock);

  // Please make sure all member in mtk_3a_result is updated
  // because we didn't initailize the buffer.
  mtk_3a_result& r_3a_result = m_frameinfomgr.get3AResultBuffer();
  m_hal3a->GetResultByEnQId(request_id, r_3a_result,
                            p_frame_info->r_3a_param.get_exif,
                            p_frame_info->is_hqc);
  m_frameinfomgr.updateLatestFinished(r_3a_result);

  // convert the result of target frame to metaset.
  m_meta_helper.convertToMetaset(request_id,
      *p_frame_info, r_3a_result, p_frame_info->is_hqc, &(board_metaset));

  m_meta_helper.removePartialMetasetAppTag(request_id,
      p_frame_info->r_3a_param.convert_partial_result_option,
      board_metaset.appMeta);

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom) {
    mtk_3a_result_custom r_3a_result_custom ={};
    collectCustomResult(r_3a_result, r_3a_result_custom);
    m_hal3a_custom->getResult(request_id, r_3a_result_custom, &(board_metaset));
  }
#endif

  *p_hal3a_metaset = board_metaset;

  HAL_LLSD1("(#%#lx) target(#%#lx) MetaCount(%d/%d) @AEMGR=exp(%lu) ",
      request_id, p_frame_info->request_id,
      p_hal3a_metaset->appMeta.count(),
      p_hal3a_metaset->halMeta.count(),
      r_3a_result.ae_result.ae_exp_table.table[AE_EXP_MODE_NE_T].exposure_ns);

  /**************************************
   *          NDD
   **************************************/

  // dump statisit data and result
  {
    AAA_TRACE_D("dumpResult");
    bool is_rgbw_dual = false;
    if (p_frame_info->r_3a_param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL)
      is_rgbw_dual = true;
    dumpResult(request_id,
              p_hal3a_metaset->halMeta,
              r_3a_result,
              is_rgbw_dual);
    dumpSttQueue(r_3a_result.stt_id,
                r_3a_result.awb_result.awb_stt_num,
                p_hal3a_metaset->halMeta,
                is_rgbw_dual);
    HAL_LLSD2_IF(m_debug_log, "dump data : req(#%#lx) setting_id(#%#lx), "
        "stt_id(#%#lx)", request_id, r_3a_result.request_id,
        r_3a_result.stt_id);
    AAA_TRACE_END_D;
  }
  // dump AE exposure and gain table for CAT
  if (m_auto_test_enable) {
    char ae_table_log[512] = "";
    int32_t table_log_size = sizeof(ae_table_log);
    ae_exposure_setting_table& ae_exp_table =
                r_3a_result.ae_result.ae_exp_table;
    bool is_initial_request = p_frame_info->r_3a_param.is_initial_request;
    uint32_t u4RequestNum = r_3a_result.ae_result.u4RequestNum;
    bool dummy = board_metaset.dummy;
    bool bIsDummyRequest = r_3a_result.ae_result.bIsDummyRequest;
    bool skip_exposure_setting = board_metaset.skip_exposure_setting;

    getAETableLog(&ae_exp_table, sizeof(ae_exposure_setting_table),
                  ae_table_log, table_log_size);
    CAT_LOGD("[%s] [CAT][3AHAL_SETTING] sensor_index:%d req_id:%d "
             "result_req_id:%d sync2aSetting_req_id:%d "
             "initial_req:%d dummy:%d skip_exp:%d ae_dummy:%d %s",
             __FUNCTION__, m_sensor_index, (int32_t)request_id, u4RequestNum,
             m_sync2aSetting_request_id, is_initial_request, dummy,
             skip_exposure_setting, bIsDummyRequest, ae_table_log);
  }

  return 0;
}

void Hal3ANode::preparePolicyInfo(
    const shared_ptr<mtk_3a_frame_info>& sp_ctrl_frm) {
  if (!sp_ctrl_frm->is_comm_data_updated_in_stt_stage) {
    uint64_t stt_id = (sp_ctrl_frm->stats_number_3a != 0xffffffffffffffff) ?
                      (sp_ctrl_frm->stats_number_3a) :
                      (sp_ctrl_frm->stats_number_af);
    // Prepare policy input
    auto is_cap = m_hal3a_policy.CheckPolicyCapture(sp_ctrl_frm->r_3a_param);
    m_policy_ext_in = {
      m_is_vcm_support,
      m_flash_hw_support,
      m_sub_flash_enable,
      is_cap,
      m_sensor_info.sensor_static_info.orientation};

    const mtk_3a_result& latest_3a_result = m_frameinfomgr.getLatestFinished();
    // Get policy output
    m_flash_policy_output = m_flash_policy.GetPolicy(
        sp_ctrl_frm->r_3a_param, latest_3a_result, m_policy_ext_in);
    sp_ctrl_frm->hal3a_policy = m_hal3a_policy.GetPolicy(
        sp_ctrl_frm->r_3a_param, m_flash_policy_output);

    /**************************************
     *          Handle Param
     **************************************/
    m_flash_policy.handleParam(sp_ctrl_frm->r_3a_param, latest_3a_result,
                               m_flash_policy_output);
    m_hal3a_policy.HandleParam(sp_ctrl_frm->hal3a_policy,
                   sp_ctrl_frm->request_id, stt_id, sp_ctrl_frm->r_3a_param);
  }
}

void Hal3ANode::prepareDataOnParamStage(
    bool is_stt_aa,
    const shared_ptr<mtk_3a_frame_info>& frm_info) const {
  if (is_stt_aa) {
    std::lock_guard<std::mutex> autoLock(m_fd_handle.lock);
    frm_info->r_3a_param.is_fd_ready = m_fd_handle.info.is_aa_can_take;
    frm_info->r_3a_param.faces = m_fd_handle.info.faces;
    frm_info->r_3a_param.face_num = m_fd_handle.info.num;
    m_fd_handle.info.is_aa_can_take = false;
    // Check sensor mode
    if (m_fd_handle.sensor_mode !=
                      frm_info->r_3a_param.fast_switch_param.sensor_mode) {
      NSCam::FDUtil::convertResultToTargetMode(&frm_info->r_3a_param.faces,
        m_sensor_index, frm_info->r_3a_param.fast_switch_param.sensor_mode);
      HAL_LLSW1("Unexpected sensor mode, real(%d)/expected(%d), "
                "convert by FDUtil", m_fd_handle.sensor_mode,
                frm_info->r_3a_param.fast_switch_param.sensor_mode);
    }
  } else {
    std::lock_guard<std::mutex> autoLock(m_fd_handle.lock);
    frm_info->r_3a_param.is_fd_ready = m_fd_handle.info.is_af_can_take;
    frm_info->r_3a_param.faces = m_fd_handle.info.faces;
    frm_info->r_3a_param.face_num = m_fd_handle.info.num;
    m_fd_handle.info.is_af_can_take = false;
    // Check sensor mode
    if (m_fd_handle.sensor_mode !=
                      frm_info->r_3a_param.fast_switch_param.sensor_mode) {
      NSCam::FDUtil::convertResultToTargetMode(&frm_info->r_3a_param.faces,
        m_sensor_index, frm_info->r_3a_param.fast_switch_param.sensor_mode);
      HAL_LLSW1("Unexpected sensor mode, real(%d)/expected(%d), "
                "convert by FDUtil", m_fd_handle.sensor_mode,
                frm_info->r_3a_param.fast_switch_param.sensor_mode);
    }
  }

  // skip ae calc
  frm_info->r_3a_param.skip_ae_calc =
            frm_info->flash_ctrl_policy.ae_skip_by_pre_flash;

  // Get sensor related info
  {
    AAA_TRACE_D("kGetGyroData");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetGyroData,
                                   (intptr_t)(&frm_info->r_3a_param.gyro_valid),
                                   (intptr_t)(&frm_info->r_3a_param.gyro_data),
                                   0, 0);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("kGetAcceData");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetAcceData,
                                   (intptr_t)(&frm_info->r_3a_param.acce_valid),
                                   (intptr_t)(&frm_info->r_3a_param.acce_data),
                                   0, 0);
    AAA_TRACE_END_D;
  }
  {
    /*
    // no need perframe update light sensor data for current usage
    // could open up if customer requests perframe update
    CAM_TRACE_NAME("kGetLightData");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetLightData,
                                   (intptr_t)(&frm_info->r_3a_param.light_valid),
                                   (intptr_t)(&frm_info->r_3a_param.light_data),
                                   0, 0);
   */
  }
  {
    AAA_TRACE_D("kOisOnOff");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kOisOnOff,
                       (intptr_t)(&frm_info->r_3a_param.lens_ois_mode),
                       0, 0, 0);
    AAA_TRACE_END_D;
  }
  if (is_stt_aa) {
    AAA_TRACE_D("kGetFlashInfo");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetFlashInfo,
                                   (intptr_t)(&frm_info->r_3a_param.flash_info),
                                   0, 0, 0);
    AAA_TRACE_END_D;
    {
      AAA_TRACE_D("kGetAlsDataAll");
      m_peripheral_ctrl->NotifyEvent(
          IPeripheralController::kGetALSDataAll,
          (intptr_t)(&frm_info->r_3a_param.als_all_valid[0]),
          (intptr_t)(&frm_info->r_3a_param.als_data_all[0]),
          (intptr_t)(&frm_info->r_3a_param.als_all_valid[1]),
          (intptr_t)(&frm_info->r_3a_param.als_data_all[1]));
      AAA_TRACE_END_D;
    }
    {
      AAA_TRACE_D("kGetFlickerData");
      m_peripheral_ctrl->NotifyEvent(
          IPeripheralController::kGetFlickerData,
          (intptr_t)(&frm_info->r_3a_param.flicker_valid[0]),
          (intptr_t)(&frm_info->r_3a_param.flicker_data[0]),
          (intptr_t)(&frm_info->r_3a_param.flicker_valid[1]),
          (intptr_t)(&frm_info->r_3a_param.flicker_data[1]));
      AAA_TRACE_END_D;
    }
    {
      AAA_TRACE_D("kGetColorData");
      m_peripheral_ctrl->NotifyEvent(
          IPeripheralController::kGetColorData,
          (intptr_t)(&frm_info->r_3a_param.color_valid[0]),
          (intptr_t)(&frm_info->r_3a_param.color_data[0]),
          (intptr_t)(&frm_info->r_3a_param.color_valid[1]),
          (intptr_t)(&frm_info->r_3a_param.color_data[1]));
      AAA_TRACE_END_D;
    }
    frm_info->r_3a_param.flash_type = frm_info->flash_ctrl_policy.flash_type;
    frm_info->r_3a_param.stt_id = frm_info->stats_number_3a;
    m_ori_provider->getOrientation(frm_info->r_3a_param.img_orientation);
    if (frm_info->hal3a_policy.task_capture_action ==
        MtkTaskAction::kActStartCapture) {
      frm_info->r_3a_param.capture_scenario = Mtk3AScenario::kCaptureP1;
    }
  }
  // Get EIS crop
  NSCam::Feature::EISCache* pEISCache = NSCam::Feature::EISCache::getInstance();
  if (pEISCache) {
    frm_info->r_3a_param.eis_crop = pEISCache->getEISCrop();
  }
  // Append extra request
  if (!frm_info->is_comm_data_updated_in_stt_stage) {
    frm_info->r_3a_param.inflight_capture = 0;
    frm_info->r_3a_param.ot_info = {};
    frm_info->r_3a_param.gf_info = {};
    //
    std::lock_guard<std::mutex> autoLock(m_plugin.lock);
    if (m_plugin.inflight_cap.IsValid()) {
      frm_info->r_3a_param.inflight_capture = 1;
    }
    if (m_plugin.ot_info.IsValid()) {
      frm_info->r_3a_param.ot_info.is_valid = true;
      frm_info->r_3a_param.ot_info.data = m_plugin.ot_info.data;
    }
    if (m_plugin.gf_info.IsValid()) {
      frm_info->r_3a_param.gf_info.is_valid = true;
      frm_info->r_3a_param.gf_info.data = m_plugin.gf_info.data;
    }
  }
}

void Hal3ANode::prepareDataOnCalcStage(
    bool is_stt_aa,
    const shared_ptr<mtk_3a_frame_info>& p_ctrl_frm,
    const shared_ptr<mtk_3a_frame_info>& p_stt_frm) {
  uint64_t stt_index = is_stt_aa? p_ctrl_frm->stats_number_3a :
                                  p_ctrl_frm->stats_number_af;
  stt_index += 0x300000000;
  if (m_enable_cycle4) {
    stt_index += 0x100000000;
  }

  const auto& slot = IHalBlackboard::getInstance(m_sensor_index)->
                                     readBoard(stt_index);
  const mtk_hal3a_stt_info& AAO_info =
      *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.AAOgroup.data());
  const mtk_hal3a_stt_info& AFO_info =
      *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.AFOgroup.data());
  const mtk_hal3a_stt_info& CustomAAO_info =
    *reinterpret_cast<const mtk_hal3a_stt_info*>(slot.CustomAAOgroup.data());
  HAL_LLSD1("Read From Blackboard (#%#lx/#%d) 2A(%d)/AF(%d), AAO_info(#%#lx) "
            "AFO_info(#%#lx) CustomAAO_info(#%#lx)", p_ctrl_frm->request_id,
            (int32_t)p_ctrl_frm->request_id, is_stt_aa, !is_stt_aa,
            AAO_info.flag.request_id, AFO_info.flag.request_id,
            CustomAAO_info.flag.request_id);

  v1_0::mtk_buf_info buf_info = {};
  if (p_stt_frm) {
      if ((int32_t)p_stt_frm->stats_number_3a != -1)
        buf_info.flash_state = p_stt_frm->flash_ctrl_policy.stt_flash_state;
  }

  auto& r_3a_calc = p_ctrl_frm->r_3a_calc;
  auto& r_af_calc = p_ctrl_frm->r_af_calc;

  if (is_stt_aa) {
    buf_info.crop_rect_x = AAO_info.ai3ao.crop_rect_x;
    buf_info.crop_rect_y = AAO_info.ai3ao.crop_rect_y;
    buf_info.crop_rect_width = AAO_info.ai3ao.crop_rect_width;
    buf_info.crop_rect_height = AAO_info.ai3ao.crop_rect_height;
    buf_info.is_reliable = AAO_info.is_reliable;
    //
    buf_info.driver_frame_id = p_ctrl_frm->stats_number_3a;
    buf_info.sof_timestamp = AAO_info.sof_timestamp;
    r_3a_calc.stt_buf.buf = AAO_info.aao.buf;
    r_3a_calc.stt_buf.fd = AAO_info.aao.fd;
    r_3a_calc.ai3ao_buf.buf = AAO_info.ai3ao.buf;
    r_3a_calc.ai3ao_buf.fd = AAO_info.ai3ao.fd;
    if (!::memcpy(&(r_3a_calc.multi_camsv_buf), &(AAO_info.multi_camsv),
             sizeof((AAO_info.multi_camsv))))
      HAL_LLSE1("memcpy error");
    if (!::memcpy(&(r_3a_calc.multi_mraw_buf), &(AAO_info.multi_mraw),
             sizeof((AAO_info.multi_mraw))))
      HAL_LLSE1("memcpy error");
    r_3a_calc.custom_aao.buf = CustomAAO_info.custom_aao.buf;
    r_3a_calc.custom_aao.buf_size = CustomAAO_info.custom_aao.buf_size;
    r_3a_calc.buf_info = buf_info;
    r_3a_calc.previous_flash_type =
        p_ctrl_frm->flash_ctrl_policy.previous_flash_type;
    r_3a_calc.flash_type = p_ctrl_frm->flash_ctrl_policy.flash_type;
    r_3a_calc.flash_status = p_ctrl_frm->flash_ctrl_policy.flash_status;
    r_3a_calc.flash_3a_action = p_ctrl_frm->flash_ctrl_policy.flash_3a_action;
    // stt fov result for ltm mgr
    if (p_stt_frm) {
      p_ctrl_frm->r_3a_param.stt_sync3a_control_info =
                            p_stt_frm->r_3a_param.r_sync3a_control_info;
      p_ctrl_frm->r_3a_param.stt_ae_manualarea_roi =
                            p_stt_frm->r_3a_param.ae_manualarea_roi;
      p_ctrl_frm->r_3a_param.stt_prv_crop_region =
                            p_stt_frm->r_3a_param.prv_crop_region;
    }
  } else {  // is_stt_af
    buf_info.crop_rect_x = AFO_info.ai3ao.crop_rect_x;
    buf_info.crop_rect_y = AFO_info.ai3ao.crop_rect_y;
    buf_info.crop_rect_width = AFO_info.ai3ao.crop_rect_width;
    buf_info.crop_rect_height = AFO_info.ai3ao.crop_rect_height;
    buf_info.is_reliable = AFO_info.is_reliable;
    //
    buf_info.driver_frame_id = p_ctrl_frm->stats_number_af;
    buf_info.sof_timestamp = AFO_info.sof_timestamp;
    r_af_calc.afo_buf.buf = AFO_info.afo.buf;
    r_af_calc.afo_buf.fd = AFO_info.afo.fd;
    r_af_calc.custom_aao.buf = CustomAAO_info.custom_aao.buf;
    r_af_calc.custom_aao.buf_size = CustomAAO_info.custom_aao.buf_size;
    r_af_calc.buf_info = buf_info;
    // AF cannot get current flash status, so use the latest
    const shared_ptr<mtk_3a_frame_info>& sp_previous_frm =
                          m_frameinfomgr.getPreviousFrame();
    if (sp_previous_frm != nullptr) {
      r_af_calc.flash_type = sp_previous_frm->flash_ctrl_policy.flash_type;
      r_af_calc.flash_status = sp_previous_frm->flash_ctrl_policy.flash_status;
      r_af_calc.flash_3a_action =
                sp_previous_frm->flash_ctrl_policy.flash_3a_action;
    } else {
      HAL_LLSW1("No previous frame based on %lx", p_ctrl_frm->request_id);
    }
    {
      std::lock_guard<std::mutex> autoLock(m_sensor_info.sensor_info_lock);
      r_af_calc.sensor_perframe_dynamic_info =
        m_sensor_info.sensor_perframe_dynamic_info;
    }
  }
  // high quality capture
  if (is_stt_aa) {
    p_ctrl_frm->is_hqc |=
        (p_ctrl_frm->hal3a_policy.capture_type == Mtk3ACapture::kHqcCapture);
  }
  //
  // ndd data
  mtk_hal3a_metaset& board_metaset =
              (*IHalBlackboard::getInstance(m_sensor_index))
                                .getBoardMeta(p_ctrl_frm->request_id);
  {
    INdd* ndd = INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      // update input
      NddData ndd_data;
      eCategory category;
      ndd->query_ndd_info(board_metaset.halMeta, category,
                          ndd_data);
      if (is_stt_aa) {
        r_3a_calc.ndd_data = ndd_data;
        r_3a_calc.ndd_category = category;
      } else {  // is_stt_af
        r_af_calc.ndd_data = ndd_data;
        r_af_calc.ndd_category = category;
      }
    }
  }
}

void Hal3ANode::on3AStart(mtk_thread_request& thread_request) {
  const shared_ptr<mtk_3a_frame_info>& sp_ctrl_frm = thread_request.sp_ctrl_frm;
  const shared_ptr<mtk_3a_frame_info>& sp_stt_frm = thread_request.sp_stt_frm;
  std::lock_guard<std::mutex> autoLock(sp_ctrl_frm->mutex_Lock);

  m_hal3a_guard->initTimerRecord(kStart3A,
              sp_ctrl_frm->request_id, sp_ctrl_frm->critical_frame);

  // Only setParam is necessary while Capture end
  if (sp_ctrl_frm->r_3a_param.capture_scenario == Mtk3AScenario::kCaptureP2) {
    prepareDataOnCalcStage(true, sp_ctrl_frm, sp_stt_frm);
    m_hal3a->SetParam(sp_ctrl_frm->r_3a_param);
    return;
  }

  /**************************************
   *          Policy Control
   **************************************/
  preparePolicyInfo(sp_ctrl_frm);
  /**************************************
   *      Cross Frame Policy Control
   **************************************/
  FlashCtrlPolicyOutput flash_ctrl_policy = {};
  // Run cross-frame policy behavior
  shared_ptr<mtk_3a_frame_info> previous_frame =
             m_frameinfomgr.getPreviousFrame();
  if (!previous_frame) previous_frame = sp_stt_frm;
  CAM_ULOGM_ASSERT(previous_frame, "Lost previous "
        "frameInfo of current request (%lx)", sp_ctrl_frm->request_id);

  const mtk_sync3a_control_info& info =
      sp_ctrl_frm->r_3a_param.r_sync3a_control_info;
  // Set flash activity. (Master:1, Slave:0)
  if (m_sensor_index == info.viewing_idx) {
    m_peripheral_ctrl->NotifyEvent(
            IPeripheralController::kSetFlashActivity, 1, 0, 0, 0);
    m_flash_policy.SetMaster();
    for (const uint32_t& idx : info.v_slave_idx_in_all_sensor) {
      IPeripheralController::
          GetInstance(idx)->NotifyEvent(
              IPeripheralController::kSetFlashActivity, 0, 0, 0, 0);
    }
  }

  m_flash_policy.RunPolicyPhaseBegin(&flash_ctrl_policy, sp_ctrl_frm,
    sp_stt_frm, previous_frame, m_flash_policy_output);
  // Update ctrl policy to frame info
  {
    std::lock_guard<std::mutex> autoLock(sp_ctrl_frm->policy_lock);
    sp_ctrl_frm->flash_ctrl_policy = flash_ctrl_policy;
  }
  sp_ctrl_frm->r_3a_param.flash_stage = flash_ctrl_policy.flash_stage;

  /**************************************
   *          Flash Control
   **************************************/
  m_masterIdIsChange = sp_ctrl_frm->r_3a_param.r_sync3a_control_info.master_idx\
                       == m_last_master_id ? 0 : 1;

  auto& op = flash_ctrl_policy.flash_operation;
  if (m_masterIdIsChange &&
      m_flash_policy.GetCurrentStage() != kTorchFlashStage) {
    HAL_LLSI1("turn off flash while master_id is changed");
    m_flash_policy.SetStage(kNoFlashStage);
    controlFlashOnOff(STROBE_FLASH_OFF);
  } else if (op.stt_driven &&
      flash_ctrl_policy.is_flash_operation_valid) {
      if (!memcpy(&m_flash_operation, &op, sizeof(FlashOperation)))
        HAL_LLSE1("memcpy error");
  } else if (op.stt_frame == sp_ctrl_frm->stats_number_3a &&
             flash_ctrl_policy.is_flash_operation_valid) {
    controlFlashOnOff(op.mode, op.type, op.setting);
  }
  m_last_master_id = sp_ctrl_frm->r_3a_param.r_sync3a_control_info.master_idx;
  sp_ctrl_frm->avoid_enq.store(flash_ctrl_policy.partial_flash,
                               std::memory_order_relaxed);
  /**************************************
   *      Prepare Param Stage Data
   **************************************/
  prepareDataOnParamStage(true /*is_stt_aa*/, sp_ctrl_frm);
  /**************************************
   *   Prepare Calculation Stage Data
   **************************************/
  prepareDataOnCalcStage(true /*is_stt_aa*/, sp_ctrl_frm, sp_stt_frm);
  /**************************************
   *   Get Sensor Dynamic Info
   **************************************/
  mtk_3a_request& request = sp_ctrl_frm->r_3a_calc;
  // Get sensor dynamic info
  {
    AAA_TRACE_D("kGetTofInfo");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetTofInfo,
                                   (intptr_t)(&request.tof_info), 0, 0, 0);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("kGetFocusInfo");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetFocusInfo,
                                   (intptr_t)(&request.focus_info),
                                   (intptr_t)(&request.ozoom_info), 0, 0);
    AAA_TRACE_END_D;
  }
  if (m_is_ai_shutter_v1_en) {
    m_me_util.AcquireMeData(request.me_result);
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetGyroMEBuf,
                                   (intptr_t)(&request.gyromv_result), 0, 0, 0);
  }
  {
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetOisMv,
                                   (intptr_t)(&request.oismv_result), 0, 0, 0);
  }
  /**************************************
   *   Set 3A Params
   **************************************/
  m_hal3a->SetParam(sp_ctrl_frm->r_3a_param);
  /**************************************
   *   Check if algo request HQC
   **************************************/
  if (sp_ctrl_frm->r_3a_param.capture_intent ==
      MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) {
    bool is_hqc_by_algo = m_hal3a->IsNeedHighQualityCapture();
    if ((!sp_ctrl_frm->is_hqc) && (!sp_ctrl_frm->r_3a_param.is_seamless_cap) &&
        is_hqc_by_algo) {
      sp_ctrl_frm->is_hqc = true;
      HAL_LLSD1("algo request HQC!");
    }
  }
  /**************************************
   *   Post Calculation request to Hal3A
   **************************************/
  sp_ctrl_frm->is_comm_data_updated_in_stt_stage = true;
  sp_ctrl_frm->r_3a_calc.is_hqc = sp_ctrl_frm->is_hqc;
  sp_ctrl_frm->r_3a_calc.is_critical_frame = sp_ctrl_frm->critical_frame;

  // Mark that we should trigger capture end calculation while
  // we get AAO of current request in the blackboard.
  if (sp_ctrl_frm->is_hqc) {
    uint64_t slot_index = sp_ctrl_frm->request_id +
                          ((ALGO_CYCLE3 + !!m_enable_cycle4)<< 32);
    auto& slot = (*IHalBlackboard::getInstance(m_sensor_index))[slot_index];
    HAL_LLSD1("HQC request ID: %lx", sp_ctrl_frm->request_id);
    slot.dependency_prefix.HQC_prefix = sp_ctrl_frm->request_id >> 32;
  }
}

void Hal3ANode::onAFStart(const mtk_thread_request& thread_request) {
  const mtk_task3a_request& task_request = thread_request.task3a_request;
  const shared_ptr<mtk_3a_frame_info> sp_ctrl_frm = thread_request.sp_ctrl_frm;
  const shared_ptr<mtk_3a_frame_info> sp_stt_frm = thread_request.sp_stt_frm;

  std::lock_guard<std::mutex> autoLock(sp_ctrl_frm->mutex_Lock);
  /**************************************
   *      Prepare Policy Info
   **************************************/
  preparePolicyInfo(sp_ctrl_frm);
  /**************************************
   *      Prepare Param Stage Data
   **************************************/
  prepareDataOnParamStage(false /*is_stt_aa*/, sp_ctrl_frm);
  /**************************************
   *   Prepare Calculation Stage Data
   **************************************/
  prepareDataOnCalcStage(false /*is_stt_aa*/, sp_ctrl_frm, sp_stt_frm);
  /**************************************
   *   Get Sensor Dynamic Info
   **************************************/
  mtk_af_request& request = sp_ctrl_frm->r_af_calc;
  // Get sensor dynamic info
  {
    AAA_TRACE_D("kGetTofInfo");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetTofInfo,
                                   (intptr_t)(&request.tof_info), 0, 0, 0);
    AAA_TRACE_END_D;
  }
  {
    AAA_TRACE_D("kGetFocusInfo");
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetFocusInfo,
                                   (intptr_t)(&request.focus_info),
                                   (intptr_t)(&request.ozoom_info), 0, 0);
    AAA_TRACE_END_D;
  }
  /**************************************
   *   Post Calculation request to Hal3A
   **************************************/
  sp_ctrl_frm->is_comm_data_updated_in_stt_stage = true;

  /**************************************
   *   Set AF Params
   **************************************/
  m_hal3a->SetParamAF(*task_request.p_3a_param);
}

int32_t Hal3ANode::setSttBuffer(const mtk_hal3a_stt_info& stt_info) {
  if (stt_info.flag.stt_active_items == Mtk3ASttTypeId::kCustomAAO) {
    HAL_LLSD1("Customize flow");
    /*************************Example******************************
    mtk_hal3a_stt_info local_stt_info = stt_info;
    /// Parse static buffer
    shared_ptr<mtk_3a_frame_info> p_stt_frm =
                        m_frameinfomgr->getFrameInfo(stats_number);
    mtk_custom_calculation_data custom_calc_data = {};
    if (p_stt_frm)
      custom_calc_data.setting_id = p_stt_frm->setting_id;
    custom_calc_data.custom_stats_buf = local_stt_info.custom_stats_buf;
    m_hal3a->PrepareCalcData(custom_calc_data);
    /// 3a Calculation
    local_stt_info.flag.stt_active_items = Mtk3ASttTypeId::kAAO;
    setSttBufferCore(local_stt_info);
    local_stt_info.flag.stt_active_items = Mtk3ASttTypeId::kAFO;
    setSttBufferCore(local_stt_info);
    ***************************************************************/
  }
  return 0;
}

void Hal3ANode::SyncAF(const mtk_task3a_request& task3a_request) {
  uint32_t request_number = (task3a_request.request_id & 0xFFFFFFFF);

  AAA_TRACE_DEC("SyncAF sen/req(%d/%d)",  m_sensor_index, request_number);
  if (request_number != 0) {
    m_Sync3AFlowCtrl->SyncAF(m_sensor_index,
        task3a_request.p_3a_param->r_sync3a_control_info, request_number);
  }
  AAA_TRACE_END_DEC;
  return;
}

void Hal3ANode::Sync2A(const mtk_task3a_request& task3a_request) {
  uint32_t request_number = (task3a_request.request_id & 0xFFFFFFFF);

  AAA_TRACE_DEC("Sync2A sen/req(%d/%d)",  m_sensor_index, request_number);
  if (request_number != 0) {
    m_Sync3AFlowCtrl->Sync2A(m_sensor_index,
        task3a_request.p_3a_param->r_sync3a_control_info, request_number);
  }
  AAA_TRACE_END_DEC;
  mtk_3a_result r_3a_result = {};
  AAA_TRACE_DEC("Sync2A GetResultForceUpdate");
  m_hal3a->GetResultForceUpdate(task3a_request.request_id,
                                r_3a_result, true, true);
  AAA_TRACE_END_DEC;
  return;
}

void Hal3ANode::on3AFinish(mtk_thread_request& thread_request) {
  mtk_task3a_request& task_request = thread_request.task3a_request;
  const shared_ptr<mtk_3a_frame_info>& sp_ctrl_frm = thread_request.sp_ctrl_frm;
  uint64_t request_id = task_request.request_id;

  std::lock_guard<std::mutex> autoLock(sp_ctrl_frm->mutex_Lock);
  int32_t act = k3AResult;
  if (!m_enable_cycle4 || ((request_id >> 32) != FIRST_REAL_REQ_PREFIX))
    act |= kSttDoneList;
  m_hal3a->GetKeyResult(sp_ctrl_frm->r_3a_key_result, act);

  if (sp_ctrl_frm->r_3a_key_result.is_capture_end) {
    HAL_LLSD1("Finish captrue end. request ID: %lx", sp_ctrl_frm->request_id);
    if (sem_post(&sp_ctrl_frm->sem_3a_done))
      HAL_LLSE1("sem_post failed!");
    return;
  }

  AAA_TRACE_DEC("m_hal3a::on3AFinish");
  m_hal3a->On3AFinish(request_id);
  AAA_TRACE_END_DEC;
  auto& key_result = sp_ctrl_frm->r_3a_key_result;

  m_flash_policy.RunPolicyPhaseEnd(&sp_ctrl_frm->flash_ctrl_policy, sp_ctrl_frm,
                                   m_flash_policy_output, m_policy_ext_in);
  //
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kSetIrisStep,
                                 key_result.iris_target_step, 0, 0, 0);
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kSetIrcutOnOff,
                                 key_result.ir_status, 0, 0, 0);
  m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kSetSensorPerframeDynamicInfo,
      key_result.pd_reg_size, 0, 0, 0);
  //
  if (m_is_ai_shutter_v1_en) {
    m_me_util.ReleaseMeData();
  }
  //
  m_3a_param.request_id = 0;
  m_frameinfomgr.setPreviousFrame(sp_ctrl_frm);
  HAL_LLSD2_IF(m_debug_log,
      "(#%#lx/#%d) step 2 : 3a_done, ir_step(%d), ir_status(%d), "
      "pd_reg_size(%u), AE(BV/STATE(%d/%d), "
      "AF(M/TRIG/STATE/(%d/%d/%d) )",
      request_id, (int32_t)request_id, key_result.iris_target_step,
      key_result.ir_status, key_result.pd_reg_size,
      key_result.flash_bv_trigger,
      key_result.ae_state,
      sp_ctrl_frm->r_3a_param.af_mode, sp_ctrl_frm->r_3a_param.af_trigger,
      key_result.af_state);
}

void Hal3ANode::onAFFinish(mtk_thread_request& thread_request) {
  mtk_task3a_request& task_request = thread_request.task3a_request;
  const shared_ptr<mtk_3a_frame_info>& sp_ctrl_frm = thread_request.sp_ctrl_frm;
  uint64_t request_id = task_request.request_id;
  //
  m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kFocusMove,
      sp_ctrl_frm->r_af_result.lens_position, 0, 0, 0);
  if (m_ois_update_af_dac)
    m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kSetFocusPositionToOis,
      sp_ctrl_frm->r_af_result.lens_position, 0, 0, 0);
  struct OisParams ois_prams;
  ois_prams.focus_pos = sp_ctrl_frm->r_af_result.lens_position;
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kSetOisParams,
                                 (intptr_t)(&ois_prams), 0, 0, 0);
  HAL_LLSD2_IF(m_debug_log, "(#%#lx/#%d) step 1 : af_done, lens_pos(%d), "
      "focus_pos(%d)", request_id, (int32_t)request_id,
      sp_ctrl_frm->r_af_result.lens_position,
      sp_ctrl_frm->r_af_result.ozoom_param.focus_target);
}

bool Hal3ANode::isCriticalFrame(const mtk_3a_param& old_param,
                                const mtk_3a_param& new_param) {
  if (m_stage.load(std::memory_order_relaxed) != kStageStreamOn ||
      new_param.is_initial_request)
    return false;

  if (new_param.force_3a_calc_done) {
    HAL_LLSD1("req:%lx, force setting sync by param.force_3a_calc_done(%d)",
              new_param.request_id, new_param.force_3a_calc_done);
    return true;
  }

  if (m_is_on_device_tuning) {
    HAL_LLSD1("req:%lx, force setting sync by m_is_on_device_tuning (%d)",
              new_param.request_id, m_is_on_device_tuning);
    return true;
  }

  MtkFlashStage flash_stage = m_flash_policy.GetCurrentStage();
  if (flash_stage == kPreFlashStage ||
      flash_stage == kPreCaptureStage ||
      flash_stage == kMainFlashByFlowStage ||
      flash_stage == kAiFlashMainFlashByFlowStage ||
      flash_stage == kSlowSyncMainFlashByFlowStage) {
    HAL_LLSD1("req:%lx, force setting sync by flash_stage(%d)",
              new_param.request_id, flash_stage);
    return true;
  }

  if (new_param.ae_precap_trigger == MTK_CONTROL_AE_PRECAPTURE_TRIGGER_START ||
      new_param.af_trigger == MTK_CONTROL_AF_TRIGGER_START) {
    HAL_LLSD1("req:%lx, force setting sync by ae_precap(%d)/af trigger(%d)",
      new_param.request_id, new_param.ae_precap_trigger, new_param.af_trigger);
    return true;
  }

  const Mgr3ABlackBoard& hal3a_black_board = m_hal3a->GetMgr3ABlackBoard();
  if (hal3a_black_board.ae_scenario == Mtk3AScenario::kPreCapture ||
      hal3a_black_board.ae_scenario == Mtk3AScenario::kTouchAE) {
    HAL_LLSD1("req:%lx, force setting sync by AE scenario (%d)",
               new_param.request_id, hal3a_black_board.ae_scenario);
    return true;
  }

  if (new_param.capture_intent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE ||
      old_param.capture_intent == MTK_CONTROL_CAPTURE_INTENT_STILL_CAPTURE) {
    HAL_LLSD1("req:%lx, force setting sync by capture. captrue intent(%d)",
              new_param.request_id, new_param.capture_intent);
    return true;
  }

  if (new_param.fast_switch_param.is_seamless) {
    HAL_LLSD1("req:%lx, force setting sync by seamless(%d)",
              new_param.request_id, new_param.fast_switch_param.is_seamless);
    return true;
  }

  if (new_param.flash_cali_en == 1) {
    HAL_LLSD1("req:%lx, force setting sync by flash_cali_en(%d)",
              new_param.request_id, new_param.flash_cali_en);
    return true;
  }

  if (new_param.ae_mode == MTK_CONTROL_AE_MODE_OFF &&
      new_param.sensor_exposure > 0 && new_param.sensor_sensitivity > 0) {
    HAL_LLSD1("req:%lx, force setting sync by manual_3a. ae_mode:%d, "
              "sensor_exposure:%ld, sensor_sensitivity:%d",
              new_param.request_id, new_param.ae_mode,
              new_param.sensor_exposure, new_param.sensor_sensitivity);
    return true;
  }

  bool param_changed =
          old_param.control_mode != new_param.control_mode ||
          old_param.scene_mode != new_param.scene_mode ||
          old_param.ae_lock != new_param.ae_lock ||
          old_param.ae_mode != new_param.ae_mode ||
          old_param.ae_precap_trigger != new_param.ae_precap_trigger ||
          old_param.ae_exp_index != new_param.ae_exp_index ||
          old_param.ae_exp_step != new_param.ae_exp_step ||
          old_param.ae_max_fps != new_param.ae_max_fps ||
          old_param.ae_min_fps != new_param.ae_min_fps ||
          old_param.awb_lock != new_param.awb_lock ||
          old_param.awb_mode != new_param.awb_mode ||
          old_param.color_correct_mode != new_param.color_correct_mode ||
          old_param.af_mode != new_param.af_mode ||
          old_param.af_trigger != new_param.af_trigger ||
          old_param.af_focus_distance != new_param.af_focus_distance ||
          old_param.af_zoom_ratio != new_param.af_zoom_ratio ||
          old_param.strobe_mode != new_param.strobe_mode ||
          old_param.shading_mode != new_param.shading_mode ||
          old_param.shadingmap_mode != new_param.shadingmap_mode ||
          old_param.tonemap_mode != new_param.tonemap_mode ||
          old_param.sensor_sensitivity != new_param.sensor_sensitivity ||
          old_param.sensor_exposure != new_param.sensor_exposure ||
          old_param.ae_target_mode != new_param.ae_target_mode;

  if (param_changed) {
    HAL_LLSD1("req:%lx, force setting sync by param changed:"
        "ae_target_mode(%d->%d) control_mode(%d->%d) scene_mode(%d->%d) "
        "ae_lock(%d->%d) ae_mode(%d->%d) ae_precap(%d->%d) "
        "ae_exp_index(%d->%d) ae_exp_step(%f->%f) ae_max_fps(%d->%d) "
        "ae_min_fps(%d->%d) awb_lock(%d->%d) awb_mode(%d->%d) "
        "color_correct(%d->%d) af_mode(%d->%d) af_trigger(%d->%d) "
        "focus_distance(%f->%f) af_zoom_ratio(%d->%d) strobe_mode(%d->%d) "
        "shading_mode(%d->%d) shadingmap(%d->%d) tonemap_mode(%d->%d) "
        "sensitivity(%d->%d) sensor_exp(%ld->%ld)", new_param.request_id,
        old_param.ae_target_mode, new_param.ae_target_mode,
        old_param.control_mode, new_param.control_mode,
        old_param.scene_mode, new_param.scene_mode,
        old_param.ae_lock, new_param.ae_lock,
        old_param.ae_mode, new_param.ae_mode,
        old_param.ae_precap_trigger, new_param.ae_precap_trigger,
        old_param.ae_exp_index, new_param.ae_exp_index,
        old_param.ae_exp_step, new_param.ae_exp_step,
        old_param.ae_max_fps, new_param.ae_max_fps,
        old_param.ae_min_fps, new_param.ae_min_fps,
        old_param.awb_lock, new_param.awb_lock,
        old_param.awb_mode, new_param.awb_mode,
        old_param.color_correct_mode, new_param.color_correct_mode,
        old_param.af_mode, new_param.af_mode,
        old_param.af_trigger, new_param.af_trigger,
        old_param.af_focus_distance, new_param.af_focus_distance,
        old_param.af_zoom_ratio, new_param.af_zoom_ratio,
        old_param.strobe_mode, new_param.strobe_mode,
        old_param.shading_mode, new_param.shading_mode,
        old_param.shadingmap_mode, new_param.shadingmap_mode,
        old_param.tonemap_mode, new_param.tonemap_mode,
        old_param.sensor_sensitivity, new_param.sensor_sensitivity,
        old_param.sensor_exposure, new_param.sensor_exposure);
    return true;
  }

  return false;
}

void Hal3ANode::returnSttBuffer(const uint64_t stt_number,
                                const uint32_t act_items) {
  std::map<uint64_t, uint32_t> idx_map;
  idx_map[stt_number] = act_items;
  AAA_TRACE_D("notifySttBufDone");
  CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
              "notifySttBufDone timeout", 10000, 10000, "Hal3Av3");
  m_3a_listener->notifySttBufDone(idx_map);
  AAA_TRACE_END_D;
  HAL_LLSD2_IF(m_debug_log, "stt:%lx item:%u returned", stt_number, act_items);
}

int32_t Hal3ANode::setFDInfo(void* prFaces,
                                    Mtk3AFaceForceCtrl fd_control) {
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }
  if (fd_control == kForceEnable)
    m_3a_param.face_detect_force = 1;
  else if (fd_control == kForceDisable)
    m_3a_param.face_detect_force = 0;

  if (!prFaces) {
    HAL_LLSW1("Pointer of faces is null, return");
    return 1;
  }
  {
    std::lock_guard<std::mutex> autoLock(m_fd_handle.lock);
    m_fd_handle.sensor_mode =
       reinterpret_cast<MtkCameraFaceMetadata*>(prFaces)->sensorMode;
    MtkCameraFaceMetadata* p_input_meta = 0;
    MtkCameraFaceMetadata* p_out_meta = 0;
    p_input_meta = reinterpret_cast<MtkCameraFaceMetadata*>(prFaces);
    p_out_meta = &(m_fd_handle.info.faces);

    *p_out_meta = *p_input_meta;

    char fd_debug_log_1[200] = "";
    int32_t fd_debug_length =
        snprintf(fd_debug_log_1, sizeof(fd_debug_log_1),
            "is_aa_af_can_take(%d/%d -> true), magicNo(%d) number_of_faces(%d),"
            " sensorMode(%d) fa_cv(%d)",
            m_fd_handle.info.is_aa_can_take, m_fd_handle.info.is_af_can_take,
            p_input_meta->magicNo, p_input_meta->number_of_faces,
            p_input_meta->sensorMode, p_input_meta->fa_cv[0]);
    if (fd_debug_length < 0) {
      HAL_LLSW1("snprintf error(%s)", strerror(errno));
    }
    m_fd_handle.info.is_aa_can_take = true;
    m_fd_handle.info.is_af_can_take = true;
    m_fd_handle.info.num = p_input_meta->number_of_faces;

    if (p_input_meta->number_of_faces != 0) {
      // calculate face TG size
      char fd_debug_log_2[200] = "";
      int32_t fd_debug_length_2 = snprintf(
          fd_debug_log_2, sizeof(fd_debug_log_2),
          "faces(%d,%d,%d,%d), leye(%d,%d,%d,%d), reye(%d,%d,%d,%d)",
          p_out_meta->faces[0].rect[0], p_out_meta->faces[0].rect[1],
          p_out_meta->faces[0].rect[2], p_out_meta->faces[0].rect[3],
          p_out_meta->leyex0[0], p_out_meta->leyey0[0], p_out_meta->leyex1[0],
          p_out_meta->leyey1[0], p_out_meta->reyex0[0], p_out_meta->reyex1[0],
          p_out_meta->reyey0[0], p_out_meta->reyey1[0]);
      if (fd_debug_length_2 < 0) {
        HAL_LLSW1("snprintf error(%s)", strerror(errno));
      }

      HAL_LLSD2_IF(m_debug_log, "%s %s", fd_debug_log_1, fd_debug_log_2);
    }
  }

  return 0;
}

void Hal3ANode::doNotifyCb(IHal3ACb::ECb_T eId,
                                  intptr_t arg1,
                                  intptr_t /* arg2 */,
                                  intptr_t /* arg3 */) {
  if (eId == eID_NOTIFY_AF_START) {
    mtk_thread_request* request = reinterpret_cast<mtk_thread_request*>(arg1);
    AAA_TRACE_DEC("OnAFStart(%d/%d)",
        (int32_t)request->task3a_request.request_id,
        (int32_t)request->task3a_request.stats_number);
    onAFStart(*request);
    AAA_TRACE_END_DEC;
  } else if (eId == eID_NOTIFY_3A_START) {
    mtk_thread_request* request = reinterpret_cast<mtk_thread_request*>(arg1);
    AAA_TRACE_DEC("On3AStart(%d/%d)",
        (int32_t)request->task3a_request.request_id,
        (int32_t)request->task3a_request.stats_number);
    on3AStart(*request);
    AAA_TRACE_END_DEC;
  } else if (eId == eID_NOTIFY_3A_FINISH) {
    mtk_thread_request* request = reinterpret_cast<mtk_thread_request*>(arg1);
    uint64_t request_id = request->task3a_request.request_id;
    CAM_ULOGM_ASSERT(request->sp_ctrl_frm, "Lost ctrl frame %lx", request_id);

    if (request->sp_ctrl_frm->r_3a_key_result.is_capture_end) {
      on3AFinish(*request);
      return;
    }

    AAA_TRACE_DEC("On3AFinish");
    int32_t request_act = request->request_act;
    if (request_act & v1_0::k3AFinish) {
      // Sync 2A
      // If 3A result is needed, please put it in front this section
      if (request->sp_ctrl_frm->r_3a_param.r_sync3a_control_info.sync2a_mode >
            Mtk3ASync2AMode::kSYNC2A_MODE_OFF) {
        Sync2A(request->task3a_request);
      }
      on3AFinish(*request);
    }

    // separate aao and customaao
    const void* p_stt_buf = nullptr;
    uint32_t Custom_buf_size = 0;
    if (request->sp_ctrl_frm != nullptr) {
      p_stt_buf = reinterpret_cast<const void*>(
          request->sp_ctrl_frm->r_3a_calc.stt_buf.buf);
      Custom_buf_size =
          request->sp_ctrl_frm->r_3a_calc.custom_aao.buf_size;
    }

    // notify MW
    uint32_t release_idx = 0;
    uint64_t release_id = 0;
    size_t list_size = 0;
    if (m_3a_listener) {
      if (request_act & v1_0::kSttBufDone) {
        if (!(request_act & v1_0::k3AFinish)) {
          // if return stt w/o 3A Finish, need to get stt_done_list first
          m_hal3a->GetKeyResult(*(request->task3a_result.p_3a_key_result),
                                kSttDoneList);
        }
        uint64_t* stats_number_list =
          request->task3a_result.p_3a_key_result->stt_done_list;
        for (uint32_t i = 0; i < STT_BUF_DEPTH; i++) {
          uint64_t stats_number = stats_number_list[i];
          if (stats_number == 0xffffffffffffffff) {
            if (i == 0)
              HAL_LLSW0("SttBufMgr: #%#lx(#%d) no buffer returned!",
                        request_id, (int32_t)request_id);
            break;
          }

          if (Custom_buf_size != 0)
            returnSttBuffer(stats_number, Mtk3ASttTypeId::kCustomAAO);
          if (p_stt_buf != nullptr)
            returnSttBuffer(stats_number, Mtk3ASttTypeId::kAAO |
                                          Mtk3ASttTypeId::kCamsv |
                                          Mtk3ASttTypeId::kMraw);
          // ai3a workaround
          ai3a_id_list[ai3a_id_ring_idx] = stats_number;
          list_size = ai3a_id_list.size();
          // select release idx ( actually is ring idx - 1 )
          release_idx = (ai3a_id_ring_idx + list_size - 1) % list_size;
          release_id = ai3a_id_list[release_idx];
          ai3a_id_list[release_idx] = 0;
          // shift ring idx
          ai3a_id_ring_idx = (ai3a_id_ring_idx + 1) % list_size;
          returnSttBuffer(release_id, Mtk3ASttTypeId::kAi3aO);
        }
      }
      mtk_hal3a_partial_result partial_result = {};
      partial_result.convert_partial_result_option =
          request->sp_ctrl_frm->r_3a_param.convert_partial_result_option;
      notifyEarlyResult(request_id, true, partial_result);
      // call MW notifySetting ready if not HQC or HQC but setting too slow
      if (!request->sp_ctrl_frm->is_hqc ||
          m_latest_setting_id < request->sp_ctrl_frm->request_id) {
        if (request_act & v1_0::kSettingReady) {
          // setcontrol and notifySettingReady need pair.
          // suspend timing need to notice
          // MW timeout is 1.5s
          AAA_TRACE_D("notifySettingReady");
          CAM_ULOG_TAGLIFE_CUSTGUARD(NSCam::Utils::ULog::MOD_HAL3A_BASIC,
          "notifySettingReady timeout", 10000, 10000, "PipelineNode=P1Node");
          m_3a_listener->notifySettingReady(request_id);
          AAA_TRACE_END_D;
        }
      } else {
        HAL_LLSD1("HQC Request (#%#lx/#%d), but don't notifySettingReady,"
                  "m_latest_setting_id(#%#lx) >= request_id(#%#lx)",
                request_id, (int32_t)request_id,
                m_latest_setting_id.load(), request->sp_ctrl_frm->request_id);
      }
    }
    AAA_TRACE_END_DEC;
  } else if (eId == eID_NOTIFY_AF_FINISH) {
    AAA_TRACE_DEC("OnAFFinish");
    mtk_thread_request* request = reinterpret_cast<mtk_thread_request*>(arg1);
    uint64_t request_id = request->task3a_request.request_id;
    uint64_t stats_number = request->task3a_request.stats_number;
    CAM_ULOGM_ASSERT(request->sp_ctrl_frm, "Lost ctrl frame %lx", request_id);
    // Sync AF
    {
      if (request->sp_ctrl_frm->r_3a_param.r_sync3a_control_info.syncaf_mode ==
          Mtk3ASyncAfMode::kSYNCAF_MODE_ON) {
        SyncAF(request->task3a_request);
      }
    }
    onAFFinish(*request);

    if (m_3a_listener) {
      if ((!m_enable_cycle4 || ((request_id >> 32) != FIRST_REAL_REQ_PREFIX)))
        returnSttBuffer(stats_number, Mtk3ASttTypeId::kAFO);
      mtk_hal3a_partial_result partial_result = {};
      partial_result.af_trigger = request->sp_ctrl_frm->r_3a_param.af_trigger;
      partial_result.convert_partial_result_option =
          request->sp_ctrl_frm->r_3a_param.convert_partial_result_option;
      notifyEarlyResult(request_id, false, partial_result);
      HAL_LLSD2_IF(m_debug_log, "AFO req_id/stt_id(#%#lx(#%d)/#%#lx)",
          request_id, (int32_t)request_id, stats_number);
    }
    AAA_TRACE_END_DEC;
  }

  return;
}

void Hal3ANode::notifyEarlyResult(uint64_t request_id, bool is_2A,
                                  mtk_hal3a_partial_result partial_result) {
  NSCam::IMetadata appMeta;
  bool ret = false;
  m_hal3a->GetPartialResult(partial_result, is_2A);
  if (is_2A)
    ret |= m_meta_helper.convertToPartialMetaset2A(request_id,
        partial_result, appMeta);
  else
    ret |= m_meta_helper.convertToPartialMetasetAF(request_id,
        partial_result, appMeta);
  // [3AHAL Customize plug-in]
  #if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom) {
    if (is_2A)
      ret |= m_hal3a_custom->convertToPartialMetaset2A(request_id,
          partial_result.custom_result, appMeta);
    else
      ret |= m_hal3a_custom->convertToPartialMetasetAF(request_id,
          partial_result.custom_result, appMeta);
  }
  #endif
  if (ret)
    m_3a_listener->notifyEarlyResult(request_id, appMeta);
}

void Hal3ANode::controlFlashOnOff(uint32_t enable_mode,
                                         uint32_t type /*0*/,
                                         StrobeHalInfo setting) {
  if (enable_mode != STROBE_FLASH_OFF) {
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kFlashSetting, type,
                                   (intptr_t)(&setting), 0, 0);
  }
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kFlashOnOff,
                                 enable_mode, type, 0, 0);
  return;
}

int32_t Hal3ANode::notifyPowerOn() {
  // Start notifyPowerOn
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageNone)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return -1;
  }
  HAL_LLSI0("+");
  m_stage = kStageNotifyPwrOn;
  //
  m_thread.Start("Hal3AFlowCtrl_Life", NICE_CAMERA_3A_MAIN);
  m_thread.AddJob([&]() {
    init();
    m_stage = kStageInit;
    HAL_LLSI0(" notifyPowerOn -");
  });
  return 0;
}
int32_t Hal3ANode::notifyPowerOff() {
  // Wait power on finish
  {
    std::unique_lock<std::mutex> autoLock(m_life_lock);
    if (m_stage == kStageNotifyPwrOn) {
      HAL_LLSI0("wait notifyPowerOn...");
      m_thread.WaitJobDone();
    }
  }
  // Start notifyPowerOff
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageInit || m_stage == kStageConfig)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return -1;
  }

  uninit();
  m_thread.Stop();
  m_stage = kStageNone;
  HAL_LLSI0("-");
  return 0;
}

int32_t Hal3ANode::get3APolicy(const mtk_hal3a_policy_input& in,
                                      mtk_hal3a_policy_output* const policy) {
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (!(m_stage == kStageStreamOn)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
    return 0;
  }
  MUINT8 ae_mode = 0;
  MINT32 iso = 0;
  MINT64 shutter = 0;
  MINT32 app_iso = 0;
  MINT64 app_shutter = 0;
  bool is_charging = 0;
  bool bv_trig = 0;
  policy->flash = {};
  policy->ae = {};
  policy->af = {};

  // Query 3A info
  if (m_frameinfomgr.existLatestFinished()) {
    const mtk_3a_result& latest_3a_result = m_frameinfomgr.getLatestFinished();
    is_charging = m_3a_param.flash_info.isLowPower;
    iso = latest_3a_result.ae_result.sensor_sensitivity;
    shutter = latest_3a_result.ae_result.sensor_exposure_time;
    bv_trig = latest_3a_result.flash_result.flash_bv_trigger;
  } else {
    HAL_LLSE1("No finished frame info !");
    return 0;
  }
  QUERY_ENTRY_SINGLE(*(in.app_meta), MTK_CONTROL_AE_MODE, &ae_mode);
  QUERY_ENTRY_SINGLE(*(in.app_meta), MTK_SENSOR_SENSITIVITY, &app_iso);
  QUERY_ENTRY_SINGLE(*(in.app_meta), MTK_SENSOR_EXPOSURE_TIME, &app_shutter);

  // Flash Policy
  policy->flash.is_main_flash_on = m_flash_policy.CustomizedCheckMainFlash(
      ae_mode, is_charging, m_flash_hw_support, m_sub_flash_enable, bv_trig);
  // AE Policy
  bool is_manual_ae = (ae_mode == MTK_CONTROL_AE_MODE_OFF);
  policy->ae.predict_iso = is_manual_ae ? app_iso : iso;
  policy->ae.predict_shutter = is_manual_ae ? app_shutter : shutter;

  HAL_LLSD1(
      "FLASH(is_on/charg/has_hw/sub_en/bv_trig(%d/%d/%d/%d/%d)),"
      " AE(manula/mode(%d/%d) iso/app_iso(%d/%d) shutt/app_shutt(%ld/%ld))",
      policy->flash.is_main_flash_on, is_charging, m_flash_hw_support,
      m_sub_flash_enable, bv_trig, is_manual_ae, ae_mode, iso, app_iso,
      shutter, app_shutter);

  return 0;
}

int32_t Hal3ANode::get3AInfo(mtk_hal3a_info* const info) {
  std::lock_guard<std::mutex> autoLock(m_life_lock);
  if (m_hal3a != nullptr) {
    if (info != nullptr) {
      auto& ae = info->ae_info;
      auto& awb = info->awb_info;
      auto& af = info->af_info;
      auto& flash = info->flash_info;
      auto& ai3a = info->ai3a_info;
      /* get result from latest frameInfo for streaming stage,
         get result from modules for other stages. */
      if (m_stage == kStageStreamOn) {
        if (m_frameinfomgr.existLatestFinished()) {
          // Perframe info
          const mtk_3a_result& r_3a_result = m_frameinfomgr.getLatestFinished();
          ae = r_3a_result.ae_result.perframe_output;
          awb = r_3a_result.awb_result.perframe_output;
          af = r_3a_result.af_result.perframe_output;
          flash = r_3a_result.flash_result.perframe_output;
          ai3a = r_3a_result.ai3a_result.perframe_output;
        } else {
          HAL_LLSE1(" Result frame info is null !");
        }
      } else if (m_stage == kStageConfig) {
        std::lock_guard<std::mutex> autoLock(m_3a_info_lock);
        mtk_3a_result ret = {};
        m_hal3a->GetResultForceUpdate(RequestId::kUse3AInfoId, ret, true);
        ae = ret.ae_result.perframe_output;
        awb = ret.awb_result.perframe_output;
        af = ret.af_result.perframe_output;
        flash = ret.flash_result.perframe_output;
        ai3a = ret.ai3a_result.perframe_output;
        HAL_LLSD1("Get 3A result at config stage!");
      } else {
        HAL_LLSW0("stage(%d) is not allowed !", m_stage.load());
        return -1;
      }
    } else {
      HAL_LLSE1("mtk_hal3a_info is null !");
      return -1;
    }
  } else {
    HAL_LLSE1("Hal3A is null !");
    return -1;
  }

  return 0;
}

void Hal3ANode::get3ASttInfo(int32_t /*sensor_mode*/,
                             mtk_3a_stt_info* const stt_info) {
  stt_info->aao_blk_num =
    MTK_CAM_UAPI_AAO_MAX_BLK_X * MTK_CAM_UAPI_AAO_MAX_BLK_Y;  // 128 * 128
  stt_info->afo_blk_num = MTK_CAM_UAPI_AFO_MAX_BLK_NUM;  // 128 * 128
}

bool Hal3ANode::isNeed3APaddingAndCount(uint64_t /*request_id*/) {
  // No longer used, always return false.
  return false;
}

void Hal3ANode::notifyEnQRequestId(uint64_t /*request_id*/) {
}

void Hal3ANode::queryScenario(int32_t& scenario,
                              std::vector<uint8_t>* const v_scen_param_buf) {
  if (m_sensor_exp_ns.load(std::memory_order_relaxed) > 40000000) {
    scenario = mtk::hal3a::kScenarioLongExp;
    uint32_t sensor_long_exp_ms =
      static_cast<uint32_t>(m_sensor_exp_ns.load()) / 1000000;
    v_scen_param_buf->resize(sizeof(sensor_long_exp_ms));
    auto p_buf = reinterpret_cast<uint32_t*>(v_scen_param_buf->data());
    *p_buf = sensor_long_exp_ms;
  } else if (m_is_high_fps || m_is_mstream) {
    scenario = mtk::hal3a::kScenario60FPS;
  } else if (m_is_stagger) {
    scenario = mtk::hal3a::kScenarioStagger;
  } else {
    scenario = mtk::hal3a::kScenarioNormal;
  }
}

int32_t Hal3ANode::getDebugInfo(mtk_hal3a_debug& debug) {
  return 0;
}

void Hal3ANode::notifyPeripheralResume() {
/*************************Ois and Vcm optimize******************
 If customer want to optimize ois and vcm flow.
 Please follow example and remember mark original code flow.
 ***************************************************************/
/*************************Example*******************************
  m_enable_thread_peripheral = true;
  HAL_LLSD1("+ enable_thread_peripheral(%d)", m_enable_thread_peripheral);
  m_thread_peripheral_ois.Start("PeripheralResume-ois", NICE_CAMERA_3A_MAIN);
  m_thread_peripheral_vcm.Start("PeripheralResume-vcm", NICE_CAMERA_3A_MAIN);
  m_thread_peripheral_ois.AddJob([&]() {
    CAM_TRACE_NAME("notifyPeripheralResume-ois");
    /// Add Customer flow
    /// remove resume kNotifyOisStreamOn code
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kNotifyOisStreamOn, 0, 0, 0, 0);
    HAL_LLSD1(" notifyPeripheralResume-ois -");
  });
  m_thread_peripheral_vcm.AddJob([&]() {
    CAM_TRACE_NAME("notifyPeripheralResume-vcm");
    /// Add Customer flow
    /// remove resume kNotifyVcmStreamOn code
    if (m_af_standby)
    {
      m_peripheral_ctrl->NotifyEvent(
          IPeripheralController::kNotifyVcmStreamOn, 0, 0, 0, 0);
      m_af_standby = 0;
      HAL_LLSI1("resume kNotifyVcmStreamOn");
    }
    HAL_LLSD1(" notifyPeripheralResume-vcm -");
  });
****************************************************************/
  m_enable_thread_peripheral = true;
  HAL_LLSD1("+ enable_thread_peripheral(%d)", m_enable_thread_peripheral);
  m_thread_peripheral_vcm.Start("PeripheralResume-vcm", NICE_CAMERA_3A_MAIN);
  m_thread_peripheral_vcm.AddJob([&]() {
    CAM_TRACE_NAME("notifyPeripheralResume-vcm");
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kNotifyVcmStreamOn, 0, 0, 0, 0);
    HAL_LLSI1("resume kNotifyVcmStreamOn");
    HAL_LLSD1(" notifyPeripheralResume-vcm -");
  });
}

void Hal3ANode::waitPeripheralResumeDone() {
/*************************Ois and Vcm optimize******************
 If customer want to optimize ois and vcm flow.
 Please follow example and remember mark original code flow.
 ***************************************************************/
/*************************Example*******************************
  if (m_enable_thread_peripheral) {
    HAL_LLSD1("wait PeripheralResume-ois...");
    m_thread_peripheral_ois.WaitJobDone();
    HAL_LLSD1("wait PeripheralResume-vcm...");
    m_thread_peripheral_vcm.WaitJobDone();
  }
  m_enable_thread_peripheral = false;
  m_thread_peripheral_ois.Stop();
  m_thread_peripheral_vcm.Stop();
  HAL_LLSD1("- enable_thread_peripheral(%d)", m_enable_thread_peripheral);
****************************************************************/
  if (m_enable_thread_peripheral) {
    HAL_LLSD1("wait PeripheralResume-vcm...");
    m_thread_peripheral_vcm.WaitJobDone();
  }
  m_enable_thread_peripheral = false;
  m_thread_peripheral_vcm.Stop();
  HAL_LLSD1("- enable_thread_peripheral(%d)", m_enable_thread_peripheral);
}

int32_t Hal3ANode::getStatBufferSize() {
  // get stat buffer size for offlineAWB
  return m_hal3a->getStatBufferSize();
}

int32_t Hal3ANode::doOfflineAWB(const mtk_hal3a_offlineAWB_input& in,
                                      mtk_hal3a_offlineAWB_output& out) {
  // Get debug info in output hal_meta and save in exif info
  AWB_DEBUG_INFO_T* exif_info = nullptr;
  AWB_DEBUG_DATA_T* exif_data = nullptr;
  IMetadata exif_meta;
  NSCam::IMetadata::Memory aaa_exif_mem;
  AAA_DEBUG_INFO2_T* aaa_exif = nullptr;
  if (!NSCam::IMetadata::getEntry<NSCam::IMetadata>(
       out.output_hal_meta, MTK_3A_EXIF_METADATA, exif_meta)) {
    HAL_LLSE1("No MTK_3A_EXIF_METADATA in input hal_meta");
  } else if (!NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
             &exif_meta, MTK_3A_EXIF_DBGINFO_ISP_DATA, aaa_exif_mem)) {
    HAL_LLSE1("No MTK_3A_EXIF_DBGINFO_ISP_DATA in MTK_3A_EXIF_METADATA");
  } else if (aaa_exif_mem.size() != sizeof(AAA_DEBUG_INFO2_T)) {
    HAL_LLSE1("aaa_exif_mem size mismatch memory/struct(%zu, %zu)",
              aaa_exif_mem.size(), sizeof(AAA_DEBUG_INFO2_T));
  } else {
    aaa_exif = reinterpret_cast<AAA_DEBUG_INFO2_T*>(aaa_exif_mem.editArray());
    exif_info = &(aaa_exif->rAWBDebugInfo);
    exif_data = &(aaa_exif->rAWBDebugData);
    if (exif_info != nullptr) {
      HAL_LLSD1("Offline AWB Original AWB_TAG_GAIN_RGB(%d/%d/%d)",
                exif_info->Tag[AWB_TAG_GAIN_R].u4FieldValue,
                exif_info->Tag[AWB_TAG_GAIN_G].u4FieldValue,
                exif_info->Tag[AWB_TAG_GAIN_B].u4FieldValue);
    }
  }
  // Prepare offlineAWB metadata in flowctrl and parse to Hal3AImp
  // Get awb gain in input hal_meta
  mtk_awb_gain offlineAWB_gain;
  MINT32 offlineAWB_sensorMode = 0;
  QUERY_ENTRY_SINGLE<MINT32>(*(in.hal_meta), MTK_AWB_RGAIN,
                             &offlineAWB_gain.r_x512);
  QUERY_ENTRY_SINGLE<MINT32>(*(in.hal_meta), MTK_AWB_GGAIN,
                             &offlineAWB_gain.g_x512);
  QUERY_ENTRY_SINGLE<MINT32>(*(in.hal_meta), MTK_AWB_BGAIN,
                             &offlineAWB_gain.b_x512);
  QUERY_ENTRY_SINGLE<MINT32>(*(in.hal_meta), MTK_P1NODE_SENSOR_MODE,
                             &offlineAWB_sensorMode);
  // Get NDD info from input_hal_meta
  NSCam::TuningUtils::NddData ndd_data;
  NSCam::TuningUtils::INdd* ins = NSCam::TuningUtils::INdd::getInstance();
  NSCam::TuningUtils::eCategory category;
  ins->query_ndd_info(*in.hal_meta, category, ndd_data);
  // Get offline awb info in input hal_meta
  uint8_t* perframeAWB_info;
  NSCam::IMetadata::Memory mem;
  if (NSCam::IMetadata::getEntry<IMetadata::Memory>(
      in.hal_meta, MTK_3A_AWB_PERFRAME_RESULT, mem)) {
    perframeAWB_info = mem.editArray();
    // Get mtk_3a_param to fetch DBKey
    const mtk_hal3a_metaset offlineAWB_meta(*in.app_meta, *in.hal_meta);
    mtk_hal3a_metaset offlineAWB_output_meta;
    mtk_3a_param offlineAWB_3a_param = {};
    m_meta_helper.convertToRequest(offlineAWB_meta, &offlineAWB_output_meta,
                                  &offlineAWB_3a_param,
                                  &offlineAWB_3a_param.r_sync3a_control_info);
    HAL_LLSD1("fast_switch sensor mode: %d implace by P1 node sensor mode: %d",
              offlineAWB_3a_param.fast_switch_param.sensor_mode,
              offlineAWB_sensorMode);
    offlineAWB_3a_param.fast_switch_param.sensor_mode = offlineAWB_sensorMode;
    m_hal3a->OfflineAWB(in, out, offlineAWB_gain, perframeAWB_info, exif_info,
                        exif_data, offlineAWB_3a_param, ndd_data);
    if (aaa_exif != nullptr) {
      exif_meta.burstWrite([&](IMetadata::BurstEntry& entry) {
        UPDATE_MEMORY(entry, MTK_3A_EXIF_DBGINFO_ISP_DATA, *aaa_exif);
      });
      UPDATE_ENTRY_SINGLE(out.output_hal_meta, MTK_3A_EXIF_METADATA,
                          exif_meta);
    }
  } else {
    HAL_LLSE1("No MTK_3A_AWB_PERFRAME_RESULT in input hal meta");
  }
  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of 3A Plug-In
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t Hal3ANode::setOTInfo(const ObjectTrackingInfo& info) {
  std::lock_guard<std::mutex> autoLock(m_plugin.lock);
  m_plugin.ot_info.data = info;
  m_plugin.ot_info.Validate();
  return 0;
}
int32_t Hal3ANode::setBokehAFInfo(const StereoHAL::GF_INFO_TO_AF& info) {
  std::lock_guard<std::mutex> autoLock(m_plugin.lock);
  m_plugin.gf_info.data = info;
  m_plugin.gf_info.Validate();
  return 0;
}

int32_t Hal3ANode::notifyCamsysInfoChange(const mtk_camsys_info& info) {
  std::lock_guard<std::mutex> autoLock(m_plugin.cac_lock);
  m_plugin.camsys_info.data = info;
  m_plugin.camsys_info.Validate();
  auto& frz = m_plugin.camsys_info.data.size_after_frz;
  HAL_LLSD1("done, FRZ w/h(%d/%d)", frz.width, frz.height);
  return 0;
}

int32_t Hal3ANode::notifyInflightCapture() {
  std::lock_guard<std::mutex> autoLock(m_plugin.lock);
  m_plugin.inflight_cap.Validate();
  HAL_LLSD1("done");
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of AOV interface
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void Hal3ANode::initAOVDbUtil() {
  if (m_hal3a->InitAOVDbUtil())
    HAL_LLSE1("Create AOV DB Util fail!");
}

uint32_t Hal3ANode::getAOVInitBufSize(const mtk_aov_init_input& input) {
  v1_0::mtk_aov_init init = {};
  init.sensor_mode = m_sensor_mode = input.sensor_mode;
  init.sensor_width = m_tg_size.w = input.sensor_width;
  init.sensor_height = m_tg_size.h = input.sensor_height;
  init.fps = m_3a_param.ae_max_fps = m_3a_param.ae_min_fps = input.fps;
  init.app_mode = m_3a_param.app_mode = input.app_mode;
  if (m_peripheral_ctrl) {
    std::array<SensorStaticInfo, kMaxSensorCnt> sensor_static_ary;
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetSensorStaticInfo,
                                   (intptr_t)(&sensor_static_ary),
                                   0, 0, 0);
    init.sensor_static = sensor_static_ary.at(m_sensor_index);

    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kGetPartialSensorInitialDynamicInfo,
        (intptr_t)(&init.sensor_dynamic), 0, 0, 0);
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kGetAllSensorModeSensorInitialDynamicInfo,
        (intptr_t)(&init.sensor_dynamic), 0, 0, 0);

    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetCalData,
                                   CAMERA_CAM_CAL_DATA_3A_GAIN,
                                   (intptr_t)(&init.cal_aa), 0, 0);
  } else {
    HAL_LLSE1("m_peripheral_ctrl is NULL!");
    return 0;
  }
  if (m_hal3a) {
    return m_hal3a->GetAOVInitBufSize(init);
  } else {
    HAL_LLSE1("m_hal3a is NULL!");
    return 0;
  }
}

void Hal3ANode::getAOVInitInfo(intptr_t p_buf, const uint32_t buf_size) {
  v1_0::mtk_aov_init init = {};
  init.sensor_mode = m_sensor_mode;
  init.sensor_width = m_tg_size.w;
  init.sensor_height = m_tg_size.h;
  init.fps = m_3a_param.ae_max_fps;
  init.app_mode = m_3a_param.app_mode;
  IMetadataProvider* pMetadataProvider =
        NSCam::NSMetadataProviderManager::valueFor(m_sensor_index);
  if (pMetadataProvider) {
    NSCam::IMetadata r_static_meta =
        pMetadataProvider->getMtkStaticCharacteristics();
    if (!QUERY_ENTRY_SINGLE(r_static_meta, MTK_LENS_INFO_AVAILABLE_APERTURES,
                            &init.fno)) {
      HAL_LLSE0("Fail to get MTK_LENS_INFO_AVAILABLE_APERTURES!");
      init.fno = 1.8;
    }
    if (!QUERY_ENTRY_SINGLE(r_static_meta,
                            MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS,
                            &init.focal_length)) {
      HAL_LLSE0("Fail to get MTK_LENS_INFO_AVAILABLE_FOCAL_LENGTHS!");
      init.focal_length = 4.7;
    }
  } else {
    HAL_LLSE0("get static metadata fail");
    init.fno = 1.8;
    init.focal_length = 4.7;
  }
  if (m_peripheral_ctrl) {
    std::array<SensorStaticInfo, kMaxSensorCnt> sensor_static_ary;
    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetSensorStaticInfo,
                                   (intptr_t)(&sensor_static_ary),
                                   0, 0, 0);
    init.sensor_static = sensor_static_ary.at(m_sensor_index);

    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kGetPartialSensorInitialDynamicInfo,
        (intptr_t)(&init.sensor_dynamic), 0, 0, 0);
    m_peripheral_ctrl->NotifyEvent(
        IPeripheralController::kGetAllSensorModeSensorInitialDynamicInfo,
        (intptr_t)(&init.sensor_dynamic), 0, 0, 0);

    m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetCalData,
                                   CAMERA_CAM_CAL_DATA_3A_GAIN,
                                   (intptr_t)(&init.cal_aa), 0, 0);
  } else {
    HAL_LLSE1("m_peripheral_ctrl is NULL!");
    return;
  }
  if (m_hal3a)
    m_hal3a->GetAOVInitInfo(p_buf, buf_size, init);
  else
    HAL_LLSE1("m_hal3a is NULL!");
}

void Hal3ANode::unInitAOVAssist() {
  if (m_hal3a->UnInitAOVDbUtil())
    HAL_LLSE1("Destroy AOV DB Util fail!");
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Private Function of Hal3ANode (Life Cycle Stage)
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void Hal3ANode::init() {
  setTraceLevel();
  AAA_TRACE_D("Hal3ANode::init");
  HAL_LLSI0("+");
  v1_0::mtk_3a_init init = {};
  mSerialQ = NSCam::CTM::CentralTaskMgr::createQueue(
             NSCam::CTM::CentralTaskMgr::QueueParam("3AHALQueue",
                                                 NSCam::CTM::kGlobalSerial));
  init.serial_queue = mSerialQ;
  init.mock_mode = m_mock_mode;
  // Get sensor static info
  AAA_TRACE_D("GetSensorStaticInfo");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetSensorStaticInfo,
                                 (intptr_t)(&init.sensor_static_info_array), 0,
                                 0, 0);
  AAA_TRACE_END_D;
  m_sensor_info.sensor_static_info_array = init.sensor_static_info_array;
  m_sensor_info.sensor_static_info =
    init.sensor_static_info_array.at(m_sensor_index);
  // Get sensor init dynamic info
  AAA_TRACE_D("GetPartialSensorInitialDynamicInfo");
  m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kGetPartialSensorInitialDynamicInfo,
      (intptr_t)(&init.sensor_init_dynamic_info), 0, 0, 0);
  AAA_TRACE_END_D;
  AAA_TRACE_D("GetAllSensorModeSensorInitialDynamicInfo");
  m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kGetAllSensorModeSensorInitialDynamicInfo,
      (intptr_t)(&m_sensor_init_dynamic_info), 0, 0, 0);
  init.sensor_init_dynamic_info.by_sensor_mode_info =
      m_sensor_init_dynamic_info.by_sensor_mode_info;

  // write to blackboard static
  (*IHalBlackboard::getInstance(m_sensor_index))
  .initBoardStaticSensor(reinterpret_cast<void*>(&m_sensor_init_dynamic_info));

  AAA_TRACE_END_D;

  // get cam calibration data
  AAA_TRACE_D("get cam calibration data");
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetCalData,
                                 CAMERA_CAM_CAL_DATA_MODULE_VERSION,
                                 (intptr_t)(&init.cal_data), 0, 0);
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetCalData,
                                 CAMERA_CAM_CAL_DATA_3A_GAIN,
                                 (intptr_t)(&init.cal_aa), 0, 0);
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetCalData,
                                 CAMERA_CAM_CAL_DATA_SHADING_TABLE,
                                 (intptr_t)(&init.cal_lsc), 0, 0);
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetCalData,
                                 CAMERA_CAM_CAL_DATA_PDAF,
                                 (intptr_t)(&init.cal_pdaf), 0, 0);
  //
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kIsAfSupported,
                                 (intptr_t)(&init.is_vcm_support),
                                 (intptr_t)(&init.is_ozoom_support),
                                 (intptr_t)(&init.vcm_capability), 0);
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kIsIrcutSupported,
                                 (intptr_t)(&init.is_ircut_support), 0, 0, 0);
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kIsIrisSupported,
                                 (intptr_t)(&init.is_iris_support), 0, 0, 0);
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kGetFlashCapability,
                                 (intptr_t)(&init.flash_capability), 0, 0, 0);
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kFlashSupport,
                                 (intptr_t)(&init.flash_hw_support), 0, 0, 0);
  AAA_TRACE_END_D;
  // set static info;
  m_flash_hw_support = init.flash_hw_support;
  m_is_vcm_support = (init.is_vcm_support || init.is_ozoom_support);
  //
  // Stereo Feature: init
  AAA_TRACE_D("Sync3AFlowCtrl->Init");
  m_Sync3AFlowCtrl->Init(m_sensor_index);
  AAA_TRACE_END_D;
  AAA_TRACE_D("hal3a->Init");
  m_hal3a->Init(init);
  AAA_TRACE_END_D;
  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom) {
    AAA_TRACE_D("hal3a_custom->Init");
    m_hal3a_custom->init();
    AAA_TRACE_END_D;
  }
#endif

  HAL_LLSI0("-");
  AAA_TRACE_END_D;
  return;
}

void Hal3ANode::uninit() {
  setTraceLevel();
  AAA_TRACE_D("Hal3ANode::uninit");
  HAL_LLSI0("+");
  v1_0::mtk_3a_uninit uninit = {};
  m_hal3a->Uninit(uninit);

  // Stereo Feature: uninit
  AAA_TRACE_D("Sync3AFlowCtrl->Uninit");
  m_Sync3AFlowCtrl->Uninit(m_sensor_index);
  AAA_TRACE_END_D;

  // stop flash
  AAA_TRACE_D("controlFlashOnOff");
  m_flash_policy.SetStage(kNoFlashStage);
  controlFlashOnOff(STROBE_FLASH_OFF);
  AAA_TRACE_END_D;

  // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom) {
    AAA_TRACE_D("hal3a_custom->uninit");
    m_hal3a_custom->uninit();
    AAA_TRACE_END_D;
  }
#endif

  m_ori_provider = nullptr;

  HAL_LLSD0("-");
  AAA_TRACE_END_D;
  return;
}

int32_t Hal3ANode::sync2ASetting(
    uint64_t request_id,
    const v1_0::mtk_hal3a_metaset& r_hal3a_metaset) {
  HAL_LLSD1("+ (#%#lx/#%d)", request_id, (int32_t)request_id);

  mtk_sync3a_control_info r_sync3a_control_info = {};
  r_sync3a_control_info.sync3a_scenario = kSYNC3A_SCENARIO_OFFLINE_SYNC;
  r_sync3a_control_info.request_number = (request_id & 0xFFFFFFFF);
  m_sync2aSetting_request_id = r_sync3a_control_info.request_number;
  m_meta_helper.convertToStereoRequest(r_hal3a_metaset, NULL,
                                       &r_sync3a_control_info);
  m_Sync3AFlowCtrl->Sync2ASetting(m_sensor_index, r_sync3a_control_info,
                                  r_sync3a_control_info.request_number);
  m_hal3a->Sync2ASetting(r_sync3a_control_info);

  // multi-cam need to force update
  mtk_3a_result& r_3a_result = m_frameinfomgr.get3AResultBuffer();

  // get result from 3A, Because af need to update to lens driver
  m_hal3a->GetResultForceUpdate(RequestId::kUseOfflineSyncId, r_3a_result,
                                true);

  // set lens position
  mtk_af_result& af_result = r_3a_result.af_result;
  m_peripheral_ctrl->NotifyEvent(IPeripheralController::kFocusMove,
                                 af_result.lens_position,
                                 0, 0, 0);
  if (m_ois_update_af_dac)
    m_peripheral_ctrl->NotifyEvent(
      IPeripheralController::kSetFocusPositionToOis,
      af_result.lens_position, 0, 0, 0);

  m_frameinfomgr.updateLatestFinished(r_3a_result);

  // print log
  char last_frm_debug_log[200];
  int32_t last_frm_debug_length =
      snprintf(last_frm_debug_log, sizeof(last_frm_debug_log),
               "LastFrmInfo(ReqNum:#%#lx(#%d),frm_3a_stt:#%#lx)",
               r_3a_result.request_id, (int32_t)r_3a_result.request_id,
               r_3a_result.request_id);
  if (last_frm_debug_length < 0) {
    HAL_LLSW1("snprintf error(%s)", strerror(errno));
  }

  char buf[64] = "";
  std::string slave_list;
  uint32_t v_slave_idx_size = r_sync3a_control_info.v_slave_idx.size();
  if (v_slave_idx_size > 0) {
    for (std::vector<uint32_t>::const_iterator it =
             r_sync3a_control_info.v_slave_idx.begin();
         it != r_sync3a_control_info.v_slave_idx.end(); it++) {
      int32_t ret = snprintf(buf, sizeof(buf), "%d", *it);
      if (ret < 0) {
        HAL_LLSW1("snprintf error(%s)", strerror(errno));
      }
      slave_list += std::string(buf);
    }
  }
  char multi_cam_debug_log[200];
  int32_t multi_cam_debug_length = snprintf(
      multi_cam_debug_log, sizeof(multi_cam_debug_log),
      "HandleMultiCamReq(ReqNum:#%#lx(#%d),scenario:%d,PreM:%d,PreS:%lu/"
      "%s,sync2a:%d,syncaf:%d,synchw:%d)",
      (uint64_t)r_sync3a_control_info.request_number,
      r_sync3a_control_info.request_number,
      r_sync3a_control_info.sync3a_scenario, r_sync3a_control_info.master_idx,
      r_sync3a_control_info.v_slave_idx.size(), slave_list.c_str(),
      r_sync3a_control_info.sync2a_mode, r_sync3a_control_info.syncaf_mode,
      r_sync3a_control_info.synchw_mode);
  if (multi_cam_debug_length < 0)
    HAL_LLSW1("snprintf error(%s)", strerror(errno));

  HAL_LLSD1("- %s, %s, af_result(lens_pos:%d,focus_pos:%d)",
            multi_cam_debug_log, last_frm_debug_log, af_result.lens_position,
            af_result.ozoom_param.focus_target);

  return 0;
}

int32_t Hal3ANode::getSerialPrefix() {
  int32_t ret = m_prefix.fetch_add(1, std::memory_order_relaxed);
  // HAL_LLSD1("Prefix %x is returned", ret);

  return ret;
}

int32_t Hal3ANode::notifyAbnormalFrmID(int64_t /*abnormalID*/) {
  return 0;
}

int64_t Hal3ANode::getLatestSettingID() {
  int64_t ret = m_latest_setting_id;
  HAL_LLSD1("latest setting id:%lx is returned", ret);

  return ret;
}

void Hal3ANode::getAETableLog(void* ae_exposure_table,
                                     uint32_t exp_table_size,
                                     char* tablelogbuffer,
                                     int tablelogsize) const {
  if (ae_exposure_table != nullptr) {
    if (!memset(tablelogbuffer, 0, tablelogsize))
      HAL_LLSE1("memset error");
    char tmpString[128] = {"\0"};

    if (exp_table_size == sizeof(ae_exposure_setting_table)) {
      auto* ae_exp_table =
          reinterpret_cast<ae_exposure_setting_table*>(ae_exposure_table);

      if (snprintf(tmpString, sizeof(tmpString), "exp_cnt:%d ",
                   ae_exp_table->cnt) < 0) {
        HAL_LLSE1("snprintf error");
      }

      if (!strncat(tablelogbuffer, tmpString,
              tablelogsize - strlen(tablelogbuffer) - 1))
        HAL_LLSE1("strncat error");
      const char* exp_mode[] = {"_vvle", "_vle", "_lle", "_le",  "_ne",
                          "_me",   "_se",  "_sse", "_vse", "_vvse"};
      for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
        if (ae_exp_table->table[i].mode <= 0)
          continue;
        if (!memset(tmpString, 0, sizeof(char) * 128))
          HAL_LLSE1("memset error");
        if (snprintf(tmpString, sizeof(tmpString),
                     "exp%s:%ld afe%s:%d isp%s:%d ", exp_mode[i],
                     ae_exp_table->table[i].exposure_ns, exp_mode[i],
                     ae_exp_table->table[i].afe_gain, exp_mode[i],
                     ae_exp_table->table[i].isp_gain) < 0) {
          HAL_LLSE1("snprintf error");
        }
        if (!strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1))
          HAL_LLSE1("strncat error");
      }
    }
  }
}

void Hal3ANode::GetMultiWBRemapping(mtk_wb_remap_info& r_wb_remap_info,
                                    NSCam::IMetadata* p_Bss_imeta) {
  AWB_DEBUG_INFO_T* exif_info = nullptr;
  IMetadata exif_meta;
  NSCam::IMetadata::Memory aaa_exif_mem;
  AAA_DEBUG_INFO2_T* aaa_exif = nullptr;
  if (!NSCam::IMetadata::getEntry<NSCam::IMetadata>(
       p_Bss_imeta, MTK_3A_EXIF_METADATA, exif_meta)) {
    HAL_LLSE1("No MTK_3A_EXIF_METADATA in bss_hal_meta_in");
  } else if (!NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
             &exif_meta, MTK_3A_EXIF_DBGINFO_ISP_DATA, aaa_exif_mem)) {
    HAL_LLSE1("No MTK_3A_EXIF_DBGINFO_ISP_DATA in MTK_3A_EXIF_METADATA");
  } else if (aaa_exif_mem.size() != sizeof(AAA_DEBUG_INFO2_T)) {
    HAL_LLSE1("aaa_exif_mem size mismatch memory/struct(%zu, %zu)",
              aaa_exif_mem.size(), sizeof(AAA_DEBUG_INFO2_T));
  } else {
    aaa_exif = reinterpret_cast<AAA_DEBUG_INFO2_T*>(
                                aaa_exif_mem.editArray());
    exif_info = &(aaa_exif->rAWBDebugInfo);
  }

  v1_0::mtk_wb_remap_out out =
                  m_hal3a->GetMultiWBRemapping(r_wb_remap_info, exif_info);

  NSCam::IMetadata::setEntry<NSCam::IMetadata::Memory>(
                    &exif_meta, MTK_3A_EXIF_DBGINFO_ISP_DATA, aaa_exif_mem);
  NSCam::IMetadata::setEntry<NSCam::IMetadata>(
                    p_Bss_imeta, MTK_3A_EXIF_METADATA, exif_meta);

  IMetadata::Memory awb_buffer;
  int awb_size = static_cast<int>(sizeof(mtk::isphal::UserSettingAwb));
  awb_buffer.resize(awb_size);
  if (awb_buffer.editArray() != nullptr) {
    if (!memcpy(reinterpret_cast<void*>(awb_buffer.editArray()),
          &(out), awb_size))
      HAL_LLSE1("memcpy error");
  }
  IMetadata::setEntry<IMetadata::Memory>(
                      p_Bss_imeta, MTK_ISP_AWB_GAIN, awb_buffer);
  std::string input;
  std::string output;
  for (int i = 0; i < 39; ++i) {
    input += std::to_string(r_wb_remap_info.bss_debug_info[i]);
    input += '/';
    output += std::to_string(out.bss_debug_info[i]);
    output += '/';
  }

  HAL_LLSD1("wb_remap_info: hdr_en:%d, sensor_idx:%d, se_iso:%d, se_shutter:%d,"
            "ne_iso:%d, ne_shutter:%d, bit_depth%d, awbgain(%d/%d/%d),"
            "bss_debug_info(%s) remap_out: awbgain(%d/%d/%d), bss_debug_info("
            "%s)", r_wb_remap_info.hdr_en,
            r_wb_remap_info.sensor_idx, r_wb_remap_info.sensor_idx,
            r_wb_remap_info.se_shutter, r_wb_remap_info.ne_iso,
            r_wb_remap_info.ne_shutter, r_wb_remap_info.bit_depth,
            r_wb_remap_info.bss_awbgain_r, r_wb_remap_info.bss_awbgain_g,
            r_wb_remap_info.bss_awbgain_b, input.c_str(), out.bss_awbgain_r,
            out.bss_awbgain_g, out.bss_awbgain_b, output.c_str());
}

void Hal3ANode::collectCustomResult(const mtk_3a_result& r_3a_result,
    mtk_3a_result_custom& r_3a_result_custom) {
    // [3AHAL Customize plug-in]
#if HAL3A_CUSTOM_FLOW == 1
  if (m_hal3a_custom) {
    r_3a_result_custom.p_ae_output_info_custom =
        r_3a_result.ae_result.p_ae_output_info_custom;
    r_3a_result_custom.p_awb_output_info_custom =
        r_3a_result.awb_result.p_awb_output_info_custom;
    r_3a_result_custom.p_af_output_info_custom =
        r_3a_result.af_result.p_af_output_info_custom;
    r_3a_result_custom.p_flash_output_info_custom =
        r_3a_result.flash_result.p_flash_output_info_custom;
    r_3a_result_custom.p_flicker_output_info_custom =
        r_3a_result.flk_result.p_flicker_output_info_custom;
    r_3a_result_custom.p_af_assist_output_info_custom =
        r_3a_result.afasst_result.p_af_assist_output_info_custom;
    r_3a_result_custom.p_lsc_output_info_custom =
        r_3a_result.shading_result.p_lsc_output_info_custom;
    r_3a_result_custom.p_ir_output_info_custom =
        r_3a_result.ir_result.p_ir_output_info_custom;
    r_3a_result_custom.p_ai3a_output_info_custom =
        r_3a_result.ai3a_result.p_ai3a_output_info_custom;
    r_3a_result_custom.p_tone_output_info_custom =
        r_3a_result.tone_result.p_tone_output_info_custom;
    r_3a_result_custom.p_sensor_output_info_custom =
        r_3a_result.sensor_result.p_sensor_output_info_custom;
  }
#endif
}

void Hal3ANode::MeUtil::Start(const uint32_t sensor_index) {
  m_sensor_index = sensor_index;
  // delay ME register until first real request
  // because sometimes SFP uninit too late
  // _Start();
}

void Hal3ANode::MeUtil::_Start() {
  if (!m_is_start_up) {
    std::function<void(MENotifyEvent)> fn_me_callback = [&](MENotifyEvent evt) {
      switch (evt.eType) {
        case ME_NOTIFY_WAIT_FINISH: {
          HAL_LLSD1("[%s] MeUtil stop not finished yet,"\
                    " will force to unregister!", __FUNCTION__);
          m_is_notify_to_stop = true;
        } break;
        default:
          HAL_LLSD1("[%s] !!warn: unknown evt(%d)", __FUNCTION__, evt.eType);
      }
    };
    m_sp_me_cli =
        MECli::createInstance(m_user.c_str(), m_sensor_index, fn_me_callback);
    bool ret = MECli::registerME(m_sp_me_cli);
    if (ret) {
      m_is_start_up = true;
      HAL_LLSI1("[MeUtil] MECli start up");
    } else {
      m_sp_me_cli = nullptr;
      HAL_LLSI1("[MeUtil] MECli is not ready!");
    }
  }
}

void Hal3ANode::MeUtil::Stop() {
  _Stop();
}

void Hal3ANode::MeUtil::_Stop() {
  if (m_is_start_up) {
    m_is_start_up = false;
    m_me_result = {};
    MECli::unregisterME(m_sp_me_cli);
    m_sp_me_cli = nullptr;
    HAL_LLSI1("[MeUtil] MECli has stopped");
  }
}

void Hal3ANode::MeUtil::AcquireMeData(mtk_me_result& result) {
  _Start();
  if (!m_is_start_up) {
    return;
  }
  m_me_result = m_sp_me_cli->acquire();
  {
    result.is_valid = m_me_result.valid;
    if (m_me_result.valid) {
      result.mag_num = m_me_result.frameNo;
      result.time_stamp = m_me_result.timestamp;
      {  // Assign buffer info
        auto func = [](mtk_me_buf_info& left, IImageBuffer* right) -> void {
          if (right != nullptr) {
            left.p_buf = reinterpret_cast<void*>(right->getBufVA(0));
            left.fd = right->getFD();
            left.buf_size = right->getBufSizeInBytes(0);
            left.buf_strides = right->getBufStridesInPixel(0);
            left.data_width = right->getImgSize().w;
            left.data_height = right->getImgSize().h;
          }
          return;
        };
        func(result.pReserved_1, m_me_result.pReserved_1);
        func(result.pReserved_3, m_me_result.pReserved_3);
        func(result.pReserved_2, m_me_result.pReserved_2);
        func(result.pReserved_4, m_me_result.pReserved_4);
        func(result.pReserved_5, m_me_result.pReserved_5);
      }
    }
  }
}

void Hal3ANode::MeUtil::ReleaseMeData() {
  if (!m_is_start_up) {
    return;
  }
  m_sp_me_cli->release(m_me_result);
  if (m_is_notify_to_stop.load()) {
    m_is_notify_to_stop = false;
    _Stop();
  }
}

}  // namespace hal3a
}  // namespace mtk
