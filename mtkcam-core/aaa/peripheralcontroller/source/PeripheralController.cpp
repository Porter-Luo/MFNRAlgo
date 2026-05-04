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
#define LOG_TAG "PeripheralController"

#include <peripheralcontroller/source/PeripheralController.h>
#include <common/include/3a_hal_log.h>
// trace
#include <aaa_trace.h>
#include <mtkcam-interfaces/def/PriorityDefs.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <array>
#include <string>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <HfSensorIo.h>
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"

#include "MTKGyro.h"

using NSCam::Utils::SENSOR_TYPE_ACCELERATION;
using NSCam::Utils::SENSOR_TYPE_GYRO;
using NSCam::Utils::SENSOR_TYPE_LIGHT;
using NSCam::Utils::SENSOR_TYPE_ALS;
using NSCam::Utils::SENSOR_TYPE_FLICKER_DET;
using NSCam::Utils::SENSOR_TYPE_RGBW_DATA;
using NSCam::Utils::SENSOR_TYPE_ALS_FRONT;
using NSCam::Utils::SENSOR_TYPE_FLICKER_FRONT;
using NSCam::Utils::SENSOR_TYPE_RGBW_FRONT;
using NSCam::Utils::SENSOR_TYPE_SOIS_WIDE_DATA;
using NSCam::Utils::SENSOR_TYPE_SOIS_TELE_DATA;
using NSCam::Utils::SENSOR_TYPE_SOIS_ULTRA_WIDE_DATA;
using NSCam::Utils::SENSOR_TYPE_SOIS_ULTRA_TELE_DATA;
using NSCam::Utils::SensorData;
using NSCam::Utils::SensorProvider;

using std::make_shared;
using std::map;
using std::shared_ptr;
using std::string;
using std::vector;

#define PERIPHERAL_TIMEBOMB(_literalTag, _dispatchKey...) \
  uint32_t _timeout = 5000;                               \
  auto bomb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(           \
        NSCam::Utils::ULog::MOD_HAL3A_BASIC,              \
        _literalTag, 1000, _timeout, _timeout, _dispatchKey);
//

#define MY_INST_T map<uint32_t, shared_ptr<mtk::hal3a::PeripheralController>>
static MY_INST_T g_multiton;

namespace mtk {
namespace hal3a {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of IPeripheralController
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
static std::mutex g_instance_lock = {};
std::shared_ptr<IPeripheralController> IPeripheralController::GetInstance(
    uint32_t sensor_idx) {
  std::lock_guard<std::mutex> autoLock(g_instance_lock);
  auto iter = g_multiton.find(sensor_idx);
  if (iter != g_multiton.end()) {
    return iter->second;
  } else {
    g_multiton[sensor_idx] =
        make_shared<mtk::hal3a::PeripheralController>(sensor_idx);
    return g_multiton[sensor_idx];
  }
}

const std::array<SensorStaticInfo, kMaxSensorCnt>&
IPeripheralController::GetSensorStaticInfoArray() {
  setTraceLevel();
  AAA_TRACE_D("PeripheralController::GetSensorStaticInfoArray");
  static std::once_flag flag;
  static std::array<SensorStaticInfo, kMaxSensorCnt> gSensorInfoArray = {};

  NSCam::IHalSensorList* const pHalSensorList = NSCam::IHalSensorList::get();
  if (pHalSensorList) {
    call_once(flag, [&] {
      auto cnt = pHalSensorList->queryNumberOfSensors();
      for (uint32_t i = 0; i < cnt; ++i) {
        // Query sensor static info
        auto phyDeviceId = pHalSensorList->sensorIdx2PhyDeviceId(i);
        uint32_t devId = pHalSensorList->querySensorDevIdx(phyDeviceId);
        NSCam::SensorStaticInfo s;
        pHalSensorList->querySensorStaticInfo(devId, &s);
        uint32_t sensorId = s.sensorDevID;
        uint32_t orientation = (s.facingDirection == 0) ? kRear : kFront;
        uint32_t module_id = 0;
        // Query module id from EEProm
        CamCalDrvBase* cal_drv = CamCalDrvBase::createInstance();
        if (cal_drv) {
          CAM_CAL_PART_NUM_STRUCT partnum_data;
          auto result = cal_drv->GetCamCalCalDataV2(
              devId, CAMERA_CAM_CAL_DATA_PART_NUMBER,
              reinterpret_cast<void*>(&partnum_data),
              sizeof(CAM_CAL_PART_NUM_STRUCT));
          if (result == CAM_CAL_ERR_NO_ERR) {
            module_id =
                (partnum_data.PartNumber[1] << 8) + partnum_data.PartNumber[0];
          }
        } else {
          HAL_LLD0("CamCalDrvBase create fail !");
        }
        // Update info
        gSensorInfoArray.at(phyDeviceId) = {.index = i,
                                  .dev_id = devId,
                                  .sensor_id = s.sensorDevID,
                                  .module_id = module_id,
                                  .orientation = orientation,
                                  .info = s};
        HAL_LLD0(
            "idx(%d): dev(%d), sensorId(%d), moduleId(%d), orientation(%d)", i,
            devId, sensorId, module_id, orientation);
      }
    });
  } else {
    HAL_LLE0("MAKE_HalSensorList fail !");
  }
  AAA_TRACE_END_D;
  return gSensorInfoArray;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implement of PeripheralController
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

PeripheralController::PeripheralController(uint32_t sensor_idx)
    : m_sensor_index(sensor_idx),
      m_sensor_dev(0),
      m_sensor_id(0),
      m_module_id(0),
      m_vcm_drv(VCMDrv::GetInstance(sensor_idx)),
      m_ois_drv(OISDrv::GetInstance(sensor_idx)),
      m_ozoom_drv(OzoomDrv::GetInstance(sensor_idx)),
      m_tof_drv(TOFDrv::GetInstance(sensor_idx)),
      m_ircut_drv(IRCUTDrv::GetInstance(sensor_idx)),
      m_strobe_hal(StrobeHal::getInstance(sensor_idx)),
      m_cal_drv(CamCalDrvBase::createInstance()),
      m_nvram_drv(&NvBufUtil::getInstance()),
      m_cculog_drv(NSCcuIf::ICcuMgrExt::createInstance("peripheralctrl")),
      m_lock(),
      m_stage(kStageNone),
      m_ois_enable(false),
      m_ois_type(SENSOR_TYPE_SOIS_WIDE_DATA) {
        auto& info_ar = IPeripheralController::GetSensorStaticInfoArray();
        m_sensor_dev = info_ar.at(m_sensor_index).dev_id;
        m_sensor_id = info_ar.at(m_sensor_index).sensor_id;
        m_module_id = info_ar.at(m_sensor_index).module_id;
        m_GyroMVProvider =
          NSCam::Utils::GyroMVProvider::createInstance(LOG_TAG);
      }

PeripheralController::~PeripheralController() {
  HAL_LLSD0("PeripheralCtrller dtor");
}

int32_t PeripheralController::notifyPowerOn() {
  // Wait power off finish
  {
    std::unique_lock<std::mutex> autoLock(m_lock);
    if (m_stage == kStageNotifyPwrOff) {
      HAL_LLSD0("wait notifyPowerOff...");
      m_thread.WaitJobDone();
    }
  }
  // Start notifyPowerOn
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kStageNone)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage);
    return -1;
  }
  HAL_LLSI0("+");
  m_stage = kStageNotifyPwrOn;
  //
  m_thread.Start("PeripheralCtrl_Life", NICE_CAMERA_3A_MAIN);
  m_thread.AddJob([&]() {
    Init();
    Start();
    m_stage = kStageStart;
    HAL_LLSI0("notifyPowerOn -");
  });
  return 0;
}

int32_t PeripheralController::notifyPowerOff() {
  // Wait power on finish
  {
    std::unique_lock<std::mutex> autoLock(m_lock);
    if (m_stage == kStageNotifyPwrOn) {
      HAL_LLSI0("wait notifyPowerOn...");
      m_thread.WaitJobDone();
    }
  }
  // Start notifyPowerOff
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kStageStart)) {
    HAL_LLSW0("stage(%d) is not allowed !", m_stage);
    return -1;
  }
  Stop();
  Uninit();
  m_thread.Stop();
  m_stage = kStageNone;
  HAL_LLSI0("-");
  return 0;
}

int32_t PeripheralController::Init() {
  setTraceLevel();
  AAA_TRACE_D("PeripheralController::Init");
  HAL_LLSI0("+ idx(%d), dev(%d), sensor_id(%d), module_id(%d)",
            m_sensor_index, m_sensor_dev, m_sensor_id,
            m_module_id);

  if (m_vcm_drv) {
    AAA_TRACE_D("vcm_drv->Init");
    PERIPHERAL_TIMEBOMB("Vcm Timeout: Init", "Hal3A");
    m_vcm_drv->Init(m_sensor_id, m_module_id);
    HAL_LLSD1("Vcm Init Done");
    AAA_TRACE_END_D;
  }
  if (m_ois_drv) {
    AAA_TRACE_D("ois_drv->Init");
    PERIPHERAL_TIMEBOMB("Ois Timeout: Init", "Hal3A");
    m_ois_drv->Init(m_sensor_id, m_module_id);
    HAL_LLSD1("Ois Init Done");
    AAA_TRACE_END_D;
  }
  if (m_ozoom_drv) {
    AAA_TRACE_D("ozoom_drv->Init");
    PERIPHERAL_TIMEBOMB("Ozoon Timeout: Init", "Hal3A");
    m_ozoom_drv->Init(m_sensor_id, m_module_id);
    HAL_LLSD1("Ozoom Init Done");
    AAA_TRACE_END_D;
  }
  if (m_tof_drv) {
    AAA_TRACE_D("tof_drv->Init");
    PERIPHERAL_TIMEBOMB("Tof Timeout: Init", "Hal3A");
    m_tof_drv->Init();
    HAL_LLSD1("Tof Init Done");
    AAA_TRACE_END_D;
  }
  if (m_ircut_drv) {
    AAA_TRACE_D("ircut_drv->Init");
    PERIPHERAL_TIMEBOMB("Ircut Timeout: Init", "Hal3A");
    m_ircut_drv->Init(m_sensor_id, m_module_id);
    HAL_LLSD1("Ircut Init Done");
    AAA_TRACE_END_D;
  }
  if (m_strobe_hal) {
    AAA_TRACE_D("strobe_hal->init");
    PERIPHERAL_TIMEBOMB("Strobe Timeout: Init", "Hal3A");
    m_strobe_hal->init();
    HAL_LLSD1("Strobe Init Done");
    AAA_TRACE_END_D;
  }
  if (m_nvram_drv) {
    AAA_TRACE_D("nvram_drv->storeSensorModuleID");
    PERIPHERAL_TIMEBOMB("Nvram Timeout: Init", "Hal3A");
    m_nvram_drv->storeSensorModuleID(m_sensor_dev, m_module_id);
    HAL_LLSD1("Nvram Init Done");
    AAA_TRACE_END_D;
  }
  if (m_cculog_drv) {
    AAA_TRACE_D("cculog_drv->ccuBoot");
    PERIPHERAL_TIMEBOMB("Cculog Timeout: Init", "Hal3A");
    m_cculog_drv->ccuBoot();
    HAL_LLSD1("Cculog Init Done");
    AAA_TRACE_END_D;
  }
  //
  auto ois_modes = NSCam::Feature::EISCache::getInstance()->getOisMode();
  switch (ois_modes[m_sensor_index]) {
    case MTK_EIS_FEATURE_SOIS_WIDE:
      m_ois_type = SENSOR_TYPE_SOIS_WIDE_DATA;
      break;
    case MTK_EIS_FEATURE_SOIS_ULTRA_WIDE:
      m_ois_type = SENSOR_TYPE_SOIS_ULTRA_WIDE_DATA;
      break;
    case MTK_EIS_FEATURE_SOIS_TELE:
      m_ois_type = SENSOR_TYPE_SOIS_TELE_DATA;
      break;
    case MTK_EIS_FEATURE_SOIS_ULTRA_TELE:
      m_ois_type = SENSOR_TYPE_SOIS_ULTRA_TELE_DATA;
      break;
    default:
      m_ois_type = SENSOR_TYPE_SOIS_WIDE_DATA;
      HAL_LLSW0("Unknown OIS Mode(%d)", ois_modes[m_sensor_index]);
  }
  //
  HAL_LLSI0("- done");
  AAA_TRACE_END_D;
  return 0;
}

int32_t PeripheralController::Uninit() {
  setTraceLevel();
  AAA_TRACE_D("PeripheralController::Uninit");
  HAL_LLSI0("+");
  if (m_vcm_drv) {
    AAA_TRACE_D("vcm_drv->Uninit");
    m_vcm_drv->Uninit();
    AAA_TRACE_END_D;
  }
  if (m_ois_drv) {
    AAA_TRACE_D("ois_drv->Uninit");
    m_ois_drv->Uninit();
    AAA_TRACE_END_D;
  }
  if (m_ozoom_drv) {
    AAA_TRACE_D("ozoom_drv->Uninit");
    m_ozoom_drv->Uninit();
    AAA_TRACE_END_D;
  }
  if (m_tof_drv) {
    AAA_TRACE_D("tof_drv->Uninit");
    m_tof_drv->Uninit();
    AAA_TRACE_END_D;
  }
  if (m_ircut_drv) {
    AAA_TRACE_D("ircut_drv->Uninit");
    m_ircut_drv->Uninit();
    AAA_TRACE_END_D;
  }
  if (m_strobe_hal) {
    AAA_TRACE_D("strobe_hal->uninit");
    m_strobe_hal->uninit();
    AAA_TRACE_END_D;
  }
  if (m_cculog_drv) {
    AAA_TRACE_D("cculog_drv->ccuShutdown");
    m_cculog_drv->ccuShutdown();
    AAA_TRACE_END_D;
  }
  //
  HAL_LLSI0("- done");
  AAA_TRACE_END_D;
  return 0;
}

int32_t PeripheralController::Start() {
  setTraceLevel();
  AAA_TRACE_D("PeripheralController::Start");
  HAL_LLSI0("+");
  if (m_strobe_hal) {
    m_strobe_hal->start();
  }
  {
    std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
    auto& inst = m_sensor_provider.inst;
    if (!inst) {
      inst = SensorProvider::createInstance(LOG_TAG);
      inst->enableSensor(SENSOR_TYPE_GYRO, 30);
      inst->enableSensor(SENSOR_TYPE_ACCELERATION, 30);
      inst->enableSensor(SENSOR_TYPE_LIGHT, 20);
      inst->enableSensor(SENSOR_TYPE_ALS, 5);
      inst->enableSensor(SENSOR_TYPE_ALS_FRONT, 5);
      inst->enableSensor(SENSOR_TYPE_FLICKER_DET, 30);
      inst->enableSensor(SENSOR_TYPE_FLICKER_FRONT, 30);
      inst->enableSensor(SENSOR_TYPE_RGBW_DATA, 30);
      inst->enableSensor(SENSOR_TYPE_RGBW_FRONT, 30);
    }
  }
  m_GyroMVProvider =
          NSCam::Utils::GyroMVProvider::createInstance(LOG_TAG);
  //
  HAL_LLSI0("- done.");
  AAA_TRACE_END_D;
  return 0;
}

int32_t PeripheralController::Stop() {
  setTraceLevel();
  AAA_TRACE_D("PeripheralController::Stop");
  HAL_LLSI0("+");
  if (m_strobe_hal) {
    m_strobe_hal->stop();
  }
  {
    std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
    auto& inst = m_sensor_provider.inst;
    if (inst) {
      inst->disableSensor(SENSOR_TYPE_GYRO);
      inst->disableSensor(SENSOR_TYPE_ACCELERATION);
      inst->disableSensor(SENSOR_TYPE_LIGHT);
      inst->disableSensor(SENSOR_TYPE_ALS);
      inst->disableSensor(SENSOR_TYPE_ALS_FRONT);
      inst->disableSensor(SENSOR_TYPE_FLICKER_DET);
      inst->disableSensor(SENSOR_TYPE_FLICKER_FRONT);
      inst->disableSensor(SENSOR_TYPE_RGBW_DATA);
      inst->disableSensor(SENSOR_TYPE_RGBW_FRONT);
      inst = nullptr;
    }
  }
  m_ois_enable = false;
  m_GyroMVProvider = nullptr;
  //
  HAL_LLSI0("- done");
  AAA_TRACE_END_D;
  return 0;
}

void PeripheralController::NotifyEvent(MtkNotifyEventId notify_event_id,
                                       intptr_t arg0,
                                       intptr_t arg1,
                                       intptr_t arg2,
                                       intptr_t arg3) {
  // Wait power on finish
  {
    std::unique_lock<std::mutex> autoLock(m_lock);
    if (m_stage == kStageNotifyPwrOn) {
      AAA_TRACE_D("PeripheralController::wait notifyPowerOn");
      HAL_LLSI0("wait notifyPowerOn...");
      m_thread.WaitJobDone();
      AAA_TRACE_END_D;
    }
  }
  // Start NotifyEvent
  {
    std::lock_guard<std::mutex> autoLock(m_lock);
    if (!(m_stage == kStageStart)) {
      HAL_LLSW0("stage(%d) is not allowed !", m_stage);
    }
  }

  NotifyEvent_Part1(notify_event_id, arg0, arg1, arg2, arg3);
  NotifyEvent_Part2(notify_event_id, arg0, arg1, arg2, arg3);
}

void PeripheralController::NotifyEvent_Part1(MtkNotifyEventId notify_event_id,
                                       intptr_t arg0,
                                       intptr_t arg1,
                                       intptr_t arg2,
                                       intptr_t arg3) {
  // These control should be re-entry
  switch (notify_event_id) {
    case kSetInitFocusPos: {
      if (m_vcm_drv) {
        int32_t i4position = static_cast<int32_t>(arg0);
        m_vcm_drv->SetInitFocusPos(i4position);
      }
    } break;
    case kFocusMove: {
      if (m_vcm_drv) {
        PERIPHERAL_TIMEBOMB("Vcm Timeout: SetFocusPosition", "Hal3A");
        int32_t i4position = static_cast<int32_t>(arg0);
        m_vcm_drv->SetFocusPosition(i4position);
      }
      if (m_ozoom_drv && arg1) {
        PERIPHERAL_TIMEBOMB("Ozoom Timeout: SetOzoomParameter", "Hal3A");
        m_ozoom_drv->SetOzoomParameter(
            reinterpret_cast<OpticalZoomParameter*>(arg1));
      }
    } break;
    case kGetFocusInfo: {
      if (m_vcm_drv && arg0) {
        PERIPHERAL_TIMEBOMB("Vcm Timeout: GetFocusInformation", "Hal3A");
        m_vcm_drv->GetFocusInformation(
            reinterpret_cast<VcmFocusInformation*>(arg0));
      }
      if (m_ozoom_drv && arg1) {
        PERIPHERAL_TIMEBOMB("Ozoom Timeout: GetOzoomInformation", "Hal3A");
        m_ozoom_drv->GetOzoomInformation(
            reinterpret_cast<OpticalZoomInformation*>(arg1));
      }
    } break;
    case kSetFocusPositionToOis: {
      PERIPHERAL_TIMEBOMB("Ois Timeout: SetFocusPositionToOis", "Hal3A");
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0) {
        if (!m_ois_enable && inst->isEnabled(m_ois_type)) {
          m_ois_enable = true;
          HAL_LLSI1("OIS is ready!");
        }
        if (m_ois_enable) {
          custom_cmd cmd;
          int32_t af_dac = static_cast<int32_t>(arg0);
          memset(&cmd, 0, sizeof(cmd));
          cmd.command = 130;
          cmd.data[0] = af_dac * 4;
          cmd.tx_len = sizeof(af_dac);
          cmd.rx_len = 0;
          inst->customCmd(m_ois_type, reinterpret_cast<void*>(&cmd));
        }
      }
    } break;
    case kIsAfSupported: {
      if (m_vcm_drv && arg0) {
        PERIPHERAL_TIMEBOMB("Vcm Timeout: IsVcmSupported", "Hal3A");
        int32_t is_supported =
            m_vcm_drv->IsVcmSupported(m_sensor_id, m_module_id);
        *(reinterpret_cast<bool*>(arg0)) = static_cast<bool>(is_supported);
      }
      if (m_ozoom_drv && arg1) {
        PERIPHERAL_TIMEBOMB("Ozoom Timeout: IsOpticalZoomSupported", "Hal3A");
        int32_t is_ozoom_supported =
            m_ozoom_drv->IsOpticalZoomSupported(m_sensor_id, m_module_id);
        *(reinterpret_cast<bool*>(arg1)) =
            static_cast<bool>(is_ozoom_supported);
      }
      if (m_vcm_drv && arg2) {
        m_vcm_drv->GetDriverCapability(
            reinterpret_cast<VcmDriverCapability*>(arg2));
      }
    } break;
    case kIsIrcutSupported: {
      if (m_ircut_drv && arg0) {
        PERIPHERAL_TIMEBOMB("Ircut Timeout: IsIrcutSupported", "Hal3A");
        int32_t is_supported =
            m_ircut_drv->IsIrcutSupported(m_sensor_id, m_module_id);
        *(reinterpret_cast<bool*>(arg0)) = static_cast<bool>(is_supported);
      }
    } break;
    case kGetOisInfo: {
      if (m_ois_drv && arg0) {
        PERIPHERAL_TIMEBOMB("Ois Timeout: GetOisInfo", "Hal3A");
        m_ois_drv->GetOisInfo(reinterpret_cast<OisInfo*>(arg0));
      }
    } break;
    case kOisOnOff: {
      if (m_ois_drv) {
        PERIPHERAL_TIMEBOMB("Ois Timeout: EnableOis", "Hal3A");
        int32_t enable = static_cast<int32_t>(arg0);
        m_ois_drv->EnableOis(enable);
      }
    } break;
    case kSetOisCfgData: {
      if (m_ois_drv && arg0) {
        PERIPHERAL_TIMEBOMB("Ois Timeout: SetOisCfgData", "Hal3A");
        m_ois_drv->SetOisCfgData(reinterpret_cast<OisCfgData*>(arg0));
      }
    } break;
    case kSetOisParams: {
      if (m_ois_drv && arg0) {
        PERIPHERAL_TIMEBOMB("Ois Timeout: SetOisParams", "Hal3A");
        m_ois_drv->SetOisParams(reinterpret_cast<OisParams*>(arg0));
      }
    } break;
    case kNotifyOisStreamOn: {
      if (m_ois_drv) {
        PERIPHERAL_TIMEBOMB("Ois Timeout: OisNotifyStreamOn", "Hal3A");
        m_ois_drv->NotifyStream(1);
      }
    } break;
    case kNotifyOisStreamOff: {
      if (m_ois_drv) {
        PERIPHERAL_TIMEBOMB("Ois Timeout: OisNotifyStreamOff", "Hal3A");
        m_ois_drv->NotifyStream(0);
      }
    } break;
    case kNotifyVcmStreamOn: {
      if (m_vcm_drv) {
        PERIPHERAL_TIMEBOMB("Vcm Timeout: VcmNotifyStreamOn", "Hal3A");
        m_vcm_drv->NotifyStreamOn();
      }
    } break;
    case kNotifyVcmStreamOff: {
      if (m_vcm_drv) {
        PERIPHERAL_TIMEBOMB("Vcm Timeout: VcmNotifyStreamOff", "Hal3A");
        m_vcm_drv->NotifyStreamOff();
      }
    } break;
    case kDisableSensorProvider: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: DisableSensor", "Hal3A");
        inst->disableSensor(SENSOR_TYPE_GYRO);
        inst->disableSensor(SENSOR_TYPE_ACCELERATION);
        inst->disableSensor(SENSOR_TYPE_ALS);
        inst->disableSensor(SENSOR_TYPE_ALS_FRONT);
        inst->disableSensor(SENSOR_TYPE_FLICKER_DET);
        inst->disableSensor(SENSOR_TYPE_FLICKER_FRONT);
        inst->disableSensor(SENSOR_TYPE_RGBW_DATA);
        inst->disableSensor(SENSOR_TYPE_RGBW_FRONT);
        inst = nullptr;
      }
    } break;
    case kGetOisMv: {
      if (m_GyroMVProvider && arg0) {
        PERIPHERAL_TIMEBOMB("Ois Timeout: GetOisMv", "Hal3A");
        mtk::hal3a::OisMvResult& dis_result =
            *(reinterpret_cast<mtk::hal3a::OisMvResult*>(arg0));
        // Set up ois memory
        dis_result.ois_position_x
            = std::make_shared<std::vector<double>>(
                EIS50_NUM_ROWSLICE * EIS50_NUM_COLSLICE, 0);
        dis_result.ois_position_y
            = std::make_shared<std::vector<double>>(
                EIS50_NUM_ROWSLICE * EIS50_NUM_COLSLICE, 0);
        NSCam::Utils::OisMVResult src_result = {
            .ois_positionX = dis_result.ois_position_x->data(),
            .ois_positionY = dis_result.ois_position_y->data()
        };
        // Query ois data
        m_GyroMVProvider->getLatestOisMV(m_sensor_index, src_result);
        dis_result.frame_timestamp = src_result.frameTs;
      }
    } break;
    case kGetTofInfo: {
      if (m_tof_drv && arg0) {
        PERIPHERAL_TIMEBOMB("Tof Timeout: GetTofInfo", "Hal3A");
        m_tof_drv->GetTofInfo(reinterpret_cast<TofInfo*>(arg0));
      }
    } break;
    case kSetFlashActivity: {
      if (m_strobe_hal) {
        PERIPHERAL_TIMEBOMB("Strobe Timeout: SetFlashActivity", "Hal3A");
        int32_t enable = static_cast<int32_t>(arg0);
        m_strobe_hal->setInCharge(enable);
      }
    } break;
    case kFlashSupport: {
      if (m_strobe_hal && arg0) {
        PERIPHERAL_TIMEBOMB("Strobe Timeout: FlashSupport", "Hal3A");
        int32_t has_hw = 0;
        m_strobe_hal->hasHw(&has_hw);
        *(reinterpret_cast<bool*>(arg0)) = static_cast<bool>(has_hw);
      }
    } break;
    case kGetFlashCapability: {
      if (m_strobe_hal && arg0) {
        PERIPHERAL_TIMEBOMB("Strobe Timeout: GetFlashCapability", "Hal3A");
        m_strobe_hal->getStrobeCap(reinterpret_cast<strobe_drv_cap*>(arg0));
      }
    } break;
    case kGetFlashInfo: {
      if (m_strobe_hal && arg0) {
        PERIPHERAL_TIMEBOMB("Strobe Timeout: GetFlashInfo", "Hal3A");
        m_strobe_hal->getStrobeInfo(reinterpret_cast<strobe_drv_info*>(arg0));
      }
    } break;
    case kFlashSetting: {
      if (m_strobe_hal && arg1) {
        PERIPHERAL_TIMEBOMB("Strobe Timeout: FlashSetting", "Hal3A");
        STROBE_HAL_SCENARIO_ENUM type = (STROBE_HAL_SCENARIO_ENUM)arg0;
        m_strobe_hal->setInfoDuty(type, reinterpret_cast<StrobeHalInfo*>(arg1));
      }
    } break;
    case kFlashInitialDuty: {
      if (m_strobe_hal && arg0) {
        PERIPHERAL_TIMEBOMB("Strobe Timeout: FlashInitialDuty", "Hal3A");
        m_strobe_hal->setInitialDuty(
            reinterpret_cast<strobe_duty_setting*>(arg0));
      }
    } break;
    case kFlashOnOff: {
      if (m_strobe_hal) {
        PERIPHERAL_TIMEBOMB("Strobe Timeout: FlashOnOff", "Hal3A");
        uint32_t enable_mode = static_cast<uint32_t>(arg0);
        STROBE_HAL_SCENARIO_ENUM type = (STROBE_HAL_SCENARIO_ENUM)arg1;
        strobe_drv_info info = {};
        m_strobe_hal->getStrobeInfo(&info);
        if ((info.isOn && enable_mode == STROBE_FLASH_OFF) ||
            (!info.isOn && enable_mode != STROBE_FLASH_OFF)) {
          m_strobe_hal->setOnOff(enable_mode, type);
        }
      }
    } break;
    case kGetCalData: {
      CAMERA_CAM_CAL_TYPE_ENUM cal_enum =
          static_cast<CAMERA_CAM_CAL_TYPE_ENUM>(arg0);
      unsigned int size = 0;
      switch (cal_enum) {
        case CAMERA_CAM_CAL_DATA_MODULE_VERSION:
          size = sizeof(CAM_CAL_MODULE_VERSION_STRUCT);
          break;
        case CAMERA_CAM_CAL_DATA_PART_NUMBER:
          size = sizeof(CAM_CAL_PART_NUM_STRUCT);
          break;
        case CAMERA_CAM_CAL_DATA_SHADING_TABLE:
        case CAMERA_CAM_CAL_DATA_SHADING_TABLE_16_9:
          size = sizeof(CAM_CAL_LSC_DATA_STRUCT);
          break;
        case CAMERA_CAM_CAL_DATA_3A_GAIN:
          size = sizeof(CAM_CAL_2A_DATA_STRUCT);
          break;
        case CAMERA_CAM_CAL_DATA_STEREO_DATA:
          size = sizeof(CAM_CAL_STEREO_DATA_STRUCT);
          break;
        case CAMERA_CAM_CAL_DATA_PDAF:
          size = sizeof(CAM_CAL_PDAF_DATA_STRUCT);
          break;
        case CAMERA_CAM_CAL_DATA_DUMP:
          size = sizeof(CAM_CAL_DATA_STRUCT);
          break;
        case CAMERA_CAM_CAL_DATA_LENS_ID:
          size = sizeof(CAM_CAL_LENS_ID_STRUCT);
          break;
        default:
          HAL_LLSE1("Size of type(%d) is not defined", cal_enum);
          break;
      }
      if (m_cal_drv && arg1) {
        PERIPHERAL_TIMEBOMB("Cal Timeout: GetCalData", "Hal3A");
        int result = 0;
        result = m_cal_drv->GetCamCalCalDataV2(
            m_sensor_dev, cal_enum, reinterpret_cast<void*>(arg1), size);
        if (arg2) {
          *(reinterpret_cast<int32_t*>(arg2)) = result;
        }
      }
    } break;
    case kGetGyroMEBuf: {
      if (m_GyroMVProvider && arg0) {
        PERIPHERAL_TIMEBOMB("Gyro Timeout: GetGyroMEBuf", "Hal3A");
        mtk::hal3a::GyroMvResult& dist_result =
            *(reinterpret_cast<mtk::hal3a::GyroMvResult*>(arg0));
        // Query gyro size info
        uint32_t gyro_mv_size = 0;
        uint32_t gyro_num_size = 0;
        m_GyroMVProvider->queryGyroMVInfo(gyro_mv_size, gyro_num_size);
        // Set up gyro memory
        dist_result.mv =
            std::make_shared<std::vector<uint8_t>>(gyro_mv_size, 0);
        std::vector<uint8_t> sp_gyro_num(gyro_num_size, 0);
        // Query gyro data
        NSCam::Utils::GyroMVResult src_result = {.mv = dist_result.mv->data(),
            .valid_gyro_num = sp_gyro_num.data()};
        m_GyroMVProvider->getLatestGyroMV(m_sensor_index, src_result);
        dist_result.mv_width = src_result.mvWidth;
        dist_result.mv_height = src_result.mvHeight;
        dist_result.img_w = src_result.imgW;
        dist_result.img_h = src_result.imgH;
      }
    } break;
    case kGetGyroData: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1) {
        PERIPHERAL_TIMEBOMB("Gyro Timeout: GetGyroData", "Hal3A");
        bool gyro_valid =
            inst->getLatestSensorData(
                SENSOR_TYPE_GYRO, *(reinterpret_cast<SensorData*>(arg1)));
        *(reinterpret_cast<bool*>(arg0)) = gyro_valid;
      }
    } break;
    case kGetAcceData: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: GetAcceData", "Hal3A");
        bool acce_valid = inst->getLatestSensorData(
            SENSOR_TYPE_ACCELERATION, *(reinterpret_cast<SensorData*>(arg1)));
        *(reinterpret_cast<bool*>(arg0)) = acce_valid;
      }
    } break;
    case kGetLightData: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: GetLightData", "Hal3A");
        bool light_valid = inst->getLatestSensorData(
            SENSOR_TYPE_LIGHT, *(reinterpret_cast<SensorData*>(arg1)));
        *(reinterpret_cast<bool*>(arg0)) = light_valid;
      }
    } break;
    default:
      NotifyEvent_2(notify_event_id, arg0, arg1, arg2, arg3);
  }
  // MTKAAA_LOGD("[%s] e_id(%d) done", __FUNCTION__, notify_event_id);
}

void PeripheralController::NotifyEvent_2(MtkNotifyEventId notify_event_id,
                                       intptr_t arg0,
                                       intptr_t arg1,
                                       intptr_t arg2,
                                       intptr_t arg3) {
  switch (notify_event_id) {
    case kGetLightData: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: GetLightData", "Hal3A");
        bool light_valid = inst->getLatestSensorData(
            SENSOR_TYPE_LIGHT, *(reinterpret_cast<SensorData*>(arg1)));
        *(reinterpret_cast<bool*>(arg0)) = light_valid;
      }
    } break;
    case kGetALSDataAll: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1 && arg2 && arg3) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: GetALSDataAll", "Hal3A");
        if (inst->isEnabled(SENSOR_TYPE_ALS_FRONT)) {
          bool als_valid = inst->getAllSensorData(
            SENSOR_TYPE_ALS_FRONT,
            *(reinterpret_cast<vector<SensorData>*>(arg1)));
          *(reinterpret_cast<bool*>(arg0)) = als_valid;
        }
        if (inst->isEnabled(SENSOR_TYPE_ALS)) {
          bool als_valid = inst->getAllSensorData(
            SENSOR_TYPE_ALS, *(reinterpret_cast<vector<SensorData>*>(arg3)));
          *(reinterpret_cast<bool*>(arg2)) = als_valid;
        }
      }
    } break;
    case kGetFlickerData: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1 && arg2 && arg3) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: GetFlickerData", "Hal3A");
        if (inst->isEnabled(SENSOR_TYPE_FLICKER_FRONT)) {
          bool flicker_valid = inst->getLatestSensorData(
            SENSOR_TYPE_FLICKER_FRONT, *(reinterpret_cast<SensorData*>(arg1)));
          *(reinterpret_cast<bool*>(arg0)) = flicker_valid;
        }
        if (inst->isEnabled(SENSOR_TYPE_FLICKER_DET)) {
          bool flicker_valid = inst->getLatestSensorData(
            SENSOR_TYPE_FLICKER_DET, *(reinterpret_cast<SensorData*>(arg3)));
          *(reinterpret_cast<bool*>(arg2)) = flicker_valid;
        }
      }
    } break;
    default:
      break;
  }
}

void PeripheralController::NotifyEvent_Part2(MtkNotifyEventId notify_event_id,
                                       intptr_t arg0,
                                       intptr_t arg1,
                                       intptr_t arg2,
                                       intptr_t arg3) {
  // These control should be re-entry
  switch (notify_event_id) {
    case kGetColorData: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1 && arg2 && arg3) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: GetColorData", "Hal3A");
        if (inst->isEnabled(SENSOR_TYPE_RGBW_FRONT)) {
          bool color_valid = inst->getLatestSensorData(
            SENSOR_TYPE_RGBW_FRONT, *(reinterpret_cast<SensorData*>(arg1)));
          *(reinterpret_cast<bool*>(arg0)) = color_valid;
        }
        if (inst->isEnabled(SENSOR_TYPE_RGBW_DATA)) {
          bool color_valid = inst->getLatestSensorData(
            SENSOR_TYPE_RGBW_DATA, *(reinterpret_cast<SensorData*>(arg3)));
          *(reinterpret_cast<bool*>(arg2)) = color_valid;
        }
      }
    } break;
    case kGetALSSensorName: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: ALSSensor", "Hal3A");
        *(reinterpret_cast<string*>(arg0)) =
          inst->getSensorName(SENSOR_TYPE_ALS_FRONT);
        *(reinterpret_cast<string*>(arg1)) =
          inst->getSensorName(SENSOR_TYPE_ALS);
      }
    } break;
    case kGetFlickerSensorName: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: FlickerSensor", "Hal3A");
        *(reinterpret_cast<string*>(arg0)) =
          inst->getSensorName(SENSOR_TYPE_FLICKER_FRONT);
        *(reinterpret_cast<string*>(arg1)) =
          inst->getSensorName(SENSOR_TYPE_FLICKER_DET);
      }
    } break;
    case kGetColorSensorName: {
      std::unique_lock<std::mutex> autoLock(m_sensor_provider.lock);
      auto& inst = m_sensor_provider.inst;
      if (inst && arg0 && arg1) {
        PERIPHERAL_TIMEBOMB("SensorProvider Timeout: ColorSensor", "Hal3A");
        *(reinterpret_cast<string*>(arg0)) =
          inst->getSensorName(SENSOR_TYPE_RGBW_FRONT);
        *(reinterpret_cast<string*>(arg1)) =
          inst->getSensorName(SENSOR_TYPE_RGBW_DATA);
      }
    } break;
    case kSetIrcutOnOff: {
      if (m_ircut_drv) {
        PERIPHERAL_TIMEBOMB("Ircut Timeout: SetIrcutOnOff", "Hal3A");
        int32_t i4IrcutOnOff = (int32_t)arg0;
        m_ircut_drv->SetIrcutOnOff(i4IrcutOnOff);
      }
    } break;
    case kGetIrcutData: {
      if (m_ircut_drv && arg0) {
        PERIPHERAL_TIMEBOMB("Ircut Timeout: GetIrcutInformation", "Hal3A");
        m_ircut_drv->GetIrcutInformation(
            reinterpret_cast<IrcutInformation*>(arg0));
      }
    } break;
    case kIsOpticalZoomSupported: {
      if (m_ozoom_drv && arg1) {
        PERIPHERAL_TIMEBOMB("Ozoom Timeout: IsOpticalZoomSupported", "Hal3A");
        int32_t is_ozoom_supported =
            m_ozoom_drv->IsOpticalZoomSupported(m_sensor_id, m_module_id);
        *(reinterpret_cast<int32_t*>(arg1)) = is_ozoom_supported;
      }
    } break;
    case kGetSensorStaticInfo: {
      if (arg0) {
        PERIPHERAL_TIMEBOMB("HalSensor Timeout: GetSensorStaticInfo", "Hal3A");
        auto& info_ar = IPeripheralController::GetSensorStaticInfoArray();
        *(reinterpret_cast<
            std::array<SensorStaticInfo, kMaxSensorCnt>*>(arg0)) = info_ar;
      }
    } break;
    case kGetPartialSensorInitialDynamicInfo: {
      NSCam::IHalSensor* p_halsensor =
          NSCam::IHalSensorList::get()->createSensor("PeripheralCtrlInitGet",
                                                     m_sensor_index);
      if (p_halsensor && arg0) {
        mtk::hal3a::SensorInitialDynamicInfo& out_info =
            *(reinterpret_cast<mtk::hal3a::SensorInitialDynamicInfo*>(arg0));
        {
          PERIPHERAL_TIMEBOMB("HalSensor Timeout: ISO_AND_STEP", "Hal3A");
          p_halsensor->sendCommand(
            m_sensor_dev, NSCam::SENSOR_CMD_GET_BASE_GAIN_ISO_AND_STEP,
            (intptr_t)&out_info.gain_iSO, (intptr_t)&out_info.gain_step_unit,
            (intptr_t)&out_info.gain_type);
        }
        {
          PERIPHERAL_TIMEBOMB("HalSensor Timeout: DIG_GAIN_STEP ", "Hal3A");
          p_halsensor->sendCommand(
            m_sensor_dev, NSCam::SENSOR_CMD_GET_DIG_GAIN_STEP,
            (intptr_t)&out_info.dgain_step_unit, 0, 0);
        }
        // SENSOR_CMD_GET_ANA_GAIN_TABLE
        {
          // Get table size first
          uint32_t* ptr_t = nullptr;
          PERIPHERAL_TIMEBOMB("HalSensor Timeout: ANA_GAIN_TABLE", "Hal3A");
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
              (intptr_t)&out_info.real_gain_table_size, (intptr_t)&ptr_t, 0);
          // Check table size and query gain table
          if (out_info.real_gain_table_size <= out_info.gain_table.size()*
               sizeof(uint32_t)) {
            uint32_t* ptr = out_info.gain_table.data();
            p_halsensor->sendCommand(
                m_sensor_dev, NSCam::SENSOR_CMD_GET_ANA_GAIN_TABLE,
                (intptr_t)&out_info.real_gain_table_size, (intptr_t)&ptr, 0);
          } else {
            HAL_LLSE1("Real table size(%d) exceed definition(%d)!\n",
                      out_info.real_gain_table_size,
                      (int32_t)out_info.gain_table.size());
            out_info.real_gain_table_size = 0;
          }
        }
        p_halsensor->destroyInstance("PeripheralCtrlInitGet");
      } else {
        HAL_LLSE1("hal_sensor(%p) or arg0(%p) is null !\n",
                  p_halsensor, (void*)arg0);
      }
    } break;
    case kGetAllSensorModeSensorInitialDynamicInfo: {
      PERIPHERAL_TIMEBOMB("HalSensor Timeout: GetAllSensorMode", "Hal3A");
      NSCam::IHalSensor* p_halsensor =
          NSCam::IHalSensorList::get()->createSensor("PeripheralCtrlInitGet",
                                                     m_sensor_index);
      if (p_halsensor && arg0) {
        mtk::hal3a::SensorInitialDynamicInfo& out_info =
            *(reinterpret_cast<mtk::hal3a::SensorInitialDynamicInfo*>(arg0));
        // Iterate all sensor mode and query info
        for (uint32_t i = 0; i < SENSOR_SCENARIO_ID_MAX; i++) {
          uint32_t sensor_mode = i;
          uint32_t min_line = 0, line_time = 0;
          auto& info = out_info.by_sensor_mode_info[sensor_mode];
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER,
              (intptr_t)&info.rolling_shutter, (MUINTPTR)nullptr,
              (intptr_t)&sensor_mode);
          NSCam::IHalSensor::ConfigParam sensor_cfg;
          sensor_cfg.framerate = 0;
          sensor_cfg.scenarioId = sensor_mode;
          sensor_cfg.isBypassScenario = 0;
          sensor_cfg.isContinuous = 1;
          sensor_cfg.HDRMode = MFALSE;
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_BINNING_TYPE,
              (intptr_t)&info.bin_sum_ratio, (intptr_t)&sensor_cfg, 0);
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_GAIN_RANGE_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&info.min_gain,
              (intptr_t)&info.max_gain);
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_DIG_GAIN_RANGE_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&info.min_dgain,
              (intptr_t)&info.max_dgain);
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_SENSOR_PDAF_CAPACITY,
              (intptr_t)&sensor_mode, (intptr_t)&info.is_sensor_mode_support_pd,
              0);
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_SENSOR_PDAF_INFO,
              (intptr_t)&sensor_mode, (intptr_t)&info.pd_blk_info, 0);
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_SENSOR_VC_INFO2,
              (intptr_t)&info.vc_info_2, (intptr_t)&sensor_mode, 0);
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO,
              (intptr_t)&sensor_mode, (intptr_t)&info.crop_info, 0);
          // Compute min_time_us and line_time
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_MIN_SHUTTER_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&min_line,
              (intptr_t)&info.shutter_step);
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&info.pixel_clock, 0);
          p_halsensor->sendCommand(
              m_sensor_dev,
              NSCam::SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&info.line_length, 0);
          p_halsensor->sendCommand(
              m_sensor_dev, NSCam::SENSOR_CMD_GET_FINE_INTEGRATION_LINE,
              (intptr_t)&sensor_mode, (intptr_t)&info.fine_integ_line, 0);
          {
            if (info.shutter_step < 1) {
              info.shutter_step = 1;
            }
            if (info.pixel_clock != 0) {
              line_time = 1000000 * ((uint64_t)(info.line_length & 0xFFFF)) /
                          (info.pixel_clock / 1000);
            }
            info.min_time_ns = (line_time * min_line) +
                ((int32_t)(info.fine_integ_line * line_time) + 1000 - 1) / 1000;
            info.line_time = line_time;
          }
          //
          p_halsensor->sendCommand(
              m_sensor_dev,
              NSCam::SENSOR_CMD_GET_EXPOSURE_MARGIN_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&info.exp_margin, 0);

          // get max_shutter_line of all scenario modes
          MINT32 exp_cnt = 0;
          mtk_multi_exp_shutter_range shutter_info;
          p_halsensor->sendCommand(
            m_sensor_dev,
            NSCam::SENSOR_CMD_GET_MULTI_EXP_SHUTTER_RANGE_BY_SCENARIO,
            (MUINTPTR)&sensor_mode, (MUINTPTR)&exp_cnt,
            (MUINTPTR)&shutter_info);
          switch (exp_cnt) {
              case 1: {
                  info.max_me_time_us = 0;
                  info.max_se_time_us = 0;
                  break;
              }
              case 2: {
                  info.max_me_time_us = shutter_info.exposure[1].max;
                  info.max_se_time_us = 0;
                  break;
              }
              case 3: {
                  info.max_me_time_us = shutter_info.exposure[1].max;
                  info.max_se_time_us = shutter_info.exposure[2].max;
                  break;
              }
              default: {
                  HAL_LLSI1("[WARNING] unknown exp_cnt:%d\n", exp_cnt);
                  break;
              }
          }

          // dcg related flow
          {
            // SENSOR_CMD_GET_DCG_GAIN_RATIO_RANGE_BY_SCENARIO
            p_halsensor->sendCommand(m_sensor_dev,
              NSCam::SENSOR_CMD_GET_DCG_GAIN_RATIO_RANGE_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&info.min_dcg_raio,
              (intptr_t)&info.max_dcg_raio);
            // SENSOR_CMD_GET_DCG_TYPE_BY_SCENARIO
            p_halsensor->sendCommand(m_sensor_dev,
               NSCam::SENSOR_CMD_GET_DCG_TYPE_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&info.dcg_merge_mode,
              (intptr_t)&info.dcg_gain_mode);
            // SENSOR_CMD_GET_DCG_GAIN_RATIO_TABLE_BY_SCENARIO
            // Get ratio table size first
            uint32_t* ptr_t = nullptr;
            p_halsensor->sendCommand(m_sensor_dev,
                NSCam::SENSOR_CMD_GET_DCG_GAIN_RATIO_TABLE_BY_SCENARIO,
                (intptr_t)&sensor_mode,
                (intptr_t)&info.real_ratio_table_size, (intptr_t)&ptr_t);
            // Check table size and query gain table
            if (info.real_ratio_table_size > 0 &&
                info.real_ratio_table_size <= info.ratio_table.size()*
                sizeof(uint32_t)) {
                uint32_t* ptr = info.ratio_table.data();
                p_halsensor->sendCommand(m_sensor_dev,
                    NSCam::SENSOR_CMD_GET_DCG_GAIN_RATIO_TABLE_BY_SCENARIO,
                    (intptr_t)&sensor_mode,
                    (intptr_t)&info.real_ratio_table_size, (intptr_t)&ptr);
            } else {
                // only print error log when DCG ratio valid
                if (info.min_dcg_raio > 0 && info.max_dcg_raio > 0)
                    HAL_LLSE1("Real table size(%d) of mode(%d) NOT valid, "
                              "definition(%d)!\n", info.real_ratio_table_size,
                              sensor_mode, (int32_t)info.ratio_table.size());
                info.real_ratio_table_size = 0;
            }
            p_halsensor->sendCommand(m_sensor_dev,
              NSCam::SENSOR_CMD_GET_DCG_RATIO_GROUP_BY_SCENARIO,
              (intptr_t)&sensor_mode, (intptr_t)&info.dcg_gain, 0);
          }
          HAL_LLSI1(
              "idx/dev/sid/mid(%d/%d/%d/%d), Sensor mode:%d "
              "u4MinTime_ns:%d maxShutterLine(ME/SE):%u/%u "
              "u4ShutterStep:%d lineTime:%d minLine:%d u4PixelClock:%lu "
              "u4FrameLength:%d u4LineLength:%d u4FineIntegLine:%d\n",
              m_sensor_index, m_sensor_dev, m_sensor_id,
              m_module_id, sensor_mode, info.min_time_ns,
              info.max_me_time_us, info.max_se_time_us,
              info.shutter_step, info.line_time, min_line, info.pixel_clock,
              info.line_length >> 16, info.line_length & 0xFFFF,
              info.fine_integ_line);
        }
        p_halsensor->destroyInstance("PeripheralCtrlInitGet");
      } else {
        HAL_LLSE1("hal_sensor(%p) or arg0(%p) is null !\n",
                  p_halsensor, (void*)arg0);
      }
    } break;
    case kGetSensorConfigDynamicInfo: {
      NSCam::IHalSensor* p_halsensor =
          NSCam::IHalSensorList::get()->createSensor(
              "PeripheralCtrlConfigGet", m_sensor_index);
      if (p_halsensor && arg0) {
        PERIPHERAL_TIMEBOMB("HalSensor Timeout: GetSensorConfig", "Hal3A");
        mtk::hal3a::SensorPerframeDynamicInfo& out_info =
            *(reinterpret_cast<mtk::hal3a::SensorPerframeDynamicInfo*>(arg0));
        // Query TG info
        p_halsensor->querySensorDynamicInfo(m_sensor_dev, &out_info.info);
        //
        p_halsensor->sendCommand(
            m_sensor_dev, NSCam::SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM,
            (intptr_t)&out_info.period, 0, 0);
        // p_halsensor->sendCommand(m_sensor_dev,
        //                          NSCam::SENSOR_CMD_GET_SENSOR_PDAF_REG_SETTING,
        //                          (intptr_t)&out_info.pd_reg_size,
        //                          (intptr_t)&out_info.p_pd_register, 0);
        p_halsensor->sendCommand(
            m_sensor_dev, NSCam::SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM,
            (intptr_t)&out_info.pixels_in_line, 0, 0);
        p_halsensor->sendCommand(
            m_sensor_dev, NSCam::SENSOR_CMD_GET_TEMPERATURE_VALUE,
            (intptr_t)&out_info.temperature_value, 0, 0);
        //
        p_halsensor->destroyInstance("PeripheralCtrlConfigGet");
      } else {
        HAL_LLSE1("hal_sensor(%p) or arg0(%p) is null !\n",
                  p_halsensor, (void*)arg0);
      }
    } break;
    case kGetSensorPerframeDynamicInfo: {
      PERIPHERAL_TIMEBOMB("HalSensor Timeout: GetSensorPerframe", "Hal3A");
      NSCam::IHalSensor* p_halsensor =
          NSCam::IHalSensorList::get()->createSensor(
              "PeripheralCtrlPerframeGet", m_sensor_index);
      if (p_halsensor && arg0) {
        mtk::hal3a::SensorPerframeDynamicInfo& out_info =
            *(reinterpret_cast<mtk::hal3a::SensorPerframeDynamicInfo*>(arg0));

        // Query TG info
        // p_halsensor->querySensorDynamicInfo(m_sensor_dev, &out_info.info);

        p_halsensor->sendCommand(
            m_sensor_dev, NSCam::SENSOR_CMD_GET_TEMPERATURE_VALUE,
            (intptr_t)&out_info.temperature_value, 0, 0);
        //
        p_halsensor->destroyInstance("PeripheralCtrlPerframeGet");
      } else {
        HAL_LLSE1("hal_sensor(%p) or arg0(%p) is null !\n",
                  p_halsensor, (void*)arg0);
      }
    } break;
    case kSetSensorPerframeDynamicInfo: {
      PERIPHERAL_TIMEBOMB("HalSensor Timeout: SetSensorPerframe", "Hal3A");
      // uint32_t pd_reg_size = (uint32_t)arg0;
      // uint16_t* p_pd_register = (uint16_t*)arg1;
      NSCam::IHalSensor* p_halsensor =
          NSCam::IHalSensorList::get()->createSensor(
              "PeripheralCtrlPerframeSet", m_sensor_index);
      if (p_halsensor) {
        // p_halsensor->sendCommand(m_sensor_dev,
        //                         NSCam::SENSOR_CMD_SET_SENSOR_PDAF_REG_SETTING,
        //                         (intptr_t)&pd_reg_size,
        //                         (intptr_t)&p_pd_register, 0);
        p_halsensor->destroyInstance("PeripheralCtrlPerframeSet");
      } else {
        HAL_LLSE1("Can not create hal sensor");
      }
    } break;
    default:
      break;
  }
}

};  // namespace hal3a
};  // namespace mtk
