/********************************************************************************************
 *     Copyright [2020] <MediaTek>
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
 "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
 IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
 FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
 ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
 USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
 TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
 SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "LscMgrApi"

#include <aaa/lsc_mgr/lsc_api/LscMgrApi.h>

#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <LscUtil.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include "LscMgrCustom.h"
#include "LscMgrMTK.h"

#include <aaa_hal_private.h>

#include <memory>
#include <vector>

// set m_lscApiMode = E_LSC_API_CUSTOM_MODE to enable custom (3rd-party) support
LSC_API_MODE LscMgrApi::m_lscApiMode = E_LSC_API_MTK_MODE;

#define MY_INST NS3Av3::INST_T<LscMgrApi>
static std::array<MY_INST, SENSOR_IDX_MAX> gMultiton;

ILscMgrApi* LscMgrApi::GetInstance(uint32_t sensorIdx) {
  if (sensorIdx >= SENSOR_IDX_MAX) {
    LSC_ASSERT(false, "Unsupport sensor Index: %d", sensorIdx);
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<LscMgrApi>(sensorIdx);
  });

  return rSingleton.instance.get();
}

ILscMgrApi* ILscMgrApi::GetInstance(uint32_t sensorIdx) {
  return LscMgrApi::GetInstance(sensorIdx);
}

LscMgrApi::LscMgrApi(uint32_t sensorIdx)
    : m_pLscMgrApiImp(nullptr),
      m_bLogEn(false),
      m_bLogEnAlg(NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.tsf_utility.log",
          0)),
      m_u4SensorIdx(sensorIdx),
      m_eFullSensorMode(SENSOR_SCENARIO_ID_NORMAL_CAPTURE),
      m_u4NumSensorModes(0),
      m_rawFmtType(0),
      m_rSensorCropWin{} {
  LSC_LOG("sensorIdx(%d), m_lscApiMode(%d)", sensorIdx, m_lscApiMode);

  int apiMode = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lscmgrapi.mode", -1);
  if (-1 != apiMode) {
    LSC_LOG("set API mode to apiMode(%d)", apiMode);
    m_lscApiMode = (LSC_API_MODE)apiMode;
  }

  switch (m_lscApiMode) {
    case E_LSC_API_MTK_MODE:
      m_pLscMgrApiImp = LscMgrMTK::GetInstance(sensorIdx);
      break;
    case E_LSC_API_CUSTOM_MODE:
      m_pLscMgrApiImp = LscMgrCustom::GetInstance(sensorIdx);
      break;
    default:
      m_pLscMgrApiImp = LscMgrMTK::GetInstance(sensorIdx);
      LSC_ERR("undefined mode(%d), use LscMgrMTK as default", m_lscApiMode);
      break;
  }

  m_lsc_asst = ILscMgrAsst::CreateInstance(LOG_TAG);

  m_bLogEn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lscmgrapi.log", 0);
}

bool LscMgrApi::Init(const lsc_init_info& initInfo) {
  LSC_LOG();
  bool result = true;
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  LSC_ASSERT(nullptr != m_lsc_asst, "m_lsc_asst == nullptr");

  m_eFullSensorMode = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
  GET_SENSOR_RESOLUTION_OUTPUT_T sensorResolution = {
      .rSensorCropWin = m_rSensorCropWin,
      .eFullSensorMode = m_eFullSensorMode,
      .numSensorModes = m_u4NumSensorModes,
      .rawFmtType = m_rawFmtType};
  PRE_PROCESS_OUT_T preProcessOut = {.sensorResolution = sensorResolution,
                                     .transformCfg = m_rTransformCfg};
  bool preProcessResult = preProcess(initInfo, preProcessOut);
  bool initImpResult = m_pLscMgrApiImp->initImp(initInfo, preProcessOut);
  result = (preProcessResult && initImpResult);
  if (false == result) {
    LSC_ERR("result error: preProcessResult(%d), initImpResult(%d)",
            preProcessResult, initImpResult);
  }
  return result;
}

bool LscMgrApi::Start(const lsc_start_info& /*startInfo*/) {
  LSC_ERR("LSC Start is not supported");
  return false;
}

bool LscMgrApi::Config(const lsc_config_info& config) {
  LSC_LOG("LSC_VER(%d) ISP7(%d)/7S(%d)/7SP(%d)",
          LSC_VER, ISP7, ISP7S, ISP7SP);
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  m_rgbwEn = config.isRgbwEn;
  return m_pLscMgrApiImp->configImp(config);
}

bool LscMgrApi::SetParam(const lsc_input_info& inputInfo) {
  LSC_LOG_IF(m_bLogEn);
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  return m_pLscMgrApiImp->setParamImp(inputInfo);
}

bool LscMgrApi::DoCalculation(const lsc_calc_info& calcInfo) {
  LSC_LOG_IF(m_bLogEn);
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  {
    m_ndd_data = calcInfo.rInputInfo.ndd_data;
#ifdef MTKCAM_RGBW_EN
    m_ndd_data.stage = m_rgbwEn ? EStage_P1_RGBWM : EStage_P1;
#else
    m_ndd_data.stage = EStage_P1;
#endif
    m_ndd_data.sensorId =
        static_cast<NSCam::TuningUtils::eSensorId>(m_u4SensorIdx);
    m_ndd_category = calcInfo.rInputInfo.ndd_category;
  }
  return m_pLscMgrApiImp->calculateImp(calcInfo);
}

bool LscMgrApi::GetResult(std::vector<uint8_t>* const output) {
  LSC_LOG_IF(m_bLogEn);
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  return m_pLscMgrApiImp->getResultImp(output);
}

bool LscMgrApi::Stop(const lsc_stop_info& /*stopInfo*/) {
  LSC_ERR("LSC Stop is not supported");
  return false;
}

bool LscMgrApi::Uninit(const lsc_uninit_info& /*uninitInfo*/) {
  LSC_LOG();
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  return m_pLscMgrApiImp->uninitImp();
}

bool LscMgrApi::FastSwitchTransform(
    const lsc_fast_switch_transform_info& fastswitchtransforminfo,
    const lsc_output_info* lsc_info,
    std::vector<uint8_t>* const output) {
  LSC_LOG();
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  return m_pLscMgrApiImp->fastSwitchTransformImp(fastswitchtransforminfo,
                                                 lsc_info, output);
}

bool LscMgrApi::SyncSetting(const lsc_sync_info& info) {
  LSC_LOG("previous_master_idx(%d) -> current(%d)",
      info.previous_master_idx, m_u4SensorIdx);
  LSC_ASSERT(nullptr != m_pLscMgrApiImp, "m_pLscMgrApiImp == nullptr");
  return m_pLscMgrApiImp->syncSettingImp(info);
}
