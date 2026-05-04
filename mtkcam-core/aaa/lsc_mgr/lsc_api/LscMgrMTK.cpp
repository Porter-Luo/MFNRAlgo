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
#define LOG_TAG "LscMgrMTK"

#include <aaa/lsc_mgr/lsc_api/LscMgrMTK.h>

#include <LscUtil.h>
#include <aaa_hal_private.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <memory>
#include <vector>

#define MY_INST NS3Av3::INST_T<LscMgrMTK>
static std::array<MY_INST, SENSOR_IDX_MAX> gMultiton;

LscMgrCommon* LscMgrMTK::GetInstance(uint32_t sensorIdx) {
  if (sensorIdx >= SENSOR_IDX_MAX) {
    LSC_ERR("Unsupport sensor Index: %d", sensorIdx);
    return nullptr;
  }

  MY_INST& rSingleton = gMultiton[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<LscMgrMTK>(sensorIdx);
  });

  return rSingleton.instance.get();
}

bool LscMgrMTK::initImp(const lsc_init_info& initInput,
                        const PRE_PROCESS_OUT_T& preProcessOut) {
  LSC_LOG("+ lsc_init_info: eSensorDev(%d), i4SensorIdx(%d)",
          initInput.eSensorDev, initInput.i4SensorIdx);

  m_bLogEn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lscmgrmtk.log", 0);

  m_eSensorDev = initInput.eSensorDev;
  m_sensorIdx = initInput.i4SensorIdx;

  m_pLscMgr = ILscMgr::createInstance(m_sensorIdx, 0);

  LSC_ASSERT(nullptr != m_pLscMgr, "m_pLscMgr == nullptr");

  LSC_INIT_INFO_T initInfo = {
      .CalData = initInput.calData,
      .sensorResolution = preProcessOut.sensorResolution,
      .transformCfg = preProcessOut.transformCfg,
      .mockMode = initInput.mockMode,
      .CalData_16_9 = preProcessOut.CalData_16_9};

  return m_pLscMgr->init(initInfo);
}

bool LscMgrMTK::configImp(const lsc_config_info& configInput) {
  LSC_LOG();
  LSC_ASSERT(nullptr != m_pLscMgr, "m_pLscMgr == nullptr");

  bool result = true;
  LSC_CONFIG_INFO_T configInfo = {
      .mapping_info = configInput.mapping_info,
      .ishighFrameRate = configInput.ishighFrameRate,
      .isAovEnable = configInput.isAovEnable,
      .eisMargin = configInput.eisMargin,
      .isRgbwEn = configInput.isRgbwEn,
      .bitDepth = 16};
  bool configResult = m_pLscMgr->config(configInfo);
  bool setSensorModeResult = m_pLscMgr->setSensorMode(configInput.eSensorMode);
  result = (configResult && setSensorModeResult);
  if (false == result) {
    LSC_ERR("result error: configResult(%d), setSensorModeResult(%d)",
            configResult, setSensorModeResult);
  }

  return result;
}

bool LscMgrMTK::setParamImp(const lsc_input_info& setParamInput) {
  LSC_LOG_IF(m_bLogEn);

  LSC_ASSERT(nullptr != m_pLscMgr, "m_pLscMgr == nullptr");
  LSC_PARAM_INFO_T paramInfo = {
      .seamlessSensorMode = setParamInput.seamlessSensorMode,
      .fglscOnOff = setParamInput.fgLscOnOff,
      .gyroValue = setParamInput.gyroValue,
      .fglockLsc = setParamInput.fglockLsc,
      .request_id = setParamInput.request_id,
      .fgSeamlessCap = setParamInput.fgSeamlessCap,
      .fgfdEnable = setParamInput.fgfdEnable,
      .pFaces = setParamInput.pFaces,
      .orientation = setParamInput.orientation};
  return m_pLscMgr->setParam(paramInfo);
}

bool LscMgrMTK::calculateImp(const lsc_calc_info& calcInput) {
  LSC_LOG_IF(m_bLogEn);

  LSC_ASSERT(nullptr != m_pLscMgr, "m_pLscMgr == nullptr");
  m_pLscMgr->setRatio(calcInput.rto);

  return m_pLscMgr->update(calcInput.rInputInfo);
}

bool LscMgrMTK::getResultImp(std::vector<uint8_t>* const output) {
  LSC_LOG_IF(m_bLogEn);

  LSC_ASSERT(nullptr != m_pLscMgr, "m_pLscMgr == nullptr");

  return m_pLscMgr->getResult(output);
}

bool LscMgrMTK::uninitImp() {
  LSC_LOG();

  LSC_ASSERT(nullptr != m_pLscMgr, "m_pLscMgr == nullptr");
  bool result = m_pLscMgr->uninit();
  m_pLscMgr = nullptr;

  return result;
}

bool LscMgrMTK::fastSwitchTransformImp(
    const lsc_fast_switch_transform_info& fastswitchtransforminfo,
    const lsc_output_info* lsc_info,
    std::vector<uint8_t>* const output) {
  LSC_LOG();

  LSC_ASSERT(nullptr != m_pLscMgr, "m_pLscMgr == nullptr");
  LSC_FASTTRANSFORM_INFO_T lscTranInfo = {
      fastswitchtransforminfo.eCurSensorMode};

  return m_pLscMgr->fastSwitchTransform(lscTranInfo, lsc_info, output);
}
