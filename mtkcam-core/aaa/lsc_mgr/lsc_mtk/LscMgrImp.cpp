/*******************************************************************************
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
 ******************************************************************************/

#define LOG_TAG "LscMgrImp"

#include <aaa/lsc_mgr/lsc_mtk/LscMgrImp.h>

#include <tsf_tuning_custom.h>

#include <mtkcam-interfaces/def/common.h>

#include <aaa_trace.h>

#include <ShadingLinkUtil.h>
#include <isphalimp/utils/Properties.h>
#include <mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h>

#include <LscMgrApiStruct.h>
#include <LscUtil.h>
#include <aaa_hal_private.h>
#include <private/aaa_utils.h>
#include <array>
#include <list>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/std/StlUtils.h"  // NSCam::vectorFastResize

#define MY_INST NS3Av3::INST_T<LscMgrImp>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultiton;
static std::mutex g_multiton_lock = {};
static std::array<NS3Av3::INST_T<LscMgrImp::PreCropTbl>,
                  SENSOR_IDX_MAX> g_PreCrop;

ILscMgr* LscMgrImp::createInstance(uint32_t const sensor_idx,
                                   uint64_t const user_id) {
  if (sensor_idx >= SENSOR_IDX_MAX) {
    LSC_ERR("Unsupport sensor Index: %d", sensor_idx);
    return nullptr;
  }
  std::lock_guard<std::mutex> lock(g_multiton_lock);
  MY_INST& rSingleton = gMultiton[std::make_pair(sensor_idx, user_id)];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<LscMgrImp>(sensor_idx, user_id);
  });
  return rSingleton.instance.get();
}

ILscMgr* LscMgrImp::getInstance(uint32_t const sensor_idx,
                                uint64_t const user_id) {
  if (sensor_idx >= SENSOR_IDX_MAX) {
    LSC_ERR("Unsupport sensor Index: %d", sensor_idx);
    return nullptr;
  }

  ILscMgr* p_ins =
      gMultiton[std::make_pair(sensor_idx, user_id)].instance.get();
  if (!p_ins) {
    LSC_WRN("Instance is null, sensor_idx(%u) user_id(%lu)",
        sensor_idx, user_id);
  }

  return p_ins;
}

LscMgrImp::LscMgrImp(uint32_t i4SensorIdx, uint64_t user_id)
    : m_userId(user_id),
      m_i4SensorIdx(i4SensorIdx),
      m_eSensorMode(SENSOR_SCENARIO_ID_NORMAL_PREVIEW),
      m_eFullSensorMode(SENSOR_SCENARIO_ID_NORMAL_CAPTURE),
      m_u4NumSensorModes(0),
      m_rawFmtType(0),
      m_rSensorCropWin{},
      m_rTransformCfg{},
      m_u4Width(0),
      m_u4Height(0),
      m_pUnit(nullptr),
      m_pGolden(nullptr),
      m_fgOnOff(true),
      m_stage(EStageNone),
      m_eAlignFlag(E_LSC_ALIGN_USE_CCT),
      m_u4Rto(32),
      m_i4LogEn(false),
      m_LogEnAlg(false),
      m_bdump(false),
      m_Sl2Cfg(),
      m_CapLscTbl{},
      m_CurLscTbl{},
      m_GoldenHwTbl(),
      m_curGoldenHwTbl(),
      m_GUAlignTbl(),
      m_curGUAlignTbl(),
      m_transformedTbl(),
      m_db_sensor_name("NA"),
      m_prShadingLut(nullptr),
      m_prZoomLensPara(nullptr),
      m_prTsfExtPara(nullptr),
      m_pLscTuningProvider(nullptr),
      m_pTsf(nullptr),
      m_pCurTblFromTSF(nullptr),
      m_pCurTblFromTSFCapTbl(nullptr),
      m_pCurTblForHW(nullptr),
      m_request_id(0),
      m_seamlessRequestID(0),
      m_rCurTrfmCfg(),
      m_u4TsfsGain(1024),
      m_i4GyroData{},
      m_ShadingTrans(),
      m_lscWorkBufSize(),
      m_preCropCapTbl{},
      m_preCropThread(),
      m_fgLockLsc(false),
      m_mockMode(0),
      m_fgFirstInit(true),
      m_rgbwEn(false),
      m_eisMargin(-1),
      m_bitDepth(16),
      m_Tsf3AInfo{},
      m_orientation(0) {
  if (m_i4SensorIdx >= SENSOR_IDX_MAX) {
    LSC_ASSERT(false, "Unsupport sensor Index: %d", m_i4SensorIdx);
  }
  m_pLscTuningProvider =
      LscTuningProvider::getInstance(m_i4SensorIdx, m_userId);
  m_pTsf = ILscTsf::createInstance(m_i4SensorIdx, m_userId);
  auto& r_PreCrop = g_PreCrop[m_i4SensorIdx];
  std::call_once(r_PreCrop.onceFlag, [&] {
    r_PreCrop.instance =
        std::make_unique<LscMgrImp::PreCropTbl>();
  });
  m_pPreCrop = r_PreCrop.instance.get();
  LSC_LOG(
      "Enter LscMgrImp: "
      "userid(%lu), sensorIdx(%d), m_pLscTuningProvider(%p), m_pTsf(%p)",
      m_userId, m_i4SensorIdx, m_pLscTuningProvider, m_pTsf);
}

LscMgrImp::~LscMgrImp() {}

bool LscMgrImp::init(const LSC_INIT_INFO_T& initInfo) {
  m_i4LogEn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lsc_mgr.log", 0);
  m_LogEnAlg = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.tsf_utility.log", 0);
  m_bdump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lsc_mgr.dump", 0);
  if (EStageNone == m_stage) {
    // create data pool
    m_data_pool = std::make_unique<LscDataPool>();

    // assign sensor info
    void* dst =
        memcpy(&m_rSensorCropWin, &initInfo.sensorResolution.rSensorCropWin,
               sizeof(m_rSensorCropWin));
    m_eFullSensorMode = initInfo.sensorResolution.eFullSensorMode;
    m_u4NumSensorModes = initInfo.sensorResolution.numSensorModes;
    m_rawFmtType = initInfo.sensorResolution.rawFmtType;
    dst = memcpy(&m_rTransformCfg, &initInfo.transformCfg,
                 sizeof(m_rTransformCfg));

    m_pLscTuningProvider->setInitInfo(initInfo);

    // Assign otp info
    {
      // Default 4:3
      auto SetOptType_ = [&](OtpInfo& dest) constexpr->void {
        uint8_t u1TblType = dest.data.LscTable.MtkLcsData.MtkLscType;
        if (u1TblType & (1 << 0)) {
          // send table via sensor hal
          dest.state = E_LSC_NO_OTP;
        } else if (u1TblType & (1 << 1)) {
          // do 1-to-3
          dest.state = E_LSC_WITH_MTK_OTP;
        }
        return;
      };
      m_otp_dft.data = initInfo.CalData.SingleLsc;
      SetOptType_(m_otp_dft);

      // 2-full size sensor: 16:9
      if (initInfo.CalData_16_9) {
        m_otp_16_9 = std::make_unique<OtpInfo>();
        m_otp_16_9->data = initInfo.CalData_16_9->SingleLsc;
        SetOptType_(*m_otp_16_9);
      }
    }

    // Assign default flag by reference.
    {
      m_p_otp = &m_otp_dft;
      m_pCapLscTbl = m_CapLscTbl;
      m_p_fgFirstInit = &m_fgFirstInit;
      m_p_eAlignFlag = &m_eAlignFlag;
    }

    // 2-full size sensor:
    if (m_otp_16_9) {
      // Keep table to save performance
      if (m_CapLscTbl_16_9 == nullptr) {
        m_CapLscTbl_16_9 = std::make_unique<ILscTbl[]>(SHADING_SUPPORT_CT_NUM);
      }
    }

    m_mockMode = initInfo.mockMode;

    E_LSC_OTP_T otp_state_16_9 = m_otp_16_9 ? m_otp_16_9->state : E_LSC_NO_OTP;
    LSC_LOG(
        "CAM_CAL_SINGLE_EEPROM_DATA: u4Rot(%d), pLscData(%p), u1TblType(%d), "
        "m_eOtpState(%d), m_mockMode(%d), otp_16_9(%p/%p) otp_state_16_9(%d)",
        m_otp_dft.data.TableRotation, &m_otp_dft.data.LscTable,
        m_otp_dft.data.LscTable.MtkLcsData.MtkLscType,
        m_otp_dft.state, m_mockMode, m_otp_16_9.get(),
        initInfo.CalData_16_9.get(), otp_state_16_9);
    m_stage = EStageInitDone;
  }
  return true;
}

bool LscMgrImp::initWithLscTuningProvider() {
  m_i4LogEn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lsc_mgr.log", 0);
  m_bdump = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lsc_mgr.dump", 0);
  if (EStageNone == m_stage) {
    auto pInitInfo = m_pLscTuningProvider->getInitInfo();
    if (pInitInfo == nullptr || !m_pPreCrop->is_crop_done) {
      LSC_WRN("Initial check fail, pInitInfo(%p) pre_crop_done(%d)",
          pInitInfo, m_pPreCrop->is_crop_done.load());
      return false;
    }

    if (m_otp_16_9 && !m_pPreCrop->is_crop_done_16_9) {
      LSC_WRN("Initial check fail, pre_crop_done_16_9(%d)",
          m_pPreCrop->is_crop_done_16_9.load());
      return false;
    }

    void* dst = memcpy(&m_rSensorCropWin, &pInitInfo->sensorCropWin,
                       sizeof(m_rSensorCropWin));
    m_eFullSensorMode = pInitInfo->fullSensorMode;
    m_u4NumSensorModes = pInitInfo->numSensorModes;
    m_rawFmtType = pInitInfo->rawFmtType;
    dst = memcpy(&m_rTransformCfg, pInitInfo->transformCfg,
                 sizeof(m_rTransformCfg));

    // Assign otp info
    {
      // Default 4:3
      auto SetOptType_ = [&](OtpInfo& dest) constexpr->void {
        uint8_t u1TblType = dest.data.LscTable.MtkLcsData.MtkLscType;
        if (u1TblType & (1 << 0)) {
          // send table via sensor hal
          dest.state = E_LSC_NO_OTP;
        } else if (u1TblType & (1 << 1)) {
          // do 1-to-3
          dest.state = E_LSC_WITH_MTK_OTP;
        }
        return;
      };
      m_otp_dft.data = pInitInfo->calData.SingleLsc;
      SetOptType_(m_otp_dft);

      // 2-full size sensor: 16:9
      if (pInitInfo->calData_16_9) {
        m_otp_16_9 = std::make_unique<OtpInfo>();
        m_otp_16_9->data = pInitInfo->calData_16_9->SingleLsc;
        SetOptType_(*m_otp_16_9);
      }
    }

    // Assign default flag by reference.
    {
      m_p_otp = &m_otp_dft;
      m_pCapLscTbl = m_CapLscTbl;
      m_p_fgFirstInit = &m_fgFirstInit;
      m_p_eAlignFlag = &m_eAlignFlag;
    }

    // 2-full size sensor:
    if (m_otp_16_9) {
      m_CapLscTbl_16_9 = std::make_unique<ILscTbl[]>(SHADING_SUPPORT_CT_NUM);
    }
    //
    m_mockMode = false;

    LSC_LOG(
        "CAM_CAL_SINGLE_EEPROM_DATA: u4Rot(%d), pLscData(%p), u1TblType(%d), "
        "m_eOtpState(%d), m_mockMode(%d), otp_16_9(%p)",
        m_otp_dft.data.TableRotation, &m_otp_dft.data.LscTable,
        m_otp_dft.data.LscTable.MtkLcsData.MtkLscType,
        m_otp_dft.state, m_mockMode, m_otp_16_9.get());
    m_stage = EStageInitDone;
  }
  return true;
}

bool LscMgrImp::config(const LSC_CONFIG_INFO_T& configInfo) {
  LSC_ASSERT(EStageNone != m_stage, "EStageNone == m_stage");

  // 2-full size sensor: check full size change
  bool change_to_4_3 = false;
  bool change_to_16_9 = false;
  auto& new_sensor_mode = configInfo.mapping_info.eSensorMode;

  if (m_otp_16_9) {
    change_to_4_3 = (IS_16_9_SENSOR_MODE(m_eSensorMode) &&
                     !IS_16_9_SENSOR_MODE(new_sensor_mode));
    change_to_16_9 = (!IS_16_9_SENSOR_MODE(m_eSensorMode) &&
                      IS_16_9_SENSOR_MODE(new_sensor_mode));
  }

  if (EStageInitDone == m_stage || change_to_4_3 || change_to_16_9) {
    // Update Tuning Data
    {
      m_pLscTuningProvider->updateTuningData(configInfo.mapping_info);
      m_db_sensor_name = m_pLscTuningProvider->getSensorName();
      m_prShadingLut = m_pLscTuningProvider->getShadingLut();
      m_prZoomLensPara = m_pLscTuningProvider->getZoomLensPara();
      m_prTsfExtPara = m_pLscTuningProvider->getTsfExtPara();
      m_lscWorkBufSize.in_x_max_grid_num =
          m_prShadingLut->ParaReserved[LSC_PARA_REV_MAX_GRID_X];
      m_lscWorkBufSize.in_y_max_grid_num =
          m_prShadingLut->ParaReserved[LSC_PARA_REV_MAX_GRID_Y];
      m_ShadingTrans.shading_get_workbuf_size(&m_lscWorkBufSize);
      LSC_LOG("Algorithm query working buf size for lsc: (%d)",
              m_lscWorkBufSize.out_trans_work_buf_size);

      uint32_t u4GridX = m_prShadingLut->GridXNum;
      uint32_t u4GridY = m_prShadingLut->GridYNum;
      for (int i = 0; i < m_u4NumSensorModes; i++) {
        m_rTransformCfg[i].u4GridX = u4GridX;
        m_rTransformCfg[i].u4GridY = u4GridY;
      }
    }

    // 2-full size sensor: check full size change
    if (m_otp_16_9) {
      auto change_common_ = [&]() constexpr->void {
        m_GoldenHwTbl = m_pCapLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE];
        int32_t i4W = m_rSensorCropWin[m_eFullSensorMode].u4W;
        int32_t i4H = m_rSensorCropWin[m_eFullSensorMode].u4H;
        int32_t i4GridX = m_rTransformCfg[m_eFullSensorMode].u4GridX;
        int32_t i4GridY = m_rTransformCfg[m_eFullSensorMode].u4GridY;
        m_GUAlignTbl.setConfig(i4W, i4H, i4GridX, i4GridY);
        return;
      };

      if (change_to_4_3) {
        m_eFullSensorMode = SENSOR_SCENARIO_ID_NORMAL_CAPTURE;
        m_p_otp = &m_otp_dft;
        m_pCapLscTbl = m_CapLscTbl;
        m_p_fgFirstInit = &m_fgFirstInit;
        m_p_eAlignFlag = &m_eAlignFlag;
        change_common_();
      }
      if (change_to_16_9) {
        m_eFullSensorMode = SENSOR_SCENARIO_ID_NORMAL_VIDEO;
        m_p_otp = m_otp_16_9.get();
        m_pCapLscTbl = m_CapLscTbl_16_9.get();
        m_p_fgFirstInit = &m_fgFirstInit_16_9;
        m_p_eAlignFlag = &m_eAlignFlag_16_9;
        change_common_();
      }

      if (change_to_4_3 || change_to_16_9) {
        LSC_LOG("2 full size: change to 4:3(%d) 16:9(%d) firstInit(%d) "
            "preCrop(%d) preCrop_16_9(%d)", change_to_4_3, change_to_16_9,
            *m_p_fgFirstInit, m_pPreCrop->is_crop_done.load(),
            m_pPreCrop->is_crop_done_16_9.load());
      }
    }

    if (*m_p_fgFirstInit) {
      m_rCurTrfmCfg = m_rTransformCfg[m_eFullSensorMode];
      // resolution and reset tables
      resetLscTbl();
    }
    loadEEPromDataFlow();
    loadTableFlow();

    bool skip_pre_crop_4_3 = false;
    // PreCrop for 16:9
    if (m_otp_16_9) {
      // change pre crop table as 4:3 <-> 16:9 change
      m_preCropCapTbl = {m_pCapLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE],
               m_GoldenHwTbl, m_GUAlignTbl, m_pCapLscTbl[E_LSC_FLASH]};
      if (change_to_16_9) {
        preCrop_16_9();
        skip_pre_crop_4_3 = true;
      }
    }

    // create thread for preCrop usage
    if (!skip_pre_crop_4_3 && !(m_pPreCrop->is_crop_done)) {
      m_preCropCapTbl = {m_pCapLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE],
                       m_GoldenHwTbl, m_GUAlignTbl, m_pCapLscTbl[E_LSC_FLASH]};
      m_preCropThread = std::thread(&LscMgrImp::preCrop, this);
      changeThreadSetting();
    }

    // TSF
    m_bitDepth = configInfo.bitDepth;
    if (!m_pTsf->isInit()) {
      uint32_t u4CapW = 0, u4CapH = 0;
      getRawSize((SENSOR_SCENARIO_ID_ENUM)m_eFullSensorMode, m_rSensorCropWin,
                 m_u4NumSensorModes, u4CapW, u4CapH);
      ILscTsf::TSF_INIT_INFO_T info = {.u4FullW = u4CapW,
                                       .u4FullH = u4CapH,
                                       .isOtpOnOff = getIsOtpOn(),
                                       .u4Rot = m_p_otp->data.TableRotation,
                                       .mockMode = m_mockMode,
                                       .eisMargin = configInfo.eisMargin,
                                       .rgbwEn = configInfo.isRgbwEn,
                                       .bitDepth = configInfo.bitDepth,
                                       .dataPool = m_data_pool.get()};
      m_pTsf->init(info);
    }

    m_stage = EStageConfigDone;
  } else {
    LSC_LOG("Not the 1st time, show info only");
    showResolutionInfo();
  }
  if (configInfo.isAovEnable) {
    m_pTsf->setOnOff(false);
  }
  m_pTsf->setUpdateFrameRate(configInfo.ishighFrameRate);
  m_eisMargin = configInfo.eisMargin;
  m_rgbwEn = configInfo.isRgbwEn;
  m_seamlessRequestID = 0;
  return true;
}

bool LscMgrImp::setParam(const LSC_PARAM_INFO_T& paramInfo) {
  bool result = true;
  bool setSensorModeResult = setSensorMode(paramInfo.seamlessSensorMode);
  setOnOff(paramInfo.fglscOnOff);
  setGyroData(paramInfo.gyroValue);
  setLockLsc(paramInfo.fglockLsc);
  setRequestID(paramInfo.request_id);
  if (paramInfo.fgSeamlessCap) {
    LSC_LOG("Seamless Capture, Request id = %d",
            (uint32_t)paramInfo.request_id);
    m_seamlessRequestID = paramInfo.request_id;
  }
  m_orientation = paramInfo.orientation;
  m_pTsf->setFDInfo(paramInfo.fgfdEnable, paramInfo.pFaces);
  result = setSensorModeResult;
  if (false == result) {
    LSC_ERR("result error: setSensorModeResult(%d)", setSensorModeResult);
  }
  return result;
}

void LscMgrImp::setLockLsc(bool fglockLsc) {
  m_fgLockLsc = mtk::isphal::GET_PROP("vendor.debug.lsc_mgr.lock", fglockLsc);
}

bool LscMgrImp::uninit() {
  LSC_LOG_BEGIN("m_i4SensorIdx(%d)", m_i4SensorIdx);

  bool result = true;
  if (m_pTsf->isInit()) {
    result = m_pTsf->uninit();
  }

  LSC_LOG_END("m_i4SensorIdx(%d)", m_i4SensorIdx);

  m_stage = EStageNone;
  m_pCurTblFromTSF = nullptr;
  m_pCurTblFromTSFCapTbl = nullptr;
  m_p_otp = nullptr;
  m_otp_16_9 = nullptr;
  m_pCapLscTbl = nullptr;
  m_data_pool = nullptr;
  m_p_eAlignFlag = nullptr;
  if (m_preCropThread.joinable()) {
    m_preCropThread.join();
  }
  return result;
}

bool LscMgrImp::resetLscTbl() {
  int32_t i4W = m_rSensorCropWin[m_eFullSensorMode].u4W;
  int32_t i4H = m_rSensorCropWin[m_eFullSensorMode].u4H;
  int32_t i4GridX = m_rTransformCfg[m_eFullSensorMode].u4GridX;
  int32_t i4GridY = m_rTransformCfg[m_eFullSensorMode].u4GridY;
  LSC_LOG_IF(m_i4LogEn, "Grid(%dx%d), WH(%dx%d)", i4GridX, i4GridY, i4W, i4H);
  for (int i = 0; i < SHADING_SUPPORT_CT_NUM; i++) {
    ILscTbl& rTbl = m_pCapLscTbl[i];
    rTbl.setConfig(i4W, i4H, i4GridX, i4GridY);
    rTbl.setData(&(m_prShadingLut->CapTable[i][0]), rTbl.getSize());
  }
  // m_rGoldenHwTbl will save shading table without corp/align
  m_GoldenHwTbl = m_pCapLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE];
  m_GUAlignTbl.setConfig(i4W, i4H, i4GridX, i4GridY);  // config GU align table

  return true;
}

bool LscMgrImp::loadTableFlow() {
  int32_t i4Opt123 = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.lsc_mgr.opt123", 0);

  LSC_LOG_IF(m_i4LogEn, "m_i4SensorIdx(%d), i4Opt123(%d)", m_i4SensorIdx,
             i4Opt123);

  if (i4Opt123 & 0x1) {
    resetLscTbl();
    (*m_p_eAlignFlag) = E_LSC_ALIGN_USE_CCT;
  }
  bool fgBypass123 = (i4Opt123 & 0x2) ? true : false;
  if ((*m_p_eAlignFlag) != E_LSC_ALIGN_MTK_OTP_ALIGN_OK) {
    if (fgBypass123) {
      LSC_LOG("LSC alignment is bypassed for debug purpose");
      (*m_p_eAlignFlag) = E_LSC_ALIGN_USE_CCT;
    } else {
      switch (m_p_otp->state) {
        case E_LSC_NO_OTP:
          (*m_p_eAlignFlag) = E_LSC_ALIGN_NO_OTP;
          break;
        case E_LSC_WITH_MTK_OTP:
          LSC_LOG_IF(m_i4LogEn, "MTK OTP: Do shading align");
          if (doShadingAlign()) {
            LSC_LOG_IF(m_i4LogEn, "MTK OTP: Do shading align ok");
            (*m_p_eAlignFlag) = E_LSC_ALIGN_MTK_OTP_ALIGN_OK;
          } else {
            LSC_LOG_IF(m_i4LogEn, "MTK OTP: Do shading align fail");
            (*m_p_eAlignFlag) = E_LSC_ALIGN_MTK_OTP_ALIGN_ERR;
          }
          break;
        default:
        case E_LSC_OTP_ERROR:
          (*m_p_eAlignFlag) = E_LSC_ALIGN_OTP_ERR;
          break;
      }
    }
  }
  if ((*m_p_eAlignFlag) != E_LSC_ALIGN_MTK_OTP_ALIGN_OK) {
    memset(m_GUAlignTbl.editData(), 0, m_GUAlignTbl.getSize());
  }
  LSC_LOG("m_eAlignFlag (%d)", *m_p_eAlignFlag);
  return true;
}

bool LscMgrImp::showResolutionInfo() {
  LSC_LOG_IF(m_i4LogEn, "u4NumSensorModes(%d)", m_u4NumSensorModes);

  for (int i = 0; i < m_u4NumSensorModes; i++) {
    const SensorCropInfo_T& rCrop = m_rSensorCropWin[i];
    LSC_LOG_IF(m_i4LogEn,
               "SensorMode(%d), full_0(%d,%d) crop1(%d,%d,%d,%d) resize(%d,%d) "
               "crop2(%d,%d,%d,%d) final size(%d,%d)",
               i, rCrop.w0, rCrop.h0, rCrop.x1, rCrop.y1, rCrop.w1, rCrop.h1,
               rCrop.w1r, rCrop.h1r, rCrop.x2, rCrop.y2, rCrop.w2, rCrop.h2,
               rCrop.u4W, rCrop.u4H);
    const ILscTable::TransformCfg_T& rCropCfg = m_rTransformCfg[i];
    LSC_LOG_IF(m_i4LogEn,
               "Crop CFG for lib ImgWH(%d,%d), outWH(%d,%d), Crop(%d,%d,%d,%d)",
               m_rSensorCropWin[m_eFullSensorMode].w2,
               m_rSensorCropWin[m_eFullSensorMode].h2, rCropCfg.u4ResizeW,
               rCropCfg.u4ResizeH, rCropCfg.u4X, rCropCfg.u4Y, rCropCfg.u4W,
               rCropCfg.u4H);
  }

  return true;
}

bool LscMgrImp::calSl2Config(uint32_t u4Wd,
                             uint32_t u4Ht,
                             SL2_CFG_T& rSl2Cfg) const {
  rSl2Cfg = calDefaultSl2Param(u4Wd, u4Ht);
  return true;
}

bool LscMgrImp::setSensorMode(SENSOR_SCENARIO_ID_ENUM eSensorMode) {
  LSC_ASSERT(eSensorMode < m_u4NumSensorModes,
             "Wrong sensor config, sensor Mode(%d) doesn't exist!",
             eSensorMode);
  LSC_ASSERT((EStageNone != m_stage) && (EStageInitDone != m_stage),
             "setsensormode before init or config");

  uint32_t u4Width = 0, u4Height = 0;
  getRawSize(eSensorMode, m_rSensorCropWin, m_u4NumSensorModes, u4Width,
             u4Height);
  if (eSensorMode != m_eSensorMode || m_stage == EStageConfigDone ||
      m_u4Width != u4Width || m_u4Height != u4Height) {
    // update config
    const bool sensorModeChanged = (m_eSensorMode != eSensorMode);
    LSC_LOG(
        "update config for eLscScn(%d -> %d): m_stage(%d), "
        "P1BinWxH(%dx%d -> %dx%d), sensorModeChanged(%d), "
        "m_fgFirstInit(%d), m_pCurTblForHW(%p), m_fgFirstInit_16_9(%d)",
        m_eSensorMode, eSensorMode, m_stage, m_u4Width, m_u4Height, u4Width,
        u4Height, sensorModeChanged, m_fgFirstInit, m_pCurTblForHW,
        m_fgFirstInit_16_9);

    SENSOR_SCENARIO_ID_ENUM old_sensor_mode = m_eSensorMode;
    m_eSensorMode = eSensorMode;
    ILscTable::TransformCfg_T preTrfmCfg = m_rCurTrfmCfg;
    bool fgResetTsf = true;

    // modify trfm cfg due to frontal bin
    uint32_t u4CapW = 0, u4CapH = 0;
    uint32_t u4TgW = 0, u4TgH = 0;
    if (getRawSize((SENSOR_SCENARIO_ID_ENUM)m_eFullSensorMode, m_rSensorCropWin,
                   m_u4NumSensorModes, u4CapW, u4CapH) &&
        (u4CapW != 0) && (u4CapH != 0) && (u4Width != 0) && (u4Height != 0)) {
      m_u4Width = u4Width;
      m_u4Height = u4Height;
      m_rCurTrfmCfg = m_rTransformCfg[static_cast<uint32_t>(eSensorMode)];
      LSC_LOG("Trfm(%d)[%dx%d -> %dx%d, crop(%d,%d,%d,%d)]", eSensorMode,
              preTrfmCfg.u4ResizeW, preTrfmCfg.u4ResizeH,
              m_rCurTrfmCfg.u4ResizeW, m_rCurTrfmCfg.u4ResizeH,
              m_rCurTrfmCfg.u4X, m_rCurTrfmCfg.u4Y, m_rCurTrfmCfg.u4W,
              m_rCurTrfmCfg.u4H);
      if (!(*m_p_fgFirstInit) && m_pPreCrop->is_crop_done) {
        LSC_LOG("Fast switch to sensormode(%d) table", eSensorMode);
        m_CurLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE] =
            m_pPreCrop->tbl[E_LSC_PRECROP_TBL][eSensorMode];
        m_CurLscTbl[E_LSC_FLASH] =
            m_pPreCrop->tbl[E_LSC_PRECROP_FLASHTBL][eSensorMode];
        m_curGUAlignTbl =
            m_pPreCrop->tbl[E_LSC_PRECROP_GUALIGNTBL][eSensorMode];
        m_curGoldenHwTbl =
            m_pPreCrop->tbl[E_LSC_PRECROP_GOLDENTBL][eSensorMode];
      } else {
        doShadingTrfm();
      }
      if (!(*m_p_fgFirstInit) && sensorModeChanged && m_pCurTblForHW) {
        REFORM_TBL_CFG_T reformCfg = {
            .old_sensor_mode = old_sensor_mode,
            .new_sensor_mode = m_eSensorMode,
            .oldTrfmCfg = preTrfmCfg,
            .newTrfmCfg = m_rCurTrfmCfg,
            .oldTblCfg = m_transformedTbl.getConfig(),
            .curTblForHW = *m_pCurTblForHW,
            .newSensorModeBaseTbl = m_CurLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE],
            .transformedTbl = m_transformedTbl};
        reformTbl(reformCfg, fgResetTsf);
      } else if ((*m_p_fgFirstInit)) {
        m_transformedTbl = m_CurLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE];
        fgResetTsf = true;
      } else {
        fgResetTsf = false;
      }
    } else {
      LSC_ASSERT(false, "Wrong size: Cap size(%dx%d), TG size scn(%d): (%dx%d)",
                 u4CapW, u4CapH, eSensorMode, u4TgW, u4TgH);
    }

    calSl2Config(m_u4Width, m_u4Height, m_Sl2Cfg);

    if (m_rawFmtType == NSCam::SENSOR_RAW_MONO) {
      LSC_LOG("Is mono sensor m_rawFmtType(%d), set TSF off", m_rawFmtType);
      m_pTsf->setIsMonoSensor(true);
      m_pTsf->setOnOff(false);
    }

    ILscTsf::TSF_CONFIG_INFO_T cfg = {
        .eSensorMode = eSensorMode,
        .pBaseTbl = &m_CurLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE],
        .pConfigTsfTbl = &m_transformedTbl,
        .fgResetTsf = fgResetTsf,
        .pGoldenHWtbl = &m_curGoldenHwTbl,
        .pGUAlignTbl = &m_curGUAlignTbl,
        .pFlashTbl = &m_CurLscTbl[E_LSC_FLASH],
        .TransformCfg = m_rCurTrfmCfg,
        .Sl2Cfg = m_Sl2Cfg};
    m_pTsf->setConfig(cfg);
    m_pCurTblForHW = &m_transformedTbl;
    m_stage = EStageSetSensorModeDone;
    *m_p_fgFirstInit = false;
  }
  return true;
}

void LscMgrImp::updateLsc() {
  int32_t dbg_ct = mtk::isphal::GET_PROP("vendor.debug.lsc_mgr.ct", -1);
  m_pCurTblForHW = &m_CurLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE];
  if (dbg_ct != -1 && dbg_ct < SHADING_SUPPORT_CT_NUM) {
    LSC_LOG_IF(m_i4LogEn, "debug ct index(%d)", dbg_ct);
    m_pCurTblForHW = &m_CurLscTbl[dbg_ct];
  }
}

void LscMgrImp::setTsfOnOff(bool fgOnOff) {
  m_pTsf->setOnOff(fgOnOff);
}

bool LscMgrImp::getTsfOnOff() const {
  return m_pTsf->getOnOff();
}

bool LscMgrImp::update(const TSF_INPUT_INFO_T& rInputInfo) {
  LSC_ASSERT(EStageSetSensorModeDone == m_stage,
             "EStageSetSensorModeDone != m_stage");
  bool result = true;
  const bool inputTrustable =
      (rInputInfo.driver_frame_id == m_seamlessRequestID);
  const bool isSeamlessMode = (m_seamlessRequestID != 0);
  if (inputTrustable && isSeamlessMode) {
    LSC_LOG("unlock! since frame id is same as driver_frame_id(%d) (%d)",
            (uint32_t)rInputInfo.driver_frame_id,
            (uint32_t)m_seamlessRequestID);
    setLockLsc(false);
    m_seamlessRequestID = 0;
  } else if (isSeamlessMode) {
    LSC_LOG(
        "KEEP LOCK lsc for seamless driver_frame_id(%d), "
        "m_seamlessRequestID(%d)",
        (uint32_t)rInputInfo.driver_frame_id, (uint32_t)m_seamlessRequestID);
    setLockLsc(true);
  } else {
    LSC_LOG_IF(m_i4LogEn,
               "Keep current lock behavior, seamless requsetid(%d), lock(%d)",
               (uint32_t)m_seamlessRequestID, m_fgLockLsc);
  }
  if (!m_fgLockLsc) {
    m_Tsf3AInfo = rInputInfo.rTsf3AInfo;
    TSF_INPUT_INFO_T tsfInputInfo = rInputInfo;
    tsfInputInfo.rTsf3AInfo.m_GyroData = m_i4GyroData;
    tsfInputInfo.u4FrmId = m_request_id;
    tsfInputInfo.eisMargin = m_eisMargin;
    tsfInputInfo.log_en = m_i4LogEn;
    tsfInputInfo.rTsf3AInfo.m_orient = m_orientation;
    LSC_LOG_IF(
        m_i4LogEn,
        "lsc_calc_info: eCmd(%d), u4FrmId(%d), "
        "CCT(%d), LV(%d), R_Gain(%d), G_Gain(%d), B_Gain(%d), "
        "FlashOnOff(%d), ISO(%d), shutter(%ld), ae_Y(%d), AeStable(%d), "
        "AeLock(%d), AwbLock(%d), "
        "FocusInf(%d), FocusMacro(%d), ZoomInf(%d), ZoomMacro(%d), "
        "FocusPos(%d), ZoomPos(%d), ratio(%d), buffer_id(%d), eisMargin(%d), "
        "orientation(%d)",
        tsfInputInfo.eCmd, (uint32_t)tsfInputInfo.u4FrmId,
        tsfInputInfo.rTsf3AInfo.m_u4CCT, tsfInputInfo.rTsf3AInfo.m_i4LV,
        tsfInputInfo.rTsf3AInfo.m_RGAIN, tsfInputInfo.rTsf3AInfo.m_GGAIN,
        tsfInputInfo.rTsf3AInfo.m_BGAIN, tsfInputInfo.rTsf3AInfo.m_FLASH_ON,
        tsfInputInfo.rTsf3AInfo.m_ISO, tsfInputInfo.rTsf3AInfo.m_Shutter,
        tsfInputInfo.rTsf3AInfo.m_Ae_Y, tsfInputInfo.rTsf3AInfo.m_isAeStable,
        tsfInputInfo.rTsf3AInfo.m_isAeLock, tsfInputInfo.rTsf3AInfo.m_isAwbLock,
        tsfInputInfo.rTsf3AInfo.m_FocusInf,
        tsfInputInfo.rTsf3AInfo.m_FocusMacro, tsfInputInfo.rTsf3AInfo.m_ZoomInf,
        tsfInputInfo.rTsf3AInfo.m_ZoomMacro,
        tsfInputInfo.rTsf3AInfo.m_CurFocusPos,
        tsfInputInfo.rTsf3AInfo.m_CurZoomPos, tsfInputInfo.rTsf3AInfo.m_Rto,
        (uint32_t)tsfInputInfo.driver_frame_id, tsfInputInfo.eisMargin,
        tsfInputInfo.rTsf3AInfo.m_orient);

    if (tsfInputInfo.oisPositionX && tsfInputInfo.oisPositionY) {
      LSC_LOG_IF(
          m_i4LogEn,
          "oisPositionX(%p), oisPositionY(%p), oisDataX(%f)(%f)(%f), "
          "oisDataY(%f)(%f)(%f)",
          tsfInputInfo.oisPositionX.get(), tsfInputInfo.oisPositionY.get(),
          tsfInputInfo.oisPositionX->at(0), tsfInputInfo.oisPositionX->at(1),
          tsfInputInfo.oisPositionX->at(2), tsfInputInfo.oisPositionY->at(0),
          tsfInputInfo.oisPositionY->at(1), tsfInputInfo.oisPositionY->at(2));
    }
    result = m_pTsf->update(tsfInputInfo);
  }
  return result;
}

void LscMgrImp::getTsfResult() {
  if (!m_fgLockLsc) {
    m_pTsf->updateTable(m_pCurTblFromTSF, m_pCurTblFromTSFCapTbl);
    m_pCurTblForHW = m_pCurTblFromTSF;
  } else {
    LSC_LOG_IF(m_i4LogEn, "Lock LSC, use previous table");
  }
  return;
}

void LscMgrImp::setRatio(uint32_t rto) {
  if (32 < rto) {
    LSC_WRN("Ratio(%d) is abnormal, use default value instead(32)", rto);
    m_u4Rto = 32;
  } else {
    m_u4Rto = rto;
  }
}

bool LscMgrImp::getResult(std::vector<uint8_t>* const output) {
  LSC_ASSERT(EStageSetSensorModeDone == m_stage,
             "EStageSetSensorModeDone != m_stage");
  NSCam::vectorFastResize<uint8_t>(sizeof(lsc_output_info), *output);
  auto outputInfo = reinterpret_cast<lsc_output_info*>(output->data());

  int32_t i4OnOff = mtk::isphal::GET_PROP("vendor.debug.lsc_mgr.enable", -1);
  if (i4OnOff != -1) {
    if (m_fgOnOff != i4OnOff) {
      m_fgOnOff = (i4OnOff ? true : false);
      LSC_LOG_IF(m_i4LogEn, "LSC on off change %d", m_fgOnOff);
    }
  }

  int32_t i4Tsf = mtk::isphal::GET_PROP("vendor.debug.lsc_mgr.manual_tsf", -1);
  if (i4Tsf != -1) {
    setTsfOnOff(i4Tsf ? true : false);
  }

  if (!getTsfOnOff()) {
    updateLsc();
  } else {
    LSC_LOG_IF(m_i4LogEn, "+ getTsfResult");
    getTsfResult();
    LSC_LOG_IF(m_i4LogEn, "- getTsfResult");
  }
  LSC_ASSERT(m_pCurTblForHW != nullptr, "m_pCurTblForHW == nullptr");
  ILscTable::Config rCfg = m_pCurTblForHW->getConfig();
  unsigned int u4XNum = rCfg.rCfgBlk.i4BlkX;
  unsigned int u4YNum = rCfg.rCfgBlk.i4BlkY;
  outputInfo->lsc_param = {.x_blk_num = u4XNum,
                           .y_blk_num = u4YNum,
                           .x_size = u4XNum * 4 * 4 * 8,
                           .y_size = 16,
                           .stride = u4XNum * 4 * 4 * 8};
  LSC_ASSERT((outputInfo->lsc_param.x_blk_num != 0) &&
                 (outputInfo->lsc_param.y_blk_num != 0),
             "x_blk_num(%d) or y_blk_num(%d) == 0",
             outputInfo->lsc_param.x_blk_num, outputInfo->lsc_param.y_blk_num);
  void* dst = ::memcpy(outputInfo->lsc_param.table, m_pCurTblForHW->getData(),
                       m_pCurTblForHW->getSize());
  outputInfo->isHqc = (m_pCurTblFromTSFCapTbl != nullptr);
  if (outputInfo->isHqc) {
    dst = ::memcpy(outputInfo->lsc_param_cap.table,
                   m_pCurTblFromTSFCapTbl->getData(),
                   m_pCurTblFromTSFCapTbl->getSize());
    LSC_LOG(
        "Update HQC table(%d %d %d %d %d %d %d %d %d)",
        outputInfo->lsc_param_cap.table[0], outputInfo->lsc_param_cap.table[1],
        outputInfo->lsc_param_cap.table[2], outputInfo->lsc_param_cap.table[3],
        outputInfo->lsc_param_cap.table[4], outputInfo->lsc_param_cap.table[5],
        outputInfo->lsc_param_cap.table[6], outputInfo->lsc_param_cap.table[7],
        outputInfo->lsc_param_cap.table[8]);
  }
  LSC_LOG_IF(m_i4LogEn, "lsc_param.table(%d %d %d %d %d %d %d %d %d)",
             outputInfo->lsc_param.table[0], outputInfo->lsc_param.table[1],
             outputInfo->lsc_param.table[2], outputInfo->lsc_param.table[3],
             outputInfo->lsc_param.table[4], outputInfo->lsc_param.table[5],
             outputInfo->lsc_param.table[6], outputInfo->lsc_param.table[7],
             outputInfo->lsc_param.table[8]);

  if (m_rgbwEn) {
    getWPathLsc(outputInfo->lsc_param_w);
  }

  getSlkResult(outputInfo->slk_param);
  getSlkResult(outputInfo->slk_param_w);
  outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_REGEN_Y_EN = 1;
  outputInfo->tsfs_r1.TSFS_DGAIN.bits.TSFS_GAIN = getTsfsGain();
  outputInfo->lsc_isp_info.tsfs_gain = m_u4TsfsGain;
  outputInfo->lsc_isp_info.orientation = m_orientation;
  dst = memcpy(&(outputInfo->lsc_isp_info.sl2_info), &(outputInfo->slk_param),
               sizeof(mtk_cam_uapi_slk_param_prot));
  outputInfo->lsc_isp_info.focus_range_mac = m_Tsf3AInfo.m_FocusMacro;
  outputInfo->lsc_isp_info.focus_range_inf = m_Tsf3AInfo.m_FocusInf;
  outputInfo->lsc_isp_info.focus_position = m_Tsf3AInfo.m_CurFocusPos;

  outputInfo->fgLscOnOff = m_fgOnOff;
  outputInfo->fgTsfOnOff = getTsfOnOff();
  outputInfo->lsc_isp_info.lscOnOff = m_fgOnOff;
  outputInfo->lsc_isp_info.tsfOnOff = getTsfOnOff();
  getDebugInfo(outputInfo->exif_debug_info);
  getCurrTblCfg(outputInfo->curCfgData, outputInfo->curRsvData);

  getTsfStatConf(outputInfo->tsf_stat_config);

  outputInfo->lsc_isp_info.lscApiMode = E_LSC_API_MTK_MODE;

  LSC_LOG_IF(m_i4LogEn,
             "lsc_debug: m_i4SensorIdx(%d), "
             "lsc_output_info: fgLscOnOff(%d), "
             "fgTsfOnOff(%d), fgOtpOnOff(%d), "
             "lsc_output_info: u4Ratio(%d), ShadingDbgInfo(%p), "
             "lsc_output_info: x_blk_num(%d), y_blk_num(%d), "
             "x_size(%d), y_size(%d), stride(%d), table(%p), "
             "- lsc_output_info: stat_horizontal_num(%d), "
             "stat_vertical_num(%d), "
             "lsc_isp_info: Gain(%d, %d, %d, %d, %d), lscApiMode(%d), "
             "lsc_cfg(%d, %d, %d, %d), ratio(%d), orientation(%d)",
             m_i4SensorIdx, outputInfo->fgLscOnOff, outputInfo->fgTsfOnOff,
             getIsOtpOn(), getRatio(), &outputInfo->exif_debug_info,
             outputInfo->lsc_param.x_blk_num, outputInfo->lsc_param.y_blk_num,
             outputInfo->lsc_param.x_size, outputInfo->lsc_param.y_size,
             outputInfo->lsc_param.stride, outputInfo->lsc_param.table,
             outputInfo->tsf_stat_config.horizontal_num,
             outputInfo->tsf_stat_config.vertical_num,
             outputInfo->lsc_isp_info.sl2_info.i4Gain0,
             outputInfo->lsc_isp_info.sl2_info.i4Gain1,
             outputInfo->lsc_isp_info.sl2_info.i4Gain2,
             outputInfo->lsc_isp_info.sl2_info.i4Gain3,
             outputInfo->lsc_isp_info.sl2_info.i4Gain4,
             outputInfo->lsc_isp_info.lscApiMode,
             outputInfo->curCfgData.i4GridX, outputInfo->curCfgData.i4GridY,
             outputInfo->curCfgData.i4ImgWd, outputInfo->curCfgData.i4ImgHt,
             outputInfo->curRsvData.u4HwRto,
             outputInfo->lsc_isp_info.orientation);

  return true;
}

void LscMgrImp::getWPathLsc(mtk_cam_uapi_lsc_param_prot& lsc_param_w) const {
  const ILscTable::Config& rCfg =
      m_CurLscTbl[E_LSC_LOW_COLOR_TEMPERATURE].getConfig();
  uint32_t u4XNum = rCfg.rCfgBlk.i4BlkX;
  uint32_t u4YNum = rCfg.rCfgBlk.i4BlkY;
  lsc_param_w = {.x_blk_num = u4XNum,
                 .y_blk_num = u4YNum,
                 .x_size = u4XNum * 4 * 4 * 8,
                 .y_size = 16,
                 .stride = u4XNum * 4 * 4 * 8};
  void* dst = memcpy(lsc_param_w.table,
                     m_CurLscTbl[E_LSC_LOW_COLOR_TEMPERATURE].getData(),
                     m_CurLscTbl[E_LSC_LOW_COLOR_TEMPERATURE].getSize());
  LSC_LOG_IF(m_i4LogEn, "lsc_param_w.table(%d %d %d %d %d %d %d %d %d)",
             lsc_param_w.table[0], lsc_param_w.table[1], lsc_param_w.table[2],
             lsc_param_w.table[3], lsc_param_w.table[4], lsc_param_w.table[5],
             lsc_param_w.table[6], lsc_param_w.table[7], lsc_param_w.table[8]);
}
void LscMgrImp::getSlkResult(mtk_cam_uapi_slk_param_prot& slk_param) {
  // set slk params
  if (getTsfOnOff()) {
    m_pTsf->updateSl2(m_Sl2Cfg);
  }
  SL2_CFG_T rSl2Cfg = m_Sl2Cfg;

  slk_param = {.center_x = rSl2Cfg.i4CenterX,
               .center_y = rSl2Cfg.i4CenterY,
               .radius_0 = rSl2Cfg.i4R0,
               .radius_1 = rSl2Cfg.i4R1,
               .radius_2 = rSl2Cfg.i4R2,
               .gain0 = rSl2Cfg.i4Gain0,
               .gain1 = rSl2Cfg.i4Gain1,
               .gain2 = rSl2Cfg.i4Gain2,
               .gain3 = rSl2Cfg.i4Gain3,
               .gain4 = rSl2Cfg.i4Gain4};

  LSC_LOG_IF(m_i4LogEn,
             "slk_param center_x(%d), center_y(%d), "
             "radius_0(%d), radius_1(%d), radius_2(%d), "
             "gain0(%d), gain1(%d), gain2(%d), gain3(%d), gain4(%d)",
             slk_param.center_x, slk_param.center_y, slk_param.radius_0,
             slk_param.radius_1, slk_param.radius_2, slk_param.gain0,
             slk_param.gain1, slk_param.gain2, slk_param.gain3,
             slk_param.gain4);
}

uint32_t LscMgrImp::getTsfsGain() {
  if (getTsfOnOff()) {
    m_u4TsfsGain = m_pTsf->getTsfsGain();
  }
  return m_u4TsfsGain;
}

void LscMgrImp::setGyroData(const std::array<int, 3>& gyroData) {
  m_i4GyroData = gyroData;
}

void LscMgrImp::getTsfStatConf(mtk_cam_uapi_tsf_param& tsf_stat_config) {
  if (m_pTsf) {
    uint32_t u4StatW, u4StatH;
    m_pTsf->getTsfsConfig(u4StatW, u4StatH);
    tsf_stat_config.horizontal_num = u4StatW;
    tsf_stat_config.vertical_num = u4StatH;
  } else {  // set to default
    tsf_stat_config.horizontal_num = 40;
    tsf_stat_config.vertical_num = 30;
  }
}
void LscMgrImp::getTsfo(uint8_t* pOutput) {
  if (m_pTsf) {
    m_pTsf->getTsfo(pOutput);
  } else {
    LSC_LOG_IF(m_i4LogEn, "tsf not enabled, return");
  }
}

inline static void setDebugTag(SHADING_DEBUG_INFO_T& a_rCamDebugInfo,
                               uint32_t a_u4ID,
                               int32_t a_i4Value) {
  a_rCamDebugInfo.Tag[a_u4ID].u4FieldID =
      AAATAG(AAA_DEBUG_SHADING_MODULE_ID, a_u4ID, 0);
  a_rCamDebugInfo.Tag[a_u4ID].u4FieldValue = a_i4Value;
}

int32_t LscMgrImp::getDebugInfo(SHADING_DEBUG_INFO_T& rShadingDbgInfo) {
  void* dst = memset(&rShadingDbgInfo, 0, sizeof(rShadingDbgInfo));

  if (m_pCurTblForHW != nullptr) {
    ILscTable::ConfigBlk rCfg = m_pCurTblForHW->getConfig().rCfgBlk;
    uint32_t u4Rto = m_u4Rto;

    setDebugTag(rShadingDbgInfo, SHAD_TAG_VERSION,
                (uint32_t)SHAD_DEBUG_TAG_VERSION);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_1TO3_EN,
                (uint32_t)((*m_p_eAlignFlag) << 16));
    setDebugTag(rShadingDbgInfo, SHAD_TAG_SCENE_IDX, (uint32_t)m_eSensorMode);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CT_IDX, (uint32_t)2);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_CTL_DMA_EN,
                (uint32_t)(m_u4Rto << 16) | m_fgOnOff);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_RATIO, u4Rto);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSCI_BASE_ADDR, 0);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_CTL_EN1, (uint32_t)m_fgOnOff);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_GAIN_TH,
                (uint32_t)0 /*debug.gain_th.val*/);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_FULLW,
                (uint32_t)m_rSensorCropWin[m_eFullSensorMode].w0);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_FULLH,
                (uint32_t)m_rSensorCropWin[m_eFullSensorMode].h0);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_REW,
                (uint32_t)m_rCurTrfmCfg.u4ResizeW);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_REH,
                (uint32_t)m_rCurTrfmCfg.u4ResizeH);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_CRW,
                (uint32_t)m_rCurTrfmCfg.u4W);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_CRH,
                (uint32_t)m_rCurTrfmCfg.u4H);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_OFFW,
                (uint32_t)m_rCurTrfmCfg.u4X);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_OFFH,
                (uint32_t)m_rCurTrfmCfg.u4Y);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_BORDER, (uint32_t)0);
    setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_ORIEN,
                (uint32_t)m_p_otp->data.TableRotation);
    // Tsf
    bool fgTsfOnOff = false;
    if (m_pTsf) {
      fgTsfOnOff = m_pTsf->getOnOff();
      if (fgTsfOnOff) {
        m_pTsf->setDebugInfo(static_cast<void*>(&rShadingDbgInfo));
      }
    }
    setDebugTag(rShadingDbgInfo, SHAD_TAG_TSF_EN, fgTsfOnOff);
  }
  return 0;
}

int32_t LscMgrImp::getCurrTblCfg(ILscTable::Config& config,
                                 ILscTable::RsvdData& rsvData) const {
  if (m_pCurTblForHW) {
    config = m_pCurTblForHW->getConfig();
    rsvData.u4HwRto = m_u4Rto;
  }
  return 0;
}

bool LscMgrImp::fastSwitchTransform(
    const LSC_FASTTRANSFORM_INFO_T& fastswitchtransforminfo,
    const void* lsc_info,
    std::vector<uint8_t>* const output) {
  LSC_ASSERT(EStageSetSensorModeDone == m_stage,
             "fastSwitchTransform before SetSensorMode");
  LSC_LOG("fastSwitchTransform");
  output->resize(sizeof(lsc_output_info));
  void* dst = memcpy(output->data(), lsc_info, sizeof(lsc_output_info));
  auto outputInfo = reinterpret_cast<lsc_output_info*>(output->data());
  ILscTable::Config TblCfg = outputInfo->curCfgData;
  ILscTbl oldTbl;
  oldTbl.setConfig(TblCfg);
  oldTbl.setData(outputInfo->lsc_param.table, MTK_CAM_LSCI_TABLE_SIZE);
  ILscTbl newTbl;
  newTbl.setConfig(TblCfg);
  ILscTbl baseCropTbl;

  if (m_pPreCrop->is_crop_done) {
    baseCropTbl = m_pPreCrop->tbl[
        E_LSC_PRECROP_TBL][fastswitchtransforminfo.newSensorMode];
  } else {
    shadingTrfmCore(baseCropTbl, m_pCapLscTbl[E_LSC_HIGH_COLOR_TEMPERATURE],
                    m_rTransformCfg[fastswitchtransforminfo.newSensorMode]);
  }

  REFORM_TBL_CFG_T reformCfg = {
      .old_sensor_mode = m_eSensorMode,
      .new_sensor_mode = fastswitchtransforminfo.newSensorMode,
      .oldTrfmCfg = m_rTransformCfg[m_eSensorMode],
      .newTrfmCfg = m_rTransformCfg[fastswitchtransforminfo.newSensorMode],
      .oldTblCfg = TblCfg,
      .curTblForHW = oldTbl,
      .newSensorModeBaseTbl = baseCropTbl,
      .transformedTbl = newTbl};
  bool fgResetTsf = true;
  reformTbl(reformCfg, fgResetTsf);

  dst = memcpy(outputInfo->lsc_param.table, newTbl.getData(), newTbl.getSize());

  // Calculate SLK register
  uint32_t u4Width = 0, u4Height = 0;
  SL2_CFG_T Sl2Cfg;
  getRawSize(fastswitchtransforminfo.newSensorMode, m_rSensorCropWin,
             m_u4NumSensorModes, u4Width, u4Height);
  if ((u4Width != 0) && (u4Height != 0)) {
    calSl2Config(u4Width, u4Height, Sl2Cfg);

    outputInfo->slk_param = {.center_x = Sl2Cfg.i4CenterX,
                             .center_y = Sl2Cfg.i4CenterY,
                             .radius_0 = Sl2Cfg.i4R0,
                             .radius_1 = Sl2Cfg.i4R1,
                             .radius_2 = Sl2Cfg.i4R2,
                             .gain0 = Sl2Cfg.i4Gain0,
                             .gain1 = Sl2Cfg.i4Gain1,
                             .gain2 = Sl2Cfg.i4Gain2,
                             .gain3 = Sl2Cfg.i4Gain3,
                             .gain4 = Sl2Cfg.i4Gain4};
    outputInfo->curCfgData = newTbl.getConfig();
  } else {
    LSC_ASSERT(false, "Wrong size: size(%dx%d), TG size scn(%d)", u4Width,
               u4Height, fastswitchtransforminfo.newSensorMode);
  }

  return true;
}

bool LscMgrImp::updateTsfPlus(const void* pTsfso,
                              uint32_t* pInput,
                              uint32_t* pOutput) {
  // tsf plus
  TSF_PLUS_CONF tsf_plus_struct = {};
  tsf_plus_struct.init_hw_coef_prev = nullptr;
  tsf_plus_struct.init_hw_coef = pInput;
  LSC_ASSERT(m_pCurTblForHW != nullptr, "m_pCurTblForHW == nullptr");
  ILscTable::Config rCfg = m_pCurTblForHW->getConfig();
  tsf_plus_struct.trfm.input.grid_x = rCfg.i4GridX;
  tsf_plus_struct.trfm.input.grid_y = rCfg.i4GridY;
  tsf_plus_struct.flow_cns_en = 1;
  tsf_plus_struct.tsfso_buffer =
      const_cast<uint32_t*>(reinterpret_cast<const uint32_t*>(pTsfso));

  tsf_plus_struct.tsf_para = m_pLscTuningProvider->getTsfPara();
  tsf_plus_struct.atNVRAM_LSC_info.TSF_extend_para =
      m_pLscTuningProvider->getTsfExtPara();
  tsf_plus_struct.atNVRAM_LSC_info.SHADING_DATA =
      m_pLscTuningProvider->getShadingLut();

  tsf_plus_struct.trfm.input.img_width = m_u4Width;
  tsf_plus_struct.trfm.input.img_height = m_u4Height;
  tsf_plus_struct.tsfso_width = TSFS_BLOCK_WIDTH;
  tsf_plus_struct.tsfso_height = TSFS_BLOCK_HEIGHT;
  tsf_plus_struct.LscRA = m_u4Rto;
  tsf_plus_struct.awb_isLock[0] = 0;
  tsf_plus_struct.en_log = 1;
  tsf_plus_struct.skip_cap_tmp_smth = 1;

  LSC_LOG(
      "TSF_Plus input: init_hw_coef_prev(%p), init_hw_coef(%p), tsf_para(%p), "
      "tsfso_buffer(%p), grid_x(%d), grid_y(%d), img_width(%d), "
      "img_height(%d), tsfso_w/h(%d/%d), "
      "TSF_extend_para(%p), SHADING_DATA(%p), LscRA(%d), "
      "awb_isLock(%d), en_log(%d), flow_cns_en(%d), skip_tmps(%d)",
      tsf_plus_struct.init_hw_coef_prev, tsf_plus_struct.init_hw_coef,
      tsf_plus_struct.tsf_para, tsf_plus_struct.tsfso_buffer,
      tsf_plus_struct.trfm.input.grid_x, tsf_plus_struct.trfm.input.grid_y,
      tsf_plus_struct.trfm.input.img_width,
      tsf_plus_struct.trfm.input.img_height,
      tsf_plus_struct.tsfso_width,
      tsf_plus_struct.tsfso_height,
      tsf_plus_struct.atNVRAM_LSC_info.TSF_extend_para,
      tsf_plus_struct.atNVRAM_LSC_info.SHADING_DATA, tsf_plus_struct.LscRA,
      tsf_plus_struct.awb_isLock[0], tsf_plus_struct.en_log,
      tsf_plus_struct.flow_cns_en, tsf_plus_struct.skip_cap_tmp_smth);

  LSC_RESULT tsfPlusResult = S_LSC_CONVERT_OK;
  tsfPlusResult = m_ShadingTrans.TSF_Plus(pOutput, tsf_plus_struct);
  if (tsfPlusResult != S_LSC_CONVERT_OK) {
    LSC_ERR("TSF_Plus transform fail, restore to original table");
    ::memcpy(pOutput, pInput, MTK_IMG_LSCI_TABLE_SIZE);
  }

  return true;
}

bool LscMgrImp::oneShotLsc(const LSC_ONESHOT_INFO_T& oneShotInfo,
                           uint8_t* tsf_prior2_gain,
                           uint32_t* pOutput,
                           void* pShadingDbgInfo) {
  std::lock_guard<std::mutex> lock(m_one_shot_lock);
  if (!initWithLscTuningProvider()) {
    LSC_WRN("No streaming info, skip one shot lsc!");
    return false;
  }
  LSC_CONFIG_INFO_T configInfo = {.mapping_info = oneShotInfo.mapping_info,
                                  .ishighFrameRate = false,
                                  .isAovEnable = false,
                                  .eisMargin = 0,
                                  .isRgbwEn = false,
                                  .bitDepth = oneShotInfo.bitDepth};
  config(configInfo);
  const uint32_t sensorMode_temp =
      static_cast<const uint32_t>(oneShotInfo.mapping_info.eSensorMode);
  const SENSOR_SCENARIO_ID_ENUM sensorMode =
      static_cast<const SENSOR_SCENARIO_ID_ENUM>(sensorMode_temp);
  setSensorMode(sensorMode);
  LSC_PARAM_INFO_T paramInfo = {.seamlessSensorMode = sensorMode,
                                .fglscOnOff = true,
                                .gyroValue = {},
                                .fglockLsc = false,
                                .request_id = 0,
                                .fgSeamlessCap = false,
                                .fgfdEnable = oneShotInfo.fgfdEnable,
                                .pFaces = oneShotInfo.pfaces,
                                .orientation = oneShotInfo.rTsf3AInfo.m_orient};
  setParam(paramInfo);
  m_pTsf->setFDInfoViaArea(oneShotInfo.m_faceNum, oneShotInfo.m_faceRect);
  TSF_INPUT_INFO_T tsfInput = {.eCmd = E_TSF_CMD_HQC,
                               .out_tsfso_r1 = oneShotInfo.out_tsfso_r1,
                               .out_tsfso_r2 = oneShotInfo.out_tsfso_r2,
                               .mapping_info = oneShotInfo.mapping_info,
                               .rTsf3AInfo = oneShotInfo.rTsf3AInfo,
                               .is_sw_tsfs = true};
  tsfInput.rTsf3AInfo.m_FLASH_ON =
      (oneShotInfo.mapping_info.eFlash != EFlash_No) ? true : false;
  update(tsfInput);
  // Set Shading debug info
  if (pShadingDbgInfo != nullptr) {
    SHADING_DEBUG_INFO_T& rShadingDbgInfo =
        *reinterpret_cast<SHADING_DEBUG_INFO_T*>(pShadingDbgInfo);
    getDebugInfo(rShadingDbgInfo);
  }
  getTsfResult();
  if (tsf_prior2_gain) {
    m_pTsf->getTsfPrior2Gain(tsf_prior2_gain);
  }
  LSC_LOGI(
      "tsfso_r1:%p, tsfso_r2:%p, focus_pos:%d, focus_macro:%d, "
      "focus_inf:%d, LV:%d tsf_prior2_gain:%p, sens_m(%d)",
      tsfInput.out_tsfso_r1.ptr, tsfInput.out_tsfso_r2.ptr,
      tsfInput.rTsf3AInfo.m_CurFocusPos, tsfInput.rTsf3AInfo.m_FocusMacro,
      tsfInput.rTsf3AInfo.m_FocusInf, tsfInput.rTsf3AInfo.m_i4LV,
      tsf_prior2_gain, sensorMode);
  ::memcpy(pOutput, m_pCurTblFromTSFCapTbl->getData(),
           m_pCurTblFromTSFCapTbl->getSize());
  uninit();
  return true;
}

bool LscMgrImp::oneShotConfig(const LSC_CONFIG_INFO_T& configInfo) {
  std::lock_guard<std::mutex> lock(m_one_shot_lock);
  if (!initWithLscTuningProvider()) {
    LSC_WRN("No streaming info, skip one shot lsc!");
    return false;
  }

  LSC_LOGI("");

  config(configInfo);
  setSensorMode(static_cast<const SENSOR_SCENARIO_ID_ENUM>(
      configInfo.mapping_info.eSensorMode));
  uninit();

  return true;
}

ILscDataPool* LscMgrImp::getDataPool() {
  return m_data_pool.get();
}
