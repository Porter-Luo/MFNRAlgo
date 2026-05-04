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
#define LOG_TAG "TsfImp"

#include <aaa/lsc_mgr/lsc_mtk/TsfImp.h>

#include <mtkcam-interfaces/def/PriorityDefs.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>
#include <sys/prctl.h>
#include <sys/resource.h>

#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

#include <ShadingLinkUtil.h>
#include <mtkcam-core/aaa/aaahal/source/Hal3A/utils/property_utils.h>

#include <LscUtil.h>
#include <aaa_hal_private.h>
#include <faces.h>
#include <private/aaa_utils.h>
#include <array>
#include <future>
#include <iomanip>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#define MY_INST NS3Av3::INST_T<TsfImp>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultiton;

ILscTsf* TsfImp::createInstance(uint32_t const sensor_idx,
                                uint64_t const user_id) {
  if (sensor_idx >= SENSOR_IDX_MAX) {
    LSC_ERR("Unsupport sensor Index: %d", sensor_idx);
    return nullptr;
  }
  MY_INST& rSingleton = gMultiton[std::make_pair(sensor_idx, user_id)];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<TsfImp>(sensor_idx, user_id);
  });
  return rSingleton.instance.get();
}

TsfImp::TsfImp(uint32_t sensorIdx, uint64_t userId)
    : m_userId(userId),
      m_i4SensorIdx(sensorIdx),
      m_eSensorMode(SENSOR_SCENARIO_ID_NORMAL_CAPTURE),
      m_i4LogEn(0),
      m_u4FullW(0),
      m_u4FullH(0),
      m_stepCountOfUpdateRate(DEFAULT_UPDATE_RATE),
      m_curStep(DEFAULT_UPDATE_RATE),
      m_updateFrameCount(0),
      m_curCmd(E_TSF_CMD_IDLE),
      m_bTSF(false),
      m_bTSFAlgInit(false),
      m_rLscBaseTbl(),
      m_rStat(),
      m_rTransformCfg(),
      m_algoOutput{},
      m_hqcOutput{},
      m_GoldenHwTbl(),
      m_GUAlignTbl(),
      m_FlashTbl(),
      m_u4RingIdx(0),
      m_prTsf(nullptr),
      m_rTsfEnvInfo(),
      m_rTsfLscParam(),
      m_rTsfResult(),
      m_fgThreadExec(false),
      m_taskQue(nullptr),
      m_blockW(TSFS_BLOCK_WIDTH),
      m_blockH(TSFS_BLOCK_HEIGHT),
      m_prevFocusPos(0),
      m_stage(EStageNone),
      m_isOtpOnOff(true),
      m_isMonoSensor(false),
      m_prShadingLut(nullptr),
      m_prZoomLensPara(nullptr),
      m_prTsfExtPara(nullptr),
      m_ptsfPara(nullptr),
      m_ptsfData(nullptr),
      m_pLscTuningProvider(nullptr),
      m_workingBuffer(nullptr),
      m_debugDumpBuffer(nullptr),
      m_bwaitDone(false),
      m_eisMargin(0),
      m_fdEnable(false),
      m_faceNum(0),
      m_faceRect{},
      m_faceMetaEn(false),
      m_ndd_data{},
      m_ndd_category(NSCam::TuningUtils::eCategory::kSTREAMING),
      m_rgbwEn(false) {
  m_rStat.u4Ratio = 32;
  m_rStat.vecStatR1.resize(TSFSO_R1_SIZE);
  m_rStat.vecStatR2.resize(TSFSO_R2_SIZE);
  m_pLscTuningProvider = LscTuningProvider::getInstance(sensorIdx, userId);
  for (auto& it : m_algoOutput) {
    it.tsfRingGainTbl.setType(NSIspTuning::ILscTable::GAIN_FIXED);
  }
  m_hqcOutput.tsfRingGainTbl.setType(NSIspTuning::ILscTable::GAIN_FIXED);
  LSC_LOG("m_pLscTuningProvider(%p)", m_pLscTuningProvider);
}

TsfImp::~TsfImp() {}

void TsfImp::createTsf() {
  m_prTsf = MTKTsf::createInstance();
  if (!m_prTsf) {
    LSC_ERR("NULL TSF instance");
    m_bTSF = false;
  } else {
    MTK_TSF_GET_ENV_INFO_STRUCT tsfGetEnvInfo;
    tsfGetEnvInfo.init_x_blk_max =
        m_prShadingLut->ParaReserved[LSC_PARA_REV_MAX_GRID_X];
    tsfGetEnvInfo.init_y_blk_max =
        m_prShadingLut->ParaReserved[LSC_PARA_REV_MAX_GRID_Y];
    m_prTsf->TsfFeatureCtrl(MTKTSF_FEATURE_GET_ENV_INFO, 0, &tsfGetEnvInfo);
    LSC_LOG(
        "MTKTSF_FEATURE_GET_ENV_INFO, "
        "working buffer size(%d), debug buffer size(%d), m_workingBuffer(%p)",
        tsfGetEnvInfo.WorkingBuffSize, tsfGetEnvInfo.DebugDumpBuffSize,
        m_workingBuffer.get());
    void* dst = nullptr;
    // allocate working buffer
    m_workingBuffer =
        std::make_unique<uint8_t[]>(tsfGetEnvInfo.WorkingBuffSize);
    dst = ::memset(m_workingBuffer.get(),
                          0, tsfGetEnvInfo.WorkingBuffSize);
    m_out_tsf_prior2_gain =
        std::make_unique<uint8_t[]>(MTK_IMG_LSCI_TABLE_SIZE);
    m_in_ccm_matrix =
        std::make_unique<int32_t[]>(kCcmMatrixSize);
    m_in_ggm_lut =
        std::make_unique<int32_t[]>(kGgmLutSize);

    // allocate debug dump buf
    m_debugDumpBuffer =
        std::make_unique<uint8_t[]>(tsfGetEnvInfo.DebugDumpBuffSize);
    dst = ::memset(m_debugDumpBuffer.get(), 0, tsfGetEnvInfo.DebugDumpBuffSize);
    m_rTsfResult.DebugDumpBuf =
        reinterpret_cast<int32_t*>(m_debugDumpBuffer.get());
    INdd* ndd = INdd::getInstance();
    m_rTsfResult.EnableNDD = ndd && ndd->is_enable_ndd();

    m_rTsfEnvInfo.WorkingBufAddr =
        reinterpret_cast<uint32_t*>(m_workingBuffer.get());

    m_rTsfEnvInfo.is_have_otp = m_isOtpOnOff;
  }
}

void TsfImp::destroyInstance() {}

bool TsfImp::init(const TSF_INIT_INFO_T& input) {
  getPropInt("vendor.debug.lsc_tsf.log", reinterpret_cast<int*>(&m_i4LogEn), 0);

  m_lsc_asst = ILscMgrAsst::CreateInstance(LOG_TAG);
  m_taskQue = NSCam::CTM::CentralTaskMgr::createQueue(
      NSCam::CTM::CentralTaskMgr::QueueParam("TsfTask",
                                             NSCam::CTM::kGlobalSerial));
  m_data_pool = input.dataPool;

  m_u4FullW = input.u4FullW;
  m_u4FullH = input.u4FullH;
  m_isOtpOnOff = input.isOtpOnOff;
  m_prShadingLut = m_pLscTuningProvider->getShadingLut();

  // Get config paramter to check if tsf is needed
  m_bTSF = m_prShadingLut->EnableReserved[LSC_EN_REV_SW_TSF];
  if (input.mockMode) {
    m_bTSF = false;
  }
  m_eisMargin = input.eisMargin;
  m_rgbwEn = input.rgbwEn;
  m_rTsfEnvInfo.Bitdepth = input.bitDepth;
  createTsf();
  LSC_LOG("Is TSF enabled by tuning parameter(%d), eisMargin(%d), "
      "data_pool(%p)", m_bTSF, m_eisMargin, m_data_pool);
  m_stage = EStageInitDone;
  return true;
}

bool TsfImp::uninit() {
  LSC_LOG_BEGIN("Sensor(%d)", m_i4SensorIdx);
  flush();
  m_taskQue = nullptr;
  destroyTsf();

  m_stage = EStageNone;
  m_workingBuffer = nullptr;
  m_debugDumpBuffer = nullptr;
  m_lsc_asst = nullptr;

  LSC_LOG_END("Sensor(%d)", m_i4SensorIdx);
  return true;
}

bool TsfImp::loadOtpDataForTsf() {
  return true;
}

void TsfImp::destroyTsf() {
  LSC_LOG_BEGIN("Sensor(%d)", m_i4SensorIdx);

  m_prTsf->TsfExit();
  m_prTsf->destroyInstance(m_prTsf);

  LSC_LOG_END("Sensor(%d)", m_i4SensorIdx);
}

bool TsfImp::tsfResetTbl(const ILscTbl* pInputTbl,
                         const SL2_CFG_T& /* rSl2Cfg */) {
  for (auto& it : m_algoOutput) {
    it.tsfRingTbl = *pInputTbl;
  }
  m_hqcOutput.tsfRingTbl = *pInputTbl;

  return true;
}

bool TsfImp::tsfInit() {
  MRESULT ret = S_TSF_OK;

  LSC_LOG_BEGIN("Sensor(%d)", m_i4SensorIdx);

  m_prTsf->TsfExit();

  m_rTsfEnvInfo.ImgWidth = m_blockW;
  m_rTsfEnvInfo.ImgHeight = m_blockH;

  m_rTsfEnvInfo.SensorWidth = m_rLscBaseTbl.getConfig().i4ImgWd;
  m_rTsfEnvInfo.SensorHeight = m_rLscBaseTbl.getConfig().i4ImgHt;

  // tsf tuning para/data
  m_ptsfPara = m_pLscTuningProvider->getTsfPara();
  m_ptsfData = m_pLscTuningProvider->getTsfData();
  m_prZoomLensPara = m_pLscTuningProvider->getZoomLensPara();
  m_prTsfExtPara = m_pLscTuningProvider->getTsfExtPara();

  m_rTsfEnvInfo.Para = m_ptsfData;
  m_rTsfEnvInfo.pTuningPara = m_ptsfPara;
  m_rTsfEnvInfo.aLSC_NVRAM_info.SHADING_DATA = m_prShadingLut;
  m_rTsfEnvInfo.aLSC_NVRAM_info.ZoomLensPara = m_prZoomLensPara;
  m_rTsfEnvInfo.aLSC_NVRAM_info.TSF_extend_para = m_prTsfExtPara;

  m_rTsfEnvInfo.DebugAddr = nullptr;
  m_rTsfEnvInfo.DebugFlag = 0;
  m_rTsfEnvInfo.pLscConfig = &m_rTsfLscParam;
  m_rTsfEnvInfo.BaseShadingTbl =
      reinterpret_cast<int32_t*>(m_rLscBaseTbl.editData());
  // base luma table
  m_rTsfEnvInfo.LSCShadingTbl =
      reinterpret_cast<int32_t*>(m_GoldenHwTbl.editData());
  m_rTsfEnvInfo.FlashShadingTbl =
      reinterpret_cast<int32_t*>(m_FlashTbl.editData());

  // GU Aligh table
  m_rTsfEnvInfo.gu_coef_table =
      reinterpret_cast<uint32_t*>(m_GUAlignTbl.editData());

  LSC_LOG_IF(
      m_i4LogEn,
      "BaseTbl, ImgWd(%d), ImgHt(%d), Size(%d), GridX(%d), GridY(%d), "
      "BlkX(%d), BlkY(%d), BlkW(%d), BlkH(%d), LastW(%d), LastH(%d), Type(%d), "
      "Bayer(%d)\n, "
      "ImgWidth(%d), ImgHeight(%d), "
      "BaseShadingTbl(%p), pLscConfig(%p), "
      "DebugAddr(%p), DebugFlag(%d)",
      m_rLscBaseTbl.getConfig().i4ImgWd, m_rLscBaseTbl.getConfig().i4ImgHt,
      m_rLscBaseTbl.getSize(), m_rLscBaseTbl.getConfig().i4GridX,
      m_rLscBaseTbl.getConfig().i4GridY,
      m_rLscBaseTbl.getConfig().rCfgBlk.i4BlkX,
      m_rLscBaseTbl.getConfig().rCfgBlk.i4BlkY,
      m_rLscBaseTbl.getConfig().rCfgBlk.i4BlkW,
      m_rLscBaseTbl.getConfig().rCfgBlk.i4BlkH,
      m_rLscBaseTbl.getConfig().rCfgBlk.i4BlkLastW,
      m_rLscBaseTbl.getConfig().rCfgBlk.i4BlkLastH, m_rLscBaseTbl.getType(),
      m_rLscBaseTbl.getBayer(), m_rTsfEnvInfo.ImgWidth, m_rTsfEnvInfo.ImgHeight,
      m_rTsfEnvInfo.BaseShadingTbl, m_rTsfEnvInfo.pLscConfig,
      m_rTsfEnvInfo.DebugAddr, m_rTsfEnvInfo.DebugFlag);
  // init
  ret = m_prTsf->TsfInit(&m_rTsfEnvInfo, nullptr);

  m_prTsf->TsfReset();

  LSC_LOG_END("Sensor(%d)", m_i4SensorIdx);

  return (ret == S_TSF_OK);
}

bool TsfImp::convert(const TSF_INPUT_STAT_T& rInputStat,
                     ILscTbl* pInputTbl,
                     MTK_TSF_SET_PROC_INFO_STRUCT& rProcInfo) const {
  // AWB stat
  rProcInfo.ShadingTbl = reinterpret_cast<uint32_t*>(pInputTbl->editData());
  rProcInfo.ImgAddr = const_cast<uint32_t*>(
      reinterpret_cast<const uint32_t*>(rInputStat.vecStatR1.data()));
  rProcInfo.ImgAddrBright = const_cast<uint32_t*>(
      reinterpret_cast<const uint32_t*>(rInputStat.vecStatR2.data()));
  rProcInfo.OIS_positionX = const_cast<double*>(rInputStat.oisPositionX.data());
  rProcInfo.OIS_positionX = const_cast<double*>(rInputStat.oisPositionY.data());
  rProcInfo.LscRA = rInputStat.rTsf3AInfo.m_Rto;
  rProcInfo.frame_num = m_updateFrameCount;
  rProcInfo.curMode = rInputStat.featureMode;

  // 3A Info
  rProcInfo.ae_Y = rInputStat.rTsf3AInfo.m_Ae_Y;
  rProcInfo.ae_LV = rInputStat.rTsf3AInfo.m_i4LV;
  rProcInfo.ae_ISO = rInputStat.rTsf3AInfo.m_ISO;
  rProcInfo.ae_LV_IDX = rInputStat.param.lvIdx;
  rProcInfo.awb_CCT_IDX = rInputStat.param.ctIdx;
  rProcInfo.ae_shutter = rInputStat.rTsf3AInfo.m_Shutter;
  rProcInfo.ae_isStable = rInputStat.rTsf3AInfo.m_isAeStable;
  rProcInfo.ae_isLock[0] = rInputStat.rTsf3AInfo.m_isAeLock;
  rProcInfo.ae_isFlash = rInputStat.rTsf3AInfo.m_FLASH_ON;
  rProcInfo.awb_CCT = rInputStat.rTsf3AInfo.m_u4CCT;
  rProcInfo.awb_GainR = rInputStat.rTsf3AInfo.m_RGAIN;
  rProcInfo.awb_GainG = rInputStat.rTsf3AInfo.m_GGAIN;
  rProcInfo.awb_GainB = rInputStat.rTsf3AInfo.m_BGAIN;
  rProcInfo.awb_isLock[0] = rInputStat.rTsf3AInfo.m_isAwbLock;
  rProcInfo.GyroValue[0] = rInputStat.rTsf3AInfo.m_GyroData[0];
  rProcInfo.GyroValue[1] = rInputStat.rTsf3AInfo.m_GyroData[1];
  rProcInfo.GyroValue[2] = rInputStat.rTsf3AInfo.m_GyroData[2];
  rProcInfo.focus_dac_inf = (rInputStat.rTsf3AInfo.m_FocusInf == 0)
                                ? rProcInfo.focus_dac_inf
                                : rInputStat.rTsf3AInfo.m_FocusInf;
  rProcInfo.focus_dac_macro = (rInputStat.rTsf3AInfo.m_FocusMacro == 0)
                                  ? rProcInfo.focus_dac_macro
                                  : rInputStat.rTsf3AInfo.m_FocusMacro;
  rProcInfo.zoom_dac_inf = (rInputStat.rTsf3AInfo.m_ZoomInf == 0)
                               ? rProcInfo.zoom_dac_inf
                               : rInputStat.rTsf3AInfo.m_ZoomInf;
  rProcInfo.zoom_dac_macro = (rInputStat.rTsf3AInfo.m_ZoomMacro == 0)
                                 ? rProcInfo.zoom_dac_macro
                                 : rInputStat.rTsf3AInfo.m_ZoomMacro;
  rProcInfo.af_zoom_dac_now = rInputStat.rTsf3AInfo.m_CurZoomPos;
  rProcInfo.af_focus_dac_now = rInputStat.rTsf3AInfo.m_CurFocusPos;
  rProcInfo.af_focus_dac_prev = m_prevFocusPos;

  rProcInfo.pTsfData = m_ptsfData;
  rProcInfo.pTsfPara = m_ptsfPara;

  // EIS INFO
  rProcInfo.eis_margin = m_eisMargin;
  rProcInfo.tripod = rInputStat.param.isTripod;
  rProcInfo.face_num = rInputStat.face_num;
  rProcInfo.orient = rInputStat.rTsf3AInfo.m_orient;
  void* dst = memcpy(rProcInfo.face_rect,
                     rInputStat.FDRect, sizeof(rInputStat.FDRect));

  // ISP INFO
  if (m_data_pool) {
    rProcInfo.pIn_CCM_matrix = m_in_ccm_matrix.get();
    rProcInfo.pIn_GGM_LUT = m_in_ggm_lut.get();
    m_data_pool->GetLatestInfo([&](const LscDataSet& src) {
      ::memcpy(rProcInfo.pIn_CCM_matrix,
          src.ccm_matrix, sizeof(src.ccm_matrix));
      rProcInfo.CCM_ACC = src.ccm_acc;

      ::memcpy(rProcInfo.pIn_GGM_LUT, src.ggm_lut, sizeof(src.ggm_lut));
      rProcInfo.GGM_LUT_END_VAR = src.ggm_lut_end_var;
    });
    LSC_LOG_IF(m_i4LogEn, "Tripod(%d) ccm_matrix(%d, %d, %d, %d) ccm_acc(%d) "
        "ggm_lut(%d, %d, %d, %d) ggm_lut_end_var(%d)",
        rProcInfo.tripod, rProcInfo.pIn_CCM_matrix[0],
        rProcInfo.pIn_CCM_matrix[1],
        rProcInfo.pIn_CCM_matrix[2],
        rProcInfo.pIn_CCM_matrix[3],
        rProcInfo.CCM_ACC,
        rProcInfo.pIn_GGM_LUT[0],
        rProcInfo.pIn_GGM_LUT[1],
        rProcInfo.pIn_GGM_LUT[2],
        rProcInfo.pIn_GGM_LUT[3],
        rProcInfo.GGM_LUT_END_VAR);
  }

  return true;
}

void TsfImp::doUpdateFunc() {
  LSC_LOG_IF(m_i4LogEn, "Update TSF");

  const uint32_t outputRingTableIndex = (m_u4RingIdx + 1) % RING_TBL_NUM;

  ILscTbl* pInputTbl = &m_algoOutput[m_u4RingIdx].tsfRingTbl;
  ILscTbl* pOutputTbl = &m_algoOutput[outputRingTableIndex].tsfRingTbl;
  ILscTbl* pOutputGainTbl = &m_algoOutput[outputRingTableIndex].tsfRingGainTbl;

  tsfBatch(m_rStat, pInputTbl, pOutputTbl, pOutputGainTbl);

  TSF_ALGO_REGISTER_OUTPUT_T& algoOupt = m_algoOutput[outputRingTableIndex];
  algoOupt.gainForTSFO = m_rTsfResult.GainForTSFSO;
  algoOupt.slkOutput = calSl2Param(pOutputGainTbl);
  void* dst = memcpy(algoOupt.exifData.data(), m_rTsfResult.ExifData,
                     sizeof(m_rTsfResult.ExifData));

  m_u4RingIdx = outputRingTableIndex;
  ++m_updateFrameCount;
  m_fgThreadExec = false;
  LSC_LOG_IF(m_i4LogEn, "Update TSF done with index(%d)", m_u4RingIdx.load());
}

void TsfImp::doUpdateHQCFunc() {
  LSC_LOG_IF(m_i4LogEn, "Update HQC TSF");

  ILscTbl* pInputTbl = &m_algoOutput[m_u4RingIdx].tsfRingTbl;
  ILscTbl* pOutputTbl = &m_hqcOutput.tsfRingTbl;
  ILscTbl* pOutputGainTbl = &m_hqcOutput.tsfRingGainTbl;

  tsfBatch(m_rStat, pInputTbl, pOutputTbl, pOutputGainTbl);

  TSF_ALGO_REGISTER_OUTPUT_T& algoOupt = m_hqcOutput;
  algoOupt.gainForTSFO = m_rTsfResult.GainForTSFSO;
  algoOupt.slkOutput = calSl2Param(pOutputGainTbl);
  void* dst = memcpy(algoOupt.exifData.data(), m_rTsfResult.ExifData,
                     sizeof(m_rTsfResult.ExifData));
  ++m_updateFrameCount;
  LSC_LOG_IF(m_i4LogEn, "Update TSF HQC done");
}

void TsfImp::tsfBatch(const TSF_INPUT_STAT_T& rInputStat,
                      ILscTbl* pInputTbl,
                      ILscTbl* pOutputTbl,
                      ILscTbl* pOutputGainTbl) {
  MRESULT ret = S_TSF_OK;

  MTK_TSF_SET_PROC_INFO_STRUCT ProcInfo = {};
  convert(rInputStat, pInputTbl, ProcInfo);

  m_rTsfResult.ShadingTbl = reinterpret_cast<uint32_t*>(pOutputTbl->editData());
  m_rTsfResult.ShadingGainTbl =
      reinterpret_cast<uint32_t*>(pOutputGainTbl->editData());
  m_rTsfResult.u4TblSize = pOutputTbl->getSize();
  m_rTsfResult.u4GainTblSize = pOutputGainTbl->getSize();
  m_rTsfResult.pOut_TSF_Prior2_Gain =
      reinterpret_cast<int32_t*>(m_out_tsf_prior2_gain.get());

  m_prTsf->TsfReset();
  // batch
  ret = m_prTsf->TsfFeatureCtrl(MTKTSF_FEATURE_BATCH_FULL, &ProcInfo,
                                &m_rTsfResult);
  if (ret != S_TSF_OK) {
    LSC_ERR(
        "Error(0x%08x): MTKTSF_FEATURE_BATCH_FULL, reset table to previous one",
        ret);
    *pOutputTbl = *pInputTbl;
    m_prTsf->TsfReset();
  }

  // save previous dac
  m_prevFocusPos = ProcInfo.af_focus_dac_now;
  m_bwaitDone = (MTK_FEATURE_SHAD_CAPTURE == ProcInfo.curMode) ? true : false;
}

SL2_PARAM_STRUCT TsfImp::calSl2Param(ILscTbl* pInputGainTbl) {
  SL2_PARAM_STRUCT sl2Param = {};
  CALC_SLK_SHAPE_INPUT_T calcSlkShapeInput = {
      .raw_wd = static_cast<unsigned int>(m_rTsfLscParam.raw_wd),
      .raw_ht = static_cast<unsigned int>(m_rTsfLscParam.raw_ht),
      .in_grid_x = static_cast<unsigned int>(m_rTsfLscParam.x_grid_num),
      .in_grid_y = static_cast<unsigned int>(m_rTsfLscParam.y_grid_num),
      .baseGain = 8192,
      .gridGain = reinterpret_cast<int32_t*>(pInputGainTbl->editData()),
      .log_en = static_cast<bool>(m_i4LogEn),
  };
  callCalcSlkShape(calcSlkShapeInput, sl2Param);
  return sl2Param;
}

void TsfImp::dumpDebugData() {
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    void* buffer = 0;
    int size = 0;
    std::stringstream ss;
    ss << "s" << std::setw(2) << std::setfill('0') << m_i4SensorIdx << "_c"
       << std::setw(6) << std::setfill('0') << m_updateFrameCount << "_f"
       << std::setw(4) << std::setfill('0') << (uint32_t)m_rStat.u4FrmId << "_m"
       << std::setw(2) << std::setfill('0') << m_eSensorMode << "_t"
       << m_curCmd;
#ifdef MTKCAM_RGBW_EN
    m_ndd_data.stage = m_rgbwEn ? EStage_P1_RGBWM : EStage_P1;
#else
    m_ndd_data.stage = EStage_P1;
#endif
    m_ndd_data.sensorId =
        static_cast<NSCam::TuningUtils::eSensorId>(m_i4SensorIdx);
    m_ndd_data.sttId = static_cast<int32_t>(m_rStat.stt_id);
    m_ndd_data.userstring = ss.str();

    buffer = m_algoOutput[m_u4RingIdx].tsfRingTbl.editData();
    size = m_algoOutput[m_u4RingIdx].tsfRingTbl.getSize();
    ndd->submit_request(m_ndd_category, NSCam::TuningUtils::eModule::kLSC_IN,
                        m_ndd_data, buffer, size);

    buffer = reinterpret_cast<void*>(m_rTsfResult.DebugDumpBuf);
    size = m_rTsfResult.DebugDumpBufSize;
    ndd->submit_request(m_ndd_category,
                        NSCam::TuningUtils::eModule::kLSC_OUTINFO, m_ndd_data,
                        buffer, size);

    const uint32_t outputRingTableIndex = (m_u4RingIdx + 1) % RING_TBL_NUM;
    buffer = (E_TSF_CMD_HQC == m_curCmd)
                 ? m_hqcOutput.tsfRingTbl.editData()
                 : m_algoOutput[outputRingTableIndex].tsfRingTbl.editData();
    size = (E_TSF_CMD_HQC == m_curCmd)
               ? m_hqcOutput.tsfRingTbl.getSize()
               : m_algoOutput[outputRingTableIndex].tsfRingTbl.getSize();
    ndd->submit_request(m_ndd_category, NSCam::TuningUtils::eModule::kLSC_OUT,
                        m_ndd_data, buffer, size);

    buffer = const_cast<void*>(
        reinterpret_cast<const void*>(m_rStat.vecStatR1.data()));
    size = m_rStat.vecStatR1.size();
    ndd->submit_request(m_ndd_category, NSCam::TuningUtils::eModule::kTSFDBG_R1,
                        m_ndd_data, buffer, size);

    buffer = const_cast<void*>(
        reinterpret_cast<const void*>(m_rStat.vecStatR2.data()));
    size = m_rStat.vecStatR2.size();
    ndd->submit_request(m_ndd_category, NSCam::TuningUtils::eModule::kTSFDBG_R2,
                        m_ndd_data, buffer, size);
  }
}

bool TsfImp::updateSl2(SL2_CFG_T& rSl2Cfg) const {
  const SL2_PARAM_STRUCT& rSL2 = (E_TSF_CMD_HQC == m_curCmd)
                                     ? m_hqcOutput.slkOutput
                                     : m_algoOutput[m_u4RingIdx].slkOutput;

  checkSl2Param(rSL2, m_i4LogEn);
  void* dst = memcpy(&rSl2Cfg, &rSL2, sizeof(SL2_CFG_T));

  return true;
}

uint32_t TsfImp::getTsfsGain() const {
  uint32_t tsfGain = m_algoOutput[m_u4RingIdx].gainForTSFO;
  if (0 == tsfGain) {
    LSC_ERR("Invalid TSFSO Gain, use default value");
    return 1024;
  }
  return tsfGain;
}

void TsfImp::getTsfPrior2Gain(uint8_t* out_ptr) const {
  LSC_ASSERT(out_ptr != nullptr, "out_ptr is null!");
  memcpy(out_ptr, m_out_tsf_prior2_gain.get(), TSFSO_R1_SIZE);
}

inline static void setDebugTag(SHADING_DEBUG_INFO_T& a_rCamDebugInfo,
                               uint32_t a_u4ID,
                               int32_t a_i4Value) {
  a_rCamDebugInfo.Tag[a_u4ID].u4FieldID =
      AAATAG(AAA_DEBUG_SHADING_MODULE_ID, a_u4ID, 0);
  a_rCamDebugInfo.Tag[a_u4ID].u4FieldValue = a_i4Value;
}

bool TsfImp::setDebugInfo(void* pDbgInfo) const {
  if (pDbgInfo == nullptr) {
    LSC_ERR("NULL pDbgInfo!");
    return false;
  }

  // V2
  SHADING_DEBUG_INFO_T& rShadingDbgInfo =
      *reinterpret_cast<SHADING_DEBUG_INFO_T*>(pDbgInfo);
  setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_STATW,
              (uint32_t)m_rTsfEnvInfo.ImgWidth);
  setDebugTag(rShadingDbgInfo, SHAD_TAG_CAM_LSC_STATH,
              (uint32_t)m_rTsfEnvInfo.ImgHeight);
  LSC_RESVERED_STRUCT resvered_buffer;
  MTKLscUtil::LscVirtualChannel(&resvered_buffer);
  for (int i = SHAD_TAG_CAM_LSC_CP_0; i <= SHAD_TAG_CAM_LSC_CP_7; i++) {
    setDebugTag(rShadingDbgInfo, i,
                resvered_buffer.buffer[i - SHAD_TAG_CAM_LSC_CP_0]);
  }

  const int32_t* pTsfExif = (E_TSF_CMD_HQC == m_curCmd)
                                ? m_hqcOutput.exifData.data()
                                : m_algoOutput[m_u4RingIdx].exifData.data();
  for (int i = SHAD_TAG_CNT1; i < SHAD_TAG_END; i++) {
    setDebugTag(rShadingDbgInfo, i, *pTsfExif++);
  }

  return true;
}

bool TsfImp::setOnOff(bool fgOnOff) {
  if (m_isMonoSensor) {
    m_bTSF = false;
    LSC_LOG_IF(m_i4LogEn,
               "Is Mono sensor, overwrite fgOnOff(%d) with m_bTSF(%d)", fgOnOff,
               m_bTSF);
    return true;
  }
  LSC_LOG_IF(m_i4LogEn, "(%d)", fgOnOff);
  m_bTSF = fgOnOff;
  return true;
}

bool TsfImp::getOnOff() const {
  return m_bTSF;
}

bool TsfImp::setConfig(const TSF_CONFIG_INFO_T& cfg) {
  LSC_LOG_BEGIN();
  LSC_ASSERT(EStageNone != m_stage, "EStageNone == m_stage");
  flush();

  m_GoldenHwTbl = *(cfg.pGoldenHWtbl);
  m_GUAlignTbl = *(cfg.pGUAlignTbl);
  m_FlashTbl = *(cfg.pFlashTbl);
  m_eSensorMode = cfg.eSensorMode;
  m_rLscBaseTbl = *(cfg.pBaseTbl);
  m_rTransformCfg = cfg.TransformCfg;
  ILscTable::Config rTblCfg = cfg.pBaseTbl->getConfig();
  // config table
  m_rTsfLscParam.raw_wd = rTblCfg.i4ImgWd;
  m_rTsfLscParam.raw_ht = rTblCfg.i4ImgHt;
  m_rTsfLscParam.x_offset = 0;
  m_rTsfLscParam.y_offset = 0;
  m_rTsfLscParam.block_wd = rTblCfg.rCfgBlk.i4BlkW;
  m_rTsfLscParam.block_ht = rTblCfg.rCfgBlk.i4BlkH;
  m_rTsfLscParam.x_grid_num = rTblCfg.i4GridX;
  m_rTsfLscParam.y_grid_num = rTblCfg.i4GridY;
  m_rTsfLscParam.block_wd_first = rTblCfg.rCfgBlk.i4BlkFirstW;
  m_rTsfLscParam.block_ht_first = rTblCfg.rCfgBlk.i4BlkFirstH;
  m_rTsfLscParam.block_wd_last = rTblCfg.rCfgBlk.i4BlkLastW;
  m_rTsfLscParam.block_ht_last = rTblCfg.rCfgBlk.i4BlkLastH;

  for (auto& it : m_algoOutput) {
    it.tsfRingTbl.setConfig(m_rTransformCfg.u4W, m_rTransformCfg.u4H,
                            m_rTransformCfg.u4GridX, m_rTransformCfg.u4GridY);
    it.tsfRingGainTbl.setConfig(m_rTransformCfg.u4W, m_rTransformCfg.u4H,
                                m_rTransformCfg.u4GridX,
                                m_rTransformCfg.u4GridY);
    void* dst = memcpy(&(it.slkOutput), &(cfg.Sl2Cfg), sizeof(SL2_CFG_T));
  }
  m_hqcOutput.tsfRingTbl.setConfig(m_rTransformCfg.u4W, m_rTransformCfg.u4H,
                                   m_rTransformCfg.u4GridX,
                                   m_rTransformCfg.u4GridY);
  m_hqcOutput.tsfRingGainTbl.setConfig(m_rTransformCfg.u4W, m_rTransformCfg.u4H,
                                       m_rTransformCfg.u4GridX,
                                       m_rTransformCfg.u4GridY);

  LSC_LOGI(
      "Sensor(%d), Scn(%d), WxH(%dx%d), Grid(%dx%d), "
      "raw_wd(%d), raw_ht(%d), block_wd(%d), block_ht(%d), xgrid(%d), "
      "ygrid(%d), wd_first(%d), ht_first(%d), wd_last(%d), ht_last(%d)",
      m_i4SensorIdx, cfg.eSensorMode, rTblCfg.i4ImgWd, rTblCfg.i4ImgHt,
      rTblCfg.i4GridX, rTblCfg.i4GridY, m_rTsfLscParam.raw_wd,
      m_rTsfLscParam.raw_ht, m_rTsfLscParam.block_wd, m_rTsfLscParam.block_ht,
      m_rTsfLscParam.x_grid_num, m_rTsfLscParam.y_grid_num,
      m_rTsfLscParam.block_wd_first, m_rTsfLscParam.block_ht_first,
      m_rTsfLscParam.block_wd_last, m_rTsfLscParam.block_ht_last);

  if (cfg.fgResetTsf) {
    tsfResetTbl(cfg.pConfigTsfTbl, cfg.Sl2Cfg);
  }
  m_updateFrameCount = 1;
  if (tsfInit()) {
    m_bTSFAlgInit = true;
  }
  m_stage = EStageConfigDone;

  LSC_LOG_END();
  return true;
}

bool TsfImp::update(const TSF_INPUT_INFO_T& rInputInfo) {
  if (m_bTSFAlgInit && m_bTSF) {
    m_curCmd = rInputInfo.eCmd;
    LSC_LOG_IF(m_i4LogEn,
               "m_curStep(%d), m_stepCountOfUpdateRate(%d), m_curCmd(%d), "
               "requireTsfDone(%d)",
               m_curStep, m_stepCountOfUpdateRate, m_curCmd, requireTsfDone());
    if (E_TSF_CMD_IDLE == m_curCmd) {
      LSC_ERR("Invalide cmd, return");
      return true;
    }
    m_ndd_data = rInputInfo.ndd_data;
    m_ndd_category = rInputInfo.ndd_category;
    if (requireTsfDone()) {
      auto handle = NSCam::CTM::CentralTaskMgr::asyncPost(
          m_taskQue,
          NSCam::CTM::kTypePriorityDefault | NSCam::CTM::kTypeNeedFuture,
          [=]() {
            updateTsfInputInfo(rInputInfo);
            (E_TSF_CMD_HQC == m_curCmd) ? doUpdateHQCFunc() : doUpdateFunc();
          });
      handle->get_future().wait();
    } else if (m_curStep >= m_stepCountOfUpdateRate && !m_fgThreadExec) {
      updateTsfInputInfo(rInputInfo);
      m_fgThreadExec = true;
      m_curStep = 0;
      m_taskHandle = NSCam::CTM::CentralTaskMgr::asyncPost(
          m_taskQue,
          NSCam::CTM::kTypePriorityDefault | NSCam::CTM::kTypeNeedFuture,
          std::bind(&TsfImp::doUpdateFunc, this));
    } else {
      ++m_curStep;
    }
  }
  return true;
}

void TsfImp::updateTsfInputInfo(const TSF_INPUT_INFO_T& rInputInfo) {
  // update tuning data from LscTuningDataProvider
  m_pLscTuningProvider->updateTsfTuningData(rInputInfo.mapping_info);
  m_ptsfPara = m_pLscTuningProvider->getTsfPara();
  m_ptsfData = m_pLscTuningProvider->getTsfData();
  m_eisMargin = rInputInfo.eisMargin;

  m_rStat.put(rInputInfo, m_lsc_asst);
  m_rStat.face_num = m_fdEnable ? m_faceNum : 0;
  void* dst = memcpy(m_rStat.FDRect, m_faceRect, sizeof(m_faceRect));
}

void TsfImp::updateTable(ILscTbl*& result, ILscTbl*& result_cap) {
  LSC_ASSERT(EStageConfigDone == m_stage, "EStageConfigDone != m_stage");
  result = &m_algoOutput[m_u4RingIdx].tsfRingTbl;
  if (E_TSF_CMD_HQC == m_curCmd) {
    LSC_LOG("update table with HQC buffer");
    result_cap = &m_hqcOutput.tsfRingTbl;
  } else {
    result_cap = nullptr;
  }
  dumpDebugData();
  return;
}

bool TsfImp::requireTsfDone() const {
  bool ret = false;
  if (E_TSF_CMD_HQC == m_curCmd || 1 == m_updateFrameCount ||
      true == m_bwaitDone) {
    ret = true;
  }
  return ret;
}

bool TsfImp::isInit() const {
  return (EStageNone != m_stage);
}

bool TsfImp::getTsfsConfig(uint32_t& u4StatW, uint32_t& u4StatH) const {
  u4StatW = m_blockW;
  u4StatH = m_blockH;
  return true;
}

void TsfImp::getTsfo(uint8_t* pOutput) const {
  LSC_ASSERT(m_rStat.vecStatR1.size() == TSFSO_R1_SIZE,
             "TSFSO_R1 Size check failed ! real(%u)/exp(%u)",
             (uint32_t)m_rStat.vecStatR1.size(), (uint32_t)TSFSO_R1_SIZE);
  void* dst = memcpy(pOutput, m_rStat.vecStatR1.data(),
                              m_rStat.vecStatR1.size());
}

void TsfImp::setUpdateFrameRate(const bool isHighFrameRate) {
  m_stepCountOfUpdateRate =
      m_prShadingLut->ParaReserved[LSC_PARA_REV_TSF_UPDATE_RATE];
  if (isHighFrameRate)
    m_stepCountOfUpdateRate = m_stepCountOfUpdateRate * 2 + 1;
  m_curStep = m_stepCountOfUpdateRate;
  LSC_LOG("TSF will be update every %d frames", m_stepCountOfUpdateRate + 1);
}

void TsfImp::setFDInfo(bool fdEnable, void* pFaces) {
  m_fdEnable = fdEnable;
  LSC_LOG_IF(m_i4LogEn, "fdEnable(%d)", m_fdEnable);
  MtkCameraFaceMetadata* pFaceMetadata =
      reinterpret_cast<MtkCameraFaceMetadata*>(pFaces);
  if (m_fdEnable && pFaces) {
    m_faceNum = pFaceMetadata->number_of_faces;
    for (uint32_t i = 0; i < m_faceNum; i++) {
      m_faceRect[i][0] = pFaceMetadata->faces[i].rect[0];
      m_faceRect[i][1] = pFaceMetadata->faces[i].rect[1];
      m_faceRect[i][2] = pFaceMetadata->faces[i].rect[2];
      m_faceRect[i][3] = pFaceMetadata->faces[i].rect[3];
      LSC_LOG_IF(m_i4LogEn, "face_num(%d), rect(%d, %d, %d, %d)", i,
                 m_faceRect[i][0], m_faceRect[i][1], m_faceRect[i][2],
                 m_faceRect[i][3]);
    }
    m_faceMetaEn = true;
  } else {
    m_faceNum = 0;
    m_faceMetaEn = false;
  }
}

void TsfImp::setFDInfoViaArea(uint32_t faceNum,
                              const int32_t (&faceRect)[15][4]) {
  if (!m_faceMetaEn) {
    m_faceNum = faceNum;
    memcpy(m_faceRect, faceRect, sizeof(m_faceRect));
  }
}

void TsfImp::flush() {
  LSC_LOG("Sensor(%d) m_fgThreadExec(%d) m_taskHandle(%p)",
      m_i4SensorIdx, m_fgThreadExec.load(), m_taskHandle.get());
  if (m_taskHandle) {
    m_taskHandle->get_future().wait();
    m_taskHandle = nullptr;
  }
}
