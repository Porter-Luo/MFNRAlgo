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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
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
#define LOG_TAG "af_mgr"
#define LOG_TAG_ALGO "afalgo"

#include <af_mgr.h>

// #include <aaa_trace.h>

#include <array>
#include <memory>
#include <mutex>
#include <vector>

#include "mtkcam-interfaces/utils/std/StlUtils.h"
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/**
 * @brief AF manager interface
 */
static AFUtilFuncPtr alg_m_util_list = {0};

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define MGR_SENSOR_IDX_MAX 20
#define MY_INST_AFMGR INST_T<AfMgr>
static std::array<MY_INST_AFMGR, MGR_SENSOR_IDX_MAX> gMultitonAFMgr;

AfMgr& AfMgr::GetInstance(int32_t sensor_idx) {
  if (sensor_idx >= MGR_SENSOR_IDX_MAX || sensor_idx < 0) {
    sensor_idx = 0;
  }

  MY_INST_AFMGR& rSingleton = gMultitonAFMgr[sensor_idx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AfMgr>(sensor_idx);
  });

  // AFMGR_LOGD("[%s] SensorDev(%d), SensorIdx(%d) instance(%p)\n",
  // __FUNCTION__, sensorDev, i4SensorIdx, &(*(rSingleton.instance)));

  return *(rSingleton.instance);
}

AfMgr::AfMgr(int32_t sensor_idx) {
  memset(&m_sConfigInput, 0, sizeof(ConfigAFInput_T));
  memset(&m_sConfigOutput, 0, sizeof(ConfigAFOutput_T));
  memset(&m_sStartInput, 0, sizeof(StartAFInput_T));
  memset(&m_sStartOutput, 0, sizeof(StartAFOutput_T));
  memset(&m_sDoAFInput, 0, sizeof(DoAFInput_T));
  memset(&m_sDoAFOutput, 0, sizeof(DoAFOutput_T));
  m_sAFInput = &m_sDoAFInput.afInput;
  m_sAFSetupAfoInput = &m_sDoAFInput.afSetupAfoInput;
  m_sAFOutput = &m_sDoAFOutput.afOutput;
  m_sAFDebugOutput = &m_sDoAFOutput.afDebugOutput;

  m_curNvramIndex = 0;
  memset(&m_sAFIrgCommand, 0, sizeof(AFIrregularCommand_T));
  memset(&m_sTuneMappingInfo, 0, sizeof(AFTuneMappingInfo_T));
  memset(&m_mgrAFOutputInfo, 0, sizeof(af_output_info));

  s_pIAfCxU = NULL;
  m_pAfoBuf = NULL;
  memset(&m_sAFHwConfigOutput, 0, sizeof(AFHwCfgOutput_T));

  // m_mainLock
  m_i4Users = 0;
  m_i4IsCctOper = 0;
  m_i4CctAfMode = 0;
  m_i4CctTriggerAf = 0;
  m_i4CctMfPos = 0;
  // m_i4CctAfArea

  m_i4EnableAF = -1;
  m_i4isAFStarted = 0;
  m_bLDAFEn = false;
  m_bSDAFEn = false;

  m_eLIB3A_AFMode = AF_ALGO_MODE_AFS;
  m_eAFStatePre = m_eAFState = E_AF_INACTIVE;
  m_lensState = 0;

  m_bForceTrigger = false;
  m_bTriggerCmdVlid = false;
  m_bLatchROI = false;
  m_bLock = false;
  m_bNeedLock = false;
  m_i4IsEnterCam = 0;
  // m_i4IsZSD           = 0;

  m_aCurEMAFFlag = m_aPreEMAFFlag = 0;  // for EMAF mode select: FullScan /
                                        // AdvFullScan / Temperature Calibration
  m_aAdvFSRepeatTime = 10;
  m_bWaitForceTrigger = false;
  m_bPauseAF = false;
  m_i4UnPauseReqNum = 0;

  m_eEvent = EVENT_NONE;
  m_u4ReqMagicNum = m_u4StaMagicNum = m_u4ConfigHWNum = m_u4LatestResNum = 0;
  // m_u4ConfigLatency   = 0;
  m_u8SofTimeStamp = 0;

  m_i4IsAFSearch_CurState = AF_SEARCH_DONE;
  m_i4IsAFSearch_PreState = AF_SEARCH_DONE;
  m_i4IsSelHWROI_CurState = 0;
  m_i4IsSelHWROI_PreState = 0;
  m_i4TAFStatus = TAF_STATUS_RESET;
  m_i4IsFocused = 0;

  m_i4MaxDac = 1023;
  m_i4MFPos = 0;
  m_i4InitPos = 0;
  m_i4InfPos = 0;
  m_i4MacroPos = 1023;
  m_i450cmPos = 0;
  m_i4MiddlePos = 0;
  m_i4AFTabStr = 0;
  m_i4AFTabEnd = 0;
  m_i4InfDist = 0;
  m_i4MacroDist = 0;

  // m_i4SensorIdx       = sensor_idx;
  m_i4CurrSensorIdx = sensor_idx;
  m_i4CurrSensorDev = AF_SENSOR_DEV_NONE;
  c_sensorAlgoID = (af_SensorDevEnum)(sensor_idx);
  m_eCurAFMode = E_AF_CONTROL_MODE_EDOF;  // force to waitting AP send setting
                                          // mode command
  m_bIsSysDisableAF = 0;
  m_i4FullScanStep = 0;
  m_u8MvLensTS = 0;
  // m_vISPAEQueue
  m_eNVRAMIndex = AF_CAM_SCENARIO_NUM_2;
  m_i4OISDisable = false;
  // m_AFStateLock
  i4IsLockAERequest = E_AF_LOCK_AE_REQ_NO_LOCK;
  m_bForceUnlockAE = false;

  m_i4LensPosExit = 0;
  m_i4LensSupport = -1;
  m_i4ZoomLensSupport = -1;
  m_i4isAEStable = false;
  m_i4GyroValue = 0;
  m_i4GyroStable_Pre = 1;
  m_i4GyroStable_Cur = 1;
  // m_gyroValueQueue
  // m_GyroLock
  m_bForceCapture = 0;
  m_i4ContinuePDMovingCount = 0;

  // m_DataLock
  // m_HwDataLock
  m_i4TarProcFps = m_i4AfoFps = AF_PROC_BASE_FPS;
  m_i4AfoSkipN = 1;
  m_i4IsMStreamHDRMode = 0;
  m_i4IsEnableFVInFixedFocus = 0;
  m_i4IsBgCamBypass = 0;
  // m_i4SkipAlgoDueToHwConstaint= 0;

  // LaunchCamTrigger : disable at the first
  m_i4LaunchCamTriggered = E_LAUNCH_AF_IDLE;
  m_i4AEStableFrameCount = -1;
  m_i4AEStableTriggerTimeout = AESTABLE_TIMEOUT;
  m_i4ValidPDFrameCount = -1;
  m_i4ValidPDTriggerTimeout = VALIDPD_TIMEOUT;
  m_i4IsLockForLaunchCamTrigger = 0;
  m_i4IsLensInitDone = 0;

  m_i4ReadOutTimePerLine = 0;
  m_i4P1TimeReadOut = 0;
  // DACList
  // fscInfo

  memset(m_sMgrExif, 0, sizeof(AF_AAA_DEBUG_TAG_T) * MGR_EXIF_SIZE);
  memset(m_sMgrCapExif, 0, sizeof(AF_AAA_DEBUG_TAG_T) * MGR_CAPTURE_EXIF_SIZE);
  m_i4DgbDisableAF = 0;
  m_i4DbgAutoBitTrue = 0;
  m_i4DgbLogLv = 0;
  m_i4DgbOneLineLv = 0;
  m_i4DbgOneShotLog = 0;
  m_i4DbgAfegainQueue = 0;
  m_i4DbgOISDisable = 0;
  m_i4DbgOISPos = 0;
  m_i4DbgPDVerifyEn = 0;
  m_i4DbgAdpAlarm = 0;
  m_i4DgbRtvEnable = 0;
  m_i4DgbNvramIdx = 0;
  m_i4DbgMotorDisable = 0;
  m_i4DbgMotorPos = 0;
  m_i4CatLogEnable = 0;

  m_i4OTFDLogLv = 0;
  m_i4MgrExifSz = 0;
  m_i4MgrCapExifSz = 0;

  m_pAFParam = NULL;
  m_i4AcceInfo[0] = m_i4AcceInfo[1] = m_i4AcceInfo[2] = 0;
  m_i4GyroInfo[0] = m_i4GyroInfo[1] = m_i4GyroInfo[2] = 0;
  m_u4AcceScale = 0;
  m_u4GyroScale = 0;
  m_u8AcceTS = 0;
  m_u8PreAcceTS = 0;
  m_u8GyroTS = 0;
  m_u8PreGyroTS = 0;

  m_bEnablePD = false;
  m_bRunPDEn = false;
  memset(&m_aPDResFrmNum[0], 0xFF, sizeof(uint32_t) * AF_ASSIST_TYPE_NUM);
  memset(&m_aPDDataNum[0], 0xFF, sizeof(uint32_t) * AF_ASSIST_TYPE_NUM);
  m_u8RecvFDTS = 0;
  m_u8RecvSBJTS = 0;
  // m_sPDRois
  m_i4PDCalculateWinNum = 0;
  memset(m_sPDCalculateWin, 0, sizeof(af_PdBlockRoi) * AF_PSUBWIN_NUM);
  memset(m_aPDCalculateMD, 0, sizeof(int32_t) * AF_PSUBWIN_NUM);
  memset(m_aPDCalculateWinID, 0, sizeof(int32_t) * AF_PSUBWIN_NUM);
  memset(&m_sPDExifDebugInfo, 0, sizeof(AF_DEBUG_INFO_T));
  m_i4PDSubSamplingCal = 1;

  memset(&m_sDAF_TBL, 0, sizeof(DAF_TBL_STRUCT));
  memset(&m_sArea_Bokeh, 0, sizeof(af_Area));

  memset(&m_sCropRegionInfo, 0, sizeof(af_Area));

  m_i4HWBlkSizeX = 0;
  m_i4HWBlkSizeY = 0;
  m_u4AfoStatMode = 0;
  m_u4AfoBlkSzByte = 0;

  m_i4BINSzW = m_i4BINSzH = 0;
  m_i4TGSzW = m_i4TGSzH = 0;
  m_sensor_mode = 0;

  memset(&m_sArea_Focusing, 0, sizeof(af_Area));
  memset(&m_sArea_Center, 0, sizeof(af_Area));
  memset(&m_sArea_Continue, 0, sizeof(af_Area));
  memset(&m_sArea_APCmd, 0, sizeof(af_Area));
  memset(&m_sArea_APCheck, 0, sizeof(af_Area));
  memset(&m_sArea_FD, 0, sizeof(af_Area));
  memset(&m_sArea_SBJ, 0, sizeof(af_Area));
  memset(&m_sArea_HW, 0, sizeof(af_Area));
  memset(&m_sArea_LastFocusing, 0, sizeof(af_Area));
  m_sArea_TypeSel = 0;

  m_i4CurrLensId = 0;
  m_i4MvLensTo = 0;
  m_i4MvLensToPre = 0;
  memset(&m_sCurLensInfo, 0, sizeof(af_LensInfo));

  // m_sFocusDis
  m_fMfFocusDistance = -1;
  // m_i4AFTable

  memset(&m_sCallbackInfo, 0, sizeof(af_CheckCallBackInfo));
  m_bNeedCheckSendCallback = false;
  m_bNeedSendCallback = 0;
  TS_SOF_Pre = 0;

  m_i4IsCAFWithoutFace = 0;

  m_bForceDoAlgo = false;
  m_bFlowSkipAlgo = false;
  m_i4FirsetCalPDFrameCount = 0;

  memset(&m_sIspAeInfo, 0, sizeof(ISPAEInfo_T));
  m_i4FlashTrigAF = 0;
  m_i4IsDirectTrig = 0;
  m_bIsAutofocusCmdHold = 0;

  memset(&m_sAFTuningInfo, 0, sizeof(AFTuningInfo_T));
  memset(&m_sAFTuningSet, 0, sizeof(AFTuningSet_T));

  memset(&mgr_m_util_list, 0, sizeof(struct AFUtilFuncPtr));
  memset(mgr_log_str, 0, sizeof(char) * 2048);
}
AfMgr::~AfMgr() {}

// function for algo using ULOG
int afalgo_print_d(const char* format, ...) {
  char buffer[4096];

  va_list args;
  va_start(args, format);
  size_t len = vsnprintf(buffer, sizeof(buffer), format, args);
  // __android_log_print(ANDROID_LOG_DEBUG, "AFAlgo", "%.*s", len, buffer);
  if (len > 0)
    alg_m_util_list.LogOut(0, LOG_TAG_ALGO, buffer);
  va_end(args);

  return 0;
}
int afalgo_print_i(const char* format, ...) {
  char buffer[4096];

  va_list args;
  va_start(args, format);
  size_t len = vsnprintf(buffer, sizeof(buffer), format, args);
  // __android_log_print(ANDROID_LOG_DEBUG, "AFAlgo", "%.*s", len, buffer);
  if (len > 0)
    alg_m_util_list.LogOut(1, LOG_TAG_ALGO, buffer);
  va_end(args);

  return 0;
}

int32_t AfMgr::Init(const af_init_info_t& p_init_info,
                    const AFUtilFuncPtr& func_ptr) {
  // CAM_TRACE_NAME("AF-Init");

  mgr_m_util_list = func_ptr;
  alg_m_util_list = func_ptr;
  AFMGR_LOGD("AF-%-15s: + Dev %d, Idx %d", __FUNCTION__, p_init_info.sensor_dev,
             m_i4CurrSensorIdx);

  std::lock_guard<std::mutex> lock(m_mainLock);

  int32_t err = 1;

  m_i4CurrSensorDev = p_init_info.sensor_dev;
  c_sensorAlgoID = (af_SensorDevEnum)(m_i4CurrSensorIdx);

  if (0 == m_i4Users) {
    /**
     * initial nonvolatilize data :
     * Which meas that the following parameters will not be changed once sensor
     * mode is changed. When sensor mode is changed, stop/start will be
     * executed.
     */
    memset(&m_sMgrExif[0], 0, sizeof(AF_AAA_DEBUG_TAG_T) * MGR_EXIF_SIZE);
    memset(&m_sMgrCapExif[0], 0,
           sizeof(AF_AAA_DEBUG_TAG_T) * MGR_CAPTURE_EXIF_SIZE);

    // initial flow control parameters.
    m_i4MgrExifSz = 0;
    m_i4MgrCapExifSz = 0;
    m_eNVRAMIndex = AF_CAM_SCENARIO_NUM_2;
    m_i4LensSupport = -1;
    m_i4ZoomLensSupport = -1;
    m_bPauseAF = false;
    m_i4UnPauseReqNum = 0;
    m_i4IsEnableFVInFixedFocus = -1;
    s_pIAfCxU = NULL;
    m_i4IsEnterCam = 1;
    m_i4isAFStarted = 0;
    m_i4FullScanStep = 0;
    m_bIsSysDisableAF = 0;

    // initLD(); // laser

    // Init afAlgo, only set function pointer can before af_Init()
    af_ExternalFunctionSet externalFunctions = {0};
    externalFunctions.print = &afalgo_print_d;
    externalFunctions.print1 = &afalgo_print_i;
    af_Process(c_sensorAlgoID, AF_SET_EXTERNAL_FUNCTION_SET, &externalFunctions,
               sizeof(externalFunctions));

    {
      af_SwInitInput swInitInput = {};
      const char* pathInstall = p_init_info.db_path;
      swInitInput.map_db_path = sqlitemod::getDBPathFromInstall(pathInstall);
      swInitInput.parm_db_path =
          sqlitemod::getDBPathFromInstall<db_kIdx_af>(pathInstall);

      af_ParamUnit units[1] = {};
      units[0].type = -1;
      units[0].data = &swInitInput;
      units[0].size = sizeof(af_SwInitInput);

      af_ParamGroup group = {};
      group.units = &units[0];
      group.number = sizeof(units) / sizeof(*units);

      af_Init(c_sensorAlgoID, &group, sizeof(group), nullptr, 0);
    }

    memset(&m_sCurLensInfo, 0, sizeof(af_LensInfo));
    m_eCurAFMode = E_AF_CONTROL_MODE_EDOF;
    m_eLIB3A_AFMode = AF_ALGO_MODE_OFF;
    m_eAFStatePre = m_eAFState = E_AF_INACTIVE;
    m_bLock = false;
    m_bNeedLock = false;
    m_bLatchROI = false;
    m_bWaitForceTrigger = false;
    m_bForceTrigger = false;
    m_bTriggerCmdVlid = false;
    m_i4MFPos = -1;
    m_i4InitPos = 0;
    memset(&m_sAFTuningInfo, 0, sizeof(AFTuningInfo_T));
    memset(&m_sAFTuningSet, 0, sizeof(AFTuningSet_T));
    memset(&m_sArea_LastFocusing, 0, sizeof(af_Area));

    err = 0;
  } else {
    /**
     *  Do not init af_mgr :
     *  1. User Cnt >= 1 : af_mgr is still used.
     *  2. User Cnt   < 0  : wrong host flow.
     */
    AFMGR_LOGD("AF-%-15s: no init, user %d", __FUNCTION__, m_i4Users);
  }
  // android_atomic_inc(&m_i4Users);
  m_i4Users++;

  AFMGR_LOGD("AF-%-15s: -, EnAF %d, users %d", __FUNCTION__, m_i4EnableAF,
             m_i4Users);
  return err;
}
int32_t AfMgr::Config(const af_config_info_t& p_config_info) {
  // CAM_TRACE_NAME("AF-Config");
  AFMGR_LOGD("AF-%-15s: + Dev %d, Idx %d", __FUNCTION__, m_i4CurrSensorDev,
             m_i4CurrSensorIdx);

  std::lock_guard<std::mutex> lock(m_mainLock);

  int32_t err = 0;

  m_bIsSysDisableAF = (1 == p_config_info.is_aov_mode);

  if (m_i4DgbDisableAF || m_bIsSysDisableAF) {
    err = 1;
  }

  // flow of config() ///////////////////////////////
  // 0. reset parameters
  // 1. get key for DB/Nvram idx
  // 2. get sensorId
  // 3. get lensId according to sensorId
  // 4. get NVRAM according to lensId
  // 5. get TG/BIN size
  // 6. config isp with default setting
  // 7. init afassistmgr (including isp_pdo config)
  //////////////////////////////////////////////////

  // 0. reset parameters
  if (!err) {
    // 0. reset parameters
    resetAFParams();

    // initial property
    checkStaticProperty();

    AFMGR_LOGD("%s IAfCxU::getInstance", __FUNCTION__);
    s_pIAfCxU = IAfCxU::getInstance(m_i4CurrSensorDev, m_i4CurrSensorIdx);
    if (!s_pIAfCxU) {
      AFMGR_LOGE("AF-%-15s: Dev(0x%04x), IAfCxU pointer NULL", __FUNCTION__,
                 m_i4CurrSensorDev);
      err = 1;
    }
  }

  // 1. [DB-flow] get key for DB/Nvram idx
  if (!err) {
    m_curNvramIndex = p_config_info.nvram_idx;
    m_sTuneMappingInfo.sensorDrvId = p_config_info.db_key_sensor_id;
    m_sTuneMappingInfo.action = p_config_info.db_key_action;
    m_sTuneMappingInfo.project = p_config_info.db_key_project;
    m_sTuneMappingInfo.sensorMode = p_config_info.db_key_sensor_mode;
    m_sTuneMappingInfo.custom_00 = p_config_info.db_key_custom_00;
    m_sTuneMappingInfo.app = p_config_info.db_key_app;
    m_sTuneMappingInfo.cam_module = p_config_info.db_key_cam_module;

    AFMGR_LOGD(
        "AF-%-15s: DB-Key (sid, act, prj, mod, cus, app, mdu)"
        " %d %d %d %d %d %d %d",
        __FUNCTION__, m_sTuneMappingInfo.sensorDrvId, m_sTuneMappingInfo.action,
        m_sTuneMappingInfo.project, m_sTuneMappingInfo.sensorMode,
        m_sTuneMappingInfo.custom_00, m_sTuneMappingInfo.app,
        m_sTuneMappingInfo.cam_module);
  }
  // 2. [SensorId] get sensor related information
  if (!err) {
    m_sAFInput->pixel_clk = p_config_info.pixel_clk;
    m_sAFInput->pixel_in_line = 0x0000FFFF & p_config_info.pixel_in_line;
  }
  // 3. [TG/BIN size] get isp info
  if (!err) {
    m_i4TGSzW = p_config_info.tg_size_w;
    m_i4TGSzH = p_config_info.tg_size_h;
    m_i4BINSzW = p_config_info.bin_size_w;
    m_i4BINSzH = p_config_info.bin_size_h;
    AFMGR_LOGD("AF-%-15s: Dev(0x%04x), TGSZ: W %d, H %d, BINSZ: W %d, H %d",
               __FUNCTION__, m_i4CurrSensorDev, m_i4TGSzW, m_i4TGSzH,
               m_i4BINSzW, m_i4BINSzH);
    if ((m_sAFInput->ezoom.width == 0) || (m_sAFInput->ezoom.height == 0)) {
      m_sAFInput->ezoom.width = m_i4TGSzW;
      m_sAFInput->ezoom.height = m_i4TGSzH;
    }
    // check ZSD or not
    // m_i4IsZSD = ( m_i4TGSzW == (uint32_t)rSensorStaticInfo.captureWidth) && (
    // m_i4TGSzH == (uint32_t)rSensorStaticInfo.captureHeight) ? TRUE : FALSE;
    if (m_i4BINSzW == 0 || m_i4BINSzH == 0 || m_i4TGSzW == 0 ||
        m_i4TGSzH == 0) {
      err = 1;
      AFMGR_LOGE("AF-%-15s: WRONG TG/BIN size : TG[%d,%d], BIN[%d,%d]",
                 __FUNCTION__, m_i4TGSzW, m_i4TGSzH, m_i4BINSzW, m_i4BINSzH);
    }

    m_i4ReadOutTimePerLine = 0;
    m_i4P1TimeReadOut = 0;
    if (m_sAFInput->pixel_clk > 0) {
      m_i4ReadOutTimePerLine =
          (int32_t)(((int64_t)m_sAFInput->pixel_in_line * 1000000000) /
                    m_sAFInput->pixel_clk);  // unit: ns
      m_i4P1TimeReadOut =
          (int32_t)(m_i4ReadOutTimePerLine * m_i4TGSzH / 1000);  // unit:us
    }
    AFMGR_LOGD("AF-%-15s: ReadOutTimePerLine(%d), P1DoneTime(%d)", __FUNCTION__,
               m_i4ReadOutTimePerLine, m_i4P1TimeReadOut);
  }
  // 4. [LensId] get lensId according to sensorId
  if (!err) {
    /*******************************************************
     * lensSearch MUST be done before get data from NVRAM !!
     *******************************************************/
    m_i4LensSupport = p_config_info.vcm_is_support_af;
    m_i4ZoomLensSupport = p_config_info.ozoom_is_support_af;

    // m_i4CurrLensId = p_config_info.mcu_lens_id;
    m_i4CurrLensId = 0x1234;
    err = (getAfSupport() == 0) ? 1 : 0;
    AFMGR_LOGD("AF-%-15s: Dev(0x%04x), SensorID (0x%04x), LensId (0x%04x)",
               __FUNCTION__, m_i4CurrSensorDev, p_config_info.db_key_sensor_id,
               m_i4CurrLensId);
  }
  // 5. config af with default setting
  if (!err) {
    s_pIAfCxU->init(m_i4CurrSensorDev, m_i4CurrSensorIdx, mgr_m_util_list);

    // DB-flow
    AFMGR_LOGD("AF-%-15s: Dev %d, mappingInfo SensorDrvId(%d)", __FUNCTION__,
               m_i4CurrSensorDev, m_sTuneMappingInfo.sensorDrvId);
    // query tuning set from algo
    err = updateTuningData();

    //
    if (!err) {
      // Initial crop region information and center ROI coordinate
      setCropRegionInfo(0, 0, (uint32_t)m_i4TGSzW, (uint32_t)m_i4TGSzH,
                        AF_MGR_CALLER);

      // To reset initHWConfigInput
      m_sConfigInput.initHWConfigInput.enable_lpb = 1;
      m_sConfigInput.initHWConfigInput.enable_h3 = 1;
      m_sConfigInput.initHWConfigInput.enable_rb_sat = 1;
      m_sConfigInput.initHWConfigInput.statistic_hw_ver = AF_STATISTIC_VER_7;
      m_sConfigInput.initHWConfigInput.enable_none_sat_fv = 1;
      m_sConfigInput.initHWConfigInput.enable_h2 = 1;
      m_sConfigInput.initHWConfigInput.enable_h1 = 1;
      m_sConfigInput.initHWConfigInput.enable_full_frame_hw = 1;

      af_ConfigV2* ptrHWCfg = &(m_sConfigInput.initHWConfigData);
      ptrHWCfg->tg_sz.width_size = m_i4TGSzW;
      ptrHWCfg->tg_sz.height_size = m_i4TGSzH;
      ptrHWCfg->bin_sz.width_size = m_i4BINSzW;
      ptrHWCfg->bin_sz.height_size = m_i4BINSzH;
      ptrHWCfg->roi_x = m_sArea_Center.x;
      ptrHWCfg->roi_y = m_sArea_Center.y;
      ptrHWCfg->roi_w = m_sArea_Center.width;
      ptrHWCfg->roi_h = m_sArea_Center.height;

      // To take the initial center ROI as m_sArea_Focusing
      memcpy(&m_sArea_Focusing, &m_sArea_Center, sizeof(af_Area));

      // To set reference of configOutput
      s_pIAfCxU->config(m_sConfigInput, m_sConfigOutput);

      // get afo info
      m_u4AfoStatMode = m_sConfigOutput.initHWConfigOutput.afo_stat_mode;
      m_u4AfoBlkSzByte = m_sConfigOutput.initHWConfigOutput.afo_blk_sz_byte;

      // update HwconfigOutput from algo
      updateHwCfgData(m_sConfigOutput.initHWConfigOutput, m_sAFHwConfigOutput);
      m_sArea_HW.x = m_sAFHwConfigOutput.roi_x;
      m_sArea_HW.y = m_sAFHwConfigOutput.roi_y;
      m_sArea_HW.width = m_sAFHwConfigOutput.roi_w;
      m_sArea_HW.height = m_sAFHwConfigOutput.roi_h;
      m_i4HWBlkSizeX = m_sAFHwConfigOutput.blk_pixel_x;
      m_i4HWBlkSizeY = m_sAFHwConfigOutput.blk_pixel_y;
    }
  }

  m_i4EnableAF = (err == 0) ? 1 : 0;
  AFMGR_LOGD("AF-%-15s: -, m_i4EnableAF: %d", __FUNCTION__, m_i4EnableAF);

  return err;
}
int32_t AfMgr::Start(const af_start_info_t& p_start_info) {
  // CAM_TRACE_NAME("AF-Start");
  AFMGR_LOGD("AF-%-15s: + Dev %d, Idx %d", __FUNCTION__, m_i4CurrSensorDev,
             m_i4CurrSensorIdx);

  std::lock_guard<std::mutex> lock(m_mainLock);

  int32_t err = 0;

  if (!m_i4EnableAF || m_i4DgbDisableAF || m_bIsSysDisableAF) {
    err = 1;
  }

  // flow of start() ///////////////////////////////
  // 0. reset flow control parameters (with AFTuningSet)
  // 1. readOTP
  // 2. set algo parameters
  // 3. start cxu (init algo)
  //////////////////////////////////////////////////

  // 0. reset flow control parameters (with AFTuningSet)
  if (!err) {
    // LaunchCamTrigger
    m_i4AEStableTriggerTimeout = (m_sAFTuningSet.easytuning.data[10] > 0)
                                     ? m_sAFTuningSet.easytuning.data[10]
                                     : m_i4AEStableTriggerTimeout;
    m_i4ValidPDTriggerTimeout = (m_sAFTuningSet.easytuning.data[11] > 0)
                                    ? m_sAFTuningSet.easytuning.data[11]
                                    : m_i4ValidPDTriggerTimeout;
    m_i4TarProcFps = (m_sAFTuningSet.easytuning.data[13] > 0)
                         ? m_sAFTuningSet.easytuning.data[13]
                         : AF_PROC_BASE_FPS;
    // prop for test low fps
    uint32_t tmpTarFps = PROPERTY_GET("vendor.debug.af_mgr.tarFps", 0);
    if (0 < tmpTarFps && tmpTarFps <= AF_PROC_BASE_FPS) {
      m_i4TarProcFps = tmpTarFps;
      AFMGR_LOGD("AF-%-15s: Dev(0x%04x), tmpTarFps %d", __FUNCTION__,
                 m_i4CurrSensorDev, m_i4TarProcFps);
    }

    // checkSendCallback info : update the target form NVRAM
    m_sCallbackInfo.isAfterAutoMode = 0;
    m_sCallbackInfo.isSearching = AF_SEARCH_DONE;
    m_sCallbackInfo.CompSet_PDCL.Target = m_sAFTuningSet.easytuning.data[20];
    m_sCallbackInfo.CompSet_FPS.Target = m_sAFTuningSet.easytuning.data[21];
    m_sCallbackInfo.CompSet_ISO.Target = m_sAFTuningSet.easytuning.data[22];
    AFMGR_LOGD(
        "AF-%-15s: Dev(0x%04x), needCheckSendCallback %d, "
        "CallbackInfo.Targets: PDCL %d, FPS %d, ISO %d",
        __FUNCTION__, m_i4CurrSensorDev, m_bNeedCheckSendCallback,
        m_sCallbackInfo.CompSet_PDCL.Target, m_sCallbackInfo.CompSet_FPS.Target,
        m_sCallbackInfo.CompSet_ISO.Target);

    m_i4IsAFSearch_PreState = m_i4IsAFSearch_CurState =
        m_sAFOutput->is_af_search;
    m_i4IsSelHWROI_PreState = m_i4IsSelHWROI_CurState =
        m_sAFOutput->is_sel_hw_roi;

    COMMAND_CLEAR(m_sStartInput.initAlgoCommand);

    if (true == m_bLock) {
      AFMGR_LOGD("AF-%-15s: LockAF", __FUNCTION__);
      LockAlgo();
      m_sStartInput.initAlgoCommand.eLockAlgo = AfCommand_Start;
      m_bLock = true;
      m_bNeedLock = false;
      // algo locked for preCapture ==> disable LaunchCamTrigger
      m_i4LaunchCamTriggered = (!m_i4IsLockForLaunchCamTrigger)
                                   ? E_LAUNCH_AF_DONE
                                   : m_i4LaunchCamTriggered;
    }
  }

  // 1. readOTP
  if (!err) {
    // Get AF calibration data and initPos.
    if (1 == m_sAFTuningSet.common.data[0]) {
      // load vcm OTP
      loadOTP(p_start_info);
    } else if (2 == m_sAFTuningSet.common.data[0]) {
      // load Ozoom OTP, also can use loadOTP (only for OTP distance)
      loadOTP(p_start_info);
    } else {
      // no OTP, ex: FF case
      m_i4InfPos = m_i4MiddlePos = m_i4MacroPos = 0;
    }
  }

  // 2. reset algo parameters
  if (!err) {
    // OTP
    m_sStartInput.initAlgoInput.otp_inf_pos = m_i4InfPos;
    m_sStartInput.initAlgoInput.otp_macro_pos = m_i4MacroPos;
    m_sStartInput.initAlgoInput.otp_middle_pos = m_i4MiddlePos;
    m_sStartInput.initAlgoInput.otp_zoom_num = p_start_info.otp_ozoom_cali_num;
    memcpy(reinterpret_cast<void*>(m_sStartInput.initAlgoInput.otp_zoom_data),
           p_start_info.otp_ozoom_cali_data,
           sizeof(p_start_info.otp_ozoom_cali_data));
    AFMGR_LOGD("AF-%-15s: new OTP to algo, dacBit(%d) ozoomData(%d)\n",
               __FUNCTION__, p_start_info.otp_dac_bitdepth,
               p_start_info.otp_ozoom_cali_num);

    m_sStartInput.initAlgoInput.dac_max_bound = m_i4MaxDac;

    // init current pos as 0, for algo calculate posture comp.
    m_sStartInput.initAlgoInput.lens_current_pos = 0;
    // AFMGRTODO:
    // get acce for posture comp. init pos
    memcpy(&(m_sStartInput.initAlgoInput.acce), &(m_i4AcceInfo),
           sizeof(MINT32) * 3);
    m_sStartInput.initAlgoInput.acce_scale = m_u4AcceScale;

    m_sStartInput.initAlgoInput.is_enter_cam = m_i4IsEnterCam;
    m_sStartInput.initAlgoInput.iso = m_sAFInput->ae_iso;
    m_sStartInput.initAlgoInput.af_mode = m_eLIB3A_AFMode;

    // TG/BIN size
    m_sStartInput.initAlgoInput.tg_sz.width_size = m_i4TGSzW;
    m_sStartInput.initAlgoInput.tg_sz.height_size = m_i4TGSzH;
    m_sStartInput.initAlgoInput.hw_sz.width_size = m_i4BINSzW;
    m_sStartInput.initAlgoInput.hw_sz.height_size = m_i4BINSzH;

    // AFArea, force to update center ROI after get PD supporting info
    setCropRegionInfo(0, 0, (uint32_t)m_i4TGSzW, (uint32_t)m_i4TGSzH,
                      AF_MGR_CALLER, true);
    memcpy(
        &m_sArea_Focusing, &m_sArea_Center,
        sizeof(af_Area));  // To take the initial center ROI as m_sArea_Focusing
    memcpy(&m_sStartInput.initAlgoInput.af_area, &m_sArea_Focusing,
           sizeof(af_Area));
    memcpy(&m_sStartInput.initAlgoInput.ezoom, &m_sAFInput->ezoom,
           sizeof(af_Area));

    // init PD ROI
    m_sPDRois[eIDX_ROI_ARRAY_AP].info.type = ROI_TYPE_AF_to_PD(eAF_ROI_TYPE_AP);
    m_sPDRois[eIDX_ROI_ARRAY_AP].info.pd_roi = m_sArea_Center;

    // use config-stage af_Config as default of start-stage
    memcpy(&m_sStartInput.initAlgoCfg, &m_sConfigOutput.initHWConfigOutput,
           sizeof(af_ConfigV2));

    // To pass current sensorDev to algo (for syncAF)
    m_sStartInput.initAlgoInput.real_sensor_dev = m_i4CurrSensorDev;

    // TODO(BSS)
    if (m_i4IsEnableFVInFixedFocus > 0) {
      m_sStartInput.initAlgoCfg.roi_x = 0;
      m_sStartInput.initAlgoCfg.roi_y = 0;
      m_sStartInput.initAlgoCfg.roi_w = m_i4TGSzW;
      m_sStartInput.initAlgoCfg.roi_h = m_i4TGSzH;
      AFMGR_LOGD("AF-%-15s: m_i4IsEnableFVInFixedFocus(%d), set full tg\n",
                 __FUNCTION__, m_i4IsEnableFVInFixedFocus);
    }
  }

  // 3. start cxu (init algo)
  if (!err) {
    if (NULL == s_pIAfCxU) {
      AFMGR_LOGD("AF-%-15s: s_pIAfCxU==NULL, config/start has problems.\n",
                 __FUNCTION__);
      err = 1;
    } else {
      err = s_pIAfCxU->start(m_sStartInput, m_sStartOutput);

      m_i4IsEnterCam = 0;
      m_i4isAFStarted = 1;

      // get AF OTP checked by algo
      m_i4InfPos = m_sStartOutput.initAlgoOutput.algo_infinite_pos;
      m_i4MacroPos = m_sStartOutput.initAlgoOutput.algo_macro_pos;

      // get AF table start & end from updateAFtableBoundary
      m_i4AFTabStr = m_sStartOutput.initAlgoOutput.otp_af_table_str;
      m_i4AFTabEnd = m_sStartOutput.initAlgoOutput.otp_af_table_end;

      // update ref data for vsdof
      if ((m_i4AFTabStr > 0) && (m_i4AFTabEnd > m_i4AFTabStr)) {
        m_mgrAFOutputInfo.ref_dac_min = m_i4AFTabStr;
        m_mgrAFOutputInfo.ref_dac_max = m_i4AFTabEnd;
      } else {
        m_mgrAFOutputInfo.ref_dac_min = m_i4InfPos;
        m_mgrAFOutputInfo.ref_dac_max = m_i4MacroPos;
      }

      // To clear algoCommand
      COMMAND_CLEAR(m_sDoAFInput.algoCommand);
      // To clear Irregular command: FD and Subject
      memset(&m_sAFIrgCommand.FDROI, 0, sizeof(af_FdInfo));
      memset(&m_sAFIrgCommand.sbjInfo, 0, sizeof(mgr_subjectInfo));

      // To initial doAFOutput
      memcpy(&m_sDoAFOutput.afHandleCfg, &m_sStartInput.initAlgoCfg,
             sizeof(af_ConfigV2));

      // Decide initial lens position
      if (m_sAFTuningSet.easytuning.data[0] == 10000 && m_i4LensPosExit != 0) {
        // a) kept last lens pos
        m_i4InitPos = m_i4LensPosExit;
        AFMGR_LOGD("AF-%-15s: Lens [m_i4LensPosExit]%d", __FUNCTION__,
                   m_i4LensPosExit);
      } else {
        // b) static lens pos, from OTP or tuning
        if (m_sAFTuningSet.common.data[0] > 0) {
          // OTP valid, with tuning
          int32_t ratio = m_sAFTuningSet.easytuning.data[0] % 10000;
          m_i4InitPos = m_i4InfPos + (m_i4MacroPos - m_i4InfPos) * ratio / 100;
          AFMGR_LOGD("AF-%-15s: Lens [inf]%d [mac]%d [ratio]%d", __FUNCTION__,
                     m_i4InfPos, m_i4MacroPos, ratio);
        } else {
          // OTP invalid, only tuning
          m_i4InitPos = m_sAFTuningSet.common.data[3];  // InfPos in tuning data
          AFMGR_LOGD("AF-%-15s: Lens [tuningInfPos]%d", __FUNCTION__,
                     m_sAFTuningSet.common.data[3]);
        }
        // add posture comp. (only static cases)
        m_i4InitPos += m_sStartOutput.initAlgoOutput.postured_init_pos;
        AFMGR_LOGD("AF-%-15s: Lens [postureComp]%d", __FUNCTION__,
                   m_sStartOutput.initAlgoOutput.postured_init_pos);
      }
      // need to commit with algo
      m_i4InitPos = clipValue(m_i4InitPos, m_i4AFTabStr, m_i4AFTabEnd);

      // set lens init info
      m_sDoAFOutput.mvLensTS = m_u8MvLensTS;
      m_sDoAFOutput.afOutput.zoom_speed = m_sAFTuningSet.easytuning.data[31];
      m_sDoAFOutput.afOutput.focus_speed = m_sAFTuningSet.easytuning.data[32];
      m_sDoAFOutput.afOutput.zoom_pos = m_sAFTuningSet.easytuning.data[33];
      m_sDoAFOutput.afOutput.af_pos = m_i4InitPos;
      AFMGR_LOGD("AF-%-15s: Lens InitFocus %d,OutInitZoom %d ", __FUNCTION__,
                 m_i4InitPos, m_sDoAFOutput.afOutput.zoom_pos);
    }
  }
  // 4. initialize output
  if (!err) {
    // fscinfo initial
    fscInfo.SttNum = 0;
    fscInfo.SetCount = 1;
    fscInfo.DACInfo[0].DAC_From = 0;
    fscInfo.DACInfo[0].DAC_To = m_i4InitPos;
    fscInfo.DACInfo[0].Percent = 0;
    AFMGR_LOGD_IF(LEVEL_FLOW, "%s init fscInfo, %d %d %d %d %d", __FUNCTION__,
                  fscInfo.SttNum, fscInfo.SetCount, fscInfo.DACInfo[0].DAC_From,
                  fscInfo.DACInfo[0].DAC_To, fscInfo.DACInfo[0].Percent);
  }

  AFMGR_LOGD("AF-%-15s: af_output size (%d) (%d)", __FUNCTION__,
             (int32_t)sizeof(af_output_info), (int32_t)sizeof(AF_DEBUG_INFO_T));

  m_i4EnableAF = (err == 0) ? 1 : 0;

  AFMGR_LOGD("AF-%-15s: -, m_i4EnableAF = %d", __FUNCTION__, m_i4EnableAF);
  return err;
}
int32_t AfMgr::SetParam(const af_input_info_t& p_input_info) {
  // CAM_TRACE_NAME("AF-SetParam");
  AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s: + Dev %d, Idx %d", __FUNCTION__,
                m_i4CurrSensorDev, m_i4CurrSensorIdx);

  // setAFMode(p_input_info.af_mode, AF_MGR_CALLER);

  m_curNvramIndex = p_input_info.nvram_idx;
  m_sTuneMappingInfo.sensorDrvId = p_input_info.db_key_sensor_id;
  m_sTuneMappingInfo.action = p_input_info.db_key_action;
  m_sTuneMappingInfo.project = p_input_info.db_key_project;
  m_sTuneMappingInfo.sensorMode = p_input_info.db_key_sensor_mode;
  m_sTuneMappingInfo.custom_00 = p_input_info.db_key_custom_00;
  m_sTuneMappingInfo.app = p_input_info.db_key_app;
  m_sTuneMappingInfo.cam_module = p_input_info.db_key_cam_module;

  //== fast switch ==//
  // sensor mode changed
  m_sAFInput->sensor_mode_reconfig = (!m_sDoAFInput.algoCommand.isSkipAf)
                                         ? (0)
                                         : (m_sAFInput->sensor_mode_reconfig);
  if (p_input_info.is_seamless_flag &&
      (m_sensor_mode != p_input_info.sensor_mode)) {
    AFMGR_LOGD("#(%5d,%5d) Dev(%d) fast-switch, sensor mode (%d->%d)",
               m_u4ReqMagicNum, m_u4StaMagicNum, m_i4CurrSensorDev,
               m_sensor_mode, p_input_info.sensor_mode);

    m_sAFInput->sensor_mode_reconfig = 1;
  }
  // sensor input size changed
  if (p_input_info.is_seamless_flag && (m_i4TGSzW != p_input_info.tg_width ||
                                        m_i4TGSzH != p_input_info.tg_height)) {
    AFMGR_LOGD("#(%5d,%5d) Dev(%d) fast-switch, (%d,%d->%d,%d)",
               m_u4ReqMagicNum, m_u4StaMagicNum, m_i4CurrSensorDev, m_i4TGSzW,
               m_i4TGSzH, p_input_info.tg_width, p_input_info.tg_height);

    // update tg size
    m_i4TGSzW = p_input_info.tg_width;
    m_i4TGSzH = p_input_info.tg_height;
    m_i4BINSzW = m_i4TGSzW;  // only handle tg size
    m_i4BINSzH = m_i4TGSzH;  // only handle tg size
    // update center ROI
    setCropRegionInfo(0, 0, (uint32_t)m_i4TGSzW, (uint32_t)m_i4TGSzH,
                      AF_MGR_CALLER, true);
    memcpy(&m_sArea_Focusing, &m_sArea_Center, sizeof(af_Area));

    //=== re-init af algo ===//
    // clear command
    COMMAND_CLEAR(m_sStartInput.initAlgoCommand);
    m_sStartInput.initAlgoInput.is_enter_cam = m_i4IsEnterCam;
    // use latest output config as re-init af config
    memcpy(&m_sStartInput.initAlgoCfg, &m_sDoAFOutput.afHandleCfg,
           sizeof(af_ConfigV2));
    // set new tg size to algo
    m_sStartInput.initAlgoCfg.tg_sz.width_size = m_i4TGSzW;
    m_sStartInput.initAlgoCfg.tg_sz.height_size = m_i4TGSzH;
    m_sStartInput.initAlgoCfg.bin_sz.width_size = m_i4BINSzW;
    m_sStartInput.initAlgoCfg.bin_sz.height_size = m_i4BINSzH;
    // set new af_area to algo
    m_sStartInput.initAlgoCfg.roi_x = m_sArea_Focusing.x;
    m_sStartInput.initAlgoCfg.roi_y = m_sArea_Focusing.y;
    m_sStartInput.initAlgoCfg.roi_w = m_sArea_Focusing.width;
    m_sStartInput.initAlgoCfg.roi_h = m_sArea_Focusing.height;

    if (s_pIAfCxU) {
      s_pIAfCxU->start(m_sStartInput, m_sStartOutput);
    }
  }
  //== fast switch ==//

  if (p_input_info.is_notify_abort) {
    AFMGR_LOGD("%s E_AFNOTIFY_ABORT", __FUNCTION__);

    if (s_pIAfCxU)
      s_pIAfCxU->abort();
  }
  if (p_input_info.is_notify_timeout) {
    AFMGR_LOGD("#(%5d,%5d) SPECIAL_EVENT cmd-%s Dev(%d)", m_u4ReqMagicNum,
               m_u4StaMagicNum, __FUNCTION__, m_i4CurrSensorDev);

    m_sDoAFInput.algoCommand.bCancel = true;
    UpdateState(EVENT_SEARCHING_END);
  }

  m_i4IsBgCamBypass = p_input_info.syncaf_is_low_fps;

  m_sensor_mode = p_input_info.sensor_mode;

  AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s: -", __FUNCTION__);
  return 0;
}
int32_t AfMgr::DoCalculation(const af_calc_info_t& p_calc_info) {
  // CAM_TRACE_NAME("AF-DoCalculation");
  AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s: + Dev %d, Idx %d", __FUNCTION__,
                m_i4CurrSensorDev, m_i4CurrSensorIdx);

  int32_t err = 0;

  // 0. check if AF enabled
  if (m_i4EnableAF <= 0) {
    m_sAFOutput->is_af_search = AF_SEARCH_DONE;
    m_sAFOutput->is_focused = 0;
    m_sAFOutput->af_pos = 0;
    m_bRunPDEn = true;
    AFMGR_LOGD_IF(LEVEL_FLOW, "disableAF");

    if (m_i4IsEnableFVInFixedFocus > 0) {
      m_sArea_Focusing = m_sArea_FD;
      m_sArea_TypeSel =
          (m_sArea_Focusing.width != 0 || m_sArea_Focusing.height != 0)
              ? AF_ROI_SEL_FD
              : AF_ROI_SEL_NONE;
    }
    err = 1;
  }

  // CAT check calc_info: touchAF mode
  if (E_AF_CONTROL_MODE_AUTO == p_calc_info.cmd_af_mode) {
    AFMGR_LOGD_IF(LEVEL_CAT,
                  "[CAT][AF]af_mode:%d af_trigger:%d "
                  "af_regionL:%d af_regionT:%d af_regionR:%d af_regionB:%d",
                  p_calc_info.cmd_af_mode, p_calc_info.cmd_autofocus,
                  p_calc_info.cmd_af_regions.areas[0].left,
                  p_calc_info.cmd_af_regions.areas[0].top,
                  p_calc_info.cmd_af_regions.areas[0].right,
                  p_calc_info.cmd_af_regions.areas[0].bottom);
  }

  // Level One-line log per-frame
  char dbgBuf[DBG_MSG_BUF_SZ];
  if (m_i4DgbOneLineLv >= DEBUG_LEVEL_FLOW) {
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
             "AfOneLineLv:%d ", m_i4DgbOneLineLv) < 0)  // 1 params
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
  }

  // 0. doStt: processing AF statistics buffer
  if (!err) {
    // CAM_TRACE_NAME("process_doStt");
    err = process_doStt(p_calc_info);
  }
  // 1. doData: collecting all data for algo
  if (!err) {
    // CAM_TRACE_NAME("process_doData");
    err = process_doData(p_calc_info);
  }
  // 2. doCommand: metaCommand->algoCommand
  if (!err) {
    // CAM_TRACE_NAME("process_doCommand");
    err = process_doCommand(p_calc_info);
  }
  // 3. doAF: handleAF + move lens + config isp
  if (!err) {
    // CAM_TRACE_NAME("process_doAF");
    err = process_doAF(p_calc_info);

    if (m_i4DgbOneLineLv >= DEBUG_LEVEL_FLOW) {
      // log: statistic
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "sensorIdx:%d cfdId:%d ",
               m_i4CurrSensorIdx, m_u4ConfigHWNum) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
      // log: roi
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "roiCen:%d,%d,%d,%d roiAp:%d,%d,%d,%d "
               "roiSbj:%d,%d,%d,%d roiFD:%d,%d,%d,%d "
               "roiFocus:%d,%d,%d,%d roiHw:%d,%d,%d,%d ",  // 24 params
               m_sArea_Center.x, m_sArea_Center.y, m_sArea_Center.width,
               m_sArea_Center.height, m_sArea_APCmd.x, m_sArea_APCmd.y,
               m_sArea_APCmd.width, m_sArea_APCmd.height, m_sArea_SBJ.x,
               m_sArea_SBJ.y, m_sArea_SBJ.width, m_sArea_SBJ.height,
               m_sArea_FD.x, m_sArea_FD.y, m_sArea_FD.width, m_sArea_FD.height,
               m_sArea_Focusing.x, m_sArea_Focusing.y, m_sArea_Focusing.width,
               m_sArea_Focusing.height, m_sArea_HW.x, m_sArea_HW.y,
               m_sArea_HW.width, m_sArea_HW.height) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
      // log: ae info
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "aeStb:%d aeExpIso:%d,%d aeEvDiffCur:%d,%d ",  // 6 params
               m_sAFInput->ae_is_stable, m_sAFInput->ae_shutter_value,
               m_sAFInput->ae_iso, m_sAFInput->ae_ev_target_diff,
               m_sAFInput->ae_idx_current_f) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
      // log: sys info
      if (snprintf(
          dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),  // 6 p
          "maxFps:%d toDoSub:%d tarFps:%d afoFps:%d skipN:%d isFlowSkip:%d ",
          p_calc_info.sys_max_fps_x1000, p_calc_info.sys_do_subsample,
          m_i4TarProcFps, m_i4AfoFps, m_i4AfoSkipN, m_bFlowSkipAlgo) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
      // log: cmd info
      if (snprintf(dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),
               "cmdRegionLTRB:%d,%d,%d,%d cmdCrop:%d,%d,%d,%d "  // 14 params
               "cmdMode:%d cmdAutoPrecapTrigPause:%d,%d,%d,%d focusDist:%.6f ",
               p_calc_info.cmd_af_regions.areas[0].left,
               p_calc_info.cmd_af_regions.areas[0].top,
               p_calc_info.cmd_af_regions.areas[0].right,
               p_calc_info.cmd_af_regions.areas[0].bottom,
               p_calc_info.cmd_crop_region_x, p_calc_info.cmd_crop_region_y,
               p_calc_info.cmd_crop_region_w, p_calc_info.cmd_crop_region_h,
               p_calc_info.cmd_af_mode, p_calc_info.cmd_autofocus,
               p_calc_info.cmd_precapture, p_calc_info.cmd_trigger_af,
               p_calc_info.cmd_pause_af, p_calc_info.cmd_focus_distance) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    }
  }
  // 4. updateOutput: To get algo output
  if (!err) {
    // CAM_TRACE_NAME("process_doOutput");
    err = process_doOutput();

    if (m_i4DgbOneLineLv >= DEBUG_LEVEL_FLOW) {
      // log: output from algo
      if (snprintf(
          dbgBuf + strlen(dbgBuf), sizeof(dbgBuf) - strlen(dbgBuf),  // 12 p
          "outIsSearch:%d,%d outRoiSel:%d resNum:%d resState:%d,%d "
          "resFv:%llu resDac:%d resIsFocus:%d,%d resFocusD:%.6f resEvent:%d ",
          m_i4IsAFSearch_PreState, m_i4IsAFSearch_CurState,
          m_sAFOutput->roi_sel, m_u4ReqMagicNum, m_eAFStatePre, m_eAFState,
          m_sAFOutput->af_value, m_sAFOutput->af_pos,
          ((m_eAFState != E_AF_PASSIVE_SCAN) &&
           (m_eAFState != E_AF_ACTIVE_SCAN)),
          ((m_eAFState == E_AF_PASSIVE_FOCUSED) ||
           (m_eAFState == E_AF_FOCUSED_LOCKED)),
          getFocusDistance(), m_eEvent) < 0)
          AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s snprintf error",
          __FUNCTION__);
    }
  }

  // Level One-line log per-frame
  if (m_i4DgbOneLineLv >= DEBUG_LEVEL_FLOW)
    AFMGR_LOGD("%s", dbgBuf);

  AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s: -", __FUNCTION__);
  return err;
}
int32_t AfMgr::GetResult(std::vector<uint8_t>* const output) {
  // CAM_TRACE_NAME("AF-GetResult");
  AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s: + Dev %d, Idx %d", __FUNCTION__,
                m_i4CurrSensorDev, m_i4CurrSensorIdx);

  NSCam::vectorFastResize<uint8_t>(sizeof(af_output_info), *output);
  auto p = reinterpret_cast<af_output_info*>(output->data());
  //================================================================

  //=== static part ===//
  // getStaticInfo(AFStaticInfo_T &staticInfo, char const * caller);
  m_mgrAFOutputInfo.s_is_af_support = getAfSupport();
  m_mgrAFOutputInfo.s_is_afthread_enable = getAfThreadEnable();
  m_mgrAFOutputInfo.s_is_afhw_enable_p1 = getAfHwEnableByP1();
  AFMGR_LOGD_IF(
      LEVEL_VERBOSE,
      "[log%d][%s] Dev(%d), afSupport %d, afThreadEnable %d, afHwEnableByP1 %d",
      m_i4DgbLogLv, __FUNCTION__, m_i4CurrSensorDev,
      m_mgrAFOutputInfo.s_is_af_support, m_mgrAFOutputInfo.s_is_afthread_enable,
      m_mgrAFOutputInfo.s_is_afhw_enable_p1);

  m_mgrAFOutputInfo.s_crp_r1_sel_1 = 1;  // default 1: RAW for AF without LTM
  m_mgrAFOutputInfo.s_last_focus_pos = m_sAFOutput->af_best_pos;

  // af table info
  if (NULL != m_sAFTuningSet.calitable.data) {
    int32_t step_cnt = 0;
    int32_t* tbl_data = NULL;
    tbl_data = reinterpret_cast<int32_t*>(getAFTable(&step_cnt));
    if (tbl_data && step_cnt <= AF_TABLE_NUM) {
      memcpy(m_mgrAFOutputInfo.s_af_table, tbl_data,
             sizeof(int32_t) * step_cnt);
      m_mgrAFOutputInfo.s_af_table_step_count = step_cnt;
    }
  }
  m_mgrAFOutputInfo.s_af_table_min_pos = m_mgrAFOutputInfo.ref_dac_min;
  m_mgrAFOutputInfo.s_af_table_max_pos = m_mgrAFOutputInfo.ref_dac_max;
  AFMGR_LOGD_IF(LEVEL_VERBOSE, "[%s] tbl info, step_count %d [%d]%d [%d]%d",
                __FUNCTION__, m_mgrAFOutputInfo.s_af_table_step_count, 0,
                m_mgrAFOutputInfo.s_af_table[0], 10,
                m_mgrAFOutputInfo.s_af_table[10]);

  // to fsc init info
  if (NULL != m_sAFTuningSet.zo_effect.data) {
    m_mgrAFOutputInfo.fscinfo_macro_to_inf_ratio = m_tuningset_zo_effect_5;
  }
  m_mgrAFOutputInfo.fscinfo_dac_inf = m_i4AFTabStr;
  m_mgrAFOutputInfo.fscinfo_dac_macro = m_i4AFTabEnd;
  m_mgrAFOutputInfo.fscinfo_damping_time = 12;
  m_mgrAFOutputInfo.fscinfo_readout_time_us = m_i4P1TimeReadOut;
  m_mgrAFOutputInfo.fscinfo_init_dac = m_i4InitPos;
  m_mgrAFOutputInfo.fscinfo_af_table_start = m_i4AFTabStr;
  m_mgrAFOutputInfo.fscinfo_af_table_end = m_i4AFTabEnd;
  AFMGR_LOGD_IF(LEVEL_VERBOSE, "[%s] fsc info %d, %d, %d, %d, %d, %d, %d, %d",
                __FUNCTION__, m_mgrAFOutputInfo.fscinfo_macro_to_inf_ratio,
                m_mgrAFOutputInfo.fscinfo_dac_inf,
                m_mgrAFOutputInfo.fscinfo_dac_macro,
                m_mgrAFOutputInfo.fscinfo_damping_time,
                m_mgrAFOutputInfo.fscinfo_readout_time_us,
                m_mgrAFOutputInfo.fscinfo_init_dac,
                m_mgrAFOutputInfo.fscinfo_af_table_start,
                m_mgrAFOutputInfo.fscinfo_af_table_end);
  // to fsc per-frame info
  m_mgrAFOutputInfo.fscinfo_stt_num = fscInfo.SttNum;
  m_mgrAFOutputInfo.fscinfo_set_count = fscInfo.SetCount;
  m_mgrAFOutputInfo.fscinfo_dac_info_from[0] = fscInfo.DACInfo[0].DAC_From;
  m_mgrAFOutputInfo.fscinfo_dac_info_to[0] = fscInfo.DACInfo[0].DAC_To;
  m_mgrAFOutputInfo.fscinfo_dac_info_percent[0] = fscInfo.DACInfo[0].Percent;
  m_mgrAFOutputInfo.fscinfo_dac_info_from[1] = fscInfo.DACInfo[1].DAC_From;
  m_mgrAFOutputInfo.fscinfo_dac_info_to[1] = fscInfo.DACInfo[1].DAC_To;
  m_mgrAFOutputInfo.fscinfo_dac_info_percent[1] = fscInfo.DACInfo[1].Percent;

  //=== dynamic part ===//
  // getResult(AFResult_T &result);
  if (m_i4EnableAF <= 0) {
    m_mgrAFOutputInfo.res_result_num = -1;
    m_mgrAFOutputInfo.res_af_mode = 5;
    m_mgrAFOutputInfo.af_state = 0;
    m_mgrAFOutputInfo.res_lens_state = 0;
    m_mgrAFOutputInfo.res_caf_req_diffev_x1000 = 0xFFFF;
    m_mgrAFOutputInfo.res_lock_ae_req = 0;
    m_mgrAFOutputInfo.res_lens_position = 0;
    m_mgrAFOutputInfo.res_is_focus_finish = 1;
    m_mgrAFOutputInfo.res_is_focused = 1;
    m_mgrAFOutputInfo.res_lens_focus_distance = 0;
    AFMGR_LOGD_IF(
        LEVEL_VERBOSE,
        "[%s] AF NOT ENABLE, resultNum = %d, afMode = %d, afState = %d, "
        "lensState = %d, cafEvReq = %d, lockAEReq = %d, vcmNextPosition = %d, "
        "isFocusFinish = %d, isFocused = %d, focusDistance = %f, eEvent = 0x%x",
        __FUNCTION__, m_mgrAFOutputInfo.res_result_num,
        m_mgrAFOutputInfo.res_af_mode, m_mgrAFOutputInfo.af_state,
        m_mgrAFOutputInfo.res_lens_state,
        m_mgrAFOutputInfo.res_caf_req_diffev_x1000,
        m_mgrAFOutputInfo.res_lock_ae_req,
        m_mgrAFOutputInfo.focus_move_next_pos,
        m_mgrAFOutputInfo.res_is_focus_finish, m_mgrAFOutputInfo.res_is_focused,
        m_mgrAFOutputInfo.res_lens_focus_distance, m_eEvent);
  } else {
    if (m_i4SyncAFtrig != 1) {
      m_mgrAFOutputInfo.af_state = m_eAFState;
    }
    m_mgrAFOutputInfo.res_result_num = m_u4ReqMagicNum;
    m_mgrAFOutputInfo.res_af_mode = m_eCurAFMode;
    // type, num, left, top, right, bottom, isFDAF
    m_mgrAFOutputInfo.res_af_regions[0] = 0;
    m_mgrAFOutputInfo.res_af_regions[1] = 1;
    m_mgrAFOutputInfo.res_af_regions[2] = m_sArea_LastFocusing.x;
    m_mgrAFOutputInfo.res_af_regions[3] = m_sArea_LastFocusing.y;
    m_mgrAFOutputInfo.res_af_regions[4] =
        m_sArea_LastFocusing.x + m_sArea_LastFocusing.width;
    m_mgrAFOutputInfo.res_af_regions[5] =
        m_sArea_LastFocusing.y + m_sArea_LastFocusing.height;
    m_mgrAFOutputInfo.res_af_regions[6] =
        (m_sArea_TypeSel == AF_ROI_SEL_FD) ? 1 : 0;

    m_mgrAFOutputInfo.res_af_scenechange = m_sAFOutput->is_scene_change;
    m_mgrAFOutputInfo.res_is_focus_finish =
        (m_eAFState != E_AF_PASSIVE_SCAN) && (m_eAFState != E_AF_ACTIVE_SCAN);
    m_mgrAFOutputInfo.res_is_focused = (m_eAFState == E_AF_PASSIVE_FOCUSED) ||
                                       (m_eAFState == E_AF_FOCUSED_LOCKED);
    m_mgrAFOutputInfo.res_focus_value = m_sAFOutput->af_value;

    m_mgrAFOutputInfo.res_lens_state = m_lensState;
    m_mgrAFOutputInfo.res_lens_focus_distance = getFocusDistance();
    // getFocusRange(&(m_mgrAFOutputInfo.res_lens_focus_range_near),
    //              &(m_mgrAFOutputInfo.res_lens_focus_range_far));
    m_mgrAFOutputInfo.res_lens_focus_range_near =
        (m_mgrAFOutputInfo.res_lens_focus_distance) + 0.1;
    m_mgrAFOutputInfo.res_lens_focus_range_far =
        (m_mgrAFOutputInfo.res_lens_focus_distance - 0.1 >= 0) ?
        (m_mgrAFOutputInfo.res_lens_focus_distance - 0.1) : 0;
    AFMGR_LOGD_IF(
        LEVEL_FLOW,
        "[%s] getFocusRange n %.4f, f %.4f, ",
        __FUNCTION__, m_mgrAFOutputInfo.res_lens_focus_range_near,
        m_mgrAFOutputInfo.res_lens_focus_range_far);

    m_mgrAFOutputInfo.res_lens_position = m_sAFOutput->af_pos;
    m_mgrAFOutputInfo.focus_move_next_pos = getAFPos();
    // Add Optical zoom IO
    m_mgrAFOutputInfo.focus_excitation = m_sAFOutput->focus_stm_exc;
    m_mgrAFOutputInfo.focus_move_speed = m_sAFOutput->focus_speed;
    m_mgrAFOutputInfo.focus_range_inf = m_sAFOutput->search_range_inf;
    m_mgrAFOutputInfo.focus_range_mac = m_sAFOutput->search_range_mac;
    m_mgrAFOutputInfo.zoom_move_next_pos = m_sAFOutput->zoom_pos;
    m_mgrAFOutputInfo.zoom_excitation = m_sAFOutput->zoom_stm_exc;
    m_mgrAFOutputInfo.zoom_move_speed = m_sAFOutput->zoom_speed;
    m_mgrAFOutputInfo.zoom_range_wide = m_sAFOutput->zoom_wide_pos;
    m_mgrAFOutputInfo.zoom_range_tele = m_sAFOutput->zoom_tele_pos;

    m_mgrAFOutputInfo.res_lock_ae_req =
        i4IsLockAERequest;  // keep only force lock ; algo no longer lock AE
    m_mgrAFOutputInfo.res_caf_searching = m_sAFOutput->caf_searching;
    m_mgrAFOutputInfo.res_caf_req_diffev_x1000 =
        (m_sAFOutput->caf_ev_diff_x1000 > 0) ? (m_sAFOutput->caf_ev_diff_x1000)
                                             : (0xFFFF);

    // per-frame log
    if ((LEVEL_VERBOSE) ||
        ((LEVEL_FLOW) &&
         (m_u4LatestResNum != m_mgrAFOutputInfo.res_result_num)) ||
        (m_eAFState != m_eAFStatePre)) {
      AFMGR_LOGI(
          "[%s] resultNum = %d, afMode = %d, afState = %d, lensState = %d, "
          "cafEvReq = %d, cafSearching = %d, refFV = %d|%d, vcmNextPosition = "
          "%d, isFocusFinish "
          "= %d, isFocused = %d, focusDistance = %f, eEvent = 0x%x",
          __FUNCTION__, m_mgrAFOutputInfo.res_result_num,
          m_mgrAFOutputInfo.res_af_mode, m_mgrAFOutputInfo.af_state,
          m_mgrAFOutputInfo.res_lens_state,
          m_mgrAFOutputInfo.res_caf_req_diffev_x1000,
          m_mgrAFOutputInfo.res_caf_searching,
          (uint32_t)(m_mgrAFOutputInfo.res_focus_value >> 32),
          (uint32_t)(m_mgrAFOutputInfo.res_focus_value),
          m_mgrAFOutputInfo.focus_move_next_pos,
          m_mgrAFOutputInfo.res_is_focus_finish,
          m_mgrAFOutputInfo.res_is_focused,
          m_mgrAFOutputInfo.res_lens_focus_distance, m_eEvent);
    }
    m_eAFStatePre = m_eAFState;
    m_u4LatestResNum = m_mgrAFOutputInfo.res_result_num;
  }

  //=== hw config part ===//
  if (1) {  //  {(m_sAFHwConfigOutput.isChanged) {
    uint32_t tmpThr = PROPERTY_GET("vendor.debug.af_mgr.thr", -1);
    uint32_t tmpSat = PROPERTY_GET("vendor.debug.af_mgr.sat", -1);

    af_output_info* tOut = &m_mgrAFOutputInfo;
    tOut->af_stat_config.roi.left = m_sAFHwConfigOutput.roi_x;
    tOut->af_stat_config.roi.top = m_sAFHwConfigOutput.roi_y;
    tOut->af_stat_config.roi.width = m_sAFHwConfigOutput.roi_w;
    tOut->af_stat_config.roi.height = m_sAFHwConfigOutput.roi_h;
    tOut->af_stat_config.th_sat_g =
        (tmpSat > -1) ? (tmpSat) : (m_sAFHwConfigOutput.th_g_sat);
    tOut->af_stat_config.th_h[0] =
        (tmpThr > -1) ? (tmpThr) : (m_sAFHwConfigOutput.th_h0_filter);
    tOut->af_stat_config.th_h[1] =
        (tmpThr > -1) ? (tmpThr) : (m_sAFHwConfigOutput.th_h1_filter);
    tOut->af_stat_config.th_h[2] =
        (tmpThr > -1) ? (tmpThr) : (m_sAFHwConfigOutput.th_h2_filter);
    tOut->af_stat_config.th_v =
        (tmpThr > -1) ? (tmpThr) : (m_sAFHwConfigOutput.th_v_filter);
    tOut->af_stat_config.blk_pixel_xnum = m_sAFHwConfigOutput.blk_pixel_x;
    tOut->af_stat_config.blk_pixel_ynum = m_sAFHwConfigOutput.blk_pixel_y;
    tOut->af_stat_config.fir_type = m_sAFHwConfigOutput.sel_fir_type;
    tOut->af_stat_config.iir_type = m_sAFHwConfigOutput.sel_iir_type;
    tOut->af_stat_config.data_gain[0] = m_sAFHwConfigOutput.sgg[0];
    tOut->af_stat_config.data_gain[1] = m_sAFHwConfigOutput.sgg[1];
    tOut->af_stat_config.data_gain[2] = m_sAFHwConfigOutput.sgg[2];
    tOut->af_stat_config.data_gain[3] = m_sAFHwConfigOutput.sgg[3];
    tOut->af_stat_config.data_gain[4] = m_sAFHwConfigOutput.sgg[4];
    tOut->af_stat_config.data_gain[5] = m_sAFHwConfigOutput.sgg[5];
    tOut->af_stat_config.data_gain[6] = m_sAFHwConfigOutput.sgg[6];

    memcpy(&(tOut->af_stat_config_w), &(tOut->af_stat_config),
           sizeof(mtk_cam_uapi_af_param));
    // newConfigNum: configID set by algo frameNum, when config-isChanged
    AFMGR_LOGD_IF((m_sAFHwConfigOutput.isChanged) || LEVEL_FLOW,
                  "%s hwconfig changed(%d), w_cfgNum(%d), config L(%d) T(%d) "
                  "W(%d) H(%d), "
                  "S(%d) H(%d) V(%d) F(%d) I(%d) X(%d) Y(%d) D(%d)\n",
                  __FUNCTION__, m_sAFHwConfigOutput.isChanged,
                  m_sAFHwConfigOutput.newConfigNum,
                  m_mgrAFOutputInfo.af_stat_config.roi.left,
                  m_mgrAFOutputInfo.af_stat_config.roi.top,
                  m_mgrAFOutputInfo.af_stat_config.roi.width,
                  m_mgrAFOutputInfo.af_stat_config.roi.height,
                  m_mgrAFOutputInfo.af_stat_config.th_sat_g,
                  m_mgrAFOutputInfo.af_stat_config.th_h[0],
                  m_mgrAFOutputInfo.af_stat_config.th_v,
                  m_mgrAFOutputInfo.af_stat_config.fir_type,
                  m_mgrAFOutputInfo.af_stat_config.iir_type,
                  m_mgrAFOutputInfo.af_stat_config.blk_pixel_xnum,
                  m_mgrAFOutputInfo.af_stat_config.blk_pixel_ynum,
                  m_mgrAFOutputInfo.af_stat_config.data_gain[3]);
  }

  // Data to afassist
  if (m_bEnablePD) {
    m_mgrAFOutputInfo.afasst_subsampling = m_i4PDSubSamplingCal;
    m_mgrAFOutputInfo.frame_number = m_u4StaMagicNum;
    uint32_t afasst_roi_num = (m_i4PDCalculateWinNum > MAX_SIZE_OF_AFASSIST_ROI)
                                  ? (MAX_SIZE_OF_AFASSIST_ROI)
                                  : (m_i4PDCalculateWinNum);
    m_mgrAFOutputInfo.afasst_roi_num = afasst_roi_num;
    struct pd_roi_info* p_afasst_data =
        m_mgrAFOutputInfo.afasst_roi_info;
    for (uint32_t i = 0; i < afasst_roi_num; i++) {
      p_afasst_data[i].type = m_sPDCalculateWin[i].type;
      p_afasst_data[i].roi.x = m_sPDCalculateWin[i].pd_roi.x;
      p_afasst_data[i].roi.y = m_sPDCalculateWin[i].pd_roi.y;
      p_afasst_data[i].roi.width = m_sPDCalculateWin[i].pd_roi.width;
      p_afasst_data[i].roi.height = m_sPDCalculateWin[i].pd_roi.height;
      p_afasst_data[i].roi.info = m_sPDCalculateWin[i].pd_roi.info;
      p_afasst_data[i].md_enable = m_aPDCalculateMD[i];
      p_afasst_data[i].roi_id = m_aPDCalculateWinID[i];
    }
    m_mgrAFOutputInfo.afasst_fdinfo_x = m_sAFIrgCommand.FDROI.rect[0].x;
    m_mgrAFOutputInfo.afasst_fdinfo_y = m_sAFIrgCommand.FDROI.rect[0].y;
    m_mgrAFOutputInfo.afasst_fdinfo_w = m_sAFIrgCommand.FDROI.rect[0].width;
    m_mgrAFOutputInfo.afasst_fdinfo_h = m_sAFIrgCommand.FDROI.rect[0].height;
    m_mgrAFOutputInfo.afasst_fdinfo_rip = m_sAFIrgCommand.FDROI.landmark_rip[0];
    if (m_sAFDebugOutput) {
      uint32_t roi_num = m_sAFDebugOutput->roi_num;
      struct af_assist_debug_info& dbg_info = m_mgrAFOutputInfo.afasst_dbg_info;
      if (roi_num > AFASST_MAX_DEBUG_FV_OUT_NUM) {
        roi_num = AFASST_MAX_DEBUG_FV_OUT_NUM;
      }
      for (uint32_t i = 0; i < roi_num; i++) {
        dbg_info.alt_roi_id[i] = m_sAFDebugOutput->pd_roi_id[i];
        dbg_info.alt_roi_fv[i] = m_sAFDebugOutput->pd_roi_fv[i];
      }
      dbg_info.alt_roi_num = roi_num;
    }
  } else {
    m_mgrAFOutputInfo.frame_number = 0;
    m_mgrAFOutputInfo.afasst_roi_num = 0;
    m_mgrAFOutputInfo.afasst_fdinfo_x = 0;
    m_mgrAFOutputInfo.afasst_fdinfo_y = 0;
    m_mgrAFOutputInfo.afasst_fdinfo_w = 0;
    m_mgrAFOutputInfo.afasst_fdinfo_h = 0;
    m_mgrAFOutputInfo.afasst_fdinfo_rip = 0;
  }

  //=== Misc ===//
  m_mgrAFOutputInfo.is_af_search = m_sAFOutput->is_af_search;
  m_mgrAFOutputInfo.search_range_inf = m_sAFOutput->search_range_inf;
  m_mgrAFOutputInfo.search_range_mac = m_sAFOutput->search_range_mac;
  m_mgrAFOutputInfo.gmv_x = 0;
  m_mgrAFOutputInfo.gmv_y = 0;
  m_mgrAFOutputInfo.gmv_conf_x = 0;
  m_mgrAFOutputInfo.gmv_conf_y = 0;
  m_mgrAFOutputInfo.gmv_max = 0;

  //=== debug info ===//
  GetDebugExif(m_mgrAFOutputInfo.exif_debug_info);

  //================================================================
  // pass the output info out
  memcpy(p, &m_mgrAFOutputInfo, sizeof(af_output_info));

  AFMGR_LOGD_IF(LEVEL_FLOW, "AF-%-15s: -", __FUNCTION__);
  return 0;
}

int32_t AfMgr::AfSync(int32_t flag, int32_t pos, af_SyncInfo& p_sync_info) {
  // CAM_TRACE_NAME("AF-AfSync");
  AFMGR_LOGD("AF-%-15s: + Dev %d, Idx %d, flag %d", __FUNCTION__,
             m_i4CurrSensorDev, m_i4CurrSensorIdx, flag);
  if (s_pIAfCxU != NULL) {
    std::lock_guard<std::mutex> lock(m_SyncAfLock);

    switch (flag) {
      case 0:  // do nothing
        break;
      case 1:  // slave do get info
        s_pIAfCxU->SyncAF_setSyncMode(p_sync_info.sync_mode);
        p_sync_info.s_temp = 0x50000;
        s_pIAfCxU->SyncAF_motorRange(p_sync_info);
        break;
      case 2:  // master  do cal
        pos = s_pIAfCxU->SyncAF_getSyncInfo(p_sync_info);

        // master mgr get
        syncAFgetInfo(p_sync_info);
        break;
      case 3:  // slave do move lens & set trigger
        if (pos != 0xFFFF && pos > 0) {
          s_pIAfCxU->SyncAF_setSyncInfo(pos, p_sync_info);
          m_sAFOutput->af_pos = pos;
          if ((p_sync_info.s_temp >> 16) == 5) {
            m_sAFOutput->af_pos = p_sync_info.s_pos;
          }
          // slave mgr set
          syncAFsetInfo(p_sync_info);
        }
        // AFMGR_LOGD("syncPos %d \n", pos);
        s_pIAfCxU->SyncAF_getMain2CalibPos(p_sync_info);
        break;
      case 4:  // master confirm trigger
        s_pIAfCxU->SyncAF_calibPos(p_sync_info);
        break;
    }
  } else {
    AFMGR_LOGD("AF-%-15s:s_pIAfCxU Null pointer, Skip AF sync ", __FUNCTION__);
  }
  return pos;
}

int32_t AfMgr::Stop(const af_stop_info_t& p_stop_info) {
  // CAM_TRACE_NAME("AF-Stop");
  AFMGR_LOGD("AF-%-15s: + Dev %d, Idx %d", __FUNCTION__, m_i4CurrSensorDev,
             m_i4CurrSensorIdx);

  std::lock_guard<std::mutex> lock(m_mainLock);

  // clear pd parameters.
  m_bRunPDEn = false;
  m_bEnablePD = false;

  UpdateState(EVENT_CMD_STOP);
  m_i4isAFStarted = 0;

  AFMGR_LOGD("AF-%-15s: -", __FUNCTION__);
  return 0;
}

int32_t AfMgr::Uninit(const af_uninit_info_t& p_uninit_info) {
  // CAM_TRACE_NAME("AF-Uninit");
  AFMGR_LOGD("AF-%-15s: + Dev %d, Idx %d", __FUNCTION__, m_i4CurrSensorDev,
             m_i4CurrSensorIdx);

  std::lock_guard<std::mutex> lock(m_mainLock);

  // Camera Power Off, call by HAL, MW
  int32_t ret = 1;

  // if ( m_pMcuDrv)
  //{
  //    AFMGR_LOGD( "AF-%-15s: uninitMcuDrv - Dev: %d", __FUNCTION__,
  //    m_i4CurrSensorDev); m_pMcuDrv->uninit(); m_pMcuDrv->destroyInstance();
  //    m_pMcuDrv = NULL;
  //}
  // camPwrOffLD();

  if (1 == m_i4Users) {
    // Clear EMAF flag when leaving camera
    // m_bIsFullScan = MFALSE;
    m_aCurEMAFFlag = 0;
    m_aPreEMAFFlag = 0;
    m_aAdvFSRepeatTime = 10;
    memset(&m_sAFTuningInfo, 0, sizeof(AFTuningInfo_T));
    memset(&m_sAFTuningSet, 0, sizeof(AFTuningSet_T));

    // Finalize afAlgo, after all af_Process
    af_Finalize(c_sensorAlgoID, NULL, 0, NULL, 0);

    ret = 0;
  } else {
    /**
     *  Do not uninit af_mgr :
     *  1. User Cnt   >1 : af_mgr is still used.
     *  2. User Cnt <=0  : wrong host flow.
     */
    AFMGR_LOGD("AF-%-15s: no uninit, user %d", __FUNCTION__, m_i4Users);
  }
  // android_atomic_dec( &m_i4Users);
  m_i4Users--;

  AFMGR_LOGD("AF-%-15s: -, users %d", __FUNCTION__, m_i4Users);
  return ret;
}

int32_t AfMgr::SendAFCtrl(eAFCtrl ctrl_enum,
                          void* ctrl_in,
                          int size_in,
                          void* ctrl_out,
                          int size_out) {
  af_Group* group_in = reinterpret_cast<af_Group*>(ctrl_in);
  af_Group* group_out = reinterpret_cast<af_Group*>(ctrl_out);
  switch (ctrl_enum) {
    case AFCtrl_Init: {
      if (group_in != nullptr) {
        if (group_in->number > 0) {
          af_init_info_t* init_out =
              reinterpret_cast<af_init_info_t*>(group_in->units[0].data);
          AFUtilFuncPtr* func_ptr =
              reinterpret_cast<AFUtilFuncPtr*>(group_in->units[1].data);
          int32_t src_sz = group_in->units[0].size;
          int32_t tar_sz = sizeof(af_init_info_t);
          if (tar_sz == src_sz) {
            Init(*init_out, *func_ptr);
          } else {
            AFMGR_LOGE("[%s] no INIT due to the size(%d,%d) is wrong",
                       __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
    }
      break;
    case AFCtrl_Config: {
      if (group_in != nullptr) {
        if (group_in->number > 0) {
          af_config_info_t* func_ptr =
              reinterpret_cast<af_config_info_t*>(group_in->units->data);
          int32_t src_sz = group_in->units->size;
          int32_t tar_sz = sizeof(af_config_info_t);
          if (tar_sz == src_sz) {
            Config(*func_ptr);
          } else {
            AFMGR_LOGE("[%s] no CONFIG due to the size(%d,%d) is wrong",
                       __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
    }
      break;
    case AFCtrl_Start: {
      if (group_in != nullptr) {
        if (group_in->number > 0) {
          af_start_info_t* func_ptr =
              reinterpret_cast<af_start_info_t*>(group_in->units->data);
          int32_t src_sz = group_in->units->size;
          int32_t tar_sz = sizeof(af_start_info_t);
          if (tar_sz == src_sz) {
            Start(*func_ptr);
          } else {
            AFMGR_LOGE("[%s] no START due to the size(%d,%d) is wrong",
                       __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
    }
      break;
    case AFCtrl_SetParam:
      if (group_in != nullptr) {
        if (group_in->number > 0) {
          af_input_info_t* func_ptr =
              reinterpret_cast<af_input_info_t*>(group_in->units->data);
          int32_t src_sz = group_in->units->size;
          int32_t tar_sz = sizeof(af_input_info_t);
          if (tar_sz == src_sz) {
            SetParam(*func_ptr);
          } else {
            AFMGR_LOGE("[%s] no SETPARAM due to the size(%d,%d) is wrong",
                       __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
      break;
    case AFCtrl_DoCalculation: {
      if (group_in != nullptr) {
        if (group_in->number > 0) {
          af_calc_info_t* func_ptr =
              reinterpret_cast<af_calc_info_t*>(group_in->units->data);
          int32_t src_sz = group_in->units->size;
          int32_t tar_sz = sizeof(af_calc_info_t);
          if (tar_sz == src_sz) {
            DoCalculation(*func_ptr);
          } else {
            AFMGR_LOGE("[%s] no DOCALCULATION due to the size(%d,%d) is wrong",
                       __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
    }
      break;
    case AFCtrl_GetResult: {
      if (group_in != nullptr) {
        if (group_in->number > 0) {
          std::vector<uint8_t>* func_ptr =
              reinterpret_cast<std::vector<uint8_t>*>(group_in->units->data);
          GetResult(func_ptr);
        }
      }
    }
      break;
    case AFCtrl_AfSync: {
      if (group_in != nullptr) {
        if (group_in->number > 3) {
          *reinterpret_cast<int32_t*>(group_in->units[3].data) =
              AfSync(*reinterpret_cast<int32_t*>(group_in->units[0].data),
                     *reinterpret_cast<int32_t*>(group_in->units[1].data),
                     *reinterpret_cast<af_SyncInfo*>(group_in->units[2].data));
        }
      }
    }
      break;
    case AFCtrl_Stop: {
      if (group_in != nullptr) {
        if (group_in->number > 0) {
          af_stop_info_t* func_ptr =
              reinterpret_cast<af_stop_info_t*>(group_in->units->data);
          int32_t src_sz = group_in->units->size;
          int32_t tar_sz = sizeof(af_stop_info_t);
          if (tar_sz == src_sz) {
            Stop(*func_ptr);
          } else {
            AFMGR_LOGE("[%s] no STOP due to the size(%d,%d) is wrong",
                       __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
    }
      break;
    case AFCtrl_Uninit: {
      if (group_in != nullptr) {
        if (group_in->number > 0) {
          af_uninit_info_t* func_ptr =
              reinterpret_cast<af_uninit_info_t*>(group_in->units->data);
          int32_t src_sz = group_in->units->size;
          int32_t tar_sz = sizeof(af_uninit_info_t);
          if (tar_sz == src_sz) {
            Uninit(*func_ptr);
          } else {
            AFMGR_LOGE("[%s] no UNINIT due to the size(%d,%d) is wrong",
                       __FUNCTION__, tar_sz, src_sz);
          }
        }
      }
    }
      break;
    default:
      break;
  }
  return 0;
}
