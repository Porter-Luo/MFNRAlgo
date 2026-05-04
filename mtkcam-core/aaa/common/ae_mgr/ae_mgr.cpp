/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited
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
#include "ae_mgr/ae_mgr.h"

/* define */
static unsigned int NumofUsers;

#define ENABLE_LIGHT_CALC_INIT_INDEX 0

#define MY_INST_AE_MGR INST_T<AeMgr>
static std::array<MY_INST_AE_MGR, SENSOR_IDX_MAX> gMultiton;

#define CAPTURE_FEATURE_NEED_MSHOT_7S \
m_rAEMapKey.db_feature == NSIspTuning::EFeature_Capture_aihdr_se || \
m_rAEMapKey.db_feature == NSIspTuning::EFeature_Capture_aimotion_unblur_hdr || \
m_rAEMapKey.db_feature == NSIspTuning::EFeature_Capture_aimotion_unblur_ldr || \
m_rAEMapKey.db_feature == \
  NSIspTuning::EFeature_Capture_aimotion_unblur_hdr_aifr || \
m_rAEMapKey.db_feature == \
  NSIspTuning::EFeature_Capture_aimotion_unblur_ldr_aifr || \
m_rAEMapKey.db_feature == NSIspTuning::EFeature_Capture_aishutter1 ||\
m_rAEMapKey.db_feature == NSIspTuning::EFeature_Capture_aishutter2

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AeMgr& AeMgr::getInstance(MINT32 const i4SensorIndex) {
  /* int i4SensorIndex = NS3Av3::mapSensorDevToIdx(i4SensorDev);
   if (i4SensorIndex >= SENSOR_IDX_MAX || i4SensorIndex < 0)
   {
       AE_LOGE("Unsupport sensor Index: %d\n",
   i4SensorIndex);
       //return NULL;
   }*/
  MY_INST_AE_MGR& rSingleton = gMultiton[i4SensorIndex];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AeMgr>(i4SensorIndex);
  });

  return *(rSingleton.instance);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AeMgr::AeMgr(MINT32 const i4SensorIndex)
    : m_pIAeFlowCPU(NULL),
      m_pIAiShutterCalc(NULL),
      m_eSensorDev(NSAeMgr::ESensorDev_None),
      m_i4SensorIdx(i4SensorIndex),
      m_i4SensorID(0),
      /* ADB cmd */
      // log & dump relative
      m_i4AELogLevel(AE_LOG_LV_1),
      m_3ALogEnable(0),
      m_i4DgbLogI(0),
      m_i4DgbLogE(0),
      m_bAAODumpEnable(MFALSE),
      m_u1AAIDebugEnable(0),
      // test relative
      m_bAdbAEPreviewUpdate(MFALSE),
      m_bAdbAECaptureUpdate(MFALSE),
      m_bAdbAELock(MFALSE),
      m_bAutoTestEnable(0),
      m_bExpEffectCheckEnable(0),
      m_u4AdbISOspeed(0),
      m_u4IndexTestCnt(0),
      m_u4VerifyCase(0),
      // seldom usage ?
      m_bLockBlackLevel(MFALSE),
      m_i4ConvergenceSpeed(0),
      m_bExtSetConverge(MFALSE),
      // is dummy request
      m_bIsDummyRequest(MFALSE),
      // mode relative
      m_eSensorMode(NSIspTuning::ESensorMode_Preview),
      m_eAEMode(LIB3A_AE_MODE_ON),
      m_eAECamMode(LIB3A_AECAM_MODE_PHOTO),
      m_eAEMeterMode(LIB3A_AE_METERING_MODE_CENTER_WEIGHT),
      m_eAEScene(LIB3A_AE_SCENE_AUTO),
      m_u4AEISOSpeedMode(0),
      m_u4AEISOSpeed(0),
      m_u8AEShutter(0),
      m_u4FlickerFrequency(50),
      m_eAETargetMode(AE_MODE_NORMAL),
      m_u4IsAFSearching(0),
      m_u4AfEvDiff_x1000(16000),
      m_i4AWBcct(0),
      m_i4SubsampleSync(0),
      m_bIsAOVModeEnable(MFALSE),
      // req
      m_u4RequestNum(0),
      // flicker related
      m_i4Flicker50HzScore(0),
      m_i4Flicker60HzScore(0),
      m_i4FlickerScoreActive(0),
      // lock & evcomp
      m_bAELock(MFALSE),
      m_bAPAELock(MFALSE),
      m_eAdbEVcompEnable(MFALSE),
      m_eAPEVcomp(0),
      m_eAlgoEVcomp(0),
      m_fEVCompStep(1),
      m_i4EVCompIndex(0),
      /* window relative */
      m_i4AE_custom_metering_table_mode(0),
      m_i4AE_clusive_roi_mode(0),
      m_ae_custom_metering_table_array(NULL),
      m_i4ZoomRatio(0),
      m_bAFTouchROISet(MFALSE),
      m_bFDenable(MFALSE),
      // AeMgr TG size
      m_i4TgWidth(0),
      m_i4TgHeight(0),
      m_i4RotateDegree(0),
      m_u1AAIEnable(MFALSE),
      // min/max fps
      m_i4AEMaxFps(LIB3A_AE_FRAMERATE_MODE_30FPS),
      m_i4AEMinFps(LIB3A_AE_FRAMERATE_MODE_05FPS),
      /* sensor info */
      m_u4LineTime(0),
      m_u4BinSumRatio(1),
      m_u4MaximumBinSumRatio(1),
      m_i4FineIntegLine(0),
      /* doPvAE input */
      m_pAAOStatBuf(NULL),
      m_u4AAOWidth(120),
      m_u4AAOHeight(90),
      // AAHO buf info
      m_pAAHOStatBuf1(NULL),
      m_pAAHOStatBuf2(NULL),
      m_pAAHOStatBuf3(NULL),
      /* AE output */
      m_eAEState(AE_STATE_INACTIVE),
      m_bAEStable(MFALSE),
      m_bIsAESoftStable(MFALSE),
      m_u4CWVY(0),
      m_u4CWRY(0),
      m_u4CWSY(0),
      m_u4RealAvgY(0),
      m_u4RealAvgYFull(0),
      m_bRealISOSpeed(MFALSE),
      m_bIsRestoreFrame(MFALSE),
      // AeMgr p-line
      m_bFPSChange(MFALSE),
      m_u4PlineMappingChangeFor(AE_PLINE_CHANGE_FOR_ALGO |
                             AE_PLINE_CHANGE_FOR_PIPE),
      m_u4PlineMappingChangeBy(AE_PLINE_CHANGE_BY_DBKEY |
                              AE_PLINE_CHANGE_BY_MANUAL),
      m_bDeviceInfoChange(MFALSE),
      m_bRequestMetaChange(MFALSE),
      m_bValidExpNumChange(MFALSE),
      m_pAEPlineTable(NULL),
      m_pAEMapPlineTable(NULL),
      m_u4FinerEVIdxBase(1),
      m_bFirstLaunchCam(MTRUE),
      m_isPlineUpdated(MFALSE),
      m_bUsingManualSetting(MFALSE),
      m_i4PreviewMaxBV(0),
      m_i4VideoMaxBV(0),
      m_i4Video1MaxBV(0),
      m_i4Video2MaxBV(0),
      m_i4ZSDMaxBV(0),
      m_i4DeltaBVIdx(0),
      m_i4DeltaSensitivityIdx(0),
      // EV or BV
      m_i4BVvalue(0),
      m_i4BVvalue_x1000(0),
      m_i4DeltaBV(0),
      m_i4BVvalueWOStrobe(0),
      m_i4EvIndex_x1000(10000),
      m_i4EvIndexReal_x1000(10000),
      m_i4EvIndexOneShot_x1000(10000),
      /* HDR relative */
      m_u4AEHDRMode(0),
      // HDR ratio
      m_u4CurVHDRratio(100),
      /* Slow Motion Buffer mode */
      m_bEnSWBuffMode(MFALSE),
      m_i4SMSubSamples(1),
      /* SW subsample mode */
      m_i4SWSubSampleMode(0),
      /* shutter ISO priority */
      m_bShutterISOPriorityMode(MFALSE),
      m_u8MaxShutter(100000),
      m_u4MaxISO(800),
      /* super night shot */
      m_bSuperNightShotMode(MFALSE),
      /* AE flow control */
      m_u4UpdateAEInfoFrom(0),
      m_bAEOutputValid(MFALSE),
      m_bEnableAE(MFALSE),
      m_bInitAE(MFALSE),
      m_bInitAEAlgo(MFALSE),
      m_bSkipCalAE(MFALSE),
      m_bFDSkipCalAE(MFALSE),
      m_bIsAESync(MFALSE),
      m_bIsAESkip(MFALSE),
      m_bIsManualAE(MFALSE),
      m_bIsIRStatusChange(MFALSE),
      m_bIsConvergenceSpeedChange(MFALSE),
      m_bIsAEMeteringTableChange(MFALSE),
      m_eAlgoType(E_AE_ALGO_CPU_DEFAULT),
      m_eAEFlowState(AE_FLOW_STATE_PREVIEW),
      m_eAEFlowOption(AE_FLOW_OPTION_NONE),
      m_u4AEMgrStateCPU(AE_MGR_STATE_INIT),
      m_bIsPlatformSet(MFALSE),
      m_bEnableTestPatternMode(MFALSE),
      /* AE Sync relative */
      m_i4Sync2AMode(SYNC2A_MODE_OFF),
      m_i4MasterCamIdx(i4SensorIndex),
      /* delay frame */
      m_i4MaxDelayFrames(ISP_GAIN_DELAY_OFFSET),
      // +++++ AE setting index mapping
      m_i4ShutterDelayFrames(0),
      m_i4SensorGainDelayFrames(0),
      m_i4IspGainDelayFrames(0),
      // for AE stat control
      m_bIsAEStatReady(MFALSE),
      /* CCT */
      m_bCCTEnable(MFALSE),
      m_bLockExposureSetting(MFALSE),
      bApplyAEPlineTableByCCT(MFALSE),
      /* for Real Time Viewer */
      m_i4DgbRtvEnable(0),
      m_i4AISDgbRtvEn(0),
      /* light info */
      m_i4LightInfo(0),
      /* mstream */
      m_i4MStreamHDRMode(0),
      /* stagger */
      m_i4ValidExpNum(0),
      m_u4ExpOffset_us(0),
      m_u4MaxMETime_us(0),
      m_u4MaxSETime_us(0),
      m_u4ReadoutTime_ns(0),
      m_u4vHDRFlickerMode(0),
      m_eAEStaggerType(AE_STAGGER_TYPE_DOL),
      m_eAETargetMode_next(AE_MODE_UNKNOWN),
      m_i4ValidExpNum_next(-1),
      m_bPrevIsSeamless(MFALSE),
      m_bNextAETargetModeChange(MFALSE),
      m_u4FullRatio(1000),
      /* AI-Shutter */
      m_bEnAiShutter(MFALSE),
      m_bAdbEnAiShutter(MFALSE),
      m_u8FrameDurationPrevious(0),
      m_bAiShutterMeDump(MFALSE),
      m_u8AiShutterUniKey(0),
      m_u8AiShutterDumpCnt(0),
      m_bSkipAiShutterCalc(MFALSE),
      m_u4AiShutterFlickerMode(0),
      m_bFlickerEnabled(0),
      m_u1EnAisZsl(0),
      /* Iris/IR related */
      m_u4IrisState(0),
      m_u4IrisCurrentPos(0),
      m_rIRIspMode(ISP_COLOR_MODE),
      /* SAT*/
      m_bInvalidDisplay(MFALSE),
      m_u4AlgoDbgIdx(0),
      m_i4AlgoDebugSize(0),
      m_i4AEDumpSize(0),
      m_pCustomDBPath(nullptr),
      m_u8DummyExposureNs(10000000L),  // dummy default 10ms
      m_u8DummyExposureLine(0) {
  /* ADB cmd */
  memset(&m_rADBAESetting, 0, sizeof(ae_algo_main_out_exp));
  memset(&m_rBaseAESetting, 0, sizeof(ae_algo_main_out_exp));

  /* perframe ctrl data */

  /* window relative */
  memset(&m_eZoomWinInfo, 0, sizeof(EZOOM_WINDOW_T));
  memset(&m_eAEMeterArea, 0, sizeof(AEMeteringArea_T));
  memset(&m_eAEFDArea, 0, sizeof(ae_algo_pf_face));
  memset(&m_eAERoiMap, 0, sizeof(uint8_t) * MTK_CAM_UAPI_ROI_MAP_BLK_NUM);

  /* sensor info */
  memset(&m_rAeHwCfgCurrent, 0, sizeof(ae_device_info_unit));
  memset(&m_rHwCfgCurrent, 0, sizeof(Device_infoII));
  memset(&m_rGainTbl, 0, sizeof(ae_device_gain_tbl));

  /* update AE info */
  memset(&m_AEPerFrameInfo, 0, sizeof(AE_PERFRAME_INFO_T));
  memset(&m_AEPreConfigInfo, 0, sizeof(ae_pre_config_info));

  /* NVRAM & DB */
  memset(&m_rAEMapKey, 0, sizeof(ae_param_map_key));

  /* new pline data */
  memset(&m_rCurrentPlineTable, 0, sizeof(ae_pline_anchor_tbl));

  /* AE algo output */
  memset(&m_rAEStatHistCfg, 0, sizeof(ae_ext_aaho_cfg_v7_0_out));
  memset(&m_rAEInfo, 0, sizeof(AE_ALGO_INFO));
  memset(&m_rAESettingPreview, 0, sizeof(ae_algo_main_out_exp));
  memset(&m_rAESettingCapture, 0, sizeof(ae_algo_main_out_exp));
  memset(&m_rAESettingMShot, 0, sizeof(ae_algo_main_out_exp));
  memset(&m_rAESettingManual, 0, sizeof(ae_algo_main_out_exp));
  memset(&m_rCPUCalOutput, 0, sizeof(AE_FLOW_ALGO_MAIN_OUT));

  /* Reset setting */
  memset(&m_rAEResetIndexSetting, 0, sizeof(AE_RESET_INDEX_SETTING));
  memset(&m_rAEFlashBackupSetting, 0, sizeof(AE_RESET_INDEX_SETTING));

  /* pipe output */
  memset(&m_rPipeCust, 0, sizeof(ae_pipe_pf_cust));
  memset(&m_rPipeOutput, 0, sizeof(ae_pipe_main_out_info));

  for (int32_t i = 0; i < ALGO_DBG_SUPPORT; i++) {
    m_pAlgoDebugData[i] = nullptr;
  }
  m_pAESettingCurrent = nullptr;

  /* manual AE Setting */
  memset(&m_rSensorCurrentInfo, 0, sizeof(AE_SENSOR_PARAM_T));

  /* super night shot */
  memset(&m_AeCustParam, 0, sizeof(AE_Cust_Param2_T));

  /* NVRAM */
  memset(&m_rAEMapKey, 0, sizeof(ae_param_map_key));

  /* GROUP_T */
  memset(&m_rPipeInitGroup, 0, sizeof(AE_FLOW_PIPE_INIT_GROUP_T));
  m_rPipeInitGroup.PipeInitInfoGroup.group = m_rPipeInitGroup.PipeInitInfo;
  m_rPipeInitGroup.PipeInitRunTimeInfoGroup.group =
    m_rPipeInitGroup.PipeInitRunTimeInfo;
  memset(&m_rPipeCalGroup, 0, sizeof(AE_FLOW_PIPE_CALCULATE_GROUP_T));
  m_rPipeCalGroup.PipePerframeInfoGroup.group =
    m_rPipeCalGroup.PipePerframeInfo;
  m_rPipeCalGroup.PipeRunTimeInfoGroup.group = m_rPipeCalGroup.PipeRunTimeInfo;
  m_rPipeCalGroup.PipeMainInInfoGroup.group = m_rPipeCalGroup.PipeMainInInfo;
  m_rPipeCalGroup.PipeExtInGroup.group = m_rPipeCalGroup.PipeExtInInfo;
  memset(&m_rAEExtGroup, 0, sizeof(AE_FLOW_CPU_EXT_GROUP_T));
  m_rAEExtGroup.ExtInGroup.group = m_rAEExtGroup.ExtInInfo;
  m_rAEExtGroup.ExtOutGroup.group = m_rAEExtGroup.ExtOutInfo;
  memset(&m_rAEExtCfgGroup, 0, sizeof(AE_FLOW_CPU_EXT_CFG_GROUP_T));
  m_rAEExtCfgGroup.AEExtCfgInGroup.group = m_rAEExtCfgGroup.AEExtCfgInInfo;
  m_rAEExtCfgGroup.AEExtCfgOutGroup.group = m_rAEExtCfgGroup.AEExtCfgOutInfo;
  memset(&m_rAEExtAAIGroup, 0, sizeof(AE_FLOW_CPU_EXT_PARA_GROUP_T));
  m_rAEExtAAIGroup.ExtParaInGroup.group = m_rAEExtAAIGroup.ExtParaInInfo;
  m_rAEExtAAIGroup.ExtParaOutGroup.group = m_rAEExtAAIGroup.ExtParaOutInfo;
  memset(&m_rAEExtInitGroup, 0, sizeof(AE_FLOW_CPU_EXT_PARA_GROUP_T));
  m_rAEExtInitGroup.ExtParaInGroup.group = m_rAEExtInitGroup.ExtParaInInfo;
  m_rAEExtInitGroup.ExtParaOutGroup.group = m_rAEExtInitGroup.ExtParaOutInfo;
  memset(&m_rAEExtMshotGroup, 0, sizeof(AE_FLOW_CPU_EXT_MSHOT_GROUP_T));
  m_rAEExtMshotGroup.MshotInGroup.group = m_rAEExtMshotGroup.MshotInInfo;
  m_rAEExtMshotGroup.MshotOutGroup.group = m_rAEExtMshotGroup.MshotOutInfo;
  memset(&m_rResultGroup, 0, sizeof(AE_FLOW_CPU_RESULT_GROUP_T));
  m_rResultGroup.ResultInGroup.group = m_rResultGroup.ResultInInfo;
  memset(&m_rCPUInitGroup, 0, sizeof(AE_FLOW_CPU_INIT_GROUP_T));
  m_rCPUInitGroup.InitInfoGroup.group = m_rCPUInitGroup.InitInfo;
  memset(&m_rCPUInitSetGroup, 0, sizeof(AE_FLOW_CPU_INIT_SET_GROUP_T));
  m_rCPUInitSetGroup.ExtInGroup.group = m_rCPUInitSetGroup.ExtInInfo;
  m_rCPUInitSetGroup.InitInfoGroup.group = m_rCPUInitSetGroup.InitInfo;
  memset(&m_rCPUStartGroup, 0, sizeof(AE_FLOW_CPU_START_GROUP_T));
  m_rCPUStartGroup.InitInfoGroup.group = m_rCPUStartGroup.InitInfo;
  m_rCPUStartGroup.InitRunTimeInfoGroup.group =
    m_rCPUStartGroup.InitRunTimeInfo;
  memset(&m_rCPUCalGroup, 0, sizeof(AE_FLOW_CPU_CALCULATE_GROUP_T));
  m_rCPUCalGroup.PerframeInfoGroup.group = m_rCPUCalGroup.PerframeInfo;
  m_rCPUCalGroup.RunTimeInfoGroup.group = m_rCPUCalGroup.RuntimeInfo;
  m_rCPUCalGroup.MainInInfoGroup.group = m_rCPUCalGroup.MainInInfo;
  memset(&m_rAECtrlDbgGroup, 0, sizeof(AE_FLOW_ALGO_DBG_GROUP_T));
  m_rAECtrlDbgGroup.AECtrlDbgGroup.group = m_rAECtrlDbgGroup.AECtrlDbgInfo;

  /* skip AE Algo. calc. mechanism */
  memset(&m_rAESkipCalcMechanism, -1, sizeof(AE_SKIP_CALC_MECHANISM));

  /* Gyro */
  m_i4AcceInfo[0] = m_i4AcceInfo[1] = m_i4AcceInfo[2] = 0;
  m_i4GyroInfo[0] = m_i4GyroInfo[1] = m_i4GyroInfo[2] = 0;

  /* mstream */
  m_i4ExposureMode.push_back(AE_EXP_MODE_NE);

  /* AI-Shutter */
  memset(&m_sAiShutterGyroInfo, 0, sizeof(strAiShutterGyroInfo));
  memset(&m_sAiShutterMeInfo, 0, sizeof(strAiShutterMeInfo));
  memset(&m_sAiShutterComInfo, 0, sizeof(strAiShutterComInfo));
  memset(&m_sAiShutterFdInfo, 0, sizeof(strAiShutterFdInfo));
  memset(&m_sAiShutterOtInfo, 0, sizeof(strAiShutterOtInfo));
  memset(&m_sAiShutterCalOut, 0, sizeof(strAiShutterCalOut));
  memset(&m_rShutterTbl, 0, sizeof(ae_ext_exp_list_out));
  memset(&m_sAIShutterDB, 0, sizeof(AiShutter_db_group));

  /* AIHDR */
  memset(&m_strAHDRInfoIn, 0, sizeof(strAHDRInfoIn));

  /* AIAWB */
  memset(&m_strAWBGainInfo, 0, sizeof(awb_gain_for_algo));
  memset(&m_i4CCM, 0, sizeof(m_i4CCM));
  /* NDD and On device tuning */
  memset(&m_strNDD_ODT_INFO, 0, sizeof(AE_NDD_ODT_INFO));

  /* buffer info */
  clearBufferInfo();

  // debug info (exif, data)
  memset(&m_rAEDebugInfo, 0, sizeof(ae_algo_exif_v7_0));

  /* AE result */
  memset(&m_sAeFinalResult, 0, sizeof(AE_RESULT_T));

  m_pIAeFlowCPU =
      IAeFlow::getInstance(IAeFlow::E_AE_FLOW_TYPE_DFT, m_i4SensorIdx);

  AE_LOG(AE_LOG_LV_1, "[AeMgr] sensorIdx:%d\n", m_i4SensorIdx);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AeMgr::~AeMgr() {
  AE_LOG(AE_LOG_LV_1, "[~AeMgr]\n");
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AeMgr::prepareAeFinalResultMember() {
  m_sAeFinalResult.ae_output_isp_info = &m_AEPerFrameInfo.rAEISPInfo;
  m_sAeFinalResult.ae_update_info = &m_AEPerFrameInfo.rAEUpdateInfo;
  m_sAeFinalResult.ae_exp_table = &m_AEPerFrameInfo.ae_exp_table;
  m_sAeFinalResult.ae_calc_table = &m_AEPerFrameInfo.ae_calc_table;
  m_sAeFinalResult.ae_exp_table_w = &m_AEPerFrameInfo.ae_exp_table_w;
  m_sAeFinalResult.ae_calc_table_w = &m_AEPerFrameInfo.ae_calc_table_w;

  m_sAeFinalResult.sensor_param = &m_rSensorCurrentInfo;
  m_sAeFinalResult.pipeOutput = m_rPipeOutput.pipe_info;
  // member for ae config
  m_sAeFinalResult.ae_stat_hist_cfg = &m_rAEStatHistCfg;
  m_sAeFinalResult.ae_roi_map = &m_eAERoiMap;
  m_sAeFinalResult.ae_preconfig_info = &m_AEPreConfigInfo;

  m_sAeFinalResult.exif_debug_data = &m_rAEDebugInfo.exif_data;
  m_sAeFinalResult.exif_debug_info = &m_rAEDebugInfo.exif_info;

  m_sAeFinalResult.ae_meter_mode = &m_eAEMeterMode;
  m_sAeFinalResult.APEVcomp = &m_eAPEVcomp;  // ae_exp_bias = m_eAPEVcomp/10
  m_sAeFinalResult.is_iris_need_switch =
    &m_rCPUCalOutput.mMainOutDataIris.switch_ctrl;
  m_sAeFinalResult.iris_target_step =
    &m_rCPUCalOutput.mMainOutDataIris.iris_x100;
  m_sAeFinalResult.ev_index = &m_i4EvIndex_x1000;
  // m_sAeFinalResult.ae_enable = MTRUE; // ?
  m_sAeFinalResult.test_pattern_mode = &m_bEnableTestPatternMode;
  m_sAeFinalResult.ae_zoom_win = &m_eZoomWinInfo;
  m_sAeFinalResult.rAEStatHistCfg = &m_rAEStatHistCfg;
  m_sAeFinalResult.eAERoiMap = &m_eAERoiMap;
  m_sAeFinalResult.pipe_info = &m_rPipeOutput.pipe_info;
  m_sAeFinalResult.dummy_exposure_ns = &m_u8DummyExposureNs;
  m_sAeFinalResult.dummy_exposure_line = &m_u8DummyExposureLine;
  m_sAeFinalResult.ae_alg_dbg_idx = &m_u4AlgoDbgIdx;
  m_sAeFinalResult.ae_alg_data_size = &m_i4AEDumpSize;
  m_sAeFinalResult.AAOWidth = &m_u4AAOWidth;
  m_sAeFinalResult.AAOHeight = &m_u4AAOHeight;

  m_sAeFinalResult.isAOVModeEnable = &m_bIsAOVModeEnable;
  m_sAeFinalResult.AAIEnable = &m_u1AAIEnable;
  m_sAeFinalResult.AAIDebugEnable = &m_u1AAIDebugEnable;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::init(MINT32 i4SensorIdx, NSAeMgr::ESensorDev_T eSensorDev) {
  // set sensor idx
  m_i4SensorIdx = i4SensorIdx;
  m_eSensorDev = eSensorDev;
  NumofUsers++;

  // get AE init property
  AEPropertyControl(INIT_TIMING);

  // reset AE Data
  resetAEData(INIT_TIMING);

  /* AE algo type decision */
  MINT32 i4CustomFlow = AE_property_get_int32("vendor.debug.ae.custom.flow", 0);

  if (i4CustomFlow) {
    // customizes AE algo, decided by sensor EEPROM
    m_eAlgoType = E_AE_ALGO_CPU_CUSTOM;
    AE_LOG(AE_LOG_LV_1,
           "init AE algo: E_AE_ALGO_CPU_CUSTOM, start AE setting: "
           "E_AE_SETTING_CPU\n");
  } else {
    // default CPU AE algo
    m_eAlgoType = E_AE_ALGO_CPU_DEFAULT;
    AE_LOG(AE_LOG_LV_1,
           "init AE algo: E_AE_ALGO_CPU_DEFAULT, start AE setting: "
           "E_AE_SETTING_CPU\n");
  }
  initializeCPUAE();

  /* AI-Shutter: init */
  m_pIAiShutterCalc = NS3A::IAiShutterCalc::createInstance();
  if (!m_pIAiShutterCalc) {
    AE_LOGE("AiShutterCalc::createInstance() fail\n");
  }
  if (m_eAEMode == LIB3A_AE_MODE_OFF &&
      m_rAEMapKey.db_app == NSIspTuning::EApp_Professional &&
      m_rAESettingManual.output_setting.table[AE_EXP_MODE_NE].exposure_ns <
        500000000L) {
    m_bUsingManualSetting = MTRUE;
  }

  prepareAeFinalResultMember();
  AE_LOG(AE_LOG_LV_1,
         "SensorDev:%d SensorMode:%d AECamMode:%d m_bInitAE:%d NumOfUsers:%d\n",
         m_eSensorDev, m_eSensorMode, m_eAECamMode, m_bInitAE, NumofUsers);

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::uninit() {
  if (m_pIAiShutterCalc != NULL) {
    NS3A::IAiShutterCalc::destroyInstance(m_pIAiShutterCalc);
    m_pIAiShutterCalc = NULL;
  }

  // reset AE Data
  resetAEData(UNINIT_TIMING);
  ae_algo_reset(m_i4SensorIdx);
  ae_pipe_reset(m_i4SensorIdx);

  if (NumofUsers > 0) {
    NumofUsers--;
  }

  AE_LOG(AE_LOG_LV_1, "NumOfUsers:%d\n", NumofUsers);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::Start() {
  AE_LOG(AE_LOG_LV_1, "+ SensorDev:%d SensorMode:%d AECamMode:%d BinRatio:%d\n",
         m_eSensorDev, m_eSensorMode, m_eAECamMode, m_u4BinSumRatio);

  // reset AE Data
  resetAEData(START_TIMING);

  startCPUAE();

  AEPropertyControl(START_TIMING);

  /* AI-Shutter: init algo */
  initializeAiShutter();

  AE_LOG(AE_LOG_LV_1, "- SensorDev:%d SensorMode:%d AECamMode:%d BinRatio:%d\n",
         m_eSensorDev, m_eSensorMode, m_eAECamMode, m_u4BinSumRatio);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::Stop() {
  if (m_pIAeFlowCPU) {
    m_pIAeFlowCPU->stop();
  }

  if (m_pIAiShutterCalc != NULL) {
    m_pIAiShutterCalc->uninit();
  }

  // reset AE Data
  resetAEData(STOP_TIMING);

  AE_LOG(AE_LOG_LV_1, "SensorDev:%d\n", m_eSensorDev);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::Resume() {
  AE_LOG(AE_LOG_LV_1, "SensorDev:%d\n", m_eSensorDev);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::Pause() {
  AE_LOG(AE_LOG_LV_1, "SensorDev:%d\n", m_eSensorDev);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AeMgr::AEPropertyControl(AE_CONTROL_TIMING_T ae_control_timing) {
  char value[PROPERTY_VALUE_MAX] = {'\0'};
  switch (ae_control_timing) {
    case INIT_TIMING:
      AE_property_get("vendor.debug.ae_mgr.log.level", value, "1");
      switch (atoi(value)) {
        case 0:
          m_i4AELogLevel = AE_LOG_LV_0;
          break;
        case 1:
          m_i4AELogLevel = AE_LOG_LV_1;
          break;
        case 2:
          m_i4AELogLevel = AE_LOG_LV_2 | AE_LOG_LV_1;
          break;
        case 3:
        default:
          m_i4AELogLevel = AE_LOG_LV_3 | AE_LOG_LV_2 | AE_LOG_LV_1;
          break;
      }

      AE_property_get("vendor.debug.ae_logi.enable", value, "0");
      m_i4DgbLogI = atoi(value);

      AE_property_get("vendor.debug.ae_loge.enable", value, "0");
      m_i4DgbLogE = atoi(value);

      AE_property_get("vendor.debug.aaa.pvlog.enable", value, "0");
      m_3ALogEnable = atoi(value);
      if (m_3ALogEnable)
        m_i4AELogLevel = AE_LOG_LV_3 | AE_LOG_LV_2 | AE_LOG_LV_1;

      m_u4CurVHDRratio = 100;
      // m_rAESettingPreview.HdrEvSetting.u4AECHdrRatio = 0;

      AE_property_get("vendor.autotesttool.enable", value, "0");
      m_bAutoTestEnable = atoi(value);

      AE_property_get("vendor.autotesttool.exp_effect_check", value, "0");
      m_bExpEffectCheckEnable = atoi(value);

      m_bAAODumpEnable = AE_property_get_int32("vendor.aao.dump.enable", 0);

      AE_property_get("vendor.debug.ae.rtv.enable", value, "0");
      m_i4DgbRtvEnable = atoi(value);
      if (m_i4DgbRtvEnable) {
        m_rtvId[0] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_1", E_RTV_AE_SHUTTER);
        m_rtvId[1] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_2", E_RTV_AE_ISO);
        m_rtvId[2] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_3", E_RTV_AE_LV);
        m_rtvId[3] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_4", E_RTV_AE_STATE);
        m_rtvId[4] = AE_property_get_int32("vendor.debug.ae.rtv.id_5",
                                           E_RTV_AE_SCENARIO_MODE);
        m_rtvId[5] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_6", E_RTV_AE_CWV);
        m_rtvId[6] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_7", E_RTV_AE_INDEXF);
        m_rtvId[7] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_8", E_RTV_AE_STABLE);
      }

      // AIS 2.0 RTV TAG
      AE_property_get("vendor.debug.ae.ais.rtv.enable", value, "0");
      m_i4AISDgbRtvEn = atoi(value);
      if (m_i4AISDgbRtvEn) {
        m_rtvId[0] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_1", E_RTV_AE_SHUTTER);
        m_rtvId[1] =
            AE_property_get_int32("vendor.debug.ae.rtv.id_2", E_RTV_AE_ISO);
        m_rtvId[2] = AE_property_get_int32("vendor.debug.ae.rtv.id_3",
                                           E_RTV_AE_AIS2_SHUTTER);
        m_rtvId[3] = AE_property_get_int32("vendor.debug.ae.rtv.id_4",
                                           E_RTV_AE_AIS2_ISO);
        m_rtvId[4] = AE_property_get_int32("vendor.debug.ae.rtv.id_5",
                                           E_RTV_AE_AIS2_MIP);
        m_rtvId[5] = AE_property_get_int32("vendor.debug.ae.rtv.id_6",
                                           E_RTV_AE_AIS2_FDMIP);
        m_rtvId[6] = AE_property_get_int32("vendor.debug.ae.rtv.id_7",
                                           E_RTV_AE_AIS2_GYROMIP);
        m_rtvId[7] = AE_property_get_int32("vendor.debug.ae.rtv.id_8",
                                           E_RTV_AE_AIS2_MEMIP);
        AE_LOG(AE_LOG_LV_1, "enable AIS 2.0 RTV TAG\n");
      }

      /* AI-Shutter */
      AE_property_get("vendor.debug.ae.aishutter.enable", value, "1");
      m_bAdbEnAiShutter = atoi(value);
      if (m_bAdbEnAiShutter) {
        setAiShutterEnable(MTRUE);
      } else {
        setAiShutterEnable(MFALSE);
      }
      AE_property_get("vendor.debug.ae.aishutter.me.dump", value, "0");
      m_bAiShutterMeDump = atoi(value);
      m_u1EnAisZsl =
          AE_property_get_int32("vendor.debug.ae.aishutter.zsl.en", 0);
      AE_LOG(AE_LOG_LV_1,
             "m_bAdbEnAiShutter: %d, m_bAiShutterMeDump: %d,"
             " m_u1EnAisZsl: %d\n",
             m_bAdbEnAiShutter, m_bAiShutterMeDump, m_u1EnAisZsl);
      break;
    case START_TIMING:
      m_u1AAIDebugEnable = AE_property_get_int32("vendor.debug.aai.enable", 0);

      if (AE_property_get_int32("vendor.sensor.device.dump.enable", 0)) {
        DumpDeviceInfoSetting(&m_rAeHwCfgCurrent, &m_rGainTbl);
        AE_LOG(AE_LOG_LV_1, "Deviceinfo dump\n");
      }
      break;
  }
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AeMgr::DumpDeviceInfoSetting(ae_device_info_unit* rDevicesInfo,
                                    ae_device_gain_tbl* rGainTbl) {
  AE_LOGD("[DumpDeviceInfoSetting]\n");

  char fileName[64];
  char str_dump[500];
  MUINT16 i = 0;

  if (snprintf(fileName, sizeof(fileName),
               "/data/vendor/seninfo/DeviceInfo_0x%04x.csv",
               m_i4SensorID) < 0) {
    AE_LOGD("snprintf error\n");
  }

  FILE* pFile = fopen(fileName, "w");
  if (!pFile) {
    AE_LOGE("fail to open file to save img: %s", fileName);
    return MFALSE;
  }

  if (snprintf(str_dump, sizeof(str_dump), "[Device Info V%d.0]\n",
               rDevicesInfo->version) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(str_dump, sizeof(str_dump),
               "u4LensFno,%d, //Input the Fno. For example the value 280 mean "
               "2.8. \n",
               rDevicesInfo->lens_fno_x100) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(
          str_dump, sizeof(str_dump),
          "SensorPartNum,0x%04x, //Input the sensor part num. For example the "
          "part num is S5K3H7MIPI\n",
          m_i4SensorID) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(
          str_dump, sizeof(str_dump),
          "u4MinGain,%d, //The value means the sensor minimize saturation gain "
          "value and it need to be calibration. The 1X gain is 1024.\n",
          rDevicesInfo->min_gain) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(
          str_dump, sizeof(str_dump),
          "u4MaxGain,%d, //The value means the sensor maximize gain value. "
          "The 1X gain is 1024.\n",
          rDevicesInfo->max_gain) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(
          str_dump, sizeof(str_dump),
          "u41xGainISO,%d, //The value is the ISO value when the gain is 1X. "
          "It should be calibration\n",
          rDevicesInfo->mini_iso) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(
          str_dump, sizeof(str_dump),
          "u4GainStepUnit,%d, //The value is the gain step of sensor. The "
          "value 1024 is the 1X. For example: the gain step is 1024 and the "
          "next step is 1040.\n",
          rDevicesInfo->gain_step_unit) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(
          str_dump, sizeof(str_dump),
          "u4ExpLineUnit_ns,%d, //The value is the line time (unit is ns). "
          "We can use the right column input the pixel numbers and clock data "
          "to calculate the value.\n",
          rDevicesInfo->exp_unit_ns) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(str_dump, sizeof(str_dump),
               "u4MaxFrameRate_x10,%d, //The value is the max frame rate in "
               "preview mode. The value 300 means 30fps.\n",
               rDevicesInfo->max_frame_x10) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
  if (snprintf(
          str_dump, sizeof(str_dump),
          "u4MinTime_us,%d, //The value is the min exposure time for this "
          "sensor mode (unit is us). For example: the value 168 means the min "
          "exposure time is 168us\n",
          rDevicesInfo->min_time_ns) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);

  if (snprintf(str_dump, sizeof(str_dump),
               "u4FocusLength,%d, // The 35mm value *100 \n",
               rDevicesInfo->focus_length_x100) < 0) {
    AE_LOGD("snprintf error\n");
  }
  if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
    AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);

  if (rGainTbl->cnt != 0) {
    if (snprintf(str_dump, sizeof(str_dump), "FixSensorGain,\n") < 0) {
      AE_LOGD("snprintf error\n");
    }
    if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
      AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
    if (snprintf(str_dump, sizeof(str_dump),
                 "%d,,// Total numbers.\n", rGainTbl->cnt) < 0) {
      AE_LOGD("snprintf error\n");
    }
    if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
      AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
    if (snprintf(str_dump, sizeof(str_dump),
                 "%d,,// Mini sensor Gain.\n", rGainTbl->table[0]) < 0) {
      AE_LOGD("snprintf error\n");
    }
    if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
      AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
    for (i = 1; i < rGainTbl->cnt; i++) {
      if (snprintf(str_dump, sizeof(str_dump), "%d\n", rGainTbl->table[i]) <
          0) {
        AE_LOGD("snprintf error\n");
      }
      if (fwrite(str_dump, strlen(str_dump), 1, pFile) != 1)
        AE_LOGD("[%s:%d] fwrite error\n", __FUNCTION__, __LINE__);
    }
  }
  if (fclose(pFile) < 0) {
    AE_LOGD("fclose error\n");
  }

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AeMgr::resetAEData(AE_CONTROL_TIMING_T ae_control_timing) {
  switch (ae_control_timing) {
    case INIT_TIMING:
      m_bAEOutputValid = MFALSE;
      m_bInitAE = MTRUE;
      m_bInitAEAlgo = MTRUE;
      m_bEnableAE = MTRUE;
      m_bRealISOSpeed = 0;
      m_i4EVCompIndex = 0;
      m_eAPEVcomp = 0;
      m_eAdbEVcompEnable = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.ae.ev_comp.enable", 0);

      // Clear FD Area
      memset(&m_eAEFDArea, 0, sizeof(ae_algo_pf_face));

      // ezoom info default
      m_eZoomWinInfo.u4XOffset = 0;
      m_eZoomWinInfo.u4YOffset = 0;
      m_eZoomWinInfo.u4XWidth = 2000;
      m_eZoomWinInfo.u4YHeight = 1000;

      // AI-Shutter
      memset(&m_rShutterTbl, 0, sizeof(ae_ext_exp_list_out));
      memset(&m_sAIShutterDB, 0, sizeof(AiShutter_db_group));

      AE_LOG(AE_LOG_LV_1,
             "SensorDev:%d SensorIdx:%d AE meter:%d CamMode:%d AEScene:%d "
             "ADB/EVcomp:%d/%d ISO:%d %d MinFps:%d MaxFps:%d\n",
             m_eSensorDev, m_i4SensorIdx, m_eAEMeterMode, m_eAECamMode,
             m_eAEScene, m_eAdbEVcompEnable, m_eAPEVcomp, m_u4AEISOSpeed,
             m_bRealISOSpeed, m_i4AEMinFps, m_i4AEMaxFps);
      break;
    case UNINIT_TIMING:
      break;
    case GET_INIT_SETTING_TIMING:
      m_u4AEISOSpeed = m_u4AEISOSpeedMode = 0;
      m_u8AEShutter = 0;
      m_bAEStable = MFALSE;
      m_bExtSetConverge = MFALSE;
      break;
    case START_TIMING:
      m_u4IndexTestCnt = 0;
      m_u4VerifyCase = 0;
      memset(&m_eAEMeterArea, 0, sizeof(AEMeteringArea_T));
      m_eAEMeterArea.u4Count = 1;
      // ezoom info to sensor TG size
      m_eZoomWinInfo.u4XOffset = 0;
      m_eZoomWinInfo.u4YOffset = 0;
      m_eZoomWinInfo.u4XWidth = m_i4TgWidth;
      m_eZoomWinInfo.u4YHeight = m_i4TgHeight;
      m_u4CWSY = 0;
      m_u4AEMgrStateCPU = AE_MGR_STATE_INIT;
      m_bSkipCalAE = MFALSE;
      m_i4MasterCamIdx = m_i4SensorIdx;
      m_i4MStreamHDRMode = 0;
      // dynamic allocate ae metering table
      if (m_ae_custom_metering_table_array == nullptr) {
        int kTableSize = m_u4AAOWidth * m_u4AAOHeight;
        m_ae_custom_metering_table_array = new int[kTableSize];
        if (!m_ae_custom_metering_table_array) {
          AE_LOGE("Failed to allocate memory for ae metering table");
        }
      }
      m_u4vHDRFlickerMode = 0;

      // AI-Shutter
      GETTIMESTAMP(m_u8AiShutterUniKey);
      m_u8AiShutterDumpCnt = 0;
      m_bSkipAiShutterCalc = MFALSE;
      m_u4AiShutterFlickerMode = 0;
      m_bFlickerEnabled = 0;
      memset(&m_sAiShutterGyroInfo, 0, sizeof(strAiShutterGyroInfo));
      memset(&m_sAiShutterMeInfo, 0, sizeof(strAiShutterMeInfo));
      memset(&m_sAiShutterComInfo, 0, sizeof(strAiShutterComInfo));
      memset(&m_sAiShutterFdInfo, 0, sizeof(strAiShutterFdInfo));
      memset(&m_sAiShutterOtInfo, 0, sizeof(strAiShutterOtInfo));
      memset(&m_sAiShutterCalOut, 0, sizeof(strAiShutterCalOut));

      /* skip AE Algo. calc. mechanism */
      memset(&m_rAESkipCalcMechanism, -1, sizeof(AE_SKIP_CALC_MECHANISM));
      m_bEnableTestPatternMode = NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.ae.TestPattern", 0);

      m_bInvalidDisplay = MFALSE;
      break;
    case STOP_TIMING:
      m_bAEStable = MFALSE;
      m_bAEOutputValid = MFALSE;
      m_u4UpdateAEInfoFrom = 0;
      m_eAEFDArea.fd_mag_num = 0;
      m_u4RequestNum = 0;
      m_i4AEMaxFps = 0;
      m_i4AEMinFps = 0;
      m_u4FullRatio = 1000;
      SetAETargetMode(AE_MODE_NORMAL);
      m_bShutterISOPriorityMode = m_bSuperNightShotMode = MFALSE;
      m_bEnSWBuffMode = MFALSE;
      m_i4SMSubSamples = 1;
      m_bCCTEnable = MFALSE;
      m_bIsPlatformSet = MFALSE;
      memset(&m_rAEMapKey, 0, sizeof(ae_param_map_key));
      memset(&m_i4CCM, 0, sizeof(m_i4CCM));
      if (m_ae_custom_metering_table_array != nullptr) {
        delete[] m_ae_custom_metering_table_array;
        m_ae_custom_metering_table_array = nullptr;
      }
      for (int32_t i = 0; i < ALGO_DBG_SUPPORT; i++) {
        if (m_pAlgoDebugData[i] != nullptr) {
          delete[] m_pAlgoDebugData[i];
          m_pAlgoDebugData[i] = nullptr;
        }
      }
      m_u4AlgoDbgIdx = 0;
      m_i4AlgoDebugSize = 0;
      m_i4AEDumpSize = 0;
      m_bEnableTestPatternMode = 0;
      // remove vhdr AE info
      m_AEPerFrameInfo.rAEUpdateInfo.ae_vhdr_reconfig_info.seam_tun_para =
             NULL;
      memset(&m_rAEInfo.seam_tun_para[0], 0, 64*sizeof(int32_t));
      AE_LOG(AE_LOG_LV_1, "[%s] clear seam_tun_para address\n", __FUNCTION__);

      // clear buffer info
      clearBufferInfo();
      break;
  }
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AeMgr::setAEMgrStateCPU(MUINT32 u4AEMgrStateCPU) {
  if (m_u4AEMgrStateCPU != u4AEMgrStateCPU) {
    AE_LOG(AE_LOG_LV_3, "m_u4AEMgrStateCPU:%d->%d\n", m_u4AEMgrStateCPU,
           u4AEMgrStateCPU);
    m_u4AEMgrStateCPU = u4AEMgrStateCPU;
  }
  return MFALSE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// IsAESync
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AeMgr::IsAESync(MVOID* input) {
  // from sync3A
  // 1. if exist sync mode, master must be sync mode
  // 2. if one frame fast switch (2 cam), both master & slave are align mode
  // 3. two cam, master is sync & slave is align won't happen
  if ((m_i4Sync2AMode == SYNC2A_MODE_SYNC ||
      (m_i4Sync2AMode == SYNC2A_MODE_ALIGN) &&
       m_i4SensorIdx != m_i4MasterCamIdx) {
    m_bIsAESync = MTRUE;
  } else {
    m_bIsAESync = MFALSE;
  }
  return m_bIsAESync;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// IsManualAE
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AeMgr::IsManualAE(MVOID* input) {
  if (m_eAEMode == LIB3A_AE_MODE_OFF && !m_bAdbAEPreviewUpdate) {
    m_bIsManualAE = MTRUE;
  } else {
    m_bIsManualAE = MFALSE;
  }
  return m_bIsManualAE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// handle Backup/Restore
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MVOID AeMgr::doBackupRestore(uint32_t doAE_option) {
  // execute priority restore -> backup
  if (doAE_option & RESTORE) {
    setAEMgrStateCPU(AE_MGR_STATE_DORESTOREAE);
    strncpy(current_doAE_type, "doRestoreAE\0", sizeof(current_doAE_type));
    m_bIsRestoreFrame = MTRUE;
    m_rAEResetIndexSetting.bNeedResetIndex = MTRUE;
    m_rAEResetIndexSetting.i4ResetEvIndex_x1000 =
                           m_rAEFlashBackupSetting.i4ResetEvIndex_x1000;
    m_rAEResetIndexSetting.i4ResetEvComp =
                           m_rAEFlashBackupSetting.i4ResetEvComp;
    AE_LOG(AE_LOG_LV_1, "restore EVcomp:%d EVIndex:%d\n",
    m_rAEResetIndexSetting.i4ResetEvComp,
    m_rAEResetIndexSetting.i4ResetEvIndex_x1000);
  }
  if (doAE_option & BACKUP) {
    m_rAEFlashBackupSetting.i4ResetEvIndex_x1000 = m_i4EvIndex_x1000;
    m_rAEFlashBackupSetting.i4ResetEvComp = m_eAlgoEVcomp;
    AE_LOG(AE_LOG_LV_1, "backup EVcomp:%d EVIndex:%d\n",
      m_rAEFlashBackupSetting.i4ResetEvComp,
      m_rAEFlashBackupSetting.i4ResetEvIndex_x1000);
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::doPvAE_v2(const MVOID* input) {
  const ae_calc_info* doPvAE_input =
      reinterpret_cast<const ae_calc_info*>(input);
  // m_pSttStatBuf = doPvAE_input->pAEStatBuf;
  // parse DOPVAE TYPE
  MBOOL doPvAE = MFALSE, doAFAE = MFALSE, doPreCapAE = MFALSE;

  switch (doPvAE_input->doAE_type) {
    case DOAFAE:
      doAFAE = MTRUE;
      if (!m_bIsDummyRequest)
        setAEMgrStateCPU(AE_MGR_STATE_DOAFAE);
      strncpy(current_doAE_type, "doAFAE\0", sizeof(current_doAE_type));
      break;
    case DOPRECAPAE:
      doPreCapAE = MTRUE;
      if (!m_bIsDummyRequest)
        setAEMgrStateCPU(AE_MGR_STATE_DOPRECAPAE);
      strncpy(current_doAE_type, "doPreCapAE\0", sizeof(current_doAE_type));
      break;
    case DOPVAE:
      doPvAE = MTRUE;
      // No need to change state with skip AE frame (dummy frame)
      if (!m_bIsDummyRequest)
        setAEMgrStateCPU(AE_MGR_STATE_DOPVAE);
      strncpy(current_doAE_type, "doPvAE\0", sizeof(current_doAE_type));
      break;
    default:
      AE_LOGW("warning: input wrong DOPVAE_TYPE, use DOPVAE as default\n");
      break;
  }

  AAA_TRACE_D("AeMgr_CalculateCPUAE");
  if (m_bEnableAE) {
    calculateCPUAE(!m_bIsDummyRequest);
  }
  AAA_TRACE_END_D;

  doBackupRestore(doPvAE_input->doAE_option);

  if (m_rAEResetIndexSetting.bNeedResetIndex) {
    // get reset index exposure setting from ext
    AE_FLOW_CPU_EXT_INFO_T rExtInput = {0};
    prepareExtExpInputInfo(&(rExtInput.mExtExpInData),
                           &m_rAEExtGroup.ExtInGroup,
                           m_rAEResetIndexSetting.i4ResetEvIndex_x1000,
                           m_i4AEMinFps);
    getSettingByExt(&m_rAEExtGroup, &m_rAESettingPreview);
  }

  // AE Setting control
  if (m_bIsManualAE) {
    m_eAEFlowState = AE_FLOW_STATE_MANUAL;
    if (!m_bIsDummyRequest)
      m_pAESettingCurrent = &m_rAESettingManual;
  } else {  // if (doPvAE || doPreCapAE || doAFAE)
    if (doPreCapAE) {
      m_eAEFlowState = AE_FLOW_STATE_PRECAP;
    } else {
      m_eAEFlowState = AE_FLOW_STATE_PREVIEW;
    }
    if (!m_bIsDummyRequest)
      m_pAESettingCurrent = &m_rAESettingPreview;
  }

  // AE Option control
  m_eAEFlowOption = AE_FLOW_OPTION_NONE;
  if (doPvAE_input->doAE_option & RESTORE) {
    m_eAEFlowOption |= AE_FLOW_OPTION_RESTORE;
  }
  if (doPvAE_input->doAE_option & BACKUP) {
    m_eAEFlowOption |= AE_FLOW_OPTION_BACKUP;
  }

  // update AE setting after doing AE sync if m_bIsAESync is enable
  if (!m_bIsAESync) {
    UpdateSensorISPParams(*m_pAESettingCurrent,
                          m_rAEResetIndexSetting.bNeedResetIndex);
  }
  // add log for user load
  AE_LOGI_IF(m_i4DgbLogI,
             "[%s():monitor] SensorDev:%d Mag:%d AvgY:%d AEStable:%d\n",
             current_doAE_type, m_eSensorDev,
             m_rBUF_INFO.last_stt_mag, m_u4RealAvgY,
             m_bAEStable);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::doCapAE(const MVOID* input) {
  const ae_calc_info* doCapAE_input =
      reinterpret_cast<const ae_calc_info*>(input);

  setAEMgrStateCPU(AE_MGR_STATE_DOCAPAE);
  strncpy(current_doAE_type, "doCapAE\0", sizeof(current_doAE_type));

  calculateCPUAE(MTRUE);

  AE_LOG(AE_LOG_LV_1, "doCapAE : capture feature:%s\n",
         current_capture_feature);

  doBackupRestore(doCapAE_input->doAE_option);

  if (!m_bIsAESync) {
    UpdateSensorISPParams(*m_pAESettingCurrent);
  }

  return S_AE_OK;
}

MVOID AeMgr::getSettingByExt(MVOID* ae_ext_input, MVOID* ae_ext_output) {
  AE_FLOW_CPU_EXT_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_EXT_GROUP_T*>(ae_ext_input);
  ae_algo_main_out_exp* pOutput =
      reinterpret_cast<ae_algo_main_out_exp*>(ae_ext_output);
  AE_ALGO_COMMON_GROUP *OutGroup = &(m_rAEExtGroup.ExtOutGroup);
  CLEAR_GROUP_INFO(OutGroup);
  PACK_INFO_IN_GROUP(OutGroup, *pOutput,
                     ae_ext_exp_trans_out, AE_EXT_EXP_TRANS_OUT);
  ae_algo_ext((MUINT32)AE_EXT_CTRL_GET_EXP_SETTING, m_i4SensorIdx,
              reinterpret_cast<void*>(&(pInput->ExtInGroup)),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<void*>(OutGroup),
              sizeof(AE_ALGO_COMMON_GROUP));
  AE_LOG(AE_LOG_LV_3, "[%s()] cnt(in/out):%d/%d\n", __FUNCTION__,
         pInput->ExtInGroup.count, OutGroup->count);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::prepareCapParams(
    ae_exposure_setting_table* captureParamsTableFromAeMgrAdapt) {
  MBOOL updateFromAdapt = MFALSE;
  char Tablelog[512] = "";
  ae_algo_main_out_exp CaptureSetting = {0};
  memset(&m_rAESettingCapture, 0, sizeof(ae_algo_main_out_exp));

  if (captureParamsTableFromAeMgrAdapt != NULL) {
    AE_LOG(AE_LOG_LV_1, "+ Update capture setting from adapt\n");
    updateFromAdapt = MTRUE;
    copyAlgoAEExptableInfo(&CaptureSetting.output_setting,
                           captureParamsTableFromAeMgrAdapt);
  } else {
    AE_LOG(AE_LOG_LV_1, "+ Update capture setting from algo_ext\n");
    AE_FLOW_CPU_EXT_INFO_T rExtInput = {0};
    MINT32 ExtInputEV = 0;
    if (m_rAEMapKey.db_feature ==
        NSIspTuning::EFeature_Capture_aishutter2)
      ExtInputEV = m_i4EvIndexOneShot_x1000 - (m_eAPEVcomp - m_eAlgoEVcomp);
    else if (m_bSuperNightShotMode)
      ExtInputEV = m_i4EvIndex_x1000 - (m_eAPEVcomp - m_eAlgoEVcomp);
    else
      ExtInputEV = m_i4EvIndexReal_x1000 - (m_eAPEVcomp - m_eAlgoEVcomp);

    prepareExtExpInputInfo(&(rExtInput.mExtExpInData),
                           &(m_rAEExtGroup.ExtInGroup),
                           ExtInputEV, 0);
    getSettingByExt(&m_rAEExtGroup, &CaptureSetting);
  }

  // when APAELock on and APEVcomp unchanged (except some conditions)
  // replace cap. setting from ext() with prev. setting
  if (m_bAPAELock == MTRUE && m_eAPEVcomp == m_eAlgoEVcomp &&
      !m_bValidExpNumChange) {
    memcpy(&CaptureSetting, &m_rAESettingPreview,
      sizeof(ae_algo_main_out_exp));
    getTableLog(&(m_rAESettingPreview.output_setting),
              sizeof(m_rAESettingPreview.output_setting),
              &(m_rAESettingPreview.output_calc),
              sizeof(m_rAESettingPreview.output_calc), Tablelog,
              sizeof(Tablelog));
    AE_LOG(AE_LOG_LV_1, "Capture while lock and APEV not changed, "
          "use preview setting as capture setting: %s\n", Tablelog);
  }
  #if defined(PLATFORM_ISP7S)
  if (CAPTURE_FEATURE_NEED_MSHOT_7S)
    ModifyCaptureTablebyHint(&CaptureSetting, updateFromAdapt);
  else
    memcpy(&m_rAESettingCapture, &CaptureSetting, sizeof(ae_algo_main_out_exp));
  #else
  ModifyCaptureTablebyHint(&CaptureSetting, updateFromAdapt);
  #endif

  if (m_bIsManualAE) {
    strncpy(current_capture_feature, "Manual\0",
            sizeof(current_capture_feature));
    m_eAEFlowState = AE_FLOW_STATE_MANUAL;
    if (!m_bIsDummyRequest)
      m_pAESettingCurrent = &m_rAESettingManual;
  } else {
    m_eAEFlowState = AE_FLOW_STATE_CAPTURE;
    if (!m_bIsDummyRequest)
      m_pAESettingCurrent = &m_rAESettingCapture;
  }

  // print the result setting of this function
  memset(Tablelog, 0, sizeof(Tablelog));
  getTableLog(&(m_pAESettingCurrent->output_setting),
              sizeof(m_pAESettingCurrent->output_setting),
              &(m_pAESettingCurrent->output_calc),
              sizeof(m_pAESettingCurrent->output_calc), Tablelog,
              sizeof(Tablelog));
  AE_LOG(AE_LOG_LV_1, "- Final capture setting: %s\n", Tablelog);
  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32 AeMgr::getAEInitExpoSetting(AEInitExpoSetting_T& a_rAEInitExpoSetting) {
  strncpy(current_doAE_type, "doAEinit\0", sizeof(current_doAE_type));
  AE_LOG(AE_LOG_LV_1, "+\n");

  resetAEData(GET_INIT_SETTING_TIMING);
  SetAETargetMode((eAETargetMODE)(a_rAEInitExpoSetting.u4AETargetMode),
                  a_rAEInitExpoSetting.i4ValidExpNum);
  setSensorMode((MINT32)(a_rAEInitExpoSetting.u4SensorMode), 0, 0);

  SetAlgoPlatform();
  // force update checkAEPline
  m_u4PlineMappingChangeBy |= AE_PLINE_CHANGE_BY_DBKEY |
                              AE_PLINE_CHANGE_BY_MANUAL;
  prepareCheckPline(MFALSE);

  if (((m_eSensorDev ==
        NSAeMgr::ESensorDev_Sub) /*|| (m_eSensorDev == ESensorDev_Main)*/) &&
      (m_bInitAE == MTRUE) &&
      ENABLE_LIGHT_CALC_INIT_INDEX) {  // EV index by light sensor
    if ((m_i4LightInfo > 0) && (m_i4LightInfo <= 180)) {
      transCustomLightSensorSetting(&m_i4EvIndex_x1000, m_i4LightInfo);
      AE_LOG(AE_LOG_LV_1,
             "Index change by light sensor:%d LightInfo:%d m_bInitAE:%d\n",
             m_i4EvIndex_x1000, m_i4LightInfo, m_bInitAE);
    }
    m_bInitAE = MFALSE;
  }

  getInitSettingCPUAE(&(m_rCPUCalOutput.mMainOutDataExp));
  checkADBCmdCtrl();
  if (m_bAdbAEPreviewUpdate || m_u4VerifyCase) {
    memcpy(&(m_rAESettingPreview), &(m_rADBAESetting),
           sizeof(ae_algo_main_out_exp));
  } else if (m_bAdbAECaptureUpdate || m_u4VerifyCase) {
    memcpy(&(m_rAESettingCapture), &(m_rADBAESetting),
           sizeof(ae_algo_main_out_exp));
  } else {
    memcpy(&(m_rAESettingPreview), &(m_rCPUCalOutput.mMainOutDataExp),
           sizeof(ae_algo_main_out_exp));
  }

  m_eAEFlowState = AE_FLOW_STATE_INIT;
  m_eAEFlowOption = AE_FLOW_OPTION_NONE;
  // workaround for init setting avoid long-exp, should replace the shutter
  // condition with specific customer apk/scenatio
  m_pAESettingCurrent =
      (m_bUsingManualSetting &&
       m_eAETargetMode == AE_MODE_NORMAL)
          ? &m_rAESettingManual
          : &m_rAESettingPreview;
  m_bUsingManualSetting = MFALSE;

  UpdateSensorISPParams(*m_pAESettingCurrent, MTRUE);

  AE_LOG(AE_LOG_LV_1,
         "- SensorDev:%d SensorMode:%d AETargetMode:%d "
         "ENABLE_LIGHT_CALC_INIT_INDEX:%d\n",
         m_eSensorDev, a_rAEInitExpoSetting.u4SensorMode,
         a_rAEInitExpoSetting.u4AETargetMode, ENABLE_LIGHT_CALC_INIT_INDEX);

  return S_AE_OK;
}

MVOID AeMgr::getTableLog(MVOID* ae_exposure_table,
                         MUINT32 exp_table_size,
                         MVOID* ae_calculation_table,
                         MUINT32 calc_table_size,
                         char* tablelogbuffer,
                         int tablelogsize,
                         MUINT32 cat_enable) {
  if (ae_exposure_table != NULL && ae_calculation_table != NULL) {
    memset(tablelogbuffer, 0, sizeof(tablelogsize));
    char tmpString[128] = {"\0"};

    if (exp_table_size == sizeof(ae_exp_setting_tbl) &&
        calc_table_size == sizeof(ae_calc_setting_tbl)) {
      auto* ae_exp_table =
          reinterpret_cast<ae_exp_setting_tbl*>(ae_exposure_table);
      auto* ae_calc_table =
          reinterpret_cast<ae_calc_setting_tbl*>(ae_calculation_table);
      if (cat_enable) {
        if (cat_enable == 1 && snprintf(tmpString, sizeof(tmpString),
                     "exp_cnt:%d calc_cnt:%d full_ratio:%d ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        } else if (cat_enable == 2 && snprintf(tmpString, sizeof(tmpString),
                     "stt_exp_cnt:%d stt_calc_cnt:%d stt_full_ratio:%d ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);
        char* exp_mode[] = {"_vvle", "_vle", "_lle", "_le",  "_ne",
                            "_me",   "_se",  "_sse", "_vse", "_vvse"};
        for (int i = AE_EXP_MODE_VVLE; i < AE_EXP_MODE_MAX; i++) {
          if (ae_exp_table->table[i].mode <= 0)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (cat_enable == 1 && snprintf(tmpString, sizeof(tmpString),
                       "exp%s:%llu afe%s:%d isp%s:%d iso%s:%d ",
                       exp_mode[i], ae_exp_table->table[i].exposure_ns,
                       exp_mode[i], ae_exp_table->table[i].afe_gain,
                       exp_mode[i], ae_exp_table->table[i].isp_gain,
                       exp_mode[i], ae_exp_table->table[i].iso) < 0) {
            AE_LOGE("snprintf error\n");
          } else if (cat_enable == 2 && snprintf(tmpString, sizeof(tmpString),
                      "stt_exp%s:%llu stt_afe%s:%d stt_isp%s:%d stt_iso%s:%d ",
                       exp_mode[i], ae_exp_table->table[i].exposure_ns,
                       exp_mode[i], ae_exp_table->table[i].afe_gain,
                       exp_mode[i], ae_exp_table->table[i].isp_gain,
                       exp_mode[i], ae_exp_table->table[i].iso) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }
      } else {
        if (snprintf(tmpString, sizeof(tmpString),
                     "cnt:%d/%d f_r:%d [E][m/ev/ns/line/afe/isp/iso] ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        // first always print NE for debug
        memset(tmpString, 0, sizeof(char) * 128);
        if (snprintf(tmpString, sizeof(tmpString),
                     "[%d][%d/%d/%lld/%d/%d/%d/%d] ", AE_EXP_MODE_NE,
                     ae_exp_table->table[AE_EXP_MODE_NE].mode,
                     ae_exp_table->table[AE_EXP_MODE_NE].ev,
                     ae_exp_table->table[AE_EXP_MODE_NE].exposure_ns,
                     ae_exp_table->table[AE_EXP_MODE_NE].exposure_line,
                     ae_exp_table->table[AE_EXP_MODE_NE].afe_gain,
                     ae_exp_table->table[AE_EXP_MODE_NE].isp_gain,
                     ae_exp_table->table[AE_EXP_MODE_NE].iso) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        for (int i = AE_EXP_MODE_VVLE; i < AE_EXP_MODE_MAX; i++) {
          if (ae_exp_table->table[i].mode <= 0 || i == AE_EXP_MODE_NE)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (snprintf(tmpString, sizeof(tmpString),
                       "[%d][%d/%d/%lld/%d/%d/%d/%d] ", i,
                       ae_exp_table->table[i].mode, ae_exp_table->table[i].ev,
                       ae_exp_table->table[i].exposure_ns,
                       ae_exp_table->table[i].exposure_line,
                       ae_exp_table->table[i].afe_gain,
                       ae_exp_table->table[i].isp_gain,
                       ae_exp_table->table[i].iso) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }

        if (snprintf(tmpString, sizeof(tmpString), "[E][m/r/dcg] ") < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        for (int i = AE_EXP_MODE_VVLE; i < AE_EXP_MODE_MAX; i++) {
          if (ae_calc_table->table[i].mode <= 0)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (snprintf(tmpString, sizeof(tmpString), "[%d][%d/%d/%d] ", i,
                       ae_calc_table->table[i].mode,
                       ae_calc_table->table[i].ratio,
                       ae_calc_table->table[i].dcg_gain) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }
      }
    } else if (exp_table_size == sizeof(ae_exposure_setting_table) &&
               calc_table_size == sizeof(ae_calculation_setting_table)) {
      auto* ae_exp_table =
          reinterpret_cast<ae_exposure_setting_table*>(ae_exposure_table);
      auto* ae_calc_table =
          reinterpret_cast<ae_calculation_setting_table*>(ae_calculation_table);
      if (cat_enable) {
        if (cat_enable == 1 && snprintf(tmpString, sizeof(tmpString),
                     "exp_cnt:%d calc_cnt:%d full_ratio:%d ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        } else if (cat_enable == 2 && snprintf(tmpString, sizeof(tmpString),
                     "stt_exp_cnt:%d stt_calc_cnt:%d stt_full_ratio:%d ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);
        char* exp_mode[] = {"_vvle", "_vle", "_lle", "_le",  "_ne",
                            "_me",   "_se",  "_sse", "_vse", "_vvse"};
        for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
          if (ae_exp_table->table[i].mode <= 0)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (cat_enable == 1 && snprintf(tmpString, sizeof(tmpString),
                       "exp%s:%llu afe%s:%d isp%s:%d iso%s:%d ",
                       exp_mode[i], ae_exp_table->table[i].exposure_ns,
                       exp_mode[i], ae_exp_table->table[i].afe_gain,
                       exp_mode[i], ae_exp_table->table[i].isp_gain,
                       exp_mode[i], ae_exp_table->table[i].iso) < 0) {
            AE_LOGE("snprintf error\n");
          } else if (cat_enable == 2 && snprintf(tmpString, sizeof(tmpString),
                      "stt_exp%s:%llu stt_afe%s:%d stt_isp%s:%d stt_iso%s:%d ",
                       exp_mode[i], ae_exp_table->table[i].exposure_ns,
                       exp_mode[i], ae_exp_table->table[i].afe_gain,
                       exp_mode[i], ae_exp_table->table[i].isp_gain,
                       exp_mode[i], ae_exp_table->table[i].iso) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }
      } else {
        if (snprintf(tmpString, sizeof(tmpString),
                     "cnt:%d/%d f_r:%d [E][m/ev/ns/line/afe/isp/iso/ra] ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        // first always print NE for debug
        memset(tmpString, 0, sizeof(char) * 128);
        if (snprintf(tmpString, sizeof(tmpString),
                     "[%d][%d/%d/%lld/%lld/%d/%d/%d/%d] ", AE_EXP_MODE_NE_T,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].mode,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].ev,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].exposure_ns,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].exposure_line,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].afe_gain,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].isp_gain,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].iso,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].gainRA_x100) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
          if (ae_exp_table->table[i].mode <= 0 || i == AE_EXP_MODE_NE_T)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (snprintf(tmpString, sizeof(tmpString),
                       "[%d][%d/%d/%lld/%lld/%d/%d/%d/%d] ", i,
                       ae_exp_table->table[i].mode, ae_exp_table->table[i].ev,
                       ae_exp_table->table[i].exposure_ns,
                       ae_exp_table->table[i].exposure_line,
                       ae_exp_table->table[i].afe_gain,
                       ae_exp_table->table[i].isp_gain,
                       ae_exp_table->table[i].iso,
                       ae_exp_table->table[i].gainRA_x100) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }

        if (snprintf(tmpString, sizeof(tmpString), "[E][m/r/dcg] ") < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
          if (ae_calc_table->table[i].mode <= 0)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (snprintf(tmpString, sizeof(tmpString), "[%d][%d/%d/%d] ", i,
                       ae_calc_table->table[i].mode,
                       ae_calc_table->table[i].ratio,
                       ae_calc_table->table[i].dcg_gain) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }
      }
    } else {  // error size
      AE_LOGE("exp_table_size or calc_table_size size error\n");
    }
  } else {
    AE_LOGE("ae_exp_table or ae_calc_table is NULL\n");
    return;
  }
}

MVOID AeMgr::getTableLog(const ae_exposure_setting_table* ae_exp_table,
                         MUINT32 exp_table_size,
                         const ae_calculation_setting_table* ae_calc_table,
                         MUINT32 calc_table_size,
                         char* tablelogbuffer,
                         int tablelogsize,
                         MUINT32 cat_enable) {
  if (ae_exp_table != NULL && ae_calc_table != NULL) {
    memset(tablelogbuffer, 0, sizeof(tablelogsize));
    char tmpString[128] = {"\0"};

    if (exp_table_size == sizeof(ae_exposure_setting_table) &&
        calc_table_size == sizeof(ae_calculation_setting_table)) {
      if (cat_enable) {
        if (cat_enable == 1 && snprintf(tmpString, sizeof(tmpString),
                     "exp_cnt:%d calc_cnt:%d full_ratio:%d ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        } else if (cat_enable == 2 && snprintf(tmpString, sizeof(tmpString),
                     "stt_exp_cnt:%d stt_calc_cnt:%d stt_full_ratio:%d ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);
        char* exp_mode[] = {"_vvle", "_vle", "_lle", "_le",  "_ne",
                            "_me",   "_se",  "_sse", "_vse", "_vvse"};
        for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
          if (ae_exp_table->table[i].mode <= 0)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (cat_enable == 1 && snprintf(tmpString, sizeof(tmpString),
                       "exp%s:%llu afe%s:%d isp%s:%d iso%s:%d ",
                       exp_mode[i], ae_exp_table->table[i].exposure_ns,
                       exp_mode[i], ae_exp_table->table[i].afe_gain,
                       exp_mode[i], ae_exp_table->table[i].isp_gain,
                       exp_mode[i], ae_exp_table->table[i].iso) < 0) {
            AE_LOGE("snprintf error\n");
          } else if (cat_enable == 2 && snprintf(tmpString, sizeof(tmpString),
                      "stt_exp%s:%llu stt_afe%s:%d stt_isp%s:%d stt_iso%s:%d ",
                       exp_mode[i], ae_exp_table->table[i].exposure_ns,
                       exp_mode[i], ae_exp_table->table[i].afe_gain,
                       exp_mode[i], ae_exp_table->table[i].isp_gain,
                       exp_mode[i], ae_exp_table->table[i].iso) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }
      } else {
        if (snprintf(tmpString, sizeof(tmpString),
                     "cnt:%d/%d f_r:%d [E][m/ev/ns/line/afe/isp/iso/ra] ",
                     ae_exp_table->cnt, ae_calc_table->cnt,
                     ae_calc_table->full_ratio) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        // first always print NE for debug
        memset(tmpString, 0, sizeof(char) * 128);
        if (snprintf(tmpString, sizeof(tmpString),
                     "[%d][%d/%d/%lld/%lld/%d/%d/%d/%d] ", AE_EXP_MODE_NE_T,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].mode,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].ev,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].exposure_ns,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].exposure_line,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].afe_gain,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].isp_gain,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].iso,
                     ae_exp_table->table[AE_EXP_MODE_NE_T].gainRA_x100) < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
          if (ae_exp_table->table[i].mode <= 0 || i == AE_EXP_MODE_NE_T)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (snprintf(tmpString, sizeof(tmpString),
                       "[%d][%d/%d/%lld/%lld/%d/%d/%d/%d] ", i,
                       ae_exp_table->table[i].mode, ae_exp_table->table[i].ev,
                       ae_exp_table->table[i].exposure_ns,
                       ae_exp_table->table[i].exposure_line,
                       ae_exp_table->table[i].afe_gain,
                       ae_exp_table->table[i].isp_gain,
                       ae_exp_table->table[i].iso,
                       ae_exp_table->table[i].gainRA_x100) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }

        if (snprintf(tmpString, sizeof(tmpString), "[E][m/r/dcg] ") < 0) {
          AE_LOGE("snprintf error\n");
        }
        strncat(tablelogbuffer, tmpString,
                tablelogsize - strlen(tablelogbuffer) - 1);

        for (int i = AE_EXP_MODE_VVLE_T; i < AE_EXP_MODE_MAX_T; i++) {
          if (ae_calc_table->table[i].mode <= 0)
            continue;
          memset(tmpString, 0, sizeof(char) * 128);
          if (snprintf(tmpString, sizeof(tmpString), "[%d][%d/%d/%d] ", i,
                       ae_calc_table->table[i].mode,
                       ae_calc_table->table[i].ratio,
                       ae_calc_table->table[i].dcg_gain) < 0) {
            AE_LOGE("snprintf error\n");
          }
          strncat(tablelogbuffer, tmpString,
                  tablelogsize - strlen(tablelogbuffer) - 1);
        }
      }
    } else {  // error size
      AE_LOGE("exp_table_size or calc_table_size size error\n");
    }
  } else {
    AE_LOGE("ae_exp_table or ae_calc_table is NULL\n");
    return;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MUINT32 AeMgr::getsensorDevID(NSAeMgr::ESensorDev_T eSensorDev) {
  return m_i4SensorID;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AeMgr::ModifyCaptureTablebyHint(ae_algo_main_out_exp* CapSetting,
                                        bool UpdateFromHAL) {
  // ae_algo_main_out_exp MshotCapSetting = {0};
  // determine m_rAESettingMShot
  if (m_u4AEMgrStateCPU != AE_MGR_STATE_DOCAPAE ||
      m_eAPEVcomp != m_eAlgoEVcomp) {
    // first doCapAE or ev comp change (HDR capture)
    memset(&m_rAESettingMShot, 0, sizeof(ae_algo_main_out_exp));
    if (UpdateFromHAL) {
      AE_LOG(AE_LOG_LV_1, "Modify MShot setting from adapt\n");
      strncpy(current_capture_feature, "Flash\0",
              sizeof(current_capture_feature));
      memcpy(&m_rAESettingMShot, CapSetting, sizeof(ae_algo_main_out_exp));
    } else {
      AE_LOG(AE_LOG_LV_1, "Modify MShot setting by db_feature\n");
      switch (m_rAEMapKey.db_feature) {
        #if defined(PLATFORM_ISP7S)
        case NSIspTuning::EFeature_Capture_aihdr_se:
        case NSIspTuning::EFeature_Capture_aimotion_unblur_hdr:
        case NSIspTuning::EFeature_Capture_aimotion_unblur_ldr:
        case NSIspTuning::EFeature_Capture_aimotion_unblur_hdr_aifr:
        case NSIspTuning::EFeature_Capture_aimotion_unblur_ldr_aifr:
        #elif defined(PLATFORM_ISP71)
        case NSIspTuning::EFeature_Capture_aihdr_single_nr:
        #endif
        case NSIspTuning::EFeature_Capture_aishutter2: {
          strncpy(current_capture_feature, "AI HDR\0",
                  sizeof(current_capture_feature));
          AE_FLOW_CPU_EXT_INFO_T rExtInput = {0};
          AE_ALGO_COMMON_GROUP *MshotInGroup =
            &(m_rAEExtMshotGroup.MshotInGroup);
          prepareExtMshotInputInfo(CapSetting, &(rExtInput.mExtMshotInData),
                                   MshotInGroup);

          AE_ALGO_COMMON_GROUP *MshotOutGroup =
            &(m_rAEExtMshotGroup.MshotOutGroup);
          CLEAR_GROUP_INFO(MshotOutGroup);
          PACK_INFO_IN_GROUP(MshotOutGroup, m_rAESettingMShot,
                             ae_ext_mshot_trans_out, AE_EXT_MSHOT_TRANS_OUT);

          ae_algo_ext((MUINT32)AE_EXT_CTRL_GET_MSHOT_SETTING, m_i4SensorIdx,
                      reinterpret_cast<void*>(MshotInGroup),
                      sizeof(AE_ALGO_COMMON_GROUP),
                      reinterpret_cast<void*>(MshotOutGroup),
                      sizeof(AE_ALGO_COMMON_GROUP));
          #if defined(PLATFORM_ISP7S)
          if (m_rAEMapKey.db_feature ==
                       NSIspTuning::EFeature_Capture_aimotion_unblur_hdr ||
              m_rAEMapKey.db_feature ==
                       NSIspTuning::EFeature_Capture_aimotion_unblur_ldr ||
              m_rAEMapKey.db_feature ==
                       NSIspTuning::EFeature_Capture_aimotion_unblur_hdr_aifr ||
              m_rAEMapKey.db_feature ==
                       NSIspTuning::EFeature_Capture_aimotion_unblur_ldr_aifr) {
            strncpy(current_capture_feature, "AI shutter(AIMUB)\0",
                                         sizeof(current_capture_feature));
            /* AI-Shutter: get exp setting according to NE */
            if (m_bEnAiShutter && !m_bSkipAiShutterCalc) {
              getAiShutterExpoSetting(
                m_rAESettingMShot.output_setting.table[AE_EXP_MODE_NE],
                &(m_rAESettingMShot.output_setting.table[AE_EXP_MODE_NE]));
            }
          }
          #endif
          if (m_rAEMapKey.db_feature ==
                       NSIspTuning::EFeature_Capture_aishutter2) {
            strncpy(current_capture_feature, "AI shutter 2\0",
                                        sizeof(current_capture_feature));
            /* AI-Shutter: get exp setting according to SE */
            if (m_bEnAiShutter && !m_bSkipAiShutterCalc) {
                getAiShutterExpoSetting(
                  m_rAESettingMShot.output_setting.table[AE_EXP_MODE_SE],
                  &(m_rAESettingMShot.output_setting.table[AE_EXP_MODE_SSE]));
            }
            // workaround for dummy frame exposure setting
            m_rAESettingMShot.output_setting.cnt++;
            m_rAESettingMShot.output_setting.table[AE_EXP_MODE_VVSE].mode = 1;
            m_rAESettingMShot.output_setting.table[AE_EXP_MODE_VVSE]
                .exposure_ns = m_rAeHwCfgCurrent.min_time_ns;
            m_rAESettingMShot.output_setting.table[AE_EXP_MODE_VVSE].afe_gain =
                1024;
            m_rAESettingMShot.output_setting.table[AE_EXP_MODE_VVSE].isp_gain =
                4096;
            m_rAESettingMShot.output_setting.table[AE_EXP_MODE_VVSE].iso =
                m_rAESettingMShot.output_setting.table[AE_EXP_MODE_NE].iso_base;
            m_rAESettingMShot.output_setting.table[AE_EXP_MODE_VVSE].iso_base =
                m_rAESettingMShot.output_setting.table[AE_EXP_MODE_NE].iso_base;
          }
          break;
        }
        case NSIspTuning::EFeature_Capture_aishutter1: {
          strncpy(current_capture_feature, "AI shutter 1\0",
                  sizeof(current_capture_feature));
          if (m_sAiShutterCalOut.bExistMotion) {
            memcpy(&m_rAESettingMShot.output_setting.table[AE_EXP_MODE_NE],
                   &(m_sAiShutterCalOut.sExpoSetting),
                   sizeof(ae_exp_setting));
          } else {
            memcpy(&m_rAESettingMShot.output_setting.table[AE_EXP_MODE_NE],
                   &(CapSetting->output_setting.table[AE_EXP_MODE_NE]),
                   sizeof(ae_exp_setting));
          }
          m_rAESettingMShot.output_setting.cnt++;
          break;
        }
        default:
          if (m_eAPEVcomp != m_eAlgoEVcomp) {
            strncpy(current_capture_feature, "HDR\0",
                    sizeof(current_capture_feature));
          } else {
            strncpy(current_capture_feature, "Normal\0",
                    sizeof(current_capture_feature));
          }
          memcpy(&m_rAESettingMShot, CapSetting, sizeof(ae_algo_main_out_exp));
          break;
      }
    }
  }
  if (m_i4ExposureMode.size() > 1) {  // >1: multi-exposure capture
    for (int i = 0; i < m_i4ExposureMode.size(); i++) {
      if (m_i4ExposureMode[i] < 0) {
        AE_LOG(AE_LOG_LV_1, "ERROR: unknown AE_EXP_MODE:%d",
               m_i4ExposureMode[i]);
      } else {
        m_rAESettingCapture.output_setting.cnt++;
        uint32_t AEExpEnum = (uint32_t) m_i4ExposureMode[i];
        memcpy(&(m_rAESettingCapture.output_setting.table[AEExpEnum]),
               &(m_rAESettingMShot.output_setting.table[AEExpEnum]),
               sizeof(ae_exp_setting));
        AE_LOG(
          AE_LOG_LV_1,
          "UpdateFromHAL:%d Multi-level no:%d AEExpEnum:%d preview "
          "setting:%lu/%d/%d/%d -> capture "
          "setting:%lu/%d/%d/%d Cnt:%d db_feature:0x%08x\n",
          UpdateFromHAL, i, AEExpEnum,
          m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
          .exposure_ns / 1000,
          m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
          .afe_gain,
          m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
          .isp_gain,
          m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
          .iso,
          m_rAESettingCapture.output_setting.table[AEExpEnum]
          .exposure_ns / 1000,
          m_rAESettingCapture.output_setting.table[AEExpEnum].afe_gain,
          m_rAESettingCapture.output_setting.table[AEExpEnum].isp_gain,
          m_rAESettingCapture.output_setting.table[AEExpEnum].iso,
          m_rAESettingCapture.output_setting.cnt, m_rAEMapKey.db_feature);
      }
    }
  } else if (m_i4ExposureMode.size() <= 1) {  // =1: single-exposure capture
    m_rAESettingCapture.output_setting.cnt++;
    if (!m_i4ExposureMode.empty()) {
      memcpy(&m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE],
             &(m_rAESettingMShot.output_setting.table[m_i4ExposureMode[0]]),
             sizeof(ae_exp_setting));
    } else {  // no exp level control
      memcpy(&m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE],
             &m_rAESettingMShot.output_setting.table[AE_EXP_MODE_NE],
             sizeof(ae_exp_setting));
    }
    AE_LOG(
        AE_LOG_LV_1,
        "UpdateFromHAL:%d single AEExpEnum:%d preview setting:%lu/%d/%d/%d -> "
        "capture "
        "setting:%lu/%d/%d/%d Cnt:%d db_feature:0x%08x\n",
        UpdateFromHAL, m_i4ExposureMode[0],
        m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
            .exposure_ns / 1000,
        m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
            .afe_gain,
        m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
            .isp_gain,
        m_rCPUCalOutput.mMainOutDataExp.output_setting.table[AE_EXP_MODE_NE]
            .iso,
        m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].exposure_ns /
            1000,
        m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].afe_gain,
        m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].isp_gain,
        m_rAESettingCapture.output_setting.table[AE_EXP_MODE_NE].iso,
        m_rAESettingCapture.output_setting.cnt, m_rAEMapKey.db_feature);
  }

  return S_AE_OK;
}
