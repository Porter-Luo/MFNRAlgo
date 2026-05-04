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
*     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND
AGREES
*     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
*     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
*     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
*     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
*     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY
WARRANTY
*     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
*     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
*     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK
SHALL ALSO
*     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
*     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
*
*     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
*     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S
OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY
SOFTWARE LICENSE
*     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
*
*     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
*     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
************************************************************************************************/
#define LOG_TAG "awb_mgr_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <camera_custom_awb_nvram.h>

#include <awb_custom_types.h>
#include <awb_error_code.h>
#include <awb_feature.h>

// awb stat
#include <awb_stat_param.h>
#include <stdlib.h>
#include <aaa_trace.h>
#include <awb_mgr.h>
#include <ae_param.h>  // for m_AAOStride AE Config

// DUALZOOM_WIDE_STANDY_EN
#include <camera_custom_dualzoom.h>
// FD info
#include <faces.h>
// ELightSourceId
#include <mtkcam-interfaces/utils/exif/IBaseCamExif.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <array>
#include <memory>
#include <algorithm>

#include "mtkcam-interfaces/utils/std/StlUtils.h"
// sync mode
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h"
// DB Path
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

#define MWBMAX 9000
#define MWBMIN 2000

#define FILE_NAME_SIZE 64

#define SCALEUNIT 512

#define MAX_AWB_FD_COUNT 15  // refer to face.h

#define GA_FPS 15
#define CACHE_FPS 5

#define SENSOR_IDX_MAX (20)

#define ENABLE_FACE_AWB 1
#define CUST_ENABLE_FACE_AWB() ENABLE_FACE_AWB

template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

typedef enum {
  AWB_LOG_LV0 = 1,
  AWB_LOG_LV1 = 2,
  AWB_LOG_LV2 = 4,
} AWB_LOG_LEVEL;

CAM_ULOG_DECLARE_MODULE_ID(MOD_AWB_BASIC);
#define AWB_LOGD(fmt, arg...) CAM_ULOGMD(fmt, ##arg)
#define AWB_LOGE(fmt, arg...) CAM_ULOGME(fmt, ##arg)
#define AWB_LOGI(fmt, arg...) CAM_ULOGMI(fmt, ##arg)


#define AWB_LOG(fmt, arg...)                                          \
  do {                                                                \
      AWB_LOGD(fmt, ##arg);                                           \
  } while (0)

#define AWB_LOG_LV(level, ...)                                        \
  do {                                                                \
    if (level & m_i4LogLevel) {                                       \
      if (1 == m_i4LogType) {                                         \
        AWB_LOGI(__VA_ARGS__);                                        \
      } else {                                                        \
        AWB_LOGD(__VA_ARGS__);                                        \
      }                                                               \
    }                                                                 \
  } while (0)

#define AWB_LOG_IF(cond, ...)                                         \
  do {                                                                \
    if (cond) {                                                       \
      if (1 == m_i4LogType) {                                         \
        AWB_LOGI(__VA_ARGS__);                                        \
      } else {                                                        \
        AWB_LOGD(__VA_ARGS__);                                        \
      }                                                               \
    }                                                                 \
  } while (0)

MINT32 LastCCT = 0;

static int awb_algo(int cond, const char* format, ...);
static int awb_algo_err(const char* format, ...);
static int awb_algo_info(int cond, const char* format, ...);
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define MY_INST_AWB_MGR INST_T<AwbMgr>
static std::array<MY_INST_AWB_MGR, SENSOR_IDX_MAX> gMultitonAwbMgr;

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AwbMgr* AwbMgr::GetInstance(MINT32 const i4SensorIndex) {
  MINT32 sensorIdx = 0;
  if (i4SensorIndex >= SENSOR_IDX_MAX || i4SensorIndex < 0) {
    AWB_LOG("[%s] Unsupport sensor Index: %d\n", __FUNCTION__, i4SensorIndex);
    sensorIdx = 0;
  } else {
    sensorIdx = i4SensorIndex;
  }

  MY_INST_AWB_MGR& rSingleton = gMultitonAwbMgr[sensorIdx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AwbMgr>(sensorIdx);
  });

  return rSingleton.instance.get();
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AwbMgr::AwbMgr(MINT32 const i4SensorIndex)
    : m_eAWBMode(LIB3A_AWB_MODE_AUTO),
      m_i4StrobeMode(AWB_STROBE_MODE_OFF),
      m_i4AWBNvramIdx(0),
      m_i4StrobeNvramIdx(0),
      m_i4FlashCaliNvramIdx(0),
      m_i4CalcStatus(AWB_CALCULATE_DONE),
      m_bEnableAWB(MFALSE),
      m_bAWBLock(MFALSE),
      m_bAdbAWBLock(MFALSE),
      m_bOneShotAWB(MFALSE),
      m_bAWBModeChanged(MFALSE),
      m_bStrobeModeChanged(MFALSE),
      m_bAWBNvramIdxChanged(MFALSE),
      m_bAWBConfigDone(MFALSE),
      m_u4SensorDev(0),
      m_u4SensorMode(0),  // 0 = ESensorMode_Preview
      m_i4SensorIdx(i4SensorIndex),
      m_bInitState(MFALSE),
      m_bSkipOneFrame(0),
      m_bAWBCalibrationBypassed(MFALSE),
      m_pNVRAM_3A(NULL),
      m_flashAwbWeight(0),
      m_flashDuty(0),
      m_flashStep(0),
      m_rAWBWindowConfig(),
      m_eColorCorrectionMode(MTK_COLOR_CORRECTION_MODE_FAST),
      m_eToneMapMode(MTK_TONEMAP_MODE_FAST),
      m_i4BinW(0),
      m_i4BinH(0),
      mAaoW(0),
      mAaoH(0),
      m_i4QbinRatio(0),
      mIsMono(0),
      m_bAEstable(MFALSE),
      m_awb_state(MTK_CONTROL_AWB_STATE_INACTIVE),
      m_bAlgoInitDone(MFALSE),
      mGainSetNum(0),
      m_i4DgbLog(0),
      m_i4LogLevel(0),
      m_i4LogType(0),
      m_bFDenable(MFALSE),
      m_bFDready(MFALSE),
      m_bFaceAWBAreaChage(MFALSE),
      m_bFlashAwb(MFALSE),
      m_bAlgoInit(MFALSE),
      mIsMwbCctChanged(0),
      mMWBColorTemperature(0),
      m_bIsTorch(MFALSE),
      m_bIsMainFlashOn(MFALSE),
      m_bIsUseLastGain(1),
      m_AAOStride(0),
      SkipFlashFrameCnt(0),
      FDFrameCnt(0),
      m_bIsFD(MFALSE),
      bIsStartFDCnt(MFALSE),
      m_eAETargetMode(AE_MODE_NORMAL),
      m_i4ValidExpNum(0),
      m_i4MaxFPS(30000),
      m_i4SMSubsamples(1),
      m_bWarmStartEnable(MTRUE),
      m_eSpeedLevel(MTK_AWB_SPEED_CTRL_OFF),
      m_bPostgainLock(MFALSE),
      m_i4DgbRtvEnable(0),
      m_i4RtvGroupId(0),
      m_i4MagicNum(0),
      m_i4sttNum(0),
      m_bDumpAAOenable(0),
      m_scene_lv(50),
      m_i4DbgCatEnable(0),
      m_setMWBCCT(0),
      // AIAWB
      m_adbAISADisable(0),
      m_adbAIMADisable(0),
      m_adbAIFSDisable(0),
      // m_bAISAchanged(0),
      // m_bAIGAchanged(0),
      m_i4AISARuntimeEnable(0),
      m_i4AIMARuntimeEnable(0),
      m_i4AIFSRuntimeEnable(0),
      m_bAIAWBenable(MTKCAM_AIAWB_SUPPORT),
      m_i4ManualAIAWB(0),
      m_i4RealFPS(30000),
      m_i4GA_model(0),
      m_i4GA_init(0),
      m_i4GA_status(eAIGA_INIT_START),
      m_i4queueLen(1),
      m_i4AovEnable(0),
      m_i4MasterIdx(0),
      m_i4DumpGaOutEnable(0),
      m_i4GA_bufIndex(0),
      m_pAimember(NULL),
      m_i4AWBDBParamID(0),
      m_i4FeatureDBParamID(0),
      m_bNeedUpdateParam(MTRUE),
      m_i4HDRWB_method(0),
      m_i4MultiExp_Stat_en(0),
      m_i4tg_size_w(0),
      m_i4tg_size_h(0),
      m_i4setDefaultPregain(0),
      m_i4ManualProcCycleEn(0),
      m_i4ManualProcCycleNum(2),
      m_eExpMode(EXP_MODE_NE),
      m_i4DoMultiWB(0),
      m_i4AIshutter(0),
      m_paaho(NULL),
      m_i4flash_oneshot(0),
      m_db_path(NULL),
      m_i4ReadFeatureDbRes(0) {
  m_bEnableAWB = MTRUE;

  // Initailize
  mBackupGain = {512, 512, 512};
  m_rColorCorrectionGain = {512, 512, 512};
  mGoldenGain1 = {512, 512, 512};
  mGoldenGain2 = {512, 512, 512};
  mGoldenGain3 = {512, 512, 512};
  mUnitGain1 = {512, 512, 512};
  mUnitGain2 = {512, 512, 512};
  mUnitGain3 = {512, 512, 512};
  m_Postgain = {512, 512, 512};
  mPostGain2_hi = {512, 512, 512};
  mPostGain2_med = {512, 512, 512};
  mPostGain2_low = {512, 512, 512};

  memset(m_algoVer, 0, sizeof(m_algoVer));
  memset(&m_rAWBInitInput, 0, sizeof(m_rAWBInitInput));
  memset(&m_algo_rAWBOutput, 0, sizeof(m_algo_rAWBOutput));
  memset(&m_BackupDebugInfo, 0, sizeof(m_BackupDebugInfo));
  memset(&m_statParam, 0, sizeof(m_statParam));
  m_rAWBRAWPreGain1 = {512, 512, 512};
  m_rAWBRAWPreGain1M = {512, 512, 512};
  m_rAWBRAWPreGain1L = {512, 512, 512};

  int32_t ccm_default[9] = {0x200, 0, 0, 0, 0x200, 0, 0, 0, 0x200};

  memset(&m_rAWBOutput, 0, sizeof(m_rAWBOutput));
  m_rAWBOutput.rPreviewAWBGain = {512, 512, 512};
  m_rAWBOutput.rPreviewStrobeAWBGain = {512, 512, 512};
  m_rAWBOutput.rPreviewFullWBGain = {512, 512, 512};
  m_rAWBOutput.rCaptureAWBGain = {512, 512, 512};
  m_rAWBOutput.rCaptureFullWBGain = {512, 512, 512};
  m_rAWBOutput.rPreviewRAWPreGain2 = {512, 512, 512};
  m_rAWBOutput.rPreviewStrobeRAWPreGain2 = {512, 512, 512};

  for (int32_t i = 0; i < AWB_CAL_LIGHT_SRC_NUM; i++) {
    m_rAWBOutput.rAWBInfo.rLightAWBGain[i] = {512, 512, 512};
  }
  m_rAWBOutput.rAWBInfo.rAlgGain = {512, 512, 512};
  m_rAWBOutput.rAWBInfo.rCurrentAWBGain = {512, 512, 512};
  m_rAWBOutput.rAWBInfo.rCurrentFullAWBGain = {512, 512, 512};
  m_rAWBOutput.rAWBInfo.rPregain1 = {512, 512, 512};
  memcpy(&m_rAWBOutput.rAWBInfo.rCscCCM, &ccm_default,
         sizeof(m_rAWBOutput.rAWBInfo.rCscCCM));
  m_rAWBOutput.rAWBInfo.rAwbGainPref = {512, 512, 512};
  m_rAWBOutput.rAWBInfo.rAwbGainNoPref = {512, 512, 512};
  m_rAWBOutput.rAWBInfo.rRPG = {512, 512, 512};
  m_rAWBOutput.rAWBInfo.rPGN = {512, 512, 512};
  memcpy(&m_rAWBOutput.rAWBInfo.rCustCCM, &ccm_default,
         sizeof(m_rAWBOutput.rAWBInfo.rCustCCM));

  memset(&m_eAWBFDArea, 0, sizeof(awb_fd_info_t));
  memset(&m_eZoomWinInfo, 0, sizeof(awb_zoom_window_t));
  memset(&m_AWBStatInfo, 0, sizeof(awb_stat_info_t));

  memset(&m_ISP_AWBInfo, 0, sizeof(awb_isp_info_t));
  m_ISP_AWBInfo.awbgain_nopref = {512, 512, 512};
  m_ISP_AWBInfo.current_awbgain = {512, 512, 512};
  m_ISP_AWBInfo.pregain1 = {512, 512, 512};
  memcpy(&m_ISP_AWBInfo.csc_ccm, &ccm_default, sizeof(m_ISP_AWBInfo.csc_ccm));
  m_ISP_AWBInfo.rpg = {512, 512, 512};
  m_ISP_AWBInfo.pgn = {512, 512, 512};
  // int32_t ggm_table[192];

  awb_asd_info.awb_rgain_x128 = awb_asd_info.awb_bgain_x128 =
      awb_asd_info.awb_rgain_d65_x128 = awb_asd_info.awb_bgain_d65_x128 =
          awb_asd_info.awb_rgain_cwf_x128 = awb_asd_info.awb_bgain_cwf_x128 =
              128;
  awb_asd_info.awb_stable = 1;

  memset(&m_ai3a_output, 0, sizeof(m_ai3a_output));

  memset(&m_AWBLTMInfo, 0, sizeof(AWB_LTM_INFO_T));
  memset(&m_AWBHDRInfo, 0, sizeof(AWB_HDR_INFO_T));
  m_AWBHDRInfo.u4HdrRatio = 100;
  memset(&m_rAWBDebugData, 0, sizeof(AWB_DEBUG_DATA_T));
  memset(&m_rAWBDebugInfo, 0, sizeof(m_rAWBDebugInfo));

  memset(&m_rFAInfo, 0, sizeof(m_rFAInfo));
  memset(&m_db_key, 0, sizeof(m_db_key));
  memset(&m_rAWBLightArea, 0, sizeof(m_rAWBLightArea));
  memset(&m_rPWBReferenceArea, 0, sizeof(m_rPWBReferenceArea));
  memset(&m_rotateMatrix, 0, sizeof(m_rotateMatrix));
  memset(&m_rConvergence, 0, sizeof(m_rConvergence));
  memset(&m_AWBStatConfig, 0, sizeof(m_AWBStatConfig));
  memset(&m_rSAInfo, 0, sizeof(m_rSAInfo));
  memset(&m_rMAInfo, 0, sizeof(m_rMAInfo));
  memset(&m_rPWBLightArea, 0, sizeof(m_rPWBLightArea));
  memset(&m_rAWBStatCfg, 0, sizeof(m_rAWBStatCfg));
  memset(&stat_exp_info, 0, sizeof(stat_exp_info));
  memset(&m_Featurebuff, 0, sizeof(feature_all_Param));
  memset(&m_FeatureHelper, 0, sizeof(FeatureUtil_Helper));
  memset(&m_FeatureFuncSet, 0, sizeof(FeatureUtil_FuncSet));
  memset(&m_rAIAWBInfo, 0, sizeof(GAAWB_INFO_T));
  memset(m_AIGA_OutBuf, 0, AIOUTPUT_BUF_NUM * sizeof(unsigned char*));
  m_i4SensorIdx = i4SensorIndex;

  AWB_LOG_LV(AWB_LOG_LV0,
    "sensorIdx(%d), sensorDev(%d)\n", m_i4SensorIdx, m_u4SensorDev);

  LIBRESULT ret = awb_algo_create((uint32_t)(m_i4SensorIdx));
  if (ret == E_LIBAWB_INSTANCE_NUM_ERROR) {
    AWB_LOG_LV(AWB_LOG_LV0, "[%s] awb algo create fail", __FUNCTION__);
  }

  // set algo log func
  awb_ExternalFunctionSet func_ptr = { NULL };
  func_ptr.print = awb_algo;
  func_ptr.print_err = awb_algo_err;
  func_ptr.print1 = awb_algo_info;
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_EXTERNAL_FUNCTION,
   &func_ptr, sizeof(awb_ExternalFunctionSet), NULL, 0);

  // ++ AWB Sync
  // memset(&m_rAWBOutputN3d, 0, sizeof(AWB_OUTPUT_N3D_T));
  memset(&m_rAWBOutputN3d, 0, sizeof(awb_output_sync_t));
  // m_pSyncAlgo = IStandbySyncAwbCtrl::createInstance(m_u4SensorDev);
  MRESULT ret_awbsync = awb_standby_sync_create((MUINT32)m_i4SensorIdx);
  if (ret_awbsync == E_SYNCAWB_INSTANCE_NUM_ERROR) {
    AWB_LOG_LV(AWB_LOG_LV0, "AWBSyncStandby:create fail");
  }
  // ++ AWB Sync end
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AwbMgr::~AwbMgr() {
  // FeatureDB delete
  FeatureUtil_Delete_In in = { 0, 0 };
  in.m_helper = &m_FeatureHelper;
  FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_UNINIT,
  reinterpret_cast<void*>(&in), sizeof(FeatureUtil_Delete_In), NULL, 0);

  AWB_LOG_LV(AWB_LOG_LV0, "[%s] FeatureDB delete", __FUNCTION__);
  LIBRESULT ret = awb_algo_destroy((uint32_t)m_i4SensorIdx);
  if (ret == E_LIBAWB_INSTANCE_NUM_ERROR) {
    AWB_LOG_LV(AWB_LOG_LV0, "[%s] awb algo destroy fail", __FUNCTION__);
  }
}

MBOOL AwbMgr::dumpBuf(char* fileName,
                      char* folderName,
                      const void* pBuf,
                      MUINT32 u4Size) {
  FILE* fp = fopen(fileName, "w");
  if (NULL == fp) {
      return MFALSE;
  } else {
    MINT32 ret = 0;
    ret = fwrite(reinterpret_cast<const void*>(pBuf), 1, u4Size, fp);
    if (ret == MFALSE)
      AWB_LOG("[%s] fwrite err (%d)", __FUNCTION__, ret);

    ret = fclose(fp);
    if (ret == MFALSE)
      return MFALSE;
    else
      return MTRUE;
  }
}

MBOOL AwbMgr::Init(const awb_init_info_t& awb_init_info) {
  m_db_path = awb_init_info.db_path;
  m_i4SensorIdx = awb_init_info.sensor_idx;
  m_u4SensorDev = awb_init_info.sensor_dev;

  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_DUMP_START_POINT,
    NULL, 0, NULL, 0);

  // algo init
  memset(&m_Featurebuff, 0, sizeof(feature_all_Param));
  if (m_bAlgoInitDone == MFALSE) {
    cmd_set_init_info_in_t init_input;
    init_input.awb_mode = (lib3a_awb_mode_t)m_eAWBMode;
    init_input.dbg_enable = 0;
    init_input.awb_tmp_gain.i4R = 512;
    init_input.awb_tmp_gain.i4G = 512;
    init_input.awb_tmp_gain.i4B = 512;
    init_input.hw_stat_version = AWB_STAT_PLF_7_0;
    init_input.map_db_path = sqlitemod::getDBPathFromInstall(m_db_path);
    init_input.param_db_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_awb>(m_db_path);
    init_input.aa_source = (MTRUE == awb_init_info.is_offline) ?
      AWB_AA_SOURCE_SW : AWB_AA_SOURCE_HW;
    awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_INIT, &init_input,
      sizeof(cmd_set_init_info_in_t), NULL, 0);

#if 0  // ISP7 no need to read feature DB
    // FeatureDB init
    m_FeatureFuncSet.print = &awb_algo;
    m_FeatureHelper.sensor_idx = m_i4SensorIdx;
    m_FeatureHelper.db_info.map_db_path =
      sqlitemod::getDBPathFromInstall(m_db_path);
    m_FeatureHelper.db_info.parm_db_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_feature>(m_db_path);
    m_FeatureHelper.dubug_func = m_FeatureFuncSet;
    FeatureUtil_Init_In pInit = { 0, 0, 0 };
    pInit.m_helper = &m_FeatureHelper;
    FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_INIT, reinterpret_cast<void*>(&pInit),
      sizeof(FeatureUtil_Init_In), NULL, 0);
#endif
  }
  // ++ AWB Sync
  awbsync_config_if standby_sync_platform = {};
  standby_sync_platform.awbsync_platform_idx = AWB_ISP_70;
  awb_standby_feature_ctrl(m_i4SensorIdx,
    SYNC_AWB_FEATURE_SET_PLATFORM,
    reinterpret_cast<void*>(&standby_sync_platform),
    sizeof(standby_sync_platform), NULL, 0);
  awb_standby_sync_dbpath_if standby_sync_dbpath = {};
  standby_sync_dbpath.map_db_path =
    sqlitemod::getDBPathFromInstall(m_db_path);
  standby_sync_dbpath.param_db_path = sqlitemod::getDBPathFromInstall
    <db_kIdx_awbsync>(m_db_path);
  awb_standby_feature_ctrl(m_i4SensorIdx,
    SYNC_AWB_FEATURE_SET_DB_PATH,
    reinterpret_cast<void*>(&standby_sync_dbpath),
    sizeof(standby_sync_dbpath), NULL, 0);
  // ++ AWB Sync end

  if (sizeof(offline_info_t) > MAX_OFFLINE_AWB_INFO_SIZE) {
    AWB_LOGE("[%s][%d] output size check fail! offline_info_size(%zu), "
      "offline_info_size_max(%d)\n",
      __FUNCTION__, m_i4SensorIdx, sizeof(offline_info_t),
      MAX_OFFLINE_AWB_INFO_SIZE);
  }

  getPropInt("vendor.debug.awb_log.enable", &m_i4DgbLog, 0);
  getPropInt("vendor.debug.awb.rtv.enable", &m_i4DgbRtvEnable, 0);
  if (m_i4DgbRtvEnable) {
    getPropInt("vendor.debug.awb.rtv.group_id", &m_i4RtvGroupId, 0);
  }
  getPropInt("vendor.debug.awb.aao_dump.enable", &m_bDumpAAOenable, 0);
  getPropInt("vendor.autotesttool.enable", &m_i4DbgCatEnable, 0);
  getPropInt("vendor.debug.awb_mgr.log.level", &m_i4LogLevel, 0);
  getPropInt("vendor.debug.awb.log.type", &m_i4LogType, 0);
  getPropInt("vendor.ai3a.dumpGA.enable", &m_i4DumpGaOutEnable, 0);
  switch (m_i4LogLevel) {
    case 0:
      m_i4LogLevel = AWB_LOG_LV0 | AWB_LOG_LV1;
      break;
    case 1:
      m_i4LogLevel = AWB_LOG_LV1;
      break;
    case 2:
      m_i4LogLevel = AWB_LOG_LV0 | AWB_LOG_LV1 | AWB_LOG_LV2;
      break;
    default:
      m_i4LogLevel =  AWB_LOG_LV0 | AWB_LOG_LV1 | AWB_LOG_LV2;
      break;
  }

  getPropInt("vendor.debug.awb.proc_cycle.enable", &m_i4ManualProcCycleEn, 0);
  getPropInt("vendor.debug.awb.proc_cycle.number", &m_i4ManualProcCycleNum, 0);
  m_i4ManualProcCycleNum = (m_i4ManualProcCycleNum <= 0) ? (1) :
    (m_i4ManualProcCycleNum);

  AWB_LOG_LV(AWB_LOG_LV0, "[%s] i4SensorIdx(%d) m_u4SensorMode(%d)"
    " ProcCycleEn(%d) ProcCycleNum(%d)\n",
    __FUNCTION__, m_i4SensorIdx, m_u4SensorMode,
    m_i4ManualProcCycleEn, m_i4ManualProcCycleNum);

  return MTRUE;
}

MBOOL AwbMgr::Uninit(const awb_uninit_info_t& awb_uninit_info) {
  AWB_LOG_LV(AWB_LOG_LV0, "[%s] i4SensorIdx(%d) m_u4SensorMode(%d)\n",
    __FUNCTION__, m_i4SensorIdx, m_u4SensorMode);

  return MTRUE;
}

MBOOL AwbMgr::Start(const awb_start_info_t& awb_start_info) {
  AWB_LOG_LV(AWB_LOG_LV0, "[%s] i4SensorIdx(%d) m_u4SensorMode(%d)\n",
    __FUNCTION__, m_i4SensorIdx, m_u4SensorMode);

  AWBAlgo_allocate_working_buf();

  AWBAlgo_getVersion();

  getPropInt("vendor.debug.aisa.disable", &m_adbAISADisable, 0);
  getPropInt("vendor.debug.aiga.disable", &m_adbAIMADisable, 0);
  getPropInt("vendor.debug.aifs.disable", &m_adbAIFSDisable, 0);
  getPropInt("vendor.debug.awb.aiawb.enable", &m_bAIAWBenable,
    MTKCAM_AIAWB_SUPPORT);

  // set strobe mode to OFF
  if (setStrobeMode(AWB_STROBE_MODE_OFF) != MTRUE) {
    AWB_LOG_LV(AWB_LOG_LV0, "setStrobeMode() fail\n");
  }

  // Init AWB
  AWBAlgo_init();

  // Init AIGA - move to aiawb thread
  // AIAWB_init();

  // Face detection
  m_bFaceAWBAreaChage = MTRUE;
  memset(&m_eAWBFDArea, 0, sizeof(awb_fd_info_t));

  m_bStrobeModeChanged = MFALSE;
  m_bAWBModeChanged = MFALSE;
  m_bOneShotAWB = MTRUE;  // do one-shot AWB
  m_bInitState = MTRUE;   // init state
  bIsStartFDCnt = MTRUE;
  m_i4CalcStatus = AWB_CALCULATE_DONE;

  // ++ AWB Sync
  AWB_LOG_LV(AWB_LOG_LV0,
          "[%s()][%d] i4SyncMode = %d, FeatureMode = %d", __FUNCTION__,
          m_i4SensorIdx, m_rAWBOutputN3d.sync_mode,
          m_rAWBOutputN3d.feature_mode);

  AWBSYNC_NVRAM_T rAWBSYNCInitData = {};

  awbsync_ExternalFunctionSet func_ptr;
  func_ptr.print = awb_algo;
  func_ptr.print_err = awb_algo_err;

  awb_standby_feature_ctrl(m_i4SensorIdx,
    SYNC_AWB_FEATURE_SET_EXTERNAL_FUNCTION,
    &func_ptr, sizeof(awbsync_ExternalFunctionSet), NULL, 0);

  if (DUALZOOM_WIDE_STANDY_EN == 1) {
    AWB_LOG_LV(AWB_LOG_LV0,
        "[%d][Enter StandbySync init & UpdateParam]\n", m_i4SensorIdx);
    awb_standby_sync_init(m_i4SensorIdx, &rAWBSYNCInitData);
  }
  // ++ AWB Sync end

  MUINT32 awbMode = (MUINT32)m_eAWBMode;
  if (awbMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_eAWBMode is incorrect : %d ", __FUNCTION__, m_eAWBMode);
  }

  if (m_eAWBMode == LIB3A_AWB_MODE_MWB) {
    AWBAlgo_setAWBMode();

    LIGHT_AREA_T rLightArea = {0};
    AWBAlgo_getMWBLightArea(mMWBColorTemperature, rLightArea);

    m_rAWBStatCfg[awbMode].i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] =
        rLightArea.i4RightBound;
    m_rAWBStatCfg[awbMode].i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] =
        rLightArea.i4LeftBound;
    m_rAWBStatCfg[awbMode].i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] =
        rLightArea.i4LowerBound;
    m_rAWBStatCfg[awbMode].i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] =
        rLightArea.i4UpperBound;

    AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[awbMode], mAaoW, mAaoH);
  }

  AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[awbMode], mAaoW, mAaoH);

  // update AWB statistics config
  setAEPreGain2(m_rAWBOutput.rPreviewRAWPreGain2);

  // Assign RPG/PGN
  m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
  m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
  m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
  setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);

  AWB_LOG_IF(m_i4DbgCatEnable,
             "[CAT][AWB] sensor_index:%d StartGain_R:%d "
             "StartGain_G:%d StartGain_B:%d\n",
             m_i4SensorIdx, m_ISP_AWBInfo.rpg.i4R, m_ISP_AWBInfo.rpg.i4G,
             m_ISP_AWBInfo.rpg.i4B);

  if ((awb_start_info.ai3a_enable) && (!m_adbAIMADisable))
    AWBAlgo_setGaEnable(MTRUE);
  else
    AWBAlgo_setGaEnable(MFALSE);

  if ((awb_start_info.ai3a_enable) && (!m_adbAISADisable))
    AWBAlgo_setSaEnable(MTRUE);
  else
    AWBAlgo_setSaEnable(MFALSE);

  if ((awb_start_info.ai3a_enable) && (!m_adbAIFSDisable))
    AWBAlgo_setFsEnable(MTRUE);
  else
    AWBAlgo_setFsEnable(MFALSE);

  return MTRUE;
}

MBOOL AwbMgr::Stop(const awb_stop_info_t& awb_stop_info) {
  if (m_i4StrobeMode == AWB_STROBE_MODE_ON)
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain = m_rAWBOutput.rPreviewStrobeAWBGain;
  else
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain = m_rAWBOutput.rPreviewAWBGain;

  // Assign RPG/PGN
  m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
  m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
  m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
  setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);
  LastCCT = m_rAWBOutput.rAWBInfo.i4CCT;
  FDFrameCnt = 0;
  m_bIsFD = MFALSE;
  m_i4CalcStatus = AWB_CALCULATE_DONE;

  AIAWB_deinit();
  AWBAlgo_free_working_buf();

  m_sp = NULL;
  m_fs_sp = NULL;

  if (m_paaho != NULL) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] free aaho(%p)\n", __FUNCTION__, m_i4SensorIdx, m_paaho);
    free(m_paaho);
    m_paaho = NULL;
  }

  return MTRUE;
}

MBOOL AwbMgr::PrepareConfigInfo(const awb_config_info_t& awb_config_info,
                              awb_pre_config_info_t* awb_pre_config_info) {
  // Pass DB key to algo
  m_db_key.db_project = awb_config_info.db_project;
  m_db_key.db_sensor_id = awb_config_info.db_sensor_id;
  m_db_key.db_sensor_mode = awb_config_info.db_sensor_mode;
  m_db_key.db_app = awb_config_info.db_app;
  m_db_key.db_flash = awb_config_info.db_flash;
  m_db_key.db_custom_00 = awb_config_info.db_custom_00;
  m_db_key.db_action = awb_config_info.db_action;
  m_db_key.db_feature = awb_config_info.db_feature;
  m_db_key.db_force_refresh = MFALSE;
  m_db_key.db_camera_module = awb_config_info.db_camera_module;
  m_db_key.db_sensor_feature = awb_config_info.db_sensor_feature;
  m_db_key.db_custom_feature = awb_config_info.db_custom_feature;
  m_db_key.db_custom_feature2 = awb_config_info.db_custom_feature2;
  m_db_key.db_yuvsize = awb_config_info.db_yuvsize;
  m_db_key.db_fps = awb_config_info.db_fps;

  AWBAlgo_setParamKey(m_db_key);
  AWBAlgo_getParam();

  awb_pre_config_info->window_num_x = m_statParam.i4WindowNumX;
  awb_pre_config_info->window_num_y = m_statParam.i4WindowNumY;

  AWB_LOG_LV(AWB_LOG_LV0, "[%s][%d] window num x/y (%d/%d)\n",
   __FUNCTION__, m_i4SensorIdx,
   awb_pre_config_info->window_num_x, awb_pre_config_info->window_num_y);

  return MTRUE;
}

MBOOL AwbMgr::Config(const awb_config_info_t& awb_config_info) {
  m_u4SensorMode = awb_config_info.sensor_mode;

  AWB_LOG_LV(AWB_LOG_LV0, "[%s][%d] m_u4SensorMode(%d) gain_set_num (%d) "
    "[DB_key] sensor_id(0x%x) action(%d) project(%d) "
    "sensor_mode(%d) custom_00(%d) app(%d) flash(%d) "
    "camera_module(%d) sensor_feature(%d) "
    "custom_feature(%d) custom_feature2(%d) feature(%d)\n", __FUNCTION__,
    m_i4SensorIdx, m_u4SensorMode,
    awb_config_info.camcal_data.gain_set_num,
    awb_config_info.db_sensor_id, awb_config_info.db_action,
    awb_config_info.db_project, awb_config_info.db_sensor_mode,
    awb_config_info.db_custom_00, awb_config_info.db_app,
    awb_config_info.db_flash, awb_config_info.db_camera_module,
    awb_config_info.db_sensor_feature, awb_config_info.db_custom_feature,
    awb_config_info.db_custom_feature2, awb_config_info.db_feature);

  m_i4ValidExpNum = awb_config_info.ae_valid_exp;
  m_eAETargetMode = (eAETargetMODE)awb_config_info.ae_target_mode;
  m_i4SMSubsamples = awb_config_info.sm_subsamples

  // Pass DB key to algo
  m_db_key.db_project = awb_config_info.db_project;
  m_db_key.db_sensor_id = awb_config_info.db_sensor_id;
  m_db_key.db_sensor_mode = awb_config_info.db_sensor_mode;
  m_db_key.db_app = awb_config_info.db_app;
  m_db_key.db_flash = awb_config_info.db_flash;
  m_db_key.db_custom_00 = awb_config_info.db_custom_00;
  m_db_key.db_action = awb_config_info.db_action;
  m_db_key.db_feature = awb_config_info.db_feature;
  m_db_key.db_force_refresh = MFALSE;
  m_db_key.db_camera_module = awb_config_info.db_camera_module;
  m_db_key.db_sensor_feature = awb_config_info.db_sensor_feature;
  m_db_key.db_custom_feature = awb_config_info.db_custom_feature;
  m_db_key.db_custom_feature2 = awb_config_info.db_custom_feature2;
  m_db_key.db_feature = awb_config_info.db_feature;
  m_db_key.db_yuvsize = awb_config_info.db_yuvsize;
  m_db_key.db_fps = awb_config_info.db_fps;

  AWBAlgo_setParamKey(m_db_key);

  GetOTPdata(awb_config_info.camcal_data);

  setAWBConfig(mAaoW, mAaoH);

  m_i4AovEnable = awb_config_info.aov_enable;

  AWB_LOG_IF(
    m_i4DgbLog,
    "[%s][moon config][%d] element_size(%zu) i_offset/i_scale(%d/%d) "
    "s_offset/s_scale(%d/%d) v_offset/v_scale(%d/%d) "
    "m_bAlgoInitDone(%d) awb_gain(%d/%d/%d)\n",
    __FUNCTION__, m_i4SensorIdx, m_rAWBInitInput.moon_config.element_size,
    m_rAWBInitInput.moon_config.i_offset, m_rAWBInitInput.moon_config.i_scale,
    m_rAWBInitInput.moon_config.s_offset, m_rAWBInitInput.moon_config.s_scale,
    m_rAWBInitInput.moon_config.v_offset,
    m_rAWBInitInput.moon_config.v_scale,
    m_bAlgoInitDone,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B);

  // ++ AWB Sync
  m_rAWBOutputN3d.feature_mode = awb_config_info.feature_mode;
  AWBSyncAlgo_setParamKey(awb_config_info);
  // ++ AWB Sync end

  if (m_bAlgoInitDone == MFALSE) {
    AWBAlgo_getDefaultSetting();
  }

  return MTRUE;
}

MBOOL AwbMgr::PostConfig(const awb_input_info_t& awb_input_info) {
  if (m_setMWBCCT <= 0) {  //  test MWB
    setAWBMode(awb_input_info.awb_mode);
    setMWBColorTemperature(awb_input_info.mwb_cct);
  }

  return MTRUE;
}

MBOOL AwbMgr::SetParam(const awb_input_info_t& awb_input_info) {
  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] awb_lock(%d) awb_mode(%d) AwbDB_idx(%d) "
    "FeatureDB_idx(%d) m_i4FlashCaliNvramIdx(%d) wb_cct(%d) "
    "max_fps(%d) ae_target_mode(%d) ae_valid_exp(%d) exp_mode(%d) "
    "color_correct_mode(%d) color_correct_gain(%5.2f/%5.2f/%5.2f/%5.2f) "
    "[zoom_info] offset(%d/%d) "
    "size(%d/%d) is_mono(%d) speed_ctrl(%d) warmstart_enable(%d) "
    "tg_size(%d/%d) [FD] enable(%d) is_ready(%d) awbthrd_status(%d)\n",
    __FUNCTION__, m_i4SensorIdx, awb_input_info.awb_lock,
    awb_input_info.awb_mode, m_i4AWBDBParamID, m_i4FeatureDBParamID,
    awb_input_info.flash_cali_nvram_idx,
    awb_input_info.mwb_cct, awb_input_info.max_fps,
    awb_input_info.ae_target_mode, awb_input_info.ae_valid_exp,
    awb_input_info.exp_mode, awb_input_info.color_correct_mode,
    awb_input_info.color_correct_gain[0],
    awb_input_info.color_correct_gain[1],
    awb_input_info.color_correct_gain[2],
    awb_input_info.color_correct_gain[3],
    awb_input_info.zoom_x_offset, awb_input_info.zoom_y_offset,
    awb_input_info.zoom_width, awb_input_info.zoom_height,
    awb_input_info.is_mono, awb_input_info.speed_ctrl,
    awb_input_info.warmstart_enable,
    awb_input_info.tg_size_w, awb_input_info.tg_size_h,
    awb_input_info.fd_enable, awb_input_info.fd_ready, m_i4CalcStatus);

  AWB_LOG_IF(m_i4DgbLog, "[%s][%d][GTM] domain(%d) "
    "Y(%d,%d,%d,%d,%d, %d,%d,%d,%d,%d, %d,%d,%d,%d,%d, %d,%d) "
    "setDefaultPregain(%d)",
    __FUNCTION__, m_i4SensorIdx, awb_input_info.tnc_gtm_curve_domain,
    awb_input_info.tnc_gtm_lftc_y[0], awb_input_info.tnc_gtm_lftc_y[1],
    awb_input_info.tnc_gtm_lftc_y[2], awb_input_info.tnc_gtm_lftc_y[3],
    awb_input_info.tnc_gtm_lftc_y[4], awb_input_info.tnc_gtm_lftc_y[5],
    awb_input_info.tnc_gtm_lftc_y[6], awb_input_info.tnc_gtm_lftc_y[7],
    awb_input_info.tnc_gtm_lftc_y[8], awb_input_info.tnc_gtm_lftc_y[9],
    awb_input_info.tnc_gtm_lftc_y[10], awb_input_info.tnc_gtm_lftc_y[11],
    awb_input_info.tnc_gtm_lftc_y[12], awb_input_info.tnc_gtm_lftc_y[13],
    awb_input_info.tnc_gtm_lftc_y[14], awb_input_info.tnc_gtm_lftc_y[15],
    awb_input_info.tnc_gtm_lftc_y[16], awb_input_info.set_default_pregain);

  mIsMono = awb_input_info.is_mono;
  setAWBLock(awb_input_info.awb_lock);
  m_i4StrobeNvramIdx = awb_input_info.strobe_nvram_idx;
  m_i4FlashCaliNvramIdx = awb_input_info.flash_cali_nvram_idx;
  setNVRAMIndex(awb_input_info.nvram_idx);
  if (m_setMWBCCT <= 0) {  //  test MWB
    setAWBMode(awb_input_info.awb_mode);
    setMWBColorTemperature(awb_input_info.mwb_cct);
  }
  setZoomWinInfo(awb_input_info.zoom_x_offset, awb_input_info.zoom_y_offset,
                 awb_input_info.zoom_width, awb_input_info.zoom_height);
  m_i4tg_size_w = awb_input_info.tg_size_w;
  m_i4tg_size_h = awb_input_info.tg_size_h;
  setColorCorrectionMode(awb_input_info.color_correct_mode);
  setColorCorrectionGain(awb_input_info.color_correct_gain[0],
                         awb_input_info.color_correct_gain[1],
                         awb_input_info.color_correct_gain[3]);

  m_i4MaxFPS = awb_input_info.max_fps;
  m_i4ValidExpNum = awb_input_info.ae_valid_exp;
  m_eAETargetMode = (eAETargetMODE)awb_input_info.ae_target_mode;

  m_eExpMode = (EXP_MODE_T)awb_input_info.exp_mode;

  setFDenable(awb_input_info.fd_enable);
  m_bFDready = awb_input_info.fd_ready;
  setFDInfo(reinterpret_cast<MVOID*>(awb_input_info.faces),
    m_i4tg_size_w, m_i4tg_size_h);
  setAWBSpeedLevel(awb_input_info.speed_ctrl);
  setAWBWarmStart(awb_input_info.warmstart_enable);

  // Pass DB key to algo
  m_db_key.db_project = awb_input_info.db_project;
  m_db_key.db_sensor_id = awb_input_info.db_sensor_id;
  m_db_key.db_sensor_mode = awb_input_info.db_sensor_mode;
  m_db_key.db_app = awb_input_info.db_app;
  m_db_key.db_flash = awb_input_info.db_flash;
  m_db_key.db_custom_00 = awb_input_info.db_custom_00;
  m_db_key.db_action = awb_input_info.db_action;
  m_db_key.db_feature = awb_input_info.db_feature;
  m_db_key.db_force_refresh = MTRUE;
  m_db_key.db_camera_module = awb_input_info.db_camera_module;
  m_db_key.db_sensor_feature = awb_input_info.db_sensor_feature;
  m_db_key.db_custom_feature = awb_input_info.db_custom_feature;
  m_db_key.db_custom_feature2 = awb_input_info.db_custom_feature2;
  m_db_key.db_feature = awb_input_info.db_feature;
  m_db_key.db_yuvsize = awb_input_info.db_yuvsize;
  m_db_key.db_fps = awb_input_info.db_fps;

  AWBAlgo_setParamKey(m_db_key);

  // AWB Sync
  m_rAWBOutputN3d.sync_mode = awb_input_info.sync2a_mode;
  m_rAWBOutputN3d.master_dev = awb_input_info.master_idx;
  m_rAWBOutputN3d.awb_master_idx = awb_input_info.awb_master_idx;
  m_rAWBOutputN3d.zoom_ratio = awb_input_info.zoom_ratio;
  m_rAWBOutputN3d.low_fps_hint = awb_input_info.i4IsLowFps;

  // AIAWB
  m_i4MasterIdx = awb_input_info.master_idx;

  // set default pregain for flash calibration
  if (m_i4setDefaultPregain != awb_input_info.set_default_pregain) {
    m_i4setDefaultPregain = awb_input_info.set_default_pregain;
  }

  // set color sensor info
  AWBAlgo_setColorInfo(awb_input_info);

  m_i4AIshutter = 0;

  return MTRUE;
}

MRESULT AwbMgr::GetResult(std::vector<uint8_t>* const output) {
  NSCam::vectorFastResize<uint8_t>(sizeof(awb_output_info), *output);
  auto p = reinterpret_cast<awb_output_info*>(output->data());
  MUINT32 awbMode = (MUINT32)m_eAWBMode;

  if (awbMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_eAWBMode is incorrect : %d ", __FUNCTION__, m_eAWBMode);
  }

  memcpy(&(p->awb_isp_info), &m_ISP_AWBInfo, sizeof(m_ISP_AWBInfo));

  p->color_correct_gain[0] =
      static_cast<MFLOAT>(m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R) /
       SCALEUNIT;
  p->color_correct_gain[1] = p->color_correct_gain[2] =
      static_cast<MFLOAT>(m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G) /
       SCALEUNIT;
  p->color_correct_gain[3] =
      static_cast<MFLOAT>(m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B) /
       SCALEUNIT;

  p->scale_unit = SCALEUNIT;
  if (p->scale_unit == 0)
    p->scale_unit = 512;

  p->mwb_max = MWBMAX;
  p->mwb_min = MWBMIN;
  // p->awb_area
  // p->light_source

  p->awb_state = m_awb_state;
  p->exif_debug_info = m_rAWBDebugInfo;
  p->exif_debug_data = m_rAWBDebugData;
  p->awb_enable = m_rAWBStatCfg[awbMode].i4StatEnable;
  p->wb_enable = m_rAWBStatCfg[awbMode].i4StatEnable;

  // update config param
#ifdef MTKCAM_ISP7_DEV
  // stat setting: (bit 0)stat enable (bit 1)multi-exp enable
  p->awb_stat_config.stat_en = 0x1 | (m_i4MultiExp_Stat_en << 1);
  p->hdr_wb_method = m_i4HDRWB_method;
#endif
  p->awb_stat_config.windownum_x = m_rAWBStatCfg[awbMode].i4WindowNumX;
  p->awb_stat_config.windownum_y = m_rAWBStatCfg[awbMode].i4WindowNumY;
  p->awb_stat_config.lowthreshold_r = m_rAWBStatCfg[awbMode].i4LowThresholdR;
  p->awb_stat_config.lowthreshold_g = m_rAWBStatCfg[awbMode].i4LowThresholdG;
  p->awb_stat_config.lowthreshold_b = m_rAWBStatCfg[awbMode].i4LowThresholdB;
  p->awb_stat_config.highthreshold_r =
      m_rAWBStatCfg[awbMode].i4HighThresholdR;
  p->awb_stat_config.highthreshold_g =
      m_rAWBStatCfg[awbMode].i4HighThresholdG;
  p->awb_stat_config.highthreshold_b =
      m_rAWBStatCfg[awbMode].i4HighThresholdB;
  p->awb_stat_config.lightsrc_lowthreshold_r =
      m_rAWBStatCfg[awbMode].i4LightSrcLowThresholdR;
  p->awb_stat_config.lightsrc_lowthreshold_g =
      m_rAWBStatCfg[awbMode].i4LightSrcLowThresholdG;
  p->awb_stat_config.lightsrc_lowthreshold_b =
      m_rAWBStatCfg[awbMode].i4LightSrcLowThresholdB;
  p->awb_stat_config.lightsrc_highthreshold_r =
      m_rAWBStatCfg[awbMode].i4LightSrcHighThresholdR;
  p->awb_stat_config.lightsrc_highthreshold_g =
      m_rAWBStatCfg[awbMode].i4LightSrcHighThresholdG;
  p->awb_stat_config.lightsrc_highthreshold_b =
      m_rAWBStatCfg[awbMode].i4LightSrcHighThresholdB;
  p->awb_stat_config.pregainlimit_r = m_rAWBStatCfg[awbMode].i4PreGainLimitR;
  p->awb_stat_config.pregainlimit_g = m_rAWBStatCfg[awbMode].i4PreGainLimitG;
  p->awb_stat_config.pregainlimit_b = m_rAWBStatCfg[awbMode].i4PreGainLimitB;
#ifdef MTKCAM_ISP7_DEV
  p->awb_stat_config.pregain_r = 512;
  p->awb_stat_config.pregain_g = 512;
  p->awb_stat_config.pregain_b = 512;
#else
  p->awb_stat_config.pregain_r = m_rAWBStatCfg[awbMode].i4PostGainR;
  p->awb_stat_config.pregain_g = m_rAWBStatCfg[awbMode].i4PostGainG;
  p->awb_stat_config.pregain_b = m_rAWBStatCfg[awbMode].i4PostGainB;
#endif
  p->awb_stat_config.valid_datawidth =
      m_rAWBStatCfg[awbMode].i4ValidDataWidth;
  p->awb_stat_config.hdr_support_en = m_rAWBStatCfg[awbMode].i4HdrSupportEn;
  p->awb_stat_config.stat_mode = m_rAWBStatCfg[awbMode].i4StatMode;
  p->awb_stat_config.error_ratio = m_statParam.i4ErrorRatio;

#ifdef MTKCAM_ISP7_DEV
  p->awb_stat_config.format_shift = 0;
  p->awb_stat_config.postgain_r = 512;
  p->awb_stat_config.postgain_g = 512;
  p->awb_stat_config.postgain_b = 512;

  if (m_i4setDefaultPregain == MTRUE) {
    p->awb_stat_config.postgain2_hi_r = p->awb_stat_config.postgain2_hi_g =
    p->awb_stat_config.postgain2_hi_b = 512;

    p->awb_stat_config.postgain2_med_r = p->awb_stat_config.postgain2_med_g =
    p->awb_stat_config.postgain2_med_b = 512;

    p->awb_stat_config.postgain2_low_r = p->awb_stat_config.postgain2_low_g =
    p->awb_stat_config.postgain2_low_b = 512;
  } else {
    p->awb_stat_config.postgain2_hi_r = m_rAWBStatCfg[awbMode].i4PostGain2HiR;
    p->awb_stat_config.postgain2_hi_g = m_rAWBStatCfg[awbMode].i4PostGain2HiG;
    p->awb_stat_config.postgain2_hi_b = m_rAWBStatCfg[awbMode].i4PostGain2HiB;

    p->awb_stat_config.postgain2_med_r =
      m_rAWBStatCfg[awbMode].i4PostGain2MedR;
    p->awb_stat_config.postgain2_med_g =
      m_rAWBStatCfg[awbMode].i4PostGain2MedG;
    p->awb_stat_config.postgain2_med_b =
      m_rAWBStatCfg[awbMode].i4PostGain2MedB;

    p->awb_stat_config.postgain2_low_r =
      m_rAWBStatCfg[awbMode].i4PostGain2LowR;
    p->awb_stat_config.postgain2_low_g =
      m_rAWBStatCfg[awbMode].i4PostGain2LowG;
    p->awb_stat_config.postgain2_low_b =
      m_rAWBStatCfg[awbMode].i4PostGain2LowB;
  }
#endif

  p->rot_setting[0] = m_rAWBStatCfg[awbMode].i4Cos;
  p->rot_setting[1] = m_rAWBStatCfg[awbMode].i4Sin;
  int32_t light_area_num = std::min(AWB_LIGHT_AREA_NUM,
    MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM);

  for (int i = 0; i < light_area_num; i++) {
    p->awb_stat_config.awbxv_win_r[i] =
        m_rAWBStatCfg[awbMode].i4AWBXY_WINR[i];
    p->awb_stat_config.awbxv_win_l[i] =
        m_rAWBStatCfg[awbMode].i4AWBXY_WINL[i];
    p->awb_stat_config.awbxv_win_d[i] =
        m_rAWBStatCfg[awbMode].i4AWBXY_WIND[i];
    p->awb_stat_config.awbxv_win_u[i] =
        m_rAWBStatCfg[awbMode].i4AWBXY_WINU[i];
  }

  int32_t light_src_num = std::min((int32_t)AWB_LIGHT_NUM,
                                   (int32_t)AWB_LIGHT_SRC_NUM_);
  for (int i = 0; i < light_src_num; i++) {
    p->awb_prob.p0[i] = m_rAWBOutput.rAWBInfo.rProb.i4P0[i];
    p->awb_prob.p1[i] = m_rAWBOutput.rAWBInfo.rProb.i4P1[i];
    p->awb_prob.p2[i] = m_rAWBOutput.rAWBInfo.rProb.i4P2[i];
    p->awb_prob.p3[i] = m_rAWBOutput.rAWBInfo.rProb.i4P3[i];
    p->awb_prob.p[i] = m_rAWBOutput.rAWBInfo.rProb.i4P[i];
    p->awb_prob.final_gain_prob[i] =
      m_rAWBOutput.rAWBInfo.rProb.i4FinalGainProb[i];
    p->awb_prob.faceast_gain_prob[i] =
      m_rAWBOutput.rAWBInfo.rProb.i4FaceAstGainProb[i];
  }
  p->full_awbgain.i4R = m_rAWBOutput.rAWBInfo.rCurrentFullAWBGain.i4R;
  p->full_awbgain.i4G = m_rAWBOutput.rAWBInfo.rCurrentFullAWBGain.i4G;
  p->full_awbgain.i4B = m_rAWBOutput.rAWBInfo.rCurrentFullAWBGain.i4B;
  p->pref_awbgain.i4R = m_rAWBOutput.rAWBInfo.rAwbGainPref.i4R;
  p->pref_awbgain.i4G = m_rAWBOutput.rAWBInfo.rAwbGainPref.i4G;
  p->pref_awbgain.i4B = m_rAWBOutput.rAWBInfo.rAwbGainPref.i4B;
  p->nopref_awbgain.i4R = m_rAWBOutput.rAWBInfo.rAwbGainNoPref.i4R;
  p->nopref_awbgain.i4G = m_rAWBOutput.rAWBInfo.rAwbGainNoPref.i4G;
  p->nopref_awbgain.i4B = m_rAWBOutput.rAWBInfo.rAwbGainNoPref.i4B;

#ifdef MTKCAM_ISP7_DEV
  for (int i = 0; i < 4; i++) {
    p->awb_stat_config.med_region[i] = m_rAWBStatCfg[awbMode].i4AWBXY_MED[i];
    p->awb_stat_config.low_region[i] = m_rAWBStatCfg[awbMode].i4AWBXY_LOW[i];
  }

  MUINT32 rCscCCM[9] = {0x200, 0, 0, 0, 0x200, 0, 0, 0, 0x200};  // Bayer
  memcpy(&p->awb_stat_config.csc_ccm, &rCscCCM, sizeof(rCscCCM));

  p->awb_stat_config.acc = 9;
  p->aao_stride = m_AAOStride;
#endif

  if ((m_rAWBStatCfg[awbMode].i4PreGain2R == 0) ||
      (m_rAWBStatCfg[awbMode].i4PreGain2G == 0) ||
      (m_rAWBStatCfg[awbMode].i4PreGain2B == 0)) {
    p->awb_stat_config.pregain2_r = p->awb_stat_config.pregain2_g =
        p->awb_stat_config.pregain2_b = 512;
  } else {
    p->awb_stat_config.pregain2_r = m_rAWBStatCfg[awbMode].i4PreGain2R;
    p->awb_stat_config.pregain2_g = m_rAWBStatCfg[awbMode].i4PreGain2G;
    p->awb_stat_config.pregain2_b = m_rAWBStatCfg[awbMode].i4PreGain2B;
  }

  AWB_LOG_IF(m_i4DgbLog,
      "[%s][AWBStatConfig] stat_en=0x%x(multiexp %d) "
      "WindowNumX/Y=%d/%d PreGainLimitR/G/B=%d/%d/%d "
      "HighThresholdR/G/B=%d/%d/%d LowThresholdR/G/B=%d/%d/%d "
      "ValidDataWidth=%d StatMode=%d hdr_support_en=%d error_ratio=%d "
      "pregain2=%d/%d/%d aaoStride=%d\n",
      __FUNCTION__,
      p->awb_stat_config.stat_en, m_i4MultiExp_Stat_en,
      p->awb_stat_config.windownum_x, p->awb_stat_config.windownum_y,
      p->awb_stat_config.pregainlimit_r,
      p->awb_stat_config.pregainlimit_g,
      p->awb_stat_config.pregainlimit_b,
      p->awb_stat_config.highthreshold_r,
      p->awb_stat_config.highthreshold_g,
      p->awb_stat_config.highthreshold_b,
      p->awb_stat_config.lowthreshold_r,
      p->awb_stat_config.lowthreshold_g,
      p->awb_stat_config.lowthreshold_b,
      p->awb_stat_config.valid_datawidth, p->awb_stat_config.stat_mode,
      p->awb_stat_config.hdr_support_en, p->awb_stat_config.error_ratio,
      p->awb_stat_config.pregain2_r,
      p->awb_stat_config.pregain2_g,
      p->awb_stat_config.pregain2_b,
      p->aao_stride);

  AWB_LOG_IF(
      m_i4DgbLog,
      "[%s][AWBStatConfig] LightSrcHighThresholdR/G/B=%d/%d/%d "
      "LightSrcLowThresholdR/G/B=%d/%d/%d pregain=%d/%d/%d cos=%d sin=%d \n",
      __FUNCTION__,
      p->awb_stat_config.lightsrc_highthreshold_r,
      p->awb_stat_config.lightsrc_highthreshold_g,
      p->awb_stat_config.lightsrc_highthreshold_b,
      p->awb_stat_config.lightsrc_lowthreshold_r,
      p->awb_stat_config.lightsrc_lowthreshold_g,
      p->awb_stat_config.lightsrc_lowthreshold_b,
      p->awb_stat_config.pregain_r,
      p->awb_stat_config.pregain_g,
      p->awb_stat_config.pregain_b,
      p->rot_setting[0], p->rot_setting[1]);

  AWB_LOG_IF(
      m_i4DgbLog,
      "[%s][AWBStatConfig][NVRAM] AWBLightArea(R,L,D,U) "
      "[T]=(%d,%d,%d,%d) [WF]=(%d,%d,%d,%d) [F]=(%d,%d,%d,%d) "
      "[CWF]=(%d,%d,%d,%d) [D]=(%d,%d,%d,%d) [Shade]=(%d,%d,%d,%d) "
      "[DF]=(%d,%d,%d,%d) [Strobe]=(%d,%d,%d,%d)\n",
      __FUNCTION__, p->awb_stat_config.awbxv_win_r[AWB_LIGHT_T],
      p->awb_stat_config.awbxv_win_l[AWB_LIGHT_T],
      p->awb_stat_config.awbxv_win_d[AWB_LIGHT_T],
      p->awb_stat_config.awbxv_win_u[AWB_LIGHT_T],
      p->awb_stat_config.awbxv_win_r[AWB_LIGHT_WF],
      p->awb_stat_config.awbxv_win_l[AWB_LIGHT_WF],
      p->awb_stat_config.awbxv_win_d[AWB_LIGHT_WF],
      p->awb_stat_config.awbxv_win_u[AWB_LIGHT_WF],
      p->awb_stat_config.awbxv_win_r[AWB_LIGHT_F],
      p->awb_stat_config.awbxv_win_l[AWB_LIGHT_F],
      p->awb_stat_config.awbxv_win_d[AWB_LIGHT_F],
      p->awb_stat_config.awbxv_win_u[AWB_LIGHT_F],
      p->awb_stat_config.awbxv_win_r[AWB_LIGHT_CWF],
      p->awb_stat_config.awbxv_win_l[AWB_LIGHT_CWF],
      p->awb_stat_config.awbxv_win_d[AWB_LIGHT_CWF],
      p->awb_stat_config.awbxv_win_u[AWB_LIGHT_CWF],
      p->awb_stat_config.awbxv_win_r[AWB_LIGHT_DAYLIGHT],
      p->awb_stat_config.awbxv_win_l[AWB_LIGHT_DAYLIGHT],
      p->awb_stat_config.awbxv_win_d[AWB_LIGHT_DAYLIGHT],
      p->awb_stat_config.awbxv_win_u[AWB_LIGHT_DAYLIGHT],
      p->awb_stat_config.awbxv_win_r[AWB_LIGHT_SHADE],
      p->awb_stat_config.awbxv_win_l[AWB_LIGHT_SHADE],
      p->awb_stat_config.awbxv_win_d[AWB_LIGHT_SHADE],
      p->awb_stat_config.awbxv_win_u[AWB_LIGHT_SHADE],
      p->awb_stat_config.awbxv_win_r[AWB_LIGHT_DF],
      p->awb_stat_config.awbxv_win_l[AWB_LIGHT_DF],
      p->awb_stat_config.awbxv_win_d[AWB_LIGHT_DF],
      p->awb_stat_config.awbxv_win_u[AWB_LIGHT_DF],
      p->awb_stat_config.awbxv_win_r[AWB_LIGHT_STROBE],
      p->awb_stat_config.awbxv_win_l[AWB_LIGHT_STROBE],
      p->awb_stat_config.awbxv_win_d[AWB_LIGHT_STROBE],
      p->awb_stat_config.awbxv_win_u[AWB_LIGHT_STROBE]);

  // update isp_awb_setting for P1 wb setting
  if (mIsMono) {
    p->isp_awb_setting.gain_r = 512;
    p->isp_awb_setting.gain_g = 512;
    p->isp_awb_setting.gain_b = 512;
  } else {
    p->isp_awb_setting.gain_r = m_ISP_AWBInfo.rpg.i4R;
    p->isp_awb_setting.gain_g = m_ISP_AWBInfo.rpg.i4G;
    p->isp_awb_setting.gain_b = m_ISP_AWBInfo.rpg.i4B;
  }

  AWB_LOG_IF(m_i4DbgCatEnable,
             "[CAT][AWB] sensor_index:%d ResultMono:%d ResultGain_R:%d "
             "ResultGain_G:%d ResultGain_B:%d AdbAWBLock:%d ResultMode:%d\n",
             m_i4SensorIdx, mIsMono,
             m_ISP_AWBInfo.current_awbgain.i4R,
             m_ISP_AWBInfo.current_awbgain.i4G,
             m_ISP_AWBInfo.current_awbgain.i4B, m_bAdbAWBLock, awbMode);

#ifdef MTKCAM_ISP7_DEV
  // update isp_awb_setting
  p->isp_awb_setting.clip = 0xFFFFFF;

  // update wb debug info
  memcpy(&p->debug_info, &m_rAWBOutput.private_info, sizeof(int32_t) * 39);
  memcpy(&(p->awb_isp_info.debug_info), &m_rAWBOutput.private_info,
         sizeof(int32_t) * 39);
#endif

  // get asd info
  p->awb_rgain_x128 = awb_asd_info.awb_rgain_x128;
  p->awb_bgain_x128 = awb_asd_info.awb_bgain_x128;
  p->awb_rgain_d65_x128 = awb_asd_info.awb_rgain_d65_x128;
  p->awb_bgain_d65_x128 = awb_asd_info.awb_bgain_d65_x128;
  p->awb_rgain_cwf_x128 = awb_asd_info.awb_rgain_cwf_x128;
  p->awb_bgain_cwf_x128 = awb_asd_info.awb_bgain_cwf_x128;
  p->awb_stable = awb_asd_info.awb_stable;

  // get standard exif info
  p->std_exif_awb_mode = (m_eAWBMode == LIB3A_AWB_MODE_AUTO) ? 0 : 1;

  switch (m_eAWBMode) {
    case LIB3A_AWB_MODE_DAYLIGHT:
      p->std_exif_light_source = eLightSourceId_Daylight;
      break;
    case LIB3A_AWB_MODE_FLUORESCENT:
      p->std_exif_light_source = eLightSourceId_Fluorescent;
      break;
    case LIB3A_AWB_MODE_CLOUDY_DAYLIGHT:
      p->std_exif_light_source = eLightSourceId_Cloudy;
      break;
    case LIB3A_AWB_MODE_SHADE:
      p->std_exif_light_source = eLightSourceId_Shade;
      break;
    default:
      p->std_exif_light_source = eLightSourceId_Other;
      break;
  }

  // Cache result
  p->cache_enable = m_rAWBOutput.cache_result.enable;
  p->cache_hit = m_rAWBOutput.cache_result.hit;

  // magicnum
  p->req_num_awb_main = m_rAWBOutput.req_num_awb_main;
  p->req_num_aisa_info = m_rAWBOutput.req_num_aisa_info;
  p->req_num_aima_info = m_rAWBOutput.req_num_aima_info;
  p->req_num_aifa_info = m_rAWBOutput.req_num_aifa_info;
  p->req_num_fd_info = m_rAWBOutput.req_num_fd_info;
  p->stt_num_awb = m_rAWBOutput.stt_num_awb;
  p->stt_num_aifa = m_rAWBOutput.stt_num_aifa;
  p->stt_num_fdmap = m_rAWBOutput.stt_num_fdmap;

  // Force read nvram aao block width and height to broadcast
  // when the flow have not done first config.
  if (!m_bAWBConfigDone) {
    AWBAlgo_getParam();
    p->awb_stat_config.windownum_x = m_statParam.i4WindowNumX;
    p->awb_stat_config.windownum_y = m_statParam.i4WindowNumY;
    p->aao_stride = m_AAOStride;
    AWB_LOG_LV(AWB_LOG_LV0,
        "[%s][AWBStatConfig] Force read WindowNumX/Y=%d/%d aaoStride=%d "
        "before Config!\n",
        __FUNCTION__, p->awb_stat_config.windownum_x,
        p->awb_stat_config.windownum_y, p->aao_stride);
  }

  // For RGBW Setting
  p->isp_awb_setting_w.gain_r = 512;
  p->isp_awb_setting_w.gain_g = 512;
  p->isp_awb_setting_w.gain_b = 512;
  p->isp_awb_setting_w.clip = 0xFFFFFF;
  memset(&p->debug_info_w, 0, sizeof(int32_t) * 39);
  memset(&(p->awb_isp_info.debug_info_w), 0, sizeof(int32_t) * 39);
  memcpy(&(p->awb_stat_config_w), &(p->awb_stat_config),
      sizeof(mtk_cam_uapi_awb_param));

  // AIAWB NDD Dump, ISP7 not support
  p->ga_buf = NULL;
  p->ga_bufsize = 0;

  AWB_LOG_LV(AWB_LOG_LV1,
      "[%s][%d]stat_en=0x%x(multiexp %d) MagicNum(%d) "
      "WindowNumX/Y=%d/%d awb_state(%d) awb_enable(%d,%d) "
      "isp_awb_setting_gain(%d/%d/%d) RPG(%d/%d/%d) PGN(%d/%d/%d) "
      "[ASD info]stable(%d) "
      "x128(%d/%d) d65_x128(%d/%d) cwf_x128(%d/%d) "
      "[std_exif]awbMode(%d) lightsrc(%d) "
      "[Postgain2] high(%d/%d/%d) med(%d/%d/%d) low(%d/%d/%d) "
      "[CCT area] med(%d,%d,%d,%d) low(%d,%d,%d,%d) "
      "[HDR WB] en(%d) mode(%d) gain1(%d/%d/%d) gain2(%d/%d/%d) p(%d/%d) "
      "[Cache] en/hit(%d/%d) adbAIMADisable(%d)\n",
      __FUNCTION__, m_i4SensorIdx,
      p->awb_stat_config.stat_en, m_i4MultiExp_Stat_en, m_i4MagicNum,
      p->awb_stat_config.windownum_x, p->awb_stat_config.windownum_y,
      p->awb_state, p->awb_enable, p->wb_enable,
      p->isp_awb_setting.gain_r, p->isp_awb_setting.gain_g,
      p->isp_awb_setting.gain_b,
      p->awb_isp_info.rpg.i4R, p->awb_isp_info.rpg.i4G,
      p->awb_isp_info.rpg.i4B,
      p->awb_isp_info.pgn.i4R, p->awb_isp_info.pgn.i4G,
      p->awb_isp_info.pgn.i4B,
      p->awb_stable, p->awb_rgain_x128,
      p->awb_bgain_x128, p->awb_rgain_d65_x128, p->awb_bgain_d65_x128,
      p->awb_rgain_cwf_x128, p->awb_bgain_cwf_x128, p->std_exif_awb_mode,
      p->std_exif_light_source,
      p->awb_stat_config.postgain2_hi_r, p->awb_stat_config.postgain2_hi_g,
      p->awb_stat_config.postgain2_hi_b, p->awb_stat_config.postgain2_med_r,
      p->awb_stat_config.postgain2_med_g, p->awb_stat_config.postgain2_med_b,
      p->awb_stat_config.postgain2_low_r, p->awb_stat_config.postgain2_low_g,
      p->awb_stat_config.postgain2_low_b,
      p->awb_stat_config.med_region[0], p->awb_stat_config.med_region[1],
      p->awb_stat_config.med_region[2], p->awb_stat_config.med_region[3],
      p->awb_stat_config.low_region[0], p->awb_stat_config.low_region[1],
      p->awb_stat_config.low_region[2], p->awb_stat_config.low_region[3],
      p->awb_isp_info.debug_info[0], p->awb_isp_info.debug_info[1],
      p->awb_isp_info.debug_info[2], p->awb_isp_info.debug_info[3],
      p->awb_isp_info.debug_info[4], p->awb_isp_info.debug_info[8],
      p->awb_isp_info.debug_info[9], p->awb_isp_info.debug_info[10],
      p->awb_isp_info.debug_info[20], p->awb_isp_info.debug_info[21],
      p->cache_enable, p->cache_hit, m_adbAIMADisable);

  return MTRUE;
}

MBOOL AwbMgr::AWBCtrl(EAWBctrl_enum cmd, void* p_in, void* p_out) {
  AWB_LOG_IF(m_i4DgbLog, "[%s][%d] EAWBctrl_enum(%d)", __FUNCTION__,
    m_i4SensorIdx, cmd);

  switch (cmd) {
    case E_AWBCTRL_SET_AWBSTATINFO:  // setAWBStatInfo
      setAWBStatInfo(*reinterpret_cast<awb_stat_info_t*>(p_in));
      break;
    case E_AWBCTRL_GET_AWBSTATINFO:
      // getAWBStatInfo(MINT32 i4SensorDev, AWB_STAT_INFO_T& rAWBStatInfo)
      getAWBStatInfo(*reinterpret_cast<awb_stat_info_t*>(p_out));
      break;
    case E_AWBCTRL_SET_POSTGAINLOCK:
      setPostgainLock(*reinterpret_cast<MBOOL*>(p_in));
      break;
    case E_AWBCTRL_GET_AWBOUTPUT:
      // ++ AWB Sync
      getAWBOutput(*reinterpret_cast<awb_output_sync_t*>(p_out));
      // ++ AWB Sync end
      break;
    case E_AWBCTRL_GET_AWBPARENTSTAT: {
      awb_output_t* awb_output = reinterpret_cast<awb_output_t*>(p_out);
      getAWBParentStat(&awb_output->awb_sync_input_n3d.rAwbParentStatBlk[0][0],
                       &awb_output->awb_sync_input_n3d.ParentBlkNumX,
                       &awb_output->awb_sync_input_n3d.ParentBlkNumY);
    } break;
    case E_AWBCTRL_GET_AAOCONFIG:
      getAAOConfig(*(reinterpret_cast<AWB_AAO_CONFIG_Param_T*>(p_out)));
      break;
    case E_AWBCTRL_GET_SYNCINFO:
      getSyncInfo(*(reinterpret_cast<awb_output_sync_t*>(p_out)));
      break;
    case E_AWBCTRL_GET_MOCKMODEAAOCONFIG:
      getAWBMockModeAAInfo(
                   *(reinterpret_cast<mtk_cam_uapi_awb_param*>(p_out)));
      break;
    case E_AWBCTRL_SET_APPLYAWB:
      // ++ AWB Sync
      applyAWB(*(reinterpret_cast<AWB_SYNC_OUTPUT_N3D_IF_T*>(p_in)));
      // ++ AWB Sync end
      break;
    // flash awb
    case E_AWBCTRL_BACKUP:
      backup();
      break;
    case E_AWBCTRL_RESTORE:
      restore();
      break;
    case E_AWBCTRL_SET_MULTISTAT:
      m_i4AIshutter = 1;
      if (m_i4HDRWB_method == 2) {
        setMultiStat(*(reinterpret_cast<awb_calc_info_t*>(p_in)));
      }
      break;
    case E_AWBCTRL_DO_MULTIWB:
      if ((m_i4HDRWB_method == 2) && (m_i4DoMultiWB == 1)) {
         doMultiWB(*(reinterpret_cast<awb_calc_info_t*>(p_in)));
      }
      break;
    case E_AWBCTRL_SET_AIAWB:
      setManualAIAWB(*reinterpret_cast<AIAWB_MANUAL_CTRL_T*>(p_in));
      break;
    case E_AWBCTRL_REMAP_MULTIWB:
      remapMultiWB(reinterpret_cast<multiwb_remap_in_t*>(p_in),
                   reinterpret_cast<multiwb_remap_out_t*>(p_out));
      break;
    case E_AWBCTRL_RESET_MULTISTAT:
      resetMultiStat();
      break;
    case E_AWBCTRL_AI_INIT:
      AIAWB_init();
      break;
    case E_AWBCTRL_GET_AWBTHREAD_STATUS: {
      int32_t *p_status = reinterpret_cast<int32_t*>(p_out);
      *p_status = m_i4CalcStatus;
    } break;
    case E_AWBCTRL_GET_AIGAINIT_STATUS: {
      int32_t *p_status = reinterpret_cast<int32_t*>(p_out);
      *p_status = m_i4GA_init;
    } break;
    case E_AWBCTRL_GET_MOCKMODE_STATUS: {
      int32_t *p_status = reinterpret_cast<int32_t*>(p_out);
      if (*p_status == 0) {
        if ((m_statParam.i4WindowNumX * m_statParam.i4WindowNumY) == 0) {
          *p_status = 1;
          AWB_LOGE("i4WindowNum(%d/%d) Changed to mock mode",
            m_statParam.i4WindowNumX, m_statParam.i4WindowNumY);
        } else {
          *p_status = 0;
        }
      }
    } break;
    default:
      break;
  }

  return MTRUE;
}

MBOOL AwbMgr::GetOTPdata(awb_camcal_data_t camcal_data) {
  mGainSetNum = 0;

  if ((camcal_data.gold_gain_high.i4R == 0) ||
      (camcal_data.gold_gain_high.i4G == 0) ||
      (camcal_data.gold_gain_high.i4B == 0) ||
      (camcal_data.unit_gain_high.i4R == 0) ||
      (camcal_data.unit_gain_high.i4G == 0) ||
      (camcal_data.unit_gain_high.i4B == 0)) {
    mGoldenGain1.i4R = mGoldenGain2.i4R = mGoldenGain3.i4R = mGoldenGain1.i4G =
        mGoldenGain2.i4G = mGoldenGain3.i4G = mGoldenGain1.i4B =
            mGoldenGain2.i4B = mGoldenGain3.i4B = mUnitGain1.i4R =
                mUnitGain2.i4R = mUnitGain3.i4R = mUnitGain1.i4G =
                    mUnitGain2.i4G = mUnitGain3.i4G = mUnitGain1.i4B =
                        mUnitGain2.i4B = mUnitGain3.i4B = 512;
  } else {
    mGoldenGain1.i4R = mGoldenGain2.i4R = mGoldenGain3.i4R =
        static_cast<MINT32>(camcal_data.gold_gain_high.i4R);
    mGoldenGain1.i4G = mGoldenGain2.i4G = mGoldenGain3.i4G =
        static_cast<MINT32>(camcal_data.gold_gain_high.i4G);
    mGoldenGain1.i4B = mGoldenGain2.i4B = mGoldenGain3.i4B =
        static_cast<MINT32>(camcal_data.gold_gain_high.i4B);
    mUnitGain1.i4R = mUnitGain2.i4R = mUnitGain3.i4R =
        static_cast<MINT32>(camcal_data.unit_gain_high.i4R);
    mUnitGain1.i4G = mUnitGain2.i4G = mUnitGain3.i4G =
        static_cast<MINT32>(camcal_data.unit_gain_high.i4G);
    mUnitGain1.i4B = mUnitGain2.i4B = mUnitGain3.i4B =
        static_cast<MINT32>(camcal_data.unit_gain_high.i4B);
  }

  mGainSetNum = 1;

  mPostGain2_hi.i4R = mPostGain2_med.i4R = mPostGain2_low.i4R =
      mUnitGain1.i4R * 512 / mGoldenGain1.i4R;
  mPostGain2_hi.i4G = mPostGain2_med.i4G = mPostGain2_low.i4G =
      mUnitGain1.i4G * 512 / mGoldenGain1.i4G;
  mPostGain2_hi.i4B = mPostGain2_med.i4B = mPostGain2_low.i4B =
      mUnitGain1.i4B * 512 / mGoldenGain1.i4B;

  if (camcal_data.gain_set_num == 2) {
    mGoldenGain2.i4R = static_cast<MINT32>(camcal_data.gold_gain_low.i4R);
    mGoldenGain2.i4G = static_cast<MINT32>(camcal_data.gold_gain_low.i4G);
    mGoldenGain2.i4B = static_cast<MINT32>(camcal_data.gold_gain_low.i4B);
    mUnitGain2.i4R = static_cast<MINT32>(camcal_data.unit_gain_low.i4R);
    mUnitGain2.i4G = static_cast<MINT32>(camcal_data.unit_gain_low.i4G);
    mUnitGain2.i4B = static_cast<MINT32>(camcal_data.unit_gain_low.i4B);

    mPostGain2_low.i4R = mUnitGain2.i4R * 512 / mGoldenGain2.i4R;
    mPostGain2_low.i4G = mUnitGain2.i4G * 512 / mGoldenGain2.i4G;
    mPostGain2_low.i4B = mUnitGain2.i4B * 512 / mGoldenGain2.i4B;

    mPostGain2_med.i4R = (mPostGain2_hi.i4R + mPostGain2_low.i4R) / 2;
    mPostGain2_med.i4G = (mPostGain2_hi.i4G + mPostGain2_low.i4G) / 2;
    mPostGain2_med.i4B = (mPostGain2_hi.i4B + mPostGain2_low.i4B) / 2;

    mGainSetNum = 2;
  }

  if (camcal_data.gain_set_num == 3) {
    mGoldenGain2.i4R = static_cast<MINT32>(camcal_data.gold_gain_mid.i4R);
    mGoldenGain2.i4G = static_cast<MINT32>(camcal_data.gold_gain_mid.i4G);
    mGoldenGain2.i4B = static_cast<MINT32>(camcal_data.gold_gain_mid.i4B);
    mUnitGain2.i4R = static_cast<MINT32>(camcal_data.unit_gain_mid.i4R);
    mUnitGain2.i4G = static_cast<MINT32>(camcal_data.unit_gain_mid.i4G);
    mUnitGain2.i4B = static_cast<MINT32>(camcal_data.unit_gain_mid.i4B);
    mGoldenGain3.i4R = static_cast<MINT32>(camcal_data.gold_gain_low.i4R);
    mGoldenGain3.i4G = static_cast<MINT32>(camcal_data.gold_gain_low.i4G);
    mGoldenGain3.i4B = static_cast<MINT32>(camcal_data.gold_gain_low.i4B);
    mUnitGain3.i4R = static_cast<MINT32>(camcal_data.unit_gain_low.i4R);
    mUnitGain3.i4G = static_cast<MINT32>(camcal_data.unit_gain_low.i4G);
    mUnitGain3.i4B = static_cast<MINT32>(camcal_data.unit_gain_low.i4B);
    mPostGain2_med.i4R = mUnitGain2.i4R * 512 / mGoldenGain2.i4R;
    mPostGain2_med.i4G = mUnitGain2.i4G * 512 / mGoldenGain2.i4G;
    mPostGain2_med.i4B = mUnitGain2.i4B * 512 / mGoldenGain2.i4B;
    mPostGain2_low.i4R = mUnitGain3.i4R * 512 / mGoldenGain3.i4R;
    mPostGain2_low.i4G = mUnitGain3.i4G * 512 / mGoldenGain3.i4G;
    mPostGain2_low.i4B = mUnitGain3.i4B * 512 / mGoldenGain3.i4B;
    mGainSetNum = 3;
  }

  // Test OTP flow for precheck
  int32_t m_setOTP = 0;
  getPropInt("vendor.debug.awb_mgr.setOTP", &m_setOTP, 0);
  if (m_setOTP == 1) {
    getPropInt("vendor.debug.awb_mgr.setOTPgainR", &mUnitGain1.i4R, 0);
    getPropInt("vendor.debug.awb_mgr.setOTPgainG", &mUnitGain1.i4G, 0);
    getPropInt("vendor.debug.awb_mgr.setOTPgainB", &mUnitGain1.i4B, 0);

    getPropInt("vendor.debug.awb_mgr.setOTPgainR_mid", &mUnitGain2.i4R, 0);
    getPropInt("vendor.debug.awb_mgr.setOTPgainG_mid", &mUnitGain2.i4G, 0);
    getPropInt("vendor.debug.awb_mgr.setOTPgainB_mid", &mUnitGain2.i4B, 0);

    getPropInt("vendor.debug.awb_mgr.setOTPgainR_low", &mUnitGain3.i4R, 0);
    getPropInt("vendor.debug.awb_mgr.setOTPgainG_low", &mUnitGain3.i4G, 0);
    getPropInt("vendor.debug.awb_mgr.setOTPgainB_low", &mUnitGain3.i4B, 0);

    mPostGain2_hi.i4R = mUnitGain1.i4R * 512 / mGoldenGain1.i4R;
    mPostGain2_hi.i4G = mUnitGain1.i4G * 512 / mGoldenGain1.i4G;
    mPostGain2_hi.i4B = mUnitGain1.i4B * 512 / mGoldenGain1.i4B;
    mPostGain2_med.i4R = mUnitGain2.i4R * 512 / mGoldenGain2.i4R;
    mPostGain2_med.i4G = mUnitGain2.i4G * 512 / mGoldenGain2.i4G;
    mPostGain2_med.i4B = mUnitGain2.i4B * 512 / mGoldenGain2.i4B;
    mPostGain2_low.i4R = mUnitGain3.i4R * 512 / mGoldenGain3.i4R;
    mPostGain2_low.i4G = mUnitGain3.i4G * 512 / mGoldenGain3.i4G;
    mPostGain2_low.i4B = mUnitGain3.i4B * 512 / mGoldenGain3.i4B;
  }

  AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] mGoldenGain1 R/G/B = %d/%d/%d, mUnitGain1 R/G/B = %d/%d/%d "
      "[Postgain2] mGainSetNum(%d) high %d/%d/%d, med %d/%d/%d, low %d/%d/%d",
      __FUNCTION__, m_i4SensorIdx, mGoldenGain1.i4R, mGoldenGain1.i4G,
      mGoldenGain1.i4B, mUnitGain1.i4R, mUnitGain1.i4G, mUnitGain1.i4B,
      mGainSetNum, mPostGain2_hi.i4R, mPostGain2_hi.i4G, mPostGain2_hi.i4B,
      mPostGain2_med.i4R, mPostGain2_med.i4G, mPostGain2_med.i4B,
      mPostGain2_low.i4R, mPostGain2_low.i4G, mPostGain2_low.i4B);

  AWB_LOG_IF(m_i4DbgCatEnable, "[CAT][AWB] sensor_index:%d OTPGainNum:%d "
      "GoldenH_R:%d GoldenH_G:%d GoldenH_B:%d GoldenM_R:%d GoldenM_G:%d "
      "GoldenM_B:%d GoldenL_R:%d GoldenL_G:%d GoldenL_B:%d UnitH_R:%d "
      "UnitH_G:%d UnitH_B:%d UnitM_R:%d UnitM_G:%d UnitM_B:%d UnitL_R:%d "
      "UnitL_G:%d UnitL_B:%d\n", m_i4SensorIdx, mGainSetNum,
      mGoldenGain1.i4R, mGoldenGain1.i4G, mGoldenGain1.i4B, mGoldenGain2.i4R,
      mGoldenGain2.i4G, mGoldenGain2.i4B, mGoldenGain3.i4R, mGoldenGain3.i4G,
      mGoldenGain3.i4B, mUnitGain1.i4R, mUnitGain1.i4G, mUnitGain1.i4B,
      mUnitGain2.i4R, mUnitGain2.i4G, mUnitGain2.i4B, mUnitGain3.i4R,
      mUnitGain3.i4G, mUnitGain3.i4B);

  return MTRUE;
}

MBOOL AwbMgr::setAEPreGain2(AWB_GAIN_T& rPreGain2) {
  MUINT32 awbMode = (MUINT32)m_eAWBMode;

  if (awbMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] m_eAWBMode is incorrect : %d ",
      __FUNCTION__, m_i4SensorIdx, m_eAWBMode);
  }
  if (mIsMono) {
    rPreGain2.i4R = 512;
    rPreGain2.i4G = 512;
    rPreGain2.i4B = 512;
  }

  m_rAWBStatCfg[awbMode].i4PreGain2R = rPreGain2.i4R;
  m_rAWBStatCfg[awbMode].i4PreGain2G = rPreGain2.i4G;
  m_rAWBStatCfg[awbMode].i4PreGain2B = rPreGain2.i4B;

  AWB_LOG_IF(m_i4DgbLog, "[%s] i4PreGain2: %d/%d/%d \n", __FUNCTION__,
             m_rAWBStatCfg[awbMode].i4PreGain2R,
             m_rAWBStatCfg[awbMode].i4PreGain2G,
             m_rAWBStatCfg[awbMode].i4PreGain2B);

  return MTRUE;
}

MBOOL AwbMgr::setIspAwbInfo(MINT32 const i4SensorIdx, AWB_INFO_T& rAWBInfo) {
  CAM_TRACE_CALL();
  if (mIsMono) {
    m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
        rAWBInfo.rCurrentAWBGain.i4R = 512;
    m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
        rAWBInfo.rCurrentAWBGain.i4G = 512;
    m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
        rAWBInfo.rCurrentAWBGain.i4B = 512;
    AWB_LOG_LV(AWB_LOG_LV0, "[%s] MONO Sensor GAIN512", __FUNCTION__);
  }

  setAWBInfo(rAWBInfo);
  getASDInfo(awb_asd_info);

  AWB_LOG_IF(m_i4DgbLog,
    "[%s][%d] awb_gain: %d/%d/%d, PreGain1: %d/%d/%d, RPG: "
    "%d/%d/%d, PGN: %d/%d/%d, bAWBLock: %d (m_bAWBLock:%d, m_eAWBMode:%d)\n",
    __FUNCTION__, m_i4SensorIdx, rAWBInfo.rCurrentAWBGain.i4R,
    rAWBInfo.rCurrentAWBGain.i4G, rAWBInfo.rCurrentAWBGain.i4B,
    rAWBInfo.rPregain1.i4R, rAWBInfo.rPregain1.i4G, rAWBInfo.rPregain1.i4B,
    m_ISP_AWBInfo.rpg.i4R, m_ISP_AWBInfo.rpg.i4G, m_ISP_AWBInfo.rpg.i4B,
    m_ISP_AWBInfo.pgn.i4R, m_ISP_AWBInfo.pgn.i4G, m_ISP_AWBInfo.pgn.i4B,
    rAWBInfo.awb_lock, m_bAWBLock, m_eAWBMode);

  // Calculate postgain and update config
  m_Postgain.i4R = rAWBInfo.rPregain1.i4R;
  m_Postgain.i4G = rAWBInfo.rPregain1.i4G;
  m_Postgain.i4B = rAWBInfo.rPregain1.i4B;
  setPostgain(m_Postgain);

  // Set AWB gain to sensor for MVHDR sensor
  strSensorAWBGain rSensorAWBGain = {512, 512, 512, 512};
  if ((m_eAETargetMode == AE_MODE_MVHDR_TARGET) ||
      (m_eAETargetMode == AE_MODE_4CELL_MVHDR_TARGET)) {
    rSensorAWBGain.u4R = rAWBInfo.rCurrentAWBGain.i4R;
    rSensorAWBGain.u4GR = rAWBInfo.rCurrentAWBGain.i4G;
    rSensorAWBGain.u4GB = rAWBInfo.rCurrentAWBGain.i4G;
    rSensorAWBGain.u4B = rAWBInfo.rCurrentAWBGain.i4B;
  }

  AWB_LOG_IF(m_i4DgbLog,
             "[%s] m_Postgain: %d/%d/%d, m_eAETargetMode: %d, "
             "rSensorAWBGain: %d/%d/%d/%d \n",
             __FUNCTION__, m_Postgain.i4R, m_Postgain.i4G, m_Postgain.i4B,
             m_eAETargetMode, rSensorAWBGain.u4R, rSensorAWBGain.u4GR,
             rSensorAWBGain.u4GB, rSensorAWBGain.u4B);

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::setAWBMode(MINT32 i4NewAWBMode) {
  lib3a_awb_mode_t eNewAWBMode;

  switch (i4NewAWBMode) {
    case MTK_CONTROL_AWB_MODE_OFF:  // Off
      eNewAWBMode = LIB3A_AWB_MODE_OFF;
      break;
    case MTK_CONTROL_AWB_MODE_AUTO:  // Auto
      eNewAWBMode = LIB3A_AWB_MODE_AUTO;
      break;
    case MTK_CONTROL_AWB_MODE_DAYLIGHT:  // Daylight
      eNewAWBMode = LIB3A_AWB_MODE_DAYLIGHT;
      break;
    case MTK_CONTROL_AWB_MODE_CLOUDY_DAYLIGHT:  // Cloudy daylight
      eNewAWBMode = LIB3A_AWB_MODE_CLOUDY_DAYLIGHT;
      break;
    case MTK_CONTROL_AWB_MODE_SHADE:  // Shade
      eNewAWBMode = LIB3A_AWB_MODE_SHADE;
      break;
    case MTK_CONTROL_AWB_MODE_TWILIGHT:  // Twilight
      eNewAWBMode = LIB3A_AWB_MODE_TWILIGHT;
      break;
    case MTK_CONTROL_AWB_MODE_FLUORESCENT:  // Fluorescent
      eNewAWBMode = LIB3A_AWB_MODE_FLUORESCENT;
      break;
    case MTK_CONTROL_AWB_MODE_WARM_FLUORESCENT:  // Warm fluorescent
      eNewAWBMode = LIB3A_AWB_MODE_WARM_FLUORESCENT;
      break;
    case MTK_CONTROL_AWB_MODE_INCANDESCENT:  // Incandescent
      eNewAWBMode = LIB3A_AWB_MODE_INCANDESCENT;
      break;
    case MTK_CONTROL_AWB_MODE_GRAYWORLD:  // Grayword
      eNewAWBMode = LIB3A_AWB_MODE_GRAYWORLD;
      break;
    case MTK_CONTROL_AWB_MODE_MWB:
      eNewAWBMode = LIB3A_AWB_MODE_MWB;
      break;
    default:
      AWB_LOG_LV(AWB_LOG_LV0, "E_AWB_UNSUPPORT_MODE: %d\n", i4NewAWBMode);
      return (MFALSE);
      break;
  }

  if (m_eAWBMode != eNewAWBMode) {
    m_eAWBMode = eNewAWBMode;
    m_bAWBModeChanged = MTRUE;

    // reset AWB state
    m_awb_state = MTK_CONTROL_AWB_STATE_INACTIVE;
    /*
    if (m_eAWBMode == LIB3A_AWB_MODE_AUTO)
        m_pAwbStateMgr->reset(eState_InactiveAuto);
    else
        m_pAwbStateMgr->reset(eState_InactiveNotAuto);
    */

    AWB_LOG_LV(AWB_LOG_LV0, "[algo] m_eAWBMode: %d\n", m_eAWBMode);
  }

  m_rAWBOutput.rAWBInfo.awb_lock =
      (m_bAWBLock || (m_eAWBMode == LIB3A_AWB_MODE_OFF));
  if (m_rAWBOutput.rAWBInfo.awb_lock) {
    // Assign RPG/PGN
    m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
    m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
    m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
    setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);
  }

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32 AwbMgr::getAWBMode() const {
  return static_cast<MINT32>(m_eAWBMode);
}

/*
MINT32 AwbMgr::getSensorMode() const
{
    return static_cast<MINT32>(m_u4SensorMode);
}
*/
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::setStrobeMode(MINT32 i4NewStrobeMode) {
  if ((i4NewStrobeMode < AWB_STROBE_MODE_ON) ||
      (i4NewStrobeMode > AWB_STROBE_MODE_OFF)) {
    AWB_LOG_LV(AWB_LOG_LV0, "Unsupport strobe mode: %d\n", i4NewStrobeMode);
    return MFALSE;
  }

  if (m_i4StrobeMode != i4NewStrobeMode) {
    m_i4StrobeMode = i4NewStrobeMode;
    m_bStrobeModeChanged = MTRUE;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] m_i4StrobeMode: %d\n", __FUNCTION__, m_i4SensorIdx,
      m_i4StrobeMode);
  }

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL AwbMgr::setAWBLock(MBOOL bAWBLock) {
  AWB_LOG_IF(m_i4DgbLog, "[%d] bAWBLock: %d\n", m_i4SensorIdx, bAWBLock);

  if (m_bAWBLock != bAWBLock) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%d] m_bAWBLock(%d) -> bAWBLock(%d)\n", m_i4SensorIdx, m_bAWBLock,
      bAWBLock);

    if (bAWBLock) {  // AWB lock
      m_bAWBLock = MTRUE;
      m_bOneShotAWB = MTRUE;
      m_awb_state = MTK_CONTROL_AWB_STATE_LOCKED;
    } else {  // AWB unlock
      m_bAWBLock = MFALSE;
      m_awb_state = MTK_CONTROL_AWB_STATE_INACTIVE;
    }
  }

  m_rAWBOutput.rAWBInfo.awb_lock = m_bAWBLock;
  if (m_rAWBOutput.rAWBInfo.awb_lock) {
    // Assign RPG/PGN
    m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
    m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
    m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
    setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);
  }

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL AwbMgr::enableAWB() {
  m_bEnableAWB = MTRUE;

  AWB_LOG_LV(AWB_LOG_LV0, "[%d] enableAWB()\n", m_i4SensorIdx);

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL AwbMgr::disableAWB() {
  m_bEnableAWB = MFALSE;

  AWB_LOG_LV(AWB_LOG_LV0, "[%d] disableAWB()\n", m_i4SensorIdx);

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AwbMgr::backup() {
  mBackupGain.i4R = m_ISP_AWBInfo.rpg.i4R;
  mBackupGain.i4G = m_ISP_AWBInfo.rpg.i4G;
  mBackupGain.i4B = m_ISP_AWBInfo.rpg.i4B;
  memcpy(&m_BackupDebugInfo, &m_rAWBOutput.private_info,
    sizeof(int32_t) * 39);

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] AWB(%d/%d/%d) [HDR WB] en(%d) mode(%d) gain1(%d/%d/%d) "
    "gain2(%d/%d/%d) p(%d/%d)", __FUNCTION__, m_i4SensorIdx,
    mBackupGain.i4R, mBackupGain.i4G, mBackupGain.i4B, m_BackupDebugInfo[0],
    m_BackupDebugInfo[1], m_BackupDebugInfo[2], m_BackupDebugInfo[3],
    m_BackupDebugInfo[4], m_BackupDebugInfo[8], m_BackupDebugInfo[9],
    m_BackupDebugInfo[10], m_BackupDebugInfo[20], m_BackupDebugInfo[21]);

  return MTRUE;
}

MRESULT AwbMgr::restore() {
  m_rAWBOutput.rPreviewAWBGain = mBackupGain;
  m_rAWBOutput.rAWBInfo.rCurrentAWBGain = mBackupGain;
  memcpy(&m_rAWBOutput.private_info, &m_BackupDebugInfo, sizeof(int32_t) * 39);

  // Assign RPG
  m_ISP_AWBInfo.current_awbgain.i4R = m_ISP_AWBInfo.rpg.i4R =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
  m_ISP_AWBInfo.current_awbgain.i4G = m_ISP_AWBInfo.rpg.i4G =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
  m_ISP_AWBInfo.current_awbgain.i4B = m_ISP_AWBInfo.rpg.i4B =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
  memcpy(&m_ISP_AWBInfo.debug_info, &m_BackupDebugInfo, sizeof(int32_t) * 39);
  setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);

  // skip 3 frames including restore frame for flash restore
  m_bSkipOneFrame = 3;

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] AWB(%d/%d/%d) [HDR WB] en(%d) mode(%d) gain1(%d/%d/%d) "
    "gain2(%d/%d/%d) p(%d/%d)", __FUNCTION__, m_i4SensorIdx,
    m_ISP_AWBInfo.rpg.i4R, m_ISP_AWBInfo.rpg.i4G, m_ISP_AWBInfo.rpg.i4B,
    m_ISP_AWBInfo.debug_info[0], m_ISP_AWBInfo.debug_info[1],
    m_ISP_AWBInfo.debug_info[2], m_ISP_AWBInfo.debug_info[3],
    m_ISP_AWBInfo.debug_info[4], m_ISP_AWBInfo.debug_info[8],
    m_ISP_AWBInfo.debug_info[9], m_ISP_AWBInfo.debug_info[10],
    m_ISP_AWBInfo.debug_info[20], m_ISP_AWBInfo.debug_info[21]);

  return MTRUE;
}
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::setAWBStatCropRegion(MINT32 i4SensorMode,
                                   MINT32 i4CropOffsetX,
                                   MINT32 i4CropOffsetY,
                                   MINT32 i4CropRegionWidth,
                                   MINT32 i4CropRegionHeight) {
  m_rAWBWindowConfig.bNeedCrop = MTRUE;
  m_rAWBWindowConfig.i4CropOffsetX = i4CropOffsetX;
  m_rAWBWindowConfig.i4CropOffsetY = i4CropOffsetY;
  m_rAWBWindowConfig.i4CropRegionWidth = i4CropRegionWidth;
  m_rAWBWindowConfig.i4CropRegionHeight = i4CropRegionHeight;

  AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] i4SensorMode = %d, bNeedCrop = %d, i4CropOffsetX = %d, "
      "i4CropOffsetY = %d, i4CropRegionWidth = %d, i4CropRegionHeight = %d",
      __FUNCTION__, m_i4SensorIdx, i4SensorMode, m_rAWBWindowConfig.bNeedCrop,
      m_rAWBWindowConfig.i4CropOffsetX, m_rAWBWindowConfig.i4CropOffsetY,
      m_rAWBWindowConfig.i4CropRegionWidth,
      m_rAWBWindowConfig.i4CropRegionHeight);

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL AwbMgr::DoCalculation(const awb_calc_info_t& awb_calc_info) {
  m_sp = awb_calc_info.sp;
  // m_fs_sp = awb_calc_info.fs_sp;

  if (m_i4AIshutter == 1) {  // skip AWB
    m_sp = NULL;
    m_fs_sp = NULL;
    m_i4MagicNum = awb_calc_info.magic_num;
    m_i4CalcStatus = AWB_CALCULATE_DONE;
    return MTRUE;
  } else {
    // m_sp = awb_calc_info.sp;
    m_i4DoMultiWB = 0;
  }
  m_i4CalcStatus = AWB_CALCULATE_START;

  // check oneshot or smooth for flash
  if (awb_calc_info.flash_oneshot > 0) {
    if (awb_calc_info.flash_oneshot == 1) {
      m_i4flash_oneshot = 1;
      AWB_LOG_LV(AWB_LOG_LV0,
        "[%s] change to oneshot for flash ", __FUNCTION__);
    } else if (awb_calc_info.flash_oneshot == 2) {
      m_i4flash_oneshot = 0;
      AWB_LOG_LV(AWB_LOG_LV0,
        "[%s] change to smooth for flash ", __FUNCTION__);
    }
  }

  MUINT32 awbMode = (MUINT32)m_eAWBMode;
  if (awbMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_eAWBMode is incorrect : %d ", __FUNCTION__, m_eAWBMode);
  }

  m_AWBLTMInfo.u4GlobalLtmCT = 0;  // awb_calc_info.global_ltm_ct;
  m_AWBLTMInfo.u4GlobalLtmTP = 0;  // awb_calc_info.global_ltm_tp;
  m_AWBLTMInfo.u4LtmMode = 0;  // awb_calc_info.ltm_mode;
  if ((mAaoW != awb_calc_info.aao_width) ||
      (mAaoH != awb_calc_info.aao_height) || (m_bNeedUpdateParam == MTRUE)) {
    mAaoW = awb_calc_info.aao_width;
    mAaoH = awb_calc_info.aao_height;
    m_bOneShotAWB = MTRUE;  // Parameter Change
    setAWBConfig(mAaoW, mAaoH);
    AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[awbMode], mAaoW, mAaoH);
  }

  m_scene_lv = awb_calc_info.scene_lv;

  // check AISA / AIMA is enable or not during preview
  if (m_i4AISARuntimeEnable != awb_calc_info.ai3a_output.sa_output.sa_enable) {
    m_i4AISARuntimeEnable = awb_calc_info.ai3a_output.sa_output.sa_enable;
    AWBAlgo_setSaEnable(m_i4AISARuntimeEnable);
  }

  if (m_i4AIMARuntimeEnable != awb_calc_info.ai3a_output.ga_output.ga_enable) {
    m_i4AIMARuntimeEnable = awb_calc_info.ai3a_output.ga_output.ga_enable;
    AWBAlgo_setGaEnable(m_i4AIMARuntimeEnable);
  }

  if (m_i4AIFSRuntimeEnable != awb_calc_info.ai3a_output.fs_output.fs_enable) {
    m_i4AIFSRuntimeEnable = awb_calc_info.ai3a_output.fs_output.fs_enable;
    AWBAlgo_setFsEnable(m_i4AIFSRuntimeEnable);
  }

  // dump AAO
  if (m_bDumpAAOenable) {
    static MUINT32 count = 0;
    char fileName[FILE_NAME_SIZE];
    char folderName[FILE_NAME_SIZE];

    strncpy(folderName, "/data/vendor/camera_dump/aao", FILE_NAME_SIZE);
    MINT32 n = snprintf(fileName, sizeof(fileName),
             "/data/vendor/camera_dump/aao/aao_%d_%d.raw",
             awb_calc_info.magic_num, count++);
    if (n >= 0) {
      if (dumpBuf(fileName, folderName, (awb_calc_info.aao_buf),
                  32 * 128 * 128)) {
        AWB_LOG_LV(AWB_LOG_LV0, "[dump aao] %s\n", fileName);
      }
    } else {
      AWB_LOG_LV(AWB_LOG_LV0, "[dump aao snprintf error]\n");
    }
  }

  AWB_HDR_INFO_T hdr_info = { 0 };
  setAETargetMode((eAETargetMODE)m_eAETargetMode, m_i4ValidExpNum);
  hdr_info.u4HdrRatio = awb_calc_info.hdr_ratio;
  setHDRInfo(hdr_info);

  getPropInt("vendor.debug.awb_mgr.lock", &m_bAdbAWBLock, 0);
  m_bAEstable = awb_calc_info.ae_stable;

  AWB_LOG_LV(AWB_LOG_LV1,
      "[%s][%d] m_i4MagicNum(%d) sttNum(%d) m_bAEstable(%d) "
      "i4SceneLV(%d) expoTime(%d) [AWBLock] AP/adb(%d/%d) "
      "dgn_gain(%d) "
      "u4GlobalLtmCT(%d) u4GlobalLtmTP(%d) u4LtmMode(%d) u4HdrRatio(%d) "
      "AAO W/H(%d/%d) [enable] SA/MA/FS(%d/%d/%d) "
      "flash_oneshot(%d) m_bFaceAWBAreaChage(%d) m_i4SMSubsamples(%d)\n",
      __FUNCTION__, m_i4SensorIdx, awb_calc_info.magic_num,
      awb_calc_info.stt_num, m_bAEstable, awb_calc_info.scene_lv,
      awb_calc_info.exposure_time, m_bAWBLock, m_bAdbAWBLock,
      awb_calc_info.dgn_gain,
      m_AWBLTMInfo.u4GlobalLtmCT, m_AWBLTMInfo.u4GlobalLtmTP,
      m_AWBLTMInfo.u4LtmMode, hdr_info.u4HdrRatio, mAaoW, mAaoH,
      m_i4AISARuntimeEnable, m_i4AIMARuntimeEnable, m_i4AIFSRuntimeEnable,
      awb_calc_info.flash_oneshot, m_bFaceAWBAreaChage, m_i4SMSubsamples);

  AWB_LOG_IF(m_i4DbgCatEnable,
             "[CAT][AWB] sensor_index:%d Calc_LV:%d "
             "Calc_ExpTime:%d Calc_MaxFPS:%d\n",
             m_i4SensorIdx, awb_calc_info.scene_lv, awb_calc_info.exposure_time,
             m_i4MaxFPS);

  AWB_ALGO_INPUT_T rAWBInput;
  memset(&rAWBInput, 0, sizeof(rAWBInput));

  // Test MWB flow for precheck
  getPropInt("vendor.debug.awb_mgr.setMWB", &m_setMWBCCT, 0);
  if ((m_setMWBCCT > 0) && (m_setMWBCCT != mMWBColorTemperature)) {
    m_eAWBMode = LIB3A_AWB_MODE_MWB;
    awbMode = (MUINT32)m_eAWBMode;
    mMWBColorTemperature = m_setMWBCCT;
    m_bAWBModeChanged = MTRUE;
    AWB_LOG_IF(m_i4DgbLog,
               "[%s] setMWB: m_eAWBMode = %d , mMWBColorTemperature = %d\n",
               __FUNCTION__, m_eAWBMode, mMWBColorTemperature);
  } else if (m_setMWBCCT < 0) {
    m_eAWBMode = LIB3A_AWB_MODE_AUTO;
    awbMode = (MUINT32)m_eAWBMode;
    m_setMWBCCT = 0;
    m_bAWBModeChanged = MTRUE;
    // NSCam::Utils::Properties::property_set("vendor.debug.awb_mgr.setMWB", 0);
    AWB_LOG_IF(m_i4DgbLog, "[%s()] setMWB to auto: m_eAWBMode = %d ,\n",
               __FUNCTION__, m_eAWBMode);
  }

  if (m_eColorCorrectionMode == MTK_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%d] m_eColorCorrectionMode rgain=%d ggain=%d bgain=%d",
      m_i4SensorIdx, m_rColorCorrectionGain.i4R, m_rColorCorrectionGain.i4G,
      m_rColorCorrectionGain.i4B);

    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R = m_rColorCorrectionGain.i4R;
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G = m_rColorCorrectionGain.i4G;
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B = m_rColorCorrectionGain.i4B;

    // Assign RPG/PGN
    m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
    m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
    m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;

    // Disable HDR-WB
    memset(m_rAWBOutput.private_info, 0, sizeof(m_rAWBOutput.private_info));

    // Assign default awb algo info for sync
    m_rAWBOutputN3d.cct = 6500;
    m_rAWBOutputN3d.scene_lv = awb_calc_info.scene_lv;
    m_rAWBOutputN3d.current_gain = m_rColorCorrectionGain;
    m_rAWBOutputN3d.standby_sync_gain = m_rColorCorrectionGain;
    m_rAWBOutputN3d.awbinfo_curr_awb_gain = m_rColorCorrectionGain;
    m_rAWBOutputN3d.light_prob_p[AWBSYNC_LIGHT_STROBE] = 0;
    m_rAWBOutputN3d.light_prob_p[AWBSYNC_LIGHT_TUNGSTEN] = 0;
    m_rAWBOutputN3d.light_prob_p[AWBSYNC_LIGHT_WARM_FLUORESCENT] = 0;
    m_rAWBOutputN3d.light_prob_p[AWBSYNC_LIGHT_FLUORESCENT] = 0;
    m_rAWBOutputN3d.light_prob_p[AWBSYNC_LIGHT_CWF] = 0;
    m_rAWBOutputN3d.light_prob_p[AWBSYNC_LIGHT_DAYLIGHT] = 100;
    m_rAWBOutputN3d.light_prob_p[AWBSYNC_LIGHT_SHADE] = 0;
    m_rAWBOutputN3d.light_prob_p[AWBSYNC_LIGHT_DAYLIGHT_FLUORESCENT] = 0;

    setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);
  } else if ((m_bEnableAWB) && (!m_bAWBLock) && (!m_bAdbAWBLock) &&
             (awbMode != LIB3A_AWB_MODE_OFF)) {
    AWB_LOG_IF(m_i4DgbLog,
               "[%s] m_bAWBModeChanged = %d mIsMwbCctChanged = %d\n",
               __FUNCTION__, m_bAWBModeChanged, mIsMwbCctChanged);

    if ((m_bAWBModeChanged) || mIsMwbCctChanged) {
      if (awbMode == LIB3A_AWB_MODE_MWB) {
        AWB_LOG_IF(m_i4DgbLog, "[%s] m_eAWBMode == LIB3A_AWB_MODE_MWB \n",
                   __FUNCTION__);

        AWBAlgo_setAWBMode();
        LIGHT_AREA_T rLightArea = {0};

        AWBAlgo_getMWBLightArea(mMWBColorTemperature, rLightArea);

        m_rAWBStatCfg[awbMode].i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] =
            rLightArea.i4RightBound;
        m_rAWBStatCfg[awbMode].i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] =
            rLightArea.i4LeftBound;
        m_rAWBStatCfg[awbMode].i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] =
            rLightArea.i4LowerBound;
        m_rAWBStatCfg[awbMode].i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] =
            rLightArea.i4UpperBound;

        AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[awbMode], mAaoW, mAaoH);

        m_bAWBModeChanged = MFALSE;
        m_bOneShotAWB = MTRUE;
        mIsMwbCctChanged = MFALSE;
      } else {
        AWBAlgo_setAWBMode();
        AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[awbMode], mAaoW, mAaoH);

        m_bAWBModeChanged = MFALSE;
        m_bOneShotAWB = MTRUE;
        m_bSkipOneFrame = 3;
        mIsMwbCctChanged = MFALSE;
      }

      // ++ AWB Sync
      AWB_LOG_IF(m_i4DgbLog,
        "[%s][%d] i4SyncMode = %d , master= %d", __FUNCTION__,
        m_i4SensorIdx, m_rAWBOutputN3d.sync_mode,
        m_rAWBOutputN3d.master_dev);

      m_rAWBOutputN3d.awbinfo_curr_awb_gain =
        m_algo_rAWBOutput.awb_info.rCurrentAWBGain;
      m_rAWBOutputN3d.current_gain =
        m_rAWBOutputN3d.rAWBSyncOutput_N3D.rSyncAWBGain;
      memcpy(&m_rAWBOutputN3d.private_info_awbalgo,
        &m_rAWBOutputN3d.private_info, sizeof(int32_t) * 40);

      if (((m_rAWBOutputN3d.sync_mode == mtk::hal3a::kSYNC2A_MODE_SYNC) ||
           (m_rAWBOutputN3d.sync_mode == mtk::hal3a::kSYNC2A_MODE_ALIGN)) &&
          (m_rAWBOutputN3d.feature_mode ==
           mtk::hal3a::kMULTI_CAM_FEATURE_MODE_ZOOM) &&
          (DUALZOOM_WIDE_STANDY_EN == 1)) {
        AWB_LOG_IF(m_i4DgbLog, "[%d][Enter Standby Sync]\n", m_i4SensorIdx);

        m_rAWBOutputN3d.standby_en = MTRUE;
        awb_standby_sync_algo_main(m_i4SensorIdx, &m_rAWBOutputN3d);

        // Set Satndby Sync result to AWB Mgr
        m_rAWBOutput.rPreviewAWBGain = m_rAWBOutputN3d.preview_awb_gain;
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain =
            m_rAWBOutputN3d.awbinfo_curr_awb_gain;
        memcpy(&m_rAWBOutput.private_info, &m_rAWBOutputN3d.private_info,
         sizeof(int32_t) * 40);

      } else {
        m_rAWBOutputN3d.standby_en = MFALSE;
        awb_standby_sync_algo_main(m_i4SensorIdx, &m_rAWBOutputN3d);
        // m_rAWBOutputN3d.standby_sync_gain = m_rAWBOutputN3d.current_gain;
      }
      // ++ AWB Sync end

    } else if ((m_bStrobeModeChanged) && (!m_bInitState)) {
      AWB_LOG_IF(m_i4DgbLog,
                 "[%s][%d] m_bStrobeModeChanged = %d, m_i4StrobeMode = %d\n",
                 __FUNCTION__, m_i4SensorIdx, m_bStrobeModeChanged,
                 m_i4StrobeMode);

      AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[awbMode], mAaoW, mAaoH);

      // restore for isp
      if (m_bFlashAwb) {
        restore();
        m_bFlashAwb = MFALSE;
      }

      m_bStrobeModeChanged = MFALSE;
      m_bOneShotAWB = MTRUE;
      m_i4MagicNum = awb_calc_info.magic_num;
      m_i4CalcStatus = AWB_CALCULATE_DONE;
      // m_bSkipOneFrame = 3;

      return MTRUE;
    } else if (m_bSkipOneFrame > 0) {
      // skip one frame for AWB statistics ready
      m_bSkipOneFrame--;

      // ++ AWB Sync
      AWB_LOG_IF(m_i4DgbLog,
        "[%s][%d] i4SyncMode = %d , master= %d", __FUNCTION__,
        m_i4SensorIdx, m_rAWBOutputN3d.sync_mode,
        m_rAWBOutputN3d.master_dev);

      m_rAWBOutputN3d.awbinfo_curr_awb_gain =
        m_algo_rAWBOutput.awb_info.rCurrentAWBGain;
      m_rAWBOutputN3d.current_gain =
        m_rAWBOutputN3d.rAWBSyncOutput_N3D.rSyncAWBGain;
      memcpy(&m_rAWBOutputN3d.private_info_awbalgo,
        &m_rAWBOutputN3d.private_info, sizeof(int32_t) * 40);

      if (((m_rAWBOutputN3d.sync_mode == mtk::hal3a::kSYNC2A_MODE_SYNC) ||
           (m_rAWBOutputN3d.sync_mode == mtk::hal3a::kSYNC2A_MODE_ALIGN)) &&
           (m_rAWBOutputN3d.feature_mode ==
         mtk::hal3a::kMULTI_CAM_FEATURE_MODE_ZOOM) &&
        (DUALZOOM_WIDE_STANDY_EN == 1)) {
        AWB_LOG_IF(m_i4DgbLog, "[%d][Enter Standby Sync]\n", m_i4SensorIdx);

        m_rAWBOutputN3d.standby_en = MTRUE;
        awb_standby_sync_algo_main(m_i4SensorIdx, &m_rAWBOutputN3d);

        // Set Satndby Sync result to AWB Mgr
        m_rAWBOutput.rPreviewAWBGain = m_rAWBOutputN3d.preview_awb_gain;
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain =
          m_rAWBOutputN3d.awbinfo_curr_awb_gain;
        memcpy(&m_rAWBOutput.private_info, &m_rAWBOutputN3d.private_info,
          sizeof(int32_t) * 40);
      } else {
        m_rAWBOutputN3d.standby_en = MFALSE;
        awb_standby_sync_algo_main(m_i4SensorIdx, &m_rAWBOutputN3d);
        // m_rAWBOutputN3d.standby_sync_gain = m_rAWBOutputN3d.current_gain;
      }
      // ++ AWB Sync end

    } else {
      rAWBInput.bIsStrobeFired =
          (m_i4StrobeMode == AWB_STROBE_MODE_ON) ? MTRUE : MFALSE;
      rAWBInput.i4SceneLV = awb_calc_info.scene_lv;
      rAWBInput.i4AWBState = AWB_STATE_PREVIEW;

      if (m_bOneShotAWB || m_i4flash_oneshot) {
        rAWBInput.eAWBSpeedMode = AWB_SPEED_MODE_ONESHOT;

        if (!m_bInitState) {
          m_bOneShotAWB = MFALSE;
        }
      } else {
        rAWBInput.eAWBSpeedMode = AWB_SPEED_MODE_SMOOTH_TRANSITION;
      }

      // get AAO hls address
      if (awb_calc_info.sp != NULL) {
        auto stt_info = reinterpret_cast<const stt_output_info*>
          (awb_calc_info.sp->data());
        if (stt_info != NULL) {
          AWB_LOG_IF(m_i4DgbLog, "[%s][%d] hls: sp(%p) stat(%p) ",
            __FUNCTION__, m_i4SensorIdx,
            const_cast<aaa_stat_raw_data*>(stt_info->raw_stat),
            const_cast<aaa_stat_raw_data*>(reinterpret_cast
            <const aaa_stat_raw_data*>(awb_calc_info.hls_raw_stat)));
          rAWBInput.hls_raw_stat = const_cast<aaa_stat_raw_data*>
            (stt_info->raw_stat);
        } else {
          m_i4MagicNum = awb_calc_info.magic_num;
          m_i4CalcStatus = AWB_CALCULATE_DONE;
          AWB_LOG_LV(AWB_LOG_LV0, "[%s][%d] stt_info is null ",
          __FUNCTION__, m_i4SensorIdx);

          return MTRUE;
        }
      } else {
        m_i4MagicNum = awb_calc_info.magic_num;
        m_i4CalcStatus = AWB_CALCULATE_DONE;
        AWB_LOG_LV(AWB_LOG_LV0, "[%s][%d] sp is null ",
          __FUNCTION__, m_i4SensorIdx);

        return MTRUE;
      }

      if (rAWBInput.hls_raw_stat == NULL) {
        m_i4MagicNum = awb_calc_info.magic_num;
        m_i4CalcStatus = AWB_CALCULATE_DONE;
        AWB_LOG_LV(AWB_LOG_LV0, "[%s][%d] hls_raw_stat is null ",
          __FUNCTION__, m_i4SensorIdx);

        return MTRUE;
      }

      rAWBInput.pAWBStatBuf = (awb_calc_info.aao_buf);
      rAWBInput.i4StatLineSize = m_AAOStride;
      rAWBInput.i4SensorMode = m_u4SensorMode;
      rAWBInput.bAWBLock = m_bAWBLock;
      rAWBInput.u4ExposureTime = awb_calc_info.exposure_time * m_i4SMSubsamples;
      rAWBInput.i4MaxFPS = m_i4MaxFPS / m_i4SMSubsamples;
      rAWBInput.magic_num = awb_calc_info.magic_num;
      rAWBInput.awb_stat_number = awb_calc_info.stt_num;
      rAWBInput.dgn_gain = awb_calc_info.dgn_gain;
      // Set FDarea to algorithm
      if (m_bFaceAWBAreaChage == MTRUE) {  // Face AWB
        AWBAlgo_setAWBFDArea();
        m_bFaceAWBAreaChage = MFALSE;
      }

      // AIAWB GA info
      if ((m_i4AIMARuntimeEnable) && (!m_adbAIMADisable)) {
        setAI3AInfo(AIGA, awb_calc_info.ai3a_output, awb_calc_info);
      }

      // AIAWB SA info
      if ((m_i4AISARuntimeEnable) && (!m_adbAISADisable)) {
        setAI3AInfo(AISA, awb_calc_info.ai3a_output, awb_calc_info);
      }

      // AIAWB FS info
      if ((m_i4AIFSRuntimeEnable) && (!m_adbAIFSDisable)) {
        // get fs aao
        if (awb_calc_info.fs_sp != NULL) {
          auto fs_stt_info = reinterpret_cast<const stt_output_info*>
                (awb_calc_info.fs_sp->data());

          if (fs_stt_info != NULL) {
            AWB_LOG_IF(m_i4DgbLog, "[%s][%d] fs hls: addr(%p) stat(%p)",
                __FUNCTION__, m_i4SensorIdx,
                const_cast<aao_raw_data*>(&fs_stt_info->raw_stat->aao),
                awb_calc_info.ai3a_output.fs_output.stat_buf);
            m_rFAInfo.stat_buf_addr = reinterpret_cast<uint8_t*>
                (const_cast<aao_raw_data*>(&fs_stt_info->raw_stat->aao));
            m_rFAInfo.stat_buf_size = sizeof(aao_raw_data);
          } else {
            AWB_LOG_IF(m_i4DgbLog, "[%s][%d] fs hls is NULL ",
              __FUNCTION__, m_i4SensorIdx);
            m_rFAInfo.stat_buf_addr = NULL;
            m_rFAInfo.stat_buf_size = 0;
          }
        } else {
          AWB_LOG_IF(m_i4DgbLog, "[%s][%d] fs sp is NULL ",
            __FUNCTION__, m_i4SensorIdx);
          m_rFAInfo.stat_buf_addr = NULL;
          m_rFAInfo.stat_buf_size = 0;
        }
        setAI3AInfo(AIFS, awb_calc_info.ai3a_output, awb_calc_info);
      }

      AAA_TRACE_D("CustAWB");
      m_i4CalcStatus = AWB_CALCULATE_CUSTOM_START;
      CustAWB(rAWBInput, NULL, m_rAWBRAWPreGain1, m_rAWBOutput);
      m_i4CalcStatus = AWB_CALCULATE_CUSTOM_DONE;
      AAA_TRACE_END_D;

      if (m_rAIAWBInfo.ga_enable) {
        AAA_TRACE_D("handleAIAWB");
        m_i4CalcStatus = AWB_CALCULATE_AIAWB_START;
        AWBAlgo_handleAIAWB(rAWBInput, awb_calc_info);
        m_i4CalcStatus = AWB_CALCULATE_AIAWB_DONE;
        AAA_TRACE_END_D;
      }
      AAA_TRACE_D("handleAWB");
      m_i4CalcStatus = AWB_CALCULATE_AWB_START;
      AWBAlgo_handleAWB(rAWBInput);
      m_i4CalcStatus = AWB_CALCULATE_AWB_DONE;
      AAA_TRACE_END_D;

      // ++ AWB Sync
      AWB_LOG_IF(m_i4DgbLog,
        "[%s][%d] i4SyncMode = %d , master= %d", __FUNCTION__,
        m_i4SensorIdx, m_rAWBOutputN3d.sync_mode,
        m_rAWBOutputN3d.master_dev);

      if (((m_rAWBOutputN3d.sync_mode == mtk::hal3a::kSYNC2A_MODE_SYNC) ||
           (m_rAWBOutputN3d.sync_mode == mtk::hal3a::kSYNC2A_MODE_ALIGN)) &&
          (m_rAWBOutputN3d.feature_mode ==
           mtk::hal3a::kMULTI_CAM_FEATURE_MODE_ZOOM) &&
          (DUALZOOM_WIDE_STANDY_EN == 1)) {
        AWB_LOG_IF(m_i4DgbLog, "[%d][Enter Standby Sync]\n", m_i4SensorIdx);

        m_rAWBOutputN3d.standby_en = MTRUE;
        awb_standby_sync_algo_main(m_i4SensorIdx, &m_rAWBOutputN3d);

        // Set Satndby Sync result to AWB Mgr
        m_rAWBOutput.rPreviewAWBGain = m_rAWBOutputN3d.preview_awb_gain;
        m_rAWBOutput.rAWBInfo.rCurrentAWBGain =
            m_rAWBOutputN3d.awbinfo_curr_awb_gain;
        memcpy(&m_rAWBOutput.private_info, &m_rAWBOutputN3d.private_info,
         sizeof(int32_t) * 40);

      } else {
        m_rAWBOutputN3d.standby_en = MFALSE;
        awb_standby_sync_algo_main(m_i4SensorIdx, &m_rAWBOutputN3d);
        // m_rAWBOutputN3d.standby_sync_gain = m_rAWBOutputN3d.current_gain;
      }
      // ++ AWB Sync end

      setAEPreGain2(m_rAWBOutput.rPreviewRAWPreGain2);

      // set AWB info
      // Assign RPG/PGN
      m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
          m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
      m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
          m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
      m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
          m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
      setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);

      if (m_bInitState && m_bAEstable) {
        m_bInitState = MFALSE;
      }

      // update AWB state
      if (m_rAWBOutput.rAWBInfo.awb_stable)
        m_awb_state = MTK_CONTROL_AWB_STATE_CONVERGED;
      else
        m_awb_state = MTK_CONTROL_AWB_STATE_SEARCHING;

      // update real time AWB debug information
      AWB_LOG_IF(m_i4DgbLog, "AWB RealTimeCheck : %d %d", m_i4DgbRtvEnable,
                 m_i4RtvGroupId);

      if (m_i4DgbRtvEnable) {
        char value[512] = {'\0'};
        MINT32 count;
        m_i4MagicNum = awb_calc_info.magic_num;

        count = updateRTVString(value);
        if (count > 0) {
          AWB_LOG_IF(m_i4DgbLog, "AWB_RTV : %s", value);
        }
      }
    }
  }

  // update global frame info
  m_i4MagicNum = awb_calc_info.magic_num;
  m_i4sttNum = awb_calc_info.stt_num;
  m_i4CalcStatus = AWB_CALCULATE_DONE;

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL AwbMgr::DoPostCalculation(const awb_post_calc_info_t&
                                       awb_post_calc_info) {
  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s()] flash_awb_gain(%d/%d/%d) update(%d)\n", __FUNCTION__,
    awb_post_calc_info.flash_awb_gain.i4R,
    awb_post_calc_info.flash_awb_gain.i4G,
    awb_post_calc_info.flash_awb_gain.i4B,
    awb_post_calc_info.update_flash_setting);

  AWB_GAIN_T gain = {0};
  gain.i4R = awb_post_calc_info.flash_awb_gain.i4R;
  gain.i4G = awb_post_calc_info.flash_awb_gain.i4G;
  gain.i4B = awb_post_calc_info.flash_awb_gain.i4B;

  m_rAWBOutputN3d.current_gain = m_rAWBOutputN3d.standby_sync_gain = gain;

  // update p1
  if ((awb_post_calc_info.update_flash_setting & 0x1) == 1) {
    // P1 gain is by flash
    m_ISP_AWBInfo.rpg.i4R = gain.i4R;
    m_ISP_AWBInfo.rpg.i4G = gain.i4G;
    m_ISP_AWBInfo.rpg.i4B = gain.i4B;
  }
  // update p2
  if ((awb_post_calc_info.update_flash_setting & (0x1 << 1)) == 2) {
    AWBAlgo_calAWBinfo(gain);
  }

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ++ AWB Sync

MBOOL AwbMgr::applyAWB(AWB_SYNC_OUTPUT_N3D_IF_T& rAWBSyncOutput) {
  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s()][%d]gain: %d/%d/%d -> %d/%d/%d\n", __FUNCTION__, m_i4SensorIdx,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B,
    rAWBSyncOutput.rAWBGain.i4R,
    rAWBSyncOutput.rAWBGain.i4G,
    rAWBSyncOutput.rAWBGain.i4B);

  m_rAWBOutput.rAWBInfo.rCurrentAWBGain = rAWBSyncOutput.rAWBGain;
  m_rAWBOutput.rAWBInfo.i4CCT = rAWBSyncOutput.i4CCT;
  memcpy(&m_rAWBOutput.private_info, &rAWBSyncOutput.private_info,
         sizeof(int32_t) * 40);

  m_rAWBOutputN3d.rAWBSyncOutput_N3D = rAWBSyncOutput;

  if (rAWBSyncOutput.scenario == SYNC_AWB_RESUME) {
    m_bOneShotAWB = MTRUE;
    AWB_LOG_IF(m_i4DgbLog, "[%d][Enter Standby Sync] Resume\n", m_i4SensorIdx);

    m_rAWBOutputN3d.master_dev = rAWBSyncOutput.i4PreviewCam;
    m_rAWBOutputN3d.awb_master_idx = rAWBSyncOutput.i4PreviewCam;
    m_rAWBOutputN3d.sync_en = MTRUE;
    m_rAWBOutputN3d.standby_en = MTRUE;
    m_rAWBOutputN3d.rAWBSyncOutput_N3D.i4PreviewCam =
      rAWBSyncOutput.i4PreviewCam;

    awb_standby_sync_algo_main(m_i4SensorIdx, &m_rAWBOutputN3d);

    // Set Satndby Sync result to AWB Mgr
    m_rAWBOutput.rPreviewAWBGain = m_rAWBOutputN3d.preview_awb_gain;
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain =
      m_rAWBOutputN3d.awbinfo_curr_awb_gain;
    memcpy(&m_rAWBOutput.private_info, &m_rAWBOutputN3d.private_info,
      sizeof(int32_t) * 40);
    m_rAWBOutputN3d.rAWBSyncOutput_N3D.scenario = SYNC_AWB_ONLINE_SYNC;
  }

  // update AWB gain
  m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
  m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
  m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
  setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);

  return MTRUE;
}

// ++ AWB Sync end

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::getDebugInfo(AWB_DEBUG_INFO_T& rAWBDebugInfo,
                           AWB_DEBUG_DATA_T& rAWBDebugData) {
  cmd_get_dbg_info_t dbg_info;
  dbg_info.p_dbg_data = &rAWBDebugData;
  dbg_info.p_dbg_info = &rAWBDebugInfo;
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_DBG_INFO, NULL, 0,
                reinterpret_cast<void*>(&dbg_info), sizeof(dbg_info));

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL AwbMgr::getASDInfo(awb_asd_info_t& a_rAWBASDInfo) {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_ASD_INFO, NULL, 0,
                reinterpret_cast<void*>(&a_rAWBASDInfo), sizeof(a_rAWBASDInfo));

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ++ AWB Sync
MBOOL AwbMgr::getAWBOutput(awb_output_sync_t& a_rAWBOutput) {
  /*
    a_rAWBOutput.pv_awb_gain = m_rAWBOutput.rPreviewAWBGain;
    a_rAWBOutput.pv_strobe_awb_gain = m_rAWBOutput.rPreviewStrobeAWBGain;
    a_rAWBOutput.pv_full_wb_gain = m_rAWBOutput.rPreviewFullWBGain;
    a_rAWBOutput.cp_awb_gain = m_rAWBOutput.rCaptureAWBGain;
    a_rAWBOutput.cp_full_wb_gain = m_rAWBOutput.rCaptureFullWBGain;
    a_rAWBOutput.pv_raw_pregain2 = m_rAWBOutput.rPreviewRAWPreGain2;
    a_rAWBOutput.pv_strobe_raw_pregain2 =
    m_rAWBOutput.rPreviewStrobeRAWPreGain2; memcpy(&a_rAWBOutput.awb_info,
    &m_rAWBOutput.rAWBInfo, sizeof(AWB_INFO_T));
    memcpy(&a_rAWBOutput.awb_sync_input_n3d, &m_rAWBOutput.rAWBSyncInput_N3D,
           sizeof(AWB_SYNC_INPUT_N3D_T));
    memcpy(&a_rAWBOutput.awb_sync_output_n3d, &m_rAWBOutput.rAWBSyncOutput_N3D,
           sizeof(AWB_SYNC_OUTPUT_N3D_T));*/
  memcpy(&a_rAWBOutput, &m_rAWBOutputN3d, sizeof(awb_output_sync_t));

  return MTRUE;
}
// ++ AWB Sync end

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::getAWBGain(AWB_GAIN_T& rAwbGain, MINT32& i4ScaleUnit) const {
  rAwbGain = m_rAWBOutput.rAWBInfo.rCurrentAWBGain;
  // i4ScaleUnit = m_rAWBInitInput.rAWBNVRAM.rAlgoTuningParam.rChipParam
  //                  .i4AWBGainOutputScaleUnit;
  i4ScaleUnit = 512;

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AwbMgr::getAWBParentStat(awb_parent_blk_stat_t* a_rAWBParentState,
                                 MINT32* a_ParentBlkNumX,
                                 MINT32* a_ParentBlkNumY) {
  cmd_get_pb_stat_t pb_stat_t;
  pb_stat_t.p_pb_blk_stat = a_rAWBParentState;
  pb_stat_t.p_pb_blk_numx = a_ParentBlkNumX;
  pb_stat_t.p_pb_blk_numy = a_ParentBlkNumY;

  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_PB_STAT, &pb_stat_t,
                sizeof(pb_stat_t), NULL, 0);

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::AWBWindowConfig(MINT32 sensorWidth, MINT32 sensorHeight) {
  MINT32 sensorMode = m_u4SensorMode;
  // for (sensorMode = ESensorMode_Preview; sensorMode < ESensorMode_NUM;
  // sensorMode++)
  // {
  // Window number: 1x1 up to 128x128
  m_rAWBWindowConfig.i4NumX = m_statParam.i4WindowNumX;
  m_rAWBWindowConfig.i4NumY = m_statParam.i4WindowNumY;

  // Window pitch
  m_rAWBWindowConfig.i4PitchX = sensorWidth / m_rAWBWindowConfig.i4NumX;
  m_rAWBWindowConfig.i4PitchY = sensorHeight / m_rAWBWindowConfig.i4NumY;

  // Window size: minimum horizontal size = 4, minimum vertical size = 2
  m_rAWBWindowConfig.i4SizeX =
      (m_rAWBWindowConfig.i4PitchX / 2) * 2;  // even number
  m_rAWBWindowConfig.i4SizeY =
      (m_rAWBWindowConfig.i4PitchY / 2) * 2;  // even number

  if (m_rAWBWindowConfig.i4SizeX < 4) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%d][AWBWindowConfig] i4SizeX < 4: %d\n", m_i4SensorIdx,
      m_rAWBWindowConfig.i4SizeX);
    m_rAWBWindowConfig.i4SizeX = 4;
  }

  if (m_rAWBWindowConfig.i4SizeY < 2) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%d][AWBWindowConfig] i4SizeY < 2: %d\n", m_i4SensorIdx,
      m_rAWBWindowConfig.i4SizeY);
    m_rAWBWindowConfig.i4SizeY = 2;
  }

  // Window origin
  m_rAWBWindowConfig.i4OriginX = (sensorWidth - (m_rAWBWindowConfig.i4PitchX *
                                                 m_rAWBWindowConfig.i4NumX)) /
                                 2;
  m_rAWBWindowConfig.i4OriginY = (sensorHeight - (m_rAWBWindowConfig.i4PitchY *
                                                  m_rAWBWindowConfig.i4NumY)) /
                                 2;

  // HORG = even for over exposure cnt > 0
  m_rAWBWindowConfig.i4OriginY = (m_rAWBWindowConfig.i4OriginY / 2) * 2;
  // }

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] Sensor mode: %d, i4SensorWidth: %d i4SensorHeight: %d, i4NumX: "
    "%d i4NumY: %d, i4SizeX: %d i4SizeY: %d, i4PitchX: %d i4PitchY: %d, "
    "i4OriginX: %d i4OriginY: %d\n",
    __FUNCTION__, m_i4SensorIdx, sensorMode, sensorWidth,
    sensorHeight, m_rAWBWindowConfig.i4NumX, m_rAWBWindowConfig.i4NumY,
    m_rAWBWindowConfig.i4SizeX, m_rAWBWindowConfig.i4SizeY,
    m_rAWBWindowConfig.i4PitchX, m_rAWBWindowConfig.i4PitchY,
    m_rAWBWindowConfig.i4OriginX, m_rAWBWindowConfig.i4OriginY);

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::AWBStatConfig() {
  MINT32 sensorMode = 0;
  MINT32 awbMode = 0;

  // Check strobe win config for precheck
  MINT32 m_setFlashwin = 0;
  getPropInt("vendor.debug.awb_mgr.setFlashwin", &m_setFlashwin, 0);

  MINT32 i4WindowPixelNumR =
      (m_rAWBWindowConfig.i4SizeX * m_rAWBWindowConfig.i4SizeY) / 4;
  MINT32 i4WindowPixelNumG = i4WindowPixelNumR * 2;
  MINT32 i4WindowPixelNumB = i4WindowPixelNumR;
  MINT32 i4PixelCountR =
      ((1 << 24) + (i4WindowPixelNumR >> 1)) / i4WindowPixelNumR;
  MINT32 i4PixelCountG =
      ((1 << 24) + (i4WindowPixelNumG >> 1)) / i4WindowPixelNumG;
  MINT32 i4PixelCountB =
      ((1 << 24) + (i4WindowPixelNumB >> 1)) / i4WindowPixelNumB;

  // 1. Update AWB window config, RAW pregain1, and rotation matrix
  for (awbMode = LIB3A_AWB_MODE_OFF; awbMode < LIB3A_AWB_MODE_NUM; awbMode++) {
    m_rAWBStatCfg[awbMode].i4StatEnable = 1;

    m_rAWBStatCfg[awbMode].i4WindowSizeX = m_rAWBWindowConfig.i4SizeX;
    m_rAWBStatCfg[awbMode].i4WindowSizeY = m_rAWBWindowConfig.i4SizeY;

    m_rAWBStatCfg[awbMode].i4WindowPitchX = m_rAWBWindowConfig.i4PitchX;
    m_rAWBStatCfg[awbMode].i4WindowPitchY = m_rAWBWindowConfig.i4PitchY;

    m_rAWBStatCfg[awbMode].i4WindowOriginX = m_rAWBWindowConfig.i4OriginX;
    m_rAWBStatCfg[awbMode].i4WindowOriginY = m_rAWBWindowConfig.i4OriginY;

    m_rAWBStatCfg[awbMode].i4WindowNumX = m_rAWBWindowConfig.i4NumX;
    m_rAWBStatCfg[awbMode].i4WindowNumY = m_rAWBWindowConfig.i4NumY;

    m_rAWBStatCfg[awbMode].i4LowThresholdR = m_statParam.i4LowThresholdR;
    m_rAWBStatCfg[awbMode].i4LowThresholdG = m_statParam.i4LowThresholdG;
    m_rAWBStatCfg[awbMode].i4LowThresholdB = m_statParam.i4LowThresholdB;

    m_rAWBStatCfg[awbMode].i4HighThresholdR = m_statParam.i4HighThresholdR;
    m_rAWBStatCfg[awbMode].i4HighThresholdG = m_statParam.i4HighThresholdG;
    m_rAWBStatCfg[awbMode].i4HighThresholdB = m_statParam.i4HighThresholdB;

    m_rAWBStatCfg[awbMode].i4PixelCountR = i4PixelCountR;
    m_rAWBStatCfg[awbMode].i4PixelCountG = i4PixelCountG;
    m_rAWBStatCfg[awbMode].i4PixelCountB = i4PixelCountB;

    if ((m_eAETargetMode == AE_MODE_IVHDR_TARGET) ||
        (m_eAETargetMode == AE_MODE_MVHDR_TARGET) ||
        (m_eAETargetMode == AE_MODE_ZVHDR_TARGET) ||
        (m_eAETargetMode == AE_MODE_4CELL_MVHDR_TARGET)) {
      // High bit mode (Support HDR) : LMT1 = (2^19)-1
      m_rAWBStatCfg[awbMode].i4PreGainLimitR =
          0x80000 - (0x1000 - m_statParam.i4PreGainLimitR);
      m_rAWBStatCfg[awbMode].i4PreGainLimitG =
          0x80000 - (0x1000 - m_statParam.i4PreGainLimitG);
      m_rAWBStatCfg[awbMode].i4PreGainLimitB =
          0x80000 - (0x1000 - m_statParam.i4PreGainLimitB);

      // Valid data width : fix to (2^12)-1
      m_rAWBStatCfg[awbMode].i4ValidDataWidth = 0xFFF;

      // Multi-Exp statistic enable setting
      m_i4MultiExp_Stat_en = 0;
    } else if ((m_eAETargetMode == AE_MODE_MSTREAM_VHDR_TARGET) ||
               ((m_i4ValidExpNum > 1) &&
                ((m_eAETargetMode == AE_MODE_STAGGER_2EXP_TARGET) ||
                 (m_eAETargetMode == AE_MODE_STAGGER_3EXP_TARGET)))) {
      // High bit mode (Support HDR) : LMT1 = (2^22)-1
      m_rAWBStatCfg[awbMode].i4PreGainLimitR =
          0x400000 - (0x1000 - m_statParam.i4PreGainLimitR);
      m_rAWBStatCfg[awbMode].i4PreGainLimitG =
          0x400000 - (0x1000 - m_statParam.i4PreGainLimitG);
      m_rAWBStatCfg[awbMode].i4PreGainLimitB =
          0x400000 - (0x1000 - m_statParam.i4PreGainLimitB);

      // Valid data width : fix to (2^18)-1
      m_rAWBStatCfg[awbMode].i4ValidDataWidth = 0x3FFFF;

      // Multi-Exp statistic enable setting
      if (m_i4HDRWB_method == AWB_HDR_METHOD_MULTI_GAIN)  // 2
        m_i4MultiExp_Stat_en = 1;
    } else {
      // Low bit mode (Not support HDR) : LMT1 = (2^16)-1
      m_rAWBStatCfg[awbMode].i4PreGainLimitR =
          0x10000 - (0x1000 - m_statParam.i4PreGainLimitR);
      m_rAWBStatCfg[awbMode].i4PreGainLimitG =
          0x10000 - (0x1000 - m_statParam.i4PreGainLimitG);
      m_rAWBStatCfg[awbMode].i4PreGainLimitB =
          0x10000 - (0x1000 - m_statParam.i4PreGainLimitB);

      // Valid data width : fix to (2^12)-1
      m_rAWBStatCfg[awbMode].i4ValidDataWidth = 0xFFF;

      // Multi-Exp statistic enable setting
      m_i4MultiExp_Stat_en = 0;
    }

    m_rAWBStatCfg[awbMode].i4LightSrcHighThresholdR =
        m_statParam.i4LightSrcHighThresholdR;
    m_rAWBStatCfg[awbMode].i4LightSrcHighThresholdG =
        m_statParam.i4LightSrcHighThresholdG;
    m_rAWBStatCfg[awbMode].i4LightSrcHighThresholdB =
        m_statParam.i4LightSrcHighThresholdB;
    m_rAWBStatCfg[awbMode].i4LightSrcLowThresholdR =
        m_statParam.i4LightSrcLowThresholdR;
    m_rAWBStatCfg[awbMode].i4LightSrcLowThresholdG =
        m_statParam.i4LightSrcLowThresholdG;
    m_rAWBStatCfg[awbMode].i4LightSrcLowThresholdB =
        m_statParam.i4LightSrcLowThresholdB;

    // AWB format shift
    m_rAWBStatCfg[awbMode].i4FormatShift = 0;  // fix to 0

    // AWB output mode select flag
    m_rAWBStatCfg[awbMode].i4StatMode = m_statParam.i4StatMode;

    m_rAWBStatCfg[awbMode].i4HdrSupportEn = 1;

    // Pregain1
    m_rAWBStatCfg[awbMode].i4PreGainR = 0x200;
    m_rAWBStatCfg[awbMode].i4PreGainG = 0x200;
    m_rAWBStatCfg[awbMode].i4PreGainB = 0x200;

#ifdef MTKCAM_ISP7_DEV
    // Postgain
    m_rAWBStatCfg[awbMode].i4PostGainR = 0x200;
    m_rAWBStatCfg[awbMode].i4PostGainG = 0x200;
    m_rAWBStatCfg[awbMode].i4PostGainB = 0x200;

    // Postgain2
    m_rAWBStatCfg[awbMode].i4PostGain2HiR = mPostGain2_hi.i4R;
    m_rAWBStatCfg[awbMode].i4PostGain2HiG = mPostGain2_hi.i4G;
    m_rAWBStatCfg[awbMode].i4PostGain2HiB = mPostGain2_hi.i4B;
    m_rAWBStatCfg[awbMode].i4PostGain2MedR = mPostGain2_med.i4R;
    m_rAWBStatCfg[awbMode].i4PostGain2MedG = mPostGain2_med.i4G;
    m_rAWBStatCfg[awbMode].i4PostGain2MedB = mPostGain2_med.i4B;
    m_rAWBStatCfg[awbMode].i4PostGain2LowR = mPostGain2_low.i4R;
    m_rAWBStatCfg[awbMode].i4PostGain2LowG = mPostGain2_low.i4G;
    m_rAWBStatCfg[awbMode].i4PostGain2LowB = mPostGain2_low.i4B;
#else
    m_rAWBStatCfg[awbMode].i4PostGainR = m_rAWBRAWPreGain1.i4R;
    m_rAWBStatCfg[awbMode].i4PostGainG = m_rAWBRAWPreGain1.i4G;
    m_rAWBStatCfg[awbMode].i4PostGainB = m_rAWBRAWPreGain1.i4B;
#endif
    // AE pregain2
    m_rAWBStatCfg[awbMode].i4PreGain2R = m_rAWBOutput.rPreviewRAWPreGain2.i4R;
    m_rAWBStatCfg[awbMode].i4PreGain2G = m_rAWBOutput.rPreviewRAWPreGain2.i4G;
    m_rAWBStatCfg[awbMode].i4PreGain2B = m_rAWBOutput.rPreviewRAWPreGain2.i4B;

    if (m_statParam.i4ErrorThreshold != 0) {
      m_rAWBStatCfg[awbMode].i4ErrorThreshold =
          m_statParam.i4ErrorThreshold;
    } else {
      // error pixel count threshold = window size * error pixel count
      // threshold ratio / 256, the error pixel count threshold ratio's
      // base is 256
      m_rAWBStatCfg[awbMode].i4ErrorThreshold =
          m_rAWBWindowConfig.i4SizeX * m_rAWBWindowConfig.i4SizeY *
          m_statParam.i4ErrorRatio / 256;
    }

    // (0xF << (error shift bit + 1)) > error pixel count threshold, error shift
    // bit's range is 0~7
    if (m_statParam.i4ErrorShiftBits != 0) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits =
          m_statParam.i4ErrorShiftBits;
    }

    if (m_rAWBStatCfg[awbMode].i4ErrorThreshold < 30) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 0;
    } else if (m_rAWBStatCfg[awbMode].i4ErrorThreshold < 60) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 1;
    } else if (m_rAWBStatCfg[awbMode].i4ErrorThreshold < 120) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 2;
    } else if (m_rAWBStatCfg[awbMode].i4ErrorThreshold < 240) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 3;
    } else if (m_rAWBStatCfg[awbMode].i4ErrorThreshold < 480) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 4;
    } else if (m_rAWBStatCfg[awbMode].i4ErrorThreshold < 960) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 5;
    } else if (m_rAWBStatCfg[awbMode].i4ErrorThreshold < 1920) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 6;
    } else if (m_rAWBStatCfg[awbMode].i4ErrorThreshold < 3840) {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 7;
    } else {
      m_rAWBStatCfg[awbMode].i4ErrorShiftBits = 0;
    }

    m_rAWBStatCfg[awbMode].i4Cos = m_rotateMatrix.i4Cos;
    m_rAWBStatCfg[awbMode].i4Sin = m_rotateMatrix.i4Sin;
  }

  AWB_LOG_IF(m_i4DgbLog,
             "[AWBStatConfig] i4WindowNumX/Y=%d/%d "
             "i4WindowPitchX/Y=%d/%d i4WindowSizeX/Y=%d/%d "
             "i4WindowOriginX/Y=%d/%d i4WindowPixelNumR/G/B=%d/%d/%d "
             "i4PixelCountR/G/B=%d/%d/%d i4Cos/i4Sin=%d/%d \n",
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4WindowNumX,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4WindowNumY,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4WindowPitchX,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4WindowPitchY,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4WindowSizeX,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4WindowSizeY,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4WindowOriginX,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4WindowOriginY,
             i4WindowPixelNumR, i4WindowPixelNumG, i4WindowPixelNumB,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PixelCountR,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PixelCountG,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PixelCountB,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4Cos,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4Sin);

  AWB_LOG_IF(m_i4DgbLog,
             "[AWBStatConfig] i4PreGainLimitR/G/B=%d/%d/%d "
             "i4LightSrcHighThresholdR/G/B=%d/%d/%d "
             "i4LightSrcLowThresholdR/G/B=%d/%d/%d i4ValidDataWidth=%d "
             "i4FormatShift=%d i4StatMode=%d i4ErrorThreshold=%d "
             "i4ErrorShiftBits=%d \n",
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PreGainLimitR,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PreGainLimitG,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PreGainLimitB,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4LightSrcHighThresholdR,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4LightSrcHighThresholdG,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4LightSrcHighThresholdB,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4LightSrcLowThresholdR,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4LightSrcLowThresholdG,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4LightSrcLowThresholdB,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4ValidDataWidth,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4FormatShift,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4StatMode,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4ErrorThreshold,
             m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4ErrorShiftBits);
#ifdef MTKCAM_ISP7_DEV
  AWB_LOG_LV(AWB_LOG_LV0,
      "[AWBStatConfig][Postgain2] High %d/%d/%d, "
      "Med %d/%d/%d, Low %d/%d/%d m_i4MultiExp_Stat_en(%d)\n",
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2HiR,
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2HiG,
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2HiB,
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2MedR,
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2MedG,
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2MedB,
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2LowR,
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2LowG,
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGain2LowB,
      m_i4MultiExp_Stat_en);
#endif
  // 2 Update AWB light area
  LIGHT_AREA_T* pAWBArea = &m_rAWBLightArea[AWB_LIGHT_T];
  // Tungsten
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_T] =
      pAWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_T] =
      pAWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_T] =
      pAWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_T] =
      pAWBArea->i4UpperBound;

  pAWBArea = &m_rAWBLightArea[AWB_LIGHT_WF];
  // Warm fluorescent
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_WF] =
      pAWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_WF] =
      pAWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_WF] =
      pAWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_WF] =
      pAWBArea->i4UpperBound;

  pAWBArea = &m_rAWBLightArea[AWB_LIGHT_F];
  // Fluorescent
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_F] =
      pAWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_F] =
      pAWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_F] =
      pAWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_F] =
      pAWBArea->i4UpperBound;

  pAWBArea = &m_rAWBLightArea[AWB_LIGHT_CWF];
  // CWF
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_CWF] =
      pAWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_CWF] =
      pAWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_CWF] =
      pAWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_CWF] =
      pAWBArea->i4UpperBound;

  pAWBArea = &m_rAWBLightArea[AWB_LIGHT_DAYLIGHT];
  // Daylight
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_DAYLIGHT] =
      pAWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_DAYLIGHT] =
      pAWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_DAYLIGHT] =
      pAWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_DAYLIGHT] =
      pAWBArea->i4UpperBound;

  pAWBArea = &m_rAWBLightArea[AWB_LIGHT_SHADE];
  // Shade
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_SHADE] =
      pAWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_SHADE] =
      pAWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_SHADE] =
      pAWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_SHADE] =
      pAWBArea->i4UpperBound;

  pAWBArea = &m_rAWBLightArea[AWB_LIGHT_DF];
  // Daylight fluorescent
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_DF] =
      pAWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_DF] =
      pAWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_DF] =
      pAWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_DF] =
      pAWBArea->i4UpperBound;

  pAWBArea = &m_rAWBLightArea[AWB_LIGHT_STROBE];
  // Strobe
  if (m_setFlashwin == 1) {  // set strobe window for precheck
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_STROBE] =
        m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_SHADE];

    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_STROBE] =
        m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_T];

    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_STROBE] =
        m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_DF];

    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_STROBE] =
        m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_F];
  } else {
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_STROBE] =
        pAWBArea->i4RightBound;
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_STROBE] =
        pAWBArea->i4LeftBound;
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_STROBE] =
        pAWBArea->i4LowerBound;
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_STROBE] =
        pAWBArea->i4UpperBound;
  }

  AWB_LOG_IF(
      m_i4DgbLog,
      "[AWBStatConfig] AWBLightArea(R,L,D,U): "
      "[T]=(%d,%d,%d,%d) [WF]=(%d,%d,%d,%d) [F]=(%d,%d,%d,%d) "
      "[CWF]=(%d,%d,%d,%d) [D]=(%d,%d,%d,%d) [Shade]=(%d,%d,%d,%d) "
      "[DF]=(%d,%d,%d,%d) [Strobe]=(%d,%d,%d,%d)\n",
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_T],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_T],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_T],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_T],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_WF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_WF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_WF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_WF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_F],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_F],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_F],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_F],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_CWF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_CWF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_CWF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_CWF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_DAYLIGHT],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_DAYLIGHT],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_DAYLIGHT],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_DAYLIGHT],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_SHADE],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_SHADE],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_SHADE],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_SHADE],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_DF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_DF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_DF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_DF],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_STROBE],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_STROBE],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_STROBE],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_STROBE]);
#ifdef MTKCAM_ISP7_DEV
  // 3. Update AWB med & low window,
  // Low region MUST be set first and then Med region, because of dependency
  // Low  0:x_up(WINR) 1:x_low(WINL) 2:y_up(WINU) 3:y_low(WIND)
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[0] =
      std::max(m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_T],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_WF]);

  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[1] = -4096;

  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[2] = 4096;

  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[3] = -4096;

  // Med  0:x_up(WINR) 1:x_low(WINL) 2:y_up(WINU) 3:y_low(WIND)
  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[0] =
      std::max(m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_F],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_CWF]);

  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[1] =
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[0];

  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[2] = 4096;

  m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[3] = -4096;
#endif
  // 4. Update PWB light area
  LIGHT_AREA_T* pPWBArea = &m_rPWBReferenceArea;

  // Reference area
  for (MINT32 i = LIB3A_AWB_MODE_DAYLIGHT; i < LIB3A_AWB_MODE_NUM; i++) {
    m_rAWBStatCfg[i].i4AWBXY_WINR[PWB_REFERENCE_AREA_INDEX] =
        pPWBArea->i4RightBound;
    m_rAWBStatCfg[i].i4AWBXY_WINL[PWB_REFERENCE_AREA_INDEX] =
        pPWBArea->i4LeftBound;
    m_rAWBStatCfg[i].i4AWBXY_WIND[PWB_REFERENCE_AREA_INDEX] =
        pPWBArea->i4LowerBound;
    m_rAWBStatCfg[i].i4AWBXY_WINU[PWB_REFERENCE_AREA_INDEX] =
        pPWBArea->i4UpperBound;
  }

  pPWBArea = &m_rPWBLightArea[PWB_LIGHT_DAYLIGHT];
  // Daylight neutral area
  m_rAWBStatCfg[LIB3A_AWB_MODE_DAYLIGHT].i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_DAYLIGHT].i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_DAYLIGHT].i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_DAYLIGHT].i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4UpperBound;

  pPWBArea = &m_rPWBLightArea[PWB_LIGHT_CLOUDY_D];
  // Cloudy daylight neutral area
  m_rAWBStatCfg[LIB3A_AWB_MODE_CLOUDY_DAYLIGHT]
      .i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_CLOUDY_DAYLIGHT]
      .i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_CLOUDY_DAYLIGHT]
      .i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_CLOUDY_DAYLIGHT]
      .i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4UpperBound;

  pPWBArea = &m_rPWBLightArea[PWB_LIGHT_SHADE];
  // Shade neutral area
  m_rAWBStatCfg[LIB3A_AWB_MODE_SHADE].i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_SHADE].i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_SHADE].i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_SHADE].i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4UpperBound;

  pPWBArea = &m_rPWBLightArea[PWB_LIGHT_TWILIGHT];
  // Twilight neutral area
  m_rAWBStatCfg[LIB3A_AWB_MODE_TWILIGHT].i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_TWILIGHT].i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_TWILIGHT].i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_TWILIGHT].i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4UpperBound;

  pPWBArea = &m_rPWBLightArea[PWB_LIGHT_F];
  // Twilight neutral area
  m_rAWBStatCfg[LIB3A_AWB_MODE_FLUORESCENT]
      .i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_FLUORESCENT]
      .i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_FLUORESCENT]
      .i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_FLUORESCENT]
      .i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4UpperBound;

  pPWBArea = &m_rPWBLightArea[PWB_LIGHT_WF];
  // Warm fluorescent neutral area
  m_rAWBStatCfg[LIB3A_AWB_MODE_WARM_FLUORESCENT]
      .i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_WARM_FLUORESCENT]
      .i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_WARM_FLUORESCENT]
      .i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_WARM_FLUORESCENT]
      .i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4UpperBound;

  pPWBArea = &m_rPWBLightArea[PWB_LIGHT_INCANDESCENT];
  // Incandescent neutral area
  m_rAWBStatCfg[LIB3A_AWB_MODE_INCANDESCENT]
      .i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_INCANDESCENT]
      .i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_INCANDESCENT]
      .i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_INCANDESCENT]
      .i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] = pPWBArea->i4UpperBound;

  pPWBArea = &m_rPWBLightArea[PWB_LIGHT_GRAY_WORLD];
  // Gray world neutral area
  m_rAWBStatCfg[LIB3A_AWB_MODE_GRAYWORLD].i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4RightBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_GRAYWORLD].i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4LeftBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_GRAYWORLD].i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4LowerBound;
  m_rAWBStatCfg[LIB3A_AWB_MODE_GRAYWORLD].i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] =
      pPWBArea->i4UpperBound;


/* for strobe off
  if (m_setFlashwin == 1) {  // set strobe window for precheck
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_STROBE] =
        m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_SHADE];

    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_STROBE] =
        m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_T];

    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_STROBE] =
        m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_DF];

    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_STROBE] =
        m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_F];
  } else {
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINR[AWB_LIGHT_STROBE] = 0;
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINL[AWB_LIGHT_STROBE] = 0;
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WIND[AWB_LIGHT_STROBE] = 0;
    m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_WINU[AWB_LIGHT_STROBE] = 0;
  }
*/
  // Test 3 illuminant flow for precheck
  int32_t m_set3illu = 0;
  getPropInt("vendor.debug.awb_mgr.set3illu", &m_set3illu, 0);
  if (m_set3illu == 1) {
    getPropInt("vendor.debug.awb_mgr.set3illu_low_xu",
               &m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[0], 0);
    getPropInt("vendor.debug.awb_mgr.set3illu_low_xl",
               &m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[1], 0);
    getPropInt("vendor.debug.awb_mgr.set3illu_low_yu",
               &m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[2], 0);
    getPropInt("vendor.debug.awb_mgr.set3illu_low_yl",
               &m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[3], 0);
    getPropInt("vendor.debug.awb_mgr.set3illu_med_xu",
               &m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[0], 0);
    getPropInt("vendor.debug.awb_mgr.set3illu_med_xl",
               &m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[1], 0);
    getPropInt("vendor.debug.awb_mgr.set3illu_med_yu",
               &m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[2], 0);
    getPropInt("vendor.debug.awb_mgr.set3illu_med_yl",
               &m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[3], 0);
    AWB_LOG_IF(
      m_i4DgbLog,
      "[3illuminant Config] Low(%d,%d,%d,%d), Mid(%d,%d,%d,%d) ",
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[0],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[1],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[2],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_LOW[3],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[0],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[1],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[2],
      m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4AWBXY_MED[3]);
  }
  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::AWBRAWPreGain1Config() {
  for (MINT32 awbMode = LIB3A_AWB_MODE_OFF; awbMode < LIB3A_AWB_MODE_NUM;
       awbMode++) {
    m_rAWBStatCfg[awbMode].i4PostGainR = m_rAWBRAWPreGain1.i4R;
    m_rAWBStatCfg[awbMode].i4PostGainG = m_rAWBRAWPreGain1.i4G;
    m_rAWBStatCfg[awbMode].i4PostGainB = m_rAWBRAWPreGain1.i4B;
  }

  AWB_LOG_LV(AWB_LOG_LV0,
          "[AWBRAWPreGain1Config()] i4PostGainR/G/B = %d/%d/%d\n",
          m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGainR,
          m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGainG,
          m_rAWBStatCfg[LIB3A_AWB_MODE_AUTO].i4PostGainB);

  return MTRUE;
}
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
/*
MBOOL AwbMgr::setStrobeNvramIdx(MINT32 const i4StrobeNvramIdx)
{
    if (m_i4StrobeNvramIdx != i4StrobeNvramIdx) {
        AWB_LOG_LV(AWB_LOG_LV0, "[%s()] m_i4StrobeNvramIdx: %d ==> %d \n",
        __FUNCTION__,
m_i4StrobeNvramIdx, i4StrobeNvramIdx); m_i4StrobeNvramIdx = i4StrobeNvramIdx;
    }

    return MTRUE;
}
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::setFlashCaliNvramIdx(MINT32 const i4FlashCaliNvramIdx){
    if (m_i4FlashCaliNvramIdx != i4FlashCaliNvramIdx) {
        AWB_LOG_LV(AWB_LOG_LV0, "[%s()] m_i4FlashCaliNvramIdx: %d ==> %d \n",
        __FUNCTION__,
m_i4FlashCaliNvramIdx, i4FlashCaliNvramIdx); m_i4FlashCaliNvramIdx =
i4FlashCaliNvramIdx;
    }

    return MTRUE;
}
*/
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AwbMgr::setNVRAMIndex(MUINT32 a_eNVRAMIndex) {
  if (m_i4AWBNvramIdx != a_eNVRAMIndex) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s()][%d] m_i4AWBNvramIdx: %d -> %d\n", __FUNCTION__,
      m_i4SensorIdx, m_i4AWBNvramIdx, a_eNVRAMIndex);

    m_i4AWBNvramIdx = a_eNVRAMIndex;
    m_bAWBNvramIdxChanged = MTRUE;

    if (m_pNVRAM_3A != NULL) {
      // getSensorResolution();

      if (!AWBInit()) {
        AWB_LOG_LV(AWB_LOG_LV0, "AWBInit() fail\n");
        return MFALSE;
      }
    }
  }

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::AWBInit() {
  AWB_LOG_IF(m_i4DgbLog, "[%s][%d]\n", __FUNCTION__, m_i4SensorIdx);
  MUINT32 awbMode = (MUINT32)m_eAWBMode;

  if (awbMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_eAWBMode is incorrect : %d ", __FUNCTION__, m_eAWBMode);
  }

  m_rAWBInitInput.awb_mode = m_eAWBMode;
  m_rAWBInitInput.nvram_idx = m_i4AWBNvramIdx;
  m_bStrobeModeChanged = MFALSE;
  m_bAWBModeChanged = MFALSE;
  m_bOneShotAWB = MTRUE;  // do one-shot AWB
  m_bInitState = MTRUE;   // init state

  // reset info
  memset(&m_ai3a_output, 0, sizeof(m_ai3a_output));

  MBOOL bDisable = 0;
  getPropInt("vendor.awb.otp.disable", &bDisable, 0);

  MBOOL bForceRead = 0;
  getPropInt("vendor.awb.otp.force.read", &bForceRead, 0);

  setAWBConfig(mAaoW, mAaoH);

  if (awbMode == LIB3A_AWB_MODE_MWB) {
    AWBAlgo_setAWBMode();
    LIGHT_AREA_T rLightArea = {0};
    AWBAlgo_getMWBLightArea(mMWBColorTemperature, rLightArea);

    m_rAWBStatCfg[awbMode].i4AWBXY_WINR[PWB_NEUTRAL_AREA_INDEX] =
        rLightArea.i4RightBound;
    m_rAWBStatCfg[awbMode].i4AWBXY_WINL[PWB_NEUTRAL_AREA_INDEX] =
        rLightArea.i4LeftBound;
    m_rAWBStatCfg[awbMode].i4AWBXY_WIND[PWB_NEUTRAL_AREA_INDEX] =
        rLightArea.i4LowerBound;
    m_rAWBStatCfg[awbMode].i4AWBXY_WINU[PWB_NEUTRAL_AREA_INDEX] =
        rLightArea.i4UpperBound;
  } else {
    AWBAlgo_setAWBMode();
  }

  AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[awbMode], mAaoW, mAaoH);

  m_rAWBOutput.rAWBInfo.rPregain1 = m_rAWBRAWPreGain1;
  AWBRAWPreGain1Config();

  m_bAWBNvramIdxChanged = MFALSE;

  // reset AWB state
  m_awb_state = MTK_CONTROL_AWB_STATE_INACTIVE;

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::getColorCorrectionGain(MFLOAT& fGain_R,
                                     MFLOAT& fGain_G,
                                     MFLOAT& fGain_B) {
  fGain_R = static_cast<MFLOAT>(m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R) /
            AWB_SCALE_UNIT;
  fGain_G = static_cast<MFLOAT>(m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G) /
            AWB_SCALE_UNIT;
  fGain_B = static_cast<MFLOAT>(m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B) /
            AWB_SCALE_UNIT;

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::setColorCorrectionGain(MFLOAT fGain_R,
                                     MFLOAT fGain_G,
                                     MFLOAT fGain_B) {
  m_rColorCorrectionGain.i4R =
      static_cast<MINT32>((fGain_R * AWB_SCALE_UNIT) + 0.5);
  m_rColorCorrectionGain.i4G =
      static_cast<MINT32>((fGain_G * AWB_SCALE_UNIT) + 0.5);
  m_rColorCorrectionGain.i4B =
      static_cast<MINT32>((fGain_B * AWB_SCALE_UNIT) + 0.5);

  if (m_eColorCorrectionMode == MTK_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX) {
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R = m_rColorCorrectionGain.i4R;
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G = m_rColorCorrectionGain.i4G;
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B = m_rColorCorrectionGain.i4B;

    // Assign RPG/PGN
    m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
    m_rAWBOutput.rAWBSyncInput_N3D.rStandbySyncGain.i4R =
    m_rAWBOutput.rAWBSyncInput_N3D.rCurrentGain.i4R =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;

    m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
    m_rAWBOutput.rAWBSyncInput_N3D.rStandbySyncGain.i4G =
    m_rAWBOutput.rAWBSyncInput_N3D.rCurrentGain.i4G =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;

    m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
    m_rAWBOutput.rAWBSyncInput_N3D.rStandbySyncGain.i4B =
    m_rAWBOutput.rAWBSyncInput_N3D.rCurrentGain.i4B =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;

    // Disable HDR-WB
    memset(m_rAWBOutput.private_info, 0, sizeof(m_rAWBOutput.private_info));

    setIspAwbInfo(m_u4SensorDev, m_rAWBOutput.rAWBInfo);
  }

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MBOOL AwbMgr::setColorCorrectionMode(MINT32 i4ColorCorrectionMode) {
  AWB_LOG_IF(m_i4DgbLog,
        "[%s][%d] (Mode=%d TRANSFORM_MATRIX=%d MODE_FAST=%d HIGH_QUALITY=%d)",
        __FUNCTION__, m_i4SensorIdx, i4ColorCorrectionMode,
        MTK_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX,
        MTK_COLOR_CORRECTION_MODE_FAST,
        MTK_COLOR_CORRECTION_MODE_HIGH_QUALITY);

  switch (i4ColorCorrectionMode) {
    case MTK_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX:
      m_eColorCorrectionMode = MTK_COLOR_CORRECTION_MODE_TRANSFORM_MATRIX;
      break;
    case MTK_COLOR_CORRECTION_MODE_FAST:
      m_eColorCorrectionMode = MTK_COLOR_CORRECTION_MODE_FAST;
      break;
    case MTK_COLOR_CORRECTION_MODE_HIGH_QUALITY:
      m_eColorCorrectionMode = MTK_COLOR_CORRECTION_MODE_HIGH_QUALITY;
      break;
    default:
      AWB_LOG_LV(AWB_LOG_LV0,
        "Incorrect color correction mode = %d", i4ColorCorrectionMode);
      break;
  }

  return MTRUE;
}

MBOOL AwbMgr::setAETargetMode(eAETargetMODE mode, MINT32 exp_num) {
  MUINT32 awbMode = (MUINT32)m_eAWBMode;

  if (awbMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_eAWBMode is incorrect : %d ", __FUNCTION__, m_eAWBMode);
  }

  m_eAETargetMode = mode;
  m_i4ValidExpNum = exp_num;
  switch (m_eAETargetMode) {
  case AE_MODE_NORMAL:
      m_AWBHDRInfo.eHdrMode = AWB_HDROFF_MODE;
      break;
  case AE_MODE_IVHDR_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_IVHDR_MODE;
      break;
  case AE_MODE_MVHDR_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_MVHDR_MODE;
      break;
  case AE_MODE_ZVHDR_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_ZVHDR_MODE;
      break;
  case AE_MODE_LE_FIX_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_LEHDR_MODE;
      break;
  case AE_MODE_SE_FIX_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_SEHDR_MODE;
      break;
  case AE_MODE_4CELL_MVHDR_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_4CELL_MHDR_MODE;
      break;
  case AE_MODE_MSTREAM_VHDR_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_MSTREAM_VHDR_MODE;
      break;
  case AE_MODE_MSTREAM_VHDR_RTO1X_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_MSTREAM_RTO1X_VHDR_MODE;
      break;
  case AE_MODE_STAGGER_2EXP_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_STAGGER_2EXP_MODE;
      break;
  case AE_MODE_STAGGER_3EXP_TARGET:
      m_AWBHDRInfo.eHdrMode = AWB_STAGGER_3EXP_MODE;
      break;
  default:
      AWB_LOG_LV(AWB_LOG_LV0,
        "E_AWB_UNSUPPORT_AETarget_MODE: %d\n", m_eAETargetMode);
      return (MFALSE);
      break;
  }

  if ((m_eAETargetMode == AE_MODE_IVHDR_TARGET) ||
      (m_eAETargetMode == AE_MODE_MVHDR_TARGET) ||
      (m_eAETargetMode == AE_MODE_ZVHDR_TARGET) ||
      (m_eAETargetMode == AE_MODE_4CELL_MVHDR_TARGET)) {
    // High bit mode (Support HDR) : LMT1 = (2^19)-1
    m_rAWBStatCfg[awbMode].i4PreGainLimitR =
        (m_statParam.i4PreGainLimitR << 3) | 7;
    m_rAWBStatCfg[awbMode].i4PreGainLimitG =
        (m_statParam.i4PreGainLimitG << 3) | 7;
    m_rAWBStatCfg[awbMode].i4PreGainLimitB =
        (m_statParam.i4PreGainLimitB << 3) | 7;

    // Valid data width : fix to (2^12)-1
    m_rAWBStatCfg[awbMode].i4ValidDataWidth = 0xFFF;

    // Multi-Exp statistic enable setting
    m_i4MultiExp_Stat_en = 0;

  } else if ((m_eAETargetMode == AE_MODE_MSTREAM_VHDR_TARGET) ||
              ((m_i4ValidExpNum > 1) &&
               ((m_eAETargetMode == AE_MODE_STAGGER_2EXP_TARGET) ||
                (m_eAETargetMode == AE_MODE_STAGGER_3EXP_TARGET)))) {
    // High bit mode (Support HDR) : LMT1 = (2^22)-1
    m_rAWBStatCfg[awbMode].i4PreGainLimitR =
        0x400000 - (0x1000 - m_statParam.i4PreGainLimitR);
    m_rAWBStatCfg[awbMode].i4PreGainLimitG =
        0x400000 - (0x1000 - m_statParam.i4PreGainLimitG);
    m_rAWBStatCfg[awbMode].i4PreGainLimitB =
        0x400000 - (0x1000 - m_statParam.i4PreGainLimitB);

    // Valid data width : fix to (2^18)-1
    m_rAWBStatCfg[awbMode].i4ValidDataWidth = 0x3FFFF;

    // Multi-Exp statistic enable setting
    if (m_i4HDRWB_method == AWB_HDR_METHOD_MULTI_GAIN)  // 2
      m_i4MultiExp_Stat_en = 1;
  } else {
    // Low bit mode (Not support HDR) : LMT1 = (2^16)-1
    m_rAWBStatCfg[awbMode].i4PreGainLimitR =
        0x10000 - (0x1000 - m_statParam.i4PreGainLimitR);
    m_rAWBStatCfg[awbMode].i4PreGainLimitG =
        0x10000 - (0x1000 - m_statParam.i4PreGainLimitG);
    m_rAWBStatCfg[awbMode].i4PreGainLimitB =
        0x10000 - (0x1000 - m_statParam.i4PreGainLimitB);

    // Valid data width : fix to (2^12)-1
    m_rAWBStatCfg[awbMode].i4ValidDataWidth = 0xFFF;

    // Multi-Exp statistic enable setting
    m_i4MultiExp_Stat_en = 0;
  }

  AWB_LOG_IF(m_i4DgbLog, "[%s][%d] m_eAETargetMode(%d) m_i4ValidExpNum(%d) "
    "m_i4HDRWB_method(%d) m_i4MultiExp_Stat_en(%d)\n", __FUNCTION__,
    m_i4SensorIdx, m_eAETargetMode, m_i4ValidExpNum, m_i4HDRWB_method,
    m_i4MultiExp_Stat_en);
  AWBAlgo_setAWBHdrMode();

  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

MBOOL AwbMgr::getAAOConfig(AWB_AAO_CONFIG_Param_T& rAWBConfig) {
  int BlockNumW = m_statParam.i4WindowNumX;
  int BlockNumH = m_statParam.i4WindowNumY;

  int PitchW = mAaoW / BlockNumW;
  int PitchH = mAaoH / BlockNumH;
  int SizeW = (PitchW / 2) * 2;
  int SizeH = (PitchH / 2) * 2;
  int OriginX = (mAaoW - PitchW * BlockNumW) / 2;
  int OriginY = (mAaoH - PitchH * BlockNumH) / 2;

  rAWBConfig.width = mAaoW;
  rAWBConfig.height = mAaoH;
  rAWBConfig.offset_x = OriginX;
  rAWBConfig.offset_y = OriginY;
  rAWBConfig.size_x = SizeW;
  rAWBConfig.size_y = SizeH;
  rAWBConfig.num_x = BlockNumW;
  rAWBConfig.num_y = BlockNumH;
  rAWBConfig.AAOStride = m_AAOStride;

  return MTRUE;
}

MBOOL AwbMgr::getSyncInfo(awb_output_sync_t& rAWBOutputN3d) {
  rAWBOutputN3d = m_rAWBOutputN3d;
  memcpy(&rAWBOutputN3d.light_prob_p0,
         &m_algo_rAWBOutput.awb_sync_input_n3d.rLightProb.i4P0,
         sizeof(MINT32) * AWB_LIGHT_NUM);
  memcpy(&rAWBOutputN3d.light_prob_p,
         &m_algo_rAWBOutput.awb_sync_input_n3d.rLightProb.i4P,
         sizeof(MINT32) * AWB_LIGHT_NUM);
  memcpy(&rAWBOutputN3d.private_info, &m_algo_rAWBOutput.private_info,
         sizeof(int32_t) * 40);
  memcpy(&rAWBOutputN3d.private_info_awbalgo, &m_algo_rAWBOutput.private_info,
         sizeof(int32_t) * 40);
  return MTRUE;
}

// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Face detection
// +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT AwbMgr::setFDenable(MBOOL bFDenable) {
  if (bFDenable != m_bFDenable) {
    AWB_LOG_IF(m_i4DgbLog,
      "[%s()] FDenable is from %d -> %d\n", __FUNCTION__, m_bFDenable,
      bFDenable);
    m_bFDenable = bFDenable;

    //  FD enable [1->0]: need set_fd_info to algo
    if (m_bFDenable == MFALSE) {
      m_bFaceAWBAreaChage = MTRUE;
    }
  }
  return MTRUE;
}

MRESULT AwbMgr::setFDInfo(MVOID* a_sFaces,
                          MINT32 i4tgwidth,
                          MINT32 i4tgheight) {
  MtkCameraFaceMetadata* pFaces =
      reinterpret_cast<MtkCameraFaceMetadata*>(a_sFaces);
  MUINT32 ifaceIdx = 0;
  m_bIsFD = MTRUE;

  if (CUST_ENABLE_FACE_AWB() == MTRUE) {
    if (pFaces == NULL) {
      AWB_LOG_LV(AWB_LOG_LV0,
        "[%s()] FD window is NULL pointer 1\n", __FUNCTION__);
      return MTRUE;
    }

    // First time with face to without face
    if (m_eAWBFDArea.count && (pFaces->number_of_faces == 0)) {
      m_bFaceAWBAreaChage = MTRUE;
      AWB_LOG_LV(AWB_LOG_LV0,
        "[%s()] First frame without face Count %d ->%d \n", __FUNCTION__,
        m_eAWBFDArea.count, pFaces->number_of_faces);
      memset(&m_eAWBFDArea, 0, sizeof(awb_fd_info_t));
    }

    int32_t fd_max = std::min(MAX_AWB_FD_COUNT, MAX_AWB_METER_AREAS);

    if ((m_bFDenable == MTRUE) && (m_bFDready == MTRUE)) {
      memset(&m_eAWBFDArea, 0, sizeof(awb_fd_info_t));
      // Define FD area number
      if (pFaces->number_of_faces > fd_max) {
        m_eAWBFDArea.count = fd_max;
      } else {
        m_eAWBFDArea.count = pFaces->number_of_faces;
      }
      m_eAWBFDArea.poseNum = pFaces->poseNum;
      m_eAWBFDArea.genderNum = pFaces->genderNum;
      m_eAWBFDArea.landmarkNum = pFaces->landmarkNum;
      // portrait
      m_eAWBFDArea.port_info.enable = pFaces->CNNFaces.PortEnable;
      m_eAWBFDArea.port_info.f_is_portrait = pFaces->CNNFaces.CnnResult1;
      m_eAWBFDArea.port_info.f_no_portrait = pFaces->CNNFaces.CnnResult0;
      m_eAWBFDArea.port_info.is_portrait = pFaces->CNNFaces.IsTrueFace;
      m_eAWBFDArea.ml_gender_dbg_info = pFaces->fld_GenderInfo[0];

      for (ifaceIdx = 0; ifaceIdx < m_eAWBFDArea.count; ifaceIdx++) {
        if ((ifaceIdx >= MAX_AWB_METER_AREAS) ||
            (ifaceIdx >= MAX_AWB_FD_COUNT)) {
          AWB_LOG_LV(AWB_LOG_LV0,
            "[%s()] face Count Idx(%d)/MAX_AWB_FD_COUNT(%d)/"
            "MAX_AWB_METER_AREAS(%d) mismatch \n", __FUNCTION__,
            ifaceIdx, MAX_AWB_FD_COUNT, MAX_AWB_METER_AREAS);
          break;
        }

        m_eAWBFDArea.areas[ifaceIdx].left = pFaces->faces[ifaceIdx].rect[0];
        m_eAWBFDArea.areas[ifaceIdx].right = pFaces->faces[ifaceIdx].rect[2];
        m_eAWBFDArea.areas[ifaceIdx].top = pFaces->faces[ifaceIdx].rect[1];
        m_eAWBFDArea.areas[ifaceIdx].bottom = pFaces->faces[ifaceIdx].rect[3];
        m_eAWBFDArea.areas[ifaceIdx].weight = 1;

        // new FD info
        m_eAWBFDArea.areas[ifaceIdx].id = pFaces->faces[ifaceIdx].id;
        m_eAWBFDArea.areas[ifaceIdx].type = pFaces->faces_type[ifaceIdx];
        m_eAWBFDArea.areas[ifaceIdx].motion[0] = pFaces->motion[ifaceIdx][0];
        m_eAWBFDArea.areas[ifaceIdx].motion[1] = pFaces->motion[ifaceIdx][1];

        // landmark cv,rip,rop
        m_eAWBFDArea.areas[ifaceIdx].landmark_cv = pFaces->fa_cv[ifaceIdx];
        m_eAWBFDArea.areas[ifaceIdx].landmark_rip = pFaces->fld_rip[ifaceIdx];
        m_eAWBFDArea.areas[ifaceIdx].landmark_rop = pFaces->fld_rop[ifaceIdx];

        if (pFaces->fa_cv[ifaceIdx] > 0) {
          // left eye, left/right
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_X0] =
              pFaces->leyex0[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_Y0] =
              pFaces->leyey0[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_X1] =
              pFaces->leyex1[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_Y1] =
              pFaces->leyey1[ifaceIdx];

          // left eye, up/down
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_UX] =
              pFaces->leyeux[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_UY] =
              pFaces->leyeuy[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_DX] =
              pFaces->leyedx[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_DY] =
              pFaces->leyedy[ifaceIdx];

          // right eye
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_X0] =
              pFaces->reyex0[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_Y0] =
              pFaces->reyey0[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_X1] =
              pFaces->reyex1[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_Y1] =
              pFaces->reyey1[ifaceIdx];

          // right eye, up/down
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_UX] =
              pFaces->reyeux[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_UY] =
              pFaces->reyeuy[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_DX] =
              pFaces->reyedx[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_DY] =
              pFaces->reyedy[ifaceIdx];

          // mouth
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_X0] =
              pFaces->mouthx0[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_Y0] =
              pFaces->mouthy0[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_X1] =
              pFaces->mouthx1[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_Y1] =
              pFaces->mouthy1[ifaceIdx];

          // nose
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_NOSE][AWB_LANDMARK_X0] =
              pFaces->nosex[ifaceIdx];
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_NOSE][AWB_LANDMARK_Y0] =
              pFaces->nosey[ifaceIdx];
        }

        // FD area info
        m_eAWBFDArea.areas[ifaceIdx].left =
            -1000 + m_eAWBFDArea.areas[ifaceIdx].left * 2000 / i4tgwidth;
        m_eAWBFDArea.areas[ifaceIdx].right =
            -1000 + m_eAWBFDArea.areas[ifaceIdx].right * 2000 / i4tgwidth;
        m_eAWBFDArea.areas[ifaceIdx].top =
            -1000 + m_eAWBFDArea.areas[ifaceIdx].top * 2000 / i4tgheight;
        m_eAWBFDArea.areas[ifaceIdx].bottom =
            -1000 + m_eAWBFDArea.areas[ifaceIdx].bottom * 2000 / i4tgheight;

        // Gender
        m_eAWBFDArea.areas[ifaceIdx].gender_info =
            pFaces->GenderLabel[ifaceIdx];

        if (pFaces->fa_cv[ifaceIdx] > 0) {
          // left eye
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_X0] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_X0] *
                  2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_Y0] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_Y0] *
                  2000 / i4tgheight;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_X1] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_X1] *
                  2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_Y1] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_Y1] *
                  2000 / i4tgheight;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_UX] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_UX] *
                  2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_UY] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_UY] *
                  2000 / i4tgheight;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_DX] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_DX] *
                  2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_DY] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_DY] *
                  2000 / i4tgheight;

          // right eye
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_X0] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_X0] *
                  2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_Y0] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_Y0] *
                  2000 / i4tgheight;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_X1] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_X1] *
                  2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_Y1] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_Y1] *
                  2000 / i4tgheight;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_UX] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_UX] *
                  2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_UY] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_UY] *
                  2000 / i4tgheight;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_DX] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_DX] *
                  2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_DY] =
              -1000 +
              m_eAWBFDArea.areas[ifaceIdx]
                      .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_DY] *
                  2000 / i4tgheight;

          // mouth
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_X0] =
              -1000 + m_eAWBFDArea.areas[ifaceIdx]
                              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_X0] *
                          2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_Y0] =
              -1000 + m_eAWBFDArea.areas[ifaceIdx]
                              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_Y0] *
                          2000 / i4tgheight;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_X1] =
              -1000 + m_eAWBFDArea.areas[ifaceIdx]
                              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_X1] *
                          2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_Y1] =
              -1000 + m_eAWBFDArea.areas[ifaceIdx]
                              .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_Y1] *
                          2000 / i4tgheight;

          // nose
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_NOSE][AWB_LANDMARK_X0] =
              -1000 + m_eAWBFDArea.areas[ifaceIdx]
                              .landmark[AWB_LANDMARK_NOSE][AWB_LANDMARK_X0] *
                          2000 / i4tgwidth;
          m_eAWBFDArea.areas[ifaceIdx]
              .landmark[AWB_LANDMARK_NOSE][AWB_LANDMARK_Y0] =
              -1000 + m_eAWBFDArea.areas[ifaceIdx]
                              .landmark[AWB_LANDMARK_NOSE][AWB_LANDMARK_Y0] *
                          2000 / i4tgheight;
        }

        // Race
        switch (pFaces->RaceLabel[ifaceIdx]) {
          case 0:
            m_eAWBFDArea.race_idx[ifaceIdx] = AWB_RACE_UNKNOWN;
            break;
          case 1:
            m_eAWBFDArea.race_idx[ifaceIdx] = AWB_RACE_ASIAN;
            break;
          case 2:
            m_eAWBFDArea.race_idx[ifaceIdx] = AWB_RACE_WHITE;
            break;
          case 3:
            m_eAWBFDArea.race_idx[ifaceIdx] = AWB_RACE_BLACK;
          break;
          case 4:
            m_eAWBFDArea.race_idx[ifaceIdx] = AWB_RACE_INDIAN;
            break;
          default:
            m_eAWBFDArea.race_idx[ifaceIdx] = AWB_RACE_UNKNOWN;
            break;
        }
        m_eAWBFDArea.race_cv[ifaceIdx][AWB_RACE_ASIAN] =
            pFaces->RaceCV[ifaceIdx][0];
        m_eAWBFDArea.race_cv[ifaceIdx][AWB_RACE_WHITE] =
            pFaces->RaceCV[ifaceIdx][1];
        m_eAWBFDArea.race_cv[ifaceIdx][AWB_RACE_BLACK] =
            pFaces->RaceCV[ifaceIdx][2];
        m_eAWBFDArea.race_cv[ifaceIdx][AWB_RACE_INDIAN] =
            pFaces->RaceCV[ifaceIdx][3];

        AWB_LOG_IF(m_i4DgbLog,
            "[%s():Race] Race_idx(%d), Race_cv(%d,%d,%d,%d)\n",
            __FUNCTION__, m_eAWBFDArea.race_idx[ifaceIdx],
            m_eAWBFDArea.race_cv[ifaceIdx][AWB_RACE_ASIAN],
            m_eAWBFDArea.race_cv[ifaceIdx][AWB_RACE_WHITE],
            m_eAWBFDArea.race_cv[ifaceIdx][AWB_RACE_BLACK],
            m_eAWBFDArea.race_cv[ifaceIdx][AWB_RACE_INDIAN]);

        AWB_LOG_IF(m_i4DgbLog,
            "[%s():Landmark][LEFT_EYE] Left: (%d,%d), Right:(%d,%d), "
            "Up:(%d,%d), Down:(%d,%d)\n",
            __FUNCTION__,
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_X0],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_Y0],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_X1],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_Y1],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_UX],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_UY],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_DX],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_LEFT_EYE][AWB_LANDMARK_DY]);

        AWB_LOG_IF(m_i4DgbLog,
            "[%s():Landmark][RIGHT_EYE] Left: (%d,%d), Right:(%d,%d), "
            "Up:(%d,%d), Down:(%d,%d)\n",
            __FUNCTION__,
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_X0],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_Y0],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_X1],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_Y1],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_UX],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_UY],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_DX],
            m_eAWBFDArea.areas[ifaceIdx]
                .landmark[AWB_LANDMARK_RIGHT_EYE][AWB_LANDMARK_DY]);

        AWB_LOG_IF(m_i4DgbLog,
                "[%s():Landmark][MOUTH] Left: (%d,%d), Right:(%d,%d)\n",
                __FUNCTION__,
                m_eAWBFDArea.areas[ifaceIdx]
                    .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_X0],
                m_eAWBFDArea.areas[ifaceIdx]
                    .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_Y0],
                m_eAWBFDArea.areas[ifaceIdx]
                    .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_X1],
                m_eAWBFDArea.areas[ifaceIdx]
                    .landmark[AWB_LANDMARK_MOUTH][AWB_LANDMARK_Y1]);

        AWB_LOG_IF(m_i4DgbLog,
                "[%s():Landmark][NOSE] Center: (%d,%d)\n", __FUNCTION__,
                m_eAWBFDArea.areas[ifaceIdx]
                    .landmark[AWB_LANDMARK_NOSE][AWB_LANDMARK_X0],
                m_eAWBFDArea.areas[ifaceIdx]
                    .landmark[AWB_LANDMARK_NOSE][AWB_LANDMARK_Y0]);

        AWB_LOG_IF(m_i4DgbLog,
                "[%s():Landmark] CV: %d, RIP: %d, ROP: %d \n", __FUNCTION__,
                m_eAWBFDArea.areas[ifaceIdx].landmark_cv,
                m_eAWBFDArea.areas[ifaceIdx].landmark_rip,
                m_eAWBFDArea.areas[ifaceIdx].landmark_rop);

        AWB_LOG_IF(m_i4DgbLog,
            "[%s():Modified] AWB FD meter area Idx:%d Left:%d Right:%d Top:%d "
            "Bottom:%d InitWidth:%d InitHeight:%d\n",
            __FUNCTION__, ifaceIdx, m_eAWBFDArea.areas[ifaceIdx].left,
            m_eAWBFDArea.areas[ifaceIdx].right,
            m_eAWBFDArea.areas[ifaceIdx].top,
            m_eAWBFDArea.areas[ifaceIdx].bottom, m_eZoomWinInfo.x_width,
            m_eZoomWinInfo.y_height);
        AWB_LOG_IF(m_i4DgbLog,
            "[%s():Previous] AWB FD meter area Idx:%d Left:%d Right:%d Top:%d "
            "Bottom:%d \n",
            __FUNCTION__, ifaceIdx, pFaces->faces[ifaceIdx].rect[0],
            pFaces->faces[ifaceIdx].rect[1], pFaces->faces[ifaceIdx].rect[2],
            pFaces->faces[ifaceIdx].rect[3]);

        m_bFaceAWBAreaChage = MTRUE;
      }
      AWB_LOG_IF(m_i4DgbLog,
                 "[%s()] m_u4SensorDev:%d Face Num:%d Pose Num:%d "
                 "Gender Num:%d Landmark Num:%d FaceAWBChange:%d "
                 "Portrait %d/%f/%f/%d",
                 __FUNCTION__, m_u4SensorDev, m_eAWBFDArea.count,
                 m_eAWBFDArea.poseNum, m_eAWBFDArea.genderNum,
                 m_eAWBFDArea.landmarkNum,
                 m_bFaceAWBAreaChage, m_eAWBFDArea.port_info.enable,
                 m_eAWBFDArea.port_info.f_is_portrait,
                 m_eAWBFDArea.port_info.f_no_portrait,
                 m_eAWBFDArea.port_info.is_portrait);
    }
  } else {
    AWB_LOG_IF(m_i4DgbLog,
      "[%s()] face AWB is disabled(%d) or not ready(%d) ", __FUNCTION__,
      m_bFDenable, m_bFDready);
  }

  AWB_LOG_IF(
      m_i4DbgCatEnable,
      "[CAT][AWB] sensor_index:%d FDNum:%d "
      "FaceL_0:%d FaceT_0:%d FaceL_1:%d FaceT_1:%d FaceL_2:%d FaceT_2:%d\n",
      m_i4SensorIdx, m_eAWBFDArea.count, m_eAWBFDArea.areas[0].left,
      m_eAWBFDArea.areas[0].top, m_eAWBFDArea.areas[1].left,
      m_eAWBFDArea.areas[1].top, m_eAWBFDArea.areas[2].left,
      m_eAWBFDArea.areas[2].top);

  return MTRUE;
}

MRESULT AwbMgr::setZoomWinInfo(MUINT32 u4XOffset,
                               MUINT32 u4YOffset,
                               MUINT32 u4Width,
                               MUINT32 u4Height) {
  if ((u4XOffset <= 8192) && (u4YOffset <= 8192) && (u4Width <= 16384) &&
      (u4Height <= 16384)) {
    if ((m_eZoomWinInfo.x_offset != u4XOffset) ||
        (m_eZoomWinInfo.x_width != u4Width) ||
        (m_eZoomWinInfo.y_offset != u4YOffset) ||
        (m_eZoomWinInfo.y_height != u4Height)) {
      m_eZoomWinInfo.zoom_change = MTRUE;
      m_eZoomWinInfo.x_offset = u4XOffset;
      m_eZoomWinInfo.x_width = u4Width;
      m_eZoomWinInfo.y_offset = u4YOffset;
      m_eZoomWinInfo.y_height = u4Height;
    }
  } else {
    AWB_LOG_LV(AWB_LOG_LV0,
            "[%s()] Wrong zoom window size %d/%d/%d/%d\n", __FUNCTION__,
            u4XOffset, u4Width, u4YOffset, u4Height);
  }
  return MTRUE;
}

MRESULT AwbMgr::getFocusArea(std::vector<MINT32>& vecOut,
                             MINT32 i4tgwidth,
                             MINT32 i4tgheight) {
  vecOut.clear();

  /*
   * The order of vector vecOut is :
   * type -> number of ROI -> left of ROI1 -> top of ROI1 -> right of ROI1 ->
   * bottom of ROI1 -> result of ROI1 -> left of ROI2 -> top of ROI2 -> right of
   * ROI2 -> bottom of ROI2 -> result of ROI2 -> etc.
   */

  if (m_eAWBFDArea.count != 0) {
    MINT32 type = 0;  // Face AWB
    vecOut.push_back(type);
    MINT32 number = static_cast<MINT32>(m_eAWBFDArea.count);
    vecOut.push_back(number);

    for (MINT32 ifaceIdx = 0; ifaceIdx < number; ifaceIdx++) {
      MINT32 i4Left =
          (m_eAWBFDArea.areas[ifaceIdx].left + 1000) * i4tgwidth / 2000;
      MINT32 i4Top =
          (m_eAWBFDArea.areas[ifaceIdx].top + 1000) * i4tgheight / 2000;
      MINT32 i4Right =
          (m_eAWBFDArea.areas[ifaceIdx].right + 1000) * i4tgwidth / 2000;
      MINT32 i4Bottom =
          (m_eAWBFDArea.areas[ifaceIdx].bottom + 1000) * i4tgheight / 2000;
      MINT32 i4result = 0;

      vecOut.push_back(i4Left);
      vecOut.push_back(i4Top);
      vecOut.push_back(i4Right);
      vecOut.push_back(i4Bottom);
      vecOut.push_back(i4result);

      AWB_LOG_IF(m_i4DgbLog,
                 "[%s()] AWB FD meter area Idx:%d Left:%d => %d Top:%d => %d "
                 "Right:%d => %d Bottom:%d => %d TGWidth:%d TGHeight:%d\n",
                 __FUNCTION__, ifaceIdx, i4Left,
                 m_eAWBFDArea.areas[ifaceIdx].left, i4Top,
                 m_eAWBFDArea.areas[ifaceIdx].top, i4Right,
                 m_eAWBFDArea.areas[ifaceIdx].right, i4Bottom,
                 m_eAWBFDArea.areas[ifaceIdx].bottom, i4tgwidth, i4tgheight);
    }
  } else {
    MINT32 type = 0;  // Face AWB
    vecOut.push_back(type);

    MINT32 number = 0;
    vecOut.push_back(number);
  }

  return MTRUE;
}

MBOOL AwbMgr::setMWBColorTemperature(int colorTemperature) {
  if (colorTemperature != mMWBColorTemperature) {
    mMWBColorTemperature = colorTemperature;
    mIsMwbCctChanged = MTRUE;
  }

  if (colorTemperature < MWBMIN)
    mIsMwbCctChanged = MFALSE;
  AWB_LOG_IF(m_i4DgbLog,
             "[%s] colorTemperature mMWBColorTemperature "
             "mIsMwbCctChanged %d/%d/%d\n",
             __FUNCTION__, colorTemperature, mMWBColorTemperature,
             mIsMwbCctChanged);
  return MTRUE;
}

MBOOL AwbMgr::SetMainFlashInfo(MBOOL is_main_flash_on) {
  m_bIsMainFlashOn = is_main_flash_on;
  AWB_LOG_IF(m_i4DgbLog, "[%s] m_bIsMainFlashOn %d \n", __FUNCTION__,
             m_bIsMainFlashOn);
  return MTRUE;
}

// ISP7.0
MVOID AwbMgr::CustAWB(AWB_ALGO_INPUT_T& a_rAWBInput,
                      const MVOID* awb_stat,
                      AWB_GAIN_T& a_rPregain1,
                      AWB_ALGO_OUTPUT_T& a_rAWBOutput) {
  memset(&a_rAWBInput.rCustAWBGain, 0, sizeof(AWB_GAIN_T));
#if 0
  awb_input_t rAWBInput = { 0 };
  rAWBInput.awb_lock = a_rAWBInput.bAWBLock;
  rAWBInput.is_strobe_fired = a_rAWBInput.bIsStrobeFired;
  rAWBInput.awb_speed_mode = a_rAWBInput.eAWBSpeedMode;
  rAWBInput.awb_state = a_rAWBInput.i4AWBState;
  rAWBInput.max_fps = a_rAWBInput.i4MaxFPS;
  rAWBInput.scene_lv = a_rAWBInput.i4SceneLV;
  rAWBInput.sensor_mode = a_rAWBInput.i4SensorMode;
  rAWBInput.stat_line_size = a_rAWBInput.i4StatLineSize;
  rAWBInput.awb_stat_buf = const_cast<MVOID*>(a_rAWBInput.pAWBStatBuf);
  rAWBInput.cust_awb_gain = a_rAWBInput.rCustAWBGain;
  rAWBInput.awb_aao_mode = a_rAWBInput.u4AWBAAOMode;
  rAWBInput.exposure_time = a_rAWBInput.u4ExposureTime;
  // for Vgamma
  rAWBInput.rAWBLtmInfo.u4GlobalLtmCT = m_AWBLTMInfo.u4GlobalLtmCT;
  rAWBInput.rAWBLtmInfo.u4GlobalLtmTP = m_AWBLTMInfo.u4GlobalLtmTP;
  rAWBInput.rAWBLtmInfo.u4LtmMode = m_AWBLTMInfo.u4LtmMode;
  rAWBInput.rAWBHdrInfo.u4HdrRatio = m_AWBHDRInfo.u4HdrRatio;
  rAWBInput.rAWBHdrInfo.eHdrMode = m_AWBHDRInfo.eHdrMode;
  /*-------Get AWB Statistic Data Sample Code-------*/

  const aao_raw_data *pawb_stat = (const aao_raw_data*)awb_stat;

  /*--------------------CustAWB--------------------*/
  MINT32 m_i4CCT;
  MBOOL m_bIsAWBStable; /*!< MTRUE: AWB is stable */
  AWB_GAIN_T rCustAWBGain = {512, 512, 512};
  AWB_GAIN_T rAWBGainOutput = {512, 512, 512};
  AWB_STROBE_MODE_T stb_mode = (rAWBInput.is_strobe_fired == 1) ?
                               AWB_STROBE_MODE_ON : AWB_STROBE_MODE_OFF;
  /*! <Algorithm Kernel ++ */

  /*!< Algorithm Kernel -- */
  m_i4CCT = color temperature
  rCustAWBGain = Algorithm result
  m_bIsAWBStable = is AWB Converge to target
  /*-----------Assignment Output Format-------------*/
  MINT32 m_i4SceneLV = rAWBInput.scene_lv;
  MINT32 m_i4AWBStat = rAWBInput.awb_state;
  rAWBGainOutput.i4R = rCustAWBGain.i4R * a_rPregain1.i4R / 512;
  rAWBGainOutput.i4G = rCustAWBGain.i4G * a_rPregain1.i4G / 512;
  rAWBGainOutput.i4B = rCustAWBGain.i4B * a_rPregain1.i4B / 512;
  /*!< Normalize rAWBGainOutput to make sure minimum gain is 512 ++ */

  /*!< Normalize rAWBGainOutput to make sure minimum gain is 512 -- */
  if (stb_mode == AWB_STROBE_MODE_ON) {
    if (m_i4AWBStat == AWB_STATE_CAPTURE) {
        a_rAWBOutput.rCaptureAWBGain = rAWBGainOutput;
        a_rAWBOutput.rCaptureFullWBGain = rAWBGainOutput;
    } else {
        a_rAWBOutput.rPreviewStrobeAWBGain = rAWBGainOutput;
        a_rAWBOutput.rPreviewFullWBGain = rAWBGainOutput;
        a_rAWBOutput.rPreviewStrobeRAWPreGain2 = rCustAWBGain;
        a_rAWBOutput.rAWBInfo.i4CCT = m_i4CCT;
    }
  } else {
  if (m_i4AWBStat == AWB_STATE_CAPTURE) {
      a_rAWBOutput.rCaptureAWBGain = rAWBGainOutput;
      a_rAWBOutput.rCaptureFullWBGain = rAWBGainOutput;
  } else {
      a_rAWBOutput.rPreviewAWBGain = rAWBGainOutput;
      a_rAWBOutput.rPreviewFullWBGain = rAWBGainOutput;
      a_rAWBOutput.rPreviewRAWPreGain2 = rCustAWBGain;
    }
    a_rAWBOutput.rAWBInfo.i4CCT = m_i4CCT;
  }
  a_rAWBOutput.rAWBInfo.rAlgGain = rCustAWBGain;
  a_rAWBOutput.rAWBInfo.scene_lv = m_i4SceneLV;
  a_rAWBOutput.rAWBInfo.awb_stable = m_bIsAWBStable;
  a_rAWBOutput.rAWBInfo.rCurrentAWBGain = rAWBGainOutput;
  a_rAWBOutput.rAWBInfo.rCurrentFullAWBGain = rAWBGainOutput;
  a_rAWBOutput.rAWBInfo.rPregain1 = a_rPregain1;
  /*!< lock awb */
  a_rAWBOutput.rAWBInfo.awb_lock = 0;
  /*!< AWB gain with preference */
  a_rAWBOutput.rAWBInfo.rAwbGainPref = rAWBGainOutput;
  /*!< AWB gain without preference */
  a_rAWBOutput.rAWBInfo.rAwbGainNoPref = rAWBGainOutput;
  memset(&a_rAWBOutput.private_info, 0, sizeof(int32_t) * 40);
#endif
}

// ISP6.0
MBOOL AwbMgr::setAWBInfo(AWB_INFO_T& rAWBInfo) {
  m_ISP_AWBInfo.cct = rAWBInfo.i4CCT;
  m_ISP_AWBInfo.sat_ratio = 1;  // set default temporarily

  MUINT32 rCscCCM[9] = {0x200, 0, 0, 0, 0x200, 0, 0, 0, 0x200};  // Bayer
  memcpy(&m_ISP_AWBInfo.csc_ccm, &rCscCCM, sizeof(rCscCCM));
  // set Custom CCM Info
  m_ISP_AWBInfo.custom_ccm.enable = rAWBInfo.bCustCCMEnable;
  memcpy(m_ISP_AWBInfo.custom_ccm.ccm, rAWBInfo.rCustCCM,
         sizeof(rAWBInfo.rCustCCM));

  if ((0 == m_ISP_AWBInfo.rpg.i4R) || (0 == m_ISP_AWBInfo.pgn.i4R)) {
    m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
        rAWBInfo.rCurrentAWBGain.i4R;
    m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
        rAWBInfo.rCurrentAWBGain.i4G;
    m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
        rAWBInfo.rCurrentAWBGain.i4B;
  }

  memcpy(&m_ISP_AWBInfo.awbgain_nopref, &rAWBInfo.rAwbGainNoPref,
         sizeof(rAWBInfo.rAwbGainNoPref));

  memcpy(&m_ISP_AWBInfo.current_awbgain, &rAWBInfo.rCurrentAWBGain,
         sizeof(rAWBInfo.rCurrentAWBGain));
  m_ISP_AWBInfo.fluorescent_index = rAWBInfo.i4FluorescentIndex;

  memcpy(&m_ISP_AWBInfo.pregain1, &rAWBInfo.rPregain1,
         sizeof(rAWBInfo.rPregain1));

  memcpy(&m_ISP_AWBInfo.csc_ccm, &rAWBInfo.rCscCCM, sizeof(rAWBInfo.rCscCCM));

  m_ISP_AWBInfo.awb_lock = rAWBInfo.awb_lock;

  return MTRUE;
}

/*
MRESULT AwbMgr::
configReg(AWBResultConfig_T *pResultConfig) {
    memcpy(pResultConfig, &m_sAWBResultConfig, sizeof(AWBResultConfig_T));
    return MTRUE;
}
*/
/*
MBOOL AwbMgr::getPostgain(AWB_GAIN_T& rPostgain)
{
    rPostgain.i4R = m_Postgain.i4R;
    rPostgain.i4G = m_Postgain.i4G;
    rPostgain.i4B = m_Postgain.i4B;

    return MTRUE;
}
*/

MBOOL AwbMgr::setPostgain(AWB_GAIN_T rPostgain) {
  MUINT32 awbMode = (MUINT32)m_eAWBMode;
  if (m_eAWBMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_eAWBMode is incorrect : %d ", __FUNCTION__, m_eAWBMode);
  }

  if (!m_bPostgainLock) {
    m_rAWBStatCfg[awbMode].i4PostGainR = rPostgain.i4R;
    m_rAWBStatCfg[awbMode].i4PostGainG = rPostgain.i4G;
    m_rAWBStatCfg[awbMode].i4PostGainB = rPostgain.i4B;

    AWB_LOG_IF(m_i4DgbLog, "[%s] i4PostGain: %d/%d/%d \n", __FUNCTION__,
               m_rAWBStatCfg[awbMode].i4PostGainR,
               m_rAWBStatCfg[awbMode].i4PostGainG,
               m_rAWBStatCfg[awbMode].i4PostGainB);
  }

  return MTRUE;
}

MBOOL AwbMgr::setPostgainLock(MBOOL bPostgainLock) {
  if (m_bPostgainLock != bPostgainLock) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_bPostgainLock: %d=>%d \n", __FUNCTION__, m_bPostgainLock,
            bPostgainLock);
    m_bPostgainLock = bPostgainLock;
  }

  return MTRUE;
}

MBOOL AwbMgr::getAWBStatInfo(awb_stat_info_t& rAWBStatInfo) {
  MUINT32 awbMode = (MUINT32)m_eAWBMode;
  if (awbMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_eAWBMode is incorrect : %d ", __FUNCTION__, m_eAWBMode);
  }

  rAWBStatInfo.windowsize_x = m_rAWBStatCfg[awbMode].i4WindowSizeX;
  rAWBStatInfo.windowsize_y = m_rAWBStatCfg[awbMode].i4WindowSizeY;
  rAWBStatInfo.lowthreshold_r = m_rAWBStatCfg[awbMode].i4LowThresholdR;
  rAWBStatInfo.lowthreshold_g = m_rAWBStatCfg[awbMode].i4LowThresholdG;
  rAWBStatInfo.lowthreshold_b = m_rAWBStatCfg[awbMode].i4LowThresholdB;
  rAWBStatInfo.highthreshold_r = m_rAWBStatCfg[awbMode].i4HighThresholdR;
  rAWBStatInfo.highthreshold_g = m_rAWBStatCfg[awbMode].i4HighThresholdG;
  rAWBStatInfo.highthreshold_b = m_rAWBStatCfg[awbMode].i4HighThresholdB;
  rAWBStatInfo.linear_output_en = m_rAWBStatCfg[awbMode].i4StatMode;

  rAWBStatInfo.aao_stride = m_AAOStride;
  rAWBStatInfo.crop_x = m_rAWBStatCfg[awbMode].i4WindowOriginX;
  rAWBStatInfo.crop_y = m_rAWBStatCfg[awbMode].i4WindowOriginY;
  rAWBStatInfo.crop_width = mAaoW;
  rAWBStatInfo.crop_height = mAaoH;

  // rAWBStatInfo.aisa_enable = m_i4AISANvramEnable;
  // rAWBStatInfo.aima_enable = m_i4AIMANvramEnable;

  rAWBStatInfo.postgain.i4R = m_rAWBStatCfg[awbMode].i4PostGainR;
  rAWBStatInfo.postgain.i4G = m_rAWBStatCfg[awbMode].i4PostGainG;
  rAWBStatInfo.postgain.i4B = m_rAWBStatCfg[awbMode].i4PostGainB;

  rAWBStatInfo.blocknum_x = m_rAWBStatCfg[awbMode].i4WindowNumX;
  rAWBStatInfo.blockbum_y = m_rAWBStatCfg[awbMode].i4WindowNumY;
  rAWBStatInfo.pitch_x = m_rAWBStatCfg[awbMode].i4WindowPitchX;
  rAWBStatInfo.pitch_y = m_rAWBStatCfg[awbMode].i4WindowPitchY;
  rAWBStatInfo.size_x = m_rAWBStatCfg[awbMode].i4WindowSizeX;
  rAWBStatInfo.size_y = m_rAWBStatCfg[awbMode].i4WindowSizeY;
  rAWBStatInfo.origin_x = m_rAWBStatCfg[awbMode].i4WindowOriginX;
  rAWBStatInfo.origin_y = m_rAWBStatCfg[awbMode].i4WindowOriginY;

  AWB_LOG_IF(
      m_i4DgbLog,
      "[%s] winSizeX/winSizeY: %d/%d LowThreshold: %d/%d/%d HighThreshold: "
      "%d/%d/%d i4LinearOutputEn: %d, AAOStride: %d, crop x/y: %d/%d, crop "
      "w/h: %d/%d, i4AISA_enable/i4AIMA_enable: %d/%d, postgain:%d/%d/%d \n",
      __FUNCTION__, rAWBStatInfo.windowsize_x, rAWBStatInfo.windowsize_y,
      rAWBStatInfo.lowthreshold_r, rAWBStatInfo.lowthreshold_g,
      rAWBStatInfo.lowthreshold_b, rAWBStatInfo.highthreshold_r,
      rAWBStatInfo.highthreshold_g, rAWBStatInfo.highthreshold_b,
      rAWBStatInfo.linear_output_en, rAWBStatInfo.aao_stride,
      rAWBStatInfo.crop_x, rAWBStatInfo.crop_y, rAWBStatInfo.crop_width,
      rAWBStatInfo.crop_height, rAWBStatInfo.aisa_enable,
      rAWBStatInfo.aima_enable, rAWBStatInfo.postgain.i4R,
      rAWBStatInfo.postgain.i4G, rAWBStatInfo.postgain.i4B);

  return MTRUE;
}

MBOOL AwbMgr::setAWBStatInfo(awb_stat_info_t rAWBStatInfo) {
  MUINT32 awbMode = (MUINT32)m_eAWBMode;
  if (awbMode >= LIB3A_AWB_MODE_NUM) {
    awbMode = 0;
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] m_eAWBMode is incorrect : %d ", __FUNCTION__, m_eAWBMode);
  }

  m_rAWBStatCfg[awbMode].i4StatMode = rAWBStatInfo.linear_output_en;

  // set postgain
  if (!m_bPostgainLock) {
    m_rAWBStatCfg[awbMode].i4PostGainR = rAWBStatInfo.postgain.i4R;
    m_rAWBStatCfg[awbMode].i4PostGainG = rAWBStatInfo.postgain.i4G;
    m_rAWBStatCfg[awbMode].i4PostGainB = rAWBStatInfo.postgain.i4B;

    m_rAWBStatCfg[awbMode].i4PostGainR = rAWBStatInfo.postgain.i4R;
    m_rAWBStatCfg[awbMode].i4PostGainG = rAWBStatInfo.postgain.i4G;
    m_rAWBStatCfg[awbMode].i4PostGainB = rAWBStatInfo.postgain.i4B;
  }

  AWB_LOG_IF(
      m_i4DgbLog,
      "[%s] i4LinearOutputEn: %d m_bPostgainLock: %d i4PostGain: %d/%d/%d \n",
      __FUNCTION__, m_rAWBStatCfg[awbMode].i4StatMode, m_bPostgainLock,
      m_rAWBStatCfg[awbMode].i4PostGainR,
      m_rAWBStatCfg[awbMode].i4PostGainG,
      m_rAWBStatCfg[awbMode].i4PostGainB);

  return MTRUE;
}

MINT32 AwbMgr::updateRTVString(char* stringBuffer) {
#define MAX_EXTRACOLOR_NUM (8)
  MINT32 totalCount = 0;
  MINT32 tmpEnum;
  MINT32 tmpValue;
  AWB_RT_DEBUG_INFO_T rAWBRTDebugInfo = {0};

  AWBAlgo_getRTDebugInfo(rAWBRTDebugInfo);

  if (!stringBuffer) {
    return totalCount;
  } else {
    char tmpString[32] = {'\0'};
    MINT32 n = snprintf(tmpString, sizeof(tmpString),
                        "AWB[%d]ReqNum[%d]:", m_i4SensorIdx, m_i4MagicNum);
    MINT32 totalLength = 0;
    strncpy(stringBuffer, tmpString, n);
    MINT32 startId, endId;

    switch (m_i4RtvGroupId) {
      case 1:  // Probability info
        startId = static_cast<int>(E_RTV_AWB_P_STB);
        endId = static_cast<int>(E_RTV_AWB_P_DF);
        break;
      case 2:  // High,low CCT offset
        startId = static_cast<int>(E_RTV_AWB_DAY_LOCUS_OFFSET_T);
        endId = static_cast<int>(E_RTV_AWB_NEW_OFFSET_S);
        break;
      case 3:  // Extra color
        startId = static_cast<int>(E_RTV_AWB_EXTRACOLOR0_WT);
        endId = static_cast<int>(E_RTV_AWB_SKYDETECT_LUTIDX);
        break;
      case 4:  // FD general
        startId = static_cast<int>(E_RTV_AWB_FACE_DETECT);
        endId = static_cast<int>(E_RTV_AWB_FACEAST_GAINPROB_SUM);
        break;
      case 5:  // FD detail
        startId = static_cast<int>(E_RTV_AWB_FACEPREF_PROB);
        endId = static_cast<int>(E_RTV_AWB_FACEAST_SHIFT);
        break;
      case 6:  // All
        startId = static_cast<int>(E_RTV_AWB_SCENE_LV);
        endId = static_cast<int>(E_RTV_AWB_FACEAST_SHIFT);
        break;
      case 0:  // Basic
      default:
        startId = static_cast<int>(E_RTV_AWB_SCENE_LV);
        endId = static_cast<int>(E_RTV_AWB_NOPREF_GAIN_B);
        break;
    }

    AWB_LOG_IF(m_i4DgbLog, "%s GroupId(%d): [%d] - [%d]", __FUNCTION__,
               m_i4RtvGroupId, startId, endId);

    MINT32 i4ExtraColorCount = 0;

    for (int i = startId; i <= endId; i++) {
      tmpEnum = i;
      tmpValue = -1;

      if (((i >= E_RTV_AWB_EXTRACOLOR0_WT) &&
           (i <= E_RTV_AWB_EXTRACOLOR15_WT)) &&
          ((rAWBRTDebugInfo.i4ExtraColorWt[i - E_RTV_AWB_EXTRACOLOR0_WT] ==
            0) ||
           (i4ExtraColorCount >= MAX_EXTRACOLOR_NUM))) {
        /*
         * Only record 8 extra color windows
         */
        continue;
      }

      memset(tmpString, 0, sizeof(tmpString));
      switch (i) {
        case E_RTV_AWB_SCENE_LV:
          tmpValue = m_rAWBOutput.rAWBInfo.scene_lv;
          break;
        case E_RTV_AWB_RELIABLE_MODE:
          tmpValue = rAWBRTDebugInfo.i4ReliableMode;
          break;
        case E_RTV_AWB_GAIN_R:
          tmpValue = m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
          break;
        case E_RTV_AWB_GAIN_G:
          tmpValue = m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
          break;
        case E_RTV_AWB_GAIN_B:
          tmpValue = m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
          break;
        case E_RTV_AWB_CCT:
          tmpValue = m_rAWBOutput.rAWBInfo.i4CCT;
          break;
        case E_RTV_AWB_NOPREF_GAIN_R:
          tmpValue = rAWBRTDebugInfo.i4AWBNoPrefGainR;
          break;
        case E_RTV_AWB_NOPREF_GAIN_G:
          tmpValue = rAWBRTDebugInfo.i4AWBNoPrefGainG;
          break;
        case E_RTV_AWB_NOPREF_GAIN_B:
          tmpValue = rAWBRTDebugInfo.i4AWBNoPrefGainB;
          break;
        case E_RTV_AWB_DAY_LOCUS_OFFSET_T:
          tmpValue = rAWBRTDebugInfo.i4DaylightLocusOffsetT;
          break;
        case E_RTV_AWB_NEW_OFFSET_T:
          tmpValue = rAWBRTDebugInfo.i4DaylightLocusNewOffsetT;
          break;
        case E_RTV_AWB_DAY_LOCUS_OFFSET_WF:
          tmpValue = rAWBRTDebugInfo.i4DaylightLocusOffsetWF;
          break;
        case E_RTV_AWB_NEW_OFFSET_WF:
          tmpValue = rAWBRTDebugInfo.i4DaylightLocusNewOffsetWF;
          break;
        case E_RTV_AWB_DAY_LOCUS_OFFSET_S:
          tmpValue = rAWBRTDebugInfo.i4DaylightLocusOffsetS;
          break;
        case E_RTV_AWB_NEW_OFFSET_S:
          tmpValue = rAWBRTDebugInfo.i4DaylightLocusNewOffsetS;
          break;
        case E_RTV_AWB_P_STB:
          tmpValue = m_rAWBOutput.rAWBInfo.rProb.i4P[AWB_LIGHT_STROBE];
          break;
        case E_RTV_AWB_P_T:
          tmpValue = m_rAWBOutput.rAWBInfo.rProb.i4P[AWB_LIGHT_T];
          break;
        case E_RTV_AWB_P_WF:
          tmpValue = m_rAWBOutput.rAWBInfo.rProb.i4P[AWB_LIGHT_WF];
          break;
        case E_RTV_AWB_P_F:
          tmpValue = m_rAWBOutput.rAWBInfo.rProb.i4P[AWB_LIGHT_F];
          break;
        case E_RTV_AWB_P_CWF:
          tmpValue = m_rAWBOutput.rAWBInfo.rProb.i4P[AWB_LIGHT_CWF];
          break;
        case E_RTV_AWB_P_D:
          tmpValue = m_rAWBOutput.rAWBInfo.rProb.i4P[AWB_LIGHT_DAYLIGHT];
          break;
        case E_RTV_AWB_P_S:
          tmpValue = m_rAWBOutput.rAWBInfo.rProb.i4P[AWB_LIGHT_SHADE];
          break;
        case E_RTV_AWB_P_DF:
          tmpValue = m_rAWBOutput.rAWBInfo.rProb.i4P[AWB_LIGHT_DF];
          break;
        case E_RTV_AWB_EXTRACOLOR0_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[0];
          break;
        case E_RTV_AWB_EXTRACOLOR1_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[1];
          break;
        case E_RTV_AWB_EXTRACOLOR2_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[2];
          break;
        case E_RTV_AWB_EXTRACOLOR3_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[3];
          break;
        case E_RTV_AWB_EXTRACOLOR4_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[4];
          break;
        case E_RTV_AWB_EXTRACOLOR5_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[5];
          break;
        case E_RTV_AWB_EXTRACOLOR6_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[6];
          break;
        case E_RTV_AWB_EXTRACOLOR7_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[7];
          break;
        case E_RTV_AWB_EXTRACOLOR8_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[8];
          break;
        case E_RTV_AWB_EXTRACOLOR9_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[9];
          break;
        case E_RTV_AWB_EXTRACOLOR10_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[10];
          break;
        case E_RTV_AWB_EXTRACOLOR11_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[11];
          break;
        case E_RTV_AWB_EXTRACOLOR12_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[12];
          break;
        case E_RTV_AWB_EXTRACOLOR13_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[13];
          break;
        case E_RTV_AWB_EXTRACOLOR14_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[14];
          break;
        case E_RTV_AWB_EXTRACOLOR15_WT:
          i4ExtraColorCount++;
          tmpValue = rAWBRTDebugInfo.i4ExtraColorWt[15];
          break;
        case E_RTV_AWB_SKYDETECT_WT:
          tmpValue = rAWBRTDebugInfo.i4SkyDetectWt;
          break;
        case E_RTV_AWB_SKYDETECT_LUTIDX:
          tmpValue = rAWBRTDebugInfo.i4SkyDetectLutIdx;
          break;
        case E_RTV_AWB_FACE_DETECT:
          tmpValue = rAWBRTDebugInfo.i4FaceDetect;
          break;
        case E_RTV_AWB_FACEPREF_EXECUTE:
          tmpValue = rAWBRTDebugInfo.i4FacePrefExecute;
          break;
        case E_RTV_AWB_FACEAST_ENABLE:
          tmpValue = rAWBRTDebugInfo.i4FaceAstEnable;
          break;
        case E_RTV_AWB_FACE_WT_AVG_R:
          tmpValue = rAWBRTDebugInfo.i4FaceWTAvgR;
          break;
        case E_RTV_AWB_FACE_WT_AVG_G:
          tmpValue = rAWBRTDebugInfo.i4FaceWTAvgG;
          break;
        case E_RTV_AWB_FACE_WT_AVG_B:
          tmpValue = rAWBRTDebugInfo.i4FaceWTAvgB;
          break;
        case E_RTV_AWB_FACEAST_SIZE_RATIO:
          tmpValue = rAWBRTDebugInfo.i4FaceAstSizeRatio;
          break;
        case E_RTV_AWB_FACEAST_FC_RATIO:
          tmpValue = rAWBRTDebugInfo.i4FaceAstFCRatio;
          break;
        case E_RTV_AWB_FACEPREF_GAIN_RATIO_REST:
          tmpValue = rAWBRTDebugInfo.i4FaceAstGainRatioRest;
          break;
        case E_RTV_AWB_FACEAST_GAINPROB_SUM: {
          MINT32 i4ProbSum = 0;
          i4ProbSum += rAWBRTDebugInfo.i4FinalGainProbT;
          i4ProbSum += rAWBRTDebugInfo.i4FinalGainProbWF;
          i4ProbSum += rAWBRTDebugInfo.i4FinalGainProbF;
          i4ProbSum += rAWBRTDebugInfo.i4FinalGainProbCWF;
          i4ProbSum += rAWBRTDebugInfo.i4FinalGainProbDaylight;
          i4ProbSum += rAWBRTDebugInfo.i4FinalGainProbS;
          i4ProbSum += rAWBRTDebugInfo.i4FinalGainProbDF;
          tmpValue = i4ProbSum;
        } break;
        case E_RTV_AWB_FACEPREF_PROB:
          tmpValue = rAWBRTDebugInfo.i4FacePrefProb;
          break;
        case E_RTV_AWB_FACEPREF_GRATIO_RG:
          tmpValue = rAWBRTDebugInfo.i4FacePrefGRatioRG;
          break;
        case E_RTV_AWB_FACEPREF_GRATIO_BG:
          tmpValue = rAWBRTDebugInfo.i4FacePrefGRatioBG;
          break;
        case E_RTV_AWB_FACEPREF_DGAIN_R: {
          if (rAWBRTDebugInfo.i4FacePrefOriginGainR != 0) {
            tmpValue = (rAWBRTDebugInfo.i4FacePrefTargetGainR * 512 +
                       (rAWBRTDebugInfo.i4FacePrefOriginGainR >> 1)) /
                       rAWBRTDebugInfo.i4FacePrefOriginGainR;
          }
        } break;
        case E_RTV_AWB_FACEPREF_DGAIN_G: {
          if (rAWBRTDebugInfo.i4FacePrefOriginGainG != 0) {
            tmpValue = (rAWBRTDebugInfo.i4FacePrefTargetGainG * 512 +
                       (rAWBRTDebugInfo.i4FacePrefOriginGainG >> 1)) /
                       rAWBRTDebugInfo.i4FacePrefOriginGainG;
          }
        } break;
        case E_RTV_AWB_FACEPREF_DGAIN_B: {
          if (rAWBRTDebugInfo.i4FacePrefOriginGainB != 0) {
            tmpValue = (rAWBRTDebugInfo.i4FacePrefTargetGainB * 512 +
                       (rAWBRTDebugInfo.i4FacePrefOriginGainB >> 1)) /
                       rAWBRTDebugInfo.i4FacePrefOriginGainB;
          }
        } break;
        case E_RTV_AWB_FACEAST_SHIFT:
          tmpValue = rAWBRTDebugInfo.i4FaceAstShift;
          break;
        default:
          tmpEnum = E_RTV_AWB_SCENE_LV;
          tmpValue = -2;
          break;
      }

      MINT32 n =
          snprintf(tmpString, sizeof(tmpString), "%d,%d;", tmpEnum, tmpValue);
      if (n >= 0) {
        strncat(stringBuffer, tmpString, n);
      }
    }
    stringBuffer[sizeof(stringBuffer) - 1] = '\0';
    totalCount = strlen(stringBuffer);
  }

  AWB_LOG_IF(m_i4DgbLog, "%s total(%d): %s", __FUNCTION__, totalCount,
             stringBuffer);

#undef MAX_EXTRACOLOR_NUM

  return totalCount;
}

MBOOL AwbMgr::setAWBConfig(MINT32 sensorWidth, MINT32 sensorHeight) {
  AWBAlgo_getParam();

  // AWB window config
  AWBWindowConfig(sensorWidth, sensorHeight);

  // AWB stat config
  AWBStatConfig();

  // calcaulte aao stride size
  if ((m_statParam.i4WindowNumX > 0) &&
      (m_statParam.i4WindowNumY > 0)) {
    m_AAOStride = m_statParam.i4WindowNumX * 24 +
    m_statParam.i4WindowNumX * 2 * (1 + AE_PARAM_AE_SE_STAT_EN) +
    m_statParam.i4WindowNumX * 4 * AE_PARAM_AE_OVERCNT_EN;
  } else {
    m_AAOStride = 120 * 24 + 120 * 2 * (1 + AE_PARAM_AE_SE_STAT_EN) +
                  120 * 4 * AE_PARAM_AE_OVERCNT_EN;
  }
  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s] window num x/y(%d/%d) m_AAOStride(%d) aao_size(%d/%d)",
    __FUNCTION__, m_statParam.i4WindowNumX, m_statParam.i4WindowNumY,
    m_AAOStride, sensorWidth, sensorHeight);

  m_bAWBConfigDone = MTRUE;

  return MTRUE;
}

MBOOL AwbMgr::setAI3AInfo(AIAWB_TYPE aiawb_type,
  const ai3a_output_info& ai3a_out, const awb_calc_info_t& awb_calc_info) {
  switch (aiawb_type) {
    case AISA:
      if (ai3a_out.sensor_idx == m_i4SensorIdx) {
        if ((ai3a_out.sa_output.sa_req_id != m_ai3a_output.sa_output.sa_req_id)
             && (ai3a_out.sa_output.sa_req_id > 0)
             && (1 == ai3a_out.sa_output.sa_output_valid)) {
          m_ai3a_output.sensor_idx = ai3a_out.sensor_idx;
          m_ai3a_output.sa_output = ai3a_out.sa_output;
          // m_bAISAchanged = MTRUE;

          m_rSAInfo.scene_lv = m_scene_lv;
          m_rSAInfo.magic_num = ai3a_out.sa_output.sa_req_id;
          m_rSAInfo.orientation = ai3a_out.sa_output.orientation;
          m_rSAInfo.p_info_buf =
              reinterpret_cast<MUINT8*>(ai3a_out.sa_output.sa_buf);
          m_rSAInfo.buf_size = ai3a_out.sa_output.sa_bufsize;
          m_rSAInfo.tg_width = mAaoW;
          m_rSAInfo.tg_height = mAaoH;
          // m_rSAInfo.zoom_info;

          AWB_LOG_IF(m_i4DgbLog,
              "[%s][%d][SA] magnum(%d) orientation(%d) "
              "p_info_buf(%p) buf_size(%d)\n",
              __FUNCTION__, m_i4SensorIdx, m_rSAInfo.magic_num,
              m_rSAInfo.orientation, m_rSAInfo.p_info_buf, m_rSAInfo.buf_size);

          AWBAlgo_setSaInfo(m_rSAInfo);
        } else {
          // m_bAISAchanged = MFALSE;
        }
      } else {
        AWB_LOG_LV(AWB_LOG_LV0,
            "[%s][SA] Not match idx: ai3a_out.sensor_idx(%d) "
            "m_i4SensorIdx(%d)\n",
            __FUNCTION__, ai3a_out.sensor_idx, m_i4SensorIdx);
        memset(&m_ai3a_output, 0, sizeof(m_ai3a_output));
      }
      return MTRUE;
      break;

    case AIGA:
      if (ai3a_out.sensor_idx == m_i4SensorIdx) {
        if ((ai3a_out.ga_output.ga_req_id != m_ai3a_output.ga_output.ga_req_id)
             && (ai3a_out.ga_output.ga_req_id > 0)) {
          m_ai3a_output.sensor_idx = ai3a_out.sensor_idx;
          m_ai3a_output.ga_output = ai3a_out.ga_output;

          m_rMAInfo.scene_lv = m_scene_lv;
          m_rMAInfo.magic_num = ai3a_out.ga_output.ga_req_id;
          m_rMAInfo.p_map =
              reinterpret_cast<MUINT8*>(ai3a_out.ga_output.ga_buf);
          m_rMAInfo.buf_size = ai3a_out.ga_output.ga_bufsize;
          // m_bAIGAchanged = MTRUE;

          AWB_LOG_IF(m_i4DgbLog,
                  "[%s][%d][GA] magnum(%d) p_map(%p) buf_size(%zu)\n",
                  __FUNCTION__, m_i4SensorIdx, ai3a_out.ga_output.ga_req_id,
                  m_rMAInfo.p_map, m_rMAInfo.buf_size);

          AWBAlgo_setGaInfo(m_rMAInfo);
        } else {
          // m_bAIGAchanged = MFALSE;
        }
      } else {
        AWB_LOG_LV(AWB_LOG_LV0,
            "[%s][GA] Not match idx: ai3a_out.sensor_idx(%d) "
            "m_i4SensorIdx(%d)\n",
            __FUNCTION__, ai3a_out.sensor_idx, m_i4SensorIdx);
        memset(&m_ai3a_output, 0, sizeof(m_ai3a_output));
      }

      return MTRUE;
      break;

    case AIFS:
      if (ai3a_out.sensor_idx == m_i4SensorIdx) {
        if ((ai3a_out.fs_output.fs_req_id != m_ai3a_output.fs_output.fs_req_id)
             && (ai3a_out.fs_output.fs_req_id > 0)
             && (1 == ai3a_out.fs_output.fs_output_valid)) {
          m_ai3a_output.sensor_idx = ai3a_out.sensor_idx;
          m_ai3a_output.fs_output = ai3a_out.fs_output;

          m_rFAInfo.magic_num = ai3a_out.fs_output.fs_req_id;
          m_rFAInfo.orientation = ai3a_out.fs_output.orientation;
          m_rFAInfo.aifa_buf_addr = reinterpret_cast<uint8_t*>
            (ai3a_out.fs_output.fs_buf);
          m_rFAInfo.aifa_buf_size = ai3a_out.fs_output.fs_bufsize;
          m_rFAInfo.aifa_count = ai3a_out.fs_output.fs_count;
          m_rFAInfo.rsv_info_count = ai3a_out.fs_output.fs_labelsize;

          memset(&m_rFAInfo.areas, 0, sizeof(m_rFAInfo.areas));

          int32_t* dst_ptr = NULL;
          int32_t face_num = std::min(AIFA_MAX_FD_SUPPORT,
            AWB_FS_METER_AREA_NUM);
          for (int32_t face_idx = 0; face_idx < face_num; face_idx++) {
            m_rFAInfo.areas[face_idx].enable =
              ai3a_out.fs_output.fs_fd_enable[face_idx];
            m_rFAInfo.areas[face_idx].fd_index =
              ai3a_out.fs_output.fd_idx[face_idx];
            m_rFAInfo.areas[face_idx].start_x =
              ai3a_out.fs_output.fs_crop_x[face_idx];
            m_rFAInfo.areas[face_idx].start_y =
              ai3a_out.fs_output.fs_crop_y[face_idx];
            m_rFAInfo.areas[face_idx].end_x =
              ai3a_out.fs_output.fs_crop_x_end[face_idx];
            m_rFAInfo.areas[face_idx].end_y =
              ai3a_out.fs_output.fs_crop_y_end[face_idx];

            for (int32_t i = 0; i< m_rFAInfo.rsv_info_count; i++) {
              dst_ptr = reinterpret_cast<int32_t*>
                (ai3a_out.fs_output.fs_r_buf[face_idx]);
              m_rFAInfo.areas[face_idx].rsv_info_r[i] = *(dst_ptr + i);

              dst_ptr = reinterpret_cast<int32_t*>
                (ai3a_out.fs_output.fs_g_buf[face_idx]);
              m_rFAInfo.areas[face_idx].rsv_info_g[i] = *(dst_ptr + i);

              dst_ptr = reinterpret_cast<int32_t*>
                (ai3a_out.fs_output.fs_b_buf[face_idx]);
              m_rFAInfo.areas[face_idx].rsv_info_b[i] = *(dst_ptr + i);

              dst_ptr = reinterpret_cast<int32_t*>
                (ai3a_out.fs_output.fs_y_buf[face_idx]);
              m_rFAInfo.areas[face_idx].rsv_info_y[i] = *(dst_ptr + i);
            }
          }

          // AAO info
          m_rFAInfo.stat_magic_num = ai3a_out.fs_output.fs_req_id;
          // m_rFAInfo.stat_buf_addr = reinterpret_cast<uint8_t*>
          //  (ai3a_out.fs_output.stat_buf);
          if (m_rFAInfo.stat_buf_addr != NULL) {
            m_fs_sp = awb_calc_info.fs_sp;
          }
          // m_rFAInfo.stat_buf_size = ai3a_out.fs_output.stat_size;

          // Face info
          m_rFAInfo.fd_info.count = ai3a_out.fs_output.fd_area_count;
          m_rFAInfo.fd_info.poseNum = ai3a_out.fs_output.poseNum;
          m_rFAInfo.fd_info.genderNum = ai3a_out.fs_output.genderNum;
          m_rFAInfo.fd_info.landmarkNum = ai3a_out.fs_output.landmarkNum;

          for (int32_t fd_idx = 0; fd_idx < AI3A_MAX_FD_METER_AREAS; fd_idx++) {
            m_rFAInfo.fd_info.areas[fd_idx].left =
              ai3a_out.fs_output.fd_area[fd_idx].left;
            m_rFAInfo.fd_info.areas[fd_idx].top =
              ai3a_out.fs_output.fd_area[fd_idx].top;
            m_rFAInfo.fd_info.areas[fd_idx].right =
              ai3a_out.fs_output.fd_area[fd_idx].right;
            m_rFAInfo.fd_info.areas[fd_idx].bottom =
              ai3a_out.fs_output.fd_area[fd_idx].bottom;
            m_rFAInfo.fd_info.areas[fd_idx].weight =
              ai3a_out.fs_output.fd_area[fd_idx].weight;
            m_rFAInfo.fd_info.areas[fd_idx].score =
              ai3a_out.fs_output.fd_area[fd_idx].score;
            m_rFAInfo.fd_info.areas[fd_idx].id =
              ai3a_out.fs_output.fd_area[fd_idx].id;
            m_rFAInfo.fd_info.areas[fd_idx].type =
              ai3a_out.fs_output.fd_area[fd_idx].type;
            m_rFAInfo.fd_info.areas[fd_idx].motion[0] =
              ai3a_out.fs_output.fd_area[fd_idx].motion[0];
            m_rFAInfo.fd_info.areas[fd_idx].motion[1] =
              ai3a_out.fs_output.fd_area[fd_idx].motion[1];
            for (int32_t i = 0; i< AI3A_LANDMARK_INDEX_NUM; i++) {
              for (int32_t j = 0; j < AI3A_LANDMARK_POINT_NUM; j++) {
                m_rFAInfo.fd_info.areas[fd_idx].landmark[i][j] =
                  ai3a_out.fs_output.fd_area[fd_idx].landmark[i][j];
              }
            }
            m_rFAInfo.fd_info.areas[fd_idx].landmark_cv =
              ai3a_out.fs_output.fd_area[fd_idx].landmark_cv;
            m_rFAInfo.fd_info.areas[fd_idx].landmark_rip =
              ai3a_out.fs_output.fd_area[fd_idx].landmark_rip;
            m_rFAInfo.fd_info.areas[fd_idx].landmark_rop =
              ai3a_out.fs_output.fd_area[fd_idx].landmark_rop;
            m_rFAInfo.fd_info.areas[fd_idx].gender_info =
              ai3a_out.fs_output.fd_area[fd_idx].gender_info;
            // Race
            switch (ai3a_out.fs_output.fd_area[fd_idx].race_label) {
              case 0:
                m_rFAInfo.fd_info.race_idx[fd_idx] = AWB_RACE_UNKNOWN;
                break;
              case 1:
                m_rFAInfo.fd_info.race_idx[fd_idx] = AWB_RACE_ASIAN;
                break;
              case 2:
                m_rFAInfo.fd_info.race_idx[fd_idx] = AWB_RACE_WHITE;
                break;
              case 3:
                m_rFAInfo.fd_info.race_idx[fd_idx] = AWB_RACE_BLACK;
              break;
              case 4:
                m_rFAInfo.fd_info.race_idx[fd_idx] = AWB_RACE_INDIAN;
                break;
              default:
                m_rFAInfo.fd_info.race_idx[fd_idx] = AWB_RACE_UNKNOWN;
                break;
            }
            m_rFAInfo.fd_info.race_cv[fd_idx][AWB_RACE_ASIAN] =
                ai3a_out.fs_output.fd_area[fd_idx].race_cv[0];
            m_rFAInfo.fd_info.race_cv[fd_idx][AWB_RACE_WHITE] =
                ai3a_out.fs_output.fd_area[fd_idx].race_cv[1];
            m_rFAInfo.fd_info.race_cv[fd_idx][AWB_RACE_BLACK] =
                ai3a_out.fs_output.fd_area[fd_idx].race_cv[2];
            m_rFAInfo.fd_info.race_cv[fd_idx][AWB_RACE_INDIAN] =
                ai3a_out.fs_output.fd_area[fd_idx].race_cv[3];
          }

          AWB_LOG_IF(m_i4DgbLog,
            "[%s][%d][FS] magnum(%d) orientation(%d) fs_buf(%p) bufsize(%d) "
            "labelsize(%d) aifa_count(%d) fd_enable(%d) fd_idx(%d) "
            "fd_area_cnt(%d) fd_pose_num(%d) fd_gender_num(%d) "
            "fd_landmark_num(%d) area(%d/%d/%d/%d) rgby(%d/%d/%d/%d) "
            "fd (%d/%d/%d/%d) cv(%d) stat(%p/%d) race_idx(%d) "
            "race_cv(%d/%d/%d/%d)\n",
            __FUNCTION__, m_i4SensorIdx, m_rFAInfo.magic_num,
            m_rFAInfo.orientation, m_rFAInfo.aifa_buf_addr,
            m_rFAInfo.aifa_buf_size, m_rFAInfo.rsv_info_count,
            m_rFAInfo.aifa_count,
            m_rFAInfo.areas[0].enable, m_rFAInfo.areas[0].fd_index,
            m_rFAInfo.fd_info.count, m_rFAInfo.fd_info.poseNum,
            m_rFAInfo.fd_info.genderNum, m_rFAInfo.fd_info.landmarkNum,
            m_rFAInfo.areas[0].start_x, m_rFAInfo.areas[0].end_x,
            m_rFAInfo.areas[0].start_y, m_rFAInfo.areas[0].end_y,
            m_rFAInfo.areas[0].rsv_info_r[0], m_rFAInfo.areas[0].rsv_info_g[0],
            m_rFAInfo.areas[0].rsv_info_b[0], m_rFAInfo.areas[0].rsv_info_y[0],
            m_rFAInfo.fd_info.areas[0].left, m_rFAInfo.fd_info.areas[0].top,
            m_rFAInfo.fd_info.areas[0].right, m_rFAInfo.fd_info.areas[0].bottom,
            m_rFAInfo.fd_info.areas[0].landmark_cv,
            m_rFAInfo.stat_buf_addr, m_rFAInfo.stat_buf_size,
            m_rFAInfo.fd_info.race_idx[0],
            m_rFAInfo.fd_info.race_cv[0][AWB_RACE_ASIAN],
            m_rFAInfo.fd_info.race_cv[0][AWB_RACE_WHITE],
            m_rFAInfo.fd_info.race_cv[0][AWB_RACE_BLACK],
            m_rFAInfo.fd_info.race_cv[0][AWB_RACE_INDIAN]);

            AWBAlgo_setFaInfo(m_rFAInfo);
        } else {
            AWB_LOG_IF(m_i4DgbLog,
              "[%s][%d][FS] fs_req_id(%d): Not update AI3A info\n",
              __FUNCTION__, m_i4SensorIdx, ai3a_out.fs_output.fs_req_id);
        }
      } else {
        if (m_eAWBFDArea.count > 0) {
          AWB_LOG_LV(AWB_LOG_LV0,
            "[%s][FS] Not match idx: ai3a_out.sensor_idx(%d) "
            "m_i4SensorIdx(%d) m_eAWBFDArea.count(%d)\n",
            __FUNCTION__, ai3a_out.sensor_idx, m_i4SensorIdx,
            m_eAWBFDArea.count);
        }
        memset(&m_ai3a_output, 0, sizeof(m_ai3a_output));
      }
      return MTRUE;
      break;


    default:
      return MTRUE;
      break;
  }

  return MTRUE;
}

/*
MBOOL AwbMgr::setMoonConfig(moon_config_t moon_config)
{
    m_rAWBInitInput.moon_config = moon_config;

    AWB_LOG_IF(m_i4DgbLog,"[%s()][moon config] element_size(%d)
i_offset/i_scale(%d/%d) s_offset/s_scale(%d/%d) v_offset/v_scale(%d/%d) \n",
__FUNCTION__,
m_rAWBInitInput.moon_config.element_size,m_rAWBInitInput.moon_config.i_offset
 ,m_rAWBInitInput.moon_config.i_scale,
     m_rAWBInitInput.moon_config.s_offset, m_rAWBInitInput.moon_config.s_scale,
m_rAWBInitInput.moon_config.v_offset, m_rAWBInitInput.moon_config.v_scale);

    return MTRUE;
}*/

/*
MBOOL AwbMgr::setLTMInfo(AWB_LTM_INFO_T AWBLTMInfo)
{
    m_AWBLTMInfo.u4GlobalLtmCT = AWBLTMInfo.u4GlobalLtmCT;
    m_AWBLTMInfo.u4GlobalLtmTP = AWBLTMInfo.u4GlobalLtmTP;
    m_AWBLTMInfo.u4LtmMode = AWBLTMInfo.u4LtmMode;

    AWB_LOG_LV(AWB_LOG_LV0, "[%s()] u4GlobalLtmCT(%d) u4GlobalLtmTP(%d) u4LtmMode(%d)",
__FUNCTION__,
m_AWBLTMInfo.u4GlobalLtmCT,m_AWBLTMInfo.u4GlobalLtmTP,m_AWBLTMInfo.u4LtmMode);

    return MTRUE;
}
*/

MBOOL AwbMgr::setHDRInfo(AWB_HDR_INFO_T AWBHDRInfo) {
  m_AWBHDRInfo.u4HdrRatio = AWBHDRInfo.u4HdrRatio;
  // m_AWBHDRInfo.eHdrMode = AWBHDRInfo.eHdrMode; //hdrMode = AEtargetMode

  return MTRUE;
}

MBOOL AwbMgr::setAWBSpeedLevel(
  mtk_camera_metadata_enum_awb_speed_t speed_level) {
  AWB_LOG_IF(m_i4DgbLog, "[%s()][%d] speed_level: %d\n", __FUNCTION__,
             m_i4SensorIdx, speed_level);

  if (m_eSpeedLevel != speed_level) {
    if ((speed_level >= MTK_AWB_SPEED_CTRL_LEVEL_MAX) ||
        (speed_level <= MTK_AWB_SPEED_CTRL_LEVEL_MIN)) {
      AWB_LOG_LV(AWB_LOG_LV0,
        "[%s] Unsupport speed level: %d\n", __FUNCTION__, speed_level);
      return MFALSE;
    }
    m_eSpeedLevel = speed_level;
    return AWBAlgo_setAWBSpeed();
  }
  return MTRUE;
}

MBOOL AwbMgr::setAWBWarmStart(MINT32 i4WarmStart) {
  AWB_LOG_IF(m_i4DgbLog, "[%s()][%d] i4WarmStart: %d\n",
                         __FUNCTION__, m_i4SensorIdx, i4WarmStart);

  if (m_bWarmStartEnable != i4WarmStart) {
    AWB_LOG_LV(AWB_LOG_LV0,
            "[%s()][%d] m_bWarmStartEnable(%d) -> bAWBWarmStart(%d)\n",
            __FUNCTION__, m_i4SensorIdx, m_bWarmStartEnable, i4WarmStart);

    m_bWarmStartEnable = (i4WarmStart) ? MTRUE : MFALSE;
  }
  return MTRUE;
}

int32_t AwbMgr::GetStaticInfo(awb_static_info* static_info) {
  return MTRUE;
}

MBOOL AwbMgr::setMultiStat(awb_calc_info_t& awb_calc_info) {
  MINT32 exp_mode = (MINT32)m_eExpMode;
  m_AWBHDRInfo.eHdrMode = AWB_AIHDR_MODE;
  AWBAlgo_setAWBHdrMode();

  if ((exp_mode < EXP_MODE_NE) || (exp_mode >= EXP_MODE_NUM)) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s()][%d] mismatch exp mode(%d) : skip \n", __FUNCTION__,
      m_i4SensorIdx, exp_mode);
    return MTRUE;
  }

  if (m_paaho == NULL) {
    m_paaho = reinterpret_cast<aaho_raw_data*>(malloc(sizeof(aaho_raw_data)));
    if (m_paaho != NULL) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s()][%d] allocate aaho(%p) size(%lu) for AI shutter \n",
      __FUNCTION__, m_i4SensorIdx, m_paaho, sizeof(aaho_raw_data));
    }
  }

  stat_exp_info[exp_mode].exp_mode = exp_mode;
  stat_exp_info[exp_mode].hls_raw_stat =
    const_cast<aaa_stat_raw_data*>(reinterpret_cast
    <const aaa_stat_raw_data*>(awb_calc_info.hls_raw_stat));
  stat_exp_info[exp_mode].iso = awb_calc_info.iso;
  stat_exp_info[exp_mode].shutter = awb_calc_info.shutter;

  if ((exp_mode == EXP_MODE_SE) && (m_i4DoMultiWB == 0)) {
    m_i4DoMultiWB = 0;
  } else if ((exp_mode == EXP_MODE_NE) && (m_i4DoMultiWB == 0)) {
    m_i4DoMultiWB = 1;
  } else {
    m_i4DoMultiWB = 2;
  }

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s()][%d] exp_mode(%d) hls_raw_stat(%p) iso(%d) shutter(%d) "
    "DoMultiWB(%d)\n",
    __FUNCTION__, m_i4SensorIdx, exp_mode,
    stat_exp_info[exp_mode].hls_raw_stat,
    stat_exp_info[exp_mode].iso, stat_exp_info[exp_mode].shutter,
    m_i4DoMultiWB);

  return MTRUE;
}

MBOOL AwbMgr::doMultiWB(awb_calc_info_t& awb_calc_info) {
  // Calculate HDR ratio and set HDR mode
  AWB_HDR_INFO_T hdr_info = { 0 };
  hdr_info.u4HdrRatio =
    (stat_exp_info[EXP_MODE_NE].iso * 100 / stat_exp_info[EXP_MODE_SE].iso) *
    (stat_exp_info[EXP_MODE_NE].shutter / stat_exp_info[EXP_MODE_SE].shutter);

  if (hdr_info.u4HdrRatio <= 100)
    hdr_info.u4HdrRatio = 101;

  m_AWBHDRInfo.eHdrMode = AWB_AIHDR_MODE;
  AWBAlgo_setAWBHdrMode();
  setHDRInfo(hdr_info);

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s()]iso/shutter le(%d/%d) se(%d/%d) ratio(%d) \n", __FUNCTION__,
    stat_exp_info[EXP_MODE_NE].iso, stat_exp_info[EXP_MODE_NE].shutter,
    stat_exp_info[EXP_MODE_SE].iso, stat_exp_info[EXP_MODE_SE].shutter,
    hdr_info.u4HdrRatio);

  AWB_ALGO_INPUT_T rAWBInput;
  memset(&rAWBInput, 0, sizeof(rAWBInput));
  m_scene_lv = awb_calc_info.scene_lv;
  rAWBInput.i4SceneLV = awb_calc_info.scene_lv;
  rAWBInput.eAWBSpeedMode = AWB_SPEED_MODE_ONESHOT;
  rAWBInput.pAWBStatBuf = (awb_calc_info.aao_buf);
  rAWBInput.i4StatLineSize = m_AAOStride;
  rAWBInput.i4SensorMode = m_u4SensorMode;
  rAWBInput.bAWBLock = m_bAWBLock;
  rAWBInput.u4ExposureTime = awb_calc_info.exposure_time * m_i4SMSubsamples;
  rAWBInput.i4MaxFPS = m_i4MaxFPS / m_i4SMSubsamples;
  rAWBInput.magic_num = awb_calc_info.magic_num;
  rAWBInput.awb_stat_number = awb_calc_info.stt_num;
  rAWBInput.dgn_gain = awb_calc_info.dgn_gain;

  rAWBInput.hls_raw_stat = reinterpret_cast<aaa_stat_raw_data*>(
    const_cast<void*>(awb_calc_info.hls_raw_stat));

  // Merge stat data
  if ((stat_exp_info[EXP_MODE_NE].hls_raw_stat == NULL) ||
      (stat_exp_info[EXP_MODE_SE].hls_raw_stat == NULL)) {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s()] stat_exp_info : stat is NULL \n", __FUNCTION__);
    return MTRUE;
  }

  aaa_stat_raw_data* le_hls = const_cast<aaa_stat_raw_data*>
    (stat_exp_info[EXP_MODE_NE].hls_raw_stat);
  aaa_stat_raw_data* se_hls = const_cast<aaa_stat_raw_data*>
     (stat_exp_info[EXP_MODE_SE].hls_raw_stat);

  // Merge se/ne aao in hls buffer
  for (int32_t i = 0; i < AAO_MAX_WIDTH*AAO_MAX_HEIGHT ; i ++) {
    rAWBInput.hls_raw_stat->aao.r_avg_se[i] = se_hls->aao.r_avg_le[i];
    rAWBInput.hls_raw_stat->aao.g_avg_se[i] = se_hls->aao.g_avg_le[i];
    rAWBInput.hls_raw_stat->aao.b_avg_se[i] = se_hls->aao.b_avg_le[i];
    rAWBInput.hls_raw_stat->aao.r_sum_se[i] = se_hls->aao.r_sum_le[i];
    rAWBInput.hls_raw_stat->aao.g_sum_se[i] = se_hls->aao.g_sum_le[i];
    rAWBInput.hls_raw_stat->aao.b_sum_se[i] = se_hls->aao.b_sum_le[i];
    rAWBInput.hls_raw_stat->aao.r_cnt_se[i] = se_hls->aao.r_cnt_le[i];
    rAWBInput.hls_raw_stat->aao.g_cnt_se[i] = se_hls->aao.g_cnt_le[i];
    rAWBInput.hls_raw_stat->aao.b_cnt_se[i] = se_hls->aao.b_cnt_le[i];
    rAWBInput.hls_raw_stat->aao.err_cnt_se[i] = se_hls->aao.err_cnt_le[i];
    rAWBInput.hls_raw_stat->aao.res_se[i] = se_hls->aao.res_le[i];
    rAWBInput.hls_raw_stat->aao.aao_y_se[i] = se_hls->aao.aao_y_le[i];
#if 0
    AWB_LOG_IF(m_i4DgbLog,
    "[%s()]aao: avg (%d/%d/%d) sum(%d/%d/%d) \n", __FUNCTION__,
    se_hls->aao.r_avg_le[i],
    se_hls->aao.g_avg_le[i],
    se_hls->aao.b_avg_le[i],
    se_hls->aao.r_sum_le[i],
    se_hls->aao.g_sum_le[i],
    se_hls->aao.b_sum_le[i]);
#endif
  }

  // Merge se/ne aaho in local buffer
  for (int32_t i = 0; i < AAHO_MAX_BINS ; i ++) {
    m_paaho->hist_r_le[i] = le_hls->aaho.hist_r_le[i];
    m_paaho->hist_g_le[i] = le_hls->aaho.hist_g_le[i];
    m_paaho->hist_b_le[i] = le_hls->aaho.hist_b_le[i];
    m_paaho->hist_rgb_le[i] = le_hls->aaho.hist_rgb_le[i];
    m_paaho->hist_y_le[i] = le_hls->aaho.hist_y_le[i];
    m_paaho->hist_central_y_le[i] = le_hls->aaho.hist_central_y_le[i];
    m_paaho->hist_r_se[i] = se_hls->aaho.hist_r_le[i];
    m_paaho->hist_g_se[i] = se_hls->aaho.hist_g_le[i];
    m_paaho->hist_b_se[i] = se_hls->aaho.hist_b_le[i];
    m_paaho->hist_rgb_se[i] = se_hls->aaho.hist_rgb_le[i];
    m_paaho->hist_y_se[i] = se_hls->aaho.hist_y_le[i];
    m_paaho->hist_central_y_se[i] = se_hls->aaho.hist_central_y_le[i];
#if 0
    AWB_LOG_IF(m_i4DgbLog,
    "[%s()]m_paaho: hist_le[%d] %d/%d/%d hist_se[%d] %d/%d/%d \n", __FUNCTION__,
    i, m_paaho->hist_r_le[i], m_paaho->hist_g_le[i] , m_paaho->hist_b_le[i],
    i, m_paaho->hist_r_se[i], m_paaho->hist_g_se[i] , m_paaho->hist_b_se[i]);
#endif
  }

  AWBAlgo_handleAWB(rAWBInput);

  m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
  m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
  m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
  setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);

  for (int32_t i = 0; i < 40; i++) {
  AWB_LOG_IF(m_i4DgbLog,
    "[%s()][HDR WB]: private[%d] %d \n", __FUNCTION__,
    i, m_rAWBOutput.private_info[i]);
  }

  memset(&stat_exp_info, 0, sizeof(stat_exp_info));

  return MTRUE;
}

MBOOL AwbMgr::remapMultiWB(multiwb_remap_in_t* in, multiwb_remap_out_t* out) {
  cmd_remap_hdrwb_in_t cmd_in = { 0 };
  cmd_remap_hdrwb_out_t cmd_out = { 0 };

  int32_t size_in = std::min(sizeof(in->bss_debug_info),
                             sizeof(cmd_in.private_info));
  cmd_in.bit_depth = in->bit_depth;
  cmd_in.hdr_ratio = (0 == in->hdr_en) ? 100 :
                     (in->ne_iso * 100 / in->se_iso) *
                     (in->ne_shutter / in->se_shutter);
  cmd_in.p_dbg_info = in->p_dbg_info;
  memcpy(cmd_in.private_info, in->bss_debug_info, size_in);

  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_AI_REMAP_HDRWB_OUTPUT,
                reinterpret_cast<void*>(&cmd_in), sizeof(cmd_in),
                reinterpret_cast<void*>(&cmd_out), sizeof(cmd_out));

  int32_t size_out = std::min(sizeof(cmd_out.private_info),
                              sizeof(out->debug_info));
  out->awbgain.i4R = in->bss_awbgain.i4R;
  out->awbgain.i4G = in->bss_awbgain.i4G;
  out->awbgain.i4B = in->bss_awbgain.i4B;
  memcpy(out->debug_info, cmd_out.private_info, size_out);

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] iso/shutter ne(%d/%d) se(%d/%d) HDR(%d) ratio(%d) bit_depth(%d) "
    "[in-HDR WB] en(%d) mode(%d) gain1(%d/%d/%d) gain2(%d/%d/%d) p(%d/%d) "
    "[out-HDR WB] en(%d) mode(%d) gain1(%d/%d/%d) gain2(%d/%d/%d) p(%d/%d)\n",
    __FUNCTION__, m_i4SensorIdx, in->ne_iso, in->ne_shutter, in->se_iso,
    in->se_shutter, in->hdr_en, cmd_in.hdr_ratio, cmd_in.bit_depth,
    in->bss_debug_info[0], in->bss_debug_info[1],
    in->bss_debug_info[2], in->bss_debug_info[3], in->bss_debug_info[4],
    in->bss_debug_info[8], in->bss_debug_info[9], in->bss_debug_info[10],
    in->bss_debug_info[20], in->bss_debug_info[21],
    out->debug_info[0], out->debug_info[1],
    out->debug_info[2], out->debug_info[3], out->debug_info[4],
    out->debug_info[8], out->debug_info[9], out->debug_info[10],
    out->debug_info[20], out->debug_info[21]);

  return MTRUE;
}

MBOOL AwbMgr::resetMultiStat() {
  if ((stat_exp_info[EXP_MODE_NE].hls_raw_stat != NULL) ||
      (stat_exp_info[EXP_MODE_SE].hls_raw_stat != NULL)) {
    memset(&stat_exp_info, 0, sizeof(stat_exp_info));
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s] stat_exp_info : reset aimub information.\n", __FUNCTION__);
  }

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_getVersion() {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_VERSION, NULL, 0,
                reinterpret_cast<void*>(&m_algoVer), sizeof(m_algoVer));
  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s()] Algo version : %s \n", __FUNCTION__, m_algoVer);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setAWBStatConfig(AWB_STAT_CFG_T& a_rAWBStatConfig,
                                       MINT32 a_i4SensorWidth,
                                       MINT32 a_i4SensorHeight) {
  m_AWBStatConfig.i4WindowSizeX =
      a_rAWBStatConfig
          .i4WindowSizeX;  // Main stat window horizontal size: min = 4
  m_AWBStatConfig.i4WindowSizeY =
      a_rAWBStatConfig
          .i4WindowSizeY;  // Main stat window vertical size: min = 2

  // Main stat window pitch
  m_AWBStatConfig.i4WindowPitchX =
      a_rAWBStatConfig.i4WindowPitchX;  // Main stat window horizontal pitch
  m_AWBStatConfig.i4WindowPitchY =
      a_rAWBStatConfig.i4WindowPitchY;  // Main stat window vertical pitch

  // Start coordinate of the first window (upper left)
  m_AWBStatConfig.i4WindowOriginX =
      a_rAWBStatConfig
          .i4WindowOriginX;  // Horizontal origin 1st main stat window
  m_AWBStatConfig.i4WindowOriginY =
      a_rAWBStatConfig
          .i4WindowOriginY;  // Vertical origin of 1st main stat window

  // Number of AWB windows: 1x1 ~ 128x128
  m_AWBStatConfig.i4WindowNumX =
      a_rAWBStatConfig.i4WindowNumX;  // Number of horizontal AWB windows
  m_AWBStatConfig.i4WindowNumY =
      a_rAWBStatConfig.i4WindowNumY;  // Number of vertical AWB windows

  // Thresholds
  m_AWBStatConfig.i4LowThresholdR =
      a_rAWBStatConfig
          .i4LowThresholdR;  // Error pixel low threshold of R (8-bit)
  m_AWBStatConfig.i4LowThresholdG =
      a_rAWBStatConfig
          .i4LowThresholdG;  // Error pixel low threshold of G (8-bit)
  m_AWBStatConfig.i4LowThresholdB =
      a_rAWBStatConfig
          .i4LowThresholdB;  // Error pixel lowthreshold of B (8-bit)
  m_AWBStatConfig.i4HighThresholdR =
      a_rAWBStatConfig
          .i4HighThresholdR;  // Error pixel high threshold of R (8-bit)
  m_AWBStatConfig.i4HighThresholdG =
      a_rAWBStatConfig
          .i4HighThresholdG;  // Error pixel high threshold of G (8-bit)
  m_AWBStatConfig.i4HighThresholdB =
      a_rAWBStatConfig
          .i4HighThresholdB;  // Error pixel high threshold of B (8-bit)

  // Thresholds
  m_AWBStatConfig.i4LightSrcLowThresholdR =
      a_rAWBStatConfig
          .i4LightSrcLowThresholdR;  // Error pixel low threshold of R for light
                                     // source estimation
  m_AWBStatConfig.i4LightSrcLowThresholdG =
      a_rAWBStatConfig
          .i4LightSrcLowThresholdG;  // Error pixel low threshold of G for light
                                     // source estimation
  m_AWBStatConfig.i4LightSrcLowThresholdB =
      a_rAWBStatConfig
          .i4LightSrcLowThresholdB;  // Error pixel lowthreshold of B for light
                                     // source estimation
  m_AWBStatConfig.i4LightSrcHighThresholdR =
      a_rAWBStatConfig
          .i4LightSrcHighThresholdR;  // Error pixel high threshold of R for
                                      // light source estimation
  m_AWBStatConfig.i4LightSrcHighThresholdG =
      a_rAWBStatConfig
          .i4LightSrcHighThresholdG;  // Error pixel high threshold of G for
                                      // light source estimation
  m_AWBStatConfig.i4LightSrcHighThresholdB =
      a_rAWBStatConfig
          .i4LightSrcHighThresholdB;  // Error pixel high threshold of B for
                                      // light source estimation

  // Pixel count
  m_AWBStatConfig.i4PixelCountR =
      a_rAWBStatConfig
          .i4PixelCountR;  // ROUND((1<<24)/number of red pixels in a window)
  m_AWBStatConfig.i4PixelCountG =
      a_rAWBStatConfig
          .i4PixelCountG;  // ROUND((1<<24)/number of green pixels in a window)
  m_AWBStatConfig.i4PixelCountB =
      a_rAWBStatConfig
          .i4PixelCountB;  // ROUND((1<<24)/number of blue pixels in a window)

  // Pre-gain maximum limit clipping
  m_AWBStatConfig.i4PreGainLimitR =
      a_rAWBStatConfig.i4PreGainLimitR;  // Maximum limit clipping for R color
                                         // (12-bit: 0xFFF)
  m_AWBStatConfig.i4PreGainLimitG =
      a_rAWBStatConfig.i4PreGainLimitG;  // Maximum limit clipping for G color
                                         // (12-bit: 0xFFF)
  m_AWBStatConfig.i4PreGainLimitB =
      a_rAWBStatConfig.i4PreGainLimitB;  // Maximum limit clipping for B color
                                         // (12-bit: 0xFFF)

  // Pre-gain values
  m_AWBStatConfig.i4PreGainR =
      a_rAWBStatConfig
          .i4PreGainR;  // Pre-gain Value for R color (format: 4.9; 1x = 512)
  m_AWBStatConfig.i4PreGainG =
      a_rAWBStatConfig
          .i4PreGainG;  // Pre-gain Value for G color (format: 4.9; 1x = 512)
  m_AWBStatConfig.i4PreGainB =
      a_rAWBStatConfig
          .i4PreGainB;  // Pre-gain Value for B color (format: 4.9; 1x = 512)

  // Post-gain values
  m_AWBStatConfig.i4PostGainR =
      a_rAWBStatConfig
          .i4PostGainR;  // Post-gain Value for R color (format: 4.9; 1x = 512)
  m_AWBStatConfig.i4PostGainG =
      a_rAWBStatConfig
          .i4PostGainG;  // Post-gain Value for G color (format: 4.9; 1x = 512)
  m_AWBStatConfig.i4PostGainB =
      a_rAWBStatConfig
          .i4PostGainB;  // Post-gain Value for B color (format: 4.9; 1x = 512)

  // Valid data width
  m_AWBStatConfig.i4ValidDataWidth = a_rAWBStatConfig.i4ValidDataWidth;

  m_AWBStatConfig.i4StatMode =
      a_rAWBStatConfig.i4StatMode;  // Output format select 1: Linear mode, 0:
                                    // non-linear mode

  m_AWBStatConfig.i4OutputFormatShift = a_rAWBStatConfig.i4OutputFormatShift;

  // AWB error threshold
  m_AWBStatConfig.i4ErrorThreshold =
      a_rAWBStatConfig
          .i4ErrorThreshold;  // error pixel threshold for the allowed total

  // AWB Motion error threshold
  // m_AWBStatConfig.i4MoErrorThreshold = a_rAWBStatConfig.i4MoErrorThreshold;
  // // motion error pixel threshold for the allowed total
  // over-exposed and under-exposed pixels in one main stat window

  // AWB error count shift bits
  m_AWBStatConfig.i4ErrorShiftBits =
      a_rAWBStatConfig
          .i4ErrorShiftBits;  // Programmable error count shift bits: 0 ~ 7
  // Note: AWB statistics provide 4-bits error count output only

  // AWB rotation matrix
  m_AWBStatConfig.i4Cos = a_rAWBStatConfig.i4Cos;  // COS x 256
  m_AWBStatConfig.i4Sin = a_rAWBStatConfig.i4Sin;  // SIN x 256

  // AWB light area
  for (int i = 0; i < AWB_LIGHT_AREA_NUM; i++) {
    m_AWBStatConfig.i4AWBXY_WINR[i] =
        a_rAWBStatConfig.i4AWBXY_WINR[i];  // Right bound
    m_AWBStatConfig.i4AWBXY_WINL[i] =
        a_rAWBStatConfig.i4AWBXY_WINL[i];  // Left bound
    m_AWBStatConfig.i4AWBXY_WIND[i] =
        a_rAWBStatConfig.i4AWBXY_WIND[i];  // Lower bound
    m_AWBStatConfig.i4AWBXY_WINU[i] =
        a_rAWBStatConfig.i4AWBXY_WINU[i];  // Upper bound
  }

  // AWB FORMAT SHIFT
  m_AWBStatConfig.i4FormatShift = a_rAWBStatConfig.i4FormatShift;

  // AE Pregain2
  m_AWBStatConfig.i4PreGain2R = a_rAWBStatConfig.i4PreGain2R;
  m_AWBStatConfig.i4PreGain2G = a_rAWBStatConfig.i4PreGain2G;
  m_AWBStatConfig.i4PreGain2B = a_rAWBStatConfig.i4PreGain2B;

  cmd_set_stat_conf_t m_cmd_set_stat_conf;
  m_cmd_set_stat_conf.p_stat_conf = &m_AWBStatConfig;
  m_cmd_set_stat_conf.sensor_height = a_i4SensorHeight;
  m_cmd_set_stat_conf.sensor_width = a_i4SensorWidth;

  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_STAT_CONF,
                reinterpret_cast<void*>(&m_cmd_set_stat_conf),
                sizeof(m_cmd_set_stat_conf), NULL, 0);

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setAWBMode() {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_MODE,
                reinterpret_cast<void*>(&m_eAWBMode), sizeof(m_eAWBMode), NULL,
                0);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_getMWBLightArea(MINT32 i4CCT, LIGHT_AREA_T& rLightArea) {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_MWB_LIGHT_AREA,
                reinterpret_cast<void*>(&i4CCT), sizeof(i4CCT),
                reinterpret_cast<void*>(&rLightArea), sizeof(rLightArea));

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setAWBFDArea() {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_FD_AREA,
                reinterpret_cast<void*>(&m_eAWBFDArea), sizeof(m_eAWBFDArea),
                NULL, 0);

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setAWBHdrMode() {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_HDR_MODE,
                reinterpret_cast<void*>(&m_AWBHDRInfo.eHdrMode),
                sizeof(m_AWBHDRInfo.eHdrMode), NULL, 0);

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_handleAWB(AWB_ALGO_INPUT_T& a_rAWBInput) {
  AWB_LOG_IF(m_i4DgbLog, "[%d] call handleAWB magic(%d)",
    m_i4SensorIdx, a_rAWBInput.magic_num);
  // LTM info - new interface
#if 0
  ltm_info_t ltm_info;
  ltm_info.glb_curve_enable = 1;
  ltm_info.glb_curve = &m_glb_curve[0];
  ltm_info.bin_num = m_bin_num;
  ltm_info.clip_threshold = m_ct;
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_LTM_INFO,
    reinterpret_cast<void*>(&ltm_info) , sizeof(ltm_info_t), NULL, 0);
#endif

  // algo main
  awb_input_t rAWBInput = { 0 };
  rAWBInput.awb_lock = a_rAWBInput.bAWBLock;
  rAWBInput.is_strobe_fired = a_rAWBInput.bIsStrobeFired;
  rAWBInput.awb_speed_mode = a_rAWBInput.eAWBSpeedMode;
  rAWBInput.awb_state = a_rAWBInput.i4AWBState;
  rAWBInput.max_fps = a_rAWBInput.i4MaxFPS;
  rAWBInput.scene_lv = a_rAWBInput.i4SceneLV;
  rAWBInput.sensor_mode = a_rAWBInput.i4SensorMode;
  rAWBInput.stat_line_size = a_rAWBInput.i4StatLineSize;
  rAWBInput.awb_stat_buf = const_cast<MVOID*>(a_rAWBInput.pAWBStatBuf);
  rAWBInput.cust_awb_gain = a_rAWBInput.rCustAWBGain;
  rAWBInput.awb_aao_mode = a_rAWBInput.u4AWBAAOMode;
  rAWBInput.exposure_time = a_rAWBInput.u4ExposureTime;
  rAWBInput.magic_num = a_rAWBInput.magic_num;
  rAWBInput.awb_stat_number = a_rAWBInput.awb_stat_number;
  rAWBInput.dgn_gain = a_rAWBInput.dgn_gain;
  rAWBInput.dynamic_proc_cycle_enable = m_i4ManualProcCycleEn;
  rAWBInput.proc_cycle = m_i4ManualProcCycleNum;

  // for Vgamma
  rAWBInput.rAWBLtmInfo.u4GlobalLtmCT = 0;  // m_AWBLTMInfo.u4GlobalLtmCT;
  rAWBInput.rAWBLtmInfo.u4GlobalLtmTP = 0;  // m_AWBLTMInfo.u4GlobalLtmTP;
  rAWBInput.rAWBLtmInfo.u4LtmMode = 0;  // m_AWBLTMInfo.u4LtmMode;

  rAWBInput.rAWBHdrInfo.u4HdrRatio = m_AWBHDRInfo.u4HdrRatio;
  rAWBInput.rAWBHdrInfo.eHdrMode = m_AWBHDRInfo.eHdrMode;

  // HLS
  cmd_set_hls_buf_in_t hls_buf = { 0 };
  if (a_rAWBInput.hls_raw_stat == NULL) {
    AWB_LOG_LV(AWB_LOG_LV0, "[%s][%d] hls_raw_stat is null ",
          __FUNCTION__, m_i4SensorIdx);

    return MTRUE;
  }

  if ((m_i4AIshutter == 1) && (m_i4DoMultiWB == 1)) {
    hls_buf.aaho_hls_buf = reinterpret_cast<void*>(m_paaho);
  } else {
    hls_buf.aaho_hls_buf = reinterpret_cast<void*>
      (&a_rAWBInput.hls_raw_stat->aaho);
  }
  hls_buf.aao_hls_buf = reinterpret_cast<void*>
      (&a_rAWBInput.hls_raw_stat->aao);
  hls_buf.aao_hls_buf_size = sizeof(aao_raw_data);
  hls_buf.aaho_hls_buf_size = sizeof(aaho_raw_data);

#if 0
  for (int32_t i = 0; i < 10; i++) {
  AWB_LOG_IF(m_i4DgbLog,
    "[%s()]aao se: avg (%d/%d/%d) sum(%d/%d/%d) \n", __FUNCTION__,
    a_rAWBInput.hls_raw_stat->aao.r_avg_se[i],
    a_rAWBInput.hls_raw_stat->aao.g_avg_se[i],
    a_rAWBInput.hls_raw_stat->aao.b_avg_se[i],
    a_rAWBInput.hls_raw_stat->aao.r_sum_se[i],
    a_rAWBInput.hls_raw_stat->aao.g_sum_se[i],
    a_rAWBInput.hls_raw_stat->aao.b_sum_se[i]);
  }
#endif

  hls_buf.frm_sum_r = a_rAWBInput.hls_raw_stat->hw.r_avg_sum;
  hls_buf.frm_sum_gr = a_rAWBInput.hls_raw_stat->hw.gr_avg_sum;
  hls_buf.frm_sum_gb = a_rAWBInput.hls_raw_stat->hw.gb_avg_sum;
  hls_buf.frm_sum_b = a_rAWBInput.hls_raw_stat->hw.b_avg_sum;
  hls_buf.hdr_info.eHdrMode = (awb_hdr_mode_t)m_AWBHDRInfo.eHdrMode;
  hls_buf.hdr_info.u4HdrRatio = m_AWBHDRInfo.u4HdrRatio;
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_HLS_BUF,
   reinterpret_cast<void*>(&hls_buf), sizeof(hls_buf), NULL, 0);

  awb_algo_main((uint32_t)m_i4SensorIdx, &rAWBInput, &m_algo_rAWBOutput);

  getDebugInfo(m_rAWBDebugInfo, m_rAWBDebugData);

  m_rAWBOutput.rPreviewAWBGain = m_algo_rAWBOutput.pv_awb_gain;
  m_rAWBOutput.rPreviewStrobeAWBGain = m_algo_rAWBOutput.pv_strobe_awb_gain;
  m_rAWBOutput.rPreviewFullWBGain = m_algo_rAWBOutput.pv_full_wb_gain;
  m_rAWBOutput.rCaptureAWBGain = m_algo_rAWBOutput.cp_awb_gain;
  m_rAWBOutput.rCaptureFullWBGain = m_algo_rAWBOutput.cp_full_wb_gain;
  m_rAWBOutput.rPreviewRAWPreGain2 = m_algo_rAWBOutput.pv_awb_gain;
  m_rAWBOutput.rPreviewStrobeRAWPreGain2 =
      m_algo_rAWBOutput.pv_strobe_raw_pregain2;
  memcpy(&m_rAWBOutput.rAWBInfo, &m_algo_rAWBOutput.awb_info,
         sizeof(AWB_INFO_T));
  memcpy(&m_rAWBOutput.private_info, &m_algo_rAWBOutput.private_info,
         sizeof(int32_t) * 40);
  memcpy(&m_rAWBOutput.cache_result, &m_algo_rAWBOutput.cache_result,
         sizeof(awb_cache_result_t));

  // magicnum
  m_rAWBOutput.req_num_awb_main = m_algo_rAWBOutput.req_num_awb_main;
  m_rAWBOutput.req_num_aisa_info = m_algo_rAWBOutput.req_num_aisa_info;
  m_rAWBOutput.req_num_aima_info = m_algo_rAWBOutput.req_num_aima_info;
  m_rAWBOutput.req_num_aifa_info = m_algo_rAWBOutput.req_num_aifa_info;
  m_rAWBOutput.req_num_fd_info = m_algo_rAWBOutput.req_num_fd_info;
  m_rAWBOutput.stt_num_awb = m_algo_rAWBOutput.stt_num_awb;
  m_rAWBOutput.stt_num_aifa = m_algo_rAWBOutput.stt_num_aifa;
  m_rAWBOutput.stt_num_fdmap = m_algo_rAWBOutput.stt_num_fdmap;

  // AIAWB
  m_rAIAWBInfo.cache_hit = m_rAWBOutput.cache_result.hit;
  m_rAIAWBInfo.cache_enable = m_rAWBOutput.cache_result.enable;

  // ++ AWB Sync
  m_rAWBOutputN3d.preview_awb_gain = m_algo_rAWBOutput.pv_awb_gain;
  m_rAWBOutputN3d.preview_raw_pregain2 = m_algo_rAWBOutput.pv_awb_gain;

  m_rAWBOutputN3d.awbinfo_cct = m_algo_rAWBOutput.awb_info.i4CCT;
  m_rAWBOutputN3d.awbinfo_pregain1 = m_algo_rAWBOutput.awb_info.rPregain1;
  m_rAWBOutputN3d.awbinfo_curr_awb_gain =
      m_algo_rAWBOutput.awb_info.rCurrentAWBGain;

  m_rAWBOutputN3d.scene_lv = m_algo_rAWBOutput.awb_sync_input_n3d.scene_lv;
  m_rAWBOutputN3d.cct = m_algo_rAWBOutput.awb_sync_input_n3d.i4CCT;
  memcpy(&m_rAWBOutputN3d.light_prob_p0,
         &m_algo_rAWBOutput.awb_sync_input_n3d.rLightProb.i4P0,
         sizeof(MINT32) * AWB_LIGHT_NUM);

  memcpy(&m_rAWBOutputN3d.light_prob_p,
         &m_algo_rAWBOutput.awb_sync_input_n3d.rLightProb.i4P,
         sizeof(MINT32) * AWB_LIGHT_NUM);
  m_rAWBOutputN3d.current_gain =
      m_algo_rAWBOutput.awb_sync_input_n3d.rCurrentGain;
  m_rAWBOutputN3d.light_mode = m_algo_rAWBOutput.awb_sync_input_n3d.i4LightMode;
  m_rAWBOutputN3d.parent_blk_num_x =
      m_algo_rAWBOutput.awb_sync_input_n3d.ParentBlkNumX;
  m_rAWBOutputN3d.parent_blk_num_y =
      m_algo_rAWBOutput.awb_sync_input_n3d.ParentBlkNumY;

  m_rAWBOutputN3d.xr = m_algo_rAWBOutput.awb_sync_input_n3d.i4XR;
  m_rAWBOutputN3d.yr = m_algo_rAWBOutput.awb_sync_input_n3d.i4YR;

  memcpy(&m_rAWBOutputN3d.private_info, &m_algo_rAWBOutput.private_info,
         sizeof(int32_t) * 40);
  memcpy(&m_rAWBOutputN3d.private_info_awbalgo, &m_algo_rAWBOutput.private_info,
         sizeof(int32_t) * 40);
  // ++ AWB Sync end

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_updateAWBParam() {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_PARAM,
                reinterpret_cast<void*>(&m_rAWBInitInput),
                sizeof(m_rAWBInitInput), NULL, 0);

  return MTRUE;
}

#if 1  // temp log func, will be replaced by ULOG wrapper
#include <stdarg.h>
static int awb_algo(int cond, const char* format, ...) {
  int err = 0;
  int ret = 0;
  char buffer[2048];

  if (cond) {
    va_list args;
    va_start(args, format);
    ret = vsnprintf(buffer, sizeof(buffer), format, args);
    if (ret >= 0) {
      AWB_LOGD("[%s]%.*s", __FUNCTION__, (MUINT32)ret, buffer);
    }
    va_end(args);
  }

  return err;
}

static int awb_algo_err(const char* format, ...) {
  int err = 0;
  int ret = 0;
  char buffer[2048];

  va_list args;
  va_start(args, format);
  ret = vsnprintf(buffer, sizeof(buffer), format, args);
  if (ret >= 0) {
    AWB_LOGE("[%s]%.*s", __FUNCTION__, (MUINT32)ret, buffer);
  }
  va_end(args);

  return err;
}

static int awb_algo_info(int cond,  const char* format, ...) {
  int err = 0;
  int ret = 0;
  char buffer[2048];
  if (cond) {
    va_list args;
    va_start(args, format);
    ret = vsnprintf(buffer, sizeof(buffer), format, args);
    if (ret >= 0) {
      AWB_LOGI("[%s]%.*s", __FUNCTION__, (MUINT32)ret, buffer);
    }
    va_end(args);
  }
  return err;
}

#endif

MBOOL AwbMgr::AWBAlgo_getRTDebugInfo(AWB_RT_DEBUG_INFO_T& a_rAWBRTDebugInfo) {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_RTDBG_INFO,
                reinterpret_cast<void*>(&a_rAWBRTDebugInfo),
                sizeof(a_rAWBRTDebugInfo), NULL, 0);

  return MTRUE;
}

MINT32 AwbMgr::AWBAlgo_getCCT() {
  MINT32 m_i4CCT;

  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_CCT, NULL, 0,
                reinterpret_cast<void*>(&m_i4CCT), sizeof(m_i4CCT));
  AWB_LOG_LV(AWB_LOG_LV0, "[%s] cct : %d \n", __FUNCTION__, m_i4CCT);

  return m_i4CCT;
}

MBOOL AwbMgr::AWBAlgo_allocate_working_buf() {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_ALLOCATE_WORKING_BUF,
                NULL, 0, NULL, 0);

  return MTRUE;
}
MBOOL AwbMgr::AWBAlgo_free_working_buf() {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_FREE_WORKING_BUF, NULL,
                0, NULL, 0);

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setSaEnable(MINT32 enable) {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_SA_ENABLE,
                reinterpret_cast<void*>(&enable), sizeof(MBOOL), NULL, 0);
  AWB_LOG_LV(AWB_LOG_LV0, "[%s] enable(%d)\n", __FUNCTION__, enable);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setGaEnable(MINT32 enable) {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_MA_ENABLE,
                reinterpret_cast<void*>(&enable), sizeof(MBOOL), NULL, 0);
  AWB_LOG_LV(AWB_LOG_LV0, "[%s] enable(%d)\n", __FUNCTION__, enable);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setFsEnable(MINT32 enable) {
  AWB_LOG_LV(AWB_LOG_LV0, "[%s] enable(%d)\n", __FUNCTION__, enable);
  cmd_set_aifa_enable_t en_ctrl = {enable};
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_AIFA_ENABLE,
                reinterpret_cast<void*>(&en_ctrl), sizeof(en_ctrl), NULL, 0);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setSaInfo(awb_sa_info& m_rSAInfo) {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_SA_INFO,
                reinterpret_cast<void*>(&m_rSAInfo), sizeof(awb_sa_info), NULL,
                0);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setGaInfo(awb_moon_info_t& m_rMaInfo) {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_MA_INFO,
                reinterpret_cast<void*>(&m_rMaInfo), sizeof(awb_moon_info_t),
                NULL, 0);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setFaInfo(awb_aifa_info_t& m_rFaInfo) {
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_AIFA_INFO,
                reinterpret_cast<void*>(&m_rFaInfo), sizeof(awb_aifa_info_t),
                NULL, 0);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setParamKey(const AWB_DB_KEY_T& awb_db_key) {
  cmd_set_db_map_key_in_t db_key = {0};
  db_key.project_id = awb_db_key.db_project;
  db_key.sensor_id = awb_db_key.db_sensor_id;
  db_key.sensor_mode = awb_db_key.db_sensor_mode;
  db_key.app_id = awb_db_key.db_app;
  db_key.custom_id = awb_db_key.db_custom_00;
  db_key.action_id = awb_db_key.db_action;
  db_key.camera_module_id = awb_db_key.db_camera_module;
  db_key.sensor_feature_id = awb_db_key.db_sensor_feature;
  db_key.custom_feature_id = awb_db_key.db_custom_feature;
  db_key.custom_feature_2_id = awb_db_key.db_custom_feature2;
  db_key.feature_id = awb_db_key.db_feature;
  db_key.flash_id = awb_db_key.db_flash;

  /*!< Flag for force to refresh algo variable*/
  db_key.force_refresh = awb_db_key.db_force_refresh;

  cmd_set_db_map_key_out_t key_out = {0};

  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_PARAM_MAP_KEY_ORG,
    reinterpret_cast<void*>(&db_key), sizeof(db_key),
    reinterpret_cast<void*>(&key_out), sizeof(cmd_set_db_map_key_out_t));

  m_i4AWBDBParamID = key_out.param_id_curr;
  m_bNeedUpdateParam = key_out.is_changed;

  if (m_bNeedUpdateParam == 1) {
    AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] NeedUpdateParam - Project(%d) Sensor(0x%X) SensorMode(%d) "
    "APP(%d) Custom(%d) Action(%d) CameraModule(%d) SensorFeature(%d) "
    "CustomerFeature(%d) Refresh(%d)\n", __FUNCTION__, m_i4SensorIdx,
    db_key.project_id, db_key.sensor_id, db_key.sensor_mode,
    db_key.app_id, db_key.custom_id, db_key.action_id,
    db_key.camera_module_id, db_key.sensor_feature_id,
    db_key.custom_feature_id, db_key.force_refresh);
  }

  // Read feature DB
  if (m_i4ReadFeatureDbRes == MFALSE) {
    feature_db_ParamMap feature_DBKeyStatus = { 0 };
    feature_db_ParamMap feature_paramMap = { 0 };
    feature_db_all_ParamPtr feature_paramData = { 0 };

    feature_paramMap.db_CustomIDFeature = awb_db_key.db_custom_00;
    feature_paramMap.db_ProjectIDFeature = awb_db_key.db_project;
    feature_paramMap.db_SensorIDFeature = awb_db_key.db_sensor_id;
    feature_paramMap.db_ActionIDFeature = awb_db_key.db_action;
    feature_paramMap.db_SensorModeIDFeature = awb_db_key.db_sensor_mode;
    feature_paramMap.db_AppIDFeature = awb_db_key.db_app;
    feature_paramMap.db_FeatureParamID = 0;
    feature_paramMap.db_CameraModuleIDFeature = awb_db_key.db_camera_module;
    feature_paramMap.db_SensorFeatureIDFeature = awb_db_key.db_sensor_feature;
    feature_paramMap.db_CustomFeatureIDFeature = awb_db_key.db_custom_feature;
    feature_paramMap.db_AppSizeIDFeature = 0;
    feature_paramMap.db_YUVSizeIDFeature = awb_db_key.db_yuvsize;
    feature_paramMap.db_FPSIDFeature = awb_db_key.db_fps;

    // FeatureDB ReadData
    FeatureUtil_LoadData_In data_in = { 0, 0, 0 };
    data_in.m_paramap = &feature_paramMap;
    data_in.m_helper = &m_FeatureHelper;
    feature_all_Param* pdata_out = &m_Featurebuff;
    FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_LOAD_DATA,
      reinterpret_cast<void*>(&data_in), sizeof(feature_db_ParamMap),
      reinterpret_cast<void*>(pdata_out), sizeof(feature_all_Param));

    // FeatureDB GetKeyStatus
    FeatureUtil_GetKeyStatus_In keystat_in = { 0, 0 };
    keystat_in.m_helper = &m_FeatureHelper;
    feature_db_ParamMap* pkeystat_out = &feature_DBKeyStatus;
    FeatureUtil_Ctrl(FEATURE_CTRL_RCNT_GET_DB_KEY,
      reinterpret_cast<void*>(&keystat_in), sizeof(FeatureUtil_GetKeyStatus_In),
      reinterpret_cast<void*>(pkeystat_out), sizeof(feature_db_ParamMap));

    AWB_LOG_LV(AWB_LOG_LV0, "[%s][feature_db] paramMap:(%zu) paramID:(%d) "
      "AppSize(%d) aiawbenable:(%d,%d,%d,%d,%d,%d,%d,%d,%d) "
      "aiawbenable_sensorcal:(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
      __FUNCTION__, sizeof(feature_paramMap),
      feature_DBKeyStatus.db_FeatureParamID,
      feature_paramMap.db_AppSizeIDFeature,
      m_Featurebuff.aiawbenable_group.enable,
      m_Featurebuff.aiawbenable_group.isothr,
      m_Featurebuff.aiawbenable_group.lvthr,
      m_Featurebuff.aiawbenable_group.countthr,
      m_Featurebuff.aiawbenable_group.modelname,
      m_Featurebuff.aiawbenable_group.capfps,
      m_Featurebuff.aiawbenable_group.pvfps,
      m_Featurebuff.aiawbenable_group.boostvalue,
      m_Featurebuff.aiawbenable_group.deadline,
      m_Featurebuff.aiawbenable_group.sensorcal[0],
      m_Featurebuff.aiawbenable_group.sensorcal[1],
      m_Featurebuff.aiawbenable_group.sensorcal[2],
      m_Featurebuff.aiawbenable_group.sensorcal[3],
      m_Featurebuff.aiawbenable_group.sensorcal[4],
      m_Featurebuff.aiawbenable_group.sensorcal[5],
      m_Featurebuff.aiawbenable_group.sensorcal[6],
      m_Featurebuff.aiawbenable_group.sensorcal[7],
      m_Featurebuff.aiawbenable_group.sensorcal[8],
      m_Featurebuff.aiawbenable_group.sensorcal[9]);

    m_i4ReadFeatureDbRes = MTRUE;
    m_i4FeatureDBParamID = feature_DBKeyStatus.db_FeatureParamID;
  }

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_getParam() {
  // get HW config setting
  cmd_get_tune_param_out_t param_req;
  param_req.idx = AWB_TUNEPARAM_HW_CONFIG;
  param_req.p_data = reinterpret_cast<void*>(&m_statParam);
  param_req.size = sizeof(m_statParam);
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_PARAM,
                NULL, 0, &param_req, sizeof(param_req));

  // get AWB light area
  param_req.idx = AWB_TUNEPARAM_AWB_AREA;
  param_req.p_data = reinterpret_cast<void*>(&m_rAWBLightArea[0]);
  param_req.size = sizeof(m_rAWBLightArea);
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_PARAM,
                NULL, 0, &param_req, sizeof(param_req));

  // get PWB/MWB reference area
  param_req.idx = AWB_TUNEPARAM_PWB_REF_AREA;
  param_req.p_data = reinterpret_cast<void*>(&m_rPWBReferenceArea);
  param_req.size = sizeof(m_rPWBReferenceArea);
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_PARAM,
                NULL, 0, &param_req, sizeof(param_req));

  // get PWB light area
  param_req.idx = AWB_TUNEPARAM_PWB_NEU_AREA;
  param_req.p_data = reinterpret_cast<void*>(&m_rPWBLightArea[0]);
  param_req.size = sizeof(m_rPWBLightArea);
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_PARAM,
                NULL, 0, &param_req, sizeof(param_req));

  // get rotate matrix
  param_req.idx = AWB_TUNEPARAM_ROTATE_MAT;
  param_req.p_data = reinterpret_cast<void*>(&m_rotateMatrix);
  param_req.size = sizeof(m_rotateMatrix);
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_PARAM,
                NULL, 0, &param_req, sizeof(param_req));

  // get AWB convergence speed
  param_req.idx = AWB_TUNEPARAM_CVSPEED;
  param_req.p_data = reinterpret_cast<void*>(&m_rConvergence);
  param_req.size = sizeof(m_rConvergence);
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_PARAM,
                NULL, 0, &param_req, sizeof(param_req));

  // get HDR WB method
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_HDR_WB_METHOD,
                NULL, 0, reinterpret_cast<void*>(&m_i4HDRWB_method),
                sizeof(m_i4HDRWB_method));

  AWB_LOG_IF(m_i4DgbLog,
    "[%s][%d] m_i4HDRWB_method(%d)", __FUNCTION__, m_i4SensorIdx,
  m_i4HDRWB_method);

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_init() {
  // awb mode
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_MODE, &m_eAWBMode,
    sizeof(lib3a_awb_mode_t), NULL, 0);

  // hdr mode
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_HDR_MODE,
    &m_AWBHDRInfo.eHdrMode, sizeof(m_AWBHDRInfo.eHdrMode), NULL, 0);

  // set sensor size
  cmd_set_sensor_info_in_t sensor_info = {0};
  sensor_info.is_sensor_awb = MFALSE;
  sensor_info.rc_cnv_support = MFALSE;
  sensor_info.sensor_mode = m_u4SensorMode;
  sensor_info.sensor_w = 0;
  sensor_info.sensor_h = 0;
  sensor_info.fps = AWB_ALGO_FPS_15;
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_SENSOR_INFO,
    &sensor_info, sizeof(cmd_set_sensor_info_in_t), NULL, 0);

  // set pipe info
  cmd_set_pipeline_info_in_t pipe_info = {0};
  pipe_info.aa_raw_w = 0;
  pipe_info.aa_raw_h = 0;
  pipe_info.qbin_ratio = (m_i4QbinRatio == 0) ? (1) : (m_i4QbinRatio);
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_PIPELINE_INFO,
    &pipe_info, sizeof(cmd_set_pipeline_info_in_t), NULL, 0);

  // OTP gain
  awb_otpgain_cfg_t otp_cfg = {0};
  otp_cfg.cali_lit_num        = mGainSetNum;
  otp_cfg.hi_cct.unit_gain    = mUnitGain1;
  otp_cfg.hi_cct.golden_gain  = mGoldenGain1;
  otp_cfg.mid_cct.unit_gain   = mUnitGain2;
  otp_cfg.mid_cct.golden_gain = mGoldenGain2;
  otp_cfg.low_cct.unit_gain   = mUnitGain3;
  otp_cfg.low_cct.golden_gain = mGoldenGain3;
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_OTP_GAIN,
    &otp_cfg, sizeof(awb_otpgain_cfg_t), NULL, 0);

  AWBInit();

  awb_init_output_t init_output = { NULL };
  init_output.output = &m_algo_rAWBOutput;
  init_output.raw_pregain1 = &mPostGain2_hi;
  init_output.raw_pregain1_m = &mPostGain2_med;
  init_output.raw_pregain1_l = &mPostGain2_low;
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_INIT_DONE, NULL,
                0, &init_output, sizeof(awb_init_output_t));

  if (m_bAlgoInitDone == MFALSE) {
    m_rAWBOutput.rPreviewAWBGain = m_algo_rAWBOutput.pv_awb_gain;
    m_rAWBOutput.rPreviewStrobeAWBGain = m_algo_rAWBOutput.pv_strobe_awb_gain;
    m_rAWBOutput.rPreviewFullWBGain = m_algo_rAWBOutput.pv_full_wb_gain;
    m_rAWBOutput.rCaptureAWBGain = m_algo_rAWBOutput.cp_awb_gain;
    m_rAWBOutput.rCaptureFullWBGain = m_algo_rAWBOutput.cp_full_wb_gain;
    m_rAWBOutput.rPreviewRAWPreGain2 = m_algo_rAWBOutput.pv_awb_gain;
    m_rAWBOutput.rPreviewStrobeRAWPreGain2 =
        m_algo_rAWBOutput.pv_strobe_raw_pregain2;
    memcpy(&m_rAWBOutput.rAWBInfo, &m_algo_rAWBOutput.awb_info,
           sizeof(AWB_INFO_T));
    memcpy(&m_rAWBOutput.rAWBSyncInput_N3D,
           &m_algo_rAWBOutput.awb_sync_input_n3d,
           sizeof(AWB_SYNC_INPUT_N3D_T));
    memcpy(&m_rAWBOutput.rAWBSyncOutput_N3D,
           &m_algo_rAWBOutput.awb_sync_output_n3d,
           sizeof(AWB_SYNC_OUTPUT_N3D_T));
    m_bAlgoInitDone = MTRUE;

    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] awb_gain(%d/%d/%d) m_bAlgoInitDone(0->1) ", __FUNCTION__,
      m_i4SensorIdx,
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R,
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G,
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B);
  }

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_calAWBinfo(AWB_GAIN_T& gain) {
  // cal AWB info by flash awb gain
  AWB_GAIN_T awb_gain = {0};
  awb_gain.i4R = gain.i4R;
  awb_gain.i4G = gain.i4G;
  awb_gain.i4B = gain.i4B;

  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_CAL_AWB_INFO,
    reinterpret_cast<void*>(&awb_gain) , sizeof(AWB_GAIN_T),
    reinterpret_cast<void*>(&m_rAWBOutput.rAWBInfo), sizeof(AWB_INFO_T));

  // P1 gain is by AWB, P2 gain is by flash
  m_ISP_AWBInfo.pgn.i4R = m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
  m_ISP_AWBInfo.pgn.i4G = m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
  m_ISP_AWBInfo.pgn.i4B = m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;
  setIspAwbInfo(m_i4SensorIdx, m_rAWBOutput.rAWBInfo);

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] awb_gain(%d/%d/%d) cct(%d) ", __FUNCTION__,
    m_i4SensorIdx,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G,
    m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B,
    m_rAWBOutput.rAWBInfo.i4CCT);

  return MTRUE;
}


MBOOL AwbMgr::AWBSyncAlgo_setParamKey(
  const awb_config_info_t& awb_config_info) {
  awbsync_ParamMapKey awbsync_db_key = {};
  awbsync_db_key.db_ProjectIDAWBSync = awb_config_info.db_project;
  awbsync_db_key.db_SensorIDAWBSync = awb_config_info.db_sensor_id;
  awbsync_db_key.db_SensorModeIDAWBSync = awb_config_info.db_sensor_mode;
  awbsync_db_key.db_AppIDAWBSync = awb_config_info.db_app;
  awbsync_db_key.db_CustomIDAWBSync = awb_config_info.db_custom_00;
  awbsync_db_key.db_ActionIDAWBSync = awb_config_info.db_action;

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] AWBSync DB Key, Project(%d) Sensor(0x%X) SensorMode(%d) "
    "APP(%d) Custom(%d) Action(%d)", __FUNCTION__, m_i4SensorIdx,
  awbsync_db_key.db_ProjectIDAWBSync, awbsync_db_key.db_SensorIDAWBSync,
  awbsync_db_key.db_SensorModeIDAWBSync, awbsync_db_key.db_AppIDAWBSync,
  awbsync_db_key.db_CustomIDAWBSync, awbsync_db_key.db_ActionIDAWBSync);

  awb_standby_feature_ctrl(m_i4SensorIdx,
    SYNC_AWB_FEATURE_SET_PARAM_MAP_KEY_ORG,
    reinterpret_cast<void*>(&awbsync_db_key), sizeof(awbsync_db_key), NULL, 0);

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_getDefaultSetting() {
  cmd_get_default_setting_t param_req;
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_DEFAULT_SETTING,
                NULL, 0, &param_req, sizeof(param_req));

  m_ISP_AWBInfo.awbgain_nopref.i4R = m_ISP_AWBInfo.current_awbgain.i4R
    = m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R = param_req.dft_gain.i4R;

  m_ISP_AWBInfo.awbgain_nopref.i4G = m_ISP_AWBInfo.current_awbgain.i4G
    = m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G = param_req.dft_gain.i4G;

  m_ISP_AWBInfo.awbgain_nopref.i4B = m_ISP_AWBInfo.current_awbgain.i4B
    = m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B = param_req.dft_gain.i4B;

  m_ISP_AWBInfo.cct = param_req.dft_cct;

  AWB_LOG_LV(AWB_LOG_LV0, "[%s][%d] gain(%d/%d/%d) cct(%d)", __FUNCTION__,
    m_i4SensorIdx,
    param_req.dft_gain.i4R, param_req.dft_gain.i4G, param_req.dft_gain.i4B,
    param_req.dft_cct);
  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_setColorInfo(const awb_input_info_t& awb_input_info) {
  AWB_CS_INFO_FIT_T awb_cs_info[2];

  for (int i = 0; i < 2; i++) {
    awb_cs_info[i].direction = i;

    if (awb_input_info.color_info[i].enable) {
      awb_cs_info[i].scene_lv = m_scene_lv;
      awb_cs_info[i].cct = awb_input_info.color_info[i].raw.cct;
      awb_cs_info[i].r = awb_input_info.color_info[i].raw.r;
      awb_cs_info[i].g = awb_input_info.color_info[i].raw.g;
      awb_cs_info[i].b = awb_input_info.color_info[i].raw.b;
      awb_cs_info[i].clear = awb_input_info.color_info[i].raw.clear;
      awb_cs_info[i].wideband = awb_input_info.color_info[i].raw.wideband;
      awb_cs_info[i].ir_ratio = awb_input_info.color_info[i].raw.ir_ratio;
      awb_cs_info[i].x = awb_input_info.color_info[i].raw.x;
      awb_cs_info[i].y = awb_input_info.color_info[i].raw.y;
      awb_cs_info[i].lux = awb_input_info.color_info[i].raw.lux;

      AWB_LOG_IF(m_i4DgbLog,
        "[%s][%d] direction[%d] : lv/cct/r/g/b/clear/wideband/ir_ratio/x/y/lux "
        "(%d/%f/%f/%f/%f/%f/%f/%f/%f/%f/%f)", __FUNCTION__, m_i4SensorIdx,
        awb_cs_info[i].direction,
        awb_cs_info[i].scene_lv,
        awb_cs_info[i].cct,
        awb_cs_info[i].r,
        awb_cs_info[i].g,
        awb_cs_info[i].b,
        awb_cs_info[i].clear,
        awb_cs_info[i].wideband,
        awb_cs_info[i].ir_ratio,
        awb_cs_info[i].x,
        awb_cs_info[i].y,
        awb_cs_info[i].lux);

      awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_CS_INFO,
        reinterpret_cast<void*>(&awb_cs_info[i]), sizeof(AWB_CS_INFO_FIT_T),
        NULL, 0);
    } else {
      AWB_LOG_IF(m_i4DgbLog, "[%s][%d] direction(%d) : Not enabled",
        __FUNCTION__, m_i4SensorIdx, awb_cs_info[i].direction);
    }
  }
  return MTRUE;
}

static MINT32 div_round(int const x, int const y) {
  return ((y == 0) ? (0)
                   : (((x < 0) ^ (y < 0)) ? ((x - (y / 2)) / y)
                                          : ((x + (y / 2)) / y)));
}

static MINT32 clamp(int const x, int const a, int const b) {
  int max = (a > b) ? (a) : (b);
  int min = (a > b) ? (b) : (a);
  return (((x) > (max)) ? (max) : (((x) < (min)) ? (min) : (x)));
}

MBOOL AwbMgr::AWBAlgo_setAWBSpeed() {
  cmd_set_speed_ctrl_in_t m_cmd_set_speed_ctrl;
  if (m_eSpeedLevel == MTK_AWB_SPEED_CTRL_OFF) {
    m_cmd_set_speed_ctrl.speed_enable = MFALSE;
    m_cmd_set_speed_ctrl.smooth_speed = m_rConvergence.i4Speed;
  } else {  // Control noraml AWB converge speed for special application
    MINT32 level = (MINT32)m_eSpeedLevel - (MINT32)MTK_AWB_SPEED_CTRL_OFF;
    MINT32 speed = m_rConvergence.i4Speed;
    MINT32 decrease_range =
        (MINT32)MTK_AWB_SPEED_CTRL_OFF -
        (MINT32)MTK_AWB_SPEED_CTRL_LEVEL_MIN - 1;
    MINT32 increase_range =
        (MINT32)MTK_AWB_SPEED_CTRL_LEVEL_MAX -
        (MINT32)MTK_AWB_SPEED_CTRL_OFF - 1;
    if (level > 0) {  // increase speed
      m_cmd_set_speed_ctrl.smooth_speed =
          speed + (level * div_round((AWB_SPEED_MAX - speed), increase_range));
    } else {  // decrease speed
      m_cmd_set_speed_ctrl.smooth_speed =
          speed + (level * div_round((speed - AWB_SPEED_MIN), decrease_range));
    }
    m_cmd_set_speed_ctrl.speed_enable = MTRUE;
    m_cmd_set_speed_ctrl.smooth_speed =
        clamp(m_cmd_set_speed_ctrl.smooth_speed, AWB_SPEED_MIN, AWB_SPEED_MAX);
  }
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_SET_SPEED_CTRL,
                reinterpret_cast<void*>(&m_cmd_set_speed_ctrl),
                sizeof(m_cmd_set_speed_ctrl), NULL, 0);
  AWB_LOG_LV(AWB_LOG_LV0,
      "[%s()] speed_level %d, ctrl_off %d, speed_ctrl_enable %d, "
      "speed_ctrl_speed %d, nvram_speed %d\n",
      __FUNCTION__, m_eSpeedLevel, MTK_AWB_SPEED_CTRL_OFF,
      m_cmd_set_speed_ctrl.speed_enable, m_cmd_set_speed_ctrl.smooth_speed,
      m_rConvergence.i4Speed);
  return MTRUE;
}

MBOOL AwbMgr::getAWBMockModeAAInfo(mtk_cam_uapi_awb_param& awb_stat_config) {
  awb_stat_config.stat_en = 0x1;
  awb_stat_config.windownum_x = 128;
  awb_stat_config.windownum_y = 96;
  awb_stat_config.lowthreshold_r = 0x1;
  awb_stat_config.lowthreshold_g = 0x1;
  awb_stat_config.lowthreshold_b = 0x1;
  awb_stat_config.highthreshold_r = 0xFFE;
  awb_stat_config.highthreshold_g = 0xFFE;
  awb_stat_config.highthreshold_b = 0xFFE;
  awb_stat_config.lightsrc_lowthreshold_r = 0x4;
  awb_stat_config.lightsrc_lowthreshold_g = 0x4;
  awb_stat_config.lightsrc_lowthreshold_b = 0x4;
  awb_stat_config.lightsrc_highthreshold_r = 0xFE0;
  awb_stat_config.lightsrc_highthreshold_g = 0xFE0;
  awb_stat_config.lightsrc_highthreshold_b = 0xFE0;
  awb_stat_config.pregainlimit_r = 0xFFF;
  awb_stat_config.pregainlimit_g = 0xFFF;
  awb_stat_config.pregainlimit_b = 0xFFF;

  awb_stat_config.pregain_r = 512;
  awb_stat_config.pregain_g = 512;
  awb_stat_config.pregain_b = 512;

  awb_stat_config.valid_datawidth = 4095;
  awb_stat_config.hdr_support_en = 1;
  awb_stat_config.stat_mode = 1;
  awb_stat_config.error_ratio = 40;

  awb_stat_config.format_shift = 0;
  awb_stat_config.postgain_r = 512;
  awb_stat_config.postgain_g = 512;
  awb_stat_config.postgain_b = 512;

  awb_stat_config.postgain2_hi_r = 512;
  awb_stat_config.postgain2_hi_g = 512;
  awb_stat_config.postgain2_hi_b = 512;

  awb_stat_config.postgain2_med_r = 512;
  awb_stat_config.postgain2_med_g = 512;
  awb_stat_config.postgain2_med_b = 512;

  awb_stat_config.postgain2_low_r = 512;
  awb_stat_config.postgain2_low_g = 512;
  awb_stat_config.postgain2_low_b = 512;

  for (int i = 0; i < MTK_CAM_UAPI_AWB_MAX_LIGHT_AREA_NUM; i++) {
    awb_stat_config.awbxv_win_r[i] = 0;
    awb_stat_config.awbxv_win_l[i] = 0;
    awb_stat_config.awbxv_win_d[i] = 0;
    awb_stat_config.awbxv_win_u[i] = 0;
  }

  for (int i = 0; i < 4; i++) {
    awb_stat_config.med_region[i] = 0;
    awb_stat_config.low_region[i] = 0;
  }

  MUINT32 rCscCCM[9] = {0x200, 0, 0, 0, 0x200, 0, 0, 0, 0x200};
  memcpy(&awb_stat_config.csc_ccm, &rCscCCM, sizeof(rCscCCM));
  awb_stat_config.acc = 9;
  awb_stat_config.pregain2_r = 512;
  awb_stat_config.pregain2_g = 512;
  awb_stat_config.pregain2_b = 512;

  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s()][AWBStatConfig] stat_en:0x%x (multiexp %d) "
    "WindowNumX/Y(%d/%d) PreGainLimitR/G/B(%d/%d/%d) "
    "ValidDataWidth(%d) StatMode(%d) hdr_support_en(%d) "
    "error_ratio(%d) pregain2(%d/%d/%d)\n",
    __FUNCTION__, awb_stat_config.stat_en, 0,
    awb_stat_config.windownum_x, awb_stat_config.windownum_y,
    awb_stat_config.pregainlimit_r,
    awb_stat_config.pregainlimit_g,
    awb_stat_config.pregainlimit_b,
    awb_stat_config.valid_datawidth,
    awb_stat_config.stat_mode,
    awb_stat_config.hdr_support_en, awb_stat_config.error_ratio,
    awb_stat_config.pregain2_r,
    awb_stat_config.pregain2_g,
    awb_stat_config.pregain2_b);
  return MTRUE;
}

MBOOL AwbMgr::AIAWB_init() {
  m_rAIAWBInfo.skipframe = 0;
  m_rAIAWBInfo.queue_len = -1;
  m_rAIAWBInfo.runtime_count = 0;

  m_pAimember = NULL;
  m_i4queueLen = 1;  // preview
  m_i4ManualAIAWB = 0;
  m_i4GA_bufIndex = 0;
  m_i4GA_init = 0;

  // Feature DB Setting
  if (MFALSE == m_i4ReadFeatureDbRes) {
    AWB_LOG_LV(AWB_LOG_LV0, "[%s][%d] read AI feature DB result(%d)\n",
      __FUNCTION__, m_i4SensorIdx);
    m_rAIAWBInfo.ga_enable = 0;
    m_rAIAWBInfo.runtime_iso_thr = 0;
    m_rAIAWBInfo.runtime_cnt_thr = 0;
  } else {
    // m_rAIAWBInfo.ga_enable = (m_bAIAWBenable) ?
    //     m_Featurebuff.aiawbenable_group.enable : 0;
    m_rAIAWBInfo.ga_enable = 0;
    m_rAIAWBInfo.runtime_iso_thr = m_Featurebuff.aiawbenable_group.isothr;
    m_rAIAWBInfo.runtime_cnt_thr = m_Featurebuff.aiawbenable_group.countthr;
    m_rAIAWBInfo.pv_fps = m_Featurebuff.aiawbenable_group.pvfps;
    m_rAIAWBInfo.cap_fps = m_Featurebuff.aiawbenable_group.capfps;
    m_rAIAWBInfo.skipframe_ref = calSkipFrame(m_i4RealFPS, m_rAIAWBInfo.pv_fps);
    m_i4GA_model = m_Featurebuff.aiawbenable_group.modelname;
    // Sensor config
    for (int32_t idx = 0; idx < 28; idx++) {
      m_sensorcal[idx] = m_Featurebuff.aiawbenable_group.sensorcal[idx];
    }
  }

  // check AOV enable setting
  if (m_i4AovEnable == 1) {
    AWB_LOG("[%s][%d] AOV is enabled: e2e_en(%d->0)\n",
      __FUNCTION__, m_i4SensorIdx, m_rAIAWBInfo.ga_enable);
    m_rAIAWBInfo.ga_enable = 0;
  }

  // AIGA Init
  if (m_rAIAWBInfo.ga_enable) {
    eAIGA_RETURN_CODE eErr;
    aiga_init_t ga_init = { 0 };
    // ga_init.hdr_enable = 0;  // don't care
    ga_init.aao_stat_line_size = m_AAOStride;
    ga_init.aao_w_size = m_statParam.i4WindowNumX;
    ga_init.aao_h_size = m_statParam.i4WindowNumY;
    ga_init.model_version = m_i4GA_model;
    ga_init.enable_linear_mode = m_statParam.i4StatMode;
    ga_init.sensor_config.enable = m_sensorcal[0];
    for (int32_t idx = 0; idx < 27; idx++) {
      ga_init.sensor_config.param[idx] = m_sensorcal[idx + 1];
    }
    ga_init.status = &m_i4GA_status;

    if (NULL == m_rAIAWBInfo.aiga_init_out) {
      m_rAIAWBInfo.aiga_init_out = reinterpret_cast<aiga_output_t*>
                                  (malloc(sizeof(aiga_output_t)));
      if (NULL == m_rAIAWBInfo.aiga_init_out) {
        AWB_LOG("[%s][%d] aiga output buffer NULL: e2e_en(%d->0)\n",
          __FUNCTION__, m_i4SensorIdx, m_rAIAWBInfo.ga_enable);

        m_rAIAWBInfo.ga_enable = 0;
        m_i4GA_init = 1;
        return MFALSE;
      }
    }

    AAA_TRACE_D("aiga_init");
    eErr = aiga_init(ga_init, &m_pAimember, &m_rAIAWBInfo.aiga_init_out);
    AAA_TRACE_END_D;

    if (eErr == eAIGA_RETURN_SUCCESS) {
      m_rAIAWBInfo.ga_bufsize = m_rAIAWBInfo.aiga_init_out->buf_size;
      initBuf(m_rAIAWBInfo.ga_bufsize);
    } else {
      m_pAimember = NULL;
      m_rAIAWBInfo.ga_buf = NULL;
      m_rAIAWBInfo.ga_enable = 0;
      m_rAIAWBInfo.ga_bufsize = 0;
      AWB_LOG("[%s][%d] aiga_init fail - eErr = %d\n",
        __FUNCTION__, m_i4SensorIdx, eErr);
    }

    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] [E2E] en(%d) db_en(%d) isoThr(%d) countThr(%d) "
      "fps(pv %d/cap %d) aao_stride(%d) aao x/y(%d/%d) model_ver(%d) "
      "linear_mode(%d) sensor config - enable(%d) param[0/4/8](%d/%d/%d) "
      "ga_bufIndex= %d, ga_curr_buf(%p), ga_buf_que(%p/%p/%p), "
      "ga_status(0x%x)\n",
      __FUNCTION__,
      m_i4SensorIdx, m_rAIAWBInfo.ga_enable,
      m_Featurebuff.aiawbenable_group.enable, m_rAIAWBInfo.runtime_iso_thr,
      m_rAIAWBInfo.runtime_cnt_thr, m_rAIAWBInfo.pv_fps, m_rAIAWBInfo.cap_fps,
      ga_init.aao_stat_line_size, ga_init.aao_w_size, ga_init.aao_h_size,
      ga_init.model_version, ga_init.enable_linear_mode,
      ga_init.sensor_config.enable, ga_init.sensor_config.param[0],
      ga_init.sensor_config.param[4], ga_init.sensor_config.param[8],
      m_i4GA_bufIndex, m_AIGA_OutBuf[m_i4GA_bufIndex],
      m_AIGA_OutBuf[0], m_AIGA_OutBuf[1], m_AIGA_OutBuf[2], m_i4GA_status);
  } else {
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] [E2E] en(%d) db_en(%d)\n",
      __FUNCTION__, m_i4SensorIdx, m_rAIAWBInfo.ga_enable,
      m_Featurebuff.aiawbenable_group.enable);
  }

  m_i4GA_init = 1;
  m_rAIAWBInfo.runtime_enable = 1;
  return MTRUE;
}

MBOOL AwbMgr::AIAWB_deinit() {
  AAA_TRACE_D("aiga_deinit");
  if (NULL != m_pAimember)
    aiga_deinit(m_pAimember);
  AAA_TRACE_END_D;

  uninitBuf();
  m_i4GA_init = 0;
  m_i4AIMARuntimeEnable = 0;
  m_i4AISARuntimeEnable = 0;
  m_i4AIFSRuntimeEnable = 0;
  memset(&m_rAIAWBInfo, 0, sizeof(GAAWB_INFO_T));

  // feature DB
  if (m_i4ReadFeatureDbRes == MTRUE) {
    m_i4ReadFeatureDbRes = MFALSE;
  }
  AWB_LOG_LV(AWB_LOG_LV0,
    "[%s][%d] deinit done, MasterIdx: %d\n",
    __FUNCTION__, m_i4SensorIdx, m_i4MasterIdx);

  return MTRUE;
}

MBOOL AwbMgr::AIAWB_FPSdecision(MUINT32 exposure_time) {
  MINT32 real_fps = 1000000000 / exposure_time;
  if (real_fps >= m_i4MaxFPS) {
    real_fps = m_i4MaxFPS;
  }
  if (real_fps != m_i4RealFPS) {
    m_i4RealFPS = real_fps;
    m_rAIAWBInfo.skipframe_ref = calSkipFrame(m_i4RealFPS, m_rAIAWBInfo.pv_fps);
  }

  // check cache status for FPS change
  if (1 == m_rAIAWBInfo.cache_enable) {
    MINT32 cache_status = 0;
    cache_status = (1 == m_rAIAWBInfo.cache_hit) ? 1 : 0;  // 1: hit
    if (cache_status != m_rAIAWBInfo.cache_status) {
      m_rAIAWBInfo.queue_len = -1;
      m_rAIAWBInfo.cache_status = cache_status;
      if (m_rAIAWBInfo.cache_status) {
        m_rAIAWBInfo.skipframe_ref = calSkipFrame(m_i4RealFPS, CACHE_FPS);
        AWB_LOG_LV(AWB_LOG_LV0,
          "[%s()][In cache - change fps] m_i4SkipFrame_ref = %d\n",
          __FUNCTION__, m_rAIAWBInfo.skipframe_ref);
      }
    }
  }

  if ((1 != m_rAIAWBInfo.cache_status) &&
      (m_rAIAWBInfo.queue_len != m_i4queueLen)) {
    m_rAIAWBInfo.queue_len = m_i4queueLen;
    if (m_i4queueLen == 0) {
      m_rAIAWBInfo.skipframe_ref = calSkipFrame(m_i4RealFPS,
        m_rAIAWBInfo.cap_fps);
      AWB_LOG_LV(AWB_LOG_LV0,
        "[%s()][In capture - change fps] m_i4SkipFrame_ref = %d\n",
        __FUNCTION__, m_rAIAWBInfo.skipframe_ref);
    } else {
      m_rAIAWBInfo.skipframe_ref = calSkipFrame(m_i4RealFPS,
        m_rAIAWBInfo.pv_fps);
      AWB_LOG_LV(AWB_LOG_LV0,
        "[%s()][In preview - change fps] m_i4SkipFrame_ref = %d\n",
        __FUNCTION__, m_rAIAWBInfo.skipframe_ref);
    }
  }

  AWB_LOG_IF(m_i4DgbLog, "[%s()] QueueLen = %d, m_i4SkipFrame_ref = %d "
    "[cache] en/hit/status (%d/%d/%d)\n",
    __FUNCTION__, m_i4queueLen, m_rAIAWBInfo.skipframe_ref,
    m_rAIAWBInfo.cache_enable, m_rAIAWBInfo.cache_hit,
    m_rAIAWBInfo.cache_status);

  return MTRUE;
}

MBOOL AwbMgr::AWBAlgo_handleAIAWB(AWB_ALGO_INPUT_T& a_rAWBInput,
                                const awb_calc_info_t& awb_calc_info) {
  AAA_TRACE_D("AIGA_getQueueLen");
  if (NULL != m_pAimember) {
    m_i4queueLen = aiga_getQueueLen(m_pAimember);
  } else {
    m_i4queueLen = 0;
    AWB_LOG("[%s][%d] param is NULL", __FUNCTION__, m_i4SensorIdx);
  }
  AAA_TRACE_END_D;

  // FPS decision
  AIAWB_FPSdecision(awb_calc_info.exposure_time);

  // check if runtime disable or not
  if (!m_i4ManualAIAWB) {
    getAIAWBRuntimeEnable(awb_calc_info);
  }

  AWB_LOG_IF(m_i4DgbLog,
    "[%s][%d] m_i4MaxFPS(%d) m_i4RealFPS(%d) m_i4MasterIdx(%d) "
    "skipframe_ref(%d) skipframe(%d) m_i4queueLen(%d) runtime_enable(%d)\n",
    __FUNCTION__, m_i4SensorIdx, m_i4MaxFPS, m_i4RealFPS, m_i4MasterIdx,
    m_rAIAWBInfo.skipframe_ref, m_rAIAWBInfo.skipframe,
    m_i4queueLen, m_rAIAWBInfo.runtime_enable);

  if (m_rAIAWBInfo.runtime_enable && (0 == m_rAIAWBInfo.skipframe) &&
      (m_i4SensorIdx == m_i4MasterIdx)) {
    auto pmap = m_AIGA_OutBuf[m_i4GA_bufIndex];
    m_i4GA_bufIndex = (m_i4GA_bufIndex + 1) % AIOUTPUT_BUF_NUM;

    if ((NULL != m_pAimember) && (NULL != pmap)) {
      aiga_input_t rinput_info = { 0 };
      rinput_info.p_aao = NULL;
      rinput_info.p_map = pmap;

      // get AAO hls address
      if (NULL == a_rAWBInput.hls_raw_stat) {
        AWB_LOG("[%s][%d] req(%d) hls_raw_stat is NULL",
          __FUNCTION__, m_i4SensorIdx, awb_calc_info.magic_num);
      } else if (0 == m_i4GA_init) {
        AWB_LOG("[%s][%d] req(%d) aiga init not ready, m_i4GA_status(%d)",
          __FUNCTION__, m_i4SensorIdx, awb_calc_info.magic_num, m_i4GA_status);
      } else {
        eAIGA_RETURN_CODE eErr;
        auto phls = a_rAWBInput.hls_raw_stat;

        // preprocess
        AAA_TRACE_D("aiga_preprocess");
        eErr = aiga_hls_preprocess(const_cast<aao_raw_data*>
            (&phls->aao), m_pAimember);
        AAA_TRACE_END_D;

        AWB_LOG_LV(AWB_LOG_LV0,
          "[%s][%d] MagicNum(%d) MasterIdx(%d) aiga_run - p_aiga_member = %p, "
          "p_map = %p, aiga_hls_preprocess ret(%d), aao(%p)\n",
          __FUNCTION__,
          m_i4SensorIdx, awb_calc_info.magic_num, m_i4MasterIdx, m_pAimember,
          rinput_info.p_map, eErr, const_cast<aao_raw_data*>(&phls->aao));

        AAA_TRACE_D("aiga_run");
        aiga_run(m_pAimember, rinput_info);
        AAA_TRACE_END_D;

        m_rAIAWBInfo.ga_buf = reinterpret_cast<MVOID*>(rinput_info.p_map);
        m_rAIAWBInfo.aao_magic_num = awb_calc_info.magic_num;

        // Set AIAWB GA info
        m_rMAInfo.scene_lv = m_scene_lv;
        m_rMAInfo.magic_num = m_rAIAWBInfo.aao_magic_num;
        m_rMAInfo.p_map = reinterpret_cast<MUINT8*>(m_rAIAWBInfo.ga_buf);
        m_rMAInfo.buf_size = m_rAIAWBInfo.ga_bufsize;
        AWB_LOG_IF(m_i4DgbLog, "[%s][setGAInfo] MagicNum_GA(%d) "
            "p_ga_buf(%p) ga_bufsize(%d)\n",
            __FUNCTION__, m_rAIAWBInfo.aao_magic_num,
            m_rAIAWBInfo.ga_buf, m_rAIAWBInfo.ga_bufsize);
        AWBAlgo_setGaInfo(m_rMAInfo);

        AWB_LOG_IF(m_i4DbgCatEnable,
            "[CAT][AWB] sensor_index:%d MagicNum:%d AIMARun:Stamp\n",
            m_i4SensorIdx, m_rAIAWBInfo.aao_magic_num);
      }
    }

    m_rAIAWBInfo.skipframe = m_rAIAWBInfo.skipframe_ref;
  } else {
    m_rAIAWBInfo.skipframe--;
    if (m_rAIAWBInfo.skipframe < 0) {
      m_rAIAWBInfo.skipframe = 0;
    }

    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] runtime_enable(%d) skipframe(%d) MasterIdx(%d) - "
      "MagicNum = %d, p_aimember = %p, m_i4GA_bufIndex = %d, p_ga_buf = %p\n",
      __FUNCTION__, m_i4SensorIdx, m_rAIAWBInfo.runtime_enable,
      m_rAIAWBInfo.skipframe, m_i4MasterIdx, awb_calc_info.magic_num,
      m_pAimember, m_i4GA_bufIndex, m_rAIAWBInfo.ga_buf);
  }

  if (NULL != m_rAIAWBInfo.ga_buf) {
    // dump GA buf
    if (m_i4DumpGaOutEnable) {
      static MUINT32 count = 0;
      char fileName[FILE_NAME_SIZE];
      char folderName[FILE_NAME_SIZE];
      MINT32 ret;
      MINT32 size;
      size = m_rAIAWBInfo.ga_bufsize;
      AWB_LOG_LV(AWB_LOG_LV0, "[%s()] dump size = %d\n", __FUNCTION__, size);
      strncpy(folderName, "/data/vendor/camera_dump/ga", FILE_NAME_SIZE);
      ret = snprintf(fileName, sizeof(fileName),
                     "/data/vendor/camera_dump/ga/ga_%d_%d.raw", count++,
                     m_rAIAWBInfo.aao_magic_num);
      if (ret >= 0) {
        if (dumpBuf(fileName, folderName,
                    reinterpret_cast<void*>(m_rAIAWBInfo.ga_buf), size)) {
          AWB_LOG_LV(AWB_LOG_LV0,
            "[%s()][dump ga output] %s\n", __FUNCTION__, fileName);
        }
      }
    }
  }

  return MTRUE;
}

MBOOL AwbMgr::getAIAWBRuntimeEnable(const awb_calc_info_t& awb_calc_info) {
  if (awb_calc_info.iso >= m_rAIAWBInfo.runtime_iso_thr) {
    if (m_rAIAWBInfo.runtime_enable == 1) {
      m_rAIAWBInfo.runtime_count++;
      if (m_rAIAWBInfo.runtime_count > m_rAIAWBInfo.runtime_cnt_thr) {
        m_rAIAWBInfo.runtime_enable = 0;
        m_rAIAWBInfo.runtime_count = 0;
        AWB_LOG_LV(AWB_LOG_LV0, "[%s()] enable->disable\n", __FUNCTION__);
      }
    } else {
      m_rAIAWBInfo.runtime_count = 0;
    }
  } else {
    if (m_rAIAWBInfo.runtime_enable == 0) {
      m_rAIAWBInfo.runtime_count++;
      if (m_rAIAWBInfo.runtime_count > m_rAIAWBInfo.runtime_cnt_thr) {
        m_rAIAWBInfo.runtime_enable = 1;
        m_rAIAWBInfo.runtime_count = 0;
        AWB_LOG_LV(AWB_LOG_LV0, "[%s()] disable->enable\n", __FUNCTION__);
      }
    } else {
      m_rAIAWBInfo.runtime_count = 0;
    }
  }
  AWB_LOG_IF(m_i4DgbLog,
    "[%s()][Runtime] ISO(%d) ISOThr(%d) countThr(%d) count(%d) enable(%d) "
    "skipframe(%d)\n",
    __FUNCTION__, awb_calc_info.iso, m_rAIAWBInfo.runtime_iso_thr,
    m_rAIAWBInfo.runtime_cnt_thr, m_rAIAWBInfo.runtime_count,
    m_rAIAWBInfo.runtime_enable, m_rAIAWBInfo.skipframe);

  return MTRUE;
}

MBOOL AwbMgr::setManualAIAWB(const AIAWB_MANUAL_CTRL_T& aiawb_ctrl) {
  m_i4ManualAIAWB = aiawb_ctrl.manual;
  m_rAIAWBInfo.runtime_enable = aiawb_ctrl.enable;
  AWB_LOG_LV(AWB_LOG_LV0, "[%s] manual:%d, enable:%d\n", __FUNCTION__,
             aiawb_ctrl.manual, aiawb_ctrl.enable);
  return MTRUE;
}

MINT32 AwbMgr::calSkipFrame(MINT32 real_fps, MINT32 target_fps) {
  MINT32 skipframe_ref = 0;
  if (real_fps > target_fps) {
    skipframe_ref = (((real_fps/target_fps) + 999)/1000) - 1;
  } else {
    skipframe_ref = 0;
  }
  return skipframe_ref;
}

MBOOL AwbMgr::initBuf(MINT32 buf_size) {
  for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
    if (NULL == m_AIGA_OutBuf[i]) {
      m_AIGA_OutBuf[i] = (unsigned char*)malloc(buf_size);
    }
  }
  m_i4GA_bufIndex = (m_i4GA_bufIndex + 1) % AIOUTPUT_BUF_NUM;

  return MTRUE;
}

MBOOL AwbMgr::uninitBuf() {
  for (MINT32 i = 0; i < AIOUTPUT_BUF_NUM; i++) {
    if (NULL != m_AIGA_OutBuf[i]) {
      free(m_AIGA_OutBuf[i]);
    }
    AWB_LOG_LV(AWB_LOG_LV0,
      "[%s][%d] m_AIGA_OutBuf[%d]: %p -> NULL\n",
      __FUNCTION__, m_i4SensorIdx, i, m_AIGA_OutBuf[i]);
    m_AIGA_OutBuf[i] = NULL;
  }

  if (NULL != m_rAIAWBInfo.aiga_init_out) {
    free(m_rAIAWBInfo.aiga_init_out);
    m_rAIAWBInfo.aiga_init_out = NULL;
  }
  m_pAimember = NULL;

  return MTRUE;
}

MBOOL AwbMgr::SetCustomParam(void* param) {
  // AWB_LOG_LV(AWB_LOG_LV0, "[%s] i4SensorIdx(%d) m_u4SensorMode(%d)\n",
  //   __FUNCTION__, m_i4SensorIdx, m_u4SensorMode);

  return MTRUE;
}

MBOOL AwbMgr::SetCustomExtendParam(void* param) {
  // AWB_LOG_LV(AWB_LOG_LV0, "[%s] i4SensorIdx(%d) m_eSensorMode(%d)\n",
  //   __FUNCTION__, m_i4SensorIdx, m_u4SensorMode);

  return MTRUE;
}

MBOOL AwbMgr::SetCustomFlashCalcParam(void* param) {
  // AWB_LOG_LV(AWB_LOG_LV0, "[%s] i4SensorIdx(%d) m_u4SensorMode(%d)\n",
  //   __FUNCTION__, m_i4SensorIdx, m_u4SensorMode);

  return MTRUE;
}

MBOOL AwbMgr::DoCustomResume(void* result) {
  // AWB_LOG_LV(AWB_LOG_LV0, "[%s] i4SensorIdx(%d) m_u4SensorMode(%d)\n",
  //   __FUNCTION__, m_i4SensorIdx, m_u4SensorMode);

  return MTRUE;
}

MBOOL AwbMgr::GetSKipFlashCalc(bool* param) {
  // AWB_LOG_LV(AWB_LOG_LV0, "[%s] i4SensorIdx(%d) m_u4SensorMode(%d)\n",
  //              __FUNCTION__, m_i4SensorIdx, m_u4SensorMode);

  return MTRUE;
}
