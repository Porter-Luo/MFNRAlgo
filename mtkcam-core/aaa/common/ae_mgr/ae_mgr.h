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
/**
 * @file ae_mgr.h
 * @brief AE manager
 */
#ifndef AAA_COMMON_AE_MGR_AE_MGR_H_
#define AAA_COMMON_AE_MGR_AE_MGR_H_

#define LOG_TAG "ae_mgr_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

/* for stt */
#include <include/stt_mgr_public_if.h>
/* for ai3a */
#include <include/ai3a_mgr_public_if.h>

/* Property & log & Trace */
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

/* camera_custom */
#include <ae_custom_transform.h>

/* AE flow */
#include <ae_mgr_if.h>
#include <AeFlow/IAeFlow.h>
#include <common_types.h>
#include <ae_mgr_param.h>

/* AE algo */
#include <ae_stat_if.h>
#include <ae_pipe_if.h>
#include <aishutter_calc_if.h>

/* std */
#include <assert.h>
#include <math.h>
#include <sys/stat.h>
#include <time.h>
#include <array>
#include <memory>
#include <vector>
#include <map>

/* db */
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

#ifndef AE_ULOG_MODULE_ID
#define AE_ULOG_MODULE_ID
CAM_ULOG_DECLARE_MODULE_ID(MOD_AE_BASIC);
#endif

// userdebug log level
#define AE_LOG(loglevel, ...)        \
  do {                               \
    if (m_i4AELogLevel & loglevel) { \
      if (m_i4DgbLogE) {             \
        AE_LOGE(__VA_ARGS__);        \
      } else {                       \
        AE_LOGD(__VA_ARGS__);        \
      }                              \
    }                                \
  } while (0)

// user logI enable & userdebug level 1
#define AE_LOG_LV1(...)                         \
  do {                                          \
    if (m_i4DgbLogI) {                          \
      AE_LOGI(__VA_ARGS__);                     \
    } else if (m_i4AELogLevel & AE_LOG_LV_1) {  \
      AE_LOGD(__VA_ARGS__);                     \
    }                                           \
  } while (0)

/******************************************************************************
 *
 ******************************************************************************/

#define AE_LOGV(fmt, arg...) \
  CAM_ULOGMV("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
#define AE_LOGD(fmt, arg...) \
  CAM_ULOGMD("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
#define AE_LOGI(fmt, arg...) \
  CAM_ULOGMI("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
#define AE_LOGW(fmt, arg...) \
  CAM_ULOGMW("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
#define AE_LOGE(fmt, arg...) \
  CAM_ULOGME("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
#define AE_LOGA(fmt, arg...) \
  CAM_ULOGMA("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
#define AE_LOGF(fmt, arg...) \
  CAM_ULOGMF("[%d][%s] " fmt, m_i4SensorIdx, __FUNCTION__, ##arg)
//
#define AE_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      AE_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define AE_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      AE_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define AE_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      AE_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define AE_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      AE_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define AE_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      AE_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define AE_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      AE_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define AE_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      AE_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

#define AEE_ASSERT_AE(fmt, arg...)                       \
  do {                                                   \
    CAM_ULOGME("ASSERT [%d][%s] " fmt, m_i4SensorIdx,    \
               __FUNCTION__, ##arg);                     \
    NSCam::Utils::Aee::triggerAeeException(              \
        "ae_mgr_v4l2", NULL, fmt, ##arg);                \
    int res = raise(SIGKILL);                            \
    if (res)                                             \
      CAM_ULOGME("[%d][%s] raise fail, ret = %d",        \
                 fmt, m_i4SensorIdx, __FUNCTION__, res); \
  } while (0)

#define AE_property_get(key, value, default_value) \
  NSCam::Utils::Properties::property_get(key, value, default_value)

#define AE_property_get_int32(key, default_value) \
  NSCam::Utils::Properties::property_get_int32(key, default_value)

#define GETTIMESTAMP(time)                                        \
  {                                                               \
    struct timespec t;                                            \
    MUINT64 timestamp;                                            \
                                                                  \
    t.tv_sec = t.tv_nsec = 0;                                     \
    timestamp = 0;                                                \
    clock_gettime(CLOCK_MONOTONIC, &t);                           \
    timestamp = (MUINT64)((t.tv_sec) * 1000000000LL + t.tv_nsec); \
    time = timestamp;                                             \
  }

/******************************************************************************
 * AeCheckSize, it will check below in compile time
 ******************************************************************************/
// calc table size check
static_assert(
      sizeof(ae_calculation_setting_table) == sizeof(ae_calc_setting_tbl),
      "calc table size mismatch!");
// exp table size check
static_assert(sizeof(ae_exposure_setting_table) <= sizeof(ae_exp_setting_tbl),
              "exp table size mismatch!");
static_assert(sizeof(AEMeterArea_T) == sizeof(AEMeterAreaInfo),
              "AE meter area size mismatch!");
static_assert(sizeof(ae_pline_anchor_table) == sizeof(ae_pline_anchor_tbl),
              "pline anchor table size mismatch!");

/*******************************************************************************
 *
 *******************************************************************************/
/**
 * @brief AE manager
 */

class AeMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:  ////    Disallowed.
  //  Copy constructor is disallowed.
  AeMgr(AeMgr const&);
  //  Copy-assignment operator is disallowed.
  AeMgr& operator=(AeMgr const&);

 public:  ////
  explicit AeMgr(MINT32 const i4SensorIndex);
  ~AeMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static AeMgr& getInstance(MINT32 const i4SensorDev);
  MRESULT init(MINT32 i4SensorIdx, NSAeMgr::ESensorDev_T eSensorDev);
  MRESULT uninit();
  MRESULT Start();
  MRESULT Stop();
  MRESULT Resume();
  MRESULT Pause();

  MVOID prepareAeFinalResultMember();

  // set AIS DB
  MVOID setAIShutterDB(MVOID* pFeatureDB);

  // init expo setting
  MRESULT getAEInitExpoSetting(AEInitExpoSetting_T& a_rAEInitExpoSetting);

  // doAE
  MVOID doBackupRestore(uint32_t doAE_option);
  MRESULT doPvAE_v2(const MVOID* input);
  MRESULT doCapAE(const MVOID* input);
  // for frame sync
  MRESULT updateDualCamAESetting(MBOOL bIsMasterCam,
          DUALCAM_AE_SETTING_UPDATE_TYPE update_type);

  MBOOL dumpBuf(char* fileName, char* folderName, const void* pBuf,
                MUINT32 u4Size);
  MRESULT setAEStatPtr(MVOID* pAEStatBuf);

  // CCT feature APIs.
  MINT32 CCTOPAEHintCCTEnabled();
  MINT32 CCTOPAEEnable();
  MINT32 CCTOPAEDisable();
  MINT32 CCTOPAEGetEnableInfo(MINT32* a_pEnableAE, MUINT32* a_pOutLen);
  MINT32 CCTOPAESetSceneMode(MINT32 a_AEScene);
  MINT32 CCTOPAEGetAEScene(MINT32* a_pAEScene, MUINT32* a_pOutLen);
  MINT32 CCTOPAESetMeteringMode(MINT32 a_AEMeteringMode);
  MINT32 CCTOPAEGetExpParam(MVOID* a_pAEExpParamIn,
                            MVOID* a_pAEExpParamOut,
                            MUINT32* a_pOutLen);
  MINT32 CCTOPAEGetMeteringMode(MINT32* a_pAEMEteringMode, MUINT32* a_pOutLen);
  MINT32 CCTOPAEGetCurrentEV(MINT32* a_pAECurrentEV, MUINT32* a_pOutLen);
  MINT32 CCTOPAELockExpSetting();
  MINT32 CCTOPAEUnLockExpSetting();
  MINT32 CCTOSetCaptureParams(MVOID* a_pAEExpParam);
  MINT32 CCTOGetCaptureParams(MVOID* a_pAEExpParam);
  MRESULT GetAEResult(AE_RESULT_T** pAeResultOut, uint32_t mock_mode);
  // ----ae_mgr_ctrl.cpp----//
  MVOID clearBufferInfo(BUF_CLEAR_TYPE_T clear_type = CLEAR_ALL);
  MRESULT sendBufferInfo(MINTPTR info_type, MINTPTR info_ptr);
  MRESULT sendAECtrl(EAECtrl_T eAECtrl,
                     MINTPTR iArg1,
                     MINTPTR iArg2,
                     MINTPTR iArg3,
                     MINTPTR iArg4);
  MRESULT setAEParams(const ae_input_info& ae_param);
  MBOOL IsManualPlineEnable(LIB3A_AE_SCENE_T eAEScene,
                            MUINT32 u4AEISOSpeedMode,
                            MUINT32 u4AEISOSpeed,
                            MUINT64 u8AEShutter);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private function
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /* =============== ae_mgr.cpp =============== */
  MINT32 AEPropertyControl(AE_CONTROL_TIMING_T ae_control_timing);
  MINT32 resetAEData(AE_CONTROL_TIMING_T ae_control_timing);
  MUINT32 getsensorDevID(NSAeMgr::ESensorDev_T eSensorDev);
  MVOID getSettingByExt(MVOID* ae_ext_input, MVOID* ae_ext_output);
  MRESULT prepareCapParams(
      ae_exposure_setting_table* captureParamsTableFromAeMgrAdapt = NULL);
  MBOOL setAEMgrStateCPU(MUINT32 u4AEMgrStateCPU);
  MVOID getTableLog(MVOID* ae_exp_table,
                    MUINT32 exp_table_size,
                    MVOID* ae_calc_table,
                    MUINT32 calc_table_size,
                    char* tablelogbuffer,
                    int tablelogsize,
                    MUINT32 cat_enable = 0);
  MVOID getTableLog(const ae_exposure_setting_table* ae_exp_table,
                    MUINT32 exp_table_size,
                    const ae_calculation_setting_table* ae_calc_table,
                    MUINT32 calc_table_size,
                    char* tablelogbuffer,
                    int tablelogsize,
                    MUINT32 cat_enable = 0);

  /* doPvAE "Is" function */
  MBOOL IsAESync(MVOID* input = NULL);
  MBOOL IsManualAE(MVOID* input = NULL);

  /* =============== ae_mgr_pline.cpp =============== */
  MRESULT getAEPLineMappingID(LIB3A_AE_SCENE_T a_eAESceneID,
                              MINT32 i4SensorMode,
                              eAETableID* pAEPrePLineID,
                              eAETableID* pAECapPLineID);
  MRESULT searchPlineMaxISOShutter(const ae_pline_anchor_tbl* pCurrentPline,
                                   MUINT32& u4MaxISO, MUINT64& u8MaxShutter);
  MRESULT getSenstivityDeltaIndex(MUINT32 u4NextSenstivity);
  MRESULT getAETableMaxBV(const AE_PLINETABLE_T* a_aepara,
                          eAETableID id,
                          MINT32* i4MaxBV);
  MRESULT switchSensorModeMaxBVSensitivityDiff(MINT32 i4newSensorMode,
                                               MINT32 i4oldSensorMode,
                                               MINT32& i4SenstivityDeltaIdx,
                                               MINT32& i4BVDeltaIdx);
  MRESULT checkAEPline(ae_param_map_key& rAEMapKey,
                       ae_pline_anchor_tbl& rCurrentPlineTable,
                       ae_ext_exp_list_out& rShutterTbl,
                       MBOOL &bFirstLaunchCam,
                       MINT32 &i4EvIndex_x1000);
  MRESULT checkManualPline(MUINT32 u4SensorMode,
                           LIB3A_AE_SCENE_T eAEScene,
                           MUINT32 u4AEISOSpeedMode,
                           MUINT32 u4AEISOSpeed,
                           MUINT64 u8AEShutter,
                           ae_pline_anchor_tbl& rCurrentPlineTable);
  MRESULT prepareCheckPline(MBOOL bUpdateSetting);
  MRESULT setSceneMode(MUINT32 u4NewScene);
  MRESULT setAEISOSpeed(MUINT32 i4NewAEISOSpeed);
  MRESULT getAEManualPline(const ManualPlineParam& manualPlineParam,
                           ae_pline_anchor_tbl& CurrentPline);

  /* =============== ae_mgr_ctrl.cpp =============== */
  MRESULT updateAEManualSetting(AE_SENSOR_PARAM_T strSensorParams);
  MRESULT bBlackLevelLock(MBOOL bLockBlackLevel);
  MRESULT getSensorParams(AE_SENSOR_PARAM_T& a_rSensorInfo);

  /* Common AE set/get ctrl */
  MBOOL setSensorMode(MINT32 i4NewSensorMode, MUINT32 width, MUINT32 height);
  MRESULT SetAETargetMode(eAETargetMODE eAETargetMode,
                          MINT32 i4ValidExpNum = 0);
  MRESULT SetNextAETargetMode(eAETargetMODE eAETargetMode_next,
                              MINT32 i4ValidExpNum_next = 0);
  MRESULT setIsDummyRequest(MBOOL bIsDummyRequest);
  MRESULT setAEMode(MUINT32 u4NewAEmode, MBOOL isForce = MFALSE);
  MRESULT UpdateMappingKey(const MVOID* ae_mapping_key, MBOOL is_init = MFALSE);
  MRESULT setAEConvergenceSpeed(MINT32 i4NewConvergenceSpeed);
  MRESULT setAEPriorityParam(MBOOL bIsPriority, MINT64 i8Shutter, MINT32 i4ISO);
  MRESULT setFlickerFrequency(MUINT32 newFlickerFrequency);
  MRESULT SetSeamlessMode(MBOOL bIsSeamless);
  /* lock & EV */
  MRESULT setAELock(MBOOL bAELock, AE_LOCK_TYPE_T i4AELockType);
  MRESULT setAEEVCompIndex(MINT32 i4NewEVIndex, MFLOAT fStep);

  MRESULT setAEMinMaxFrameRate(MINT32 i4NewAEMinFps, MINT32 i4NewAEMaxFps);
  MRESULT setRequestNum(MUINT32 u4ReqNum);

  /* zoom & area */
  MRESULT setZoomInfo(MUINT32 u4XOffset,
                      MUINT32 u4YOffset,
                      MUINT32 u4Width,
                      MUINT32 u4Height,
                      MINT32 i4ZoomRatio);
  MRESULT setAEMeteringMode(MUINT32 u4NewAEMeteringMode);
  MRESULT setAEMeteringArea(AEMeteringArea_T const* sNewAEMeteringArea);
  MRESULT setFDenable(MBOOL bFDenable);
  MRESULT setFDInfo(const ae_algo_pf_face* pFaces,
                    MINT32 i4tgwidth, MINT32 i4tgheight,
                    MINT64 i8FaceDecTime);
  MRESULT setAEMeteringTable(MINT32 bEnable,
                             std::vector<MUINT8> const& sNewAEMeteringTable);
  MRESULT setAEClusiveRoi(MINT32 bEnable,
                          std::vector<int32_t> const& sNewAEClusiveRoi);

  /* awb relative */
  MRESULT setAWBGainInfo(awb_gain_for_algo const* sNewAWBGainInfo);

  /* skip AE Algo. calc. mechanism */
  MRESULT setAESkipCalcMechanism(AE_SKIP_CALC_TYPE eAE_SKIP_CALC_TYPE,
                                 MUINT8 u4SkipCount);
  MBOOL getAESkipCalcDecision(AE_SKIP_CALC_TYPE eAE_SKIP_CALC_TYPE);

  /* hdr relative */
  MRESULT setAEHDRMode(MUINT32 u4NewAEHDRMode);

  /* AE info & Setting */
  MRESULT getPreviewParams(AE_MODE_CFG_T& a_rPreviewInfo);
  MRESULT updatePreviewParams(
      ae_exposure_setting_table* previewParamsTableFromHAL);

  MRESULT getCaptureParams(AE_MODE_CFG_T& a_rCaptureInfo);
  MRESULT updateCaptureParams(AE_MODE_CFG_T& a_rCaptureInfo);
  // +++ for frame sync & sync AE
  MRESULT getSttStat(ae_sync_rt_stat& rt_stat_info, MUINT32 mag_num,
                     MUINT32 cur_idx);
  MRESULT clearSttStat(MUINT32 cur_idx);
  MRESULT getDualCamAEParams(DUALCAM_AE_PARAM_T& a_rDualCamAEParam);
  MRESULT updateDualCamAEParams(DUALCAM_AE_PARAM_T& a_rDualCamAEParam);
  // ---
  MRESULT getFastSwitchTransform(MVOID* rFastSwitchTransform,
                                 MVOID* ae_mapping_key,
                                 MVOID* sDevice_Info,
                                 dataForFST* ae_data_out);
  MINT32 getLVvalue(MBOOL isStrobeOn);
  MBOOL isLVChangeTooMuch();
  MRESULT getAE2AFInfo(AEMeterArea_T rAeWinSize, AE2AFInfo_T& rAEInfo);

  /* sensor relative */
  MRESULT getSensorDeviceInfo(ae_device_info_unit& a_rDeviceInfo);
  MRESULT setSensorInfo(MVOID* sDevice_Info,
                        MVOID* sensor_mode,
                        MVOID* bIsConfig);
  MRESULT getAESensorActiveCycle(MINT32* i4ActiveCycle);
  MRESULT updateSensorDelayInfo(MINT32* i4SutterDelay,
                                MINT32* i4SensorGainDelay,
                                MINT32* i4IspGainDelay);

  // AI-Shutter
  MRESULT setAiShutterEnable(MBOOL bEnAiShutter);

  /* remove ?? */
  MRESULT setAERotateDegree(MINT32 i4RotateDegree);

  /* =============== ae_mgr_flow.cpp =============== */

  /* Common AE algo control */
  MRESULT prepareAlgoInitInfo(AE_FLOW_ALGO_INIT* pInfo,
                              AE_ALGO_COMMON_GROUP* InitInfoGroup);
  MRESULT prepareExtExpInputInfo(AE_FLOW_ALGO_EXT_EXP_IN* pInfo,
                                 AE_ALGO_COMMON_GROUP* ExtInInfoGroup,
                                 MINT32 i4InputEv,
                                 MUINT32 u4MiniFPS);
  MRESULT prepareAlgoInitSettingInfo(AE_FLOW_ALGO_INIT* pInfo,
                                     AE_ALGO_COMMON_GROUP* InitInfoGroup);
  MRESULT prepareExtMshotInputInfo(ae_algo_main_out_exp* CapSetting,
                                   AE_FLOW_ALGO_EXT_MSHOT_IN* pInfo,
                                   AE_ALGO_COMMON_GROUP* ExtInInfoGroup);
  MRESULT prepareAlgoFrameInfo(AE_FLOW_ALGO_PER_FRAME* pInfo,
                               AE_ALGO_COMMON_GROUP* PerframeInfoGroup);
  MRESULT prepareAlgoOnchInfo(AE_FLOW_ALGO_RUN_TIME* pInfo,
                              AE_ALGO_COMMON_GROUP* RunTimeInfoGroup);
  MRESULT copyAEInfo2Mgr(AE_ALGO_INFO* ae_info);
  MRESULT copyAlgoAEExptableInfo(ae_exp_setting_tbl* ae_algo_setting,
                                 const ae_exposure_setting_table* ae_flow_tbl);
  MRESULT getAlgoDebugInfo();
  MUINT32 getAECycleCnt();
  MRESULT getAEState();
  MUINT32 getAEAlgoState();
  MRESULT SetAlgoPlatform();
  template <typename T>
  MVOID FillInMappingKey(T& DstKey, ae_param_map_key& rAEMapKey) {
  DstKey.db_sensor = rAEMapKey.db_sensor;
  DstKey.db_app = rAEMapKey.db_app;
  DstKey.db_flash = rAEMapKey.db_flash;
  DstKey.db_project = rAEMapKey.db_project;
  DstKey.db_feature = rAEMapKey.db_feature;
  DstKey.db_sensor_feature = rAEMapKey.db_sensor_feature;
  DstKey.db_custom_feature = rAEMapKey.db_custom_feature;
  DstKey.db_custom = rAEMapKey.db_custom;
  DstKey.db_sensor_mode = rAEMapKey.db_sensor_mode;
  DstKey.db_fps = rAEMapKey.db_fps;
  DstKey.db_camera_module  = rAEMapKey.db_camera_module;
  }
  /* On device tuning */
  MRESULT readbackAEOUT(AE_FLOW_ALGO_PER_FRAME* pPerInfo,
  AE_FLOW_ALGO_RUN_TIME* pRunInfo);

  /* CPU AE algo control */
  MRESULT prepareCPUInitInfo(AE_FLOW_CPU_INIT_INFO_T* pInfo,
                             AE_FLOW_CPU_INIT_GROUP_T* pGroup);
  MRESULT prepareCPUInitSettingInfo(AE_FLOW_CPU_INIT_SET_INFO_T* pInfo,
                                    AE_FLOW_CPU_INIT_SET_GROUP_T* pGroup);
  MRESULT prepareCPUStartInfo(AE_FLOW_CPU_START_INFO_T* pInfo,
                              AE_FLOW_CPU_START_GROUP_T* pGroup);
  MRESULT initializeCPUAE();  // CPU control interface of ae_mgr
  MRESULT getInitSettingCPUAE(ae_algo_main_out_exp* pOut);
  MRESULT startCPUAE();
  MRESULT prepareCPUCalculateInfo(AE_FLOW_CPU_CALCULATE_INFO_T* pInfo,
                                  AE_FLOW_CPU_CALCULATE_GROUP_T* pGroup);
  /* pipe flow control */
  MRESULT doPipeInit();
  MRESULT doPipeCal(AE_FLOW_CPU_CALCULATE_INFO_T* pInfo);
  MINT32 NeedHQC();

  // CPU control interface of ae_mgr
  MRESULT calculateCPUAE(MBOOL bUpdateSetting = MTRUE);

  /* CPU AE stat control */
  MRESULT gethistcfg();
  MRESULT getAAIcfg();
  MRESULT setAlgoDbgData();
  MRESULT getAlgoDbgData(MBOOL IsInit = MFALSE);

  // AI-Shutter calc
  MRESULT initializeAiShutter();
  MRESULT updateAISMEInfo(strAiShutterMeInfo &sAiShutterMeInfo);
  MRESULT updateAiShutterCalcInfo();
  MRESULT calcAiShutter(ae_exp_setting& rExpoSettingIn,
                        strAiShutterCalOut* pAiShutterCalOut);
  MRESULT getAiShutterExpoSetting(ae_exp_setting& rExpoSettingIn,
                                  ae_exp_setting* pExpoSettingOut,
                                  MBOOL isSmooth = MFALSE);
  MBOOL dumpInfo(char* fileName, char* folderName,
                    strAiShutterMeBuf& rLastBuf);
  MRESULT dumpAiShutterMeBuf(strAiShutterMeInfo& rLastRet);
  MRESULT dumpAiShutterAisaBuf(strAiShutterAisaInfo& rLastRet);
  MRESULT dumpAiShutterFDInfo(strAiShutterFdInfo& rLastRet);
  MRESULT dumpAiShutterOTInfo(strAiShutterOtInfo& rLastRet);
  MRESULT dumpAiShutterAaaInfo(strAiShutterComInfo& rLastAaaRet,
                                 uint32_t mag_num, uint64_t time_stamp);
  MBOOL dumpHwBufAAO(char* fileName, char* folderName,
                     AE_STAT_RAW_DATA& rLastBuf,
                     uint32_t width, uint32_t height);
  MBOOL dumpHwBufAAHO(char* fileName, char* folderName,
                      AE_STAT_RAW_DATA& rLastBuf);

  /* Verification control */
  MRESULT checkADBCmdCtrl();
  MRESULT verifyPerframeCtrl();
  MRESULT checkADBAlgoCfg(ae_algo_pf_dbg* pInfo);

  /* =============== ae_mgr_setting.cpp =============== */
  MRESULT UpdateSensorISPParams(ae_algo_main_out_exp& rAERealSetting,
                                MBOOL bNeedResetIndex = MFALSE,
                                MBOOL bIsofflinesync = MFALSE);
  MRESULT updateAEInfo2ISP(ae_algo_main_out_exp& rSettingBeforeConv,
                           ae_algo_main_out_exp& rSettingAfterConv,
                           MBOOL bIsofflinesync = MFALSE);
  MRESULT FillinAETable(ae_exposure_setting_table* ae_exp_table,
                        ae_calculation_setting_table* ae_calc_table,
                        ae_algo_main_out_exp& pAERealSetting,
                        ae_device_info_unit& rAeHwCfgCurrent,
                        MINT32 i4FineIntegLine,
                        MUINT32 u4LineTime,
                        MUINT32 u4BinSumRatio);
  MRESULT getBinSumTransSetting(ae_device_info_unit& rAeHwCfgCurrent,
                                ae_algo_main_out_exp* pAERealSetting);
  MUINT32 transBinSumAlignGainList(MUINT32 u4AfeGain, MUINT32 u4IspGain);
  /* dynamic high framerate */
  MRESULT setDynamicHFPS();
  MINT64 getFrameDuration(MUINT64 u8ExposureTime);
  /* AE string for Real Time Viewer */
  MRESULT updateRTVString(ae_output_isp_info_t& rAEISPInfo);
  // Get and dump device info
  MINT32 DumpDeviceInfoSetting(ae_device_info_unit* rDevicesInfo,
                               ae_device_gain_tbl* rGainTbl);
  // AIHDR
  MRESULT ModifyCaptureTablebyHint(ae_algo_main_out_exp* CapSetting,
                                   bool UpdateFromHAL = MFALSE);
  MBOOL updateVHDRReconfgInfo();
  MRESULT set_ae_tag(AE_DEBUG_INFO_T* exif_info, uint32_t tag, uint32_t val);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /* instance */
  IAeFlow* m_pIAeFlowCPU;
  NS3A::IAiShutterCalc* m_pIAiShutterCalc;

  /* device info */
  NSAeMgr::ESensorDev_T m_eSensorDev;
  MINT32 m_i4SensorIdx;
  MINT32 m_i4SensorID;

  /* ADB cmd */
  // log & dump relative
  MINT32 m_i4AELogLevel;
  MUINT32 m_3ALogEnable;
  MINT32 m_i4DgbLogI;
  MINT32 m_i4DgbLogE;
  MBOOL m_bAAODumpEnable;
  MUINT8 m_u1AAIDebugEnable;
  // test relative
  MBOOL m_bAdbAEPreviewUpdate;
  MBOOL m_bAdbAECaptureUpdate;
  MBOOL m_bAdbAELock;
  MBOOL m_bAutoTestEnable;
  MBOOL m_bExpEffectCheckEnable;
  MUINT32 m_u4AdbISOspeed;
  ae_algo_main_out_exp m_rADBAESetting;  // AE ADB setting
  MUINT32 m_u4IndexTestCnt;
  MUINT32 m_u4VerifyCase;
  ae_algo_main_out_exp m_rBaseAESetting;  // base AE algo setting

  /*  perframe ctrl data */

  // seldom usage ?
  MBOOL m_bLockBlackLevel;
  MINT32 m_i4ConvergenceSpeed;

  // external module (flash) set converge to AE Mgr
  MBOOL m_bExtSetConverge;
  // is dummy request
  MBOOL m_bIsDummyRequest;

  // mode relative
  MUINT32 m_eSensorMode;
  LIB3A_AE_MODE_T m_eAEMode;
  LIB3A_AECAM_MODE_T m_eAECamMode;
  LIB3A_AE_METERING_MODE_T m_eAEMeterMode;
  LIB3A_AE_SCENE_T m_eAEScene;  // change AE Pline
  MUINT32 m_u4AEISOSpeedMode;   // change AE Pline
  MUINT32 m_u4AEISOSpeed;       // change AE Pline
  MUINT64 m_u8AEShutter;
  MUINT32 m_u4FlickerFrequency;
  eAETargetMODE m_eAETargetMode;
  MUINT32 m_u4IsAFSearching;
  MUINT32 m_u4AfEvDiff_x1000;
  awb_gain_for_algo m_strAWBGainInfo;
  MINT32 m_i4AWBcct;
  MINT32 m_i4CCM[9];
  MINT32 m_i4SubsampleSync;
  MBOOL m_bIsAOVModeEnable;
  // req
  MUINT32 m_u4RequestNum;

  /* flicker relative */
  MINT32 m_i4Flicker50HzScore;
  MINT32 m_i4Flicker60HzScore;
  MINT32 m_i4FlickerScoreActive;

  // lock & evcomp
  MBOOL m_bAELock;
  MBOOL m_bAPAELock;
  MINT32 m_eAdbEVcompEnable;
  MINT32 m_eAPEVcomp;
  MINT32 m_eAlgoEVcomp;
  MFLOAT m_fEVCompStep;
  MINT32 m_i4EVCompIndex;

  /* window relative */
  AEZOOM_WINDOW_T m_eZoomWinInfo;
  AEMeteringArea_T m_eAEMeterArea;
  ae_algo_pf_face m_eAEFDArea;
  MINT32 m_i4AE_custom_metering_table_mode;
  MINT32* m_ae_custom_metering_table_array;
  MINT32 m_i4AE_clusive_roi_mode;
  MINT32 m_i4ZoomRatio;
  MBOOL m_bAFTouchROISet;
  MBOOL m_bFDenable;
  // AeMgr TG size
  MINT32 m_i4TgWidth;
  MINT32 m_i4TgHeight;
  MINT32 m_i4RotateDegree;
  MBOOL m_u1AAIEnable;
  std::array<uint8_t, MTK_CAM_UAPI_ROI_MAP_BLK_NUM> m_eAERoiMap;

  // min/max fps
  MINT32 m_i4AEMaxFps;
  MINT32 m_i4AEMinFps;

  /* sensor info */
  MUINT32 m_u4LineTime;
  ae_device_info_unit m_rAeHwCfgCurrent;
  Device_infoII m_rHwCfgCurrent;
  ae_device_gain_tbl m_rGainTbl;
  MUINT32 m_u4BinSumRatio;         // sensor binning sum ratio
  MUINT32 m_u4MaximumBinSumRatio;  // max sensor binning sum ratio among all
  MINT32 m_i4FineIntegLine;

  /* init data */
  AE_RESULT_T m_sAeFinalResult;

  /* doPvAE input */
  // stt buf
  // stt_output_ctrl *m_pStt_output;
  // AAO buf info
  const MVOID* m_pAAOStatBuf;
  MUINT32 m_u4AAOWidth;
  MUINT32 m_u4AAOHeight;
  // AAHO buf info
  const MVOID* m_pAAHOStatBuf1;
  const MVOID* m_pAAHOStatBuf2;
  const MVOID* m_pAAHOStatBuf3;
  typedef struct {
    MINT32 i4ActiveAEItem;
    MUINT8 u1AeMode;
    MUINT32 u4FlashState;
  } ORIGINAL_DOPVAE_INPUT_T;

  template <typename T>
  struct buffer_info {
    std::shared_ptr<const std::vector<uint8_t>> sp_vec;
    void set(std::shared_ptr<const std::vector<uint8_t>> in) {
      sp_vec = in;
    }
    void clear() {
      sp_vec = NULL;
    }
    const T* data() {
      return (sp_vec == NULL) ? NULL :
        reinterpret_cast<const T*>(sp_vec->data());
    }
  };

  typedef struct {
    uint32_t last_stt_mag;
    uint64_t last_stt_fid;
    buffer_info<stt_output_info> stt[MAX_STT];
    buffer_info<ai3a_output_info> last_ai3a;
    std::map<int32_t, buffer_info<stt_output_info>> sync_fov_stt;
  } BUF_INFO;

  BUF_INFO m_rBUF_INFO;

  // ===============
  /* Update AE info to framework */
  // AEResultConfig_T m_sAEResultConfig;
  AE_PERFRAME_INFO_T m_AEPerFrameInfo;
  ae_pre_config_info m_AEPreConfigInfo;
  /* AE output */
  AE_CONTROL_STATE_T m_eAEState;
  MBOOL m_bAEStable;
  MINT32 m_bIsAESoftStable;
  MUINT32 m_u4CWVY;      // central weighting value
  MUINT32 m_u4CWRY;      // central weighting recommend
  MUINT32 m_u4CWSY;      // central weighting stable
  MUINT32 m_u4RealAvgY;  // real avgY without evc normalization
  MUINT32 m_u4RealAvgYFull;  // real avgY without evc normalization & zoom
  MBOOL m_bRealISOSpeed;
  MBOOL m_bIsRestoreFrame;
  /* skip AE Algo. calc. mechanism */
  AE_SKIP_CALC_MECHANISM m_rAESkipCalcMechanism;

  /* NVRAM */
  ae_param_map_key m_rAEMapKey;

  // AeMgr p-line
  MBOOL m_bFPSChange;
  MUINT32 m_u4PlineMappingChangeFor;
  MUINT32 m_u4PlineMappingChangeBy;
  MBOOL m_bDeviceInfoChange;
  MBOOL m_bRequestMetaChange;
  MBOOL m_bValidExpNumChange;
  MUINT32 m_u4GainTable[2 * 1024 + 1];
  AE_PLINETABLE_T* m_pAEPlineTable;
  AE_PLINEMAPPINGTABLE_T* m_pAEMapPlineTable;
  // strAETable* m_pPreviewTableCurrent;
  // strAETable* m_pPreviewTableNew;
  // strAETable* m_pCaptureTable;
  // strAETable* m_pStrobeTable;
  // finer EV index & p-line
  MUINT32 m_u4FinerEVIdxBase;
  MBOOL m_bFirstLaunchCam;  // to reset pline index by NVRAM param
  MBOOL m_isPlineUpdated;  // currently for ae sync
  MBOOL m_bUsingManualSetting;  // for professional mode
  MINT32 m_i4PreviewMaxBV;
  MINT32 m_i4VideoMaxBV;
  MINT32 m_i4Video1MaxBV;
  MINT32 m_i4Video2MaxBV;
  MINT32 m_i4ZSDMaxBV;
  MINT32 m_i4DeltaBVIdx;
  MINT32 m_i4DeltaSensitivityIdx;
  ae_pline_anchor_tbl m_rCurrentPlineTable;

  // EV or BV
  MINT32 m_i4BVvalue;
  MINT32 m_i4BVvalue_x1000;
  MINT32 m_i4DeltaBV;
  MINT32 m_i4BVvalueWOStrobe;
  MINT32 m_i4EvIndex_x1000;
  MINT32 m_i4EvIndexReal_x1000;  // for non-equal capture param
  MINT32 m_i4EvIndexOneShot_x1000;  // for one shot capture param

  /* HDR relative */
  MUINT32 m_u4AEHDRMode;
  // HDR ratio
  MUINT32 m_u4CurVHDRratio;

  /* Slow Motion Buffer mode */
  MBOOL m_bEnSWBuffMode;
  MINT32 m_i4SMSubSamples;

  /*SW subsample mode */
  MINT32 m_i4SWSubSampleMode;

  /* shutter ISO priority */
  MBOOL m_bShutterISOPriorityMode;
  MUINT64 m_u8MaxShutter;
  MUINT32 m_u4MaxISO;

  /* super night shot */
  MBOOL m_bSuperNightShotMode;
  AE_Cust_Param2_T m_AeCustParam;

  /* AE flow control */
  MBOOL m_u4UpdateAEInfoFrom;
  MBOOL m_bAEOutputValid;
  MBOOL m_bEnableAE;
  MBOOL m_bInitAE;
  MBOOL m_bInitAEAlgo;
  MBOOL m_bSkipCalAE;
  MBOOL m_bFDSkipCalAE;
  MBOOL m_bIsAESync;
  MBOOL m_bIsAESkip;
  MBOOL m_bIsManualAE;
  MBOOL m_bIsIRStatusChange;
  MBOOL m_bIsConvergenceSpeedChange;
  MBOOL m_bIsAEMeteringTableChange;
  E_AE_ALGO_TYPE_T m_eAlgoType;
  AE_FLOW_STATE_T m_eAEFlowState;
  MUINT32 m_eAEFlowOption;
  MUINT32 m_u4AEMgrStateCPU;  // updated by doXXAE
  MBOOL m_bIsPlatformSet;
  MBOOL m_bEnableTestPatternMode;
  char current_doAE_type[12];
  char current_capture_feature[20];

  /* GROUP_T */
  AE_FLOW_PIPE_INIT_GROUP_T m_rPipeInitGroup;
  AE_FLOW_PIPE_CALCULATE_GROUP_T m_rPipeCalGroup;
  AE_FLOW_CPU_EXT_GROUP_T m_rAEExtGroup;
  AE_FLOW_CPU_EXT_CFG_GROUP_T m_rAEExtCfgGroup;
  AE_FLOW_CPU_EXT_PARA_GROUP_T m_rAEExtAAIGroup;
  AE_FLOW_CPU_EXT_PARA_GROUP_T m_rAEExtInitGroup;
  AE_FLOW_CPU_EXT_MSHOT_GROUP_T m_rAEExtMshotGroup;
  AE_FLOW_CPU_RESULT_GROUP_T m_rResultGroup;
  AE_FLOW_CPU_INIT_GROUP_T m_rCPUInitGroup;
  AE_FLOW_CPU_INIT_SET_GROUP_T m_rCPUInitSetGroup;
  AE_FLOW_CPU_START_GROUP_T m_rCPUStartGroup;
  AE_FLOW_CPU_CALCULATE_GROUP_T m_rCPUCalGroup;
  AE_FLOW_ALGO_DBG_GROUP_T m_rAECtrlDbgGroup;

  /* AE sync relative */
  MINT32 m_i4Sync2AMode;
  MINT32 m_i4MasterCamIdx;
  std::mutex m_sync_update_stt;

  /* delay frame */
  MINT32 m_i4MaxDelayFrames;              // Max Delay Frame = 2 or 3
  // +++++ AE setting index mapping
  MINT32 m_i4ShutterDelayFrames;
  MINT32 m_i4SensorGainDelayFrames;
  MINT32 m_i4IspGainDelayFrames;
  // -----

  // for AE stat control
  MBOOL m_bIsAEStatReady;  // is AE Stat get

  // for CPU AE Stat control
  ae_ext_aaho_cfg_v7_0_out m_rAEStatHistCfg;  // histogram window config

  /* new AE algo output & setting */
  AE_ALGO_INFO m_rAEInfo;  // preview/capture AE info
  // ae_info_v2       m_rAEInfoV2;         // AE info v2
  ae_algo_main_out_exp m_rAESettingPreview;   // AE preview setting
  ae_algo_main_out_exp m_rAESettingCapture;   // AE capture setting
  ae_algo_main_out_exp m_rAESettingMShot;     // AE mshot setting
  ae_algo_main_out_exp m_rAESettingManual;    // AE manual setting
  ae_algo_main_out_exp* m_pAESettingCurrent;  // AE current setting
  /* dual cam usage, frame sync & AE sync */
  AE_FLOW_ALGO_MAIN_OUT m_rCPUCalOutput;
  AE_RESET_INDEX_SETTING m_rAEResetIndexSetting;
  AE_RESET_INDEX_SETTING m_rAEFlashBackupSetting;

  /* pipe output */
  ae_pipe_pf_cust m_rPipeCust;
  ae_pipe_main_out_info m_rPipeOutput;

  /* manual AE Setting */
  AE_SENSOR_PARAM_T m_rSensorCurrentInfo;
  // dummy shutter time
  MUINT64 m_u8DummyExposureNs;
  MUINT64 m_u8DummyExposureLine;

  /* CCT */
  MBOOL m_bCCTEnable;
  MBOOL m_bLockExposureSetting;
  MBOOL bApplyAEPlineTableByCCT;

  /* for Real Time Viewer */
  MINT32 m_i4DgbRtvEnable;
  MINT32 m_i4AISDgbRtvEn;
#define RTVMAXCOUNT 8
  MINT32 m_rtvId[RTVMAXCOUNT];
#define PROPERTY_STRING_LENGTH 92

  /* Gyro */
  MINT32 m_i4GyroInfo[3];
  MINT32 m_i4AcceInfo[3];
  MINT32 m_i4LightInfo;

  /* mstream */
  MINT32 m_i4MStreamHDRMode;
  std::vector<int32_t> m_i4ExposureMode;

  /* stagger */
  MUINT32 m_u4FullRatio;
  MINT32 m_i4ValidExpNum;
  MUINT32 m_u4ExpOffset_us;
  MUINT32 m_u4MaxMETime_us;
  MUINT32 m_u4MaxSETime_us;
  MUINT32 m_u4ReadoutTime_ns;
  MUINT32 m_u4vHDRFlickerMode;
  AE_STAGGER_TYPE m_eAEStaggerType;
  eAETargetMODE m_eAETargetMode_next;
  MINT32 m_i4ValidExpNum_next;
  MBOOL m_bPrevIsSeamless;
  MBOOL m_bNextAETargetModeChange;
  // ---

  /* AI-Shutter */
  MBOOL m_bEnAiShutter, m_bAdbEnAiShutter;
  MUINT64 m_u8FrameDurationPrevious;
  MBOOL m_bAiShutterMeDump;
  MUINT64 m_u8AiShutterUniKey, m_u8AiShutterDumpCnt;
  MBOOL m_bSkipAiShutterCalc;
  strAiShutterFdInfo m_sAiShutterFdInfo;
  strAiShutterOtInfo m_sAiShutterOtInfo;
  strAiShutterCalOut m_sAiShutterCalOut;
  MUINT32 m_u4AiShutterFlickerMode;
  MBOOL m_bFlickerEnabled;
  ae_ext_exp_list_out m_rShutterTbl;
  AiShutter_db_group m_sAIShutterDB;
  MUINT8 m_u1EnAisZsl;
  strAiShutterGyroInfo m_sAiShutterGyroInfo;
  strAiShutterMeInfo m_sAiShutterMeInfo;
  strAiShutterComInfo m_sAiShutterComInfo;

  /* AIHDR */
  strAHDRInfoIn m_strAHDRInfoIn;

  /* Iris/IR related */
  MUINT32 m_u4IrisState;
  MUINT32 m_u4IrisCurrentPos;
  ISP_COLOR_MODE_T m_rIRIspMode;

  // debug info (exif, data)
  ae_algo_exif_v7_0 m_rAEDebugInfo;
  MUINT32 m_u4AlgoDbgIdx;
  std::byte* m_pAlgoDebugData[ALGO_DBG_SUPPORT];
  MINT32 m_i4AlgoDebugSize;
  MINT32 m_i4AEDumpSize;
  // AE_DEBUG_INFO_T m_rAEDebugInfo;
  // AE_DEBUG_DATA_T m_rAEDebugData;

  // DB related
  const char* m_pCustomDBPath;

  /* SAT */
  MBOOL m_bInvalidDisplay;
  /* NDD and On device tuning */
  AE_NDD_ODT_INFO m_strNDD_ODT_INFO;
};

//  //  namespace NS3Av3

#endif  // AAA_COMMON_AE_MGR_AE_MGR_H_
