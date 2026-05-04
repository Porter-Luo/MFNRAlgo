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

#ifndef AAA_AWB_MGR_ISP_70_AWB_MGR_H_
#define AAA_AWB_MGR_ISP_70_AWB_MGR_H_

#include <awb_custom_types.h>
#include <awb_error_code.h>
#include <awb_feature.h>
#include <awb_param.h>
#include <camera_custom_awb_nvram.h>
#include <dbg_awb_param.h>

#include <awb_mgr_if.h>
#include <awb_algo_if.h>
#include <aiga_if.h>

// ++ AWB Sync
#include <awbsync_param_if.h>
#include <awbsync_standby_sync_ctrl.h>
#include <camera_custom_awb_sync_nvram.h>
#include <awbsync_algo_if.h>
// ++ AWB Sync end

#if CAM3_FAKE_SENSOR_DRV
#include "fake_sensor_drv/IStatisticPipe.h"
#endif

#include <semaphore.h> /* Semaphore */

// V4L2
#include <awb_custom.h>

// ae, HDR Target mode
#include <mtkcam-interfaces/aaa/ae/ae_param.h>

// vector
#include <vector>
#include <memory>

#define AIOUTPUT_BUF_NUM 3

// AWB statistics info
typedef struct {
  MINT32 i4NumX;     // AWB window number (Horizontal)
  MINT32 i4NumY;     // AWB window number (Vertical)
  MINT32 i4SizeX;    // AWB window size (Horizontal)
  MINT32 i4SizeY;    // AWB window size (Vertical)
  MINT32 i4PitchX;   // AWB window pitch (Horizontal)
  MINT32 i4PitchY;   // AWB window pitch (Vertical)
  MINT32 i4OriginX;  // AWB window origin (Horizontal)
  MINT32 i4OriginY;  // AWB window origin (Vertical)
  //--------------------------------------------------------------------------
  MBOOL bNeedCrop;            // if need crop
  MINT32 i4CropOffsetX;       // crop offset x
  MINT32 i4CropOffsetY;       // crop offset y
  MINT32 i4CropRegionWidth;   // crop region width
  MINT32 i4CropRegionHeight;  // crop region height
} AWB_WINDOW_CONFIG_T;

// DB key
typedef struct {
  int32_t db_sensor_id;
  int32_t db_action;
  int32_t db_project;
  int32_t db_sensor_mode;
  int32_t db_custom_00;
  int32_t db_app;
  int32_t db_flash;
  int32_t db_feature;
  int32_t db_force_refresh;
  int32_t db_camera_module;
  int32_t db_sensor_feature;
  int32_t db_custom_feature;
  int32_t db_custom_feature2;
  int32_t db_yuvsize;
  int32_t db_fps;
} AWB_DB_KEY_T;

// Color sensor info
typedef struct {
  int32_t scene_lv;
  float cct;
  float r;
  float g;
  float b;
  float clear;
  float wideband;
  float ir_ratio;
  float x;
  float y;
  float lux;
  float duv;
  bool update;
  float ir_scaled;
  int32_t direction;
} AWB_CS_INFO_FIT_T;

typedef struct {
  int32_t manual;
  int32_t enable;
} AIAWB_MANUAL_CTRL_T;

typedef struct {
  int32_t exp_mode;
  int32_t shutter;
  int32_t iso;
  const aaa_stat_raw_data* hls_raw_stat;
} STAT_EXP_INFO_T;

typedef struct {
  void* ga_buf;
  int32_t ga_enable;
  int32_t runtime_enable;
  int32_t runtime_count;
  int32_t runtime_iso_thr;
  int32_t runtime_cnt_thr;
  int32_t cap_fps;
  int32_t pv_fps;
  int32_t queue_len;
  int32_t cache_status;
  int32_t cache_enable;
  int32_t cache_hit;
  int32_t skipframe;
  int32_t skipframe_ref;
  int32_t ga_bufsize;
  int32_t aao_magic_num;
  aiga_output_t* aiga_init_out;
} GAAWB_INFO_T;

typedef enum {
  AISA = 0,
  AIGA,
  AIFS,
  AIAWB_TYPE_MAX,
} AIAWB_TYPE;

typedef enum {
  E_RTV_AWB_SCENE_LV = 100,
  E_RTV_AWB_RELIABLE_MODE,
  E_RTV_AWB_GAIN_R,
  E_RTV_AWB_GAIN_G,
  E_RTV_AWB_GAIN_B,
  E_RTV_AWB_CCT,
  E_RTV_AWB_NOPREF_GAIN_R,
  E_RTV_AWB_NOPREF_GAIN_G,
  E_RTV_AWB_NOPREF_GAIN_B,
  E_RTV_AWB_P_STB = 109,
  E_RTV_AWB_P_T,
  E_RTV_AWB_P_WF,
  E_RTV_AWB_P_F,
  E_RTV_AWB_P_CWF,
  E_RTV_AWB_P_D,
  E_RTV_AWB_P_S,
  E_RTV_AWB_P_DF,
  E_RTV_AWB_DAY_LOCUS_OFFSET_T = 117,
  E_RTV_AWB_NEW_OFFSET_T,
  E_RTV_AWB_DAY_LOCUS_OFFSET_WF,
  E_RTV_AWB_NEW_OFFSET_WF,
  E_RTV_AWB_DAY_LOCUS_OFFSET_S,
  E_RTV_AWB_NEW_OFFSET_S,
  E_RTV_AWB_EXTRACOLOR0_WT = 123,
  E_RTV_AWB_EXTRACOLOR1_WT,
  E_RTV_AWB_EXTRACOLOR2_WT,
  E_RTV_AWB_EXTRACOLOR3_WT,
  E_RTV_AWB_EXTRACOLOR4_WT,
  E_RTV_AWB_EXTRACOLOR5_WT,
  E_RTV_AWB_EXTRACOLOR6_WT,
  E_RTV_AWB_EXTRACOLOR7_WT,
  E_RTV_AWB_EXTRACOLOR8_WT,
  E_RTV_AWB_EXTRACOLOR9_WT,
  E_RTV_AWB_EXTRACOLOR10_WT,
  E_RTV_AWB_EXTRACOLOR11_WT,
  E_RTV_AWB_EXTRACOLOR12_WT,
  E_RTV_AWB_EXTRACOLOR13_WT,
  E_RTV_AWB_EXTRACOLOR14_WT,
  E_RTV_AWB_EXTRACOLOR15_WT,
  E_RTV_AWB_SKYDETECT_WT,
  E_RTV_AWB_SKYDETECT_LUTIDX,
  E_RTV_AWB_FACE_DETECT = 141,
  E_RTV_AWB_FACEPREF_EXECUTE,
  E_RTV_AWB_FACEAST_ENABLE,
  E_RTV_AWB_FACE_WT_AVG_R,
  E_RTV_AWB_FACE_WT_AVG_G,
  E_RTV_AWB_FACE_WT_AVG_B,
  E_RTV_AWB_FACEAST_SIZE_RATIO,
  E_RTV_AWB_FACEAST_FC_RATIO,
  E_RTV_AWB_FACEPREF_GAIN_RATIO_REST,
  E_RTV_AWB_FACEAST_GAINPROB_SUM,
  E_RTV_AWB_FACEPREF_PROB = 151,
  E_RTV_AWB_FACEPREF_GRATIO_RG,
  E_RTV_AWB_FACEPREF_GRATIO_BG,
  E_RTV_AWB_FACEPREF_DGAIN_R,
  E_RTV_AWB_FACEPREF_DGAIN_G,
  E_RTV_AWB_FACEPREF_DGAIN_B,
  E_RTV_AWB_FACEAST_SHIFT,
  E_RTV_AWB_INDEX_MAX = 158
} RTV_AWB_INDEX;

class AwbMgr {
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  AwbMgr(AwbMgr const&);
  AwbMgr& operator=(AwbMgr const&);

 public:
  explicit AwbMgr(MINT32 const i4SensorIndex);
  ~AwbMgr();

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static AwbMgr* GetInstance(MINT32 i4SensorIdx);
  MBOOL Init(const awb_init_info_t& awb_init_info);
  MBOOL Uninit(const awb_uninit_info_t& awb_uninit_info);
  MBOOL Start(const awb_start_info_t& awb_start_info);
  MBOOL Stop(const awb_stop_info_t& awb_stop_info);
  MBOOL PrepareConfigInfo(const awb_config_info_t& awb_config_info,
                          awb_pre_config_info_t* awb_pre_config_info);
  MBOOL Config(const awb_config_info_t& awb_config_info);
  MBOOL PostConfig(const awb_input_info_t& awb_input_info);
  MBOOL SetParam(const awb_input_info_t& awb_input_info);
  MBOOL DoCalculation(const awb_calc_info_t& awb_calc_info);
  MBOOL DoPostCalculation(const awb_post_calc_info_t& awb_post_calc_info);
  MBOOL GetResult(std::vector<uint8_t>* const awb_output_info);
  MBOOL AWBCtrl(EAWBctrl_enum cmd, void* p_in, void* p_out);
  MBOOL GetOTPdata(awb_camcal_data_t camcal_data);
  // Custom AWB
  MBOOL SetCustomParam(void* param);
  MBOOL SetCustomExtendParam(void* param);
  MBOOL SetCustomFlashCalcParam(void* param);
  MBOOL DoCustomResume(void* param);
  MBOOL GetSKipFlashCalc(bool* param);

  inline MBOOL isAWBEnable() { return m_bEnableAWB; }

  MBOOL setAWBMode(MINT32 i4NewAWBMode);
  MINT32 getAWBMode() const;
  MBOOL setStrobeMode(MINT32 i4NewStrobeMode);
  MBOOL setAWBLock(MBOOL bAWBLock);
  MBOOL enableAWB();
  MBOOL disableAWB();
  MBOOL setAWBStatCropRegion(MINT32 i4SensorMode,
                             MINT32 i4CropOffsetX,
                             MINT32 i4CropOffsetY,
                             MINT32 i4CropRegionWidth,
                             MINT32 i4CropRegionHeight);
  MBOOL doPvAWB(MINT32 i4FrameCount,
                MBOOL bAEStable,
                MINT32 i4SceneLV,
                MVOID* pAWBStatBuf,
                MUINT32 u4ExposureTime,
                MBOOL bApplyToHW);
  MBOOL doAFAWB(MVOID* pAWBStatBuf, MINT32 i4SceneLV, MBOOL bApplyToHW);
  MBOOL doPreCapAWB(MINT32 i4SceneLV, MVOID* pAWBStatBuf, MBOOL bApplyToHW);
  MBOOL doCapAWB(MINT32 i4SceneLV, MVOID* pAWBStatBuf, MBOOL bApplyToHW);
  MBOOL doCapFlashAWBDisplay(MBOOL bApplyToHW);
  // ++ AWB Sync
  MBOOL applyAWB(AWB_SYNC_OUTPUT_N3D_IF_T& rAWBSyncOutput);
  // ++ AWB Sync end
  MBOOL getDebugInfo(AWB_DEBUG_INFO_T& rAWBDebugInfo,
                     AWB_DEBUG_DATA_T& rAWBDebugData);
  // MINT32 getAWBCCT();
  MBOOL getASDInfo(awb_asd_info_t& a_rAWBASDInfo);
  // ++ AWB Sync
  MBOOL getAWBOutput(awb_output_sync_t& a_rAWBOutput);
  // ++ AWB Sync end
  MBOOL getAWBGain(AWB_GAIN_T& rAwbGain, MINT32& i4ScaleUnit) const;
  MRESULT getAWBParentStat(awb_parent_blk_stat_t* a_rAWBParentState,
                           MINT32* a_ParentBlkNumX,
                           MINT32* a_ParentBlkNumY);
  MRESULT setNVRAMIndex(MUINT32 a_eNVRAMIndex);
  MBOOL setAEPreGain2(AWB_GAIN_T& rPreGain2);
  MBOOL setIspAwbInfo(MINT32 const i4SensorDev, AWB_INFO_T& rAWBInfo);
  // Face detection
  MRESULT setFDenable(MBOOL bFDenable);
  MRESULT setFDInfo(MVOID* a_sFaces, MINT32 i4tgwidth, MINT32 i4tgheight);
  MRESULT setZoomWinInfo(MUINT32 u4XOffset,
                         MUINT32 u4YOffset,
                         MUINT32 u4Width,
                         MUINT32 u4Height);
  MRESULT getFocusArea(std::vector<MINT32>& vecOut,
                       MINT32 i4tgwidth,
                       MINT32 i4tgheight);

  // __________________________Camera HAL3.2__________________________

  MRESULT backup();
  MRESULT restore();
  MBOOL getColorCorrectionGain(MFLOAT& fGain_R,
                               MFLOAT& fGain_G,
                               MFLOAT& fGain_B);
  MBOOL setColorCorrectionGain(MFLOAT fGain_R, MFLOAT fGain_G, MFLOAT fGain_B);
  MBOOL setColorCorrectionMode(MINT32 i4ColorCorrectionMode);
  MBOOL setAETargetMode(eAETargetMODE mode, MINT32 exp_num);  // for hdr
  // ++ AWB Sync
  MBOOL setAWBSyncInfo(AWB_SYNC_INPUT_N3D_T i4ZoomRatio);
  // ++AWB Sync end
  // ISP6.0
  MBOOL setAWBInfo(AWB_INFO_T& rAWBInfo);
  MBOOL setPostgain(AWB_GAIN_T rPostgain);
  MBOOL setPostgainLock(MBOOL bPostgainLock);
  MBOOL getAWBStatInfo(awb_stat_info_t& rAWBStatInfo);
  MBOOL setAWBStatInfo(awb_stat_info_t rAWBStatInfo);
  MBOOL setAWBConfig(MINT32 sensorWidth, MINT32 sensorHeight);
  MBOOL setHDRInfo(AWB_HDR_INFO_T AWBHDRInfo);
  MBOOL setAI3AInfo(AIAWB_TYPE aiawb_type, const ai3a_output_info& ai3a_out,
                    const awb_calc_info_t& awb_calc_info);
  MBOOL setAWBSpeedLevel(mtk_camera_metadata_enum_awb_speed_t speed_level);
  MBOOL setAWBWarmStart(MINT32 i4WarmStart);
  int32_t GetStaticInfo(awb_static_info* static_info);
  // AI shutter 2.0
  MBOOL setMultiStat(awb_calc_info_t& awb_calc_info);
  MBOOL doMultiWB(awb_calc_info_t& awb_calc_info);
  MBOOL remapMultiWB(multiwb_remap_in_t* in, multiwb_remap_out_t* out);
  MBOOL resetMultiStat();
  MBOOL AWBAlgo_getVersion();
  MBOOL AWBAlgo_setAWBStatConfig(AWB_STAT_CFG_T& a_rAWBStatConfig,
                                 MINT32 a_i4SensorWidth,
                                 MINT32 a_i4SensorHeight);
  MBOOL AWBAlgo_setAWBMode();
  MBOOL AWBAlgo_setAWBFDArea();
  MBOOL AWBAlgo_handleAWB(AWB_ALGO_INPUT_T& a_rAWBInput);
  MBOOL AWBAlgo_updateAWBParam();
  MBOOL AWBAlgo_getMWBLightArea(MINT32 i4CCT, LIGHT_AREA_T& rLightArea);
  // MBOOL AWBAlgo_initAWB();
  MBOOL AWBAlgo_setAWBHdrMode();
  MBOOL AWBAlgo_setAWBSpeed();
  MBOOL AWBAlgo_getCCT();
  MBOOL AWBAlgo_getRTDebugInfo(AWB_RT_DEBUG_INFO_T& a_rAWBRTDebugInfo);
  MBOOL AWBAlgo_allocate_working_buf();
  MBOOL AWBAlgo_free_working_buf();
  MBOOL AWBAlgo_calAWBinfo(AWB_GAIN_T& gain);
  // AIAWB
  MBOOL AWBAlgo_setSaEnable(MINT32 enable);
  MBOOL AWBAlgo_setGaEnable(MINT32 enable);
  MBOOL AWBAlgo_setFsEnable(MINT32 enable);
  MBOOL AWBAlgo_setSaInfo(awb_sa_info& m_rSAInfo);
  MBOOL AWBAlgo_setGaInfo(awb_moon_info_t& m_rMaInfo);
  MBOOL AWBAlgo_setFaInfo(awb_aifa_info_t& m_rFaInfo);
  MBOOL AWBAlgo_setParamKey(const AWB_DB_KEY_T& awb_db_key);
  MBOOL AWBSyncAlgo_setParamKey(const awb_config_info_t& awb_config_info);
  MBOOL AWBAlgo_getParam();
  MBOOL AWBAlgo_init();
  MBOOL AWBAlgo_getDefaultSetting();
  MBOOL AWBAlgo_setColorInfo(const awb_input_info_t& awb_input_info);
  MBOOL AWBAlgo_handleAIAWB(AWB_ALGO_INPUT_T& a_rAWBInput,
                            const awb_calc_info_t& awb_calc_info);
  MBOOL initBuf(MINT32 buf_size);
  MBOOL uninitBuf();
  MBOOL AIAWB_init();
  MBOOL AIAWB_deinit();
  MBOOL AIAWB_FPSdecision(MUINT32 exposure_time);
  MBOOL setManualAIAWB(const AIAWB_MANUAL_CTRL_T& aiawb_ctrl);
  MBOOL getAIAWBRuntimeEnable(const awb_calc_info_t& awb_calc_info);
  MINT32 calSkipFrame(MINT32 real_fps, MINT32 target_fps);
  // MockMode
  MBOOL getAWBMockModeAAInfo(mtk_cam_uapi_awb_param& awb_stat_config);
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  CCT feature
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  MRESULT CCTOPAWBEnable();
  MRESULT CCTOPAWBDisable();
  MRESULT CCTOPAWBGetEnableInfo(MINT32* a_pEnableAWB, MUINT32* a_pOutLen);
  MRESULT CCTOPAWBGetAWBGain(MVOID* a_pAWBGain, MUINT32* a_pOutLen);
  MRESULT CCTOPAWBSetAWBGain(MVOID* a_pAWBGain);
  MRESULT CCTOPAWBApplyNVRAMParam(MVOID* a_pAWBNVRAM,
                                  MUINT32 u4CamScenarioMode);
  MRESULT CCTOPAWBGetNVRAMParam(MVOID* a_pAWBNVRAM, MUINT32* a_pOutLen);
  MRESULT CCTOPAWBGetNVRAMParam(MUINT32 a_u4ScenarioIdx, MVOID* a_pAWBNVRAM);
  MRESULT CCTOPAWBSaveNVRAMParam();
  MRESULT CCTOPAWBSetAWBMode(MINT32 a_AWBMode);
  MRESULT CCTOPAWBGetAWBMode(MINT32* a_pAWBMode, MUINT32* a_pOutLen);
  MRESULT CCTOPAWBGetLightProb(MVOID* a_pAWBLightProb, MUINT32* a_pOutLen);
  MRESULT CCTOPAWBBypassCalibration(MBOOL bBypassCalibration);
  MRESULT CCTOPFlashAWBApplyNVRAMParam(MVOID* a_pFlashAWBNVRAM);
  MRESULT CCTOPFlashCalibrationSaveNVRAMParam();
  MRESULT CCTOPAWBApplyK71NVRAMParam(MVOID* a_pAWBNVRAM);
  MBOOL getAAOConfig(AWB_AAO_CONFIG_Param_T& rAWBConfig);
  MBOOL getSyncInfo(awb_output_sync_t& rAWBOutputN3d);
  MBOOL setMWBColorTemperature(int colorTemperature);
  // MBOOL getSuppotMWBColorTemperature(MUINT32 &max, MUINT32 &min);
  MBOOL SetMainFlashInfo(MBOOL is_main_flash_on);
  MVOID CustAWB(AWB_ALGO_INPUT_T& a_rAWBInput,
                const MVOID* awb_stat,
                AWB_GAIN_T& a_rPregain1,
                AWB_ALGO_OUTPUT_T& a_rAWBOutput);
  static MBOOL dumpBuf(char* fileName,
                       char* folderName,
                       const void* pBuf,
                       MUINT32 u4Size);
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Private function
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  MBOOL AWBInit();
  MBOOL AWBWindowConfig(MINT32 sensorWidth, MINT32 sensorHeight);
  MBOOL AWBStatConfig();
  MBOOL AWBRAWPreGain1Config();
  // MBOOL getEEPROMData();
  MINT32 updateRTVString(char* stringBuffer);

  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  // +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  AWB_GAIN_T mBackupGain;
  MINT32 m_BackupDebugInfo[40];
  lib3a_awb_mode_t m_eAWBMode;
  MINT32 m_i4StrobeMode;
  MINT32 m_i4AWBNvramIdx;
  MINT32 m_i4StrobeNvramIdx;
  MINT32 m_i4FlashCaliNvramIdx;
  MINT32 m_i4CalcStatus;
  MBOOL m_bEnableAWB;
  MBOOL m_bAWBLock;
  MBOOL m_bAdbAWBLock;
  MBOOL m_bOneShotAWB;
  MBOOL m_bAWBModeChanged;
  MBOOL m_bStrobeModeChanged;
  MBOOL m_bAWBNvramIdxChanged;
  MBOOL m_bAWBConfigDone;
  MUINT32 m_u4SensorDev;   // ESensorDev_T m_eSensorDev;
  MUINT32 m_u4SensorMode;  // ESensorMode_T m_eSensorMode;
  MINT32 m_i4SensorIdx;
  MBOOL m_bInitState;
  int32_t m_bSkipOneFrame;
  MBOOL m_bAWBCalibrationBypassed;
  void* m_pNVRAM_3A;
  MUINT32 m_flashAwbWeight;
  MINT32 m_flashDuty;
  MINT32 m_flashStep;
  // AWB_STAT_NVRAM_T m_rAWBStatParam;
  AWB_WINDOW_CONFIG_T m_rAWBWindowConfig;
  AWB_GAIN_T m_rAWBRAWPreGain1;
  AWB_GAIN_T m_rAWBRAWPreGain1M;
  AWB_GAIN_T m_rAWBRAWPreGain1L;
  awb_init_input_t m_rAWBInitInput;
  AWB_ALGO_OUTPUT_T m_rAWBOutput;
  // ++ AWB Sync
  // AWB_OUTPUT_N3D_T m_rAWBOutputN3d;
  awb_output_sync_t m_rAWBOutputN3d;
  // ++ AWB Sync end
  awb_output_t m_algo_rAWBOutput;
  awb_asd_info_t awb_asd_info;
  // AWB_STAT_CFG_T
  // m_rAWBStatCfg[AWB_STROBE_MODE_NUM][ESensorMode_NUM][LIB3A_AWB_MODE_NUM];
  AWB_STAT_CFG_T m_rAWBStatCfg[LIB3A_AWB_MODE_NUM];
  // mtk_camera_metadata_enum_color_correction_mode_t m_eColorCorrectionMode;
  MINT32 m_eColorCorrectionMode;
  AWB_GAIN_T m_rColorCorrectionGain;
  MINT32 m_eToneMapMode;
  MINT32 m_i4BinW;
  MINT32 m_i4BinH;
  MINT32 mAaoW;
  MINT32 mAaoH;
  MINT32 m_i4QbinRatio;
  MINT32 mIsMono;
  // MUINT32 mSensorType;
  MBOOL m_bAEstable;
  // mtk_camera_metadata_enum_control_awb_state_t m_awb_state;
  MINT32 m_awb_state;
  MBOOL m_bAlgoInitDone;

  MINT32 mGainSetNum;
  AWB_GAIN_T mGoldenGain1;
  AWB_GAIN_T mGoldenGain2;
  AWB_GAIN_T mGoldenGain3;
  AWB_GAIN_T mUnitGain1;
  AWB_GAIN_T mUnitGain2;
  AWB_GAIN_T mUnitGain3;
  AWB_GAIN_T mPostGain2_hi;
  AWB_GAIN_T mPostGain2_med;
  AWB_GAIN_T mPostGain2_low;
  MINT32 m_i4DgbLog;
  MINT32 m_i4LogLevel;
  MINT32 m_i4LogType;

  // Face detection
  MBOOL m_bFDenable;
  MBOOL m_bFaceAWBAreaChage;
  awb_fd_info_t m_eAWBFDArea;
  MBOOL m_bFDready;

  awb_zoom_window_t m_eZoomWinInfo;

  MBOOL m_bFlashAwb;

  MBOOL m_bAlgoInit;
  MBOOL mIsMwbCctChanged;
  MINT32 mMWBColorTemperature;
  MBOOL m_bIsTorch;
  MBOOL m_bIsMainFlashOn;
  MUINT32 m_bIsUseLastGain;
  MINT32 m_AAOStride;
  MUINT32 SkipFlashFrameCnt;
  MUINT32 FDFrameCnt;
  MBOOL m_bIsFD;
  MBOOL bIsStartFDCnt;

  // ISP 6.0
  awb_isp_info_t m_ISP_AWBInfo;       // AWB info for ISP use
  awb_stat_config_t m_AWBStatConfig;  // for Algo
  AWB_GAIN_T m_Postgain;
  awb_stat_info_t m_AWBStatInfo;  // AWB stat info for AE/flash

  // HDR
  eAETargetMODE m_eAETargetMode;
  MINT32 m_i4ValidExpNum;
  MINT32 m_i4MaxFPS;
  MINT32 m_i4SMSubsamples;

  // customize awb parameter
  MBOOL m_bWarmStartEnable;
  mtk_camera_metadata_enum_awb_speed_t m_eSpeedLevel;

  // flash calibration lock postgain
  MBOOL m_bPostgainLock;

  // debug
  MINT32 m_i4DgbRtvEnable;
  // 1:Basic,2:High/low CCT prop,3 Probability,4:FD genernal,5:FD detail,6:All
  MINT32 m_i4RtvGroupId;
  MINT32 m_i4MagicNum;
  MINT32 m_i4sttNum;

  char m_algoVer[128];

  // AIAWB
  awb_sa_info m_rSAInfo;
  awb_moon_info_t m_rMAInfo;
  awb_aifa_info_t m_rFAInfo;
  ai3a_output_info m_ai3a_output;
  GAAWB_INFO_T m_rAIAWBInfo;
  MBOOL m_adbAISADisable;
  MBOOL m_adbAIMADisable;
  MBOOL m_adbAIFSDisable;
  MINT32 m_i4AISARuntimeEnable;
  MINT32 m_i4AIMARuntimeEnable;
  MINT32 m_i4AIFSRuntimeEnable;
  MINT32 m_bAIAWBenable;
  MINT32 m_i4ManualAIAWB;
  MINT32 m_i4RealFPS;
  MINT32 m_i4GA_model;
  MINT32 m_i4GA_init;
  MINT32 m_i4GA_status;  // eAIGA_STATUS_CODE
  MINT32 m_i4queueLen;   // APU query
  MINT32 m_i4AovEnable;
  MINT32 m_i4MasterIdx;
  MINT32 m_i4DumpGaOutEnable;
  MINT32 m_sensorcal[28];
  MUINT32 m_i4GA_bufIndex;
  void* m_pAimember;
  unsigned char* m_AIGA_OutBuf[AIOUTPUT_BUF_NUM];

  // LTM
  AWB_LTM_INFO_T m_AWBLTMInfo;
  // HDR
  AWB_HDR_INFO_T m_AWBHDRInfo;
  MBOOL m_bDumpAAOenable;
  MINT32 m_scene_lv;
  MINT32 m_i4DbgCatEnable;
  MINT32 m_setMWBCCT;

  AWB_DB_KEY_T m_db_key;
  // get data from algo
  awb_stat_param_t m_statParam;
  LIGHT_AREA_T m_rAWBLightArea[AWB_LIGHT_NUM];  // AWB light area
  LIGHT_AREA_T m_rPWBReferenceArea;  // PWB light Reference area
  LIGHT_AREA_T m_rPWBLightArea[PWB_LIGHT_NUM];  // PWB light area
  AWB_ROTATION_MATRIX_T m_rotateMatrix;
  AWB_CONVERGENCE_PARAM_T m_rConvergence;
  MINT32 m_i4AWBDBParamID;
  MINT32 m_i4FeatureDBParamID;
  MBOOL m_bNeedUpdateParam;
  AWB_DEBUG_INFO_T m_rAWBDebugInfo;
  AWB_DEBUG_DATA_T m_rAWBDebugData;
  MINT32 m_i4HDRWB_method;
  MINT32 m_i4MultiExp_Stat_en;
  MINT32 m_i4tg_size_w;
  MINT32 m_i4tg_size_h;
  // flash calibration
  MINT32 m_i4setDefaultPregain;
  MINT32 m_i4flash_oneshot;

  // Algo FPS control (process cycle)
  MINT32 m_i4ManualProcCycleEn;
  MINT32 m_i4ManualProcCycleNum;

  // aao sp
  std::shared_ptr<const std::vector<uint8_t>> m_sp;
  std::shared_ptr<const std::vector<uint8_t>> m_fs_sp;

  // AI shutter 2.0
  EXP_MODE_T m_eExpMode;
  STAT_EXP_INFO_T stat_exp_info[EXP_MODE_NUM];
  MINT32 m_i4DoMultiWB;
  MINT32 m_i4AIshutter;
  aaho_raw_data* m_paaho;

  // DB
  const char *m_db_path;
  MINT32 m_i4ReadFeatureDbRes;
  feature_all_Param m_Featurebuff;
  FeatureUtil_Helper m_FeatureHelper;
  FeatureUtil_FuncSet m_FeatureFuncSet;
};
//};  //  namespace NS3Av3
#endif  // AAA_AWB_MGR_ISP_70_AWB_MGR_H_
