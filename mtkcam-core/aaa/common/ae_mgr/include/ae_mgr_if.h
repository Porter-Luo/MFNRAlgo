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
MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE
LICENSE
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
#ifndef AAA_COMMON_AE_MGR_INCLUDE_AE_MGR_IF_H_
#define AAA_COMMON_AE_MGR_INCLUDE_AE_MGR_IF_H_

/* camera custom */
#include <camera_custom_ae.h>

/* AE flow */
#include <mtkcam-interfaces/aaa/ae/ae_param.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_flow_params.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>
#include <ae_mgr/common_types.h>

/* AE algo */
#include <ae_sync_if.h>

/* std */
#include <vector>
#include <string>

/* ISP tuning feature */
#include "tuning_mapping/cam_idx_struct_ext.h"

#define SENSOR_IDX_MAX 20
#define MAX_NUM_OF_FACE 15
#define ALGO_DBG_SUPPORT 6

// for sendAECtrl_v2
typedef enum {
  AECtrl_init,
  AECtrl_Start,
  AECtrl_doCapAE,
  AECtrl_doCalcAE,
  AECtrl_doAE,
  AECtrl_GetAEResult,
  AECtrl_Stop,
  AECtrl_uninit,
  AECtrl_sendBufferInfo,
  AECtrl_setAEParams,
  AECtrl_setAEStatPtr,
  AECtrl_Resume,
  AECtrl_Pause,
  AECtrl_LightStart,  // workaround for dx-3, will remove FIXME
  AECtrl_postConfig,
} eAECtrl;

enum EAECtrl_T {
  EAECtrl_Begin = 0,
  // AE get
  EAECtrl_GetAAOLineByteSize = 0x0001,
  EAECtrl_GetFDMagicNO,
  EAECtrl_GetAELock,
  EAECtrl_GetDebugInfo,
  EAECtrl_GetNVRAParam,
  EAECtrl_GetSensorDeviceInfo,
  EAECtrl_GetSttStat,
  EAECtrl_ClearSttStat,  // clear stt record after aesync
  EAECtrl_GetDualCamAEParams,
  EAECtrl_GetInitSetting,
  EAECtrl_GetPreconfigInfo,
  EAECtrl_GetFastSwitchTransform,
  EAECtrl_GetNeedHQCInfo,

  // AE set
  EAECtrl_SetSMBuffermode = 0x0100,
  EAECtrl_SetSWSubsamplemode,
  EAECtrl_SetSensorMode,
  EAECtrl_SetPreviewParams,
  EAECtrl_SetDualCamAEParams,
  EAECtrl_SetSensorParams,
  EAECtrl_SetModuleLensID,
  EAECtrl_EnableAE,
  EAECtrl_IsDummyRequest,
  EAECtrl_SetFDenable,
  EAECtrl_SetRestore,
  EAECtrl_SetAEMode,
  EAECtrl_SetAEFrameRate,
  EAECtrl_SetAEEVCompIndex,
  EAECtrl_SetFDSkipCalAE,
  EAECtrl_SetAESkipCalcMechanism,
  EAECtrl_EnableSuperNightShot,
  EAECtrl_SetAFMetaInfo2AE,
  EAECtrl_SetAOVModeEnable,
  EAECtrl_SetAiShutterEnable,
  EAECtrl_SetMeResult,
  EAECtrl_SetGyroMVResult,
  EAECtrl_NotifyFlickerDetection,
  EAECtrl_UpdateOtInfo,
  EAECtrl_PauseAE,
  EAECtrl_ResumeAE,
  EAECtrl_updateSensorDelayInfo,
  EAECtrl_SetSensorInfo,
  EAECtrl_PrepareCaptureParams,
  EAECtrl_SetParamKey,
  EAECtrl_SetDBHanderKey,
  EAECtrl_SetCustomerDBPath,
  EAECtrl_SetAWBPreConfigInfo,
  EAECtrl_SetFlashSpeedUpEV,
  EAECtrl_SetNDDandODT,
  EAECtrl_SetAISegInfo,
  EAECtrl_Num
};

// +++ new doPvAE

typedef enum {
  DOPVAE = 0x1,
  DOAFAE = 0x2,
  DOPRECAPAE = 0x4,
  DOCAPAE = 0x8
} DOAE_TYPE_T;

typedef enum {
  BACKUP = 0x1,
  RESTORE = 0x2,
  POSTCAP = 0x4
} OPTION_BEHAVIOR_T;

typedef enum  {
  SYNC2A_MODE_OFF = 0,
  SYNC2A_MODE_SYNC = 1,   // by frame
  SYNC2A_MODE_ALIGN = 2,  // align master data
} MTK_3A_SYNC_2A_MODE;

// add for metadata decouple
typedef enum {
  AE_STATE_INACTIVE,
  AE_STATE_SEARCHING,
  AE_STATE_CONVERGED,
  AE_STATE_LOCKED,
  AE_STATE_FLASH_REQUIRED,
  AE_STATE_PRECAPTURE,
} AE_CONTROL_STATE_T;

typedef enum {
  AE_SCENE_MODE_DISABLED = 0,
  AE_SCENE_MODE_UNSUPPORTED = AE_SCENE_MODE_DISABLED,
  AE_SCENE_MODE_FACE_PRIORITY,
  AE_SCENE_MODE_ACTION,
  AE_SCENE_MODE_PORTRAIT,
  AE_SCENE_MODE_LANDSCAPE,
  AE_SCENE_MODE_NIGHT,
  AE_SCENE_MODE_NIGHT_PORTRAIT,
  AE_SCENE_MODE_THEATRE,
  AE_SCENE_MODE_BEACH,
  AE_SCENE_MODE_SNOW,
  AE_SCENE_MODE_SUNSET,
  AE_SCENE_MODE_STEADYPHOTO,
  AE_SCENE_MODE_FIREWORKS,
  AE_SCENE_MODE_SPORTS,
  AE_SCENE_MODE_PARTY,
  AE_SCENE_MODE_CANDLELIGHT,
  AE_SCENE_MODE_BARCODE,
  AE_SCENE_MODE_HIGH_SPEED_VIDEO,
  AE_SCENE_MODE_HDR,
  AE_SCENE_MODE_FACE_PRIORITY_LOW_LIGHT,
  AE_SCENE_MODE_DEVICE_CUSTOM_START = 100,
  AE_SCENE_MODE_DEVICE_CUSTOM_END = 127,
  // Camera1
  AE_SCENE_MODE_NORMAL,
  AE_SCENE_MODE_NUM
} AE_CONTROL_SCENE_MODE_T;

typedef enum {
  AE_CUSTOM_METERING_TABLE_OFF = 0,
  AE_CUSTOM_METERING_TABLE_ON_KEEP,
  AE_CUSTOM_METERING_TABLE_ON_CHANGE,
} AE_CUSTOM_METERING_TABLE_MODE_T;

typedef enum {
  AE_CLUSIVE_ROI_OFF = 0,
  AE_CLUSIVE_ROI_ON_KEEP,
  AE_CLUSIVE_ROI_ON_CHANGE,
} AE_CLUSIVE_ROI_MODE_T;

// ---
struct MtkCameraAEFace {
  // definition @libcamera_feature/libfdft_lib/libcamalgo.fdft/include/faces.h
  int32_t rect[4];
  int32_t score;
  int32_t id;
  int32_t left_eye[2];
  int32_t right_eye[2];
  int32_t mouth[2];
};

struct MtkAEFaceInfo {
  // definition @libcamera_feature/libfdft_lib/libcamalgo.fdft/include/faces.h
  int32_t rop_dir;
  int32_t rip_dir;
};

struct MtkCameraAEFaceMetadata {
  int32_t number_of_faces;
  MtkCameraAEFace faces[MAX_NUM_OF_FACE];
  MtkAEFaceInfo posInfo[MAX_NUM_OF_FACE];

  int32_t faces_type[MAX_NUM_OF_FACE];
  int32_t motion[MAX_NUM_OF_FACE][2];

  int32_t ImgWidth;
  int32_t ImgHeight;

  int32_t leyex0[MAX_NUM_OF_FACE];
  int32_t leyey0[MAX_NUM_OF_FACE];
  int32_t leyex1[MAX_NUM_OF_FACE];
  int32_t leyey1[MAX_NUM_OF_FACE];
  int32_t reyex0[MAX_NUM_OF_FACE];
  int32_t reyey0[MAX_NUM_OF_FACE];
  int32_t reyex1[MAX_NUM_OF_FACE];
  int32_t reyey1[MAX_NUM_OF_FACE];
  int32_t mouthx0[MAX_NUM_OF_FACE];
  int32_t mouthy0[MAX_NUM_OF_FACE];
  int32_t mouthx1[MAX_NUM_OF_FACE];
  int32_t mouthy1[MAX_NUM_OF_FACE];

  int32_t fa_cv[MAX_NUM_OF_FACE];
  int32_t fld_rip[MAX_NUM_OF_FACE];
  int32_t fld_rop[MAX_NUM_OF_FACE];
  uint8_t race_label[MAX_NUM_OF_FACE];
  uint8_t race_cv[MAX_NUM_OF_FACE][4];

  int64_t timestamp;
  int32_t magicNo;
};
// ---
struct ExpSettingParam_T {
  MINT32 u4AOEMode;
  MUINT32 u4MaxSensorAnalogGain;  // 1x=1024
  MUINT32 u4MaxAEExpTimeInUS;     // unit: us
  MUINT32 u4MinAEExpTimeInUS;     // unit: us
  MUINT32 u4ShutterLineTime;      // unit: 1/1000 us
  MUINT32 u4MaxAESensorGain;      // 1x=1024
  MUINT32 u4MinAESensorGain;      // 1x=1024
  MUINT32 u4ExpTimeInUS0EV;       // unit: us
  MUINT32 u4SensorGain0EV;        // 1x=1024
  MUINT32 u4ISOValue;             // real ISO value
  MUINT8 u1FlareOffset0EV;
  MINT32 i4GainBase0EV;  // AOE application for LE calculation
  MINT32 i4LE_LowAvg;    // AOE application for LE calculation, def: 0 ~ 39 avg
  MINT32 i4SEDeltaEVx100;  // AOE application for SE calculation
  MBOOL bDetectFace;       // detect face or not
  MUINT32 u4Histogram[128];
  MUINT32 u4FlareHistogram[128];
  MVOID* pPLineAETable;
  MINT32 i4aeTableCurrentIndex;
  MUINT32 u4LE_SERatio_x100;  // vhdr ratio (x100)
  MUINT32 u4ExpRatio;
};

// AE init exposure setting for camera launch
struct AEInitExpoSetting_T {
  MUINT32 u4SensorMode;    // input: sensor mode
  MUINT32 u4AETargetMode;  // input: AE target mode
  MINT32 i4ValidExpNum;    // input: AE valid exp num
  MUINT32 u4Eposuretime;   // output: AE sensor shutter (if HDR: long exposure)
  MUINT32 u4AfeGain;       // output: AE sensor gain (if HDR: long exposure)
  MUINT32 u4Eposuretime_se;   // output: AE short sensor shutter for HDR
  MUINT32 u4AfeGain_se;       // output: AE short sensor gain for HDR
  MUINT32 u4Eposuretime_me;   // output: AE middle sensor shutter for HDR
  MUINT32 u4AfeGain_me;       // output: AE middle sensor gain for HDR
  MUINT32 u4Eposuretime_vse;  // output: AE very short sensor shutter for HDR
  MUINT32 u4AfeGain_vse;      // output: AE very short sensor gain for HDR
  // following members are retrived from NSCam::IHalSensor::ConfigParam
  MUINT32 u4Framerate;
  MUINT32 u4ScenarioId;
  MBOOL bIsBypassScenario;
  MBOOL bIsContinuous;
  MUINT32 u4HDRMode;
};

struct AE_PARAM_SET_INFO {
  MBOOL bIsAELock;
  MBOOL bBlackLvlLock;
  MINT32 i4MinFps;
  MINT32 i4MaxFps;
  MUINT32 u4AeMeterMode;
  MINT32 i4RotateDegree;
  MINT32 i4IsoSpeedMode;
  MINT32 i4ExpIndex;
  MFLOAT fExpCompStep;
  MUINT32 u4AeMode;
  MINT32 i4DenoiseMode;
  MUINT32 u4CamMode;
  MUINT32 u4ShotMode;
  MUINT32 u4SceneMode;
  MUINT8 u1HdrMode;
  MINT32 i4ZoomRatio;
  AEMeteringArea_T rMeteringAreas;
  MUINT32 u4ZoomXOffset;
  MUINT32 u4ZoomYOffset;
  MUINT32 u4ZoomWidth;
  MUINT32 u4ZoomHeight;
  MINT32 i4MStreamHDRMode;
  std::vector<int32_t> vAEExpMode;
  MBOOL bDummyAfterCapture;
  MINT32 i4AETargetMode;
  MINT32 i4APPMode;
  MINT32 i4ManualPlineIdx;
  MINT32 i4CustomPlineMode;
  MUINT32 u4FlickerFrequency;
  MINT32 i4ConvergenceSpeed;
  MBOOL bFlickerFPSActive;
  eAETargetMODE eAETargetMode;
  int32_t i4ValidExpNum;
  eAETargetMODE eAETargetModeNext;
  int32_t i4ValidExpNumNext;
  MBOOL bIsSeamless;
  int32_t eSensorMode;
  int32_t eSensorModeNext;
  int64_t eSensorFeatureNext;
  MINT32 tg_width;
  MINT32 tg_height;
  MINT32 i4AE_custom_metering_table_mode;
  std::vector<MUINT8> ae_custom_metering_table;
  MINT32 i4AE_clusive_roi_mode;
  std::vector<int32_t> ae_clusive_roi;

  AE_PARAM_SET_INFO()
      : bIsAELock(MFALSE),
        bBlackLvlLock(0),
        i4MinFps(5000),
        i4MaxFps(30000),
        u4AeMeterMode(0),
        i4RotateDegree(0),
        i4IsoSpeedMode(0),
        i4ExpIndex(0),
        fExpCompStep(5),
        u4AeMode(1),
        i4DenoiseMode(0),
        u4CamMode(5),  // eAppMode_PhotoMode
        u4ShotMode(0),
        u4SceneMode(0),
        u1HdrMode(0),
        i4ZoomRatio(100),
        u4ZoomXOffset(0),
        u4ZoomYOffset(0),
        u4ZoomWidth(0),
        u4ZoomHeight(0),
        i4MStreamHDRMode(0),
        vAEExpMode(AE_EXP_MODE_NE),
        bDummyAfterCapture(MFALSE),
        i4AETargetMode(0),
        i4APPMode(0),
        i4ManualPlineIdx(0),
        i4CustomPlineMode(0),
        u4FlickerFrequency(50),
        i4ConvergenceSpeed(0),
        bFlickerFPSActive(MFALSE),
        eAETargetMode(AE_MODE_NORMAL),
        i4ValidExpNum(0),
        eAETargetModeNext(AE_MODE_NORMAL),
        i4ValidExpNumNext(0),
        bIsSeamless(MFALSE),
        eSensorMode(NSIspTuning::ESensorMode_Preview),
        eSensorModeNext(NSIspTuning::ESensorMode_Preview),
        tg_width(0),
        tg_height(0),
        i4AE_custom_metering_table_mode(
          AE_CUSTOM_METERING_TABLE_OFF),
        i4AE_clusive_roi_mode(
          AE_CLUSIVE_ROI_OFF) {
        memset(&rMeteringAreas, 0, sizeof(AEMeteringArea_T));
        }
};

typedef struct {
  MINT64 iYvalue;
  MINT32 i4ISO;
  MINT32 i4IsAEStable;
  MINT32 i4SceneLV;
  MINT32 ishutterValue;
  MINT32 i4DeltaBV;
  MUINT8 aeBlockV[25];
  MINT32 i4IsFlashFrm;
  MINT32 i4AEBlockAreaYCnt;
  MUINT8* pAEBlockAreaYvalue;
  MINT32 i4IsAELocked;
} AE2AFInfo_T;

struct AE_STATIC_PARAM {
  MFLOAT fFNum;
  MFLOAT fFocalLength;

  AE_STATIC_PARAM() : fFNum(0.0), fFocalLength(0.0) {}
};

struct GyroSensor_Param_T {
  MINT32 i4AcceInfo[3];
  MINT32 i4GyroInfo[3];
  MUINT64 u8AcceTS;
  MUINT64 u8GyroTS;

  GyroSensor_Param_T() : u8AcceTS(0), u8GyroTS(0) {
    i4AcceInfo[0] = i4AcceInfo[1] = i4AcceInfo[2] = 0;
    i4GyroInfo[0] = i4GyroInfo[1] = i4GyroInfo[2] = 0;
  }
};

/**
 * @brief AE exposure mode define
 */
typedef enum {
  eAE_EXPO_TIME = 0, /*!< AE exposure by time */
  eAE_EXPO_LINE      /*!< AE exposure by line */
} eAE_EXPO_BASE;

typedef struct {
  strAEPLineInfomation AEPLineInfomation;
  strAEPLineMapping AEPLineMapping[30];
  strAFPlineInfo normalAFPlineInfo;  // normal mode
  strAFPlineInfo ZSDAFPlineInfo;
  strAEPLineGainList AEPLineGainList;
} AE_EASYTUNING_PLINE_INFO_T;

typedef enum {
  AE_SYNC_BUT_NO_SYNC,
  OFFLINE_SYNC,
  ONLINE_SYNC
} DUALCAM_AE_SETTING_UPDATE_TYPE;

typedef struct {
  // main info
  int32_t cur_magic_num;
  int32_t zoom_ratio;
  MBOOL bIsSkipSync;
  MBOOL bIsPlineUpdated;
  // ae_algo_main_out_info ae_algo_out_info;  // ae algo output
  ae_algo_main_out_exp ae_algo_out_exp;
  ae_pipe_main_out_info_v2 ae_algo_out_pipe;
  ae_sync_main_ctrl main_ctrl_info;
  // perframe info
  ae_sync_pf_ctrl pf_ctrl_info;
  // runtime info
  ae_sync_rt_config rt_config_info;
  ae_algo_rt_device rt_device_info;
  ae_algo_rt_nvram rt_nvram_info;
  ae_algo_rt_stagger rt_stagger_info;
  ae_algo_rt_pline rt_pline_info;
  ae_sync_rt_fov_align rt_fov_align_info;
  ae_sync_rt_fov_stat rt_fov_stat_info;
} DUALCAM_AE_PARAM_T;

typedef struct {
  const MVOID* pAAOAddr;
  const MVOID* pAAHOAddr1;
  const MVOID* pAAHOAddr2;
  const MVOID* pAAHOAddr3;
  MUINT32 u4HwMagicNum;
  MUINT32 u4AAOBufSize;
  MUINT32 u4AAHOBufSize;
} AE_STAT_PTR_INPUT;

typedef struct {
  MUINT16 u2SensorPreviewWidth;
  MUINT16 u2SensorPreviewHeight;
  MUINT16 u2SensorFullWidth;
  MUINT16 u2SensorFullHeight;
  MUINT16 u2SensorVideoWidth;
  MUINT16 u2SensorVideoHeight;
  MUINT32 u2SensorVideo1Width;
  MUINT32 u2SensorVideo1Height;
  MUINT32 u2SensorVideo2Width;
  MUINT32 u2SensorVideo2Height;
} SENSOR_RES_INFO_T;

typedef struct {
  MUINT16 u2VCModeSelect;    // 0 : Auto, 1 : Manual
  MUINT16 u2VCShutterRatio;  // 1/1, 1/2, 1/4, 1/8
  MUINT16 u2VCOBvalue;       // OB value
  MUINT16 u2VCStatWidth;
  MUINT16 u2VCStatHeight;
} SENSOR_VC_INFO_T;

struct ae_init_info {
  ae_device_info m_rAeHwCfg;
};

struct ae_pre_config_info {
  int32_t ActWinXStart;
  int32_t ActWinXEnd;
  int32_t ActWinYStart;
  int32_t ActWinYEnd;
};

struct awb_pre_config_info {
  int32_t window_num_x;
  int32_t window_num_y;
};

struct ae_config_info {
  int32_t m_eSensorMode;
  eAETargetMODE eAETargetMode;
  int32_t i4ValidExpNum;
  uint32_t m_u4TgWidth;
  uint32_t m_u4TgHeight;
  uint32_t sensor_margin;
  // bool  m_bEnAiShutter;
  uint32_t mvSize;
  uint32_t gyroNumSize;
  uint32_t ae_nvram_index;
  bool m_bEnSWBuffMode;
  int32_t m_i4SMSubSamples;
  float m_fno;
  float m_focal_length;
  ae_param_map_key m_rMappingInfo;
  bool m_is_iris_support;
  eAETargetMODE m_eTargetModeNext;
  int32_t m_i4ValidExpNext;
  uint32_t m_u4SensorModeNext;
  int64_t m_i8SensorFeatureNext;
  bool m_bIsLightReconfig;
};

// copied from aaa_mgr_public_if.h
struct awb_gain_for_algo {
  int32_t i4R;  // R gain
  int32_t i4G;  // G gain
  int32_t i4B;  // B gain
};

// copied from aaa_mgr_public_if.h
typedef enum {
  ISP_COLOR_MODE = 0,
  ISP_MONO_MODE
} ISP_COLOR_MODE_T;

// AI SEG related (reserved, not used in isp7)
#define AISEG_MAX_FD_METER_AREAS 15
#define AISEG_MAX_DETECT_AREAS 16

struct ae_aiseg_ai3ao_crop_t {
  int32_t x;
  int32_t y;
  int32_t width;
  int32_t height;
};

struct ae_aiseg_aifs_crop_t {
  int crop_int_x, crop_int_y;
  int crop_end_x, crop_end_y;
  int crop_width, crop_height;
};

struct ae_aiseg_aifs_fd_info_t {
  int fs_enable;
  int fd_idx;
  ae_aiseg_aifs_crop_t fs_area;
};

struct ae_aiseg_fd_area_t {
  int32_t left;      /*!<left point */
  int32_t top;       /*!<top point */
  int32_t right;     /*!<right point */
  int32_t bottom;    /*!<bottom point */
  int32_t weight;    /*!<metering weight */
  int32_t score;     /*!<score */
  int32_t id;        /*!< id */
  int32_t type;      /*!< meterint type 0:GFD, 1:LFD, 2:OT */
  int32_t motion[2]; /*!< motion 0: X-axis, 1: Y-axis */
  int32_t landmark[4][8];
  int32_t landmark_cv;  /*!< confidence value of landmark */
  int32_t landmark_rip; /*!< roll angle */
  int32_t landmark_rop; /*!< Pitch/Yaw angle */
  int32_t gender_info;  /*!<  0: Not sure  1: Male  2: Female */
  uint8_t race_label;
  uint8_t race_cv[4];
};

struct ae_aiseg_det_area_t {
  int32_t left = 0;
  int32_t top = 0;
  int32_t right = 0;
  int32_t bottom = 0;
  int32_t score = 0;
  int32_t type = 0;
};

struct ae_aiseg_detinfo_t {
  int32_t detect_count = 0;
  ae_aiseg_det_area_t det_area[AISEG_MAX_DETECT_AREAS];  // in tg domain
  unsigned int class_ver = 0;
};

struct AE_AISEG_INPUT_INFO{
  int64_t request_id;                        // aiseg semantic frame id
  int32_t is_enabled;                        // aiseg is enabled or not
  int32_t is_output_valid;                   // aiseg output is valid or not
  int32_t map_width;                         // map width, ex: 128
  int32_t map_height;                        // map height, ex: 96
  int32_t map_size;                          // map size in byte
  unsigned int semantic_class_ver;           // label class by version
  unsigned int person_class_ver;             // label class by version
  int32_t fd_num;                            // current valid fd num
  ae_aiseg_fd_area_t fd_area[AISEG_MAX_FD_METER_AREAS];  // fd info
  ae_aiseg_ai3ao_crop_t ai3ao_crop;         // ai3ao crop setting in tg domain
  const void *aiseg_semantic_map_addr;       // semantic map and person map
  const void *aiseg_person_map_addr;
  // for aifs
  int64_t aifs_req_id;                         // aifs frame id
  int32_t aifs_is_output_valid;                // aifs output is valid or not
  int32_t aifs_max_fd_num;                   // aifs max support fd num
  int32_t aifs_fd_num;                       // aifs current available fd num
  ae_aiseg_aifs_fd_info_t fs_info[AISEG_MAX_FD_METER_AREAS];  // aifs info

  MUINT32 ggm_table[256];
  // person detection
  ae_aiseg_detinfo_t det_info;
};
// end of AI Seg related member

struct ae_input_info {
  bool is_dummy_request;
  uint64_t last_magic_num;
  AE_PARAM_SET_INFO rAEParam;
  bool bIsSuperNightShot;
  const void* rAeCustParam;
  int32_t i4RequestNum;
  int32_t i4Sensitivity;
  int64_t i8ExposureTime;
  int64_t i8FrameDuration;
  bool bIsFDReady;
  awb_gain_for_algo awb_pregain2;
  int32_t awb_cct;
  bool fd_enable;
  ae_algo_pf_face prFaces;
  int64_t i8FaceDecTime;
  uint32_t cafSearchIng;
  uint32_t cafReqDiffEv_x1000;
  uint32_t ae_nvram_index;
  int32_t i4IsLowFps;
  ISP_COLOR_MODE_T ir_isp_mode;
  uint32_t iris_status;
  uint32_t iris_current_pos;
  ae_param_map_key m_rMappingInfo;
  // sync relative
  int32_t i4Sync2AMode;
  int32_t i4MasterCamIdx;
  int32_t i4FOVMagNum;
  int32_t i4Subsample_Sync;  // sw subsample
  int32_t i4CCM[9];
  // flicker related
  int32_t i4FlickerScore50;
  int32_t i4FlickerScore60;
  int32_t i4FlickerScoreActive;
  uint8_t u1EnAisZsl;
  bool gyro_valid;
  uint64_t gyro_time_stamp;
  float gyro_value[3];
  bool acce_valid;
  uint64_t acce_time_stamp;
  float acce_value[3];
  bool light_valid;
  uint64_t light_time_stamp;
  float light_value;
  bool ext_set_converge;
  std::vector<uint32_t> hdr_ratio;
};

struct ae_calc_info {
  DOAE_TYPE_T doAE_type;
  uint32_t doAE_option;
  bool need_skip_ae;
  int32_t current_flash_state;
};

struct ae_start_info {
  bool ae_sm_buffer_mode;
  bool aao_mode;
  bool ai_shutter_enable;
  uint32_t ae_nvram_index;
};

struct ae_param_info {
  uint32_t request_num;
  int32_t ae_exp_index;
  uint32_t ae_mode;
  bool need_preset_control_ccu;
  float ae_exp_step;
  int32_t ae_max_fps;
  int32_t ae_min_fps;
  uint32_t ae_anti_banding_mode;
  AE_PARAM_SET_INFO ae_set_info;
  AE_SENSOR_PARAM_T sensor_param;
  AE_Cust_Param_T ae_cust_param;
};

typedef enum {
  E_SKIP_CALC = 0x1,
  E_SKIP_SYNC = 0x2,
} AE_SKIP_CALC_TYPE;

typedef enum {
  // stt
  LAST_STT = 0x0,
  FOV_STT = 0x1,
  FD_STT = 0x2,
  SA_STT = 0x3,
  FS_STT = 0x4,
  MAX_STT = 0x5,
  // ai3a
  AI3A_DATA = 0x6,
  // tone
  TONE_DATA = 0x7,
} AE_CALC_BUF_INFO_TYPE;

typedef struct {
  MUINT32 u4SensorMode;
  MUINT32 u4AEScene;
  MUINT32 u4AEISOSpeedMode;
  MINT32 i4AEISOSpeed;
  MINT64 i8AEShutter;
} AE_FASTSWITCHTRANSFORM;

typedef struct {
  bool bNDD_enable;
  bool bODT_enable;
  bool bODT_AEOUT_enable;
  bool bODT_path_ready;
  std::string str_ODT_path;
} AE_NDD_ODT_INFO;

typedef struct  {
  uint32_t sensor_id;
  AE_STAGGER_TYPE eAEStaggerType;
  uint32_t fps;
  uint32_t min_gain;
  uint32_t max_min_gain;  // for tuning_iso_base calculation
  uint32_t min_dgain;
  uint32_t max_gain;
  uint32_t max_dgain;
  uint32_t gain_iSO;
  uint32_t gain_step_unit;
  uint32_t dgain_step_unit;
  uint32_t bin_sum_ratio = 1;
  uint32_t max_bin_sum_ratio = 1;
  uint32_t real_gain_table_size;
  uint32_t* gain_table;
  uint32_t gain_type = 16;
  uint32_t min_time_ns;
  uint32_t line_time;
  uint32_t shutter_step;
  int32_t fine_integ_line;
  uint32_t exp_margin;
  uint32_t max_me_time_us;
  uint32_t max_se_time_us;
  uint32_t rolling_shutter;
  uint32_t facing_direction;
  // dcg related data
  uint32_t real_ratio_table_size;
  uint32_t* ratio_table;
  uint32_t min_dcg_raio;
  uint32_t max_dcg_raio;
  uint32_t dcg_merge_mode;
  uint32_t dcg_gain_mode;
  uint32_t dcg_gain[5];
} SensorModeInfo;

struct AE_RESULT_T {
  MVOID* ae_output_isp_info;
  MVOID* ae_update_info;
  MVOID* ae_exp_table;
  MVOID* ae_calc_table;
  MVOID* sensor_param;
  uint32_t* pipeOutput;
  MVOID* ae_stat_config;
  MVOID* exif_debug_info;
  MVOID* exif_debug_data;
  MVOID* ae_meter_mode;  // Exposure metering mode
  int32_t* APEVcomp;
  int32_t* is_iris_need_switch;
  int32_t* iris_target_step;
  int32_t* ev_index;
  uint8_t* ae_enable;
  MBOOL* test_pattern_mode;
  MVOID* ae_zoom_win;
  MVOID* rAEStatHistCfg;
  MVOID* eAERoiMap;
  MVOID* pipe_info;
  uint64_t* dummy_exposure_ns;
  uint64_t* dummy_exposure_line;
  std::byte* p_ae_alg_data[ALGO_DBG_SUPPORT];
  uint32_t* ae_alg_dbg_idx;
  int32_t* ae_alg_data_size;
  MVOID* ae_stat_hist_cfg;
  MVOID* ae_roi_map;
  ae_pre_config_info* ae_preconfig_info;
  MBOOL* isAOVModeEnable;
  MBOOL* AAIEnable;
  uint8_t* AAIDebugEnable;
  uint32_t* AAOWidth;
  uint32_t* AAOHeight;

  /* members of W channel, added from ISP7S */
  MVOID* ae_stat_config_w;
  MVOID* ae_exp_table_w;
  MVOID* ae_calc_table_w;
};

struct dataForFST {
  ae_exposure_setting_table* ae_exp_table;
  ae_calculation_setting_table* ae_calc_table;
  int32_t i4AECurrentEV_x1000;
};

/*******************************************************************************
 *
 *******************************************************************************/
/**
 * @brief AE manager interface
 */

class IAeMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  ////    Disallowed.
  //  Copy constructor is disallowed.
  IAeMgr(IAeMgr const&);
  //  Copy-assignment operator is disallowed.
  IAeMgr& operator=(IAeMgr const&);

 public:  ////
  IAeMgr() {}
  ~IAeMgr() {}

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  /**
   * @brief AE get instance
   */
  static IAeMgr& getInstance();
  /**
   * @brief camera preview init
   */
  MRESULT init(uint32_t sensor_idx, uint32_t sensor_dev);
  /**
   * @brief camera start
   */
  MRESULT Start(uint32_t sensor_idx, const ae_config_info& start);
  /**
   * @brief uninit
   */
  MRESULT uninit(uint32_t sensor_idx);
  /**
   * @brief stop
   */
  MRESULT Stop(uint32_t sensor_idx);
  /**
   * @brief resume
   */
  MRESULT Resume(uint32_t sensor_idx);
  /**
   * @brief pause
   */
  MRESULT Pause(uint32_t sensor_idx);
  /**
   * @brief send the capture paramters to sensor and isp
   */
  MRESULT doCapAE(uint32_t sensor_idx, const void* input);
  /**
   * @brief Calculate the preview AE information
   */
  MRESULT doCalcAE(uint32_t sensor_idx, const void* input);
  /**
   * @brief get AE information
   */
  MRESULT GetAEResult(uint32_t sensor_idx,
                      AE_RESULT_T** pAeResultOut,
                      uint32_t mock_mode);
  /**
   * @brief send mgr output buffer info to AE
   * @param [in] sensor_idx sensor index;
   * @param [in] info_type output info type; please refer to
   * AE_CALC_BUF_INFO_TYPE in current file
   * @param [in] info_ptr info pointer;
   */
  MRESULT sendBufferInfo(uint32_t sensor_idx, MINTPTR info_type,
                         MINTPTR info_ptr);
  /**
   * @brief send AE ctrl
   * @param [in] eAECtrl AE enum; please refer to EAECtrl_T in ae_flow_custom.h
   * @param [in/out] iArg1/iArg2/iArg3: AE data pointer
   */
  MRESULT sendAECtrl(uint32_t sensor_idx,
                     EAECtrl_T eAECtrl,
                     intptr_t iArg1,
                     intptr_t iArg2,
                     intptr_t iArg3,
                     intptr_t iArg4);
  /**
   * @brief set AE Params
   * @param [in] AE_PARAM_SET_INFO; please refer to AE_PARAM_SET_INFO in
   * aaa_hal_private.h
   */
  MRESULT setAEParams(uint32_t sensor_idx, const ae_input_info& param);
  // frame sync
  /**
   * @brief set Dual Cam AE Setting
   * @param [in] fs_ae_result; ae_setting updated by framesync
   */
  MRESULT updateDualCamAESetting(uint32_t sensor_idx,
                                 MBOOL bIsMasterCam,
                                 DUALCAM_AE_SETTING_UPDATE_TYPE update_type);
  // CCT feature APIs.
  /**
   * @brief Hint AE that CCT is enabled
   */
  int32_t CCTOPAEHintCCTEnabled(uint32_t sensor_idx);
  /**
   * @brief Enable AE
   */
  int32_t CCTOPAEEnable(uint32_t sensor_idx);
  /**
   * @brief Disable AE
   */
  int32_t CCTOPAEDisable(uint32_t sensor_idx);
  /**
   * @brief get AE enable/disable information
   * @param [out] a_pEnableAE pointer for enable/disable information
   * @param [out] a_pOutLen pointer for output size information
   */
  int32_t CCTOPAEGetEnableInfo(uint32_t sensor_idx,
                               int32_t* a_pEnableAE,
                               uint32_t* a_pOutLen);
  /**
   * @brief set AE scene mode information
   * @param [out] a_AEScene value
   */
  int32_t CCTOPAESetAEScene(uint32_t sensor_idx, int32_t a_AEScene);
  /**
   * @brief get AE scene mode information
   * @param [out] a_pAEScene pointer for change scene mode information
   * @param [out] a_pOutLen pointer for output size information
   */
  int32_t CCTOPAEGetAEScene(uint32_t sensor_idx,
                            int32_t* a_pAEScene,
                            uint32_t* a_pOutLen);
  /**
   * @brief set AE metering mode information
   * @param [in] a_AEMeteringMode AE metering mode
   */
  int32_t CCTOPAESetMeteringMode(uint32_t sensor_idx, int32_t a_AEMeteringMode);
  /**
   * @brief get AE exposure relative parameters
   * @param [in] a_pAEExpParamIn pointer don't input anything
   * @param [out] a_pAEExpParamOut pointer to output exposure relative
   * parameters
   * @param [out] a_pOutLen pointer for output size information
   */
  int32_t CCTOPAEGetExpParam(uint32_t sensor_idx,
                             void* a_pAEExpParamIn,
                             void* a_pAEExpParamOut,
                             uint32_t* a_pOutLen);
  /**
   * @brief get AE metering mode information
   * @param [out] a_pAEMEteringMode pointer for output metering mode value
   * @param [out] a_pOutLen pointer for output size information
   */
  int32_t CCTOPAEGetMeteringMode(uint32_t sensor_idx,
                                 int32_t* a_pAEMEteringMode,
                                 uint32_t* a_pOutLen);
  /**
   * @brief get current EV value
   * @param [out] a_pAECurrentEV pointer to output EV value
   * @param [out] a_pOutLen pointer for output size information
   */
  int32_t CCTOPAEGetCurrentEV(uint32_t sensor_idx,
                              int32_t* a_pAECurrentEV,
                              uint32_t* a_pOutLen);
  /**
   * @brief lock AE exposure setting
   */
  int32_t CCTOPAELockExpSetting(uint32_t sensor_idx);
  /**
   * @brief unlock AE exposure setting
   */
  int32_t CCTOPAEUnLockExpSetting(uint32_t sensor_idx);
  /**
   * @brief set AE capture parameters value
   * @param [in] a_pAEExpParam pointer to set capture parameters
   */
  int32_t CCTOSetCaptureParams(uint32_t sensor_idx, void* a_pAEExpParam);
  /**
   * @brief get AE capture parameters value
   * @param [in] a_pAEExpParam pointer to output capture parameters
   */
  int32_t CCTOGetCaptureParams(uint32_t sensor_idx, void* a_pAEExpParam);
  /**
   * @brief set AE statistics ptr info
   */
  MRESULT setAEStatPtr(uint32_t sensor_idx, void* pAEStatBuf);
  /**
   * @brief AE general interface
   * @param [in] ctrl_enum enum to underlying function
   * @param [in] ctrl_in pointer to input ae_Group
   * @param [in] size_in size of input ae_Group
   * @param [out] ctrl_out pointer to output ae_Group
   * @param [out] size_out size fo output ae_Group
   */
  int32_t SendAECtrl_V2(eAECtrl ctrl_enum,
                        void* ctrl_in, int size_in,
                        void* ctrl_out, int size_out);
};

typedef struct ae_Unit {
    int type;
    void *data;
    int size;
} ae_Unit;

typedef struct ae_Group {
    int number;
    ae_Unit *units;
} ae_Group;

#endif  // AAA_COMMON_AE_MGR_INCLUDE_AE_MGR_IF_H_
