/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef AAA_COMMON_AE_MGR_AE_MGR_PARAM_H_
#define AAA_COMMON_AE_MGR_AE_MGR_PARAM_H_

#include <stdint.h>

#ifndef E_AE_UNSUPPORT_MODE
#define E_AE_UNSUPPORT_MODE -1
#endif

#ifndef E_AE_PARAMETER_ERROR
#define E_AE_PARAMETER_ERROR -2
#endif

#ifndef E_AE_NULL_AE_TABLE
#define E_AE_NULL_AE_TABLE -3
#endif

#define EMLongestExp 500000
// define g/gyro info
#define SENSOR_ACCE_POLLING_MS 20
#define SENSOR_GYRO_POLLING_MS 20
#define SENSOR_LIGHT_POLLING_MS 20

#define SENSOR_ACCE_SCALE 100
#define SENSOR_GYRO_SCALE 100

#define MAX_3A_REGIONS_COUNT 9

typedef enum {
  INIT_TIMING,
  UNINIT_TIMING,
  GET_INIT_SETTING_TIMING,
  START_TIMING,
  STOP_TIMING
} AE_CONTROL_TIMING_T;

typedef enum {
  PREVIEW_PLINE_TABLE,
  CAPTURE_PLINE_TABLE,
  CUSTOM_PLINE_TABLE,
} AE_GETEXP_TYPE_T;

typedef enum {
  /* general flow state */
  AE_FLOW_STATE_INIT = -1,
  AE_FLOW_STATE_PREVIEW = 0,
  AE_FLOW_STATE_PRECAP,
  AE_FLOW_STATE_CAPTURE,
  AE_FLOW_STATE_MANUAL
} AE_FLOW_STATE_T;

typedef enum {
  AE_FLOW_OPTION_NONE = 0x0,
  AE_FLOW_OPTION_BACKUP = 0x1,
  AE_FLOW_OPTION_RESTORE = 0x2,
  AE_FLOW_OPTION_POSTCAP = 0x4
} AE_FLOW_OPTION_T;

typedef enum {
  AE_MGR_STATE_INIT = 0,
  AE_MGR_STATE_DOPVAE,
  AE_MGR_STATE_DOAFAE,
  AE_MGR_STATE_DOPRECAPAE,
  AE_MGR_STATE_DOCAPAE,
  AE_MGR_STATE_DOBACKUPAE,
  AE_MGR_STATE_DORESTOREAE,
  AE_MGR_STATE_STROBE,
  AE_MGR_STATE_MAXIMUM
} AE_MGR_STATE_ENUM;

typedef enum {
  E_RTV_AE_INVALID = 200,
  E_RTV_AE_SHUTTER = 201,
  E_RTV_AE_ISO = 202,
  E_RTV_AE_LV = 203,
  E_RTV_AE_STATE = 204,
  E_RTV_AE_SCENARIO_MODE = 205,
  E_RTV_AE_CWV = 206,
  E_RTV_AE_INDEXF = 207,
  E_RTV_AE_STABLE = 208,
  E_RTV_AE_FACE_NUM = 209,
  E_RTV_AE_FACE_TARGET = 210,
  E_RTV_AE_FINAL_TARGET = 211,
  E_RTV_AE_AVGY = 212,
  E_RTV_AE_PRE_PLINE = 213,
  E_RTV_AE_CAP_PLINE = 214,
  E_RTV_AE_HDR_RATIO = 215,
  E_RTV_AE_MAGIC_NUM = 216,
  E_RTV_AE_AIS2_SHUTTER = 217,
  E_RTV_AE_AIS2_ISO = 218,
  E_RTV_AE_AIS2_MIP = 219,
  E_RTV_AE_AIS2_FDMIP = 220,
  E_RTV_AE_AIS2_GYROMIP = 221,
  E_RTV_AE_AIS2_MEMIP = 222,
  E_RTV_AE_ANALOG_GAIN = 223,
  E_RTV_AE_DIGITAL_GAIN = 224,
  E_RTV_AE_HDR_ISO = 225,
  E_RTV_AE_ENUM_INDEX_MAX,  // the total number of possible rtv info.
} RTV_AE_ENUM_INDEX;

typedef enum { APAELOCK = 1, AFAELOCK } AE_LOCK_TYPE_T;

typedef enum {
  UPDATE_QUEUE_ONLY = 0x1,
  UPDATE_SETTING_ONLY = 0x2,
  UPDATE_QUEUE_AND_SETTING = 0x3
} UPDATE_AE_SETTING_TYPE;

typedef struct {
  bool bNeedResetIndex;
  int32_t i4ResetEvIndex_x1000;
  int32_t i4ResetEvComp;
} AE_RESET_INDEX_SETTING;

typedef struct {
  int i4RequestNumSkipCalc;
  int i4RequestNumSkipSyncCalc;
} AE_SKIP_CALC_MECHANISM;

typedef enum {
  /* AE pline change */
  AE_PLINE_CHANGE_FOR_ALGO = 1,
  AE_PLINE_CHANGE_FOR_PIPE = 2,
  AE_PLINE_CHANGE_FOR_MAX
} AE_PLINE_CHANGE_FOR_T;

typedef enum {
  /* AE pline change */
  AE_PLINE_CHANGE_BY_DBKEY = 1,
  AE_PLINE_CHANGE_BY_MANUAL = 2,
  AE_PLINE_CHANGE_BY_MAX
} AE_PLINE_CHANGE_BY_T;

typedef enum {
  UPDATE_AE_INFO_FROM_NORMAL = 0,
  UPDATE_AE_INFO_FROM_SEAMLESS = 1,
  UPDATE_AE_INFO_FROM_AESYNC = 2,
  UPDATE_AE_INFO_FROM_MAX
} UPDATE_AE_INFO_FROM;

typedef enum {
  CLEAR_ALL,
  CLEAR_PERFRAME
} BUF_CLEAR_TYPE_T;

typedef enum {
  AE_METERING_BEGIN = 0,
  AE_METERING_MODE_CENTER_WEIGHT = AE_METERING_BEGIN,
  AE_METERING_MODE_SOPT,
  AE_METERING_MODE_AVERAGE,
  NUM_OF_AE_METER
} AE_METERING_T;

// copied from aaa_mgr_public_if.h
struct AE_VHDRReconfigInfo_T {
  // Exp/ISO info
  MUINT32 u4Dr_Ratio;  // dynamic range
  // ae info
  MINT32 i4BVvalue;
  MUINT32 u4ConvergeState;
  // sensor info
  MUINT32 u4BinSumRatio;
  // flicker info
  MBOOL bIsFlickerActive;
  MINT32 i4Flicker50HzScore;
  MINT32 i4Flicker60HzScore;
  MINT32 i4FlickerResult;
  MINT32 i4DeFlicker;
  MINT32 i4FlickerFrequency;
  // seamless smooth
  MINT32 i4AESeamlessSmoothResult;
  // seamless next Exp/ISO info
  MUINT32 u4NextLEExpo;
  MUINT32 u4NextLE_Real_ISO;
  MUINT32 u4NextMEExpo;
  MUINT32 u4NextME_Real_ISO;
  MUINT32 u4NextSEExpo;
  MUINT32 u4NextSE_Real_ISO;
  MUINT32 u4NextVSEExpo;
  MUINT32 u4NextVSE_Real_ISO;
  // seamless nvram para
  MINT32* seam_tun_para;
  MINT32 i4CurExpNum;
};

// Update other per-frame infomation
struct AE_UPDATE_INFO_T {
  AE_VHDRReconfigInfo_T ae_vhdr_reconfig_info;
  bool bAEOutputValid;
  bool bEnableRAFastConverge;
  bool TgCtrlRight;
  bool bAELock;
  bool bAPAELock;
  bool bIsNeedUpdateCPUstatus;
  MUINT32 pu4AEBlock[AE_BLOCK_NO_T][AE_BLOCK_NO_T];
  MUINT16 u4AvgY;
  MINT32 i4AECurrentEV_x1000;

  MINT32 i4DeltaBV;
  MUINT32 u4AECondition;
  MUINT16 u2FrameRate_x10;
  MINT16 i2AEFaceDiffIndex;
  MINT32 i4AEMode;
  MINT32 i4AEState;
  MINT32 i4BVvalue_x10;
  MINT32 i4AOECompLVvalue;
  MUINT32 u4ExposureMode;  // 0: exposure time, 1: exposure line
  uint64_t u8FrameDuration_ns;
  MUINT32 u4LuxValue_x10000;
  bool Bflkcal;
  MUINT32 u4BLProbability;
  MINT32 i4FDEVdiff_prv;
  MINT32 i4TouchEVdiff;
  MINT32 i4EVbarEVdiff;
  bool bIsNeedDropFrame;  // m-stream error handling
  bool bIsAESkip;

  // Flash
  uint32_t u4Device_max_gain;
  uint32_t u4Device_mini_iso;
  ae_pline_anchor_table rPrvAEPlineTable;
  // AF
  bool bAEStable;
  bool bAEScenarioChange;
  bool bLVChangeTooMuch;
  MINT32 i4AETargetEVDiff_x1000;
  MINT32 i4IsAENeedConverge;
  // SAT
  bool bDisplayInvalid;
  // AIMUB
  bool bIsAutoDetHDR;  // 1:on, 0:off
  bool bIsZslSuggestion;
  int32_t i4AEComp_x1000;
  // AWB
  uint32_t u4MidToneGain;
  // dummy info
  bool bIsDummyRequest;
};

struct AE_PERFRAME_INFO_T {
  ae_output_isp_info_t rAEISPInfo;
  AE_UPDATE_INFO_T rAEUpdateInfo;
  ae_exposure_setting_table ae_exp_table;
  ae_exposure_setting_table ae_exp_table_w;
  ae_calculation_setting_table ae_calc_table;
  ae_calculation_setting_table ae_calc_table_w;
};

#define ISP_GAIN_DELAY_OFFSET 2
#define INIT_WOF_WAIT_CYCLE 5
#define PV_CWVY_FLOOR 30
#define PV_CWVY_CEILING 200
#define INIT_WAIT_FD_SKIP_AE 0
#define MAX_AE_SETTING_NUM 4
#define FILE_NAME_SIZE 256

// Adb Manual  ISO speed Max
#define MAX_ADB_ISO_VALUE 12800

// define 4-cell AE parameter mode
#define FOUR_CELL_ADD_SHUTTER 1

#define MIN_MANUAL_EXP_VALUE 100000  // 0.1ms
#define MAX_MANUAL_EXP_VALUE 40000000  // 40 ms
#define MIN_MANUAL_ISO_VALUE 1000    // ISO100

#define MTK_CAM_UAPI_ROI_MAP_BLK_NUM (128*128)
// from aaa_mgr_public_if.h
#define AIFA_MAX_FD_SUPPORT 3
// from dbg_aaa_param.h
#define AAA_DEBUG_AE_MODULE_ID 0x6001

typedef struct MPParam {
    int MinFps;
    int MaxFps;
    int SensorMode;
    int SceneMode;
    int FixISOSpeed;
    int64_t FixShutter;
    int MaxISOSpeed;
    int64_t MaxShutter;
    MPParam(): MinFps(0), MaxFps(0), SensorMode(0), SceneMode(0),
               FixISOSpeed(0), FixShutter(0), MaxISOSpeed(0), MaxShutter(0) {}
    MPParam(int minFps, int maxFps, int sensorMode, int sceneMode,
            int isoMode, int64_t shutter, int maxIso, int64_t maxShutter)
    : MinFps(minFps)
    , MaxFps(maxFps)
    , SensorMode(sensorMode)
    , SceneMode(sceneMode)
    , FixISOSpeed(isoMode)
    , FixShutter(shutter)
    , MaxISOSpeed(maxIso)
    , MaxShutter(maxShutter)
    {}
} ManualPlineParam;

namespace NSAeMgr {
  typedef enum {
    ESensorDev_None       = 0x00,
    ESensorDev_Main       = 0x01,
    ESensorDev_Sub        = 0x02,
    ESensorDev_MainSecond = 0x04,
    ESensorDev_Main3D     = 0x05,
    ESensorDev_SubSecond  = 0x08,
    ESensorDev_MainThird  = 0x10,
    ESensorDev_MainFourth = 0x20
  } ESensorDev_T;
};  // namespace NSAeMgr

#endif  // AAA_COMMON_AE_MGR_AE_MGR_PARAM_H_
