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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef AAA_COMMON_INCLUDE_AAA_MGR_PUBLIC_IF_H_
#define AAA_COMMON_INCLUDE_AAA_MGR_PUBLIC_IF_H_

#include <mtkcam-interfaces/aaa/ae/ae_param.h>
#include <ae_plinetable.h>

// #include <camsys/mtk_cam_3a_user.h>
#include <camsys/mtk_cam_metabuf.h>
#include <dbg_aaa_param.h>
#include <dbg_ae_param.h>
#include <../../libcamera_3a/libaf_v2_lib/lib3a.af.core/v2_0/include/dbg_af_param.h>
#include <include/stt_mgr_public_if.h>
#include <include/awb_mgr_public_if.h>
#include <include/ai3a_mgr_public_if.h>

#include <mtkcam-core/aaahal/ae_mgr/ae_flow_params.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>
#include <mtkcam-interfaces/def/BuiltinTypes.h>

#include <mgr_3a_adapter/MgrOutputCtrl.h>
#include <mgr_3a_adapter/SttMgrOutputCtrl.h>
#include <mtkcam-interfaces/def/ImageFormat.h>
#include <mtkcam-interfaces/def/UITypes.h>

#include <stdint.h>
#include <string>
#include <vector>

//--- Subject info ---//
typedef enum {
  OB_TYPE_DEFAULT = 0,
  OB_TYPE_PORTRAIT,
  OB_TYPE_PET,
  // TBD
} OBJECT_TYPE_ENUM;

typedef enum {
  OB_EXT_DEFAULT = 0,  // default no extend(ex: all type except Face)
  OB_EXT_LEFT,         // extend left      (ex: Face @ 45 < rip < 135)
  OB_EXT_TOP,          // extend top       (ex: Face @ 135 < rip || rip < -135)
  OB_EXT_RIGHT,        // extend right     (ex: Face @ -135 < rip < -45)
  OB_EXT_BOTTOM,       // extend bottom    (ex: Face @ -45 < rip < 45)
} OBJECT_EXTEND_ENUM;

typedef enum {
  OB_SPEED_DEFAULT = 0,  // default as neutral
  OB_SPEED_1,            // slow             (ex: Baby/Flower)
  OB_SPEED_2,            // neutral          (ex: Face/Portrait/Other)
  OB_SPEED_3,            // fast             (ex: Pet)
} OBJECT_SPEED_ENUM;

typedef enum {
  OB_DIST_DEFAULT = 0,  // default as neutral
  OB_DIST_1,            // near             (ex: Baby/Flower)
  OB_DIST_2,            // neutral          (ex: Face/Pet/Other)
  OB_DIST_3,            // far              (ex: Portrait/Landscape)
} OBJECT_DISTANCE_ENUM;

typedef enum {
  SUBJECT_SRC_DEFAULT = 0,
  SUBJECT_SRC_OT_MTK,    // Object detect from MTK OT
  SUBJECT_SRC_OT_3RD,    // Object detect from 3rd OT (customer used)
  SUBJECT_SRC_FG_MDPD,   // DepthMap foreground from Multi-depth PD
  SUBJECT_SRC_FG_BOKEH,  // DepthMap foreground from Bokeh
} SUBJECT_SRC_ENUM;

struct SubJectInfo_T {
  bool detected;     // subject detected
  int32_t left;      // subject coordinate in tg
  int32_t top;       // subject coordinate in tg
  int32_t right;     // subject coordinate in tg
  int32_t bottom;    // subject coordinate in tg
  float confidence;  // subject roi conf. (range: 0 ~ 1)

  SUBJECT_SRC_ENUM src_module;

  // property from Object-based OT source
  OBJECT_TYPE_ENUM ob_type;
  OBJECT_EXTEND_ENUM ob_extend;
  OBJECT_SPEED_ENUM ob_speed;
  OBJECT_DISTANCE_ENUM ob_distance;

  // property from Depth-based FG source
  int32_t dp_position;    // (range: AF dac)
  int32_t dp_confidence;  // (range: 0 ~ 100)
  uint32_t dp_mapinfo[8];  // map ptr
  uint32_t dp_mapsize;    // map size
  uint32_t dp_map_w;      // map width
  uint32_t dp_map_h;      // map height
  int32_t dp_map_left;    // map coordinate in tg
  int32_t dp_map_right;   // map coordinate in tg
  int32_t dp_map_top;     // map coordinate in tg
  int32_t dp_map_bottom;  // map coordinate in tg

  SubJectInfo_T()
      : detected(false),
        left(0),
        top(0),
        right(0),
        bottom(0),
        confidence(0.0),
        src_module(SUBJECT_SRC_DEFAULT),
        ob_type(OB_TYPE_DEFAULT),
        ob_extend(OB_EXT_DEFAULT),
        ob_speed(OB_SPEED_DEFAULT),
        ob_distance(OB_DIST_DEFAULT),
        dp_position(0),
        dp_confidence(0),
        dp_mapsize(0),
        dp_map_w(0),
        dp_map_h(0),
        dp_map_left(0),
        dp_map_right(0),
        dp_map_top(0),
        dp_map_bottom(0) {}
};

struct ae_static_info {};
// ---AE--- //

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
  // Flicker
  MINT32 i4FlickerSrcSelect;
  MINT32 i4FlickerEnableDetection;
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

struct ae_output_info {
  ae_output_isp_info_t ae_output_isp_info;
  AE_UPDATE_INFO_T ae_update_info;
  ae_exposure_setting_table ae_exp_table;
  ae_calculation_setting_table ae_calc_table;
  AE_SENSOR_PARAM_T sensor_param;
  // stat config of RGB channel
  mtk_cam_uapi_ae_param ae_stat_config;
  AE_AAHO_RATIO_CFG_T ae_stat_ratio_config;
  uint32_t hist_le_se_output_bin;
  AE_DEBUG_INFO_T exif_debug_info;
  AE_DEBUG_DATA_T exif_debug_data;
  uint32_t ae_meter_mode;  // Exposure metering mode
  uint32_t ae_exp_bias;    // Exposure index*10
  uint32_t is_iris_need_switch;
  uint32_t iris_target_step;
  int32_t ev_index;
  uint8_t ae_enable;
  uint8_t test_pattern_mode;
  void* p_ae_alg_data;
  int32_t ae_alg_data_size;
  AEZOOM_WINDOW_T ae_zoom_win;
  AEAAO_WINDOW_T ae_aao_win;
  std::array<uint32_t, 256> pipe_info;
  uint64_t dummy_exposure_ns;
  uint64_t dummy_exposure_line;

  /* members of W channel, added from ISP7S */
  mtk_cam_uapi_ae_param ae_stat_config_w;
  ae_exposure_setting_table ae_exp_table_w;
  ae_calculation_setting_table ae_calc_table_w;

  /* members of customization */
  void* ae_output_info_custom = nullptr;
};

struct ae_output_ctrl : public MgrOutputCtrl<ae_output_info,
                                             AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "AE"; }
};

struct lsc_sl2_info_t {
  uint32_t i4CenterX;
  uint32_t i4CenterY;
  uint32_t i4R0;
  uint32_t i4R1;
  uint32_t i4R2;
  uint32_t i4Gain0;
  uint32_t i4Gain1;
  uint32_t i4Gain2;
  uint32_t i4Gain3;
  uint32_t i4Gain4;
  uint32_t i4SetZero;
};

struct lsc_isp_info_t {
  bool lscOnOff;
  bool tsfOnOff;
  lsc_sl2_info_t sl2_info;
  uint32_t tsfs_gain;
  uint32_t lscApiMode;
  uint32_t flash_type;
  uint32_t flash_status;
  uint32_t buf_flash_status;
  uint32_t u4AvgY;
  uint32_t u4LuxValue_x10000;
  bool bAELock;
  int32_t focus_range_mac;
  int32_t focus_range_inf;
  int32_t zoom_range_tele;
  int32_t zoom_range_wide;
  int32_t focus_position;
  int32_t zoom_position;
  int32_t gyroData[3];
  uint32_t resultGainTable[1156];
  int32_t orientation;
};

//--- AI3A ---//
/*
struct rrzcfg_t {
  NSCam::MSize dst_size;   // w/h of out image which's on dram
  NSCam::MRect crop_rect;  // crop image in TG coordinate axis(before scaler)
};
*/

struct ai3a_static_info {
  int32_t ai3a_enable;
  NSCam::EImageFormat ai3ao_format;
  int32_t ai3ao_depth;
  int32_t aiseg_width;
  int32_t aiseg_height;
  int32_t aiseg_stride_size;
};

struct sensor_flicker_result {
  uint8_t flicker_status;
  uint8_t flicker_confidence;
  uint16_t flicker_frequency;
  uint8_t flicker_ac_dc_ratio_x100;
  uint8_t flicker_secondary_result_enable;
  uint8_t flicker_status_secondary;
  uint8_t flicker_confidence_secondary;
  uint16_t flicker_frequency_secondary;
};

struct flicker_static_info {};
//--- Flicker ---//
typedef enum {
  FLK_DETECT_UNSUPPORTED = -1,
  FLK_DETECT_NONE,
  FLK_DETECT_50HZ,
  FLK_DETECT_60HZ,
  FLK_DETECT_NUM
} FLK_DETECT_REUSLT_T;

struct flicker_output_info {
  uint8_t flickerEnable;
  uint8_t flickerEnable_w;
  FLK_DETECT_REUSLT_T flickerState;
  int32_t flickerFrameRateActive;
  int32_t flickerScore50;
  int32_t flickerScore60;
  int32_t flickerScoreActive;
  mtk_cam_uapi_flk_param flk_stat_config;
  int32_t sensorModeChange;
  sensor_flicker_result flicker_sensor_result;
  bool als_enable;
  bool flicker_sensor_enable;
  uint64_t SensorPixelClkFreq;
  uint32_t PixelsInLine;
  int32_t skipFrame;
  int32_t TgWidthReal;
  int32_t TgHeightReal;

  // Custom output, defined in flicker_custom.h
  void* flicker_output_info_custom = nullptr;  // flicker_output_info_custom_t
};

struct flicker_output_ctrl : public MgrOutputCtrl<flicker_output_info,
                                                  AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "Flicker"; }
};

//--- IR ---//
typedef enum {
  IR_STATUS_DAY = 0,
  IR_STATUS_NIGHT
} IR_STATUS_T;  // Send to IR driver

typedef enum { ISP_COLOR = 0, ISP_MONO } ISP_MODE_T;  // Send to ISP

struct ir_isp_info_t {
  ISP_MODE_T isp_mode;
};

struct ir_output_info {
  IR_STATUS_T ir_status;
  ir_isp_info_t ir_isp_info;
  void* ir_output_info_custom = nullptr;
};
struct ir_output_ctrl : public MgrOutputCtrl<ir_output_info,
                                             AAA_OUTPUT_CTRL_SIZE> {
  virtual std::string GetModuleName() const { return "IR"; }
};

#endif  // AAA_COMMON_INCLUDE_AAA_MGR_PUBLIC_IF_H_
