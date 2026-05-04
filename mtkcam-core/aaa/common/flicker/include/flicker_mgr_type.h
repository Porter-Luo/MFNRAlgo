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
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ************************************************************************************************/

#ifndef AAA_COMMON_FLICKER_INCLUDE_FLICKER_MGR_TYPE_H_
#define AAA_COMMON_FLICKER_INCLUDE_FLICKER_MGR_TYPE_H_

#include <camera_custom_flicker_para.h>
#include <cstdint>

/***********************************************************
 * Types
 **********************************************************/
#define HAL_FLICKER_AUTO_50HZ 50
#define HAL_FLICKER_AUTO_60HZ 60
#define HAL_FLICKER_AUTO_BOTH 0
#define FLK_SENSOR_SCENARIO_ID_MAX 30
#define FLK_SENSOR_SCENARIO_ID_NORMAL_PREVIEW   0
#define FLK_SENSOR_SCENARIO_ID_NORMAL_VIDEO     1
#define FLK_SENSOR_SCENARIO_ID_NORMAL_CAPTURE   2
#define FLK_SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO  3
#define FLK_SENSOR_SCENARIO_ID_SLIM_VIDEO       4
#define FLK_SENSOR_SCENARIO_ID_CUSTOM1          5
#define FLK_SENSOR_SCENARIO_ID_CUSTOM2          6
#define FLK_SENSOR_SCENARIO_ID_CUSTOM3          7
#define FLK_SENSOR_SCENARIO_ID_CUSTOM4          8
#define FLK_SENSOR_SCENARIO_ID_CUSTOM5          9


typedef void MVOID;

typedef enum _EFLKSensorType {
  FLK_SENSOR_TYPE_NORMAL = 0,
  FLK_SENSOR_TYPE_3EXPO = 1
} EFLKSensorType;

typedef enum _EFLKDecreaseFrameRateType {
  FLK_DECREASE_FRAMERATE_TYPE_ALWAYS = 0,
  FLK_DECREASE_FRAMERATE_TYPE_DYNAMIC = 1
} EFLKDecreaseFrameRateType;

typedef enum {
  FLKMGR_THREAD_CREATE = 0,
  FLKMGR_THREAD_CLOSE = 1
} EFLKMgrThread;

typedef enum {
  FLK_AE_TARGET_NORMAL,
  FLK_AE_TARGET_IVHDR,
  FLK_AE_TARGET_MVHDR,
  FLK_AE_TARGET_ZVHDR,
  FLK_AE_TARGET_LE_FIX,
  FLK_AE_TARGET_SE_FIX,
  FLK_AE_TARGET_4CELL_MVHDR,
  FLK_AE_TARGET_MSTREAM_VHDR,
  FLK_AE_TARGET_MSTREAM_RTO1X_VHDR,
  FLK_AE_TARGET_STAGGER_2EXP,
  FLK_AE_TARGET_STAGGER_3EXP,
} FLK_AE_TARGET_MODE;

typedef enum _EFLKAntibandingMode {
  FLK_ANTIBANDING_MODE_OFF,
  FLK_ANTIBANDING_MODE_50HZ,
  FLK_ANTIBANDING_MODE_60HZ,
  FLK_ANTIBANDING_MODE_AUTO
} EFLKAntibandingMode;

typedef enum {
  FLK_DETECTION_UNSUPPORTED = -1,
  FLK_DETECTION_NONE,
  FLK_DETECTION_50HZ,
  FLK_DETECTION_60HZ,
  FLK_DETECTION_NUM
} FLK_DETECT_REUSLT;

struct flk_stat_config {
  uint32_t input_bit_sel;
  uint32_t offset_x;
  uint32_t offset_y;
  uint32_t crop_x;
  uint32_t crop_y;
  uint32_t num_x;
  uint32_t num_y;
  uint32_t sgg_val[8];
  uint32_t noise_thr;
  uint32_t saturate_thr;
};

struct FLKFuncPtr {
  int64_t (*PropertyGet)(const char* key,
                         int64_t value);
  int32_t (*PropertySet)(const char* key,
                         const char* value);
  void (*LogOut)(int32_t level, const char* tag,
                 const char* str);
  int32_t (*GetPara)(uint32_t sensor_id, int32_t sensor_type,
    int32_t sensor_mode, int32_t bin_ratio, FLICKER_CUST_PARA*** buf);
  int policy;
  int priority;
  bool (*setThreadPriority)(int policy, int priority);
  bool (*getThreadPriority)(int& policy, int& priority);
  uint8_t SensorModeNum;
};

struct sensor_flk_result {
  uint8_t flicker_status;
  uint8_t flicker_confidence;
  uint16_t flicker_frequency;
  uint8_t flicker_ac_dc_ratio_x100;
  uint8_t flicker_secondary_result_enable;
  uint8_t flicker_status_secondary;
  uint8_t flicker_confidence_secondary;
  uint16_t flicker_frequency_secondary;
};

struct flk_hw_param {
  int32_t input_bit_sel;
  int32_t offset_y;
  int32_t crop_y;
  int32_t sgg_val[8];
  int32_t noise_thr;
  int32_t saturate_thr;
  int32_t hdr_flk_src;
};

struct flk_output_info {
  uint8_t flickerEnable;
  uint8_t flickerEnable_w;
  FLK_DETECT_REUSLT flickerState;
  int32_t flickerFrameRateActive;
  int32_t flickerScore50;
  int32_t flickerScore60;
  int32_t flickerScoreActive;
  flk_hw_param flk_stat_config;
  int32_t sensorModeChange;
  sensor_flk_result flicker_sensor_result;
  bool als_enable;
  bool flicker_sensor_enable;
  uint64_t SensorPixelClkFreq;
  uint32_t PixelsInLine;
};

#endif  // AAA_COMMON_FLICKER_INCLUDE_FLICKER_MGR_TYPE_H_
