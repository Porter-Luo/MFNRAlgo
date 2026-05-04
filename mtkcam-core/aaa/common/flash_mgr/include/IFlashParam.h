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


#ifndef AAA_COMMON_FLASH_MGR_INCLUDE_IFLASHPARAM_H_
#define AAA_COMMON_FLASH_MGR_INCLUDE_IFLASHPARAM_H_

#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>
#include <ae_plinetable.h>
// #include <dbg_aaa_param.h>
#include <../../libcamera_3a/libflash_v2_lib/lib3a.flash/include/dbg_flash_param.h>

#define FLASH_FLICKER_AUTO_50HZ 50
#define FLASH_FLICKER_AUTO_60HZ 60
#define FLASH_FLICKER_AUTO_BOTH 0

// from dbg_aaa_param.h
#define FLASH_DEBUG_FLASH_MODULE_ID       0x6004

#define FLASHTAG(module_id, tag, line_keep)   \
( (int32_t)                                  \
  ((uint32_t)(0x00000000) |                  \
    (uint32_t)((module_id & 0xff) << 24) |    \
    (uint32_t)((line_keep & 0x01) << 23) |    \
    (uint32_t)(tag & 0xffff))                 \
)

struct flash_awb_gain_t {
  int32_t i4R;  // R gain
  int32_t i4G;  // G gain
  int32_t i4B;  // B gain
};

struct flash_static_info {};
//--- Flash ---//
/** flash capture reply */
typedef struct {
  int32_t isMainFlash;  // isFlashOnCapture
  int32_t isPreFlash;   // isNeedFiringFlash
  int32_t panelRgb;     // getPanelRgb
  int32_t inCharge;     // getInCharge
  int32_t flashMode;    // getFlashMode
  int32_t flashAlgoVersion;
} flash_cap_rep;

typedef struct {
  int32_t nextIso;
  int32_t nextIsFlash;
  int32_t nextExpTime;
  int32_t nextAfeGain;
  int32_t nextIspGain;
  int32_t nextDuty;
  int32_t isEnd;
  int32_t isCurFlashOn;
  int32_t flashAwbWeight;
} flash_exe_rep;

/** strobe hal scenario */
typedef enum {
  FLASH_SCENARIO_TORCH,
  FLASH_SCENARIO_VIDEO_TORCH,
  FLASH_SCENARIO_AF_LAMP,
  FLASH_SCENARIO_PRE_FLASH,
  FLASH_SCENARIO_MAIN_FLASH,
  FLASH_SCENARIO_MAIN_FLASH_MAX,
  FLASH_SCENARIO_LOW_POWER,
  FLASH_SCENARIO_NUM,
} FLASH_SCENARIO_ENUM;

typedef struct {
  FLASH_SCENARIO_ENUM scenario;
  int32_t enable;
  int32_t duty;
  int32_t dutyLt;
  int32_t timeout;
  int32_t timeoutLt;
  int32_t setDuty;
  int32_t setOnOff;
  int32_t setCharger;
  int32_t setPreOn;
  int32_t setInCharge;
  int32_t hardwareChannelEn;
} flash_driver_setting;

typedef struct {
  int32_t exp;
  int32_t afe;
  int32_t isp;
} flash_exp_para;

#define FLASH_NUMBER_OF_AI_FRAME 4
#define FLASH_MAX_SIZE_OF_AAO 32 * 24

typedef struct {
  int32_t updatePreviewParams;
  int32_t updateCaptureParams;
  flash_exp_para expPara;
  ae_exposure_setting_table expTable;
  ae_exposure_setting_table slowSyncExpTable;
  ae_exposure_setting_table aiFlashExpTable;
  int32_t preflashSpeedUpEV_x1000;
  bool flash_bv_trigger;
  uint32_t padding_sensor_line;
  uint64_t padding_sensor_exp;
} flash_ae_setting;

typedef struct {
  int32_t isNeedSetSensor;
  int32_t exp;
  int32_t afe;
} flash_sensor_setting;

typedef struct {
  int32_t duty;
  int32_t dutyLt;
} flash_duty_setting;

typedef struct {
  int32_t fg_y[FLASH_NUMBER_OF_AI_FRAME];  // MTK_FLASH_FG_Y
  int32_t bg_y[FLASH_NUMBER_OF_AI_FRAME];  // MTK_FLASH_BG_Y
  int32_t nf_map[FLASH_MAX_SIZE_OF_AAO];   // MTK_FLASH_NF_MAP
  int32_t pf_map[FLASH_MAX_SIZE_OF_AAO];   // MTK_FLASH_PF_MAP
  int32_t pv_exp;  // us
  int32_t pv_afe;
  int32_t pv_isp;
} flash_mdla_info;

typedef struct {
  bool cali_flash_en;
  int32_t flash_cali_state;
  int32_t flash_cali_result;
} flash_cali_info;

typedef struct {
  int32_t updatePreviewParams;
  int32_t updateCaptureParams;
  int32_t updateAiPreviewParams;
  int32_t updateAiCaptureParams;
  flash_awb_gain_t flash_awb_gain;
  flash_awb_gain_t ai_flash_awb_gain;
  int32_t debug_info[39];
} flash_awb_setting;

typedef struct {
  uint32_t flashEnable;
  uint32_t flashMode;
  uint32_t flashPulseNumber;
  uint32_t flashOffset;
  uint32_t flashHighWidth;
  uint32_t flashLowWidth;
  uint32_t flashlightId;
} flash_tg_setting;

typedef struct flash_output_info {
  flash_cap_rep capRep;
  flash_exe_rep exeRep;
  flash_driver_setting driverSetting;
  flash_ae_setting aeSetting;
  flash_sensor_setting sensorSetting;
  flash_duty_setting dutySetting[FLASH_SCENARIO_NUM];
  FLASH_DEBUG_INFO_T exif_debug_info;
  flash_mdla_info mdla_info;
  flash_cali_info caliInfo;
  flash_awb_setting awbSetting;
  flash_tg_setting tgSetting;
  flash_driver_setting aiFlashDriverSetting;

  void* flash_output_info_custom = nullptr;
} flash_output_info;


#endif  // AAA_COMMON_FLASH_MGR_INCLUDE_IFLASHPARAM_H_
