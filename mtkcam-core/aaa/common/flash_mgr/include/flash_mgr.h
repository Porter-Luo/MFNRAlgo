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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef AAA_COMMON_FLASH_MGR_INCLUDE_FLASH_MGR_H_
#define AAA_COMMON_FLASH_MGR_INCLUDE_FLASH_MGR_H_

#include <camera_custom_flash_nvram.h>
#include <camera_flash_algo_tuning.h>
// #include <aaa_flash_public_if.h>
#include <IFlashParam.h>

#include <vector>

typedef enum {
  FlashCtrl_Init,
  FlashCtrl_Uninit,
  FlashCtrl_Start,
  FlashCtrl_Stop,
  FlashCtrl_Config,
  FlashCtrl_LightWeightReConfig,
  FlashCtrl_SetParam,
  FlashCtrl_DoPreCalc,
  FlashCtrl_DoCalc,
  FlashCtrl_GetResult,
} eFlashCtrl;

enum {
  e_SpModeNormal,
  e_SpModeUserExp,
};

enum {
  kPreflashOff,
  kPreflashOn,
  kPreflashChangeToOff
};

enum {
  kMainFlashDefault,
  kMainFlash,
  kMainFlashEnd,
  kAiMainFlash,
  kAiMainFlashEnd
};

/** panel flash status */
enum {
  e_noflash,
  e_preflash,
  e_mainflash,
};

/** flash algo version */
typedef enum {
  FLASH_AE_V20 = 2,
  FLASH_AE_V30,
} FLASH_ALGO_VERSION_ENUM;

typedef struct {
  int32_t (*PropertyGet)(const char* key,
                         int32_t value);
  int32_t (*PropertySet)(const char* key,
                         const char* value);
  void (*LogOut)(int32_t level, const char* tag,
                 const char* str);
  int32_t level;
} flash_util_ptr;

/**
 * It's the interface with 3A flow for input data structure.
 * Only used by "doPfOneFrame()" currently.
 */
typedef struct {
  const void* staBuf;
  int32_t staX;
  int32_t staY;
  int32_t flickerMode;
  AWB_GAIN_T NonPreferencePrvAWBGain;
  AWB_GAIN_T PreferencePrvAWBGain;
  int32_t debug_info[39];
  int32_t i4AWBCCT;
  int32_t lv;
  const char *db_path;
} flash_exe_para;

typedef struct {
  int32_t rect[4];
} flash_face;

/* maximum face number*/
#define FLASH_FACE_MAX_NUM 15

typedef struct {
  int32_t number_of_faces;
  flash_face faces[FLASH_FACE_MAX_NUM];
  flash_face faces_origin[FLASH_FACE_MAX_NUM];
} flash_face_metadata;

/** flash capture */
typedef struct {
  int32_t digRatio;  // digial zoom ratio (from API) setDigZoom
  int32_t evIndex;   //  setEvComp
  float evStep;      // EV compensation (from API) setEvComp
  int32_t isBurst;   // continue shot (from API) setMultiCapture

  int32_t aeMode;             // setAeFlashMode
  int32_t flashMode;          // setAeFlashMode, MTK_FLASH_MODE_OFF
  int32_t highBrightness;     // setPfHighBrightnessFlow
  int32_t MVHDRMode;          // setMVHDRMode, need remove?
  flash_face_metadata fdInfo;  // setFDInfo
  void* mainFlashAAO;         // dumpMainFlashAAO
  int32_t flashOnCapture;     // setIsFlashOnCapture
  int32_t awbCCT;             // cctToRgb
  int32_t inCharge;           // setInCharge
  int32_t manualSensitivity;
} flash_cap_info;

/** flash hal time info */
typedef struct flash_hal_time_info {
  int32_t mfStartTime;
  int32_t mfEndTime;
  int32_t mfTimeout;
  int32_t mfTimeoutLt;
  int32_t mfIsTimeout;
} flash_hal_time_info;

/** flash hal info */
typedef struct {
  int32_t hasHw;
  int16_t ITabHt[FLASH_CUSTOM_MAX_DUTY_NUM_HT];
  int16_t ITabLt[FLASH_CUSTOM_MAX_DUTY_NUM_LT];
  int32_t maxDuty;
  int32_t maxDutyLT;
  int32_t partId;
} flash_driver_capability;

typedef struct {
  int32_t isAvailable;
  int32_t isOn;
  int32_t inCharge;
  int32_t battVol;
  int32_t isLowPower;
  int32_t chargerStatus;
  flash_hal_time_info timeInfo;
  int32_t driverFault;
} flash_driver_info;

typedef struct {
  int32_t shutterDelay;
  int32_t sensorGainDelay;
  int32_t ispGainDelay;
} flash_sensor_info;

typedef struct {
  uint32_t sensorDrvId;
  int32_t  action;
  int32_t  project;
  int32_t  sensorMode;
  int32_t  custom_00;
  int32_t  app;
  int32_t  camera_module;
} flash_tuning_map_info;

typedef struct {
  int32_t i4DeltaBV;
  int32_t i4AOECompLVvalue;
  uint32_t u4Device_max_gain;
  uint32_t u4Device_mini_iso;
  ae_pline_anchor_table rPrvAEPlineTable;
  bool bAEStable;
} flash_ae_update_info;

typedef struct flash_init_info {
  flash_driver_capability driverCap;
  int32_t awbLinearOutputEn;
  int32_t sensorDev;
  int32_t sensorFacing;
  const char *db_path;
  flash_util_ptr funcPtr;
} flash_init_info;

typedef struct flash_config_info {
  int32_t tgWidth;
  int32_t tgHeight;
  uint32_t sensorMode;
  uint32_t sensorLineLength;
  uint32_t sensorLineTime;
  uint32_t sensorFineIntegLine;
  uint32_t sensorPixelClk;
  uint32_t sensorMinGain;
  uint32_t sensorMaxGain;
  uint32_t sensorGainStepUnit;
  uint32_t sensorExpUnitNs;
  uint32_t sensorMinTimeNs;
  uint32_t sensorMaxFpsX10;
  uint32_t sensorIsoBase;
  uint32_t sensorMiniIso;
  uint32_t subFlashCustomization;
  float sensorFno;
  flash_tuning_map_info tuningMapInfo;
} flash_config_info;

typedef struct flash_start_info {
  uint32_t aaoYWidth;
  uint32_t aaoYHeight;
} flash_start_info;

typedef struct flash_input_info {
  flash_cap_info capInfo;
  flash_driver_info driverInfo;
  flash_ae_update_info aeUpdateInfo;
  flash_sensor_info sensorInfo;
  flash_tuning_map_info tuningMapInfo;
  bool is_dummy_request;
} flash_input_info;

typedef struct flash_calc_info {
  flash_exp_para algoPara;
  flash_exe_para exePara;
  int32_t isFlashOn;
  int32_t mainFlashType;
  int32_t isMainFlash;
  int32_t isAiMainFlash;
  uint32_t iso_base;
  bool is_flash_force_off;
  bool flash_full_cali_en;
  bool flash_fast_cali_en;
  bool pre_flash;
  int32_t currentEV_x1000;
  int32_t realLV_x10;
  float diopters;
  bool dumpMainFlashAaoEn;
  int32_t request_id;
  int32_t bvValue_x10;
  int32_t preflash_off_req_id;
  int32_t isSlowSyncMainFlash;
  const char *db_path;
  bool isVideoMode;
} flash_calc_info;

class FlashMgr {
 protected:
  virtual ~FlashMgr() = 0;

 public:
  static FlashMgr* GetInstance(int sensorDev);

  virtual int32_t Init(const flash_init_info& info) = 0;
  virtual int32_t Uninit() = 0;
  virtual int32_t Start(const flash_start_info& info) = 0;
  virtual int32_t Stop() = 0;  // no need

  // setBitMode, setInCharge
  virtual int32_t Config(const flash_config_info& info) = 0;
  virtual int32_t LightWeightReConfig(const flash_config_info& info) = 0;
  virtual int32_t SetParam(const flash_input_info& info) = 0;
  virtual int32_t DoPreCalc(const flash_calc_info& info) = 0;
  virtual int32_t DoCalc(const flash_calc_info& info) = 0;
  virtual int32_t GetResult(std::vector<uint8_t>* const output) = 0;
  virtual int32_t SendFlashCtrl(eFlashCtrl ctrl_enum,
                                void* ctrl_in, int size_in,
                                void* ctrl_out, int size_out) = 0;
};

typedef struct flash_Unit {
    int type;
    void *data;
    int size;
} flash_Unit;

typedef struct flash_Group {
    int number;
    flash_Unit *units;
} flash_Group;

#endif  // AAA_COMMON_FLASH_MGR_INCLUDE_FLASH_MGR_H_
