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

#ifndef AAA_COMMON_FLICKER_INCLUDE_FLICKER_MGR_IF_H_
#define AAA_COMMON_FLICKER_INCLUDE_FLICKER_MGR_IF_H_

#include <flicker_mgr_type.h>
#include <flicker_utils.h>
#include <vector>

typedef enum {
  FlickerCtrl_Init,
  FlickerCtrl_Uninit,
  FlickerCtrl_Config,
  FlickerCtrl_LightWeightReConfig,
  FlickerCtrl_Start,
  FlickerCtrl_Stop,
  FlickerCtrl_Pause,
  FlickerCtrl_SetParam,
  FlickerCtrl_DoCalculation,
  FlickerCtrl_GetResult,
  FlickerCtrl_GetFlickerDetect,
} eFlickerCtrl;

typedef enum {
  FLK_ATTACH_PRIO_LOW = 0,
  FLK_ATTACH_PRIO_MEDIUM,
  FLK_ATTACH_PRIO_HIGH,
  FLK_ATTACH_PRIO_NUM
} FLK_ATTACH_PRIO_T;

typedef struct {
  int32_t sensorMode;           // m_u4SensorMode
  int32_t width;                // HBIN_INFO
  int32_t height;               // HBIN_INFO
  int32_t TGwidth;              // ENPipeCmd_GET_TG_OUT_SIZE
  int32_t TGHeight;             // ENPipeCmd_GET_TG_OUT_SIZE
  int32_t rgbwMode;
  uint64_t SensorPixelClkFreq;  // SENSOR_CMD_GET_PIXEL_CLOCK_FREQ
  uint32_t PixelsInLine;        // SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM
  int32_t  maxfps;
  int32_t  minfps;
} flicker_config_info;

typedef struct {
  FLK_ATTACH_PRIO_T prio;
} flicker_start_info;

typedef struct {
  int32_t sensorType;   // m_p3ASttCtrl->isMvHDREnable()
  int32_t flickerMode;  // rNewParam.u4AntiBandingMode
  int32_t sensorMode;
  int32_t TGWidth;
  int32_t TGHeight;
  int32_t isMaster;
  // AE_TARGET_MODE aeTargetMode;
  int32_t aeTargetMode;
  int32_t aeMode;
  uint64_t SensorPixelClkFreq;  // SENSOR_CMD_GET_PIXEL_CLOCK_FREQ
  uint32_t PixelsInLine;        // SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM
} flicker_input_info;

typedef struct {
  const void* input;             // statistic data
  int32_t aeExpTime;       // from resultPool pAEResult->u8P1Exposuretime_ns, AE
  int32_t rawType;         // from resultPool mRawType, twin driver
  int32_t windowNumX;      // from resultPool mDstSize.w, twin driver
  int32_t windowNumY;      // from resultPool mDstSize.h, twin driver
  int32_t width;                // HBIN_INFO
  int32_t height;               // HBIN_INFO
  int32_t doFlkDetection;  // from resultPool pFLKResult->bFlickerActive, AE
  int32_t doAEFlkDetection;  // from resultPool pFLKResult->bDeflickerEnable, AE
  int32_t isReliableData;
  uint32_t pxlMode;
  int32_t AEMode;
  int32_t sensorModeChange;
  uint64_t sof_timestamp;
  int32_t hdrFlkSrc;
  const sensor_flk_result* flicker_sensor_result;
  bool als_enable;
  bool flicker_sensor_enable;
  int32_t magicNum;
  uint64_t SensorPixelClkFreq;  // SENSOR_CMD_GET_PIXEL_CLOCK_FREQ
  uint32_t PixelsInLine;        // SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM
  int32_t TgWidthReal;
  int32_t TgHeightReal;
} flicker_calc_info;
/*
typedef struct {
  uint8_t flickerEnable;
  int32_t flickerState;
  int32_t flickerFrameRateActive;
  int32_t flickerScore50;
  int32_t flickerScore60;
  int32_t flickerScoreActive;
  mtk_cam_uapi_flk_param flk_stat_config;
} flicker_output_info;

struct flicker_output_ctrl {
  std::vector<uint8_t> info;
  flicker_output_info temp;
  const flicker_output_info& GetInfo() const {
    if (sizeof(info[0]) * info.size() < sizeof(flicker_output_info)) {
      return temp;  // error handle
    }
    return *(reinterpret_cast<const flicker_output_info*>(info.data()));
  }
  const std::vector<uint8_t>& GetVec() const { return info; }
};
*/
class IFlickerMgr {
 protected:
  virtual ~IFlickerMgr() = 0;

 public:
  static IFlickerMgr* GetInstance(int32_t sensorIdx);
  virtual int32_t Init(int32_t const i4SensorDev, int32_t const i4SensorId,
    const FLKFuncPtr& func_ptr) = 0;
  virtual int32_t Uninit() = 0;
  virtual int32_t Config(const flicker_config_info& info) = 0;
  virtual int32_t LightWeightReConfig(const flicker_config_info& info) = 0;
  virtual int32_t Start(const flicker_start_info& info) = 0;
  virtual int32_t Stop() = 0;
  virtual int32_t Pause() = 0;
  virtual int32_t SetParam(const flicker_input_info& info) = 0;
  virtual int32_t DoCalculation(const flicker_calc_info& info) = 0;
  virtual int32_t GetResult(std::vector<uint8_t>* const output) = 0;
  virtual int32_t GetFlickerDetect() = 0;
  virtual int32_t SendFlickerCtrl(eFlickerCtrl ctrl_enum,
                                  void* ctrl_in, int size_in,
                                  void* ctrl_out, int size_out) = 0;
};

typedef struct flicker_Unit {
    int type;
    void *data;
    int size;
} flicker_Unit;

typedef struct flicker_Group {
    int number;
    flicker_Unit *units;
} flicker_Group;

#endif  // AAA_COMMON_FLICKER_INCLUDE_FLICKER_MGR_IF_H_
