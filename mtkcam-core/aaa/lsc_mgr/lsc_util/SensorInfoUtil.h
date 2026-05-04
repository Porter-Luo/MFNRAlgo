/********************************************************************************************
 *     Copyright [2020] <MediaTek>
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
#ifndef AAA_LSC_MGR_LSC_UTIL_SENSORINFOUTIL_H_
#define AAA_LSC_MGR_LSC_UTIL_SENSORINFOUTIL_H_

#include <aaa_types.h>
#include <lsc/ILscTable.h>
#include <mtkcam-interfaces/def/common.h>
#include <public/aaa_hal_common.h>

struct SensorCropInfo_T {
  uint32_t w0;   // original full width
  uint32_t h0;   // original full height
  uint32_t x1;   // crop_1 x offset from full_0
  uint32_t y1;   // crop_1 y offset from full_0
  uint32_t w1;   // crop_1 width from full_0
  uint32_t h1;   // crop_1 height from full_0
  uint32_t w1r;  // scaled width from crop_1, w1 * r
  uint32_t h1r;  // scaled height from crop_1, h1 * r
  uint32_t x2;   // crop_2 x offset from scaled crop_1
  uint32_t y2;   // crop_2 y offset from scaled crop_1
  uint32_t w2;   // crop_2 width from scaled crop_1
  uint32_t h2;   // crop_2 height from scaled crop_1
  uint32_t u4W;  // input size of LSC, w2*r2, r2 must be 1
  uint32_t u4H;  // input size of LSC, h2*r2, r2 must be 1
};

inline bool IS_SUPPORT_FULL_SIZE_16_9() {
  return false;
};

inline bool IS_16_9_SENSOR_MODE(uint32_t sensor_mode) {
  return (sensor_mode == SENSOR_SCENARIO_ID_NORMAL_VIDEO ||
          sensor_mode == SENSOR_SCENARIO_ID_HIGHSPEED_VIDEO);
};

inline bool IS_FULL_SIZE_CHANGE(uint32_t old_sensor_mode,
                                uint32_t new_sensor_mode) {
  bool change_to_4_3 = (IS_16_9_SENSOR_MODE(old_sensor_mode) &&
                   !IS_16_9_SENSOR_MODE(new_sensor_mode));
  bool change_to_16_9 = (!IS_16_9_SENSOR_MODE(old_sensor_mode) &&
                    IS_16_9_SENSOR_MODE(new_sensor_mode));
  return (change_to_4_3 || change_to_16_9);
};

typedef struct {
  const NSCam::SensorStaticInfo& rSensorStaticInfo;
  const std::array<SensorCropWinInfo,
                   SENSOR_SCENARIO_ID_MAX>& rSensorCropInfo;
} GET_SENSOR_RESOLUTION_INPUT_T;

typedef struct {
  SensorCropInfo_T (&rSensorCropWin)[SENSOR_SCENARIO_ID_MAX];
  uint32_t& eFullSensorMode;
  uint32_t& numSensorModes;
  uint32_t& rawFmtType;
} GET_SENSOR_RESOLUTION_OUTPUT_T;

typedef struct {
  const SensorCropInfo_T (&rSensorCropWin)[SENSOR_SCENARIO_ID_MAX];
  const uint32_t& numSensorModes;
  const uint32_t& eFullSensorMode;
  bool hasFullSize_16_9;
} CHECK_SENSOR_CROP_RULES_INPUT_T;

void getSensorResolution(const GET_SENSOR_RESOLUTION_INPUT_T& in,
                         GET_SENSOR_RESOLUTION_OUTPUT_T& out);

bool checkSensorCropRules(const CHECK_SENSOR_CROP_RULES_INPUT_T& in);

bool convertSensorCrop(const SensorCropInfo_T& rFullInfo,
                       const SensorCropInfo_T& rCropInfo,
                       NSIspTuning::ILscTable::TransformCfg_T& rCropCfg);

bool getRawSize(const SENSOR_SCENARIO_ID_ENUM& eSensorMode,
  const SensorCropInfo_T (&rSensorCropWin)[SENSOR_SCENARIO_ID_MAX],
  const uint32_t& numSensorModes, uint32_t& u4OutW, uint32_t& u4OutH);

#endif  // AAA_LSC_MGR_LSC_UTIL_SENSORINFOUTIL_H_
