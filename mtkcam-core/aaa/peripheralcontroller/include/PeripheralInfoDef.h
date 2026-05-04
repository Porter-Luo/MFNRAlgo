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
#ifndef AAA_PERIPHERALCONTROLLER_INCLUDE_PERIPHERALINFODEF_H_
#define AAA_PERIPHERALCONTROLLER_INCLUDE_PERIPHERALINFODEF_H_

// C
#include <stdint.h>

// C++
#include <array>
#include <memory>
#include <vector>

// Other
#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"

static const uint32_t kMaxSensorCnt = 10;
static const uint32_t kMaxGainTableSize = 8192;
static const uint32_t kMaxRatioTableSize = 10;

namespace mtk {
namespace hal3a {

struct GyroMvResult {
  std::shared_ptr<std::vector<uint8_t>> mv;
  uint32_t mv_width;
  uint32_t mv_height;
  uint32_t img_w;
  uint32_t img_h;
};

struct OisMvResult {
  uint64_t frame_timestamp;
  std::shared_ptr<std::vector<double>> ois_position_x;
  std::shared_ptr<std::vector<double>> ois_position_y;
};

struct SensorStaticInfo {
  uint32_t index;
  uint32_t dev_id;
  uint32_t sensor_id;
  uint32_t module_id;
  uint32_t orientation;
  NSCam::SensorStaticInfo info;
};

enum SensorOrientation {
  kRear = 0,
  kFront,
};

struct BySensorModeInfo {
  // SENSOR_CMD_GET_BINNING_TYPE
  uint32_t bin_sum_ratio = 1;
  //  SENSOR_CMD_GET_GAIN_RANGE_BY_SCENARIO
  uint32_t min_gain;
  uint32_t max_gain;
  //  SENSOR_CMD_GET_SENSOR_PDAF_CAPACITY
  bool is_sensor_mode_support_pd;
  //  SENSOR_CMD_GET_SENSOR_PDAF_INFO
  SET_PD_BLOCK_INFO_T pd_blk_info;
  //  SENSOR_CMD_GET_SENSOR_VC_INFO2
  NSCam::SensorVCInfo2 vc_info_2;
  //  SENSOR_CMD_GET_SENSOR_CROP_WIN_INFO
  SensorCropWinInfo crop_info;
  //
  uint32_t min_time_ns;
  uint32_t line_time;
  uint32_t shutter_step;
  int32_t fine_integ_line;
  // SENSOR_CMD_GET_STAGGER_MAX_EXP_TIME
  uint32_t max_me_time_us;
  uint32_t max_se_time_us;
  // SENSOR_CMD_GET_EXPOSURE_MARGIN_BY_SCENARIO
  uint32_t exp_margin;
  // SENSOR_CMD_GET_PIXEL_CLOCK_FREQ_BY_SCENARIO
  uint64_t pixel_clock;
  // SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM_BY_SCENARIO
  uint32_t line_length;
  //  SENSOR_CMD_GET_SENSOR_ROLLING_SHUTTER
  uint32_t rolling_shutter;
  //  SENSOR_CMD_GET_DIG_GAIN_RANGE_BY_SCENARIO
  uint32_t min_dgain;
  uint32_t max_dgain;
  //  SENSOR_CMD_GET_DCG_RATIO_TABLE
  uint32_t real_ratio_table_size;
  std::array<uint32_t, kMaxRatioTableSize> ratio_table;
  //  SENSOR_CMD_GET_DCG_GAIN_RATIO_RANGE_BY_SCENARIO
  uint32_t min_dcg_raio;
  uint32_t max_dcg_raio;
  //  SENSOR_CMD_GET_DCG_TYPE_BY_SCENARIO
  uint32_t dcg_merge_mode;
  uint32_t dcg_gain_mode;
  uint32_t dcg_gain[5];
};

struct SensorInitialDynamicInfo {
  //  SENSOR_CMD_GET_BASE_GAIN_ISO_AND_STEP
  uint32_t gain_iSO;
  uint32_t gain_step_unit;
  uint32_t gain_type = 16;
  //  SENSOR_CMD_GET_DIG_GAIN_STEP
  uint32_t dgain_step_unit;
  //  SENSOR_CMD_GET_ANA_GAIN_TABLE
  uint32_t real_gain_table_size;
  std::array<uint32_t, kMaxGainTableSize> gain_table;
  // info query from all sensor mode
  std::array<BySensorModeInfo, SENSOR_SCENARIO_ID_MAX>
      by_sensor_mode_info;
};

struct SensorConfigDynamicInfo {};

struct SensorPerframeDynamicInfo {
  NSCam::SensorDynamicInfo info;
  uint32_t temperature_value;
  //  SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM
  uint32_t period;
  //  SENSOR_CMD_GET_SENSOR_PDAF_REG_SETTING
  uint32_t pd_reg_size;
  uint16_t* p_pd_register;
  //  SENSOR_CMD_GET_FRAME_SYNC_PIXEL_LINE_NUM
  uint32_t pixels_in_line;
};

};      // namespace hal3a
};      // namespace mtk
#endif  // AAA_PERIPHERALCONTROLLER_INCLUDE_PERIPHERALINFODEF_H_
