/*
 * Copyright (C) 2020 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_METADATA_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_METADATA_H_

#include <imgsensor-user_vnd.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>
#include <mtkcam-interfaces/hw/external/ExternalIsp3ADefs.h>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

/**
 * extend frame length control for DOL/Multi-exposure
 */
enum ExtendAction {
  NO_ACTION      = 0,
  EXTEND         = IMGSENSOR_AE_ACTION::IMGSENSOR_EXTEND_FRAME_LENGTH_TO_DOL,
  DISABLE_EXTEND =
      IMGSENSOR_AE_ACTION::IMGSENSOR_EXTEND_FRAME_LENGTH_TO_DOL_DISABLE,
};

/**
 * Sensor awb gain
 *
 * Directly utilize mtk_awb_gain structure
 *
 */
using mtk_sensor_awb_gain = struct mtk_awb_gain;

/**
 * Sensor test pattern data
 *
 * Config together with test_pattern and all RGGB values are
 * valid when >= 0.
 *
 */
struct mtk_sensor_test_pattern_data {
  bool valid = false;
  int32_t Channel_R = -1;
  int32_t Channel_Gr = -1;
  int32_t Channel_Gb = -1;
  int32_t Channel_B = -1;
};

/**
 * Sensor driver control setting
 *
 * @exposure: gain/shutter control set, the vector order complies with sensor
 *              when multiple exposure is required.
 *            it is possible to have 7 or more exposure numbers and the order
 *              is from longer to shorter like: LLLE,LLE,LE,NE,SE,SSE,SSSE.
 * @white_exposure: mono gain/shutter control set, the vector order complies
 *              with sensor when multiple exposure is required.
 *            it is possible to have 7 or more exposure numbers and the order
 *              is from longer to shorter like: LLLE,LLE,LE,NE,SE,SSE,SSSE.
 *              NOTE: sensor driver adopts the white exposure setting only when
 *                    the imager is set to RGBW mode.
 * @frame_rate: sensor maximum frame rate
 * @flicker_adjustment: flicker adjustment
 *                      - 0: Keep original FPS
 *                      - 1: Reduce FPS to 29.6
 *                      - 2: Reduce FPS to 29.9
 * @sensor_scenario: sensor scenario default -1 means no scenario assigned
 * @extend_frame_length: use when doing seamless switch, act only when > 0
 * @test_pattern: sensor test pattern, valid when >= 0
 * @test_pattern_data: sensor test pattern color data
 * @awb_gain_valid: awb_gain is valid when true
 * @awb_gain: sensor awb gain data
 * @fus_only: indicate current situation is hdr fusion-only mode (memory saving)
 *            (user don't care, deprecated after ISP7S)
 * @hint_only: true for hint camsys pipeline only, false(default) then set
 *            to sensor
 * @master_sensor: true indicate current sensor is master sensor
 */
struct mtk_sensor_driver_control {
  ae_exposure_setting_table exposure;
  ae_exposure_setting_table white_exposure;
  uint32_t frame_rate = 0;
  int flicker_adjustment = 0;
  int32_t sensor_scenario = -1;
  int32_t extend_frame_length = ExtendAction::NO_ACTION;
  int32_t test_pattern = -1;
  struct mtk_sensor_test_pattern_data test_pattern_data;
  bool awb_gain_valid = false;
  mtk_sensor_awb_gain awb_gain;
  bool fus_only = false;
  bool hint_only = false;
  int32_t req_id = -2;
  bool master_sensor = false;
};

struct mtk_flash_driver_control {
  uint32_t device_id = 0;
  uint32_t enable = 0;
  uint32_t mode = 0;
  uint32_t pulse_number = 0;
  uint32_t offset = 0;
  uint32_t high_width = 0;
  uint32_t low_width = 0;
};

struct mtk_cam_front_end_setting {
  struct mtk_sensor_driver_control sensor_setting;
  struct mtk_flash_driver_control flash_setting;
  struct external::mtk_cam_3a_setting isp_setting;
};

// video node's metadata
struct MetaFormat {
  // pixel format
  uint32_t dataformat;
  // sizeImage
  uint32_t buffersize;
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_METADATA_H_
