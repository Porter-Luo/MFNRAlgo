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

#ifndef AAA_AAAHAL_SOURCE_TEST_HAL3AUTMETADATA_H_
#define AAA_AAAHAL_SOURCE_TEST_HAL3AUTMETADATA_H_

#include <string>
#include <memory>
#include <vector>
#include "aaa/include/Log_util.h"
#include "common/include/3a_hal_log.h"
#include "metadata_helper/MetadataHelper.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/mtk_metadata_types.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

#define TEST_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define TEST_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define TEST_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)

using mtk::hal3a::mtk_3a_frame_info;
using mtk::hal3a::mtk_3a_static_info;
using mtk::hal3a::v1_0::mtk_3a_result;
using std::string;
using std::to_string;

namespace NSCam {

class Hal3AUTMetadata {
 public:
  mtk_hal3a_metaset m_set;

  Hal3AUTMetadata();
  ~Hal3AUTMetadata() = default;

  void set_ae_precapture();
  void set_af_trigger();
  void set_ae_af_preflash();
  void set_ae_af_torch();
  void set_flash_capture();
  void set_sync_ctrl(int32_t sync2a_mode, int32_t syncaf_mode,
    std::vector<MINT32> masterslaveIds, int32_t awb_master);
};

class Hal3AKeyMeta {
 public:
  uint8_t ae_state;
  uint8_t awb_state;
  uint8_t af_state;
  uint8_t flash_state;
  uint8_t sub_flash_state;
  uint8_t flicker_state;
  uint8_t lens_state;
  uint8_t aberration_mode;
  uint8_t atms_flash_type;
  uint8_t atms_fd;
  uint8_t is_get_exif;
  uint8_t ae_metering_mode[3];
  float color_correct_gain[4];
  float lens_focus_distance;
  float f_number;
  float focus_length;
  float lens_focus_range[2];
  int32_t sensor_sensitivity;
  int32_t lens_zoom_ratio;
  int32_t lens_zoom_stop;
  int32_t awb_color_temperature;
  int32_t ae_bv_trigger;
  int32_t sensor_gain;
  int32_t lens_position;
  int32_t awb_available_range[2];
  int32_t awb_gain[3];
  int32_t auto_hdr_result;
  int32_t isp_gain;
  int32_t lux_index;
  int32_t panel_rgb;
  int32_t flash_cali_result;
  int64_t sensor_exposure_time;
  int64_t sensor_frame_duration;

  struct mtk_3a_exif {
    int32_t f_number;            // Format: F2.8 = 28
    int32_t focal_length;        // Format: FL 3.5 = 350
    int32_t awb_mode;            // White balance mode
    int32_t light_source;        // Light Source mode
    int32_t exposure_program;    // Exposure Program
    int32_t scene_cap_type;      // Scene Capture Type
    int32_t flashlight_time_us;  // Strobe on/off
    int32_t ae_meter_mode;       // Exposure metering mode
    int32_t ae_exp_bias;         // Exposure index*10
    int32_t exposure_time;       // Exposure time
    int32_t iso_speed;           // ISO value
  } standard_exif;

  Hal3AKeyMeta() = default;

  void dump();
  void simP1get(const NSCam::IMetadata& _appMeta,
                const NSCam::IMetadata& _halMeta);
  void simMgrsReturned(std::shared_ptr<mtk_3a_frame_info> _frame_info,
                       mtk_3a_result& r_3a_result,
                       mtk_3a_static_info _static_info);
  bool operator==(const Hal3AKeyMeta& other);
};

class Hal3ATransferMeta {
 public:
  uint8_t control_mode = 2;
  uint8_t scene_mode = 2;
  uint8_t capture_intent = 2;
  // ae tag
  uint8_t ae_lock = 1;
  uint8_t ae_mode = 2;
  uint8_t ae_precap_trigger = 2;
  uint8_t ae_anti_banding_mode = 2;
  int64_t sensor_frame_duration = 60;
  int64_t sensor_exposure = 15000;
  int32_t sensor_sensitivity = 150;
  int32_t ae_exp_index = 1;
  int32_t ae_min_fps = 15;
  int32_t ae_max_fps = 15;
  uint8_t black_level_lock = 1;
  // af tag
  uint8_t af_mode = 1;
  uint8_t af_trigger = 2;
  float af_focus_distance = 3;
  // awb tag
  uint8_t awb_lock = 1;
  uint8_t awb_mode = 2;
  uint8_t color_correct_mode = 1;
  float color_correct_gain[4] = {1, 1, 1, 1};
  // flash
  uint8_t strobe_mode = 3;
  // shading
  uint8_t shading_mode = 2;
  uint8_t shadingmap_mode = 2;
  uint8_t tonemap_mode = 2;

  Hal3ATransferMeta() = default;

  void simMWInputMeta(Hal3AUTMetadata& cur_frame);
  bool check(mtk_3a_param& param);
  void dump(mtk_3a_param& output_param);
};
}  // namespace NSCam
#endif  // AAA_AAAHAL_SOURCE_TEST_HAL3AUTMETADATA_H_
