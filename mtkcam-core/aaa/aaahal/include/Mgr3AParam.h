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
#ifndef AAA_AAAHAL_INCLUDE_MGR3APARAM_H_
#define AAA_AAAHAL_INCLUDE_MGR3APARAM_H_

#include <tone_mgr_struct.h>
#include <ae_mgr_if.h>
#include <awb_mgr_if.h>
#include <stt_mgr_if.h>
#include <af_assist_mgr_if.h>
#include <af_mgr_if.h>
#include <flash_mgr.h>
#include <flicker_mgr_if.h>
#include <sensor_mgr_if_param.h>

#include <vector>
#include <array>
#include <memory>

#include "aaa_hal/aaa_hal_def.h"
#include "isp_tuning/isp_tuning_cam_info.h"
#include "libfdft_lib/libcamalgo.fdft/include/faces.h"
#include "mtkcam-core/aaa/common/ai3a_mgr/ai3a_mgr_if.h"
#include "mtkcam-core/aaa/common/include/aaa_hal_public_if.h"
#include "mtkcam-core/aaa/common/include/aaa_mgr_public_if.h"
#include "mtkcam-core/aaa/common/include/aaa_mgr_common_if.h"
#include "mtkcam-core/aaa/common/include/aaa_flash_public_if.h"
#include "mtkcam-core/aaa/common/include/aaa_mgr_sensor_if.h"
#include "mtkcam-core/aaa/common/ir_mgr/ir_mgr_if.h"
#include "mtkcam-core/aaa/lsc_mgr/include/ILscMgrApi.h"
#include "mtkcam-core/feature/aiseg/aiseg_hal.h"
#include "hardware/libcamera_3a/libcommon_lib/lib3a.feature/aaa_feature/include/feature_ctrl_if.h"

using mtk::hal3a::v1_0::mtk_3a_param;

namespace mtk {
namespace hal3a {
namespace mgr3a {

struct mgr_static_info {
  ae_static_info ae_static;
  awb_static_info awb_static;
  lsc_static_info lsc_static;
  flash_static_info flash_static;
  flicker_static_info flicker_static;
  af_assist_static_info af_assist_static;
  tone_static_info tone_static;
  ai3a_static_info ai3a_static;
  af_static_info af_static;
};

struct ActiveFlag {
  // 2a
  bool do_2a;
  bool do_ae_calc;
  bool do_awb_calc;
  bool do_lsc_calc;
  bool do_flash_calc;
  bool do_flicker_calc;
  bool do_afasst_calc;
  // af
  bool do_af;
  bool do_af_calc;
};

struct MgrCommParam {
  uint8_t sensor_idx;
  std::array<SensorStaticInfo, kMaxSensorCnt> sensor_static_info_array;
  mtk::hal3a::SensorInitialDynamicInfo sensor_init_dynamic_info;
  mgr_static_info mgr_static;
  uint8_t scene_mode;
  const char *db_path = nullptr;
};

struct AeInfo {
  ae_init_info ae_init;
  ae_pre_config_info ae_pre_config;
  ae_config_info ae_config;
  ae_start_info ae_start;
  ae_input_info ae_input;
  ae_calc_info ae_calc;
};

struct AwbInfo {
  awb_init_info_t awb_init;
  awb_uninit_info_t awb_uninit;
  awb_start_info_t awb_start;
  awb_stop_info_t awb_stop;
  awb_pre_config_info_t awb_pre_config;
  awb_config_info_t awb_config;
  awb_input_info_t awb_input;
  awb_calc_info_t awb_calc;
  awb_post_calc_info_t awb_post_calc;
};

struct LscInfo {
  lsc_init_info lsc_init;
  lsc_start_info lsc_start;
  lsc_config_info lsc_config;
  lsc_input_info lsc_input;
  lsc_calc_info lsc_calc;
  lsc_stop_info lsc_stop;
  lsc_uninit_info lsc_uninit;
  lsc_fast_switch_transform_info lsc_fast_switch_transform;
  lsc_sync_info lsc_sync;
};

struct FlashInfo {
  flash_init_info flash_init;
  flash_start_info flash_start;
  flash_config_info flash_config;
  flash_input_info flash_input;
  flash_calc_info flash_calc;
};

struct FlickerInfo {
  flicker_config_info flicker_config;
  flicker_start_info flicker_start;
  flicker_input_info flicker_input;
  flicker_calc_info flicker_calc;
};

struct AfAssistInfo {
  af_assist_config_info afasst_config;
  af_assist_calc_info afasst_calc;
};

struct ToneInfo {
  tone_init_info tone_init;
  tone_start_info tone_start;
  tone_config_info tone_config;
  tone_input_info tone_input;
  tone_calc_info tone_calc;
  tone_stop_info tone_stop;
  tone_uninit_info tone_uninit;
};

struct SttInfo {
  stt_init_info stt_init;
  stt_start_info stt_start;
  stt_config_info stt_config;
  stt_input_info stt_input;
  stt_calc_info stt_calc;
  stt_stop_info stt_stop;
  stt_uninit_info stt_uninit;
};

struct Ai3aInfo {
  ai3a_init_info_t ai3a_init;
  ai3a_uninit_info_t ai3a_uninit;
  ai3a_start_info_t ai3a_start;
  ai3a_stop_info_t ai3a_stop;
  ai3a_config_info_t ai3a_config;
  ai3a_input_info_t ai3a_input;
  ai3a_calc_info_t ai3a_calc;
};

struct SensorInfo {
  sensor_init_info sensor_init;
  sensor_uninit_info sensor_uninit;
  sensor_start_info sensor_start;
  sensor_stop_info sensor_stop;
  sensor_config_info sensor_config;
  sensor_input_info sensor_input;
  sensor_calc_info sensor_calc;
};

struct IrInfo {
  ir_init_info_t ir_init;
  ir_uninit_info_t ir_uninit;
  ir_start_info_t ir_start;
  ir_stop_info_t ir_stop;
  ir_config_info_t ir_config;
  ir_input_info_t ir_input;
  ir_calc_info_t ir_calc;
};

struct DbInfo {
  // db_pre_config_info db_pre_config;
  FeatureUtil_Handle m_FeatureHandle;
};

struct Mgr3AOutput {
  hal3a_output_ctrl hal3a;
  stt_output_ctrl stt;
  stt_output_ctrl_v2 stt_v2;
  ae_output_ctrl ae;
  awb_output_ctrl awb;
  af_output_ctrl af;
  af_assist_output_ctrl afasst;
  lsc_output_ctrl lsc;
  flash_output_ctrl flash;
  flicker_output_ctrl flicker;
  tone_output_ctrl tone;
  ir_output_ctrl ir;
  ai3a_output_ctrl ai3a;
  sensor_output_ctrl sensor;
};

struct Mgr3AParam {
  std::shared_ptr<MgrCommParam> comm;
  std::shared_ptr<Mgr3AOutput> _3a_output;
  uint64_t request_id;
  uint64_t stt_id;
  uint64_t transform_result_id;
  Mtk3AScenario scenario;
  CAM_IDX_QRY_COMB_ISP7 db_key;
  bool is_dummy_request;
  uint32_t ccm[9];
  /************ RGBW info  ************/
  int32_t sensor_rgbw_mode = -1;  /// -1 represent no w channel of sensor
  bool update_partial_result = false;
  bool skip_ae_calc = false;

  AeInfo ae;
  AwbInfo awb;
  LscInfo lsc;
  FlashInfo flash;
  FlickerInfo flicker;
  AfAssistInfo afasst;
  ToneInfo tone;
  SttInfo stt;
  Ai3aInfo ai3a;
  SensorInfo sensor;
  IrInfo ir;
  DbInfo db;
  data_aiseg aiseg;
};

struct AfInfo {
  af_init_info_t af_init;
  af_config_info_t af_config;
  af_start_info_t af_start;
  af_input_info_t af_input;
  af_calc_info_t af_calc;
  af_stop_info_t af_stop;
  af_uninit_info_t af_uninit;
};

struct MgrAFParam {
  std::shared_ptr<MgrCommParam> comm;
  std::shared_ptr<Mgr3AOutput> _3a_output;
  uint64_t request_id;
  uint64_t transform_result_id = 0;
  Mtk3AScenario scenario;
  CAM_IDX_QRY_COMB_ISP7 db_key;

  AfInfo af;
  data_aiseg aiseg;
};

/**
* AOV params
*
* @ae_nvram_size: size of AE NARAM
* @ae_pline_size: size of AE Pline
* @awb_nvram_size: size of AWB NARAM
* @awb_stat_size: size of AWB stat_param
*/
struct mgr_aov_param {
  uint32_t ae_nvram_size = 0;
  uint32_t ae_pline_size = 0;
  uint32_t awb_nvram_size = 0;
  uint32_t awb_stat_size = 0;
};

/**
* AOV 3A init info
*
* @ae_hw_cfg: AE HW config
* @gain_tbl: AE gain table
* @line_time: AE line time
* @fine_integ_line: AE fine integer line
* @gold_gain: AWB gold gain
* @unit_gain: AWB unit gain
* @sensor_width: sensor width
* @sensor_height: sensor height
* @ae_nvram_size: size of AE nvram
* @ae_pline_size: size of AE pline
* @awb_nvram_size: size of AWB nvram
* @awb_stat_size: size of AWB stat
*/

#define AOV_MAX_GAIN_ANCHOR (1024)

struct aov_ae_gain_tbl {
  uint32_t cnt;
  uint32_t table[AOV_MAX_GAIN_ANCHOR];
};

struct mgr_aov_init_info {
  // AE
  ae_device_info_unit ae_hw_cfg = {};
  aov_ae_gain_tbl gain_tbl = {};
  uint32_t line_time = 0;
  int32_t fine_integ_line = 0;
  // AWB
  awb_gain_t gold_gain = {};
  awb_gain_t unit_gain = {};
  // common
  uint32_t sensor_width = 0;
  uint32_t sensor_height = 0;
  uint32_t fps = 0;
  // DB size
  uint32_t ae_nvram_size = 0;
  uint32_t ae_pline_size = 0;
  uint32_t awb_nvram_size = 0;
  uint32_t awb_stat_size = 0;
};

};  // namespace mgr3a
};  // namespace hal3a
};  // namespace mtk

#endif  // AAA_AAAHAL_INCLUDE_MGR3APARAM_H_
