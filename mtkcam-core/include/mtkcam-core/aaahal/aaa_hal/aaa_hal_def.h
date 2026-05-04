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
#ifndef INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_AAA_HAL_DEF_H_
#define INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_AAA_HAL_DEF_H_

#include <mtkcam-core/aaahal/aaa_hal_ctrl/aaa_hal_ctrl_def.h>
#include <aaahal/source/Hal3A/sync3a_wrapper/Sync3ADataDef.h>
#include <aaa_hal_metabuf.h>
#include <array>
#include <string>
#include <vector>
#include <memory>

#include "camsys/mtk_cam_metabuf.h"
#include "libcamera_feature/libfdft_lib/libcamalgo.fdft/include/faces.h"
// #include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3AAssist.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h"
#include "mtkcam-interfaces/hw/mem/cam_cal_drv.h"
#include "mtkcam-interfaces/utils/sys/sensor_type.h"
#include "mtkcam-interfaces/utils/ndd/ndd_autogen_def.h"
#include "mtkcam-interfaces/feature/objcetTracking/IObjTrackingInfo.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_aaa_info_provider.h"
#include "mtkcam-interfaces/feature/utils/FeatureCache.h"
#include "mtkcam-interfaces/taskmgr/CentralTaskMgr.h"
#include "peripheraldriver/lens/vcm_drv.h"
#include "peripheraldriver/ozoom/ozoom_drv.h"
#include "peripheraldriver/strobe/strobe_hal.h"
#include "peripheraldriver/tof/tof_drv.h"
#include "public/aaa_hal_common.h"
#include "mtkcam-core/aaahal/ae_mgr/ae_setting.h"
#include "debug_exif/aaa/dbg_aaa_param.h"
#include "mtkcam-core/aaa/include/lsc/ILscTable.h"
#include "mtkcam-core/hw/camsys/pipe_mgr/isp7/MetaData.h"
#include "mtkcam-interfaces/include/mtkcam-interfaces/custom/aaa/aaa/aaahal/aaa_hal_common_custom.h"

#define STT_BUF_DEPTH (6)

static const uint32_t kMaxColorGainsCount = 4;
static const uint32_t kMaxColorMatsCount = 9;
static const uint32_t kNumAwbGains = 3;
static const uint32_t kNumAwbRange = 2;
static const uint32_t kNumLensFocusRange = 2;
static const uint32_t kNumFocusArea = 2;
static const uint64_t kInvalidSettingId = 0xFFFFFFFFFFFFFFFF;

namespace mtk {
namespace hal3a {

enum MtkTaskAction {
  kActIdle = 0,
  kActStartAE = 1,
  kActCancelAE = 2,
  kActStartAF = 1,
  kActCancelAF = 2,
  kActStartTouchAE = 1,
  kActCancelTouchAE = 2,
  kActStartCapture = 1
};

enum Mtk3AScenario {
  kNoneScenario = 0,
  kPreview,
  kPreCapture,
  kCaptureP1,
  kCaptureP2,
  kTouchAE,
  kAFNormal,
  kAFTrigger
};

enum MtkFlashType {
  kNoFlash = 0,
  kPreFlash,
  kMainFlash,
  kMainFlashByUser,
  kSlowSyncMainFlash,
  kAiFlashMainFlash,
  kTorchFlash,
  kPanelFlash,
  kCalibrationFlash,
};

enum MtkFlashStatus { kStillOff = 0, kStillOn, kChangeToOff, kChangeToOn };

enum MtkSttBufFlashState { kFlashOff = 0, kFlashPartial, kFlashFired };

enum MtkFlash3AAction { kNone = 0, kRestore};

enum Mtk3AExtCtrl { kGetExtInfo = 0, kSetExtInfo, kMtk3AExtCtrlEnd };

namespace Mtk3AActiveItem {
static const uint32_t kAE = (1 << 0);
static const uint32_t kAWB = (1 << 1);
static const uint32_t kAF = (1 << 2);
static const uint32_t kFlash = (1 << 3);
static const uint32_t kFlicker = (1 << 4);
static const uint32_t kShading = (1 << 5);
}  // namespace Mtk3AActiveItem

struct Mtk3AOTInfo {
  bool is_valid;
  ObjectTrackingInfo data;
};
struct Mtk3AGFInfo {
  bool is_valid;
  StereoHAL::GF_INFO_TO_AF data;
};

struct Mgr3ABlackBoard {
  Mtk3AScenario ae_scenario = kPreview;
  Mtk3AScenario af_scenario = kAFNormal;
  bool is_precap_ae_end = false;
  bool is_touch_ae_end = false;
};

namespace v1_0 {
struct mtk_3a_custom_param {
  uint32_t id;
  bool gain_align;
  uint32_t target_gain_x1024;
  uint32_t ev0_isp_gain_x1024;
  uint32_t ev0_sensor_gain_x1024;
  uint64_t ev0_exptime_ns;
  uint64_t exptime_limit_ns;
  uint32_t gain_limit_x1024;
  uint32_t frame_index;
  uint32_t end_frame_index;

  mtk_3a_custom_param()
    : id(0)
    , gain_align(false)
    , target_gain_x1024(1024)
    , ev0_isp_gain_x1024(1024)
    , ev0_sensor_gain_x1024(1024)
    , ev0_exptime_ns(250000)
    , exptime_limit_ns(250000)
    , gain_limit_x1024(1024)
    , frame_index(0)
    , end_frame_index(0)
    {}
};

struct mtk_3a_init {
  std::array<SensorStaticInfo, kMaxSensorCnt> sensor_static_info_array;
  mtk::hal3a::SensorInitialDynamicInfo sensor_init_dynamic_info;
  uint32_t mock_mode;
  std::shared_ptr<NSCam::CTM::TaskQueue> serial_queue = nullptr;
  /************ sensor info  ************/
  uint32_t gyro_mv_size;
  uint32_t gyro_num_size;
  bool is_vcm_support;
  bool is_ircut_support;
  bool is_ozoom_support;
  bool is_iris_support;
  bool flash_hw_support;
  VcmDriverCapability vcm_capability;
  strobe_drv_cap flash_capability;
  CAM_CAL_DATA_STRUCT cal_data;
  CAM_CAL_2A_DATA_STRUCT cal_aa;
  CAM_CAL_LSC_DATA_STRUCT cal_lsc;
  CAM_CAL_PDAF_DATA_STRUCT cal_pdaf;
};
struct mtk_3a_uninit {};
struct mtk_3a_start {};
struct mtk_3a_stop {};

struct mtk_3a_fast_switch_param {
  int32_t sensor_mode;
  NSCam::MSize tg_size;
  NSCam::MSize full_tg_size;
  int32_t ae_target_mode_next;
  int32_t ae_valid_exp_next;
  uint32_t ae_sensor_mode_next;
  int64_t ae_sensor_feature_mode_next;
  bool is_seamless;
  uint8_t seam_policy;

  mtk_3a_fast_switch_param()
    : sensor_mode(-1)
    , tg_size()
    , full_tg_size()
    , ae_target_mode_next(-1)
    , ae_valid_exp_next(-1)
    , ae_sensor_mode_next(-1)
    , ae_sensor_feature_mode_next(-1)
    , is_seamless(false)
    , seam_policy(MTK_SEAMLESS_SWITCH_POLICY_NON_ABANDON)
    {}
};

struct mtk_manual_ev_control {
    int32_t frame_count;
    int32_t frame_index;
    float ev_step;
    float ev_begin;
    uint8_t ae_lock;

    mtk_manual_ev_control()
        : frame_count(0)
        , frame_index(0)
        , ev_step(0)
        , ev_begin(0)
        , ae_lock(0)
    {}
};

/**
 * Describe sensor test pattern data
 *
 * @valid: record aosp send data
 * @Channel_R: represent R channel
 * @Channel_Gr: represent Gr channel
 * @Channel_Gb: represent Gb channel
 * @Channel_B: represent B channel
 */
struct mtk_sensor_test_pattern_data {
    bool valid;
    int32_t Channel_R;
    int32_t Channel_Gr;
    int32_t Channel_Gb;
    int32_t Channel_B;

    mtk_sensor_test_pattern_data()
        : valid(false)
        , Channel_R(0)
        , Channel_Gr(0)
        , Channel_Gb(0)
        , Channel_B(0)
    {}
};

/**
 * Describe sensor test pattern mode
 *
 * @sensor_test_pattern_mode: AOSP define, EX: off, solid_color, color_bar.
 *    Default need to -1, because off is legal.
 * @sensor_test_pattern_mode_change: recored test pattern mode chage
 */
struct mtk_sensor_test_pattern_mode {
    int32_t sensor_test_pattern_mode;
    bool sensor_test_pattern_mode_change;

    mtk_sensor_test_pattern_mode()
        : sensor_test_pattern_mode(-1)
        , sensor_test_pattern_mode_change(0)
    {}
};

/**
 * Describe sensor test pattern, include mode and data
 *
 * @test_pattern_mode: reference mtk_sensor_test_pattern_mode.
 * @test_pattern_data: reference mtk_sensor_test_pattern_data.
 */
struct mtk_sensor_test_pattern {
    mtk_sensor_test_pattern_mode test_pattern_mode;
    mtk_sensor_test_pattern_data test_pattern_data;
    mtk_sensor_test_pattern()
        : test_pattern_mode()
        , test_pattern_data()
    {}
};

/**
* AOV init input params
*
* @sensor_mode: sensor mode
* @sensor_width: tg width
* @sensor_height: tg height
* @fps: AOV mode fps
* @sensor_static_info_array: static sensor info of all sensor
* @sensor_init_dynamic_info: dynamic sensor info
* @cal_aa: camera calibration data
*/
struct mtk_aov_init {
  uint32_t sensor_mode = 0;
  uint32_t sensor_width = 0;
  uint32_t sensor_height = 0;
  uint32_t fps = 0;
  int32_t app_mode = 0;
  MFLOAT fno = 0;
  MFLOAT focal_length = 0;
  SensorStaticInfo sensor_static = {};
  mtk::hal3a::SensorInitialDynamicInfo sensor_dynamic = {};
  CAM_CAL_2A_DATA_STRUCT cal_aa = {};
};

/*****************************************************************************
 * Config Input
 *****************************************************************************/
/*
 * Mediatek AE statistics (AAHO).
 *  @stat_width: source width of the statistics
 *  @state_height: source height of the statistics
 *  @ae_stat_r: r channel stat of AE statistics
 */
struct IrisInformation {
  int32_t iris_status;
  int32_t iris_position;
  int32_t previous_iris_position;
  int64_t moving_timestamp;
  int64_t previous_moving_timestamp;
  int32_t (*p_DeltaEV_LUT)[100];
  float fn_cali;
};

struct mtk_3a_config {
  std::array<SensorStaticInfo, kMaxSensorCnt> sensor_static_info_array;
  mtk::hal3a::SensorInitialDynamicInfo sensor_init_dynamic_info;
  mtk_hal3a_config control_config;
  NSCam::IMetadata static_meta;
  // V4L2 param
  /************ Common ************/
  uint64_t request_id = RequestId::kUseDefaultId;
  uint32_t sensor_idx;
  uint32_t sensor_mode;
  bool is_subsample_mode;
  uint8_t capture_intent = MTK_CONTROL_CAPTURE_INTENT_PREVIEW;
  int64_t capture_feature;
  /************ Tuning Info ************/
  int64_t tuning_feature;
  int64_t sensor_feature;
  int32_t custom_feature;
  int64_t tuning_feature_cap;
  int32_t custom_feature_cap;
  int32_t custom_feature2;
  int32_t custom_feature_cap2;
  int32_t custom_00;
  int32_t zoom_ratio = 100;
  uint32_t target_size_w;
  uint32_t target_size_h;
  /************ sensor info  ************/
  mtk::hal3a::SensorConfigDynamicInfo sensor_config_dynamic_info;
  mtk::hal3a::SensorPerframeDynamicInfo sensor_perframe_dynamic_info;
  ori orientation;
  bool sub_flash_enable;
  uint32_t tg_width;
  uint32_t tg_height;
  float fno;
  float focal_length;
  /************ sync3a info  ************/
  int32_t feature_mode;
  /************ ae info  ************/
  int32_t ae_target_mode;
  int32_t ae_min_fps = 5000;
  int32_t ae_max_fps = 30000;
  int32_t ae_sensor_min_fps = 0;
  int32_t ae_sensor_max_fps = 0;
  int32_t ae_valid_exp;
  int32_t ae_target_mode_next = -1;
  int32_t ae_valid_exp_next = -1;
  uint32_t ae_sensor_mode_next = -1;
  int64_t ae_sensor_feature_mode_next = -1;
  /************ feature  ************/
  int32_t multiexp_hdr_mode;
  bool aov_enable;
  uint8_t face_detect_mode = MTK_STATISTICS_FACE_DETECT_MODE_OFF;
  bool is_fd_enable = false;
  bool remosaic_enable = false;
  bool is_keep_streaming_info = false;
  bool ois_update_af_dac = false;
  uint8_t is_ais_enable = 0;
  /************ ltm info  ************/
  int32_t isp_fus_num;
  /************ Iris info  ************/
  IrisInformation iris_info;
  /************ Others  ************/
  uint8_t face_num;
  MtkFlashType flash_type;
  int32_t eisMargin;
  /************ Peripheral sensors info  ************/
  string als_sensor_name[2];
  string flicker_sensor_name[2];
  string color_sensor_name[2];
  bool light_sensor_flow_enable;
  int32_t light_sensor_output;
  /************ RGBW info  ************/
  int32_t sensor_rgbw_mode = -1;  /// -1 represent no w channel of sensor
  /************ 3AHAL Customize plug-in  ************/
  // [3AHAL Customize plug-in]
  // reference to mtk_3a_config_custom from aaa_hal_custom.h
  void* p_3a_config_custom = nullptr;
};

/****************************************************************************
 * Perframe Set Param
 *****************************************************************************/
struct mtk_3a_param {
  uint64_t request_id;
  uint64_t stt_id = 0xffffffffffffffff;
  bool is_dummy_request = false;
  bool skip_exposure = false;
  bool is_initial_request = false;
  bool is_start_cap = false;
  Mtk3AScenario capture_scenario = Mtk3AScenario::kNoneScenario;
  bool is_critical_frame;
  uint32_t flash_stage = 0;
  // --------- app metadata --------
  // common tag
  uint8_t control_mode = MTK_CONTROL_MODE_AUTO;
  uint8_t scene_mode;
  uint8_t capture_intent = MTK_CONTROL_CAPTURE_INTENT_PREVIEW;
  uint8_t inflight_capture;
  // ae tag
  uint8_t ae_lock;
  uint8_t ae_mode = 1;
  uint8_t ae_precap_trigger;
  uint8_t ae_anti_banding_mode;
  int64_t sensor_frame_duration;
  int64_t sensor_exposure;
  int32_t sensor_sensitivity;
  int32_t ae_exp_index;
  float ae_exp_step = 5;
  int32_t ae_min_fps = 5000;
  int32_t ae_max_fps = 30000;
  mtk_3a_regions ae_region = {};
  uint8_t black_level_lock;
  bool set_converge;
  bool skip_ae_calc = false;
  // awb tag
  uint8_t awb_lock;
  uint8_t awb_mode = 1;
  uint8_t color_correct_mode = MTK_COLOR_CORRECTION_MODE_FAST;
  std::array<float, kMaxColorGainsCount> color_correct_gain = {0};
  std::array<float, kMaxColorMatsCount> color_correct_mat = {0};
  bool awb_default_pregain1 = false;
  int img_orientation = 0;
  // af tag
  uint8_t af_mode = 5;
  uint8_t af_trigger;
  float af_focus_distance = -1;
  int32_t af_zoom_ratio = -1;
  int32_t af_zoom_stop;
  mtk_3a_regions af_region = {};
  uint8_t lens_ois_mode = MTK_LENS_OPTICAL_STABILIZATION_MODE_OFF;
  mutable bool af_notify_timeout = false;
  // flash
  uint8_t strobe_mode;
  MtkFlashType flash_type = kNoFlash;
  // shading
  uint8_t shading_mode = MTK_SHADING_MODE_FAST;
  uint8_t shadingmap_mode = MTK_STATISTICS_LENS_SHADING_MAP_MODE_OFF;
  uint8_t tonemap_mode = MTK_TONEMAP_MODE_FAST;
  bool lock_ratio;
  bool lock_shading = false;
  // sesnor
  mtk_sensor_test_pattern sensor_test_pattern = mtk_sensor_test_pattern();
  int32_t prolong_frame_length = 0;
  // feature
  uint8_t face_detect_mode;
  int32_t face_detect_force;
  int32_t mfb_mode = MTK_MFNR_FEATURE_MFB_OFF;
  // vendor
  int32_t ae_custom_pline_mode;
  int32_t ae_manual_pline_idx;
  int32_t ae_iso_speed_mode;
  uint8_t ae_meter_mode;
  int32_t ae_convergence_speed = 0;
  int32_t ae_custom_metering_table_mode =
          MTK_3A_FEATURE_AE_CUSTOM_METERING_TABLE_OFF;
  int32_t ae_clusive_roi_mode =
          MTK_3A_FEATURE_AE_CLUSIVE_ROI_OFF;
  std::vector<uint8_t> ae_custom_metering_table;
  std::vector<int32_t> ae_pline_anchor;
  std::vector<int32_t> ae_clusive_roi;
  std::vector<int32_t> ae_manualarea_roi;
  std::vector<int32_t> stt_ae_manualarea_roi;
  int32_t flash_cali_en = 0;
  int32_t awb_convergence_speed;
  int32_t awb_warmstart_enable;
  std::vector<uint32_t> ae_hdr_ratio;  // {NE/SE, NE/ME}
  int32_t convert_partial_result_option =
          MTK_3A_FEATURE_TURN_OFF_CONVERT_PARTIAL_RESULT;
  // --------- hal metadata --------
  // common tag
  bool repeat_tag;
  bool get_exif;
  bool is_center_region;
  int32_t imgo_type;
  int32_t app_mode;
  int32_t zoom_ratio = 100;
  uint32_t target_size_w;
  uint32_t target_size_h;
  mtk_3a_area prv_crop_region = {};
  mtk_3a_area stt_prv_crop_region = {};
  mtk_3a_area prv_crop_normalize_region = {};
  int32_t low_fps = MTK_MULTICAM_LOW_FPS_OFF;
  uint8_t remosaic_enable = 0;
  uint8_t is_hqc = 0;
  uint8_t force_3a_calc_done = 0;
  // ae tag
  int32_t ae_target_mode;
  std::vector<int32_t> ae_exp_level;
  mtk_3a_custom_param custom_param = {};
  int32_t ae_valid_exp;
  int32_t denoise_mode;
  int32_t ae_sensor_min_fps = 0;
  int32_t ae_sensor_max_fps = 0;
  int32_t ae_hal_exp_index = 0;
  mtk_manual_ev_control manual_ev_ctrl = {};
  // awb tag
  uint8_t mwb_cct;
  // af tag
  bool pause_af;
  bool gyro_valid;
  NSCam::Utils::SensorData gyro_data;
  bool acce_valid;
  NSCam::Utils::SensorData acce_data;
  bool light_valid;
  NSCam::Utils::SensorData light_data;
  bool als_all_valid[2];
  std::vector<NSCam::Utils::SensorData> als_data_all[2];
  bool flicker_valid[2];
  NSCam::Utils::SensorData flicker_data[2];
  bool color_valid[2];
  NSCam::Utils::SensorData color_data[2];
  bool is_stagger;
  bool is_mstream;
  // flash
  strobe_drv_info flash_info = {};
  bool is_flash_force_off;
  bool flash_full_cali_en = false;
  bool flash_fast_cali_en = false;
  bool pre_flash = false;
  bool precap_flash = false;
  // ltm
  int32_t isp_fus_num;
  // feature
  int32_t subsample_sync_info;  // for HAL3A modules subsampling
  int32_t multiexp_hdr_mode;
  uint8_t hdr_mode;
  mtk_3a_fast_switch_param fast_switch_param;
  uint8_t face_num;
  bool is_fd_ready;
  bool is_fd_enable;
  MtkCameraFaceMetadata faces = {};
  Mtk3AOTInfo ot_info;
  Mtk3AGFInfo gf_info;
  bool is_seamless_cap = false;
  // Stereo Feature
  mtk_sync3a_control_info r_sync3a_control_info;
  mtk_sync3a_control_info stt_sync3a_control_info;
  /************ Tuning Info ************/
  int64_t tuning_feature;
  int64_t sensor_feature;
  int32_t custom_feature;
  int64_t tuning_feature_cap;
  int32_t custom_feature_cap;
  int32_t custom_feature2;
  int32_t custom_feature_cap2;
  int32_t custom_00;
  // sync3a
  int32_t  sync2a_mode = kSYNC2A_MODE_OFF;
  uint32_t master_idx;
  int32_t awb_master_idx;
  int32_t ae_master_idx;
  // --------- other param --------
  IrisInformation iris_info;
  bool is_notify_capture_done = false;  /// Notify is capture done
  NSCam::Feature::EISCache::EISCrop eis_crop;
  bool is_get_aov_db = false;
  /************ RGBW info  ************/
  int32_t sensor_rgbw_mode = -1;  /// -1 represent no w channel of sensor
  MtkTaskAction task_af_action = MtkTaskAction::kActIdle;
  // [3AHAL Customize plug-in]
  // reference to mtk_3a_param_custom  from aaa_hal_custom.h
  void* p_3a_param_custom = nullptr;
};

/*****************************************************************************
 * Perframe Input
 *****************************************************************************/
struct mtk_buf_info {
  uint64_t driver_frame_id = 0;
  mutable uint64_t request_id = 0;
  mutable uint64_t ae_setting_id = kInvalidSettingId;
  mutable uint64_t tone_setting_id = kInvalidSettingId;
  mutable uint64_t awb_setting_id = kInvalidSettingId;
  mutable uint64_t af_setting_id = kInvalidSettingId;
  mutable uint64_t afasst_setting_id = kInvalidSettingId;
  mutable uint64_t flicker_setting_id = kInvalidSettingId;
  mutable uint64_t flash_setting_id = kInvalidSettingId;
  mutable uint64_t lsc_setting_id = kInvalidSettingId;
  mutable uint64_t ai3a_setting_id = kInvalidSettingId;
  mutable uint64_t ir_setting_id = kInvalidSettingId;
  mutable uint64_t cac_setting_id = kInvalidSettingId;
  mutable uint64_t sensor_setting_id = kInvalidSettingId;
  uint64_t sof_timestamp;
  bool is_reliable;
  MtkSttBufFlashState flash_state;
  // ai3ao info
  int32_t crop_rect_x;
  int32_t crop_rect_y;
  int32_t crop_rect_width;
  int32_t crop_rect_height;
  // algo setting, will be update by Hal3AImp
  mutable mtk_buf_ae_info ae_stat_info;
  mutable std::array<uint8_t, MTK_CAM_UAPI_ROI_MAP_BLK_NUM> aai_map;
};

struct mtk_stt_buf {
  const mtk_cam_uapi_meta_raw_stats_0* buf;
  int32_t fd;
};

struct mtk_afo_buf {
  const mtk_cam_uapi_meta_raw_stats_1* buf;
  int32_t fd;
};

struct mtk_ai3ao_buf {
  const void* buf;
  int32_t fd;
};

struct mtk_camsv_buf {
  const mtk_cam_uapi_meta_camsv_stats_0* buf;
  int32_t fd;
  int32_t node_id;
  int32_t channel_id;
  int32_t feature_type;
};

struct mtk_mraw_buf {
  const mtk_cam_uapi_meta_mraw_stats_0* buf;
  int32_t fd;
  int32_t node_id;
  int32_t channel_id;
  int32_t feature_type;
};

struct custom_aao_buf {
  void* buf = nullptr;
  uint32_t buf_size = 0;
};

struct mtk_af_request {
  /********* Scenario ********/
  mutable Mtk3AScenario scenario;  // preview, capture, postcap

  /********* Common **********/
  mtk_buf_info buf_info;
  mtk_afo_buf afo_buf;
  custom_aao_buf custom_aao;
  mtk::hal3a::OisMvResult oismv_result;
  //
  MtkFlashStatus flash_status;
  MtkFlashType flash_type;
  MtkFlash3AAction flash_3a_action;
  mtk::hal3a::SensorPerframeDynamicInfo sensor_perframe_dynamic_info;
  NSCam::TuningUtils::NddData ndd_data;
  NSCam::TuningUtils::eCategory ndd_category;

  /************ AE ***********/
  /************ AWB ***********/
  /************ AF ***********/
  // uint32_t cmd_trigger_af;
  // af data
  VcmFocusInformation focus_info;
  OpticalZoomInformation ozoom_info;

  /************ AFAsst ***********/
  TofInfo tof_info;
  /************ Flash ***********/
  /************ Shading ***********/
};

struct mtk_me_buf_info {
  void* p_buf;            // me buffer address
  int32_t fd;            // me buffer fd
  uint32_t buf_size;    // me buffer size
  uint32_t buf_strides;  // me buffer strides
  uint32_t data_width;  // me data width
  uint32_t data_height;  // me data height
};

struct mtk_me_result {
  bool is_valid;         // is me result valid or not
  uint32_t mag_num;     // magic number
  uint64_t time_stamp;  // timestamp
  mtk_me_buf_info pReserved_1;
  mtk_me_buf_info pReserved_3;
  mtk_me_buf_info pReserved_2;
  mtk_me_buf_info pReserved_4;
  mtk_me_buf_info pReserved_5;
};

struct mtk_3a_request {
  /********* Scenario ********/
  mutable Mtk3AScenario scenario;  // preview, capture, postcap
  bool is_hqc = false;
  bool is_critical_frame = false;

  /********* Common **********/
  mtk_buf_info buf_info;
  mtk_stt_buf stt_buf;
  mtk_ai3ao_buf ai3ao_buf;
  mtk_camsv_buf multi_camsv_buf[MAX_VC_INFO_CNT];
  mtk_mraw_buf multi_mraw_buf[MAX_VC_INFO_CNT];
  custom_aao_buf custom_aao;
  mtk_me_result me_result;
  mtk::hal3a::GyroMvResult gyromv_result;
  mtk::hal3a::OisMvResult oismv_result;

  MtkFlashStatus flash_status;
  MtkFlashType previous_flash_type;
  MtkFlashType flash_type;
  MtkFlash3AAction flash_3a_action;
  NSCam::TuningUtils::NddData ndd_data;
  NSCam::TuningUtils::eCategory ndd_category;

  // af data
  VcmFocusInformation focus_info;
  OpticalZoomInformation ozoom_info;

  /************ AFAsst ***********/
  TofInfo tof_info;
  /************ AE ***********/
  /************ AWB ***********/
  /************ AF ***********/
  // af data

  /************ AFAsst ***********/
  /************ Flash ***********/
  /************ Shading ***********/
};

struct mtk_3a_ext_request {};
struct mtk_3a_ext_result {};

/*****************************************************************************
 * Perframe Output
 *****************************************************************************/
struct mtk_ae_result {
  uint32_t u4RequestNum;
  bool skip_ae_calc;
  bool ae_stable;
  uint8_t ae_state;
  int32_t i4AESoftStable = 0;
  int16_t ae_face_diff_index;
  int32_t auto_hdr_result;
  int32_t sensor_sensitivity;
  int32_t sensor_gain;
  int32_t isp_gain;
  int32_t lux_index;
  int32_t sensor_frame_rate;
  int32_t ae_real_lv_x10;
  int32_t ev_comp;
  int32_t ev_index;
  int64_t sensor_exposure_time;
  int64_t sensor_frame_duration;
  int64_t sensor_exposure_line_count;
  uint64_t padding_sensor_line = 0;
  uint64_t padding_sensor_exp = 0;
  ae_exposure_setting_table ae_exp_table;
  // ae_exposure_setting_table ae_exp_table_w;
  //
  bool aai_enable;
  // std::array<uint8_t, MTK_CAM_UAPI_ROI_MAP_BLK_NUM> aai_map;
  std::vector<int32_t> area;
  uint32_t iris_target_step;
  // mtk_hal3a_ae_info for MW User
  mtk_hal3a_ae_info perframe_output;
  void* p_ae_alg_data;
  int32_t ae_alg_data_size;
  // SAT
  bool bDisplayInvalid;
  uint8_t test_pattern_mode = 0;
  bool bIsDummyRequest = 0;

  // [3AHAL Customize plug-in]
  void* p_ae_output_info_custom = nullptr;
};

struct mtk_flash_result {
  uint8_t sub_flash_state;
  uint8_t algo_version;
  int32_t panel_rgb;
  int32_t hardwareChannelEn;
  bool main_flash;      // TODO(Muse) : isMainFlash
  bool pre_flash;       // TODO(Muse) : isPreFlash
  StrobeHalInfo drv_setting;
  StrobeHalInfo ai_flash_drv_setting;
  strobe_duty_setting duty_setting[STROBE_HAL_SCENARIO_NUM];
  mtk_hal3a_flash_info perframe_output;
  bool cali_flash_en = 0;
  int32_t flash_cali_state = 0;
  int32_t flash_cali_result = 0;
  bool flash_bv_trigger;
  uint32_t padding_sensor_line = 0;
  uint64_t padding_sensor_exp = 0;
  // [3AHAL Customize plug-in]
  void* p_flash_output_info_custom = nullptr;
};

/**
 * Describe flicker calculation result.
 * @flicker_state: flicker state
 * @see FLK_DETECT_REUSLT_T
 * @sensor_flicker_adjustment: flicker adjustment of sensor
 */
struct mtk_flk_result {
  uint8_t flicker_state = 0;
  bool sensor_flicker_adjustment = false;
  // [3AHAL Customize plug-in]
  void* p_flicker_output_info_custom = nullptr;
};

struct mtk_awb_result {
  uint8_t awb_state;
  std::array<int32_t, kNumAwbGains> awb_gain;
  int32_t awb_gain_scale_uint;
  int32_t awb_color_temperature;
  int32_t awb_stt_num;
  std::array<int32_t, kNumAwbRange> awb_available_range;
  std::array<float, kMaxColorGainsCount> color_correct_gain;
  std::vector<int32_t> area;
  mtk_hal3a_awb_info perframe_output;
  // [3AHAL Customize plug-in]
  void* p_awb_output_info_custom = nullptr;
};

struct mtk_af_result {
  uint8_t af_state;
  uint8_t lens_state;
  bool is_af_focused;
  bool is_focus_finish;

  // lens
  float lens_focus_distance;
  int32_t lens_zoom_ratio;
  int32_t lens_zoom_stop;
  std::array<float, kNumLensFocusRange> lens_focus_range;
  int32_t lens_position;
  OpticalZoomParameter ozoom_param;
  std::vector<int32_t> area;

  // mtk_hal3a_af_info for MW User
  mtk_hal3a_af_info perframe_output;
  // [3AHAL Customize plug-in]
  void* p_af_output_info_custom = nullptr;
};

struct mtk_lens_result {
  int32_t lens_position;
  bool is_focus_finish;
  OpticalZoomParameter ozoom_param;
  // early call back hint
  uint8_t af_state = 0;
};

struct mtk_af_assist_result {
  uint32_t pd_reg_size;
  uint16_t* p_pd_register;
  mtk_hal3a_pd_info pd_perframe_output;
  uint32_t pd_info;
  // [3AHAL Customize plug-in]
  void* p_af_assist_output_info_custom = nullptr;
};

struct mtk_shading_result {
  uint32_t lsc_width;
  uint32_t lsc_height;
  uint32_t table_offset;
  uint32_t table_size;
  NSCam::IMetadata::Memory lsc_data;
  NSCam::IMetadata::Memory tsf_data;
  NSCam::IMetadata::Memory lsc_data_w;
  // [3AHAL Customize plug-in]
  void* p_lsc_output_info_custom = nullptr;
};

struct mtk_ir_result {
  uint32_t ir_status;
  // [3AHAL Customize plug-in]
  void* p_ir_output_info_custom = nullptr;
};

struct mtk_ai3a_result {
  std::vector<uint64_t> v_finished_request_id;
  void* sa_buf;
  int32_t sa_dumpsize;
  void* ga_buf;
  int32_t ga_bufsize;
  void* fa_buf;
  int32_t fa_dumpsize;
  mtk_hal3a_ai3a_info perframe_output;
  // [3AHAL Customize plug-in]
  void* p_ai3a_output_info_custom = nullptr;
};

struct mtk_tone_result {
  void* p_ltm_alg_data;
  int32_t ltm_alg_data_size;
  void* p_me_tcy_in_workbuf_data;
  int32_t me_tcy_in_workbuf_data_size;
  void* p_me_tcy_fst_o_data;
  int32_t me_tcy_fst_o_data_size;
  void* p_tcyso;
  int32_t tcyso_size;
  NSCam::IMetadata::Memory ltm_data;
  NSCam::IMetadata::Memory ltm_data_w;
  // [3AHAL Customize plug-in]
  void* p_tone_output_info_custom = nullptr;
};

struct mtk_cac_result {
  uint32_t table_size;
  NSCam::IMetadata::Memory cac_table;
};

// #define MTK_PDP_HW_NUM 4
// struct mtk_pdp_result {
//   uint32_t used_num;
//   uint32_t vc_feature[MTK_PDP_HW_NUM];
//   mtk_cam_uapi_meta_mraw_stats_cfg mraw_meta[MTK_PDP_HW_NUM];
// };

struct mtk_sensor_result {
  uint8_t flicker_status;
  uint8_t flicker_confidence;
  uint16_t flicker_frequency;
  uint8_t flicker_ac_dc_ratio_x100;
  // [3AHAL Customize plug-in]
  void* p_sensor_output_info_custom = nullptr;
};

/**
 * @brief 3a calculation result
 * @details 3a update result after 3a calculation
 *
 * @request_id: request number of metadata
 * @ae_result: save ae result
 * @awb_result: save awb result
 * @af_result: save af result
 * @afasst_result: save pdaf result
 * @flash_result: save flash result
 * @flk_result: save flicker result
 * @shading_result: save shading result
 * @ir_result: save ir result
 * @tone_result: save tone result
 * @cac_result: save cac result
 * @pdp_result: save pdp result
 * @pde_result: save pde result
 * @sensor_result: save sensor result
 * @standard_exif: save standard exif result
 * @debug_3a_info: save 3a debug result
 * @debug_isp_info: save isp debug result
 */
struct mtk_3a_result {
  uint64_t request_id;
  uint64_t stt_id;
  mtk_ae_result ae_result;
  mtk_awb_result awb_result;
  mtk_af_result af_result;
  mtk_af_assist_result afasst_result;
  mtk_flash_result flash_result;
  mtk_flk_result flk_result;
  mtk_shading_result shading_result;
  mtk_ir_result ir_result;
  mtk_ai3a_result ai3a_result;
  mtk_tone_result tone_result;
  mtk_cac_result cac_result;
  mtk_sensor_result sensor_result;
  mtk_3a_exif standard_exif;
  std::unique_ptr<AAA_DEBUG_INFO1_T> debug_3a_info;
  std::unique_ptr<AAA_DEBUG_INFO2_T> debug_isp_info;

  mtk_3a_result(): request_id(0),
                   standard_exif{}
  {}

  explicit mtk_3a_result(const mtk::hal3a::v1_0::mtk_3a_result& result):
    request_id(result.request_id),
    stt_id(result.stt_id),
    ae_result(result.ae_result),
    awb_result(result.awb_result),
    af_result(result.af_result),
    afasst_result(result.afasst_result),
    flash_result(result.flash_result),
    flk_result(result.flk_result),
    shading_result(result.shading_result),
    ir_result(result.ir_result),
    ai3a_result(result.ai3a_result),
    tone_result(result.tone_result),
    cac_result(result.cac_result),
    sensor_result(result.sensor_result),
    standard_exif(result.standard_exif) {
    if (result.debug_3a_info) {
      debug_3a_info =
            std::make_unique<AAA_DEBUG_INFO1_T>(*result.debug_3a_info);
      debug_isp_info =
            std::make_unique<AAA_DEBUG_INFO2_T>(*result.debug_isp_info);
    }
  }

  mtk_3a_result& operator=(const mtk::hal3a::v1_0::mtk_3a_result& result) {
    request_id = result.request_id;
    stt_id = result.stt_id;
    ae_result = result.ae_result;
    awb_result = result.awb_result;
    af_result = result.af_result;
    afasst_result = result.afasst_result;
    flash_result = result.flash_result;
    flk_result = result.flk_result;
    shading_result = result.shading_result;
    ir_result = result.ir_result;
    ai3a_result = result.ai3a_result;
    tone_result = result.tone_result;
    cac_result = result.cac_result;
    sensor_result = result.sensor_result;
    standard_exif = result.standard_exif;
    if (result.debug_3a_info) {
      debug_3a_info =
            std::make_unique<AAA_DEBUG_INFO1_T>(*result.debug_3a_info);
      debug_isp_info =
            std::make_unique<AAA_DEBUG_INFO2_T>(*result.debug_isp_info);
    }
    return *this;
  }
};

struct mtk_3a_key_result {
  uint64_t request_id = 0;
  uint64_t stt_id = 0;
  bool skip_ae_calc = false;
  bool ae_stable = false;
  bool flash_bv_trigger = false;
  bool is_capture_end = false;
  uint8_t ae_state = 0;
  uint8_t af_state = 0;
  int32_t duty = 0;
  int32_t dutyLt = 0;
  uint32_t pd_reg_size = 0;
  uint32_t iris_target_step = 0;
  uint32_t ir_status = 0;
  bool must_ret_stt_buf = false;
  uint64_t stt_done_list[STT_BUF_DEPTH] =
    {0xffffffffffffffff, 0xffffffffffffffff, 0xffffffffffffffff,
     0xffffffffffffffff, 0xffffffffffffffff, 0xffffffffffffffff};
};

struct mtk_setting_result {
  uint64_t request_id = kUseDefaultId;
  uint32_t flash_padding_sensor_line = 0;
  uint64_t flash_padding_sensor_exp = 0;
};

struct mtk_result_event {
  // Flag
  bool is_force_update = false;
  bool is_camsys_change = false;
  bool is_first_n_frame_enq = false;
  uint64_t first_n_frame_enq_id = 0;
  uint64_t camsys_enq_id = 0;
  // Data
  mtk_camsys_info camsys_info = {};
};

struct mtk_result_of_camsys_change {
  mtk_cam_uapi_ltms_param_prot ltms_param;
  mtk_cam_uapi_regmap_raw_ltms ltms_r1;
  mtk_cam_uapi_regmap_raw_ltm ltm_r1;
  mtk_cam_uapi_ltms_param_prot ltms_param_w;
  mtk_cam_uapi_regmap_raw_ltms ltms_r1_w;
  mtk_cam_uapi_regmap_raw_ltm ltm_r1_w;
};

struct mtk_hw_initial_setting {
  ae_exposure_setting_table ae_exp_table;
  int32_t sensor_frame_rate;
};

struct mtk_3a_sensor_info {
  mutable std::mutex sensor_info_lock;
  uint32_t frm_cnt = 0;
  std::array<SensorStaticInfo, kMaxSensorCnt> sensor_static_info_array;
  SensorStaticInfo sensor_static_info;
  mtk::hal3a::SensorPerframeDynamicInfo sensor_perframe_dynamic_info;
};

struct mtk_3a_stt {
  uint64_t stt_num = 0xffffffffffffffff;
  uint8_t frm_cnt = 0;
};

struct mtk_wb_remap_out {
  int32_t bss_awbgain_r;
  int32_t bss_awbgain_g;
  int32_t bss_awbgain_b;
  int32_t bss_debug_info[39];

  mtk_wb_remap_out()
     : bss_awbgain_r(0),
       bss_awbgain_g(0),
       bss_awbgain_b(0),
       bss_debug_info{0} {}
};

/*****************************************************************************
 * CAT log struct
 *****************************************************************************/
struct mtk_3a_cat_log {
  bool is_initial_request;
  bool dummy;
  bool skip_exposure_setting;
  bool enq_no_sync;
  uint32_t sync2aSetting_request_id;

  mtk_3a_cat_log()
        : is_initial_request(0)
        , dummy(0)
        , skip_exposure_setting(0)
        , enq_no_sync(0)
        , sync2aSetting_request_id(0)
    {}
};

/****************************************************************************
 * Custom structures
 *****************************************************************************/
/**
 * @brief prepare custom 3a calculation date
 */
struct mtk_custom_calculation_data {};

struct mtk_hal3a_partial_result {
  // parsed from metadata in setControl stage
  bool af_trigger;
  int32_t convert_partial_result_option =
          MTK_3A_FEATURE_TURN_OFF_CONVERT_PARTIAL_RESULT;

  // 3A result
  int32_t ae_seamless_smooth_result;
  int32_t af_state;

  // custom result
  mtk_3a_result_custom custom_result;
};

};  // namespace v1_0

namespace v2_0 {
struct mtk_3a_custom_param : v1_0::mtk_3a_custom_param {};
struct mtk_3a_start : v1_0::mtk_3a_start {};
struct mtk_3a_stop : v1_0::mtk_3a_stop {};
struct mtk_3a_config : v1_0::mtk_3a_config {};
struct mtk_3a_param : v1_0::mtk_3a_param {};
struct mtk_3a_request : v1_0::mtk_3a_request {};
struct mtk_3a_result : v1_0::mtk_3a_result {};
struct mtk_3a_ext_request : v1_0::mtk_3a_ext_request {};
struct mtk_3a_ext_result : v1_0::mtk_3a_ext_result {};
};  // namespace v2_0

};      // namespace hal3a
};      // namespace mtk
#endif  // INCLUDE_MTKCAM_CORE_AAAHAL_AAA_HAL_AAA_HAL_DEF_H_
