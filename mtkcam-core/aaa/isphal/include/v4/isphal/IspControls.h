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

#ifndef AAA_ISPHAL_INCLUDE_V4_ISPHAL_ISPCONTROLS_H_
#define AAA_ISPHAL_INCLUDE_V4_ISPHAL_ISPCONTROLS_H_

// public interfaces
#include <mtkcam-interfaces/isphal/Buffer.h>      // mtk::isphal::Buffer
#include <mtkcam-interfaces/isphal/Predefines.h>  // MTK_ISPHAL_ALIGN_DEFAULT
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <mtkcam-interfaces/utils/sys/sensor_type.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>

// core interfaces
#include <mtkcam-core/isphal/IspControlBasic.h>

// private interfaces
#include <isphal/utils/ImageFormats.h>
#include <isphal/utils/Size.h>

// 3a interfaces
#include <common/include/aaa_mgr_public_if.h>

// ae info
#include <mtkcam-core/aaahal/ae_mgr/ae_flow_params.h>

// ScenarioRecorder
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

// NDD
#include <mtkcam-interfaces/utils/ndd/INdd.h>
using NSCam::TuningUtils::eCategory;
using NSCam::TuningUtils::eModule;
using NSCam::TuningUtils::INdd;
using NSCam::TuningUtils::NddCommon;
using NSCam::TuningUtils::NddData;

#include "MappingInfo.h"
#include "ControlPoolHandler.h"

// Custom
#include <isp_tuning/isp_tuning.h>
#include <isp_tuning_cam_info.h>
#include <camera_custom_isp_nvram.h>

#include <bitset>   // std::bitset
#include <cstdint>  // uint32_t, int32_t
#include <mutex>
#include <array>

namespace mtk {
namespace isphal {
namespace v1_0 {

/**
 * Configuration for ISP HAL while configuring.
 */
struct IspConfigContrl {
  mtk::isphal::Size sensor_size;
};

/**
 * ImageDescritor describes the information that the related image.
 *  @width: The width of the image in pixels.
 *  @height: The height of the image in pixels.
 *  @format: The image format of the image, where the format should be the one
 *      that ISP hal knows.
 */
struct ImageDescriptor {
  size_t width;
  size_t height;
  mtk::isphal::ImageFormat format;

  ImageDescriptor()
      : width(0),
        height(0),
        format(kImageFormatUndef){}
};

// NDD data
struct NddInfo{
  NddData ndd_data;
  eCategory ndd_category;
};

enum P1YuvPath {
  kP1FdPath = 0x0001,
  kP1DepthPath = 0x0010,
  kP1PreviewYuv = 0x0100,
};

/**
 * Control mode hint, gives to default value
 * kControlModeOff(0).
 *  @kControlModeOff: Disable DIP DCE for cts_TEST pass
 *  @kControlModeOn
 */
enum ControlMode {
  kControlModeOff = 0,
  kControlModeOn,
};

/**
 * Edge mode. gives to default value
 * kEdgeModeOn(0).
 *  @kEdgeModeOn: Enabel edge enhancement to ISP
 *  @kEdgeModeOff:Disable edge enhancement to ISP
 */
enum EdgeMode {
  kEdgeModeOn = 0,
  kEdgeModeOff,
};

/**
 * Noise reduction mode. gives to default value
 * kNoiseReductionModeOn(0).
 *  @kNoiseReductionModeOn: Enabel noise reduction to ISP
 *  @kNoiseReductionModeOff:Disable noise reduction to ISP
 */
enum NoiseReductionMode {
  kNoiseReductionModeOn = 0,
  kNoiseReductionModeOff,
};

/**
 * Color correction mode. gives to default value
 * kColorCorrectionModeAuto(0).
 *  @kColorCorrectionModeAuto:   Set color colorection matrix by tuning.
 *  @kColorCorrectionModeManual: Use the user color colorection matrix
 */
enum ColorCorrectionMode {
  kColorCorrectionModeAuto = 0,
  kColorCorrectionModeManual,
};

/**
 * Color correction transform.
 *  manual color correction matrix if ColorCorrectionMode is 1
 *  @mat: 3 x 3 matrix
 *   _                _
 *  | mat0  mat1  mat2 |
 *  | mat3  mat4  mat5 |
 *  |_mat6  mat7  mat8_|
 */
struct ColorCorrectionTransform {
  float mat[9];
};

/**
 * Sensor test pattern mode. gives to default value
 * kSensorTestPatternModeOff(0).
 *  @kSensorTestPatternModeOff: Set color colorection matrix by tuning.
 *  @kSensorTestPatternModeOn: Use the user color colorection matrix
 */
enum SensorTestPatternMode {
  kSensorTestPatternModeOff = 0,
  kSensorTestPatternModeOn,
};

/**
 * Tone Map mode. gives to default value
 * kToneMapModeAuto(0).
 *  @kToneMapModeAuto:  Set tone map curve by tuning.
 *  @kToneMapModeMaual: Use the user tone map curve.
 */
enum ToneMapMode {
  kToneMapModeAuto = 0,
  kToneMapModeMaual,
};

/**
 * Size of toneMap curve in byte
 * Only Support linear toneMap curve
 */
enum { ISP_TONE_MAP_CURVE_SIZE = 101 };

/**
 * Tone map curve.
 *  manual tone map curve if ToneMapMode is 1
 * red:     red channel for range 0~1, control points (x, y)
 * green: green channel for range 0~1, control points (x, y)
 * blue:   blue channel for range 0~1, control points (x, y)
 */
struct ToneMapCurve {
  int32_t red_Cnt;
  float red[ISP_TONE_MAP_CURVE_SIZE*2];
  int32_t green_Cnt;
  float green[ISP_TONE_MAP_CURVE_SIZE*2];
  int32_t blue_Cnt;
  float blue[ISP_TONE_MAP_CURVE_SIZE*2];
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * Tuning update mode.
 *  @kTuningUpdModeDefault: Default mode, usually caller gives this.
 *  @kTuningUpdModePartialKeep: keep existed parameters but some parts will be
 * updated;
 *  @kTuningUpdModeAllKeep: keep all existed parameters (force mode)
 *  @kTuningUpdModeLPCNR1: Special case for LPCNR Pass1
 *  @kTuningUpdModeLPCNR2: Special case for LPCNR Pass2
 */
enum TuningUpdateMode {
  kTuningUpdModeDefault = 0,
  kTuningUpdModePartialKeep = 1,
  kTuningUpdModeAllKeep = 2,
  kTuningUpdModeLPCNR8Bit_1 = 3,
  kTuningUpdModeLPCNR8Bit_2 = 4,
  kTuningUpdModeCShots = 5,
  kTuningUpdModeLPCNR10Bit_1 = 6,
  kTuningUpdModeLPCNR10Bit_2 = 7,
  kTuningUpdModeIdenditySetting = 8,
  kTuningUpdModeDSDNSetting = 9,
};

/**
 * TNRFWConfig
 * TO-DO add comment for this structure
 */
struct TNRFWConfig {
  int32_t scaleIndex;
  int32_t totalScaleNo;
  int32_t frameIndex;
  int32_t frameTotal;
  int32_t fallbackRate;
  int32_t bInkMode;
  int32_t me_srch_rng_zoom_crop_en;
  int32_t mcnr_me_srch_rng_h;
  int32_t mcnr_me_srch_rng_v;
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
  * Scenario Recorder.
  */
struct scenarioRecordParam {
  int32_t enable;
  NSCam::IMetadata* pHalMeta;
  NSCam::TuningUtils::scenariorecorder::DecisionInput decision_param;
  NSCam::TuningUtils::scenariorecorder::ExecResultInput result_param;
};

struct DUAL_ISP_P1_SYNC_INFO_T {
  bool sync_2a_mode;
  bool slave_p1;
  int32_t master_sensor_idx;
};

/**
  * Custom TNC gain from FW TNC to APP.
  * mid_tone_gain: from FW TNC
  * dark_tone_gain: from FW TNC
  */
struct custom_tnc_gain {
  int32_t mid_tone_gain;
  int32_t dark_tone_gain;
} MTK_ISPHAL_ALIGN_DEFAULT;

// ISP control enum
enum kISPCtrl_HalIsp_T {
  kISPCtrl_HalIsp_GetP2TuningInfo = 0,
  kISPCtrl_HalIsp_GetLCEGain,
  kISPCtrl_HalIsp_GetCustomTncGain,
  kISPCtrl_HalIsp_GetAINRParam,
  kISPCtrl_HalIsp_GetMsfTuning_With_Luma,
  kISPCtrl_HalIsp_GetMaxRrzRatio,
  kISPCtrl_HalIsp_SetDynamicBypass,
  kISPCtrl_HalIsp_SetDynamicCCM,
  kISPCtrl_HalIsp_GetDynamicCCM,
  kISPCtrl_HalIsp_PutCCM,
  kISPCtrl_HalIsp_GetCCM,
  kISPCtrl_HalIsp_SetCCTOBCEnable,
  kISPCtrl_HalIsp_IsCCTOBCEnable,
  kISPCtrl_HalIsp_SetCCTBPCEnable,
  kISPCtrl_HalIsp_IsCCTBPCEnable,
  kISPCtrl_HalIsp_SetCCTDMEnable,
  kISPCtrl_HalIsp_IsCCTDMEnable,
  kISPCtrl_HalIsp_SetCCTLDNREnable,
  kISPCtrl_HalIsp_IsCCTLDNREnable,
  kISPCtrl_HalIsp_SetCCTCCMEnable,
  kISPCtrl_HalIsp_IsCCTCCMEnable,
  kISPCtrl_HalIsp_SetCCTYNREnable,
  kISPCtrl_HalIsp_IsCCTYNREnable,
  kISPCtrl_HalIsp_SetCCTGGMEnable,
  kISPCtrl_HalIsp_IsCCTGGMEnable,
  kISPCtrl_HalIsp_SetCCTEEEnable,
  kISPCtrl_HalIsp_IsCCTEEEnable,
  kISPCtrl_HalIsp_SetCCTCNREnable,
  kISPCtrl_HalIsp_IsCCTCNREnable,
  kISPCtrl_HalIsp_SetCCTCOLOREnable,
  kISPCtrl_HalIsp_IsCCTCOLOREnable,
  kISPCtrl_HalIsp_SetCCTLPCNREnable,
  kISPCtrl_HalIsp_IsCCTLPCNREnable,
  kISPCtrl_HalIsp_GetAOVTuning,
  kISPCtrl_HalIsp_GetAOVTuningSize,
};

enum ISP_ISO_TYPE {
  kAfterFUS,
  kBeforeFUS_R1,
  kBeforeFUS_R2,
  kBeforeFUS_R3,
  kISO_TYPE_NUM
};

enum P2_ISP_ISO_TYPE {
  kP2_ISO_TYPE_NE,
  kP2_ISO_TYPE_ME,
  kP2_ISO_TYPE_SE,
  kP2_ISO_TYPE_NUM,
};

struct ISP_ISO_INFO_T {
  bool valid;
  uint32_t isp_iso_value;
  uint32_t isp_iso_idx[NVRAM_ISP_REGS_ISO_GROUP_NUM];
  uint32_t isp_iso_idx_l[NVRAM_ISP_REGS_ISO_GROUP_NUM];
  uint32_t isp_iso_idx_u[NVRAM_ISP_REGS_ISO_GROUP_NUM];
};

#define CCM_MATRIX_NUM 9

struct ccm_matrix_t {
  int32_t element[CCM_MATRIX_NUM];  // only for matrix
};

struct IspInitControl {
    size_t sensor_dev;
    size_t sensor_idx;
    uint64_t user_id;
    int32_t i4min_iso;

    IspInitControl()
        : sensor_dev(1),
          sensor_idx(0),
          user_id(0),
          i4min_iso(100) {}
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * HLR info.
 */
typedef struct _HLR_INFO {
  bool hlr_en;
  uint32_t hlr_clp_val;
  uint32_t hlr_blue_prt_str;
  uint32_t hlr_red_prt_str;
  uint32_t hlr_lkgain;
  uint32_t hlr_lkshft;
  uint32_t hlr_efct_on;
  uint32_t hlr_off_clp_val;
  uint32_t hlr_op_bit_depth;
  int32_t hlr_hdr_ratio;
} HLR_INFO;

/**
 * WB info.
 */
typedef struct _ISP_WB_INFO {
  uint32_t wb_gain_b;
  uint32_t wb_gain_gb;
  uint32_t wb_gain_gr;
  uint32_t wb_gain_r;
  uint32_t debug_info[MTK_CAM_WB_DEBUG_INFO_SIZE];
} ISP_WB_INFO;

/**
 * Per-frame control for ISP HAL.
 *  @param p1_yuv_port; this number indict direct yuv port on
 *      mtk hw diagram
 *  @param iso_value Real ISO information to hint ISP hal to generate the
 *      related settings.
 *  @param bYUV_after_rrz; a flag to decide that process yuv on rrzo
 */
struct IspPerframeControl {
  uint64_t u8Id;     // magic num
  uint64_t aaaId;    // 3a setting id

  uint32_t ISP_3A_result_id;

  // return error code
  int summary_ret_err;

  // output raw bit
  uint32_t output_raw_bit;

  // customize flow
  bool vhdr_fake_dol;

  // imgo port select result
  uint32_t imgo_select_out;

  // HQC info for exif
  bool is_enable_HQC;
  uint32_t HQC_3A_stt_id;

  int32_t i4_sensor_id;

  bool is_camsys_reprocess;

  int32_t app_iso_value;
  uint32_t i4ZoomRatio_x100;
  bool fgFDEnable;

  bool crm_enable;

  bool mock_camsys;
  bool standard_enable;
  bool vsdof_enable;

  int32_t multi_frame_bss_index;
  mtk::isphal::Buffer sensor_gyro_status;
  uint32_t mvWidth;
  uint32_t mvHeight;
  uint32_t mvImgWidth = 0;
  uint32_t mvImgHeight = 0;
  bool isGyroMvValid;

  uint8_t captureIntent = 0;

  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO rMapping_Info_with_sys_info;

  ISP_ISO_INFO_T isp_iso_info[kISO_TYPE_NUM];

  int32_t frame_rate;

  ImageDescriptor srcimg_descriptor;

  // 3A information
  ae_isp_info_t ae_info;
  awb_isp_info_t awb_info;

  // p1 status config
  uint32_t p1_yuv_port;
  bool bYUV_after_rrz;

  struct NddInfo rNdd_info;

  // mode controls
  EdgeMode edge_mode;
  ColorCorrectionMode color_correction_mode;
  ColorCorrectionTransform color_correction_transform;
  SensorTestPatternMode sensor_test_pattern_mode;
  ToneMapMode tone_map_mode;
  ToneMapCurve tone_map_curve;

  int32_t edge_level;
  int32_t saturation_level;
  int32_t contrast_level;

  NSIspTuning::EOperMode_T oper_mode;

  // dual sync
  DUAL_ISP_P1_SYNC_INFO_T rP1SyncInfo;

  struct {
    mtk::isphal::Size sTGout;

    // predict final target size
    mtk::isphal::Size targetSize;
    // cac input size
    mtk::isphal::Size cac_in_size;
  } rCropRzInfo;

    struct {
    bool isReProcessResize = false;
    // original TG Size
    mtk::isphal::Size sTGoutOrigin = {};
  } rReProcSizeInfo;

  HLR_INFO hlr_info;

  ISP_WB_INFO isp_wb_info;

  // fd info
  CAMERA_TUNING_FD_INFO_T rFdInfo;

  // ISP_ALG_VER
  struct {
    uint16_t sCCM;
  } isp_alg_ver;

  // obc offset
  bool obc_ofst_valid;
  int32_t obc_ofst[4];

  // obc gain
  uint32_t obc_gain;
  uint32_t obc_bit_depth;

  // dgn gain
  int32_t dgn_gain;

  /**
   * TNC info.
   *  @isTNCValid: flag to check if gtm_curve valid.
   *  @gtm_curve: 17 point gtm curve in uint32_t.
   */
  struct _tnc_info {
    bool isTNCValid;
    int32_t gtm_curve[17];
  } tnc_info;

  bool identify_ggm;
  /**
   * GGM info.
   *  @is_r1_en: flag to check if ggm_r1 enabled.
   *  @is_t1_en: flag to check if ggm_t1 enabled.
   *  @ggm_source: source to when ggm_info calculated.
   *  @gma_type: gma type info for TNC.
   *  @ggm_xxx: 256 point gamma curve in uint32_t.
   *  @iggm_xxx: 256 point inverse-gamma curve in uint32_t.
   *  @tggm_xxx: 256 point gamma curve in uint32_t for TGGM in TNC.
   *  @tiggm_xxx: 256 point inverse-gamma curve in uint32_t for TIGGM in TNC.
   *  @is_ai3a_en: flag to check if AI-3A flow enabled.
   *  @ggm_r3_lut: 256 point gamma curve in uint32_t from AI-3A for GGM_R3.
   */
  struct _ggm_info {
    enum { COUNT = 256 };
    bool is_r1_en;
    bool is_t1_en;
    int8_t ggm_source;
    uint32_t gma_type;
    uint32_t ggm_lut[COUNT];
    uint32_t ggm_end_var;
    uint32_t iggm_lut[COUNT];
    uint32_t iggm_end_var;
    uint32_t iggm_extreme_end_var;
    uint32_t tggm_lut[COUNT];
    uint32_t tggm_end_var;
    uint32_t tiggm_lut[COUNT];
    uint32_t tiggm_end_var;
    uint32_t tiggm_extreme_end_var;
    // AI-3A
    bool is_ai3a_en;
    uint32_t ggm_r3_lut[COUNT];
    // TCC
    bool is_tcc_en;
    uint32_t tcc_lut[COUNT];
    uint32_t tcc_lut_end_var;
    _ggm_info()
      : is_r1_en(false)
      , is_t1_en(false)
      , ggm_source(-1)
      , gma_type(0)
      , ggm_end_var(0)
      , iggm_end_var(0)
      , iggm_extreme_end_var(0)
      , tggm_end_var(0)
      , tiggm_end_var(0)
      , tiggm_extreme_end_var(0)
      , is_ai3a_en(false)
      , is_tcc_en(false)
      , tcc_lut_end_var(0) {
      memset(ggm_lut, 0, sizeof(ggm_lut));
      memset(iggm_lut, 0, sizeof(iggm_lut));
      memset(tggm_lut, 0, sizeof(tggm_lut));
      memset(tiggm_lut, 0, sizeof(tiggm_lut));
      memset(ggm_r3_lut, 0, sizeof(ggm_r3_lut));
      memset(tcc_lut, 0, sizeof(tcc_lut));
    }
  } ggm_info;

  /**
   * LTM info.
   */
  struct _ltm_info {
    bool ltm_valid;
    // gyro
    int32_t gyro_acc[3];
    int32_t gyro_rot[3];
    bool ltm_en;
    // stt flash stat
    uint32_t stt_flash_state;
    uint32_t flash_state;
    uint32_t flash_3a_action;
  } ltm_info;

  bool is_APP_manual = false;

  /**
   * CCM info.
   */

  struct _ccm_info {
    bool is_p1_valid;
    ccm_matrix_t matrix;  // only for matrix
  } ccm_info;

  /**
   * sensor info.
   */
  struct _sensor_info {
    // sensor output bit
    uint32_t sensor_raw_bit;
    // for ob sheck
    int32_t ob_pedestal;
    uint32_t saturation_level;
    uint32_t gain_ratio;
    uint32_t pd_enable;
    uint32_t bp_enable;
    bool is_qpd_pattern;
    _sensor_info()
      : sensor_raw_bit(0)
      , ob_pedestal(0)
      , saturation_level(0)
      , gain_ratio(0)
      , pd_enable(0)
      , bp_enable(0)
      , is_qpd_pattern(false) {}
  } sensor_info;

  struct scenarioRecordParam sr_para;
  int32_t streamNddEnable;
  int32_t captureNddEnable;

  /**
   * Shading table ISP info.
   *  @ref_width: The width of the image which is the given shading table
   *      generated from.
   *  @ref_height: The height of the image which generates the given shading
   *      table.
   *  @data_valid: The data in this struct is valid or not.
   *  @data: shading table including configuration.
   *  @lsc_datasize: datasize of shading table only.
   */
  struct ShadingIspInfo {
    size_t ref_width;
    size_t ref_height;
    bool data_valid;
    bool p1_shading_enable;
    bool p2_shading_enable;
  } shd_info;

  interpolation_sys_info int_sys_info;

  struct _fw_me_tcy_info {
    enum { COUNT = 82 };
    int32_t stt_req_id;
    int32_t isp_request_num;
    bool fw_tcy_en;
    uint32_t fw_tcy_fst[COUNT];
    bool isPreIspCalculated;
  } fw_me_tcy_info;

  struct _hwhdr_info {
    uint32_t i4fus_num;
    uint32_t u4support_exp_num;
  } hwhdr_info;

  // sensor crop info
  SensorCropWinInfo cropInfo;

  bool aov_mode;
  bool aov_partial_config;
  bool is_switch_cam;
  bool is_switch_sensormode;
  bool is_switch_standard;

  // youvo down scale info (for calculating DRZH2N by P1 driver)
  struct _yuvo_ds_mode_info {
    int32_t yuvo_r2_ds;
    int32_t yuvo_r4_ds;
  } yuvo_ds_mode_info;

  int32_t drzh1n_path_select;
  char scenario[1024];

  struct TRIPOD_OUTPUT_T {
    bool tripod_flag = 0;
    bool smooth_flag = 0;
    bool storeMeta_flag = 0;
    double alpha = 0;
  } tripodOutput;

#define TRIPOD_EXIF_NUM 22

  std::array<int32_t, TRIPOD_EXIF_NUM> tripod_exif;

  int32_t tripod_max_gyro_mv;

  /**
   * RGBW ISP info.
   *  @rgbwMode: Current sensor mode of RGBW
   *      false: RGBW_OFF
   *      true: RGBW_ON
   *  @fgWpath: If current path of tuningcontrolflow is w or not.
   */
  struct {
    bool rgbwMode;
    bool fgWpath;
  } RgbwModeInfo;

  float tsf_mv_sum_x = 0;
  float tsf_mv_sum_y = 0;

  IspPerframeControl()
      : u8Id(0),
        aaaId(0),
        ISP_3A_result_id(0),
        summary_ret_err(kISPErr_NoErr),
        output_raw_bit(0),
        vhdr_fake_dol(false),
        imgo_select_out(0),
        is_enable_HQC(false),
        HQC_3A_stt_id(0),
        i4_sensor_id(0),
        is_camsys_reprocess(false),
        app_iso_value(0),
        i4ZoomRatio_x100(100),
        fgFDEnable(false),
        crm_enable(false),
        mock_camsys(false),
        standard_enable(false),
        vsdof_enable(false),
        multi_frame_bss_index(0),
        mvWidth(0),
        mvHeight(0),
        isGyroMvValid(true),
        frame_rate(0),
        p1_yuv_port(0),
        bYUV_after_rrz(true),
        edge_mode(kEdgeModeOn),
        color_correction_mode(kColorCorrectionModeAuto),
        sensor_test_pattern_mode(kSensorTestPatternModeOff),
        tone_map_mode(kToneMapModeAuto),
        edge_level(0xFF),
        saturation_level(0xFF),
        contrast_level(0xFF),
        oper_mode(NSIspTuning::EOperMode_Normal),
        isp_alg_ver{0},
        obc_ofst_valid(false),
        obc_gain(512),
        obc_bit_depth(12),
        dgn_gain(0),
        identify_ggm(false),
        ggm_info(),
        streamNddEnable(0),
        captureNddEnable(0),
        cropInfo{},
        aov_mode(false),
        aov_partial_config(false),
        is_switch_cam(false),
        is_switch_sensormode(false),
        is_switch_standard(false),
        drzh1n_path_select(MTK_ISP_P1_ME_PATH_UNKNOWN),
        tripodOutput{},
        tripod_exif{},
        tripod_max_gyro_mv(-1),
        RgbwModeInfo{} {
    memset(&color_correction_transform, 0, sizeof(ColorCorrectionTransform));
    memset(&tone_map_curve, 0, sizeof(ToneMapCurve));
    memset(&rP1SyncInfo, 0, sizeof(DUAL_ISP_P1_SYNC_INFO_T));
    rNdd_info = {};
    memset(&rFdInfo, 0, sizeof(CAMERA_TUNING_FD_INFO_T));
    memset(&(obc_ofst[0]), 0, sizeof(int32_t) * 4);
    memset(&ltm_info, 0, sizeof(ltm_info));
    memset(&sensor_info, 0, sizeof(sensor_info));
    memset(&ccm_info, 0, sizeof(ccm_info));
    memset(&fw_me_tcy_info, 0, sizeof(fw_me_tcy_info));
    memset(&rCropRzInfo, 0, sizeof(rCropRzInfo));
    memset(&hlr_info, 0, sizeof(hlr_info));
    memset(&isp_wb_info, 0, sizeof(isp_wb_info));
    memset(&sr_para, 0, sizeof(sr_para));
    memset(&shd_info, 0, sizeof(shd_info));
    memset(&hwhdr_info, 0, sizeof(hwhdr_info));
    memset(&tnc_info, 0, sizeof(tnc_info));
    memset(&yuvo_ds_mode_info, 0, sizeof(yuvo_ds_mode_info));
    memset(&scenario, 0, sizeof(scenario));
    memset(isp_iso_info, 0, sizeof(isp_iso_info));
    memset(&ae_info, 0, sizeof(ae_info));
    memset(&awb_info, 0, sizeof(awb_info));

    // default mapping info
    rMapping_Info_with_sys_info.mapping_info.eFeature =
      NSIspTuning::EFeature_Preview;
    rMapping_Info_with_sys_info.mapping_info.eStage =
      NSIspTuning::EStage_P1;
    rMapping_Info_with_sys_info.mapping_info.eCustomFeature =
      NSIspTuning::ECustomFeature_OFF;
    rMapping_Info_with_sys_info.mapping_info.eSensorFeature =
      NSIspTuning::ESensorFeature_OFF;
  }
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * Per-frame control for ISP HAL especially size greater than 10k
 *  @lsc_info: shading info from 3a
 */

struct IspReadOnlyControl {
  lsc_isp_info_t lsc_info;

  IspReadOnlyControl() {
    memset(&lsc_info, 0, sizeof(lsc_info));
  }
} MTK_ISPHAL_ALIGN_DEFAULT;

/**
 * Tuning Paramter for DIP.
 *
 *  @param rCropRzInfo; rrz info about in/out/crop size and region
 **/
struct IspImgSysControl {
  bool is_capture;
  // start of mapping info

  uint32_t stage;
  uint32_t action;

  bool mock_imgsys;
  bool is_ggm_recalculate;

  // end of mapping info

  int dgn_shift_bit;
  ImageDescriptor srcimg_descriptor;

  TuningUpdateMode tuing_update_mode;

  NoiseReductionMode nr_mode;

  struct {
    // fw me part
    mtk::isphal::Size sMEL0out;

    // imgsys input size
    mtk::isphal::Size imgsys_in_size;

    // p1 Crop, Resize
    bool bP1_FullSize;
    mtk::isphal::Rectangle rP1_Crop;
    mtk::isphal::Size rP1_OutSize;

    // p2 In SW Crop Info
    bool bP2In_SW_Crop_En;
    mtk::isphal::Rectangle rP2In_SW_Crop;
  } rCropRzInfo;

  /**
   * HLR info.
   */
  struct {
    int32_t hlr_p2_fake_ratio;
  } hlr_info;

  // TNCS
  struct {
    bool valid;
    mtk::isphal::Rectangle tncs_in_cropinfo;
  } tncs_roi;

  // TNC
  struct {
    bool valid;
    mtk::isphal::Rectangle tnc_in_cropinfo;
  } tnc_roi;
  uint8_t tnc_one_shot;
  bool is_enable_tnc;

  // TNC Target size
  struct {
    bool f0_valid;
    bool f1_valid;
    mtk::isphal::Size f0_size;
    mtk::isphal::Size f1_size;
  } tnc_target_info;

  WarpingParam rWarpingInfo;

  // TNR info
  TNRFWConfig tnr_fw_config;

  // msyuv
  int ds_mode;

  // for TuningDataProvider::readData<IspGroupType_COLOR> (move here for exif)
  int32_t custom_color_is_capture;
  int32_t smoothColor_FirstTimeBoot;  // m_bSmoothColor_FirstTimeBoot

  // copy from camsys
  NSIspTuning::CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO rMapping_Info_with_sys_info;

  bool batch_query_idx_done;

  struct NddInfo rNdd_info;
  struct scenarioRecordParam sr_para;

  // fd info
  bool is_need_use_fd;
  CAMERA_TUNING_FD_INFO_T rFdInfo_p2Domain;

  // rgbw info
  struct {
    bool rgbwMode;
    bool fgWpath;
  } RgbwModeInfo;

  MCNRIspInfo mcnrIspInfo;

  // tnr tcy info
  std::array<int32_t, 64> tnr_tcy_curve;
  bool openme_en = false;

  // gyro mv info
  uint64_t gyro_timestamp = 0;
  uint64_t wpeTimeStamp = 0;
  int32_t forceCalLsc = 0;

  P2_ISP_ISO_TYPE capture_iso_type;
  int cust_hdr_input;

  IspImgSysControl() {
    this->init();
  }

  bool crm_enable;

  void init() {
    is_capture = false;
    stage = 0;
    action = 0;
    mock_imgsys = false;
    is_ggm_recalculate = false;
    dgn_shift_bit = 0;
    tuing_update_mode = kTuningUpdModeDefault;
    nr_mode = kNoiseReductionModeOn;
    tnc_one_shot = 0;
    is_enable_tnc = false;
    ds_mode = 0;
    custom_color_is_capture = false;
    smoothColor_FirstTimeBoot = 0;
    batch_query_idx_done = false;
    is_need_use_fd = false;
    crm_enable = 0;
    capture_iso_type = kP2_ISO_TYPE_NE;
    cust_hdr_input = 0;
    openme_en = false;

    memset(&rCropRzInfo, 0, sizeof(rCropRzInfo));
    memset(&hlr_info, 0, sizeof(hlr_info));
    memset(&tncs_roi, 0, sizeof(tncs_roi));
    memset(&tnc_roi, 0, sizeof(tnc_roi));
    memset(&tnc_target_info, 0, sizeof(tnc_target_info));
    memset(&rWarpingInfo, 0, sizeof(WarpingParam));
    memset(&tnr_fw_config, 0, sizeof(TNRFWConfig));
    rNdd_info = {};
    memset(&sr_para, 0, sizeof(sr_para));
    memset(&rFdInfo_p2Domain, 0, sizeof(CAMERA_TUNING_FD_INFO_T));
    memset(&RgbwModeInfo, 0, sizeof(RgbwModeInfo));
    memset(&mcnrIspInfo, 0, sizeof(MCNRIspInfo));
    memset(&tnr_tcy_curve, 0, sizeof(tnr_tcy_curve));
  }
} MTK_ISPHAL_ALIGN_DEFAULT;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_INCLUDE_V4_ISPHAL_ISPCONTROLS_H_
