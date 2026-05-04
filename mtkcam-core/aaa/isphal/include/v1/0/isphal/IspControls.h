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

#ifndef AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_ISPCONTROLS_H_
#define AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_ISPCONTROLS_H_

#include <mtkcam-interfaces/isphal/Buffer.h>    // mtk::isphal::Buffer
#include <isphal/utils/ImageFormats.h>
#include <mtkcam-interfaces/isphal/Predefines.h>  // MTK_ISPHAL_ALIGN_DEFAULT
#include <isphal/utils/Size.h>
#include <common/include/aaa_mgr_public_if.h>

// ScenarioRecorder
#include <mtkcam-interfaces/utils/ScenarioRecorder/IScenarioRecorder.h>

#include "MappingInfo.h"

#include <bitset>   // std::bitset
#include <cstdint>  // uint32_t, int32_t
#include <mutex>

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
  mtk::isphal::RawType rawType;
  bool p2_processed_raw;
  ImageDescriptor()
      : width(0),
        height(0),
        format(kImageFormatUndef),
        rawType(kRawTypeIMGOPure),
        p2_processed_raw(false) {}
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
  float red_X[ISP_TONE_MAP_CURVE_SIZE];
  float red_Y[ISP_TONE_MAP_CURVE_SIZE];
  int32_t green_Cnt;
  float green_X[ISP_TONE_MAP_CURVE_SIZE];
  float green_Y[ISP_TONE_MAP_CURVE_SIZE];
  int32_t blue_Cnt;
  float blue_X[ISP_TONE_MAP_CURVE_SIZE];
  float blue_Y[ISP_TONE_MAP_CURVE_SIZE];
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
 * MultiframeConfig
 * TO-DO add comment for this structure
 */
struct MultiframeConfig {
  int32_t scaleIndex;
  int32_t scaleFrmNo;
  int32_t totalFrmNum;
} MTK_ISPHAL_ALIGN_DEFAULT;

enum { GAMMA_TBL_SIZE = 256 };
struct GammaTable {
  uint32_t R[GAMMA_TBL_SIZE];
  uint32_t G[GAMMA_TBL_SIZE];
  uint32_t B[GAMMA_TBL_SIZE];
};

struct CAMERA_TUNING_FD_INFO_T {
  int32_t YUVsts[15][5];  // face statistic data, only first five face valid
  int8_t fld_GenderLabel[15];
  int32_t fld_GenderInfo[15];
  int32_t fld_rip[15];
  int32_t fld_rop[15];
  int32_t rect[15][4];
  int32_t GenderNum;
  int32_t LandmarkNum;
  int32_t Face_Leye[15][4];
  int32_t Face_Reye[15][4];
  int32_t Landmark_CV[15];
  int32_t FaceNum;
  GammaTable FaceGGM;
  int32_t FaceGGM_Idx;
  int32_t FD_source;
  float FDRatio;
};

// Copy from cpu_ltm_algo_ctrl.h ltm_smooth_out
#define LTM_BLK_NUM_X 12
#define LTM_BLK_NUM_Y 9
/* curve nums */
#define LTM_MAX_BIN_NUM_BIT 5 /* 33 bins */
#define LTM_CURVE_POINT_NUM_BIT LTM_MAX_BIN_NUM_BIT
#define LTM_CURVE_POINT_NUM ((1 << (LTM_CURVE_POINT_NUM_BIT)) + 1)

struct LTM_SMOOTH_OUT_T {
  uint32_t ltm_tone_curve_y[LTM_BLK_NUM_Y][LTM_BLK_NUM_X][LTM_CURVE_POINT_NUM];
  uint32_t ltm_clipping_thd_sw;
  uint32_t ltm_clipping_thd_hw;
  uint32_t ltm_map_log_en;
  uint32_t ltm_wgt_log_en;
  uint32_t ltm_montran_map_type;
  uint32_t ltm_tran_map_type;
  uint32_t ltm_tran_wgt_type;
  uint32_t ltm_tran_wgt;
  uint32_t ltm_range_scl;
  uint32_t ltm_gain_th;
};

struct LTM_ZOOM_WINDOW_T {
  bool zoom_change;
  uint32_t x_offset;
  uint32_t y_offset;
  uint32_t wd;
  uint32_t ht;
};

struct DUAL_LTM_SYNC_INFO_T {
  bool bIsValid;
  uint32_t zoomBase; /* 1x = 10, 5x = 50, 0.6x = 6 */
  LTM_ZOOM_WINDOW_T zoom_window;
  LTM_SMOOTH_OUT_T smooth_out;
};

struct DUAL_ISP_P1_SYNC_INFO_T {
  bool bSync2AMode;
  bool bSlave_P1;
};

struct DUAL_ISP_P2_SYNC_INFO_T {
  DUAL_LCE_SYNC_INFO_T sLceSyncInfo;
  DUAL_GGM_SYNC_INFO_T sGmaSyncInfo;
};


// Copy from MTKLCE.h
struct DUAL_LCE_SYNC_INFO_T {
  bool bIsValid;  // is data valid flag

  // LCE Result
  int32_t LCE_TC_P[8];
  int32_t LCE_TC_O[8];

  int32_t LCE_MAX_SLOPE_N;
  int32_t LCE_MIN_SLOPE_N;
};

// Copy from MTKGMA.h
struct DUAL_GGM_SYNC_INFO_T {
  bool bIsValid;  // is data valid flag

  // GGMD1 Result
  bool bIsFaceGMA;
  int32_t i4EncGMA[193];
};

struct ALGO_LTM_INFO_T {
  uint32_t ALG_CLIP_TH;
  uint32_t ALG_SHIFT_BIT;
};

// ISP control enum
enum kISPCtrl_HalIsp_T {
  kISPCtrl_HalIsp_GetP2TuningInfo = 0,
  kISPCtrl_HalIsp_GetLCEGain,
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
};


/**
 * Per-frame control for ISP HAL.
 *  @param p1_yuv_port; this number indict direct yuv port on
 *      mtk hw diagram
 *  @param bYUV_after_rrz; a flag to decide that process yuv on rrzo
 */
struct IspPerframeControl {
  uint64_t u8Id;  // magic num
  bool keep_tuning;                             // old fgNeedKeepP1
  int32_t zhdr_enable;
  int32_t i4ZoomRatio_x100;
  bool fgFDEnable;

  CAM_IDX_QRY_COMB rMapping_Info;

  ImageDescriptor srcimg_descriptor;

  // 3A information
  AE_ISP_INFO_T ae_info;
  awb_isp_info_t awb_info;

  // p1 status config
  uint32_t p1_yuv_port;
  bool bYUV_after_rrz;

  // mode controls
  ControlMode control_mode;
  EdgeMode edge_mode;
  NoiseReductionMode nr_mode;
  ColorCorrectionMode color_correction_mode;
  ColorCorrectionTransform color_correction_transform;
  ToneMapMode tone_map_mode;
  ToneMapCurve tone_map_curve;
  TuningUpdateMode tuing_update_mode;
  EOperMode_T oper_mode;

  bool bBypassLCE;
  bool p1_shading_enable;
  bool p2_shading_enable;
  bool bSlave;

  // tone sync
  DUAL_ISP_P1_SYNC_INFO_T rP1SyncInfo;

  DUAL_ISP_P2_SYNC_INFO_T dual_isp_p2_sync_info;

  struct {
    bool fgFBinOnOff;
    bool fgRRZOnOff;
    mtk::isphal::Size sTGout;
    mtk::isphal::Size sRRZin;
    mtk::isphal::Size sRRZout;
    mtk::isphal::Rectangle rRRZcrop;
    mtk::isphal::Size targetSize;
  } rCropRzInfo;

  MultiframeConfig multi_frame_config;

  // fd info
  CAMERA_TUNING_FD_INFO_T rFdInfo;

  // ISP_ALG_VER
  struct {
    uint16_t sCCM;
  } isp_alg_ver;

  // obc offset
  int32_t obc_ofst[4];

  // LCS
  struct _lcs_info {
    uint32_t u4InWidth;
    uint32_t u4InHeight;
    uint32_t u4OutWidth;
    uint32_t u4OutHeight;
    uint32_t u4LrzrX;
    uint32_t u4LrzrY;
    uint32_t u8FrmId;
    bool bFrontBin;
    uint32_t u4Qbin_Rto;
    bool bLCESEnable;
  } lcs_info;

  /**
   * HLR info.
   */
  struct _hlr_info {
    enum { COUNT = 19 };
    uint32_t hlr_data[COUNT];  // HLR NVRAM Size
    bool hlr_en;
    int32_t hlr_p2_fake_ratio;
  } hlr_info;

  /**
   * LTM info.
   */
  struct _ltm_info {
    enum { COUNT = 22, COUNT_CURVE = 1782 };
    ALGO_LTM_INFO_T alg_info;
    uint32_t ltm_data[COUNT];
    uint32_t ltm_curve[COUNT_CURVE];
    bool ltm_en;
  } ltm_info;

  /**
   * CCM info.
   */
  struct _ccm_info {
    enum { COUNT = 6 };
    bool bis_p1_valid;
    // ISP_NVRAM_CCM_T rMtkCCM;
    uint32_t ccm_data[COUNT];
  } ccm_info;

  /**
   * SL2 info.
   */
  struct _sl2_info {
    // P1 param
    mtk_cam_uapi_slk_param_prot p1_slk_param;
  } sl2_info;

  /**
   * Scenario Recorder.
   */
  struct _sr_para {
    int32_t enable;
    NSCam::TuningUtils::scenariorecorder::DecisionParam decision_param;
    NSCam::TuningUtils::scenariorecorder::ResultParam result_param;
  } sr_para;

  // idx mgr (move here for exif)
  uint32_t eIdx_ISO_U[NVRAM_ISP_REGS_ISO_GROUP_NUM];
  uint32_t eIdx_ISO_L[NVRAM_ISP_REGS_ISO_GROUP_NUM];
  uint32_t eIdx_CT_U;
  uint32_t eIdx_CT_L;
  uint32_t eIdx_LV_U;
  uint32_t eIdx_LV_L;
  uint32_t eIdx_ZOOM_U;
  uint32_t eIdx_ZOOM_L;
  uint32_t eIdx_IspLV_U;
  uint32_t eIdx_IspLV_L;

  // for TuningDataProvider::readData<IspGroupType_COLOR> (move here for exif)
  int32_t custom_color_is_capture;
  int32_t smoothColor_FirstTimeBoot;  // m_bSmoothColor_FirstTimeBoot
  uint16_t alg_ver_color;             // m_ISP_ALG_VER.sCOLOR

  // module enable dependency (move here for exif)
  bool enable_g2c_d1;
  bool enable_ynr_d1;
  bool enable_cnr_d1;
  bool enable_rpg;
  bool enable_lce;

  // EXIF
  NSIspExifDebug::IspHlrInfo hlr_exif;
  NSIspExifDebug::IspLtmInfo ltm_exif;
  NSIspExifDebug::IspDceInfo dce_exif;
  NSIspExifDebug::IspLceInfo lce_exif;

  IspPerframeControl()
      : u8Id(0),
        zhdr_enable(0),
        i4ZoomRatio_x100(100),
        p1_yuv_port(0),
        bYUV_after_rrz(true),
        control_mode(kControlModeOn),
        edge_mode(kEdgeModeOn),
        nr_mode(kNoiseReductionModeOn),
        color_correction_mode(kColorCorrectionModeAuto),
        tone_map_mode(kToneMapModeAuto),
        tuing_update_mode(kTuningUpdModeDefault),
        oper_mode(EOperMode_Normal),
        bBypassLCE(false),
        bSlave(false),
        custom_color_is_capture(false) {
    memset(&color_correction_transform, 0, sizeof(ColorCorrectionTransform));
    memset(&tone_map_curve, 0, sizeof(ToneMapCurve));
    memset(&rCropRzInfo, 0, sizeof(rCropRzInfo));
    memset(&multi_frame_config, 0, sizeof(MultiframeConfig));
    memset(&rFdInfo, 0, sizeof(CAMERA_TUNING_FD_INFO_T));
    memset(&(obc_ofst[0]), 0, sizeof(int32_t) * 4);
    memset(&lcs_info, 0, sizeof(lcs_info));
    memset(&hlr_info, 0, sizeof(hlr_info));
    memset(&ltm_info, 0, sizeof(ltm_info));
    memset(&dual_isp_p2_sync_info, 0, sizeof(dual_isp_p2_sync_info));
    memset(&sr_para, 0, sizeof(sr_para));
  }
} MTK_ISPHAL_ALIGN_DEFAULT;

};  // namespace v1_0
};  // namespace isphal
};  // namespace mtk

#endif  // AAA_ISPHAL_INCLUDE_V1_0_ISPHAL_ISPCONTROLS_H_
