/*
 * Copyright (C) 2022 MediaTek Inc.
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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_RAWRESOURCEV2_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_RAWRESOURCEV2_H_

#include <video/mtk_camera-v4l2-controls-common.h>

#include <cstdint>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

#define MTK_CAM_RAW_A 0x0001
#define MTK_CAM_RAW_B 0x0002
#define MTK_CAM_RAW_C 0x0004

namespace MWFormat {
/**
 *  enum mtk_cam_scen_id - camsys hardware scenario ids
 *
 * @MTK_CAM_SCEN_NORMAL: The default scenario
 * @MTK_CAM_SCEN_M2M_NORMAL: the m2m scenario
 *
 * Since ISP7S
 */
enum mtk_cam_scen_id {
  MTK_CAM_SCEN_NORMAL,
  MTK_CAM_SCEN_MSTREAM,
  MTK_CAM_SCEN_SMVR,
  MTK_CAM_SCEN_ODT_NORMAL,
  MTK_CAM_SCEN_ODT_MSTREAM,
  MTK_CAM_SCEN_M2M_NORMAL,
  MTK_CAM_SCEN_TIMESHARE,
  MTK_CAM_SCEN_CAMSV_RGBW,  // for ISP7.1, output W chn via CAMSV
  MTK_CAM_SCEN_EXT_ISP,
};

/**
 * Type of exposure for mstream.
 * @MTK_CAM_MSTREAM_1_EXPOSURE: 1 exposure
 * @MTK_CAM_MSTREAM_NE_SE: 2 exposure with normal exposure first
 * @MTK_CAM_MSTREAM_SE_NE: 2 exposure with short exposure first
 *
 * Since ISP7S
 */
enum mtk_cam_mstream_type {
  MTK_CAM_MSTREAM_1_EXPOSURE = 0,
  MTK_CAM_MSTREAM_NE_SE = 5,
  MTK_CAM_MSTREAM_SE_NE = 6,
};

/**
 * Slow motion sub-sampleing rate - 2, 4, 8, 16, 32
 *
 * Since ISP7S
 */
enum mtk_cam_subsample_num_allowed {
  MTK_CAM_SMVR_2_SUBSAMPLE = 2,
  MTK_CAM_SMVR_4_SUBSAMPLE = 4,
  MTK_CAM_SMVR_8_SUBSAMPLE = 8,
  MTK_CAM_SMVR_16_SUBSAMPLE = 16,
  MTK_CAM_SMVR_32_SUBSAMPLE = 32,
};

enum mtk_cam_extisp_type {
  MTK_CAM_EXTISP_CUS_1 = 1,
  MTK_CAM_EXTISP_CUS_2 = 2,
  MTK_CAM_EXTISP_CUS_3 = 3,
};

/**
 * enum mtk_cam_stagger_type - stagger_type field in mtk_cam_scen_normal
 *
 * Since ISP7SP
 */
enum mtk_cam_stagger_type {
  MTK_CAM_STAGGER_NONE,
  MTK_CAM_STAGGER_NORMAL,
  MTK_CAM_STAGGER_DCG_SENSOR_MERGE,
  MTK_CAM_STAGGER_DCG_AP_MERGE,
  MTK_CAM_STAGGER_LBMF,
};

/**
 * struct mtk_cam_scen_normal - common properties
 *         in different scenario
 * @max_exp_num: max number of exposure
 * @exp_num: current number of exposure
 * @exp_order: order of exposure readout,
 *         see mtk_cam_exp_order
 * @w_chn_supported: support W channel
 * @w_chn_enabled: w/ or w/o W channel
 * @frame_order: order of bayer-w, see mtk_cam_frame_order
 * @mem_saving: memory saving
 * @stagger_type: refer to enum mtk_cam_stagger_type. Since ISP7SP
 *
 * Since ISP7S
 */
struct mtk_cam_scen_normal {
  __u8 max_exp_num:4;
  __u8 exp_num:4;
  __u8 exp_order:4;
  __u8 w_chn_supported:4;
  __u8 w_chn_enabled:4;
  __u8 frame_order:4;
  __u8 mem_saving:4;
  __u8 stagger_type: 4;
};

/**
 * struct mtk_cam_scen_mstream - mstream scenario user hints
 *
 * @type: the hardware scenario of the frame, please check
 *	       mtk_cam_mstream_type for the allowed value
 * @mem_saving: 1 means enable mem_saving
 *
 * Since ISP7S
 */
struct mtk_cam_scen_mstream {
  __u32 type;
  __u8 mem_saving;
};

/**
 * struct mtk_cam_scen_smvr - smvr scenario user hints
 *
 * @subsample_num: the subsample number of the frame, please check
 *	       mtk_cam_subsample_num_allowed for the allowed value
 * @output_first_frame_only: set it true when the user donesn't need
 *		     the images except the first one in SMVR scenario.
 *
 * Since ISP7S
 */
struct mtk_cam_scen_smvr {
  __u8 subsample_num;
  __u8 output_first_frame_only;
};

/**
 * struct mtk_cam_scen_extisp - smvr scenario user hints
 *
 * @subsampletype_num: the ext isp type of the frame, please check
 *	       mtk_cam_extisp_type for the allowed value
 *
 * Since ISP7S
 */
struct mtk_cam_scen_extisp {
  enum mtk_cam_extisp_type type;
};

/**
 * struct mtk_cam_scen_timeshare - smvr scenario user hints
 *
 * @group: the time group of the frame, please check
 *	       mtk_cam_timeshare_group for the allowed value
 *
 * Since ISP7S
 */
struct mtk_cam_scen_timeshare {
  __u8 group;
};

/**
 * struct mtk_cam_scen - hardware scenario user hints
 *
 * @id: the id of the hardware scenario.
 * @scen: union of struct of diff scenario:
 * MTK_CAM_SCEN_NORMAL, MTK_CAM_SCEN_ODT_NORMAL,
 * MTK_CAM_SCEN_M2M_NORMAL=> normal
 * MTK_CAM_SCEN_MSTREAM => mstream
 * MTK_CAM_SCEN_SMVR => smvr
 * MTK_CAM_SCEN_EXT_ISP => extisp
 * MTK_CAM_SCEN_TIMESHARE => timeshare
 *
 * Since ISP7S
 */

struct mtk_cam_scen {
  enum mtk_cam_scen_id id;
  union {
    struct mtk_cam_scen_normal normal;
    struct mtk_cam_scen_mstream mstream;
    struct mtk_cam_scen_smvr smvr;
    struct mtk_cam_scen_extisp extisp;
    struct mtk_cam_scen_timeshare timeshare;
  } scen;
  char dbg_str[16];
};

/**
 * struct mtk_cam_resource_raw_v2
 *
 * @raws_max_num: Max number of raws can be used. This is only
 *		  used when user let driver select raws.
 *		  (raws = 0, and raws_must = 0)
 *
 * Since ISP7S
 */
struct mtk_cam_resource_raw_v2 {
  struct mtk_cam_scen scen;
  __u8 raws;
  __u8 raws_must;
  __u8 raws_max_num;
  __u8 bin;
  __u8 raw_pixel_mode;
  __u8 camsv_pixel_mode;
  __u8 hw_mode;
  __u32 freq;
  __u32 img_wbuf_size;
  __u32 img_wbuf_num;
  __u32 slb_size;
};
}  // namespace MWFormat

/**
 * RAW resource calculation with extensible scenario and
 * hardware RAW selection fields and mask.
 * Please refers to
 * device/mediatek/common/kernel-headers/video/mtk_camera-v4l2-controls.h
 * for the documentation in detail.
 *
 * @version ISP7S
 */

enum ScenarioId {
  /* the default setting */
  CAMSYS_SCEN_NORMAL       = MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_NORMAL,
  /**
   * 2-exposure HDR with double sensor frame rate.
   *
   * streaming HDR is achieved by hardware fusion module.
   * capture HDR is achieved by either hardware or software fusion algorithm.
   * their suffix is named after the exposure order:
   * NE is short for Normal Exposure Frame
   * SE is short for Short Exposure Frame
   */
  CAMSYS_SCEN_MSTREAM      = MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_MSTREAM,
  /**
   * slow motion video recording.
   *
   * 2-, 4-, 8-, 16-, 32- subsampling is a technique for
   * fixed rate 3A calculation.
   */
  CAMSYS_SCEN_SMVR         = MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_SMVR,
  /* on-device tuning - normal */
  CAMSYS_SCEN_ODT_NORMAL   = MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_ODT_NORMAL,
  /* on-device tuning - mstream */
  CAMSYS_SCEN_ODT_MSTREAM  =
    MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_ODT_MSTREAM,
  /* offline memory-to-memory (M2M) for post-processing usage */
  CAMSYS_SCEN_M2M_NORMAL   = MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_M2M_NORMAL,
  /**
   * offline memory-to-memory (M2M) multiplexed among multiple sensor sources
   * NOTE: in this mode, the hardware engine is fully controlled by
   * CAMSYS kernel driver without userpsace intervention
   */
  CAMSYS_SCEN_TIMESHARE    = MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_TIMESHARE,
  /* RGBW with camsv */
  CAMSYS_SCEN_CAMSV_RGBW   = MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_CAMSV_RGBW,
  /* External ISP */
  CAMSYS_SCEN_EXT_ISP      = MWFormat::mtk_cam_scen_id::MTK_CAM_SCEN_EXT_ISP,
};

/**
 * 2-exposure HDR with double sensor frame rate.
 *
 * streaming HDR is achieved by hardware fusion module.
 * capture HDR is achieved by either hardware or software fusion algorithm.
 * their suffix is named after the exposure order:
 * NE is short for Normal Exposure Frame
 * SE is short for Short Exposure Frame
 */
enum MStreamType {
  CAMSYS_MSTREAM_1_EXPOSURE      =
    MWFormat::mtk_cam_mstream_type::MTK_CAM_MSTREAM_1_EXPOSURE,
  CAMSYS_MSTREAM_2_MSTREAM_NE_SE =
    MWFormat::mtk_cam_mstream_type::MTK_CAM_MSTREAM_NE_SE,
  CAMSYS_MSTREAM_2_MSTREAM_SE_NE =
    MWFormat::mtk_cam_mstream_type::MTK_CAM_MSTREAM_SE_NE,
};

/**
 * slow motion rideo recording.
 *
 * 2-, 4-, 8-, 16-, 32- subsampling is a technique for
 * fixed rate 3A calculation.
 */
enum SMVRType {
  CAMSYS_SMVR_2_SUBSAMPLE  =
    MWFormat::mtk_cam_subsample_num_allowed::MTK_CAM_SMVR_2_SUBSAMPLE,
  CAMSYS_SMVR_4_SUBSAMPLE  =
    MWFormat::mtk_cam_subsample_num_allowed::MTK_CAM_SMVR_4_SUBSAMPLE,
  CAMSYS_SMVR_8_SUBSAMPLE  =
    MWFormat::mtk_cam_subsample_num_allowed::MTK_CAM_SMVR_8_SUBSAMPLE,
  CAMSYS_SMVR_16_SUBSAMPLE =
    MWFormat::mtk_cam_subsample_num_allowed::MTK_CAM_SMVR_16_SUBSAMPLE,
  CAMSYS_SMVR_32_SUBSAMPLE =
    MWFormat::mtk_cam_subsample_num_allowed::MTK_CAM_SMVR_32_SUBSAMPLE,
};

/**
 * External ISP
 */
enum ExtIspType {
  /* External ISP - Bayer pipeline */
  CAMSYS_EXTISP_CUS_1 = MWFormat::mtk_cam_extisp_type::MTK_CAM_EXTISP_CUS_1,
  /* External ISP - YUV pipeline */
  CAMSYS_EXTISP_CUS_2 = MWFormat::mtk_cam_extisp_type::MTK_CAM_EXTISP_CUS_2,
  CAMSYS_EXTISP_CUS_3 = MWFormat::mtk_cam_extisp_type::MTK_CAM_EXTISP_CUS_3,
};

using Scenario = struct MWFormat::mtk_cam_scen;
using ScenarioMStream = struct MWFormat::mtk_cam_scen_mstream;
using ScenarioSMVR = struct MWFormat::mtk_cam_scen_smvr;
using ScenarioExtIsp = struct MWFormat::mtk_cam_scen_extisp;
using ScenarioTimeShared = struct MWFormat::mtk_cam_scen_timeshare;
using RawResourceV2 = struct MWFormat::mtk_cam_resource_raw_v2;

/**
 * @brief HardwareRaw is deviced for Hardware RAW selection
 *
 * Example 1: User selects hardware RAW (A, B)
 *
 * user sets raws to hardware RAW (A, B, C) as a valid RAW selection set
 * and raws_must to hardware RAW (A, B) as mandatory ones:
 * |    RAW    | A | B | C |
 * |-----------|---|---|---|
 * |   raws    | V | V | V |
 * | raws_must | V | V |   |
 *
 * then driver reports that hardware RAW (A, B) will be used:
 * |    RAW    | A | B | C |
 * |-----------|---|---|---|
 * |   raws    | V | V |   |
 * | raws_must | V | V |   |
 *
 *
 * Example 2: User selects hardware RAW (C)
 *
 * user sets raws to hardware RAW (A, B, C) as a valid RAW selection set
 * and raws_must to hardware RAW (C) as mandatory one:
 * |    RAW    | A | B | C |
 * |-----------|---|---|---|
 * |   raws    | V | V | V |
 * | raws_must |   |   | V |
 *
 * then driver reports that hardware RAW (A, B) will be used:
 * |    RAW    | A | B | C |
 * |-----------|---|---|---|
 * |   raws    |   |   | V |
 * | raws_must |   |   | V |
 *
 *
 * Example 3: User only provides available raws
 *            and let camsys kernel driver to select the raws from them
 *
 * user sets raws to hardware RAW (A, B, C) as a valid RAW selection set
 * and raws_must to be empty:
 * |    RAW    | A | B | C |
 * |-----------|---|---|---|
 * |   raws    | V | V | V |
 * | raws_must |   |   |   |
 *
 * then driver reports that hardware RAW (A) will be used:
 * |    RAW    | A | B | C |
 * |-----------|---|---|---|
 * |   raws    | V |   |   |
 * | raws_must |   |   |   |
 *
 *
 * Example 4: Driver can't find any raws for the scenario
 *
 * user sets raws to hardware RAW (A, B) as a valid RAW selection set
 * and raws_must to hardware RAW (C) as mandatory one:
 * |    RAW    | A | B | C |
 * |-----------|---|---|---|
 * |   raws    | V | V |   |
 * | raws_must |   |   | V |
 *
 * Since the intersection of raws and raws_must is empty,
 * camsys kernel driver cannot find any raws to use.
 * For the use case, PipeMgr returns EPipeMgr::INVALID_ARGUMENT.
 *
 * @version ISP7S
 */
enum HardwareRaw : std::uint8_t {
  RAW_A = MTK_CAM_RAW_A,
  RAW_B = MTK_CAM_RAW_B,
  RAW_C = MTK_CAM_RAW_C,
};

// handy constexpr variables
constexpr uint8_t HARDWARE_RAW_MASK =
  (HardwareRaw::RAW_A | HardwareRaw::RAW_B | HardwareRaw::RAW_C);
constexpr uint8_t HARDWARE_RAW_ALL =
  (HardwareRaw::RAW_A | HardwareRaw::RAW_B | HardwareRaw::RAW_C);
constexpr uint8_t HARDWARE_RAW_NONE = 0;
constexpr uint8_t HARDWARE_RAW_MAX_NUM_DEFAULT = 0;

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_RAWRESOURCEV2_H_
