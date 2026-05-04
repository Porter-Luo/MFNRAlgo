/*
 * Copyright (C) 2021 MediaTek Inc.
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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_PIPEMGRDEFS_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_PIPEMGRDEFS_H_

#include <linux/videodev2.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/ImageFormatExt.h>
#include <video/mtk_camera-videodev2.h>

#include <string>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

#define TIMEVAL_USEC_L 6

#define JOB_PRI "jobId(%d)_(%d|%d)"
#define JOB_NUM_TOP_HALF(id)                                     \
  static_cast<int32_t>(                                          \
    (static_cast<uint64_t>(id) & 0xffffffff00000000) >> 32)
#define JOB_NUM_BOTTOM_HALF(id)                                  \
  static_cast<int32_t>(static_cast<uint64_t>(id) & 0xffffffff)
#define JOB_NUM(id)                                              \
  static_cast<int32_t>(static_cast<uint64_t>(id) & 0xffffffff),  \
  JOB_NUM_TOP_HALF(id),                                          \
  JOB_NUM_BOTTOM_HALF(id)

using CtrlId = uint32_t;

static constexpr bool enablePDE = ENABLE_PDE;
static constexpr bool enableTimeBomb = ENABLE_TIMEBOMB;
static constexpr bool kMtkAeeEnabled = HAVE_AEE_FEATURE && false;
static constexpr bool isMultiFdSupported = true;

// NOTE: Since there is no compile-time string that is usable in consexpr
// with concatenation for now, we use PipeMgrDefs as a constant one.
// http://www.open-std.org/jtc1/sc22/wg21/docs/papers/2016/p0259r0.pdf

struct PipeMgrDefs {
  // CAMSYS media device name
  const std::string mdev_name = "mtk-cam";

  // CAMSYS device node's common prefix
  // sensor: sensor
  const std::string sensor_prefix = "sensor";
  // sensor: sensor interface
  const std::string seninf_prefix = "seninf-";
  // engine: raw
  const std::string raw_prefix = mdev_name + " raw-";
  // engine: camsv
  const std::string camsv_prefix = mdev_name + " camsv-";
  // engine: mraw
  const std::string mraw_prefix = mdev_name + " mraw-";
  // stream: raw [2] input
  const std::string rawi_2_suffix = "rawi-2";
  // stream: tuing input
  const std::string tuning_source_suffix = "meta-input";
  // stream: tuing [0-1] output
  const std::string tuning_sink_infix = "partial-meta-";
  const std::string tuning_sink_0_suffix = tuning_sink_infix + "0";
  const std::string tuning_sink_1_suffix = tuning_sink_infix + "1";
  // stream: tuing [0-2] output
  const std::string ext_sink_infix = "ext-meta-";
  const std::string ext_sink_0_suffix = ext_sink_infix + "0";
  const std::string ext_sink_1_suffix = ext_sink_infix + "1";
  const std::string ext_sink_2_suffix = ext_sink_infix + "2";
  // stream: raw output
  const std::string raw_sink_suffix = "main-stream";
  // stream: pure raw output
  const std::string pure_raw_sink_suffix = "pure-raw";
  // stream: camsv output
  const std::string camsv_sink_suffix = "main-stream";
  const std::string camsv_ext_sink_suffix = "ext-stream";
  // stream: yuv [1-5] output
  const std::string yuvo_sink_inffix = "yuvo-";
  const std::string yuvo_sink_1_suffix = yuvo_sink_inffix + "1";
  const std::string yuvo_sink_2_suffix = yuvo_sink_inffix + "2";
  const std::string yuvo_sink_3_suffix = yuvo_sink_inffix + "3";
  const std::string yuvo_sink_4_suffix = yuvo_sink_inffix + "4";
  const std::string yuvo_sink_5_suffix = yuvo_sink_inffix + "5";
  // stream: drzs4n [1,3] output
  const std::string drzs4no_sink_infix = "drzs4no-";
  const std::string drzs4no_sink_1_suffix = drzs4no_sink_infix + "1";
  const std::string drzs4no_sink_3_suffix = drzs4no_sink_infix + "3";
  // stream: drzb2n [1] output
  const std::string drzb2no_sink_infix = "drzb2no-";
  const std::string drzb2no_sink_1_suffix = drzb2no_sink_infix + "1";
  // stream: rzh1n2t [1-3] output
  const std::string rzh1n2to_sink_infix = "rzh1n2to-";
  const std::string rzh1n2to_sink_1_suffix = rzh1n2to_sink_infix + "1";
  const std::string rzh1n2to_sink_2_suffix = rzh1n2to_sink_infix + "2";
  const std::string rzh1n2to_sink_3_suffix = rzh1n2to_sink_infix + "3";
  // stream: sv-imgo [1-2] output
  const std::string sv_imgo_sink_infix = "sv-imgo-";
  const std::string sv_imgo_sink_1_suffix = sv_imgo_sink_infix + "1";
  const std::string sv_imgo_sink_2_suffix = sv_imgo_sink_infix + "2";

  // stream: mraw tuing input
  const std::string mraw_tuning_source_suffix = "meta-input";
  const std::string mraw_tuning_source = "mraw " + mraw_tuning_source_suffix;
  // stream: mraw tuing output
  const std::string mraw_tuning_sink_infix = "partial-meta-";
  const std::string mraw_tuning_sink_0_suffix = mraw_tuning_sink_infix + "0";
  const std::string mraw_tuning_sink_0 = "mraw" + mraw_tuning_sink_0_suffix;

  // stream: image process unit output
  const std::string ipuo_sink_suffix = "ipuo";

  // fully-qualified name of V4L2 sub-devices and video devices
  const std::string sensor_name = sensor_prefix + "0";
  const std::string seninf_name = seninf_prefix + "0";
  const std::string hub_name = raw_prefix + "0";
  const std::string svhub_name = camsv_prefix + "0";
  const std::string mrawhub_name = mraw_prefix + "0";
  const std::string rawi2_source_name = raw_prefix + "0" + " " + rawi_2_suffix;
  const std::string tuning_source_name =
      raw_prefix + "0" + " " + tuning_source_suffix;
  const std::string tuning_sink1_name =
      raw_prefix + "0" + " " + tuning_sink_0_suffix;
  const std::string tuning_sink2_name =
      raw_prefix + "0" + " " + tuning_sink_1_suffix;
  const std::string ext_sink1_name =
      raw_prefix + "0" + " " + ext_sink_0_suffix;
  const std::string ext_sink2_name =
      raw_prefix + "0" + " " + ext_sink_1_suffix;
  const std::string ext_sink3_name =
      raw_prefix + "0" + " " + ext_sink_2_suffix;
  const std::string imgo_sink_name = raw_prefix + "0" + " " + raw_sink_suffix;
  const std::string pure_raw_sink_name =
      raw_prefix + "0" + " " + pure_raw_sink_suffix;
  const std::string svhub_sink_name =
      camsv_prefix + "0" + " " + camsv_sink_suffix;
  const std::string svhub_ext_sink_name =
      camsv_prefix + "0" + " " + camsv_ext_sink_suffix;
  const std::string yuvo1_sink_name =
      raw_prefix + "0" + " " + yuvo_sink_1_suffix;
  const std::string yuvo2_sink_name =
      raw_prefix + "0" + " " + yuvo_sink_2_suffix;
  const std::string yuvo3_sink_name =
      raw_prefix + "0" + " " + yuvo_sink_3_suffix;
  const std::string yuvo4_sink_name =
      raw_prefix + "0" + " " + yuvo_sink_4_suffix;
  const std::string yuvo5_sink_name =
      raw_prefix + "0" + " " + yuvo_sink_5_suffix;
  const std::string drzs4no1_sink_name =
      raw_prefix + "0" + " " + drzs4no_sink_1_suffix;
  const std::string drzs4no3_sink_name =
      raw_prefix + "0" + " " + drzs4no_sink_3_suffix;
  const std::string drzb2no1_sink_name =
      raw_prefix + "0" + " " + drzb2no_sink_1_suffix;
  const std::string rzh1n2to1_sink_name =
      raw_prefix + "0" + " " + rzh1n2to_sink_1_suffix;
  const std::string rzh1n2to2_sink_name =
      raw_prefix + "0" + " " + rzh1n2to_sink_2_suffix;
  const std::string rzh1n2to3_sink_name =
      raw_prefix + "0" + " " + rzh1n2to_sink_3_suffix;
  const std::string mraw_tuning_source_name =
      mraw_prefix + "0" + " " + tuning_source_suffix;
  const std::string mraw_tuning_sink1_name =
      mraw_prefix + "0" + " " + tuning_sink_0_suffix;
  const std::string sv_imgo_1_sink_name =
      raw_prefix + "0" + " " + sv_imgo_sink_1_suffix;
  const std::string sv_imgo_2_sink_name =
      raw_prefix + "0" + " " + sv_imgo_sink_2_suffix;
  const std::string ipuo_sink_name =
      raw_prefix + "0" + " " + ipuo_sink_suffix;

  const std::string sec_sensor_name = sensor_prefix + "1";
  const std::string sec_seninf_name = seninf_prefix + "1";
  const std::string sec_hub_name = raw_prefix + "1";
  const std::string sec_svhub_name = camsv_prefix + "1";
  const std::string sec_mrawhub_name = mraw_prefix + "1";
  const std::string sec_rawi2_source_name =
      raw_prefix + "1" + " " + rawi_2_suffix;
  const std::string sec_tuning_source_name =
      raw_prefix + "1" + " " + tuning_source_suffix;
  const std::string sec_tuning_sink1_name =
      raw_prefix + "1" + " " + tuning_sink_0_suffix;
  const std::string sec_tuning_sink2_name =
      raw_prefix + "1" + " " + tuning_sink_1_suffix;
  const std::string sec_ext_sink1_name =
      raw_prefix + "1" + " " + ext_sink_0_suffix;
  const std::string sec_ext_sink2_name =
      raw_prefix + "1" + " " + ext_sink_1_suffix;
  const std::string sec_ext_sink3_name =
      raw_prefix + "1" + " " + ext_sink_2_suffix;
  const std::string sec_imgo_sink_name =
      raw_prefix + "1" + " " + raw_sink_suffix;
  const std::string sec_pure_raw_sink_name =
      raw_prefix + "1" + " " + pure_raw_sink_suffix;
  const std::string sec_svhub_sink_name =
      camsv_prefix + "1" + " " + camsv_sink_suffix;
  const std::string sec_svhub_ext_sink_name =
      camsv_prefix + "1" + " " + camsv_ext_sink_suffix;
  const std::string sec_yuvo1_sink_name =
      raw_prefix + "1" + " " + yuvo_sink_1_suffix;
  const std::string sec_yuvo2_sink_name =
      raw_prefix + "1" + " " + yuvo_sink_2_suffix;
  const std::string sec_yuvo3_sink_name =
      raw_prefix + "1" + " " + yuvo_sink_3_suffix;
  const std::string sec_yuvo4_sink_name =
      raw_prefix + "1" + " " + yuvo_sink_4_suffix;
  const std::string sec_yuvo5_sink_name =
      raw_prefix + "1" + " " + yuvo_sink_5_suffix;
  const std::string sec_drzs4no1_sink_name =
      raw_prefix + "1" + " " + drzs4no_sink_1_suffix;
  const std::string sec_drzs4no3_sink_name =
      raw_prefix + "1" + " " + drzs4no_sink_3_suffix;
  const std::string sec_drzb2no1_sink_name =
      raw_prefix + "1" + " " + drzb2no_sink_1_suffix;
  const std::string sec_rzh1n2to1_sink_name =
      raw_prefix + "1" + " " + rzh1n2to_sink_1_suffix;
  const std::string sec_rzh1n2to2_sink_name =
      raw_prefix + "1" + " " + rzh1n2to_sink_2_suffix;
  const std::string sec_rzh1n2to3_sink_name =
      raw_prefix + "1" + " " + rzh1n2to_sink_3_suffix;
  const std::string sec_mraw_tuning_source_name =
      mraw_prefix + "1" + " " + tuning_source_suffix;
  const std::string sec_mraw_tuning_sink1_name =
      mraw_prefix + "1" + " " + tuning_sink_0_suffix;
  const std::string sec_sv_imgo_1_sink_name =
      raw_prefix + "1" + " " + sv_imgo_sink_1_suffix;
  const std::string sec_sv_imgo_2_sink_name =
      raw_prefix + "1" + " " + sv_imgo_sink_2_suffix;
  const std::string sec_ipuo_sink_name =
      raw_prefix + "1" + " " + ipuo_sink_suffix;

  const std::string thd_sensor_name = sensor_prefix + "2";
  const std::string thd_seninf_name = seninf_prefix + "2";
  const std::string thd_hub_name = raw_prefix + "2";
  const std::string thd_svhub_name = camsv_prefix + "2";
  const std::string thd_mrawhub_name = mraw_prefix + "2";
  const std::string thd_rawi2_source_name =
      raw_prefix + "2" + " " + rawi_2_suffix;
  const std::string thd_tuning_source_name =
      raw_prefix + "2" + " " + tuning_source_suffix;
  const std::string thd_tuning_sink1_name =
      raw_prefix + "2" + " " + tuning_sink_0_suffix;
  const std::string thd_tuning_sink2_name =
      raw_prefix + "2" + " " + tuning_sink_1_suffix;
  const std::string thd_ext_sink1_name =
      raw_prefix + "2" + " " + ext_sink_0_suffix;
  const std::string thd_ext_sink2_name =
      raw_prefix + "2" + " " + ext_sink_1_suffix;
  const std::string thd_ext_sink3_name =
      raw_prefix + "2" + " " + ext_sink_2_suffix;
  const std::string thd_imgo_sink_name =
      raw_prefix + "2" + " " + raw_sink_suffix;
  const std::string thd_pure_raw_sink_name =
      raw_prefix + "2" + " " + pure_raw_sink_suffix;
  const std::string thd_svhub_sink_name =
      camsv_prefix + "2" + " " + camsv_sink_suffix;
  const std::string thd_svhub_ext_sink_name =
      camsv_prefix + "2" + " " + camsv_ext_sink_suffix;
  const std::string thd_yuvo1_sink_name =
      raw_prefix + "2" + " " + yuvo_sink_1_suffix;
  const std::string thd_yuvo2_sink_name =
      raw_prefix + "2" + " " + yuvo_sink_2_suffix;
  const std::string thd_yuvo3_sink_name =
      raw_prefix + "2" + " " + yuvo_sink_3_suffix;
  const std::string thd_yuvo4_sink_name =
      raw_prefix + "2" + " " + yuvo_sink_4_suffix;
  const std::string thd_yuvo5_sink_name =
      raw_prefix + "2" + " " + yuvo_sink_5_suffix;
  const std::string thd_drzs4no1_sink_name =
      raw_prefix + "2" + " " + drzs4no_sink_1_suffix;
  const std::string thd_drzs4no3_sink_name =
      raw_prefix + "2" + " " + drzs4no_sink_3_suffix;
  const std::string thd_drzb2no1_sink_name =
      raw_prefix + "2" + " " + drzb2no_sink_1_suffix;
  const std::string thd_rzh1n2to1_sink_name =
      raw_prefix + "2" + " " + rzh1n2to_sink_1_suffix;
  const std::string thd_rzh1n2to2_sink_name =
      raw_prefix + "2" + " " + rzh1n2to_sink_2_suffix;
  const std::string thd_rzh1n2to3_sink_name =
      raw_prefix + "2" + " " + rzh1n2to_sink_3_suffix;
  const std::string thd_mraw_tuning_source_name =
      mraw_prefix + "2" + " " + tuning_source_suffix;
  const std::string thd_mraw_tuning_sink1_name =
      mraw_prefix + "2" + " " + tuning_sink_0_suffix;
  const std::string thd_sv_imgo_1_sink_name =
      raw_prefix + "2" + " " + sv_imgo_sink_1_suffix;
  const std::string thd_sv_imgo_2_sink_name =
      raw_prefix + "2" + " " + sv_imgo_sink_2_suffix;
  const std::string thd_ipuo_sink_name =
      raw_prefix + "2" + " " + ipuo_sink_suffix;

  const std::string fourth_svhub_name = camsv_prefix + "3";
  const std::string fourth_svhub_sink_name =
      camsv_prefix + "3" + " " + camsv_sink_suffix;
  const std::string fourth_svhub_ext_sink_name =
      camsv_prefix + "3" + " " + camsv_ext_sink_suffix;
  const std::string fourth_sensor_name = sensor_prefix + "3";
  const std::string fourth_seninf_name = seninf_prefix + "3";
  const std::string fourth_mrawhub_name = mraw_prefix + "3";
  const std::string fourth_mraw_tuning_source_name =
      mraw_prefix + "3" + " " + tuning_source_suffix;
  const std::string fourth_mraw_tuning_sink1_name =
      mraw_prefix + "3" + " " + tuning_sink_0_suffix;
  const std::string fifth_svhub_name = camsv_prefix + "4";
  const std::string fifth_svhub_sink_name =
      camsv_prefix + "4" + " " + camsv_sink_suffix;
  const std::string fifth_svhub_ext_sink_name =
      camsv_prefix + "4" + " " + camsv_ext_sink_suffix;
  const std::string fifth_sensor_name = sensor_prefix + "4";
  const std::string fifth_seninf_name = seninf_prefix + "4";
  const std::string sixth_svhub_name = camsv_prefix + "5";
  const std::string sixth_svhub_sink_name =
      camsv_prefix + "5" + " " + camsv_sink_suffix;
  const std::string sixth_svhub_ext_sink_name =
      camsv_prefix + "5" + " " + camsv_ext_sink_suffix;
  const std::string seventh_svhub_name = camsv_prefix + "6";
  const std::string seventh_svhub_sink_name =
      camsv_prefix + "6" + " " + camsv_sink_suffix;
  const std::string seventh_svhub_ext_sink_name =
      camsv_prefix + "6" + " " + camsv_ext_sink_suffix;
  const std::string eighth_svhub_name = camsv_prefix + "7";
  const std::string eighth_svhub_sink_name =
      camsv_prefix + "7" + " " + camsv_sink_suffix;
  const std::string eighth_svhub_ext_sink_name =
      camsv_prefix + "7" + " " + camsv_ext_sink_suffix;
  const std::string ninth_svhub_name = camsv_prefix + "8";
  const std::string ninth_svhub_sink_name =
      camsv_prefix + "8" + " " + camsv_sink_suffix;
  const std::string ninth_svhub_ext_sink_name =
      camsv_prefix + "8" + " " + camsv_ext_sink_suffix;
  const std::string tenth_svhub_name = camsv_prefix + "9";
  const std::string tenth_svhub_sink_name =
      camsv_prefix + "9" + " " + camsv_sink_suffix;
  const std::string tenth_svhub_ext_sink_name =
      camsv_prefix + "9" + " " + camsv_ext_sink_suffix;
  const std::string eleventh_svhub_name = camsv_prefix + "10";
  const std::string eleventh_svhub_sink_name =
      camsv_prefix + "10" + " " + camsv_sink_suffix;
  const std::string eleventh_svhub_ext_sink_name =
      camsv_prefix + "10" + " " + camsv_ext_sink_suffix;
  const std::string twelfth_svhub_name = camsv_prefix + "11";
  const std::string twelfth_svhub_sink_name =
      camsv_prefix + "11" + " " + camsv_sink_suffix;
  const std::string twelfth_svhub_ext_sink_name =
      camsv_prefix + "11" + " " + camsv_ext_sink_suffix;
  const std::string thirteenth_svhub_name = camsv_prefix + "12";
  const std::string thirteenth_svhub_sink_name =
      camsv_prefix + "12" + " " + camsv_sink_suffix;
  const std::string thirteenth_svhub_ext_sink_name =
      camsv_prefix + "12" + " " + camsv_ext_sink_suffix;
  const std::string fourteenth_svhub_name = camsv_prefix + "13";
  const std::string fourteenth_svhub_sink_name =
      camsv_prefix + "13" + " " + camsv_sink_suffix;
  const std::string fourteenth_svhub_ext_sink_name =
      camsv_prefix + "13" + " " + camsv_ext_sink_suffix;
  const std::string fifteenth_svhub_name = camsv_prefix + "14";
  const std::string fifteenth_svhub_sink_name =
      camsv_prefix + "14" + " " + camsv_sink_suffix;
  const std::string fifteenth_svhub_ext_sink_name =
      camsv_prefix + "14" + " " + camsv_ext_sink_suffix;
  const std::string sixteenth_svhub_name = camsv_prefix + "15";
  const std::string sixteenth_svhub_sink_name =
      camsv_prefix + "15" + " " + camsv_sink_suffix;
  const std::string sixteenth_svhub_ext_sink_name =
      camsv_prefix + "15" + " " + camsv_ext_sink_suffix;


  // NOTE: According to ISP7.x sensor driver design,
  // some CAMSV hardware engines are reserved in the kernel driver and
  // cannot be used from the userspace side except for acdk which would not
  // be run with other features at the same time.
  // Since such rules is implicit and cannot be probed at runtime, we define
  // the amount of the kernel-only CAMSV hardware engines here.
  //
  // Please note the reserved entity id starts from 0, 1, etc.
  // That is, "mtk-cam camsv-0", "mtk-cam camsv-1", etc. are kernel-only
  // media entities.
  const std::string kUserspaceCAMSVStartingID = "10";
};  // class PipeMgrDefs

/**
 * Middleware image format and V4L2 pixel format mapping structure
 *
 * @ImageFormat: middleware image format
 * @PixelCode: V4L2 pixel format
 * @fullName: V4L2 pixel format full name
 * @shortName: V4L2 pixel format short name
 */
struct FormatInfo {
  uint32_t imageFormat;
  uint32_t pixelCode;
  std::string fullName;
  std::string shortName;
};  // struct FormatInfo

/**
 * Middleware image format and V4L2 pixel format mapping structure array
 */
extern const FormatInfo kFormatMapper[];

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7SP_PIPEMGRDEFS_H_
