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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPEMGRDEFS_H_
#define HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPEMGRDEFS_H_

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
static constexpr bool kMtkAeeEnabled = HAVE_AEE_FEATURE;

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
  // stream: mraw tuing output
  const std::string mraw_tuning_sink_infix = "partial-meta-";
  const std::string mraw_tuning_sink_0_suffix = mraw_tuning_sink_infix + "0";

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
static const FormatInfo kFormatMapper[] = {
    {eImgFmt_UNKNOWN, v4l2_fourcc('U', 'N', 'K', 'N'), "UNKNOWN", "UNKN"},
    {eImgFmt_YUY2, V4L2_PIX_FMT_YUYV, "V4L2_PIX_FMT_YUYV", "YUYV"},
    {eImgFmt_YVYU, V4L2_PIX_FMT_YVYU, "V4L2_PIX_FMT_YVYU", "YVYU"},
    {eImgFmt_UYVY, V4L2_PIX_FMT_UYVY, "V4L2_PIX_FMT_UYVY", "UYVY"},
    {eImgFmt_VYUY, V4L2_PIX_FMT_VYUY, "V4L2_PIX_FMT_VYUY", "VYUY"},
    {eImgFmt_NV12, V4L2_PIX_FMT_NV12, "V4L2_PIX_FMT_NV12", "NV12"},
    {eImgFmt_NV21, V4L2_PIX_FMT_NV21, "V4L2_PIX_FMT_NV21", "NV21"},
    {eImgFmt_NV16, V4L2_PIX_FMT_NV16, "V4L2_PIX_FMT_NV16", "NV16"},
    {eImgFmt_NV61, V4L2_PIX_FMT_NV61, "V4L2_PIX_FMT_NV61", "NV61"},
    {eImgFmt_YUYV_Y210, V4L2_PIX_FMT_YUYV10, "V4L2_PIX_FMT_YUYV10", "YUYA"},
    {eImgFmt_YVYU_Y210, V4L2_PIX_FMT_YVYU10, "V4L2_PIX_FMT_YVYU10", "YVYA"},
    {eImgFmt_UYVY_Y210, V4L2_PIX_FMT_UYVY10, "V4L2_PIX_FMT_UYVY10", "UYVA"},
    {eImgFmt_VYUY_Y210, V4L2_PIX_FMT_VYUY10, "V4L2_PIX_FMT_VYUY10", "YVUA"},
    {eImgFmt_YV12, V4L2_PIX_FMT_YVU420, "V4L2_PIX_FMT_YVU420", "YV12"},
    {eImgFmt_YUV_P210, V4L2_PIX_FMT_NV16_10, "V4L2_PIX_FMT_NV16_10 ", "16AU"},
    {eImgFmt_YVU_P210, V4L2_PIX_FMT_NV61_10, "V4L2_PIX_FMT_NV61_10 ", "61AU"},
    {eImgFmt_YUV_P010, V4L2_PIX_FMT_NV12_10, "V4L2_PIX_FMT_NV12_10 ", "12AU"},
    {eImgFmt_YVU_P010, V4L2_PIX_FMT_NV21_10, "V4L2_PIX_FMT_NV21_10 ", "21AU"},
    {eImgFmt_YUV_P012, V4L2_PIX_FMT_NV12_12, "V4L2_PIX_FMT_NV12_12 ", "12CU"},
    {eImgFmt_YVU_P012, V4L2_PIX_FMT_NV21_12, "V4L2_PIX_FMT_NV21_12 ", "21CU"},
    {eImgFmt_MTK_YUYV_Y210, V4L2_PIX_FMT_MTISP_YUYV10P,
     "V4L2_PIX_FMT_MTISP_YUYV10P ", "YUAP"},
    {eImgFmt_MTK_YVYU_Y210, V4L2_PIX_FMT_MTISP_YVYU10P,
     "V4L2_PIX_FMT_MTISP_YVYU10P ", "YVAP"},
    {eImgFmt_MTK_UYVY_Y210, V4L2_PIX_FMT_MTISP_UYVY10P,
     "V4L2_PIX_FMT_MTISP_UYVY10P ", "UYAP"},
    {eImgFmt_MTK_VYUY_Y210, V4L2_PIX_FMT_MTISP_VYUY10P,
     "V4L2_PIX_FMT_MTISP_VYUY10P ", "VYAP"},
    {eImgFmt_MTK_YUV_P210, V4L2_PIX_FMT_MTISP_NV16_10P,
     "V4L2_PIX_FMT_MTISP_NV16_10P ", "16AP"},
    {eImgFmt_MTK_YVU_P210, V4L2_PIX_FMT_MTISP_NV61_10P,
     "V4L2_PIX_FMT_MTISP_NV61_10P ", "61AP"},
    {eImgFmt_MTK_YUV_P010, V4L2_PIX_FMT_MTISP_NV12_10P,
     "V4L2_PIX_FMT_MTISP_NV12_10P ", "12AP"},
    {eImgFmt_MTK_YVU_P010, V4L2_PIX_FMT_MTISP_NV21_10P,
     "V4L2_PIX_FMT_MTISP_NV21_10P ", "21AP"},
    {eImgFmt_MTK_YUV_P012, V4L2_PIX_FMT_MTISP_NV12_12P,
     "V4L2_PIX_FMT_MTISP_NV12_12P ", "12CP"},
    {eImgFmt_MTK_YVU_P012, V4L2_PIX_FMT_MTISP_NV21_12P,
     "V4L2_PIX_FMT_MTISP_NV21_12P ", "21CP"},
    // bayer order expansion
    {eImgFmt_BAYER8_BGGR, V4L2_PIX_FMT_SBGGR8, "V4L2_PIX_FMT_SBGGR8",
     "MTISP_SBGGR8"},
    {eImgFmt_BAYER8_GBRG, V4L2_PIX_FMT_SGBRG8, "V4L2_PIX_FMT_SGBRG8",
     "MTISP_SGBRG8"},
    {eImgFmt_BAYER8_GRBG, V4L2_PIX_FMT_SGRBG8, "V4L2_PIX_FMT_SGRBG8",
     "MTISP_SGRBG8"},
    {eImgFmt_BAYER8_RGGB, V4L2_PIX_FMT_SRGGB8, "V4L2_PIX_FMT_SRGGB8",
     "MTISP_SRGGB8"},

    {eImgFmt_BAYER10_BGGR_UNPAK, V4L2_PIX_FMT_SBGGR10,
     "V4L2_PIX_FMT_SBGGR10", "SBGGR10"},
    {eImgFmt_BAYER10_GBRG_UNPAK, V4L2_PIX_FMT_SGBRG10,
     "V4L2_PIX_FMT_SGBRG10", "SGBRG10"},
    {eImgFmt_BAYER10_GRBG_UNPAK, V4L2_PIX_FMT_SGRBG10,
     "V4L2_PIX_FMT_SGRBG10", "SGRBG10"},
    {eImgFmt_BAYER10_RGGB_UNPAK, V4L2_PIX_FMT_SRGGB10,
     "V4L2_PIX_FMT_SRGGB10", "SRGGB10"},

    {eImgFmt_BAYER12_BGGR_UNPAK, V4L2_PIX_FMT_SBGGR12,
     "V4L2_PIX_FMT_SBGGR12", "SBGGR12"},
    {eImgFmt_BAYER12_GBRG_UNPAK, V4L2_PIX_FMT_SGBRG12,
     "V4L2_PIX_FMT_SGBRG12", "SGBRG12"},
    {eImgFmt_BAYER12_GRBG_UNPAK, V4L2_PIX_FMT_SGRBG12,
     "V4L2_PIX_FMT_SGRBG12", "SGRBG12"},
    {eImgFmt_BAYER12_RGGB_UNPAK, V4L2_PIX_FMT_SRGGB12,
     "V4L2_PIX_FMT_SRGGB12", "SRGGB12"},

    {eImgFmt_BAYER14_BGGR_UNPAK, V4L2_PIX_FMT_SBGGR14,
     "V4L2_PIX_FMT_SBGGR14", "SBGGR14"},
    {eImgFmt_BAYER14_GBRG_UNPAK, V4L2_PIX_FMT_SGBRG14,
     "V4L2_PIX_FMT_SGBRG14", "SGBRG14"},
    {eImgFmt_BAYER14_GRBG_UNPAK, V4L2_PIX_FMT_SGRBG14,
     "V4L2_PIX_FMT_SGRBG14", "SGRBG14"},
    {eImgFmt_BAYER14_RGGB_UNPAK, V4L2_PIX_FMT_SRGGB14,
     "V4L2_PIX_FMT_SRGGB14", "SRGGB14"},

    {eImgFmt_BAYER16_BGGR_UNPAK, V4L2_PIX_FMT_SBGGR16,
     "V4L2_PIX_FMT_SBGGR16", "SBGGR16"},
    {eImgFmt_BAYER16_GBRG_UNPAK, V4L2_PIX_FMT_SGBRG16,
     "V4L2_PIX_FMT_SGBRG16", "SGBRG16"},
    {eImgFmt_BAYER16_GRBG_UNPAK, V4L2_PIX_FMT_SGRBG16,
     "V4L2_PIX_FMT_SGRBG16", "SGRBG16"},
    {eImgFmt_BAYER16_RGGB_UNPAK, V4L2_PIX_FMT_SRGGB16,
     "V4L2_PIX_FMT_SRGGB16", "SRGGB16"},

    {eImgFmt_BAYER10_BGGR, V4L2_PIX_FMT_MTISP_SBGGR10,
     "V4L2_PIX_FMT_MTISP_SBGGR10", "MTISP_SBGGR10"},
    {eImgFmt_BAYER10_GBRG, V4L2_PIX_FMT_MTISP_SGBRG10,
     "V4L2_PIX_FMT_MTISP_SGBRG10", "MTISP_SGBRG10"},
    {eImgFmt_BAYER10_GRBG, V4L2_PIX_FMT_MTISP_SGRBG10,
     "V4L2_PIX_FMT_MTISP_SGRBG10", "MTISP_SGRBG10"},
    {eImgFmt_BAYER10_RGGB, V4L2_PIX_FMT_MTISP_SRGGB10,
     "V4L2_PIX_FMT_MTISP_SRGGB10", "MTISP_SRGGB10"},

    {eImgFmt_BAYER12_BGGR, V4L2_PIX_FMT_MTISP_SBGGR12,
     "V4L2_PIX_FMT_MTISP_SBGGR12", "MTISP_SBGGR12"},
    {eImgFmt_BAYER12_GBRG, V4L2_PIX_FMT_MTISP_SGBRG12,
     "V4L2_PIX_FMT_MTISP_SGBRG12", "MTISP_SGBRG12"},
    {eImgFmt_BAYER12_GRBG, V4L2_PIX_FMT_MTISP_SGRBG12,
     "V4L2_PIX_FMT_MTISP_SGRBG12", "MTISP_SGRBG12"},
    {eImgFmt_BAYER12_RGGB, V4L2_PIX_FMT_MTISP_SRGGB12,
     "V4L2_PIX_FMT_MTISP_SRGGB12", "MTISP_SRGGB12"},

    {eImgFmt_BAYER14_BGGR, V4L2_PIX_FMT_MTISP_SBGGR14,
     "V4L2_PIX_FMT_MTISP_SBGGR14", "MTISP_SBGGR14"},
    {eImgFmt_BAYER14_GBRG, V4L2_PIX_FMT_MTISP_SGBRG14,
     "V4L2_PIX_FMT_MTISP_SGBRG14", "MTISP_SGBRG14"},
    {eImgFmt_BAYER14_GRBG, V4L2_PIX_FMT_MTISP_SGRBG14,
     "V4L2_PIX_FMT_MTISP_SGRBG14", "MTISP_SGRBG14"},
    {eImgFmt_BAYER14_RGGB, V4L2_PIX_FMT_MTISP_SRGGB14,
     "V4L2_PIX_FMT_MTISP_SRGGB14", "MTISP_SRGGB14"},

    {eImgFmt_FG_BAYER8_BGGR, V4L2_PIX_FMT_MTISP_SBGGR8F,
     "V4L2_PIX_FMT_MTISP_SBGGR8F", "MTISP_SBGGR8F"},
    {eImgFmt_FG_BAYER8_GBRG, V4L2_PIX_FMT_MTISP_SGBRG8F,
     "V4L2_PIX_FMT_MTISP_SGBRG8F", "MTISP_SGBRG8F"},
    {eImgFmt_FG_BAYER8_GRBG, V4L2_PIX_FMT_MTISP_SGRBG8F,
     "V4L2_PIX_FMT_MTISP_SGRBG8F", "MTISP_SGRBG8F"},
    {eImgFmt_FG_BAYER8_RGGB, V4L2_PIX_FMT_MTISP_SRGGB8F,
     "V4L2_PIX_FMT_MTISP_SRGGB8F", "MTISP_SRGGB8F"},
    {eImgFmt_FG_BAYER10_BGGR, V4L2_PIX_FMT_MTISP_SBGGR10F,
     "V4L2_PIX_FMT_MTISP_SBGGR10F", "MTISP_SBGGR10F"},
    {eImgFmt_FG_BAYER10_GBRG, V4L2_PIX_FMT_MTISP_SGBRG10F,
     "V4L2_PIX_FMT_MTISP_SGBRG10F", "MTISP_SGBRG10F"},
    {eImgFmt_FG_BAYER10_GRBG, V4L2_PIX_FMT_MTISP_SGRBG10F,
     "V4L2_PIX_FMT_MTISP_SGRBG10F", "MTISP_SGRBG10F"},
    {eImgFmt_FG_BAYER10_RGGB, V4L2_PIX_FMT_MTISP_SRGGB10F,
     "V4L2_PIX_FMT_MTISP_SRGGB10F", "MTISP_SRGGB10F"},
    {eImgFmt_FG_BAYER12_BGGR, V4L2_PIX_FMT_MTISP_SBGGR12F,
     "V4L2_PIX_FMT_MTISP_SBGGR12F", "MTISP_SBGGR12F"},
    {eImgFmt_FG_BAYER12_GBRG, V4L2_PIX_FMT_MTISP_SGBRG12F,
     "V4L2_PIX_FMT_MTISP_SGBRG12F", "MTISP_SGBRG12F"},
    {eImgFmt_FG_BAYER12_GRBG, V4L2_PIX_FMT_MTISP_SGRBG12F,
     "V4L2_PIX_FMT_MTISP_SGRBG12F", "MTISP_SGRBG12F"},
    {eImgFmt_FG_BAYER12_RGGB, V4L2_PIX_FMT_MTISP_SRGGB12F,
     "V4L2_PIX_FMT_MTISP_SRGGB12F", "MTISP_SRGGB12F"},
    {eImgFmt_FG_BAYER14_BGGR, V4L2_PIX_FMT_MTISP_SBGGR14F,
     "V4L2_PIX_FMT_MTISP_SBGGR14F", "MTISP_SBGGR14F"},
    {eImgFmt_FG_BAYER14_GBRG, V4L2_PIX_FMT_MTISP_SGBRG14F,
     "V4L2_PIX_FMT_MTISP_SGBRG14F", "MTISP_SGBRG14F"},
    {eImgFmt_FG_BAYER14_GRBG, V4L2_PIX_FMT_MTISP_SGRBG14F,
     "V4L2_PIX_FMT_MTISP_SGRBG14F", "MTISP_SGRBG14F"},
    {eImgFmt_FG_BAYER14_RGGB, V4L2_PIX_FMT_MTISP_SRGGB14F,
     "V4L2_PIX_FMT_MTISP_SRGGB14F", "MTISP_SRGGB14F"},
    {eImgFmt_BAYER10_MIPI_BGGR, V4L2_PIX_FMT_SBGGR10P,
    "V4L2_PIX_FMT_SBGGR10P", "MIPI_SBGGR10"},
    {eImgFmt_BAYER10_MIPI_GBRG, V4L2_PIX_FMT_SGBRG10P,
    "V4L2_PIX_FMT_SGBRG10P", "MIPI_SGBRG10"},
    {eImgFmt_BAYER10_MIPI_GRBG, V4L2_PIX_FMT_SGRBG10P,
    "V4L2_PIX_FMT_SGRBG10P", "MIPI_SGRBG10"},
    {eImgFmt_BAYER10_MIPI_RGGB, V4L2_PIX_FMT_SRGGB10P,
    "V4L2_PIX_FMT_SRGGB10P", "MIPI_SRGGB10"},
    {eImgFmt_UFBC_NV12, V4L2_PIX_FMT_MTISP_NV12_UFBC,
    "V4L2_PIX_FMT_MTISP_NV12_UFBC", "MTISP_NV12_UFBC"},
    {eImgFmt_UFBC_NV21, V4L2_PIX_FMT_MTISP_NV21_UFBC,
    "V4L2_PIX_FMT_MTISP_NV21_UFBC", "MTISP_NV21_UFBC"},
    {eImgFmt_UFBC_YUV_P010, V4L2_PIX_FMT_MTISP_NV12_10_UFBC,
    "V4L2_PIX_FMT_MTISP_NV12_10_UFBC", "MTISP_NV12_10_UFBC"},
    {eImgFmt_UFBC_YVU_P010, V4L2_PIX_FMT_MTISP_NV21_10_UFBC,
    "V4L2_PIX_FMT_MTISP_NV21_10_UFBC", "MTISP_NV21_10_UFBC"},
    {eImgFmt_UFBC_YUV_P012, V4L2_PIX_FMT_MTISP_NV12_12_UFBC,
    "V4L2_PIX_FMT_MTISP_NV12_12_UFBC", "MTISP_NV12_12_UFBC"},
    {eImgFmt_UFBC_YVU_P012, V4L2_PIX_FMT_MTISP_NV21_12_UFBC,
    "V4L2_PIX_FMT_MTISP_NV21_12_UFBC", "MTISP_NV21_12_UFBC"},
    {eImgFmt_UFBC_BAYER8, V4L2_PIX_FMT_MTISP_BAYER8_UFBC,
    "V4L2_PIX_FMT_MTISP_BAYER8_UFBC", "MTISP_BAYER_8_UFBC"},
    {eImgFmt_UFBC_BAYER10, V4L2_PIX_FMT_MTISP_BAYER10_UFBC,
    "V4L2_PIX_FMT_MTISP_BAYER10_UFBC", "MTISP_BAYER_10_UFBC"},
    {eImgFmt_UFBC_BAYER12, V4L2_PIX_FMT_MTISP_BAYER12_UFBC,
    "V4L2_PIX_FMT_MTISP_BAYER12_UFBC", "MTISP_BAYER_12_UFBC"},
    {eImgFmt_UFBC_BAYER14, V4L2_PIX_FMT_MTISP_BAYER14_UFBC,
    "V4L2_PIX_FMT_MTISP_BAYER14_UFBC", "MTISP_BAYER_14_UFBC"},
    {eImgFmt_FG_BAYER8_PAK_3PLANE, V4L2_PIX_FMT_MTISP_SGRB8F,
    "V4L2_PIX_FMT_MTISP_SGRB8F", "MTISP_SGRB8F"},
    {eImgFmt_FG_BAYER10_PAK_3PLANE, V4L2_PIX_FMT_MTISP_SGRB10F,
    "V4L2_PIX_FMT_MTISP_SGRB10F", "MTISP_SGRB10F"},
    {eImgFmt_FG_BAYER12_PAK_3PLANE, V4L2_PIX_FMT_MTISP_SGRB12F,
    "V4L2_PIX_FMT_MTISP_SGRB12F", "MTISP_SGRB12F"},

    {eImgFmt_RGB12_BGGR_PAK_4PLANE, V4L2_PIX_FMT_MTISP_PLANAR_BGGR_12P,
    "V4L2_PIX_FMT_MTISP_PLANAR_BGGR_12P", "MTISP_PLANAR_BGGR_12P"},
    {eImgFmt_RGB12_GBRG_PAK_4PLANE, V4L2_PIX_FMT_MTISP_PLANAR_GBRG_12P,
    "V4L2_PIX_FMT_MTISP_PLANAR_GBRG_12P", "MTISP_PLANAR_GBRG_12P"},
    {eImgFmt_RGB12_GRBG_PAK_4PLANE, V4L2_PIX_FMT_MTISP_PLANAR_GRBG_12P,
    "V4L2_PIX_FMT_MTISP_PLANAR_GRBG_12P", "MTISP_PLANAR_GRBG_12P"},
    {eImgFmt_RGB12_RGGB_PAK_4PLANE, V4L2_PIX_FMT_MTISP_PLANAR_RGGB_12P,
    "V4L2_PIX_FMT_MTISP_PLANAR_RGGB_12P", "MTISP_PLANAR_RGGB_12P"},

    // meta format: meta setting
    {eImgFmt_HW_META_CFG, V4L2_META_FMT_MTISP_PARAMS,
     "V4L2_META_FMT_MTISP_PARAMS", "MTISP_PARAMS"},
    // meta format: meta setting (RGBW)
    {eImgFmt_HW_META_CFG_RGBW, V4L2_META_FMT_MTISP_PARAMS_RGBW,
     "V4L2_META_FMT_MTISP_PARAMS", "MTISP_PARAMS_RGBW"},
    // meta format: AA statistics
    {eImgFmt_HW_STT_0, V4L2_META_FMT_MTISP_3A,
     "V4L2_META_FMT_MTISP_3A", "MTISP_3A"},
    // meta format: AA statistics (RGBW)
    {eImgFmt_HW_STT_0_RGBW, V4L2_META_FMT_MTISP_3A_RGBW,
     "V4L2_META_FMT_MTISP_3A_RGBW", "MTISP_3A_RGBW"},
    // meta format: AF statistics
    {eImgFmt_HW_STT_1, V4L2_META_FMT_MTISP_AF,
     "V4L2_META_FMT_MTISP_AF", "MTISP_AF"},
    // meta format: AF statistics (RGBW)
    {eImgFmt_HW_STT_1_RGBW, V4L2_META_FMT_MTISP_AF_RGBW,
     "V4L2_META_FMT_MTISP_AF_RGBW", "MTISP_AF_RGBW"},
};

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPEMGRDEFS_H_
