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

#define LOG_TAG "MtkCam/PipeMgr"

#include <dlfcn.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <mtk_cam-meta.h>
#include <video/mtk_camera-v4l2-controls-7sp.h>
#include <video/mtk_camera-videodev2.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/CamsysDeployment.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipelineDeployment.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/ISPVersionAdaptor.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/SensorExternalIspPipe.h>
#include <mtkcam-core/hw/external/IExternalIsp.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <algorithm>
#include <atomic>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <regex>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>
#include <functional>
#include <cstddef>

#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))

#define V4L2_FOURCC_SPECIFIERS "%c%c%c%c"
#define V4L2_FOURCC_ARGS(fourcc)   \
  (fourcc) & 0x7f, ((fourcc) >> 8) & 0x7f, ((fourcc) >> 16) & 0x7f, \
  ((fourcc) >> 24) & 0x7f

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

const std::vector<NodeId> PipeMgr::resetBufNumNodes = {
  NODE_ID_YUVO_1,
  NODE_ID_YUVO_2
};

using ::NSCam::utils::sys::FileDescriptor;

static inline std::string FormatToString(int32_t format) {
  return std::string(reinterpret_cast<char*>(&format), 4);
}

/**
 * Middleware image format and V4L2 pixel format mapping structure array
 *
 * Elements in kFormatMapper mainly can be classified into three categories.
 * [1] public ImageFormat can be directly (1-to-1) mapped to V4L2 pixel format.
 * [2] public ImageFormat combined with bayer-order can be mapped to V4L2 pixel
 *     format. These formats need to be defined in ImageFormatExt.h
 * [3] Internal use format (not defined in public ImageFormat). These formats
 *     need to be defined in ImageFormatExt.h after eImgFmt_RESERVED.
 */
const FormatInfo kFormatMapper[] = {
    {eImgFmt_UNKNOWN, v4l2_fourcc('U', 'N', 'K', 'N'), "UNKNOWN", "UNKN"},
    // TYPE_1: Directly mapped (variants of YUV formats)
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

    // TYPE_2: bayer order expansion
    {eImgFmt_BAYER8_BGGR, V4L2_PIX_FMT_SBGGR8, "V4L2_PIX_FMT_SBGGR8",
     "MTISP_SBGGR8"},
    {eImgFmt_BAYER8_GBRG, V4L2_PIX_FMT_SGBRG8, "V4L2_PIX_FMT_SGBRG8",
     "MTISP_SGBRG8"},
    {eImgFmt_BAYER8_GRBG, V4L2_PIX_FMT_SGRBG8, "V4L2_PIX_FMT_SGRBG8",
     "MTISP_SGRBG8"},
    {eImgFmt_BAYER8_RGGB, V4L2_PIX_FMT_SRGGB8, "V4L2_PIX_FMT_SRGGB8",
     "MTISP_SRGGB8"},
    //
    {eImgFmt_BAYER10_BGGR_UNPAK, V4L2_PIX_FMT_SBGGR10,
     "V4L2_PIX_FMT_SBGGR10", "SBGGR10"},
    {eImgFmt_BAYER10_GBRG_UNPAK, V4L2_PIX_FMT_SGBRG10,
     "V4L2_PIX_FMT_SGBRG10", "SGBRG10"},
    {eImgFmt_BAYER10_GRBG_UNPAK, V4L2_PIX_FMT_SGRBG10,
     "V4L2_PIX_FMT_SGRBG10", "SGRBG10"},
    {eImgFmt_BAYER10_RGGB_UNPAK, V4L2_PIX_FMT_SRGGB10,
     "V4L2_PIX_FMT_SRGGB10", "SRGGB10"},
    //
    {eImgFmt_BAYER12_BGGR_UNPAK, V4L2_PIX_FMT_SBGGR12,
     "V4L2_PIX_FMT_SBGGR12", "SBGGR12"},
    {eImgFmt_BAYER12_GBRG_UNPAK, V4L2_PIX_FMT_SGBRG12,
     "V4L2_PIX_FMT_SGBRG12", "SGBRG12"},
    {eImgFmt_BAYER12_GRBG_UNPAK, V4L2_PIX_FMT_SGRBG12,
     "V4L2_PIX_FMT_SGRBG12", "SGRBG12"},
    {eImgFmt_BAYER12_RGGB_UNPAK, V4L2_PIX_FMT_SRGGB12,
     "V4L2_PIX_FMT_SRGGB12", "SRGGB12"},
    //
    {eImgFmt_BAYER14_BGGR_UNPAK, V4L2_PIX_FMT_SBGGR14,
     "V4L2_PIX_FMT_SBGGR14", "SBGGR14"},
    {eImgFmt_BAYER14_GBRG_UNPAK, V4L2_PIX_FMT_SGBRG14,
     "V4L2_PIX_FMT_SGBRG14", "SGBRG14"},
    {eImgFmt_BAYER14_GRBG_UNPAK, V4L2_PIX_FMT_SGRBG14,
     "V4L2_PIX_FMT_SGRBG14", "SGRBG14"},
    {eImgFmt_BAYER14_RGGB_UNPAK, V4L2_PIX_FMT_SRGGB14,
     "V4L2_PIX_FMT_SRGGB14", "SRGGB14"},
    //
    {eImgFmt_BAYER16_BGGR_UNPAK, V4L2_PIX_FMT_SBGGR16,
     "V4L2_PIX_FMT_SBGGR16", "SBGGR16"},
    {eImgFmt_BAYER16_GBRG_UNPAK, V4L2_PIX_FMT_SGBRG16,
     "V4L2_PIX_FMT_SGBRG16", "SGBRG16"},
    {eImgFmt_BAYER16_GRBG_UNPAK, V4L2_PIX_FMT_SGRBG16,
     "V4L2_PIX_FMT_SGRBG16", "SGRBG16"},
    {eImgFmt_BAYER16_RGGB_UNPAK, V4L2_PIX_FMT_SRGGB16,
     "V4L2_PIX_FMT_SRGGB16", "SRGGB16"},
    //
    {eImgFmt_BAYER10_BGGR, V4L2_PIX_FMT_MTISP_SBGGR10,
     "V4L2_PIX_FMT_MTISP_SBGGR10", "MTISP_SBGGR10"},
    {eImgFmt_BAYER10_GBRG, V4L2_PIX_FMT_MTISP_SGBRG10,
     "V4L2_PIX_FMT_MTISP_SGBRG10", "MTISP_SGBRG10"},
    {eImgFmt_BAYER10_GRBG, V4L2_PIX_FMT_MTISP_SGRBG10,
     "V4L2_PIX_FMT_MTISP_SGRBG10", "MTISP_SGRBG10"},
    {eImgFmt_BAYER10_RGGB, V4L2_PIX_FMT_MTISP_SRGGB10,
     "V4L2_PIX_FMT_MTISP_SRGGB10", "MTISP_SRGGB10"},
    //
    {eImgFmt_BAYER12_BGGR, V4L2_PIX_FMT_MTISP_SBGGR12,
     "V4L2_PIX_FMT_MTISP_SBGGR12", "MTISP_SBGGR12"},
    {eImgFmt_BAYER12_GBRG, V4L2_PIX_FMT_MTISP_SGBRG12,
     "V4L2_PIX_FMT_MTISP_SGBRG12", "MTISP_SGBRG12"},
    {eImgFmt_BAYER12_GRBG, V4L2_PIX_FMT_MTISP_SGRBG12,
     "V4L2_PIX_FMT_MTISP_SGRBG12", "MTISP_SGRBG12"},
    {eImgFmt_BAYER12_RGGB, V4L2_PIX_FMT_MTISP_SRGGB12,
     "V4L2_PIX_FMT_MTISP_SRGGB12", "MTISP_SRGGB12"},
    //
    {eImgFmt_BAYER14_BGGR, V4L2_PIX_FMT_MTISP_SBGGR14,
     "V4L2_PIX_FMT_MTISP_SBGGR14", "MTISP_SBGGR14"},
    {eImgFmt_BAYER14_GBRG, V4L2_PIX_FMT_MTISP_SGBRG14,
     "V4L2_PIX_FMT_MTISP_SGBRG14", "MTISP_SGBRG14"},
    {eImgFmt_BAYER14_GRBG, V4L2_PIX_FMT_MTISP_SGRBG14,
     "V4L2_PIX_FMT_MTISP_SGRBG14", "MTISP_SGRBG14"},
    {eImgFmt_BAYER14_RGGB, V4L2_PIX_FMT_MTISP_SRGGB14,
     "V4L2_PIX_FMT_MTISP_SRGGB14", "MTISP_SRGGB14"},
    //
    {eImgFmt_BAYER22_PAK_BGGR, V4L2_PIX_FMT_MTISP_SBGGR22,
     "V4L2_PIX_FMT_MTISP_SBGGR22", "MTISP_SBGGR22"},
    {eImgFmt_BAYER22_PAK_GBRG, V4L2_PIX_FMT_MTISP_SGBRG22,
     "V4L2_PIX_FMT_MTISP_SGBRG22", "MTISP_SGBRG22"},
    {eImgFmt_BAYER22_PAK_GRBG, V4L2_PIX_FMT_MTISP_SGRBG22,
     "V4L2_PIX_FMT_MTISP_SGRBG22", "MTISP_SGRBG22"},
    {eImgFmt_BAYER22_PAK_RGGB, V4L2_PIX_FMT_MTISP_SRGGB22,
     "V4L2_PIX_FMT_MTISP_SRGGB22", "MTISP_SRGGB22"},
    //
    {eImgFmt_FG_BAYER8_BGGR, V4L2_PIX_FMT_MTISP_SBGGR8F,
     "V4L2_PIX_FMT_MTISP_SBGGR8F", "MTISP_SBGGR8F"},
    {eImgFmt_FG_BAYER8_GBRG, V4L2_PIX_FMT_MTISP_SGBRG8F,
     "V4L2_PIX_FMT_MTISP_SGBRG8F", "MTISP_SGBRG8F"},
    {eImgFmt_FG_BAYER8_GRBG, V4L2_PIX_FMT_MTISP_SGRBG8F,
     "V4L2_PIX_FMT_MTISP_SGRBG8F", "MTISP_SGRBG8F"},
    {eImgFmt_FG_BAYER8_RGGB, V4L2_PIX_FMT_MTISP_SRGGB8F,
     "V4L2_PIX_FMT_MTISP_SRGGB8F", "MTISP_SRGGB8F"},
    //
    {eImgFmt_FG_BAYER10_BGGR, V4L2_PIX_FMT_MTISP_SBGGR10F,
     "V4L2_PIX_FMT_MTISP_SBGGR10F", "MTISP_SBGGR10F"},
    {eImgFmt_FG_BAYER10_GBRG, V4L2_PIX_FMT_MTISP_SGBRG10F,
     "V4L2_PIX_FMT_MTISP_SGBRG10F", "MTISP_SGBRG10F"},
    {eImgFmt_FG_BAYER10_GRBG, V4L2_PIX_FMT_MTISP_SGRBG10F,
     "V4L2_PIX_FMT_MTISP_SGRBG10F", "MTISP_SGRBG10F"},
    {eImgFmt_FG_BAYER10_RGGB, V4L2_PIX_FMT_MTISP_SRGGB10F,
     "V4L2_PIX_FMT_MTISP_SRGGB10F", "MTISP_SRGGB10F"},
    //
    {eImgFmt_FG_BAYER12_BGGR, V4L2_PIX_FMT_MTISP_SBGGR12F,
     "V4L2_PIX_FMT_MTISP_SBGGR12F", "MTISP_SBGGR12F"},
    {eImgFmt_FG_BAYER12_GBRG, V4L2_PIX_FMT_MTISP_SGBRG12F,
     "V4L2_PIX_FMT_MTISP_SGBRG12F", "MTISP_SGBRG12F"},
    {eImgFmt_FG_BAYER12_GRBG, V4L2_PIX_FMT_MTISP_SGRBG12F,
     "V4L2_PIX_FMT_MTISP_SGRBG12F", "MTISP_SGRBG12F"},
    {eImgFmt_FG_BAYER12_RGGB, V4L2_PIX_FMT_MTISP_SRGGB12F,
     "V4L2_PIX_FMT_MTISP_SRGGB12F", "MTISP_SRGGB12F"},
    //
    {eImgFmt_FG_BAYER14_BGGR, V4L2_PIX_FMT_MTISP_SBGGR14F,
     "V4L2_PIX_FMT_MTISP_SBGGR14F", "MTISP_SBGGR14F"},
    {eImgFmt_FG_BAYER14_GBRG, V4L2_PIX_FMT_MTISP_SGBRG14F,
     "V4L2_PIX_FMT_MTISP_SGBRG14F", "MTISP_SGBRG14F"},
    {eImgFmt_FG_BAYER14_GRBG, V4L2_PIX_FMT_MTISP_SGRBG14F,
     "V4L2_PIX_FMT_MTISP_SGRBG14F", "MTISP_SGRBG14F"},
    {eImgFmt_FG_BAYER14_RGGB, V4L2_PIX_FMT_MTISP_SRGGB14F,
     "V4L2_PIX_FMT_MTISP_SRGGB14F", "MTISP_SRGGB14F"},
    //
    {eImgFmt_BAYER10_MIPI_BGGR, V4L2_PIX_FMT_SBGGR10P,
    "V4L2_PIX_FMT_SBGGR10P", "MIPI_SBGGR10"},
    {eImgFmt_BAYER10_MIPI_GBRG, V4L2_PIX_FMT_SGBRG10P,
    "V4L2_PIX_FMT_SGBRG10P", "MIPI_SGBRG10"},
    {eImgFmt_BAYER10_MIPI_GRBG, V4L2_PIX_FMT_SGRBG10P,
    "V4L2_PIX_FMT_SGRBG10P", "MIPI_SGRBG10"},
    {eImgFmt_BAYER10_MIPI_RGGB, V4L2_PIX_FMT_SRGGB10P,
    "V4L2_PIX_FMT_SRGGB10P", "MIPI_SRGGB10"},

    // TYPE_1: Directly mapped (UFO related formats / VAINR usage)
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

    // TYPE_2: bayer order expansion (for VAINR)
    {eImgFmt_RGB12_BGGR_PAK_4PLANE, V4L2_PIX_FMT_MTISP_PLANAR_BGGR_12P,
    "V4L2_PIX_FMT_MTISP_PLANAR_BGGR_12P", "MTISP_PLANAR_BGGR_12P"},
    {eImgFmt_RGB12_GBRG_PAK_4PLANE, V4L2_PIX_FMT_MTISP_PLANAR_GBRG_12P,
    "V4L2_PIX_FMT_MTISP_PLANAR_GBRG_12P", "MTISP_PLANAR_GBRG_12P"},
    {eImgFmt_RGB12_GRBG_PAK_4PLANE, V4L2_PIX_FMT_MTISP_PLANAR_GRBG_12P,
    "V4L2_PIX_FMT_MTISP_PLANAR_GRBG_12P", "MTISP_PLANAR_GRBG_12P"},
    {eImgFmt_RGB12_RGGB_PAK_4PLANE, V4L2_PIX_FMT_MTISP_PLANAR_RGGB_12P,
    "V4L2_PIX_FMT_MTISP_PLANAR_RGGB_12P", "MTISP_PLANAR_RGGB_12P"},

    // TYPE_3: Internal use format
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

/**
 * IPipeMgr
 *
 */
PipeMgr::PipeMgr()
    : camsysDeploy_(nullptr),
      mtkV4l2Cam_(),
      mediaIdx_(0),
      boundPipeStreams_(),
      sparePipeStreams_(),
      max_pdi_size_(0),
      max_pdo_size_(0) {}

PipeMgr::~PipeMgr() {
  LOGD("%s", __FUNCTION__);
  sensorModeStorage_.clear();
  coreInputSizePool_.clear();
  sensorStaticInfo_.clear();
  releaseResources();
}

void PipeMgr::setPipeMgr(std::shared_ptr<PipeMgr> pipemgr) {
  pipemgr_ = pipemgr;
  requestLicenseMgr_ = std::make_shared<RequestLicenseMgr>(pipemgr_);
}

std::shared_ptr<IPipeMgr> IPipeMgr::getInstance() {
  LOGV("%s", __FUNCTION__);
  static std::shared_ptr<PipeMgr> pipeMgr =
      std::shared_ptr<PipeMgr>(new PipeMgr);
  pipeMgr->init();
  return pipeMgr;
}

// TODO(MTK): move to utility or somewhere
char* PipeMgr::CurrentTimeUsec(char* timeString) {
  struct timeval tv;

  gettimeofday(&tv, NULL);
  if (snprintf(timeString, TIMEVAL_USEC_L * sizeof(char),
      "%.6ld", tv.tv_usec) < 0)
    LOGE("snprintf return negative value");
  return timeString;
}

// TODO(MTK): move to utility or somewhere
char* PipeMgr::CurrentTime(char* timeString) {
  time_t currentTime;
  char cTimeString[CTIMER_STRING_L];
  struct timeval tv;

  currentTime = time(NULL);
  if (currentTime < 0)
    LOGE("time return negative value");
  gettimeofday(&tv, NULL);

  ctime_r(&currentTime, cTimeString);
  if (snprintf(timeString, (CTIMER_STRING_L + TIMEVAL_USEC_L) * sizeof(char),
           "%.19s.%d", cTimeString, tv.tv_usec) < 0)
    LOGE("snprintf return negative value");
  return timeString;
}

/**
 * Request request allocation
 *
 * Using V4L2 request API to support per-frame-based configuration, it needs to
 * allocate a request_fd first.
 *
 * @return newly allocated request fd
 */
int32_t PipeMgr::allocateRequest() {
  int32_t requestFd = -1;

  if (LIKELY(mtkV4l2Cam_->allocateRequest(mediaIdx_, requestFd) ==
      NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    return requestFd;
  } else {
    LOGE("allocate request failed");
  }

  return 0;
}

/**
 * IRequestLicenseOperator
 */
/**
 * RequestLicense acquiring
 *
 * Using RequestLicense to support per-frame-based configuration
 *
 * @return newly acquired RequestLicense
 */
std::unique_ptr<IRequestLicense> PipeMgr::acquire() {
  CAM_TRACE_NAME("PipeMgr.acquire");
  return requestLicenseMgr_->acquire();
}

/**
 * Duplicate an existed Request License
 *
 * Duplicate an existed Request License does user reference
 * count increasing.
 *
 * @param[in] previous acquired request fd
 * @return RequestLicense with assigned request fd
 */
std::unique_ptr<IRequestLicense> PipeMgr::duplicate(int32_t availableFd) {
  CAM_TRACE_NAME("PipeMgr.duplicate");
  return requestLicenseMgr_->duplicate(availableFd);
}

/**
 * Release a Request License for frame-based request enqueue
 *
 * @param[in] RequestLicense to release
 *
 */
void PipeMgr::release(std::unique_ptr<IRequestLicense>&& reqLicense,
                      bool synchronous, bool verbose) {
  CAM_TRACE_NAME("PipeMgr.release");
  requestLicenseMgr_->release(std::move(reqLicense), synchronous, verbose);
}

/**
 * Reuse an existed Request License
 *
 * In V4L2 framework, a request_fd can be re-init (reuse) to reduce new request
 * allocation overhead after the request is processed.
 * Reusing an existed Request License does request re-init and user reference
 * count increasing.
 *
 * @param[in] requestFd: previously acquired request fd
 * @param[in] skipReinitRequest:
 * close request file descriptor if true; otherwise re-init it
 * @return EPipeMgr::NO_ERROR if the requestFd has been recycled
 * successfully and its ownership is transferred to RequestLicenseMgr.
 *
 * EPipeMgr::NO_OPERATION is returned either the requestFd
 * does not reside in the released information set or
 * the requestFd is still in use by driver.
 * The requestFd ownership retains as is.
 *
 * EPipeMgr::NO_ERROR is returned for other unexpected error
 * so as the requestFd cannot be recycled and its ownership retains as is.
 */
EPipeMgr PipeMgr::recycle(int32_t requestFd, bool skipReinitRequest) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(),
    "PipeMgr.recycle req(%d) skipReinit(%d)", requestFd, skipReinitRequest);

  return requestLicenseMgr_->recycle(
    mediaIdx_, *mtkV4l2Cam_, requestFd, skipReinitRequest);
}

/**
 * Enqueue request to driver by assigned request fd
 *
 * @return status code
 *
 */
int32_t PipeMgr::queueRequest(int32_t fd) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  status = mtkV4l2Cam_->queueRequest(mediaIdx_, fd);
  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("queue request:%d fail", fd);
    return status;
  }

  return status;
}

/**
 * Dynamic loading CCD library as an one-time initialization
 *
 * @return status code: ERROR means error,
 * EPipeMgr::NO_ERROR or EPipeMgr::NO_OPERATION means no error
 */
int32_t PipeMgr::launchCcdLocked() {
  // Make sure CCD should be in the same process with your test or
  // the buffer access will be invalid.
  // Here is the steps you should follow when you run the UT programs
  // 1. set property to off, kill camerahalserver process
  // 2. set property to on, start pipemgr UT
  static bool enableCCD = NSCam::Utils::Properties::property_get_int32(
                   "vendor.debug.camera.enableccd", 1);

  if (LIKELY(mIsCCDLaunched) || !enableCCD) {
    LOGV("CCD has been launched, do nothing");
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  static const std::unique_ptr<void, int(*)(void*)> handle(
      dlopen("libccd.so", RTLD_NOW), dlclose);

  if (!handle) {
    LOGE("dlerror: %s", dlerror());
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto fn_init = (void (*)())dlsym(handle.get(), "ccd_init");
  if (!fn_init) {
    LOGE("dlerror: %s", dlerror());
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  (*fn_init)();

  mIsCCDLaunched = true;

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Initialize PipeMgr parameters
 *
 */
void PipeMgr::init() {
  CAM_TRACE_CALL();
  std::lock_guard<std::mutex> _l(lock_);

  // do nothing if MtkCameraV4L2 API has been created
  if (mtkV4l2Cam_)
    return;

  // launch CCD, valid status is either
  // NO_ERROR or NO_OPERATION (i.e. CCD has been launched before)
  auto ccdStatus = launchCcdLocked();
  CAM_ULOGM_ASSERT(ccdStatus == NSCam::toLiteral(EPipeMgr::NO_ERROR) ||
                       ccdStatus == NSCam::toLiteral(EPipeMgr::NO_OPERATION),
                   "launch CCD failed(%d), please check it", ccdStatus);

  mIsBufferDumpEnable = (NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgr.bufdump", 0) > 0);
  mIsAfDumpEnable = isAfDumpEnable();
  mIsDumpFolderExist = isDumpFolderExist();
  mUseExternalIsp = (NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.externalisp", 0) == 1);

  DynamicLog::determineLevel();
  mLogdEn = NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(
      NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID),
      NSCam::Utils::ULog::DETAILS_DECISION_KEY);

  mTimeTrackingEn = mTimeTrackingEn && mLogdEn;

  DLOGD("sparePipeStreams size(%zu)", sparePipeStreams_.size());

  // create MtkCameraV4L2 API
  mtkV4l2Cam_.reset(new MtkCameraV4L2API());

  // open media device by the complete topopogy's model name
  const int camsysPipelineEnabledNodes =
      (META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |            // META IN/OUT
       YUVO1_EN | YUVO2_EN | YUVO3_EN | YUVO4_EN | YUVO5_EN |  // YUV OUT
       DRZS4NO1_EN | DRZS4NO3_EN |                             // DRZ OUT
       RZH1N2TO1_EN | RZH1N2TO2_EN | RZH1N2TO3_EN |            // RZ  OUT
       RAWI2_EN |                                              // RAW IN
       SVIMGO1_EN | SVIMGO2_EN | EXTMETA_0_EN | EXTMETA_1_EN | EXTMETA_2_EN);

  int32_t status = mtkV4l2Cam_->openMediaDevice(mediaIdx_, kDefs_.mdev_name,
                                                camsysPipelineEnabledNodes);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("open media device failed(%d)", status);
    return;
  }

  // enumerate media entities
  // TODO(MTK): dynamically setup respective sensor amount of topology
  // TODO(MTK): open all device except sensor to prevent sensor power-on/off
  std::unordered_map<std::string, std::shared_ptr<MediaEntity>> mediaEntities;

  const BasicName basicName;
  deviceTopology_ = DeviceTopology();
  status = mtkV4l2Cam_->getMediaEntities(mediaIdx_, mediaEntities,
                                         deviceTopology_, basicName);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR) ||
      mediaEntities.size() == 0) {
    LOGE("collect all media entities failed(%d)", status);
  }

  numSupportSensor = deviceTopology_.sensorIds.size();

  // find all sensors and sensor interfaces thereof (Sensor Set)
  // NOTE: the media link from sensor to sensor interface is IMMUTABLE
  std::unordered_map<isp7::SensorId, SensorPipe::SensorToSensorInterfacePair>
      sensorSet;

  // 1. add media entity to sensor set if its name starts with "sensor"
  // The first deviceTopology_.sensorIds.size() mediaEntities are sensors
  for (int sensorId : deviceTopology_.sensorIds) {
    std::string entityName{basicName.sensor +
                           std::to_string(sensorId)};
    auto&& mediaEntity = mediaEntities[entityName];
    CAM_ULOGM_ASSERT(mediaEntity, "Fail to get media entity(%s)",
                     entityName.c_str());

    // show sensor's source pad information
    std::vector<media_link_desc> links;
    mediaEntity->getLinkDesc(links);
    CAM_ULOGM_ASSERT(links.size() == 1,
                      "sensor-seninf should be 1-to-1 mapping");

    sensorSet[isp7::SensorId(sensorId)].first = std::move(mediaEntity);
    DLOGD("add MediaEntity(%s) to the sensor set", entityName.c_str());
  }

  // 2. add media entity to sensor set if it is linked with sensor
  // NOTE:
  //   1. Although only one sensor-seninf enabled media link is allowed,
  //      it is valid for a N-to-1 sensor-seninf relationship.
  //   2. The first deviceTopology_.seninfIds.size() element in
  //      mediaEntities are sensors

  // lambda function used in phase 2
  auto isSensorConnected = [](const SharedMediaEntity& sensor,
                              const SharedMediaEntity& sink) {
    std::vector<media_link_desc> links;

    // get the pad' entity ID at the target of this link
    sensor->getLinkDesc(links);

    CAM_ULOGM_ASSERT(links.size() == 1, "not 1-to-N mapping");

    // return true if sensor media entity's sink pad links to sink entity
    return links[0].sink.entity == sink->getEntityid();
  };

  for (int seninfId : deviceTopology_.seninfIds) {
    std::string entityName{basicName.seninf + "-" +
                           std::to_string(seninfId)};
    auto&& mediaEntity = mediaEntities[entityName];
    CAM_ULOGM_ASSERT(mediaEntity, "Fail to get media entity(%s)",
                     entityName.c_str());

    // e.g.
    // a. dynamic link (happens between sensor-seninf and raw), e.g.:
    // [sensor0 <===> seninf0] <---> raw0
    // [sensor0 <===> seninf0] <---> raw1
    //
    // b. immutable link (happens between sensor and seninf), e.g.:
    // [sensor0 <===> seninf0] <---> raw0
    // [sensor1 <===> seninf0] <---> raw0
    for (auto& [sensorId, sensorToSeninf] : sensorSet) {
      // add this media entity to sensor-to-seninf set if there is
      // a media link between them.
      // TODO(MTK): check if need to keep senif media entity that is not
      // connected with a sensor media entity
      if (isSensorConnected(sensorToSeninf.first, mediaEntity)) {
        DLOGD("bind MediaEntity(%s) to sensor(%s)", mediaEntity->getName(),
              sensorToSeninf.first->getName());
        sensorToSeninf.second = std::move(mediaEntity);
        break;
      }
    }
  }

  // 2.1. check all sensor is linked to a seninf
  // NOTE: If it is not, it may be the case that several sensors share the same
  // seninf. Therefore, we check again with other seninfs picked out by other
  // sensors.
  for (auto& [sensorId, sensorToSeninf] : sensorSet) {
    auto& [sensorEntity, seninfEntity] = sensorToSeninf;

    // check if all sensor is linked to a seninf
    if (seninfEntity) {
      DLOGD("sensorEnity(%s) is already linked to seninf(%s)",
            sensorEntity->getName(), seninfEntity->getName());
      continue;
    }
    DLOGD("sensorEntity(%s) is alone, checked with other seninf",
          sensorEntity->getName());

    // alone sensor check with other picked-out seninf
    for (auto& [id, sensorPair] : sensorSet) {
      if (sensorId == id)  // only check with other sensors
        continue;

      auto& [otherSensor, otherSeninf] = sensorPair;
      if (isSensorConnected(sensorEntity, otherSeninf)) {
        LOGD("sensor(%s)and(%s) share seninf(%s)", otherSensor->getName(),
             sensorEntity->getName(), otherSeninf->getName());
        sensorToSeninf.second = otherSeninf;
      }
    }

    if (UNLIKELY(!seninfEntity)) {
      LOGW("NOT FOUND for sensor (%s), dump all MediaEntities.",
           sensorEntity->getName());

      // dump all entities in 'mediaEntities'
      std::string debugMsg("Remaining Entities in mediaEntities: ");
      int32_t idx = 0;
      for (auto& [_, entity] : mediaEntities) {
        if (!entity)
          continue;

        debugMsg = debugMsg + entity->getName() + " | ";
        ++idx;

        // print one-line per 30 entities, in case that it is too long to shown.
        if (idx % 30 == 0) {
          LOGW("%s", debugMsg.c_str());
          debugMsg.clear();
        }
      }
      LOGW("%s", debugMsg.c_str());

      // dump enities in 'sensorSet'
      debugMsg = "Entities in sensorSet: ";
      for (auto& [id, sensorPair] : sensorSet) {
        auto& [sen, inf] = sensorPair;
        debugMsg = debugMsg + std::to_string(id) + "/" + sen->getName() +
                   " -> " + inf->getName() + " | ";
      }
      LOGW("%s", debugMsg.c_str());
    }
  }

  std::unique_ptr<std::string, std::function<void(std::string*)>> debugMsg(
    new std::string, [](auto&& ptr) {
      LOGD_P("init", "%s created", ptr->c_str());
      delete ptr; });

  // 3. find all raw/camsv/mraw (engine) media entities (Camsys Pipeline Set) &
  //    stream media entities (Camsys Pipeline Set)
  auto addPipeStream = [&](const std::string engineType,
                       const int engineId,
                       auto&& mediaEntity) -> void {
    std::lock_guard<std::mutex> _l(pipeStreamsLock_);

    if (!mediaEntity) return;
    // TODO(rawpipe): create rawpipe after pipemgr share_frome_this
    const std::string entityName{mediaEntity->getName()};

    // create PipeStream and add engine to it
    auto pipeStream = std::make_shared<PipeStream>(
        engineType, engineId, shared_from_this(), debugMsg.get());
    pipeStream->addMediaEntity(pipeStream->toEngineEntityId(engineType),
                               std::move(mediaEntity));
    sparePipeStreams_.push_back(std::move(pipeStream));
  };

  auto addVideoNode = [&](const std::string engineName,
                          const int engineId,
                          const std::string streamName,
                          auto&& mediaEntity) -> void {
    std::lock_guard<std::mutex> _l(pipeStreamsLock_);

    if (!mediaEntity) return;
    // add media entity to the PipeStream instance belonging to the same
    // engine
    auto result =
        std::find_if(sparePipeStreams_.begin(), sparePipeStreams_.end(),
                     [&engineName](const auto& pipeStream) {
                        return pipeStream->belongs(engineName);
                     });
    if (result != sparePipeStreams_.end()) {
      DLOGD("[%s] stream media entity(%s) belongs to PipeStream(%s)",
            std::to_string(engineId).c_str(), streamName.c_str(),
            (*result)->getEngine()->getName());
      (*result)->addMediaEntity(
          (*result)->toStreamEntityId(engineName, streamName),
          std::move(mediaEntity));
    } else {
      LOGE(
          "[%s] cannot find suitable PipeStream for stream media "
          "entity(%s)",
          std::to_string(engineId).c_str(), streamName.c_str());
    }
  };

  // raw engine and it's video node
  int numVideoNode;
  int numEngine;
  std::unordered_map<std::string, std::vector<uint32_t>>::const_iterator itor;
  numEngine = deviceTopology_.rawEngines.size();

  for (int rawId = 0; rawId < numEngine; rawId++) {
    // engine
    std::string engineName = basicName.mdev_name + " " + basicName.raw_prefix +
                             "-" + std::to_string(rawId);
    addPipeStream(kDefs_.raw_prefix, rawId, mediaEntities[engineName]);
    std::string fullNodeName;

    // meta-input (single)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.tuning_source);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    if (numVideoNode) {
      fullNodeName = engineName + " " + basicName.tuning_source;
      addVideoNode(engineName, rawId, basicName.tuning_source,
                   mediaEntities[fullNodeName]);
    }

    // rawi (multiple)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.rawi_suffix);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.rawi_suffix + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, rawId, nodeName, mediaEntities[fullNodeName]);
    }

    // main-stream (single)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.raw_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    if (numVideoNode) {
      fullNodeName = engineName + " " + basicName.raw_sink;
      addVideoNode(engineName, rawId, basicName.raw_sink,
                   mediaEntities[fullNodeName]);
    }

    // pure-raw (single)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.pure_raw_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    if (numVideoNode) {
      fullNodeName = engineName + " " + basicName.pure_raw_sink;
      addVideoNode(engineName, rawId, basicName.pure_raw_sink,
                   mediaEntities[fullNodeName]);
    }

    // ipuo_sink (single)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.ipuo_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    if (numVideoNode) {
      fullNodeName = engineName + " " + basicName.ipuo_sink;
      addVideoNode(engineName, rawId, basicName.ipuo_sink,
                   mediaEntities[fullNodeName]);
    }

    // yuvo (multiple)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.yuvo_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.yuvo_sink + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, rawId, nodeName, mediaEntities[fullNodeName]);
    }

    // drzs4no (multiple)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.drzs4no_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.drzs4no_sink + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, rawId, nodeName, mediaEntities[fullNodeName]);
    }

    // drzb2no_sink (multiple)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.drzb2no_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.drzb2no_sink + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, rawId, nodeName, mediaEntities[fullNodeName]);
    }

    // rzh1n2to (multiple)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.rzh1n2to_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.rzh1n2to_sink + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, rawId, nodeName, mediaEntities[fullNodeName]);
    }

    // sv-imgo (multiple)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.sv_imgo_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.sv_imgo_sink + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, rawId, nodeName, mediaEntities[fullNodeName]);
    }

    // partial-meta (multiple)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.tuning_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.tuning_sink + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, rawId, nodeName, mediaEntities[fullNodeName]);
    }

    // ext-meta (multiple)
    itor = deviceTopology_.rawEngines[rawId].find(basicName.ext_sink);
    numVideoNode = (itor == deviceTopology_.rawEngines[rawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.ext_sink + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, rawId, nodeName, mediaEntities[fullNodeName]);
    }
  }

  // camsv engine and it's video node
  numEngine = deviceTopology_.camsvEngines.size();
  for (int camsvId = 0; camsvId < numEngine; camsvId++) {
    // engine
    std::string engineName = basicName.mdev_name + " " +
                             basicName.camsv_prefix +
                             "-" + std::to_string(camsvId);
    addPipeStream(kDefs_.camsv_prefix, camsvId, mediaEntities[engineName]);
    std::string fullNodeName;

    // main-stream (single)
    itor = deviceTopology_.camsvEngines[camsvId].find(basicName.camsv_sink);
    numVideoNode = (itor == deviceTopology_.camsvEngines[camsvId].end()) ?
                    0 : itor->second.size();
    if (numVideoNode) {
      fullNodeName = engineName + " " + basicName.camsv_sink;
      addVideoNode(engineName, camsvId, basicName.camsv_sink,
                   mediaEntities[fullNodeName]);
    }

    // ext-stream (single)
    itor = deviceTopology_.camsvEngines[camsvId].find(basicName.ext_camsv_sink);
    numVideoNode = (itor == deviceTopology_.camsvEngines[camsvId].end()) ?
                    0 : itor->second.size();
    if (numVideoNode) {
      fullNodeName = engineName + " " + basicName.ext_camsv_sink;
      addVideoNode(engineName, camsvId, basicName.ext_camsv_sink,
                   mediaEntities[fullNodeName]);
    }
  }

  // mraw engine and it's video node
  numEngine = deviceTopology_.mrawEngines.size();
  for (int mrawId = 0; mrawId < numEngine; mrawId++) {
    // engine
    std::string engineName = basicName.mdev_name + " " + basicName.mraw_prefix +
                             "-" + std::to_string(mrawId);
    addPipeStream(kDefs_.mraw_prefix, mrawId, mediaEntities[engineName]);

    std::string fullNodeName;

    // meta-input (single)
    itor =
      deviceTopology_.mrawEngines[mrawId].find(basicName.mraw_tuning_source);
    numVideoNode = (itor == deviceTopology_.mrawEngines[mrawId].end()) ?
                    0 : itor->second.size();
    if (numVideoNode) {
      fullNodeName = engineName + " " + basicName.mraw_tuning_source;
      addVideoNode(engineName, mrawId, basicName.mraw_tuning_source,
                   mediaEntities[fullNodeName]);
    }

    // partial-meta (multiple)
    itor = deviceTopology_.mrawEngines[mrawId].find(basicName.mraw_tuning_sink);
    numVideoNode = (itor == deviceTopology_.mrawEngines[mrawId].end()) ?
                    0 : itor->second.size();
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.mraw_tuning_sink + "-" +
                                   std::to_string(itor->second[i]);
      fullNodeName = engineName + " " + nodeName;
      addVideoNode(engineName, mrawId, nodeName, mediaEntities[fullNodeName]);
    }
  }

  debugMsg.reset();

  status = mtkV4l2Cam_->resetAllLinks(mediaIdx_);
  if (status != (int32_t)EPipeMgr::NO_ERROR)
    LOGE("resetAllLinks Error");

  setPipeMgr(shared_from_this());

  // create SensorPipe for later use
  for (auto & [sensorId, sensorToSeninf] : sensorSet)
    createSensorPipeLocked(sensorId, -1, &sensorToSeninf);

  // create SensorExternalIspPipe for later use
  if (external::IExternalIsp::isExternalIspSupported()) {
    for (auto & [ sensorId, sensorToSeninf ] : sensorSet) {
      createSensorExternalIspPipeLocked(sensorId, -1, &sensorToSeninf);
    }
  }

  // create RawPipe
  for (auto id = 0; id < deviceTopology_.rawEngines.size(); id++)
    createRawPipeLocked(id);

  // PDE: Query the PD_block_info from ALL PD sensor and calculate corresponded
  // PD max size. Then, find the MAX max_size of all sensor and record them in
  // pipemgr. If it is not PDE sensor, the 0 size is returned.
  {
    for (const auto& [sensorId, sensorToSeninf] : sensorSet) {
      uint32_t pdi_size = 0, pdo_size = 0;

      // need SensorPipes
      auto sensorPipe(getSensorPipe(sensorId, SENSOR_RAW_PIPELINE));
      if (sensorPipe->queryPDESize(pdi_size, pdo_size) ==
          NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        max_pdi_size_ = std::max(max_pdi_size_, pdi_size);
        max_pdo_size_ = std::max(max_pdo_size_, pdo_size);
      }
    }

    LOGD("max pdo size(%u) pdi size(%u)", max_pdo_size_, max_pdi_size_);
  }

  {  // preloaded sensor mode related information
    for (const auto& [sensorId, _] : sensorSet) {
      const auto mbusFormats = querySensorFormat(sensorId, SENSOR_RAW_PIPELINE);
      std::stringstream msg;
      int cnt = 0;
      for (const auto& mbus : mbusFormats) {
        uint32_t sensorScenario = (mbus >> 16) & 0xFF;
        auto sensorPipe(getSensorPipe(sensorId, SENSOR_RAW_PIPELINE));
        int32_t status;
        const auto param =
            sensorPipe->getSensorStaticInformation(sensorScenario, status);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("get sensor static information failed(%d)", status);
        }
        msg << std::hex << mbus << '/' << std::dec << sensorScenario << '/'
            << param.fps << '_' << param.vblank << '_' << param.hblank << '_'
            << param.pixelrate << '_' << param.cust_pixelrate << '_'
            << param.grab_w << '_' << param.grab_h << " | ";
        if (++cnt % 18 == 0) {  // print line per 18 items
          LOGD("[%u][mbus/mode/para][%zu]%s", sensorId, mbusFormats.size(),
               msg.str().c_str());
          msg.str("");
          msg.clear();
        }
      }
      LOGD("[%u][mbus/mode/para][%zu]%s", sensorId, mbusFormats.size(),
           msg.str().c_str());
    }
  }

  if constexpr (isMultiFdSupported) {
    // handshake with camsys for multi-fd supported video node
    auto pipeStream = find(EngineType::RAW);
    CAM_ULOGM_ASSERT(pipeStream, "Find no pipestream for RAW type");
    std::array<NodeId, 2> multifdSupportCandidate {NODE_ID_PURE_RAW,
                                                   NODE_ID_RAWI_2};
    for (const auto& nodeId : multifdSupportCandidate) {
      auto entity = pipeStream->getStream(nodeId);
      CAM_ULOGM_ASSERT(entity, "null entity for nodeId(%d)", nodeId);
      std::shared_ptr<V4L2VideoNode> videoDevice;
      entity->getDevice((std::shared_ptr<V4L2Device>&)videoDevice);
      CAM_ULOGM_ASSERT(videoDevice, "null videoDevice for nodeId(%d)", nodeId);
      int ret = videoDevice->QuerySupportedFdNums();
      CAM_ULOGM_ASSERT(ret >= 0,
                       "QuerySupportedFdNums failed for nodeId(%d)", nodeId);
      CAM_ULOGM_ASSERT(ret >= MAX_BUFFD_NUM,
                       "get max#%d planes < %d for nodeId(%d)",
                       ret, MAX_BUFFD_NUM, nodeId);
      multiFdSupportedNode_.push_back(nodeId);
      LOGD("get max#%d plane supported for nodeId(%d)", ret, nodeId);
    }
    if (multiFdSupportedNode_.size())
      allocateDummyBuffer();
    // verify dummy buffer
    CAM_ULOGM_ASSERT(dummyBuffer_, "allocate multi-fd dummyBuffer failed.");
    CAM_ULOGM_ASSERT(dummyBuffer_->getFD() > 0, "Unexpected dummyBuffer fd(%d)",
                     dummyBuffer_->getFD());
    CAM_ULOGM_ASSERT(dummyBuffer_->getBufStridesInBytes(0) <= 4096,
                     "Unexpected dummyBuffer size(%d)",
                     dummyBuffer_->getBufStridesInBytes(0));
  }
}

/**
 * Reset PipeMgr to initial state
 *
 */
void PipeMgr::reset() {
  LOGD("%s", __FUNCTION__);
  cleanInstance();
  init();
}

/**
 * release allocated resource
 *
 */
void PipeMgr::releaseResources() {
  CAM_TRACE_CALL();

  std::lock_guard<std::mutex> _l(lock_);
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  LOGD("%s", __FUNCTION__);

  if (mtkV4l2Cam_) {
    status = mtkV4l2Cam_->resetAllLinks(mediaIdx_);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      LOGE("resetAllLinks Error");

    status = mtkV4l2Cam_->closeMediaDevice(mediaIdx_);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      LOGE("closeMediaDevice Error");
    camsysDeploy_.reset();
    sensorPipes_.clear();
    rawPipes_.clear();
    sensorExternalIspPipes_.clear();

    {
      std::lock_guard<std::mutex> _l(pipeStreamsLock_);
      sparePipeStreams_.clear();
      boundPipeStreams_.clear();
    }

    // Make sure all kernel working buffer are released
    {
      std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);
      if (kernelWorkingBuffers_.size() > 0) {
        dumpKernelWorkingBuffersLocked();
        CAM_ULOGM_ASSERT(kernelWorkingBuffers_.size() == 0,
                         "Please free all kernel working buffer before"
                         "calling cleanInstance.");
      }
    }

    if (requestLicenseMgr_) {
      requestLicenseMgr_->dump();
      requestLicenseMgr_.reset();
    }

    mtkV4l2Cam_.reset();
  }
}

/**
 * De-initialize PipeMgr
 */
void PipeMgr::cleanInstance() {
  CAM_TRACE_CALL();

  std::lock_guard<std::mutex> _l(lock_);

  LOGD("%s", __FUNCTION__);

  if (mtkV4l2Cam_) {
    camsysDeploy_.reset();
    // initialize RequestLicenseMgr
    {
      requestLicenseMgr_->dump();
      requestLicenseMgr_.reset();
      setPipeMgr(shared_from_this());
    }

    // TODO(mIsCCDLaunched): initialize mIsCCDLaunched only if CCD unint API
    // is offered
    // mIsCCDLaunched = false;

    // reset PipeStream (all PipeStream are pushed into sparePipeStreams_)
    {
      std::lock_guard<std::mutex> _l(pipeStreamsLock_);

      // pipeStream
      for (auto& [sensorIdx, channel2PipeStream] : boundPipeStreams_) {
        for (auto& [channeIdx, pipeStream] : channel2PipeStream) {
          sparePipeStreams_.push_front(pipeStream);
          LOGE("All pipeStreams must be unbinded before calling of "
               "cleanInstance, find pipeStream binding with sensor(%d)",
               sensorIdx);
        }
      }

      // m2m pipeStream
      for (auto& [m2mIdx, pipeStream] : boundM2mPipeStreams_) {
        sparePipeStreams_.push_front(pipeStream);
        LOGE("All m2m pipeStreams must be unbinded before calling of "
             "cleanInstance, find pipeStream binding with m2mIdx(%d)",
             m2mIdx);
      }

      boundPipeStreams_.clear();
      boundM2mPipeStreams_.clear();
    }

    // reset SensorPipe
    // to do: reuse the code in destroySensorPipe()
    {
      for (auto& [sensorIdx, _] : sensorPipes_) {
        auto search = sensorPipes_.find(isp7::SensorId(sensorIdx));
        if (search == sensorPipes_.end()) {
          LOGW("do nothing since there is no SensorPipe with sensorId(%u)",
               sensorIdx);
          return;
        }

        // Because of the complexity of SensorPipe instance,
        // such as its internal threads, we adopt recreation
        // instead of resetting its data member one by one with
        // the risk of the cumbersome thread lifecycle control.
        auto& sensorPipe(search->second);
        DLOGD(
            "[old] sensorId(%d) sensor(0x%" PRIxPTR ") seninf(0x%" PRIxPTR ")",
            NSCam::toLiteral(sensorPipe->sensorId_),
            reinterpret_cast<intptr_t>(sensorPipe->getSensor().get()),
            reinterpret_cast<intptr_t>(sensorPipe->getSensorInterface().get()));

        sensorPipe.reset(new SensorPipe(std::move(*sensorPipe)));
        DLOGD(
            "[new] sensorId(%d) sensor(0x%" PRIxPTR ") seninf(0x%" PRIxPTR ")",
            NSCam::toLiteral(sensorPipe->sensorId_),
            reinterpret_cast<intptr_t>(sensorPipe->getSensor().get()),
            reinterpret_cast<intptr_t>(sensorPipe->getSensorInterface().get()));

        LOGD("remaining SensorPipe amount(%zu)", sensorPipes_.size());
      }
    }

    // reset RawPipe
    // to do: reuse the code in destroyRawPipe()
    {
      for (auto& [rawIdx, _] : rawPipes_) {
        auto search = rawPipes_.find(rawIdx);
        if (search == rawPipes_.end()) {
          LOGW("do nothing since there is no RawPipe with Id(%u)", rawIdx);
          return;
        }

        // Because of the complexity of RawPipe instance,
        // such as its internal threads, we adopt recreation
        // instead of resetting its data member one by one with
        // the risk of the cumbersome thread lifecycle control.
        auto& rawPipe(search->second);
        LOGV("[old] sensorId(%d)", rawPipe->getId());

        rawPipe.reset(new RawPipe(std::move(*rawPipe)));
        LOGV("[new] sensorId(%d)", rawPipe->getId());

        LOGD("remaining RawPipe amount(%zu)", rawPipes_.size());
      }
    }

    // Make sure all kernel working buffer are released
    {
      std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);
      if (kernelWorkingBuffers_.size() > 0) {
        dumpKernelWorkingBuffersLocked();
        CAM_ULOGM_ASSERT(kernelWorkingBuffers_.size() == 0,
                         "Please free all kernel working buffer before"
                         "calling cleanInstance.");
      }
    }

    int32_t status = mtkV4l2Cam_->resetAllLinks(mediaIdx_);
    if (status != (int32_t)EPipeMgr::NO_ERROR)
      LOGE("resetAllLinks Error");
  }

  return;
}

/**
 * Get currently supported concurrent stream amount
 */
uint32_t PipeMgr::getSupportStreamAmount() {
  return RAW_STREAM_NUM;
}

/**
 * Retrieve current camsys deployment
 *
 * @return current camsys deployment
 */
std::shared_ptr<ICamsysDeployment> PipeMgr::getCurrentDeployment() {
  std::lock_guard<std::mutex> _l(lock_);
  DLOGD("%s", __FUNCTION__);

  return camsysDeploy_;
}

/**
 * Retrieve camsys deployment builder
 *
 * @return camsys deployment builder
 */
std::shared_ptr<ICamsysDeploymentBuilder> PipeMgr::getDeploymentBuilder() {
  std::shared_ptr<PipeMgr> pipeMgr = shared_from_this();
  return std::static_pointer_cast<ICamsysDeploymentBuilder>(pipeMgr);
}

/**
 * Retrieve sensorpipe provider
 *
 * @return sensorpipe provider
 */
std::shared_ptr<ISensorPipeProvider> PipeMgr::getSensorPipeProvider() {
  std::shared_ptr<PipeMgr> pipeMgr = shared_from_this();
  return std::static_pointer_cast<ISensorPipeProvider>(pipeMgr);
}

/**
 * Retrieve rawpipe provider
 *
 * @return rawpipe provider
 */
std::shared_ptr<IRawPipeProvider> PipeMgr::getRawPipeProvider() {
  std::shared_ptr<PipeMgr> pipeMgr = shared_from_this();
  return std::static_pointer_cast<IRawPipeProvider>(pipeMgr);
}

/**
 * Retrieve capability consultant
 *
 * @return capability consultant provider
 */
std::shared_ptr<IPipeCapability> PipeMgr::getCapabilityConsultant() {
  std::shared_ptr<PipeMgr> pipeMgr = shared_from_this();
  return std::static_pointer_cast<IPipeCapability>(pipeMgr);
}

/**
 * get RAW PipeStream instances.
 * Each PipeStream instance is a proxy of a camsys RAW subdevice.
 *
 * @return spare PipeStream instances
 */
std::vector<std::shared_ptr<IPipeStream>> PipeMgr::getRAWPipeStreams() {
  // abandoned in ISP7SP
  LOGW("The API is abandoned in ISP7SP, unexpect invocation");
  return {};
}

/**
 * Query Current Sensor Frame Length Information
 *
 * @param[in] sensorId: the sensor to query for
 * @return a tuple of {stable frame length, current set frame length} in us
 * @return a tuple of {1 , 1} when failure occurs
 */
std::tuple<uint32_t, uint32_t> PipeMgr::getCurrentSensorFrameLengthInfo(
    uint32_t sensorId, uint32_t pipelineSchema) {
  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  CAM_ULOGM_ASSERT(sensorPipe.get(), "invalid sensor pipe, given sensorId(%zu) "
    "and pipelineSchema(%zu)", sensorId, pipelineSchema);
  const auto [stableFL, curFL] = sensorPipe->queryFrameLengthInfo();
  LOGD("sensorId(%zu) with pipelineSchema(%zu): stableFL(%zu) / currentFL(%zu)",
       sensorId, pipelineSchema, stableFL, curFL);
  return {stableFL, curFL};
}

EPipeMgr PipeMgr::allocateKernelWorkingBufferBySensor(const uint32_t sensorId,
                                                      const uint64_t size) {
  CAM_TRACE_CALL();

  // Check unexpected
  if (size == 0) {
    LOGW("Allocate kernel working buffer to sensorId(%u) with size 0, "
         "do nothing", sensorId);
    return EPipeMgr::NO_OPERATION;
  }

  {
    std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);
    if (kernelWorkingBuffers_.count(isp7::SensorId(sensorId))) {
      dumpKernelWorkingBuffersLocked();
      CAM_ULOGM_ASSERT(false,
        "SensorId(%u) reallocate kernel working buffer with size(%lu)",
         sensorId, size);
    }
  }

  // Allocate kernel working buffer
  static const std::string bufferName = "kernelBUF";
  uint64_t bufferUsage = mcam::eBUFFER_USAGE_SW_MASK |
                         mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
  mcam::IImageBufferAllocator::ImgParam imgParam(
    eImgFmt_BLOB, NSCam::MSize(size, 1), bufferUsage);
  std::shared_ptr<mcam::IImageBuffer> kernelWorkingBuffer =
    mcam::IImageBufferAllocator::alloc("PipeMgr", bufferName.c_str(),
                                                  imgParam, true);

  // Check allocated buffer
  if (!kernelWorkingBuffer) {
    LOGE("Allocate kernel working buffer to sensorId(%u) fail",
          sensorId);
    return EPipeMgr::ERROR;
  }
  if (!kernelWorkingBuffer->lockBuf("PipeMgr", bufferUsage)) {
    LOGE("Lock kernel working buffer for sensorId(%u) fail",
          sensorId);
    return EPipeMgr::ERROR;
  }

  // Push buffer into the pool
  {
    std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);
    kernelWorkingBuffers_.insert({isp7::SensorId(sensorId),
                                     {kernelWorkingBuffer, false}});
    LOGD("Allocate kernel working buffer to sensorId(%u) with size(%zu), "
         "ionhandlefd(%d), virtual address(0x%" PRIxPTR ")",
         sensorId,
         kernelWorkingBuffer->getBufStridesInBytes(0),
         kernelWorkingBuffer->getFD(),
         kernelWorkingBuffer->getBufVA(0));
  }

  return EPipeMgr::NO_ERROR;
}

/**
 * Allocate a new kernel working buffer and put it into the buffer pool.
 *
 * @param[in] size: size of buffer
 */
EPipeMgr PipeMgr::allocateKernelWorkingBuffer(const uint64_t size,
                                              int32_t& fd) {
  LOGW("This function should not be invoked in ISP7SP");
  return EPipeMgr::NO_ERROR;
}

EPipeMgr PipeMgr::freeKernelWorkingBufferBySensor(const uint32_t sensorId) {
  CAM_TRACE_CALL();

  EPipeMgr status = EPipeMgr::NO_ERROR;
  std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);
  if (kernelWorkingBuffers_.count(isp7::SensorId(sensorId))) {
    auto& [buf, isBinding] = kernelWorkingBuffers_.at(isp7::SensorId(sensorId));
    CAM_ULOGM_ASSERT(!isBinding,
                     "Try to free sensorId(%u)'s kernel working buffer "
                     "which is using", sensorId);
    LOGD("Free sensorId(%u)'s kernel working buffer: size(%zu) fd(%d) "
         "virtual address(0x%" PRIxPTR ")",
         sensorId,
         buf->getBufStridesInBytes(0),
         buf->getFD(),
         buf->getBufVA(0));

    // Free buffer
    if (!buf->unlockBuf("PipeMgr")) {
      LOGE("Unlock sensor(%u)'s kernel working buffer(%d) size(%zu) fail",
           sensorId, buf->getFD(),
           buf->getBufStridesInBytes(0));
      return EPipeMgr::ERROR;
    }

    // free buffer
    buf.reset();
    kernelWorkingBuffers_.erase(isp7::SensorId(sensorId));
    status =  EPipeMgr::NO_ERROR;
  } else {
    LOGW("There is no kernel working buffer for sensorId(%u), "
         "do nothing", sensorId);
    status = EPipeMgr::NO_OPERATION;
  }

  return status;
}

/**
 * Free a target kernel working buffer from buffer pool.
 *
 * @param[in] fd: fd of the target kernel working buffer
 */
EPipeMgr PipeMgr::freeKernelWorkingBuffer(const int32_t fd) {
  LOGW("This function should not be invoked in ISP7SP");
  return EPipeMgr::NO_ERROR;
}

/**
 * Dump the information of all kernel working buffer in buffer poll.
 */
void PipeMgr::dumpKernelWorkingBuffers() {
  std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);
  dumpKernelWorkingBuffersLocked();
}

void PipeMgr::dumpKernelWorkingBuffersLocked() {
  auto msg = std::stringstream{""};

  for (const auto& [sensorId, bufToState] : kernelWorkingBuffers_) {
    msg << "Sensor(" << sensorId << "):"
        << "{fd(" << bufToState.first->getFD() << ") "
        << "size(" << bufToState.first->getBufStridesInBytes(0) << ") "
        << "isBinding(" << bufToState.second << ")} ";
  }
  LOGD("%s", msg.str().c_str());
}

/**
 * Hint Camsys to acquire SLB in advance
 *
 */
EPipeMgr PipeMgr::allocateSLB() {
  std::shared_ptr<PipeStream> targetPipeStream = nullptr;
  std::scoped_lock _l(pipeStreamsLock_, lock_);
  // 0. pre-check
  const auto id = slbUsedId_.load();
  if (id >= 0) {
    LOGW("already has SLB allocated for raw-%d.", id);
    return EPipeMgr::NO_OPERATION;
  }

  // 1. find a RAW pipeStream from sparePipeStreams_
  for (auto it = sparePipeStreams_.begin(); it != sparePipeStreams_.end();) {
    // skip if the engine type is not RAW
    if ((*it)->getEngineType() != EngineType::RAW) {
      ++it;
      continue;
    }

    targetPipeStream = (*it);
    break;
  }

  if (!targetPipeStream) {
    LOGW("cannot find available RAW pipestream for SLB usage.");
    return EPipeMgr::NO_OPERATION;
  }

  // 2. setControl to raw-subdevice
  // Assumption: There is only one size for slb if it is not zero.
  //             Also, size stored in try-build stage should be the same as
  //             size used in configuration stage.
  struct mtk_cam_resource_v2 camsysResourceV2;
  if (!slbSuccessResult_) {
    // This implies no successful tryBuild w/SLB invoked before.
    LOGW("No existing successful setting to enable SLB.");
    return EPipeMgr::NO_OPERATION;
  }

  camsysResourceV2 = *slbSuccessResult_;
  struct v4l2_ext_control ext_ctrl {
    .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC,
    .size = sizeof(camsysResourceV2),
    .ptr = &camsysResourceV2
  };

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  status = setControl(targetPipeStream->getEngine(), &ext_ctrl, -1);

  printResourceV2("SLB", "allocateSLB",
                  targetPipeStream->getEngine()->getName(), -1,
                  SENSOR_SCENARIO_ID_ENUM::SENSOR_SCENARIO_ID_NONE,
                  SENSOR_SCENARIO_ID_ENUM::SENSOR_SCENARIO_ID_NONE,
                  camsysResourceV2);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGW("set RAW_RESOURCE_CALC(for SLB) failed with status(%d).", status);
    return EPipeMgr::ERROR;
  }

  targetPipeStream->setSlbSize(camsysResourceV2.raw_res.slb_size);
  slbUsedId_ = static_cast<int32_t>(targetPipeStream->getEngineId());
  return EPipeMgr::NO_ERROR;
}

/**
 * Hint Camsys to release SLB resource
 *
 */
EPipeMgr PipeMgr::freeSLB() {
  std::scoped_lock _l(pipeStreamsLock_, lock_);
  // 0. pre-check
  const auto id = slbUsedId_.load();
  if (id < 0) {
    LOGW("no SLB resource to free.");
    return EPipeMgr::NO_OPERATION;
  }

  // 1. find from sparePipeStreams_
  std::shared_ptr<PipeStream> targetPipeStream = nullptr;
  for (auto it = sparePipeStreams_.begin(); it != sparePipeStreams_.end();
       ++it) {
    // skip if the engine type is not RAW
    if ((*it)->getEngineType() != EngineType::RAW) {
      continue;
    }

    if ((*it)->getEngineId() == id) {
      targetPipeStream = (*it);
      break;
    }
  }

  if (!targetPipeStream) {
    dumpBoundPipeStreamsLocked();
    dumpSparePipeStreamsLocked();
    CAM_ULOGM_ASSERT(false, "Cannot find raw-%d's pipeStream(holding the SLB) "
        "from sparePipeStreams, please check previous flow first.", id);
    return EPipeMgr::NO_OPERATION;
  }

  // 2. setControl to raw-subdevice
  struct mtk_cam_resource_v2 camsysResourceV2;
  if (!slbSuccessResult_) {
    CAM_ULOGM_ASSERT(false, "No existing successful setting to free SLB. "
                            "Should never happen.");
    return EPipeMgr::NO_OPERATION;
  }

  camsysResourceV2 = *slbSuccessResult_;
  camsysResourceV2.raw_res.slb_size = 0;  // free slb
  struct v4l2_ext_control ext_ctrl {
    .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC,
    .size = sizeof(camsysResourceV2),
    .ptr = &camsysResourceV2
  };

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  status = setControl(targetPipeStream->getEngine(), &ext_ctrl, -1);

  printResourceV2("SLB", "freeSLB",
                  targetPipeStream->getEngine()->getName(), -1,
                  SENSOR_SCENARIO_ID_ENUM::SENSOR_SCENARIO_ID_NONE,
                  SENSOR_SCENARIO_ID_ENUM::SENSOR_SCENARIO_ID_NONE,
                  camsysResourceV2);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    CAM_ULOGM_ASSERT(false, "set RAW_RESOURCE_CALC(free SLB) failed with "
      "status(%d), please check setting and confirm with camsys.", status);
    return EPipeMgr::ERROR;
  }

  targetPipeStream->setSlbSize(0);
  slbUsedId_ = -1;
  return EPipeMgr::NO_ERROR;
}

/**
 * Query Pad Formats
 *
 * @param[in] pad: V4L2 subdev pad number
 * @param[in] Entity: Media Entity of the V4L2 subdev to query for
 * @param[out] formats: All supported pad formats
 * @return status code
 */
int32_t PipeMgr::queryPadFormats(unsigned int pad,
                                 SharedMediaEntity Entity,
                                 std::vector<uint32_t>& formats) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> videonode;
  struct media_entity_desc entity;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(entity);

  if (pad >= entity.pads) {
    LOGE("%s : Invalid pad: %u", __FUNCTION__, pad);
    return -1;
  }

  CAM_ULOGM_ASSERT(videonode, "Get videonode fail!");
  for (uint32_t& code : videonode->enumPadCodes(pad)) {
    LOGV("collect code:0x%x", code);
    formats.push_back(code);
  }

  if (formats.size() == 0) {
    LOGE("%s : pad %d, videonode->enumPadCodes failed", __FUNCTION__, pad);
    return -1;
  }
  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control setting to camsys driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] control: the control setting id and value
 * @param[in] isDefault: true to set control with default value by querying
 * @param[in] immediate: false for control by request, true for non-request
 * control
 */
int32_t PipeMgr::setControl(SharedMediaEntity subDevEntity,
                            SensorControl& control,
                            bool isDefault,
                            bool immediate,
                            bool verbose) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(),
    "setControl-%s-CID:%s-VAL:%" PRId64, subDevEntity->getName(),
    StringProvider::toString(CtrlId(control.id)).c_str(), control.value);

  std::shared_ptr<V4L2Subdevice> subDevice;
  int32_t status;
  int requestFd;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");

  if (UNLIKELY(verbose || DynamicLog::level() > 0))
    LOGD("%s(%s:0x%"  PRIx64 ") requestFd(%d)", subDevEntity->getName(),
         StringProvider::toString(CtrlId(control.id)).c_str(), control.value,
         immediate ? -1 : control.request_fd);

  // change control's value to subdevice's default value if isDefault is
  // set to true
  if (UNLIKELY(isDefault)) {
    // query the attributes of a control
    struct v4l2_queryctrl queryCtrl;
    queryCtrl.id = control.id;
    status = subDevice->QueryControl(&queryCtrl);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("%s : QueryControl :%d failed errno:%s", __FUNCTION__, queryCtrl.id,
           strerror(errno));
      return status;
    }

    control.value = queryCtrl.default_value;

    DLOGD("cid(%s) use default control value(%d)",
          StringProvider::toString(queryCtrl.id).c_str(),
          queryCtrl.default_value);
    LOGV("QueryControl Value range : %d to %d, Value step :%d",
         queryCtrl.minimum, queryCtrl.maximum, queryCtrl.step);
  }

  requestFd = immediate ? -1 :
              control.request_fd < 0 ? -1 :
              control.request_fd;

  if (control.id == V4L2_CID_EXPOSURE ||
      control.id == V4L2_CID_MTK_CAM_SYNC_ID ||
      control.id == V4L2_CID_MTK_CAM_FEATURE) {
    status =
        subDevice->SetControl(static_cast<int>(control.id),
                              static_cast<int64_t>(control.value), requestFd);
  } else {
    status =
        subDevice->SetControl(static_cast<int>(control.id),
                              static_cast<int32_t>(control.value), requestFd);
  }

  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("%s : SetControl :%d with value : %lld failed errno:%s", __FUNCTION__,
         control.id, control.value, strerror(errno));
    return status;
  }
  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control setting to camsys driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] ext_control: the extension control
 * @param[in] requestFd: >= 0 for control by request, -1 for non-request control
 */
int32_t PipeMgr::setControl(SharedMediaEntity subDevEntity,
                            struct v4l2_ext_control* ext_control,
                            int32_t requestFd) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);

  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
  int32_t status = subDevice->SetControl(ext_control, requestFd);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s failed(%s)",
      StringProvider::toString(CtrlId(ext_control->id)).c_str(),
      strerror(errno));
    return status;
  }

  DLOGD("%s(%s) requestFd(%d)",
        entityDesc.name,
        StringProvider::toString(CtrlId(ext_control->id)).c_str(),
        requestFd);

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control try-setting to driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] controlId: the control setting id
 * @param[in] controlValue: the control setting value
 */
int32_t PipeMgr::tryControl(SharedMediaEntity subDevEntity,
                            uint32_t controlId,
                            uint64_t& controlValue,
                            bool isDefault) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int32_t status;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");

  // change control's value to subdevice's default value if isDefault is
  // set to true
  if (isDefault) {
    // query the attributes of a control
    struct v4l2_queryctrl queryCtrl;
    queryCtrl.id = controlId;
    status = subDevice->QueryControl(&queryCtrl);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("%s : QueryControl :%d failed errno:%s", __FUNCTION__, queryCtrl.id,
           strerror(errno));
      return status;
    }

    controlValue = queryCtrl.default_value;

    DLOGD("cid(%s) use default control value(%d)",
          StringProvider::toString(queryCtrl.id).c_str(),
          queryCtrl.default_value);

    LOGV("QueryControl Value range : %d to %d, Value step :%d",
         queryCtrl.minimum, queryCtrl.maximum, queryCtrl.step);
  }

  status = subDevice->TryControl(static_cast<int>(controlId),
                                 reinterpret_cast<int64_t*>(&controlValue));
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : TryControl :0x%x with value : %d failed error:%s", __FUNCTION__,
         controlId, controlValue, strerror(errno));
    return status;
  }

  LOGD("%s(%s:%" PRId64 ")", entityDesc.name,
       StringProvider::toString(CtrlId(controlId)).c_str(), controlValue);

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control try-setting to driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] ext_control: the extension control
 */
int32_t PipeMgr::tryControl(SharedMediaEntity subDevEntity,
                            struct v4l2_ext_control* ext_control,
                            bool isDefault) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  struct v4l2_queryctrl queryCtrl;
  int32_t status;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");

  queryCtrl.id = ext_control->id;
  status = subDevice->QueryControl(&queryCtrl);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : QueryControl :%d failed", __FUNCTION__, queryCtrl.id);
    return status;
  }
  LOGV("QueryControl ID : 0x%x, default value: %d", queryCtrl.id,
       queryCtrl.default_value);
  LOGV("QueryControl Value range : %d to %d, Value step :%d", queryCtrl.minimum,
       queryCtrl.maximum, queryCtrl.step);

  status = subDevice->TryControl(ext_control);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : TryControl :%d failed error:%s", __FUNCTION__, ext_control->id,
         strerror(errno));
    return status;
  }

  DLOGD("%s(%s)",
       entityDesc.name,
       StringProvider::toString(CtrlId(ext_control->id)).c_str());

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control getting from camsys driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] control_id: the control setting id
 * @param[in] control_value: the control setting value
 */
int32_t PipeMgr::getControl(SharedMediaEntity subDevEntity,
                            uint32_t controlId,
                            uint64_t& controlValue) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int status;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);

  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
  status = subDevice->GetControl(controlId,
                                 reinterpret_cast<int64_t*>(&controlValue));
  if (status < 0) {
    LOGE("%s : GetControl :0x%x with value : %lu failed error:%s", __FUNCTION__,
         controlId, controlValue, strerror(errno));
    return status;
  }

  LOGD("%s(%s:%lu)", entityDesc.name,
       StringProvider::toString(CtrlId(controlId)).c_str(), controlValue);

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control getting from camsys driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] ext_control: extension control
 */
int32_t PipeMgr::getControl(SharedMediaEntity subDevEntity,
                            struct v4l2_ext_control* ext_control) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int32_t status;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);

  CAM_ULOGM_ASSERT(subDevice, "Get subdevice fail!");
  status = subDevice->GetControl(ext_control);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : GetControl :%d failed error:%s", __FUNCTION__, ext_control->id,
         strerror(errno));
    return status;
  }

  LOGD("%s(%s:%d)", entityDesc.name,
       StringProvider::toString(CtrlId(ext_control->id)).c_str(),
       ext_control->value);

  return 0;
}

int32_t PipeMgr::getFrameIntervals(
    SharedMediaEntity Entity,
    struct v4l2_subdev_frame_interval& frameInterval) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subdevice;
  struct media_entity_desc Entity_desc;
  int status;
  string entityName;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subdevice);
  Entity->getEntityDesc(Entity_desc);

  entityName = Entity_desc.name;
  entityName = entityName + " :subdevice->GetFrameInterval";
  CAM_ULOGM_ASSERT(subdevice, "Get subdevice fail!");
  status = subdevice->GetFrameInterval(frameInterval);
  entityName = entityName + " pad " +
               std::to_string(frameInterval.pad) + " frameinterval " +
               std::to_string(frameInterval.interval.numerator) + "/" +
               std::to_string(frameInterval.interval.denominator);

  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("==%s(%d) failed==", __FUNCTION__, status);
    return status;
  }
  DLOGD("==%s==", entityName.c_str());

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Configure sensor seamless scenarios
 *
 * The scenarios that could be seamlessly switched between each other will
 * be described in SensorInfo.
 *
 * It is required to notify sensor all the scenarios that could be used to
 * switch in later operation during streaming.
 *
 * e.g. sensor mode [1] and support list [0, 3, 4, 5]
 * means it will be switched later in any transition of 1->3, 1->4, 1->0 or 1->5
 *
 * And the operation shall be done before sensor mode (mbus format) is set.
 *
 * @param[in] Entity: sensor subdevice shared media entity
 * @param[in] scenarios: the seamless switch scenarios a user expects to use
 * @return status code
 */
int32_t PipeMgr::setSensorSeamlessScenarios(SharedMediaEntity const& Entity,
                                            std::vector<uint32_t> scenarios) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2Subdevice> subdevice;
  struct media_entity_desc Entity_desc;
  string entityName;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subdevice);
  Entity->getEntityDesc(Entity_desc);
  entityName = Entity_desc.name;
  if (scenarios.size() == 0) {
    LOGW("no sensor(%s) support list", entityName.c_str());
    return status;
  }

  entityName = entityName + " :subdevice->setSensorSeamlessScenarios( ";
  if (!scenarios.empty()) {
    for (const auto& item : scenarios)
      entityName.append(std::to_string(item)).append(" ");
    entityName.append(")");
  }

  LOGD("==%s==", entityName.c_str());
  struct mtk_seamless_target_scenarios sts;
  sts.count = scenarios.size();
  sts.target_scenario_ids = scenarios.data();
  struct v4l2_ext_control ext_ctrl {};
  ext_ctrl.id = V4L2_CID_SEAMLESS_SCENARIOS;
  ext_ctrl.size = sizeof(sts);
  ext_ctrl.ptr = reinterpret_cast<void*>(&sts);
  CAM_ULOGM_ASSERT(subdevice, "Get subdevice fail!");
  status = subdevice->SetControl(&ext_ctrl, -1);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("setControl(%s) failed(%s)",
         StringProvider::toString(ext_ctrl.id).c_str(), strerror(errno));
    return status;
  }

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

EPipeMgr PipeMgr::setRawPath(SharedMediaEntity entity,
                             MainStreamPathControl pathControl,
                             int32_t requestFd) {
  SensorControl control{
      .id = V4L2_CID_MTK_CAM_RAW_PATH_SELECT,
      .value = NSCam::toLiteral(pathControl),
      .request_fd = requestFd,
  };

  EPipeMgr status = EPipeMgr(setControl(entity, control, false, true, false));
  if (status != EPipeMgr::NO_ERROR)
    LOGE("raw path select config error(%llu)", control.value);

  return status;
}

/**
 * Setup a subdevice format (v4l2_subdev_format)
 *
 * @param[in] subDevEntity: subdevice entity
 * @param[in] format: the format to configure
 * @return status code
 */
int32_t PipeMgr::setFormat(SharedMediaEntity subDevEntity,
                           struct v4l2_subdev_format& format,
                           std::string* debugMsg) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int32_t status;
  std::string entityName;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);

  entityName = entityDesc.name;
  entityName = entityName + ": ";

  std::stringstream __debugMsg;
  if (debugMsg)
    __debugMsg << "| [" << __FUNCTION__ << "] ";
  __debugMsg << entityName.c_str();
  __debugMsg << "(" << format.format.width << "x" << format.format.height <<
  ", 0x" << std::setfill('0') << std::setw(8) << std::hex <<
  format.format.code << ") pad(" << format.pad << ") which(" <<
  format.which << ") ";

  if (debugMsg)
    debugMsg->append(__debugMsg.str());
  else
    LOGD("%s", __debugMsg.str().c_str());

  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
  {
    NSCam::Utils::ULog::ULogTimeBombHandle generalTb = nullptr;
    if (enableTimeBomb)
      generalTb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
          NSCam::Utils::ULog::MOD_PIPEMGR_BASIC,
          "PIPEMGR", 50, 3000, 80000,
          "%s ioctl VIDIOC_SUBDEV_S_FMT timeout pid:%d tid:%d",
           entityName.c_str(),
           static_cast<int32_t>(getpid()), static_cast<int32_t>(gettid()));
    status = subDevice->SetFormat(format);
  }
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("set format failed(%s)", strerror(errno));
    return status;
  }

  return status;
}

/**
 * Query a video device capability (v4l2_capability)
 *
 * @param[in] videoDevEntity: the video device (media entity) to query from
 * @return status code
 */
int32_t PipeMgr::queryCapability(SharedMediaEntity videoDevEntity) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  struct v4l2_capability cap;
  std::string entityName;

  LOGV("%s", __FUNCTION__);

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->QueryCap";

  LOGV("==%s==", entityName.c_str());
  ::memset(&cap, 0, sizeof(cap));

  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");
  status = videoNode->QueryCap(&cap);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("QueryCap Error");
    return status;
  }
  LOGV("cap.device_caps : 0x%08x", cap.device_caps);
  LOGV("cap.capabilities : 0x%08x", cap.capabilities);

  return status;
}

/**
 * Enumerate frame size of a video device
 *
 * @param[in] frameSize: container to store query frame size result
 * @return status code
 */
int32_t PipeMgr::enumFrameSize(SharedMediaEntity videoDevEntity,
                               struct v4l2_frmsizeenum& frameSize) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;

  LOGV("%s", __FUNCTION__);

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->EnumFrameSizes";
  LOGD("==%s==", entityName.c_str());

  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");
  status = videoNode->EnumFrameSizes(&frameSize);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("EnumFrameSizes Error");
  }

  return status;
}

/**
 * Get format of a video device (V4L2Format)
 *
 * @param[in] videoDevEntity: the video device (media entity) to setup
 * @return status code
 */
int32_t PipeMgr::getFormat(SharedMediaEntity videoDevEntity, V4L2Format& fmt) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  LOGV("%s :videoNode->GetFormat", videoDevEntity->getName());
  status = videoNode->GetFormat(&fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("GetFormat Error");
    return status;
  }

  return status;
}

/**
 * Setup format of a video device (V4L2Format)
 *
 * @param[in] videoDevEntity: the video device (media entity) to setup
 * @return status code
 */
int32_t PipeMgr::setFormat(SharedMediaEntity videoDevEntity,
                           V4L2Format& v4l2_fmt) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->TryFormat";
  LOGV("%s(%s)", entityName.c_str(), v4l2_fmt.Msg().c_str());
  status = videoNode->TryFormat(&v4l2_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("TryFormat Error");
    return status;
  }
  std::string formatForSet = v4l2_fmt.Msg();

  status = videoNode->SetFormat(v4l2_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("SetFormat Error");
    return status;
  }

  V4L2Format v4l2_tmp_fmt;
  status = videoNode->GetFormat(&v4l2_tmp_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("GetFormat Error");
    return status;
  }

  enum v4l2_buf_type buffer_type = videoNode->GetBufferType();
  if (!v4l2_type_is_meta(buffer_type)) {
    LOGD("%s %s => %s)", entityDesc.name, v4l2_tmp_fmt.Msg().c_str(),
                         formatForSet.c_str());
  } else {
    LOGD("size %d, fourcc: %s, field: %d",
         v4l2_tmp_fmt.SizeImage(0),
         FormatToString(v4l2_tmp_fmt.PixelFormat()).c_str(),
         v4l2_tmp_fmt.Field());
  }

  return status;
}

/**
 * Try format of a video device (V4L2Format)
 *
 * @param[in] videoDevEntity: the video device (media entity) to setup
 * @return status code
 */
int32_t PipeMgr::tryFormat(SharedMediaEntity videoDevEntity,
                           V4L2Format& v4l2_fmt) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");

  entityName = entityDesc.name;
  entityName = entityName + " (";
  entityName = entityName + v4l2_fmt.Msg();
  status = videoNode->TryFormat(&v4l2_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("TryFormat Error");
    return status;
  }

  enum v4l2_buf_type buffer_type = videoNode->GetBufferType();
  if (!v4l2_type_is_meta(buffer_type)) {
    LOGD("%s => %s)", entityName.c_str(), v4l2_fmt.Msg().c_str());
  } else {
    LOGD("size %d, fourcc: %s, field: %d", v4l2_fmt.SizeImage(0),
         FormatToString(v4l2_fmt.PixelFormat()).c_str(), v4l2_fmt.Field());
  }

  return status;
}

/**
 * Setup crop area of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to setup
 * @return status code
 */
int32_t PipeMgr::setCrop(SharedMediaEntity videoDevEntity,
                         struct v4l2_selection& crop) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);

  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");
  status = videoNode->SetSelection(crop);
  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("SetCrop(%s x/y/w/h: %d/%d/%d/%d) Error:%d", videoDevEntity->getName(),
         crop.r.left, crop.r.top, crop.r.width, crop.r.height, status);
  }

  return status;
}
/**
 * Setup buffer of a video device
 *
 * @param[in] videoNode: the video device to setup buffer
 * @param[in] memoryType: buffer memory type, currently support MMAP only
 * @param[in] pool: buffer pool to store all the buffer being setup
 * @return status code
 */
int32_t PipeMgr::setupBuffer(V4L2VideoNode& videoNode,
                             const struct media_entity_desc& entityDesc,
                             enum v4l2_memory memoryType,
                             V4L2BufferPool& pool) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct v4l2_fmtdesc fmtdesc;
  std::string entityName;
  uint8_t bufNum;

  {
    std::lock_guard<std::mutex> _l(pool.streamInfoLock);
    if (pool.streamInfo) {
      bufNum = pool.streamInfo->pool.bufNum;
      LOGD("%s bufNum(%u)",
        StringProvider::toString(*pool.streamInfo).c_str(), bufNum);
    } else {
      bufNum = DEFAULT_BUF_NUM;
      LOGD("bufNum(%u)", bufNum);
    }
  }

  // do nothing if memory type is neither memory mapping nor
  // DMA shared buffer I/O
  if (memoryType != V4L2_MEMORY_MMAP && memoryType != V4L2_MEMORY_DMABUF)
    return -1;

  entityName = entityDesc.name;
  entityName = entityName + " :RequestBuffers";
  LOGD("==%s==", entityName.c_str());

  {
    CAM_TRACE_NAME(entityName.c_str());
    int numbuf = videoNode.RequestBuffers(bufNum, memoryType);
    if (numbuf < bufNum) {
      LOGW("%s  got less buffers than requested! %d < %d", entityDesc.name,
           numbuf, bufNum);
      return -ENOMEM;
    }
  }

  // reset buffer pool
  pool.clear();

  for (int bufindex = 0; bufindex < bufNum; bufindex++) {
    entityName = entityDesc.name;
    entityName = entityName + " :QueryBuffer";
    LOGV("==%s==", entityName.c_str());
    CAM_TRACE_NAME(entityName.c_str());
    V4L2Buffer buf;
    status = videoNode.QueryBuffer(bufindex, memoryType, &buf);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("QueryBuffer Error");
      return status;
    }

    {
      std::lock_guard<std::mutex> _l(pool.bufPoolLock);
      pool.bufPool.push_back(buf);
    }

    if (memoryType == V4L2_MEMORY_MMAP) {
      entityName = entityDesc.name;
      entityName = entityName + " :MapMemory";
      LOGD("==%s==", entityName.c_str());
      std::lock_guard<std::mutex> _l(pool.streamInfoLock);
      status =
          videoNode.MapMemory(bufindex, PROT_READ | PROT_WRITE, MAP_SHARED,
                               &pool.streamInfo->pool.mappedBufPool);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGE("MapMemory Error");
        return status;
      }

      LOGD("Map index %d, VA %p, length %d", bufindex,
           pool.streamInfo->pool.mappedBufPool[bufindex], buf.Length(0));
    }
  }

  return status;
}

/**
 * Un-map a list of buffers of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to un-map buffer
 * @param[in] mappedBuf: the mapped buffer list
 * @return statuc code
 */
int32_t PipeMgr::unmapBuffer(SharedMediaEntity videoDevEntity,
                             std::vector<void*> mappedBuf) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");
  std::string devName = videoNode->Name();

  LOGD("%s", __FUNCTION__);
  LOGD("videoNode name %s", devName.c_str());

  for (int bufindex = 0; bufindex < mappedBuf.size(); bufindex++) {
    LOGD("==== %s UnapMemory", devName.c_str());
    LOGD("Unmap index %d, VA %p", bufindex, mappedBuf[bufindex]);
    status = videoNode->UnmapMemory(bufindex, mappedBuf);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      LOGE("UnapMemory Error");
  }

  LOGD("VideoNodeUnmapMem end");
  return status;
}

/**
 * Release buffers of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to release buffers
 * @param[in] memoryType: buffer memory type
 * @return statuc code
 */
int32_t PipeMgr::releaseBuffer(V4L2VideoNode& videoNode,
                               const struct media_entity_desc& entityDesc,
                               enum v4l2_memory memoryType) {
  int32_t status = videoNode.RequestBuffers(0, memoryType);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
    LOGE("node(%s) releaseBuffer failed", entityDesc.name);

  return status;
}

/**
 * Batch time switch for slow motion
 *
 */
bool PipeMgr::isBatchTimeEnable() {
  int32_t enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgr.batchtime", 1);

  return enable > 0 ? true : false;
}

/**
 * Buffer dump folder check
 *
 */
#define SAVE_PATH "/data/vendor/raw/"
bool PipeMgr::isDumpFolderExist() {
  struct stat st = {0};
  if (stat(SAVE_PATH, &st) == -1)
    return false;

  return true;
}

/**
 * Dump switch for AF calibration
 *
 */
bool PipeMgr::isAfDumpEnable() {
  int32_t enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.afdump", 0);

  return enable > 0 ? true : false;
}

bool PipeMgr::saveBufToFile(char const* const fname,
                            uint8_t* const buf,
                            uint32_t const size) {
  int nw, cnt = 0;
  uint32_t written = 0;
  int ret = true;

  LOGD("(name, buf, size) = (%s, %d)", fname, size);
  // LOG_INF("opening file [%s]", fname);
  int openFd = ::open(fname, O_RDWR | O_CREAT, 0660);
  if (openFd < 0) {
    LOGE("failed to create file [%s]", fname);
    return false;
  }
  FileDescriptor fd(openFd);

  // LOG_INF("writing %d bytes to file [%s]", size, fname);
  while (written < size) {
    nw = ::write(fd.get(), buf + written, size - written);
    if (nw < 0) {
      LOGE("failed to write to file [%s]", fname);
      ret = false;
      break;
    }
    written += nw;
    cnt++;
  }

  ::fsync(fd.get());

  return ret;
}

void PipeMgr::dump() const {
    if (requestLicenseMgr_)
      requestLicenseMgr_->dump();
}

void PipeMgr::dumpBuffer(std::string const& entityName,
                         std::shared_ptr<V4L2VideoNode> const& videoNode,
                         std::vector<void*> const& mapBuf,
                         int outBufIndex,
                         int reqFd) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::string name;
  V4L2Format v4l2_fmt;

  status = videoNode->GetFormat(&v4l2_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("GetFormat(dump buffer) Error");
    return;
  }
  // dump file
  name = entityName.substr(8, std::string::npos);
  std::replace(name.begin(), name.end(), '-', '_');
  LOGD("==%s== :dump file, idx:%d", entityName.c_str(), outBufIndex);
  char filename[256];
  static int tmpFileCounter = 0;
  if (outBufIndex >= 0 && !name.empty()) {
    struct stat st = {0};
    char* vaddr = reinterpret_cast<char*>(mapBuf[outBufIndex]);
    LOGD("map va %p value %d %d", mapBuf[outBufIndex], vaddr[0], vaddr[1]);

    enum v4l2_buf_type buffer_type = videoNode->GetBufferType();

    if (!mIsDumpFolderExist) {
      int ret = mkdir(SAVE_PATH, 0770);

      if (ret != 0 && errno != EEXIST) {
        LOGD("creating path fail errno: %d", errno);
        return;
      }
      LOGD("creating path: %s, ret:%d, errno:%d", SAVE_PATH, ret, errno);
    }

    const uint32_t fourcc = v4l2_fmt.PixelFormat();
    if (!v4l2_type_is_meta(buffer_type)) {
      if (snprintf(filename, sizeof(filename),
               SAVE_PATH "p1_%s_%d_%d_%d_%dx%d_%d_4cc_" \
               V4L2_FOURCC_SPECIFIERS ".raw", name.c_str(),
               tmpFileCounter, outBufIndex, reqFd,
               v4l2_fmt.Width(), v4l2_fmt.Height(),
               v4l2_fmt.BytesPerLine(0), V4L2_FOURCC_ARGS(fourcc)) < 0)
        LOGE("snprintf return negative value");
    } else {
      if (snprintf(filename, sizeof(filename),
               SAVE_PATH "p1_%s_%d_%d_%d_%d.raw",
               name.c_str(), tmpFileCounter, outBufIndex, reqFd,
               v4l2_fmt.SizeImage(0)) < 0)
        LOGE("snprintf return negative value");
    }

    LOGD("Camsys %s: %d saveBufToFile to %s", name.c_str(), outBufIndex,
         filename);
    if (saveBufToFile(filename,
                      reinterpret_cast<unsigned char*>(mapBuf[outBufIndex]),
                      v4l2_fmt.SizeImage(0) * v4l2_fmt.NumPlane()) == false) {
      LOGE("P1 %s: fail saveBufToFile", name.c_str());
    }
  }
  tmpFileCounter++;
}

void PipeMgr::dumpBoundPipeStreams() const {
  {
    std::lock_guard<std::mutex> _l(pipeStreamsLock_);
    dumpBoundPipeStreamsLocked();
  }
}

void PipeMgr::dumpBoundPipeStreamsLocked() const {
  std::string str;
  for (const auto& [s, pipeStreams] : boundPipeStreams_)
    for (const auto& [ch, ps] : pipeStreams)
      str = str + std::to_string(s) + ":" + std::to_string(ch) + ":"
          + ps->getEngine()->getName() + ' ';

  for (const auto& [id, ps] : boundM2mPipeStreams_)
    str = str + "M2M:" + std::to_string(id) + ":"
        + ps->getEngine()->getName() + ' ';

  LOGW_IF(!str.empty(), "%s", str.c_str());
}

void PipeMgr::dumpSparePipeStreams() const {
  {
    std::lock_guard<std::mutex> _l(pipeStreamsLock_);
    dumpSparePipeStreamsLocked();
  }
}

void PipeMgr::dumpSparePipeStreamsLocked() const {
  std::string str;
  for (const auto& ps : sparePipeStreams_)
      str = str + ps->getEngine()->getName() + '/';
  LOGW_IF(!str.empty(), "%s", str.c_str());
}

void PipeMgr::printResourceV2(const string& prefix, const string& type,
    const char* name, const int32_t sensorId, uint32_t sensorScenario,
    uint32_t worstSensorScenario, const struct mtk_cam_resource_v2& resource,
    const int32_t requestFd) {
  const auto& sensorResource(resource.sensor_res);
  const struct mtk_cam_resource_raw_v2& rawResource(resource.raw_res);

  LOGD_P(prefix.c_str(),
    "[%s] %s sensorId(%d) camsysResourceV2 scenario(%u) worstScenario(%u) "
    "grabWindow(%ux%u, 0x%x) "
    "interval(%u/%u) hblank(%u) vblank(%u) pixelRate(%llu) "
    "fromCustPixelRate(%s) driverBufferedPixelRate(%llu) pattern(%s) %s "
    "raws(0x%x) rawsMust(0x%x) bin(%u) rawPixelMode(%u) camsvPixelMode(%u) "
    "hwMode(%u) freq(%u) img_wbuf_size(%u) img_wbuf_num(%u) slb_size(%u) "
    "requestFd(%d)",
    type.c_str(), name, sensorId,
    sensorScenario, worstSensorScenario,
    sensorResource.width, sensorResource.height, sensorResource.code,
    sensorResource.interval.numerator, sensorResource.interval.denominator,
    sensorResource.hblank, sensorResource.vblank, sensorResource.pixel_rate,
    sensorResource.no_bufferd_prate_calc == 1 ? "true" : "false",
    sensorResource.driver_buffered_pixel_rate,
    StringProvider::toString(
      mtk_cam_data_pattern(sensorResource.pattern)).c_str(),
    StringProvider::toString(rawResource.scen).c_str(),
    rawResource.raws, rawResource.raws_must,
    rawResource.bin, rawResource.raw_pixel_mode, rawResource.camsv_pixel_mode,
    rawResource.hw_mode, rawResource.freq, rawResource.img_wbuf_size,
    rawResource.img_wbuf_num, rawResource.slb_size, requestFd);
}

/**
 * Subscribe event from a video device
 *
 * @param[in] subDevice: the subdevice to subscribe event
 * @param[in] event: the event to subscribe
 * @return status code
 */
int32_t PipeMgr::subscribeEvent(
  V4L2Device& subDevice,
  const struct media_entity_desc& entityDesc,
  int event) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  status = subDevice.SubscribeEvent(event);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s failed event(0x%x) err(%d)", entityDesc.name, event, status);
    return status;
  }

  LOGD("%s success event(0x%x)", entityDesc.name, event);

  return status;
}

/**
 * Un-subscribe a video device event
 *
 * @param[in] subDevice: the subdevice to un-subscribe event from
 * @param[in] event: the event to un-subscribe
 * @return status code
 */
int32_t PipeMgr::unsubscribeEvent(
  V4L2Device& subDevice,
  const struct media_entity_desc& entityDesc,
  int event) {
  int32_t status = subDevice.UnsubscribeEvent(event);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s failed event(0x%x) err(%d)", entityDesc.name, event, status);
    return status;
  }

  LOGD("%s success event(0x%x)", entityDesc.name, event);

  return 0;
}

/**
 * Un-subscribe all events by sensor pipe
 *
 * @param[in] sensorId: sensor id of the pipe
 * @return status code
 */
int32_t PipeMgr::unsubscribeAllEvents(PipeStream& pipeStream) {
  // unsubscribe event
  auto engine = pipeStream.getEngine();

  std::shared_ptr<V4L2Device> subDevice;
  struct media_entity_desc entityDesc;
  engine->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  engine->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(engine, "get engine(%s) failed", engine->getName());

  return unsubscribeEvent(*subDevice, entityDesc, V4L2_EVENT_ALL);
}

/**
 * Start streaming of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to start streaming
 * @return status code
 */
int32_t PipeMgr::streamOn(
  V4L2VideoNode& videoNode, const struct media_entity_desc& entityDesc) {
  CAM_TRACE_NAME((std::string(entityDesc.name) + ".streamOn").c_str());

  LOGV("videoNode(%s) name(%s)", videoNode.Name().c_str(), entityDesc.name);

  int32_t status = videoNode.Start();
  CAM_ULOGM_ASSERT(
    LIKELY(status == NSCam::toLiteral(EPipeMgr::NO_ERROR)),
    "stream on %s failed", entityDesc.name);

  return status;
}

/**
 * Stop streaming of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to stop streaming
 * @return status code
 */
int32_t PipeMgr::streamOff(
  V4L2VideoNode& videoNode, const struct media_entity_desc& entityDesc) {
  CAM_TRACE_NAME((std::string(entityDesc.name) + ".streamOff").c_str());

  DLOGD("%s +", entityDesc.name);

  int32_t status = videoNode.Stop();
  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("stream off videoNode(%s) failed", entityDesc.name);
  }

  DLOGD("%s -", entityDesc.name);

  return status;
}

/**
 * bind a PipeStream instance to a m2m pipeline by m2m id.
 * if a bound PipeStream exists, return it directly.
 * Otherwise empty shared_ptr is returned.
 *
 * @param[in] m2mId: the m2m pipeline Id of a RawPipe
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::bind(int32_t m2mId,
                                          EngineType engineType) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);
  return bindLocked(m2mId, engineType);
}

std::shared_ptr<PipeStream> PipeMgr::bindLocked(int32_t m2mId,
                                                EngineType engineType) {
  // return the bound PipeStream directly
  auto search = boundM2mPipeStreams_.find(m2mId);
  if (search != boundM2mPipeStreams_.end()) {
    return search->second;
  }

  // return error if there is no spare PipeStream
  if (sparePipeStreams_.empty()) {
    LOGE("there is no spare PipeStream to be paired and activated.");
    return nullptr;
  }

  // bind spare PipeStream to the corresponding SensorPipe
  std::shared_ptr<PipeStream> pipeStream;
  for (auto it = sparePipeStreams_.begin(); it != sparePipeStreams_.end();) {
    // skip if the engine type is not expected
    if ((*it)->getEngineType() != engineType) {
      ++it;
      continue;
    }

    // found PipeStream matching engineType
    pipeStream = *it;
    sparePipeStreams_.erase(it);
    break;
  }

  // return error if there is no PipeStream matching engineType
  if (!pipeStream) {
    LOGE("there is no PipeStream matching engineType(%s)",
         StringProvider::toString(engineType).c_str());
    return nullptr;
  }

  boundM2mPipeStreams_[m2mId] = pipeStream;

  pipeStream->createBufferPool();

  LOGD(
      "PipeStream engine(%s) -> RawPipe(%d)",
      pipeStream->getEngine()->getName(), m2mId);

  return pipeStream;
}

/**
 * bind a PipeStream instance to a sensor by sensorId.
 * if a bound PipeStream exists, return it directly.
 * Otherwise empty shared_ptr is returned.
 *
 * @param[in] sensorId: the sensor Id of a sensorPipe
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::bind(isp7::SensorId sensorId,
                                          uint32_t pipelineSchema,
                                          ChannelId channelId,
                                          EngineType engineType,
                                          const uint64_t kfBufferSize,
                                          const uint32_t slbSize,
                                          int32_t requestFd) {
  CAM_TRACE_NAME("PipeMgr.bind");

  std::lock_guard<std::mutex> _l(pipeStreamsLock_);
  return bindLocked(sensorId, pipelineSchema, channelId, engineType,
                    kfBufferSize, slbSize, requestFd);
}

std::shared_ptr<PipeStream> PipeMgr::bindLocked(isp7::SensorId sensorId,
                                                uint32_t pipelineSchema,
                                                ChannelId channelId,
                                                EngineType engineType,
                                                const uint64_t kfBufferSize,
                                                const uint32_t slbSize,
                                                int32_t requestFd) {
  // return the bound PipeStream directly
  {
    auto pipeStreams = boundPipeStreams_.find(sensorId);
    if (pipeStreams != boundPipeStreams_.end()) {
      auto search = pipeStreams->second.find(channelId);
      if (search != pipeStreams->second.end())
        return search->second;
    }
  }

  // return error if there is no spare PipeStream
  if (sparePipeStreams_.empty()) {
    LOGE("there is no spare PipeStream to be paired and activated.");
    return nullptr;
  }

  // bind spare PipeStream to the corresponding SensorPipe
  std::vector<std::shared_ptr<PipeStream>> pipeStreams;
  // pd channel and flicker data belongs to meta channel
  const bool isMetaDataChannel =
    (channelId >= CHANNEL_ID_PDAF_START && channelId < CHANNEL_ID_PDAF_END) ||
    (channelId == CHANNEL_ID_FLICKER);
  for (auto it = sparePipeStreams_.begin(); it != sparePipeStreams_.end();) {
    // skip if the engine type is not expected
    if ((*it)->getEngineType() != engineType) {
      ++it;
      continue;
    }

    // meta data could merely use non-reserved camsv engines
    if (isMetaDataChannel  && (*it)->getEngineType() == CAMSV &&
        (*it)->getEngineId() < std::stoi(kDefs_.kUserspaceCAMSVStartingID)) {
      ++it;
      continue;
    }

    // found PipeStream(s) matching engineType
    pipeStreams.push_back(*it);
    it = sparePipeStreams_.erase(it);
  }

  // return error if there is no PipeStream matching engineType
  if (pipeStreams.empty()) {
    LOGE("there is no PipeStream matching engineType(%s)",
         StringProvider::toString(engineType).c_str());
    return nullptr;
  }

  std::shared_ptr<PipeStream> pipeStream = nullptr;
  // if SLB exists, we choose the corresponding pipeStream with correct size
  if (slbUsedId_.load() >= 0 && engineType == EngineType::RAW) {
    // Following cases are considered:
    // 1. If pipeStream is about to do raw-switch, then it must be located in
    //    the first element in `pipeStreams` with zero slb size.
    //    (It is guranteed in trySparePipe())
    // 2. PipeStream attempt to bind with sensor (non raw-switch) and start.
    //    - zero slbSize is designated, pick the pipeStream with zero slb size.
    //    - otherwise, we pick the pipeStream with corresponding size.
    for (auto&& ps : pipeStreams) {
      if (ps->getSlbSize() == slbSize) {
        pipeStream = std::move(ps);
        break;
      }
    }
  }
  // choose the front one directly and attach kernel working buffer
  if (!pipeStream)
    pipeStream = std::move(pipeStreams.front());

  if (pipeStream->getEngineType() == EngineType::RAW) {
    if (pipeStream->isState(PipeStream::State::ACTIVE))
      LOGD("SensorPipe(%d) PipeStream engine(%s) attach kernel working buffer "
           "during streaming.", sensorId, pipeStream->getEngine()->getName());

    if (kfBufferSize == 0) {
      pipeStream->updateKernelWorkingBuffer(nullptr,
        pipeStream->isState(PipeStream::State::ACTIVE) ? requestFd : -1);
    } else {
      std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);

      // Make sure kernel working buffer is avaible and the size is expected
      if (!kernelWorkingBuffers_.count(sensorId)) {
        dumpKernelWorkingBuffersLocked();
        CAM_ULOGM_ASSERT(false, "sensor(%d) has no kernel working buffer",
                         sensorId);
      }
      auto& [buf, isBinding] = kernelWorkingBuffers_.at(sensorId);
      CAM_ULOGM_ASSERT(!isBinding,
                       "sensor(%d)'s kernel working buffer is binding",
                       sensorId);
      CAM_ULOGM_ASSERT(buf->getBufStridesInBytes(0) == kfBufferSize,
                       "sensor(%d) allocated kernel working buffer size with "
                       "%zu but need %lu", sensorId,
                        buf->getBufStridesInBytes(0), kfBufferSize);

      // Bind kernel working buffer
      pipeStream->updateKernelWorkingBuffer(buf,
        pipeStream->isState(PipeStream::State::ACTIVE) ? requestFd : -1);
      isBinding = true;
      LOGD("Update state of sensor(%d)'s kernel working buffer(%d) to binded",
            sensorId, buf->getFD());
    }
  }
  boundPipeStreams_[sensorId][channelId] = pipeStream;

  // return unused PipeStream(s) back to spare list in reverse order
  // to meet mraw/camsv binding rules
  // reference: the PipeMgr::trySparePipe() implementation
  auto reverseIt = pipeStreams.rbegin();
  while (reverseIt != pipeStreams.rend()) {
    if (*reverseIt)
      sparePipeStreams_.push_front(std::move(*reverseIt));
    reverseIt++;
  }
  pipeStreams.clear();

  // set pipeline schema to PipeStream
  pipeStream->setPipelineSchema(pipelineSchema);

  const auto& sensorPipe(getSensorPipe(sensorId, pipelineSchema));
  LOGD(
      "PipeStream engine(%s) -> SensorPipe(%s) with sensorId(%d) channelId(%d) "
      "schema(0x%x) SLB(%u/%u)",
      pipeStream->getEngine()->getName(),
      sensorPipe->getSensorInterface()->getName(), sensorId,
      channelId, pipelineSchema, pipeStream->getSlbSize(), slbSize);

  auto tag =
    std::string(pipeStream->getEngine()->getName()) + "->" +
    sensorPipe->getSensor()->getName();
  CAM_TRACE_NAME(tag.c_str());

  pipeStream->createBufferPool();

  return pipeStream;
}

/**
 * unbind all PipeStream instances to a sensor by sensorId.
 *
 * @param[in] sensorId: the sensor Id of a sensorPipe
 * @return true on success or do nothing; otherwise return false.
 */
bool PipeMgr::unbind(isp7::SensorId sensorId,
                     ChannelId channelId,
                     EngineType engineType,
                     int32_t requestFd) {
  CAM_TRACE_NAME("PipeMgr.unbind");

  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  auto pipeStreams = boundPipeStreams_.find(sensorId);

  // do nothing if no bound PipeStream with sensorId
  if (pipeStreams == boundPipeStreams_.end()) {
    LOGW("there is no bound PipeStream for sensorId(%u)",
         NSCam::toLiteral(sensorId));
    return true;
  }

  // unbound PipeStream with sensorId and move them back to spare list
  auto search = pipeStreams->second.find(channelId);
  if (search != pipeStreams->second.end()) {
    auto sensorPipe =
      getSensorPipe(sensorId, search->second->getPipelineSchema());
    const std::string_view seninfName(
        sensorPipe->getSensorInterface()->getName()),
        engineName(search->second->getEngine()->getName());
    const CamsysTopology camsysTopology =
        buildCamsysTopology(*sensorPipe, *search->second, channelId);

    if (!SceneUtil::isODT(sensorPipe->getScenario())) {
      // disable link between seninf and engine
      int status = mtkV4l2Cam_->disableLink(mediaIdx_, seninfName, engineName,
                                            camsysTopology);
      CAM_ULOGM_ASSERT(status >= 0, "disable link failed from %*s to %*s: %s",
                      static_cast<int>(engineName.length()), engineName.data(),
                      static_cast<int>(seninfName.length()), seninfName.data(),
                      strerror(-status));
    }

    // reset pipeline schema to PipeStream
    search->second->setPipelineSchema(PipelineSchema::NONE);

    // Detach kernel working buffer
    if (search->second->getEngineType() == EngineType::RAW) {
      int32_t fd = search->second->getKernelWorkingBufferFd();

      // Need not notify camsys that buffer changed when switch-from
      // sensor unbinded. Switch-to sensor will change it during binding.
      if (!search->second->isState(PipeStream::State::ACTIVE)) {
        search->second->updateKernelWorkingBuffer(nullptr, -1);
      } else {
        LOGW("SensorPipe(%d) PipeStream engine(%s) do not update kernel working"
             "buffer in camsys due to the pipeStream is at ACTIVE state",
              sensorId, search->second->getEngine()->getName());
      }

      // Mark the buffer freed and put it back to the buffer pool.
      // Note: although the buffer is freed here, it can be used by other
      //       RAW when the last frame dequed or streamOff ioctl called.
      if (fd > -1) {
        std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);
        CAM_ULOGM_ASSERT(kernelWorkingBuffers_.count(sensorId),
                         "sensor(%d) bound PipeStream engine(%s) with kernel"
                         "working buffer is freed when unbind", sensorId,
                         search->second->getEngine()->getName());
        auto& [buf, isBinding] = kernelWorkingBuffers_.at(sensorId);
        CAM_ULOGM_ASSERT(buf->getFD() == fd,
                         "sensor(%d) bound PipeStream engine(%s) with kernel"
                         "working buffer(%d) but having (%d) when unbind",
                         sensorId, search->second->getEngine()->getName(),
                         fd, buf->getFD());
        isBinding = false;
        LOGD("Update state of sensor(%d)'s kernel working buffer(%d) to "
             "unbinded", sensorId, buf->getFD());
      } else {
        LOGD("Get bufferFd(%d), sensor(%d) need not update state of"
             "kernel working buffer.", fd, sensorId);
      }
    }

    sparePipeStreams_.push_front(search->second);
    // erase unbound PipeStream from the bound list
    pipeStreams->second.erase(search);

    LOGD(
        "PipeStream engine(%*s) -X-> SensorPipe(%*s) "
        "with sensorId(%d) channelId(%d)",
        static_cast<int>(engineName.length()), engineName.data(),
        static_cast<int>(seninfName.length()), seninfName.data(), sensorId,
        channelId);

    auto tag =
      std::string(engineName) + "-X->" + sensorPipe->getSensor()->getName();
    CAM_TRACE_NAME(tag.c_str());

    return true;
  }

  LOGE(
      "cannot find sensorId(%u) channelId(%d) engineType(%s) from the bound "
      "list",
      NSCam::toLiteral(sensorId), channelId,
      StringProvider::toString(engineType).c_str());
  return false;
}

/**
 * unbind all PipeStream instances by m2mId.
 *
 * @param[in] sensorId: the sensor Id of a sensorPipe
 * @return true on success or do nothing; otherwise return false.
 */
bool PipeMgr::unbind(uint32_t m2mId) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  auto search = boundM2mPipeStreams_.find(m2mId);

  // do nothing if no bound PipeStream with sensorId
  if (search == boundM2mPipeStreams_.end()) {
    LOGW("there is no bound PipeStream for m2mId(%u)", m2mId);
    return true;
  }

  const std::string_view engineName(search->second->getEngine()->getName());

  // unbound PipeStream with sensorId and move them back to spare list
  sparePipeStreams_.push_front(search->second);
  // erase unbound PipeStream from the bound list
  boundM2mPipeStreams_.erase(search);

  LOGD(
      "PipeStream engine(%*s) -X-> RawPipe(%d)",
      static_cast<int>(engineName.length()), engineName.data(), m2mId);

  return true;
}

/**
 * find a bound PipeStream instance by sensorId.
 * if a bound PipeStream exists, return it directly.
 * Otherwise empty shared_ptr is returned.
 *
 * @param[in] sensorId: the sensor Id of a sensorPipe
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::find(isp7::SensorId sensorId,
                                          ChannelId channelId) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  // return the bound PipeStream
  auto pipeStreams = boundPipeStreams_.find(sensorId);
  if (pipeStreams != boundPipeStreams_.end()) {
    auto search = pipeStreams->second.find(channelId);
    if (search != pipeStreams->second.end())
      return search->second;
  }

  // otherwise, an empty shared_ptr is returned
  return nullptr;
}

/**
 * find a PipeStream instance by engineType.
 * please note this is a specific-purpose API designed for
 * querying capabilities and CANNOT be used for configure(),
 * since the returned PipeStream instance is from either
 * spare or active PipeStream lists.
 *
 * @param[in] engineType: the engine type of a PipeStream
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::find(EngineType engineType) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  // find from the bound Pipestream list
  for (const auto& [_, pipeStreams] : boundPipeStreams_) {
    for (const auto& [_, pipeStream] : pipeStreams) {
      if (pipeStream->getEngineType() == engineType)
        return pipeStream;
    }
  }

  // find from the spare PipeStream list
  for (auto&& pipeStream : sparePipeStreams_) {
    if (pipeStream->getEngineType() == engineType)
      return pipeStream;
  }

  // otherwise, an empty shared_ptr is returned
  return nullptr;
}

/**
 * find a bound PipeStream instance by m2mId.
 * if a bound PipeStream exists, return it directly.
 * Otherwise empty shared_ptr is returned.
 *
 * @param[in] m2mId: the m2m Id of a RawPipe
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::find(uint32_t m2mId) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  // return the bound PipeStream
  auto search = boundM2mPipeStreams_.find(m2mId);
  if (search != boundM2mPipeStreams_.end())
      return search->second;

  // otherwise, an empty shared_ptr is returned
  return nullptr;
}

/**
 * Check if buffer dump flow is enabled.
 * Note: only RAW support buffer dump
 *
 * @param[in] engineType: type of the engine subdevice
 * @return return true if buffer dump flow is enabled.
 */
bool PipeMgr::isEnableBufferDump(const EngineType engineType) {
  return mIsBufferDumpEnable && engineType == EngineType::RAW;
}

/**
 * Check if need spare pipestream  by comparing current and future deployment
 *
 * @param[in] futureDeployment: the deployment in the future after configure()
 * @return need spare pipe amount
 */
int32_t PipeMgr::needSparePipe(
    std::shared_ptr<ICamsysDeployment> const& futureDeployment) {
  int32_t needSpare = 0;
  // since MW may configure in a very early stage and it doesn't
  // mean a switch request
  if (camsysDeploy_) {
    // being aware of switch by getConfigureSensor()
    const auto& currentSensorSet = camsysDeploy_->getConfigureSensor();
    const auto& futureSensorSet = futureDeployment->getConfigureSensor();

    if (currentSensorSet != futureSensorSet) {
      // 1. find if need spare in future sensor set
      for (auto& sensorId : futureSensorSet) {
        DLOGD("sensorid:%d", sensorId);
        const auto pipelines(futureDeployment->dyna_cast()->getPipelines());
        // is not keep or sensor-only, spare it
        for (const auto& pipeline : pipelines)
          // 2. find the one need spare pipestream and count in
          if (pipeline && pipeline->getSensorId() == sensorId) {
            // pipeline->dump();
            // keep or sensor-only pipeline doesn't need spare pipestream
            if (!pipeline->isKeep() && pipeline->getStreamInfo().size() > 0)
              needSpare++;
            else
              continue;
          }
      }

      // TODO(rawpipe): add logic for rawpipe
      // 1. find if need spare in future rawpipe set by m2mid
    }
  }

  return needSpare;
}

/**
 * Try to spare unused pipestream by comparing current and future deployment
 *
 * @param[in] futureDeployment: the deployment in the future after configure()
 * @param[in] requestFd: request fd for dynamic link disabling
 */
void PipeMgr::trySparePipe(
    std::shared_ptr<ICamsysDeployment> const& futureDeployment,
    int32_t requestFd) {
  CAM_TRACE_CALL();

  // since MW may configure in a very early stage and it doesn't
  // mean a switch request
  if (camsysDeploy_) {
    int32_t needSparePipeCnt = needSparePipe(futureDeployment);
    int32_t sparePipeCnt = 0;
    int32_t spareSlavePipeCnt = 0;

    // being aware of switch by getConfigureSensor()
    const auto& currentSensorSet = camsysDeploy_->getConfigureSensor();
    const auto& futureSensorSet = futureDeployment->getConfigureSensor();

    if (!needSparePipeCnt) {
      LOGD("no need to spare pipestream since %s. Current: %s VS Future: %s",
           currentSensorSet == futureSensorSet
             ? "both sensorsets are the same"
             : "pipes of new deploy are keep/sensor-Only",
           camsysDeploy_->dyna_cast()->briefDump().c_str(),
           futureDeployment->dyna_cast()->briefDump().c_str());
      return;
    }

    std::vector<std::tuple<SensorId, ChannelId, EngineType,
                           std::shared_ptr<PipeStream>>> toBeUnbind;

    if (currentSensorSet != futureSensorSet) {
      // policy to use disposable first then spare one
      // if disposable: unbind first

      // 1. find spare in current sensor set by comparing to future sensor set
      for (auto& sensorId : currentSensorSet) {
        // not containing in future sensor set, spare it
        if (std::find(futureSensorSet.begin(), futureSensorSet.end(),
                      sensorId) == futureSensorSet.end()) {
          const auto& pipeline = camsysDeploy_->dyna_cast()->tryGetPipeline(
              sensorId, CHANNEL_ID_IMG0);

          // 2. find the one willing to be spare and unbind the pipestream from
          // it
          if (pipeline) {
            auto pipeStream =
                find(isp7::SensorId(sensorId), CHANNEL_ID_IMG0);

            if (pipeStream) {
              const auto sensorPipe =
                  getSensorPipe(sensorId, pipeline->getPipelineSchema());
              sensorPipe->resetAvailableEnqueId(pipeStream);
              // mark it sensor switching
              pipeStream->switching(true);
              // spare it (link will be disabled in unbind)
              toBeUnbind.emplace_back(isp7::SensorId(sensorId),
                                      pipeline->getChannelId(),
                                      pipeline->getEngineType(),
                                      pipeStream);
              sparePipeCnt++;
            }
          }

          // 3. unbind the pipestreams used for meta
          const auto& flkPipeline = camsysDeploy_->dyna_cast()->tryGetPipeline(
              sensorId, CHANNEL_ID_FLICKER);
          if (flkPipeline && flkPipeline->getSensorId() != NO_SENSOR) {
            auto flkPipestream =
                find(isp7::SensorId(sensorId), (ChannelId)CHANNEL_ID_FLICKER);

            if (flkPipestream) {
              // mark it sensor switching
              flkPipestream->switching(true);
              // spare it (link will be disabled in unbind)
              toBeUnbind.emplace_back(isp7::SensorId(sensorId),
                                      flkPipeline->getChannelId(),
                                      flkPipeline->getEngineType(),
                                      flkPipestream);
              spareSlavePipeCnt++;
            }
          }

          for (int ch = CHANNEL_ID_PDAF_END - 1; ch >= CHANNEL_ID_PDAF_START;
               ch--) {
            const auto& slavePipeline =
                camsysDeploy_->dyna_cast()->tryGetPipeline(sensorId, ch);
            if (slavePipeline && slavePipeline->getSensorId() != NO_SENSOR) {
              auto slavePipestream =
                  find(isp7::SensorId(sensorId), (ChannelId)ch);

              if (slavePipestream) {
                // mark it sensor switching
                slavePipestream->switching(true);
                // spare it (link will be disabled in unbind)
                toBeUnbind.emplace_back(isp7::SensorId(sensorId),
                                        slavePipeline->getChannelId(),
                                        slavePipeline->getEngineType(),
                                        slavePipestream);
                spareSlavePipeCnt++;
                DLOGD("unbind meta pipestream sensor id:%d channel id:%d",
                     sensorId, slavePipeline->getChannelId());
              }
            }
          }
        }
      }
    }

    auto toStr = [](const auto& unbindInfo) {
      std::string str;
      for (const auto& [s, ch, egn, ps] : unbindInfo)
        str = str + std::to_string(s) + ':' + std::to_string(ch) + ':'
            + ps->getEngine()->getName() + ' ';
      return str;
    };

    uint32_t switchToSensorId = NO_SENSOR;
    if (!toBeUnbind.empty()) {
      std::lock_guard _l(pipeStreamsLock_);
      for (const auto& s : futureSensorSet)
        if (s != NO_SENSOR &&  // skip rawPipe
            (boundPipeStreams_.count(isp7::SensorId(s)) == 0 ||
             boundPipeStreams_.at(isp7::SensorId(s)).size() == 0))
          switchToSensorId = s;
    }

    LOGD("need:%d unbind pipe:%d/slave:%d Current: %s VS Future: %s %s=> s%d",
        needSparePipeCnt, sparePipeCnt, spareSlavePipeCnt,
        camsysDeploy_->dyna_cast()->briefDump().c_str(),
        futureDeployment->dyna_cast()->briefDump().c_str(),
        toStr(toBeUnbind).c_str(), static_cast<int32_t>(switchToSensorId));

    CAM_ULOGM_ASSERT(LIKELY(sparePipeCnt <= 1),
        "Not Support Spare Pipe more than 1 (cnt:%d)", sparePipeCnt);

    if (!toBeUnbind.empty()) {
      const isp7::SensorId unbindSensor = std::get<0>(toBeUnbind[0]);

      for (const auto& [s, _1, _2, _3] : toBeUnbind)
        CAM_ULOGM_ASSERT(LIKELY(s == unbindSensor), "attempt to unbind several "
          "sensors. (%d vs %d) %s", unbindSensor, s, toStr(toBeUnbind).c_str());

      {  // Pipestreams belongs to same sensor should be unbind together
        std::lock_guard _l(pipeStreamsLock_);
        if (const auto& ps = boundPipeStreams_.find(unbindSensor);
            ps != boundPipeStreams_.end()) {
          if (UNLIKELY(ps->second.size() != toBeUnbind.size())) {
            dumpBoundPipeStreamsLocked();
            CAM_ULOGM_ASSERT(false,
              "Pipestreams belongs to same sensor should be unbind together, "
              "expect(%zu) but find only(%zu) for sensor(%d). "
              "IsKeep in previous config may be forgotten. toBeUnbindList(%s)",
              ps->second.size(), toBeUnbind.size(), unbindSensor,
              toStr(toBeUnbind).c_str());
          }
        }
      }

      CAM_ULOGM_ASSERT(LIKELY(switchToSensorId != NO_SENSOR),
          "Try to unbind several pipeStreams but no switch-to sensor");

      // futureDeployment should contain all needed new pipelines
      for (const auto& [s, ch, _, ps] : toBeUnbind) {
        const auto& pipe = futureDeployment->dyna_cast()->tryGetPipeline(
            switchToSensorId, ch);
        CAM_ULOGM_ASSERT(LIKELY(pipe), "Try to switch from s(%d)ch(%d) "
          "to sensor(%d), but get null pipeline from Future Deployment.",
          s, ch, switchToSensorId);

        CAM_ULOGM_ASSERT(LIKELY(pipe->getEngineType() == ps->getEngineType()),
          "Engine type mismatch on raw switch. s(%d)ch(%d)egn(%s) in Future "
          "Deployment. VS s(%d)ch(%d)egn(%s) in toBeUnbindList.",
          static_cast<int32_t>(switchToSensorId), ch,
          StringProvider::toString(pipe->getEngineType()).c_str(),
          s, ch, StringProvider::toString(ps->getEngineType()).c_str());
      }

      // pipeStream w/ SLB doesn't support raw-switch
      if (slbUsedId_.load() >= 0) {
        for (const auto& [s, ch, _, ps] : toBeUnbind) {
          if (ps->getEngineType() == EngineType::RAW) {
            CAM_ULOGM_ASSERT(ps->getSlbSize() == 0,
              "Attempt to do raw-switch operation on %s while SLB is in-use. "
              "It is not allowed.", ps->getEngine()->getName());
            const auto& pipe = futureDeployment->dyna_cast()->tryGetPipeline(
                switchToSensorId, ch);
            if (pipe) {
              CAM_ULOGM_ASSERT(pipe->dyna_cast()->rawResourceV2_.slb_size == 0,
                "Non-zero slb for switch-to Deployment exists. "
                "It is not allowed.");
            }
          }
        }
      }

      // Pass all tests. Process unbinding.
      for (const auto& [_, ch, egn, ps] : toBeUnbind)
        unbind(unbindSensor, ch, egn, requestFd);

      // reset Deque Helper
      if (const auto& pipe = futureDeployment->dyna_cast()->tryGetPipeline(
          switchToSensorId, CHANNEL_ID_IMG0)) {
        auto sensorPipe =
          getSensorPipe(switchToSensorId, pipe->getPipelineSchema());
        if (sensorPipe && sensorPipe->dequeHelper_)
          sensorPipe->dequeHelper_->resetPipeStream();
      }
    }
  }
}

/**
 * Try build sensor
 *
 * Do sensor try work during tryBuild stage
 *
 * @param[in] sensorInfo: sensor configuration information
 * @param[out] format: fill subdev format out for later pipeline config
 * @param[out] buildStatus: sensor's try build status
 * @return status code
 */
int32_t PipeMgr::tryBuildSensor(PipelineDeployment& pipeline,
                                struct v4l2_subdev_format& format,
                                PipelineDeployStatus& buildStatus) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  const auto& sensorInfo = pipeline.getSensorInfo();
  const ChannelId channelId = pipeline.getChannelId();
  const uint32_t pipelineSchema = pipeline.getPipelineSchema();
  const uint32_t sensorId = sensorInfo.id;

  // format negotiation
  format.which = V4L2_SUBDEV_FORMAT_TRY;
  format.format.width = sensorInfo.size.w;
  format.format.height = sensorInfo.size.h;
  int32_t formatCode = getSensorMbusCode(sensorInfo.sensorScenario, sensorId);
  if (formatCode < NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("SensorId(%u) sensorScenario(%u) get sensor mbus code fail",
          sensorId, sensorInfo.sensorScenario);
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, -EINVAL)));
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }
  format.format.code = formatCode;
  format.format.field = V4L2_FIELD_NONE;

  if (sensorInfo.bypass) {
    // update format for meta channels
    setMetaSize(channelId, sensorInfo, format);
    return status;
  }

  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  const auto sensor = sensorPipe->getSensor();
  const auto seninf = sensorPipe->getSensorInterface();

  // check test pattern
  SensorControl control;
  if (sensorInfo.sensorMode == TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 1ULL};
  else if (sensorInfo.sensorMode == STAGGER_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 2ULL};
  else if (sensorInfo.sensorMode == PDAF_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 3ULL};
  else if (sensorInfo.sensorMode == EXT_ISP_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 4ULL};
  else if (sensorInfo.sensorMode == RAW_AND_W_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 5ULL};

  {
    CAM_TRACE_NAME("tryTestPattern");
    if (control.id >= V4L2_CID_BASE)
      setControl(seninf, control, false, true, true);
  }

  std::unique_ptr<std::string, std::function<void(std::string*)>> debugMsg(
    new std::string, [](auto&& ptr) {
      LOGD_P("tryBuildSensor", "%s", ptr->c_str());
      delete ptr; });

  auto continueIfSetFormartFailed = [&](uint32_t padNumber, auto&& subdev,
                                        auto&& format) {
    CAM_TRACE_NAME((std::string("setFormat ") + subdev->getName()).c_str());
    format.pad = padNumber;
    status = setFormat(subdev, format, debugMsg.get());
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE_P("tryBuildSensor", "setFormat to %s failed", subdev->getName());
      return true;
    }
    return false;
  };

  // set format (sensor, seninf)
  if (sensorInfo.sensorMode == NORMAL) {
    // sensor
    if (continueIfSetFormartFailed(0, sensor, format)) {
      buildStatus.insert(std::make_pair(pipeline.getUid(),
                                        std::make_tuple(sensorId, -1, status)));
      return status;
    }
  }

  // seninf
  if (continueIfSetFormartFailed(0, seninf, format)) {
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, status)));
    return status;
  }

  // update format for meta channels
  setMetaSize(channelId, sensorInfo, format);

  if (continueIfSetFormartFailed(channelId, seninf, format)) {
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, status)));
    return status;
  }

  return status;
}

/**
 * try build isp pipeline
 *
 * @param[in] pipeline: pipeline deployment with configuration param
 * @param[in] format: subdev format from sensor
 * @param[in] m2m: whether the pipeline is m2m or not
 * @param[out] resultDeployment: CamsysDeployment try build result deployment
 * @param[out] resourceStatus: CamsysDeployment try build result feedback code
 * @param[out] buildStatus: pipeline build status
 * @return status code
 */
int32_t PipeMgr::tryBuildPipeline(PipelineDeployment& pipeline,
                                  struct v4l2_subdev_format& format,
                                  bool m2m,
                                  ICamsysDeployment& resultDeployment,
                                  int32_t& resourceStatus,
                                  PipelineDeployStatus& buildStatus) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct mtk_cam_resource_v2 camsysResourceV2;
  auto& rawResourceV2(camsysResourceV2.raw_res);
  auto& sensorResourceV2(camsysResourceV2.sensor_res);

  const uint32_t pipelineSchema = pipeline.getPipelineSchema();
  const auto sensorId = isp7::SensorId(pipeline.getSensorId());
  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  const auto sensor = sensorPipe->getSensor();
  const auto seninf = sensorPipe->getSensorInterface();

  // find() a pipestream for try build
  auto pipeStream = find(pipeline.getEngineType());
  if (!pipeStream) {
    LOGE("cannot find PipeStream with sensorId(%u)", sensorId);
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, -EINVAL)));
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  // single stream case
  std::stringstream debugMsg;

  debugMsg << "build pipeline: sensorId(" << sensorId << ") ";

  // get sensor information (sensor id, sensor size and sensor mode)
  const auto& sensorInfo = pipeline.getSensorInfo();

  const auto[ scenarioId, fps, vblank, hblank,
              pixelRate, custPixelRate, grabWindowWidth, grabWindowHeight ] =
      sensorPipe->getSensorStaticInformation(
        sensorInfo.worstSensorScenario != SENSOR_SCENARIO_ID_NONE ?
        sensorInfo.worstSensorScenario :
        sensorInfo.sensorScenario,
        status);
  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("get sensor static information failed(%d)", status);
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, status)));
    return status;
  }

  const EngineType engineType = pipeline.getEngineType();
  const ChannelId channelId = pipeline.getChannelId();

  // generate Camsys topology set
  const CamsysTopology camsysTopology =
      buildCamsysTopology(*sensorPipe, *pipeStream, channelId);

  // prepare result deployment
  std::shared_ptr<IPipelineDeployment> resultPipelinedeploy =
      resultDeployment.getPipeline(sensorId, channelId);
  resultPipelinedeploy->setSensor(sensorInfo);
  resultPipelinedeploy->setChannelId(channelId);

  // link setup
  auto isLinkError = [&](int32_t status, const auto& source, const auto& sink) {
    if (status < 0) {
      LOGE("setup link %*s->%*s failed", static_cast<int>(source.length()),
           source.data(), static_cast<int>(sink.length()), sink.data());
      buildStatus.insert(std::make_pair(
          pipeline.getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
      return true;
    }
    return false;
  };

  // sensor -> seninf
  if (sensorInfo.sensorMode == NORMAL && !sensorInfo.bypass) {
    DLOGD("setup link sensor->seninf");
    status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.sensor,
                                    camsysTopology.seninf, camsysTopology);
    if (isLinkError(status, camsysTopology.sensor, camsysTopology.seninf))
      return status;
  }

  // no need for setup link for seninf -> engine

  struct v4l2_subdev_frame_interval frameInterval;

  // try and set sensor hblank/vblank/fps
  if (sensorInfo.sensorMode == NORMAL && engineType == EngineType::RAW) {
    if (!sensorInfo.bypass) {
      status = getFrameIntervals(sensor, frameInterval);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGE("getFrameIntervals(%d) failed", status);
        buildStatus.insert(std::make_pair(
            pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
        return status;
      }
    } else {  // user provide fps information when bypass is on
      frameInterval.interval.numerator = 10;
      frameInterval.interval.denominator = sensorInfo.fps * 10;
      DLOGD("frameInterval from sensorInfo(%u/%u)",
           frameInterval.interval.numerator,
           frameInterval.interval.denominator);
    }

    // initialize sensor resource configuration
    sensorResourceV2.interval = frameInterval.interval;
    sensorResourceV2.hblank = hblank;
    sensorResourceV2.vblank = vblank;
    sensorResourceV2.pixel_rate =
      custPixelRate == 0 ? pixelRate : custPixelRate;
    sensorResourceV2.no_bufferd_prate_calc =
      custPixelRate == 0 ? 0 : 1;
    sensorResourceV2.pattern =
      sensorInfo.sensorRawFmt == NSCam::SENSOR_RAW_4CELL
          ? mtk_cam_data_pattern::MTK_CAM_PATTERN_4CELL
          : mtk_cam_data_pattern::MTK_CAM_PATTERN_BAYER;
  }

  debugMsg << "isM2M(" << m2m << ") ";

  SensorInfo& resultInfo = resultPipelinedeploy->getSensorInfo();
  resultInfo = sensorInfo;

  // set format (engine)
  // NOTE: format negotiation happens here
  format.pad = 0;
  status = setFormat(pipeStream->getEngine(), format);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("set format to engine(%s) failed, please check resource plan",
         pipeStream->getEngine()->getName());
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, status)));
    return status;
  }

  if (engineType == EngineType::RAW) {
    // fill the format negotiation result into the result pipeline deployment
    resultInfo.size.w = format.format.width;
    resultInfo.size.h = format.format.height;
    if (sensorInfo.fps > 0) {
      resultInfo.fps =
          frameInterval.interval.denominator / frameInterval.interval.numerator;
    }

    // raise sensor change flag if sensor format changes
    if (resultInfo.size.w != sensorInfo.size.w ||
        (sensorInfo.fps > 0 && resultInfo.fps != sensorInfo.fps)) {
      resourceStatus |= 1 << RESULT_ID_SENSOR_FORMAT_CHANGE;
    }

    LOGD("sensor size(%d,%d=>%d,%d) fps(%u=>%u) changes(%s )",
         sensorInfo.size.w, sensorInfo.size.h, resultInfo.size.w,
         resultInfo.size.h, sensorInfo.fps, resultInfo.fps,
         StringProvider::toString(resourceStatus).c_str());

    // to avoid modifiy the seninf's source pad format, which is used for
    // format negotiation,
    // sensor scenario's grab window width and height are being substituted for
    // its width and height.
    sensorResourceV2.width  = grabWindowWidth;
    sensorResourceV2.height = grabWindowHeight;
    sensorResourceV2.code   = format.format.code;

    // initialize hardware engine resource configuration
    rawResourceV2 = ISPVersionAdaptor::toISP(pipeline.getRawResourceV2());

    printResourceV2(PipeMgr::TRY_BUILD, PipeMgr::USER_SETTING,
                    pipeStream->getEngine()->getName(), sensorId,
                    sensorInfo.sensorScenario,
                    sensorInfo.worstSensorScenario, camsysResourceV2);

    struct v4l2_ext_control ext_ctrl {
      .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC,
      .size = sizeof(camsysResourceV2),
      .ptr = &camsysResourceV2
    };

    {
      CAM_TRACE_NAME("rawResourceCalc");
      // NOTE: resource calculation happens in this step
      status = tryControl(pipeStream->getEngine(), &ext_ctrl);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        // try resource calculation fail with return value -EBUSY
        // means no state fulfill the input parameters
        if (status == -EBUSY)
          LOGW("tryControl(%s) failed with status(%d)",
                StringProvider::toString(ext_ctrl.id).c_str(), status);
        else
          LOGE("tryControl(%s) failed with status(%d)",
                StringProvider::toString(ext_ctrl.id).c_str(), status);
        buildStatus.insert(
          std::make_pair(pipeline.getUid(),
          std::make_tuple(sensorId, -1, status == -EBUSY ?
                  (1 << RESULT_ID_RESOURCE_CALCULATION_NO_FULFILL_STATE) :
                  status)));
        return status;
      }
    }

    printResourceV2(PipeMgr::TRY_BUILD, PipeMgr::DRIVER_REPORT,
                    pipeStream->getEngine()->getName(), sensorId,
                    sensorInfo.sensorScenario,
                    sensorInfo.worstSensorScenario, camsysResourceV2);

    resultPipelinedeploy->setRawResourceV2(ISPVersionAdaptor::toMW(
                                           rawResourceV2));

    // save first successful setting with non-zero slb size
    if (rawResourceV2.slb_size && !slbSuccessResult_) {
      slbSuccessResult_ = std::make_shared<struct mtk_cam_resource_v2>();
      *slbSuccessResult_ = camsysResourceV2;
      printResourceV2("SLB", "saveTryResult",
                      pipeStream->getEngine()->getName(), -1,
                      sensorInfo.sensorScenario,
                      sensorInfo.worstSensorScenario, *slbSuccessResult_);
    }
  }

  // raise resource change flag if sensor format changes
  if (resultInfo.size.w != sensorInfo.size.w &&
      !(resourceStatus & (1 << RESULT_ID_SENSOR_FORMAT_CHANGE))) {
    resultInfo.size.w = format.format.width;
    resultInfo.size.h = format.format.height;
    resourceStatus |= 1 << RESULT_ID_RESOURCE_CHANGE;
  }

  // stream output format
  auto& streamInfo = pipeline.getStreamInfo();

  LOGD("engine size(%d,%d=>%d,%d) streamInfo count(%zu) changes(%s )",
       sensorInfo.size.w, sensorInfo.size.h, resultInfo.size.w,
       resultInfo.size.h, streamInfo.size(),
       StringProvider::toString(resourceStatus).c_str());

  // query buffer size of meta node
  DynamicMetaParams dynamicMetaParams = pipeline.getDynamicMetaParams();
  if (engineType == EngineType::RAW) {
    LOGD("[input] SensorId(%u) scenario(%u) %s",
          sensorId, sensorInfo.sensorScenario,
          StringProvider::toString(dynamicMetaParams).c_str());
    {
      struct coreInputVal coreInput = {};
      coreInput = HWInfoUtil::queryCoreInputSize(
                    dynamicMetaParams.bin,
                    dynamicMetaParams.sensor_width,
                    dynamicMetaParams.sensor_height);
      dynamicMetaParams.cac_w = coreInput.w;
      dynamicMetaParams.cac_h = coreInput.h;
      dynamicMetaParams.caci_size = dynamicMetaParams.isCAC ?
                                    coreInput.size : 0;
    }
  }

  // stream outputs
  // NOTE: newly added node(s) ID must conform with
  // the camsys's format negotiation protocol.
  std::vector<StreamInfo> resultStreamInfos;
  for (const auto& info : streamInfo) {
    StreamInfo resultNodeInfo;

    switch (info.nodeId) {
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_PURE_RAW:
      case NODE_ID_RAWI_2:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_DRZB2NO_1:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3:
      case NODE_ID_SVIMGO_1:
      case NODE_ID_SVIMGO_2: {
        V4L2Format streamFormat;

        // raw engine's source pad
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_TRY;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        resultNodeInfo.nodeId = info.nodeId;
        resultNodeInfo.pool.bufNum = info.pool.bufNum;

        auto streamEntity = pipeStream->getStream(info.nodeId);
        if (!streamEntity) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
          LOGE("[%s] get stream failed",
               StringProvider::toString(info.nodeId).c_str());
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }

        // NOTE: since engine has enough knowledge from its source and sink
        // pad format,
        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
          LOGE("[%s] set format failed",
               StringProvider::toString(info.nodeId).c_str());
          continue;
        }

        // sink pad (node)
        // query capability
        queryCapability(streamEntity);
        // query format
        queryFormat(info.nodeId);

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(format.format.width);
        streamFormat.SetHeight(format.format.height);
        streamFormat.SetBytesPerLine(info.stride, 0);
        const uint32_t imageSize = format.format.width * format.format.height;
        if (UNLIKELY(streamFormat.SizeImage(0) != 0)) {
          LOGW("[%s] overwrite sizeImage from %u to %u",
            StringProvider::toString(info.nodeId).c_str(),
            streamFormat.SizeImage(0), imageSize);
        }
        streamFormat.SetSizeImage(imageSize, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat != eImgFmt_UNKNOWN)
          streamFormat.SetPixelFormat(pixelFormat);

        status = tryFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] try format failed",
               StringProvider::toString(info.nodeId).c_str());
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
          continue;
        }

        resultNodeInfo.size.w = streamFormat.Width();
        resultNodeInfo.size.h = streamFormat.Height();

        // TODO(MTK): support multiplane
        resultNodeInfo.stride = streamFormat.BytesPerLine(0);
        resultNodeInfo.sizeImage = streamFormat.SizeImage(0);

        resultNodeInfo.imageFormat = info.imageFormat;
        resultNodeInfo.rawFormat = info.rawFormat;
        resultNodeInfo.ratio = 0;
        resultNodeInfo.validFrame = 0;
        resultStreamInfos.push_back(resultNodeInfo);

        // raise format change flag if node format changes
        if (resultNodeInfo.size.w != info.size.w ||
            resultNodeInfo.size.h != info.size.h ||
            resultNodeInfo.stride != info.stride)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d=>%d,%d) sizeImage(%u=>%u) stride(%u=>%u) " \
            " changes(%s )",
            StringProvider::toString(info.nodeId).c_str(),
            info.size.w, info.size.h,
            resultNodeInfo.size.w, resultNodeInfo.size.h,
            info.sizeImage, resultNodeInfo.sizeImage,
            info.stride, resultNodeInfo.stride,
            StringProvider::toString(resourceStatus).c_str());
        break;
      }
      case NODE_ID_SV_MAIN_STREAM:
      case NODE_ID_SV_EXT_STREAM: {
        V4L2Format streamFormat;

        format.pad = getSvPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_TRY;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        resultNodeInfo.nodeId = info.nodeId;

        auto streamEntity = pipeStream->getStream(info.nodeId);
        if (!streamEntity) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }

        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
          continue;
        }

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat)
          streamFormat.SetPixelFormat(pixelFormat);

        status = tryFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
          continue;
        }
        resultNodeInfo.size.w = streamFormat.Width();
        resultNodeInfo.size.h = streamFormat.Height();

        resultNodeInfo.stride = streamFormat.BytesPerLine(0);
        resultNodeInfo.sizeImage = streamFormat.SizeImage(0);
        resultNodeInfo.imageFormat = info.imageFormat;
        resultNodeInfo.rawFormat = info.rawFormat;
        resultNodeInfo.ratio = 0;
        resultNodeInfo.validFrame = 0;
        resultStreamInfos.push_back(resultNodeInfo);

        if (resultNodeInfo.size.w != info.size.w ||
            resultNodeInfo.size.h != info.size.h ||
            resultNodeInfo.stride != info.stride)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d=>%d,%d) stride(%d) sizeImage(%d) "
            "changes(%s )",
            StringProvider::toString(info.nodeId).c_str(), info.size.w,
            info.size.h, resultNodeInfo.size.w, resultNodeInfo.size.h,
            resultNodeInfo.stride, resultNodeInfo.sizeImage,
            StringProvider::toString(resourceStatus).c_str());
        break;
      }
      // statistics
      case NODE_ID_META_STATS_CFG:
      case NODE_ID_META_STATS_0:
      case NODE_ID_META_STATS_1: {
        auto metaCfgFmt = queryMetaFormat(info.nodeId, info.imageFormat);
        if (!metaCfgFmt) {
          LOGE("node(%s) cannot query meta format due to "
               "invalid image format(0x%x)",
            StringProvider::toString(info.nodeId).c_str(), info.imageFormat);
          break;
        }

        resultNodeInfo.nodeId = info.nodeId;
        resultNodeInfo.size.w = metaCfgFmt->buffersize;
        resultNodeInfo.size.h = 1;
        resultNodeInfo.stride = metaCfgFmt->buffersize;
        resultNodeInfo.sizeImage = metaCfgFmt->buffersize;
        resultStreamInfos.push_back(resultNodeInfo);

        // fill calculated buffer size of the meta node
        if (info.nodeId == NODE_ID_META_STATS_CFG) {
          dynamicMetaParams.min_meta_cfg_size = HWInfoUtil::queryMetaCfgSize(
            dynamicMetaParams.caci_size,
            dynamicMetaParams.isPD ? max_pdi_size_ : 0,
            dynamicMetaParams.isRGBW);
        } else if (info.nodeId == NODE_ID_META_STATS_0) {
          dynamicMetaParams.min_meta0_size = HWInfoUtil::queryMeta0Size(
            dynamicMetaParams.sensor_height,
            dynamicMetaParams.isPD ? max_pdo_size_ : 0,
            dynamicMetaParams.isRGBW);
        } else if (info.nodeId == NODE_ID_META_STATS_1) {
          dynamicMetaParams.min_meta1_size = HWInfoUtil::queryMeta1Size(
            dynamicMetaParams.isRGBW);
        }

        // NOTE: since NODE_ID_META_STATS_CFG reports meta cfg size
        // without PDI size, we neet to accumulate the latter one
        // when PD is enabled for the checking calculation.

        if (resultNodeInfo.sizeImage > 0 &&
            info.sizeImage != resultNodeInfo.sizeImage)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d=>%d,%d) sizeImage(%u=>%u) "
            "stride(%u=>%u) changes(%s )",
            StringProvider::toString(info.nodeId).c_str(),
            info.size.w, info.size.h,
            resultNodeInfo.size.w, resultNodeInfo.size.h,
            info.sizeImage, resultNodeInfo.sizeImage,
            info.stride, resultNodeInfo.stride,
            StringProvider::toString(resourceStatus).c_str());
        break;
      }
      case NODE_ID_MRAW_META_STATS_CFG:
      case NODE_ID_MRAW_META_STATS_0: {
        break;
      }
      default: {
        LOGW("Node(%s) is not supported",
             StringProvider::toString(info.nodeId).c_str());
        break;
      }
    }
  }

  resultPipelinedeploy->setStream(resultStreamInfos);

  if (engineType == EngineType::RAW) {
    LOGD("[output] SensorId(%u) scenario(%u) %s",
          sensorId, sensorInfo.sensorScenario,
          StringProvider::toString(dynamicMetaParams).c_str());
    resultPipelinedeploy->setDynamicMetaParams(dynamicMetaParams);
  }

  LOGD("%s result streamInfo count(%zu) changes(%s )",
       debugMsg.str().c_str(),
       resultStreamInfos.size(),
       StringProvider::toString(resourceStatus).c_str());

  return status;
}

/**
 * Config sensor
 *
 * Do sensor configuration work during config stage
 *
 * @param[in] pipeline: the camsys deployment to be built
 * @param[out] format: fill subdev format out for later pipeline config
 * @return status code
 */
int32_t PipeMgr::configSensor(PipelineDeployment& pipeline,
                              struct v4l2_subdev_format& format) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  const auto& sensorInfo = pipeline.getSensorInfo();
  const EngineType engineType = pipeline.getEngineType();
  const ChannelId channelId = pipeline.getChannelId();
  const uint32_t pipelineSchema = pipeline.getPipelineSchema();
  const uint32_t sensorId = sensorInfo.id;
  bool bypassSet =
      (channelId >= CHANNEL_ID_PDAF_START && channelId < CHANNEL_ID_PDAF_END) ||
      (channelId == CHANNEL_ID_FLICKER)
          ? true
          : false;

  /**
   * sensor format shall be ALWAYS synced with pipeline so the format
   * is required to be filled everytime even sensor config is bypassed.
   */
  format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  format.format.width = sensorInfo.size.w;
  format.format.height = sensorInfo.size.h;
  format.format.code = getSensorMbusCode(sensorInfo.sensorScenario, sensorId);
  CAM_ULOGM_ASSERT(format.format.code != -1,
                   "Config sensor(%u) with invalid sensorScenario(%u)",
                   sensorId, sensorInfo.sensorScenario);
  format.format.field = V4L2_FIELD_NONE;

  if (sensorInfo.bypass) {
    // update format for meta channels
    setMetaSize(channelId, sensorInfo, format);
    return status;
  }

  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  const auto sensor = sensorPipe->getSensor();
  const auto seninf = sensorPipe->getSensorInterface();

  // check test pattern
  SensorControl control;
  if (sensorInfo.sensorMode == TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 1ULL};
  else if (sensorInfo.sensorMode == STAGGER_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 2ULL};
  else if (sensorInfo.sensorMode == PDAF_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 3ULL};
  else if (sensorInfo.sensorMode == EXT_ISP_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 4ULL};
  else if (sensorInfo.sensorMode == RAW_AND_W_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 5ULL};

  if (control.id >= V4L2_CID_BASE)
    setControl(seninf, control, false, true, true);

  std::unique_ptr<std::string, std::function<void(std::string*)>> debugMsg(
    new std::string, [](auto&& ptr) {
      LOGD_P("configSensor", "%s", ptr->c_str());
      delete ptr; });

  auto continueIfSetFormartFailed = [&](uint32_t padNumber, auto&& subdev,
                                        auto&& format) {
    CAM_TRACE_NAME((std::string("setFormat ") + subdev->getName()).c_str());
    format.pad = padNumber;
    status = setFormat(subdev, format, debugMsg.get());
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE_P("configSensor", "setFormat to %s failed", subdev->getName());
      return true;
    }
    return false;
  };

  // set format (sensor, seninf)
  if (sensorInfo.sensorMode == NORMAL &&
      (engineType == EngineType::RAW ||
       engineType == EngineType::CAMSV) &&
      bypassSet == false) {
    // Sensor driver needs to be setup link before set format in order to
    // retrieve correct seninf-sensor relation
    {  // link sensor -> seninf
      auto pipeStream = find(pipeline.getEngineType());
      const CamsysTopology camsysTopology =
          buildCamsysTopology(*sensorPipe, *pipeStream, channelId);
      if (mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.sensor,
                                 camsysTopology.seninf, camsysTopology) < 0) {
        LOGE("setup link %s->%s failed", sensor->getName(), seninf->getName());
      }
    }
    /**
     * sensor seamless support scenarios
     * the support list needs to be set befor sensor mode work correctly.
     */
    setSensorSeamlessScenarios(sensor, sensorInfo.seamlessScenarios);

    // sensor
    if (sensorInfo.sensorMode == NORMAL) {
      if (continueIfSetFormartFailed(0, sensor, format))
        return status;
    }

    // set current sensor mode
    sensorPipe->sensorModeInfo_.first.store(sensorInfo.sensorScenario,
        std::memory_order_release);
    {
      std::lock_guard _l(sensorPipe->seamlessGroupLock_);
      sensorPipe->seamlessGroup_ = sensorInfo.seamlessScenarios;
    }
  }

  if (bypassSet == false) {
    // seninf
    if (continueIfSetFormartFailed(0, seninf, format))
      return status;
  }

  // update format for meta channels
  setMetaSize(channelId, sensorInfo, format);

  if (continueIfSetFormartFailed(channelId, seninf, format))
    return status;

  return status;
}

/**
 * Config isp pipeline
 *
 * @param[in] format: subdev format from sensor
 * @param[in] pipeline: pipeline deployment with configuration param
 * @param[in] requestFd: to align with specific frame request
 * @param[in] m2m: whether is m2m or not
 * @param[out] configureStatus: CamsysDeployment config result feedback code
 * @return status code
 */
int32_t PipeMgr::configPipeline(struct v4l2_subdev_format& format,
                                PipelineDeployment& pipeline,
                                int32_t requestFd,
                                bool m2m,
                                PipelineDeployStatus& configureStatus) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct mtk_cam_resource_v2 camsysResourceV2;
  // initialize hardware engine resource configuration
  camsysResourceV2.raw_res =
    ISPVersionAdaptor::toISP(pipeline.getRawResourceV2());
  const auto& rawResourceV2(camsysResourceV2.raw_res);
  auto& sensorResourceV2(camsysResourceV2.sensor_res);

  // bypass sensor-only configuration
  if (pipeline.getStreamInfo().size() <= 0)
    return status;

  const uint32_t pipelineSchema = pipeline.getPipelineSchema();
  const auto sensorId = isp7::SensorId(pipeline.getSensorId());
  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  const auto sensor = sensorPipe->getSensor();
  const auto seninf = sensorPipe->getSensorInterface();
  const EngineType engineType = pipeline.getEngineType();
  const ChannelId channelId = pipeline.getChannelId();
  bool bypassSet =
      (channelId >= CHANNEL_ID_PDAF_START && channelId < CHANNEL_ID_PDAF_END) ||
      (channelId == CHANNEL_ID_FLICKER)
          ? true
          : false;
  // choose a spare PipeStream that has a Camsys pipeline set internally.
  // if a spare PipeStream exists, pairs it with the respective SensorPipe
  // that maps to a sensor-to-seninf pair, accordingly.

  // bind a pipestream for the one willing to use
  auto pipeStream =
    bind(isp7::SensorId(sensorId), pipelineSchema, channelId, engineType,
         pipeline.getKernelWorkingBufferSize(),
         pipeline.rawResourceV2_.slb_size, requestFd);
  if (UNLIKELY(!pipeStream)) {
    dumpSparePipeStreams();
    dumpBoundPipeStreams();
    CAM_ULOGM_ASSERT(pipeStream, "bind SensorPipe(%d) with pipelineSchema(0x%X)"
      " to PipeStream failed using channelId(%d) / engine(%s)", sensorId,
      pipelineSchema, channelId, StringProvider::toString(engineType).c_str());
  }

  // NOTE: force request fd to -1 if not streaming on
  const auto engine = pipeStream->getEngine();
  if (!pipeStream->isActive()) {
    LOGW("pipeStream(%s) is not active, force request fd to -1",
      engine->getName());
    requestFd = -1;
  }

  // It's not allowed for `IDLE` pipestream bound to streaming sensor
  // Note: It might be the case that user doesn't consider PD superset
  if (pipeStream->isIdle()) {
    std::lock_guard<std::mutex> _l(sensorPipe->stateLock_);
    const auto state = sensorPipe->state_;
    CAM_ULOGM_ASSERT(state != SensorPipe::State::STREAM_ON &&
                     state != SensorPipe::State::STREAM_ON_WITH_FRAME,
      "Attempt to bind engine(%s) with state(IDLE/INIT) to SensorPipe(%d), "
      "which is still streaming.", engine->getName(), sensorId);
  }

  // set bound PipeStream to SensorPipe
  sensorPipe->setBoundPipeStream(channelId, pipeStream);
  if (pipeStream->isSwitching()) {
    if (channelId == CHANNEL_ID_IMG0) {
      auto listener =
        std::make_unique<SensorPipe::EventAvailableListenerImpl>(
        *(sensorPipe.get()));
      pipeStream->appendEventAvailableListener(std::move(listener));
      pipeStream->appendSwitchNumber();

      // if sensorPipe is not in active status but pipeStream is switching.
      // It is the case that sensorPipe launch first time, and try to seize
      // pipeStream on first frame
      // we set flag to tell sensorPipe to bypass checking when start
      {
        std::lock_guard<std::mutex> _l(sensorPipe->stateLock_);
        if (sensorPipe->state_ != SensorPipe::State::STREAM_ON &&
            sensorPipe->state_ != SensorPipe::State::STREAM_ON_WITH_FRAME) {
          sensorPipe->isFirstLaunchAndSwitching_ = true;
          LOGD("engine(%s) is already ACTIVE while sensorId(%u) "
            "is in the first launch", engine->getName(), sensorId);
        }
      }
    }

    // raw switch set pipestream, except first launch dequeHelper is null
    // after main pipe stream append, deque loop can resume
    if (sensorPipe->dequeHelper_) {
      sensorPipe->dequeHelper_->setPipeStream(channelId, pipeStream);
      if (channelId == CHANNEL_ID_IMG0) {
        sensorPipe->dequeHelper_->startDequeLoop();
        sensorPipe->dequeHelper_->waitIsRunning(true);
      }
    }
  }
  pipeStream->switching(false);

  // generate Camsys topology set
  const CamsysTopology camsysTopology =
      buildCamsysTopology(*sensorPipe, *pipeStream, channelId);

  auto isLinkError = [&](int32_t status, const char* logPrefix,
                         const auto& source, const auto& sink) {
    if (status < 0) {
      LOGE("%s link %*s->%*s failed", logPrefix,
           static_cast<int>(source.length()), source.data(),
           static_cast<int>(sink.length()), sink.data());
      configureStatus.insert(std::make_pair(sensorId, status));
      return true;
    }

    DLOGD("%s link %*s->%*s", logPrefix, source.length(), source.data(),
         sink.length(), sink.data());

    return false;
  };

  // sensor -> seninf
  auto& sensorInfo = pipeline.getSensorInfo();
  if (sensorInfo.sensorMode == NORMAL && bypassSet == false) {
    status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.sensor,
                                    camsysTopology.seninf, camsysTopology);
    if (isLinkError(status, "setup", camsysTopology.sensor,
                    camsysTopology.seninf))
      return status;
  }

  // according to camsys driver's protocol,
  // both maximum exposure number and exposure number must be greater than 0
  // NOTE: 2DOL is merged by external ISP and the exposure count reported by
  //       the sensor driver becomes 1 instead of 2. No need to check it
  //       for such scenario.
  const bool isExternalIsp =
    (pipeline.getPipelineSchema() & PipelineSchema::EXTERNAL_ISP)
    == PipelineSchema::EXTERNAL_ISP;
  if (!isExternalIsp && engineType == EngineType::RAW &&
      SceneUtil::isNormalScene(rawResourceV2.scen)) {
    const auto& normal(rawResourceV2.scen.scen.normal);
    if (UNLIKELY(normal.max_exp_num == 0 || normal.exp_num == 0)) {
      LOGE("Get 0 for max_exp_num or exp_num under Normal Scene for "
           "sensorId(%d) {%s}",
            sensorId, StringProvider::toString(rawResourceV2.scen).c_str());
      CAM_ULOGM_ASSERT(false,
        "Get 0 for max_exp_num or exp_num under Normal Scene for "
        "sensorId(%d) {%s}",
         sensorId, StringProvider::toString(rawResourceV2.scen).c_str());
    }
  }

  // seninf -> engine link setup only happens when camsys is configurable
  // Note: link setup should not happen under ODT scenario
  if (!SceneUtil::isODT(rawResourceV2.scen)) {
    DLOGD("setup link seninf->%s",
          engineType == EngineType::RAW
              ? "raw"
              : engineType == EngineType::CAMSV ? "camsv" : "mraw");
    const auto& engine__(engineType == EngineType::RAW
                            ? camsysTopology.rawTopology.engine
                            : camsysTopology.camsvTopology.engine);
    if (engineType == EngineType::RAW) {
      status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.seninf,
                                      engine__, camsysTopology);
    } else if (engineType == EngineType::CAMSV) {
      status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.seninf,
                                      engine__, camsysTopology);
    } else if (engineType == EngineType::MRAW) {
      status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.seninf,
                                      engine__, camsysTopology);
    } else {
      CAM_ULOGM_ASSERT(0, "unsupported engineType(%s)",
                      StringProvider::toString(engineType).c_str());
    }
  }

  // get sensor's static information
  // NOTE: CAMSYS driver need to configure the hardware in
  // the worst-case configuration before streaming on.
  auto[ scenarioId, fps, vblank, hblank,
        pixelRate, custPixelRate, grabWindowWidth, grabWindowHeight ] =
      sensorPipe->getSensorStaticInformation(
        sensorInfo.worstSensorScenario != SENSOR_SCENARIO_ID_NONE ?
        sensorInfo.worstSensorScenario :
        sensorInfo.sensorScenario,
        status);
  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("get sensor static information failed(%d)", status);
    configureStatus.insert(std::make_pair(sensorId, status));
    return status;
  }

  // get and set sensor hblank/vblank/fps
  SensorControl control;
  if (sensorInfo.sensorMode == NORMAL && engineType == EngineType::RAW) {
    // We execute setFormat with `TRY` with desired sensor mode on purpose
    // before getFrameIntervals, since it can only retrieve `TRY` results.
    {
      struct v4l2_subdev_format tryFmt = format;
      tryFmt.pad = 0;
      tryFmt.which = V4L2_SUBDEV_FORMAT_TRY;
      std::string str;
      status = setFormat(sensor, tryFmt, &str);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGW("setFormat(TRY) to %s failed", sensor->getName());
      }
      DLOGD("tryFormat before getFrameIntervals %s", str.c_str());
    }

    struct v4l2_subdev_frame_interval frameInterval;
    status = getFrameIntervals(sensor, frameInterval);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("getFrameIntervals(%d) failed", status);
      configureStatus.insert(std::make_pair(sensorId, status));
      return status;
    }

    // initialize sensor resource configuration
    sensorResourceV2.interval = frameInterval.interval;
    sensorResourceV2.hblank = hblank;
    sensorResourceV2.vblank = vblank;
    sensorResourceV2.pixel_rate =
      custPixelRate == 0 ? pixelRate : custPixelRate;
    sensorResourceV2.no_bufferd_prate_calc =
      custPixelRate == 0 ? 0 : 1;
    sensorResourceV2.pattern =
      sensorInfo.sensorRawFmt == NSCam::SENSOR_RAW_4CELL
          ? mtk_cam_data_pattern::MTK_CAM_PATTERN_4CELL
          : mtk_cam_data_pattern::MTK_CAM_PATTERN_BAYER;
  }

  if (engineType == EngineType::RAW)
    sensorPipe->setIsEnableHWDebug(sensorInfo.isEnableHWDebug);

  // set format (engine)
  // NOTE: 1. format negotiation happens here
  //       2. When sensor seamless switch happens, camsys driver will help
  //          update this mbus code and size (for raw engine pad 0) to seninf
  format.pad = 0;
  status = setFormat(engine, format);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("set format to engine(%s) failed, please check resource plan",
         engine->getName());
    configureStatus.insert(std::make_pair(sensorId, status));
    return status;
  }

  if (engineType == EngineType::RAW) {
    batchBufferAmount_[sensorId][channelId] = sensorInfo.batchNum;

    // to avoid modifiy the seninf's source pad format, which is used for
    // format negotiation,
    // sensor scenario's grab window width and height are being substituted for
    // its width and height.
    sensorResourceV2.width  = grabWindowWidth;
    sensorResourceV2.height = grabWindowHeight;
    sensorResourceV2.code   = format.format.code;

    printResourceV2(PipeMgr::CONFIGURE, PipeMgr::USER_SETTING,
                    pipeStream->getEngine()->getName(), sensorId,
                    sensorInfo.sensorScenario, sensorInfo.worstSensorScenario,
                    camsysResourceV2, requestFd);

    struct v4l2_ext_control ext_ctrl {
      .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC,
      .size = sizeof(camsysResourceV2),
      .ptr = &camsysResourceV2
    };

    {
      CAM_TRACE_NAME("rawResourceCalc");
      status = setControl(pipeStream->getEngine(), &ext_ctrl, requestFd);
      CAM_ULOGM_ASSERT(status == NSCam::toLiteral(EPipeMgr::NO_ERROR),
                       "Configure(normal) resource calculation fail, "
                       "setControl(%s).",
                       StringProvider::toString(ext_ctrl.id).c_str());
    }

    printResourceV2(PipeMgr::CONFIGURE, PipeMgr::DRIVER_REPORT,
                    pipeStream->getEngine()->getName(), sensorId,
                    sensorInfo.sensorScenario, sensorInfo.worstSensorScenario,
                    camsysResourceV2, requestFd);
    // save mtk_cam_scen
    sensorPipe->setScenario(rawResourceV2.scen);
    if (requestFd != -1) {
      const auto prevCfgFd_sp = sensorPipe->setValidFd(requestFd);
      const auto prevCfgFd_ps = pipeStream->setValidFd(requestFd);
      CAM_ULOGM_ASSERT((prevCfgFd_sp == -1) && (prevCfgFd_ps == -1),
        "Consecutive positive RequestFd happens, which implies consecutive "
        "configuration might happen without enque() in between. "
        "(SensorPipe(%d)'s Fd:%d PipeStream(%s)'s Fd:%d)", sensorId,
        prevCfgFd_sp, pipeStream->getEngine()->getName(), prevCfgFd_ps);
    }
  }

  // detect whether sensorMode has changed during streaming (requestFd != -1)
  if (engineType == EngineType::RAW && requestFd != -1) {
    const auto curSensorMode =
        sensorPipe->sensorModeInfo_.first.load(std::memory_order_acquire);
    if (curSensorMode != sensorInfo.sensorScenario)
      sensorPipe->sensorModeInfo_.second.store(sensorInfo.sensorScenario,
          std::memory_order_release);
  }

  // HSF Control
  if (engineType == EngineType::RAW) {
    control.id = V4L2_CID_MTK_CAM_HSF_EN;
    control.value = sensorInfo.hsf_en;
    status = setControl(pipeStream->getEngine(), control, false, true, true);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("set V4L2_CID_MTK_CAM_HSF_EN:%" PRId64 " failed", control.value);
      configureStatus.insert(std::make_pair(sensorId, status));
      return status;
    }
  }

  // update core input size
  const auto binSwitch(rawResourceV2.bin);
  NSCam::MSize coreInputSize;
  if (bypassSet == false) {
    if (binSwitch == BIN_ON || binSwitch == CBN_2X2_ON) {
      coreInputSize.w = format.format.width >> 1;
      coreInputSize.h = format.format.height >> 1;
    } else if (binSwitch == CBN_3X3_ON) {
      coreInputSize.w = format.format.width / 3 & ~1;
      coreInputSize.h = format.format.height / 3 & ~1;
    } else if (binSwitch == CBN_4X4_ON) {
      coreInputSize.w = format.format.width >> 2;
      coreInputSize.h = format.format.height >> 2;
    } else {
      coreInputSize.w = format.format.width;
      coreInputSize.h = format.format.height;
    }
    coreInputSizePool_[sensorId] = coreInputSize;
  }
  LOGD("update core input size: pool size(%zu)", coreInputSizePool_.size());

  // stream outputs
  int nodeCount = 0;
  for (const auto& info : pipeline.getStreamInfo()) {
    auto bufferPool = pipeStream->getBufferPool(info.nodeId);

    CAM_ULOGM_ASSERT(bufferPool,
                     "[%s] invalid buffer pool of node(%s), please check it",
                     pipeStream->getEngine()->getName(),
                     StringProvider::toString(info.nodeId).c_str());

    std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);

    // create stream info
    bufferPool->streamInfo = std::move(std::make_shared<StreamInfo>(info));
    if (bufferPool->streamInfo->pool.bufNum > MAX_BUF_NUM) {
      LOGW("[%s] Set buffer num to %u, which is greater than %d. "
           "Force it to %d.",
            StringProvider::toString(info.nodeId).c_str(),
            bufferPool->streamInfo->pool.bufNum,
            MAX_BUF_NUM, MAX_BUF_NUM);
      bufferPool->streamInfo->pool.bufNum = MAX_BUF_NUM;
    }

    LOGD("configure node(%s)", StringProvider::toString(info.nodeId).c_str());

    // raw topology
    const auto& rawTopology(camsysTopology.rawTopology);

    switch (info.nodeId) {
      // images
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_PURE_RAW:
      case NODE_ID_SVIMGO_1:
      case NODE_ID_SVIMGO_2:
      case NODE_ID_RAWI_2:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_DRZB2NO_1:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3: {
        nodeCount++;
        V4L2Format streamFormat;

        // raw engine's source pad
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        auto streamEntity = pipeStream->getStream(info.nodeId);

        status = setFormat(engine, format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }

        // sink pad (input of node)
        // query capability
        // queryCapability(streamEntity);
        // query format
        // queryFormat(info.nodeId);

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(format.format.width);
        streamFormat.SetHeight(format.format.height);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(format.format.width * format.format.height,
                                  0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat != eImgFmt_UNKNOWN)
          streamFormat.SetPixelFormat(pixelFormat);

        status = setFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] set format failed",
               StringProvider::toString(info.nodeId).c_str());
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }
        // setup buffer
        if (info.pool.bufNum > 0) {
          // keep size image for buffer dump
          bufferPool->streamInfo->sizeImage = streamFormat.SizeImage(0);
        }
        break;
      }
      // statistics
      case NODE_ID_META_STATS_CFG:
      case NODE_ID_META_STATS_0:
      case NODE_ID_META_STATS_1:
      case NODE_ID_EXTMETA_STATS_0: {
        // set pad format
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        status = setFormat(engine, format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] set pad format failed",
               StringProvider::toString(info.nodeId).c_str());
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }

        auto streamEntity = pipeStream->getStream(info.nodeId);
        V4L2Format streamFormat;
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetSizeImage(format.format.width * format.format.height,
                                  0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);
        if (pixelFormat != eImgFmt_UNKNOWN)
          streamFormat.SetPixelFormat(pixelFormat);

        status = setFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] set format failed",
               StringProvider::toString(info.nodeId).c_str());
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (isEnableBufferDump(pipeStream->getEngineType()) &&
              mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            bufferPool->streamInfo->sizeImage = metaCfgFmt->buffersize;
            // PDE: require both meta_cfg/meta_out0
          }
        }
        break;
      }
      case NODE_ID_EXTMETA_STATS_1:
      case NODE_ID_EXTMETA_STATS_2: {
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (isEnableBufferDump(pipeStream->getEngineType()) &&
              mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            bufferPool->streamInfo->sizeImage = metaCfgFmt->buffersize;
            // PDE: require both meta_cfg/meta_out0
          }
        }
        break;
      }
      // image
      case NODE_ID_SV_MAIN_STREAM:
      case NODE_ID_SV_EXT_STREAM: {
        nodeCount++;
        V4L2Format streamFormat;

        auto streamEntity = pipeStream->getStream(info.nodeId);

        format.pad = getSvPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.code =
            getSensorMbusCode(sensorInfo.sensorScenario, sensorId);
        format.format.field = V4L2_FIELD_NONE;
        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }

        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat != eImgFmt_UNKNOWN)
          streamFormat.SetPixelFormat(pixelFormat);

        status = setFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] set format failed",
               StringProvider::toString(info.nodeId).c_str());
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }

        // setup buffer
        if (info.pool.bufNum > 0) {
          // keep size image for buffer dump
          bufferPool->streamInfo->sizeImage = streamFormat.SizeImage(0);
        }
        break;
      }
      case NODE_ID_MRAW_META_STATS_CFG:
      case NODE_ID_MRAW_META_STATS_0: {
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (isEnableBufferDump(pipeStream->getEngineType()) &&
              mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            bufferPool->streamInfo->sizeImage = metaCfgFmt->buffersize;
          }
        }
        break;
      }
      default: {
        LOGD("Node(%s) is not supported",
             StringProvider::toString(info.nodeId).c_str());
        break;
      }
    }
  }

  // Check some specific nodes is configured, if not, reset it's
  // v4l2 buffer num to default
  if (engineType == EngineType::RAW) {
    const std::vector<StreamInfo>& streamInfos = pipeline.getStreamInfo();
    for (NodeId nodeId : resetBufNumNodes) {
      auto it = std::find_if(streamInfos.begin(), streamInfos.end(),
                      [=](const StreamInfo& x) {return x.nodeId == nodeId;});
      if (it == streamInfos.end()) {
        auto bufferPool = pipeStream->getBufferPool(nodeId);
        CAM_ULOGM_ASSERT(bufferPool,
                        "[%s] invalid buffer pool of node(%s), please check it",
                        pipeStream->getEngine()->getName(),
                        StringProvider::toString(nodeId).c_str());
        std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);
        if (bufferPool->streamInfo)
          bufferPool->streamInfo->pool.bufNum = DEFAULT_BUF_NUM;
      }
    }
  }

  if (nodeCount == 0)
    LOGW("no stream node config for sensor:%d", sensorId);

  return status;
}

/**
 * Stream on all dma nodes for specific pipestream.
 *
 * @param[in]: pipeStream to stream on
 * @return status code
 */
int32_t PipeMgr::streamOn(std::shared_ptr<PipeStream> pipeStream) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::string stramonnodes = "node: ";

  auto pipielineSet = pipeStream->getPipelineSet();
  const std::string_view engineName(pipeStream->getEngine()->getName());
  for (auto item : pipielineSet) {
    const std::string_view entityName(item.second->getName());
    // since subdevice has no video buffer
    if (engineName == entityName)
      continue;

    std::shared_ptr<V4L2VideoNode> videoNode;
    struct media_entity_desc entityDesc;
    auto stream = item.second;

    stream->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
    stream->getEntityDesc(entityDesc);

    stramonnodes = stramonnodes + "|" + videoNode->Name();
    stramonnodes = stramonnodes + "[" + entityDesc.name + "]";

    std::string::size_type i = stramonnodes.find("/dev/video");
    if (LIKELY(i != std::string::npos))
      stramonnodes.erase(i, 10);

    auto nodeId = pipeStream->toNodeId(item.first);
    auto bufferPool = pipeStream->getBufferPool(nodeId);
    CAM_ULOGM_ASSERT(bufferPool,
                     "[%s] invalid buffer pool of node(%s=%d), please check it",
                     pipeStream->getEngine()->getName(),
                     StringProvider::toString(nodeId).c_str(), nodeId);

    if (!pipeStream->isBufSetup()) {
      status = setupBuffer(
        *videoNode, entityDesc, V4L2_MEMORY_DMABUF, *bufferPool.get());
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        return status;
      }
    }

    if (pipeStream->isIdle()) {
      // set video node to buffer pool
      {
        std::lock_guard<std::mutex> _l(bufferPool->videoNodeLock);
        bufferPool->videoNode = videoNode;
      }
    }

    status = streamOn(*videoNode, entityDesc);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      return status;
  }

  LOGD("%s requestBuf(%d)",
       stramonnodes.c_str(), !pipeStream->isBufSetup());
  pipeStream->updateBufSetupStatus(true);

  return status;
}

/**
 * Start streaming of a pipeline
 *
 * @param[in] sensorId: the pipeline sensor id to start streaming
 * @return status code
 */
int32_t PipeMgr::start(uint32_t sensorId, ChannelId channelId) {
  CAM_TRACE_NAME("PipeMgr.start");

  std::lock_guard<std::mutex> _l(lock_);

  std::shared_ptr<IPipelineDeployment> pipeline =
      getPipeline(sensorId, channelId);
  if (!pipeline) {
    LOGE("%s pipeline %d with channlId %d doesn't exist", __FUNCTION__,
         sensorId, channelId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto pipeStream = find(isp7::SensorId(sensorId), channelId);
  if (!pipeStream) {
    LOGE("cannot find PipeStream with sensorId(%u) channelId(%d)", sensorId,
         channelId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto sensorPipe = sensorPipes_.at(pipemgr::isp7::SensorId(sensorId));

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  auto engine = pipeStream->getEngine();
  if (pipeStream->isActive()) {
    // return anyway if is ACTIVE
    if (sensorPipe->isFirstLaunchAndSwitching_) {
      LOGW("engine(%s) is already ACTIVE while sensorId(%u) "
        "is in the first launch", engine->getName(), sensorId);
      return NSCam::toLiteral(EPipeMgr::NO_ERROR);
    } else {
      LOGE("engine(%s) with sensorId(%u) is already ACTIVE",
        engine->getName(), sensorId);
      return NSCam::toLiteral(EPipeMgr::ERROR);
    }
  }
  if (pipeStream->isSuspend()) {
    LOGW("engine(%s) with sensorId(%u) is SUSPEND", engine->getName(),
          sensorId);
    // All setting are supposed to be clear after streamOff, therefore,
    // we send kernel working buffer to camsys again when resume.
    if (pipeline->getEngineType() == EngineType::RAW) {
      int32_t fd = pipeStream->getKernelWorkingBufferFd();

      if (fd != -1) {
        std::lock_guard<std::mutex> _l(kernelWorkingBufferLock_);

        // Make sure kernel working buffer is same as the one before suspend
        if (!kernelWorkingBuffers_.count(isp7::SensorId(sensorId))) {
          dumpKernelWorkingBuffersLocked();
          CAM_ULOGM_ASSERT(false, "sensor(%u) has no kernel working buffer",
                           sensorId);
        }
        auto& [buf, isBinding] =
          kernelWorkingBuffers_.at(isp7::SensorId(sensorId));
        CAM_ULOGM_ASSERT(isBinding,
                         "sensor(%u)'s kernel working buffer is not at binding "
                         "state when resume", sensorId);
        CAM_ULOGM_ASSERT(buf->getFD() == fd,
                         "sensor(%u) get kernel working buffer fd(%d) when "
                         "resume but it should be fd(%d)", sensorId, fd,
                         buf->getFD());
        pipeStream->updateKernelWorkingBuffer(buf, -1);
      } else {
        pipeStream->updateKernelWorkingBuffer(nullptr, -1);
      }
    }
  }

  // subscribe events and start event thread
  LOGD("sensorId(%u) engine(%s) register event %s",
    sensorId, engine->getName(),
    channelId == CHANNEL_ID_IMG0 ? "and start event thread" : "");

  std::shared_ptr<V4L2Device> subDevice;
  struct media_entity_desc entityDesc;
  engine->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  engine->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(engine, "get engine(%s) failed", engine->getName());

  if (pipeline->getEngineType() == EngineType::RAW ||
      pipeline->getEngineType() == EngineType::CAMSV)
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_EOS);

  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_FRAME_SYNC);
  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_DRAINED);
  if (pipeline->getEngineType() == EngineType::RAW) {
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_DUMPED);
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_ERROR);
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_ESD_RECOVERY);

    // external ISP event
    if ((pipeline->getPipelineSchema() & PipelineSchema::EXTERNAL_ISP)
        == PipelineSchema::EXTERNAL_ISP) {
      subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_SENSOR_TRIGGER);
      subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_EXTISP_CAMSYS_READY);
    }
  }

  std::string stramonnodes = "node: ";

  // start all nodes
  streamOn(pipeStream);

  // start event thread
  if (channelId == CHANNEL_ID_IMG0)
    pipeStream->startEventLoop();

  pipeStream->transitState(PipeStream::State::ACTIVE);

  return status;
}

/**
 * Stream off all dma nodes for specific pipestream.
 *
 * @param[in]: pipeStream to stream off
 * @release[in]: release buffer or not
 * @return status code
 */
int32_t PipeMgr::streamOff(std::shared_ptr<PipeStream> pipeStream,
                           bool release) {
  DLOGD("%s +", __FUNCTION__);

  CAM_TRACE_NAME("PipeMgr.streamOff");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  auto pipielineSet = pipeStream->getPipelineSet();
  const std::string_view engineName(pipeStream->getEngine()->getName());
  std::string stramonnodes = "node: ";

  for (auto item : pipielineSet) {
    const std::string_view entityName(item.second->getName());
    // since subdevice has no video buffer
    if (engineName == entityName)
      continue;

    std::shared_ptr<V4L2VideoNode> videoNode;
    struct media_entity_desc entityDesc;
    auto stream = item.second;

    stream->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
    stream->getEntityDesc(entityDesc);

    stramonnodes = stramonnodes + "|" + videoNode->Name();
    stramonnodes = stramonnodes + "[" + entityDesc.name + "]";

    std::string::size_type i = stramonnodes.find("/dev/video");
    if (LIKELY(i != std::string::npos))
      stramonnodes.erase(i, 10);

    status = streamOff(*videoNode, entityDesc);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      return status;

    // NOTE: release buffer for non-suspend use case
    if (release) {
      status = releaseBuffer(*videoNode, entityDesc, V4L2_MEMORY_DMABUF);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;
    }
  }

  LOGD("%s releasebuffer(%d)", stramonnodes.c_str(), release);
  DLOGD("%s -", __FUNCTION__);
  pipeStream->updateBufSetupStatus(!release);

  return status;
}

/**
 * Stop streaming of a pipeline
 *
 * @param[in] sensorId: the pipeline sensor id
 * @return status code
 */
int32_t PipeMgr::stop(uint32_t sensorId,
                      ChannelId channelId,
                      StopPhase phase,
                      StopOption opt) {
  CAM_TRACE_NAME("PipeMgr.stop");

  DLOGD("%s +", __FUNCTION__);

  auto pipeStream = find(isp7::SensorId(sensorId), channelId);
  if (!pipeStream) {
    LOGE("cannot find PipeStream with sensorId(%u) channelId(%d)", sensorId,
         channelId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  if (!pipeStream->isActive()) {
    LOGW("PipeStream with sensorId(%u) is already IDLE", sensorId);
    // We shound not return here, else sensorPipes operated by the follow flows
    // will not release the buffers.
    // 1. stop(release=false) 2. stop(release=true)
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  if (phase == SP_STREAM_OFF) {
    // SP_STREAM_OFF stage, release indicates release/detach buffer.
    bool release = (opt == StopOption::KEEP_LINK_ONLY) ||
                   (opt == StopOption::RELEASE_ALL);
    streamOff(pipeStream, release);

    // stop event thread
    if (channelId == CHANNEL_ID_IMG0)
      pipeStream->stopEventLoop();
  }

  if (phase == SP_STATE_TRANSITION) {
    if (opt == StopOption::RELEASE_ALL)
      pipeStream->transitState(PipeStream::State::IDLE);
    else
      pipeStream->transitState(PipeStream::State::SUSPEND);
  }

  // NOTE: unbind PipeStream for non-suspend use case
  if (phase == SP_UNBIND && opt == StopOption::RELEASE_ALL) {
    std::lock_guard<std::mutex> _l(lock_);
    if (!unbind(isp7::SensorId(sensorId),
                channelId,
                pipeStream->getEngineType()))
      return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  DLOGD("%s -", __FUNCTION__);

  return status;
}

/**
 * Start streaming of a raw pipe
 *
 * @param[in] rawPipeId: the pipeline raw pipe id to start streaming
 * @return status code
 */
int32_t PipeMgr::startRawPipe(uint32_t rawPipeId) {
  std::lock_guard<std::mutex> _l(lock_);
  std::shared_ptr<IPipelineDeployment> pipeline = getM2mPipeline(rawPipeId);
  if (!pipeline) {
    LOGE("%s pipeline with mid %d doesn't exist", __FUNCTION__, rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto pipeStream = find(rawPipeId);
  if (!pipeStream) {
    LOGE("cannot find PipeStream with rawPipeId(%u)", rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  if (pipeStream->isActive()) {
    LOGE("PipeStream with rawPipeId(%u) is already ACTIVE, switching:%d",
         rawPipeId, pipeStream->isSwitching() ? 1 : 0);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }
  if (pipeStream->isSuspend()) {
    LOGW("PipeStream with rawPipeId(%u) is SUSPEND", rawPipeId);
  }

  // subscribe events
  auto engine = pipeStream->getEngine();
  LOGD("rawPipeId(%u) engine(%s)", rawPipeId, engine->getName());

  std::shared_ptr<V4L2Device> subDevice;
  struct media_entity_desc entityDesc;
  engine->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  engine->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(engine, "get engine(%s) failed", engine->getName());

  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_FRAME_SYNC);
  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_DRAINED);
  if (pipeline->getEngineType() == EngineType::RAW ||
      pipeline->getEngineType() == EngineType::CAMSV)
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_EOS);
  if (pipeline->getEngineType() == EngineType::RAW) {
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_DUMPED);
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_ERROR);
  }

  std::string stramonnodes = "node: ";

  // start all nodes
  streamOn(pipeStream);

  // start event thread
  pipeStream->startEventLoop();

  pipeStream->transitState(PipeStream::State::ACTIVE);
  return status;
}

/**
 * Stop streaming of a raw pipe
 *
 * @param[in] rawPipeId: the pipeline raw pipe id to stop streaming
 * @return status code
 */
int32_t PipeMgr::stopRawPipe(uint32_t rawPipeId, StopPhase phase,
                             StopOption opt) {
  std::lock_guard<std::mutex> _l(lock_);

  auto pipeStream = find(rawPipeId);
  if (!pipeStream) {
    LOGE("cannot find PipeStream with rawPipeId(%u)", rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  if (!pipeStream->isActive()) {
    LOGW("PipeStream with rawPipeId(%u) is already IDLE", rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  if (phase == SP_STREAM_OFF) {
    bool release = (opt == StopOption::KEEP_LINK_ONLY) ||
                   (opt == StopOption::RELEASE_ALL);
    streamOff(pipeStream, release);
    pipeStream->stopEventLoop();
  }

  // NOTE: unbind PipeStream for non-suspend use case
  if (phase == SP_UNBIND) {
    if (opt == StopOption::RELEASE_ALL) {
      pipeStream->transitState(PipeStream::State::IDLE);
      if (!unbind(rawPipeId))
        return NSCam::toLiteral(EPipeMgr::ERROR);
    } else {
      pipeStream->transitState(PipeStream::State::SUSPEND);
    }
  }
  return status;
}

/**
 * Retrieve the buffer type of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity)
 * @return the buffer type
 */
enum v4l2_buf_type PipeMgr::getBufType(SharedMediaEntity videoDevEntity) {
  std::shared_ptr<V4L2VideoNode> videoNode;

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");

  LOGV("%s buf type=%d", __FUNCTION__, videoNode->GetBufferType());
  return videoNode->GetBufferType();
}

/**
 * Convert sensor scenario to mbus code
 * Sensor scenario is encoded in mbus code bit[19:16].
 * Query all sensor supported mbus code and select with equal scenario bit.
 *
 * @param[in] sensorScenario: sensor scenario
 * @return mapped sensor mbus code
 */
int32_t PipeMgr::getSensorMbusCode(uint32_t sensorScenario, uint32_t sensorId) {
  int32_t mbusCode = -1;
  std::vector<uint32_t> mbusFormats =
    querySensorFormat(sensorId, SENSOR_RAW_PIPELINE);

  DLOGD("sensorScenario(%d)", sensorScenario);
  for (auto& mbus : mbusFormats) {
    uint32_t sceneChecker = (mbus >> 16) & 0xFF;
    if (sceneChecker == sensorScenario) {
      mbusCode = mbus;
      DLOGD("sensorScenario mbus code(0x%x)", mbusCode);
      break;
    }
  }

  if (mbusCode == -1)
    LOGW("sensorId(%u) no mbus code match current sensorScenario(%u)",
          sensorId, sensorScenario);

  return mbusCode;
}

/**
 * update format after do set/try format for sensor sub-device
 * for meta channels, meta size is used rather than sensor resolution
 */
int32_t PipeMgr::setMetaSize(const ChannelId& id,
                             const SensorInfo& info,
                             struct v4l2_subdev_format& format) {
  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  if ((id >= CHANNEL_ID_PDAF_START && id < CHANNEL_ID_PDAF_END) ||
      (id == CHANNEL_ID_FLICKER)) {
    format.format.width = info.metaSize[id].w;
    format.format.height = info.metaSize[id].h;
  }

  DLOGD("wxh(%ux%u, 0x%08x) pad(%u) colorspace(%d)", format.format.width,
        format.format.height, format.format.code, format.pad,
        format.format.colorspace);

  return status;
}

/**
 * trigger CAMSYS driver to upate RAW resource
 *
 * @param[in] pipeStream: the PipeStream instance to be updated
 * @param[in] requestFd: v4l2 request id
 * @return status message
 */
int32_t PipeMgr::updateRawResource(PipeStream& pipeStream, int32_t requestFd) {
  if (pipeStream.getEngineType() != EngineType::RAW) {
    LOGE("cannot support non-RAW pipeline");
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  SensorControl control{.id = V4L2_CID_MTK_CAM_RAW_RESOURCE_UPDATE,
                        .value = 1,
                        .request_fd = requestFd};

  status = setControl(pipeStream.getEngine(), control, false, false, true);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
    LOGE("setControl failed: %s", StringProvider::toString(control.id).c_str());

  return status;
}

/**
 * Query current rawpipe HDR exposure configuration [seems not in use]
 *
 * @return exposure amount
 */
int32_t PipeMgr::rawpipeHdrExposureAmount(uint32_t rawPipeId) {
  return 0;
}

/**
 * Multiple exposure sensor control setting
 *
 * AE manager uses 10 exposures to present while sensor
 * only needs 5 exposures
 *
 * The mapping relationship is any consecutive ae set that shows
 * in ae_exposure_setting_table will be filled into mtk_hdr_ae
 * from longer to shorter exposure.
 *
 * For example:
 * AE manager has 3 exposure settings [0, 0, 0, 0, 88, 66, 44, 0, 0, 0]
 * means the sensor exposure order [88, 66, 44, 0, 0]
 *
 * @param[in] exposure: multiple exposure data
 * @param[in] requestFd: v4l2 request id
 * @param[in] fus_only: whether to write out processed RAW after FUS only
 * @return status code
 */
int32_t PipeMgr::setExposure(uint32_t sensorId,
                             PipeStream& pipeStream,
                             struct mtk_sensor_driver_control& setting,
                             const struct mtk_cam_scen& scen,
                             int32_t requestFd) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct v4l2_ext_control ext_ctrl;
  int32_t expAmount = 0;
  int32_t validSensorAe = 0;
  const auto &exposure(setting.exposure);
  const auto &whiteExposure(setting.white_exposure);

  if (UNLIKELY(exposure.cnt == 0)) {
    LOGW("no exposure");
    return status;
  }

  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  auto setSubdevControl = [&](auto&& subdev, auto& ext_ctrl,
                              int32_t requestFd) {
    std::shared_ptr<V4L2Subdevice> subDevice;
    subdev->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
    DLOGD("%s :subDevice->SetControl :%s with requestFd(%d)",
          subdev->getName(),
          StringProvider::toString((CtrlId)ext_ctrl.id).c_str(), requestFd);

    CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
    return subDevice->SetControl(&ext_ctrl, requestFd);
  };

  auto convertToMTKHdrAe = [](
    int expIndex,
    EMultiExposure exposureType,
    const ae_exposure_setting& exposure,
    const ae_exposure_setting& whiteExposure,
    int32_t& expAmount,
    mtk_hdr_ae& hdrExposure) {
      int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

      auto &destExposure(hdrExposure.exposure);
      auto &destGain(hdrExposure.gain);
      auto &destWhiteExposure(hdrExposure.w_exposure);
      auto &destWhiteGain(hdrExposure.w_gain);
      const auto exposureLine(exposure.exposure_line);
      const auto afeGain(exposure.afe_gain);
      const auto whiteExposureLine(whiteExposure.exposure_line);
      const auto whiteAfeGain(whiteExposure.afe_gain);

      switch (exposureType) {
        case EMultiExposure::L_EXPOSURE:
          destExposure.le_exposure = exposureLine;
          destGain.le_gain = afeGain;
          destWhiteExposure.le_exposure = whiteExposureLine;
          destWhiteGain.le_gain = whiteAfeGain;
          ++expAmount;
          break;
        case EMultiExposure::M_EXPOSURE:
          destExposure.me_exposure = exposure.exposure_line;
          destGain.me_gain = afeGain;
          destWhiteExposure.me_exposure = whiteExposureLine;
          destWhiteGain.me_gain = whiteAfeGain;
          ++expAmount;
          break;
        case EMultiExposure::S_EXPOSURE:
          destExposure.se_exposure = exposureLine;
          destGain.se_gain = afeGain;
          destWhiteExposure.se_exposure = whiteExposureLine;
          destWhiteGain.se_gain = whiteAfeGain;
          ++expAmount;
          break;
        case EMultiExposure::SS_EXPOSURE:
          destExposure.sse_exposure = exposureLine;
          destGain.sse_gain = afeGain;
          destWhiteExposure.sse_exposure = whiteExposureLine;
          destWhiteGain.sse_gain = whiteAfeGain;
          ++expAmount;
          break;
        case EMultiExposure::SSS_EXPOSURE:
          destExposure.ssse_exposure = exposureLine;
          destGain.ssse_gain = afeGain;
          destWhiteExposure.ssse_exposure = whiteExposureLine;
          destWhiteGain.ssse_gain = whiteAfeGain;
          ++expAmount;
          break;
        default:
          LOGE("Not defined multi-exposure order:%d", expIndex);
          status = NSCam::toLiteral(EPipeMgr::ERROR);
      }

      return status;
  };

  if (SceneUtil::isSlowMotion(scen)) {
    struct mtk_hdr_ae aeCtrl;
    uint32_t exp_cnt = setting.exposure.cnt;
    aeCtrl.req_id = setting.req_id;

    for (int expIndex = 0; expIndex < AE_EXP_MODE_MAX_T; ++expIndex) {
      if (exposure.table[expIndex].mode <= 0) {
        continue;
      }

      if (expAmount == exp_cnt)
        continue;

      expAmount++;

      if (validSensorAe + 1 > exposure.cnt)
        break;

      status = convertToMTKHdrAe(
        expIndex, EMultiExposure(validSensorAe),
        exposure.table[expIndex], whiteExposure.table[expIndex],
        expAmount, aeCtrl);

      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;

      ++validSensorAe;
    }

    if (validSensorAe == 0) {
      LOGD("no valid exposure");
      return status;
    }

    ext_ctrl.id = V4L2_CID_MTK_STAGGER_AE_CTRL;
    ext_ctrl.size = sizeof(aeCtrl);
    ext_ctrl.ptr = &aeCtrl;

    auto subDevEntity = sensorPipes_[isp7::SensorId(sensorId)]->getSensor();
    status = setSubdevControl(subDevEntity, ext_ctrl, requestFd);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("%s : SetControl :%s with exposure cluster failed error:%s",
          __FUNCTION__, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
          strerror(errno));
      return status;
    }
  } else if (SceneUtil::isMstream(scen) && requestFd != -1) {
    struct mtk_cam_mstream_exposure camAeCtrl;
    int expIdx = 0;
    uint32_t exp_cnt = setting.exposure.cnt;
    camAeCtrl.req_id = setting.req_id;

    if (UNLIKELY(exp_cnt != SceneUtil::sensorHdrExposureAmount(scen))) {
      LOGE("sensor exposure count and scenario doesn't matched");
    }

    for (int expIndex = 0; expIndex < AE_EXP_MODE_MAX_T; ++expIndex) {
      if (exposure.table[expIndex].mode <= 0) {
        continue;
      }

      if (expAmount == SceneUtil::sensorHdrExposureAmount(scen))
        continue;

      expAmount++;

      // idx-0 for NE, idx-1 for SE
      camAeCtrl.exposure[expIdx].shutter =
        exposure.table[expIndex].exposure_line;
      camAeCtrl.exposure[expIdx].gain =
        exposure.table[expIndex].afe_gain;

      validSensorAe++;
      expIdx++;
    }

    if (validSensorAe == 0) {
      LOGD("no valid exposure");
      return status;
    }

    ext_ctrl.id = V4L2_CID_MTK_CAM_MSTREAM_EXPOSURE;
    ext_ctrl.size = sizeof(camAeCtrl);
    ext_ctrl.ptr = &camAeCtrl;

    status = setSubdevControl(pipeStream.getEngine(), ext_ctrl, requestFd);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("%s : SetControl :%s with exposure cluster failed error:%s",
          __FUNCTION__, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
          strerror(errno));
      return status;
    }
  } else {  // Normal/Stagger/MStream(1exp)/DCG/LBMF/Initial setting
    struct mtk_hdr_ae aeCtrl;
    struct mtk_seamless_switch_param switchCtrl;
    aeCtrl.actions = 0;
    aeCtrl.req_id = setting.req_id;

    // fill in aeCtrl
    for (int expIndex = 0; expIndex < AE_EXP_MODE_MAX_T; ++expIndex) {
      if (exposure.table[expIndex].mode <= 0) {
        continue;
      }

      if (validSensorAe + 1 > exposure.cnt)
        break;

      status = convertToMTKHdrAe(
        expIndex, EMultiExposure(validSensorAe),
        exposure.table[expIndex], whiteExposure.table[expIndex],
        expAmount, aeCtrl);

      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;

      ++validSensorAe;
    }

    if (validSensorAe == 0) {
      LOGD("no valid exposure");
      return status;
    }

    if (setting.sensor_scenario > -1) {
      // updateRawResource
      updateRawResource(pipeStream, requestFd);

      // set start_seamless_switch to sensor (both stagger & normal seamless)
      LOGD("start seamless switch to sensorScenario(%d)",
          setting.sensor_scenario);

      switchCtrl.target_scenario_id = setting.sensor_scenario;
      switchCtrl.ae_ctrl[0] = aeCtrl;

      ext_ctrl.id = V4L2_CID_START_SEAMLESS_SWITCH;
      ext_ctrl.size = sizeof(switchCtrl);
      ext_ctrl.ptr = &switchCtrl;
    } else {
      if (setting.extend_frame_length > 0 /* ExtendAction::NO_ACTION */) {
        LOGD("extend frame length:%d, set IMGSENSOR_AE_ACTION to %d",
             setting.extend_frame_length, setting.extend_frame_length);
        aeCtrl.actions = setting.extend_frame_length;
      }
      ext_ctrl.id = V4L2_CID_MTK_STAGGER_AE_CTRL;
      ext_ctrl.size = sizeof(aeCtrl);
      ext_ctrl.ptr = &aeCtrl;
    }

    auto subDevEntity = sensorPipes_[isp7::SensorId(sensorId)]->getSensor();
    status = setSubdevControl(subDevEntity, ext_ctrl, requestFd);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("%s : setControl :%s with exposure cluster failed error:%s",
          __FUNCTION__, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
          strerror(errno));
      return status;
    }
  }

  return status;
}

/**
 * Get the SensorPipe implementation according to schema
 *
 * @return: SensorPipe implementation
 */
std::shared_ptr<SensorPipe> PipeMgr::getSensorPipe(
  uint32_t sensorId, uint32_t pipelineSchema) {
  // TODO(MTK): check if need a lock
  auto schema = pipelineSchema & PIPELINE_MASK;
  return ((schema == SENSOR_RAW_PIPELINE) ||
          (schema == SENSOR_YUV_PIPELINE)) ?
           sensorPipes_.at(isp7::SensorId(sensorId)) :
           sensorExternalIspPipes_.at(isp7::SensorId(sensorId));
}

void PipeMgr::allocateDummyBuffer() {
  CAM_TRACE_CALL();

  // camsys driver regards dma_buf <= 4K(a page) bytes as dummy buffer
  constexpr int size = 64;
  constexpr uint64_t bufferUsage = mcam::eBUFFER_USAGE_SW_MASK |
                                   mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
  mcam::IImageBufferAllocator::ImgParam imgParam(
    eImgFmt_BLOB, NSCam::MSize(size, 1), bufferUsage);

  auto imgBuf = mcam::IImageBufferAllocator::alloc(
      "PipeMgr", "dummyBUF", imgParam, true);

  // check buffer
  if (!imgBuf) {
    LOGE("Allocate dummy buffer fail");
    return;
  }

  if (!imgBuf->lockBuf("PipeMgr", bufferUsage)) {
    LOGE("Lock dummy buffer fail");
    return;
  }

  dummyBuffer_ = imgBuf;  // assign on success
  LOGD("Allocate dummy buffer: size(%zu), fd(%d), VA(0x%" PRIxPTR ")",
       dummyBuffer_->getBufStridesInBytes(0), dummyBuffer_->getFD(),
       dummyBuffer_->getBufVA(0));
}

uint32_t PipeMgr::getRawPad(uint32_t nodeId) {
  switch (nodeId) {
    case NODE_ID_META_STATS_CFG:
      return MTK_RAW_META_IN;
      break;
    case NODE_ID_RAWI_2:
      return MTK_RAW_RAWI_2_IN;
      break;
    case NODE_ID_MAIN_STREAM:
      return MTK_RAW_MAIN_STREAM_OUT;
      break;
    case NODE_ID_PURE_RAW:
      return MTK_RAW_PURE_RAW_OUT;
      break;
    case NODE_ID_YUVO_1:
      return MTK_RAW_YUVO_1_OUT;
      break;
    case NODE_ID_YUVO_2:
      return MTK_RAW_YUVO_2_OUT;
      break;
    case NODE_ID_YUVO_3:
      return MTK_RAW_YUVO_3_OUT;
      break;
    case NODE_ID_YUVO_4:
      return MTK_RAW_YUVO_4_OUT;
      break;
    case NODE_ID_YUVO_5:
      return MTK_RAW_YUVO_5_OUT;
      break;
    case NODE_ID_DRZS4NO_1:
      return MTK_RAW_DRZS4NO_1_OUT;
      break;
    case NODE_ID_DRZS4NO_3:
      return MTK_RAW_DRZS4NO_3_OUT;
      break;
    case NODE_ID_DRZB2NO_1:
      return MTK_RAW_DRZB2NO_1_OUT;
      break;
    case NODE_ID_RZH1N2TO_1:
      return MTK_RAW_RZH1N2TO_1_OUT;
      break;
    case NODE_ID_RZH1N2TO_2:
      return MTK_RAW_RZH1N2TO_2_OUT;
      break;
    case NODE_ID_RZH1N2TO_3:
      return MTK_RAW_RZH1N2TO_3_OUT;
      break;
    case NODE_ID_META_STATS_0:
      return MTK_RAW_META_OUT_0;
      break;
    case NODE_ID_META_STATS_1:
      return MTK_RAW_META_OUT_1;
      break;
    case NODE_ID_SVIMGO_1:
      return MTK_RAW_MAIN_STREAM_SV_1_OUT;
      break;
    case NODE_ID_SVIMGO_2:
      return MTK_RAW_MAIN_STREAM_SV_2_OUT;
      break;
    case NODE_ID_EXTMETA_STATS_0:
      return MTK_RAW_META_SV_OUT_0;
      break;
    case NODE_ID_EXTMETA_STATS_1:
      return MTK_RAW_META_SV_OUT_1;
      break;
    case NODE_ID_EXTMETA_STATS_2:
      return MTK_RAW_META_SV_OUT_2;
      break;
    case NODE_ID_IPUO:
      return MTK_RAW_IPU_OUT;
      break;
    default:
      LOGW("%s node id is not supported", __FUNCTION__);
      return 0;
      break;
  }
}

uint32_t PipeMgr::getSvPad(uint32_t nodeId) {
  switch (nodeId) {
    case NODE_ID_SV_MAIN_STREAM:
      return MTK_CAMSV_MAIN_STREAM_OUT;
      break;
    case NODE_ID_SV_EXT_STREAM:
      return MTK_CAMSV_EXT_STREAM_OUT;
      break;
    default:
      LOGW("%s node id is not supported", __FUNCTION__);
      return 0;
      break;
  }
}

/**
 * Try build camsys deployment
 *
 * A camsys deployment build-up is according to each and every pipeline
 * deployment configuration.
 *
 * Use this try-build interface to probe if any deployment can go wrong
 * before actually configure it.
 *
 * For TWIN preference, please add priority pipeline first in deployment
 * since Camsys 6S can only supports 1 stream with TWIN capability.
 *
 * This includes:
 * 1. Test pattern control setting
 * 2. Link setup
 * 3. Resource control
 * 4. Bus and image output format setting
 * 5. Topology establishment
 *
 * @param[in] deployment: the camsys deployment to be built
 * @param[out] resultDeployment: build result to show only sensor/imgo/rrzo
 *      parameters if change
 * @return status code: map of <uid, tuple of <sensorid, m2mid, build status>>
 */
IPipeMgr::PipelineDeployStatus PipeMgr::tryBuild(
    std::shared_ptr<ICamsysDeployment> const& deployment,
    std::shared_ptr<ICamsysDeployment>& resultDeployment) {
  CAM_TRACE_NAME("PipeMgr.tryBuild");

  const auto oldTid = deployment->dyna_cast()->userTid_.exchange(
  static_cast<uint32_t>(gettid()));
  CAM_ULOGM_ASSERT(oldTid == 0,
                    "tryBuild deployment(%p) is held by other tid(%u)",
                    deployment.get(), oldTid);
  LOGD("Address of deployment(%p)", deployment.get());

  PipelineDeployStatus buildStatus;

  // do nothing if either deployment or resultDeployment is invalid
  if (UNLIKELY(!deployment || !resultDeployment)) {
    if (!deployment)
      LOGE("deployment instance is null");

    if (!resultDeployment)
      LOGE("deployment result instance is null");

    buildStatus.insert(
        std::make_pair(0, std::make_tuple(NO_SENSOR, -1, -EINVAL)));
    return buildStatus;
  }

  std::shared_ptr<CamsysDeployment> camDeploy = deployment->dyna_cast();
  // sensor's source pad and seninf's sink pad would be set only by
  // CHANNEL_ID_IMG0 do sort to make sure this would be done first
  camDeploy->sort();
  const auto& pipelines = camDeploy->getPipelines();

  DLOGD("pipeline amount(%u) in camsys deployment",
    deployment->getPipelineAmount());

  // start try build
  std::lock_guard<std::mutex> _l(lock_);

  uint32_t enablePipeAmount = 0;
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  int32_t resourceStatus;

  for (const auto& pipeline : pipelines) {
    CAM_ULOGM_ASSERT(pipeline, "Get nullptr pipeline");
    const auto sensorId = isp7::SensorId(pipeline->getSensorId());

    // check deployment type
    bool isPureM2M = (pipeline->getM2mId() > -1 ? true : false);
    if (sensorId == NO_SENSOR && !isPureM2M) {
      LOGE("tryBuild skip pipeline deployment due to the deployment have no "
           "sensor and it is not pureM2M use case");
      continue;
    }

    bool isODT = false;
    for (StreamInfo& info : pipeline->getStreamInfo()) {
      if (info.nodeId == NODE_ID_RAWI_2 && sensorId != NO_SENSOR) {
        isODT = true;
        break;
      }
    }

    // initialize status for each pipeline calculation
    resourceStatus = RESULT_ID_INIT_VALUE;

    // format negotiation
    struct v4l2_subdev_format format = {};
    format.format.colorspace = 0;  // default value

    if (sensorId != NO_SENSOR) {
      status = tryBuildSensor(*pipeline, format, buildStatus);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        continue;
    }

    uint32_t uniqid = pipeline->getUid();
    int32_t m2mid = pipeline->getM2mId();
    if (isPureM2M) {
      status = tryBuildPipeline(*pipeline, *resultDeployment, resourceStatus,
                                buildStatus);
    } else {
      status = tryBuildPipeline(*pipeline, format, isODT, *resultDeployment,
                                resourceStatus, buildStatus);
    }
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      continue;

    enablePipeAmount++;

    if (isPureM2M) {
      // push resource status if no unexpected happened
      if (!(buildStatus.find(uniqid) != buildStatus.end() &&
            std::get<1>(buildStatus[uniqid]) == m2mid)) {
        buildStatus.insert(std::make_pair(
            uniqid, std::make_tuple(NO_SENSOR, m2mid, resourceStatus)));
      }
    } else {
      // push resource status if no unexpected happened
      if (!(buildStatus.find(uniqid) != buildStatus.end() &&
            std::get<0>(buildStatus[uniqid]) == sensorId)) {
        buildStatus.insert(std::make_pair(
            uniqid, std::make_tuple(sensorId, -1, resourceStatus)));
      }
    }
  }

  // mark build status to error if no available pipeline
  if (enablePipeAmount == 0) {
    LOGW("no available pipeline to build");
    buildStatus.insert(
        std::make_pair(0, std::make_tuple(NO_SENSOR, -1, -EINVAL)));
  }

  deployment->dyna_cast()->userTid_ = 0;
  return buildStatus;
}

/**
 * Configure the camsys deployment with a request license
 *
 * This operation is similar to build but with buffer setup and test pattern
 * control and is for any change after streaming starts.
 *
 * It includes:
 * 1. Link setup
 * 2. Resource control
 * 3. Bus and image output format setting
 * 4. RequestLicense binding
 * 5. Buffer setup
 *
 * Per CAMSYS kernel driver's requirement, the request license is useless
 * for pipeline configuration before PipeMgr::start().
 * Therefore, the request file descriptor's value is forced to be -1 under
 * the forementioned scenario instead.
 *
 * @param deployment: the camsys deployment to configure for the next frame
 * @param reqlicense: the request license to bind for the next frame
 * @return status code: map of <sensorid, build status>
 */
IPipeMgr::PipelineDeployStatus PipeMgr::configure(
    std::shared_ptr<ICamsysDeployment> const& deployment,
    std::unique_ptr<IRequestLicense> const& reqLicense) {
  CAM_TRACE_NAME("PipeMgr.configure");

  const auto oldTid = deployment->dyna_cast()->userTid_.exchange(
  static_cast<uint32_t>(gettid()));
  CAM_ULOGM_ASSERT(oldTid == 0,
                   "configure deployment(%p) is held by other tid(%u)",
                   deployment.get(), oldTid);
  LOGD("Address of deployment(%p)", deployment.get());

  PipelineDeployStatus configureStatus;

  std::shared_ptr<CamsysDeployment> camDeploy = deployment->dyna_cast();

  const auto& pipelines = camDeploy->getPipelines();

  // start configuration
  std::lock_guard<std::mutex> _l(lock_);

  uint32_t enablePipeAmount = 0;
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  // bind request if exists
  const int32_t requestFd = reqLicense ? reqLicense->getFD() : -1;

  trySparePipe(deployment, requestFd);

  // update current camsys deployment
  camsysDeploy_ = deployment;

  // configure link and format if any
  for (const auto& pipeline : pipelines) {
    // skip pipeline deployment without having a valid sensor ID
    const auto sensorId = isp7::SensorId(pipeline->getSensorId());

    // check deployment type
    bool isPureM2M = (pipeline->getM2mId() > -1 ? true : false);
    if (sensorId == NO_SENSOR && !isPureM2M) {
      LOGE("tryBuild skip pipeline deployment due to the deployment have no "
           "sensor and it is not pureM2M use case");
      continue;
    }

    bool isODT = false;
    for (StreamInfo& info : pipeline->getStreamInfo()) {
      if (info.nodeId == NODE_ID_RAWI_2 && sensorId != NO_SENSOR) {
        isODT = true;
        break;
      }
    }

    // get pipeline information
    const auto& sensorInfo = pipeline->getSensorInfo();
    int nodeCnt = pipeline->getStreamInfo().size();
    const bool isSensorOnly = nodeCnt == 0;

    LOGD(
        "pipeline(isKeep(%d)): sensor(Id(%d)|bypassSensor(%d)) channelId(%d) "
        "m2mId(%d) streamInfo(%d) requestFd(%d) schema(0x%x) "
        "%s",
        pipeline->isKeep() ? 1 : 0, sensorId, sensorInfo.bypass ? 1 : 0,
        pipeline->getChannelId(), pipeline->getM2mId(), nodeCnt, requestFd,
        pipeline->getPipelineSchema(),
        isSensorOnly ? "sensor-only" : "");

    if (pipeline->isKeep())
      continue;

    // NOTE: Such condition ends up in NO OPERATION status for the image sensor,
    // which occurs fatal error later.
    if (isSensorOnly && sensorInfo.bypass) {
      LOGW("sensor-only configuration while bypassing it, "
           "please check it");
    }

    // format negotiation
    struct v4l2_subdev_format format;

    if (!isPureM2M) {
        status = configSensor(*pipeline, format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          configureStatus.insert(std::make_pair(
              pipeline->getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
          continue;
        }

        DLOGD("wxh(%ux%u, 0x%08x) pad(%u) colorspace(%d)", format.format.width,
              format.format.height, format.format.code, format.pad,
              format.format.colorspace);
    }

    if (isPureM2M) {
      status = configPipeline(*pipeline, requestFd, configureStatus);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        configureStatus.insert(std::make_pair(
            pipeline->getUid(),
            std::make_tuple(NO_SENSOR, pipeline->getM2mId(), -EINVAL)));
        continue;
      }
    } else {
      status =
          configPipeline(format, *pipeline, requestFd, isODT, configureStatus);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        configureStatus.insert(std::make_pair(
            pipeline->getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
        continue;
      }
    }

    enablePipeAmount++;
    configureStatus.insert(std::make_pair(
        pipeline->getUid(),
        std::make_tuple(sensorId, -1, NSCam::toLiteral(EPipeMgr::NO_ERROR))));
  }

  // TODO(MTK): post configure process
  if (enablePipeAmount == 0) {
    LOGE("no available pipeline to configure");
    configureStatus.insert(
        std::make_pair(0, std::make_tuple(NO_SENSOR, -1, -EINVAL)));
  } else {
    requestLicenseMgr_->preAllocateRequests();
  }

  deployment->dyna_cast()->userTid_ = 0;
  return configureStatus;
}

/**
 * ISensorPipeProvider
 */
/**
 * Create a sensor pipe by sensor id
 *
 * @param[in] sensorId: the sensor id to create pipe
 * @return the sensor pipe just created
 */
std::shared_ptr<ISensorPipe> PipeMgr::createSensorPipe(
    uint32_t sensorId, uint32_t pipelineSchema, int32_t openId) {
  LOGD("sensorId(%u) openId(%d) pipeline schema(0x%x)",
    sensorId, openId, pipelineSchema);

  std::lock_guard<std::mutex> _l(lock_);
  // We count sensorPipe user here because createSensorPipe will only invoked by
  // outside user (instead of createSensorPipeLocked).
  sensorUserCount_[pipemgr::isp7::SensorId(sensorId)]++;
  switch (pipelineSchema & PIPELINE_MASK) {
    case SENSOR_RAW_PIPELINE:
    case SENSOR_YUV_PIPELINE:
      return createSensorPipeLocked(sensorId, openId);
      break;
    case EXT_ISP_RAW_PIPELINE:
    case EXT_ISP_YUV_PIPELINE:
      CAM_ULOGM_ASSERT(openId != -1,
        "invalid openId(%d), please check it", openId);
      return createSensorExternalIspPipeLocked(sensorId, openId);
      break;
    default:
      CAM_ULOGM_ASSERT(false, "unsupported pipeline schema(0x%x)",
        pipelineSchema);
      return std::shared_ptr<ISensorPipe>();
  }
}

std::shared_ptr<ISensorPipe> PipeMgr::createSensorPipeLocked(
    uint32_t sensorId, int32_t openId,
    SensorPipe::SensorToSensorInterfacePair* sensorToSeninf) {
  // return the allocated SensorPipe instance
  auto search = sensorPipes_.find(isp7::SensorId(sensorId));
  if (search != sensorPipes_.end()) {
    search->second->openId_.store(openId, std::memory_order_release);
    LOGD("find existing SensorPipe with sensorId(%u) openId(%d)",
      sensorId, openId);
    return search->second;
  }

  CAM_ULOGM_ASSERT(sensorToSeninf,
                   "invalid sensorToSeninf by sensorId(%u), please check it",
                   sensorId);

  // otherwise, create a new one (used by PipeMgr::init())
  auto[ it, success ] = sensorPipes_.try_emplace(
      isp7::SensorId(sensorId),
      std::move(std::make_shared<SensorPipe>(isp7::SensorId(sensorId), openId,
                                             *sensorToSeninf, pipemgr_)));
  if (!success) {
    LOGW(
        "no insertion occurs since there is an already-existing "
        "sensorPipe with sensorId(%u)",
        sensorId);
  } else {
    LOGD("new SensorPipe with sensorId(%u)", sensorId);
  }

  LOGD("created SensorPipe amount(%zu)", sensorPipes_.size());

  return it->second;
}

std::shared_ptr<ISensorPipe> PipeMgr::createSensorExternalIspPipeLocked(
    uint32_t sensorId, int32_t openId,
    SensorPipe::SensorToSensorInterfacePair* sensorToSeninf) {
  // return the allocated SensorPipe instance
  auto search = sensorExternalIspPipes_.find(isp7::SensorId(sensorId));
  if (search != sensorExternalIspPipes_.end()) {
    search->second->openId_.store(openId, std::memory_order_release);
    LOGD("find existing SensorExternalIspPipe with sensorId(%u) openId(%d)",
      sensorId, openId);
    return search->second;
  }

  CAM_ULOGM_ASSERT(sensorToSeninf,
                   "invalid sensorToSeninf by sensorId(%u), please check it",
                   sensorId);

  // otherwise, create a new one (used by PipeMgr::init())
  auto[it, success] =
      sensorExternalIspPipes_.try_emplace(isp7::SensorId(sensorId),
                               std::move(
                                 std::make_shared<SensorExternalIspPipe>(
                                   isp7::SensorId(sensorId), openId,
                                   *sensorToSeninf, pipemgr_)));
  if (!success) {
    LOGW(
        "no insertion occurs since there is an already-existing "
        "sensorExternalIspPipe with sensorId(%u)",
        sensorId);
  } else {
    LOGD("new SensorExternalIspPipe with sensorId(%u)", sensorId);
  }

  LOGD("created SensorExternalIspPipe amount(%zu)",
    sensorExternalIspPipes_.size());

  return it->second;
}

/**
 * Destroy a sensor pipe by id
 *
 * @param[in] sensorId: the sensor id of the sensor pipe
 */
void PipeMgr::destroySensorPipe(uint32_t sensorId, uint32_t pipelineSchema) {
  std::lock_guard<std::mutex> _l(lock_);

  // destroy sensorpipe according to schema
  auto schema = pipelineSchema & PIPELINE_MASK;
  const bool isFromSensor = ((schema == SENSOR_RAW_PIPELINE) ||
                             (schema == SENSOR_YUV_PIPELINE));
  size_t remainingAmount = 0;

  auto disableSensorSeninfLink = [&](std::shared_ptr<SensorPipe> sensorPipe) {
    // EngineType and ChannelId are don't care in this use case
    auto pipeStream = find(EngineType::RAW);
    const CamsysTopology camsysTopology =
        buildCamsysTopology(*sensorPipe, *pipeStream,
                            ChannelId::CHANNEL_ID_IMG0);
    if (mtkV4l2Cam_->disableLink(mediaIdx_, camsysTopology.sensor,
                                 camsysTopology.seninf, camsysTopology) < 0) {
      const auto sensor = sensorPipe->getSensor();
      const auto seninf = sensorPipe->getSensorInterface();
      LOGE("destroySensorPipe setup link %s->%s failed", sensor->getName(),
                                                         seninf->getName());
    }
  };

  if (isFromSensor) {
    auto search = sensorPipes_.find(isp7::SensorId(sensorId));
    if (search == sensorPipes_.end()) {
      LOGW("do nothing since there is no SensorPipe with sensorId(%u)",
        sensorId);
      return;
    }

    // Because of the complexity of SensorPipe instance,
    // such as its internal threads, we adopt recreation
    // instead of resetting its data member one by one with
    // the risk of the cumbersome thread lifecycle control.
    auto& sensorPipe(search->second);
    sensorUserCount_[isp7::SensorId(sensorId)]--;
    if (sensorUserCount_[isp7::SensorId(sensorId)] == 0)
      disableSensorSeninfLink(sensorPipe);
    else
      LOGW("There are still users(%d) of sensor(%u), keep sensor<->seninf link",
            sensorUserCount_[isp7::SensorId(sensorId)], sensorId);
    sensorPipe.reset(new SensorPipe(std::move(*sensorPipe)));

    remainingAmount = sensorPipes_.size();
  } else {
    auto search = sensorExternalIspPipes_.find(isp7::SensorId(sensorId));
    if (search == sensorExternalIspPipes_.end()) {
      LOGW("do nothing since there is no SensorExternalIspPipe "
           "with sensorId(%u)",
        sensorId);
      return;
    }

    // Because of the complexity of SensorPipe instance,
    // such as its internal threads, we adopt recreation
    // instead of resetting its data member one by one with
    // the risk of the cumbersome thread lifecycle control.
    auto& sensorPipe(search->second);
    sensorUserCount_[isp7::SensorId(sensorId)]--;
    if (sensorUserCount_[isp7::SensorId(sensorId)] == 0)
      disableSensorSeninfLink(sensorPipe);
    else
      LOGW("There are still users(%d) of sensor(%u), keep sensor<->seninf link",
            sensorUserCount_[isp7::SensorId(sensorId)], sensorId);
    sensorPipe.reset(new SensorExternalIspPipe(std::move(*sensorPipe)));

    remainingAmount = sensorExternalIspPipes_.size();
  }

  LOGD("remaining %s amount(%zu) pipelineSchema(0x%x)",
    isFromSensor ? "SensorPipe" : "SensorExternalIspPipe",
    remainingAmount,
    pipelineSchema);
}

/**
 * IRawPipeProvider
 */
/**
 * Create a raw pipe by raw pipe id
 *
 * @param[in] rawPipeId: the id to create raw pipe
 * @return the raw pipe just created
 */
std::shared_ptr<IRawPipe> PipeMgr::createRawPipe(uint32_t const& rawPipeId) {
  CAM_TRACE_CALL();

  std::lock_guard<std::mutex> _l(lock_);
  return createRawPipeLocked(rawPipeId);
}

std::shared_ptr<IRawPipe> PipeMgr::createRawPipeLocked(
    uint32_t const& rawPipeId) {
  CAM_TRACE_CALL();

  // return allocated RawPipe instance
  auto search = rawPipes_.find(rawPipeId);
  if (search != rawPipes_.end()) {
    LOGD("find existing RawPipe with Id(%u)", rawPipeId);
    return search->second;
  }

  auto raw_num = queryMaxRawNum();
  if (rawPipeId > (raw_num - 1)) {
    LOGE("invalid RawPipe Id(%d)", rawPipeId);
    return nullptr;
  }

  auto[ it, success ] = rawPipes_.try_emplace(
      rawPipeId, std::move(std::make_shared<RawPipe>(rawPipeId, pipemgr_)));
  if (!success) {
    LOGW(
        "no insertion occurs since there is an already-existing "
        "rawPipe with rawId(%u)",
        rawPipeId);
  } else {
    LOGD("new RawPipe with Id(%u)", rawPipeId);
  }

  LOGD("created RawPipe amount(%zu)", rawPipes_.size());

  return it->second;
}

/**
 * Destroy a raw pipe by id
 *
 * @param[in] rawPipeId: the sensor id of the sensor pipe
 */
void PipeMgr::destroyRawPipe(uint32_t const& rawPipeId) {
  std::lock_guard<std::mutex> _l(lock_);

  auto search = rawPipes_.find(rawPipeId);
  if (search == rawPipes_.end()) {
    LOGW("do nothing since there is no RawPipe with Id(%u)", rawPipeId);
    return;
  }

  // Because of the complexity of RawPipe instance,
  // such as its internal threads, we adopt recreation
  // instead of resetting its data member one by one with
  // the risk of the cumbersome thread lifecycle control.
  auto& rawPipe(search->second);
  LOGV("[old] sensorId(%d)", rawPipe->getId());

  rawPipe.reset(new RawPipe(std::move(*rawPipe)));
  LOGV("[new] sensorId(%d)", rawPipe->getId());

  LOGD("remaining RawPipe amount(%zu)", rawPipes_.size());
}

/**
 * ICamsysDeploymentBuilder
 */
/**
 * Create a camsys deployment and all pissible pipeline deployment
 *
 * @return the camsys deployment newly created
 */
std::shared_ptr<ICamsysDeployment> PipeMgr::createCamsysDeployment() {
  // std::lock_guard<std::mutex> _l(lock_);

  LOGV("%s", __FUNCTION__);

  std::shared_ptr<ICamsysDeployment> camDeploy =
      std::make_shared<CamsysDeployment>(numSupportSensor);

  return std::static_pointer_cast<ICamsysDeployment>(camDeploy);
}

/**
 * Retrieve a pipeline from current configured deployment by sensor id
 * Note: getPipeline API should not used by friend class unless mutual
 *       exclusion of camsysDeploy_ can be ensured.
 *
 * @param[in] sensorId: the pipeline id to retrieve from
 * @return the pipeline deployment
 */
std::shared_ptr<IPipelineDeployment> PipeMgr::getPipeline(uint32_t sensorId,
                                                          ChannelId channelId) {
  std::lock_guard<std::mutex> _l(pipeLock_);

  LOGV("%s", __FUNCTION__);

  if (camsysDeploy_ == nullptr)
    return nullptr;

  return camsysDeploy_->getPipeline(sensorId, channelId);
}

/**
 * Retrieve a pipeline from current configured deployment by RawPipe id
 * Note: getPipeline API should not used by friend class unless mutual
 *       exclusion of camsysDeploy_ can be ensured.
 *
 * @param[in] rawPipeId: the RawPipe pipeline id to retrieve from
 * @return the pipeline deployment
 */
std::shared_ptr<IPipelineDeployment> PipeMgr::getM2mPipeline(
                                                          uint32_t rawPipeId) {
  std::lock_guard<std::mutex> _l(pipeLock_);

  LOGV("%s", __FUNCTION__);

  if (camsysDeploy_ == nullptr)
    return nullptr;

  return camsysDeploy_->getM2mPipeline(rawPipeId);
}

/**
 * Query batch buffer amount of a pipiline by sensor
 *
 * @param[in] sensorId: the pipeline id to retrieve from
 * @return batch buffer amount
 */
uint32_t PipeMgr::getBatchBufferAmount(uint32_t sensorId, ChannelId channelId) {
  uint32_t batchAmount = 0;

  for (const auto& [_, batchNums] : batchBufferAmount_) {
    if (sensorId == _) {
        for (const auto& [_, batchNum] : batchNums) {
          if (channelId == _)
            batchAmount = batchNum;
        }
    }
  }

  return batchAmount;
}

/**
 * IPipeCapability
 */
/**
 * Convert V4L2 pixel format to image format
 *
 * @param[in] pixelFormat: V4L2 pixel format
 * @return image format
 */
uint32_t PipeMgr::getImageFormat(uint32_t pixelFormat) {
  uint32_t imageFormat = 0;

  for (int i = 0; i < ARRAY_SIZE(kFormatMapper); i++) {
    if (pixelFormat == kFormatMapper[i].pixelCode) {
      imageFormat = kFormatMapper[i].imageFormat;
      break;
    }
  }

  return imageFormat;
}

/**
 * Convert image format to V4L2 pixel format
 *
 * @param[in] imageFormat: image format
 * @return V4L2 pixel format
 */
uint32_t PipeMgr::getPixelFormat(uint32_t imageFormat) {
  uint32_t pixelFormat = eImgFmt_UNKNOWN;

  for (int i = 0; i < ARRAY_SIZE(kFormatMapper); i++) {
    if (imageFormat == kFormatMapper[i].imageFormat) {
      pixelFormat = kFormatMapper[i].pixelCode;
      LOGV("Image format (0x%x->%s)", imageFormat,
           kFormatMapper[i].fullName.c_str());
      break;
    }
  }

  return pixelFormat;
}

/**
 * Create CamsysTopology instance from SensorPipe and PipeStream
 *
 * @param[in] sensorPipe: the SensorPipe instance that
 * binds to a PipeStream instance.
 * @param[in] pipeStream: the PipeStream instance bound with
 * a SensorPipe instance.
 * @return a CamsysTopology instance representing the topology between
 * SensorPipe and PipeStream.
 */
CamsysTopology PipeMgr::buildCamsysTopology(const SensorPipe& sensorPipe,
                                            const PipeStream& pipeStream,
                                            const ChannelId& channelId) {
  const auto engineType(pipeStream.getEngineType());

  CAM_ULOGM_ASSERT(engineType == EngineType::RAW ||
                       engineType == EngineType::CAMSV ||
                       engineType == EngineType::MRAW,
                   "unsupported engineType(%s), please check it",
                   StringProvider::toString(engineType).c_str());

  if (engineType == EngineType::RAW)
    return {sensorPipe.getSensor()->getName(),
            sensorPipe.getSensorInterface()->getName(),
            MediaEngine::RAW,
            (uint32_t)channelId,
            {
                // engine: raw
                pipeStream.getEngine()->getName(),
            }};

  if (engineType == EngineType::CAMSV)
    return {sensorPipe.getSensor()->getName(),
            sensorPipe.getSensorInterface()->getName(),
            MediaEngine::CAMSV,
            (uint32_t)channelId,
            {
                // engine: camsv
                pipeStream.getEngine()->getName(),
            }};

  if (engineType == EngineType::MRAW) {
    return {sensorPipe.getSensor()->getName(),
            sensorPipe.getSensorInterface()->getName(),
            MediaEngine::MRAW,
            (uint32_t)channelId,
            {
                // engine: mraw
                pipeStream.getEngine()->getName(),
            }};
  }

  return {};
}

/**
 * Query specific DMA node support formats
 *
 * @param[in] nodeId: DMA node
 * @return supported format list
 */
std::vector<uint32_t> PipeMgr::queryFormat(NodeId nodeId) {
  CAM_TRACE_CALL();

  std::vector<uint32_t> imageFormat;
  struct v4l2_fmtdesc fmtdesc;
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  int i;

  // query node
  ::memset(&fmtdesc, 0, sizeof(fmtdesc));

  const auto pipeStream = find(PipeStream::toEngineType(nodeId));
  if (!pipeStream) {
    LOGE("invalid PipeStream with nodeId(%d)", nodeId);
    return std::vector<uint32_t>();
  }

  auto videoEntity = pipeStream->getStream(nodeId);
  fmtdesc.type = [nodeId]() {
    switch (nodeId) {
      // multi-planar video output stream
      case NODE_ID_RAWI_2:
        return V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
      // multi-planar video capture stream
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_PURE_RAW:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_DRZB2NO_1:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3:
      case NODE_ID_SVIMGO_1:
      case NODE_ID_SVIMGO_2:
      case NODE_ID_SV_MAIN_STREAM:
      case NODE_ID_SV_EXT_STREAM:
        return V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      default:
        CAM_ULOGM_ASSERT(false, "invalid nodeId(%d), please check it", nodeId);
        return V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    }
  }();

  videoEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->QueryFormat";
  LOGV("==%s==", entityName.c_str());

  for (i = 0;; i++) {
    fmtdesc.index = i;
    status = videoNode->QueryFormat(&fmtdesc);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      break;

    uint32_t imgFormat = getImageFormat(fmtdesc.pixelformat);
    if (imgFormat) {
      imageFormat.push_back(imgFormat);
      LOGV("pixelformat:0x%x, imageformat:0x%x", fmtdesc.pixelformat,
           imgFormat);
    }
  }

  if (i == 0) {
    LOGE("QueryFormat failed with nodeId(%s): %s",
         StringProvider::toString(nodeId).c_str(), strerror(-status));
  }

  return imageFormat;
}

/**
 * Query specific DMA node maximum output size
 *
 * @param[in] nodeId: DMA node
 * @param[in] imageFormat: specific image format to query
 * @return output size
 */
uint32_t PipeMgr::queryMaxWidth(NodeId nodeId, uint32_t imageFormat) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct v4l2_frmsizeenum frameSize;

  frameSize.index = 0;

  const auto pipeStream = find(PipeStream::toEngineType(nodeId));
  if (!pipeStream) {
    LOGE("invalid PipeStream with nodeId(%s)",
         StringProvider::toString(nodeId).c_str());
    return 0;
  }

  auto videoEntity = pipeStream->getStream(nodeId);

  // query node
  switch (nodeId) {
    case NODE_ID_MAIN_STREAM:
    case NODE_ID_PURE_RAW:
    case NODE_ID_RAWI_2:
    case NODE_ID_YUVO_1:
    case NODE_ID_YUVO_2:
    case NODE_ID_YUVO_3:
    case NODE_ID_YUVO_4:
    case NODE_ID_YUVO_5:
    case NODE_ID_DRZS4NO_1:
    case NODE_ID_DRZS4NO_3:
    case NODE_ID_DRZB2NO_1:
    case NODE_ID_SVIMGO_1:
    case NODE_ID_SVIMGO_2:
    case NODE_ID_RZH1N2TO_1:
    case NODE_ID_RZH1N2TO_2:
    case NODE_ID_RZH1N2TO_3: {
      frameSize.pixel_format = getPixelFormat(imageFormat);

      if (nodeId == NODE_ID_MAIN_STREAM || nodeId == NODE_ID_RAWI_2 ||
          nodeId == NODE_ID_PURE_RAW) {
        uint32_t bayerImageFormat = imageFormat << 2;
        frameSize.pixel_format = getPixelFormat(bayerImageFormat);
      }

      status = enumFrameSize(videoEntity, frameSize);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return 0;

      return frameSize.stepwise.max_width;
    }
    default:
      LOGW("unsupported node(%s)", StringProvider::toString(nodeId).c_str());
      return 0;
  }

  return 0;
}

/**
 * Query the maximum RAW resource number
 *
 * The maximum RAW resource number means how many RAW engines of the
 * current ISP generation.
 *
 * @return the maximum RAW resource number
 */
uint8_t PipeMgr::queryMaxRawNum() {
  const int32_t rawNum = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgr.rawnum", 0);

  static_assert(
    MTK_CAM_UAPI_MAX_CORE_NUM <= std::numeric_limits<uint8_t>::max());
  CAM_ULOGM_ASSERT(
    rawNum <= std::numeric_limits<uint8_t>::max(), "rawNum(%d) out of range",
    rawNum);

  return LIKELY(rawNum == 0) ?
    static_cast<uint8_t>(MTK_CAM_UAPI_MAX_CORE_NUM) :
    static_cast<uint8_t>(rawNum);
}

/**
 * Query buffer depth
 *
 * This is for MW(middlware) buffer depth allocation reference.
 * The depth means how many buffer depth camsys can
 * run smoothly under 30fps.
 *
 * MW will also collect this from 3A module to make decision.
 *
 * @return buffer depth size
 */
uint32_t PipeMgr::queryBufferDepth() {
  return 4;
}

/**
 * Query PDE size
 *
* @param[out] pdeSize: max required memory size for pd
 */
void PipeMgr::queryPDESize(PDESize& pdeSize) {
  pdeSize.pdo_max_size = max_pdo_size_;
  pdeSize.pdi_max_size = max_pdi_size_;

  LOGD("result: pdo_max_size(%u) pdi_max_size(%u).", max_pdo_size_,
                                                     max_pdi_size_);
}

/**
 * Query statistic DMA format and buffer size
 *
 * @param[in] nodeId: statistic DMA node
 * @param[in] imageFormat: specific image format to query
 * @return a valid MetaFormat if success;
 * otherwise an empty MetaFormat is returned.
 */
std::shared_ptr<MetaFormat> PipeMgr::queryMetaFormat(
  NodeId nodeId, uint32_t imageFormat) {
  auto metaFormat = std::make_shared<MetaFormat>();

  if (nodeId != NODE_ID_META_STATS_CFG &&
      nodeId != NODE_ID_META_STATS_0 && nodeId != NODE_ID_META_STATS_1 &&
      nodeId != NODE_ID_MRAW_META_STATS_CFG &&
      nodeId != NODE_ID_MRAW_META_STATS_0 &&
      nodeId != NODE_ID_EXTMETA_STATS_0 && nodeId != NODE_ID_EXTMETA_STATS_1 &&
      nodeId != NODE_ID_EXTMETA_STATS_2) {
    LOGE("node(%d=%s) is not supported", nodeId,
      StringProvider::toString(nodeId).c_str());
    return nullptr;
  }

  // NOTE: only the following image formats are supported per node
  // 1. NODE_ID_META_STATS_CFG (meta setting)
  //    eImgFmt_HW_META_CFG (Bayer)
  //    eImgFmt_HW_META_CFG_RGBW (RGBW)
  // 2. NODE_ID_META_STATS_0 (AA statistics)
  //    eImgFmt_HW_STT_0 (Bayer)
  //    eImgFmt_HW_STT_0_RGBW (RGBW)
  // 3. NODE_ID_META_STATS_1 (AF statistics)
  //    eImgFmt_HW_STT_1 (Bayer)
  //    eImgFmt_HW_STT_1_RGBW (RGBW)
  // 4. eImgFmt_IMPLEMENTATION_DEFINED is the default image format
  //    which means that the CAMSYS driver's current setting is preferred.
  if (((nodeId == NODE_ID_META_STATS_CFG) &&
       (imageFormat != eImgFmt_IMPLEMENTATION_DEFINED &&
        imageFormat != eImgFmt_HW_META_CFG &&
        imageFormat != eImgFmt_HW_META_CFG_RGBW)) ||
      ((nodeId == NODE_ID_META_STATS_0) &&
       (imageFormat != eImgFmt_IMPLEMENTATION_DEFINED &&
        imageFormat != eImgFmt_HW_STT_0 &&
        imageFormat != eImgFmt_HW_STT_0_RGBW)) ||
      ((nodeId == NODE_ID_META_STATS_1) &&
       (imageFormat != eImgFmt_IMPLEMENTATION_DEFINED &&
        imageFormat != eImgFmt_HW_STT_1 &&
        imageFormat != eImgFmt_HW_STT_1_RGBW))) {
    LOGE("node(%s) cannot query meta format due to "
         "invalid image format(0x%x)",
      StringProvider::toString(nodeId).c_str(), imageFormat);
    return nullptr;
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  V4L2Format fmt;

  const auto pipeStream = find(PipeStream::toEngineType(nodeId));
  if (!pipeStream) {
    LOGE("invalid PipeStream with nodeId(%d)", nodeId);
    return 0;
  }

  auto videoEntity = pipeStream->getStream(nodeId);

  // NOTE: backward compatibility if user does not provide image format
  if (imageFormat == eImgFmt_IMPLEMENTATION_DEFINED) {
    status = getFormat(videoEntity, fmt);
  } else {
    fmt.SetType(getBufType(videoEntity));
    fmt.SetPixelFormat(getPixelFormat(imageFormat));
    status = tryFormat(videoEntity, fmt);
  }

  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("query meta stats format(" V4L2_FOURCC_SPECIFIERS ") failed",
      V4L2_FOURCC_ARGS(fmt.PixelFormat()));
    return nullptr;
  }

  metaFormat->dataformat = fmt.PixelFormat();
  metaFormat->buffersize = fmt.SizeImage(0);

  LOGD("node(%s) dataFormat(" V4L2_FOURCC_SPECIFIERS ") bufferSize(%u)",
    StringProvider::toString(nodeId).c_str(),
    V4L2_FOURCC_ARGS(metaFormat->dataformat), metaFormat->buffersize);

  return metaFormat;
}

/**
 * Query RRZO scale up/down limitation
 *
 * @param[out] max ratio in percentage.
 * @param[out] min ratio in percentage.
 */
void PipeMgr::queryRrzRatioLimit(uint32_t& max, uint32_t& min) {
#define RRZO_RATIO_MAX 95
#define RRZO_RATIO_MIN 25
  max = RRZO_RATIO_MAX;
  min = RRZO_RATIO_MIN;
}

/**
 * Query FRZ scale up/down limitation
 *
 * @param[out] max ratio in percentage.
 * @param[out] min ratio in percentage.
 */
void PipeMgr::queryFrzRatioLimit(uint32_t& max, uint32_t& min) {
  max = FRZ_RATIO_MAX;
  min = FRZ_RATIO_MIN;
}

/**
 * Query whether the image format is a bayer type format
 *
 * @param[in] imageFormat: image format
 * @return true/false
 */
bool PipeMgr::isBayerFormat(uint32_t imageFormat) {
  return isBayerOrderExtendedFormat(ImageBayerFormat(imageFormat));
}

/**
 * Query supported sensor format
 *
 * @param[in] sensorId: the sensor to query for
 * @return supported format (mbus code, sensor mode also encoded) list
 */
std::vector<uint32_t> PipeMgr::querySensorFormat(uint32_t sensorId,
  uint32_t pipelineSchema) {
  unsigned int pad = 0;
  std::vector<uint32_t> formats;

  auto it = sensorModeStorage_.find(isp7::SensorId(sensorId));
  if (it != sensorModeStorage_.end()) {
    formats = it->second;
  } else {
    queryPadFormats(pad,
                    getSensorPipe(sensorId, pipelineSchema)->getSensor(),
                    formats);
    if (formats.size() > 0)
      sensorModeStorage_.insert(
          std::make_pair(isp7::SensorId(sensorId), formats));
  }

  for (uint32_t& format : formats)
    DLOGD("sensorId(%u) query mbus format: 0x%x", sensorId, format);

  return formats;
}

/**
 * Query the ext meta size
 *
 * @param[in] sensorId: the sensor to query for
 * @param[in] sensorScenario: supported sensor scenario
 * @return sensor's corresponding ext meta size of sensorScenario
 */
uint32_t PipeMgr::querySensorExtMetaSize(
  uint32_t sensorId,
  uint32_t sensorScenario,
  uint32_t pipelineSchema) {
  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  CAM_ULOGM_ASSERT(
    sensorPipe.get(), "invalid sensor pipe, please initialize it first");
  return sensorPipe->queryExtMetaSize(sensorScenario);
}

/**
 * try build m2m isp pipeline
 *
 * @param[in] pipeline: pipeline deployment with configuration param
 * @param[out] resultDeployment: CamsysDeployment try build result deployment
 * @param[out] resourceStatus: CamsysDeployment try build result feedback code
 * @param[out] buildStatus: try build status
 * @return status code
 */
int32_t PipeMgr::tryBuildPipeline(PipelineDeployment& m2mPipeline,
                                  ICamsysDeployment& resultDeployment,
                                  int32_t& resourceStatus,
                                  PipelineDeployStatus& buildStatus) {
  CAM_TRACE_NAME("tryBuildPipeline(M2M)");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  const auto mid = m2mPipeline.getM2mId();

  // find a pipestream for try build
  auto pipeStream = find(m2mPipeline.getEngineType());
  if (UNLIKELY(!pipeStream)) {
    LOGE("cannot find PipeStream with M2mId(%u)", mid);
    buildStatus.insert(std::make_pair(m2mPipeline.getUid(),
                                      std::make_tuple(NO_SENSOR, -1, -EINVAL)));
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  // single stream case
  std::stringstream debugMsg;

  debugMsg << "build m2mPipeline: Id(" << mid << ") ";

  const uint32_t fps = m2mPipeline.getM2mFps();

  // prepare result deployment
  std::shared_ptr<IPipelineDeployment> resultPipelinedeploy =
      resultDeployment.getM2mPipeline(mid);
  resultPipelinedeploy->setM2mFps(fps);

  debugMsg << "isM2M(1) ";

  SensorInfo& resultInfo = resultPipelinedeploy->getSensorInfo();
  resultInfo = m2mPipeline.getSensorInfo();

  // set format (engine) with RAWI format
  // NOTE: resource check happens in this step
  struct mtk_cam_resource_v2 camsysResourceV2;
  // initialize hardware engine resource configuration
  camsysResourceV2.raw_res =
    ISPVersionAdaptor::toISP(m2mPipeline.getRawResourceV2());
  if (camsysResourceV2.raw_res.scen.id !=
      mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_M2M_NORMAL)) {
    LOGW("invalide scenarioId(%d), force to M2M_NORMAL",
      camsysResourceV2.raw_res.scen.id);
    camsysResourceV2.raw_res.scen.id =
      mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_M2M_NORMAL);
  }
  const auto& rawResourceV2(camsysResourceV2.raw_res);
  auto& sensorResourceV2(camsysResourceV2.sensor_res);
  auto& streamInfo = m2mPipeline.getStreamInfo();

  // set fps for resource calculation
  sensorResourceV2.interval.numerator = 1;
  sensorResourceV2.interval.denominator = fps;

  struct v4l2_subdev_format format;
  format.which = V4L2_SUBDEV_FORMAT_TRY;

  for (const auto& info : streamInfo) {
    switch (info.nodeId) {
      case NODE_ID_RAWI_2:
        // since no sensor, use rawi2 for raw sink pad format
        format.pad = 0;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        // since no sensor involving, make it fixed to a common mbus code
        format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
        format.format.field = V4L2_FIELD_NONE;
        format.format.colorspace = 0;
        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("set format to engine(%s) failed, please check resource plan",
               pipeStream->getEngine()->getName());
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          return status;
        }

        if (format.format.width != info.size.w) {
          LOGD("rawi size(%d,%d) => resource(%d,%d)", info.size.w, info.size.h,
               format.format.width, format.format.height);
          resultInfo.size.w = format.format.width;
          resultInfo.size.h = format.format.height;
          resourceStatus |= 1 << RESULT_ID_RESOURCE_CHANGE;
        }

        // pass source pad format to engine's sink pad format it bound to
        sensorResourceV2.width  = format.format.width;
        sensorResourceV2.height = format.format.height;
        sensorResourceV2.code   = format.format.code;

        printResourceV2(PipeMgr::TRY_BUILD, PipeMgr::USER_SETTING,
                        pipeStream->getEngine()->getName(), mid,
                        resultInfo.sensorScenario,
                        resultInfo.worstSensorScenario, camsysResourceV2);

        struct v4l2_ext_control ext_ctrl {
          .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC,
          .size = sizeof(camsysResourceV2),
          .ptr = &camsysResourceV2
        };

        {
          CAM_TRACE_NAME("rawResourceCalc");
          // NOTE: resource calculation happens in this step
          status = tryControl(pipeStream->getEngine(), &ext_ctrl);
          if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
            // try resource calculation fail with return value -EBUSY
            // means no state fulfill the input parameters
            if (status == -EBUSY)
              LOGW("tryControl(%s) failed with status(%d)",
                    StringProvider::toString(ext_ctrl.id).c_str(), status);
            else
              LOGE("tryControl(%s) failed with status(%d)",
                    StringProvider::toString(ext_ctrl.id).c_str(), status);
            buildStatus.insert(std::make_pair(m2mPipeline.getUid(),
                               std::make_tuple(NO_SENSOR, -1, status == -EBUSY ?
                        (1 << RESULT_ID_RESOURCE_CALCULATION_NO_FULFILL_STATE) :
                         status)));
            return status;
          }
        }

        printResourceV2(PipeMgr::TRY_BUILD, PipeMgr::DRIVER_REPORT,
                        pipeStream->getEngine()->getName(), mid,
                        resultInfo.sensorScenario,
                        resultInfo.worstSensorScenario, camsysResourceV2);

        resultPipelinedeploy->setRawResourceV2(ISPVersionAdaptor::toMW(
                                               rawResourceV2));

        break;
    }
  }

  LOGD("engine size(%d,%d) resourceStatus(%d) streamInfo size(%zu)",
       resultInfo.size.w, resultInfo.size.h, resourceStatus, streamInfo.size());

  // query buffer size of meta node
  DynamicMetaParams dynamicMetaParams = m2mPipeline.getDynamicMetaParams();
  LOGD("[input] RawPipeId(%d) %s", mid,
        StringProvider::toString(dynamicMetaParams).c_str());
  {
    struct coreInputVal coreInput = {};
    coreInput = HWInfoUtil::queryCoreInputSize(dynamicMetaParams.bin,
                                               dynamicMetaParams.sensor_width,
                                               dynamicMetaParams.sensor_height);
    dynamicMetaParams.cac_w = coreInput.w;
    dynamicMetaParams.cac_h = coreInput.h;
    dynamicMetaParams.caci_size = dynamicMetaParams.isCAC ? coreInput.size : 0;
  }

  // stream outputs
  std::vector<StreamInfo> resultStreamInfos;
  for (const auto& info : streamInfo) {
    StreamInfo resultNodeInfo;

    switch (info.nodeId) {
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_PURE_RAW:
      case NODE_ID_RAWI_2:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_DRZB2NO_1:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3: {
        V4L2Format streamFormat;

        // source pad (stream hub)
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_TRY;
        format.format.field = V4L2_FIELD_NONE;

        resultNodeInfo.nodeId = info.nodeId;
        resultNodeInfo.pool.bufNum = info.pool.bufNum;

        auto streamEntity = pipeStream->getStream(info.nodeId);
        if (!streamEntity) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, -EINVAL)));
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }

        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          continue;
        }

        // sink pad (node)
        // query capability
        queryCapability(streamEntity);
        // query format
        queryFormat(info.nodeId);

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat)
          streamFormat.SetPixelFormat(pixelFormat);

        status = tryFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          continue;
        }
        resultNodeInfo.size.w = streamFormat.Width();
        resultNodeInfo.size.h = streamFormat.Height();

        // TODO(MTK): support multiplane
        resultNodeInfo.stride = streamFormat.BytesPerLine(0);
        resultNodeInfo.sizeImage = streamFormat.SizeImage(0);

        resultNodeInfo.imageFormat = info.imageFormat;
        resultNodeInfo.rawFormat = info.rawFormat;
        resultNodeInfo.ratio = 0;
        resultNodeInfo.validFrame = 0;
        resultStreamInfos.push_back(resultNodeInfo);
        resultPipelinedeploy->setStream(resultStreamInfos);

        if (resultNodeInfo.size.w != info.size.w ||
            resultNodeInfo.size.h != info.size.h ||
            resultNodeInfo.stride != info.stride)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d) stride(%d) sizeImage(%d) "
            "status(%d)",
            StringProvider::toString(info.nodeId).c_str(),
            resultNodeInfo.size.w, resultNodeInfo.size.h, resultNodeInfo.stride,
            resultNodeInfo.sizeImage, resourceStatus);
        break;
      }
      case NODE_ID_SV_MAIN_STREAM:
      case NODE_ID_SV_EXT_STREAM: {
        V4L2Format streamFormat;

        format.pad = getSvPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_TRY;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        resultNodeInfo.nodeId = info.nodeId;

        auto streamEntity = pipeStream->getStream(info.nodeId);
        if (!streamEntity) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, -EINVAL)));
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }

        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          continue;
        }

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat)
          streamFormat.SetPixelFormat(pixelFormat);

        status = tryFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          continue;
        }
        resultNodeInfo.size.w = streamFormat.Width();
        resultNodeInfo.size.h = streamFormat.Height();

        resultNodeInfo.stride = streamFormat.BytesPerLine(0);
        resultNodeInfo.sizeImage = streamFormat.SizeImage(0);
        resultNodeInfo.imageFormat = info.imageFormat;
        resultNodeInfo.rawFormat = info.rawFormat;
        resultNodeInfo.ratio = 0;
        resultNodeInfo.validFrame = 0;
        resultStreamInfos.push_back(resultNodeInfo);
        resultPipelinedeploy->setStream(resultStreamInfos);

        if (resultNodeInfo.size.w != info.size.w ||
            resultNodeInfo.size.h != info.size.h ||
            resultNodeInfo.stride != info.stride)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d) stride(%d) sizeImage(%d) "
            "status(%d)",
            StringProvider::toString(info.nodeId).c_str(),
            resultNodeInfo.size.w, resultNodeInfo.size.h, resultNodeInfo.stride,
            resultNodeInfo.sizeImage, resourceStatus);
        break;
      }
      // statistics
      case NODE_ID_META_STATS_CFG:
      case NODE_ID_META_STATS_0:
      case NODE_ID_META_STATS_1: {
        auto metaCfgFmt = queryMetaFormat(info.nodeId, info.imageFormat);
        if (!metaCfgFmt) {
          LOGE("node(%s) cannot query meta format due to "
               "invalid image format(0x%x)",
            StringProvider::toString(info.nodeId).c_str(), info.imageFormat);
          break;
        }

        resultNodeInfo.nodeId = info.nodeId;
        resultNodeInfo.size.w = metaCfgFmt->buffersize;
        resultNodeInfo.size.h = 1;
        resultNodeInfo.stride = metaCfgFmt->buffersize;
        resultNodeInfo.sizeImage = metaCfgFmt->buffersize;
        resultStreamInfos.push_back(resultNodeInfo);

        // fill calculated buffer size of the meta node
        if (info.nodeId == NODE_ID_META_STATS_CFG) {
          dynamicMetaParams.min_meta_cfg_size = HWInfoUtil::queryMetaCfgSize(
            dynamicMetaParams.caci_size,
            dynamicMetaParams.isPD ? max_pdi_size_ : 0,
            dynamicMetaParams.isRGBW);
        } else if (info.nodeId == NODE_ID_META_STATS_0) {
          dynamicMetaParams.min_meta0_size = HWInfoUtil::queryMeta0Size(
            dynamicMetaParams.sensor_height,
            dynamicMetaParams.isPD ? max_pdo_size_ : 0,
            dynamicMetaParams.isRGBW);
        } else if (info.nodeId == NODE_ID_META_STATS_1) {
          dynamicMetaParams.min_meta1_size = HWInfoUtil::queryMeta1Size(
            dynamicMetaParams.isRGBW);
        }

        auto compoundedSize = resultNodeInfo.sizeImage;
        if (compoundedSize > 0 && info.sizeImage != compoundedSize)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d=>%d,%d) sizeImage(%u=>%u) "
            "stride(%u=>%u) changes(%s )",
            StringProvider::toString(info.nodeId).c_str(),
            info.size.w, info.size.h,
            resultNodeInfo.size.w, resultNodeInfo.size.h,
            info.sizeImage, resultNodeInfo.sizeImage,
            info.stride, resultNodeInfo.stride,
            StringProvider::toString(resourceStatus).c_str());
        break;
      }
      case NODE_ID_MRAW_META_STATS_CFG:
      case NODE_ID_MRAW_META_STATS_0: {
        break;
      }
      default: {
        LOGW("Node(%s) is not supported",
             StringProvider::toString(info.nodeId).c_str());
        break;
      }
    }
  }

  resultPipelinedeploy->setStream(resultStreamInfos);

  LOGD("[output] RawPipeId(%d) %s", mid,
        StringProvider::toString(dynamicMetaParams).c_str());
  resultPipelinedeploy->setDynamicMetaParams(dynamicMetaParams);

  LOGD("%s result streamInfo count(%zu) changes(%s )",
       debugMsg.str().c_str(),
       resultStreamInfos.size(),
       StringProvider::toString(resourceStatus).c_str());
  return status;
}

/**
 * Config m2m isp pipeline
 *
 * @param[in] m2mPipeline: m2m pipeline deployment with configuration param
 * @param[in] requestFd: to align with specific frame request
 * @param[out] configureStatus: CamsysDeployment config result feedback code
 * @return status code
 */
int32_t PipeMgr::configPipeline(PipelineDeployment& m2mPipeline,
                                int32_t requestFd,
                                PipelineDeployStatus& configureStatus) {
  CAM_TRACE_NAME("configPipeline(M2M)");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  if (m2mPipeline.getStreamInfo().size() <= 0)
    return status;

  const auto mid = m2mPipeline.getM2mId();
  auto& sensorInfo = m2mPipeline.getSourceSensorInfo();
  auto rawPipe = rawPipes_.at(mid);
  const EngineType engineType = m2mPipeline.getEngineType();
  const uint32_t fps = m2mPipeline.getM2mFps();
  int nodeCount = 0;

  // choose a spare PipeStream that has a Camsys pipeline set internally.
  // if a spare PipeStream exists, pairs it with the respective SensorPipe
  // that maps to a sensor-to-seninf pair, accordingly.

  // 3. bind a pipestream for the one willing to use
  auto pipeStream = bind(mid, engineType);
  if (UNLIKELY(!pipeStream)) {
    LOGE("bind RawPipe(%d) to PipeStream failed", mid);
    configureStatus.insert(std::make_pair(m2mPipeline.getUid(),
                                      std::make_tuple(NO_SENSOR, mid, status)));
    return status;
  }

  // NOTE: force request fd to -1 if not streaming on
  if (!pipeStream->isActive()) {
    LOGW("pipeStream(%s) is not active, force request fd to -1",
      pipeStream->getEngine()->getName());
    requestFd = -1;
  }

  // set bound PipeStream to RawPipe
  rawPipe->setBoundPipeStream(pipeStream);
  auto listener =
    std::make_unique<RawPipe::EventAvailableListenerImpl>(*(rawPipe.get()));
  pipeStream->appendEventAvailableListener(std::move(listener));
  pipeStream->switching(false);

  const auto engine = pipeStream->getEngine();

  // set format (engine) with RAWI format
  // NOTE: resource check happens in this step
  struct mtk_cam_resource_v2 camsysResourceV2;
  // initialize hardware engine resource configuration
  camsysResourceV2.raw_res =
    ISPVersionAdaptor::toISP(m2mPipeline.getRawResourceV2());
  if (camsysResourceV2.raw_res.scen.id !=
      mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_M2M_NORMAL)) {
    LOGW("invalide scenarioId(%d), force to M2M_NORMAL",
      camsysResourceV2.raw_res.scen.id);
    camsysResourceV2.raw_res.scen.id =
      mtk_cam_scen_id(ScenarioId::CAMSYS_SCEN_M2M_NORMAL);
  }
  const auto& rawResourceV2(camsysResourceV2.raw_res);
  auto& sensorResourceV2(camsysResourceV2.sensor_res);
  auto& streamInfo = m2mPipeline.getStreamInfo();

  // set fps for resource calculation
  sensorResourceV2.interval.numerator = 1;
  sensorResourceV2.interval.denominator = fps;

  struct v4l2_subdev_format format;
  format.which = V4L2_SUBDEV_FORMAT_ACTIVE;

  for (const auto& info : streamInfo) {
    switch (info.nodeId) {
      case NODE_ID_RAWI_2:
        // since no sensor, use rawi2 for raw sink pad format
        format.pad = 0;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;
        if (sensorInfo.sensorScenario != SENSOR_SCENARIO_ID_NONE &&
            sensorInfo.id != NO_SENSOR) {
          format.format.code = getSensorMbusCode(sensorInfo.sensorScenario,
                                   sensorInfo.id);
        } else {
          // Set sensor mbus code according to Bayer order of rawi image format.
          // Note that we adopt MEDIA_BUS_FMT_Sxxxx12_1X12 series as it is only
          // a temporary solution.
          CAM_ULOGM_ASSERT(isBayerFormat(info.imageFormat),
              "rawi under m2m flow get non Bayer format(%s)",
               FormatToString(getPixelFormat(info.imageFormat)).c_str());

          ESensorColorArrangement bayerOrder =
            static_cast<ESensorColorArrangement>(info.imageFormat & BAYER_MASK);

          switch (bayerOrder) {
            case ESensorColorArrangement::eSensorColorArrangement_BAYER_BGGR: {
              format.format.code = MEDIA_BUS_FMT_SBGGR12_1X12;
              break;
            }
            case ESensorColorArrangement::eSensorColorArrangement_BAYER_GBRG: {
              format.format.code = MEDIA_BUS_FMT_SGBRG12_1X12;
              break;
            }
            case ESensorColorArrangement::eSensorColorArrangement_BAYER_GRBG: {
              format.format.code = MEDIA_BUS_FMT_SGRBG12_1X12;
              break;
            }
            case ESensorColorArrangement::eSensorColorArrangement_BAYER_RGGB: {
              format.format.code = MEDIA_BUS_FMT_SRGGB12_1X12;
              break;
            }
            default: {
              LOGE("Unrecognizable Bayer order");
              break;
            }
          }

          LOGW("no source sensor info in pure m2m pipeline");
        }
        format.format.colorspace = 0;
        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("set format to engine(%s) failed, please check resource plan",
               pipeStream->getEngine()->getName());
          configureStatus.insert(std::make_pair(m2mPipeline.getUid(),
                        std::make_tuple(NO_SENSOR, mid, status)));
          return status;
        }

        if (format.format.width != info.size.w)
          LOGD("rawi size(%d,%d) => resource(%d,%d)", info.size.w, info.size.h,
               format.format.width, format.format.height);

        // pass source pad format to engine's sink pad format it bound to
        sensorResourceV2.width  = format.format.width;
        sensorResourceV2.height = format.format.height;
        sensorResourceV2.code   = format.format.code;

        printResourceV2(PipeMgr::CONFIGURE, PipeMgr::USER_SETTING,
                        pipeStream->getEngine()->getName(), mid,
                        sensorInfo.sensorScenario,
                        sensorInfo.worstSensorScenario, camsysResourceV2);

        struct v4l2_ext_control ext_ctrl {
          .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC,
          .size = sizeof(camsysResourceV2),
          .ptr = &camsysResourceV2
        };

        {
          CAM_TRACE_NAME("rawResourceCalc");
          // NOTE: resource calculation happens in this step
          status = setControl(pipeStream->getEngine(), &ext_ctrl, requestFd);
          CAM_ULOGM_ASSERT(status == NSCam::toLiteral(EPipeMgr::NO_ERROR),
                      "Configure(m2m) resource calculation fail, "
                      "setControl(%s).",
                       StringProvider::toString(ext_ctrl.id).c_str());
        }

        printResourceV2(PipeMgr::CONFIGURE, PipeMgr::DRIVER_REPORT,
                        pipeStream->getEngine()->getName(), mid,
                        sensorInfo.sensorScenario,
                        sensorInfo.worstSensorScenario, camsysResourceV2);

        // save mtk_cam_scen
        rawPipe->setScenario(rawResourceV2.scen);
        break;
    }
  }

  // update core input size
  const auto binSwitch(rawResourceV2.bin);
  NSCam::MSize coreInputSize;
  if (binSwitch == BIN_ON || binSwitch == CBN_2X2_ON) {
    coreInputSize.w = format.format.width >> 1;
    coreInputSize.h = format.format.height >> 1;
  } else if (binSwitch == CBN_3X3_ON) {
    coreInputSize.w = format.format.width / 3 & ~1;
    coreInputSize.h = format.format.height / 3 & ~1;
  } else if (binSwitch == CBN_4X4_ON) {
    coreInputSize.w = format.format.width >> 2;
    coreInputSize.h = format.format.height >> 2;
  } else {
    coreInputSize.w = format.format.width;
    coreInputSize.h = format.format.height;
  }
  // TODO(rawpipe): by m2m id
  // coreInputSizePool_[sensorId] = coreInputSize;
  // LOGD("update core input size: pool size(%zu)", coreInputSizePool_.size());

  // stream outputs
  for (const auto& info : streamInfo) {
    auto bufferPool = pipeStream->getBufferPool(info.nodeId);

    CAM_ULOGM_ASSERT(bufferPool,
                     "[%s] invalid buffer pool of node(%s), please check it",
                     pipeStream->getEngine()->getName(),
                     StringProvider::toString(info.nodeId).c_str());

    std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);

    // create stream info
    bufferPool->streamInfo = std::move(std::make_shared<StreamInfo>(info));
    if (bufferPool->streamInfo->pool.bufNum > MAX_BUF_NUM) {
      LOGW("[%s] Set buffer num to %d, which is greater than %d. "
           "Force it to %d.",
            StringProvider::toString(info.nodeId).c_str(),
            bufferPool->streamInfo->pool.bufNum,
            MAX_BUF_NUM, MAX_BUF_NUM);
      bufferPool->streamInfo->pool.bufNum = MAX_BUF_NUM;
    }

    LOGD("configure node(%s)", StringProvider::toString(info.nodeId).c_str());

    switch (info.nodeId) {
      // images
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_PURE_RAW:
      case NODE_ID_RAWI_2:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_DRZB2NO_1:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3: {
        nodeCount++;
        V4L2Format streamFormat;

        // source pad (output from stream hub)
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        auto streamEntity = pipeStream->getStream(info.nodeId);

        status = setFormat(engine, format);
        if (status != (int32_t)EPipeMgr::NO_ERROR) {
          configureStatus.insert(std::make_pair(m2mPipeline.getUid(),
                        std::make_tuple(NO_SENSOR, mid, status)));

          return status;
        }

        // sink pad (input of node)
        // query capability
        // queryCapability(streamEntity);
        // query format
        // queryFormat(info.nodeId);

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat)
          streamFormat.SetPixelFormat(pixelFormat);

        status = setFormat(streamEntity, streamFormat);
        if (status != (int32_t)EPipeMgr::NO_ERROR) {
          configureStatus.insert(std::make_pair(m2mPipeline.getUid(),
                        std::make_tuple(NO_SENSOR, mid, status)));

          return status;
        }
        // setup buffer
        if (info.pool.bufNum > 0) {
          // keep size image for buffer dump
          bufferPool->streamInfo->sizeImage = streamFormat.SizeImage(0);
        }
        break;
      }
      // statistics
      case NODE_ID_META_STATS_CFG:
      case NODE_ID_META_STATS_0:
      case NODE_ID_META_STATS_1: {
        // set pad format
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        status = setFormat(engine, format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] set pad format failed",
               StringProvider::toString(info.nodeId).c_str());
          configureStatus.insert(std::make_pair(NO_SENSOR, status));
          return status;
        }

        auto streamEntity = pipeStream->getStream(info.nodeId);
        V4L2Format streamFormat;
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetSizeImage(format.format.width * format.format.height,
                                  0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);
        if (pixelFormat != eImgFmt_UNKNOWN)
          streamFormat.SetPixelFormat(pixelFormat);

        status = setFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] set format failed",
               StringProvider::toString(info.nodeId).c_str());
          configureStatus.insert(std::make_pair(NO_SENSOR, status));
          return status;
        }
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (isEnableBufferDump(pipeStream->getEngineType()) &&
              mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            bufferPool->streamInfo->sizeImage = metaCfgFmt->buffersize;
          }
        }
        break;
      }
      case NODE_ID_MRAW_META_STATS_CFG:
      case NODE_ID_MRAW_META_STATS_0: {
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (isEnableBufferDump(pipeStream->getEngineType()) &&
              mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            bufferPool->streamInfo->sizeImage = metaCfgFmt->buffersize;
          }
        }
        break;
      }
      default: {
        LOGD("Node(%s) is not supported",
             StringProvider::toString(info.nodeId).c_str());
        break;
      }
    }
  }

  // Check some specific nodes is configured, if not, reset it's
  // v4l2 buffer num to default
  if (engineType == EngineType::RAW) {
    for (NodeId nodeId : resetBufNumNodes) {
      auto it = std::find_if(streamInfo.begin(), streamInfo.end(),
                      [=](const StreamInfo& x) {return x.nodeId == nodeId;});
      if (it == streamInfo.end()) {
        auto bufferPool = pipeStream->getBufferPool(nodeId);
        CAM_ULOGM_ASSERT(bufferPool,
                        "[%s] invalid buffer pool of node(%s), please check it",
                        pipeStream->getEngine()->getName(),
                        StringProvider::toString(nodeId).c_str());
        std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);
        if (bufferPool->streamInfo)
          bufferPool->streamInfo->pool.bufNum = DEFAULT_BUF_NUM;
      }
    }
  }

  if (nodeCount == 0)
    LOGW("no stream node config for rawpipe:%d", mid);

  return status;
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
