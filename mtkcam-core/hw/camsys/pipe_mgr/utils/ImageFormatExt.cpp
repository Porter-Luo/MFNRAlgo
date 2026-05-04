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

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/ImageFormatExt.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

constexpr int32_t ExtFormatTbl[] = {
  eImgFmt_BAYER8_BGGR,
  eImgFmt_BAYER8_GBRG,
  eImgFmt_BAYER8_GRBG,
  eImgFmt_BAYER8_RGGB,
  eImgFmt_BAYER10_BGGR,
  eImgFmt_BAYER10_GBRG,
  eImgFmt_BAYER10_GRBG,
  eImgFmt_BAYER10_RGGB,
  eImgFmt_BAYER12_BGGR,
  eImgFmt_BAYER12_GBRG,
  eImgFmt_BAYER12_GRBG,
  eImgFmt_BAYER12_RGGB,
  eImgFmt_BAYER14_BGGR,
  eImgFmt_BAYER14_GBRG,
  eImgFmt_BAYER14_GRBG,
  eImgFmt_BAYER14_RGGB,
  eImgFmt_FG_BAYER8_BGGR,
  eImgFmt_FG_BAYER8_GBRG,
  eImgFmt_FG_BAYER8_GRBG,
  eImgFmt_FG_BAYER8_RGGB,
  eImgFmt_FG_BAYER10_BGGR,
  eImgFmt_FG_BAYER10_GBRG,
  eImgFmt_FG_BAYER10_GRBG,
  eImgFmt_FG_BAYER10_RGGB,
  eImgFmt_FG_BAYER12_BGGR,
  eImgFmt_FG_BAYER12_GBRG,
  eImgFmt_FG_BAYER12_GRBG,
  eImgFmt_FG_BAYER12_RGGB,
  eImgFmt_FG_BAYER14_BGGR,
  eImgFmt_FG_BAYER14_GBRG,
  eImgFmt_FG_BAYER14_GRBG,
  eImgFmt_FG_BAYER14_RGGB,
  eImgFmt_BAYER10_MIPI_BGGR,
  eImgFmt_BAYER10_MIPI_GBRG,
  eImgFmt_BAYER10_MIPI_GRBG,
  eImgFmt_BAYER10_MIPI_RGGB,
  eImgFmt_BAYER10_BGGR_UNPAK,
  eImgFmt_BAYER10_GBRG_UNPAK,
  eImgFmt_BAYER10_GRBG_UNPAK,
  eImgFmt_BAYER10_RGGB_UNPAK,
  eImgFmt_BAYER12_BGGR_UNPAK,
  eImgFmt_BAYER12_GBRG_UNPAK,
  eImgFmt_BAYER12_GRBG_UNPAK,
  eImgFmt_BAYER12_RGGB_UNPAK,
  eImgFmt_BAYER14_BGGR_UNPAK,
  eImgFmt_BAYER14_GBRG_UNPAK,
  eImgFmt_BAYER14_GRBG_UNPAK,
  eImgFmt_BAYER14_RGGB_UNPAK,
  eImgFmt_BAYER16_BGGR_UNPAK,
  eImgFmt_BAYER16_GBRG_UNPAK,
  eImgFmt_BAYER16_GRBG_UNPAK,
  eImgFmt_BAYER16_RGGB_UNPAK,
  eImgFmt_BAYER22_PAK_BGGR,
  eImgFmt_BAYER22_PAK_GBRG,
  eImgFmt_BAYER22_PAK_GRBG,
  eImgFmt_BAYER22_PAK_RGGB,
  eImgFmt_RGB12_BGGR_PAK_4PLANE,
  eImgFmt_RGB12_GBRG_PAK_4PLANE,
  eImgFmt_RGB12_GRBG_PAK_4PLANE,
  eImgFmt_RGB12_RGGB_PAK_4PLANE,
  eImgFmt_HW_RESERVED,
  eImgFmt_HW_META_CFG,
  eImgFmt_HW_STT_0,
  eImgFmt_HW_STT_1,
  eImgFmt_HW_META_CFG_RGBW,
  eImgFmt_HW_STT_0_RGBW,
  eImgFmt_HW_STT_1_RGBW,
};

constexpr size_t FORMAT_TABLE_SIZE =
    sizeof(ExtFormatTbl) / sizeof(ExtFormatTbl[0]);

template <int index>
struct VerifyFormatTable {
  static constexpr bool isSorted = (ExtFormatTbl[index] >
                                    ExtFormatTbl[index - 1]) &&
                                   VerifyFormatTable<index - 1>::isSorted;
};

template <>
struct VerifyFormatTable<0> {
  static constexpr bool isSorted = true;
};

static_assert(
    VerifyFormatTable<FORMAT_TABLE_SIZE - 1>::isSorted,
    "ExtFormatTbl[] was not filled in monotonic increasing (sorted)");

template <int index>
struct VerifyOverlapWithStdFormat {
  static constexpr bool isOverlap = (isStandardFormat<ExtFormatTbl[index]>()
            || VerifyOverlapWithStdFormat<index-1>::isOverlap);
};

template<>
struct VerifyOverlapWithStdFormat<0> {
  static constexpr bool isOverlap = isStandardFormat<ExtFormatTbl[0]>();
};

static_assert(
    !VerifyOverlapWithStdFormat<FORMAT_TABLE_SIZE - 1>::isOverlap,
    "ExtFormatTbl[] has format overlapping with standard format");

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

