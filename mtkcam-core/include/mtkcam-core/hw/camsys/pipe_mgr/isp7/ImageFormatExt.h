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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IMAGEFORMATEXT_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IMAGEFORMATEXT_H_

#include <mtkcam-interfaces/def/ImageFormat.h>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

/**
 * BAYER_MASK is used to AND with ImageBayerFormat to retrieve corresponding Bayer order
 */
#define BAYER_MASK 0x3

/**
 * Note: In order to avoid format overlapping with public ImageFormat
 *       (mtkcam-interfaces/def/ImageFormat.h). It is required to add extended
 *       format in mtkcam-core/hw/camsys/pipe_mgr/utils/ImageFormatExt.cpp to
 *       evaluate enumerator whether the value is increasing or not in
 *       compile time.
 */

enum ImageBayerFormat {
  // Beware the order of EImageBayerFormat should be the same with pixel order
  // in IHalSensor.h
  eImgFmt_BAYER8_BGGR = (eImgFmt_BAYER8 << 2),
  eImgFmt_BAYER8_GBRG,
  eImgFmt_BAYER8_GRBG,
  eImgFmt_BAYER8_RGGB,
  eImgFmt_BAYER10_BGGR = (eImgFmt_BAYER10 << 2),
  eImgFmt_BAYER10_GBRG,
  eImgFmt_BAYER10_GRBG,
  eImgFmt_BAYER10_RGGB,
  eImgFmt_BAYER12_BGGR = (eImgFmt_BAYER12 << 2),
  eImgFmt_BAYER12_GBRG,
  eImgFmt_BAYER12_GRBG,
  eImgFmt_BAYER12_RGGB,
  eImgFmt_BAYER14_BGGR = (eImgFmt_BAYER14 << 2),
  eImgFmt_BAYER14_GBRG,
  eImgFmt_BAYER14_GRBG,
  eImgFmt_BAYER14_RGGB,
  eImgFmt_FG_BAYER8_BGGR = (eImgFmt_FG_BAYER8 << 2),
  eImgFmt_FG_BAYER8_GBRG,
  eImgFmt_FG_BAYER8_GRBG,
  eImgFmt_FG_BAYER8_RGGB,
  eImgFmt_FG_BAYER10_BGGR = (eImgFmt_FG_BAYER10 << 2),
  eImgFmt_FG_BAYER10_GBRG,
  eImgFmt_FG_BAYER10_GRBG,
  eImgFmt_FG_BAYER10_RGGB,
  eImgFmt_FG_BAYER12_BGGR = (eImgFmt_FG_BAYER12 << 2),
  eImgFmt_FG_BAYER12_GBRG,
  eImgFmt_FG_BAYER12_GRBG,
  eImgFmt_FG_BAYER12_RGGB,
  eImgFmt_FG_BAYER14_BGGR = (eImgFmt_FG_BAYER14 << 2),
  eImgFmt_FG_BAYER14_GBRG,
  eImgFmt_FG_BAYER14_GRBG,
  eImgFmt_FG_BAYER14_RGGB,
  eImgFmt_BAYER10_MIPI_BGGR = (eImgFmt_BAYER10_MIPI << 2),
  eImgFmt_BAYER10_MIPI_GBRG,
  eImgFmt_BAYER10_MIPI_GRBG,
  eImgFmt_BAYER10_MIPI_RGGB,
  eImgFmt_BAYER10_BGGR_UNPAK = (eImgFmt_BAYER10_UNPAK << 2),
  eImgFmt_BAYER10_GBRG_UNPAK,
  eImgFmt_BAYER10_GRBG_UNPAK,
  eImgFmt_BAYER10_RGGB_UNPAK,
  eImgFmt_BAYER12_BGGR_UNPAK = (eImgFmt_BAYER12_UNPAK << 2),
  eImgFmt_BAYER12_GBRG_UNPAK,
  eImgFmt_BAYER12_GRBG_UNPAK,
  eImgFmt_BAYER12_RGGB_UNPAK,
  eImgFmt_BAYER14_BGGR_UNPAK = (eImgFmt_BAYER14_UNPAK << 2),
  eImgFmt_BAYER14_GBRG_UNPAK,
  eImgFmt_BAYER14_GRBG_UNPAK,
  eImgFmt_BAYER14_RGGB_UNPAK,
  eImgFmt_BAYER16_BGGR_UNPAK = (eImgFmt_BAYER16_UNPAK << 2),
  eImgFmt_BAYER16_GBRG_UNPAK,
  eImgFmt_BAYER16_GRBG_UNPAK,
  eImgFmt_BAYER16_RGGB_UNPAK,
  eImgFmt_BAYER22_PAK_BGGR = (eImgFmt_BAYER22_PAK << 2),
  eImgFmt_BAYER22_PAK_GBRG,
  eImgFmt_BAYER22_PAK_GRBG,
  eImgFmt_BAYER22_PAK_RGGB,
  eImgFmt_RGB12_BGGR_PAK_4PLANE = (eImgFmt_RGB12_PAK_4PLANE << 2),
  eImgFmt_RGB12_GBRG_PAK_4PLANE,
  eImgFmt_RGB12_GRBG_PAK_4PLANE,
  eImgFmt_RGB12_RGGB_PAK_4PLANE,

  eImgFmt_HW_RESERVED = eImgFmt_RESERVED,
  eImgFmt_HW_META_CFG,
  eImgFmt_HW_STT_0,
  eImgFmt_HW_STT_1,
  eImgFmt_HW_META_CFG_RGBW,
  eImgFmt_HW_STT_0_RGBW,
  eImgFmt_HW_STT_1_RGBW,
};

/**
 * Note: For all bayer order extended formats defined in ImageBayerFormat above,
 *       it is necessary to add corresponding switch-case in this query
 *       function.
 */
static inline bool isBayerOrderExtendedFormat(const ImageBayerFormat& fmt) {
  switch (fmt) {
    case eImgFmt_BAYER8_BGGR:
    case eImgFmt_BAYER8_GBRG:
    case eImgFmt_BAYER8_GRBG:
    case eImgFmt_BAYER8_RGGB:
    //
    case eImgFmt_BAYER10_BGGR:
    case eImgFmt_BAYER10_GBRG:
    case eImgFmt_BAYER10_GRBG:
    case eImgFmt_BAYER10_RGGB:
    //
    case eImgFmt_BAYER12_BGGR:
    case eImgFmt_BAYER12_GBRG:
    case eImgFmt_BAYER12_GRBG:
    case eImgFmt_BAYER12_RGGB:
    //
    case eImgFmt_BAYER14_BGGR:
    case eImgFmt_BAYER14_GBRG:
    case eImgFmt_BAYER14_GRBG:
    case eImgFmt_BAYER14_RGGB:
    //
    case eImgFmt_FG_BAYER8_BGGR:
    case eImgFmt_FG_BAYER8_GBRG:
    case eImgFmt_FG_BAYER8_GRBG:
    case eImgFmt_FG_BAYER8_RGGB:
    //
    case eImgFmt_FG_BAYER10_BGGR:
    case eImgFmt_FG_BAYER10_GBRG:
    case eImgFmt_FG_BAYER10_GRBG:
    case eImgFmt_FG_BAYER10_RGGB:
    //
    case eImgFmt_FG_BAYER12_BGGR:
    case eImgFmt_FG_BAYER12_GBRG:
    case eImgFmt_FG_BAYER12_GRBG:
    case eImgFmt_FG_BAYER12_RGGB:
    //
    case eImgFmt_FG_BAYER14_BGGR:
    case eImgFmt_FG_BAYER14_GBRG:
    case eImgFmt_FG_BAYER14_GRBG:
    case eImgFmt_FG_BAYER14_RGGB:
    //
    case eImgFmt_BAYER10_MIPI_BGGR:
    case eImgFmt_BAYER10_MIPI_GBRG:
    case eImgFmt_BAYER10_MIPI_GRBG:
    case eImgFmt_BAYER10_MIPI_RGGB:
    //
    case eImgFmt_BAYER10_BGGR_UNPAK:
    case eImgFmt_BAYER10_GBRG_UNPAK:
    case eImgFmt_BAYER10_GRBG_UNPAK:
    case eImgFmt_BAYER10_RGGB_UNPAK:
    //
    case eImgFmt_BAYER12_BGGR_UNPAK:
    case eImgFmt_BAYER12_GBRG_UNPAK:
    case eImgFmt_BAYER12_GRBG_UNPAK:
    case eImgFmt_BAYER12_RGGB_UNPAK:
    //
    case eImgFmt_BAYER14_BGGR_UNPAK:
    case eImgFmt_BAYER14_GBRG_UNPAK:
    case eImgFmt_BAYER14_GRBG_UNPAK:
    case eImgFmt_BAYER14_RGGB_UNPAK:
    //
    case eImgFmt_BAYER16_BGGR_UNPAK:
    case eImgFmt_BAYER16_GBRG_UNPAK:
    case eImgFmt_BAYER16_GRBG_UNPAK:
    case eImgFmt_BAYER16_RGGB_UNPAK:
    //
    case eImgFmt_RGB12_BGGR_PAK_4PLANE:
    case eImgFmt_RGB12_GBRG_PAK_4PLANE:
    case eImgFmt_RGB12_GRBG_PAK_4PLANE:
    case eImgFmt_RGB12_RGGB_PAK_4PLANE:
    //
    case eImgFmt_BAYER22_PAK_BGGR:
    case eImgFmt_BAYER22_PAK_GBRG:
    case eImgFmt_BAYER22_PAK_GRBG:
    case eImgFmt_BAYER22_PAK_RGGB:
      return true;
    default:
      return false;
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_IMAGEFORMATEXT_H_
