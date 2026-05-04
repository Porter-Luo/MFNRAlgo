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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_POOLCONFIG_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_POOLCONFIG_H_

#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>

#include <functional>
#include <vector>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

enum class ByteAlign {
  NONE,
  ALIGN_2_Byte,
  ALIGN_4_Byte,
  ALIGN_8_Byte,
  ALIGN_16_Byte,
  ALIGN_32_Byte,
  ALIGN_64_Byte,
  ALIGN_128_Byte,
};

inline MUINT32 toAlignNum(ByteAlign alignType, MUINT32 val) {
#pragma push_macro("CASE")
#define CASE(num) \
    case ByteAlign::ALIGN_##num##_Byte: return ((val + num - 1) & ~(num - 1))

  switch (alignType) {
    CASE(2);
    CASE(4);
    CASE(8);
    CASE(16);
    CASE(32);
    CASE(64);
    CASE(128);
    default:  return val;
  }
#pragma pop_macro("CASE")
}

enum class PixelAlign {
  NONE,
  ALIGN_2_PIXEL,
  ALIGN_4_PIXEL,
  ALIGN_8_PIXEL,
  ALIGN_16_PIXEL,
  ALIGN_32_PIXEL,
  ALIGN_64_PIXEL,
  ALIGN_128_PIXEL,
};

inline MSize toPixelAlignNum(PixelAlign alignType, const MSize& hint) {
  MSize size = hint;
#pragma push_macro("CASE")
#define CASE(num) \
    case PixelAlign::ALIGN_##num##_PIXEL: \
      size.w = (hint.w + num - 1) & ~(num - 1); \
      size.h = (hint.h + num - 1) & ~(num - 1); \
      return size

  switch (alignType) {
    CASE(2);
    CASE(4);
    CASE(8);
    CASE(16);
    CASE(32);
    CASE(64);
    CASE(128);
    default:  return hint;
  }
#pragma pop_macro("CASE")
}

class PoolConfig {
 public:
  struct CBParam {
    size_t mTotalHeapSize = 0;
    CBParam():
      mTotalHeapSize(0) {
    }
  };
  using FuncCB_T = std::function<void(const mcam::IImageBuffer*,
                                      const CBParam&)>;

 public:
  static constexpr MUINT32 USAGE_HW = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                                      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                                      mcam::eBUFFER_USAGE_SW_WRITE_RARELY;
  static constexpr MUINT32 USAGE_SW = mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                                      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
  static constexpr MUINT32 USAGE_HW_AND_SW =
                                      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                                      mcam::eBUFFER_USAGE_SW_WRITE_OFTEN |
                                      mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE;
  static constexpr MUINT32 USAGE_HW_TEXTURE = mcam::eBUFFER_USAGE_HW_TEXTURE;
  static constexpr MUINT32 USAGE_HW_RENDER = mcam::eBUFFER_USAGE_HW_RENDER;

  static constexpr MBOOL SEPARATE_BUFFER = MFALSE;

 public:
  MSize size;
  EImageFormat format = eImgFmt_UNKNOWN;
  mcam::Dataspace color = mcam::Dataspace::UNKNOWN;
  MUINT32 usage = 0;
  MUINT32 batchNum = 0;
  std::vector<MUINT32> strideHint;
  ByteAlign strideByteAlign = ByteAlign::NONE;
  bool singleBuffer = MTRUE;
  bool needFat = MFALSE;
  PixelAlign pixelAlign = PixelAlign::NONE;
  NSCam::SecType secType = SecType::mem_normal;
  FuncCB_T allocateCB;
  FuncCB_T releaseCB;
};

};      // namespace NSFeaturePipe
};      // namespace NSCamFeature
};      // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_POOLCONFIG_H_
