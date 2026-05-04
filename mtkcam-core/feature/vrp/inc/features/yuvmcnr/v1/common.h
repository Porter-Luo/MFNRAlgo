/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */
#ifndef FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_COMMON_H_
#define FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_COMMON_H_

#include <unordered_map>

#include "mtkcam-interfaces/def/ImageFormat.h"
#include "mtkcam-interfaces/feature/mcnr/MCNR_type.h"
#include "mtkcam-core/feature/vrp/features/yuvmcnr/v1/FeatureYuvMcnr.h"

namespace NSCam {
namespace Vrp {

#define HD_SIZE_WIDTH 1280
#define HD_SIZE_HEIGHT 720

#define FHD_SIZE_WIDTH 1920
#define FHD_SIZE_HEIGHT 1080

#define UHD_SIZE_WIDTH 3840
#define UHD_SIZE_HEIGHT 2160

#define MTK_ME_WIDTH_LT 288

#define MTK_MCNR_LAYER_MIN1_SIZE MSize(16, 10)  // IDI Layer
#define MTK_MCNR_LAYER_MIN2_SIZE MSize(40, 24)  // F0 ~ F(N-2)

// TODO(Gary): need to be removed
enum PhaseID {
  PHASE_P2A = 0,
  PHASE_ME,
  PHASE_DS,
  PHASE_DIP,
  NUM_OF_PHASE,
};

inline static char* phaseToName(size_t phase) {
  switch (phase) {
    case PHASE_P2A:
      return "P2A";
    case PHASE_ME:
      return "ME";
    case PHASE_DS:
      return "DS";
    case PHASE_DIP:
      return "DIP";
    default:
      return "unknown";
  }
}

inline static bool is4K(const MSize& size) {
  if (size.w >= UHD_SIZE_WIDTH && size.h >= UHD_SIZE_HEIGHT)
    return true;
  return false;
}

inline static bool isFHD(const MSize& size) {
  if (size.w >= FHD_SIZE_WIDTH && size.h >= FHD_SIZE_HEIGHT &&
    size.w < UHD_SIZE_WIDTH && size.h < UHD_SIZE_WIDTH)
    return true;
  return false;
}

inline static bool isHD(const MSize& size) {
  if (size.w >= HD_SIZE_WIDTH && size.h >= HD_SIZE_HEIGHT &&
      size.w < FHD_SIZE_WIDTH && size.h < FHD_SIZE_WIDTH)
    return true;
  return false;
}

inline static bool isYuv(const EImageFormat& fmt) {
  return !isHalRawFormat(fmt);
}

inline static bool
isInside(const MRectF& roi, const MSize& base) {
  if (roi.p.x + roi.s.w <= base.w && roi.p.y + roi.s.h <= base.h)
    return true;
  return false;
}

/**
 * Each MCNR DownScale mode has different layers,
 * use a lookup table to query the layer
 */
static const std::unordered_map<MCNR::DSMode, uint32_t> MCNR_Layer_TBL = {
  {MCNR::DSMode::D2, 5},
  {MCNR::DSMode::D42, 4},
  {MCNR::DSMode::D4, 3}
};

inline static bool isMultiple2(const int v) {
  return ((v & 0x1) == 0);
}

inline static bool isMultiple4(const int v) {
  return ((v & 0x3) == 0);
}

inline static bool isMultiple16(const int v) {
  return ((v & 0xf) == 0);
}

/**
 * In MCNR muliti-scale processing, The size in each layer has
 * limited size (e.g. IDI: 16x10 IDI2~Fn: 40x24).
 * We just validate the last two layers to check the constraint which is enough
 * e.g. DS=DS2, size=(1920,1080)
 * IDI layer = 1920x1080 >> 6 bits = 30x16 (>) 16x10
 * IDI2      = 1920x1080 >> 5 bits = 60x33 (>) 40x24
 */
static bool validateLayer(const MSize& size, const MCNR::DSMode& mode) {
  /*
   * enum DSMode {
   *   UNKNOWN = 0,
   *   DS2,
   *   DS42,
   *   DS4,
   * };
   */
  static constexpr int toFnShiftBitTbl[] = {0, 6, 6, 8};
  static constexpr int mode_num =
    sizeof(toFnShiftBitTbl) / sizeof(toFnShiftBitTbl[0]);

  int shiftBits = 0;

  if (mode == MCNR::DSMode::OFF) return true;
  constexpr unsigned align2 = 1;
  const int layer = MCNR_Layer_TBL.at(mode);
  if (layer < 2) return false;

  int ds = static_cast<int>(mode);
  if (ds >= mode_num) return false;  // unexpected DSMode

  shiftBits = toFnShiftBitTbl[ds];
  unsigned int alignx = (1 << shiftBits) - 1;
  MSize refine_size;
  refine_size.w = (size.w + alignx) & ~alignx;
  refine_size.h = (size.h + alignx) & ~alignx;
  auto IDISize = MSize(refine_size.w >> shiftBits, refine_size.h >> shiftBits);
  IDISize.w = (IDISize.w + align2) & ~align2;
  IDISize.h = (IDISize.h + align2) & ~align2;
  if (IDISize.w < MTK_MCNR_LAYER_MIN1_SIZE.w ||
      IDISize.h < MTK_MCNR_LAYER_MIN1_SIZE.h)
    return false;

  return true;
}

inline static int getF0DsFactor(ConfigYuvMcnr::DownscaleLevel dsLevel) {
  switch (dsLevel) {
    case ConfigYuvMcnr::DS_2:
      return 2;
    case ConfigYuvMcnr::DS_4:
    case ConfigYuvMcnr::DS_42:
    default:
      return 4;
  }
}

inline static int align(const int& n, unsigned align) {
  return ((n + (align-1)) & ~(align-1));
}

inline static bool isValidRegion(MRectF roi) {
  return (roi.p.x >= 0 && roi.p.y >= 0 && roi.s.w > 0 && roi.s.h > 0);
}

inline static MSize align_n(const MSizeF& size, unsigned align) {
  MSize out;
  out.w = (static_cast<unsigned>(std::round(size.w)) + (align-1)) & ~(align-1);
  out.h = (static_cast<unsigned>(std::round(size.h)) + (align-1)) & ~(align-1);
  return out;
}

};  // namespace Vrp
};  // namespace NSCam

#endif  // FEATURE_VRP_INC_FEATURES_YUVMCNR_V1_COMMON_H_
