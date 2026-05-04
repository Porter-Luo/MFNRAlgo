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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include <mtkcam-interfaces/feature/mcnr/MCNRRule.h>
#include <mtkcam-interfaces/feature/mcnr/MCNRPlatform.h>
#include <mtkcam-core/feature/pputil/ImgUtil.h>
#include <mtkcam-core/feature/pputil/PropUtil.h>

#include <algorithm>

#define ILOG_MODULE_TAG MCNR
#define ILOG_TRACE 0
#include "mtkcam-core/feature/utils/log/ILogHeader.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_MCNR);
using NSCam::PPUtil::SENSOR_ID;

namespace NSCam {
namespace MCNR {

constexpr unsigned F0_HD_WIDTH = 1280;
constexpr unsigned F0_FHD_WIDTH = 1920;
constexpr unsigned F0_4K_WIDTH = 3840;
constexpr unsigned P1_ME_WIDTH = 576;
constexpr unsigned P2_ME_PFT_THD_DEFAULT = 448;
static const unsigned P2_ME_PFT_THD = []() -> unsigned {
  int32_t value = PPUtil::property_get_int32(
    "vendor.debug.mcnr.pft.thd", P2_ME_PFT_THD_DEFAULT);
  return value < 0 ? P2_ME_PFT_THD_DEFAULT : value;
}();
constexpr unsigned P1_ME_LT_WIDTH = 288;
constexpr unsigned P1_ME_SMVR_480_WIDTH = 192;
constexpr unsigned MIN_MCNR_LAYER = 3;

unsigned toFnRatio(const DSMode& dsMode, unsigned index) {
  return (dsMode == DSMode::D2) ? 2 :
         (dsMode == DSMode::D4) ? 4 :
         (dsMode == DSMode::D42) ? (index ? 2 : 4) :
         1;
}

static DSRatio toFnRatioMode(const DSMode& dsMode, unsigned index) {
  return (dsMode == DSMode::D2) ? DSRatio::D2 :
         (dsMode == DSMode::D4) ? DSRatio::D4 :
         (dsMode == DSMode::D42) ? (index ? DSRatio::D2 : DSRatio::D4) :
         DSRatio::ANY;
}

static unsigned toRatio(unsigned f0, unsigned f1) {
  unsigned out = 0;
  if (f1 > 0) {
    float r = static_cast<float>(f0) / static_cast<float>(f1);
    out = (r > 1.5f && r < 2.5f) ? 2
          : (r > 3.5f && r < 4.5f) ? 4
          : 1;
  }
  return out;
}

static unsigned doCeilAlign(float val, unsigned align) {
  return (static_cast<unsigned>(std::ceil(val)) + align) & ~align;
}

static MSize applyViewRatio(unsigned width, const MSize& ratio,
                            unsigned align = 0) {
  MSize out;
  if (ratio.w) {
    if (align == 0) {
      out = MSize(width, width*ratio.h/ratio.w);
    } else {
      out.w = width;
      out.h = doCeilAlign(1.0f* width * ratio.h / ratio.w, align);
    }
  }
  return out;
}

static MSize applyP1DMARule(const MSize& hint) {
  constexpr unsigned align2 = 1;
  MSize size;
  size.w = (hint.w + align2) & ~align2;
  size.h = (hint.h + align2) & ~align2;
  return size;
}

static MSize applyFnRule(const MSize& fn_1, unsigned ratio) {
  ratio = ratio ? ratio : 1;
  MSize fn = (fn_1 + MSize(ratio - 1, ratio - 1)) / ratio;
  constexpr unsigned align2 = 1;
  MSize size;
  size.w = (fn.w + align2) & ~align2;
  size.h = (fn.h + align2) & ~align2;
  return size;
}

static MSize applyMERule(const MSize& hint) {
  constexpr unsigned align16 = 15;
  MSize size;
  size.w = (hint.w + align16) & ~align16;
  size.h = (hint.h + align16) & ~align16;
  return size;
}

static void toWTInfo(MCNRSizes& wt,
                     MCNRRatios& wtDSRatios,
                     const MCNRSizes& fn, const Config& cfg) {
  static_assert(std::tuple_size<MCNRSizes>::value >= 6);
  using WT_INDEX = MCNR_ARRAY<int>;
  WT_INDEX wtD2  = {3, 3, 3, 3, 4, 5, };
  WT_INDEX wtD2_3L = {2, 2, 2, };
  WT_INDEX wtD42 = {1, 1, 2, 3, 4, };
  WT_INDEX wtD4  = {2, 2, 2, 3, };

  const WT_INDEX& lookup = (cfg.mDSMode == DSMode::D42) ? wtD42 :
                            (cfg.mDSMode == DSMode::D4) ? wtD4 :
                            (cfg.mLayer > 3) ? wtD2 : wtD2_3L;
  for (int i = 0; i < cfg.mLayer; ++i) {
    int wtDiff = (lookup[i] - i);
    if (lookup[i] != 0 && wtDiff < 0) {
      MY_LOGF("WT_INDEX table error! lookup=%d, i=%d", lookup[i], i);
    }
    unsigned wtDelta = (wtDiff >= 0) ? static_cast<unsigned>(wtDiff) : 0;
    unsigned wtRatio = 1;
    for (unsigned delta = 0; delta < wtDelta; ++delta) {
      wtRatio *= toFnRatio(cfg.mDSMode, delta);
    }
    wtDSRatios[i] = toDSRatio(wtRatio);

    wt[i] = (i < lookup.size()) ? fn[lookup[i]] : MSize(0, 0);
  }
}

static bool check(bool cond, const char* msg, SENSOR_ID sID = SENSOR_ID()) {
  if (!cond) MY_LOGE("MCNR: sID(%d) invalid %s", sID.i32(), msg);
  return cond;
}

static bool isSMVRME(MEMode me) {
  return (me == MEMode::BATCH) || (me == MEMode::OFF);
}

static bool isFastME(MEMode me) {
  return (me == MEMode::ONE_PASS) || (me == MEMode::OFF);
}

static unsigned refineLayer(const InSize& inSize, const Config& cfg,
                            const Property& prop, const MMapSizes& mmapSizes,
                            const MCNRSizes& wtSizes) {
  if (prop.mOutMode == OutMode::ME) {
    // Layer has no meaning when output ME only. Using dummy MAX_MCNR_LAYER to
    // pass layer check.
    return MAX_MCNR_LAYER;
  }

  const MSize& f0Size = inSize.mP2F0;
  const auto& dsMode = cfg.mDSMode;
  const auto& hint = cfg.mLayer;
  unsigned layer = (dsMode == DSMode::OFF) ? 1 : hint;
  layer = std::min<unsigned>(layer, MAX_MCNR_LAYER);
  layer = std::max<unsigned>(layer, 1);
  MSize fn = f0Size;
  const MSize& minMmapSize = mmapSizes.back();
  for (unsigned i = 1; i < layer; ++i) {
    fn = applyFnRule(fn, toFnRatio(dsMode, i-1));
    if (prop.mIDIRemoval) {
      if (fn.w < prop.mMIN2.w || fn.h < prop.mMIN2.h ||
          wtSizes[i].w <= minMmapSize.w || wtSizes[i].h <= minMmapSize.h) {
        layer = i;
        break;
      }
    } else {
      if (fn.w < prop.mMIN1.w || fn.h < prop.mMIN1.h) {
        layer = i;
        break;
      }
      if (fn.w < prop.mMIN2.w || fn.h < prop.mMIN2.h) {
        layer = i + 1;
        break;
      }
    }
  }
  MY_LOGW_IF(hint != layer,
             "MCNR layer has been refined (%d => %d)", hint, layer);
  return layer;
}

static void toMMapSizes(MMapSizes& out, const MSize& l0Size) {
  static_assert(std::tuple_size<MMapSizes>::value > 0);

  out[0] = calcMEMMAPSize(l0Size);

  for (size_t i = 1, n = out.size(); i < n; ++i) {
    out[i] = (out[i-1] + MSize(1, 1)) / 2;
  }
}

static void toFnSizes(MCNRSizes& fnSizes,
                      const InSize& inSize, const DSMode& ds) {
  fnSizes[0] = inSize.mP2F0;

  for (auto i = 1; i < MAX_MCNR_LAYER; ++i) {
    fnSizes[i] = applyFnRule(fnSizes[i-1], toFnRatio(ds, i - 1));

    if (i == 1 && fnSizes[i] != inSize.mP2F1) {
      MY_LOGW("cal p2f1(%dx%d) != input p2f1(%dx%d), use input p2f1!",
              fnSizes[i].w, fnSizes[i].h, inSize.mP2F1.w, inSize.mP2F1.h);

      fnSizes[i] = inSize.mP2F1;
    }
  }
}

bool validate(const InSizeMap& inSizeMap, const ConfigMap& configMap,
              const Property& prop, int reqFps) {
  bool ret = true;
  ret = check(inSizeMap.size(), "InSizeMap.size") && ret;
  ret = check(prop.mMIN1.size(), "MIN1 size") && ret;
  ret = check(prop.mMIN2.size(), "MIN2 size") && ret;

  const MCNR::InMode& inMode = prop.mInMode;
  const MCNR::OutMode& outMode = prop.mOutMode;
  const bool& isInWarp = prop.mIsInWarp;

  bool needP1F0 = MCNR::needP1F0(inMode, outMode) ||
                  (inMode == MCNR::InMode::ME && isInWarp);

  const auto& bIsPureME = isPureME(prop.mInMode, prop.mOutMode);
  for (const auto& it : inSizeMap) {
    const InSize& is = it.second;
    const Config& cfg = configMap.at(it.first);
    SENSOR_ID sID = it.first;
    unsigned layer = 0;
    {
      MMapSizes mmapSizes;
      MCNRSizes fnSizes;
      MCNRSizes wtSizes;
      MCNRRatios wtRatios;

      toMMapSizes(mmapSizes, is.mP2ME);
      toFnSizes(fnSizes, is, cfg.mDSMode);
      toWTInfo(wtSizes, wtRatios, fnSizes, cfg);

      layer = refineLayer(is, cfg, prop, mmapSizes, wtSizes);
    }
    ret = check(!needP1F0 || is.mP1F0.size(), "p1f0 size", sID) && ret;
    if (prop.mIsEarlyEnque && prop.mInMode == InMode::F0_F1_ME) {
      ret = check(is.mP1ME.w == P1_ME_LT_WIDTH, "p1me size", sID) && ret;
    }
    if (prop.mIsSMVR &&
       (prop.mInMode == InMode::F0_F1_ME || prop.mInMode == InMode::F0_ME)) {
      if (is.mP1F0.w >= F0_4K_WIDTH) {
        ret = check(is.mP1ME.w == P1_ME_WIDTH, "p1me size", sID) && ret;
      } else if (is.mP1F0.w < F0_FHD_WIDTH && reqFps >= 480) {
        ret = check(is.mP1ME.w == P1_ME_SMVR_480_WIDTH, "p1me size", sID) &&
              ret;
      }
    }
    const bool& checkP2F0 = (needP1F0 && prop.mOutMode == OutMode::MCNR) ||
                            (prop.mInMode == InMode::ME && prop.mIsInWarp);
    ret = check(!checkP2F0 || is.mP2F0.size(), "p2f0 size", sID) && ret;
    ret = check(prop.mIsInWarp || is.mP1F0 == is.mP2F0,
                "non-inline p1f0 == p2f0", sID) && ret;
    ret = check(layer <= MAX_MCNR_LAYER, "layer") && ret;
    ret = check(bIsPureME || isValid(cfg.mDSMode), "dsMode") && ret;
  }
  ret = check(isValid(prop.mInMode, prop.mOutMode), "ioMode") && ret;
  ret = check(!bIsPureME || !prop.mIsInWarp, "PureME") && ret;

  ret = check(!prop.mIsSMVR || !prop.mIsEarlyEnque, "earlyMode && smvr)") &&
        ret;
  ret = check(!prop.mIsSMVR || !prop.mIsInWarp, "inWarp && smvr)") && ret;
  return ret;
}

bool validate(const P2Usage& p2) {
  bool ret = true;
  if (p2.mProperty.mOutMode == OutMode::MCNR) {
    ret = check(p2.mVBISizes.size() >= 2, "vbi sizes") && ret;
    ret = check(p2.mVBISizes[1] == p2.mVBISizes[2], "vbi [1==2]") && ret;
    ret = check(p2.mWTSizes.size(), "wt sizes") && ret;
    ret = check(p2.mWTSizes[0].size(), "wt[0] size") && ret;
  }
  return ret;
}

static InMode refineInMode(const InSize& inSize) {
  int f0 = inSize.mP1F0.size();
  int f1 = inSize.mP1F1.size();
  int me = inSize.mP1ME.size();
  return (f0 && f1 && me) ? InMode::F0_F1_ME
         : (f0 && f1) ? InMode::F0_F1
         : (f0 && me) ? InMode::F0_ME
         : f0 ? InMode::F0 : InMode::UNKNOWN;
}

InMode toDefaultInMode(const InSizeMap& inSizeMap) {
  bool f0 = true;
  bool f1 = true;
  bool me = true;
  for (const auto& it : inSizeMap) {
    f0 = f0 && it.second.mP1F0.size();
    f1 = f1 && it.second.mP1F1.size();
    me = me && it.second.mP1ME.size();
  }
  return (f0 && f1 && me) ? InMode::F0_F1_ME
         : (f0 && f1) ? InMode::F0_F1
         : (f0 && me) ? InMode::F0_ME
         : f0 ? InMode::F0 : InMode::UNKNOWN;
}

bool is4K(const InSizeMap& inSizeMap) {
  bool is4K = false;
  for (const auto& it : inSizeMap) {
    is4K = is4K || (it.second.mP1F0.w >= 3840);
  }
  return is4K;
}

bool is8K(const InSizeMap& inSizeMap) {
  bool is8K = false;
  for (const auto& it : inSizeMap) {
    is8K = is8K || (it.second.mP1F0.w >= 7680);
  }
  return is8K;
}

#define ROUND_16_ALIGN(x) (static_cast<int>(std::round(1. * x / 16)) << 4)
#define FLOOR_16_ALIGN(x) (static_cast<int>(x)                  & (~0xf))
#define FLOOR_2_ALIGN(x)  (static_cast<int>(x)                  & (~0x1))
#define CEIL_16_ALIGN(x)  (static_cast<int>(std::ceil(x) + 0xf) & (~0xf))
#define CEIL_2_ALIGN(x)   (static_cast<int>(std::ceil(x) + 0x1) & (~0x1))

static MSize calcMESize(const MSize& f0, const MUINT32& downRatio) {
  MY_LOGF_IF(!f0, "Invalid f0(%dx%d)", f0.w, f0.h);

  MSize f1 = applyFnRule(f0, downRatio);
  const int& w = f0.w <  F0_HD_WIDTH   ? P1_ME_LT_WIDTH :
                 f1.w >= P1_ME_WIDTH   ? P1_ME_WIDTH :
                 f1.w >= P2_ME_PFT_THD ? FLOOR_16_ALIGN(f1.w) :
                                         P2_ME_PFT_THD;
  const double& rawH = 1. * w * f0.h / f0.w;
  int && h = ROUND_16_ALIGN(rawH);

  if (h > (f1.w >= P2_ME_PFT_THD ? f1.h : f0.h)) {
    h = FLOOR_16_ALIGN(rawH);
  }

  return MSize(w, h);
}

InSize calcP1MESizeNIL(const InSize& in, const MUINT32& downRatio) {
  InSize out = in;

  MY_LOGF_IF(!out.mP1F0, "Invalid p1f0(%dx%d)", out.mP1F0.w, out.mP1F0.h);

  out.mP2F0 = out.mP1F0;

  if (!out.mP1F1) out.mP2F1 = out.mP1F1 = applyFnRule(out.mP1F0, downRatio);

  out.mP2ME = out.mP1ME = calcMESize(out.mP1F0, downRatio);

  MY_LOGD("downRatio=%u "
          "Out: p1f0(%dx%d) p1f1(%dx%d) p1me(%dx%d) "
          "p2f0(%dx%d) p2f1(%dx%d) p2me(%dx%d) ",
          downRatio,
          out.mP1F0.w, out.mP1F0.h,
          out.mP1F1.w, out.mP1F1.h,
          out.mP1ME.w, out.mP1ME.h,
          out.mP2F0.w, out.mP2F0.h,
          out.mP2F1.w, out.mP2F1.h,
          out.mP2ME.w, out.mP2ME.h);

  return out;
}

InSize calcP2MESize(const InSize& in, const MUINT32& downRatio) {
  InSize out = in;

  MY_LOGF_IF(!out.mP2F0, "Invalid p2f0(%dx%d)", out.mP2F0.w, out.mP2F0.h);

  out.mP1F0 = out.mP2F0;

  if (!out.mP2F1) out.mP1F1 = out.mP2F1 = applyFnRule(out.mP2F0, downRatio);

  out.mP1ME = out.mP2ME = calcMESize(out.mP2F0, downRatio);

  MY_LOGD("downRatio=%u "
          "Out: p1f0(%dx%d) p1f1(%dx%d) p1me(%dx%d) "
          "p2f0(%dx%d) p2f1(%dx%d) p2me(%dx%d) ",
          downRatio,
          out.mP1F0.w, out.mP1F0.h,
          out.mP1F1.w, out.mP1F1.h,
          out.mP1ME.w, out.mP1ME.h,
          out.mP2F0.w, out.mP2F0.h,
          out.mP2F1.w, out.mP2F1.h,
          out.mP2ME.w, out.mP2ME.h);

  return out;
}

InSize calcMESizeIL(const InSize& in,
                    const MSizeF& warpRatio,
                    const MUINT32& downRatio,
                    MBOOL usePFT) {
  InSize out = in;

  MY_LOGF_IF(!out.mP1F0, "Invalid p1f0(%dx%d)", out.mP1F0.w, out.mP1F0.h);
  MY_LOGF_IF(out.mP1F0.w < F0_HD_WIDTH, "Cannot use inline mode when f0 < HD");

  if (!out.mP2F0)
    out.mP2F0 = MSize(CEIL_2_ALIGN(1.f * out.mP1F0.w * warpRatio.w),
                      CEIL_2_ALIGN(1.f * out.mP1F0.h * warpRatio.h));
  if (!out.mP1F1) out.mP1F1 = applyFnRule(out.mP1F0, downRatio);
  if (!out.mP2F1) out.mP2F1 = applyFnRule(out.mP2F0, downRatio);

  // overwrite pft according to p1f1
  usePFT = usePFT && out.mP1F1.w >= P2_ME_PFT_THD;

  // calculate p1mew
  out.mP1ME.w =
    (!usePFT || out.mP1F1.w >= P1_ME_WIDTH) ? P1_ME_WIDTH : out.mP1F1.w;

  // overwrite pft according to p2me
  if (out.mP1ME.w != P1_ME_WIDTH) {
    const double& rawW = 1. * out.mP1ME.w * warpRatio.w;
    int&& w = CEIL_16_ALIGN(rawW);

    if (w > out.mP2F1.w) {
      w = FLOOR_16_ALIGN(rawW);
    }

    // properly overwrite p1mew
    if (w < P2_ME_PFT_THD) {
      usePFT = false;
      out.mP1ME.w = P1_ME_WIDTH;
    }
  }

  // calculate p1meh
  {
    const double& rawH = 1. * out.mP1ME.w * out.mP1F0.h / out.mP1F0.w;
    int&& h = CEIL_2_ALIGN(rawH);

    // one more chance to reduce power (use p1f1 gen p1me)
    if (usePFT && out.mP1F1.h < h) {
      h = FLOOR_2_ALIGN(rawH);
    }

    out.mP1ME.h = h;
  }

  // calculate p2mew
  const double& rawW = 1. * out.mP1ME.w * warpRatio.w;
  int&& w = CEIL_16_ALIGN(rawW);

  const int& refW =
    (usePFT || out.mP1F1.w >= P1_ME_WIDTH) ? out.mP2F1.w : out.mP2F0.w;

  if (w > refW) {
    w = FLOOR_16_ALIGN(rawW);
  }

  out.mP2ME.w = w;

  // calculate p2meh
  const double& rawH = 1. * out.mP2ME.w * out.mP2F0.h / out.mP2F0.w;
  int&& h = ROUND_16_ALIGN(rawH);

  const int& refH =
    (usePFT || out.mP1F1.w >= P1_ME_WIDTH) ? out.mP2F1.h : out.mP2F0.h;

  if (h > refH) {
    h = FLOOR_16_ALIGN(rawH);
  }

  out.mP2ME.h = h;

  MY_LOGD("warpRatio(%fx%f) downRatio=%u usePFT=%d "
          "Out: p1f0(%dx%d) p1f1(%dx%d) p1me(%dx%d) "
          "p2f0(%dx%d) p2f1(%dx%d) p2me(%dx%d) ",
          warpRatio.w, warpRatio.h, downRatio, usePFT,
          out.mP1F0.w, out.mP1F0.h,
          out.mP1F1.w, out.mP1F1.h,
          out.mP1ME.w, out.mP1ME.h,
          out.mP2F0.w, out.mP2F0.h,
          out.mP2F1.w, out.mP2F1.h,
          out.mP2ME.w, out.mP2ME.h);

  return out;
}

bool checkPFTMESize(const MSize& f1Size, const MSize& meSize) {
  return meSize.w >= P2_ME_PFT_THD &&
    f1Size.w >= meSize.w && f1Size.h >= meSize.h;
}

static InSize refineInSize(const InSize& inSize,
                           const Config& cfg,
                           const Property& prop) {
  InSize out = inSize;
  bool isNonInlineMe = prop.mOutMode == MCNR::OutMode::ME && !prop.mIsInWarp;
  MY_LOGF_IF(!isNonInlineMe && (!out.mP1F0.size() || !out.mP2F0.size()),
              "ERROR! InValid p1f0(%dx%d) p2f0(%dx%d)",
              out.mP1F0.w, out.mP1F0.h, out.mP2F0.w, out.mP2F0.h);
  const MUINT32& ds0 = toFnRatio(cfg.mDSMode, 0);

  if (!out.mP2F1) {
    out.mP2F1 = applyFnRule(out.mP2F0, ds0);
  }
  if (!out.mP1F1) {
    out.mP1F1 = applyFnRule(out.mP1F0, ds0);
  }


  if (!out.mP1ME) {
    InSize rv = calcP2MESize(out, ds0);
    out.mP1ME = rv.mP1ME;
    out.mP2ME = rv.mP2ME;
  } else {
    MSizeF warpRatio(1.f * out.mP2F0.w / out.mP1F0.w,
                     1.f * out.mP2F0.h / out.mP1F0.h);
    out.mP2ME = prop.mIsInWarp ?
      calcMESizeIL(out, warpRatio, ds0, cfg.mUsePFT).mP2ME : out.mP1ME;
  }

  return out;
}

Config refineConfig(const InSize& inSize, const Config& cfg,
                    const Property& prop, const MMapSizes& mmapSizes,
                    const MCNRSizes& wtSizes) {
  Config out = cfg;
  // DSMode must not be refined
  out.mLayer = refineLayer(inSize, cfg, prop, mmapSizes, wtSizes);
  out.mUsePFT = MCNRPlatform::getInstance()->getMCNRSupportPFT() &&
                prop.mOutMode == OutMode::MCNR &&
                checkPFTMESize(inSize.mP2F1, inSize.mP2ME) && out.mUsePFT;
  out.mUseAISeg = MCNRPlatform::getInstance()->getMCNRSupportAISeg() &&
                  out.mUseAISeg;
  out.mUseAIColor = MCNRPlatform::getInstance()->getMCNRSupportAIColor() &&
                  out.mUseAISeg && out.mUseAIColor;
  if (hasMCNR(out.mDSMode) && out.mLayer != 1) {
    MY_LOGF_IF(out.mLayer < MIN_MCNR_LAYER, "After refine, layer(%d) < %d!",
               out.mLayer, MIN_MCNR_LAYER);
  }
  MY_LOGI("After refine config, PFT(%d), AISeg(%d), AIColor(%d)",
          out.mUsePFT, out.mUseAISeg, out.mUseAIColor);
  return out;
}

MSize toConfSize(const MSize& FnSize, const MSize& MEConfSize) {
  MSize ConfSize;
  ConfSize.w = (FnSize.w > MEConfSize.w) ? MEConfSize.w : FnSize.w;
  ConfSize.h = (FnSize.h > MEConfSize.h) ? MEConfSize.h : FnSize.h;
  return ConfSize;
}

MSize calcMEL1Size(const MSize& mel0) {
  return mel0 / 4;
}

MSize calcMEMMAPSize(const MSize& mel0) {
  return mel0 / 4 * 2 + MSize(1, 1);
}

static MEUsage toMEUsage(const InSize& inSize,
                         const Config& cfg,
                         const Property& prop,
                         const PlatInfo& plat) {
  MEUsage me;
  bool useHWMM = plat.mHasHWMM && cfg.mUseHWMM;
  me.mMode = !prop.mUseME ? MEMode::OFF :
             prop.mIsSMVR ? (useHWMM ? MEMode::BATCH_MODE_3 : MEMode::BATCH) :
             (prop.mIsEarlyEnque || prop.mForceMEOnePass) ? MEMode::ONE_PASS :
             isPureME(prop.mInMode, prop.mOutMode) ?
             (useHWMM ? MEMode::ONE_PASS_MODE_3 : MEMode::ONE_PASS) :
             (useHWMM ? MEMode::ONE_PASS_MODE_3 : MEMode::THREE_PASS);

  me.mL0Size = inSize.mP2ME;
  me.mL1Size = calcMEL1Size(me.mL0Size);
  me.mMILSize = me.mL0Size / 4;
  me.mConfScaleRatio = 4;
  me.mConfSize = me.mL0Size / me.mConfScaleRatio;
  me.mMV0Size = me.mL0Size / 4;
  me.mMV1Size = me.mL1Size / 4;
  me.mFmb0Size = me.mL1Size / 4;
  me.mFmb1Size = me.mFmb0Size;

  toMMapSizes(me.mMMapSizes, me.mL0Size);

  return me;
}

P2Usage toP2Usage(const InSize& inSize,
                  const Config& cfg,
                  const Property& prop,
                  const PlatInfo& plat) {
  P2Usage p2;
  p2.mProperty = prop;
  p2.mConfig = cfg;
  p2.mIOInfo = IOInfo(prop.mInMode, prop.mOutMode, prop.mMayLostMode);
  p2.mP1F0Size = inSize.mP1F0;
  p2.mP1F1Size = inSize.mP1F1;
  p2.mP1MESize = inSize.mP1ME;
  p2.mWMPSize = inSize.mWMP;
  p2.mME = toMEUsage(inSize, cfg, prop, plat);
  p2.mP1DSRatio = toRatio(p2.mP1F0Size.w, p2.mP1F1Size.w);

  toFnSizes(p2.mFnSizes, inSize, cfg.mDSMode);

  for (unsigned i = 1; i < MAX_MCNR_LAYER; ++i) {
    p2.mConfSizes[i] = toConfSize(p2.mFnSizes[i], p2.mME.mConfSize);
    p2.mVBISizes[i] = p2.mFnSizes[i];
  }
  p2.mConfSizes[0] = p2.mME.mConfSize;
  p2.mVBISizes[1] = p2.mVBISizes[2];

  p2.mIDILayer = std::max<unsigned>(cfg.mLayer, 1) - 1;
  p2.mIDISize = p2.mFnSizes[p2.mIDILayer];
  toWTInfo(p2.mWTSizes, p2.mWTRatios, p2.mFnSizes, cfg);

  for (unsigned i = 0; i < cfg.mLayer; ++i) {
    p2.mRatios[i] = toFnRatioMode(cfg.mDSMode, i);
    p2.mDSInfos[i] = DSInfo(i, cfg.mLayer, p2.mRatios[i],
                            p2.mFnSizes[i], p2.mWTRatios[i]);

    if (prop.mIDIRemoval) {
      unsigned& total = p2.mDSInfos[i].mTotal;
      total = std::min<unsigned>(MAX_MCNR_LAYER, total + 1);
    }
  }

  p2.mF0DsRatio = toFnRatio(cfg.mDSMode, 0);

  p2.mMIN1 = prop.mMIN1;
  p2.mMIN2 = prop.mMIN2;

  return p2;
}

P2UsageMap toP2UsageMap(const InSizeMap& inSizeMap,
                        const ConfigMap& configMap,
                        const Property& prop,
                        const PlatInfo& plat) {
  P2UsageMap out;
  for (const auto& it : inSizeMap) {
    InSize inSize = refineInSize(it.second, configMap.at(it.first), prop);

    P2Usage& p2 = out[it.first];
    const Config& inCfg = configMap.at(it.first);
    MMapSizes& mmapSizes = p2.mME.mMMapSizes;
    MCNRSizes& wtSizes = p2.mWTSizes;

    toMMapSizes(mmapSizes, inSize.mP2ME);

    // DSMode will not be refined.
    toFnSizes(p2.mFnSizes, inSize, inCfg.mDSMode);

    // Layer may be refined; its ok to use origin cfg here.
    toWTInfo(wtSizes, p2.mWTRatios, p2.mFnSizes, inCfg);

    Config cfg = refineConfig(inSize, inCfg, prop, mmapSizes, wtSizes);
    out[it.first] = toP2Usage(inSize, cfg, prop, plat);
  }
  return out;
}

MSize getMaxMESize() {
  return MSize(P1_ME_WIDTH, P1_ME_WIDTH);
}

}  // namespace MCNR
}  // namespace NSCam

