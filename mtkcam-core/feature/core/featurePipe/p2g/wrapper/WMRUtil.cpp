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

#include <p2g/wrapper/Wrapper.h>
#include <p2g/wrapper/WMRUtil.h>

#include <list>
#include <algorithm>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "WMRUtil"
#define PIPE_TRACE TRACE_WMR_UTIL
#include "fpipe/PipeLog.h"
#include "WarpMapResizer.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

static MUINT32 align2(float size) {
  constexpr unsigned align2 = 1;
  return ((static_cast<unsigned>(std::ceil(size)) + align2) & ~align2);
}

static MSize align2(const MSizeF& size) {
  return MSize(align2(size.w), align2(size.h));
}

static MBOOL valid(const MSize& size) {
  return (size.w && size.h);
}

static MVOID
calcWarpSize(const PEU& peu, const FrameSetting& setting,
             WMRParams& param) {
  auto& staticPass = setting.mPassData->mStaticPassValue;
  if (peu.mSWIn.mWMR_SRC_WIN) {
    param.mInfo.mRefInSize = peu.mSWIn.mWMR_SRC_WIN.get()->getImgSize();
    param.mInfo.mRefOut.s = peu.mSWIn.mWMR_SRC_WOUT_S;
  } else if (staticPass->mIsOutME) {
    param.mInfo.mRefInSize = setting.mPassData->mP1F0Desc.mTGClipOut;
    param.mInfo.mRefOut.s = staticPass->mF0DipInSize;
  }
  if (peu.mSWIn.mWMR_DST_WIN) {
    param.mInfo.mDomainSize = peu.mSWIn.mWMR_DST_WIN.get()->getImgSize();
    param.mInfo.mDomainOut.s = peu.mSWIn.mWMR_DST_WOUT_S;
  }
}


WMRParams fillWMR(const FrameSetting& setting,
                  const std::list<PEU*> peus) {
  TRACE_FUNC_ENTER();
  (void)setting;
  (void)peus;
  WMRParams params;
  TRACE_FUNC_EXIT();
  return params;
}

void fillWMR(const FrameSetting& setting,
             const PEU* peu,
             WMRParams& params) {
  TRACE_FUNC_ENTER();
  (void)setting;
  calcWarpSize(*peu, setting, params);
  params.mRatio = peu->mDSInfo.mRatio;
  // input warpmap
  params.mInfo.srcMap = peu->mSWIn.mWMRI.get()->getBufferPtr();
  // output warpmap
  if (peu->mSWOut.mWMRO) {
    peu->mSWOut.mWMRO.get()->acquire();
    params.mInfo.mMap = peu->mSWOut.mWMRO.get()->getBufferPtr();
  }
  TRACE_FUNC_EXIT();
}

bool callWMR(const WMRParams& params) {
  TRACE_FUNC_ENTER();
  P2G::WMRData::SrcDstRatio ratio =
      (params.mRatio == MCNR::DSRatio::D4) ? P2G::WMRData::RATIO_D4 :
      (params.mRatio == MCNR::DSRatio::D2) ? P2G::WMRData::RATIO_D2 :
      P2G::WMRData::RATIO_ANY;

  P2G::WMRData wmrData(
      params.mInfo.mDomainSize,
      params.mInfo.mRefInSize,
      align2(params.mInfo.mRefOut.s),
      params.mInfo.mMap,
      params.mInfo.srcMap,
      align2(params.mInfo.mDomainOut.s),
      ratio);
  if (!P2G::WMRUtil::shrinkWarpmap(wmrData)) {
    MY_LOGE("shrink warpmap failed");
  }
  TRACE_FUNC_EXIT();
  return true;
}

WMRData::WMRData(const MSize& dstSize,
                 const MSize& srcSize, const MSize& srcWarpoutSize,
                 IImageBuffer* dstWMap, const IImageBuffer* srcWMap,
                 const MSize& dstWarpoutSize,
                 SrcDstRatio ratio)
    : dstSize(dstSize),
      srcSize(srcSize),
      srcWarpoutSize(srcWarpoutSize),
      dstWMap(dstWMap),
      srcWMap(srcWMap),
      dstWarpoutSize(dstWarpoutSize),
      ratio(ratio) {}

MBOOL WMRUtil::shrinkWarpmap(WMRData& wmrData) {
  TRACE_FUNC_ENTER();
  if ((wmrData.dstWMap == NULL) || (wmrData.srcWMap == NULL) ||
      !wmrData.dstSize || !wmrData.srcSize || !wmrData.srcWarpoutSize) {
    MY_LOGW("shrinkWarpmap failed! dstMap=%p srcMap=%p dstSize[%d] "
            "srcSize[%d] srcWarpoutSize[%d] dstWarpoutSize[%d]",
      wmrData.dstWMap, wmrData.srcWMap, !!wmrData.dstSize,
      !!wmrData.srcSize, !!wmrData.srcWarpoutSize, !!wmrData.dstWarpoutSize);
    return MFALSE;
  }

  float scaleX = 0;
  float scaleY = 0;
  float scaleX_wpe = 0;
  float scaleY_wpe = 0;
  float shiftX = 0;
  float shiftY = 0;
  float shiftX_wpe = 0;
  float shiftY_wpe = 0;
  size_t strideInBytes = wmrData.srcWMap->getBufStridesInBytes(0);
  int strideW = strideInBytes / sizeof(MINT32);

  MSize warpmapSize(wmrData.srcWMap->getImgSize().w,
                    wmrData.srcWMap->getImgSize().h);
  MSize dstWarpoutSize = wmrData.dstWarpoutSize;

  if (dstWarpoutSize.w == 0 || dstWarpoutSize.h == 0) {
    float ratioW =
      static_cast<float>(wmrData.srcWarpoutSize.w) / wmrData.srcSize.w;
    float ratioFOV =
      static_cast<float>(wmrData.srcWarpoutSize.h) / wmrData.srcWarpoutSize.w;
    dstWarpoutSize.w = align2(ratioW * wmrData.dstSize.w);
    dstWarpoutSize.h = align2(ratioFOV * dstWarpoutSize.w);
  }

  scaleX = (wmrData.ratio == WMRData::RATIO_D2) ? 0.5f
           : (wmrData.ratio == WMRData::RATIO_D4) ? 0.25f
           : 0;
  if (scaleX != 0) {
    scaleY = scaleX;
    scaleX_wpe = scaleX;
    scaleY_wpe = scaleY;
    shiftX = (static_cast<float>(wmrData.dstSize.w) / scaleX
                                      - wmrData.srcSize.w) / 2;
    shiftY = (static_cast<float>(wmrData.dstSize.h) / scaleY
                                      - wmrData.srcSize.h) / 2;
    shiftX_wpe = (static_cast<float>(dstWarpoutSize.w) / scaleX_wpe
                                      - wmrData.srcWarpoutSize.w) / 2;
    shiftY_wpe = (static_cast<float>(dstWarpoutSize.h) / scaleY_wpe
                                      - wmrData.srcWarpoutSize.h) / 2;
#if 0
     MY_LOGD("scaleX=%f scaleY=%f shiftX=%f shiftY=%f scaleX_wpe=%f "
               "scaleY_wpe=%f shiftX_wpe=%f shiftY_wpe=%f",
                scaleX, scaleY, shiftX, shiftY, scaleX_wpe,
                scaleY_wpe, shiftX_wpe, shiftY_wpe);
#endif
  }

  WarpMapResizer wmr(wmrData.dstSize.w, wmrData.dstSize.h,
                     dstWarpoutSize.w, dstWarpoutSize.h,
                     wmrData.srcSize.w, wmrData.srcSize.h,
                     wmrData.srcWarpoutSize.w, wmrData.srcWarpoutSize.h,
                     warpmapSize.w, warpmapSize.h,
                     scaleX, scaleY, shiftX, shiftY,
                     scaleX_wpe, scaleY_wpe,
                     shiftX_wpe, shiftY_wpe,
                     strideW, warpmapSize.h);

  wmr.Core_WarpMapResizer(
    reinterpret_cast<MINT32*>(wmrData.dstWMap->getBufVA(0)),
    reinterpret_cast<MINT32*>(wmrData.dstWMap->getBufVA(1)),
    reinterpret_cast<MINT32*>(wmrData.srcWMap->getBufVA(0)),
    reinterpret_cast<MINT32*>(wmrData.srcWMap->getBufVA(1)));

  wmrData.dstWMap->syncCache(mcam::eCACHECTRL_FLUSH);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID WMRUtil::printWMapInfo(const IImageBuffer* warpmap, const MSize& mapSize,
    const char* name) {
  if (warpmap == NULL) {
    MY_LOGI("Warpmap[%s] is NULL!", (name != NULL) ? name : "");
    return;
  }
  MINTPTR va0 = warpmap->getBufVA(0);
  MINTPTR va1 = warpmap->getBufVA(1);

  MY_LOGD("Warpmap[%s] vertex:(%d,%d)(%d,%d)(%d,%d)(%d,%d) VA(0)=%p",
    (name != NULL) ? name : "",
    (reinterpret_cast<MINT32*>(va0)[0])/32,
    (reinterpret_cast<MINT32*>(va1)[0])/32,
    (reinterpret_cast<MINT32*>(va0)[mapSize.w * (mapSize.h - 1)])/32,
    (reinterpret_cast<MINT32*>(va1)[mapSize.w * (mapSize.h - 1)])/32,
    (reinterpret_cast<MINT32*>(va0)[mapSize.w - 1])/32,
    (reinterpret_cast<MINT32*>(va1)[mapSize.w - 1])/32,
    (reinterpret_cast<MINT32*>(va0)[mapSize.w * mapSize.h - 1])/32,
    (reinterpret_cast<MINT32*>(va1)[mapSize.w * mapSize.h - 1])/32,
    reinterpret_cast<MVOID*>(va0));
}

static MPointF getWarpPt(const MPoint& ptInMap) {
#pragma push_macro("SHIFT")
#define SHIFT 5
  return MPointF(ptInMap.x >> SHIFT, ptInMap.y >> SHIFT);
#pragma pop_macro("SHIFT")
}

PPUtil::ClipInfo WMRUtil::extractClipInfo(const IImageBuffer* warpmap) {
  PPUtil::ClipInfo clip;
  if (warpmap != NULL) {
    MINT32* xPlane = reinterpret_cast<MINT32*>(warpmap->getBufVA(0));
    MINT32* yPlane = reinterpret_cast<MINT32*>(warpmap->getBufVA(1));
    MSize mapSize = warpmap->getImgSize();
    MUINT32 stride = warpmap->getBufStridesInPixel(0);
    unsigned x0y0Index = 0;
    unsigned x0y1Index = stride * (mapSize.h - 1);
    unsigned x1y0Index = mapSize.w - 1;
    unsigned x1y1Index = (stride * (mapSize.h - 1)) + (mapSize.w - 1);
    clip.mX0Y0 = getWarpPt(MPoint(xPlane[x0y0Index], yPlane[x0y0Index]));
    clip.mX0Y1 = getWarpPt(MPoint(xPlane[x0y1Index], yPlane[x0y1Index]));
    clip.mX1Y0 = getWarpPt(MPoint(xPlane[x1y0Index], yPlane[x1y0Index]));
    clip.mX1Y1 = getWarpPt(MPoint(xPlane[x1y1Index], yPlane[x1y1Index]));
  } else {
    MY_LOGE("warpmap is NULL!");
  }
  return clip;
}

PPUtil::ClipInfo WMRUtil::extractRawClipInfo(const IImageBuffer* warpmap) {
  PPUtil::ClipInfo clip;
  if (warpmap != NULL) {
    MINT32* xPlane = reinterpret_cast<MINT32*>(warpmap->getBufVA(0));
    MINT32* yPlane = reinterpret_cast<MINT32*>(warpmap->getBufVA(1));
    MSize mapSize = warpmap->getImgSize();
    MUINT32 stride = warpmap->getBufStridesInPixel(0);
    unsigned x0y0Index = 0;
    unsigned x0y1Index = stride * (mapSize.h - 1);
    unsigned x1y0Index = mapSize.w - 1;
    unsigned x1y1Index = (stride * (mapSize.h - 1)) + (mapSize.w - 1);
    clip.mX0Y0 = MPointF(xPlane[x0y0Index], yPlane[x0y0Index]);
    clip.mX0Y1 = MPointF(xPlane[x0y1Index], yPlane[x0y1Index]);
    clip.mX1Y0 = MPointF(xPlane[x1y0Index], yPlane[x1y0Index]);
    clip.mX1Y1 = MPointF(xPlane[x1y1Index], yPlane[x1y1Index]);
  } else {
    MY_LOGE("warpmap is NULL!");
  }
  return clip;
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

