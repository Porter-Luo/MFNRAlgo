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
 * MediaTek Inc. (C) 2018. All rights reserved.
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

#include <mtkcam-interfaces/feature/utils/FeatureCache.h>
#include <unordered_map>
#define ILOG_MODULE_TAG P2Util
#include "mtkcam-core/feature/utils/log/ILogHeader.h"
CAM_ULOG_DECLARE_MODULE_ID(_MOD_P2_INTEGRITY);
using std::unordered_map;

namespace NSCam {
namespace Feature {

MSize DSDNCache::Data::resizeP1(const MSize& p1Size) const {
  MSize out(p1Size);
  if (p1RatioMultiple < p1RatioDivider && p1RatioDivider != 0) {
    out.w = p1Size.w * p1RatioMultiple / p1RatioDivider;
    out.h = p1Size.h * p1RatioMultiple / p1RatioDivider;
    out.w &= ~1;
    out.h &= ~1;
  }
  return out;
}

DSDNCache* DSDNCache::getInstance() {
  static DSDNCache inst;
  return &inst;
}

void DSDNCache::init() {}

void DSDNCache::uninit() {}

void DSDNCache::setData(const Data& data) {
  std::lock_guard<std::mutex> _lock(mMutex);
  mData = data;
}

DSDNCache::Data DSDNCache::getData() const {
  std::lock_guard<std::mutex> _lock(mMutex);
  return mData;
}

void EISCache::init() {
}
void EISCache::uninit() {
}

void EISCache::setEISCrop(const PPUtil::ClipInfo& clipInfo,
                               const MSize& inputSize,
                               const MSize& warpOutSize,
                               const MRect& warpInCrop,
                               const MRectF& warpOutCrop,
                               const mcam::IImageBuffer* prvWMap,
                               EISCrop& cropData) {
  std::lock_guard<std::mutex> _lock(mMutex);
  MINT32 xCenter = ((clipInfo.mX0Y0.x+
                     clipInfo.mX1Y0.x+
                     clipInfo.mX0Y1.x+
                     clipInfo.mX1Y1.x) / 4) / 32;
  MINT32 yCenter = ((clipInfo.mX0Y0.y+
                     clipInfo.mX1Y0.y+
                     clipInfo.mX0Y1.y+
                     clipInfo.mX1Y1.y) / 4) / 32;
  cropData.offsetX = xCenter - (inputSize.w / 2);
  cropData.offsetY = yCenter - (inputSize.h / 2);
  cropData.leftTopX = clipInfo.mX0Y0.x;
  cropData.leftTopY = clipInfo.mX0Y0.y;
  cropData.leftDownX = clipInfo.mX0Y1.x;
  cropData.leftDownY = clipInfo.mX0Y1.y;
  cropData.rightTopX = clipInfo.mX1Y0.x;
  cropData.rightTopY = clipInfo.mX1Y0.y;
  cropData.rightDownX = clipInfo.mX1Y1.x;
  cropData.rightDownY = clipInfo.mX1Y1.y;
  // remove? +++
  cropData.displayCrop = warpOutCrop;
  // remove? ---
  cropData.wmapStrideSize.w = prvWMap->getBufStridesInPixel(0);
  cropData.wmapStrideSize.h = prvWMap->getImgSize().h;
  cropData.warpInCrop = warpInCrop;
  cropData.warpInSize = inputSize;
  cropData.warpOutSize = warpOutSize;
  cropData.warpOutCrop = warpOutCrop;

  mEISCrop = cropData;
}

EISCache::EISCrop EISCache::getEISCrop() const {
    std::lock_guard<std::mutex> _lock(mMutex);
    return mEISCrop;
}

bool EISCache::setPrevWMap(mcam::IImageBuffer* refMap,
    mcam::IImageBuffer* srcMap) {
  std::lock_guard<std::mutex> _lock(mMutex);
  if (refMap == NULL || srcMap == NULL) {
    if (refMap == NULL)
      mPrevWMap = NULL;
    return false;
  }
  MINTPTR srcVa0 = srcMap->getBufVA(0);
  MINTPTR srcVa1 = srcMap->getBufVA(1);
  MINTPTR refVa0 = refMap->getBufVA(0);
  MINTPTR refVa1 = refMap->getBufVA(1);
  memcpy(reinterpret_cast<MINT32*>(refVa0),
    reinterpret_cast<MINT32*>(srcVa0),
    mEISCrop.wmapStrideSize.w * mEISCrop.wmapStrideSize.h * sizeof(MINT32));
  memcpy(reinterpret_cast<MINT32*>(refVa1),
    reinterpret_cast<MINT32*>(srcVa1),
    mEISCrop.wmapStrideSize.w * mEISCrop.wmapStrideSize.h * sizeof(MINT32));
  mPrevWMap = refMap;
  return true;
}

bool EISCache::getPrevWMap(mcam::IImageBuffer* dstMap) {
  std::lock_guard<std::mutex> _lock(mMutex);
  if (dstMap == NULL || mPrevWMap == NULL)
    return false;
  MINTPTR srcVa0 = mPrevWMap->getBufVA(0);
  MINTPTR srcVa1 = mPrevWMap->getBufVA(1);
  MINTPTR dstVa0 = dstMap->getBufVA(0);
  MINTPTR dstVa1 = dstMap->getBufVA(1);
  memcpy(reinterpret_cast<MINT32*>(dstVa0),
    reinterpret_cast<MINT32*>(srcVa0),
    mEISCrop.wmapStrideSize.w * mEISCrop.wmapStrideSize.h * sizeof(MINT32));
  memcpy(reinterpret_cast<MINT32*>(dstVa1),
    reinterpret_cast<MINT32*>(srcVa1),
    mEISCrop.wmapStrideSize.w * mEISCrop.wmapStrideSize.h * sizeof(MINT32));
  return true;
}

bool EISCache::warpCoordinateTransform(
    const MPoint& Pin, MPoint& Pout) {
  std::lock_guard<std::mutex> _lock(mMutex);
  if (mPrevWMap == NULL) {
    return false;
  }
  bool flagInResize = true;
  bool flagWarp = true;
  bool flagOutResize = false;
  MPoint resizeOffset(0, 0);
  MSize resizeScale(1024, 1024);
  int* warpXArray = reinterpret_cast<int*>(mPrevWMap->getBufVA(0));
  int* warpYArray = reinterpret_cast<int*>(mPrevWMap->getBufVA(1));
  MSize warpMapSize = mPrevWMap->getImgSize();
  MSize warpBufferSize(mPrevWMap->getBufSizeInBytes(0),
                       mPrevWMap->getBufSizeInBytes(1));
  int warpStride = mPrevWMap->getBufStridesInBytes(0);
  MSize outSize = mEISCrop.warpOutSize;
  MPoint Ptemp = Pin;

  // MY_LOGD("debug wmap(%d,%d) warpMapSize(%dx%d) warpBufferSize(%d,%d)"
  //  "warpStride(%d) outSize(%dx%d) Ptemp[%d,%d]",
  //  warpXArray[0], warpYArray[0], warpMapSize.w, warpMapSize.h,
  //  warpBufferSize.w, warpBufferSize.h, warpStride, outSize.w, outSize.h,
  //  Ptemp.x, Ptemp.y);

  if (!(flagInResize ||
        flagWarp ||
        flagOutResize)) {
    Pout.x = Pin.x;
    Pout.y = Pin.y;
  }

  // crop/resize before warpping
  if (flagInResize) {
    Pout.x =
      ((Pin.x - resizeOffset.x)
      * resizeScale.w + 512) / 1024;
    Pout.y =
      ((Pin.y - resizeOffset.y)
      * resizeScale.h + 512) / 1024;
    Ptemp = Pout;
  }

  // warp
  if (flagWarp) {
    int warpGridSize = warpStride * warpMapSize.h;
    if (warpGridSize != warpBufferSize.w
        || warpGridSize != warpBufferSize.h) {
       MY_LOGE("Size mismatch, W: %d, H: %d, XSize: %d, YSize: %d",
               warpMapSize.w,
               warpMapSize.h,
               warpBufferSize.w,
               warpBufferSize.h);
      return false;
    }

    int idx[4];
    int64_t dist[4];
    int gridX_p1[4];
    int gridY_p1[4];
    int gridX_p2[4];
    int gridY_p2[4];
    int x_p2;
    int y_p2;
    int idxStride = static_cast<int>(warpStride / sizeof(int));
    int* buffer =
      reinterpret_cast<int*>(malloc(2 * warpStride *
                                    warpMapSize.h));
    if (buffer == NULL) {
      MY_LOGE("buffer == NULL");
      return false;
    }

    int Wout = (outSize.w << 5) /
               (warpMapSize.w - 1);
    int Hout = (outSize.h << 5) /
               (warpMapSize.h - 1);

    auto warpX = warpXArray;
    auto warpY = warpYArray;

    search_located_grid(
      Ptemp.x << 5, Ptemp.y << 5,
      warpX, warpY,
      warpMapSize.w, warpMapSize.h,
      idxStride, idx, buffer);
    gridX_p1[0] = warpX[idx[0]]; gridY_p1[0] = warpY[idx[0]];
    gridX_p1[1] = warpX[idx[1]]; gridY_p1[1] = warpY[idx[1]];
    gridX_p1[2] = warpX[idx[2]]; gridY_p1[2] = warpY[idx[2]];
    gridX_p1[3] = warpX[idx[3]]; gridY_p1[3] = warpY[idx[3]];
    gridX_p2[0] = (idx[0] % idxStride) * Wout;
    gridY_p2[0] = (idx[0] / idxStride) * Hout;
    gridX_p2[1] = (idx[1] % idxStride) * Wout;
    gridY_p2[1] = (idx[1] / idxStride) * Hout;
    gridX_p2[2] = (idx[2] % idxStride) * Wout;
    gridY_p2[2] = (idx[2] / idxStride) * Hout;
    gridX_p2[3] = (idx[3] % idxStride) * Wout;
    gridY_p2[3] = (idx[3] / idxStride) * Hout;
    dist[0] = buffer[idx[0]]; dist[1] = buffer[idx[1]];
    dist[2] = buffer[idx[2]]; dist[3] = buffer[idx[3]];
    approx_bilinear(Ptemp.x << 5, Ptemp.y << 5,
                    dist, gridX_p1, gridY_p1, gridX_p2, gridY_p2,
                    &x_p2, &y_p2);
    Pout.x = x_p2;
    Pout.y = y_p2;
    free(buffer);
    Ptemp = Pout;
  }

  // crop/resize after warping
  if (flagOutResize) {
    Pout.x =
      ((Ptemp.x - resizeOffset.x) *
      resizeScale.w + 512) / 1024;
    Pout.y =
      ((Ptemp.y - resizeOffset.y) *
      resizeScale.h + 512) / 1024;
  }
  return true;
}

inline void EISCache::search_located_grid(
  int x, int y, int* warpX, int* warpY, int warpW, int warpH,
  int warpStride, int* idx, int* buffer) {
  int distx = 0;
  int disty = 0;
  int64_t distL2 = 0;
  int minIdx = 0;
  int64_t minVal = 17179869184;
  int offset = warpStride * warpH;

  // find closest point
  for (int row = 0; row < warpH; row++) {
    for (int col = 0; col < warpW; col++) {
      distx = warpX[row * warpStride + col] - x;
      disty = warpY[row * warpStride + col] - y;
      buffer[row * warpStride + col + offset] = distx;
      buffer[row * warpStride + col] = disty;
      distL2 = static_cast<int64_t>(distx) * distx +
               static_cast<int64_t>(disty) * disty;
      if (distL2 < minVal) {
        minIdx = row * warpStride + col;
        minVal = distL2;
      }
    }
  }

  // constraint grid inside warp map
  if (minIdx < warpW) {
    minIdx += warpStride;
  }
  if (minIdx >= warpStride * (warpH - 1)) {
    minIdx -= warpStride;
  }
  if (minIdx % warpStride == 0) {
    minIdx += 1;
  }
  if (minIdx % warpStride == warpW - 1) {
    minIdx -= 1;
  }

  // search other 3 points
  if (buffer[minIdx + offset] > 0 && buffer[minIdx] >= 0) {
    idx[0] = minIdx - warpStride - 1;
    idx[1] = minIdx - warpStride;
    idx[2] = minIdx - 1;
    idx[3] = minIdx;
  } else if (buffer[minIdx + offset] >= 0 && buffer[minIdx] < 0) {
    idx[0] = minIdx - 1;
    idx[1] = minIdx;
    idx[2] = minIdx + warpStride - 1;
    idx[3] = minIdx + warpStride;
  } else if (buffer[minIdx + offset] <= 0 && buffer[minIdx] > 0) {
    idx[0] = minIdx - warpStride;
    idx[1] = minIdx - warpStride + 1;
    idx[2] = minIdx;
    idx[3] = minIdx + 1;
  } else if (buffer[minIdx + offset] < 0 && buffer[minIdx] <= 0) {
    idx[0] = minIdx;
    idx[1] = minIdx + 1;
    idx[2] = minIdx + warpStride;
    idx[3] = minIdx + warpStride + 1;
  } else {
    idx[0] = minIdx;
    idx[1] = minIdx + 1;
    idx[2] = minIdx + warpStride;
    idx[3] = minIdx + warpStride + 1;
  }
}

inline void EISCache::approx_bilinear(
  int x_p1, int y_p1, int64_t* distY,
  int* gridX_p1, int* gridY_p1, int* gridX_p2, int* gridY_p2,
  int* x_p2, int* y_p2) {
  int64_t tmpX1 = ((distY[2] * gridX_p1[0]) - (distY[0] * gridX_p1[2])) /
                  (distY[2] - distY[0]);
  int64_t tmpX2 = ((distY[3] * gridX_p1[1]) - (distY[1] * gridX_p1[3])) /
                  (distY[3] - distY[1]);
  tmpX1 -= x_p1;
  tmpX2 -= x_p1;
  *x_p2 = (tmpX2 *
           (((distY[2] * gridX_p2[0]) - (distY[0] * gridX_p2[2])) /
            (distY[2] - distY[0])) -
           tmpX1 * (((distY[3] * gridX_p2[1]) - (distY[1] * gridX_p2[3])) /
                    (distY[3] - distY[1]))) /
          (tmpX2 - tmpX1);
  *y_p2 = (tmpX2 *
           (((distY[2] * gridY_p2[0]) - (distY[0] * gridY_p2[2])) /
            (distY[2] - distY[0])) -
           tmpX1 * (((distY[3] * gridY_p2[1]) - (distY[1] * gridY_p2[3])) /
                    (distY[3] - distY[1]))) /
          (tmpX2 - tmpX1);
  *x_p2 = (*x_p2 + 16) >> 5;
  *y_p2 = (*y_p2 + 16) >> 5;
}

void EISCache::resetEISCrop() {
  std::lock_guard<std::mutex> _lock(mMutex);
  mEISCrop.offsetX = 0;
  mEISCrop.offsetY = 0;
  mEISCrop.leftTopX = 0;
  mEISCrop.leftTopY = 0;
  mEISCrop.leftDownX = 0;
  mEISCrop.leftDownY = 0;
  mEISCrop.rightTopX = 0;
  mEISCrop.rightTopY = 0;
  mEISCrop.rightDownX = 0;
  mEISCrop.rightDownY = 0;
  mEISCrop.displayCrop.clear();
  mEISCrop.wmapStrideSize.w = mEISCrop.wmapStrideSize.h = 0;

  mEISCrop.warpInCrop.clear();
  mEISCrop.warpInSize.w = mEISCrop.warpInSize.h = 0;
  mEISCrop.warpOutSize.w = mEISCrop.warpOutSize.h = 0;
  mEISCrop.warpOutCrop.clear();
}

void EISCache::setTGCrop(const int32_t& mwFrmNo, const TGCropInfo& cropInfo) {
  PoolData poolData;
  poolData.frmNo = mwFrmNo;
  poolData.cropInfo = cropInfo;
  std::lock_guard<std::mutex> _lock(mMutex);
  mPoolIndex++;
  mPoolData[mPoolIndex % POOL_SIZE] = poolData;
  mLatestTGCrop = cropInfo;
}

bool EISCache::getTGCrop(const int32_t& mwFrmNo, TGCropInfo& cropInfo) {
  std::lock_guard<std::mutex> _lock(mMutex);
  if (mPoolIndex == -1) {
    return false;
  }
  bool matched = false;
  for (int i = 0; i < POOL_SIZE; i++) {
    int index = (mPoolIndex + POOL_SIZE - i) % POOL_SIZE;
    if (mPoolData[index].frmNo == mwFrmNo &&
        mPoolData[index].cropInfo.tgCrop.s.w != 0 &&
        mPoolData[index].cropInfo.tgCrop.s.h != 0) {
      cropInfo = mPoolData[index].cropInfo;
      matched = true;
      break;
    }
  }
  return matched;
}

bool EISCache::getLatestTGCrop(TGCropInfo& cropInfo) {
  std::lock_guard<std::mutex> _lock(mMutex);
  if (mLatestTGCrop.camId == -1 ||
      mLatestTGCrop.tgCrop.s.w == 0 ||
      mLatestTGCrop.tgCrop.s.h == 0) {
    return false;
  }
  cropInfo = mLatestTGCrop;
  return true;
}

void EISCache::resetTGCrop() {
  std::lock_guard<std::mutex> _lock(mMutex);
  mLatestTGCrop.camId = -1;
  mPoolIndex = -1;
}

}  // namespace Feature
}  // namespace NSCam
