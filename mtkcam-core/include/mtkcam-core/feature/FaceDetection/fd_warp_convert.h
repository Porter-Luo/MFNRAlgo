/* Copyright Statement:
 *  Copyright [2020] <MediaTek>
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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_FACEDETECTION_FD_WARP_CONVERT_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_FACEDETECTION_FD_WARP_CONVERT_H_

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <faces.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-halif/def/UITypes.h>

/******************************************************************************
 *
 ******************************************************************************/

namespace NSCam {
namespace FDUtil {

struct InResizeParam {
  bool flagInResize;
  MPoint resizeOffset;
  MSize resizeScale;
};

struct OutResizeParam {
  bool flagOutResize;
  MPoint resizeOffset;
  MSize resizeScale;
};

struct WarpParam {
  bool flagWarp;
  int* warpXArray;
  int* warpYArray;
  MSize warpMapSize;
  MSize warpBufferSize;
  int warpStride;
  MSize outSize;
};

// internal function, should not be used by user
inline void search_located_grid(int, int, int*, int*,
                                int, int, int, int*, int*);
inline void approx_bilinear(int, int, int64_t*, int*, int*,
                            int*, int*, int*, int*);

inline void fwAlgoCalculate_CoordinateTransformByWarpInfo(
  int* Pin, int Npixel,
  const InResizeParam& inResizeParam,
  const WarpParam& warpParam,
  OutResizeParam& outResizeParam,
  int* Pout) {
  int* Ptemp = Pin;

  if (!(inResizeParam.flagInResize ||
        warpParam.flagWarp ||
        outResizeParam.flagOutResize)) {
    for (int i = 0; i < Npixel; i++) {
      Pout[i * 2 + 0] = Pin[i * 2 + 0];
      Pout[i * 2 + 1] = Pin[i * 2 + 1];
    }
  }

  // crop/resize before warpping
  if (inResizeParam.flagInResize) {
    for (int i = 0; i < Npixel; i++) {
      Pout[i * 2 + 0] =
        ((Pin[i * 2 + 0] - inResizeParam.resizeOffset.x)
        * inResizeParam.resizeScale.w + 512) / 1024;
      Pout[i * 2 + 1] =
        ((Pin[i * 2 + 1] - inResizeParam.resizeOffset.y)
        * inResizeParam.resizeScale.h + 512) / 1024;
    }
    Ptemp = Pout;
  }
  // warp
  if (warpParam.flagWarp) {
    int warpGridSize = warpParam.warpStride * warpParam.warpMapSize.h;
    if (warpGridSize != warpParam.warpBufferSize.w
        || warpGridSize != warpParam.warpBufferSize.h) {
      // MY_LOGF("Size mismatch, W: %d, H: %d, XSize: %d, YSize: %d",
      //         warpParam.warpMapSize.w,
      //         warpParam.warpMapSize.h,
      //         warpParam.warpBufferSize.w,
      //         warpParam.warpBufferSize.h);
      return;
    }

    int idx[4];
    int64_t dist[4];
    int gridX_p1[4];
    int gridY_p1[4];
    int gridX_p2[4];
    int gridY_p2[4];
    int x_p2;
    int y_p2;
    int idxStride = static_cast<int>(warpParam.warpStride / sizeof(int));
    int* buffer =
      reinterpret_cast<int*>(malloc(2 * warpParam.warpStride *
                                    warpParam.warpMapSize.h));
    if (!buffer) {
      return;
    }

    int Wout = (warpParam.outSize.w << 5) /
               (warpParam.warpMapSize.w - 1);
    int Hout = (warpParam.outSize.h << 5) /
               (warpParam.warpMapSize.h - 1);

    auto warpX = warpParam.warpXArray;
    auto warpY = warpParam.warpYArray;
    for (int i = 0; i < Npixel; i++) {
      search_located_grid(
        Ptemp[i * 2] << 5, Ptemp[i * 2 + 1] << 5,
        warpX, warpY,
        warpParam.warpMapSize.w, warpParam.warpMapSize.h,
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
      approx_bilinear(Ptemp[i * 2] << 5, Ptemp[i * 2 + 1] << 5,
                      dist, gridX_p1, gridY_p1, gridX_p2, gridY_p2,
                      &x_p2, &y_p2);
      Pout[i * 2 + 0] = x_p2;
      Pout[i * 2 + 1] = y_p2;
    }
    free(buffer);
    Ptemp = Pout;
  }

  // crop/resize after warping
  if (outResizeParam.flagOutResize) {
    for (int i = 0; i < Npixel; i++) {
      Pout[i * 2 + 0] =
        ((Ptemp[i * 2 + 0] - outResizeParam.resizeOffset.x) *
        outResizeParam.resizeScale.w + 512) / 1024;
      Pout[i * 2 + 1] =
        ((Ptemp[i * 2 + 1] - outResizeParam.resizeOffset.y) *
        outResizeParam.resizeScale.h + 512) / 1024;
    }
  }
}

inline void search_located_grid(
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
  } else if (minIdx >= warpStride * (warpH - 1)) {
    minIdx -= warpStride;
  }
  if (minIdx % warpStride == 0) {
    minIdx += 1;
  } else if (minIdx % warpStride == warpW - 1) {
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

inline void approx_bilinear(
  int x_p1, int /* y_p1 */, int64_t* distY,
  int* gridX_p1, int* /* gridY_p1 */, int* gridX_p2, int* gridY_p2,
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

void convertResultToTargetMode(
  MtkCameraFaceMetadata* faceResult,
  int sensorId,
  uint sensorMode
);

};  // namespace FDUtil
};  // namespace NSCam
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_FACEDETECTION_FD_WARP_CONVERT_H_
