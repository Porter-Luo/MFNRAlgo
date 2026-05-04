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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "MtkCam/CoordinateTransform"

#include "pipeline/hwnode/DetectNode/coordinate/CoordinateTransform.h"
#include <mtkcam-core/feature/FaceDetection/fd_warp_convert.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include "hal/inc/camera_custom_eis.h"

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGCAT(fmt, arg...) CAM_ULOGMD("[CAT][FD] " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);

#define LANDMARK_NUM (5)

/******************************************************************************
 *
 ******************************************************************************/

CoordinateTransform::CoordinateTransform() {
  mLogLevel =
    NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.log.FDNode", 0);
}

void CoordinateTransform::setActiveArray(const MRect& activeArray) {
  mActiveArray = activeArray;
}

void CoordinateTransform::revertResult(
  MtkCameraFaceMetadata* meta,
  const MRect& cropInfo,
  const std::string prefix) {
  if (meta == nullptr) {
    MY_LOGF("fd result should not be nullptr while doing convert result");
    return;
  }
#define CONVERT_X(_val) \
  _val = (_val - cropInfo.p.x) * 2000 / cropInfo.s.w - 1000
#define CONVERT_Y(_val) \
  _val = (_val - cropInfo.p.y) * 2000 / cropInfo.s.h - 1000
  for (int i = 0; i < meta->number_of_faces; i++) {
    CONVERT_X(meta->faces[i].rect[0]);  // Left
    CONVERT_Y(meta->faces[i].rect[1]);  // Top
    CONVERT_X(meta->faces[i].rect[2]);  // Right
    CONVERT_Y(meta->faces[i].rect[3]);  // Bottom
    //
    CONVERT_X(meta->faces_origin[i].rect[0]);
    CONVERT_Y(meta->faces_origin[i].rect[1]);
    CONVERT_X(meta->faces_origin[i].rect[2]);
    CONVERT_Y(meta->faces_origin[i].rect[3]);
    //
    CONVERT_X(meta->leyex0[i]);
    CONVERT_Y(meta->leyey0[i]);
    CONVERT_X(meta->leyex1[i]);
    CONVERT_Y(meta->leyey1[i]);
    CONVERT_X(meta->reyex0[i]);
    CONVERT_Y(meta->reyey0[i]);
    CONVERT_X(meta->reyex1[i]);
    CONVERT_Y(meta->reyey1[i]);
    CONVERT_X(meta->mouthx0[i]);
    CONVERT_Y(meta->mouthy0[i]);
    CONVERT_X(meta->mouthx1[i]);
    CONVERT_Y(meta->mouthy1[i]);
    CONVERT_X(meta->nosex[i]);
    CONVERT_Y(meta->nosey[i]);
    //
    CONVERT_X(meta->leyeux[i]);
    CONVERT_Y(meta->leyeuy[i]);
    CONVERT_X(meta->leyedx[i]);
    CONVERT_Y(meta->leyedy[i]);
    CONVERT_X(meta->reyeux[i]);
    CONVERT_Y(meta->reyeuy[i]);
    CONVERT_X(meta->reyedx[i]);
    CONVERT_Y(meta->reyedy[i]);
  }

  if (mLogLevel > 1) {
    std::stringstream ss;
    dumpFaceInfo(ss, meta, prefix);
    MY_LOGD("%s", ss.str().c_str());
  }

#undef CONVERT_X
#undef CONVERT_Y
}


void CoordinateTransform::convertResult(
  MtkCameraFaceMetadata* meta,
  const MRect& cropInfo,
  const std::string prefix) {
  if (meta == nullptr) {
    MY_LOGF("fd result should not be nullptr while doing convert result");
    return;
  }
#define CONVERT_X(_val) \
  _val = ((_val + 1000) * cropInfo.s.w / 2000) + cropInfo.p.x
#define CONVERT_Y(_val) \
  _val = ((_val + 1000) * cropInfo.s.h / 2000) + cropInfo.p.y
  for (int i = 0; i < meta->number_of_faces; i++) {
    CONVERT_X(meta->faces[i].rect[0]);  // Left
    CONVERT_Y(meta->faces[i].rect[1]);  // Top
    CONVERT_X(meta->faces[i].rect[2]);  // Right
    CONVERT_Y(meta->faces[i].rect[3]);  // Bottom
    //
    CONVERT_X(meta->faces_origin[i].rect[0]);
    CONVERT_Y(meta->faces_origin[i].rect[1]);
    CONVERT_X(meta->faces_origin[i].rect[2]);
    CONVERT_Y(meta->faces_origin[i].rect[3]);
    //
    CONVERT_X(meta->leyex0[i]);
    CONVERT_Y(meta->leyey0[i]);
    CONVERT_X(meta->leyex1[i]);
    CONVERT_Y(meta->leyey1[i]);
    CONVERT_X(meta->reyex0[i]);
    CONVERT_Y(meta->reyey0[i]);
    CONVERT_X(meta->reyex1[i]);
    CONVERT_Y(meta->reyey1[i]);
    CONVERT_X(meta->mouthx0[i]);
    CONVERT_Y(meta->mouthy0[i]);
    CONVERT_X(meta->mouthx1[i]);
    CONVERT_Y(meta->mouthy1[i]);
    CONVERT_X(meta->nosex[i]);
    CONVERT_Y(meta->nosey[i]);
    //
    CONVERT_X(meta->leyeux[i]);
    CONVERT_Y(meta->leyeuy[i]);
    CONVERT_X(meta->leyedx[i]);
    CONVERT_Y(meta->leyedy[i]);
    CONVERT_X(meta->reyeux[i]);
    CONVERT_Y(meta->reyeuy[i]);
    CONVERT_X(meta->reyedx[i]);
    CONVERT_Y(meta->reyedy[i]);

    // check convert result
    if (meta->faces[i].rect[0] < 0 ||
        meta->faces[i].rect[0] >= meta->faces[i].rect[2] ||
        meta->faces[i].rect[2] > cropInfo.p.x + cropInfo.s.w ||
        meta->faces[i].rect[2] <= meta->faces[i].rect[0] ||
        meta->faces[i].rect[1] < 0 ||
        meta->faces[i].rect[1] >= meta->faces[i].rect[3] ||
        meta->faces[i].rect[3] > cropInfo.p.y + cropInfo.s.h ||
        meta->faces[i].rect[3] <= meta->faces[i].rect[1]) {
      MY_LOGE(
        "face rect[%d]: (%d, %d, %d, %d) is out of scope",
        i, meta->faces[i].rect[0], meta->faces[i].rect[1],
        meta->faces[i].rect[2], meta->faces[i].rect[3]);
    }
  }

  if (mLogLevel > 1) {
    std::stringstream ss;
    dumpFaceInfo(ss, meta, prefix);
    MY_LOGD("%s", ss.str().c_str());
  }

#undef CONVERT_X
#undef CONVERT_Y
}


void CoordinateTransform::calculateMainCamUICrop(
  MainUICropParam const& in,
  MRect& cropRegion) {
  // calculate current zoom ratio of fdyuv crop
  float fdZoomRatioW =
    in.sensorSize.w / static_cast<float>(in.tgCropRegion.s.w) / in.degreeRatioW;
  float fdZoomRatioH =
    in.sensorSize.h / static_cast<float>(in.tgCropRegion.s.h) / in.degreeRatioH;
  float fdZoomRatio =
    (fdZoomRatioW < fdZoomRatioH) ? fdZoomRatioW : fdZoomRatioH;
  float appZoomRatio =
    static_cast<float>(in.mainCamActiveArray.s.w) / in.appScalerCrop.s.w;
  MY_LOGD_IF(mLogLevel > 1, "FD Zoom ratio(%f), App Zoom ratio(%f)",
                        fdZoomRatio, appZoomRatio);
  if (appZoomRatio < fdZoomRatio) fdZoomRatio = appZoomRatio;

  // calculate the corresponding crop region under main cam active array
  // with FD zoom ratio
  if ((in.tgCropRegion.s.w * in.mainCamActiveArray.s.h) >=
        (in.tgCropRegion.s.h * in.mainCamActiveArray.s.w)) {
    // letterbox, crop height
    cropRegion.s.w = in.mainCamActiveArray.s.w / fdZoomRatio;
    cropRegion.s.h =
      in.mainCamActiveArray.s.w * in.tgCropRegion.s.h /
      in.tgCropRegion.s.w / fdZoomRatio;
  } else {
    // pillarbox, crop width
    cropRegion.s.h = in.mainCamActiveArray.s.h / fdZoomRatio;
    cropRegion.s.w =
      in.mainCamActiveArray.s.h * in.tgCropRegion.s.w /
      in.tgCropRegion.s.h / fdZoomRatio;
  }

  cropRegion.p.x = (in.mainCamActiveArray.s.w - cropRegion.s.w) / 2;
  cropRegion.p.y = (in.mainCamActiveArray.s.h - cropRegion.s.h) / 2;

  if (mLogLevel > 1) {
    std::stringstream ss;
    dumpRectInfo(ss, mActiveArray, "Current cam: Active Array");
    dumpRectInfo(ss, in.mainCamActiveArray, "Base cam: Active Array");
    dumpRectInfo(ss, in.tgCropRegion, "TG crop on Current cam AA");
    dumpRectInfo(ss, in.appScalerCrop, "Zoom crop on Base cam AA");
    dumpRectInfo(ss, cropRegion, "Current cam FOV remapping on Base cam AA");
    MY_LOGD("%s", ss.str().c_str());
  }
}

bool CoordinateTransform::
eisWarpTransform(
  EISCache* eisCache,
  const MRect& appScalerCrop,
  MtkCameraFaceMetadata* meta) {
  if (eisCache == nullptr) {
    MY_LOGF("EISCache should not be nullptr while doing warp transform");
    return false;
  }
  if (meta == nullptr) {
    MY_LOGF("face result should not be nullptr while doing warp transform");
    return false;
  }

  const auto& eisCropInfo = eisCache->getEISCrop();

  auto transformPoint = [=](int& x, int& y) {
    MPoint pin(x, y);
    MPoint pout(0, 0);
    eisCache->warpCoordinateTransform(pin, pout);
    x = pout.x;
    y = pout.y;
  };

  auto checkEISWarp = [=]() {
    // check if EIS warp map is valid or not
    MPoint fakeIn(0, 0);
    MPoint fakeOut(0, 0);
    bool doEISWarp = false;
    doEISWarp = eisCache->warpCoordinateTransform(fakeIn, fakeOut);
    if (doEISWarp) {
      return true;
    } else {
      MY_LOGW("EIS on, but warp map is invalid!");
      return false;
    }
  };

  if (checkEISWarp()) {
    for (int i = 0; i < meta->number_of_faces; ++i) {
      // transform face rect
      transformPoint(meta->faces[i].rect[0], meta->faces[i].rect[1]);
      transformPoint(meta->faces[i].rect[2], meta->faces[i].rect[3]);

      if (i >= LANDMARK_NUM) {
        continue;
      }
      // transform eyes
      transformPoint(meta->leyex0[i], meta->leyey0[i]);
      transformPoint(meta->leyex1[i], meta->leyey1[i]);
      transformPoint(meta->leyeux[i], meta->leyeuy[i]);
      transformPoint(meta->leyedx[i], meta->leyedy[i]);
      transformPoint(meta->reyex0[i], meta->reyey0[i]);
      transformPoint(meta->reyex1[i], meta->reyey1[i]);
      transformPoint(meta->reyeux[i], meta->reyeuy[i]);
      transformPoint(meta->reyedx[i], meta->reyedy[i]);
      // transform nose
      transformPoint(meta->nosex[i], meta->nosey[i]);
      // transform mouth
      transformPoint(meta->mouthx0[i], meta->mouthy0[i]);
      transformPoint(meta->mouthx1[i], meta->mouthy1[i]);
    }

    // Debug face rect after warp
    if (mLogLevel > 1) {
      for (int i = 0; i < meta->number_of_faces; i++) {
        MY_LOGD("After warp transform: Face[%d] = (%d, %d, %d, %d)", i,
          meta->faces[i].rect[0], meta->faces[i].rect[1],
          meta->faces[i].rect[2], meta->faces[i].rect[3]);
      }
    }
    // After dealing with EIS, revert: EIS buffer domain -> UI domain
    transWarpResultToUI(eisCropInfo, appScalerCrop, meta);
    return true;
  }
  return false;
}

bool CoordinateTransform::
eisWarpTransform(
  EISCache* eisCache,
  const MRect& appScalerCrop,
  std::vector<MPoint>& points,
  int logLevel) {
  if (eisCache == nullptr) {
    MY_LOGF("EISCache should not be nullptr while doing warp transform");
    return false;
  }

  const auto& eisCropInfo = eisCache->getEISCrop();

  for (MPoint& pin : points) {
    MPoint pout(0, 0);
    eisCache->warpCoordinateTransform(pin, pout);
    if (logLevel) {
      MY_LOGD("Before warp(%d, %d) / After warp(%d, %d)",
              pin.x, pin.y, pout.x, pout.y);
    }
    pin.x = pout.x;
    pin.y = pout.y;
  }

  transWarpResultToUI(eisCropInfo, appScalerCrop, points, logLevel);
  return true;
}

void CoordinateTransform::calculateScaleAndOffset(
  const MRect& appScalerCrop,
  const MRectF& displayCrop,
  int& scale_x100,
  int& offsetX,
  int& offsetY
) {
  MPoint pout;
  MRect mainAA;
  mainAA.p.x = mainAA.p.y = 0;
  mainAA.s.w = appScalerCrop.s.w + 2 * appScalerCrop.p.x;
  mainAA.s.h = appScalerCrop.s.h + 2 * appScalerCrop.p.y;

  if ((displayCrop.s.w * appScalerCrop.s.h) <
      (displayCrop.s.h * appScalerCrop.s.w)) {  // pillar-box
    scale_x100 = appScalerCrop.s.h * 100 / displayCrop.s.h;
    offsetX = (mainAA.s.w - (displayCrop.s.w * scale_x100 / 100)) / 2;
    offsetY = (mainAA.s.h - appScalerCrop.s.h) / 2;
  } else if ((displayCrop.s.w * appScalerCrop.s.h) >=
             (displayCrop.s.h * appScalerCrop.s.w)) {  // letter-box
    scale_x100 = appScalerCrop.s.w * 100 / displayCrop.s.w;
    offsetX = (mainAA.s.w - appScalerCrop.s.w) / 2;
    offsetY = (mainAA.s.h - (displayCrop.s.h * scale_x100 / 100)) / 2;
  }
}


void CoordinateTransform::transWarpResultToUI(
  const EISCache::EISCrop& eisCropInfo,
  const MRect& appScalerCrop,
  MtkCameraFaceMetadata* meta
) {
  MRectF displayCrop = eisCropInfo.warpOutCrop;
  // check if display crop is valid
  if (displayCrop.p.x < 0 || displayCrop.p.y < 0 ||
      displayCrop.s.w <= 0 || displayCrop.s.h < 0 ||
      displayCrop.s.w > eisCropInfo.warpOutSize.w ||
      displayCrop.s.h > eisCropInfo.warpOutSize.h) {
    MY_LOGW("Unexpected EIS warp out crop");
    displayCrop.p.x = 0;
    displayCrop.p.y = 0;
    displayCrop.s.w = eisCropInfo.warpOutSize.w;
    displayCrop.s.h = eisCropInfo.warpOutSize.h;
  }

  int scale_x100 = 100;
  int offsetX = 0;
  int offsetY = 0;
  calculateScaleAndOffset(appScalerCrop, displayCrop,
                          scale_x100, offsetX, offsetY);
  MY_LOGD_IF(mLogLevel > 1, "displayCrop(%f, %f, %fx%f), scale_x100:%d, "
    "offset2AA(%d, %d)",
    displayCrop.p.x, displayCrop.p.y, displayCrop.s.w, displayCrop.s.h,
    scale_x100, offsetX, offsetY);

  auto transformPoint = [&](int& x, int& y) {
    x -= displayCrop.p.x;
    y -= displayCrop.p.y;
    x = x * scale_x100 / 100 + offsetX;
    y = y * scale_x100 / 100 + offsetY;
  };

  // Transform points from displayCrop domain to app scaler crop domain
  for (int i = 0; i < meta->number_of_faces; i++) {
    // transform face rect
    transformPoint(meta->faces[i].rect[0], meta->faces[i].rect[1]);
    transformPoint(meta->faces[i].rect[2], meta->faces[i].rect[3]);

    if (i >= LANDMARK_NUM) {
      continue;
    }
    // transform eyes
    transformPoint(meta->leyex0[i], meta->leyey0[i]);
    transformPoint(meta->leyex1[i], meta->leyey1[i]);
    transformPoint(meta->leyeux[i], meta->leyeuy[i]);
    transformPoint(meta->leyedx[i], meta->leyedy[i]);
    transformPoint(meta->reyex0[i], meta->reyey0[i]);
    transformPoint(meta->reyex1[i], meta->reyey1[i]);
    transformPoint(meta->reyeux[i], meta->reyeuy[i]);
    transformPoint(meta->reyedx[i], meta->reyedy[i]);
    // transform nose
    transformPoint(meta->nosex[i], meta->nosey[i]);
    // transform mouth
    transformPoint(meta->mouthx0[i], meta->mouthy0[i]);
    transformPoint(meta->mouthx1[i], meta->mouthy1[i]);
  }

  // Debug face rect after tranformation to UI
  if (mLogLevel > 1) {
    for (int i = 0; i < meta->number_of_faces; i++) {
      MY_LOGD("EIS warp transform to UI: Face[%d] = (%d, %d, %d, %d)", i,
        meta->faces[i].rect[0], meta->faces[i].rect[1],
        meta->faces[i].rect[2], meta->faces[i].rect[3]);
    }
  }
}

void CoordinateTransform::transWarpResultToUI(
  const EISCache::EISCrop& eisCropInfo,
  const MRect& appScalerCrop,
  std::vector<MPoint>& points,
  int logLevel
) {
  MRectF displayCrop = eisCropInfo.warpOutCrop;
  // check if display crop is valid
  if (displayCrop.p.x < 0 || displayCrop.p.y < 0 ||
      displayCrop.s.w <= 0 || displayCrop.s.h < 0 ||
      displayCrop.s.w > eisCropInfo.warpOutSize.w ||
      displayCrop.s.h > eisCropInfo.warpOutSize.h) {
    MY_LOGW("Unexpected EIS warp out crop");
    displayCrop.p.x = 0;
    displayCrop.p.y = 0;
    displayCrop.s.w = eisCropInfo.warpOutSize.w;
    displayCrop.s.h = eisCropInfo.warpOutSize.h;
  }

  int scale_x100 = 100;
  int offsetX = 0;
  int offsetY = 0;
  calculateScaleAndOffset(appScalerCrop, displayCrop,
                          scale_x100, offsetX, offsetY);
  MY_LOGD_IF(logLevel, "displayCrop(%f, %f, %fx%f), scale_x100:%d, "
    "offset2AA(%d, %d)",
    displayCrop.p.x, displayCrop.p.y, displayCrop.s.w, displayCrop.s.h,
    scale_x100, offsetX, offsetY);

  // Transform points from displayCrop domain to app scaler crop domain
  for (MPoint& point : points) {
    point.x -= displayCrop.p.x;
    point.y -= displayCrop.p.y;
    point.x = point.x * scale_x100 / 100 + offsetX;
    point.y = point.y * scale_x100 / 100 + offsetY;
  }
}

void CoordinateTransform::transTGCropToWarpInDomain(
  EISCache* eisCache,
  MRect& tgCrop,
  MRect& tgCropOnWarpIn
) {
  if (!eisCache) {
    MY_LOGE("Cannot get the pointer of eis cache!");
    return;
  }

  auto warpInCrop = eisCache->getEISCrop().warpInCrop;
  auto warpInSize = eisCache->getEISCrop().warpInSize;
  MY_LOGD_IF(mLogLevel > 1,
    "EIS WarpIn Crop(%d, %d, %dx%d), WarpIn Size(%dx%d)",
    warpInCrop.p.x, warpInCrop.p.y, warpInCrop.s.w, warpInCrop.s.h,
    warpInSize.w, warpInSize.h);

  // transform crop from tg domain to eis warp in buffer domain
  int resizeScaleW_x100 =
    warpInCrop.s.w * 100 / warpInSize.w;
  int resizeScaleH_x100 =
    warpInCrop.s.h * 100 / warpInSize.h;
  tgCropOnWarpIn.s.w = tgCrop.s.w * 100 / resizeScaleW_x100;
  tgCropOnWarpIn.s.h = tgCrop.s.h * 100 / resizeScaleH_x100;
  tgCropOnWarpIn.p.x =
    (warpInSize.w - tgCropOnWarpIn.s.w) / 2;
  tgCropOnWarpIn.p.y =
    (warpInSize.h - tgCropOnWarpIn.s.h) / 2;
}

void CoordinateTransform::dumpRectInfo(
  std::stringstream& ss,
  MRect rect,
  const std::string prefix
) {
  ss << "/ " << prefix << " ";
  ss << "Rect(" << rect.p.x << "," << rect.p.y << ","
                << rect.s.w << "x" << rect.s.h << ")";
}

void CoordinateTransform::dumpFaceInfo(std::stringstream& ss,
                MtkCameraFaceMetadata* meta,
                const std::string prefix
  ) {
  ss << prefix;
  for (int i = 0; i < meta->number_of_faces; i++) {
    ss << "/Face index[" << i << "] ("
                         << "Left:" << meta->faces[i].rect[0] << ", "
                         << "Top:" << meta->faces[i].rect[1] << ", "
                         << "Right:" << meta->faces[i].rect[2] << ", "
                         << "Bottom:" << meta->faces[i].rect[3] << "), "
       << "Origin Face index[" << i << "] ("
                         << "Left:" << meta->faces_origin[i].rect[0] << ", "
                         << "Top:" << meta->faces_origin[i].rect[1] << ", "
                         << "Right:" << meta->faces_origin[i].rect[2] << ", "
                         << "Bottom:" << meta->faces_origin[i].rect[3] << ")\n";
  }
}

