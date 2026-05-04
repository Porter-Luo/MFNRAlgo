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

#ifndef PIPELINE_HWNODE_DETECTNODE_COORDINATE_COORDINATETRANSFORM_H_
#define PIPELINE_HWNODE_DETECTNODE_COORDINATE_COORDINATETRANSFORM_H_

#include <mtkcam-halif/def/UITypes.h>
#include <mtkcam-interfaces/feature/utils/FeatureCache.h>
#include <stdint.h>
#include <faces.h>
#include <memory>
#include <vector>
#include <string>

using NSCam::MRect;
using NSCam::MRectF;
using NSCam::MSize;
using NSCam::MPoint;
using NSCam::Feature::EISCache;

class CoordinateTransform {
 public:
  struct MainUICropParam {
    MRect mainCamActiveArray;
    MRect appScalerCrop;
    MRect tgCropRegion;
    MSize sensorSize;
    float degreeRatioW;
    float degreeRatioH;
  };

 public:
  CoordinateTransform();

  ~CoordinateTransform() = default;

  /**
   * Revert fd result from crop region domain to normalized domain(-1000~+1000)
   *
   * @param[in/out] meta: fd result before / after revert
   * @param[in] cropRegion: the target crop region
   */
  void revertResult(MtkCameraFaceMetadata* meta, const MRect& cropRegion,
                    const std::string prefix);

  /**
   * Convert fd result from normalized domain(-1000~+1000) to crop region domain
   *
   * @param[in/out] meta: fd result before / after convert
   * @param[in] cropRegion: the target crop region
   */
  void convertResult(MtkCameraFaceMetadata* meta, const MRect& cropRegion,
                     const std::string prefix);

  /**
   * Give a tg crop region of specific sensor, calculate the corresponding
   * UI crop region on main cam
   *
   * @param[out] out: the corresponding UI crop region
   * @param[in] in: the necessary input parameters
   */
  void calculateMainCamUICrop(const MainUICropParam& in, MRect& out);

  /**
   * Calculate the fd result after applying EIS warp map
   *
   * @param[in/out] meta: the fd result before/after warp transform
   * @param[in] eisCache: the cache containing EIS info, include warp map
   * @param[in] appScalerCrop: the app scaler crop region
   */
  bool eisWarpTransform(EISCache* eisCache,
                        const MRect& appScalerCrop,
                        MtkCameraFaceMetadata* meta);

  /**
   * Calculate the points after applying EIS warp map
   *
   * @param[in/out] points: the points before/after warp transform
   * @param[in] eisCache: the cache containing EIS info, include warp map
   * @param[in] appScalerCrop: the app scaler crop region
   * @param[in] logLevel: the debug log level
   */
  bool eisWarpTransform(EISCache* eisCache,
                        const MRect& appScalerCrop,
                        std::vector<MPoint>& points,
                        int logLevel);

  /**
   * Transform the crop on tg domain to warp input buffer domain
   *
   * @param[out] tgCropOnWarpIn: the tg crop on warp input buffer domain
   * @param[in] eisCache: the cache containing EIS info, include warp map
   * @param[in] tgCrop: the crop on tg domain
   */
  void transTGCropToWarpInDomain(EISCache* eisCache,
                               MRect& tgCrop,
                               MRect& tgCropOnWarpIn);

  /**
   * Setter function
   *
   * @param[in] activeArray: the active array set to CoordinateTransform
   */
  void setActiveArray(const MRect& activeArray);

  static std::shared_ptr<CoordinateTransform> createInstance() {
    return std::make_shared<CoordinateTransform>();
  }

 private:
  /**
   * Calculate the scaling factor and offset between app scaler crop
   * and display crop
   *
   * @param[out] scale_x100: the scaling factor times 100
   * @param[out] offsetX: the offset on X coordinate
   * @param[out] offsetY: the offset on Y coordinate
   * @param[in] appScalerCrop: the app scaler crop region
   * @param[in] displayCrop: the display crop region
   */
  void calculateScaleAndOffset(const MRect& appScalerCrop,
                               const MRectF& displayCrop,
                               int& scale_x100,
                               int& offsetX,
                               int& offsetY);

  /**
   * Transform the fd result on warp output buffer domain to UI domain
   *
   * @param[in/out] meta: the fd result before/after warp transform
   * @param[in] eisCache: the cache containing EIS info, include warp map
   * @param[in] appScalerCrop: the app scaler crop region
   */
  void transWarpResultToUI(const EISCache::EISCrop& eisCropInfo,
                           const MRect& appScalerCrop,
                           MtkCameraFaceMetadata* meta);

  /**
   * Transform the points on warp output buffer domain to UI domain
   *
   * @param[in/out] points: the points before/after warp transform
   * @param[in] eisCache: the cache containing EIS info, include warp map
   * @param[in] appScalerCrop: the app scaler crop region
   * @param[in] logLevel: the debug log level
   */
  void transWarpResultToUI(const EISCache::EISCrop& eisCropInfo,
                           const MRect& appScalerCrop,
                           std::vector<MPoint>& points,
                           int logLevel);

  /**
   * Dump the rectangle of specific crop region
   *
   * @param[in/out] points: the points before/after warp transform
   * @param[in] rect: the rectangle of specific crop region
   */
  void dumpRectInfo(std::stringstream& ss,
                MRect rect,
                const std::string prefix);

  void dumpFaceInfo(std::stringstream& ss,
                MtkCameraFaceMetadata* meta,
                const std::string prefix);

 private:  // class member
  int mLogLevel = 0;
  MRect mActiveArray;
};

#endif  // PIPELINE_HWNODE_DETECTNODE_COORDINATE_COORDINATETRANSFORM_H_
