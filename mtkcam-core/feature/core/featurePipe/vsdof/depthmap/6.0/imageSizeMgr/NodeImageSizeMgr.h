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

#ifndef FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_IMAGESIZEMGR_NODEIMAGESIZEMGR_H_
#define FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_IMAGESIZEMGR_NODEIMAGESIZEMGR_H_

#include <memory>
#include <string>
#include <sstream>

#include "mtkcam-interfaces/feature/stereo/hal/StereoArea.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

struct ImageSizeQueryParam_T {
  using SCENARIO_T = StereoHAL::ENUM_STEREO_SCENARIO;

  MSize inSize               = MSize(0, 0);
  MSize outSize              = MSize(0, 0);
  bool isMain                = false;
  NSCam::EImageFormat format = eImgFmt_NV12;
  STEREO_DMA_PORT dmaPort    = STEREO_DMA_PORT::DEFAULT;
  float previewCropRatio     = 1.0f;
  SCENARIO_T scenario        = StereoHAL::eSTEREO_SCENARIO_UNKNOWN;
  NSCam::MRect p1Crop_M      = NSCam::MRect();
  NSCam::MSize p1OutSize_M   = NSCam::MSize();
  NSCam::MRect p1Crop_S      = NSCam::MRect();
  NSCam::MSize p1OutSize_S   = NSCam::MSize();

  ImageSizeQueryParam_T(const MSize _inSize,
                        const MSize _outSize,
                        const bool _isMain,
                        const NSCam::EImageFormat _format,
                        const STEREO_DMA_PORT _dmaPort,
                        const float _previewCropRatio,
                        const SCENARIO_T _scenario,
                        const NSCam::MRect _p1Crop_M,
                        const NSCam::MSize _p1OutSize_M,
                        const NSCam::MRect _p1Crop_S,
                        const NSCam::MSize _p1OutSize_S)
      : inSize(_inSize),
        outSize(_outSize),
        isMain(_isMain),
        format(_format),
        dmaPort(_dmaPort),
        previewCropRatio(_previewCropRatio),
        scenario(_scenario),
        p1Crop_M(_p1Crop_M),
        p1OutSize_M(_p1OutSize_M),
        p1Crop_S(_p1Crop_S),
        p1OutSize_S(_p1OutSize_S) {}

  std::string toStr() const {
    std::ostringstream oss;
    oss << ".inSize="           << inSize.w  << "x" << inSize.h    << " "
        << ".outSize="          << outSize.w << "x" << outSize.h   << " "
        << ".isMain="           << isMain                          << " "
        << ".format="           << std::hex  << format << std::dec << " "
        << ".dmaPort="          << toStereoDmaPortStr(dmaPort)     << " "
        << ".previewCropRatio=" << previewCropRatio                << " "
        << ".scenario="         << toStereoScenarioStr(scenario)   << " "
        << ".p1Info_M={"        << p1Crop_M.p.x                    << " "
                                << p1Crop_M.p.y                    << " "
                                << p1Crop_M.s.w                    << " "
                                << p1Crop_M.s.h                    << " "
                                << p1OutSize_M.w                   << " "
                                << p1OutSize_M.h                   << "} "
        << ".p1Info_S={"        << p1Crop_S.p.x                    << " "
                                << p1Crop_S.p.y                    << " "
                                << p1Crop_S.s.w                    << " "
                                << p1Crop_S.s.h                    << " "
                                << p1OutSize_S.w                   << " "
                                << p1OutSize_S.h                   << "}";
    return oss.str();
  }
};

class NodeImageSizeMgr : public std::enable_shared_from_this<NodeImageSizeMgr> {
 public:
  using SCENARIO_T = StereoHAL::ENUM_STEREO_SCENARIO;
  using AREA_T = StereoHAL::StereoArea;

  explicit NodeImageSizeMgr(const SCENARIO_T scenario);
  virtual ~NodeImageSizeMgr();

  AREA_T getRunTimeImageSize(const ENUM_BUFFER_NAME name,
                             const bool isSlant,
                             const float pvCropRatio) const;
  void getRunTimeImageSize(const ImageSizeQueryParam_T& param,
                           NSCam::MRect& outP2Crop,
                           NSCam::MSize& outSize) const;

 public:
  std::shared_ptr<NodeImageSizeMgr> getPtr() { return shared_from_this(); }

 private:
  const SCENARIO_T __SCENARIO;
};

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_VSDOF_DEPTHMAP_6_0_IMAGESIZEMGR_NODEIMAGESIZEMGR_H_
