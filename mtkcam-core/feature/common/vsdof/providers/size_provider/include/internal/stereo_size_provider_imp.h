/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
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

/*******************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
 *AND AGREES THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK
 *SOFTWARE") RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO
 *BUYER ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 *WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 *WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 *NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 *RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED
 *IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK ONLY TO
 *SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
 *SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
 *LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
 *MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
 *REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK
 *FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
 *WITH THE LAWS OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
 *PRINCIPLES.
 ******************************************************************************/
#ifndef FEATURE_COMMON_VSDOF_PROVIDERS_SIZE_PROVIDER_INCLUDE_INTERNAL_STEREO_SIZE_PROVIDER_IMP_H_
#define FEATURE_COMMON_VSDOF_PROVIDERS_SIZE_PROVIDER_INCLUDE_INTERNAL_STEREO_SIZE_PROVIDER_IMP_H_

#include <GenSize.h>

#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/FastLogger.h"

enum {
  STEREO_AREA_WO_PADDING = false,
  STEREO_AREA_W_PADDING = true,
  STEREO_AREA_WO_ROTATE = false,
  STEREO_AREA_W_ROTATE = true,

  // Slant camera
  ROTATE_W_SLANT = true,
  ROTATE_WO_SLANT = false,
};

enum class ENUM_GENSIZE_STATUS {
  E_GET_GENSIZE_SUCCESS,
  E_GET_GENSIZE_FAILED,
  E_GET_GENSIZE_ERROR
};
static const std::string toGenSizeStatusStr(const ENUM_GENSIZE_STATUS& m) {
  switch (m) {
    case ENUM_GENSIZE_STATUS::E_GET_GENSIZE_SUCCESS:       return "GET_SUCCESS";
    case ENUM_GENSIZE_STATUS::E_GET_GENSIZE_FAILED:        return "GET_FAILED";
    case ENUM_GENSIZE_STATUS::E_GET_GENSIZE_ERROR:         return "GET_ERROR";
    default:                                               return "ERROR";
  }
}

#define MAGIC_SIZE NSCam::MSize(480, 270)

class StereoSizeProviderImp final : public IStereoSizeProvider {
 public:
  StereoSizeProviderImp();
  virtual ~StereoSizeProviderImp();

  void reset() override;

 public:
  NSCam::MSize getP1YuvSize() const override { return __p1YuvSize; }

  bool getPass1Size(P1SizeQueryParam param,
                    NSCam::MRect& tgCropRect,
                    NSCam::MSize& outSize,
                    MUINT32& strideInBytes) override;
  bool getPass1Size(P1SizeQueryParam param, P1SizeResult& output) override;

  bool getPass1ActiveArrayCrop(
      StereoHAL::ENUM_STEREO_SENSOR sensor,
      NSCam::MRect& cropRect,
      bool isCropNeeded = true,
      float previewCropRatio =
          StereoSettingProvider::getPreviewCropRatio()) override;
  bool getPass1ActiveArrayCrop(
      const int32_t sensor,
      NSCam::MRect& cropRect,
      bool isCropNeeded = true,
      float previewCropRatio =
          StereoSettingProvider::getPreviewCropRatio()) override;

  float getVSDoFMinPass1CropRatio(
      const float previewCropRatio =
          StereoSettingProvider::getPreviewCropRatio()) override;

  StereoHAL::StereoArea getBufferSize(
      const ENUM_BUFFER_NAME eName,
      const StereoHAL::ENUM_STEREO_SCENARIO eScenario =
        StereoSettingProvider::getStereoScenario(),
      const bool withSlantRotation = true,
      const float previewCropRatio =
        StereoSettingProvider::getPreviewCropRatio()) override;
  StereoHAL::StereoArea getBufferSize(
      const BufferSizeQueryParam param) override;

  void setCustomizedSize(StereoHAL::STEREO_IMAGE_RATIO_T ratio,
                         StereoHAL::StereoArea& sizeConfig) override {
    __customizedSize.emplace(ratio, sizeConfig);
  }

  bool getCustomziedSize(StereoHAL::STEREO_IMAGE_RATIO_T ratio,
                         StereoHAL::StereoArea& size) override {
    auto iter = __customizedSize.find(ratio);
    if (iter != __customizedSize.end()) {
      size = iter->second;
      return true;
    }

    return false;
  }

  NSCam::MSize getVSDoFDepthSize() override;
  NSCam::MSize thirdPartyDepthmapSize(
      const StereoHAL::STEREO_IMAGE_RATIO_T ratio,
      const StereoHAL::ENUM_STEREO_SCENARIO scenario =
        StereoHAL::eSTEREO_SCENARIO_PREVIEW) const override;

  std::vector<NSCam::MSize> getMtkDepthmapSizes(
      const std::vector<NSCam::MSize>& previewSizes) override;
  std::vector<NSCam::MSize> getBokehVideoSizes(
      const std::vector<NSCam::MSize>& videoSizes) override;

 public:
  // See size_adaptor.cpp
  bool _initSizeQueryTemplate(const SizeQueryTemplateParam& param);
  ENUM_GENSIZE_STATUS _getSizeQueryTemplate(
      STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT*& genSize,
      const float basePreviewCropRatio);

 private:
  void __dumpSizeQueryTemplate(
    const int32_t featureMode,
    const StereoHAL::ENUM_STEREO_SCENARIO scenario,
    const float basePreviewCropRatio,
    const STEREO_KERNEL_GEN_SIZE_INIT_IN_STRUCT& in,
    const STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT& out) const;

  // See buffer_size.cpp
  StereoHAL::StereoArea __getBufferSize(const BufferSizeQueryParam param);

  struct BaseSizeQueryParam {
    // customized by users
    bool hasPadding;
    bool needRotate;
    StereoHAL::STEREO_IMAGE_RATIO_T imageRatio;

    // decided by setLogicalDeviceParam
    int32_t scenario;
    NSCam::MSize previewSize;
    int32_t moduleRotation;

    explicit BaseSizeQueryParam(
      const bool hasPad = false,
      const bool needRot = false,
      const StereoHAL::STEREO_IMAGE_RATIO_T ratio =
        StereoSettingProvider::imageRatio())
        : hasPadding(hasPad),
          needRotate(needRot),
          imageRatio(ratio),
          scenario(StereoSettingProvider::getStereoScenario()),
          previewSize(StereoSettingProvider::getPreviewSize()),
          moduleRotation(StereoSettingProvider::getModuleRotation()) {}
  };
  // Base size will be IP-based
  StereoHAL::StereoArea __getBaseSize(const BaseSizeQueryParam& config);

  float __getFOVCropRatio(StereoHAL::ENUM_STEREO_SENSOR sensor,
                          float previewCropRatio);

  void __cropRectByFOVCropAndImageRatio(
      StereoHAL::ENUM_STEREO_SENSOR sensor,
      StereoHAL::STEREO_IMAGE_RATIO_T imageRatio,
      float previewCropRatio,
      NSCam::MRect& rect);

  bool __useVAIDepthSize(StereoHAL::ENUM_STEREO_SCENARIO eScenario);

 private:
  const bool __LOG_ENABLED;
  const bool __DUMP_ENABLED;
  const bool __4K_ENABLED;

  FastLogger __fastLogger;

  std::mutex __activeCropLock;

  NSCam::MSize __p1YuvSize = NSCam::MSize(0, 0);

  // Base Size
  std::unordered_map<int32_t, StereoHAL::StereoArea> __baseSizeMap;
  // Customized Base Size
  std::unordered_map<StereoHAL::STEREO_IMAGE_RATIO_T,
                     StereoHAL::StereoArea> __customizedSize;

  // Size Lib Adaptor. Key: base preview crop ratio
  std::unordered_map<float,
                     STEREO_KERNEL_GEN_SIZE_INIT_OUT_STRUCT> __genSizeMap;

  // Pass1 Size
  std::unordered_map<SIZE_KEY_TYPE, NSCam::MRect> __activeCropMap;
};

#endif  // FEATURE_COMMON_VSDOF_PROVIDERS_SIZE_PROVIDER_INCLUDE_INTERNAL_STEREO_SIZE_PROVIDER_IMP_H_
