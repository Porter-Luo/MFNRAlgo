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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
#ifndef FEATURE_COMMON_VSDOF_PROVIDERS_SIZE_PROVIDER_TEST_STEREOSIZEPROVIDERUT_H_
#define FEATURE_COMMON_VSDOF_PROVIDERS_SIZE_PROVIDER_TEST_STEREOSIZEPROVIDERUT_H_

#include <gtest/gtest.h>
#include <limits.h>

#include <algorithm>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"

using NSCam::MSize;
using StereoHAL::ENUM_STEREO_SCENARIO;
using StereoHAL::ENUM_STEREO_SENSOR;
using StereoHAL::eSTEREO_SCENARIO_PREVIEW;
using StereoHAL::eSTEREO_SCENARIO_RECORD;
using StereoHAL::eSTEREO_SENSOR_MAIN1;
using StereoHAL::eSTEREO_SENSOR_MAIN2;
using StereoHAL::STEREO_IMAGE_RATIO_T;
using StereoHAL::toStereoScenarioStr;
using StereoHAL::featureModeToStrings;
using NSCam::v1::Stereo::StereoFeatureMode;
using NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF;
using NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP;
using NSCam::v1::Stereo::E_STEREO_FEATURE_THIRD_PARTY;
using NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM;

#define PRINT_SIZE 1

inline void print(const char* tag, MSize size) {
#if PRINT_SIZE
  ASSERT_GT(size.w, 0) << "tag:" << tag << "\n";
  ASSERT_GT(size.h, 0) << "tag:" << tag << "\n";

  printf("%s: %dx%d\n", tag, size.w, size.h);
#endif
}

inline void print(const char* tag, NSCam::MRect rect) {
#if PRINT_SIZE
  ASSERT_GT(rect.p.x, -1) << "tag:" << tag << "\n";
  ASSERT_GT(rect.p.y, -1) << "tag:" << tag << "\n";
  ASSERT_GT(rect.s.w, -1) << "tag:" << tag << "\n";
  ASSERT_GT(rect.s.h, -1) << "tag:" << tag << "\n";

  printf("%s: (%d, %d), %dx%d\n", tag, rect.p.x, rect.p.y, rect.s.w, rect.s.h);
#endif
}

inline void print(const char* tag, StereoHAL::StereoArea area) {
#if PRINT_SIZE
  ASSERT_GT(area.size.w, 0) << "tag:" << tag << "\n";
  ASSERT_GT(area.size.h, 0) << "tag:" << tag << "\n";

  if (area.padding.w != 0 || area.padding.h != 0) {
    printf(
        "%s: Size %dx%d, Padding %dx%d, StartPt (%d, %d), ContentSize %dx%d\n",
        tag, area.size.w, area.size.h, area.padding.w, area.padding.h,
        area.startPt.x, area.startPt.y, area.contentSize().w,
        area.contentSize().h);
  } else {
    printf("%s: Size %dx%d\n", tag, area.size.w, area.size.h);
  }
#endif
}

template <class T>
inline bool isEqual(T value, T expect) {
  if (value != expect) {
    print("[Value ]", value);
    print("[Expect]", expect);

    return false;
  }

  return true;
}

class StereoSizeProviderUTBase : public ::testing::Test {
 public:
  StereoSizeProviderUTBase() {
    // Set in main.cpp
    _logicalDeviceID = StereoSettingProvider::getLogicalDeviceID();

    // construct sensorIdMap
    const auto groupKeys = StereoSettingProvider::getStereoGroupKeys();
    for (const auto key : groupKeys) {
      std::vector<int32_t> sensorId = {-1, -1};
      StereoSettingProvider::getStereoSensorIndex(sensorId[0], sensorId[1],
                                                  key);
      _sensorIdMap.emplace(key, sensorId);
    }

    // Reset setting provider
    StereoSettingProvider::setLogicalDeviceParam({_logicalDeviceID, 0});
  }

  virtual ~StereoSizeProviderUTBase() {}

 protected:
  struct TestParam {
   public:
    ENUM_STEREO_SCENARIO scenario = eSTEREO_SCENARIO_PREVIEW;
    int featureMode               = 0;
    MSize previewSize             = MSize(0, 0);
    float pvCropRatioCfg          = 1.0f;
    float pvCropRatioRt           = 1.0f;
    float eisMargin               = 1.0f;

    TestParam(ENUM_STEREO_SCENARIO s,
              int mode,
              MSize pvSize,
              float ratio = 1.0f,
              float margin = 1.0f) {
      scenario         = s;
      featureMode      = mode;
      previewSize      = pvSize;
      eisMargin        = margin;
      if (ratio > 1.0f) {
        pvCropRatioCfg = 1.0f / ratio;
      } else {
        pvCropRatioCfg = ratio;
      }
      p1YuvSize.w = previewSize.w * eisMargin;
      p1YuvSize.h = previewSize.h * eisMargin;
      // finalize
      StereoHAL::applyNAlignRounding(64, p1YuvSize.w);
      StereoHAL::applyNAlignRounding(32, p1YuvSize.h);
      imageRatio = STEREO_IMAGE_RATIO_T(p1YuvSize);
    }

   public:
    MSize getP1YuvSize() const { return p1YuvSize; }

    std::string toStr() const {
      std::ostringstream oss;
      oss << "===============================================================\n"
          << "Scenario      : " << toStereoScenarioStr(scenario)         << "\n"
          << "Feature Mode  : " << featureModeToStrings(featureMode)     << "\n"
          << "Preview Size  : " << previewSize.w << "x" << previewSize.h << "\n"
          << "CFG Crop Ratio: " << std::setprecision(3)
                                << pvCropRatioCfg
                                << std::setprecision(3)
                                << "(" << 1.0f / pvCropRatioCfg << "X)"  << "\n"
          << "RT Crop Ratio : " << std::setprecision(3)
                                << pvCropRatioRt
                                << std::setprecision(3)
                                << "(" << 1.0f / pvCropRatioRt << "X)"   << "\n"
          << "Eis Margin    : " << eisMargin                             << "\n"
          << "P1Yuv Size    : " << p1YuvSize.w << "x" << p1YuvSize.h     << "\n"
          << "Image Ratio   : " << static_cast<std::string>(imageRatio)  << "\n"
          << "==============================================================\n";
      return oss.str();
    }

   private:
    STEREO_IMAGE_RATIO_T imageRatio;
    MSize p1YuvSize;
  };

  virtual void SetUp() {
    if (ignoreTest()) {
      return;
    }
  }

  virtual bool ignoreTest() = 0;

  virtual void init() {}

  virtual bool _isAutoMode() {
    printf(
        "Select test mode:\n"
        " [0] Auto\n"
        " [1] Manual\n"
        " > ");

    int input;
    std::cin >> input;
    switch (input) {
      case 0:
      default:
        return true;
        break;
      case 1:
        return false;
        break;
    }
  }

  virtual void _runManualTest() {
    TestParam param(_getScenario(),
                    _getFeatureMode(),
                    _getPreviewSize(),
                    _getZoomRatio(),
                    _getEisMargin());

    const bool IS_RECORD      = (param.scenario == eSTEREO_SCENARIO_RECORD);
    const uint32_t EIS_FACTOR = 100;
    const bool IS_PORTRAIT    = false;

    _printParam(param);

    StereoSettingProvider::setLogicalDeviceParam(
      {_logicalDeviceID, param.featureMode, param.previewSize, IS_PORTRAIT,
       IS_RECORD, EIS_FACTOR, param.pvCropRatioCfg, E_PREVIEW_FPS_NORMAL});
    StereoSettingProvider::finalizeP1YuvSize(param.getP1YuvSize());

    _genSizes(param);
    _printSizes(param);

    StereoSettingProvider::setLogicalDeviceParam(
      {_logicalDeviceID, 0});
  }

  virtual void _runAutoTest() {
    const bool IS_PORTRAIT = false;
    const uint32_t EIS_FACTOR = 100;

    // Init test cases
    std::vector<TestParam> testParams = {
        // ===== Test resolutions  =====
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(3840, 2160),
         1.0f},  // 16:9
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(1920, 1080),
         1.0f},  // 16:9
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(1280, 720),
         1.0f},  // 16:9
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(1440, 1080),
         1.0f},  // 4:3
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(1280, 960),
         1.0f},  // 4:3
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(2280, 1080),
         1.0f},  // 19:9
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(2160, 1080),
         1.0f},  // 19.5:9
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(1080, 1080),
         1.0f},  // 1:1

        // ===== Test scenarios  =====
        {eSTEREO_SCENARIO_RECORD, E_STEREO_FEATURE_VSDOF, MSize(3840, 2160),
         1.0f},
        {eSTEREO_SCENARIO_RECORD, E_STEREO_FEATURE_VSDOF, MSize(1920, 1080),
         1.0f},

        // ===== Test features  =====
        {eSTEREO_SCENARIO_PREVIEW, E_DUALCAM_FEATURE_ZOOM, MSize(3840, 2160),
         1.0f},
        {eSTEREO_SCENARIO_PREVIEW, E_DUALCAM_FEATURE_ZOOM, MSize(1920, 1080),
         1.0f},
        {eSTEREO_SCENARIO_RECORD, E_DUALCAM_FEATURE_ZOOM, MSize(3840, 2160),
         1.0f},
        {eSTEREO_SCENARIO_RECORD, E_DUALCAM_FEATURE_ZOOM, MSize(1920, 1080),
         1.0f},
    };

    for (auto &param : testParams) {
      const bool IS_RECORD = (param.scenario == eSTEREO_SCENARIO_RECORD);
      // activate
      StereoSettingProvider::setLogicalDeviceParam(
        {_logicalDeviceID, param.featureMode, param.previewSize, IS_PORTRAIT,
         IS_RECORD, EIS_FACTOR, param.pvCropRatioCfg, E_PREVIEW_FPS_NORMAL});
      // iterate through all possible groups
      for (const auto& item : _sensorIdMap) {
        StereoSettingProvider::finalizeP1YuvSize(param.getP1YuvSize(),
                                                 item.first);
        param.pvCropRatioRt = item.first;  // get run time preview crop ratio
        _printParam(param);
        _genSizes(param);
        _printSizes(param);
      }
      // de-activate
      StereoSettingProvider::setLogicalDeviceParam(
        {_logicalDeviceID, 0});
    }
  }

  virtual void _printParam(const TestParam &param) const {
    printf("%s", param.toStr().c_str());
  }

  virtual ENUM_STEREO_SCENARIO _getScenario() {
    printf("Select scenario:\n");
    int idx = 0;
    for (auto &s : _SCENARIOS) {
      printf(" [%d] %s\n", idx++, s.second.c_str());
    }
    printf(" > ");

    int input;
    std::cin >> input;

    if (input < _SCENARIOS.size()) {
      return _SCENARIOS[input].first;
    }

    printf("Invalid input, return preview as default\n");
    return eSTEREO_SCENARIO_PREVIEW;
  }

  virtual int _getFeatureMode() {
    printf("Select feature mode:\n");
    int idx = 0;
    for (auto &s : _FEATUREMODES) {
      printf(" [%d] %s\n", idx++, s.second.c_str());
    }
    printf(" > ");

    int input;
    std::cin >> input;

    if (input < _FEATUREMODES.size()) {
      return _FEATUREMODES[input].first;
    }

    printf("Invalid input, return VSDoF as default\n");
    return E_STEREO_FEATURE_VSDOF;
  }

  virtual MSize _getPreviewSize() {
    printf("Select preview size:\n");
    int idx = 0;
    for (auto &s : _PREVIEW_SIZES) {
      printf(" [%d] %dx%d\n", idx++, s.w, s.h);
    }
    printf(" > ");

    int input;
    std::cin >> input;

    if (input < _PREVIEW_SIZES.size()) {
      return _PREVIEW_SIZES[input];
    }

    MSize ret(1920, 1080);
    printf("Invalid input, return %dX%d as default\n", ret.w, ret.h);
    return ret;
  }

  virtual float _getZoomRatio() {
    printf("Set preview crop ratio[1.0 ~ 4.0]: ");
    float ratio = 1.0f;
    std::cin >> ratio;
    if (ratio >= 1.0f && ratio <= 4.0f) {
      return 1.0f/ratio;
    }

    printf("Invalid input, return 1.0 as default\n");
    return 1.0f;
  }

  virtual float _getEisMargin() {
    printf("Set eis margin[1.0 ~ 1.5]: ");
    float ratio = 1.0f;
    std::cin >> ratio;
    if (ratio >= 1.0f && ratio <= 1.5f) {
      return ratio;
    }

    printf("Invalid input, return 1.15 as default\n");
    return 1.15f;
  }

  virtual void _genSizes(const TestParam& param) {
    const auto ptr = IStereoSizeProvider::getInstance();
    const auto SCENARIO = param.scenario;
    const auto RT_CROP_RATIO = param.pvCropRatioRt;

    auto Get = [&](const ENUM_STEREO_SENSOR sensor,
                   const NSCam::EImageFormat format,
                   const STEREO_DMA_PORT dma,
                   NSCam::MRect& tgCropRect,
                   MSize& outSize) {
      MUINT32 junkStride;
      ptr->getPass1Size(
        {sensor, format, dma, SCENARIO, RT_CROP_RATIO},
         // below are outputs
         tgCropRect, outSize, junkStride);
    };

    _IMGO.reset(STEREO_DMA_PORT::FULL_RAW);
    _YUV_R1.reset(STEREO_DMA_PORT::YUV_R1);
    _DEPTH.reset(STEREO_DMA_PORT::DEPTH);
    _FE.reset(STEREO_DMA_PORT::FE);
    _RZ_TRAW.reset(STEREO_DMA_PORT::RZ_TRAW);
    _RZ_WPE.reset(STEREO_DMA_PORT::RZ_WPE);

    // ===== Active Array  =====
    activityArray[0] = NSCam::MRect();
    activityArray[1] = NSCam::MRect();
    ptr->getPass1ActiveArrayCrop(eSTEREO_SENSOR_MAIN1,
                                 activityArray[0],
                                 true, RT_CROP_RATIO);
    ptr->getPass1ActiveArrayCrop(eSTEREO_SENSOR_MAIN2,
                                 activityArray[1],
                                 true, RT_CROP_RATIO);

    // ===== RULL_RAW  =====
    Get(eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_BAYER10,
        _IMGO._dma, _IMGO._tgCropRect[0], _IMGO._sz[0]);
    Get(eSTEREO_SENSOR_MAIN2, NSCam::eImgFmt_BAYER10,
        _IMGO._dma, _IMGO._tgCropRect[1], _IMGO._sz[1]);

    // ===== R1  =====
    Get(eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_FG_BAYER10,
        _YUV_R1._dma, _YUV_R1._tgCropRect[0], _YUV_R1._sz[0]);
    Get(eSTEREO_SENSOR_MAIN2, NSCam::eImgFmt_FG_BAYER10,
        _YUV_R1._dma, _YUV_R1._tgCropRect[1], _YUV_R1._sz[1]);

    // ===== DEPTH  =====
    Get(eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_Y8,
        _DEPTH._dma, _DEPTH._tgCropRect[0], _DEPTH._sz[0]);
    Get(eSTEREO_SENSOR_MAIN2, NSCam::eImgFmt_Y8,
        _DEPTH._dma, _DEPTH._tgCropRect[1], _DEPTH._sz[1]);

    // ===== FE  =====
    Get(eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_Y8,
        _FE._dma, _FE._tgCropRect[0], _FE._sz[0]);
    Get(eSTEREO_SENSOR_MAIN2, NSCam::eImgFmt_Y8,
        _FE._dma, _FE._tgCropRect[1], _FE._sz[1]);

    // ===== RZ_TRAW  =====
    Get(eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_Y8,
        _RZ_TRAW._dma, _RZ_TRAW._tgCropRect[0], _RZ_TRAW._sz[0]);
    Get(eSTEREO_SENSOR_MAIN2, NSCam::eImgFmt_Y8,
        _RZ_TRAW._dma, _RZ_TRAW._tgCropRect[1], _RZ_TRAW._sz[1]);

    // ===== RZ_WPE  =====
    Get(eSTEREO_SENSOR_MAIN1, NSCam::eImgFmt_Y8,
        _RZ_WPE._dma, _RZ_WPE._tgCropRect[0], _RZ_WPE._sz[0]);
    Get(eSTEREO_SENSOR_MAIN2, NSCam::eImgFmt_Y8,
        _RZ_WPE._dma, _RZ_WPE._tgCropRect[1], _RZ_WPE._sz[1]);
  }

  virtual void _printSizes(const TestParam & param) {
    //==========================================================================
    //  Pass 1
    //==========================================================================
    printf("----------------------\n");
    printf("Pass 1                \n");
    printf("----------------------\n");
    print("ActiveArray Main1     ", activityArray[0]);
    print("ActiveArray Main2     ", activityArray[1]);
    printf("----------------------\n");
    print("Main1 IMGO TG Crop    ", _IMGO._tgCropRect[0]);
    print("Main1 IMGO            ", _IMGO._sz[0]);
    print("Main1 YUV_R1 TG Crop  ", _YUV_R1._tgCropRect[0]);
    print("Main1 YUV_R1          ", _YUV_R1._sz[0]);
    print("Main1 DEPTH TG Crop   ", _DEPTH._tgCropRect[0]);
    print("Main1 DEPTH           ", _DEPTH._sz[0]);
    print("Main1 FE TG Crop      ", _FE._tgCropRect[0]);
    print("Main1 FE              ", _FE._sz[0]);
    print("Main1 TRAW TG Crop    ", _RZ_TRAW._tgCropRect[0]);
    print("Main1 WPE TG Crop     ", _RZ_WPE._tgCropRect[0]);
    printf("----------------------\n");
    print("Main2 IMGO TG Crop    ", _IMGO._tgCropRect[1]);
    print("Main2 IMGO            ", _IMGO._sz[1]);
    print("Main2 YUV_R1 TG Crop  ", _YUV_R1._tgCropRect[1]);
    print("Main2 YUV_R1          ", _YUV_R1._sz[1]);
    print("Main2 DEPTH TG Crop   ", _DEPTH._tgCropRect[1]);
    print("Main2 DEPTH           ", _DEPTH._sz[1]);
    print("Main2 FE TG Crop      ", _FE._tgCropRect[1]);
    print("Main2 FE              ", _FE._sz[1]);
    print("Main2 TRAW TG Crop    ", _RZ_TRAW._tgCropRect[1]);
    print("Main2 WPE TG Crop     ", _RZ_WPE._tgCropRect[1]);
    printf("----------------------\n");

    //==========================================================================
    //  Pass 2
    //==========================================================================
    const auto p = IStereoSizeProvider::getInstance();
    const auto SCENARIO = param.scenario;
    const bool IS_SLANT =
      StereoSettingProvider::isSlantCameraModule(param.pvCropRatioRt);
    const float CROPRATIO = param.pvCropRatioRt;

    printf("----------------------\n");
    printf("Pass 2                \n");
    printf("----------------------\n");
    print("RECT_IN_M             ",
           p->getBufferSize(E_RECT_IN_M, SCENARIO, IS_SLANT, CROPRATIO));
    print("RECT_IN_S             ",
           p->getBufferSize(E_RECT_IN_S, SCENARIO, IS_SLANT, CROPRATIO));

    printf("----------------------\n");
    print("MY_S                  ",
           p->getBufferSize(E_MY_S, SCENARIO, IS_SLANT, CROPRATIO));

    printf("----------------------\n");
    print("FEB_WARP_MAP_M         ",
           p->getBufferSize(E_FEB_WARP_MAP_M, SCENARIO, IS_SLANT, CROPRATIO));
    print("FEB_M                  ",
           p->getBufferSize(E_FEB_M, SCENARIO, IS_SLANT, CROPRATIO));
    if (IS_SLANT) {
      print("FEB_M(Non slant)       ",
             p->getBufferSize(E_FEB_M, SCENARIO, false, CROPRATIO));
    }
    print("FEB_WARP_MAP_S         ",
           p->getBufferSize(E_FEB_WARP_MAP_S, SCENARIO, IS_SLANT, CROPRATIO));
    print("FEB_S                  ",
           p->getBufferSize(E_FEB_S, SCENARIO, IS_SLANT, CROPRATIO));
    if (IS_SLANT) {
     print("FEB_S(Non slant)       ",
             p->getBufferSize(E_FEB_S, SCENARIO, false, CROPRATIO));
    }
    print("FEC_M                  ",
          p->getBufferSize(E_FEC_M, SCENARIO, IS_SLANT, CROPRATIO));
    if (IS_SLANT) {
     print("FEC_M(Non slant)       ",
             p->getBufferSize(E_FEC_M, SCENARIO, false, CROPRATIO));
    }
    print("FEC_S                  ",
           p->getBufferSize(E_FEC_S, SCENARIO, IS_SLANT, CROPRATIO));
    if (IS_SLANT) {
      print("FEC_S(Non slant)       ",
             p->getBufferSize(E_FEC_S, SCENARIO, false, CROPRATIO));
    }

    printf("----------------------\n");
    print("MV_Y                  ",
           p->getBufferSize(E_MV_Y, SCENARIO, IS_SLANT, CROPRATIO));
    print("MASK_M_Y              ",
           p->getBufferSize(E_MASK_M_Y, SCENARIO, IS_SLANT, CROPRATIO));
    print("SV_Y                  ",
           p->getBufferSize(E_SV_Y, SCENARIO, IS_SLANT, CROPRATIO));
    print("MASK_S_Y              ",
           p->getBufferSize(E_MASK_S_Y, SCENARIO, IS_SLANT, CROPRATIO));
    print("E_WARP_MAP_M          ",
           p->getBufferSize(E_WARP_MAP_M, SCENARIO, IS_SLANT, CROPRATIO));
    print("E_WARP_MAP_S          ",
           p->getBufferSize(E_WARP_MAP_S, SCENARIO, IS_SLANT, CROPRATIO));

    printf("----------------------\n");
    print("NOC                   ",
           p->getBufferSize(E_NOC, SCENARIO, IS_SLANT, CROPRATIO));
    if (IS_SLANT) {
      print("NOC(Non slant)        ",
             p->getBufferSize(E_NOC, SCENARIO, false, CROPRATIO));
    }
    print("CFM_M                 ",
           p->getBufferSize(E_CFM_M, SCENARIO, IS_SLANT, CROPRATIO));
    if (IS_SLANT) {
      print("CFM_M(Non slant)      ",
             p->getBufferSize(E_CFM_M, SCENARIO, false, CROPRATIO));
    }
    print("DV_LR                 ",
           p->getBufferSize(E_DV_LR, SCENARIO, IS_SLANT, CROPRATIO));
    print("HISTOGRAM             ",
           p->getBufferSize(E_HISTOGRAM, SCENARIO, IS_SLANT, CROPRATIO));

    printf("----------------------\n");
    print("ASF_HF                ",
           p->getBufferSize(E_ASF_HF, SCENARIO, IS_SLANT, CROPRATIO));
    print("ASF_CRM               ",
           p->getBufferSize(E_ASF_CRM, SCENARIO, IS_SLANT, CROPRATIO));
    print("ASF_RD                ",
           p->getBufferSize(E_ASF_RD, SCENARIO, IS_SLANT, CROPRATIO));
    print("DMW                   ",
           p->getBufferSize(E_DMW, SCENARIO, IS_SLANT, CROPRATIO));

    printf("----------------------\n");
    print("VAIDEPTH_DEPTHMAP            ",
          p->getBufferSize(E_VAIDEPTH_DEPTHMAP, SCENARIO, IS_SLANT, CROPRATIO));
    if (IS_SLANT) {
      print("VAIDEPTH_DEPTHMAP(Non slant) ",
             p->getBufferSize(E_VAIDEPTH_DEPTHMAP, SCENARIO, false, CROPRATIO));
    }

    printf("----------------------\n");
    print("GF1OUT                ",
           p->getBufferSize(E_GF1OUT, SCENARIO, IS_SLANT, CROPRATIO));
    print("DMBG                  ",
           p->getBufferSize(E_DMBG, SCENARIO, IS_SLANT, CROPRATIO));
    print("DEPTH_MAP             ",
           p->getBufferSize(E_DEPTH_MAP, SCENARIO, IS_SLANT, CROPRATIO));

    printf("----------------------\n");
    print("OIS_VECTOR_M          ",
           p->getBufferSize(E_OIS_VECTOR_M, SCENARIO, IS_SLANT, CROPRATIO));
    print("OIS_VECTOR_M          ",
           p->getBufferSize(E_OIS_VECTOR_S, SCENARIO, IS_SLANT, CROPRATIO));
  }

 protected:
  // Init
  int32_t _logicalDeviceID = -1;
  std::unordered_map<float, std::vector<int32_t> > _sensorIdMap;

  // Available Params
  const std::vector<std::pair<ENUM_STEREO_SCENARIO, std::string>> _SCENARIOS = {
    { eSTEREO_SCENARIO_PREVIEW, "Preview" },
    { eSTEREO_SCENARIO_RECORD , "Record"  }
  };

  const std::vector<std::pair<StereoFeatureMode, std::string>> _FEATUREMODES = {
    { E_STEREO_FEATURE_VSDOF,        "VSDoF"        },
    { E_STEREO_FEATURE_MTK_DEPTHMAP, "MTK Depthmap" },
    { E_STEREO_FEATURE_THIRD_PARTY,  "3rd Party"    },
    { E_DUALCAM_FEATURE_ZOOM,        "Zoom"         }
  };

  const std::vector<MSize> _PREVIEW_SIZES = {
    // 16:9
    MSize(4096, 2304),
    MSize(3840, 2160),
    MSize(2304, 1296),
    MSize(1920, 1080),
    MSize(1280, 720),
    MSize(640,  360),
    MSize(576,  320),
    MSize(448,  252),
    // 4:3
    MSize(1440, 1080),
    MSize(640,  480),
    // 19:9
    MSize(2280, 1080),
    // 19.5:9
    MSize(2340, 1080),
    // 18:9
    MSize(2160, 1080),
    // 1:1
    MSize(1080, 1080),
    MSize(500, 500)
  };

  // Pass 1
  NSCam::MRect activityArray[2];

  struct DMA_PORT_STRUCT {
    STEREO_DMA_PORT _dma = STEREO_DMA_PORT::DEFAULT;
    NSCam::MRect _tgCropRect[2];
    MSize _sz[2];

    DMA_PORT_STRUCT() {}

    void reset(const STEREO_DMA_PORT port) {
      _dma = port;
      auto ret = std::memset(&_tgCropRect, 0, sizeof(NSCam::MRect));
      ret      = std::memset(&_sz, 0, sizeof(MSize));
    }
  };
  DMA_PORT_STRUCT _IMGO;
  DMA_PORT_STRUCT _YUV_R1;
  DMA_PORT_STRUCT _DEPTH;
  DMA_PORT_STRUCT _FE;
  DMA_PORT_STRUCT _RZ_TRAW;
  DMA_PORT_STRUCT _RZ_WPE;

  // FOV cropping
  float FOV_RATIO = 1.0f;
  bool IS_FOV_CROP = false;
};

#endif  // FEATURE_COMMON_VSDOF_PROVIDERS_SIZE_PROVIDER_TEST_STEREOSIZEPROVIDERUT_H_
