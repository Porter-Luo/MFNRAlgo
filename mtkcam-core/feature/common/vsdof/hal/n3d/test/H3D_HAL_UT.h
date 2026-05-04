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
#ifndef FEATURE_COMMON_VSDOF_HAL_N3D_TEST_H3D_HAL_UT_H_
#define FEATURE_COMMON_VSDOF_HAL_N3D_TEST_H3D_HAL_UT_H_

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "TestN3DHAL"

#include <gtest/gtest.h>
#include <limits.h>

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-core/feature/vsdof/hal/n3d_hal.h"

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h"
#include "mtkcam-interfaces/utils/LogicalCam/ILogicalCamInfoProvider.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

#include "internal/common/stereo_dp_util.h"

using NSCam::MSize;
using StereoHAL::StereoArea;
using StereoHAL::ENUM_N3D_MODE;
using StereoHAL::ENUM_N3D_GROUP;
using StereoHAL::ENUM_N3D_INIT_TYPE;
using StereoHAL::ENUM_STEREO_SCENARIO;
using StereoHAL::eSTEREO_SCENARIO_PREVIEW;
using StereoHAL::eSTEREO_SCENARIO_RECORD;
using StereoHAL::STEREO_IMAGE_RATIO_T;
using StereoHAL::toStereoScenarioStr;
using StereoHAL::featureModeToStrings;
using NSCam::v1::Stereo::StereoFeatureMode;
using NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF;
using NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP;
using NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM;

#define PRINT_SIZE 1

inline void print(const char* tag, MSize size) {
#if PRINT_SIZE
  printf("%s: %dx%d\n", tag, size.w, size.h);
#endif
}

inline void print(const char* tag, NSCam::MRect rect) {
#if PRINT_SIZE
  printf("%s: (%d, %d), %dx%d\n", tag, rect.p.x, rect.p.y, rect.s.w, rect.s.h);
#endif
}

inline void print(const char* tag, StereoArea area) {
#if PRINT_SIZE
  printf("%s: Size %dx%d, Padding %dx%d, StartPt (%d, %d), ContentSize %dx%d\n",
         tag, area.size.w, area.size.h, area.padding.w, area.padding.h,
         area.startPt.x, area.startPt.y, area.contentSize().w,
         area.contentSize().h);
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

class N3D_HAL_UT_BASE : public ::testing::Test {
 public:
  N3D_HAL_UT_BASE() {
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

  virtual ~N3D_HAL_UT_BASE() {}

 protected:
  struct TestParam {
   public:
    ENUM_STEREO_SCENARIO scenario = eSTEREO_SCENARIO_PREVIEW;
    int featureMode             = 0;
    MSize previewSize           = MSize(0, 0);
    float pvCropRatioCfg        = 1.0f;
    float pvCropRatioRt         = 1.0f;
    ENUM_N3D_MODE n3dMode       = ENUM_N3D_MODE::E_DEFAULT;
    ENUM_N3D_GROUP n3dGroup     = ENUM_N3D_GROUP::E_SINGLE;
    ENUM_N3D_INIT_TYPE initType = ENUM_N3D_INIT_TYPE::E_DEFAULT_INIT;

    TestParam(ENUM_STEREO_SCENARIO scen,
              int feature,
              MSize pvSize,
              float ratio = 1.0f,
              ENUM_N3D_MODE mode = ENUM_N3D_MODE::E_DEFAULT,
              ENUM_N3D_GROUP group = ENUM_N3D_GROUP::E_SINGLE,
              ENUM_N3D_INIT_TYPE type = ENUM_N3D_INIT_TYPE::E_DEFAULT_INIT) {
      scenario         = scen;
      featureMode      = feature;
      previewSize      = pvSize;
      if (ratio > 1.0f) {
        pvCropRatioCfg = 1.0f / ratio;
      } else {
        pvCropRatioCfg = ratio;
      }
      n3dMode          = mode;
      n3dGroup         = group;
      initType         = type;
      p1YuvSize.w      = previewSize.w;
      p1YuvSize.h      = previewSize.h;
      // finalize
      StereoHAL::applyNAlignRounding(64, p1YuvSize.w);
      StereoHAL::applyNAlignRounding(32, p1YuvSize.h);
      imageRatio       = STEREO_IMAGE_RATIO_T(p1YuvSize);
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
          << "N3D Mode      : " << toN3dModeStr(n3dMode)                 << "\n"
          << "N3D Group     : " << toN3dGroupStr(n3dGroup)               << "\n"
          << "N3D Type      : " << toN3dInitTypeStr(initType)            << "\n"
          << "P1Yuv Size    : " << p1YuvSize.w << "x" << p1YuvSize.h     << "\n"
          << "Image Ratio   : " << static_cast<std::string>(imageRatio)  << "\n"
          << "==============================================================\n";
      return oss.str();
    }

   private:
    STEREO_IMAGE_RATIO_T imageRatio;
    MSize p1YuvSize;
  };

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

  virtual void _setUp(const ENUM_STEREO_SCENARIO scenario,
                      const float pvCropRatioRt) {
    // create user buffers
    {
      const auto pSize = IStereoSizeProvider::getInstance();
      const bool IS_SLANT =
        StereoSettingProvider::isSlantCameraModule(pvCropRatioRt);

      auto Alloc = [&](const char* tag, const char* bufName,
                       const NSCam::EImageFormat fmt, const MSize size)
          -> std::shared_ptr<mcam::IImageBuffer> {
        return StereoDpUtil::allocImageBuffer(tag, bufName, fmt, size);
      };

      auto QueryFEO = [&](const StereoArea src,
                          const size_t block,
                          MSize& dst) -> size_t {
        return StereoSettingProvider::queryHWFEOBufferSize(src, block, dst);
      };

      auto QueryFMO = [&](const MSize src, MSize& dst) {
        return StereoSettingProvider::queryHWFMOBufferSize(src, dst);
      };

      _outAuxiWMap = Alloc(LOG_TAG, "WMAP_S", NSCam::eImgFmt_Y8,
                           pSize->getBufferSize(
                                    E_WARP_MAP_S, scenario,
                                    IS_SLANT, pvCropRatioRt));

      const StereoArea FEB_M = pSize->getBufferSize(
                                    E_FEB_M, scenario,
                                    IS_SLANT, pvCropRatioRt);
      const StereoArea FEB_S = pSize->getBufferSize(
                                    E_FEB_S, scenario,
                                    IS_SLANT, pvCropRatioRt);
      const StereoArea FEC_M = pSize->getBufferSize(
                                    E_FEC_M, scenario,
                                    IS_SLANT, pvCropRatioRt);
      const StereoArea FEC_S = pSize->getBufferSize(
                                    E_FEC_S, scenario,
                                    IS_SLANT, pvCropRatioRt);
      MSize FEBO, FMBO, FECO, FMCO;
      {
        QueryFEO(FEB_M, StereoSettingProvider::fefmBlockSize(1), FEBO);
        QueryFMO(FEBO, FMBO);
        QueryFEO(FEC_M, StereoSettingProvider::fefmBlockSize(2), FECO);
        QueryFMO(FECO, FMCO);
      }
      // allocate
      {
        _inFE1BO = Alloc(LOG_TAG, "FEB_M", NSCam::eImgFmt_Y8, FEBO);
        _inFE2BO = Alloc(LOG_TAG, "FEB_S", NSCam::eImgFmt_Y8, FEBO);
        _inFE1CO = Alloc(LOG_TAG, "FEC_M", NSCam::eImgFmt_Y8, FECO);
        _inFE2CO = Alloc(LOG_TAG, "FEC_S", NSCam::eImgFmt_Y8, FECO);
        _inFM1BO = Alloc(LOG_TAG, "FMB_M", NSCam::eImgFmt_Y8, FMBO);
        _inFM2BO = Alloc(LOG_TAG, "FMB_S", NSCam::eImgFmt_Y8, FMBO);
        _inFM1CO = Alloc(LOG_TAG, "FMC_M", NSCam::eImgFmt_Y8, FMCO);
        _inFM2CO = Alloc(LOG_TAG, "FMC_S", NSCam::eImgFmt_Y8, FMCO);
      }
    }
  }

  virtual void _tearDown() {
    _frameNo++;

    StereoDpUtil::freeImageBuffer(LOG_TAG, _outAuxiWMap);
    StereoDpUtil::freeImageBuffer(LOG_TAG, _inFE1BO);
    StereoDpUtil::freeImageBuffer(LOG_TAG, _inFE1CO);
    StereoDpUtil::freeImageBuffer(LOG_TAG, _inFE2BO);
    StereoDpUtil::freeImageBuffer(LOG_TAG, _inFE2CO);
    StereoDpUtil::freeImageBuffer(LOG_TAG, _inFM1BO);
    StereoDpUtil::freeImageBuffer(LOG_TAG, _inFM1CO);
    StereoDpUtil::freeImageBuffer(LOG_TAG, _inFM2BO);
    StereoDpUtil::freeImageBuffer(LOG_TAG, _inFM2CO);
  }

  virtual void _runWarping(const float pvCropRatioRt) {
    if (!_runWarpMode) {
      return;
    }
    NSCam::TuningUtils::FILE_DUMP_NAMING_HINT dumpHint;  // dump
    StereoHAL::N3D_HAL_IN_PARAM_WARPING in;
    {
      in.frameNumber[0]   = _frameNo;
      in.frameNumber[1]   = _frameNo;
      in.requestNumber    = _frameNo;
      in.previewCropRatio = pvCropRatioRt;
      in.dumpHint         = &dumpHint;
    }
    StereoHAL::N3D_HAL_OUT_PARAM_WARPING out;
    {
      out.warpMapMain2 = _outAuxiWMap.get();
    }
    EXPECT_TRUE(_n3dHal->getWarpMapMain2(in, out))
        << "getWarpMapMain2 Failed "
        << "preview crop ratio " << in.previewCropRatio;
  }

  virtual void _runLearning(const float pvCropRatioRt) {
    StereoHAL::N3D_HAL_IN_PARAM_LEARNING in;
    {
      in.frameNumber[0]   = _frameNo;
      in.frameNumber[1]   = _frameNo;
      in.requestNumber    = _frameNo;
      in.previewCropRatio = pvCropRatioRt;
    }
    {
      in.geoDataMain1[0] = _inFE1BO.get();
      in.geoDataMain1[1] = _inFE1CO.get();
      in.geoDataMain1[2] = nullptr;
      in.geoDataMain2[0] = _inFE2BO.get();
      in.geoDataMain2[1] = _inFE2CO.get();
      in.geoDataMain2[2] = nullptr;
    }
    {
      in.geoDataLeftToRight[0] = _inFM1BO.get();
      in.geoDataLeftToRight[1] = _inFM1CO.get();
      in.geoDataLeftToRight[2] = nullptr;
      in.geoDataRightToLeft[0] = _inFM2BO.get();
      in.geoDataRightToLeft[1] = _inFM2CO.get();
      in.geoDataRightToLeft[2] = nullptr;
    }
    EXPECT_TRUE(_n3dHal->runN3DLearning(in))
        << "runN3DLearning Failed "
        << "preview crop ratio " << in.previewCropRatio;
  }

  virtual void _runManualTest() {
    TestParam param(_getScenario(),
                    _getFeatureMode(),
                    _getPreviewSize(),
                    _getZoomRatio(),
                    _getN3DMode(),
                    _getN3DGroup(),
                    _getN3DType());

    const uint32_t EIS_FACTOR = 100;
    const bool IS_PORTRAIT    = false;
    const bool IS_RECORD      = (param.scenario == eSTEREO_SCENARIO_RECORD);
    // activate
    StereoSettingProvider::setLogicalDeviceParam(
      {_logicalDeviceID, param.featureMode, param.previewSize, IS_PORTRAIT,
        IS_RECORD, EIS_FACTOR, param.pvCropRatioCfg, E_PREVIEW_FPS_NORMAL});
    // finalize p1 yuv size
    StereoSettingProvider::finalizeP1YuvSize(param.previewSize);

    auto RunWarpMode = [&](const ENUM_N3D_MODE mode) -> bool {
      if (mode == ENUM_N3D_MODE::E_DEFAULT ||
          mode == ENUM_N3D_MODE::E_WARPING) {
        return true;
      } else {
        return false;
      }
    };
    // create instance
    {
      StereoHAL::N3D_HAL_INIT_PARAM initParam;
      initParam.eMode               = param.n3dMode,
      initParam.eGroup              = param.n3dGroup,
      initParam.eInitType           = param.initType,
      initParam.eScenario           = param.scenario,
      initParam.warpMapAuxiBufCount = 8;
      _n3dHal = StereoHAL::N3D_HAL::createInstance(initParam);
      _runWarpMode                  = RunWarpMode(initParam.eMode);
    }
    {
      _printParam(param);
      _setUp(param.scenario, param.pvCropRatioCfg);
      _runWarping(param.pvCropRatioCfg);
      _runLearning(param.pvCropRatioCfg);
      _tearDown();
    }
    // delete instance
    {
      _n3dHal      = nullptr;
      _runWarpMode = false;
    }
    // de-activate
    StereoSettingProvider::setLogicalDeviceParam(
      {_logicalDeviceID, 0});
  }

  virtual void _runAutoTest() {
    const uint32_t EIS_FACTOR = 100;
    const bool IS_PORTRAIT    = false;

    // Init test cases
    std::vector<TestParam> testParams = {
        // ===== Test resolutions  =====
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(3840, 2160),
         1.0f},
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(1920, 1080),
         1.0f},

        // ===== Test n3d modes  ====
        // Learning @ 4K VSDoF
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(3840, 2160),
         1.0f, ENUM_N3D_MODE::E_LEARNING},
        // Learning @ 4K Zoom
        {eSTEREO_SCENARIO_PREVIEW, E_DUALCAM_FEATURE_ZOOM, MSize(3840, 2160),
         1.0f, ENUM_N3D_MODE::E_LEARNING},

        // ===== Test n3d groups  ====
        // Multiple @ 4K VSDoF
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(3840, 2160),
         1.0f, ENUM_N3D_MODE::E_DEFAULT, ENUM_N3D_GROUP::E_MULTIPLE},
        // Multiple @ 4K Zoom
        {eSTEREO_SCENARIO_PREVIEW, E_DUALCAM_FEATURE_ZOOM, MSize(3840, 2160),
         1.0f, ENUM_N3D_MODE::E_LEARNING, ENUM_N3D_GROUP::E_MULTIPLE},

        // ===== Test n3d init types  =====
        // LazyInit @ Warping+Learning Single 4K VSDoF
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(3840, 2160),
         1.0f, ENUM_N3D_MODE::E_DEFAULT, ENUM_N3D_GROUP::E_SINGLE,
         ENUM_N3D_INIT_TYPE::E_LAZY_INIT},
        // LazyInit @ Warping+Learning Multiple 4K VSDoF
        {eSTEREO_SCENARIO_PREVIEW, E_STEREO_FEATURE_VSDOF, MSize(3840, 2160),
         1.0f, ENUM_N3D_MODE::E_DEFAULT, ENUM_N3D_GROUP::E_MULTIPLE,
         ENUM_N3D_INIT_TYPE::E_LAZY_INIT},
        // LazyInit @ Learning Single 4K
        {eSTEREO_SCENARIO_PREVIEW, E_DUALCAM_FEATURE_ZOOM, MSize(3840, 2160),
         1.0f, ENUM_N3D_MODE::E_LEARNING, ENUM_N3D_GROUP::E_SINGLE,
         ENUM_N3D_INIT_TYPE::E_LAZY_INIT},
        // LazyInit @ Learning Multiple 4K
        {eSTEREO_SCENARIO_PREVIEW, E_DUALCAM_FEATURE_ZOOM, MSize(3840, 2160),
         1.0f, ENUM_N3D_MODE::E_LEARNING, ENUM_N3D_GROUP::E_MULTIPLE,
         ENUM_N3D_INIT_TYPE::E_LAZY_INIT}
    };

    for (auto &param : testParams) {
      const bool IS_RECORD      = (param.scenario == eSTEREO_SCENARIO_RECORD);

      // activate
      StereoSettingProvider::setLogicalDeviceParam(
        {_logicalDeviceID, param.featureMode, param.previewSize, IS_PORTRAIT,
         IS_RECORD, EIS_FACTOR, param.pvCropRatioCfg, E_PREVIEW_FPS_NORMAL});
      // finalize all groups p1 yuv size (multi-instances requirement)
      for (const auto& item : _sensorIdMap) {
        StereoSettingProvider::finalizeP1YuvSize(param.previewSize,
                                                 item.first);
        StereoSettingProvider::loadAFStaticInfo(item.second);
      }

      auto RunWarpMode = [&](const ENUM_N3D_MODE mode) -> bool {
        if (mode == ENUM_N3D_MODE::E_DEFAULT ||
            mode == ENUM_N3D_MODE::E_WARPING) {
          return true;
        } else {
          return false;
        }
      };
      // create instance
      {
        StereoHAL::N3D_HAL_INIT_PARAM initParam;
        initParam.eMode               = param.n3dMode,
        initParam.eGroup              = param.n3dGroup,
        initParam.eInitType           = param.initType,
        initParam.eScenario           = param.scenario,
        initParam.warpMapAuxiBufCount = 8;
        _n3dHal = StereoHAL::N3D_HAL::createInstance(initParam);
        _runWarpMode                  = RunWarpMode(initParam.eMode);
      }
      // iterate through all possible groups
      for (const auto& item : _sensorIdMap) {
        param.pvCropRatioRt = item.first;  // get run time preview crop ratio
        _printParam(param);
        _setUp(param.scenario, param.pvCropRatioRt);
        _runWarping(param.pvCropRatioRt);
        _runLearning(param.pvCropRatioRt);
        _tearDown();
      }
      // delete instance
      {
        _n3dHal      = nullptr;
        _runWarpMode = false;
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

  virtual ENUM_N3D_MODE _getN3DMode() {
    printf("Select mode:\n");
    int idx = 0;
    for (auto &s : _N3DMODES) {
      printf(" [%d] %s\n", idx++, s.second.c_str());
    }
    printf(" > ");

    int input;
    std::cin >> input;

    if (input < _N3DMODES.size()) {
      return _N3DMODES[input].first;
    }

    printf("Invalid input, return Warping+Learning as default\n");
    return ENUM_N3D_MODE::E_DEFAULT;
  }

  virtual ENUM_N3D_GROUP _getN3DGroup() {
    printf("Select group:\n");
    int idx = 0;
    for (auto &s : _N3DGROUPS) {
      printf(" [%d] %s\n", idx++, s.second.c_str());
    }
    printf(" > ");

    int input;
    std::cin >> input;

    if (input < _N3DGROUPS.size()) {
      return _N3DGROUPS[input].first;
    }

    printf("Invalid input, return single group as default\n");
    return ENUM_N3D_GROUP::E_SINGLE;
  }

  virtual ENUM_N3D_INIT_TYPE _getN3DType() {
    printf("Select type:\n");
    int idx = 0;
    for (auto &s : _N3DTYPES) {
      printf(" [%d] %s\n", idx++, s.second.c_str());
    }
    printf(" > ");

    int input;
    std::cin >> input;

    if (input < _N3DTYPES.size()) {
      return _N3DTYPES[input].first;
    }

    printf("Invalid input, return default init as default\n");
    return ENUM_N3D_INIT_TYPE::E_DEFAULT_INIT;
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
    { E_DUALCAM_FEATURE_ZOOM,        "Zoom"         }
  };

  const std::vector<MSize> _PREVIEW_SIZES = {
    // 16:9
    MSize(3840, 2160),
    MSize(1920, 1080),
    MSize(1280, 720),
    // 4:3
    MSize(1440, 1080),
    // 1:1
    MSize(1080, 1080),
    MSize(500, 500)
  };

  const std::vector<std::pair<ENUM_N3D_MODE, std::string>> _N3DMODES = {
    { ENUM_N3D_MODE::E_WARPING,  "Warping"          },
    { ENUM_N3D_MODE::E_LEARNING, "Learning"         },
    { ENUM_N3D_MODE::E_DEFAULT,  "Warping+Learning" }
  };

  const std::vector<std::pair<ENUM_N3D_GROUP, std::string>> _N3DGROUPS = {
    { ENUM_N3D_GROUP::E_SINGLE,    "Single Instance"   },
    { ENUM_N3D_GROUP::E_MULTIPLE,  "Multiple Instance" }
  };

  const std::vector<std::pair<ENUM_N3D_INIT_TYPE, std::string>> _N3DTYPES = {
    { ENUM_N3D_INIT_TYPE::E_DEFAULT_INIT,  "Default Init" },
    { ENUM_N3D_INIT_TYPE::E_LAZY_INIT,     "Lazy Init"    }
  };

  // instance
  std::shared_ptr<StereoHAL::N3D_HAL> _n3dHal = nullptr;

  // frame serials
  int32_t _frameNo = 123;

  // warping
  std::shared_ptr<mcam::IImageBuffer> _outAuxiWMap = nullptr;
  bool _runWarpMode = false;
  // learning
  std::shared_ptr<mcam::IImageBuffer> _inFE1BO = nullptr;
  std::shared_ptr<mcam::IImageBuffer> _inFE1CO = nullptr;
  std::shared_ptr<mcam::IImageBuffer> _inFE2BO = nullptr;
  std::shared_ptr<mcam::IImageBuffer> _inFE2CO = nullptr;
  std::shared_ptr<mcam::IImageBuffer> _inFM1BO = nullptr;
  std::shared_ptr<mcam::IImageBuffer> _inFM1CO = nullptr;
  std::shared_ptr<mcam::IImageBuffer> _inFM2BO = nullptr;
  std::shared_ptr<mcam::IImageBuffer> _inFM2CO = nullptr;
};

#endif  // FEATURE_COMMON_VSDOF_HAL_N3D_TEST_H3D_HAL_UT_H_
