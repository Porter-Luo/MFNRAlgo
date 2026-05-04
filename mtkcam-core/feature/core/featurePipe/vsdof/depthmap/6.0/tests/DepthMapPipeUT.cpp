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

#define LOG_TAG "DepthMapPipe/test/PipeTest"

#include <gtest/gtest.h>

#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h"
#include "mtkcam-interfaces/feature/stereo/StereoCamEnum.h"
#include "mtkcam-interfaces/feature/stereo/pipe/IDepthMapPipe.h"

#include "6.0/utils/Log.h"
#include "6.0/utils/CountingSemaphore.h"
#include "6.0/tests/common/TestUtil.h"
#include "6.0/tests/common/BaseTest.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_SFPIPE_DEPTH);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSDepthMap {

using std::literals::chrono_literals::operator""ms;
using DepthParamPtr = std::shared_ptr<NSDepthMap::FeaturePipeParam>;
using DepthEnquePackPtr = std::shared_ptr<DepthEnquePack>;
using StereoHAL::featureModeToStrings;
using NSCam::v1::Stereo::StereoFeatureMode;
using NSCam::v1::Stereo::E_STEREO_FEATURE_VSDOF;
using NSCam::v1::Stereo::E_STEREO_FEATURE_MTK_DEPTHMAP;
using NSCam::v1::Stereo::E_DUALCAM_FEATURE_ZOOM;

class PipeTest : public BaseTest {
 public:
  PipeTest() {
    // Set in main.cpp
    _logicalDeviceID = StereoSettingProvider::getLogicalDeviceID();
    // construct groupKeys
    _groupKeys = StereoSettingProvider::getStereoGroupKeys();
    // construct sensorIdMap
    for (const auto key : _groupKeys) {
      std::vector<int32_t> sensorId = {-1, -1};
      StereoSettingProvider::getStereoSensorIndex(sensorId[0], sensorId[1],
                                                  key);
      _sensorIdMap.emplace(key, sensorId);
    }
    // Reset setting provider
    StereoSettingProvider::setLogicalDeviceParam({_logicalDeviceID, 0});
  }

  enum eCBMsg {
    MSG_DEPTH_DONE,
    MSG_DEPTH_BUF_RELEASED,
    MSG_FE_BUF_RELEASED,
    MSG_TOTAL
  };
  static void CB_FUNC(const FeaturePipeParam::eResultMsg msg,
                      const FeaturePipeParam& param) {
    const std::string MSG_STR = FeaturePipeParam::toResultMsgStr(msg);
    PipeTest* pContext = reinterpret_cast<PipeTest*>(param.m_parent);
    {
      std::lock_guard<std::mutex> _l(pContext->_lock);
      printf("CB_FUNC++ %s\n", MSG_STR.c_str());
      if (msg == NSDepthMap::FeaturePipeParam::RESULT_DEPTH_READY ||
          msg == NSDepthMap::FeaturePipeParam::RESULT_DEPTH_NOT_READY ||
          msg == NSDepthMap::FeaturePipeParam::RESULT_SKIP_DEPTH) {
        pContext->_targetSet.set(MSG_DEPTH_DONE);
      } else if (msg ==
                 NSDepthMap::FeaturePipeParam::RESULT_BUF_RELEASED_DEPTH) {
        pContext->_targetSet.set(MSG_DEPTH_BUF_RELEASED);
      } else if (msg ==
                 NSDepthMap::FeaturePipeParam::RESULT_BUF_RELEASED_FE) {
        pContext->_targetSet.set(MSG_FE_BUF_RELEASED);
      }
      if (pContext->_targetSet.all()) {
        pContext->_semaphore->release();
      }
      printf("CB_FUNC-- %s\n", MSG_STR.c_str());
    }
  }

  bool ignoreTest() { return false; }

 protected:
  struct TestParam {
    ENUM_STEREO_SCENARIO scenario           = eSTEREO_SCENARIO_PREVIEW;
    MSize previewSize                       = MSize(1920, 1080);
    uint32_t reqFps                         = 30;
    float pvCropRatioCfg                    = 1.0f;
    float pvCropRatioRt                     = 1.0f;
    int featureMode                         = -1;
    IDepthMapPipe::eFeatureMode pipeMode    = IDepthMapPipe::FEATURE_VSDOF;
    bool needF0DS2                          = false;
    bool isOisOn                            = false;

    TestParam(const ENUM_STEREO_SCENARIO scen,
              const MSize pvSize,
              const uint32_t fps,
              const float ratio,
              const float feature,
              const IDepthMapPipe::eFeatureMode pipeFeature,
              const bool isDS2 = false,
              const bool isOis = false)
      : scenario(scen),
        previewSize(pvSize),
        reqFps(fps),
        featureMode(feature),
        pipeMode(pipeFeature),
        needF0DS2(isDS2),
        isOisOn(isOis) {
      if (ratio > 1.0f) {
        pvCropRatioCfg    = 1.0f / ratio;
      } else {
        pvCropRatioCfg    = ratio;
      }
    }

    std::string toStr() const {
      auto toPipeModeStr = [&]() -> std::string {
        return IDepthMapPipe::toFeatureModeStr(pipeMode);
      };
      std::ostringstream oss;
      oss << "===============================================================\n"
          << "Scenario      : " << toStereoScenarioStr(scenario)         << "\n"
          << "Request FPS   : " << reqFps                                << "\n"
          << "Preview Size  : " << previewSize.w << "x" << previewSize.h << "\n"
          << "CFG Crop Ratio: " << std::setprecision(3)
                                << pvCropRatioCfg
                                << std::setprecision(3)
                                << "(" << 1.0f / pvCropRatioCfg << "X)"  << "\n"
          << "RT Crop Ratio : " << std::setprecision(3)
                                << pvCropRatioRt
                                << std::setprecision(3)
                                << "(" << 1.0f / pvCropRatioRt << "X)"   << "\n"
          << "Feature Mode  : " << featureModeToStrings(featureMode)     << "\n"
          << "Pipe Mode     : " << toPipeModeStr()                       << "\n"
          << "Need F0 DS2   : " << needF0DS2                             << "\n"
          << "Is OIS On     : " << isOisOn                               << "\n"
          << "==============================================================\n";
      return oss.str();
    }
  };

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

  virtual void _runAutoTest() {
    const bool IS_F1_DS2      = true;
    const bool IS_OIS_ON      = true;
    const uint32_t EIS_FACTOR = 100;
    const bool IS_PORTRAIT    = false;

    // Init test cases
    std::vector<TestParam> testParams = {
      // VSDoF Semi 3rd party
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 1.0f,
       E_STEREO_FEATURE_MTK_DEPTHMAP,
       IDepthMapPipe::FEATURE_MTK_UNPROCESS_DEPTH},
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 2.0f,
       E_STEREO_FEATURE_MTK_DEPTHMAP,
       IDepthMapPipe::FEATURE_MTK_UNPROCESS_DEPTH},
      {eSTEREO_SCENARIO_PREVIEW, MSize(3840, 2160), 30, 1.0f,
       E_STEREO_FEATURE_MTK_DEPTHMAP,
       IDepthMapPipe::FEATURE_MTK_UNPROCESS_DEPTH},
      {eSTEREO_SCENARIO_PREVIEW, MSize(3840, 2160), 30, 2.0f,
       E_STEREO_FEATURE_MTK_DEPTHMAP,
       IDepthMapPipe::FEATURE_MTK_UNPROCESS_DEPTH},
      //
      // VSDoF Semi 3rd party w/ OIS
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 1.0f,
       E_STEREO_FEATURE_MTK_DEPTHMAP,
       IDepthMapPipe::FEATURE_MTK_UNPROCESS_DEPTH,
       !IS_F1_DS2, IS_OIS_ON},
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 2.0f,
       E_STEREO_FEATURE_MTK_DEPTHMAP,
       IDepthMapPipe::FEATURE_MTK_UNPROCESS_DEPTH,
       !IS_F1_DS2, IS_OIS_ON},
      //
      // VSDoF TK
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 1.0f,
       E_STEREO_FEATURE_VSDOF,
       IDepthMapPipe::FEATURE_VSDOF},
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 2.0f,
       E_STEREO_FEATURE_VSDOF,
       IDepthMapPipe::FEATURE_VSDOF},
      {eSTEREO_SCENARIO_PREVIEW, MSize(3840, 2160), 30, 1.0f,
       E_STEREO_FEATURE_VSDOF,
       IDepthMapPipe::FEATURE_VSDOF},
      {eSTEREO_SCENARIO_PREVIEW, MSize(3840, 2160), 30, 2.0f,
       E_STEREO_FEATURE_VSDOF,
       IDepthMapPipe::FEATURE_VSDOF},
      //
      // VSDoF w/ DS2
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 1.0f,
       E_STEREO_FEATURE_VSDOF,
       IDepthMapPipe::FEATURE_VSDOF,
       IS_F1_DS2},
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 2.0f,
       E_STEREO_FEATURE_VSDOF,
       IDepthMapPipe::FEATURE_VSDOF,
       IS_F1_DS2},
      //
      // VSDoF TK w/ OIS
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 1.0f,
       E_STEREO_FEATURE_VSDOF,
       IDepthMapPipe::FEATURE_VSDOF,
       !IS_F1_DS2, IS_OIS_ON},
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 2.0f,
       E_STEREO_FEATURE_VSDOF,
       IDepthMapPipe::FEATURE_VSDOF,
       !IS_F1_DS2, IS_OIS_ON},
      //
      // N3D SAT w/o DS2
      {eSTEREO_SCENARIO_PREVIEW, MSize(3840, 2160), 30, 1.0f,
       E_DUALCAM_FEATURE_ZOOM,
       IDepthMapPipe::FEATURE_MTK_N3D_LEARNING},
      {eSTEREO_SCENARIO_PREVIEW, MSize(3840, 2160), 60, 1.0f,
       E_DUALCAM_FEATURE_ZOOM,
       IDepthMapPipe::FEATURE_MTK_N3D_LEARNING},
      //
      // N3D SAT w DS2
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 30, 1.0f,
       E_DUALCAM_FEATURE_ZOOM,
       IDepthMapPipe::FEATURE_MTK_N3D_LEARNING,
       IS_F1_DS2},
      {eSTEREO_SCENARIO_PREVIEW, MSize(1920, 1080), 60, 1.0f,
       E_DUALCAM_FEATURE_ZOOM,
       IDepthMapPipe::FEATURE_MTK_N3D_LEARNING,
       IS_F1_DS2},
       //
       // N3D SAT w OIS
      {eSTEREO_SCENARIO_PREVIEW, MSize(3840, 2160), 30, 1.0f,
       E_DUALCAM_FEATURE_ZOOM,
       IDepthMapPipe::FEATURE_MTK_N3D_LEARNING,
       !IS_F1_DS2, IS_OIS_ON},
      {eSTEREO_SCENARIO_PREVIEW, MSize(3840, 2160), 30, 1.0f,
       E_DUALCAM_FEATURE_ZOOM,
       IDepthMapPipe::FEATURE_MTK_N3D_LEARNING,
       IS_F1_DS2, IS_OIS_ON}
    };

    for (auto &param : testParams) {
      const bool IS_RECORD = (param.scenario == eSTEREO_SCENARIO_RECORD);
      // activate
      StereoSettingProvider::setLogicalDeviceParam(
        {_logicalDeviceID, param.featureMode, param.previewSize, IS_PORTRAIT,
         IS_RECORD, EIS_FACTOR, param.pvCropRatioCfg, E_PREVIEW_FPS_NORMAL});
      // finalize all groups p1 yuv size (dynamic path requirement)
      for (const auto& item : _sensorIdMap) {
        for (auto it = item.second.begin(); it != item.second.end(); it++) {
          StereoSettingProvider::setOISConfigStatus(
            *it, MTK_OIS_INFO_T(*it, param.isOisOn, MSize(33, 19),
                                Utils::SENSOR_TYPE_SOIS_WIDE_DATA));
        }
        // size must be finalzed after OIS status is configed
        StereoSettingProvider::finalizeP1YuvSize(param.previewSize,
                                                 item.first);
        StereoSettingProvider::loadAFStaticInfo(item.second);
      }
      // create instance
      {
        _setUp(param);
      }
      // iterate through all possible groups
      for (const auto& item : _sensorIdMap) {
        param.pvCropRatioRt = item.first;  // get run time preview crop ratio
        StereoSettingProvider::getStereoSensorIndex(_sensorIDs[0],
                                                    _sensorIDs[1],
                                                    param.pvCropRatioRt);
        _printParam(param);
        _enqueRequest(param.pvCropRatioRt);
        _waitRequestCB();
        _releaseRequest();
      }
      // delete instance
      {
        _tearDown();
      }
      // de-activate
      StereoSettingProvider::setLogicalDeviceParam(
        {_logicalDeviceID, 0});
    }
  }

  virtual void _runManualTest() {
    TestParam param(_getScenario(),
                    _getPreviewSize(),
                    _getRequestFps(),
                    _getZoomRatio(),
                    _getFeatureMode(),
                    _getPipeMode());
    const uint32_t EIS_FACTOR = 100;
    const bool IS_PORTRAIT    = false;
    const bool IS_RECORD = (param.scenario == eSTEREO_SCENARIO_RECORD);
    // activate
    StereoSettingProvider::setLogicalDeviceParam(
      {_logicalDeviceID, param.featureMode, param.previewSize, IS_PORTRAIT,
        IS_RECORD, EIS_FACTOR, param.pvCropRatioCfg, E_PREVIEW_FPS_NORMAL});
    StereoSettingProvider::finalizeP1YuvSize(param.previewSize);
    param.pvCropRatioRt = param.pvCropRatioCfg;
    // create instance
    {
      _setUp(param);
    }
    {
      _printParam(param);
      _enqueRequest(param.pvCropRatioRt);
      _waitRequestCB();
      _releaseRequest();
    }
    // delete instance
    {
      _tearDown();
    }
    // de-activate
    StereoSettingProvider::setLogicalDeviceParam(
      {_logicalDeviceID, 0});
  }

  virtual void _setUp(const TestParam& param) {
    printf("setUp++\n");
    _curScenario = param.scenario;
    _isLearnMode = param.pipeMode == IDepthMapPipe::FEATURE_MTK_N3D_LEARNING;

    // all sensor ids
    std::vector<int32_t> sensorIds;
    for (const auto& item : _sensorIdMap) {
      if (sensorIds.empty()) {
        sensorIds = item.second;
        continue;
      }
      for (size_t i = 0; i < item.second.size(); ++i) {
        auto search = std::find(begin(sensorIds), end(sensorIds),
                                item.second[i]);
        if (search == end(sensorIds)) {
          sensorIds.emplace_back(item.second[i]);
        }
      }
    }

    // sensor id map
    std::unordered_map<float, std::vector<uint32_t> > sensorIdMap;
    for (size_t i = 0; i < _groupKeys.size(); ++i) {
      std::vector<uint32_t> _sensorIds = {0, 0};
      int32_t master = -1, slave = -1;
      StereoSettingProvider::getStereoSensorIndex(master, slave, _groupKeys[i]);
      _sensorIds[0] = master;
      _sensorIds[1] = slave;
      sensorIdMap.emplace(_groupKeys[i], _sensorIds);
    }

    CameraInfoMapT camInfoMap;
    {
      for (size_t i = 0; i < sensorIds.size(); ++i) {
        camInfoMap.emplace(sensorIds[i], CameraInfo());
      }
    }

    IDepthMapPipe::OISInfoMap oisInfoMap;
    {
      for (size_t i = 0; i < sensorIds.size(); ++i) {
        const auto config = StereoSettingProvider::getOISConfig(sensorIds[i]);
        IDepthMapPipe::OISInfo oisInfo;
        oisInfo.sensorID = sensorIds[i];
        oisInfo.oisEnabled = config.oisEnabled;
        oisInfo.oisVectorSize = config.oisVectorSize;
        oisInfoMap.emplace(sensorIds[i], oisInfo);
      }
    }

    IDepthMapPipe::UsageHint hint;
    {
      hint.m_sensor_id_map    = sensorIdMap;
      hint.m_camera_info_map  = camInfoMap;
      hint.m_ois_info_map     = oisInfoMap;

      // from test param
      hint.m_scenario         = param.scenario;
      hint.m_req_fps          = param.reqFps;
      hint.m_need_f0_ds2      = param.needF0DS2;
      hint.m_feature_mode     = param.pipeMode;
      hint.m_is_slant         =
        StereoSettingProvider::isSlantCameraModule(param.pvCropRatioCfg);
      hint.m_use_dvgf         = true;
      if (_isLearnMode) {
        hint.m_active_groups  = _groupKeys;
      } else {
        hint.m_active_groups.emplace_back(param.pvCropRatioCfg);
      }
    }
    _featurePipe = IDepthMapPipe::createInstance(hint);
    if (_featurePipe) {
      EXPECT_TRUE(_featurePipe->init()) << "init DepthMapPipe failed";
      return;
    } else {
      VSDOF_LOGE("Cannot create DepthMapPipe");
      return;
    }
    printf("setUp--\n");
  }

  virtual void _enqueRequest(const float rtPvCropRatio) {
    printf("enqueRequest++\n");
    const bool IS_FULL_PACK = true;
    const int32_t MODULE_ROT =
      StereoSettingProvider::getModuleRotation(rtPvCropRatio);

    // request
    auto request = std::make_shared<NSDepthMap::FeaturePipeParam>(
      _magicNo - 1, _magicNo, _sensorIDs[0], _sensorIDs[1],
      IS_FULL_PACK, MODULE_ROT, CB_FUNC, this);
    // image/meta buffer
    auto pack = std::make_shared<DepthEnquePack>(
                  _curScenario, 1.0f/rtPvCropRatio);

    prepareMetadata(request, pack);
    prepareInputBuffer(request, pack);
    if (!_isLearnMode) {
      prepareOutputBuffer(request, pack);
    }

    _semaphore  = std::make_shared<CountingSemaphore>(1);

    _featurePipe->enque(request);

    _magicNo++;
    _packHolder = pack;  // hold life-cycle
    printf("enqueRequest--\n");
  }

  virtual void _waitRequestCB() {
    printf("waitRequestCB++\n");
    _semaphore->acquire();
    _featurePipe->flush();
    printf("waitRequestCB--\n");
  }

  virtual void _releaseRequest() {
    printf("releaseRequest++\n");
    _packHolder  = nullptr;
    _semaphore   = nullptr;
    _targetSet.reset();
    _sensorIDs[0] = -1;
    _sensorIDs[1] = -1;
    printf("releaseRequest--\n");
  }

  virtual void _tearDown() {
    printf("tearDown++\n");
    _curScenario = StereoHAL::eSTEREO_SCENARIO_UNKNOWN;
    _isLearnMode = false;
    if (_featurePipe != nullptr) {
      _featurePipe->uninit();
      _featurePipe->destroyInstance();
      _featurePipe = nullptr;
    }
    printf("tearDown--\n");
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

  virtual uint32_t _getRequestFps() {
    printf("Select request fps:\n");
    int idx = 0;
    for (auto &s : _REQUESTFPS) {
      printf(" [%d] %d\n", idx++, s);
    }
    printf(" > ");

    int input;
    std::cin >> input;

    if (input < _REQUESTFPS.size()) {
      return _REQUESTFPS[input];
    }

    printf("Invalid input, return 30 as default\n");
    return 30;
  }

  virtual float _getZoomRatio() {
    printf("Set preview crop ratio[1.0 ~ 4.0]: ");
    float ratio = 1.0f;
    std::cin >> ratio;
    if (ratio >= 1.0f && ratio <= 4.0f) {
      return 1.0f / ratio;
    }

    printf("Invalid input, return 1.0 as default\n");
    return 1.0f;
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

  virtual IDepthMapPipe::eFeatureMode _getPipeMode() {
    printf("Select feature mode:\n");
    int idx = 0;
    for (auto &s : _PIPEMODES) {
      printf(" [%d] %s\n", idx++, s.second.c_str());
    }
    printf(" > ");

    int input;
    std::cin >> input;

    if (input < _PIPEMODES.size()) {
      return _PIPEMODES[input].first;
    }

    printf("Invalid input, return TK as default\n");
    return IDepthMapPipe::FEATURE_VSDOF;
  }

 protected:
  uint32_t _magicNo = 123;
  int _logicalDeviceID = -1;
  std::unordered_map<float, std::vector<int32_t> > _sensorIdMap;
  std::vector<float> _groupKeys;

  // config-level
  IDepthMapPipe* _featurePipe = nullptr;
  bool _isLearnMode = false;
  ENUM_STEREO_SCENARIO _curScenario;
  // request-level
  std::mutex _lock;
  DepthEnquePackPtr _packHolder = nullptr;
  std::shared_ptr<CountingSemaphore> _semaphore;
  std::bitset<MSG_TOTAL> _targetSet;
  std::vector<int32_t> _sensorIDs = {-1, -1};

  // Available Params
  const std::vector<std::pair<ENUM_STEREO_SCENARIO, std::string>> _SCENARIOS = {
    { eSTEREO_SCENARIO_PREVIEW, "Preview" },
    { eSTEREO_SCENARIO_RECORD , "Record"  }
  };

  const std::vector<MSize> _PREVIEW_SIZES = {
    MSize(3840, 2160),
    MSize(1920, 1080)
  };

  const std::vector<uint32_t> _REQUESTFPS = {
    30, 60
  };

  const std::vector<std::pair<StereoFeatureMode, std::string>> _FEATUREMODES = {
    { E_STEREO_FEATURE_VSDOF,        "VSDoF"        },
    { E_DUALCAM_FEATURE_ZOOM,        "Zoom"         }
  };

  const std::vector<
          std::pair<IDepthMapPipe::eFeatureMode, std::string>> _PIPEMODES = {
    { IDepthMapPipe::FEATURE_VSDOF,            "TK"           },
    { IDepthMapPipe::FEATURE_MTK_N3D_LEARNING, "N3D_LEARNING" }
  };
};

TEST_F(PipeTest, TEST) {
  if (ignoreTest()) {
    printf("Skip this test\n");
    return;
  }

  if (_isAutoMode()) {
    _runAutoTest();
  } else {
    _runManualTest();
  }
}

}  // namespace NSDepthMap
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
