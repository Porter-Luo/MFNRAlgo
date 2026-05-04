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
#ifndef FEATURE_COMMON_VSDOF_HAL_VIDEOAIDEPTH_TEST_VIDEOAIDEPTH_HAL_UT_H_
#define FEATURE_COMMON_VSDOF_HAL_VIDEOAIDEPTH_TEST_VIDEOAIDEPTH_HAL_UT_H_

#define LOG_TAG "VIDEOAIDEPTH_HAL_UT"

#include <gtest/gtest.h>
#include <limits.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_setting_provider.h>
#include <mtkcam-interfaces/feature/stereo/hal/stereo_size_provider.h>
#include <videoaidepth_hal.h>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverloaded-virtual"
#include <MTKVideoAIDepth.h>
#pragma GCC diagnostic pop
#include <mtkcam-interfaces/utils/LogicalCam/LogicalCamJSONUtil.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

#include <fstream>
#include <memory>
#include <sstream>

#include "internal/common/stereo_dp_util.h"

#define UT_CASE_PATH "/sdcard/VIDEOAIDEPTH_HAL_UT"
#define UT_CASE_IN_FOLDER UT_CASE_PATH "/in"
#define UT_CASE_GOLDEN_FOLDER UT_CASE_PATH "/golden"
#define UT_CASE_OUT_FOLDER UT_CASE_PATH "/out"

#define MY_LOGD(fmt, arg...)                     \
  if (LOG_ENABLED) {                             \
    printf("[D][%s]" fmt "\n", __func__, ##arg); \
  }
#define MY_LOGI(fmt, arg...)                     \
  if (LOG_ENABLED) {                             \
    printf("[I][%s]" fmt "\n", __func__, ##arg); \
  }
#define MY_LOGW(fmt, arg...) \
  printf("[W][%s] WRN(%5d):" fmt "\n", __func__, __LINE__, ##arg)
#define MY_LOGE(fmt, arg...) \
  printf("[E][%s] %s ERROR(%5d):" fmt "\n", __func__, __FILE__, __LINE__, ##arg)

#define FUNC_START MY_LOGD("[%s] +", __FUNCTION__)
#define FUNC_END MY_LOGD("[%s] -", __FUNCTION__)

#define PRINT_SIZE 1

inline void print(const char* tag, NSCam::MSize size) {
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

#define MYEXPECT_EQ(val1, val2) EXPECT_TRUE(isEqual(val1, val2))

class VideoAIDepthHALUTBase : public ::testing::Test {
 public:
  VideoAIDepthHALUTBase() {}
  virtual ~VideoAIDepthHALUTBase() {}

 protected:
  virtual const char* getUTCaseName() { return "VIDEO_AIDEPTH_UT"; }

  virtual void SetUp() {
    if (!_isReadyToUT) {
      return;
    }

    MY_LOGD("[Create VIDEOAIDEPTH_HAL...]");
    _pAIDepthHAL = VIDEO_AIDEPTH_HAL::createInstance();
    MY_LOGD("VIDEOAIDepthHAL %p", _pAIDepthHAL);

    const bool IS_PORTRAIT = false;
    const bool IS_RECORD = true;
    const MUINT32 EIS_FACTOR = 119;
    StereoSettingProvider::setStereoFeatureMode(
        E_STEREO_FEATURE_VSDOF, IS_PORTRAIT, IS_RECORD, EIS_FACTOR);

    // Update sensor sceanrio
    MUINT sensorScenarioMain1;
    MUINT sensorScenarioMain2;
    StereoSettingProvider::getSensorScenario(
        StereoSettingProvider::getStereoFeatureMode(), false,
        sensorScenarioMain1, sensorScenarioMain2, true);

    NSCam::MSize pvSize(1920, 1080);
    StereoSettingProvider::setPreviewSize(pvSize);

    loadParam();
    loadImages();
  }

  virtual void TearDown() {
    if (!_isReadyToUT) {
      return;
    }

    if (_pAIDepthHAL) {
      delete _pAIDepthHAL;
      _pAIDepthHAL = NULL;
    }

    if (_imgMain1.get()) {
      StereoDpUtil::freeImageBuffer(getUTCaseName(), _imgMain1);
    }

    if (_imgMain2.get()) {
      StereoDpUtil::freeImageBuffer(getUTCaseName(), _imgMain2);
    }

    if (_disparityMap.get()) {
      StereoDpUtil::freeImageBuffer(getUTCaseName(), _disparityMap);
    }

    if (_confidenceMap.get()) {
      StereoDpUtil::freeImageBuffer(getUTCaseName(), _confidenceMap);
    }

    if (_depthmap.get()) {
      StereoDpUtil::freeImageBuffer(getUTCaseName(), _depthmap);
    }

    if (_depthmapGolden.get()) {
      StereoDpUtil::freeImageBuffer(getUTCaseName(), _depthmapGolden);
    }
  }

  virtual void loadParam() {
    // Load Init Info
    json document;
    std::ifstream fin(UT_CASE_IN_FOLDER "/VIDEO_AIDEPTH_INIT_INFO.json");
    bool parseSuccess = false;
    if (fin) {
      try {
        document = json::parse(fin, nullptr, false);
        parseSuccess = true;
      } catch (json::parse_error& e) {
        CAM_ULOGW(NSCam::Utils::ULog::MOD_VSDOF_HAL, "Parse error: %s",
                  e.what());
      }
    }

    if (!parseSuccess) {
      CAM_ULOGE(NSCam::Utils::ULog::MOD_VSDOF_HAL,
                "Fail to parse VIDEO_AIDEPTH_INIT_INFO.json");
      return;
    }

    _input.mainCamPos = document["TuningInfo"]["flipFlag"].get<int>();
    _tuningInfo.imgWidth = document["TuningInfo"]["imgWidth"].get<int>();
    _tuningInfo.imgHeight = document["TuningInfo"]["imgHeight"].get<int>();
    _finalOutputSize.w = document["TuningInfo"]["imgFinalWidth"].get<int>();
    _finalOutputSize.h = document["TuningInfo"]["imgFinalHeight"].get<int>();

    _tuningInfo.imgFinalWidth = _finalOutputSize.w;
    _tuningInfo.convergenceOffset =
        document["TuningInfo"]["convergenceOffset"].get<int>();
    _tuningInfo.dispGain = document["TuningInfo"]["dispGain"].get<int>();
    fin.close();
    fin.clear();

    // Load Params
    fin.open(UT_CASE_IN_FOLDER "/VIDEO_AIDEPTH_PROC_INFO.json");
    parseSuccess = false;
    if (fin) {
      try {
        document = json::parse(fin, nullptr, false);
        parseSuccess = true;
      } catch (json::parse_error& e) {
        CAM_ULOGW(NSCam::Utils::ULog::MOD_VSDOF_HAL, "Parse error: %s",
                  e.what());
      }
    }

    if (!parseSuccess) {
      CAM_ULOGE(NSCam::Utils::ULog::MOD_VSDOF_HAL,
                "Fail to parse VIDEO_AIDEPTH_PROC_INFO.json");
      return;
    }

    _input.iso = document["ParamInfo"]["ISOValue"].get<int>();
    _input.exposureTime = document["ParamInfo"]["ExposureTime"].get<int>();
    _imgSize.w = document["ImgInfo"]["ImgLRWidth"].get<int>();
    _imgSize.w = document["ImgInfo"]["ImgLRHeight"].get<int>();
    _depthSize.w = document["ImgInfo"]["Width"].get<int>();
    _depthSize.h = document["ImgInfo"]["Height"].get<int>();
    _input.dumpHint = &_dumphint;

    fin.close();
    fin.clear();

    // Alloc buffers
    _imgMain1 = StereoDpUtil::allocImageBuffer(LOG_TAG, "_imgMain1", eImgFmt_Y8,
                                               _imgSize, !IS_ALLOC_GB);
    _imgMain2 = StereoDpUtil::allocImageBuffer(LOG_TAG, "_imgMain2", eImgFmt_Y8,
                                               _imgSize, !IS_ALLOC_GB);
    _disparityMap = StereoDpUtil::allocImageBuffer(
        LOG_TAG, "_disparityMap", eImgFmt_Y8, _depthSize, !IS_ALLOC_GB);
    _confidenceMap = StereoDpUtil::allocImageBuffer(
        LOG_TAG, "_confidenceMap", eImgFmt_Y8, _depthSize, !IS_ALLOC_GB);
    _depthmap = StereoDpUtil::allocImageBuffer(LOG_TAG, "_depthmap", eImgFmt_Y8,
                                               _finalOutputSize, !IS_ALLOC_GB);

    _input.imageMain1 = _imgMain1.get();
    _input.imageMain2 = _imgMain2.get();
    _input.disparityMap = _disparityMap.get();
    _input.confidenceMap = _confidenceMap.get();
    _output.depthMap = _depthmap.get();
  }

  virtual void init() {}

  void loadImages() {
    char filePath[256];
    snprintf(filePath, sizeof(filePath),
             UT_CASE_IN_FOLDER "/BID_N3D_OUT_MV_Y_%dx%d.yuv",
             _tuningInfo.imgWidth, _tuningInfo.imgHeight);
    readImage(filePath, _imgMain1.get());
    snprintf(filePath, sizeof(filePath),
             UT_CASE_IN_FOLDER "/BID_N3D_OUT_SV_Y_%dx%d.yuv",
             _tuningInfo.imgWidth, _tuningInfo.imgHeight);
    readImage(filePath, _imgMain2.get());
    snprintf(filePath, sizeof(filePath),
             UT_CASE_IN_FOLDER "/BID_OCC_OUT_NOC_M_%dx%d.yuv",
             _tuningInfo.imgWidth, _tuningInfo.imgHeight);
    readImage(filePath, _disparityMap.get());
    snprintf(filePath, sizeof(filePath),
             UT_CASE_IN_FOLDER "/BID_OCC_OUT_CFM_M_%dx%d.yuv",
             _tuningInfo.imgWidth, _tuningInfo.imgHeight);
    readImage(filePath, _confidenceMap.get());

    // _depthmap
    _depthmap = StereoDpUtil::allocImageBuffer(
        getUTCaseName, "depthmap", eImgFmt_Y8, _finalOutputSize, !IS_ALLOC_GB);
    if (!_depthmap.get()) {
      MY_LOGE("Cannot alloc depthmap");
      return;
    }
    // _depthmapGolden
  }

  virtual bool readImage(char* path, mcam::IImageBuffer* image) {
    struct stat st;
    ::memset(&st, 0, sizeof(struct stat));

    if (stat(path, &st) == -1) {
      MY_LOGD("%s does not exist", path);
      return false;
    }

    FILE* fp = fopen(path, "r");
    if (fp) {
      for (size_t p = 0; p < image->getPlaneCount(); ++p) {
        fread(reinterpret_cast<void*>(image->getBufVA(p)), 1,
              image->getBufSizeInBytes(p), fp);
      }

      fclose(fp);
      fp = NULL;
    } else {
      MY_LOGE("Cannot open %s, err: %s", path, strerror(errno));
      return false;
    }

    return true;
  }

  virtual void readBuffer(char* path, void* buffer) {
    if (NULL == buffer) {
      return;
    }

    struct stat st;
    ::memset(&st, 0, sizeof(struct stat));

    if (stat(path, &st) == -1) {
      MY_LOGE("%s does not exist", path);
      return;
    }

    FILE* fp = fopen(path, "r");
    if (fp) {
      fread(buffer, 1, st.st_size, fp);
      fclose(fp);
      fp = NULL;
    } else {
      MY_LOGE("Cannot open %s, err: %s", path, strerror(errno));
    }
  }

  virtual bool isResultEmpty() { return false; }

  virtual bool isBitTrue() { return true; }

 protected:
  // AIDEPTH parameters
  VIDEO_AIDEPTH_HAL* _pAIDepthHAL = NULL;
  VIDEO_AIDEPTH_HAL_PARAMS _input;
  VIDEO_AIDEPTH_HAL_OUTPUT _output;
  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT _dumphint;

  // data
  NSCam::MSize _imgSize;
  NSCam::MSize _depthSize;
  NSCam::MSize _finalOutputSize;
  VideoAIDepthTuningInfo _tuningInfo;
  VideoAIDepthInitInfo _initInfo;
  VideoAIDepthParam _paramInfo;

  std::shared_ptr<mcam::IImageBuffer> _imgMain1;
  std::shared_ptr<mcam::IImageBuffer> _imgMain2;
  std::shared_ptr<mcam::IImageBuffer> _disparityMap;
  std::shared_ptr<mcam::IImageBuffer> _confidenceMap;
  std::shared_ptr<mcam::IImageBuffer> _depthmap;
  std::shared_ptr<mcam::IImageBuffer> _depthmapGolden;

  bool _isReadyToUT = true;
  bool LOG_ENABLED =
      StereoSettingProvider::isLogEnabled("vendor.STEREO.log.hal.vaidepth.ut");
};

#endif  // FEATURE_COMMON_VSDOF_HAL_VIDEOAIDEPTH_TEST_VIDEOAIDEPTH_HAL_UT_H_
