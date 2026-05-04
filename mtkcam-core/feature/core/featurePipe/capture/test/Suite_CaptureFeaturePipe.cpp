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


// Standard C header file
#include <gtest/gtest.h>

#include <fstream>
#include <string>
#include <vector>
#include <memory>
#include <utility>
// Android system/core header file

// mtkcam custom header file

// mtkcam global header file
#include "mtkcam-interfaces/utils/metadata/IMetadata.h"
#include "mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
// Module header file
#include "mtkcam-core/feature/featurePipe/ICaptureFeaturePipe.h"
#include "mtkcam-interfaces/def/CameraInfo.h"
#include "mtkcam-interfaces/thirdparty/mtk/mtk_feature_type.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePlugin.h"
#include "mtkcam-interfaces/thirdparty/plugin/PipelinePluginType.h"
// Local header file
#include "CaptureFeaturePipeUT_Common.h"
#include "CaptureFeaturePipeUT_Environment.h"
// Log
#define LOG_TAG "CapturePipeUT/Suite_CaptureFeaturePipe"
#include "CaptureFeaturePipeUT_log.h"

/*******************************************************************************
 * TODO
 *******************************************************************************/
// 1. use builder pattern to build the request
// 2. add flush test
// 3. add stress test

/*******************************************************************************
 * Namespace start.
 ********************************************************************************/
namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {
namespace UnitTest {

namespace {
  static int32_t multiOutputs = NSCam::Utils::Properties::property_get_int32(
     "vendor.debug.camera.capture.outyuvs", 0);
  static int32_t testFB = NSCam::Utils::Properties::property_get_int32(
     "vendor.debug.camera.fb.enable", 0);
}

class CaptureFeaturePipeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    main1Index = MYEnvironment::getMain1Index();
    CameraInfoMapT cameraInfoMap;
    CameraInfo info;
    // cannot use IMetadataProvider to get camera info
    info.activeArray[0] = 0;
    info.activeArray[1] = 0;
    info.activeArray[2] = fsRawSize.w;
    info.activeArray[3] = fsRawSize.h;

    // create CaptureFeaturePipe
    UT_LOGD("create CaptureFeaturePipe +", main1Index);
    ICaptureFeaturePipe::UsageHint usage = ICaptureFeaturePipe::UsageHint();
    const std::vector<MUINT32> sensorList = MYEnvironment::getSensorList();
    cameraInfoMap.insert(std::make_pair(main1Index, info));

    pCaptureFeaturePipe =
        ICaptureFeaturePipe::createInstance(usage, sensorList, cameraInfoMap);
    UT_LOGD("create CaptureFeaturePipe -", main1Index);

    // init CaptureFeaturePipe
    pCaptureFeaturePipe->init();
    pCallback = std::make_shared<TestCallback>();
    pCaptureFeaturePipe->setCallback(pCallback);
  }

  void TearDown() override {
    SCOPED_TRACER_NAME("unit_pipe");
    pCaptureFeaturePipe->uninit();
    pCaptureFeaturePipe = nullptr;
    vCapRequests.clear();
    pCallback = nullptr;
  }

  void configCaptureFeatureRequest(CaptureFeatureFeatureID fid = NULL_FEATURE,
                                   int frameCount = 1, bool isRgbwIn = false) {
    for (int i = 0; i < frameCount; i++) {
      // create CaptureFeatureRequest
      auto pCapRequest = pCaptureFeaturePipe->acquireRequest();
      vCapRequests.emplace_back(pCapRequest);

      pCapRequest->addParameter(PID_REQUEST_NUM, 0);
      pCapRequest->addParameter(PID_FRAME_NUM, 0 + i);
      pCapRequest->addParameter(PID_FRAME_COUNT, frameCount);
      pCapRequest->addParameter(PID_FRAME_INDEX, 0 + i);
      pCapRequest->setIsPhysicalStream(false);
      pCapRequest->setSensorIndex(0, 0, -1);

      std::string fileFolder = "/vendor/bin/testdata/";
      switch (fid) {
        case FID_NR:
          if (isRgbwIn)
            fileFolder += "RgbwInNR/";
          else
            fileFolder += "SingleNR/";
          break;
        default:
          fileFolder += "NoFeature/";
          break;
      }

      std::string sMain1FSFilename;
      std::string sMain1FSWFilename;
      std::string sMain1YUVR3Filename;
      std::string sHalMetaFilename;
      std::string sDHalMetaFilename;
      std::string sAppMetaFilename;
      std::string fileList = fileFolder + "files.txt";
      std::ifstream ifs(fileList, std::ios::in);
      std::string str;

      auto getBufSize = [](const char* name, MSize& size) -> void {
        if (strlen(name) == 0) {
          std::cout << "cannot get filename" << std::endl;
          return;
        }

        char buf[512];
        char *substr = NULL;
        bool flag = false;
        int cnt = 0;
        int ret = 0;
        ret = snprintf(buf, sizeof(buf), "%s", name);
        if (ret < 0) {
          std::cout << "snprintf failed!" << std::endl;
          return;
        }

        char* token;
        char* rest = buf;
        int height = 0, width = 0;
        while ((token = strtok_r(rest, "_x", &rest))) {
          if (cnt == 1) {
              size.w = std::atoi(token);
          } else if (cnt == 2) {
              size.h = std::atoi(token);
              break;
          }
          cnt++;
        }
      };

      while (ifs >> str) {
        if (str.find("imgo") != std::string::npos) {
          sMain1FSFilename = str;
          getBufSize(sMain1FSFilename.c_str(), fsRawSize);
        } else if (str.find("imgwo") != std::string::npos) {
          sMain1FSWFilename = str;
          getBufSize(sMain1FSWFilename.c_str(), fsRawWSize);
        } else if (str.find("imgi") != std::string::npos) {
          sMain1YUVR3Filename = str;
          getBufSize(sMain1YUVR3Filename.c_str(), rsYuvR3Size);
        } else if (str.find("inApp") != std::string::npos) {
          sAppMetaFilename = str;
        } else if (str.find("inP1Hal") != std::string::npos) {
          sHalMetaFilename = str;
        } else if (str.find("inP1App") != std::string::npos) {
          sDHalMetaFilename = str;
        }
      }

      // add buffer
      pCapRequest->addBuffer(
          BID_MAN_IN_FULL,
          std::make_shared<WorkingBufferHandle>(
              "CAP_IN_FULL_RAW", eImgFmt_BAYER10, fsRawSize,
              (fileFolder + sMain1FSFilename).c_str()));
      // TODO(Tim): modify rgbw test flow
      // if (isRgbwIn) {
      //   // Under RGBW-in, W buffer uses the same file as RGB's one
      //   pCapRequest->addBuffer(
      //     BID_MAN_IN_W_FULL,
      //     std::make_shared<WorkingBufferHandle>(
      //         "CAP_IN_W_FULL_RAW", eImgFmt_BAYER10, fsRawWSize,
      //         (fileFolder + sMain1FSWFilename).c_str()));
      // }
      if (fid == NULL_FEATURE) {
        pCapRequest->addBuffer(
          BID_MAN_IN_CAP_YUV, std::make_shared<WorkingBufferHandle>(
              "CAP_IN_CAP_YUV", eImgFmt_MTK_YUV_P010, rsYuvR3Size,
              (fileFolder + sMain1YUVR3Filename).c_str()));
      }

      if (i == 0) {
        pCapRequest->addBuffer(
          BID_MAN_OUT_JPEG, std::make_shared<WorkingBufferHandle>(
            "CAP_OUT_JPEG", eImgFmt_NV21, yuvSize));
        pCapRequest->addBuffer(
          BID_MAN_OUT_THUMBNAIL, std::make_shared<WorkingBufferHandle>(
            "CAP_OUT_THUMBNAIL", eImgFmt_NV21, thumbSize));

        pCapRequest->addBuffer(
          BID_MAN_OUT_POSTVIEW, std::make_shared<WorkingBufferHandle>(
            "CAP_OUT_POSTVIEW", eImgFmt_NV21, yuvPostviewSize));

        if (multiOutputs > 0) {
          pCapRequest->addBuffer(
            BID_MAN_OUT_YUV00, std::make_shared<WorkingBufferHandle>(
              "CAP_OUT_YUV", eImgFmt_NV21, yuvSize));
          pCapRequest->addBuffer(
            BID_MAN_OUT_YUV01, std::make_shared<WorkingBufferHandle>(
              "CAP_OUT_YUV2", eImgFmt_NV21, yuvSize));
        }
      }
      // add metadata
      pCapRequest->addMetadata(MID_MAN_IN_APP,
                               std::make_shared<WorkingMetadataHandle>(
                                 (fileFolder + sAppMetaFilename).c_str()));
      pCapRequest->addMetadata(MID_MAN_IN_HAL,
                               std::make_shared<WorkingMetadataHandle>(
                                (fileFolder + sHalMetaFilename).c_str()));
      pCapRequest->addMetadata(MID_MAN_IN_P1_DYNAMIC,
                               std::make_shared<WorkingMetadataHandle>(
                                 (fileFolder + sDHalMetaFilename).c_str()));
      pCapRequest->addMetadata(MID_MAN_OUT_APP,
                               std::make_shared<WorkingMetadataHandle>());
      pCapRequest->addMetadata(MID_MAN_OUT_HAL,
                               std::make_shared<WorkingMetadataHandle>());

      // add basic feature
      // platform code
      #if CAPTURE_PIPE_IPVER == 65
        pCapRequest->addFeature(FID_DRE);
      #endif
      pCapRequest->addFeature(FID_CZ);
      pCapRequest->addFeature(FID_HFG);
      if (fid != NULL_FEATURE)
        pCapRequest->addFeature(fid);
      if (testFB > 0)
        pCapRequest->addFeature(FID_FB);
    }
  }

  char* name = "CFP_UT";
  std::shared_ptr<ICaptureFeaturePipe> pCaptureFeaturePipe;
  std::vector<std::shared_ptr<ICaptureFeatureRequest>> vCapRequests;
  std::shared_ptr<TestCallback> pCallback;
  MUINT32 main1Index;
};

/*******************************************************************************
 * TEST Define
 *******************************************************************************/
TEST_F(CaptureFeaturePipeTest, InitAndUnint) {
  SCOPED_TRACER();

  SUCCEED();
}

TEST_F(CaptureFeaturePipeTest, NoFeatureCapture) {
  SCOPED_TRACER();

  // const char* name = "NoFeatureCapture";
  configCaptureFeatureRequest();
  auto& pCapRequest = vCapRequests[0];

  {
    IMetadata* inHalMeta_main =
        pCapRequest->getMetadata(MID_MAN_IN_HAL)->native();
    MINT64 featureCombination = (NSPipelinePlugin::NO_FEATURE_NORMAL);
    trySetMetadata<MINT64>(inHalMeta_main, MTK_FEATURE_CAPTURE,
                           featureCombination);
  }

  pCaptureFeaturePipe->enque(pCapRequest);
  pCaptureFeaturePipe->releaseRequest(pCapRequest);

  const std::chrono::milliseconds waitTime(60000);
  const MINT32 desiredCompletedCount = 1;
  MUINT32 actualCompletedCount =
      pCallback->waitForDesiredCount(desiredCompletedCount, waitTime);

  ASSERT_EQ(desiredCompletedCount, actualCompletedCount)
      << "actual/desired completed count: " << actualCompletedCount << "/"
      << desiredCompletedCount;

  SUCCEED();
}

TEST_F(CaptureFeaturePipeTest, SingleNRCapture) {
  SCOPED_TRACER();

  // const char* name = "MSNRCapture";
  configCaptureFeatureRequest(FID_NR);
  auto& pCapRequest = vCapRequests[0];

  // add MSNR required meta
  {
    IMetadata* inHalMeta_main =
        pCapRequest->getMetadata(MID_MAN_IN_HAL)->native();
    MINT64 featureCombination = 0 | NSPipelinePlugin::MTK_FEATURE_NR;
    trySetMetadata<MINT64>(inHalMeta_main, MTK_FEATURE_CAPTURE,
                           featureCombination);

    IMetadata* inAppMeta_main =
        pCapRequest->getMetadata(MID_MAN_IN_APP)->native();
    trySetMetadata<MINT32>(inAppMeta_main, MTK_CONFIGURE_SETTING_PROPRIETARY,
                           1);
  }

  pCaptureFeaturePipe->enque(pCapRequest);
  pCaptureFeaturePipe->releaseRequest(pCapRequest);

  const std::chrono::milliseconds waitTime(10000);
  const MINT32 desiredCompletedCount = 1;

  MUINT32 actualCompletedCount =
      pCallback->waitForDesiredCount(desiredCompletedCount, waitTime);

  ASSERT_EQ(desiredCompletedCount, actualCompletedCount)
      << "actual/desired completed count: " << actualCompletedCount << "/"
      << desiredCompletedCount;

  SUCCEED();
}

TEST_F(CaptureFeaturePipeTest, RGBWCapture) {
  SCOPED_TRACER();

  // const char* name = "MSNRCapture";
  bool isRgbwIn = true;
  int frameCount = 1;
  configCaptureFeatureRequest(FID_NR, frameCount, isRgbwIn);
  auto& pCapRequest = vCapRequests[0];

  // add MSNR required meta
  {
    IMetadata* inHalMeta_main =
        pCapRequest->getMetadata(MID_MAN_IN_HAL)->native();
    MINT64 featureCombination = 0 | NSPipelinePlugin::MTK_FEATURE_NR;
    trySetMetadata<MINT64>(inHalMeta_main, MTK_FEATURE_CAPTURE,
                           featureCombination);

    IMetadata* inAppMeta_main =
        pCapRequest->getMetadata(MID_MAN_IN_APP)->native();
    trySetMetadata<MINT32>(inAppMeta_main, MTK_CONFIGURE_SETTING_PROPRIETARY,
                           1);
  }

  pCaptureFeaturePipe->enque(pCapRequest);
  pCaptureFeaturePipe->releaseRequest(pCapRequest);

  const std::chrono::milliseconds waitTime(10000);
  const MINT32 desiredCompletedCount = 1;

  MUINT32 actualCompletedCount =
      pCallback->waitForDesiredCount(desiredCompletedCount, waitTime);

  ASSERT_EQ(desiredCompletedCount, actualCompletedCount)
      << "actual/desired completed count: " << actualCompletedCount << "/"
      << desiredCompletedCount;

  SUCCEED();
}

// TEST_F(CaptureFeaturePipeTest, MFNRCapture)
// {
//     SCOPED_TRACER();

//     //const char* name = "MFNRCapture";
//     int frameCount = 6;
//     configCaptureFeatureRequest(FID_MFNR, frameCount);

//     auto MFPPlugin = MultiFramePlugin::getInstance(0);

//     FeatureID_T featId = NULL_FEATURE;
//     auto& pProviders = MFPPlugin->getProviders();
//     MultiFramePlugin::IProvider::Ptr MFNRProvider = nullptr;

//     for (auto& pProvider : pProviders) {
//         const MultiFramePlugin::Property& rProperty = pProvider->property();

//         if (rProperty.mFeatures & MTK_FEATURE_MFNR) {
//             MFNRProvider = pProvider;
//             break;
//         }
//     }

//     if(MFNRProvider == nullptr) {
//         UT_LOGD("cannot find MFNR provider");
//     }

//     for(int i=0; i<frameCount; i++) {
//         auto& pCapRequest = vCapRequests[i];
//         auto pSelection = MFPPlugin->createSelection();
//         MultiFramePlugin::Selection& selection = *pSelection;
//         selection.mIspHidlStage == ISP_HIDL_STAGE_DISABLED;
//         selection.mRequestIndex = i;

//         selection.mState.mRealIso = 500;
//         selection.mState.mExposureTime = 20000;
//         selection.mState.mSensorSize = fsRawSize;

//         IMetadata* inAppMeta_main =
//         pCapRequest->getMetadata(MID_MAN_IN_APP)->native();
//         trySetMetadata<MINT32>(inAppMeta_main, MTK_MFNR_FEATURE_MFB_MODE,
//         MTK_MFNR_FEATURE_MFB_AUTO); std::shared_ptr<IMetadata> pInMetaApp =
//         std::make_shared<IMetadata>(*inAppMeta_main);
//         selection.mIMetadataApp.setControl(pInMetaApp);
//         IMetadata* inHalMeta_main =
//         pCapRequest->getMetadata(MID_MAN_IN_HAL)->native();
//         std::shared_ptr<IMetadata> pInMetaHal =
//         std::make_shared<IMetadata>(*inHalMeta_main);

//         MINT64 featureCombination = 0 | MTK_FEATURE_MFNR;
//         trySetMetadata<MINT64>(inHalMeta_main, MTK_FEATURE_CAPTURE,
//         featureCombination);

//         selection.mIMetadataHal.setControl(pInMetaHal);
//         MFPPlugin->getInterface()->offer(selection);

//         MFNRProvider->negotiate(selection);
//         selection.mRequestCount = frameCount;

//         MetadataPtr pOutMetaApp_Additional =
//         selection.mIMetadataApp.getAddtional(); MetadataPtr
//         pOutMetaHal_Additional = selection.mIMetadataHal.getAddtional();

//         if (pOutMetaApp_Additional.get() != nullptr) {
//             *inAppMeta_main += *pOutMetaApp_Additional;
//         }
//         if (pOutMetaHal_Additional.get() != nullptr) {
//             *inHalMeta_main += *pOutMetaHal_Additional;
//         }

//         pSelection->mTokenPtr = MultiFramePlugin::Selection::createToken(0,
//         0, i, 0, false); MFPPlugin->pushSelection(MFNRProvider, pSelection);
//     }

//     for(int i=0; i<frameCount; i++) {
//         auto& pCapRequest = vCapRequests[i];
//         pCaptureFeaturePipe->enque(pCapRequest);
//         pCaptureFeaturePipe->releaseRequest(pCapRequest);
//     }
//     const std::chrono::milliseconds waitTime(10000);
//     const MINT32 desiredCompletedCount = frameCount;

//     MUINT32 actualCompletedCount =
//     pCallback->waitForDesiredCount(desiredCompletedCount, waitTime);

//     ASSERT_EQ(desiredCompletedCount, actualCompletedCount)
//     << "actual/desired completed count: "
//     << actualCompletedCount << "/"
//     << desiredCompletedCount;

//     SUCCEED();
// }

}  // namespace UnitTest
}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
