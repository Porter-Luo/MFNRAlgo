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

#include <gtest/gtest.h>

#include <list>
#include <memory>
#include <map>
#include <cstdlib>
#include <unordered_map>
#include <vector>

#include "DebugControl.h"
#define PIPE_TRACE TRACE_MDPWrapper
#define PIPE_CLASS_TAG "Suite_MDPWrapper_Test"
#include "featurePipe/core/include/PipeLog.h"

#include "mtkcam-core/feature/featurePipe/IStreamingFeaturePipe.h"
#include "mtkcam-core/feature/utils/p2/P2Util.h"
#include "mtkcam-core/feature/utils/log/ILogger.h"
#include "featurePipe/core/include/ImageBufferPool.h"
#include "mtkcam-interfaces/feature/utils/DebugTimer.h"

#include "TestSFP_Common.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);


namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

static MBOOL fpipeCB(FeaturePipeParam::MSG_TYPE msg,
                     const FeaturePipeParam::MSG_INFO& info,
                     FeaturePipeParam& param) {
  std::shared_ptr<SFPCBHandlerBase> cb =
      param.getVar<std::shared_ptr<SFPCBHandlerBase>>(SFP_VAR::TESTCB, NULL);
  EXPECT_NE(cb.get(), (SFPCBHandlerBase*)NULL);
  if (cb != NULL)
    cb->onEvent(msg, param);

  return MTRUE;
}

struct SFPTestParam {
  MUINT32 sensorNum = 1;
  std::map<GroupID, std::list<MUINT32>> genOut;
  std::map<GroupID, TestMainIn> genIn;

  MUINT32 requestTestCount = 1;
  MUINT32 reqIntervalMs = 30;
  MUINT32 timeoutSecond = 10;
  MBOOL dumpOut = MFALSE;
};

MVOID prepareCaptureModeHint(IStreamingFeaturePipe::UsageHint& hint) {
  hint.mOutCfg.mMaxOutNum = 2;
  hint.mAllSensorIDs = {0};

  auto& mcnrConfig = hint.mMCNRCfgMap[0];
  mcnrConfig.mDsMode = MCNR::DSMode::D4;
  mcnrConfig.mLayer = 3;
  mcnrConfig.mUseHWMM = true;  // Use HWMM by default
  mcnrConfig.mUsePFT = true;
  mcnrConfig.mExtDsMode = MCNR::DSMode::OFF;
  mcnrConfig.mExtLayer = 1;
  mcnrConfig.mExtUseHWMM = true;  // Use HWMM by default
  mcnrConfig.mExtUsePFT = true;

  auto& gIn = hint.mGroupInMap[0];
  gIn.mP1F0 = MSize(1920, 1440);
  gIn.mP2F0 = MSize(1920, 1440);
  gIn.mP1F1 = MSize(480, 360);
  gIn.mP2F1 = MSize(0, 0);
  gIn.mP1ME0 = MSize(480, 352);
  gIn.mP2ME0 = MSize(0, 0);
  gIn.mP1ExtF0 = MSize(0, 0);
  gIn.mP2ExtF0 = MSize(0, 0);
  gIn.mP1ExtF1 = MSize(0, 0);
  gIn.mP2ExtF1 = MSize(0, 0);
  gIn.mP1ExtME0 = MSize(0, 0);
  gIn.mP2ExtME0 = MSize(0, 0);
}

MVOID prepareVideoModeHint(IStreamingFeaturePipe::UsageHint& hint) {
  hint.mOutCfg.mMaxOutNum = 4;
  hint.mAllSensorIDs = {0};

  auto& mcnrConfig = hint.mMCNRCfgMap[0];
  mcnrConfig.mDsMode = MCNR::DSMode::D4;
  mcnrConfig.mLayer = 3;
  mcnrConfig.mUseHWMM = true;  // Use HWMM by default
  mcnrConfig.mUsePFT = true;
  mcnrConfig.mExtDsMode = MCNR::DSMode::OFF;
  mcnrConfig.mExtLayer = 1;
  mcnrConfig.mExtUseHWMM = true;  // Use HWMM by default
  mcnrConfig.mExtUsePFT = true;

  auto& gIn = hint.mGroupInMap[0];
  gIn.mP1F0 = MSize(1920, 1248);
  gIn.mP2F0 = MSize(1920, 1248);
  gIn.mP1F1 = MSize(480, 312);
  gIn.mP2F1 = MSize(0, 0);
  gIn.mP1ME0 = MSize(480, 304);
  gIn.mP2ME0 = MSize(0, 0);
  gIn.mP1ExtF0 = MSize(0, 0);
  gIn.mP2ExtF0 = MSize(0, 0);
  gIn.mP1ExtF1 = MSize(0, 0);
  gIn.mP2ExtF1 = MSize(0, 0);
  gIn.mP1ExtME0 = MSize(0, 0);
  gIn.mP2ExtME0 = MSize(0, 0);
}

MVOID runTest(IStreamingFeaturePipe::UsageHint& hint,
              SFPTestParam& testParam,
              std::shared_ptr<SFPRequestCreater> creater) {
  Utils::DebugTimer timer;
  timer.start();
  IStreamingFeaturePipe* pPipe = NULL;
  pPipe = IStreamingFeaturePipe::createInstance(0, hint);
  pPipe->init();
  timer.stop();
  printf("SFP init done = %d us\n", timer.getElapsedU());

  bool isSecure = hint.mSecType == SecType::mem_protected ? true : false;
  const std::shared_ptr<SFPCBHandlerBase> cbHandler =
      std::make_shared<StressTestEventCBHandler>(creater->getMaxPlaneSize(),
                                                 isSecure);
  cbHandler->mDumpBuffer = testParam.dumpOut;
  cbHandler->mSensorIds = hint.mAllSensorIDs;

  // parameterw for test
  const std::chrono::milliseconds requsetInteval(testParam.reqIntervalMs);
  const std::chrono::milliseconds waitForCompleteTimeOut(
      std::chrono::seconds(testParam.timeoutSecond));

  for (MUINT32 i = 0; i < testParam.requestTestCount; i++) {
    std::shared_ptr<FeaturePipeParam> param =
                                  std::make_shared<FeaturePipeParam>(fpipeCB);
    param->setVar<std::shared_ptr<SFPCBHandlerBase>>(SFP_VAR::TESTCB,
                                                     cbHandler);
    creater->createRequest(param, testParam.sensorNum,
                           testParam.genOut, testParam.genIn);

    pPipe->enque(param);
    printf("enque %d, wait for %lld ms for next request.\n", i,
           requsetInteval.count());
    std::this_thread::sleep_for(requsetInteval);
  }

  MUINT32 actualRequestCount = creater->reqNo;
  printf("total request (%d->%d) enque done\n", testParam.requestTestCount,
         actualRequestCount);

  MUINT32 requestCompleteCount = cbHandler->waitForDesiredCount(
      actualRequestCount, waitForCompleteTimeOut);
  printf("wait complete done\n");

  EXPECT_TRUE(actualRequestCount == requestCompleteCount)
      << "test count: " << actualRequestCount << std::endl
      << "complete count: " << requestCompleteCount;

  pPipe->flush();
  pPipe->uninit(PIPE_CLASS_TAG);
  pPipe->destroyInstance();
  printf("SFP uninit done\n");
}

//********************************************
// capture mode preview
//********************************************
TEST(SFPEnque, Capture_Preview) {
  SFPTestParam testParam;
  IStreamingFeaturePipe::UsageHint hint;
  std::map<MUINT32, OutTable> outBufInfo = {
    // type           size             fmt         trans
    // crop_size
    {TEST_DISP_R, {MSize(1920, 1080), eImgFmt_NV21,   0,
      MRectF(MPointF(0.0, 180.0), MSizeF(1920.0, 1080.0))}},  // display
  };

  std::map<MUINT32, InTable> inBufInfo = {
    // type               size                    fmt              align
    {TEST_IN_RESIZED,    {MSize(1920, 1440), eImgFmt_NV21,         MTRUE}},
    {TEST_IN_RESIZED_R2, {MSize(480, 360),   eImgFmt_MTK_YUV_P012, MTRUE}},
    {TEST_IN_ME0,        {MSize(480, 352),   eImgFmt_Y8,           MFALSE}},
  };
  std::shared_ptr<SFPDataMock> mock =
    std::make_shared<SFPDataMock>(inBufInfo, outBufInfo,
                                  SFPTestDataType::CAPTURE_MODE);
  std::shared_ptr<SFPRequestCreater> creater =
      std::make_shared<SFPRequestCreater>(mock);

  hint.mStreamingSize = mock->getImgBuf(TEST_IN_RESIZED)->getImgSize();
  hint.mOutCfg.mDisplaySize = mock->getImgBuf(TEST_DISP_R)->getImgSize();
  hint.mMode = IStreamingFeaturePipe::USAGE_P2A_FEATURE;
  hint.mAISSMode = 1;
  hint.mOutSizeVector = { MSize(1920, 1080), MSize(176, 144) };
  prepareCaptureModeHint(hint);

  testParam.sensorNum = hint.mAllSensorIDs.size();
  testParam.genOut[GroupID_A].push_back(TEST_DISP_R);
  testParam.genIn[GroupID_A].mSensorID = 0;
  testParam.genIn[GroupID_A].mF0 = TEST_IN_RESIZED;
  testParam.genIn[GroupID_A].mF1 = TEST_IN_RESIZED_R2;
  testParam.genIn[GroupID_A].mME0 = TEST_IN_ME0;
  testParam.requestTestCount = 30;
  testParam.reqIntervalMs = 30;
  testParam.timeoutSecond = 10;  // 10s

  runTest(hint, testParam, creater);
}

//********************************************
// video mode preview (FHD NIL)
//********************************************
TEST(SFPEnque, Video_Preview) {
  SFPTestParam testParam;
  IStreamingFeaturePipe::UsageHint hint;
  std::map<MUINT32, OutTable> outBufInfo = {
    // type           size             fmt         trans
    // crop_size
    {TEST_DISP_R, {MSize(1920, 1080), eImgFmt_NV21,   0,
      MRectF(MPointF(0.0, 84.0), MSizeF(1920.0, 1080.0))}},  // display
  };

  std::map<MUINT32, InTable> inBufInfo = {
    // type               size                    fmt              align
    {TEST_IN_RESIZED,    {MSize(1920, 1248), eImgFmt_NV21,         MTRUE}},
    {TEST_IN_RESIZED_R2, {MSize(480, 312),   eImgFmt_MTK_YUV_P012, MTRUE}},
    {TEST_IN_ME0,        {MSize(480, 304),   eImgFmt_Y8,           MFALSE}},
  };
  std::shared_ptr<SFPDataMock> mock =
    std::make_shared<SFPDataMock>(inBufInfo, outBufInfo,
                                  SFPTestDataType::VIDEO_MODE);
  std::shared_ptr<SFPRequestCreater> creater =
      std::make_shared<SFPRequestCreater>(mock);

  hint.mStreamingSize = mock->getImgBuf(TEST_IN_RESIZED)->getImgSize();
  hint.mOutCfg.mDisplaySize = mock->getImgBuf(TEST_DISP_R)->getImgSize();
  hint.mMode = IStreamingFeaturePipe::USAGE_P2A_FEATURE;
  hint.mAISSMode = 1;
  hint.mOutSizeVector = { MSize(1920, 1080), MSize(1920, 1080) };
  prepareVideoModeHint(hint);

  testParam.sensorNum = hint.mAllSensorIDs.size();
  testParam.genOut[GroupID_A].push_back(TEST_DISP_R);
  testParam.genIn[GroupID_A].mSensorID = 0;
  testParam.genIn[GroupID_A].mF0 = TEST_IN_RESIZED;
  testParam.genIn[GroupID_A].mF1 = TEST_IN_RESIZED_R2;
  testParam.genIn[GroupID_A].mME0 = TEST_IN_ME0;
  testParam.requestTestCount = 30;
  testParam.reqIntervalMs = 30;
  testParam.timeoutSecond = 10;  // 10s

  runTest(hint, testParam, creater);
}

// ********************************************
//  video mode record (FHD NIL)
// ********************************************
TEST(SFPEnque, Video_Record) {
  SFPTestParam testParam;
  IStreamingFeaturePipe::UsageHint hint;
  std::map<MUINT32, OutTable> outBufInfo = {
    // type           size              fmt        trans
    // crop_size
    {TEST_DISP_R, {MSize(1920, 1080), eImgFmt_NV21,   0,
      MRectF(MPointF(0.0, 84.0), MSizeF(1920.0, 1080.0))}},  // display
    {TEST_REC,    {MSize(1920, 1080), eImgFmt_NV12,   0,
      MRectF(MPointF(0.0, 84.0), MSizeF(1920.0, 1080.0))}},  // record
  };

  std::map<MUINT32, InTable> inBufInfo = {
    // type               size                    fmt              align
    {TEST_IN_RESIZED,    {MSize(1920, 1248), eImgFmt_NV21,         MTRUE}},
    {TEST_IN_RESIZED_R2, {MSize(480, 312),   eImgFmt_MTK_YUV_P012, MTRUE}},
    {TEST_IN_ME0,        {MSize(480, 304),   eImgFmt_Y8,           MFALSE}},
  };
  std::shared_ptr<SFPDataMock> mock =
    std::make_shared<SFPDataMock>(inBufInfo, outBufInfo,
                                  SFPTestDataType::VIDEO_MODE);
  std::shared_ptr<SFPRequestCreater> creater =
      std::make_shared<SFPRequestCreater>(mock);

  hint.mStreamingSize = mock->getImgBuf(TEST_IN_RESIZED)->getImgSize();
  hint.mOutCfg.mVideoSize = mock->getImgBuf(TEST_REC)->getImgSize();
  hint.mOutCfg.mDisplaySize = mock->getImgBuf(TEST_DISP_R)->getImgSize();
  hint.mOutSizeVector = { MSize(1920, 1080), MSize(1920, 1080)};
  prepareVideoModeHint(hint);

  testParam.sensorNum = hint.mAllSensorIDs.size();
  testParam.genOut[GroupID_A].push_back(TEST_DISP_R);
  testParam.genOut[GroupID_A].push_back(TEST_REC);
  testParam.genIn[GroupID_A].mSensorID = 0;
  testParam.genIn[GroupID_A].mF0 = TEST_IN_RESIZED;
  testParam.genIn[GroupID_A].mF1 = TEST_IN_RESIZED_R2;
  testParam.genIn[GroupID_A].mME0 = TEST_IN_ME0;
  testParam.requestTestCount = 30;
  testParam.reqIntervalMs = 30;
  testParam.timeoutSecond = 10;  // 10s

  runTest(hint, testParam, creater);
}

//********************************************
// secure flow video mode preview
//********************************************
TEST(Secure_SFPEnque, Video_Preview) {
  SFPTestParam testParam;
  IStreamingFeaturePipe::UsageHint hint;
  std::map<MUINT32, OutTable> outBufInfo = {
    // type           size             fmt         trans
    // crop_size
    {TEST_DISP_R, {MSize(1920, 1080), eImgFmt_NV21,   0,
      MRectF(MPointF(0.0, 84.0), MSizeF(1920.0, 1080.0))}},  // display
  };

  std::map<MUINT32, InTable> inBufInfo = {
    // type               size                    fmt              align
    {TEST_IN_RESIZED,    {MSize(1920, 1248), eImgFmt_NV21,         MTRUE}},
    {TEST_IN_RESIZED_R2, {MSize(480, 312),   eImgFmt_MTK_YUV_P012, MTRUE}},
    {TEST_IN_ME0,        {MSize(480, 304),   eImgFmt_Y8,           MFALSE}},
  };
  bool isSecure = true;
  std::shared_ptr<SFPDataMock> mock =
    std::make_shared<SFPDataMock>(inBufInfo, outBufInfo,
                                  SFPTestDataType::VIDEO_MODE, isSecure);
  std::shared_ptr<SFPRequestCreater> creater =
      std::make_shared<SFPRequestCreater>(mock);

  hint.mStreamingSize = mock->getImgBuf(TEST_IN_RESIZED)->getImgSize();
  hint.mOutCfg.mDisplaySize = mock->getImgBuf(TEST_DISP_R)->getImgSize();
  hint.mMode = IStreamingFeaturePipe::USAGE_P2A_FEATURE;
  hint.mAISSMode = 1;
  hint.mSecType = SecType::mem_protected;
  hint.mOutSizeVector = { MSize(1920, 1080), MSize(1920, 1080) };
  prepareVideoModeHint(hint);

  testParam.sensorNum = hint.mAllSensorIDs.size();
  testParam.genOut[GroupID_A].push_back(TEST_DISP_R);
  testParam.genIn[GroupID_A].mSensorID = 0;
  testParam.genIn[GroupID_A].mF0 = TEST_IN_RESIZED;
  testParam.genIn[GroupID_A].mF1 = TEST_IN_RESIZED_R2;
  testParam.genIn[GroupID_A].mME0 = TEST_IN_ME0;
  testParam.requestTestCount = 30;
  testParam.reqIntervalMs = 30;
  testParam.timeoutSecond = 10;  // 10s

  runTest(hint, testParam, creater);
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
