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
 * MediaTek Inc. (C) 2017. All rights reserved.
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

#include <algorithm>
#include <iostream>
#include <memory>
#include <set>
#include <string>

#include "gtest/gtest.h"

#include "../P2_StreamingProcessor.h"
#include "TestP2_Common.h"

#include "DebugControl.h"
#define PIPE_TRACE TRACE_STREAMING_PROCESSOR
#define PIPE_CLASS_TAG "Suite_StreamingProcessor"
#include "PipeLog.h"

namespace P2 {

std::atomic<MUINT32> resultCount = 0;
//********************************************
// Test Utils
//********************************************
using NSCam::Feature::P2Util::MCNR_Down2;
using NSCam::Feature::P2Util::MCNR_Down4;
using NSCam::Feature::P2Util::MCNR_Down42;
using NSCam::Feature::P2Util::MCNR_None;
using NSCam::Feature::P2Util::MCNRDsMode;

using NSCam::Feature::P2Util::Queue_None;
using NSCam::Feature::P2Util::Queue_P1Out;
using NSCam::Feature::P2Util::Queue_PTPIOut;
using NSCam::Feature::P2Util::Queue_P2Out;
using NSCam::Feature::P2Util::QueueMode;

//********************************************
// Imitating P2_Node::toMCNRDsMode
//********************************************
MCNRDsMode toMCNRDsMode(NSCam::v3::P2Common::MCNRDsMode mode) {
  switch (mode) {
    case NSCam::v3::P2Common::MCNR_None:    return MCNR_None;
    case NSCam::v3::P2Common::MCNR_Down2:   return MCNR_Down2;
    case NSCam::v3::P2Common::MCNR_Down4:   return MCNR_Down4;
    case NSCam::v3::P2Common::MCNR_Down42:  return MCNR_Down42;
  }
}

//********************************************
// Imitating P2_Node::toMCNRProp
//********************************************
P2UsageHint::MCNRProp toMCNRProp(
    const NSCam::v3::P2Common::UsageHint::MCNRProp& prop) {
  P2UsageHint::MCNRProp out;
  out.mInLine = prop.mInLine;
  return out;
}

//********************************************
// Imitating P2_Node::toQueueMode
//********************************************
QueueMode toQueueMode(const NSCam::v3::P2Common::QueueMode mode) {
  switch (mode) {
    case NSCam::v3::P2Common::Queue_None:   return Queue_None;
    case NSCam::v3::P2Common::Queue_P1Out:  return Queue_P1Out;
    case NSCam::v3::P2Common::Queue_PTPIOut:  return Queue_PTPIOut;
    case NSCam::v3::P2Common::Queue_P2Out:  return Queue_P2Out;
  }
}

//********************************************
// Imitating P2_Node::getUnion
//********************************************
MSize getUnion(const MSize& src1, const MSize& src2) {
  return MSize(std::max<MUINT32>(src1.w, src2.w),
               std::max<MUINT32>(src1.h, src2.h));
}

//********************************************
// Imitating P2_Node::toP2UsageHint
//********************************************
P2UsageHint toP2UsageHint(
    const std::shared_ptr<P2InfoObj>& p2Info,
    const NSCam::v3::P2Common::UsageHint& hint) {
  P2UsageHint usage;

  usage.mOutSizeVector = hint.mOutSizeVector;
  usage.mAppSessionMeta = hint.mAppSessionMeta;
  usage.mDsdnHint = hint.mDsdnHint;
  usage.mTPICustomConfig = hint.mTPICustomConfig;
  usage.mMCNRProp = toMCNRProp(hint.mMCNRProp);

  for (auto& it : hint.mMCNRCfgMap) {
    auto& mcnrConfig = usage.mMCNRCfgMap[it.first];
    mcnrConfig.mDsMode = toMCNRDsMode(it.second.mDsMode);
    mcnrConfig.mLayer = it.second.mLayer;
    mcnrConfig.mExtDsMode = toMCNRDsMode(it.second.mExtDsMode);
    mcnrConfig.mExtLayer = it.second.mExtLayer;
  }

  for (auto& it : hint.mGroupInMap) {
    auto& gIn = usage.mGroupInSizeMap[it.first];
    gIn.mP1F0 = it.second.mF0.mP1Size;
    gIn.mP2F0 = it.second.mF0.mP2Size;
    gIn.mP1F1 = it.second.mF1.mP1Size;
    gIn.mP2F1 = it.second.mF1.mP2Size;
    gIn.mP1ME0 = it.second.mME0.mP1Size;
    gIn.mP2ME0 = it.second.mME0.mP2Size;
    gIn.mP1ExtF0 = it.second.mExtF0.mP1Size;
    gIn.mP2ExtF0 = it.second.mExtF0.mP2Size;
    gIn.mP1ExtF1 = it.second.mExtF1.mP1Size;
    gIn.mP2ExtF1 = it.second.mExtF1.mP2Size;
    gIn.mP1ExtME0 = it.second.mExtME0.mP1Size;
    gIn.mP2ExtME0 = it.second.mExtME0.mP2Size;

    usage.mStreamingSize = getUnion(usage.mStreamingSize, gIn.mP1F0);
    usage.mExtStreamingSize = getUnion(usage.mExtStreamingSize, gIn.mP1ExtF0);
  }

  if (p2Info->mConfigInfo.mP2Type != P2_BATCH_SMVR &&
      p2Info->mConfigInfo.mP2Type != P2_HS_VIDEO) {
    usage.mEisInfo = NSCam::EIS::EisInfo(hint.mPackedEisInfo);
    usage.m3DNRMode = hint.m3DNRMode;
    usage.mAISSMode = NSP2Util::property_get_int32("vendor.debug.p2.aissMode",
                                                   hint.mAISSMode);
    usage.mProvideStt = NSP2Util::property_get_int32(
             "vendor.debug.p2.provideStt", hint.mProvideStt);
    usage.mDualMode =
        hint.mDualFeatureMode ? hint.mDualFeatureMode : hint.mDualMode;
    usage.mDualMode = NSP2Util::property_get_int32("vendor.debug.p2.dualMode",
                                                   usage.mDualMode);
    usage.mSecType = hint.mSecType;
    usage.mFSCMode = hint.mFSCMode;
    usage.mUseTSQ = hint.mUseTSQ;
    usage.mTP = hint.mTP;
    usage.mFSCMaxMarginRatio = hint.mFSCMaxMarginRatio;
    usage.mTPMarginRatio = hint.mTPMarginRatio;
    usage.mTotalMarginRatio = hint.mTotalMarginRatio;
    usage.mQueueMode = toQueueMode(hint.mQueueMode);
    usage.mSensorModule = hint.mSensorModule;
    usage.mIsHdr10 = hint.mIsHdr10;
    usage.mHdr10Spec = hint.mHdr10Spec;

    usage.mOutCfg.mMaxOutNum = hint.mOutCfg.mMaxOutNum;
    usage.mOutCfg.mHasPhysical = hint.mOutCfg.mHasPhysical;
    usage.mOutCfg.mHasLarge = hint.mOutCfg.mHasLarge;
    usage.mOutCfg.mFDSize = hint.mOutCfg.mFDSize;
    usage.mOutCfg.mVideoSize = hint.mOutCfg.mVideoSize;
    usage.mOutCfg.mDisplaySize = hint.mOutCfg.mDisplaySize;

    usage.mInCfg.mReqFps = hint.mInCfg.mReqFps;
    usage.mInCfg.mP1Batch = hint.mInCfg.mP1Batch;
  }

  usage.mHasVideo = hint.mHasVideo;

  return usage;
}

//********************************************
// Imitating P2_Node::toP2Type
//********************************************
P2Type toP2Type(
    NSCam::v3::pipeline::P2StreamingNode::ePass2Type /*pass2type*/,
    const NSCam::v3::P2Common::UsageHint& hint) {
  P2Type type = P2_UNKNOWN;

  switch (hint.mAppMode) {
    case NSCam::v3::P2Common::APP_MODE_VIDEO:
      type = P2_VIDEO;
      break;
    case NSCam::v3::P2Common::APP_MODE_HIGH_SPEED_VIDEO:
      type = P2_HS_VIDEO;
      break;
    case NSCam::v3::P2Common::APP_MODE_BATCH_SMVR:
      type = P2_BATCH_SMVR;
      break;
    default:
      type = P2_PHOTO;
      break;
  }
  return type;
}

//********************************************
// Imitating P2_Node::parseInitParam
//********************************************
void parseInitParam(ILog& log,
                    Config& conf,
                    std::shared_ptr<P2InfoObj>& p2Info,
                    const IPipelineNode::InitParams initParam) {
  p2Info->mConfigInfo.mMainSensorID = conf.main1Idx;
  p2Info->mConfigInfo.mLog = log;
  p2Info->mLog = log;
  p2Info->mCameraInfoMap = initParam.cameraInfoMap;

  p2Info->addSensorInfo(log, conf.main1Idx);

  if (conf.isDualCam) {
    ILog sensorLog = makeSensorLogger(log, conf.main2Idx);
    p2Info->addSensorInfo(sensorLog, conf.main2Idx);
  }
}

//********************************************
// Imitating P2_Node::updateConfigInfo
//********************************************
void updateConfigInfo(std::shared_ptr<P2InfoObj>& p2Info,
                      NSCam::v3::P2Common::UsageHint usageHint) {
  // TODO(MTK) : get a real world setg
  p2Info = p2Info->clone();
  p2Info->mConfigInfo.mUsageHint = toP2UsageHint(p2Info, usageHint);
  p2Info->mConfigInfo.mBurstNum = 0;
  p2Info->mConfigInfo.mSupportPQ = 16;
  p2Info->mConfigInfo.mCustomOption = 22;
  p2Info->mConfigInfo.mSupportClearZoom = 2;
  p2Info->mConfigInfo.mSupportDRE = 4;
  p2Info->mConfigInfo.mSupportHFG = 0;
  p2Info->mConfigInfo.mGroupInIDs[0].mF0 = P2::IN_RESIZED;
  p2Info->mConfigInfo.mGroupInIDs[0].mF1 = P2::IN_RESIZED_R2;
  p2Info->mConfigInfo.mGroupInIDs[0].mME0 = P2::IN_ME0;
}

//********************************************
// prepare UsageHint
//********************************************
void setUsageHint(NSCam::v3::P2Common::UsageHint& usageHint) {
  usageHint.mAppMode = NSCam::v3::P2Common::APP_MODE_VIDEO;
  usageHint.mOutSizeVector = { MSize(1920, 1088), MSize(1920, 1080)};

  auto& mcnrConfig = usageHint.mMCNRCfgMap[0];
  mcnrConfig.mDsMode = toMCNRDsMode(NSCam::v3::P2Common::MCNR_Down2);
  mcnrConfig.mLayer = 7;
  mcnrConfig.mExtDsMode = toMCNRDsMode(NSCam::v3::P2Common::MCNR_None);
  mcnrConfig.mExtLayer = 1;

  auto& gIn = usageHint.mGroupInMap[0];
  gIn.mF0.mP1Size = MSize(1936, 1088);
  gIn.mF0.mP2Size = MSize(1936, 1088);
  gIn.mF1.mP1Size = MSize(968, 544);
  gIn.mF1.mP2Size = MSize(0, 0);
  gIn.mME0.mP1Size = MSize(576, 336);
  gIn.mME0.mP2Size = MSize(0, 0);
  gIn.mExtF0.mP1Size = MSize(0, 0);
  gIn.mExtF0.mP2Size = MSize(0, 0);
  gIn.mExtF1.mP1Size = MSize(0, 0);
  gIn.mExtF1.mP2Size = MSize(0, 0);
  gIn.mExtME0.mP1Size = MSize(0, 0);
  gIn.mExtME0.mP2Size = MSize(0, 0);
  usageHint.mOutCfg.mVideoSize = MSize(1920, 1080);
  usageHint.mOutCfg.mDisplaySize = MSize(1920, 1088);
  usageHint.mOutCfg.mMaxOutNum = 4;
  usageHint.mHasVideo = 1;
}

MUINT32 waitForDesiredCount(
    MUINT32 desiredCount,
    std::chrono::milliseconds timeout) {
  const auto startWaitTime = std::chrono::system_clock::now();
  std::chrono::milliseconds waitedTime(0);
  MUINT32 currentCount(0);
  while (true) {
    waitedTime = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now() - startWaitTime);
    currentCount = resultCount;
    if (desiredCount == currentCount) {
      MY_LOGD(
          "wait for desired count completed, count: %d (%d), waitedTime: %lld "
          "(%lld) ms.",
          currentCount, desiredCount, waitedTime.count(), timeout.count());
      break;
    } else if (waitedTime.count() < timeout.count()) {
      MY_LOGD(
          "wait for desired count, count: %d (%d), waitedTime: %lld (%lld) ms.",
          currentCount, desiredCount, waitedTime.count(), timeout.count());
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    } else {  // wait timeout
      MY_LOGD(
          "wait for desired count timeout, count: %d (%d), waitedTime: %lld "
          "(%lld) ms.",
          currentCount, desiredCount, waitedTime.count(), timeout.count());
      break;
    }
  }
  return currentCount;
}
//********************************************
// Test Cases
//********************************************
TEST(StreamingProcessor, Basic) {
  MY_UTLOG("+");
  Config config;

  // - construct
  MY_UTLOG("[construct]");
  MUINT32 logLevel =
      NSCam::Utils::Properties::property_get_int32(KEY_P2_LOG, VAL_P2_LOG);
  ILog log = NSCam::Feature::makeLogger("P2_Node_test", "P2_Node_test",
                                        logLevel);

  std::shared_ptr<P2InfoObj> p2Info = std::make_shared<P2InfoObj>(log);
  // TODO(MTK) : Removing P2FetureNode has to modify the test code
  const NSCam::v3::pipeline::P2StreamingNode::ePass2Type pass2Type =
      NSCam::v3::pipeline::P2StreamingNode::ePass2Type::PASS2_STREAM;
  NSCam::v3::P2Common::UsageHint usageHint;
  setUsageHint(usageHint);
  p2Info->mConfigInfo.mP2Type = toP2Type(pass2Type, usageHint);
  p2Info->mConfigInfo.mUsageHint = toP2UsageHint(p2Info, usageHint);
  p2Info->mConfigInfo.mLogLevel = logLevel;

  StreamingProcessor mDispatcher;
  ILog sensorLog = NSCam::Feature::makeSensorLogger(log, config.main1Idx);
  // - init
  {
    MY_UTLOG("[init]");
    MBOOL needThread = MFALSE;
    EXPECT_TRUE(mDispatcher.setNeedThread(needThread) == needThread)
        << "setNeedThread failed" << std::endl;
    IPipelineNode::InitParams initParam;
    parseInitParam(sensorLog, config, p2Info, initParam);
    EXPECT_TRUE(mDispatcher.init(P2InitParam(
        P2Info(p2Info, sensorLog, p2Info->mConfigInfo.mMainSensorID))))
        << "init failed" << std::endl;
  }

  // - config
  {
    MY_UTLOG("[config]");
    updateConfigInfo(p2Info, usageHint);
    EXPECT_TRUE(mDispatcher.config(P2ConfigParam(
        P2Info(p2Info, p2Info->mLog, p2Info->mConfigInfo.mMainSensorID))))
        << "config failed" << std::endl;
  }

  // request interval 30ms
  const std::chrono::milliseconds requsetInteval(30);
  // request count
  MUINT32 requestCount = 30;
  // - queue
  std::shared_ptr<P2FrameRequestCreater> pP2FrameRequestCreater =
      std::make_shared<P2FrameRequestCreater>();
  {
    for (MUINT32 i = 0; i < requestCount; i++) {
      std::shared_ptr<P2FrameRequest> pRequest =
          pP2FrameRequestCreater->createRequest(sensorLog, p2Info);
      mDispatcher.enque(pRequest);
      printf("enque %d, wait for %lld ms for next request.\n", i,
           requsetInteval.count());
      std::this_thread::sleep_for(requsetInteval);
    }
  }
  MUINT32 actualRequestCount = 5 * requestCount -1;  // ME0 will queue in MEMgr
  const std::chrono::milliseconds waitForCompleteTimeOut(
      std::chrono::seconds(10));
  MUINT32 requestCompleteCount = waitForDesiredCount(actualRequestCount,
                                                     waitForCompleteTimeOut);
  printf("wait complete done\n");

  EXPECT_TRUE(actualRequestCount == requestCompleteCount)
      << "test count: " << actualRequestCount << std::endl
      << "complete count: " << requestCompleteCount;
  // - wait for callback
  {
    MY_UTLOG("[wait]");
    std::chrono::microseconds maxWaitTimeUS(std::chrono::milliseconds(500));
    usleep(maxWaitTimeUS.count());
  }

  // - flush
  {
    MY_UTLOG("[flush]");
    mDispatcher.flush();
  }

  // - uninit
  {
    MY_UTLOG("[uninit]");
    mDispatcher.uninit();
  }

  MY_UTLOG("-");
}

}  // namespace P2
