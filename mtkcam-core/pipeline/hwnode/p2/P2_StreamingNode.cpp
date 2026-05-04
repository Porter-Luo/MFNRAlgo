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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include "pipeline/hwnode/p2/P2_StreamingNode.h"

#include <algorithm>
#include <memory>
#include <vector>

#include "P2_DebugControl.h"
#define P2_CLASS_TAG StreamingNode
#define P2_TRACE TRACE_P2_NODE
#include "P2_LogHeader.h"
#include "mtkcam-core/feature/utils/p2/LogReport.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#define MW_INTERFACE_READY 1

#define P2S_OK 0
#define P2S_ERROR -1
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_STR_NODE);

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

std::mutex P2::P2StreamingNodeImp::sMutex;
std::condition_variable P2::P2StreamingNodeImp::sCondition;
MBOOL P2::P2StreamingNodeImp::sRunning[P2S_MAX_SENSOR_SUPPORT] = {MFALSE};

std::shared_ptr<P2StreamingNode> P2StreamingNode::createInstance(
    P2StreamingNode::ePass2Type const type,
    const P2Common::UsageHint& usage) {
  if (type >= PASS2_TYPE_TOTAL) {
    MY_LOGE("not supported p2 type %d", type);
    return NULL;
  }

  return std::make_shared<P2::P2StreamingNodeImp>(type, usage);
}

namespace P2 {

P2StreamingNodeImp::P2StreamingNodeImp(
    const P2StreamingNode::ePass2Type pass2Type,
    const NSCam::v3::P2Common::UsageHint& usageHint)
    : BaseNode(), P2StreamingNode() {
  //    MY_LOG_FUNC_ENTER("StreamingNode");
  MUINT32 logLevel = NSP2Util::property_get_int32(KEY_P2_LOG, VAL_P2_LOG);
  mLog = NSCam::Feature::makeLogger("", "P2S", logLevel);
  mP2Info = std::make_shared<P2InfoObj>(mLog);
  mP2Info->mConfigInfo.mP2Type = toP2Type(pass2Type, usageHint);
  mP2Info->mConfigInfo.mUsageHint = toP2UsageHint(usageHint);
  mP2Info->mConfigInfo.mLogLevel = logLevel;
  MY_LOG_FUNC_EXIT();
}

P2StreamingNodeImp::~P2StreamingNodeImp() {
  //    MY_LOG_S_FUNC_ENTER(mLog);
  if (mStatus != STATUS_IDLE) {
    this->uninit();
  }
  MY_LOG_S_FUNC_EXIT(mLog);
}

NSCam::MERROR P2StreamingNodeImp::init(
    const IPipelineNode::InitParams& initParam) {
  MUINT32 openID = initParam.openId;
  ILog sensorLog = NSCam::Feature::makeSensorLogger(mLog, openID);
  MY_LOG_S_FUNC_ENTER(sensorLog);
  if (openID < P2S_MAX_SENSOR_SUPPORT) {
    P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "StreamingNode::initLock");
    MY_S_LOGI(sensorLog, "init lock +");
    std::unique_lock<std::mutex> _lock(sMutex);
    while (sRunning[openID]) {
      sCondition.wait(_lock);
    }
    sRunning[openID] = MTRUE;
    MY_S_LOGI(sensorLog, "init lock -");
    P2_CAM_TRACE_END(TRACE_DEFAULT);
  } else {
    MY_S_LOGE(sensorLog,
              "sensor ID (%d) >= P2S_MAX_SENSOR(%d), no lock protect", openID,
              P2S_MAX_SENSOR_SUPPORT);
  }
  std::lock_guard<std::mutex> _lock(mMutex);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "StreamingNode::init");
  mDumpPlugin = std::make_shared<P2DumpPlugin>();
  mScanlinePlugin = std::make_shared<P2ScanlinePlugin>();
  mDrawIDPlugin = std::make_shared<P2DrawIDPlugin>();
  mScanDebugEnable = mScanlinePlugin->isEnabled();
  mDrawDebugEnable = mDrawIDPlugin->isEnabled();
  MBOOL ret = MFALSE;
  if (mStatus != STATUS_IDLE) {
    MY_S_LOGW(sensorLog, "cannot init: status[%d] != IDLE", mStatus);
  } else {
    mStreamingProcessor.setNeedThread(MTRUE);
    mStreamingProcessor.setThreadPolicy(SCHED_RR);
    mStreamingProcessor.setThreadPriority(1);
    ret = parseInitParam(sensorLog, initParam) &&
          mStreamingProcessor.init(P2InitParam(
              P2Info(mP2Info, sensorLog, mP2Info->mConfigInfo.mMainSensorID)));
    if (ret) {
      mLog = sensorLog;
      mStatus = STATUS_READY;
    }
  }
  MY_LOG_S_FUNC_EXIT(sensorLog);
  return ret ? P2S_OK : P2S_ERROR;
}

NSCam::MERROR P2StreamingNodeImp::uninit() {
  MY_LOG_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  {
    std::lock_guard<std::mutex> _lock(mMutex);
    P2_CAM_TRACE_NAME(TRACE_DEFAULT, "StreamingNode::uninit");
    if (mStatus != STATUS_READY) {
      MY_S_LOGW(mLog, "cannot uninit: status[%d] != READY", mStatus);
    } else {
      mStreamingProcessor.uninit();
      mDumpPlugin = NULL;
      mScanlinePlugin = NULL;
      mStatus = STATUS_IDLE;
      ret = MTRUE;
    }
  }

  MUINT32 openID = mP2Info->mConfigInfo.mMainSensorID;
  if (ret && openID < P2S_MAX_SENSOR_SUPPORT) {
    P2_CAM_TRACE_BEGIN(TRACE_DEFAULT, "StreamingNode::uninitLock");
    MY_S_LOGI(mLog, "uninit lock +");
    std::lock_guard<std::mutex> _lock(sMutex);
    sRunning[openID] = MFALSE;
    sCondition.notify_all();
    MY_S_LOGI(mLog, "uninit lock -");
    P2_CAM_TRACE_END(TRACE_DEFAULT);
  } else {
    MY_S_LOGE(mLog,
              "sensor ID (%d) >= P2S_MAX_SENSOR(%d) or ret(%d)=false, no reset "
              "init lock",
              openID, P2S_MAX_SENSOR_SUPPORT, ret);
  }
  MY_LOG_S_FUNC_EXIT(mLog);
  return ret ? P2S_OK : P2S_ERROR;
}

NSCam::MERROR P2StreamingNodeImp::config(
    const P2StreamingNode::ConfigParams& configParam) {
  MY_LOG_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> _lock(mMutex);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "StreamingNode::config");
  MBOOL ret = MFALSE;
  if (mStatus != STATUS_READY) {
    MY_S_LOGW(mLog, "cannot config: status[%d] != READY", mStatus);
  } else {
    ret = parseConfigParam(configParam) &&
          mStreamingProcessor.config(P2ConfigParam(P2Info(
              mP2Info, mP2Info->mLog, mP2Info->mConfigInfo.mMainSensorID)));
  }
  MY_LOG_S_FUNC_EXIT(mLog);
  return ret ? P2S_OK : P2S_ERROR;
}

NSCam::MERROR P2StreamingNodeImp::queue(std::shared_ptr<IPipelineFrame> frame) {
  TRACE_S_FUNC_ENTER(mLog);
  if (!mP2Info->mConfigInfo.mUsageHint.mEarlyDispatch) {
    P2_CAM_TRACE_ASYNC_BEGIN(TRACE_DEFAULT, "P2Disp",
      frame->getFrameNo());
  }
  std::lock_guard<std::mutex> _lock(mMutex);
  MBOOL ret = MFALSE;
  if (mStatus != STATUS_READY) {
    MY_S_LOGW(mLog, "cannot queue: status[%d] != READY", mStatus);
  } else if (frame == NULL) {
    MY_S_LOGW(mLog, "cannot queue: pipeline frame = NULL");
  } else {
    std::shared_ptr<MWFrame> frameHolder;

    P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "StreamingNode:queue->newMWFrame");
    MUINT32 frameID = generateFrameID();
    // frameID = frame->getFrameNo();
    ILog frameLog = NSCam::Feature::makeFrameLogger(
        mLog, frame->getFrameNo(), frame->getRequestNo(), frameID);
    frameHolder =
        std::make_shared<MWFrame>(frameLog, mNodeID, mNodeName, frame);
    P2_CAM_TRACE_END(TRACE_ADVANCED);
    if (frameHolder == NULL) {
      MY_S_LOGW(frameLog, "OOM: allocate MWFrame failed");
    } else {
      // MWFrame will handle callback even if enque failed
      ret = MTRUE;
      std::shared_ptr<P2FrameRequest> request;
      if (prepareFrameRequest(frameLog, request, frameHolder)) {
        CAM_ULOG_SUBREQS(NSCam::Utils::ULog::MOD_P2_STR_NODE,
                         NSCam::Utils::ULog::REQ_PIPELINE_FRAME,
                         frame->getFrameNo(),
                         NSCam::Utils::ULog::REQ_P2_STR_REQUEST, frameID);
        CAM_ULOG_ENTER(NSCam::Utils::ULog::MOD_P2_STR_PROC,
                       NSCam::Utils::ULog::REQ_P2_STR_REQUEST, frameID);
        std::vector<std::shared_ptr<P2Request>> p2Requests =
            request->extractP2Requests();
        mStreamingProcessor.enque(p2Requests);
      }
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret ? P2S_OK : P2S_ERROR;
}

NSCam::MERROR P2StreamingNodeImp::kick() {
  return P2S_OK;
}

NSCam::MERROR P2StreamingNodeImp::flush() {
  MY_LOG_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> _lock(mMutex);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "StreamingNode::flush");
  MBOOL ret = MTRUE;
  if (mStatus != STATUS_READY) {
    MY_S_LOGW(mLog, "cannot flush: status[%d] != READY", mStatus);
    ret = MFALSE;
  } else {
    mStreamingProcessor.flush();
  }
  MY_LOG_S_FUNC_EXIT(mLog);
  return ret ? P2S_OK : P2S_ERROR;
}

NSCam::MERROR P2StreamingNodeImp::flush(
    const std::shared_ptr<IPipelineFrame>& frame) {
  MY_LOG_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> _lock(mMutex);
  P2_CAM_TRACE_NAME(TRACE_DEFAULT, "StreamingNode::flush");
  if (frame != NULL) {
    ILog log = NSCam::Feature::makeFrameLogger(mLog, frame->getFrameNo(),
                                               frame->getRequestNo(), 0);
    MWFrame::flushFrame(log, frame, mNodeID);
  }
  MY_LOG_S_FUNC_EXIT(mLog);
  return P2S_OK;
}

MINT32 P2StreamingNodeImp::getOpenId() const {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
  return mP2Info->mConfigInfo.mMainSensorID;
}

P2StreamingNodeImp::NodeId_T P2StreamingNodeImp::getNodeId() const {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
  return mNodeID;
}

char const* P2StreamingNodeImp::getNodeName() const {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
  return mNodeName.c_str();
}

P2Type P2StreamingNodeImp::toP2Type(
    P2StreamingNode::ePass2Type /*pass2type*/,
    const NSCam::v3::P2Common::UsageHint& hint) const {
  TRACE_S_FUNC_ENTER(mLog);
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

  TRACE_S_FUNC_EXIT(mLog);
  return type;
}

MCNRDsMode toMCNRDsMode(NSCam::v3::P2Common::MCNRDsMode mode) {
  switch (mode) {
    case NSCam::v3::P2Common::MCNR_None:    return MCNR_None;
    case NSCam::v3::P2Common::MCNR_Down2:   return MCNR_Down2;
    case NSCam::v3::P2Common::MCNR_Down4:   return MCNR_Down4;
    case NSCam::v3::P2Common::MCNR_Down42:  return MCNR_Down42;
  }
}

P2UsageHint::MCNRProp toMCNRProp(
    const NSCam::v3::P2Common::UsageHint::MCNRProp& prop) {
  P2UsageHint::MCNRProp out;
  out.mInLine = prop.mInLine;
  out.mMarginRatio = prop.mMarginRatio;
  out.mMayLostMode = prop.mMayLostMode;
  int32_t margin = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.mcnr.config.margin", /*prop.mInLine ? 1010 : */1000);
  if (margin > 1000) {
    out.mMarginRatio = static_cast<float>(margin) / 1000.0f;
    MY_LOGI("Force MCNR margin = %f", out.mMarginRatio);
  }
  return out;
}

QueueMode toQueueMode(const NSCam::v3::P2Common::QueueMode mode) {
  switch (mode) {
    case NSCam::v3::P2Common::Queue_None:   return Queue_None;
    case NSCam::v3::P2Common::Queue_P1Out:  return Queue_P1Out;
    case NSCam::v3::P2Common::Queue_PTPIOut:  return Queue_PTPIOut;
    case NSCam::v3::P2Common::Queue_P2Out:  return Queue_P2Out;
  }
}

MSize getUnion(const MSize& src1, const MSize& src2) {
  return MSize(std::max<MUINT32>(src1.w, src2.w),
               std::max<MUINT32>(src1.h, src2.h));
}


P2UsageHint P2StreamingNodeImp::toP2UsageHint(
    const NSCam::v3::P2Common::UsageHint& hint) const {
  TRACE_S_FUNC_ENTER(mLog);
  P2UsageHint usage;

  usage.mOutSizeVector = hint.mOutSizeVector;
  usage.mAppSessionMeta = hint.mAppSessionMeta;
  usage.mHalMetadataMap = hint.mHalMetadataMap;
  usage.mDsdnHint = hint.mDsdnHint;
  usage.mTPICustomConfig = hint.mTPICustomConfig;
  usage.mMCNRProp = toMCNRProp(hint.mMCNRProp);

  for (auto& it : hint.mMCNRCfgMap) {
    auto& mcnrCfg = usage.mMCNRCfgMap[it.first];
    mcnrCfg.mDsMode = toMCNRDsMode(it.second.mDsMode);
    mcnrCfg.mLayer = it.second.mLayer;
    mcnrCfg.mUsePFT = it.second.mUsePFT;
    mcnrCfg.mUseHWMM = it.second.mUseHWMM;
    mcnrCfg.mIsoThreshold = it.second.mIsoThreshold;
    mcnrCfg.mIsoOffset = it.second.mIsoOffset;
    mcnrCfg.mUseAIColor = it.second.mUseAIColor;
    mcnrCfg.mPreviousTNC = it.second.mPreviousTNC;
    mcnrCfg.mUseAISeg = it.second.mUseAISeg;
    mcnrCfg.mExtDsMode = toMCNRDsMode(it.second.mExtDsMode);
    mcnrCfg.mExtLayer = it.second.mExtLayer;
    mcnrCfg.mExtUsePFT = it.second.mExtUsePFT;
    mcnrCfg.mExtUseHWMM = it.second.mExtUseHWMM;
    mcnrCfg.mExtIsoThreshold = it.second.mExtIsoThreshold;
    mcnrCfg.mExtIsoOffset =  it.second.mExtIsoOffset;
    mcnrCfg.mExtUseAIColor = it.second.mExtUseAIColor;
    mcnrCfg.mExtPreviousTNC =  it.second.mExtPreviousTNC;
    mcnrCfg.mExtUseAISeg = it.second.mExtUseAISeg;
  }

  usage.mIsMultiBundle = hint.mIsMultiBundle;
  usage.mImgDataSpace.displayDataSpace =
    hint.mImgDataSpace.displayDataSpace;
  usage.mImgDataSpace.recordDataSpace =
    hint.mImgDataSpace.recordDataSpace;
  usage.mColorSpace = hint.mColorSpace;
  usage.mSupportStagger = hint.mSupportStagger;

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

  if (mP2Info->mConfigInfo.mP2Type != P2_BATCH_SMVR &&
      mP2Info->mConfigInfo.mP2Type != P2_HS_VIDEO) {
    usage.mEisInfo = NSCam::EIS::EisInfo(hint.mPackedEisInfo);
    usage.mWarpoutRatio = hint.mWarpoutRatio;
    usage.m3DNRMode = hint.m3DNRMode;
    usage.mAISSMode = NSP2Util::property_get_int32("vendor.debug.p2.aissMode",
                                                   hint.mAISSMode);
    usage.mAISegMode = NSP2Util::property_get_int32(
      "vendor.debug.p2.aiSegMode", hint.mAISegMode);

    usage.mProvideStt = NSP2Util::property_get_int32(
               "vendor.debug.p2.provideStt", hint.mProvideStt);
    usage.mDualMode =
        hint.mDualFeatureMode ? hint.mDualFeatureMode : hint.mDualMode;
    usage.mDualMode = NSP2Util::property_get_int32("vendor.debug.p2.dualMode",
                                                   usage.mDualMode);
    usage.mSecType = hint.mSecType;
    usage.mFSCMode = hint.mFSCMode;
    usage.mEnableUFBCYUV = hint.mEnableUFBCYUV;
    usage.mUseEarlyVSS = hint.mUseEarlyVSS;
    usage.mUseTSQ = hint.mUseTSQ;
    usage.mTP = hint.mTP;
    usage.mFSCMaxMarginRatio = hint.mFSCMaxMarginRatio;
    usage.mTPMarginRatio = hint.mTPMarginRatio;
    usage.mTotalMarginRatio = hint.mTotalMarginRatio;
    usage.mQueueMode = toQueueMode(hint.mQueueMode);
    usage.mSensorModule = hint.mSensorModule;
    usage.mIsHdr10 = hint.mIsHdr10;
    usage.mHdr10Spec = hint.mHdr10Spec;
    usage.mForceFdNoCrop = hint.mForceFdNoCrop;

    usage.mOutCfg.mMaxOutNum = hint.mOutCfg.mMaxOutNum;
    usage.mOutCfg.mHasPhysical = hint.mOutCfg.mHasPhysical;
    usage.mOutCfg.mHasLarge = hint.mOutCfg.mHasLarge;
    usage.mOutCfg.mHasFull = hint.mOutCfg.mHasFull;
    usage.mOutCfg.mFDSize = hint.mOutCfg.mFDSize;
    usage.mOutCfg.mVideoSize = hint.mOutCfg.mVideoSize;
    usage.mOutCfg.mDisplaySize = hint.mOutCfg.mDisplaySize;
    usage.mOutCfg.mVssSize = hint.mOutCfg.mVssSize;
    usage.mOutCfg.mMaxThumbnailSize = hint.mOutCfg.mMaxThumbnailSize;
    usage.mOutCfg.mVssFmt = hint.mOutCfg.mVssFmt;

    usage.mInCfg.mReqFps = hint.mInCfg.mReqFps;
    usage.mInCfg.mP1Batch = hint.mInCfg.mP1Batch;
    usage.mInCfg.mP1F0Fmt = hint.mInCfg.mP1F0Fmt;
    usage.mInCfg.mP1F1Fmt = hint.mInCfg.mP1F1Fmt;
    usage.mInCfg.mP1ExtF0Fmt = hint.mInCfg.mP1ExtF0Fmt;
    usage.mVhdrExposureBase = hint.mVhdrExposureBase;
  }

  if (mP2Info->mConfigInfo.mP2Type == P2_BATCH_SMVR ||
      mP2Info->mConfigInfo.mP2Type == P2_HS_VIDEO) {
    usage.mSMVRSpeed = hint.mSMVRSpeed;
    usage.m3DNRMode = hint.m3DNRMode;
    usage.mEnableUFBCYUV = hint.mEnableUFBCYUV;

    usage.mInCfg.mPrevFps = hint.mInCfg.mPrevFps;
    usage.mInCfg.mReqFps = hint.mInCfg.mReqFps;
    usage.mInCfg.mP1Batch = hint.mInCfg.mP1Batch;

    usage.mOutCfg.mMaxOutNum = hint.mOutCfg.mMaxOutNum;
    usage.mOutCfg.mHasPhysical = hint.mOutCfg.mHasPhysical;
    usage.mOutCfg.mHasLarge = hint.mOutCfg.mHasLarge;
    usage.mOutCfg.mHasFull = hint.mOutCfg.mHasFull;
    usage.mOutCfg.mFDSize = hint.mOutCfg.mFDSize;
    usage.mOutCfg.mVideoSize = hint.mOutCfg.mVideoSize;
    usage.mOutCfg.mDisplaySize = hint.mOutCfg.mDisplaySize;
    usage.mOutCfg.mVssSize = hint.mOutCfg.mVssSize;
    usage.mOutCfg.mMaxThumbnailSize = hint.mOutCfg.mMaxThumbnailSize;
    usage.mOutCfg.mVssFmt = hint.mOutCfg.mVssFmt;
  }

  usage.mHasVideo = hint.mHasVideo;
  usage.mEarlyDispatch = hint.mEarlyDispatch;

  TRACE_S_FUNC_EXIT(mLog);
  return usage;
}

MUINT32 P2StreamingNodeImp::generateFrameID() {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
  return ++mFrameCount;
}

MBOOL P2StreamingNodeImp::parseInitParam(
    const ILog& log,
    const IPipelineNode::InitParams& initParam) {
  TRACE_S_FUNC_ENTER(log);
  MBOOL ret = MTRUE;
  this->mNodeID = initParam.nodeId;
  this->mNodeName = initParam.nodeName ? initParam.nodeName : "err";
  mP2Info->mConfigInfo.mMainSensorID = initParam.openId;
  mP2Info->mConfigInfo.mLog = log;
  mP2Info->mLog = log;
  mP2Info->mCameraInfoMap = initParam.cameraInfoMap;
  mP2Info->mConfigInfo.mUseScenarioRecorder =
    NSCam::Feature::P2Util::RecorderWrapper::getUseScenarioRecorder();

  mP2Info->addSensorInfo(log, initParam.openId);
  std::vector<MUINT32> subList;
  subList.reserve(initParam.subOpenIdList.size());
  for (MUINT32 id : initParam.subOpenIdList) {
    if (id != (MUINT32)initParam.openId) {
      ILog sensorLog = makeSensorLogger(log, id);
      mP2Info->addSensorInfo(sensorLog, id);
      subList.push_back(id);
    }
  }

  mInIDMap = std::make_shared<P2InIDMap>(initParam.openId, subList);
  TRACE_S_FUNC_EXIT(log);
  return ret;
}

MBOOL P2StreamingNodeImp::parseConfigParam(
    const P2StreamingNode::ConfigParams& configParam) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  std::shared_ptr<MWInfo> info =
      std::make_shared<MWInfo>(configParam, mInIDMap);
  if (info == NULL) {
    MY_S_LOGW(mLog, "OOM: allocate MWInfo failed");
  } else if (!info->isValid(mP2Info->mConfigInfo.mLog)) {
    MY_S_LOGW(mLog, "invalid config param, inIDMap exist(%d)",
              (mInIDMap != NULL));
  } else {
    mMWInfo = info;
    mP2Info = mP2Info->clone();
    mP2Info->mConfigInfo.mUsageHint = toP2UsageHint(configParam.mUsageHint);
    mP2Info->mConfigInfo.mAppStreamInfo = info->getAppStreamInfo();
    updateConfigInfo(mP2Info, mMWInfo);
    ret = MTRUE;
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MVOID P2StreamingNodeImp::updateConfigInfo(
    const std::shared_ptr<P2InfoObj>& p2Info,
    const std::shared_ptr<MWInfo>& mwInfo) {
  TRACE_S_FUNC_ENTER(mLog);
  p2Info->mConfigInfo.mBurstNum = mwInfo->getBurstNum();
  p2Info->mConfigInfo.mSupportPQ = mwInfo->supportPQ();
  p2Info->mConfigInfo.mCustomOption = mwInfo->getCustomOption();
  p2Info->mConfigInfo.mSupportClearZoom = mwInfo->supportClearZoom();
  p2Info->mConfigInfo.mSupportDRE = mwInfo->supportDRE();
  p2Info->mConfigInfo.mSupportHFG = mwInfo->supportHFG();
  p2Info->mConfigInfo.mGroupInIDs = mwInfo->getGroupInIDs();
  TRACE_S_FUNC_EXIT(mLog);
}

MBOOL P2StreamingNodeImp::prepareFrameRequest(
    const ILog& log,
    std::shared_ptr<P2FrameRequest>& request,
    const std::shared_ptr<MWFrame>& frameHolder) {
  TRACE_S_FUNC_ENTER(log);
  MBOOL ret = MTRUE;
  P2_CAM_TRACE_BEGIN(TRACE_ADVANCED, "new MWFrameRequest");
  std::shared_ptr<P2DataObj> p2Data = std::make_shared<P2DataObj>(log);
  p2Data->mFrameData.mP2FrameNo = log.getLogFrameID();
  P2Pack p2Pack(log, mP2Info, p2Data);
  mFPSCounter.update();
  // Debug Dump
  P2DumpType dumpType = mDumpPlugin->needDumpFrame(log.getLogFrameID());
  MBOOL dumpDebug = (dumpType != P2_DUMP_NONE);
  MBOOL debugEnable = mDrawDebugEnable || mScanDebugEnable || dumpDebug;
  request = std::make_shared<MWFrameRequest>(log, p2Pack, p2Data, mMWInfo,
                                             frameHolder, mInIDMap,
                                             debugEnable,
                                             mFPSCounter.getFPS(),
                                             mFPSCounter.getInterval());
  if (request == NULL) {
    MY_S_LOGW(log, "OOM: allocate MWFrameRequest failed");
    ret = MFALSE;
  } else {
    mInIDMap = request->getInIDMap();  // need refresh idmap if dynamic stream
    if (mScanDebugEnable) request->registerImgPlugin(mScanlinePlugin, MTRUE);
    if (mDrawDebugEnable) request->registerImgPlugin(mDrawIDPlugin, MTRUE);
    if (dumpDebug) {
      request->registerImgPlugin(mDumpPlugin, MTRUE);
      request->mDumpType = dumpType;
    }
  }
  P2_CAM_TRACE_END(TRACE_ADVANCED);
  TRACE_S_FUNC_EXIT(log);
  return ret;
}

}  // namespace P2
