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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "MtkCam/DetectNode"

#include "pipeline/hwnode/DetectNode/DetectNodeImp.h"
#include <stdio.h>
#include <mtkcam-interfaces/pipeline/pipeline/IPipelineNode.h>
#include <mtkcam-interfaces/pipeline/hwnode/DetectNodeFeatures.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-interfaces/utils/std/ULogClass.h>
//
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
// Dump naming rule
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>

#include <math.h>
#include <semaphore.h>
#include <condition_variable>
#include <ctime>
#include <list>
#include <mutex>
#include <memory>
#include <vector>
#include <unordered_map>
#include <utility>
#include <functional>

#include "pipeline/hwnode/DetectNode/processor/ProcessorSimpleFactory.h"
#include "pipeline/hwnode/DetectNode/processor/TrackingAF/TrackingAFProcessor.h"

using NSCam::MERROR;
using mcam::IImageBuffer;
using mcam::IImageBufferAllocator;
using mcam::IImageBufferHeap;
using NSCam::Utils::ULog::ULogger;
using NSCam::Utils::ULog::MOD_FD_NODE;
using NSCam::Utils::ULog::DETAILS_DEBUG;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_DEC(fmt, arg...) CAM_ULOGM_DECKEY("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGCAT(fmt, arg...) CAM_ULOGMD("[CAT][FD] " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)


CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);

namespace NSCam {
namespace v3 {
namespace pipeline {

#ifndef MAXPLANECOUNT
#define MAXPLANECOUNT 3
#endif

/******************************************************************************
 *
 ******************************************************************************/
DetectNodeImp::DetectNodeImp()
    : BaseNode(),
      mInited(false),
      mIsEarlyCallback(false),
      mIsRealTime(false),
      mIsTrackingAF(false),
      mFeatures(0) {
  mNodeName = "DetectNode";  // default name

  mIsRealTime =
    NSCam::Utils::Properties::property_get_bool("vendor.camera.fd.realtime",
                                                false);
  MY_LOGD("is callback in real time: %d", mIsRealTime);
  // use construct thread id as the key to create TrackingAF processor
  mConstructThreadId = std::this_thread::get_id();
}

/******************************************************************************
 *
 ******************************************************************************/
DetectNodeImp::~DetectNodeImp() {
  MY_LOGD("Destruct DetectNode");
}

/******************************************************************************
 *
 ******************************************************************************/
void DetectNodeImp::unlockStreamBuffer(
  std::shared_ptr<IDetectFrame>& pDetectFrame, bool success) {
  // out physical meta
  if (mpOutPhysicalMetaStreamInfo != nullptr) {
    auto pStreamBuffer = pDetectFrame->outPhysicalMetaStreamBuffer;
    auto pMetadata = pDetectFrame->outPhysicalMeta;
    if (pMetadata != nullptr) {
      pStreamBuffer->unlock(getNodeName(), pMetadata);
    }
  }
  // out app meta
  if (mpOutAppMetaStreamInfo != nullptr &&
      (!success || !checkEarlyCallbackStatus(pDetectFrame->frameNo))) {
    auto pStreamBuffer = pDetectFrame->outAppMetaStreamBuffer;
    auto pMetadata = pDetectFrame->outAppMeta;
    if (pMetadata != nullptr) {
      pStreamBuffer->unlock(getNodeName(), pMetadata);
    }
  }
  // in app meta
  if (mpInAppMetaStreamInfo != nullptr) {
    auto pStreamBuffer = pDetectFrame->inAppMetaStreamBuffer;
    auto pMetadata = pDetectFrame->inAppMeta;
    if (pMetadata != nullptr) {
      pStreamBuffer->unlock(getNodeName(), pMetadata);
    }
  }
  // in hal meta
  if (mpInHalMetaStreamInfo != nullptr) {
    auto pStreamBuffer = pDetectFrame->inHalMetaStreamBuffer;
    auto pMetadata = pDetectFrame->inHalMeta;
    if (pMetadata != nullptr) {
      pStreamBuffer->unlock(getNodeName(), pMetadata);
    }
  }
  // in image buffer
  if (mpInImageStreamInfo != nullptr) {
    auto pStreamBuffer = pDetectFrame->inImageStreamBuffer;
    auto pImageBufferHeap = pDetectFrame->inImageBufferHeap;
    if (pImageBufferHeap != nullptr) {
      pStreamBuffer->unlock(getNodeName(), pImageBufferHeap);
    }
  }
  // ai yuv
  if (mpInAITrackingYuvStreamInfo != nullptr) {
    auto pStreamBuffer = pDetectFrame->inAITrackingYuvStreamBuffer;
    auto pImageBufferHeap = pDetectFrame->inAITrackingYuvBufferHeap;
    if (pImageBufferHeap != nullptr) {
      pStreamBuffer->unlock(getNodeName(), pImageBufferHeap);
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void DetectNodeImp::markUserStatus(
  StreamId_T const streamId,
  IStreamBufferSet& rStreamBufferSet,
  std::shared_ptr<IImageStreamBuffer> pStreamBuffer) {
  if (pStreamBuffer != nullptr) {
    rStreamBufferSet.markUserStatus(streamId, getNodeId(),
                                        IUsersManager::UserStatus::USED |
                                            IUsersManager::UserStatus::RELEASE);
  } else {
    rStreamBufferSet.markUserStatus(streamId, getNodeId(),
                                            IUsersManager::UserStatus::RELEASE);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void DetectNodeImp::markStatus(
  std::shared_ptr<IMetaStreamBuffer> streamBuffer,
  bool success) {
  if (streamBuffer != nullptr) {
    streamBuffer->markStatus(
        success ? STREAM_BUFFER_STATUS::WRITE_OK
                : STREAM_BUFFER_STATUS::WRITE_ERROR);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void DetectNodeImp::markUserStatus(
  StreamId_T const streamId,
  IStreamBufferSet& rStreamBufferSet,
  std::shared_ptr<IMetaStreamBuffer> pStreamBuffer) {
  if (pStreamBuffer != nullptr) {
    rStreamBufferSet.markUserStatus(streamId, getNodeId(),
                                    IUsersManager::UserStatus::USED |
                                        IUsersManager::UserStatus::RELEASE);
  } else {
    rStreamBufferSet.markUserStatus(streamId, getNodeId(),
                                    IUsersManager::UserStatus::RELEASE);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void DetectNodeImp::markUserStatusOfAllStream(
  std::shared_ptr<IPipelineFrame>& pPipelineFrame,
  std::shared_ptr<IDetectFrame>& pDetectFrame,
  bool success) {
  auto& rStreamBufferSet = pPipelineFrame->getStreamBufferSet();
  // out physical meta
  if (mpOutPhysicalMetaStreamInfo != nullptr) {
    StreamId_T const streamId = mpOutPhysicalMetaStreamInfo->getStreamId();
    auto pStreamBuffer = pDetectFrame->outPhysicalMetaStreamBuffer;

    markUserStatus(streamId, rStreamBufferSet, pStreamBuffer);
  }
  // out app meta
  if (mpOutAppMetaStreamInfo != nullptr &&
      (!success || !checkEarlyCallbackStatus(pDetectFrame->frameNo))) {
    StreamId_T const streamId = mpOutAppMetaStreamInfo->getStreamId();
    auto pStreamBuffer = pDetectFrame->outAppMetaStreamBuffer;

    // only out meta needs to mark WRITE status
    markStatus(pStreamBuffer, success);
    markUserStatus(streamId, rStreamBufferSet, pStreamBuffer);
  }
  // in app meta
  if (mpInAppMetaStreamInfo != nullptr) {
    StreamId_T const streamId = mpInAppMetaStreamInfo->getStreamId();
    auto pStreamBuffer = pDetectFrame->inAppMetaStreamBuffer;

    markUserStatus(streamId, rStreamBufferSet, pStreamBuffer);
  }
  // in hal meta
  if (mpInHalMetaStreamInfo != nullptr) {
    StreamId_T const streamId = mpInHalMetaStreamInfo->getStreamId();
    auto pStreamBuffer = pDetectFrame->inHalMetaStreamBuffer;

    markUserStatus(streamId, rStreamBufferSet, pStreamBuffer);
  }
  // in image buffer
  if (mpInImageStreamInfo != nullptr) {
    StreamId_T const streamId = mpInImageStreamInfo->getStreamId();
    auto pStreamBuffer = pDetectFrame->inImageStreamBuffer;

    markUserStatus(streamId, rStreamBufferSet, pStreamBuffer);
  }
  // ai yuv
  if (mpInAITrackingYuvStreamInfo != nullptr) {
    StreamId_T const streamId = mpInAITrackingYuvStreamInfo->getStreamId();
    auto pStreamBuffer = pDetectFrame->inAITrackingYuvStreamBuffer;

    markUserStatus(streamId, rStreamBufferSet, pStreamBuffer);
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void DetectNodeImp::earlyCallback(uint32_t frameNo, uint32_t feature) {
  std::lock_guard<std::mutex> _l(mFrameMapLock);
  if (mFrameMap.count(frameNo) == 0) {
    MY_LOGW("Frame %d does not exist in frame map, "
            "could be erase due to flush", frameNo);
    return;
  }
  {
    std::lock_guard<std::mutex> __l(mEarlyCallbackStatusLock);
    if (mEarlyCallbackStatus.count(frameNo) == 0) {
      MY_LOGW("Frame %d does not exist in earlyCallbackStatus,"
            "could be erase due to flush", frameNo);
      return;
    }
    mEarlyCallbackStatus[frameNo] |= feature;
  }

  auto& pPipelineFrame = mFrameMap[frameNo].first;
  auto& pDetectFrame = mFrameMap[frameNo].second;

  if (!mpOutAppMetaStreamInfo) {
    MY_LOGW("outAppMetaStreamInfo is nullptr");
    return;
  }

  // only dealing with out app meta for early callback scenario
  auto pStreamBuffer = pDetectFrame->outAppMetaStreamBuffer;
  auto pMetadata = pDetectFrame->outAppMeta;
  if (pMetadata != nullptr) {
    pStreamBuffer->unlock(getNodeName(), pMetadata);
  }

  if (!checkEarlyCallbackStatus(frameNo)) {
    // Output app metadata is still in use, skip release flow.
    return;
  }

  auto& rStreamBufferSet = pPipelineFrame->getStreamBufferSet();
  StreamId_T const streamId = mpOutAppMetaStreamInfo->getStreamId();
  markStatus(pStreamBuffer, true);
  markUserStatus(streamId, rStreamBufferSet, pStreamBuffer);
  rStreamBufferSet.applyRelease(getNodeId(), mIsRealTime);
}

/******************************************************************************
 *
 ******************************************************************************/
void DetectNodeImp::callback(uint32_t frameNo, uint32_t feature) {
  std::lock_guard<std::mutex> _l(mFrameMapLock);
  if (mFrameMap.count(frameNo) == 0) {
    MY_LOGW("Frame %d does not exist in frame map, "
            "could be erase due to flush", frameNo);
    return;
  }

  auto& pPipelineFrame = mFrameMap[frameNo].first;
  auto& pDetectFrame = mFrameMap[frameNo].second;
  auto& rStreamBufferSet = pPipelineFrame->getStreamBufferSet();
  auto& getAppOutMetaSuccess = pDetectFrame->getAppOutMetaSuccess;

  {
    std::lock_guard<std::mutex> __l(mCallbackStatusLock);
    if (mCallbackStatus.count(frameNo) == 0) {
      MY_LOGW("Frame %d does not exist in callbackStatus!"
            "could be erase due to flush", frameNo);
      return;
    }
    mCallbackStatus[frameNo] |= feature;

    unlockStreamBuffer(pDetectFrame, getAppOutMetaSuccess);

    if (mCallbackStatus.count(frameNo) == 0) {
      MY_LOGF("Callback Frame is not recorded in call back status!");
      return;
    }
    if (mCallbackStatus[frameNo] != mFeatures) {
      // Stream buffers are still in use, skip release flow.
      MY_DEC("Frame %d is still in use, callback status: %d",
      frameNo, mCallbackStatus[frameNo]);
      return;
    }
  }

  markUserStatusOfAllStream(pPipelineFrame, pDetectFrame, getAppOutMetaSuccess);

  rStreamBufferSet.applyRelease(getNodeId(), mIsRealTime);
  onDispatchFrame(pPipelineFrame);
  mFrameMap.erase(frameNo);
  {
    std::lock_guard<std::mutex> __l(mEarlyCallbackStatusLock);
    mEarlyCallbackStatus.erase(frameNo);
  }
  {
    std::lock_guard<std::mutex> __l(mCallbackStatusLock);
    mCallbackStatus.erase(frameNo);
  }
  MY_DEC("Frame %d release buffer & dispatch", frameNo);
}

/******************************************************************************
 *
 ******************************************************************************/

void DetectNodeImp::partialCallback(uint32_t frameNo,
                                    IMetadata const* partialAppMeta) {
  std::lock_guard<std::mutex> _l(mFrameMapLock);
  if (mFrameMap.count(frameNo) == 0) {
    MY_LOGE("Frame %d does not exist in frame map, "
            "could be erase due to flush", frameNo);
    return;
  }

  auto& pPipelineFrame = mFrameMap[frameNo].first;

  // For partially callback specific APP metadata
  auto pplCallback = pPipelineFrame->getPipelineNodeCallback();
  pplCallback->onResultMetadataAvailable({
    .frame = pPipelineFrame,
    .resultMetadata = partialAppMeta,
    .nodeId = mNodeId,
    .callerName = LOG_TAG,
    .sensorId = static_cast<uint32_t>(mOpenId),
  });

  MY_DEC("Frame %d partially callback metadata", frameNo);
}

/******************************************************************************
 *
 ******************************************************************************/
void DetectNodeImp::directDispatch(
  std::shared_ptr<IPipelineFrame>& pPipelineFrame,
  std::shared_ptr<IDetectFrame>& pDetectFrame) {
  markUserStatusOfAllStream(pPipelineFrame, pDetectFrame, false);
  //  Apply buffers to release.
  IStreamBufferSet& rStreamBufferSet = pPipelineFrame->getStreamBufferSet();
  rStreamBufferSet.applyRelease(getNodeId(), mIsRealTime);

  onDispatchFrame(pPipelineFrame);
  MY_DEC("Frame %d release buffer & dispatch", pPipelineFrame->getFrameNo());
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
DetectNodeImp::init(InitParams const& rParams) {
  MERROR err = 0;
  mOpenId = rParams.openId;
  mNodeId = rParams.nodeId;
  if (rParams.nodeName) {
    mNodeName = rParams.nodeName;
  } else {
    mNodeName = "DetectNode";
  }
  mCameraInfoMap = rParams.cameraInfoMap;

  mInited = MTRUE;
  MY_LOGD("DetectNode init: OpenId(%d), NodeId(%#" PRIxPTR "), NodeName(%s)",
    mOpenId, mNodeId, mNodeName.c_str());

  return err;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
DetectNodeImp::uninit() {
  CAM_ULOGM_FUNCLIFE();
  MY_DEC("[Sensor: %d] +", mOpenId);
  flush();

  for (auto& processor : mDetectProcessors) {
    processor->uninit();
  }
  mDetectProcessors.clear();

  #if SUPPORT_TRACKING
  if (mIsTrackingAF)
    TrackingAFProcessor::destroyInstance(mConstructThreadId);
  #endif

  mInited = false;
  MY_DEC("[Sensor: %d] -", mOpenId);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
DetectNodeImp::config(ConfigParams const& rParams) {
  // Since the init param is fixed (Inherit from IPipelineNode::InitParams),
  // we should not change the common interface for detect node specific needs.
  // Thus, add member variable - features in DetectNode config param and
  // construct/init feature processors in config function.
  mFeatures = rParams.features;
  ProcessorSimpleFactory::createProcessorByFeatures(mFeatures,
                                                    mConstructThreadId,
                                                    mDetectProcessors);
  IDetectInitParams initParams;
  initParams.openId = mOpenId;
  initParams.cameraInfoMap = mCameraInfoMap;
  for (auto& processor : mDetectProcessors) {
    if (processor == nullptr) {
      MY_LOGE("Null processor! Detect Features: %u", mFeatures);
      return -EINVAL;
    }
    processor->init(initParams);
  }
  MY_LOGI("Detect Features: %u", mFeatures);

  if (!rParams.pInAppMeta.get()) {
    return -EINVAL;
  }

  if (!rParams.pOutAppMeta.get()) {
    return -EINVAL;
  }
  mpInAppMetaStreamInfo = rParams.pInAppMeta;
  mpInHalMetaStreamInfo = rParams.pInHalMeta;
  mpOutAppMetaStreamInfo = rParams.pOutAppMeta;
  mIsEarlyCallback = rParams.isAsync;
  mIsTrackingAF = rParams.isTrackingAF;
  MY_LOGD_IF(mIsEarlyCallback, "Early Callback Mode");
  // physical stream
  for (auto streamInfo : rParams.vPhysicalStreamsInfo) {
    if (streamInfo.pOutAppPhysicalMeta == nullptr) {
      MY_LOGE("pOutAppPhysicalMeta is null");
      continue;
    }
    if (streamInfo.sensorId == mOpenId) {
      mpOutPhysicalMetaStreamInfo = streamInfo.pOutAppPhysicalMeta;
    }
  }
  mpInImageStreamInfo = rParams.vInImage;
  if (mIsTrackingAF)
    mpInAITrackingYuvStreamInfo = rParams.vAITrackingYuv;

  IDetectConfigParams configParams;
  configParams.inAppMeta = rParams.pInAppMeta;
  configParams.inHalMeta = rParams.pInHalMeta;
  configParams.outAppMeta = rParams.pOutAppMeta;
  configParams.inImage = mpInImageStreamInfo;
  configParams.inAITrackingYuv = mpInAITrackingYuvStreamInfo;
  configParams.isDirectYuv = rParams.isDirectYuv;
  configParams.isEisOn = rParams.isEISOn;
  configParams.mtkEisMargin = rParams.mtkEisMargin;
  configParams.isFscOn = rParams.fscEnable;
  configParams.isVsdof = rParams.isVsdof;
  configParams.fdFps = rParams.fdFps;
  configParams.strategyType = rParams.strategyType;
  configParams.baseSensorId = rParams.baseSensorId;
  configParams.isEarlyCallback = mIsEarlyCallback;
  configParams.isTrackingAF = mIsTrackingAF;
  configParams.isVideoMode = rParams.isVideoMode;
  configParams.isMDPTZ = rParams.isMDPTZ;
  configParams.trackingAFFps = rParams.trackingAFFps;
  configParams.openId = mOpenId;
  configParams.displaySize = rParams.displaySize;

  for (auto& processor : mDetectProcessors) {
    if (processor == nullptr) {
      MY_LOGE("Null processor! Detect Features: %u", mFeatures);
      return -EINVAL;
    }
    processor->config(configParams);
  }

  {
    std::lock_guard<std::mutex> __l(mFrameMapLock);
    mFrameMap.clear();
  }
  {
    std::lock_guard<std::mutex> __l(mCallbackStatusLock);
    mCallbackStatus.clear();
  }
  {
    std::lock_guard<std::mutex> __l(mEarlyCallbackStatusLock);
    mEarlyCallbackStatus.clear();
  }

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
DetectNodeImp::queue(std::shared_ptr<IPipelineFrame> pFrame) {
  MY_DEC("Node %lx queue in frameNo : %d",
    getNodeId(), pFrame->getFrameNo());

  auto detectFrame = std::make_shared<IDetectFrame>();

  // get image stream buffer
  if (!tryGetImage(pFrame, detectFrame)) {
    MY_LOGE("Frame %d get image fail!", pFrame->getFrameNo());
  }

  if (mIsTrackingAF) {
    if (!tryGetAITrackingYuv(pFrame, detectFrame)) {
      MY_LOGE("Frame %d get AITrackingYuv fail!", pFrame->getFrameNo());
    }
  }

  // get meta buffer
  if (!tryGetInputMetadata(pFrame, detectFrame)) {
    MY_LOGE("Frame %d get input metadata fail!", pFrame->getFrameNo());
    directDispatch(pFrame, detectFrame);
    return 1;
  }

  // get output physical meta buffer (if any)
  if (mpOutPhysicalMetaStreamInfo != nullptr) {
    if (!tryGetOutputPhysicalMetadata(pFrame, detectFrame)) {
      MY_LOGE("Frame %d get output physical metadata fail!",
        pFrame->getFrameNo());
    }
  }

  // try to get output metadata
  if (!tryGetOutputMetadata(pFrame, detectFrame)) {
    MY_LOGE("Frame %d get output metadata fail!", pFrame->getFrameNo());
    directDispatch(pFrame, detectFrame);
    return 1;
  }
  prepareFrame(pFrame, detectFrame);

  {
    // record pipeline frame & detect frame
    std::lock_guard<std::mutex> frameMapLock(mFrameMapLock);
    mFrameMap[pFrame->getFrameNo()] =
      std::make_pair(pFrame, detectFrame);
    // initialize callback status
    {
      std::lock_guard<std::mutex> __l(mCallbackStatusLock);
      mCallbackStatus[pFrame->getFrameNo()] = 0;
    }
    {
      std::lock_guard<std::mutex> __l(mEarlyCallbackStatusLock);
      mEarlyCallbackStatus[pFrame->getFrameNo()] = 0;
    }
  }
  for (auto& processor : mDetectProcessors) {
    processor->queue(detectFrame);
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
DetectNodeImp::flush(std::shared_ptr<IPipelineFrame> const& pFrame) {
  return BaseNode::flush(pFrame);
}

/******************************************************************************
 *
 ******************************************************************************/
MERROR
DetectNodeImp::flush() {
  MY_DEC("[Sensor: %d] +", mOpenId);
  for (auto& processor : mDetectProcessors) {
    processor->flush();
  }

  {
    std::lock_guard<std::mutex> __l(mFrameMapLock);
    std::unordered_map<uint32_t, FramePair>::iterator it = mFrameMap.begin();
    while (it != mFrameMap.end()) {
      BaseNode::flush((*it).second.first);
      it = mFrameMap.erase(it);
    }

    {
      std::lock_guard<std::mutex> __l(mCallbackStatusLock);
      mCallbackStatus.clear();
    }
    {
      std::lock_guard<std::mutex> __l(mEarlyCallbackStatusLock);
      mEarlyCallbackStatus.clear();
    }
  }
  MY_DEC("[Sensor: %d] -", mOpenId);
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DetectNodeImp::tryGetImage(
  std::shared_ptr<IPipelineFrame> pFrame,
  std::shared_ptr<IDetectFrame> pDetectFrame) {
  StreamId_T const streamId =
      (mpInImageStreamInfo != nullptr)
          ? mpInImageStreamInfo->getStreamId()
          : -1;

  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  std::shared_ptr<IImageStreamBuffer> inImageStreamBuffer = nullptr;
  if (streamId == -1) {
    MY_LOGE("Cannot get input image stream id!");
    return false;
  }
  MERROR const err =
      ensureImageBufferAvailable_(pFrame->getFrameNo(), streamId,
                                  rStreamBufferSet, inImageStreamBuffer);
  // Should check the returned error code!!!
  if (err != 0) {
    MY_LOGW("Cannot get input YUV: streamId %#" PRIx64 " of frame %d",
            streamId, pFrame->getFrameNo());
    return false;
  }

  if (inImageStreamBuffer == nullptr) {
    MY_LOGE("Frame %d: inImageStreamBuffer is nullptr", pFrame->getFrameNo());
    return false;
  }

  pDetectFrame->inImageStreamBuffer = inImageStreamBuffer;

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DetectNodeImp::tryGetAITrackingYuv(
  std::shared_ptr<IPipelineFrame> pFrame,
  std::shared_ptr<IDetectFrame> pDetectFrame) {
  StreamId_T const streamId =
      (mpInAITrackingYuvStreamInfo != nullptr)
          ? mpInAITrackingYuvStreamInfo->getStreamId()
          : -1;

  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();
  std::shared_ptr<IImageStreamBuffer> inAITrackingYuvStreamBuffer = nullptr;

  if (streamId == -1) {
    MY_LOGE("Cannot get input image stream id!");
    return false;
  }
  MERROR const err =
      ensureImageBufferAvailable_(pFrame->getFrameNo(), streamId,
                  rStreamBufferSet, inAITrackingYuvStreamBuffer);
  // Should check the returned error code!!!
  if (err != 0) {
    MY_LOGW("Cannot get input YUV: streamId %#" PRIx64 " of frame %d",
            streamId, pFrame->getFrameNo());
    return false;
  }

  if (inAITrackingYuvStreamBuffer == nullptr) {
    MY_LOGE("Frame %d: inAITrackingYuvStreamBuffer is nullptr",
            pFrame->getFrameNo());
    return false;
  }

  MY_LOGD("Frame %d: get AITrackingYuv", pFrame->getFrameNo());

  pDetectFrame->inAITrackingYuvStreamBuffer = inAITrackingYuvStreamBuffer;

  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DetectNodeImp::tryGetInputMetadata(
  std::shared_ptr<IPipelineFrame> pFrame,
  std::shared_ptr<IDetectFrame> pDetectFrame) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();

  auto getMetaBuffer =
      [&](StreamId_T const streamId,
          std::shared_ptr<IMetaStreamBuffer>& metaBuffer) -> int {
    MERROR const err = ensureMetaBufferAvailable_(
        pFrame->getFrameNo(), streamId, rStreamBufferSet, metaBuffer);
    if (err != 0) {
      MY_LOGW("Cannot get meta: streamId %#" PRIx64 " of frame %d", streamId,
              pFrame->getFrameNo());
      return false;
    }
    return true;
  };

  // 1. get input app meta stream buffer
  StreamId_T const inAppStreamId =
      (mpInAppMetaStreamInfo != nullptr)
          ? mpInAppMetaStreamInfo->getStreamId()
          : -1;

  std::shared_ptr<IMetaStreamBuffer> inAppMetaStreamBuffer = nullptr;
  if (inAppStreamId == -1 ||
      !getMetaBuffer(inAppStreamId, inAppMetaStreamBuffer)) {
    MY_LOGE("Frame %d: Get input app meta stream buffer fail!",
            pFrame->getFrameNo());
    return false;
  }

  if (inAppMetaStreamBuffer == nullptr) {
    MY_LOGE("Frame %d: inAppMetaStreamBuffer is nullptr!",
            pFrame->getFrameNo());
    return false;
  }

  // 2. get input hal meta stream buffer
  StreamId_T const inHalStreamId =
      (mpInHalMetaStreamInfo != nullptr)
          ? mpInHalMetaStreamInfo->getStreamId()
          : -1;

  std::shared_ptr<IMetaStreamBuffer> inHalMetaStreamBuffer = nullptr;
  if (inHalStreamId == -1 ||
      !getMetaBuffer(inHalStreamId, inHalMetaStreamBuffer)) {
    MY_LOGE("Frame %d: Get input hal meta stream buffer fail!",
            pFrame->getFrameNo());
    return false;
  }

  if (inHalMetaStreamBuffer == nullptr) {
    MY_LOGE("Frame %d: inHalMetaStreamBuffer is nullptr!",
            pFrame->getFrameNo());
    return false;
  }

  pDetectFrame->inAppMetaStreamBuffer = inAppMetaStreamBuffer;
  pDetectFrame->inHalMetaStreamBuffer = inHalMetaStreamBuffer;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DetectNodeImp::tryGetOutputMetadata(
  std::shared_ptr<IPipelineFrame> pFrame,
  std::shared_ptr<IDetectFrame> pDetectFrame) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();

  StreamId_T const outAppStreamId =
      (mpOutAppMetaStreamInfo != nullptr)
          ? mpOutAppMetaStreamInfo->getStreamId()
          : -1;

  if (outAppStreamId == -1) {
    MY_LOGE("Frame %d: Get output app meta stream id fail!",
            pFrame->getFrameNo());
    return false;
  }

  std::shared_ptr<IMetaStreamBuffer> outAppMetaStreamBuffer = nullptr;
  MERROR const err = ensureMetaBufferAvailable_(
        pFrame->getFrameNo(), outAppStreamId,
        rStreamBufferSet, outAppMetaStreamBuffer);
  if (err != 0) {
    MY_LOGW("cannot get meta: streamId %#" PRIx64 " of frame %d",
            outAppStreamId, pFrame->getFrameNo());
    return false;
  }

  if (outAppMetaStreamBuffer == nullptr) {
    MY_LOGE("Frame %d: outAppMetaStreamBuffer is nullptr!",
    pFrame->getFrameNo());
    return false;
  }

  pDetectFrame->outAppMetaStreamBuffer = outAppMetaStreamBuffer;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DetectNodeImp::tryGetOutputPhysicalMetadata(
  std::shared_ptr<IPipelineFrame> pFrame,
  std::shared_ptr<IDetectFrame> pDetectFrame) {
  IStreamBufferSet& rStreamBufferSet = pFrame->getStreamBufferSet();

  StreamId_T const outPhysicalStreamId =
      (mpOutPhysicalMetaStreamInfo != nullptr)
          ? mpOutPhysicalMetaStreamInfo->getStreamId()
          : -1;

  if (outPhysicalStreamId == -1) {
    MY_LOGE("Frame %d: Get output physical meta stream id fail!",
            pFrame->getFrameNo());
    return false;
  }


  std::shared_ptr<IMetaStreamBuffer> outPhysicalMetaStreamBuffer = nullptr;
  MERROR const err = ensureMetaBufferAvailable_(
        pFrame->getFrameNo(), outPhysicalStreamId,
        rStreamBufferSet, outPhysicalMetaStreamBuffer);
  if (err != 0) {
    MY_LOGW("cannot get meta: streamId %#" PRIx64 " of frame %d",
            outPhysicalStreamId, pFrame->getFrameNo());
    return false;
  }

  pDetectFrame->outPhysicalMetaStreamBuffer = outPhysicalMetaStreamBuffer;
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
DetectNodeImp::prepareFrame(
  std::shared_ptr<IPipelineFrame> pFrame,
  std::shared_ptr<IDetectFrame> detectFrame) {
  detectFrame->frameNo = pFrame->getFrameNo();
  detectFrame->isReprocessFrame = pFrame->isReprocessFrame();
  detectFrame->openId = mOpenId;
  detectFrame->nodeName = getNodeName();
  detectFrame->earlyCallback =
    std::bind(&DetectNodeImp::earlyCallback, this,
              std::placeholders::_1, std::placeholders::_2);
  detectFrame->callback =
    std::bind(&DetectNodeImp::callback, this,
              std::placeholders::_1, std::placeholders::_2);
  detectFrame->partialCallback =
    std::bind(&DetectNodeImp::partialCallback, this,
              std::placeholders::_1, std::placeholders::_2);
  detectFrame->getAppOutMetaSuccess = true;  // tryGetOutMeta success
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DetectNodeImp::checkCallbackStatus(uint32_t frameNo) {
  std::lock_guard<std::mutex> __l(mCallbackStatusLock);

  if (mCallbackStatus.count(frameNo) == 0) {
    MY_LOGF("Callback Frame is not recorded in call back status!");
    return false;
  }
  if (mCallbackStatus[frameNo] == mFeatures) {
    return true;
  } else {
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
bool
DetectNodeImp::checkEarlyCallbackStatus(uint32_t frameNo) {
  std::lock_guard<std::mutex> __l(mEarlyCallbackStatusLock);

  if (mEarlyCallbackStatus.count(frameNo) == 0) {
    MY_LOGF("Callback Frame is not recorded in call back status!");
    return false;
  }
  if (mEarlyCallbackStatus[frameNo] == mFeatures) {
    return true;
  } else {
    return false;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
#if (1)
std::shared_ptr<DetectNode> DetectNode::createInstance() {
  return std::make_shared<DetectNodeImp>();
}

#endif

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
