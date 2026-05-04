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

#include "pipeline/hwnode/p2/P2_MWFrame.h"
#include <mtkcam-interfaces/pipeline/hwnode/NodeId.h>

#include <memory>
#include <string>
#include <vector>

#include "P2_DebugControl.h"
#define P2_CLASS_TAG MWFrame
#define P2_TRACE TRACE_MW_FRAME
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

namespace P2 {

MWFrame::ReleaseToken::ReleaseToken(const ILog& log,
                                    const NodeName_T& nodeName,
                                    const IPipelineNode::NodeId_T& nodeID)
    : mLog(log), mNodeName(nodeName), mNodeID(nodeID)
    , mLogEnable(NSCam::Utils::ULog::isULogDetailsEnabled(
          NSCam::Utils::ULog::DETAILS_DECISION_KEY)) {}

MWFrame::ReleaseToken::~ReleaseToken() {
  TRACE_S_FUNC_ENTER(mLog);
  if (mIsPreRelease && mLogEnable) {
    LogString str;
    refreshStreamStatus(str);
    MY_S_LOGD(mLog, "%s", str.c_str());
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::ReleaseToken::registerStream(const StreamId_T& sID,
                                            const char* name) {
  TRACE_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> _lock(mReleaseMutex);
  mMWStreamMap[sID] = MWStreamInfo((name != NULL) ? name : "",
                                   ReleaseToken::STATE_USING);
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::ReleaseToken::update(const StreamId_T& sID,
                                    const StreamState& status) {
  if (status == STATE_PRERELEASED) {
    mIsPreRelease = MTRUE;
  }
  if (mLogEnable) {
    std::lock_guard<std::mutex> _lock(mReleaseMutex);
    TRACE_S_FUNC_ENTER(
        mLog, "sID:0x%09" PRIx64 "(%s) status:0x%x", sID,
        (mMWStreamMap.count(sID) > 0) ? mMWStreamMap[sID].mName.c_str() : "??",
        status);
    mMWStreamMap[sID].mState = status;
    TRACE_S_FUNC_EXIT(mLog);
  }
}

MVOID MWFrame::ReleaseToken::refreshStreamStatus(LogString& str) {
  TRACE_S_FUNC_ENTER(mLog);
  MUINT32 usingStream = 0;
  std::lock_guard<std::mutex> _lock(mReleaseMutex);
  for (auto& it : mMWStreamMap) {
    if ((it.second.mState == STATE_USING) ||
        (it.second.mState == STATE_PRERELEASED)) {
      ++usingStream;
    }
  }
  str.append("all streams(%zu), using(%u), status: ", mMWStreamMap.size(),
             usingStream);
  for (auto& it : mMWStreamMap) {
    str.append("%s(%u),", it.second.mName.c_str(), it.second.mState);
    if (it.second.mState == STATE_RELEASING) {
      it.second.mState = STATE_RELEASED;
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MWFrame::MWFrame(const ILog& log,
                 const IPipelineNode::NodeId_T& nodeID,
                 const NodeName_T& nodeName,
                 const std::shared_ptr<IPipelineFrame>& frame)
    : mLog(log),
      mNodeID(nodeID),
      mNodeName(nodeName),
      mFrame(frame),
      mDirty(MFALSE),
      mBatchMode(0) {
  TRACE_S_FUNC_ENTER(mLog);
  if (P2_CAM_TRACE_ENABLED()) {
    mTraceName.append("Cam:%d:IspP2|%d|request:%d frame:%d",
                      mLog.getLogSensorID(), mFrame->getRequestNo(),
                      mFrame->getRequestNo(), mFrame->getFrameNo());
    P2_CAM_TRACE_ASYNC_BEGIN(TRACE_ADVANCED, mTraceName.c_str(), 0);
  } else {
    P2_CAM_TRACE_ASYNC_BEGIN(TRACE_ADVANCED, "P2_MWFrame",
                             mFrame->getFrameNo());
  }
  mReleaseToken = std::make_shared<ReleaseToken>(mLog, mNodeName, mNodeID);
  static MBOOL enableVA = ::property_get_bool(KEY_ENABLE_VA_CTRL, 0) ||
                          ::property_get_bool(KEY_ENABLE_DIP_VA, 0);
  MBOOL isStreaming = mNodeID == NSCam::v3::eNODEID_P2StreamNode;
  mNeedRefineBufferUsage = isStreaming && (!enableVA);
  TRACE_S_FUNC_EXIT(mLog);
}

MWFrame::~MWFrame() {
  TRACE_S_FUNC_ENTER(mLog);
  if (mDirty) {
    doRelease();
  }
  {
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mIsEarlyDispatched) {
      dispatchFrame(mLog, mFrame, mNodeID);
    }
  }
  if (P2_CAM_TRACE_ENABLED()) {
    P2_CAM_TRACE_ASYNC_END(TRACE_ADVANCED, mTraceName.c_str(), 0);
  } else {
    P2_CAM_TRACE_ASYNC_END(TRACE_ADVANCED, "P2_MWFrame", mFrame->getFrameNo());
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::dispatchFrame(const ILog& log,
                             const std::shared_ptr<IPipelineFrame>& frame,
                             const IPipelineNode::NodeId_T& nodeID) {
  (void)log;
  TRACE_S_FUNC_ENTER(log);
  P2_CAM_TRACE_NAME(TRACE_ADVANCED, "P2:DispatchFrame");
  if (frame != NULL) {
    auto cb = frame->getPipelineNodeCallback();
    if (cb != NULL) {
      cb->onDispatchFrame(frame, nodeID);
    }
  }
  TRACE_S_FUNC_EXIT(log);
}

MVOID releaseStream(const ILog& log,
                    const IPipelineNode::NodeId_T& nodeID,
                    IStreamBufferSet& streamBufferSet,
                    const StreamIdSets& stream) {
  (void)log;
  TRACE_S_FUNC_ENTER(log);
  for (auto sID : stream.meta) {
    std::shared_ptr<IStreamBuffer> buffer =
        streamBufferSet.getMetaBuffer(sID, nodeID);
    if (buffer != NULL) {
      buffer->markUserStatus(nodeID, IUsersManager::UserStatus::RELEASE);
    }
  }
  for (auto sID : stream.image) {
    std::shared_ptr<IStreamBuffer> buffer =
        streamBufferSet.getImageBuffer(sID, nodeID);
    if (buffer != NULL) {
      buffer->markUserStatus(nodeID, IUsersManager::UserStatus::RELEASE);
    }
  }
  streamBufferSet.applyRelease(nodeID);
  TRACE_S_FUNC_EXIT(log);
}

MVOID MWFrame::releaseFrameStream(const ILog& log,
                                  const std::shared_ptr<IPipelineFrame>& frame,
                                  const IPipelineNode::NodeId_T& nodeID) {
  TRACE_S_FUNC_ENTER(log);
  StreamIdSets iStream, oStream;
  if (frame == NULL) {
    MY_S_LOGW(log, "invalid frame = NULL");
  } else if (0 != frame->queryNodeIOStreams(nodeID, &iStream, &oStream)) {
    MY_S_LOGW(log, "queryNodeIOStreams failed");
  } else {
    MY_S_LOGI(log, "Node%#" PRIxPTR " Flush FrameNo(%d)", nodeID,
              frame->getFrameNo());
    IStreamBufferSet& streamBufferSet = frame->getStreamBufferSet();
    releaseStream(log, nodeID, streamBufferSet, iStream);
    releaseStream(log, nodeID, streamBufferSet, oStream);
  }
  TRACE_S_FUNC_EXIT(log);
}

MVOID MWFrame::flushFrame(const ILog& log,
                          const std::shared_ptr<IPipelineFrame>& frame,
                          const IPipelineNode::NodeId_T& nodeID) {
  TRACE_S_FUNC_ENTER(log);
  if (frame == NULL) {
    MY_S_LOGW(log, "invalid frame = NULL");
  } else {
    MWFrame::releaseFrameStream(log, frame, nodeID);
    MWFrame::dispatchFrame(log, frame, nodeID);
  }
  TRACE_S_FUNC_EXIT(log);
}

MVOID MWFrame::releaseMeta(const std::shared_ptr<ReleaseToken>& releaseToken,
                           const std::shared_ptr<IMetaStreamBuffer>& stream,
                           IMetadata* meta) {
  ILog log = spToILog(releaseToken);
  TRACE_S_FUNC_ENTER(log, "name:%s",
                     (stream != NULL) ? stream->getName() : "??");
  if (releaseToken != NULL && stream != NULL && meta) {
    stream->unlock(releaseToken->mNodeName.c_str(), meta);
  }
  TRACE_S_FUNC_EXIT(log);
}

MVOID MWFrame::releaseMetaStream(
    const std::shared_ptr<ReleaseToken>& releaseToken,
    const std::shared_ptr<IMetaStreamBuffer>& stream,
    IO_DIR dir,
    IO_STATUS status) {
  ILog log = spToILog(releaseToken);
  TRACE_S_FUNC_ENTER(log, "name:%s, dir:0x%x, status:0x%x",
                     (stream != NULL) ? stream->getName() : "??", dir, status);
  if (releaseToken != NULL && stream != NULL &&
      stream->getStreamInfo() != NULL) {
    if (dir & IO_DIR_OUT) {
      stream->markStatus(toStreamBufferStatus(log, status));
    }
    StreamId_T streamID = stream->getStreamInfo()->getStreamId();
    releaseToken->update(streamID, ReleaseToken::STATE_RELEASING);
    stream->markUserStatus(releaseToken->mNodeID, toUserStatus(log, status));
  }
  TRACE_S_FUNC_EXIT(log);
}

MVOID MWFrame::releaseImage(
    const std::shared_ptr<ReleaseToken>& releaseToken,
    const std::vector<std::shared_ptr<mcam::IImageBuffer>>& images) {
  ILog log = spToILog(releaseToken);
  TRACE_S_FUNC_ENTER(log);
  if (releaseToken != NULL) {
    for (const std::shared_ptr<mcam::IImageBuffer>& buf : images) {
      if (buf != NULL) {
        buf->unlockBuf(releaseToken->mNodeName.c_str());
      }
    }
  }
  TRACE_S_FUNC_EXIT(log);
}

MVOID MWFrame::releaseImageHeap(
    const std::shared_ptr<ReleaseToken>& releaseToken,
    const std::shared_ptr<IImageStreamBuffer>& stream,
    const std::shared_ptr<mcam::IImageBufferHeap>& heap) {
  ILog log = spToILog(releaseToken);
  TRACE_S_FUNC_ENTER(log, "name:%s",
                     (stream != NULL) ? stream->getName() : "??");
  if (heap != NULL && releaseToken != NULL && stream != NULL) {
    stream->unlock(releaseToken->mNodeName.c_str(), heap);
  }
  TRACE_S_FUNC_EXIT(log);
}

MVOID MWFrame::releaseImageStream(
    const std::shared_ptr<ReleaseToken>& releaseToken,
    const std::shared_ptr<IImageStreamBuffer>& stream,
    IO_DIR dir,
    IO_STATUS status) {
  ILog log = spToILog(releaseToken);
  TRACE_S_FUNC_ENTER(log, "name:%s, dir:0x%x, status::0x%x",
                     (stream != NULL) ? stream->getName() : "??", dir, status);
  if (releaseToken != NULL && stream != NULL &&
      stream->getStreamInfo() != NULL) {
    if (dir & IO_DIR_OUT) {
      stream->markStatus(toStreamBufferStatus(log, status));
    }
    StreamId_T streamID = stream->getStreamInfo()->getStreamId();
    releaseToken->update(streamID, ReleaseToken::STATE_RELEASING);
    stream->markUserStatus(releaseToken->mNodeID, toUserStatus(log, status));
  }
  TRACE_S_FUNC_EXIT(log);
}

MUINT32 MWFrame::getMWFrameID() const {
  TRACE_S_FUNC_ENTER(mLog);
  MUINT32 id = 0;
  if (mFrame != NULL) {
    id = mFrame->getFrameNo();
  }
  TRACE_S_FUNC_EXIT(mLog);
  return id;
}

MUINT32 MWFrame::getMWFrameRequestID() const {
  TRACE_S_FUNC_ENTER(mLog);
  MUINT32 id = 0;
  if (mFrame != NULL) {
    id = mFrame->getRequestNo();
  }
  TRACE_S_FUNC_EXIT(mLog);
  return id;
}

MUINT32 MWFrame::getFrameID() const {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
  return mLog.getLogFrameID();
}

MVOID MWFrame::notifyRelease() {
  TRACE_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> lock(mMutex);
  if (!mBatchMode) {
    doRelease();
  } else {
    mDirty = MTRUE;
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::beginBatchRelease() {
  TRACE_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> lock(mMutex);
  ++mBatchMode;
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::endBatchRelease() {
  TRACE_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> lock(mMutex);
  --mBatchMode;
  if (!mBatchMode && mDirty) {
    doRelease();
    mDirty = MFALSE;
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::earlyDispatch() {
  TRACE_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> lock(mMutex);
  if (!mBatchMode && mDirty) {
    doRelease();
    mDirty = MFALSE;
  }
  if (!mIsEarlyDispatched) {
    mIsEarlyDispatched = MTRUE;
    dispatchFrame(mLog, mFrame, mNodeID);
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::notifyNextCapture(int requestCnt, MBOOL bSkipCheck) {
  TRACE_S_FUNC_ENTER(mLog);
  auto cb = mFrame->getPipelineNodeCallback();
  if (cb != NULL) {
    cb->onNextCapture(IPipelineNodeCallback::NextCapture{
        .requestNo = mFrame->getRequestNo(),
        .nodeId = mNodeID,
        .requestCnt = static_cast<uint32_t>(requestCnt),
        .skipCheck = static_cast<bool>(bSkipCheck),
    });
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::metaResultAvailable(IMetadata* partialMeta) {
  TRACE_S_FUNC_ENTER(mLog);
  auto cb = mFrame->getPipelineNodeCallback();
  if (cb != NULL) {
    const char* name = mNodeName.c_str();
    cb->onResultMetadataAvailable({
        .frame = mFrame,
        .resultMetadata = partialMeta,
        .nodeId = mNodeID,
        .callerName = (name != NULL) ? name : ""});
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MBOOL MWFrame::getInfoIOMapSet(IPipelineFrame::IOMaps& ioMap) {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MFALSE;
  ret = (0 == mFrame->queryNodeIOMaps(mNodeID, &ioMap));
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MVOID MWFrame::getTimestamp(
  MUINT32 sensorID, NSCam::Feature::P2Util::P1TSInfo& p1TSInfo) const {
  TRACE_S_FUNC_ENTER(mLog);
  std::vector<IPipelineFrame::Timestamp> times =
      mFrame->getTimestamps((int32_t)sensorID);
  std::vector<MINT64> outStart;
  outStart.reserve(times.size());
  p1TSInfo.mTSVector.reserve(times.size());
  for (const auto& t : times) {
    p1TSInfo.mTSVector.push_back(t.sensor);
    outStart.push_back(t.startOfFrame);
  }
  p1TSInfo.mFrameStartTS = (!outStart.empty()) ? outStart[0] : 0;
  p1TSInfo.mTS = (!p1TSInfo.mTSVector.empty()) ?
      p1TSInfo.mTSVector[0] : 0;
  TRACE_S_FUNC_EXIT(mLog);
}

std::shared_ptr<const IPipelineFrame::StreamInfoSet>
MWFrame::getStreamInfoSets() const {
  TRACE_S_FUNC_ENTER(mLog);
  auto ret = mFrame->getStreamInfoSets();
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

std::shared_ptr<IMetaStreamBuffer> MWFrame::acquireMetaStream(
    const StreamId_T& sID, MBOOL forceNull) {
  TRACE_S_FUNC_ENTER(mLog);
  std::shared_ptr<IMetaStreamBuffer> streamBuffer;
  IStreamBufferSet& bufferSet = mFrame->getStreamBufferSet();
  streamBuffer = bufferSet.getMetaBuffer(sID, mNodeID);
  if (!validateStream(sID, bufferSet, streamBuffer)) {
    streamBuffer = NULL;
  } else if (forceNull) {
    MY_S_LOGW(mLog, "stream buffer:%s force null", streamBuffer->getName());
    streamBuffer->markUserStatus(mNodeID, toUserStatus(mLog, IO_STATUS_OK));
    streamBuffer = NULL;
  } else if (mReleaseToken->mLogEnable) {
    auto sInfo = streamBuffer->getStreamInfo();
    if (sInfo != NULL) {
      const char* name = sInfo->getStreamName();
      mReleaseToken->registerStream(sID, name);
    } else {
      MY_S_LOGE(mLog, "error getStreamInfo return null");
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return streamBuffer;
}

std::shared_ptr<IImageStreamBuffer> MWFrame::acquireImageStream(
    const StreamId_T& sID, MBOOL forceNull) {
  TRACE_S_FUNC_ENTER(mLog);
  std::shared_ptr<IImageStreamBuffer> streamBuffer;
  IStreamBufferSet& bufferSet = mFrame->getStreamBufferSet();
  streamBuffer = bufferSet.getImageBuffer(sID, mNodeID);
  if (!validateStream(sID, bufferSet, streamBuffer)) {
    streamBuffer = NULL;
  } else if (forceNull) {
    MY_S_LOGW(mLog, "stream buffer:%s force null", streamBuffer->getName());
    streamBuffer->markStatus(STREAM_BUFFER_STATUS::WRITE_ERROR);
    streamBuffer->markUserStatus(mNodeID, toUserStatus(mLog, IO_STATUS_OK));
    streamBuffer = NULL;
  } else if (mReleaseToken->mLogEnable) {
    auto sInfo = streamBuffer->getStreamInfo();
    if (sInfo != NULL) {
      const char* name = sInfo->getStreamName();
      mReleaseToken->registerStream(sID, name);
    } else {
      MY_S_LOGE(mLog, "error getStreamInfo return null");
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return streamBuffer;
}

IMetadata* MWFrame::acquireMeta(
    const std::shared_ptr<IMetaStreamBuffer>& stream,
    IO_DIR dir) const {
  TRACE_S_FUNC_ENTER(mLog);
  IMetadata* meta = NULL;
  if (stream != NULL) {
    meta = (dir & IO_DIR_OUT) ? stream->tryWriteLock(mNodeName.c_str())
                              : stream->tryReadLock(mNodeName.c_str(), true);
    if (meta == NULL) {
      MY_S_LOGW(mLog, "(%s)metaStreamBuffer->tryLock() failed",
                stream->getName());
    } else if ((dir & IO_DIR_IN) &&
               stream->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
      stream->unlock(mNodeName.c_str(), meta);
      meta = NULL;
      mStreamMarkedErr = MTRUE;
      MY_S_LOGW(mLog, "metaStreamBuffer:%s tryLock success but has "
                "bad status:%u", stream->getName(), stream->getStatus());
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return meta;
}

std::shared_ptr<mcam::IImageBufferHeap> MWFrame::acquireImageHeap(
    const std::shared_ptr<IImageStreamBuffer>& stream,
    IO_DIR dir) const {
  TRACE_S_FUNC_ENTER(mLog);
  std::shared_ptr<mcam::IImageBufferHeap> heap;
  if (stream != NULL) {
    heap = (dir & IO_DIR_OUT) ? stream->tryWriteLock(mNodeName.c_str())
                              : stream->tryReadLock(mNodeName.c_str(), true);
    if (heap == NULL) {
      MY_S_LOGW(mLog, "(%s)imageStreamBuffer->tryLock() failed dir:0x%x",
                stream->getName(), dir);
    } else if ((dir & IO_DIR_IN) &&
               stream->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
      stream->unlock(mNodeName.c_str(), heap);
      heap = NULL;
      mStreamMarkedErr = MTRUE;
      MY_S_LOGW(mLog, "imageStreamBuffer:%s tryLock success but has "
                "bad status:%u", stream->getName(), stream->getStatus());
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return heap;
}

std::vector<std::shared_ptr<mcam::IImageBuffer>> MWFrame::acquireImage(
    const std::shared_ptr<IImageStreamBuffer>& stream,
    const std::shared_ptr<mcam::IImageBufferHeap>& heap,
    const NSCam::ImageBufferInfo& blobInfo,
    IO_DIR dir,
    MBOOL needSWRW,
    MBOOL isOpaque) const {
  TRACE_S_FUNC_ENTER(mLog);
  std::vector<std::shared_ptr<mcam::IImageBuffer>> images;
  if (stream != NULL && heap != NULL) {
    MBOOL isBlob = (heap->getImgFormat() == NSCam::eImgFmt_BLOB);
    if (isOpaque) {
      createOpaqueImages(heap, images);
    } else if (isBlob) {
      createBlobImages(heap, blobInfo, images);
    } else {
      createNormalImages(heap, images);
    }

    if (images.size() == 0 || images[0] == NULL) {
      MY_S_LOGW(mLog,
                "(%s) heap->createImageBuffer() failed isOpaque:%d isBlob:%d "
                "count:%zu",
                stream->getName(), isOpaque, isBlob, images.size());
    }

    MUINT32 usage = stream->queryGroupUsage(mNodeID);
    if (needSWRW && (dir & IO_DIR_OUT)) {
      usage |= mcam::eBUFFER_USAGE_SW_MASK;
    }
    for (std::shared_ptr<mcam::IImageBuffer>& buf : images) {
      if (buf != NULL) {
        if (mNeedRefineBufferUsage) {
            usage = refineBufferUsage(buf, usage, needSWRW);
        }
        if (!buf->lockBuf(mNodeName.c_str(), usage)) {
          MY_S_LOGW(mLog, "(%s) image buffer lock usage(0x%x) failed",
                    stream->getName(), usage);
          // releaseImage(stream, buf);
          buf = NULL;
        }
      }
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return images;
}

MVOID MWFrame::preReleaseMetaStream(
    const std::shared_ptr<IMetaStreamBuffer>& stream,
    IO_DIR dir) {
  (void)dir;
  TRACE_S_FUNC_ENTER(mLog, "name:%s, dir:0x%x",
                     (stream != NULL) ? stream->getName() : "??", dir);
  if (stream != NULL) {
    auto sInfo = stream->getStreamInfo();
    if (sInfo != NULL) {
      StreamId_T streamID = sInfo->getStreamId();
      if (streamID == NSCam::eSTREAMID_META_APP_DYNAMIC_02_CAP) {
        // in pre-release flow, we only need to mark appOutStreaming as ERROR
        TRACE_S_FUNC(mLog,
                     "force mark stream, eSTREAMID_META_APP_DYNAMIC_02_CAP, "
                     "status as ERROR ");
        stream->markStatus(STREAM_BUFFER_STATUS::ERROR);
      }
      mReleaseToken->update(streamID, ReleaseToken::STATE_PRERELEASED);
      stream->markUserStatus(mNodeID, IUsersManager::UserStatus::PRE_RELEASE);
      mIsPreRelease = MTRUE;
    } else {
      MY_S_LOGE(mLog, "error getStreamInfo return null");
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::preReleaseImageStream(
    const std::shared_ptr<IImageStreamBuffer>& stream,
    IO_DIR dir) {
  (void)dir;
  TRACE_S_FUNC_ENTER(mLog, "name:%s, dir:0x%x",
                     (stream != NULL) ? stream->getName() : "??", dir);
  MY_S_LOGD(mLog, "preReleaseImageStream +");
  if (stream != NULL) {
    const StreamId_T streamID = stream->getStreamInfo()->getStreamId();
    MY_S_LOGD(mLog, "Stream Name:%s, StreamID: 0x%09" PRIx64 "",
      stream->getName(), streamID);
    mReleaseToken->update(streamID, ReleaseToken::STATE_PRERELEASED);
    stream->markUserStatus(mNodeID, IUsersManager::UserStatus::PRE_RELEASE);
    mIsPreRelease = MTRUE;
  }
  MY_S_LOGD(mLog, "preReleaseImageStream -");
  TRACE_S_FUNC_EXIT(mLog);
}

std::shared_ptr<MWFrame::ReleaseToken> MWFrame::getReleaseToken() {
  return mReleaseToken;
}

MBOOL MWFrame::hasStreamMarkedErr() {
  return mStreamMarkedErr;
}

MBOOL MWFrame::isPipelineFlush() {
  MBOOL isFlush = MFALSE;
  auto cb = mFrame->getPipelineNodeCallback();
  if (cb != NULL) {
    isFlush = cb->isNeedToFlush();
  }
  MY_S_LOGD(mLog, "isFlush: %d", isFlush);
  return isFlush;
}

MVOID MWFrame::print(const ILog& log,
                     const std::shared_ptr<IMetaStreamInfo>& info,
                     StreamId_T id,
                     unsigned s,
                     unsigned i,
                     const char* io) {
  const char* name = "NA";
  if (info != NULL) {
    name = info->getStreamName();
  }
  MY_S_LOGD(log, "StreamInfo: metaSet[%d].%s[%d: 0x%09" PRIx64 "] %s", s, io, i,
            id, name);
}

MVOID MWFrame::print(const ILog& log,
                     const std::shared_ptr<IImageStreamInfo>& info,
                     StreamId_T id,
                     unsigned s,
                     unsigned i,
                     const char* io) {
  const char* name = "NA";
  MINT physicalID = -1;
  MINT imgFmt = 0;
  MSize imgSize;
  if (info != NULL) {
    name = info->getStreamName();
    imgFmt = info->getImgFormat();
    imgSize = info->getImgSize();
    physicalID = info->getPhysicalCameraId();
  }
  MY_S_LOGD(log,
            "StreamInfo: imgSet[%d].%s[%d: 0x%09" PRIx64
            "] %s (%dx%d) (fmt:0x%08x) phy(%d)",
            s, io, i, id, name, imgSize.w, imgSize.h, imgFmt, physicalID);
}

MVOID MWFrame::print(const ILog& log,
                     const IPipelineFrame::IOMaps& ioMap,
                     const IPipelineFrame::StreamInfoSet& streams) {
  const auto& imgs = ioMap.image;
  const auto& metas = ioMap.meta;

  for (unsigned i = 0, size = imgs.size(); i < size; ++i) {
    unsigned in = 0, out = 0;
    for (auto streamId : imgs[i].in) {
      auto it = streams.image.find(streamId);
      if (it == streams.image.end() || it->second == nullptr)
        continue;
      print(log, it->second, it->first, i, in++, "in");
    }
    for (auto streamId : imgs[i].out) {
      auto it = streams.image.find(streamId);
      if (it == streams.image.end() || it->second == nullptr)
        continue;
      print(log, it->second, it->first, i, out++, "out");
    }
  }

  for (unsigned i = 0, size = metas.size(); i < size; ++i) {
    unsigned in = 0, out = 0;
    for (auto streamId : metas[i].in) {
      auto it = streams.meta.find(streamId);
      if (it == streams.meta.end() || it->second == nullptr)
        continue;
      print(log, it->second, it->first, i, in++, "in");
    }
    for (auto streamId : metas[i].out) {
      auto it = streams.meta.find(streamId);
      if (it == streams.meta.end() || it->second == nullptr)
        continue;
      print(log, it->second, it->first, i, out++, "out");
    }
  }
}

MVOID MWFrame::createOpaqueImages(
    const std::shared_ptr<mcam::IImageBufferHeap>& heap,
    std::vector<std::shared_ptr<mcam::IImageBuffer>>& images) const {
  TRACE_S_FUNC_ENTER(mLog);
  std::shared_ptr<mcam::IImageBuffer> image;
  heap->lockBuf(mNodeName.c_str());
  OpaqueReprocUtil::getImageBufferFromHeap(heap, image);
  heap->unlockBuf(mNodeName.c_str());
  images.push_back(image);
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::createBlobImages(
    const std::shared_ptr<mcam::IImageBufferHeap>& heap,
    const NSCam::ImageBufferInfo& blobInfo,
    std::vector<std::shared_ptr<mcam::IImageBuffer>>& images) const {
  TRACE_S_FUNC_ENTER(mLog);
  std::vector<std::shared_ptr<mcam::IImageBuffer>> ptrs;
  ptrs = heap->createImageBuffers_FromBlobHeap(blobInfo, mNodeName.c_str());
  size_t size = ptrs.size();
  images.resize(size);
  for (size_t i = 0; i < size; ++i) {
    images[i] = ptrs[i];
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::createNormalImages(
    const std::shared_ptr<mcam::IImageBufferHeap>& heap,
    std::vector<std::shared_ptr<mcam::IImageBuffer>>& images) const {
  TRACE_S_FUNC_ENTER(mLog);
  images.push_back(heap->createImageBuffer());
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID MWFrame::doRelease() {
  TRACE_S_FUNC_ENTER(mLog);
  P2_CAM_TRACE_NAME(TRACE_ADVANCED, "P2:ApplyRelease");
  if (mReleaseToken->mLogEnable) {
    LogString str;
    mReleaseToken->refreshStreamStatus(str);
    MY_S_LOGDC(mLog, "%s", str.c_str());
  }
  if (mIsPreRelease) {
    mFrame->getStreamBufferSet().applyPreRelease(mNodeID);
  } else {
    mFrame->getStreamBufferSet().applyRelease(mNodeID);
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MBOOL MWFrame::validateStream(const StreamId_T& sID,
                              IStreamBufferSet& bufferSet,
                              const std::shared_ptr<IStreamBuffer>& stream,
                              MBOOL acquire) const {
  TRACE_S_FUNC_ENTER(mLog);
  MBOOL ret = MTRUE;
  if (stream == NULL) {
    MY_S_LOGW(mLog, "stream [0x%09" PRIx64 "] getStreamBuffer() failed", sID);
    ret = MFALSE;
  } else {
    if (acquire) {
      bufferSet.markUserStatus(sID, mNodeID,
                               IUsersManager::UserStatus::ACQUIRE);
    }
    if (stream->hasStatus(STREAM_BUFFER_STATUS::ERROR)) {
      MY_S_LOGW(mLog, "stream buffer:%s bad status:%u", stream->getName(),
                stream->getStatus());
      bufferSet.markUserStatus(sID, mNodeID,
                               IUsersManager::UserStatus::RELEASE);
      mStreamMarkedErr = MTRUE;
      ret = MFALSE;
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
  return ret;
}

MUINT32 MWFrame::refineBufferUsage(
  const std::shared_ptr<mcam::IImageBuffer>& buf,
  MUINT32 usage,
  MBOOL needSWRW) {
    MBOOL isUFO =
        isHalUfbcFormat(static_cast<NSCam::EImageFormat>(buf->getImgFormat()));

    MBOOL needVA = isUFO || needSWRW;
    return needVA ? usage : usage &= (~mcam::eBUFFER_USAGE_SW_MASK);
}

MUINT32 MWFrame::toStreamBufferStatus(const ILog& log, IO_STATUS status) {
  TRACE_S_FUNC_ENTER(log);
  TRACE_S_FUNC_EXIT(log);
  return (status == IO_STATUS_OK) ? STREAM_BUFFER_STATUS::WRITE_OK
                                  : STREAM_BUFFER_STATUS::WRITE_ERROR;
}

MUINT32 MWFrame::toUserStatus(const ILog& log, IO_STATUS status) {
  TRACE_S_FUNC_ENTER(log);
  MUINT32 userStatus = IUsersManager::UserStatus::RELEASE;
  userStatus |=
      (status == IO_STATUS_INVALID) ? 0 : IUsersManager::UserStatus::USED;
  TRACE_S_FUNC_EXIT(log);
  return userStatus;
}

}  // namespace P2
