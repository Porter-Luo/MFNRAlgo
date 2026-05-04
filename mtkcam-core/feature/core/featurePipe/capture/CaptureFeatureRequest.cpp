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

#include "featurePipe/capture/CaptureFeatureRequest.h"
//
#include <algorithm>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>
//
#include "mtkcam-core/feature/DualCam/DualCam.Common.h"
#include "mtkcam-interfaces/utils/std/LogTool.h"
#include "mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileReadRule.h"
//
#include "CaptureFeature_ISPUsage.h"
//
#define PIPE_CLASS_TAG "Request"
#define PIPE_TRACE TRACE_CAPTURE_FEATURE_DATA
#include "featurePipe/core/include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

using NSCam::Utils::ULog::ULogPrinter;
using NSCam::Utils::ULog::DetailsType;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

namespace {
  static int32_t isUTDumpEnable = NSCam::Utils::Properties::property_get_int32(
     "vendor.debug.camera.capture.dumpUTInput", 0);

  inline bool isMfnrMetaTraceEnabled() {
    return NSCam::Utils::Properties::property_get_int32(
               "vendor.debug.mfnralgo.trace_meta", 0) > 0;
  }

  const char* TraceMetadataID2Name(MetadataID_T metaId) {
    switch (metaId) {
      case MID_MAN_IN_P1_DYNAMIC:
        return "MID_MAN_IN_P1_DYNAMIC";
      case MID_MAN_IN_HAL:
        return "MID_MAN_IN_HAL";
      case MID_MAN_IN_APP:
        return "MID_MAN_IN_APP";
      case MID_MAN_OUT_APP:
        return "MID_MAN_OUT_APP";
      case MID_MAN_OUT_HAL:
        return "MID_MAN_OUT_HAL";
      case MID_SUB_IN_P1_DYNAMIC:
        return "MID_SUB_IN_P1_DYNAMIC";
      case MID_SUB_IN_HAL:
        return "MID_SUB_IN_HAL";
      case MID_SUB_OUT_APP:
        return "MID_SUB_OUT_APP";
      case MID_SUB_OUT_HAL:
        return "MID_SUB_OUT_HAL";
      default:
        return "UNKNOWN";
    }
  }
}

CaptureFeatureRequest::CaptureFeatureRequest()
    : mSensorIndex(-1),
      mSensorIndex2(-1),
      mMasterIndex(-1),
      mIsPhysical(MFALSE),
      mNeedWaitBss(MFALSE) {
  clear();
  mLogLevel = ::NSCam::Utils::Properties::property_get_int32(
      CAPTURE_PIPE_LOGGING_PROPERTY, 0);
}

CaptureFeatureRequest::~CaptureFeatureRequest() {}

MVOID CaptureFeatureRequest::addBuffer(
    BufferID_T bufId,
    std::shared_ptr<BufferHandle> pBufHandle) {
  BufferItem item;
// acquire when addBuffer
#define BUFFER_DESC(buf, type, crossable) \
  case buf:                               \
    pBufHandle->acquire();                \
    item.mTypeId = type;                  \
    item.mCrossable = crossable;          \
    item.mCreated = MTRUE;                \
    item.mpHandle = pBufHandle;           \
    break;

  switch (bufId) {
    BUFFER_DESC(BID_MAN_IN_FULL, TID_MAN_FULL_RAW, MTRUE);
    BUFFER_DESC(BID_MAN_IN_FULL_ME, TID_MAN_FULL_RAW_ME, MTRUE);
    BUFFER_DESC(BID_MAN_IN_FULL_SE, TID_MAN_FULL_RAW_SE, MTRUE);
    BUFFER_DESC(BID_MAN_IN_YUV, TID_MAN_FULL_YUV, MTRUE);
    BUFFER_DESC(BID_MAN_IN_CAP_YUV, TID_MAN_CAP_YUV, MTRUE);
    BUFFER_DESC(BID_MAN_IN_CAMSV_QBIN_RAW, TID_MAN_CAMSV_QBIN_RAW, MTRUE);
    BUFFER_DESC(BID_MAN_IN_RSZ, TID_MAN_RSZ_YUV, MTRUE);
    BUFFER_DESC(BID_MAN_OUT_YUV00, TID_MAN_CROP1_YUV, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_YUV01, TID_MAN_CROP2_YUV, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_YUV02, TID_MAN_CROP3_YUV, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_JPEG, TID_JPEG, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_THUMBNAIL, TID_THUMBNAIL, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_AISEG_MAP_YUV, TID_AISEG_MAP_YUV, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_ENC_JPEG, TID_ENC_JPEG, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_POSTVIEW, TID_POSTVIEW, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_CLEAN, TID_MAN_CLEAN, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_DEPTH, TID_MAN_DEPTH, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_BOKEH, TID_MAN_BOKEH, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_RAW, TID_MAN_FULL_RAW, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_RAW_ME, TID_MAN_FULL_RAW_ME, MFALSE);
    BUFFER_DESC(BID_MAN_OUT_RAW_SE, TID_MAN_FULL_RAW_SE, MFALSE);
    BUFFER_DESC(BID_SUB_IN_FULL, TID_SUB_FULL_RAW, MTRUE);
    BUFFER_DESC(BID_SUB_IN_FULL_ME, TID_SUB_FULL_RAW_ME, MTRUE);
    BUFFER_DESC(BID_SUB_IN_FULL_SE, TID_SUB_FULL_RAW_SE, MTRUE);
    BUFFER_DESC(BID_SUB_IN_RSZ, TID_SUB_RSZ_YUV, MTRUE);
    BUFFER_DESC(BID_SUB_IN_CAP_YUV, TID_SUB_CAP_YUV, MTRUE);

    case BID_SUB_OUT_YUV00:
    case BID_SUB_OUT_YUV01:
      MY_LOGE("unsupport buffer id: %d", bufId);
      return;
    default:
      MY_LOGE("unknown buffer id: %d", bufId);
      return;
  }

#undef BUFFER_DESC

  mBufferItems.insert(std::make_pair(bufId, item));

  if (isUTDumpEnable > 0) {
    if ((bufId == BID_MAN_IN_FULL) || (bufId == BID_MAN_IN_CAP_YUV)) {
      const int sensorId = getMainSensorIndex();
      UTDump::DumpImageBuffer(pBufHandle->native(), sensorId);
    }
  }
}

std::shared_ptr<BufferHandle> CaptureFeatureRequest::getBuffer(
    BufferID_T bufId) {
  std::shared_ptr<BufferHandle> pBuffer;

  // get input buffers from cross request
  auto pCrossRequest = mpCrossRequest.lock();
  if (pCrossRequest != NULL) {
    pCrossRequest->mBufferMutex.lock();

    auto& rBufferItems = pCrossRequest->mBufferItems;
    if (rBufferItems.count(bufId) > 0 && rBufferItems[bufId].mCrossable) {
      auto& rItem = rBufferItems[bufId];
      pBuffer = rItem.mpHandle;
      pCrossRequest->mBufferMutex.unlock();

      return pBuffer;
    } else {
      pCrossRequest->mBufferMutex.unlock();
    }
  }

  {
    mBufferMutex.lock();
    if (mBufferItems.count(bufId) <= 0) {
      mBufferMutex.unlock();
      return NULL;
    }

    auto& rItem = mBufferItems[bufId];
    pBuffer = rItem.mpHandle;
    mBufferMutex.unlock();
  }

  return pBuffer;
}

MVOID CaptureFeatureRequest::setCrossRequest(
    std::shared_ptr<CaptureFeatureRequest> pRequest) {
  mpCrossRequest = pRequest;
}

std::shared_ptr<CaptureFeatureRequest>
CaptureFeatureRequest::getCrossRequest() {
  return mpCrossRequest.lock();
}

MVOID CaptureFeatureRequest::setDelayInference(std::function<void()>& func) {
  std::lock_guard<std::mutex> lock(mInferMutex);
  mInferFunction = move(func);
}

MBOOL CaptureFeatureRequest::hasDelayInference() {
  std::lock_guard<std::mutex> lock(mInferMutex);
  return mInferFunction != NULL;
}

MVOID CaptureFeatureRequest::startInference() {
  if (hasDelayInference()) {
    std::lock_guard<std::mutex> lock(mInferMutex);
    mInferFunction();
    mInferFunction = NULL;
    mInferCond.notify_one();
  }
}

MVOID CaptureFeatureRequest::waitInference() {
  std::unique_lock<std::mutex> lock(mInferMutex);
  if (mInferFunction != NULL) {
    MY_LOGI("wait+");
    mInferCond.wait(lock);
    MY_LOGI("wait-");
  }
}

MVOID CaptureFeatureRequest::addBufferItem(BufferID_T bufId,
                                           TypeID_T typeId,
                                           MSize& size,
                                           Format_T fmt,
                                           MSize& align) {
  BufferItem item;
  item.mTypeId = typeId;
  item.mCreated = MFALSE;
  item.mSize = size;
  item.mFormat = fmt;
  item.mAlign = align;
  mBufferItems.insert(std::make_pair(bufId, item));
}

MVOID CaptureFeatureRequest::addMetadata(
    MetadataID_T metaId,
    std::shared_ptr<MetadataHandle> pMetaHandle) {
  MetadataItem item;

  switch (metaId) {
    case MID_MAN_IN_P1_DYNAMIC:
    case MID_MAN_IN_APP:
    case MID_MAN_IN_HAL:
    case MID_SUB_IN_P1_DYNAMIC:
    case MID_SUB_IN_HAL:
      item.mCrossable = MTRUE;
      break;

    case MID_MAN_OUT_APP:
    case MID_MAN_OUT_HAL:
    case MID_SUB_OUT_APP:
    case MID_SUB_OUT_HAL:
      break;

    default:
      MY_LOGE("unknown metadata id: %d", metaId);
      return;
  }
  // acquire the meta
  pMetaHandle->acquire();
  item.mpHandle = pMetaHandle;
  mMetadataItems.insert(std::make_pair(metaId, item));

  if (isMfnrMetaTraceEnabled()) {
    MY_LOGI("[MFNRMetaReq] addMetadata [R/F Num: %d/%d] metaId(%d:%s) crossable(%d) "
            "handle(%p) native(%p)",
            getRequestNo(), getFrameNo(MFALSE), metaId, TraceMetadataID2Name(metaId),
            item.mCrossable ? 1 : 0, pMetaHandle.get(),
            pMetaHandle ? pMetaHandle->native() : nullptr);
  }

  if (isUTDumpEnable > 0) {
    auto MetaID2Name = [](MetadataID_T metaId) -> const char* {
      switch (metaId) {
        case MID_MAN_IN_P1_DYNAMIC:
          return "inP1App";
        case MID_MAN_IN_HAL:
          return "inP1Hal";
        case MID_MAN_IN_APP:
          return "inApp";
        default:
          return "";
      }
    };

    if ((metaId == MID_MAN_IN_P1_DYNAMIC) || (metaId == MID_MAN_IN_APP) ||
        (metaId == MID_MAN_IN_HAL)) {
      UTDump::DumpMetaBin(pMetaHandle->native(), MetaID2Name(metaId));
    }
  }
}

std::shared_ptr<MetadataHandle> CaptureFeatureRequest::getMetadata(
    MetadataID_T metaId) {
  std::shared_ptr<MetadataHandle> pMetadata;

  auto pCrossRequest = mpCrossRequest.lock();
  if (pCrossRequest != NULL) {
    std::lock_guard<std::mutex> lock(pCrossRequest->mMetadataMutex);

    auto& rMetadataItems = pCrossRequest->mMetadataItems;
    if (rMetadataItems.count(metaId) > 0 && rMetadataItems[metaId].mCrossable) {
      auto& rItem = rMetadataItems[metaId];
      pMetadata = rItem.mpHandle;
      if (isMfnrMetaTraceEnabled()) {
        MY_LOGI("[MFNRMetaReq] getMetadata [R/F Num: %d/%d] metaId(%d:%s) source(cross) "
                "crossable(%d) handle(%p)",
                getRequestNo(), getFrameNo(MFALSE), metaId,
                TraceMetadataID2Name(metaId), rItem.mCrossable ? 1 : 0,
                pMetadata.get());
      }
      return pMetadata;
    }
  }

  {
    std::lock_guard<std::mutex> lock(mMetadataMutex);
    if (mMetadataItems.count(metaId) <= 0) {
      if (isMfnrMetaTraceEnabled()) {
        MY_LOGI("[MFNRMetaReq] getMetadata [R/F Num: %d/%d] metaId(%d:%s) source(local) "
                "handle(null)",
                getRequestNo(), getFrameNo(MFALSE), metaId,
                TraceMetadataID2Name(metaId));
      }
      return NULL;
    }

    auto& rItem = mMetadataItems[metaId];
    pMetadata = rItem.mpHandle;
    if (isMfnrMetaTraceEnabled()) {
      MY_LOGI("[MFNRMetaReq] getMetadata [R/F Num: %d/%d] metaId(%d:%s) source(local) "
              "crossable(%d) handle(%p)",
              getRequestNo(), getFrameNo(MFALSE), metaId,
              TraceMetadataID2Name(metaId), rItem.mCrossable ? 1 : 0,
              pMetadata.get());
    }
  }

  return pMetadata;
}

MVOID CaptureFeatureRequest::addParameter(ParameterID_T paramId, MINT32 value) {
  auto pCrossRequest = mpCrossRequest.lock();
  if (pCrossRequest != NULL) {
    std::unique_lock<std::shared_mutex> lock(pCrossRequest->mParamRWLock);
    pCrossRequest->mParameter[paramId] = value;
  } else {
    std::unique_lock<std::shared_mutex> lock(mParamRWLock);
    mParameter[paramId] = value;
  }
}

MVOID CaptureFeatureRequest::deleteParameter(ParameterID_T paramId) {
  auto pCrossRequest = mpCrossRequest.lock();
  if (pCrossRequest != NULL) {
    std::unique_lock<std::shared_mutex> lock(pCrossRequest->mParamRWLock);
    pCrossRequest->mParameter[paramId] = -1;
  } else {
    std::unique_lock<std::shared_mutex> lock(mParamRWLock);
    mParameter[paramId] = -1;
  }
}

MINT32 CaptureFeatureRequest::getParameter(ParameterID_T paramId,
                                           MBOOL isGetCross) {
  auto pCrossRequest = mpCrossRequest.lock();
  if (pCrossRequest != NULL && isGetCross) {
    std::shared_lock<std::shared_mutex> lock(pCrossRequest->mParamRWLock);
    return pCrossRequest->mParameter[paramId];
  } else {
    std::shared_lock<std::shared_mutex> lock(mParamRWLock);
    return mParameter[paramId];
  }
}

MBOOL CaptureFeatureRequest::hasParameter(ParameterID_T paramId) {
  return getParameter(paramId) >= 0;
}

MINT32 CaptureFeatureRequest::getRequestNo() {
  return getParameter(PID_REQUEST_NUM);
}

MINT32 CaptureFeatureRequest::getFrameNo(MBOOL isGetCross) {
  return getParameter(PID_FRAME_NUM, isGetCross);
}

MBOOL CaptureFeatureRequest::detachResourceItems() {
  MBOOL bStatus = !isCancelled();
  {
    std::lock_guard<std::mutex> lock(mBufferMutex);
    for (auto& buf : mBufferItems) {
      auto& rLocalItem = buf.second;
      if (rLocalItem.mpHandle != NULL) {
        MY_LOGW(
            "[R/F Num: %d/%d] The bufferId(%d) hasn't been released. "
            "mReference(%d)",
            getRequestNo(), getFrameNo(), buf.first, rLocalItem.mReference);

        std::shared_ptr<BufferHandle> pBuffer = rLocalItem.mpHandle;
        pBuffer->release(bStatus);
        rLocalItem.mpHandle = NULL;
      }
    }
  }
  {
    std::lock_guard<std::mutex> lock(mMetadataMutex);
    for (auto& meta : mMetadataItems) {
      auto& rLocalItem = meta.second;
      if (rLocalItem.mpHandle != NULL) {
        MY_LOGW(
            "[R/F Num: %d/%d] The MetadataId(%d) hasn't been released. "
            "mReference(%d)",
            getRequestNo(), getFrameNo(), meta.first, rLocalItem.mReference);

        std::shared_ptr<MetadataHandle> pHandle = rLocalItem.mpHandle;
        pHandle->release(bStatus);
        rLocalItem.mpHandle = NULL;
      }
    }
  }
  return MTRUE;
}

MBOOL CaptureFeatureRequest::isSingleFrame() {
  if (getParameter(PID_FRAME_COUNT) < 2)
    return MTRUE;
  else if (this->isUnderBSS() && this->getBSSFrameCount() < 2)
    return MTRUE;

  return MFALSE;
}

MBOOL CaptureFeatureRequest::isPhysicalStream() {
  return mIsPhysical;
}

MBOOL CaptureFeatureRequest::isMasterIndex(MINT32 sensorIndex) {
  return (mMasterIndex == sensorIndex);
}

MBOOL CaptureFeatureRequest::isPipelineFirstFrame() {
  return (getPipelineFrameIndex() == 0);
}

MBOOL CaptureFeatureRequest::isPipelineLastFrame() {
  return (getPipelineFrameCount() == (getPipelineFrameIndex() + 1));
}

MUINT32 CaptureFeatureRequest::getPipelineFrameCount() {
  auto count = getParameter(PID_FRAME_COUNT);
  if (count < 2)
    return 1;
  return count;
}

MINT32 CaptureFeatureRequest::getPipelineFrameIndex() {
  auto index = getParameter(PID_FRAME_INDEX);
  if (index < 0)
    return 0;
  return index;
}

MINT32 CaptureFeatureRequest::getMainSensorIndex() {
  return mSensorIndex;
}

MINT32 CaptureFeatureRequest::getSubSensorIndex() {
  return mSensorIndex2;
}

mcam::Dataspace CaptureFeatureRequest::getColorSpace() {
  return mColorSpace;
}

MBOOL CaptureFeatureRequest::isUnderBSS() {
  if (hasParameter(PID_BSS_REQ_STATE) &&
      getParameter(PID_BSS_REQ_STATE) != BSS_STATE_NOT_BSS_REQ)
    return MTRUE;
  else
    return MFALSE;
}

MBOOL CaptureFeatureRequest::isBypassBSS() {
  if (hasParameter(PID_BSS_REQ_STATE) &&
      getParameter(PID_BSS_REQ_STATE) == BSS_STATE_BYPASS_BSS)
    return MTRUE;
  else
    return MFALSE;
}

MBOOL CaptureFeatureRequest::isBSSFirstFrame() {
  return (getBSSFrameIndex() == 0);
}

MBOOL CaptureFeatureRequest::isBSSLastFrame() {
  return (getBSSFrameCount() == (getBSSFrameIndex() + 1));
}

MUINT32 CaptureFeatureRequest::getBSSFrameCount() {
  auto frameCount = getParameter(PID_FRAME_COUNT);

  if (frameCount < 2)
    return 1;

  auto count = getParameter(PID_BSS_BYPASSED_COUNT);
  MINT32 bypassBSS = (count > 0) ? count : 0;
  count = getParameter(PID_DROPPED_COUNT);
  MINT32 dropCount = (count > 0) ? count : 0;

  return frameCount - bypassBSS - dropCount;
}

MINT32 CaptureFeatureRequest::getBSSFrameIndex() {
  auto index = getParameter(PID_BSS_ORDER);
  if (index >= 0)
    return index;
  else
    return -1;
}

MBOOL CaptureFeatureRequest::isActiveFirstFrame() {
  if (!this->isUnderBSS())
    return this->isPipelineFirstFrame();
  else
    return this->isBSSFirstFrame();
}

MBOOL CaptureFeatureRequest::isActiveLastFrame() {
  if (!this->isUnderBSS())
    return this->isPipelineLastFrame();
  else
    return this->isBSSLastFrame();
}

MUINT32 CaptureFeatureRequest::getActiveFrameCount() {
  if (!this->isUnderBSS())
    return this->getPipelineFrameCount();
  else
    return this->getBSSFrameCount();
}

MINT32 CaptureFeatureRequest::getActiveFrameIndex() {
  if (!this->isUnderBSS())
    return this->getPipelineFrameIndex();
  else
    return this->getBSSFrameIndex();
}

MBOOL CaptureFeatureRequest::isMainFrame() {
  if (this->getActiveFrameIndex() == 0)
    return MTRUE;
  else
    return MFALSE;
}

MBOOL CaptureFeatureRequest::isDropFrame() {
  if (this->hasParameter(PID_DROPPED_FRAME) &&
      this->getParameter(PID_DROPPED_FRAME) == 1)
    return MTRUE;
  else
    return MFALSE;
}

MVOID CaptureFeatureRequest::addPath(PathID_T pathId) {
  MY_LOGD_IF(mLogLevel, "add Path=%d %s", pathId, PathID2Name(pathId));
  NodeID_T srcNodeId;
  NodeID_T dstNodeId;
  MBOOL ret = GetPath(pathId, srcNodeId, dstNodeId);
  if (!ret) {
    MY_LOGD("Can not find the path: %d", pathId);
    return;
  }

  MY_LOGD_IF(mLogLevel, "addPath src=%s  dst=%s", NodeID2Name(srcNodeId),
             NodeID2Name(dstNodeId));

  mNodePath[srcNodeId][dstNodeId] = pathId;

  mPathToDo.set(pathId);
  mNodeToDo.set(dstNodeId);
}

MVOID CaptureFeatureRequest::lock() {
  mRequestMutex.lock();
}

MVOID CaptureFeatureRequest::unlock() {
  mRequestMutex.unlock();
}

MVOID CaptureFeatureRequest::finishPath_Locked(PathID_T pathId) {
  mPathToDo.reset(pathId);
}

MVOID CaptureFeatureRequest::finishNode_Locked(NodeID_T nodeId) {
  mNodeToDo.reset(nodeId);
}

MBOOL CaptureFeatureRequest::isFinished_Locked() {
  return mPathToDo.none() && mNodeToDo.none();
}

MBOOL CaptureFeatureRequest::isReadyFor(NodeID_T nodeId) {
  for (NodeID_T i = 0; i < NUM_OF_NODE; i++) {
    if (mNodePath[i][nodeId] == NULL_PATH)
      continue;

    PathID_T pathId = FindPath(i, nodeId);
    if (pathId == NULL_PATH)
      continue;

    if (mPathToDo.test(pathId))
      return MFALSE;
  }

  return MTRUE;
}

MBOOL CaptureFeatureRequest::isCancelled() {
  return (hasParameter(PID_ABORTED) && !hasParameter(PID_RESTORED)) ||
         hasParameter(PID_FAILURE) || hasParameter(PID_DROPPED_FRAME);
}

std::vector<NodeID_T> CaptureFeatureRequest::getPreviousNodes(NodeID_T nodeId) {
  std::vector<NodeID_T> vec;
  for (int i = 0; i < NUM_OF_NODE; i++) {
    if (mNodePath[i][nodeId] != NULL_PATH) {
      vec.push_back(i);
    }
  }
  return vec;
}

std::vector<NodeID_T> CaptureFeatureRequest::getNextNodes(NodeID_T nodeId) {
  std::vector<NodeID_T> vec;
  for (int i = 0; i < NUM_OF_NODE; i++) {
    if (mNodePath[nodeId][i] != NULL_PATH) {
      vec.push_back(i);
    }
  }
  return vec;
}

std::string CaptureFeatureRequest::getFeatureString() {
  std::string strFeature = "";
  for (FeatureID_T featId = 0; featId < NUM_OF_FEATURE; featId++) {
    if (mFeatures.test(featId)) {
      if (strFeature.length() > 0) {
        strFeature += "/";
      }
      strFeature += (FeatID2Name(featId) ? FeatID2Name(featId) : "");
    }
  }
  return strFeature;
}

MVOID CaptureFeatureRequest::addFeature(FeatureID_T fid) {
  mFeatures.set(fid);
}

MBOOL CaptureFeatureRequest::hasFeature(FeatureID_T fid) {
  return mFeatures.test(fid);
}

MBOOL CaptureFeatureRequest::isFeatureSupportSub(FeatureID_T fid) {
  return mFeaturesSupportSub.test(fid);
}

MVOID CaptureFeatureRequest::removeFeature(FeatureID_T fid) {
  mFeatures.reset(fid);
}

MVOID CaptureFeatureRequest::setSensorIndex(MINT32 masterIndex,
                                            MINT32 sensorIndex,
                                            MINT32 sensorIndex2) {
  TRACE_FUNC_ENTER();
  this->mMasterIndex = masterIndex;
  this->mSensorIndex = sensorIndex;
  this->mSensorIndex2 = sensorIndex2;
  TRACE_FUNC_EXIT();
}

MVOID CaptureFeatureRequest::setIsPhysicalStream(MBOOL isPhysical) {
  mIsPhysical = isPhysical;
}

MVOID CaptureFeatureRequest::setColorSpace(mcam::Dataspace color) {
  mColorSpace = color;
}

MVOID CaptureFeatureRequest::clear() {
  memset(mNodePath, NULL_PATH, sizeof(mNodePath));
  {
    std::unique_lock<std::shared_mutex> lock(mParamRWLock);
    std::fill_n(mParameter, NUM_OF_TOTAL_PARAMETER, -1);
  }
}

MVOID CaptureFeatureRequest::addNodeAllIO(NodeID_T nodeId) {
    std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
        std::make_shared<CaptureFeatureNodeRequest>(this);

    for (auto& buf : mBufferItems) {
        auto& bufId = buf.first;
        TypeID_T typeId = mBufferItems[bufId].mTypeId;
        MBOOL bIn = bufId == BID_MAN_IN_FULL
                 || bufId == BID_MAN_IN_RSZ
                 || bufId == BID_MAN_IN_YUV
                 || bufId == BID_MAN_IN_CAP_YUV
                 || bufId == BID_MAN_IN_CAMSV_QBIN_RAW
                 || bufId == BID_SUB_IN_FULL
                 || bufId == BID_SUB_IN_RSZ
                 || bufId == BID_SUB_IN_YUV;

        bIn ? pNodeRequest->mITypeMap.insert(std::make_pair(typeId, bufId))
            : pNodeRequest->mOTypeMap.insert(std::make_pair(typeId, bufId));
        mBufferItems[bufId].mReference++;
    }

    for (auto& meta : mMetadataItems) {
        auto& metaId = meta.first;
        pNodeRequest->mMetadataSet.set(metaId);
        mMetadataItems[metaId].mReference++;
    }

    mNodeRequest.insert(std::make_pair(nodeId, pNodeRequest));
}

MVOID CaptureFeatureRequest::addNodeIO(NodeID_T nodeId,
                                       std::vector<BufferID_T>& vInBufId,
                                       std::vector<BufferID_T>& vOutBufId,
                                       std::vector<MetadataID_T>& vMetaId) {
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeRequest =
      std::make_shared<CaptureFeatureNodeRequest>(this);

  for (BufferID_T bufId : vInBufId) {
    if (mBufferItems.count(bufId) <= 0) {
      MY_LOGE("can not find buffer, id:%d", bufId);
      continue;
    }

    TypeID_T typeId = mBufferItems[bufId].mTypeId;

    pNodeRequest->mITypeMap.insert(std::make_pair(typeId, bufId));
    mBufferItems[bufId].mReference++;
#ifdef __DEBUG
    MY_LOGI(
        "[R/F Num: %d/%d] In, nodeId(%d)(%s), typeId(%d)(%s), bufferId(%d), "
        "reference(%d)",
        getRequestNo(), getFrameNo(), nodeId, NodeID2Name(nodeId), typeId,
        TypeID2Name(typeId), bufId, mBufferItems[bufId].mReference);
#endif
  }

  for (BufferID_T bufId : vOutBufId) {
    if (mBufferItems.count(bufId) <= 0) {
      MY_LOGE("can not find buffer, id:%d", bufId);
      continue;
    }

    TypeID_T typeId = mBufferItems[bufId].mTypeId;

    pNodeRequest->mOTypeMap.insert(std::make_pair(typeId, bufId));
    mBufferItems[bufId].mReference++;
#ifdef __DEBUG
    MY_LOGI(
        "[R/F Num: %d/%d] Out nodeId(%d)(%s), typeId(%d)(%s), bufferId(%d), "
        "reference(%d)",
        getRequestNo(), getFrameNo(), nodeId, NodeID2Name(nodeId), typeId,
        TypeID2Name(typeId), bufId, mBufferItems[bufId].mReference);
#endif
  }

  for (MetadataID_T metaId : vMetaId) {
    if (mMetadataItems.count(metaId) <= 0)
      continue;

    pNodeRequest->mMetadataSet.set(metaId);
    mMetadataItems[metaId].mReference++;
#ifdef __DEBUG
    MY_LOGI("[R/F Num: %d/%d] nodeId(%d)(%s), metaId(%d), reference(%d)",
            getRequestNo(), getFrameNo(), nodeId, NodeID2Name(nodeId), metaId,
            mMetadataItems[metaId].mReference);
#endif
  }
  MY_LOGD("Add node requet, node=%s", NodeID2Name(nodeId));
  mNodeRequest.insert(std::make_pair(nodeId, pNodeRequest));
}

MVOID CaptureFeatureRequest::incBufferRef(BufferID_T bufId) {
  std::lock_guard<std::mutex> lock(mBufferMutex);
  if (mBufferItems.count(bufId) > 0) {
    MUINT32& ref = mBufferItems[bufId].mReference;

    if (ref <= 0) {
      MY_LOGD("Buffer was already released. frame:%d, buffer:%d, ref:%d",
              getFrameNo(), bufId, ref);
    } else {
      ref++;
    }
  }
}

MVOID CaptureFeatureRequest::decBufferRef(BufferID_T bufId) {
  MBOOL bStatus = !isCancelled();
  auto pCrossRequest = mpCrossRequest.lock();
  if (pCrossRequest != NULL) {
    bool bCrossBuffer = false;
    {
      std::lock_guard<std::mutex> lock(pCrossRequest->mBufferMutex);
      auto& rBufferItems = pCrossRequest->mBufferItems;
      if (rBufferItems.count(bufId) > 0)
        bCrossBuffer = rBufferItems[bufId].mCrossable;
    }
    if (bCrossBuffer) {
      MUINT32 crossRef;
      {
        std::lock_guard<std::mutex> lock(mBufferMutex);
        if (mBufferItems.count(bufId) <= 0) {
          MY_LOGE("Local buffer(%d) is not existed.", bufId);
          return;
        }
        // The cross request is to exchange the buffer handle, not to exchange
        // reference count
        // Minus to the local reference count
        auto& rLocalItem = mBufferItems[bufId];

        MUINT32& ref = rLocalItem.mReference;
        crossRef = --ref;
      }
      TypeID_T typeId = NULL_TYPE;
      if (crossRef <= 0) {
        std::lock_guard<std::mutex> lock(pCrossRequest->mBufferMutex);
        auto& rBufferItems = pCrossRequest->mBufferItems;
        auto& rCrossItem = rBufferItems[bufId];
        typeId = rCrossItem.mTypeId;
        if (rCrossItem.mpHandle != NULL) {
          std::shared_ptr<BufferHandle> pBuffer = rCrossItem.mpHandle;
          pBuffer->release(bStatus);
          rCrossItem.mpHandle = NULL;

          MY_LOGD_IF(mLogLevel, "The cross buffer(%d)(%s) has been released.",
                     bufId, TypeID2Name(typeId));

        } else {
          MY_LOGW("The buffer(%d)(%s) had been released.", bufId,
                  TypeID2Name(typeId));
        }
      }

      MY_LOGD_IF(
          mLogLevel,
          "[R/F Num: %d/%d] decRef(cross) bufId(%d), typeId(%s), reference(%d)",
          getRequestNo(), getFrameNo(), bufId, TypeID2Name(typeId), crossRef);

      return;
    }
  }

  {
    std::lock_guard<std::mutex> lock(mBufferMutex);
    if (mBufferItems.count(bufId) > 0) {
      auto& rLocalItem = mBufferItems[bufId];
      TypeID_T typeId = rLocalItem.mTypeId;
      MUINT32& ref = rLocalItem.mReference;
      if (--ref <= 0) {
        // BSS: no allocated buffer if dropped
        if (rLocalItem.mpHandle != NULL) {
          std::shared_ptr<BufferHandle> pBuffer = rLocalItem.mpHandle;
          pBuffer->release(bStatus);
          rLocalItem.mpHandle = NULL;

          MY_LOGD_IF(mLogLevel, "The buffer(%d) has been released.", bufId);
        }
      }

      MY_LOGD_IF(mLogLevel,
                 "[R/F Num: %d/%d] decRef bufId(%d), typeId(%s), reference(%d)",
                 getRequestNo(), getFrameNo(), bufId, TypeID2Name(typeId),
                 rLocalItem.mReference);
    }
  }
}

MVOID CaptureFeatureRequest::decMetadataRef(MetadataID_T metaId) {
  MBOOL bStatus = !isCancelled();
  auto pCrossRequest = mpCrossRequest.lock();
  if (pCrossRequest != NULL) {
    bool bCrossMeta;
    {
      std::lock_guard<std::mutex> lock(pCrossRequest->mMetadataMutex);
      auto& rMetadataItems = pCrossRequest->mMetadataItems;
      bCrossMeta =
          rMetadataItems.count(metaId) > 0 && rMetadataItems[metaId].mCrossable;
    }
    if (bCrossMeta) {
      MUINT32 crossRef;
      {
        std::lock_guard<std::mutex> lock(mMetadataMutex);
        if (mMetadataItems.count(metaId) <= 0) {
          MY_LOGE("Local metadata(%d) is not existed.", metaId);
          return;
        }

        // The cross request is to exchange the metadata handle, not to exchange
        // reference count
        // Minus to the local reference count
        auto& rLocalItem = mMetadataItems[metaId];
        MUINT32& ref = rLocalItem.mReference;
        crossRef = --ref;
      }
      if (crossRef <= 0) {
        std::lock_guard<std::mutex> lock(pCrossRequest->mMetadataMutex);
        auto& rMetadataItems = pCrossRequest->mMetadataItems;
        auto& rCrossItem = rMetadataItems[metaId];
        if (rCrossItem.mpHandle != NULL) {
          std::shared_ptr<MetadataHandle> pHandle = rCrossItem.mpHandle;
          pHandle->release(bStatus);
          rCrossItem.mpHandle = NULL;
        } else {
          MY_LOGW("The metadata(%d) had been released.", metaId);
        }
      }

      MY_LOGD_IF(mLogLevel,
                 "[R/F Num: %d/%d] decRef(cross) metaId(%d), reference(%d)",
                 getRequestNo(), getFrameNo(), metaId, crossRef);

      return;
    }
  }

  {
    std::lock_guard<std::mutex> lock(mMetadataMutex);
    if (mMetadataItems.count(metaId) > 0) {
      auto& rLocalItem = mMetadataItems[metaId];

      MUINT32& ref = rLocalItem.mReference;
      if (--ref <= 0) {
        // BSS: no allocated buffer if dropped
        if (rLocalItem.mpHandle != NULL) {
          std::shared_ptr<MetadataHandle> pHandle = rLocalItem.mpHandle;
          pHandle->release(bStatus);
          rLocalItem.mpHandle = NULL;
        }
      }

      MY_LOGD_IF(mLogLevel, "[R/F Num: %d/%d] decRef metaId(%d), reference(%d)",
                 getRequestNo(), getFrameNo(), metaId, rLocalItem.mReference);
    }
  }
}

std::shared_ptr<CaptureFeatureNodeRequest>
CaptureFeatureRequest::getNodeRequest(NodeID_T nodeId) {
  if (mNodeRequest.count(nodeId) > 0)
    return mNodeRequest[nodeId];

  return NULL;
}

MVOID CaptureFeatureRequest::decNodeReference(NodeID_T nodeId) {
  MY_LOGI("[R/F Num: %d/%d] decNodeReference nodeId(%s)", getRequestNo(),
          getFrameNo(), NodeID2Name(nodeId));

  if (mNodeRequest.count(nodeId) <= 0)
    return;
  std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq = mNodeRequest[nodeId];
  auto& rITypeMap = pNodeReq->mITypeMap;
  auto& rOTypeMap = pNodeReq->mOTypeMap;
  auto& rITypeReleased = pNodeReq->mITypeReleased;
  auto& rOTypeReleased = pNodeReq->mOTypeReleased;
  auto& rOMetaReleased = pNodeReq->mMetaReleased;

  for (auto& itype : rITypeMap) {
    TypeID_T typeId = itype.first;
    BufferID_T bufId = itype.second;
    if (!rITypeReleased.test(typeId)) {
      rITypeReleased.set(typeId);
      decBufferRef(bufId);
    }
  }

  for (auto& otype : rOTypeMap) {
    TypeID_T typeId = otype.first;
    BufferID_T bufId = otype.second;
    if (!rOTypeReleased.test(typeId)) {
      rOTypeReleased.set(typeId);
      decBufferRef(bufId);
    }
  }

  for (MetadataID_T i = 0; i < NUM_OF_METADATA; i++) {
    if (pNodeReq->hasMetadata(i) && !rOMetaReleased.test(i)) {
      rOMetaReleased.set(i);
      decMetadataRef(i);
    }
  }
  return;
}

MVOID CaptureFeatureRequest::dump() {
  ULogPrinter logPrinter(__ULOG_MODULE_ID, LOG_TAG, DetailsType::DETAILS_DEBUG,
                         "[dump]");
  dump(logPrinter);
}

MVOID CaptureFeatureRequest::dump(IPrinter& printer) {
  std::string strFeature;
  for (FeatureID_T featId = 0; featId < NUM_OF_FEATURE; featId++) {
    if (mFeatures.test(featId)) {
      if (strFeature.length() > 0) {
        strFeature += "/";
      }
      strFeature += FeatID2Name(featId);
    }
  }

  if (hasParameter(PID_FRAME_INDEX) && hasParameter(PID_FRAME_COUNT)) {
    printer.printFormatLine(
        "  [R/F Num: %d/%d] [Multi-Frame Index/Count/BSSIndex/BSSCount: "
        "%d/%d/%d/%d Features: %s]",
        getRequestNo(), getFrameNo(), getPipelineFrameIndex(),
        getPipelineFrameCount(), getBSSFrameIndex(), getBSSFrameCount(),
        strFeature.c_str());
  } else {
    printer.printFormatLine("  [R/F Num: %d/%d] [Features: %s]", getRequestNo(),
                            getFrameNo(), strFeature.c_str());
  }

  auto pTool = NSCam::Utils::LogTool::get();
  for (auto& nodeRequest : mNodeRequest) {
    NodeID_T nodeId = nodeRequest.first;
    const std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
        nodeRequest.second;

    timespec& rBegin = mNodeBegin[nodeId];
    timespec& rEnd = mNodeEnd[nodeId];
    std::string str;
    str = "[";
    str += NodeID2Name(nodeId);
    str += "]";
    printer.printFormatLine(
        "      NODE %-10s [%s ~ %s]", str.c_str(),
        (rBegin.tv_sec) ? pTool->convertToFormattedLogTime(&rBegin).c_str()
                        : "",
        (rEnd.tv_sec) ? pTool->convertToFormattedLogTime(&rEnd).c_str() : "");

    auto& rITypeMap = pNodeReq->mITypeMap;
    size_t j = 0;
    for (auto& itype : rITypeMap) {
      TypeID_T typeId = itype.first;
      BufferID_T bufId = itype.second;
      const std::shared_ptr<BufferHandle> pBuffer = getBuffer(bufId);

      if (pBuffer == NULL) {
        printer.printFormatLine("          INPUT-%zu     %-18s Released", j,
                                TypeID2Name(typeId));
      } else {
        printer.printFormatLine("          INPUT-%zu     %-18s Handle:0x%p", j,
                                TypeID2Name(typeId), pBuffer.get());
      }
      j++;
    }

    auto& rOTypeMap = pNodeReq->mOTypeMap;
    j = 0;
    for (auto& otype : rOTypeMap) {
      TypeID_T typeId = otype.first;
      BufferID_T bufId = otype.second;
      const std::shared_ptr<BufferHandle> pBuffer = getBuffer(bufId);
      if (pBuffer == NULL) {
        printer.printFormatLine("          OUTPUT-%zu    %-18s Released", j,
                                TypeID2Name(typeId));
      } else {
        printer.printFormatLine("          OUTPUT-%zu    %-18s Handle:0x%p", j,
                                TypeID2Name(typeId), pBuffer.get());
      }
      j++;
    }
  }
}

MVOID CaptureFeatureRequest::dump(const char* name,
                                  NodeID_T nodeId,
                                  TypeID_T typeId,
                                  Direction dir,
                                  EStage_T stage) {
  std::shared_ptr<CaptureFeatureNodeRequest> nodeRequestPtr =
      getNodeRequest(nodeId);
  const BufferID_T bufId = nodeRequestPtr->mapBufferID(typeId, dir);

  if (bufId == NULL_BUFFER) {
    MY_LOGW(
        "failed to get bufId, nodeId:%d(%s), typeId:%d(%s), dir:%d, name:%s",
        nodeId, NodeID2Name(nodeId), typeId, TypeID2Name(typeId), dir, name);
  } else {
    std::shared_ptr<BufferHandle> bufferHandle = getBuffer(bufId);
    mcam::IImageBuffer* pImgBuf = bufferHandle->native();

    if (pImgBuf) {
      dump(name, nodeId, pImgBuf);
    } else {
      MY_LOGW("failed to dump due to image buffer is null!");
    }
  }
}

MVOID CaptureFeatureRequest::dump(const char* name,
                                  NodeID_T nodeId,
                                  mcam::IImageBuffer* pImgBuf) {
  char filename[256] = {0};
  std::shared_ptr<CaptureFeatureNodeRequest> nodeRequestPtr =
      getNodeRequest(nodeId);
  const IMetadata* pInHalMeta = nodeRequestPtr->acquireMetadata(MID_MAN_IN_HAL);
  MINT32 iUniqueKey = 0;
  tryGetMetadata<MINT32>(pInHalMeta, MTK_PIPELINE_UNIQUE_KEY, iUniqueKey);

  MINT32 sensorId = getMainSensorIndex();
  TuningUtils::FILE_DUMP_NAMING_HINT hint;
  hint.UniqueKey = iUniqueKey;
  hint.RequestNo = getRequestNo();
  hint.FrameNo = getFrameNo();
  extract_by_SensorOpenId(&hint, sensorId);

  extract(&hint, pImgBuf);
  genFileName_YUV(filename, sizeof(filename), &hint,
                  TuningUtils::YUV_PORT_UNDEFINED, name);
  pImgBuf->saveToFile(filename);
  MY_LOGD("Dump: %s", filename);
}

std::string CaptureFeatureRequest::getStatus(std::string& strDispatch) {
  std::string ret;
  std::string strFeature;
  std::string strNode;
  for (FeatureID_T featId = 0; featId < NUM_OF_FEATURE; featId++) {
    if (mFeatures.test(featId)) {
      if (strFeature.length() > 0) {
        strFeature += "/";
      }
      strFeature += FeatID2Name(featId);
    }
  }

  if (hasParameter(PID_FRAME_INDEX) && hasParameter(PID_FRAME_COUNT)) {
    ret += "[R/F Num: " + std::to_string(getRequestNo()) + "/" +
           std::to_string(getFrameNo()) +
           "] [Multi-Frame Index/Count/BSSIndex/BSSCount: ";
    ret += std::to_string(getPipelineFrameIndex()) + "/" +
           std::to_string(getPipelineFrameCount()) + "/";
    ret += std::to_string(getBSSFrameIndex()) + "/" +
           std::to_string(getBSSFrameCount()) + " Features: ";

  } else {
    ret += "  [R/F Num: " + std::to_string(getRequestNo()) + "/" +
           std::to_string(getFrameNo()) + "] [Features: ";
  }
  ret += strFeature;
  ret += "]";

  MY_LOGI("%s", ret.c_str());

  auto pTool = NSCam::Utils::LogTool::get();

  ret += " [NOT Finish Node:";
  for (auto& nodeRequest : mNodeRequest) {
    NodeID_T nodeId = nodeRequest.first;
    const std::shared_ptr<CaptureFeatureNodeRequest> pNodeReq =
        nodeRequest.second;

    timespec& rBegin = mNodeBegin[nodeId];
    timespec& rEnd = mNodeEnd[nodeId];
    std::string str;
    str = "[";
    str += NodeID2Name(nodeId);
    str += "]";
    MY_LOGI(
        "      NODE %-10s [%s ~ %s]", str.c_str(),
        (rBegin.tv_sec) ? pTool->convertToFormattedLogTime(&rBegin).c_str()
                        : "",
        (rEnd.tv_sec) ? pTool->convertToFormattedLogTime(&rEnd).c_str() : "");

    auto& rITypeMap = pNodeReq->mITypeMap;
    size_t j = 0;
    for (auto& itype : rITypeMap) {
      TypeID_T typeId = itype.first;
      BufferID_T bufId = itype.second;
      const std::shared_ptr<BufferHandle> pBuffer = getBuffer(bufId);

      if (pBuffer == NULL) {
        MY_LOGI("          INPUT-%zu     %-18s Released", j,
                TypeID2Name(typeId));
      } else {
        MY_LOGI("          INPUT-%zu     %-18s Handle:0x%p", j,
                TypeID2Name(typeId), pBuffer.get());
      }
      j++;
    }

    auto& rOTypeMap = pNodeReq->mOTypeMap;
    j = 0;
    for (auto& otype : rOTypeMap) {
      TypeID_T typeId = otype.first;
      BufferID_T bufId = otype.second;
      const std::shared_ptr<BufferHandle> pBuffer = getBuffer(bufId);
      if (pBuffer == NULL) {
        MY_LOGI("          OUTPUT-%zu    %-18s Released", j,
                TypeID2Name(typeId));
      } else {
        MY_LOGI("          OUTPUT-%zu    %-18s Handle:0x%p", j,
                TypeID2Name(typeId), pBuffer.get());
      }
      j++;
    }

    if (!rEnd.tv_sec) {
      if (strNode.length() > 0) {
        strNode += "/";
      }

      strNode += NodeID2Name(nodeId);
      if (strDispatch.size() == 0) {
        strDispatch += " NOT Finish Node: ";
        strDispatch += NodeID2Name(nodeId);
      }
    }
  }
  ret += strNode;
  ret += "]";

  return ret;
}

BufferID_T CaptureFeatureNodeRequest::mapBufferID(TypeID_T typeId,
                                                  Direction dir) {
  BufferID_T bufId = NULL_BUFFER;
  if (dir == INPUT) {
    if (mITypeMap.count(typeId) > 0) {
      bufId = mITypeMap[typeId];
      mIBufferMap.insert(std::make_pair(bufId, typeId));
    }
  } else {
    if (mOTypeMap.count(typeId) > 0) {
      bufId = mOTypeMap[typeId];
      mOBufferMap.insert(std::make_pair(bufId, typeId));
    }
  }

  return bufId;
}

MVOID CaptureFeatureNodeRequest::mapTypeID(const BufferID_T& bufId,
                                           TypeID_T& typeId,
                                           Direction& dir) {
  if (bufId != NULL_BUFFER) {
    if (mIBufferMap.count(bufId) > 0) {
      typeId = mIBufferMap[bufId];
      dir = INPUT;
    } else if (mOBufferMap.count(bufId) > 0) {
      typeId = mIBufferMap[bufId];
      dir = OUTPUT;
    }
  }
}

MBOOL CaptureFeatureNodeRequest::hasMetadata(MetadataID_T metaId) {
  return mMetadataSet.test(metaId);
}

mcam::IImageBuffer* CaptureFeatureNodeRequest::acquireBuffer(BufferID_T bufId) {
  if (bufId == NULL_BUFFER)
    return NULL;

  if (mIBufferMap.count(bufId) > 0) {
    TypeID_T typeId = mIBufferMap[bufId];
    if (mITypeAcquired.test(typeId)) {
      MY_LOGW("Input:%s already acquired", TypeID2Name(typeId));
    }
    mITypeAcquired.set(typeId);

  } else if (mOBufferMap.count(bufId) > 0) {
    TypeID_T typeId = mOBufferMap[bufId];
    if (mOTypeAcquired.test(typeId)) {
      MY_LOGW("Output:%s already acquired", TypeID2Name(typeId));
    }
    mOTypeAcquired.set(typeId);
  }

  auto pBufferHandle = mpRequest->getBuffer(bufId);
  if (pBufferHandle == NULL)
    return NULL;

  return pBufferHandle->native();
}

std::vector<mcam::IImageBuffer*>
CaptureFeatureNodeRequest::acquireBufferMulti(BufferID_T bufId) {
  if (bufId == NULL_BUFFER)
    return {};

  if (mIBufferMap.count(bufId) > 0) {
    TypeID_T typeId = mIBufferMap[bufId];
    if (mITypeAcquired.test(typeId)) {
      MY_LOGW("Input:%s already acquired", TypeID2Name(typeId));
    }
    mITypeAcquired.set(typeId);

  } else if (mOBufferMap.count(bufId) > 0) {
    TypeID_T typeId = mOBufferMap[bufId];
    if (mOTypeAcquired.test(typeId)) {
      MY_LOGW("Output:%s already acquired", TypeID2Name(typeId));
    }
    mOTypeAcquired.set(typeId);
  }

  auto pBufferHandle = mpRequest->getBuffer(bufId);
  if (pBufferHandle == NULL) {
    return {};
  }

  return pBufferHandle->nativeMulti();
}

MBOOL CaptureFeatureNodeRequest::isMulti(BufferID_T bufId) {
  if (bufId == NULL_BUFFER)
    return MFALSE;

  auto pBufferHandle = mpRequest->getBuffer(bufId);
  if (pBufferHandle == NULL)
    return MFALSE;

  return pBufferHandle->isMulti();
}

MVOID CaptureFeatureNodeRequest::releaseBuffer(BufferID_T bufId) {
  MBOOL bAlreadyRelease = MFALSE;
  if (mIBufferMap.count(bufId) > 0) {
    TypeID_T typeId = mIBufferMap[bufId];
    if (mITypeReleased.test(typeId))
      bAlreadyRelease = MTRUE;
    mITypeReleased.set(typeId);
  } else if (mOBufferMap.count(bufId) > 0) {
    TypeID_T typeId = mOBufferMap[bufId];
    if (mOTypeReleased.test(typeId))
      bAlreadyRelease = MTRUE;
    mOTypeReleased.set(typeId);
  }

  if (!bAlreadyRelease)
    mpRequest->decBufferRef(bufId);
}

IMetadata* CaptureFeatureNodeRequest::acquireMetadata(MetadataID_T metaId) {
  if (metaId == NULL_METADATA)
    return NULL;

  if (!hasMetadata(metaId))
    return NULL;

  std::shared_ptr<MetadataHandle> pMetaHandle = mpRequest->getMetadata(metaId);
  if (pMetaHandle == NULL)
    return NULL;

  return pMetaHandle->native();
}

MVOID CaptureFeatureNodeRequest::releaseMetadata(MetadataID_T metaId) {
  if (!hasMetadata(metaId))
    return;

  MBOOL bAlreadyRelease = MFALSE;
  if (mMetaReleased.test(metaId))
    bAlreadyRelease = MTRUE;

  if (!bAlreadyRelease) {
    mpRequest->decMetadataRef(metaId);
    mMetaReleased.set(metaId);
  }
}

MUINT32 CaptureFeatureNodeRequest::getImageTransform(BufferID_T bufId) const {
  auto pBuffer = mpRequest->getBuffer(bufId);
  if (pBuffer == NULL)
    return 0;

  return pBuffer->getTransform();
}

MINT CaptureFeatureRequest::getImageFormat(BufferID_T bufId) {
  if (mBufferItems.count(bufId) <= 0) {
    MY_LOGE("can not find buffer ID:%d", bufId);
    return 0;
  }

  if (bufId & PIPE_BUFFER_STARTER) {
    return mBufferItems[bufId].mFormat;
  } else {
    auto pBufferHandle = this->getBuffer(bufId);
    if (pBufferHandle == NULL)
      return 0;
    return pBufferHandle->native()->getImgFormat();
  }
}

MSize CaptureFeatureRequest::getImageSize(BufferID_T bufId) {
  if (mBufferItems.count(bufId) <= 0) {
    MY_LOGE("can not find buffer ID:%d", bufId);
    return MSize(0, 0);
  }

  if (bufId & PIPE_BUFFER_STARTER) {
    return mBufferItems[bufId].mSize;
  } else {
    auto pBufferHandle = this->getBuffer(bufId);
    if (pBufferHandle == NULL)
      return MSize(0, 0);
    return pBufferHandle->native()->getImgSize();
  }
}

MBOOL CaptureFeatureRequest::isTargetBuffer(BufferID_T bufId) {
  if (mBufferItems.count(bufId) <= 0) {
    MY_LOGW("can not find buffer ID:%d", bufId);
    return MFALSE;
  }

  return mBufferItems[bufId].mIsTarget;
}

MVOID CaptureFeatureRequest::startTimer(NodeID_T nodeId) {
  if (auto pTool = NSCam::Utils::LogTool::get()) {
    pTool->getCurrentLogTime(&mNodeBegin[nodeId]);
  }
}

MVOID CaptureFeatureRequest::stopTimer(NodeID_T nodeId) {
  if (auto pTool = NSCam::Utils::LogTool::get()) {
    pTool->getCurrentLogTime(&mNodeEnd[nodeId]);
  }
}

MVOID CaptureFeatureRequest::forceReleaseAppMeta() {
  // OUT APP
  while (getMetadata(MID_MAN_OUT_APP) != NULL) {
    decMetadataRef(MID_MAN_OUT_APP);  // release out metadata
  }
  mpCallback->onNotifyRelease(shared_from_this());
}

MBOOL CaptureFeatureRequest::hasOutput() {
  bool ret = false;
  for (int bufId = BID_MAN_OUT_START; bufId < BID_SUB_IN_START; bufId++) {
    if (mBufferItems.count(bufId) > 0) {
      ret = true;
      break;
    }
  }
  MY_LOGD_IF(!ret,
             "R/F %d/%d has no output buffer", getRequestNo(), getFrameNo());

  return ret;
}

MVOID CaptureFeatureRequest::setNeedWaitBss() {
  mNeedWaitBss = MTRUE;
}

MBOOL CaptureFeatureRequest::needWaitBss() {
  return mNeedWaitBss;
}

MVOID CaptureFeatureRequest::setAIColorKey(MINT32 key) {
  mAIColorKey = key;
}

MINT32 CaptureFeatureRequest::getAIColorKey() {
  return mAIColorKey;
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
