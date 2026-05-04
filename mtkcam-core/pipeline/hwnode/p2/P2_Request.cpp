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

#include "pipeline/hwnode/p2/P2_Request.h"

#include <memory>
#include <set>
#include <utility>

#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2FrameHolder
#define P2_TRACE TRACE_P2_FRAME_HOLDER
#include "P2_LogHeader.h"

namespace P2 {

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

P2FrameHolder::P2FrameHolder(const std::shared_ptr<IP2Frame>& frame)
    : mFrame(frame) {}

P2FrameHolder::~P2FrameHolder() {}

MVOID P2FrameHolder::beginBatchRelease() {
  if (mFrame != NULL) {
    mFrame->beginBatchRelease();
  }
}

MVOID P2FrameHolder::endBatchRelease() {
  if (mFrame != NULL) {
    mFrame->endBatchRelease();
  }
}

MVOID P2FrameHolder::earlyDispatch() {
  if (mFrame != NULL) {
    mFrame->earlyDispatch();
  }
}

MVOID P2FrameHolder::notifyNextCapture(int requestCnt, MBOOL bSkipCheck) {
  if (mFrame != NULL) {
    mFrame->notifyNextCapture(requestCnt, bSkipCheck);
  }
}

MVOID P2FrameHolder::metaResultAvailable(IMetadata* partialMeta) {
  if (mFrame != NULL) {
    mFrame->metaResultAvailable(partialMeta);
  }
}

std::shared_ptr<IP2Frame> P2FrameHolder::getIP2Frame() const {
  return mFrame;
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2Request
#define P2_TRACE TRACE_P2_REQUEST
#include "P2_LogHeader.h"

static MBOOL isMatchAll(const MUINT32 val, const MUINT32 mask) {
  return ((val & mask) == mask);
}

static MBOOL isMatchPartial(const MUINT32 val, const MUINT32 mask) {
  return !!(val & mask);
}

P2Request::P2Request(const ILog& log,
                     const std::shared_ptr<IP2Frame>& frameHolder,
                     const std::shared_ptr<P2DebugData>& p2Dbg,
                     const P2Pack& p2Pack,
                     const std::shared_ptr<P2InIDMap>& p2IdMap,
                     const std::set<ID_IMG>& dropImgs,
                     MUINT32 dropDirMask,
                     const MBOOL errFrame)
    : P2FrameHolder(frameHolder),
      mSensorID(p2Pack.getFrameData().mMasterSensorID),
      mLog(log),
      mP2Debug(p2Dbg),
      mP2Pack(p2Pack.getP2Pack(mLog, mSensorID)),
      mInIDMap(p2IdMap),
      mDroppedImgSet(dropImgs),
      mDropDirMask(dropDirMask),
      mIsErrFrame(errFrame) {}

P2Request::~P2Request() {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID P2Request::updateRequestInfo(MINT32 physicalSensorID) {
  mIsResized = (mImg.count(IN_FULL) == 0);
  mIsReprocess = mImg.count(IN_REPROCESS);

  ID_META p1HalMetaID = (mP2Pack.getConfigInfo().mUsageHint.mEarlyDispatch) ?
                      IN_P1_EARLY_HAL : IN_P1_HAL;
  if (physicalSensorID != -1) {
    mIsPhysic = MTRUE;
    mSensorID = physicalSensorID;
  }
  for (MUINT32 sID : mP2Pack.getConfigInfo().mAllSensorID) {
    MBOOL hasIn = MFALSE;
    if (hasSensorIn(sID, p1HalMetaID)) {
      mValidSensorInIDs.insert(sID);
      hasIn = MTRUE;
    }
    if (hasIn) {
      if (sID != mSensorID) {
        mSlaveSensorIDs.push_back(sID);
      }
    }
  }
}

MBOOL P2Request::hasSensorIn(MUINT32 sensorID, ID_META p1HalMetaID) const {
  return isValidMeta(p1HalMetaID, sensorID) &&
         (!hasDropped(IO_DIR_IN) ||
          (!hasDropped(IN_RESIZED, sensorID) &&
           !hasDropped(IN_RESIZED_R2, sensorID) &&
           !hasDropped(IN_RESIZED_R3, sensorID) &&
           !hasDropped(IN_RESIZED_R4, sensorID) &&
           !hasDropped(IN_FULL, sensorID) &&
           !hasDropped(IN_SEAMLESS_FULL, sensorID)));
}

MUINT32 P2Request::getSensorID() const {
  return mSensorID;
}

MUINT32 P2Request::getSlaveSensorID() const {
  return mSlaveSensorIDs.empty() ? INVALID_SENSOR_ID : mSlaveSensorIDs.front();
}

std::shared_ptr<Cropper> P2Request::getCropper() const {
  return mP2Pack.getSensorData().mCropper;
}

std::shared_ptr<Cropper> P2Request::getCropper(MUINT32 sensorID) const {
  return mP2Pack.getSensorData(sensorID).mCropper;
}

MBOOL P2Request::hasInput() const {
  return mValidSensorInIDs.size();
}

MBOOL P2Request::hasInput(MUINT32 sensorID) const {
  return mValidSensorInIDs.count(sensorID);
}

std::set<MUINT32> P2Request::getValidInSensors() const {
  return mValidSensorInIDs;
}

MBOOL P2Request::hasOutput() const {
  MBOOL ret = MFALSE;
  for (const auto& it : mImgOutArray) {
    if (isValid(it)) {
      ret = MTRUE;
      break;
    }
  }
  ret = ret || isValidImg(OUT_FD) || isValidImg(OUT_JPEG_YUV) ||
        isValidImg(OUT_THN_YUV) || isValidImg(OUT_JPEG) ||
        isValidImg(OUT_POSTVIEW) || isValidImg(OUT_FULL) ||
        isValidImg(OUT_RAW) || isValidImg(OUT_APP_DEPTH);
  return ret;
}

MBOOL P2Request::hasDropped(ID_IMG id, MUINT32 sensorID) const {
  return hasDropped(mInIDMap->getImgID(sensorID, id));
}

MBOOL P2Request::hasDropped(ID_IMG id) const {
  return mDroppedImgSet.count(id);
}

MBOOL P2Request::hasDropped(IO_DIR dir) const {
  return (mDropDirMask & dir);
}

MBOOL P2Request::hasDroppedAny() const {
  return mDroppedImgSet.size();
}

MBOOL P2Request::isResized() const {
  return mIsResized;
}

MBOOL P2Request::isReprocess() const {
  return mIsReprocess;
}

MBOOL P2Request::isPhysic() const {
  return mIsPhysic;
}

MBOOL P2Request::isErrFrame() const {
  return mIsErrFrame;
}

MVOID P2Request::releaseResource(MUINT32 res) {
  TRACE_S_FUNC_ENTER(mLog, "res=0x%x", res);
  P2_CAM_TRACE_NAME(TRACE_ADVANCED, "P2Request::releaseResource");
  if (isMatchAll(res, RES_META)) {
    mMeta.clear();
  }
  if (isMatchAll(res, RES_IMG)) {
    mImg.clear();
    mImgOutArray.clear();
  } else if (isMatchAll(res, RES_OUT_IMG)) {
    mImgOutArray.clear();
  }

  if (!mImg.empty() && isMatchPartial(res, RES_IMG)) {
    MBOOL realeaseIn = isMatchAll(res, RES_IN_IMG);
    MBOOL realeaseOut = isMatchAll(res, RES_OUT_IMG);
    for (auto& it : mImg) {
      if (it.second != NULL) {
        if (realeaseIn && (it.second->getDir() & IO_DIR_IN)) {
          it.second = NULL;
        } else if (realeaseOut && (it.second->getDir() & IO_DIR_OUT)) {
          it.second = NULL;
        }
      }
    }
  }

  if (!mMeta.empty() && isMatchPartial(res, RES_META)) {
    MBOOL realeaseIn = isMatchAll(res, RES_IN_META);
    MBOOL realeaseOut = isMatchAll(res, RES_OUT_META);
    for (auto& it : mMeta) {
      if (it.second != NULL) {
        if (realeaseIn && (it.second->getDir() & IO_DIR_IN)) {
          it.second = NULL;
        } else if (realeaseOut && (it.second->getDir() & IO_DIR_OUT)) {
          it.second = NULL;
        }
      }
    }
  }

  TRACE_S_FUNC_EXIT(mLog);
}

MVOID P2Request::releaseResourceWithLock(MUINT32 res) {
  std::lock_guard<std::mutex> _l(mLock);
  releaseResource(res);
}
MVOID P2Request::detachResourceWithLock(MUINT32 res) {
  TRACE_S_FUNC_ENTER(mLog, "res=0x%x", res);
  MY_S_LOGD(mLog, "detachResourceWithLock +");
  std::lock_guard<std::mutex> _l(mLock);
  P2_CAM_TRACE_NAME(TRACE_ADVANCED, "P2Request::detachResourceWithLock");
  if (isMatchAll(res, RES_ALL)) {
    for (auto i = 0; i < mImgOutArray.size(); i++) {
      if (mImgOutArray[i] != NULL) {
        mImgOutArray[i]->detach();
      }
    }
    for (auto&& info : P2Img::InfoMap) {
      auto img = mImg[info.second.id];
      if (img != NULL) {
        MY_S_LOGD(mLog, "detach id(%s)", info.second.name.c_str(),
          (int)info.second.id);
        img->detach();
      }
    }
    for (auto&& info : P2Meta::InfoMap) {
      auto meta = mMeta[info.second.id];
      if (meta != NULL) {
        meta->detach();
      }
    }
  } else {
    MY_S_LOGW(mLog, "doesn't implement for res=0x%x", res);
  }
  MY_S_LOGD(mLog, "detachResourceWithLock -");
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID P2Request::releaseImageWithLock(ID_IMG id) {
  TRACE_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> _l(mLock);
  if (id == OUT_YUV) {
    mImgOutArray.clear();
  } else {
    mImg[id] = NULL;
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID P2Request::releaseMetaWithLock(ID_META id) {
  TRACE_S_FUNC_ENTER(mLog);
  std::lock_guard<std::mutex> _l(mLock);
  mMeta[id] = NULL;
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID P2Request::updateResult(MBOOL result) {
  TRACE_S_FUNC_ENTER(mLog);
  for (const auto& it : mImgOutArray) {
    if (isValid(it)) {
      it->updateResult(result);
    }
  }

  for (const auto& it : mImg) {
    if (isValid(it.second) && (it.second->getDir() & IO_DIR_OUT)) {
      it.second->updateResult(result);
    }
  }
  TRACE_S_FUNC_EXIT(mLog);
}

MVOID P2Request::updateMetaResult(MBOOL result) {
  TRACE_S_FUNC_ENTER(mLog);

  if (isValidMeta(OUT_APP)) {
    this->mMeta[OUT_APP]->updateResult(result);
    if (result)
      updateDummyAppResult(OUT_APP);
  }
  if (isValidMeta(OUT_HAL)) {
    this->mMeta[OUT_HAL]->updateResult(result);
  }
  for (MUINT32 sID : mP2Pack.getConfigInfo().mAllSensorID) {
    ID_META metaID = mInIDMap->getMetaID(sID, OUT_APP_PHY);
    if (isValidMeta(metaID)) {
      this->mMeta[metaID]->updateResult(result);
      if (result)
        updateDummyAppResult(metaID);
    }
    ID_META metaHalID = mInIDMap->getMetaID(sID, OUT_HAL_PHY);
    if (isValidMeta(metaHalID)) {
      this->mMeta[metaHalID]->updateResult(result);
    }
  }

  TRACE_S_FUNC_EXIT(mLog);
}

MVOID P2Request::updateDummyAppResult(ID_META id) {
  MINT32 recState = mP2Pack.getFrameData().mIsRecording
                        ? MTK_STREAMING_FEATURE_RECORD_STATE_RECORD
                        : MTK_STREAMING_FEATURE_RECORD_STATE_PREVIEW;
  this->mMeta[id]->trySet(MTK_STREAMING_FEATURE_RECORD_STATE, recState);
}

MVOID P2Request::dump() const {
  TRACE_S_FUNC_ENTER(mLog);
  for (auto&& info : P2Meta::InfoMap) {
    std::shared_ptr<P2Meta> meta = getMeta(info.second.id);
    if (meta != NULL) {
      MY_S_LOGD(mLog, "Meta %s=%p", info.second.name.c_str(), meta.get());
    }
  }
  for (auto&& info : P2Img::InfoMap) {
    std::shared_ptr<P2Img> img = getImg(info.second.id);
    MSize size = (img == NULL) ? MSize(0, 0) : img->getImgSize();
    if (img != NULL) {
      MY_S_LOGD(mLog, "Img %s=%p, size(%dx%d), id(%d)",
                info.second.name.c_str(), img.get(), size.w, size.h,
                (int)info.second.id);
    }
  }
  MY_S_LOGD(mLog, "mImgOutArray.size() = %zu", mImgOutArray.size());
  size_t n = mImgOutArray.size();
  for (size_t i = 0; i < n; i++) {
    MY_S_LOGD(mLog, "ImgOut[%zu/%zu] size(%dx%d)", i, n,
              mImgOutArray[i]->getImgSize().w, mImgOutArray[i]->getImgSize().h);
  }
  TRACE_S_FUNC_EXIT(mLog);
}

std::shared_ptr<P2Request> P2Request::makeDetachP2Request() {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
  return std::make_shared<P2Request>(shared_from_this(),
                                     std::make_shared<P2FrameHolder>(nullptr));
}

std::shared_ptr<P2Meta> P2Request::getMeta(ID_META id) const {
  TRACE_S_FUNC_ENTER(mLog);
  auto it = mMeta.find(id);
  std::shared_ptr<P2Meta> meta = (it != mMeta.end()) ? it->second : NULL;
  TRACE_S_FUNC_EXIT(mLog);
  return meta;
}

IMetadata* P2Request::getMetaPtr(ID_META id) const {
  TRACE_S_FUNC_ENTER(mLog);
  std::shared_ptr<P2Meta> spMeta = this->getMeta(id);
  TRACE_S_FUNC_EXIT(mLog);
  return ((spMeta != NULL) ? spMeta->getIMetadataPtr() : NULL);
}

std::shared_ptr<P2Meta> P2Request::getMeta(ID_META id, MUINT32 sensorID) const {
  TRACE_S_FUNC_ENTER(mLog);
  auto it = mMeta.find(mInIDMap->getMetaID(sensorID, id));
  std::shared_ptr<P2Meta> meta = (it != mMeta.end()) ? it->second : NULL;
  TRACE_S_FUNC_EXIT(mLog);
  return meta;
}

IMetadata* P2Request::getMetaPtr(ID_META id, MUINT32 sensorID) const {
  TRACE_S_FUNC_ENTER(mLog);

  std::shared_ptr<P2Meta> spMeta = this->getMeta(id, sensorID);
  if (spMeta == NULL) {
    return NULL;
  }

  TRACE_S_FUNC_EXIT(mLog);
  return spMeta->getIMetadataPtr();
}

std::shared_ptr<P2Img> P2Request::getImg(ID_IMG id) const {
  TRACE_S_FUNC_ENTER(mLog);
  auto it = mImg.find(id);
  std::shared_ptr<P2Img> img = (it != mImg.end()) ? it->second : NULL;
  TRACE_S_FUNC_EXIT(mLog);
  return img;
}

std::shared_ptr<P2Img> P2Request::getImg(ID_IMG id, MUINT32 sensorID) const {
  TRACE_S_FUNC_ENTER(mLog);
  auto it = mImg.find(mInIDMap->getImgID(sensorID, id));
  std::shared_ptr<P2Img> img = (it != mImg.end()) ? it->second : NULL;
  TRACE_S_FUNC_EXIT(mLog);
  return img;
}

std::shared_ptr<P2Img>&& P2Request::moveImg(ID_IMG id, MUINT32 sensorID) {
  return std::move(mImg[mInIDMap->getImgID(sensorID, id)]);
}

ID_META P2Request::getMetaID(ID_META metaId, MUINT32 sensorID) {
  return mInIDMap->getMetaID(sensorID, metaId);
}

ID_IMG P2Request::getImgID(ID_IMG imgId, MUINT32 sensorID) {
  return mInIDMap->getImgID(sensorID, imgId);
}

MBOOL P2Request::isValidMeta(ID_META id) const {
  TRACE_S_FUNC_ENTER(mLog);
  TRACE_S_FUNC_EXIT(mLog);
  return isValid(getMeta(id));
}

MBOOL P2Request::isValidMeta(ID_META id, MUINT32 sensorID) const {
  return isValid(getMeta(id, sensorID));
}

MBOOL P2Request::hasValidMirrorMeta(ID_META id) const {
  MBOOL ret = MFALSE;
  for (MUINT32 sID : mP2Pack.getConfigInfo().mAllSensorID) {
    ID_META metaID = mInIDMap->getMetaID(sID, id);
    if (isValidMeta(metaID)) {
      ret = MTRUE;
      break;
    }
  }
  return ret;
}

MBOOL P2Request::isValidImg(ID_IMG id) const {
  return isValid(getImg(id));
}

MBOOL P2Request::isValidImg(ID_IMG id, MUINT32 sensorID) const {
  return isValid(getImg(id, sensorID));
}

P2Request::P2Request(const std::shared_ptr<P2Request>& request,
                     const std::shared_ptr<IP2Frame>& frame)
    : P2FrameHolder(frame),
      mLog(request != NULL ? request->mLog : ILog()),
      mP2Pack(request != NULL ? request->mP2Pack : P2Pack()) {
  TRACE_S_FUNC_ENTER(mLog);
  if (request != NULL) {
    mDumpType = request->mDumpType;
    mInIDMap = request->mInIDMap;
    mSensorID = request->mSensorID;
    mSlaveSensorIDs = request->mSlaveSensorIDs;
    mIsPhysic = request->mIsPhysic;
    mMeta = request->mMeta;
    mImg = request->mImg;
    mImgOutArray = request->mImgOutArray;
    mIsErrFrame = request->mIsErrFrame;
  }
  TRACE_S_FUNC_EXIT(mLog);
}

#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2FrameRequest
#define P2_TRACE TRACE_P2_FRAME_REQUEST
#include "P2_LogHeader.h"

P2FrameRequest::P2FrameRequest(const ILog& log,
                               const P2Pack& pack,
                               const std::shared_ptr<P2InIDMap>& p2IdMap)
    : mLog(log), mP2Pack(pack), mInIDMap(p2IdMap) {
}

P2FrameRequest::~P2FrameRequest() {
}

MUINT32 P2FrameRequest::getFrameID() const {
  return mP2Pack.getFrameData().mP2FrameNo;
}

MVOID P2FrameRequest::registerImgPlugin(
    const std::shared_ptr<P2ImgPlugin>& plugin,
    MBOOL needSWRW) {
  mImgPlugin.push_back(plugin);
  mNeedImageSWRW = (mNeedImageSWRW || needSWRW);
}

ID_META P2FrameRequest::mapID(MUINT32 sensorID, ID_META metaId) {
  return mInIDMap->getMetaID(sensorID, metaId);
}

ID_IMG P2FrameRequest::mapID(MUINT32 sensorID, ID_IMG imgId) {
  return mInIDMap->getImgID(sensorID, imgId);
}

std::shared_ptr<P2InIDMap> P2FrameRequest::getInIDMap() const {
  return mInIDMap;
}

}  // namespace P2
