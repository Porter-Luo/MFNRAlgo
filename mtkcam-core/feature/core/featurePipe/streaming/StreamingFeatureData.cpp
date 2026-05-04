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

#include "featurePipe/streaming/StreamingFeatureData.h"
#include <camera_custom_dualzoom.h>
#include <camera_custom_eis.h>

#include <unordered_map>
#include <string>
#include <vector>
#include <algorithm>
#include <utility>

#include "StreamingFeatureNode.h"
#include "StreamingFeature_Common.h"
#define PIPE_CLASS_TAG "Data"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_DATA
#include "featurePipe/core/include/PipeLog.h"
#include "mtkcam-core/feature/DualCam/DualCam.Common.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

using NSCam::Feature::P2Util::P2Pack;
using NSCam::Feature::P2Util::P2SensorData;

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

static SFPIO::P1Data sDummyP1Data;

std::unordered_map<MUINT32, std::string>
    StreamingFeatureRequest::mFeatureMaskNameMap;

StreamingFeatureRequest::StreamingFeatureRequest(
    const StreamingFeaturePipeUsage& pipeUsage,
    const std::shared_ptr<FeaturePipeParam>& extParam,
    MUINT32 requestNo, MUINT32 recordNo,
    const EISQState& eisQ)
    : mExtParam(extParam),
      mPipeUsage(pipeUsage),
      mVarMap(mExtParam->mVarMap),
      mP2Debug(mExtParam->mP2Debug),
      mP2Pack(mExtParam->mP2Pack),
      mLog(mP2Pack.mLog),
      mSFPIO(mExtParam->mSFPIO),
      mFeatureMask(extParam->mFeatureMask),
      mRequestNo(requestNo),
      mRecordNo(recordNo),
      mMWFrameNo(mP2Pack.getFrameData().mMWFrameNo),
      mAppMode(IStreamingFeaturePipe::APP_PHOTO_PREVIEW),
      mDebugDump(0),
      mP2DumpType(mExtParam->mDumpType),
      mDisplayFPSCounter(NULL),
      mFrameFPSCounter(NULL),
      mResult(MTRUE),
      mNeedDump(MFALSE),
      mForceIMG3O(MFALSE),
      mForceWarpPass(MFALSE),
      mForceGpuOut(NO_FORCE),
      mForceGpuRGBA(MFALSE),
      mForcePrintIO(MFALSE),
      mEISQState(eisQ),
      mOutputControlMap() {
  mAppMode = mExtParam->mBasicData.mAppMode;

  mMasterID = mExtParam->mBasicData.mMasterID;
  mSlaveID = mExtParam->mBasicData.mSlaveID;
  mSlaveID2 = mExtParam->mBasicData.mSlaveID2;

  if (mMasterID == mSlaveID || mMasterID == mSlaveID2) {
    MY_LOGE(
        "Master/Slave ID FAIL! , master(%u), slave(%u), slave2(%u)",
        mMasterID.u32(), mSlaveID.u32(), mSlaveID2.u32());
  }

  mTPILog = mPipeUsage.supportVendorLog();
  if (mPipeUsage.supportVendorDebug()) {
    mTPILog =
        mTPILog || NSP2Util::property_get_int32(KEY_DEBUG_TPI_LOG, mTPILog);
    mTPIDump = NSP2Util::property_get_int32(KEY_DEBUG_TPI_DUMP, mTPIDump);
    mTPIScan = NSP2Util::property_get_int32(KEY_DEBUG_TPI_SCAN, mTPIScan);
    mTPIBypass = NSP2Util::property_get_int32(KEY_DEBUG_TPI_BYPASS, mTPIBypass);
  }
  if (mPipeUsage.supportTPI(TPIOEntry::ASYNC)) {
    mAsyncSrcBuf = prepareAsyncSrc();
    if (mAsyncSrcBuf != NULL) {
      mAsyncSrcBufFormat = static_cast<EImageFormat>(
                          mAsyncSrcBuf->getImgFormat());
      mIsAsyncSrcBufFormatSupported = mPipeUsage.isFormatSupportByPort(
                                                  IMG_PORT_PIMGI,
                                                  mAsyncSrcBufFormat);
    }
  }

  mHasGeneralOutput =
      hasDisplayOutput() || hasRecordOutput() || hasExtraOutput();

  mAppFPS = (mPipeUsage.getReqFPS() == 24) ? 24 :
                std::max(mP2Pack.getFrameData().mMinFps, 30);
  mNodeFPS = mPipeUsage.supportSMP2() ? mPipeUsage.getPrevFps() : mAppFPS;
  mNodeCycleTimeMs = 1000 / mNodeFPS;

  mVssFromRecord = hasExtraOutput() && mPipeUsage.supportExtraBufDiv();

  // force init OutputControlMap to prevent multi thread modify it
  std::vector<SENSOR_ID> allIDs = mPipeUsage.getAllSensorIDs();
  for (const auto& it : mSFPIO.mGroupOut) {
    mOutputControlMap[toGID(it.first)].initialize(allIDs);
  }
  mTimer.start();
}

StreamingFeatureRequest::~StreamingFeatureRequest() {
  P2_CAM_TRACE_CALL(TRACE_ADVANCED);

  double frameFPS = 0, displayFPS = 0;
  MUINT32 frameDur = 0, displayDur = 0;
  if (mDisplayFPSCounter) {
    mDisplayFPSCounter->update(mTimer.getDisplayMark());
    displayFPS = mDisplayFPSCounter->getFPS();
    displayDur = mDisplayFPSCounter->getInterval();
  }
  if (mFrameFPSCounter) {
    mFrameFPSCounter->update(mTimer.getFrameMark());
    frameFPS = mFrameFPSCounter->getFPS();
    frameDur = mFrameFPSCounter->getInterval();
  }
  const Feature::P2Util::P2FrameData& data = mP2Pack.getFrameData();
  if (Utils::ULog::isULogDetailsEnabled(Utils::ULog::DETAILS_DECISION_KEY) ||
      mForcePrintTimer) {
    mTimer.print(mRequestNo, mRecordNo, mLog.getLogMWRequestID(),
                displayFPS, frameFPS, displayDur, frameDur,
                data.mP2InFps, data.mP2InDur,
                data.mMinFps, data.mMaxFps, mForcePrintTimer);
  }
}


MVOID StreamingFeatureRequest::setDisplayFPSCounter(FPSCounter* counter) {
  mDisplayFPSCounter = counter;
}

MVOID StreamingFeatureRequest::setFrameFPSCounter(FPSCounter* counter) {
  mFrameFPSCounter = counter;
}

MVOID StreamingFeatureRequest::resetCounter() {
  mDisplayFPSCounter = nullptr;
  mFrameFPSCounter = nullptr;
}

MVOID StreamingFeatureRequest::calcZoomROI() {
  MBOOL found = MFALSE;
  for (const auto& it : mSFPIO.mGroupOut) {
    auto gid = toGID(it.first);
    for (const auto& sensorIt : mSFPIO.mSensorIn) {
      auto sid = sensorIt.first.u32();
      MRectF& zoomRoi = mGeneralZoomROIMap[gid][sid];
      if (it.second.mDisplay) {
        accumulateUnion(zoomRoi, it.second.mDisplay.getCrop(sid));
      }
      if (it.second.mRecord) {
        accumulateUnion(zoomRoi, it.second.mRecord.getCrop(sid));
      }
      if (it.second.mPhysical) {
        accumulateUnion(zoomRoi, it.second.mPhysical.getCrop(sid));
      }
      if (it.second.mFD) {
        accumulateUnion(zoomRoi, it.second.mFD.getCrop(sid));
      }
      if (it.second.mImg3o) {
        accumulateUnion(zoomRoi, it.second.mImg3o.getCrop(sid));
      }
      for (const SFPIO::Out& ext : it.second.mExtra) {
        if (ext) {
          accumulateUnion(zoomRoi, ext.getCrop(sid));
        }
      }
      found |= isValid(zoomRoi.s);
    }
  }
  MY_S_LOGE_IF(!found, mLog, "Can not find general zoom ROI");
}

IImageBuffer* StreamingFeatureRequest::prepareAsyncSrc() {
  IImageBuffer* disp = NULL;
  IImageBuffer* phy = NULL;
  for (const auto& it : mSFPIO.mGroupOut) {
    disp = disp ? disp : getFirst(it.second.mDisplay.mBuffers);
    phy = phy ? phy : getFirst(it.second.mPhysical.mBuffers);
  }
  return disp ? disp : phy;
}

MVOID StreamingFeatureRequest::updateP1Data() {
  MUINT32 fetchErrorCount = 0;
  for (auto& it : mSFPIO.mSensorIn) {
    SFPIO::SensorIn& sIn = it.second;
    auto& cbHalMetaHolder = sIn.mHalIn;
    if (!cbHalMetaHolder->isFetchError() && sIn.fetchSuccess) {
      auto realMasterID = (MINT32) INVALID_SENSOR_ID;
      bool ret = IMetadata::getEntry<MINT32>(
        cbHalMetaHolder->mMetadataPtr,
        MTK_DUALZOOM_REAL_MASTER, realMasterID);
      if (mSlaveID == SENSOR_ID(realMasterID) && !mMasterChanged) {
        mMasterChanged = MTRUE;
        MY_LOGI("Master Change (%d to %d)",
          mMasterID.u32(), realMasterID);
        auto tmp = mMasterID;
        mMasterID = mSlaveID;
        mSlaveID = tmp;
      } else if (mSlaveID2 == SENSOR_ID(realMasterID) && !mMasterChanged) {
        mMasterChanged = MTRUE;
        MY_LOGI("Master Change (%d to %d)",
          mMasterID.u32(), realMasterID);
        auto tmp = mMasterID;
        mMasterID = mSlaveID2;
        mSlaveID2 = tmp;
      }
      // get timestamp & p1 ts
      cbHalMetaHolder->getTimestamp(it.first.u32(), sIn.mP1Data.mP1TSInfo);

      if (!IMetadata::getEntry<MINT64>(cbHalMetaHolder->mMetadataPtr,
          MTK_P1NODE_FRAME_START_TIMESTAMP_BOOT,
          sIn.mP1Data.mP1TSInfo.mFrameStartTS)) {
        MY_LOGD("Get timestamp from metadata failed");
      }

      TRACE_FUNC(
        "P1Data : mTSVector(size = %zu), mTS = %" PRId64
        ", mFrameStartTS = %" PRId64 ,
        sIn.mP1Data.mP1TSInfo.mTSVector.size(),
        sIn.mP1Data.mP1TSInfo.mTS, sIn.mP1Data.mP1TSInfo.mFrameStartTS);
      // =================
      MINT32 hdrISO = 0;
      MINT32 realISO = 0;
      IMetadata::getEntry<MINT32>(sIn.mHalIn->mMetadataPtr,
          MTK_3A_AE_HDR_MIXED_ISO, hdrISO);
      IMetadata::getEntry<MINT32>(sIn.mP1App->mMetadataPtr,
          MTK_SENSOR_SENSITIVITY, realISO);
      sIn.mP1Data.mISO = (hdrISO != 0) ? hdrISO : realISO;
    } else {
      fetchErrorCount++;
    }
  }
  // check status
  // real masterID will be determined here
  MBOOL isMasterFetchSucceed = false;
  if (mSFPIO.mSensorIn.count(mMasterID)) {
    const auto& sIn = mSFPIO.mSensorIn.at(mMasterID);
    isMasterFetchSucceed = sIn.fetchSuccess;
  }
  if (fetchErrorCount >= mSFPIO.mSensorIn.size()) {
    markFetchInputFailed();
    updateResult(false);
    MY_LOGW("Drop frame, both sensor drop");
  } else if (!isMasterFetchSucceed) {
    markFetchInputFailed();
    updateResult(false);
    MY_LOGW("Drop frame, real master fail");
  } else if (mPipeUsage.support3rdVSDoF() && fetchErrorCount >=1) {
    markFetchInputFailed();
    updateResult(false);
    MY_LOGW("3RD Vsdof don't support only 1 sensor");
  }
}

MVOID StreamingFeatureRequest::setF0InputTimestamp() {
  auto& masterTSVector =
    mSFPIO.mSensorIn[mMasterID].mP1Data.mP1TSInfo.mTSVector;
  for (const auto& it : mSFPIO.mGroupIn) {
    if (it.second.mF0.mCBHolder->mImageBufferPtrs.size()) {
      size_t iSize = it.second.mF0.mCBHolder->mImageBufferPtrs.size();
      if (iSize == masterTSVector.size()) {
        for (MUINT32 i = 0; i < iSize; ++i) {
          if (it.second.mF0.mCBHolder->mImageBufferPtrs[i]) {
            it.second.mF0.mCBHolder->mImageBufferPtrs[i]->
                setTimestamp(masterTSVector[i]);
          }
        }
      } else {
        MY_LOGE("%s: Record buffer size = %ld, TSVector size = %ld",
                toName(it.first), iSize, masterTSVector.size());
      }
    }
  }
}

const SFPIO::P1Data& StreamingFeatureRequest::getP1Data(const SENSOR_ID& sID) {
  if (mSFPIO.mSensorIn.count(sID)) {
    return mSFPIO.mSensorIn.at(sID).mP1Data;
  }
  return sDummyP1Data;
}

MSize StreamingFeatureRequest::getGroupInMasterF0() {
  // parse masterF0
  MSize size;
  for (const auto& it : mSFPIO.mGroupIn) {
    if (it.second.mSensor == mMasterID) {
      size =  it.second.mF0.getSize();
    } else {
      continue;
    }
  }
  // If no master, which means master id has been changed
  for (const auto& it : mSFPIO.mGroupIn) {
    if (it.second.mSensor == mSlaveID) {
      size =  it.second.mF0.getSize();
    } else {
      continue;
    }
  }
  return size;
}

MRectF StreamingFeatureRequest::getForcePrvCrop() {
  return mForcePrvCrop;
}

MRectF StreamingFeatureRequest::getForceRecCrop() {
  return mForceRecCrop;
}

MBOOL StreamingFeatureRequest::updateResult(MBOOL result) {
  MY_S_LOGW_IF(!result, mLog, "Result update ERROR!");
  mResult = (mResult && result);
  mExtParam->mDequeSuccess = mResult;
  return mResult;
}

MBOOL StreamingFeatureRequest::doExtCallback(FeaturePipeParam::MSG_TYPE msg) {
  MBOOL ret = MFALSE;
  if (msg == FeaturePipeParam::MSG_FRAME_DONE) {
    mTimer.stop();
  }
  if (mExtParam->mCallback) {
    if (msg == FeaturePipeParam::MSG_FRAME_DONE) {
      CAM_ULOG_EXIT(Utils::ULog::MOD_FPIPE_STREAMING,
                    Utils::ULog::REQ_STR_FPIPE_REQUEST, mRequestNo);
      CAM_ULOG_EXIT(Utils::ULog::MOD_P2_STR_PROC,
                    Utils::ULog::REQ_P2_STR_REQUEST,
                    mExtParam->mP2Pack.mLog.getLogFrameID());
    }

    FeaturePipeParam::MSG_INFO info;
    if (msg == FeaturePipeParam::MSG_DISPLAY_DONE) {
      // only display done can do early release after SAT select master
      for (const auto& sID : mReleaseSensorIDs) {
        info.mEarlyReleaseSIDs.push_back(PPUtil::SensorID(sID));
      }
      if (!isVssFromRecord()) {
        info.mOutReleaseMask |= FeaturePipeParam::OUT_VSS_YUV;
      }
    }
    ret = mExtParam->mCallback(msg, info, *mExtParam);
  }
  return ret;
}

MBOOL StreamingFeatureRequest::isVssFromRecord() const {
  return mVssFromRecord && !mPipeUsage.supportEarlyVSS();
}

MVOID StreamingFeatureRequest::checkTPIReqInfoCount() const {
  if (mTPIReqInfo.use_count() > 1) {
    MY_LOGW("TPIReqInfo(%ld) may cause memory leak!",
                          mTPIReqInfo.use_count());
  }
}

MVOID StreamingFeatureRequest::checkBufferHoldByReq() const {
  bool done = mIOReqMap.checkAllDone();
  if (!done) {
    MY_LOGW("Request still hold working buffer");
    mIOReqMap.print();
  }
}

MVOID StreamingFeatureRequest::checkSyncCtrlMap() const {
  bool done = mSyncCtrlMap.checkAllDone();
  if (!done) {
    MY_LOGW("SyncCtrldata haven't been popped out");
  }
}

IOReq StreamingFeatureRequest::popIOReq(const StreamingFeatureNode* node) {
  return mIOReqMap.pop(node);
}

SyncCtrlData StreamingFeatureRequest::popSyncCtrlData(
                                        const StreamingFeatureNode* node) {
  return mSyncCtrlMap.popSyncCtrlData(node);
}

MVOID StreamingFeatureRequest::setSyncCtrlData(
                                        const StreamingFeatureNode* node,
                                        const IOStreamType& stream,
                                        const SyncOrder& syncOrder,
                                        MUINT32 frameGap) {
  return mSyncCtrlMap.setSyncCtrlData(node, stream, syncOrder, frameGap);
}

NextIO
StreamingFeatureRequest::popAsync(const StreamingFeatureNode* node) {
  NextIOList list = mIOReqMap.popAsyncImg(node);
  NextIO async;
  // async img won't be popped up twice.
  if (!list.empty()) {
    async = list.front();
    if (async.mBuffer) {
      mNextAsync = async.mBuffer;
      MSize resize = isValid(async.mAttr.mOutAttr.mScale) ?
                              async.mAttr.mOutAttr.mScale :
                              mAsyncSrcBuf->getImgSize();
      mNextAsync->setExtParam(resize);
      if (mPipeUsage.supportVendorErase()) {
        mNextAsync->erase();
        mNextAsync->syncCache(mcam::eCACHECTRL_FLUSH);
      }
    } else {
      MY_LOGE("Async buffer missing!");
    }
  }
  return async;
}

ImgBuffer
StreamingFeatureRequest::getAsyncImg(const StreamingFeatureNode* node) {
  return mNextAsync;
}

EISSourceDumpInfo StreamingFeatureRequest::getEISDumpInfo() {
  return mEisDumpInfo;
}

mcam::IImageBuffer* StreamingFeatureRequest::getAsyncSrcBuffer() {
    return mAsyncSrcBuf;
}

MVOID StreamingFeatureRequest::clearAsyncBuffers() {
    mAsyncSrcBuf = NULL;
    mNextAsync = NULL;
}

mcam::IImageBuffer* StreamingFeatureRequest::getDisplayOutputBuffer() {
  // TODO(P2S):  wait TPI_DispNode remove
  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mDisplay) {
      return getFirst(it.second.mDisplay.mBuffers);
    }
  }
  return NULL;
}

MRectF StreamingFeatureRequest::getZoomROI(GID gid) const {
  MRectF rectF;
  auto sid = mMasterID.u32();
  if (mGeneralZoomROIMap.count(gid) && mGeneralZoomROIMap.at(gid).count(sid))
    rectF = mGeneralZoomROIMap.at(gid).at(sid);
  return rectF;
}

MRectF StreamingFeatureRequest::getZoomROIBySensor(GID gid,
                                 const SENSOR_ID &sensorID) const {
  MRectF rectF;
  auto sid = sensorID.u32();
  if (mGeneralZoomROIMap.count(gid) && mGeneralZoomROIMap.at(gid).count(sid)) {
    rectF = mGeneralZoomROIMap.at(gid).at(sid);
  } else if (mGeneralZoomROIMap.at(GID_A).count(sid)) {
    // error handling for non-gid-b, choose gid_a crop
    rectF = mGeneralZoomROIMap.at(GID_A).at(sid);
  }

  return rectF;
}

MRectF StreamingFeatureRequest::getDisplayCrop(MUINT32 sensorID) {
  MRectF dispCrop;
  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mDisplay) {
      dispCrop = it.second.mDisplay.getCrop(sensorID);
    }
  }
  return dispCrop;
}

MUINT32 StreamingFeatureRequest::getDisplayTransform(MUINT32 sensorID) {
  MUINT32 dispTransform;
  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mDisplay) {
      dispTransform = it.second.mDisplay.getTransform(sensorID);
    }
  }
  return dispTransform;
}

MRectF StreamingFeatureRequest::getPhysicalCrop(SFPIO::GroupID gid,
                                                MUINT32 sensorID) {
  return mSFPIO.mGroupOut.at(gid).mPhysical.getCrop(sensorID);
}

MUINT32 StreamingFeatureRequest::getPhysicalTransform(SFPIO::GroupID gid,
                                                      MUINT32 sensorID) {
  return mSFPIO.mGroupOut.at(gid).mPhysical.getTransform(sensorID);
}

MBOOL StreamingFeatureRequest::hasGeneralOutput() const {
  return mHasGeneralOutput;
}

MBOOL StreamingFeatureRequest::hasDisplayOutput() const {
  MBOOL ret = MFALSE;
  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mDisplay) {
      ret = MTRUE;
      break;
    }
  }
  return ret;
}

MBOOL StreamingFeatureRequest::hasFDOutput() const {
  MBOOL ret = MFALSE;
  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mFD) {
      ret = MTRUE;
      break;
    }
  }
  return ret;
}

MBOOL StreamingFeatureRequest::hasRecordOutput() const {
  MBOOL ret = MFALSE;
  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mRecord) {
      ret = MTRUE;
      break;
    }
  }
  return ret;
}

MBOOL StreamingFeatureRequest::hasGroupAOutput() const {
  return mSFPIO.mGroupOut.count(SFPIO::GroupID::OUT_A);
}

MBOOL StreamingFeatureRequest::hasGroupBOutput() const {
  return mSFPIO.mGroupOut.count(SFPIO::GroupID::OUT_B);
}

MBOOL StreamingFeatureRequest::hasExtraOutput() const {
  MBOOL ret = MFALSE;
  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mExtra.size()) {
      ret = MTRUE;
      break;
    }
  }
  return ret;
}

MBOOL StreamingFeatureRequest::hasPhysicalOutput(SFPIO::GroupID gid) const {
  return mSFPIO.mGroupOut.count(gid) &&
         mSFPIO.mGroupOut.at(gid).mPhysical;
}

MBOOL StreamingFeatureRequest::hasAsyncSrc() const {
  return mAsyncSrcBuf != NULL;
}

MVOID StreamingFeatureRequest::setSyncHubPair(const SyncHubPair& prevSync,
                                              const SyncHubPair& currSync) {
  mPrevSync = prevSync;
  mCurrSync = currSync;
}

MVOID StreamingFeatureRequest::markFetchInputFailed() {
  mIsFetchInputFailed = MTRUE;
}

MVOID StreamingFeatureRequest::setGSyncBokeh(const P2G::LazySync& prevBokSync,
                                             const P2G::LazySync& currBokSync) {
  mPrevBokSync = prevBokSync;
  mCurrBokSync = currBokSync;
}

MVOID StreamingFeatureRequest::setFenceEarlyWarpEnq(
                                      const P2G::LazyHwFence& prevFence,
                                      const P2G::LazyHwFence& recFence) {
  mEarlyWarpEnqFence_P = prevFence;
  mEarlyWarpEnqFence_R = recFence;
}

MVOID StreamingFeatureRequest::setDumpProp(MINT32 start,
                                           MINT32 count,
                                           MBOOL byRecordNo,
                                           MINT32 dumpLevel,
                                           MUINT32 dumpGroup) {
  MINT32 debugDumpNo = byRecordNo ? mRecordNo : mRequestNo;
  mNeedDump = (start < 0) || (((MINT32)debugDumpNo >= start) &&
                              (((MINT32)debugDumpNo - start) < count));
  mNeedDump = mNeedDump || mP2DumpType == Feature::P2Util::P2_DUMP_DEBUG;
  mDumpScope.setDumpLevel(static_cast<P2G::DUMP_SCOPE>(dumpLevel));
  mDumpGroupMask = dumpGroup;
}

MVOID StreamingFeatureRequest::setForceIMG3O(MBOOL forceIMG3O) {
  mForceIMG3O = forceIMG3O;
}

MVOID StreamingFeatureRequest::setForceWarpPass(MBOOL forceWarpPass) {
  mForceWarpPass = forceWarpPass;
}

MVOID StreamingFeatureRequest::setForceGpuOut(MUINT32 forceGpuOut) {
  mForceGpuOut = forceGpuOut;
}

MVOID StreamingFeatureRequest::setForceGpuRGBA(MBOOL forceGpuRGBA) {
  mForceGpuRGBA = forceGpuRGBA;
}

MVOID StreamingFeatureRequest::setForcePrintIO(MBOOL forcePrintIO) {
  mForcePrintIO = forcePrintIO;
  mLog = makeRequestLogger(mLog, (mForcePrintIO ? 1 : 0), mRequestNo);
}

MVOID StreamingFeatureRequest::setForcePrintTimer(MBOOL forcePrintTimer) {
  mForcePrintTimer = forcePrintTimer;
}

MVOID StreamingFeatureRequest::setForcePrvCrop(const MRectF& prvCrop) {
  mForcePrvCrop = prvCrop;
}

MVOID StreamingFeatureRequest::setForceRecCrop(const MRectF& recCrop) {
  mForceRecCrop = recCrop;
}

MVOID StreamingFeatureRequest::setEISDumpInfo(const EISSourceDumpInfo& info) {
  mEisDumpInfo = info;
}

MVOID
StreamingFeatureRequest::pushEarlyReleaseSensor(MUINT32 sID) {
  mReleaseSensorIDs.push_back(sID);
}

MBOOL StreamingFeatureRequest::isForceIMG3O() const {
  return mForceIMG3O;
}

const char* StreamingFeatureRequest::getFeatureMaskName() const {
  std::unordered_map<MUINT32, std::string>::const_iterator iter =
      mFeatureMaskNameMap.find(mFeatureMask);

  if (iter == mFeatureMaskNameMap.end()) {
    string str;

    appendVendorTag(str, mFeatureMask);
    appendFSCTag(str, mFeatureMask);
    appendEisTag(str, mFeatureMask);
    appendNoneTag(str, mFeatureMask);
    appendDefaultTag(str, mFeatureMask);

    iter = mFeatureMaskNameMap.insert(std::make_pair(mFeatureMask, str)).first;
  }

  return iter->second.c_str();
}

MBOOL StreamingFeatureRequest::needEIS() const {
  return HAS_EIS(mFeatureMask) && (hasRecordOutput() || needPreviewEIS());
}

MBOOL StreamingFeatureRequest::needPreviewEIS() const {
  return mPipeUsage.supportPreviewEIS();
}

MBOOL StreamingFeatureRequest::needTPIPreYuv() const {
  return HAS_TPI_PRE_YUV(mFeatureMask);
}

MBOOL StreamingFeatureRequest::needTPIYuv() const {
  return HAS_TPI_YUV(mFeatureMask) && hasGeneralOutput();
}

MBOOL StreamingFeatureRequest::needTPIYuv_R() const {
  // need to check!!
  return HAS_TPI_YUV_R(mFeatureMask) && hasRecordOutput();
}

MBOOL StreamingFeatureRequest::needTPIAsync() const {
  return HAS_TPI_ASYNC(mFeatureMask) && hasAsyncSrc();
}

MBOOL StreamingFeatureRequest::needEarlyAsync(MUINT32 hwUsedNum) const {
  return (hwUsedNum < MAX_HW_PORT_COUNT) || !mIsAsyncSrcBufFormatSupported;
}

MBOOL StreamingFeatureRequest::isAsyncSrcBufFormatSupported() const {
  return mIsAsyncSrcBufFormatSupported;
}

MBOOL StreamingFeatureRequest::needWarp() const {
  return needEIS();
}

MBOOL StreamingFeatureRequest::needEarlyDisplay() const {
  return HAS_EIS(mFeatureMask) && !needPreviewEIS();
}

MBOOL StreamingFeatureRequest::needP2AEarlyDisplay() const {
  return needEarlyDisplay() && !needTPIYuv();
}

MBOOL StreamingFeatureRequest::skipMDPDisplay() const {
  return needEarlyDisplay();
}

MBOOL StreamingFeatureRequest::needFSC() const {
  return mPipeUsage.supportFSC() && HAS_FSC(mFeatureMask);
}

MBOOL StreamingFeatureRequest::needDump() const {
  return mNeedDump;
}

MBOOL StreamingFeatureRequest::needGroupDump(const GID& gid) const {
  return (mDumpGroupMask & (1 << gid));
}

MBOOL StreamingFeatureRequest::needNddDump() const {
  return mP2DumpType == Feature::P2Util::P2_DUMP_NDD && mP2Pack.isValid();
}

MBOOL StreamingFeatureRequest::needRegDump() const {
  return needDump() || needNddDump();
}

P2G::DumpScope StreamingFeatureRequest::getDumpScope() const {
  return mDumpScope;
}

SENSOR_ID StreamingFeatureRequest::getMasterID() const {
  return mMasterID;
}

MBOOL StreamingFeatureRequest::isMaster(const SENSOR_ID &sensorID) const {
  return sensorID == mMasterID;
}

MBOOL StreamingFeatureRequest::needTOF() const {
  return mPipeUsage.supportTOF();
}

MUINT32 StreamingFeatureRequest::needTPILog() const {
  return mTPILog;
}

MUINT32 StreamingFeatureRequest::needTPIDump() const {
  return mTPIDump;
}

MUINT32 StreamingFeatureRequest::needTPIScan() const {
  return mTPIScan;
}

MUINT32 StreamingFeatureRequest::needTPIBypass() const {
  return mTPIBypass;
}

MUINT32 StreamingFeatureRequest::needTPIBypass(unsigned tpiNodeID) const {
  return mTPIBypass || !mTPIFrame.needNode(tpiNodeID);
}

IMetadata* StreamingFeatureRequest::getAppMeta() const {
  /*
  for (const auto& it : mSFPIO.mSensorIn) {
    return it.second.mAppIn;
  }
  */
  if (!mSFPIO.mSensorIn.empty()) {
    return mSFPIO.mSensorIn.begin()->second.mAppIn;
  }
  return NULL;
}

IMetadata* StreamingFeatureRequest::getP1AppMeta(const SENSOR_ID& sID) const {
  if (mSFPIO.mSensorIn.count(sID)) {
    auto& cbHalMetaHolder = mSFPIO.mSensorIn.at(sID).mP1App;
    if (cbHalMetaHolder) {
      cbHalMetaHolder->doAcquire();
      return cbHalMetaHolder->mMetadataPtr;
    }
  }
  return NULL;
}

IMetadata* StreamingFeatureRequest::getHalMeta(const SENSOR_ID& sID) const {
  if (mSFPIO.mSensorIn.count(sID)) {
    auto& cbHalMetaHolder = mSFPIO.mSensorIn.at(sID).mHalIn;
    if (cbHalMetaHolder) {
      cbHalMetaHolder->doAcquire();
      return cbHalMetaHolder->mMetadataPtr;
    }
  }
  return NULL;
}

MVOID StreamingFeatureRequest::getTPIMeta(TPIRes& res) const {
  // TODO(P2G) master ID may change after pre-TPI ??
  int count = 0;
  for (const auto& it : mSFPIO.mSensorIn) {
    if (it.first == mMasterID) {
      res.setMeta(TPI_META_ID_MTK_IN_APP, it.second.mAppIn);
      // P1HAL & P1App acquire metadata from CBMetaHolder
      auto cbHalMetaHolder = it.second.mHalIn;
      res.setMeta(TPI_META_ID_MTK_IN_P1_HAL, cbHalMetaHolder->mMetadataPtr,
                  it.first.u32());
      auto cbP1AppMetaHolder = it.second.mP1App;
      res.setMeta(TPI_META_ID_MTK_IN_P1_APP, cbP1AppMetaHolder->mMetadataPtr,
                  it.first.u32());
    } else if (mPipeUsage.supportDual()) {
      // P1HAL & P1App acquire metadata from CBMetaHolder
      auto cbHalMetaHolder = it.second.mHalIn;
      if (count < TPIRes::metaIDHAL.size()) {
        res.setMeta(TPIRes::metaIDHAL[count], cbHalMetaHolder->mMetadataPtr,
                    it.first.u32());
      }
      auto cbP1AppMetaHolder = it.second.mP1App;
      if (count < TPIRes::metaIDAPP.size()) {
        res.setMeta(TPIRes::metaIDAPP[count], cbP1AppMetaHolder->mMetadataPtr,
                    it.first.u32());
      }
      count++;
    }
  }

  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mHalOut) {
      res.setMeta(TPI_META_ID_MTK_OUT_P2_HAL, it.second.mHalOut);
      res.setMeta(TPI_META_ID_MTK_OUT_P2_APP, it.second.mAppOut ?
                  it.second.mAppOut : it.second.mPhyAppOut);
      break;
    }
  }
}

MVOID StreamingFeatureRequest::appendMetaResult(const IMetadata* appOut,
                                                const IMetadata* halOut) {
  for (const auto& it : mSFPIO.mGroupOut) {
    if (it.second.mHalOut) {
      if (it.second.mAppOut && appOut) {
        *it.second.mAppOut += *appOut;
      }
      if (it.second.mHalOut && halOut) {
        *it.second.mHalOut += *halOut;
      }
      break;
    }
  }
}

MSizeF StreamingFeatureRequest::getEISMarginPixel() const {
  MRectF region;  // = this->getVar<MRectF>(SFP_VAR::EIS_RRZO_CROP,
                  //   MRectF(0, 0));
  TRACE_FUNC("FSC(%d). RRZO crop(%f,%f)(%fx%f)", needFSC(), region.p.x,
             region.p.y, region.s.w, region.s.h);
  return MSizeF(region.p.x, region.p.y);
}

EISQ_ACTION StreamingFeatureRequest::getEISQAction() const {
  return mEISQState.mAction;
}

MUINT32 StreamingFeatureRequest::getEISQCounter() const {
  return mEISQState.mCounter;
}

MBOOL StreamingFeatureRequest::useWarpPassThrough() const {
  return mForceWarpPass;
}

MUINT32 StreamingFeatureRequest::getAppFPS() const {
  return mAppFPS;
}

MUINT32 StreamingFeatureRequest::getNodeFPS() const {
  return mNodeFPS;
}

MUINT32 StreamingFeatureRequest::getNodeCycleTimeMs() const {
  return mNodeCycleTimeMs;
}

MBOOL StreamingFeatureRequest::needPrintIO() const {
  return mForcePrintIO;
}

MBOOL StreamingFeatureRequest::isMasterChanged() const {
  return mMasterChanged;
}

MINT64 StreamingFeatureRequest::getMasterTimestamp() const {
  return (mMasterID) ? mSFPIO.mSensorIn[mMasterID].mP1Data.mP1TSInfo.mTS : 0;
}

void StreamingFeatureRequest::appendEisTag(string& str,
                                           MUINT32 mFeatureMask) const {
  if (HAS_EIS(mFeatureMask)) {
    if (!str.empty()) {
      str += "+";
    }
    str += TAG_EIS();

    if (mPipeUsage.supportEIS_Q()) {
      str += TAG_EIS_QUEUE();
    }
  }
}

#define APPEND_FEATURE_TAG(f, str, mask) \
  {                                      \
    if (HAS_##f(mask)) {                 \
      if (!str.empty()) {                \
        str += "+";                      \
      }                                  \
      const char* s = TAG_##f();         \
      str += s ? s : "";                 \
    }                                    \
  }

void StreamingFeatureRequest::appendFSCTag(string& str,
                                           MUINT32 mFeatureMask) const {
  APPEND_FEATURE_TAG(FSC, str, mFeatureMask);
}

void StreamingFeatureRequest::appendVendorTag(string& str,
                                              MUINT32 mFeatureMask) const {
  APPEND_FEATURE_TAG(TPI_PRE_YUV, str, mFeatureMask);
  APPEND_FEATURE_TAG(TPI_YUV, str, mFeatureMask);
  APPEND_FEATURE_TAG(TPI_YUV_R, str, mFeatureMask);
  APPEND_FEATURE_TAG(TPI_ASYNC, str, mFeatureMask);
  APPEND_FEATURE_TAG(TPI_APP_DISP, str, mFeatureMask);
  APPEND_FEATURE_TAG(TPI_APP_REC, str, mFeatureMask);
}

#undef APPEND_FEATURE_TAG

void StreamingFeatureRequest::appendNoneTag(string& str,
                                            MUINT32 mFeatureMask) const {
  if (mFeatureMask == 0) {
    str += "NONE";
  }
}

void StreamingFeatureRequest::appendDefaultTag(string& str,
                                               MUINT32 mFeatureMask) const {
  (void)(mFeatureMask);
  if (str.empty()) {
    str += "UNKNOWN";
  }
}

BasicImgData toBasicImgData(const DualBasicImgData& data) {
  return BasicImgData(data.mData.mMaster, data.mRequest);
}

VMDPReqData toVMDPReqData(const DualBasicImgData& data) {
  VMDPReq vmdpReq;
  vmdpReq.mInputImg = data.mData;
  return VMDPReqData(vmdpReq, data.mRequest);
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
