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

#define LOG_TAG "MtkCam/TrackingAFProcessor"

#include <utility>
#include <string>
#include <algorithm>
#include <sstream>

#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h"
#include "mtkcam-interfaces/pipeline/hwnode/DetectNodeFeatures.h"

#include "pipeline/hwnode/DetectNode/processor/TrackingAF/TrackingAFProcessor.h"
#include "pipeline/hwnode/DetectNode/processor/TrackingAF/utils/TrackingAFLog.h"
#include "pipeline/hwnode/MyUtils.h"

/******************************************************************************
 *
 ******************************************************************************/

CAM_ULOG_DECLARE_MODULE_ID(MOD_FD_NODE);

namespace NSCam {
namespace v3 {
namespace pipeline {

using NSCamHW::HwMatrix;
using NSCamHW::HwTransHelper;

TrackingAFProcessor::TrackingAFProcessor(ConstructKey threadId)
  :mCoordTransform(nullptr),
   mTrackingAFImage(),
   mConfigLock(),
   mIsInited(false),
   mIsUnInited(false),
   mPreviousTrackingAFStatus(INIT),
   mPreviousTrackingAFResult() {
  mDebugLog = Utils::Properties::property_get_bool(KEY_DEBUGLOG, false);
  mEnableDebugTouch =
    Utils::Properties::property_get_bool(KEY_DEBUGTOUCH, false);
  MY_LOGD("TrackingAFProcessor +");
  std::stringstream ss;

  ss << threadId;
  mCurrThreadIdStr = ss.str();
}

TrackingAFProcessor::~TrackingAFProcessor() {
  MY_LOGD("TrackingAFProcessor destruct +");
  exitThreadLoop();

  mCoordTransform = nullptr;
  mStereoOTInfoProvider = nullptr;

  if (mpSensorProvider != nullptr) {
    mpSensorProvider->disableSensor(Utils::SENSOR_TYPE_ACCELERATION);
    mpSensorProvider = nullptr;
  }

  MY_LOGD("TrackingAFProcessor destruct -");
}

void
TrackingAFProcessor::init(IDetectInitParams const& params) {
  std::lock_guard<std::mutex> _l(mConfigLock);
  const auto& sensorId = params.openId;

  MY_LOGD("+ TrackingAFProcessor instance: %p, CurrThreadId: %s",
          this, mCurrThreadIdStr.c_str());

  if (!mIsInited) {
    MY_LOGD("mWorkingThread joinable: %d", mWorkingThread.joinable());
    BaseDetectProcessor::init(params);
    mCoordTransform = CoordinateTransform::createInstance();
    mStereoOTInfoProvider = StereoHAL::IStereoOTInfoProvider::getInstance();
    if (mpSensorProvider == nullptr) {
      mpSensorProvider = SensorProvider::createInstance(LOG_TAG);
      if (mpSensorProvider->enableSensor(Utils::SENSOR_TYPE_ACCELERATION, 60)) {
        CAM_ULOGMD("enable SensorProvider success");
      } else {
        CAM_ULOGME("Enable SensorProvider fail");
      }
    }
    mIsInited = true;
    mIsFlush = false;
  }

  if (std::find(mvSensorAll.begin(), mvSensorAll.end(), sensorId)
      == mvSensorAll.end())
    mvSensorAll.push_back(sensorId);
  auto cameraInfo = mCameraInfoMap[sensorId];
  mvp3AHal[sensorId] = mtk::hal3a::IHal3AFlowCtrl::createInstance(sensorId);
  mNormalizedModifier[sensorId] = cameraInfo.sensorPhysicalSize[0] /
                                                 cameraInfo.focalLength;

  MY_LOGD("sensor Id: %d, -", sensorId);
}

void
TrackingAFProcessor::uninit() {
  std::lock_guard<std::mutex> _l(mConfigLock);

  MY_LOGD("+");
  if (mIsUnInited) {
    MY_LOGD("TrackingAFProcessor is uninitialized");
    return;
  }

  mIsUnInited = true;
  mIsSensorZoomRatioNormalized = false;

  MY_LOGD("-");
}

void
TrackingAFProcessor::config(IDetectConfigParams const& params) {
  std::lock_guard<std::mutex> _l(mConfigLock);
  mIsTrackingAF = params.isTrackingAF;

  const auto& sensorId = params.openId;

  mInAItrackingYuvInfoMap[sensorId] = params.inAITrackingYuv;
  mIsEisOn |= params.isEisOn;
  mIsDepth = params.isVsdof;
  mIsVideoMode = params.isVideoMode;
  mIsMDPTZ = params.isMDPTZ;
  mReqFps = params.trackingAFFps;
  mIsEarlyCallback = params.isEarlyCallback;
  mDisplaySize = params.displaySize;
  MY_LOGD_IF(mDebugLog, "isEarlyCallback On: %d", mIsEarlyCallback);
  if (mIsEisOn && mpEISCache == nullptr) {
    mpEISCache = EISCache::getInstance();
    mpEISCache->init();
  }
}

void
TrackingAFProcessor::exitThreadLoop() {
  CAM_ULOGM_FUNCLIFE();
  // flush requests
  {
    MY_LOGI("[Sensor: %d] +", mOpenId);
    std::lock_guard<std::mutex> _l(mRequestQueueLock);
    mRequestQueue.clear();
    MY_LOGI("[Sensor: %d] -", mOpenId);
  }
  // Request working thread to exit
  requestExit();

  MY_LOGI("[Sensor: %d] wait thread exit +", mOpenId);
  if (mWorkingThread.joinable()) {
    mWorkingThread.join();
  }
  MY_LOGI("[Sensor: %d] wait thread exit -", mOpenId);
}

void TrackingAFProcessor::flush() {
  MY_LOGI("[Sensor: %d] +", mOpenId);
  mIsFlush = true;
  {
    std::lock_guard<std::mutex> _l(mRequestQueueLock);
    for (auto& frame : mRequestQueue) {
      if (frame != nullptr)
        frame->callback(frame->frameNo, DetectFeature::AI_TRACKING);
    }
    mRequestQueue.clear();
  }
  MY_LOGI("[Sensor: %d] -", mOpenId);
}

bool TrackingAFProcessor::isFlushed() {
  return mIsFlush;
}

void
TrackingAFProcessor::onProcessFrame(std::shared_ptr<IDetectFrame> pFrame) {
  bool err = false;
  if (pFrame == nullptr) {
    MY_LOGE("pFrame is null");
    return;
  }

  if (!tryGetBuffer(pFrame)) {
    pFrame->callback(pFrame->frameNo, DetectFeature::AI_TRACKING);
    return;
  }

  int mainSensor = -1;

  if (!IMetadata::getEntry(pFrame->inHalMeta,
      MTK_DUALZOOM_REAL_MASTER, mainSensor)) {
    MY_LOGE("Cannot get main sensor");
    pFrame->callback(pFrame->frameNo, DetectFeature::AI_TRACKING);
    return;
  }

  if (mainSensor != pFrame->openId) {
    MY_LOGD("NOT main sensor: %d", pFrame->openId);
    pFrame->callback(pFrame->frameNo, DetectFeature::AI_TRACKING);
    return;
  }

  if (mIsEarlyCallback) {
    if (mPreviousTrackingAFStatus == OBJECT_TRACKING) {
      IMetadata::IEntry trackingRectEntry(MTK_TRACKINGAF_TARGET);
      trackingRectEntry.push_back(
        mPreviousTrackingAFResult, Type2Type<MRect>());
      pFrame->outAppMeta->update(MTK_TRACKINGAF_TARGET, trackingRectEntry);
    } else if (mPreviousTrackingAFStatus == NO_OBJECT) {
      IMetadata::IEntry noObjectEntry(MTK_TRACKINGAF_NOOBJECT);
      int noObject = 1;
      noObjectEntry.push_back(noObject, Type2Type<int>());
      pFrame->outAppMeta->update(MTK_TRACKINGAF_NOOBJECT, noObjectEntry);
    }
    pFrame->earlyCallback(pFrame->frameNo, DetectFeature::AI_TRACKING);
  }

  err = preparePerFrameSetting(pFrame);

  if (pFrame->inAITrackingYuv != nullptr) {
    std::string name{"TrackingAFProcessor"};
    MUINT const usage =
      mcam::eBUFFER_USAGE_SW_READ_OFTEN |
      mcam::eBUFFER_USAGE_HW_CAMERA_READ;

    if (!pFrame->inAITrackingYuv->lockBuf(name.c_str(), usage)) {
      MY_LOGE("Frame %d: Lock image buffer fail!", pFrame->frameNo);
      err = true;
    }

    MetaPack metaPack(pFrame->inAppMeta, pFrame->inHalMeta, pFrame->outAppMeta);
    if (mDebugLog)
      metaPack.printVal();

    if (!err) {
      if (!makeTrackingImage(pFrame->inAITrackingYuv.get(), metaPack)) {
        MY_LOGE("makeTrackingImage fail");
      } else {
        MRectF initROI;
        TrackingAFResult result;

        getInitROI(metaPack, initROI);

        if (!doTracking(metaPack, initROI, result)) {
          MY_LOGE("doTracking fail");
        }

        MY_LOGD_IF(mDebugLog, "mTrackingROI: %f, %f, %f, %f, "
                "mTrackingSmoothROI: %f, %f, %f, %f",
                result.mTrackingROI[0], result.mTrackingROI[1],
                result.mTrackingROI[2], result.mTrackingROI[3],
                result.mTrackingSmoothROI[0], result.mTrackingSmoothROI[1],
                result.mTrackingSmoothROI[2], result.mTrackingSmoothROI[3]);
        convertTrackingMeta(metaPack, result, !mIsEarlyCallback);
      }
    }
    pFrame->inAITrackingYuv->unlockBuf(name.c_str());
  } else {
    MY_LOGE("frameNo: %d, AITrackingYuv is null", mFrameNo);
  }
  pFrame->callback(pFrame->frameNo, DetectFeature::AI_TRACKING);
}

bool TrackingAFProcessor::tryGetBuffer(std::shared_ptr<IDetectFrame> pFrame) {
  if (!tryGetAITrackingYuv(pFrame)) {
      MY_LOGE("get aiyuv fail!");
  }

  if (!tryGetInputMetaBuffer(pFrame) || !tryGetOutputMetaBuffer(pFrame)) {
    MY_LOGE("get meta fail!");
    return false;
  }
  return true;
}

bool
TrackingAFProcessor::tryGetAITrackingYuv(std::shared_ptr<IDetectFrame> pFrame) {
  if (pFrame == nullptr) {
    MY_LOGE("Unexpected null frame");
    return false;
  }

  if (pFrame->inAITrackingYuvStreamBuffer == nullptr) {
    MY_LOGE("Unexpected null aiyuv stream buffer of frame %d, "
      "please check DetectNode tryGetAITrackingYuv()", pFrame->frameNo);
    return false;
  }

  std::shared_ptr<IImageBufferHeap> inAITrackingYuvBufferHeap =
    pFrame->inAITrackingYuvStreamBuffer->tryReadLock(pFrame->nodeName,
                                                     true /* async */);
  if (inAITrackingYuvBufferHeap == nullptr) {
    MY_LOGE("Frame %d: inAITrackingYuvBufferHeap is nullptr",
            pFrame->frameNo);
    return false;
  }

  auto inAITrackingYuvStreamInfo = mInAItrackingYuvInfoMap[pFrame->openId];
  if (inAITrackingYuvStreamInfo == nullptr) {
    MY_LOGE("Frame %d: inAITrackingYuvStreamInfo is nullptr",
            pFrame->frameNo);
    return false;
  }

  std::shared_ptr<IImageBuffer> inAITrackingYuv = nullptr;

  if (inAITrackingYuvStreamInfo->getAllocImgFormat() == NSCam::eImgFmt_BLOB) {
    const ImageBufferInfo& info =
      inAITrackingYuvStreamInfo->getImageBufferInfo();
    size_t bufStridesInBytes[MAXPLANECOUNT] = {0};
    auto& bufPlanes = info.bufPlanes;
    for (size_t i = 0; i < bufPlanes.count; i++) {
      bufStridesInBytes[i] = bufPlanes.planes[i].rowStrideInBytes;
    }
    inAITrackingYuv =
      inAITrackingYuvBufferHeap->createImageBuffer_FromBlobHeap(
        0, info.imgFormat, MSize(info.imgWidth, info.imgHeight),
        bufStridesInBytes);
  } else {
    inAITrackingYuv = inAITrackingYuvBufferHeap->createImageBuffer();
  }

  if (inAITrackingYuv == nullptr) {
    MY_LOGE("Frame %d: Create input image buffer fail!", pFrame->frameNo);
    return false;
  }
  pFrame->inAITrackingYuv = inAITrackingYuv;
  return true;
}

bool
TrackingAFProcessor::tryGetInputMetaBuffer(
  std::shared_ptr<IDetectFrame> pFrame) {
  if (pFrame == nullptr) {
    MY_LOGE("Unexpected null frame");
    return false;
  }

  IMetadata* inAppMeta = nullptr;
  if (pFrame->inAppMetaStreamBuffer != nullptr) {
    inAppMeta =
      pFrame->inAppMetaStreamBuffer->tryReadLock(pFrame->nodeName,
                                           true /* async */);
    if (inAppMeta == nullptr) {
      MY_LOGE("Frame %d: inAppMeta is nullptr!", pFrame->frameNo);
      return false;
    }
  } else {
    MY_LOGE("Unexpected null frame or null input meta stream buffer "
      "of frame %d, please check DetectNode tryGetInputMetadata()",
      pFrame->frameNo);
    return false;
  }
  pFrame->inAppMeta = inAppMeta;

  IMetadata* inHalMeta = nullptr;
  if (pFrame->inHalMetaStreamBuffer != nullptr) {
    inHalMeta =
      pFrame->inHalMetaStreamBuffer->tryReadLock(pFrame->nodeName,
                                                 true /* async */);
    if (inHalMeta == nullptr) {
      MY_LOGE("Frame %d: inHalMeta is nullptr!", pFrame->frameNo);
      return false;
    }
  } else {
    MY_LOGE("Unexpected null frame or null input meta stream buffer "
      "of frame %d, please check DetectNode tryGetInputMetadata()",
      pFrame->frameNo);
    return false;
  }
  pFrame->inHalMeta = inHalMeta;
  return true;
}

bool
TrackingAFProcessor::tryGetOutputMetaBuffer(
  std::shared_ptr<IDetectFrame> pFrame) {
  if (pFrame == nullptr) {
    MY_LOGE("Unexpected null frame");
    return false;
  }

  IMetadata* outAppMeta = nullptr;
  if (pFrame->outAppMetaStreamBuffer != nullptr) {
    outAppMeta =
      pFrame->outAppMetaStreamBuffer->tryReadLock(pFrame->nodeName,
                                                  true /* async */);
    if (outAppMeta == nullptr) {
      MY_LOGE("Frame %d: outAppMeta is nullptr!", pFrame->frameNo);
      return false;
    }
  } else {
    MY_LOGE("Unexpect null frame or null output meta stream buffer "
      "of frame %d, please check DetectNode tryGetOutputMetadata()",
      pFrame->frameNo);
    return false;
  }
  pFrame->outAppMeta = outAppMeta;
  return true;
}

bool
TrackingAFProcessor::preparePerFrameSetting(
        std::shared_ptr<IDetectFrame> pFrame) {
  bool err = false;
  const auto& sensorId = pFrame->openId;
  mMainSensorId = pFrame->openId;
  mFrameNo = pFrame->frameNo;
  StreamId_T const streamIdOfInAITrackingYuv =
      (mInAItrackingYuvInfoMap[sensorId] != nullptr)
          ? mInAItrackingYuvInfoMap[sensorId]->getStreamId()
          : -1;

  if (streamIdOfInAITrackingYuv != -1) {
    auto AIYuvCrop = getP1AITrackingYuvCrop(pFrame->inHalMeta,
                                          streamIdOfInAITrackingYuv);
    if (AIYuvCrop) {
      mAIYuvCrop = AIYuvCrop.value();
    } else {
      MY_LOGE("Cannot get P1AITrackingYuv crop");
      err = true;
    }
  } else {
    MY_LOGE("streamIdOfInAITrackingYuv not found");
    err = true;
  }

  if (!mIsSensorZoomRatioNormalized) {
    std::sort(mvSensorAll.begin(), mvSensorAll.end(),
        [](int32_t s1, int32_t s2)
        { return s1 > s2;});

    for (const auto& id : mvSensorAll) {
      if (mvSensorAll.back() >= 0) {
        mNormalizedModifier[id] /= mNormalizedModifier[mvSensorAll.back()];
        MY_LOGD_IF(mDebugLog,
                  "mNormalizedModifier[%d]: %f",
                  id, mNormalizedModifier[id]);
      }
    }
    mIsSensorZoomRatioNormalized = true;
  }
  return err;
}

bool
TrackingAFProcessor::makeTrackingImage(IImageBuffer* inAITrackingYuv,
                                       const MetaPack& metaPack) {
  IImageBuffer* imgi = inAITrackingYuv;

  if (imgi == nullptr) {
    MY_LOGE("AIYuv null");
    return false;
  }
  mTrackingAFImage = TrackingAFImage();
  mTrackingAFImage.mWidth = imgi->getImgSize().w;
  mTrackingAFImage.mHeight = imgi->getImgSize().h;
  MY_LOGD_IF(mDebugLog, "AiTrackingYuv imgi size: %dx%d",
             imgi->getImgSize().w, imgi->getImgSize().h);
  mTrackingAFImage.mImgPlanes = imgi->getPlaneCount();

  if (mTrackingAFImage.mImgPlanes == 2) {
    mTrackingAFImage.mAddr[0] = reinterpret_cast<MUINT8*>(imgi->getBufVA(0));
    mTrackingAFImage.mAddr[1] = reinterpret_cast<MUINT8*>(imgi->getBufVA(1));
  } else if (mTrackingAFImage.mImgPlanes == 1) {
    mTrackingAFImage.mAddr[0] = reinterpret_cast<MUINT8*>(imgi->getBufVA(0));
  }
  MINT64 timestamp = metaPack.timeStamp.isValid? metaPack.timeStamp.val : 0;
  int sensorRot = calculateRotateDegree();
  mTrackingAFImage.mTimestamp = timestamp;
  MY_LOGD_IF(mDebugLog, "TrackingAFProcessor image timestamp: %ld",
             mTrackingAFImage.mTimestamp);

  mTrackingAFImage.mSensorRotate = sensorRot;
  mTrackingAFImage.mSensorID = toU32(mMainSensorId);
  mTrackingAFImage.mRequestNo = mFrameNo;

  // Get camera features
  mTrackingAFImage.mCamFeatures = 0;
  if (mIsDepth)
    mTrackingAFImage.mCamFeatures |= FeatureFlags::CAM_DEPTH;
  if (mIsMDPTZ)
    mTrackingAFImage.mCamFeatures |= FeatureFlags::CAM_MDPTZ;
  if (mIsTrackingAF)
    mTrackingAFImage.mCamFeatures |= FeatureFlags::CAM_TRACKING_FOCUS;
  if (mIsVideoMode)
    mTrackingAFImage.mCamFeatures |= FeatureFlags::CAM_VIDEO_MODE;

  // Get zoom ratio
  float sensorZoomRatio = 0.0;
  MSize fullSize = MSize(mAIYuvCrop.p.x * 2 + mAIYuvCrop.s.w,
                          mAIYuvCrop.p.y * 2 + mAIYuvCrop.s.h);
  if (mAIYuvCrop.s.w != 0 && mNormalizedModifier[mMainSensorId] != 0)
    sensorZoomRatio = static_cast<float>(fullSize.w) /
                        static_cast<float>(mAIYuvCrop.s.w) /
                              mNormalizedModifier[mMainSensorId];
  MY_LOGD_IF(mDebugLog, "refRatio: %f", sensorZoomRatio);
  mTrackingAFImage.mSensorZoomRatio = sensorZoomRatio;

  // get face from container
  if (mFDContainerWrapperPtr == nullptr && metaPack.sensorMode.isValid) {
    const MUINT32 sensorID = toU32(mMainSensorId);
    mFDContainerWrapperPtr =
        FDContainerWrapper::createInstancePtr(metaPack.sensorMode.val,
                                                                     sensorID);
  }
  FDContainerWrapper::FaceDataPtr facePtr = nullptr;
  MtkCameraFaceMetadata* pDetectedFaces = nullptr;
  if (mFDContainerWrapperPtr != nullptr && metaPack.timeStamp.isValid) {
    facePtr = mFDContainerWrapperPtr->getFacePtr(metaPack.timeStamp.val);
  }
  if (facePtr != nullptr && (*facePtr).size() > 0) {
    FD_DATATYPE* pFdData = (*facePtr).back();
    mFDContainerWrapperPtr->trans2TGDomain(pFdData);
    pDetectedFaces = &pFdData->facedata;
    mTrackingAFImage.mvFaceMetaPtr = pDetectedFaces;
  } else {
    MY_LOGD_IF(mDebugLog, "facePtr == nullptr %d", facePtr == nullptr);
    if (facePtr != nullptr) {
      MY_LOGD_IF(mDebugLog, "(*facePtr).size: %zu", (*facePtr).size());
    }
  }

  mTrackingAFImage.mFps = mReqFps;
  return true;
}

void
TrackingAFProcessor::getInitROI(const MetaPack& metaPack,
                                MRectF& initROI) {
  MUINT8 touchTrigger = metaPack.AFTrigger.isValid ?
                        metaPack.AFTrigger.val :
                        0;
  // get touch region
  // touchRect: MRect(MPoint(left, top), MSize(right, bottom))
  MRect touchRect;

  if (mStereoOTInfoProvider) {
    StereoHAL::OTInfoQueryParam query(StereoHAL::eOTInfoRequest::REQ_GET_GF,
                                      mFrameNo);
    mStereoOTInfoProvider->getOTInfo(query);
    if (query._gfOTInfo._status != StereoHAL::eGFInfoStatus::STATUS_NEUTRAL &&
        query._gfOTInfo._status != StereoHAL::eGFInfoStatus::STATUS_INVALID) {
      MY_LOGD_IF(mDebugLog, "Tracking triggered by Depth: %s",
                  query._gfOTInfo.toStr().c_str());
      touchRect = query._gfOTInfo._triggerRoi;

      if (query._gfOTInfo._status == StereoHAL::eGFInfoStatus::STATUS_TURN_OFF)
        mTrackingAFImage.mCancelTracking = true;
    }
  }

  if (metaPack.TrackingAFRegion.isValid) {
    touchRect = metaPack.TrackingAFRegion.val;
    MY_LOGD("Use TrackingFocus touch!");
  }

  if (touchTrigger && mEnableDebugTouch) {
    if (metaPack.AFRegion.isValid) {
      touchRect = metaPack.AFRegion.val;
      MY_LOGD("Use default touch AF!");
    }
  }

  if (touchRect.p.x == 0 && touchRect.s.w == 0 &&
    touchRect.p.y == 0 && touchRect.s.h == 0 ) {
    return;
  } else {
    MY_LOGD("touchTrigger! "
            "touch Left(%d) Top(%d) Right(%d) Bottom!(%d)",
            touchRect.p.x, touchRect.p.y, touchRect.s.w, touchRect.s.h);
  }

  MRectF touchRectOut;
  bool ret = coordinateTrans(metaPack, touchRect, touchRectOut);

  if (ret && (initROI.s.w == 0 || initROI.s.h == 0)) {
    initROI = touchRectOut;
  }

  MY_LOGD_IF(mDebugLog, "initROI: %f, %f, %fx%f",
            initROI.p.x, initROI.p.y,
            initROI.s.w, initROI.s.h);
}

bool
TrackingAFProcessor::coordinateTrans(const MetaPack& metaPack,
                                     const MRect& touchIn,
                                     MRectF& touchOut) {
  bool ret = true;
  auto peelOffEISMargin = [&](float& point, float ratio) {
    float dis = point - 0.5;
    dis = ratio * dis;
    point = 0.5 + dis;
  };

  MRectF UIcropRegion;
  if (metaPack.scalerCropRegion.isValid) {
    UIcropRegion = toMRectF(metaPack.scalerCropRegion.val);
  } else {
    ret = false;
    MY_LOGW("cannot get UIcropRegion");
  }
  #define _FLOAT static_cast<float>
  float middleX = (_FLOAT(touchIn.p.x + touchIn.s.w)/2.0 -
                                         UIcropRegion.p.x) / UIcropRegion.s.w;
  float middleY = (_FLOAT(touchIn.p.y + touchIn.s.h)/2.0 -
                                         UIcropRegion.p.y) / UIcropRegion.s.h;
  float middleWidth = _FLOAT(touchIn.s.w - touchIn.p.x) / UIcropRegion.s.w;
  float middleHeight = _FLOAT(touchIn.s.h - touchIn.p.y) / UIcropRegion.s.h;
  float warpOutWidthRatio = 0;
  float warpOutHeightRatio = 0;
  if (mpEISCache) {
    const auto& eisCrop = mpEISCache->getEISCrop();
    warpOutWidthRatio =
      _FLOAT(eisCrop.warpOutSize.w) / eisCrop.warpInSize.w;
    warpOutHeightRatio =
      _FLOAT(eisCrop.warpOutSize.h) / eisCrop.warpInSize.h;
  }
  float eisWidthRatio = mIsEisOn ? warpOutWidthRatio : 1.0;
  float eisHeightRatio = mIsEisOn ? warpOutHeightRatio : 1.0;
  #undef _FLOAT
  MY_LOGD_IF(mDebugLog, "eisWidthRatio, eisHeightRatio: %f, %f", eisWidthRatio,
             eisHeightRatio);
  if (eisWidthRatio > 0 && eisHeightRatio > 0) {
    peelOffEISMargin(middleX, eisWidthRatio);
    peelOffEISMargin(middleY, eisHeightRatio);
  }
  middleX *= mTrackingAFImage.mWidth;
  middleY *= mTrackingAFImage.mHeight;
  middleWidth *= (mTrackingAFImage.mWidth * eisWidthRatio);
  middleHeight *= (mTrackingAFImage.mHeight * eisHeightRatio);

  touchOut.p.x = middleX - middleWidth/2;
  touchOut.p.y = middleY - middleHeight/2;
  touchOut.s.w = middleWidth;
  touchOut.s.h = middleHeight;

  return ret;
}

bool
TrackingAFProcessor::doTracking(const MetaPack& metaPack,
                                const MRectF& initROI,
                                TrackingAFResult& result) {
  bool ret = true;
  bool reset = false;

  if (mIsTrackingAF) {
    if (metaPack.TrackingAFCancel.isValid)
      reset = !!metaPack.TrackingAFCancel.val;
  }
  MY_LOGD("reset: %d", reset);
  mTrackingAFImage.mTouchInfo[0] = initROI.p.x;
  mTrackingAFImage.mTouchInfo[1] = initROI.p.y;
  mTrackingAFImage.mTouchInfo[2] = initROI.s.w;
  mTrackingAFImage.mTouchInfo[3] = initROI.s.h;
  mTrackingAFImage.mCancelTracking |= reset;

  ret = mTrackingAFCore.process(mTrackingAFImage, result);

  result.mTrackingROI[0] /= mTrackingAFImage.mWidth;
  result.mTrackingROI[1] /= mTrackingAFImage.mHeight;
  result.mTrackingROI[2] /= mTrackingAFImage.mWidth;
  result.mTrackingROI[3] /= mTrackingAFImage.mHeight;
  result.mTrackingSmoothROI[0] /= mTrackingAFImage.mWidth;
  result.mTrackingSmoothROI[1] /= mTrackingAFImage.mHeight;
  result.mTrackingSmoothROI[2] /= mTrackingAFImage.mWidth;
  result.mTrackingSmoothROI[3] /= mTrackingAFImage.mHeight;
  return ret;
}

std::optional<MRect>
TrackingAFProcessor::getP1AITrackingYuvCrop(IMetadata* pInpMetadataHalResult,
                                            StreamId_T streamId) {
  std::unordered_map<NSCam::StreamId_T, std::pair<MRect, MSize>> streamCropMap;
  bool getP1CropSucceed =
      NSCam::v3::Meta2CropAndDstSize(pInpMetadataHalResult, streamCropMap);

  if (getP1CropSucceed) {
    auto iter = streamCropMap.find(streamId);
    if (iter != streamCropMap.end()) {
      MRect AIYuvCrop = iter->second.first;

      MY_LOGD_IF(mDebugLog, "aiyuv CropRegion: p.x:%d, p.y:%d, s.w:%d, s.h:%d",
                AIYuvCrop.p.x, AIYuvCrop.p.y, AIYuvCrop.s.w, AIYuvCrop.s.h);
      return AIYuvCrop;
    }
  }

  return std::nullopt;
}

MRectF
TrackingAFProcessor::getTrackingROIOnTargetDomain(const MRectF& trackingROI,
                                                  const MRectF& targetDomain) {
  MRectF resultROI;

  resultROI.p.x = trackingROI.p.x * targetDomain.s.w + targetDomain.p.x;
  resultROI.p.y = trackingROI.p.y * targetDomain.s.h + targetDomain.p.y;
  resultROI.s.w = resultROI.p.x + trackingROI.s.w * targetDomain.s.w;
  resultROI.s.h = resultROI.p.y + trackingROI.s.h * targetDomain.s.h;

  return resultROI;
}

std::vector<MPoint>
TrackingAFProcessor::getWarpInDomainROIPoints(const MRectF& trackingROI) {
  MRect trackingROIOnWarpIn;
  MRect aiYuvCropOnWarpIn;

  mCoordTransform->transTGCropToWarpInDomain(
    mpEISCache, mAIYuvCrop, aiYuvCropOnWarpIn);
  trackingROIOnWarpIn = toMRect(
    getTrackingROIOnTargetDomain(trackingROI, toMRectF(aiYuvCropOnWarpIn)));

  return std::move(std::vector<MPoint>{
                  {trackingROIOnWarpIn.p.x, trackingROIOnWarpIn.p.y},
                  {trackingROIOnWarpIn.s.w, trackingROIOnWarpIn.s.h}});
}

void TrackingAFProcessor::convertTrackingMeta(const MetaPack& metaPack,
                                              const TrackingAFResult& result,
                                              bool needToUpdateMeta) {
  IMetadata* OutAppMetadata = metaPack.outAppMeta;

  if (OutAppMetadata == nullptr) return;

  const MUINT32 sensorID = toU32(mMainSensorId);

  MRectF trackingROI = MRectF(
      MPointF(result.mTrackingSmoothROI[0], result.mTrackingSmoothROI[1]),
      MSizeF(result.mTrackingSmoothROI[2], result.mTrackingSmoothROI[3]));
  MRectF trackingROINoSmooth = MRectF(
                    MPointF(result.mTrackingROI[0], result.mTrackingROI[1]),
                    MSizeF(result.mTrackingROI[2], result.mTrackingROI[3]));
  MRectF uiTrackingROI, UIcropRegion, AFcropRegion;

  if (metaPack.sensorMode.isValid) {
    HwTransHelper trans(sensorID);
    if (!trans.getMatrixToActive(metaPack.sensorMode.val, mSensor2Active)) {
      MY_LOGW("can not get mSensor2Active");
      return;
    }
    MRect UIcropRegionI;
    MRect appScalarCrop = metaPack.scalerCropRegion.val;

    mSensor2Active.transform(mAIYuvCrop, UIcropRegionI);
    AFcropRegion = toMRectF(mAIYuvCrop);

    if (mIsEisOn) {
      std::vector<MPoint> trackingROIOutPoints =
                            getWarpInDomainROIPoints(trackingROI);

      MY_LOGD_IF(mDebugLog,
              "tracking ROI on warp in: %d, %d, %d, %d",
              trackingROIOutPoints[0].x, trackingROIOutPoints[0].y,
              trackingROIOutPoints[1].x, trackingROIOutPoints[1].y);
      mCoordTransform->eisWarpTransform(
        mpEISCache, appScalarCrop, trackingROIOutPoints, 1);

      uiTrackingROI = toMRectF(
                        MRect(MPoint(trackingROIOutPoints[0]),
                              MSize(trackingROIOutPoints[1].x,
                                    trackingROIOutPoints[1].y)));
      MY_LOGD_IF(mDebugLog,
       "uitracking ROI data: %f, %f, %f, %f",
        uiTrackingROI.p.x, uiTrackingROI.p.y,
        uiTrackingROI.s.w, uiTrackingROI.s.h);
    } else if (metaPack.scalerCropRegion.isValid &&
               sensorID != mvSensorAll.back()) {
      MRect mainCamActiveArray;

      mainCamActiveArray.p.x = 0;
      mainCamActiveArray.p.y = 0;
      mainCamActiveArray.s.w = appScalarCrop.s.w + (appScalarCrop.p.x * 2);
      mainCamActiveArray.s.h = appScalarCrop.s.h + (appScalarCrop.p.y * 2);

      UIcropRegionI.s.w = mainCamActiveArray.s.w /
                                              mTrackingAFImage.mSensorZoomRatio;
      UIcropRegionI.s.h = mainCamActiveArray.s.h /
                                              mTrackingAFImage.mSensorZoomRatio;
      UIcropRegionI.p.x = (mainCamActiveArray.s.w - UIcropRegionI.s.w) / 2;
      UIcropRegionI.p.y = (mainCamActiveArray.s.h - UIcropRegionI.s.h) / 2;
    }
    UIcropRegion = toMRectF(UIcropRegionI);
  }

  if (!mIsEisOn) {
    uiTrackingROI = getTrackingROIOnTargetDomain(trackingROI, UIcropRegion);
    MY_LOGD_IF(mDebugLog, "tracking ROI data: %f, %f, %f, %f",
              trackingROI.p.x, trackingROI.p.y,
              trackingROI.s.w, trackingROI.s.h);
    MY_LOGD_IF(mDebugLog,
              "uitracking ROI data: %f, %f, %f, %f",
              uiTrackingROI.p.x, uiTrackingROI.p.y,
              uiTrackingROI.s.w, uiTrackingROI.s.h);
  }

  MRect trackingRect3A, trackingRect3ANoSmooth;

  auto sendOTInfoToDepthAnd3A = [&](bool isBadROI) {
    MRect trackingBox = isBadROI ? MRect(0, 0) : trackingRect3ANoSmooth;
    MRect trackingSmoothBox = isBadROI ? MRect(0, 0) : trackingRect3A;
    MFLOAT trustValue = isBadROI ? 0.0 : result.mTrustValue;
    OT_INFO_IF::OBJ_CATEGORY_ENUM objType = isBadROI ?
                    OT_INFO_IF::OBJ_OTHERS :
                    static_cast<OT_INFO_IF::OBJ_CATEGORY_ENUM>(result.mObjType);
    ObjectTrackingInfo info {
      .i4TrackingBox = {trackingBox.p.x, trackingBox.p.y,
                        trackingBox.s.w, trackingBox.s.h},
      .i4TrackingSmoothBox = {trackingSmoothBox.p.x, trackingSmoothBox.p.y,
                              trackingSmoothBox.s.w, trackingSmoothBox.s.h},
      .fTrustValue = trustValue,
      .i4ObjType = objType,
      .u8image_timestamp = result.mTimestamp,
      .i4FrameNum = static_cast<int32_t>(mFrameNo),
    };

    if (!isBadROI) {
      MSize prevSize = mDisplaySize;
      MRect appCrop = metaPack.scalerCropRegion.val;
      float prevWHratio = static_cast<float>(prevSize.w) / prevSize.h;
      float cropWHratio = static_cast<float>(appCrop.s.w) / appCrop.s.h;
      if (prevWHratio > cropWHratio) {
        appCrop.s.h = appCrop.s.w / prevWHratio;
        appCrop.p.y += (metaPack.scalerCropRegion.val.s.h - appCrop.s.h) / 2;
      } else if (prevWHratio < cropWHratio) {
        appCrop.s.w = appCrop.s.h * prevWHratio;
        appCrop.p.x += (metaPack.scalerCropRegion.val.s.w - appCrop.s.w) / 2;
      }
      refineOTAFRect(toMRect(uiTrackingROI), appCrop, info);
    }

    if (mStereoOTInfoProvider) {
      std::string debugMsg = "req(" + std::to_string(mFrameNo) + ") ";

      if (isBadROI)
        debugMsg += "push invalid OT result to DepthNode container";
      else
        debugMsg += "push OT result to DepthNode container";
      mStereoOTInfoProvider->setOTInfo(mFrameNo, info);
      MY_LOGD_IF(mDebugLog, "%s", debugMsg.c_str());
    }

    if (mvp3AHal.count(sensorID) && mvp3AHal[sensorID]) {
      MY_LOGD_IF(mDebugLog, "set setOTInfo info");
      mvp3AHal[sensorID]->setOTInfo(info);
      printAFInfo(info);
    }
  };

  bool roiAllOutside = uiTrackingROI.p.x <= UIcropRegion.p.x + 1 &&
             uiTrackingROI.p.y <= UIcropRegion.p.y + 1  &&
             uiTrackingROI.s.w >= UIcropRegion.p.x + UIcropRegion.s.w - 1  &&
             uiTrackingROI.s.h >= UIcropRegion.p.y + UIcropRegion.s.h - 1;
  bool roiSizeAbnormal = (uiTrackingROI.s.w - uiTrackingROI.p.x == 0 ||
                          uiTrackingROI.s.h - uiTrackingROI.p.y == 0);
  bool isBadROI = roiAllOutside || roiSizeAbnormal;
  if (isBadROI) {
    MY_LOGW_IF(mDebugLog, "bad ROI data: %f, %f, %f, %f", uiTrackingROI.p.x,
               uiTrackingROI.p.y, uiTrackingROI.s.w, uiTrackingROI.s.h);

    // update noobject meta
    if (result.mErrCode == ErrCode::EXPECTED_ERR) {
      MY_LOGD("send toast, reqNo: %d", mFrameNo);
      mPreviousTrackingAFStatus = NO_OBJECT;

      if (needToUpdateMeta) {
        IMetadata::IEntry noObjectEntry(MTK_TRACKINGAF_NOOBJECT);
        int noObject = 1;

        noObjectEntry.push_back(noObject, Type2Type<int>());
        OutAppMetadata->update(MTK_TRACKINGAF_NOOBJECT, noObjectEntry);
      }
    } else {
      mPreviousTrackingAFStatus = INIT;
    }
  } else {
    // update Tracking Rect meta
    MRect trackingRect = toMRect(uiTrackingROI);
    mPreviousTrackingAFStatus = OBJECT_TRACKING;
    mPreviousTrackingAFResult = trackingRect;

    if (needToUpdateMeta) {
      IMetadata::IEntry trackingRectEntry(MTK_TRACKINGAF_TARGET);
      trackingRectEntry.push_back(trackingRect, Type2Type<MRect>());
      OutAppMetadata->update(MTK_TRACKINGAF_TARGET, trackingRectEntry);
    }

    trackingRect3A =
      toMRect(getTrackingROIOnTargetDomain(trackingROI, AFcropRegion));
    trackingRect3ANoSmooth =
      toMRect(getTrackingROIOnTargetDomain(trackingROINoSmooth, AFcropRegion));
  }
  sendOTInfoToDepthAnd3A(isBadROI);
}

void
TrackingAFProcessor::printAFInfo(ObjectTrackingInfo& info) {
  MY_LOGD_IF(mDebugLog, "[printAFInfo] i4TrackingBox: %d, %d, %d, %d, "
     "i4TrackingSmoothBox: %d, %d, %d, %d, "
     "fTrustValue: %f, "
     "i4ObjType: %d, "
     "u8image_timestamp: %ld, "
     "i4FrameNum: %d",
     info.i4TrackingBox[0], info.i4TrackingBox[1],
     info.i4TrackingBox[2], info.i4TrackingBox[3],
     info.i4TrackingSmoothBox[0], info.i4TrackingSmoothBox[1],
     info.i4TrackingSmoothBox[2], info.i4TrackingSmoothBox[3],
     info.fTrustValue, info.i4ObjType, info.u8image_timestamp, info.i4FrameNum);
}

void TrackingAFProcessor::refineOTAFRect(
    const MRect& aaROI,
    const MRect& cropRegion,
    ObjectTrackingInfo& otInfo) {
  auto outsideType = determineOTRectOuttype(aaROI, cropRegion);
  if (outsideType == OT_ALL_INSIDE) return;
  if (outsideType == OT_ALL_OUTSIDE) {
    std::fill(otInfo.i4TrackingBox, otInfo.i4TrackingBox + 4, 0);
    std::fill(otInfo.i4TrackingSmoothBox, otInfo.i4TrackingSmoothBox + 4, 0);
    otInfo.fTrustValue = 0;
    return;
  }

  std::array<int, 4> aaRectRefine;
  if (outsideType & OT_LEFT_OUT)
    aaRectRefine[0] = cropRegion.p.x - aaROI.p.x;
  if (outsideType & OT_UP_OUT)
    aaRectRefine[1] = cropRegion.p.y - aaROI.p.y;
  if (outsideType & OT_RIGHT_OUT)
    aaRectRefine[2] = cropRegion.p.x + cropRegion.s.w - aaROI.s.w;
  if (outsideType & OT_DOWN_OUT)
    aaRectRefine[3] = cropRegion.p.y + cropRegion.s.h - aaROI.s.h;

  int _aaWidth  = aaROI.s.w - aaROI.p.x;
  int _aaHeight = aaROI.s.h - aaROI.p.y;
  int _afWidth  = otInfo.i4TrackingBox[2] - otInfo.i4TrackingBox[0];
  int _afHeight = otInfo.i4TrackingBox[3] - otInfo.i4TrackingBox[1];

  otInfo.i4TrackingBox[0] += aaRectRefine[0] * _afWidth / _aaWidth;
  otInfo.i4TrackingBox[1] += aaRectRefine[1] * _afHeight / _aaHeight;
  otInfo.i4TrackingBox[2] += aaRectRefine[2] * _afWidth / _aaWidth;
  otInfo.i4TrackingBox[3] += aaRectRefine[3] * _afHeight / _aaHeight;

  _afWidth  = otInfo.i4TrackingSmoothBox[2] - otInfo.i4TrackingSmoothBox[0];
  _afHeight = otInfo.i4TrackingSmoothBox[3] - otInfo.i4TrackingSmoothBox[1];

  otInfo.i4TrackingSmoothBox[0] += aaRectRefine[0] * _afWidth / _aaWidth;
  otInfo.i4TrackingSmoothBox[1] += aaRectRefine[1] * _afHeight / _aaHeight;
  otInfo.i4TrackingSmoothBox[2] += aaRectRefine[2] * _afWidth / _aaWidth;
  otInfo.i4TrackingSmoothBox[3] += aaRectRefine[3] * _afHeight / _aaHeight;
}

void
TrackingAFProcessor::dumpBuffer(IImageBuffer* dumpImage, MUINT32 requestNo) {
  if (!dumpImage) {
    MY_LOGE("dump buffer fail, dumpImage null");
    return;
  }

  char filename[256] = {0};
  NSCam::TuningUtils::FILE_DUMP_NAMING_HINT hint;
  hint.UniqueKey = 0;
  hint.RequestNo = requestNo;
  hint.FrameNo   = requestNo;
  hint.ImgFormat = NSCam::eImgFmt_YUY2;
  hint.ImgWidth = dumpImage->getImgSize().w;
  hint.ImgHeight = dumpImage->getImgSize().h;

  auto DumpBuffer = [&](IImageBuffer* pImgBuf) -> void {
    // extract(&hint, pImgBuf);
    genFileName_YUV(filename, sizeof(filename), &hint,
                    NSCam::TuningUtils::YUV_PORT_CRZO1);
    pImgBuf->saveToFile(filename);
    MY_LOGD_IF(mDebugLog, "Dump image: %s", filename);
  };
  MY_LOGD_IF(mDebugLog, "inbuffer size: %d x %d, format: 0x%x",
             dumpImage->getImgSize().w,
             dumpImage->getImgSize().h,
             dumpImage->getImgFormat());
  DumpBuffer(dumpImage);
}

int TrackingAFProcessor::calculateRotateDegree() {
  SensorData acceDa;
  int PhoneDevRot = 0;
  bool acceDaVd = mpSensorProvider->getLatestSensorData(
                     Utils::SENSOR_TYPE_ACCELERATION, acceDa);

  if (acceDaVd && acceDa.timestamp) {
    float X, Y, Z;
    float OneEightyOverPi = 57.29577957855f;
    float magnitude;
    float angle;
    int ori = 0;
    X = -(acceDa.acceleration[0]);
    Y = -(acceDa.acceleration[1]);
    Z = -(acceDa.acceleration[2]);
    magnitude = X*X + Y*Y;
    mAcceX = Y;
    mAcceY = X;
    if (magnitude * 4 >= Z*Z) {
      angle = atan2(-Y, X) * OneEightyOverPi;
      ori = 180 - round(angle);

      while ( ori >= 360 ) {
        ori -= 360;
      }
      while ( ori < 0 ) {
        ori += 360;
      }

      mAngle = ori;

      if ( ori >= 45 && ori < 135 ) {
        ori = 90;
      } else if ( ori >= 135 && ori < 225 ) {
        ori = 180;
      } else if ( ori >= 225 && ori < 315 ) {
        ori = 270;
      } else {
        ori = 0;
      }
      PhoneDevRot = ori + mSensorRot;
    } else {
      MY_LOGW("magnitude too small, cannot trust");
    }
  }
  return PhoneDevRot;
}

std::shared_ptr<TrackingAFProcessor>
TrackingAFProcessor::getInstance(ConstructKey threadId) {
  std::lock_guard<std::mutex> _l(mMultitonLock);
  std::stringstream ss;

  ss << threadId;
  MY_LOGD("Construct thread: %s", ss.str().c_str());

  if (instances[threadId].size() == 0) {
    instances[threadId].emplace_back(
                            std::make_shared<TrackingAFProcessor>(threadId));
  } else {
    auto& _ins = instances[threadId].back();
    if (_ins->isFlushed()) {
      instances[threadId].emplace_back(
                            std::make_shared<TrackingAFProcessor>(threadId));
    }
  }

  return instances[threadId].back();
}

void TrackingAFProcessor::destroyInstance(ConstructKey threadId) {
  std::lock_guard<std::mutex> _l(mMultitonLock);
  std::stringstream ss;

  ss << threadId;

  if (!instances.count(threadId)) {
    MY_LOGW("TrackingAFProcessor instance with threadId: %s was destroyed",
            ss.str().c_str());
    return;
  }

  for (auto iter = instances[threadId].begin();
                            iter != instances[threadId].end();) {
    if (iter->get()->isFlushed()) {
      iter = instances[threadId].erase(iter);
      MY_LOGD("Destroy flushed TrackingAFProcessor instance with threadId: %s, "
              "current instances size: %zu",
          ss.str().c_str(), instances[threadId].size());
    } else {
        iter++;
    }
  }
}

}  // namespace pipeline
}  // namespace v3
}  // namespace NSCam
