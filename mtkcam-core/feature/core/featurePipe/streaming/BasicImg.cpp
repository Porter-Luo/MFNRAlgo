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

#include "featurePipe/streaming/BasicImg.h"

#include "DebugControl.h"
#define PIPE_CLASS_TAG "BasicImg"
#define PIPE_TRACE TRACE_STREAMING_FEATURE_TYPE
#include "featurePipe/core/include/PipeLog.h"

#include "mtkcam-interfaces/utils/std/ULog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

#define MPoint_STR "%d,%d"
#define MPoint_ARG(p) p.x, p.y
#define MSize_STR "%dx%d"
#define MSize_ARG(s) s.w, s.h
#define MRectF_STR "(%fx%f)@(%f,%f)"
#define MRectF_ARG(r) r.s.w, r.s.h, r.p.x, r.p.y

#define MCropRect_STR "(%dx%d)@(%d,%d)"
#define MCropRect_ARG(r) (r).s.w, (r).s.h, (r).p_integral.x, (r).p_integral.y
#define MCropF_STR "(%fx%f)@(%f,%f)"
#define MCropF_ARG(r) (r).s.w, (r).s.h, (r).p.x, (r).p.y
#define MTransF_STR "Offset(%f,%f) Scale(%f,%f)"
#define MTransF_ARG(o, s) (o).x, (o).y, (s).w, (s).h
#define MSizeF_STR "(%fx%f)"
#define MSizeF_ARG(s) (s).w, (s).h
#define MPointF_STR "(%f,%f)"
#define MPointF_ARG(p) (p).x, (p).y

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

using IPQInfo_const = PPUtil::IPQInfo_const;

template <typename T>
T absDiff(const T& lhs, const T& rhs) {
  return (lhs > rhs) ? lhs - rhs : rhs - lhs;
}

static bool isValid(const MSizeF& size) {
  return size.w > 0 && size.h > 0;
}

static bool isValid(const MSize& size) {
  return size.w > 0 && size.h > 0;
}

static bool isValidCrop(const MSizeF& src, const MRectF& crop) {
  return isValid(crop.s) && crop.p.x >= 0 && crop.p.x <= src.w &&
                            crop.p.y >= 0 && crop.p.y <= src.h;
}

SensorClipInfo::SensorClipInfo() {}

SensorClipInfo::~SensorClipInfo() {}

SensorClipInfo::SensorClipInfo(const SENSOR_ID& sensorID,
                               const ClipInfo& clip)
  : mSensorID(sensorID),
    mTGClip(clip) {
}

MVOID SensorClipInfo::accumulate(const char* name,
                                 const Feature::ILog& log,
                                 const MSize& inputSize,
                                 const MRectF& cropInInput) {
  accumulate(name, log, MSizeF(inputSize), cropInInput);
}

MVOID SensorClipInfo::accumulate(const char* name,
                                 const Feature::ILog& log,
                                 const MSizeF& inputSize,
                                 const MRectF& cropInInput) {
  MRectF sensorCrop = mTGClip.toMRectF();
  if (NSFeaturePipe::isValid(inputSize)) {
    MRectF newCrop;
    MSizeF ratio =
        MSizeF(sensorCrop.s.w / inputSize.w, sensorCrop.s.h / inputSize.h);
    newCrop.p.x = sensorCrop.p.x + cropInInput.p.x * ratio.w;
    newCrop.p.y = sensorCrop.p.y + cropInInput.p.y * ratio.h;
    newCrop.s.w = cropInInput.s.w * ratio.w;
    newCrop.s.h = cropInInput.s.h * ratio.h;

    MY_S_LOGD_IF(log.getLogLevel() || PIPE_TRACE, log,
                 "SensorClipInfo (%s) old=" MCropF_STR " + inSize=" MSizeF_STR
                 "/inCrop=" MCropF_STR "->newCrop=" MCropF_STR,
                 name, MCropF_ARG(sensorCrop), MSizeF_ARG(inputSize),
                 MCropF_ARG(cropInInput), MCropF_ARG(newCrop));
    if (!isValidCrop(MSizeF(mTGClip.mFullSize), newCrop)) {
      MY_S_LOGE(log,
                "SensorClipInfo result error! (%s) old=" MCropF_STR
                " + inSize=" MSizeF_STR "/inCrop=" MCropF_STR
                "->newCrop=" MCropF_STR ", sSize=" MSize_STR,
                name, MCropF_ARG(sensorCrop), MSizeF_ARG(inputSize),
                MCropF_ARG(cropInInput), MCropF_ARG(newCrop),
                MSize_ARG(mTGClip.mFullSize));
    }
    mTGClip.updateCrop(newCrop);
  } else {
    MY_S_LOGE(log,
              "SensorClipInfo size error!!! (%s) oldCrop=" MCropF_STR
              " inSize=" MSizeF_STR,
              name, MCropF_ARG(sensorCrop), MSizeF_ARG(inputSize));
  }
}

BasicImg::BasicImg()
  : mBuffer(NULL),
    mIsReady(MTRUE) {
}

BasicImg::BasicImg(const ImgBuffer& img, MBOOL isReady)
    : mBuffer(img),
      mIsReady(isReady) {
}

BasicImg::operator bool() const {
  return isValid();
}

MBOOL BasicImg::operator==(const BasicImg& rhs) const {
  return (mBuffer == rhs.mBuffer);
}

MBOOL BasicImg::operator!=(const BasicImg& rhs) const {
  return (mBuffer != rhs.mBuffer);
}

MBOOL BasicImg::isValid() const {
  return mBuffer != NULL;
}

mcam::IImageBuffer* BasicImg::getBufPtr() const {
  return mBuffer != NULL ? mBuffer->getBufPtr() : NULL;
}

MVOID BasicImg::setAllInfo(const BasicImg& img, const MSize& size) {
  mSensorClipInfo = img.mSensorClipInfo;
  mTransform = img.mTransform;
  if (mBuffer != NULL && img.mBuffer != NULL) {
    mBuffer->setExtParam(
        NSFeaturePipe::isValid(size) ? size : img.mBuffer->getImgSize());
    mBuffer->setTimestamp(img.mBuffer->getTimestamp());
  }
  mPQInfo = img.mPQInfo;
  mTccso = img.mTccso;
}

IPQInfo_const BasicImg::getPQInfo() const {
  return mPQInfo;
}

MVOID BasicImg::setPQInfo(const IPQInfo_const& pqInfo) {
  MY_LOGV("%s", PPUtil::PQInfo::toString(pqInfo.get()).c_str());
  mPQInfo = pqInfo;
}

PPUtil::PQTccsoPtr BasicImg::getTccso() const {
  return mTccso;
}

MVOID BasicImg::setTccso(PPUtil::PQTccsoPtr tccso) {
  mTccso = tccso;
}

MVOID BasicImg::setExtParam(const MSize& size) {
  if (mBuffer != NULL && size != mBuffer->getImgSize()) {
    mBuffer->setExtParam(size);
  }
}

MBOOL BasicImg::syncCache(mcam::CacheCtrl ctrl) {
  return (mBuffer != NULL) && mBuffer->syncCache(ctrl);
}

MVOID BasicImg::accumulate(const char* name,
                           const Feature::ILog& log,
                           const MSize& inSize,
                           const MRectF& crop,
                           const MSize& outSize) {
  mSensorClipInfo.accumulate(name, log, inSize, crop);
  mTransform.accumulate(name, log, inSize, crop, outSize);
}

MVOID BasicImg::accumulate(const char* name,
                           const Feature::ILog& log,
                           const MSizeF& inSize,
                           const MRectF& crop,
                           const MRectF& inZoomROI,
                           const MRectF& outZoomROI,
                           const MSizeF& outSize) {
  mSensorClipInfo.accumulate(name, log, inSize, crop);
  if (isValidCrop(inSize, inZoomROI) && isValidCrop(outSize, outZoomROI)) {
    mTransform.accumulate(name, log, inZoomROI, outZoomROI, outSize);
  } else {
    MY_S_LOGE(log,
              "ZoomROI inValid (%s) inSize=" MSizeF_STR ",inZoomROI=" MCropF_STR
              ",outSize=" MSizeF_STR ", outZoomROI=" MCropF_STR,
              name, MSizeF_ARG(inSize), MCropF_ARG(inZoomROI),
              MSizeF_ARG(outSize), MCropF_ARG(outZoomROI));
  }
}

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
