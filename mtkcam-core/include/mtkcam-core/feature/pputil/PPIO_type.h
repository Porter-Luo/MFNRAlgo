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

#ifndef INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_PPIO_TYPE_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_PPIO_TYPE_H_

#include <mtkcam-core/feature/utils/p2/P2CBHandler.h>
#include <mtkcam-core/feature/pputil/PQInfo.h>
#include <mtkcam-interfaces/feature/pputil/SensorID_type.h>
#include <mtkcam-core/feature/pputil/TypeUtil.h>
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>

#include <algorithm>
#include <vector>
#include <memory>

namespace NSCam {
namespace PPUtil {

using NSCam::Feature::P2Util::P2AppCBHandler;

enum class OutType {
  UNKNOWN = 0,
  PREVIEW,
  RECORD,
  VSS,
  VSS0,
  VSS1,
  THUMBNAIL,
  DUMMY_VSS,
  DUMMY_THUMBNAIL,
  FD,
  IMG3O,
  APP_DEPTH,
  PHYSICAL,
};

inline const char* toName(const OutType& type) {
  switch (type) {
    case OutType::UNKNOWN:
      return "NA";
    case OutType::PREVIEW:
      return "PV";
    case OutType::RECORD:
      return "VR";
    case OutType::VSS:
      return "VSS";
    case OutType::VSS0:
      return "VSS0";
    case OutType::VSS1:
      return "VSS1";
    case OutType::FD:
      return "FD";
    case OutType::IMG3O:
      return "IMG3O";
    case OutType::APP_DEPTH:
      return "DEPTH";
    case OutType::PHYSICAL:
      return "PHYSICAL";
    case OutType::THUMBNAIL:
      return "THUMBNAIL";
    case OutType::DUMMY_VSS:
      return "DUMMY_VSS";
    case OutType::DUMMY_THUMBNAIL:
      return "DUMMY_THUMBNAIL";
    default:
      return "INVALID";
  }
}

class ClipInfo {
 public:
  ClipInfo() {}

  ClipInfo(const MSize& fullSize, const MRect& crop) : mFullSize(fullSize) {
    updateCrop(crop);
  }

  ClipInfo(const MSize& fullSize, const MRectF& crop) : mFullSize(fullSize) {
    updateCrop(crop);
  }

  explicit ClipInfo(const MSize& fullSize) : mFullSize(fullSize) {
    updateCrop(fullSize);
  }

  void updateCrop(const MRect& crop) {
    update(crop.p.x, crop.p.y, crop.s.w, crop.s.h);
  }

  void updateCrop(const MRectF& crop) {
    update(crop.p.x, crop.p.y, crop.s.w, crop.s.h);
  }

  void updateCrop(const MSize& size) { update(0, 0, size.w, size.h); }

  MRect toMRect() const {
    return MRect(MPoint(mX0Y0.x, mX0Y0.y),
                 MSize(mX1Y1.x - mX0Y0.x, mX1Y1.y - mX0Y0.y));
  }

  MRectF toMRectF() const {
    return MRectF(MPointF(mX0Y0.x, mX0Y0.y),
                  MSizeF(mX1Y1.x - mX0Y0.x, mX1Y1.y - mX0Y0.y));
  }

  bool valid() const {
    return ((mX1Y1.x - mX0Y0.x) > 0 && (mX1Y1.y - mX0Y0.y) > 0);
  }

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    // log.print("%s(%.2f,%.2f)(%.2f,%.2f)(%.2f,%.2f)(%.2f,%.2f)@(%dx%d)",
    //           toStr(prefix), mX0Y0.x, mX0Y0.y, mX1Y0.x, mX1Y0.y,
    //           mX0Y1.x, mX0Y1.y, mX1Y1.x, mX1Y1.y, mFullSize.w, mFullSize.h)
    log.print("%s(%.2fx%.2f)@(%.2f,%.2f) full(%dx%d)", toStr(prefix),
              mX1Y0.x - mX0Y0.x, mX1Y1.y - mX1Y0.y, mX0Y0.x, mX0Y0.y,
              mFullSize.w, mFullSize.h);
  }

 public:
  MSize mFullSize;
  MPointF mX0Y0;
  MPointF mX0Y1;
  MPointF mX1Y0;
  MPointF mX1Y1;

 private:
  void update(float x, float y, float w, float h) {
    mX0Y0 = MPointF(x, y);
    mX0Y1 = MPointF(x, y + h);
    mX1Y0 = MPointF(x + w, y);
    mX1Y1 = MPointF(x + w, y + h);
  }
};

class ImgAttr {
 public:
  ImgAttr() {}

 public:
  ClipInfo mTGClip;

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    mTGClip.print(log, prefix);
  }
};

struct StreamInfo {
    MINT64 mDynamicRangeProfile = 0;
};

class OutAttr {
 public:
  OutAttr() {}

  explicit OutAttr(const MSize& size)
      : mCrop(MPointF(), MSizeF(size)), mScale(size) {}

  OutAttr(const MRect& crop, const MSize& scale)
      : mCrop(crop.p, crop.s), mScale(scale) {}

  OutAttr(const MRectF& crop, const MSize& scale)
      : mCrop(crop), mScale(scale) {}

  OutAttr(const OutType& type,
          const MRectF& crop,
          const MSize& scale,
          MUINT32 transform = 0)
      : mOutType(type), mCrop(crop), mScale(scale), mTransform(transform) {
    mPQ = true;
  }

  bool operator==(const OutAttr& rhs) const {
    return (mOutType == rhs.mOutType) &&
           (mCrop == rhs.mCrop) &&
           (mScale == rhs.mScale) &&
           (mTransform == rhs.mTransform);
  }

  OutAttr(const OutType& type,
          const MRectF& crop,
          const MSize& scale,
          const StreamInfo& streamInfo,
          MUINT32 transform = 0)
      : mOutType(type), mCrop(crop), mScale(scale),
      mTransform(transform), mStreamInfo(streamInfo) {
    mPQ = true;
  }

  void setCrop(const MRect& rect) { mCrop = toMRectF(rect); }

  void setCrop(const MRectF& rect) { mCrop = rect; }

  void setScale(const MSize& size) { mScale = size; }

  void setTransform(MUINT32 transform) { mTransform = transform; }

  MSize transform(const MSize& size) const {
    return (mTransform & eTransform_ROT_90) ? MSize(size.h, size.w) : size;
  }

  bool isCropValid() const {
    return mCrop.s.w > 0 && mCrop.s.h > 0 && mScale.w > 0 && mScale.h > 0;
  }

  bool isRotate() const { return !!mTransform; }

  bool isPQ() const { return mPQ; }

  template <typename Log>
  void print(Log& log, const char* prefix = NULL) const {
    log.print("%s(%dx%d) tran=%d type=%s crop(%.2fx%.2f)@(%.2f,%.2f)",
              toStr(prefix), mScale.w, mScale.h, mTransform, toName(mOutType),
              mCrop.s.w, mCrop.s.h, mCrop.p.x, mCrop.p.y);
  }

 public:
  OutType mOutType = OutType::UNKNOWN;
  MRectF mCrop;
  MSize mScale;
  MUINT32 mTransform = 0;
  bool mPQ = false;
  StreamInfo mStreamInfo;
};

class PPIO {
 public:
  PPIO() {}

  explicit PPIO(mcam::IImageBuffer* buffer) : mBuffer(buffer) {}

  PPIO(mcam::IImageBuffer* buffer, const OutAttr& attr)
      : mBuffer(buffer), mOutAttr(attr) {}

  PPIO(const std::shared_ptr<P2AppCBHandler>& appCBHolder,
       const OutAttr& attr)
      : mAppCBHolder(appCBHolder), mOutAttr(attr) {}

  explicit operator bool() const { return isValid(); }
  bool isValid() const { return (mBuffer != NULL || mAppCBHolder); }

  MSize getImgSize() const {
    return mBuffer ? mBuffer->getImgSize() : MSize(0, 0);
  }

  MRectF getCrop() const { return mOutAttr.mCrop; }

  MSize getScale() const { return mOutAttr.mScale; }

  MUINT32 getTransform() const { return mOutAttr.mTransform; }

  MSize getTransformSize() const { return mOutAttr.transform(getImgSize()); }

  IPQInfo_const getPQInfo() const { return mPQInfo; }

  PQTccsoPtr getTccso() const { return mTccso; }

  StreamInfo getStreamInfo() const {
    return mOutAttr.mStreamInfo;
  }

  void setCrop(const MRect& rect) { mOutAttr.setCrop(rect); }

  void setCrop(const MRectF& rectF) { mOutAttr.setCrop(rectF); }

  void setScale(const MSize& size) { mOutAttr.setScale(size); }

  void setTransform(MUINT32 transform) {
                            mOutAttr.setTransform(transform); }

  void setPQInfo(const IPQInfo_const& pqInfo) { mPQInfo = pqInfo; }

  void setTccso(const PQTccsoPtr tccso) { mTccso = tccso; }

  template <typename Log>
  void print(Log& log, const char* prefix = NULL, bool force = false) const {
    if (isValid() || force) {
      log.print("%sbuffer=%p c=%d", toStr(prefix), mBuffer,
                mBuffer ? mBuffer->getColorSpace() : 0);
      mOutAttr.print(log);
    }
  }

 public:
  mcam::IImageBuffer* mBuffer = NULL;
  std::shared_ptr<P2AppCBHandler> mAppCBHolder = NULL;
  OutAttr mOutAttr;
  IPQInfo_const mPQInfo = NULL;
  PQTccsoPtr mTccso;
};

class ImageInfo {
 public:
  EImageFormat mFormat = eImgFmt_UNKNOWN;
  MSize mSize;
  std::vector<MUINT32> mStrideInBytes;
};

}  // namespace PPUtil
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_FEATURE_PPUTIL_PPIO_TYPE_H_
