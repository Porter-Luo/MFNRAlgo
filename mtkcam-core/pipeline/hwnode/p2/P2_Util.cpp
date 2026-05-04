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

#include "pipeline/hwnode/p2/P2_Util.h"

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>
#include <list>

#include "P2_DebugControl.h"
#define P2_CLASS_TAG P2Util
#define P2_TRACE TRACE_P2_UTIL
#include "P2_LogHeader.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_PROC_COMMON);

#define toBool(x) (!!(x))
#define FORCE_TEST_MDP 0

#define USAGE_HW_AND_SW                                                       \
  (mcam::eBUFFER_USAGE_SW_READ_OFTEN                                         \
  | mcam::eBUFFER_USAGE_SW_WRITE_OFTEN                                       \
  | mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE )

using NSCam::EImageFormat;
using mcam::IImageBufferAllocator;

namespace P2 {

static P2IO::TYPE toP2IOType(const IMG_TYPE type) {
  P2IO::TYPE out = P2IO::TYPE_VSS;
  switch (type) {
    case IMG_TYPE_DISPLAY:
      out = P2IO::TYPE_DISPLAY;
      break;
    case IMG_TYPE_RECORD:
      out = P2IO::TYPE_RECORD;
      break;
    case IMG_TYPE_FD:
      out = P2IO::TYPE_FD;
      break;
    default:
      break;
  }
  return out;
}

/* ===============================================
 *  Sensor In ==================================
 *  ================================================
 */

MVOID P2Util::SensorIn::setSensorID(MUINT32 sensorID) {
  mSensorID = sensorID;
}
MUINT32 P2Util::SensorIn::getSensorID() const {
  return mSensorID;
}

MBOOL P2Util::SensorIn::useCropRatio() const {
  return mUseCropRatio;
}

MVOID P2Util::SensorIn::addCropRatio(const char* name, const float cropRatio) {
  addCropRatio(name, cropRatio, cropRatio);
}

MVOID P2Util::SensorIn::addCropRatio(const char* name,
                                     const float widthCropRatio,
                                     const float heightCropRatio) {
  TRACE_FUNC_ENTER();
  mUseCropRatio = MTRUE;
  MY_LOGF_IF(widthCropRatio > 1.0f || heightCropRatio > 1.0f,
            "%s ratio %f,%f > 1.0 !", name, widthCropRatio, heightCropRatio);
  mCropRatio.w *= widthCropRatio;
  mCropRatio.h *= heightCropRatio;
  TRACE_FUNC("%s cropRatio=(%f,%f), total cropRatio=(%f,%f)", name,
             widthCropRatio, heightCropRatio, mCropRatio.w, mCropRatio.h);
  TRACE_FUNC_EXIT();
}

MSizeF P2Util::SensorIn::getCropRatio() const {
  return mCropRatio;
}

const std::shared_ptr<Cropper>& P2Util::SensorIn::getCropper() const {
  return mP2Pack.getSensorData().mCropper;
}

MSize P2Util::SensorIn::getSensorSize() const {
  return mP2Pack.getSensorData().mSensorSize;
}

MVOID P2Util::SensorIn::releaseAllImg() {
  mYuv1.clear();
  mYuv2.clear();
  mYuv3.clear();
  mYuv4.clear();
  mYuv5.clear();
  mME0.clear();
  mExtME0.clear();
  mSATRef.clear();
  mPreME0.clear();
  mPreExtME0.clear();
  mP1Stt.clear();
  mFE.clear();
  mDepth.clear();
  mPreDepth.clear();
  mAIStream.clear();
  mVainrRaw.clear();
}

MVOID P2Util::SensorIn::releaseAllMeta() {
  mAppIn = nullptr;
  mHalIn = nullptr;
  mEarlyHalIn = nullptr;
  mP1AppIn = nullptr;
  mAppPhyIn = nullptr;
}

/* ===============================================
 *  P2SOutImg ==================================
 *  ================================================
 */

P2Util::P2SOutImg::P2SOutImg(MUINT32 sensorID,
                             const std::shared_ptr<P2Img>& pImg)
    : mImg(pImg), mSensorID(sensorID) {}

MUINT32 P2Util::P2SOutImg::getSensorID() const {
  return mSensorID;
}
void P2Util::P2SOutImg::setSensorID(MUINT32 sensorID) {
  mSensorID = sensorID;
}
void P2Util::P2SOutImg::setCrop(MUINT32 sensorID, const MRectF &crop) {
  mCrops[sensorID] = crop;
}

static MRectF dummyCrop;

const MRectF& P2Util::P2SOutImg::getCrop() const {
  const auto &it = mCrops.find(mSensorID);
  if (it != mCrops.end()) {
    auto crop = it->second;
    return it->second;
  }
  return dummyCrop;
}

const MRectF& P2Util::P2SOutImg::getCrop(MUINT32 sensorID) const {
  const auto &it = mCrops.find(sensorID);
  if (it != mCrops.end()) {
    auto crop = it->second;
    return it->second;
  }
  return dummyCrop;
}
std::list<MUINT32> P2Util::P2SOutImg::getSensorIDs() const {
  std::list<MUINT32> list;

  for (const auto &it : mCrops) {
    list.push_back(it.first);
  }
  return list;
}
MVOID P2Util::P2SOutImg::setIsFD(MBOOL isFDBuffer) {
  mFD = isFDBuffer;
}
MVOID P2Util::P2SOutImg::setIsAppDepth(MBOOL isAppDepth) {
  mAppDepth = isAppDepth;
}
MVOID P2Util::P2SOutImg::setIsFullOut(MBOOL isFull) {
  mFullOut = isFull;
}
MBOOL P2Util::P2SOutImg::isDisplay() const {
  return mImg->isDisplay();
}
MBOOL P2Util::P2SOutImg::isRecord() const {
  return mImg->isRecord();
}
MBOOL P2Util::P2SOutImg::isVss() const {
  return mImg->isVss();
}
MBOOL P2Util::P2SOutImg::isThumbnail() const {
  return mImg->isThumbnail();
}
MBOOL P2Util::P2SOutImg::isPhysical() const {
  return mImg->isPhysicalStream();
}
MBOOL P2Util::P2SOutImg::isFD() const {
  return mFD;
}
MBOOL P2Util::P2SOutImg::isAppDepth() const {
  return mAppDepth;
}
MBOOL P2Util::P2SOutImg::isFullOut() const {
  return mFullOut;
}

MSize P2Util::P2SOutImg::getSize() const {
  return mImg->getImgSize();
}

MUINT32 P2Util::P2SOutImg::getTransform() const {
  return mImg->getTransform();
}

ID_IMG P2Util::P2SOutImg::getSrcID() const {
  return mImg->getSrcMirrorID();
}

const char* P2Util::P2SOutImg::getName() const {
  return mImg->getHumanName();
}

const P2AppStreamInfo P2Util::P2SOutImg::getAppStreamInfo() const {
  return mImg->getAppStreamInfo();
}

static MUINT32 queryStrideInBytes(EImageFormat fmt, MUINT32 i, MUINT32 width) {
  MUINT32 byte = 0;
  byte = NSCam::Utils::Format::queryPlaneWidthInPixels(fmt, i, width) *
         NSCam::Utils::Format::queryPlaneBitsPerPixel(fmt, i) / 8;
  return byte;
}

static mcam::IImageBufferAllocator::ImgParam makeImgParam(EImageFormat fmt,
                                                    const MSize& size) {
  size_t stride[MAXPLANECOUNT] = {0};
  size_t boundary[MAXPLANECOUNT] = {0};
  MUINT32 plane = NSCam::Utils::Format::queryPlaneCount(fmt);

  if (plane > MAXPLANECOUNT) {
    MY_LOGE("plane(%d) > %d for fmt:0x%x, force set to %d",
            plane, MAXPLANECOUNT,
            fmt, MAXPLANECOUNT);
    plane = MAXPLANECOUNT;
  }
  for (MUINT32 i = 0; i < plane && i < MAXPLANECOUNT; ++i) {
    stride[i] = queryStrideInBytes(fmt, i, size.w);
  }

  return mcam::IImageBufferAllocator::ImgParam(fmt, size, USAGE_HW_AND_SW);
}

static std::shared_ptr<mcam::IImageBuffer>
createIImageBuffer(const char* name, EImageFormat fmt, const MSize& size) {
  std::shared_ptr<mcam::IImageBufferHeap> heap;
  std::shared_ptr<mcam::IImageBuffer> buffer;

  bool enableLog = false;
  heap = mcam::IImageBufferHeapFactory::create(
      "P2_Util", name, makeImgParam(fmt, size), enableLog);
  if (heap) {
    buffer = heap->createImageBuffer();
    buffer->lockBuf(name, USAGE_HW_AND_SW);
  } else {
    MY_LOGE("IonImageBufferHeap create failed: %s", name);
  }

  return buffer;
}

Pool::Pool() {}

Pool::~Pool() {
  TRACE_FUNC_ENTER();
  if (mBuffer) {
    destroy();
  }
  TRACE_FUNC_EXIT();
}

MVOID Pool::create(const char* name, EImageFormat fmt, const MSize& size) {
  TRACE_FUNC_ENTER();
  if (!mBuffer) {
    mName = (name != NULL) ? name : "unknown";
    mBuffer = createIImageBuffer(mName.c_str(), fmt, size);
  }
  TRACE_FUNC_EXIT();
}

MVOID Pool::destroy() {
  TRACE_FUNC_ENTER();
  if (mBuffer) {
    mBuffer->unlockBuf(mName.c_str());
    mBuffer = NULL;
  }
  TRACE_FUNC_EXIT();
}

std::shared_ptr<mcam::IImageBuffer> Pool::getBuffer() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mBuffer;
}

MBOOL copyImageBuffer(mcam::IImageBuffer* src, mcam::IImageBuffer* dst) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;

  if (!src || !dst) {
    MY_LOGE("Invalid buffers src=%p dst=%p", src, dst);
    ret = MFALSE;
  } else if (src->getImgSize() != dst->getImgSize()) {
    MY_LOGE("Mismatch buffer size src(%dx%d) dst(%dx%d)", src->getImgSize().w,
            src->getImgSize().h, dst->getImgSize().w, dst->getImgSize().h);
    ret = MFALSE;
  } else {
    unsigned srcPlane = src->getPlaneCount();
    unsigned dstPlane = dst->getPlaneCount();

    if (!srcPlane || !dstPlane ||
        (srcPlane != dstPlane && srcPlane != 1 && dstPlane != 1)) {
      MY_LOGE("Mismatch buffer plane src(%d) dst(%d)", srcPlane, dstPlane);
      ret = MFALSE;
    }
    for (unsigned i = 0; i < srcPlane; ++i) {
      if (!src->getBufVA(i)) {
        MY_LOGE("Invalid src plane[%d] VA", i);
        ret = MFALSE;
      }
    }
    for (unsigned i = 0; i < dstPlane; ++i) {
      if (!dst->getBufVA(i)) {
        MY_LOGE("Invalid dst plane[%d] VA", i);
        ret = MFALSE;
      }
    }

    if (ret) {
      char *srcVA = NULL, *dstVA = NULL;
      size_t srcSize = 0;
      size_t dstSize = 0;
      size_t srcStride = 0;
      size_t dstStride = 0;

      for (unsigned i = 0; i < srcPlane && i < dstPlane; ++i) {
        if (i < srcPlane) {
          srcVA = reinterpret_cast<char*>(src->getBufVA(i));
        }
        if (i < dstPlane) {
          dstVA = reinterpret_cast<char*>(dst->getBufVA(i));
        }

        srcSize = src->getBufSizeInBytes(i);
        dstSize = dst->getBufSizeInBytes(i);
        srcStride = src->getBufStridesInBytes(i);
        dstStride = dst->getBufStridesInBytes(i);
        if (srcStride == dstStride) {
          void* res = memcpy(reinterpret_cast<void*>(dstVA),
                 reinterpret_cast<void*>(srcVA),
                 (srcSize <= dstSize) ? srcSize : dstSize);
          MY_LOGD("plane[%d] memcpy %p(%zu)=>%p(%zu)", i, srcVA, srcSize, dstVA,
                  dstSize);
        } else {
          MY_LOGD(
              "plane[%d] memcpy %p(%zu)=>%p(%zu), stride: src(%zu) dst(%zu)", i,
              srcVA, srcSize, dstVA, dstSize, srcStride, dstStride);
          size_t stride = (srcStride < dstStride) ? srcStride : dstStride;
          unsigned height = dstSize / dstStride;
          for (unsigned j = 0; j < height; ++j) {
            void* res = memcpy(reinterpret_cast<void*>(dstVA),
                   reinterpret_cast<void*>(srcVA), stride);
            srcVA += srcStride;
            dstVA += dstStride;
          }
        }
      }
    }
  }

  TRACE_FUNC_EXIT();
  return ret;
}
}  // namespace P2
