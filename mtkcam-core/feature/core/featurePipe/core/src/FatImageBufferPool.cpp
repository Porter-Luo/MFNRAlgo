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
#include <memory>
#include <algorithm>
#include <vector>
#include <string>

#include "../include/MtkHeader.h"
// #include <mtkcam-interfaces/common.h>
// #include <mtkcam-interfaces/utils/common.h>
// #include <mtkcam-interfaces/utils/ImageBufferHeap.h>
// #include <mtkcam-interfaces/utils/imagebuf/IDummyImageBufferHeap.h>
// #include <mtkcam-interfaces/utils/imagebuf/IIonImageBufferHeap.h>

#include "../include/FatImageBufferPool.h"

#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_FAT_IMAGE_BUFFER_POOL
#define PIPE_CLASS_TAG "FatImageBufferPool"
#include "../include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

static MUINT32 queryPlanePixel(MUINT32 fmt,
                               MUINT32 i,
                               MUINT32 width,
                               MUINT32 height) {
  TRACE_FUNC_ENTER();
  MUINT32 pixel;
  pixel = (Utils::Format::queryPlaneWidthInPixels(fmt, i, width) *
           Utils::Format::queryPlaneBitsPerPixel(fmt, i) / 8) *
          Utils::Format::queryPlaneHeightInPixels(fmt, i, height);
  TRACE_FUNC_EXIT();
  return pixel;
}

static MUINT32 queryStrideInPixels(MUINT32 fmt, MUINT32 i, MUINT32 width) {
  TRACE_FUNC_ENTER();
  MUINT32 pixel;
  pixel = Utils::Format::queryPlaneWidthInPixels(fmt, i, width) *
          Utils::Format::queryPlaneBitsPerPixel(fmt, i) / 8;
  TRACE_FUNC_EXIT();
  return pixel;
}

FatImageBufferHandle::FatImageBufferHandle(
    const std::shared_ptr<BufferPool<FatImageBufferHandle>>& pool)
    : BufferHandle(pool), mType(FatImageBufferHandle::ALLOCATE), mUsage(0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

FatImageBufferHandle::~FatImageBufferHandle() {}

std::shared_ptr<FatImageBufferPool> FatImageBufferPool::create(
    const char* clientName,
    const char* name,
    MUINT32 width,
    MUINT32 height,
    EImageFormat format,
    MUINT32 usage,
    mcam::Dataspace color,
    const std::vector<MUINT32>& strideHint) {
  TRACE_FUNC_ENTER();
  Config config;
  config.size.w = width;
  config.size.h = height;
  config.format = format;
  config.usage = usage;
  config.color = color;
  config.strideHint = strideHint;
  TRACE_FUNC_EXIT();
  return create(clientName, name, config);
}

std::shared_ptr<FatImageBufferPool> FatImageBufferPool::create(
    const char* clientName,
    const char* name,
    const MSize& size,
    EImageFormat format,
    MUINT32 usage,
    mcam::Dataspace color,
    const std::vector<MUINT32>& strideHint) {
  TRACE_FUNC_ENTER();
  Config config;
  config.size = size;
  config.format = format;
  config.usage = usage;
  config.color = color;
  config.strideHint = strideHint;
  TRACE_FUNC_EXIT();
  return create(clientName, name, config);
}

std::shared_ptr<FatImageBufferPool>
FatImageBufferPool::create(const char* clientName, const char* name,
                           const Config& config) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<FatImageBufferPool> pool =
      std::make_shared<FatImageBufferPool>(ProtectT(), clientName, name);
  if (pool == NULL) {
    MY_LOGE("OOM: %s: Cannot create FatImageBufferPool", name);
  } else if (!pool->init(config)) {
    MY_LOGE("%s: FatImageBufferPool init failed", name);
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
  return pool;
}

MVOID FatImageBufferPool::destroy(std::shared_ptr<FatImageBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  if (pool != NULL) {
    pool->releaseAll();
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
}

FatImageBufferPool::FatImageBufferPool(const ProtectT& protectT,
                                       const char* clientName,
                                       const char* name)
    : BufferPool<FatImageBufferHandle>(clientName, name),
      mReady(MFALSE),
      mWidth(0),
      mHeight(0),
      mFormat(eImgFmt_YV12),
      mUsage(0),
      mPlane(0),
      mBufferSize(0),
      mAllocatorParam(0, MSize(), 0),
      mFatHeapNeeded(0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

FatImageBufferPool::~FatImageBufferPool() {
  TRACE_FUNC_ENTER();
  uninit();
  TRACE_FUNC_EXIT();
}

MUINT32 FatImageBufferPool::preAllocate(MUINT32 count) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  mFatHeapNeeded += count;
  TRACE_FUNC_EXIT();
  return count;
}

P2F::ImageInfo FatImageBufferPool::getImageInfo() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mImageInfo;
}

EImageFormat FatImageBufferPool::getImageFormat() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mFormat;
}

MSize FatImageBufferPool::getImageSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MSize(mWidth, mHeight);
}

MBOOL FatImageBufferPool::init(const Config& config) {
  TRACE_FUNC_ENTER();

  std::lock_guard<std::mutex> lock(mMutex);
  MBOOL ret = MFALSE;

  if (mReady) {
    MY_LOGE("%s: Already init", getName());
  } else if (initConfig(config)) {
    mAllocateCB = config.allocateCB;
    mReleaseCB = config.releaseCB;
    mReady = MTRUE;
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL FatImageBufferPool::initConfig(const Config& config) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  const MUINT32& width = config.size.w;
  const MUINT32& height = config.size.h;
  const EImageFormat& format = config.format;
  const MUINT32& usage = config.usage;
  const std::vector<MUINT32>& strideHint = config.strideHint;
  const mcam::Dataspace& color = config.color;

  if (!usage) {
    MY_LOGE("%s: Should specify image buffer usage", getName());
  } else if (!width || !height) {
    MY_LOGE("%s: Erronuous dimension (%dx%d)", getName(), width, height);
  } else {
    mWidth = width;
    mHeight = height;
    mFormat = format;
    mUsage = usage;
    mPlane = Utils::Format::queryPlaneCount(format);
    mColorSpace = color;
    std::string strideInBytesText;

    MBOOL useStrideHint = !strideHint.empty();
    if (useStrideHint && (strideHint.size() != mPlane)) {
      MY_LOGW("invalid strideHint, strideHint.size(%zu) != mPlane(%u)",
              strideHint.size(), mPlane);
      useStrideHint = MFALSE;
    }

    if (mPlane >= 4) {
      MY_LOGE("%s: plane counter larger than 4, not supported", getName());
    } else {
      mImageInfo.mFormat = mFormat;
      mImageInfo.mSize = MSize(mWidth, mHeight);
      mImageInfo.mStrideInBytes.resize(mPlane);

      void* r1 = memset(mStride, 0, sizeof(mStride));
      void* r2 = memset(mBoundary, 0, sizeof(mBoundary));
      mBufferSize = 0;
      for (unsigned i = 0; i < mPlane; ++i) {
        mStride[i] = queryStrideInPixels(mFormat, i, mWidth);
        if (useStrideHint) {
          if (strideHint[i] >= mStride[i])
            mStride[i] = strideHint[i];
          else
            MY_LOGW("plane[%u]: strideHint(%u) < stride(%zu), not used", i,
                    strideHint[i], mStride[i]);
        } else {
          mStride[i] = toAlignNum(config.strideByteAlign, mStride[i]);
        }
        mBufferSize +=
            mStride[i] *
            Utils::Format::queryPlaneHeightInPixels(mFormat, i, mHeight);
        mImageInfo.mStrideInBytes[i] = mStride[i];
        strideInBytesText += std::to_string(mStride[i])
                          + ((i != mPlane-1) ? "/" : "");
      }
      ret = initAllocatorParam();
    }
    MY_LOGD("%s: %dx%d, fmt(0x%x), stride[%s]",
            getName(), width, height, format, strideInBytesText.c_str());
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL FatImageBufferPool::initAllocatorParam() {
  TRACE_FUNC_ENTER();
  //  Currently Allocator Param not used
  mAllocatorParam = mcam::IImageBufferAllocator::ImgParam(
      eImgFmt_BLOB, MSize(mBufferSize, 1), mUsage);
  mAllocatorParam.colorspace = (mColorSpace == mcam::Dataspace::UNKNOWN)
                                   ? DEFAULT_COLORSPACE
                                   : mColorSpace;
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID FatImageBufferPool::uninit() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  if (mReady) {
    this->releaseAll();
    mFatHeap = NULL;
    mReady = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

std::shared_ptr<FatImageBufferHandle> FatImageBufferPool::doAllocate() {
  TRACE_FUNC_ENTER();

  std::lock_guard<std::mutex> lock(mMutex);

  std::shared_ptr<FatImageBufferHandle> bufferHandle;
  std::shared_ptr<mcam::IImageBufferHeap> heap;

  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
    return NULL;
  }

  std::shared_ptr<BufferPool<FatImageBufferHandle>> sharedPtrPool =
      shared_from_this();
  if ((bufferHandle = std::make_shared<FatImageBufferHandle>(sharedPtrPool)) ==
      NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
    return NULL;
  }

  if (mFatHeap == NULL || !mFatHeap->isValid()) {
    MUINT32 need = mFatHeapNeeded ? mFatHeapNeeded : 1;
    mFatHeap = std::make_shared<FatHeap>(getClientName(), getName(),
                    mBufferSize, need, mUsage,
                    mAllocateCB, mReleaseCB,
                    mFormat, mColorSpace);
    if (mFatHeap == NULL || !mFatHeap->isValid()) {
      MY_LOGE("OOM: %s: create FatHeap failed", getName());
      return NULL;
    }
    mFatHeapNeeded -= std::min(mFatHeapNeeded, mFatHeap->getCount());
  }
  bufferHandle->mFatHeap = mFatHeap;

  heap = mFatHeap->createDummyHeap();
  if (heap == NULL) {
    MY_LOGE("%s: dummy heap create failed", getName());
    return MFALSE;
  }

  bufferHandle->mImageBuffer = createImageBuffer(heap);
  if (bufferHandle->mImageBuffer == NULL) {
    MY_LOGE("%s: heap->createImageBuffer failed", getName());
    return NULL;
  }

  if (!bufferHandle->mImageBuffer->lockBuf(getName(), mUsage)) {
    MY_LOGE("%s: mImageBuffer->lockBuf failed", getName());
    return NULL;
  }
  // bufferHandle->mImageBuffer->syncCache(mcam::eCACHECTRL_INVALID);

  bufferHandle->mUsage = mUsage;
  bufferHandle->mType = FatImageBufferHandle::ALLOCATE;

  TRACE_FUNC_EXIT();
  return bufferHandle;
}

std::shared_ptr<mcam::IImageBuffer> FatImageBufferPool::createImageBuffer(
    const std::shared_ptr<mcam::IImageBufferHeap>& heap) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<mcam::IImageBuffer> imageBuffer = NULL;
  if (heap != NULL) {
    imageBuffer = heap->createImageBuffer_FromBlobHeap(
        0, mFormat, MSize(mWidth, mHeight), mStride);
  }
  TRACE_FUNC_EXIT();
  return imageBuffer;
}

MBOOL FatImageBufferPool::doRelease(FatImageBufferHandle* handle) {
  TRACE_FUNC_ENTER();

  // release should not need lock(mMutex)
  // becuare only BufferPool::releaseAll and
  // BufferPool::recycle calls release for handles for the pool,
  // and no handle can exist when IMemDrv is invalid

  MBOOL ret = MTRUE;

  if (!handle) {
    MY_LOGE("%s: FatImageBufferHandle missing", getName());
    ret = MFALSE;
  } else {
    if (handle->mImageBuffer == NULL) {
      MY_LOGE("%s: FatImageBufferHandle::mImageBuffer missing", getName());
      ret = MFALSE;
    } else if (handle->mType == FatImageBufferHandle::ALLOCATE) {
      if (!handle->mImageBuffer->unlockBuf(getName())) {
        MY_LOGE("%s: FatImageBufferHandle unlockBuf failed", getName());
        ret = MFALSE;
      }
    }
    handle->mImageBuffer = NULL;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

class IIBuffer_FatHandle : public IIBuffer {
 public:
  explicit IIBuffer_FatHandle(const sb<FatImageBufferHandle>& handle)
      : mHandle(handle) {}

  virtual ~IIBuffer_FatHandle() {}

  mcam::IImageBuffer* getBufPtr() const override {
    return mHandle ? mHandle->mImageBuffer.get() : NULL;
  }

 private:
  sb<FatImageBufferHandle> mHandle;
};

std::shared_ptr<IIBuffer> FatImageBufferPool::requestIIBuffer() {
  TRACE_FUNC_ENTER();
  sb<FatImageBufferHandle> handle;
  std::shared_ptr<IIBuffer> buffer;
  handle = this->request();
  buffer = std::make_shared<IIBuffer_FatHandle>(handle);
  TRACE_FUNC_EXIT();
  return buffer;
}

size_t FatImageBufferPool::getHeapCount() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return 1;
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
