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

#include "../include/MtkHeader.h"
// #include <mtkcam-interfaces/common.h>
// #include <mtkcam-interfaces/utils/common.h>
// #include <mtkcam-interfaces/utils/ImageBufferHeap.h>
// #include <mtkcam-interfaces/utils/imagebuf/IDummyImageBufferHeap.h>
// #include <mtkcam-interfaces/utils/imagebuf/IIonImageBufferHeap.h>

#include "../include/BatchBufferPool.h"

#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_BATCH_BUFFER_POOL
#define PIPE_CLASS_TAG "BatchBufferPool"
#include "../include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

static MUINT32 queryStrideInPixels(MUINT32 fmt, MUINT32 i, MUINT32 width) {
  TRACE_FUNC_ENTER();
  MUINT32 pixel;
  pixel = Utils::Format::queryPlaneWidthInPixels(fmt, i, width) *
          Utils::Format::queryPlaneBitsPerPixel(fmt, i) / 8;
  TRACE_FUNC_EXIT();
  return pixel;
}

BatchBufferHandle::BatchBufferHandle(
    const std::shared_ptr<BufferPool<BatchBufferHandle>>& pool)
    : BufferHandle(pool), mType(BatchBufferHandle::ALLOCATE), mUsage(0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

BatchBufferHandle::~BatchBufferHandle() {}

std::shared_ptr<BatchBufferPool> BatchBufferPool::create(
    const char* clientName,
    const char* name,
    MUINT32 width,
    MUINT32 height,
    EImageFormat format,
    MUINT32 usage,
    const std::vector<MUINT32>& strideHint) {
  TRACE_FUNC_ENTER();
  Config config;
  config.size.w = width;
  config.size.h = height;
  config.format = format;
  config.usage = usage;
  config.strideHint = strideHint;
  TRACE_FUNC_EXIT();
  return create(clientName, name, config);
}

std::shared_ptr<BatchBufferPool> BatchBufferPool::create(
    const char* clientName,
    const char* name,
    const MSize& size,
    EImageFormat format,
    MUINT32 usage,
    const std::vector<MUINT32>& strideHint) {
  TRACE_FUNC_ENTER();
  Config config;
  config.size = size;
  config.format = format;
  config.usage = usage;
  config.strideHint = strideHint;
  TRACE_FUNC_EXIT();
  return create(clientName, name, config);
}

std::shared_ptr<BatchBufferPool>
BatchBufferPool::create(const char* clientName, const char* name,
                           const Config& config) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<BatchBufferPool> pool =
      std::make_shared<BatchBufferPool>(ProtectT(), clientName, name);
  if (pool == NULL) {
    MY_LOGE("OOM: %s: Cannot create BatchBufferPool", name);
  } else if (!pool->init(config)) {
    MY_LOGE("%s: BatchBufferPool init failed", name);
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
  return pool;
}

MVOID BatchBufferPool::destroy(std::shared_ptr<BatchBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  if (pool != NULL) {
    pool->releaseAll();
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
}

BatchBufferPool::BatchBufferPool(const ProtectT& protectT,
                                       const char* clientName,
                                       const char* name)
    : BufferPool<BatchBufferHandle>(clientName, name)
    , mAllocatorParam(0, MSize(), 0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

BatchBufferPool::~BatchBufferPool() {
  TRACE_FUNC_ENTER();
  uninit();
  TRACE_FUNC_EXIT();
}

MUINT32 BatchBufferPool::preAllocate(MUINT32 count) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return 0;
}

P2F::ImageInfo BatchBufferPool::getImageInfo() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mImageInfo;
}

EImageFormat BatchBufferPool::getImageFormat() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mFormat;
}

MSize BatchBufferPool::getImageSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mImageSize;
}

MBOOL BatchBufferPool::init(const Config& config) {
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

MBOOL BatchBufferPool::initConfig(const Config& config) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  const MUINT32& width = config.size.w;
  const MUINT32& height = config.size.h;
  const EImageFormat& format = config.format;
  const MUINT32& usage = config.usage;
  const std::vector<MUINT32>& strideHint = config.strideHint;

  if (!usage) {
    MY_LOGE("%s: Should specify image buffer usage", getName());
  } else if (!width || !height) {
    MY_LOGE("%s: Erronuous dimension (%dx%d)", getName(), width, height);
  } else {
    MY_LOGD("%s: %dx%d, fmt(0x%x)", getName(), width, height, format);
    mImageSize.w = width;
    mImageSize.h = height;
    mFormat = format;
    mUsage = usage;
    mBatchNum = (config.batchNum >= 1) ? config.batchNum : 1;
    mPlane = Utils::Format::queryPlaneCount(format);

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
      mImageInfo.mSize = mImageSize;
      mImageInfo.mStrideInBytes.resize(mPlane);

      void* r1 = memset(mStride, 0, sizeof(mStride));
      void* r2 = memset(mBoundary, 0, sizeof(mBoundary));
      mBufferSize = 0;
      for (unsigned i = 0; i < mPlane; ++i) {
        mStride[i] = queryStrideInPixels(mFormat, i, mImageSize.w);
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
            Utils::Format::queryPlaneHeightInPixels(mFormat, i, mImageSize.h);
        mImageInfo.mStrideInBytes[i] = mStride[i];
      }
      ret = initAllocatorParam();
    }
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL BatchBufferPool::initAllocatorParam() {
  TRACE_FUNC_ENTER();
  mAllocatorParam = mcam::IImageBufferAllocator::ImgParam(
      eImgFmt_BLOB, MSize(mBufferSize, 1), mUsage);
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID BatchBufferPool::uninit() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  if (mReady) {
    this->releaseAll();
    mReady = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

std::shared_ptr<BatchBufferHandle> BatchBufferPool::doAllocate() {
  TRACE_FUNC_ENTER();
  MBOOL ret = MTRUE;
  std::lock_guard<std::mutex> lock(mMutex);
  std::shared_ptr<BatchBufferHandle> bufferHandle;
  std::shared_ptr<FatHeap> fatHeap;

  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
    return NULL;
  }

  std::shared_ptr<BufferPool<BatchBufferHandle>> sharedPtrPool =
      shared_from_this();
  if ((bufferHandle = std::make_shared<BatchBufferHandle>(sharedPtrPool)) ==
      NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
    return NULL;
  }

  fatHeap = std::make_shared<FatHeap>(getClientName(), getName(),
            mBufferSize, mBatchNum, mUsage, mAllocateCB, mReleaseCB, mFormat);
  if (fatHeap == NULL) {
    MY_LOGE("OOM: %s: create FatHeap failed", getName());
    return NULL;
  }

  bufferHandle->mFatHeap = fatHeap;
  bufferHandle->mUsage = mUsage;
  bufferHandle->mType = BatchBufferHandle::ALLOCATE;
  bufferHandle->mImageBuffers.reserve(mBatchNum);
  for (size_t i = 0; i < mBatchNum; ++i) {
    std::shared_ptr<mcam::IImageBufferHeap> heap;
    std::shared_ptr<mcam::IImageBuffer> imageBuffer;

    heap = fatHeap->createDummyHeap();
    if (heap == NULL) {
      MY_LOGE("%s: dummy heap create failed", getName());
      ret = false;
      break;
    }

    imageBuffer = createImageBuffer(heap);
    if (imageBuffer == NULL) {
      MY_LOGE("%s: heap->createImageBuffer failed", getName());
      ret = false;
      break;
    }

    if (!imageBuffer->lockBuf(getName(), mUsage)) {
      MY_LOGE("%s: sub imageBuffer->lockBuf failed", getName());
      ret = false;
      break;
    }

    bufferHandle->mImageBuffers.push_back(imageBuffer);
  }

  if (!ret) {
    for (const auto& imageBuffer : bufferHandle->mImageBuffers) {
      imageBuffer->unlockBuf(getName());
    }
    bufferHandle = NULL;
  }

  TRACE_FUNC_EXIT();
  return bufferHandle;
}

std::shared_ptr<mcam::IImageBuffer> BatchBufferPool::createImageBuffer(
    const std::shared_ptr<mcam::IImageBufferHeap>& heap) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<mcam::IImageBuffer> imageBuffer = NULL;
  if (heap != NULL) {
    imageBuffer = heap->createImageBuffer_FromBlobHeap(
        0, mFormat, mImageSize, mStride);
  }
  TRACE_FUNC_EXIT();
  return imageBuffer;
}

MBOOL BatchBufferPool::doRelease(BatchBufferHandle* handle) {
  TRACE_FUNC_ENTER();

  // release should not need lock(mMutex)
  // becuare only BufferPool::releaseAll and
  // BufferPool::recycle calls release for handles for the pool,
  // and no handle can exist when IMemDrv is invalid

  MBOOL ret = MTRUE;

  if (!handle) {
    MY_LOGE("%s: BatchBufferHandle missing", getName());
    ret = MFALSE;
  } else {
    if (handle->mType == BatchBufferHandle::ALLOCATE) {
      for (const auto& imageBuffer : handle->mImageBuffers) {
        if (!imageBuffer) {
          MY_LOGE("%s: BatchBufferHandle::imageBuffer missing", getName());
          ret = MFALSE;
        } else if (!imageBuffer->unlockBuf(getName())) {
          MY_LOGE("%s: BatchBufferHandle unlockBuf failed", getName());
          ret = MFALSE;
        }
      }
    }
    handle->mImageBuffers.clear();
  }

  TRACE_FUNC_EXIT();
  return ret;
}

class IIBuffer_BatchBuffer : public IIBuffer {
 public:
  IIBuffer_BatchBuffer(const sb<BatchBufferHandle>& handle,
                       const std::shared_ptr<mcam::IImageBuffer>& image)
    : mHandle(handle)
    , mImageBuffer(image) {}

  virtual ~IIBuffer_BatchBuffer() {}

  mcam::IImageBuffer* getBufPtr() const override {
    return mImageBuffer.get();
  }

 private:
  sb<BatchBufferHandle> mHandle;
  std::shared_ptr<mcam::IImageBuffer> mImageBuffer;
};

ImgBuffer BatchBufferPool::requestIIBuffer() {
  TRACE_FUNC_ENTER();
  sb<BatchBufferHandle> handle;
  ImgBuffer buffer;
  handle = this->request();
  if (handle != NULL && handle->mImageBuffers.size()) {
    buffer = std::make_shared<IIBuffer_BatchBuffer>(handle,
                                                    handle->mImageBuffers[0]);
  }
  TRACE_FUNC_EXIT();
  return buffer;
}

std::vector<ImgBuffer> BatchBufferPool::requestBatch(size_t count) {
  TRACE_FUNC_ENTER();
  std::vector<ImgBuffer> batch;
  sb<BatchBufferHandle> handle;
  size_t num = count ? count : mBatchNum;
  if (count > mBatchNum) {
    MY_LOGW("%s: requestBatch count(%zu) > batchNum(%u)",
            getName(), count, mBatchNum);
    num = mBatchNum;
  }
  handle = this->request();
  if (handle == NULL) {
    MY_LOGE("%s: request handle = null", getName());
  } else {
    size_t max = handle->mImageBuffers.size();
    if (num > max) {
      MY_LOGW("%s: imageBuffers.size(%zu) != batchNum(%u)",
               getName(), max, mBatchNum);
      num = max;
    }
    batch.reserve(num);
    for (size_t i = 0; i < num; ++i) {
      std::shared_ptr<mcam::IImageBuffer> buffer = handle->mImageBuffers[i];
      batch.push_back(std::make_shared<IIBuffer_BatchBuffer>(handle, buffer));
    }
  }
  TRACE_FUNC_EXIT();
  return batch;
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
