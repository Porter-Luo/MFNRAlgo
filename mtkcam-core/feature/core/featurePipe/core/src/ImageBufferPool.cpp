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
#include <vector>
#include <string>

#include "../include/MtkHeader.h"
// #include <mtkcam-interfaces/common.h>
// #include <mtkcam-interfaces/utils/common.h>
// #include <mtkcam-interfaces/utils/ImageBufferHeap.h>
// #include <mtkcam-interfaces/utils/imagebuf/IIonImageBufferHeap.h>

#include "../include/ImageBufferPool.h"

#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_IMAGE_BUFFER_POOL
#define PIPE_CLASS_TAG "ImageBufferPool"
#include "../include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);

// use one single contiguous memory for all buffer planes
#define USE_SINGLE_BUFFER MTRUE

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

ImageBufferHandle::ImageBufferHandle(
    const std::shared_ptr<BufferPool<ImageBufferHandle>>& pool)
    : BufferHandle(pool), mType(ImageBufferHandle::ALLOCATE), mUsage(0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

ImageBufferHandle::~ImageBufferHandle() {}

std::shared_ptr<ImageBufferPool>
ImageBufferPool::create(const char* clientName,
                        const char* name,
                        MUINT32 width,
                        MUINT32 height,
                        EImageFormat format,
                        MUINT32 usage,
                        mcam::Dataspace color,
                        MBOOL singleBuffer) {
  TRACE_FUNC_ENTER();
  Config config;
  config.size.w = width;
  config.size.h = height;
  config.format = format;
  config.usage = usage;
  config.color = color;
  config.singleBuffer = singleBuffer;
  TRACE_FUNC_EXIT();
  return create(clientName, name, config);
}

std::shared_ptr<ImageBufferPool>
ImageBufferPool::create(const char* clientName,
                        const char* name,
                        const MSize& size,
                        EImageFormat format,
                        MUINT32 usage,
                        mcam::Dataspace color,
                        MBOOL singleBuffer,
                        const std::vector<MUINT32>& strideHint) {
  TRACE_FUNC_ENTER();
  Config config;
  config.size = size;
  config.format = format;
  config.usage = usage;
  config.color = color;
  config.singleBuffer = singleBuffer;
  config.strideHint = strideHint;
  TRACE_FUNC_EXIT();
  return create(clientName, name, config);
}

std::shared_ptr<ImageBufferPool>
ImageBufferPool::create(const char* clientName, const char* name,
                        const Config& config) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<ImageBufferPool> pool =
      std::make_shared<ImageBufferPool>(ProtectT(), clientName, name);
  if (pool == NULL) {
    MY_LOGE("OOM: %s: Cannot create ImageBufferPool", name);
  } else if (!pool->init(config)) {
    MY_LOGE("%s: ImageBufferPool init failed", name);
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
  return pool;
}

MVOID ImageBufferPool::destroy(std::shared_ptr<ImageBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  if (pool != NULL) {
    pool->releaseAll();
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
}

ImageBufferPool::ImageBufferPool(const ProtectT& protectT,
                                 const char* clientName,
                                 const char* name)
    : BufferPool<ImageBufferHandle>(clientName, name),
      mReady(MFALSE),
      mWidth(0),
      mHeight(0),
      mFormat(eImgFmt_YV12),
      mUsage(0),
      mPlane(0),
      mUseSingleBuffer(MTRUE),
      mBufferSize(0),
      mAllocatorParam(eImgFmt_BLOB, MSize(), 0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

ImageBufferPool::~ImageBufferPool() {
  TRACE_FUNC_ENTER();
  uninit();
  TRACE_FUNC_EXIT();
}

P2F::ImageInfo ImageBufferPool::getImageInfo() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mImageInfo;
}

EImageFormat ImageBufferPool::getImageFormat() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mFormat;
}

MSize ImageBufferPool::getImageSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MSize(mWidth, mHeight);
}

MBOOL ImageBufferPool::init(const Config& config) {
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

MBOOL ImageBufferPool::initConfig(const Config& config) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  const MUINT32& width = config.size.w;
  const MUINT32& height = config.size.h;
  const EImageFormat& format = config.format;
  const MUINT32& usage = config.usage;
  const MBOOL& singleBuffer = config.singleBuffer;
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

    if (mPlane >= 4) {
      MY_LOGE("%s: plane counter larger than 4, not supported", getName());
    } else if (mPlane > 0) {
      mImageInfo.mFormat = mFormat;
      mImageInfo.mSize = MSize(mWidth, mHeight);
      mImageInfo.mStrideInBytes.resize(mPlane);

      void* memsetRet;
      memsetRet = memset(mStride, 0, sizeof(mStride));
      if (memsetRet == 0) MY_LOGE("mStride memset fail !");
      memsetRet = memset(mBoundary, 0, sizeof(mBoundary));
      if (memsetRet == 0) MY_LOGE("mBoundary memset fail !");

      mBufferSize = 0;
      mUseSingleBuffer = (singleBuffer && mFormat != eImgFmt_ISP_TUNING);
      for (unsigned i = 0; i < mPlane; ++i) {
        if (NSCam::isHalUfbcFormat(mFormat) && mUseSingleBuffer) {
          mStride[i] = Utils::Format::queryUFBCImageSize(
                                        mFormat, mWidth, mHeight);
          mBufferSize += mStride[i];
        } else {
          mStride[i] = queryStrideInPixels(mFormat, i, mWidth);
          mStride[i] = toAlignNum(config.strideByteAlign, mStride[i]);
          mBufferSize += mStride[i] *
              Utils::Format::queryPlaneHeightInPixels(mFormat, i, mHeight);
        }
        mImageInfo.mStrideInBytes[i] = mStride[i];
        strideInBytesText += std::to_string(mStride[i])
                          + ((i != mPlane-1) ? "/" : "");
      }
      ret = initAllocatorParam();
    }

    MY_LOGD("%s: %dx%d, fmt(0x%x), single(%d), stride[%s]",
            getName(), width, height, format, singleBuffer,
            strideInBytesText.c_str());
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL ImageBufferPool::initAllocatorParam() {
  TRACE_FUNC_ENTER();
  if (mUseSingleBuffer) {
    mAllocatorParam = mcam::IImageBufferAllocator::ImgParam(
        eImgFmt_BLOB, MSize(mBufferSize, 1), mUsage);
  } else {
    mAllocatorParam = mcam::IImageBufferAllocator::ImgParam(
        mFormat, MSize(mWidth, mHeight), mUsage);

    size_t plane = mPlane < MAXPLANECOUNT ? mPlane : MAXPLANECOUNT;

    for (size_t i = 0; i < plane; ++i) {
      mAllocatorParam.strideInByte[i] = mImageInfo.mStrideInBytes[i];
    }
  }
  mAllocatorParam.dmaAddrEarlyMap = (mcam::eImgsysEarlyMap);
  mAllocatorParam.colorspace = (mColorSpace == mcam::Dataspace::UNKNOWN)
                                   ? DEFAULT_COLORSPACE
                                   : mColorSpace;
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID ImageBufferPool::uninit() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  if (mReady) {
    this->releaseAll();
    mReady = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

MBOOL ImageBufferPool::add(const std::shared_ptr<mcam::IImageBuffer>& image) {
  TRACE_FUNC_ENTER();

  MBOOL ret = MFALSE;
  std::lock_guard<std::mutex> lock(mMutex);
  std::shared_ptr<ImageBufferHandle> handle;

  std::shared_ptr<BufferPool<ImageBufferHandle>> sharedPtrPool =
      shared_from_this();
  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
  } else if (image == NULL) {
    MY_LOGE("%s: invalid buffer handle", getName());
  } else if ((handle = std::make_shared<ImageBufferHandle>(sharedPtrPool)) ==
             NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
  } else {
    // image->lockBuf(getName(), mUsage);
    handle->mImageBuffer = image;
    handle->mType = ImageBufferHandle::REGISTER;
    addToPool(handle);
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

std::shared_ptr<ImageBufferHandle> ImageBufferPool::doAllocate() {
  TRACE_FUNC_ENTER();

  std::lock_guard<std::mutex> lock(mMutex);

  std::shared_ptr<ImageBufferHandle> bufferHandle;
  std::shared_ptr<mcam::IImageBufferHeap> heap;

  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
    return NULL;
  }

  std::shared_ptr<BufferPool<ImageBufferHandle>> sharedPtrPool =
      shared_from_this();
  if ((bufferHandle = std::make_shared<ImageBufferHandle>(sharedPtrPool)) ==
      NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
    return NULL;
  }

  bool enableLog = false;
  heap = mcam::IImageBufferHeapFactory::create(getClientName(), getName(),
                                         mAllocatorParam, enableLog);
  if (heap == NULL) {
    MY_LOGE("%s: IIonImageBufferHeap create failed", getName());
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
  bufferHandle->mType = ImageBufferHandle::ALLOCATE;

  if (mAllocateCB) {
    mAllocateCB(bufferHandle->mImageBuffer.get(), PoolConfig::CBParam());
  }

  TRACE_FUNC_EXIT();
  return bufferHandle;
}

std::shared_ptr<mcam::IImageBuffer> ImageBufferPool::createImageBuffer(
    const std::shared_ptr<mcam::IImageBufferHeap>& heap) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<mcam::IImageBuffer> imageBuffer = NULL;
  if (heap != NULL) {
    if (mUseSingleBuffer) {
      imageBuffer = heap->createImageBuffer_FromBlobHeap(
          0, mFormat, MSize(mWidth, mHeight), mStride);
    } else {
      imageBuffer = heap->createImageBuffer();
    }
  }
  TRACE_FUNC_EXIT();
  return imageBuffer;
}

MBOOL ImageBufferPool::doRelease(ImageBufferHandle* handle) {
  TRACE_FUNC_ENTER();

  // release should not need lock(mMutex)
  // becuare only BufferPool::releaseAll and
  // BufferPool::recycle calls release for handles for the pool,
  // and no handle can exist when IMemDrv is invalid

  MBOOL ret = MTRUE;

  if (!handle) {
    MY_LOGE("%s: ImageBufferHandle missing", getName());
    ret = MFALSE;
  } else {
    if (handle->mImageBuffer == NULL) {
      MY_LOGE("%s: ImageBufferHandle::mImageBuffer missing", getName());
      ret = MFALSE;
    } else if (handle->mType == ImageBufferHandle::ALLOCATE) {
      if (mReleaseCB) {
        mReleaseCB(handle->mImageBuffer.get(), PoolConfig::CBParam());
      }
      if (!handle->mImageBuffer->unlockBuf(getName())) {
        MY_LOGE("%s: ImageBufferHandle unlockBuf failed", getName());
        ret = MFALSE;
      }
    }
    handle->mImageBuffer = NULL;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

class IIBuffer_ImageHandle : public IIBuffer {
 public:
  explicit IIBuffer_ImageHandle(const sb<ImageBufferHandle>& handle)
           : mHandle(handle) {}

  virtual ~IIBuffer_ImageHandle() {}

  mcam::IImageBuffer* getBufPtr() const override {
    return mHandle ? mHandle->mImageBuffer.get() : NULL;
  }

 private:
  sb<ImageBufferHandle> mHandle;
};

std::shared_ptr<IIBuffer> ImageBufferPool::requestIIBuffer() {
  TRACE_FUNC_ENTER();
  sb<ImageBufferHandle> handle;
  std::shared_ptr<IIBuffer> buffer;
  handle = this->request();
  buffer = std::make_shared<IIBuffer_ImageHandle>(handle);
  TRACE_FUNC_EXIT();
  return buffer;
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
