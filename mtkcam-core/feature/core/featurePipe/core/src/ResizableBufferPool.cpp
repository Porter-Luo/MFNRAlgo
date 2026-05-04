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
#include <algorithm>

#include "../include/MtkHeader.h"
#include "../include/ResizableBufferPool.h"

#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_RESIZABLE_BUFFER_POOL
#define PIPE_CLASS_TAG "ResizableBufferPool"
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

ResizableBufferHandle::ResizableBufferHandle(
    const std::shared_ptr<BufferPool<ResizableBufferHandle>>& pool,
    const std::string& name, const PixelAlign& pixelAlign,
    const MUINT32& bufferSize)
    : BufferHandle(pool), mBufferSize(bufferSize),
      mName(name), mPixelAlign(pixelAlign),
      mType(ResizableBufferHandle::ALLOCATE), mUsage(0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

ResizableBufferHandle::~ResizableBufferHandle() {}

std::shared_ptr<ResizableBufferPool>
ResizableBufferPool::create(const char* clientName,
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

std::shared_ptr<ResizableBufferPool>
ResizableBufferPool::create(const char* clientName,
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

std::shared_ptr<ResizableBufferPool>
ResizableBufferPool::create(const char* clientName, const char* name,
                           const Config& config) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<ResizableBufferPool> pool =
      std::make_shared<ResizableBufferPool>(ProtectT(), clientName, name);
  if (pool == NULL) {
    MY_LOGE("OOM: %s: Cannot create ResizableBufferPool", name);
  } else if (!pool->init(config)) {
    MY_LOGE("%s: ResizableBufferPool init failed", name);
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
  return pool;
}

MVOID ResizableBufferPool::destroy(std::shared_ptr<ResizableBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  if (pool != NULL) {
    pool->releaseAll();
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
}

ResizableBufferPool::ResizableBufferPool(const ProtectT& protectT,
                                       const char* clientName,
                                       const char* name)
    : BufferPool<ResizableBufferHandle>(clientName, name),
      mReady(MFALSE),
      mWidth(0),
      mHeight(0),
      mFormat(eImgFmt_YV12),
      mUsage(0),
      mPlane(0),
      mUseSingleBuffer(MTRUE),
      mBufferSize(0),
      mAllocatorParam(eImgFmt_BLOB, MSize(), 0),
      mFatHeapNeeded(0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

ResizableBufferPool::~ResizableBufferPool() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

P2F::ImageInfo ResizableBufferPool::getImageInfo() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mImageInfo;
}

EImageFormat ResizableBufferPool::getImageFormat() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mFormat;
}

MSize ResizableBufferPool::getImageSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MSize(mWidth, mHeight);
}

MBOOL ResizableBufferPool::init(const Config& config) {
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

MBOOL ResizableBufferPool::initConfig(const Config& config) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  const MBOOL& needFat = config.needFat;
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
    mNeedFat = needFat;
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
      mStrideByteAlign = config.strideByteAlign;
      mUseSingleBuffer = (singleBuffer && mFormat != eImgFmt_ISP_TUNING);
      mPixelAlign = config.pixelAlign;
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

MBOOL ResizableBufferPool::initAllocatorParam() {
  TRACE_FUNC_ENTER();
  if (mUseSingleBuffer) {
    mAllocatorParam = mcam::IImageBufferAllocator::ImgParam(
        eImgFmt_BLOB, MSize(mBufferSize, 1), mUsage);
  } else {
    mAllocatorParam = mcam::IImageBufferAllocator::ImgParam(
        mFormat, MSize(mWidth, mHeight), mUsage);
  }
  mAllocatorParam.dmaAddrEarlyMap = (mcam::eImgsysEarlyMap);
  mAllocatorParam.colorspace = (mColorSpace == mcam::Dataspace::UNKNOWN)
                                   ? DEFAULT_COLORSPACE
                                   : mColorSpace;
  mAllocatorParam.hwsync = MTRUE;
  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID ResizableBufferPool::uninit() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  if (mReady) {
    this->releaseAll();
    mFatHeap = NULL;
    mReady = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

MBOOL ResizableBufferPool::add(
    const std::shared_ptr<mcam::IImageBuffer>& image) {
  TRACE_FUNC_ENTER();

  MBOOL ret = MFALSE;

  std::string poolName = getName();
  std::lock_guard<std::mutex> lock(mMutex);
  std::shared_ptr<ResizableBufferHandle> handle;

  std::shared_ptr<BufferPool<ResizableBufferHandle>> sharedPtrPool =
      shared_from_this();
  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
  } else if (image == NULL) {
    MY_LOGE("%s: invalid buffer handle", getName());
  } else if ((handle =
              std::make_shared<ResizableBufferHandle>(sharedPtrPool,
              poolName, mPixelAlign, mBufferSize)) ==
              NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
  } else {
    // image->lockBuf(getName(), mUsage);
    handle->mImageBuffer = image;
    handle->mType = ResizableBufferHandle::REGISTER;
    addToPool(handle);
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MUINT32 ResizableBufferPool::preAllocate(MUINT32 count) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  mFatHeapNeeded += count;
  TRACE_FUNC_EXIT();
  return count;
}

std::shared_ptr<ResizableBufferHandle> ResizableBufferPool::doAllocate() {
  TRACE_FUNC_ENTER();

  std::lock_guard<std::mutex> lock(mMutex);

  std::shared_ptr<ResizableBufferHandle> bufferHandle;
  std::shared_ptr<mcam::IImageBufferHeap> heap;
  std::string poolName = getName();

  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
    return NULL;
  }

  std::shared_ptr<BufferPool<ResizableBufferHandle>> sharedPtrPool =
      shared_from_this();
  if ((bufferHandle = std::make_shared<ResizableBufferHandle>(sharedPtrPool,
      poolName, mPixelAlign, mBufferSize)) ==
      NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
    return NULL;
  }

  bool enableLog = false;

  if (mNeedFat) {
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
  }

  if (mNeedFat) {
    heap = mFatHeap->createDummyHeap();
  } else {
    heap = mcam::IImageBufferHeapFactory::create(getClientName(), getName(),
                                         mAllocatorParam, enableLog);
  }

  if (heap == NULL) {
    MY_LOGE("%s: IIonImageBufferHeap create failed", getName());
    return MFALSE;
  }

  bufferHandle->mImageBufferHeap = heap;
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

  const auto& imageBuffer = bufferHandle->mImageBuffer;
  auto& info = bufferHandle->mvImageBufferInfos.emplace_back();

  info.mImageBuffer = imageBuffer;
  info.mRemakeSize = imageBuffer->getImgSize();

  bufferHandle->mUsage = mUsage;
  bufferHandle->mType = ResizableBufferHandle::ALLOCATE;

  if (mAllocateCB) {
    mAllocateCB(bufferHandle->mImageBuffer.get(), PoolConfig::CBParam());
  }

  TRACE_FUNC_EXIT();
  return bufferHandle;
}

std::shared_ptr<mcam::IImageBuffer> ResizableBufferPool::createImageBuffer(
    const std::shared_ptr<mcam::IImageBufferHeap>& heap) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<mcam::IImageBuffer> imageBuffer = NULL;
  if (heap != NULL) {
    if (mUseSingleBuffer || mNeedFat) {
      imageBuffer = heap->createImageBuffer_FromBlobHeap(
          0, mFormat, MSize(mWidth, mHeight), mStride);
    } else {
      imageBuffer = heap->createImageBuffer();
    }
  }
  TRACE_FUNC_EXIT();
  return imageBuffer;
}

MBOOL ResizableBufferPool::doRelease(ResizableBufferHandle* handle) {
  TRACE_FUNC_ENTER();

  // release should not need lock(mMutex)
  // becuare only BufferPool::releaseAll and
  // BufferPool::recycle calls release for handles for the pool,
  // and no handle can exist when IMemDrv is invalid

  MBOOL ret = MTRUE;
  MUINT32 index = 0;
  std::string poolName = getName();
  std::string bufName;

  if (!handle) {
    MY_LOGE("%s: ResizableBufferHandle missing", getName());
    ret = MFALSE;
  } else {
    if (handle->mImageBuffer == NULL) {
      MY_LOGE("%s: ResizableBufferHandle::mImageBuffer missing", getName());
      ret = MFALSE;
    } else if (handle->mType == ResizableBufferHandle::ALLOCATE) {
      if (mReleaseCB) {
        mReleaseCB(handle->mImageBuffer.get(), PoolConfig::CBParam());
      }
    }
    for (auto& info : handle->mvImageBufferInfos) {
      bufName = index ? poolName + "_" + std::to_string(index)
                : poolName;
      if (info.mImageBuffer && !info.mImageBuffer->unlockBuf(bufName.c_str())) {
        MY_LOGE("%s: ResizableBufferHandle unlockBuf failed", bufName.c_str());
        ret = MFALSE;
      }
      info.mImageBuffer = NULL;
      ++index;
    }
    handle->mImageBuffer = NULL;
    handle->mFatHeap = NULL;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

class IIBuffer_ResizableHandle : public IIBuffer {
 public:
  explicit IIBuffer_ResizableHandle(
            const sb<ResizableBufferHandle>& handle,
            const EImageFormat& format,
            const ByteAlign& strideByteAlign)
           : mHandle(handle), mFormat(format),
             mStrideByteAlign(strideByteAlign) {
            mImageBufferPtr = mHandle ? mHandle->mImageBuffer.get() : NULL;
           }

  explicit IIBuffer_ResizableHandle(
            const sb<ResizableBufferHandle>& handle,
            const EImageFormat& format,
            const ByteAlign& strideByteAlign,
            mcam::IImageBuffer* imgBufPtr)
           : mHandle(handle), mFormat(format),
             mStrideByteAlign(strideByteAlign),
             mImageBufferPtr(imgBufPtr) {}

  virtual ~IIBuffer_ResizableHandle() {}

  mcam::IImageBuffer* getBufPtr() const override {
    return mImageBufferPtr;
  }

  std::shared_ptr<IIBuffer> remakeBuffer(const MSize& size) {
    TRACE_FUNC_ENTER();

    static MINT32 print = getProp(KEY_CORE_BUF_POOL_PRINT, 0);

    MUINT32 index = 0;
    for (auto& info : mHandle->mvImageBufferInfos) {
      if (info.mRemakeSize == size) {
        if (info.mImageBuffer.get() == mImageBufferPtr) return nullptr;

        std::shared_ptr<IIBuffer> buffer =
          std::make_shared<IIBuffer_ResizableHandle>(mHandle, mFormat,
                                                    mStrideByteAlign,
                                                    info.mImageBuffer.get());
        MY_LOGD_IF(print, "%s: Make New IIbuffer %dx%d, fmt(0x%x)",
             mHandle->mName.c_str(), size.w, size.h, mFormat);
        return buffer;
      }
      ++index;
    }
    std::string strideInBytesText;
    MUINT32 plane = Utils::Format::queryPlaneCount(mFormat);
    PixelAlign& pixelAlign = mHandle->mPixelAlign;
    MSize refineSize = toPixelAlignNum(pixelAlign, size);
    MUINT32 bufferSize = 0;
    size_t stride[3] = {0};
    for (unsigned i = 0; i < plane; ++i) {
      if (NSCam::isHalUfbcFormat(mFormat)) {
        stride[i] = Utils::Format::queryUFBCImageSize(
                                      mFormat, refineSize.w, refineSize.h);
        bufferSize += stride[i];
      } else {
        stride[i] = queryStrideInPixels(mFormat, i, refineSize.w);
        stride[i] = pixelAlign == PixelAlign::NONE ?
                    toAlignNum(mStrideByteAlign, stride[i])
                    : stride[i];
        bufferSize += stride[i] *
            Utils::Format::queryPlaneHeightInPixels(mFormat, i, refineSize.h);
      }
      strideInBytesText += std::to_string(stride[i])
                        + ((i != plane-1) ? "/" : "");
    }

    MY_LOGF_IF(bufferSize > mHandle->mBufferSize,
               "%s: New IIbuffer Size [%d] is larger than Image Heap Size [%d]!"
               "Buffer size exceeds heap size may cause troubles."
               "New size info: "
               "fmt(0x%x), %dx%d, stride[%s], total buffer size [%d]",
               mHandle->mName.c_str(), bufferSize, mHandle->mBufferSize,
               mFormat, size.w, size.h, strideInBytesText.c_str(), bufferSize);

    MY_LOGD_IF(print,
      "%s: IIbuffer Size Changed to %dx%d, fmt(0x%x), stride[%s]",
      mHandle->mName.c_str(), size.w, size.h, mFormat,
      strideInBytesText.c_str());

    std::shared_ptr<mcam::IImageBuffer> imageBuffer = NULL;
    if (mHandle->mImageBufferHeap != NULL) {
      imageBuffer = mHandle->mImageBufferHeap->
        createImageBuffer_FromBlobHeap(
          0, mFormat, size, stride);
    }
    std::string bufName = mHandle->mName + "_" + std::to_string(index);
    if (imageBuffer != NULL) {
      if (!imageBuffer->lockBuf(bufName.c_str(), PoolConfig::USAGE_HW_AND_SW)) {
        MY_LOGE("%s: mImageBuffer->lockBuf failed", bufName.c_str());
        return NULL;
      }

      auto& info = mHandle->mvImageBufferInfos.emplace_back();

      info.mImageBuffer = imageBuffer;
      info.mRemakeSize = size;
    }

    std::shared_ptr<IIBuffer> buffer =
          std::make_shared<IIBuffer_ResizableHandle>(mHandle, mFormat,
                                                    mStrideByteAlign,
                                                    imageBuffer.get());
    return buffer;

    TRACE_FUNC_EXIT();
  }

 private:
  sb<ResizableBufferHandle> mHandle;
  EImageFormat mFormat;
  ByteAlign mStrideByteAlign;
  mcam::IImageBuffer* mImageBufferPtr;
};

std::shared_ptr<IIBuffer> ResizableBufferPool::requestIIBuffer() {
  TRACE_FUNC_ENTER();
  sb<ResizableBufferHandle> handle;
  std::shared_ptr<IIBuffer> buffer;
  handle = this->request();
  buffer = std::make_shared<IIBuffer_ResizableHandle>(handle, mFormat,
                                                      mStrideByteAlign);
  TRACE_FUNC_EXIT();
  return buffer;
}

size_t ResizableBufferPool::getHeapCount() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mNeedFat ? 1 : this->peakPoolSize();
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
