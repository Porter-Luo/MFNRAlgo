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

#include "../include/MtkHeader.h"
// #include <mtkcam-interfaces/common.h>
// #include <mtkcam-interfaces/utils/common.h>
// #include <mtkcam-interfaces/utils/SecureBufferHeap.h>
// #include <mtkcam-interfaces/utils/imagebuf/IIonSecureBufferHeap.h>

#include "../include/SecureBufferPool.h"

#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_SECURE_BUFFER_POOL
#define PIPE_CLASS_TAG "SecureBufferPool"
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

SecureBufferHandle::SecureBufferHandle(
    const std::shared_ptr<BufferPool<SecureBufferHandle>>& pool)
    : BufferHandle(pool), mType(SecureBufferHandle::ALLOCATE), mUsage(0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

SecureBufferHandle::~SecureBufferHandle() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

std::shared_ptr<SecureBufferPool>
SecureBufferPool::create(const char* clientName,
                         const char* name,
                         MUINT32 width,
                         MUINT32 height,
                         EImageFormat format,
                         MUINT32 usage,
                         NSCam::SecType secType) {
  TRACE_FUNC_ENTER();
  Config config;
  config.size.w = width;
  config.size.h = height;
  config.format = format;
  config.usage = usage;
  config.secType = secType;
  TRACE_FUNC_EXIT();
  return create(clientName, name, config);
}

std::shared_ptr<SecureBufferPool>
SecureBufferPool::create(const char* clientName,
                         const char* name,
                         const MSize& size,
                         EImageFormat format,
                         MUINT32 usage,
                         NSCam::SecType secType) {
  TRACE_FUNC_ENTER();
  Config config;
  config.size = size;
  config.format = format;
  config.usage = usage;
  config.secType = secType;
  TRACE_FUNC_EXIT();
  return create(clientName, name, config);
}

std::shared_ptr<SecureBufferPool>
SecureBufferPool::create(const char* clientName, const char* name,
                         const Config& config) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<SecureBufferPool> pool =
      std::make_shared<SecureBufferPool>(ProtectT(), clientName, name);
  if (pool == NULL) {
    MY_LOGE("OOM: %s: Cannot create SecureBufferPool", name);
  } else if (!pool->init(config)) {
    MY_LOGE("%s: SecureBufferPool init failed", name);
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
  return pool;
}

MVOID SecureBufferPool::destroy(std::shared_ptr<SecureBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  if (pool != NULL) {
    pool->releaseAll();
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
}

SecureBufferPool::SecureBufferPool(const ProtectT& protectT,
                                   const char* clientName,
                                   const char* name)
    : BufferPool<SecureBufferHandle>(clientName, name),
      mReady(MFALSE),
      mWidth(0),
      mHeight(0),
      mFormat(eImgFmt_YV12),
      mUsage(0),
      mPlane(0),
      mSecType(SecType::mem_protected),
      mBufferSize(0),
      mAllocatorParam(0, MSize(), 0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

SecureBufferPool::~SecureBufferPool() {
  TRACE_FUNC_ENTER();
  uninit();
  TRACE_FUNC_EXIT();
}

EImageFormat SecureBufferPool::getImageFormat() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mFormat;
}

MSize SecureBufferPool::getImageSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MSize(mWidth, mHeight);
}

MBOOL SecureBufferPool::init(const Config& config) {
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

MBOOL SecureBufferPool::initConfig(const Config& config) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  const MUINT32& width = config.size.w;
  const MUINT32& height = config.size.h;
  const EImageFormat& format = config.format;
  const MUINT32& usage = config.usage;
  const NSCam::SecType& secType = config.secType;

  if (!usage) {
    MY_LOGE("%s: Should specify image buffer usage", getName());
  } else if (!width || !height) {
    MY_LOGE("%s: Erronuous dimension (%dx%d)", getName(), width, height);
  } else {
    MY_LOGD("%s: %dx%d, fmt(0x%x)", getName(), width, height, format);
    mWidth = width;
    mHeight = height;
    mFormat = format;
    mUsage = usage;
    mPlane = Utils::Format::queryPlaneCount(format);
    mSecType = secType;

    if (mPlane >= 4) {
      MY_LOGE("%s: plane counter larger than 4, not supported", getName());
    } else {
      void *r1 = memset(mStride, 0, sizeof(mStride));
      void *r2 = memset(mBoundary, 0, sizeof(mBoundary));
      mBufferSize = 0;
      for (unsigned i = 0; i < mPlane; ++i) {
        mStride[i] = queryStrideInPixels(mFormat, i, mWidth);
        mBufferSize += queryPlanePixel(mFormat, i, mWidth, mHeight);
      }
      ret = initAllocatorParam();
    }
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL SecureBufferPool::initAllocatorParam() {
  TRACE_FUNC_ENTER();

  //  mAllocatorParam = mcam::IImageBufferAllocator::ImgParam(mBufferSize, 0);
  mAllocatorParam =
      mcam::IImageBufferAllocator::ImgParam(mFormat,
                                MSize(mWidth, mHeight), mUsage);
  mAllocatorParam.secType = mSecType;
  mAllocatorParam.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;

  TRACE_FUNC_EXIT();
  return MTRUE;
}

MVOID SecureBufferPool::uninit() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  if (mReady) {
    this->releaseAll();
    mReady = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

MBOOL SecureBufferPool::add(const std::shared_ptr<mcam::IImageBuffer>& image) {
  TRACE_FUNC_ENTER();

  MBOOL ret = MFALSE;
  std::lock_guard<std::mutex> lock(mMutex);
  std::shared_ptr<SecureBufferHandle> handle;

  std::shared_ptr<BufferPool<SecureBufferHandle>> sharedPtrPool =
      shared_from_this();
  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
  } else if (image == NULL) {
    MY_LOGE("%s: invalid buffer handle", getName());
  } else if ((handle = std::make_shared<SecureBufferHandle>(sharedPtrPool)) ==
             NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
  } else {
    // image->lockBuf(getName(), mUsage);
    handle->mSecureBuffer = image;
    handle->mType = SecureBufferHandle::REGISTER;
    addToPool(handle);
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

std::shared_ptr<SecureBufferHandle> SecureBufferPool::doAllocate() {
  TRACE_FUNC_ENTER();

  std::lock_guard<std::mutex> lock(mMutex);

  std::shared_ptr<SecureBufferHandle> bufferHandle;

  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
    return NULL;
  }

  std::shared_ptr<BufferPool<SecureBufferHandle>> sharedPtrPool =
      shared_from_this();
  if ((bufferHandle = std::make_shared<SecureBufferHandle>(sharedPtrPool)) ==
      NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
    return NULL;
  }

  bool enableLog = false;
  std::shared_ptr<mcam::IImageBufferHeap> heap =
                  mcam::IImageBufferHeapFactory::create(
                  getClientName(), LOG_TAG, mAllocatorParam, enableLog);
  if (heap == NULL) {
    MY_LOGE("Allocate secure tuning buffer failed!");
    return NULL;
  }

  bufferHandle->mSecureBuffer = createSecureBuffer(heap);
  if (bufferHandle->mSecureBuffer == NULL) {
    MY_LOGE("%s: heap->createSecureBuffer failed", getName());
    return NULL;
  }

  if (!bufferHandle->mSecureBuffer->lockBuf(getName(), mUsage)) {
    MY_LOGE("%s: mSecureBuffer->lockBuf failed", getName());
    return NULL;
  }
  // bufferHandle->mSecureBuffer->syncCache(mcam::eCACHECTRL_INVALID);

  bufferHandle->mUsage = mUsage;
  bufferHandle->mType = SecureBufferHandle::ALLOCATE;

  if (mAllocateCB) {
    mAllocateCB(bufferHandle->mSecureBuffer.get(), PoolConfig::CBParam());
  }

  TRACE_FUNC_EXIT();
  return bufferHandle;
}

std::shared_ptr<mcam::IImageBuffer> SecureBufferPool::createSecureBuffer(
    const std::shared_ptr<mcam::IImageBufferHeap>& heap) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<mcam::IImageBuffer> SecureBuffer = NULL;
  if (heap != NULL) {
    SecureBuffer = heap->createImageBuffer();
  }

  TRACE_FUNC_EXIT();
  return SecureBuffer;
}

MBOOL SecureBufferPool::doRelease(SecureBufferHandle* handle) {
  TRACE_FUNC_ENTER();

  // release should not need lock(mMutex)
  // becuare only BufferPool::releaseAll and
  // BufferPool::recycle calls release for handles for the pool,
  // and no handle can exist when IMemDrv is invalid

  MBOOL ret = MTRUE;

  if (!handle) {
    MY_LOGE("%s: SecureBufferHandle missing", getName());
    ret = MFALSE;
  } else {
    if (handle->mSecureBuffer == NULL) {
      MY_LOGE("%s: SecureBufferHandle::mSecureBuffer missing", getName());
      ret = MFALSE;
    } else if (handle->mType == SecureBufferHandle::ALLOCATE) {
      if (mReleaseCB) {
        mReleaseCB(handle->mSecureBuffer.get(), PoolConfig::CBParam());
      }
      if (!handle->mSecureBuffer->unlockBuf(getName())) {
        MY_LOGE("%s: SecureBufferHandle unlockBuf failed", getName());
        ret = MFALSE;
      }
    }
    handle->mSecureBuffer = NULL;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

class IIBuffer_SecureHandle : public IIBuffer {
 public:
  explicit IIBuffer_SecureHandle(const sb<SecureBufferHandle>& handle)
      : mHandle(handle) {}

  virtual ~IIBuffer_SecureHandle() {}

  mcam::IImageBuffer* getBufPtr() const override {
    return mHandle ? mHandle->mSecureBuffer.get() : NULL;
  }

 private:
  sb<SecureBufferHandle> mHandle;
};

std::shared_ptr<IIBuffer> SecureBufferPool::requestIIBuffer() {
  TRACE_FUNC_ENTER();
  sb<SecureBufferHandle> handle;
  std::shared_ptr<IIBuffer> buffer;
  handle = this->request();
  buffer = std::make_shared<IIBuffer_SecureHandle>(handle);
  TRACE_FUNC_EXIT();
  return buffer;
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
