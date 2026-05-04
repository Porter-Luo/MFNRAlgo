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

#include "../include/GraphicBufferPool.h"
#include "../include/DebugControl.h"
#include "../include/MtkHeader.h"
#define PIPE_TRACE TRACE_GRAPHIC_BUFFER_POOL
#define PIPE_CLASS_TAG "GraphicBufferPool"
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

GraphicBufferHandle::GraphicBufferHandle(
    const std::shared_ptr<BufferPool<GraphicBufferHandle>>& pool)
    : BufferHandle(pool),
      mImageBuffer(NULL),
      mType(GraphicBufferHandle::ALLOCATE) {}

GraphicBufferHandle::~GraphicBufferHandle() {}

std::shared_ptr<GraphicBufferPool>
GraphicBufferPool::create(const char* clientName,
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

std::shared_ptr<GraphicBufferPool>
GraphicBufferPool::create(const char* clientName,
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

std::shared_ptr<GraphicBufferPool>
GraphicBufferPool::create(const char* clientName, const char* name,
                          const Config& config) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<GraphicBufferPool> pool =
      std::make_shared<GraphicBufferPool>(ProtectT(), clientName, name);
  if (pool == NULL) {
    MY_LOGE("OOM: %s: Cannot create GraphicBufferPool", name);
  } else if (!pool->init(config)) {
    MY_LOGE("%s: GraphicBufferPool init failed", name);
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
  return pool;
}

MVOID GraphicBufferPool::destroy(std::shared_ptr<GraphicBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  if (pool != NULL) {
    pool->releaseAll();
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
}

GraphicBufferPool::GraphicBufferPool(const ProtectT& protectT,
                                     const char* clientName,
                                     const char* name)
    : BufferPool<GraphicBufferHandle>(clientName, name),
      mReady(MFALSE),
      mWidth(0),
      mHeight(0),
      mImageFormat(eImgFmt_YV12),
      mImageUsage(0),
      mGraphicUsage(0),
      mPlane(0),
      mAllocatorParam(0, MSize(), 0) {}

GraphicBufferPool::~GraphicBufferPool() {
  uninit();
}

P2F::ImageInfo GraphicBufferPool::getImageInfo() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mImageInfo;
}

EImageFormat GraphicBufferPool::getImageFormat() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mImageFormat;
}

MSize GraphicBufferPool::getImageSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MSize(mWidth, mHeight);
}

MBOOL GraphicBufferPool::init(const Config& config) {
  TRACE_FUNC_ENTER();

  std::lock_guard<std::mutex> lock(mMutex);
  MBOOL ret = MFALSE;

  if (mReady) {
    MY_LOGE("%s: Already inited", getName());
  } else if (initConfig(config)) {
    mAllocateCB = config.allocateCB;
    mReleaseCB = config.releaseCB;
    mReady = MTRUE;
    ret = MTRUE;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MBOOL GraphicBufferPool::initConfig(const Config& config) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  const MUINT32& width = config.size.w;
  const MUINT32& height = config.size.h;
  const EImageFormat& format = config.format;
  const MUINT32& usage = config.usage;
  const mcam::Dataspace& color = config.color;

  if (!width || !height) {
    MY_LOGE("%s: Erronuous dimension (%dx%d)", getName(), width, height);
  } else {
    mWidth = width;
    mHeight = height;
    mImageFormat = format;
    mImageUsage = mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
                  mcam::eBUFFER_USAGE_SW_READ_OFTEN |
                  mcam::eBUFFER_USAGE_SW_WRITE_OFTEN;
    mGraphicUsage = usage;
    mPlane = Utils::Format::queryPlaneCount(mImageFormat);
    mColorSpace = color;
    std::string strideInBytesText;

    if (mPlane >= 4) {
      MY_LOGE("%s: plane counter larger than 4, not supported", getName());
    } else if (mPlane > 0) {
      mImageInfo.mFormat = mImageFormat;
      mImageInfo.mSize = MSize(mWidth, mHeight);
      mImageInfo.mStrideInBytes.resize(mPlane);

      void* r1 = memset(mStride, 0, sizeof(mStride));
      void* r2 = memset(mBoundary, 0, sizeof(mBoundary));
      for (unsigned i = 0; i < mPlane; ++i) {
        mStride[i] = queryStrideInPixels(mImageFormat, i, mWidth);
        mImageInfo.mStrideInBytes[i] = mStride[i];
        strideInBytesText += std::to_string(mImageInfo.mStrideInBytes[i])
                          + ((i != mPlane-1) ? "/" : "");
      }
      mAllocatorParam = mcam::IImageBufferAllocator::ImgParam(
          mImageFormat, MSize(mWidth, mHeight), mImageUsage | mGraphicUsage);
      mAllocatorParam.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;
      mAllocatorParam.colorspace = (mColorSpace == mcam::Dataspace::UNKNOWN)
                                       ? DEFAULT_COLORSPACE
                                       : mColorSpace;
      ret = MTRUE;
    }
    MY_LOGD("%s: %dx%d, fmt(0x%x/%s)", getName(), width, height, format,
            toStr(format), strideInBytesText.c_str());
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MVOID GraphicBufferPool::uninit() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  if (mReady) {
    this->releaseAll();
    mReady = MFALSE;
  }
  TRACE_FUNC_EXIT();
}

std::shared_ptr<GraphicBufferHandle> GraphicBufferPool::doAllocate() {
  TRACE_FUNC_ENTER();

  std::lock_guard<std::mutex> lock(mMutex);

  std::shared_ptr<GraphicBufferHandle> bufferHandle;
  std::shared_ptr<mcam::IImageBufferHeap> heap;

  if (!mReady) {
    MY_LOGE("%s: pool need init first", getName());
    return NULL;
  }

  std::shared_ptr<BufferPool<GraphicBufferHandle>> sharedPtrPool =
      shared_from_this();
  if ((bufferHandle = std::make_shared<GraphicBufferHandle>(sharedPtrPool)) ==
      NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
    return NULL;
  }

  bool enableLog = false;
  heap = mcam::IImageBufferHeapFactory::create(getClientName(), getName(),
                                         mAllocatorParam, enableLog);
  if (heap == NULL) {
    MY_LOGE("%s: IGrallocImageBufferHeap create failed", getName());
    return NULL;
  }

  bufferHandle->mImageBuffer = heap->createImageBuffer();
  if (bufferHandle->mImageBuffer == NULL) {
    MY_LOGE("%s: heap->createImageBuffer failed", getName());
    return NULL;
  }

  if (!bufferHandle->mImageBuffer->lockBuf(getName(), mImageUsage)) {
    MY_LOGE("%s: mImageBuffer->lockBuf failed", getName());
    return NULL;
  }
  // bufferHandle->mImageBuffer->syncCache(mcam::eCACHECTRL_INVALID);
  bufferHandle->mType = GraphicBufferHandle::ALLOCATE;

  if (mAllocateCB) {
    mAllocateCB(bufferHandle->mImageBuffer.get(), PoolConfig::CBParam());
  }

  TRACE_FUNC_EXIT();
  return bufferHandle;
}

MBOOL GraphicBufferPool::doRelease(GraphicBufferHandle* handle) {
  TRACE_FUNC_ENTER();

  MBOOL ret = MTRUE;
  if (!handle) {
    MY_LOGE("%s: GrpahicBufferHandle missing", getName());
    ret = MFALSE;
  } else {
    if (handle->mImageBuffer == NULL) {
      MY_LOGE("%s: GraphicBufferHandle::mImageBuffer missing", getName());
      ret = MFALSE;
    } else if (handle->mType == GraphicBufferHandle::ALLOCATE) {
      if (mReleaseCB) {
        mReleaseCB(handle->mImageBuffer.get(), PoolConfig::CBParam());
      }
      if (!handle->mImageBuffer->unlockBuf(getName())) {
        MY_LOGE("%s: Unlock buffer failed", getName());
        ret = MFALSE;
      }
    }

    handle->mImageBuffer = NULL;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

const char* GraphicBufferPool::toStr(EImageFormat format) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  switch (format) {
    case eImgFmt_RGBA8888:
      return "rgba8888";
    case eImgFmt_YV12:
      return "yv12";
    case eImgFmt_RAW16:
      return "raw16";
    case eImgFmt_RAW_OPAQUE:
      return "raw_opaque";
    case eImgFmt_BLOB:
      return "blob";
    case eImgFmt_RGBX8888:
      return "rgbx8888";
    case eImgFmt_RGB888:
      return "rgb888";
    case eImgFmt_RGB565:
      return "rgb565";
    case eImgFmt_BGRA8888:
      return "bgra8888";
    case eImgFmt_YUY2:
      return "yuy2";
    case eImgFmt_NV16:
      return "nv16";
    case eImgFmt_NV21:
      return "nv21";
    case eImgFmt_NV12:
      return "nv12";
    case eImgFmt_Y8:
      return "y8";
    case eImgFmt_Y16:
      return "y16";
    default:
      return "unknown";
  }
}

class IIBuffer_GraphicHandle : public IIBuffer {
 public:
  explicit IIBuffer_GraphicHandle(const sb<GraphicBufferHandle>& handle)
      : mHandle(handle) {}

  virtual ~IIBuffer_GraphicHandle() {}

  mcam::IImageBuffer* getBufPtr() const override {
    return mHandle ? mHandle->mImageBuffer.get() : NULL;
  }

 private:
  sb<GraphicBufferHandle> mHandle;
};

std::shared_ptr<IIBuffer> GraphicBufferPool::requestIIBuffer() {
  TRACE_FUNC_ENTER();
  sb<GraphicBufferHandle> handle;
  std::shared_ptr<IIBuffer> buffer;
  handle = this->request();
  buffer = std::make_shared<IIBuffer_GraphicHandle>(handle);
  TRACE_FUNC_EXIT();
  return buffer;
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
