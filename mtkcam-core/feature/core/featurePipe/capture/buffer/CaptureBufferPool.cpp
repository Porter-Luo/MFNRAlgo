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
 * MediaTek Inc. (C) 2018. All rights reserved.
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
#include "featurePipe/capture/buffer/CaptureBufferPool.h"
//
#include <memory>
#include <utility>
#include <vector>
//
#include "mtkcam-core/feature/utils/p2/P2Trace.h"
#include "mtkcam-core/hw/imgstream/IImgStream.h"
//
#define PIPE_CLASS_TAG "Pool"
#define PIPE_TRACE TRACE_CAPTURE_FEATURE_NODE
#include "featurePipe/core/include/PipeLog.h"

#define USE_POOL_CB 0

CAM_ULOG_DECLARE_MODULE_ID(MOD_P2_CAPTURE_FPIPE);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace NSCapture {

static inline bool isGraphicBuffer(NSCam::EImageFormat fmt) {
  switch (fmt) {
    case eImgFmt_RGBA8888:
    case eImgFmt_YV12:
    case eImgFmt_RAW16:
    case eImgFmt_RAW_OPAQUE:
    case eImgFmt_BLOB:
    case eImgFmt_RGBX8888:
    case eImgFmt_RGB888:
    case eImgFmt_RGB565:
    case eImgFmt_BGRA8888:
    case eImgFmt_YUY2:
    case eImgFmt_NV16:
    case eImgFmt_NV21:
    case eImgFmt_NV12:
    case eImgFmt_Y8:
    case eImgFmt_Y16:
      return true;
    default:
      return false;
  }
}

CaptureBufferPool::CaptureBufferPool(const char* name, MUINT32 uLogLevel)
  : mName(name),
    mbInit(MFALSE),
    mLogLevel(uLogLevel) {
  mUsePoolCB = NSCam::Utils::Properties::property_get_int32(
    "vendor.debug.camera.force.poolcb", USE_POOL_CB);
}

CaptureBufferPool::~CaptureBufferPool() {
  uninit();
}

MBOOL CaptureBufferPool::init(std::vector<BufferConfig> vBufConfig) {
  std::lock_guard<std::mutex> _l(mPoolLock);

  if (mbInit) {
    MY_LOGE("do init when it's already init!");
    return MFALSE;
  }

  mvImagePools.clear();

  for (auto& bufConf : vBufConfig) {
    MY_LOGD("[%s] s:%dx%d f:%d min:%d max:%d", bufConf.name, bufConf.width,
            bufConf.height, bufConf.format, bufConf.minCount, bufConf.maxCount);

    // SmartBuffer
    std::shared_ptr<IBufferPool> pImagePool;
#ifdef FORCE_GRALLOC
    MBOOL bGraphicBuffer = MTRUE;
#else
    MBOOL bGraphicBuffer = MFALSE;
#endif
    // internal format don't support Graphic buffer
    if (bGraphicBuffer && !isGraphicBuffer((EImageFormat)bufConf.format)) {
      bGraphicBuffer = MFALSE;
    }

    PoolConfig config;

    config.size = MSize(bufConf.width, bufConf.height);
    config.format = bufConf.format;
    config.usage = bGraphicBuffer ? PoolConfig::USAGE_HW_TEXTURE
                                  : PoolConfig::USAGE_HW_AND_SW;
    if (mUsePoolCB) {
      config.allocateCB = allocateCB;
      config.releaseCB = releaseCB;
    }

    if (bGraphicBuffer) {
      pImagePool =
          GraphicBufferPool::create(bufConf.name, bufConf.name, config);
    } else {
      config.singleBuffer = MFALSE;
      pImagePool =
          ImageBufferPool::create(bufConf.name, bufConf.name, config);
    }

    if (pImagePool == nullptr) {
      MY_LOGE("create [%s] failed!", bufConf.name);
      return MFALSE;
    }
    mvImagePools.insert(std::make_pair(
        std::make_tuple(bufConf.width, bufConf.height, bufConf.format),
        pImagePool));
  }

  mbInit = MTRUE;
  return MTRUE;
}

MBOOL CaptureBufferPool::uninit() {
  std::lock_guard<std::mutex> _l(mPoolLock);

  if (!mbInit) {
    MY_LOGE("do uninit when it's not init yet!");
    return MFALSE;
  }

  // image buffers release
  for (auto& pool : mvImagePools) {
    IBufferPool::destroy(pool.second);
  }
  mvImagePools.clear();

  mbInit = MFALSE;
  return MTRUE;
}

MBOOL CaptureBufferPool::allocate() {
  MBOOL ret = MTRUE;
  MY_LOGD("ret:%d", ret);
  return ret;
}

std::shared_ptr<IIBuffer> CaptureBufferPool::getImageBuffer(
    const MSize& size,
    const MUINT32 format,
    const mcam::Dataspace colorSpace,
    MSize align,
    MBOOL bGraphicBuffer) {
  std::shared_ptr<IBufferPool> pImagePool;
  {
    std::lock_guard<std::mutex> _l(mPoolLock);

    auto ceil = [](MUINT32 val, MUINT32 align) {
      if (align) {
        if (align & (align - 1))
          MY_LOGE("not valid alignment(%d) to value(%d)", align, val);
        else
          return (val + align - 1) & ~(align - 1);
      }
      return val;
    };

#ifdef FORCE_GRALLOC
    bGraphicBuffer = MTRUE;
#endif
    // internal format don't support Graphic buffer
    if (bGraphicBuffer && !isGraphicBuffer((EImageFormat)format)) {
      bGraphicBuffer = MFALSE;
    }

    PoolKey_T poolKey =
        std::make_tuple(size.w << 16 | size.h, align.w << 16 | align.h,
                        format << 1 | bGraphicBuffer);

    if (mvImagePools.count(poolKey) <= 0) {
      MBOOL bUseSingleBuffer =
          (format == eImgFmt_I422 || format == eImgFmt_NV12);
      MUINT32 w = ceil(size.w, align.w);
      MUINT32 h = ceil(size.h, align.h);

      if ((MUINT32)size.w != w || (MUINT32)size.h != h) {
        MY_LOGD("alloc buffer Pool: format(%d), (%d,%d)=>(%d,%d)", format,
                size.w, size.h, w, h);
      }

      std::shared_ptr<IBufferPool> pImagePool;
      PoolConfig config;

      config.size = MSize(w, h);
      config.format = (EImageFormat)format;
      config.usage = bGraphicBuffer ? PoolConfig::USAGE_HW_TEXTURE
                                    : PoolConfig::USAGE_HW_AND_SW;
      if (colorSpace != mcam::Dataspace::UNKNOWN)
        config.color = colorSpace;
      if (mUsePoolCB) {
        config.allocateCB = allocateCB;
        config.releaseCB = releaseCB;
      }

      if (bGraphicBuffer) {
        pImagePool = GraphicBufferPool::create(
            "CapturePipe", "GraphicBufferPool", config);
      } else {
        config.singleBuffer = bUseSingleBuffer;
        pImagePool = ImageBufferPool::create(
            "CapturePipe", "ImageBufferPool", config);
      }

      if (pImagePool == nullptr) {
        MY_LOGE("create buffer pool failed!");
        return MFALSE;
      }

      pImagePool->setAutoAllocate(18);
#if MTKCAM_LOW_MEM
      pImagePool->setAutoFree(0);
#else
      pImagePool->setAutoFree(6);
#endif
      mvImagePools.insert(std::make_pair(poolKey, pImagePool));
    }

    pImagePool = mvImagePools[poolKey];
    if (colorSpace != mcam::Dataspace::UNKNOWN)
      pImagePool->setColorSpace(colorSpace);
  }

  std::shared_ptr<IIBuffer> pBuf = pImagePool->requestIIBuffer();

  if (pBuf != NULL) {
    auto pImgBuf = pBuf->getBufPtr();
    if (pImgBuf != NULL) {
      if (align.w != 0 || align.h != 0) {
        pImgBuf->setExtParam(size);
      }
      // invalidate working buffer before using it
      pImgBuf->syncCache(mcam::eCACHECTRL_INVALID);
      if (colorSpace != mcam::Dataspace::UNKNOWN)
        pImgBuf->getImageBufferHeap()->setColorSpace(colorSpace);
    } else {
      MY_LOGE("get ImageBuffer fail!");
    }
  }

  MY_LOGD_IF(mLogLevel,
             "Buffer Pool: Size(%dx%d) Format(%d) Align(%dx%d) Peak(%d) "
             "Available(%d) bGraphicBuffer(%d) ColorSpace(%s)",
             size.w, size.h, format, align.w, align.h,
             pImagePool->peakPoolSize(), pImagePool->peakAvailableSize(),
             bGraphicBuffer,
             mcam::queryDataspaceName(pImagePool->getColorSpace()).c_str());

  return pBuf;
}

void CaptureBufferPool::allocateCB(const mcam::IImageBuffer* img,
                                   const PoolConfig::CBParam& cbParam) {
  {
    (void) cbParam;
    P2_CAM_TRACE_CALL(TRACE_DEFAULT);
    NSImgStream::IImgStream::registerImgBuf(img);
  }
  MY_LOGD("allocation callback: img=%p", img);
}

void CaptureBufferPool::releaseCB(const mcam::IImageBuffer* img,
                                  const PoolConfig::CBParam& cbParam) {
  {
    (void) cbParam;
    P2_CAM_TRACE_CALL(TRACE_DEFAULT);
    NSImgStream::IImgStream::unRegisterImgBuf(img);
  }
  MY_LOGD("release callback: img=%p", img);
}

}  // namespace NSCapture
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
