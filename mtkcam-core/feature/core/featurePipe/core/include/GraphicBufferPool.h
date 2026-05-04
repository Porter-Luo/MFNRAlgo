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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_GRAPHICBUFFERPOOL_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_GRAPHICBUFFERPOOL_H_

#include <memory>
#include <vector>

#include "mtkcam-interfaces/def/ImageFormat.h"

#include "MtkHeader.h"
// #include <mtkcam-interfaces/common.h>
// #include <mtkcam-interfaces/utils/imagebuf/IGrallocImageBufferHeap.h>
// #include <mtkcam-interfaces/utils/common.h>
#include "BufferPool.h"
#include "PoolConfig.h"
#include "IIBuffer.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class GraphicBufferPool;

class GraphicBufferHandle : public BufferHandle<GraphicBufferHandle> {
 public:
  GraphicBufferHandle(
      const std::shared_ptr<BufferPool<GraphicBufferHandle> >& pool);
  virtual ~GraphicBufferHandle();
#if 0
  MBOOL resize(MUINT32 width, MUINT32 height);
  MBOOL lock();
  MBOOL unlock();
#endif

 public:
  std::shared_ptr<mcam::IImageBuffer> mImageBuffer;

 private:
  enum Type { ALLOCATE, REGISTER };
  friend class GraphicBufferPool;
  Type mType;
};
typedef sb<GraphicBufferHandle> SmartGraphicBuffer;

class GraphicBufferPool : public BufferPool<GraphicBufferHandle> {
 protected:
  struct ProtectT {};

 public:
  using Config = PoolConfig;
  static constexpr MUINT32 USAGE_HW_TEXTURE = PoolConfig::USAGE_HW_TEXTURE;
  static constexpr MUINT32 USAGE_HW_RENDER = PoolConfig::USAGE_HW_RENDER;

 public:
  class BufferInfo {
   public:
    std::shared_ptr<mcam::IImageBuffer> mImage;
    MUINT32 mSize = 0;

    BufferInfo() {}

    BufferInfo(std::shared_ptr<mcam::IImageBuffer> image, MUINT32 size)
        : mImage(image), mSize(size) {}
  };

 public:
  static std::shared_ptr<GraphicBufferPool> create(
      const char* clientName,
      const char* name,
      const MSize& size,
      EImageFormat format,
      MUINT32 usage,
      mcam::Dataspace color = mcam::Dataspace::UNKNOWN,
      const std::vector<MUINT32>& strideHint = std::vector<MUINT32>());
  static std::shared_ptr<GraphicBufferPool> create(
      const char* clientName,
      const char* name,
      MUINT32 width,
      MUINT32 height,
      EImageFormat format,
      MUINT32 usage,
      mcam::Dataspace color = mcam::Dataspace::UNKNOWN,
      const std::vector<MUINT32>& strideHint = std::vector<MUINT32>());
  static std::shared_ptr<GraphicBufferPool> create(
      const char* clientName,
      const char* name,
      const Config& config);
  static MVOID destroy(std::shared_ptr<GraphicBufferPool>& pool);
  GraphicBufferPool(const ProtectT& protectT,
                    const char* clientName,
                    const char* name);
  virtual ~GraphicBufferPool();

  virtual P2F::ImageInfo getImageInfo() const;
  virtual EImageFormat getImageFormat() const;
  virtual MSize getImageSize() const;
  virtual std::shared_ptr<IIBuffer> requestIIBuffer();

 protected:
  MBOOL init(const Config& config);
  MVOID uninit();
  virtual std::shared_ptr<GraphicBufferHandle> doAllocate();
  virtual MBOOL doRelease(GraphicBufferHandle* handle);

 private:
  MBOOL initConfig(const Config& config);

 private:
  static const char* toStr(EImageFormat format);

 private:
  std::mutex mMutex;
  MBOOL mReady;

 private:
  MUINT32 mWidth;
  MUINT32 mHeight;
  P2F::ImageInfo mImageInfo;
  EImageFormat mImageFormat;
  MUINT32 mImageUsage;
  MUINT32 mGraphicUsage;
  MUINT32 mPlane;
  size_t mStride[3] = {0};
  size_t mBoundary[3];
  mcam::IImageBufferAllocator::ImgParam mAllocatorParam;
  PoolConfig::FuncCB_T mAllocateCB;
  PoolConfig::FuncCB_T mReleaseCB;
};

};      // namespace NSFeaturePipe
};      // namespace NSCamFeature
};      // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_GRAPHICBUFFERPOOL_H_
