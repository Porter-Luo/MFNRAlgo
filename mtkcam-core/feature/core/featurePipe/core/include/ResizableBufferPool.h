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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_RESIZABLEBUFFERPOOL_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_RESIZABLEBUFFERPOOL_H_

#include <memory>
#include <vector>
#include <string>
#include <list>

#include "MtkHeader.h"
#include "BufferPool.h"
#include "PoolConfig.h"
#include "IIBuffer.h"
#include "BufferPoolUtil.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

class ResizableBufferPool;

class ResizableBufferHandle : public BufferHandle<ResizableBufferHandle> {
 public:
  ResizableBufferHandle(
      const std::shared_ptr<BufferPool<ResizableBufferHandle> >& pool,
      const std::string& name, const PixelAlign& pixelAlign,
      const MUINT32& bufferSize);
  virtual ~ResizableBufferHandle();

 public:
  struct ImageBufferInfo {
    std::shared_ptr<mcam::IImageBuffer> mImageBuffer = nullptr;
    MSize mRemakeSize;
  };

  std::shared_ptr<mcam::IImageBuffer> mImageBuffer;
  std::vector<ImageBufferInfo> mvImageBufferInfos;
  std::shared_ptr<mcam::IImageBufferHeap> mImageBufferHeap;
  MUINT32 mBufferSize;
  std::string mName;
  PixelAlign mPixelAlign;

 private:
  friend class ResizableBufferPool;
  enum Type { ALLOCATE, REGISTER };
  Type mType;
  MINT mUsage;

  // Used only when using Fat ResizableBuffer
  std::shared_ptr<FatHeap> mFatHeap;
};
typedef sb<ResizableBufferHandle> SmartResizableBuffer;

class ResizableBufferPool : public BufferPool<ResizableBufferHandle> {
 protected:
  struct ProtectT {};

 public:
  using Config = PoolConfig;
  static constexpr MUINT32 USAGE_HW = Config::USAGE_HW;
  static constexpr MUINT32 USAGE_SW = Config::USAGE_SW;
  static constexpr MUINT32 USAGE_HW_AND_SW = Config::USAGE_HW_AND_SW;
  static constexpr MBOOL SEPARATE_BUFFER = Config::SEPARATE_BUFFER;

 public:
  static std::shared_ptr<ResizableBufferPool> create(
      const char* clientName,
      const char* name,
      MUINT32 width,
      MUINT32 height,
      EImageFormat format,
      MUINT32 usage,
      mcam::Dataspace color = mcam::Dataspace::UNKNOWN,
      MBOOL singleBuffer = MTRUE);
  static std::shared_ptr<ResizableBufferPool> create(
      const char* clientName,
      const char* name,
      const MSize& size,
      EImageFormat format,
      MUINT32 usage,
      mcam::Dataspace color = mcam::Dataspace::UNKNOWN,
      MBOOL singleBuffer = MTRUE,
      const std::vector<MUINT32>& strideHint = std::vector<MUINT32>());
  static std::shared_ptr<ResizableBufferPool> create(
      const char* clientName,
      const char* name,
      const Config& config);
  static MVOID destroy(std::shared_ptr<ResizableBufferPool>& pool);
  ResizableBufferPool(const ProtectT& protectT,
                  const char* clientName,
                  const char* name);
  virtual ~ResizableBufferPool();

  virtual MUINT32 preAllocate(MUINT32 count);
  virtual P2F::ImageInfo getImageInfo() const;
  virtual EImageFormat getImageFormat() const;
  virtual MSize getImageSize() const;
  virtual std::shared_ptr<IIBuffer> requestIIBuffer();
  virtual size_t getHeapCount() const;
  MBOOL add(const std::shared_ptr<mcam::IImageBuffer>& image);

 protected:
  MBOOL init(const Config& config);
  MVOID uninit();
  virtual std::shared_ptr<ResizableBufferHandle> doAllocate();
  virtual MBOOL doRelease(ResizableBufferHandle* handle);

 private:
  MBOOL initConfig(const Config& config);
  MBOOL initAllocatorParam();
  std::shared_ptr<mcam::IImageBuffer> createImageBuffer(
      const std::shared_ptr<mcam::IImageBufferHeap>& heap);

 private:
  std::mutex mMutex;
  MBOOL mReady;

 private:
  MBOOL mNeedFat = MFALSE;
  MUINT32 mWidth;
  MUINT32 mHeight;
  P2F::ImageInfo mImageInfo;
  EImageFormat mFormat;
  MUINT32 mUsage;
  MUINT32 mPlane;
  size_t mStride[3] = {0};
  size_t mBoundary[3];
  MBOOL mUseSingleBuffer;
  PixelAlign mPixelAlign = PixelAlign::NONE;
  ByteAlign mStrideByteAlign = ByteAlign::NONE;
  MUINT32 mBufferSize;
  mcam::IImageBufferAllocator::ImgParam mAllocatorParam;
  PoolConfig::FuncCB_T mAllocateCB;
  PoolConfig::FuncCB_T mReleaseCB;

  // Used only when using Fat ResizableBuffer
  MUINT32 mFatHeapNeeded;
  std::shared_ptr<FatHeap> mFatHeap;
};

};      // namespace NSFeaturePipe
};      // namespace NSCamFeature
};      // namespace NSCam
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_RESIZABLEBUFFERPOOL_H_
