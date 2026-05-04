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

#include "../include/BufferPoolUtil.h"

#include <memory>

#include "../include/MtkHeader.h"
#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_BUFFER_POOL_UTIL
#define PIPE_CLASS_TAG "BufferPoolUtil"
#include "../include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

FatHeap::FatHeap(const char* clientName,
                 const char* name,
                 MUINT32 size,
                 MUINT32 count,
                 MINT usage,
                 const PoolConfig::FuncCB_T& allocateCB,
                 const PoolConfig::FuncCB_T& releaseCB,
                 EImageFormat fmt,
                 mcam::Dataspace color
                 )
    : mClientName(clientName ? clientName : "unknown"),
      mName(name ? name : "unknown"),
      mUsage(usage),
      mAllocateCB(allocateCB),
      mReleaseCB(releaseCB),
      mChunkSize(size),
      mChunkCount(count),
      mChunkUsed(0),
      mFormat(fmt) {
  TRACE_FUNC_ENTER();
  if (size <= 0 || count <= 0) {
    MY_LOGE("%s: Invalid param: size=%d count=%d", mName.c_str(), size, count);
    return;
  }

  bool enableLog = false;
  mcam::IImageBufferAllocator::ImgParam param(
      eImgFmt_BLOB, MSize(mChunkSize * mChunkCount, 1), mUsage);
  param.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;
  mColorspace = color;
  param.nocache = (mFormat == eImgFmt_ISP_TUNING);
  param.colorspace = mColorspace;
  mHeap = mcam::IImageBufferHeapFactory::create(mClientName.c_str(),
                                          mName.c_str(),
                                          param, enableLog);
  if (mHeap == NULL) {
    MY_LOGE("%s: IIonImageBufferHeap create failed", mName.c_str());
    return;
  }

  mBuffer = mHeap->createImageBuffer();
  if (mBuffer == NULL) {
    MY_LOGE("%s: createImageBuffer failed", mName.c_str());
    return;
  }

  if (!mBuffer->lockBuf(mName.c_str(), usage)) {
    MY_LOGE("%s: mBuffer->lockBuf failed", mName.c_str());
    mBuffer = NULL;
    mHeap = NULL;
  }

  if (mBuffer && mAllocateCB) {
    PoolConfig::CBParam cbParam;
    cbParam.mTotalHeapSize = mChunkSize * mChunkCount;
    mAllocateCB(mBuffer.get(), cbParam);
  }
  TRACE_FUNC_EXIT();
}

FatHeap::~FatHeap() {
  TRACE_FUNC_ENTER();
  if (mBuffer != NULL) {
    if (mReleaseCB) {
      mReleaseCB(mBuffer.get(), PoolConfig::CBParam());
    }
    mBuffer->unlockBuf(mName.c_str());
    mBuffer = NULL;
  }
  TRACE_FUNC_EXIT();
}

MBOOL FatHeap::isValid() const {
  TRACE_FUNC_ENTER();
  MBOOL ret = (mBuffer != NULL) && mChunkCount && (mChunkUsed < mChunkCount);
  TRACE_FUNC_EXIT();
  return ret;
}

MUINT32 FatHeap::getCount() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mChunkCount;
}

std::shared_ptr<mcam::IImageBufferHeap> FatHeap::createDummyHeap() {
  TRACE_FUNC_ENTER();
  std::shared_ptr<mcam::IImageBufferHeap> heap;
  if (this->isValid()) {
    MUINT32 offset = mChunkUsed * mChunkSize;
    mcam::IImageBufferAllocator::ImgParam param(eImgFmt_BLOB,
                                          MSize(mChunkSize, 1),
                                          mUsage);
    param.dmaAddrEarlyMap = mcam::eImgsysEarlyMap;
    param.colorspace = mColorspace;
    param.nocache = (mFormat == eImgFmt_ISP_TUNING);
    heap = mcam::IImageBufferHeapFactory::createDummyFromBlobHeap(
        mClientName.c_str(), mName.c_str(), mHeap, offset, param);
    if (heap == NULL) {
      MY_LOGE("%s: dummy heap create failed", mName.c_str());
    } else {
      ++mChunkUsed;
    }
  }
  TRACE_FUNC_EXIT();
  return heap;
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
