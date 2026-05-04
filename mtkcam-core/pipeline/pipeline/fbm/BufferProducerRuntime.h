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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef PIPELINE_PIPELINE_FBM_BUFFERPRODUCERRUNTIME_H_
#define PIPELINE_PIPELINE_FBM_BUFFERPRODUCERRUNTIME_H_

#include <memory>
#include <string>
#include <deque>

#include "mtkcam-interfaces/pipeline/stream/IStreamBuffer.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamBufferPool.h"
#include "mtkcam-interfaces/utils/debug/IPrinter.h"


namespace NSCam::v3::pipeline {

/******************************************************************************
 *
 ******************************************************************************/
class BufferProducerRuntime
    : public IStreamBufferPool<IImageStreamBuffer>
    , public std::enable_shared_from_this<BufferProducerRuntime> {
 public:
  using AllocFuncT = std::function<std::shared_ptr<mcam::IImageBufferHeap>()>;
  using StreamBufferT = std::shared_ptr<IImageStreamBuffer>;
  using BufferHeapT = std::shared_ptr<mcam::IImageBufferHeap>;

  BufferProducerRuntime(
        std::string poolName,
        uint32_t maxBufferCount,
        std::shared_ptr<IImageStreamInfo> pStreamInfo,
        AllocFuncT&& allocateFunc);

  ~BufferProducerRuntime();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementation.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  auto dump() const -> void;
  auto dumpInLock() const -> void;
  auto toString() const -> std::string;

 public:
  /// The buffer layout of runtime buffers may differ from each time,
  /// set StreamInfo per-frame to meet the requirement.
  auto acquireBuffer(
        char const* szCallerName,
        StreamBufferT& rpBuffer,
        const std::shared_ptr<IImageStreamInfo>& streamInfo,
        const AllocFuncT& allocateFunc,
        int64_t nsTimeout = 1000000000  /* 1s */) -> int;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  const int32_t mLogLevel;
  const std::string mPoolName;
  const uint32_t mMaxBufferCount = 0;
  std::shared_ptr<IImageStreamInfo> mpStreamInfo;

  mutable std::mutex mInUseLock;
  std::condition_variable mInUseCond;
  std::deque<StreamBufferT> mInUseStreamBuffers;

  AllocFuncT mAllocateFunc;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IStreamBufferPool Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  auto poolName() const -> char const* override {
    return mPoolName.c_str();
  }

  auto dumpPool() const -> void override { dump(); }

  auto initPool(  // [No need] use initProducer()
        char const* szCallerName  __unused,
        size_t maxNumberOfBuffers  __unused,
        size_t minNumberOfInitialCommittedBuffers __unused) -> int override {
    return -EPERM;
  }

  auto uninitPool(  // [No need] use ~BufferProducerRuntime()
        char const* szCallerName __unused) -> void override {}

  auto commitPool(  // [No need] use allocateBufferFromPoolLocked()
        char const* szCallerName __unused) -> int override { return -EPERM; }

  auto acquireFromPool(
        char const* szCallerName,
        StreamBufferT& rpBuffer,
        int64_t nsTimeout = 1000000000  /* 1s */) -> int override;

  auto releaseToPool(
        char const* szCallerName,
        StreamBufferT pBuffer) -> int override;
};

}       // namespace NSCam::v3::pipeline
#endif  // PIPELINE_PIPELINE_FBM_BUFFERPRODUCERRUNTIME_H_
