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

#define LOG_TAG "mtkcam-fbm_producer_run"

#include "pipeline/pipeline/fbm/BufferProducerRuntime.h"

#include <chrono>
#include <memory>
#include <sstream>
#include <string>
#include <algorithm>

#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"

#include "MyUtils.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam::v3::pipeline {

static constexpr char BUFFER_PRODUCER_RUNTIME_PROPERTY_DEBUG[] =
      "vendor.debug.camera.log.pipeline.fbm.producer.runtime";

using std::literals::chrono_literals::operator""ms;

BufferProducerRuntime::BufferProducerRuntime(
      std::string poolName,
      uint32_t maxBufferCount,
      std::shared_ptr<IImageStreamInfo> pStreamInfo,
      AllocFuncT&& allocateFunc)
    : mLogLevel(NSCam::Utils::Properties::property_get_int32(
          BUFFER_PRODUCER_RUNTIME_PROPERTY_DEBUG, 0))
    , mPoolName(poolName)
    , mMaxBufferCount(maxBufferCount)
    , mpStreamInfo(pStreamInfo)
    , mAllocateFunc(allocateFunc) {
  MY_LOGF_IF(mpStreamInfo == nullptr,
      "[%s] mpStreamInfo == nullptr", toString().c_str());
  MY_LOGD("[%s] ctor : mLogLevel = %d, mMaxBufferCount = %u, "
      "mpStreamInfo(may be updated per-frame) = %s",
      toString().c_str(), mLogLevel, mMaxBufferCount,
      mpStreamInfo->toString().c_str());
}

BufferProducerRuntime::~BufferProducerRuntime() {
  {
    std::lock_guard<std::mutex> _l(mInUseLock);
    if (!mInUseStreamBuffers.empty()) {
      MY_LOGW("[%s] dtor : StreamBuffers are still inflight!!",
          toString().c_str());
      dumpInLock();
    }
    mInUseStreamBuffers.clear();
  }
  MY_LOGD("[%s] dtor", toString().c_str());
}

auto BufferProducerRuntime::toString() const -> std::string {
  std::ostringstream oss;
  oss << "Producer(" << this << " " << std::showbase << std::hex
      << mpStreamInfo->getStreamId() << " " << mpStreamInfo->getStreamName()
      << ")"
      << " RunTimePool(" << mPoolName << ")";
  return oss.str();
}

auto BufferProducerRuntime::dump() const -> void {
  std::lock_guard<std::mutex> _l(mInUseLock);
  dumpInLock();
}

auto BufferProducerRuntime::dumpInLock() const -> void {
  std::ostringstream oss;
  for (auto const& streamBuffer : mInUseStreamBuffers) {
    oss << streamBuffer.get() << ", ";
  }
  MY_LOGI("[%s] mInUseStreamBuffers(%zu): %s",
      toString().c_str(), mInUseStreamBuffers.size(), oss.str().c_str());
}

auto BufferProducerRuntime::acquireBuffer(
      char const* szCallerName,
      StreamBufferT& rpBuffer,
      const std::shared_ptr<IImageStreamInfo>& streamInfo,
      const AllocFuncT& allocateFunc,
      int64_t nsTimeout) -> int {
  if (streamInfo == nullptr) {
    MY_LOGE("%s: get StreamInfo failed!", szCallerName);
    return -EINVAL;
  }

  mpStreamInfo = streamInfo;
  mAllocateFunc = allocateFunc;
  return BufferProducerRuntime::acquireFromPool(
      szCallerName, rpBuffer, nsTimeout);
}

/******************************************************************************
 *  IStreamBufferPool
 ******************************************************************************/
auto BufferProducerRuntime::acquireFromPool(
      char const* szCallerName,
      StreamBufferT& rpStreamBuffer,
      int64_t nsTimeout) -> int {
  auto getInUseBufferCount = [this]() -> uint32_t {
    std::lock_guard<std::mutex> _l(mInUseLock);
    return static_cast<uint32_t>(mInUseStreamBuffers.size());
  };

  auto curBufferCount = getInUseBufferCount();
  uint32_t retryCount = 1;
  const auto startTime = std::chrono::system_clock::now();
  MY_LOGD("[%s] %s runtime allocate StreamBuffer, current count = %u",
      toString().c_str(), szCallerName, curBufferCount);
  if (mLogLevel >= 1) dump();

  /// In order to keep the total amount of StreamBuffer from a specific stream
  /// below the maximum StreamBuffer amount asked by StreamInfo,
  /// this method will wait until an inflight StreamBuffer returns back.
  while (curBufferCount >= mMaxBufferCount) {
    if (std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now() - startTime) >
        std::chrono::nanoseconds(nsTimeout)) {  // timeout
      MY_LOGW("%s: cannot acquire from pool after timeout(%" PRId64 " ns).",
              toString().c_str(), nsTimeout);
      dump();
      return -EBUSY;
    }

    if (std::unique_lock<std::mutex> _l(mInUseLock);
        mInUseCond.wait_for(_l, 10ms) == std::cv_status::timeout) {
      MY_LOGD_IF(mLogLevel >= 2, "[%s] %s retry(#%u) every 10ms",
          toString().c_str(), szCallerName, retryCount);
      retryCount++;
    }
    curBufferCount = getInUseBufferCount();
  }

  MY_LOGD_IF(retryCount > 1,
      "[%s] %s runtime allocate StreamBuffer start after retry(#%u)",
      toString().c_str(), szCallerName, retryCount);
  BufferHeapT pHeap = mAllocateFunc();
  if (pHeap == nullptr) {
    MY_LOGE("[%s] %s allocate ImageBufferHeap failed",
        toString().c_str(), szCallerName);
    return -ENOMEM;
  }

  rpStreamBuffer =
      NSCam::v3::Utils::makeHalImageStreamBuffer(
          NSCam::v3::Utils::MakeHalImageStreamBuffer{
              .pStreamInfo = mpStreamInfo,
              .pImageBufferHeap = pHeap,
              .pStreamBufferPool = shared_from_this()});
  if (rpStreamBuffer == nullptr) {
    MY_LOGE("[%s] %s create StreamBuffer failed",
        toString().c_str(), szCallerName);
      return -ENOMEM;
  }

  MY_LOGD_IF(mLogLevel >= 1,
      "[%s] %s add StreamBuffer: %p",
      toString().c_str(), szCallerName, rpStreamBuffer.get());
  {
    std::lock_guard<std::mutex> _l(mInUseLock);
    mInUseStreamBuffers.push_back(rpStreamBuffer);
  }

  return 0;
}

auto BufferProducerRuntime::releaseToPool(
      char const* szCallerName,
      StreamBufferT pStreamBuffer) -> int {
  {
    std::lock_guard<std::mutex> _l(mInUseLock);
    if (mInUseStreamBuffers.empty()) {
      MY_LOGW("[%s] %s mInUseStreamBuffers is already empty",
          toString().c_str(), szCallerName);
      return 0;
    }

    MY_LOGD_IF(mLogLevel >= 1,
        "[%s] %s erase StreamBuffer: %p",
        toString().c_str(), szCallerName, pStreamBuffer.get());
    /// runtime buffers are likely to come back in FIFO
    if (pStreamBuffer == mInUseStreamBuffers.front()) {
      mInUseStreamBuffers.pop_front();
    } else {
      auto it = std::find(
            mInUseStreamBuffers.begin() + 1,
            mInUseStreamBuffers.end(), pStreamBuffer);
      if (it != mInUseStreamBuffers.end()) {
        mInUseStreamBuffers.erase(it);
      } else {
        MY_LOGW("[%s] %s cannot find StreamBuffer(%p) in mInUseStreamBuffers",
          toString().c_str(), szCallerName, pStreamBuffer.get());
        dumpInLock();
      }
    }
  }

  mInUseCond.notify_one();
  /// release StreamBuffer outside the lock
  pStreamBuffer = nullptr;

  return 0;
}

};  // namespace NSCam::v3::pipeline

