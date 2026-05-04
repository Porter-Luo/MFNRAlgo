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

#define LOG_TAG "mtkcam-fbm_producer"

#include "pipeline/pipeline/fbm/BufferProducer.h"
//
#include <chrono>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
//
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"
//
#include "MyUtils.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);

using std::literals::chrono_literals::operator""ms;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGD1(...) MY_LOGD_IF((mLogLevel >= 1), __VA_ARGS__)
#define MY_LOGD2(...) MY_LOGD_IF((mLogLevel >= 2), __VA_ARGS__)
#define MY_LOGD3(...) MY_LOGD_IF((mLogLevel >= 3), __VA_ARGS__)
//
#if 0
#define FUNC_START MY_LOGD("%p:+", this)
#define FUNC_END MY_LOGD("%p:-", this)
#else
#define FUNC_START
#define FUNC_END
#endif
//
#define CHECK_POOL(pPool)                              \
  do {                                                 \
    if (pPool == nullptr) {                            \
      MY_LOGE("%s: Pool is null", toString().c_str()); \
      FUNC_END;                                        \
      return -EINVAL;                                  \
    }                                                  \
  } while (0)


namespace NSCam::v3::pipeline {


/******************************************************************************
 *
 ******************************************************************************/
BufferProducer::
BufferProducer(
  std::string poolName,
  std::shared_ptr<IImageStreamInfo> pStreamInfo,
  CallbackFuncT const& callbackFunc,
  std::shared_ptr<BufferProducer> const& pSharedPoolProducer)
  : mLogLevel(NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.pipeline.fbm.producer", 0))
  , mPoolName(poolName)
  , mpStreamInfo(pStreamInfo)
  , mpBufferPool(pSharedPoolProducer.get()
                     ? pSharedPoolProducer->mpBufferPool
                     : nullptr)
  , mCallbackFunc(callbackFunc) {}

/******************************************************************************
 *
 ******************************************************************************/
BufferProducer::
~BufferProducer() {
  FUNC_START;
  clear();
  FUNC_END;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
toString() const -> std::string {
  std::ostringstream oss;
  oss << "Producer(" << this << " " << std::showbase << std::hex
      << mpStreamInfo->getStreamId() << " " << mpStreamInfo->getStreamName()
      << ")"
      << " Pool(" << mPoolName << ")";
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
allocatePoolBuffersLocked(AllocFuncT& allocateFunc)
  -> int {
  CAM_TRACE_CALL();

  FUNC_START;
  //
  if (mpBufferPool == nullptr) {
    if (allocateFunc == nullptr) {
      MY_LOGE("%s: cannot get allocator", toString().c_str());
      return -EINVAL;
    }
    //
    auto pPool = std::make_shared<BufferHeapPool>(mPoolName, allocateFunc);
    CHECK_POOL(pPool);
    mpBufferPool = std::move(pPool);
  }
  //
  int err = mpBufferPool->allocateBuffers(mpStreamInfo->getStreamName(),
                                          mMaxNumberOfBuffers,
                                          mMinNumberOfInitialCommittedBuffers);
  if (err != 0) {
    MY_LOGE("Producer(%p) cannot allocate buffer from pool(%p)", this,
            mpBufferPool.get());
    return err;
  }
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
initProducer(
  size_t maxNumberOfBuffers,
  size_t minNumberOfInitialCommittedBuffers,
  AllocFuncT&& allocateFunc)
  -> int {
  CAM_TRACE_NAME((std::string("initProducer-") + mPoolName).c_str());

  FUNC_START;

  {
    std::lock_guard<std::mutex> _l(mMapLock);
    mMaxNumberOfBuffers = maxNumberOfBuffers;
  }
  setMinInitBufferCount(minNumberOfInitialCommittedBuffers);
  //
  {
    std::lock_guard<std::mutex> _l(mLock);
    if (mbInited) {
      MY_LOGD("%s: already inited", toString().c_str());
    } else {
      int err = allocatePoolBuffersLocked(allocateFunc);
      if (err != 0) {
        FUNC_END;
        return err;
      }
      mbInited = true;
    }
  }
  //
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
setMaxBufferCount(int32_t& maxNumberOfBuffers) -> int {
  FUNC_START;
  int ret = 0;
  {
    std::lock_guard<std::mutex> _l(mMapLock);
    if (mpBufferPool.get()) {
      ret = mpBufferPool->updateMaxBuffer(maxNumberOfBuffers);
    }
    mMaxNumberOfBuffers = (size_t)maxNumberOfBuffers;
  }
  FUNC_END;
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
getMaxBuffer(int32_t& maxNumberOfBuffers) const -> int {
  FUNC_START;
  int ret = 0;
  {
    std::lock_guard<std::mutex> _l(mLock);
    if (mpBufferPool.get())
      ret = mpBufferPool->getMaxBuffer(maxNumberOfBuffers);
  }
  FUNC_END;
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
getAllocatedBuffer(int32_t& rAllocatedBufferNumber) const -> int {
  FUNC_START;
  int ret = 0;
  {
    std::lock_guard<std::mutex> _l(mLock);
    if (mpBufferPool.get())
      ret = mpBufferPool->getAllocatedBuffer(rAllocatedBufferNumber);
  }
  FUNC_END;
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
setMinInitBufferCount(size_t count) -> void {
  {
    std::lock_guard<std::mutex> _l(mMapLock);
    mMinNumberOfInitialCommittedBuffers = count;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
setBufferHeapPool(std::shared_ptr<BufferHeapPool> const& pPool)
  -> int {
  FUNC_START;
  bool stillInUse = [this]() {
    std::lock_guard<std::mutex> _l(mMapLock);
    return mInUseStreamBuffers.size() || mInUseHeaps.size();
  }();
  if (stillInUse) {
    MY_LOGE("%s: previous pool still in-use)", toString().c_str());
    dump();
    FUNC_END;
    return -EINVAL;
  }
  //
  std::lock_guard<std::mutex> _l(mLock);
  mpBufferPool = pPool;
  mbInited = false;
  //
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
clear() -> void {
  FUNC_START;
  {
    std::lock_guard<std::mutex> _l(mMapLock);
    while (mInUseHeaps.size()) {
      auto nh = mInUseHeaps.extract(mInUseHeaps.begin());
      if (nh.mapped().size()) {  // vpSb
        std::lock_guard<std::mutex> _l(mLock);
        mpBufferPool->releaseToPool(mpStreamInfo->getStreamName(),
                                    std::move(nh.key()));  // pHeap
      }
    }
    mInUseStreamBuffers.clear();
  }
  FUNC_END;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
isPoolInited() const -> bool {
  return mbInited;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
dump() -> void {
  FUNC_START;
  {
    std::lock_guard<std::mutex> _l(mMapLock);
    std::ostringstream oss;
    for (auto const& [pHeap, vpSb] : mInUseHeaps) {
      oss << "(" << pHeap.get() << "){";
      for (auto const& pSb : vpSb) {
        oss << pSb.get() << ".";
      }
      oss << "}#" << vpSb.size() << "; ";
    }
    MY_LOGI("%s InUse(Heap#%zu){Sb#%zu}: %s", toString().c_str(),
            mInUseHeaps.size(), mInUseStreamBuffers.size(), oss.str().c_str());
  }
  //
  {
    std::lock_guard<std::mutex> _l(mLock);
    if (mpBufferPool) mpBufferPool->dumpPool();
  }
  FUNC_END;
}

/******************************************************************************
 *  IStreamBufferPool
 ******************************************************************************/
auto
BufferProducer::
acquireFromPool(
  char const* szCallerName __unused,
  SbT& rpStreamBuffer,
  int64_t nsTimeout)
  -> int {
  FUNC_START;
  auto pPool = [this]() {
    std::lock_guard<std::mutex> _l(mLock);
    return mpBufferPool;
  }();
  CHECK_POOL(pPool);
  HeapT pHeap;
  {
    auto startTime = std::chrono::system_clock::now();
    int retryCnt = 1;
    while (pPool->isPoolWaitForRelease() ||
        (0 != pPool->acquireFromPool(mpStreamInfo->getStreamName(), pHeap))) {
      if (std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::system_clock::now() - startTime) >
          std::chrono::nanoseconds(nsTimeout)) {  // timeout
        MY_LOGW("%s: cannot acquire from pool after timeout(%" PRId64 " ns).",
                toString().c_str(), nsTimeout);
        FUNC_END;
        return -EBUSY;
      }
      //
      int32_t needReleaseBufferNumber = 0;
      if (pPool->isPoolNeedRelease(needReleaseBufferNumber)) {
        MY_LOGD_IF(needReleaseBufferNumber > 0,
                   "release more than one buffer to available: "
                   "needReleaseBufferNumber(%d)",
                   needReleaseBufferNumber);
        bool dumpLog =
            (mLogLevel > 0) || ((retryCnt > 30) && (retryCnt % 10 == 0));
        needReleaseBufferNumber += 1;
        mCallbackFunc(
            mpStreamInfo->getStreamId(), needReleaseBufferNumber, dumpLog);
        if (0 == pPool->acquireFromPool(mpStreamInfo->getStreamName(), pHeap)) {
          MY_LOGD1("%s: acquire buffer after notify", toString().c_str());
          break;
        }
      }
      //
      if (std::unique_lock<std::mutex> _l(mLock);
          mCond.wait_for(_l, 10ms) == std::cv_status::timeout) {
        MY_LOGD1("%s: retry(#%d) every 10ms", toString().c_str(), retryCnt);
        retryCnt++;
      }
    }
  }
  //
  rpStreamBuffer = NSCam::v3::Utils::makeHalImageStreamBuffer(
      NSCam::v3::Utils::MakeHalImageStreamBuffer{
          .pStreamInfo = mpStreamInfo,
          .pImageBufferHeap = pHeap,
          .pStreamBufferPool = shared_from_this()});
  if (rpStreamBuffer == nullptr) {
    MY_LOGE("cannot new HalImageStreamBuffer. Something wrong...");
    FUNC_END;
    return -ENOMEM;
  }
  {
    std::lock_guard<std::mutex> _l(mMapLock);
    MY_LOGF_IF(!mInUseStreamBuffers.emplace(rpStreamBuffer, pHeap).second,
               "SB(%p) already exist, leak happend... Heap(%p)",
               rpStreamBuffer.get(), pHeap.get());
    mInUseHeaps[pHeap].emplace(rpStreamBuffer);
    MY_LOGD2("acquire - buffer:%p pHeap:%p (ref_cnt:%zu)",
             rpStreamBuffer.get(), pHeap.get(), mInUseHeaps[pHeap].size());
  }
  if (mLogLevel >= 3) {
    MY_LOGI("dump current in-use heaps and stream buffers");
    dump();
  }
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
releaseToPool(
  char const* szCallerName __unused,
  SbT pStreamBuffer)
  -> int {
  FUNC_START;
  size_t ref_cnt = 0;
  HeapT pHeap;
  {
    std::lock_guard<std::mutex> _l(mMapLock);
    auto it = mInUseStreamBuffers.find(pStreamBuffer);
    MY_LOGF_IF(it == mInUseStreamBuffers.end(), "%s: SB(%p) not found!",
               toString().c_str(), pStreamBuffer.get());
    pHeap = std::move(it->second);
    mInUseStreamBuffers.erase(it);
    //
    auto jt = mInUseHeaps.find(pHeap);
    MY_LOGF_IF(jt == mInUseHeaps.end(), "%s: Heap(%p) not found!",
               toString().c_str(), pHeap.get());
    auto& vpSb = jt->second;
    vpSb.erase(pStreamBuffer);
    ref_cnt = vpSb.size();
    if (ref_cnt == 0) mInUseHeaps.erase(jt);
  }
  uint32_t bufStatus = pStreamBuffer->getStatus();
  MY_LOGD_IF((bufStatus & STREAM_BUFFER_STATUS::ERROR) || (mLogLevel >= 2),
             "release - SB:%p status:%#x Heap:%p (ref_cnt:%zu)",
             pStreamBuffer.get(), bufStatus, pHeap.get(), ref_cnt);
  if (mLogLevel >= 3) {
    MY_LOGI("dump current in-use heaps and stream buffers");
    dump();
  }
  //
  if (ref_cnt == 0) {
    std::lock_guard<std::mutex> _l(mLock);
    CHECK_POOL(mpBufferPool);
    mpBufferPool->releaseToPool(mpStreamInfo->getStreamName(),
                                std::move(pHeap));
    mCond.notify_one();
  }
  FUNC_END;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferProducer::
shareSB([[maybe_unused]] SbT const& sourceSb) -> SbT {
  std::unique_lock<std::mutex> _l(mMapLock);
  auto it = mInUseStreamBuffers.find(sourceSb);
  if (it == mInUseStreamBuffers.end()) {
    MY_LOGE("%s: SB(%p:%s) not in here.", toString().c_str(), sourceSb.get(),
            sourceSb->getStreamInfo()->getStreamName());
    return nullptr;
  }
  auto& pHeap = it->second;

  auto targetSb = NSCam::v3::Utils::makeHalImageStreamBuffer(
      NSCam::v3::Utils::MakeHalImageStreamBuffer{
          .pStreamInfo = std::const_pointer_cast<IImageStreamInfo>(
              sourceSb->getStreamInfo()),
          .pImageBufferHeap = pHeap,
          .pStreamBufferPool = shared_from_this()});
  MY_LOGF_IF(!mInUseStreamBuffers.emplace(targetSb, pHeap).second,
             "SB(%p) already exist, leak happend... Heap(%p)",
             targetSb.get(), pHeap.get());
  mInUseHeaps[pHeap].emplace(targetSb);
  MY_LOGD2("%s: Heap(%p) sourceSb(%p) targetSb(%p) (ref_cnt:%zu)",
           toString().c_str(), pHeap.get(), sourceSb.get(), targetSb.get(),
           mInUseHeaps[pHeap].size());

  _l.unlock();
  // unlock mMapLock for dump function.
  if (mLogLevel >= 3) {
    MY_LOGI("dump current in-use heaps and stream buffers");
    dump();
  }
  return targetSb;
}

};  // namespace NSCam::v3::pipeline

