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

#define LOG_TAG "mtkcam-fbm_pool"

#include "pipeline/pipeline/fbm/BufferHeapPool.h"
//
#include <sys/prctl.h>
#include <sys/resource.h>
//
#include <memory>
#include <string>
#include <utility>
#include <atomic>
//
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"
#include "mtkcam-interfaces/utils/std/Format.h"
//
#include "MyUtils.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_CONTEXT);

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

#define FREE_SIZE_TH (500*1024*1024)  // 500MB

namespace NSCam::v3::pipeline {

class FreeBufObject {
 private:
  std::mutex mFreeBufLock;
  std::condition_variable mFreeCond;
  std::list<std::shared_ptr<mcam::IImageBufferHeap>> mFreeBufList;
  std::thread mFreeThread;
  bool mExit = false;
  int32_t mWaitingFreeSize = 0;

 public:
  void freeBufferThreadLoop() {
    MY_LOGD("thread +");
    while (!mExit) {
      std::list<std::shared_ptr<mcam::IImageBufferHeap>> locallist;
      {
        std::unique_lock<std::mutex> _l(mFreeBufLock);
        if (mFreeBufList.size() == 0) {
          MY_LOGD("wait +");
          mFreeCond.wait(_l);
          MY_LOGD("wait -");
        }
        locallist = mFreeBufList;
        mFreeBufList.clear();
        mWaitingFreeSize = 0;
      }
      MY_LOGD("free buffer +");
      locallist.clear();
      MY_LOGD("free buffer -");
    }
    MY_LOGD("thread -");
  }
  FreeBufObject() {
    mFreeBufList.clear();
    mFreeThread = std::thread(
      &FreeBufObject::freeBufferThreadLoop, this);
  }
  ~FreeBufObject() {
    mExit = true;
    mFreeCond.notify_all();
    mFreeThread.join();
  }
  void freeBufferList(
    std::list<std::shared_ptr<mcam::IImageBufferHeap>>& list) {
    if (mWaitingFreeSize > FREE_SIZE_TH) {
      MY_LOGI("waiting free size is larger than 500M, "
              "free buffer list by blocking thread");
      list.clear();
    } else {
      int32_t size = 0;
      for (auto& pBuf : list) {
        for (size_t idx = 0; idx < pBuf->getPlaneCount(); idx++) {
          size += pBuf->getBufSizeInBytes(idx);
        }
      }
      MY_LOGD("free size : %d", size);
      std::unique_lock<std::mutex> _l(mFreeBufLock);
      mWaitingFreeSize += size;
      mFreeBufList.merge(list);
      list.clear();
      mFreeCond.notify_all();
    }
  }
};

FreeBufObject gFreeBufObject;


/******************************************************************************
 *
 ******************************************************************************/
BufferHeapPool::
BufferHeapPool(
  std::string poolName,
  AllocFuncT& allocateFunc)
  : mLogLevel(NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.log.pipeline.fbm.pool", 0))
  , mPoolName(std::move(poolName))
  , mAllocateFunc(allocateFunc) {}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
allocateBuffers(
  char const* szCallerName,
  size_t maxNumberOfBuffers,
  size_t minNumberOfInitialCommittedBuffers)
  -> int {
  CAM_TRACE_CALL();

  FUNC_START;

  if (minNumberOfInitialCommittedBuffers > maxNumberOfBuffers) {
    MY_LOGE("[%s] min(%zu) > max(%zu)", szCallerName,
            minNumberOfInitialCommittedBuffers, maxNumberOfBuffers);
    return -EINVAL;
  }

  if (!mbInited) {
    mMaxBuffer = minNumberOfInitialCommittedBuffers;
    mMinBuffer = minNumberOfInitialCommittedBuffers;

    for (int32_t i = 0; i < mMinBuffer; ++i) {
      auto pHeap = mAllocateFunc();
      if (pHeap == nullptr) {
        MY_LOGE("[%s] do_construct allocate buffer failed", szCallerName);
        continue;
      }
      {
        std::lock_guard<std::mutex> _l(mAvailLock);
        mAvailableBuf.emplace_back(std::move(pHeap));
      }
    }
    updateBufferCount(maxNumberOfBuffers);
    mbInited = true;
  }

  MY_LOGD("[%s] max(%zu) min(%zu)", szCallerName, maxNumberOfBuffers,
          minNumberOfInitialCommittedBuffers);

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
BufferHeapPool::
~BufferHeapPool() {
  {
    std::unique_lock<std::mutex> _l(mUpdateConfigBufferLock);
    mExit = true;
    mAvailableCond.notify_one();
    mUpdateCond.notify_one();
  }
  int result = 0;
  for (auto& fut : mvFutures) {
    result = fut.get();
  }
  mvFutures.clear();
  //
  {
    std::lock_guard<std::mutex> _l(mAvailLock);
    gFreeBufObject.freeBufferList(mAvailableBuf);
  }
  {
    std::lock_guard<std::mutex> _ll(mInUseLock);
    std::ostringstream oss;
    while (mInUseBuf.size()) {
      oss << mInUseBuf.front().get() << "; ";
      mInUseBuf.pop_front();
    }
    MY_LOGI("Pool(%s-%p) inUse(#%zu) not return to pool. %s", poolName(), this,
            mInUseBuf.size(), oss.str().c_str());
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
acquireFromPool(
  char const* szCallerName,
  std::shared_ptr<mcam::IImageBufferHeap>& rpBuffer)
  -> int {
  MY_LOGD1("[%s]", szCallerName);

  std::lock_guard<std::mutex> _l(mPoolOpsLock);
  return getBufferFromPool_l(szCallerName, rpBuffer);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
getBufferFromPool_l(
  char const* szCallerName,
  std::shared_ptr<mcam::IImageBufferHeap>& rpBuffer)
  -> int {
  FUNC_START;

  std::unique_lock<std::mutex> _l(mAvailLock, std::defer_lock);
  std::unique_lock<std::mutex> _ll(mInUseLock, std::defer_lock);
  std::lock(_l, _ll);  // C++17: scoped_lock

  MY_LOGD1("[%s] available(#%zu) inUse(#%zu)", szCallerName,
           mAvailableBuf.size(), mInUseBuf.size());
  //
  if (mAvailableBuf.size()) {
    mInUseBuf.splice(mInUseBuf.end(), mAvailableBuf, mAvailableBuf.begin());
    rpBuffer = mInUseBuf.back();
    FUNC_END;
    return 0;
  }
  FUNC_END;
  return -ETIMEDOUT;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
releaseToPool(
  char const* szCallerName,
  std::shared_ptr<mcam::IImageBufferHeap>&& rpBuffer)
  -> int {
  MY_LOGD1("[%s]", szCallerName);

  std::lock_guard<std::mutex> _l(mPoolOpsLock);
  return returnBufferToPool_l(szCallerName, std::move(rpBuffer));
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
returnBufferToPool_l(
  char const* szCallerName,
  std::shared_ptr<mcam::IImageBufferHeap>&& rpBuffer)
  -> int {
  FUNC_START;

  std::unique_lock<std::mutex> _l(mAvailLock, std::defer_lock);
  std::unique_lock<std::mutex> _ll(mInUseLock, std::defer_lock);
  std::lock(_l, _ll);  // C++17: scoped_lock

  auto it = find(mInUseBuf.begin(), mInUseBuf.end(), rpBuffer);
  if (it != mInUseBuf.end()) {
    mAvailableBuf.splice(mAvailableBuf.end(), mInUseBuf, it);
    mAvailableCond.notify_one();
    MY_LOGD1(
        "[%s] successfully return buffer. available(#%zu) inUse(#%zu) "
        "buffer(%p)",
        szCallerName, mAvailableBuf.size(), mInUseBuf.size(), rpBuffer.get());
    FUNC_END;
    return 0;
  }

  MY_LOGE("[%s] fail to return buffer. available(#%zu) inUse(#%zu) buffer(%p)",
          szCallerName, mAvailableBuf.size(), mInUseBuf.size(), rpBuffer.get());

  FUNC_END;

  return -EINVAL;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
poolName() const -> char const* {
  return mPoolName.c_str();
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
dumpPool() const -> void {
  std::ostringstream oss;
  oss << "Pool(" << poolName() << "-" << this << ") "
      << "logLevel(" << mLogLevel << ") "
      << "future(#" << mvFutures.size() << ") "
      << "max(#" << mMaxBuffer << ") "
      << "min(#" << mMinBuffer << ") ";
  //
  {
    std::lock_guard<std::mutex> _l(mAvailLock);
    oss << "available(#" << mAvailableBuf.size() << "): ";
    for (auto const& p : mAvailableBuf) {
      oss << p.get() << "; ";
    }
  }
  {
    std::lock_guard<std::mutex> _ll(mInUseLock);
    oss << "inUse(#" << mInUseBuf.size() << "): ";
    for (auto const& p : mInUseBuf) {
      oss << p.get() << "; ";
    }
  }
  MY_LOGI("%s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
updateMaxBuffer(int32_t& rMaxBufferNumber)
  -> int {
  int ret = 0;
  int32_t configuredMaxBufferTemp = 0;
  int32_t needDecreaseMaxBufferTemp = 0;
  int32_t maxBufferTemp = mMaxBuffer.load();
  {
    std::lock_guard<std::mutex> _l(mUpdateConfigBufferLock);
    configuredMaxBufferTemp = mConfiguredMaxBuffer;
    if (maxBufferTemp > rMaxBufferNumber) {
      // count buffers need to return to pool
      needDecreaseMaxBufferTemp = maxBufferTemp - rMaxBufferNumber;
      mNeedDecreaseMaxBuffer = needDecreaseMaxBufferTemp;
      MY_LOGD1("[%s] set mNeedDecreaseMaxBuffer = %d",
          poolName(), mNeedDecreaseMaxBuffer);
    }
  }
  MY_LOGI("[%s] buffer pool number : current config max(#%d), "
          "target config max(#%d), current max(#%d), need decrease(#%d)",
          poolName(), configuredMaxBufferTemp, rMaxBufferNumber,
          maxBufferTemp, needDecreaseMaxBufferTemp);
  ret = updateBufferCount(rMaxBufferNumber);
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
getMaxBuffer(int32_t& rMaxBufferNumber) const -> int {
  std::lock_guard<std::mutex> _l(mUpdateConfigBufferLock);
  rMaxBufferNumber = mConfiguredMaxBuffer;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
getAllocatedBuffer(int32_t& rAllocatedBufferNumber) const -> int {
  rAllocatedBufferNumber = mMaxBuffer;
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
updateBufferCount(int32_t rMaxBufferNumber) -> int {
  CAM_TRACE_CALL();

  {
    std::lock_guard<std::mutex> _l(mUpdateConfigBufferLock);
    mConfiguredMaxBuffer = rMaxBufferNumber;
    if (!mvFutures.empty()) {
      MY_LOGD("notify existed updateBufferCount thread: pool(%s)", poolName());
      mUpdateCond.notify_one();
      return 0;
    }
  }

  mvFutures.emplace_back(std::async(
      std::launch::async,
      [this]() {
        MY_LOGD("updateBufferCount thread + : pool(%s)", poolName());
        ::prctl(PR_SET_NAME, "updateBufferCount", 0, 0, 0);
        //
        int err = 0;
        auto getConfiguredMaxBuffer = [this]() -> int32_t {
          return mConfiguredMaxBuffer;
        };

        int32_t configuredMaxBufferTemp = getConfiguredMaxBuffer();
        while (!mExit) {
          MY_LOGD1("[%s] updateBufferCount: current max(%d) target(%d)",
                   poolName(), mMaxBuffer.load(), configuredMaxBufferTemp);
          if (mMaxBuffer < configuredMaxBufferTemp) {
            // increase buffer
            auto pHeap = mAllocateFunc();
            if (pHeap == nullptr) {
              MY_LOGE("do_construct allocate buffer failed");
              continue;
            }
            {
              std::lock_guard<std::mutex> _l(mAvailLock);
              mAvailableBuf.emplace_back(std::move(pHeap));
              mMaxBuffer++;
            }
          } else if (mMaxBuffer > configuredMaxBufferTemp) {
            // reduce buffer
            std::shared_ptr<mcam::IImageBufferHeap> pHeap = nullptr;
            {
              std::unique_lock<std::mutex> _l(mAvailLock);
              if (mAvailableBuf.empty()) {
                mAvailableCond.wait(_l);
              }
              if (!mAvailableBuf.empty()) {
                auto iter = mAvailableBuf.begin();
                pHeap = std::move(*iter);
                mAvailableBuf.erase(iter);
                mMaxBuffer--;
              }
            }
            pHeap = nullptr;
          } else {
            // wait for max buffer number update
            MY_LOGD("updateBufferCount: [%s] done (%d)",
                    poolName(), configuredMaxBufferTemp);
            std::unique_lock<std::mutex> _l(mUpdateConfigBufferLock);
            if (mMaxBuffer != mConfiguredMaxBuffer) {
              MY_LOGD("target max buffer count changed, "
                      "mConfiguredMaxBuffer(%d), mMaxBuffer(%d)",
                       mConfiguredMaxBuffer, mMaxBuffer.load());
              configuredMaxBufferTemp = mConfiguredMaxBuffer;
              continue;
            }
            if (mExit) {
              MY_LOGD("[%s] exit", poolName());
              break;
            }
            MY_LOGD("[%s] wait +", poolName());
            mUpdateCond.wait(_l);
            MY_LOGD("[%s] wait -", poolName());
          }

          // update current configuredMaxBuffer for next loop
          configuredMaxBufferTemp = getConfiguredMaxBuffer();
        }

        MY_LOGD("updateBufferCount thread - : pool(%s)", poolName());
        return err;
      }));

  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
isPoolWaitForRelease() const -> bool {
  std::lock_guard<std::mutex> _l(mUpdateConfigBufferLock);
  MY_LOGD1("[%s] mNeedDecreaseMaxBuffer = %d",
      poolName(), mNeedDecreaseMaxBuffer);
  return (mNeedDecreaseMaxBuffer > 0);
}

/******************************************************************************
 *
 ******************************************************************************/
auto
BufferHeapPool::
isPoolNeedRelease(int32_t& rNeedReleaseBufferNumber) -> bool {
  auto availableBufferTemp = [this]() -> size_t {
    std::lock_guard<std::mutex> _l(mAvailLock);
    return mAvailableBuf.size();
  }();
  auto inUseBufferTemp = [this]() -> size_t {
    std::lock_guard<std::mutex> _ll(mInUseLock);
    return mInUseBuf.size();
  }();

  int32_t needDecreaseMaxBufferTemp = 0;
  {
    std::lock_guard<std::mutex> _l(mUpdateConfigBufferLock);
    needDecreaseMaxBufferTemp = mNeedDecreaseMaxBuffer;
    if (mNeedDecreaseMaxBuffer > availableBufferTemp) {
      rNeedReleaseBufferNumber = mNeedDecreaseMaxBuffer - availableBufferTemp;
    }
    // reset mNeedDecreaseMaxBuffer after making sure available buffers are
    // enough for decreasing buffer pool size.
    mNeedDecreaseMaxBuffer = 0;
    MY_LOGD1("[%s] reset mNeedDecreaseMaxBuffer = %d -> %d",
        poolName(), needDecreaseMaxBufferTemp, mNeedDecreaseMaxBuffer);
  }

  if (needDecreaseMaxBufferTemp > 0) {
    MY_LOGD("Pool(%s-%p) available(#%zu) inUse(#%zu) need decrease(%d) "
            "need release(%d)",
            poolName(), this, availableBufferTemp, inUseBufferTemp,
            needDecreaseMaxBufferTemp, rNeedReleaseBufferNumber);
    // need help release buffer
    return true;
  }

  MY_LOGD2("Pool(%s-%p) available(#%zu) inUse(#%zu)",
           poolName(), this, availableBufferTemp, inUseBufferTemp);
  // isPoolEmpty?
  return (availableBufferTemp == 0);
}


};  // namespace NSCam::v3::pipeline

