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

#ifndef FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_BUFFERPOOL_H_
#define FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_BUFFERPOOL_H_

#include "BufferHandle.h"
#include "BufferPool_t.h"

#include <algorithm>
#include <functional>
#include <memory>
#include <vector>

#include "DebugControl.h"
#include "DebugUtil.h"
#include "PipeLogHeaderBegin.h"
#define PIPE_TRACE TRACE_BUFFER_POOL
#define PIPE_CLASS_TAG "BufferPool"
#define PIPE_ULOG_TAG NSCam::Utils::ULog::MOD_FPIPE_COMMON
#define DEFAULT_COLORSPACE (mcam::Dataspace::V0_JFIF)
#include "PipeLog.h"
#include "Timer.h"

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

template <typename T>
BufferPool<T>::BufferPool(const char* clientName, const char* name)
    : mClientName(clientName ? clientName : "unknown"),
      mName(name ? name : "unknown"),
      mWaitTimeMS(POOL_WAIT_TIME_MS),
      mAutoFree(-1),
      mAutoAllocate(-1),
      mAllocatingCount(0) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("trackpool: create pool<%s=%p>", mName.c_str(), this);
  TRACE_FUNC_EXIT();
}

template <typename T>
BufferPool<T>::~BufferPool() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC("trackpool: destroy pool<%s=%p>", mName.c_str(), this);
  TRACE_FUNC_EXIT();
}

template <typename T>
MUINT32 BufferPool<T>::preAllocate(MUINT32 count) {
  TRACE_FUNC_ENTER();
  (void)count;
  TRACE_FUNC_EXIT();
  return 0;
}

template <typename T>
MUINT32 BufferPool<T>::allocate() {
  TRACE_FUNC_ENTER();
  MUINT32 result = 0;
  std::shared_ptr<T> handle = this->doAllocate();
  if (handle != NULL) {
    this->addToPool(handle);
    result = 1;
  }
  TRACE_FUNC_EXIT();
  return result;
}

template <typename T>
MUINT32 BufferPool<T>::allocate(MUINT32 count) {
  TRACE_FUNC_ENTER();
  MUINT32 result, i;
  result = 0;
  this->preAllocate(count);
  for (i = 0; i < count; ++i) {
    std::shared_ptr<T> handle = this->doAllocate();
    if (handle != NULL) {
      this->addToPool(handle);
      ++result;
    }
  }
  TRACE_FUNC_EXIT();
  return result;
}

template <typename T>
sb<T> BufferPool<T>::request() {
  TRACE_FUNC_ENTER();
  static MINT32 print = getProp(KEY_CORE_BUF_POOL_PRINT, 0);

#if TIME_BUFFERPOOL_REQUEST
  Timer timer(MTRUE);
#endif
  std::unique_lock<std::mutex> lock(mMutex);
  sb<T> handle;

  do {
    if (!mAvailable.empty()) {
      handle = mAvailable.front();
      mAvailable.pop();
      break;
    } else if (mAutoAllocate > 0 &&
               ((mPool.size() + mAllocatingCount) < (MUINT32)mAutoAllocate)) {
      ++mAllocatingCount;
      mMutex.unlock();
      if (!this->allocate()) {
        MY_LOGE("%s: Auto allocate attemp failed", mName.c_str());
      }
      mMutex.lock();
      --mAllocatingCount;
    } else {
#if POOL_WAIT_TIME_MS
      if (mCondition.wait_for(lock, std::chrono::milliseconds(mWaitTimeMS)) ==
          std::cv_status::timeout) {
        MY_LOGW("pool[%s] request timeout(%d ms): retry", mName.c_str(),
                POOL_WAIT_TIME_MS);
      }
#else   // POOL_WAIT_TIME_MS
      mCondition.wait(lock);
#endif  // POOL_WAIT_TIME_MS
    }
  } while (true);

  MY_LOGD_IF(print, "Pool(%s) avail(%zu)", mName.c_str(), mAvailable.size());

#if TIME_BUFFERPOOL_REQUEST
  timer.stop(MTRUE);
  MY_LOGD("BufferPool %s request time: %u (ms)", getName(), timer.getElapsed());
#endif

  TRACE_FUNC_EXIT();
  return handle;
}

template <typename T>
MUINT32 BufferPool<T>::peakPoolSize() const {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  TRACE_FUNC_EXIT();
  return mPool.size();
}

template <typename T>
MUINT32 BufferPool<T>::peakAvailableSize() const {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  TRACE_FUNC_EXIT();
  return mAvailable.size();
}

template <typename T>
MVOID BufferPool<T>::setAutoAllocate(MINT32 bound) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  mAutoAllocate = bound;
  TRACE_FUNC_EXIT();
}

template <typename T>
MVOID BufferPool<T>::setAutoFree(MINT32 bound) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  mAutoFree = bound;
  autoFree_locked();
  TRACE_FUNC_EXIT();
}

template <typename T>
P2F::ImageInfo BufferPool<T>::getImageInfo() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return P2F::ImageInfo();
}

template <typename T>
EImageFormat BufferPool<T>::getImageFormat() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return eImgFmt_UNKNOWN;
}

template <typename T>
MSize BufferPool<T>::getImageSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return MSize(0, 0);
}

template <typename T>
ImgBuffer BufferPool<T>::requestIIBuffer() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return NULL;
}

template <typename T>
ImgBuffer BufferPool<T>::requestIIBuffer(unsigned ownerID) {
  (void) ownerID;
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return requestIIBuffer();
}

template <typename T>
std::vector<ImgBuffer> BufferPool<T>::requestBatch(size_t count) {
  TRACE_FUNC_ENTER();
  MY_LOGW("pool(%s): not support requestBatch(%zu)", getName(), count);
  TRACE_FUNC_EXIT();
  return std::vector<ImgBuffer>();
}

template <typename T>
typename BufferPool<T>::CONTAINER_TYPE BufferPool<T>::getPoolContents() const {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  BufferPool<T>::CONTAINER_TYPE temp(mPool.begin(), mPool.end());
  TRACE_FUNC_EXIT();
  return temp;
}

template <typename T>
const char* BufferPool<T>::getClientName() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mClientName.c_str();
}

template <typename T>
MVOID BufferPool<T>::addToPool(const std::shared_ptr<T>& handle) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  mPool.push_back(handle);
  mAvailable.push(handle);
  mCondition.notify_all();
  TRACE_FUNC_EXIT();
}

template <typename T>
MVOID BufferPool<T>::releaseAll() {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  typename BufferPool<T>::POOL_TYPE::iterator it, end;

  TRACE_FUNC("trackpool: release pool<%s=%p>", mName.c_str(), this);

  if (mAvailable.size() != mPool.size()) {
    MY_LOGE("%s: Some buffers are not released before pool released",
            mName.size() ? mName.c_str() : "unknown pool");
  }

  for (it = mPool.begin(), end = mPool.end(); it != end; ++it) {
    (*it)->mTrack = MFALSE;
  }

  while (!mAvailable.empty()) {
    this->doRelease(mAvailable.front().get());
    mAvailable.pop();
  }

  mPool.clear();
  TRACE_FUNC_EXIT();
}

template <typename T>
MVOID BufferPool<T>::recycle(const std::shared_ptr<T>& handle) {
  TRACE_FUNC_ENTER();
  bool call = false;
  {
    std::lock_guard<std::mutex> lock(mMutex);
    if (handle && handle->mTrack) {
      // TODO(MTK): check handle is from this pool
      if (mAutoFree >= 0 && mPool.size() > (unsigned)mAutoFree) {
        freeFromPool_locked(handle);
      } else {
        mAvailable.push(handle);
      }
      call = (mAvailable.size() == 1);
    } else {
      this->doRelease(handle.get());
    }
  }
  if (call) mCondition.notify_all();
  TRACE_FUNC_EXIT();
}

template <typename T>
MBOOL BufferPool<T>::freeFromPool_locked(const std::shared_ptr<T>& handle) {
  // mMutex must be locked
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  typename POOL_TYPE::iterator it;

  if (handle != NULL) {
    it = std::find(mPool.begin(), mPool.end(), handle);
    if (it != mPool.end()) {
      mPool.erase(it);
      this->doRelease(handle.get());
      ret = MTRUE;
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

template <typename T>
MVOID BufferPool<T>::autoFree_locked() {
  // mMutex must be locked
  TRACE_FUNC_ENTER();
  MUINT32 count;
  if (mAutoFree >= 0) {
    count = mPool.size();
    while ((count > (MUINT32)mAutoFree) && !mAvailable.empty()) {
      freeFromPool_locked(mAvailable.front());
      mAvailable.pop();
      --count;
    }
  }
  TRACE_FUNC_EXIT();
}

template <typename T>
const char* BufferPool<T>::getName() const {
  return mName.c_str();
}

template <typename T>
MVOID BufferPool<T>::setColorSpace(mcam::Dataspace color) {
  TRACE_FUNC_ENTER();
  mColorSpace = color;
  TRACE_FUNC_EXIT();
}

template <typename T>
mcam::Dataspace BufferPool<T>::getColorSpace() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mColorSpace;
}

template <typename T>
size_t BufferPool<T>::getHeapCount() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return peakPoolSize();
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam

#include "PipeLogHeaderEnd.h"
#endif  // FEATURE_CORE_FEATUREPIPE_CORE_INCLUDE_BUFFERPOOL_H_
