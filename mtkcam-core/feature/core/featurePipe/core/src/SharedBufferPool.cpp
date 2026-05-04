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
#include <memory>
#include <map>

#include "../include/SharedBufferPool.h"

#include "../include/DebugControl.h"
#define PIPE_TRACE TRACE_SHARED_BUFFER_POOL
#define PIPE_CLASS_TAG "SharedBufferPool"
#include "../include/PipeLog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_COMMON);

#define TRACE_QUOTA (TRACE_SHARED_BUFFER_POOL || TRACE_SHARED_BUFFER_POOL_QUOTA)

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

SharedBufferHandle::SharedBufferHandle(
    const std::shared_ptr<BufferPool<SharedBufferHandle>>& pool)
    : BufferHandle(pool) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

SharedBufferHandle::~SharedBufferHandle() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

std::shared_ptr<SharedBufferPool> SharedBufferPool::create(
    const char* clientName,
    const char* name,
    const std::shared_ptr<IBufferPool>& bufferPool) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<SharedBufferPool> pool = std::make_shared<SharedBufferPool>(
      ProtectT(), clientName, name, bufferPool);
  TRACE_FUNC_EXIT();
  return pool;
}

MVOID SharedBufferPool::destroy(std::shared_ptr<SharedBufferPool>& pool) {
  TRACE_FUNC_ENTER();
  if (pool != NULL) {
    pool->releaseAll();
    pool = NULL;
  }
  TRACE_FUNC_EXIT();
}

SharedBufferPool::SharedBufferPool(const ProtectT& protectT,
                                   const char* clientName,
                                   const char* name,
                                   const std::shared_ptr<IBufferPool>& pool)
    : BufferPool<SharedBufferHandle>(clientName, name),
      mPool(pool),
      mWaitTimeMS(POOL_WAIT_TIME_MS) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

SharedBufferPool::~SharedBufferPool() {
  TRACE_FUNC_ENTER();
  this->releaseAll();
  TRACE_FUNC_EXIT();
}

P2F::ImageInfo SharedBufferPool::getImageInfo() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mPool ? mPool->getImageInfo() : P2F::ImageInfo();
}

EImageFormat SharedBufferPool::getImageFormat() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mPool ? mPool->getImageFormat() : eImgFmt_UNKNOWN;
}

MSize SharedBufferPool::getImageSize() const {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return mPool ? mPool->getImageSize() : MSize();
}

std::shared_ptr<IIBuffer> SharedBufferPool::requestIIBuffer() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return requestIIBuffer(0);
}

std::shared_ptr<IIBuffer> SharedBufferPool::requestIIBuffer(unsigned ownerID) {
  TRACE_FUNC_ENTER();
  std::shared_ptr<IIBuffer> buffer;
  if (mPool != NULL) {
    {
      std::unique_lock<std::mutex> lock(mMutex);
      while (mQuotaMap[ownerID] <= 0) {
#if POOL_WAIT_TIME_MS
        if (mCondition.wait_for(lock, std::chrono::milliseconds(mWaitTimeMS)) ==
            std::cv_status::timeout) {
          MY_LOGW("pool[%s] request(%d) timeout(%d ms): retry", getName(),
                  ownerID, POOL_WAIT_TIME_MS);
        }
#else   // POOL_WAIT_TIME_MS
        mCondition.wait(lock);
#endif  // POOL_WAIT_TIME_MS
      }
      --mQuotaMap[ownerID];
      MY_LOGD_IF(TRACE_QUOTA, "quota[%d]-- =>%d", ownerID, mQuotaMap[ownerID]);
    }
    buffer = requestSharedIIBuffer(ownerID);
    MY_LOGD_IF(TRACE_QUOTA, "quota[%d] requestSharedIIBuffer =>%d (%p)",
      ownerID, mQuotaMap[ownerID], buffer->getBufPtr());
  }
  TRACE_FUNC_EXIT();
  return buffer;
}

MVOID SharedBufferPool::addQuota(unsigned ownerID, unsigned count) {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  mQuotaMap[ownerID] += count;
  MY_LOGD_IF(TRACE_QUOTA, "quota[%d]+%d =>%d", ownerID, count,
             mQuotaMap[ownerID]);
  mCondition.notify_all();
  TRACE_FUNC_EXIT();
}

MBOOL SharedBufferPool::changeOwner(unsigned newID,
                                    const std::shared_ptr<IIBuffer>& buffer) {
  TRACE_FUNC_ENTER();
  MBOOL ret = MFALSE;
  unsigned oldID;
  if (buffer != NULL && buffer->getOwnerID(this, oldID)) {
    TRACE_FUNC("pool[%s] change owner from (%d) to (%d)",
      getName(), oldID, newID);
    ret = MTRUE;
    if (newID != oldID) {
      std::unique_lock<std::mutex> lock(mMutex);
      while (mQuotaMap[newID] <= 0) {
#if POOL_WAIT_TIME_MS
        if (mCondition.wait_for(lock, std::chrono::milliseconds(mWaitTimeMS)) ==
            std::cv_status::timeout) {
          MY_LOGD("pool[%s] change owner(%d) timeout(%d ms): retry", getName(),
                  newID, POOL_WAIT_TIME_MS);
        }
#else   // POOL_WAIT_TIME_MS
        mCondition.wait(lock);
#endif  // POOL_WAIT_TIME_MS
      }
      if (buffer->changeOwnerID(this, newID, oldID)) {
        --mQuotaMap[newID];
        MY_LOGD_IF(TRACE_QUOTA, "quota[%d]-- =>%d", newID, mQuotaMap[newID]);
        ++mQuotaMap[oldID];
        MY_LOGD_IF(TRACE_QUOTA, "quota[%d]++ =>%d", oldID, mQuotaMap[oldID]);
        mCondition.notify_all();
      }
    }
  }
  TRACE_FUNC_EXIT();
  return ret;
}

std::map<unsigned, unsigned> SharedBufferPool::peakQuota() const {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  TRACE_FUNC_EXIT();
  return mQuotaMap;
}

unsigned SharedBufferPool::peakQuota(unsigned ownerID) const {
  TRACE_FUNC_ENTER();
  std::lock_guard<std::mutex> lock(mMutex);
  unsigned count = 0;
  std::map<unsigned, unsigned>::const_iterator it = mQuotaMap.find(ownerID);
  if (it != mQuotaMap.end()) {
    count = it->second;
  }
  TRACE_FUNC_EXIT();
  return count;
}

std::shared_ptr<SharedBufferHandle> SharedBufferPool::doAllocate() {
  TRACE_FUNC_ENTER();
  std::shared_ptr<SharedBufferHandle> handle;
  std::shared_ptr<IIBuffer> buffer;

  if (mPool == NULL) {
    MY_LOGE("%s: invalid: physical pool = NULL", getName());
    return NULL;
  }

  std::shared_ptr<BufferPool<SharedBufferHandle>> sharedPtrPool =
      shared_from_this();
  if ((handle = std::make_shared<SharedBufferHandle>(sharedPtrPool)) == NULL) {
    MY_LOGE("OOM: %s: create bufferHandle failed", getName());
    return NULL;
  }
  mPool->allocate();
  buffer = mPool->requestIIBuffer();
  if (buffer == NULL) {
    MY_LOGE("%s: mPool->requestIIBuffer failed", getName());
    return NULL;
  }
  handle->mBuffer = buffer;
  TRACE_FUNC_EXIT();
  return handle;
}

MBOOL SharedBufferPool::doRelease(SharedBufferHandle* handle) {
  TRACE_FUNC_ENTER();

  // release should not need lock(mMutex)
  // because only BufferPool::releaseAll and
  // BufferPool::recycle calls release for handles for the pool,

  MBOOL ret = MTRUE;

  if (!handle) {
    MY_LOGE("%s: SharedBufferHandle missing", getName());
    ret = MFALSE;
  } else {
    if (handle->mBuffer == NULL) {
      MY_LOGE("%s: SharedBufferHandle::mBuffer missing", getName());
      ret = MFALSE;
    }
    handle->mBuffer = NULL;
  }

  TRACE_FUNC_EXIT();
  return ret;
}

MVOID SharedBufferPool::recycle(
    const std::shared_ptr<SharedBufferHandle>& handle) {
  TRACE_FUNC_ENTER();
  if (handle) {
    unsigned ownerID = handle->mOwnerID;
    {
      std::lock_guard<std::mutex> lock(mMutex);
      ++mQuotaMap[ownerID];
      MY_LOGD_IF(TRACE_QUOTA, "quota[%d]++ =>%d (%p)",
        ownerID, mQuotaMap[ownerID],
        handle->mBuffer->getBufPtr());
      mCondition.notify_all();
    }
  }
  BufferPool<SharedBufferHandle>::recycle(handle);
  TRACE_FUNC_EXIT();
}

class IIBuffer_SharedHandle : public IIBuffer {
 public:
  IIBuffer_SharedHandle(const sb<SharedBufferHandle>& handle, unsigned ownerID)
      : mHandle(handle) {
    if (mHandle != NULL) {
      mHandle->mOwnerID = ownerID;
    }
  }

  virtual ~IIBuffer_SharedHandle() {}

  mcam::IImageBuffer* getBufPtr() const override {
    return (mHandle && mHandle->mBuffer) ? mHandle->mBuffer->getBufPtr() : NULL;
  }

 private:
  MBOOL getOwnerID(const SharedBufferPool* pool,
                   unsigned &ownerID) const override {
    MBOOL ret = MFALSE;
    if (mHandle != NULL && mHandle->verifyPool(pool)) {
      ownerID = mHandle->mOwnerID;
      ret = MTRUE;
    }
    return ret;
  }

  MBOOL changeOwnerID(const SharedBufferPool* pool,
                      unsigned newID,
                      unsigned &oldID) override {
    MBOOL ret = MFALSE;
    if (mHandle != NULL && mHandle->verifyPool(pool)) {
      oldID = mHandle->mOwnerID;
      mHandle->mOwnerID = newID;
      ret = MTRUE;
    }
    return ret;
  }

 private:
  sb<SharedBufferHandle> mHandle;
};

std::shared_ptr<IIBuffer> SharedBufferPool::requestSharedIIBuffer(
    unsigned ownerID) {
  TRACE_FUNC_ENTER();
  sb<SharedBufferHandle> handle;
  std::shared_ptr<IIBuffer> buffer;
  handle = this->request();
  buffer = std::make_shared<IIBuffer_SharedHandle>(handle, ownerID);
  TRACE_FUNC_EXIT();
  return buffer;
}

};  // namespace NSFeaturePipe
};  // namespace NSCamFeature
};  // namespace NSCam
