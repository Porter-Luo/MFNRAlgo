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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "MtkCam/streambuf"
//
#include "pipeline/utils/stream/StreamBuffers.h"
//
#include <errno.h>
//
#include <ios>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>
//
#include "MyUtils.h"
#include "mtkcam-interfaces/pipeline/utils/stream/Factory.h"

#define ULOG_MOD NSCam::Utils::ULog::MOD_PIPELINE_UTILITY
CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPELINE_UTILITY);

using ULogPrinter = NSCam::Utils::ULog::ULogPrinter;
using DetailsType = NSCam::Utils::ULog::DetailsType;

/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if (cond) {               \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

namespace NSCam {
namespace v3 {
namespace Utils {

/******************************************************************************
 *
 ******************************************************************************/
template <typename T>
bool is_uninitialized(std::weak_ptr<T> const& weak) {
  using wt = std::weak_ptr<T>;
  return !weak.owner_before(wt{}) && !wt{}.owner_before(weak);
}

/******************************************************************************
 *
 ******************************************************************************/
DetailsType toULogDetailsType(char level) {
  switch (level) {
    case 'E':
      return DetailsType::DETAILS_ERROR;
    case 'W':
      return DetailsType::DETAILS_WARNING;
    case 'I':
      return DetailsType::DETAILS_INFO;
    case 'D':
      return DetailsType::DETAILS_DEBUG;
    case 'V':
      return DetailsType::DETAILS_VERBOSE;
    default:
      break;
  }
  return DetailsType::DETAILS_DEBUG;
}

/******************************************************************************
 *
 ******************************************************************************/
StreamBufferImp::StreamBufferImp(std::shared_ptr<IStreamInfo> pStreamInfo,
                                 void* pBuffer,
                                 std::shared_ptr<IUsersManager> pUsersManager)
    : mStreamInfo(pStreamInfo),
      mUsersManager((pUsersManager != nullptr)
                        ? std::move(pUsersManager)
                        : makeUsersManager(MakeUsersManager{
                              .name = pStreamInfo->getStreamName(),
                              .subject = pStreamInfo->getStreamId()})),
      mpBuffer(pBuffer) {
  MY_LOGF_IF((mUsersManager == nullptr), "[%s:%p] fail to new UsersManager",
             getName(), mpBuffer);
}

/******************************************************************************
 *
 ******************************************************************************/
auto StreamBufferImp::dumpLocked(char level) const -> void {
  ULogPrinter logPrinter(ULOG_MOD, LOG_TAG, toULogDetailsType(level));
  printLocked(&logPrinter);
}

/******************************************************************************
 *
 ******************************************************************************/
auto StreamBufferImp::printLocked(IPrinter* printer) const -> void {
  mUsersManager->dumpState(printer);

  std::ostringstream oss;
  oss << NSCam::v3::toString(static_cast<STREAM_BUFFER_STATUS::E>(mBufStatus))
      << ' ';

  oss << (mWriters.size() ? "Write-locker:" : "");
  for (auto const& o : mWriters) {
    oss << " \"" << o.name << "\" ";
  }
  oss << (mReaders.size() ? "Read-locker:" : "");
  for (auto const& o : mReaders) {
    oss << " \"" << o.name << "\" ";
  }
  printer->printFormatLine("    %s", oss.str().c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
auto StreamBufferImp::dumpState(IPrinter* printer,
                                const std::vector<std::string>& options
                                    __unused) -> void {
  printer->printLine(toString().c_str());
  {
    std::unique_lock<std::timed_mutex> _l(mBufMutex, std::defer_lock);
    if (_l.try_lock_for(std::chrono::milliseconds(100))) {
      if (mUsersManager != nullptr) {
        // PrefixPrinter prefixPrinter(printer, "    ");
        auto& prefixPrinter(printer);
        mUsersManager->dumpState(prefixPrinter, {});
      }
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto StreamBufferImp::onUnlock(char const* caller, void* const pBuffer)
    -> void {
  std::lock_guard<std::timed_mutex> _l(mBufMutex);
  //
  if (mpBuffer != pBuffer) {
    MY_LOGE("[%s:%p] %s cannot unlock different buffer:%p", getName(), mpBuffer,
            caller, pBuffer);
    dumpLocked();
    return;
  }
  //
  for (auto it = mWriters.begin(); it != mWriters.end(); ++it) {
    if (it->name == caller) {
      mWriters.erase(it);
      MY_LOGV("[%s:%p] Writer %s", getName(), mpBuffer, caller);
      if (mbReadBufLockWait && mWriters.empty()) {
        MY_LOGD("[%s:%p] %s write done", getName(), mpBuffer, caller);
        mReadBufLockCond.notify_all();
      }
      return;
    }
  }
  //
  for (auto it = mReaders.begin(); it != mReaders.end(); ++it) {
    if (it->name == caller) {
      mReaders.erase(it);
      MY_LOGV("[%s:%p] Reader %s", getName(), mpBuffer, caller);
      return;
    }
  }
  //
  MY_LOGE("[%s:%p] %s hasn't locked buffer", getName(), mpBuffer, caller);
  dumpLocked();
}

/******************************************************************************
 *
 ******************************************************************************/
auto StreamBufferImp::onTryReadLock(char const* caller, bool async) -> void* {
  std::unique_lock<std::timed_mutex> _l(mBufMutex);
  //
  auto canLock = [this]() { return mWriters.empty(); };
  if (!canLock()) {
    if (async) {
      mbReadBufLockWait = true;
      MY_LOGD("[%s:%p] %s needs to wait %zu writers done+", getName(), mpBuffer,
              caller, mWriters.size());
      mReadBufLockCond.wait(_l);
      MY_LOGD("[%s:%p] %s needs to wait %zu writers done-", getName(), mpBuffer,
              caller, mWriters.size());
    } else {
      MY_LOGV("[%s:%p] %s denied", getName(), mpBuffer, caller);
      dumpLocked('V');
      return nullptr;
    }
  }
  mReaders.emplace_back(caller);
  return mpBuffer;
}

/******************************************************************************
 *
 ******************************************************************************/
auto StreamBufferImp::onTryWriteLock(char const* caller) -> void* {
  std::unique_lock<std::timed_mutex> _l(mBufMutex);
  //
  auto canLock = [this]() { return mWriters.empty() && mReaders.empty(); };
  if (!canLock()) {
    MY_LOGV("[%s:%p] %s denied", getName(), mpBuffer, caller);
    dumpLocked('V');
    return nullptr;
  }
  mWriters.emplace_back(caller);
  return mpBuffer;
}

/******************************************************************************
 *
 ******************************************************************************/
auto StreamBufferImp::markUserStatus(UserId_T userId, uint32_t const statusMask)
    -> uint32_t {
  // This call is to avoid race condition,
  // since buffer status and users status are
  // in the same critical section.
  std::lock_guard<std::timed_mutex> _l(mBufMutex);
  //
  uint32_t const result = mUsersManager->markUserStatus(userId, statusMask);
  //
  bool const isReleased = (result & UserStatus::RELEASE);
  bool const isUsed = (result & UserStatus::USED);
  bool forceToError =
      !isUsed && isReleased &&
      Category::PRODUCER == mUsersManager->getUserCategory(userId);

  if (forceToError) {
    //  This producer user has released the buffer without producing its
    //  content, its content must be ERROR.  It may happen when a producer
    //  tries to flush or cancel the buffer.
    MY_LOGW("%s:%#" PRIx64 ":%p producer:%#" PRIxPTR
            " released w/o using "
            "-> ERROR buffer - user status:%#x:%#x",
            getName(), getStreamId(), mpBuffer, userId, statusMask, result);
    mBufStatus |= STREAM_BUFFER_STATUS::ERROR;
  }
  //
  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalImageStreamBuffer::tryGetBufferPool() const
    -> std::shared_ptr<IImageStreamBufferPoolT> {
  std::lock_guard<std::mutex> _l(mBufPoolMutex);
  //
  if (is_uninitialized(mBufPool)) {
    MY_LOGV("[%s:%p] no buffer pool", ParentT::getName(), this);
    return nullptr;
  }
  //
  auto pPool = mBufPool.lock();
  MY_LOGW_IF(pPool == nullptr, "[%s:%p] cannot get buffer pool",
             ParentT::getName(), this);
  //
  return pPool;
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalImageStreamBuffer::castFrom(IStreamBuffer* pBase)
    -> HalImageStreamBuffer* {
  if (pBase == nullptr) {
    return nullptr;
  }

  auto name = pBase->getMagicName();
  if (name == nullptr) {
    return nullptr;
  }

  if (0 != ::strcmp(name, magicName())) {
    return nullptr;
  }

  return reinterpret_cast<HalImageStreamBuffer*>(
      const_cast<void*>(pBase->getMagicHandle()));
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IImageStreamBuffer> makeHalImageStreamBuffer(
    MakeHalImageStreamBuffer const& arg) {
  return std::make_shared<HalImageStreamBuffer>(
      arg.pStreamInfo, arg.pStreamBufferPool, arg.pImageBufferHeap,
      arg.pUsersManager);
}

/******************************************************************************
 *
 ******************************************************************************/
HalImageStreamBuffer::HalImageStreamBuffer(
    std::shared_ptr<IStreamInfoT> pStreamInfo,
    std::shared_ptr<IImageStreamBufferPoolT> const& pStreamBufPool,
    std::shared_ptr<mcam::IImageBufferHeap> const& pImageBufferHeap,
    std::shared_ptr<IUsersManager> const& pUsersManager)
    : ParentT(pStreamInfo, pImageBufferHeap.get(), pUsersManager),
      mStreamInfo(pStreamInfo),
      mImageBufferHeap(pImageBufferHeap),
      mBufPool(pStreamBufPool) {}

/******************************************************************************
 *
 ******************************************************************************/
auto HalImageStreamBuffer::replaceStreamInfo(
    std::shared_ptr<IStreamInfoT> pNewStreamInfo) -> void {
  std::lock_guard<std::timed_mutex> _l(mBufMutex);
  MY_LOGD("%s -> %s", mStreamInfo->toString().c_str(),
          pNewStreamInfo->toString().c_str());
  mBackupStreamInfo = mStreamInfo;
  mStreamInfo = pNewStreamInfo;
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalImageStreamBuffer::resetBuffer() -> void {
  {
    std::lock_guard<std::timed_mutex> _l(mBufMutex);

    if (mUsersManager != nullptr) {
      mUsersManager->reset();
    }

    mBufStatus = 0;
    mWriters.clear();
    mReaders.clear();

    if (mBackupStreamInfo != nullptr) {
      MY_LOGD("%s -> %s", mStreamInfo->toString().c_str(),
              mBackupStreamInfo->toString().c_str());
      mStreamInfo = mBackupStreamInfo;
      mBackupStreamInfo = nullptr;
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalImageStreamBuffer::releaseBuffer() -> void {
  MY_LOGD_IF(0, "+ %s", ParentT::getName());
  auto pStreamBufferPool = tryGetBufferPool();
  if (pStreamBufferPool != nullptr) {
    //
    //  Reset buffer before returning to pool.
    resetBuffer();
    //
    //  Release to Pool
    int err = pStreamBufferPool->releaseToPool(ParentT::getName(),
                                               this->shared_from_this());
    MY_LOGE_IF(err != 0, "%s fail to release to pool", ParentT::getName());
  }
  MY_LOGD_IF(0, "- %s", ParentT::getName());
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalImageStreamBuffer::toString() const -> std::string {
  std::ostringstream oss;

  oss << std::hex << std::showbase << getStreamId() << "(" << getName() << ")";

  if (auto s = getStatus()) {
    oss << ' ' << NSCam::v3::toString(static_cast<STREAM_BUFFER_STATUS::E>(s));
  }

  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalMetaStreamBuffer::castFrom(IStreamBuffer* pBase)
    -> HalMetaStreamBuffer* {
  if (pBase == nullptr) {
    return nullptr;
  }

  auto name = pBase->getMagicName();
  if (name == nullptr) {
    return nullptr;
  }

  if (0 != ::strcmp(name, magicName())) {
    return nullptr;
  }

  return reinterpret_cast<HalMetaStreamBuffer*>(
      const_cast<void*>(pBase->getMagicHandle()));
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<IMetaStreamBuffer> makeHalMetaStreamBuffer(
    MakeHalMetaStreamBuffer const& arg) {
  return std::make_shared<HalMetaStreamBuffer>(arg.pStreamInfo, arg.metadata);
}

/******************************************************************************
 *
 ******************************************************************************/
HalMetaStreamBuffer::HalMetaStreamBuffer(
    std::shared_ptr<IStreamInfoT> pStreamInfo,
    NSCam::IMetadata const* metadata)
    : StreamBufferImp(pStreamInfo, &mMetadata),
      mStreamInfo(pStreamInfo),
      mMetadata(metadata ? *metadata : NSCam::IMetadata()) {}

/******************************************************************************
 *
 ******************************************************************************/
auto HalMetaStreamBuffer::resetBuffer() -> void {
  {
    std::lock_guard<std::timed_mutex> _l(mBufMutex);

    if (mUsersManager != nullptr) {
      mUsersManager->reset();
    }

    mBufStatus = 0;
    mWriters.clear();
    mReaders.clear();
    mMetadata.clear();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalMetaStreamBuffer::setRepeating(bool const repeating) -> void {
  std::lock_guard<std::timed_mutex> _l(mBufMutex);
  mRepeating = repeating;
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalMetaStreamBuffer::isRepeating() const -> bool {
  std::lock_guard<std::timed_mutex> _l(mBufMutex);
  return mRepeating;
}

/******************************************************************************
 *
 ******************************************************************************/
auto HalMetaStreamBuffer::toString() const -> std::string {
  std::ostringstream oss;

  oss << std::hex << std::showbase << getStreamId() << "(" << getName() << ")";

  {
    std::unique_lock<std::timed_mutex> _l(mBufMutex, std::defer_lock);
    if (_l.try_lock_for(std::chrono::milliseconds(10))) {
      oss << std::dec << " #tags:" << mMetadata.count();
    }
  }

  if (isRepeating()) {
    oss << " REPEAT";
  }

  if (auto s = getStatus()) {
    oss << ' ' << NSCam::v3::toString(static_cast<STREAM_BUFFER_STATUS::E>(s));
  }

  return oss.str();
}

};  // namespace Utils
};  // namespace v3
};  // namespace NSCam
