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

#ifndef PIPELINE_UTILS_STREAM_STREAMBUFFERS_H_
#define PIPELINE_UTILS_STREAM_STREAMBUFFERS_H_
//
#include <condition_variable>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
//
#include "mtkcam-interfaces/def/common.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamBuffer.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamBufferPool.h"
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "UsersManager.h"


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace v3 {
namespace Utils {


/******************************************************************************
 *
 ******************************************************************************/
/**
 * An implementation of stream buffer.
 */
class StreamBufferImp
  : public virtual IStreamBuffer {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  struct  RWUser {
    std::string     name;
    explicit        RWUser(char const* _name)
                        : name(_name ? _name : "") {}
  };
  using RWUserListT = std::list<RWUser>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:                             // Data Members.
  std::shared_ptr<IStreamInfo> const  mStreamInfo;

 protected:                           // Data Members.
  mutable std::timed_mutex            mBufMutex;
  uint32_t                            mBufStatus = 0;
  std::shared_ptr<IUsersManager>      mUsersManager;

 protected:                           // Data Members.
  mutable RWUserListT                 mWriters;
  mutable RWUserListT                 mReaders;
  void*const                          mpBuffer;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  [Bg service] member data
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    // for onTryReadLock used.
  mutable std::condition_variable_any mReadBufLockCond;
  bool                                mbReadBufLockWait = false;

 public:
        StreamBufferImp(
            std::shared_ptr<IStreamInfo> pStreamInfo,
            void* pBuffer,
            std::shared_ptr<IUsersManager> pUsersManager = nullptr);

 protected:
  auto  getStreamId() const -> StreamId_T {
          return mStreamInfo->getStreamId();
        }

  auto  dumpLocked(char level = 'D') const -> void;
  auto  printLocked(IPrinter* printer) const -> void;

  auto  onUnlock(char const* caller, void*const pBuffer) -> void;
  auto  onTryReadLock(char const* caller, bool async) -> void*;
  auto  onTryWriteLock(char const* caller) -> void*;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IStreamBuffer Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  ////////  Attributes.

  auto  setUsersManager(std::shared_ptr<IUsersManager> arg)
          -> void override {
            std::lock_guard<std::timed_mutex> _l(mBufMutex);
            mUsersManager = arg;
        }
  auto  getUsersManager() const
          -> std::shared_ptr<IUsersManager> override {
            std::lock_guard<std::timed_mutex> _l(mBufMutex);
            return mUsersManager;
        }

  auto  getName() const -> char const* override {
          return mStreamInfo->getStreamName();
        }

  auto  getStatus() const -> uint32_t override {
          std::lock_guard<std::timed_mutex> _l(mBufMutex);
          return mBufStatus;
        }

  auto  hasStatus(uint32_t mask) const -> bool override {
          std::lock_guard<std::timed_mutex> _l(mBufMutex);
          return 0 != (mBufStatus & mask);
        }

  auto  markStatus(uint32_t mask) -> void override {
          std::lock_guard<std::timed_mutex> _l(mBufMutex);
          mBufStatus |= mask;
        }

  auto  clearStatus() -> void override {
          std::lock_guard<std::timed_mutex> _l(mBufMutex);
          mBufStatus = 0;
        }

  auto  markUserStatus(UserId_T userId, uint32_t const statusMask)
          -> uint32_t override;

  auto  queryGroupUsage(UserId_T userId) const -> uint64_t override {
          return mUsersManager->queryGroupUsage(userId);
        }

 public:
  auto  dumpState(
          IPrinter* printer,
          const std::vector<std::string>& options) -> void override;
};


/******************************************************************************
 *
 ******************************************************************************/
/**
 * An implementation of hal image stream buffer with a pool.
 */
class HalImageStreamBuffer
  : public IImageStreamBuffer
  , public StreamBufferImp
  , public std::enable_shared_from_this<HalImageStreamBuffer> {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  TStreamBufferWithPool
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Definitions.
  using StreamBufferT = HalImageStreamBuffer;
  using ParentT = StreamBufferImp;
  using IImageStreamBufferPoolT = IStreamBufferPool<IImageStreamBuffer>;
  using IBufferT = IImageStreamBuffer::IBufferT;
  using IStreamInfoT = IImageStreamBuffer::IStreamInfoT;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:                           // Data Members.
  std::shared_ptr<IStreamInfoT>       mStreamInfo;
  std::shared_ptr<mcam::IImageBufferHeap>   mImageBufferHeap;

  // used for replaceStreamInfo()
  std::shared_ptr<IStreamInfoT>       mBackupStreamInfo;

  mutable std::mutex                  mBufPoolMutex;
  std::weak_ptr<IImageStreamBufferPoolT> const
                                      mBufPool;

 public:
  static auto magicName() -> char const* {return "HalImageStreamBuffer";}
  static auto castFrom(IStreamBuffer* pBase) -> HalImageStreamBuffer*;

 public:
        HalImageStreamBuffer(
            std::shared_ptr<IStreamInfoT> pStreamInfo,
            std::shared_ptr<IImageStreamBufferPoolT>const& pStreamBufPool,
            std::shared_ptr<mcam::IImageBufferHeap>const& pImageBufferHeap,
            std::shared_ptr<IUsersManager>const& pUsersManager);

 protected:
  auto  resetBuffer() -> void;
  auto  tryGetBufferPool() const -> std::shared_ptr<IImageStreamBufferPoolT>;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IStreamBuffer Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Attributes.
  auto  getMagicName() const -> char const* override { return magicName(); }
  auto  getMagicHandle() const -> void const* override {
          return reinterpret_cast<void const*>(this);
        }

 public:    // Operations.
  auto  toString() const -> std::string override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IImageStreamBuffer Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Attributes.
  auto  getStreamInfo() const
          -> std::shared_ptr<IStreamInfoT const> override {
          return  mStreamInfo;
        }

  auto  unlock(
          char const* szCallName,
          std::shared_ptr<mcam::IImageBufferHeap>const& buf) -> void override {
          onUnlock(szCallName, buf.get());
        }

  auto  tryReadLock(char const* szCallName, bool async)
          -> std::shared_ptr<mcam::IImageBufferHeap> override {
          auto buf = reinterpret_cast<IBufferT*>(onTryReadLock(szCallName,
              async));
          return (buf != nullptr) ? buf->getPtr() : nullptr;
        }

  auto  tryWriteLock(char const* szCallName)
          -> std::shared_ptr<mcam::IImageBufferHeap> override {
          auto buf = reinterpret_cast<IBufferT*>(onTryWriteLock(szCallName));
          return (buf != nullptr) ? buf->getPtr() : nullptr;
        }

  auto  releaseBuffer() -> void override;
  auto  replaceStreamInfo(std::shared_ptr<IStreamInfoT> pNewStreamInfo)
          -> void override;
};


/******************************************************************************
 *
 ******************************************************************************/
/**
 * An implementation of hal metadata stream buffer.
 */
class HalMetaStreamBuffer
    : public virtual IMetaStreamBuffer
    , public StreamBufferImp {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Definitions.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    using StreamBufferT = HalMetaStreamBuffer;
    using IStreamInfoT = IMetaStreamBuffer::IStreamInfoT;
    using IBufferT = IMetaStreamBuffer::IBufferT;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:                         // Data Members.
    std::shared_ptr<IStreamInfoT>   mStreamInfo;
    NSCam::IMetadata                mMetadata;  // IBufferT-derived object.
    bool                            mRepeating = false;

 public:    // Operations.
    static  auto    magicName() -> char const* {return "HalMetaStreamBuffer";}
    static  auto    castFrom(IStreamBuffer* pBase) -> HalMetaStreamBuffer*;

 public:
            HalMetaStreamBuffer(
                std::shared_ptr<IStreamInfoT> pStreamInfo,
                NSCam::IMetadata const* metadata = nullptr);

 protected:
    auto    resetBuffer() -> void;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IStreamBuffer Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Attributes.
    auto    getMagicName() const -> char const* override { return magicName(); }
    auto    getMagicHandle() const -> void const* override {
                return reinterpret_cast<void const*>(this);
            }

 public:    // Operations.
    auto    toString() const -> std::string override;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IMetaStreamBuffer Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:    // Attributes.
    auto    getStreamInfo() const
              -> std::shared_ptr<IStreamInfoT const> override {
                return  mStreamInfo;
            }

 public:    // Operations.
    auto    unlock(
                char const* szCallName,
                IBufferT* const& pBuffer) -> void override {
                onUnlock(szCallName, pBuffer);
            }

    auto    tryReadLock(
                char const* szCallName,
                bool async)
              -> IBufferT* override {
                return reinterpret_cast<IBufferT*>(
                        onTryReadLock(szCallName, async));
            }

    auto    tryWriteLock(char const* szCallName)
              -> IBufferT* override {
                return reinterpret_cast<IBufferT*>(
                        onTryWriteLock(szCallName));
            }

    auto    isRepeating() const -> bool override;
    auto    setRepeating(bool const repeating) -> void override;
};


/******************************************************************************
 *
 ******************************************************************************/
};      // namespace Utils
};      // namespace v3
};      // namespace NSCam
#endif  // PIPELINE_UTILS_STREAM_STREAMBUFFERS_H_

