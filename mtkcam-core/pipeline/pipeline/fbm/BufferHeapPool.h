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

#ifndef PIPELINE_PIPELINE_FBM_BUFFERHEAPPOOL_H_
#define PIPELINE_PIPELINE_FBM_BUFFERHEAPPOOL_H_

#include <condition_variable>
#include <functional>
#include <future>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <atomic>
//
#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"
#include "mtkcam-interfaces/pipeline/stream/IStreamInfo.h"

namespace NSCam::v3::pipeline {


/******************************************************************************
 *
 ******************************************************************************/
class BufferHeapPool {
 public:
  using AllocFuncT = std::function<std::shared_ptr<mcam::IImageBufferHeap>()>;

        BufferHeapPool(std::string poolName, AllocFuncT& allocateFunc);
        ~BufferHeapPool();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  /**
   * Try to acquire a buffer from the pool.
   *
   * @param[in] szCallerName: a null-terminated string for a caller name.
   *
   * @param[out] rpBuffer: a reference to a newly acquired buffer.
   *
   * @return 0 indicates success; non-zero indicates an error code.
   */
  auto  acquireFromPool(
          char const* szCallerName,
          std::shared_ptr<mcam::IImageBufferHeap>& rpBuffer) -> int;

  /**
   * Release a buffer to the pool.
   *
   * @param[in] szCallerName: a null-terminated string for a caller name.
   *
   * @param[in] pBuffer: a buffer to release.
   *
   * @return
   *      0 indicates success; non-zero indicates an error code.
   */
  auto  releaseToPool(
          char const* szCallerName,
          std::shared_ptr<mcam::IImageBufferHeap>&& pBuffer) -> int;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Interface.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  //// debug

  /**
   * Pool name.
   */
  auto  poolName() const -> char const*;

  /**
   * Dump information for debug.
   */
  auto  dumpPool() const -> void;

 public:
  //// set buffer source

  /**
   * allocate buffer for pool.
   *
   * @param[in] szCallerName: a null-terminated string for a caller name.
   *
   * @param[in] maxNumberOfBuffers: maximum number of buffers which can be
   *  allocated from this pool.
   *
   * @param[in] minNumberOfInitialCommittedBuffers: minimum number of buffers
   *  which are initially committed.
   *
   * @return 0 indicates success; non-zero indicates an error code.
   */
  auto  allocateBuffers(
          char const* szCallerName,
          size_t maxNumberOfBuffers,
          size_t minNumberOfInitialCommittedBuffers) -> int;

  /**
   * isPoolWaitForRelease returns true if the BufferHeapPool has been asked
   * to reduce pool size and the reduce counter (mNeedDecreaseMaxBuffer) has
   * not been reset.
   * User should invoke isPoolNeedRelease to get rNeedReleaseBufferNumber and
   * help BufferHeapPool reset mNeedDecreaseMaxBuffer.
   */
  auto  isPoolWaitForRelease() const -> bool;

  auto  isPoolNeedRelease(int32_t& rNeedReleaseBufferNumber) -> bool;

  auto  updateMaxBuffer(int32_t& rMaxBufferNumber) -> int;

  auto  getMaxBuffer(int32_t& rMaxBufferNumber) const -> int;

  auto  getAllocatedBuffer(int32_t& rAllocatedBufferNumber) const -> int;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Implementations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  auto  getBufferFromPool_l(
          char const* szCallerName,
          std::shared_ptr<mcam::IImageBufferHeap>& rpBuffer) -> int;

  auto  returnBufferToPool_l(
          char const* szCallerName,
          std::shared_ptr<mcam::IImageBufferHeap>&& rpBuffer) -> int;

  auto  updateBufferCount(int32_t rMaxBufferNumber) -> int;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  const int32_t                       mLogLevel;
  const std::string                   mPoolName;

 protected:
  AllocFuncT                          mAllocateFunc;

 protected:
  mutable std::mutex                  mPoolOpsLock;
  mutable std::mutex                  mAvailLock;
  mutable std::mutex                  mInUseLock;
  std::list<std::shared_ptr<mcam::IImageBufferHeap>>
                                      mAvailableBuf;
  std::list<std::shared_ptr<mcam::IImageBufferHeap>>
                                      mInUseBuf;

 protected:
  bool                                mbInited{false};
  bool                                mExit{false};
  std::atomic<int32_t>                mMaxBuffer{0};
  int32_t                             mMinBuffer{0};
  int32_t                             mConfiguredMaxBuffer{0};
  int32_t                             mNeedDecreaseMaxBuffer{0};
  std::vector<std::future<int32_t>>   mvFutures;
  std::condition_variable             mAvailableCond;

  // mUpdateConfigBufferLock: this mutex is used for:
  // 1) synchronize accesses to mConfiguredMaxBuffer
  // 2) synchronize accesses to mNeedDecreaseMaxBuffer
  // 3) for condition variable mUpdateCond
  mutable std::mutex                  mUpdateConfigBufferLock;
  std::condition_variable             mUpdateCond;
};

/******************************************************************************
 *
 ******************************************************************************/
};      // namespace NSCam::v3::pipeline
#endif  // PIPELINE_PIPELINE_FBM_BUFFERHEAPPOOL_H_

