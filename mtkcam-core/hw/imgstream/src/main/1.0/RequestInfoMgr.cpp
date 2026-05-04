/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "imgstream-RequestInfoMgr"

#include "hw/imgstream/src/main/1.0/RequestInfoMgr.h"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <list>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Trace.h"

namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
class RequestInfoMgrImpl : public IRequestInfoMgr {
 private:
  const EIGHTCC             mUserId;
  /**
   * This field indicates how many resources to allocate (e.g. V4L2_BUFFER_SIZE)
   */
  const size_t              mAllocSize = 0;

  mutable std::mutex        mInitLock;
  int                       mInitCount = 0;
  std::vector<RequestInfo>  mInitPool;

  std::condition_variable   mPoolCond;
  mutable std::mutex        mPoolLock;
  ResourceT                 mPool;

 public:
                RequestInfoMgrImpl(const EIGHTCC& userId, size_t size)
                  : mUserId(userId), mAllocSize(size) {}

 public:
  virtual bool init(OnCreatedT onCreated);
  virtual bool uninit();
  virtual auto acquire() -> ResourceT;
  virtual auto release(ResourceT& request) -> void;
  virtual void dumpState(NSCam::IPrinter* printer) const;
};

/******************************************************************************
 *
 ******************************************************************************/
auto
IRequestInfoMgr::make(const EIGHTCC& userId, size_t size)
    -> std::shared_ptr<IRequestInfoMgr> {
  return std::make_shared<RequestInfoMgrImpl>(userId, size);
}

/******************************************************************************
 *
 ******************************************************************************/
bool
RequestInfoMgrImpl::init(OnCreatedT onCreated) {
  IMGS_TRACE_NAME(I_INIT, "RequestInfoMgr::init");
  MY_LOGK("+ mInitCount:%d", mInitCount);

  TimeProfiler tpf;

  std::lock_guard<std::mutex> _InitLock(mInitLock);
  if (mInitCount++ > 0) {
    MY_LOGK("- mInitCount:%d", mInitCount);
    return true;
  }

  {
    std::lock_guard<std::mutex> _l(mPoolLock);

    MY_LOGF_IF(!mInitPool.empty(), "mInitPool.size:%zu != 0", mInitPool.size());
    MY_LOGF_IF(!mPool.empty(), "mPool.size:%zu != 0", mPool.size());

    mInitPool.resize(mAllocSize);
    for (size_t i = 0; i < mInitPool.size(); i++) {
      auto pResource = &mInitPool[i];
      mPool.push_back(pResource);
      if (onCreated) {
        onCreated(*pResource);
      }
    }
  }
  onCreated = nullptr;
  MY_LOGK("- mInitCount:%d InitPool:%zu (%s ns)",
          mInitCount, mInitPool.size(),
          std::to_string(tpf.elapsedTime()).c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
RequestInfoMgrImpl::uninit() {
  IMGS_TRACE_NAME(I_INIT, "RequestInfoMgr::uninit");
  MY_LOGK("+ mInitCount:%d", mInitCount);

  TimeProfiler tpf;

  std::lock_guard<std::mutex> _InitLock(mInitLock);
  MY_LOGF_IF(mInitCount == 0, "init and uninit are not paired");

  mInitCount--;
  if (mInitCount == 0) {
    std::lock_guard<std::mutex> _l(mPoolLock);
    mPool.clear();
    mInitPool.clear();
  }

  MY_LOGK("- mInitCount:%d (%s ns)",
          mInitCount,
          std::to_string(tpf.elapsedTime()).c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
RequestInfoMgrImpl::acquire() -> ResourceT {
  ResourceT result;
  {
    std::unique_lock<std::mutex> _l(mPoolLock);
    if (cc_unlikely(mPool.empty())) {
      MY_LOGW("%s: + wait for resource available - InitPool=%zu",
              mUserId.c_str(), mInitPool.size());
      mPoolCond.wait(_l, [&]{ return !mPool.empty(); });
      MY_LOGW("%s: - wait for resource available - InitPool=%zu",
              mUserId.c_str(), mInitPool.size());
    }

    result.splice(result.end(), mPool, mPool.begin());
  }
//    MY_LOGF_IF(result.empty() || !result.front(), "Bad result");
  return result;
}

/******************************************************************************
 *
 ******************************************************************************/
auto
RequestInfoMgrImpl::release(ResourceT& resource) -> void {
  MY_LOGF_IF(resource.size() != 1 || !resource.front(),
            "Bad argument, size=%zu", resource.size());
  size_t newQueueSize = 0;
  {
    std::unique_lock<std::mutex> _l(mPoolLock);
    mPool.splice(mPool.end(), resource);
    newQueueSize = mPool.size();
  }
  if (cc_unlikely(newQueueSize == 1)) {
    mPoolCond.notify_one();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void
RequestInfoMgrImpl::dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine("<<RequestInfoMgr>> InitCount=%d InitPool=%zu",
      mInitCount, mInitPool.size());
  {
    std::lock_guard<std::mutex> _l(mInitLock);
    if (!mInitPool.empty()) {
      for (auto const& requestInfo : mInitPool) {
        printer->printFormatLine("%s", ::toString(requestInfo).c_str());
      }
    }
  }
}

};  // namespace NSImgStream
};  // namespace NSCam
