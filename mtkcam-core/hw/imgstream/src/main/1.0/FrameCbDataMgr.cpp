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

#define LOG_TAG "imgstream-FrameCbDataMgr"

#include "hw/imgstream/src/main/1.0/FrameCbDataMgr.h"

#include <atomic>
#include <list>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/utils/debug/IPrinter.h"

#include "ImgS-Aee.h"
#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-LogTool.h"
#include "ImgS-MyLogs.h"
#include "ImgS-Properties.h"
#include "ImgS-swconfigs.h"
#include "ImgS-Trace.h"
#include "ObjectPool.h"

/******************************************************************************
 *
 ******************************************************************************/
#define WAIT_STATE_READY(_atomic_, _value_)   \
    while (_value_ != _atomic_.load(std::memory_order_acquire)) {}

#define CHANGE_STATE(_atomic_, _value_)       \
    _atomic_.store(_value_, std::memory_order_release)

/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
namespace NSFrameCbInfoMgr {


/******************************************************************************
 *
 ******************************************************************************/
union FrameKey {
  struct {
    uint32_t  index;
    uint32_t  requestFd;
  };
  uint64_t    u64;
};

enum {
  STATE_RELEASED_UPDATED_DONE = 0,
  STATE_ACQUIRED_UPDATED_DONE,
};

struct FrameCbData {
  /**
   * @var state     The state.
   */
  std::atomic_int32_t   state{0};

  /**
   * |  63 ~ 32  |   31 ~ 0   |
   * |   index   |  requestFd |
   */
  std::atomic_uint64_t  key{0};

  uint32_t              totalFrames = 0;
  EIGHTCC               userId;
  uint32_t              requestNo = 0;
  uint32_t              frameNo = 0;

  using PFN_FRAMECB_T = FrameParams::PFN_FRAMECB_T;
  PFN_FRAMECB_T         pfnCallback = nullptr;
  void*                 userCookie = nullptr;
};

static inline std::string toString(const FrameCbData& o) {
  std::ostringstream oss;
  FrameKey key;
  key.u64 = o.key.load(std::memory_order_relaxed);
  oss << "{"
      << " .state=" << o.state.load(std::memory_order_relaxed)
      << " .requestFd=" << key.requestFd
      << " .index=" << key.index;
  oss << ' ' << std::left << std::setw(8) << o.userId.c_str();
  oss << " .requestNo=" << o.requestNo
      << " .frameNo=" << o.frameNo;
  if (o.pfnCallback) {
    oss << " .pfnCallback=" << o.pfnCallback;
    oss << " .userCookie=" << o.userCookie;
  }
  oss << " }";
  return oss.str();
}


/******************************************************************************
 *
 ******************************************************************************/
using ObjectPool = Lockfree::ObjectPool;
using ObjectData = Lockfree::ObjectData;

static inline FrameCbData* mapToData(const ObjectData* obj) {
  return reinterpret_cast<FrameCbData*>(obj->data.get());
}


/******************************************************************************
 *
 ******************************************************************************/
class FrameCbDataMgrImpl : public IFrameCbDataMgr {
  friend class IFrameCbDataMgr;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Data Members.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  /**
   * property:
   *   "persist.vendor.camera.imgstream.IFrameCbDataMgr.loglevel"
   */
  int                         mLogLevel = 0;

 private:
  /**
   * This field indicates how many resources to allocate.
   */
  const size_t                mInitPoolSize;

 private:
  mutable std::mutex          mInitLock;
  int                         mInitCount = 0;
  std::shared_ptr<ObjectPool> mObjPool;

 private:
  std::atomic_uint32_t        mLastInUseIndex{0};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
                FrameCbDataMgrImpl();

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IFrameCbDataMgr Interfaces.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  virtual void  dumpState(NSCam::IPrinter* printer) const;
  virtual void  init();
  virtual void  deinit();

 public:
  virtual int   getInuseCount() const {
                  return mObjPool ? mObjPool->getInuseCount() : 0;
                }

 public:
  virtual void  add(RequestInfo* requestInfo, uint32_t index);
  virtual void  removeAndFireCallback(uint32_t requestFd, uint32_t index);
};


/******************************************************************************
 *
 ******************************************************************************/
void
FrameCbDataMgrImpl::
dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine(
      "<<IFrameCbDataMgr>> InitPoolSize=%zu",
      mInitPoolSize);

  auto pool = [this] {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    return mObjPool;
  }();
  if (pool) {
    int freePoolCount = pool->getFreeCount();
    auto nextFreeIndex = pool->getNextTryIndex();
    auto lastInUseIndex = mLastInUseIndex.load(std::memory_order_relaxed);
    printer->printFormatLine(
        "nextFreeIndex=%u(%u) lastInUseIndex=%u(%u) InUse Pool[%d=%d-%d]=",
        nextFreeIndex, pool->mapToPoolIndex(nextFreeIndex),
        lastInUseIndex, pool->mapToPoolIndex(lastInUseIndex),
        pool->getInuseCount(), pool->getTotalCount(), pool->getFreeCount());
    for (uint32_t i = 0; i < pool->getTotalCount(); i++) {
      const auto* obj = pool->at(i);
      if (0 == obj->useCount.load(std::memory_order_relaxed))
        continue;
      printer->printFormatLine("%s %s",
          toString(*obj).c_str(),
          toString(*mapToData(obj)).c_str());
    }
  }
}

/******************************************************************************
 *
 ******************************************************************************/
FrameCbDataMgrImpl::
FrameCbDataMgrImpl() :
    mLogLevel(imgs_property_get_int32(
        "persist.vendor.camera.imgstream.IFrameCbDataMgr.loglevel", 0)),
    mInitPoolSize(getSWConfigs().FRAME_CALLBACK_DATA_NUM) {
  // Validate it's a power of 2.
  MY_LOGF_IF((mInitPoolSize & (mInitPoolSize - 1)) != 0,
            "mInitPoolSize:%zu != a power of 2", mInitPoolSize);
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameCbDataMgrImpl::
init() {
  IMGS_TRACE_NAME(I_INIT, "FrameCbDataMgrImpl::init");
  MY_LOGK("+");
  CpuTimeProfiler ctpf;
  {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    if (mInitCount++ > 0) {
      goto lbExit;
    }

    mObjPool = std::make_shared<ObjectPool>(mInitPoolSize);
    MY_LOGF_IF(!mObjPool, "Bad Pool");
    for (uint32_t i = 0; i < mInitPoolSize; i++) {
      auto data = std::make_shared<FrameCbData>();
      MY_LOGF_IF(!data, "Bad FrameCbData");
      mObjPool->at(i)->data = data;
    }
  }
lbExit:
  MY_LOGK("- (cputime %s ns)",
          std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameCbDataMgrImpl::
deinit() {
  IMGS_TRACE_NAME(I_INIT, "FrameCbDataMgrImpl::deinit");
  MY_LOGK("+");

  CpuTimeProfiler ctpf;
  {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    MY_LOGF_IF(mInitCount == 0, "init and deinit are not paired");

    mInitCount--;
    if (mInitCount > 0) {
      goto lbExit;
    }

    if (getInuseCount() > 0) {
      auto logPrinter = LogPrinterE(__FUNCTION__);
      mInitLock.unlock();
      dumpState(&logPrinter);
      mInitLock.lock();
    }

    mObjPool.reset();
  }
lbExit:
  MY_LOGK("- (cputime %s ns)",
          std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameCbDataMgrImpl::
add(RequestInfo* requestInfo, uint32_t index) {
  auto pParams = requestInfo->pParams;

  auto* obj = mObjPool->acquireObject(1);
  auto* data = mapToData(obj);
  // [Order] Ensure data are released done.
  WAIT_STATE_READY(data->state, STATE_RELEASED_UPDATED_DONE);
  {
    data->key.store(
        FrameKey{ .index = index,
                  .requestFd = static_cast<uint32_t>(
                      requestInfo->request->getRequestFD()) }.u64,
        std::memory_order_relaxed);
    data->totalFrames = pParams->mvFrameParams.size();
    data->userId = requestInfo->userId;
    data->requestNo = pParams->mRequestNo;
    data->frameNo = pParams->mFrameNo;

    const auto& frameParams = pParams->mvFrameParams[index];
    data->pfnCallback = frameParams.mpfnCallback;
    data->userCookie  = frameParams.mpCookie;
  }
  CHANGE_STATE(data->state, STATE_ACQUIRED_UPDATED_DONE);
}

/******************************************************************************
 *
 ******************************************************************************/
void
FrameCbDataMgrImpl::
removeAndFireCallback(uint32_t requestFd, uint32_t index) {
  const auto& pool = mObjPool;
  uint64_t key = FrameKey{ .requestFd = requestFd, .index = index }.u64;
  uint32_t inUseIndex = mLastInUseIndex.load(std::memory_order_relaxed);

  uint32_t tryCount = 0;
  for (; tryCount < pool->getTotalCount(); tryCount++) {
    uint32_t poolIndex = pool->mapToPoolIndex(inUseIndex++);
    auto* obj = pool->at(poolIndex);
    auto* data = mapToData(obj);
    if (key != data->key.load(std::memory_order_relaxed) ||
      0 == obj->useCount.load(std::memory_order_relaxed)) {
      continue;
    }

    // [Order] Ensure data are acquired and updated done.
    WAIT_STATE_READY(data->state, STATE_ACQUIRED_UPDATED_DONE);
    mLastInUseIndex.store(inUseIndex, std::memory_order_relaxed);
    data->key.store(0, std::memory_order_relaxed);

    EIGHTCC userId = data->userId;
    uint32_t requestNo = data->requestNo;
    uint32_t frameNo = data->frameNo;

    void* userCookie = data->userCookie;
    auto pfnCallback = data->pfnCallback;
    data->pfnCallback = nullptr;

    CHANGE_STATE(data->state, STATE_RELEASED_UPDATED_DONE);
    pool->releaseObject(obj);

    {
      MY_LOGI_IF(cc_unlikely(mLogLevel >= 2),
          "Receive (requestFd:%d index:%d) and find it in userspace",
          requestFd, index);

      IMGS_TRACE_FMT_NAME(I_CB,
          "FCB|Imgsys MWFrame:%d MWReq:%d requestFd:%d user:%s",
          frameNo, requestNo, requestFd, userId.c_str());

      TimeProfiler tpf;
      pfnCallback(userCookie);
      auto durationNS = tpf.elapsedTime();
      if (cc_unlikely(durationNS >= CALLBACK_FRAME_TO_USER_TIMEOUT_NS)) {
        MY_LOGD("It takes %s ns to callback frame[%u] - "
                "frameNo:%d requestNo:%d requestFd:%d %s",
                std::to_string(durationNS).c_str(), index,
                frameNo, requestNo, requestFd,
                userId.c_str());
      }
      return;
    }
  }

  if (cc_unlikely(tryCount == pool->getTotalCount())) {
    MY_LOGE(
        "Receive (requestFd:%d index:%d) but cannot find it in userspace",
        requestFd, index);
    auto logPrinter = LogPrinterE("[removeAndFireCallback] ");
    dumpState(&logPrinter);
    return;
  }
}


};  // namespace NSFrameCbInfoMgr
};  // namespace NSImgStream
};  // namespace NSCam


/******************************************************************************
 *
 ******************************************************************************/
namespace NSCam {
namespace NSImgStream {
auto IFrameCbDataMgr::make() -> std::shared_ptr<IFrameCbDataMgr> {
  return std::make_shared<NSFrameCbInfoMgr::FrameCbDataMgrImpl>();
}
};  // namespace NSImgStream
};  // namespace NSCam

