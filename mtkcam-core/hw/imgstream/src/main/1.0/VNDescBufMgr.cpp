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

#define LOG_TAG "imgstream-VNDescBufMgr"

#include "hw/imgstream/src/main/1.0/VNDescBufMgr.h"

#include <mtk_header_desc.h>

#include <array>
#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include "mtkcam-interfaces/utils/imgbuf/IImageBuffer.h"

#include "ImgS-Compiler.h"
#include "ImgS-Logs.h"
#include "ImgS-MyLogs.h"
#include "ImgS-swconfigs.h"
#include "ImgS-Trace.h"

/******************************************************************************
 *
 ******************************************************************************/
template <class T, class U>
constexpr T ALIGN(T x, U n) { return ((x + (n-1)) & ~(n-1)); }
#define ALIGN4(x)   ALIGN(x, 4)

/******************************************************************************
 *
 ******************************************************************************/
static inline std::string toString(mcam::IImageBufferHeap* heap) {
  if (!heap)
    return "N/A";

  std::ostringstream oss;
  oss << '{';
  oss << " .fd=" << heap->getHeapID(0)
      << " .va=" << reinterpret_cast<void*>(heap->getBufVA(0))
      << " .size=" << heap->getBufSizeInBytes(0);
  oss << " }";
  return oss.str();
}


namespace NSCam {
namespace NSImgStream {

/******************************************************************************
 *
 ******************************************************************************/
static std::shared_ptr<mcam::IImageBufferHeap>
allocateAndLockHeap(size_t heapSize) {
  mcam::IImageBufferAllocator::ImgParam param(
      NSCam::eImgFmt_BLOB,
      NSCam::MSize(heapSize, 1),
      mcam::eBUFFER_USAGE_SW_MASK);

  auto heap =
      mcam::IImageBufferHeapFactory::create(
          "ImgStream", "descbuf", param, true);
  MY_LOGF_IF(!heap, "IImageBufferHeapFactory::create() failed. heapSize=%zu",
            heapSize);
  MY_LOGF_IF(heap->getBufSizeInBytes(0) < heapSize,
            "Allocated heap size=%zu < %zu",
            heap->getBufSizeInBytes(0), heapSize);

  heap->lockBuf("ImgStream", mcam::eBUFFER_USAGE_SW_MASK);

  void* va = reinterpret_cast<void*>(heap->getBufVA(0));
  memset(va, 0x0, heap->getBufSizeInBytes(0));

  return heap;
}

static void
unlockAndFreeHeap(std::shared_ptr<mcam::IImageBufferHeap>& heap) {
  heap->unlockBuf("ImgStream");
  heap = nullptr;
}

/******************************************************************************
 *
 ******************************************************************************/
class VNDescBufMgr : public IVNDescBufMgr {
 private:
  const std::string         mName;
  const uint32_t            mV4L2ModeSel = 0;
  const uint32_t            mMemoryMode = 0;

 private:
  const size_t              mBufCount = 0;
  const size_t              mPerBufSizeInBytes = 0;
  const size_t              mHeapSizeInBytes = 0;

 private:
  mutable std::mutex        mInitLock;
  int                       mInitCount = 0;

 private:
  std::condition_variable   mPoolCond;
  mutable std::mutex        mPoolLock;
  std::list<VNDescBuf>      mPool;

  std::shared_ptr<mcam::IImageBufferHeap>
                            mImgBufHeap;

 public:
                VNDescBufMgr(
                    const std::string& name,
                    uint32_t v4l2Mode,
                    uint32_t memMode) :
                    mName(name),
                    mV4L2ModeSel(v4l2Mode),
                    mMemoryMode(memMode),
                    mBufCount(reportBufCount()),
                    mPerBufSizeInBytes(reportPerBufSize()),
                    mHeapSizeInBytes(mBufCount * mPerBufSizeInBytes) {
                }

 private:
  size_t        reportBufCount() const;
  size_t        reportPerBufSize() const;
  std::string   toString() const;

 public:
  virtual bool  init(NotifyFdT onOpeningFd);
  virtual void  uninit(NotifyFdT onClosingFd);
  virtual auto  acquire() -> std::list<ResourceT>;
  virtual void  release(std::list<ResourceT>&);
  virtual void  dumpState(NSCam::IPrinter* printer) const;
};

/******************************************************************************
 *
 ******************************************************************************/
auto
IVNDescBufMgr::make(
    const std::string& name,
    uint32_t v4l2Mode,
    uint32_t memMode)
    -> std::shared_ptr<IVNDescBufMgr> {
  return std::make_shared<VNDescBufMgr>(name, v4l2Mode, memMode);
}

/******************************************************************************
 *
 ******************************************************************************/
size_t
VNDescBufMgr::reportBufCount() const {
  switch (mV4L2ModeSel) {
    case V4L2_MODE_DESC: {
      return getSWConfigs().VN_DESC_NUM;
    }
    case V4L2_MODE_SINGLE_DEVICE: {
      return getSWConfigs().VN_SIGDEV_NUM;
    }
    default: break;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
size_t
VNDescBufMgr::reportPerBufSize() const {
  MY_LOGF_IF(mMemoryMode >= MEMORY_MODE_MAX);
  switch (mV4L2ModeSel) {
    case V4L2_MODE_DESC: {
      static const size_t kPerBufSizes[MEMORY_MODE_MAX] = {
        [MEMORY_MODE_NORMAL] = ALIGN4(sizeof(struct header_desc_norm)),
        [MEMORY_MODE_SMVR]   = ALIGN4(sizeof(struct header_desc)),
      };
      return kPerBufSizes[mMemoryMode];
    }
    case V4L2_MODE_SINGLE_DEVICE: {
      static const size_t kPerBufSizes[MEMORY_MODE_MAX] = {
        [MEMORY_MODE_NORMAL] = ALIGN4(sizeof(struct singlenode_desc_norm)),
        [MEMORY_MODE_SMVR]   = ALIGN4(sizeof(struct singlenode_desc)),
      };
      return kPerBufSizes[mMemoryMode];
    }
    default: break;
  }
  return 0;
}

/******************************************************************************
 *
 ******************************************************************************/
bool
VNDescBufMgr::init(NotifyFdT onOpeningFd) {
  IMGS_TRACE_NAME(I_INIT, "VNDescBufMgr::init");
  MY_LOGK("+ %s", toString().c_str());
  TimeProfiler ctpf(true);
  {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    if (mInitCount++ > 0) {
      goto lbExit;
    }

    {
      std::lock_guard<std::mutex> _l(mPoolLock);

      MY_LOGF_IF(!!mImgBufHeap, "Expected: mImgBufHeap == nullptr");
      mImgBufHeap = allocateAndLockHeap(mHeapSizeInBytes);
      MY_LOGF_IF(!mImgBufHeap, "Expected: mImgBufHeap != nullptr");

      const int       heapFd = mImgBufHeap->getHeapID(0);
      const uint64_t  baseVa = static_cast<uint64_t>(mImgBufHeap->getBufVA(0));
      const size_t    heapSize = mImgBufHeap->getBufSizeInBytes(0);
      if (onOpeningFd) {
        onOpeningFd(heapFd);
        onOpeningFd = nullptr;
      }

      uint64_t bufVa = baseVa;
      mPool.resize(mBufCount);
      for (auto& buf : mPool) {
        buf.fd = heapFd;
        buf.offset = (bufVa - baseVa);
        buf.bufsize = mPerBufSizeInBytes;
        buf.bufva = bufVa;
        bufVa += buf.bufsize;
      }
    }
  }
lbExit:
  MY_LOGK("- %s InitCount:%d->%d (cputime %s ns)",
          toString().c_str(), (mInitCount - 1), mInitCount,
          std::to_string(ctpf.elapsedTime()).c_str());
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void
VNDescBufMgr::uninit(NotifyFdT onClosingFd) {
  IMGS_TRACE_NAME(I_INIT, "VNDescBufMgr::uninit");
  MY_LOGK("+ %s", toString().c_str());
  TimeProfiler ctpf(true);
  {
    std::lock_guard<std::mutex> _InitLock(mInitLock);
    MY_LOGF_IF(mInitCount == 0, "init and uninit are not paired");

    mInitCount--;
    if (mInitCount > 0) {
      goto lbExit;
    }

    {
      std::lock_guard<std::mutex> _l(mPoolLock);
      if (onClosingFd) {
        onClosingFd(mImgBufHeap->getHeapID(0));
        onClosingFd = nullptr;
      }
      unlockAndFreeHeap(mImgBufHeap);
      mPool.clear();
    }
  }
lbExit:
  MY_LOGK("- %s InitCount:%d->%d (cputime %s ns)",
          toString().c_str(), (mInitCount + 1), mInitCount,
          std::to_string(ctpf.elapsedTime()).c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
auto
VNDescBufMgr::acquire() -> std::list<ResourceT> {
  std::list<ResourceT> temp;
  do {
    std::unique_lock<std::mutex> _l(mPoolLock);
    if (cc_unlikely(mPool.empty())) {
      MY_LOGW("wait for resource available");
      mPoolCond.wait(_l, [&]{ return !mPool.empty(); });
    }
    temp.splice(temp.end(), mPool, mPool.begin());
  } while (temp.empty());
  MY_LOGF_IF(temp.empty(), "Empty resource to acquire");
  return temp;
}

/******************************************************************************
 *
 ******************************************************************************/
void
VNDescBufMgr::release(std::list<ResourceT>& list) {
  MY_LOGF_IF(list.empty(), "Empty resources to release");
  size_t newQueueSize = 0;
  {
    std::unique_lock<std::mutex> _l(mPoolLock);
    mPool.splice(mPool.end(), list);
    newQueueSize = mPool.size();
  }
  if (cc_unlikely(newQueueSize == 1)) {
    mPoolCond.notify_one();
  }
}

/******************************************************************************
 *
 ******************************************************************************/
auto
VNDescBufMgr::toString() const -> std::string {
  auto [heap, freeCount] = [this]() {
    std::lock_guard<std::mutex> _l(mPoolLock);
    return std::pair{mImgBufHeap, mPool.size()};
  }();

  std::ostringstream oss;
  oss << mName;
  oss << " memMode=" << mMemoryMode
//      << " v4l2=" << mV4L2ModeSel
      << " InitCount=" << mInitCount;
  oss << " heap=" << ::toString(heap.get());
  oss << " #free=" << freeCount;
  oss << ' ' << mBufCount << 'x' << mPerBufSizeInBytes
      << '=' << mHeapSizeInBytes;
  return oss.str();
}

/******************************************************************************
 *
 ******************************************************************************/
void
VNDescBufMgr::dumpState(NSCam::IPrinter* printer) const {
  printer->printFormatLine("<<VNDescBufMgr>> %s", toString().c_str());
}

};  // namespace NSImgStream
};  // namespace NSCam
