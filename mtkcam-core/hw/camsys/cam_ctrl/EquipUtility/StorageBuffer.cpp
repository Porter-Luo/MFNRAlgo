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

#define LOG_TAG "MtkCam/CamCtrl"

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "../../../../hw/camsys/cam_ctrl/DataContext/StreamJob.h"
#include "../../../../hw/camsys/cam_ctrl/EquipUtility/StorageBuffer.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// StorageBuffer::Subscriber
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
StorageBuffer::Subscriber::Subscriber(
    std::shared_ptr<StorageBuffer> const& rspStorageBuf,
    size_t const& rSizeOfType)
    : mFirstAddr(0x0),
      mFirstFd(-1),
      mFirstOffset(0),
      mSizeOfBuf(0),
      mSizeOfType(rSizeOfType),
      mspStorageBuf(rspStorageBuf) {
  L_if(mspStorageBuf) mspStorageBuf->acquireBuf(mSub);
  L_if(mSub) setup();
  // SHOW_LOG_INFO;
  LL3("[SUB_BUF] CTOR(x%" PRIxPTR ") ID(%d) size(B:%zu/T:%zu)", mFirstAddr,
      mBufId, mSizeOfBuf, mSizeOfType);
}

/******************************************************************************
 *
 ******************************************************************************/
StorageBuffer::Subscriber::~Subscriber(void) {
  LL3("[SUB_BUF] DTOR(x%" PRIxPTR ") ID(%d)", mFirstAddr, mBufId);
  if (mspStorageBuf && mFirstAddr != 0)
    mspStorageBuf->releaseBuf(mFirstAddr);
}

/******************************************************************************
 *
 ******************************************************************************/
void StorageBuffer::Subscriber::setup(void) {
  // info only use first buffer's plane[0]
  if (mspStorageBuf && getSubSize() > 0) {
    for (int i = 0; i < getSubSize(); i++) {
      std::shared_ptr<CamImgBuf> imgBuf = getImgBuf(i);
      if (imgBuf) {
        mLog = mspStorageBuf->mLog;
        mBufId = mspStorageBuf->mBufId;
        mFirstAddr = (intptr_t)(imgBuf->getBufVA(0));
        mFirstFd = (imgBuf->getFD(0));
        mFirstOffset = (imgBuf->getBufOffsetInBytes(0));
        mSizeOfBuf = (imgBuf->getBufSizeInBytes(0));
        break;
      }
    }
    U_if(mspStorageBuf->mspMonitor) mTimerEn = true;
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void StorageBuffer::Subscriber::doTimerOn(uint64_t const& rNum,
                                          uint64_t const& rAttr,
                                          uint64_t const& rInfo) {
  std::lock_guard lock(mTimerMtx);
  mspTimer.reset();
  if (mTimerEn && mspStorageBuf && mspStorageBuf->mspMonitor)
    mspTimer = mspStorageBuf->mspMonitor->createTimer(
        rNum, (EXE_ATTR_TYPE_BUF | rAttr | (mBufId & EXE_ATTR_ID_BIT)), rInfo);
}

/******************************************************************************
 *
 ******************************************************************************/
void StorageBuffer::Subscriber::doTimerOff(void) {
  std::lock_guard lock(mTimerMtx);
  mspTimer.reset();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// StorageBuffer
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
StorageBuffer::StorageBuffer(LogInfo const& rLog,
                             uint32_t const& rBufId,
                             uint32_t const& rSecType,
                             uint32_t const& rChunkSize,
                             uint32_t const& rHeapSize,
                             camcoordinator::ExposureBufferType const&
                              rExpBufType)
    : mLog(rLog),
      mBufId(rBufId),
      mSecType(rSecType),
      mSizeOfType(0),
      mAmount(0),
      mState((uint32_t)(StorageBuffer::STATE_INVAILD)),
      mspCreationThread(nullptr),
      mChunkSize(rChunkSize),
      mHeapSize(rHeapSize),
      mExpBufType(rExpBufType),
      mTaskType(NSCam::CTM::kTypePriorityDefault),
      mpCtmQueue(nullptr) {
  mpCtmQueue = NSCam::CTM::CentralTaskMgr::createQueue(
    NSCam::CTM::CentralTaskMgr::QueueParam(
      std::string("StorageBuffer::create"), NSCam::CTM::kGlobalConcurrent));
  U_if(!mpCtmQueue) {
    MY_LOGF("[Assert] (!mpCtmQueue) NULL");
    return;
  }
  SHOW_LOG_INFO;
  LL1("[CamBuf] ID(%d) sec(%d)", mBufId, mSecType);
}

/******************************************************************************
 *
 ******************************************************************************/
StorageBuffer::~StorageBuffer(void) {
  destroy();
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t StorageBuffer::create(
    int32_t const& amount,
    std::shared_ptr<AlterableThread> const& rspCreationThread) {
  {
    LL1("[CamBuf] ID(%d) amount(%d) UsedBuf(%zu) FreeBuf(%zu)", mBufId, amount,
        getUsedSize(), getFreeSize());
  }
#if 1  // destroy previous storage before create new storage
  if (mAmount > 0)
    destroy();
#endif
  std::lock_guard<std::mutex> _l(mStateLock);
  U_if(mState == StorageBuffer::STATE_ACTIVE) return mAmount;
  mState = StorageBuffer::STATE_ACTIVE;
  mspCreationThread.reset();  // always reset first
  if (rspCreationThread) {
    mspCreationThread = rspCreationThread;
    L_if(mspCreationThread) {
      char name[256] = {0};
      U_if(0 > snprintf(name, sizeof(name), "CamCtrl_BufId%02d", mBufId)) {
        MY_LOGW("snprintf failed");
      }
      mspCreationThread->cfgName(name);
      mspCreationThread->cfgLog(mLog);
      mspCreationThread->cfgExecution(
          std::static_pointer_cast<AlterableThread::Execution>(
              shared_from_this()));
    }
  }
  //

  mAmount = amount;
  if (mAmount == 0) {
    mSizeOfType = 0;
    return 0;
  }
  configure();  // for individual buffer type
  if (ExeMonitor::isEn(mLog)) {
    char str[64] = {0};
    U_if(0 > snprintf(str, sizeof(str), "CamBuf%02d:%02d", mBufId, mAmount)) {
      MY_LOGW("snprintf failed");
    }
    mspMonitor = std::make_shared<ExeMonitor>(mLog, str);
  }
  //
  {
    std::lock_guard<std::mutex> _lu(mStorageBufLock);
    mvUsedBuf.clear();
  }
  {
    std::lock_guard<std::mutex> _lf(mStorageBufLock);
    mvFreeBuf.reserve(mAmount);
  }
  if (mspCreationThread) {       // build buffer in the parallel thread
    mspCreationThread->start();  // call start() no-matter enter() or not
  } else {                       // synchronous, build buffer directly
    CTM::CentralTaskMgr::asyncPost(mpCtmQueue, mTaskType, [=](){
      handleBuild();
    });
  }
  return mAmount;
}

/******************************************************************************
 *
 ******************************************************************************/
int32_t StorageBuffer::destroy(void) {
  std::lock_guard<std::mutex> _ld(mDestroyLock);
  {
    std::unique_lock<std::mutex> _l(mStorageBufLock);
    mStorageCond.wait(_l, [&]{
      LL1("[CamBuf] ID(%d) wait buf create done. FreeBuf(%zu) mAmount(%d)",
          mBufId, mvFreeBuf.size(), mAmount);
      return mvFreeBuf.size() == mAmount;});
  }
  {
    LL1("[CamBuf] ID(%d) UsedBuf(%zu) FreeBuf(%zu)", mBufId, getUsedSize(),
        getFreeSize());
  }
  int32_t ret = mAmount;
  CAM_TRACE_F_BEGIN(LOG_LV1, "StorageBuffer::destroy", mBufId);
  {
    std::lock_guard<std::mutex> _ls(mStateLock);
    mState = StorageBuffer::STATE_INACTIVE;
    CAM_TRACE_F_BEGIN(LOG_LV2, "StorageBuffer::join", mBufId);
    if (mspCreationThread)
      mspCreationThread->exit();  // call exit() directly without stop() first
    mspCreationThread.reset();
    CAM_TRACE_F_END();
  }
  std::lock_guard<std::mutex> _l(mStateLock);
  U_if(mState == StorageBuffer::STATE_INVAILD) return ret;
  mState = StorageBuffer::STATE_INVAILD;
  {  // make sure acquireBuf() done
    std::lock_guard<std::mutex> _la(mAcquiringLock);
  }
  {  // make sure releaseBuf() done
    std::lock_guard<std::mutex> _lr(mReleasingLock);
  }
  if (!waitForRecycling()) {
    MY_LOGA(false, "StorageBuffer[%d]::destroy NO-Recycling", mBufId);
    return 0;
  }
  if (mIsBuilt.load(std::memory_order_acquire)) {
    std::shared_ptr<SubStorage> sub = nullptr;
    int32_t delCnt = 0;
    while (delCnt < mAmount) {
      LL3("delCnt:%d / total:%d", delCnt, mAmount);
      {
        std::lock_guard<std::mutex> _l(mStorageBufLock);
        if (!mvFreeBuf.empty()) {
          sub.reset();
          sub = mvFreeBuf.back();
          for (uint32_t i = 0; i < sub->getSize(); ++i) {
            std::shared_ptr<CamImgBuf> imgBuf = sub->getImgBuf(i);
            U_if(imgBuf && !imgBuf->unlockBuf(imgBuf->getMagicName())) {
              LL0("CANNOT unlock ImageBuffer[%s]", imgBuf->getMagicName());
            }
          }
          mvFreeBuf.pop_back();
          ret = ++delCnt;
        }
      }
    }
  }
  {
    LL1("[CamBuf] END UsedBuf(%zu) FreeBuf(%zu)", getUsedSize(), getFreeSize());
  }
  mAmount = 0;
  mSizeOfType = 0;
  CAM_TRACE_F_END();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
bool StorageBuffer::execution(void) {
  handleBuild();
  return false;  // false: to exit
}

/******************************************************************************
 *
 ******************************************************************************/
bool StorageBuffer::acquireBuf(std::shared_ptr<SubStorage>& rSub) {
  CAM_TRACE_F_BEGIN(LOG_LV2, "acquireBuf", (mBufId));
  LL3("[CamBuf][SUB_BUF] ID(%d)", mBufId);
  std::lock_guard<std::mutex> _l(mAcquiringLock);
  auto is_active = [&](void) -> bool {
    std::lock_guard<std::mutex> _l(mStateLock);
    return (mState == StorageBuffer::STATE_ACTIVE);
  };
  U_if(!is_active()) return false;
  if (!waitForAvailable()) {
    MY_LOGA(false, "StorageBuffer[%d]::acquire NO-Available", mBufId);
    return false;
  }
  U_if(!is_active()) return false;
  {
    std::lock_guard<std::mutex> _l(mStorageBufLock);
    U_if(mvFreeBuf.empty()) {
      LL0("No Available Buffer");
      return false;
    }
    rSub.reset();
    rSub = mvFreeBuf.back();
    mvFreeBuf.pop_back();
  }
  {
    std::lock_guard<std::mutex> _l(mStorageBufLock);
    for (int i = 0; i < rSub->getSize(); i++) {
      std::shared_ptr<CamImgBuf> imgBuf = rSub->getImgBuf(i);
      if (imgBuf) {
        mvUsedBuf.emplace((intptr_t)(imgBuf->getBufVA(0)), rSub);
        break;
      }
    }
  }
  {
    LL3("[CamBuf][SUB_BUF] END ID(%d) UsedBuf(%zu) FreeBuf(%zu)", mBufId,
        getUsedSize(), getFreeSize());
  }
  CAM_TRACE_F_END();
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool StorageBuffer::releaseBuf(intptr_t const& key) {
  CAM_TRACE_F_BEGIN(LOG_LV2, "releaseBuf", (mBufId));
  LL3("[CamBuf][SUB_BUF] release-addr [x%" PRIxPTR "] ID(%d)",
      ((intptr_t)(key)), mBufId);
  std::lock_guard<std::mutex> _l(mReleasingLock);
  std::shared_ptr<SubStorage> sub = nullptr;
  {
    std::lock_guard<std::mutex> _l(mStorageBufLock);
    auto it = mvUsedBuf.find(key);
    if (it == mvUsedBuf.end()) {  // unlikely
      return false;
    } else {
      sub.reset();
      sub = it->second;
      mvUsedBuf.erase(it);
    }
  }
  {
    std::lock_guard<std::mutex> _l(mStorageBufLock);
    mvFreeBuf.emplace_back(sub);
  }
  mStorageCond.notify_all();
  {
    LL3("[CamBuf][SUB_BUF] release-addr END ID(%d) UsedBuf(%zu) FreeBuf(%zu)",
        mBufId, getUsedSize(), getFreeSize());
  }
  CAM_TRACE_F_END();
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void StorageBuffer::handleBuild(void) {
  mIsBuilt.store(true, std::memory_order_release);
  build();
}

/******************************************************************************
 *
 ******************************************************************************/
void StorageBuffer::build(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "BufferBuild", mBufId);
  std::shared_ptr<CamImgBuf> spImgBuf = nullptr;
  for (int32_t i = 0; i < mAmount; i++) {
    auto sub = std::make_shared<SubStorage>();
    spImgBuf.reset();
    {
      char str[256] = {0};
      uint32_t format = (uint32_t)(NSCam::eImgFmt_BLOB);
      uint64_t usage =
          (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
           mcam::eBUFFER_USAGE_SW_READ_OFTEN |
           mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);  // [TODO] check usage
      MSize size(mSizeOfType, 1);
      int32_t s0 = mSizeOfType;
      int32_t s1 = 0;
      int32_t s2 = 0;
      bool isUFBC =
            ((uint32_t)(NSCam::eImgFmt_UFBC_BAYER8) <= mCfgOfType.mFormat &&
             mCfgOfType.mFormat <= (uint32_t)(NSCam::eImgFmt_UFBC_BAYER14));
      if (mSizeOfType == 0) {  // it's not usually, use mCfgOfType to replace
        format = mCfgOfType.mFormat;
        usage = mCfgOfType.mUsage;
        size.w = mCfgOfType.mW;
        size.h = mCfgOfType.mH;
        s0 = mCfgOfType.mS0;
        s1 = mCfgOfType.mS1;
        s2 = mCfgOfType.mS2;
      }
      if (mBufId == CAM_BUF_RAWI || mBufId == CAM_BUF_IMGO) {  // RAWI use blob
        format = (uint32_t)(NSCam::eImgFmt_BLOB);
        if (isUFBC) {
          size_t imgSize = NSCam::Utils::Format::queryUFBCImageSize(
                           mCfgOfType.mFormat, mCfgOfType.mW, mCfgOfType.mH);
          size.w = imgSize * mChunkSize;
        } else {
          size.w = mCfgOfType.mS0 * mCfgOfType.mH * mChunkSize;
        }
        size.h = 1;
      }
      U_if(0 > snprintf(str, sizeof(str),
                        "CAMSYS[x%X]:Size%dx%d:Stride%d.%d.%d:Sn%d", format,
                        size.w, size.h, s0, s1, s2, i) ||
           (format == (uint32_t)(eImgFmt_UNKNOWN)) || (!size)) {
        MY_LOGA(false, "fmt(x%x) sz(%dx%d)", format, size.w, size.h);
        return;
      }
      mcam::IImageBufferAllocator::ImgParam imgParam(format, size, usage);
      imgParam.secType = (SecType)mSecType;
      if (s0 > 0)
        imgParam.strideInByte[0] = s0;  // use specific stride
      if (s1 > 0)
        imgParam.strideInByte[1] = s1;  // use specific stride
      if (s2 > 0)
        imgParam.strideInByte[2] = s2;  // use specific stride
      for (auto j = 0; j < mHeapSize; j++) {
        if (mBufId == CAM_BUF_IMGO) {
          switch (mExpBufType) {
            case camcoordinator::ExposureBufferType::NOT_SETTING:
            case camcoordinator::ExposureBufferType::ExposureBuffer_ALL:
              break;
            case camcoordinator::ExposureBufferType::ExposureBuffer_ONLY_SE:
              // multi-fd 2/3 exp bypass NE, ME buffer create
              if ((mHeapSize == 2 && j == 0) ||
                  (mHeapSize == 3 && (j == 0 || j == 1))) {
                spImgBuf.reset();
                sub->push_back(spImgBuf);
                continue;
              }
              break;
            default:
              break;
          }
        }
        CAM_TRACE_F_BEGIN(LOG_LV2, "ImgBufHeap_create_lock", (i));
        std::shared_ptr<mcam::IImageBufferHeap> spHeap =
            mcam::IImageBufferHeapFactory::create(
              "CamCtrl", ENUM_BUF_STR[mBufId], imgParam, true);
        U_if(spHeap.get() == nullptr) {
          LL0("CANNOT create ImageBufferHeap[%s]", str);
          return;
        }
        //
        if (mBufId == CAM_BUF_RAWI || mBufId == CAM_BUF_IMGO) {
          ImageBufferInfo info;
          info.imgFormat = mCfgOfType.mFormat;
          info.imgWidth = mCfgOfType.mW;
          info.imgHeight = mCfgOfType.mH;
          info.count = mChunkSize;
          info.bufPlanes.count = 1;
          info.bufPlanes.planes[0].sizeInBytes =
              mCfgOfType.mS0 * info.imgHeight;
          info.bufPlanes.planes[0].rowStrideInBytes = mCfgOfType.mS0;
          info.bufStep = info.bufPlanes.planes[0].sizeInBytes;
          auto vImageBuffers =
              spHeap->createImageBuffers_FromBlobHeap(info, LOG_TAG, MTRUE);
          for (auto k = 0; k < vImageBuffers.size(); k++) {
            U_if(vImageBuffers[k].get() == nullptr) {
              LL0("CANNOT create ImageBuffer[%s]", str);
              return;
            }
            U_if(!(vImageBuffers[k]->lockBuf(str, usage))) {
              LL0("CANNOT lock ImageBuffer[%s] usage(x%" PRIx64 ")",
                  vImageBuffers[k]->getMagicName(), usage);
              return;
            }
            spImgBuf.reset();
            spImgBuf = vImageBuffers[k];
            if (mBufId == CAM_BUF_IMGO)
              spImgBuf->setColorArrangement(mCfgOfType.mColorArrangement);
            sub->push_back(spImgBuf);
          }
        } else {
          spImgBuf = spHeap->createImageBuffer();
          U_if(spImgBuf.get() == nullptr) {
            LL0("CANNOT create ImageBuffer[%s]", str);
            return;
          }
          U_if(!(spImgBuf->lockBuf(str, usage))) {
            LL0("CANNOT lock ImageBuffer[%s] usage(x%" PRIx64 ")",
                spImgBuf->getMagicName(), usage);
            return;
          }
          sub->push_back(spImgBuf);
        }
        CAM_TRACE_F_END();
      }
    }
    if (sub.get()) {
      {
        std::lock_guard<std::mutex> _l(mStorageBufLock);
        mvFreeBuf.emplace_back(sub);
      }
      mStorageCond.notify_all();
    }
  }
  {
    LL1("[CamBuf] UsedBuf(%zu) FreeBuf(%zu)", getUsedSize(), getFreeSize());
  }
  CAM_TRACE_F_END();
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
bool StorageBuffer::waitForAvailable(void) {
  bool res = false;
  CAM_TRACE_F_BEGIN(LOG_LV2, "waitForAvailable", (mBufId));
  res = waiting(__FUNCTION__, 2000, 55000, [&](void) {
    LL2("[CamBuf] wait UsedBuf(%zu) FreeBuf(%zu)", mvUsedBuf.size(),
        mvFreeBuf.size());  // mFreeLock.lock() in waiting()
    return (!mvFreeBuf.empty());
  });
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
bool StorageBuffer::waitForRecycling(void) {
  bool res = false;
  CAM_TRACE_F_BEGIN(LOG_LV2, "waitForRecycling", (mBufId));
  res = waiting(__FUNCTION__, 1500, 25000, [&](void) {
    LL0("[CamBuf] wait UsedBuf(%zu) FreeBuf(%zu)", mvUsedBuf.size(),
        mvFreeBuf.size());  // mUsedLock.lock() in waiting()
    return (mvUsedBuf.empty());
  });
  CAM_TRACE_F_END();
  return res;
}

/******************************************************************************
 *
 ******************************************************************************/
bool StorageBuffer::waiting(char const* caller,
                            uint32_t enTimerCnt,
                            uint32_t genTimeoutMs,
                            std::function<bool(void)> predication) {
  int32_t waiting = 1;
  const int32_t inv_ms = kWaitInv;
  const int32_t cnt_max = kWaitTimeoutCnt;
  const int32_t cnt_set = enTimerCnt;
  [[maybe_unused]] const uint32_t gen_TimeoutMs = genTimeoutMs;
  bool en = false;  // timer enabled // timeout setup ready
  Utils::ULog::ULogTimeBombHandle generalTb = nullptr;
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
  if (gen_TimeoutMs > 0) {
    char key[256] = {0};
    U_if(0 > snprintf(key, sizeof(key), "PipelineNode=P1Node (%sBuf%d)",
      caller, mBufId)) {
      MY_LOGW("snprintf failed");
    }
    generalTb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        Utils::ULog::MOD_P1_NODE, key, 1000, gen_TimeoutMs, gen_TimeoutMs,
        "%s:BufId=%d", caller, mBufId);
  }
#endif
  {
    std::unique_lock<std::mutex> _l(mStorageBufLock);
    while (waiting > 0 && waiting < cnt_max) {
      if (predication())  // likely
        waiting = 0;
      else
        ++waiting;
      U_if(waiting) {
        LL1("[%s][%s]=%d cnt:%d*%dms", caller, ENUM_BUF_STR[mBufId],
            mAmount, waiting, inv_ms);
        for (auto it_s = mvUsedBuf.begin(); it_s != mvUsedBuf.end(); it_s++) {
          LL1("[" JID_STR "]:%s", JID_NUM((it_s->second)->getStreamJobId()),
              ENUM_STATE_STR[(it_s->second)->getBufStage()]);
        }
        mStorageCond.wait_for(_l, std::chrono::milliseconds(inv_ms),
            predication);
      }
#if MTKCAM_CAMCTRL_LOG_LEVEL_DEFAULT > 2
      U_if((!en) && (cnt_set) && (waiting >= cnt_set))
          en = setupTimeout(caller);
#endif
      U_if(en) generalTb.reset();
    }
  }
  if (waiting >= cnt_max) {
    LL0("[%s][%d] wait overtime - total:%d / waiting-cnt:%d(*10ms)", caller,
        mBufId, mAmount, waiting);
    return false;
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void StorageBuffer::dumpUsedBufInfo(uint32_t const& t) {
  std::string mUsedBufInfo = "";
  std::string mUsedBufAmount = "";
  char job[256] = {0};
  int state_num[4] = {0};
  {
    std::lock_guard<std::mutex> _l(mStorageBufLock);
    auto it_s = mvUsedBuf.begin();
    mUsedBufInfo.append(ENUM_BUF_STR[t]);
    while (it_s != mvUsedBuf.end()) {
      U_if (0 > snprintf(job, sizeof(job), "" JID_STR ":%s |",
          JID_NUM((it_s->second)->getStreamJobId()),
          ENUM_STATE_STR[(it_s->second)->getBufStage()])) {
            MY_LOGW("snprintf failed");
      }
      state_num[(it_s->second)->getBufStage()]++;
      mUsedBufInfo.append(job);
      memset(job, 0, sizeof(job));
      it_s++;
    }
    LL0("%s", mUsedBufInfo.c_str());
  }
  {
    U_if(0 > snprintf(job, sizeof(job),
        "Total Used:%zu，", getUsedSize())) {
          MY_LOGW("snprintf failed");
    }
    mUsedBufAmount.append(job);
    memset(job, 0, sizeof(job));
    for (int i = 0; i < 4; i++) {
      if (state_num[i] > 0) {
        U_if(0 > snprintf(job, sizeof(job), " %s:%d |",
            ENUM_STATE_STR[i], state_num[i])) {
              MY_LOGW("snprintf failed");
        }
        mUsedBufAmount.append(job);
        memset(job, 0, sizeof(job));
      }
    }
    memset(state_num, 0, sizeof(state_num));
    LL0("%s", mUsedBufAmount.c_str());
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// StorageBuffer_Mixture
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void StorageBuffer_Mixture::build(void) {
  CAM_TRACE_F_BEGIN(LOG_LV1, "BufferBuild", mBufId);
  std::vector<mcam::IImageBufferAllocator::ImgParam> vImgParams;
  for (const auto& CfgInfo : mChannelInfo) {
    auto& sizeOfType = CfgInfo.mLength;
    auto& cfgOfType = CfgInfo.mBufFmtCfg;
    {
      uint32_t format = (uint32_t)(NSCam::eImgFmt_BLOB);
      uint64_t usage =
          (mcam::eBUFFER_USAGE_HW_CAMERA_READWRITE |
           mcam::eBUFFER_USAGE_SW_READ_OFTEN |
           mcam::eBUFFER_USAGE_SW_WRITE_OFTEN);  // [TODO] check usage
      MSize size(sizeOfType, 1);
      int32_t s0 = sizeOfType;
      int32_t s1 = 0;
      int32_t s2 = 0;
      if (sizeOfType == 0) {  // it's not usually, use cfgOfType to replace
        format = cfgOfType.mFormat;
        usage = cfgOfType.mUsage;
        size.w = cfgOfType.mW;
        size.h = cfgOfType.mH;
        s0 = cfgOfType.mS0;
        s1 = cfgOfType.mS1;
        s2 = cfgOfType.mS2;
      }
      mcam::IImageBufferAllocator::ImgParam imgParam(format, size, usage);
      imgParam.secType = (SecType)mSecType;
      if (s0 > 0)
        imgParam.strideInByte[0] = s0;  // use specific stride
      if (s1 > 0)
        imgParam.strideInByte[1] = s1;  // use specific stride
      if (s2 > 0)
        imgParam.strideInByte[2] = s2;  // use specific stride
      vImgParams.emplace_back(std::move(imgParam));
    }
  }

  // [TODO] deal with different amount
  std::shared_ptr<CamImgBuf> spImgBuf = nullptr;
  for (int32_t i = 0; i < mAmount; i++) {
    auto sub = std::make_shared<SubStorage>();
    CAM_TRACE_F_BEGIN(LOG_LV2, "ImgBufHeap_create_lock", (i));
    for (const auto& param : vImgParams) {
      spImgBuf.reset();
      char str[256] = {0};
      U_if(0 > snprintf(str, sizeof(str),
                        "CAMSYS[x%X]:Size%dx%d:Stride%zu.%zu.%zu:Sn%d",
                        param.format, param.size.w, param.size.h,
                        param.strideInByte[0], param.strideInByte[1],
                        param.strideInByte[2], i) ||
           (param.format == (uint32_t)(eImgFmt_UNKNOWN)) || (!param.size)) {
        MY_LOGA(false, "fmt(x%x) sz(%dx%d)", param.format, param.size.w,
                param.size.h);
        return;
      }
      std::shared_ptr<mcam::IImageBufferHeap> spHeap =
          mcam::IImageBufferHeapFactory::create(
            "CamCtrl", ENUM_BUF_STR[mBufId], param, true);
      U_if(spHeap.get() == nullptr) {
        LL0("CANNOT create ImageBufferHeap[%s]", str);
        return;
      }
      spImgBuf = spHeap->createImageBuffer();
      U_if(spImgBuf.get() == nullptr) {
        LL0("CANNOT create ImageBuffer[%s]", str);
        return;
      }
      U_if(!(spImgBuf->lockBuf(str, param.usage))) {
        LL0("CANNOT lock ImageBuffer[%s] usage(x%" PRIx64 ")",
            spImgBuf->getMagicName(), param.usage);
        return;
      }
      sub->push_back(spImgBuf);
    }
    CAM_TRACE_F_END();
    if (sub.get()) {
      {
        std::lock_guard<std::mutex> _l(mStorageBufLock);
        mvFreeBuf.emplace_back(sub);
      }
      mStorageCond.notify_all();
    }
  }
  {
    LL1("[CamBuf] UsedBuf(%zu) FreeBuf(%zu)", getUsedSize(), getFreeSize());
  }
  CAM_TRACE_F_END();
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
bool StorageBuffer::setupTimeout(char const* caller) {
  if (mspMonitor && mspMonitor->isOn()) {
    std::shared_ptr<ExeTimer> spTimer = mspMonitor->getTimer(0);
    char const* key = CAMSYS_TB_EXT_KEY_TBD;
    if (spTimer) {
      if (mBufId == CAM_BUF_IMGO) {
        key = (spTimer->hasAttribute(EXE_ATTR_MODULE_NDD))
              ? CAMSYS_TB_EXT_KEY_CAMCTRL
              : CAMSYS_TB_EXT_KEY_TBD;
      } else {
        key = (spTimer->hasAttribute(EXE_ATTR_MODULE_AAA))
              ? CAMSYS_TB_EXT_KEY_HAL_AAA
              : CAMSYS_TB_EXT_KEY_TBD;
      }
      char info[256] = {0};
      U_if(0 > snprintf(info, sizeof(info), "%s Buffer-Not-Return:%s",
            ENUM_BUF_STR[mBufId], caller)) {
        MY_LOGW("snprintf failed");
      }
      LL0("Caller[%s] BufID<%d>(*%d) Launch-Timeout Key[%s] Info(%s)", caller,
          mBufId, mAmount, key, info);
      spTimer->timeoutEnable(key, info);
      return true;
    }
    LL0("Caller[%s] BufID<%d>(*%d) NO-Timer", caller, mBufId, mAmount);
  }
  return false;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// SubBufExport
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void SubBufExport::enroll(
    jobid_t const& idx, uint32_t const& mBufId,
    std::shared_ptr<StorageBuffer::Subscriber> const& rspSubscriber) {
  std::lock_guard<std::mutex> _l(mStorageLock);
  mvStorage.emplace(idx, rspSubscriber);
#if CC_CFG_ENABLE_TIMER_FOR_BUF_WHILE_EXPORTING
  U_if((ExeMonitor::isEn(mLog)) && rspSubscriber) {
    if (mBufId == CAM_BUF_IMGO)
      rspSubscriber->timerOn(idx, EXE_ATTR_MODULE_NDD);
    else
      rspSubscriber->timerOn(idx, EXE_ATTR_MODULE_AAA);
  }
#endif
  LL3("[SubBufExport] " JID_STR " addr:%p", JID_NUM(idx), rspSubscriber.get());
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t SubBufExport::remove(jobid_t const& idx, bool const& isNdd) {
  std::lock_guard<std::mutex> _l(mStorageLock);
  if (mvStorage.empty())
    return JOB_ID_UNDEF;
  jobid_t del_idx = JOB_ID_UNDEF;
  auto it = mvStorage.end();
  if (idx == JOB_ID_UNDEF)
    it = mvStorage.begin();  // pop the first element
  else
    it = mvStorage.find(idx);
  if (it != mvStorage.end()) {
    del_idx = (it->first);
    LL3("[SubBufExport][SUB_BUF] " JID_STR " erase <%" PRIx64 ",%" PRIxPTR ">",
        JID_NUM(idx), (it->first), (it->second)->key());
#if CC_CFG_ENABLE_TIMER_FOR_BUF_WHILE_EXPORTING
    int64_t exeAttr = (isNdd) ? EXE_ATTR_MODULE_NDD
                              : EXE_ATTR_MODULE_AAA;
    U_if((ExeMonitor::isEn(mLog)) && it->second &&
         it->second->hasTimerWithAttr(exeAttr))
        it->second->timerOff();
#endif
    mvStorage.erase(it);
    LL3("[CamBuf][SUB_BUF] idx " JID_STR " OK", JID_NUM(idx));
  } else {
    LL0("[SubBufExport] idx " JID_STR " not found", JID_NUM(idx));
  }
  return del_idx;
}

/******************************************************************************
 *
 ******************************************************************************/
void SubBufExport::retrieverPushBack(jobid_t const& idx) {
  std::lock_guard<std::mutex> _l(mRetrieverLock);
  mvRetriever.push_back(idx);
  LL3("[SubBufExport] " JID_STR, JID_NUM(idx));
}

/******************************************************************************
 *
 ******************************************************************************/
jobid_t SubBufExport::retrieverPopFront(void) {
  std::lock_guard<std::mutex> _l(mRetrieverLock);
  if (mvRetriever.empty())
    return JOB_ID_UNDEF;
  auto it = mvRetriever.begin();  // pop the first element
  jobid_t idx = (*it);
  mvRetriever.erase(it);
  LL3("[SubBufExport] " JID_STR, JID_NUM(idx));
  return idx;
}

/******************************************************************************
 *
 ******************************************************************************/
size_t SubBufExport::getRetrieverAddr(std::vector<intptr_t>& vAddr) {
  vAddr.clear();
  std::lock_guard<std::mutex> _lr(mRetrieverLock);
  std::lock_guard<std::mutex> _ls(mStorageLock);
  LL3("[SubBufExport] Receiver.size(%zu)", mvRetriever.size());
  if (mvStorage.empty())
    return vAddr.size();
  // not use retrieverEmpty() since mRetrieverLock locked
  //
  auto it_r = mvRetriever.begin();
  auto it_s = mvStorage.end();
  for (; it_r != mvRetriever.end(); it_r++) {
    if (*it_r == JOB_ID_UNDEF)
      continue;
    it_s = mvStorage.find(*it_r);
    if (it_s != mvStorage.end()) {
      LL3("[SubBufExport] Receiver:%" PRIx64 " found <%" PRIx64 ",%" PRIxPTR
          ">",
          (*it_r), (it_s->first), (it_s->second)->key());
      vAddr.emplace_back((it_s->second)->key());
    } else {
      LL1("[SubBufExport] Receiver:%" PRIx64 " not found", (*it_r));
    }
  }
  LL3("[SubBufExport] vAddr.size(%zu)", vAddr.size());
  return vAddr.size();
}

/******************************************************************************
 *
 ******************************************************************************/
void SubBufExport::removeWithRetriever(void) {
  LL3("[SUB_BUF] retrieverSize(%zu) totalSize(%zu) +", retrieverSize(), size());
  while (!retrieverEmpty()) {
    remove(retrieverPopFront());
  }
  LL3("[SUB_BUF] retrieverSize(%zu) totalSize(%zu) -", retrieverSize(), size());
//
#if 1  // for STT buffer usage dump
  const uint32_t depth = 5;
  if (size() > depth) {
    LL0("[SUB_BUF] totalSize(%zu) > [%d]", size(), depth);
    dump();
  }
#endif
}

/******************************************************************************
 *
 ******************************************************************************/
void SubBufExport::clearAll(void) {
  LL1("[SUB_BUF:%s] retrieverSize(%zu) totalSize(%zu) +",
    mName.c_str(), retrieverSize(), size());
  removeWithRetriever();  // release Receiver first
  //
  while (!empty()) {
    remove();
  }
  LL1("[SUB_BUF:%s] retrieverSize(%zu) totalSize(%zu) -",
    mName.c_str(), retrieverSize(), size());
}

/******************************************************************************
 *
 ******************************************************************************/
void SubBufExport::dump(void) {
  std::lock_guard<std::mutex> _ls(mStorageLock);
  uint32_t total = mvStorage.size();
  uint32_t pos = 0;
  char str[128] = {0};
  std::string dumpStr = "";
  if (total > 0) {
    auto it_s = mvStorage.begin();
    for (; it_s != mvStorage.end(); it_s++, pos++) {
      U_if(!it_s->second) {
        MY_LOGE("it_s->second is nullptr");
        continue;
      }
      U_if(0 > snprintf(str, sizeof(str),
          " [%d/%d] <x%" PRIx64 ",x%" PRIxPTR ",%d>",
          pos, total, (it_s->first), (it_s->second)->key(),
          (it_s->second)->getFd())) {
        MY_LOGW("snprintf failed");
      }
      dumpStr.append(str);
    }
    LL0("[SubBufExport:%s]%s", mName.c_str(), dumpStr.c_str());
  }
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
