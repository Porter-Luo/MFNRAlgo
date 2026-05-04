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
 * MediaTek Inc. (C) 2016. All rights reserved.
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

#include <mtkcam-core/feature/pputil/PropUtil.h>
#include <mtkcam-core/feature/utils/p2/P2Trace.h>
#include <mtkcam-core/hw/imgstream/IImgStream.h>

#include <p2g/common/GSync.h>

#include <chrono>
#include <memory>
#include <list>
#include <vector>
#include <string>

#include "../DebugControl.h"
#define PIPE_CLASS_TAG "GSync"
#define PIPE_TRACE TRACE_P2G_GSYNC
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_COMMON);

#define USE_LOCK_TRACE (PIPE_TRACE || 1)

// define TRACE_DEBUG begin
#define TRACE_DEBUG(...)              \
  if (__builtin_expect(sDebug, 0)) {  \
    MY_LOGI(__VA_ARGS__);             \
  }                                   \
// define TRACE_DEBUG end

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

using std::cv_status;
using std::chrono::milliseconds;

static bool getGSyncDebugLevel() {
  static bool sDebug = !!PPUtil::property_get_int32(KEY_TRACE_GSYNC,
                                                    PIPE_TRACE);
  return sDebug;
}

static bool getGSyncHubDebugLevel() {
  static bool sDebug = !!PPUtil::property_get_int32(KEY_TRACE_GSYNC_HUB,
                                                    PIPE_TRACE);
  return sDebug;
}

bool IGSync::registerObserver(const LazySync& sync,
                              ILazySyncObserver* observer,
                              const std::shared_ptr<GSyncMonitor>& monitor) {
  bool ret = false;
  if (sync && observer) {
    ret = sync->_registerObserver(observer, monitor);
    if (monitor) {
      monitor->add(sync);
    }
  }
  return ret;
}

const bool GSync::sDebug = getGSyncDebugLevel();
const bool GSyncCall::sDebug = getGSyncDebugLevel();
const bool GSyncHub::sDebug = getGSyncHubDebugLevel();

GSync::GSync(const UserID& name, unsigned reqNo, bool needRealNotify)
  : mName(name)
  , mReqNo(reqNo)
  , mNeedRealNotify(needRealNotify) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

GSync::~GSync() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

void GSync::waitBasic() {
  TRACE_FUNC_ENTER();
  std::unique_lock<std::mutex> lock(mMutex);
  while (!mReady) {
    mCond.wait(lock);
  }
  TRACE_FUNC_EXIT();
}

void GSync::waitAdvance() {
  TRACE_FUNC_ENTER();
  std::unique_lock<std::mutex> lock(mMutex);
  while (!mReady) {
    cv_status status = mCond.wait_for(lock, milliseconds(TIMEOUT_MS));
    if (status == cv_status::timeout || !mReady) {
      MY_LOGW("%s req(%d) timeout(%d ms): retry again",
              mName.c_str(), mReqNo, TIMEOUT_MS);
    }
  }
  TRACE_FUNC_EXIT();
}

void GSync::wait() {
  TRACE_FUNC_ENTER();
  TRACE_DEBUG("%s req(%d)", mName.c_str(), mReqNo);
#if USE_LOCK_TRACE
  waitAdvance();
#else
  waitBasic();
#endif
  TRACE_FUNC_EXIT();
}

static constexpr auto zeroTime = std::chrono::steady_clock::time_point();

bool GSync::_registerObserver(ILazySyncObserver* observer,
                              const std::shared_ptr<GSyncMonitor>& monitor) {
  bool ready = true;
  {
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mReady) {
      mObservers.push_back(observer);
      TRACE_DEBUG("%s req(%d) reg", mName.c_str(), mReqNo);
      ready = false;
    }

    if (ready) {
      mRegisterTime = zeroTime;
    } else if (mRegisterTime == zeroTime) {
      mRegisterTime = std::chrono::steady_clock::now();
      mpGSyncMonitor = monitor;
    }
  }
  bool ret = false;
  if (ready) {
    ret = observer->GSyncUpdate(true);
  }
  return ret;
}

void GSync::notify() {
  TRACE_FUNC_ENTER();
  TRACE_DEBUG("%s req(%d) notify", mName.c_str(), mReqNo);
  bool call = false;
  // Copy and manipulate shared_ptr to prevent dead lock.
  auto pMonitor = mpGSyncMonitor;
  {
    std::lock_guard<std::mutex> lock(mMutex);
    call = !mReady;
    mReady = true;
    mRegisterTime = zeroTime;

    if (call) {
      mpGSyncMonitor = nullptr;
    }
  }
  if (call) {
    if (mNeedRealNotify) mCond.notify_all();
    for (auto&& observer : mObservers) {
      observer->GSyncUpdate(false);
    }

    if (pMonitor) {
      pMonitor->remove(this);
    }
  }
  TRACE_FUNC_EXIT();
}

void GSync::checkTimeout() const {
  std::lock_guard<std::mutex> lock(mMutex);

  auto elapsed =
    std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - mRegisterTime);

  if (!mReady && elapsed.count() > TIMEOUT_MS) {
    std::string userName;
    void* userID = nullptr;

    if (mpGSyncMonitor) {
      userName = mpGSyncMonitor->mUserName;
      userID = reinterpret_cast<void*>(mpGSyncMonitor->mUserID);
    }

    MY_LOGW("%s(%p) %s req(%d) timeout(%d ms): retry again",
             userName.c_str(), userID, mName.c_str(), mReqNo, TIMEOUT_MS);
  }
}

void GSync::dumpStatus(IPrinter& printer,
                       const char* userName,
                       uintptr_t userID) const {
  std::lock_guard<std::mutex> lock(mMutex);

  if (!mReady) {
    const int64_t& elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - mRegisterTime).count();

    printer.printFormatLine(
      "[GSyncStatus] %s(%p) %s req(%u) elapsed %" PRId64 " ms",
      userName, reinterpret_cast<void*>(userID), mName.c_str(),
      mReqNo, elapsed);
  }
}

LazySync GSync::make(const UserID& name, unsigned reqNo, bool needRealNotify) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return makeLazy<GSync>(name, reqNo, needRealNotify);
}

void GSync::reset() {
  mReady = false;
  mObservers.clear();
}

GSyncCall::GSyncCall(const UserID& name, unsigned reqNo,
                     const std::function<Fn>& fn)
  : mName(name)
  , mReqNo(reqNo)
  , mFn(fn) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

GSyncCall::~GSyncCall() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

void GSyncCall::notify() {
  TRACE_FUNC_ENTER();
  TRACE_DEBUG("%s req(%d)", mName.c_str(), mReqNo);
  if (mFn) mFn();
  TRACE_FUNC_EXIT();
}

LazySync GSyncCall::make(const UserID& name, unsigned reqNo,
                         const std::function<Fn>& fn) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return makeLazy<GSyncCall>(name, reqNo, fn);
}

LazySyncList::LazySyncList() {
}

LazySyncList::LazySyncList(const LazySync& sync) {
  if (sync) {
    (*this) += sync;
  }
}

LazySyncList::operator bool() const {
  return !this->empty();
}

void LazySyncList::operator +=(const LazySync& sync) {
  if (sync) {
    MY_LOGF_IF(mValidSize >= sCapacity,
               "[out of range] (%s,req#%d)", sync->getName(), sync->getReqNo());
    mList[mValidSize++] = sync;
  }
}

void LazySyncList::operator +=(const LazySyncList& rhs) {
  for (size_t i = 0 ; i < rhs.size() ; i++) {
    const LazySync& sync = rhs.mList[i];
    (*this) += sync;
  }
}

void LazySyncList::wait() const {
  for (const LazySync& sync : mList) {
    if (sync) {
      P2_CAM_TRACE_FUNC(sync->needTrace() ? TRACE_DEFAULT : TRACE_ADVANCED,
                        sync->getName());
      sync->wait();
    }
  }
}

void LazySyncList::notify() const {
  for (const LazySync& sync : mList) {
    if (sync) {
      sync->notify();
    }
  }
}

bool LazySyncList::empty() const {
  return mValidSize == 0;
}

size_t LazySyncList::size() const {
  return mValidSize;
}

bool LazySyncList::registerObserver(
  ILazySyncObserver* oberserver, const std::shared_ptr<GSyncMonitor>& monitor) {
  bool ret = false;
  for (LazySync& sync : mList) {
    ret |= IGSync::registerObserver(sync, oberserver, monitor);
  }
  return ret;
}

LazyFenceList::LazyFenceList() {}

LazyFenceList::operator bool() const {
  return !this->empty();
}

void LazyFenceList::operator +=(const LazyHwFence& fence) {
  if (fence) {
    MY_LOGF_IF(mValidSize >= sCapacity,
               "[out of range] %s", fence->getLog().c_str());
    mList[mValidSize++] = fence;
  }
}

void LazyFenceList::operator +=(const LazyFenceList& fences) {
  for (size_t i = 0 ; i < fences.size() ; i++) {
    const LazyHwFence& fence = fences[i];
    (*this) += fence;
  }
}

LazyHwFence& LazyFenceList::operator[](size_t idx) {
  return mList[idx];
}

LazyHwFence LazyFenceList::operator[](size_t idx) const {
  return mList[idx];
}

bool LazyFenceList::empty() const {
  return mValidSize == 0;
}

size_t LazyFenceList::size() const {
  return mValidSize;
}

GSyncHub::GSyncHub(const PPUtil::UserID& name, unsigned debugID,
                   bool needGpFence)
  : mName(name)
  , mDebugID(debugID) {
  mGpFence = needGpFence ? P2G::makeLazy<P2G::GFence>() : nullptr;
  mDipInterleave = PPUtil::property_get_bool(KEY_DIP_INTERLEAVE,
                                             VAL_DIP_INTERLEAVE);
}

LazySync GSyncHub::makeSync(const PPUtil::UserID& target, unsigned reqNo) {
  LazySync ret = nullptr;
  std::lock_guard<std::mutex> lock(mMutex);
  if (mOpenHub) {
    auto& entry = mMap[target];
    if (!entry) {
      entry = GSync::make(target, reqNo);
    }
    ret = entry;
  }
  TRACE_DEBUG("(%s #%d %s) cancel=%d hubSize=%zu",
              mName.c_str(), mDebugID, target.c_str(),
              !mOpenHub, mMap.size());
  return ret;
}

void makeFence(LazyHwFence& fence, const PPUtil::UserID& name, unsigned id) {
  fence = (fence) ? fence : HwFence::make(name, id);
}

void GSyncHub::notifyAll() {
  std::lock_guard<std::mutex> lock(mMutex);
  if (mOpenHub) {
    mOpenHub = false;
    for (const auto& pair : mMap) {
      const auto& sync = pair.second;
      if (sync) {
        sync->notify();
      }
    }
  }
}

LazySyncHub GSyncHub::make(const PPUtil::UserID& name, unsigned reqNo,
                           bool needGpFence) {
  return makeLazy<GSyncHub>(name, reqNo, needGpFence);
}

LazyGFence GSyncHub::makeGroupFencePrev(const PPUtil::UserID& name,
                                        unsigned id) {
  std::lock_guard<std::mutex> lock(mMutex);
  if (mGpFence) {
    if (mDipInterleave) {
      makeFence(mGpFence->mDIP_F0_B_TO_NEXT_DIP_FIRST_A, name, id);
    }
  }
  return mGpFence;
}

LazyGFence GSyncHub::makeGroupFenceNext(const PPUtil::UserID& name,
                                        unsigned id) {
  std::lock_guard<std::mutex> lock(mMutex);
  if (mGpFence) {
    if (mDipInterleave) {
      makeFence(mGpFence->mDIP_F0_B_TO_NEXT_DIP_FIRST_A, name, id);
    }
  }
  return mGpFence;
}

LazyGFence GSyncHub::makeGroupFenceCurr(const PPUtil::UserID& name,
                                        unsigned id) {
  std::lock_guard<std::mutex> lock(mMutex);
  if (mGpFence) {
    if (mDipInterleave) {
      makeFence(mGpFence->mDIP_F1_A_TO_DIP_FIRST_B, name, id);
      makeFence(mGpFence->mDIP_F1_B_TO_DIP_F0_A, name, id);
      makeFence(mGpFence->mDIP_F0_A_TO_DIP_F0_B, name, id);
    }
  }
  return mGpFence;
}

LazyGFence GSyncHub::getGroupFence() {
  std::lock_guard<std::mutex> lock(mMutex);
  return mGpFence;
}

void GSyncHub::setBypass(bool bypass) {
  std::lock_guard<std::mutex> lock(mMutex);
  mBypass |= bypass;
}

bool GSyncHub::isBypass() {
  std::lock_guard<std::mutex> lock(mMutex);
  return mBypass;
}

void GSyncHub::setEisFlush(bool eisFlush) {
  std::lock_guard<std::mutex> lock(mMutex);
  mEisFlush |= eisFlush;
}

bool GSyncHub::isEisFlush() {
  std::lock_guard<std::mutex> lock(mMutex);
  return mEisFlush;
}

GroupSync::GroupSync() {
}

GroupSync::GroupSync(const LazySyncHub& wait, const LazySyncHub& notify)
  : mWait(wait)
  , mNotify(notify) {
}

HwFence::HwFence(const UserID& name, unsigned reqNo)
  : mName(name)
  , mReqNo(reqNo)
  , mToken(NSImgStream::IImgStream::getFrameSyncToken()) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

HwFence::~HwFence() {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
}

void HwFence::reset() {
  mToken = NSImgStream::IImgStream::getFrameSyncToken();
}

LazyHwFence HwFence::make(const UserID& name, unsigned reqNo) {
  TRACE_FUNC_ENTER();
  TRACE_FUNC_EXIT();
  return makeLazy<HwFence>(name, reqNo);
}

void GSyncMonitor::add(const LazySync& sync) {
  if (mEnable) {
    std::lock_guard<std::mutex> lock(mMutex);
    if (sync && !sync->ready()) {
      if (auto it = mSyncMap.find(sync.get()); it == mSyncMap.end()) {
        mSyncMap[sync.get()] = sync;
      }
    }
  }
}

void GSyncMonitor::remove(void* sync) {
  if (mEnable) {
    std::lock_guard<std::mutex> lock(mMutex);
    mSyncMap.erase(sync);
  }
}

void GSyncMonitor::dumpGSyncStatus(IPrinter& printer) const {
  std::lock_guard<std::mutex> lock(mMutex);

  for (const auto& [_, wp] : mSyncMap) {
    if (auto sp = wp.lock()) {
      sp->dumpStatus(printer, mUserName.c_str(), mUserID);
    }
  }
}

void GSyncMonitor::run() {
  mRunning = true;

  MY_LOGD("GSync monitor thread start runnning on user %s(%p)",
    mUserName.c_str(), reinterpret_cast<void*>(mUserID));

  while (mRunning) {
    {
      std::lock_guard<std::mutex> lock(mMutex);

      for (const auto& [_, wp] : mSyncMap) {
        if (auto sp = wp.lock()) {
          sp->checkTimeout();
        }
      }
    }

    std::this_thread::sleep_for(
      std::chrono::milliseconds(GSync::TIMEOUT_MS));
  }
}

#define MTKCAM_LOG_LEVEL_DEBUG 3

const bool GSyncMonitor::mEnable =
  PPUtil::property_get_bool("vendor.debug.p2g.gsync.monitor.enable", 1) &&
  PPUtil::property_get_int32("persist.vendor.mtk.camera.log_level",
    MTKCAM_LOG_LEVEL_DEFAULT) >= MTKCAM_LOG_LEVEL_DEBUG;

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

