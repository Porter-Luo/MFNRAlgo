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

#ifndef FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_GSYNC_H_
#define FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_GSYNC_H_

#include <p2g/common/Lazy.h>
#include <mtkcam-interfaces/def/common.h>
#include <mtkcam-interfaces/taskmgr/CentralTaskMgr.h>
#include <mtkcam-interfaces/utils/debug/IPrinter.h>
#include <mtkcam-core/feature/pputil/UserID_type.h>

#include <condition_variable>
#include <list>
#include <map>
#include <mutex>
#include <string>
#include <vector>
#include <array>
#include <unordered_map>
#include <memory>

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

class GWait;
class GNotify;
class IGSync;
class GSync;
class GSyncMonitor;
template<typename Data_T>
class GSyncData;
class GSyncHub;
class HwFence;
class GFence;
using LazyWait = ILazy<GWait>;
using LazyNotify = ILazy<GNotify>;
using LazySync = ILazy<IGSync>;
template<typename Data_T>
using LazySyncData = ILazy<GSyncData<Data_T>>;
using LazySyncHub = ILazy<GSyncHub>;
using LazyHwFence = ILazy<HwFence>;
using LazyGFence = ILazy<GFence>;

enum class GFence_PT {
  PREV = 0,
  CURR,
  NEXT,
};

class GWait {
 public:
  virtual ~GWait() {}
  virtual void wait() = 0;
  virtual void enableTrace() = 0;
  virtual bool needTrace() const = 0;
};

class GNotify {
 public:
  virtual ~GNotify() {}
  virtual void notify() = 0;
};

class ILazySyncObserver {
 public:
  // onRegister means if the GSyncUpdate is callied in registerObserver
  virtual bool GSyncUpdate(bool onRegister) = 0;
  virtual ~ILazySyncObserver() {}
};

class IGSync : public GWait, public GNotify {
 public:
  static bool registerObserver(const LazySync& sync,
                               ILazySyncObserver* observer,
                               const std::shared_ptr<GSyncMonitor>& monitor);

  IGSync() {}
  virtual ~IGSync() {}
  // If IGSync is already synced, return onRegister.
  // else return false.
  virtual unsigned getReqNo() const = 0;
  virtual const char* getName() const = 0;
  virtual void setReqNo(const unsigned& pReqNo) = 0;
  virtual void reset() = 0;
  virtual bool ready() const { return true; }
  virtual void checkTimeout() const {}
  virtual void dumpStatus(IPrinter& printer,
                          const char* userName = "",
                          uintptr_t userID = 0) const {
    (void) printer;
    (void) userName;
    (void) userID;
  }

 protected:
  virtual bool _registerObserver(ILazySyncObserver*,
                                 const std::shared_ptr<GSyncMonitor>&) = 0;
};

class GSync : public IGSync {
 public:
  using UserID = PPUtil::UserID;

 public:
  explicit GSync(const UserID& name, unsigned reqNo = 0,
                 bool needRealNotify = false);
  ~GSync();

 public:
  void wait() override;
  void notify() override;
  unsigned getReqNo() const override { return mReqNo; }
  const char* getName() const override { return mName.c_str(); }
  void enableTrace() override { mNeedTrace = true; }
  bool needTrace() const override { return mNeedTrace; }
  void setReqNo(const unsigned& pReqNo) override { mReqNo = pReqNo; }
  void reset();
  bool ready() const override {
    bool ret = false;
    {
      std::lock_guard<std::mutex> lock(mMutex);
      ret = mReady;
    }
    return ret;
  }
  void checkTimeout() const override;
  void dumpStatus(IPrinter& printer,
                  const char* userName,
                  uintptr_t userID) const override;

 public:
  static LazySync make(const UserID& name, unsigned reqNo,
                       bool needRealNotify = false);

  static constexpr int TIMEOUT_MS = 150;

 protected:
  // If IGSync is already synced, return onRegister.
  // else return false.
  bool _registerObserver(ILazySyncObserver* observer,
                         const std::shared_ptr<GSyncMonitor>& monitor);

 private:
  void waitBasic();
  void waitAdvance();

 private:
  const UserID mName;
  unsigned mReqNo = 0;
  bool mReady = false;
  bool mNeedRealNotify = false;
  mutable std::mutex mMutex;
  std::condition_variable mCond;
  static const bool sDebug;
  bool mNeedTrace = false;
  std::vector<ILazySyncObserver*> mObservers;
  std::shared_ptr<GSyncMonitor> mpGSyncMonitor = nullptr;
  std::chrono::steady_clock::time_point mRegisterTime;
};

class GSyncCall : public IGSync {
 public:
  using UserID = PPUtil::UserID;
  using Fn = void();

 public:
  GSyncCall(const UserID& name, unsigned reqNo, const std::function<Fn>& fn);
  ~GSyncCall();

 public:
  static LazySync make(const UserID& name, unsigned reqNo,
                       const std::function<Fn>& fn);
  void wait() override {}
  void notify() override;
  unsigned getReqNo() const override { return mReqNo; }
  const char* getName() const override { return mName.c_str(); }
  void enableTrace() override { mNeedTrace = true; }
  bool needTrace() const override { return mNeedTrace; }
  void setReqNo(const unsigned& pReqNo) override { mReqNo = pReqNo; }
  void reset() override {}

 protected:
  bool _registerObserver(ILazySyncObserver*,
                         const std::shared_ptr<GSyncMonitor>&) { return false; }

 private:
  const UserID mName;
  unsigned mReqNo = 0;
  std::function<Fn> mFn;
  static const bool sDebug;
  bool mNeedTrace = false;
};

template<typename Data_T>
class GSyncData : public GSync {
 public:
  using UserID = PPUtil::UserID;

 public:
  GSyncData(const UserID& name, unsigned reqNo)
    : GSync(name, reqNo)
    , mData(makeLazy<Data_T>()) {}
  ~GSyncData() {}

 public:
  ILazy<Data_T> getData() const { return mData; }
  void notifyData(const Data_T& data) {
    std::lock_guard<std::mutex> lock(mMutex);
    *mData = data;
    notify();
  }

 public:
  static LazySyncData<Data_T> make(const UserID& name, unsigned reqNo) {
    return makeLazy<GSyncData<Data_T>>(name, reqNo);
  }

 private:
  const UserID mName;
  const unsigned mReqNo = 0;
  std::mutex mMutex;
  ILazy<Data_T> mData;
};

class LazySyncList {
 public:
  static const size_t sCapacity = 10;

 public:
  LazySyncList();
  explicit LazySyncList(const LazySync& sync);
  explicit operator bool() const;
  void operator +=(const LazySync& sync);
  void operator +=(const LazySyncList& sync);

  void wait() const;
  void notify() const;
  bool empty() const;
  size_t size() const;

  template <typename Log>
  void print(Log& log) const {
    int i = 0;
    for (const LazySync& sync : mList) {
      if (sync) {
        log.print("[%d]=(%s,req#%d)\n", i++, sync->getName(), sync->getReqNo());
      }
    }
  }
  bool registerObserver(ILazySyncObserver* oberserver,
                        const std::shared_ptr<GSyncMonitor>& monitor);

 private:
  size_t mValidSize = 0;
  std::array<LazySync, sCapacity> mList;
};

class HwFence {
 public:
  using UserID = PPUtil::UserID;

  explicit HwFence(const UserID& name, unsigned reqNo = 0);
  ~HwFence();

  bool operator==(const HwFence& rhs) {
    return (mToken == rhs.mToken);
  }

  unsigned getReqNo() const { return mReqNo; }
  const char* getName() const { return mName.c_str(); }
  unsigned getToken() const { return mToken; }
  std::string getLog() const {
    return std::string("(" + std::string(mName.c_str()) +
                       ",req#" + std::to_string(mReqNo) +
                       ",tk#" + std::to_string(mToken) + ")");
  }
  void setReqNo(unsigned pReqNo) { mReqNo = pReqNo;}
  void reset(void);
  template <typename Log>
  void print(Log& log) const {
    log.print("%s", getLog().c_str());
  }

 public:
  static LazyHwFence make(const UserID& name, unsigned reqNo);

 private:
  const UserID mName;
  unsigned mReqNo = 0;
  unsigned mToken = 0;
};

class LazyFenceList {
 public:
  static const size_t sCapacity = 20;

 public:
  LazyFenceList();
  explicit operator bool() const;
  void operator +=(const LazyHwFence& fence);
  void operator +=(const LazyFenceList& fences);
  LazyHwFence& operator[](size_t idx);
  LazyHwFence operator[](size_t idx) const;

  bool empty() const;
  size_t size() const;

  template <typename Log>
  void print(Log& log) const {
    for (const LazyHwFence& fence : mList) {
      if (fence) {
        log.print("%s", fence->getLog().c_str());
      }
    }
  }

 private:
  std::array<LazyHwFence, sCapacity> mList;
  size_t mValidSize = 0;
};

class GFence {
 public:
  GFence() {}
  void printCurr();
  void printNext();

#define PRINT_FENCE(fence, log) if (fence) fence->print(log)
  template <typename Log>
  void printCurr(Log& log) const {
    log.print("Curr GFence: ");
    PRINT_FENCE(mDIP_F1_A_TO_DIP_FIRST_B, log);
    PRINT_FENCE(mDIP_F1_B_TO_DIP_F0_A, log);
    PRINT_FENCE(mDIP_F0_A_TO_DIP_F0_B, log);
  }
  template <typename Log>
  void printNext(Log& log) const {
    log.print("Next GFence: ");
    PRINT_FENCE(mDIP_F0_B_TO_NEXT_DIP_FIRST_A, log);
  }
  template <typename Log>
  void printPrev(Log& log) const {
    log.print("Prev GFence: ");
    PRINT_FENCE(mDIP_F0_B_TO_NEXT_DIP_FIRST_A, log);
  }
#undef PRINT_FENCE

 public:
  LazyHwFence mDIP_F1_A_TO_DIP_FIRST_B;
  LazyHwFence mDIP_F1_B_TO_DIP_F0_A;
  LazyHwFence mDIP_F0_A_TO_DIP_F0_B;
  LazyHwFence mDIP_F0_B_TO_NEXT_DIP_FIRST_A;
};

class GSyncHub {
 public:
  GSyncHub(const PPUtil::UserID& name, unsigned debugID, bool needGpFence);
  LazySync makeSync(const PPUtil::UserID& target, unsigned reqNo);
  LazyGFence makeGroupFencePrev(const PPUtil::UserID& name, unsigned id);
  LazyGFence makeGroupFenceNext(const PPUtil::UserID& name, unsigned id);
  LazyGFence makeGroupFenceCurr(const PPUtil::UserID& name, unsigned id);
  LazyGFence getGroupFence();
  void setBypass(bool bypass);
  bool isBypass();
  void setEisFlush(bool eisFlush);
  bool isEisFlush();
  void notifyAll();

 public:
  static LazySyncHub make(const PPUtil::UserID& name, unsigned reqNo,
                          bool needGpFence);

 private:
  std::mutex mMutex;
  std::map<PPUtil::UserID, LazySync> mMap;
  const PPUtil::UserID mName;
  const unsigned mDebugID = 0;
  bool mOpenHub = true;
  LazyGFence mGpFence;
  bool mBypass = false;
  bool mEisFlush = false;
  bool mDipInterleave = false;

 private:
  static const bool sDebug;
};

using LazySyncHub = ILazy<GSyncHub>;

class GroupSync {
 public:
  GroupSync();
  GroupSync(const LazySyncHub& wait, const LazySyncHub& notify);

 public:
  LazySyncHub mWait;
  LazySyncHub mNotify;
};

class GSyncMonitor {
 public:
  explicit GSyncMonitor(const char* uname, void* uid) :
    mUserName(uname), mUserID(reinterpret_cast<uintptr_t>(uid)) {
    if (mEnable) {
      mThread = std::thread(&GSyncMonitor::run, this);
    }
  }

  ~GSyncMonitor() {
    mRunning = false;
    if (mThread.joinable()) mThread.join();
  }

  void add(const LazySync& sync);
  void remove(void* sync);
  void dumpGSyncStatus(IPrinter& printer) const;

  const std::string mUserName;
  const uintptr_t mUserID;

 private:
  void run();

  static const bool mEnable;

  std::thread mThread;
  std::atomic<bool> mRunning;

  mutable std::mutex mMutex;
  std::unordered_map<void*, std::weak_ptr<IGSync>> mSyncMap;
};

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

#endif  // FEATURE_CORE_FEATUREPIPE_P2G_INCLUDE_P2G_COMMON_GSYNC_H_
