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

#ifndef HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_UTILITIES_H_
#define HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_UTILITIES_H_

#include <optional>
#include <map>
#include <memory>
#include <string>
#include <condition_variable>
#include <future>

#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

using std::chrono_literals::operator""ms;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Thread Operation
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class ProcedureThread {
 public:
  enum class NiceNum : int32_t {
    nice_null = (int32_t)(-120),  // 120 + (-120) = 0 = null
  };

 public:
  explicit ProcedureThread(LogInfo const& rLog,
                           char const* pName,
                           int32_t iNice = (int32_t)(NiceNum::nice_null))
      : mLog(rLog),
        mName(pName ? pName : ""),
        mNice((iNice != (int32_t)(NiceNum::nice_null))
                  ? iNice
                  : (int32_t)(NiceNum::nice_null)) {}
  ProcedureThread() = default;
  virtual ~ProcedureThread() { exit(); }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline void cfgLog(LogInfo const& rLog) { mLog = rLog; }
  inline void cfgName(char const* pName) {
    if (pName)
      mName.assign(pName);
  }
  inline void cfgNice(int32_t const& rNice) { mNice = rNice; }
  inline bool isActive(void) {
    std::lock_guard<std::mutex> _l(mExeLock);
    return getActive();
  }
  inline bool isRunning(void) {
    std::lock_guard<std::mutex> _l(mExeLock);
    return getRunning();
  }
  void enter(void);
  void exit(void);
  void start(void);
  void stop(void);

 protected:
  void threadLoop();
  virtual bool execution(void) = 0;

 private:
  inline void setActive(bool active) {
    mActive.store(active, std::memory_order_release);
  }
  inline bool getActive(void) {
    return mActive.load(std::memory_order_acquire);
  }
  inline void setRunning(bool running) {
    mRunning.store(running, std::memory_order_release);
  }
  inline bool getRunning(void) {
    return mRunning.load(std::memory_order_acquire);
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;
  std::optional<std::promise<void>> mOptThreadPromise;
  std::future<void> mThreadFuture;
  std::atomic<bool> mActive = false;
  std::atomic<bool> mRunning = false;
  mutable std::mutex mExeLock;
  std::condition_variable mExeCond;

 private:
  std::string mName = "";
  int32_t mNice = (int32_t)(NiceNum::nice_null);  // it means user not set nice
};

/******************************************************************************
 *
 ******************************************************************************/
class AlterableThread : public ProcedureThread {
 public:
  class Execution {
   public:
    friend class AlterableThread;

   public:
    explicit Execution(LogInfo const& rLog) : mLog(rLog) {}
    Execution() = default;
    virtual ~Execution() = default;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    inline void cfgLog(LogInfo const& rLog) { mLog = rLog; }

   protected:
    virtual bool execution(void) = 0;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   protected:
    LogInfo mLog;
  };

 public:
  explicit AlterableThread(
      LogInfo const& rLog,
      char const* pName,
      int32_t iNice = (int32_t)(ProcedureThread::NiceNum::nice_null))
      : ProcedureThread(rLog, pName, iNice) {}
  AlterableThread() = default;
  virtual ~AlterableThread() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void cfgExecution(
      std::weak_ptr<AlterableThread::Execution> const& rwpExecution) {
    std::lock_guard<std::mutex> _l(mCfgLock);
    L_if(!isRunning()) mwpExecution = rwpExecution;  // unchangeable as running
  }

 protected:
  bool execution(void) override;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  mutable std::mutex mCfgLock;
  std::weak_ptr<AlterableThread::Execution> mwpExecution;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Executing Monitor and Timer
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class ExeMonitor;
class ExeTimer;

/******************************************************************************
 *
 ******************************************************************************/
class ExeTimer {
  friend class ExeMonitor;

 public:
  ExeTimer(uint64_t const& rID,
           uint64_t const& rNum,
           uint64_t const& rAttr,
           uint64_t const& rInfo,
           std::weak_ptr<ExeMonitor> const& rwpMonitor);
  virtual ~ExeTimer();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  inline bool hasAttribute(uint64_t const& attr) { return (mAttr & attr) > 0; }
  inline void timeoutEnable(void) { return timeoutEnable(0, nullptr, nullptr); }
  inline void timeoutEnable(char const* key, char const* info) {
    return timeoutEnable(0, key, info);
  }
  void timeoutEnable(int32_t const& ms, char const* key, char const* info);
  void timeoutDisable(void);
  void dump(void);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  uint64_t mID = 0;    // Timestamp in U-sec.
  uint64_t mNum = 0;   // the request/frame number in the most usage
  uint64_t mAttr = 0;  // the bit-field for filter
  uint64_t mInfo = 0;  // for user definied cookies
  uint32_t mPid = 0;   // the Process-ID while creation
  uint32_t mTid = 0;   // the Thread-ID while creation

 private:
  Utils::ULog::ULogTimeBombHandle mspTB = nullptr;
  std::weak_ptr<ExeMonitor> mwpMonitor;
};

/******************************************************************************
 *
 ******************************************************************************/
class ExeMonitor : public std::enable_shared_from_this<ExeMonitor> {
 public:
  explicit ExeMonitor(LogInfo const& rLog, char const* pName = nullptr)
      : mLog(rLog) {
    mOn = isEn(mLog);
    U_if(mOn && pName) mName += pName;
  }
  ExeMonitor() = delete;
  virtual ~ExeMonitor() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static bool isEn(LogInfo const& rLog) {
    return ((rLog.opt->logd_en) && (rLog.Lv >= LOG_LV1));
  }
  inline bool isOn(void) { return mOn; }
  inline std::shared_ptr<ExeTimer> createTimer(uint64_t const& rNum,
                                               uint64_t const& rAttr,
                                               uint64_t const& rInfo) {
    U_if(mOn) return createTimerImp(rNum, rAttr, rInfo);
    return nullptr;
  }
  inline std::shared_ptr<ExeTimer> getTimer(  // (rID == 0): get eldest timer
      uint64_t const& rID,                    // (rID != 0): get specific timer
      uint64_t const& rFilter = EXE_ATTR_ALL) {  // be used only for (rID == 0)
    U_if(mOn) return getTimerImp(rID, rFilter);
    return nullptr;
  }
  inline void deleteTimer(uint64_t const& rID) {
    U_if(mOn) deleteTimerImp(rID);
  }
  inline void dump(void) { U_if(mOn) dumpImp(); }

 private:
  std::shared_ptr<ExeTimer> createTimerImp(uint64_t const& rNum,
                                           uint64_t const& rAttr,
                                           uint64_t const& rInfo);
  std::shared_ptr<ExeTimer> getTimerImp(uint64_t const& rID,
                                        uint64_t const& rFilter);
  void deleteTimerImp(uint64_t const& rID);
  void dumpImp(void);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  LogInfo mLog;
  bool mOn = false;
  std::string mName = "";
  mutable std::mutex mLock;
  std::map<uint64_t, std::weak_ptr<ExeTimer>> mMap;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Information Dumper
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class MetadataDumper {
 public:
  explicit MetadataDumper(LogInfo const& rLog) : mLog(rLog) {}
  MetadataDumper() = default;
  virtual ~MetadataDumper() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static inline bool isCtrlOn(LogInfo const& rLog) {
    return (rLog.opt && (rLog.opt->MetaLog != LOG_META_CTRL_OFF));
  }
  inline void log(jobid_t id, IMetadata const* pMeta, char const* pInfo) {
    U_if(isCtrlOn(mLog)) logMeta(id, pMeta, pInfo);
  }

 protected:
  void logMeta(jobid_t id, IMetadata const* pMeta, char const* pInfo);
  void toStr(IMetadata::IEntry const& entry, std::string& str);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  LogInfo mLog;
};

/*
  This utility is designed to synchronize the camctrlJob's use count.
  Every request would be restructed in StreamJob.
  In StreamJob, it holds 2 reference count to camctrlJob.
  Before we finish this job and return to P1node. We should check this job
  is the last user in camctrl and let it go or we should wait until the other
  users finish the job.
*/

template <typename T>
class SyncHandle final {
 public:
  explicit SyncHandle(const std::shared_ptr<T>& ref)
    : mRefDone(ref)
    , mInitCnt(ref.use_count()) {}
  ~SyncHandle() = default;
  SyncHandle(const SyncHandle&) = delete;
  //
  void wait() {
    std::unique_lock<std::mutex> l(mtx);
    cv.wait(l, [this]{return done;});
  }
  //
  void trywait() {
    std::unique_lock<std::mutex> l(mtx);
    while (!cv.wait_for(l, 100ms, [this]{
      // camctrlJobber and camctrlJob
      return (mRefDone.use_count() == mInitCnt) && done;})) {
      MY_LOGW("count(%ld), done(%d), waiting 100ms timeout, try again...",
        mRefDone.use_count(), done);
    }
  }
  //
  void notify() {
    {
      std::lock_guard<std::mutex> l(mtx);
      done = true;
    }
    cv.notify_one();
  }

 private:
  std::weak_ptr<T> mRefDone;
  std::mutex mtx;
  std::condition_variable cv;
  bool done = false;
  int32_t mInitCnt;  // initial reference count
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_UTILITIES_H_
