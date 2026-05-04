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

#include "../../../../hw/camsys/cam_ctrl/EquipUtility/Utilities.h"

#include <sys/resource.h>
#include <sys/time.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ProcedureThread
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void ProcedureThread::enter(void) {
  std::string tag = mName;
  tag += ":enter";
  std::lock_guard<std::mutex> _l(mExeLock);
  LL1("%s:%p Act:%d Run:%d", tag.c_str(), this, getActive(), getRunning());
  CAM_TRACE_F_BEGIN(LOG_LV1, tag.c_str(), mLog.Id);
  U_if(getActive()) return;
  setActive(true);
  setRunning(false);
  mThreadFuture = mOptThreadPromise.emplace().get_future();
  std::thread(&ProcedureThread::threadLoop, this).detach();  // pthread_create
  CAM_TRACE_F_END();
  LL2("%s:%p Act:%d Run:%d OK", tag.c_str(), this, getActive(), getRunning());
}

/******************************************************************************
 *
 ******************************************************************************/
void ProcedureThread::exit(void) {
  std::string tag = mName;
  tag += ":exit";
  {
    std::lock_guard<std::mutex> _l(mExeLock);
    LL1("%s:%p Act:%d Run:%d", tag.c_str(), this, getActive(), getRunning());
    U_if(!getActive()) return;
    setRunning(false);
    setActive(false);
    LL2("%s:%p Act:%d Run:%d OK", tag.c_str(), this, getActive(), getRunning());
  }
  mExeCond.notify_all();
  CAM_TRACE_F_BEGIN(LOG_LV1, tag.c_str(), mLog.Id);
  if (mThreadFuture.valid()) {
    mThreadFuture.get();
  }
  CAM_TRACE_F_END();
}

/******************************************************************************
 *
 ******************************************************************************/
void ProcedureThread::start(void) {
  std::string tag = mName;
  tag += ":start";
  {
    std::lock_guard<std::mutex> _l(mExeLock);
    LL1("%s:%p Act:%d Run:%d", tag.c_str(), this, getActive(), getRunning());
    CAM_TRACE_F_BEGIN(LOG_LV1, tag.c_str(), mLog.Id);
    bool exist = getActive();
    setActive(true);
    setRunning(true);
    if (!exist) {
      mThreadFuture = mOptThreadPromise.emplace().get_future();
      std::thread(&ProcedureThread::threadLoop, this).detach();
    }
    CAM_TRACE_F_END();
    LL2("%s:%p Act:%d Run:%d OK", tag.c_str(), this, getActive(), getRunning());
  }
  mExeCond.notify_all();
}

/******************************************************************************
 *
 ******************************************************************************/
void ProcedureThread::stop(void) {
  std::string tag = mName;
  tag += ":stop";
  {
    std::lock_guard<std::mutex> _l(mExeLock);
    LL1("%s:%p Act:%d Run:%d", tag.c_str(), this, getActive(), getRunning());
    CAM_TRACE_F_BEGIN(LOG_LV1, tag.c_str(), mLog.Id);
    setRunning(false);
    CAM_TRACE_F_END();
    LL2("%s:%p Act:%d Run:%d OK", tag.c_str(), this, getActive(), getRunning());
  }
  mExeCond.notify_all();
}

/******************************************************************************
 *
 ******************************************************************************/
void ProcedureThread::threadLoop() {
  mOptThreadPromise->set_value_at_thread_exit();
  {
    int32_t const for_self_pid = 0;
    if (!mName.empty())
      pthread_setname_np(pthread_self(), mName.c_str());
    if (mNice != (int32_t)(NiceNum::nice_null))
      setpriority(PRIO_PROCESS, for_self_pid, mNice);
    int32_t priority = getpriority(PRIO_PROCESS, for_self_pid);
    LL("self[%p] name[%s] nice(%d) priority(%d)",
        static_cast<void*>(this), mName.c_str(),
        mNice, priority);
  }
  auto go = [&](void) -> bool { return (getRunning() || !getActive()); };
  auto looping = [&](void) -> bool {
    std::lock_guard<std::mutex> _l(mExeLock);
    return getActive();
  };
  while (looping()) {
    {
      std::unique_lock<std::mutex> _l(mExeLock);
      int32_t cnt = 0;  // counting of stay-here
      while (!mExeCond.wait_for(_l, std::chrono::milliseconds(100), go))
        LL_2(mLog.Lv, mLog.Id, "[Standby::%s] Act:%d Run:%d Cnt:%d",
             mName.c_str(), getActive(), getRunning(), ++cnt);
    }
    if (!looping())
      break;
    if (!execution())
      break;
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// AlterableThread
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
bool AlterableThread::execution(void) {
  std::shared_ptr<AlterableThread::Execution> spExe = nullptr;
  {
    std::lock_guard<std::mutex> _l(mCfgLock);
    spExe = mwpExecution.lock();
  }
  L_if(spExe) return spExe->execution();
  return false;  // exit
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ExeTimer
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
ExeTimer::ExeTimer(uint64_t const& rID,
                   uint64_t const& rNum,
                   uint64_t const& rAttr,
                   uint64_t const& rInfo,
                   std::weak_ptr<ExeMonitor> const& rwpMonitor)
    : mID(rID), mNum(rNum), mAttr(rAttr), mInfo(rInfo), mwpMonitor(rwpMonitor) {
  mPid = static_cast<int32_t>(getpid());
  mTid = static_cast<int32_t>(gettid());
#if 0
  LL("[CTOR] ID(x%016" PRIx64 ") Num(x%016" PRIx64 ") Attr(x%" PRIx64
     ") Info(x%" PRIx64 ")",
     mID, mNum, mAttr, mInfo);
#endif
  // mspTB.reset();
}

/******************************************************************************
 *
 ******************************************************************************/
ExeTimer::~ExeTimer(void) {
#if 0
  LL("[DTOR] ID(x%016" PRIx64 ") Num(x%016" PRIx64 ") Attr(x%" PRIx64
     ") Info(x%" PRIx64 ")",
     mID, mNum, mAttr, mInfo);
#endif
  std::shared_ptr<ExeMonitor> spMonitor = mwpMonitor.lock();
  L_if(spMonitor) spMonitor->deleteTimer(mID);
}

/******************************************************************************
 *
 ******************************************************************************/
void ExeTimer::timeoutEnable(int32_t const& ms,
                             char const* key,
                             char const* info) {
  char const* tb_key = (key) ? key : CAMSYS_TB_DEF_KEY;
  int32_t tb_ms = (ms) ? ms : CAMSYS_TB_QUICK_MS;
  char note[512] = {0};
  U_if(0 > snprintf(note, sizeof(note),
          "Num(x%" PRIx64 ")=(%d|%d) Attr(x%" PRIx64 ") ",
          mNum, JOB2PFX(mNum), JOB2REQ(mNum), mAttr)) {
      MY_LOGW("snprintf failed");
  }
  std::string tb_info = note;
  if (info) {
    tb_info += "(";
    tb_info += info;
    tb_info += ")";
  }
  mspTB = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(Utils::ULog::MOD_P1NODE_BASIC,
                                           tb_key,
                                           (tb_ms >> 1), tb_ms, tb_ms, "%s",
                                           tb_info.c_str());
}

/******************************************************************************
 *
 ******************************************************************************/
void ExeTimer::timeoutDisable(void) {
  mspTB.reset();
}

/******************************************************************************
 *
 ******************************************************************************/
void ExeTimer::dump(void) {
  LL("Trigger_Executing_Monitor_Dump - by - Num(x%016" PRIx64 ") Attr(x%" PRIx64
     ") Info(x%" PRIx64 ") ID(%" PRId64 ")",
     mNum, mAttr, mInfo, mID);
  std::shared_ptr<ExeMonitor> spMonitor = mwpMonitor.lock();
  L_if(spMonitor) spMonitor->dump();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ExeMonitor
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ExeTimer> ExeMonitor::createTimerImp(uint64_t const& rNum,
                                                     uint64_t const& rAttr,
                                                     uint64_t const& rInfo) {
  auto gen_key = [&](void) -> uint64_t {
    struct timeval tv = {0, 0};
    gettimeofday(&tv, NULL);
    uint64_t key = ((tv.tv_sec * (1000000LL)) + tv.tv_usec);
    while (mMap.find(key) != mMap.end())
      key++;
    return key;
  };
  //
  std::lock_guard<std::mutex> _l(mLock);
  uint64_t nKey = gen_key();
  std::shared_ptr<ExeTimer> spTimer =
      std::make_shared<ExeTimer>(nKey, rNum, rAttr, rInfo, shared_from_this());
  mMap[nKey] = spTimer;
  LL2("Name[%s] Size(%zu) Num(x%016" PRIx64 ") Attr(x%" PRIx64
      ") Info(x%" PRIx64 ")",
      mName.c_str(), mMap.size(), rNum, rAttr, rInfo);
  return spTimer;
}

/******************************************************************************
 *
 ******************************************************************************/
std::shared_ptr<ExeTimer> ExeMonitor::getTimerImp(uint64_t const& rID,
                                                  uint64_t const& rFilter) {
  std::shared_ptr<ExeTimer> spTimer = nullptr;
  LL0("Name[%s] Size(%zu) find(x%" PRIx64 ") filter(x%" PRIx64 ") +++",
      mName.c_str(), mMap.size(), rID, rFilter);
  {
    std::lock_guard<std::mutex> _l(mLock);
    auto it = mMap.begin();
    if (it != mMap.end()) {
      if (rID != 0) {
        it = mMap.find(rID);
      } else if (rFilter != EXE_ATTR_ALL) {
        while (it != mMap.end()) {
          std::shared_ptr<ExeTimer> spT = (it->second).lock();
          L_if(spT && ((spT->mAttr & rFilter) > 0)) break;
          it++;  // try the next record
        }
      }  // else rFilter == EXE_ATTR_ALL, return the first, w/o filter, it=begin
    }
    if (it != mMap.end()) {
      spTimer = (it->second).lock();
      LL0("Timer-FOUND SP(%p)", spTimer.get());
    } else {
      LL0("Timer-NOT-FOUND");
    }
  }  // DO-NOT dump within locking-scope
  if (spTimer)
    spTimer->dump();
  else
    dumpImp();
  LL0("Name[%s] Size(%zu) find(x%" PRIx64 ") filter(x%" PRIx64 ") ---",
      mName.c_str(), mMap.size(), rID, rFilter);
  return spTimer;
}

/******************************************************************************
 *
 ******************************************************************************/
void ExeMonitor::deleteTimerImp(uint64_t const& rID) {
  std::lock_guard<std::mutex> _l(mLock);
  mMap.erase(rID);
}

/******************************************************************************
 *
 ******************************************************************************/
void ExeMonitor::dumpImp(void) {
  char pfx[32] = {0};  // HH:MM:SS.UUUUUU_PPPPP-TTTTT // LEN=27
  int32_t sz = sizeof(pfx);
  auto update = [&](uint64_t const& us, uint32_t const& pid,
                    uint32_t const& tid) -> void {
    memset(pfx, 0, sz);
    struct tm tm;
    struct timeval tv = {0, 0};
    tv.tv_sec = (us / 1000000LL);
    tv.tv_usec = (us % 1000000LL);
    if ((localtime_r(&(tv.tv_sec), &tm)) == nullptr) {
      U_if(0 > snprintf(pfx, sz, "%s", "NO_LOCAL_TIME")) {
        MY_LOGW("snprintf failed");
        return;
      }
    } else {
      U_if(strftime(pfx, sz, "%H:%M:%S", &tm) == 0) {
        MY_LOGW("strftime failed");
        return;
      }
    }
    int32_t len = strlen(pfx);
    U_if(0 > snprintf(pfx + len, sz - len, ".%06ld_%05d-%05d", (tv.tv_usec),
                      pid, tid)) {
      MY_LOGW("snprintf append failed");
      return;
    }
  };
  std::lock_guard<std::mutex> _l(mLock);
  LL0("++++++++ ++++++++ <ExeDmp:%s> [%zu] ++++++++ ++++++++", mName.c_str(),
      mMap.size());
  for (auto it : mMap) {
    std::shared_ptr<ExeTimer> spT = it.second.lock();
    U_if(!spT) continue;
    update(spT->mID, spT->mPid, spT->mTid);
    LL0("[ %s Num(x%016" PRIx64 ") Attr(x%" PRIx64 ") Info(x%" PRIx64
        ") ID(%" PRId64 ") ]",
        pfx, spT->mNum, spT->mAttr, spT->mInfo, spT->mID);
  }
  LL0("======== ======== <ExeDmp:%s> [%zu] ======== ========", mName.c_str(),
      mMap.size());
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// MetadataDumper
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
#undef CC_FMT_MUINT8
#define CC_FMT_MUINT8(v) "%d ", v
#undef CC_FMT_MINT32
#define CC_FMT_MINT32(v) "%d ", v
#undef CC_FMT_MINT64
#define CC_FMT_MINT64(v) "%" PRId64 " ", v
#undef CC_FMT_MFLOAT
#define CC_FMT_MFLOAT(v) "%f ", v
#undef CC_FMT_MDOUBLE
#define CC_FMT_MDOUBLE(v) "%lf ", v
#undef CC_FMT_MPoint
#define CC_FMT_MPoint(v) "%d,%d ", v.x, v.y
#undef CC_FMT_MSize
#define CC_FMT_MSize(v) "%dx%d ", v.w, v.h
#undef CC_FMT_MRect
#define CC_FMT_MRect(v) "%d,%d_%dx%d ", v.p.x, v.p.y, v.s.w, v.s.h
#undef CC_FMT_MRational
#define CC_FMT_MRational(v) "%d:%d ", v.numerator, v.denominator
#undef CC_FMT_Memory
#define CC_FMT_Memory(v) "[%zu] ", v.size()
#undef CC_META_CASE_STR
#define CC_META_CASE_STR(T)                          \
  case NSCam::TYPE_##T: {                            \
    for (size_t i = 0; i < entry.count(); ++i) {     \
      T value = entry.itemAt(i, Type2Type<T>());     \
      memset(buf, 0, sizeof(buf));                   \
      U_if(0 > snprintf(buf, sizeof(buf), CC_FMT_##T(value))) { \
        MY_LOGW("snprintf failed");                  \
      }                                              \
      str.append(buf);                               \
    }                                                \
  } break;

/******************************************************************************
 *
 ******************************************************************************/
void MetadataDumper::toStr(IMetadata::IEntry const& entry, std::string& str) {
  typedef IMetadata::Memory Memory;
  char buf[256] = {0};
  U_if(0 > snprintf(buf, sizeof(buf), "[TAG:0x%X _%d #%d]={ ",
          entry.tag(), entry.type(),
          entry.count())) {
      MY_LOGW("snprintf failed");
  }
  str.append(buf);
  switch (entry.type()) {
    CC_META_CASE_STR(MUINT8);
    CC_META_CASE_STR(MINT32);
    CC_META_CASE_STR(MINT64);
    CC_META_CASE_STR(MFLOAT);
    CC_META_CASE_STR(MDOUBLE);
    CC_META_CASE_STR(MPoint);
    CC_META_CASE_STR(MSize);
    CC_META_CASE_STR(MRect);
    CC_META_CASE_STR(MRational);
    CC_META_CASE_STR(Memory);
    case NSCam::TYPE_IMetadata:
      str += "metadata ... ";
      break;
    default:
      memset(buf, 0, sizeof(buf));
      U_if(0 > snprintf(buf, sizeof(buf), "UNKNOWN_%d", entry.type())) {
        MY_LOGW("snprintf failed");
      }
      str.append(buf);
      break;
  }
  str += "}";
}

/******************************************************************************
 *
 ******************************************************************************/
void MetadataDumper::logMeta(jobid_t id,
                             IMetadata const* pMeta,
                             char const* pInfo) {
  uint32_t tag = mLog.opt->MetaLog;
  if ((pMeta == nullptr) || (pInfo == nullptr))
    return;
  if (pMeta->count() == 0) {  // handle empty case
    std::string str;
    char buf[256] = {0};
    U_if(0 > snprintf(buf, sizeof(buf), JID_STR "[%s] metadata.count(0)",
      JID_NUM(id), pInfo)) {
      MY_LOGW("snprintf failed");
    }
    str.append(buf);
    if (!LOG_META_PRINT_ALL(tag)) {
      memset(buf, 0, sizeof(buf));
      U_if(0 > snprintf(buf, sizeof(buf), " - while find MetaTag[0x%X=%d]",
        tag, tag)) {
        MY_LOGW("snprintf failed");
      }
      str.append(buf);
    }
    LL0("%s", str.c_str());
    return;
  }
  std::vector<std::string> set;
  if (LOG_META_PRINT_ALL(tag)) {
    for (uint32_t i = 0; i < pMeta->count(); ++i) {
      std::string metaInfo;
      toStr(pMeta->entryAt(i), metaInfo);
      set.emplace_back(std::move(metaInfo));
    }
  } else {  // find specific tag
    bool found = false;
    for (uint32_t i = 0; i < pMeta->count(); ++i) {
      if (tag == pMeta->entryAt(i).tag()) {
        found = true;
        std::string metaInfo;
        char buf[256] = {0};
        U_if(0 > snprintf(buf, sizeof(buf), "Found-MetaTag[0x%X=%d] ",
          tag, tag)) {
          MY_LOGW("snprintf failed");
        }
        metaInfo.append(buf);
        toStr(pMeta->entryAt(i), metaInfo);
        set.emplace_back(std::move(metaInfo));
        break;
      }
    }
    if ((tag != 0) && (!found)) {
      LL0(JID_STR "[%s] NotFound-MetaTag[0x%X=%d]", JID_NUM(id), pInfo, tag,
          tag);
      return;
    }
  }
  if (tag != LOG_META_CTRL_PRINTALL_ONE_PER_LINE) {  // compressed-printing
    int32_t const num_line = 800, total = set.size();
    int32_t count = 0, preCnt = 1;
    bool appendable = true;
    std::string msg;
    auto it = set.begin();
    while (it != set.end()) {
      int len = msg.length();
      if ((len + it->length()) < num_line) {
        msg += (*it++);
        ++count;
      } else if (len == 0 &&
                 it->length() >= num_line) {  // For length too long case
        msg += (*it++);
        ++count;
        appendable = false;
      } else {
        appendable = false;
      }
      if (!appendable || count == total) {
        LL0(JID_STR "[%s] [%03d~%03d/%03d] %s", JID_NUM(id), pInfo, preCnt,
            count, total, msg.c_str());  // print on the same line
        preCnt = count + 1;
        msg.clear();
        appendable = true;
      }
    }
  } else {
    for (auto const& sub : set)
      LL0(JID_STR "[%s] %s", JID_NUM(id), pInfo, sub.c_str());
  }
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
