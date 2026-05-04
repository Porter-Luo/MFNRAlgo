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

#ifndef HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLE_SETTLE_H_
#define HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLE_SETTLE_H_

#include <memory>
#include <string>

#include "../EquipUtility/ScopeLogger.h"
#include "../EquipUtility/Utilities.h"
#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class Handle_Settle {
 public:
  class Status {
   public:
    Status() = default;
    virtual ~Status() = default;
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    inline void setLog(LogInfo const& rLog) { mLog = rLog; }
    inline void lock(void) { mLock.lock(); }
    inline void unlock(void) { mLock.unlock(); }
    inline void incExeCnt(void) { mExeCnt++; }
    inline void decExeCnt(void) { mExeCnt--; }
    inline int32_t getExeCnt(void) {
      return mExeCnt.load(std::memory_order_acquire);
    }
    inline bool isActive(void) {
      return mActive.load(std::memory_order_acquire);
    }
    inline void setActive(void) {
      mActive.store(true, std::memory_order_release);
    }
    void setInactiveAndWaitExeEnd(std::string const& rStr);

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   public:
    mutable std::mutex mLock;
    std::condition_variable mCond;

   private:
    LogInfo mLog;
    std::atomic<bool> mActive = false;
    std::atomic<int32_t> mExeCnt = 0;
  };

 public:
  class AutoNoteOnExe {
   public:
    explicit AutoNoteOnExe(std::shared_ptr<Handle_Settle::Status>& rspStatus)
        : mspStatus(rspStatus) {  // after mspStatus->lock(), under locking
      U_if(!mspStatus) return;
      mspStatus->incExeCnt();
    }
    virtual ~AutoNoteOnExe() {  // for performance, not call mspStatus->lock()
      U_if(!mspStatus) return;  // setInactiveAndWaitExeEnd repeatedly checking
      mspStatus->decExeCnt();
      if (!mspStatus->isActive())
        mspStatus->mCond.notify_all();
    }
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    std::shared_ptr<Handle_Settle::Status> mspStatus;
  };

 public:
  Handle_Settle() { mspStatus = std::make_shared<Handle_Settle::Status>(); }
  virtual ~Handle_Settle() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  void log(void);
  inline void setup(LogInfo const& rLog, const char* cStr, const char* cKey) {
    L_if(cStr) mName = cStr;
    L_if(cKey) mTbExtKey = cKey;
    mLog = rLog;
    mbEnExeTime = (mLog.Lv >= LOG_LV2);
    L_if(mspStatus) mspStatus->setLog(mLog);
    mspMetaDump.reset();
    U_if(MetadataDumper::isCtrlOn(mLog)) mspMetaDump =
        std::make_shared<MetadataDumper>(mLog);
    LL2("Handle_Settle::setup[%s] key[%s]", mName.c_str(), mTbExtKey.c_str());
  }

 protected:
  inline void logMeta(jobid_t id, IMetadata const* pMeta, char const* pInfo) {
    U_if(mspMetaDump) mspMetaDump->log(id, pMeta, pInfo);
  }
  inline std::shared_ptr<Handle_Settle::Status>& getStatus(void) {
    return mspStatus;
  }
  inline void statusLock(void) {
    if (mspStatus)
      mspStatus->lock();
  }
  inline void statusUnlock(void) {
    if (mspStatus)
      mspStatus->unlock();
  }
  inline bool isActive(void) {
    L_if(mspStatus) return mspStatus->isActive();
    return false;
  }
  inline void setActive(void) {
    if (mspStatus)
      mspStatus->setActive();
  }
  inline void setInactiveAndWaitExeEnd(void) {
    if (mspStatus)
      mspStatus->setInactiveAndWaitExeEnd(mName);
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;
  std::string mName = "";
  //
  bool mbEnExeTime = false;
  bool mbEnTrace = ((NSCam::Utils::Properties::property_get_int32(
                        CC_CMD_STR_DISABLE_HANDLE_GATE_TRACE,
                        CC_CMD_VAL_DISABLE_HANDLE_GATE_TRACE))
                        ? false
                        : true);
  bool mbEnAllTb = ((NSCam::Utils::Properties::property_get_int32(
                        CC_CMD_STR_ENABLE_HANDLE_GATE_ALL_TB,
                        CC_CMD_VAL_ENABLE_HANDLE_GATE_ALL_TB))
                        ? true
                        : false);  // ALL-TB Forced-ON, TbKey will be kTbKeyExt
  int32_t const kTbKeyOff = 0;     // TB not enabled
  int32_t const kTbKeyDef = 1;     // TB enabled with Default Keyword
  int32_t const kTbKeyExt = 2;     // TB enabled with External-Module Keyword
  int32_t const kTbMsReq = 55000;  // 55000ms = 55sec
  int32_t const kTbMsFun = 3000;  // 3000ms = 3sec
  int32_t const kTbMsFun_aaa = 1500;  // 1500ms = 1.5sec
  int32_t const kTbMsStopFun = 1500;
  int32_t const kTbWMsFun_aaa = 400;  // 400ms = 0.4sec
  int32_t const kTraceLevel = 1;
  int32_t mbTraceDebug = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p1.enable_systrace_log", 0);
  std::string mTbDefKey = "PipelineNode=P1Node";
  std::string mTbExtKey = "CAMSYS";
  //
  std::shared_ptr<Handle_Settle::Status> mspStatus = nullptr;
  std::shared_ptr<MetadataDumper> mspMetaDump = nullptr;
};

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#ifdef HANDLE_SETUP
#undef HANDLE_SETUP
#endif
#define HANDLE_SETUP(log, str, key)    \
  Handle_Settle::setup(log, str, key); \
  mLog = log;

#ifdef HANDLE_PROCESS_PROTECT
#undef HANDLE_PROCESS_PROTECT
#endif
#define HANDLE_PROCESS_PROTECT(ret)                                        \
  Handle_Settle::statusLock();                                             \
  U_if(!Handle_Settle::isActive()) {                                       \
    Handle_Settle::statusUnlock();                                         \
    return ret;                                                            \
  }                                                                        \
  Handle_Settle::AutoNoteOnExe _AutoNoteOnExe(Handle_Settle::getStatus()); \
  Handle_Settle::statusUnlock();

/******************************************************************************
 *
 ******************************************************************************/
#ifdef HANDLE_GATE_OUT
#undef HANDLE_GATE_OUT
#endif
#define HANDLE_GATE_OUT(tb_key, tb_wms, tb_ms, caller, info, lv)              \
  {                                                                           \
    std::shared_ptr<ScopeLog_ExeTime> et = nullptr;                           \
    auto tb_key_ = tb_key, tb_ms_ = tb_ms, tm_wms = tb_wms;                   \
    if (Handle_Settle::mbEnExeTime)                                           \
      et = std::make_shared<ScopeLog_ExeTime>(mLog, caller, info, LOG_LV0);   \
    Utils::ULog::ULogTimeBombHandle tb = nullptr;                             \
    if ((Handle_Settle::mbEnAllTb) ||                                         \
        ((mLog.opt->logd_en) && (mLog.Lv >= LOG_LV1) &&                       \
         ((tb_key_) != Handle_Settle::kTbKeyOff) && ((tb_ms_) > 0)))          \
      tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(                                  \
          Utils::ULog::MOD_P1NODE_BASIC,                                      \
          (((Handle_Settle::mbEnAllTb) ||                                     \
            ((tb_key_) == Handle_Settle::kTbKeyExt))                          \
               ? (((Handle_Settle::mTbExtKey + " ") + caller).c_str())        \
               : (((Handle_Settle::mTbDefKey + " ") + caller).c_str())),      \
          tb_wms, tb_ms_, tb_ms_, caller " " P64_STR, P64_NUM(info));  \
    CAM_ULOGM_DTAG_BEGIN(((Handle_Settle::mbEnTrace) && CAM_TRACE_ENABLED()   \
                          && (lv > 0)),                                       \
                         caller "|Ix:%" PRIx64 " Id:%" PRId64                 \
                                " PFX:%d REQ:%d",                             \
                         ((int64_t)(info)), ((int64_t)(info)),                \
                         JOB2PFX((int64_t)(info)), JOB2REQ((int64_t)(info)))
#ifdef HANDLE_GATE_RET
#undef HANDLE_GATE_RET
#endif
#define HANDLE_GATE_RET() \
  CAM_ULOGM_DTAG_END()    \
  }
/******************************************************************************
 *
 ******************************************************************************/
#ifdef HANDLE_GATE_SF_OUT
#undef HANDLE_GATE_SF_OUT
#endif
#define HANDLE_GATE_SF_OUT(tb_key, tb_ms, caller, info, lv, sensorId)          \
  {                                                                           \
    std::shared_ptr<ScopeLog_ExeTime> et = nullptr;                           \
    if (Handle_Settle::mbEnExeTime)                                           \
      et = std::make_shared<ScopeLog_ExeTime>(mLog, caller, info, LOG_LV0);   \
    Utils::ULog::ULogTimeBombHandle tb = nullptr;                             \
    if ((Handle_Settle::mbEnAllTb) ||                                         \
        ((mLog.opt->logd_en) && (mLog.Lv >= LOG_LV1) &&                       \
         ((tb_key) != Handle_Settle::kTbKeyOff) && ((tb_ms) > 0)))            \
      tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(                                  \
          Utils::ULog::MOD_P1NODE_BASIC,                                      \
          (((Handle_Settle::mbEnAllTb) ||                                     \
            ((tb_key) == Handle_Settle::kTbKeyExt))                           \
               ? (((Handle_Settle::mTbExtKey + " ") + caller).c_str())        \
               : (((Handle_Settle::mTbDefKey + " ") + caller).c_str())),      \
          (tb_ms >> 1), tb_ms, tb_ms, caller " " P64_STR, P64_NUM(info));     \
    CAM_ULOGM_DTAG_BEGIN(((Handle_Settle::mbEnTrace) && CAM_TRACE_ENABLED()   \
                          && (lv > 0)),                                       \
                         "Cam::%d@" caller "|Ix:%" PRIx64 " Id:%" PRId64      \
                                " PFX:%d REQ:%d",                             \
                         sensorId,                                            \
                         ((int64_t)(info)), ((int64_t)(info)),                \
                         JOB2PFX((int64_t)(info)), JOB2REQ((int64_t)(info)))
#ifdef HANDLE_GATE_SF_RET
#undef HANDLE_GATE_SF_RET
#endif
#define HANDLE_GATE_SF_RET() \
  CAM_ULOGM_DTAG_END()    \
  }
/******************************************************************************
 *
 ******************************************************************************/
#ifdef HANDLE_GATE_SFR_OUT
#undef HANDLE_GATE_SFR_OUT
#endif
#define HANDLE_GATE_SFR_OUT(tb_key, tb_ms, caller, info, lv, sensorId, ret)   \
  {                                                                           \
    std::shared_ptr<ScopeLog_ExeTime> et = nullptr;                           \
    if (Handle_Settle::mbEnExeTime)                                           \
      et = std::make_shared<ScopeLog_ExeTime>(mLog, caller, info, LOG_LV0);   \
    Utils::ULog::ULogTimeBombHandle tb = nullptr;                             \
    if ((Handle_Settle::mbEnAllTb) ||                                         \
        ((mLog.opt->logd_en) && (mLog.Lv >= LOG_LV1) &&                       \
         ((tb_key) != Handle_Settle::kTbKeyOff) && ((tb_ms) > 0)))            \
      tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(                                  \
          Utils::ULog::MOD_P1NODE_BASIC,                                      \
          (((Handle_Settle::mbEnAllTb) ||                                     \
            ((tb_key) == Handle_Settle::kTbKeyExt))                           \
               ? (((Handle_Settle::mTbExtKey + " ") + caller).c_str())        \
               : (((Handle_Settle::mTbDefKey + " ") + caller).c_str())),      \
          (tb_ms >> 1), tb_ms, tb_ms, caller " " P64_STR, P64_NUM(info));     \
    CAM_ULOGM_DTAG_BEGIN(((Handle_Settle::mbEnTrace) && CAM_TRACE_ENABLED()   \
                          && (lv > 0)),                                       \
                         "Cam::%d@" caller " ret:%" PRId32                    \
                                "|Ix:%" PRIx64 " Id:%" PRId64                 \
                                " PFX:%d REQ:%d",                             \
                         sensorId, ret,                                       \
                         ((int64_t)(info)), ((int64_t)(info)),                \
                         JOB2PFX((int64_t)(info)), JOB2REQ((int64_t)(info)))
#ifdef HANDLE_GATE_SFR_RET
#undef HANDLE_GATE_SFR_RET
#endif

#define HANDLE_GATE_SFR_RET() \
  CAM_ULOGM_DTAG_END()    \
  }
};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_HANDLEMODULE_HANDLE_SETTLE_H_
