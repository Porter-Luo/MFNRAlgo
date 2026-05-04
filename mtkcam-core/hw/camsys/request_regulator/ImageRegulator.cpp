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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#define LOG_TAG "ImagetRegulator"

#include "request_regulator/ImageRegulator.h"

#include <pthread.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <unistd.h>

#include <memory>
#include <string>

#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Backtrace.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Running-Time Command control-string and default-value
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
#define RR_CMD_STR_SET_LOG_LEVEL "vendor.debug.camera.request_regulator.log_en"
#define RR_CMD_VAL_SET_LOG_LEVEL (0)
//
#define RR_CMD_STR_ACTIVE_IOD "vendor.debug.camera.request_regulator.activeIOD"
#define RR_CMD_VAL_ACTIVE_IOD (0)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// Log Macro
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
CAM_ULOG_DECLARE_MODULE_ID(MOD_DEFAULT_PIPELINE_MODEL);
//
#undef MY_LOGV
#undef MY_LOGD
#undef MY_LOGI
#undef MY_LOGW
#undef MY_LOGE
#undef MY_LOGF
#undef MY_LOGA
//
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGM_FATAL("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(cond, fmt, arg...) \
  CAM_ULOGM_ASSERT(cond, "[%s] " fmt, __FUNCTION__, ##arg)
//
#ifdef __FE__
#undef __FE__
#endif
#define __FE__ \
  strrchr(__FILE__, '/') ? (strrchr(__FILE__, '/') + 1) : (__FILE__)
#ifdef RR_FMT
#undef RR_FMT
#endif
#define RR_FMT "[RR::%d] "
//
#define LLL(id, fmt, arg...)                                     \
  do {                                                           \
    MY_LOGD("[%s#%d] " RR_FMT fmt, __FE__, __LINE__, id, ##arg); \
  } while (0)
#define LL_AS(cond, ...) \
  if ((cond))            \
    LLL(__VA_ARGS__);
//
#ifdef LL0
#undef LL0
#endif
#define LL0(...) LL_AS(((mlogLv) >= 0), mOpenId, __VA_ARGS__);

#ifdef LL1
#undef LL1
#endif
#define LL1(...) LL_AS(((mlogLv) >= 1), mOpenId, __VA_ARGS__);

#ifdef LL2
#undef LL2
#endif
#define LL2(...) LL_AS(((mlogLv) >= 2), mOpenId, __VA_ARGS__);

#ifdef LL3
#undef LL3
#endif
#define LL3(...) LL_AS(((mlogLv) >= 3), mOpenId, __VA_ARGS__);

/******************************************************************************
 *
 ******************************************************************************/
#ifdef REGULATOR_LIKELY
#undef REGULATOR_LIKELY
#endif
#define REGULATOR_LIKELY(exp) (__builtin_expect(!!(exp), 1))

#ifdef REGULATOR_UNLIKELY
#undef REGULATOR_UNLIKELY
#endif
#define REGULATOR_UNLIKELY(exp) (__builtin_expect(!!(exp), 0))

#ifdef L_if
#undef L_if
#endif
#define L_if(exp) if (REGULATOR_LIKELY(exp))

#ifdef U_if
#undef U_if
#endif
#define U_if(exp) if (REGULATOR_UNLIKELY(exp))

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ImageRequestRegulator implement
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
bool ImageRequestRegulator::config(IRequestCondition* p_cond
                                   __attribute__((unused)),
                                   intptr_t data __attribute__((unused))) {
  // IOD Regulator: no need for IRequestCondition (3A)
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
bool ImageRequestRegulator::config(IRequestProcedure* p_proc,
                                   intptr_t data __attribute__((unused))) {
  // std::lock_guard<std::mutex> autoLock(m_public_lk);
  U_if(getRegulatorState() != RegulatorStage::idle) {
    MY_LOGW("stage(%d) is not allowed !", getRegulatorState());
    return false;
  }
  mlogLv = NSCam::Utils::Properties::property_get_int32(
      RR_CMD_STR_SET_LOG_LEVEL, RR_CMD_VAL_SET_LOG_LEVEL);
  mbActive = NSCam::Utils::Properties::property_get_int32(
      RR_CMD_STR_ACTIVE_IOD, RR_CMD_VAL_ACTIVE_IOD);
  mpProcedure = p_proc;
  mpSofListener =
      mpProcedure->createEvtListener(IRequestProcedure::IEvtListener::ID_SOF);
  //
  L_if(mpProcedure && mpSofListener)
      setRegulatorState(RegulatorStage::config_done);
  MY_LOGI("stage(%d)/proc(%p)/sof(%p)", getRegulatorState(), mpProcedure,
          mpSofListener);
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::start(void) {
  // std::lock_guard<std::mutex> autoLock(m_public_lk);
  U_if(getRegulatorState() != RegulatorStage::config_done) {
    MY_LOGW("stage(%d) is not allowed !", getRegulatorState());
    return;
  }
  // create thread
  mbThdEnable.store(true, std::memory_order_release);
  mSofEnQThd = std::thread(&ImageRequestRegulator::onThreadLoop, this);
  //
  setRegulatorState(RegulatorStage::common_on);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::stop(void) {
  // std::lock_guard<std::mutex> autoLock(m_public_lk);
  U_if(getRegulatorState() != RegulatorStage::common_on) {
    MY_LOGW("stage(%d) is not allowed !", getRegulatorState());
    return;
  }

  int32_t retry = 0;
  mbThdEnable.store(false, std::memory_order_release);

  while (mbThdRun.load(std::memory_order_acquire) && retry < 10) {
    if (mpSofListener)
      mpSofListener->signal(0);
    ++retry;
    LL1("sof signal(%d)", retry);
    usleep(1000);
  }
  // Failed case
  U_if(mbThdRun.load(std::memory_order_acquire)) {
    std::string bt;
    NSCam::Utils::Backtrace::unwindThreadBT(static_cast<pid_t>(mTid), &bt);
    MY_LOGW("%s", bt.c_str());
  }
  if (mSofEnQThd.joinable())
    mSofEnQThd.join();

  if (mpProcedure)
    mpProcedure->destroyEvtListener(mpSofListener);
  mpProcedure = nullptr;
  mpSofListener = nullptr;
  mProcessedCount = 0;
  mEnqDiff = 0;
  //
  setRegulatorState(RegulatorStage::idle);
  LL1("---");
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::enrollRequest(int64_t const& req_id,
                                          intptr_t data
                                          __attribute__((unused))) {
  U_if(getRegulatorState() != RegulatorStage::common_on) {
    MY_LOGW("stage(%d) is not allowed !", getRegulatorState());
    return;
  }
  {
    std::lock_guard<std::mutex> autoLock(mReqSetLock);
    mRequestSet.emplace_back(req_id);
  }
  if (mbActive)
    doHintEnQ();
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::informReady(int64_t const& req_id
                                        __attribute__((unused)),
                                        intptr_t data __attribute__((unused))) {
  // IOD Regulator: request should already ready when enrollRequest()
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::informCount(int32_t count) {
  U_if(getRegulatorState() != RegulatorStage::common_on) {
    MY_LOGW("stage(%d) is not allowed !", getRegulatorState());
    return;
  }
  LL2("mProcessedCount(%d) -> count(%d)", mProcessedCount, count);
  mProcessedCount = count;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::notifyAbandon(void) {
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
bool ImageRequestRegulator::available(void) {
  U_if(getRegulatorState() != RegulatorStage::common_on) {
    MY_LOGW("stage(%d) is not allowed !", getRegulatorState());
    return false;
  }
  if (mbActive)
    return getRequestSetSizeWithLock() <= 0;
  return getRequestSetSizeWithLock() <= 1;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ImageRequestRegulator private function
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::changeThreadSetting(const char* thread_name) {
  // (1) set name
  ::prctl(PR_SET_NAME, thread_name, 0, 0, 0);
  //
  struct sched_param sched_p;
  ::sched_getparam(0, &sched_p);

  // (2) set policy/priority
  int const policy = SCHED_OTHER;
  int const priority = NICE_CAMERA_P1_ENQUE;
  //  set
  sched_p.sched_priority = priority;  //  Note: "priority" is nice value.
  ::sched_setscheduler(0, policy, &sched_p);
  ::setpriority(PRIO_PROCESS, 0, priority);
  //  get
  sched_p.sched_priority = ::getpriority(PRIO_PROCESS, 0);

  mtkcam_perfctrl_set_affinity();

  //
  LL0("tid(%d), policy:(expect, result)=(%d, %d), priority:(expect, "
      "result)=(0x%08x, 0x%08x)",
      ::gettid(), policy, ::sched_getscheduler(0), priority,
      sched_p.sched_priority);
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::onThreadLoop() {
  changeThreadSetting("IODRR_Sof_EnQ");
  mbThdRun.store(true, std::memory_order_release);
  IRequestProcedure::IEvtListener::MsgRes msg;
  mTid = ::gettid();

  while (mbThdEnable.load(std::memory_order_acquire)) {
    CAM_TRACE_FMT_BEGIN("Last_SOF#(%d)", getSofIdx());
    if (mpSofListener) {
      LL2("sof wait...");
      msg = mpSofListener->wait();
      LL2("sof wait done");
    }
    CAM_TRACE_FMT_END();

    L_if(msg.sof.Done) updateCurrentSof(msg.sof.SofIdx);
    LL0("VSirq : idx(%d),res(%" PRId64 "),processed(%d<->%d)", msg.sof.SofIdx,
        msg.sof.Response, mProcessedCount, msg.sof.ProcessingNum);
    mEnqDiff = mProcessedCount - msg.sof.ProcessingNum;
    doFrameStart();
    doHintEnQ();
  }
  LL2("thread exit");
  mbThdRun.store(false, std::memory_order_release);
  return;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::doFrameStart(void) {
  L_if(mpProcedure) mpProcedure->cueFrameStart(false);
  LL2("EventFrameStart");
}

/******************************************************************************
 *
 ******************************************************************************/
bool ImageRequestRegulator::availableForEnQ(void) {
  // Return Condition I - current sof already enqued
  U_if(isSofEnqued(getSofIdx())) {
    CAM_TRACE_FMT_BEGIN("isSofEnqued_sof_idx(%d)", getSofIdx());
    CAM_TRACE_FMT_END();
    MY_LOGI("isSofEnqued(%d) -> (%d) return", getSofIdx(),
            isSofEnqued(getSofIdx()));
    return false;
  }
  // Return Condition II - no request
  {
    std::lock_guard<std::mutex> autoLock(mReqSetLock);
    if (mRequestSet.empty()) {
      CAM_TRACE_FMT_BEGIN("mRequestSet is empty");
      CAM_TRACE_FMT_END();
      MY_LOGI("SOF(%d) empty size(%zu) return", getSofIdx(),
              mRequestSet.size());
      return false;
    }
  }
  // Return Condition III - driver not ready
  if (mEnqDiff > 1) {
    CAM_TRACE_FMT_BEGIN("enq_diff(%d)", mEnqDiff);
    CAM_TRACE_FMT_END();
    MY_LOGI("SOF(%d) Enque diff(%d) > 1, return", getSofIdx(), mEnqDiff);
    return false;
  }
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void ImageRequestRegulator::doHintEnQ(void) {
  if (availableForEnQ()) {
    // Find req_id
    int64_t req_id = -1;
    {
      std::lock_guard<std::mutex> autoLock(mReqSetLock);
      req_id = mRequestSet.front();
    }

    constexpr bool isTryAlt = false;  // no inflight padding, always set false
    int64_t result = -1;
    bool ret = false;
    L_if(mpProcedure) ret =
        mpProcedure->hintForEnQ(req_id, getSofIdx(), -1,
            result, isTryAlt, true);

    if (result != -1)
      markSofEnqued(getSofIdx());

    if (ret && result == req_id) {
      // remove request
      std::lock_guard<std::mutex> autoLock(mReqSetLock);
      mRequestSet.pop_front();
      LL2("hintForEnQ red_id(#%" PRIx64 ") with sofIdx(%d) success", req_id,
          getSofIdx());
    } else {
      std::lock_guard<std::mutex> autoLock(mReqSetLock);
      LL2("hintForEnQ red_id(#%" PRIx64
          ") with sofIdx(%d) failed: "
          "mRequestSet.size(%zu), result(#%" PRIx64 ")",
          req_id, getSofIdx(), mRequestSet.size(), result);
    }
  }
}
