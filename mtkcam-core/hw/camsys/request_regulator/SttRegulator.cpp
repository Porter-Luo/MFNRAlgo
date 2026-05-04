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
#define LOG_TAG "SttRegulator"

#include "request_regulator/SttRegulator.h"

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

using std::iterator;
using std::pair;
using std::vector;

static const uint32_t kEventFrameStart = (1 << 0);
static const uint32_t kEventTryToEnQ = (1 << 1);
static const uint32_t kEventReadyForEnQ = (1 << 2);
static const uint64_t kDueTime = 20 * 1000;  // 20ms

CAM_ULOG_DECLARE_MODULE_ID(MOD_DEFAULT_PIPELINE_MODEL);

#define CAM_ULOGMD_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      CAM_ULOGMD(__VA_ARGS__);   \
    }                            \
  } while (0)
/******************************************************************************
 *          SttRegulator implement
 ******************************************************************************/
SttRegulator::SttRegulator(IRequestRegulator::ID id)
    : m_id(id),
      m_procedure(0),
      m_condition(0),
      m_sof_listener(0),
      m_log_en(0),
      m_thread_enable(false),
      m_thread_running(false),
      m_due_thread_enable(false),
      m_due_thread_running(false),
      m_event_thread_enable(false),
      m_event_thread_running(false),
      m_trigger_enq_on_sof(false),
      m_trigger_enq_on_due(false),
      m_processed_count(0),
      m_available_enque(0) {
        sem_init(&m_sem_event, 0, 0);
      }

void SttRegulator::open(void) {
  return;
}

void SttRegulator::close(void) {
  return;
}

void SttRegulator::init(void) {
  sem_init(&m_sem_event, 0, 0);
  return;
}

void SttRegulator::uninit(void) {
  sem_destroy(&m_sem_event);
  return;
}

bool SttRegulator::config(IRequestProcedure* p_proc, intptr_t data) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageNone)) {
    CAM_ULOGMW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return false;
  }
  if (p_proc == NULL) {
    CAM_ULOGMW("[%s] p_proc is null !", __FUNCTION__);
    return false;
  }

  m_procedure = p_proc;
  m_sof_listener =
      m_procedure->createEvtListener(IRequestProcedure::IEvtListener::ID_SOF);
  //
  if (m_procedure && m_sof_listener && m_condition) {
    m_stage = kRegStageConfig;
  }
  CAM_ULOGMI("[%s] stage(%d)/proc(%p)/cond(%p)/sof(%p)", __FUNCTION__, m_stage,
             m_procedure, m_condition, m_sof_listener);
  return true;
}

bool SttRegulator::config(IRequestCondition* p_cond, intptr_t data) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageNone)) {
    CAM_ULOGMW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return false;
  }
  m_condition = p_cond;
  //
  if (m_procedure && m_sof_listener && m_condition) {
    m_stage = kRegStageConfig;
  }
  CAM_ULOGMI("[%s] stage(%d)/proc(%p)/cond(%p)/sof(%p)", __FUNCTION__, m_stage,
             m_procedure, m_condition, m_sof_listener);
  return true;
}

void SttRegulator::start(void) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageConfig)) {
    CAM_ULOGMW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }
  m_request_set.clear();
  m_event_set.clear();
  m_thread_enable = true;
  m_due_thread_enable = true;
  m_event_thread_enable = true;
  // sem_init(&m_sem_event, 0, 0);

  m_log_en = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.request_regulator.log_en", 0);
  int32_t is_trigger_enq_on_due = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.request_regulator.trigger_due_enq", 1);
  m_trigger_enq_on_due = is_trigger_enq_on_due;

  CAM_ULOGMD("[%s] enq_on_due(%d)", __FUNCTION__, m_trigger_enq_on_due);
  // create thread
  m_thread = std::thread(&SttRegulator::onThreadLoop, this);
  m_due_thread = std::thread(&SttRegulator::onDueThreadLoop, this);
  m_event_thread = std::thread(&SttRegulator::onEventThreadLoop, this);
  //
  m_stage = kRegStageStart;
  CAM_ULOGMD("[%s] without-ENQ-locking", __FUNCTION__);
  return;
}

void SttRegulator::stop(void) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageStart)) {
    CAM_ULOGMW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }
  int32_t retry = 0;
  m_thread_enable = false;
  m_due_thread_enable = false;
  m_event_thread_enable = false;
  sem_post(&m_sem_event);
  // Stop thread
  {
    retry = 0;
    while (m_thread_running && retry < 10) {
      if (m_sof_listener)
        m_sof_listener->signal(0);
      retry++;
      usleep(1000);
    }
    if (m_thread.joinable())
      m_thread.join();
  }
  // Stop due thread
  {
    retry = 0;
    while (m_due_thread_running && retry < 10) {
      retry++;
      usleep(1000);
    }
    if (m_due_thread.joinable())
      m_due_thread.join();
  }
  // Stop event thread
  {
    retry = 0;
    while (m_event_thread_running && retry < 10) {
      retry++;
      usleep(1000);
    }
    if (m_event_thread.joinable())
      m_event_thread.join();
  }
  m_procedure->destroyEvtListener(m_sof_listener);
  m_sof_listener = 0;
  m_procedure = 0;
  m_condition = 0;
  m_processed_count = 0;
  //
  m_stage = kRegStageNone;
  CAM_ULOGMD("[%s]", __FUNCTION__);
  return;
}

void SttRegulator::enrollRequest(int64_t const& req_id, intptr_t data) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageStart)) {
    CAM_ULOGMW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }
  {
    std::lock_guard<std::mutex> autoLock(m_request_mutex);
    CAM_ULOGMD_IF(m_log_en, "[%s][%d]", __FUNCTION__, __LINE__);
    // update data
    vector<Request>::iterator it;
    for (it = m_request_set.begin(); it != m_request_set.end(); it++) {
      if (it->id == req_id) {
        it->is_3a_ready = false;
        return;
      }
    }
    CAM_ULOGMD_IF(m_log_en, "[%s][%d]", __FUNCTION__, __LINE__);

    // push new data
    Request request;
    request.id = req_id;
    request.is_3a_ready = false;
    {  // Update time stamp
      struct timespec time;
      clock_gettime(CLOCK_MONOTONIC, &time);
      request.time_stamp =
          (uint64_t)time.tv_sec * 1000000000 + (uint64_t)time.tv_nsec;
    }
    m_request_set.push_back(request);
    CAM_ULOGMD_IF(m_log_en, "[%s] + ,req_id(x%llx=%lld), time_stamp(%lld)",
      __FUNCTION__, req_id, req_id, request.time_stamp);
  }
  // post frame start event
  {
    std::lock_guard<std::mutex> autoLock(m_event_mutex);
    m_event_set.push_back(request_event(kEventFrameStart));
  }
  sem_post(&m_sem_event);
#if 0
  if (getSofIdx() == (-1) && m_processed_count < 5) {
    CAM_ULOGMD("[FirstENQ] req_id(x%llx=%lld)", req_id, req_id);
    // post hint for enq event
    {
      std::lock_guard<std::mutex> autoLock(m_event_mutex);
      m_event_set.push_back(
          request_event(kEventTryToEnQ, getSofIdx(), false));
    }
    sem_post(&m_sem_event);
  }
#endif
  CAM_ULOGMD_IF(m_log_en, "[%s][%d] processed_count(%d) -", __FUNCTION__,
                __LINE__, m_processed_count);

  return;
}

void SttRegulator::informReady(int64_t const& req_id, intptr_t data) {
  if (!(m_stage == kRegStageStart)) {
    CAM_ULOGMW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }
  {
    CAM_ULOGMD_IF(m_log_en, "[%s][%d] +", __FUNCTION__, __LINE__);
    std::lock_guard<std::mutex> autoLock(m_request_mutex);
    CAM_ULOGMD_IF(m_log_en, "[%s][%d]", __FUNCTION__, __LINE__);
    vector<Request>::iterator it;
    for (it = m_request_set.begin(); it != m_request_set.end(); it++) {
      if (it->id == req_id) {
        it->is_3a_ready = true;
        break;
      }
    }
    CAM_ULOGMD_IF(m_log_en, "[%s][%d]", __FUNCTION__, __LINE__);
  }
  {
    std::lock_guard<std::mutex> autoLock(m_event_mutex);
    m_event_set.push_back(request_event(kEventReadyForEnQ, true, req_id));
    sem_post(&m_sem_event);
  }
  CAM_ULOGMD_IF(m_log_en, "[%s][%d] -", __FUNCTION__, __LINE__);
  return;
}

void SttRegulator::notifyAbandon(void) {
  return;
}

bool SttRegulator::available(void) {
  if (!(m_stage == kRegStageStart)) {
    CAM_ULOGMW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return false;
  }
  CAM_ULOGMD_IF(m_log_en, "[%s][%d] +", __FUNCTION__, __LINE__);
  std::lock_guard<std::mutex> autoLock(m_request_mutex);
  CAM_ULOGMD_IF(m_log_en, "[%s][%d] size(%d) -", __FUNCTION__, __LINE__,
                (int32_t)m_request_set.size());
  bool available_condition = true;
  if (m_condition)
    available_condition = m_condition->availableForNextRequest();
  bool ret = ((m_request_set.size() <= 1) && available_condition);
  if (!ret) {
    CAM_ULOGMW("[%s] m_request_set.size(%d), available_condition(%d)",
          __FUNCTION__, (int32_t)m_request_set.size(), available_condition);
  }
  return ret;
}
/******************************************************************************
 *          SttRegulator implement ( Private Function )
 ******************************************************************************/
void SttRegulator::changeThreadSetting(char* thread_name) {
  // (1) set name
  ::prctl(PR_SET_NAME, thread_name, 0, 0, 0);
  //
  struct sched_param sched_p;
  ::sched_getparam(0, &sched_p);

  // (2) set policy/priority
  int const policy = SCHED_OTHER;
  int const priority = NICE_PRIORITY_NORMAL;
  //  set
  sched_p.sched_priority = priority;  //  Note: "priority" is nice value.
  ::sched_setscheduler(0, policy, &sched_p);
  ::setpriority(PRIO_PROCESS, 0, priority);
  //  get
  sched_p.sched_priority = ::getpriority(PRIO_PROCESS, 0);

  mtkcam_perfctrl_set_affinity();

  //
  CAM_ULOGMD(
      "[%s] tid(%d), policy:(expect, result)=(%d, %d), priority:(expect, "
      "result)=(0x%08x, 0x%08x)",
      __FUNCTION__, ::gettid(), policy, ::sched_getscheduler(0), priority,
      sched_p.sched_priority);
}

void* SttRegulator::onThreadLoop() {
  changeThreadSetting("SttRR_Sof");
  m_thread_running = true;
  IRequestProcedure::IEvtListener::MsgRes msg;
  thread_tid = ::gettid();

  while (m_thread_enable) {
    CAM_TRACE_FMT_BEGIN("VSirq");
    if (m_sof_listener) {
      CAM_ULOGMD_IF(m_log_en, "[%s][%d] sof wait...", __FUNCTION__, __LINE__);
      msg = m_sof_listener->wait();
      CAM_ULOGMD_IF(m_log_en, "[%s][%d] sof wait done", __FUNCTION__, __LINE__);
      if (!m_thread_enable) { break; }
    }
    CAM_TRACE_FMT_END();
    CAM_ULOGMI("[%s] VSirq : idx(%d),res(%lld),processed(%d<->%d)",
               __FUNCTION__, msg.sof.SofIdx, msg.sof.Response,
               m_processed_count, msg.sof.ProcessingNum);
    {
      std::lock_guard<std::mutex> autoLock(m_enq_diff_mutex);
      m_enq_diff = m_processed_count - msg.sof.ProcessingNum;
    }

    CAM_ULOGMD_IF(m_log_en, "[%s][%d]", __FUNCTION__, __LINE__);
  }
  CAM_ULOGMD_IF(m_log_en, "[%s][%d] -", __FUNCTION__, __LINE__);
  m_thread_running = false;
  return 0;
}

void* SttRegulator::onDueThreadLoop() {
  changeThreadSetting("SttRR_Due");
  m_due_thread_running = true;
  due_thread_tid = ::gettid();

  while (m_due_thread_enable) {
    usleep(kDueTime);
    if (!m_due_thread_enable) {
      break;
    }
    if (m_trigger_enq_on_due) {
      {
        std::lock_guard<std::mutex> autoLock(m_request_mutex);
        if (!m_request_set.empty()) {
          vector<Request>::iterator it;
          it = m_request_set.begin();
          uint64_t time_stamp = it->time_stamp;
          {  // Check request time stamp
            struct timespec time;
            clock_gettime(CLOCK_MONOTONIC, &time);
            uint64_t timer_curr =
                (uint64_t)time.tv_sec * 1000000000 + (uint64_t)time.tv_nsec;
            CAM_ULOGMD_IF(m_log_en, "[%s] request_timestamp(%lld), "
              "kDueTime(%lld), cur_time(%lld)",
              __FUNCTION__, it->time_stamp, kDueTime, timer_curr);
            if (timer_curr < (it->time_stamp + kDueTime*1000)) {
              CAM_ULOGMW("[%s] Request is current ! "
                "request_timestamp(%lld), kDueTime(%lld), cur_time(%lld)",
                __FUNCTION__, it->time_stamp, kDueTime, timer_curr);
              continue;
            }
          }
        } else {
          CAM_ULOGMW("[%s] Request set is empty !", __FUNCTION__);
          continue;
        }
      }
      CAM_ULOGMD_IF(m_log_en, "[%s][%d]", __FUNCTION__, __LINE__);
      // post hint for enq event
      {
        std::lock_guard<std::mutex> autoLock(m_event_mutex);
        m_event_set.push_back(request_event(kEventTryToEnQ, true));
      }
      CAM_ULOGMD("[%s] DUE m_request_set.size(%d)", __FUNCTION__,
                 (int32_t)m_request_set.size());
      sem_post(&m_sem_event);
    }
    CAM_ULOGMD_IF(m_log_en, "[%s][%d]", __FUNCTION__, __LINE__);
  }
  m_due_thread_running = false;
  return 0;
}

void* SttRegulator::onEventThreadLoop() {
  changeThreadSetting("SttRR_Event");
  m_event_thread_running = true;
  event_thread_tid = ::gettid();

  uint32_t set_size = 0;
  uint32_t event_id = 0;
  request_event event;
  while (m_event_thread_enable) {
    sem_wait(&m_sem_event);
    if (!m_event_thread_enable) {
      break;
    }
    {
      std::lock_guard<std::mutex> autoLock(m_event_mutex);
      set_size = m_event_set.size();
      if (set_size) {
        event = *m_event_set.begin();
        m_event_set.erase(m_event_set.begin());
      }
    }
    if (event.event_id == kEventFrameStart) {
      doFrameStart();
    } else {
      bool on_ready = (event.event_id == kEventReadyForEnQ);
      uint64_t event_req_id = event.request_id;
      doHintEnQ(on_ready, event.try_alt, event_req_id);
    }
  }
  m_event_thread_running = false;
  return 0;
}

void SttRegulator::informCount(int32_t count) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageStart)) {
    CAM_ULOGMW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }
  CAM_ULOGMD_IF(m_log_en, "[%s][%d] count(%d) -", __FUNCTION__, __LINE__,
                count);
  m_processed_count = count;
  return;
}

void SttRegulator::doFrameStart(void) {
  if (m_procedure)
    m_procedure->cueFrameStart(false);
  CAM_ULOGMD_IF(m_log_en, "[%s] EventFrameStart", __FUNCTION__);
}

void SttRegulator::doHintEnQ(bool on_ready, bool try_alt,
                             uint64_t event_req_id) {
  int64_t result = -1;
  int64_t req_id = -1;
  bool ready = false;
  bool ret = false;
  {
    std::lock_guard<std::mutex> autoLock(m_enq_diff_mutex);
    if (m_enq_diff > 1) {
      CAM_TRACE_FMT_BEGIN("enq_diff(%d)", m_enq_diff);
      CAM_TRACE_FMT_END();
      CAM_ULOGMW("[%s] Enque diff(%d) > 1, Cannot enque req_id(%#llx)",
        __FUNCTION__, m_enq_diff, req_id);
      return;
    }
  }
  {
    std::lock_guard<std::mutex> autoLock(m_request_mutex);
    if (m_request_set.empty()) {
      CAM_TRACE_FMT_BEGIN("m_request_set_empty");
      CAM_TRACE_FMT_END();
      CAM_ULOGMW("[%s] ready(%d) alt(%d) empty size(%d) return", __FUNCTION__,
                 on_ready, try_alt, (int32_t)m_request_set.size());
      return;
    }
    if (on_ready) {
      vector<Request>::iterator it =
          find_if(m_request_set.begin(), m_request_set.end(),
                  [&](Request& request) {
                    return request.id == event_req_id;
                  });
      if (it == m_request_set.end()) {
        CAM_ULOGMW("[%s] id(#%#lx) of on_ready but was not in request_set, "
            "return", __FUNCTION__, event_req_id);
        return;
      }
    }
    vector<Request>::iterator it;
    it = m_request_set.begin();
    req_id = it->id;
    ready = it->is_3a_ready;

    // kEventReadyForEnQ with 3a_not_ready
    if (on_ready && !ready) {
      CAM_ULOGMW(
          "[%s] kEventReadyForEnQ with 3a_not_ready return", __FUNCTION__);
      return;
    }
  }
  if (static_cast<uint32_t>(req_id) == -1)
    ret = m_procedure->hintForEnQ(-1, 0, req_id, result, try_alt, on_ready);
  else
    ret = m_procedure->hintForEnQ(req_id, 0, -1, result, try_alt, on_ready);
  if ((result == req_id) && result != -1) {
    std::lock_guard<std::mutex> autoLock(m_request_mutex);
    // remove request
    vector<Request>::iterator it;
    for (it = m_request_set.begin(); it != m_request_set.end(); it++) {
      if (it->id == req_id) {
        m_request_set.erase(it);
        break;
      }
    }
    CAM_ULOGMD_IF(
        m_log_en,
        "hintForEnQ with (#%#llx) success : Found(%d) "
        "m_request_set.size(%zu) : ready(%d) alt(%d) result(#%#llx)",
        (uint64_t)req_id, (it != m_request_set.end()), m_request_set.size(),
        on_ready, try_alt, (uint64_t)result);
  } else {
    std::lock_guard<std::mutex> autoLock(m_request_mutex);
    CAM_ULOGMD_IF(m_log_en,
         "hintForEnQ with (#%#llx) fail : m_request_set.size(%zu) : "
         " ready(%d) alt(%d) result(#%#llx)",
         (uint64_t)req_id, m_request_set.size(), on_ready,
         try_alt, (uint64_t)result);
  }
}

size_t SttRegulator::getRequestSetSizeWithLock(void) {
  std::lock_guard<std::mutex> autoLock(m_request_mutex);
  return m_request_set.size();
}
