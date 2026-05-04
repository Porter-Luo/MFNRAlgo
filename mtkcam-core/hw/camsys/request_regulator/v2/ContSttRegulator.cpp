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
#define LOG_TAG "RequestRegulator"

#include "request_regulator/ContSttRegulator.h"

#include <pthread.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <unistd.h>
#include <processgroup/processgroup.h>
#include <sched.h>
#include <aaa_trace.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Backtrace.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/Trace.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/aaahal/aaa_hal_ctrl/IHal3ACommon.h"
#include "mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h"
#include "mtkcam-interfaces/utils/c2ps/IC2PSPerfCtrl.h"
#include "aaa_hal_guard/Hal3AGuard.h"


using std::iterator;
using std::pair;
using std::vector;

static const uint32_t kEventFrameStart = (1 << 0);
static const uint32_t kEventTryToEnQ = (1 << 1);
static const uint32_t kEventReadyForEnQ = (1 << 2);
static const uint64_t kHintForPad = -1;

CAM_ULOG_DECLARE_MODULE_ID(MOD_DEFAULT_PIPELINE_MODEL);

#define MY_LOGI(fmt, arg...) CAM_ULOGMI("Cam::%d " fmt, m_sensor_id, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("Cam::%d " fmt, m_sensor_id, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("Cam::%d " fmt, m_sensor_id, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("Cam::%d " fmt, m_sensor_id, ##arg)
#define MY_LOGD_IF(cond, ...) \
  do {                           \
    if ((cond)) {                \
      MY_LOGD(__VA_ARGS__);   \
    }                            \
  } while (0)
/******************************************************************************
 *          ContSttRegulator implement
 ******************************************************************************/
ContSttRegulator::ContSttRegulator(IRequestRegulator::ID id, int32_t sensor_id)
    : m_id(id),
      m_procedure(0),
      m_condition(0),
      m_log_en(0),
      m_event_thread_enable(false),
      m_event_thread_running(false),
      m_trigger_enq_on_sof(false),
      m_trigger_enq_on_due(false),
      m_processed_count(0),
      m_available_enque(0),
      m_sensor_id(sensor_id),
      m_due_timer(this, sensor_id) {
        if (sem_init(&m_sem_event, 0, 0))
          MY_LOGE("memcpy error\n");
      }

void ContSttRegulator::open(void) {
  return;
}

void ContSttRegulator::close(void) {
  return;
}

void ContSttRegulator::init(void) {
  if (sem_init(&m_sem_event, 0, 0))
    MY_LOGE("sem_init fail\n");
  m_due_timer.init(SCHED_RR);
  return;
}

void ContSttRegulator::uninit(void) {
  if (sem_destroy(&m_sem_event))
    MY_LOGE("sem_destroy error\n");
  m_due_timer.unInit();
  return;
}

bool ContSttRegulator::config(IRequestProcedure* p_proc, intptr_t data) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageNone)) {
    MY_LOGW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return false;
  }
  if (p_proc == NULL) {
    MY_LOGW("[%s] p_proc is null !", __FUNCTION__);
    return false;
  }

  setTraceLevel();

  m_log_en = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.request_regulator.log_en", 0);
  m_procedure = p_proc;
  //
  if (m_procedure && m_condition) {
    m_stage = kRegStageConfig;
  }
  MY_LOGI("[%s] stage(%d)/proc(%p)/cond(%p)", __FUNCTION__,
             m_stage, m_procedure, m_condition);
  return true;
}

bool ContSttRegulator::config(IRequestCondition* p_cond, intptr_t data) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageNone)) {
    MY_LOGW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return false;
  }
  m_condition = p_cond;
  //
  if (m_procedure && m_condition) {
    m_stage = kRegStageConfig;
  }
  MY_LOGI("[%s] stage(%d)/proc(%p)/cond(%p)", __FUNCTION__,
             m_stage, m_procedure, m_condition);
  return true;
}

void ContSttRegulator::start(void) {
  int s = 0;
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageConfig)) {
    MY_LOGW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }

  m_request_set.clear();
  {
    std::lock_guard<std::mutex> autoLock(m_event_mutex);
    m_event_set.clear();
  }
  m_event_thread_enable = true;
  m_curr_sof.reset();
  m_sof_enq_pad = false;
  m_scenario = -1;
  s = sem_init(&m_sem_event, 0, 0);
  if (s)
    MY_LOGE("[%s:%d] sem_init FAILED(%s)",
            __FUNCTION__, __LINE__, strerror(errno));

  int32_t is_trigger_enq_on_sof = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.request_regulator.trigger_sof_enq", 1);
  m_trigger_enq_on_sof = is_trigger_enq_on_sof;
  int32_t is_trigger_enq_on_due = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.request_regulator.trigger_due_enq", 1);
  m_trigger_enq_on_due = is_trigger_enq_on_due;

  MY_LOGD("[%s] enq_on_sof(%d) enq_on_due(%d)", __FUNCTION__,
             m_trigger_enq_on_sof, m_trigger_enq_on_due);
  // create thread
  m_event_thread = std::thread(&ContSttRegulator::onEventThreadLoop, this);
  //
  m_stage = kRegStageStart;
  MY_LOGD("[%s] without-ENQ-locking", __FUNCTION__);
  return;
}

void ContSttRegulator::stop(void) {
  int s = 0;
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageStart)) {
    MY_LOGW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }
  m_event_thread_enable = false;
  s = sem_post(&m_sem_event);
  if (s)
    MY_LOGE("[%s:%d] sem_post FAILED(%s)",
            __FUNCTION__, __LINE__, strerror(errno));

  int32_t retry = 0;
  while (m_event_thread_running && retry < 10) {
    retry++;
    MY_LOGI("[%s] retry(%d)", __FUNCTION__, retry);
    if (usleep(1000))
      MY_LOGE("usleep error\n");
  }

  MY_LOGD("[%s] event_thread joining", __FUNCTION__);
  if (m_event_thread.joinable())
    m_event_thread.join();
  m_procedure = 0;
  m_condition = 0;
  m_processed_count = 0;
  m_enq_diff = 0;
  //
  m_stage = kRegStageNone;
  MY_LOGD("[%s] Event thread joined success", __FUNCTION__);
  return;
}

void ContSttRegulator::resume(void) {
  m_curr_sof.reset();
  m_sof_enq_pad = false;
  m_scenario = -1;
  return;
}

void ContSttRegulator::enrollRequest(int64_t const& req_id, intptr_t data) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageStart)) {
    MY_LOGW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }

  int32_t cur_sof_idx = m_curr_sof.m_sof_idx.load();
  {
    MY_LOGD_IF(m_log_en, "[%s] + ,req_id(x%llx=%lld)", __FUNCTION__, req_id,
                  req_id);

    // push new data
    Request request;
    request.id = req_id;
    request.sof_idx = cur_sof_idx;
    m_request_set.push(request);

    // one sof with one request
    markSofReqEnrolled(cur_sof_idx);

    if (cur_sof_idx == -1 && static_cast<uint32_t>(req_id) == -1)
      m_sof_enq_pad = true;
    else if (m_sof_enq_pad && static_cast<uint32_t>(req_id) != -1)
      m_sof_enq_pad = false;

    AAA_TRACE_D("EnrollReq SOF(%d) id(%ld) req_set(%zu)",
        cur_sof_idx, req_id, m_request_set.size());
    AAA_TRACE_END_D;
  }

  MY_LOGD_IF(m_log_en, "[%s][%d] sof_idx(%d) processed_count(%d)",
                __FUNCTION__, __LINE__, cur_sof_idx, m_processed_count.load());

  return;
}

void ContSttRegulator::informReady(int64_t const& req_id, intptr_t data) {
  if (!(m_stage == kRegStageStart)) {
    MY_LOGW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }
  SofState cur_sof(m_curr_sof);
  AAA_TRACE_DEC("InformReady SOF(%d), id(%ld)",
                cur_sof.m_sof_idx.load(), req_id);
  if (!cur_sof.m_is_setting_ready) {
    m_curr_sof.m_is_setting_ready = true;
    {
      std::lock_guard<std::mutex> autoLock(m_event_mutex);
      m_event_set.push_back(
        request_event(kEventReadyForEnQ, cur_sof.m_sof_idx, true, req_id));
    }
    if (sem_post(&m_sem_event))
      MY_LOGE("sem_post fail\n");
  }
  MY_LOGD_IF(m_log_en, "[%s][%d] sof(%d)", __FUNCTION__, __LINE__,
      cur_sof.m_sof_idx.load());
  AAA_TRACE_END_DEC;
  return;
}

void ContSttRegulator::informCount(int32_t count) {
  std::lock_guard<std::mutex> autoLock(m_lock);
  if (!(m_stage == kRegStageStart)) {
    MY_LOGW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return;
  }
  MY_LOGD_IF(m_log_en, "[%s] count(%d) ", __FUNCTION__, count);
  m_processed_count.store(count);
}

void ContSttRegulator::notifyAbandon(void) {
  m_request_set.clear();

  return;
}

bool ContSttRegulator::available(void) {
  if (!(m_stage == kRegStageStart)) {
    MY_LOGW("[%s] stage(%d) is not allowed !", __FUNCTION__, m_stage);
    return false;
  }
  MY_LOGD_IF(m_log_en, "[%s] Request_size size(%d)", __FUNCTION__,
                (int32_t)m_request_set.size());

  SofState cur_sof(m_curr_sof);
  bool available_condition = true;
  if (m_condition)
    available_condition = m_condition->availableForNextRequest();
  bool ret =
       ((m_request_set.size() <= 1) && available_condition &&
         (!cur_sof.m_is_req_enrolled));

  AAA_TRACE_D("available(%d/%d/%d) set(%zu)",
      (m_request_set.size() <= 1), available_condition,
      (!cur_sof.m_is_req_enrolled), m_request_set.size());
  AAA_TRACE_D("cur_sof(%d)", cur_sof.m_sof_idx.load());
  AAA_TRACE_END_D;
  AAA_TRACE_END_D;

  if (!ret) {
    MY_LOGD_IF(m_log_en,
        "[%s] m_request_set.size(%d), available_condition(%d)",
        __FUNCTION__, (int32_t)m_request_set.size(), available_condition);
  }
  return ret;
}
/******************************************************************************
 *          ContSttRegulator implement ( Private Function )
 ******************************************************************************/
void ContSttRegulator::changeThreadSetting(char* thread_name,
                                           bool is_real_time = false) {
  int s = 0;
  // (1) set name
  s = ::prctl(PR_SET_NAME, thread_name, 0, 0, 0);
  if (s)
    MY_LOGE("prctl set name error(%s)\n", strerror(errno));
  //
  struct sched_param sched_p;
  if (::sched_getparam(0, &sched_p))
    MY_LOGE("[%s:%d] sched_getparam FAILED: %s",
              __FUNCTION__, __LINE__, strerror(errno));

  // (2) set policy/priority
  int policy = SCHED_OTHER;
  int priority = NICE_CAMERA_P1_ENQUE;
  if (is_real_time) {
    policy = SCHED_RR;
    priority = ::sched_get_priority_min(SCHED_RR);
  }
  //  set
  sched_p.sched_priority = priority;  //  Note: "priority" is nice value.
  if (::sched_setscheduler(0, policy, &sched_p) < 0)
    MY_LOGE("[%s:%d] sched_setscheduler FAILED: %s",
            __FUNCTION__, __LINE__, strerror(errno));
  if (::setpriority(PRIO_PROCESS, 0, priority) < 0)
    MY_LOGE("[%s:%d] setpriority FAILED: %s",
              __FUNCTION__, __LINE__, strerror(errno));
  //  get
  sched_p.sched_priority = ::getpriority(PRIO_PROCESS, 0);

  mtkcam_perfctrl_set_affinity();

  //
  MY_LOGD(
      "[%s] tid(%d), policy:(expect, result)=(%d, %d), priority:(expect, "
      "result)=(0x%08x, 0x%08x)",
      __FUNCTION__, ::gettid(), policy, ::sched_getscheduler(0), priority,
      sched_p.sched_priority);
}

void* ContSttRegulator::onEventThreadLoop() {
  changeThreadSetting("SttRR_Event", true /*real time*/);
  m_event_thread_running = true;
  event_thread_tid = ::gettid();

  while (m_event_thread_enable) {
    AAA_TRACE_DEC("Reg::wait_event");
    if (sem_wait(&m_sem_event))
      MY_LOGE("sem_wait fail\n");
    AAA_TRACE_END_DEC;
    if (!m_event_thread_enable) { break; }

    uint32_t set_size = 0;
    request_event event;
    {
      AAA_TRACE_DEC("Cam::%d@Reg::wait_eventlock", m_sensor_id);
      std::lock_guard<std::mutex> autoLock(m_event_mutex);
      set_size = m_event_set.size();
      if (set_size) {
        event = *m_event_set.begin();
        m_event_set.erase(m_event_set.begin());
      }
      AAA_TRACE_END_DEC;
    }

    if (event.event_id == kEventFrameStart) {
      AAA_TRACE_DEC("Reg::doFrameStart");
      doFrameStart();
      AAA_TRACE_END_DEC;
    } else {
      bool on_ready = (event.event_id == kEventReadyForEnQ);
      uint64_t event_req_id = event.request_id;
      AAA_TRACE_DEC("Reg::doHintEnQ(%d)", event.event_id);
      C2PSMachine::notifyTaskStart(this, C2PSInternalTask::TASK_STTRR);
      doHintEnQ(event.sof_idx, on_ready, event.try_alt, event_req_id);
      C2PSMachine::notifyTaskEnd(this, C2PSInternalTask::TASK_STTRR);
      AAA_TRACE_END_DEC;
    }
  }
  m_event_thread_running = false;
  MY_LOGD("[%s] Event thread loop end.", __FUNCTION__);
  return 0;
}

void ContSttRegulator::doFrameStart(void) {
  if (m_procedure)
    m_procedure->cueFrameStart(false);
  MY_LOGD_IF(m_log_en, "[%s] EventFrameStart", __FUNCTION__);
}

void ContSttRegulator::doHintEnQ(int32_t sof_idx,
                                    bool on_ready,
                                    bool try_alt,
                                    uint64_t event_req_id) {
  int64_t result = -1;
  int64_t req_id = kHintForPad;
  int64_t id_who_gen_pad = -1;
  int32_t req_sof_idx = -1;
  bool ret = false;
  SofState cur_sof(m_curr_sof);
  int32_t cur_sof_idx = cur_sof.m_sof_idx;
  size_t request_size = m_request_set.size();

  {
    AAA_TRACE_D("SOF(%d/%d) ready(%d)", sof_idx, cur_sof_idx, on_ready);
    AAA_TRACE_END_D;
    AAA_TRACE_D("Id(%lu) req_set(%zu)", event_req_id, request_size);
    AAA_TRACE_END_D;
  }

  if (sof_idx != cur_sof_idx) {
    AAA_TRACE_DEC("Event sof is not current(%d/%d)", sof_idx, cur_sof_idx);
    MY_LOGW("[%s] Event sof is not current, SOF(%d/%d) ready(%d) id(%lu) "
      "req_set(%zu) try_alt(%d) return", __FUNCTION__, sof_idx, cur_sof_idx,
      on_ready, event_req_id, request_size, try_alt);
    AAA_TRACE_END_DEC;
    return;
  }
  if (cur_sof.m_is_enqed) {
    AAA_TRACE_DEC("IsSofEnqued");
    MY_LOGW("[%s] IsSofEnqued, SOF(%d/%d) ready(%d) id(%lu) req_set(%zu) "
      "try_alt(%d) return", __FUNCTION__, sof_idx, cur_sof_idx, on_ready,
      event_req_id, request_size, try_alt);
    AAA_TRACE_END_DEC;
    return;
  }

  {
    if (on_ready) {  // kEventReadyForEnQ
      if (m_request_set.size() == 0) {
        AAA_TRACE_DEC("Request_set empty");
        MY_LOGW(
          "[%s] EnQ but no Req, SOF(%d/%d) ready(%d) id(%lu) req_set(%zu) "
          "try_alt(%d) return", __FUNCTION__, sof_idx, cur_sof_idx,
          on_ready, event_req_id, request_size, try_alt);
        AAA_TRACE_END_DEC;
        return;
      } else {
        const auto& front = m_request_set.peek();
        id_who_gen_pad = front.id;
        // ready = on_ready;
        if (front.sof_idx != sof_idx) {
          req_id = front.id;
          req_sof_idx = front.sof_idx;
          MY_LOGD_IF(m_log_en, "[%s] EnQ, SOF(%d/%d) ready(%d) "
            "id(%lu) req_set(%zu) try_alt(%d)!", __FUNCTION__, sof_idx,
            cur_sof_idx, on_ready, event_req_id, request_size, try_alt);
        } else {
          AAA_TRACE_DEC("Req sof is current(%d/%d/%d)",
                        on_ready, (int32_t)req_id, req_sof_idx);
          MY_LOGW("[%s] Req sof is current, SOF(%d/%d) ready(%d) id(%lu) "
            "req_set(%zu) try_alt(%d)! return", __FUNCTION__, sof_idx,
            cur_sof_idx, on_ready, event_req_id, request_size, try_alt);
          AAA_TRACE_END_DEC;
          return;
        }
      }
    } else {  // kEventTryToEnQ
      AAA_TRACE_D("TryToEnQ");
      if (!m_request_set.empty()) {
        const auto& front = m_request_set.peek();
        id_who_gen_pad = front.id;
        if (static_cast<uint32_t>(front.id) != -1) {
          if (front.sof_idx != sof_idx) {
            req_id = front.id;
            req_sof_idx = front.sof_idx;
            MY_LOGD_IF(m_log_en, "[%s] Due, SOF(%d/%d) ready(%d) id(%lu) "
              "req_set(%zu) try_alt(%d)!", __FUNCTION__, sof_idx, cur_sof_idx,
              on_ready, event_req_id, request_size, try_alt);
          } else {
            AAA_TRACE_DEC("Req sof is current(%d/%d/%d)",
                          on_ready, (int32_t)req_id, req_sof_idx);
            MY_LOGW("[%s] Req sof is current, SOF(%d/%d) ready(%d) id(%lu) "
              "req_set(%zu) try_alt(%d)! return", __FUNCTION__, sof_idx,
              cur_sof_idx, on_ready, event_req_id, request_size, try_alt);
            AAA_TRACE_END_DEC;
            return;
          }
        } else {
          AAA_TRACE_D("SOF EnQ pad");
          MY_LOGI("[%s] SOF EnQ pad before 1st real Req! SOF(%d/%d) id(%lu) "
            "req_set(%zu) try_alt(%d)!", __FUNCTION__, sof_idx, cur_sof_idx,
            event_req_id, request_size, try_alt);
          AAA_TRACE_END_D;
        }
      } else {
        if (m_sof_enq_pad) {
          AAA_TRACE_D("SOF EnQ pad");
          MY_LOGI("[%s] SOF EnQ pad before 1st real Req! SOF(%d/%d) id(%lu) "
            "req_set(%zu) try_alt(%d)! Enque req_id -1", __FUNCTION__,
            sof_idx, cur_sof_idx, event_req_id, request_size, try_alt);
          AAA_TRACE_END_D;
        } else {
          AAA_TRACE_DEC("Request_set empty");
          MY_LOGW("[%s] Due but no Req! SOF(%d/%d) id(%lu) "
            "req_set(%zu) try_alt(%d)! return", __FUNCTION__,
            sof_idx, cur_sof_idx, event_req_id, request_size, try_alt);
          AAA_TRACE_END_DEC;
          return;
        }
      }
      AAA_TRACE_END_D;
    }
  }
  {
    AAA_TRACE_D("enq_diff");
    int32_t enq_diff = m_enq_diff.load();
    if (enq_diff > 1) {
      AAA_TRACE_DEC("Enq_diff(%d), id(%ld)", enq_diff, req_id);
      AAA_TRACE_DEC("sof_idx(%d) return", req_sof_idx);
      AAA_TRACE_END_DEC;
      AAA_TRACE_END_DEC;
      MY_LOGW("[%s] Enque diff(%d) > 1, SOF(%d/%d) ready(%d) id(%lu) "
        "req_set(%zu) try_alt(%d)! return", __FUNCTION__, enq_diff, sof_idx,
        cur_sof_idx, on_ready, event_req_id, request_size, try_alt);
      AAA_TRACE_END_DEC;
      return;
    }
    AAA_TRACE_END_D;
  }
  AAA_TRACE_DEC("HintForPad");
  // Check condition pad
  if (req_id != kHintForPad) {
    bool ret = m_condition->isNeedUserPadding(req_id);
    if (ret) {
      AAA_TRACE_DEC("CondPad, id(%ld) sof_idx(%d)", req_id, req_sof_idx);
      AAA_TRACE_END_DEC;
      MY_LOGI("[%s] Condition pad for User, SOF(%d/%d) ready(%d) id(%lu->%lu) "
        "req_set(%zu) try_alt(%d)! return", __FUNCTION__, sof_idx, cur_sof_idx,
        on_ready, event_req_id, kHintForPad, request_size, try_alt);
      req_id = kHintForPad;
    }
  }
  AAA_TRACE_END_DEC;
  {
    std::string s = on_ready ? "EnQ" : "EnQ_Due";
    AAA_TRACE_DEC("Cam::%d@%s(%d)", m_sensor_id, s.c_str(), (int32_t)req_id);
    {
      AAA_TRACE_D("SOF(%d/%d) ready(%d)", sof_idx, cur_sof_idx, on_ready);
      AAA_TRACE_END_D;
    }
    if (req_id != kHintForPad) {
      id_who_gen_pad = -1;
    }
    ret = m_procedure->hintForEnQ(req_id, sof_idx, id_who_gen_pad, result,
                                  try_alt, on_ready);
    AAA_TRACE_END_DEC;
  }

  if ((result == req_id || result == id_who_gen_pad) && ret) {
    // Success or Pad trigger by regulator req = -1
    if (req_id == kHintForPad) {
      AAA_TRACE_DEC("PadbyUser");
      AAA_TRACE_END_DEC;
    } else {
      AAA_TRACE_D("Success");
      AAA_TRACE_END_D;
    }

    markSofEnqued(sof_idx);
    bool found = false;
    int32_t request_size = 0;
    {
      Request popped;
      m_request_set.pop(popped);
      request_size = m_request_set.size();
    }
    if (req_id != kHintForPad) {
      m_condition->notifyEnQRequestId(req_id);
    }

    MY_LOGD_IF(m_log_en, "[%s] (#%#llx) success, UserPad(%d) Found(%d) "
      "ReqSize(%d) sof(%d) ready(%d) alt(%d) result(#%#llx) ret(%d)",
      __FUNCTION__, (uint64_t)req_id, (req_id == kHintForPad), found,
      (int32_t)m_request_set.size(), sof_idx, on_ready, try_alt,
      (uint64_t)result, ret);
  }  else if ((result != req_id) && ret) {
    // InsertPad
    AAA_TRACE_DEC("Pad");
    markSofEnqued(sof_idx);
    MY_LOGI("[%s] (#%#llx) Pad, ReqSize(%d) sof(%d) ready(%d) "
      "alt(%d) result(#%#llx) ret(%d)", __FUNCTION__, (uint64_t)req_id,
      (int32_t)m_request_set.size(), sof_idx, on_ready, try_alt,
      (uint64_t)result, ret);
    AAA_TRACE_END_DEC;
  } else {
    // Fail
    AAA_TRACE_DEC("Fail");
    MY_LOGW("[%s] (#%#llx) fail, ReqSize(%d) sof(%d) ready(%d) "
      "alt(%d) result(#%#llx) ret(%d)", __FUNCTION__, (uint64_t)req_id,
      (int32_t)m_request_set.size(), sof_idx, on_ready, try_alt,
      (uint64_t)result, ret);
    AAA_TRACE_END_DEC;
  }
}

void ContSttRegulator::updateCurrentSof(int32_t sof_idx) {
  m_curr_sof.m_sof_idx = sof_idx;
  m_curr_sof.m_is_enqed = false;
  m_curr_sof.m_is_req_enrolled = false;
  m_curr_sof.m_is_setting_ready = false;
}

void ContSttRegulator::markSofEnqued(int32_t sof_idx) {
  if (m_curr_sof.m_sof_idx != sof_idx) {
    AAA_TRACE_D("WrongSofEnqued");
    MY_LOGW("[%s] WrongSofEnqued(%d->%d)", __FUNCTION__,
        sof_idx, m_curr_sof.m_sof_idx.load());
    AAA_TRACE_END_D;
  }
  m_curr_sof.m_is_enqed = true;
}

void ContSttRegulator::markSofReqEnrolled(int32_t sof_idx) {
  if (m_curr_sof.m_sof_idx != sof_idx) {
    AAA_TRACE_D("WrongSofReqEnrolled");
    MY_LOGW("[%s] WrongSofReqEnrolled(%d->%d)", __FUNCTION__,
        sof_idx, m_curr_sof.m_sof_idx.load());
    AAA_TRACE_END_D;
  }
  m_curr_sof.m_is_req_enrolled = true;
}

size_t ContSttRegulator::getRequestSetSizeWithLock(void) {
  return m_request_set.size();
}

void ContSttRegulator::updateSofCounter() {
  // update sof count of each request
  size_t idx_begin = m_request_set.getBeginIdx();
  size_t idx_end = m_request_set.getEndIdx();
  if (m_curr_sof.m_sof_idx != -1) {
    for (size_t i = idx_begin; i != idx_end; i = m_request_set.getNextIdx(i))
      m_request_set.at(i).sof_counter++;
  }
}

void ContSttRegulator::changeDueSetting() {
  uint32_t time_ms = SENSOR_SET_DEADLINE_MS;
  switch (m_scenario) {
    case mtk::hal3a::kScenarioStagger:
      time_ms = SENSOR_SET_DEADLINE_MS_STAGGER;
      m_trig_due_sof_count = TRIGGER_DUE_SOF_COUNT_STAGGER;
      break;
    case mtk::hal3a::kScenario60FPS:
      time_ms = SENSOR_SET_DEADLINE_MS_60FPS;
      m_trig_due_sof_count = TRIGGER_DUE_SOF_COUNT_60FPS;
      break;
    case mtk::hal3a::kScenarioLongExp:
      time_ms = m_sensor_long_exp_ms - 15;
      m_trig_due_sof_count = TRIGGER_DUE_SOF_COUNT_NORMAL;
      break;
    default:
      time_ms = SENSOR_SET_DEADLINE_MS;
      m_trig_due_sof_count = TRIGGER_DUE_SOF_COUNT_NORMAL;
  }
  m_due_timer.config(time_ms, &ContSttRegulator::HandleDue);
  MY_LOGI("[%s] New DUE setting: time_ms/sof_cnt/scenario(%d/%d/%d)",
          __FUNCTION__,
          time_ms, m_trig_due_sof_count.load(), m_scenario.load());
}

void ContSttRegulator::HandleDue() {
  if (m_trigger_enq_on_due) {
    SofState cur_sof(m_curr_sof);
    // post hint for enq event
    if (!cur_sof.m_is_setting_ready) {
      cur_sof.m_is_setting_ready = true;
      {
        std::lock_guard<std::mutex> autoLock(m_event_mutex);
        m_event_set.push_back(request_event(kEventTryToEnQ,
                                            cur_sof.m_sof_idx, true));
      }
      if (sem_post(&m_sem_event))
        MY_LOGE("sem_post fail\n");
      MY_LOGI("[%s] Trigger DUE! m_request_set.size(%zu) sof:%d", __FUNCTION__,
               m_request_set.size(), cur_sof.m_sof_idx.load());
    }
  }
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  IEvtListener API.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void ContSttRegulator::signal(std::unique_ptr<IEvtListener::Msg>&& msg) {
  std::unique_ptr<IEvtListener::Msg> msg_uptr = std::move(msg);

  SofState cur_sof(m_curr_sof);
  if (msg_uptr->mId == IEvtListener::Msg::ID::ID_SOF) {
    updateSofCounter();
    // query scenario from 3AHAL
    if (m_condition) {
      int32_t new_scenario = mtk::hal3a::kScenarioNormal;
      std::vector<uint8_t> v_scen_param_buf;
      m_condition->queryScenario(new_scenario, &v_scen_param_buf);
      if (new_scenario != m_scenario) {
        m_scenario = new_scenario;
        if (m_scenario == mtk::hal3a::kScenarioLongExp &&
            !v_scen_param_buf.empty()) {
          m_sensor_long_exp_ms =
            *reinterpret_cast<uint32_t*>(v_scen_param_buf.data());
        }
        changeDueSetting();
      }
    }
    // if has request and it's sof count meets spec, start Due timer.
    if (m_request_set.size() > 0 &&
        m_request_set.peek().sof_counter >= m_trig_due_sof_count)
      m_due_timer.start();

    AAA_TRACE_D("Last_SOF#(%d)", cur_sof.m_sof_idx.load());
    bool is_sof_req_enrolled = cur_sof.m_is_req_enrolled;
    MY_LOGI("[%s] VSirq : SofIdx(%d), getSofIdx(%d/%d), "
            "processed(%d<->%d), CamsysFrameSequence(%d)", __FUNCTION__,
            msg_uptr->sof.SofIdx,
            cur_sof.m_sof_idx.load(), is_sof_req_enrolled,
            m_processed_count.load(), msg_uptr->sof.ProcessingNum,
            msg_uptr->sof.RealFrameSequence);
    updateCurrentSof(msg_uptr->sof.SofIdx);
    m_enq_diff = (m_processed_count - msg_uptr->sof.ProcessingNum);
    // post frame start event
    {
      std::lock_guard<std::mutex> autoLock(m_event_mutex);
      m_event_set.push_back(request_event(kEventFrameStart));
    }

    if (sem_post(&m_sem_event))
      MY_LOGE("sem_post fail\n");
    // send event to enque padding
    if (m_sof_enq_pad) {
      {
        std::lock_guard<std::mutex> autoLock(m_event_mutex);
        m_event_set.push_back(
          request_event(kEventTryToEnQ, msg_uptr->sof.SofIdx, true));
      }
      if (sem_post(&m_sem_event))
        MY_LOGE("sem_post fail\n");
    }
    AAA_TRACE_END_D;
  } else {  /// ID_DUE
    MY_LOGE("[%s] P1 driver won't trigger Due anymore!", __FUNCTION__);
  }

  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  class SigTimer
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
bool ContSttRegulator::SigTimer::init(int policy) {
  std::lock_guard<std::mutex> lk(m_timer_mtx);
  struct sigevent sevp;
  if (!memset(&sevp, 0, sizeof(sevp)))
    MY_LOGE("memset error\n");

  // set timer thread priority
  pthread_attr_t attr;
  if (pthread_attr_init(&attr))
    MY_LOGE("[%s:%d] pthread_attr_init FAILED: %s",
            __FUNCTION__, __LINE__, strerror(errno));
  struct sched_param sched_p;
  if (::sched_getparam(0, &sched_p))
    MY_LOGE("[%s:%d] sched_setscheduler FAILED: %s",
              __FUNCTION__, __LINE__, strerror(errno));
  sched_p.sched_priority = ::sched_get_priority_min(policy);
  if (pthread_attr_setschedparam(&attr, &sched_p))
    MY_LOGE("[%s:%d] pthread setschedparam FAILED: %s",
              __FUNCTION__, __LINE__, strerror(errno));

  sevp.sigev_value.sival_int = 0;
  sevp.sigev_notify = SIGEV_THREAD;
  sevp.sigev_value.sival_ptr = reinterpret_cast<void*>(this);
  sevp.sigev_notify_function = HandleSigWrapper;
  sevp.sigev_notify_attributes = &attr;

  if (timer_create(CLOCK_REALTIME, &sevp, &m_timer) == -1) {
    MY_LOGE("[%s] timer_create failed! errno(%s)", __FUNCTION__,
            strerror(errno));
    return false;
  }

  return true;
}

bool ContSttRegulator::SigTimer::config(uint32_t time_ms,
                                        sig_handler handle_sig_func) {
  std::lock_guard<std::mutex> lk(m_timer_mtx);
  m_time_ms = time_ms;
  m_handle_sig_func = handle_sig_func;

  return true;
}

bool ContSttRegulator::SigTimer::start() {
  std::lock_guard<std::mutex> lk(m_timer_mtx);
  struct itimerspec expire;
  expire.it_interval.tv_sec = 0;
  expire.it_interval.tv_nsec = 0;
  expire.it_value.tv_sec = m_time_ms/1000;
  expire.it_value.tv_nsec = (m_time_ms%1000)*1000000;

  if (timer_settime(m_timer, 0, &expire, NULL) == -1) {
    MY_LOGE("[%s] timer_settime failed! errno(%s)", __FUNCTION__,
            strerror(errno));
    return false;
  }

  return true;
}

bool ContSttRegulator::SigTimer::stop() {
  {
    std::lock_guard<std::mutex> lk(m_timer_mtx);
    m_time_ms = 0;
  }

  return start();
}

bool ContSttRegulator::SigTimer::unInit() {
  std::lock_guard<std::mutex> lk(m_timer_mtx);
  if (timer_delete(m_timer) == -1) {
    MY_LOGE("[%s] timer_delete failed! errno(%s)", __FUNCTION__,
            strerror(errno));
    return false;
  }

  return true;
}

void ContSttRegulator::SigTimer::HandleSigWrapper(sigval_t sig) {
  SigTimer *p_due_timer = reinterpret_cast<SigTimer*>(sig.sival_ptr);
  auto p_regulator = p_due_timer->m_regulator;
  auto handle_sig_func = p_due_timer->m_handle_sig_func;
  (p_regulator->*handle_sig_func)();
}
