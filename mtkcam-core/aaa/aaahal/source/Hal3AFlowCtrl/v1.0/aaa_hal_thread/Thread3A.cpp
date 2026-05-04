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
#define LOG_TAG "Thread3A"

#include <aaahal/source/Hal3AFlowCtrl/v1.0/aaa_hal_thread/Thread3A.h>
#include <aaa_hal/IHal3A.h>

#include <sys/prctl.h>
#include <sys/resource.h>
#include <sched.h>

#include <processgroup/processgroup.h>
#include <common/include/3a_hal_log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <Property.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>

// std lib
#include <atomic>
#include <memory>
#include <utility>
#include <list>

#include "mtkcam-interfaces/utils/c2ps/IC2PSPerfCtrl.h"

using std::cv_status;
using std::shared_ptr;
using std::thread;
using std::chrono::nanoseconds;

namespace mtk {
namespace hal3a {

/******************************************************************************
 *
 *******************************************************************************/
bool Thread3A::start(const char* p_name,
                     int32_t priority) {
  int s = 0;
  if (m_std_thread.joinable()) {
    HAL_LLSW0("Thread3A is working");
    return false;
  }
  GET_PROP("vendor.debug.hal3a.task", m_log_en, 0);

  // config the thread
  ThreadBase::start(p_name, priority);

  // create thread
  m_std_thread = thread(&Thread3A::onThreadLoop, this);
  s = pthread_setname_np(m_std_thread.native_handle(), p_name);
  if (s)
    HAL_LLSE1("[%s:%d] pthread_setname FAILED ret = %d",
            __FUNCTION__, __LINE__, s);
  sched_param thread_param;
  int32_t policy;  //  for containing original policy;
  s = pthread_getschedparam(pthread_self(), &policy, &thread_param);
  if (s)
    HAL_LLSE1("[%s:%d] pthread_getschedparam FAILED ret = %d",
            __FUNCTION__, __LINE__, s);
  thread_param.sched_priority = priority;
  s = pthread_setschedparam(m_std_thread.native_handle(), SCHED_OTHER,
                        &thread_param);
  if (s)
    HAL_LLSE1("[%s:%d] pthread_setschedparam FAILED ret = %d",
            __FUNCTION__, __LINE__, s);

  return true;
}

void Thread3A::addSttToDoneList(const mtk_thread_request& thread_request) {
  uint64_t stt_num = thread_request.task3a_request.stats_number;
  uint64_t *stt_done_list =
    thread_request.task3a_result.p_3a_key_result->stt_done_list;
  for (uint8_t i = 0; i < STT_BUF_DEPTH; i++) {
    if (stt_done_list[i] == 0xffffffffffffffff) {
      stt_done_list[i] = stt_num;
      break;
    }
  }
}

void* Thread3A::onThreadLoop() {
  // step 1. init data
  m_b_thread_exist = true;  // MUST
  mtk_thread_request r_thread_request;
  std::atomic<bool> has_request = false;

  struct sched_param sched_p;
  if (::sched_getparam(0, &sched_p) < 0)
    HAL_LLSE1("[%s:%d] sched_getparam FAILED: %s",
              __FUNCTION__, __LINE__, strerror(errno));

  // set policy/priority
  int policy = SCHED_OTHER;
  int priority = -20;
  // set
  sched_p.sched_priority = 0;  // Note: priority must init as 0, or won't work
  if (::sched_setscheduler(0, policy, &sched_p) < 0)
    HAL_LLSE1("[%s:%d] sched_setscheduler FAILED: %s",
              __FUNCTION__, __LINE__, strerror(errno));
  if (::setpriority(PRIO_PROCESS, 0, priority) < 0)
    HAL_LLSE1("[%s:%d] setpriority FAILED: %s",
              __FUNCTION__, __LINE__, strerror(errno));

  if (!mtkcam_perfctrl_set_affinity()) {
    cpu_set_t cpuset;

    CPU_ZERO(&cpuset);
    CPU_SET(4, &cpuset);
    CPU_SET(5, &cpuset);
    CPU_SET(6, &cpuset);
    CPU_SET(7, &cpuset);

    if (!SetTaskProfiles(0, {"ProcessCapacityNormal"})) {
      HAL_LLSE1("ProcessGroup error happened\n");
    }

    if (sched_setaffinity(0, sizeof(cpuset), &cpuset))
      HAL_LLSE1("fail to sched_setaffinity: %s", strerror(errno));
  }
  IHal3A* p_hal3a = IHal3A::GetInstance(m_sensor_index);

  // step 2. do something at thread
  while (m_b_thread_runing) {
    {
      std::unique_lock<std::mutex> autoLock(m_request_mutex);

      while (m_request_list.empty() && !m_b_pause && m_b_thread_runing) {
        HAL_LLSD1("waiting request. empty:%d pause:%d running:%d",
                  m_request_list.empty(), m_b_pause, m_b_thread_runing);
        if (m_request_cond.wait_for(autoLock, nanoseconds(1000000000)) !=
            cv_status::no_timeout) {
          HAL_LLSD1("waiting timed out");
          continue;
        }
      }

      if (!m_b_thread_runing) {
        break;
      } else if (m_b_pause) {
        HAL_LLSW1("Pause received!");
        AAA_TRACE_DEC("Thread3A Pause");

        for (mtk_thread_request& thread_request : m_request_list) {
          thread_request.request_act = v1_0::kSettingReady | v1_0::kSttBufDone;
          if (m_p_hal3a_cb)
              m_p_hal3a_cb->doNotifyCb(IHal3ACb::eID_NOTIFY_3A_FINISH,
                                       (intptr_t)(&thread_request), 0, 0);
        }

        m_request_list.clear();
        m_pause_done.notify_one();
        HAL_LLSD1("Pause +");
        m_sem_Pause.wait(autoLock);
        HAL_LLSD1("Pause -");
        has_request = false;
        AAA_TRACE_END_DEC;
      } else {
        r_thread_request = std::move(m_request_list.front());
        m_request_list.pop_front();
        has_request = true;
      }
    }

    if (has_request) {
      // MTK_SUPPORT_TIMEOUT is defined Android.mk
      C2PSMachine::notifyTaskStart(this, C2PSInternalTask::TASK_THREAD3A);
      AAA_TRACE_DEC("Preview-Cal");
      uint64_t request_id = r_thread_request.task3a_request.request_id;
      uint64_t stats_number = r_thread_request.task3a_request.stats_number;

      if (m_p_hal3a_cb != 0)
        m_p_hal3a_cb->doNotifyCb(
          IHal3ACb::eID_NOTIFY_3A_START, (intptr_t)(&r_thread_request), 0, 0);

      p_hal3a->DoCalculation(*r_thread_request.task3a_request.p_3a_request);

      if (r_thread_request.task3a_result.p_3a_key_result &&
          !r_thread_request.task3a_result.p_3a_key_result->is_capture_end) {
        std::unique_lock<std::mutex> autoLock(m_request_mutex);
        // if has too many request, tell SttBufMgr must return stt buffer
        if (m_request_list.size() >= (STT_BUF_DEPTH - 2) &&
            r_thread_request.task3a_result.p_3a_key_result)
          r_thread_request.task3a_result.p_3a_key_result->must_ret_stt_buf =
            true;
        C2PSMachine::notifyTaskEnd(this, C2PSInternalTask::TASK_THREAD3A);
      }

      // notify 3A calulation is done
      AAA_TRACE_D("3A_Finish#(%#lx, %#lx)", request_id, stats_number);
      if (m_p_hal3a_cb)
        m_p_hal3a_cb->doNotifyCb(IHal3ACb::eID_NOTIFY_3A_FINISH,
                                 (intptr_t)(&r_thread_request), 0, 0);
      AAA_TRACE_END_D;
      AAA_TRACE_END_DEC;
    }
  }
  // step 3. uninit data
  m_b_thread_exist = false;  // MUST

  return 0;
}

};  // namespace hal3a
};  // namespace mtk
