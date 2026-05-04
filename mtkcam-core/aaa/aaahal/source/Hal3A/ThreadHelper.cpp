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
#define LOG_TAG "ThreadHelper"

#include "mtkcam-core/aaa/aaahal/source/Hal3A/ThreadHelper.h"
#include <sys/prctl.h>
#include <sys/resource.h>
#include <common/include/3a_hal_log.h>
#include <processgroup/processgroup.h>
#include <sched.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>

using mtk::hal3a::ThreadHelper;

void ThreadHelper::Start(const char* p_name, int32_t priority) {
  int s = 0;
  std::lock_guard<std::mutex> lock(m_life_mutex);
  if (!m_thrd_en) {
    m_want_exit = false;
    {
      std::lock_guard<std::mutex> lock(m_job_mutex);
      m_job_queue.clear();
    }
    // Create thread
    m_thrd = std::thread(&ThreadHelper::ThreadLoop, this);
    s = pthread_setname_np(m_thrd.native_handle(), p_name);
    if (s)
      HAL_LLE0("[%s:%d] pthread_setname FAILED ret = %d",
              __FUNCTION__, __LINE__, s);
    sched_param thread_param;
    int32_t policy;
    s = pthread_getschedparam(pthread_self(), &policy, &thread_param);
    if (s)
      HAL_LLE0("[%s:%d] pthread_getschedparam FAILED ret = %d",
              __FUNCTION__, __LINE__, s);
    thread_param.sched_priority = priority;
    s = pthread_setschedparam(m_thrd.native_handle(), SCHED_OTHER,
                              &thread_param);
    if (s)
      HAL_LLE0("[%s:%d] pthread_setschedparam FAILED ret = %d",
              __FUNCTION__, __LINE__, s);

    prio = priority;
    m_thrd_en = true;
    m_thrd_loop_status = true;
    HAL_LLI1(
        "thrdEn:%d thrdLoopStatus:%d wantExit:%d prio:%d"
        "jobQueueSize:%lu/Empty:%d",
        m_thrd_en, m_thrd_loop_status, m_want_exit, prio,
        m_job_queue.size(), m_job_queue.empty());
  } else {
    HAL_LLI1("Already start");
  }
}

void ThreadHelper::Stop() {
  std::lock_guard<std::mutex> _lk1(m_life_mutex);
  // blockingWaitPowerOffDone in UT gtest might fall here
  // before ~FlowCtrlImp does, but don't worry, m_thrd_en
  // will block the second calls
  if (m_thrd_en && m_thrd_loop_status) {
      std::lock_guard<std::mutex> _lk2(m_job_mutex);
      m_want_exit = true;
      m_job_start.notify_all();
      m_job_done.notify_all();
  }
  HAL_LLI1(
      "thrdEn:%d thrdLoopStatus:%d wantExit:%d "
      "jobQueueSize:%lu/Empty:%d thrdJoinable(%d)",
      m_thrd_en, m_thrd_loop_status, m_want_exit,
      m_job_queue.size(), m_job_queue.empty(), m_thrd.joinable());
  if (m_thrd.joinable())
    m_thrd.join();
  m_thrd_en = false;
}

void ThreadHelper::AddJob(job_t job) {
  std::lock_guard<std::mutex> lock(m_job_mutex);
  m_job_queue.push_back(job);
  m_job_start.notify_all();
}

void ThreadHelper::WaitJobDone() {
  while (true) {
    std::unique_lock<std::mutex> lock(m_job_mutex);
    m_job_done.wait(lock, [&]() {
      return m_job_queue.empty();
    });
    if (m_job_queue.empty())
      break;
  }
}

void* ThreadHelper::ThreadLoop() {
  struct sched_param sched_p;
  if (::sched_getparam(0, &sched_p) < 0)
    HAL_LLE0("[%s:%d] sched_getparam FAILED: %s",
            __FUNCTION__, __LINE__, strerror(errno));

  // set policy/priority
  int32_t policy = SCHED_OTHER;

  // set
  sched_p.sched_priority = prio;  //  Note: "priority" is nice value.
  if (::sched_setscheduler(0, policy, &sched_p) < 0) {
    HAL_LLE0("[%s:%d] sched_setscheduler FAILED: %s",
              __FUNCTION__, __LINE__, strerror(errno));
  }

  if (::setpriority(PRIO_PROCESS, 0, prio) < 0)
    HAL_LLE0("[%s:%d] setpriority FAILED: %s",
            __FUNCTION__, __LINE__, strerror(errno));

  if (!mtkcam_perfctrl_set_affinity()) {
    cpu_set_t cpuset;

    CPU_ZERO(&cpuset);
    CPU_SET(4, &cpuset);
    CPU_SET(5, &cpuset);
    CPU_SET(6, &cpuset);
    // CPU_SET(7, &cpuset);

    if (!SetTaskProfiles(0, {"ProcessCapacityNormal"})) {
      HAL_LLE0("ProcessGroup error happened\n");
    }

    if (sched_setaffinity(0, sizeof(cpuset), &cpuset))
      HAL_LLE0("fail to sched_setaffinity: %s", strerror(errno));
  }

  while (true) {
    // if job not exist, wait for job

    std::unique_lock<std::mutex> lock(m_job_mutex);
    // true is not waiting, false is waiting
    m_job_start.wait(lock,
      [&]() {
        return (m_want_exit || !m_job_queue.empty());
      });

    // check thread stop
    if (m_want_exit)
      break;
    // Do job

    if (!m_job_queue.empty()) {
      auto job = m_job_queue.front();
      m_job_queue.pop_front();
      job();
    }

    m_job_done.notify_all();
  }

  m_thrd_loop_status = false;
  HAL_LLI0(
          "thrdEn:%d thrdLoopStatus:%d wantExit:%d "
          "jobQueueSize:%lu/Empty:%d thrdJoinable(%d)",
          m_thrd_en, m_thrd_loop_status, m_want_exit,
          m_job_queue.size(), m_job_queue.empty(), m_thrd.joinable());
  return NULL;
}
