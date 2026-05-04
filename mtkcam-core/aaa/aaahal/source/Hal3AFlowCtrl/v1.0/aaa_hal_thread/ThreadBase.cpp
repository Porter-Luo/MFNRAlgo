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
#define LOG_TAG "Thread3A_Base"

#include <aaahal/source/Hal3AFlowCtrl/v1.0/aaa_hal_thread/ThreadBase.h>
#include <common/include/3a_hal_log.h>
#include <memory>

using std::shared_ptr;

namespace mtk {
namespace hal3a {

/******************************************************************************
*
*******************************************************************************/
ThreadBase::ThreadBase(uint32_t sensor_index, IHal3ACb* p_hal3a_cb)
    : m_sensor_index(sensor_index),
      m_p_hal3a_cb(p_hal3a_cb),
      m_std_thread(),
      m_request_mutex(),
      m_request_cond(),
      m_pause_done(),
      m_sem_Pause(),
      m_request_list(),
      m_b_thread_exist(false),
      m_b_thread_runing(false),
      m_pthread_attr(),
      m_b_pause(false),
      m_log_en(0) {}

bool ThreadBase::start(const char* /* p_name */,
                       int32_t /* priority */) {
  m_b_thread_runing = true;

  {
    // clear request list
    std::lock_guard<std::mutex> autoLock(m_request_mutex);
    m_request_list.clear();
  }

  return true;
}

bool ThreadBase::stop() {
  m_b_thread_runing = false;
  HAL_LLSD0("stop thread %d", m_b_thread_runing);
  // check thread is existed or not.
  int32_t repeat_count = 0;
  while (m_b_thread_exist && repeat_count < 10) {
    if (repeat_count != 0)
      if (usleep(1000))
        HAL_LLSE0("usleep fail");

    m_request_cond.notify_all();
    repeat_count++;
  }

  // join thread
  HAL_LLSD0("joining thread....");
  resume();
  if (m_std_thread.joinable())
    m_std_thread.join();

  HAL_LLSD0("join thread sucess");

  {
    // clear request list
    std::lock_guard<std::mutex> autoLock(m_request_mutex);
    m_request_list.clear();
  }
  return true;
}

/*
 * for example
 */
void* ThreadBase::onThreadLoop() {
  // step 1. init data
  // ThreadBase* _this = reinterpret_cast<ThreadBase*>(data);

  m_b_thread_exist = true;  // MUST

  // step 2. do something at thread
  HAL_LLSW1("please override this function");

  if (m_b_pause) {
    HAL_LLSD1("Pause +");
    // m_sem_Pause;
    HAL_LLSD1("Pause -");
  }

  // step 3. uninit data
  m_b_thread_exist = false;  // MUST

  return 0;
}

int ThreadBase::postRequest(const mtk_thread_request& r_request) {
  {
    std::lock_guard<std::mutex> autoLock(m_request_mutex);
    // step 1. push data
    m_request_list.push_back(r_request);

    while (m_request_list.size() > 10) {
      m_request_list.erase(m_request_list.begin());
      HAL_LLSW1("list size(%d) after erase request",
                (int32_t)m_request_list.size());
    }
  }
  // step 2. notify to thread for data is ready.
  m_request_cond.notify_all();
  return 0;
}

int ThreadBase::getRequestCount() {
  std::lock_guard<std::mutex> autoLock(m_request_mutex);
  return m_request_list.size();
}

int ThreadBase::attachCb(IHal3ACb* pCb) {
  m_p_hal3a_cb = pCb;
  return 0;
}

int ThreadBase::detachCb(IHal3ACb* /* pCb */) {
  m_p_hal3a_cb = 0;
  return 0;
}

int ThreadBase::pause() {
  std::unique_lock<std::mutex> _lk(m_request_mutex);

  if (!m_b_pause) {
    m_b_pause = true;
    m_request_cond.notify_one();
    HAL_LLSW1("Nelson Base wait here");
    m_pause_done.wait(_lk);
    HAL_LLSW1("Nelson Base wait DONE");
  }
  return 0;
}

int ThreadBase::resume() {
  std::unique_lock<std::mutex> _lk(m_request_mutex);

  if (m_b_pause) {
    HAL_LLSD1("Nelson notify resume");
    m_b_pause = false;
    m_sem_Pause.notify_one();
  }

  return 0;
}
};  // namespace hal3a
};  // namespace mtk
