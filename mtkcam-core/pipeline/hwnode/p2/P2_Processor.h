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

#ifndef PIPELINE_HWNODE_P2_P2_PROCESSOR_H_
#define PIPELINE_HWNODE_P2_P2_PROCESSOR_H_

#include <memory>
#include <string>

#include "P2_Processor_t.h"

#include "P2_DebugControl.h"
#include "P2_LogHeaderBegin.h"
#define P2_CLASS_TAG Processor
#define P2_TRACE TRACE_PROCESSOR
#include "P2_LogHeader.h"

#define DEFAULT_THREAD_POLICY SCHED_OTHER
#define DEFAULT_THREAD_PRIORITY -2
#define MILLI_TO_NANO 1000000L
namespace P2 {

template <typename Init_T, typename Config_T, typename Enque_T>
Processor<Init_T, Config_T, Enque_T>::Processor(const std::string& name)
    : mName(name),
      mThreadPolicy(DEFAULT_THREAD_POLICY),
      mThreadPriority(DEFAULT_THREAD_PRIORITY),
      mEnable(MTRUE),
      mIdleWaitMS(0),
      mNeedThread(MTRUE) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
Processor<Init_T, Config_T, Enque_T>::Processor(const std::string& name,
                                                MINT32 policy,
                                                MINT32 priority)
    : mName(name),
      mThreadPolicy(policy),
      mThreadPriority(priority),
      mEnable(MTRUE),
      mIdleWaitMS(0),
      mNeedThread(MTRUE) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
Processor<Init_T, Config_T, Enque_T>::~Processor() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  if (mThread.get() != NULL) {
    CAM_ULOGE(NSCam::Utils::ULog::MOD_P2_PROC_COMMON,
              "[%s]Processor::uninit() not called: Child class MUST ensure "
              "uninit() in own destructor",
              mName.c_str());
    mThread = NULL;
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
const char* Processor<Init_T, Config_T, Enque_T>::getName() const {
  return mName.c_str();
}

template <typename Init_T, typename Config_T, typename Enque_T>
MBOOL Processor<Init_T, Config_T, Enque_T>::setEnable(MBOOL enable) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  if (mThread == NULL) {
    mEnable = enable;
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return mEnable;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MBOOL Processor<Init_T, Config_T, Enque_T>::isEnabled() const {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return mEnable;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MBOOL Processor<Init_T, Config_T, Enque_T>::setNeedThread(MBOOL isThreadNeed) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  if (mThread == NULL) {
    mNeedThread = isThreadNeed;
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return mNeedThread;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::setThreadPolicy(MINT32 policy) {
  mThreadPolicy = policy;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::setThreadPriority(MINT32 priority) {
  mThreadPriority = priority;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::setIdleWaitMS(MUINT32 ms) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  if (mThread == NULL) {
    mIdleWaitMS = ms;
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
MBOOL Processor<Init_T, Config_T, Enque_T>::init(const Init_T& param) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  MBOOL ret = !mEnable;
  if (mEnable && mThread == NULL) {
    if (this->onInit(param)) {
      mThread = std::make_shared<ProcessThread>(this, mNeedThread);
      if (mThread == NULL) {
        CAM_ULOGE(NSCam::Utils::ULog::MOD_P2_PROC_COMMON,
                  "[%s]OOM: cannot create ProcessThread", mName.c_str());
        this->onUninit();
      } else {
        if (mNeedThread) {
          mThread->run(mName.c_str());
        } else {
          std::lock_guard<std::mutex> _lock(mProcessorMutex);
          this->onThreadStart();
        }
        ret = MTRUE;
      }
    }
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return ret;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::uninit() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  if (mThread != NULL) {
    mThread->stop();
    bool res = mThread->join();
    if (!res) {
      CAM_ULOGI(NSCam::Utils::ULog::MOD_P2_PROC_COMMON,
                "[%s]ProcessThread join failed (0x%x), maybe same object "
                "thread call join?",
                mName.c_str(), res);
    }
    if (!mNeedThread) {
      std::lock_guard<std::mutex> _lock(mProcessorMutex);
      this->onThreadStop();
    }
    mThread = NULL;
    this->onUninit();
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
MBOOL Processor<Init_T, Config_T, Enque_T>::config(const Config_T& param) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  MBOOL ret = !mEnable;
  if (mThread != NULL) {
    std::lock_guard<std::mutex> _lock(mProcessorMutex);
    ret = this->onConfig(param);
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return ret;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MBOOL Processor<Init_T, Config_T, Enque_T>::enque(const Enque_T& param) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  MBOOL ret = MFALSE;
  if (mThread != NULL) {
    mThread->enque(param);
    ret = MTRUE;
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return ret;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MBOOL Processor<Init_T, Config_T, Enque_T>::lockFreeEnque(
      const Enque_T& param) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  MBOOL ret = MFALSE;
  if (mThread != NULL) {
    mThread->lockFreeEnque(param);
    ret = MTRUE;
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return ret;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::flush() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  if (mThread != NULL) {
    {
      std::lock_guard<std::mutex> _lock(mProcessorMutex);
      this->onNotifyFlush();
    }
    mThread->flush();
    {
      std::lock_guard<std::mutex> _lock(mProcessorMutex);
      this->onWaitFlush();
    }
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::notifyFlush() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  if (mThread != NULL) {
    std::lock_guard<std::mutex> _lock(mProcessorMutex);
    this->onNotifyFlush();
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::waitFlush() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  if (mThread != NULL) {
    mThread->flush();
    {
      std::lock_guard<std::mutex> _lock(mProcessorMutex);
      this->onWaitFlush();
    }
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
std::string Processor<Init_T, Config_T, Enque_T>::getStatus() {
  std::lock_guard<std::mutex> _lock(mThreadMutex);
  if (mThread != NULL) {
    std::lock_guard<std::mutex> _lock(mProcessorMutex);
    return this->onGetStatus();
  } else {
    return std::string();
  }
}

template <typename Init_T, typename Config_T, typename Enque_T>
Processor<Init_T, Config_T, Enque_T>::ProcessThread::ProcessThread(
    Processor* parent,
    MBOOL needThread)
    : mParent(parent),
      mName(parent->mName),
      mIdleWaitTime((parent->mIdleWaitMS) * (MILLI_TO_NANO)),
      mStop(MFALSE),
      mIdle(MTRUE),
      mNeedThread(needThread) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
Processor<Init_T, Config_T, Enque_T>::ProcessThread::~ProcessThread() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
bool Processor<Init_T, Config_T, Enque_T>::ProcessThread::readyToRun() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  struct sched_param sched;
  int ret1 = ::sched_getparam(0, &sched);
  int ret2 = prctl(PR_SET_NAME, mThreadName.c_str(), 0, 0, 0);
  if (mParent->mThreadPolicy == SCHED_OTHER) {
    sched.sched_priority = 0;
    int ret3 = ::sched_setscheduler(0, mParent->mThreadPolicy, &sched);
    int ret4 = ::setpriority(PRIO_PROCESS, 0, mParent->mThreadPriority);
  } else {
    sched.sched_priority = mParent->mThreadPriority;
    int ret3 = ::sched_setscheduler(0, mParent->mThreadPolicy, &sched);
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return true;
}

template <typename Init_T, typename Config_T, typename Enque_T>
bool Processor<Init_T, Config_T, Enque_T>::ProcessThread::threadLoop() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  Enque_T param;
  WaitResult waitResult;
  {
    std::lock_guard<std::mutex> _lock(mParent->mProcessorMutex);
    mParent->onThreadStart();
  }

  do {
    waitResult = waitEnqueParam(param);
    if (waitResult == WAIT_OK) {
      std::lock_guard<std::mutex> _lock(mParent->mProcessorMutex);
      mParent->onEnque(param);
    } else if (waitResult == WAIT_IDLE) {
      std::lock_guard<std::mutex> _lock(mParent->mProcessorMutex);
      mParent->onIdle();
    }
    param = Enque_T();
  } while (waitResult != WAIT_EXIT);

  {
    std::lock_guard<std::mutex> _lock(mParent->mProcessorMutex);
    mParent->onThreadStop();
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return false;
}

template <typename Init_T, typename Config_T, typename Enque_T>
void Processor<Init_T, Config_T, Enque_T>::ProcessThread::threadEntry() {
  if (!readyToRun()) {
    return;
  }

  while (threadLoop()) {
  }
}

template <typename Init_T, typename Config_T, typename Enque_T>
void Processor<Init_T, Config_T, Enque_T>::ProcessThread::run(
    const char* name) {
  mThreadName = std::string(name ? name : "unknown");
  mThread = std::thread(&ProcessThread::threadEntry, this);
}

template <typename Init_T, typename Config_T, typename Enque_T>
bool Processor<Init_T, Config_T, Enque_T>::ProcessThread::join() {
  bool ret = false;
  if (mThread.joinable()) {
    mThread.join();
    ret = true;
  }
  return ret;
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::ProcessThread::enque(
    const Enque_T& param) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mMutex);
  if (mNeedThread) {
    mQueue.push(param);
    mCondition.notify_all();
  } else {
    std::lock_guard<std::mutex> _lock(mParent->mProcessorMutex);
    mParent->onEnque(param);
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::ProcessThread::lockFreeEnque(
    const Enque_T& param) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  mParent->onEnque(param);
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::ProcessThread::flush() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::unique_lock<std::mutex> _lock(mMutex);
  while (!mIdle || mQueue.size() > 0) {
    mCondition.wait(_lock);
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
MVOID Processor<Init_T, Config_T, Enque_T>::ProcessThread::stop() {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::lock_guard<std::mutex> _lock(mMutex);
  mStop = MTRUE;
  mCondition.notify_all();
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
}

template <typename Init_T, typename Config_T, typename Enque_T>
typename Processor<Init_T, Config_T, Enque_T>::ProcessThread::WaitResult
Processor<Init_T, Config_T, Enque_T>::ProcessThread::waitEnqueParam(
    Enque_T& param) {
  TRACE_S_FUNC_ENTER_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  std::unique_lock<std::mutex> _lock(mMutex);
  WaitResult result = WAIT_ERROR;
  MBOOL needWaitIdle = MFALSE;
  if (mQueue.size() == 0) {
    if (!mIdle) {
      mIdle = MTRUE;
      needWaitIdle = MTRUE;
      mCondition.notify_all();
    }

    if (mStop) {
      result = WAIT_EXIT;
    } else if (needWaitIdle && mIdleWaitTime) {
      if (mCondition.wait_for(_lock, std::chrono::nanoseconds(mIdleWaitTime)) ==
          std::cv_status::timeout) {
        result = WAIT_IDLE;
      }
    } else {
      mCondition.wait(_lock);
    }
  }
  if (mQueue.size()) {
    param = mQueue.front();
    mQueue.pop();
    mIdle = MFALSE;
    result = WAIT_OK;
  }
  TRACE_S_FUNC_EXIT_M(NSCam::Utils::ULog::MOD_P2_PROC_COMMON, mName);
  return result;
}

}  // namespace P2

#include "P2_LogHeaderEnd.h"
#endif  // PIPELINE_HWNODE_P2_P2_PROCESSOR_H_
