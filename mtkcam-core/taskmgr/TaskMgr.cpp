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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#define LOG_TAG "CentralTaskMgr"

#include <processgroup/processgroup.h>
#include <sched.h>

#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>
#include <mtkcam-core/utils/Compiler.h>

#include <include/TaskMgr.h>
#include <include/TaskHandle.h>
#include <include/TaskQueue.h>
#include <include/log.h>
#include <sys/prctl.h>
#include <sys/resource.h>

#include <sstream>
#include <thread>
#include <string>
#include <memory>
#include <utility>
#include <vector>
#include <mutex>

// using
using NSCam::NSCamFeature::NSCamPerfCtrl::Cam3PerfCtrl;
using NSCam::NSCamFeature::NSCamPerfCtrl::PerfOperator;
using NSCam::NSCamFeature::NSCamPerfCtrl::EEAS_PER_TASK_IDLEPREFER;
using std::memory_order_relaxed;
using std::memory_order_acquire;
using std::memory_order_release;
using std::ostringstream;
using std::unique_lock;
using std::lock_guard;
using std::make_shared;
using std::shared_ptr;
using std::unique_ptr;
using std::function;
using std::string;
using std::thread;
using std::mutex;
using std::move;

// get properties
int32_t g_thread_priority = NSCam::Utils::Properties::property_get_int32(
        "vendor.debug.camera.ctm.thread.priority", -16);

static std::atomic<bool> g_exit_taskmgr = {false};

namespace NSCam {
namespace CTM {
// Need to check g_exit_taskmgr before getInstance to avoid racing problem
// during exit the program and ~TaskMgr.
void TaskMgr::postTask(std::shared_ptr<TaskHandleImpl> &handle, uint32_t gid) {
  if (UNLIKELY(g_exit_taskmgr.load(std::memory_order_relaxed))) {
    CTMLogI("TaskMgr is exiting... skip post job");
    return;
  }

  TaskMgr::getInstance()->_postTask(handle, gid);
}

void TaskMgr::_postTask(std::shared_ptr<TaskHandleImpl> &handle, uint32_t gid) {
  // Boundary Check
  if (UNLIKELY(gid >= group_size_)) {
    CTMLogF("gid:%u exceed group_size:%u", gid, group_size_);
    gid = 0;
  }

  auto &queue = groups_[gid].queue_;
  auto &active_thread_cnt = groups_[gid].active_thread_cnt_;
  auto &mgr_cv = groups_[gid].mgr_cv_;
  auto &thread_cnt = groups_[gid].thread_cnt_;

  queue[handle->priority_].postTask(handle);

  // If there is idle thread, notify_one
  if (active_thread_cnt.load(memory_order_relaxed) < thread_cnt) {
    mgr_cv.notify_one();
  }
}

void TaskMgr::setThreadPriority() {
  if (g_thread_priority == 0) {
    return;
  }

  CTMLogI("set nice valud:%d", g_thread_priority);

  if (::setpriority(PRIO_PROCESS, 0, g_thread_priority) != 0) {
    CTMLogE("fail to set nice value:%d", g_thread_priority);
  }
}

void TaskMgr::setThreadAffinity(int32_t affinity) {
  // keep default value
  if (affinity <= 0) {
    return;
  }

  cpu_set_t cpuset = {0};

  for (size_t i = 0; i < sizeof(cpuset); i++) {
    if (affinity & 0x1) {
      CPU_SET(i, &cpuset);
    }
    affinity >>= 1;
  }

  if (!SetTaskProfiles(0, {"ProcessCapacityNormal"})) {
    CTMLogE("fail to set task profiles");
  }

  if (sched_setaffinity(0, sizeof(cpuset), &cpuset)) {
    CTMLogE("fail to sched_setaffinity");
  }
}

void TaskMgr::threadLoop(uint32_t gid, uint32_t id, int32_t affinity) {
  // create and set thread name
  const size_t thread_name_size = 16;
  char thread_name[thread_name_size] = {0};

  {
    auto ret = snprintf(thread_name, thread_name_size,
            "CTMThread%u-%02X", id, affinity);
    if (ret == 0) {
      CTMLogE("fail to set name");
    }
  }

  // set thread attribute
  ::prctl(PR_SET_NAME, thread_name, 0, 0, 0);
  setThreadAffinity(affinity);
  setThreadPriority();

  // if affinity set idle prefer
  if (affinity > 0) {
    auto& mgr_lock = groups_[gid].mgr_lock_;
    unique_lock<mutex> l(mgr_lock);

    auto perf_operator = Cam3PerfCtrl::getInstance()->enablePerTaskEASControl(
            gettid(), EEAS_PER_TASK_IDLEPREFER);
    groups_[gid].perf_operators.push_back(std::move(perf_operator));

    CTMLogI("CTMThread%d affinity:%02X set idle prefer", id, affinity);
  }

  auto& active_thread_cnt = groups_[gid].active_thread_cnt_;
  auto& queue = groups_[gid].queue_;
  auto& mgr_cv = groups_[gid].mgr_cv_;
  auto& mgr_lock = groups_[gid].mgr_lock_;

  // set thread is active
  active_thread_cnt.fetch_add(1, memory_order_relaxed);

  // loop starts
  while (true) {
    bool executed = false;

    // try to grep a job
    for (int p = kTypePriorityNum - 1; p >= 0; p--) {
      shared_ptr<TaskHandleImpl> handle;
      queue[p].drainOneTask(handle);
      if (handle) {  // success to pop out a job, execute it
        auto q = reinterpret_cast<BaseQueue*>(handle->queue_.get());
        q->invoke(handle);
        executed = true;
        break;
      }
    }

    // If g_exit_taskmgr, leave the threadLoop directly.
    if (UNLIKELY(g_exit_taskmgr.load(std::memory_order_relaxed))) {
      CTMLogI("%s exit threadLoop", thread_name);
      active_thread_cnt.fetch_sub(1, memory_order_relaxed);
      return;
    }

    // if execute job successfully, loop again
    if (executed) {
      continue;
    }

    {
      unique_lock<mutex> l(mgr_lock);

      active_thread_cnt.fetch_sub(1, memory_order_relaxed);

      auto pred = [&, this] () -> bool {
        if (UNLIKELY(g_exit_taskmgr.load(memory_order_relaxed))) {
          return true;
        }
        for (auto i = 0; i < kTypePriorityNum; i++) {
          if (!queue[i].empty()) {
            return true;
          }
        }
        // thread would go to sleep.
        return false;
      };

      mgr_cv.wait(l, pred);

      active_thread_cnt.fetch_add(1, memory_order_relaxed);
    }
  }
}

void TaskMgr::TaskGroup::init(uint32_t gid, uint32_t thread_cnt,
              int32_t affinity, TaskMgr* mgr) {
  gid_ = gid;
  thread_cnt_ = thread_cnt;
  affinity_ = affinity;

  for (auto i = 0; i < thread_cnt_; i++) {
    CTMLogI("create thread, gid:%u affinity:%d", gid_, affinity);
    auto idx = mgr->thread_cnt_++;
    threads_.emplace_back(move(thread(&TaskMgr::threadLoop,
                    mgr, gid_, idx, affinity)));
  }
}

uint32_t TaskMgr::queryGID(int affinity) {
  return getInstance()->_queryGID(affinity);
}

uint32_t TaskMgr::_queryGID(int affinity) {
  for (auto i = 0; i < group_size_; i++) {
    if (affinity == groups_[i].affinity_) {
      return groups_[i].gid_;
    }
  }
  return 0;
}

TaskMgr::TaskMgr() {
  CTMLogI("%s", __func__);

  // init for TaskGroup
  std::vector<std::pair<uint32_t, uint32_t>> config;
  getGroupConfig(config);

  group_size_ = config.size();
  if (UNLIKELY(group_size_ > MAX_GROUP_SIZE || group_size_ == 0)) {
    CTMLogF("invalid group_size:%u", group_size_);
  }

  for (auto gid = 0; gid < group_size_; gid++) {
    auto thread_cnt = config[gid].first;
    auto affinity = config[gid].second;
    groups_[gid].init(gid, thread_cnt, affinity, this);
  }
}

TaskMgr::~TaskMgr() {
  CTMLogI("%s", __func__);

  // 1. hint to finish the thread loop
  for (auto gid = 0; gid < group_size_; gid++) {
    auto& mgr_lock = groups_[gid].mgr_lock_;
    auto& mgr_cv = groups_[gid].mgr_cv_;

    lock_guard<mutex> l(mgr_lock);

    g_exit_taskmgr.store(true, memory_order_relaxed);

    // Notice, because the destructor would be called only one time,
    // we don't have to consider the performance impact and try to move
    // notify_all outside the critical session.
    mgr_cv.notify_all();
  }

  CTMLogI("notify threadLoop exit");

  // 2. wait for the thread joined
  for (auto gid = 0; gid < group_size_; gid++) {
    auto thread_cnt = groups_[gid].thread_cnt_;
    auto& threads = groups_[gid].threads_;

    for (uint32_t i = 0; i < thread_cnt; i++) {
      if (threads[i].joinable()) {
        CTMLogI("gid:%u thread:%u join+", gid, i);
        threads[i].join();
        CTMLogI("gid:%u thread:%u join-", gid, i);
      }
    }
  }

  // 3. release the queue
  for (auto gid = 0; gid < group_size_; gid++) {
    auto queue = groups_[gid].queue_;
    for (uint32_t i = 0; i < kTypePriorityNum; i++) {
      queue[i].release();
    }
  }

  // 4. check active_thread_cnt
  for (auto gid = 0; gid < group_size_; gid++) {
    int32_t active_thread_cnt =
        groups_[gid].active_thread_cnt_.load(memory_order_relaxed);
    if (UNLIKELY(active_thread_cnt != 0)) {
      CTMLogF("invalid gid:%u active_thread_cnt:%d", gid, active_thread_cnt);
    }
  }
}

shared_ptr<TaskMgr> TaskMgr::getInstance() {
  static auto inst = make_shared<TaskMgr>();
  return inst;
}

// ================ TaskMgr::Queue ================= //
uint32_t TaskMgr::Queue::
postTask(std::shared_ptr<TaskHandleImpl> &handle) {
  Task *prev_tail = nullptr, *task = nullptr;
  uint32_t size = 0;

  // TODO(MTK) consider to recycle the resource
  task = new Task(handle);
  if (UNLIKELY(task == nullptr)) {
    CTMLogF("fail to create a new task");
    return this->size();
  }

  {
    auto func_ptr = handle->func_.get();
    CTMLogD("post task %p", func_ptr);
    CAM_ULOGM_DTAG_BEGIN(CAM_TRACE_ENABLED(), "post task %p", func_ptr);

    {
      lock_guard<mutex> l(lock_);

      // handle the queue
      prev_tail = tail_;
      tail_ = task;

      if (prev_tail == nullptr) {
        head_ = task;
      } else {
        prev_tail->next_ = task;
      }

      size = size_.fetch_add(1, memory_order_relaxed);
    }

    CAM_ULOGM_DTAG_END();
  }

  return (size + 1);
}

uint32_t TaskMgr::Queue::
drainOneTask(std::shared_ptr<TaskHandleImpl> &handle) {
  uint32_t size = 0;
  Task *head = nullptr;

  // handle the queue
  {
    lock_guard<mutex> l(lock_);

    size = this->size();
    head = head_;

    // if empty, return
    if (head == nullptr || size == 0) {
      goto empty;
    }

    // pop a task
    if (head->next_ == nullptr) {
      head_ = nullptr;
      tail_ = nullptr;
    } else {
      head_ = head->next_;
    }

    size_.fetch_sub(1, memory_order_relaxed);
  }

  handle = std::move(head->handle_);

  delete head;  // TODO(MTK) consider to recycle the resource.

  return size - 1;

empty:
  // check if queue is wasted
  if (UNLIKELY(UNLIKELY(head != nullptr) || UNLIKELY(size != 0))) {
    CTMLogF("wasted queue, head:%p, size:%u", head, size);
  }

  return size;
}

void TaskMgr::Queue::release() {
  CTMLogI("%s", __func__);

  // clean up the queue
  {
    lock_guard<mutex> l(lock_);

    // clean the queue
    Task *head = head_, *d = nullptr;
    while (head != nullptr) {
      CTMLogI("drop task %p", head->handle_->func_.get());
      d = head;
      head = head->next_;
      size_.fetch_sub(1, memory_order_relaxed);
      delete d;
    }
  }

  // check if size is equal to 0
  uint32_t size = size_.load(memory_order_relaxed);
  if (UNLIKELY(size != 0)) {
    CTMLogF("wasted queue, size = %d", size);
  }
}

};  // namespace CTM
};  // namespace NSCam
