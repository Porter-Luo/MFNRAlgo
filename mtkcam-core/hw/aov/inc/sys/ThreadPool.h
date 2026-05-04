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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef HW_AOV_INC_SYS_THREADPOOL_H_
#define HW_AOV_INC_SYS_THREADPOOL_H_

#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/time.h>

#include <thread>
#include <memory>
#include <vector>
#include <condition_variable>
#include <functional>
#include <future>
#include <queue>
#include <utility>
#include <string>

using Task = std::function<void()>;

class ThreadPool {
  using Member = std::function<void()>;

 public:
  static ThreadPool& getInstance();

  ~ThreadPool() {}

  ThreadPool(const ThreadPool& other) = delete;

  ThreadPool(ThreadPool&&) = delete;

  ThreadPool& operator=(const ThreadPool&) = delete;

  ThreadPool& operator=(ThreadPool&&) = delete;

  int initPool() {
    std::unique_lock<std::mutex> lock(lock_);

    if (count_ == 0) {
      task_ = 0;
      for (int index = 0; index < 2; index++) {
        threads_.emplace_back(std::thread(&ThreadPool::taskLoop, this));
      }

      stop_ = false;
    }
    count_++;

    return 0;
  }

  /* For non-static member function */
  template<typename T, typename F, typename... Args>
  auto addTask(T* object, F&& func, Args&&... args)
    -> std::future<typename std::result_of<F(T*, Args...)>::type> {
    using return_type = typename std::result_of<F(T*, Args...)>::type;

    auto task = std::make_shared< std::packaged_task<return_type()> >(
      std::bind(std::forward<F>(func), object, std::forward<Args>(args)...));

    std::future<return_type> result = task->get_future();
    {
      std::unique_lock<std::mutex> lock(lock_);
      queue_.emplace(
        [task]() {
          (*task)();
        });
    }
    cond_.notify_one();

    return result;
  }

  int deInitPool() {
    int count;

    {
      std::unique_lock<std::mutex> lock(lock_);
      count = --count_;
    }

    if (count == 0) {
      stop_ = true;

      cond_.notify_all();

      // join all threads.
      for (std::thread &thread : threads_) {
        thread.join();
      }
      threads_.clear();
    }

    return 0;
  }

 private:
  ThreadPool()
    : stop_(false),
      count_(0),
      task_(0) {}

  void taskLoop() {
    // set policy/priority
    struct sched_param sched_p;
    ::sched_getparam(0, &sched_p);

    sched_p.sched_priority = 0;
    ::sched_setscheduler(0, SCHED_OTHER, &sched_p);
    // Set nice value
    ::setpriority(PRIO_PROCESS, 0, -20);

    std::string name = "aov-task-" + std::to_string(task_++);
    ::prctl(PR_SET_NAME, name.c_str(), 0, 0, 0);

    while (1) {
      Task task;

      {
        std::unique_lock<std::mutex> lock(lock_);

        cond_.wait(lock, [this](){
          return !queue_.empty() || stop_;
        });

        if (stop_ == true)
          break;

        task = std::move(queue_.front());
        queue_.pop();
      }

      task();
    }
  }

  bool stop_;
  int count_;
  int task_;
  std::vector<std::thread> threads_;
  std::mutex lock_;
  std::condition_variable cond_;
  std::queue<std::function<void()>> queue_;
};

#endif  // HW_AOV_INC_SYS_THREADPOOL_H_
