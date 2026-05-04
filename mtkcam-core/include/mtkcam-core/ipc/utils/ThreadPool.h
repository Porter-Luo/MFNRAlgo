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

#ifndef INCLUDE_MTKCAM_CORE_IPC_UTILS_THREADPOOL_H_
#define INCLUDE_MTKCAM_CORE_IPC_UTILS_THREADPOOL_H_

#include <mtkcam-core/ipc/utils/Thread.h>

#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <queue>
#include <type_traits>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {
namespace utils {

// A thread pool with worker threads that execute posted tasks concurrently.
// Please note that there is no guarantee for the order of
// each post task's result.
class ThreadPool final {
 public:
  // Construct a thread pool with |threadNumber| worker threads.
  // @param threadNumber the number of worker threads.
  explicit ThreadPool(std::size_t threadNumber = 0);
  ~ThreadPool();

  // disallow copy/move constructor and copy/move assignment
  ThreadPool(const ThreadPool&) = delete;
  ThreadPool& operator=(const ThreadPool&) = delete;
  ThreadPool(ThreadPool&&) = delete;
  ThreadPool& operator=(ThreadPool&&) = delete;

  template <class F, class Tuple, std::size_t... I>
  static decltype(auto) apply_impl(F&& f,
                                   Tuple&& t,
                                   std::index_sequence<I...>) {
    return std::forward<F>(f)(std::get<I>(std::forward<Tuple>(t))...);
  }

  template <class F, class Tuple>
  static decltype(auto) apply(F&& f, Tuple&& t) {
    return apply_impl(std::forward<F>(f), std::forward<Tuple>(t),
                      std::make_index_sequence<
                          std::tuple_size_v<std::remove_reference_t<Tuple>>>{});
  }
  // Wrap lambda expression into a task that will be
  // invoked sequentially and asynchronously.
  template <typename FUNC, typename... Args>
  std::future<std::result_of_t<FUNC && (Args && ...)>> postTask(
      FUNC&& func,
      Args&&... args) {
    // auto newFunc = std::bind(func, std::forward<Args>(args)...);
    // create a task that wraps callable target for asynchronous invocation.
    auto task = std::make_shared<
        std::packaged_task<std::result_of_t<FUNC && (Args && ...)>()>>([
      func = std::forward<FUNC>(func),
      args = std::make_tuple(std::forward<Args>(args)...)
    ]() mutable->decltype(auto) {
      // method invocation with perfect forwarding
      // return func(std::forward<Args>(args)...);
      return apply(std::move(func), std::move(args));
    });

    // capture the task and post it to the task queue
    {
      std::lock_guard<std::mutex> _l(mTaskQueueLock);
      mTaskQueue.emplace([task]() -> void { (*task)(); });
    }

    mTaskQueueCondition.notify_one();

    return task->get_future();
  }

  // Request thread pool's worker threads to exit.
  void requestExit();

  class ThreadPoolListener {
   public:
    virtual ~ThreadPoolListener() = default;

    // invoked when all of the threads in the ThreadPool instance are terminated
    // and the ThreadPool instance is going to destory.
    virtual void onThreadPoolExit() = 0;
  };  // class ThreadPoolListener

  // TODO(MTK): impelemnt ThreadPoolListener
  // bool registerThreadPoolListener(
  //  const std::weak_ptr<ThreadPoolListener> listener);
  // bool removeThreadPoolListener(
  //  const std::weak_ptr<ThreadPoolListener> listener);

 private:
  mutable std::mutex mWorkerThreadsLock;
  std::vector<::NSCam::ipc::utils::Thread> mWorkerThreads;

  class Worker : public ::NSCam::ipc::utils::Runnable {
   public:
    explicit Worker(int id, ThreadPool& pool) : mId(id), mPool(pool) {}
    virtual ~Worker() = default;

    void run() override;

   private:
    size_t mId;
    ThreadPool& mPool;
  };  // class Worker

  // general-purpose polymorphic function wrapper
  using Task = std::function<void()>;
  std::queue<Task> mTaskQueue;
  mutable std::mutex mTaskQueueLock;
  std::condition_variable mTaskQueueCondition;

  std::atomic_bool mIsExiting;

  std::weak_ptr<ThreadPoolListener> mListener;

  // Launch worker threads and dispatch posted tasks.
  void dispatch();
};  // class ThreadPool

}  // namespace utils
}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_UTILS_THREADPOOL_H_
